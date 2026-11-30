#!/usr/bin/env python3
"""按剧本向实车发动作，并把每条指令/回包的时间线写进 CSV。

用法：python3 probe.py 剧本.txt 输出.csv
剧本每行一条，空行和 # 开头忽略：
  mark 文本
  sleep 秒
  stop
  cam 角度            # 04，单位度，0 水平，向下为正
  grip 0|1            # 03，0 开 1 合
  move 直行 转向 秒    # 01 + 02，20 Hz 刷新，到时自动停车
  dist 厘米 [超时秒]   # 07 定距，等 07 回包
  turnangle 角度 [超时秒]  # 05 相对转角，等 01 航向变化
时间列：mono_s 为剧本开始后的单调秒数，wall 为墙钟毫秒时间。
"""
import argparse
import csv
import datetime
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from robot_interfaces.msg import Command, Feedback, Objects, State

STRAIGHT, TURN, GRAB, CAMERA, TURN_ANGLE, STRAIGHT_DIS, STOP = 1, 2, 3, 4, 5, 7, 8

# 本次采集的软件限速，防止剧本笔误。
LIMIT_STRAIGHT = 250
LIMIT_TURN = 250


class Probe(Node):
    def __init__(self, csv_path):
        super().__init__('param_probe')
        self.pub = self.create_publisher(Command, '/robot/command', 10)
        self.create_subscription(Feedback, '/robot/feedback', self.on_feedback, 50)
        self.create_subscription(State, '/robot/state', self.on_state, 10)
        # 感知发布端是 BEST_EFFORT，用 sensor_data 才收得到。
        self.create_subscription(Objects, '/vision/objects', self.on_objects, qos_profile_sensor_data)
        self.angle = None
        self.camera_deg = None
        self.straight_done = False
        self.events = []
        self.t0 = time.monotonic()
        self.stream = open(csv_path, 'w', newline='', encoding='utf-8')
        self.writer = csv.writer(self.stream)
        self.writer.writerow(['mono_s', 'wall', 'dir', 'cmd', 'value', 'note'])

    def mono(self):
        return time.monotonic() - self.t0

    def log(self, direction, cmd, value, note=''):
        self.writer.writerow([f'{self.mono():.3f}',
                              datetime.datetime.now().isoformat(timespec='milliseconds'),
                              direction, cmd, value, note])
        self.stream.flush()

    def on_feedback(self, msg):
        if msg.command == 1 and 0 <= msg.value <= 360:
            self.angle = msg.value
        if msg.command == 7:
            self.straight_done = True
        self.log('rx', msg.command, msg.value, f'angle={self.angle}' if msg.command == 1 else '')

    def on_objects(self, msg):
        items = [item for item in msg.items if item.observed]
        if not items:
            return
        big = max(items, key=lambda item: (item.x2 - item.x1) * (item.y2 - item.y1))
        self.log('vis', big.id, len(items),
                 f'{big.name} x1={big.x1:.0f} y1={big.y1:.0f} x2={big.x2:.0f} y2={big.y2:.0f}')

    def on_state(self, msg):
        if msg.angle_known:
            self.angle = msg.angle_deg
        if msg.camera_known:
            self.camera_deg = msg.camera_deg

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=min(0.05, max(0.0, end - time.monotonic())))

    def send(self, cmd, value, note=''):
        self.pub.publish(Command(command=cmd, value=int(value)))
        self.log('tx', cmd, value, note)

    def hold(self, straight, turn, seconds):
        note = f'hold {seconds:.2f}s'
        self.log('tx', STRAIGHT, straight, note + ' begin')
        self.log('tx', TURN, turn, note + ' begin')
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.pub.publish(Command(command=STRAIGHT, value=int(straight)))
            self.pub.publish(Command(command=TURN, value=int(turn)))
            time.sleep(0.05)
        self.send(STOP, 0, note + ' end')

    def run_script(self, lines):
        for line in lines:
            parts = line.split()
            if not parts or parts[0].startswith('#'):
                continue
            op = parts[0]
            args = parts[1:]
            if op == 'mark':
                print(f'{self.mono():8.2f} MARK {" ".join(args)}')
                self.log('mark', '', '', ' '.join(args))
            elif op == 'sleep':
                self.spin(float(args[0]))
            elif op == 'stop':
                self.send(STOP, 0)
                self.spin(0.1)
            elif op == 'cam':
                deg = max(0, min(80, int(args[0])))
                self.send(CAMERA, deg)
                self.spin(0.1)
            elif op == 'grip':
                self.send(GRAB, 1 if int(args[0]) else 0)
                self.spin(0.1)
            elif op == 'move':
                straight = max(-LIMIT_STRAIGHT, min(LIMIT_STRAIGHT, int(args[0])))
                turn = max(-LIMIT_TURN, min(LIMIT_TURN, int(args[1])))
                self.hold(straight, turn, float(args[2]))
                print(f'{self.mono():8.2f} MOVE {straight},{turn} for {args[2]}s')
            elif op == 'dist':
                timeout = float(args[1]) if len(args) > 1 else 8.0
                self.straight_done = False
                start = self.mono()
                self.send(STRAIGHT_DIS, int(args[0]), f'dist {args[0]}cm')
                end = time.monotonic() + timeout
                while time.monotonic() < end and not self.straight_done:
                    rclpy.spin_once(self, timeout_sec=0.02)
                used = self.mono() - start
                state = 'done' if self.straight_done else 'timeout'
                self.log('mark', '', '', f'dist {args[0]}cm {state} after {used:.2f}s')
                print(f'{self.mono():8.2f} DIST {args[0]}cm -> {state} {used:.2f}s')
            elif op == 'turnangle':
                deg = int(args[0])
                timeout = float(args[1]) if len(args) > 1 else 10.0
                before = self.angle
                start = self.mono()
                self.send(TURN_ANGLE, deg, f'turnangle {deg} from {before}')
                end = time.monotonic() + timeout
                while time.monotonic() < end:
                    rclpy.spin_once(self, timeout_sec=0.02)
                    if before is not None and self.angle is not None:
                        delta = (self.angle - before + 180) % 360 - 180
                        if abs(delta) >= abs(deg) - 1:
                            break
                after = self.angle
                moved = None if before is None or after is None else (after - before + 180) % 360 - 180
                self.log('mark', '', '', f'turnangle {deg} {before}->{after} delta={moved}')
                print(f'{self.mono():8.2f} TURNANGLE {deg} {before}->{after} delta={moved}')
            else:
                raise ValueError(f'未知命令: {line!r}')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('script')
    parser.add_argument('csv')
    args = parser.parse_args()
    with open(args.script, encoding='utf-8') as stream:
        lines = stream.readlines()
    rclpy.init()
    node = Probe(args.csv)
    node.spin(0.5)  # 等 transient_local 的 /robot/state 到达
    try:
        node.run_script(lines)
    finally:
        node.send(STOP, 0, 'script end')
        node.spin(0.2)
        node.stream.close()
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
