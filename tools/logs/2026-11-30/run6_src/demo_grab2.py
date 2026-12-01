#!/usr/bin/env python3
"""分步抓取演示 v2：巡航找块 -> 对准 -> 开爪 -> 小步接近 -> 合爪 -> 后退 -> 复核。

与 v1 的区别：对准用连续转向 02（实测 250 指令约 33 度/秒），不再用 05 小角度，
因为 05 偶尔会整条被下位机忽略；每次转向后都用航向回包核对，没动就直行 2cm 唤醒。

用法：python3 demo_grab2.py 输出.csv
"""
import csv
import datetime
import math
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from robot_interfaces.msg import Command, Feedback, Objects, State

STRAIGHT, TURN, GRAB, CAMERA, TURN_ANGLE, STRAIGHT_DIS, STOP = 1, 2, 3, 4, 5, 7, 8

WIDTH, HEIGHT, FX, CX = 1280, 720, 1228.0, 640.0
NAMES = ('green', 'black', 'orange', 'blue')
ALIGN_PX = 60
GRAB_Y = 690       # 25 度下底边到这里约 16cm，再蹭 2cm 就到爪口
TURN_RATE = 33.0   # 02=250 时的实测角速度，度/秒


class GrabDemo(Node):
    def __init__(self, path):
        super().__init__('grab_demo2')
        self.pub = self.create_publisher(Command, '/robot/command', 10)
        self.create_subscription(Objects, '/vision/objects', self.on_objects, qos_profile_sensor_data)
        self.create_subscription(Feedback, '/robot/feedback', self.on_feedback, 50)
        self.create_subscription(State, '/robot/state', self.on_state, 1)
        self.objs = []
        self.angle = None
        self.straight_done = False
        self.t0 = time.monotonic()
        self.stream = open(path, 'w', newline='', encoding='utf-8')
        self.writer = csv.writer(self.stream)
        self.writer.writerow(['t', 'wall', 'step', 'detail'])

    def log(self, step, detail=''):
        wall = datetime.datetime.now().strftime('%H:%M:%S.%f')[:-3]
        self.writer.writerow([f'{time.monotonic() - self.t0:.3f}', wall, step, detail])
        self.stream.flush()
        print(f'{time.monotonic() - self.t0:7.2f} {wall} {step:11s} {detail}', flush=True)

    def on_objects(self, msg):
        self.objs = msg.items

    def on_state(self, msg):
        if msg.angle_known:
            self.angle = msg.angle_deg

    def on_feedback(self, msg):
        if msg.command == 7:
            self.straight_done = True

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=min(0.05, max(0.0, end - time.monotonic())))

    def send(self, cmd, value):
        self.pub.publish(Command(command=cmd, value=int(value)))

    def hold(self, cmd, value, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.send(cmd, value)
            rclpy.spin_once(self, timeout_sec=0.01)
            time.sleep(0.03)
        self.send(STOP, 0)

    def dist(self, cm, ack_timeout=3.0):
        before = self.straight_done
        self.straight_done = False
        t = time.monotonic()
        self.send(STRAIGHT_DIS, cm)
        while time.monotonic() - t < ack_timeout and not self.straight_done:
            rclpy.spin_once(self, timeout_sec=0.02)
        ack = self.straight_done
        self.log('dist', f'{cm:+d}cm ack={"ok" if ack else "slow"} {time.monotonic() - t:.2f}s angle={self.angle}')
        return ack

    def turn_by(self, deg):
        """连续转向近似转 deg 度（正数右转，航向减小），返回实际航向变化。"""
        before = self.angle
        secs = min(3.0, max(0.12, abs(deg) / TURN_RATE))
        sign = 250 if deg > 0 else -250
        self.hold(TURN, sign, secs)
        t = time.monotonic()
        while time.monotonic() - t < 1.5:
            rclpy.spin_once(self, timeout_sec=0.02)
            if before is None or self.angle is None:
                continue
            if abs((self.angle - before + 180) % 360 - 180) >= abs(deg) - 2:
                break
        self.spin(0.4)
        delta = None if None in (before, self.angle) else (self.angle - before + 180) % 360 - 180
        self.log('turn', f'{deg:+.0f}deg {secs:.2f}s {before}->{self.angle} delta={delta}')
        if delta is not None and abs(delta) < 1.5:
            self.log('kick', 'turn ignored, dist 2cm')
            self.dist(2)
        return delta

    def pick(self, min_y2=150):
        # 绿色地垫也会被识别成 green，用尺寸上限把它排掉。
        found = [o for o in self.objs if o.observed and o.name in NAMES
                 and o.x2 > o.x1 and 25 < o.y2 - o.y1 < 350 and 25 < o.x2 - o.x1 < 500
                 and o.y2 > min_y2]
        if not found:
            return None
        return max(found, key=lambda o: o.y2)

    def search(self):
        """原地按 40 度一格找目标，最多一圈。"""
        for i in range(9):
            o = self.pick(min_y2=120)
            if o is not None:
                self.log('found', f'{o.name} id={o.id} box=({o.x1:.0f},{o.y1:.0f},{o.x2:.0f},{o.y2:.0f})')
                return o
            self.turn_by(40)
            self.spin(1.2)
        return None

    def run(self):
        self.log('start')
        self.send(STOP, 0)
        self.send(CAMERA, 25)
        self.spin(2.2)
        self.send(GRAB, 0)
        self.log('claw', 'open')
        self.spin(1.0)

        o = self.search()
        if o is None:
            self.log('abort', 'no target found')
            return

        closed = False
        for pulse in range(30):
            o = self.pick(min_y2=150)
            if o is None:
                self.send(STOP, 0)
                self.spin(1.0)
                o = self.pick(min_y2=150)
                if o is None:
                    self.log('lost', f'pulse={pulse}')
                    self.dist(-3)
                    self.spin(0.8)
                    continue
            x = (o.x1 + o.x2) / 2.0
            dx = x - CX
            self.log('see', f'pulse={pulse} {o.name} box=({o.x1:.0f},{o.y1:.0f},{o.x2:.0f},{o.y2:.0f}) dx={dx:.0f} y2={o.y2:.0f}')
            if abs(dx) > ALIGN_PX:
                deg = max(-25.0, min(25.0, math.degrees(math.atan2(dx, FX))))
                self.turn_by(deg)
                self.spin(0.8)
                continue
            if o.y2 >= GRAB_Y:
                self.log('ready', f'y2={o.y2:.0f} dx={dx:.0f}, creep 2cm')
                self.dist(2)
                self.spin(0.6)
                self.send(STOP, 0)
                self.send(GRAB, 1)
                self.log('claw', f'close at dx={dx:.0f} y2={o.y2:.0f}')
                closed = True
                break
            gap = GRAB_Y - o.y2
            step = 6 if gap > 140 else (4 if gap > 70 else 2)
            self.dist(step)
            self.spin(0.7)

        self.spin(1.2)
        self.dist(-6)
        self.spin(0.6)
        for deg in (55, 72):
            self.send(CAMERA, deg)
            self.spin(0.3)
            self.hold(STRAIGHT, 0, 1.0)
            self.spin(1.2)
            near = [o for o in self.objs if o.observed and o.y2 >= 0.17 * HEIGHT]
            if not near:
                self.log('jaw', f'cam={deg} empty')
            for o in near:
                self.log('jaw', f'cam={deg} {o.name} id={o.id} box=({o.x1:.0f},{o.y1:.0f},{o.x2:.0f},{o.y2:.0f})')
        self.send(STOP, 0)
        self.log('done', f'closed={closed}')


def main():
    rclpy.init()
    node = GrabDemo(sys.argv[1])
    try:
        node.spin(1.2)
        node.run()
    finally:
        node.send(STOP, 0)
        node.spin(0.2)
        node.stream.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
