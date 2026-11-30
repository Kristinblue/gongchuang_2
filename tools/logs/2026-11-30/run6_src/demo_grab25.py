#!/usr/bin/env python3
"""简化版抓取演示：只在 25° 视角接近，目标底边贴到画面底部就合爪。

用法：python3 demo_grab25.py 输出.csv
先直退 12 格腾出空间，再小步前进；合爪后用 07 后退，再降相机复核。
"""
import csv
import datetime
import math
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from robot_interfaces.msg import Command, Feedback, Objects

STRAIGHT, TURN, GRAB, CAMERA, TURN_ANGLE, STRAIGHT_DIS, STOP = 1, 2, 3, 4, 5, 7, 8

WIDTH, HEIGHT, FX, CX = 1280, 720, 1228.0, 640
ALIGN_PX = 40
CLOSE_Y = 690      # 底边到这个行就认为物块已经抵在爪口


class Demo(Node):
    def __init__(self, path):
        super().__init__('demo_grab25')
        self.pub = self.create_publisher(Command, '/robot/command', 10)
        self.create_subscription(Objects, '/vision/objects', self.on_objects, qos_profile_sensor_data)
        self.create_subscription(Feedback, '/robot/feedback', self.on_feedback, 50)
        self.objs = []
        self.angle = None
        self.straight_done = False
        self.t0 = time.monotonic()
        self.stream = open(path, 'w', newline='', encoding='utf-8')
        self.writer = csv.writer(self.stream)
        self.writer.writerow(['t', 'wall', 'step', 'detail'])

    def log(self, step, detail=''):
        self.writer.writerow([f'{time.monotonic() - self.t0:.3f}',
                              datetime.datetime.now().isoformat(timespec='milliseconds'),
                              step, detail])
        self.stream.flush()
        print(f'{time.monotonic() - self.t0:7.2f} {step} {detail}', flush=True)

    def on_objects(self, msg):
        self.objs = msg.items

    def on_feedback(self, msg):
        if msg.command == 1 and 0 <= msg.value <= 360:
            self.angle = msg.value
        if msg.command == 7:
            self.straight_done = True

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=min(0.05, max(0.0, end - time.monotonic())))

    def send(self, cmd, value):
        self.pub.publish(Command(command=cmd, value=int(value)))

    def hold(self, straight, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.send(STRAIGHT, straight)
            rclpy.spin_once(self, timeout_sec=0.01)
            time.sleep(0.03)
        self.send(STOP, 0)

    def dist(self, cm, timeout=6.0):
        self.straight_done = False
        self.send(STRAIGHT_DIS, cm)
        start = time.monotonic()
        while time.monotonic() - start < timeout and not self.straight_done:
            rclpy.spin_once(self, timeout_sec=0.02)
        self.log('dist', f'{cm} ack={self.straight_done} after {time.monotonic() - start:.2f}s')

    def target(self):
        # 25° 下目标底边应在画面下半部，排除远处同色物。
        found = [o for o in self.objs if o.observed and o.name == 'orange'
                 and o.x2 > o.x1 and o.y2 - o.y1 > 40 and o.y2 > 200]
        if not found:
            return None
        return max(found, key=lambda o: o.y2)

    def bottom(self, o):
        return (o.x1 + o.x2) / 2.0, o.y2

    def turn_to(self, deg):
        before = self.angle
        self.send(TURN_ANGLE, round(deg))
        start = time.monotonic()
        while time.monotonic() - start < 6.0:
            rclpy.spin_once(self, timeout_sec=0.02)
            if before is None or self.angle is None:
                continue
            if abs((self.angle - before + 180) % 360 - 180) >= abs(deg) - 1:
                break
        self.spin(0.4)
        self.log('turn', f'{deg:+.0f} {before}->{self.angle}')

    def run(self):
        self.log('start')
        self.send(STOP, 0)
        self.dist(-12)
        self.spin(1.0)
        self.send(CAMERA, 25)
        self.spin(2.0)
        self.send(GRAB, 0)
        self.spin(1.0)
        closed = False
        for pulse in range(30):
            o = self.target()
            if o is None:
                self.send(STOP, 0)
                self.spin(1.0)
                o = self.target()
                if o is None:
                    self.log('lost', f'pulse={pulse}')
                    break
            x, y = self.bottom(o)
            dx = x - CX
            self.log('see', f'pulse={pulse} box=({o.x1:.0f},{o.y1:.0f},{o.x2:.0f},{o.y2:.0f}) dx={dx:.0f} y={y:.0f}')
            if abs(dx) > ALIGN_PX:
                self.turn_to(max(-10.0, min(10.0, math.degrees(math.atan2(dx, FX)))))
                self.spin(0.6)
                continue
            if y >= CLOSE_Y or y >= HEIGHT - 3:
                self.send(STOP, 0)
                self.spin(0.15)
                self.send(GRAB, 1)
                self.log('claw', f'close ({x:.0f},{y:.0f}) dx={dx:.0f}')
                closed = True
                break
            speed = 100 if CLOSE_Y - y > 150 else 70
            self.hold(speed, 0.25)
            self.spin(0.8)
        self.spin(1.0)
        self.dist(-5)
        for deg in (55, 72):
            self.send(CAMERA, deg)
            self.log('cam', f'{deg}')
            self.spin(2.0)
            near = [o for o in self.objs if o.observed and o.y2 >= 0.17 * HEIGHT]
            if not near:
                self.log('jaw', f'cam={deg} empty')
            for o in near:
                self.log('jaw', f'cam={deg} {o.name} id={o.id} box=({o.x1:.0f},{o.y1:.0f},{o.x2:.0f},{o.y2:.0f})')
        self.send(STOP, 0)
        self.log('done', f'closed={closed}')


def main():
    rclpy.init()
    node = Demo(sys.argv[1])
    try:
        node.spin(0.6)
        node.run()
    finally:
        node.send(STOP, 0)
        node.spin(0.2)
        node.stream.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
