#!/usr/bin/env python3
"""合爪后边走边转，用爪子侧面把挡路的物块拨开。

用法：python3 sweep.py 输出.csv
先合爪，然后向右、向左各划一段弧，记录每段前后的物块分布和航向。
"""
import csv
import datetime
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from robot_interfaces.msg import Command, Feedback, Objects, State

STRAIGHT, TURN, GRAB, CAMERA, STOP = 1, 2, 3, 4, 8


class Sweep(Node):
    def __init__(self, path):
        super().__init__('sweep')
        self.pub = self.create_publisher(Command, '/robot/command', 10)
        self.create_subscription(Objects, '/vision/objects', self.on_objects, qos_profile_sensor_data)
        self.create_subscription(State, '/robot/state', self.on_state, 1)
        self.objs = []
        self.angle = None
        self.t0 = time.monotonic()
        self.stream = open(path, 'w', newline='', encoding='utf-8')
        self.writer = csv.writer(self.stream)
        self.writer.writerow(['t', 'wall', 'step', 'angle', 'detail'])

    def log(self, step, detail=''):
        wall = datetime.datetime.now().strftime('%H:%M:%S.%f')[:-3]
        self.writer.writerow([f'{time.monotonic() - self.t0:.3f}', wall, step,
                              '' if self.angle is None else self.angle, detail])
        self.stream.flush()
        print(f'{time.monotonic() - self.t0:7.2f} {wall} {step:6s} {detail}', flush=True)

    def on_objects(self, msg):
        self.objs = msg.items

    def on_state(self, msg):
        if msg.angle_known:
            self.angle = msg.angle_deg

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=min(0.05, max(0.0, end - time.monotonic())))

    def send(self, cmd, value):
        self.pub.publish(Command(command=cmd, value=int(value)))

    def summary(self):
        seen = [o for o in self.objs if o.observed]
        if not seen:
            return 'none'
        return ' ; '.join(
            f'{o.name}#{o.id}({o.x1:.0f},{o.y1:.0f},{o.x2:.0f},{o.y2:.0f})' for o in seen)

    def arc(self, turn, straight, secs):
        before = self.angle
        end = time.monotonic() + secs
        while time.monotonic() < end:
            self.send(STRAIGHT, straight)
            self.send(TURN, turn)
            rclpy.spin_once(self, timeout_sec=0.01)
            time.sleep(0.04)
        self.send(STOP, 0)
        delta = None if None in (before, self.angle) else (self.angle - before + 180) % 360 - 180
        self.log('arc', f'turn={turn:+d} straight={straight} {secs:.1f}s {before}->{self.angle} delta={delta}')

    def run(self):
        self.send(STOP, 0)
        self.send(CAMERA, 25)
        self.spin(2.0)
        self.send(GRAB, 1)
        self.spin(0.8)
        self.log('start', self.summary())
        self.arc(+150, 90, 1.2)
        self.spin(0.8)
        self.log('right', self.summary())
        self.arc(-150, 90, 1.2)
        self.spin(0.8)
        self.log('left', self.summary())
        self.arc(+150, 90, 1.0)
        self.spin(0.8)
        self.log('right2', self.summary())
        self.send(GRAB, 0)
        self.spin(0.5)
        self.send(STOP, 0)
        self.log('end', self.summary())


def main():
    rclpy.init()
    node = Sweep(sys.argv[1])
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
