#!/usr/bin/env python3
"""开爪直行穿过物块堆，把物块打散，并记录每步前后的物块分布。

用法：python3 scatter.py 输出.csv [步数] [每步厘米] [爪子0开/1合]
每步直行后停 0.8 s，把视野里观测到的物块和航向写进 CSV。
"""
import csv
import datetime
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from robot_interfaces.msg import Command, Feedback, Objects, State

STRAIGHT_DIS, GRAB, CAMERA, STOP = 7, 3, 4, 8
N = int(sys.argv[2]) if len(sys.argv) > 2 else 4
STEP = int(sys.argv[3]) if len(sys.argv) > 3 else 10
CLAW = int(sys.argv[4]) if len(sys.argv) > 4 else 0


class Scatter(Node):
    def __init__(self, path):
        super().__init__('scatter')
        self.pub = self.create_publisher(Command, '/robot/command', 10)
        self.create_subscription(Objects, '/vision/objects', self.on_objects, qos_profile_sensor_data)
        self.create_subscription(Feedback, '/robot/feedback', self.on_feedback, 50)
        self.create_subscription(State, '/robot/state', self.on_state, 1)
        self.objs = []
        self.angle = None
        self.done = False
        self.t0 = time.monotonic()
        self.stream = open(path, 'w', newline='', encoding='utf-8')
        self.writer = csv.writer(self.stream)
        self.writer.writerow(['t', 'wall', 'step', 'angle', 'detail'])

    def log(self, step, detail=''):
        wall = datetime.datetime.now().strftime('%H:%M:%S.%f')[:-3]
        self.writer.writerow([f'{time.monotonic() - self.t0:.3f}', wall, step,
                              '' if self.angle is None else self.angle, detail])
        self.stream.flush()
        print(f'{time.monotonic() - self.t0:7.2f} {wall} {step:8s} {detail}', flush=True)

    def on_objects(self, msg):
        self.objs = msg.items

    def on_state(self, msg):
        if msg.angle_known:
            self.angle = msg.angle_deg

    def on_feedback(self, msg):
        if msg.command == 7:
            self.done = True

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

    def dist(self, cm, ack_timeout=3.0):
        self.done = False
        t = time.monotonic()
        self.send(STRAIGHT_DIS, cm)
        while time.monotonic() - t < ack_timeout and not self.done:
            rclpy.spin_once(self, timeout_sec=0.02)
        self.log('dist', f'{cm:+d}cm ack={"ok" if self.done else "slow"} {time.monotonic() - t:.2f}s')

    def run(self):
        self.send(STOP, 0)
        self.send(CAMERA, 25)
        self.spin(2.2)
        self.send(GRAB, CLAW)
        self.spin(1.0)
        self.log('start', self.summary())
        for i in range(N):
            self.dist(STEP)
            self.spin(0.8)
            self.log(f'after{i + 1}', self.summary())
        self.send(STOP, 0)
        self.log('end', self.summary())


def main():
    rclpy.init()
    node = Scatter(sys.argv[1])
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
