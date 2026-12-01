#!/usr/bin/env python3
"""试“先直行一点再转向”能否清掉转向失效的状态。

用法：python3 diag_clear.py
顺序：转 20（预期不动）-> 直行 2cm -> 转 20 -> 直行 2cm -> 转 20。
"""
import datetime
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile

from robot_interfaces.msg import Command, Feedback, State

STRAIGHT_DIS, TURN_ANGLE, STOP = 7, 5, 8


class Diag(Node):
    def __init__(self):
        super().__init__('diag_clear')
        self.pub = self.create_publisher(Command, '/robot/command', 10)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(State, '/robot/state', self.on_state, qos)
        self.create_subscription(Feedback, '/robot/feedback', self.on_fb, 50)
        self.angle = None
        self.done = 0
        self.t0 = time.monotonic()

    def p(self, tag, txt=''):
        wall = datetime.datetime.now().strftime('%H:%M:%S.%f')[:-3]
        print(f'{time.monotonic() - self.t0:7.3f} {wall} {tag:8s} {txt}', flush=True)

    def on_state(self, m):
        if m.angle_known:
            self.angle = m.angle_deg

    def on_fb(self, m):
        if m.command == 7:
            self.done += 1

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def turn(self, deg):
        before = self.angle
        self.pub.publish(Command(command=TURN_ANGLE, value=deg))
        self.spin(2.5)
        after = self.angle
        delta = None if None in (before, after) else (after - before + 180) % 360 - 180
        self.p('turn', f'{deg:+d} {before}->{after} delta={delta}')

    def dist(self, cm):
        before = self.done
        t = time.monotonic()
        self.pub.publish(Command(command=STRAIGHT_DIS, value=cm))
        while time.monotonic() - t < 6.0 and self.done == before:
            rclpy.spin_once(self, timeout_sec=0.02)
        self.p('dist', f'{cm:+d}cm ack={"ok" if self.done > before else "none"} {time.monotonic() - t:.2f}s angle={self.angle}')


def main():
    rclpy.init()
    n = Diag()
    n.spin(1.0)
    n.p('angle', str(n.angle))
    for i in range(3):
        n.p('round', str(i + 1))
        n.turn(20)
        n.spin(0.5)
        n.dist(2)
        n.spin(0.5)
    n.pub.publish(Command(command=STOP, value=0))
    n.spin(0.5)
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
