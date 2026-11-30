#!/usr/bin/env python3
"""量 TURN_ANGLE 的最小有效角度和 STRAIGHT_DIS 的可靠性。

每条命令前先发 STOP 让它回到静止，再记录发命令前/后的航向。
用法：python3 diag_turn.py
"""
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile

from robot_interfaces.msg import Command, Feedback, State

STRAIGHT_DIS, TURN_ANGLE, STOP = 7, 5, 8

ANGLES = (10, -10, 15, -15, 8, 5, -4)
DISTS = (-5, -5, 5, -8)


class Diag(Node):
    def __init__(self):
        super().__init__('diag_turn')
        self.pub = self.create_publisher(Command, '/robot/command', 10)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(State, '/robot/state', self.on_state, qos)
        self.create_subscription(Feedback, '/robot/feedback', self.on_fb, 50)
        self.angle = None
        self.done = 0
        self.t0 = time.monotonic()

    def p(self, tag, txt=''):
        print(f'{time.monotonic() - self.t0:7.3f} {tag:8s} {txt}', flush=True)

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

    def stop(self):
        self.pub.publish(Command(command=STOP, value=0))
        self.spin(0.6)

    def turn(self, deg):
        self.stop()
        before = self.angle
        t = time.monotonic()
        self.pub.publish(Command(command=TURN_ANGLE, value=deg))
        while time.monotonic() - t < 8.0:
            rclpy.spin_once(self, timeout_sec=0.02)
            if self.angle is None or before is None:
                continue
            if abs((self.angle - before + 180) % 360 - 180) >= abs(deg) - 1:
                break
        self.spin(0.5)
        after = self.angle
        delta = None if None in (before, after) else (after - before + 180) % 360 - 180
        self.p('turn', f'cmd={deg:+4d} before={before} after={after} delta={delta} wait={time.monotonic() - t:.2f}s')

    def dist(self, cm):
        self.stop()
        before = self.done
        t = time.monotonic()
        self.pub.publish(Command(command=STRAIGHT_DIS, value=cm))
        while time.monotonic() - t < 8.0 and self.done == before:
            rclpy.spin_once(self, timeout_sec=0.02)
        self.p('dist', f'cmd={cm:+3d}cm ack={"ok" if self.done > before else "none"} wait={time.monotonic() - t:.2f}s')


def main():
    rclpy.init()
    n = Diag()
    n.spin(1.0)
    n.p('begin', f'angle={n.angle}')
    for a in ANGLES:
        n.turn(a)
    for d in DISTS:
        n.dist(d)
    n.stop()
    n.p('end', f'angle={n.angle}')
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
