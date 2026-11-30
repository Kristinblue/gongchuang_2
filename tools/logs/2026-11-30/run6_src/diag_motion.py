#!/usr/bin/env python3
"""逐条试探动作通道：短距离、负距离、小转角、连续前后，记录回包与航向。

用法：python3 diag_motion.py
节流打印：航向只在变化 >=2 度时输出，回包只打印非 ANGLE 的。
"""
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile

from robot_interfaces.msg import Command, Feedback, State

STRAIGHT, TURN, GRAB, CAMERA, TURN_ANGLE, STRAIGHT_DIS, STOP = 1, 2, 3, 4, 5, 7, 8


class Diag(Node):
    def __init__(self):
        super().__init__('diag_motion')
        self.pub = self.create_publisher(Command, '/robot/command', 10)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(State, '/robot/state', self.on_state, qos)
        self.create_subscription(Feedback, '/robot/feedback', self.on_fb, 50)
        self.angle = None
        self.printed = None
        self.done = {}
        self.t0 = time.monotonic()

    def p(self, tag, txt=''):
        print(f'{time.monotonic() - self.t0:7.3f} {tag:9s} {txt}', flush=True)

    def on_state(self, m):
        if m.angle_known and (self.printed is None or abs(m.angle_deg - self.printed) >= 2):
            self.printed = m.angle_deg
            self.p('angle', f'{m.angle_deg}')

    def on_fb(self, m):
        if m.command != 1:
            self.done.setdefault(m.command, []).append(time.monotonic())
            self.p('fb_rx', f'cmd={m.command} val={m.value}')
        elif self.angle is None:
            self.angle = m.value

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def send(self, cmd, val, tag):
        self.p('send', f'{tag}')
        self.pub.publish(Command(command=cmd, value=val))

    def dist_wait(self, cm, timeout=8.0):
        nb = len(self.done.get(7, []))
        t = time.monotonic()
        self.send(STRAIGHT_DIS, cm, f'STRAIGHT_DIS {cm}')
        while time.monotonic() - t < timeout and len(self.done.get(7, [])) <= nb:
            rclpy.spin_once(self, timeout_sec=0.05)
        n = len(self.done.get(7, []))
        self.p('ack', f'{cm}cm {"ok" if n > nb else "none"} {(time.monotonic()-t):.2f}s')

    def turn_wait(self, deg, timeout=6.0):
        before = self.printed
        self.send(TURN_ANGLE, deg, f'TURN_ANGLE {deg}')
        t = time.monotonic()
        while time.monotonic() - t < timeout:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.printed is not None and before is not None:
                if abs((self.printed - before + 180) % 360 - 180) >= abs(deg) - 1:
                    break
        after = self.printed
        self.p('turn', f'{deg:+d} {before}->{after} delta={(after - before + 180) % 360 - 180 if None not in (before, after) else None}')

    def hold(self, straight, turn, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.send(STRAIGHT, straight, f'hold straight={straight} turn={turn}')
            self.pub.publish(Command(command=TURN, value=turn))
            rclpy.spin_once(self, timeout_sec=0.01)
            time.sleep(0.03)
        self.pub.publish(Command(command=STOP, value=0))


def main():
    rclpy.init()
    n = Diag()
    n.spin(1.0)
    n.dist_wait(-5)
    n.spin(0.5)
    n.dist_wait(5)
    n.spin(0.5)
    n.turn_wait(-2)
    n.turn_wait(2)
    n.turn_wait(6)
    n.spin(0.5)
    n.hold(100, 0, 1.5)
    n.p('mark', 'forward 1.5s done')
    n.spin(1.0)
    n.hold(-100, 0, 1.5)
    n.p('mark', 'backward 1.5s done')
    n.spin(1.0)
    n.hold(0, 60, 1.0)
    n.p('mark', 'turn right 1s done')
    n.spin(1.0)
    n.send(STOP, 0, 'STOP')
    n.spin(1.0)
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
