#!/usr/bin/env python3
"""连发同样的 TURN_ANGLE，看是否交替生效。

用法：python3 diag_repeat.py [角度] [次数] [stop]
带 stop 时每条命令前先发一次 STOP 再等 0.6 s，用来看 STOP 是否影响转向。
"""
import datetime
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile

from robot_interfaces.msg import Command, State

TURN_ANGLE, STOP = 5, 8
DEG = int(sys.argv[1]) if len(sys.argv) > 1 else 20
N = int(sys.argv[2]) if len(sys.argv) > 2 else 10
PRE_STOP = len(sys.argv) > 3 and sys.argv[3] == 'stop'


class Diag(Node):
    def __init__(self):
        super().__init__('diag_repeat')
        self.pub = self.create_publisher(Command, '/robot/command', 10)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(State, '/robot/state', self.on_state, qos)
        self.angle = None
        self.t0 = time.monotonic()

    def p(self, tag, txt=''):
        wall = datetime.datetime.now().strftime('%H:%M:%S.%f')[:-3]
        print(f'{time.monotonic() - self.t0:7.3f} {wall} {tag:8s} {txt}', flush=True)

    def on_state(self, m):
        if m.angle_known:
            self.angle = m.angle_deg

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)


def main():
    rclpy.init()
    n = Diag()
    n.spin(1.0)
    for i in range(N):
        if PRE_STOP:
            n.pub.publish(Command(command=STOP, value=0))
            n.spin(0.6)
        before = n.angle
        n.pub.publish(Command(command=TURN_ANGLE, value=DEG))
        n.spin(2.5)
        after = n.angle
        delta = None if None in (before, after) else (after - before + 180) % 360 - 180
        n.p('turn', f'{i + 1}/{N} cmd={DEG:+d} stop={PRE_STOP} {before}->{after} delta={delta}')
        n.spin(1.0)
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
