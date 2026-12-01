#!/usr/bin/env python3
"""量连续转向（命令 02）的可靠性和角速度。

用法：python3 diag_turndef.py [转向值] [脉冲秒] [次数]
每脉冲：发 02 值并保持，然后 STOP，记录航向变化。
"""
import datetime
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile

from robot_interfaces.msg import Command, State

TURN, STOP = 2, 8
VALUE = int(sys.argv[1]) if len(sys.argv) > 1 else 40
PULSE = float(sys.argv[2]) if len(sys.argv) > 2 else 0.5
N = int(sys.argv[3]) if len(sys.argv) > 3 else 5


class Diag(Node):
    def __init__(self):
        super().__init__('diag_turndef')
        self.pub = self.create_publisher(Command, '/robot/command', 10)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(State, '/robot/state', self.on_state, qos)
        self.angle = None
        self.t0 = time.monotonic()

    def p(self, tag, txt=''):
        wall = datetime.datetime.now().strftime('%H:%M:%S.%f')[:-3]
        print(f'{time.monotonic() - self.t0:7.3f} {wall} {tag:7s} {txt}', flush=True)

    def on_state(self, m):
        if m.angle_known:
            self.angle = m.angle_deg

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.01)

    def pulse(self, value, seconds):
        before = self.angle
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.pub.publish(Command(command=TURN, value=value))
            self.spin(0.03)
        self.pub.publish(Command(command=STOP, value=0))
        self.spin(1.2)
        after = self.angle
        delta = None if None in (before, after) else (after - before + 180) % 360 - 180
        self.p('def', f'value={value:+d} {seconds:.2f}s {before}->{after} delta={delta} rate={None if delta is None else round(abs(delta) / seconds, 1)}deg/s')


def main():
    rclpy.init()
    n = Diag()
    n.spin(1.0)
    for i in range(N):
        n.pulse(VALUE, PULSE)
        n.spin(0.5)
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
