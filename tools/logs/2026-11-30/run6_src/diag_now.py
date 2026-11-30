#!/usr/bin/env python3
"""看串口收发与底盘响应：依次发相机、3cm 直行、20 度转向，打印收发帧。

用法：python3 diag_now.py [直行cm] [转向deg]
"""
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile

from robot_interfaces.msg import Command, Feedback, SerialFrame, State

STRAIGHT_DIS, CAMERA, TURN_ANGLE, STOP = 7, 4, 5, 8
CM = int(sys.argv[1]) if len(sys.argv) > 1 else 3
DEG = int(sys.argv[2]) if len(sys.argv) > 2 else 20


class Diag(Node):
    def __init__(self):
        super().__init__('diag_now')
        self.pub = self.create_publisher(Command, '/robot/command', 10)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(State, '/robot/state', self.on_state, qos)
        self.create_subscription(Feedback, '/robot/feedback', self.on_fb, 50)
        self.create_subscription(SerialFrame, '/robot/serial_frames', self.on_frame, 100)
        self.t0 = time.monotonic()

    def p(self, tag, txt=''):
        print(f'{time.monotonic() - self.t0:7.3f} {tag:9s} {txt}', flush=True)

    def on_state(self, m):
        self.p('state', f'open={m.open} team={m.team!r} cam={m.camera_deg}/{m.camera_known} ang={m.angle_deg}/{m.angle_known}')

    def on_fb(self, m):
        self.p('fb_rx', f'cmd={m.command} val={m.value}')

    def on_frame(self, m):
        self.p('frame_tx' if m.tx else 'frame_rx', ' '.join(f'{b:02X}' for b in m.data))

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def send(self, cmd, val, tag):
        self.p('send', f'{tag} (cmd={cmd} val={val})')
        self.pub.publish(Command(command=cmd, value=val))


def main():
    rclpy.init()
    n = Diag()
    n.spin(1.0)
    n.send(CAMERA, 30, 'camera 30')
    n.spin(1.5)
    n.send(STRAIGHT_DIS, CM, f'straight {CM}cm')
    n.spin(5.0)
    n.send(TURN_ANGLE, DEG, f'turn {DEG}deg')
    n.spin(5.0)
    n.send(STOP, 0, 'stop')
    n.spin(1.0)
    n.send(CAMERA, 0, 'camera 0')
    n.spin(1.5)
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
