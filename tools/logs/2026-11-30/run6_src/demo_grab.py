#!/usr/bin/env python3
"""按“看-对准-开爪-小步接近-合爪-后退-复核”的顺序试抓一块橙色物块，
并把每一步的判定、坐标和时刻写进 CSV。

用法：python3 demo_grab.py 输出.csv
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
ALIGN_PX = 40          # 对准容差，比配置的 40(=2*align_px) 更宽一点
CAM_STAGES = (        # (相机角, 该角度下该走到 y 多少再换下一段)
    (25, 690),
    (55, 575),
    (67, 700),
    (72, 695),        # 72° 下画面最底行约等于爪口深处，最后蹭到 695 再合爪
)


class GrabDemo(Node):
    def __init__(self, path):
        super().__init__('grab_demo')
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

    def hold(self, straight, turn, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.send(STRAIGHT, straight)
            self.send(TURN, turn)
            rclpy.spin_once(self, timeout_sec=0.01)
            time.sleep(0.03)
        self.send(STOP, 0)

    def target(self):
        found = [o for o in self.objs if o.observed and o.name == 'orange'
                 and o.x2 > o.x1 and o.y2 > o.y1]
        if not found:
            return None
        return max(found, key=lambda o: (o.x2 - o.x1) * (o.y2 - o.y1))

    def bottom(self, o):
        return (o.x1 + o.x2) / 2.0, o.y2

    def turn_to(self, deg):
        """05 相对转角，等到航向变化接近 deg 或超时。"""
        before = self.angle
        start = time.monotonic()
        self.send(TURN_ANGLE, round(deg))
        self.log('turn', f'{deg:+.1f} from {before}')
        while time.monotonic() - start < 6.0:
            rclpy.spin_once(self, timeout_sec=0.02)
            if before is None or self.angle is None:
                continue
            delta = (self.angle - before + 180) % 360 - 180
            if abs(delta) >= abs(deg) - 1:
                break
        self.spin(0.4)
        after = self.angle
        moved = None if before is None or after is None else (after - before + 180) % 360 - 180
        self.log('turn_done', f'{before}->{after} delta={moved}')
        return moved

    def grab_run(self):
        self.log('start')
        self.send(STOP, 0)
        self.send(CAMERA, 25)
        self.spin(2.0)

        o = self.target()
        if o is None:
            self.log('abort', 'no orange target at 25deg')
            return
        x, y = self.bottom(o)
        self.log('see25', f'box=({o.x1:.0f},{o.y1:.0f},{o.x2:.0f},{o.y2:.0f}) bottom=({x:.0f},{y:.0f})')

        # 先确认转角正负：目标在左（dx<0）时应该发正角。
        sign = 1.0
        for attempt in range(3):
            o = self.target()
            if o is None:
                self.log('abort', 'lost target while aligning')
                return
            x, y = self.bottom(o)
            dx = x - CX
            self.log('align_see', f'dx={dx:.0f} sign={sign:+.0f}')
            if abs(dx) <= ALIGN_PX:
                break
            deg = math.degrees(math.atan2(dx, FX))
            cmd = max(-12.0, min(12.0, sign * deg))
            self.turn_to(cmd)
            self.spin(0.6)
            o2 = self.target()
            if o2 is None:
                continue
            dx2 = self.bottom(o2)[0] - CX
            if abs(dx2) > abs(dx) + ALIGN_PX and attempt == 0:
                self.log('sign_flip', f'dx {dx:.0f}->{dx2:.0f}')
                sign = -sign

        stage = 0
        cam, switch_y = CAM_STAGES[stage]
        self.send(CAMERA, cam)
        self.log('cam', f'{cam}')
        self.spin(2.0)
        self.send(GRAB, 0)
        self.log('claw', 'open')
        self.spin(1.0)

        for pulse in range(40):
            o = self.target()
            if o is None:
                self.send(STOP, 0)
                self.log('lost', f'stage={stage} pulse={pulse}')
                self.spin(1.0)
                o = self.target()
                if o is None:
                    if stage == 0:
                        self.log('abort', 'target lost at 25deg')
                        return
                    stage -= 1
                    self.straight_done = False
                    self.send(STRAIGHT_DIS, -4)
                    self.spin(1.2)
                    cam, switch_y = CAM_STAGES[stage]
                    self.send(CAMERA, cam)
                    self.log('back_to_stage', f'{stage} cam={cam}')
                    self.spin(2.0)
                    continue
            x, y = self.bottom(o)
            dx = x - CX
            self.log('see', f'stage={stage} pulse={pulse} cam={cam} box=({o.x1:.0f},{o.y1:.0f},{o.x2:.0f},{o.y2:.0f}) dx={dx:.0f} y={y:.0f}')
            if y >= HEIGHT - 4 or o.x2 <= 16 or o.x1 >= WIDTH - 16:
                self.log('too_close', f'x=({o.x1:.0f},{o.x2:.0f}) y2={y:.0f}')
                self.hold(-60, 0, 0.35)
                self.spin(1.2)
                continue
            if abs(dx) > ALIGN_PX:
                deg = max(-10.0, min(10.0, math.degrees(math.atan2(dx, FX))))
                self.turn_to(deg)
                self.spin(0.6)
                continue
            if y >= switch_y:
                if stage == len(CAM_STAGES) - 1:
                    self.send(STOP, 0)
                    self.spin(0.15)
                    self.send(GRAB, 1)
                    self.log('claw', f'close at ({x:.0f},{y:.0f}) dx={dx:.0f} cam={cam}')
                    break
                stage += 1
                self.send(STOP, 0)
                cam, switch_y = CAM_STAGES[stage]
                self.send(CAMERA, cam)
                self.log('cam', f'{cam} (y={y:.0f})')
                self.spin(2.0)
                continue
            # 剩得远就走快一点；最后一段只蹭一两厘米。
            remain = switch_y - y
            if stage == len(CAM_STAGES) - 1:
                speed, dur = 45, 0.15
            else:
                speed = 100 if remain > 150 else (70 if remain > 60 else 55)
                dur = 0.3
            self.hold(speed, 0, dur)
            self.spin(0.8)
        else:
            self.log('abort', 'too many pulses')
            return

        self.spin(0.8)
        self.straight_done = False
        self.send(STRAIGHT_DIS, -3)
        self.log('back', '-3cm')
        end = time.monotonic() + 5.0
        while time.monotonic() < end and not self.straight_done:
            rclpy.spin_once(self, timeout_sec=0.02)
        self.log('back_done', f'ack={self.straight_done}')

        self.send(CAMERA, 72)
        self.log('cam', '72')
        self.spin(2.0)
        in_jaw = [o for o in self.objs if o.observed and o.y2 >= 0.17 * HEIGHT
                  and o.x2 >= CX - 0.26 * WIDTH and o.x1 <= CX + 0.26 * WIDTH]
        for o in in_jaw:
            self.log('verify', f'{o.name} id={o.id} box=({o.x1:.0f},{o.y1:.0f},{o.x2:.0f},{o.y2:.0f})')
        if not in_jaw:
            self.log('verify', 'nothing in jaw')
        self.send(STOP, 0)
        self.log('done')


def main():
    rclpy.init()
    node = GrabDemo(sys.argv[1])
    try:
        node.spin(0.6)
        node.grab_run()
    finally:
        node.send(STOP, 0)
        node.spin(0.2)
        node.stream.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
