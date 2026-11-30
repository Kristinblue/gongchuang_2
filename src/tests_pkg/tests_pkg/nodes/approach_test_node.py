"""对应原工程单项靠近测试，每帧选择指定颜色中最近的目标。"""
import math
import time

from rcl_interfaces.msg import IntegerRange, ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_srvs.srv import Trigger

from action_pkg.grab.go_to import approach_dead_zone
from robot_interfaces.msg import ApproachError, Command, Objects, State

from ..utils.runner import run_node


class ApproachTest(Node):
    """单独测目标靠近。每帧选一个目标，计算水平和前后像素误差。"""
    def __init__(self):
        super().__init__('approach_test_node')
        self.color = self.declare_parameter('color', 'orange').value
        self.x = self.declare_parameter('point.x0', 640.).value
        self.y = self.declare_parameter('point.y0', 550.).value
        tolerance_range = IntegerRange(from_value=1, to_value=32767, step=1)
        for name in ('dx_thres', 'dy_thres'):
            self.declare_parameter(name, 20, ParameterDescriptor(integer_range=[tolerance_range]))
        self.camera_deg = self.declare_parameter('camera_deg', 30).value
        self.camera_settle_ns = self.declare_parameter('camera_settle_ms', 400).value * 1_000_000
        if not all(map(math.isfinite, (self.x, self.y))):
            raise ValueError('无效参考点')
        if not 0 <= self.camera_deg <= 80 or self.camera_settle_ns < 0:
            raise ValueError('无效摄像头俯角或稳定时间')
        self.active = self.serial_open = self.halted = False
        self.last_stamp = 0
        self.last_frame = float('-inf')
        self.errors = self.create_publisher(Command, 'approach_test/command', 10)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.target = self.create_publisher(Objects, 'approach_test/target', qos)
        self.measurements = self.create_publisher(ApproachError, 'approach_test/error', 10)
        # callback：收到感知结果就算误差。默认只发调试话题，drive 打开且 start 成功后才发给串口。
        self.create_subscription(Objects, 'vision/objects', self.on_frame, qos)
        self.publish_motion = self.declare_parameter('publish_motion', False).value
        drive = self.declare_parameter('drive', False).value
        self.use_uart = drive or self.publish_motion
        if self.use_uart:
            self.robot = State()
            self.camera_sent_at = None
            self.camera_ready_after = None
            self.commands = self.create_publisher(Command, 'robot/command', 10)
            self.create_subscription(State, 'robot/state', self.robot_state,
                                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self.create_timer(.2, self.initialize_camera)
        if drive:
            self.create_service(Trigger, 'approach_test/start', self.start)
            self.create_service(Trigger, 'approach_test/stop', self.stop)
            self.create_timer(.1, self.watchdog)

    def on_frame(self, frame):
        stamp = Time.from_msg(frame.header.stamp).nanoseconds
        if stamp <= self.last_stamp or not 0 <= self.get_clock().now().nanoseconds - stamp <= 500_000_000:
            return
        if self.use_uart and (not self.serial_open or self.camera_ready_after is None or stamp < self.camera_ready_after):
            return
        self.last_stamp, self.last_frame = stamp, time.monotonic()
        self.color = self.get_parameter('color').value
        # 只选当前帧实际看到的指定颜色。用框的底边中点和参考点 (x, y) 算距离。
        candidates = (obj for obj in frame.items if obj.observed and obj.name == self.color and
                      all(map(math.isfinite, (obj.x1,obj.x2,obj.y2))))
        target = min(candidates, key=lambda obj:math.hypot((obj.x1+obj.x2)*.5-self.x, obj.y2-self.y),
                     default=None)
        dx_thres = self.get_parameter('dx_thres').value
        dy_thres = self.get_parameter('dy_thres').value
        measurement = ApproachError(header=frame.header, target_visible=target is not None, dx_thres=dx_thres, dy_thres=dy_thres)
        if target is None:
            self.measurements.publish(measurement)
            # 目标丢失时补一次停车，免得下位机一直保持上一条误差继续冲；同一次丢失只发一条。
            if not self.halted:
                self.halted = True
                self.send(Command.STOP,0)
            return
        self.halted = False
        measurement.dx_px = (target.x1 + target.x2) * .5 - self.x
        measurement.dy_px = target.y2 - self.y
        x_aligned, y_aligned = approach_dead_zone(measurement.dx_px, measurement.dy_px, dx_thres, dy_thres)
        measurement.within_tolerance = x_aligned and y_aligned
        self.target.publish(Objects(header=frame.header, items=[target]))
        self.measurements.publish(measurement)
        dx = 0 if x_aligned else measurement.dx_px
        dy = 0 if y_aligned else measurement.dy_px
        # 横向误差给转向（02），纵向误差给前后（01）。
        self.send(Command.TURN, dx)
        self.send(Command.STRAIGHT, -dy)

    def send(self, command, value):
        message = Command(command=command, value=max(-32768, min(32767, int(value))))
        self.errors.publish(message)
        if self.active or self.publish_motion:
            self.commands.publish(message)

    def robot_state(self, state):
        self.robot = state
        self.serial_open = state.open
        if not self.serial_open:
            self.camera_sent_at = self.camera_ready_after = None
            self.last_frame = float('-inf')
            if self.active:
                self.stop(None, Trigger.Response())

    def initialize_camera(self):
        """串口就绪后设置俯角，用串口节点的状态确定新画面的起算时间。"""
        if not self.serial_open or self.camera_ready_after is not None:
            return
        if self.camera_sent_at is not None and self.robot.camera_known and self.robot.camera_deg == self.camera_deg:
            changed = Time.from_msg(self.robot.camera_changed).nanoseconds
            self.camera_ready_after = max(changed, self.camera_sent_at) + self.camera_settle_ns
        elif self.commands.get_subscription_count():
            self.camera_sent_at = self.get_clock().now().nanoseconds
            self.commands.publish(Command(command=Command.CAMERA, value=self.camera_deg))

    def start(self, request, response):
        self.active = self.serial_open and time.monotonic() - self.last_frame <= .5
        response.success = self.active
        if not self.active:
            response.message = '需要打开串口并收到舵机稳定后拍摄的新检测帧'
        return response

    def stop(self, request, response):
        if self.active:
            self.send(Command.STOP,0)
        self.active = False
        response.success = True
        return response

    def watchdog(self):
        if self.active and time.monotonic() - self.last_frame > .5:
            self.stop(None, Trigger.Response())


def main():
    run_node(ApproachTest)
