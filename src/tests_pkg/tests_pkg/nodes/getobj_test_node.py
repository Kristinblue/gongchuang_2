"""单测 getobj：自己写 search → track → grab 的顺序，动作模块复用 action_pkg。"""
import time

from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_srvs.srv import Trigger

from action_pkg.grab.go_to import GoTo
from action_pkg.grab.grabber import Grabber
from action_pkg.task_controller import GRAB_CLOSED, STOP
from communication_pkg.my_cmd import MyCMD
from robot_interfaces.msg import Command, Feedback, MatchState, Objects, State
from vision_pkg.detect.objs import bottom_center

from ..utils.runner import run_node


class GetObjTest(Node):
    """只跑搜寻、追踪、抓取三步。

    不继承正式任务的 TaskNode，也没有开局打散、红蓝方、安全区投放和 3 分钟计时。
    GoTo 和 Grabber 仍直接复用 action_pkg 里的那份，参数读 robot.yaml 同名分组，
    这样这里调顺序、调时机都不会影响正式任务，调好后再同步回 Task。
    """

    def __init__(self):
        super().__init__('getobj_test_node')
        point = self.parameters({'x0': 640., 'y0': 630.}, 'point.')
        trans = self.parameters({
            'search_camera_1': 30, 'search_camera_2': 20, 'first': False, 'confirm_frames': 3, 'align_px': 20,
            'camera_settle_ms': 400, 'lost_move': 200, 'lost_move_ms': 1000,
            'track_gate_px': 150, 'turn_only_px': 80,
        }, 'trans.')
        trans.update(self.parameters({'dx_thres': trans['align_px'], 'dy_thres': trans['align_px']}, 'trans.'))
        trans['score'] = self.parameters({'green': 4., 'black': 4., 'orange': 2.}, 'trans.score.')
        grab = self.parameters({'width': 1280, 'height': 720, 'camera_deg': 55, 'camera_settle_ms': 700,
                                'near_camera_deg': 67, 'near_y': 575,
                                'y_min': 670, 'y_max': 710,
                                'align_px': 20, 'forward_px': 150, 'aim_forward_cm': 8,
                                'confirm_frames': 3, 'lost_frames': 8, 'settle_ms': 500,
                                'timeout_ms': 25000, 'stuck_ms': 4000, 'verify_deg': 72, 'scatter_attempts': 3,
                                'scatter_back_cm': 8, 'scatter_push_cm': 17,
                                'scatter_drive_timeout_ms': 3000}, 'grab.')
        # CameraModel 要内参，launch 从 camera_node.calibration 转成 calibration.* 传进来。
        calibration = self.parameters({
            'calib_width': 1280, 'calib_height': 720,
            'fx': 0.0, 'fy': 0.0, 'cx': 0.0, 'cy': 0.0,
            'dist_coeffs': [0.0, 0.0, 0.0, 0.0, 0.0],
            'forward_m': 0.122, 'right_m': 0.0, 'height_m': 0.149, 'pitch_offset_deg': 0.0,
        }, 'calibration.')
        trans['calibration'] = grab['calibration'] = calibration
        self.vision_timeout_s = self.declare_parameter('vision_timeout_s', .5).value
        if not 0 < self.vision_timeout_s <= 2.0:
            raise ValueError('vision_timeout_s 必须大于 0 且不超过 2 秒')
        self.cmd = MyCMD(self.create_publisher(Command, 'robot/command', 10))
        self.go_to = GoTo(point['x0'], point['y0'], grab['width'], grab['height'],
                          first=trans.get('first', False), config=trans, cmd=self.cmd)
        self.grabber = Grabber(self.cmd, point['x0'], grab)
        self.state = STOP
        self.frames = 0
        self.note = ''
        self.serial_open = False
        self.robot = State()
        self.last_frame = float('-inf')
        self.last_stamp = 0
        self.last_status = None
        state_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        frames_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        # 阶段和锁定目标沿用正式任务的话题，客户端预览不用改。
        self.match_status = self.create_publisher(MatchState, 'match/state', state_qos)
        self.target = self.create_publisher(Objects, 'task/target', frames_qos)
        self.create_subscription(State, 'robot/state', self.robot_state, state_qos)
        self.create_subscription(Feedback, 'robot/feedback', self.feedback_callback, 10)
        self.create_subscription(Objects, 'vision/objects', self.on_frame, frames_qos)
        self.create_service(Trigger, 'getobj_test/start', self.start)
        self.create_service(Trigger, 'getobj_test/stop', self.stop)
        self.create_service(Trigger, 'getobj_test/reset', self.reset)
        self.create_timer(.1, self.watchdog)
        self.publish_status()

    def parameters(self, defaults, prefix=''):
        return {name:self.declare_parameter(prefix+name,value).value for name,value in defaults.items()}

    @property
    def running(self):
        return self.state not in (STOP, GRAB_CLOSED)

    @property
    def camera_deg(self):
        """当前阶段期望的相机俯角（度）。"""
        return self.grabber.camera_deg if self.state == 'grab' else self.go_to.camera_value

    @property
    def camera_settle_ms(self):
        """当前阶段等待画面稳定的时长（毫秒）。"""
        if self.state == 'grab':
            return self.grabber.config.get('camera_settle_ms', 700)
        return self.go_to.config.get('camera_settle_ms', 400)

    def can_start(self):
        """串口打开、有新检测帧、当前没在跑，就能开始或者再来一轮。"""
        return (self.serial_open and not self.running and
                time.monotonic() - self.last_frame <= self.vision_timeout_s)

    def robot_state(self, message):
        self.robot = message
        self.serial_open = message.open
        if not self.serial_open:
            self.cmd.angle = None
            if self.running:
                self.stop_drive()
                self.state = STOP
        self.publish_status()

    def feedback_callback(self, message):
        self.cmd.read_feedback(message)
        if message.command != Feedback.START:
            return
        if message.value == 2:
            self.reset_match()
        elif message.value == 1:
            self.try_start()

    def on_frame(self, message):
        """每张新图推进一步，并把当前锁定的目标发给预览。"""
        stamp = Time.from_msg(message.header.stamp).nanoseconds
        now = self.get_clock().now().nanoseconds
        age = now - stamp
        # 过期、来自未来、或者比上一张还旧的图都不用。
        if not 0 <= age <= self.vision_timeout_s * 1e9 or stamp <= self.last_stamp:
            return
        self.last_stamp = stamp
        self.last_frame = time.monotonic() - age / 1e9
        if not self.running:
            self.publish_status()
            return
        self.frames += 1
        objs = [
            {'box':(obj.x1,obj.y1,obj.x2,obj.y2), 'name':obj.name, 'id':obj.id,
             'observed':obj.observed, 'in_safe_zone':obj.in_safe_zone, 'score':obj.score}
            for obj in message.items
        ]
        camera_ready = self._is_camera_settled(stamp, self.camera_deg, self.camera_settle_ms)
        try:
            self.step(objs, camera_ready)
        except Exception:
            self.stop_drive()
            self.state = STOP
            raise
        key = self.locked_key(camera_ready)
        selected = None
        if key is not None:
            matches = [obj for obj in message.items if (obj.name, obj.id) == key]
            selected = next((obj for obj in matches if obj.observed), matches[0] if matches else None)
        if selected is not None:
            self.target.publish(Objects(header=message.header, items=[selected]))
        self.publish_status(selected)

    def step(self, objs, camera_ready):
        """GoTo 管搜寻和追踪，追踪到位后交给 Grabber 抓取。"""
        if self.state == 'grab':
            state = self.grabber.run(objs, camera_ready)
            self.note = self.remember(self.grabber.note)
            if state == GRAB_CLOSED:
                self.stop_drive()
                self.state = GRAB_CLOSED
            elif state == 'search':
                if self.grabber.aborted_target is not None:
                    self.go_to.skip_point = bottom_center(self.grabber.aborted_target)
                    self.go_to.skip_name = self.grabber.aborted_target.get('name')
                    self.go_to.skip_until = time.monotonic() + 12.0
                    self.grabber.aborted_target = None
                self.enter_search()
            return
        # 搜寻换俯角后先等画面稳定，避免拿旧角度的图做判断。
        if self.go_to.search_step >= 0 and not camera_ready:
            return
        if self.go_to.run(objs, now=time.monotonic()):
            self.grabber.start(self.go_to.rank2_target, self.go_to.camera_value)
            self.state = 'grab'
            self.note = self.remember(self.grabber.note)
        else:
            self.state = self.go_to.state
            self.note = self.remember(self.go_to.note)

    def enter_search(self):
        """抓取放弃后回到搜寻，重新绕圈找目标。"""
        self.stop_drive()
        self.go_to.reset()
        self.state = 'search'
        self.note = self.remember(self.go_to.note)

    def locked_key(self, camera_ready=True):
        """返回当前追踪或抓取锁定的目标 (name, id)，没有就返回 None。"""
        if self.state == 'track' and self.go_to.rank2_target:
            return self.go_to.rank2_target['name'], self.go_to.rank2_target['id']
        if self.state == 'grab' and camera_ready and self.grabber.target_key:
            return self.grabber.target_key
        return None

    def publish_status(self, selected=None):
        stage = self.state
        if stage == STOP:
            stage = 'waiting_start' if self.can_start() else 'waiting_ready'
        match = MatchState(stage=stage, phase=self.grabber.phase if self.state == 'grab' else '',
                           frames=self.frames, note=self.note)
        if self.state == 'grab':
            self.grabber.fill_aim_state(match)
        if selected is not None:
            match.target_known = True
            match.target_id = selected.id
            match.target_name = selected.name
        if match != self.last_status:
            self.match_status.publish(match)
            self.last_status = match

    def try_start(self):
        """清掉上一轮的跳过点和夹爪状态，直接从搜寻开始。"""
        if not self.can_start():
            return False
        self.go_to.first = self.go_to.config.get('first', False)
        self.go_to.skip_point = None
        self.go_to.skip_name = None
        self.go_to.skip_until = float('-inf')
        self.go_to.reset()
        self.grabber.reset()
        self.state = 'search'
        self.frames = 0
        self.publish_status()
        return True

    def start(self, request, response):
        """ROS 服务回调：启动搜寻追踪抓取测试。"""
        response.success = self.try_start()
        if not response.success:
            response.message = '需打开串口、有新检测帧且测试未在运行中'
        return response

    def stop(self, request, response):
        response.success = True
        self.stop_drive()
        self.state = STOP
        self.publish_status()
        return response

    def reset(self, request, response):
        response.success = True
        response.message = '已复位，等待启动'
        self.reset_match()
        return response

    def reset_match(self):
        """清空本轮进度，要求复位之后再有新图才能启动。"""
        self.stop_drive()
        self.state = STOP
        self.go_to.reset()
        self.go_to.skip_point = None
        self.go_to.skip_name = None
        self.go_to.skip_until = float('-inf')
        self.grabber.reset()
        self.frames = 0
        self.last_stamp = self.get_clock().now().nanoseconds
        self.last_frame = float('-inf')
        self.publish_status()

    def watchdog(self):
        """检测画面超时就停车，避免拿着旧图继续动。"""
        if self.running and time.monotonic() - self.last_frame > self.vision_timeout_s:
            self.get_logger().warning('[GetObjTest] 检测画面超时，停车并等待启动')
            self.stop_drive()
            self.state = STOP
        self.publish_status()

    def stop_drive(self):
        """只发停车，不碰夹爪和相机角度。"""
        self.cmd.move_stop()

    def close(self):
        """结束测试节点时停车，串口由 serial_node 释放。"""
        self.stop_drive()

    def _is_camera_settled(self, capture_ns, target_deg, settle_ms):
        return (self.robot.camera_known and self.robot.camera_deg == target_deg and
                capture_ns >= Time.from_msg(self.robot.camera_changed).nanoseconds + settle_ms * 1_000_000)

    def remember(self, text):
        """只打印变化的说明。"""
        if text != self.note:
            print('[GetObjTest] ' + text)
        return text


def main():
    run_node(GetObjTest)
