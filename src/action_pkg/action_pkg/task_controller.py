"""
这里负责整体的逻辑框架,以及各种类的构建让main看起来清爽，或者包一些别的
"""

import time

from vision_pkg.detect.objs import bottom_center
from .delivery import Delivery
from .init_dis import InitDisributor
from .grab.grabber import Grabber
from .grab.go_to import GoTo
from .utils.my_timer import MyTimer, _ticks_ms

STOP = 'stop'
GRAB_CLOSED = 'grab_closed'
INIT_DIS_TIMEOUT = 'init_dis_timeout'
MATCH_DONE = 'match_done'
MATCH_DURATION_MS = 180_000


class Task:
    """逐帧调度出发、搜寻、追踪和抓取。"""

    def __init__(self, cmd, config, now_ms=_ticks_ms):
        self.cmd = cmd
        self.team, self.note = None, ''
        point = config.get('point',{})
        self.x0, self.y0 = point.get('x0',640.), point.get('y0',630.)
        # Task 管阶段。InitDisributor 按动作反馈打散，GoTo 按每帧的物块位置搜寻和靠近。
        self.distributor = InitDisributor(cmd, config.get('distribute',{}), now_ms=now_ms)
        calibration = config.get('calibration')
        trans = dict(config.get('trans', {}))
        grab = dict(config.get('grab', {}))
        if calibration is not None:
            trans.setdefault('calibration', calibration)
            grab.setdefault('calibration', calibration)
        self.go_to = GoTo(self.x0, self.y0, grab.get('width', 1280), grab.get('height', 720), first=trans.get('first',True), config=trans, cmd=cmd)
        self.grabber = Grabber(cmd, self.x0, grab, now_ms=now_ms)
        delivery_cfg = dict(config.get('delivery') or {})
        deliver_enabled = delivery_cfg.get('enabled', bool(config.get('deliver', False)))
        delivery_cfg.setdefault('width', grab.get('width', 1280))
        delivery_cfg.setdefault('height', grab.get('height', 720))
        delivery_cfg.setdefault('red_to_blue_deg', config.get('distribute', {}).get('red_to_blue_deg', 0))
        if calibration is not None:
            delivery_cfg.setdefault('calibration', calibration)
        self.delivery = Delivery(cmd, delivery_cfg, now_ms=now_ms) if deliver_enabled else None
        self.state = STOP
        self.frame_count = 0
        self.match_timer = MyTimer(now_ms)

    @property
    def camera_deg(self) -> int:
        """当前阶段期望的相机俯角（度）。"""
        if self.state in ('search', 'track'):
            return self.go_to.camera_value
        if self.state == 'grab':
            return self.grabber.camera_deg
        if self.state in ('seek', 'align_zone', 'clear_check', 'deliver') and self.delivery:
            return self.delivery.camera_deg
        return self.distributor.angle

    @property
    def camera_settle_ms(self) -> int:
        """当前阶段等待相机画面稳定的时长（毫秒）。"""
        if self.state in ('search', 'track'):
            return self.go_to.config.get('camera_settle_ms', 400)
        if self.state in ('seek', 'align_zone', 'clear_check', 'deliver') and self.delivery:
            return self.delivery.settle_ms
        return self.grabber.config.get('camera_settle_ms', 700)

    @property
    def phase(self) -> str:
        """当前主阶段下的子动作标识，供预览与状态话题展示。"""
        if self.state == 'distribute':
            return self.distributor.phase
        if self.state == 'grab':
            return self.grabber.phase
        if self.state in ('clear_check', 'deliver', 'align_zone') and self.delivery:
            return self.delivery.subphase or self.delivery.clear_stage
        return ''

    def selected_key(self, camera_ready: bool = True):
        """返回当前追踪或抓取锁定的目标 (name, id)，无锁定时返回 None。"""
        if self.state == 'track' and self.go_to.rank2_target:
            return self.go_to.rank2_target['name'], self.go_to.rank2_target['id']
        if self.state == 'grab' and camera_ready:
            return self.grabber.target_key
        return None

    def start(self, initial_state='distribute'):
        """重置任务，等待新帧推进。"""
        self.frame_count = 0
        self._change_state(initial_state)
        self.match_timer.restart()

    def stop(self):
        """结束当前任务并停车。"""
        if self.state != MATCH_DONE:
            self._change_state(STOP)

    def check_match_time(self):
        if self.running and self.match_timer.is_timeout(MATCH_DURATION_MS):
            self._change_state(MATCH_DONE)
            self._note('比赛计时到 3 分钟，停车')
            return True
        return False

    @property
    def running(self):
        return self.state not in (STOP, MATCH_DONE, INIT_DIS_TIMEOUT, GRAB_CLOSED, 'delivery_timeout')

    def reset(self):
        """停车并清空上位机的本场进度。"""
        self._change_state(STOP)
        self.match_timer.reset()
        self.distributor.reset()
        self.go_to.reset()
        self.go_to.skip_point = None
        self.go_to.skip_name = None
        self.go_to.skip_until = float('-inf')
        self.grabber.reset()
        if self.delivery:
            self.delivery.reset()
        self.frame_count = 0
        self.note = ''

    def process_objects(self, objs, now=None, camera_ready=True, safety=None, now_ns=0, safety_zones=None):
        """接收当前帧的感知结果，不在任务内重新做推理。"""
        self._now = time.monotonic() if now is None else now
        if not self.running or self.check_match_time():
            return
        self.frame_count += 1
        if self.state == 'delivery_done':
            # 一趟的投放动作结束。下一趟可以选绿、黑、橙，直接搜寻。
            self.go_to.first = False
            self._change_state('search')
            return
        # 初次打散只用下位机反馈，不调用物块检测或计数。
        try:
            if self.state == 'distribute':
                done = self.distributor.run(self.team)
                self._note(self.distributor.note)
                if done:
                    self._change_state('search')
                elif self.distributor.failed:
                    self._change_state(INIT_DIS_TIMEOUT)
                return
            if self.state in ('seek', 'align_zone', 'clear_check', 'deliver'):
                state = self.delivery.run(safety, now_ns, objs=objs, camera_ready=camera_ready)
                self._note(self.delivery.note)
                if state in ('delivery_done', 'delivery_timeout'):
                    self._change_state(state)
                else:
                    self.state = state
                return
            if self.state == 'grab':
                state = self.grabber.run(objs, camera_ready, safety_zones=safety_zones)
                self._note(self.grabber.note)
                if state == GRAB_CLOSED and self.delivery:
                    self._change_state('seek')
                    self.delivery.start(self.team, self.grabber.target_key[0])
                elif state != self.state:
                    if state == 'search' and self.grabber.aborted_target is not None:
                        self.go_to.skip_point = bottom_center(self.grabber.aborted_target)
                        self.go_to.skip_name = self.grabber.aborted_target.get('name')
                        self.go_to.skip_until = self._now + 12.0
                        self.grabber.aborted_target = None
                    self._change_state(state)
                return
            # GoTo 的返回值表示有没有到位。还在运行时，用 GoTo 自己的状态更新当前阶段。
            if self.go_to.search_step >= 0 and not camera_ready:
                return
            safety_ahead = self.grabber._safety_ahead(safety_zones, .26)
            result = self.go_to.run(objs, now=self._now, safety_ahead=safety_ahead)
            if result:
                self._note(self.go_to.note)
                self.grabber.start(self.go_to.rank2_target, self.go_to.camera_value)
                self.state = 'grab'
                self._note(self.grabber.note)
            else:
                self.state = self.go_to.state
                self._note(self.go_to.note)
        except Exception:
            self.stop()
            raise

    def _change_state(self, state):
        """总控只切换任务；出发运动不再拆成几个阶段。"""
        self._stop_drive()
        self.state = state
        if state in (STOP, 'distribute'):
            self.go_to.first = self.go_to.config.get('first', True)
        if state=='distribute':
            self.distributor.reset()
        elif state=='search':
            self.go_to.reset()
            self.go_to.team = self.team

    def _stop_drive(self):
        """只停车，不自动打开或闭合夹爪。"""
        self.cmd.move_stop()

    def _note(self, text):
        """只打印变化的说明。"""
        if text != self.note:
            self.note = text
            print('[Task] '+text)

    def close(self):
        """结束任务时停车。"""
        # 这里只发停车，不关串口；串口的生命周期归 serial_node。
        self.cmd.move_stop()
