"""
出发后直接前进打散物块。
初步设定离一堆物块较近的时候边前进边旋转

出发由下位机控制，给定出发区后小车走到大致两个安全区的中轴线上（与长边平行）
"""
#第一个塞到y分量的，负数就是往前
#第二个赛道x分量控制转向。这里我们搭配出一个比较合适的打散方法
BASE_FORWARD = -100

from .utils.move_runner import MoveRunner
from .utils.my_timer import MyTimer, _ticks_ms


class InitDisributor:
    """先开到物块堆附近，再按航向和距离反馈逐步打散。"""

    def __init__(self, cmd, config=None, now_ms=_ticks_ms):
        self.cmd = cmd
        config = config or {}
        self.base_forward = -abs(int(config.get('base_forward', BASE_FORWARD)))
        self.move_ms = config.get('move_ms', 5000)
        self.angle = config.get('angle', 0)
        self.red_home_deg = config.get('red_home_deg', 0)
        self.timer = MyTimer(now_ms)
        self.runner = MoveRunner(cmd, now_ms=now_ms)
        self.reset()

    def run(self, team):
        """一个动作到位再发下一条，最后停车并返回 True。"""
        if not self.timer.is_running:
            self.cmd.grab(1)
            self.timer.start()
        if self.phase == 'approach':
            if not self.timer.is_timeout(self.move_ms):
                # 配置沿用原来的负值前进，发送时转换为正值前进。
                self.cmd.move_straight(-self.base_forward)
                self.note = '前进到物块堆附近'
                return False
            self.cmd.move_stop()
            self.phase, self.note = 'wait_heading', '停车等待 STM32 航向'
            self.timer.restart()

        if self.phase == 'wait_heading':
            if self.cmd.angle is None:
                if self.timer.is_timeout(3000):
                    self.fail('等待 STM32 航向超时')
                return False
            home = self.red_home_deg + (180 if team == 'blue' else 0)
            opponent = (home + 180) % 360
            # 航向增加是逆时针，05 指令为正则顺时针。正好相反时优先右转。
            turn = (self.cmd.angle - opponent + 180) % 360 - 180
            turn = 180 if turn == -180 else round(turn)
            direction = 1 if turn >= 0 else -1
            self.runner.load([
                ('face_opponent', 'turn', turn, 3000 + abs(turn) * 95),
                ('push_short', 'drive', 5, 5000),
                ('sweep_120', 'turn', direction * 120, 3000 + 120 * 95),
                ('push', 'drive', 15, 5000),
                ('sweep_180', 'turn', direction * 180, 3000 + 180 * 95),
            ])
            self._sync_runner_note()
            return False

        if not self.runner.active:
            return self.done
        current = self.runner.current_name
        status = self.runner.step()
        if status == 'timeout':
            self.fail(f'开局打散 {current} 未收到到位反馈')
            return False
        self._sync_runner_note()
        return self.done

    def _sync_runner_note(self):
        if not self.runner.active:
            self.done, self.note = True, '开局打散结束'
            return
        self.phase = self.runner.current_name
        self.note = f'开局打散 {self.phase} {self.runner.current_value}'

    def fail(self, note):
        self.runner.reset()
        self.cmd.move_stop()
        self.failed, self.note = True, note

    def reset(self):
        """重置开局步骤和计时。"""
        self.phase, self.done, self.failed = 'approach', False, False
        self.note = '准备初次打散'
        self.runner.reset()
        self.timer.reset()
