"""
出发后直接前进打散物块。
初步设定离一堆物块较近的时候边前进边旋转

出发由下位机控制，给定出发区后小车走到大致两个安全区的中轴线上（与长边平行）
"""
from .utils.move_runner import MoveRunner
from .utils.my_timer import MyTimer, _ticks_ms


class InitDisributor:
    """先开到物块堆附近，再按航向和距离反馈逐步打散。"""

    def __init__(self, cmd, config=None, now_ms=_ticks_ms):
        self.cmd = cmd
        config = config or {}
        self.approach_cm = abs(int(config.get('approach_cm', 80)))
        self.angle = config.get('angle', 0)
        self.red_to_blue_deg = int(config.get('red_to_blue_deg', 0)) % 360
        self.timer = MyTimer(now_ms)
        self.runner = MoveRunner(cmd, now_ms=now_ms)
        self.reset()

    @staticmethod
    def _drive(name: str, cm: int):
        """构造定距直行步骤。"""
        return (name, 'drive', cm, max(5000, 3000 + abs(cm) * 150))

    @staticmethod
    def _turn(name: str, deg: int):
        """构造定角转向步骤。"""
        return (name, 'turn', deg, 3000 + abs(deg) * 95)

    def run(self, team):
        """一个动作到位再发下一条，最后停车并返回 True。"""
        if self.phase == 'approach':
            if not self.timer.is_running:
                self.cmd.grab(1)
                self.timer.start()
                if self.approach_cm > 0:
                    self.runner.load([self._drive('approach', self.approach_cm)])
                    self.note = f'开局定距前进 {self.approach_cm} cm'
                    return False
                self.phase, self.note = 'wait_heading', '停车等待 STM32 航向'
                self.timer.restart()
            else:
                status = self.runner.step()
                if status == 'timeout':
                    self.fail('开局前进未收到到位反馈')
                    return False
                if status == 'done':
                    self.phase, self.note = 'wait_heading', '停车等待 STM32 航向'
                    self.timer.restart()
                return False

        if self.phase == 'wait_heading':
            if self.cmd.angle is None:
                if self.timer.is_timeout(3000):
                    self.fail('等待 STM32 航向超时')
                return False
            # 按 Feedback.msg 约定：红指向蓝为 0°（逆时针增大），所以红方朝对方(蓝)为 0°，蓝方朝对方(红)为 180°。
            opponent = (self.red_to_blue_deg + (180 if team == 'blue' else 0)) % 360
            # 航向增加是逆时针，05 指令为正则顺时针。正好相反时优先右转。
            turn = (self.cmd.angle - opponent + 180) % 360 - 180
            turn = 180 if turn == -180 else round(turn)
            direction = 1 if turn >= 0 else -1
            self.runner.load([
                self._turn('face_opponent', turn),        # 1. 转正朝向对方安全区
                self._drive('push_short', 5),             # 2. 前推 5 cm
                self._turn('sweep_120', direction * 120), # 3. 扫转 120°
                self._drive('push', 15),                  # 4. 前推 15 cm
                self._turn('sweep_180', direction * 180), # 5. 扫转 180°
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
