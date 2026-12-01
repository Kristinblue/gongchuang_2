"""定距直行、相对转向与延时开爪的通用动作序列执行器。"""

from .my_timer import MyTimer, _ticks_ms


class MoveRunner:
    """按顺序执行动作步骤，每步收到下位机到位反馈后再切换下一步。"""

    def __init__(self, cmd, now_ms=_ticks_ms, allow_heading_goal: bool = False) -> None:
        """初始化动作序列执行器。

        Args:
            cmd: MyCMD 动作发布对象。
            now_ms: 毫秒单调时钟回调，仿真可注入物理时钟。
            allow_heading_goal: 转向超过 500 ms 后是否允许用绝对航向（3° 内）辅助判到位。
        """
        self.cmd = cmd
        self.timer = MyTimer(now_ms)
        self.allow_heading_goal = allow_heading_goal
        self.reset()

    def reset(self) -> None:
        """清空步骤队列和计时状态。"""
        self.steps = []
        self.turn_goal = None
        self.timer.reset()

    @property
    def active(self) -> bool:
        """当前是否还有待完成的步骤。"""
        return bool(self.steps)

    @property
    def current_name(self) -> str:
        """当前步骤名称；空闲时返回空字符串。"""
        return self.steps[0][0] if self.steps else ''

    @property
    def current_kind(self) -> str:
        """当前步骤类型（drive / turn / open）；空闲时返回空字符串。"""
        return self.steps[0][1] if self.steps else ''

    @property
    def current_value(self) -> int:
        """当前步骤数值；空闲时返回 0。"""
        return self.steps[0][2] if self.steps else 0

    def load(self, steps) -> None:
        """载入形如 (name, kind, value, timeout_ms) 的步骤序列并立即启动第一步。"""
        self.steps = list(steps)
        self.turn_goal = None
        self._dispatch_current()

    def step(self, before_next=None) -> str:
        """推进一次当前步骤检查。

        Args:
            before_next: 切换下一步前的可选检查函数 before_next(name, kind, value) -> bool；
                返回 False 时清空剩余动作并返回 'aborted'。

        Returns:
            'running'、'done'、'timeout' 或 'aborted'。
        """
        if not self.steps:
            return 'done'
        _, kind, value, timeout_ms = self.steps[0]
        if kind == 'turn':
            angle = self.cmd.angle
            ready = self.cmd.turn_done or (
                self.allow_heading_goal and abs(value) < 180
                and angle is not None and self.turn_goal is not None
                and self.timer.is_timeout(500) and abs((angle - self.turn_goal + 180) % 360 - 180) <= 3
            )
        elif kind == 'drive':
            ready = self.cmd.straight_done
        else:
            ready = self.timer.is_timeout(value)

        if not ready:
            if kind != 'open' and self.timer.is_timeout(timeout_ms):
                return 'timeout'
            return 'running'

        self.steps.pop(0)
        if self.steps and before_next is not None:
            next_name, next_kind, next_val, _ = self.steps[0]
            if not before_next(next_name, next_kind, next_val):
                self.steps.clear()
                return 'aborted'
        self._dispatch_current()
        return 'running' if self.steps else 'done'

    def _dispatch_current(self) -> None:
        self.cmd.move_stop()
        self.timer.restart()
        if not self.steps:
            return
        _, kind, value, _ = self.steps[0]
        if kind == 'turn':
            angle = self.cmd.angle
            self.turn_goal = None if angle is None else (angle - value) % 360
            self.cmd.move_turn_angle(value)
        elif kind == 'drive':
            self.cmd.move_straight_dis(value)
        elif kind == 'open':
            self.cmd.grab(0)
