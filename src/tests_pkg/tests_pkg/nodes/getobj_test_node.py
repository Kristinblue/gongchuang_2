"""复用正式任务的 TaskNode / Task 逻辑，单独测试 search → track → grab 闭环。"""
import time

from action_pkg.nodes.task_node import TaskNode
from action_pkg.task_controller import GRAB_CLOSED, STOP

from ..utils.runner import run_node


class GetObjTest(TaskNode):
    """脱离比赛开局打散与安全区投放，直接复用正式任务链路验证搜寻、追踪和抓取。"""

    def __init__(self):
        super().__init__(
            'getobj_test_node',
            service_prefix='getobj_test',
            default_first=False,
            enable_delivery=False,
        )

    def can_start(self):
        """无需设置红蓝方；串口打开、收到新检测帧且当前未在运行即可启动或再来一轮。"""
        return (
            self.serial_open
            and self.task.state in (STOP, GRAB_CLOSED)
            and time.monotonic() - self.last_frame <= self.vision_timeout_s
            and (not self.use_sim_clock or time.monotonic() - self.sim_clock_at <= 1.2)
        )

    def try_start(self):
        """清空上一轮残留跳过点与夹爪状态，直接从 search 阶段启动。"""
        if not self.can_start():
            return False
        self.task.go_to.first = self.task.go_to.config.get('first', False)
        self.task.go_to.skip_point = None
        self.task.go_to.skip_name = None
        self.task.go_to.skip_until = float('-inf')
        self.task.grabber.reset()
        self.task.start('search')
        self.publish_status()
        return True

    def start(self, request, response):
        """ROS 服务回调：启动搜寻追踪抓取测试。"""
        response.success = self.try_start()
        if not response.success:
            response.message = '需打开串口、有新检测帧且测试未在运行中'
        return response


def main():
    run_node(GetObjTest)
