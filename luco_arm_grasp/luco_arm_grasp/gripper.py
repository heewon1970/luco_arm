"""그리퍼 액션 실행 및 닫힘 각도 기반 파지 판정."""
import time

from action_msgs.msg import GoalStatus
from control_msgs.action import ParallelGripperCommand
from rclpy.action import ActionClient

from luco_arm_grasp.mission_base import Fail


class Gripper:
    def __init__(self, mission):
        self.mission = mission
        self.cfg = mission.cfg
        self.check_grip = mission.param('check_grip', True)
        self.grip_min = mission.param('grip_min', self.cfg['grip_min'])
        self.grip_max = mission.param('grip_max', self.cfg['grip_max'])
        self.require_stalled = mission.param('require_stalled', self.cfg['require_stalled'])
        self.client = ActionClient(mission, ParallelGripperCommand, '/gripper_controller/gripper_cmd')

    def open(self, what):
        yield from self.command(self.cfg['gripper_open'], what, closing=False)

    def close(self, what):
        yield from self.command(self.cfg['gripper_closed'], what, closing=True)

    def command(self, position, what, closing):
        yield from self.mission.wait(self.client.server_is_ready, '그리퍼 액션 연결', 5.0)
        goal = ParallelGripperCommand.Goal()
        goal.command.name = [self.cfg['gripper_joint']]
        goal.command.position = [float(position)]
        res = yield from self.mission.action(self.client, goal, what, 10.0)
        # 접촉으로 목표에 못 간 경우에만 각도 검사로 추가 확인한다.
        contact = (closing and self.check_grip and res.status == GoalStatus.STATUS_ABORTED
                   and res.result.stalled and not res.result.reached_goal)
        if res.status != GoalStatus.STATUS_SUCCEEDED and not contact:
            raise Fail(f'{what}: 그리퍼 액션 실패 ({res.status})')
        if closing and not self.check_grip:
            return
        if closing and self.require_stalled and (not res.result.stalled or res.result.reached_goal):
            raise Fail(f'상자를 못 쥠 (stalled={res.result.stalled}, reached_goal={res.result.reached_goal})')
        yield from self.confirm(closing)

    def confirm(self, closing):
        start = after = time.monotonic()
        low = high = None
        while True:
            yield None
            self.mission.require_feedback()
            now = time.monotonic()
            if now - start >= 2.0:
                raise Fail('상자를 못 쥠 (안정된 파지각 미확인)' if closing else '그리퍼 열림 미확인')
            values = self.mission.js.read([self.cfg['gripper_joint']], after=after)
            if values is None:
                continue
            g, = values
            valid = (self.grip_min <= g <= self.grip_max if closing else
                     abs(g - self.cfg['gripper_open']) <= self.cfg['grip_release_tolerance'])
            if not valid:
                low = high = None
            elif (low is None or now - after >= self.mission.js.timeout
                  or max(high, g) - min(low, g) > self.cfg['grip_stable_tolerance']):
                low, high, since = g, g, now
            elif now - since >= self.cfg['grip_stable_time']:
                return
            else:
                low, high = min(low, g), max(high, g)
            after = now
