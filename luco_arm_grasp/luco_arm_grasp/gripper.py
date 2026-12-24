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
        # 미션 종료 후 열기 전용 (미션의 목표 추적·취소와 섞이지 않게 따로 둠)
        self.idle_client = ActionClient(mission, ParallelGripperCommand, '/gripper_controller/gripper_cmd')

    def open_idle(self):
        """미션이 끝났을 때(성공·실패·취소) 그리퍼를 엶. 운반 중(loaded)이면 상자를 떨어뜨리므로 안 엶.

        loaded 전(접근·하강·닫기 단계)에는 상자가 아직 바닥에 있어 열어도 됨. 결과는 기다리지 않음.
        목표가 열림이 아니면 그리퍼가 낮은 전류(hold)로 안 내려가 떨림 (2026-12-24).
        """
        if self.mission.motion.loaded:
            self.mission.get_logger().info('미션 종료: 상자를 들고 있어 그리퍼를 열지 않음')
            return
        if not self.idle_client.server_is_ready():
            self.mission.get_logger().warn('미션 종료: 그리퍼 액션 서버 없음, 열기 생략')
            return
        goal = ParallelGripperCommand.Goal()
        goal.command.name = [self.cfg['gripper_joint']]
        goal.command.position = [float(self.cfg['gripper_open'])]
        self.idle_client.send_goal_async(goal)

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
        if not closing:
            yield from self._confirm_open()
            return
        self.mission.grip_samples = []
        try:
            yield from self._confirm_grip()
        finally:
            self.mission.grip_samples = None

    def _confirm_grip(self):
        start = last = time.monotonic()
        timeout = self.cfg['grip_confirm_timeout']
        duration = self.cfg['grip_stable_time']
        gap = self.cfg['settle_max_gap']
        epoch = self.mission.feedback_epoch()
        low = high = angle = None
        continuous = start
        while True:
            yield None
            now = time.monotonic()
            for stamp, current, angle in self.mission.grip_samples:
                if current != epoch or stamp - last > gap:
                    low = None
                    continuous = stamp
                last, epoch = stamp, current
                if not self.grip_min <= angle <= self.grip_max:
                    low = None
                elif low is None or max(high, angle) - min(low, angle) > self.cfg['grip_stable_tolerance']:
                    low = high = angle
                    since = stamp
                else:
                    low, high = min(low, angle), max(high, angle)
            self.mission.grip_samples.clear()
            fresh = epoch == self.mission.feedback_epoch() and now - last <= gap
            if now - last >= self.mission.js.timeout or now - start >= timeout:
                if not fresh or angle is None or last - continuous < duration:
                    raise Fail('파지 확인 통신 장애: 관절 피드백 만료 또는 복구 후 연속 수신 부족')
                raise Fail(f'상자를 못 쥠 (안정된 파지각 미확인, 마지막 각도 {angle:.4f} rad)')
            if fresh and low is not None and last - since >= duration:
                return

    def _confirm_open(self):
        start = after = time.monotonic()
        low = high = None
        epoch = self.mission.feedback_epoch()   # settle_max_gap 보다 긴 끊김만 다시 셈
        while True:
            yield None
            self.mission.require_feedback(waiting=True)
            if epoch != self.mission.feedback_epoch():
                low = high = None
                epoch = self.mission.feedback_epoch()
            now = time.monotonic()
            if now - start >= 2.0:
                raise Fail('그리퍼 열림 미확인')
            values = self.mission.js.read([self.cfg['gripper_joint']], after=after)
            if values is None:
                continue
            g, = values
            if abs(g - self.cfg['gripper_open']) > self.cfg['grip_release_tolerance']:
                low = high = None
            elif (low is None or now - after >= self.mission.js.timeout
                  or max(high, g) - min(low, g) > self.cfg['grip_stable_tolerance']):
                low, high, since = g, g, now
            elif now - since >= self.cfg['grip_stable_time']:
                return
            else:
                low, high = min(low, g), max(high, g)
            after = now
