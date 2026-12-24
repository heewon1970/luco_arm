"""MoveIt 관절 목표 실행과 IK 후보 선택. 좌표 인식과 파지 순서는 미션이 결정한다."""
import time

import numpy as np
from action_msgs.msg import GoalStatus
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from luco_arm_common import arm_config
from luco_arm_common.gravity import GravityModel
from luco_arm_grasp.mission_base import Fail


class CandidateFailure(Fail):
    """다른 목표 자세로 해결할 수 있는 계획 단계의 실패."""


class ArmMotion:
    def __init__(self, mission):
        self.mission = mission
        self.cfg = mission.cfg
        self.vel_scale = self._scale('velocity_scale')
        self.accel_scale = self._scale('acceleration_scale')
        self.plan_time = mission.param('planning_time', 5.0)
        self.step_timeout = mission.param('step_timeout', 30.0)
        self.loaded = False
        self.kin = None
        self.grav = None
        self.urdf = None
        self.move_group = ActionClient(mission, MoveGroup, '/move_action')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        mission.create_subscription(String, '/robot_description', self.on_description, latched)

    def _scale(self, name):
        default = self.cfg[name]
        if type(default) not in (int, float) or not 0 < default <= 1:
            raise ValueError(f'arm.yaml: {name}은 0 초과 1 이하의 숫자여야 합니다')
        value = self.mission.param(name, float(default))
        if not 0 < value <= 1:
            raise ValueError(f'{name}은 0 초과 1 이하여야 합니다')
        return float(value)

    def solutions(self, target, reference):
        return sorted(self.kin.ik_analytic_all(target), key=lambda q: np.abs(q - reference).sum())

    def on_description(self, msg):
        try:
            self.kin = arm_config.kinematics(self.cfg, msg.data)
            model = GravityModel(msg.data, self.cfg['base_link'], self.cfg['arm_joints'])
            self.grav = arm_config.GravityCompensation(self.cfg, model)
            self.urdf = msg.data
        except ValueError as e:
            self.mission.get_logger().error(f'kinematics setup failed: {e}')

    def q_now(self):
        values = self.mission.js.read(self.cfg['arm_joints'], brief=True)
        if values is None:
            raise Fail('팔 관절 상태 누락, 만료 또는 비정상')
        return np.array(values)

    _last_move_end = None

    def settle(self):
        """최근 정지 이력을 사용하되 이전 이동 종료 이후의 피드백을 반드시 포함한다."""
        start = time.monotonic()
        while True:
            self.mission.require_feedback(waiting=True)
            if time.monotonic() - start >= self.cfg['settle_timeout']:
                raise Fail('팔 정지 확인 시간 초과')
            if self.mission.js.arm_settled(after=self._last_move_end):
                return
            yield None

    def move(self, q, what, *, replan=False):
        """MoveIt 관절 목표로 계획 + 실행. q 는 원하는 관절각 -> 처질 만큼 올린 각도(중력 보정, 텔레옵과 같음)로 보냄."""
        if self.grav is None:
            raise Fail('중력 보정 모델 초기화 실패')
        q = self.grav.to_motor(q, self.loaded)
        if not np.all((self.kin.lower <= q) & (q <= self.kin.upper)):
            raise CandidateFailure(f'{what}: 보정 후 관절 한계 초과')
        yield from self.mission.wait(self.move_group.server_is_ready, 'MoveIt(/move_action) 연결', 5.0)
        yield from self.settle()
        deadline = time.monotonic() + self.step_timeout
        goal = self._goal(q)
        # 첫 시도 시점의 epoch 을 끝까지 유지: 재계획 전에 생긴 끊김도 운반 중 파지 재확인 대상
        # (epoch 은 settle_max_gap 보다 긴 끊김만 셈, mission_base.feedback_epoch)
        first = self.mission.feedback_epoch()
        replans = 0
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise Fail(f'{what}: 이동 시간 초과')
            epoch = self.mission.feedback_epoch()
            res = yield from self.mission.action(
                self.move_group, goal, what, remaining, move=True, replan=replan)
            self._last_move_end = time.monotonic()
            if res is not None:
                break
            yield from self.settle()
            if self.mission.feedback_epoch()[1] != epoch[1]:
                raise Fail(f'{what}: 관절 피드백 만료')
            replans += 1
            if replans > self.cfg['replan_max']:
                raise Fail(f"{what}: 재계획 횟수 초과 ({self.cfg['replan_max']}회)")
            goal = self._goal(q)
            start = goal.request.start_state
            start.is_diff = True
            start.joint_state.name = list(self.cfg['arm_joints'])
            start.joint_state.position = self.q_now().tolist()
            self.mission.get_logger().info(f'{what}: 통신 복구, 현재 관절 위치에서 재계획 ({replans}회)')
        try:
            yield from self._check_result(res, what, first)
        except CandidateFailure as e:
            # 이미 움직인 뒤라 다른 IK 해(전혀 다른 자세)로 넘어가지 않고 멈춘다
            if replans:
                raise Fail(f'{e} (재계획 후)') from e
            raise

    def _goal(self, q):
        goal = MoveGroup.Goal()
        r = goal.request
        r.group_name = 'arm'
        r.num_planning_attempts = 3
        r.allowed_planning_time = float(self.plan_time)
        r.max_velocity_scaling_factor = self.vel_scale
        r.max_acceleration_scaling_factor = self.accel_scale
        c = Constraints()
        for j, v in zip(self.cfg['arm_joints'], q):
            c.joint_constraints.append(JointConstraint(joint_name=j, position=float(v), tolerance_above=0.001,
                                                       tolerance_below=0.001, weight=1.0))
        r.goal_constraints = [c]
        goal.planning_options.plan_only = False
        return goal

    def _check_result(self, res, what, epoch):
        code = res.result.error_code.val
        if res.status == GoalStatus.STATUS_CANCELED:
            raise Fail(f'{what}: MoveIt 취소됨')
        if code in (MoveItErrorCodes.PLANNING_FAILED, MoveItErrorCodes.GOAL_IN_COLLISION,
                    MoveItErrorCodes.GOAL_CONSTRAINTS_VIOLATED, MoveItErrorCodes.NO_IK_SOLUTION):
            raise CandidateFailure(f'{what}: MoveIt error {code}')
        if code != MoveItErrorCodes.SUCCESS or res.status != GoalStatus.STATUS_SUCCEEDED:
            raise Fail(f'{what}: MoveIt error {code}')

        # 이동 전 캐시나 일시적인 NaN으로 다음 동작을 결정하지 않는다.
        names = self.cfg['arm_joints'] + [self.cfg['gripper_joint']]
        timeout = self.cfg['joint_state_timeout']
        deadline = self._last_move_end + timeout
        while time.monotonic() <= deadline:
            if self.mission.js.read(names, after=self._last_move_end) is not None:
                if self.loaded and epoch[1] != self.mission.feedback_epoch()[1]:
                    raise Fail(f"{what}: 운반 중 관절 피드백 만료")
                if self.loaded and epoch != self.mission.feedback_epoch():
                    yield from self.mission.gripper.confirm(True)
                return
            if time.monotonic() >= deadline:
                break
            yield None
        raise Fail(f'{what}: MoveIt 완료 후 새 관절 피드백 대기 시간 초과 ({timeout:g} s)')

    def move_any(self, sols, what, *, replan=False):
        """IK 해를 가까운 순으로 시도 (MoveIt 이 충돌 등으로 거부하면 다음 해)."""
        err = Fail(f'{what}: IK 해 없음 (닿지 않음)')
        for i, q in enumerate(sols):
            try:
                yield from self.move(q, what if i == 0 else f'{what} (해 {i + 1})', replan=replan)
                return q
            except CandidateFailure as e:
                err = e
                self.mission.get_logger().warn(f'{e}' + (', 다음 해로' if i + 1 < len(sols) else ''))
        raise err
