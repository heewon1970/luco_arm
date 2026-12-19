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
        # MoveIt 속도·가속도 배율 (joint_limits 1.0 rad/s, 2.0 rad/s^2 에 곱함).
        # 2026-12-19 실물: 0.5 는 가속 때 전류가 튀어 통신이 2.04 s 끊김 (error_timeout 2 s 초과) -> 0.3.
        # 끊김 원인(전원·통신선)을 고치기 전에는 올리지 말 것
        self.vel_scale = mission.param('velocity_scale', 0.3)
        self.plan_time = mission.param('planning_time', 5.0)
        self.step_timeout = mission.param('step_timeout', 30.0)
        self.loaded = False
        self.kin = None
        self.grav = None
        self.move_group = ActionClient(mission, MoveGroup, '/move_action')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        mission.create_subscription(String, '/robot_description', self.on_description, latched)

    def solutions(self, target, reference):
        return sorted(self.kin.ik_analytic_all(target), key=lambda q: np.abs(q - reference).sum())

    def on_description(self, msg):
        try:
            self.kin = arm_config.kinematics(self.cfg, msg.data)
            model = GravityModel(msg.data, self.cfg['base_link'], self.cfg['arm_joints'])
            self.grav = arm_config.GravityCompensation(self.cfg, model)
        except ValueError as e:
            self.mission.get_logger().error(f'kinematics setup failed: {e}')

    def q_now(self):
        values = self.mission.js.read(self.cfg['arm_joints'])
        if values is None:
            raise Fail('팔 관절 상태 누락, 만료 또는 비정상')
        return np.array(values)

    def settle(self, tol=0.003, ticks=3, timeout=3.0):
        """새로 수신한 관절 상태로만 정지를 확인한다."""
        prev = self.q_now()
        start = after = time.monotonic()
        still = 0
        while still < ticks:
            yield None
            if time.monotonic() - start >= timeout:
                raise Fail('팔 정지 확인 시간 초과')
            values = self.mission.js.read(self.cfg['arm_joints'], after=after)
            if values is None:
                self.mission.require_feedback()
                continue
            q = np.array(values)
            after = time.monotonic()
            still = still + 1 if np.max(np.abs(q - prev)) <= tol else 0
            prev = q

    def move(self, q, what):
        """MoveIt 관절 목표로 계획 + 실행. q 는 원하는 관절각 -> 처질 만큼 올린 각도(중력 보정, 텔레옵과 같음)로 보냄."""
        if self.grav is None:
            raise Fail('중력 보정 모델 초기화 실패')
        q = q - self.grav.offset(q, self.loaded)
        if not np.all((self.kin.lower <= q) & (q <= self.kin.upper)):
            raise CandidateFailure(f'{what}: 보정 후 관절 한계 초과')
        yield from self.mission.wait(self.move_group.server_is_ready, 'MoveIt(/move_action) 연결', 5.0)
        yield from self.settle()
        goal = MoveGroup.Goal()
        r = goal.request
        r.group_name = 'arm'
        r.num_planning_attempts = 3
        r.allowed_planning_time = float(self.plan_time)
        r.max_velocity_scaling_factor = r.max_acceleration_scaling_factor = float(self.vel_scale)
        c = Constraints()
        for j, v in zip(self.cfg['arm_joints'], q):
            c.joint_constraints.append(JointConstraint(joint_name=j, position=float(v), tolerance_above=0.001,
                                                       tolerance_below=0.001, weight=1.0))
        r.goal_constraints = [c]
        goal.planning_options.plan_only = False
        res = yield from self.mission.action(self.move_group, goal, what, self.step_timeout)
        code = res.result.error_code.val
        if res.status == GoalStatus.STATUS_CANCELED:
            raise Fail(f'{what}: MoveIt 취소됨')
        if code in (MoveItErrorCodes.PLANNING_FAILED, MoveItErrorCodes.GOAL_IN_COLLISION,
                    MoveItErrorCodes.GOAL_CONSTRAINTS_VIOLATED, MoveItErrorCodes.NO_IK_SOLUTION):
            raise CandidateFailure(f'{what}: MoveIt error {code}')
        if code != MoveItErrorCodes.SUCCESS or res.status != GoalStatus.STATUS_SUCCEEDED:
            raise Fail(f'{what}: MoveIt error {code}')

    def move_any(self, sols, what):
        """IK 해를 가까운 순으로 시도 (MoveIt 이 충돌 등으로 거부하면 다음 해)."""
        err = Fail(f'{what}: IK 해 없음 (닿지 않음)')
        for i, q in enumerate(sols):
            try:
                yield from self.move(q, what if i == 0 else f'{what} (해 {i + 1})')
                return q
            except CandidateFailure as e:
                err = e
                self.mission.get_logger().warn(f'{e}' + (', 다음 해로' if i + 1 < len(sols) else ''))
        raise err
