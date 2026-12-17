"""구호물품 상자 자동 파지 (Task Planner 의 GRASP_SUPPLY 단계).

태스크 플래너 약속 (lane_drive, mission.py 와 같음):
  /arm/grasp_supply/start   std_srvs/Trigger  바로 응답 (success=False 면 시작 못 함)
  /arm/grasp_supply/cancel  std_srvs/Trigger  멈춤 -> 'failed: canceled'
  /arm/grasp_supply/status  std_msgs/String   'idle' / 'running: <단계>' / 'succeeded' / 'failed: <이유>' (마지막 값 유지)

순서:
  1. 라이프사이클: box_pose_node active (카메라 모드일 때), arm_joy_teleop inactive (패드가 팔을 못 건드리게)
  2. 상자 위치: box_pose_node 의 get_pose (또는 고정 위치 fixed_box) -> TF 로 arm_base_link
  3. TCP 목표 두 개 (상자 위 grasp_pre_height, 잡는 높이 = 상자 중심 + grasp_height_offset, arm.yaml) -> 해석적 IK (해 전부, 지금 자세에서 가까운 순)
  4. 그리퍼 열기 -> MoveIt 관절 목표로 상자 위 -> 잡는 높이 -> 그리퍼 닫기 (쥐었는지 각도로 확인)
  5. MoveIt: 들기 -> ○ home -> home 자세 그대로 관절1 만 회전 -> □ place_lidar (팔을 뻗은 채 크게 돌지 않게)
     (release_at_place 면 place_drop 만큼 내려가서 그리퍼를 열고, 다시 올라와 home 으로)
  6. 끝나면(성공/실패/취소) box_pose_node inactive, arm_joy_teleop active 로 되돌림

이 노드는 기다리지(블로킹) 않음: 10 Hz tick 마다 job() 제너레이터를 한 칸씩 진행.
"""
import time

import numpy as np
import rclpy
from rclpy.time import Time
from control_msgs.action import ParallelGripperCommand
from luco_interfaces.srv import GetBoxPose
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

from luco_arm_common import arm_config
from luco_arm_common.gravity import GravityModel
from luco_arm_common.lifecycle_group import LifecycleGroup
from luco_arm_grasp.box_source import to_arm


class Fail(Exception):
    pass


class GraspSupply(Node):

    def __init__(self):
        super().__init__('grasp_supply')
        p = lambda n, d: self.declare_parameter(n, d).value  # noqa: E731
        self.box_mode = p('box_source', 'camera')            # camera: box_pose_node / fixed: fixed_box
        self.fixed_box = np.array(p('fixed_box', [-0.464, 0.0, 0.193]), float)   # base_link 기준 상자 중심 [m]
        self.class_name = p('class_name', '00_supply_box')
        self.pitch = np.radians(p('pitch_deg', 90.0))        # 90 = 바로 아래를 봄
        self.vel_scale = p('velocity_scale', 0.3)            # MoveIt 속도·가속도 비율. 0.5 는 상자를 든 팔이 0.2 rad 뒤처지고 통신이 더 오래 끊겨서 0.3 (2026-12-16)
        self.plan_time = p('planning_time', 5.0)
        # true: place_lidar(라이다 위)에 상자를 놓고 home 으로. 주행 전에 arm_hardware 가 팔을 home 으로 접고
        # 그리퍼가 닫혀 있으면 끄기를 거부하므로 상자를 쥔 채로 둘 수 없음 -> 기본 true
        self.release = p('release_at_place', True)
        self.check_grip = p('check_grip', True)              # mock 은 손가락이 끝까지 닫히니 false
        self.grip_min = p('grip_min', -1.25)                 # rad. 닫은 뒤 이보다 더 닫혔으면 = 빈손
        self.step_timeout = p('step_timeout', 30.0)          # s, 단계 하나 (MoveIt 이동 등)
        self.lc_timeout = p('lifecycle_timeout', 20.0)
        box_nodes = list(p('box_nodes', ['box_pose_node']))
        teleop_nodes = list(p('teleop_nodes', ['arm_joy_teleop']))

        self.cfg = arm_config.load()
        presets = arm_config.presets(self.cfg)
        self.home, self.place = presets['home'], presets['place_lidar']
        self.kin = None
        self.grav = None
        self.js = {}
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/robot_description', self.on_description, latched)
        self.create_subscription(JointState, '/joint_states', lambda m: self.js.update(zip(m.name, m.position)), 10)
        self.status_pub = self.create_publisher(String, '/arm/grasp_supply/status', latched)
        self.create_service(Trigger, '/arm/grasp_supply/start', self.on_start)
        self.create_service(Trigger, '/arm/grasp_supply/cancel', self.on_cancel)
        self.get_pose = self.create_client(GetBoxPose, f'/{box_nodes[0]}/get_pose') if box_nodes else None
        self.move_group = ActionClient(self, MoveGroup, '/move_action')
        self.gripper = ActionClient(self, ParallelGripperCommand, '/gripper_controller/gripper_cmd')
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        # 라이프사이클 도우미 (lane_nav 것을 luco_arm_common 에 복사). 상자 추정은 처음엔 inactive(configure 까지), 텔레옵은 active 유지
        self.lc_box = LifecycleGroup(self, box_nodes if self.box_mode == 'camera' else [])
        self.lc_teleop = LifecycleGroup(self, teleop_nodes)
        self.lc_teleop.set_target('active')

        self.job_gen = None
        self.goal_handle = None
        self.set_status('idle')
        self.create_timer(0.1, self.tick)

    # ---------------- 플래너 약속 ----------------
    def set_status(self, text):
        self.status = text
        self.status_pub.publish(String(data=text))
        # rclpy 는 한 줄에서 로그 수준을 바꿔 부르면 에러 -> warn / info 를 따로 부름
        if text.startswith('failed'):
            self.get_logger().warn(f'status: {text}')
        else:
            self.get_logger().info(f'status: {text}')

    def on_start(self, req, res):
        if self.job_gen is not None:
            res.success, res.message = False, 'already running'
        elif self.kin is None:
            res.success, res.message = False, '/robot_description 을 아직 못 받음'
        else:
            self.job_gen = self.job()
            res.success, res.message = True, 'started'
        return res

    def on_cancel(self, req, res):
        if self.job_gen is not None:
            self.finish('failed: canceled')
        res.success, res.message = True, 'canceled'
        return res

    def finish(self, status):
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
            self.goal_handle = None
        if self.job_gen is not None:
            self.job_gen.close()
            self.job_gen = None
        self.lc_box.set_target('inactive')
        self.lc_teleop.set_target('active')
        self.set_status(status)

    def tick(self):
        now = time.monotonic()
        self.lc_box.tick(now)
        self.lc_teleop.tick(now)
        if self.job_gen is None:
            return
        try:
            step = next(self.job_gen)
            if step and self.status != f'running: {step}':
                self.set_status(f'running: {step}')
        except StopIteration:
            self.job_gen = None
            self.finish('succeeded')
        except Fail as e:
            self.job_gen = None
            self.finish(f'failed: {e}')

    def on_description(self, msg):
        try:
            self.kin = arm_config.kinematics(self.cfg, msg.data)
            self.grav = GravityModel(msg.data, self.cfg['base_link'], self.cfg['arm_joints'])
        except ValueError as e:
            self.get_logger().error(f'kinematics setup failed: {e}')

    # ---------------- 기다리는 도우미 (제너레이터) ----------------
    def wait(self, cond, what, timeout):
        t0 = time.monotonic()
        while not cond():
            if time.monotonic() - t0 > timeout:
                raise Fail(f'{what} 시간 초과 ({timeout:.0f} s)')
            yield None

    def wait_future(self, fut, what, timeout):
        yield from self.wait(fut.done, what, timeout)
        if fut.result() is None:
            raise Fail(f'{what} 응답 없음')
        return fut.result()

    def q_now(self):
        return np.array([self.js[j] for j in self.cfg['arm_joints']])

    # ---------------- 동작 ----------------
    def settle(self, tol=0.003, ticks=3, timeout=3.0):
        """팔이 멈출 때까지 기다림 (0.1 s 마다 관절 변화가 tol 이하가 ticks 번 연속). 시간이 넘으면 그냥 진행.
        이전 이동이 '끝'으로 보고돼도 실제 팔은 뒤처져 따라오는 중일 수 있음 (속도 0.5 에서 최대 0.2 rad).
        그때 다음 계획을 하면 MoveIt 이 '시작점이 지금 자세와 0.01 rad 넘게 다름'(-4)으로 실행을 거부함."""
        t0, still, prev = time.monotonic(), 0, self.q_now()
        while still < ticks and time.monotonic() - t0 < timeout:
            yield None
            q = self.q_now()
            still = still + 1 if np.max(np.abs(q - prev)) <= tol else 0
            prev = q

    def move(self, q, what):
        """MoveIt 관절 목표로 계획 + 실행. q 는 원하는 관절각 -> 처질 만큼 올린 각도(중력 보정, 텔레옵과 같음)로 보냄."""
        q = np.clip(q - arm_config.gravity_offset(self.cfg, self.grav, q), self.kin.lower, self.kin.upper)
        yield from self.wait(self.move_group.server_is_ready, 'MoveIt(/move_action) 연결', 5.0)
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
        handle = yield from self.wait_future(self.move_group.send_goal_async(goal), f'{what} 요청', 5.0)
        if not handle.accepted:
            raise Fail(f'{what}: MoveIt 이 요청을 거절')
        self.goal_handle = handle
        res = yield from self.wait_future(handle.get_result_async(), what, self.step_timeout)
        self.goal_handle = None
        code = res.result.error_code.val
        if code != MoveItErrorCodes.SUCCESS:
            raise Fail(f'{what}: MoveIt error {code}')

    def move_any(self, sols, what):
        """IK 해를 가까운 순으로 시도 (MoveIt 이 충돌 등으로 거부하면 다음 해)."""
        err = Fail(f'{what}: IK 해 없음 (닿지 않음)')
        for i, q in enumerate(sols):
            try:
                yield from self.move(q, what if i == 0 else f'{what} (해 {i + 1})')
                return q
            except Fail as e:
                err = e
                self.get_logger().warn(f'{e}' + (', 다음 해로' if i + 1 < len(sols) else ''))
        raise err

    def grip(self, position, what):
        yield from self.wait(self.gripper.server_is_ready, '그리퍼 액션 연결', 5.0)
        goal = ParallelGripperCommand.Goal()
        goal.command.name = [self.cfg['gripper_joint']]
        goal.command.position = [float(position)]
        handle = yield from self.wait_future(self.gripper.send_goal_async(goal), f'{what} 요청', 5.0)
        if not handle.accepted:
            raise Fail(f'{what}: 거절됨')
        # 물체를 쥐면 목표 각도까지 못 가서 결과가 실패/정체로 올 수 있음 -> 결과 코드는 보지 않음
        yield from self.wait_future(handle.get_result_async(), what, 10.0)

    def box_center(self):
        """상자 중심 (arm_base_link) 과 메시지."""
        arm = self.cfg['base_link']
        if self.box_mode == 'fixed':
            yield from self.wait(lambda: self.tf.can_transform(arm, "base_link", Time()),
                                 'TF base_link', 5.0)
            r = GetBoxPose.Response()
            r.header.frame_id = 'base_link'
            r.box.x, r.box.y, r.box.z = (float(v) for v in self.fixed_box)
            r.message = 'fixed_box'
        else:
            yield from self.wait(self.get_pose.service_is_ready, 'box_pose_node 서비스', 10.0)
            req = GetBoxPose.Request()
            req.class_name, req.refresh = self.class_name, True
            r = yield from self.wait_future(self.get_pose.call_async(req), '상자 추정', 30.0)
            if not r.success:
                raise Fail(f'상자 못 찾음: {r.message}')
            if not r.box.ok:
                raise Fail(f'상자 추정이 불확실함: {r.box.reason}')
        out = to_arm(self.tf, r, arm, forward_offset=self.cfg['box_forward_offset'])
        if not out['ok']:
            raise Fail(out['message'])
        return out

    def job(self):
        if self.box_mode == 'camera':
            self.lc_box.set_target('active')
        self.lc_teleop.set_target('inactive')
        yield 'lifecycle'
        yield from self.wait(lambda: self.lc_box.done() and self.lc_teleop.done(),
                             f'노드 상태 전환 ({self.lc_box.describe()} {self.lc_teleop.describe()})', self.lc_timeout)
        yield 'box'
        box = yield from self.box_center()
        c = box['center_arm']
        self.get_logger().info(f"box ({box['message']}): arm_base_link x {c[0]:.3f} y {c[1]:.3f} z {c[2]:.3f} m")
        self.lc_box.set_target('inactive')       # 위치를 받았으면 카메라 처리는 끔
        yield from self.wait(lambda: all(j in self.js for j in self.cfg['arm_joints']), '/joint_states', 5.0)

        z = c[2] + self.cfg['grasp_height_offset']                # 잡는 높이 (arm.yaml)
        pre = np.array([c[0], c[1], z + self.cfg['grasp_pre_height'], self.pitch])
        down = np.array([c[0], c[1], z, self.pitch])
        by_dist = lambda sols, q0: sorted(sols, key=lambda q: np.abs(q - q0).sum())  # noqa: E731
        sols_pre = by_dist(self.kin.ik_analytic_all(pre), self.q_now())
        if not sols_pre:
            raise Fail(f'상자 위 목표에 닿지 않음 {np.round(pre[:3], 3).tolist()}')

        yield 'open'
        yield from self.grip(self.cfg['gripper_open'], '그리퍼 열기')
        yield 'approach'
        q_pre = yield from self.move_any(sols_pre, '상자 위로')
        yield 'descend'
        yield from self.move_any(by_dist(self.kin.ik_analytic_all(down), q_pre), '잡는 높이로')
        yield 'close'
        yield from self.grip(self.cfg['gripper_closed'], '그리퍼 닫기')
        g = self.js.get(self.cfg['gripper_joint'])
        if self.check_grip and (g is None or g < self.grip_min):
            raise Fail(f'상자를 못 쥠 (그리퍼 {g} rad < {self.grip_min})')
        yield 'lift'
        yield from self.move(q_pre, '들기')
        yield 'home'
        yield from self.move(self.home, 'home 경유')
        # 접은 채(home)로 관절1 만 돌린 뒤 라이다 위로 폄: 상자를 든 채 팔을 뻗고 180도 돌면 관절2 부하가 커서
        # 통신이 끊겼음 (2026-12-16 실물). 접은 채 회전은 관절2 부하가 place 자세의 약 1/8
        yield 'rotate'
        yield from self.move(np.array([self.place[0], *self.home[1:]]), 'home 자세로 회전')
        yield 'place'
        yield from self.move(self.place, 'place_lidar')
        if self.release:
            # place_lidar 높이까지 와서(팔을 덜 뻗은 채 돌아야 통신이 안 끊김) 그 자리에서 place_drop 만큼 내려가 놓음
            low = self.kin.task(self.place) - np.array([0.0, 0.0, self.cfg['place_drop'], 0.0])
            yield 'lower'
            q_low = yield from self.move_any(by_dist(self.kin.ik_analytic_all(low), self.place), '놓는 높이로')
            yield 'release'
            yield from self.grip(self.cfg['gripper_open'], '그리퍼 열기 (놓기)')
            # 놓은 자리에서 바로 home 으로 가면 손가락이 상자를 끌어 떨어뜨림 -> 먼저 수직으로 올라옴
            yield 'retreat'
            if not np.allclose(q_low, self.place):
                yield from self.move(self.place, '놓고 올라오기')
            yield 'return_home'
            yield from self.move(self.home, 'home')


def main():
    rclpy.init()
    node = GraspSupply()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
