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
import numpy as np
import rclpy
from luco_interfaces.srv import GetBoxPose
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

from luco_arm_common import arm_config
from luco_arm_grasp.arm_motion import ArmMotion
from luco_arm_grasp.box_source import grasp_targets, to_arm
from luco_arm_grasp.gripper import Gripper
from luco_arm_grasp.mission_base import Fail, MissionBase


class GraspSupply(MissionBase):
    def __init__(self):
        super().__init__('grasp_supply')
        self.motion = ArmMotion(self)
        self.gripper = Gripper(self)
        self.box_mode = self.param('box_source', 'camera')            # camera: box_pose_node / fixed: fixed_box
        self.fixed_box = np.array(self.param('fixed_box', [-0.464, 0.0, 0.193]), float)   # base_link 기준 상자 중심 [m]
        self.class_name = self.param('class_name', '00_supply_box')
        self.pitch = np.radians(self.param('pitch_deg', 90.0))        # 90 = 바로 아래를 봄
        # true: place_lidar(라이다 위)에 상자를 놓고 home 으로. 주행 전에 arm_hardware 가 팔을 home 으로 접고
        # 그리퍼가 닫혀 있으면 끄기를 거부하므로 상자를 쥔 채로 둘 수 없음 -> 기본 true
        self.release = self.param('release_at_place', True)
        self.lc_timeout = self.param('lifecycle_timeout', 20.0)
        box_nodes = list(self.param('box_nodes', ['box_pose_node']))
        teleop_nodes = list(self.param('teleop_nodes', ['arm_joy_teleop']))

        presets = arm_config.presets(self.cfg)
        self.home, self.place = presets['home'], presets['place_lidar']
        self.get_pose = self.create_client(GetBoxPose, f'/{box_nodes[0]}/get_pose') if box_nodes else None
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.lc_box = self.lifecycle_group(box_nodes if self.box_mode == 'camera' else [], 'inactive')
        self.lc_teleop = self.lifecycle_group(teleop_nodes, 'active')

    def ready(self):
        return self.motion.kin is not None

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
        yield from self.wait(lambda: self.js.read(self.cfg['arm_joints']) is not None, '/joint_states', 5.0)

        pre, down = grasp_targets(c, self.cfg, self.pitch)
        sols_pre = self.motion.solutions(pre, self.motion.q_now())
        if not sols_pre:
            raise Fail(f'상자 위 목표에 닿지 않음 {np.round(pre[:3], 3).tolist()}')

        yield 'open'
        yield from self.gripper.open('그리퍼 열기')
        self.motion.loaded = False
        yield 'approach'
        q_pre = yield from self.motion.move_any(sols_pre, '상자 위로')
        yield 'descend'
        yield from self.motion.move_any(self.motion.solutions(down, q_pre), '잡는 높이로')
        yield 'close'
        yield from self.gripper.close('그리퍼 닫기')
        self.motion.loaded = True
        yield 'lift'
        yield from self.motion.move(q_pre, '들기')
        yield 'home'
        yield from self.motion.move(self.home, 'home 경유')
        # 접은 채(home)로 관절1 만 돌린 뒤 라이다 위로 폄: 상자를 든 채 팔을 뻗고 180도 돌면 관절2 부하가 커서
        # 통신이 끊겼음 (2026-12-16 실물). 접은 채 회전은 관절2 부하가 place 자세의 약 1/8
        yield 'rotate'
        yield from self.motion.move(np.array([self.place[0], *self.home[1:]]), 'home 자세로 회전')
        yield 'place'
        yield from self.motion.move(self.place, 'place_lidar')
        if self.release:
            # place_lidar 높이까지 와서(팔을 덜 뻗은 채 돌아야 통신이 안 끊김) 그 자리에서 place_drop 만큼 내려가 놓음
            low = self.motion.kin.task(self.place) - np.array([0.0, 0.0, self.cfg['place_drop'], 0.0])
            yield 'lower'
            q_low = yield from self.motion.move_any(self.motion.solutions(low, self.place), '놓는 높이로')
            yield 'release'
            yield from self.gripper.open('그리퍼 열기 (놓기)')
            self.motion.loaded = False
            # 놓은 자리에서 바로 home 으로 가면 손가락이 상자를 끌어 떨어뜨림 -> 먼저 수직으로 올라옴
            yield 'retreat'
            if not np.allclose(q_low, self.place):
                yield from self.motion.move(self.place, '놓고 올라오기')
            yield 'return_home'
            yield from self.motion.move(self.home, 'home')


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
