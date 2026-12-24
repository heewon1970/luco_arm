"""구호물품 상자 자동 파지 (Task Planner 의 GRASP_SUPPLY 단계).

태스크 플래너 약속 (lane_drive, mission.py 와 같음):
  /arm/grasp_supply/start   std_srvs/Trigger  바로 응답 (success=False 면 시작 못 함)
  /arm/grasp_supply/start_manual  직접 파지. 텔레옵을 일시 중지하고 원래 상태로 복귀
  /arm/grasp_supply/cancel  std_srvs/Trigger  멈춤 -> 'failed: canceled'
  /arm/grasp_supply/status  std_msgs/String   'idle' / 'running: <단계>' / 'succeeded' / 'failed: <이유>' (마지막 값 유지)

순서:
  1. 라이프사이클: box_pose_node active (카메라 모드일 때), arm_joy_teleop inactive (패드가 팔을 못 건드리게)
  2. 상자 위치: box_pose_node 의 get_pose (또는 고정 위치 fixed_box) -> TF 로 arm_base_link
  3. TCP 목표 두 개 (상자 위 grasp_pre_height, 잡는 높이 = 상자 중심 + grasp_height_offset, arm.yaml) -> 해석적 IK (해 전부, 지금 자세에서 가까운 순)
  4. 그리퍼 열기 -> MoveIt 관절 목표로 상자 위 -> 잡는 높이 -> 그리퍼 닫기 (쥐었는지 각도로 확인)
     쥐었으면 상자(arm.yaml box_size)를 MoveIt planning scene 에 붙임 -> 운반 경로가 상자 충돌도 검사 (held_box)
  5. MoveIt: 들기 -> ○ home -> home 자세 그대로 관절1 만 회전 -> □ place_lidar (팔을 뻗은 채 크게 돌지 않게)
     (release_at_place 면 place_drop 만큼 내려가서 그리퍼를 열고, 다시 올라와 home 으로)
  6. 끝나면(성공/실패/취소) box_pose_node inactive, 직접 파지에서만 중지했던 텔레옵 복원

이 노드는 기다리지(블로킹) 않음: 10 Hz tick 마다 job() 제너레이터를 한 칸씩 진행.
"""
import numpy as np
import rclpy
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from std_srvs.srv import Trigger

from luco_arm_common import arm_config
from luco_arm_common.lifecycle_group import LifecycleGroup
from luco_arm_grasp.arm_motion import ArmMotion
from luco_arm_grasp.box_source import (
    BoxError, BoxSource, DEFAULT_CLASS, DEFAULT_NODE, POSE_TIMEOUT, TF_TIMEOUT, grasp_targets,
)
from luco_arm_grasp.gripper import Gripper
from luco_arm_grasp.held_box import HeldBox
from luco_arm_grasp.victim_align import VictimAlign
from luco_arm_grasp.mission_base import Fail, MissionBase


class GraspSupply(MissionBase):
    def __init__(self):
        super().__init__('grasp_supply')
        self.motion = ArmMotion(self)
        self.gripper = Gripper(self)
        self.held_box = HeldBox(self)
        # 통신 끊김 시 재계획 (arm.yaml grasp_replan_on_disconnect, ROS 파라미터로 덮어쓸 수 있음)
        self.replan = self.param('replan_on_disconnect', bool(self.cfg['grasp_replan_on_disconnect']))
        self.box_mode = self.param('box_source', 'camera')            # camera: box_pose_node / fixed: fixed_box
        self.fixed_box = np.array(self.param('fixed_box', [-0.464, 0.0, 0.193]), float)   # base_link 기준 상자 중심 [m]
        class_name = self.param('class_name', DEFAULT_CLASS)
        self.pitch = np.radians(self.param('pitch_deg', float(self.cfg['grasp_pitch_deg'])))
        # true: place_lidar(라이다 위)에 상자를 놓고 home 으로. 주행 전에 arm_hardware 가 팔을 home 으로 접고
        # 그리퍼가 닫혀 있으면 끄기를 거부하므로 상자를 쥔 채로 둘 수 없음 -> 기본 true
        self.release = self.param('release_at_place', True)
        self.lc_timeout = self.param('lifecycle_timeout', 20.0)
        box_nodes = list(self.param('box_nodes', [DEFAULT_NODE]))
        teleop_nodes = list(self.param('teleop_nodes', ['arm_joy_teleop']))

        presets = arm_config.presets(self.cfg)
        self.home, self.place = presets['home'], presets['place_lidar']
        self.source = BoxSource(self, self.cfg, class_name, box_nodes if self.box_mode == 'camera' else [])
        self.source.deactivate()
        self.groups.append((self.source.lifecycle, 'inactive'))
        # 대기 중에는 텔레옵 상태를 바꾸지 않는다. 직접 파지할 때만 groups에 등록.
        self.lc_teleop = LifecycleGroup(self, teleop_nodes)
        self.create_service(Trigger, '/arm/grasp_supply/start_manual', self.on_start_manual)
        self.victim = VictimAlign(self)
        self.create_service(Trigger, '/arm/victim_align/start', self.on_victim)

    def on_victim(self, req, res):
        # 파지와 같은 실행 슬롯, 취소 처리, 상태 보고 및 텔레옵 복원을 사용한다.
        return self.on_start(req, res, manual=True, job=self.victim.run)

    def on_start_manual(self, req, res):
        return self.on_start(req, res, manual=True)

    def on_start(self, req, res, *, manual=False, job=None):
        if self.job_gen is None and (self.lc_teleop, 'active') in self.groups:
            res.success, res.message = False, '텔레옵 복원 중'
            return res
        return super().on_start(req, res, manual=manual, job=job)

    def finish(self, status):
        super().finish(status)
        # 파지·victim 모두: 끝나면 그리퍼를 열림으로 (상자를 들고 있으면 제외)
        self.gripper.open_idle()

    def tick(self):
        super().tick()
        restore = (self.lc_teleop, 'active')
        if self.job_gen is None and restore in self.groups and self.lc_teleop.done():
            self.groups.remove(restore)

    def prepare_teleop(self, manual):
        # /start는 Task Planner 소유. GetState만 호출하고 비활성 확인 전에는 움직이지 않는다.
        states = set()
        for item in self.lc_teleop.items:
            yield from self.wait(item.get.service_is_ready, item.name + '/get_state', self.lc_timeout)
            future = item.get.call_async(GetState.Request())
            try:
                reply = yield from self.wait_future(future, item.name + '/get_state', self.lc_timeout)
            finally:
                if not future.done():
                    future.cancel()
            states.add(reply.current_state.id)
        if states == {State.PRIMARY_STATE_INACTIVE}:
            return
        if not manual or states != {State.PRIMARY_STATE_ACTIVE}:
            raise Fail('텔레옵 inactive 확인 실패: ' + str(sorted(states)))
        self.groups.append((self.lc_teleop, 'active'))
        self.lc_teleop.set_target('inactive')
        yield from self.wait(self.lc_teleop.done, '텔레옵 비활성화', self.lc_timeout)

    def ready(self):
        return self.motion.kin is not None

    def box_center(self):
        """상자 중심 (arm_base_link) 과 메시지."""
        try:
            if self.box_mode == 'fixed':
                response = self.source.fixed(self.fixed_box)
                yield from self.wait(lambda: self.source.tf_ready(response), 'TF base_link', TF_TIMEOUT)
            else:
                yield from self.wait(self.source.ready, 'box_pose_node 서비스', 10.0)
                fut = self.source.request()
                yield from self.wait(fut.done, '상자 추정', POSE_TIMEOUT)
                response = self.source.result(fut)
                if response is None:
                    raise Fail('상자 추정 응답 없음')
                self.source.validate(response)
            return self.source.transform(response)
        except BoxError as exc:
            raise Fail(str(exc)) from exc

    def job(self, *, manual=False):
        yield 'lifecycle'
        yield from self.prepare_teleop(manual)
        if self.box_mode == 'camera':
            self.source.activate()
        yield from self.wait(self.source.lifecycle.done, '노드 상태 전환 (box_pose_node)', self.lc_timeout)
        yield 'box'
        box = yield from self.box_center()
        c = box['center_arm']
        self.get_logger().info(f"box ({box['message']}): arm_base_link x {c[0]:.3f} y {c[1]:.3f} z {c[2]:.3f} m")
        self.source.deactivate()       # 위치를 받았으면 카메라 처리는 끔
        yield from self.wait(lambda: self.js.read(self.cfg['arm_joints']) is not None, '/joint_states', 5.0)

        pre, down = grasp_targets(c, self.cfg, self.pitch)
        sols_pre = self.motion.solutions(pre, self.motion.q_now())
        if not sols_pre:
            raise Fail(f'상자 위 목표에 닿지 않음 {np.round(pre[:3], 3).tolist()}')

        yield 'open'
        # 이전 미션이 운반 중 실패했으면 planning scene 에 상자가 남아 있음. 그리퍼를 열기 전에 지움
        yield from self.held_box.remove('남은 상자 정리 (planning scene)', expected=False)
        yield from self.gripper.open('그리퍼 열기')
        self.motion.loaded = False
        yield 'approach'
        q_pre = yield from self.motion.move_any(sols_pre, '상자 위로', replan=self.replan)
        yield 'descend'
        yield from self.motion.move_any(self.motion.solutions(down, q_pre), '잡는 높이로', replan=self.replan)
        yield 'close'
        yield from self.gripper.close('그리퍼 닫기')
        self.motion.loaded = True
        yield from self.held_box.attach(self.motion.q_now(), self.motion.urdf)
        yield 'lift'
        yield from self.motion.move(q_pre, '들기', replan=self.replan)
        yield 'home'
        yield from self.motion.move(self.home, 'home 경유', replan=self.replan)
        # 접은 채(home)로 관절1 만 돌린 뒤 라이다 위로 폄: 상자를 든 채 팔을 뻗고 180도 돌면 관절2 부하가 커서
        # 통신이 끊겼음 (2026-12-16 실물). 접은 채 회전은 관절2 부하가 place 자세의 약 1/8
        yield 'rotate'
        yield from self.motion.move(np.array([self.place[0], *self.home[1:]]), 'home 자세로 회전',
                                    replan=self.replan)
        yield 'place'
        yield from self.motion.move(self.place, 'place_lidar', replan=self.replan)
        if self.release:
            # place_lidar 높이까지 와서(팔을 덜 뻗은 채 돌아야 통신이 안 끊김) 그 자리에서 place_drop 만큼 내려가 놓음
            low = self.motion.kin.task(self.place) - np.array([0.0, 0.0, self.cfg['place_drop'], 0.0])
            yield 'lower'
            q_low = yield from self.motion.move_any(self.motion.solutions(low, self.place), '놓는 높이로',
                                                    replan=self.replan)
            yield 'release'
            yield from self.gripper.open('그리퍼 열기 (놓기)')
            self.motion.loaded = False
            yield from self.held_box.remove('상자 떼기 (planning scene)')
            # 놓은 자리에서 바로 home 으로 가면 손가락이 상자를 끌어 떨어뜨림 -> 먼저 수직으로 올라옴
            yield 'retreat'
            if not np.allclose(q_low, self.place):
                yield from self.motion.move(self.place, '놓고 올라오기', replan=self.replan)
            yield 'return_home'
            yield from self.motion.move(self.home, 'home', replan=self.replan)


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
