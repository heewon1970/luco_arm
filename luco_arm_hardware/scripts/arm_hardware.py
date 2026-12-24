#!/usr/bin/env python3
"""팔 전원(사용) 라이프사이클 노드 (arm_hardware).

Task Planner 가 단계마다 이 노드를 activate / deactivate. 이 노드의 상태 = 팔을 쓸 수 있는지.

  active   : 팔 하드웨어(LucoArmSystem) active + arm/gripper 컨트롤러 켬 -> 팔을 쓸 수 있음
  inactive : 팔을 ○ home(몸체에 얹히는 자세)로 접고 -> arm/gripper 컨트롤러만 끔
             하드웨어는 켜 둠 (토크 유지, home 자세를 잡고 있음)
  autostart: true 면 뜨자마자 active (bringup 이 켠 상태 그대로)

(2026-12-17) 예전에는 inactive 때 하드웨어를 unconfigured 로 내려 U2D2 를 팬(pan_node)에 비켜 줬음.
지금은 카메라 팬(ID 0)도 같은 LucoArmSystem 에 들어가서(pan_dxl:=true) 하드웨어를 내리면
팬이 멈추고 팬 관절 상태가 끊겨 카메라 TF 가 없어짐(차선 격자 노드가 멈춤) -> 하드웨어는 건드리지 않음.

안전: 그리퍼가 닫혀 있으면(상자를 쥔 것으로 봄) 끄지 않고 deactivate 를 실패시킴 -> 상자를 쥔 채로 주행하지 않음.
      상자는 먼저 라이다 위에 놓아야 함 (grasp_supply 의 release_at_place).
"""
import threading
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from action_msgs.srv import CancelGoal
from control_msgs.action import ParallelGripperCommand
from controller_manager_msgs.srv import (ListControllers, ListHardwareComponents, SetHardwareComponentState,
                                         SwitchController)
from lifecycle_msgs.msg import State
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.lifecycle import Node, TransitionCallbackReturn
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from luco_arm_common.joint_state_cache import JointStateCache
from luco_arm_common import arm_config

ARM_CONTROLLERS = ['arm_controller', 'gripper_controller']
JSB = 'joint_state_broadcaster'


class Fail(Exception):
    pass


class ArmHardware(Node):

    def __init__(self):
        super().__init__('arm_hardware')
        p = lambda n, d: self.declare_parameter(n, d).value  # noqa: E731
        self.hw_name = p('hardware', 'LucoArmSystem')
        self.speed = p('home_speed', 0.6)              # rad/s, home 으로 접을 때 (가장 많이 도는 관절 기준)
        self.home_tol = p('home_tolerance', 0.08)      # rad, 이 안에 들어오면 도착
        self.grip_open_tol = p('gripper_open_tolerance', 0.3)   # rad, 열린 각도에서 이보다 닫혀 있으면 = 쥐고 있음
        self.timeout = p('timeout', 20.0)              # s, 서비스 응답 / home 도착 각각
        autostart = p('autostart', True)

        self.arm = arm_config.load()
        self.home = arm_config.presets(self.arm)['home']
        self.cb = ReentrantCallbackGroup()             # 전환 콜백이 기다리는 동안 응답·관절 상태를 받게
        self.js = JointStateCache(self.arm)
        self.enabled = False
        self.fresh_state = threading.Event()
        self.recovery_stamp = None
        self.pending_reactivation = False
        self.busy = set()
        self.status_cb = MutuallyExclusiveCallbackGroup()
        self.sync_positions = self.create_client(Trigger, '/arm_hardware/sync_positions', callback_group=self.cb)
        self.motor_check = self.create_client(Trigger, '/arm_hardware/check_motors', callback_group=self.cb)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/arm/grasp_supply/status', self.on_grasp, latched, callback_group=self.status_cb)
        self.cancel_clients = {
            'grasp_supply': self.create_client(Trigger, '/arm/grasp_supply/cancel', callback_group=self.cb)}
        self.create_subscription(String, '~/overload', self.on_overload, 1)
        self.overload_done = self.create_publisher(String, '~/overload_done', 1)
        for action in ('/move_action', '/arm_controller/follow_joint_trajectory',
                       '/gripper_controller/gripper_cmd'):
            self.cancel_clients[action] = self.create_client(
                CancelGoal, action + '/_action/cancel_goal', callback_group=self.cb)
            self.create_subscription(GoalStatusArray, action + '/_action/status',
                                     lambda msg, name=action: self.on_goals(name, msg), latched, callback_group=self.status_cb)
        # 기본 콜백 그룹에서 라이프사이클 전환과 복구 요청을 직렬화한다.
        self.create_service(Trigger, '~/recover', self.recover)
        self.feedback_cb = MutuallyExclusiveCallbackGroup()
        self.js.subscribe(self, self.on_js, callback_group=self.feedback_cb)
        cli = lambda t, n: self.create_client(t, f'/controller_manager/{n}', callback_group=self.cb)  # noqa: E731
        self.hw_state = cli(SetHardwareComponentState, 'set_hardware_component_state')
        self.hw_list = cli(ListHardwareComponents, 'list_hardware_components')
        self.switch = cli(SwitchController, 'switch_controller')
        self.ctrl_list = cli(ListControllers, 'list_controllers')
        self.traj = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
        self.gripper = ActionClient(self, ParallelGripperCommand, '/gripper_controller/gripper_cmd',
                                    callback_group=self.cb)
        if autostart and self.trigger_configure() == TransitionCallbackReturn.SUCCESS:
            # 생성자 안에서는 응답을 받을 executor 가 아직 안 돌아서, activate 는 spin 이 시작된 뒤에
            self.start_timer = self.create_timer(.5, self.autostart)

    def autostart(self):
        self.start_timer.cancel()
        if not self.enabled:
            self.trigger_activate()

    def on_js(self, msg):
        pos = dict(zip(msg.name, msg.position))
        self.js.update(msg)
        if self.recovery_stamp is not None:
            stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
            if stamp <= self.recovery_stamp:
                return
        if all(np.isfinite(pos.get(j, np.nan)) for j in self.arm['arm_joints'] + [self.arm['gripper_joint']]):
            self.fresh_state.set()

    def on_grasp(self, msg):
        if msg.data.startswith(('running', 'failed: 액션 종료 미확인,')):
            self.busy.add('grasp_supply')
        else:
            self.busy.discard('grasp_supply')

    def on_goals(self, name, msg):
        pending = (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING, GoalStatus.STATUS_CANCELING)
        if any(goal.status in pending for goal in msg.status_list):
            self.busy.add(name)
        else:
            self.busy.discard(name)

    # ---------------- 기다리는 도우미 (전환 콜백 안에서만 씀, 다른 스레드가 응답을 받음) ----------------
    def call(self, client, req, what):
        if not client.wait_for_service(timeout_sec=5.0):
            raise Fail(f'{client.srv_name} 없음')
        fut = client.call_async(req)
        t0 = time.monotonic()
        while not fut.done():
            if time.monotonic() - t0 > self.timeout:
                fut.cancel()  # 서버 작업은 그대로 두고 클라이언트 응답 대기만 정리한다.
                raise Fail(f'{what}: 응답 없음')
            time.sleep(0.02)
        try:
            return fut.result()
        except Exception as exc:
            raise Fail(f'{what}: {exc}') from exc

    def component(self):
        r = self.call(self.hw_list, ListHardwareComponents.Request(), '하드웨어 목록')
        for c in r.component:
            if c.name == self.hw_name:
                return c
        raise Fail(f'{self.hw_name} 가 controller_manager 에 없음')

    def hw_label(self):
        return self.component().state.label

    def set_hw(self, state_id, label):
        req = SetHardwareComponentState.Request()
        req.name, req.target_state = self.hw_name, State(id=state_id, label=label)
        r = self.call(self.hw_state, req, f'{self.hw_name} -> {label}')
        if not r.ok:
            raise Fail(f'{self.hw_name} -> {label} 실패 (지금 {r.state.label})')

    def controllers(self):
        return {c.name: c.state for c in self.call(self.ctrl_list, ListControllers.Request(), '컨트롤러 목록').controller}

    def set_controllers(self, activate=(), deactivate=()):
        # bringup 직후에는 spawner 가 아직 컨트롤러를 안 올렸을 수 있음 -> 올라올 때까지 기다림
        # (안 기다리면 autostart activate 가 실패해서 팔은 켜져 있는데 이 노드만 inactive 로 남음)
        t0 = time.monotonic()
        now = self.controllers()
        while any(c not in now for c in activate):
            if time.monotonic() - t0 > self.timeout:
                raise Fail(f'컨트롤러가 없음: {[c for c in activate if c not in now]}')
            time.sleep(0.5)
            now = self.controllers()
        # 이미 그 상태인 컨트롤러를 넣으면 전환이 실패로 와서, 바꿔야 할 것만 넣음
        activate = [c for c in activate if now.get(c) != 'active']
        deactivate = [c for c in deactivate if now.get(c) == 'active']
        if not activate and not deactivate:
            return
        req = SwitchController.Request()
        req.activate_controllers, req.deactivate_controllers = activate, deactivate
        req.strictness = SwitchController.Request.BEST_EFFORT
        if not self.call(self.switch, req, '컨트롤러 전환').ok:
            raise Fail(f'컨트롤러 전환 실패 (켬 {list(activate)}, 끔 {list(deactivate)})')

        states = self.controllers()
        if any(states.get(c) != 'active' for c in activate) or any(
                states.get(c) == 'active' for c in deactivate):
            raise Fail(f'컨트롤러 전환 결과 불일치: {states}')

    def q(self):
        values = self.js.read(self.arm['arm_joints'])
        if values is None:
            raise Fail('팔 관절 상태 누락, 만료 또는 비정상')
        return np.array(values)

    def fold_home(self):
        """○ home 으로 접고 도착할 때까지 기다림."""
        sec = max(2.0, float(np.max(np.abs(self.home - self.q()))) / self.speed)
        traj = JointTrajectory()
        traj.joint_names = list(self.arm['arm_joints'])
        traj.points = [JointTrajectoryPoint(positions=self.home.tolist(),
                                            time_from_start=Duration(seconds=sec).to_msg())]
        self.traj.publish(traj)
        t0 = time.monotonic()
        while True:
            values = self.js.read(self.arm['arm_joints'], after=t0)
            if values is not None and np.max(np.abs(np.array(values) - self.home)) <= self.home_tol:
                return
            if values is None and time.monotonic() - t0 >= self.js.timeout:
                raise Fail('home 이동 중 팔 관절 상태 확인 불가')
            if time.monotonic() - t0 > sec + self.timeout:
                raise Fail(f'home 에 도착 못 함 (지금 {np.round(self.q(), 2).tolist()})')
            time.sleep(0.05)

    def open_gripper(self, what):
        """그리퍼 목표를 열림으로 보내고 끝날 때까지 기다림 (2026-12-24).

        bringup 직후 그리퍼 목표는 켜질 때의 각도로 남아서, 열림(0)이 아니면 낮은 전류(hold)로 안 내려가고
        150 으로 약 11 Hz 떨렸음. 닫혀 있으면(상자를 쥔 것으로 봄) 보내지 않음. 실패해도 전환은 막지 않음.
        """
        sample = self.js.read([self.arm['gripper_joint']])
        if sample is None or not np.isfinite(sample[0]):
            self.get_logger().warn(f'{what}: 그리퍼 각도 확인 불가, 열기 생략')
            return
        if sample[0] > self.arm['gripper_open'] + self.grip_open_tol:
            self.get_logger().info(f'{what}: 그리퍼가 닫혀 있음 ({sample[0]:.2f} rad), 열기 생략')
            return
        try:
            if not self.gripper.wait_for_server(timeout_sec=2.0):
                raise Fail('그리퍼 액션 서버 없음')
            goal = ParallelGripperCommand.Goal()
            goal.command.name = [self.arm['gripper_joint']]
            goal.command.position = [float(self.arm['gripper_open'])]
            sent = self.gripper.send_goal_async(goal)
            deadline = time.monotonic() + 5.0
            while not sent.done():
                if time.monotonic() > deadline:
                    raise Fail('그리퍼 목표 수락 응답 없음')
                time.sleep(0.02)
            handle = sent.result()
            if handle is None or not handle.accepted:
                raise Fail('그리퍼 목표 거절')
            result = handle.get_result_async()
            while not result.done():
                if time.monotonic() > deadline:
                    raise Fail('그리퍼 열기 결과 시간 초과')
                time.sleep(0.02)
        except Fail as e:
            self.get_logger().warn(f'{what}: 그리퍼 열기 실패 ({e})')

    def verify_motors(self):
        plugin = self.component().plugin_name
        if plugin == 'mock_components/GenericSystem':
            return
        if plugin != 'luco_arm_hardware/ArmSystem':
            raise Fail(f'모터 상태 확인 불가: {plugin}')
        result = self.call(self.motor_check, Trigger.Request(), '팔·그리퍼 및 구성된 팬 토크·오류 확인')
        if not result.success:
            raise Fail(result.message or '모터 상태 미확인')

    def ensure_active(self, *, recovery=False):
        label = self.hw_label()
        if label != 'active':
            if recovery:
                if label not in ('unconfigured', 'inactive'):
                    raise Fail(f'{self.hw_name} 복구 불가 상태: {label}')
                # 의도적으로 토크를 끈 inactive 장치는 X로 다시 켜지 않는다.
                if label == 'inactive' and not self.pending_reactivation:
                    raise Fail('통신 오류 복구 중이 아닌 inactive 장치입니다. 토크 상태를 확인하세요.')
                # 읽기 오류 시 controller_manager의 정지 전환도 실패할 수 있다.
                # 이전 명령을 가진 컨트롤러가 남았다면 재연결 전에 정지를 확인한다.
                states = self.controllers()
                stale = [c for c in (*ARM_CONTROLLERS, 'pan_controller') if states.get(c) == 'active']
                if stale:
                    self.set_controllers(deactivate=stale)
                if label == 'unconfigured':
                    self.get_logger().info('팔 통신 복구: 토크 유지 및 현재 위치 동기화 요청')
                    self.set_hw(State.PRIMARY_STATE_INACTIVE, 'inactive')
                    self.pending_reactivation = True
            self.set_hw(State.PRIMARY_STATE_ACTIVE, 'active')
            # 재연결된 팔 관절을 broadcaster에 다시 등록한다.
            self.set_controllers(deactivate=[JSB])
        self.pending_reactivation = False
        if recovery:
            self.verify_motors()
            if label == 'active' and self.component().plugin_name == 'luco_arm_hardware/ArmSystem':
                # 짧은 단절 후에는 하드웨어가 active 상태로 남아 on_activate를 거치지 않는다.
                self.set_controllers(deactivate=[*ARM_CONTROLLERS, 'pan_controller'])
                result = self.call(self.sync_positions, Trigger.Request(), '토크 유지 위치 동기화')
                if not result.success:
                    raise Fail(result.message or '현재 위치 동기화 실패')
        required = [JSB, *ARM_CONTROLLERS]
        if recovery and 'pan_controller' in self.controllers():
            required.append('pan_controller')
        self.set_controllers(activate=required)
        if recovery:
            ArmHardware.confirm_feedback(self)

    def confirm_feedback(self):
        self.recovery_stamp = self.get_clock().now().nanoseconds
        self.fresh_state.clear()
        if not self.fresh_state.wait(timeout=2.0):
            raise Fail('복구 후 팔·그리퍼 관절 상태 수신 실패')
        if self.hw_label() != 'active':
            raise Fail('복구 후 하드웨어 비활성')
        if self.js.read(self.arm['arm_joints'] + [self.arm['gripper_joint']]) is None:
            raise Fail('복구 후 관절 피드백 만료 또는 통신 오류')

    def on_overload(self, msg):
        # Serialized with lifecycle transitions and manual recovery. Only the
        # driver can authorize the one-shot reset from a fresh shutdown sample.
        if msg.data not in ('1', '2', '3', '4', '5', 'locked'):
            return
        try:
            for name in tuple(self.busy):
                client = self.cancel_clients[name]
                if client.service_is_ready():
                    client.call_async(Trigger.Request() if name == 'grasp_supply' else CancelGoal.Request())
            if msg.data == 'locked':
                raise Fail('과부하 재발 또는 여러 축 동시 발생. 추가 복구 및 홈 이동 금지')
            deadline = time.monotonic() + 10.
            while self.hw_label() == 'active':
                if time.monotonic() >= deadline:
                    raise Fail('하드웨어 정지 미확인')
                time.sleep(.05)
            if self.hw_label() != 'unconfigured':
                raise Fail('하드웨어 정지 상태 불일치')
            self.set_controllers(deactivate=[*ARM_CONTROLLERS, 'pan_controller', JSB])
            while self.busy:
                if time.monotonic() >= deadline:
                    raise Fail(f'기존 동작 종료 미확인: {sorted(self.busy)}')
                time.sleep(.05)
            # Activation performs the isolated reboot and verified torque ON.
            self.set_hw(State.PRIMARY_STATE_INACTIVE, 'inactive')
            if self.busy or time.monotonic() >= deadline:
                raise Fail('복구 전 정지 확인 만료')
            self.set_hw(State.PRIMARY_STATE_ACTIVE, 'active')
            self.verify_motors()
            required = [JSB]
            if self.enabled:
                required.extend(ARM_CONTROLLERS)
            if 'pan_controller' in self.controllers():
                required.append('pan_controller')
            if self.busy:
                raise Fail('복구 중 새 명령 감지')
            self.set_controllers(activate=required)
            self.confirm_feedback()
            self.verify_motors()
        except Exception as exc:
            self.get_logger().error(f'과부하 복구 중단: {exc}. 자동 재시도 없음')
            return
        self.overload_done.publish(String(data=msg.data))
        self.get_logger().info(f'ID {msg.data} 과부하 복구 완료. 이전 동작 취소, 다음 명령 대기')

    def recover(self, request, response):
        response.success = False
        if not self.enabled:
            response.message = 'arm_hardware가 active일 때만 복구할 수 있습니다.'
        elif self.busy:
            response.message = f'동작 종료 확인 후 복구하세요: {sorted(self.busy)}'
        else:
            try:
                self.ensure_active(recovery=True)
            except Fail as exc:
                response.message = f'팔 복구 실패: {exc}'
            else:
                response.success = True
                response.message = '팔 하드웨어·컨트롤러 활성 및 관절 상태 수신 확인'
        return response

    # ---------------- 라이프사이클 ----------------
    def on_activate(self, state):
        try:
            self.ensure_active()
        except Fail as e:
            self.get_logger().error(f'팔 켜기 실패: {e}')
            return TransitionCallbackReturn.FAILURE
        self.enabled = True
        self.open_gripper('팔 켜기')
        self.get_logger().info('active: 팔 켬 (하드웨어 + 팔 컨트롤러)')
        return TransitionCallbackReturn.SUCCESS

    def on_deactivate(self, state):
        if 'grasp_supply' in self.busy:
            self.get_logger().warn('파지 동작 종료 미확인: 팔 접기 보류')
            return TransitionCallbackReturn.FAILURE
        try:
            sample = self.js.read([self.arm['gripper_joint']])
            g = sample[0] if sample else None
            if g is None or not np.isfinite(g):
                raise Fail('그리퍼 열림 상태 확인 불가')
            if g > self.arm['gripper_open'] + self.grip_open_tol:
                raise Fail(f'그리퍼가 닫혀 있음 ({g:.2f} rad): 상자를 쥔 채로는 끄지 않음. 상자를 먼저 내려놓을 것')
            if self.hw_label() == 'active' and self.controllers().get('arm_controller') == 'active':
                self.fold_home()
            if self.controllers().get('gripper_controller') == 'active':
                # 컨트롤러를 끄면 마지막 목표가 그대로 남음 -> 주행 중 열림 hold 로 있게 먼저 엶
                self.open_gripper('팔 접기')
            # 하드웨어·joint_state_broadcaster·pan_controller 는 그대로 (팬과 TF 가 계속 동작)
            self.set_controllers(deactivate=ARM_CONTROLLERS)
        except Fail as e:
            self.get_logger().error(f'팔 끄기 실패: {e}')
            return TransitionCallbackReturn.FAILURE
        self.enabled = False
        self.get_logger().info('inactive: 팔을 접고 팔 컨트롤러 끔 (하드웨어·팬은 켜 둠)')
        return TransitionCallbackReturn.SUCCESS


def main():
    rclpy.init()
    node = ArmHardware()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
