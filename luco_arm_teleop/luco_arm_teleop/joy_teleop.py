"""조이스틱으로 팔 끝점(TCP)의 위치와 접근 각도를 직접 조종하는 노드.

조이스틱은 팀 luco_joy 가 읽음. 이 노드는 팔 모드일 때 luco_joy 가 넘겨 주는 /arm_joy 를 받아 IK 로 팔을 움직임.

- 기본은 누르는 버튼 없이 바로 조종 (use_deadman: true 면 L1 을 누르고 있는 동안만 움직임)
- 방향키: 앞/뒤(x), 좌/우(y) / 왼쪽 스틱 위아래: 올리기/내리기(z) / 오른쪽 스틱 위아래: 접근 각도
- TCP 속도 입력 -> DLS Velocity IK 1회 -> 관절 속도 적분 -> /arm_controller/joint_trajectory
- 목표가 작업 공간 밖이거나 관절 한계에 걸려 IK가 실패하면 그 방향으로는 더 가지 않음
- 그리퍼: R2 닫기, L2 열기 (/gripper_controller/gripper_cmd 액션)
- ✕: 통신이 끊겨 팔이 꺼졌을 때 하드웨어와 컨트롤러를 다시 켬
- 프리셋 자세: 버튼 (기본 ○ = 초기 위치, △ = 파지 자세) -> 천천히 이동
  (방향키/스틱을 움직이면 그 자리에서 멈추고 직접 조종). preset_* 파라미터로 몇 개든 추가 가능

라이프사이클 노드 (팀 규칙: 상태 전환을 configure / activate / deactivate 로 통일).
  configure  : 토픽·서비스 연결 (URDF 를 받아 IK 준비)
  activate   : 30 Hz 조종 루프 시작 (/arm_joy 입력을 팔에 반영)
  deactivate : 루프 정지, 프리셋 이동 취소. 팔은 마지막 명령 자세를 그대로 유지 (자동 파지 등이 팔을 쓰는 동안)
  autostart: true 면 뜨자마자 active (bringup 이 따로 activate 하지 않아도 됨)
"""
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from control_msgs.action import ParallelGripperCommand
from control_msgs.msg import JointTrajectoryControllerState
from geometry_msgs.msg import PointStamped
from lifecycle_msgs.msg import State, Transition
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.lifecycle import Node, TransitionCallbackReturn
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Joy
from std_msgs.msg import String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from visualization_msgs.msg import MarkerArray

from luco_arm_common.joint_state_cache import JointStateCache
from luco_arm_common import arm_config
from luco_arm_common.gravity import GravityModel
from luco_arm_teleop.cartesian_motion import cartesian_step
from luco_arm_teleop.preset_motion import plan_preset, preset_step
from luco_arm_teleop.workspace_view import workspace_markers


class JoyTeleop(Node):

    def __init__(self):
        super().__init__('arm_joy_teleop')
        # Jazzy의 기본 change_state는 잘못된 전환 ID에서 on_activate 전에 예외를 던진다.
        self._change_state = self._service_change_state.callback
        self._service_change_state.callback = self._guard_change_state
        # 조종 값은 config/joy_teleop.yaml 에서만 정함 (코드에 기본값을 두면 yaml 과 어긋나서 헷갈림).
        # yaml 에 빠진 값이 있으면 바로 에러. launch 로 실행할 것 (ros2 launch luco_arm_teleop joy_teleop.launch.py)
        # 팔 자체의 값(기구학, 한계, 그리퍼, 프리셋 자세, 작업 공간)은 luco_arm_common/config/arm.yaml (자동 파지와 같이 씀)
        def p(name):
            v = self.declare_parameter(name, descriptor=ParameterDescriptor(dynamic_typing=True)).value
            if v is None:
                raise ValueError(f"'{name}' is missing in joy_teleop.yaml")
            return v

        self.arm = arm_config.load()
        self.js = JointStateCache(self.arm)
        self.grip_interruptions = 0
        self.base_link = self.arm['base_link']
        # 속도와 주기
        self.rate = p('rate')
        self.linear_speed = p('linear_speed')      # m/s (스틱 끝까지)
        self.pitch_speed = p('pitch_speed')         # rad/s
        # rad, 한 주기 최대 관절 변화. 0.04 x 30 Hz = 1.2 rad/s (모터 Profile Velocity 50 과 맞춤)
        self.max_joint_step = p('max_joint_step')
        # rad. 명령이 실제 팔보다 이만큼 넘게 앞서 있으면 더 보내지 않고 기다림 (손을 뗐을 때 팔이
        # 따라잡느라 더 움직이는 거리의 상한). 중력으로 처지는 양(2~4도)보다는 커야 함
        self.max_lead = p('max_lead')
        self.reference_timeout = p('reference_timeout')
        self.reference_tolerance = p('reference_tolerance')
        self.deadzone = p('deadzone')
        # 이 시간 동안 /joy 가 안 오면 멈춤 (조이스틱 연결이 끊겨도 계속 움직이지 않게)
        self.joy_timeout = p('joy_timeout')
        # 조이스틱 번호는 luco_joy 의 joy_format.hpp (joy_node 원시 번호, DualSense) 와 같음
        # use_deadman true 면 deadman 버튼을 누르고 있는 동안만 움직임 (떼면 정지, 프리셋 이동도 멈춤)
        self.use_deadman = p('use_deadman')
        self.deadman_button = p('deadman_button')     # LB / L1
        # 통신이 끊겨 팔 하드웨어/컨트롤러가 꺼졌을 때 이 버튼으로 다시 켬 (기본 ✕)
        self.recover_button = p('recover_button')
        self.recover_timeout = p('recover_timeout')
        if not np.isfinite(self.recover_timeout) or self.recover_timeout <= 0:
            raise ValueError('recover_timeout must be finite and positive')
        # 방향키 (joy_node 축 7 위/아래, 6 왼쪽/오른쪽, 값 -1/0/1): 누르고 있는 동안 dpad_speed 로 이동
        self.dpad_axis_x = p('dpad_axis_x')
        self.dpad_axis_y = p('dpad_axis_y')
        self.dpad_speed = p('dpad_speed')           # m/s
        self.dpad_x_sign = p('dpad_x_sign')         # 위 -> -x (팔이 뻗은 쪽, 카메라 쪽)
        self.dpad_y_sign = p('dpad_y_sign')          # 오른쪽 -> +y
        # 왼쪽 스틱 위/아래: 올리기/내리기 (스틱 위 = +1)
        self.axis_z = p('axis_z')
        self.axis_z_sign = p('axis_z_sign')
        # 접근 각도: 오른쪽 스틱 위/아래 (위로 밀면 그리퍼 들기, 아래로 당기면 숙이기)
        self.axis_pitch = p('axis_pitch')
        self.axis_pitch_sign = p('axis_pitch_sign')
        # 그리퍼: 트리거 버튼을 누르는 순간 한 번 명령
        self.gripper_close_button = p('gripper_close_button')   # R2
        self.gripper_open_button = p('gripper_open_button')     # L2
        # 프리셋: preset_buttons[i] 를 누르면 arm.yaml 의 preset_names[i] 자세로 이동
        buttons = list(p('preset_buttons'))
        poses = arm_config.presets(self.arm)
        # 공통 중력보상 기준은 그대로 두고 텔레옵 목표만 교체한다.
        triangle = np.asarray(p('triangle_pose'), dtype=float)
        if triangle.shape != (4,) or not np.isfinite(triangle).all():
            raise ValueError('triangle_pose에는 유한한 관절각 네 개가 필요합니다')
        poses['grasp'] = triangle
        if len(buttons) != len(poses):
            raise ValueError(f'preset_buttons ({len(buttons)}) must match arm.yaml preset_names ({len(poses)})')
        self.presets = [(b, n, q) for b, (n, q) in zip(buttons, poses.items())]
        self.ready_speed = p('preset_speed')  # 프리셋 자세로 갈 때 속도 (rad/s, 가장 많이 도는 관절 기준)
        # 관절1 을 이만큼 넘게 돌리는 프리셋은 via_pose(○ home)를 먼저 들렀다가 감 (팔을 뻗은 채 돌면 관절2 가 한계 전류)
        self.via_rotate_min = p('via_rotate_min')                           # rad, 0 이하 = 끔
        self.via_pose = poses[p('via_preset')]
        if not np.isfinite(self.via_pose).all():
            raise ValueError('via_preset에는 네 관절 각도가 모두 필요합니다')
        self.loaded = False
        self.grip_sample = None
        self.grip_since = None
        self.grip_time = None
        # 작업 공간 제한 (arm_base_link 기준). 값 설명은 arm.yaml 참고
        self.workspace = arm_config.workspace(self.arm)
        self.check_links = list(self.arm['keep_out_check_links'])
        autostart = p('autostart')

        self.kin = None
        self.grav = None
        self.q_sent = None         # 마지막으로 모터에 보낸 각도 (중력 보정 포함)
        self.q_meas = None
        self.q_ref = None          # 컨트롤러의 마지막 명령(기준) 위치
        self.q_ref_time = None
        self.q_cmd = None
        self.target = None
        self.joy = None
        self.joy_time = None
        self.prev_buttons = []
        self.deadman_prev = False
        self.goto = None            # 정해진 자세로 이동 중이면 (이름, 관절각, 다음에 갈 관절각 목록)
        self.feedback_at = None
        self.preset_paused = False
        self.mode = 'drive'
        self.recovery_future = None
        self.recover_pending = False
        self.overload_blocked = False
        self.retry_only = False
        self.timer = None
        self.handles = []           # configure 에서 만든 구독/발행/클라이언트 (cleanup 에서 정리)
        if autostart and self.trigger_configure() == TransitionCallbackReturn.SUCCESS:
            self.trigger_activate()

    # ---------------- 라이프사이클 ----------------
    def _guard_change_state(self, request, response):
        # rclpy와 동일하게 label이 있으면 id보다 우선한다.
        transition = request.transition
        action = transition.label or transition.id
        state, label = self._state_machine.current_state
        if ((state == State.PRIMARY_STATE_ACTIVE and action in ('activate', Transition.TRANSITION_ACTIVATE))
                or (state == State.PRIMARY_STATE_INACTIVE
                    and action in ('deactivate', Transition.TRANSITION_DEACTIVATE))):
            self.get_logger().warn(f'중복 상태 전환 요청 {action}: {label} 유지')
            response.success = True
            return response
        return self._change_state(request, response)

    def on_configure(self, state):
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        sub = self.create_subscription
        self.handles = [
            sub(String, '/robot_description', self.on_description, latched),
            *self.js.subscribe(self, self.on_joint_states),
            # 조이스틱은 luco_joy 만 읽음. 만들기 버튼으로 팔 모드가 되면 luco_joy 가 /arm_joy 로 넘겨 주고 /teleop_mode 를 바꿈
            sub(Joy, '/arm_joy', self.on_joy, 10),
            sub(String, '/arm_hardware/overload', self._overload_stop, 1),
            sub(String, '/arm_hardware/overload_done', self._overload_restored, 1),
            sub(String, '/teleop_mode', self.on_mode, latched),
            sub(JointTrajectoryControllerState, '/arm_controller/controller_state', self.on_ctrl_state, 10),
        ]
        self.traj_pub = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
        self.target_pub = self.create_publisher(PointStamped, '~/target', 10)
        # 작업 공간 박스를 RViz 에서 볼 수 있게 (MarkerArray 디스플레이 추가, 토픽 ~/workspace)
        self.marker_pub = self.create_publisher(MarkerArray, '~/workspace', latched)
        self.marker_pub.publish(workspace_markers(self.workspace, self.base_link))
        self.gripper = ActionClient(self, ParallelGripperCommand, '/gripper_controller/gripper_cmd')
        self.recover_client = self.create_client(Trigger, '/arm_hardware/recover')
        self.handles += [self.traj_pub, self.target_pub, self.marker_pub, self.gripper, self.recover_client]
        self.get_logger().info('configured, waiting for /robot_description and arm feedback ...')
        return TransitionCallbackReturn.SUCCESS

    def _overload_stop(self, msg):
        self.overload_blocked = True
        self._require_neutral()

    def _overload_restored(self, msg):
        self._require_neutral()
        self.overload_blocked = False

    def _require_neutral(self):
        self.recover_pending = False
        self.joy = self.joy_time = None
        self.goto = None
        self.prev_buttons = []
        self.wait_neutral = True
        self.deadman_prev = False   # 다시 켜질 때 지금 자세에서 시작 (그동안 다른 노드가 팔을 움직였을 수 있음)

    def on_activate(self, state):
        self._require_neutral()
        self.timer = self.create_timer(1.0 / self.rate, self.on_timer)
        self.get_logger().info('active: arm teleop running')
        return TransitionCallbackReturn.SUCCESS

    def on_deactivate(self, state):
        if self.timer is not None:
            self.destroy_timer(self.timer)
            self.timer = None
        if self.goto is not None:
            self.get_logger().info(f'{self.goto[0]}: stopped (deactivated)')
        self.goto = None
        self.get_logger().info('inactive: arm teleop paused, the arm holds its last command')
        return TransitionCallbackReturn.SUCCESS

    def on_cleanup(self, state):
        if self.recovery_future is not None:
            self._abort_recovery('텔레옵 정리 중 복구 응답 대기 중단')
        for h in self.handles:
            h.destroy()
        self.handles = []
        self.kin = self.grav = self.q_meas = self.q_ref = self.joy = None
        return TransitionCallbackReturn.SUCCESS

    def on_shutdown(self, state):
        if self.timer is not None:
            self.destroy_timer(self.timer)
        return TransitionCallbackReturn.SUCCESS

    def on_description(self, msg):
        try:
            self.kin = arm_config.kinematics(self.arm, msg.data)
        except ValueError as e:
            self.get_logger().error(f'kinematics setup failed: {e}')
            return
        self.get_logger().info(
            f'arm chain {self.base_link} -> {self.arm["tip_link"]}: {self.kin.joint_names}'
            + (f' (fixed at 0: {self.kin.frozen_joints})' if self.kin.frozen_joints else ''))
        try:
            model = GravityModel(msg.data, self.base_link, self.kin.joint_names)
            self.grav = arm_config.GravityCompensation(self.arm, model)
        except ValueError as e:
            self.grav = arm_config.GravityCompensation(self.arm, None)
            self.get_logger().error(f'gravity model setup failed, compensation OFF: {e}')
        else:
            self.get_logger().info(f'gravity compensation enabled={self.grav.enabled}')

    def to_motor(self, q):
        """텔레옵만 보상 후 관절 한계로 제한한다. MoveIt은 초과한 후보를 거부한다."""
        return np.clip(self.grav.to_motor(q, self.loaded), self.kin.lower, self.kin.upper)

    def violation(self, q):
        return max(self.pose_violation(q), self.pose_violation(self.to_motor(q)))

    def pose_violation(self, q):
        return self.workspace.violation(
            self.kin.tcp_position(q), self.kin.link_positions(q, self.check_links))

    def on_joint_states(self, msg):
        if self.kin is None:
            return
        pos = dict(zip(msg.name, msg.position))
        self.js.update(msg)
        if all(np.isfinite(pos.get(j, np.nan))
               for j in [*self.kin.joint_names, self.arm['gripper_joint']]):
            self.feedback_at = time.monotonic()
        if self.grip_interruptions != self.js.interruptions:
            self.grip_time = None
            self.grip_interruptions = self.js.interruptions
        finger = pos.get(self.arm['gripper_joint'])
        if finger is not None and np.isfinite(finger):
            now = self.get_clock().now().nanoseconds * 1e-9
            if (self.grip_time is None or now - self.grip_time > self.js.timeout
                    or abs(finger - self.grip_sample) > self.arm['grip_stable_tolerance']):
                self.grip_sample, self.grip_since = finger, now
            self.grip_time = now

    def on_ctrl_state(self, msg):
        if self.kin is None or not msg.reference.positions:
            return
        pos = dict(zip(msg.joint_names, msg.reference.positions))
        if all(n in pos for n in self.kin.joint_names):
            self.q_ref = np.array([pos[n] for n in self.kin.joint_names])
            self.q_ref_time = self.get_clock().now()

    def start_q(self):
        """조종 시작 자세. 실제 팔은 중력 때문에 명령보다 조금 처져 있으므로, 컨트롤러가 붙잡고 있는
        명령 위치(기준값)에서 시작해야 L1 을 누를 때마다 팔이 그만큼 내려가지 않음.
        기준값이 없거나 오래됐거나 측정값과 많이 다르면(다른 명령으로 움직인 경우 등) 측정값 사용."""
        q = self.q_meas.copy()
        if self.q_ref is not None and self.q_ref_time is not None:
            age = (self.get_clock().now() - self.q_ref_time).nanoseconds * 1e-9
            if age < self.reference_timeout and np.max(np.abs(self.q_ref - q)) < self.reference_tolerance:
                q = self.q_ref.copy()
        # 기준값/측정값은 '모터 각도'(중력 보정 포함) -> 원하는 관절각으로 되돌림
        return np.clip(self.grav.from_motor(q, self.loaded), self.kin.lower, self.kin.upper)

    def _joy_expired(self, now):
        if self.joy_time is None or (now - self.joy_time).nanoseconds * 1e-9 <= self.joy_timeout:
            return False
        if self.deadman_prev:
            self.get_logger().warn('/arm_joy timeout, stop')
        self._require_neutral()
        return True

    def on_joy(self, msg):
        now = self.get_clock().now()
        # 타이머보다 재연결 메시지가 먼저 도착해도 이전 입력과의 간격을 검사한다.
        self._joy_expired(now)
        self.joy = msg
        self.joy_time = now
        if self.goto is not None and self.preset_paused and self._preset_override():
            self._cancel_preset('대기 중 조작 입력')
        # 두 제어 주기 사이에 X를 눌렀다 놓아도 한 번 처리한다.
        if (self.mode == 'arm' and not self.wait_neutral and self.recovery_future is None
                and self._pressed(self.recover_button)):
            self.recover_pending = True

    def _axis(self, idx, sign):
        a = self.joy.axes[idx] if 0 <= idx < len(self.joy.axes) else 0.0
        if abs(a) < self.deadzone:
            return 0.0
        # 데드존 밖을 0~1로 다시 늘려서 부드럽게 시작
        return sign * np.sign(a) * (abs(a) - self.deadzone) / (1.0 - self.deadzone)

    def _hat(self, idx):
        """방향키 축 (-1, 0, 1). 데드존 없이 부호만."""
        a = self.joy.axes[idx] if 0 <= idx < len(self.joy.axes) else 0.0
        return float(np.sign(a)) if abs(a) > 0.5 else 0.0

    def _button(self, idx):
        b = self.joy.buttons
        return 0 <= idx < len(b) and b[idx] == 1

    def _arm_neutral(self):
        buttons = [self.recover_button, self.gripper_open_button, self.gripper_close_button]
        buttons.extend(b for b, _, _ in self.presets)
        if self.use_deadman:
            buttons.append(self.deadman_button)
        axes = ((self.axis_z, self.deadzone), (self.axis_pitch, self.deadzone),
                (self.dpad_axis_x, 0.5), (self.dpad_axis_y, 0.5))
        # 불완전한 Joy 메시지는 중립으로 판정하지 않는다.
        return (all(0 <= b < len(self.joy.buttons) and self.joy.buttons[b] == 0 for b in buttons)
                and all(0 <= i < len(self.joy.axes) and abs(self.joy.axes[i]) <= limit
                        for i, limit in axes))

    def _pressed(self, idx):
        was = 0 <= idx < len(self.prev_buttons) and self.prev_buttons[idx] == 1
        return self._button(idx) and not was

    def recover(self):
        self.goto = None
        self.deadman_prev = False
        if not self.recover_client.service_is_ready():
            self.get_logger().warn('/arm_hardware/recover 없음. arm_hardware 실행 상태를 확인하세요.')
            return
        try:
            future = self.recover_client.call_async(Trigger.Request())
        except Exception as exc:
            self.get_logger().error(f'팔 복구 요청 오류: {exc}')
            return
        self.get_logger().info("X: 팔 복구 요청 전송, 모터 및 새 관절값 확인 중")
        self.recovery_future = future
        self.recovery_deadline = time.monotonic() + self.recover_timeout
        future.add_done_callback(self._on_recovered)

    def _finish_recovery(self):
        self.recovery_future = None
        self._require_neutral()
        self.q_ref = self.q_meas = self.q_cmd = self.q_sent = None
        self.was_moving = False

    def _abort_recovery(self, reason):
        future = self.recovery_future
        self._finish_recovery()
        self.retry_only = True
        # 클라이언트 응답 대기만 취소한다. 서버에서 이미 시작한 복구는 계속될 수 있다.
        future.cancel()
        self.get_logger().error(f'{reason}. 팔 입력을 중립으로 놓고 복구 버튼으로 재시도하세요.')

    def _recovery_expired(self):
        if time.monotonic() < self.recovery_deadline:
            return False
        self._abort_recovery(f'팔 복구 응답 시간 초과 ({self.recover_timeout:g}초)')
        return True

    def _on_recovered(self, future):
        if future is not self.recovery_future or self._recovery_expired():
            return
        self._finish_recovery()
        self.retry_only = True
        try:
            result = future.result()
        except Exception as exc:
            self.get_logger().error(f'팔 복구 응답 오류: {exc}')
            return
        if result is None:
            self.retry_only = True
            self.get_logger().error('팔 복구 응답 없음. 복구 재시도 필요')
            return
        if result.success:
            self.retry_only = False
        log = self.get_logger()
        if result.success:
            log.info(f'{result.message}. 팔 입력을 중립으로 놓으세요.')
        else:
            log.error(f'{result.message}. 원인을 확인하고 중립 후 X로 재시도하세요.')

    def on_mode(self, msg):
        if msg.data != self.mode:
            if msg.data == 'arm':
                self._require_neutral()
            self.get_logger().info(f'mode: {msg.data} (luco_joy 만들기 버튼으로 전환)')
        self.mode = msg.data

    def send_gripper(self, position):
        if not self.gripper.server_is_ready():
            self.get_logger().warn('gripper action server not ready')
            return
        goal = ParallelGripperCommand.Goal()
        goal.command.name = [self.arm['gripper_joint']]
        goal.command.position = [float(position)]
        try:
            self.gripper.send_goal_async(goal).add_done_callback(self._on_gripper_goal)
        except Exception as exc:
            self.get_logger().warn(f'그리퍼 명령 전송 실패: {exc}')

    def _on_gripper_goal(self, future):
        try:
            handle = future.result()
            if not handle.accepted:
                self.get_logger().warn('그리퍼 명령 거절')
                return
            handle.get_result_async().add_done_callback(self._on_gripper_result)
        except Exception as exc:
            self.get_logger().warn(f'그리퍼 명령 응답 처리 실패: {exc}')

    def _on_gripper_result(self, future):
        try:
            status = future.result().status
        except Exception as exc:
            self.get_logger().warn(f'그리퍼 실행 결과 확인 실패: {exc}')
            return
        # 상자를 잡으면 목표 각도에 도달하지 않아도 액션은 성공할 수 있다.
        if status == GoalStatus.STATUS_SUCCEEDED:
            return
        reason = {GoalStatus.STATUS_CANCELED: '취소', GoalStatus.STATUS_ABORTED: '중단'}
        self.get_logger().warn(f'그리퍼 명령 {reason.get(status, "실패")} (status={status})')

    def _preset_override(self):
        return (any(self._axis(i, 1.) for i in (self.axis_z, self.axis_pitch))
                or any(self._hat(i) for i in (self.dpad_axis_x, self.dpad_axis_y))
                or (self.use_deadman and not self._button(self.deadman_button))
                or any(self._pressed(b) for b, _, _ in self.presets)
                or self._pressed(self.gripper_open_button) or self._pressed(self.gripper_close_button))

    def _cancel_preset(self, reason):
        self.get_logger().warn(f'{self.goto[0]}: 프리셋 취소 ({reason})')
        self.goto = None
        self.preset_paused = self.deadman_prev = self.was_moving = False

    def _wait_for_preset_feedback(self, values):
        """정상 피드백이 끊긴 동안 보간과 발행을 멈추고, 복귀 시 경로를 다시 검사한다."""
        now = time.monotonic()
        if now - self.preset_last_ok >= self.js.timeout:
            self._cancel_preset('관절 피드백 시간 초과')
            return True
        fresh = (values is not None and self.feedback_at is not None
                 and now - self.feedback_at < self.arm['settle_max_gap'])
        if fresh:
            self.preset_last_ok = self.feedback_at
            # 100 Hz 수신 중 30 Hz 타이머 사이에 발생한 읽기 실패도 반영한다.
            if not self.preset_paused and self.preset_interruptions == self.js.interruptions:
                return False
        if self._preset_override():
            self._cancel_preset('조작 입력')
            return not fresh
        name, leg, rest = self.goto
        if not fresh:
            if not self.preset_paused:
                self.get_logger().warn(f'{name}: 관절 피드백 중단, 프리셋 일시정지')
            self.preset_paused = True
            self.q_meas = None
            return True

        # 경유지나 이전 컨트롤러 기준값이 아니라, 최종 목표와 실측 모터각을 사용한다.
        goal = rest[-1] if rest else leg
        self.q_meas = np.array(values)
        self.q_ref = self.q_ref_time = None
        self.q_cmd = self.start_q()
        self.target = self.kin.task(self.q_cmd)
        self.start_goto(name, goal)
        if self.goto is not None:
            self.get_logger().info(f'{name}: 피드백 복구, 현재 위치에서 경로 재계산 완료')
        return True

    def on_timer(self):
        if getattr(self, 'overload_blocked', False):
            return
        if self.recovery_future is not None:
            self._recovery_expired()
            return
        if self.joy is None:
            return
        if self._joy_expired(self.get_clock().now()):
            return

        if self.mode != 'arm':
            # 주행 모드: 팔 입력은 무시 (모드를 바꾸는 순간 마지막 /arm_joy 로 더 움직이지 않게)
            self.prev_buttons = list(self.joy.buttons)
            self.deadman_prev = False
            self.goto = None
            return

        if self.wait_neutral:
            if self._arm_neutral():
                self.prev_buttons = list(self.joy.buttons)
                self.wait_neutral = False
                self.get_logger().info('중립 확인, 복구 재시도만 가능' if self.retry_only else '팔 입력 중립 확인, 조작 가능')
            return

        if self.recover_pending or self._pressed(self.recover_button):
            self.recover_pending = False
            self.prev_buttons = list(self.joy.buttons)
            self.recover()
            return
        if self.retry_only:
            return
        values = self.js.read(self.kin.joint_names) if self.kin is not None else None
        if values is not None and self.js.read([self.arm['gripper_joint']]) is None:
            values = None
        if self.goto is not None and self.goto[0] in ('home', 'grasp', 'place_lidar'):
            if self._wait_for_preset_feedback(values):
                self.prev_buttons = list(self.joy.buttons)
                return
        if values is None:
            if self.deadman_prev or self.goto is not None:
                reason = ('팔 기구학 정보 미준비' if self.kin is None else
                          self.js.feedback_issue([*self.kin.joint_names, self.arm['gripper_joint']]))
                self.get_logger().warn(f'팔 조작 중지: {reason}')
            self.q_meas = self.goto = None
            self.deadman_prev = self.was_moving = False
            self.prev_buttons = list(self.joy.buttons)
            return
        self.q_meas = np.array(values)
        if self._pressed(self.gripper_close_button):
            self.send_gripper(self.arm['gripper_closed'])
        if self._pressed(self.gripper_open_button):
            self.send_gripper(self.arm['gripper_open'])
        pose_pressed = None
        for button, name, pose in self.presets:
            if self._pressed(button):
                pose_pressed = (name, pose)
                break

        v = np.array([
            self._hat(self.dpad_axis_x) * self.dpad_x_sign * self.dpad_speed,
            self._hat(self.dpad_axis_y) * self.dpad_y_sign * self.dpad_speed,
            self._axis(self.axis_z, self.axis_z_sign) * self.linear_speed,
        ])
        # pitch + = 아래로 숙임. 스틱 위(+1) * sign(-1) -> pitch 감소 -> 들기
        w = self._axis(self.axis_pitch, self.axis_pitch_sign) * self.pitch_speed
        moving = bool(v.any()) or w != 0.0

        if self.use_deadman:
            active = self._button(self.deadman_button)
        else:
            # deadman 없음: 조작 입력이 있거나 프리셋 이동 중이면 활성
            active = moving or pose_pressed is not None or self.goto is not None
        if active and not self.deadman_prev:
            self.was_moving = False
            # 활성화되는 순간 현재 자세에서 시작 (다른 명령으로 팔이 움직였어도 튀지 않게)
            self.q_cmd = self.start_q()
            self.target = self.kin.task(self.q_cmd)
            x, y, z, ph = self.target
            self.get_logger().info(
                f'teleop start: tcp=({x:.3f}, {y:.3f}, {z:.3f}) m, pitch={np.degrees(ph):.1f} deg')
        self.deadman_prev = active
        self.prev_buttons = list(self.joy.buttons)
        if not active:
            if self.goto is not None:
                self.get_logger().info(f'{self.goto[0]}: stopped (deadman released)')
            self.goto = None
            return

        # 동작 시작 시에만 하중 변경. 이전 모터 명령을 새 보상 기준으로 역변환해 점프 방지.
        if pose_pressed is not None or (moving and not self.was_moving):
            lo, hi = self.arm['gravity_grip_range']
            now = self.get_clock().now().nanoseconds * 1e-9
            loaded = (self.grip_time is not None and 0 <= now - self.grip_time < self.js.timeout
                      and self.grip_time - self.grip_since >= self.arm['grip_stable_time'] and lo < self.grip_sample <= hi)
            if loaded != self.loaded:
                self.loaded = loaded
                self.q_cmd = self.start_q()
                self.target = self.kin.task(self.q_cmd)
                self.get_logger().info(f'gravity: 250g={loaded}')
        self.was_moving = moving
        dt = 1.0 / self.rate
        if pose_pressed is not None:
            self.start_goto(*pose_pressed)   # 이동 중에 다른 자세 버튼을 누르면 그쪽으로 바꿈
        elif moving and self.goto is not None:
            # 프리셋 이동 중에 방향키/스틱을 움직이면 프리셋을 멈추고 직접 조종으로 넘어감
            self.get_logger().info(f'{self.goto[0]}: stopped (manual input)')
            self.goto = None
        if self.goto is not None:
            self.step_goto(dt)
            return
        if not moving:
            return
        if self.lead_exceeded():
            # 실제 팔이 명령을 못 따라오는 중 -> 따라올 때까지 목표를 더 밀지 않음
            self.get_logger().warn('arm is lagging behind the command, wait', throttle_duration_sec=1.0)
            return

        q, reason = cartesian_step(self.kin, self.q_cmd, v, w, dt, self.max_joint_step,
                                   self.violation, self.workspace.allows)
        if q is None:
            self.get_logger().warn(reason, throttle_duration_sec=1.0)
            return
        self.apply_step(q, dt)

    def apply_step(self, q, dt):
        self.q_cmd = q
        self.target = self.kin.task(q)
        self.send_joints(q, dt)

    def lead_exceeded(self, preset=None):
        """중력 보상 후 모터 명령과 측정 각도 차이가 한도를 넘으면 대기한다."""
        command = self.to_motor(self.q_cmd)
        errors = np.abs(command - self.q_meas)
        exceeded = float(np.max(errors)) > self.max_lead
        if exceeded and preset is not None:
            i = int(np.argmax(errors))
            self.get_logger().warn(
                f'{preset} 이동 대기: {self.kin.joint_names[i]} '
                f'명령 {np.degrees(command[i]):.1f}°, 실제 {np.degrees(self.q_meas[i]):.1f}°, '
                f'차이 {np.degrees(errors[i]):.1f}° (허용 {np.degrees(self.max_lead):.1f}°)',
                throttle_duration_sec=1.0)
        return exceeded

    def send_joints(self, q, dt):
        traj = JointTrajectory()
        traj.joint_names = self.kin.joint_names
        pt = JointTrajectoryPoint()
        self.q_sent = self.to_motor(q)
        pt.positions = self.q_sent.tolist()
        pt.time_from_start = Duration(seconds=3.0 * dt).to_msg()
        traj.points = [pt]
        self.traj_pub.publish(traj)

        tgt = PointStamped()
        tgt.header.frame_id = self.base_link
        tgt.header.stamp = self.get_clock().now().to_msg()
        tgt.point.x, tgt.point.y, tgt.point.z = (float(c) for c in self.target[:3])
        self.target_pub.publish(tgt)

    def start_goto(self, name, pose):
        # 거부된 프리셋도 이전 이동을 취소한다.
        self.goto = None
        self.goto = plan_preset(name, pose, self.q_cmd, self.kin, self.via_rotate_min,
                                self.via_pose, self.violation, self.workspace.allows, self.get_logger())

        if self.goto is not None:
            self.preset_paused = False
            self.preset_last_ok = self.feedback_at if self.feedback_at is not None else time.monotonic()
            self.preset_interruptions = self.js.interruptions

    def step_goto(self, dt):
        name = self.goto[0]
        if self.lead_exceeded(name):
            return
        q, remaining = preset_step(self.goto, self.q_cmd, self.ready_speed, dt)
        self.apply_step(q, dt)
        self.goto = remaining
        if remaining is None:
            correction = np.round(-np.degrees(self.grav.offset(q, self.loaded)), 2)
            self.get_logger().info(f'{name}: reached gravity correction [deg]={correction}')

def main():
    rclpy.init()
    node = JoyTeleop()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
