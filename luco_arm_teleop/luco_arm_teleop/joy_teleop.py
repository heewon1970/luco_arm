"""조이스틱으로 팔 끝점(TCP)의 위치와 접근 각도를 직접 조종하는 노드.

조이스틱은 팀 luco_joy 가 읽음. 이 노드는 팔 모드일 때 luco_joy 가 넘겨 주는 /arm_joy 를 받아 IK 로 팔을 움직임.

- 기본은 누르는 버튼 없이 바로 조종 (use_deadman: true 면 L1 을 누르고 있는 동안만 움직임)
- 방향키: 앞/뒤(x), 좌/우(y) / 왼쪽 스틱 위아래: 올리기/내리기(z) / 오른쪽 스틱 위아래: 접근 각도
- 입력 -> 목표 (x, y, z, pitch) 를 조금씩 이동 -> 수치 IK -> /arm_controller/joint_trajectory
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
import numpy as np
import rclpy
from control_msgs.action import ParallelGripperCommand
from control_msgs.msg import JointTrajectoryControllerState
from controller_manager_msgs.srv import SetHardwareComponentState, SwitchController
from geometry_msgs.msg import PointStamped
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.lifecycle import Node, TransitionCallbackReturn
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Joy, JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from visualization_msgs.msg import Marker, MarkerArray

from luco_arm_common import arm_config
from luco_arm_common.gravity import GravityModel


class JoyTeleop(Node):

    def __init__(self):
        super().__init__('arm_joy_teleop')
        # 조종 값은 config/joy_teleop.yaml 에서만 정함 (코드에 기본값을 두면 yaml 과 어긋나서 헷갈림).
        # yaml 에 빠진 값이 있으면 바로 에러. launch 로 실행할 것 (ros2 launch luco_arm_teleop joy_teleop.launch.py)
        # 팔 자체의 값(기구학, 한계, 그리퍼, 프리셋 자세, 작업 공간)은 luco_arm_common/config/arm.yaml (자동 파지와 같이 씀)
        def p(name):
            v = self.declare_parameter(name, descriptor=ParameterDescriptor(dynamic_typing=True)).value
            if v is None:
                raise ValueError(f"'{name}' is missing in joy_teleop.yaml")
            return v

        self.arm = arm_config.load()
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
        self.deadzone = p('deadzone')
        # 이 시간 동안 /joy 가 안 오면 멈춤 (조이스틱 연결이 끊겨도 계속 움직이지 않게)
        self.joy_timeout = p('joy_timeout')
        # 조이스틱 번호는 luco_joy 의 joy_format.hpp (joy_node 원시 번호, DualSense) 와 같음
        # use_deadman true 면 deadman 버튼을 누르고 있는 동안만 움직임 (떼면 정지, 프리셋 이동도 멈춤)
        self.use_deadman = p('use_deadman')
        self.deadman_button = p('deadman_button')     # LB / L1
        # 통신이 끊겨 팔 하드웨어/컨트롤러가 꺼졌을 때 이 버튼으로 다시 켬 (기본 ✕)
        self.recover_button = p('recover_button')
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
        if len(buttons) != len(poses):
            raise ValueError(f'preset_buttons ({len(buttons)}) must match arm.yaml preset_names ({len(poses)})')
        self.presets = [(b, n, q) for b, (n, q) in zip(buttons, poses.items())]
        self.ready_speed = p('preset_speed')  # 프리셋 자세로 갈 때 속도 (rad/s, 가장 많이 도는 관절 기준)
        # 관절1 을 이만큼 넘게 돌리는 프리셋은 via_pose(○ home)를 먼저 들렀다가 감 (팔을 뻗은 채 돌면 관절2 가 한계 전류)
        self.via_rotate_min = p('via_rotate_min')                           # rad, 0 이하 = 끔
        self.via_pose = np.array(p('via_pose'), dtype=float)                # 관절 4개 [rad]
        # 중력 보정: 모터에 보내는 각도 = 원하는 각도 - gain * scale * (중력 토크 [N*m], URDF 무게로 계산).
        # 무게 때문에 처지는 만큼(모터 처짐 + 링크/연결부 휨) 미리 반대로 더 올려서 보냄.
        # gain 0 = 끔. 맞추는 법은 joy_teleop.yaml 설명 참고
        self.grav_gain = p('gravity_comp_gain')                 # rad / (N*m)
        self.grav_scale = np.array(p('gravity_comp_scale'), dtype=float)
        self.grav_max = p('gravity_comp_max')                  # rad, 관절마다 보정 상한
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
        self.prev_buttons = []
        self.deadman_prev = False
        self.goto = None            # 정해진 자세로 이동 중이면 (이름, 관절각, 다음에 갈 관절각 목록)
        self.mode = 'drive'
        self.recovering = False
        self.timer = None
        self.handles = []           # configure 에서 만든 구독/발행/클라이언트 (cleanup 에서 정리)
        if autostart and self.trigger_configure() == TransitionCallbackReturn.SUCCESS:
            self.trigger_activate()

    # ---------------- 라이프사이클 ----------------
    def on_configure(self, state):
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        sub = self.create_subscription
        self.handles = [
            sub(String, '/robot_description', self.on_description, latched),
            sub(JointState, '/joint_states', self.on_joint_states, 10),
            # 조이스틱은 luco_joy 만 읽음. 만들기 버튼으로 팔 모드가 되면 luco_joy 가 /arm_joy 로 넘겨 주고 /teleop_mode 를 바꿈
            sub(Joy, '/arm_joy', self.on_joy, 10),
            sub(String, '/teleop_mode', self.on_mode, latched),
            sub(JointTrajectoryControllerState, '/arm_controller/controller_state', self.on_ctrl_state, 10),
        ]
        self.traj_pub = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
        self.target_pub = self.create_publisher(PointStamped, '~/target', 10)
        # 작업 공간 박스를 RViz 에서 볼 수 있게 (MarkerArray 디스플레이 추가, 토픽 ~/workspace)
        self.marker_pub = self.create_publisher(MarkerArray, '~/workspace', latched)
        self.marker_pub.publish(self.workspace_markers())
        self.gripper = ActionClient(self, ParallelGripperCommand, '/gripper_controller/gripper_cmd')
        self.hw_client = self.create_client(
            SetHardwareComponentState, '/controller_manager/set_hardware_component_state')
        self.switch_client = self.create_client(SwitchController, '/controller_manager/switch_controller')
        # 팔 전원 노드(luco_arm_grasp 의 arm_hardware). 꺼 둔 동안(주행 중 U2D2 를 팬이 씀)에는 ✕ 로 다시 켜지 않음
        self.power_client = self.create_client(GetState, '/arm_hardware/get_state')
        self.handles += [self.traj_pub, self.target_pub, self.marker_pub, self.gripper,
                         self.hw_client, self.switch_client, self.power_client]
        self.get_logger().info('configured, waiting for /robot_description and /joint_states ...')
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state):
        self.deadman_prev = False   # 다시 켜질 때 지금 자세에서 시작 (그동안 다른 노드가 팔을 움직였을 수 있음)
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
            self.grav = GravityModel(msg.data, self.base_link, self.kin.joint_names)
        except ValueError as e:
            self.grav = None
            self.get_logger().error(f'gravity model setup failed, compensation OFF: {e}')
        if self.grav is not None and self.grav_gain > 0.0:
            self.get_logger().info(
                f'gravity compensation ON: gain {self.grav_gain} rad/(N*m), '
                f'scale {self.grav_scale.tolist()}, max {self.grav_max} rad')
        else:
            self.get_logger().info('gravity compensation OFF (gravity_comp_gain = 0)')

    def tilt_factor(self, q):
        """중력 보정 계수 맞추기용: 그리퍼가 아래로 기우는 각도 = gain * 이 값 [N*m] (gain 0 일 때).
        (그리퍼 아래 기울기 = 관절2 처짐 - 관절3 처짐 - 관절4 처짐, 처짐 = gain * 토크)"""
        t = self.grav_scale * self.grav.torque(q)
        return float(t[1] - t[2] - t[3])

    def grav_offset(self, q):
        """중력 때문에 처지는 양 [rad] (관절별). 보낼 때는 이만큼 빼서(= 반대로 더 올려서) 보냄."""
        if self.grav is None or self.grav_gain <= 0.0:
            return np.zeros(len(q))
        d = self.grav_gain * self.grav_scale * self.grav.torque(q)
        return np.clip(d, -self.grav_max, self.grav_max)

    def to_motor(self, q):
        """원하는 관절각 -> 모터에 보낼 관절각 (중력 보정 포함)."""
        return np.clip(q - self.grav_offset(q), self.kin.lower, self.kin.upper)

    def from_motor(self, q_sent):
        """모터에 보낸 관절각 -> 원하는 관절각 (to_motor 의 역, 몇 번 반복으로 충분)."""
        q = q_sent.copy()
        for _ in range(3):
            q = q_sent + self.grav_offset(q)
        return q

    def workspace_markers(self):
        arr = MarkerArray()
        boxes = [(self.workspace.lo, self.workspace.hi, (0.2, 0.6, 1.0, 0.08))]
        for b in self.workspace.boxes:
            # 아래쪽이 -1 m 처럼 길게 잡힌 박스는 보기 좋게 바닥(허용 박스 아래면)에서 자름
            lo = np.array([b[0], b[2], max(b[4], self.workspace.lo[2])])
            hi = np.array([b[1], b[3], b[5]])
            boxes.append((lo, hi, (1.0, 0.2, 0.2, 0.35)))
        for i, (lo, hi, rgba) in enumerate(boxes):
            m = Marker()
            m.header.frame_id = self.base_link
            m.ns = 'workspace' if i == 0 else 'keep_out'
            m.id = i
            m.type = Marker.CUBE
            m.action = Marker.ADD
            c = (lo + hi) / 2.0
            m.pose.position.x, m.pose.position.y, m.pose.position.z = (float(v) for v in c)
            m.pose.orientation.w = 1.0
            m.scale.x, m.scale.y, m.scale.z = (float(v) for v in (hi - lo))
            m.color.r, m.color.g, m.color.b, m.color.a = rgba
            arr.markers.append(m)
        return arr

    def violation(self, q):
        return self.workspace.violation(
            self.kin.tcp_position(q), self.kin.link_positions(q, self.check_links))

    def on_joint_states(self, msg):
        if self.kin is None:
            return
        pos = dict(zip(msg.name, msg.position))
        if all(n in pos for n in self.kin.joint_names):
            self.q_meas = np.array([pos[n] for n in self.kin.joint_names])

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
            if age < 0.5 and np.max(np.abs(self.q_ref - q)) < 0.15:
                q = self.q_ref.copy()
        # 기준값/측정값은 '모터 각도'(중력 보정 포함) -> 원하는 관절각으로 되돌림
        return np.clip(self.from_motor(q), self.kin.lower, self.kin.upper)

    def on_joy(self, msg):
        self.joy = msg
        self.joy_time = self.get_clock().now()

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

    def _pressed(self, idx):
        was = 0 <= idx < len(self.prev_buttons) and self.prev_buttons[idx] == 1
        return self._button(idx) and not was

    def recover(self):
        """통신 실패로 꺼진 팔 하드웨어를 다시 켜고(다이나믹셀 재연결·초기화), 컨트롤러를 다시 켬."""
        if self.recovering:
            return
        if not (self.hw_client.service_is_ready() and self.switch_client.service_is_ready()):
            self.get_logger().warn('recover: controller_manager services not ready')
            return
        self.recovering = True
        self.goto = None
        if self.power_client.service_is_ready():
            self.power_client.call_async(GetState.Request()).add_done_callback(self._on_power_state)
        else:
            self._reactivate()   # arm_hardware 노드가 없으면 예전처럼 바로 다시 켬

    def _on_power_state(self, fut):
        res = fut.result()
        if res is not None and res.current_state.id != State.PRIMARY_STATE_ACTIVE:
            self.recovering = False
            self.get_logger().warn(f'recover: 팔 전원이 꺼져 있음 (arm_hardware {res.current_state.label}). '
                                   '주행 중에는 U2D2 를 팬이 쓰므로 ✕ 로 켜지 않음')
            return
        self._reactivate()

    def _reactivate(self):
        self.get_logger().info('recover: reactivating LucoArmSystem ...')
        req = SetHardwareComponentState.Request()
        req.name = 'LucoArmSystem'
        req.target_state = State(id=State.PRIMARY_STATE_ACTIVE, label='active')
        self.hw_client.call_async(req).add_done_callback(self._on_hw_active)

    def _on_hw_active(self, fut):
        res = fut.result()
        if res is None or not res.ok:
            self.recovering = False
            state = res.state.label if res is not None else '?'
            self.get_logger().error(f'recover: hardware did not come back (state: {state}). '
                                    'Check the cable/power, then restart bringup')
            return
        req = SwitchController.Request()
        req.activate_controllers = ['joint_state_broadcaster', 'arm_controller', 'gripper_controller']
        req.strictness = SwitchController.Request.BEST_EFFORT   # 이미 켜진 컨트롤러는 그대로 둠
        self.switch_client.call_async(req).add_done_callback(self._on_switched)

    def _on_switched(self, fut):
        self.recovering = False
        res = fut.result()
        if res is None or not res.ok:
            self.get_logger().error('recover: controllers did not start')
            return
        self.deadman_prev = False   # 다음 입력 때 현재 자세에서 다시 시작
        self.get_logger().info('recover: arm is back')

    def on_mode(self, msg):
        if msg.data != self.mode:
            self.get_logger().info(f'mode: {msg.data} (luco_joy 만들기 버튼으로 전환)')
        self.mode = msg.data

    def send_gripper(self, position):
        if not self.gripper.server_is_ready():
            self.get_logger().warn('gripper action server not ready')
            return
        goal = ParallelGripperCommand.Goal()
        goal.command.name = [self.arm['gripper_joint']]
        goal.command.position = [float(position)]
        self.gripper.send_goal_async(goal)

    def on_timer(self):
        if self.kin is None or self.q_meas is None or self.joy is None:
            return
        age = (self.get_clock().now() - self.joy_time).nanoseconds * 1e-9
        if age > self.joy_timeout:
            if self.deadman_prev:
                self.get_logger().warn('/arm_joy timeout, stop')
            self.deadman_prev = False
            self.goto = None
            return

        if self.mode != 'arm':
            # 주행 모드: 팔 입력은 무시 (모드를 바꾸는 순간 마지막 /arm_joy 로 더 움직이지 않게)
            self.prev_buttons = list(self.joy.buttons)
            self.deadman_prev = False
            self.goto = None
            return

        if self._pressed(self.recover_button):
            self.recover()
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
        if self.lead() > self.max_lead:
            # 실제 팔이 명령을 못 따라오는 중 -> 따라올 때까지 목표를 더 밀지 않음
            self.get_logger().warn('arm is lagging behind the command, wait', throttle_duration_sec=1.0)
            return

        delta = np.array([*(v * dt), w * dt])
        new_target, q, ok = self.target + delta, None, False
        # 관절이 한 주기에 max_joint_step 보다 많이 돌아야 하면 거부하지 않고 이동량을 줄여서 다시 풂
        # (= 그 자세에서는 자동으로 느려짐). 특이점 근처처럼 아무리 줄여도 안 되면 그때 멈춤
        for _ in range(4):
            # 한 주기 이동은 보통 2~5번에 풀림. 못 가는 목표에서 60번 다 돌며 주기를 넘기지 않게 15번으로 제한
            q, ok = self.kin.ik(new_target, self.q_cmd, max_iter=15)
            if not ok:
                break
            step = float(np.max(np.abs(q - self.q_cmd)))
            if step <= self.max_joint_step:
                break
            delta = delta * (0.95 * self.max_joint_step / step)
            new_target = self.target + delta
            ok = False
        if not ok:
            # 도달 불가(작업 공간 끝, 관절 한계, 특이점) -> 이번 이동은 무시
            self.get_logger().warn('target unreachable, hold', throttle_duration_sec=1.0)
            return
        if not self.workspace.allows(self.violation(self.q_cmd), self.violation(q)):
            # 바닥/최대 범위 밖이거나 본체·라이다·카메라 쪽으로 더 들어가는 이동 -> 무시
            self.get_logger().warn('workspace limit, hold', throttle_duration_sec=1.0)
            return

        self.target, self.q_cmd = new_target, q
        self.send_joints(q, dt)

    def lead(self):
        """모터에 보내는 각도가 실제 측정 각도보다 얼마나 앞서 있는지 [rad]."""
        return float(np.max(np.abs(self.to_motor(self.q_cmd) - self.q_meas)))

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
        """정해진 자세로 가는 관절 공간 직선 경로를 미리 검사하고, 괜찮으면 이동 시작.
        pose 의 nan 관절은 지금 각도를 그대로 둠 (예: 회전축만 돌리는 프리셋).
        관절1 을 via_rotate_min 넘게 돌려야 하면 via_pose 를 먼저 들렀다가 감."""
        pose = np.where(np.isnan(pose), self.q_cmd, pose)
        lo, hi = self.kin.lower, self.kin.upper
        if np.any(pose < lo) or np.any(pose > hi):
            self.get_logger().error(f'{name} {pose.tolist()} is outside joint limits {lo} ~ {hi}')
            return
        legs = [pose]
        if 0.0 < self.via_rotate_min < abs(pose[0] - self.q_cmd[0]) and not np.allclose(pose, self.via_pose):
            legs = [self.via_pose, pose]
        start = self.q_cmd.copy()
        prev = self.violation(start)
        for leg in legs:
            n = max(2, int(np.ceil(np.max(np.abs(leg - start)) / 0.02)))
            for s in np.linspace(0.0, 1.0, n + 1)[1:]:
                v = self.violation(start + (leg - start) * s)
                if not self.workspace.allows(prev, v):
                    self.get_logger().warn(f'{name}: path goes into a keep-out area, move the arm away first')
                    return
                prev = v
            start = leg
        self.goto = (name, legs[0], legs[1:])
        via = f' (via {np.round(self.via_pose, 2).tolist()})' if len(legs) > 1 else ''
        self.get_logger().info(f'{name}: moving to {np.round(pose, 2).tolist()} rad{via}')

    def step_goto(self, dt):
        if self.lead() > self.max_lead:
            return   # 실제 팔이 따라올 때까지 기다림
        name, pose, rest = self.goto
        step = pose - self.q_cmd
        m = float(np.max(np.abs(step)))
        s = self.ready_speed * dt
        q = pose.copy() if m <= s else self.q_cmd + step * (s / m)
        self.q_cmd = q
        self.target = self.kin.task(q)
        self.send_joints(q, dt)
        if m <= s and rest:
            self.goto = (name, rest[0], rest[1:])   # 다음 단계
        elif m <= s:
            self.goto = None
            msg = f'{name}: reached'
            if self.grav is not None:
                msg += (f' (gravity tilt factor {self.tilt_factor(pose):.1f} N*m: '
                        f'gravity_comp_gain = 아래로 기운 각도[rad] / 이 값)')
            self.get_logger().info(msg)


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
