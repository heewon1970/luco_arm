# luco_arm

Luco 매니퓰레이터(팔 4축 + 그리퍼, 다이나믹셀) ROS 2 Jazzy 패키지 모음.

| 패키지 | 내용 |
|---|---|
| `luco_arm_bringup` | 팔/그리퍼만 띄우는 bringup (진입점 xacro, 팔 ros2_control `ros2_control/luco_arm.ros2_control.xacro`, 컨트롤러 설정, launch) |
| `luco_arm_teleop` | 게임패드로 끝점(x, y, z, 접근 각도)을 조종하는 텔레옵 (수치 IK) |

로봇 모델은 **팀 `luco_ws` 의 `luco_description`** 을 쓴다 (이 저장소에는 없음).
같은 워크스페이스에 `luco_description` 이 있어야 빌드/실행된다.

- `luco_description` 의 관절 한계는 모터 범위와 달라서(arm_joint1 continuous 등),
  텔레옵은 `joy_teleop.yaml` 의 `joint_lower/upper` 로 따로 제한한다.
- 2026-12-04 새 CAD 반영: 팔 아래 10 mm 스페이서(`arm_spacer_link`), 손목 roll(`arm_joint5`) 없음
  (그리퍼 베이스가 `arm_link4` 에 고정), 팔 관절 축이 약 1.76도 기울어짐.
  텔레옵의 `tcp_offset`, `approach_axis`, 작업 공간 박스를 여기에 맞춰 고침.
- 그리퍼는 `gripper_left_joint1` 하나만 구동 관절이다. 팀 `luco_description` 은 오른쪽 손가락
  (`gripper_right_joint1`)이 독립 관절이라, `arm_bringup.launch.py` 가 모델을 읽은 뒤 **메모리에서만**
  `gripper_left_joint1` 의 mimic(x-1)으로 바꿔서 쓴다 (`luco_description` 파일은 수정하지 않음).
  그래서 RViz 에서 양쪽이 같이 움직인다. 실제 모터는 transmission 행렬로 양쪽(ID 5, 6) 다 움직임.

## 하드웨어

| 관절 | 다이나믹셀 ID | 모델 | Operating Mode |
|---|---|---|---|
| `arm_joint1` (yaw) | 1 | MX-64(2.0) | 3 Position |
| `arm_joint2` (pitch) | 2 | MX-106(2.0) | 3 Position |
| `arm_joint3` (pitch) | 3 | MX-106(2.0) | 3 Position |
| `arm_joint4` (pitch) | 4 | MX-64(2.0) | 3 Position |
| 그리퍼 왼쪽 | 5 | MX-64(2.0) | 5 Current-based Position |
| 그리퍼 오른쪽 | 6 | MX-64(2.0) | 5 Current-based Position |

- U2D2, 1 Mbps, Protocol 2.0
- 그리퍼는 ros2_control 에서 관절 1개(`gripper_left_joint1`)이고, transmission 행렬로 모터 2개(ID 5: +, ID 6: −)에 나눠 보냄
- 0 rad = 모터 값 2048. 조립 후 Homing Offset 으로 URDF 0 rad 자세가 2048 이 되게 맞출 것
- 모터 Position Limit (2026-12-14 영점 재설정 후, `luco_arm.ros2_control.xacro` 에서 시작할 때마다 씀):
  ID 1 = 0~4095 (±180도), ID 2 = 2048~4095 (0~180도), ID 3 = 2048~3590 (0~135.5도), ID 4 = 1024~3072 (±90도).
  Wizard 로 한계를 바꾸면 xacro 의 `min_pos` / `max_pos` 와 `joy_teleop.yaml` 의 `joint_lower/upper` 도 같이 바꿀 것

## 설치

워크스페이스의 `src` 폴더에서:

```bash
git clone <이 저장소 주소> luco_arm
```

실제 다이나믹셀을 쓸 때만 (mock 만 쓸 때는 생략):

```bash
vcs import < luco_arm/dynamixel.repos
```

`vcs` 가 없으면 직접 클론:

```bash
git clone -b jazzy https://github.com/ROBOTIS-GIT/DynamixelSDK.git
git clone -b jazzy https://github.com/ROBOTIS-GIT/dynamixel_interfaces.git
git clone -b jazzy https://github.com/ROBOTIS-GIT/dynamixel_hardware_interface.git
```

빌드 (워크스페이스 최상위 폴더에서):

```bash
colcon build --symlink-install && source install/setup.bash
```

## 실행

모터 없이 (mock):

```bash
ros2 launch luco_arm_bringup arm_bringup.launch.py use_mock_arm:=true
```

실제 다이나믹셀:

```bash
ros2 launch luco_arm_bringup arm_bringup.launch.py
```

컨트롤러가 켜지면 팔이 6 초 동안 ○ home 자세(텔레옵 yaml 의 `home` 프리셋)로 간다. 끄려면 `go_home:=false`.

포트 기본값은 `/dev/mani_luco` 이다 (Luco 의 udev 규칙이 U2D2(시리얼 FT2N06S5)에 붙이는 이름, USB latency_timer 1 ms 도 같이 설정)
(`/dev/ttyUSB*` 번호는 IMU 등과 순서가 바뀔 수 있음). 이 U2D2 에는 팀 카메라 팬 모터(ID 0)도 같이 달려 있어서,
`lucoCV` 의 `pan_state_node` 와 동시에 쓸 수 없다.

게임패드 텔레옵 (bringup 을 먼저 띄운 뒤):

```bash
ros2 launch luco_arm_teleop joy_teleop.launch.py
```

게임패드가 다른 PC 에 연결돼 있으면 그 PC 에서 `ros2 run joy game_controller_node` 를 실행하고,
텔레옵은 `start_joy:=false` 로 띄운다. 두 PC 의 `ROS_DOMAIN_ID` 와 `RMW_IMPLEMENTATION` 을 맞출 것.

### 게임패드 (game_controller_node, Xbox / DualSense 공통)

| 입력 | 동작 |
|---|---|
| 방향키 위/아래 | 앞/뒤 (위 = 팔이 뻗은 쪽, 카메라 쪽) |
| 방향키 왼쪽/오른쪽 | 좌/우 |
| 왼쪽 스틱 위/아래 | 올리기 / 내리기 (누른 만큼 속도) |
| 오른쪽 스틱 위/아래 | 접근 각도 들기 / 숙이기 (끝 위치는 유지) |
| RT(R2) / LT(L2) | 그리퍼 닫기 / 열기 |
| B(○) | 프리셋: 초기 위치 (접힌 팔이 몸체에 얹히는 자세) |
| Y(△) | 프리셋: 파지 자세 (그리퍼가 아래를 봄, 팔 앞 32 cm) |
| X(□) | 프리셋: 회전축만 약 180도 돌리기 (나머지 관절은 그대로) |
| A(✕) | 통신이 끊겨 팔이 꺼졌을 때 다시 켜기 (하드웨어 재연결 + 컨트롤러 시작) |

버튼을 누르고 있을 필요 없이 바로 움직인다. 프리셋 이동 중에 방향키나 스틱을 움직이면 그 자리에서 멈춘다.
L1 을 누르고 있는 동안만 움직이게 하려면 `use_deadman: true`.

매핑과 속도는 `luco_arm_teleop/config/joy_teleop.yaml` 에서 바꾼다. 프리셋은 `preset_buttons`, `preset_names`, `preset_poses` 에 하나씩 더 넣으면 추가된다.

### 작업 공간 제한

텔레옵은 MoveIt 없이 간단한 박스로 충돌을 막는다 (`arm_base_link` 기준).

- **허용 박스** (`workspace_min/max`): TCP 가 바닥이나 최대 범위를 넘지 않게
- **금지 박스** (`keep_out_boxes`): 팔꿈치, 손목, 그리퍼 몸체, TCP 가 본체/라이다/카메라 마스트에 들어가지 않게
- 이미 금지 영역에 걸친 자세(예: 접힌 자세)에서는 빠져나가는 방향으로만 움직일 수 있다
- RViz 에서 MarkerArray 디스플레이로 `/arm_joy_teleop/workspace` 를 보면 박스가 보인다

기본값은 URDF 충돌 모양에 여유를 더한 **초기값**이다. 조립한 로봇에서 실측해서 맞출 것.
링크 사이(검사 지점 사이)의 충돌은 잡지 못한다.
