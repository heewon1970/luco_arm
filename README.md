# luco_arm

Luco 매니퓰레이터(팔 4축 + 그리퍼, 다이나믹셀) ROS 2 Jazzy 패키지 모음.

| 패키지 | 내용 |
|---|---|
| `luco2_description` | 로봇 URDF/메시, ros2_control 설정 (바퀴: `luco.ros2_control.xacro`, 팔: `luco_arm.ros2_control.xacro`) |
| `luco_arm_bringup` | 팔/그리퍼만 띄우는 bringup (진입점 xacro, 컨트롤러 설정, launch) |
| `luco_arm_teleop` | 게임패드로 끝점(x, y, z, 접근 각도)을 조종하는 텔레옵 (수치 IK) |

## 하드웨어

| 관절 | 다이나믹셀 ID | 모델 | Operating Mode |
|---|---|---|---|
| `arm_joint1` (yaw) | 1 | MX-106(2.0) | 3 Position |
| `arm_joint2` (pitch) | 2 | MX-106(2.0) | 3 Position |
| `arm_joint3` (pitch) | 3 | MX-106(2.0) | 3 Position |
| `arm_joint4` (pitch) | 4 | MX-106(2.0) | 3 Position |
| 그리퍼 왼쪽 | 5 | MX-64(2.0) | 5 Current-based Position |
| 그리퍼 오른쪽 | 6 | MX-64(2.0) | 5 Current-based Position |

- U2D2, 1 Mbps, Protocol 2.0
- 그리퍼는 ros2_control 에서 관절 1개(`gripper_left_joint1`)이고, transmission 행렬로 모터 2개(ID 5: +, ID 6: −)에 나눠 보냄
- 0 rad = 모터 값 2048. 조립 후 Homing Offset 으로 URDF 0 rad 자세가 2048 이 되게 맞출 것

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
ros2 launch luco_arm_bringup arm_bringup.launch.py port:=/dev/ttyUSB0
```

게임패드 텔레옵 (bringup 을 먼저 띄운 뒤):

```bash
ros2 launch luco_arm_teleop joy_teleop.launch.py
```

게임패드가 다른 PC 에 연결돼 있으면 그 PC 에서 `ros2 run joy game_controller_node` 를 실행하고,
텔레옵은 `start_joy:=false` 로 띄운다. 두 PC 의 `ROS_DOMAIN_ID` 와 `RMW_IMPLEMENTATION` 을 맞출 것.

### 게임패드 (game_controller_node, Xbox / DualSense 공통)

| 입력 | 동작 |
|---|---|
| LB / L1 누른 채로 | 조종 활성화 (떼면 정지) |
| 왼쪽 스틱 | 앞/뒤, 좌/우 |
| RT(R2) / LT(L2) | 올리기 / 내리기 (누른 만큼 속도) |
| 오른쪽 스틱 위/아래 | 접근 각도 들기 / 숙이기 (끝 위치는 유지) |
| A(✕) / B(○) | 그리퍼 닫기 / 열기 |

매핑과 속도는 `luco_arm_teleop/config/joy_teleop.yaml` 에서 바꾼다.
