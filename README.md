# luco_arm

Luco 매니퓰레이터(팔 4축 + 그리퍼, 다이나믹셀) ROS 2 Jazzy 패키지 모음.

| 패키지 | 내용 |
|---|---|
| `luco_arm_common` | 팔 공통: 설정 `config/arm.yaml`(기구학, 관절 한계, 그리퍼, 프리셋 자세, 작업 공간), 기구학(FK, 수치 IK, 해석적 IK), 중력 토크, 작업 공간 제한 |
| `luco_arm_teleop` | 게임패드로 끝점(x, y, z, 접근 각도)을 조종하는 텔레옵 (매 주기 DLS Velocity IK 1회 후 관절 속도 적분). 라이프사이클 노드 |
| `luco_arm_grasp` | 구호물품 상자 자동 파지 `grasp_supply` (Task Planner 의 GRASP_SUPPLY 단계), victim 상자 정렬 `victim_align`, 상자 좌표 확인 도구 `box_target` |
| `luco_arm_hardware` | 팔 켜기·끄기·복구 노드 `arm_hardware`, 실물 하드웨어 플러그인 `luco_arm_hardware/ArmSystem` (그리퍼 유지 전류, `/arm/hardware_feedback`, 과부하 복구). 자세한 내용은 [luco_arm_hardware/README.md](luco_arm_hardware/README.md) |
| `luco_arm_moveit_config` | MoveIt 2 설정 (계획기 RRTConnect) |

팔 bringup 은 **팀 `luco_bringup`** 의 `luco.launch.py` 에 들어 있다 (2026-12-15 `luco_arm_bringup` 에서 옮김).
팔 ros2_control 은 바퀴 것 옆 `luco_description/ros2_control/luco_arm.ros2_control.xacro`
(`luco.ros2_control.xacro` 가 `with_arm:=true` 일 때 include), 컨트롤러 설정은 `luco_bringup/config/arm_controllers.yaml`.
로봇 모델은 **팀 `luco_description`** 을 쓴다. 둘 다 이 저장소에는 없고 같은 워크스페이스에 있어야 한다.

- `luco_description` 의 관절 한계는 모터 범위와 달라서(arm_joint1 continuous 등),
  모터 범위에 맞춘 관절 한계는 `luco_description` URDF 의 `<limit>` 에 넣었고, 팔 노드와 MoveIt 이 모두 그 값을 쓴다.
- 2026-12-04 새 CAD 반영: 팔 아래 10 mm 스페이서(`arm_spacer_link`), 손목 roll(`arm_joint5`) 없음
  (그리퍼 베이스가 `arm_link4` 에 고정). CAD 에서는 팔 평면이 약 1.76도 돌아가 있지만 실제 팔은 일자라서
  `luco_description` 의 `arm_yaw_fix` 로 바로잡음 (2026-12-16).
- 그리퍼는 `gripper_left_joint1` 하나만 구동 관절이다. 오른쪽 손가락(`gripper_right_joint1`)은
  `luco_description` 에서 왼쪽의 mimic(x -1)이라 RViz 에서 양쪽이 같이 움직인다.
  ID 5 모터 하나가 기어로 양쪽 손가락을 구동함.

## 하드웨어

| 관절 | 다이나믹셀 ID | 모델 | Operating Mode |
|---|---|---|---|
| `arm_joint1` (yaw) | 1 | MX-64(2.0) | 3 Position |
| `arm_joint2` (pitch) | 2 | MX-106(2.0) | 3 Position |
| `arm_joint3` (pitch) | 3 | MX-106(2.0) | 3 Position |
| `arm_joint4` (pitch) | 4 | MX-64(2.0) | 3 Position |
| 그리퍼 v2 | 5 | MX-64(2.0) | 5 Current-based Position |

- U2D2, 1 Mbps, Protocol 2.0
- ID 5 Reverse Mode 유지. `gripper_left_joint1`은 열림 0 rad(2048), 닫힘 +π/2 rad(3072). 닫기 목표 +1.4 rad, 빈손 판정 상한 `grip_max` +1.25 rad (실측 조정 필요).
- 0 rad = 모터 값 2048. 조립 후 Homing Offset 으로 URDF 0 rad 자세가 2048 이 되게 맞출 것
- 모터 Position Limit (2026-12-14 영점 재설정 후, `luco_arm.ros2_control.xacro` 에서 시작할 때마다 씀):
  ID 1 = 0~4095 (±180도), ID 2 = 2048~4095 (0~180도), ID 3 = 2048~3590 (0~135.5도), ID 4 = 1024~3072 (±90도).
  Wizard 로 한계를 바꾸면 xacro 의 `min_pos` / `max_pos` 와 URDF(`luco_description`) 의 팔 관절 `<limit>` 도 같이 바꿀 것
- 버스 배선 (2026-12-22): 데이터 1→0→2→3→4→5. 12 V 는 두 갈래 (A: 1→0→2→3, B: 4→5). ID 0 은 팀 카메라 팬.
  다이나믹셀 TTL 버스에 종단 저항을 달지 말 것 (2026-12-23, 달았을 때 ID 0/1/4 응답이 깨짐)
- 관절 1 은 place_lidar 쪽으로 약 -177도까지 돈다. 케이블이 당기면 -172도 근처에서 막혀 전류가 2 A 넘게 쌓인다
  (2026-12-24 실물). 배선을 바꾼 뒤에는 □ 자세까지 돌려서 확인할 것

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

로봇 전체(바퀴 + 팔 + 주행 등)는 팀 bringup 하나로 띄운다:

```bash
ros2 launch luco_bringup luco.launch.py
```

팔 관련 인자:

| 인자 | 기본값 | 뜻 |
|---|---|---|
| `with_arm` | true | 팔/그리퍼를 같이 띄움. false 면 바퀴만 |
| `use_mock` | false | 바퀴(와 기본으로 팔도) mock |
| `use_mock_arm` | `use_mock` 값 | 팔만 따로 mock/실물 (예: 바퀴 실물 + 팔 mock) |
| `arm_port` | `/dev/mani_luco` | U2D2 포트 |
| `go_home` | true | 팔 컨트롤러가 켜지면 6 초 동안 ○ home 자세(`arm.yaml` 의 `home` 프리셋)로 |
| `with_rviz` | false | RViz |

모두 mock, 팔만 볼 때 (주행/카메라 끄기):

```bash
ros2 launch luco_bringup luco.launch.py use_mock:=true with_nav:=false with_guard:=false with_joy:=false with_cameras:=false
```

바퀴와 팔은 같은 controller_manager 에 하드웨어만 따로(`LucoSystem`, `LucoArmSystem`) 들어간다.
✕ 버튼은 `arm_hardware` 노드의 `/arm_hardware/recover` (std_srvs/Trigger)를 호출한다.
노드가 active이고 파지·MoveIt·팔·그리퍼 액션이 종료된 뒤에만 수동 복구를 요청한다.
하드웨어와 컨트롤러(JSB, 팔, 그리퍼, 로드된 팬)를 확인하고 새 관절 상태를 기다린다.
노드 없이 텔레옵만 실행하면 ✕ 복구를 사용할 수 없다. 중단된 궤적은 자동 재개하지 않는다.

포트 기본값은 `/dev/mani_luco` 이다. udev 규칙 `udev/99-usb-mani-luco.rules` 가 U2D2(시리얼 FT4TFV9T, 2026-12-23 교체)에 이 이름을 붙이고
USB latency_timer 를 1 ms 로 낮춘다 (기본 16 ms 면 100 Hz 에서 통신 실패). 새 PC 에서는 파일 안의 설치 명령으로 넣을 것
(`/dev/ttyUSB*` 번호는 IMU 등과 순서가 바뀔 수 있음). 이 U2D2 에는 팀 카메라 팬 모터(ID 0)도 같이 달려 있다.
(2026-12-17) 팬은 팀 bringup `pan_dxl:=true`(기본)일 때 팔과 같은 `LucoArmSystem` 에 들어가고 `pan_controller` 로 돈다.
그래서 `arm_hardware` 가 팔을 끌 때(inactive) 하드웨어는 켜 두고 팔·그리퍼 컨트롤러만 끈다
(하드웨어를 내리면 팬이 멈추고 팬 관절 상태가 끊겨 카메라 TF 가 없어짐).
`pan_dxl:=false` 면 예전처럼 `LucoPanFixed` 가 `camera_pan_joint = 0` 을 발행한다.
이때 `lucoCV` 의 `pan_node`(단독) / `pan_state_node` 는 팔과 같이 켜면 안 된다 (같은 U2D2 를 두 프로그램이 쓰면 통신이 깨짐).

게임패드 텔레옵은 bringup 이 같이 켠다 (`with_arm:=true`, `with_joy:=true`, 둘 다 기본값).
조이스틱은 팀 `luco_joy` 하나만 읽는다. 만들기 버튼을 누르면 `luco_joy` 가 `/teleop_mode` 를 `arm` 으로 바꾸고,
받은 조이스틱 값을 그대로 `/arm_joy` 로 넘긴다. 팔 텔레옵은 `/arm_joy` 만 받는다.
그래서 버튼 번호는 `luco_joy/joy_format.hpp` (joy_node 원시 번호) 와 같다. 확인은 `ros2 topic echo /joy_orig`.

팔 미션 노드(`arm_hardware`, `grasp_supply`, MoveIt `move_group`)는 `luco_arm_grasp/launch/arm_mission.launch.py` 로 뜬다.
팀 bringup 이 `with_arm_mission:=true` 일 때 include 한다. 팀 bringup 을 줄여서 띄우는 launch 도 있다:

| launch | 내용 |
|---|---|
| `luco_arm_grasp mani.launch.py` | 실물 팔 + 게임패드 + `arm_hardware` 만 (자동 파지, 주행, 카메라 없음). 수동 조작용 |
| `luco_arm_grasp grasp.launch.py` | 실물 팔 + 자동 파지 + 상자 인식 + `lane_nav` 카메라·TF (주행 없음). 파지 시험용 |

Luco 의 `~/.bashrc` 단축 명령:

| 명령 | 동작 |
|---|---|
| `arm_on` / `arm_off` | `/arm_hardware` activate / deactivate (팔 켜기 / home 으로 접고 팔 컨트롤러 끄기) |
| `arm_state` | `arm_hardware`, `arm_joy_teleop` 라이프사이클 상태 |
| `arm_grasp` / `arm_grasp_stop` / `arm_grasp_status` | 자동 파지 시작 (`start_manual`) / 취소 / 상태 보기 |
| `arm_victim` | victim 상자 정렬 시작 |
| `arm_box` | `box_target` (팔은 안 움직이고 상자 좌표와 IK 만) |
| `arm_log` | 최근 bringup 의 `launch.log` 에서 팔 노드 로그만 보기 |

bringup 을 `with_joy:=false` 로 띄웠다면 따로 켠다:

```bash
ros2 launch luco_joy joy.launch.py
ros2 launch luco_arm_teleop joy_teleop.launch.py
```

### 게임패드 (DualSense, 팔 모드)

| 입력 | 동작 |
|---|---|
| 만들기(Create) | 주행 ↔ 팔 모드 전환 (시작은 주행, `luco_joy` 가 처리). 팔 모드에서는 바퀴 명령을 안 보냄 |
| 방향키 위/아래 | 앞/뒤 (위 = 팔이 뻗은 쪽, 카메라 쪽) |
| 방향키 왼쪽/오른쪽 | 좌/우 |
| 왼쪽 스틱 위/아래 | 올리기 / 내리기 (누른 만큼 속도) |
| 오른쪽 스틱 위/아래 | 접근 각도 들기 / 숙이기 (끝 위치는 유지) |
| R2 / L2 | 그리퍼 닫기 / 열기 |
| ○ | 프리셋: 초기 위치 (접힌 팔이 몸체에 얹히는 자세) |
| △ | 프리셋: 세모 자세 (그리퍼가 아래를 봄. 텔레옵은 `joy_teleop.yaml` 의 `triangle_pose`, victim 정렬도 이 값을 씀) |
| □ | 프리셋: 라이다 위에 상자를 놓는 자세 (회전축 약 180도, 그리퍼 수평, 라이다 위 약 21 cm) |
| ✕ | 통신이 끊겨 팔이 꺼졌을 때 다시 켜기 (하드웨어 재연결 + 컨트롤러 시작) |

버튼을 누르고 있을 필요 없이 바로 움직인다. 프리셋 이동 중에 방향키나 스틱을 움직이면 그 자리에서 멈춘다.
L1 을 누르고 있는 동안만 움직이게 하려면 `use_deadman: true`.

매핑과 속도는 `luco_arm_teleop/config/joy_teleop.yaml`, 프리셋 자세는 `luco_arm_common/config/arm.yaml` 에서 바꾼다.
프리셋을 추가하려면 `arm.yaml` 의 `preset_names`, `preset_poses` 와 `joy_teleop.yaml` 의 `preset_buttons` 에 같은 순서로 하나씩 넣는다.

텔레옵과 자동 파지는 모두 중력 보정을 쓴다 (`arm.yaml` 의 `gravity_comp_*`). 처질 만큼 관절을 더 올린 각도를 모터에 보내므로
RViz(모터 각도 기준) 의 팔이 실제보다 조금 높게 보인다. 관절별 최대 0.15 rad.

텔레옵은 라이프사이클 노드다 (팀 규칙). `autostart: true` 라 뜨자마자 active 이고,
자동 파지처럼 다른 노드가 팔을 쓰는 동안은 그 노드가 inactive 로 바꿔 패드 입력을 막는다.

```bash
ros2 lifecycle get /arm_joy_teleop
ros2 lifecycle set /arm_joy_teleop deactivate   # 조종 정지 (팔은 그 자세 유지)
ros2 lifecycle set /arm_joy_teleop activate
```

### 자동 파지 (`luco_arm_grasp`)

```bash
ros2 launch luco_arm_moveit_config move_group.launch.py   # MoveIt
ros2 run luco_arm_grasp grasp_supply                      # 단계 노드 (Task Planner 가 start 를 부름)
ros2 service call /arm/grasp_supply/start_manual std_srvs/srv/Trigger   # 손으로 시작
ros2 run luco_arm_grasp box_target                        # 팔은 안 움직이고 상자 좌표와 IK 만 확인
```

Task Planner는 `/arm/grasp_supply/start`를 호출하며 텔레옵을 직접 관리한다.
`arm_grasp`는 `start_manual`로 텔레옵을 일시 중지하고 종료 후 기존 상태로 복원한다.

`grasp_supply` 순서 (상태에 나오는 단계 이름):

1. `lifecycle`, `box`: 텔레옵 비활성 확인 → `box_pose_node` activate → 상자 좌표(base_link) → `arm_base_link` → 해석적 IK
2. `open`: planning scene 에 남은 상자 정리 → 그리퍼 열기
3. `approach` → `descend` → `close`: MoveIt 으로 상자 위 → 잡는 높이 → 닫기 (각도로 쥐었는지 확인)
4. 쥐었으면 상자(`box_size` 9.5 cm 정육면체)를 MoveIt planning scene 의 `gripper_base_link` 에 붙인다.
   이후 운반 경로는 상자 충돌까지 검사한다 (`attach_box: false` 면 안 붙임)
5. `lift` → `home` → `rotate` → `place`: 들기 → ○ home → home 자세 그대로 관절 1 만 회전 → □ place_lidar.
   팔을 뻗은 채 180도 돌면 관절 2 부하가 커서 통신이 끊겨서 접은 채로 돈다
6. `lower` → `release` → `retreat` → `return_home` (`release_at_place: true`, 기본):
   `place_drop`(10 cm) 내려가서 그리퍼 열기 → 상자 떼기 → 올라와서 home
7. 끝나면 (성공·실패·취소 모두) `box_pose_node` inactive, 직접 파지에서만 멈췄던 텔레옵 복원,
   그리퍼를 열림으로 보낸다. 상자를 든 채(운반 중) 끝났으면 열지 않는다

상태는 `/arm/grasp_supply/status` (`idle`, `running: <단계>`, `succeeded`, `failed: <이유>`, 마지막 값 유지).
노드 켜고 끄기는 `luco_arm_common.lifecycle_group.LifecycleGroup` 을 쓴다 (팀 lane_nav 것의 복사본).

### victim 상자 정렬 (`victim_align`)

`/arm/victim_align/start` (std_srvs/Trigger, `arm_victim`). `grasp_supply` 노드 안에서 돌고 상태·취소도 같은 토픽·서비스를 쓴다.
상자를 들지 않는다 (시작할 때 planning scene 에 남은 상자를 지움).

1. `victim_ready`: 손목 카메라·TF·`/box_pose_node/estimate_top` 확인
2. `victim_triangle`: MoveIt 으로 △ 자세 (`triangle_pose`)
3. `victim_estimate`: 손목 카메라로 상자 윗면 추정 (여러 프레임 위치 편차가 크면 실패)
4. `victim_xy`: 영상 중심이 상자 윗면 중앙에 오도록 수평 이동 (`victim_max_xy` 10 cm 넘으면 중단)

### 통신이 끊겼을 때

`/arm/hardware_feedback` 의 NaN(읽기 실패)을 기준으로 판단한다. 값은 `arm.yaml`.

| 끊긴 시간 | 모터 | 자동 파지 · victim |
|---|---|---|
| `settle_max_gap` (0.15 s) 미만 | 마지막 목표 유지 | 무시하고 계속 (정지 확인 이력도 유지) |
| 0.15 s ~ `joint_state_timeout` (4 s) | 마지막 목표에서 멈췄다가 복구되면 남은 궤적을 따라감 | `grasp_replan_on_disconnect: false`(기본)면 원래 목표 결과를 기다림. 운반 중이면 그리퍼 파지를 다시 확인. `true` 면 MoveIt 목표를 취소하고 현재 위치에서 재계획 (`replan_max` 3 회). victim 은 `victim_replan_on_disconnect: true` |
| 4 s 이상 | 드라이버 오류 → 목표를 현재 위치로 맞추고 멈춤 (토크 유지, 남은 이동 안 함) | "관절 피드백 만료" 로 실패. ✕ 로 복구 |

각 MoveIt 이동 전에는 팔이 멈췄는지 확인한다 (`settle_duration` 0.3 s 동안 관절 변화 `settle_tolerance` 0.005 rad 이하, 최대 `settle_timeout` 3 s).
이동 성공은 MoveIt 결과로만 판정한다. `arm_controller` 에 목표 허용오차가 없어서, 기구적으로 막혀 목표에 못 가도 성공으로 넘어간다.

### 작업 공간 제한

텔레옵은 MoveIt 없이 간단한 박스로 충돌을 막는다 (`arm_base_link` 기준, 값은 `arm.yaml`).
자동 파지는 MoveIt 이 URDF 충돌 모양(본체 박스, 라이다 케이스 13 x 13 cm 박스 등)으로 막는다.

- **허용 박스** (`workspace_min/max`): TCP 가 바닥이나 최대 범위를 넘지 않게
- **금지 박스** (`keep_out_boxes`): 팔꿈치, 손목, 그리퍼 몸체, TCP 가 본체/라이다/카메라 마스트에 들어가지 않게
- 이미 금지 영역에 걸친 자세(예: 접힌 자세)에서는 빠져나가는 방향으로만 움직일 수 있다
- RViz 에서 MarkerArray 디스플레이로 `/arm_joy_teleop/workspace` 를 보면 박스가 보인다

기본값은 URDF 충돌 모양에 여유를 더한 **초기값**이다. 조립한 로봇에서 실측해서 맞출 것.
링크 사이(검사 지점 사이)의 충돌은 잡지 못한다.

## RViz에서 TCP 확인

실물과 분리한 터미널에서 실행한다. 이 launch는 가상 관절 상태를 발행한다.

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select luco_description luco_arm_common --cmake-clean-cache
source install/setup.bash
export ROS_DOMAIN_ID=88 ROS_LOCALHOST_ONLY=1
ros2 launch luco_arm_common display.launch.py
```

빨간 구의 중심은 시작할 때 읽은 arm.yaml의 tip_link 기준 tcp_offset이다.
tcp_link는 그리퍼 본체를 따라가며 손가락 간격에 따라 이동하지 않는다.
축은 본체와 평행하다. show_tcp:=false로 구와 TCP 프레임을 빼거나 gui:=false로 슬라이더를 끈다.
