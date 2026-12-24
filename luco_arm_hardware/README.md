# Luco 팔 하드웨어

## 팔 상태 관리와 복구

`scripts/arm_hardware.py`는 팔 컨트롤러를 활성화하고 비활성화하며 복구 요청을 처리한다.
`luco_arm_grasp/launch/arm_mission.launch.py`가 이 노드를 실행한다.
노드 이름은 `/arm_hardware`, 복구 서비스는 `/arm_hardware/recover`다.
단독 실행 명령은 `ros2 run luco_arm_hardware arm_hardware`다.

- active (`arm_on`, bringup 시작 시 자동): 하드웨어와 JSB·팔·그리퍼 컨트롤러를 켜고 그리퍼를 연다.
- inactive (`arm_off`, 주행 전): ○ home으로 접고 그리퍼를 연 뒤 팔·그리퍼 컨트롤러만 끈다. 토크와 하드웨어,
  팬 컨트롤러는 그대로 둔다 (팬 ID 0이 같은 `LucoArmSystem`에 있어서 하드웨어를 내리면 카메라 TF가 끊김).
  자동 파지가 돌고 있거나 그리퍼가 닫혀 있거나(상자를 쥔 것으로 봄) 그리퍼 각도를 못 읽으면 거부한다.

## 그리퍼 유지 전류

실물 LucoArmSystem에서만 로드되는 ROS 2 하드웨어 플러그인이다.
기존 DynamixelHardware의 통신과 위치 제어를 사용하며 별도 노드는 없다.
Luco용 dynamixel_hardware_interface가 새 수신 여부와 전송용 위치를 제공한다.
실물 bringup 전에 dynamixel_hardware_interface, luco_arm_common, luco_arm_hardware, luco_description을 빌드하고
워크스페이스를 다시 source한다. Mock은 GenericSystem을 그대로 사용한다.

- ID 5의 Goal Current(102)는 MX-64 raw 단위다. Present Current(126)는 실제 부하 전류다.
- 기본은 normal(`gripper_current_normal`, 지금 150 ≈ 0.5 A). 목표가 0 rad이고 실측 위치가
  ±0.04 rad에 0.25초 머물면 open(`gripper_current_open`, 15)을 쓴다.
  측정 누락이나 범위 이탈 시 다시 normal을 요청한다. 파지 중에는 normal을 유지한다.
- 새 위치는 normal을 읽은 뒤 전달한다. 0.4초 동안 확인되지 않으면 이전 목표를
  유지하고 오류를 남긴다. 원인을 확인한 뒤 이전 위치 목표를 다시 요청하면
  차단이 풀린다. 열림에서 닫기가 막힌 경우에는 열기를 먼저 요청한다.
- 목표가 0 rad가 아니면 열려 있어도 normal(150)이 유지되어 그리퍼가 약 11 Hz로 떨린다 (2026-12-24 실물).
  bringup 직후 목표가 켜질 때 각도로 남는 경우가 그랬다. 그래서 `arm_hardware`가 팔을 켤 때와 접을 때(컨트롤러를 끄기 전),
  `grasp_supply`가 미션을 끝낼 때 그리퍼를 0 rad로 보낸다. `gripper_open_tolerance`(0.3 rad)보다 닫혀 있거나
  운반 중이면 상자를 쥔 것으로 보고 보내지 않는다. 이때 떨리면 L2로 연다.
- 설정은 luco_arm_common/config/arm.yaml에서 읽는다. gripper_current_enabled를
  false로 바꾸고 재시작하면 normal로 고정된다.
- 전류를 바꿀 때는 arm.yaml의 `gripper_current_normal`과 luco_description
  `luco_arm.ros2_control.xacro`의 dxl5 `Current Limit`·`Goal Current`를 같은 값으로 고친다.
  두 값이 다르면 시작할 때 오류를 내고 하드웨어를 켜지 않는다.
- gripper_left_joint1/effort는 플러그인이 관리한다. 외부 전류 컨트롤러를 함께
  연결하지 않는다. 실물 확인 시 /dynamic_joint_states의 dxl5에서 Goal Current를 확인한다.

## 제어용 관절 피드백

실물 플러그인은 매 제어 주기의 읽기 결과와 관절 위치를 함께
`/arm/hardware_feedback` (sensor_msgs/JointState)에 발행한다.
읽기 실패 시 위치가 NaN이므로 정지·파지 안정 시간 측정을 다시 시작한다.
통신 단절 중에는 마지막 정상 수신 시간이 갱신되지 않는다.
기존 `/joint_states`와 RViz는 변경하지 않는다. LucoArmSystem이
mock_components/GenericSystem인 경우에만 기존 `/joint_states`로 판정한다.
실물에서는 새 플러그인과 제어 노드를 함께 빌드하고 bringup을 다시 시작해야 한다.

## 실물 팔 활성화 검사

최초 시작과 정상 종료 후 재활성화는 토크 OFF, Hardware Error Status 0, Drive Mode의 명령 수신 시 토크 활성화 비트 OFF를 요구한다.
위치 동기화 후 Goal Position과 Present Position 차이가 2틱을 넘거나 읽기·쓰기가 실패하면 토크 활성화를 거부한다.
활성화 직후 토크 또는 오류 확인에 실패하면 전체 토크 해제를 시도한다. 통신 장애 시 해제 성공은 보장되지 않는다.
복구 요청은 플러그인의 /arm_hardware/check_motors 서비스에서 ID 1~5와 구성된 팬 ID 0의 실제 토크와 오류를 확인한다.
활성 상태에서 이상이 발견되면 복구를 거부한다. 이 검사로 자동 재부팅하거나 토크를 강제로 켜지 않는다.

## X 버튼 통신 복구

통신 오류 후에는 기존 토크를 유지한다. 하드웨어가 active이면 명령 컨트롤러를 정지하고
플러그인의 sync_positions 서비스에서 동기화한다. 읽기 오류로 내려간 경우에는
다음 활성화에서 같은 동기화를 수행한다. 각 모터의 토크 ON 및 오류 없음이 확인되면
새로 읽은 관절 위치로 목표를 덮어쓰고 2틱 이내인지 확인한다. 토크가 이미 꺼졌거나
오류가 있으면 복구를 거부한다. 그리퍼의 닫힘 목표도 현재 위치로 바뀌므로
상자를 쥔 상태에서 기존 파지력이 유지된다고 가정하지 않는다.

## 파지 시작과 취소

Luco에서 `arm_grasp`는 /arm/grasp_supply/start_manual, `arm_grasp_stop`은 /arm/grasp_supply/cancel을 호출한다.
취소는 자동 파지 액션만 중단하며 토크를 해제하지 않는다. canceling은 취소 진행 중이라는 뜻이다.
`arm_grasp_status`에서 종료를 확인한다. 이전 수동 잠금 파일은 사용하지 않는다.
실물 bringup을 다시 시작하면 팔과 구성된 팬에 토크가 걸리고 설정에 따라 홈 이동이 시작될 수 있다.

## 운전 중 과부하 자동 복구

실물 ArmSystem과 arm_hardware가 함께 실행 중이어야 한다. 통신에 성공한 주기에서
ID 1~5 중 한 모터의 오류가 32 단독이고 과부하 보호가 설정되어 있으며 토크가
이미 꺼졌을 때만 적용한다. 팬은 재부팅하지 않는다. 시작 시 이미 오류가 있는 경우와
통신 단절은 이 경로를 사용하지 않는다.

1. 기존 명령 출력을 막고 진행 중인 팔 미션과 액션을 취소한다. 컨트롤러 정지와
   명령 종료를 확인할 수 없으면 복구하지 않는다.
2. 해당 ID에만 재부팅을 요청한다. PID와 프로파일, 간접 주소를 복원하고 확인한다.
3. 전압, 온도, 모드, 위치 범위와 0.2초간 정지를 확인하고 현재 위치를 목표로 쓴다.
   목표와 현재 위치가 일치해야 토크 ON을 한 번 전송한다. 응답을 잃어도 재전송하지 않는다.
4. 정상 피드백이 확인되면 새 명령을 기다린다. 조이스틱은 중립 확인이 필요하다.
   이전 궤적이나 홈 이동은 자동 실행하지 않는다.

한 번의 플러그인 실행 동안 전체 팔에 한 번만 허용한다. 동시 과부하, 복구 실패,
재발 시 추가 시도를 중지한다. 응답 유실 시 실제 토크 상태는 불확실하다.
토크가 꺼진 동안 팔이 처질 수 있고 동기화 과정에서 그리퍼의 파지력이 달라질 수 있다.
