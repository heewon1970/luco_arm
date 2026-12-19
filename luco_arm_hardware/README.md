# Luco 팔 하드웨어

## 팔 상태 관리와 복구

`scripts/arm_hardware.py`는 팔 컨트롤러를 활성화하고 비활성화하며 복구 요청을 처리한다.
`luco_arm_grasp/launch/arm_mission.launch.py`가 이 노드를 실행한다.
노드 이름은 `/arm_hardware`, 복구 서비스는 `/arm_hardware/recover`다.
단독 실행 명령은 `ros2 run luco_arm_hardware arm_hardware`다.

## 그리퍼 유지 전류

실물 LucoArmSystem에서만 로드되는 ROS 2 하드웨어 플러그인이다.
기존 DynamixelHardware의 통신과 위치 제어를 사용하며 별도 노드는 없다.
실물 bringup 전에 luco_arm_common, luco_arm_hardware, luco_description을 빌드하고
워크스페이스를 다시 source한다. Mock은 GenericSystem을 그대로 사용한다.

- ID 5의 Goal Current(102)는 MX-64 raw 단위다. Present Current(126)는 실제 부하 전류다.
- 기본은 normal(`gripper_current_normal`, 지금 150 ≈ 0.5 A). 목표가 0 rad이고 실측 위치가
  ±0.04 rad에 0.25초 머물면 open(`gripper_current_open`, 15)을 쓴다.
  측정 누락이나 범위 이탈 시 다시 normal을 요청한다. 파지 중에는 normal을 유지한다.
- 새 위치는 normal을 읽은 뒤 전달한다. 0.4초 동안 확인되지 않으면 이전 목표를
  유지하고 오류를 남긴다. 원인을 확인한 뒤 이전 위치 목표를 다시 요청하면
  차단이 풀린다. 열림에서 닫기가 막힌 경우에는 열기를 먼저 요청한다.
- 설정은 luco_arm_common/config/arm.yaml에서 읽는다. gripper_current_enabled를
  false로 바꾸고 재시작하면 normal로 고정된다.
- 전류를 바꿀 때는 arm.yaml의 `gripper_current_normal`과 luco_description
  `luco_arm.ros2_control.xacro`의 dxl5 `Current Limit`·`Goal Current`를 같은 값으로 고친다.
  두 값이 다르면 시작할 때 오류를 내고 하드웨어를 켜지 않는다.
- gripper_left_joint1/effort는 플러그인이 관리한다. 외부 전류 컨트롤러를 함께
  연결하지 않는다. 실물 확인 시 /dynamic_joint_states의 dxl5에서 Goal Current를 확인한다.
