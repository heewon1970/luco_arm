# IK solver 비교 (2026-12-16, 노트북 mock)

Luco 4축 팔(arm_joint1~4)에 어떤 IK를 쓸지 정하려고, MoveIt IK 플러그인 6가지 설정과
우리 DLS(`luco_arm_common.kinematics.ArmKinematics.ik`)를 **같은 목표 302개**로 비교했다.
IKFast는 Docker가 필요해서 제외했다.

## 1. 목표를 만든 방법

정답이 있는 목표를 만들려고 **관절각을 먼저 뽑고, FK로 끝점 자세를 계산**했다.
그러면 모든 목표는 팔이 실제로 갈 수 있는 자세이다.

| 항목 | 값 |
|---|---|
| 랜덤 목표 | 300개. `numpy.random.default_rng(7)`로 관절마다 한계 안에서 균등 분포로 뽑음 |
| 관절 한계 | `joy_teleop.yaml`의 `joint_lower` / `joint_upper` (j1 ±3.10, j2 0~3.10, j3 0~2.33, j4 ±1.55 rad) |
| 프리셋 목표 | 2개: △ grasp `[0.0, 2.126, 1.257, -0.702]`, □ place_lidar `[-3.098, 1.276, 1.088, 0.19]` |
| 시작 자세(seed) | 모든 solver가 ○ home `[0.0, 0.014, 0.037, -0.02]`에서 출발 |
| 좌표계 | `arm_base_link` 기준. **로봇 앞쪽이 −x** (grasp의 TCP가 x = −32 cm) |
| FK | 우리 `ArmKinematics` (`luco.urdf.xacro`를 xacro로 펼친 URDF, `tcp_offset`, `approach_axis` 사용) |

solver에 넘긴 값:
- **MoveIt solver:** `gripper_base_link`의 6D 자세(위치 + 방향 쿼터니언)를 `/compute_ik`에 요청.
  `avoid_collisions = false`, timeout 50 ms.
- **DLS:** TCP 위치 x, y, z와 접근 각도(pitch) 4개 값.

### 목표 분포 (랜덤 300개, TCP 기준)

| 값 | 최소 | 중앙값 | 최대 |
|---|---|---|---|
| x [cm] | −53.2 | −3.0 | 46.7 |
| y [cm] | −49.8 | −1.4 | 49.0 |
| z [cm] | −22.2 | 18.6 | 70.0 |
| pitch [도] | −88.7 | 21.2 | 89.8 |
| 수평 거리 [cm] | 1.1 | 20.9 | 57.7 |

- z < 0 (팔 받침보다 아래)이 68개, 로봇 뒤쪽(x > 0)이 127개다.
- 관절 한계 안이면 다 뽑았기 때문에 **차체나 라이다와 부딪히는 자세도 섞여 있다.**
  충돌은 이번 비교에서 보지 않았다.

프리셋 2개의 TCP 값:

| 이름 | x [cm] | y [cm] | z [cm] | pitch [도] |
|---|---|---|---|---|
| grasp | −31.98 | −0.80 | 0.00 | 89.99 (아래를 봄) |
| place_lidar | 27.88 | −1.28 | 35.93 | −0.11 (수평) |

전체 목표 302개는 [ik_benchmark_targets.csv](ik_benchmark_targets.csv)에 있다.
열: 관절각 q1~q4 [rad], TCP x·y·z [cm], pitch [도], 수평 거리 [cm],
±3도 시험에서 비튼 각도 [도], DLS가 성공한 시작점 번호(비어 있으면 10개로도 실패).

### ±3도 비튼 목표

사람이 "이 방향으로 잡아"라고 방향을 정해 주면, 4축 팔은 그 방향을 정확히 못 만들 때가 많다.
이걸 흉내 내려고 같은 302개 목표의 **방향만** 연직축(z)으로 −3~+3도 랜덤하게 돌렸다
(`default_rng(99)`, 목표 순서대로 하나씩). 위치는 그대로다.
DLS는 방향 전체를 받지 않으므로 이 시험의 영향을 받지 않는다.

### 공정성: solver마다 같은 문제를 풀었나

- **목표 302개는 모든 solver가 같다.** 목표를 만들 때마다 seed 7로 난수를 새로 만들어서 같은 순서, 같은 값이 나온다.
- **±3도 비튼 각도도 같다.** solver를 돌릴 때마다 seed 99로 새로 만든다.
- **시작 자세도 같다.** 모두 ○ home.
- solver마다 다른 것은 **solver 안의 난수**뿐이다. KDL, TRAC-IK, pick_ik는 실패하면 timeout(50 ms) 안에서
  스스로 랜덤 시작점으로 다시 푼다. 이건 solver의 방식 자체라서 맞추지 않았다.
  DLS의 추가 시작점(seed 0)도 같은 성격이다.
- 주의: **"DLS 시작점 1개"는 DLS에 불리한 비교다.** MoveIt solver들은 50 ms 동안 여러 번 다시 풀었지만
  DLS는 한 번만 풀었다. 비슷한 조건으로 비교하려면 "DLS 시작점 5~10개(평균 20~30 ms)"를 MoveIt solver와 비교해야 한다.
- solver 안의 난수를 고정하고 여러 번 돌려서 결과가 얼마나 흔들리는지는 재지 않았다.

## 2. 채점

solver가 "성공"이라고 보고한 해를 **우리 FK로 다시 계산**해서 채점했다.
- 정답: TCP 위치 오차 **1 mm 이하**, pitch 오차 **1도 이하**.
- 4축 팔은 TCP 위치와 pitch만 정할 수 있어서, 원래 관절각과 다른 해(팔을 반대로 꺾은 해)도
  같은 TCP와 pitch면 정답으로 쳤다.
- 관절 한계를 넘은 해는 하나도 없었다.

## 3. 결과

### 정확히 도달 가능한 목표 (302개)

| solver | 설정 | 성공 보고 | 정답 | 평균 시간 | 최대 시간 | 위치 오차 중앙값 | grasp / place_lidar |
|---|---|---|---|---|---|---|---|
| TRAC-IK | `solve_type: Speed` | 302 | **302** | **0.8 ms** | 3.5 ms | 0.0004 mm | O / O |
| TRAC-IK | `solve_type: Distance` | 302 | **302** | 51 ms | 53 ms | 0.006 mm | O / O |
| KDL | 기본 | 301 | 301 | 2.6 ms | 57 ms | 0.0001 mm | O / O |
| pick_ik | rotation_scale 1.0, orientation_threshold 0.01 | 302 | 301 | 13.1 ms | 50 ms | 0.62 mm | O / O |
| pick_ik | rotation_scale 0.5, orientation_threshold 0.01 | 302 | 301 | 8.1 ms | 24 ms | 0.37 mm | O / O |
| pick_ik | rotation_scale 0.5, orientation_threshold 0.1 | 302 | 299 | 7.8 ms | 21 ms | 0.41 mm | O / O |
| KDL | `position_only_ik: true` | 299 | 0 | 5.2 ms | 54 ms | 71 mm | X / X |
| **DLS** | 시작점 1개 (home) | 175 | 175 | 8.6 ms | 22 ms | 0.02 mm | O / X |

- pick_ik는 `mode: global`, `position_threshold: 0.001`.
- **KDL 위치만**은 `gripper_base_link` 원점의 위치만 맞추고 방향은 보지 않는다. 원점은 정확히 맞췄다 (오차 중앙값 0.01 mm).
  하지만 4축 팔에서 위치 3개만 정하면 관절 하나가 남아서, 같은 원점에 손목을 여러 각도로 꺾은 해가 무수히 많다.
  KDL은 그중 아무거나 골랐고 pitch가 평균 24도 달랐다. TCP는 원점에서 약 11 cm 떨어져 있어서,
  pitch가 24도 틀리면 TCP는 수 cm 어긋난다. 그래서 채점(TCP 1 mm, pitch 1도)으로는 0개다.
  이 팔에서 "위치만" IK를 쓰려면 TCP 위치 하나가 아니라 pitch까지 정해야 해서, 결국 DLS처럼 4개 값을 풀어야 한다.
- **DLS**는 답이 있어도 시작점에서 먼 목표면 국소 최소에 걸려 실패한다. 실패하면 "실패"라고 정직하게 보고한다.
- 같은 목표로 두 번 돌리면 1~3개씩 달라진다 (처음 실행: KDL 302, pick_ik 0.5 297).
  MoveIt solver는 실패하면 timeout 안에서 랜덤 시작점으로 다시 푸는데, 그 난수가 실행마다 달라서다.
  이 표는 2026-12-16 두 번째 실행 값이다.

### ±3도 비튼 목표 (302개)

| solver | 성공 보고 | 정답 | 평균 시간 |
|---|---|---|---|
| KDL | 0 | **0** | 54 ms (timeout까지 돌고 실패) |
| TRAC-IK Speed | 0 | **0** | 51 ms |
| TRAC-IK Distance | 0 | **0** | 51 ms |
| pick_ik rotation 0.5, orientation 0.01 | 81 | 42 | 40 ms |
| pick_ik rotation 0.5, orientation 0.1 | 80 | 44 | 39 ms |
| pick_ik rotation 1.0 | 77 | 40 | 41 ms |
| KDL 위치만 | 299 | 1 | 5.0 ms |
| DLS | (영향 없음, 위 표와 같음) | | |

6D solver는 만들 수 없는 방향을 정확히 맞추려다 timeout으로 실패한다.
pick_ik는 근사해를 내지만, 성공 보고 중 절반쯤만 TCP 1 mm 안에 들어왔다.

### DLS 시작점 개수별 성공률

시작점: 1번은 home, 2번부터는 관절 한계 안 랜덤(`default_rng(0)`). 앞에서부터 차례로 풀어서 처음 맞은 해를 쓴다.

| 시작점 개수 | 정답 |
|---|---|
| 1 | 175 / 302 (58%) |
| 3 | 260 / 302 (86%) |
| 5 | 275 / 302 (91%) |
| 10 | 292 / 302 (97%) |

참고: 처음 비교할 때는 다른 랜덤 시작점을 써서 3 / 5 / 10개에서 77 / 85 / 92%였다.
몇 %는 시작점을 어떻게 고르느냐에 따라 달라지고, 경향(개수를 늘리면 90% 넘게 올라감)은 같다.
한 번 풀 때 7~8 ms라서 10개를 다 돌아도 최악 약 80 ms다.

## 4. 결론

- 방향까지 **정확한** 6D 목표를 줄 수 있으면 **TRAC-IK (Speed)**가 가장 빠르고 100% 풀었다.
- 방향이 조금이라도 어긋날 수 있으면(사람이 방향을 정할 때) KDL과 TRAC-IK는 쓸 수 없다.
- 그래서 추천 구조는 이렇다.
  1. 목표 관절각은 **DLS(시작점 여러 개)**로 TCP 위치와 pitch에서 구한다.
  2. MoveIt에는 **관절 목표**를 주고 충돌 없는 경로 계획만 맡긴다.
  3. MoveIt에 끝점 자세를 직접 줄 일이 있으면 kinematics.yaml을 TRAC-IK Speed로 바꾼다.

## 5. 이번 비교에서 안 본 것

- 충돌을 피하는 IK (`avoid_collisions`). 목표에 차체·라이다와 부딪히는 자세도 섞여 있다.
- 실제 로봇. 모두 노트북 mock(ROS_DOMAIN_ID 88)에서 돌렸다.
- IKFast.
- pick_ik 설정은 위 세 가지만 바꿔 봤다.

## 6. 다시 돌리는 법

비교 스크립트는 저장소에 넣지 않았다. 다시 돌리려면 위 1~2절 대로
`/compute_ik` 서비스를 부르는 스크립트를 만들거나, 스크립트를 저장소에 넣어 둔다.
solver마다 move_group을 새로 띄우고, `arm_base_link` TF가 있어야 해서 `robot_state_publisher`도 같이 띄워야 한다
(없으면 모든 MoveIt solver가 "arm_base_link does not exist"로 실패한다).
