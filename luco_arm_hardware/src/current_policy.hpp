#pragma once
// 그리퍼(ID 5) 전류 정책. ROS 와 무관한 순수 로직이라 test/test_current.cpp 에서 단독으로 시험함.
//
// 규칙
//   1. 기본은 항상 normal (닫는 중, 상자를 쥐고 있는 중 모두)
//   2. 목표가 열림(open)이고 실제 각도도 열림 ±tolerance 안에 dwell 초 동안 있으면 hold(낮은 전류)
//   3. 새 목표 각도는 모터에서 normal 이 다시 읽힌 다음에만 내보냄
//      -> hold(낮은 전류) 상태 그대로 닫기 시작해서 상자를 약하게 쥐는 일이 없게
//   4. 0.4 초 안에 normal 이 확인 안 되면 막힘(blocked): 이전 목표를 유지하고,
//      컨트롤러가 이전 목표를 다시 요청해야 풀림 (타임아웃·취소된 닫기를 늦게 실행하지 않게)

#include <cmath>

namespace luco_arm
{
// arm.yaml 에서 읽는 설정
struct Settings
{
  bool enabled;      // gripper_current_enabled. false 면 hold 로 안 내리고 항상 normal
  double normal;     // gripper_current_normal, raw (1 = 3.36 mA). xacro Current Limit 과 같아야 함
  double hold;       // gripper_current_open, 열려 있을 때 쓰는 낮은 전류
  double open;       // gripper_open, 열림 각도 [rad] (0)
  double tolerance;  // gripper_current_open_tolerance, 열림으로 볼 각도 범위 [rad]
  double dwell;      // grip_stable_time, 열림이 이만큼 유지돼야 hold 로 내림 [s]
};

// 한 주기의 결과 (모터에 쓸 값)
struct Output
{
  double current;    // 이번에 쓸 Goal Current
  double position;   // 이번에 쓸 목표 각도 (확인 전에는 이전 목표)
  bool blocked;      // 새 목표를 확인하지 못해 막힌 상태
};

class CurrentPolicy
{
public:
  // 활성화될 때 호출. position = 지금 모터에 걸려 있는 목표 각도
  void reset(double position)
  {
    sent_ = position;
    since_ = wait_ = last_ = -1;
    blocked_ = false;
  }

  // 제어 주기마다 한 번 호출 (버스 읽기 한 번당 한 번).
  //   now      : 단조 증가 시간 [s]
  //   goal     : 컨트롤러가 원하는 목표 각도
  //   actual   : 실제 각도 (못 읽었으면 NaN)
  //   readback : 모터에서 다시 읽은 Goal Current (못 읽었으면 NaN)
  Output step(const Settings & cfg, double now, double goal, double actual, double readback)
  {
    // 이번 주기 값이 믿을 만한지: 각도를 읽었고, 읽어 온 전류가 우리가 쓰는 두 값 중 하나
    const bool fresh = std::isfinite(actual) && (readback == cfg.normal || readback == cfg.hold);
    // 열림 상태인지: 목표도 열림이고 실제 각도도 열림 근처
    const bool open = cfg.enabled && fresh && std::abs(goal - cfg.open) < 1e-6 &&
      std::abs(actual - cfg.open) <= cfg.tolerance;

    // 열림 유지 시간 측정. 열림이 아니거나, 주기가 0.1 s 넘게 비었거나, 시간이 거꾸로 가면 처음부터
    if (!open || now - last_ > 0.1 || now < last_) since_ = -1;
    last_ = now;
    if (open && since_ < 0) since_ = now;
    const bool holding = open && now - since_ >= cfg.dwell;

    // 새 목표 각도 처리. 낮은 전류(hold)인 채로 새 각도를 내보내지 않음.
    // 타임아웃·취소된 닫기가 늦게 실행되지 않도록 0.4 s 안에 확인 못 하면 막음.
    if (std::isfinite(goal) && std::abs(goal - sent_) < 1e-6) {
      // 목표가 이미 내보낸 값과 같음 -> 대기·막힘 해제
      wait_ = -1;
      blocked_ = false;
    } else if (std::isfinite(goal) && !blocked_) {
      // 새 목표: 기다리기 시작
      if (wait_ < 0) wait_ = now;
      if (now - wait_ >= 0.4) {
        blocked_ = true;                       // 너무 오래 확인 못 함 -> 막음
      } else if (fresh && readback == cfg.normal) {
        sent_ = goal;                          // 모터 전류가 normal 로 확인됨 -> 새 목표 내보냄
        wait_ = -1;
      }
    }

    // 열림 유지 중이고, 막히지 않았고, 기다리는 새 목표가 없을 때만 hold. 나머지는 전부 normal
    // (새 목표를 기다리는 동안 normal 을 써서 모터가 normal 로 바뀌게 함)
    return {holding && !blocked_ && wait_ < 0 ? cfg.hold : cfg.normal, sent_, blocked_};
  }

private:
  double sent_ = 0;     // 마지막으로 모터에 내보낸 목표 각도
  double since_ = -1;   // 열림 상태가 시작된 시간 (-1 = 열림 아님)
  double wait_ = -1;    // 새 목표를 기다리기 시작한 시간 (-1 = 기다리는 것 없음)
  double last_ = -1;    // 이전 step 시간
  bool blocked_ = false;
};
}  // namespace luco_arm
