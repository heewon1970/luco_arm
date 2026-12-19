// CurrentPolicy(그리퍼 전류 정책) 단위 시험. 하드웨어 없이 colcon test 로 돌림.
// 숫자는 시험용 설정(normal 75, hold 15)이라 실제 arm.yaml 값(150)과 달라도 됨.
// tick() 한 번 = 제어 주기 10 ms.
#include <gtest/gtest.h>
#include "current_policy.hpp"

namespace luco_arm
{
// enabled, normal, hold, open, tolerance, dwell
constexpr Settings cfg{true, 75, 15, 0, .04, .25};

class CurrentTest : public testing::Test
{
protected:
  CurrentPolicy p;
  int tick_count = 0;
  // 한 주기 진행. current = 모터에서 읽어 온 Goal Current (기본 normal)
  Output tick(double goal, double actual, double current = 75)
  {
    ++tick_count;
    return p.step(cfg, tick_count * .01, goal, actual, current);
  }
  // 열림 상태에서 dwell(0.25 s)이 지나 hold(15)로 내려간 상태를 만듦
  void opened()
  {
    p.reset(0);
    for (int i = 0; i < 25; ++i) EXPECT_EQ(tick(0, .03).current, 75);
    tick(0, .03);  // Allow one sample beyond the floating-point boundary.
    EXPECT_EQ(tick(0, -.03).current, 15);
    EXPECT_EQ(tick(0, 0, 15).current, 15);
  }
};

// hold 상태에서 닫기 요청: normal 이 다시 읽힐 때까지 각도를 안 내보내고, 닫는 중에는 normal 유지
TEST_F(CurrentTest, RequireFullCurrentBeforeClosing)
{
  opened();
  auto cmd = tick(1.4, 0, 15);
  EXPECT_EQ(cmd.current, 75);
  EXPECT_EQ(cmd.position, 0);
  EXPECT_EQ(tick(1.4, 0, 75).position, 1.4);
  for (int i = 0; i < 100; ++i) EXPECT_EQ(tick(1.4, 1.04).current, 75);
}

// 여는 중이거나 목표가 열림(0)이 아니면 hold 로 내리지 않음. 열림 범위를 벗어나면 바로 normal
TEST_F(CurrentTest, NeverReduceDuringMotionOrAtIntermediateTarget)
{
  p.reset(1.4);
  for (int i = 0; i < 60; ++i) EXPECT_EQ(tick(0, .05).current, 75);
  for (int i = 0; i < 60; ++i) EXPECT_EQ(tick(.01, .01).current, 75);
  opened();
  EXPECT_EQ(tick(0, -.041, 15).current, 75);
}

// 읽기 실패, 주기 끊김(>0.1 s), 재활성화 때는 열림 시간을 처음부터 다시 셈
TEST_F(CurrentTest, LostFeedbackAndActivationResetDwell)
{
  opened();
  EXPECT_EQ(tick(0, 0, NAN).current, 75);
  EXPECT_EQ(tick(0, 0).current, 75);
  opened();
  EXPECT_EQ(tick(0, NAN, 15).current, 75);
  opened();
  tick_count += 100;
  EXPECT_EQ(tick(0, 0).current, 75);
  opened();
  p.reset(0);
  EXPECT_EQ(tick(0, 0).current, 75);
}

// 0.4 s 안에 normal 확인 못 하면 막힘. 이전 목표(열림)를 다시 요청해야 풀림
TEST_F(CurrentTest, NoLateCloseAfterTimeout)
{
  opened();
  for (int i = 0; i < 50; ++i) EXPECT_EQ(tick(1.4, 0, 15).position, 0);
  EXPECT_TRUE(tick(1.4, 0, 75).blocked);
  EXPECT_EQ(tick(1.4, 0, 75).position, 0);
  EXPECT_FALSE(tick(0, 0).blocked);
  EXPECT_EQ(tick(1.4, 0).position, 1.4);
}

// 확인 전에 취소된 닫기는 나중에 실행되지 않음
TEST_F(CurrentTest, CanceledCloseDoesNotReplay)
{
  opened();
  EXPECT_EQ(tick(1.4, 0, 15).position, 0);
  EXPECT_EQ(tick(0, 0, 75).position, 0);
  EXPECT_EQ(tick(0, 0, 75).current, 75);
}

// gripper_current_enabled: false 면 항상 normal
TEST_F(CurrentTest, DisabledKeepsNormal)
{
  auto off = cfg;
  off.enabled = false;
  p.reset(0);
  for (int i = 0; i < 100; ++i) EXPECT_EQ(p.step(off, i * .01, 0, 0, 75).current, 75);
}
}  // namespace luco_arm
