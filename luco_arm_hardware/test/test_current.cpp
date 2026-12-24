// CurrentPolicy(그리퍼 전류 정책) 단위 시험. 하드웨어 없이 colcon test 로 돌림.
// 숫자는 시험용 설정(normal 75, hold 15)이라 실제 arm.yaml 값(150)과 달라도 됨.
// tick() 한 번 = 제어 주기 10 ms.
#include <gtest/gtest.h>
#include "current_policy.hpp"
#include "arm_safety.hpp"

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

TEST(ArmSafety, VerifyEveryMotorFromBus)
{
  int reads = 0;
  auto read = [&](uint8_t id, const char * item, uint32_t & value) {
    ++reads;
    const bool torque = std::string(item) == "Torque Enable";
    value = torque ? (id == 3 ? 0 : 1) : (id == 2 ? 32 : 0);
    return id != 5;
  };
  const auto faults = luco_arm::motor_faults(read);
  EXPECT_EQ(reads, 10);
  EXPECT_NE(faults.find("ID 2 Hardware Error Status=32"), std::string::npos);
  EXPECT_NE(faults.find("ID 3 Hardware Error Status=0 Torque Enable=0"), std::string::npos);
  EXPECT_NE(faults.find("ID 5 Hardware Error Status=read failed"), std::string::npos);
  EXPECT_TRUE(luco_arm::motor_faults([](uint8_t, const char * item, uint32_t & value) {
    value = std::string(item) == "Torque Enable" ? 1 : 0;
    return true;
  }).empty());
}

TEST(ArmSafety, PanCheckedOnlyWhenConfigured)
{
  int pan_reads = 0;
  auto read = [&](uint8_t id, const char * item, uint32_t & value) {
    if (id == 0) ++pan_reads;
    value = std::string(item) == "Torque Enable" && id != 0 ? 1 : 0;
    return true;
  };
  EXPECT_TRUE(luco_arm::motor_faults(read, false).empty());
  EXPECT_EQ(pan_reads, 0);
  EXPECT_NE(luco_arm::motor_faults(read, true).find("ID 0 "), std::string::npos);
  EXPECT_EQ(pan_reads, 2);
}

TEST(ArmSafety, PoweredRecoveryChecksBeforeAndAfterSync)
{
  int checks = 0, writes = 0;
  auto sync = [&] {++writes; return true;};
  auto fault = [] {return std::string("torque off");};
  EXPECT_EQ(luco_arm::powered_sync(fault, sync), "torque off");
  EXPECT_EQ(writes, 0);
  auto check = [&] {++checks; return std::string{};};
  EXPECT_FALSE(luco_arm::powered_sync(check, [] {return false;}).empty());
  EXPECT_EQ(checks, 1);
  EXPECT_TRUE(luco_arm::powered_sync(check, sync).empty());
  EXPECT_EQ(checks, 3);
  EXPECT_EQ(writes, 1);
  auto lost = [&] {return std::string(++checks == 5 ? "read failed" : "");};
  EXPECT_EQ(luco_arm::powered_sync(lost, sync), "read failed");
}

#include <map>
#include "dynamixel_hardware_interface/dynamixel/mx_recovery.hpp"

TEST(Overload, BudgetSurvivesSuccessfulRecovery)
{
  luco_arm::OverloadRecovery r;
  EXPECT_FALSE(r.detect([](int id) {return id == 0 || id == 6;}));
  EXPECT_TRUE(r.detect([](int id) {return id == 2;}));
  EXPECT_TRUE(r.attempt([](int id) {return id == 2;}));
  EXPECT_FALSE(r.detect([](int) {return false;}));
  EXPECT_TRUE(r.detect([](int id) {return id == 3;}));
  EXPECT_FALSE(r.attempt([](int) {return true;}));
}

TEST(Overload, FailClosed)
{
  luco_arm::OverloadRecovery r;
  EXPECT_TRUE(r.detect([](int id) {return id == 2;}));
  EXPECT_FALSE(r.attempt([](int) {return false;}));
  EXPECT_FALSE(r.attempt([](int) {return true;}));
  luco_arm::OverloadRecovery simultaneous;
  EXPECT_TRUE(simultaneous.detect([](int id) {return id == 2 || id == 3;}));
  EXPECT_FALSE(simultaneous.attempt([](int) {return true;}));
}

struct MockMotor {
  std::map<std::string, int> values{
    {"Present Input Voltage", 120}, {"Min Voltage Limit", 95}, {"Max Voltage Limit", 160},
    {"Present Temperature", 40}, {"Temperature Limit", 80}, {"Hardware Error Status", 32},
    {"Operating Mode", 3}, {"Position I Gain", 300}, {"Present Position", 2400},
    {"Min Position Limit", 2048}, {"Max Position Limit", 4095}, {"Goal Position", 3300},
    {"Goal Current", 150}, {"Current Limit", 150}};
  int reboots = 0, enables = 0;
  bool restored = false;
  std::string fail;
  const char * run(int mode = 3) {
    return dynamixel_hardware_interface::recover_mx(
      [&](std::string name, bool alert) {
        EXPECT_EQ(alert, reboots == 0);
        return name == fail ? -1 : values[name];
      },
      [&](std::string name, int value) {
        if (name == "Torque Enable") {
          ++enables;
          EXPECT_TRUE(restored);
          EXPECT_EQ(values["Goal Position"], values["Present Position"]);
          EXPECT_EQ(values["Position I Gain"], 300);
        }
        values[name] = value;
        return name != fail;
      },
      [&] {
        ++reboots;
        values["Hardware Error Status"] = values["Position I Gain"] = 0;
        return fail != "reboot";
      },
      [&] {return restored = fail != "map";},
      [](int) {}, mode, 2048, 3072);
  }
};

TEST(Overload, RestoreOnlyAtSyncedPosition)
{
  for (int mode : {3, 5}) {
    MockMotor m;
    m.values["Operating Mode"] = mode;
    EXPECT_EQ(m.run(mode), nullptr);
    EXPECT_EQ(m.reboots, 1);
    EXPECT_EQ(m.enables, 1);
    EXPECT_EQ(m.values["Torque Enable"], 1);
  }
}

TEST(Overload, UnsafeOrMissingDataNeverEnables)
{
  for (const auto & item : std::map<std::string, int>{
      {"Hardware Error Status", 36}, {"Drive Mode", 8}, {"Present Temperature", 80}, {"Torque Enable", 1},
      {"Present Input Voltage", 90}, {"Present Velocity", 1}, {"Present Position", 1999}}) {
    MockMotor m;
    m.values[item.first] = item.second;
    EXPECT_NE(m.run(), nullptr);
    EXPECT_EQ(m.enables, 0);
  }
  for (const char * error : {"reboot", "map", "Goal Position", "Present Position", "Position I Gain"}) {
    MockMotor m;
    m.fail = error;
    EXPECT_NE(m.run(), nullptr);
    EXPECT_EQ(m.enables, 0);
  }
}

TEST(Overload, NoSecondEnableWhenAckIsLost)
{
  MockMotor motor;
  auto read = [&](std::string key, bool) {return motor.values[key];};
  auto write = [&](std::string key, int value) {
      motor.values[key] = value;
      if (key != "Torque Enable") return true;
      ++motor.enables;
      return false;
    };
  auto reboot = [&] {motor.values["Hardware Error Status"] = 0; return true;};
  EXPECT_NE(dynamixel_hardware_interface::recover_mx(
    read, write, reboot, [] {return true;}, [](int) {}, 3, 0, 4095), nullptr);
  EXPECT_EQ(motor.enables, 1);
}
