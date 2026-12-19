// Luco 팔 ros2_control 하드웨어 플러그인 (luco_arm_hardware/ArmSystem).
//
// 기본 DynamixelHardware(dynamixel_hardware_interface)를 그대로 상속해서 통신·위치 제어는
// 전부 원래 드라이버가 하고, 여기서는 그리퍼 모터(ID 5)의 Goal Current 만 바꿔 씀.
//   - 평소(닫는 중, 상자를 쥐고 있는 중): gripper_current_normal (arm.yaml, 지금 150 ≈ 0.5 A)
//   - 완전히 열린 채로 grip_stable_time 동안 있으면: gripper_current_open (15) 로 낮춤 (발열·전류 절약)
// 언제 어떤 전류를 쓸지는 current_policy.hpp 의 CurrentPolicy 가 정함.
//
// 실물(use_mock_arm:=false)에서만 로드됨. mock 은 mock_components/GenericSystem 을 씀.
// 설정 파일: luco_arm_common/config/arm.yaml, 모터 설정: luco_description luco_arm.ros2_control.xacro

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <dynamixel_hardware_interface/dynamixel_hardware_interface.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <yaml-cpp/yaml.h>
#include <chrono>
#include <limits>
#include <optional>
#include <string>
#include <utility>
#include "current_policy.hpp"

namespace luco_arm
{
using Base = dynamixel_hardware_interface::DynamixelHardware;
using Callback = hardware_interface::CallbackReturn;
using Result = hardware_interface::return_type;
using Clock = std::chrono::steady_clock;

// 그리퍼 모터의 gpio 이름 (xacro 의 <gpio name="dxl5">)
constexpr const char * kGripperGpio = "dxl5";

class ArmSystem final : public Base
{
public:
  // ---------------- 초기화: 설정 읽기 + 검사 + 인터페이스 핸들 확보 ----------------
  Callback on_init(const hardware_interface::HardwareComponentInterfaceParams & params) override
  {
    try {
      // arm.yaml 에서 그리퍼 전류 설정을 읽음 (텔레옵·자동 파지와 같은 파일)
      const auto cfg = YAML::LoadFile(
        ament_index_cpp::get_package_share_directory("luco_arm_common") + "/config/arm.yaml");
      settings_ = {cfg["gripper_current_enabled"].as<bool>(),
        cfg["gripper_current_normal"].as<double>(), cfg["gripper_current_open"].as<double>(),
        cfg["gripper_open"].as<double>(), cfg["gripper_current_open_tolerance"].as<double>(),
        cfg["grip_stable_time"].as<double>()};
      const auto & s = settings_;

      // xacro 에 적힌 dxl5 의 Current Limit. 모터는 Goal Current 를 이 값보다 크게 받지 않으므로
      // arm.yaml 의 normal 과 다르면 읽어 온 값이 normal 과 안 맞아 그리퍼 명령이 전부 막힘
      // -> 시작할 때 미리 잡아냄. 전류를 바꿀 때는 arm.yaml 과 xacro 두 곳만 고치면 됨.
      const double limit = gripper_current_limit(params.hardware_info);
      if (s.normal != limit) {
        throw std::runtime_error("gripper_current_normal (" + std::to_string(s.normal) +
          ") must equal " + kGripperGpio + " Current Limit in xacro (" + std::to_string(limit) + ")");
      }

      // 나머지 값 검사. 잘못된 설정으로 실물을 움직이지 않도록 하나라도 틀리면 하드웨어를 안 켬.
      //   normal, hold: 모터 raw 정수 단위(3.36 mA), hold 는 normal 보다 작아야 의미가 있음
      //   open: 열림 각도 0 rad 기준으로만 만든 로직
      //   tolerance: 열림 판정 범위. 자동 파지의 열림 확인 범위보다 넓으면 안 됨
      if (!(s.normal >= 1 && s.normal == std::floor(s.normal) &&
        s.hold >= 1 && s.hold < s.normal && s.hold == std::floor(s.hold) &&
        s.open == 0 && s.tolerance > 0 &&
        s.tolerance <= cfg["grip_release_tolerance"].as<double>() &&
        s.dwell > 0 && std::isfinite(s.dwell))) {
        throw std::runtime_error("Invalid gripper current settings");
      }

      // 여기서 원래 드라이버가 포트를 열고 모터 설정(xacro 의 param)을 씀
      if (Base::on_init(params) != Callback::SUCCESS) return Callback::ERROR;

      // 원래 드라이버의 export 함수는 드라이버 내부 double 을 가리키는 핸들을 돌려줌.
      // 그 핸들을 따로 보관해서 값을 직접 읽고 씀. 컨트롤러에 내보내는 인터페이스는 그대로라
      // gripper_controller 는 이 플러그인이 있는지 모름.
      //   current_  : 그리퍼 관절 effort 명령 = ID 5 Goal Current 로 써짐
      //   target_   : 그리퍼 관절 position 명령 (gripper_controller 가 쓰는 목표 각도)
      //   feedback_ : dxl5 Goal Current 상태 = 모터에서 다시 읽어 온 실제 설정값 (레지스터 102)
      //   position_ : 그리퍼 관절 현재 각도
      const auto joint = cfg["gripper_joint"].as<std::string>();
      for (auto & cmd : Base::export_command_interfaces()) {
        if (cmd.get_name() == joint + "/effort") current_.emplace(std::move(cmd));
        else if (cmd.get_name() == joint + "/position") target_.emplace(std::move(cmd));
      }
      for (auto & state : Base::export_state_interfaces()) {
        if (state.get_name() == std::string(kGripperGpio) + "/Goal Current") feedback_.emplace(std::move(state));
        else if (state.get_name() == joint + "/position") position_.emplace(std::move(state));
      }
      if (!current_ || !target_ || !feedback_ || !position_ || !current_->set_value(s.normal)) {
        throw std::runtime_error("Missing Luco gripper interfaces");
      }
      return Callback::SUCCESS;
    } catch (const std::exception & e) {
      RCLCPP_ERROR(log_, "%s", e.what());
      return Callback::ERROR;
    }
  }

  // ---------------- 활성화: 토크를 켜기 전에 전류를 normal 로 맞춤 ----------------
  Callback on_activate(const rclcpp_lifecycle::State & state) override
  {
    // Base::on_activate 가 토크를 켜기 전에 모든 목표값(effort 포함)을 한 번 씀.
    // 그때 normal 이 나가도록 먼저 넣어 둠.
    if (!current_->set_value(settings_.normal)) return Callback::ERROR;
    const auto result = Base::on_activate(state);
    if (result != Callback::SUCCESS) return result;

    // 켜질 때의 그리퍼 목표 각도에서 정책을 새로 시작 (예전 상태가 남지 않게)
    const double initial = target_->get_optional().value_or(NAN);
    if (!std::isfinite(initial)) {
      Base::on_deactivate(state);
      return Callback::ERROR;
    }
    policy_.reset(initial);
    last_read_ = NAN;
    reported_ = false;
    return Callback::SUCCESS;
  }

  // ---------------- 읽기 (매 주기, write 보다 먼저) ----------------
  Result read(const rclcpp::Time & time, const rclcpp::Duration & period) override
  {
    // feedback_ 에 NaN 을 먼저 넣어 두고, 버스 읽기가 성공했을 때만 진짜 값으로 바뀌게 함.
    // (원래 드라이버는 통신이 잠깐 끊겨도 error_timeout_ms 동안은 OK 를 돌려주므로,
    //  NaN 이면 "이번 주기에 새로 읽은 값이 없음" 으로 구분)
    // Present Current(126)는 실제 부하 전류라 확인에 못 씀 -> Goal Current(102)를 읽어 확인.
    // 재부팅(복구) 요청이 들어오면 read() 안에서 Base::start 가 불릴 수 있는데,
    // 그때 첫 패킷이 normal 로 나가도록 effort 명령도 normal 로 넣어 둠 (메모리만 바뀜, 버스에는 안 씀).
    if (!current_->set_value(settings_.normal) ||
      !feedback_->set_value(std::numeric_limits<double>::quiet_NaN())) return Result::ERROR;
    const auto result = Base::read(time, period);
    last_read_ = result == Result::OK ? feedback_->get_optional().value_or(NAN) : NAN;
    return result;
  }

  // ---------------- 쓰기 (매 주기): 정책이 정한 전류·각도를 모터로 ----------------
  Result write(const rclcpp::Time & time, const rclcpp::Duration & period) override
  {
    const auto goal = target_->get_optional().value_or(NAN);  // 컨트롤러가 원하는 그리퍼 각도
    const double now = std::chrono::duration<double>(Clock::now().time_since_epoch()).count();
    // last_read_ 는 한 번만 쓰고 NaN 으로 비움 (같은 읽기 값을 두 주기에 쓰지 않게)
    const auto out = policy_.step(settings_, now, goal, position_->get_optional().value_or(NAN),
      std::exchange(last_read_, NAN));

    // 막힘(blocked)은 처음 한 번만 로그
    if (out.blocked && !reported_) {
      RCLCPP_ERROR(log_, "Gripper command blocked: Goal Current %.0f not confirmed. "
        "Return to previous target to reset.", settings_.normal);
    }
    reported_ = out.blocked;

    // 정책이 정한 전류와 각도로 잠깐 바꿔서 원래 드라이버가 모터에 쓰게 함
    if (!current_->set_value(out.current) || !target_->set_value(out.position)) return Result::ERROR;
    const auto result = Base::write(time, period);
    // 컨트롤러가 준 목표 각도로 되돌려 놓음. 정책이 각도를 잠깐 붙잡고 있어도
    // 컨트롤러 쪽에서는 자기 명령이 그대로 보이게.
    if (!target_->set_value(goal)) return Result::ERROR;
    return result;
  }

private:
  // xacro 의 <gpio name="dxl5"> 에서 Current Limit param 을 찾아 숫자로 돌려줌
  static double gripper_current_limit(const hardware_interface::HardwareInfo & info)
  {
    for (const auto & gpio : info.gpios) {
      if (gpio.name != kGripperGpio) continue;
      const auto it = gpio.parameters.find("Current Limit");
      if (it == gpio.parameters.end()) break;
      return std::stod(it->second);
    }
    throw std::runtime_error(std::string(kGripperGpio) + " Current Limit not set in xacro");
  }

  rclcpp::Logger log_ = rclcpp::get_logger("luco_arm_hardware");
  Settings settings_{};       // arm.yaml 에서 읽은 그리퍼 전류 설정
  CurrentPolicy policy_;      // 언제 어떤 전류를 쓸지 정함 (current_policy.hpp)
  std::optional<hardware_interface::CommandInterface> current_, target_;
  std::optional<hardware_interface::StateInterface> feedback_, position_;
  double last_read_ = NAN;    // 이번 주기에 모터에서 읽은 Goal Current (못 읽었으면 NaN)
  bool reported_ = false;     // 막힘 로그를 이미 남겼는지
};
}  // namespace luco_arm

PLUGINLIB_EXPORT_CLASS(luco_arm::ArmSystem, hardware_interface::SystemInterface)
