// Luco 팔 ros2_control 하드웨어 플러그인 (luco_arm_hardware/ArmSystem).
//
// 기본 DynamixelHardware(dynamixel_hardware_interface)를 그대로 상속해서 통신·위치 제어는
// 원래 드라이버가 담당한다. 이 플러그인은 그리퍼 전류와 통신 오류 후 복구를 관리한다.
//   - 평소(닫는 중, 상자를 쥐고 있는 중): gripper_current_normal (arm.yaml, 지금 150 ≈ 0.5 A)
//   - 완전히 열린 채로 grip_stable_time 동안 있으면: gripper_current_open (15) 로 낮춤 (발열·전류 절약)
// 언제 어떤 전류를 쓸지는 current_policy.hpp 의 CurrentPolicy 가 정함.
//
// 실물(use_mock_arm:=false)에서만 로드됨. mock 은 mock_components/GenericSystem 을 씀.
// 설정 파일: luco_arm_common/config/arm.yaml, 모터 설정: luco_description luco_arm.ros2_control.xacro

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <dynamixel_hardware_interface/dynamixel_hardware_interface.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <vector>
#include <chrono>
#include <cmath>
#include <string>
#include <std_srvs/srv/trigger.hpp>
#include <std_msgs/msg/string.hpp>
#include "arm_safety.hpp"
#include "current_policy.hpp"

namespace luco_arm
{
using Base = dynamixel_hardware_interface::DynamixelHardware;
using Callback = hardware_interface::CallbackReturn;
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
      verified_start_ = true;
      positioning_ = true;  // No inactive read/write before verified activation.
      if (Base::on_init(params) != Callback::SUCCESS) return Callback::ERROR;

      const auto joint = cfg["gripper_joint"].as<std::string>();
      current_ = joint_command(joint, "effort");
      target_ = joint_command(joint, "position");
      output_ = filtered_command(joint, "position");
      feedback_ = motor_state(kGripperGpio, "Goal Current");
      position_ = joint_state(joint, "position");
      // 제어용 위치와 수신 유효성을 같은 패킷으로 보낸다. RViz용 /joint_states는 그대로 둔다.
      sample_.name = cfg["arm_joints"].as<std::vector<std::string>>();
      sample_.name.push_back(joint);
      sample_.position.resize(sample_.name.size());
      positions_.clear();
      for (const auto & name : sample_.name) positions_.push_back(joint_state(name, "position"));
      samples_ = std::make_unique<SamplePublisher>(
        this->create_publisher<Sample>("/arm/hardware_feedback", rclcpp::QoS(10)));
      // Base::read spins this service on the bus thread. No second serial-port owner.
      const auto & gpios = params.hardware_info.gpios;
      with_pan_ = std::any_of(gpios.begin(), gpios.end(),
        [](const auto & gpio) {return gpio.name == "dxl0";});
      overload_event_ = this->create_publisher<std_msgs::msg::String>(
        "/arm_hardware/overload", rclcpp::QoS(1));
      check_ = this->create_service<Check>("/arm_hardware/check_motors",
        [this](Check::Request::SharedPtr, Check::Response::SharedPtr response) {
          response->message = faults();
          response->success = response->message.empty();
        });
      sync_ = this->create_service<Check>("/arm_hardware/sync_positions",
        [this](Check::Request::SharedPtr, Check::Response::SharedPtr response) {
          response->success = sync_hold(response->message);
        });
      *current_ = s.normal;
      return Callback::SUCCESS;
    } catch (const std::exception & e) {
      RCLCPP_ERROR(log_, "%s", e.what());
      return Callback::ERROR;
    }
  }

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override
  {
    using Result = hardware_interface::return_type;
    if (locked()) return Result::ERROR;
    const auto result = Base::read(time, period);
    if (result != Result::OK || !started_ || positioning_) return result;
    if (!overload_.detect([this](uint8_t id) {return fresh_overload_shutdown(id);})) {
      return result;
    }
    // ERROR stops controllers. Do not block the cyclic read with a reboot or
    // continue sending pre-fault trajectories while the supervisor cancels goals.
    positioning_ = true;
    overload_at_ = Clock::now();
    std_msgs::msg::String event;
    event.data = locked() ? "locked" : std::to_string(overload_.id);
    RCLCPP_ERROR(log_, "Overload shutdown: %s", event.data.c_str());
    overload_event_->publish(event);
    return Result::ERROR;
  }

  // After a read/write timeout let controller_manager configure the arm again.
  Callback on_error(const rclcpp_lifecycle::State &) override
  {
    if (locked() || pending()) return Callback::SUCCESS;
    if (!started_) return Callback::ERROR;
    recovering_ = true;
    positioning_ = true;
    return Callback::SUCCESS;
  }

  Callback on_configure(const rclcpp_lifecycle::State &) override
  {
    if (locked()) return Callback::FAILURE;
    if (pending() || !started_ || recovering_) return Callback::SUCCESS;
    return release_for_positioning() ? Callback::SUCCESS : Callback::FAILURE;
  }

  Callback on_deactivate(const rclcpp_lifecycle::State &) override
  {
    if (locked() || pending() || recovering_) return Callback::SUCCESS;
    return release_for_positioning() ? Callback::SUCCESS : Callback::ERROR;
  }

  Callback on_activate(const rclcpp_lifecycle::State & state) override
  {
    if (locked()) return Callback::FAILURE;
    if (pending()) {
      const bool ok = overload_.attempt([this](uint8_t id) {
          if (Clock::now() - overload_at_ > std::chrono::seconds(15)) return false;
          if (!restore_overloaded_motor(id, id == 5 ? 5 : 3, 2048, 3072)) return false;
          std::string reason;
          if (!sync_hold(reason)) {
            RCLCPP_ERROR(log_, "Post-overload hold failed: %s", reason.c_str());
            return false;
          }
          return true;
        });
      if (!ok) {
        RCLCPP_ERROR(log_, "Overload recovery failed. No automatic retry.");
        return Callback::FAILURE;
      }
      positioning_ = false;
      RCLCPP_INFO(log_, "ID %u overload recovery: current position synced, torque ON verified",
        unsigned(overload_.id));
      return Callback::SUCCESS;
    }
    if (recovering_) {
      std::string reason;
      if (!sync_hold(reason)) {
        RCLCPP_ERROR(log_, "Powered recovery failed: %s", reason.c_str());
        return Callback::FAILURE;
      }
      recovering_ = false;
      positioning_ = false;
      return Callback::SUCCESS;
    }
    const auto result = Base::on_activate(state);
    if (result != Callback::SUCCESS) return result;
    if (!std::isfinite(*target_)) {
      Base::on_deactivate(state);
      return Callback::ERROR;
    }
    started_ = true;
    policy_.reset(*target_);
    reported_ = false;
    return Callback::SUCCESS;
  }

private:
  using Check = std_srvs::srv::Trigger;
  rclcpp::Service<Check>::SharedPtr check_, sync_;
  OverloadRecovery overload_;
  Clock::time_point overload_at_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr overload_event_;
  bool pending() const {return overload_.state == OverloadRecovery::State::Pending;}
  bool locked() const {return overload_.state == OverloadRecovery::State::Locked;}
  bool recovering_ = false;
  bool with_pan_ = false;

  std::string faults()
  {
    return motor_faults([this](uint8_t id, const char * item, uint32_t & v) {
      return read_register(id, item, v);
    }, with_pan_);
  }

  bool sync_hold(std::string & reason)
  {
    reason = powered_sync([this] {return faults();}, [this] {return sync_powered_positions();});
    if (!reason.empty()) return false;
    policy_.reset(*target_);
    reported_ = false;
    return true;
  }

  void prepare_commands(bool starting, bool fresh) override
  {
    // 최초 활성화와 재부팅 모두 토크를 켜기 전에 현재 위치와 기본 전류를 전송한다.
    if (starting) {
      *current_ = settings_.normal;
      *output_ = *target_;
      return;
    }
    // 발행기가 바빠도 누락된 읽기 실패를 다음 정상값보다 먼저 전달한다.
    if (!fresh) pending_gap_ = true;
    sample_.header.stamp = this->now();
    for (size_t i = 0; i < positions_.size(); ++i) {
      sample_.position[i] = pending_gap_ ? NAN : *positions_[i];
    }
    if (samples_->try_publish(sample_)) pending_gap_ = false;

    const double now = std::chrono::duration<double>(Clock::now().time_since_epoch()).count();
    const auto out = policy_.step(settings_, now, *target_, *position_, fresh ? *feedback_ : NAN);
    if (out.blocked && !reported_) {
      RCLCPP_ERROR(log_, "Gripper command blocked: Goal Current %.0f not confirmed. "
        "Return to previous target to reset.", settings_.normal);
    }
    reported_ = out.blocked;
    *current_ = out.current;
    *output_ = out.position;
  }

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
  double * current_ = nullptr;
  double * output_ = nullptr;  // 모터 전송용 위치. 컨트롤러의 목표값은 그대로 유지한다.
  const double * target_ = nullptr;
  const double * feedback_ = nullptr;
  const double * position_ = nullptr;
  using Sample = sensor_msgs::msg::JointState;
  using SamplePublisher = realtime_tools::RealtimePublisher<Sample>;
  bool pending_gap_ = false;
  Sample sample_;
  std::vector<const double *> positions_;
  std::unique_ptr<SamplePublisher> samples_;
  bool started_ = false;
  bool reported_ = false;     // 막힘 로그를 이미 남겼는지
};
}  // namespace luco_arm

PLUGINLIB_EXPORT_CLASS(luco_arm::ArmSystem, hardware_interface::SystemInterface)
