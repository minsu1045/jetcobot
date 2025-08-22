#include "jetcobot_hardware/jetcobot_hardware.hpp"
#include "rclcpp/rclcpp.hpp"

#include <vector>
#include <string>
#include <chrono>
#include <algorithm>
#include <signal.h>        // 🆕 싱호 처리를 위해 추가
#include <memory>          // 🆕 shared_ptr 사용을 위해 추가
#include <cmath>   // ✅ std::isnan 사용을 위해 추가

#include <limits>   // ✅ std::numeric_limits 사용

// 🆕 전역 변수 선언 (namespace 밖에 추가)
static std::shared_ptr<RA::RobotArm> g_robot_arm_ptr = nullptr;
static bool g_shutdown_requested = false;

// 🆕 안전한 종료 함수
void emergency_shutdown() {
    if (g_robot_arm_ptr && g_robot_arm_ptr->isConnected() && !g_shutdown_requested) {
        g_shutdown_requested = true;

        std::cout << "\n🛑 긴급 안전 종료 조치 시작..." << std::endl;

        try {
            // 현재 위치에서 안전한 위치로 이동
            std::vector<float> safe_angles = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
            std::cout << "🔧 안전한 위치로 이동 중..." << std::endl;
            g_robot_arm_ptr->SetAngles(safe_angles, 30);

            // 이동 완료 대기
            std::this_thread::sleep_for(std::chrono::milliseconds(2000));

            // 연결 해제
            std::cout << "🔌 연결 해제..." << std::endl;
            g_robot_arm_ptr->DisConnet();

            std::cout << "✅ 긴급 안전 종료 완료!" << std::endl;

        } catch (const std::exception& e) {
            std::cout << "⚠️ 긴급 종료 중 예외 발생: " << e.what() << std::endl;
        }
    }
}

// 🆕 싱호 처리 함수 (Ctrl+C 감지)
void signal_handler(int signum) {
    std::cout << "\n🚨 종료 신호 감지 (Signal: " << signum << ")" << std::endl;

    if (signum == SIGINT || signum == SIGTERM) {
        emergency_shutdown();
    }

    // 프로그램 종료
    exit(signum);
}

namespace jetcobot_hardware
{

JetCobotHardware::JetCobotHardware() {}

JetCobotHardware::~JetCobotHardware()
{
  if (mc_ && mc_->isConnected()) {
    mc_->DisConnet();
  }
}

hardware_interface::CallbackReturn JetCobotHardware::on_init(const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }

  if (info.joints.empty()) {
    RCLCPP_ERROR(rclcpp::get_logger("JetCobotHardware"), "❌ No joints found in hardware_info! Check your URDF and controller config.");
    return CallbackReturn::ERROR;
  }

  for (const auto & joint : info.joints) {
    joint_names_.push_back(joint.name);
    hw_states_.push_back(0.0);
    hw_commands_.push_back(0.0);
    hw_velocities_.push_back(0.0);
    hw_efforts_.push_back(0.0);
  }

  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn JetCobotHardware::on_activate(const rclcpp_lifecycle::State &)
{
  RCLCPP_INFO(rclcpp::get_logger("JetCobotHardware"), "Activating JetCobot hardware interface...");

  mc_ = std::make_shared<RA::RobotArm>(2000); // 💠 타임아웃 여유 있게
  g_robot_arm_ptr = mc_;
  g_shutdown_requested = false;

  std::cout << "🛡️ 안전한 종료 처리기 등록 중..." << std::endl;
  signal(SIGINT, signal_handler);
  signal(SIGTERM, signal_handler);
  std::cout << "✅ 안전한 종료 처리기 등록 완료" << std::endl;

  std::string port = "/dev/ttyUSB0";
  int baud = 1000000;

  if (!mc_->Connet(port, baud)) {
    RCLCPP_ERROR(rclcpp::get_logger("JetCobotHardware"), "Failed to connect to JetCobot via serial");
    return CallbackReturn::ERROR;
  }

  if (!mc_->PowerOn()) {
    RCLCPP_WARN(rclcpp::get_logger("JetCobotHardware"), "Failed to power on JetCobot");
  }

  // ✅ 추가: 디바운스 상태 초기화
  last_cmd_deg_.assign(6, std::numeric_limits<float>::quiet_NaN());
  first_write_ = true;
  last_send_ = std::chrono::steady_clock::now();

  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn JetCobotHardware::on_deactivate(const rclcpp_lifecycle::State &)
{
  if (mc_) {
    std::vector<float> safe_pos = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    mc_->SetAngles(safe_pos, 30);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    mc_->PowerOff();
    mc_->DisConnet();
  }
  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> JetCobotHardware::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> state_interfaces;
  for (size_t i = 0; i < hw_states_.size(); ++i) {
    state_interfaces.emplace_back(joint_names_[i], hardware_interface::HW_IF_POSITION, &hw_states_[i]);
    state_interfaces.emplace_back(joint_names_[i], hardware_interface::HW_IF_VELOCITY, &hw_velocities_[i]);
    state_interfaces.emplace_back(joint_names_[i], hardware_interface::HW_IF_EFFORT, &hw_efforts_[i]);
  }
 
  // ✅ 핵심: speed_scaling state 인터페이스를 반드시 export
  state_interfaces.emplace_back(
      "speed_scaling_sensor",   // 리소스 이름(임의로 OK)
      "speed_scaling",          // ★ 인터페이스 이름은 꼭 "speed_scaling"
      &speed_scaling_
  );

  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> JetCobotHardware::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> command_interfaces;
  for (size_t i = 0; i < hw_commands_.size(); ++i) {
    command_interfaces.emplace_back(joint_names_[i], hardware_interface::HW_IF_POSITION, &hw_commands_[i]);
  }
  return command_interfaces;
}

hardware_interface::return_type JetCobotHardware::read(const rclcpp::Time &, const rclcpp::Duration &)
{
  if (!mc_ || !mc_->isConnected()) {
    RCLCPP_WARN(rclcpp::get_logger("JetCobotHardware"), "⚠️ JetCobot not connected in read()");
    for (size_t i = 0; i < hw_states_.size(); ++i) {
      if (std::isnan(hw_states_[i]))     hw_states_[i] = 0.0;
      if (std::isnan(hw_velocities_[i])) hw_velocities_[i] = 0.0;
      if (std::isnan(hw_efforts_[i]))    hw_efforts_[i] = 0.0;
    }
    return hardware_interface::return_type::OK;
  }

  try {
    std::vector<float> angles;
    if (mc_->GetAngles(angles)) {
      for (size_t i = 0; i < angles.size(); ++i) {
        hw_states_[i] = static_cast<double>(angles[i] * M_PI / 180.0);
        hw_velocities_[i] = 0.0;
        hw_efforts_[i] = 0.0;
      }
    } else {
      RCLCPP_WARN(rclcpp::get_logger("JetCobotHardware"), "⚠️ GetAngles() timeout → 이전 값 유지하고 진행함");
    }

    // 🔧 그리퍼 상태 (마지막 조인트라고 가정)
    int gripper_value = 0;
    size_t idx = joint_names_.size() - 1;  // 마지막 조인트가 그리퍼라고 가정
    if (joint_names_[idx] == "jiazhua_Joint") {
      if (mc_->GetGripperValue(gripper_value)) {
         // 0~255 → 0.0~MAX_OPEN(m)로 선형 매핑
        constexpr double MAX_OPEN = 0.04; // 그리퍼 최대 벌림(미터). 실제값 알면 맞춰서 변경
        int v = std::clamp(gripper_value, 0, 255);
        double pos_m = (static_cast<double>(v) / 255.0) * MAX_OPEN;
        hw_states_[idx] = pos_m;
      } else {
        RCLCPP_WARN(rclcpp::get_logger("JetCobotHardware"), "⚠️ GetGripperValue() timeout → 기본값 사용");
        hw_states_[idx] = 0.0;
      }
      hw_velocities_[idx] = 0.0;
      hw_efforts_[idx] = 0.0;
    }
    
    speed_scaling_ = 1.0;


    return hardware_interface::return_type::OK;
  } catch (const std::exception& e) {
    RCLCPP_ERROR(rclcpp::get_logger("JetCobotHardware"), "Failed to read: %s", e.what());
    return hardware_interface::return_type::ERROR;
  }
}

//=============================================================================
// 2단계: jetcobot_hardware.cpp write() 함수 수정 (기존 로직 + 자동 복귀만 추가)
//=============================================================================

hardware_interface::return_type JetCobotHardware::write(const rclcpp::Time &, const rclcpp::Duration &)
{
  if (!mc_ || !mc_->isConnected()) {
    RCLCPP_ERROR(rclcpp::get_logger("JetCobotHardware"), "❌ write() - JetCobot not connected");
    return hardware_interface::return_type::ERROR;
  }

  // 🔧 1단계: 현재 명령을 도 단위로 변환 (기존과 동일)
  std::vector<float> current_cmd_deg;
  for (size_t i = 0; i < hw_commands_.size() - 1; ++i) {
    float deg = static_cast<float>(hw_commands_[i] * 180.0 / M_PI);
    current_cmd_deg.push_back(deg);
  }

  // 🔧 2단계: 첫 번째 호출이거나 충분한 변화가 있는지 확인 (기존과 동일)
  bool should_send = first_write_;
  
  if (!first_write_) {
    for (size_t i = 0; i < current_cmd_deg.size(); ++i) {
      if (std::isnan(last_cmd_deg_[i]) || 
          std::abs(current_cmd_deg[i] - last_cmd_deg_[i]) > send_threshold_deg_) {
        should_send = true;
        break;
      }
    }
  }

  // 🆕 3단계: 자동 복귀 로직 (새로 추가된 부분!)
  std::vector<float> cmd_to_send = current_cmd_deg;  // 기본적으로는 외부 명령 사용
  
  if (should_send && !auto_return_enabled_) {
    // 새로운 목표점으로 이동 시작
    auto_return_enabled_ = true;
    target_reached_time_ = std::chrono::steady_clock::now() + std::chrono::seconds(5); // 5초 후 복귀
    RCLCPP_INFO(rclcpp::get_logger("JetCobotHardware"), "🎯 목표점 이동 시작, 5초 후 자동 복귀 예정");
  }
  
  // 자동 복귀 시간 체크
  if (auto_return_enabled_ && std::chrono::steady_clock::now() >= target_reached_time_) {
    cmd_to_send = home_position_;  // 제자리로 복귀 명령
    should_send = true;
    auto_return_enabled_ = false;  // 복귀 완료
    RCLCPP_INFO(rclcpp::get_logger("JetCobotHardware"), "🏠 자동 복귀 시작!");
  }

  // 🔧 4단계: 조건부 전송 (기존과 거의 동일, cmd_to_send만 사용)
  if (should_send) {
    RCLCPP_INFO(rclcpp::get_logger("JetCobotHardware"), 
                "🚀 실제 SetAngles 전송");
    
    // 관절 각도 전송
    uint8_t speed = speed_fast_;  // 기본 속도 30
    bool success = mc_->SetAngles(cmd_to_send, speed);  // ← cmd_to_send 사용
    
    if (success) {
      // 성공시 마지막 명령 저장
      last_cmd_deg_ = cmd_to_send;  // ← cmd_to_send 사용
      first_write_ = false;
      last_send_ = std::chrono::steady_clock::now();
      
      RCLCPP_INFO(rclcpp::get_logger("JetCobotHardware"), 
                  "✅ SetAngles 성공: [%.1f, %.1f, %.1f, %.1f, %.1f, %.1f]",
                  cmd_to_send[0], cmd_to_send[1], cmd_to_send[2],
                  cmd_to_send[3], cmd_to_send[4], cmd_to_send[5]);
    } else {
      RCLCPP_WARN(rclcpp::get_logger("JetCobotHardware"), "⚠️ SetAngles 실패");
    }

    // 🔧 5단계: 그리퍼 처리 (기존과 동일)
    double gripper_pos_m = hw_commands_.back();
    constexpr double OPEN_THRESHOLD = 0.02;
    RA::Gripper target_gripper_state = 
        (gripper_pos_m > OPEN_THRESHOLD) ? RA::Gripper::Open : RA::Gripper::Close;
    
    uint8_t grip_speed = 30;
    bool gsuccess = mc_->SetGripperState(target_gripper_state, grip_speed);
    
    RCLCPP_INFO(rclcpp::get_logger("JetCobotHardware"),
                "🔧 Gripper: %.3f m → %s → %s",
                gripper_pos_m,
                (target_gripper_state == RA::Gripper::Open ? "Open" : "Close"),
                gsuccess ? "Success" : "Failed");

    return (success && gsuccess) ? 
           hardware_interface::return_type::OK : 
           hardware_interface::return_type::ERROR;
  } else {
    // 🔧 6단계: 변화가 없으면 전송하지 않음 (기존과 동일)
    return hardware_interface::return_type::OK;
  }
}

}  // namespace jetcobot_hardware

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(jetcobot_hardware::JetCobotHardware, hardware_interface::SystemInterface)