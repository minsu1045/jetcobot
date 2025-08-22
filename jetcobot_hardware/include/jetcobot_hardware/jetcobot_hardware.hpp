#pragma  once

#include <limits>
#include <cmath>
#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/handle.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/macros.hpp"
#include "hardware_interface/hardware_info.hpp"

#include "jetcobot_hardware/robot_arm.hpp"  // 🔧 팀장님 코드 포함

namespace jetcobot_hardware
{

class JetCobotHardware : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(JetCobotHardware)

  JetCobotHardware();
  ~JetCobotHardware();

  hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override;
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  std::vector<double> hw_commands_;
  std::vector<double> hw_states_;
  std::vector<double> hw_velocities_;  // ✅ 추가
  std::vector<double> hw_efforts_;     // ✅ 추가
  double speed_scaling_{1.0};

  std::shared_ptr<RA::RobotArm> mc_;  // ✅ 여기 이 줄 정확히 추가!
  std::vector<std::string> joint_names_;

   // ✅ 추가: 재전송 방지(디바운스) & 마무리 저속
  std::vector<float> last_cmd_deg_;                 // 마지막 전송 명령(도)
  bool  first_write_{true};                         // 첫 write 여부
  float send_threshold_deg_{0.5f};                  // 이 이상 변할 때만 전송
  float slow_finish_threshold_deg_{2.0f};           // 종점 근처 저속 마무리
  uint8_t speed_fast_{30};                          // 평상시 속도
  uint8_t speed_slow_{10};                          // 마무리 속도
  std::chrono::steady_clock::time_point last_send_; // 마지막 전송 시각(옵션)

   // 🆕 자동 복귀 관련 멤버들 (★반드시 private 안에 선언)
  bool auto_return_enabled_{false};                                      // 자동 복귀 활성화 플래그
  std::chrono::steady_clock::time_point target_reached_time_{};          // 목표점 도달 '예정' 시각
  std::vector<float> home_position_{0.f, 0.f, 0.f, 0.f, 0.f, 0.f};       // 홈 포즈(★deg 단위)
};

}  // namespace jetcobot_hardware