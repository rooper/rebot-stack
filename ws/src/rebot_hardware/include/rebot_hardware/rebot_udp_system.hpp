// ros2_control SystemInterface for arms driven by rebot-driver (host process, UDP).
// The driver owns the motor bus and the real-time safety loop; this plugin streams
// position (+velocity feed-forward) setpoints and reads joint state every update.
#pragma once

#include <netinet/in.h>

#include <string>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"

namespace rebot_hardware
{

class RebotUdpSystem : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(RebotUdpSystem)

  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;
  hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State & previous) override;
  hardware_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous) override;
  hardware_interface::CallbackReturn on_error(const rclcpp_lifecycle::State & previous) override;
  hardware_interface::return_type perform_command_mode_switch(
    const std::vector<std::string> & start_interfaces,
    const std::vector<std::string> & stop_interfaces) override;
  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & previous) override;
  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  bool poll_state(double wait_s);
  bool fetch_joint_names(std::vector<std::string> & names, std::string & err);
  void send_subscribe();

  std::string host_;
  int udp_port_{7701};
  int http_port_{7700};
  double state_timeout_s_{0.25};
  double connect_timeout_s_{30.0};
  int sock_{-1};
  sockaddr_in addr_{};
  size_t n_{0};
  std::vector<double> pos_, vel_, eff_, cmd_pos_, cmd_vel_;
  uint32_t seq_{0};
  uint8_t mode_{0}, flags_{0};
  rclcpp::Time last_state_;
  bool have_state_{false};
  rclcpp::Clock steady_{RCL_STEADY_TIME};
  double last_sub_{0.0};
};

}  // namespace rebot_hardware
