// Copyright 2026 SS Automation
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <array>
#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/clock.hpp"
#include "rclcpp/duration.hpp"
#include "rclcpp/logger.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp_lifecycle/state.hpp"

#include "vahira_hardware/canopen_master.hpp"
#include "vahira_hardware/cia402.hpp"
#include "vahira_hardware/socket_can.hpp"

namespace vahira_hardware
{

/// ros2_control SystemInterface for the Vahira-S1 differential drive:
/// two hub motors on a (dual-axis) CiA 402 servo drive over CANopen / SocketCAN.
///
/// Joints (from <ros2_control>): left wheel, right wheel, each with
///   command: velocity [rad/s]   state: position [rad], velocity [rad/s]
class VahiraSystemHardware : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(VahiraSystemHardware)

  hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override;
  hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_shutdown(const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_error(const rclcpp_lifecycle::State & previous_state) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  using SteadyClock = std::chrono::steady_clock;

  struct Axis
  {
    // configuration
    std::string joint;
    uint8_t node_id{1};
    uint16_t od_offset{0};      ///< 0x000 axis A, 0x800 axis B of a dual-axis drive
    uint8_t pdo_slot{0};        ///< RPDO(slot+1), TPDO(2*slot+1) status+pos, TPDO(2*slot+2) vel
    double sign{1.0};           ///< -1 for a mirrored motor
    // runtime
    uint16_t statusword{0};
    cia402::State state{cia402::State::Unknown};
    cia402::State last_logged_state{cia402::State::Unknown};
    bool fault_reset_phase{false};
    bool have_position{false};
    int32_t raw_position{0};
    int64_t unwrapped_counts{0};
    int64_t zero_counts{0};
    int32_t raw_velocity{0};
    SteadyClock::time_point last_rx{};
    // ros2_control storage
    double cmd_velocity{0.0};
    double pos{0.0};
    double vel{0.0};

    uint32_t rpdo_cob() const {return 0x200u + 0x100u * pdo_slot + node_id;}
    uint32_t tpdo_status_cob() const {return 0x180u + 0x100u * (2u * pdo_slot) + node_id;}
    uint32_t tpdo_velocity_cob() const {return 0x180u + 0x100u * (2u * pdo_slot + 1u) + node_id;}
  };

  bool configure_axis_pdos(const Axis & axis, std::string & error);
  bool configure_node(uint8_t node_id, std::string & error);
  void send_axis_rpdo(const Axis & axis, uint16_t controlword, int32_t target_velocity);
  void process_frames();
  void cycle_outputs(bool enable);
  bool all_enabled() const;

  rclcpp::Logger logger_{rclcpp::get_logger("VahiraSystemHardware")};
  rclcpp::Clock steady_ros_clock_{RCL_STEADY_TIME};

  // parameters
  std::string can_interface_{"can0"};
  uint8_t host_node_id_{0x7F};
  int8_t operation_mode_{cia402::MODE_PROFILE_VELOCITY};
  uint32_t profile_acceleration_{20000};
  uint32_t quick_stop_deceleration_{60000};
  uint16_t heartbeat_timeout_ms_{200};
  int rx_timeout_ms_{100};
  int enable_timeout_ms_{3000};
  double max_wheel_velocity_{13.3};
  bool configure_pdo_{true};
  bool auto_fault_reset_{false};
  UnitConversion units_{};

  std::array<Axis, 2> axes_{};
  SocketCan bus_;
  std::unique_ptr<CanOpenMaster> master_;
  SteadyClock::time_point last_heartbeat_{};
  bool active_{false};
};

}  // namespace vahira_hardware
