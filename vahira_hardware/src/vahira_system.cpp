// Copyright 2026 SS Automation
// SPDX-License-Identifier: Apache-2.0
#include "vahira_hardware/vahira_system.hpp"

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <cmath>
#include <set>
#include <stdexcept>
#include <thread>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"

namespace vahira_hardware
{

using hardware_interface::CallbackReturn;
using hardware_interface::return_type;

namespace
{

std::string param(
  const hardware_interface::HardwareInfo & info, const std::string & name, const std::string & def)
{
  const auto it = info.hardware_parameters.find(name);
  return it == info.hardware_parameters.end() ? def : it->second;
}

long param_int(const hardware_interface::HardwareInfo & info, const std::string & name, long def)
{
  const auto it = info.hardware_parameters.find(name);
  // base 0: accepts "127", "0x7F", "0x800"
  return it == info.hardware_parameters.end() ? def : std::stol(it->second, nullptr, 0);
}

double param_double(const hardware_interface::HardwareInfo & info, const std::string & name, double def)
{
  const auto it = info.hardware_parameters.find(name);
  return it == info.hardware_parameters.end() ? def : std::stod(it->second);
}

bool param_bool(const hardware_interface::HardwareInfo & info, const std::string & name, bool def)
{
  const auto it = info.hardware_parameters.find(name);
  if (it == info.hardware_parameters.end()) {return def;}
  std::string v = it->second;
  std::transform(v.begin(), v.end(), v.begin(), ::tolower);
  return v == "true" || v == "1" || v == "yes";
}

int32_t le_i32(const uint8_t * d)
{
  return static_cast<int32_t>(
    static_cast<uint32_t>(d[0]) | (static_cast<uint32_t>(d[1]) << 8) |
    (static_cast<uint32_t>(d[2]) << 16) | (static_cast<uint32_t>(d[3]) << 24));
}

uint16_t le_u16(const uint8_t * d)
{
  return static_cast<uint16_t>(d[0] | (d[1] << 8));
}

}  // namespace

// ---------------------------------------------------------------- lifecycle

CallbackReturn VahiraSystemHardware::on_init(const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }

  if (info_.joints.size() != 2) {
    RCLCPP_FATAL(logger_, "Expected 2 wheel joints (left, right), got %zu", info_.joints.size());
    return CallbackReturn::ERROR;
  }
  for (const auto & joint : info_.joints) {
    if (joint.command_interfaces.size() != 1 ||
      joint.command_interfaces[0].name != hardware_interface::HW_IF_VELOCITY)
    {
      RCLCPP_FATAL(logger_, "Joint '%s' needs exactly one 'velocity' command interface",
        joint.name.c_str());
      return CallbackReturn::ERROR;
    }
    if (joint.state_interfaces.size() != 2 ||
      joint.state_interfaces[0].name != hardware_interface::HW_IF_POSITION ||
      joint.state_interfaces[1].name != hardware_interface::HW_IF_VELOCITY)
    {
      RCLCPP_FATAL(logger_, "Joint '%s' needs state interfaces 'position' then 'velocity'",
        joint.name.c_str());
      return CallbackReturn::ERROR;
    }
  }

  try {
    can_interface_ = param(info_, "can_interface", "can0");
    host_node_id_ = static_cast<uint8_t>(param_int(info_, "host_node_id", 0x7F));
    operation_mode_ = static_cast<int8_t>(param_int(info_, "operation_mode", cia402::MODE_PROFILE_VELOCITY));
    profile_acceleration_ = static_cast<uint32_t>(param_int(info_, "profile_acceleration", 20000));
    quick_stop_deceleration_ = static_cast<uint32_t>(param_int(info_, "quick_stop_deceleration", 60000));
    heartbeat_timeout_ms_ = static_cast<uint16_t>(param_int(info_, "heartbeat_timeout_ms", 200));
    rx_timeout_ms_ = static_cast<int>(param_int(info_, "rx_timeout_ms", 100));
    enable_timeout_ms_ = static_cast<int>(param_int(info_, "enable_timeout_ms", 3000));
    max_wheel_velocity_ = param_double(info_, "max_wheel_velocity", 13.3);
    configure_pdo_ = param_bool(info_, "configure_pdo", true);
    auto_fault_reset_ = param_bool(info_, "auto_fault_reset", false);

    units_.counts_per_rev = param_double(info_, "encoder_counts_per_rev", 4096.0);
    units_.gear_ratio = param_double(info_, "gear_ratio", 1.0);
    if (!parse_velocity_unit(param(info_, "velocity_unit", "counts_per_second"), units_.velocity_unit)) {
      RCLCPP_FATAL(logger_, "velocity_unit must be 'counts_per_second' or 'rpm'");
      return CallbackReturn::ERROR;
    }

    const std::array<std::string, 2> prefix{"left_", "right_"};
    const std::array<long, 2> default_offset{0x000, 0x800};
    const std::array<long, 2> default_slot{0, 1};
    const std::array<bool, 2> default_invert{false, true};
    for (size_t i = 0; i < 2; ++i) {
      Axis & a = axes_[i];
      a.joint = info_.joints[i].name;
      a.node_id = static_cast<uint8_t>(param_int(info_, prefix[i] + "node_id", 1));
      a.od_offset = static_cast<uint16_t>(param_int(info_, prefix[i] + "object_offset", default_offset[i]));
      a.pdo_slot = static_cast<uint8_t>(param_int(info_, prefix[i] + "pdo_slot", default_slot[i]));
      a.sign = param_bool(info_, prefix[i] + "invert", default_invert[i]) ? -1.0 : 1.0;
      if (a.node_id < 1 || a.node_id > 127 || a.pdo_slot > 1) {
        RCLCPP_FATAL(logger_, "%s: node_id must be 1..127 and pdo_slot 0..1", a.joint.c_str());
        return CallbackReturn::ERROR;
      }
    }
  } catch (const std::exception & e) {
    RCLCPP_FATAL(logger_, "Bad hardware parameter: %s", e.what());
    return CallbackReturn::ERROR;
  }

  if (axes_[0].node_id == axes_[1].node_id && axes_[0].pdo_slot == axes_[1].pdo_slot) {
    RCLCPP_FATAL(logger_, "Both axes on node %u use the same pdo_slot - COB-IDs would collide",
      axes_[0].node_id);
    return CallbackReturn::ERROR;
  }

  RCLCPP_INFO(logger_,
    "Vahira-S1 hardware: %s, left node %u axis+0x%03X slot %u, right node %u axis+0x%03X slot %u, "
    "%.0f counts/rev, gear %.2f, mode %d",
    can_interface_.c_str(), axes_[0].node_id, axes_[0].od_offset, axes_[0].pdo_slot,
    axes_[1].node_id, axes_[1].od_offset, axes_[1].pdo_slot, units_.counts_per_rev,
    units_.gear_ratio, operation_mode_);
  return CallbackReturn::SUCCESS;
}

CallbackReturn VahiraSystemHardware::on_configure(const rclcpp_lifecycle::State &)
{
  std::string err;
  if (!bus_.open(can_interface_, err)) {
    RCLCPP_ERROR(logger_, "Cannot open CAN '%s': %s (run scripts/setup_can.sh?)",
      can_interface_.c_str(), err.c_str());
    return CallbackReturn::ERROR;
  }
  master_ = std::make_unique<CanOpenMaster>(bus_);
  for (auto & a : axes_) {
    a.cmd_velocity = 0.0;
    a.vel = 0.0;
  }
  RCLCPP_INFO(logger_, "CAN '%s' open", can_interface_.c_str());
  return CallbackReturn::SUCCESS;
}

CallbackReturn VahiraSystemHardware::on_cleanup(const rclcpp_lifecycle::State &)
{
  master_.reset();
  bus_.close();
  return CallbackReturn::SUCCESS;
}

bool VahiraSystemHardware::configure_node(uint8_t node_id, std::string & error)
{
  // Heartbeat consumer: the drive watches our heartbeat and runs its abort-connection
  // reaction (0x6007) if this PC / process dies. Optional objects: warn, don't fail.
  std::string e;
  const uint32_t hb = (static_cast<uint32_t>(host_node_id_) << 16) | heartbeat_timeout_ms_;
  if (!master_->sdo_write(node_id, 0x1016, 0x01, hb, 4, e)) {
    RCLCPP_WARN(logger_, "node %u: heartbeat consumer 0x1016 not set (%s) - drive will NOT stop "
      "on host loss unless configured in the drive", node_id, e.c_str());
  }
  (void)error;
  return true;
}

bool VahiraSystemHardware::configure_axis_pdos(const Axis & a, std::string & error)
{
  const uint8_t n = a.node_id;
  const uint16_t off = a.od_offset;
  const uint8_t rpdo = a.pdo_slot;              // RPDO number - 1
  const uint8_t tpdo_s = 2 * a.pdo_slot;        // TPDO number - 1 (status + position)
  const uint8_t tpdo_v = 2 * a.pdo_slot + 1;    // TPDO number - 1 (velocity)
  constexpr uint32_t PDO_INVALID = 0x80000000u;

  auto map = [](uint16_t index, uint8_t sub, uint8_t bits) {
      return (static_cast<uint32_t>(index) << 16) | (static_cast<uint32_t>(sub) << 8) | bits;
    };

  struct W {uint16_t i; uint8_t s; uint32_t v; uint8_t size;};
  const std::vector<W> seq = {
    // RPDO: controlword + target velocity, applied on SYNC
    {static_cast<uint16_t>(0x1400 + rpdo), 1, a.rpdo_cob() | PDO_INVALID, 4},
    {static_cast<uint16_t>(0x1600 + rpdo), 0, 0, 1},
    {static_cast<uint16_t>(0x1600 + rpdo), 1, map(cia402::OD_CONTROLWORD + off, 0, 16), 4},
    {static_cast<uint16_t>(0x1600 + rpdo), 2, map(cia402::OD_TARGET_VELOCITY + off, 0, 32), 4},
    {static_cast<uint16_t>(0x1600 + rpdo), 0, 2, 1},
    {static_cast<uint16_t>(0x1400 + rpdo), 2, 0x01, 1},
    {static_cast<uint16_t>(0x1400 + rpdo), 1, a.rpdo_cob(), 4},
    // TPDO: statusword + position actual, every SYNC
    {static_cast<uint16_t>(0x1800 + tpdo_s), 1, a.tpdo_status_cob() | PDO_INVALID, 4},
    {static_cast<uint16_t>(0x1A00 + tpdo_s), 0, 0, 1},
    {static_cast<uint16_t>(0x1A00 + tpdo_s), 1, map(cia402::OD_STATUSWORD + off, 0, 16), 4},
    {static_cast<uint16_t>(0x1A00 + tpdo_s), 2, map(cia402::OD_POSITION_ACTUAL + off, 0, 32), 4},
    {static_cast<uint16_t>(0x1A00 + tpdo_s), 0, 2, 1},
    {static_cast<uint16_t>(0x1800 + tpdo_s), 2, 0x01, 1},
    {static_cast<uint16_t>(0x1800 + tpdo_s), 1, a.tpdo_status_cob(), 4},
    // TPDO: velocity actual, every SYNC
    {static_cast<uint16_t>(0x1800 + tpdo_v), 1, a.tpdo_velocity_cob() | PDO_INVALID, 4},
    {static_cast<uint16_t>(0x1A00 + tpdo_v), 0, 0, 1},
    {static_cast<uint16_t>(0x1A00 + tpdo_v), 1, map(cia402::OD_VELOCITY_ACTUAL + off, 0, 32), 4},
    {static_cast<uint16_t>(0x1A00 + tpdo_v), 0, 1, 1},
    {static_cast<uint16_t>(0x1800 + tpdo_v), 2, 0x01, 1},
    {static_cast<uint16_t>(0x1800 + tpdo_v), 1, a.tpdo_velocity_cob(), 4},
  };

  for (const auto & w : seq) {
    std::string e;
    if (!master_->sdo_write(n, w.i, w.s, w.v, w.size, e)) {
      char buf[64];
      std::snprintf(buf, sizeof(buf), "0x%04X:%02X", w.i, w.s);
      error = a.joint + " PDO config " + buf + ": " + e;
      return false;
    }
  }
  return true;
}

void VahiraSystemHardware::send_axis_rpdo(const Axis & a, uint16_t cw, int32_t v)
{
  const uint32_t uv = static_cast<uint32_t>(v);
  const uint8_t data[6] = {
    static_cast<uint8_t>(cw & 0xFF), static_cast<uint8_t>(cw >> 8),
    static_cast<uint8_t>(uv & 0xFF), static_cast<uint8_t>((uv >> 8) & 0xFF),
    static_cast<uint8_t>((uv >> 16) & 0xFF), static_cast<uint8_t>((uv >> 24) & 0xFF)};
  bus_.send(a.rpdo_cob(), data, 6);
}

void VahiraSystemHardware::process_frames()
{
  can_frame f{};
  int guard = 0;
  while (guard++ < 512 && master_->poll(f)) {
    const uint32_t id = f.can_id & CAN_SFF_MASK;
    for (auto & a : axes_) {
      if (id == a.tpdo_status_cob() && f.can_dlc >= 6) {
        a.statusword = le_u16(&f.data[0]);
        a.state = cia402::decode(a.statusword);
        const int32_t raw = le_i32(&f.data[2]);
        if (!a.have_position) {
          a.unwrapped_counts = raw;
          a.zero_counts = raw;
          a.have_position = true;
        } else {
          // int32 wrap-safe accumulation
          a.unwrapped_counts += static_cast<int32_t>(static_cast<uint32_t>(raw) -
            static_cast<uint32_t>(a.raw_position));
        }
        a.raw_position = raw;
        a.last_rx = SteadyClock::now();
      } else if (id == a.tpdo_velocity_cob() && f.can_dlc >= 4) {
        a.raw_velocity = le_i32(&f.data[0]);
        a.last_rx = SteadyClock::now();
      } else if (id == 0x080u + a.node_id && f.can_dlc == 8) {
        // EMCY: error code (2), error register (1), vendor (5)
        RCLCPP_ERROR(logger_, "EMCY node %u: code 0x%04X reg 0x%02X", a.node_id,
          le_u16(&f.data[0]), f.data[2]);
      }
    }
  }
}

void VahiraSystemHardware::cycle_outputs(bool enable)
{
  for (auto & a : axes_) {
    const uint16_t cw = cia402::next_controlword(a.state, enable, auto_fault_reset_, a.fault_reset_phase);
    int32_t target = 0;
    if (enable && a.state == cia402::State::OperationEnabled) {
      const double v = std::clamp(a.cmd_velocity, -max_wheel_velocity_, max_wheel_velocity_);
      target = units_.wheel_rad_s_to_drive(a.sign * (std::isfinite(v) ? v : 0.0));
    }
    send_axis_rpdo(a, cw, target);
  }
  master_->sync();

  const auto now = SteadyClock::now();
  if (now - last_heartbeat_ >= std::chrono::milliseconds(std::max<int>(heartbeat_timeout_ms_ / 4, 10))) {
    master_->heartbeat(host_node_id_);
    last_heartbeat_ = now;
  }
}

bool VahiraSystemHardware::all_enabled() const
{
  return std::all_of(axes_.begin(), axes_.end(),
           [](const Axis & a) {return a.state == cia402::State::OperationEnabled;});
}

CallbackReturn VahiraSystemHardware::on_activate(const rclcpp_lifecycle::State &)
{
  std::string err;
  std::set<uint8_t> nodes{axes_[0].node_id, axes_[1].node_id};

  for (uint8_t n : nodes) {
    master_->nmt(CanOpenMaster::NMT_PRE_OPERATIONAL, n);
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(50));

  for (uint8_t n : nodes) {
    configure_node(n, err);
  }

  for (const auto & a : axes_) {
    const uint16_t off = a.od_offset;
    if (!master_->sdo_write(a.node_id, cia402::OD_MODES_OF_OPERATION + off, 0,
        static_cast<uint8_t>(operation_mode_), 1, err))
    {
      RCLCPP_ERROR(logger_, "%s: set mode %d failed: %s", a.joint.c_str(), operation_mode_, err.c_str());
      return CallbackReturn::ERROR;
    }
    if (operation_mode_ == cia402::MODE_PROFILE_VELOCITY) {
      std::string e;
      if (!master_->sdo_write(a.node_id, cia402::OD_PROFILE_ACCELERATION + off, 0, profile_acceleration_, 4, e) ||
        !master_->sdo_write(a.node_id, cia402::OD_PROFILE_DECELERATION + off, 0, profile_acceleration_, 4, e))
      {
        RCLCPP_WARN(logger_, "%s: profile accel/decel not set: %s", a.joint.c_str(), e.c_str());
      }
    }
    std::string e;
    if (!master_->sdo_write(a.node_id, cia402::OD_QUICK_STOP_DECELERATION + off, 0, quick_stop_deceleration_, 4, e)) {
      RCLCPP_WARN(logger_, "%s: quick-stop decel not set: %s", a.joint.c_str(), e.c_str());
    }
    // 0x6007 = 3: quick stop when the CANopen connection (our heartbeat) is lost
    if (!master_->sdo_write(a.node_id, cia402::OD_ABORT_CONNECTION_OPTION + off, 0, 3, 2, e)) {
      RCLCPP_WARN(logger_, "%s: abort connection option 0x6007 not set: %s", a.joint.c_str(), e.c_str());
    }
    if (configure_pdo_ && !configure_axis_pdos(a, err)) {
      RCLCPP_ERROR(logger_, "%s", err.c_str());
      return CallbackReturn::ERROR;
    }
  }

  for (auto & a : axes_) {
    a.have_position = false;
    a.state = cia402::State::Unknown;
    a.last_logged_state = cia402::State::Unknown;
    a.cmd_velocity = 0.0;
    a.last_rx = SteadyClock::now();
  }
  for (uint8_t n : nodes) {
    master_->nmt(CanOpenMaster::NMT_START, n);
  }

  // Walk the CiA 402 state machine to OperationEnabled with zero velocity.
  const auto deadline = SteadyClock::now() + std::chrono::milliseconds(enable_timeout_ms_);
  while (SteadyClock::now() < deadline) {
    cycle_outputs(true);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    process_frames();
    if (all_enabled() && axes_[0].have_position && axes_[1].have_position) {
      break;
    }
  }
  if (!all_enabled()) {
    RCLCPP_ERROR(logger_, "Drives not enabled within %d ms: left=%s (sw 0x%04X), right=%s (sw 0x%04X). "
      "Check E-stop / STO / safety controller, DC bus and drive faults.", enable_timeout_ms_,
      cia402::to_string(axes_[0].state), axes_[0].statusword,
      cia402::to_string(axes_[1].state), axes_[1].statusword);
    cycle_outputs(false);
    return CallbackReturn::ERROR;
  }

  for (auto & a : axes_) {
    a.zero_counts = a.unwrapped_counts;
    a.pos = 0.0;
    a.vel = 0.0;
    a.last_logged_state = a.state;
  }
  active_ = true;
  RCLCPP_INFO(logger_, "Drives enabled (OperationEnabled)");
  return CallbackReturn::SUCCESS;
}

CallbackReturn VahiraSystemHardware::on_deactivate(const rclcpp_lifecycle::State &)
{
  active_ = false;
  if (master_) {
    for (auto & a : axes_) {a.cmd_velocity = 0.0;}
    for (int i = 0; i < 5; ++i) {          // a few cycles so the drives see zero + shutdown
      cycle_outputs(false);
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
      process_frames();
    }
    master_->nmt(CanOpenMaster::NMT_PRE_OPERATIONAL, 0);
  }
  RCLCPP_INFO(logger_, "Drives disabled");
  return CallbackReturn::SUCCESS;
}

CallbackReturn VahiraSystemHardware::on_shutdown(const rclcpp_lifecycle::State & s)
{
  if (active_) {on_deactivate(s);}
  return on_cleanup(s);
}

CallbackReturn VahiraSystemHardware::on_error(const rclcpp_lifecycle::State & s)
{
  RCLCPP_ERROR(logger_, "on_error: disabling drives");
  if (master_) {on_deactivate(s);}
  return CallbackReturn::SUCCESS;
}

// ---------------------------------------------------------------- interfaces

std::vector<hardware_interface::StateInterface> VahiraSystemHardware::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> s;
  for (auto & a : axes_) {
    s.emplace_back(a.joint, hardware_interface::HW_IF_POSITION, &a.pos);
    s.emplace_back(a.joint, hardware_interface::HW_IF_VELOCITY, &a.vel);
  }
  return s;
}

std::vector<hardware_interface::CommandInterface> VahiraSystemHardware::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> c;
  for (auto & a : axes_) {
    c.emplace_back(a.joint, hardware_interface::HW_IF_VELOCITY, &a.cmd_velocity);
  }
  return c;
}

// ---------------------------------------------------------------- loop

return_type VahiraSystemHardware::read(const rclcpp::Time &, const rclcpp::Duration &)
{
  if (!master_) {return return_type::ERROR;}
  process_frames();

  const auto now = SteadyClock::now();
  bool ok = true;
  for (auto & a : axes_) {
    a.pos = a.sign * units_.counts_to_wheel_rad(a.unwrapped_counts - a.zero_counts);
    a.vel = a.sign * units_.drive_to_wheel_rad_s(a.raw_velocity);

    if (active_ && a.state != a.last_logged_state) {
      RCLCPP_WARN(logger_, "%s: drive state %s -> %s (sw 0x%04X)", a.joint.c_str(),
        cia402::to_string(a.last_logged_state), cia402::to_string(a.state), a.statusword);
      a.last_logged_state = a.state;
    }
    if (active_ && now - a.last_rx > std::chrono::milliseconds(rx_timeout_ms_)) {
      RCLCPP_ERROR_THROTTLE(logger_, steady_ros_clock_, 1000,
        "%s: no TPDO from node %u for > %d ms", a.joint.c_str(), a.node_id, rx_timeout_ms_);
      ok = false;
    }
    if (active_ && a.state == cia402::State::Fault) {
      RCLCPP_ERROR_THROTTLE(logger_, steady_ros_clock_, 1000,
        "%s: drive FAULT (sw 0x%04X)%s", a.joint.c_str(), a.statusword,
        auto_fault_reset_ ? " - attempting reset" : " - set auto_fault_reset or reactivate");
    }
  }
  return ok ? return_type::OK : return_type::ERROR;
}

return_type VahiraSystemHardware::write(const rclcpp::Time &, const rclcpp::Duration &)
{
  if (!master_) {return return_type::ERROR;}
  cycle_outputs(active_);
  return return_type::OK;
}

}  // namespace vahira_hardware

PLUGINLIB_EXPORT_CLASS(vahira_hardware::VahiraSystemHardware, hardware_interface::SystemInterface)
