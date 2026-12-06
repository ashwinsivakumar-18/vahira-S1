// Copyright 2026 SS Automation
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <cstdint>
#include <string>

namespace vahira_hardware
{
namespace cia402
{

/// CiA 402 power state machine states (decoded from statusword 0x6041).
enum class State
{
  NotReadyToSwitchOn,
  SwitchOnDisabled,
  ReadyToSwitchOn,
  SwitchedOn,
  OperationEnabled,
  QuickStopActive,
  FaultReactionActive,
  Fault,
  Unknown,
};

State decode(uint16_t statusword);
const char * to_string(State s);

/// Controlword commands
constexpr uint16_t CW_SHUTDOWN = 0x0006;
constexpr uint16_t CW_SWITCH_ON = 0x0007;
constexpr uint16_t CW_ENABLE_OPERATION = 0x000F;
constexpr uint16_t CW_DISABLE_VOLTAGE = 0x0000;
constexpr uint16_t CW_FAULT_RESET = 0x0080;

/// Controlword that moves the drive one step toward `enable ? OperationEnabled : SwitchOnDisabled`.
/// Fault reset needs a rising edge on bit 7: pass allow_fault_reset and the function alternates
/// 0x0000 / 0x0080 via `fault_reset_phase`.
uint16_t next_controlword(State s, bool enable, bool allow_fault_reset, bool & fault_reset_phase);

/// Object dictionary indices (axis 0). Multi-axis drives add 0x800 per axis.
constexpr uint16_t OD_CONTROLWORD = 0x6040;
constexpr uint16_t OD_STATUSWORD = 0x6041;
constexpr uint16_t OD_MODES_OF_OPERATION = 0x6060;
constexpr uint16_t OD_POSITION_ACTUAL = 0x6064;
constexpr uint16_t OD_VELOCITY_ACTUAL = 0x606C;
constexpr uint16_t OD_PROFILE_ACCELERATION = 0x6083;
constexpr uint16_t OD_PROFILE_DECELERATION = 0x6084;
constexpr uint16_t OD_QUICK_STOP_DECELERATION = 0x6085;
constexpr uint16_t OD_TARGET_VELOCITY = 0x60FF;
constexpr uint16_t OD_ABORT_CONNECTION_OPTION = 0x6007;

constexpr int8_t MODE_PROFILE_VELOCITY = 3;
constexpr int8_t MODE_CYCLIC_SYNC_VELOCITY = 9;

}  // namespace cia402

/// Wheel <-> drive unit conversion.
struct UnitConversion
{
  enum class VelocityUnit {CountsPerSecond, Rpm};

  double counts_per_rev{4096.0};   ///< encoder counts per MOTOR revolution
  double gear_ratio{1.0};          ///< motor revs per wheel rev (hub motor = 1)
  VelocityUnit velocity_unit{VelocityUnit::CountsPerSecond};

  double counts_per_wheel_rad() const;
  int32_t wheel_rad_s_to_drive(double rad_s) const;
  double drive_to_wheel_rad_s(int32_t drive_velocity) const;
  double counts_to_wheel_rad(int64_t counts) const;
};

bool parse_velocity_unit(const std::string & s, UnitConversion::VelocityUnit & out);

}  // namespace vahira_hardware
