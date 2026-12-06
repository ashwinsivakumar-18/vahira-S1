// Copyright 2026 SS Automation
// SPDX-License-Identifier: Apache-2.0
#include "amr100_hardware/cia402.hpp"

#include <cmath>
#include <limits>

namespace amr100_hardware
{
namespace cia402
{

State decode(uint16_t sw)
{
  if ((sw & 0x004F) == 0x0000) {return State::NotReadyToSwitchOn;}
  if ((sw & 0x004F) == 0x0040) {return State::SwitchOnDisabled;}
  if ((sw & 0x006F) == 0x0021) {return State::ReadyToSwitchOn;}
  if ((sw & 0x006F) == 0x0023) {return State::SwitchedOn;}
  if ((sw & 0x006F) == 0x0027) {return State::OperationEnabled;}
  if ((sw & 0x006F) == 0x0007) {return State::QuickStopActive;}
  if ((sw & 0x004F) == 0x000F) {return State::FaultReactionActive;}
  if ((sw & 0x004F) == 0x0008) {return State::Fault;}
  return State::Unknown;
}

const char * to_string(State s)
{
  switch (s) {
    case State::NotReadyToSwitchOn: return "NotReadyToSwitchOn";
    case State::SwitchOnDisabled: return "SwitchOnDisabled";
    case State::ReadyToSwitchOn: return "ReadyToSwitchOn";
    case State::SwitchedOn: return "SwitchedOn";
    case State::OperationEnabled: return "OperationEnabled";
    case State::QuickStopActive: return "QuickStopActive";
    case State::FaultReactionActive: return "FaultReactionActive";
    case State::Fault: return "Fault";
    default: return "Unknown";
  }
}

uint16_t next_controlword(State s, bool enable, bool allow_fault_reset, bool & fault_reset_phase)
{
  if (s == State::Fault) {
    if (!allow_fault_reset) {
      fault_reset_phase = false;
      return CW_DISABLE_VOLTAGE;
    }
    fault_reset_phase = !fault_reset_phase;          // 0x00 -> 0x80 rising edge
    return fault_reset_phase ? CW_FAULT_RESET : CW_DISABLE_VOLTAGE;
  }
  fault_reset_phase = false;

  if (!enable) {
    switch (s) {
      case State::OperationEnabled:
      case State::SwitchedOn:
      case State::ReadyToSwitchOn:
        return CW_SHUTDOWN;                           // -> ReadyToSwitchOn (power stage off)
      default:
        return CW_DISABLE_VOLTAGE;
    }
  }

  switch (s) {
    case State::SwitchOnDisabled: return CW_SHUTDOWN;
    case State::ReadyToSwitchOn: return CW_SWITCH_ON;
    case State::SwitchedOn: return CW_ENABLE_OPERATION;
    case State::OperationEnabled: return CW_ENABLE_OPERATION;
    case State::QuickStopActive: return CW_DISABLE_VOLTAGE;   // leave quick stop -> SwitchOnDisabled
    default: return CW_DISABLE_VOLTAGE;                       // not ready / fault reaction: wait
  }
}

}  // namespace cia402

double UnitConversion::counts_per_wheel_rad() const
{
  return counts_per_rev * gear_ratio / (2.0 * M_PI);
}

static int32_t saturate_i32(double v)
{
  if (std::isnan(v)) {return 0;}
  constexpr double hi = static_cast<double>(std::numeric_limits<int32_t>::max());
  constexpr double lo = static_cast<double>(std::numeric_limits<int32_t>::min());
  if (v >= hi) {return std::numeric_limits<int32_t>::max();}
  if (v <= lo) {return std::numeric_limits<int32_t>::min();}
  return static_cast<int32_t>(std::lround(v));
}

int32_t UnitConversion::wheel_rad_s_to_drive(double rad_s) const
{
  if (velocity_unit == VelocityUnit::Rpm) {
    return saturate_i32(rad_s * gear_ratio * 60.0 / (2.0 * M_PI));
  }
  return saturate_i32(rad_s * counts_per_wheel_rad());
}

double UnitConversion::drive_to_wheel_rad_s(int32_t v) const
{
  if (velocity_unit == VelocityUnit::Rpm) {
    return static_cast<double>(v) * 2.0 * M_PI / (60.0 * gear_ratio);
  }
  return static_cast<double>(v) / counts_per_wheel_rad();
}

double UnitConversion::counts_to_wheel_rad(int64_t counts) const
{
  return static_cast<double>(counts) / counts_per_wheel_rad();
}

bool parse_velocity_unit(const std::string & s, UnitConversion::VelocityUnit & out)
{
  if (s == "counts_per_second" || s == "cps") {
    out = UnitConversion::VelocityUnit::CountsPerSecond;
    return true;
  }
  if (s == "rpm") {
    out = UnitConversion::VelocityUnit::Rpm;
    return true;
  }
  return false;
}

}  // namespace amr100_hardware
