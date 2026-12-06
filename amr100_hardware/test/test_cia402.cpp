// Copyright 2026 SS Automation
// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>

#include <cmath>

#include "amr100_hardware/cia402.hpp"

using amr100_hardware::UnitConversion;
namespace c = amr100_hardware::cia402;

TEST(Cia402, DecodeStatusword)
{
  EXPECT_EQ(c::decode(0x0000), c::State::NotReadyToSwitchOn);
  EXPECT_EQ(c::decode(0x0250), c::State::SwitchOnDisabled);
  EXPECT_EQ(c::decode(0x0231), c::State::ReadyToSwitchOn);
  EXPECT_EQ(c::decode(0x0233), c::State::SwitchedOn);
  EXPECT_EQ(c::decode(0x0237), c::State::OperationEnabled);
  EXPECT_EQ(c::decode(0x1637), c::State::OperationEnabled);   // vendor/high bits ignored
  EXPECT_EQ(c::decode(0x0217), c::State::QuickStopActive);
  EXPECT_EQ(c::decode(0x021F), c::State::FaultReactionActive);
  EXPECT_EQ(c::decode(0x0218), c::State::Fault);
}

TEST(Cia402, EnableSequence)
{
  bool phase = false;
  EXPECT_EQ(c::next_controlword(c::State::SwitchOnDisabled, true, false, phase), c::CW_SHUTDOWN);
  EXPECT_EQ(c::next_controlword(c::State::ReadyToSwitchOn, true, false, phase), c::CW_SWITCH_ON);
  EXPECT_EQ(c::next_controlword(c::State::SwitchedOn, true, false, phase), c::CW_ENABLE_OPERATION);
  EXPECT_EQ(c::next_controlword(c::State::OperationEnabled, true, false, phase), c::CW_ENABLE_OPERATION);
}

TEST(Cia402, DisableSequence)
{
  bool phase = false;
  EXPECT_EQ(c::next_controlword(c::State::OperationEnabled, false, false, phase), c::CW_SHUTDOWN);
  EXPECT_EQ(c::next_controlword(c::State::SwitchOnDisabled, false, false, phase), c::CW_DISABLE_VOLTAGE);
}

TEST(Cia402, FaultResetNeedsRisingEdgeAndPermission)
{
  bool phase = false;
  EXPECT_EQ(c::next_controlword(c::State::Fault, true, false, phase), c::CW_DISABLE_VOLTAGE);
  EXPECT_EQ(c::next_controlword(c::State::Fault, true, false, phase), c::CW_DISABLE_VOLTAGE);
  const uint16_t a = c::next_controlword(c::State::Fault, true, true, phase);
  const uint16_t b = c::next_controlword(c::State::Fault, true, true, phase);
  EXPECT_NE(a, b);
  EXPECT_TRUE(a == c::CW_FAULT_RESET || b == c::CW_FAULT_RESET);
}

TEST(Units, CountsPerSecondRoundTrip)
{
  UnitConversion u;
  u.counts_per_rev = 4096.0;
  u.gear_ratio = 1.0;
  // 1 wheel rev/s = 2*pi rad/s = 4096 counts/s
  EXPECT_EQ(u.wheel_rad_s_to_drive(2.0 * M_PI), 4096);
  EXPECT_NEAR(u.drive_to_wheel_rad_s(4096), 2.0 * M_PI, 1e-9);
  EXPECT_NEAR(u.counts_to_wheel_rad(2048), M_PI, 1e-9);
  EXPECT_EQ(u.wheel_rad_s_to_drive(std::nan("")), 0);
}

TEST(Units, RpmWithGear)
{
  UnitConversion u;
  u.velocity_unit = UnitConversion::VelocityUnit::Rpm;
  u.gear_ratio = 10.0;
  // 1 wheel rev/s -> 10 motor rev/s = 600 rpm
  EXPECT_EQ(u.wheel_rad_s_to_drive(2.0 * M_PI), 600);
  EXPECT_NEAR(u.drive_to_wheel_rad_s(600), 2.0 * M_PI, 1e-9);
}

TEST(Units, ParseVelocityUnit)
{
  UnitConversion::VelocityUnit v;
  EXPECT_TRUE(amr100_hardware::parse_velocity_unit("rpm", v));
  EXPECT_EQ(v, UnitConversion::VelocityUnit::Rpm);
  EXPECT_TRUE(amr100_hardware::parse_velocity_unit("counts_per_second", v));
  EXPECT_FALSE(amr100_hardware::parse_velocity_unit("furlongs", v));
}
