/*
 * Copyright 2026 Duatic AG
 *
 * Redistribution and use in source and binary forms, with or without modification, are permitted provided that the
 * following conditions are met:
 *
 * 1. Redistributions of source code must retain the above copyright notice, this list of conditions and the following
 * disclaimer.
 *
 * 2. Redistributions in binary form must reproduce the above copyright notice, this list of conditions and the
 * following disclaimer in the documentation and/or other materials provided with the distribution.
 *
 * 3. Neither the name of the copyright holder nor the names of its contributors may be used to endorse or promote
 * products derived from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES,
 * INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 * SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
 * WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#include <gtest/gtest.h>

#include "duatic_duadrive_sdk/v1/duadrive_configuration.hpp"

using namespace duatic::duadrive_sdk::v1;  // NOLINT(build/namespaces)

namespace
{

DuaDriveConfiguration make_configuration()
{
  DuaDriveConfiguration config{};
  config.drive_name = "test_drive";
  config.maximum_current = 10.0;
  config.maximum_freeze_current = 5.0;
  config.maximum_joint_torque = 20.0;
  config.maximum_current_integrator = 1.0;
  config.maximum_torque_integrator = 2.0;
  config.maximum_motor_velocity = 100.0;
  config.direction = Direction::CW;
  config.soft_position_limits = JointLimits{ -1.0, 1.0 };
  config.hard_position_limits = JointLimits{ -2.0, 2.0 };
  config.error_state_behavior = ErrorStateBehavior::Freeze;
  config.control_gains[ControlMode::JointPosition] = PidGains{ 1.0, 2.0, 3.0 };
  config.control_gains[ControlMode::JointVelocity] = PidGains{ 4.0, 5.0, 6.0 };
  config.fan_mode = FanMode::Auto;
  config.fan_manual_intensity = 50;
  config.fan_auto_range_lower_temperature = 20.0F;
  config.fan_auto_range_upper_temperature = 60.0F;
  config.motor_joint_filter_parameters = EncoderAlphaFilterParameters{ 0.1, 0.2, 0.3, 0.4 };
  config.joint_velocity_for_acceleration_filter_parameters = KalmanFilterParameters{ 0.5, 0.6, 0.7 };
  config.joint_acceleration_filter_parameters = LowPassFilterParameters{ 0.8 };
  return config;
}

}  // namespace

// ---- JointLimits ----

TEST(JointLimitsComparison, EqualValuesCompareEqual)
{
  const JointLimits a{ -1.0, 1.0 };
  const JointLimits b{ -1.0, 1.0 };
  EXPECT_EQ(a, b);
}

TEST(JointLimitsComparison, TinyPerturbationIsStillEqual)
{
  const JointLimits a{ -1.0, 1.0 };
  const JointLimits b{ -1.0 + 1e-9, 1.0 - 1e-9 };
  EXPECT_EQ(a, b);
}

TEST(JointLimitsComparison, LargePerturbationIsNotEqual)
{
  const JointLimits a{ -1.0, 1.0 };
  const JointLimits b{ -1.1, 1.0 };
  EXPECT_NE(a, b);
}

// ---- PidGains ----

TEST(PidGainsComparison, EqualValuesCompareEqual)
{
  const PidGains a{ 1.0, 2.0, 3.0 };
  const PidGains b{ 1.0, 2.0, 3.0 };
  EXPECT_EQ(a, b);
}

TEST(PidGainsComparison, TinyPerturbationIsStillEqual)
{
  const PidGains a{ 1.0, 2.0, 3.0 };
  const PidGains b{ 1.0, 2.0 + 1e-9, 3.0 };
  EXPECT_EQ(a, b);
}

TEST(PidGainsComparison, LargePerturbationIsNotEqual)
{
  const PidGains a{ 1.0, 2.0, 3.0 };
  const PidGains b{ 1.0, 2.5, 3.0 };
  EXPECT_NE(a, b);
}

// ---- DuaDriveConfiguration::operator== / operator!= ----

TEST(DuaDriveConfigurationComparison, IdenticalConfigurationsAreEqual)
{
  const auto a = make_configuration();
  const auto b = make_configuration();
  EXPECT_EQ(a, b);
  EXPECT_FALSE(a != b);
}

TEST(DuaDriveConfigurationComparison, TinyFloatingPointPerturbationIsStillEqual)
{
  auto a = make_configuration();
  auto b = make_configuration();
  b.maximum_current += 1e-9;
  b.soft_position_limits.upper += 1e-9;
  b.control_gains[ControlMode::JointPosition].p += 1e-9;
  b.joint_acceleration_filter_parameters = LowPassFilterParameters{ 0.8 + 1e-9 };
  EXPECT_EQ(a, b);
}

TEST(DuaDriveConfigurationComparison, DifferingDriveNameIsNotEqual)
{
  auto a = make_configuration();
  auto b = make_configuration();
  b.drive_name = "other_drive";
  EXPECT_NE(a, b);
}

TEST(DuaDriveConfigurationComparison, DifferingJointLimitsIsNotEqual)
{
  auto a = make_configuration();
  auto b = make_configuration();
  b.soft_position_limits.upper = 1.5;
  EXPECT_NE(a, b);
}

TEST(DuaDriveConfigurationComparison, DifferingControlGainsValueIsNotEqual)
{
  auto a = make_configuration();
  auto b = make_configuration();
  b.control_gains[ControlMode::JointPosition].p = 999.0;
  EXPECT_NE(a, b);
}

TEST(DuaDriveConfigurationComparison, ControlGainsKeyRemovedIsNotEqual)
{
  auto a = make_configuration();
  auto b = make_configuration();
  b.control_gains.erase(ControlMode::JointVelocity);
  EXPECT_NE(a, b);
}

TEST(DuaDriveConfigurationComparison, DifferingFilterParametersValueIsNotEqual)
{
  auto a = make_configuration();
  auto b = make_configuration();
  b.joint_acceleration_filter_parameters = LowPassFilterParameters{ 0.9 };
  EXPECT_NE(a, b);
}

TEST(DuaDriveConfigurationComparison, DifferingFilterParametersAlternativeIsNotEqual)
{
  auto a = make_configuration();
  auto b = make_configuration();
  b.joint_acceleration_filter_parameters = DisableFilterParameters{};
  EXPECT_NE(a, b);
}
