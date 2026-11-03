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

#include "duatic_duadrive_sdk/exceptions.hpp"
#include "duatic_duadrive_sdk/v1/duadrive_configuration.hpp"
#include "duatic_duadrive_sdk/v1/detail/duadrive_configuration_interface_mock.hpp"

using namespace duatic::duadrive_sdk;      // NOLINT(build/namespaces)
using namespace duatic::duadrive_sdk::v1;  // NOLINT(build/namespaces)

TEST(DuaDriveConfigurationInterfaceMock, DefaultsAreSane)
{
  DuaDriveConfigurationInterfaceMock mock;
  EXPECT_DOUBLE_EQ(mock.read_gearbox_ratio(), 1.0);
  EXPECT_EQ(mock.read_current_brake_state(), BrakeState::Holding);
  EXPECT_TRUE(mock.write_configuration_to_flash());
}

TEST(DuaDriveConfigurationInterfaceMock, ConfigurationBackedFieldsRoundTrip)
{
  DuaDriveConfigurationInterfaceMock mock;

  mock.write_maximum_current(12.5);
  EXPECT_DOUBLE_EQ(mock.read_maximum_current(), 12.5);

  mock.write_direction(Direction::CCW);
  EXPECT_EQ(mock.read_direction(), Direction::CCW);

  const JointLimits limits{ -2.0, 2.0 };
  mock.write_soft_position_limits(limits);
  EXPECT_EQ(mock.read_soft_position_limits(), limits);

  mock.write_fan_mode(FanMode::Manual);
  EXPECT_EQ(mock.read_fan_mode(), FanMode::Manual);

  mock.write_fan_auto_range(10.0F, 50.0F);
  const auto [lower, upper] = mock.read_fan_auto_range();
  EXPECT_FLOAT_EQ(lower, 10.0F);
  EXPECT_FLOAT_EQ(upper, 50.0F);

  mock.write_drive_name("test_drive");
  EXPECT_EQ(mock.read_drive_name(), "test_drive");
}

TEST(DuaDriveConfigurationInterfaceMock, WriteDirectionRejectsNaLikeTheRealInterface)
{
  DuaDriveConfigurationInterfaceMock mock;
  EXPECT_THROW(mock.write_direction(Direction::NA), DuaDriveConfigurationError);
}

TEST(DuaDriveConfigurationInterfaceMock, SentinelFieldsRoundTrip)
{
  DuaDriveConfigurationInterfaceMock mock;

  mock.set_drive_model("DuaDrive-X");
  EXPECT_EQ(mock.read_drive_model(), "DuaDrive-X");

  mock.set_firmware_version(Version(1, 2, 3));
  EXPECT_EQ(mock.read_firmware_version(), Version(1, 2, 3));

  BoardHardwareIdentification hw_id;
  hw_id.id_logic_board = "logic";
  hw_id.id_power_board = "power";
  hw_id.id_connector_board = "connector";
  mock.set_hardware_identification(hw_id);
  const auto read_back = mock.read_hardware_identification();
  EXPECT_EQ(read_back.id_logic_board, "logic");
  EXPECT_EQ(read_back.id_power_board, "power");
  EXPECT_EQ(read_back.id_connector_board, "connector");
}

TEST(DuaDriveConfigurationInterfaceMock, TargetBrakeStateUpdatesCurrentStateAndCountsCalls)
{
  DuaDriveConfigurationInterfaceMock mock;
  EXPECT_EQ(mock.write_target_brake_state_call_count(), 0);

  mock.write_target_brake_state(BrakeState::Excited);

  EXPECT_EQ(mock.read_current_brake_state(), BrakeState::Excited);
  EXPECT_EQ(mock.write_target_brake_state_call_count(), 1);
}

TEST(DuaDriveConfigurationInterfaceMock, ControlGainsRoundTripForSupportedMode)
{
  DuaDriveConfigurationInterfaceMock mock;
  const PidGains gains{ 1.0, 2.0, 3.0 };

  mock.write_control_gains(ControlMode::JointPosition, gains);

  EXPECT_EQ(mock.read_control_gains(ControlMode::JointPosition), gains);
}

TEST(DuaDriveConfigurationInterfaceMock, ControlGainsDefaultToZeroWhenNeverWritten)
{
  DuaDriveConfigurationInterfaceMock mock;
  EXPECT_EQ(mock.read_control_gains(ControlMode::JointVelocity), (PidGains{}));
}

TEST(DuaDriveConfigurationInterfaceMock, ControlGainsThrowForUnsupportedMode)
{
  DuaDriveConfigurationInterfaceMock mock;
  // Matches DuaDriveConfigurationInterface: ControlMode::Disable has no gains entry.
  EXPECT_THROW(mock.read_control_gains(ControlMode::Disable), DuaDriveAccessError);
  EXPECT_THROW(mock.write_control_gains(ControlMode::Disable, PidGains{}), DuaDriveAccessError);
}

TEST(DuaDriveConfigurationInterfaceMock, MotorJointFilterParametersRoundTrip)
{
  DuaDriveConfigurationInterfaceMock mock;
  const EncoderAlphaFilterParameters params{ .motor_encoder_position_alpha = 0.1,
                                             .joint_encoder_position_alpha = 0.2,
                                             .joint_encoder_velocity_alpha = 0.3,
                                             .motor_encoder_velocity_alpha = 0.4 };

  mock.write_motor_joint_filter_parameters(params);

  const auto result = mock.read_motor_joint_filter_parameters();
  ASSERT_TRUE(std::holds_alternative<EncoderAlphaFilterParameters>(result));
  const auto& decoded = std::get<EncoderAlphaFilterParameters>(result);
  EXPECT_DOUBLE_EQ(decoded.motor_encoder_position_alpha, 0.1);
  EXPECT_DOUBLE_EQ(decoded.joint_encoder_position_alpha, 0.2);
  EXPECT_DOUBLE_EQ(decoded.joint_encoder_velocity_alpha, 0.3);
  EXPECT_DOUBLE_EQ(decoded.motor_encoder_velocity_alpha, 0.4);
}

TEST(DuaDriveConfigurationInterfaceMock, ReadConfigurationFromDriveRoundTripsThroughTheMock)
{
  DuaDriveConfigurationInterfaceMock mock;

  DuaDriveConfiguration configuration{};
  configuration.drive_name = "test_drive";
  configuration.maximum_current = 10.0;
  configuration.maximum_freeze_current = 5.0;
  configuration.maximum_joint_torque = 20.0;
  configuration.maximum_current_integrator = 1.0;
  configuration.maximum_torque_integrator = 2.0;
  configuration.maximum_motor_velocity = 100.0;
  configuration.direction = Direction::CW;
  configuration.soft_position_limits = JointLimits{ -1.0, 1.0 };
  configuration.hard_position_limits = JointLimits{ -2.0, 2.0 };
  configuration.error_state_behavior = ErrorStateBehavior::Freeze;
  configuration.control_gains[ControlMode::JointPosition] = PidGains{ 1.0, 2.0, 3.0 };
  configuration.fan_mode = FanMode::Auto;
  configuration.fan_manual_intensity = 50;
  configuration.fan_auto_range_lower_temperature = 20.0F;
  configuration.fan_auto_range_upper_temperature = 60.0F;
  configuration.motor_joint_filter_parameters = DisableFilterParameters{};
  configuration.joint_velocity_for_acceleration_filter_parameters = LowPassFilterParameters{ 0.5 };
  configuration.joint_acceleration_filter_parameters = LowPassFilterParameters{ 0.8 };

  write_configuration_to_drive(mock, configuration);
  const auto read_back = read_configuration_from_drive(mock);

  // write_configuration_to_drive only writes gains for the modes present in `configuration`,
  // but read_configuration_from_drive reads every mode in control_mode_to_index - so compare
  // field-by-field rather than via DuaDriveConfiguration::operator==(), which would also compare
  // the (here, default-zero) gains for every other mode.
  EXPECT_EQ(read_back.drive_name, configuration.drive_name);
  EXPECT_DOUBLE_EQ(read_back.maximum_current, configuration.maximum_current);
  EXPECT_EQ(read_back.direction, configuration.direction);
  EXPECT_EQ(read_back.soft_position_limits, configuration.soft_position_limits);
  EXPECT_EQ(read_back.hard_position_limits, configuration.hard_position_limits);
  EXPECT_EQ(read_back.error_state_behavior, configuration.error_state_behavior);
  EXPECT_EQ(read_back.control_gains.at(ControlMode::JointPosition),
            configuration.control_gains.at(ControlMode::JointPosition));
  EXPECT_EQ(read_back.fan_mode, configuration.fan_mode);
  EXPECT_EQ(read_back.fan_manual_intensity, configuration.fan_manual_intensity);
}

TEST(DuaDriveConfigurationInterfaceMock, WriteConfigurationWithoutDirectionLeavesTheDriveUntouched)
{
  DuaDriveConfigurationInterfaceMock mock;
  mock.write_drive_name("original");

  auto configuration = read_configuration_from_drive(mock);
  ASSERT_EQ(configuration.direction, Direction::NA);
  configuration.drive_name = "changed";

  EXPECT_THROW(write_configuration_to_drive(mock, configuration), DuaDriveConfigurationError);
  EXPECT_EQ(mock.read_drive_name(), "original");
}
