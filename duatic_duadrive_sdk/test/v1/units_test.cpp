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

#include "duatic_duadrive_sdk/v1/command.hpp"
#include "duatic_duadrive_sdk/v1/duadrive_configuration.hpp"
#include "duatic_duadrive_sdk/v1/pdo.hpp"
#include "duatic_duadrive_sdk/v1/timestamp.hpp"

using namespace duatic::duadrive_sdk::v1;  // NOLINT(build/namespaces)

// ---- Command getters return SI units ----

TEST(CommandUnits, GettersReturnWhatWasSet)
{
  EXPECT_NEAR(MotorVelocityCommand(2.0f).get_desired_motor_velocity(), 2.0, 1e-5);
  EXPECT_NEAR(JointVelocityCommand(1.5f).get_desired_joint_velocity(), 1.5, 1e-5);
  EXPECT_NEAR(JointTorqueCommand(3.0f).get_desired_joint_torque(), 3.0, 1e-5);
  EXPECT_NEAR(CurrentModeCommand(4.0f).get_desired_q_current(), 4.0, 1e-5);
  EXPECT_NEAR(JointPositionCommand(123.456).get_desired_joint_position(), 123.456, 1e-12);
  EXPECT_NEAR(MotorPositionCommand(-7.5).get_desired_motor_position(), -7.5, 1e-12);

  const JointPositionVelocityTorquePidGainsCommand pid_cmd(1.0, 2.0f, 3.0f, PidGains{ 10.0, 20.0, 30.0 });
  EXPECT_NEAR(pid_cmd.get_desired_joint_position(), 1.0, 1e-12);
  EXPECT_NEAR(pid_cmd.get_desired_joint_velocity(), 2.0, 1e-5);
  EXPECT_NEAR(pid_cmd.get_desired_joint_torque(), 3.0, 1e-5);
  EXPECT_EQ(pid_cmd.get_pid_gains(), (PidGains{ 10.0, 20.0, 30.0 }));
}

// ---- Reading: commanded feedback is converted to SI ----

TEST(ReadingUnits, CommandedVelocitiesAreConvertedFromWireUnits)
{
  using namespace pdo_conversion_factors;  // NOLINT(build/namespaces)
  TxPdoC pdo{};
  pdo.statusword = 5;  // Standby
  pdo.desired_motor_velocity = static_cast<float>(2.0 * motor_velocity_scaling);
  pdo.desired_joint_velocity = static_cast<float>(0.5 * joint_velocity_scaling);
  pdo.measured_motor_velocity = pdo.desired_motor_velocity;
  pdo.desired_joint_position = 1.25;
  pdo.desired_joint_torque = 4.0f;

  std::optional<TimeStamp> epoch;
  const auto reading = reading_from_pdo(pdo, Clock::now(), epoch);
  ASSERT_TRUE(reading.motor_velocity_commanded.has_value());
  EXPECT_NEAR(*reading.motor_velocity_commanded, 2.0, 1e-5);
  EXPECT_NEAR(*reading.motor_velocity_commanded, reading.motor_velocity, 1e-9);
  EXPECT_NEAR(*reading.joint_velocity_commanded, 0.5, 1e-5);
  EXPECT_NEAR(*reading.joint_position_commanded, 1.25, 1e-12);
  EXPECT_NEAR(*reading.joint_torque_commanded, 4.0, 1e-6);
}

// ---- Drive time stamp translation ----

TEST(DriveTimeStamp, ZeroTicksDoNotLatchTheEpoch)
{
  std::optional<TimeStamp> epoch;
  const auto t0 = Clock::now();
  EXPECT_FALSE(translate_drive_time_stamp(0, t0, epoch).has_value());
  EXPECT_FALSE(epoch.has_value());

  const auto t1 = t0 + std::chrono::milliseconds(5);
  const auto ts1 = translate_drive_time_stamp(1000, t1, epoch);
  ASSERT_TRUE(ts1.has_value());
  ASSERT_TRUE(epoch.has_value());
  EXPECT_EQ(*ts1, t1);

  // 25000 ticks later (= 1ms at 40ns per tick)
  const auto ts2 = translate_drive_time_stamp(26000, t1 + std::chrono::milliseconds(3), epoch);
  ASSERT_TRUE(ts2.has_value());
  EXPECT_EQ(*ts2 - *ts1, std::chrono::milliseconds(1));
}

TEST(DriveTimeStamp, ZeroTimestampPdoHasNoDriveTimeStamp)
{
  std::optional<TimeStamp> epoch;
  const auto reading = reading_from_pdo(TxPdoE{}, Clock::now(), epoch);
  EXPECT_FALSE(reading.drive_time_stamp.has_value());
  EXPECT_FALSE(epoch.has_value());
}

// ---- Configuration defaults ----

TEST(ConfigurationDefaults, DefaultConstructedConfigurationIsWellDefined)
{
  const DuaDriveConfiguration a;
  const DuaDriveConfiguration b;
  EXPECT_EQ(a, b);
  EXPECT_DOUBLE_EQ(a.maximum_current, 0.0);
  EXPECT_EQ(a.direction, Direction::NA);
}
