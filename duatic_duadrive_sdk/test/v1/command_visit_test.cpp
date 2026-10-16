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

#include <type_traits>

#include "duatic_duadrive_sdk/exceptions.hpp"
#include "duatic_duadrive_sdk/v1/command.hpp"

using namespace duatic::duadrive_sdk;      // NOLINT(build/namespaces)
using namespace duatic::duadrive_sdk::v1;  // NOLINT(build/namespaces)

namespace
{
// Visits a type-erased copy of the command and checks that the original subtype comes back
template <typename T>
void expect_visits_as(const T& original, const ControlMode mode)
{
  const Command& erased = original;
  EXPECT_EQ(erased.get_control_mode(), mode);
  const bool same_type =
      visit_command(erased, [](const auto& typed) { return std::is_same_v<std::decay_t<decltype(typed)>, T>; });
  EXPECT_TRUE(same_type) << "mode " << static_cast<int>(mode);
}
}  // namespace

TEST(CommandVisit, EveryCommandTypeVisitsAsItself)
{
  expect_visits_as(DisableCommand{}, ControlMode::Disable);
  expect_visits_as(FreezeCommand{}, ControlMode::Freeze);
  expect_visits_as(CurrentModeCommand{}, ControlMode::Current);
  expect_visits_as(MotorPositionCommand{}, ControlMode::MotorPosition);
  expect_visits_as(MotorVelocityCommand{}, ControlMode::MotorVelocity);
  expect_visits_as(JointPositionCommand{}, ControlMode::JointPosition);
  expect_visits_as(JointVelocityCommand{}, ControlMode::JointVelocity);
  expect_visits_as(JointTorqueCommand{}, ControlMode::JointTorque);
  expect_visits_as(JointPositionTorqueCommand{}, ControlMode::JointPositionTorque);
  expect_visits_as(JointPositionVelocityCommand{}, ControlMode::JointPositionVelocity);
  expect_visits_as(JointPositionVelocityTorqueCommand{}, ControlMode::JointPositionVelocityTorque);
  expect_visits_as(JointPositionVelocityTorquePidGainsCommand{}, ControlMode::JointPositionVelocityTorquePidGains);
  expect_visits_as(TimingBenchmarkCommand{ 1.0 }, ControlMode::TimingBenchmark);
}

TEST(CommandVisit, VisitedCommandKeepsSiValues)
{
  const Command erased = JointPositionVelocityTorquePidGainsCommand(1.25, 2.0f, 3.0f, PidGains{ 4.0, 5.0, 6.0 });
  const auto typed = command_cast<JointPositionVelocityTorquePidGainsCommand>(erased);
  EXPECT_DOUBLE_EQ(typed.get_desired_joint_position(), 1.25);
  EXPECT_NEAR(typed.get_desired_joint_velocity(), 2.0, 1e-5);
  EXPECT_NEAR(typed.get_desired_joint_torque(), 3.0, 1e-5);
  EXPECT_EQ(typed.get_pid_gains(), (PidGains{ 4.0, 5.0, 6.0 }));

  const Command velocity = MotorVelocityCommand(12.0f);
  EXPECT_NEAR(command_cast<MotorVelocityCommand>(velocity).get_desired_motor_velocity(), 12.0, 1e-4);
}

TEST(CommandVisit, CommandCastToWrongTypeThrows)
{
  const Command erased = JointTorqueCommand(1.0f);
  EXPECT_THROW(command_cast<JointPositionCommand>(erased), DuaDriveAccessError);
  EXPECT_NO_THROW(command_cast<JointTorqueCommand>(erased));
}
