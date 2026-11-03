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

#include <chrono>
#include <thread>

#include "duatic_duadrive_sdk/exceptions.hpp"
#include "duatic_duadrive_sdk/v1/duadrive_base.hpp"
#include "duatic_duadrive_sdk/v1/detail/duadrive_mock.hpp"

using namespace duatic::duadrive_sdk;      // NOLINT(build/namespaces)
using namespace duatic::duadrive_sdk::v1;  // NOLINT(build/namespaces)

namespace
{

// Typical application code - only knows DuaDriveBase
bool bring_to_control_op(DuaDriveBase& drive)
{
  drive.set_fsm_goal_state(FSMState::ControlOp);
  return drive.wait_until_goal_state_reached(std::chrono::milliseconds{ 100 });
}

}  // namespace

TEST(DuaDriveMock, DefaultsAreSane)
{
  DuaDriveMock mock;
  EXPECT_FALSE(mock.has_reading());
  EXPECT_FALSE(mock.fsm_goal_state_reached());
  EXPECT_EQ(mock.get_fsm_goal_state(), FSMState::NA);
  EXPECT_EQ(mock.read_status_word().get_fsm_state(), FSMState::Configure);
  EXPECT_EQ(mock.sync_read_call_count(), 0);
  EXPECT_EQ(mock.sync_write_call_count(), 0);
}

TEST(DuaDriveMock, AccessWithoutReadingThrowsLikeDuaDriveReal)
{
  DuaDriveMock mock;
  EXPECT_THROW(mock.get_latest_reading(), DuaDriveAccessError);
  EXPECT_THROW(mock.get_current_fsm_state(), DuaDriveAccessError);
}

TEST(DuaDriveMock, SyncReadPublishesReading)
{
  DuaDriveMock mock(FSMState::Standby);
  mock.sync_read();
  mock.sync_read();
  mock.sync_write();
  EXPECT_EQ(mock.sync_read_call_count(), 2);
  EXPECT_EQ(mock.sync_write_call_count(), 1);
  ASSERT_TRUE(mock.has_reading());
  EXPECT_EQ(mock.get_current_fsm_state(), FSMState::Standby);
}

TEST(DuaDriveMock, GoalStateIsReachedOnNextSyncWrite)
{
  DuaDriveMock mock;
  mock.sync_read();
  mock.set_fsm_goal_state(FSMState::ControlOp);
  EXPECT_FALSE(mock.fsm_goal_state_reached());

  mock.sync_write();
  EXPECT_FALSE(mock.fsm_goal_state_reached());  // not visible before the next sync_read()
  mock.sync_read();
  EXPECT_TRUE(mock.fsm_goal_state_reached());
  EXPECT_EQ(mock.get_current_fsm_state(), FSMState::ControlOp);
}

TEST(DuaDriveMock, WorksWithCodeWrittenAgainstDuaDriveBase)
{
  DuaDriveMock mock;
  EXPECT_TRUE(bring_to_control_op(mock));
  EXPECT_EQ(mock.get_current_fsm_state(), FSMState::ControlOp);
}

TEST(DuaDriveMock, CommandIsMirroredIntoCommandedAndMeasuredValues)
{
  DuaDriveMock mock(FSMState::ControlOp);
  mock.sync_read();

  mock.stage_command(JointPositionVelocityTorqueCommand(1.5, 2.0f, 3.0f));
  mock.sync_write();
  mock.sync_read();
  const auto& reading = mock.get_latest_reading();
  ASSERT_TRUE(reading.joint_position_commanded.has_value());
  EXPECT_DOUBLE_EQ(*reading.joint_position_commanded, 1.5);
  EXPECT_NEAR(*reading.joint_velocity_commanded, 2.0, 1e-5);
  EXPECT_NEAR(*reading.joint_torque_commanded, 3.0, 1e-5);
  EXPECT_FALSE(reading.motor_velocity_commanded.has_value());
  EXPECT_DOUBLE_EQ(reading.joint_position, 1.5);
  EXPECT_NEAR(reading.joint_velocity, 2.0, 1e-5);
  EXPECT_NEAR(reading.joint_torque, 3.0, 1e-5);
  EXPECT_DOUBLE_EQ(reading.motor_velocity, 0.0);

  // Switching the command clears the setpoints of the previous one, measured joint values are kept
  mock.stage_command(MotorVelocityCommand(10.0f));
  mock.sync_write();
  mock.sync_read();
  EXPECT_FALSE(mock.get_latest_reading().joint_position_commanded.has_value());
  EXPECT_NEAR(*mock.get_latest_reading().motor_velocity_commanded, 10.0, 1e-4);
  EXPECT_NEAR(mock.get_latest_reading().motor_velocity, 10.0, 1e-4);
  EXPECT_DOUBLE_EQ(mock.get_latest_reading().joint_position, 1.5);
}

TEST(DuaDriveMock, JointVelocityIntegratesPosition)
{
  DuaDriveMock mock(FSMState::ControlOp);
  mock.sync_read();
  mock.stage_command(JointVelocityCommand(2.0f));
  mock.sync_write();
  std::this_thread::sleep_for(std::chrono::milliseconds{ 10 });
  mock.sync_write();
  mock.sync_read();

  EXPECT_NEAR(mock.get_latest_reading().joint_velocity, 2.0, 1e-5);
  EXPECT_GT(mock.get_latest_reading().joint_position, 0.0);
}

TEST(DuaDriveMock, FreezeKeepsMeasuredValues)
{
  DuaDriveMock mock(FSMState::ControlOp);
  mock.sync_read();
  mock.stage_command(JointPositionCommand(1.0));
  mock.sync_write();

  mock.stage_command(FreezeCommand());
  mock.sync_write();
  mock.sync_read();

  EXPECT_DOUBLE_EQ(mock.get_latest_reading().joint_position, 1.0);
  EXPECT_FALSE(mock.get_latest_reading().joint_position_commanded.has_value());
}

TEST(DuaDriveMock, ClearReadingResetsUntilNextSyncRead)
{
  DuaDriveMock mock;
  mock.sync_read();
  ASSERT_TRUE(mock.has_reading());

  mock.clear_reading();
  EXPECT_FALSE(mock.has_reading());

  mock.sync_read();
  EXPECT_TRUE(mock.has_reading());
}

TEST(DuaDriveMock, StagedCommandCanBeReadBack)
{
  DuaDriveMock mock;
  mock.stage_command(TimingBenchmarkCommand(42.0));
  EXPECT_DOUBLE_EQ(command_cast<TimingBenchmarkCommand>(mock.get_last_staged_command()).get_timestamp(), 42.0);
}

TEST(DuaDriveMock, ConfigurationInterfaceIsTheMock)
{
  DuaDriveMock mock;
  mock.configuration_interface().set_gearbox_ratio(9.0);
  DuaDriveBase& base = mock;
  EXPECT_DOUBLE_EQ(base.configuration_interface().read_gearbox_ratio(), 9.0);
}

TEST(DuaDriveMock, ShutdownBehaviorRoundTrips)
{
  DuaDriveMock mock;
  mock.configure_sdk_shutdown_behavior(SDKShutdownBehavior::None);
  EXPECT_EQ(mock.configured_shutdown_behavior(), SDKShutdownBehavior::None);
}

TEST(DuaDriveMock, InvalidGoalStateIsRejected)
{
  DuaDriveMock mock;
  EXPECT_THROW(mock.set_fsm_goal_state(FSMState::Error), FSMTransitionError);
  EXPECT_EQ(mock.get_fsm_goal_state(), FSMState::NA);
}

TEST(DuaDriveMock, SyncWriteBeforeFirstReadingDoesNothingLikeDuaDriveReal)
{
  DuaDriveMock mock(FSMState::Standby);
  mock.set_fsm_goal_state(FSMState::Configure);
  mock.sync_write();
  mock.sync_read();
  EXPECT_EQ(mock.get_current_fsm_state(), FSMState::Standby);
}

TEST(DuaDriveMock, StatesTheRealDriveWaitsInAreNotLeft)
{
  for (const auto state : { FSMState::Error, FSMState::Fatal }) {
    DuaDriveMock mock(state);
    mock.sync_read();
    mock.set_fsm_goal_state(FSMState::ControlOp);
    mock.sync_write();
    mock.sync_read();
    EXPECT_EQ(mock.get_current_fsm_state(), state);
  }
}
