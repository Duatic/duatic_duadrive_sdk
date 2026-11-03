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

#include <array>

#include "duatic_duadrive_sdk/exceptions.hpp"
#include "duatic_duadrive_sdk/v1/statemachine.hpp"

using namespace duatic::duadrive_sdk;      // NOLINT(build/namespaces)
using namespace duatic::duadrive_sdk::v1;  // NOLINT(build/namespaces)

namespace
{
constexpr std::array all_states{
  FSMState::NA,        FSMState::ColdStart, FSMState::WarmStart,  FSMState::Configure,
  FSMState::Calibrate, FSMState::Standby,   FSMState::MotorOp,    FSMState::ControlOp,
  FSMState::Error,     FSMState::Fatal,     FSMState::MotorPreOp, FSMState::DeviceMissing
};
constexpr std::array goal_states{ FSMState::Configure, FSMState::Calibrate, FSMState::Standby,
                                  FSMState::MotorOp,   FSMState::ControlOp, FSMState::WarmStart };
constexpr std::array non_goal_states{ FSMState::ColdStart, FSMState::Error, FSMState::Fatal, FSMState::MotorPreOp,
                                      FSMState::DeviceMissing };
}  // namespace

TEST(StateMachine, EveryValidGoalIsResolvableFromEveryState)
{
  for (const auto current : all_states) {
    for (const auto goal : goal_states) {
      EXPECT_NO_THROW(determine_control_word(current, goal)) << current << " -> " << goal;
    }
  }
}

TEST(StateMachine, InvalidGoalThrows)
{
  for (const auto goal : non_goal_states) {
    EXPECT_FALSE(is_valid_goal_state(goal)) << goal;
    EXPECT_THROW(determine_control_word(FSMState::Standby, goal), FSMTransitionError) << goal;
  }
}

TEST(StateMachine, StandbyToMotorOpPassesThroughMotorPreOp)
{
  EXPECT_EQ(determine_control_word(FSMState::Standby, FSMState::MotorOp), ControlWord::StandbyToMotorPreop);
  EXPECT_EQ(determine_control_word(FSMState::MotorPreOp, FSMState::MotorOp), ControlWord::NA);
  EXPECT_EQ(determine_control_word(FSMState::MotorPreOp, FSMState::ControlOp), ControlWord::NA);
}

TEST(StateMachine, ErrorIsOnlyClearedByExplicitGoals)
{
  EXPECT_EQ(determine_control_word(FSMState::Error, FSMState::MotorOp), ControlWord::ClearErrorsToMotorOp);
  EXPECT_EQ(determine_control_word(FSMState::Error, FSMState::Standby), ControlWord::ClearErrorsToStandby);
  EXPECT_EQ(determine_control_word(FSMState::Error, FSMState::WarmStart), ControlWord::WarmReset);
  EXPECT_EQ(determine_control_word(FSMState::Error, FSMState::ControlOp), ControlWord::NA);
  EXPECT_EQ(determine_control_word(FSMState::Error, FSMState::Configure), ControlWord::NA);
  EXPECT_EQ(determine_control_word(FSMState::Error, FSMState::Calibrate), ControlWord::NA);
}

TEST(StateMachine, StatesWithoutControlWordWait)
{
  for (const auto current :
       { FSMState::NA, FSMState::ColdStart, FSMState::WarmStart, FSMState::Fatal, FSMState::DeviceMissing }) {
    for (const auto goal : goal_states) {
      EXPECT_EQ(determine_control_word(current, goal), ControlWord::NA) << current << " -> " << goal;
    }
  }
}
