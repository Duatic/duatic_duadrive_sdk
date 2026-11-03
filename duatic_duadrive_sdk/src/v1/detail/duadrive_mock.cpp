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

#include "duatic_duadrive_sdk/v1/detail/duadrive_mock.hpp"

namespace duatic::duadrive_sdk::v1
{
namespace
{
// Replaces the FSM state bits of the status word, keeping all other bits
Statusword with_fsm_state(const Statusword& status_word, const FSMState state, const TimeStamp& time)
{
  Statusword::Data data{};
  data.raw_ = status_word.get_raw();
  // Masking makes the 4-bit truncation explicit and provably in-range for -Wconversion.
  data.bits_.fsm_state_ = static_cast<uint32_t>(state) & 0x0FU;
  return Statusword(data.raw_, time);
}
}  // namespace

DuaDriveMock::DuaDriveMock(const FSMState initial_fsm_state)
  : logger_(message_logger::get_logger_with_default_sink("DuaDriveMock"))
  , state_(Clock::now(), with_fsm_state(Statusword(0, Clock::now()), initial_fsm_state, Clock::now()))
{
}

void DuaDriveMock::sync_read()
{
  ++sync_read_calls_;
  state_.time_stamp = Clock::now();
  latest_reading_ = state_;
}

void DuaDriveMock::sync_write()
{
  ++sync_write_calls_;
  // Like DuaDriveReal: nothing is written before the first reading
  if (!latest_reading_) {
    return;
  }
  const auto now = Clock::now();
  const double dt = last_sync_write_time_ ? std::chrono::duration<double>(now - *last_sync_write_time_).count() : 0.0;
  last_sync_write_time_ = now;

  // The goal is reached only if DuaDriveReal::sync_write() would send a control word towards it
  if (goal_fsm_state_ != FSMState::NA &&
      determine_control_word(latest_reading_->status_word.get_fsm_state(), goal_fsm_state_) != ControlWord::NA) {
    state_.status_word = with_fsm_state(state_.status_word, goal_fsm_state_, now);
  }

  state_.current_q_commanded.reset();
  state_.motor_velocity_commanded.reset();
  state_.joint_position_commanded.reset();
  state_.joint_velocity_commanded.reset();
  state_.joint_torque_commanded.reset();
  visit_command(last_staged_command_, [this](const auto& cmd) {
    if constexpr (requires { cmd.get_desired_q_current(); }) {
      state_.current_q_commanded = cmd.get_desired_q_current();
      state_.current_q = cmd.get_desired_q_current();
    }
    if constexpr (requires { cmd.get_desired_motor_velocity(); }) {
      state_.motor_velocity_commanded = cmd.get_desired_motor_velocity();
      state_.motor_velocity = cmd.get_desired_motor_velocity();
    }
    if constexpr (requires { cmd.get_desired_motor_position(); }) {
      state_.motor_position = cmd.get_desired_motor_position();
    }
    if constexpr (requires { cmd.get_desired_joint_position(); }) {
      state_.joint_position_commanded = cmd.get_desired_joint_position();
      state_.joint_position = cmd.get_desired_joint_position();
    }
    if constexpr (requires { cmd.get_desired_joint_velocity(); }) {
      state_.joint_velocity_commanded = cmd.get_desired_joint_velocity();
      state_.joint_velocity = cmd.get_desired_joint_velocity();
    }
    if constexpr (requires { cmd.get_desired_joint_torque(); }) {
      state_.joint_torque_commanded = cmd.get_desired_joint_torque();
      state_.joint_torque = cmd.get_desired_joint_torque();
    }
  });

  // Velocity modes: integrate the position from the velocity
  const auto mode = last_staged_command_.get_control_mode();
  if (mode == ControlMode::JointVelocity) {
    state_.joint_position += state_.joint_velocity * dt;
  } else if (mode == ControlMode::MotorVelocity) {
    state_.motor_position += state_.motor_velocity * dt;
  }
}

bool DuaDriveMock::fsm_goal_state_reached() const
{
  if (!latest_reading_) {
    return false;
  }
  return latest_reading_->status_word.get_fsm_state() == goal_fsm_state_;
}

bool DuaDriveMock::wait_until_goal_state_reached([[maybe_unused]] const std::chrono::milliseconds wait_time,
                                                 [[maybe_unused]] const std::chrono::milliseconds check_interval)
{
  sync_read();
  sync_write();
  sync_read();
  return fsm_goal_state_reached();
}

}  // namespace duatic::duadrive_sdk::v1
