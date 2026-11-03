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

#pragma once

#include <optional>
#include <utility>

#include "duatic_duadrive_sdk/exceptions.hpp"
#include "duatic_duadrive_sdk/v1/duadrive_base.hpp"
#include "duatic_duadrive_sdk/v1/detail/duadrive_configuration_interface_mock.hpp"

namespace duatic::duadrive_sdk::v1
{
/**
 * @brief DuaDriveMock - minimal DuaDriveBase implementation without any hardware
 *
 * Intended for developing and testing application code without a drive. It is deliberately *not* a simulation of a
 * drive
 *  - like DuaDriveReal, sync_write() does nothing before the first sync_read().
 *  - sync_write() immediately makes the requested FSM goal state the current state if determine_control_word()
 *    yields a control word towards it - no intermediate states, no timing. States the real drive waits in (e.g.
 *    Error with goal ControlOp, Fatal) are kept.
 *  - sync_write() mirrors the staged command's setpoints into the *_commanded fields and into the matching measured
 *    fields of the reading, depending on the control mode (like the ros2control DuaDriveInterfaceMock):
 *    Freeze/Disable/TimingBenchmark leave the measured values unchanged, JointVelocity/MotorVelocity integrate the
 *    position from the velocity over the time since the previous sync_write(), all others copy the setpoints.
 *  - sync_read() publishes the mock's reading, so has_reading() becomes true after the first sync_read().
 *  - wait_until_goal_state_reached() performs one sync_read() + sync_write() + sync_read() and does not block.
 * The configuration is backed by a plain DuaDriveConfigurationInterfaceMock.
 */
class DuaDriveMock final : public DuaDriveBase
{
public:
  /**
   * @brief construct a mock without any hardware
   * @param initial_fsm_state - FSM state the mock reports until another goal state is requested
   */
  explicit DuaDriveMock(const FSMState initial_fsm_state = FSMState::Configure);
  ~DuaDriveMock() override = default;
  DuaDriveMock(const DuaDriveMock&) = delete;
  DuaDriveMock& operator=(const DuaDriveMock&) = delete;

  void sync_read() override;
  void sync_write() override;

  void stage_command(const Command& cmd) override
  {
    last_staged_command_ = cmd;
  }

  bool has_reading() const override
  {
    return latest_reading_.has_value();
  }

  const Reading& get_latest_reading() const override
  {
    if (!latest_reading_) {
      throw DuaDriveAccessError("No reading available yet - call sync_read() first");
    }
    return *latest_reading_;
  }

  void set_fsm_goal_state(const FSMState& goal_state) override
  {
    if (!is_valid_goal_state(goal_state)) {
      throw FSMTransitionError("Not a valid goal state: " + to_string(goal_state));
    }
    goal_fsm_state_ = goal_state;
  }

  FSMState get_fsm_goal_state() const override
  {
    return goal_fsm_state_;
  }

  FSMState get_current_fsm_state() const override
  {
    return get_latest_reading().status_word.get_fsm_state();
  }

  bool fsm_goal_state_reached() const override;
  bool wait_until_goal_state_reached(const std::chrono::milliseconds wait_time,
                                     const std::chrono::milliseconds check_interval = std::chrono::milliseconds{
                                         1 }) override;

  Statusword read_status_word() override
  {
    return Statusword(state_.status_word.get_raw(), Clock::now());
  }

  message_logger::Logger& get_logger() override
  {
    return logger_;
  }

  DuaDriveConfigurationInterfaceMock& configuration_interface() override
  {
    return configuration_interface_;
  }

  void configure_sdk_shutdown_behavior(const SDKShutdownBehavior behavior) override
  {
    shutdown_behavior_ = behavior;
  }

  // ---- mock only: injection / inspection ----

  /** @brief clear_reading - go back to the "no reading available" state until the next sync_read() */
  void clear_reading()
  {
    latest_reading_.reset();
  }

  /** @brief last command passed to stage_command() */
  const Command& get_last_staged_command() const
  {
    return last_staged_command_;
  }

  /** @brief value passed to configure_sdk_shutdown_behavior() - the mock has no shutdown to apply it to */
  SDKShutdownBehavior configured_shutdown_behavior() const
  {
    return shutdown_behavior_;
  }

  /** @brief number of sync_read() calls so far */
  int sync_read_call_count() const
  {
    return sync_read_calls_;
  }

  /** @brief number of sync_write() calls so far */
  int sync_write_call_count() const
  {
    return sync_write_calls_;
  }

private:
  message_logger::Logger logger_;
  DuaDriveConfigurationInterfaceMock configuration_interface_;
  // internal state of the mock, published to latest_reading_ on sync_read()
  Reading state_;
  std::optional<Reading> latest_reading_;
  FSMState goal_fsm_state_{ FSMState::NA };
  Command last_staged_command_{ DisableCommand{} };
  std::optional<TimeStamp> last_sync_write_time_;
  SDKShutdownBehavior shutdown_behavior_{ SDKShutdownBehavior::EngageBrakes };
  int sync_read_calls_{ 0 };
  int sync_write_calls_{ 0 };
};

}  // namespace duatic::duadrive_sdk::v1
