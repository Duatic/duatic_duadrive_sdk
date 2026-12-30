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

#include <chrono>

#include <duatic_message_logger/log.hpp>

#include "duatic_duadrive_sdk/v1/command.hpp"
#include "duatic_duadrive_sdk/v1/configuration_types.hpp"
#include "duatic_duadrive_sdk/v1/duadrive_configuration_interface_base.hpp"
#include "duatic_duadrive_sdk/v1/reading.hpp"
#include "duatic_duadrive_sdk/v1/statemachine.hpp"
#include "duatic_duadrive_sdk/v1/statusword.hpp"

namespace duatic::duadrive_sdk::v1
{
/**
 * @brief DuaDriveBase - abstract DuaDrive, the type application code should be written against
 *
 * Implementations:
 *  - DuaDriveReal: a real drive on an EtherCAT bus
 *  - DuaDriveMock: a minimal mock shipped with the SDK (see its documentation - it is not a drive model)
 *  - external implementations, e.g. a simulation
 * The concrete implementation is selected where the drive is constructed; everything else only uses DuaDriveBase.
 * Implementations other than DuaDriveReal decode staged commands via visit_command() / command_cast().
 * @note DuaDriveReal::get_ethercat_device()/get_ethercat_device_info() are real-hardware-only escape hatches and
 * deliberately not part of this class.
 * @note wait_until_goal_state_reached()'s default argument is bound by the *static* type at the call site (a general
 * C++ virtual-function caveat) - keep the default of every override identical.
 */
class DuaDriveBase
{
public:
  virtual ~DuaDriveBase() = default;

  /**
   * @brief sync_read - perform a single read which updates the internal state with the latest reading from the line
   */
  virtual void sync_read() = 0;
  /**
   * @brief sync_write - perform a single write which brings the latest internal state to the line
   */
  virtual void sync_write() = 0;
  /**
   * @brief stage_command - stage a new motor command, this is then the next active command which will be transferred
   * @param cmd - the command to stage, one of the Command subtypes
   * @note takes effect with the next sync_write() and stays active until another command is staged
   */
  virtual void stage_command(const Command& cmd) = 0;
  /**
   * @brief check if the drive has a reading available
   * This should almost always be the case but when 'sync_read' has never been called so far (or the bus has been shut
   * down in the meantime)
   * @return true if a reading is available
   */
  virtual bool has_reading() const = 0;
  /**
   * @brief obtain the latest received reading from the drive
   * @return the latest reading
   * @throws DuaDriveAccessError if no reading is available yet (see has_reading())
   */
  virtual const Reading& get_latest_reading() const = 0;
  /**
   * @brief set_fsm_goal_state - request the drive statemachine to perform a transition into the desired state
   * @param goal_state - the desired state
   * @throws FSMTransitionError if \a goal_state is not a valid goal state (see is_valid_goal_state())
   * @note a drive in Error only leaves it for the goals MotorOp, Standby and WarmStart; other goals wait
   */
  virtual void set_fsm_goal_state(const FSMState& goal_state) = 0;
  /**
   * @brief get_fsm_goal_state - get the currently staged desired fsm goal state
   * @return the staged goal state, FSMState::NA if none has been requested yet
   */
  virtual FSMState get_fsm_goal_state() const = 0;
  /**
   * @brief get_current_fsm_state - get the currently active fsm state
   * @return the fsm state of the latest reading
   * @throws DuaDriveAccessError if no reading is available yet (see has_reading())
   */
  virtual FSMState get_current_fsm_state() const = 0;
  /**
   * @brief fsm_goal_state_reached - check if the requested goal state has been reached
   * @return true if the goal state has been reached, false otherwise or if no reading is available yet
   */
  virtual bool fsm_goal_state_reached() const = 0;
  /**
   * @brief wait_until_goal_state_reached - wait until the last staged goal state has been reached
   * @param wait_time - time to wait until we return false
   * @param check_interval - interval at which check for a goal state update
   * @return true if the goal state has been reached, false if it has not been reached within \a wait_time
   * @note on a real drive this requires the bus to be spun by a separate thread (e.g. a SingleBusExecutor)
   */
  virtual bool wait_until_goal_state_reached(const std::chrono::milliseconds wait_time,
                                             const std::chrono::milliseconds check_interval = std::chrono::milliseconds{
                                                 1 }) = 0;
  /**
   * @brief read_status_word - read the current status word via SDO access mechanism
   * @return the current status word
   * @note this is a blocking function
   * @note this does not update the status word stored in the latest reading
   */
  virtual Statusword read_status_word() = 0;
  /**
   * @brief get_logger - obtain the internally used logger for this drive instance
   * @return the logger
   */
  virtual message_logger::Logger& get_logger() = 0;
  /**
   * @brief configuration_interface - obtain the interface wrapping class which provides access to all configuration
   * and information sdo calls
   * @return the configuration interface
   */
  virtual DuaDriveConfigurationInterfaceBase& configuration_interface() = 0;
  /**
   * @brief configure_sdk_shutdown_behavior - configure what the SDK does with the drive when the bus is shut down
   * With SDKShutdownBehavior::EngageBrakes (default) the brake is engaged via SDO before the drive is requested to go
   * into Standby, which switches the motor off. If the brake command fails, Standby is not requested. The drive then
   * enters its error state once the bus stops, where ErrorStateBehavior::Freeze keeps holding the joint, provided its
   * brake is in BrakeState::Holding, and ErrorStateBehavior::Disable releases it. With SDKShutdownBehavior::None only
   * Standby is requested.
   * @param behavior - the desired shutdown behavior
   */
  virtual void configure_sdk_shutdown_behavior(const SDKShutdownBehavior behavior) = 0;
};

}  // namespace duatic::duadrive_sdk::v1
