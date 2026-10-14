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
#include <memory>

#include <duatic_message_logger/log.hpp>
#include <duatic_ethercat_interface/ethercat_interface.hpp>

#include "duatic_duadrive_sdk/exceptions.hpp"
#include "duatic_duadrive_sdk/v1/pdo.hpp"
#include "duatic_duadrive_sdk/v1/object_dictionary_static.hpp"
#include "duatic_duadrive_sdk/v1/statemachine.hpp"
#include "duatic_duadrive_sdk/v1/command.hpp"
#include "duatic_duadrive_sdk/v1/duadrive_configuration_interface.hpp"

namespace duatic::duadrive_sdk::v1
{
/**
 * @brief DuaDrive - high level interface to a single DuaDrive on an ethercat bus
 *
 * Typical lifecycle:
 *  1. construct with a device acquired from an initialized EthercatBus
 *  2. (optional) perform configuration via configuration_interface() - blocking SDO calls
 *  3. bus->startup(), bus->activate() and spin the bus (e.g. via a SingleBusExecutor)
 *  4. cyclically: sync_read() -> get_latest_reading() / stage_command() / set_fsm_goal_state() -> sync_write()
 *  5. stop the executor / shut down the bus - the drive is then requested to go into Standby and (depending on
 *     configure_sdk_shutdown_behavior()) the brake is engaged
 *
 * @note all public functions are intended to be called from the same (application) thread. The bus lifecycle hooks
 * (startup / pdo configured / shutdown) are executed on the thread that calls bus->startup() / bus->shutdown() (e.g.
 * the thread stopping or destroying the executor).
 * @note configuration_interface() performs blocking SDO calls and must not be used from a realtime loop
 */
class DuaDrive
{
public:
  /**
   * @param ethercat_device - device acquired from the bus via EthercatBus::acquire_device (must not be null)
   * @param rx_pdo_type - RxPDO layout, reserved for future RxPDO variants (currently only RxPdoType::A exists)
   * @param tx_pdo_type - TxPDO layout which determines which fields of the Reading are populated
   */
  DuaDrive(std::shared_ptr<ethercat_interface::EthercatDevice> ethercat_device, const RxPdoType rx_pdo_type,
           const TxPdoType tx_pdo_type)
    : ethercat_device_(ethercat_device ? ethercat_device :
                                         throw DuaDriveConfigurationError("DuaDrive: ethercat_device must not be null"))
    , rx_pdo_type_(rx_pdo_type)
    , tx_pdo_type_(tx_pdo_type)
    , logger_(message_logger::get_logger_with_default_sink("DuaDrive"))
    , configuration_interface_(logger_, ethercat_device_)
  {
    if (tx_pdo_type_ == TxPdoType::D) {
      throw DuaDriveConfigurationError("TxPdoType::D is legacy and no longer supported");
    }
    ethercat_device_->register_hooks(
        ethercat_interface::EthercatDevice::Hooks{ .on_startup = std::bind(&DuaDrive::on_startup, this),
                                                   .on_pdo_configured = std::bind(&DuaDrive::on_pdo_configured, this),
                                                   .on_pre_activate = nullptr,
                                                   .on_post_activate = nullptr,
                                                   .on_pre_shutdown = std::bind(&DuaDrive::on_pre_shutdown, this),
                                                   .on_post_shutdown = std::bind(&DuaDrive::on_post_shutdown, this) });
  }
  ~DuaDrive()
  {
    ethercat_device_->reset_hooks();
  }

  // Delete copy ctrs to avoid issues with multiple accesses to the underlaying "EthercatDevice"
  DuaDrive(const DuaDrive&) = delete;
  DuaDrive& operator=(const DuaDrive&) = delete;
  /**
   * @brief sync_read - perform a single read which updates the internal state with the latest reading from the line
   */
  void sync_read();
  /**
   * @brief sync_write - perform a single write which brings the latest internal state to the line
   */
  void sync_write();

  /**
   * @brief stage_command - stage a new motor command, this is then the next active command which will be transfered
   */
  void stage_command(const Command& cmd);
  /**
   * @brief check if the drive has a reading available
   * This should almost always be the case but when 'sync_read' has never been called so far (or the bus has been shut
   * down in the meantime)
   */
  bool has_reading() const
  {
    return last_reading_.has_value();
  }
  /**
   * @brief obtain the latest received reading from the drive
   * @throws DuaDriveAccessError if no reading is available yet (see has_reading())
   */
  const Reading& get_latest_reading() const
  {
    if (!last_reading_) {
      throw DuaDriveAccessError("No reading available yet - call sync_read() after the bus is active");
    }
    return *last_reading_;
  }
  /**
   * @brief set_fsm_goal_state - request the drive statemachine to perform a transition into the desired state
   */
  void set_fsm_goal_state(const FSMState& goal_state);
  /**
   * @brief get_fsm_goal_state - get the currently staged desired fsm goal state
   */
  FSMState get_fsm_goal_state() const
  {
    return goal_fsm_state_;
  }
  /**
   * @brief get_current_fsm_state - get the currently active fsm state
   * @throws DuaDriveAccessError if no reading is available yet (see has_reading())
   */
  FSMState get_current_fsm_state() const
  {
    return get_latest_reading().status_word.get_fsm_state();
  }
  /**
   * @brief fsm_goal_state_reached - check if the requested goal state has been reached
   */
  bool fsm_goal_state_reached() const;

  /**
   * @brief wait_until_goal_state_reached - wait until the last staged goal state has been reached
   * @param wait_time - time to wait until we return false
   * @param check_interval - interval at which check for a goal state update
   * @return true in case the goal state has been reached, false if the goal state has not been reached within the
   * timeout interval
   * @note this function assumes that a seperate thread is used for spinning the ethercat bus. If this is not the case
   * it will not work
   */
  bool wait_until_goal_state_reached(const std::chrono::milliseconds wait_time,
                                     const std::chrono::milliseconds check_interval = std::chrono::milliseconds{ 1 });
  /**
   * @brief read_status_word - read the current status word via SDO access mechanism
   * @note this is a blocking function
   * @note this will not update the status word stored in the latest reading!
   */
  Statusword read_status_word();
  /**
   * @brief get_ethercat_device - obtain the underlying ethercat device implementation (e.g. for raw access to the bus)
   * @note use at your own risk
   */
  std::shared_ptr<ethercat_interface::EthercatDevice> get_ethercat_device()
  {
    return ethercat_device_;
  }

  /**
   * @brief get_logger - obtain the internally used logger for this drive instance
   */
  message_logger::Logger& get_logger()
  {
    return logger_;
  }
  /**
   * @brief get_ethercat_device_info - obtain common device information about the specified ethercat device
   */
  ethercat_interface::DeviceInfo get_ethercat_device_info()
  {
    return ethercat_device_->get_device_info();
  }
  /**
   * @brief configuration_interface - obtain the interface wrapping class which provides access to all configuration and
   * information sdo calls
   */
  DuaDriveConfigurationInterface& configuration_interface()
  {
    return configuration_interface_;
  }

  /**
   * @brief configure_sdk_shutdown_behavior - configure what the SDK does with the drive when the bus is shut down
   * Independent of this setting the drive is requested to go into Standby. With SDKShutdownBehavior::EngageBrakes
   * (default) the brake is additionally engaged via SDO.
   */
  void configure_sdk_shutdown_behavior(const SDKShutdownBehavior behavior)
  {
    shutdown_behavior_ = behavior;
  }

private:
  std::shared_ptr<ethercat_interface::EthercatDevice> ethercat_device_;
  const RxPdoType rx_pdo_type_;
  const TxPdoType tx_pdo_type_;

  message_logger::Logger logger_;

  DuaDriveConfigurationInterface configuration_interface_;

  // State tracking
  FSMState goal_fsm_state_{ FSMState::NA };
  Command last_staged_command_{ DisableCommand{} };
  std::optional<Reading> last_reading_;
  bool pdo_configured_{ false };
  // host steady_clock time point corresponding to drive clock tick 0, established from the first reading
  // that carries a drive_time_stamp
  std::optional<TimeStamp> drive_clock_epoch_;

  // Configuration
  SDKShutdownBehavior shutdown_behavior_{ SDKShutdownBehavior::EngageBrakes };

  // Event Callbacks
  void on_startup();
  void on_pre_shutdown();
  void on_post_shutdown();
  void on_pdo_configured();

  // Internal methods
  void configure_pdo(const RxPdoType rx_pdo_type, const TxPdoType tx_pdo_type);
  // Used internally in sync_read to actually get the latest ethercat data state and create a reading object from it
  Reading create_reading();
};

}  // namespace duatic::duadrive_sdk::v1
