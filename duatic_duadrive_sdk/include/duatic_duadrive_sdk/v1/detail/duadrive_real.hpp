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
#include <atomic>
#include <memory>

#include <duatic_message_logger/log.hpp>
#include <duatic_ecat_interface/ethercat_interface.hpp>

#include "duatic_duadrive_sdk/exceptions.hpp"
#include "duatic_duadrive_sdk/v1/pdo.hpp"
#include "duatic_duadrive_sdk/v1/object_dictionary_static.hpp"
#include "duatic_duadrive_sdk/v1/statemachine.hpp"
#include "duatic_duadrive_sdk/v1/command.hpp"
#include "duatic_duadrive_sdk/v1/duadrive_base.hpp"
#include "duatic_duadrive_sdk/v1/detail/duadrive_configuration_interface_real.hpp"

namespace duatic::duadrive_sdk::v1
{
/**
 * @brief DuaDriveReal - DuaDriveBase implementation for a single real DuaDrive on an ethercat bus
 *
 * Typical lifecycle:
 *  1. construct with a device acquired from an initialized EthercatBus
 *  2. (optional) perform configuration via configuration_interface() - blocking SDO calls
 *  3. bus->startup(), bus->activate() and spin the bus (e.g. via a SingleBusExecutor)
 *  4. cyclically: sync_read() -> get_latest_reading() / stage_command() / set_fsm_goal_state() -> sync_write()
 *  5. stop the executor / shut down the bus - the brake is then engaged and the drive requested to go into Standby, see
 *     configure_sdk_shutdown_behavior()
 *
 * @note all public functions are intended to be called from the same (application) thread. The bus lifecycle hooks
 * (startup / pdo configured / shutdown) are executed on the thread that calls bus->startup() / bus->shutdown() (e.g.
 * the thread stopping or destroying the executor). The shutdown hooks reset the latest reading and stage a new goal
 * state, so shut down the bus from the application thread or stop calling the drive's functions before doing so.
 * @note configuration_interface() performs blocking SDO calls and must not be used from a realtime loop
 * @note write application code against DuaDriveBase so DuaDriveMock or a simulation can be substituted; only the
 * real-hardware-only escape hatches (get_ethercat_device()/get_ethercat_device_info()) require DuaDriveReal
 */
class DuaDriveReal final : public DuaDriveBase
{
public:
  /**
   * @brief claim \a ethercat_device as a DuaDrive
   * @param ethercat_device - device acquired from the bus via EthercatBus::acquire_device (must not be null)
   * @param rx_pdo_type - RxPDO layout, reserved for future RxPDO variants (currently only RxPdoType::A exists)
   * @param tx_pdo_type - TxPDO layout which determines which fields of the Reading are populated
   * @throws DuaDriveConfigurationError if \a ethercat_device is null or \a tx_pdo_type is the legacy TxPdoType::D
   */
  DuaDriveReal(std::shared_ptr<ecat_interface::EthercatDevice> ethercat_device, const RxPdoType rx_pdo_type,
               const TxPdoType tx_pdo_type)
    : ethercat_device_(ethercat_device ? ethercat_device :
                                         throw DuaDriveConfigurationError("DuaDriveReal: ethercat_device must not be "
                                                                          "null"))
    , rx_pdo_type_(rx_pdo_type)
    , tx_pdo_type_(tx_pdo_type)
    , logger_(message_logger::get_logger("DuaDrive"))
    , configuration_interface_(logger_, ethercat_device_)
  {
    if (tx_pdo_type_ == TxPdoType::D) {
      throw DuaDriveConfigurationError("TxPdoType::D is legacy and no longer supported");
    }
    ethercat_device_->register_hooks(
        ecat_interface::EthercatDevice::Hooks{ .on_startup = std::bind(&DuaDriveReal::on_startup, this),
                                               .on_pdo_configured = std::bind(&DuaDriveReal::on_pdo_configured, this),
                                               .on_pre_activate = nullptr,
                                               .on_post_activate = nullptr,
                                               .on_pre_shutdown = std::bind(&DuaDriveReal::on_pre_shutdown, this),
                                               .on_post_shutdown = std::bind(&DuaDriveReal::on_post_shutdown, this) });
  }

  /**
   * @note destroy the drive after the bus has been shut down. If the bus is still active, the drive is taken out of
   * operation as configured with configure_sdk_shutdown_behavior(). The bus keeps sending the last command, which is a
   * FreezeCommand from then on.
   */
  ~DuaDriveReal() override;

  // Delete copy ctrs to avoid issues with multiple accesses to the underlying "EthercatDevice"
  DuaDriveReal(const DuaDriveReal&) = delete;
  DuaDriveReal& operator=(const DuaDriveReal&) = delete;

  void sync_read() override;
  void sync_write() override;
  void stage_command(const Command& cmd) override;

  bool has_reading() const override
  {
    return last_reading_.has_value();
  }

  const Reading& get_latest_reading() const override
  {
    if (!last_reading_) {
      throw DuaDriveAccessError("No reading available yet - call sync_read() after the bus is active");
    }
    return *last_reading_;
  }

  void set_fsm_goal_state(const FSMState& goal_state) override;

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
  Statusword read_status_word() override;

  /**
   * @brief get_ethercat_device - obtain the underlying ethercat device implementation (e.g. for raw access to the bus)
   * @return the ethercat device
   * @note use at your own risk
   * @note real-hardware-only escape hatch, intentionally not part of DuaDriveBase
   */
  std::shared_ptr<ecat_interface::EthercatDevice> get_ethercat_device()
  {
    return ethercat_device_;
  }

  message_logger::Logger& get_logger() override
  {
    return logger_;
  }

  /**
   * @brief get_ethercat_device_info - obtain common device information about the specified ethercat device
   * @return the device information
   * @note real-hardware-only escape hatch, intentionally not part of DuaDriveBase
   */
  ecat_interface::DeviceInfo get_ethercat_device_info()
  {
    return ethercat_device_->get_device_info();
  }

  /**
   * @brief configuration_interface - SDO backed configuration interface of this drive
   * @return the configuration interface
   * @note covariant return type: narrows the base's DuaDriveConfigurationInterfaceBase& to the concrete type
   */
  DuaDriveConfigurationInterfaceReal& configuration_interface() override
  {
    return configuration_interface_;
  }

  void configure_sdk_shutdown_behavior(const SDKShutdownBehavior behavior) override
  {
    shutdown_behavior_ = behavior;
  }

private:
  std::shared_ptr<ecat_interface::EthercatDevice> ethercat_device_;
  const RxPdoType rx_pdo_type_;
  const TxPdoType tx_pdo_type_;

  message_logger::Logger logger_;

  DuaDriveConfigurationInterfaceReal configuration_interface_;

  // State tracking
  FSMState goal_fsm_state_{ FSMState::NA };
  Command last_staged_command_{ DisableCommand{} };
  std::optional<Reading> last_reading_;
  // written by the bus lifecycle hooks, read by the application thread
  std::atomic<bool> pdo_configured_{ false };
  // sync_read() warns once per period without configured PDOs
  bool pdo_not_configured_warned_{ false };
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
  /**
   * @brief engage the brake via SDO unless the shutdown behavior leaves it alone
   * @return false if the brake command could not be written. The motor has to stay on then, as Standby switches it off
   * without engaging the brake.
   * @note this is a blocking function
   */
  bool engage_brake_if_configured();

  // Internal methods
  void configure_pdo(const RxPdoType rx_pdo_type, const TxPdoType tx_pdo_type);
  // Used internally in sync_read to actually get the latest ethercat data state and create a reading object from it
  Reading create_reading();
};

}  // namespace duatic::duadrive_sdk::v1
