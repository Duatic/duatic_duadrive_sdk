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

#include <thread>

#include "duatic_duadrive_sdk/v1/detail/duadrive_real.hpp"
#include "duatic_duadrive_sdk/v1/object_dictionary_static.hpp"
#include "duatic_duadrive_sdk/exceptions.hpp"
#include "duatic_duadrive_sdk/v1/timestamp.hpp"

namespace duatic::duadrive_sdk::v1
{

void DuaDriveReal::on_startup()
{
  // Now we have the information ready about bus id + device name and we can properly setup a named logger
  logger_ = message_logger::get_logger("DuaDrive_" + std::to_string(ethercat_device_->get_device_info().id));

  configure_pdo(rx_pdo_type_, tx_pdo_type_);
}

void DuaDriveReal::on_pre_shutdown()
{
  // At shutdown engage the brakes and enforce the drive to go into Standby state
  // NOTE: this hook is invoked from within EthercatBus::shutdown() which might be called from a destructor
  // (e.g. ~SingleBusExecutor) - therefore it must never throw, otherwise std::terminate is called and the bus
  // shutdown is aborted half way.
  logging::info(logger_) << "Shutting down drive";

  // Without cyclic PDOs the error state behavior of the drive decides if its motor keeps holding the joint
  if (!engage_brake_if_configured()) {
    return;
  }

  // The cyclic PDO exchange has already stopped when this hook runs, so the control word is sent via SDO
  try {
    set_fsm_goal_state(FSMState::Standby);
    const auto control_word = determine_control_word(read_status_word().get_fsm_state(), FSMState::Standby);
    if (control_word != ControlWord::NA &&
        !ethercat_device_->sdo_write<uint16_t>(static_cast<uint16_t>(control_word), od::Dsp402ControlWordId, 0)) {
      logging::error(logger_) << "Failed to request 'Standby' at shutdown: control word SDO write failed";
    }
  } catch (const std::exception& ex) {
    logging::error(logger_) << "Failed to request 'Standby' at shutdown: " << ex.what();
  }

  logging::info(logger_) << "Shutdown finished";
}

bool DuaDriveReal::engage_brake_if_configured()
{
  if (shutdown_behavior_ != SDKShutdownBehavior::EngageBrakes) {
    return true;
  }
  try {
    logging::info(logger_) << "Engaging brake";
    configuration_interface().write_target_brake_state(BrakeState::Engaged);
    return true;
  } catch (const std::exception& ex) {
    logging::error(logger_) << "Failed to engage brake at shutdown, leaving the motor on: " << ex.what();
    return false;
  }
}

DuaDriveReal::~DuaDriveReal()
{
  // The bus keeps sending the last staged command after the hooks are reset, so replace it while PDOs still run
  if (pdo_configured_) {
    logging::warning(logger_) << "Drive destroyed while the bus is active";
    try {
      // Stop any motion first, the brake command can block for as long as an SDO timeout
      stage_command(FreezeCommand());
      sync_write();
      if (engage_brake_if_configured()) {
        set_fsm_goal_state(FSMState::Standby);
        sync_write();
      }
    } catch (const std::exception& ex) {
      logging::error(logger_) << "Failed to send the last command on destruction: " << ex.what();
    }
  }
  ethercat_device_->reset_hooks();
}

void DuaDriveReal::on_post_shutdown()
{
  // PDO communication is not available anymore - drop all state that refers to it so that stale data is not reported
  // and a potential bus restart starts from a clean state
  pdo_configured_ = false;
  last_reading_.reset();
  drive_clock_epoch_.reset();
}

void DuaDriveReal::on_pdo_configured()
{
  pdo_configured_ = true;
}

void DuaDriveReal::configure_pdo([[maybe_unused]] const RxPdoType rx_pdo_type, const TxPdoType tx_pdo_type)
{
  // We currently only have single rx_pdo
  if (!ethercat_device_->sdo_write<uint32_t>(get_pdo_module_id(tx_pdo_type), od::SwitchPDOID, od::SwitchPDOSID)) {
    throw DuaDriveConfigurationError("Failed to configure TXPDO");
  }
}

void DuaDriveReal::sync_read()
{
  // read only makes sense when the pdo communication is up and running
  if (!pdo_configured_) {
    if (!pdo_not_configured_warned_) {
      logging::warning(logger_) << "PDO not yet configured";
      pdo_not_configured_warned_ = true;
    }
    return;
  }
  pdo_not_configured_warned_ = false;
  const auto new_reading = create_reading();
  if (last_reading_ && new_reading.status_word.get_fsm_state() != last_reading_->status_word.get_fsm_state()) {
    logging::info(logger_) << "Changed fsm state to: " << new_reading.status_word.get_fsm_state();
  }
  last_reading_ = new_reading;
}

void DuaDriveReal::sync_write()
{
  // write only makes sense when the pdo communication is up and running
  if (!pdo_configured_ || !last_reading_) {
    return;
  }
  // We currently only support a single type of RxPDO therefore the rx_pdo_type is ignored
  RxPdoA rx_pdo{ .controlword = static_cast<uint16_t>(
                     determine_control_word(last_reading_->status_word.get_fsm_state(), goal_fsm_state_)),
                 .mode_of_operation = last_staged_command_.mode_of_operation,
                 .command_parameter_1 = last_staged_command_.command_parameter_1,
                 .command_parameter_2 = last_staged_command_.command_parameter_2,
                 .command_parameter_3 = last_staged_command_.command_parameter_3,
                 .command_parameter_4 = last_staged_command_.command_parameter_4,
                 .command_parameter_5 = last_staged_command_.command_parameter_5,
                 .command_parameter_6 = last_staged_command_.command_parameter_6,
                 .command_parameter_7 = last_staged_command_.command_parameter_7,
                 .command_parameter_8 = last_staged_command_.command_parameter_8 };

  ethercat_device_->set_rx_pdo<RxPdoA>(rx_pdo);
}

Reading DuaDriveReal::create_reading()
{
  // This is the point in time when the actual reading of the pdo was performed
  // which is almost as good as it gets timestamp wise
  // for more precise timing one should use the timestamp transmitted from the drive within the pdo payload data
  const auto now = ethercat_device_->get_last_tx_pdo_read_time();
  switch (tx_pdo_type_) {
    case TxPdoType::A:
    {
      return reading_from_pdo(ethercat_device_->get_tx_pdo<TxPdoA>(), now, drive_clock_epoch_);
    } break;
    case TxPdoType::B:
    {
      return reading_from_pdo(ethercat_device_->get_tx_pdo<TxPdoB>(), now, drive_clock_epoch_);
    } break;
    case TxPdoType::C:
    {
      return reading_from_pdo(ethercat_device_->get_tx_pdo<TxPdoC>(), now, drive_clock_epoch_);
    } break;
    case TxPdoType::D:
    {
      return reading_from_pdo(ethercat_device_->get_tx_pdo<TxPdoD>(), now, drive_clock_epoch_);
    } break;
    case TxPdoType::E:
    {
      return reading_from_pdo(ethercat_device_->get_tx_pdo<TxPdoE>(), now, drive_clock_epoch_);
    } break;

    default:
      throw DuaDriveConfigurationError("Invalid TX PDO configuration");
  }
}

void DuaDriveReal::set_fsm_goal_state(const FSMState& goal_state)
{
  if (!is_valid_goal_state(goal_state)) {
    throw FSMTransitionError("Not a valid goal state: " + to_string(goal_state));
  }
  goal_fsm_state_ = goal_state;
}

bool DuaDriveReal::fsm_goal_state_reached() const
{
  if (!last_reading_) {
    return false;
  }
  return last_reading_->status_word.get_fsm_state() == goal_fsm_state_;
}

Statusword DuaDriveReal::read_status_word()
{
  const auto raw = ethercat_device_->sdo_read<uint32_t>(od::Dsp402StatusWordId, 0);
  if (!raw) {
    throw DuaDriveAccessError("Failed to access 'Statusword' via SDO");
  }
  return Statusword(raw.value(), Clock::now());
}

void DuaDriveReal::stage_command(const Command& cmd)
{
  last_staged_command_ = cmd;
}

bool DuaDriveReal::wait_until_goal_state_reached(const std::chrono::milliseconds wait_time,
                                                 const std::chrono::milliseconds check_interval)
{
  const auto start_time = Clock::now();
  while (Clock::now() - start_time < wait_time) {
    sync_read();
    sync_write();

    if (fsm_goal_state_reached()) {
      return true;
    }

    std::this_thread::sleep_for(check_interval);
  }

  return fsm_goal_state_reached();
}

}  // namespace duatic::duadrive_sdk::v1
