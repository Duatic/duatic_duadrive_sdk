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

#include "duatic_duadrive_sdk/v1/statusword.hpp"

#include <iomanip>
#include <sstream>

namespace duatic::duadrive_sdk::v1
{
Statusword::Statusword(const RawStatusWord raw, const TimeStamp& creation_time) : creation_time_(creation_time)
{
  data_.raw_ = raw;
}

Statusword::RawStatusWord Statusword::get_raw() const
{
  return data_.raw_;
}

const TimeStamp& Statusword::get_creation_time() const
{
  return creation_time_;
}

FSMState Statusword::get_fsm_state() const
{
  return to_FSMState(data_.bits_.fsm_state_);
}
ControlMode Statusword::get_control_mode() const
{
  return to_control_mode(data_.bits_.control_mode_);
}

Warnings Statusword::get_warnings() const
{
  Warnings warnings;
  warnings.over_temperature_bridge = data_.bits_.warning_overtemperature_bridge_;
  warnings.over_temperature_stator = data_.bits_.warning_overtemperature_stator_;
  warnings.over_temperature_cpu = data_.bits_.warning_overtemperature_cpu_;
  warnings.encoder_outlier_motor = data_.bits_.warning_encoder_outlier_motor_;
  warnings.encoder_outlier_gear = data_.bits_.warning_encoder_outlier_gear_;
  warnings.encoder_outlier_joint = data_.bits_.warning_encoder_outlier_joint_;
  warnings.incomplete_calibration = data_.bits_.warning_incomplete_calibration_;
  warnings.encoder_crc_gear = data_.bits_.warning_encoder_crc_gear_;
  warnings.encoder_crc_joint = data_.bits_.warning_encoder_crc_joint_;
  return warnings;
}

Errors Statusword::get_errors() const
{
  Errors errors;
  errors.invalid_joint_torque = data_.bits_.error_invalid_joint_torque_;
  errors.pdo_timeout = data_.bits_.error_pdo_timeout_;
  errors.direct_drive_elec_zero_offset_invalid = data_.bits_.error_direct_drive_elec_zero_offset_invalid;
  errors.max_velocity_exceeded = data_.bits_.error_max_velocity_exceeded;
  errors.joint_position_limits_soft = data_.bits_.error_joint_position_limits_soft_;
  errors.joint_position_limits_hard = data_.bits_.error_joint_position_limits_hard_;
  return errors;
}

Fatals Statusword::get_fatals() const
{
  Fatals fatals;
  fatals.over_temperature_bridge = data_.bits_.fatal_overtemperature_bridge_;
  fatals.over_temperature_stator = data_.bits_.fatal_overtemperature_stator_;
  fatals.over_temperature_cpu = data_.bits_.fatal_overtemperature_cpu_;
  fatals.motor_encoder = data_.bits_.fatal_motor_encoder_;
  fatals.current_sensor = data_.bits_.fatal_current_sensor_;
  fatals.over_voltage = data_.bits_.fatal_overvoltage_;
  fatals.under_voltage = data_.bits_.fatal_undervoltage_;
  fatals.joint_motor_encoder = data_.bits_.fatal_joint_motor_encoder;
  return fatals;
}
bool Statusword::has_warnings() const
{
  const Warnings w = get_warnings();
  return w.over_temperature_bridge || w.over_temperature_stator || w.over_temperature_cpu || w.encoder_outlier_motor ||
         w.encoder_outlier_gear || w.encoder_outlier_joint || w.incomplete_calibration || w.encoder_crc_gear ||
         w.encoder_crc_joint;
}

bool Statusword::has_errors() const
{
  const Errors e = get_errors();
  return e.invalid_joint_torque || e.pdo_timeout || e.direct_drive_elec_zero_offset_invalid ||
         e.max_velocity_exceeded || e.joint_position_limits_soft || e.joint_position_limits_hard;
}

bool Statusword::has_fatals() const
{
  const Fatals f = get_fatals();
  return f.over_temperature_bridge || f.over_temperature_stator || f.over_temperature_cpu || f.motor_encoder ||
         f.current_sensor || f.over_voltage || f.under_voltage || f.joint_motor_encoder;
}

std::string to_string(const Warnings& w)
{
  std::ostringstream oss;
  if (w.over_temperature_bridge)
    oss << "over_temperature_bridge, ";
  if (w.over_temperature_stator)
    oss << "over_temperature_stator, ";
  if (w.over_temperature_cpu)
    oss << "over_temperature_cpu, ";
  if (w.encoder_outlier_motor)
    oss << "encoder_outlier_motor, ";
  if (w.encoder_outlier_gear)
    oss << "encoder_outlier_gear, ";
  if (w.encoder_outlier_joint)
    oss << "encoder_outlier_joint, ";
  if (w.incomplete_calibration)
    oss << "incomplete_calibration, ";
  if (w.encoder_crc_gear)
    oss << "encoder_crc_gear, ";
  if (w.encoder_crc_joint)
    oss << "encoder_crc_joint, ";
  std::string s = oss.str();
  if (!s.empty())
    s.resize(s.size() - 2);  // Remove trailing ", "
  return s.empty() ? "none" : s;
}

std::string to_string(const Errors& e)
{
  std::ostringstream oss;
  if (e.invalid_joint_torque)
    oss << "invalid_joint_torque, ";
  if (e.pdo_timeout)
    oss << "pdo_timeout, ";
  if (e.direct_drive_elec_zero_offset_invalid)
    oss << "direct_drive_elec_zero_offset_invalid, ";
  if (e.max_velocity_exceeded)
    oss << "max_velocity_exceeded, ";
  if (e.joint_position_limits_soft)
    oss << "joint_position_limits_soft, ";
  if (e.joint_position_limits_hard)
    oss << "joint_position_limits_hard, ";
  std::string s = oss.str();
  if (!s.empty())
    s.resize(s.size() - 2);
  return s.empty() ? "none" : s;
}

std::string to_string(const Fatals& f)
{
  std::ostringstream oss;
  if (f.over_temperature_bridge)
    oss << "over_temperature_bridge, ";
  if (f.over_temperature_stator)
    oss << "over_temperature_stator, ";
  if (f.over_temperature_cpu)
    oss << "over_temperature_cpu, ";
  if (f.motor_encoder)
    oss << "motor_encoder, ";
  if (f.current_sensor)
    oss << "current_sensor, ";
  if (f.over_voltage)
    oss << "over_voltage, ";
  if (f.under_voltage)
    oss << "under_voltage, ";
  if (f.joint_motor_encoder)
    oss << "joint_motor_encoder, ";
  std::string s = oss.str();
  if (!s.empty())
    s.resize(s.size() - 2);
  return s.empty() ? "none" : s;
}
std::string to_string(const Statusword& sw)
{
  std::ostringstream oss;
  oss << "Statusword(0x" << std::hex << std::setw(8) << std::setfill('0') << sw.get_raw() << std::dec << "):";
  // Swap the static_casts for to_string(FSMState) / to_string(ControlMode) if the SDK provides them.
  oss << " fsm_state=" << static_cast<int>(sw.get_fsm_state());
  oss << " control_mode=" << static_cast<int>(sw.get_control_mode());
  oss << " warnings=[" << to_string(sw.get_warnings()) << "]";
  oss << " errors=[" << to_string(sw.get_errors()) << "]";
  oss << " fatals=[" << to_string(sw.get_fatals()) << "]";
  return oss.str();
}

// StatusEvent Implementation
StatusEvent::StatusEvent(const Statusword& previous, const Statusword& current)
  : changed_(previous.get_raw() != current.get_raw())
  , fsm_state_from_(previous.get_fsm_state())
  , fsm_state_to_(current.get_fsm_state())
  , control_mode_from_(previous.get_control_mode())
  , control_mode_to_(current.get_control_mode())
  , from_time_(previous.get_creation_time())
  , to_time_(current.get_creation_time())
{
  fsm_state_changed_ = fsm_state_from_ != fsm_state_to_;
  control_mode_changed_ = control_mode_from_ != control_mode_to_;

  const Statusword::RawStatusWord prev = previous.get_raw();
  const Statusword::RawStatusWord curr = current.get_raw();

  // A flag is "raised"  when it went 0 -> 1: bits set in (~prev & curr)
  // A flag is "cleared" when it went 1 -> 0: bits set in ( prev & ~curr)
  //
  // We reuse the Statusword bit-field decoders (get_warnings/errors/fatals) so the bit layout is
  // never duplicated here: feed each edge mask through a temporary Statusword and let it extract the
  // categorised flags. The fsm-state / control-mode nibbles that leak into these masks are ignored by
  // those decoders and are handled separately above.
  const Statusword raised(static_cast<Statusword::RawStatusWord>(~prev & curr), to_time_);
  const Statusword cleared(static_cast<Statusword::RawStatusWord>(prev & ~curr), from_time_);

  warnings_raised_ = raised.get_warnings();
  warnings_cleared_ = cleared.get_warnings();
  errors_raised_ = raised.get_errors();
  errors_cleared_ = cleared.get_errors();
  fatals_raised_ = raised.get_fatals();
  fatals_cleared_ = cleared.get_fatals();
}

bool StatusEvent::has_changes() const
{
  return changed_;
}

bool StatusEvent::fsm_state_changed() const
{
  return fsm_state_changed_;
}
FSMState StatusEvent::get_fsm_state_from() const
{
  return fsm_state_from_;
}
FSMState StatusEvent::get_fsm_state_to() const
{
  return fsm_state_to_;
}

bool StatusEvent::control_mode_changed() const
{
  return control_mode_changed_;
}
ControlMode StatusEvent::get_control_mode_from() const
{
  return control_mode_from_;
}
ControlMode StatusEvent::get_control_mode_to() const
{
  return control_mode_to_;
}

const Warnings& StatusEvent::get_warnings_raised() const
{
  return warnings_raised_;
}
const Warnings& StatusEvent::get_warnings_cleared() const
{
  return warnings_cleared_;
}
const Errors& StatusEvent::get_errors_raised() const
{
  return errors_raised_;
}
const Errors& StatusEvent::get_errors_cleared() const
{
  return errors_cleared_;
}
const Fatals& StatusEvent::get_fatals_raised() const
{
  return fatals_raised_;
}
const Fatals& StatusEvent::get_fatals_cleared() const
{
  return fatals_cleared_;
}

const TimeStamp& StatusEvent::get_from_time() const
{
  return from_time_;
}
const TimeStamp& StatusEvent::get_to_time() const
{
  return to_time_;
}

namespace detail
{

// File-local helpers: true if at least one flag in the struct is set.
static bool any(const Warnings& w)
{
  return w.over_temperature_bridge || w.over_temperature_stator || w.over_temperature_cpu || w.encoder_outlier_motor ||
         w.encoder_outlier_gear || w.encoder_outlier_joint || w.incomplete_calibration || w.encoder_crc_gear ||
         w.encoder_crc_joint;
}
static bool any(const Errors& e)
{
  return e.invalid_joint_torque || e.pdo_timeout || e.direct_drive_elec_zero_offset_invalid ||
         e.max_velocity_exceeded || e.joint_position_limits_soft || e.joint_position_limits_hard;
}
static bool any(const Fatals& f)
{
  return f.over_temperature_bridge || f.over_temperature_stator || f.over_temperature_cpu || f.motor_encoder ||
         f.current_sensor || f.over_voltage || f.under_voltage || f.joint_motor_encoder;
}
}  // namespace detail

std::string to_string(const StatusEvent& e)
{
  std::ostringstream oss;
  oss << "StatusEvent:";
  if (!e.has_changes()) {
    oss << " none";
    return oss.str();
  }
  if (e.fsm_state_changed()) {
    oss << "\n  fsm_state:    " << to_string(e.get_fsm_state_from()) << " -> " << to_string(e.get_fsm_state_to());
  }
  if (e.control_mode_changed()) {
    oss << "\n  control_mode: " << to_string(e.get_control_mode_from()) << " -> " << to_string(e.get_control_mode_to());
  }
  if (detail::any(e.get_warnings_raised()))
    oss << "\n  warnings raised:  " << to_string(e.get_warnings_raised());
  if (detail::any(e.get_warnings_cleared()))
    oss << "\n  warnings cleared: " << to_string(e.get_warnings_cleared());
  if (detail::any(e.get_errors_raised()))
    oss << "\n  errors raised:    " << to_string(e.get_errors_raised());
  if (detail::any(e.get_errors_cleared()))
    oss << "\n  errors cleared:   " << to_string(e.get_errors_cleared());
  if (detail::any(e.get_fatals_raised()))
    oss << "\n  fatals raised:    " << to_string(e.get_fatals_raised());
  if (detail::any(e.get_fatals_cleared()))
    oss << "\n  fatals cleared:   " << to_string(e.get_fatals_cleared());
  return oss.str();
}

}  // namespace duatic::duadrive_sdk::v1
