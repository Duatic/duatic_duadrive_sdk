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

#include <string>
#include <cstdint>
#include <ostream>

#include "duatic_duadrive_sdk/v1/timestamp.hpp"
#include "duatic_duadrive_sdk/v1/control_mode.hpp"
#include "duatic_duadrive_sdk/v1/statemachine.hpp"

namespace duatic::duadrive_sdk::v1
{
/**
 * @brief warning flags of the status word
 */
struct Warnings
{
  bool over_temperature_bridge{};
  bool over_temperature_stator{};
  bool over_temperature_cpu{};
  bool encoder_outlier_motor{};
  bool encoder_outlier_gear{};
  bool encoder_outlier_joint{};
  bool incomplete_calibration{};
  bool encoder_crc_gear{};
  bool encoder_crc_joint{};
};

/**
 * @brief error flags of the status word
 */
struct Errors
{
  bool invalid_joint_torque{};
  bool pdo_timeout{};

  bool direct_drive_elec_zero_offset_invalid{};
  bool max_velocity_exceeded{};

  bool joint_position_limits_soft{};
  bool joint_position_limits_hard{};
};

/**
 * @brief fatal flags of the status word
 */
struct Fatals
{
  bool over_temperature_bridge{};
  bool over_temperature_stator{};
  bool over_temperature_cpu{};
  bool motor_encoder{};
  bool current_sensor{};
  bool over_voltage{};
  bool under_voltage{};
  bool joint_motor_encoder{};
};

/**
 * @brief decoded drive status word: FSM state, active control mode and warning / error / fatal flags
 */
class Statusword
{
public:
  using RawStatusWord = uint32_t;

  struct DataBits  // Bit layout of the drive firmware's status word
  {
    uint32_t fsm_state_ : 4;     // FSM Status: Bits 0-3
    uint32_t control_mode_ : 4;  // Operation Mode: 4-7

    uint32_t warning_overtemperature_bridge_ : 1;
    uint32_t warning_overtemperature_stator_ : 1;
    uint32_t warning_overtemperature_cpu_ : 1;
    uint32_t warning_encoder_outlier_motor_ : 1;
    uint32_t warning_encoder_outlier_gear_ : 1;
    uint32_t warning_encoder_outlier_joint_ : 1;

    uint32_t error_invalid_joint_torque_ : 1;
    uint32_t error_pdo_timeout_ : 1;

    uint32_t fatal_overtemperature_bridge_ : 1;
    uint32_t fatal_overtemperature_stator_ : 1;
    uint32_t fatal_overtemperature_cpu_ : 1;

    uint32_t error_direct_drive_elec_zero_offset_invalid : 1;
    uint32_t error_max_velocity_exceeded : 1;

    uint32_t error_joint_position_limits_soft_ : 1;
    uint32_t error_joint_position_limits_hard_ : 1;

    uint32_t warning_incomplete_calibration_ : 1;

    uint32_t warning_encoder_crc_gear_ : 1;
    uint32_t warning_encoder_crc_joint_ : 1;

    uint32_t fatal_motor_encoder_ : 1;
    uint32_t fatal_current_sensor_ : 1;

    uint32_t fatal_overvoltage_ : 1;
    uint32_t fatal_undervoltage_ : 1;

    uint32_t unused_ : 1;

    uint32_t fatal_joint_motor_encoder : 1;
  };

  static_assert(sizeof(DataBits) == sizeof(RawStatusWord));

  union Data
  {
    DataBits bits_;
    RawStatusWord raw_ = 0;

    bool operator==(const Data& other)
    {
      return raw_ == other.raw_;
    }

    bool operator!=(const Data& other)
    {
      return raw_ != other.raw_;
    }
  };

  /**
   * @brief ctr
   * @param raw status word as read from the line
   * @param creation_time time the raw status word was received / created
   * @note this class is intended to be non mutable on purpose
   */
  Statusword(const RawStatusWord raw, const TimeStamp& creation_time);

  /**
   * @brief get_raw - obtain the raw representation of the status word
   */
  RawStatusWord get_raw() const;
  /**
   * @brief get_creation_time - get the creation timestamp which is as close as possible to the timestamp this status
   * word originated from
   */
  const TimeStamp& get_creation_time() const;
  /**
   * @brief get_fsm_state - extract the current drive fsm state from the status word
   * @return the fsm state, FSMState::NA for values unknown to the SDK
   */
  FSMState get_fsm_state() const;
  /**
   * @brief get_control_mode - extract the currently active control mode from the status word
   * @return the control mode, ControlMode::NA for values unknown to the SDK
   * @note the status word only carries 4 bits for the control mode. Modes with an id >= 16
   * (ControlMode::JointPositionTorque, ControlMode::TimingBenchmark) are therefore not reported faithfully
   * (they wrap to NA / Freeze). The mode sent to the drive is not affected by this.
   */
  ControlMode get_control_mode() const;
  /**
   * @brief get_warnings - extract the current warnings state from the status word
   */
  Warnings get_warnings() const;
  /**
   * @brief get_errors - extract the current errors state from the status word
   */
  Errors get_errors() const;
  /**
   * @brief get_fatals - extract the current fatals state from the status word
   */
  Fatals get_fatals() const;
  /**
   * @brief has_warnings - true if at least one warning flag is set in the status word
   */
  bool has_warnings() const;
  /**
   * @brief has_errors - true if at least one error flag is set in the status word
   */
  bool has_errors() const;
  /**
   * @brief has_fatals - true if at least one fatal flag is set in the status word
   */
  bool has_fatals() const;

private:
  Data data_;
  TimeStamp creation_time_;
};

/**
 * @brief The StatusEvent class captures what changed between two status words.
 *
 * A StatusEvent is constructed from a previous and a current Statusword. It records the FSM-state
 * and control-mode transitions, and splits every warning / error / fatal flag change into a
 * "raised" set (bit went 0 -> 1) and a "cleared" set (bit went 1 -> 0). Like Statusword it is
 * intended to be non mutable once constructed.
 */
class StatusEvent
{
public:
  /**
   * @brief ctr - compute what changed going from @p previous to @p current.
   * @param previous the older status word
   * @param current  the newer status word
   * @note the from/to timestamps are taken from @p previous and @p current respectively.
   */
  StatusEvent(const Statusword& previous, const Statusword& current);

  /**
   * @brief has_changes - true if the two status words differed in any bit (fsm state, control mode or any flag)
   */
  bool has_changes() const;

  /**
   * @brief fsm_state_changed - true if the fsm state differs between the previous and current status word
   */
  bool fsm_state_changed() const;
  /**
   * @brief get_fsm_state_from - the fsm state of the previous (older) status word
   */
  FSMState get_fsm_state_from() const;
  /**
   * @brief get_fsm_state_to - the fsm state of the current (newer) status word
   */
  FSMState get_fsm_state_to() const;

  /**
   * @brief control_mode_changed - true if the control mode differs between the previous and current status word
   */
  bool control_mode_changed() const;
  /**
   * @brief get_control_mode_from - the control mode of the previous (older) status word
   */
  ControlMode get_control_mode_from() const;
  /**
   * @brief get_control_mode_to - the control mode of the current (newer) status word
   */
  ControlMode get_control_mode_to() const;

  /**
   * @brief get_warnings_raised - warnings that turned on (0 -> 1) going from the previous to the current status word
   */
  const Warnings& get_warnings_raised() const;
  /**
   * @brief get_warnings_cleared - warnings that turned off (1 -> 0) going from the previous to the current status word
   */
  const Warnings& get_warnings_cleared() const;
  /**
   * @brief get_errors_raised - errors that turned on (0 -> 1) going from the previous to the current status word
   */
  const Errors& get_errors_raised() const;
  /**
   * @brief get_errors_cleared - errors that turned off (1 -> 0) going from the previous to the current status word
   */
  const Errors& get_errors_cleared() const;
  /**
   * @brief get_fatals_raised - fatals that turned on (0 -> 1) going from the previous to the current status word
   */
  const Fatals& get_fatals_raised() const;
  /**
   * @brief get_fatals_cleared - fatals that turned off (1 -> 0) going from the previous to the current status word
   */
  const Fatals& get_fatals_cleared() const;

  /**
   * @brief get_from_time - creation timestamp of the previous (older) status word
   */
  const TimeStamp& get_from_time() const;
  /**
   * @brief get_to_time - creation timestamp of the current (newer) status word
   */
  const TimeStamp& get_to_time() const;

private:
  bool changed_{};

  bool fsm_state_changed_{};
  FSMState fsm_state_from_{};
  FSMState fsm_state_to_{};

  bool control_mode_changed_{};
  ControlMode control_mode_from_{};
  ControlMode control_mode_to_{};

  Warnings warnings_raised_{};
  Warnings warnings_cleared_{};
  Errors errors_raised_{};
  Errors errors_cleared_{};
  Fatals fatals_raised_{};
  Fatals fatals_cleared_{};

  TimeStamp from_time_;
  TimeStamp to_time_;
};

std::string to_string(const Warnings& w);
std::string to_string(const Errors& e);
std::string to_string(const Fatals& f);
std::string to_string(const Statusword& sw);
std::string to_string(const StatusEvent& e);

inline std::ostream& operator<<(std::ostream& os, const Warnings& w)
{
  return os << to_string(w);
}

inline std::ostream& operator<<(std::ostream& os, const Errors& e)
{
  return os << to_string(e);
}

inline std::ostream& operator<<(std::ostream& os, const Fatals& f)
{
  return os << to_string(f);
}

inline std::ostream& operator<<(std::ostream& os, const Statusword& sw)
{
  return os << to_string(sw);
}

inline std::ostream& operator<<(std::ostream& os, const StatusEvent& e)
{
  return os << to_string(e);
}

}  // namespace duatic::duadrive_sdk::v1
