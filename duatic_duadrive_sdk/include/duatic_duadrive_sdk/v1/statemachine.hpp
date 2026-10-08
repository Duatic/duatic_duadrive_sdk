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

#include <cstdint>
#include <string>
#include <ostream>
#include <unordered_map>

#include "duatic_duadrive_sdk/exceptions.hpp"

namespace duatic::duadrive_sdk::v1
{
/**
 * @brief representation of all state ids as they are in the firmware
 * @note DeviceMissing is an additional state we track in the SDK only
 */
enum class FSMState : uint8_t
{
  Calibrate = 4,
  ColdStart = 1,
  Configure = 3,
  ControlOp = 7,
  DeviceMissing = 11,
  Error = 8,
  Fatal = 9,
  MotorOp = 6,
  MotorPreOp = 10,
  NA = 0,
  Standby = 5,
  WarmStart = 2
};

inline std::string to_string(const FSMState& state)
{
  switch (state) {
    case FSMState::NA:
      return "NA";
    case FSMState::ColdStart:
      return "ColdStart";
    case FSMState::WarmStart:
      return "WarmStart";
    case FSMState::Configure:
      return "Configure";
    case FSMState::Calibrate:
      return "Calibrate";
    case FSMState::Standby:
      return "Standby";
    case FSMState::MotorOp:
      return "MotorOp";
    case FSMState::ControlOp:
      return "ControlOp";
    case FSMState::Error:
      return "Error";
    case FSMState::Fatal:
      return "Fatal";
    case FSMState::MotorPreOp:
      return "MotorPreOp";
    case FSMState::DeviceMissing:
      return "DeviceMissing";
    default:
      return "Unknown";
  }
};

inline std::ostream& operator<<(std::ostream& os, const FSMState& state)
{
  return os << to_string(state);
}

inline FSMState to_FSMState(uint8_t value)
{
  switch (value) {
    case 0:
      return FSMState::NA;
    case 1:
      return FSMState::ColdStart;
    case 2:
      return FSMState::WarmStart;
    case 3:
      return FSMState::Configure;
    case 4:
      return FSMState::Calibrate;
    case 5:
      return FSMState::Standby;
    case 6:
      return FSMState::MotorOp;
    case 7:
      return FSMState::ControlOp;
    case 8:
      return FSMState::Error;
    case 9:
      return FSMState::Fatal;
    case 10:
      return FSMState::MotorPreOp;
    case 11:
      return FSMState::DeviceMissing;
    default:
      throw std::invalid_argument("Invalid FSMState value");
  }
}

enum class ControlWord : uint16_t
{
  NA = 0x00,
  WarmReset = 0x01,
  ClearErrorsToMotorOp = 0x02,
  StandbyToConfigure = 0x03,
  ConfigureToStandby = 0x04,
  CalibrateToConfigure = 0x05,
  ConfigureToCalibrate = 0x06,
  MotorOpToStandby = 0x07,
  StandbyToMotorPreop = 0x08,
  ControlOpToMotorOp = 0x09,
  MotorOpToControlOp = 0x0A,
  ControlOpToStandby = 0x0B,
  ClearErrorsToStandby = 0x0C,
};

inline std::string to_string(const ControlWord& cw)
{
  switch (cw) {
    case ControlWord::NA:
      return "NA";
    case ControlWord::WarmReset:
      return "WarmReset";
    case ControlWord::ClearErrorsToMotorOp:
      return "ClearErrorsToMotorOp";
    case ControlWord::StandbyToConfigure:
      return "StandbyToConfigure";
    case ControlWord::ConfigureToStandby:
      return "ConfigureToStandby";
    case ControlWord::CalibrateToConfigure:
      return "CalibrateToConfigure";
    case ControlWord::ConfigureToCalibrate:
      return "ConfigureToCalibrate";
    case ControlWord::MotorOpToStandby:
      return "MotorOpToStandby";
    case ControlWord::StandbyToMotorPreop:
      return "StandbyToMotorPreop";
    case ControlWord::ControlOpToMotorOp:
      return "ControlOpToMotorOp";
    case ControlWord::MotorOpToControlOp:
      return "MotorOpToControlOp";
    case ControlWord::ControlOpToStandby:
      return "ControlOpToStandby";
    case ControlWord::ClearErrorsToStandby:
      return "ClearErrorsToStandby";
    default:
      return "Unknown";
  }
}

inline std::ostream& operator<<(std::ostream& os, const ControlWord& cw)
{
  return os << to_string(cw);
}

inline ControlWord determine_control_word(const FSMState& current_state, const FSMState& goal_state)
{
  using ST = std::unordered_map<FSMState, ControlWord>;

  static std::unordered_map<FSMState, std::unordered_map<FSMState, ControlWord>> transitions{
    { FSMState::ColdStart, ST{} /*Auto transition into next state*/ },
    { FSMState::Configure, ST{ { FSMState::Calibrate, ControlWord::ConfigureToCalibrate },
                               { FSMState::Standby, ControlWord::ConfigureToStandby },
                               { FSMState::MotorOp, ControlWord::ConfigureToStandby },
                               { FSMState::ControlOp, ControlWord::ConfigureToStandby },
                               { FSMState::WarmStart, ControlWord::WarmReset },
                               { FSMState::Configure, ControlWord::NA } } },
    { FSMState::Calibrate, ST{ { FSMState::Configure, ControlWord::CalibrateToConfigure },
                               { FSMState::Standby, ControlWord::CalibrateToConfigure },
                               { FSMState::MotorOp, ControlWord::CalibrateToConfigure },
                               { FSMState::ControlOp, ControlWord::CalibrateToConfigure },
                               { FSMState::WarmStart, ControlWord::WarmReset },
                               { FSMState::Calibrate, ControlWord::NA } } },
    { FSMState::Standby, ST{ { FSMState::Configure, ControlWord::StandbyToConfigure },
                             { FSMState::Calibrate, ControlWord::StandbyToConfigure },
                             { FSMState::MotorOp, ControlWord::StandbyToMotorPreop },
                             { FSMState::ControlOp, ControlWord::StandbyToMotorPreop },
                             { FSMState::WarmStart, ControlWord::WarmReset },
                             { FSMState::Standby, ControlWord::NA } } },
    { FSMState::MotorPreOp,
      ST{ { FSMState::ControlOp, ControlWord::NA } } /*Note drive does auto transition into MotorOp*/ },
    { FSMState::MotorOp, ST{ { FSMState::Configure, ControlWord::MotorOpToStandby },
                             { FSMState::Standby, ControlWord::MotorOpToStandby },
                             { FSMState::Calibrate, ControlWord::MotorOpToStandby },
                             { FSMState::ControlOp, ControlWord::MotorOpToControlOp },
                             { FSMState::WarmStart, ControlWord::WarmReset },
                             { FSMState::MotorOp, ControlWord::NA } } },
    { FSMState::ControlOp, ST{ { FSMState::Configure, ControlWord::ControlOpToStandby },
                               { FSMState::Standby, ControlWord::ControlOpToStandby },
                               { FSMState::Calibrate, ControlWord::ControlOpToStandby },
                               { FSMState::MotorOp, ControlWord::ControlOpToMotorOp },
                               { FSMState::WarmStart, ControlWord::WarmReset },
                               { FSMState::ControlOp, ControlWord::NA } } },
    { FSMState::Error, ST{ { FSMState::MotorOp, ControlWord::ClearErrorsToMotorOp },
                           { FSMState::Standby, ControlWord::ClearErrorsToStandby },
                           { FSMState::WarmStart, ControlWord::WarmReset } } },
    { FSMState::Fatal, ST{} /*Fatal can only be resolved by drive reboot*/ }
  };
  // In case no goal state has been specified -> dont care
  if (goal_state == FSMState::NA) {
    return ControlWord::NA;
  }

  // 1. determine if current state is even in the map (this should always be the case)
  if (!transitions.contains(current_state)) {
    throw FSMTransitionError("Passed FSM state not found in transition list: " + to_string(current_state));
  }

  const auto& local_transitions = transitions.at(current_state);
  // 2. pickout the right control word
  if (!local_transitions.contains(goal_state)) {
    throw FSMTransitionError("Not transition found for: " + to_string(current_state) + " to: " + to_string(goal_state));
  }

  return local_transitions.at(goal_state);
}

}  // namespace duatic::duadrive_sdk::v1
