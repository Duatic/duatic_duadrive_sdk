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
#include <stdexcept>

namespace duatic::duadrive_sdk::v1
{

/**
 * @brief control modes of the drive, selected by the type of the staged Command
 */
enum class ControlMode : uint8_t
{
  Current = 3,
  JointPositionTorque = 16,
  Disable = 2,
  Freeze = 1,
  JointPosition = 8,
  JointPositionVelocity = 11,
  JointPositionVelocityTorque = 12,
  JointPositionVelocityTorquePidGains = 13,
  JointTorque = 10,
  JointVelocity = 9,
  MotorPosition = 4,
  MotorVelocity = 5,
  TimingBenchmark = 17,
  /// Reported by the drive while it runs a calibration; cannot be commanded
  Stepper = 14,
  /// Reported by the drive while it runs a calibration; cannot be commanded
  Calibration = 15,
  NA = 0
};

inline std::string to_string(const ControlMode& mode)
{
  switch (mode) {
    case ControlMode::Current:
      return "Current";
    case ControlMode::JointPositionTorque:
      return "JointPositionTorque";
    case ControlMode::Disable:
      return "Disable";
    case ControlMode::Freeze:
      return "Freeze";
    case ControlMode::JointPosition:
      return "JointPosition";
    case ControlMode::JointPositionVelocity:
      return "JointPositionVelocity";
    case ControlMode::JointPositionVelocityTorque:
      return "JointPositionVelocityTorque";
    case ControlMode::JointPositionVelocityTorquePidGains:
      return "JointPositionVelocityTorquePidGains";
    case ControlMode::JointTorque:
      return "JointTorque";
    case ControlMode::JointVelocity:
      return "JointVelocity";
    case ControlMode::MotorPosition:
      return "MotorPosition";
    case ControlMode::MotorVelocity:
      return "MotorVelocity";
    case ControlMode::TimingBenchmark:
      return "TimingBenchmark";
    case ControlMode::Stepper:
      return "Stepper";
    case ControlMode::Calibration:
      return "Calibration";
    case ControlMode::NA:
      return "NA";
    default:
      return "Unknown";
  }
}

inline std::ostream& operator<<(std::ostream& os, const ControlMode& mode)
{
  os << to_string(mode);
  return os;
}

/**
 * @brief parse a ControlMode from its name
 * @param name - the name as returned by to_string()
 * @return the parsed ControlMode
 * @throws std::invalid_argument if \a name is no valid ControlMode
 */
inline ControlMode control_mode_from_string(const std::string& name)
{
  if (name == "Current") {
    return ControlMode::Current;
  } else if (name == "JointPositionTorque") {
    return ControlMode::JointPositionTorque;
  } else if (name == "Disable") {
    return ControlMode::Disable;
  } else if (name == "Freeze") {
    return ControlMode::Freeze;
  } else if (name == "JointPosition") {
    return ControlMode::JointPosition;
  } else if (name == "JointPositionVelocity") {
    return ControlMode::JointPositionVelocity;
  } else if (name == "JointPositionVelocityTorque") {
    return ControlMode::JointPositionVelocityTorque;
  } else if (name == "JointPositionVelocityTorquePidGains") {
    return ControlMode::JointPositionVelocityTorquePidGains;
  } else if (name == "JointTorque") {
    return ControlMode::JointTorque;
  } else if (name == "JointVelocity") {
    return ControlMode::JointVelocity;
  } else if (name == "MotorPosition") {
    return ControlMode::MotorPosition;
  } else if (name == "MotorVelocity") {
    return ControlMode::MotorVelocity;
  } else if (name == "TimingBenchmark") {
    return ControlMode::TimingBenchmark;
  } else if (name == "Stepper") {
    return ControlMode::Stepper;
  } else if (name == "Calibration") {
    return ControlMode::Calibration;
  } else if (name == "NA") {
    return ControlMode::NA;
  }
  throw std::invalid_argument("Invalid ControlMode name");
}

/**
 * @brief convert a raw control mode id into a ControlMode
 * @param value - the raw control mode id
 * @return the ControlMode
 * @throws std::invalid_argument if \a value is no valid ControlMode
 */
inline constexpr ControlMode to_control_mode(uint8_t value)
{
  switch (value) {
    case 0:
      return ControlMode::NA;
    case 1:
      return ControlMode::Freeze;
    case 2:
      return ControlMode::Disable;
    case 3:
      return ControlMode::Current;
    case 4:
      return ControlMode::MotorPosition;
    case 5:
      return ControlMode::MotorVelocity;
    case 8:
      return ControlMode::JointPosition;
    case 9:
      return ControlMode::JointVelocity;
    case 10:
      return ControlMode::JointTorque;
    case 11:
      return ControlMode::JointPositionVelocity;
    case 12:
      return ControlMode::JointPositionVelocityTorque;
    case 13:
      return ControlMode::JointPositionVelocityTorquePidGains;
    case 14:
      return ControlMode::Stepper;
    case 15:
      return ControlMode::Calibration;
    case 16:
      return ControlMode::JointPositionTorque;
    case 17:
      return ControlMode::TimingBenchmark;
    default:
      throw std::invalid_argument("Invalid ControlMode value");
  }
}

}  // namespace duatic::duadrive_sdk::v1
