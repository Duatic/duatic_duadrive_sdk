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
#include <stdexcept>
#include <string>
#include <iostream>
#include <unordered_map>
#include <variant>

#include "duatic_duadrive_sdk/math_utils.hpp"

#include "duatic_duadrive_sdk/v1/control_mode.hpp"
#include "duatic_duadrive_sdk/v1/object_dictionary_static.hpp"
#include "duatic_duadrive_sdk/v1/version.hpp"

namespace duatic::duadrive_sdk::v1
{
/**
 * @brief representation of a set of joint limits
 */
struct JointLimits
{
  double lower;
  double upper;

  bool operator==(const JointLimits& o) const
  {
    return math::is_close(lower, o.lower) && math::is_close(upper, o.upper);
  }

  bool operator!=(const JointLimits& o) const
  {
    return !(*this == o);
  }
};

/**
 * @brief optional features the firmware was built with (one bit each)
 */
struct FirmwareCapabilities
{
  uint32_t experimental : 1;
  uint32_t async_spi : 1;
  uint32_t async_i2c : 1;
  uint32_t watchdog : 1;
  uint32_t shunt_05 : 1;
  uint32_t timing_measurements : 1;
  uint32_t fieldweakening : 1;
};

static_assert(sizeof(FirmwareCapabilities) == sizeof(uint32_t));

/**
 * @brief Information about the currently programmed firmware
 */
struct FirmwareInfo
{
  Version version{ 0 };
  std::string build_date = "";
  std::string git_tag = "";
  std::string git_hash = "";
  FirmwareCapabilities capabilities;
};

/**
 * @brief Information about the initial setup
 */
struct SetupInfo
{
  std::string programmed_version;   // Initially programmed version
  std::string programmed_git_tag;   // Initially programmed git tag
  std::string programmed_git_hash;  // Initially programmed git hash
  std::string programmed_date;      // Date the drive was initially  programmed
};

/**
 * @brief unique ids of several hardware components
 * These ids allwo to uniquely identify the components inside a drive
 */
struct BoardHardwareIdentification
{
  std::string id_logic_board;
  std::string id_power_board;
  std::string id_connector_board;
};

/**
 * @brief Configure positive direction of the drive
 */
enum class Direction : int
{
  CW = 1,
  NA = 0,
  CCW = -1
};
/**
 * @brief Desired behavior when the drives enters error state
 */
enum class ErrorStateBehavior
{
  Freeze = 0,
  Disable = 1
};

/**
 * @brief state of the motor brake
 */
enum class BrakeState
{
  /** @brief brake applied */
  Engaged = 0,
  /** @brief brake coil fully energized to release the brake */
  Excited = 1,
  /** @brief brake kept released with reduced current - switch to it after Excited */
  Holding = 2
};

/**
 * @brief gains of a PID controller
 */
struct PidGains
{
  double p;
  double i;
  double d;

  bool operator==(const PidGains& o) const
  {
    return math::is_close(p, o.p) && math::is_close(i, o.i) && math::is_close(d, o.d);
  }

  bool operator!=(const PidGains& o) const
  {
    return !(*this == o);
  }
};

/**
 * @brief maps each ControlMode that has a PID-gains SDO entry onto its object dictionary index.
 * Used by DuaDriveConfigurationInterfaceReal::read_control_gains()/write_control_gains(). ControlMode
 * values not present here (Disable, Freeze, TimingBenchmark, NA) have no gains and throw
 * DuaDriveAccessError if queried.
 */
inline const std::unordered_map<ControlMode, ethercat_interface::SDOIndex> control_mode_to_index{
  { ControlMode::Current, od::GainsCurrentCtrlId },
  // ControlMode::MotorPosition is intentionally absent - not implemented on the motor side.
  { ControlMode::MotorVelocity, od::GainsMotorVelocityCtrlId },
  { ControlMode::JointPosition, od::GainsJointPositionCtrlId },
  { ControlMode::JointPositionTorque, od::GainsJointPositionCtrlId },
  { ControlMode::JointVelocity, od::GainsJointVelocityCtrlId },
  { ControlMode::JointTorque, od::GainsJointTorqueCtrlId },
  { ControlMode::JointPositionVelocity, od::GainsJointPositionVelocityCtrlId },
  { ControlMode::JointPositionVelocityTorque, od::GainsJointPositionVelocityTorqueCtrlId },
  { ControlMode::JointPositionVelocityTorquePidGains, od::GainsJointPositionVelocityTorquePidGainsCtrlId }
};

/**
 * @brief operation mode of the integrated fan
 */
enum class FanMode : uint32_t
{
  Off = 0,
  /** @brief intensity scales with the temperature, see write_fan_auto_range() */
  Auto = 1,
  /** @brief fixed intensity, see write_fan_manual_intensity() */
  Manual = 2
};

/**
 * @brief Selects a filter to be disabled. Carries no data - passing this to one of
 * DuaDriveConfigurationInterfaceReal's write_*_filter_parameters() methods is what selects "disabled"
 * rather than a special-cased enum value.
 */
struct DisableFilterParameters
{
};

/**
 * @brief Kalman-filter tuning parameters, for
 * DuaDriveConfigurationInterfaceReal::write_joint_velocity_for_acceleration_filter_parameters()/
 * write_joint_acceleration_filter_parameters(). Not applicable to the direct-drive motor/joint
 * encoder filters - see EncoderAlphaFilterParameters instead.
 */
struct KalmanFilterParameters
{
  double noise_variance{};
  double lambda_squared{};
  double gamma{};
};

/**
 * @brief Tuning for the shared first-order low-pass filter mode
 */
struct LowPassFilterParameters
{
  double alpha{};
};

/**
 * @brief Independent alpha-filter coefficients for motor/joint encoder position/velocity
 */
struct EncoderAlphaFilterParameters
{
  double motor_encoder_position_alpha{};
  double joint_encoder_position_alpha{};
  double joint_encoder_velocity_alpha{};
  double motor_encoder_velocity_alpha{};
};

using FilterParameters = std::variant<DisableFilterParameters, KalmanFilterParameters, LowPassFilterParameters>;

using MotorJointFilterParameters = std::variant<DisableFilterParameters, EncoderAlphaFilterParameters>;

/**
 * @brief Behavior of the SDK at shutdown
 */
enum class SDKShutdownBehavior
{
  None,
  EngageBrakes,
};

inline std::string to_string(Direction d)
{
  switch (d) {
    case Direction::CW:
      return "CW";
    case Direction::NA:
      return "NA";
    case Direction::CCW:
      return "CCW";
    default:
      return "Unknown";
  }
}

/**
 * @brief parse a Direction from its name
 * @param name - the name as returned by to_string()
 * @return the parsed Direction
 * @throws std::invalid_argument if \a name is no valid Direction
 */
inline Direction direction_from_string(const std::string& name)
{
  if (name == "CW") {
    return Direction::CW;
  } else if (name == "NA") {
    return Direction::NA;
  } else if (name == "CCW") {
    return Direction::CCW;
  }
  throw std::invalid_argument("Invalid Direction name");
}

inline std::ostream& operator<<(std::ostream& os, Direction d)
{
  return os << to_string(d);
}

inline std::string to_string(ErrorStateBehavior e)
{
  switch (e) {
    case ErrorStateBehavior::Freeze:
      return "Freeze";
    case ErrorStateBehavior::Disable:
      return "Disable";
    default:
      return "Unknown";
  }
}

/**
 * @brief parse an ErrorStateBehavior from its name
 * @param name - the name as returned by to_string()
 * @return the parsed ErrorStateBehavior
 * @throws std::invalid_argument if \a name is no valid ErrorStateBehavior
 */
inline ErrorStateBehavior error_state_behavior_from_string(const std::string& name)
{
  if (name == "Freeze") {
    return ErrorStateBehavior::Freeze;
  } else if (name == "Disable") {
    return ErrorStateBehavior::Disable;
  }
  throw std::invalid_argument("Invalid ErrorStateBehavior name");
}

inline std::ostream& operator<<(std::ostream& os, ErrorStateBehavior e)
{
  return os << to_string(e);
}

inline std::string to_string(FanMode m)
{
  switch (m) {
    case FanMode::Off:
      return "Off";
    case FanMode::Auto:
      return "Auto";
    case FanMode::Manual:
      return "Manual";
    default:
      return "Unknown";
  }
}

/**
 * @brief parse a FanMode from its name
 * @param name - the name as returned by to_string()
 * @return the parsed FanMode
 * @throws std::invalid_argument if \a name is no valid FanMode
 */
inline FanMode fan_mode_from_string(const std::string& name)
{
  if (name == "Off") {
    return FanMode::Off;
  } else if (name == "Auto") {
    return FanMode::Auto;
  } else if (name == "Manual") {
    return FanMode::Manual;
  }
  throw std::invalid_argument("Invalid FanMode name");
}

inline std::ostream& operator<<(std::ostream& os, FanMode m)
{
  return os << to_string(m);
}

inline std::ostream& operator<<(std::ostream& os, BrakeState b)
{
  switch (b) {
    case BrakeState::Engaged:
      return os << "Engaged";
    case BrakeState::Excited:
      return os << "Excited";
    case BrakeState::Holding:
      return os << "Holding";
    default:
      return os << "Unknown(" << static_cast<int>(b) << ")";
  }
}

inline std::ostream& operator<<(std::ostream& os, const PidGains& g)
{
  return os << "PidGains{p=" << g.p << ", i=" << g.i << ", d=" << g.d << "}";
}

inline std::ostream& operator<<(std::ostream& os, const DisableFilterParameters&)
{
  return os << "DisableFilterParameters{}";
}

inline std::ostream& operator<<(std::ostream& os, const KalmanFilterParameters& p)
{
  return os << "KalmanFilterParameters{noise_variance=" << p.noise_variance << ", lambda_squared=" << p.lambda_squared
            << ", gamma=" << p.gamma << "}";
}

inline std::ostream& operator<<(std::ostream& os, const LowPassFilterParameters& p)
{
  return os << "LowPassFilterParameters{alpha=" << p.alpha << "}";
}

inline std::ostream& operator<<(std::ostream& os, const EncoderAlphaFilterParameters& p)
{
  return os << "EncoderAlphaFilterParameters{motor_encoder_position_alpha=" << p.motor_encoder_position_alpha
            << ", joint_encoder_position_alpha=" << p.joint_encoder_position_alpha
            << ", joint_encoder_velocity_alpha=" << p.joint_encoder_velocity_alpha
            << ", motor_encoder_velocity_alpha=" << p.motor_encoder_velocity_alpha << "}";
}

}  // namespace duatic::duadrive_sdk::v1
