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
#include <map>
#include <string>

#include "duatic_duadrive_sdk/v1/configuration_types.hpp"
#include "duatic_duadrive_sdk/v1/control_mode.hpp"
#include "duatic_duadrive_sdk/v1/duadrive_configuration_interface_base.hpp"

namespace duatic::duadrive_sdk::v1
{
/**
 * @brief DuaDriveConfiguration - plain-data representation of a drive's full configuration.
 */
struct DuaDriveConfiguration
{
  /** @brief user configurable name */
  std::string drive_name{};

  /** @brief maximum current in [A] */
  double maximum_current{};

  /** @brief maximum current for freeze mode in [A] */
  double maximum_freeze_current{};

  /** @brief maximum torque on joint side in [Nm] that the drive is allowed to produce */
  double maximum_joint_torque{};

  /** @brief maximum value of the current controller integrator [A] */
  double maximum_current_integrator{};

  /**
   * @brief maximum value of any integrator that corresponds to a physical torque [Nm]
   * used in almost all modes apart from Current and JointTorque
   */
  double maximum_torque_integrator{};

  /** @brief maximum allowed velocity of the motor in [rad/s] */
  double maximum_motor_velocity{};

  /** @brief direction - determine positive / negative turning direction */
  Direction direction{ Direction::NA };

  /** @brief soft position limits - point where the drive goes into error mode and freezes */
  JointLimits soft_position_limits{};

  /** @brief hard position limits - point where the drive goes into fatal mode */
  JointLimits hard_position_limits{};

  /** @brief error state behavior - what shall the drive do when it enters error state */
  ErrorStateBehavior error_state_behavior{ ErrorStateBehavior::Freeze };

  /** @brief per-control-mode PID gains */
  std::map<ControlMode, PidGains> control_gains;

  /** @brief integrated fan configuration */
  FanMode fan_mode{ FanMode::Auto };

  /** @brief target intensity in manual mode */
  uint32_t fan_manual_intensity{};

  /** @brief lower end of the temperature range over which FanMode::Auto scales the fan intensity [°C] */
  float fan_auto_range_lower_temperature{};
  /** @brief upper end of the temperature range over which FanMode::Auto scales the fan intensity [°C] */
  float fan_auto_range_upper_temperature{};

  /** @brief Direct-drive motor/joint encoder alpha filters. */
  MotorJointFilterParameters motor_joint_filter_parameters;

  /** @brief Joint velocity used for acceleration estimation. */
  FilterParameters joint_velocity_for_acceleration_filter_parameters;

  /** @brief Joint acceleration. */
  FilterParameters joint_acceleration_filter_parameters;

  bool operator==(const DuaDriveConfiguration& other) const;
  bool operator!=(const DuaDriveConfiguration& other) const;
};

/**
 * @brief read_configuration_from_drive - read the full drive configuration via SDO calls
 * @param interface - configuration interface of the drive to read from
 * @return a DuaDriveConfiguration populated from the drive's current configuration
 * @throws propagates whatever the underlying DuaDriveConfigurationInterfaceBase read_*() calls throw
 */
DuaDriveConfiguration read_configuration_from_drive(DuaDriveConfigurationInterfaceBase& interface);

/**
 * @brief write_configuration_to_drive - write a full drive configuration via SDO calls
 * @param interface - configuration interface of the drive to write to
 * @param configuration - the configuration to apply
 * @throws DuaDriveConfigurationError before anything is written if the direction is Direction::NA (e.g. read from
 * a drive without configured direction)
 * @throws propagates whatever the underlying DuaDriveConfigurationInterfaceBase write_*() calls throw
 * @note the configuration is written field by field and is not atomic - in case of an error the drive might be left
 * with a partially applied configuration
 * @note the configuration is only applied to the drive's RAM. Call
 * DuaDriveConfigurationInterfaceBase::write_configuration_to_flash() to persist it
 */
void write_configuration_to_drive(DuaDriveConfigurationInterfaceBase& interface,
                                  const DuaDriveConfiguration& configuration);
}  // namespace duatic::duadrive_sdk::v1
