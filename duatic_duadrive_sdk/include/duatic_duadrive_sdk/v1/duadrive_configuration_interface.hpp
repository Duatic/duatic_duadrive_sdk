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
#include <memory>
#include <utility>

#include <duatic_message_logger/log.hpp>
#include <duatic_ethercat_interface/ethercat_interface.hpp>

#include "duatic_duadrive_sdk/v1/object_dictionary_static.hpp"
#include "duatic_duadrive_sdk/v1/version.hpp"
#include "duatic_duadrive_sdk/v1/configuration_types.hpp"
#include "duatic_duadrive_sdk/v1/control_mode.hpp"

namespace duatic::duadrive_sdk::v1
{
/**
 * @brief DuaDriveConfigurationInterface - Contains all set/get function that do SDO calls
 */
class DuaDriveConfigurationInterface
{
public:
  DuaDriveConfigurationInterface(message_logger::Logger& logger,
                                 std::shared_ptr<ethercat_interface::EthercatDevice> ethercat_device)
    : logger_(logger), ethercat_device_(ethercat_device)
  {
  }
  // Holds a reference to the logger of the owning DuaDrive - copying it out would allow it to outlive the drive
  DuaDriveConfigurationInterface(const DuaDriveConfigurationInterface&) = delete;
  DuaDriveConfigurationInterface& operator=(const DuaDriveConfigurationInterface&) = delete;

  // model identification of the drive
  std::string read_drive_model();
  std::string read_drive_type();
  // unique serial number
  std::string read_drive_serial_number();
  // unique identification of used drive hardware
  BoardHardwareIdentification read_hardware_identification();

  // user configurable name
  std::string read_drive_name();
  void write_drive_name(const std::string& name);

  // Information about the currently programmed firmware
  Version read_bootloader_version();
  Version read_firmware_version();
  FirmwareInfo read_firmware_build_info();
  // Information about the initial setup
  SetupInfo read_firmware_setup_info();

  // actual configuration section

  // maximum current in [A]
  double read_maximum_current();
  void write_maximum_current(const double maximum_current);

  // maximum current for freeze mode in [A]
  double read_maximum_freeze_current();
  void write_maximum_freeze_current(const double maximum_freeze_current);

  // maximum torque on joint side in [Nm] that the drive is allowed to produce
  double read_maximum_joint_torque();
  void write_maximum_joint_torque(const double maximum_joint_torque);

  // maximum value of the current controller integrator [A]
  double read_maximum_current_integrator();
  void write_maximum_current_integrator(const double maximum_integrator);

  // maximum value of any integrator that corresponds to a physical torque [Nm]
  // used in almost all modes apart from Current and JointTorque
  double read_maximum_torque_integrator();
  void write_maximum_torque_integrator(const double maximum_integrator);

  // maximum allowed velocity of the motor in [rad/s]
  double read_maximum_motor_velocity();
  void write_maximum_motor_velocity(const double maximum_motor_velocity);

  // direction - determine positive / negative turning direction
  Direction read_direction();
  void write_direction(const Direction direction);

  // soft position limits - point where the drive goes into error mode and freezes
  JointLimits read_soft_position_limits();
  void write_soft_position_limits(const JointLimits& limits);

  // hard position limits - point where the drive goes into fatal mode
  JointLimits read_hard_position_limits();
  void write_hard_position_limits(const JointLimits& limits);

  // error state behavior - what shall the drive do when it enters error state
  ErrorStateBehavior read_error_state_behavior();
  void write_error_state_behavior(const ErrorStateBehavior error);

  // state of the brake
  BrakeState read_current_brake_state();
  void write_target_brake_state(const BrakeState target_state);

  // access gains for the different control modes
  PidGains read_control_gains(const ControlMode& mode);
  void write_control_gains(const ControlMode& mode, const PidGains& gains);

  // read the currently configured gearbox ratio
  double read_gearbox_ratio();

  // write the currently active configuration to flash
  bool write_configuration_to_flash();

  // integrated fan configuration
  void write_fan_mode(const FanMode mode);
  FanMode read_fan_mode();

  // target intensity in manual mode
  void write_fan_manual_intensity(const uint32_t intensity);
  uint32_t read_fan_manual_intensity();

  // range in auto mode for selecting intensity
  void write_fan_auto_range(const float lower_temperature, const float upper_temperature);
  std::pair<float, float> read_fan_auto_range();

  // Sensor-estimation filter configuration - one dedicated read/write pair per signal, since each

  // Direct-drive motor/joint encoder alpha filters.
  MotorJointFilterParameters read_motor_joint_filter_parameters();
  void write_motor_joint_filter_parameters(const MotorJointFilterParameters& params);

  // Joint velocity used for acceleration estimation.
  FilterParameters read_joint_velocity_for_acceleration_filter_parameters();
  void write_joint_velocity_for_acceleration_filter_parameters(const FilterParameters& params);

  // Joint acceleration.
  FilterParameters read_joint_acceleration_filter_parameters();
  void write_joint_acceleration_filter_parameters(const FilterParameters& params);

private:
  message_logger::Logger& logger_;
  std::shared_ptr<ethercat_interface::EthercatDevice> ethercat_device_;
};
}  // namespace duatic::duadrive_sdk::v1
