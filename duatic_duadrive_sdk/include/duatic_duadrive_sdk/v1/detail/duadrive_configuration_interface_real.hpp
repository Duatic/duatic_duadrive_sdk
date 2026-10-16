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

#include "duatic_duadrive_sdk/v1/duadrive_configuration_interface_base.hpp"
#include "duatic_duadrive_sdk/v1/object_dictionary_static.hpp"
#include "duatic_duadrive_sdk/v1/version.hpp"
#include "duatic_duadrive_sdk/v1/configuration_types.hpp"
#include "duatic_duadrive_sdk/v1/control_mode.hpp"

namespace duatic::duadrive_sdk::v1
{
/**
 * @brief DuaDriveConfigurationInterfaceReal - DuaDriveConfigurationInterfaceBase implementation which performs the
 * actual SDO calls on a DuaDriveReal
 */
class DuaDriveConfigurationInterfaceReal final : public DuaDriveConfigurationInterfaceBase
{
public:
  /**
   * @brief construct the configuration interface of a DuaDriveReal
   * @param logger - logger of the owning DuaDriveReal, must outlive this object
   * @param ethercat_device - device the SDO calls are performed on
   */
  DuaDriveConfigurationInterfaceReal(message_logger::Logger& logger,
                                     std::shared_ptr<ethercat_interface::EthercatDevice> ethercat_device)
    : logger_(logger), ethercat_device_(ethercat_device)
  {
  }

  // Holds a reference to the logger of the owning DuaDriveReal - copying it out would allow it to outlive the drive
  DuaDriveConfigurationInterfaceReal(const DuaDriveConfigurationInterfaceReal&) = delete;
  DuaDriveConfigurationInterfaceReal& operator=(const DuaDriveConfigurationInterfaceReal&) = delete;

  std::string read_drive_model() override;
  std::string read_drive_type() override;
  std::string read_drive_serial_number() override;
  BoardHardwareIdentification read_hardware_identification() override;

  std::string read_drive_name() override;
  void write_drive_name(const std::string& name) override;

  Version read_bootloader_version() override;
  Version read_firmware_version() override;
  FirmwareInfo read_firmware_build_info() override;
  SetupInfo read_firmware_setup_info() override;

  double read_maximum_current() override;
  void write_maximum_current(const double maximum_current) override;

  double read_maximum_freeze_current() override;
  void write_maximum_freeze_current(const double maximum_freeze_current) override;

  double read_maximum_joint_torque() override;
  void write_maximum_joint_torque(const double maximum_joint_torque) override;

  double read_maximum_current_integrator() override;
  void write_maximum_current_integrator(const double maximum_integrator) override;

  double read_maximum_torque_integrator() override;
  void write_maximum_torque_integrator(const double maximum_integrator) override;

  double read_maximum_motor_velocity() override;
  void write_maximum_motor_velocity(const double maximum_motor_velocity) override;

  Direction read_direction() override;
  void write_direction(const Direction direction) override;

  JointLimits read_soft_position_limits() override;
  void write_soft_position_limits(const JointLimits& limits) override;

  JointLimits read_hard_position_limits() override;
  void write_hard_position_limits(const JointLimits& limits) override;

  ErrorStateBehavior read_error_state_behavior() override;
  void write_error_state_behavior(const ErrorStateBehavior error) override;

  BrakeState read_current_brake_state() override;
  void write_target_brake_state(const BrakeState target_state) override;

  PidGains read_control_gains(const ControlMode& mode) override;
  void write_control_gains(const ControlMode& mode, const PidGains& gains) override;

  double read_gearbox_ratio() override;

  bool write_configuration_to_flash() override;

  void write_fan_mode(const FanMode mode) override;
  FanMode read_fan_mode() override;

  void write_fan_manual_intensity(const uint32_t intensity) override;
  uint32_t read_fan_manual_intensity() override;

  void write_fan_auto_range(const float lower_temperature, const float upper_temperature) override;
  std::pair<float, float> read_fan_auto_range() override;

  MotorJointFilterParameters read_motor_joint_filter_parameters() override;
  void write_motor_joint_filter_parameters(const MotorJointFilterParameters& params) override;

  FilterParameters read_joint_velocity_for_acceleration_filter_parameters() override;
  void write_joint_velocity_for_acceleration_filter_parameters(const FilterParameters& params) override;

  FilterParameters read_joint_acceleration_filter_parameters() override;
  void write_joint_acceleration_filter_parameters(const FilterParameters& params) override;

private:
  message_logger::Logger& logger_;
  std::shared_ptr<ethercat_interface::EthercatDevice> ethercat_device_;
};
}  // namespace duatic::duadrive_sdk::v1
