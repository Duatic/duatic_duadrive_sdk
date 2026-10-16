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
#include <utility>

#include "duatic_duadrive_sdk/exceptions.hpp"
#include "duatic_duadrive_sdk/v1/duadrive_configuration.hpp"
#include "duatic_duadrive_sdk/v1/duadrive_configuration_interface_base.hpp"

namespace duatic::duadrive_sdk::v1
{
/**
 * @brief DuaDriveConfigurationInterfaceMock - DuaDriveConfigurationInterfaceBase implementation of DuaDriveMock
 *
 * No SDO calls - every read/write is a plain field access, backed by an owned DuaDriveConfiguration for every field
 * that has a slot there, plus a handful of sentinel fields for the identification/firmware/setup/brake/gearbox
 * information DuaDriveConfiguration has no slot for. Only the client side checks DuaDriveConfigurationInterfaceReal
 * performs are mirrored; drive side validation is not modelled.
 */
class DuaDriveConfigurationInterfaceMock final : public DuaDriveConfigurationInterfaceBase
{
public:
  DuaDriveConfigurationInterfaceMock() = default;

  explicit DuaDriveConfigurationInterfaceMock(DuaDriveConfiguration initial_configuration)
    : configuration_(std::move(initial_configuration))
  {
  }

  std::string read_drive_model() override
  {
    return drive_model_;
  }

  std::string read_drive_type() override
  {
    return drive_type_;
  }

  std::string read_drive_serial_number() override
  {
    return drive_serial_number_;
  }

  BoardHardwareIdentification read_hardware_identification() override
  {
    return hardware_identification_;
  }

  std::string read_drive_name() override
  {
    return configuration_.drive_name;
  }

  void write_drive_name(const std::string& name) override
  {
    configuration_.drive_name = name;
  }

  Version read_bootloader_version() override
  {
    return bootloader_version_;
  }

  Version read_firmware_version() override
  {
    return firmware_version_;
  }

  FirmwareInfo read_firmware_build_info() override
  {
    return firmware_build_info_;
  }

  SetupInfo read_firmware_setup_info() override
  {
    return firmware_setup_info_;
  }

  double read_maximum_current() override
  {
    return configuration_.maximum_current;
  }

  void write_maximum_current(const double maximum_current) override
  {
    configuration_.maximum_current = maximum_current;
  }

  double read_maximum_freeze_current() override
  {
    return configuration_.maximum_freeze_current;
  }

  void write_maximum_freeze_current(const double maximum_freeze_current) override
  {
    configuration_.maximum_freeze_current = maximum_freeze_current;
  }

  double read_maximum_joint_torque() override
  {
    return configuration_.maximum_joint_torque;
  }

  void write_maximum_joint_torque(const double maximum_joint_torque) override
  {
    configuration_.maximum_joint_torque = maximum_joint_torque;
  }

  double read_maximum_current_integrator() override
  {
    return configuration_.maximum_current_integrator;
  }

  void write_maximum_current_integrator(const double maximum_integrator) override
  {
    configuration_.maximum_current_integrator = maximum_integrator;
  }

  double read_maximum_torque_integrator() override
  {
    return configuration_.maximum_torque_integrator;
  }

  void write_maximum_torque_integrator(const double maximum_integrator) override
  {
    configuration_.maximum_torque_integrator = maximum_integrator;
  }

  double read_maximum_motor_velocity() override
  {
    return configuration_.maximum_motor_velocity;
  }

  void write_maximum_motor_velocity(const double maximum_motor_velocity) override
  {
    configuration_.maximum_motor_velocity = maximum_motor_velocity;
  }

  Direction read_direction() override
  {
    return configuration_.direction;
  }

  void write_direction(const Direction direction) override
  {
    // Mirrors DuaDriveConfigurationInterfaceReal::write_direction()
    if (direction == Direction::NA) {
      throw DuaDriveConfigurationError("Cannot write 'direction' - Direction::NA is not a valid direction");
    }
    configuration_.direction = direction;
  }

  JointLimits read_soft_position_limits() override
  {
    return configuration_.soft_position_limits;
  }

  void write_soft_position_limits(const JointLimits& limits) override
  {
    configuration_.soft_position_limits = limits;
  }

  JointLimits read_hard_position_limits() override
  {
    return configuration_.hard_position_limits;
  }

  void write_hard_position_limits(const JointLimits& limits) override
  {
    configuration_.hard_position_limits = limits;
  }

  ErrorStateBehavior read_error_state_behavior() override
  {
    return configuration_.error_state_behavior;
  }

  void write_error_state_behavior(const ErrorStateBehavior error) override
  {
    configuration_.error_state_behavior = error;
  }

  BrakeState read_current_brake_state() override
  {
    return current_brake_state_;
  }

  void write_target_brake_state(const BrakeState target_state) override
  {
    ++write_target_brake_state_calls_;
    current_brake_state_ = target_state;
  }

  PidGains read_control_gains(const ControlMode& mode) override;
  void write_control_gains(const ControlMode& mode, const PidGains& gains) override;

  double read_gearbox_ratio() override
  {
    return gearbox_ratio_;
  }

  bool write_configuration_to_flash() override
  {
    return flash_write_result_;
  }

  void write_fan_mode(const FanMode mode) override
  {
    configuration_.fan_mode = mode;
  }

  FanMode read_fan_mode() override
  {
    return configuration_.fan_mode;
  }

  void write_fan_manual_intensity(const uint32_t intensity) override
  {
    configuration_.fan_manual_intensity = intensity;
  }

  uint32_t read_fan_manual_intensity() override
  {
    return configuration_.fan_manual_intensity;
  }

  void write_fan_auto_range(const float lower_temperature, const float upper_temperature) override
  {
    configuration_.fan_auto_range_lower_temperature = lower_temperature;
    configuration_.fan_auto_range_upper_temperature = upper_temperature;
  }

  std::pair<float, float> read_fan_auto_range() override
  {
    return { configuration_.fan_auto_range_lower_temperature, configuration_.fan_auto_range_upper_temperature };
  }

  MotorJointFilterParameters read_motor_joint_filter_parameters() override
  {
    return configuration_.motor_joint_filter_parameters;
  }

  void write_motor_joint_filter_parameters(const MotorJointFilterParameters& params) override
  {
    configuration_.motor_joint_filter_parameters = params;
  }

  FilterParameters read_joint_velocity_for_acceleration_filter_parameters() override
  {
    return configuration_.joint_velocity_for_acceleration_filter_parameters;
  }

  void write_joint_velocity_for_acceleration_filter_parameters(const FilterParameters& params) override
  {
    configuration_.joint_velocity_for_acceleration_filter_parameters = params;
  }

  FilterParameters read_joint_acceleration_filter_parameters() override
  {
    return configuration_.joint_acceleration_filter_parameters;
  }

  void write_joint_acceleration_filter_parameters(const FilterParameters& params) override
  {
    configuration_.joint_acceleration_filter_parameters = params;
  }

  // ---- test-only injection/introspection, not part of DuaDriveConfigurationInterfaceBase ----

  /** @brief the configuration backing the read_* / write_* functions */
  DuaDriveConfiguration& configuration()
  {
    return configuration_;
  }

  const DuaDriveConfiguration& configuration() const
  {
    return configuration_;
  }

  /** @brief set the value returned by read_drive_model() */
  void set_drive_model(std::string value)
  {
    drive_model_ = std::move(value);
  }

  /** @brief set the value returned by read_drive_type() */
  void set_drive_type(std::string value)
  {
    drive_type_ = std::move(value);
  }

  /** @brief set the value returned by read_drive_serial_number() */
  void set_drive_serial_number(std::string value)
  {
    drive_serial_number_ = std::move(value);
  }

  /** @brief set the value returned by read_hardware_identification() */
  void set_hardware_identification(BoardHardwareIdentification value)
  {
    hardware_identification_ = std::move(value);
  }

  /** @brief set the value returned by read_bootloader_version() */
  void set_bootloader_version(Version value)
  {
    bootloader_version_ = value;
  }

  /** @brief set the value returned by read_firmware_version() */
  void set_firmware_version(Version value)
  {
    firmware_version_ = value;
  }

  /** @brief set the value returned by read_firmware_build_info() */
  void set_firmware_build_info(FirmwareInfo value)
  {
    firmware_build_info_ = std::move(value);
  }

  /** @brief set the value returned by read_firmware_setup_info() */
  void set_firmware_setup_info(SetupInfo value)
  {
    firmware_setup_info_ = std::move(value);
  }

  /** @brief set the value returned by read_gearbox_ratio() */
  void set_gearbox_ratio(const double value)
  {
    gearbox_ratio_ = value;
  }

  /** @brief value returned by write_configuration_to_flash() */
  void set_flash_write_result(const bool value)
  {
    flash_write_result_ = value;
  }

  /** @brief number of write_target_brake_state() calls so far */
  int write_target_brake_state_call_count() const
  {
    return write_target_brake_state_calls_;
  }

private:
  DuaDriveConfiguration configuration_{};
  std::string drive_model_{ "DuaDriveMock" };
  std::string drive_type_{ "DuaDriveMock" };
  std::string drive_serial_number_{ "0" };
  BoardHardwareIdentification hardware_identification_{};
  Version bootloader_version_{ 0 };
  Version firmware_version_{ 0 };
  FirmwareInfo firmware_build_info_{};
  SetupInfo firmware_setup_info_{};
  BrakeState current_brake_state_{ BrakeState::Holding };
  double gearbox_ratio_{ 1.0 };
  bool flash_write_result_{ true };
  int write_target_brake_state_calls_{ 0 };
};

}  // namespace duatic::duadrive_sdk::v1
