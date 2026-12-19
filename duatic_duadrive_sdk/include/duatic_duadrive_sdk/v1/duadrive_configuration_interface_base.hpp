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
#include <utility>

#include "duatic_duadrive_sdk/v1/version.hpp"
#include "duatic_duadrive_sdk/v1/configuration_types.hpp"
#include "duatic_duadrive_sdk/v1/control_mode.hpp"

namespace duatic::duadrive_sdk::v1
{
/**
 * @brief DuaDriveConfigurationInterfaceBase - abstract configuration / information access of a DuaDrive
 *
 * Implemented by the SDO backed DuaDriveConfigurationInterfaceReal, by DuaDriveConfigurationInterfaceMock and by
 * external implementations (e.g. simulations). Code written against `DuaDriveConfigurationInterfaceBase&` (e.g.
 * read_configuration_from_drive()/write_configuration_to_drive()) works with all of them.
 * @note on a real drive every call is a blocking SDO access - do not use it from a realtime loop
 * @note writes only change the drive's RAM - call write_configuration_to_flash() to persist them
 * @note all functions throw DuaDriveAccessError if the access fails, DuaDriveObjectNotFoundError (a
 * DuaDriveAccessError) if the drive's firmware does not have the accessed object. On a real drive the exceptions of
 * duatic_ecat_interface (e.g. an SDO size mismatch or an uninitialized bus) propagate unchanged.
 */
class DuaDriveConfigurationInterfaceBase
{
public:
  virtual ~DuaDriveConfigurationInterfaceBase() = default;

  /**
   * @brief read the model identification of the drive
   */
  virtual std::string read_drive_model() = 0;
  /**
   * @brief read the type identification of the drive
   */
  virtual std::string read_drive_type() = 0;
  /**
   * @brief read the unique serial number of the drive
   * @return the serial number, or an empty string if it was never programmed
   * @throws DuaDriveAccessError if the stored serial number contains non-printable characters
   */
  virtual std::string read_drive_serial_number() = 0;
  /**
   * @brief read the unique identification of the used drive hardware
   */
  virtual BoardHardwareIdentification read_hardware_identification() = 0;

  /**
   * @brief read the user configurable drive name
   * @return the drive name, or an empty string if it was never set
   * @throws DuaDriveAccessError if the stored drive name contains non-printable characters
   */
  virtual std::string read_drive_name() = 0;
  /**
   * @brief write the user configurable drive name
   * @param name - the new drive name
   */
  virtual void write_drive_name(const std::string& name) = 0;

  /**
   * @brief read the version of the currently programmed bootloader
   */
  virtual Version read_bootloader_version() = 0;
  /**
   * @brief read the version of the currently programmed firmware
   */
  virtual Version read_firmware_version() = 0;
  /**
   * @brief read build information and capabilities of the currently programmed firmware
   */
  virtual FirmwareInfo read_firmware_build_info() = 0;
  /**
   * @brief read information about the initial (factory) setup
   */
  virtual SetupInfo read_firmware_setup_info() = 0;

  // actual configuration section

  /**
   * @brief read the maximum current [A]
   */
  virtual double read_maximum_current() = 0;
  /**
   * @brief write the maximum current [A]
   * @param maximum_current - the new maximum current [A]
   */
  virtual void write_maximum_current(const double maximum_current) = 0;

  /**
   * @brief read the maximum current in freeze mode [A]
   */
  virtual double read_maximum_freeze_current() = 0;
  /**
   * @brief write the maximum current in freeze mode [A]
   * @param maximum_freeze_current - the new maximum current in freeze mode [A]
   */
  virtual void write_maximum_freeze_current(const double maximum_freeze_current) = 0;

  /**
   * @brief read the maximum joint side torque the drive is allowed to produce [Nm]
   */
  virtual double read_maximum_joint_torque() = 0;
  /**
   * @brief write the maximum joint side torque the drive is allowed to produce [Nm]
   * @param maximum_joint_torque - the new maximum joint side torque the drive is allowed to produce [Nm]
   */
  virtual void write_maximum_joint_torque(const double maximum_joint_torque) = 0;

  /**
   * @brief read the maximum value of the current controller integrator [A]
   */
  virtual double read_maximum_current_integrator() = 0;
  /**
   * @brief write the maximum value of the current controller integrator [A]
   * @param maximum_integrator - the new maximum value of the current controller integrator [A]
   */
  virtual void write_maximum_current_integrator(const double maximum_integrator) = 0;

  /**
   * @brief read the maximum value of any torque integrator [Nm]
   * @note used in all control modes apart from Current and JointTorque
   */
  virtual double read_maximum_torque_integrator() = 0;
  /**
   * @brief write the maximum value of any torque integrator [Nm]
   * @param maximum_integrator - the new maximum torque integrator value [Nm]
   * @note used in all control modes apart from Current and JointTorque
   */
  virtual void write_maximum_torque_integrator(const double maximum_integrator) = 0;

  /**
   * @brief read the maximum allowed motor velocity [rad/s]
   */
  virtual double read_maximum_motor_velocity() = 0;
  /**
   * @brief write the maximum allowed motor velocity [rad/s]
   * @param maximum_motor_velocity - the new maximum allowed motor velocity [rad/s]
   */
  virtual void write_maximum_motor_velocity(const double maximum_motor_velocity) = 0;

  /**
   * @brief read the positive turning direction
   */
  virtual Direction read_direction() = 0;
  /**
   * @brief write the positive turning direction
   * @param direction - the new positive turning direction
   * @throws DuaDriveConfigurationError for Direction::NA
   */
  virtual void write_direction(const Direction direction) = 0;

  /**
   * @brief read the soft position limits [rad]
   * @note leaving them puts the drive into Error (see ErrorStateBehavior)
   */
  virtual JointLimits read_soft_position_limits() = 0;
  /**
   * @brief write the soft position limits [rad]
   * @param limits - the new soft position limits [rad]
   * @note leaving them puts the drive into Error (see ErrorStateBehavior)
   */
  virtual void write_soft_position_limits(const JointLimits& limits) = 0;

  /**
   * @brief read the hard position limits [rad]
   * @note leaving them puts the drive into Fatal
   */
  virtual JointLimits read_hard_position_limits() = 0;
  /**
   * @brief write the hard position limits [rad]
   * @param limits - the new hard position limits [rad]
   * @note leaving them puts the drive into Fatal
   */
  virtual void write_hard_position_limits(const JointLimits& limits) = 0;

  /**
   * @brief read the behavior of the drive when it enters the Error state
   */
  virtual ErrorStateBehavior read_error_state_behavior() = 0;
  /**
   * @brief write the behavior of the drive when it enters the Error state
   * @param error - the new behavior of the drive when it enters the Error state
   */
  virtual void write_error_state_behavior(const ErrorStateBehavior error) = 0;

  /**
   * @brief read the current state of the brake
   */
  virtual BrakeState read_current_brake_state() = 0;
  /**
   * @brief request a brake state
   * @param target_state - the requested brake state
   * @note to release the brake write BrakeState::Excited, then BrakeState::Holding once it is released
   */
  virtual void write_target_brake_state(const BrakeState target_state) = 0;

  /**
   * @brief read the controller gains of a control mode
   * @param mode - the control mode
   * @throws DuaDriveAccessError if \a mode has no gains (see control_mode_to_index)
   */
  virtual PidGains read_control_gains(const ControlMode& mode) = 0;
  /**
   * @brief write the controller gains of a control mode
   * @param mode - the control mode
   * @param gains - the new gains of \a mode
   * @throws DuaDriveAccessError if \a mode has no gains (see control_mode_to_index)
   */
  virtual void write_control_gains(const ControlMode& mode, const PidGains& gains) = 0;

  /**
   * @brief read the gearbox ratio (read only)
   */
  virtual double read_gearbox_ratio() = 0;

  /**
   * @brief persist the currently active configuration to the drive's flash
   * @return true on success, false if the request failed
   * @note unlike all other functions this does not throw if the access fails
   */
  virtual bool write_configuration_to_flash() = 0;

  /**
   * @brief write the operation mode of the integrated fan
   * @param mode - the new fan mode
   */
  virtual void write_fan_mode(const FanMode mode) = 0;
  /**
   * @brief read the operation mode of the integrated fan
   */
  virtual FanMode read_fan_mode() = 0;

  /**
   * @brief write the fan intensity used in FanMode::Manual
   * @param intensity - the new fan intensity
   */
  virtual void write_fan_manual_intensity(const uint32_t intensity) = 0;
  /**
   * @brief read the fan intensity used in FanMode::Manual
   */
  virtual uint32_t read_fan_manual_intensity() = 0;

  /**
   * @brief write the temperature range over which FanMode::Auto scales the fan intensity
   * @param lower_temperature - lower end of the range [°C]
   * @param upper_temperature - upper end of the range [°C]
   */
  virtual void write_fan_auto_range(const float lower_temperature, const float upper_temperature) = 0;
  /**
   * @brief read the temperature range over which FanMode::Auto scales the fan intensity
   * @return {lower, upper} temperature [°C]
   */
  virtual std::pair<float, float> read_fan_auto_range() = 0;

  // Sensor-estimation filter configuration - one dedicated read/write pair per filtered signal

  /**
   * @brief read the direct-drive motor/joint encoder filter parameters
   */
  virtual MotorJointFilterParameters read_motor_joint_filter_parameters() = 0;
  /**
   * @brief write the direct-drive motor/joint encoder filter parameters
   * @param params - the new direct-drive motor/joint encoder filter parameters
   */
  virtual void write_motor_joint_filter_parameters(const MotorJointFilterParameters& params) = 0;

  /**
   * @brief read the filter parameters of the joint velocity used for acceleration estimation
   */
  virtual FilterParameters read_joint_velocity_for_acceleration_filter_parameters() = 0;
  /**
   * @brief write the filter parameters of the joint velocity used for acceleration estimation
   * @param params - the new filter parameters of the joint velocity used for acceleration estimation
   */
  virtual void write_joint_velocity_for_acceleration_filter_parameters(const FilterParameters& params) = 0;

  /**
   * @brief read the joint acceleration filter parameters
   */
  virtual FilterParameters read_joint_acceleration_filter_parameters() = 0;
  /**
   * @brief write the joint acceleration filter parameters
   * @param params - the new joint acceleration filter parameters
   */
  virtual void write_joint_acceleration_filter_parameters(const FilterParameters& params) = 0;
};
}  // namespace duatic::duadrive_sdk::v1
