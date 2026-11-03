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

#include "duatic_duadrive_sdk/v1/duadrive_configuration.hpp"

#include <type_traits>
#include <variant>

#include "duatic_duadrive_sdk/exceptions.hpp"
#include "duatic_duadrive_sdk/math_utils.hpp"

namespace duatic::duadrive_sdk::v1
{

/**
 * @brief Compares the currently-held alternative of two FilterParameters/MotorJointFilterParameters
 * variants field-by-field. This is implementation detail for DuaDriveConfiguration::operator== -
 * the nested filter-parameter types intentionally have no comparison operators of their own.
 */
template <typename Variant>
static bool filter_parameters_equal(const Variant& a, const Variant& b)
{
  if (a.index() != b.index()) {
    return false;
  }
  return std::visit(
      [&](const auto& a_alt) {
        using T = std::decay_t<decltype(a_alt)>;
        const auto& b_alt = std::get<T>(b);
        if constexpr (std::is_same_v<T, DisableFilterParameters>) {
          return true;
        } else if constexpr (std::is_same_v<T, KalmanFilterParameters>) {
          return math::is_close(a_alt.noise_variance, b_alt.noise_variance) &&
                 math::is_close(a_alt.lambda_squared, b_alt.lambda_squared) && math::is_close(a_alt.gamma, b_alt.gamma);
        } else if constexpr (std::is_same_v<T, LowPassFilterParameters>) {
          return math::is_close(a_alt.alpha, b_alt.alpha);
        } else {  // EncoderAlphaFilterParameters
          return math::is_close(a_alt.motor_encoder_position_alpha, b_alt.motor_encoder_position_alpha) &&
                 math::is_close(a_alt.joint_encoder_position_alpha, b_alt.joint_encoder_position_alpha) &&
                 math::is_close(a_alt.joint_encoder_velocity_alpha, b_alt.joint_encoder_velocity_alpha) &&
                 math::is_close(a_alt.motor_encoder_velocity_alpha, b_alt.motor_encoder_velocity_alpha);
        }
      },
      a);
}

bool DuaDriveConfiguration::operator==(const DuaDriveConfiguration& other) const
{
  if (drive_name != other.drive_name || direction != other.direction ||
      error_state_behavior != other.error_state_behavior || fan_mode != other.fan_mode ||
      fan_manual_intensity != other.fan_manual_intensity) {
    return false;
  }

  if (!math::is_close(maximum_current, other.maximum_current) ||
      !math::is_close(maximum_freeze_current, other.maximum_freeze_current) ||
      !math::is_close(maximum_joint_torque, other.maximum_joint_torque) ||
      !math::is_close(maximum_current_integrator, other.maximum_current_integrator) ||
      !math::is_close(maximum_torque_integrator, other.maximum_torque_integrator) ||
      !math::is_close(maximum_motor_velocity, other.maximum_motor_velocity) ||
      !math::is_close(fan_auto_range_lower_temperature, other.fan_auto_range_lower_temperature) ||
      !math::is_close(fan_auto_range_upper_temperature, other.fan_auto_range_upper_temperature)) {
    return false;
  }

  if (soft_position_limits != other.soft_position_limits || hard_position_limits != other.hard_position_limits) {
    return false;
  }

  if (control_gains != other.control_gains) {
    return false;
  }

  return filter_parameters_equal(motor_joint_filter_parameters, other.motor_joint_filter_parameters) &&
         filter_parameters_equal(joint_velocity_for_acceleration_filter_parameters,
                                 other.joint_velocity_for_acceleration_filter_parameters) &&
         filter_parameters_equal(joint_acceleration_filter_parameters, other.joint_acceleration_filter_parameters);
}

bool DuaDriveConfiguration::operator!=(const DuaDriveConfiguration& other) const
{
  return !(*this == other);
}

DuaDriveConfiguration read_configuration_from_drive(DuaDriveConfigurationInterfaceBase& interface)
{
  DuaDriveConfiguration configuration;

  configuration.drive_name = interface.read_drive_name();

  configuration.maximum_current = interface.read_maximum_current();
  configuration.maximum_freeze_current = interface.read_maximum_freeze_current();
  configuration.maximum_joint_torque = interface.read_maximum_joint_torque();
  configuration.maximum_current_integrator = interface.read_maximum_current_integrator();
  configuration.maximum_torque_integrator = interface.read_maximum_torque_integrator();
  configuration.maximum_motor_velocity = interface.read_maximum_motor_velocity();

  configuration.direction = interface.read_direction();
  configuration.soft_position_limits = interface.read_soft_position_limits();
  configuration.hard_position_limits = interface.read_hard_position_limits();
  configuration.error_state_behavior = interface.read_error_state_behavior();

  for (const auto& entry : control_mode_to_index) {
    configuration.control_gains.insert_or_assign(entry.first, interface.read_control_gains(entry.first));
  }

  configuration.fan_mode = interface.read_fan_mode();
  configuration.fan_manual_intensity = interface.read_fan_manual_intensity();
  const auto [lower, upper] = interface.read_fan_auto_range();
  configuration.fan_auto_range_lower_temperature = lower;
  configuration.fan_auto_range_upper_temperature = upper;

  configuration.motor_joint_filter_parameters = interface.read_motor_joint_filter_parameters();
  configuration.joint_velocity_for_acceleration_filter_parameters =
      interface.read_joint_velocity_for_acceleration_filter_parameters();
  configuration.joint_acceleration_filter_parameters = interface.read_joint_acceleration_filter_parameters();

  return configuration;
}

void write_configuration_to_drive(DuaDriveConfigurationInterfaceBase& interface,
                                  const DuaDriveConfiguration& configuration)
{
  // Checked up front so an invalid configuration leaves the drive untouched
  if (configuration.direction == Direction::NA) {
    throw DuaDriveConfigurationError("Cannot write configuration - 'direction' is Direction::NA");
  }

  interface.write_drive_name(configuration.drive_name);

  interface.write_maximum_current(configuration.maximum_current);
  interface.write_maximum_freeze_current(configuration.maximum_freeze_current);
  interface.write_maximum_joint_torque(configuration.maximum_joint_torque);
  interface.write_maximum_current_integrator(configuration.maximum_current_integrator);
  interface.write_maximum_torque_integrator(configuration.maximum_torque_integrator);
  interface.write_maximum_motor_velocity(configuration.maximum_motor_velocity);

  interface.write_direction(configuration.direction);
  interface.write_soft_position_limits(configuration.soft_position_limits);
  interface.write_hard_position_limits(configuration.hard_position_limits);
  interface.write_error_state_behavior(configuration.error_state_behavior);

  for (const auto& [mode, gains] : configuration.control_gains) {
    interface.write_control_gains(mode, gains);
  }

  interface.write_fan_mode(configuration.fan_mode);
  interface.write_fan_manual_intensity(configuration.fan_manual_intensity);
  interface.write_fan_auto_range(configuration.fan_auto_range_lower_temperature,
                                 configuration.fan_auto_range_upper_temperature);

  interface.write_motor_joint_filter_parameters(configuration.motor_joint_filter_parameters);
  interface.write_joint_velocity_for_acceleration_filter_parameters(
      configuration.joint_velocity_for_acceleration_filter_parameters);
  interface.write_joint_acceleration_filter_parameters(configuration.joint_acceleration_filter_parameters);
}

}  // namespace duatic::duadrive_sdk::v1
