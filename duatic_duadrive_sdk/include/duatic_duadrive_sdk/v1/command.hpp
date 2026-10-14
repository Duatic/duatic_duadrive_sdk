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

#include <type_traits>

#include "duatic_duadrive_sdk/exceptions.hpp"
#include "duatic_duadrive_sdk/v1/pdo.hpp"
#include "duatic_duadrive_sdk/v1/control_mode.hpp"
#include "duatic_duadrive_sdk/v1/configuration_types.hpp"

namespace duatic::duadrive_sdk::v1
{

class DuaDrive;
class Command
{
public:
  friend class DuaDrive;

protected:
  uint16_t mode_of_operation{};
  float command_parameter_1{};   // -> desired_motor_current
  float command_parameter_2{};   // -> desired_velocity
  float command_parameter_3{};   // -> desired_joint_torque
  double command_parameter_4{};  // -> desired_position
  float command_parameter_5{};   // -> control_parameter_a
  float command_parameter_6{};   // -> control_parameter_b
  float command_parameter_7{};   // -> control_parameter_c
  float command_parameter_8{};   // -> control_parameter_d
  explicit Command(ControlMode control_mode)
    : mode_of_operation(static_cast<std::underlying_type_t<ControlMode>>(control_mode))
  {
  }
};

static_assert(std::is_trivially_copyable_v<Command>);

class DisableCommand : public Command
{
public:
  DisableCommand() : Command(ControlMode::Disable)
  {
  }
};

class FreezeCommand : public Command
{
public:
  FreezeCommand() : Command(ControlMode::Freeze)
  {
  }
};

class JointTorqueCommand : public Command
{
public:
  explicit JointTorqueCommand(const float desired_torque = 0.0f) : Command(ControlMode::JointTorque)
  {
    set_desired_joint_torque(desired_torque);
  }

  void set_desired_joint_torque(const float desired_torque)
  {
    command_parameter_3 = static_cast<float>(desired_torque * pdo_conversion_factors::joint_torque_scaling);
  }
  auto get_desired_joint_torque() const
  {
    return command_parameter_3 * pdo_conversion_factors::joint_torque_scaling_inv;
  }
};

class CurrentModeCommand : public Command
{
public:
  explicit CurrentModeCommand(const float desired_current_q = 0.0f, const float desired_current_d = 0.0f)
    : Command(ControlMode::Current)
  {
    set_desired_q_current(desired_current_q);
    set_desired_d_current(desired_current_d);
  }

  void set_desired_q_current(const float desired_current)
  {
    command_parameter_1 = static_cast<float>(desired_current * pdo_conversion_factors::motor_current_scaling);
  }
  void set_desired_d_current(const float desired_current)
  {
    // TODO(firesurfer) currently not implemented in firmware - there is no PDO slot to transmit it.
    // A value of 0 (the default) is accepted silently since it's a no-op either way; any other value
    // can't actually be delivered to the drive, so reject it rather than silently discarding it.
    if (desired_current != 0.0F) {
      throw DuaDriveConfigurationError("CurrentModeCommand: non-zero d-axis current is not implemented in firmware");
    }
  }

  auto get_desired_q_current() const
  {
    return command_parameter_1 * pdo_conversion_factors::motor_current_scaling_inv;
  }
};

class MotorVelocityCommand : public Command
{
public:
  explicit MotorVelocityCommand(const float desired_motor_velocity = 0.0f) : Command(ControlMode::MotorVelocity)
  {
    set_desired_motor_velocity(desired_motor_velocity);
  }

  void set_desired_motor_velocity(const float desired_motor_velocity)
  {
    command_parameter_2 = static_cast<float>(desired_motor_velocity * pdo_conversion_factors::motor_velocity_scaling);
  }
  auto get_desired_motor_velocity() const
  {
    return command_parameter_2 * pdo_conversion_factors::motor_velocity_scaling_inv;
  }
};

class JointVelocityCommand : public Command
{
public:
  explicit JointVelocityCommand(const float desired_joint_velocity = 0.0f) : Command(ControlMode::JointVelocity)
  {
    set_desired_joint_velocity(desired_joint_velocity);
  }

  void set_desired_joint_velocity(const float desired_joint_velocity)
  {
    command_parameter_2 = static_cast<float>(desired_joint_velocity * pdo_conversion_factors::joint_velocity_scaling);
  }
  auto get_desired_joint_velocity() const
  {
    return command_parameter_2 * pdo_conversion_factors::joint_velocity_scaling_inv;
  }
};

class JointPositionCommand : public Command
{
public:
  explicit JointPositionCommand(const double desired_joint_position = 0.0) : Command(ControlMode::JointPosition)
  {
    set_desired_joint_position(desired_joint_position);
  }

  void set_desired_joint_position(const double desired_joint_position)
  {
    command_parameter_4 = desired_joint_position * pdo_conversion_factors::joint_position_scaling;
  }
  auto get_desired_joint_position() const
  {
    return command_parameter_4 * pdo_conversion_factors::joint_position_scaling_inv;
  }
};

class JointPositionTorqueCommand : public Command
{
public:
  explicit JointPositionTorqueCommand(const double desired_joint_position = 0.0, const float desired_joint_torque = 0.0)
    : Command(ControlMode::JointPositionTorque)
  {
    set_desired_joint_position(desired_joint_position);
    set_desired_joint_torque(desired_joint_torque);
  }

  void set_desired_joint_position(const double desired_joint_position)
  {
    command_parameter_4 = desired_joint_position * pdo_conversion_factors::joint_position_scaling;
  }
  auto get_desired_joint_position() const
  {
    return command_parameter_4 * pdo_conversion_factors::joint_position_scaling_inv;
  }

  void set_desired_joint_torque(const float desired_joint_torque)
  {
    command_parameter_3 = static_cast<float>(desired_joint_torque * pdo_conversion_factors::joint_torque_scaling);
  }
  auto get_desired_joint_torque() const
  {
    return command_parameter_3 * pdo_conversion_factors::joint_torque_scaling_inv;
  }
};

class JointPositionVelocityCommand : public Command
{
public:
  explicit JointPositionVelocityCommand(const double desired_joint_position = 0.0,
                                        const float desired_joint_velocity = 0.0f)
    : Command(ControlMode::JointPositionVelocity)
  {
    set_desired_joint_position(desired_joint_position);
    set_desired_joint_velocity(desired_joint_velocity);
  }

  void set_desired_joint_position(const double desired_joint_position)
  {
    command_parameter_4 = desired_joint_position * pdo_conversion_factors::joint_position_scaling;
  }
  auto get_desired_joint_position() const
  {
    return command_parameter_4 * pdo_conversion_factors::joint_position_scaling_inv;
  }

  void set_desired_joint_velocity(const float desired_joint_velocity)
  {
    command_parameter_2 = static_cast<float>(desired_joint_velocity * pdo_conversion_factors::joint_velocity_scaling);
  }
  auto get_desired_joint_velocity() const
  {
    return command_parameter_2 * pdo_conversion_factors::joint_velocity_scaling_inv;
  }
};

class JointPositionVelocityTorqueCommand : public Command
{
public:
  explicit JointPositionVelocityTorqueCommand(const double desired_joint_position = 0.0,
                                              const float desired_joint_velocity = 0.0f,
                                              const float desired_joint_torque = 0.0f)
    : Command(ControlMode::JointPositionVelocityTorque)
  {
    set_desired_joint_position(desired_joint_position);
    set_desired_joint_velocity(desired_joint_velocity);
    set_desired_joint_torque(desired_joint_torque);
  }

  void set_desired_joint_position(const double desired_joint_position)
  {
    command_parameter_4 = desired_joint_position * pdo_conversion_factors::joint_position_scaling;
  }
  auto get_desired_joint_position() const
  {
    return command_parameter_4 * pdo_conversion_factors::joint_position_scaling_inv;
  }

  void set_desired_joint_velocity(const float desired_joint_velocity)
  {
    command_parameter_2 = static_cast<float>(desired_joint_velocity * pdo_conversion_factors::joint_velocity_scaling);
  }
  auto get_desired_joint_velocity() const
  {
    return command_parameter_2 * pdo_conversion_factors::joint_velocity_scaling_inv;
  }

  void set_desired_joint_torque(const float desired_joint_torque)
  {
    command_parameter_3 = static_cast<float>(desired_joint_torque * pdo_conversion_factors::joint_torque_scaling);
  }
  auto get_desired_joint_torque() const
  {
    return command_parameter_3 * pdo_conversion_factors::joint_torque_scaling_inv;
  }
};

class JointPositionVelocityTorquePidGainsCommand : public Command
{
public:
  explicit JointPositionVelocityTorquePidGainsCommand(const double desired_joint_position = 0.0,
                                                      const float desired_joint_velocity = 0.0f,
                                                      const float desired_joint_torque = 0.0f,
                                                      const PidGains& pid_gains = {})
    : Command(ControlMode::JointPositionVelocityTorquePidGains)
  {
    set_desired_joint_position(desired_joint_position);
    set_desired_joint_velocity(desired_joint_velocity);
    set_desired_joint_torque(desired_joint_torque);
    set_pid_gains(pid_gains);
  }

  void set_desired_joint_position(const double desired_joint_position)
  {
    command_parameter_4 = desired_joint_position * pdo_conversion_factors::joint_position_scaling;
  }
  auto get_desired_joint_position() const
  {
    return command_parameter_4 * pdo_conversion_factors::joint_position_scaling_inv;
  }

  void set_desired_joint_velocity(const float desired_joint_velocity)
  {
    command_parameter_2 = static_cast<float>(desired_joint_velocity * pdo_conversion_factors::joint_velocity_scaling);
  }
  auto get_desired_joint_velocity() const
  {
    return command_parameter_2 * pdo_conversion_factors::joint_velocity_scaling_inv;
  }

  void set_desired_joint_torque(const float desired_joint_torque)
  {
    command_parameter_3 = static_cast<float>(desired_joint_torque * pdo_conversion_factors::joint_torque_scaling);
  }
  auto get_desired_joint_torque() const
  {
    return command_parameter_3 * pdo_conversion_factors::joint_torque_scaling_inv;
  }

  // PID gains -> control_parameter_a / _b / _c
  void set_pid_gains(const PidGains& pid_gains)
  {
    command_parameter_5 = static_cast<float>(pid_gains.p * pdo_conversion_factors::gain_scaling);
    command_parameter_6 = static_cast<float>(pid_gains.i * pdo_conversion_factors::gain_scaling);
    command_parameter_7 = static_cast<float>(pid_gains.d * pdo_conversion_factors::gain_scaling);
  }
  auto get_pid_gains() const
  {
    return PidGains{ command_parameter_5 * pdo_conversion_factors::gain_scaling_inv,
                     command_parameter_6 * pdo_conversion_factors::gain_scaling_inv,
                     command_parameter_7 * pdo_conversion_factors::gain_scaling_inv };
  }
};

class MotorPositionCommand : public Command
{
public:
  explicit MotorPositionCommand(const double desired_motor_position = 0.0) : Command(ControlMode::MotorPosition)
  {
    set_desired_motor_position(desired_motor_position);
  }

  void set_desired_motor_position(const double desired_motor_position)
  {
    command_parameter_4 = desired_motor_position * pdo_conversion_factors::motor_position_scaling;
  }
  auto get_desired_motor_position() const
  {
    return command_parameter_4 * pdo_conversion_factors::motor_position_scaling_inv;
  }
};

class TimingBenchmarkCommand : public Command
{
public:
  explicit TimingBenchmarkCommand(const double tp) : Command(ControlMode::TimingBenchmark)
  {
    set_timestamp(tp);
  }
  void set_timestamp(const double tp)
  {
    // Use the largest parameter we can use to transport the timestamp
    command_parameter_4 = tp;
  }
  auto get_timestamp() const
  {
    return command_parameter_4;
  }
};

}  // namespace duatic::duadrive_sdk::v1
