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
#include <utility>

#include "duatic_duadrive_sdk/exceptions.hpp"
#include "duatic_duadrive_sdk/v1/pdo.hpp"
#include "duatic_duadrive_sdk/v1/control_mode.hpp"
#include "duatic_duadrive_sdk/v1/configuration_types.hpp"

namespace duatic::duadrive_sdk::v1
{

class DuaDriveReal;

/**
 * @brief Command - type-erased drive command
 *
 * Construct one of the subtypes below (the subtype selects the control mode) and pass it to
 * DuaDriveBase::stage_command(). All values are in SI units ([A], [rad], [rad/s], [Nm]) and on joint side unless the
 * name says motor.
 */
class Command
{
public:
  friend class DuaDriveReal;

  /**
   * @brief get_control_mode - the control mode this command requests, i.e. which concrete Command subtype it is
   * @return the control mode
   * @note use visit_command() / command_cast() to access the typed (SI unit) values of a type-erased Command
   */
  ControlMode get_control_mode() const
  {
    return static_cast<ControlMode>(mode_of_operation);
  }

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

/**
 * @brief disable the motor - no torque is produced
 */
class DisableCommand : public Command
{
public:
  DisableCommand() : Command(ControlMode::Disable)
  {
  }
};

/**
 * @brief freeze the drive (current limited by the configured maximum freeze current)
 */
class FreezeCommand : public Command
{
public:
  FreezeCommand() : Command(ControlMode::Freeze)
  {
  }
};

/**
 * @brief joint torque control [Nm]
 */
class JointTorqueCommand : public Command
{
public:
  explicit JointTorqueCommand(const float desired_torque = 0.0f) : Command(ControlMode::JointTorque)
  {
    set_desired_joint_torque(desired_torque);
  }

  /** @brief set the desired joint torque [Nm] */
  void set_desired_joint_torque(const float desired_torque)
  {
    command_parameter_3 = static_cast<float>(desired_torque * pdo_conversion_factors::joint_torque_scaling);
  }

  /** @brief get the desired joint torque [Nm] */
  auto get_desired_joint_torque() const
  {
    return command_parameter_3 * pdo_conversion_factors::joint_torque_scaling_inv;
  }
};

/**
 * @brief q-axis current control [A]
 */
class CurrentModeCommand : public Command
{
public:
  explicit CurrentModeCommand(const float desired_current_q = 0.0f, const float desired_current_d = 0.0f)
    : Command(ControlMode::Current)
  {
    set_desired_q_current(desired_current_q);
    set_desired_d_current(desired_current_d);
  }

  /** @brief set the desired q-axis current [A] */
  void set_desired_q_current(const float desired_current)
  {
    command_parameter_1 = static_cast<float>(desired_current * pdo_conversion_factors::motor_current_scaling);
  }

  /**
   * @brief set the desired d-axis current [A]
   * @param desired_current - desired d-axis current [A], must be 0
   * @throws DuaDriveConfigurationError for non-zero values - not supported by the firmware yet
   */
  void set_desired_d_current(const float desired_current)
  {
    // TODO(firesurfer) currently not implemented in firmware - there is no PDO slot to transmit it.
    // A value of 0 (the default) is accepted silently since it's a no-op either way; any other value
    // can't actually be delivered to the drive, so reject it rather than silently discarding it.
    if (desired_current != 0.0F) {
      throw DuaDriveConfigurationError("CurrentModeCommand: non-zero d-axis current is not implemented in firmware");
    }
  }

  /** @brief get the desired q-axis current [A] */
  auto get_desired_q_current() const
  {
    return command_parameter_1 * pdo_conversion_factors::motor_current_scaling_inv;
  }
};

/**
 * @brief motor velocity control [rad/s]
 */
class MotorVelocityCommand : public Command
{
public:
  explicit MotorVelocityCommand(const float desired_motor_velocity = 0.0f) : Command(ControlMode::MotorVelocity)
  {
    set_desired_motor_velocity(desired_motor_velocity);
  }

  /** @brief set the desired motor velocity [rad/s] */
  void set_desired_motor_velocity(const float desired_motor_velocity)
  {
    command_parameter_2 = static_cast<float>(desired_motor_velocity * pdo_conversion_factors::motor_velocity_scaling);
  }

  /** @brief get the desired motor velocity [rad/s] */
  auto get_desired_motor_velocity() const
  {
    return command_parameter_2 * pdo_conversion_factors::motor_velocity_scaling_inv;
  }
};

/**
 * @brief joint velocity control [rad/s]
 */
class JointVelocityCommand : public Command
{
public:
  explicit JointVelocityCommand(const float desired_joint_velocity = 0.0f) : Command(ControlMode::JointVelocity)
  {
    set_desired_joint_velocity(desired_joint_velocity);
  }

  /** @brief set the desired joint velocity [rad/s] */
  void set_desired_joint_velocity(const float desired_joint_velocity)
  {
    command_parameter_2 = static_cast<float>(desired_joint_velocity * pdo_conversion_factors::joint_velocity_scaling);
  }

  /** @brief get the desired joint velocity [rad/s] */
  auto get_desired_joint_velocity() const
  {
    return command_parameter_2 * pdo_conversion_factors::joint_velocity_scaling_inv;
  }
};

/**
 * @brief joint position control [rad]
 */
class JointPositionCommand : public Command
{
public:
  explicit JointPositionCommand(const double desired_joint_position = 0.0) : Command(ControlMode::JointPosition)
  {
    set_desired_joint_position(desired_joint_position);
  }

  /** @brief set the desired joint position [rad] */
  void set_desired_joint_position(const double desired_joint_position)
  {
    command_parameter_4 = desired_joint_position * pdo_conversion_factors::joint_position_scaling;
  }

  /** @brief get the desired joint position [rad] */
  auto get_desired_joint_position() const
  {
    return command_parameter_4 * pdo_conversion_factors::joint_position_scaling_inv;
  }
};

/**
 * @brief joint position control [rad] with a feed forward joint torque [Nm]
 */
class JointPositionTorqueCommand : public Command
{
public:
  explicit JointPositionTorqueCommand(const double desired_joint_position = 0.0, const float desired_joint_torque = 0.0)
    : Command(ControlMode::JointPositionTorque)
  {
    set_desired_joint_position(desired_joint_position);
    set_desired_joint_torque(desired_joint_torque);
  }

  /** @brief set the desired joint position [rad] */
  void set_desired_joint_position(const double desired_joint_position)
  {
    command_parameter_4 = desired_joint_position * pdo_conversion_factors::joint_position_scaling;
  }

  /** @brief get the desired joint position [rad] */
  auto get_desired_joint_position() const
  {
    return command_parameter_4 * pdo_conversion_factors::joint_position_scaling_inv;
  }

  /** @brief set the desired joint torque [Nm] */
  void set_desired_joint_torque(const float desired_joint_torque)
  {
    command_parameter_3 = static_cast<float>(desired_joint_torque * pdo_conversion_factors::joint_torque_scaling);
  }

  /** @brief get the desired joint torque [Nm] */
  auto get_desired_joint_torque() const
  {
    return command_parameter_3 * pdo_conversion_factors::joint_torque_scaling_inv;
  }
};

/**
 * @brief joint position control [rad] with a feed forward joint velocity [rad/s]
 */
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

  /** @brief set the desired joint position [rad] */
  void set_desired_joint_position(const double desired_joint_position)
  {
    command_parameter_4 = desired_joint_position * pdo_conversion_factors::joint_position_scaling;
  }

  /** @brief get the desired joint position [rad] */
  auto get_desired_joint_position() const
  {
    return command_parameter_4 * pdo_conversion_factors::joint_position_scaling_inv;
  }

  /** @brief set the desired joint velocity [rad/s] */
  void set_desired_joint_velocity(const float desired_joint_velocity)
  {
    command_parameter_2 = static_cast<float>(desired_joint_velocity * pdo_conversion_factors::joint_velocity_scaling);
  }

  /** @brief get the desired joint velocity [rad/s] */
  auto get_desired_joint_velocity() const
  {
    return command_parameter_2 * pdo_conversion_factors::joint_velocity_scaling_inv;
  }
};

/**
 * @brief joint position control [rad] with feed forward joint velocity [rad/s] and torque [Nm]
 */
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

  /** @brief set the desired joint position [rad] */
  void set_desired_joint_position(const double desired_joint_position)
  {
    command_parameter_4 = desired_joint_position * pdo_conversion_factors::joint_position_scaling;
  }

  /** @brief get the desired joint position [rad] */
  auto get_desired_joint_position() const
  {
    return command_parameter_4 * pdo_conversion_factors::joint_position_scaling_inv;
  }

  /** @brief set the desired joint velocity [rad/s] */
  void set_desired_joint_velocity(const float desired_joint_velocity)
  {
    command_parameter_2 = static_cast<float>(desired_joint_velocity * pdo_conversion_factors::joint_velocity_scaling);
  }

  /** @brief get the desired joint velocity [rad/s] */
  auto get_desired_joint_velocity() const
  {
    return command_parameter_2 * pdo_conversion_factors::joint_velocity_scaling_inv;
  }

  /** @brief set the desired joint torque [Nm] */
  void set_desired_joint_torque(const float desired_joint_torque)
  {
    command_parameter_3 = static_cast<float>(desired_joint_torque * pdo_conversion_factors::joint_torque_scaling);
  }

  /** @brief get the desired joint torque [Nm] */
  auto get_desired_joint_torque() const
  {
    return command_parameter_3 * pdo_conversion_factors::joint_torque_scaling_inv;
  }
};

/**
 * @brief like JointPositionVelocityTorqueCommand, but with PID gains transmitted per command instead of the gains
 * configured on the drive
 */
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

  /** @brief set the desired joint position [rad] */
  void set_desired_joint_position(const double desired_joint_position)
  {
    command_parameter_4 = desired_joint_position * pdo_conversion_factors::joint_position_scaling;
  }

  /** @brief get the desired joint position [rad] */
  auto get_desired_joint_position() const
  {
    return command_parameter_4 * pdo_conversion_factors::joint_position_scaling_inv;
  }

  /** @brief set the desired joint velocity [rad/s] */
  void set_desired_joint_velocity(const float desired_joint_velocity)
  {
    command_parameter_2 = static_cast<float>(desired_joint_velocity * pdo_conversion_factors::joint_velocity_scaling);
  }

  /** @brief get the desired joint velocity [rad/s] */
  auto get_desired_joint_velocity() const
  {
    return command_parameter_2 * pdo_conversion_factors::joint_velocity_scaling_inv;
  }

  /** @brief set the desired joint torque [Nm] */
  void set_desired_joint_torque(const float desired_joint_torque)
  {
    command_parameter_3 = static_cast<float>(desired_joint_torque * pdo_conversion_factors::joint_torque_scaling);
  }

  /** @brief get the desired joint torque [Nm] */
  auto get_desired_joint_torque() const
  {
    return command_parameter_3 * pdo_conversion_factors::joint_torque_scaling_inv;
  }

  // PID gains -> control_parameter_a / _b / _c
  /** @brief set the PID gains used by the drive for this command */
  void set_pid_gains(const PidGains& pid_gains)
  {
    command_parameter_5 = static_cast<float>(pid_gains.p * pdo_conversion_factors::gain_scaling);
    command_parameter_6 = static_cast<float>(pid_gains.i * pdo_conversion_factors::gain_scaling);
    command_parameter_7 = static_cast<float>(pid_gains.d * pdo_conversion_factors::gain_scaling);
  }

  /** @brief get the PID gains used by the drive for this command */
  auto get_pid_gains() const
  {
    return PidGains{ command_parameter_5 * pdo_conversion_factors::gain_scaling_inv,
                     command_parameter_6 * pdo_conversion_factors::gain_scaling_inv,
                     command_parameter_7 * pdo_conversion_factors::gain_scaling_inv };
  }
};

/**
 * @brief motor position control [rad]
 */
class MotorPositionCommand : public Command
{
public:
  explicit MotorPositionCommand(const double desired_motor_position = 0.0) : Command(ControlMode::MotorPosition)
  {
    set_desired_motor_position(desired_motor_position);
  }

  /** @brief set the desired motor position [rad] */
  void set_desired_motor_position(const double desired_motor_position)
  {
    command_parameter_4 = desired_motor_position * pdo_conversion_factors::motor_position_scaling;
  }

  /** @brief get the desired motor position [rad] */
  auto get_desired_motor_position() const
  {
    return command_parameter_4 * pdo_conversion_factors::motor_position_scaling_inv;
  }
};

/**
 * @brief latency measurement - the drive echoes the timestamp back in Reading::joint_position
 */
class TimingBenchmarkCommand : public Command
{
public:
  explicit TimingBenchmarkCommand(const double tp) : Command(ControlMode::TimingBenchmark)
  {
    set_timestamp(tp);
  }

  /** @brief set the value the drive echoes back in Reading::joint_position */
  void set_timestamp(const double tp)
  {
    // Use the largest parameter we can use to transport the timestamp
    command_parameter_4 = tp;
  }

  /** @brief get the value the drive echoes back in Reading::joint_position */
  auto get_timestamp() const
  {
    return command_parameter_4;
  }
};

namespace detail
{
// All Command subtypes are data-less views onto Command, so copying the base subobject transfers the complete command
template <typename T>
T as_command(const Command& cmd, T typed)
{
  static_cast<Command&>(typed) = cmd;
  return typed;
}
}  // namespace detail

/**
 * @brief visit_command - call \a f with the concrete Command subtype (e.g. JointPositionCommand) that \a cmd holds
 *
 * Allows DuaDriveBase implementations other than DuaDriveReal (DuaDriveMock, simulations, ...) to decode a staged,
 * type-erased Command via the subtype's public SI unit getters.
 * @param cmd - the command to decode
 * @param f - callable invoked with the concrete Command subtype
 * @return whatever \a f returns
 * @throws DuaDriveAccessError if the command holds no valid control mode
 */
template <typename F>
decltype(auto) visit_command(const Command& cmd, F&& f)
{
  switch (cmd.get_control_mode()) {
    case ControlMode::Disable:
      return std::forward<F>(f)(detail::as_command(cmd, DisableCommand{}));
    case ControlMode::Freeze:
      return std::forward<F>(f)(detail::as_command(cmd, FreezeCommand{}));
    case ControlMode::Current:
      return std::forward<F>(f)(detail::as_command(cmd, CurrentModeCommand{}));
    case ControlMode::MotorPosition:
      return std::forward<F>(f)(detail::as_command(cmd, MotorPositionCommand{}));
    case ControlMode::MotorVelocity:
      return std::forward<F>(f)(detail::as_command(cmd, MotorVelocityCommand{}));
    case ControlMode::JointPosition:
      return std::forward<F>(f)(detail::as_command(cmd, JointPositionCommand{}));
    case ControlMode::JointVelocity:
      return std::forward<F>(f)(detail::as_command(cmd, JointVelocityCommand{}));
    case ControlMode::JointTorque:
      return std::forward<F>(f)(detail::as_command(cmd, JointTorqueCommand{}));
    case ControlMode::JointPositionTorque:
      return std::forward<F>(f)(detail::as_command(cmd, JointPositionTorqueCommand{}));
    case ControlMode::JointPositionVelocity:
      return std::forward<F>(f)(detail::as_command(cmd, JointPositionVelocityCommand{}));
    case ControlMode::JointPositionVelocityTorque:
      return std::forward<F>(f)(detail::as_command(cmd, JointPositionVelocityTorqueCommand{}));
    case ControlMode::JointPositionVelocityTorquePidGains:
      return std::forward<F>(f)(detail::as_command(cmd, JointPositionVelocityTorquePidGainsCommand{}));
    case ControlMode::TimingBenchmark:
      return std::forward<F>(f)(detail::as_command(cmd, TimingBenchmarkCommand{ 0.0 }));
    case ControlMode::NA:
      break;
  }
  throw DuaDriveAccessError("visit_command: command holds no valid control mode");
}

/**
 * @brief command_cast - obtain the concrete Command subtype \a T from a type-erased Command
 * @tparam T - the requested Command subtype
 * @param cmd - the command to cast
 * @return \a cmd as \a T
 * @throws DuaDriveAccessError if \a cmd holds a different control mode than \a T
 */
template <typename T>
T command_cast(const Command& cmd)
{
  return visit_command(cmd, [](const auto& typed) -> T {
    if constexpr (std::is_same_v<std::decay_t<decltype(typed)>, T>) {
      return typed;
    } else {
      throw DuaDriveAccessError("command_cast: command holds a different control mode");
    }
  });
}

}  // namespace duatic::duadrive_sdk::v1
