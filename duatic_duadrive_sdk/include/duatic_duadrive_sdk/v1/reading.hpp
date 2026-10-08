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

#include <array>
#include <optional>

#include "duatic_duadrive_sdk/v1/timestamp.hpp"
#include "duatic_duadrive_sdk/v1/statusword.hpp"
namespace duatic::duadrive_sdk::v1
{
class Reading
{
public:
  Reading(const TimeStamp& tp, const Statusword& st_word) : time_stamp(tp), status_word(st_word)
  {
  }
  // Representation of measurements for all 3 phase order U,V,W
  using Vector3 = std::array<double, 3>;
  // point in time this reading was received
  TimeStamp time_stamp;
  // point in time this reading was created on the drive
  std::optional<TimeStamp> drive_time_stamp;
  // current drive status word
  Statusword status_word;

  // Measured values

  // q-axis current [A]
  double current_q{};
  // d-axis current [A]
  std::optional<double> current_d{};
  // motor position - multiturn [rad]
  double motor_position{};
  // motor velocity [rad/s]
  double motor_velocity{};
  // joint position - multiturn [rad]
  double joint_position{};
  // joint velocity [rad/s]
  double joint_velocity{};
  // joint acceleration [rad/ss]
  double joint_acceleration{};
  // joint torque [Nm]
  double joint_torque{};
  // dc bus voltage in [V]
  double dc_bus_voltage{};
  // active electrical motor power [W]
  double active_motor_power{};
  // reactive electrical motor power [W]
  double reactive_motor_power{};
  // maximum temperature in the system [°C]
  double system_temperature{};
  // temperatures of the single coils [°C]
  std::optional<Vector3> coil_temperatures;
  // measured phase currents [A]
  std::optional<Vector3> phase_currents;
  // measured phase voltages [V]
  std::optional<Vector3> phase_voltages;

  // Feedback of commanded values
  // q-axis current [A]
  std::optional<double> current_q_commanded{};
  // d-axis current [A]
  std::optional<double> current_d_commanded{};
  // motor velocity [rad/s]
  std::optional<double> motor_velocity_commanded{};
  // joint positin [rad]
  std::optional<double> joint_position_commanded{};
  // joint velocity [rad/s]
  std::optional<double> joint_velocity_commanded{};
  // joint torque [rad/s]
  std::optional<double> joint_torque_commanded{};
  // commanded h-bridge duty cycles (range not verified against firmware docs)
  std::optional<Vector3> duty_cycles;
};
}  // namespace duatic::duadrive_sdk::v1
