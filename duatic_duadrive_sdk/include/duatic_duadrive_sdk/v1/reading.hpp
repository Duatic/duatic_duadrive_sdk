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
/**
 * @brief Reading - snapshot of the drive's cyclic (PDO) data, see DuaDriveBase::get_latest_reading()
 * @note which std::optional fields are populated depends on the implementation (for DuaDriveReal on the TxPdoType)
 */
class Reading
{
public:
  Reading(const TimeStamp& tp, const Statusword& st_word) : time_stamp(tp), status_word(st_word)
  {
  }

  /** @brief Representation of measurements for all 3 phase order U,V,W */
  using Vector3 = std::array<double, 3>;
  /** @brief point in time this reading was received */
  TimeStamp time_stamp;
  /** @brief point in time this reading was created on the drive */
  std::optional<TimeStamp> drive_time_stamp;
  /** @brief current drive status word */
  Statusword status_word;

  // Measured values

  /** @brief q-axis current [A] */
  double current_q{};
  /** @brief d-axis current [A] */
  std::optional<double> current_d{};
  /** @brief motor position - multiturn [rad] */
  double motor_position{};
  /** @brief motor velocity [rad/s] */
  double motor_velocity{};
  /** @brief joint position - multiturn [rad] */
  double joint_position{};
  /** @brief joint velocity [rad/s] */
  double joint_velocity{};
  /** @brief joint acceleration [rad/ss] */
  double joint_acceleration{};
  /** @brief joint torque [Nm] */
  double joint_torque{};
  /** @brief dc bus voltage in [V] */
  double dc_bus_voltage{};
  /** @brief active electrical motor power [W] */
  double active_motor_power{};
  /** @brief reactive electrical motor power [W] */
  double reactive_motor_power{};
  /** @brief maximum temperature in the system [°C] */
  double system_temperature{};
  /** @brief temperatures of the single coils [°C] */
  std::optional<Vector3> coil_temperatures;
  /** @brief measured phase currents [A] */
  std::optional<Vector3> phase_currents;
  /** @brief measured phase voltages [V] */
  std::optional<Vector3> phase_voltages;

  // Feedback of commanded values
  /** @brief q-axis current [A] */
  std::optional<double> current_q_commanded{};
  /** @brief d-axis current [A] */
  std::optional<double> current_d_commanded{};
  /** @brief motor velocity [rad/s] */
  std::optional<double> motor_velocity_commanded{};
  /** @brief joint position [rad] */
  std::optional<double> joint_position_commanded{};
  /** @brief joint velocity [rad/s] */
  std::optional<double> joint_velocity_commanded{};
  /** @brief joint torque [Nm] */
  std::optional<double> joint_torque_commanded{};
  /** @brief commanded h-bridge duty cycles (range not verified against firmware docs) */
  std::optional<Vector3> duty_cycles;
};
}  // namespace duatic::duadrive_sdk::v1
