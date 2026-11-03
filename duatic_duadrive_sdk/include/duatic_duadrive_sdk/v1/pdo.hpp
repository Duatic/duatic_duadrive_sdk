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

#include <bit>  // NOLINT(build/include_order) - cpplint doesn't know this C++20 header yet
#include <cstdint>
#include <numbers>  // NOLINT(build/include_order) - cpplint doesn't know this C++20 header yet
#include <unordered_map>

#include "duatic_duadrive_sdk/v1/reading.hpp"

namespace duatic::duadrive_sdk::v1
{
// PDO structs and status word bit fields assume a little-endian host
static_assert(std::endian::native == std::endian::little, "duatic_duadrive_sdk requires a little-endian host");

// RX - direction the drive receives data from the master
enum class RxPdoType
{
  A
};

struct RxPdoA
{
  uint16_t controlword = 0;
  uint16_t mode_of_operation = 0;
  float command_parameter_1{};
  float command_parameter_2{};
  float command_parameter_3{};
  double command_parameter_4{};
  float command_parameter_5{};
  float command_parameter_6{};
  float command_parameter_7{};
  float command_parameter_8{};
} __attribute__((packed));

static_assert(sizeof(RxPdoA) == 40, "RxPdoA layout must match the firmware");

template <RxPdoType type>
struct RxPdoMapping;

template <>
struct RxPdoMapping<RxPdoType::A>
{
  using type = RxPdoA;
};

// TX - direction the drive sends data to the master
enum class TxPdoType
{
  A,
  B,
  C,
  D,
  E
};

inline uint32_t get_pdo_module_id(const TxPdoType& pdo_type)
{
  static std::unordered_map<TxPdoType, uint32_t> mapping{ { TxPdoType::A, 0x00119800 },
                                                          { TxPdoType::B, 0x00219800 },
                                                          { TxPdoType::C, 0x00319800 },
                                                          { TxPdoType::D, 0x00419800 },
                                                          { TxPdoType::E, 0x00519800 } };
  return mapping.at(pdo_type);
}

struct TxPdoA
{
  uint32_t statusword = 0;
  uint16_t measured_temperature = 0;
  uint16_t measured_motor_voltage = 0;
  double measured_motor_position = 0.0;
  double measured_active_motor_power = 0.0;
  double measured_joint_position = 0.0;
  float measured_motor_current = 0.0;
  float measured_motor_velocity = 0.0;
  float measured_reactive_motor_power = 0.0;
  float measured_joint_velocity = 0.0;
  float measured_joint_acceleration = 0.0;
  float measured_joint_torque = 0.0;
} __attribute__((packed));

static_assert(sizeof(TxPdoA) == 56, "TxPdoA layout must match the firmware");

struct TxPdoB
{
  uint32_t statusword = 0;
  uint16_t measured_temperature = 0;
  uint16_t measured_motor_voltage = 0;
  double measured_motor_position = 0.0;
  double measured_active_motor_power = 0.0;
  double measured_joint_position = 0.0;
  float measured_motor_current = 0.0;
  float measured_motor_velocity = 0.0;
  float measured_reactive_motor_power = 0.0;
  float measured_joint_velocity = 0.0;
  float measured_joint_acceleration = 0.0;
  float measured_joint_torque = 0.0;
  float measured_imu_linear_acceleration_x = 0.0;
  float measured_imu_linear_acceleration_y = 0.0;
  float measured_imu_linear_acceleration_z = 0.0;
  float measured_imu_angular_velocity_x = 0.0;
  float measured_imu_angular_velocity_y = 0.0;
  float measured_imu_angular_velocity_z = 0.0;
  float measured_imu_angular_velocity_w = 0.0;
} __attribute__((packed));

static_assert(sizeof(TxPdoB) == 84, "TxPdoB layout must match the firmware");

struct TxPdoC
{
  uint32_t statusword = 0;
  uint16_t measured_temperature = 0;
  uint16_t measured_motor_voltage = 0;
  double measured_motor_position = 0.0;
  double measured_active_motor_power = 0.0;
  double measured_joint_position = 0.0;
  float measured_motor_current = 0.0;
  float measured_motor_velocity = 0.0;
  float measured_reactive_motor_power = 0.0;
  float measured_joint_velocity = 0.0;
  float measured_joint_acceleration = 0.0;
  float measured_joint_torque = 0.0;
  int32_t measured_motor_position_ticks = 0;
  int32_t measured_joint_position_ticks = 0;
  uint64_t timestamp = 0;
  float desired_current_d = 0.0;
  float measured_current_d = 0.0;
  float desired_current_q = 0.0;
  float measured_current_q = 0.0;
  float alpha = 0.0;
  float beta = 0.0;
  float duty_cycle_u = 0.0;
  float duty_cycle_v = 0.0;
  float duty_cycle_w = 0.0;
  float measured_current_phase_u = 0.0;
  float measured_current_phase_v = 0.0;
  float measured_current_phase_w = 0.0;
  float measured_voltage_phase_u = 0.0;
  float measured_voltage_phase_v = 0.0;
  float measured_voltage_phase_w = 0.0;
  float desired_motor_velocity = 0.0;
  double desired_gear_position = 0.0;
  float desired_gear_velocity = 0.0;
  double desired_joint_position = 0.0;
  float desired_joint_velocity = 0.0;
  float desired_joint_torque = 0.0;
  float measured_imu_linear_acceleration_x = 0.0;
  float measured_imu_linear_acceleration_y = 0.0;
  float measured_imu_linear_acceleration_z = 0.0;
  float measured_imu_angular_velocity_x = 0.0;
  float measured_imu_angular_velocity_y = 0.0;
  float measured_imu_angular_velocity_z = 0.0;
  float measured_imu_angular_velocity_w = 0.0;
} __attribute__((packed));

static_assert(sizeof(TxPdoC) == 192, "TxPdoC layout must match the firmware");

struct TxPdoD
{
  uint32_t statusword = 0;
  uint16_t measured_temperature = 0;
  uint16_t measured_motor_voltage = 0;
  double measured_motor_position = 0.0;
  double measured_active_motor_power = 0.0;
  double measured_joint_position = 0.0;
  float measured_motor_current = 0.0;
  float measured_motor_velocity = 0.0;
  float measured_reactive_motor_power = 0.0;
  float measured_joint_velocity = 0.0;
  float measured_joint_acceleration = 0.0;
  float measured_joint_torque = 0.0;
  int32_t measured_motor_position_ticks = 0;
  int32_t measured_joint_position_ticks = 0;
  uint64_t timestamp = 0;
  float desired_current_d = 0.0;
  float measured_current_d = 0.0;
  float desired_current_q = 0.0;
  float measured_current_q = 0.0;
  float measured_current_phase_u = 0.0;
  float measured_voltage_phase_u = 0.0;
  float measured_current_phase_v = 0.0;
  float measured_voltage_phase_v = 0.0;
  float measured_current_phase_w = 0.0;
  float measured_voltage_phase_w = 0.0;
  int32_t value1 = 0;
  int32_t value2 = 0;
  int32_t value3 = 0;
  int32_t value4 = 0;
  int32_t value5 = 0;
  int32_t value6 = 0;
} __attribute__((packed));

struct TxPdoE
{
  uint32_t statusword = 0;
  uint16_t measured_temperature = 0;
  uint16_t measured_motor_voltage = 0;
  double measured_motor_position = 0.0;
  double measured_active_motor_power = 0.0;
  double measured_joint_position = 0.0;
  float measured_motor_current = 0.0;
  float measured_motor_velocity = 0.0;
  float measured_reactive_motor_power = 0.0;
  float measured_joint_velocity = 0.0;
  float measured_joint_acceleration = 0.0;
  float measured_joint_torque = 0.0;
  int32_t measured_motor_position_ticks = 0;
  int32_t measured_joint_position_ticks = 0;
  uint64_t timestamp = 0;
  float desired_current_d = 0.0;
  float measured_current_d = 0.0;
  float desired_current_q = 0.0;
  float measured_current_q = 0.0;
  float alpha = 0.0;
  float beta = 0.0;
  float duty_cycle_u = 0.0;
  float duty_cycle_v = 0.0;
  float duty_cycle_w = 0.0;
  float measured_current_phase_u = 0.0;
  float measured_current_phase_v = 0.0;
  float measured_current_phase_w = 0.0;
  float measured_voltage_phase_u = 0.0;
  float measured_voltage_phase_v = 0.0;
  float measured_voltage_phase_w = 0.0;
  float desired_motor_velocity = 0.0;
  double desired_gear_position = 0.0;
  float desired_gear_velocity = 0.0;
  double desired_joint_position = 0.0;
  float desired_joint_velocity = 0.0;
  float desired_joint_torque = 0.0;
  float measured_imu_linear_acceleration_x = 0.0;
  float measured_imu_linear_acceleration_y = 0.0;
  float measured_imu_linear_acceleration_z = 0.0;
  float measured_imu_angular_velocity_x = 0.0;
  float measured_imu_angular_velocity_y = 0.0;
  float measured_imu_angular_velocity_z = 0.0;
  float measured_imu_angular_velocity_w = 0.0;
  int32_t measured_coil_temp1 = 0;
  int32_t measured_coil_temp2 = 0;
  int32_t measured_coil_temp3 = 0;
} __attribute__((packed));

static_assert(sizeof(TxPdoE) == 204, "TxPdoE layout must match the firmware");

template <TxPdoType type>
struct TxPdoMapping;

template <>
struct TxPdoMapping<TxPdoType::A>
{
  using type = TxPdoA;
};

template <>
struct TxPdoMapping<TxPdoType::B>
{
  using type = TxPdoB;
};

template <>
struct TxPdoMapping<TxPdoType::C>
{
  using type = TxPdoC;
};

template <>
struct TxPdoMapping<TxPdoType::D>
{
  using type = TxPdoD;
};

template <>
struct TxPdoMapping<TxPdoType::E>
{
  using type = TxPdoE;
};

namespace pdo_conversion_factors
{
static constexpr double rpm_per_rads = 60.0 / (2.0 * std::numbers::pi_v<double>);

static constexpr double milli_scaling = 1000.0;
static constexpr double kilo_scaling = 0.001;

static constexpr double time_scaling = milli_scaling;  // ms
static constexpr double gain_scaling = 1.0;
static constexpr double temperature_scaling = 100.0;                           // c°C (and offset)
static constexpr double motor_voltage_scaling = 100.0;                         // cV
static constexpr double motor_current_scaling = 1.0;                           // A
static constexpr double motor_position_scaling = 1.0;                          // rad
static constexpr double motor_velocity_scaling = kilo_scaling * rpm_per_rads;  // krpm

static constexpr double joint_position_scaling = 1.0;               // rad
static constexpr double joint_velocity_scaling = rpm_per_rads;      // rpm
static constexpr double joint_acceleration_scaling = rpm_per_rads;  // rpm/s
static constexpr double joint_torque_scaling = 1.0;                 // Nm

static constexpr double time_scaling_inv = 1.0 / time_scaling;
static constexpr double gain_scaling_inv = 1.0 / gain_scaling;
static constexpr double temperature_scaling_inv = 1.0 / temperature_scaling;
static constexpr double motor_voltage_scaling_inv = 1.0 / motor_voltage_scaling;
static constexpr double motor_current_scaling_inv = 1.0 / motor_current_scaling;
static constexpr double motor_position_scaling_inv = 1.0 / motor_position_scaling;
static constexpr double motor_velocity_scaling_inv = 1.0 / motor_velocity_scaling;
static constexpr double joint_position_scaling_inv = 1.0 / joint_position_scaling;
static constexpr double joint_velocity_scaling_inv = 1.0 / joint_velocity_scaling;
static constexpr double joint_acceleration_scaling_inv = 1.0 / joint_acceleration_scaling;
static constexpr double joint_torque_scaling_inv = 1.0 / joint_torque_scaling;

static constexpr double temperature_offset = -55.0;

}  // namespace pdo_conversion_factors

template <typename PDOT>
Reading reading_from_pdo(const PDOT& pdo, const TimeStamp& receive_time, std::optional<TimeStamp>& drive_clock_epoch);

template <>
inline Reading reading_from_pdo<TxPdoA>(const TxPdoA& pdo, const TimeStamp& receive_time,
                                        [[maybe_unused]] std::optional<TimeStamp>& drive_clock_epoch)
{
  Reading reading(receive_time, Statusword(pdo.statusword, receive_time));

  using namespace pdo_conversion_factors;  // NOLINT(build/namespaces)

  reading.system_temperature = pdo.measured_temperature * temperature_scaling_inv + temperature_offset;
  reading.dc_bus_voltage = pdo.measured_motor_voltage * motor_voltage_scaling_inv;
  reading.motor_position = pdo.measured_motor_position * motor_position_scaling_inv;
  reading.joint_position = pdo.measured_joint_position * joint_position_scaling_inv;
  reading.motor_velocity = pdo.measured_motor_velocity * motor_velocity_scaling_inv;
  reading.joint_velocity = pdo.measured_joint_velocity * joint_velocity_scaling_inv;
  reading.joint_acceleration = pdo.measured_joint_acceleration * joint_acceleration_scaling_inv;
  reading.joint_torque = pdo.measured_joint_torque * joint_torque_scaling_inv;
  reading.current_q = pdo.measured_motor_current * motor_current_scaling_inv;
  reading.active_motor_power =
      pdo.measured_active_motor_power;  // Note these fields used to be called gear position and gear velocity
  reading.reactive_motor_power = pdo.measured_reactive_motor_power;

  return reading;
}

template <>
inline Reading reading_from_pdo<TxPdoB>(const TxPdoB& pdo, const TimeStamp& receive_time,
                                        [[maybe_unused]] std::optional<TimeStamp>& drive_clock_epoch)
{
  Reading reading(receive_time, Statusword(pdo.statusword, receive_time));

  using namespace pdo_conversion_factors;  // NOLINT(build/namespaces)

  reading.system_temperature = pdo.measured_temperature * temperature_scaling_inv + temperature_offset;
  reading.dc_bus_voltage = pdo.measured_motor_voltage * motor_voltage_scaling_inv;
  reading.motor_position = pdo.measured_motor_position * motor_position_scaling_inv;
  reading.joint_position = pdo.measured_joint_position * joint_position_scaling_inv;
  reading.motor_velocity = pdo.measured_motor_velocity * motor_velocity_scaling_inv;
  reading.joint_velocity = pdo.measured_joint_velocity * joint_velocity_scaling_inv;
  reading.joint_acceleration = pdo.measured_joint_acceleration * joint_acceleration_scaling_inv;
  reading.joint_torque = pdo.measured_joint_torque * joint_torque_scaling_inv;
  reading.active_motor_power =
      pdo.measured_active_motor_power;  // Note these 2 fields used to be called gear position and gear velocity
  reading.reactive_motor_power = pdo.measured_reactive_motor_power;
  reading.current_q = pdo.measured_motor_current * motor_current_scaling_inv;

  // we ignore the IMU fields so far as they are currently only used for debugging purposes

  return reading;
}

template <>
inline Reading reading_from_pdo<TxPdoC>(const TxPdoC& pdo, const TimeStamp& receive_time,
                                        std::optional<TimeStamp>& drive_clock_epoch)
{
  Reading reading(receive_time, Statusword(pdo.statusword, receive_time));

  using namespace pdo_conversion_factors;  // NOLINT(build/namespaces)

  reading.system_temperature = pdo.measured_temperature * temperature_scaling_inv + temperature_offset;
  reading.dc_bus_voltage = pdo.measured_motor_voltage * motor_voltage_scaling_inv;
  reading.motor_position = pdo.measured_motor_position * motor_position_scaling_inv;
  reading.joint_position = pdo.measured_joint_position * joint_position_scaling_inv;
  reading.motor_velocity = pdo.measured_motor_velocity * motor_velocity_scaling_inv;
  reading.joint_velocity = pdo.measured_joint_velocity * joint_velocity_scaling_inv;
  reading.joint_acceleration = pdo.measured_joint_acceleration * joint_acceleration_scaling_inv;
  reading.joint_torque = pdo.measured_joint_torque * joint_torque_scaling_inv;
  reading.active_motor_power =
      pdo.measured_active_motor_power;  // Note these 2 fields used to be called gear position and gear velocity
  reading.reactive_motor_power = pdo.measured_reactive_motor_power;
  reading.current_q = pdo.measured_motor_current * motor_current_scaling_inv;

  reading.drive_time_stamp = translate_drive_time_stamp(pdo.timestamp, receive_time, drive_clock_epoch);

  reading.current_d = pdo.measured_current_d * motor_current_scaling_inv;
  reading.current_d_commanded = pdo.desired_current_d * motor_current_scaling_inv;
  reading.current_q_commanded = pdo.desired_current_q * motor_current_scaling_inv;

  reading.duty_cycles = { pdo.duty_cycle_u, pdo.duty_cycle_v, pdo.duty_cycle_w };
  reading.phase_currents = { pdo.measured_current_phase_u, pdo.measured_current_phase_v, pdo.measured_current_phase_w };
  reading.phase_voltages = { pdo.measured_voltage_phase_u, pdo.measured_voltage_phase_v, pdo.measured_voltage_phase_w };

  reading.motor_velocity_commanded = pdo.desired_motor_velocity * motor_velocity_scaling_inv;
  reading.joint_position_commanded = pdo.desired_joint_position * joint_position_scaling_inv;
  reading.joint_velocity_commanded = pdo.desired_joint_velocity * joint_velocity_scaling_inv;
  reading.joint_torque_commanded = pdo.desired_joint_torque * joint_torque_scaling_inv;

  // we ignore the IMU fields so far as they are currently only used for debugging purposes

  return reading;
}

template <>
inline Reading reading_from_pdo<TxPdoD>([[maybe_unused]] const TxPdoD& pdo,
                                        [[maybe_unused]] const TimeStamp& receive_time,
                                        [[maybe_unused]] std::optional<TimeStamp>& drive_clock_epoch)
{
  // This has been legacy for ages and should not be used anymore
  throw std::runtime_error("D Type PDO is not supported");
}

template <>
inline Reading reading_from_pdo<TxPdoE>(const TxPdoE& pdo, const TimeStamp& receive_time,
                                        std::optional<TimeStamp>& drive_clock_epoch)
{
  Reading reading(receive_time, Statusword(pdo.statusword, receive_time));

  using namespace pdo_conversion_factors;  // NOLINT(build/namespaces)

  reading.system_temperature = pdo.measured_temperature * temperature_scaling_inv + temperature_offset;
  reading.dc_bus_voltage = pdo.measured_motor_voltage * motor_voltage_scaling_inv;
  reading.motor_position = pdo.measured_motor_position * motor_position_scaling_inv;
  reading.joint_position = pdo.measured_joint_position * joint_position_scaling_inv;
  reading.motor_velocity = pdo.measured_motor_velocity * motor_velocity_scaling_inv;
  reading.joint_velocity = pdo.measured_joint_velocity * joint_velocity_scaling_inv;
  reading.joint_acceleration = pdo.measured_joint_acceleration * joint_acceleration_scaling_inv;
  reading.joint_torque = pdo.measured_joint_torque * joint_torque_scaling_inv;
  reading.active_motor_power =
      pdo.measured_active_motor_power;  // Note these 2 fields used to be called gear position and gear velocity
  reading.reactive_motor_power = pdo.measured_reactive_motor_power;
  reading.current_q = pdo.measured_motor_current * motor_current_scaling_inv;

  reading.drive_time_stamp = translate_drive_time_stamp(pdo.timestamp, receive_time, drive_clock_epoch);

  reading.current_d = pdo.measured_current_d * motor_current_scaling_inv;
  reading.current_d_commanded = pdo.desired_current_d * motor_current_scaling_inv;
  reading.current_q_commanded = pdo.desired_current_q * motor_current_scaling_inv;

  reading.duty_cycles = { pdo.duty_cycle_u, pdo.duty_cycle_v, pdo.duty_cycle_w };
  reading.phase_currents = { pdo.measured_current_phase_u, pdo.measured_current_phase_v, pdo.measured_current_phase_w };
  reading.phase_voltages = { pdo.measured_voltage_phase_u, pdo.measured_voltage_phase_v, pdo.measured_voltage_phase_w };

  reading.motor_velocity_commanded = pdo.desired_motor_velocity * motor_velocity_scaling_inv;
  reading.joint_position_commanded = pdo.desired_joint_position * joint_position_scaling_inv;
  reading.joint_velocity_commanded = pdo.desired_joint_velocity * joint_velocity_scaling_inv;
  reading.joint_torque_commanded = pdo.desired_joint_torque * joint_torque_scaling_inv;

  reading.coil_temperatures = { pdo.measured_coil_temp1 / milli_scaling, pdo.measured_coil_temp2 / milli_scaling,
                                pdo.measured_coil_temp3 / milli_scaling };

  // we ignore the IMU fields so far as they are currently only used for debugging purposes

  return reading;
}

}  // namespace duatic::duadrive_sdk::v1
