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

#include <bit>
#include <type_traits>
#include <variant>

#include "duatic_duadrive_sdk/v1/duadrive_configuration_interface.hpp"
#include "duatic_duadrive_sdk/v1/sdo_compat.hpp"
#include "duatic_duadrive_sdk/exceptions.hpp"
#include "duatic_duadrive_sdk/v1/pdo.hpp"
namespace duatic::duadrive_sdk::v1
{

// Where a Kalman-capable filter signal's OD entries live (DirectDriveEncoders doesn't share this
// shape - it has no separate low-pass-alpha slot, see its dedicated read/write functions below).
struct FilterOdLocation
{
  uint16_t id;
  uint8_t sid_filter_type;
  uint8_t sid_kf_noise_variance;
  uint8_t sid_kf_lambda2;
  uint8_t sid_kf_gamma;
  uint8_t sid_low_pass_alpha;
};

constexpr FilterOdLocation kJointVelocityForAccelerationFilterLocation{
  .id = od::FilterJointVelocityForAccelerationId,
  .sid_filter_type = od::FilterJointVelocityForAccelerationSidFilterType,
  .sid_kf_noise_variance = od::FilterJointVelocityForAccelerationSidKfNoiseVariance,
  .sid_kf_lambda2 = od::FilterJointVelocityForAccelerationSidKfLambda2,
  .sid_kf_gamma = od::FilterJointVelocityForAccelerationSidKfGamma,
  .sid_low_pass_alpha = od::FilterJointVelocityForAccelerationSidLowPassAlpha
};

constexpr FilterOdLocation kJointAccelerationFilterLocation{
  .id = od::FilterJointAccelerationId,
  .sid_filter_type = od::FilterJointAccelerationSidFilterType,
  .sid_kf_noise_variance = od::FilterJointAccelerationSidKfNoiseVariance,
  .sid_kf_lambda2 = od::FilterJointAccelerationSidKfLambda2,
  .sid_kf_gamma = od::FilterJointAccelerationSidKfGamma,
  .sid_low_pass_alpha = od::FilterJointAccelerationSidLowPassAlpha
};

static FilterParameters read_filter_parameters_impl(ethercat_interface::EthercatDevice& device,
                                                    const FilterOdLocation& loc)
{
  const uint32_t raw_type = device.sdo_read<uint32_t>(loc.id, loc.sid_filter_type).value();
  if (raw_type == od::FilterTypeDisabled) {
    return DisableFilterParameters{};
  }
  if (raw_type == od::FilterTypeFirstOrderLowPass) {
    return LowPassFilterParameters{ .alpha = device.sdo_read<float>(loc.id, loc.sid_low_pass_alpha).value() };
  }
  if (raw_type == od::FilterTypeKalman) {
    return KalmanFilterParameters{
      .noise_variance = device.sdo_read<float>(loc.id, loc.sid_kf_noise_variance).value(),
      .lambda_squared = device.sdo_read<float>(loc.id, loc.sid_kf_lambda2).value(),
      .gamma = device.sdo_read<float>(loc.id, loc.sid_kf_gamma).value(),
    };
  }
  throw DuaDriveConfigurationError("Invalid value for 'filter type': " + std::to_string(raw_type));
}

static void write_filter_parameters_impl(ethercat_interface::EthercatDevice& device, const FilterOdLocation& loc,
                                         const FilterParameters& params)
{
  bool success = true;
  std::visit(
      [&](const auto& p) {
        using T = std::decay_t<decltype(p)>;
        if constexpr (std::is_same_v<T, DisableFilterParameters>) {
          success &= device.sdo_write<uint32_t>(od::FilterTypeDisabled, loc.id, loc.sid_filter_type).success;
        } else if constexpr (std::is_same_v<T, KalmanFilterParameters>) {
          success &= device.sdo_write<uint32_t>(od::FilterTypeKalman, loc.id, loc.sid_filter_type).success;
          success &=
              device.sdo_write<float>(static_cast<float>(p.noise_variance), loc.id, loc.sid_kf_noise_variance).success;
          success &= device.sdo_write<float>(static_cast<float>(p.lambda_squared), loc.id, loc.sid_kf_lambda2).success;
          success &= device.sdo_write<float>(static_cast<float>(p.gamma), loc.id, loc.sid_kf_gamma).success;
        } else if constexpr (std::is_same_v<T, LowPassFilterParameters>) {
          success &= device.sdo_write<uint32_t>(od::FilterTypeFirstOrderLowPass, loc.id, loc.sid_filter_type).success;
          success &= device.sdo_write<float>(static_cast<float>(p.alpha), loc.id, loc.sid_low_pass_alpha).success;
        }
      },
      params);
  if (!success) {
    throw DuaDriveAccessError("Cannot write 'filter parameters' - sdo write failed");
  }
}

// model identification of the drive
std::string DuaDriveConfigurationInterface::read_drive_model()
{
  return ethercat_device_->sdo_read<std::string>(od::Dsp402ModelId, 0).value();
}
std::string DuaDriveConfigurationInterface::read_drive_type()
{
  return ethercat_device_->sdo_read<std::string>(od::DriveTypeId, 1).value();
}
// unique serial number
std::string DuaDriveConfigurationInterface::read_drive_serial_number()
{
  // The serial number uses the custom string function
  return sdo_compat::sdo_read_custom_string(*ethercat_device_, od::HardwareSerialNumberId).value();
}
// user configurable name
std::string DuaDriveConfigurationInterface::read_drive_name()
{
  return sdo_compat::sdo_read_custom_string(*ethercat_device_, od::DriveNameId).value();
}
void DuaDriveConfigurationInterface::write_drive_name(const std::string& name)
{
  if (!sdo_compat::sdo_write_custom_string(*ethercat_device_, od::DriveNameId, name)) {
    throw DuaDriveAccessError("Cannot write custom drive name - sdo write failed");
  }
}

// Note these version information doesn't necessarly need to be super accurate :(d
Version DuaDriveConfigurationInterface::read_bootloader_version()
{
  return Version(sdo_compat::sdo_read_custom_string(*ethercat_device_, od::BootloaderVersionId).value());
}
Version DuaDriveConfigurationInterface::read_firmware_version()
{
  return Version(sdo_compat::sdo_read_custom_string(*ethercat_device_, od::FirmwareVersionId).value());
}
FirmwareInfo DuaDriveConfigurationInterface::read_firmware_build_info()
{
  FirmwareInfo info;
  const auto fw_version = read_firmware_version();
  const auto build_date = ethercat_device_->sdo_read<std::string>(od::FirmwareBuildInfoId, 0x01);
  const auto git_tag = ethercat_device_->sdo_read<std::string>(od::FirmwareBuildInfoId, 0x02);
  const auto git_hash = ethercat_device_->sdo_read<std::string>(od::FirmwareBuildInfoId, 0x03);
  auto capabilities_raw = ethercat_device_->sdo_read<uint32_t>(od::FirmwareCapabilitiesId, 0x00).value();

  if (!build_date || !git_tag || !git_hash || !capabilities_raw) {
    throw std::bad_optional_access();
  }

  info.version = fw_version;
  info.build_date = build_date.value();
  info.git_tag = git_tag.value();
  info.git_hash = git_hash.value();
  info.capabilities = std::bit_cast<FirmwareCapabilities>(capabilities_raw);
  return info;
}
SetupInfo DuaDriveConfigurationInterface::read_firmware_setup_info()
{
  SetupInfo info;

  const auto programmed_version = ethercat_device_->sdo_read<std::string>(od::DriveIdentificationInfoId, 0x01);
  const auto programmed_git_tag = ethercat_device_->sdo_read<std::string>(od::DriveIdentificationInfoId, 0x02);
  const auto programmed_git_hash = ethercat_device_->sdo_read<std::string>(od::DriveIdentificationInfoId, 0x03);
  const auto programmed_date = ethercat_device_->sdo_read<std::string>(od::DriveIdentificationInfoId, 0x05);

  if (!programmed_version || !programmed_git_tag || !programmed_git_hash || !programmed_date) {
    throw std::bad_optional_access();
  }

  info.programmed_version = programmed_version.value();
  info.programmed_git_tag = programmed_git_tag.value();
  info.programmed_git_hash = programmed_git_hash.value();
  info.programmed_date = programmed_date.value();

  return info;
}
BoardHardwareIdentification DuaDriveConfigurationInterface::read_hardware_idenfitication()
{
  BoardHardwareIdentification info;
  const auto id_logic_board = ethercat_device_->sdo_read<std::string>(od::DriveIdentificationInfoId, 0x06);
  const auto id_power_board = ethercat_device_->sdo_read<std::string>(od::DriveIdentificationInfoId, 0x07);
  const auto id_connector_board = ethercat_device_->sdo_read<std::string>(od::DriveIdentificationInfoId, 0x08);

  if (!id_logic_board || !id_power_board || !id_connector_board) {
    throw std::bad_optional_access();
  }
  info.id_connector_board = id_connector_board.value();
  info.id_logic_board = id_logic_board.value();
  info.id_power_board = id_power_board.value();
  return info;
}

// actual configuration section

// maximum current in [A]
double DuaDriveConfigurationInterface::read_maximum_current()
{
  return ethercat_device_->sdo_read<float>(od::Dsp402CurrentMaxId, 0).value() *
         pdo_conversion_factors::motor_current_scaling_inv;
}
void DuaDriveConfigurationInterface::write_maximum_current(const double maximum_current)
{
  if (!ethercat_device_->sdo_write<float>(
          static_cast<float>(maximum_current * pdo_conversion_factors::motor_current_scaling), od::Dsp402CurrentMaxId,
          0)) {
    throw DuaDriveAccessError("Cannot write maximum current - sdo write failed");
  }
}

// maximum current for freeze mode in [A]
double DuaDriveConfigurationInterface::read_maximum_freeze_current()
{
  return ethercat_device_->sdo_read<float>(od::MaximumFreezeCurrentId, 0).value() *
         pdo_conversion_factors::motor_current_scaling_inv;
}
void DuaDriveConfigurationInterface::write_maximum_freeze_current(const double maximum_freeze_current)
{
  if (!ethercat_device_->sdo_write<float>(
          static_cast<float>(maximum_freeze_current * pdo_conversion_factors::motor_current_scaling),
          od::MaximumFreezeCurrentId, 0)) {
    throw DuaDriveAccessError("Cannot write maximum freeze current - sdo write failed");
  }
}

// maximum torque on joint side in [Nm] that the drive is allowed to produce
double DuaDriveConfigurationInterface::read_maximum_joint_torque()
{
  return ethercat_device_->sdo_read<float>(od::Dsp402JointTorqueMaxId, 0).value() *
         pdo_conversion_factors::joint_torque_scaling_inv;
}
void DuaDriveConfigurationInterface::write_maximum_joint_torque(const double maximum_joint_torque)
{
  if (!ethercat_device_->sdo_write<float>(
          static_cast<float>(maximum_joint_torque * pdo_conversion_factors::joint_torque_scaling),
          od::Dsp402JointTorqueMaxId, 0)) {
    throw DuaDriveAccessError("Cannot write maximum joint torque - sdo write failed");
  }
}

// maximum allowed velocity of the motor in [rad/s]
double DuaDriveConfigurationInterface::read_maximum_motor_velocity()
{
  return ethercat_device_->sdo_read<float>(od::Dsp402MotorVelocityMaxId, 0).value() *
         pdo_conversion_factors::motor_velocity_scaling_inv;
}
void DuaDriveConfigurationInterface::write_maximum_motor_velocity(const double maximum_motor_velocity)
{
  if (!ethercat_device_->sdo_write<float>(
          static_cast<float>(maximum_motor_velocity * pdo_conversion_factors::motor_velocity_scaling),
          od::Dsp402MotorVelocityMaxId, 0)) {
    throw DuaDriveAccessError("Cannot write maximum motor velocity - sdo write failed");
  }
}

// direction - determine positive / negative turning diretion
Direction DuaDriveConfigurationInterface::read_direction()
{
  const int16_t raw = ethercat_device_->sdo_read<int16_t>(od::ControlDirectionId, 0).value();
  if (raw > 0) {
    return Direction::CW;
  } else if (raw < 0) {
    return Direction::CCW;
  }
  return Direction::NA;
}
void DuaDriveConfigurationInterface::write_direction(const Direction direction)
{
  const int16_t raw = static_cast<int16_t>(direction);
  if (!ethercat_device_->sdo_write<int16_t>(raw, od::ControlDirectionId, 0)) {
    throw DuaDriveAccessError("Cannot write direction - sdo write failed");
  }
}

// soft position limits - point where the drive goes into error mode and freezes
JointLimits DuaDriveConfigurationInterface::read_soft_position_limits()
{
  const auto lower_limit =
      ethercat_device_->sdo_read<double>(od::Dsp402SoftJointPositionLimitId, od::Dsp402SoftJointPositionLimitSidMin);
  const auto upper_limit =
      ethercat_device_->sdo_read<double>(od::Dsp402SoftJointPositionLimitId, od::Dsp402SoftJointPositionLimitSidMax);

  if (!lower_limit || !upper_limit) {
    throw std::bad_optional_access();
  }

  return JointLimits{ .lower = lower_limit.value(), .upper = upper_limit.value() };
}
void DuaDriveConfigurationInterface::write_soft_position_limits(const JointLimits& limits)
{
  if (!ethercat_device_->sdo_write<double>(limits.lower, od::Dsp402SoftJointPositionLimitId,
                                           od::Dsp402SoftJointPositionLimitSidMin)) {
    throw DuaDriveAccessError("Cannot write 'soft position limit - lower' - sdo write failed");
  }
  if (!ethercat_device_->sdo_write<double>(limits.upper, od::Dsp402SoftJointPositionLimitId,
                                           od::Dsp402SoftJointPositionLimitSidMax)) {
    throw DuaDriveAccessError("Cannot write 'soft position limit - upper' - sdo write failed");
  }
}

// hard position limits - point where the drive goes into fatal mode
JointLimits DuaDriveConfigurationInterface::read_hard_position_limits()
{
  const auto lower_limit =
      ethercat_device_->sdo_read<double>(od::Dsp402HardJointPositionLimitId, od::Dsp402HardJointPositionLimitSidMin);
  const auto upper_limit =
      ethercat_device_->sdo_read<double>(od::Dsp402HardJointPositionLimitId, od::Dsp402HardJointPositionLimitSidMax);

  if (!lower_limit || !upper_limit) {
    throw std::bad_optional_access();
  }

  return JointLimits{ .lower = lower_limit.value(), .upper = upper_limit.value() };
}
void DuaDriveConfigurationInterface::write_hard_position_limits(const JointLimits& limits)
{
  if (!ethercat_device_->sdo_write<double>(limits.lower, od::Dsp402HardJointPositionLimitId,
                                           od::Dsp402HardJointPositionLimitSidMin)) {
    throw DuaDriveAccessError("Cannot write 'hard position limit - lower' - sdo write failed");
  }
  if (!ethercat_device_->sdo_write<double>(limits.upper, od::Dsp402HardJointPositionLimitId,
                                           od::Dsp402HardJointPositionLimitSidMax)) {
    throw DuaDriveAccessError("Cannot write 'hard position limit - upper' - sdo write failed");
  }
}

// error state behavior - what shall the drive do when it enters error state
ErrorStateBehavior DuaDriveConfigurationInterface::read_error_state_behavior()
{
  const uint16_t val = ethercat_device_->sdo_read<uint16_t>(od::FSMErrorBehaviorId, 0).value();
  if (val == static_cast<uint16_t>(ErrorStateBehavior::Disable)) {
    return ErrorStateBehavior::Disable;
  } else if (val == static_cast<uint16_t>(ErrorStateBehavior::Freeze)) {
    return ErrorStateBehavior::Freeze;
  }
  throw DuaDriveConfigurationError("Invalid value for 'fsm error state behavior': " + std::to_string(val));
}
void DuaDriveConfigurationInterface::write_error_state_behavior(const ErrorStateBehavior error)
{
  const uint16_t val = static_cast<uint16_t>(error);
  if (!ethercat_device_->sdo_write<uint16_t>(val, od::FSMErrorBehaviorId, 0)) {
    throw DuaDriveAccessError("Cannot write 'fsm error behavior id' - sdo write failed");
  }
}

// state of the brake
BrakeState DuaDriveConfigurationInterface::read_current_brake_state()
{
  return static_cast<BrakeState>(ethercat_device_->sdo_read<uint32_t>(od::BrakeCurrentStateId, 0).value());
}
void DuaDriveConfigurationInterface::write_target_brake_state(const BrakeState target_state)
{
  if (!ethercat_device_->sdo_write<uint32_t>(static_cast<uint32_t>(target_state), od::BrakeTargetStateId, 0)) {
    throw DuaDriveAccessError("Cannot write 'target brake state' - sdo write failed");
  }
}

// access gains for the different control modes
PidGains DuaDriveConfigurationInterface::read_control_gains(const ControlMode& mode)
{
  if (!control_mode_to_index.contains(mode)) {
    throw DuaDriveAccessError("ControlMode not found in OD lookup table");
  }

  const auto index = control_mode_to_index.at(mode);

  const auto p =
      ethercat_device_->sdo_read<float>(index, od::GainsCommonSidP).value() * pdo_conversion_factors::gain_scaling_inv;
  const auto i =
      ethercat_device_->sdo_read<float>(index, od::GainsCommonSidI).value() * pdo_conversion_factors::gain_scaling_inv;
  const auto d =
      ethercat_device_->sdo_read<float>(index, od::GainsCommonSidD).value() * pdo_conversion_factors::gain_scaling_inv;

  return PidGains{ .p = p, .i = i, .d = d };
}
void DuaDriveConfigurationInterface::write_control_gains(const ControlMode& mode, const PidGains& gains)
{
  if (!control_mode_to_index.contains(mode)) {
    throw DuaDriveAccessError("ControlMode not found in OD lookup table");
  }

  const auto index = control_mode_to_index.at(mode);

  bool success = true;
  success &= ethercat_device_
                 ->sdo_write<float>(static_cast<float>(gains.p * pdo_conversion_factors::gain_scaling), index,
                                    od::GainsCommonSidP)
                 .success;
  success &= ethercat_device_
                 ->sdo_write<float>(static_cast<float>(gains.i * pdo_conversion_factors::gain_scaling), index,
                                    od::GainsCommonSidI)
                 .success;
  success &= ethercat_device_
                 ->sdo_write<float>(static_cast<float>(gains.d * pdo_conversion_factors::gain_scaling), index,
                                    od::GainsCommonSidD)
                 .success;
  if (!success) {
    throw DuaDriveAccessError("Cannot write 'control gains' - sdo write failed");
  }
}

// write the currently active configuration to flash
bool DuaDriveConfigurationInterface::write_configuration_to_flash()
{
  return ethercat_device_->sdo_write<uint16_t>(od::WriteConfigurationToFlash, od::FlashWriteConfigurationId, 0).success;
}

// maximum value of the current controller integrator [A]
double DuaDriveConfigurationInterface::read_maximum_current_integrator()
{
  return ethercat_device_->sdo_read<float>(od::CurrentIntegratorSaturationId, 0).value();
}
void DuaDriveConfigurationInterface::write_maximum_current_integrator(const double maximum_integrator)
{
  if (!ethercat_device_->sdo_write<float>(static_cast<float>(maximum_integrator), od::CurrentIntegratorSaturationId,
                                          0)) {
    throw DuaDriveAccessError("Cannot write 'maximum current integrator' - sdo write failed");
  }
}

// maximum value of any integrator that corresponds to a physical torque [Nm]
// used in almost all modes apart from Current and JointTorque
double DuaDriveConfigurationInterface::read_maximum_torque_integrator()
{
  return ethercat_device_->sdo_read<float>(od::JointTorqueIntegratorSaturationId, 0).value();
}
void DuaDriveConfigurationInterface::write_maximum_torque_integrator(const double maximum_integrator)
{
  if (!ethercat_device_->sdo_write<float>(static_cast<float>(maximum_integrator), od::JointTorqueIntegratorSaturationId,
                                          0)) {
    throw DuaDriveAccessError("Cannot write 'maximum torque integrator' - sdo write failed");
  }
}

double DuaDriveConfigurationInterface::read_gearbox_ratio()
{
  return ethercat_device_->sdo_read<float>(od::GearboxRatioId, 0).value();
}

// integrated fan configuration
void DuaDriveConfigurationInterface::write_fan_mode(const FanMode mode)
{
  if (!ethercat_device_->sdo_write<uint32_t>(static_cast<uint32_t>(mode), od::ControlFanId, od::ControlFanSidMode)) {
    throw DuaDriveAccessError("Cannot write 'fan mode' - sdo write failed");
  }
}
FanMode DuaDriveConfigurationInterface::read_fan_mode()
{
  return static_cast<FanMode>(ethercat_device_->sdo_read<uint32_t>(od::ControlFanId, od::ControlFanSidMode).value());
}

// target intensity in manual mode
void DuaDriveConfigurationInterface::write_fan_manual_intensity(const uint32_t intensity)
{
  if (!ethercat_device_->sdo_write<uint32_t>(static_cast<uint32_t>(intensity), od::ControlFanId,
                                             od::ControlFanSidIntensity)) {
    throw DuaDriveAccessError("Cannot write 'fan intensity' - sdo write failed");
  }
}
uint32_t DuaDriveConfigurationInterface::read_fan_manual_intensity()
{
  return ethercat_device_->sdo_read<uint32_t>(od::ControlFanId, od::ControlFanSidIntensity).value();
}

// range in auto mode for selecting intensity
void DuaDriveConfigurationInterface::write_fan_auto_range(const float lower_temperature, const float upper_temperature)
{
  if (!ethercat_device_->sdo_write<float>(lower_temperature, od::ControlFanId, od::ControlFanSidLowerTemperature)) {
    throw DuaDriveAccessError("Cannot write 'fan lower temperature' - sdo write failed");
  }
  if (!ethercat_device_->sdo_write<float>(upper_temperature, od::ControlFanId, od::ControlFanSidUpperTemperature)) {
    throw DuaDriveAccessError("Cannot write 'fan upper temperature' - sdo write failed");
  }
}
std::pair<float, float> DuaDriveConfigurationInterface::read_fan_auto_range()
{
  const auto lower_temperature =
      ethercat_device_->sdo_read<float>(od::ControlFanId, od::ControlFanSidLowerTemperature).value();
  const auto upper_temperature =
      ethercat_device_->sdo_read<float>(od::ControlFanId, od::ControlFanSidUpperTemperature).value();

  return { lower_temperature, upper_temperature };
}

// Joint velocity used for acceleration estimation.
FilterParameters DuaDriveConfigurationInterface::read_joint_velocity_for_acceleration_filter_parameters()
{
  return read_filter_parameters_impl(*ethercat_device_, kJointVelocityForAccelerationFilterLocation);
}
void DuaDriveConfigurationInterface::write_joint_velocity_for_acceleration_filter_parameters(
    const FilterParameters& params)
{
  write_filter_parameters_impl(*ethercat_device_, kJointVelocityForAccelerationFilterLocation, params);
}

// Joint acceleration.
FilterParameters DuaDriveConfigurationInterface::read_joint_acceleration_filter_parameters()
{
  return read_filter_parameters_impl(*ethercat_device_, kJointAccelerationFilterLocation);
}
void DuaDriveConfigurationInterface::write_joint_acceleration_filter_parameters(const FilterParameters& params)
{
  write_filter_parameters_impl(*ethercat_device_, kJointAccelerationFilterLocation, params);
}

// Direct-drive motor/joint encoder alpha filters.
MotorJointFilterParameters DuaDriveConfigurationInterface::read_motor_joint_filter_parameters()
{
  const uint32_t raw_type =
      ethercat_device_->sdo_read<uint32_t>(od::FilterDirectDriveEncodersId, od::FilterDirectDriveEncodersSidFilterType)
          .value();

  if (raw_type == od::FilterTypeDisabled) {
    return DisableFilterParameters{};
  }
  if (raw_type == od::FilterTypeKalman || raw_type == od::FilterTypeFirstOrderLowPass) {
    return EncoderAlphaFilterParameters{
      .motor_encoder_position_alpha = ethercat_device_
                                          ->sdo_read<float>(od::FilterDirectDriveEncodersId,
                                                            od::FilterDirectDriveEncodersSidMotorEncoderPositionAlpha)
                                          .value(),
      .joint_encoder_position_alpha = ethercat_device_
                                          ->sdo_read<float>(od::FilterDirectDriveEncodersId,
                                                            od::FilterDirectDriveEncodersSidJointEncoderPositionAlpha)
                                          .value(),
      .joint_encoder_velocity_alpha = ethercat_device_
                                          ->sdo_read<float>(od::FilterDirectDriveEncodersId,
                                                            od::FilterDirectDriveEncodersSidJointEncoderVelocityAlpha)
                                          .value(),
      .motor_encoder_velocity_alpha = ethercat_device_
                                          ->sdo_read<float>(od::FilterDirectDriveEncodersId,
                                                            od::FilterDirectDriveEncodersSidMotorEncoderVelocityAlpha)
                                          .value(),
    };
  }
  throw DuaDriveConfigurationError("Invalid value for 'filter type': " + std::to_string(raw_type));
}

void DuaDriveConfigurationInterface::write_motor_joint_filter_parameters(const MotorJointFilterParameters& params)
{
  bool success = true;
  std::visit(
      [&](const auto& p) {
        using T = std::decay_t<decltype(p)>;
        if constexpr (std::is_same_v<T, DisableFilterParameters>) {
          success &= ethercat_device_
                         ->sdo_write<uint32_t>(od::FilterTypeDisabled, od::FilterDirectDriveEncodersId,
                                               od::FilterDirectDriveEncodersSidFilterType)
                         .success;
        } else if constexpr (std::is_same_v<T, EncoderAlphaFilterParameters>) {
          success &= ethercat_device_
                         ->sdo_write<uint32_t>(od::FilterTypeFirstOrderLowPass, od::FilterDirectDriveEncodersId,
                                               od::FilterDirectDriveEncodersSidFilterType)
                         .success;
          success &= ethercat_device_
                         ->sdo_write<float>(static_cast<float>(p.motor_encoder_position_alpha),
                                            od::FilterDirectDriveEncodersId,
                                            od::FilterDirectDriveEncodersSidMotorEncoderPositionAlpha)
                         .success;
          success &= ethercat_device_
                         ->sdo_write<float>(static_cast<float>(p.joint_encoder_position_alpha),
                                            od::FilterDirectDriveEncodersId,
                                            od::FilterDirectDriveEncodersSidJointEncoderPositionAlpha)
                         .success;
          success &= ethercat_device_
                         ->sdo_write<float>(static_cast<float>(p.joint_encoder_velocity_alpha),
                                            od::FilterDirectDriveEncodersId,
                                            od::FilterDirectDriveEncodersSidJointEncoderVelocityAlpha)
                         .success;
          success &= ethercat_device_
                         ->sdo_write<float>(static_cast<float>(p.motor_encoder_velocity_alpha),
                                            od::FilterDirectDriveEncodersId,
                                            od::FilterDirectDriveEncodersSidMotorEncoderVelocityAlpha)
                         .success;
        }
      },
      params);
  if (!success) {
    throw DuaDriveAccessError("Cannot write 'motor/joint filter parameters' - sdo write failed");
  }
}

}  // namespace duatic::duadrive_sdk::v1
