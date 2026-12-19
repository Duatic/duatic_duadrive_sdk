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
#include <initializer_list>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <variant>

#include "duatic_duadrive_sdk/v1/detail/duadrive_configuration_interface_real.hpp"
#include "duatic_duadrive_sdk/v1/sdo_compat.hpp"
#include "duatic_duadrive_sdk/exceptions.hpp"
#include "duatic_duadrive_sdk/v1/pdo.hpp"

namespace duatic::duadrive_sdk::v1
{

// Logs and throws the error for a failed SDO access of a configuration entry - a
// DuaDriveObjectNotFoundError (logged as a warning) if the drive does not have the object, a
// DuaDriveAccessError (logged as an error) otherwise.
[[noreturn]] static void throw_sdo_access_error(message_logger::Logger& logger, std::string_view access,
                                                const std::string& field_name,
                                                const std::optional<ecat_interface::MailboxEvent>& diagnostics)
{
  const std::string reason = diagnostics ? " (" + diagnostics->description + ")" : "";
  if (diagnostics && diagnostics->is_missing_object()) {
    logging::warning(logger) << "'" << field_name << "' is not supported by the drive's firmware" << reason;
    throw DuaDriveObjectNotFoundError("Cannot " + std::string(access) + " '" + field_name +
                                      "' - not supported by the drive's firmware" + reason);
  }
  logging::error(logger) << "Failed to " << access << " '" << field_name << "' via SDO" << reason;
  throw DuaDriveAccessError("Cannot " + std::string(access) + " '" + field_name + "' - sdo " + std::string(access) +
                            " failed" + reason);
}

// Unwraps the result of an SDO read (ecat_interface::EthercatDevice::sdo_read or sdo_compat's
// custom-string helper), logging and throwing a descriptive DuaDriveAccessError on failure - a
// DuaDriveObjectNotFoundError if the drive does not have the object - instead of letting a bare
// std::bad_optional_access propagate from .value().
template <typename Wrapper>
static auto unwrap_or_throw(Wrapper wrapper, message_logger::Logger& logger, const std::string& field_name)
{
  if (!wrapper.has_value()) {
    throw_sdo_access_error(logger, "read", field_name, wrapper.diagnostics().mailbox_diagnostics);
  }
  return std::move(wrapper).value();
}

// Parses a version string read from the drive, throwing DuaDriveAccessError if it is malformed.
static Version parse_version_or_throw(const std::string& str, message_logger::Logger& logger,
                                      const std::string& field_name)
{
  try {
    return Version(str);
  } catch (const std::invalid_argument& ex) {
    logging::error(logger) << "Failed to parse '" << field_name << "' from '" << str << "': " << ex.what();
    throw DuaDriveAccessError("Cannot read '" + field_name + "' - invalid version string '" + str + "'");
  }
}

// Logs and throws a descriptive DuaDriveAccessError if an SDO write did not succeed - a
// DuaDriveObjectNotFoundError if the drive does not have the object.
static void throw_if_write_failed(const ecat_interface::SDOWriteResult& result, message_logger::Logger& logger,
                                  const std::string& field_name)
{
  if (!result.success) {
    throw_sdo_access_error(logger, "write", field_name, result.mailbox_diagnostics);
  }
}

// Throws for the first failed write of a multi-entry write, after all entries were attempted
static void throw_if_any_write_failed(std::initializer_list<ecat_interface::SDOWriteResult> results,
                                      message_logger::Logger& logger, const std::string& field_name)
{
  for (const auto& result : results) {
    throw_if_write_failed(result, logger, field_name);
  }
}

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

static FilterParameters read_filter_parameters_impl(ecat_interface::EthercatDevice& device,
                                                    message_logger::Logger& logger, const FilterOdLocation& loc)
{
  const uint32_t raw_type =
      unwrap_or_throw(device.sdo_read<uint32_t>(loc.id, loc.sid_filter_type), logger, "filter type");
  if (raw_type == od::FilterTypeDisabled) {
    return DisableFilterParameters{};
  }
  if (raw_type == od::FilterTypeFirstOrderLowPass) {
    return LowPassFilterParameters{ .alpha = unwrap_or_throw(device.sdo_read<float>(loc.id, loc.sid_low_pass_alpha),
                                                             logger, "filter low-pass alpha") };
  }
  if (raw_type == od::FilterTypeKalman) {
    return KalmanFilterParameters{
      .noise_variance = unwrap_or_throw(device.sdo_read<float>(loc.id, loc.sid_kf_noise_variance), logger,
                                        "filter Kalman noise variance"),
      .lambda_squared =
          unwrap_or_throw(device.sdo_read<float>(loc.id, loc.sid_kf_lambda2), logger, "filter Kalman lambda^2"),
      .gamma = unwrap_or_throw(device.sdo_read<float>(loc.id, loc.sid_kf_gamma), logger, "filter Kalman gamma"),
    };
  }
  throw DuaDriveConfigurationError("Invalid value for 'filter type': " + std::to_string(raw_type));
}

static void write_filter_parameters_impl(ecat_interface::EthercatDevice& device, message_logger::Logger& logger,
                                         const FilterOdLocation& loc, const FilterParameters& params)
{
  std::visit(
      [&](const auto& p) {
        using T = std::decay_t<decltype(p)>;
        if constexpr (std::is_same_v<T, DisableFilterParameters>) {
          throw_if_write_failed(device.sdo_write<uint32_t>(od::FilterTypeDisabled, loc.id, loc.sid_filter_type), logger,
                                "filter parameters");
        } else if constexpr (std::is_same_v<T, KalmanFilterParameters>) {
          throw_if_any_write_failed(
              { device.sdo_write<uint32_t>(od::FilterTypeKalman, loc.id, loc.sid_filter_type),
                device.sdo_write<float>(static_cast<float>(p.noise_variance), loc.id, loc.sid_kf_noise_variance),
                device.sdo_write<float>(static_cast<float>(p.lambda_squared), loc.id, loc.sid_kf_lambda2),
                device.sdo_write<float>(static_cast<float>(p.gamma), loc.id, loc.sid_kf_gamma) },
              logger, "filter parameters");
        } else if constexpr (std::is_same_v<T, LowPassFilterParameters>) {
          throw_if_any_write_failed(
              { device.sdo_write<uint32_t>(od::FilterTypeFirstOrderLowPass, loc.id, loc.sid_filter_type),
                device.sdo_write<float>(static_cast<float>(p.alpha), loc.id, loc.sid_low_pass_alpha) },
              logger, "filter parameters");
        }
      },
      params);
}

// model identification of the drive
std::string DuaDriveConfigurationInterfaceReal::read_drive_model()
{
  return unwrap_or_throw(ethercat_device_->sdo_read<std::string>(od::Dsp402ModelId, 0), logger_, "drive model");
}

std::string DuaDriveConfigurationInterfaceReal::read_drive_type()
{
  return unwrap_or_throw(ethercat_device_->sdo_read<std::string>(od::DriveTypeId, 1), logger_, "drive type");
}

// unique serial number
std::string DuaDriveConfigurationInterfaceReal::read_drive_serial_number()
{
  // The serial number uses the custom string function
  return unwrap_or_throw(sdo_compat::sdo_read_custom_string(*ethercat_device_, od::HardwareSerialNumberId), logger_,
                         "drive serial number");
}

// user configurable name
std::string DuaDriveConfigurationInterfaceReal::read_drive_name()
{
  return unwrap_or_throw(sdo_compat::sdo_read_custom_string(*ethercat_device_, od::DriveNameId), logger_, "drive name");
}

void DuaDriveConfigurationInterfaceReal::write_drive_name(const std::string& name)
{
  throw_if_write_failed(sdo_compat::sdo_write_custom_string(*ethercat_device_, od::DriveNameId, name), logger_,
                        "drive name");
}

// Note these version information doesn't necessarily need to be super accurate :(
Version DuaDriveConfigurationInterfaceReal::read_bootloader_version()
{
  return parse_version_or_throw(
      unwrap_or_throw(sdo_compat::sdo_read_custom_string(*ethercat_device_, od::BootloaderVersionId), logger_,
                      "bootloader version"),
      logger_, "bootloader version");
}

Version DuaDriveConfigurationInterfaceReal::read_firmware_version()
{
  return parse_version_or_throw(
      unwrap_or_throw(sdo_compat::sdo_read_custom_string(*ethercat_device_, od::FirmwareVersionId), logger_,
                      "firmware version"),
      logger_, "firmware version");
}

FirmwareInfo DuaDriveConfigurationInterfaceReal::read_firmware_build_info()
{
  FirmwareInfo info;
  info.version = read_firmware_version();
  info.build_date = unwrap_or_throw(ethercat_device_->sdo_read<std::string>(od::FirmwareBuildInfoId, 0x01), logger_,
                                    "firmware build date");
  info.git_tag = unwrap_or_throw(ethercat_device_->sdo_read<std::string>(od::FirmwareBuildInfoId, 0x02), logger_,
                                 "firmware git tag");
  info.git_hash = unwrap_or_throw(ethercat_device_->sdo_read<std::string>(od::FirmwareBuildInfoId, 0x03), logger_,
                                  "firmware git hash");
  const auto capabilities_raw = unwrap_or_throw(ethercat_device_->sdo_read<uint32_t>(od::FirmwareCapabilitiesId, 0x00),
                                                logger_, "firmware capabilities");
  info.capabilities = std::bit_cast<FirmwareCapabilities>(capabilities_raw);
  return info;
}

SetupInfo DuaDriveConfigurationInterfaceReal::read_firmware_setup_info()
{
  SetupInfo info;

  info.programmed_version =
      unwrap_or_throw(ethercat_device_->sdo_read<std::string>(od::DriveIdentificationInfoId, 0x01), logger_,
                      "programmed firmware version");
  info.programmed_git_tag =
      unwrap_or_throw(ethercat_device_->sdo_read<std::string>(od::DriveIdentificationInfoId, 0x02), logger_,
                      "programmed firmware git tag");
  info.programmed_git_hash =
      unwrap_or_throw(ethercat_device_->sdo_read<std::string>(od::DriveIdentificationInfoId, 0x03), logger_,
                      "programmed firmware git hash");
  info.programmed_date = unwrap_or_throw(ethercat_device_->sdo_read<std::string>(od::DriveIdentificationInfoId, 0x05),
                                         logger_, "programmed firmware date");

  return info;
}

BoardHardwareIdentification DuaDriveConfigurationInterfaceReal::read_hardware_identification()
{
  BoardHardwareIdentification info;
  info.id_logic_board = unwrap_or_throw(ethercat_device_->sdo_read<std::string>(od::DriveIdentificationInfoId, 0x06),
                                        logger_, "logic board id");
  info.id_power_board = unwrap_or_throw(ethercat_device_->sdo_read<std::string>(od::DriveIdentificationInfoId, 0x07),
                                        logger_, "power board id");
  info.id_connector_board = unwrap_or_throw(
      ethercat_device_->sdo_read<std::string>(od::DriveIdentificationInfoId, 0x08), logger_, "connector board id");
  return info;
}

// actual configuration section

// maximum current in [A]
double DuaDriveConfigurationInterfaceReal::read_maximum_current()
{
  return unwrap_or_throw(ethercat_device_->sdo_read<float>(od::Dsp402CurrentMaxId, 0), logger_, "maximum current") *
         pdo_conversion_factors::motor_current_scaling_inv;
}

void DuaDriveConfigurationInterfaceReal::write_maximum_current(const double maximum_current)
{
  throw_if_write_failed(ethercat_device_->sdo_write<float>(
                            static_cast<float>(maximum_current * pdo_conversion_factors::motor_current_scaling),
                            od::Dsp402CurrentMaxId, 0),
                        logger_, "maximum current");
}

// maximum current for freeze mode in [A]
double DuaDriveConfigurationInterfaceReal::read_maximum_freeze_current()
{
  return unwrap_or_throw(ethercat_device_->sdo_read<float>(od::MaximumFreezeCurrentId, 0), logger_,
                         "maximum freeze current") *
         pdo_conversion_factors::motor_current_scaling_inv;
}

void DuaDriveConfigurationInterfaceReal::write_maximum_freeze_current(const double maximum_freeze_current)
{
  throw_if_write_failed(ethercat_device_->sdo_write<float>(
                            static_cast<float>(maximum_freeze_current * pdo_conversion_factors::motor_current_scaling),
                            od::MaximumFreezeCurrentId, 0),
                        logger_, "maximum freeze current");
}

// maximum torque on joint side in [Nm] that the drive is allowed to produce
double DuaDriveConfigurationInterfaceReal::read_maximum_joint_torque()
{
  return unwrap_or_throw(ethercat_device_->sdo_read<float>(od::Dsp402JointTorqueMaxId, 0), logger_,
                         "maximum joint torque") *
         pdo_conversion_factors::joint_torque_scaling_inv;
}

void DuaDriveConfigurationInterfaceReal::write_maximum_joint_torque(const double maximum_joint_torque)
{
  throw_if_write_failed(ethercat_device_->sdo_write<float>(
                            static_cast<float>(maximum_joint_torque * pdo_conversion_factors::joint_torque_scaling),
                            od::Dsp402JointTorqueMaxId, 0),
                        logger_, "maximum joint torque");
}

// maximum allowed velocity of the motor in [rad/s]
double DuaDriveConfigurationInterfaceReal::read_maximum_motor_velocity()
{
  return unwrap_or_throw(ethercat_device_->sdo_read<float>(od::Dsp402MotorVelocityMaxId, 0), logger_,
                         "maximum motor velocity") *
         pdo_conversion_factors::motor_velocity_scaling_inv;
}

void DuaDriveConfigurationInterfaceReal::write_maximum_motor_velocity(const double maximum_motor_velocity)
{
  throw_if_write_failed(ethercat_device_->sdo_write<float>(
                            static_cast<float>(maximum_motor_velocity * pdo_conversion_factors::motor_velocity_scaling),
                            od::Dsp402MotorVelocityMaxId, 0),
                        logger_, "maximum motor velocity");
}

// direction - determine positive / negative turning direction
Direction DuaDriveConfigurationInterfaceReal::read_direction()
{
  const int16_t raw =
      unwrap_or_throw(ethercat_device_->sdo_read<int16_t>(od::ControlDirectionId, 0), logger_, "direction");
  if (raw > 0) {
    return Direction::CW;
  } else if (raw < 0) {
    return Direction::CCW;
  }
  return Direction::NA;
}

void DuaDriveConfigurationInterfaceReal::write_direction(const Direction direction)
{
  if (direction == Direction::NA) {
    throw DuaDriveConfigurationError("Cannot write 'direction' - Direction::NA is not a valid direction");
  }
  const int16_t raw = static_cast<int16_t>(direction);
  throw_if_write_failed(ethercat_device_->sdo_write<int16_t>(raw, od::ControlDirectionId, 0), logger_, "direction");
}

// soft position limits - point where the drive goes into error mode and freezes
JointLimits DuaDriveConfigurationInterfaceReal::read_soft_position_limits()
{
  const auto lower_limit = unwrap_or_throw(
      ethercat_device_->sdo_read<double>(od::Dsp402SoftJointPositionLimitId, od::Dsp402SoftJointPositionLimitSidMin),
      logger_, "soft position limit - lower");
  const auto upper_limit = unwrap_or_throw(
      ethercat_device_->sdo_read<double>(od::Dsp402SoftJointPositionLimitId, od::Dsp402SoftJointPositionLimitSidMax),
      logger_, "soft position limit - upper");

  return JointLimits{ .lower = lower_limit, .upper = upper_limit };
}

void DuaDriveConfigurationInterfaceReal::write_soft_position_limits(const JointLimits& limits)
{
  throw_if_write_failed(ethercat_device_->sdo_write<double>(limits.lower, od::Dsp402SoftJointPositionLimitId,
                                                            od::Dsp402SoftJointPositionLimitSidMin),
                        logger_, "soft position limit - lower");
  throw_if_write_failed(ethercat_device_->sdo_write<double>(limits.upper, od::Dsp402SoftJointPositionLimitId,
                                                            od::Dsp402SoftJointPositionLimitSidMax),
                        logger_, "soft position limit - upper");
}

// hard position limits - point where the drive goes into fatal mode
JointLimits DuaDriveConfigurationInterfaceReal::read_hard_position_limits()
{
  const auto lower_limit = unwrap_or_throw(
      ethercat_device_->sdo_read<double>(od::Dsp402HardJointPositionLimitId, od::Dsp402HardJointPositionLimitSidMin),
      logger_, "hard position limit - lower");
  const auto upper_limit = unwrap_or_throw(
      ethercat_device_->sdo_read<double>(od::Dsp402HardJointPositionLimitId, od::Dsp402HardJointPositionLimitSidMax),
      logger_, "hard position limit - upper");

  return JointLimits{ .lower = lower_limit, .upper = upper_limit };
}

void DuaDriveConfigurationInterfaceReal::write_hard_position_limits(const JointLimits& limits)
{
  throw_if_write_failed(ethercat_device_->sdo_write<double>(limits.lower, od::Dsp402HardJointPositionLimitId,
                                                            od::Dsp402HardJointPositionLimitSidMin),
                        logger_, "hard position limit - lower");
  throw_if_write_failed(ethercat_device_->sdo_write<double>(limits.upper, od::Dsp402HardJointPositionLimitId,
                                                            od::Dsp402HardJointPositionLimitSidMax),
                        logger_, "hard position limit - upper");
}

// error state behavior - what shall the drive do when it enters error state
ErrorStateBehavior DuaDriveConfigurationInterfaceReal::read_error_state_behavior()
{
  const uint16_t val = unwrap_or_throw(ethercat_device_->sdo_read<uint16_t>(od::FSMErrorBehaviorId, 0), logger_,
                                       "fsm error state behavior");
  if (val == static_cast<uint16_t>(ErrorStateBehavior::Disable)) {
    return ErrorStateBehavior::Disable;
  } else if (val == static_cast<uint16_t>(ErrorStateBehavior::Freeze)) {
    return ErrorStateBehavior::Freeze;
  }
  throw DuaDriveConfigurationError("Invalid value for 'fsm error state behavior': " + std::to_string(val));
}

void DuaDriveConfigurationInterfaceReal::write_error_state_behavior(const ErrorStateBehavior error)
{
  const uint16_t val = static_cast<uint16_t>(error);
  throw_if_write_failed(ethercat_device_->sdo_write<uint16_t>(val, od::FSMErrorBehaviorId, 0), logger_,
                        "fsm error behavior id");
}

// state of the brake
BrakeState DuaDriveConfigurationInterfaceReal::read_current_brake_state()
{
  const uint32_t val =
      unwrap_or_throw(ethercat_device_->sdo_read<uint32_t>(od::BrakeCurrentStateId, 0), logger_, "current brake state");
  if (val == static_cast<uint32_t>(BrakeState::Engaged)) {
    return BrakeState::Engaged;
  } else if (val == static_cast<uint32_t>(BrakeState::Excited)) {
    return BrakeState::Excited;
  } else if (val == static_cast<uint32_t>(BrakeState::Holding)) {
    return BrakeState::Holding;
  }
  throw DuaDriveConfigurationError("Invalid value for 'current brake state': " + std::to_string(val));
}

void DuaDriveConfigurationInterfaceReal::write_target_brake_state(const BrakeState target_state)
{
  throw_if_write_failed(
      ethercat_device_->sdo_write<uint32_t>(static_cast<uint32_t>(target_state), od::BrakeTargetStateId, 0), logger_,
      "target brake state");
}

// access gains for the different control modes
PidGains DuaDriveConfigurationInterfaceReal::read_control_gains(const ControlMode& mode)
{
  if (!control_mode_to_index.contains(mode)) {
    throw DuaDriveAccessError("ControlMode not found in OD lookup table");
  }

  const auto index = control_mode_to_index.at(mode);

  const auto p =
      unwrap_or_throw(ethercat_device_->sdo_read<float>(index, od::GainsCommonSidP), logger_, "control gains P") *
      pdo_conversion_factors::gain_scaling_inv;
  const auto i =
      unwrap_or_throw(ethercat_device_->sdo_read<float>(index, od::GainsCommonSidI), logger_, "control gains I") *
      pdo_conversion_factors::gain_scaling_inv;
  const auto d =
      unwrap_or_throw(ethercat_device_->sdo_read<float>(index, od::GainsCommonSidD), logger_, "control gains D") *
      pdo_conversion_factors::gain_scaling_inv;

  return PidGains{ .p = p, .i = i, .d = d };
}

void DuaDriveConfigurationInterfaceReal::write_control_gains(const ControlMode& mode, const PidGains& gains)
{
  if (!control_mode_to_index.contains(mode)) {
    throw DuaDriveAccessError("ControlMode not found in OD lookup table");
  }

  const auto index = control_mode_to_index.at(mode);

  throw_if_any_write_failed(
      { ethercat_device_->sdo_write<float>(static_cast<float>(gains.p * pdo_conversion_factors::gain_scaling), index,
                                           od::GainsCommonSidP),
        ethercat_device_->sdo_write<float>(static_cast<float>(gains.i * pdo_conversion_factors::gain_scaling), index,
                                           od::GainsCommonSidI),
        ethercat_device_->sdo_write<float>(static_cast<float>(gains.d * pdo_conversion_factors::gain_scaling), index,
                                           od::GainsCommonSidD) },
      logger_, "control gains");
}

// write the currently active configuration to flash
bool DuaDriveConfigurationInterfaceReal::write_configuration_to_flash()
{
  return ethercat_device_->sdo_write<uint16_t>(od::WriteConfigurationToFlash, od::FlashWriteConfigurationId, 0).success;
}

// maximum value of the current controller integrator [A]
double DuaDriveConfigurationInterfaceReal::read_maximum_current_integrator()
{
  return unwrap_or_throw(ethercat_device_->sdo_read<float>(od::CurrentIntegratorSaturationId, 0), logger_,
                         "maximum current integrator");
}

void DuaDriveConfigurationInterfaceReal::write_maximum_current_integrator(const double maximum_integrator)
{
  throw_if_write_failed(
      ethercat_device_->sdo_write<float>(static_cast<float>(maximum_integrator), od::CurrentIntegratorSaturationId, 0),
      logger_, "maximum current integrator");
}

// maximum value of any integrator that corresponds to a physical torque [Nm]
// used in almost all modes apart from Current and JointTorque
double DuaDriveConfigurationInterfaceReal::read_maximum_torque_integrator()
{
  return unwrap_or_throw(ethercat_device_->sdo_read<float>(od::JointTorqueIntegratorSaturationId, 0), logger_,
                         "maximum torque integrator");
}

void DuaDriveConfigurationInterfaceReal::write_maximum_torque_integrator(const double maximum_integrator)
{
  throw_if_write_failed(ethercat_device_->sdo_write<float>(static_cast<float>(maximum_integrator),
                                                           od::JointTorqueIntegratorSaturationId, 0),
                        logger_, "maximum torque integrator");
}

double DuaDriveConfigurationInterfaceReal::read_gearbox_ratio()
{
  return unwrap_or_throw(ethercat_device_->sdo_read<float>(od::GearboxRatioId, 0), logger_, "gearbox ratio");
}

// integrated fan configuration
void DuaDriveConfigurationInterfaceReal::write_fan_mode(const FanMode mode)
{
  throw_if_write_failed(
      ethercat_device_->sdo_write<uint32_t>(static_cast<uint32_t>(mode), od::ControlFanId, od::ControlFanSidMode),
      logger_, "fan mode");
}

FanMode DuaDriveConfigurationInterfaceReal::read_fan_mode()
{
  const uint32_t val = unwrap_or_throw(ethercat_device_->sdo_read<uint32_t>(od::ControlFanId, od::ControlFanSidMode),
                                       logger_, "fan mode");
  if (val == static_cast<uint32_t>(FanMode::Off)) {
    return FanMode::Off;
  } else if (val == static_cast<uint32_t>(FanMode::Auto)) {
    return FanMode::Auto;
  } else if (val == static_cast<uint32_t>(FanMode::Manual)) {
    return FanMode::Manual;
  }
  throw DuaDriveConfigurationError("Invalid value for 'fan mode': " + std::to_string(val));
}

// target intensity in manual mode
void DuaDriveConfigurationInterfaceReal::write_fan_manual_intensity(const uint32_t intensity)
{
  throw_if_write_failed(ethercat_device_->sdo_write<uint32_t>(static_cast<uint32_t>(intensity), od::ControlFanId,
                                                              od::ControlFanSidIntensity),
                        logger_, "fan intensity");
}

uint32_t DuaDriveConfigurationInterfaceReal::read_fan_manual_intensity()
{
  return unwrap_or_throw(ethercat_device_->sdo_read<uint32_t>(od::ControlFanId, od::ControlFanSidIntensity), logger_,
                         "fan intensity");
}

// range in auto mode for selecting intensity
void DuaDriveConfigurationInterfaceReal::write_fan_auto_range(const float lower_temperature,
                                                              const float upper_temperature)
{
  throw_if_write_failed(
      ethercat_device_->sdo_write<float>(lower_temperature, od::ControlFanId, od::ControlFanSidLowerTemperature),
      logger_, "fan lower temperature");
  throw_if_write_failed(
      ethercat_device_->sdo_write<float>(upper_temperature, od::ControlFanId, od::ControlFanSidUpperTemperature),
      logger_, "fan upper temperature");
}

std::pair<float, float> DuaDriveConfigurationInterfaceReal::read_fan_auto_range()
{
  const auto lower_temperature =
      unwrap_or_throw(ethercat_device_->sdo_read<float>(od::ControlFanId, od::ControlFanSidLowerTemperature), logger_,
                      "fan lower temperature");
  const auto upper_temperature =
      unwrap_or_throw(ethercat_device_->sdo_read<float>(od::ControlFanId, od::ControlFanSidUpperTemperature), logger_,
                      "fan upper temperature");

  return { lower_temperature, upper_temperature };
}

// Joint velocity used for acceleration estimation.
FilterParameters DuaDriveConfigurationInterfaceReal::read_joint_velocity_for_acceleration_filter_parameters()
{
  return read_filter_parameters_impl(*ethercat_device_, logger_, kJointVelocityForAccelerationFilterLocation);
}

void DuaDriveConfigurationInterfaceReal::write_joint_velocity_for_acceleration_filter_parameters(
    const FilterParameters& params)
{
  write_filter_parameters_impl(*ethercat_device_, logger_, kJointVelocityForAccelerationFilterLocation, params);
}

// Joint acceleration.
FilterParameters DuaDriveConfigurationInterfaceReal::read_joint_acceleration_filter_parameters()
{
  return read_filter_parameters_impl(*ethercat_device_, logger_, kJointAccelerationFilterLocation);
}

void DuaDriveConfigurationInterfaceReal::write_joint_acceleration_filter_parameters(const FilterParameters& params)
{
  write_filter_parameters_impl(*ethercat_device_, logger_, kJointAccelerationFilterLocation, params);
}

// Direct-drive motor/joint encoder alpha filters.
MotorJointFilterParameters DuaDriveConfigurationInterfaceReal::read_motor_joint_filter_parameters()
{
  const uint32_t raw_type = unwrap_or_throw(
      ethercat_device_->sdo_read<uint32_t>(od::FilterDirectDriveEncodersId, od::FilterDirectDriveEncodersSidFilterType),
      logger_, "motor/joint filter type");

  if (raw_type == od::FilterTypeDisabled) {
    return DisableFilterParameters{};
  }
  if (raw_type == od::FilterTypeKalman || raw_type == od::FilterTypeFirstOrderLowPass) {
    return EncoderAlphaFilterParameters{
      .motor_encoder_position_alpha =
          unwrap_or_throw(ethercat_device_->sdo_read<float>(od::FilterDirectDriveEncodersId,
                                                            od::FilterDirectDriveEncodersSidMotorEncoderPositionAlpha),
                          logger_, "motor encoder position alpha"),
      .joint_encoder_position_alpha =
          unwrap_or_throw(ethercat_device_->sdo_read<float>(od::FilterDirectDriveEncodersId,
                                                            od::FilterDirectDriveEncodersSidJointEncoderPositionAlpha),
                          logger_, "joint encoder position alpha"),
      .joint_encoder_velocity_alpha =
          unwrap_or_throw(ethercat_device_->sdo_read<float>(od::FilterDirectDriveEncodersId,
                                                            od::FilterDirectDriveEncodersSidJointEncoderVelocityAlpha),
                          logger_, "joint encoder velocity alpha"),
      .motor_encoder_velocity_alpha =
          unwrap_or_throw(ethercat_device_->sdo_read<float>(od::FilterDirectDriveEncodersId,
                                                            od::FilterDirectDriveEncodersSidMotorEncoderVelocityAlpha),
                          logger_, "motor encoder velocity alpha"),
    };
  }
  throw DuaDriveConfigurationError("Invalid value for 'filter type': " + std::to_string(raw_type));
}

void DuaDriveConfigurationInterfaceReal::write_motor_joint_filter_parameters(const MotorJointFilterParameters& params)
{
  std::visit(
      [&](const auto& p) {
        using T = std::decay_t<decltype(p)>;
        if constexpr (std::is_same_v<T, DisableFilterParameters>) {
          throw_if_write_failed(ethercat_device_->sdo_write<uint32_t>(od::FilterTypeDisabled,
                                                                      od::FilterDirectDriveEncodersId,
                                                                      od::FilterDirectDriveEncodersSidFilterType),
                                logger_, "motor/joint filter parameters");
        } else if constexpr (std::is_same_v<T, EncoderAlphaFilterParameters>) {
          throw_if_any_write_failed(
              { ethercat_device_->sdo_write<uint32_t>(od::FilterTypeFirstOrderLowPass, od::FilterDirectDriveEncodersId,
                                                      od::FilterDirectDriveEncodersSidFilterType),
                ethercat_device_->sdo_write<float>(static_cast<float>(p.motor_encoder_position_alpha),
                                                   od::FilterDirectDriveEncodersId,
                                                   od::FilterDirectDriveEncodersSidMotorEncoderPositionAlpha),
                ethercat_device_->sdo_write<float>(static_cast<float>(p.joint_encoder_position_alpha),
                                                   od::FilterDirectDriveEncodersId,
                                                   od::FilterDirectDriveEncodersSidJointEncoderPositionAlpha),
                ethercat_device_->sdo_write<float>(static_cast<float>(p.joint_encoder_velocity_alpha),
                                                   od::FilterDirectDriveEncodersId,
                                                   od::FilterDirectDriveEncodersSidJointEncoderVelocityAlpha),
                ethercat_device_->sdo_write<float>(static_cast<float>(p.motor_encoder_velocity_alpha),
                                                   od::FilterDirectDriveEncodersId,
                                                   od::FilterDirectDriveEncodersSidMotorEncoderVelocityAlpha) },
              logger_, "motor/joint filter parameters");
        }
      },
      params);
}

}  // namespace duatic::duadrive_sdk::v1
