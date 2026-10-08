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

#include <duatic_ethercat_interface/object_dictionary.hpp>

namespace duatic::duadrive_sdk::v1::od
{
inline constexpr std::uint16_t SwitchPDOID = 0xF030;
inline constexpr std::uint8_t SwitchPDOSID = 0x01;
// DSP402
inline constexpr std::uint16_t Dsp402ModelId = 0x1008;
inline constexpr std::uint16_t Dsp402RxPdoId = 0x1C12;
inline constexpr std::uint8_t Dsp402RxPdoSid = 0x01;
inline constexpr std::uint16_t Dsp402RxPdoSidValA = 0x1600;
inline constexpr std::uint16_t Dsp402RxPdoSidValB = 0x1601;
inline constexpr std::uint16_t Dsp402RxPdoSidValC = 0x1602;
inline constexpr std::uint16_t Dsp402RxPdoSidValD = 0x1603;

inline constexpr std::uint16_t Dsp402TxPdoId = 0x1C13;
inline constexpr std::uint8_t Dsp402TxPdoSid = 0x01;
inline constexpr std::uint16_t Dsp402TxPdoSidValA = 0x1A00;
inline constexpr std::uint16_t Dsp402TxPdoSidValB = 0x1A01;
inline constexpr std::uint16_t Dsp402TxPdoSidValC = 0x1A02;
inline constexpr std::uint16_t Dsp402TxPdoSidValD = 0x1A03;
inline constexpr std::uint16_t Dsp402TxPdoSidValE = 0x1A04;

inline constexpr std::uint16_t Dsp402MeasuredTemperatureId = 0x2002;
inline constexpr std::uint16_t Dsp402MeasuredMotorVoltageId = 0x2003;
inline constexpr std::uint16_t Dsp402MeasuredGearPositionId = 0x2005;
inline constexpr std::uint16_t Dsp402MeasuredJointPositionId = 0x2006;
inline constexpr std::uint16_t Dsp402MeasuredMotorCurrentId = 0x2007;
inline constexpr std::uint16_t Dsp402MeasuredGearVelocityId = 0x2009;
inline constexpr std::uint16_t Dsp402MeasuredJointVelocityId = 0x200A;
inline constexpr std::uint16_t Dsp402MeasuredJointAccelerationId = 0x200B;

inline constexpr std::uint16_t Dsp402DesiredMotorCurrentId = 0x2020;

inline constexpr std::uint16_t Dsp402ControlParameterAId = 0x2024;
inline constexpr std::uint16_t Dsp402ControlParameterBId = 0x2025;
inline constexpr std::uint16_t Dsp402ControlParameterCId = 0x2026;
inline constexpr std::uint16_t Dsp402ControlParameterDId = 0x2027;

inline constexpr std::uint16_t Dsp402ErrorCodeId = 0x603F;
inline constexpr std::uint16_t Dsp402ControlWordId = 0x6040;
inline constexpr std::uint16_t Dsp402StatusWordId = 0x6041;

inline constexpr std::uint16_t Dsp402MaxCommunicationTimeoutId = 0x6046;

inline constexpr std::uint16_t Dsp402QuickStopOptionCodeId = 0x605A;
inline constexpr std::uint16_t Dsp402ShutdownOptionCodeId = 0x605B;
inline constexpr std::uint16_t Dsp402DisableOperationOptionCodeId = 0x605C;
inline constexpr std::uint16_t Dsp402FaultReactionCodeId = 0x605E;

inline constexpr std::uint16_t Dsp402ModesOfOperationId = 0x6060;
inline constexpr std::uint16_t Dsp402ModesOfOperationDisplayId = 0x6061;

inline constexpr std::uint16_t Dsp402MeasuredMotorPositionId = 0x6064;
inline constexpr std::uint16_t Dsp402MeasuredMotorVelocityId = 0x606C;

inline constexpr std::uint16_t Dsp402DesiredJointTorqueId = 0x6071;
inline constexpr std::uint16_t Dsp402JointTorqueMaxId = 0x6072;
inline constexpr std::uint16_t Dsp402CurrentMaxId = 0x6073;
inline constexpr std::uint16_t Dsp402MeasuredJointTorqueId = 0x6077;

inline constexpr std::uint16_t Dsp402DesiredJointPositionId = 0x607A;

inline constexpr std::uint16_t Dsp402SoftJointPositionLimitId = 0x607B;
inline constexpr std::uint8_t Dsp402SoftJointPositionLimitSidMin = 0x01;
inline constexpr std::uint8_t Dsp402SoftJointPositionLimitSidMax = 0x02;

inline constexpr std::uint16_t Dsp402HardJointPositionLimitId = 0x607D;
inline constexpr std::uint8_t Dsp402HardJointPositionLimitSidMin = 0x01;
inline constexpr std::uint8_t Dsp402HardJointPositionLimitSidMax = 0x02;

inline constexpr std::uint16_t Dsp402MotorVelocityMaxId = 0x6080;
inline constexpr std::uint16_t Dsp402QuickStopDeclarationId = 0x6085;

inline constexpr std::uint16_t Dsp402InterpolationTimePeriodId = 0x60C2;

inline constexpr std::uint16_t Dsp402DesiredJointVelocityId = 0x60FF;

inline constexpr std::uint16_t Dsp402SupportedDriveModesId = 0x6502;

// Gains
inline constexpr std::uint16_t GainsCurrentCtrlId = 0x7000;
inline constexpr std::uint16_t GainsMotorPositionCtrlId = 0x7001;
inline constexpr std::uint16_t GainsMotorVelocityCtrlId = 0x7002;

inline constexpr std::uint16_t GainsJointPositionCtrlId = 0x7005;
inline constexpr std::uint16_t GainsJointVelocityCtrlId = 0x7006;
inline constexpr std::uint16_t GainsJointTorqueCtrlId = 0x7007;
inline constexpr std::uint16_t GainsJointPositionVelocityTorqueCtrlId = 0x7008;
inline constexpr std::uint16_t GainsJointPositionVelocityTorquePidGainsCtrlId = 0x7009;
inline constexpr std::uint16_t GainsJointPositionVelocityCtrlId = 0x7010;

inline constexpr std::uint8_t GainsCommonSidP = 0x01;
inline constexpr std::uint8_t GainsCommonSidI = 0x02;
inline constexpr std::uint8_t GainsCommonSidD = 0x03;

// Filter
inline constexpr std::uint32_t FilterTypeDisabled = 0x00000000;
inline constexpr std::uint32_t FilterTypeKalman = 0x00000001;
inline constexpr std::uint32_t FilterTypeFirstOrderLowPass = 0x00000002;

// Filter group 1/3 - direct-drive motor/joint encoder alpha filters
inline constexpr std::uint16_t FilterDirectDriveEncodersId = 0x70E0;
inline constexpr std::uint8_t FilterDirectDriveEncodersSidFilterType = 0x01;
inline constexpr std::uint8_t FilterDirectDriveEncodersSidMotorEncoderPositionAlpha = 0x02;
inline constexpr std::uint8_t FilterDirectDriveEncodersSidJointEncoderPositionAlpha = 0x03;
inline constexpr std::uint8_t FilterDirectDriveEncodersSidJointEncoderVelocityAlpha = 0x04;
inline constexpr std::uint8_t FilterDirectDriveEncodersSidMotorEncoderVelocityAlpha = 0x05;

// Filter group 2/3 - joint velocity used for acceleration estimation.
inline constexpr std::uint16_t FilterJointVelocityForAccelerationId = 0x70E1;
inline constexpr std::uint8_t FilterJointVelocityForAccelerationSidFilterType = 0x01;
inline constexpr std::uint8_t FilterJointVelocityForAccelerationSidKfNoiseVariance = 0x02;
inline constexpr std::uint8_t FilterJointVelocityForAccelerationSidKfLambda2 = 0x03;
inline constexpr std::uint8_t FilterJointVelocityForAccelerationSidKfGamma = 0x04;
inline constexpr std::uint8_t FilterJointVelocityForAccelerationSidLowPassAlpha = 0x05;

// Filter group 3/3 - joint acceleration.
inline constexpr std::uint16_t FilterJointAccelerationId = 0x70E2;
inline constexpr std::uint8_t FilterJointAccelerationSidFilterType = 0x01;
inline constexpr std::uint8_t FilterJointAccelerationSidKfNoiseVariance = 0x02;
inline constexpr std::uint8_t FilterJointAccelerationSidKfLambda2 = 0x03;
inline constexpr std::uint8_t FilterJointAccelerationSidKfGamma = 0x04;
inline constexpr std::uint8_t FilterJointAccelerationSidLowPassAlpha = 0x05;

// Control
inline constexpr std::uint16_t ControlDirectionId = 0x7100;
inline constexpr std::uint16_t FSMErrorBehaviorId = 0x70C0;

// Flash
inline constexpr std::uint16_t FlashEraseId = 0x70A0;
inline constexpr std::uint16_t FlashEraseIdle = 0x0000;
inline constexpr std::uint16_t FlashEraseRun = 0x0001;
inline constexpr std::uint16_t FlashWriteConfigurationId = 0x70A2;
inline constexpr std::uint16_t WriteConfigurationToFlash = 0x0001;

// Drive info
inline constexpr std::uint16_t FirmwareVersionId = 0x7070;
inline constexpr std::uint16_t BootloaderVersionId = 0x7071;
inline constexpr std::uint16_t HardwareSerialNumberId = 0x7072;
inline constexpr std::uint16_t DriveNameId = 0x7073;
inline constexpr std::uint16_t DriveIdId = 0x7074;
inline constexpr std::uint16_t GearboxRatioId = 0x7076;
inline constexpr std::uint16_t FirmwareBuildInfoId = 0x7078;
inline constexpr std::uint16_t DriveTypeId = 0x7077;
inline constexpr std::uint16_t FirmwareCapabilitiesId = 0x7079;
inline constexpr std::uint16_t DriveIdentificationInfoId = 0x707A;

// Brake
inline constexpr std::uint16_t BrakeCurrentStateId = 0x7605;
inline constexpr std::uint16_t BrakeTargetStateId = 0x7606;

// Additional configuration
inline constexpr std::uint16_t MaximumFreezeCurrentId = 0x7603;
inline constexpr std::uint16_t CurrentIntegratorSaturationId = 0x7600;
inline constexpr std::uint16_t JointTorqueIntegratorSaturationId = 0x7601;

// Fan
inline constexpr std::uint16_t ControlFanId = 0x7106;
inline constexpr std::uint8_t ControlFanSidMode = 0x01;
inline constexpr std::uint8_t ControlFanSidIntensity = 0x02;
inline constexpr std::uint8_t ControlFanSidLowerTemperature = 0x03;
inline constexpr std::uint8_t ControlFanSidUpperTemperature = 0x04;

}  // namespace duatic::duadrive_sdk::v1::od
