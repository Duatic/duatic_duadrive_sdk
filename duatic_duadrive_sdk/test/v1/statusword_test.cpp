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
#include <gtest/gtest.h>

#include <cstdint>

#include "duatic_duadrive_sdk/v1/statusword.hpp"

using namespace duatic::duadrive_sdk::v1;  // NOLINT(build/namespaces)

namespace
{
Statusword make_status_word(const uint32_t raw)
{
  return Statusword(raw, Clock::now());
}
}  // namespace

TEST(Statusword, DecodesFsmStateAndControlModeNibbles)
{
  const auto status_word = make_status_word(7U | (8U << 4));
  EXPECT_EQ(status_word.get_fsm_state(), FSMState::ControlOp);
  EXPECT_EQ(status_word.get_control_mode(), ControlMode::JointPosition);
}

TEST(Statusword, UnknownNibblesThrow)
{
  // 6 is no control mode the drive reports
  const auto status_word = make_status_word(15U | (6U << 4));
  EXPECT_THROW(status_word.get_fsm_state(), std::invalid_argument);
  EXPECT_THROW(status_word.get_control_mode(), std::invalid_argument);
}

TEST(Statusword, DecodesTheControlModesReportedDuringCalibrations)
{
  // Calibrate (FSM state 4) with the drive's own control modes, as reported while a calibration runs
  const auto stepper = make_status_word(4U | (14U << 4));
  const auto calibration = make_status_word(4U | (15U << 4));
  EXPECT_EQ(stepper.get_control_mode(), ControlMode::Stepper);
  EXPECT_EQ(calibration.get_control_mode(), ControlMode::Calibration);

  // Logging a change into or out of a calibration mode does not throw
  const auto disabled = make_status_word(4U | (2U << 4));
  EXPECT_NO_THROW((void)to_string(StatusEvent(disabled, calibration)));
  EXPECT_NO_THROW((void)to_string(StatusEvent(stepper, disabled)));
  EXPECT_NE(to_string(calibration).find("control_mode=Calibration"), std::string::npos);
}

TEST(Statusword, FlagsAreDecodedFromTheirBitPositions)
{
  const auto bit = [](const unsigned position) { return make_status_word(1U << position); };

  EXPECT_TRUE(bit(8).get_warnings().over_temperature_bridge);
  EXPECT_TRUE(bit(9).get_warnings().over_temperature_stator);
  EXPECT_TRUE(bit(10).get_warnings().over_temperature_cpu);
  EXPECT_TRUE(bit(11).get_warnings().encoder_outlier_motor);
  EXPECT_TRUE(bit(12).get_warnings().encoder_outlier_gear);
  EXPECT_TRUE(bit(13).get_warnings().encoder_outlier_joint);
  EXPECT_TRUE(bit(14).get_errors().invalid_joint_torque);
  EXPECT_TRUE(bit(15).get_errors().pdo_timeout);
  EXPECT_TRUE(bit(16).get_fatals().over_temperature_bridge);
  EXPECT_TRUE(bit(17).get_fatals().over_temperature_stator);
  EXPECT_TRUE(bit(18).get_fatals().over_temperature_cpu);
  EXPECT_TRUE(bit(19).get_errors().direct_drive_elec_zero_offset_invalid);
  EXPECT_TRUE(bit(20).get_errors().max_velocity_exceeded);
  EXPECT_TRUE(bit(21).get_errors().joint_position_limits_soft);
  EXPECT_TRUE(bit(22).get_errors().joint_position_limits_hard);
  EXPECT_TRUE(bit(23).get_warnings().incomplete_calibration);
  EXPECT_TRUE(bit(24).get_warnings().encoder_crc_gear);
  EXPECT_TRUE(bit(25).get_warnings().encoder_crc_joint);
  EXPECT_TRUE(bit(26).get_fatals().motor_encoder);
  EXPECT_TRUE(bit(27).get_fatals().current_sensor);
  EXPECT_TRUE(bit(28).get_fatals().over_voltage);
  EXPECT_TRUE(bit(29).get_fatals().under_voltage);
  EXPECT_TRUE(bit(31).get_fatals().joint_motor_encoder);
}
