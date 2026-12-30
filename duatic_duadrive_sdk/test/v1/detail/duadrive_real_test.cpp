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
#include <memory>

#include <duatic_ecat_interface/ethercat_device.hpp>

#include "duatic_duadrive_sdk/v1/detail/duadrive_real.hpp"
#include "duatic_duadrive_sdk/v1/pdo.hpp"

using namespace duatic::duadrive_sdk;      // NOLINT(build/namespaces)
using namespace duatic::duadrive_sdk::v1;  // NOLINT(build/namespaces)

namespace
{
/// @brief Drive commanded to turn, on a device whose cyclic data works while every SDO access fails.
class DriveWithoutMailbox : public testing::Test
{
protected:
  void SetUp() override
  {
    device_->on_pdo_configured(sizeof(RxPdoA), sizeof(TxPdoE));
    drive_->set_fsm_goal_state(FSMState::ControlOp);
    drive_->stage_command(JointVelocityCommand(1.0f));
    drive_->sync_read();
    drive_->sync_write();
    ASSERT_EQ(sent_mode(), ControlMode::JointVelocity);
  }

  /**
   * @brief Control mode the bus sends to the drive from now on.
   * @return The mode in the output data of the device.
   */
  ControlMode sent_mode() const
  {
    return static_cast<ControlMode>(device_->get_rx_pdo<RxPdoA>().mode_of_operation);
  }

  // Without a bus every SDO access throws
  std::shared_ptr<duatic::ecat_interface::EthercatDevice> device_{
    std::make_shared<duatic::ecat_interface::EthercatDevice>(nullptr, duatic::ecat_interface::DeviceInfo{})
  };
  std::unique_ptr<DuaDriveReal> drive_{ std::make_unique<DuaDriveReal>(device_, RxPdoType::A, TxPdoType::E) };
};
}  // namespace

TEST_F(DriveWithoutMailbox, BusShutdownKeepsTheMotorOnWithoutBrake)
{
  device_->on_pre_shutdown();

  EXPECT_EQ(drive_->get_fsm_goal_state(), FSMState::ControlOp);
}

TEST_F(DriveWithoutMailbox, BusShutdownRequestsStandbyIfTheBrakeIsLeftAlone)
{
  drive_->configure_sdk_shutdown_behavior(SDKShutdownBehavior::None);

  device_->on_pre_shutdown();

  EXPECT_EQ(drive_->get_fsm_goal_state(), FSMState::Standby);
}

TEST_F(DriveWithoutMailbox, DestructionReplacesTheMotionCommandWithFreeze)
{
  drive_.reset();

  EXPECT_EQ(sent_mode(), ControlMode::Freeze);
}
