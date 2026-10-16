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
#include <iostream>
#include <chrono>
#include <thread>
#include <csignal>
#include <atomic>

#include <duatic_duadrive_sdk/v1/duadrive.hpp>

using namespace duatic::duadrive_sdk::v1;  // NOLINT(build/namespaces)

std::atomic_bool abort_{ false };

void handle_sigint([[maybe_unused]] int sig)
{
  abort_ = true;
}

// The application logic is written against DuaDriveBase, so it works with DuaDriveReal and DuaDriveMock alike
int run(DuaDriveBase& drive)
{
  // Configuration access - the mock serves it from memory instead of SDOs
  std::cout << "Drive info:" << std::endl;
  std::cout << "    Type: " << drive.configuration_interface().read_drive_type() << std::endl;
  std::cout << "    Model: " << drive.configuration_interface().read_drive_model() << std::endl;
  std::cout << "    Serial: " << drive.configuration_interface().read_drive_serial_number() << std::endl;

  if (drive.configuration_interface().read_current_brake_state() == BrakeState::Engaged) {
    drive.configuration_interface().write_target_brake_state(BrakeState::Holding);
    std::cout << "Released brake on drive" << std::endl;
  }

  drive.sync_read();
  if (!drive.has_reading()) {
    std::cout << "No reading received from the drive" << std::endl;
    return -1;
  }

  auto statusword = drive.get_latest_reading().status_word;

  if (drive.get_current_fsm_state() == FSMState::Error) {
    std::cout << "Drive is in Error State - trying to clear errors" << std::endl;
    drive.set_fsm_goal_state(FSMState::Standby);
    if (!drive.wait_until_goal_state_reached(std::chrono::milliseconds(100))) {
      std::cout << "Could not clear errors - drive is in state: " << drive.get_current_fsm_state() << std::endl;
      return -1;
    }
  }

  drive.set_fsm_goal_state(FSMState::ControlOp);

  while (!abort_) {
    // Without a bus there is no cyclic exchange in the background - sync_write() / sync_read() drive the mock
    drive.sync_write();
    drive.sync_read();

    const auto& reading = drive.get_latest_reading();
    std::cout << "Motor velocity [rad/s]: " << reading.motor_velocity << std::endl;

    const StatusEvent status_event{ statusword, reading.status_word };
    statusword = reading.status_word;
    if (status_event.has_changes()) {
      std::cout << status_event << std::endl;
    }

    if (drive.fsm_goal_state_reached()) {
      MotorVelocityCommand cmd(2.0f);
      drive.stage_command(cmd);
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  return 0;
}

int main()
{
  // Register ctrl+c handler
  std::signal(SIGINT, handle_sigint);

  // A DuaDriveMock needs no EtherCAT bus or hardware - handy to develop and test application code
  DuaDriveMock drive;

  return run(drive);
}
