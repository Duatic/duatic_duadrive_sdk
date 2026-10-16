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
#include <array>
#include <chrono>
#include <thread>
#include <csignal>
#include <atomic>
#include <cxxopts.hpp>

#include <duatic_ethercat_interface/ethercat_bus.hpp>
#include <duatic_duadrive_sdk/v1/duadrive.hpp>

using namespace duatic::ethercat_interface;  // NOLINT(build/namespaces)
using namespace duatic::duadrive_sdk::v1;    // NOLINT(build/namespaces)

std::atomic_bool abort_{ false };

void handle_sigint([[maybe_unused]] int sig)
{
  abort_ = true;
}

int main(int argc, char** argv)
{
  // Register ctrl+c handler
  std::signal(SIGINT, handle_sigint);

  cxxopts::Options options("example_real", "Usage example for the duatic_duadrive_sdk with a real drive");
  // clang-format off
    options.add_options()
        ("b,bus", "Ethercat Bus", cxxopts::value<std::string>()->default_value("eth0"))
        ("i,id", "Device id", cxxopts::value<int>()->default_value("-1"))
        ("d,diagnostics", "Print bus diagnostics", cxxopts::value<bool>()->default_value("false"))
        ("h,help", "Print help text");
  // clang-format on

  options.show_positional_help();
  options.set_width(200);

  const auto args = options.parse(argc, argv);

  // Check if help was passed or no verb was passed
  if (args.count("help")) {
    std::cout << options.help() << std::endl;
    return 0;
  }

  const int device_id = args["id"].as<int>();
  const bool print_diagnostics = args["diagnostics"].as<bool>();

  if (device_id < 0) {
    std::cout << "Please specify a device id via --id" << std::endl;
    return -1;
  }

  // Create instance of the ethercat bus and initialize it
  auto bus = std::make_shared<EthercatBus>(EthercatBus::Parameters{
      .interface = args["bus"].as<std::string>(),
      .dc_cycle_time = std::chrono::nanoseconds(1000000),
  });
  // In the initialize step all devices on the bus are detected and listed
  const auto devices_found = bus->initialize();
  std::cout << "Found: " << devices_found << " on the bus" << std::endl;

  if (device_id >= devices_found) {
    std::cout << "Requested device with id: " << device_id << " not found on the bus" << std::endl;
    return -1;
  }

  // Now we can claim a specific device id as a duadrive with certain parameters
  DuaDriveReal drive(bus->acquire_device(device_id), RxPdoType::A, TxPdoType::C);

  // We can now perform SDO access to the device
  const auto drive_type = drive.configuration_interface().read_drive_type();
  const auto drive_model = drive.configuration_interface().read_drive_model();
  const auto drive_name = drive.configuration_interface().read_drive_name();
  const auto serial = drive.configuration_interface().read_drive_serial_number();

  std::cout << "Drive info: " << device_id << std::endl;
  std::cout << "    Type: " << drive_type << std::endl;
  std::cout << "    Model: " << drive_model << std::endl;
  std::cout << "    Name: " << drive_name << std::endl;
  std::cout << "    Serial: " << serial << std::endl;

  const auto brake_state = drive.configuration_interface().read_current_brake_state();
  if (brake_state == BrakeState::Engaged) {
    drive.configuration_interface().write_target_brake_state(BrakeState::Excited);
    std::this_thread::sleep_for(std::chrono::seconds(2));
    drive.configuration_interface().write_target_brake_state(BrakeState::Holding);
    logging::info() << "Released brake on drive" << std::endl;
  }

  std::cout << "Performing bus startup and activation" << std::endl;

  bus->startup();
  bus->activate();

  SingleBusExecutor executor{ bus };
  executor.spin();

  std::chrono::steady_clock::time_point last_update = std::chrono::steady_clock::now();

  std::this_thread::sleep_for(std::chrono::milliseconds(10));
  drive.sync_read();
  if (!drive.has_reading()) {
    std::cout << "No reading received from the drive" << std::endl;
    return -1;
  }

  auto statusword = drive.get_latest_reading().status_word;
  if (statusword.has_warnings() || statusword.has_errors() || statusword.has_fatals()) {
    logging::warning() << "Drive reports issue" << std::endl;
    logging::warning() << statusword << std::endl;
  }

  if (drive.get_current_fsm_state() == FSMState::Error) {
    logging::warning() << "Drive is in Error State - trying to clear errors" << std::endl;
    drive.set_fsm_goal_state(FSMState::Standby);
    if (!drive.wait_until_goal_state_reached(std::chrono::milliseconds(100))) {
      logging::error() << "Could not clear errors - drive is in state: " << drive.get_current_fsm_state() << std::endl;
      return -1;
    }
    if (abort_) {
      return -1;
    }
  }

  drive.set_fsm_goal_state(FSMState::ControlOp);

  while (!abort_) {
    const auto now = std::chrono::steady_clock::now();

    if (now - last_update > std::chrono::milliseconds(100)) {
      // These calls synchronize PDO ecat readings into the drive object
      drive.sync_read();

      drive.sync_write();
      const auto reading = drive.get_latest_reading();
      std::cout << "Motor velocity [rad/s]: " << reading.motor_velocity << std::endl;

      last_update = now;

      if (print_diagnostics) {
        const auto diag = executor.full_diagnostics();
        std::cout << diag << std::endl;
      }

      const StatusEvent status_event{ statusword, drive.get_latest_reading().status_word };
      statusword = drive.get_latest_reading().status_word;

      if (status_event.has_changes()) {
        std::cout << status_event << std::endl;
      }
    }

    if (drive.fsm_goal_state_reached()) {
      MotorVelocityCommand cmd(2.0f);
      drive.stage_command(cmd);
    }
    if (executor.has_rt_error()) {
      std::cout << executor.full_diagnostics() << std::endl;
      executor.stop();
      return -1;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
}
