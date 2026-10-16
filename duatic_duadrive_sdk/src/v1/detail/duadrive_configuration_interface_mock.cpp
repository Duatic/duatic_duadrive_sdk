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

#include "duatic_duadrive_sdk/v1/detail/duadrive_configuration_interface_mock.hpp"

#include "duatic_duadrive_sdk/exceptions.hpp"

namespace duatic::duadrive_sdk::v1
{

PidGains DuaDriveConfigurationInterfaceMock::read_control_gains(const ControlMode& mode)
{
  if (!control_mode_to_index.contains(mode)) {
    throw DuaDriveAccessError("ControlMode not found in OD lookup table");
  }
  const auto it = configuration_.control_gains.find(mode);
  return it != configuration_.control_gains.end() ? it->second : PidGains{};
}

void DuaDriveConfigurationInterfaceMock::write_control_gains(const ControlMode& mode, const PidGains& gains)
{
  if (!control_mode_to_index.contains(mode)) {
    throw DuaDriveAccessError("ControlMode not found in OD lookup table");
  }
  configuration_.control_gains.insert_or_assign(mode, gains);
}

}  // namespace duatic::duadrive_sdk::v1
