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

// Umbrella header - everything a consumer of the DuaDrive SDK (v1) needs:
//  - DuaDriveBase / DuaDriveConfigurationInterfaceBase: the abstract interfaces application code is written against
//  - DuaDriveReal / DuaDriveMock and their configuration interfaces: the implementations shipped with the SDK
//  - the types used in the interfaces (commands, readings, FSM, configuration, ...)
// Low level protocol details (pdo.hpp, object_dictionary_static.hpp, sdo_compat.hpp) are deliberately not included.

#include "duatic_duadrive_sdk/exceptions.hpp"

#include "duatic_duadrive_sdk/v1/command.hpp"
#include "duatic_duadrive_sdk/v1/configuration_types.hpp"
#include "duatic_duadrive_sdk/v1/control_mode.hpp"
#include "duatic_duadrive_sdk/v1/duadrive_configuration.hpp"
#include "duatic_duadrive_sdk/v1/reading.hpp"
#include "duatic_duadrive_sdk/v1/statemachine.hpp"
#include "duatic_duadrive_sdk/v1/statusword.hpp"
#include "duatic_duadrive_sdk/v1/timestamp.hpp"
#include "duatic_duadrive_sdk/v1/version.hpp"

#include "duatic_duadrive_sdk/v1/duadrive_base.hpp"
#include "duatic_duadrive_sdk/v1/duadrive_configuration_interface_base.hpp"

#include "duatic_duadrive_sdk/v1/detail/duadrive_real.hpp"
#include "duatic_duadrive_sdk/v1/detail/duadrive_configuration_interface_real.hpp"
#include "duatic_duadrive_sdk/v1/detail/duadrive_mock.hpp"
#include "duatic_duadrive_sdk/v1/detail/duadrive_configuration_interface_mock.hpp"

// Deprecated DuaDriveConfigurationInterface alias
#include "duatic_duadrive_sdk/v1/duadrive_configuration_interface.hpp"

namespace duatic::duadrive_sdk::v1
{
// The EtherCAT backed drive has been renamed to DuaDriveReal
using DuaDrive [[deprecated("use DuaDriveReal (or DuaDriveBase in code that should also work with mocks)")]] =
    DuaDriveReal;
}  // namespace duatic::duadrive_sdk::v1
