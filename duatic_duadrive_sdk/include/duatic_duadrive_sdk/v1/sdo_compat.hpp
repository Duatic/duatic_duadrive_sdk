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

#include <optional>
#include <string>
#include <vector>
#include <cstring>

#include <duatic_message_logger/log.hpp>
#include <duatic_ethercat_interface/ethercat_device.hpp>

/**
 * @brief contains compat functions where workarounds for the specific drives for some SDOs have been implemented
 */
namespace duatic::duadrive_sdk::v1::sdo_compat
{
inline std::optional<std::string> sdo_read_custom_string(ethercat_interface::EthercatDevice& device,
                                                         const ethercat_interface::SDOIndex index)
{
  using namespace ethercat_interface;  // NOLINT(build/namespaces)

  constexpr SDOSubIndex len_subindex = 0;
  constexpr SDOSubIndex data_subindex = 1;

  const auto n_subindex = device.sdo_read<uint8_t>(index, len_subindex);
  if (!n_subindex) {
    return std::nullopt;
  }

  std::string result;
  result.reserve(static_cast<size_t>(*n_subindex) * sizeof(uint32_t));

  for (uint8_t i = 0; i < *n_subindex; ++i) {
    const auto chunk = device.sdo_read<uint32_t>(index, static_cast<SDOSubIndex>(data_subindex + i));
    if (!chunk) {
      return std::nullopt;
    }
    // Each subindex packs 4 chars. memcpy avoids the alignment/aliasing
    // problem the old ((uint32_t*)char_ptr) cast warned about.
    char bytes[sizeof(uint32_t)];
    std::memcpy(bytes, &(*chunk), sizeof(uint32_t));
    result.append(bytes, sizeof(bytes));
  }

  // Old code kept trailing/embedded NULs; trimming at the first NUL is
  // usually what you actually want for a display/comparison string.
  if (const auto nul = result.find('\0'); nul != std::string::npos) {
    result.resize(nul);
  }
  return result;
}

inline bool sdo_write_custom_string(ethercat_interface::EthercatDevice& device,
                                    const ethercat_interface::SDOIndex index, const std::string& value)
{
  using namespace ethercat_interface;  // NOLINT(build/namespaces)

  constexpr SDOSubIndex len_subindex = 0;
  constexpr SDOSubIndex data_subindex = 1;

  // Read number of subindices.
  const auto n_subindex = device.sdo_read<uint8_t>(index, len_subindex);
  if (!n_subindex) {
    return false;
  }

  // Check if the string fits.
  const size_t n_chars = static_cast<size_t>(*n_subindex) * sizeof(uint32_t);
  if (value.size() > n_chars) {
    logging::error() << "(Drive '" << device.get_device_name() << "') String is too big (" << value.size() << " > "
                     << n_chars << "), cannot be written.";
    return false;
  }

  // Zero-padded char buffer of the full object size.
  std::vector<char> array_char(n_chars, 0);
  std::memcpy(array_char.data(), value.data(), value.size());  // rest stays '\0'

  // Write each 4-char group as a uint32 subindex.
  // memcpy out of the char buffer avoids the alignment/aliasing problem
  // the old ((uint32_t*)char_ptr) cast warned about.
  for (uint8_t i = 0; i < *n_subindex; ++i) {
    uint32_t chunk;
    std::memcpy(&chunk, array_char.data() + i * sizeof(uint32_t), sizeof(uint32_t));
    if (!device.sdo_write<uint32_t>(chunk, index, static_cast<SDOSubIndex>(data_subindex + i))) {
      return false;
    }
  }

  return true;
}
}  // namespace duatic::duadrive_sdk::v1::sdo_compat
