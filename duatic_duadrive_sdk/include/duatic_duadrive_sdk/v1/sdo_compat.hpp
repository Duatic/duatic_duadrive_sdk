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

#include <iomanip>
#include <optional>
#include <sstream>
#include <string>
#include <string_view>
#include <utility>
#include <vector>
#include <cstring>

#include <duatic_message_logger/log.hpp>
#include <duatic_ecat_interface/ethercat_device.hpp>

#include "duatic_duadrive_sdk/exceptions.hpp"

/**
 * @brief contains compat functions where workarounds for the specific drives for some SDOs have been implemented
 */
namespace duatic::duadrive_sdk::v1::sdo_compat
{
/**
 * @brief Decodes the raw bytes of a custom string object.
 *
 * The string ends at the first NUL or 0xFF byte, so an unset object decodes to an empty string.
 *
 * @param raw Raw bytes of the object, in subindex order.
 * @return Decoded string, or std::nullopt if it contains a character that is not printable ASCII (0x20..0x7E).
 */
inline std::optional<std::string> decode_custom_string(std::string_view raw)
{
  const auto end = raw.find_first_of(std::string_view("\0\xFF", 2));
  const auto text = raw.substr(0, end);
  for (const char c : text) {
    const auto byte = static_cast<unsigned char>(c);
    if (byte < 0x20 || byte > 0x7E) {
      return std::nullopt;
    }
  }
  return std::string(text);
}

/**
 * @brief Reads a custom string object, which packs 4 characters into each uint32 subindex.
 * @param device Device to read from.
 * @param index Index of the object.
 * @return String as decoded by decode_custom_string(), or no value together with the diagnostics of the failed SDO
 * transfer.
 * @throws DuaDriveAccessError If the object contains a character that is not printable ASCII.
 */
inline ecat_interface::SDOReadValue<std::string> sdo_read_custom_string(ecat_interface::EthercatDevice& device,
                                                                        const ecat_interface::SDOIndex index)
{
  using namespace ecat_interface;  // NOLINT(build/namespaces)

  constexpr SDOSubIndex len_subindex = 0;
  constexpr SDOSubIndex data_subindex = 1;

  const auto n_subindex = device.sdo_read<uint8_t>(index, len_subindex);
  if (!n_subindex) {
    return SDOReadValue<std::string>(n_subindex.diagnostics());
  }

  std::string result;
  result.reserve(static_cast<size_t>(*n_subindex) * sizeof(uint32_t));

  for (uint8_t i = 0; i < *n_subindex; ++i) {
    const auto chunk = device.sdo_read<uint32_t>(index, static_cast<SDOSubIndex>(data_subindex + i));
    if (!chunk) {
      return SDOReadValue<std::string>(chunk.diagnostics());
    }
    // Each subindex packs 4 chars; memcpy avoids alignment and aliasing issues
    char bytes[sizeof(uint32_t)];
    std::memcpy(bytes, &(*chunk), sizeof(uint32_t));
    result.append(bytes, sizeof(bytes));
  }

  auto decoded = decode_custom_string(result);
  if (!decoded) {
    std::ostringstream message;
    message << "String in SDO 0x" << std::hex << std::setfill('0') << std::setw(4) << index << " of drive '"
            << device.get_device_name() << "' contains non-printable characters:";
    for (const char c : result) {
      message << ' ' << std::setw(2) << static_cast<unsigned int>(static_cast<unsigned char>(c));
    }
    logging::error() << message.str();
    throw DuaDriveAccessError(message.str());
  }
  return SDOReadValue<std::string>(n_subindex.diagnostics(), std::move(*decoded));
}

/**
 * @brief Writes a custom string object, which packs 4 characters into each uint32 subindex.
 * @param device Device to write to.
 * @param index Index of the object.
 * @param value String to write; the rest of the object is zero-padded.
 * @return Result of the failed SDO transfer, or of the last one if all succeeded. Unsuccessful without diagnostics if
 * the string does not fit into the object.
 */
inline ecat_interface::SDOWriteResult sdo_write_custom_string(ecat_interface::EthercatDevice& device,
                                                              const ecat_interface::SDOIndex index,
                                                              const std::string& value)
{
  using namespace ecat_interface;  // NOLINT(build/namespaces)

  constexpr SDOSubIndex len_subindex = 0;
  constexpr SDOSubIndex data_subindex = 1;

  // Read number of subindices.
  const auto n_subindex = device.sdo_read<uint8_t>(index, len_subindex);
  if (!n_subindex) {
    const auto& read = n_subindex.diagnostics();
    return SDOWriteResult{ .success = false,
                           .working_counter = read.working_counter,
                           .mailbox_diagnostics = read.mailbox_diagnostics };
  }

  // Check if the string fits.
  const size_t n_chars = static_cast<size_t>(*n_subindex) * sizeof(uint32_t);
  if (value.size() > n_chars) {
    logging::error() << "(Drive '" << device.get_device_name() << "') String is too big (" << value.size() << " > "
                     << n_chars << "), cannot be written.";
    return SDOWriteResult{};
  }

  // Zero-padded char buffer of the full object size.
  std::vector<char> array_char(n_chars, 0);
  std::memcpy(array_char.data(), value.data(), value.size());  // rest stays '\0'

  // Write each 4-char group as a uint32 subindex; memcpy avoids alignment and aliasing issues
  SDOWriteResult result{ .success = true };
  for (uint8_t i = 0; i < *n_subindex; ++i) {
    uint32_t chunk;
    std::memcpy(&chunk, array_char.data() + i * sizeof(uint32_t), sizeof(uint32_t));
    result = device.sdo_write<uint32_t>(chunk, index, static_cast<SDOSubIndex>(data_subindex + i));
    if (!result) {
      return result;
    }
  }

  return result;
}
}  // namespace duatic::duadrive_sdk::v1::sdo_compat
