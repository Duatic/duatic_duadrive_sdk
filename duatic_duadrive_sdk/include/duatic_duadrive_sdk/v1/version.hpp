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
#include <string>
#include <string_view>
#include <stdexcept>
#include <charconv>
#include <ostream>

namespace duatic::duadrive_sdk::v1
{

/**
 * @brief major.minor.patch version, e.g. of the drive firmware
 */
struct Version
{
  uint8_t major;
  uint16_t minor;
  uint8_t patch;

  constexpr Version(uint8_t major_, uint16_t minor_, uint8_t patch_) : major(major_), minor(minor_), patch(patch_)
  {
  }

  /**
   * @brief parse a "major.minor.patch" string
   * @param str - the version string
   * @throws std::invalid_argument if \a str is not a valid version string or major / patch exceed 255
   */
  explicit Version(std::string_view str)
  {
    uint16_t parts[3]{};
    const char* p = str.data();

    for (auto& part : parts) {
      const auto [end, ec] = std::from_chars(p, str.data() + str.size(), part);
      if (ec != std::errc{})
        throw std::invalid_argument("Version: invalid version string");
      const bool has_more = end != str.data() + str.size();
      p = (has_more && *end == '.') ? end + 1 : end;
    }

    if (parts[0] > UINT8_MAX || parts[2] > UINT8_MAX)
      throw std::invalid_argument("Version: major and patch must not exceed 255");
    major = static_cast<uint8_t>(parts[0]);
    minor = parts[1];
    patch = static_cast<uint8_t>(parts[2]);
  }

  /**
   * @brief unpack from the packed representation, see to_int()
   * @param ver - the packed version
   */
  explicit Version(uint32_t ver)
  {
    major = static_cast<uint8_t>((ver & 0xFF000000) >> 24);
    minor = static_cast<uint16_t>((ver & 0x00FFFF00) >> 8);
    patch = static_cast<uint8_t>((ver & 0x000000FF));
  }

  constexpr bool operator==(const Version& o) const
  {
    return major == o.major && minor == o.minor && patch == o.patch;
  }

  constexpr bool operator>(const Version& o) const
  {
    return to_int() > o.to_int();
  }

  /**
   * @brief packed representation: major [31:24], minor [23:8], patch [7:0]
   * @return the packed version
   */
  constexpr uint32_t to_int() const
  {
    return static_cast<uint32_t>(major) << 24 | static_cast<uint32_t>(minor) << 8 | static_cast<uint32_t>(patch);
  }

  std::string to_string() const
  {
    return std::to_string(static_cast<int>(major)) + "." + std::to_string(static_cast<int>(minor)) + "." +
           std::to_string(static_cast<int>(patch));
  }
};

inline std::ostream& operator<<(std::ostream& os, const Version& version)
{
  return os << version.to_string();
}

}  // namespace duatic::duadrive_sdk::v1
