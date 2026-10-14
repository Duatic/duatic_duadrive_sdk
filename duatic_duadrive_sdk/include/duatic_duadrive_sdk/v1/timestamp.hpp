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
#include <chrono>
#include <cstdint>
#include <optional>
#include <duatic_ethercat_interface/types.hpp>

namespace duatic::duadrive_sdk::v1
{
using TimeStamp = duatic::ethercat_interface::HighPrecisionTimeStamp;
using Clock = duatic::ethercat_interface::HighPrecisionClock;

// duration represented by a single tick of the drive's onboard clock counter, as transmitted in the tx pdo
inline constexpr std::chrono::nanoseconds drive_clock_tick_period{ 40 };

/**
 * @brief translate a raw drive clock tick count into the host steady_clock domain
 * @param ticks raw tick count as transmitted in the tx pdo
 * @param receive_time host time point at which the pdo carrying @p ticks was read
 * @param drive_clock_epoch host time point corresponding to drive clock tick 0; bootstrapped from the first
 * call with a valid (non zero) tick count and reused (by reference) on subsequent calls
 * @return the translated time stamp or std::nullopt if @p ticks is 0 (no valid drive time available yet, e.g. the
 * pdo has not been updated by the drive so far)
 * @note the epoch is a one-shot offset estimate (including the transmission latency of the first pdo) - drift between
 * the drive clock and the host clock is not corrected
 */
inline std::optional<TimeStamp> translate_drive_time_stamp(uint64_t ticks, const TimeStamp& receive_time,
                                                           std::optional<TimeStamp>& drive_clock_epoch)
{
  if (ticks == 0) {
    return std::nullopt;
  }
  const auto drive_duration = std::chrono::duration_cast<TimeStamp::duration>(ticks * drive_clock_tick_period);
  if (!drive_clock_epoch) {
    drive_clock_epoch = receive_time - drive_duration;
  }
  return *drive_clock_epoch + drive_duration;
}
}  // namespace duatic::duadrive_sdk::v1
