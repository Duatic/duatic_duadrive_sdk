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

#include <string>
#include <string_view>

#include "duatic_duadrive_sdk/v1/sdo_compat.hpp"

using duatic::duadrive_sdk::v1::sdo_compat::decode_custom_string;

TEST(DecodeCustomString, EndsAtTheFirstNul)
{
  EXPECT_EQ(decode_custom_string(std::string_view("SN-1234\0\0\0\0\0\0\0\0\0", 16)), "SN-1234");
}

TEST(DecodeCustomString, KeepsAStringFillingTheWholeObject)
{
  EXPECT_EQ(decode_custom_string("0123456789ABCDEF"), "0123456789ABCDEF");
}

TEST(DecodeCustomString, DecodesErasedFlashAsEmpty)
{
  EXPECT_EQ(decode_custom_string(std::string(16, '\xFF')), "");
}

TEST(DecodeCustomString, EndsAtErasedFlash)
{
  EXPECT_EQ(decode_custom_string("SN-1234" + std::string(9, '\xFF')), "SN-1234");
}

TEST(DecodeCustomString, DecodesNothingAsEmpty)
{
  EXPECT_EQ(decode_custom_string(""), "");
}

TEST(DecodeCustomString, RefusesControlCharacters)
{
  EXPECT_EQ(decode_custom_string(std::string_view("SN\x01"
                                                  "234\0",
                                                  7)),
            std::nullopt);
  EXPECT_EQ(decode_custom_string("SN\t1234"), std::nullopt);
}

TEST(DecodeCustomString, RefusesNonAsciiCharacters)
{
  EXPECT_EQ(decode_custom_string("SN\x80"
                                 "1234"),
            std::nullopt);
  EXPECT_EQ(decode_custom_string("SN\xFE"
                                 "1234"),
            std::nullopt);
}
