/*
 *
 * This file is part of Nvtop.
 *
 * Nvtop is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * Nvtop is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with nvtop.  If not, see <http://www.gnu.org/licenses/>.
 *
 */

#include <cmath>
#include <cstring>
#include <gtest/gtest.h>

extern "C" {
#include "nvtop/extract_gpuinfo_smc_decode.h"
}

namespace {

uint32_t type(const char *fourcc) { return nvtop_smc_fourcc(fourcc); }

TEST(SmcDecode, Sp78SignedFixedPoint) {
  // 60.0 degrees as sp78: 60 * 256 = 15360 = 0x3C00
  const uint8_t bytes[] = {0x3C, 0x00};
  double value = 0.;
  ASSERT_TRUE(nvtop_smc_decode_value(type("sp78"), bytes, sizeof(bytes), &value));
  EXPECT_DOUBLE_EQ(value, 60.0);
}

TEST(SmcDecode, Sp78Negative) {
  // -1.0 as sp78: -256 = 0xFF00
  const uint8_t bytes[] = {0xFF, 0x00};
  double value = 0.;
  ASSERT_TRUE(nvtop_smc_decode_value(type("sp78"), bytes, sizeof(bytes), &value));
  EXPECT_DOUBLE_EQ(value, -1.0);
}

TEST(SmcDecode, Sp78Truncated) {
  const uint8_t bytes[] = {0x3C};
  double value;
  EXPECT_FALSE(nvtop_smc_decode_value(type("sp78"), bytes, sizeof(bytes), &value));
}

TEST(SmcDecode, Fpe2IsUnsignedFixedPointNotHalfFloat) {
  // Apple SMC "fpe2" is unsigned fixed point with 2 fractional bits:
  // 0x07CC = 1996, 1996 / 4 = 499.0 (a typical fan speed reading).
  const uint8_t bytes[] = {0x07, 0xCC};
  double value = 0.;
  ASSERT_TRUE(nvtop_smc_decode_value(type("fpe2"), bytes, sizeof(bytes), &value));
  EXPECT_DOUBLE_EQ(value, 499.0);
}

TEST(SmcDecode, FltIsLittleEndian) {
  // 499.0f little-endian, as stored by Intel Mac SMCs
  const float rpm = 499.0f;
  uint8_t bytes[4];
  memcpy(bytes, &rpm, sizeof(bytes));
  double value = 0.;
  ASSERT_TRUE(nvtop_smc_decode_value(type("flt "), bytes, sizeof(bytes), &value));
  EXPECT_DOUBLE_EQ(value, 499.0);
}

TEST(SmcDecode, FltRejectsNonFinite) {
  const uint8_t inf_bytes[] = {0x00, 0x00, 0x80, 0x7F}; // +inf little-endian
  const uint8_t nan_bytes[] = {0x00, 0x00, 0xC0, 0x7F}; // nan little-endian
  double value;
  EXPECT_FALSE(nvtop_smc_decode_value(type("flt "), inf_bytes, sizeof(inf_bytes), &value));
  EXPECT_FALSE(nvtop_smc_decode_value(type("flt "), nan_bytes, sizeof(nan_bytes), &value));
}

TEST(SmcDecode, UnsignedIntegersBigEndian) {
  const uint8_t u8[] = {0x2A};
  const uint8_t u16[] = {0x04, 0xD2};
  const uint8_t u32[] = {0x00, 0x01, 0xE2, 0x40};
  double value;
  ASSERT_TRUE(nvtop_smc_decode_value(type("ui8 "), u8, sizeof(u8), &value));
  EXPECT_DOUBLE_EQ(value, 42.0);
  ASSERT_TRUE(nvtop_smc_decode_value(type("ui16"), u16, sizeof(u16), &value));
  EXPECT_DOUBLE_EQ(value, 1234.0);
  ASSERT_TRUE(nvtop_smc_decode_value(type("ui32"), u32, sizeof(u32), &value));
  EXPECT_DOUBLE_EQ(value, 123456.0);
}

TEST(SmcDecode, SignedIntegerBigEndian) {
  const uint8_t bytes[] = {0xFF, 0x9C}; // -100
  double value = 0.;
  ASSERT_TRUE(nvtop_smc_decode_value(type("si16"), bytes, sizeof(bytes), &value));
  EXPECT_DOUBLE_EQ(value, -100.0);
}

TEST(SmcDecode, UnknownTypeRejected) {
  const uint8_t bytes[] = {0x01, 0x02, 0x03, 0x04};
  double value;
  EXPECT_FALSE(nvtop_smc_decode_value(type("hex_"), bytes, sizeof(bytes), &value));
  EXPECT_FALSE(nvtop_smc_decode_value(type("flag"), bytes, 1, &value));
}

} // namespace
