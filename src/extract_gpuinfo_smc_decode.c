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

#include "nvtop/extract_gpuinfo_smc_decode.h"

#include <math.h>
#include <string.h>

uint32_t nvtop_smc_fourcc(const char *s) {
  return ((uint32_t)(uint8_t)s[0] << 24) | ((uint32_t)(uint8_t)s[1] << 16) | ((uint32_t)(uint8_t)s[2] << 8) |
         (uint32_t)(uint8_t)s[3];
}

static uint16_t read_be16(const uint8_t *bytes) { return (uint16_t)((bytes[0] << 8) | bytes[1]); }

// "sp" fixed point family: signed, big-endian, with the given number of fractional bits
static bool decode_signed_fixed_point(const uint8_t *bytes, uint32_t data_size, unsigned fraction_bits,
                                      double *value) {
  if (data_size < 2) {
    return false;
  }
  *value = (double)(int16_t)read_be16(bytes) / (double)(1u << fraction_bits);
  return true;
}

bool nvtop_smc_decode_value(uint32_t data_type, const uint8_t *bytes, uint32_t data_size, double *value) {
  const uint32_t type_sp78 = nvtop_smc_fourcc("sp78");
  const uint32_t type_sp5a = nvtop_smc_fourcc("sp5a");
  const uint32_t type_sp69 = nvtop_smc_fourcc("sp69");
  const uint32_t type_sp87 = nvtop_smc_fourcc("sp87");
  const uint32_t type_sp96 = nvtop_smc_fourcc("sp96");
  const uint32_t type_sp4b = nvtop_smc_fourcc("sp4b");
  const uint32_t type_sp3c = nvtop_smc_fourcc("sp3c");
  const uint32_t type_fpe2 = nvtop_smc_fourcc("fpe2");
  const uint32_t type_flt = nvtop_smc_fourcc("flt ");
  const uint32_t type_ui8 = nvtop_smc_fourcc("ui8 ");
  const uint32_t type_ui16 = nvtop_smc_fourcc("ui16");
  const uint32_t type_ui32 = nvtop_smc_fourcc("ui32");
  const uint32_t type_si16 = nvtop_smc_fourcc("si16");

  if (data_type == type_sp78) {
    return decode_signed_fixed_point(bytes, data_size, 8, value);
  }
  if (data_type == type_sp5a) {
    return decode_signed_fixed_point(bytes, data_size, 10, value);
  }
  if (data_type == type_sp69) {
    return decode_signed_fixed_point(bytes, data_size, 9, value);
  }
  if (data_type == type_sp87) {
    return decode_signed_fixed_point(bytes, data_size, 7, value);
  }
  if (data_type == type_sp96) {
    return decode_signed_fixed_point(bytes, data_size, 6, value);
  }
  if (data_type == type_sp4b) {
    return decode_signed_fixed_point(bytes, data_size, 11, value);
  }
  if (data_type == type_sp3c) {
    return decode_signed_fixed_point(bytes, data_size, 12, value);
  }
  // "fpe2" is unsigned fixed point with two fractional bits, NOT an IEEE-754
  // half-precision float: 0x07CC decodes to 1996 / 4 = 499.0.
  if (data_type == type_fpe2) {
    if (data_size < 2) {
      return false;
    }
    *value = (double)read_be16(bytes) / 4.0;
    return true;
  }
  // "flt " payloads are little-endian on Intel Macs (fan speeds read this way match
  // powermetrics exactly).
  if (data_type == type_flt) {
    if (data_size < 4) {
      return false;
    }
    const uint32_t raw =
        ((uint32_t)bytes[3] << 24) | ((uint32_t)bytes[2] << 16) | ((uint32_t)bytes[1] << 8) | bytes[0];
    float as_float;
    memcpy(&as_float, &raw, sizeof(as_float));
    if (!isfinite(as_float)) {
      return false;
    }
    *value = as_float;
    return true;
  }
  if (data_type == type_ui8) {
    if (data_size < 1) {
      return false;
    }
    *value = bytes[0];
    return true;
  }
  if (data_type == type_ui16) {
    if (data_size < 2) {
      return false;
    }
    *value = read_be16(bytes);
    return true;
  }
  if (data_type == type_ui32) {
    if (data_size < 4) {
      return false;
    }
    *value =
        (double)(((uint32_t)bytes[0] << 24) | ((uint32_t)bytes[1] << 16) | ((uint32_t)bytes[2] << 8) | bytes[3]);
    return true;
  }
  if (data_type == type_si16) {
    if (data_size < 2) {
      return false;
    }
    *value = (int16_t)read_be16(bytes);
    return true;
  }
  return false;
}
