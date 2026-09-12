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

#ifndef EXTRACT_GPUINFO_SMC_DECODE_H__
#define EXTRACT_GPUINFO_SMC_DECODE_H__

#include <stdbool.h>
#include <stdint.h>

// Pure decoders for the Apple SMC key value encodings. Kept free of any IOKit
// dependency so they can be unit tested on any platform.
//
// Encoding reference (as used by smcFanControl, Stats and other SMC readers):
//  - "spNN": signed fixed point, big-endian; the second hex digit is the number
//    of fractional bits (sp78: 0x3C00 = 60.0)
//  - "fpe2": unsigned fixed point with 2 fractional bits, big-endian
//    (0x07CC = 1996 / 4 = 499.0)
//  - "flt ": little-endian IEEE-754 single precision (verified against
//    powermetrics on a MacPro7,1)
//  - "ui8"/"ui16"/"ui32": unsigned integers, big-endian
//  - "si16": signed integer, big-endian

uint32_t nvtop_smc_fourcc(const char *s);

// Decodes one SMC key payload. Returns false for unknown types, truncated
// payloads, and non-finite results (which are never valid sensor readings).
bool nvtop_smc_decode_value(uint32_t data_type, const uint8_t *bytes, uint32_t data_size, double *value);

#endif // EXTRACT_GPUINFO_SMC_DECODE_H__
