/*
 * Copyright (C) 2026 Mallory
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

#include "nvtop/extract_gpuinfo_smc.h"

#include <math.h>
#include <string.h>

#include <IOKit/IOKitLib.h>

// AppleSMC user client protocol, as used by many open-source monitoring tools
// (smcFanControl, osx-cpu-temp, Stats, ...). Only reading is implemented here.

typedef struct {
  uint8_t major, minor, build, reserved;
  uint16_t release;
} SMCVersion;
typedef struct {
  uint16_t version, length;
  uint32_t cpuPLimit, gpuPLimit, memPLimit;
} SMCPLimitData;
typedef struct {
  uint32_t dataSize;
  uint32_t dataType;
  uint8_t dataAttributes;
} SMCKeyInfoData;

typedef struct {
  uint32_t key;
  SMCVersion vers;
  SMCPLimitData pLimitData;
  SMCKeyInfoData keyInfo;
  uint8_t result;
  uint8_t status;
  uint8_t data8;
  uint32_t data32;
  uint8_t bytes[32];
} SMCKeyData_t;

#define SMC_CALL_INDEX 2
#define SMC_CMD_READ_BYTES 5
#define SMC_CMD_READ_KEYINFO 9

#define SMC_TYPE_SP78 nvtop_smc_fourcc("sp78")
#define SMC_TYPE_FPE2 nvtop_smc_fourcc("fpe2")
#define SMC_TYPE_FLT nvtop_smc_fourcc("flt ")
#define SMC_TYPE_UI8 nvtop_smc_fourcc("ui8 ")
#define SMC_TYPE_UI16 nvtop_smc_fourcc("ui16")
#define SMC_TYPE_UI32 nvtop_smc_fourcc("ui32")

static io_connect_t smc_connection;
static bool smc_open_attempted;

uint32_t nvtop_smc_fourcc(const char *s) {
  return ((uint32_t)(uint8_t)s[0] << 24) | ((uint32_t)(uint8_t)s[1] << 16) | ((uint32_t)(uint8_t)s[2] << 8) |
         (uint32_t)(uint8_t)s[3];
}

static kern_return_t smc_call(const SMCKeyData_t *in, SMCKeyData_t *out) {
  size_t out_size = sizeof(SMCKeyData_t);
  return IOConnectCallStructMethod(smc_connection, SMC_CALL_INDEX, in, sizeof(*in), out, &out_size);
}

bool nvtop_smc_open(void) {
  if (smc_open_attempted) {
    return smc_connection != IO_OBJECT_NULL;
  }
  smc_open_attempted = true;
  // AppleSMC only exists on Intel Macs; on Apple silicon the service is absent.
  io_service_t smc = IOServiceGetMatchingService(kIOMainPortDefault, IOServiceMatching("AppleSMC"));
  if (!smc) {
    return false;
  }
  kern_return_t kr = IOServiceOpen(smc, mach_task_self(), 0, &smc_connection);
  IOObjectRelease(smc);
  if (kr != kIOReturnSuccess) {
    smc_connection = IO_OBJECT_NULL;
    return false;
  }
  return true;
}

void nvtop_smc_close(void) {
  if (smc_connection != IO_OBJECT_NULL) {
    IOServiceClose(smc_connection);
    smc_connection = IO_OBJECT_NULL;
  }
  smc_open_attempted = false;
}

// Reads an SMC key and converts the usual numeric encodings to a double.
// SMC fixed-point types (sp78 and relatives) are big-endian, while the "flt "
// IEEE-754 type is stored little-endian (verified against powermetrics output).
static bool smc_read_number(uint32_t key, double *value) {
  SMCKeyData_t in = {0}, out = {0};
  in.key = key;
  in.data8 = SMC_CMD_READ_KEYINFO;
  if (smc_call(&in, &out) != kIOReturnSuccess || out.result != 0) {
    return false;
  }
  const uint32_t data_type = out.keyInfo.dataType;
  const uint32_t data_size = out.keyInfo.dataSize;
  if (data_size == 0 || data_size > sizeof(out.bytes)) {
    return false;
  }
  in.keyInfo.dataSize = data_size;
  in.data8 = SMC_CMD_READ_BYTES;
  if (smc_call(&in, &out) != kIOReturnSuccess || out.result != 0) {
    return false;
  }

  const uint8_t *bytes = out.bytes;
  if (data_type == SMC_TYPE_SP78 && data_size >= 2) {
    *value = (double)(int16_t)((bytes[0] << 8) | bytes[1]) / 256.0;
  } else if (data_type == SMC_TYPE_FPE2 && data_size >= 2) {
    const uint16_t half = (bytes[0] << 8) | bytes[1];
    const int exponent = (half >> 10) & 0x1f;
    const int significand = half & 0x3ff;
    double decoded;
    if (exponent == 0) {
      decoded = ldexp((double)significand, -24);
    } else if (exponent == 31) {
      return false; // inf/nan are never valid sensor readings
    } else {
      decoded = ldexp((double)(significand | 0x400), exponent - 25);
    }
    *value = (half & 0x8000) ? -decoded : decoded;
  } else if (data_type == SMC_TYPE_FLT && data_size >= 4) {
    const uint32_t raw = ((uint32_t)bytes[3] << 24) | ((uint32_t)bytes[2] << 16) | ((uint32_t)bytes[1] << 8) | bytes[0];
    float as_float;
    memcpy(&as_float, &raw, sizeof(as_float));
    if (!isfinite(as_float)) {
      return false;
    }
    *value = as_float;
  } else if (data_type == SMC_TYPE_UI8 && data_size >= 1) {
    *value = bytes[0];
  } else if (data_type == SMC_TYPE_UI16 && data_size >= 2) {
    *value = (double)((bytes[0] << 8) | bytes[1]);
  } else if (data_type == SMC_TYPE_UI32 && data_size >= 4) {
    *value =
        (double)(((uint32_t)bytes[0] << 24) | ((uint32_t)bytes[1] << 16) | ((uint32_t)bytes[2] << 8) | bytes[3]);
  } else {
    return false;
  }
  return true;
}

bool nvtop_smc_read_temperature(const char *key, double *celsius) {
  double value;
  if (!nvtop_smc_open() || !smc_read_number(nvtop_smc_fourcc(key), &value)) {
    return false;
  }
  // Reject implausible readings (absent sensors report 0 or -127)
  if (value <= 0. || value >= 130.) {
    return false;
  }
  *celsius = value;
  return true;
}

bool nvtop_smc_read_power(const char *key, double *watts) {
  double value;
  if (!nvtop_smc_open() || !smc_read_number(nvtop_smc_fourcc(key), &value)) {
    return false;
  }
  if (value < 0. || value > 2000.) {
    return false;
  }
  *watts = value;
  return true;
}

bool nvtop_smc_read_fan_rpm(const char *key, double *rpm) {
  double value;
  if (!nvtop_smc_open() || !smc_read_number(nvtop_smc_fourcc(key), &value)) {
    return false;
  }
  if (value < 0. || value > 20000.) {
    return false;
  }
  *rpm = value;
  return true;
}

bool nvtop_smc_has_key(const char *key) {
  double unused;
  return nvtop_smc_open() && smc_read_number(nvtop_smc_fourcc(key), &unused);
}
