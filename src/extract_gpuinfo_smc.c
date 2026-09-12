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

#include "nvtop/extract_gpuinfo_smc.h"
#include "nvtop/extract_gpuinfo_smc_decode.h"

#include <stddef.h>

#include <IOKit/IOKitLib.h>

// AppleSMC user client protocol, as used by many open-source monitoring tools
// (smcFanControl, osx-cpu-temp, Stats, ...). Only reading is implemented here.
// The structure layout is part of the kernel ABI; the offsets are asserted at
// compile time because a layout mismatch would silently corrupt every call.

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

_Static_assert(sizeof(SMCKeyData_t) == 80, "SMCKeyData_t ABI size mismatch");
_Static_assert(offsetof(SMCKeyData_t, vers) == 4, "SMCKeyData_t.vers offset mismatch");
_Static_assert(offsetof(SMCKeyData_t, pLimitData) == 12, "SMCKeyData_t.pLimitData offset mismatch");
_Static_assert(offsetof(SMCKeyData_t, keyInfo) == 28, "SMCKeyData_t.keyInfo offset mismatch");
_Static_assert(offsetof(SMCKeyData_t, result) == 40, "SMCKeyData_t.result offset mismatch");
_Static_assert(offsetof(SMCKeyData_t, data8) == 42, "SMCKeyData_t.data8 offset mismatch");
_Static_assert(offsetof(SMCKeyData_t, data32) == 44, "SMCKeyData_t.data32 offset mismatch");
_Static_assert(offsetof(SMCKeyData_t, bytes) == 48, "SMCKeyData_t.bytes offset mismatch");

#define SMC_CALL_INDEX 2
#define SMC_CMD_READ_BYTES 5
#define SMC_CMD_READ_KEYINFO 9

static io_connect_t smc_connection;
static bool smc_open_attempted;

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
  return nvtop_smc_decode_value(data_type, out.bytes, data_size, value);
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
