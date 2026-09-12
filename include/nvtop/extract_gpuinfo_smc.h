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

#ifndef EXTRACT_GPUINFO_SMC_H__
#define EXTRACT_GPUINFO_SMC_H__

#include <stdbool.h>
#include <stdint.h>

#include "nvtop/extract_gpuinfo_smc_decode.h"

// Minimal read-only AppleSMC (System Management Controller) access for Intel Macs.
// Always returns false on Apple silicon, which has no AppleSMC service.

bool nvtop_smc_open(void); // Idempotent; true when the SMC connection is usable
void nvtop_smc_close(void);

bool nvtop_smc_read_temperature(const char *key, double *celsius);
bool nvtop_smc_read_power(const char *key, double *watts);
bool nvtop_smc_read_fan_rpm(const char *key, double *rpm);
bool nvtop_smc_has_key(const char *key);

#endif // EXTRACT_GPUINFO_SMC_H__
