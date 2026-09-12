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

#include "list.h"
#include "nvtop/info_messages.h"

#include <string.h>
#include <sys/sysctl.h>

#ifdef NVTOP_APPLE_SMC
#include "nvtop/extract_gpuinfo_smc.h"
#endif

enum messages {
  MPX_SHARED_METRICS,
};

static const char *allMessages[] = {
    "On Mac Pro MPX modules, GPU power is measured per module and shown on the module's "
    "first die, and the fan reading is the shared chassis fan",
};
static const char *message_array[sizeof(allMessages) / sizeof(*allMessages)];

void get_info_messages(struct list_head *devices, unsigned *num_messages, const char ***messages) {
  (void)devices;
  (void)messages;
  *num_messages = 0;

#ifdef NVTOP_APPLE_SMC
  // The shared-metrics disclosure only applies to MacPro7,1 machines with MPX modules,
  // which is where the SMC power mapping exists.
  char model[64] = {0};
  size_t model_size = sizeof(model) - 1;
  if (sysctlbyname("hw.model", model, &model_size, NULL, 0) != 0 || strcmp(model, "MacPro7,1") != 0) {
    return;
  }
  if (!nvtop_smc_has_key("PDG0") && !nvtop_smc_has_key("PDG2")) {
    return;
  }

  *messages = message_array;
  message_array[(*num_messages)++] = allMessages[MPX_SHARED_METRICS];
#endif
}
