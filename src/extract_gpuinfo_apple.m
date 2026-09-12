/*
 * Copyright (C) 2023 Robin Voetter <robin@voetter.nl>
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

#include "nvtop/common.h"
#include "nvtop/device_discovery.h"
#include "nvtop/extract_gpuinfo_common.h"
#include "nvtop/extract_gpuinfo_smc.h"
#include "nvtop/time.h"

#include <assert.h>
#include <Metal/Metal.h>
#include <IOKit/IOKitLib.h>
#include <QuartzCore/QuartzCore.h>
#include <sys/sysctl.h>
#include <uthash.h>

// Cumulative GPU time (in nanoseconds) attributed to a process, kept between two
// process refreshes so that per-process utilization can be derived from the delta.
struct apple_process_gpu_time {
  pid_t pid;
  uint64_t previous_sample_ns; // Sum of the process' accumulatedGPUTime at the previous refresh
  uint64_t current_sample_ns;  // Sum being built during the current refresh
  nvtop_time previous_tstamp;  // Time at which previous_sample_ns was captured
  bool has_baseline;           // False until the process has been seen at two refreshes
  bool seen_this_refresh;
  UT_hash_handle hh;
};

struct gpu_info_apple {
  struct gpu_info base;
  id<MTLDevice> device;
  io_service_t gpu_service;
  bool disambiguate_name; // True when several Metal devices report the same name
  const char *smc_temp_key;  // SMC key reporting this die's temperature, or NULL
  const char *smc_power_key; // SMC key reporting this device's power draw, or NULL
  struct apple_process_gpu_time *process_times;
};

static bool gpuinfo_apple_init(void);
static void gpuinfo_apple_shutdown(void);
static const char *gpuinfo_apple_last_error_string(void);
static bool gpuinfo_apple_get_device_handles(struct list_head *devices, unsigned *count);
static void gpuinfo_apple_populate_static_info(struct gpu_info *_gpu_info);
static void gpuinfo_apple_refresh_dynamic_info(struct gpu_info *_gpu_info);
static void gpuinfo_apple_get_running_processes(struct gpu_info *_gpu_info);

static struct gpu_vendor gpu_vendor_apple = {
  .init = gpuinfo_apple_init,
  .shutdown = gpuinfo_apple_shutdown,
  .last_error_string = gpuinfo_apple_last_error_string,
  .get_device_handles = gpuinfo_apple_get_device_handles,
  .populate_static_info = gpuinfo_apple_populate_static_info,
  .refresh_dynamic_info = gpuinfo_apple_refresh_dynamic_info,
  .refresh_running_processes = gpuinfo_apple_get_running_processes,
  .name = "apple",
};

static unsigned apple_gpu_count;
static struct gpu_info_apple *gpu_infos;

__attribute__((constructor)) static void init_extract_gpuinfo_apple(void) { register_gpu_vendor(&gpu_vendor_apple); }

static bool gpuinfo_apple_init(void) {
  apple_gpu_count = 0;
  gpu_infos = NULL;
  return true;
}

static void gpuinfo_apple_shutdown(void) {
  for (unsigned i = 0; i < apple_gpu_count; ++i) {
    struct gpu_info_apple *gpu_info = &gpu_infos[i];
    [gpu_info->device release];
    IOObjectRelease(gpu_info->gpu_service);

    struct apple_process_gpu_time *entry, *tmp;
    HASH_ITER(hh, gpu_info->process_times, entry, tmp) {
      HASH_DEL(gpu_info->process_times, entry);
      free(entry);
    }
  }

  nvtop_smc_close();
  free(gpu_infos);
  gpu_infos = NULL;
  apple_gpu_count = 0;
}

static const char *gpuinfo_apple_last_error_string(void) {
  return "An unanticipated error occurred while accessing Apple "
         "information\n";
}

// Assigns the SMC keys that report this device's temperature and power draw.
// AMD's IOAccelerator statistics expose the keys but leave them at zero on the
// Mac Pro MPX modules, so the chassis SMC is the only telemetry source there.
// SMC key layouts are per Mac model; only layouts verified by per-die load tests
// are mapped. Anything unmapped simply leaves the metric unreported.
static void gpuinfo_apple_assign_smc_keys(struct gpu_info_apple *gpu_info) {
  if ([gpu_info->device hasUnifiedMemory] || !nvtop_smc_open()) {
    return;
  }

  char model[64] = {0};
  size_t model_size = sizeof(model) - 1;
  sysctlbyname("hw.model", model, &model_size, NULL, 0);

  const NSUInteger slot = [gpu_info->device locationNumber];
  const uint32_t peer = [gpu_info->device peerIndex];

  if (strcmp(model, "MacPro7,1") == 0) {
    // MacPro7,1 with MPX modules, mapped by per-die load tests: the slot 1 module's
    // dies report to TG3d (peer 0) and TG0d (peer 1). The slot 3 module's die
    // temperatures are not exposed through any SMC key (verified by diffing the full
    // key table against per-die burns). Power is measured per MPX module (PDG0 = slot 1,
    // PDG2 = slot 3), not per die; the module's rail is attributed to its first die so
    // that summing the per-device readings yields the correct total.
    if (slot == 3) {
      if (peer == 0) {
        gpu_info->smc_power_key = "PDG2";
      }
    } else if (slot == 1) {
      gpu_info->smc_temp_key = peer == 0 ? "TG3d" : "TG0d";
      if (peer == 0) {
        gpu_info->smc_power_key = "PDG0";
      }
    }
  } else {
    // Intel Macs with a single discrete GPU expose one die temperature ("GPU die").
    if (nvtop_smc_has_key("TG0d")) {
      gpu_info->smc_temp_key = "TG0d";
    } else if (nvtop_smc_has_key("TG0D")) {
      gpu_info->smc_temp_key = "TG0D";
    }
    // iMacs report discrete GPU power through the PCGT key (Watts).
    if (nvtop_smc_has_key("PCGT")) {
      gpu_info->smc_power_key = "PCGT";
    }
  }
}

// Order devices deterministically: by slot, then by die within the slot, then by registry id.
// Metal's own enumeration order is arbitrary, which matters on multi-die machines (e.g. Mac Pro
// with two dual-die Vega II Duo modules).
static int gpuinfo_apple_compare_devices(const void *a, const void *b) {
  const struct gpu_info_apple *gpu_a = a;
  const struct gpu_info_apple *gpu_b = b;
  const NSUInteger slot_a = [gpu_a->device locationNumber];
  const NSUInteger slot_b = [gpu_b->device locationNumber];
  if (slot_a != slot_b)
    return slot_a < slot_b ? -1 : 1;
  const uint32_t peer_a = [gpu_a->device peerIndex];
  const uint32_t peer_b = [gpu_b->device peerIndex];
  if (peer_a != peer_b)
    return peer_a < peer_b ? -1 : 1;
  const uint64_t id_a = [gpu_a->device registryID];
  const uint64_t id_b = [gpu_b->device registryID];
  if (id_a != id_b)
    return id_a < id_b ? -1 : 1;
  return 0;
}

static bool gpuinfo_apple_get_device_handles(struct list_head *devices, unsigned *count) {
  NSArray<id<MTLDevice>> *mtl_devices = MTLCopyAllDevices();

  const unsigned mtl_count = [mtl_devices count];
  gpu_infos = calloc(mtl_count, sizeof(*gpu_infos));
  for (unsigned int i = 0; i < mtl_count; ++i) {
    id<MTLDevice> dev = mtl_devices[i];
    const uint64_t registry_id = [dev registryID];
    const io_service_t gpu_service = IOServiceGetMatchingService(kIOMainPortDefault, IORegistryEntryIDMatching(registry_id));
    assert(MACH_PORT_VALID(gpu_service));

    gpu_infos[i].base.vendor = &gpu_vendor_apple;
    gpu_infos[i].device = dev;
    gpu_infos[i].gpu_service = gpu_service;
  }

  // Flag devices whose name is reported by more than one Metal device so that a
  // distinguishing suffix can be appended to it (all dies of a multi-die GPU share
  // the same name, e.g. four "AMD Radeon Pro Vega II Duo").
  for (unsigned i = 0; i < mtl_count; ++i) {
    for (unsigned j = i + 1; j < mtl_count; ++j) {
      if ([gpu_infos[i].device.name isEqualToString:gpu_infos[j].device.name]) {
        gpu_infos[i].disambiguate_name = true;
        gpu_infos[j].disambiguate_name = true;
      }
    }
  }

  qsort(gpu_infos, mtl_count, sizeof(*gpu_infos), gpuinfo_apple_compare_devices);

  for (unsigned i = 0; i < mtl_count; ++i) {
    list_add_tail(&gpu_infos[i].base.list, devices);
  }
  apple_gpu_count = mtl_count;
  *count = apple_gpu_count;

  [mtl_devices release];
  return true;
}

static void gpuinfo_apple_populate_static_info(struct gpu_info *_gpu_info) {
  struct gpu_info_apple *gpu_info = container_of(_gpu_info, struct gpu_info_apple, base);
  struct gpuinfo_static_info *static_info = &gpu_info->base.static_info;
  RESET_ALL(static_info->valid);

  const char *name = [[gpu_info->device name] UTF8String];
  if (gpu_info->disambiguate_name) {
    // Append enough location information to tell identical devices apart. On a Mac Pro,
    // this matches system_profiler's naming, e.g. "AMD Radeon Pro Vega II Duo (Slot 1, GPU 2)".
    id<MTLDevice> device = gpu_info->device;
    if ([device location] == MTLDeviceLocationSlot && [device peerCount] > 1) {
      snprintf(static_info->device_name, sizeof(static_info->device_name), "%s (Slot %lu, GPU %u)", name,
               (unsigned long)[device locationNumber], [device peerIndex] + 1);
    } else if ([device location] == MTLDeviceLocationSlot) {
      snprintf(static_info->device_name, sizeof(static_info->device_name), "%s (Slot %lu)", name,
               (unsigned long)[device locationNumber]);
    } else if ([device peerCount] > 1) {
      snprintf(static_info->device_name, sizeof(static_info->device_name), "%s (GPU %u)", name, [device peerIndex] + 1);
    } else {
      snprintf(static_info->device_name, sizeof(static_info->device_name), "%s (#%llx)", name,
               (unsigned long long)[device registryID]);
    }
  } else {
    strncpy(static_info->device_name, name, sizeof(static_info->device_name));
  }
  SET_VALID(gpuinfo_device_name_valid, static_info->valid);

  gpuinfo_apple_assign_smc_keys(gpu_info);

  static_info->integrated_graphics = [gpu_info->device location] == MTLDeviceLocationBuiltIn;
  static_info->encode_decode_shared = true;
}

// Set a dynamic info field from a PerformanceStatistics number, but only when the driver
// reports a non-zero value: several AMD drivers expose these keys yet leave them stuck at
// zero (observed on Mac Pro Vega II modules for temperature, power and clocks), in which
// case the metric is better left unreported.
#define SET_DYNAMIC_FROM_STAT_IF_NONZERO(dynamic_info, field, stats_dict, key)                                             \
  do {                                                                                                                     \
    id stat_value_ = [(stats_dict)objectForKey:(key)];                                                                     \
    if (stat_value_ != nil) {                                                                                              \
      const uint64_t stat_uint_ = [stat_value_ unsignedLongLongValue];                                                     \
      if (stat_uint_ > 0) {                                                                                                \
        SET_GPUINFO_DYNAMIC((dynamic_info), field, stat_uint_);                                                            \
      }                                                                                                                    \
    }                                                                                                                      \
  } while (0)

static void gpuinfo_apple_refresh_dynamic_info(struct gpu_info *_gpu_info) {
  struct gpu_info_apple *gpu_info = container_of(_gpu_info, struct gpu_info_apple, base);
  struct gpuinfo_dynamic_info *dynamic_info = &gpu_info->base.dynamic_info;
  RESET_ALL(dynamic_info->valid);

  CFMutableDictionaryRef cf_props;
  if (IORegistryEntryCreateCFProperties(gpu_info->gpu_service, &cf_props, kCFAllocatorDefault, kNilOptions) != kIOReturnSuccess) {
    return;
  }
  NSDictionary *props = (__bridge NSDictionary*) cf_props;
  NSDictionary *performance_statistics = [props objectForKey:@"PerformanceStatistics"];
  if (!performance_statistics) {
    CFRelease(props);
    return;
  }

  id device_utilization_info = [performance_statistics objectForKey:@"Device Utilization %"];
  if (device_utilization_info == nil) {
    // Some drivers (e.g. AMD's) additionally expose this differently-named idle metric.
    device_utilization_info = [performance_statistics objectForKey:@"GPU Activity(%)"];
  }
  if (device_utilization_info != nil) {
    const uint64_t gpu_util_rate = [device_utilization_info integerValue];
    SET_GPUINFO_DYNAMIC(dynamic_info, gpu_util_rate, gpu_util_rate);
  }

  if ([gpu_info->device hasUnifiedMemory]) {
    // [gpu_info->device currentAllocatedSize] returns the amount of memory allocated by this process, not
    // as allocated on the GPU globally. The performance statistics dictionary has the real value that we
    // are interested in, the amount of system memory allocated by the GPU.
    id system_memory_info = [performance_statistics objectForKey:@"Alloc system memory"];
    if (system_memory_info != nil) {
      const uint64_t mem_used = [system_memory_info integerValue];
      SET_GPUINFO_DYNAMIC(dynamic_info, used_memory, mem_used);
    }

    // Memory is unified, so query the amount of system memory instead.
    mach_msg_type_number_t host_size = HOST_BASIC_INFO_COUNT;
    host_basic_info_data_t info;
    if (host_info(mach_host_self(), HOST_BASIC_INFO, (host_info_t) &info, &host_size) == KERN_SUCCESS) {
      SET_GPUINFO_DYNAMIC(dynamic_info, total_memory, info.max_mem);
    }
  } else {
    // Discrete GPU with dedicated VRAM. AMD's IOAccelerator statistics report the video
    // memory currently in use; the key name has varied between drivers, so try the known
    // variants. Memory that the driver keeps around for reuse ("orphanedReusableVidMemoryBytes")
    // is deliberately not counted as used: it is reclaimable, hence available.
    id vram_used_info = [performance_statistics objectForKey:@"vramUsedBytes"];
    if (vram_used_info == nil) {
      vram_used_info = [performance_statistics objectForKey:@"inUseVidMemoryBytes"];
    }
    if (vram_used_info != nil) {
      const uint64_t mem_used = [vram_used_info unsignedLongLongValue];
      SET_GPUINFO_DYNAMIC(dynamic_info, used_memory, mem_used);
    }

    // The recommended working set size of a discrete GPU is its dedicated VRAM size (this is
    // what MoltenVK also reports). Make sure it never undershoots the reported used memory so
    // that the free memory computation below cannot underflow.
    uint64_t mem_total = [gpu_info->device recommendedMaxWorkingSetSize];
    if (GPUINFO_DYNAMIC_FIELD_VALID(dynamic_info, used_memory) && mem_total < dynamic_info->used_memory) {
      mem_total = dynamic_info->used_memory;
    }
    SET_GPUINFO_DYNAMIC(dynamic_info, total_memory, mem_total);
  }

  // Discrete-class telemetry. Exposed by some drivers; stuck at zero on others, in which
  // case these stay unreported (see the macro comment above).
  SET_DYNAMIC_FROM_STAT_IF_NONZERO(dynamic_info, gpu_temp, performance_statistics, @"Temperature(C)");
  SET_DYNAMIC_FROM_STAT_IF_NONZERO(dynamic_info, gpu_clock_speed, performance_statistics, @"Core Clock(MHz)");
  SET_DYNAMIC_FROM_STAT_IF_NONZERO(dynamic_info, mem_clock_speed, performance_statistics, @"Memory Clock(MHz)");
  id power_info = [performance_statistics objectForKey:@"Total Power(W)"];
  if (power_info != nil) {
    const uint64_t power_milliwatt = [power_info unsignedLongLongValue] * 1000;
    if (power_milliwatt > 0) {
      SET_GPUINFO_DYNAMIC(dynamic_info, power_draw, power_milliwatt);
    }
  }

  CFRelease(props);

  // Chassis SMC telemetry (Intel Macs): covers what the driver leaves at zero.
  if (!GPUINFO_DYNAMIC_FIELD_VALID(dynamic_info, gpu_temp) && gpu_info->smc_temp_key) {
    double celsius;
    if (nvtop_smc_read_temperature(gpu_info->smc_temp_key, &celsius)) {
      SET_GPUINFO_DYNAMIC(dynamic_info, gpu_temp, (unsigned)(celsius + 0.5));
    }
  }
  if (!GPUINFO_DYNAMIC_FIELD_VALID(dynamic_info, power_draw) && gpu_info->smc_power_key) {
    double watts;
    if (nvtop_smc_read_power(gpu_info->smc_power_key, &watts)) {
      SET_GPUINFO_DYNAMIC(dynamic_info, power_draw, (unsigned)(watts * 1000.));
    }
  }
  // MPX modules have no fans of their own; the Mac Pro's chassis fans are their cooling.
  if ([gpu_info->device location] == MTLDeviceLocationSlot) {
    double rpm;
    if (nvtop_smc_read_fan_rpm("F0Ac", &rpm)) {
      SET_GPUINFO_DYNAMIC(dynamic_info, fan_rpm, (unsigned)(rpm + 0.5));
    }
  }

  if (GPUINFO_DYNAMIC_FIELD_VALID(dynamic_info, used_memory) && GPUINFO_DYNAMIC_FIELD_VALID(dynamic_info, total_memory) &&
      dynamic_info->used_memory <= dynamic_info->total_memory) {
    SET_GPUINFO_DYNAMIC(dynamic_info, free_memory, dynamic_info->total_memory - dynamic_info->used_memory);
    SET_GPUINFO_DYNAMIC(dynamic_info, mem_util_rate,
                        (dynamic_info->total_memory - dynamic_info->free_memory) * 100 / dynamic_info->total_memory);

  }
}

// Extract the pid and cumulative GPU time (if any) out of an IORegistry node living
// underneath a GPU's accelerator service. Returns false when the node is not a user
// client created by a process.
static bool gpuinfo_apple_get_process_info(io_object_t user_client, pid_t *pid, uint64_t *gpu_time_ns) {
  CFMutableDictionaryRef cf_props;
  if (IORegistryEntryCreateCFProperties(user_client, &cf_props, kCFAllocatorDefault, kNilOptions) != kIOReturnSuccess) {
    return false;
  }
  NSDictionary *user_client_info = (__bridge NSDictionary *)cf_props;

  bool success = false;
  id client_creator_info = [user_client_info objectForKey:@"IOUserClientCreator"];
  if ([client_creator_info isKindOfClass:[NSString class]]) {
    const char *client_creator = [client_creator_info UTF8String];
    // Client creator is in form: pid <pid>, <name>
    if (sscanf(client_creator, "pid %d,", pid) == 1) {
      success = true;
    }
  }

  if (success) {
    // AMD user clients (command queues, 2D contexts, ...) expose the cumulative GPU time
    // spent by the client in nanoseconds. Not all user clients carry it (and AGX ones
    // don't), in which case the process simply gets no time attributed from this node.
    id gpu_time_info = [user_client_info objectForKey:@"accumulatedGPUTime"];
    if (gpu_time_info != nil) {
      *gpu_time_ns = [gpu_time_info unsignedLongLongValue];
    }
  }

  CFRelease(cf_props);
  return success;
}

static void gpuinfo_apple_get_running_processes(struct gpu_info *_gpu_info) {
  struct gpu_info_apple *gpu_info = container_of(_gpu_info, struct gpu_info_apple, base);
  _gpu_info->processes_count = 0;

  // We can find out which processes are running on a particular GPU using the IO Registry.
  // The IOService associated to the MTLDevice has user client child nodes ("AGXDeviceUserClient"
  // on Apple silicon, "AMDRadeon*AMDAccel*" nodes on discrete AMD GPUs) whose
  // "IOUserClientCreator" property identifies the process that created them. Some of these
  // nodes additionally expose an "accumulatedGPUTime" counter (in nanoseconds); summing it
  // per process and comparing it between two refreshes yields per-process GPU utilization.

  nvtop_time current_time;
  nvtop_get_current_time(&current_time);

  // Reset the per-process accumulation for this refresh.
  struct apple_process_gpu_time *entry, *tmp;
  HASH_ITER(hh, gpu_info->process_times, entry, tmp) {
    entry->seen_this_refresh = false;
    entry->current_sample_ns = 0;
  }

  io_iterator_t iterator;
  if (IORegistryEntryGetChildIterator(gpu_info->gpu_service, kIOServicePlane, &iterator) != kIOReturnSuccess) {
    return;
  }

  for (io_object_t child = IOIteratorNext(iterator); child; child = IOIteratorNext(iterator)) {
    pid_t pid;
    uint64_t gpu_time_ns = 0;
    const bool is_process_client = gpuinfo_apple_get_process_info(child, &pid, &gpu_time_ns);
    IOObjectRelease(child);
    if (!is_process_client) {
      continue;
    }

    HASH_FIND_INT(gpu_info->process_times, &pid, entry);
    if (!entry) {
      entry = calloc(1, sizeof(*entry));
      if (!entry) {
        perror("Could not allocate memory: ");
        exit(EXIT_FAILURE);
      }
      entry->pid = pid;
      HASH_ADD_INT(gpu_info->process_times, pid, entry);
    }
    entry->seen_this_refresh = true;
    entry->current_sample_ns += gpu_time_ns;
  }
  IOObjectRelease(iterator);

  unsigned int count = 0;
  HASH_ITER(hh, gpu_info->process_times, entry, tmp) {
    if (!entry->seen_this_refresh) {
      HASH_DEL(gpu_info->process_times, entry);
      free(entry);
      continue;
    }

    if (_gpu_info->processes_array_size < count + 1) {
      _gpu_info->processes_array_size += COMMON_PROCESS_LINEAR_REALLOC_INC;
      _gpu_info->processes = reallocarray(_gpu_info->processes, _gpu_info->processes_array_size, sizeof(*_gpu_info->processes));
      if (!_gpu_info->processes) {
        perror("Could not allocate memory: ");
        exit(EXIT_FAILURE);
      }
    }

    struct gpu_process *process = &_gpu_info->processes[count++];
    RESET_ALL(process->valid);
    process->type = gpu_process_graphical_compute;
    process->pid = entry->pid;
    SET_GPUINFO_PROCESS(process, gfx_engine_used, entry->current_sample_ns);

    if (entry->has_baseline) {
      const uint64_t time_elapsed = nvtop_difftime_u64(entry->previous_tstamp, current_time);
      // The accumulatedGPUTime counter can advance slightly faster than wall clock under
      // full load (observed up to ~1.1x on AMD), so unlike DRM fdinfo time it must not be
      // required to fit between two wall timestamps; the result is simply clamped to 100%.
      // A decreasing sum means the process' queues were destroyed and recreated since the
      // previous refresh, in which case the delta is unknowable and this sample is skipped.
      if (time_elapsed > 0 && entry->current_sample_ns >= entry->previous_sample_ns) {
        unsigned gpu_usage =
            busy_usage_from_time_usage_round(entry->current_sample_ns, entry->previous_sample_ns, time_elapsed);
        if (gpu_usage > 100) {
          gpu_usage = 100;
        }
        SET_GPUINFO_PROCESS(process, gpu_usage, gpu_usage);
        SET_GPUINFO_PROCESS(process, sample_delta, time_elapsed);
      }
    }

    entry->previous_sample_ns = entry->current_sample_ns;
    entry->previous_tstamp = current_time;
    entry->has_baseline = true;
  }

  _gpu_info->processes_count = count;
}
