// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include <vulkan/vulkan.h>

#include <cstdint>
#include <string>
#include <vector>

// What the driver can say about the device the renderers run on
// (docs/rendering/gpu-debugging.md#device-memory and #what-the-driver-says-
// about-a-loss): how full each memory heap is (VK_EXT_memory_budget), and,
// once the device is lost, what the driver says went wrong
// (VK_EXT_device_fault). Each is optional: a device without the extension
// answers what it can (the heap sizes; "no fault reporting") and nothing
// fails.
//
// The answers are plain data, so the RPC layer and the tests read them
// without a device. Attach/Detach bracket one device's life: GpuOwners
// attaches after vkCreateDevice and detaches before vkDestroyDevice, so a
// query never reaches a destroyed handle. Thread-safe.
namespace gpudiag {

struct Capabilities {
  bool memoryBudget = false; // VK_EXT_memory_budget enabled on the device
  bool deviceFault = false;  // VK_EXT_device_fault + its deviceFault feature
};

void Attach(VkPhysicalDevice physicalDevice, VkDevice device,
            const Capabilities& caps);
void Detach();

struct Heap {
  uint32_t index = 0;
  bool deviceLocal = false;
  uint64_t sizeBytes = 0;
  // From VK_EXT_memory_budget; 0 when the device does not report them.
  // `budget` is what the driver estimates this process may use before an
  // allocation fails or the heap starts to evict, `usage` what it uses now
  // (every process's allocations count against the budget, only ours here).
  uint64_t budgetBytes = 0;
  uint64_t usageBytes = 0;
};

struct MemoryReport {
  bool attached = false; // there is a device to ask
  bool budget = false;   // usage and budget are the driver's, not zero
  std::vector<Heap> heaps;
};

[[nodiscard]] MemoryReport Memory();

// One line for the log: "GPU memory: heap 0 (device-local) 812 of 7552 MB
// budget used, 8188 MB; heap 1 ...". Without the extension it says so and
// gives the sizes; without a device, that.
[[nodiscard]] std::string FormatMemory(const MemoryReport& report);

// Logs FormatMemory(Memory()) as a warning, prefixed with `why`. For an
// allocation that failed: what was full is the first question.
void LogMemory(const std::string& why);

struct FaultAddress {
  std::string type; // "invalid read", "invalid write", ...
  uint64_t address = 0;
  uint64_t precision = 0; // the address is known to within this many bytes
};
struct FaultVendor {
  std::string description;
  uint64_t code = 0;
  uint64_t data = 0;
};
struct FaultReport {
  bool supported = false; // the device has VK_EXT_device_fault enabled
  bool asked = false;     // vkGetDeviceFaultInfoEXT was called
  std::string result;     // its VkResult's name, when asked
  std::string description;
  std::vector<FaultAddress> addresses;
  std::vector<FaultVendor> vendor;
};

// Ask the driver what made the device lost. Only meaningful AFTER a loss.
[[nodiscard]] FaultReport QueryFault();

// The report as log lines, the first a summary ("GPU fault: <description>"
// or "GPU fault: none reported (the device has no VK_EXT_device_fault)").
[[nodiscard]] std::vector<std::string> FormatFault(const FaultReport& report);

// What a lost device leaves behind: asks for the fault (unless `injected`:
// a loss on purpose has none to ask about) and the memory, logs both, and
// returns the summary line to append to the loss's reason.
std::string DescribeLoss(bool injected);

// A VkDeviceFaultAddressTypeEXT value, in words.
[[nodiscard]] std::string FaultAddressTypeName(int type);

} // namespace gpudiag
