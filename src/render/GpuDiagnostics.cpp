// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "render/GpuDiagnostics.h"

#include "common/Logger.h"

#include <cinttypes>
#include <cstdio>
#include <mutex>

namespace gpudiag {

namespace {

std::mutex g_mutex;
VkPhysicalDevice g_physical = VK_NULL_HANDLE;
VkDevice g_device = VK_NULL_HANDLE;
Capabilities g_caps;

std::string Mb(uint64_t bytes) {
  char buf[32];
  std::snprintf(buf, sizeof buf, "%.0f",
                static_cast<double>(bytes) / 1048576.0);
  return buf;
}

std::string ResultName(VkResult r) {
  switch (r) {
  case VK_SUCCESS:
    return "VK_SUCCESS";
  case VK_INCOMPLETE:
    return "VK_INCOMPLETE";
  case VK_ERROR_OUT_OF_HOST_MEMORY:
    return "VK_ERROR_OUT_OF_HOST_MEMORY";
  case VK_ERROR_OUT_OF_DEVICE_MEMORY:
    return "VK_ERROR_OUT_OF_DEVICE_MEMORY";
  case VK_ERROR_DEVICE_LOST:
    return "VK_ERROR_DEVICE_LOST";
  default:
    return "VkResult " + std::to_string(static_cast<int>(r));
  }
}

} // namespace

void Attach(VkPhysicalDevice physicalDevice, VkDevice device,
            const Capabilities& caps) {
  std::lock_guard<std::mutex> lock(g_mutex);
  g_physical = physicalDevice;
  g_device = device;
  g_caps = caps;
}

void Detach() {
  std::lock_guard<std::mutex> lock(g_mutex);
  g_physical = VK_NULL_HANDLE;
  g_device = VK_NULL_HANDLE;
  g_caps = {};
}

MemoryReport Memory() {
  std::lock_guard<std::mutex> lock(g_mutex);
  MemoryReport out;
  if (g_physical == VK_NULL_HANDLE)
    return out;
  out.attached = true;
  // Without the extension the struct must not be chained: the query reads
  // only what the device enabled.
  VkPhysicalDeviceMemoryBudgetPropertiesEXT budget{};
  budget.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_MEMORY_BUDGET_PROPERTIES_EXT;
  VkPhysicalDeviceMemoryProperties2 props{};
  props.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_MEMORY_PROPERTIES_2;
  props.pNext = g_caps.memoryBudget ? &budget : nullptr;
  vkGetPhysicalDeviceMemoryProperties2(g_physical, &props);
  out.budget = g_caps.memoryBudget;
  const VkPhysicalDeviceMemoryProperties& m = props.memoryProperties;
  for (uint32_t i = 0; i < m.memoryHeapCount && i < VK_MAX_MEMORY_HEAPS; ++i) {
    Heap h;
    h.index = i;
    h.deviceLocal =
        (m.memoryHeaps[i].flags & VK_MEMORY_HEAP_DEVICE_LOCAL_BIT) != 0;
    h.sizeBytes = m.memoryHeaps[i].size;
    if (out.budget) {
      h.budgetBytes = budget.heapBudget[i];
      h.usageBytes = budget.heapUsage[i];
    }
    out.heaps.push_back(h);
  }
  return out;
}

std::string FormatMemory(const MemoryReport& report) {
  if (!report.attached)
    return "GPU memory: no device";
  std::string s = "GPU memory:";
  for (size_t i = 0; i < report.heaps.size(); ++i) {
    const Heap& h = report.heaps[i];
    s += (i == 0 ? " heap " : "; heap ") + std::to_string(h.index) +
         (h.deviceLocal ? " (device-local) " : " (host) ");
    if (report.budget)
      s += Mb(h.usageBytes) + " of " + Mb(h.budgetBytes) + " MB budget used, " +
           Mb(h.sizeBytes) + " MB";
    else
      s += Mb(h.sizeBytes) + " MB";
  }
  if (!report.budget)
    s += " (no usage or budget: the device has no VK_EXT_memory_budget)";
  return s;
}

void LogMemory(const std::string& why) {
  LOG_WARN("{}: {}", why, FormatMemory(Memory()));
}

std::string FaultAddressTypeName(int type) {
  switch (type) {
  case 0:
    return "none";
  case 1:
    return "invalid read";
  case 2:
    return "invalid write";
  case 3:
    return "invalid execute";
  case 4:
    return "instruction pointer unknown";
  case 5:
    return "instruction pointer invalid";
  case 6:
    return "instruction pointer fault";
  default:
    return "type " + std::to_string(type);
  }
}

FaultReport QueryFault() {
  std::lock_guard<std::mutex> lock(g_mutex);
  FaultReport out;
  out.supported = g_caps.deviceFault && g_device != VK_NULL_HANDLE;
#ifdef VK_EXT_device_fault
  if (!out.supported)
    return out;
  auto get = reinterpret_cast<PFN_vkGetDeviceFaultInfoEXT>(
      vkGetDeviceProcAddr(g_device, "vkGetDeviceFaultInfoEXT"));
  if (get == nullptr) {
    out.supported = false;
    return out;
  }
  out.asked = true;
  VkDeviceFaultCountsEXT counts{};
  counts.sType = VK_STRUCTURE_TYPE_DEVICE_FAULT_COUNTS_EXT;
  VkResult r = get(g_device, &counts, nullptr);
  if (r != VK_SUCCESS) {
    out.result = ResultName(r);
    return out;
  }
  std::vector<VkDeviceFaultAddressInfoEXT> addresses(counts.addressInfoCount);
  std::vector<VkDeviceFaultVendorInfoEXT> vendor(counts.vendorInfoCount);
  // No vendor binary: it is a blob for the vendor's own tools, and the
  // feature that allows it is not enabled.
  counts.vendorBinarySize = 0;
  VkDeviceFaultInfoEXT info{};
  info.sType = VK_STRUCTURE_TYPE_DEVICE_FAULT_INFO_EXT;
  info.pAddressInfos = addresses.empty() ? nullptr : addresses.data();
  info.pVendorInfos = vendor.empty() ? nullptr : vendor.data();
  r = get(g_device, &counts, &info);
  out.result = ResultName(r);
  if (r != VK_SUCCESS && r != VK_INCOMPLETE)
    return out;
  out.description = info.description;
  for (uint32_t i = 0; i < counts.addressInfoCount && i < addresses.size(); ++i)
    out.addresses.push_back(
        {FaultAddressTypeName(static_cast<int>(addresses[i].addressType)),
         addresses[i].reportedAddress, addresses[i].addressPrecision});
  for (uint32_t i = 0; i < counts.vendorInfoCount && i < vendor.size(); ++i)
    out.vendor.push_back({vendor[i].description, vendor[i].vendorFaultCode,
                          vendor[i].vendorFaultData});
#else
  out.supported = false;
#endif
  return out;
}

std::vector<std::string> FormatFault(const FaultReport& report) {
  std::vector<std::string> lines;
  if (!report.supported) {
    lines.push_back("GPU fault: none reported (the device has no "
                    "VK_EXT_device_fault)");
    return lines;
  }
  if (!report.asked) {
    lines.push_back("GPU fault: not asked");
    return lines;
  }
  if (report.result != "VK_SUCCESS" && report.result != "VK_INCOMPLETE") {
    lines.push_back("GPU fault: the driver did not answer (" + report.result +
                    ")");
    return lines;
  }
  lines.push_back("GPU fault: " +
                  (report.description.empty() ? std::string("no description")
                                              : report.description) +
                  " (" + std::to_string(report.addresses.size()) +
                  " address record(s), " +
                  std::to_string(report.vendor.size()) + " vendor record(s))");
  for (const FaultAddress& a : report.addresses) {
    char buf[96];
    std::snprintf(buf, sizeof buf,
                  "0x%016" PRIx64 " (to within %" PRIu64 " bytes)", a.address,
                  a.precision);
    lines.push_back("  address: " + a.type + " at " + buf);
  }
  for (const FaultVendor& v : report.vendor) {
    char buf[80];
    std::snprintf(buf, sizeof buf, "code 0x%" PRIx64 ", data 0x%" PRIx64,
                  v.code, v.data);
    lines.push_back("  vendor: " + v.description + " (" + buf + ")");
  }
  return lines;
}

std::string DescribeLoss(bool injected) {
  std::string summary;
  if (injected) {
    summary = "GPU fault: not asked (a loss on purpose)";
    LOG_ERROR("{}", summary);
  } else {
    const std::vector<std::string> lines = FormatFault(QueryFault());
    for (const std::string& l : lines)
      LOG_ERROR("{}", l);
    summary = lines.front();
  }
  LOG_ERROR("{}", FormatMemory(Memory()));
  return summary;
}

} // namespace gpudiag
