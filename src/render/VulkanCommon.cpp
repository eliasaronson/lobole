// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "render/VulkanCommon.h"

#include "common/Logger.h"
#include "common/RuntimePaths.h"
#include "render/GpuDiagnostics.h"

#include <algorithm>
#include <atomic>
#include <cstring>
#include <fstream>
#include <iterator>

namespace vkutil {

uint32_t FindMemoryType(VkPhysicalDevice physicalDevice, uint32_t typeFilter,
                        VkMemoryPropertyFlags props) {
  VkPhysicalDeviceMemoryProperties memProps;
  vkGetPhysicalDeviceMemoryProperties(physicalDevice, &memProps);
  for (uint32_t i = 0; i < memProps.memoryTypeCount; i++) {
    if ((typeFilter & (1u << i)) &&
        (memProps.memoryTypes[i].propertyFlags & props) == props) {
      return i;
    }
  }
  LOG_ERROR("Vulkan: no memory type matches filter {:#x} with properties {:#x}",
            typeFilter, static_cast<uint32_t>(props));
  gpudiag::LogMemory("Vulkan: no memory type");
  return kNoMemoryType;
}

// Every successful vkAllocateMemory below bumps this. See the header for why
// it is monotonic rather than a live count.
std::atomic<uint64_t> g_deviceAllocations{0};

bool CreateBuffer(VkDevice device, VkPhysicalDevice physicalDevice,
                  VkDeviceSize size, VkBufferUsageFlags usage,
                  VkMemoryPropertyFlags props, VkBuffer& buffer,
                  VkDeviceMemory& memory) {
  // Cleared up front so a caller that ignores the return value still sees
  // null handles rather than whatever was on the stack.
  buffer = VK_NULL_HANDLE;
  memory = VK_NULL_HANDLE;

  VkBufferCreateInfo bufferInfo{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO};
  bufferInfo.size = size;
  bufferInfo.usage = usage;
  bufferInfo.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
  if (vkCreateBuffer(device, &bufferInfo, nullptr, &buffer) != VK_SUCCESS) {
    LOG_ERROR("Vulkan: vkCreateBuffer failed for {} bytes", size);
    buffer = VK_NULL_HANDLE;
    return false;
  }

  VkMemoryRequirements req;
  vkGetBufferMemoryRequirements(device, buffer, &req);
  const uint32_t typeIndex =
      FindMemoryType(physicalDevice, req.memoryTypeBits, props);
  if (typeIndex == kNoMemoryType) {
    vkDestroyBuffer(device, buffer, nullptr);
    buffer = VK_NULL_HANDLE;
    return false;
  }

  VkMemoryAllocateInfo allocInfo{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
  allocInfo.allocationSize = req.size;
  allocInfo.memoryTypeIndex = typeIndex;

  // A buffer whose device address is taken (the ray-tracing SBT, acceleration
  // structure storage) must have the matching allocate flag or
  // vkGetBufferDeviceAddress is invalid use.
  VkMemoryAllocateFlagsInfo flagsInfo{
      VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_FLAGS_INFO};
  flagsInfo.flags = VK_MEMORY_ALLOCATE_DEVICE_ADDRESS_BIT;
  if (usage & VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT)
    allocInfo.pNext = &flagsInfo;

  if (vkAllocateMemory(device, &allocInfo, nullptr, &memory) != VK_SUCCESS) {
    LOG_ERROR("Vulkan: vkAllocateMemory failed for {} bytes (this process has "
              "made {} device allocations; the limit is a device property)",
              req.size, g_deviceAllocations.load());
    gpudiag::LogMemory("Vulkan: buffer allocation failed");
    vkDestroyBuffer(device, buffer, nullptr);
    buffer = VK_NULL_HANDLE;
    memory = VK_NULL_HANDLE;
    return false;
  }
  g_deviceAllocations.fetch_add(1, std::memory_order_relaxed);

  vkBindBufferMemory(device, buffer, memory, 0);
  return true;
}

bool CreateReadbackBuffer(VkDevice device, VkPhysicalDevice physicalDevice,
                          VkDeviceSize size, VkBuffer& buffer,
                          VkDeviceMemory& memory) {
  VkPhysicalDeviceMemoryProperties memProps;
  vkGetPhysicalDeviceMemoryProperties(physicalDevice, &memProps);
  const auto has = [&](VkMemoryPropertyFlags want) {
    for (uint32_t i = 0; i < memProps.memoryTypeCount; i++)
      if ((memProps.memoryTypes[i].propertyFlags & want) == want)
        return true;
    return false;
  };
  constexpr VkMemoryPropertyFlags kVisible =
      VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT;
  constexpr VkMemoryPropertyFlags kCached =
      kVisible | VK_MEMORY_PROPERTY_HOST_CACHED_BIT;
  constexpr VkMemoryPropertyFlags kCoherent =
      kVisible | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT;
  // Cached first: uncached memory is write-combined, and reading it back a
  // pixel at a time cost 27 s for a 10240 x 6400 frame the GPU drew in 0.3.
  const VkMemoryPropertyFlags props = has(kCached | kCoherent)
                                          ? (kCached | kCoherent)
                                      : has(kCached) ? kCached
                                                     : kCoherent;
  return CreateBuffer(device, physicalDevice, size,
                      VK_BUFFER_USAGE_TRANSFER_DST_BIT, props, buffer, memory);
}

const void* MapReadback(VkDevice device, VkDeviceMemory memory) {
  void* mapped = nullptr;
  if (vkMapMemory(device, memory, 0, VK_WHOLE_SIZE, 0, &mapped) != VK_SUCCESS)
    return nullptr;
  // Needed when the memory is cached but not coherent; allowed (and free)
  // when it is coherent.
  VkMappedMemoryRange range{VK_STRUCTURE_TYPE_MAPPED_MEMORY_RANGE};
  range.memory = memory;
  range.offset = 0;
  range.size = VK_WHOLE_SIZE;
  vkInvalidateMappedMemoryRanges(device, 1, &range);
  return mapped;
}

void DestroyBuffer(VkDevice device, VkBuffer& buffer, VkDeviceMemory& memory,
                   void** mapped) {
  if (mapped != nullptr && *mapped != nullptr) {
    vkUnmapMemory(device, memory);
    *mapped = nullptr;
  }
  if (buffer != VK_NULL_HANDLE) {
    vkDestroyBuffer(device, buffer, nullptr);
    buffer = VK_NULL_HANDLE;
  }
  if (memory != VK_NULL_HANDLE) {
    vkFreeMemory(device, memory, nullptr);
    memory = VK_NULL_HANDLE;
  }
}

bool AllocateImageMemory(VkDevice device, VkPhysicalDevice physicalDevice,
                         VkImage image, VkMemoryPropertyFlags props,
                         VkDeviceMemory& memory) {
  memory = VK_NULL_HANDLE;

  VkMemoryRequirements req;
  vkGetImageMemoryRequirements(device, image, &req);
  const uint32_t typeIndex =
      FindMemoryType(physicalDevice, req.memoryTypeBits, props);
  if (typeIndex == kNoMemoryType)
    return false;

  VkMemoryAllocateInfo allocInfo{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
  allocInfo.allocationSize = req.size;
  allocInfo.memoryTypeIndex = typeIndex;
  if (vkAllocateMemory(device, &allocInfo, nullptr, &memory) != VK_SUCCESS) {
    LOG_ERROR("Vulkan: image vkAllocateMemory failed for {} bytes (this "
              "process has made {} device allocations; the limit is a device "
              "property)",
              req.size, g_deviceAllocations.load());
    gpudiag::LogMemory("Vulkan: image allocation failed");
    memory = VK_NULL_HANDLE;
    return false;
  }

  g_deviceAllocations.fetch_add(1, std::memory_order_relaxed);

  vkBindImageMemory(device, image, memory, 0);
  return true;
}

uint64_t TotalDeviceAllocations() {
  return g_deviceAllocations.load(std::memory_order_relaxed);
}

VkCommandBuffer BeginSingleTimeCommands(VkDevice device, VkCommandPool pool) {
  VkCommandBufferAllocateInfo alloc{
      VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO};
  alloc.commandPool = pool;
  alloc.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
  alloc.commandBufferCount = 1;

  VkCommandBuffer cb = VK_NULL_HANDLE;
  if (vkAllocateCommandBuffers(device, &alloc, &cb) != VK_SUCCESS) {
    LOG_ERROR("Vulkan: vkAllocateCommandBuffers failed");
    return VK_NULL_HANDLE;
  }

  VkCommandBufferBeginInfo begin{VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};
  begin.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
  vkBeginCommandBuffer(cb, &begin);
  return cb;
}

namespace {
std::atomic<bool> g_deviceLost{false};
} // namespace

VkResult NoteResult(VkResult result) {
  if (result == VK_ERROR_DEVICE_LOST && !g_deviceLost.exchange(true))
    LOG_ERROR("Vulkan: VK_ERROR_DEVICE_LOST in a one-shot submit");
  return result;
}

namespace {
PFN_vkSetDebugUtilsObjectNameEXT g_setName = nullptr;
PFN_vkCmdBeginDebugUtilsLabelEXT g_beginLabel = nullptr;
PFN_vkCmdEndDebugUtilsLabelEXT g_endLabel = nullptr;
} // namespace

void LoadDebugUtils(VkInstance instance) {
  if (instance == VK_NULL_HANDLE) {
    g_setName = nullptr;
    g_beginLabel = nullptr;
    g_endLabel = nullptr;
    return;
  }
  g_setName = reinterpret_cast<PFN_vkSetDebugUtilsObjectNameEXT>(
      vkGetInstanceProcAddr(instance, "vkSetDebugUtilsObjectNameEXT"));
  g_beginLabel = reinterpret_cast<PFN_vkCmdBeginDebugUtilsLabelEXT>(
      vkGetInstanceProcAddr(instance, "vkCmdBeginDebugUtilsLabelEXT"));
  g_endLabel = reinterpret_cast<PFN_vkCmdEndDebugUtilsLabelEXT>(
      vkGetInstanceProcAddr(instance, "vkCmdEndDebugUtilsLabelEXT"));
  // Both halves of a label or neither: a begin with no end is invalid.
  if (g_beginLabel == nullptr || g_endLabel == nullptr)
    g_beginLabel = nullptr, g_endLabel = nullptr;
}

bool DebugUtilsOn() { return g_setName != nullptr; }

void SetObjectName(VkDevice device, VkObjectType type, uint64_t handle,
                   const char* name) {
  if (g_setName == nullptr || device == VK_NULL_HANDLE || handle == 0)
    return;
  VkDebugUtilsObjectNameInfoEXT info{
      VK_STRUCTURE_TYPE_DEBUG_UTILS_OBJECT_NAME_INFO_EXT};
  info.objectType = type;
  info.objectHandle = handle;
  info.pObjectName = name;
  (void)g_setName(device, &info);
}

CmdLabel::CmdLabel(VkCommandBuffer cb, const char* name) {
  if (g_beginLabel == nullptr || cb == VK_NULL_HANDLE)
    return;
  VkDebugUtilsLabelEXT label{VK_STRUCTURE_TYPE_DEBUG_UTILS_LABEL_EXT};
  label.pLabelName = name;
  g_beginLabel(cb, &label);
  m_cb = cb;
}

void CmdLabel::End() {
  if (m_cb != VK_NULL_HANDLE && g_endLabel != nullptr)
    g_endLabel(m_cb);
  m_cb = VK_NULL_HANDLE;
}

bool DeviceLostSeen() { return g_deviceLost.load(); }
void ClearDeviceLost() { g_deviceLost.store(false); }

VkResult EndSingleTimeCommands(VkDevice device, VkCommandPool pool,
                               VkQueue queue, VkCommandBuffer cb) {
  if (cb == VK_NULL_HANDLE)
    return VK_ERROR_INITIALIZATION_FAILED;
  vkEndCommandBuffer(cb);

  VkSubmitInfo submit{VK_STRUCTURE_TYPE_SUBMIT_INFO};
  submit.commandBufferCount = 1;
  submit.pCommandBuffers = &cb;
  VkResult result =
      NoteResult(vkQueueSubmit(queue, 1, &submit, VK_NULL_HANDLE));
  if (result == VK_SUCCESS)
    result = NoteResult(vkQueueWaitIdle(queue));

  vkFreeCommandBuffers(device, pool, 1, &cb);
  return result;
}

bool CopyBuffer(VkDevice device, VkCommandPool pool, VkQueue queue,
                VkBuffer src, VkBuffer dst, VkDeviceSize size) {
  VkCommandBuffer cb = BeginSingleTimeCommands(device, pool);
  if (cb == VK_NULL_HANDLE)
    return false;
  VkBufferCopy region{};
  region.size = size;
  vkCmdCopyBuffer(cb, src, dst, 1, &region);
  return EndSingleTimeCommands(device, pool, queue, cb) == VK_SUCCESS;
}

bool StagingArena::Take(VkDeviceSize size, StagingChunk& out) {
  size_t best = m_free.size();
  for (size_t i = 0; i < m_free.size(); i++)
    if (m_free[i].size >= size &&
        (best == m_free.size() || m_free[i].size < m_free[best].size))
      best = i;
  if (best == m_free.size())
    return false;
  out = m_free[best];
  out.used = 0;
  m_free.erase(m_free.begin() + static_cast<ptrdiff_t>(best));
  return true;
}

void StagingArena::Return(VkDevice device, std::vector<StagingChunk>& chunks) {
  for (StagingChunk& c : chunks)
    m_free.push_back(c);
  chunks.clear();
  // Over budget: the smallest go first, since the big ones are what a big
  // batch is slow to allocate.
  std::sort(m_free.begin(), m_free.end(),
            [](const StagingChunk& a, const StagingChunk& b) {
              return a.size > b.size;
            });
  VkDeviceSize kept = 0;
  size_t keep = 0;
  while (keep < m_free.size() && kept + m_free[keep].size <= kBudget)
    kept += m_free[keep++].size;
  for (size_t i = keep; i < m_free.size(); i++) {
    void* mapped = m_free[i].mapped;
    DestroyBuffer(device, m_free[i].buffer, m_free[i].memory, &mapped);
  }
  m_free.resize(keep);
}

void StagingArena::Destroy(VkDevice device) {
  for (StagingChunk& c : m_free) {
    void* mapped = c.mapped;
    DestroyBuffer(device, c.buffer, c.memory, &mapped);
  }
  m_free.clear();
}

VkDeviceSize StagingArena::KeptBytes() const {
  VkDeviceSize bytes = 0;
  for (const StagingChunk& c : m_free)
    bytes += c.size;
  return bytes;
}

StagingBatch::StagingBatch(VkDevice device, VkPhysicalDevice physicalDevice,
                           VkCommandPool pool, VkQueue queue,
                           StagingArena* arena)
    : m_device(device), m_physicalDevice(physicalDevice), m_pool(pool),
      m_queue(queue), m_arena(arena) {}

StagingBatch::~StagingBatch() { Flush(); }

bool StagingBatch::Stage(VkDeviceSize size, const void* src, VkBuffer& buffer,
                         VkDeviceSize& offset) {
  // 16: a safe alignment for a copy source on every device, and it keeps
  // each upload's bytes on their own cache lines.
  constexpr VkDeviceSize kAlign = 16;
  Chunk* chunk = m_chunks.empty() ? nullptr : &m_chunks.back();
  if (chunk != nullptr) {
    const VkDeviceSize at = (chunk->used + kAlign - 1) & ~(kAlign - 1);
    if (at + size > chunk->size)
      chunk = nullptr;
  }
  if (chunk == nullptr) {
    Chunk fresh;
    fresh.size = std::max(size, std::max(m_nextChunk, kMinChunk));
    m_nextChunk = std::min(fresh.size * 2, kMaxChunk);
    // A kept chunk first: any that holds this upload will do.
    if (m_arena == nullptr || !m_arena->Take(size, fresh)) {
      if (!CreateBuffer(m_device, m_physicalDevice, fresh.size,
                        VK_BUFFER_USAGE_TRANSFER_SRC_BIT,
                        VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT |
                            VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
                        fresh.buffer, fresh.memory))
        return false;
      if (vkMapMemory(m_device, fresh.memory, 0, fresh.size, 0,
                      &fresh.mapped) != VK_SUCCESS) {
        DestroyBuffer(m_device, fresh.buffer, fresh.memory);
        return false;
      }
    }
    m_chunks.push_back(fresh);
    chunk = &m_chunks.back();
  }
  offset = (chunk->used + kAlign - 1) & ~(kAlign - 1);
  memcpy(static_cast<char*>(chunk->mapped) + offset, src,
         static_cast<size_t>(size));
  chunk->used = offset + size;
  buffer = chunk->buffer;
  return true;
}

bool StagingBatch::Upload(VkDeviceSize size, const void* src,
                          VkBufferUsageFlags usage, BufferPool& pool,
                          VkBuffer& outBuffer, PooledMemory& outMemory) {
  outBuffer = VK_NULL_HANDLE;
  outMemory = PooledMemory{};
  if (size == 0 || src == nullptr)
    return false;

  // One command buffer for the whole batch, opened lazily so a batch nothing
  // uploads into costs nothing.
  if (m_cb == VK_NULL_HANDLE) {
    m_cb = BeginSingleTimeCommands(m_device, m_pool);
    if (m_cb == VK_NULL_HANDLE) {
      m_failed = true;
      return false;
    }
  }

  VkBuffer staging = VK_NULL_HANDLE;
  VkDeviceSize stagingOffset = 0;
  if (!Stage(size, src, staging, stagingOffset)) {
    m_failed = true;
    return false;
  }

  if (!pool.CreateBuffer(size, VK_BUFFER_USAGE_TRANSFER_DST_BIT | usage,
                         VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT, outBuffer,
                         outMemory)) {
    m_failed = true;
    return false;
  }

  VkBufferCopy region{};
  region.srcOffset = stagingOffset;
  region.size = size;
  vkCmdCopyBuffer(m_cb, staging, outBuffer, 1, &region);
  // The arena is held until Flush: the copy has not executed yet, so freeing
  // its source now would be a use-after-free on the GPU.
  m_pending++;
  return true;
}

bool StagingBatch::Flush() {
  bool ok = !m_failed;
  if (m_cb != VK_NULL_HANDLE) {
    // ONE submit + ONE wait for everything recorded since construction.
    ok = ok &&
         EndSingleTimeCommands(m_device, m_pool, m_queue, m_cb) == VK_SUCCESS;
    m_cb = VK_NULL_HANDLE;
  }
  // Waited for (or never submitted), so no copy still reads them: kept for
  // the next batch when there is an arena. Not after a failed submit or
  // wait -- the device may be lost, and what it held is not reused.
  if (m_arena != nullptr && ok)
    m_arena->Return(m_device, m_chunks);
  for (Chunk& c : m_chunks) {
    void* mapped = c.mapped;
    DestroyBuffer(m_device, c.buffer, c.memory, &mapped);
  }
  m_chunks.clear();
  m_nextChunk = 0;
  m_pending = 0;
  m_failed = false;
  return ok;
}

// ---------------------------------------------------------------- BufferPool

void BufferPool::Init(VkDevice device, VkPhysicalDevice physicalDevice,
                      VkDeviceSize blockSize) {
  Destroy();
  m_device = device;
  m_physicalDevice = physicalDevice;
  m_blockSize = blockSize;
}

bool BufferPool::Carve(Block& block, VkDeviceSize size, VkDeviceSize alignment,
                       VkDeviceSize& offset) {
  for (size_t i = 0; i < block.free.size(); i++) {
    const auto [start, length] = block.free[i];
    const VkDeviceSize at = (start + alignment - 1) / alignment * alignment;
    if (at + size > start + length)
      continue;
    // Split the range: what is left before the aligned start, and after.
    const VkDeviceSize before = at - start;
    const VkDeviceSize after = start + length - (at + size);
    block.free.erase(block.free.begin() + static_cast<ptrdiff_t>(i));
    if (after > 0)
      block.free.insert(block.free.begin() + static_cast<ptrdiff_t>(i),
                        {at + size, after});
    if (before > 0)
      block.free.insert(block.free.begin() + static_cast<ptrdiff_t>(i),
                        {start, before});
    offset = at;
    return true;
  }
  return false;
}

void BufferPool::Release(Block& block, VkDeviceSize offset, VkDeviceSize size) {
  // Kept sorted by offset; merged with the neighbours it touches.
  auto it = std::lower_bound(
      block.free.begin(), block.free.end(), offset,
      [](const auto& range, VkDeviceSize o) { return range.first < o; });
  it = block.free.insert(it, {offset, size});
  if (std::next(it) != block.free.end() &&
      it->first + it->second == std::next(it)->first) {
    it->second += std::next(it)->second;
    block.free.erase(std::next(it));
  }
  if (it != block.free.begin() &&
      std::prev(it)->first + std::prev(it)->second == it->first) {
    std::prev(it)->second += it->second;
    block.free.erase(it);
  }
}

uint32_t BufferPool::NewBlock(VkDeviceSize size, uint32_t typeIndex,
                              bool hostVisible) {
  Block block;
  block.size = size;
  block.typeIndex = typeIndex;
  VkMemoryAllocateInfo info{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
  info.allocationSize = size;
  info.memoryTypeIndex = typeIndex;
  if (vkAllocateMemory(m_device, &info, nullptr, &block.memory) != VK_SUCCESS) {
    LOG_ERROR("Vulkan: a {} byte buffer block could not be allocated (this "
              "process has made {} device allocations)",
              size, g_deviceAllocations.load());
    gpudiag::LogMemory("Vulkan: buffer block allocation failed");
    return UINT32_MAX;
  }
  g_deviceAllocations.fetch_add(1, std::memory_order_relaxed);
  NameObject(m_device, block.memory,
             hostVisible ? "buffer pool block (host-visible)"
                         : "buffer pool block (device-local)");
  if (hostVisible && vkMapMemory(m_device, block.memory, 0, VK_WHOLE_SIZE, 0,
                                 &block.mapped) != VK_SUCCESS) {
    vkFreeMemory(m_device, block.memory, nullptr);
    return UINT32_MAX;
  }
  block.free.push_back({0, size});
  for (uint32_t i = 0; i < m_blocks.size(); i++)
    if (m_blocks[i].memory == VK_NULL_HANDLE) {
      m_blocks[i] = std::move(block);
      return i;
    }
  m_blocks.push_back(std::move(block));
  return static_cast<uint32_t>(m_blocks.size() - 1);
}

void BufferPool::FreeBlock(Block& block) {
  if (block.memory == VK_NULL_HANDLE)
    return;
  if (block.mapped != nullptr)
    vkUnmapMemory(m_device, block.memory);
  vkFreeMemory(m_device, block.memory, nullptr);
  block = Block{};
}

bool BufferPool::CreateBuffer(VkDeviceSize size, VkBufferUsageFlags usage,
                              VkMemoryPropertyFlags props, VkBuffer& buffer,
                              PooledMemory& memory) {
  buffer = VK_NULL_HANDLE;
  memory = PooledMemory{};
  if (m_device == VK_NULL_HANDLE || size == 0 ||
      (usage & VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT) != 0)
    return false;

  VkBufferCreateInfo bufferInfo{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO};
  bufferInfo.size = size;
  bufferInfo.usage = usage;
  bufferInfo.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
  if (vkCreateBuffer(m_device, &bufferInfo, nullptr, &buffer) != VK_SUCCESS) {
    LOG_ERROR("Vulkan: vkCreateBuffer failed for {} bytes", size);
    buffer = VK_NULL_HANDLE;
    return false;
  }
  VkMemoryRequirements req;
  vkGetBufferMemoryRequirements(m_device, buffer, &req);
  const uint32_t typeIndex =
      FindMemoryType(m_physicalDevice, req.memoryTypeBits, props);
  if (typeIndex == kNoMemoryType) {
    vkDestroyBuffer(m_device, buffer, nullptr);
    buffer = VK_NULL_HANDLE;
    return false;
  }
  const bool hostVisible = (props & VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT) != 0;
  const VkDeviceSize alignment = std::max<VkDeviceSize>(req.alignment, 16);

  uint32_t index = UINT32_MAX;
  VkDeviceSize offset = 0;
  if (req.size <= m_blockSize / 4) {
    for (uint32_t i = 0; i < m_blocks.size() && index == UINT32_MAX; i++) {
      Block& b = m_blocks[i];
      if (b.memory != VK_NULL_HANDLE && b.typeIndex == typeIndex &&
          b.size == m_blockSize && (b.mapped != nullptr) == hostVisible &&
          Carve(b, req.size, alignment, offset))
        index = i;
    }
    if (index == UINT32_MAX) {
      index = NewBlock(m_blockSize, typeIndex, hostVisible);
      if (index != UINT32_MAX &&
          !Carve(m_blocks[index], req.size, alignment, offset)) {
        FreeBlock(m_blocks[index]);
        index = UINT32_MAX;
      }
    }
  } else { // too big to share a block: one of its own
    index = NewBlock(req.size, typeIndex, hostVisible);
    if (index != UINT32_MAX)
      Carve(m_blocks[index], req.size, 1, offset);
  }
  if (index == UINT32_MAX) {
    vkDestroyBuffer(m_device, buffer, nullptr);
    buffer = VK_NULL_HANDLE;
    return false;
  }
  Block& block = m_blocks[index];
  if (vkBindBufferMemory(m_device, buffer, block.memory, offset) !=
      VK_SUCCESS) {
    Release(block, offset, req.size);
    if (block.live == 0)
      FreeBlock(block);
    vkDestroyBuffer(m_device, buffer, nullptr);
    buffer = VK_NULL_HANDLE;
    return false;
  }
  block.live++;
  memory.memory = block.memory;
  memory.offset = offset;
  memory.size = req.size;
  memory.block = index;
  memory.mapped = block.mapped != nullptr
                      ? static_cast<char*>(block.mapped) + offset
                      : nullptr;
  return true;
}

void BufferPool::DestroyBuffer(VkBuffer& buffer, PooledMemory& memory) {
  if (buffer != VK_NULL_HANDLE) {
    vkDestroyBuffer(m_device, buffer, nullptr);
    buffer = VK_NULL_HANDLE;
  }
  if (memory.block < m_blocks.size() &&
      m_blocks[memory.block].memory == memory.memory &&
      memory.memory != VK_NULL_HANDLE) {
    Block& block = m_blocks[memory.block];
    Release(block, memory.offset, memory.size);
    if (--block.live == 0)
      FreeBlock(block);
  }
  memory = PooledMemory{};
}

void BufferPool::Destroy() {
  if (m_device != VK_NULL_HANDLE)
    for (Block& b : m_blocks)
      FreeBlock(b);
  m_blocks.clear();
}

size_t BufferPool::BlockCount() const {
  size_t n = 0;
  for (const Block& b : m_blocks)
    n += b.memory != VK_NULL_HANDLE;
  return n;
}

size_t BufferPool::LiveRanges() const {
  size_t n = 0;
  for (const Block& b : m_blocks)
    n += b.live;
  return n;
}

std::vector<char> ReadFile(const std::string& path) {
  std::ifstream file(path, std::ios::ate | std::ios::binary);
  if (!file.is_open()) {
    LOG_ERROR("Vulkan: cannot open {}", path);
    return {};
  }
  const size_t size = static_cast<size_t>(file.tellg());
  std::vector<char> buffer(size);
  file.seekg(0);
  file.read(buffer.data(), static_cast<std::streamsize>(size));
  return buffer;
}

VkShaderModule CreateShaderModule(VkDevice device,
                                  const std::vector<char>& code) {
  if (code.empty()) {
    LOG_ERROR("Vulkan: refusing to create a shader module from empty SPIR-V");
    return VK_NULL_HANDLE;
  }
  VkShaderModuleCreateInfo ci{VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
  ci.codeSize = code.size();
  ci.pCode = reinterpret_cast<const uint32_t*>(code.data());

  VkShaderModule module = VK_NULL_HANDLE;
  if (vkCreateShaderModule(device, &ci, nullptr, &module) != VK_SUCCESS) {
    LOG_ERROR("Vulkan: vkCreateShaderModule failed ({} bytes)", code.size());
    return VK_NULL_HANDLE;
  }
  return module;
}

VkShaderModule LoadShaderModule(VkDevice device, const std::string& spvName) {
  const std::string path = (RuntimePaths::ShaderDir() / spvName).string();
  const std::vector<char> code = ReadFile(path);
  if (code.empty())
    return VK_NULL_HANDLE; // ReadFile already logged the path
  return CreateShaderModule(device, code);
}

} // namespace vkutil
