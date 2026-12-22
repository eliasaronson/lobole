// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include <vulkan/vulkan.h>

#include <cstdint>

#include <string>
#include <utility>
#include <vector>

// Vulkan boilerplate shared by every renderer.
//
// These existed as private members of each renderer class — FindMemoryType 11
// times, CreateBuffer 7, shader loading 11 — and the copies had drifted into
// three different answers for "what does FindMemoryType failure mean":
//
// - `throw std::runtime_error` in Mesh, Outline, RayTracing, Sketch, Field
//   and Underlay;
// - `return 0` in SSAO, Shadow and main.cpp;
// - `return UINT32_MAX` in IBLTextures and Screenshot.
//
// `return 0` is the dangerous one: memory type 0 is a VALID index, so those
// copies allocated from whatever heap happens to be first instead of failing —
// a HOST_VISIBLE request silently satisfied by DEVICE_LOCAL memory, and the
// vkMapMemory that follows fails (or the upload never lands) far from the
// cause. Only UINT32_MAX is a value vkAllocateMemory actually rejects.
//
// So: one contract, stated once. Nothing here throws. Every function reports
// failure in its return value, and every out-parameter is VK_NULL_HANDLE on
// every failure path — a caller that ignores the result still gets a null
// handle rather than an uninitialized one.
//
// The shape is deliberately free functions over explicit handles rather than a
// base class: the renderers already each store the device/queue/pool they need
// and share no other behavior, so inheritance would buy nothing and force
// every one of them to change shape at once. femgpu/ComputeContext.h is the
// same idea one level up (it owns its device); this is the borrowed-handle
// version for renderers that are handed one.
namespace vkutil {

// No memory type satisfies the request. Passing this to vkAllocateMemory is a
// clean failure; passing 0 is a silent wrong answer, which is why this exists.
inline constexpr uint32_t kNoMemoryType = UINT32_MAX;

// Index of a memory type matching `typeFilter` with ALL of `props`, or
// kNoMemoryType. Logs the failure — it means the device cannot serve the
// request at all, which is worth seeing even when the caller handles it.
uint32_t FindMemoryType(VkPhysicalDevice physicalDevice, uint32_t typeFilter,
                        VkMemoryPropertyFlags props);

// Create a buffer and bind fresh memory to it. `buffer` and `memory` are set
// to VK_NULL_HANDLE on every failure path, including the one where the buffer
// was created but its memory could not be allocated (the buffer is destroyed
// rather than leaked).
//
// A usage containing VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT automatically
// gets VK_MEMORY_ALLOCATE_DEVICE_ADDRESS_BIT on the allocation — required for
// the ray-tracing SBT and acceleration structures, and harmless otherwise.
bool CreateBuffer(VkDevice device, VkPhysicalDevice physicalDevice,
                  VkDeviceSize size, VkBufferUsageFlags usage,
                  VkMemoryPropertyFlags props, VkBuffer& buffer,
                  VkDeviceMemory& memory);

// A buffer for the GPU to copy INTO and the CPU to read: host-visible and,
// where the device has it, host-CACHED. Plain HOST_COHERENT memory is
// uncached on a discrete GPU, and reading it a byte at a time is two orders
// of magnitude slower than the copy that filled it. Read it through
// MapReadback, which invalidates the mapping for a non-coherent type.
bool CreateReadbackBuffer(VkDevice device, VkPhysicalDevice physicalDevice,
                          VkDeviceSize size, VkBuffer& buffer,
                          VkDeviceMemory& memory);
// Map a readback buffer's memory (whole) and make the GPU's writes visible.
// nullptr on failure. Unmap with vkUnmapMemory.
const void* MapReadback(VkDevice device, VkDeviceMemory memory);

// Destroy a buffer and free its memory, tolerating nulls, and null both
// handles so a double-destroy is a no-op rather than a use-after-free.
// `mapped`, when given, is unmapped first and cleared.
void DestroyBuffer(VkDevice device, VkBuffer& buffer, VkDeviceMemory& memory,
                   void** mapped = nullptr);

// Allocate and bind memory for an already-created image. `memory` is
// VK_NULL_HANDLE on failure.
bool AllocateImageMemory(VkDevice device, VkPhysicalDevice physicalDevice,
                         VkImage image, VkMemoryPropertyFlags props,
                         VkDeviceMemory& memory);

// How many device allocations this process has made, ever: every
// `vkAllocateMemory` below, a BufferPool's blocks included.
//
// There is no handle ceiling to watch for: `maxMemoryAllocationCount` has a
// Vulkan floor of 4096, and every device this project targets (NVIDIA RTX
// 4060, Intel Arc, llvmpipe) reports 4294967295; app/GpuOwners.cpp logs the
// limit beside the device name, so a port to one that reports the floor says
// so on the first line of its log. What made the count worth cutting was its
// COST: each allocation is a trip into the driver's kernel half, and the
// first projection of a 2009-placement car made 8376 of them, 20 s of system
// time on the main thread (docs/rendering/README.md#buffer-memory). Hence
// BufferPool.
//
// Monotonic on purpose. A live count would need every `vkFreeMemory` site to
// route through one place, and a counter that drifts is worse than none. The
// question it answers is "how many did that operation make" — a delta across
// the operation, which is also a work-volume signal independent of any limit.
[[nodiscard]] uint64_t TotalDeviceAllocations();

// A primary command buffer already in the recording state, for a one-shot
// upload or layout transition. VK_NULL_HANDLE if allocation failed.
VkCommandBuffer BeginSingleTimeCommands(VkDevice device, VkCommandPool pool);

// End, submit, WAIT FOR IDLE, and free. Pairs with BeginSingleTimeCommands;
// tolerates VK_NULL_HANDLE so the caller need not branch. Returns the
// submit's result, or the wait's when the submit succeeded (NoteResult has
// seen both).
VkResult EndSingleTimeCommands(VkDevice device, VkCommandPool pool,
                               VkQueue queue, VkCommandBuffer cb);

// Every one-shot submit and wait in the renderers passes its result through
// here, and VK_ERROR_DEVICE_LOST is remembered: the frame loop reads it
// (DeviceLostSeen), marks the device lost, and the next frame boundary
// rebuilds it in place (docs/rendering/README.md#rebuilding-the-device). They
// used to ignore the result, so a loss there passed in silence and the frame
// loop aborted later. Thread-safe. Returns `result`.
VkResult NoteResult(VkResult result);
[[nodiscard]] bool DeviceLostSeen();
// The loss is behind us: the device was rebuilt in place
// (docs/rendering/README.md#rebuilding-the-device), and a loss seen from now on
// is the new device's.
void ClearDeviceLost();

// Staging copy: begin, vkCmdCopyBuffer, end + wait. False if the command
// buffer could not be allocated.
bool CopyBuffer(VkDevice device, VkCommandPool pool, VkQueue queue,
                VkBuffer src, VkBuffer dst, VkDeviceSize size);

// A range of one of a BufferPool's blocks, bound to one buffer. The memory
// handle is the BLOCK's: never freed or mapped by the holder, only handed
// back through the pool that gave it.
struct PooledMemory {
  VkDeviceMemory memory = VK_NULL_HANDLE;
  VkDeviceSize offset = 0;
  VkDeviceSize size = 0;
  void* mapped = nullptr; // at `offset`, when the block is host-visible
  uint32_t block = UINT32_MAX;
};

// Buffer memory sub-allocated from large blocks, so a bulk upload makes a
// handful of `vkAllocateMemory` calls rather than one per buffer
// (docs/rendering/README.md#buffer-memory). Each buffer is still its own
// VkBuffer, bound at an offset in a block, so nothing that binds or copies
// one changes.
//
// One block list per memory type; host-visible blocks are mapped once, at
// creation, and a range's `mapped` points into that mapping. A request past
// a quarter of a block gets a block of its own. A block is freed when its
// last range is. Not thread-safe: a renderer's pool is used on the thread
// that owns the renderer.
//
// Every buffer must go back through DestroyBuffer before Destroy, which
// frees the blocks (a renderer's Shutdown, after its assets).
class BufferPool {
public:
  BufferPool() = default;
  // Calls nothing: by then the device may be gone. Destroy frees.
  ~BufferPool() = default;
  BufferPool(const BufferPool&) = delete;
  BufferPool& operator=(const BufferPool&) = delete;

  void Init(VkDevice device, VkPhysicalDevice physicalDevice,
            VkDeviceSize blockSize = kDefaultBlockSize);
  // As vkutil::CreateBuffer: false with both handles null on failure. A
  // usage taking a device address is refused (its blocks would need the
  // allocate flag; nothing pooled takes one).
  bool CreateBuffer(VkDeviceSize size, VkBufferUsageFlags usage,
                    VkMemoryPropertyFlags props, VkBuffer& buffer,
                    PooledMemory& memory);
  // Tolerates null handles; clears both.
  void DestroyBuffer(VkBuffer& buffer, PooledMemory& memory);
  // Frees every block. Safe to call twice.
  void Destroy();

  [[nodiscard]] size_t BlockCount() const;
  [[nodiscard]] size_t LiveRanges() const;

  static constexpr VkDeviceSize kDefaultBlockSize = 32ull << 20;

private:
  struct Block {
    VkDeviceMemory memory = VK_NULL_HANDLE;
    VkDeviceSize size = 0;
    uint32_t typeIndex = 0;
    void* mapped = nullptr;
    // Free ranges, offset -> size, coalesced.
    std::vector<std::pair<VkDeviceSize, VkDeviceSize>> free;
    size_t live = 0;
  };
  bool Carve(Block& block, VkDeviceSize size, VkDeviceSize alignment,
             VkDeviceSize& offset);
  void Release(Block& block, VkDeviceSize offset, VkDeviceSize size);
  uint32_t NewBlock(VkDeviceSize size, uint32_t typeIndex, bool hostVisible);
  void FreeBlock(Block& block);

  VkDevice m_device = VK_NULL_HANDLE;
  VkPhysicalDevice m_physicalDevice = VK_NULL_HANDLE;
  VkDeviceSize m_blockSize = kDefaultBlockSize;
  std::vector<Block> m_blocks; // a freed block's slot is reused
};

// A host-visible, persistently mapped staging buffer: what a StagingBatch
// copies its sources into.
struct StagingChunk {
  VkBuffer buffer = VK_NULL_HANDLE;
  VkDeviceMemory memory = VK_NULL_HANDLE;
  void* mapped = nullptr;
  VkDeviceSize size = 0;
  VkDeviceSize used = 0;
};

// Staging chunks kept from one batch to the next. A batch that allocated its
// own staging and freed it at the flush paid the driver for both on every
// batch: an open of the FS car lands its parts over ~60-90 frames, a batch
// each, and allocating, mapping and freeing their staging was most of the
// landing's main-thread time (docs/rendering/README.md#buffer-memory).
// Holds at most kBudget between batches; what is over it is freed, the
// smallest first. Main thread only, like the batches.
class StagingArena {
public:
  StagingArena() = default;
  StagingArena(const StagingArena&) = delete;
  StagingArena& operator=(const StagingArena&) = delete;

  // The smallest kept chunk of at least `size` bytes, emptied; false when
  // none is kept.
  bool Take(VkDeviceSize size, StagingChunk& out);
  // Chunks whose copies have EXECUTED (the batch waited for them).
  void Return(VkDevice device, std::vector<StagingChunk>& chunks);
  // Frees every kept chunk. Before the device goes; safe to call twice.
  void Destroy(VkDevice device);
  [[nodiscard]] VkDeviceSize KeptBytes() const;

  static constexpr VkDeviceSize kBudget = 64ull << 20;

private:
  std::vector<StagingChunk> m_free;
};

// Many device-local uploads behind ONE submit and ONE wait.
//
// The per-buffer form above (CopyBuffer -> EndSingleTimeCommands) drains the
// queue with vkQueueWaitIdle every time. That is fine for one asset and ruinous
// in bulk: a 299-part assembly builds 1196 buffers / 51 MB, so it paid 1196
// full queue drains — around 4 s of a 5.9 s resync. Batched, it is one.
//
// Usage: construct, Upload() each buffer, then Flush() (or let the destructor
// do it). Every Upload records into one command buffer and keeps its staging
// buffer alive until the flush, so the SOURCE data must stay valid only for
// the Upload call itself — it is memcpy'd into staging immediately.
//
// The destination handles are usable only after a successful Flush.
class StagingBatch {
public:
  // `arena`, when given, supplies the staging chunks and takes them back at
  // the flush; without one the batch allocates its own and frees them.
  StagingBatch(VkDevice device, VkPhysicalDevice physicalDevice,
               VkCommandPool pool, VkQueue queue,
               StagingArena* arena = nullptr);
  ~StagingBatch(); // flushes if the caller did not

  StagingBatch(const StagingBatch&) = delete;
  StagingBatch& operator=(const StagingBatch&) = delete;

  // Creates the device-local buffer in `pool`, copies `src` into the
  // batch's staging arena, and records the transfer. False (with both
  // out-handles null) if any allocation failed; the batch is then poisoned
  // and Flush() reports false too, so a caller may check only the final
  // Flush if it prefers.
  bool Upload(VkDeviceSize size, const void* src, VkBufferUsageFlags usage,
              BufferPool& pool, VkBuffer& outBuffer, PooledMemory& outMemory);

  // Submits everything recorded, waits, and frees the staging buffers. Safe to
  // call twice (the second is a no-op) and safe with nothing recorded.
  bool Flush();

  // How many uploads are pending — the number a naive path would have turned
  // into separate submits. For logging the win, not for control flow.
  [[nodiscard]] size_t Pending() const { return m_pending; }

private:
  VkDevice m_device = VK_NULL_HANDLE;
  VkPhysicalDevice m_physicalDevice = VK_NULL_HANDLE;
  VkCommandPool m_pool = VK_NULL_HANDLE;
  VkQueue m_queue = VK_NULL_HANDLE;
  VkCommandBuffer m_cb = VK_NULL_HANDLE;
  // The staging arena: host-visible chunks, mapped once, filled front to
  // back. The first is sized to the first upload (a one-shot batch of one
  // asset stays small) and each next one doubles, up to kMaxChunk, so a
  // bulk build of hundreds of megabytes stages through a dozen allocations
  // instead of one per buffer.
  using Chunk = StagingChunk;
  static constexpr VkDeviceSize kMinChunk = 256ull << 10;
  static constexpr VkDeviceSize kMaxChunk = 32ull << 20;
  bool Stage(VkDeviceSize size, const void* src, VkBuffer& buffer,
             VkDeviceSize& offset);
  std::vector<Chunk> m_chunks;
  StagingArena* m_arena = nullptr;
  VkDeviceSize m_nextChunk = 0;
  size_t m_pending = 0;
  bool m_failed = false;
};

// ---- Names and labels (VK_EXT_debug_utils) --------------------------------
//
// What the validation layer's messages and a RenderDoc capture call our
// objects and passes (docs/rendering/gpu-debugging.md#names-and-labels).
// The entry points come from the instance (LoadDebugUtils, at its creation;
// VK_NULL_HANDLE clears them when it goes). Without VK_EXT_debug_utils every
// call below is one branch on a null pointer and does nothing; with it, a
// name is one driver call at creation and a label two per pass, which the
// measurements in that section put out of sight of a frame's time.
void LoadDebugUtils(VkInstance instance);
[[nodiscard]] bool DebugUtilsOn();
void SetObjectName(VkDevice device, VkObjectType type, uint64_t handle,
                   const char* name);

inline void NameObject(VkDevice d, VkBuffer h, const char* n) {
  SetObjectName(d, VK_OBJECT_TYPE_BUFFER, (uint64_t)h, n);
}
inline void NameObject(VkDevice d, VkImage h, const char* n) {
  SetObjectName(d, VK_OBJECT_TYPE_IMAGE, (uint64_t)h, n);
}
inline void NameObject(VkDevice d, VkImageView h, const char* n) {
  SetObjectName(d, VK_OBJECT_TYPE_IMAGE_VIEW, (uint64_t)h, n);
}
inline void NameObject(VkDevice d, VkDeviceMemory h, const char* n) {
  SetObjectName(d, VK_OBJECT_TYPE_DEVICE_MEMORY, (uint64_t)h, n);
}
inline void NameObject(VkDevice d, VkPipeline h, const char* n) {
  SetObjectName(d, VK_OBJECT_TYPE_PIPELINE, (uint64_t)h, n);
}
inline void NameObject(VkDevice d, VkRenderPass h, const char* n) {
  SetObjectName(d, VK_OBJECT_TYPE_RENDER_PASS, (uint64_t)h, n);
}
inline void NameObject(VkDevice d, VkFramebuffer h, const char* n) {
  SetObjectName(d, VK_OBJECT_TYPE_FRAMEBUFFER, (uint64_t)h, n);
}
inline void NameObject(VkDevice d, VkQueue h, const char* n) {
  SetObjectName(d, VK_OBJECT_TYPE_QUEUE, (uint64_t)h, n);
}
inline void NameObject(VkDevice d, VkAccelerationStructureKHR h,
                       const char* n) {
  SetObjectName(d, VK_OBJECT_TYPE_ACCELERATION_STRUCTURE_KHR, (uint64_t)h, n);
}

// A labelled span of a command buffer, from construction to destruction:
// what a capture's event list and a validation message's "in region" name.
class CmdLabel {
public:
  CmdLabel(VkCommandBuffer cb, const char* name);
  ~CmdLabel() { End(); }
  // For a buffer that is ended before the label's scope is.
  void End();
  CmdLabel(const CmdLabel&) = delete;
  CmdLabel& operator=(const CmdLabel&) = delete;

private:
  VkCommandBuffer m_cb = VK_NULL_HANDLE; // null: nothing was begun
};

// Whole-file read for SPIR-V. Empty on failure (logged) — callers check
// `.empty()` rather than catching.
std::vector<char> ReadFile(const std::string& path);

// VK_NULL_HANDLE on failure (logged). Empty `code` is a failure, not a
// zero-size module.
VkShaderModule CreateShaderModule(VkDevice device,
                                  const std::vector<char>& code);

// ReadFile + CreateShaderModule against RuntimePaths::ShaderDir(), which is
// how every renderer resolves its own shaders. `spvName` is a bare filename,
// e.g. "sketch_vert.spv". VK_NULL_HANDLE on failure (logged).
VkShaderModule LoadShaderModule(VkDevice device, const std::string& spvName);

} // namespace vkutil
