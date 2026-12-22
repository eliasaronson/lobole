// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "render/FramesInFlight.h"

#include "render/ClipPlanes.h"
#include "render/IdSlots.h"
#include "render/SceneRenderer.h"

#include "render/OutlineEdges.h"
#include "render/VulkanCommon.h" // vkutil::StagingBatch (asset upload batching)
#include <chrono>
#include <glm/glm.hpp>
#include <memory>
#include <vector>
#include <vulkan/vulkan.h>

// Forward declarations
struct Vertex3D;

enum class OutlineMode {
  NONE,
  EDGES,     // Sharp edge detection
  WIREFRAME, // Full wireframe
  SILHOUETTE // Silhouette outline only
};

struct OutlineSettings {
  OutlineMode mode = OutlineMode::EDGES;
  glm::vec4 outlineColor =
      glm::vec4(1.0f, 0.0f, 0.0f, 1.0f); // Bright red for testing
  glm::vec4 wireframeColor =
      glm::vec4(0.2f, 0.2f, 0.2f, 1.0f); // Subtle dark gray
  float outlineWidth = 5.0f;             // Larger for visibility
  // The pen a TRACED still draws its edges with, px at the still's size
  // (RendererSync's MakeStillDesc). The raster wireframe does not read it.
  float lineWidth = 1.5f;
  // The width the WIREFRAME pass rasterizes its lines at, in pixels of the
  // target it draws into: 1 in the viewport, k x the line weight in a quick
  // still drawn k times larger, so the average down is the line weight
  // (docs/rendering/still-render.md#lines-in-a-quick-still). Below 1 the
  // line is drawn 1 px wide at that fraction of its alpha -- the coverage a
  // thinner line would have had.
  float rasterLineWidth = 1.0f;
  bool enableDepthTest = true;
  bool enableBlending = true;
  // Wireframe silhouettes are recomputed once the camera has been still for
  // this long; while it moves, only the static feature/boundary edges draw.
  float silhouetteSettleMs = 120.0f;
  // Escape hatch: reclassify silhouettes on every camera change instead of
  // waiting for it to settle (costs CPU on large assemblies).
  bool liveSilhouettes = false;
};

class OutlineRenderer : public SceneRenderer {
public:
  OutlineRenderer();
  ~OutlineRenderer();

  // Initialization and cleanup
  bool Initialize(VkDevice device, VkPhysicalDevice physicalDevice,
                  VkRenderPass renderPass, VkQueue graphicsQueue,
                  uint32_t queueFamily, VkCommandPool commandPool,
                  VkSampleCountFlagBits samples = VK_SAMPLE_COUNT_1_BIT);
  void Shutdown() override;

  // Assets and instances, the split MeshRenderer already had: one
  // tessellation + its edge adjacency, drawn at many transforms. An assembly
  // of six identical brackets used to upload six copies of the same vertex
  // and index buffers and build the same adjacency six times — 3.2 ms per
  // instance, 394 ms of a 670 ms resync on a 98-instance dock.
  uint32_t CreateAsset(const std::vector<Vertex3D>& vertices,
                       const std::vector<uint32_t>& indices);
  // The same with the adjacency already built, off the main thread: the
  // assembly sync's tessellation job builds it beside the mesh
  // (docs/rendering/README.md#outline-adjacency-is-built-with-the-mesh).
  uint32_t CreateAsset(const std::vector<Vertex3D>& vertices,
                       const std::vector<uint32_t>& indices,
                       outline::EdgeAdjacency adjacency);
  uint32_t AddInstance(uint32_t assetId,
                       const glm::mat4& transform = glm::mat4(1.0f));
  // Keeps an asset alive with no instances on it, so its upload and its edge
  // adjacency survive a rebuild that removes every instance first. The same
  // sharing lesson as the comment above, one level up: sharing per part
  // WITHIN a sync was step one, sharing ACROSS syncs is step two.
  void RetainAsset(uint32_t assetId);
  void ReleaseAsset(uint32_t assetId);
  // What the asset holds: its buffers as the pool sized them and the edge
  // adjacency it classifies every view from. 0 for no such asset. The
  // tessellation cache's budget counts it
  // (docs/rendering/README.md#the-tessellation-cache).
  [[nodiscard]] size_t AssetBytes(uint32_t assetId) const;
  // Collect many CreateAsset uploads behind one submit+wait; see
  // MeshRenderer::BeginAssetBatch. Render() flushes an unpaired batch.
  void BeginAssetBatch();
  void EndAssetBatch();
  // Live counts, so a test can assert that instancing HAPPENED rather than
  // that the picture looks right: N occurrences of one part = N instances of
  // 1 asset.
  [[nodiscard]] size_t AssetCount() const;
  [[nodiscard]] size_t MeshCount() const;

  // Mesh management. AddMesh is the one-body-one-mesh form: an asset of its
  // own plus a single instance (the part tab, where nothing repeats).
  uint32_t AddMesh(const std::vector<Vertex3D>& vertices,
                   const std::vector<uint32_t>& indices);
  void UpdateMesh(uint32_t meshId, const std::vector<Vertex3D>& vertices,
                  const std::vector<uint32_t>& indices);
  void RemoveMesh(uint32_t meshId);
  // The shape a placement draws, 0 when there is no such placement.
  uint32_t AssetIdOf(uint32_t meshId) const;
  void SetMeshTransform(uint32_t meshId, const glm::mat4& transform);
  // Drawn or not, keeping its buffers: a part an assembly sequence's
  // playback has not put in yet (ui/SequencePlayback.h).
  void SetMeshVisible(uint32_t meshId, bool visible);

  // Rendering. Each Render also notes where `view` puts the camera: a
  // significant move since the last draw restarts the silhouette settle
  // clock. The section planes in `view.clips` cut the edges.
  void Render(VkCommandBuffer commandBuffer, uint32_t currentFrame,
              const SceneView& view) override;
  void HashContent(render::FrameKey& key) const override;
  // A capture (screenshot, quick render) is a picture of the camera at rest:
  // count the NEXT Render as settled, after it has noted its camera, so it
  // classifies silhouettes instead of drawing the static edges a moving
  // camera gets. The settle clock is wall time, and a capture that follows a
  // camera move by less than silhouetteSettleMs used to lose its silhouettes
  // -- invisible while every capture spent a second in readback first.
  void SettleSilhouettes() { m_settleNextRender = true; }

  // Settings
  void SetOutlineSettings(const OutlineSettings& settings) {
    m_settings = settings;
  }
  const OutlineSettings& GetOutlineSettings() const { return m_settings; }

  bool IsInitialized() const { return m_isInitialized; }
  // The widest line this device rasterizes (1 without the wideLines
  // feature, which app/GpuOwners.cpp enables wherever it is supported).
  [[nodiscard]] float MaxLineWidth() const { return m_maxLineWidth; }

private:
  // One slot per swapchain image, not per "frame in flight" — the caller
  // passes the image index. See render/FramesInFlight.h.
  static const int MAX_FRAMES_IN_FLIGHT = render::kMaxFramesInFlight;

  // The shared half: geometry on the GPU and the adjacency that classifies
  // its edges. Both are a property of the SHAPE, so every placement of the
  // same part reads one copy.
  struct OutlineAsset {
    // In m_bufferPool (docs/rendering/README.md#buffer-memory).
    VkBuffer vertexBuffer = VK_NULL_HANDLE;
    vkutil::PooledMemory vertexBufferMemory;
    VkBuffer indexBuffer = VK_NULL_HANDLE;
    vkutil::PooledMemory indexBufferMemory;
    uint32_t vertexCount = 0;
    uint32_t indexCount = 0;
    outline::EdgeAdjacency adjacency;
    int refCount = 0; // instances referring to it
  };

  struct OutlineMesh {
    uint32_t assetId = 0;
    glm::mat4 transform = glm::mat4(1.0f);
    bool visible = true;

    // Wireframe edge indices. CPU side: the asset's adjacency classified for
    // THIS instance's view direction, laid out [static feature/boundary
    // prefix | per-view silhouette suffix] — per instance, because the
    // camera sits somewhere different in each one's local space. GPU side:
    // one persistently mapped
    // host-visible buffer per frame in flight (a range of a mapped block of
    // m_bufferPool), allocated once at worst case
    // (MaxIndexCount) — updates are a memcpy into the slot whose fence the
    // frame loop already waited on, so no reallocation, no staging copy and
    // no mid-frame vkDeviceWaitIdle, and an in-flight frame can never see
    // its buffer freed under it.
    std::vector<uint32_t> edgeIndices;
    uint32_t staticIndexCount = 0;
    uint64_t edgeVersion = 1; // bumped whenever edgeIndices changes
    VkBuffer edgeIndexBuffers[MAX_FRAMES_IN_FLIGHT] = {};
    vkutil::PooledMemory edgeIndexBufferMemory[MAX_FRAMES_IN_FLIGHT] = {};
    void* edgeIndexMapped[MAX_FRAMES_IN_FLIGHT] = {};
    uint32_t uploadedIndexCount[MAX_FRAMES_IN_FLIGHT] = {};
    uint64_t uploadedVersion[MAX_FRAMES_IN_FLIGHT] = {};
  };

  struct OutlineUniformBufferObject {
    glm::mat4 model;
    glm::mat4 view;
    glm::mat4 proj;
    glm::vec4 viewPos;
    glm::vec4 outlineColor;
    float outlineWidth;
    float _padding[3];
  };

  struct WireframeUniformBufferObject {
    glm::mat4 model;
    glm::mat4 view;
    glm::mat4 proj;
    glm::vec4 viewPos;
    glm::vec4 wireframeColor;
    float lineWidth;
    float _padding[3];
    glm::vec4 clipPlanes[kMaxClipPlanes]; // section clips (world)
  };

  // Initialization helpers
  bool CreateOutlinePipeline();
  bool CreateWireframePipeline();
  bool CreateDescriptorSetLayout();
  bool CreateUniformBuffers();
  bool CreateDescriptorPool();
  bool CreateDescriptorSets();

  // Creates and maps this slot's edge index buffer the first time the slot is
  // used. Slots exist for capacity (kMaxFramesInFlight); a real swapchain
  // touches 2-3, and this is per MESH — so they are filled on demand.
  void EnsureEdgeBuffer(OutlineMesh& mesh, uint32_t slot);

  // Edge classification state (see OutlineEdges.h for the algorithm)
  void RefreshSilhouettes();
  void DropToStaticEdges();

  // Rendering helpers
  void NoteCamera(const glm::mat4& view);
  void UpdateUniformBuffers(uint32_t currentFrame, const SceneView& view);
  void RenderOutlines(VkCommandBuffer commandBuffer, uint32_t currentFrame,
                      const SceneView& view);
  void RenderWireframes(VkCommandBuffer commandBuffer, uint32_t currentFrame,
                        const SceneView& view);

  // Utility functions

  // Vulkan objects
  VkDevice m_device = VK_NULL_HANDLE;
  VkPhysicalDevice m_physicalDevice = VK_NULL_HANDLE;
  VkRenderPass m_renderPass = VK_NULL_HANDLE;
  VkSampleCountFlagBits m_msaaSamples = VK_SAMPLE_COUNT_1_BIT;
  VkQueue m_graphicsQueue = VK_NULL_HANDLE;
  uint32_t m_queueFamily = 0;
  VkCommandPool m_commandPool = VK_NULL_HANDLE;

  // Pipeline objects
  VkPipeline m_outlinePipeline = VK_NULL_HANDLE;
  VkPipeline m_wireframePipeline = VK_NULL_HANDLE;
  VkPipelineLayout m_outlinePipelineLayout = VK_NULL_HANDLE;
  VkPipelineLayout m_wireframePipelineLayout = VK_NULL_HANDLE;
  VkDescriptorSetLayout m_outlineDescriptorSetLayout = VK_NULL_HANDLE;
  VkDescriptorSetLayout m_wireframeDescriptorSetLayout = VK_NULL_HANDLE;

  // Descriptor objects
  VkDescriptorPool m_descriptorPool = VK_NULL_HANDLE;
  std::vector<VkDescriptorSet> m_outlineDescriptorSets;
  std::vector<VkDescriptorSet> m_wireframeDescriptorSets;

  // Uniform buffers
  std::vector<VkBuffer> m_outlineUniformBuffers;
  std::vector<VkDeviceMemory> m_outlineUniformBuffersMemory;
  std::vector<VkBuffer> m_wireframeUniformBuffers;
  std::vector<VkDeviceMemory> m_wireframeUniformBuffersMemory;

  // Mesh data
  render::IdSlots<OutlineMesh> m_meshes; // their holes squeezed out
  std::vector<std::unique_ptr<OutlineAsset>> m_assets;
  // Both counters start above every id an earlier renderer in this process
  // handed out (docs/rendering/README.md#rebuilding-the-device), so an id kept
  // across a device rebuild names nothing here: a lookup misses, a no-op.
  static uint32_t s_idFloor;
  // Asset ids are m_idBase + a 1-based slot in m_assets; mesh ids count up
  // from the same base (render/IdSlots.h).
  uint32_t m_idBase = 0;
  uint32_t m_nextAssetId = 1;
  size_t SlotOf(uint32_t id, size_t count) const;
  size_t AssetSlot(uint32_t id) const { return SlotOf(id, m_assets.size()); }
  OutlineMesh* MeshOf(uint32_t id) const {
    return id <= m_idBase ? nullptr : m_meshes.Find(id);
  }
  // Open only between BeginAssetBatch/EndAssetBatch (see MeshRenderer).
  std::unique_ptr<vkutil::StagingBatch> m_assetBatch;
  vkutil::StagingArena m_stagingArena; // as MeshRenderer's
  // Every asset's buffers and every instance's edge index buffers: a few
  // large blocks rather than an allocation each (2009 placements made 6027
  // mapped edge buffers). Freed in Shutdown, after everything in it.
  vkutil::BufferPool m_bufferPool;
  [[nodiscard]] OutlineAsset* AssetOf(const OutlineMesh& mesh);
  [[nodiscard]] const OutlineAsset* AssetOf(const OutlineMesh& mesh) const;
  uint32_t m_nextMeshId = 1;

  // The camera of the last draw: what a move is measured from, and where
  // the silhouettes are classified from.
  glm::mat4 m_lastView = glm::mat4(1.0f);
  glm::vec3 m_cameraPosition = glm::vec3(0.0f);
  bool m_settleNextRender = false; // SettleSilhouettes

  // Silhouette settle state: while the camera moves only static edges draw;
  // one classification pass runs after it has been still for the configured
  // delay (or immediately, with liveSilhouettes).
  std::chrono::steady_clock::time_point m_lastCameraMove{};
  bool m_silhouettesShown = false;
  bool m_silhouettesDirty = true;
  outline::SilhouetteScratch m_silhouetteScratch;

  // Settings
  OutlineSettings m_settings;

  // Line widths the device can draw (from its features and limits).
  bool m_wideLines = false;
  float m_minLineWidth = 1.0f, m_maxLineWidth = 1.0f;

  // State
  bool m_isInitialized = false;
  // True while the device is known idle because we just waited on it. A
  // resync removes every mesh in one go, and each removal used to wait for
  // the GPU by itself: 98 instances of an assembly meant 98 full device
  // stalls back to back. Nothing can be submitted between two removals — the
  // frame loop is the only submitter and it is not running — so ONE wait
  // covers the whole batch. Render() clears it, because a submitted frame
  // may reference the buffers again.
  bool m_deviceIdle = false;
  void WaitDeviceIdleOnce();
  // Bumped by every asset upload and free (see MeshRenderer::m_assetSerial).
  uint64_t m_assetSerial = 0;
};