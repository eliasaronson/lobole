// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "render/FramesInFlight.h"
#include "render/MeshRenderer.h" // Vertex3D
#include "render/SceneRenderer.h"

#include <glm/glm.hpp>
#include <memory>
#include <vulkan/vulkan.h>

#include <string>
#include <vector>

// A vertex for the screen-space-expanded primitive pipeline: thick
// anti-aliased lines and constant-size point dots. Each triangle vertex sits on
// `posThis`; the vertex shader offsets it in screen space by `corner` scaled to
// `params.x` pixels (a line offsets along the screen normal of posThis→posOther
// by corner.x; a dot offsets to a square corner). `params.y` is the shape
// (0 = line, 1 = dot); the fragment shader SDF-feathers the edge for AA.
struct PrimVertex {
  glm::vec3 posThis;
  glm::vec3 posOther;
  glm::vec2 corner;
  glm::vec2 params; // x = half-width/radius in px, y = shape (0 line, 1 dot)
  glm::vec4 color;
};

// Draws sketch geometry over the 3D scene: static sketch entity lines,
// a per-frame rubber-band overlay, and translucent plane quads. Uses two
// pipelines (LINE_LIST for lines, TRIANGLE_LIST for quads) sharing one
// view/proj UBO; per-draw opacity rides in a push constant. Vertex data is
// uploaded into per-frame host-visible buffers each frame, so updates never
// race a frame already in flight.
class SketchRenderer : public SceneRenderer {
public:
  SketchRenderer() = default;
  ~SketchRenderer() { Shutdown(); }

  bool Initialize(VkDevice device, VkPhysicalDevice physicalDevice,
                  VkRenderPass renderPass, VkQueue graphicsQueue,
                  uint32_t queueFamily, VkCommandPool commandPool,
                  VkSampleCountFlagBits samples = VK_SAMPLE_COUNT_1_BIT);
  void Shutdown() override;

  // Sketch entity lines (line list: pairs of endpoints). Replaced on
  // document change.
  void SetStaticLines(std::vector<LineVertex3D> lines) {
    m_staticLines = std::move(lines);
  }
  // Rubber-band preview, replaced every frame while drawing.
  void SetOverlayLines(std::vector<LineVertex3D> lines) {
    m_overlayLines = std::move(lines);
  }
  // The sketch grid: line pairs in consecutive batches, each blended at its
  // own alpha (a level of the grid fades as its lines crowd on screen).
  struct LineBatch {
    uint32_t count = 0; // vertices
    float alpha = 1.0f;
  };
  void SetGridLines(std::vector<LineVertex3D> lines,
                    std::vector<LineBatch> batches) {
    m_gridLines = std::move(lines);
    m_gridBatches = std::move(batches);
  }
  [[nodiscard]] const std::vector<LineBatch>& GridBatches() const {
    return m_gridBatches;
  }
  // On-top gizmo handles (A2.5), drawn last with depth test off so they stay
  // visible/grabbable through geometry.
  void SetGizmoLines(std::vector<LineVertex3D> lines) {
    m_gizmoLines = std::move(lines);
  }
  // Translucent default-plane quads (triangle list).
  void SetQuads(std::vector<LineVertex3D> quads) { m_quads = std::move(quads); }
  // Screen-space-expanded primitives (thick lines + point dots), replaced on
  // document/selection change.
  void SetPrimitives(std::vector<PrimVertex> prims) {
    m_primitives = std::move(prims);
  }
  // What the last SetPrimitives handed over, for a test to read: whether a
  // contributor's lines actually REACHED the renderer is a different question
  // from whether the contributor produces any, and the CAM backplot answered
  // the second while failing the first (a `state.document` gate on a tab
  // that has none).
  [[nodiscard]] size_t PrimitiveCount() const { return m_primitives.size(); }
  // The same primitives for a LARGE list that rarely changes -- the CAM
  // backplot, hundreds of thousands of vertices. Shared rather than moved in,
  // and uploaded into a frame's buffer only when `version` differs from what
  // that buffer last held: an idle frame copies nothing. Handed over through
  // SetPrimitives it cost 93% of an idle frame on the rolling pin, two 38 MB
  // copies per frame (docs/cam/gui.md#what-the-viewport-draws). A rebuilt list
  // is a NEW list and version; the one the renderer holds is not touched.
  //
  // `changed` is for a list that is the SAME list as last time with only a
  // range of it rewritten -- a played path recoloured where the cursor
  // crossed (docs/cam/gui.md#what-the-viewport-draws). Each frame buffer then
  // copies the ranges changed since it was last filled, not the whole list: a
  // playing frame on a 500,000-line program copied 168 MB twice. Only the
  // owner of the list rewrites it, and only on the main thread between
  // frames, which is when Render reads it.
  // `changedLo..changedHi` is [lo, hi) in vertices; empty means no range.
  void SetCachedPrimitives(std::shared_ptr<const std::vector<PrimVertex>> prims,
                           uint64_t version, size_t changedLo = 0,
                           size_t changedHi = 0);
  [[nodiscard]] size_t CachedPrimitiveCount() const {
    return m_cachedPrims ? m_cachedPrims->size() : 0;
  }
  [[nodiscard]] const std::vector<PrimVertex>* CachedPrimitives() const {
    return m_cachedPrims.get();
  }
  // How many times the cached list has been copied into a frame buffer, for a
  // test to see an idle frame copy nothing.
  [[nodiscard]] size_t CachedUploads() const { return m_cachedUploads; }
  // ...and how many bytes those copies moved, for a test to see a playing
  // frame copy what the cursor changed rather than the whole path.
  [[nodiscard]] size_t CachedBytesUploaded() const { return m_cachedBytes; }
  // The same thick primitives with DEPTH TEST OFF, for annotations that
  // describe the solid rather than living on it. A measurement is the case
  // this exists for: a plate's thickness or a bore-to-wall distance runs
  // THROUGH material, so a depth-tested dimension is drawn inside the solid
  // and invisible — the number is real and the picture is missing.
  void SetOverlayPrimitives(std::vector<PrimVertex> prims) {
    m_overlayPrims = std::move(prims);
  }

  // Lines are widened in screen space against `view`'s rectangle.
  void Render(VkCommandBuffer commandBuffer, uint32_t currentFrame,
              const SceneView& view) override;
  void HashContent(render::FrameKey& key) const override;
  bool IsInitialized() const { return m_initialized; }

private:
  // One slot per swapchain image (render/FramesInFlight.h): with two, a
  // three-image swapchain rewrote a buffer the GPU was still reading.
  static constexpr int kFramesInFlight =
      static_cast<int>(render::kMaxFramesInFlight);

  struct DynamicBuffer {
    VkBuffer buffer = VK_NULL_HANDLE;
    VkDeviceMemory memory = VK_NULL_HANDLE;
    void* mapped = nullptr;
    VkDeviceSize capacity = 0;
  };

  struct Ubo {
    glm::mat4 view;
    glm::mat4 proj;
    glm::vec4 viewport; // xy = viewport size in pixels (for screen expansion)
  };

  bool CreatePipelines();
  bool CreateDescriptors();
  // Grows the buffer if needed and uploads verts; returns the vertex count.
  uint32_t Upload(DynamicBuffer& buf, const std::vector<LineVertex3D>& verts);
  // Raw-bytes variant shared by the LineVertex3D and PrimVertex upload paths.
  uint32_t UploadRaw(DynamicBuffer& buf, const void* data, VkDeviceSize bytes,
                     uint32_t count);
  void DestroyDynamic(DynamicBuffer& buf);
  void DrawBuffer(VkCommandBuffer cb, VkPipeline pipeline, DynamicBuffer& buf,
                  uint32_t count, float alpha, uint32_t first = 0);

  VkDevice m_device = VK_NULL_HANDLE;
  VkPhysicalDevice m_physicalDevice = VK_NULL_HANDLE;
  VkRenderPass m_renderPass = VK_NULL_HANDLE;
  VkSampleCountFlagBits m_msaaSamples = VK_SAMPLE_COUNT_1_BIT;
  VkQueue m_graphicsQueue = VK_NULL_HANDLE;
  uint32_t m_queueFamily = 0;
  VkCommandPool m_commandPool = VK_NULL_HANDLE;

  VkDescriptorSetLayout m_descriptorSetLayout = VK_NULL_HANDLE;
  VkPipelineLayout m_pipelineLayout = VK_NULL_HANDLE;
  VkPipeline m_linePipeline = VK_NULL_HANDLE;
  VkPipeline m_quadPipeline = VK_NULL_HANDLE;
  VkPipeline m_primPipeline = VK_NULL_HANDLE;
  VkPipeline m_gizmoPipeline = VK_NULL_HANDLE;     // depth-test off (A2.5)
  VkPipeline m_primOnTopPipeline = VK_NULL_HANDLE; // thick prims, no depth
  VkDescriptorPool m_descriptorPool = VK_NULL_HANDLE;

  DynamicBuffer m_uniformBuffers[kFramesInFlight];
  VkDescriptorSet m_descriptorSets[kFramesInFlight] = {};
  DynamicBuffer m_lineBuffers[kFramesInFlight];
  DynamicBuffer m_overlayBuffers[kFramesInFlight];
  DynamicBuffer m_gridBuffers[kFramesInFlight];
  DynamicBuffer m_gizmoBuffers[kFramesInFlight];
  DynamicBuffer m_quadBuffers[kFramesInFlight];
  DynamicBuffer m_primBuffers[kFramesInFlight];
  DynamicBuffer m_primOnTopBuffers[kFramesInFlight];
  DynamicBuffer m_cachedBuffers[kFramesInFlight];
  uint64_t m_cachedUploaded[kFramesInFlight] = {};
  // What each frame buffer still lacks of the current version: the union of
  // the ranges changed since it was filled, or everything.
  struct VertexRange {
    size_t lo, hi;
  };
  VertexRange m_cachedStale[kFramesInFlight] = {};
  bool m_cachedStaleAll[kFramesInFlight] = {};
  std::shared_ptr<const std::vector<PrimVertex>> m_cachedPrims;
  uint64_t m_cachedVersion = 0;
  size_t m_cachedSize = 0;
  size_t m_cachedUploads = 0;
  size_t m_cachedBytes = 0;

  std::vector<LineVertex3D> m_staticLines;
  std::vector<LineVertex3D> m_overlayLines;
  std::vector<LineVertex3D> m_gridLines;
  std::vector<LineBatch> m_gridBatches;
  std::vector<LineVertex3D> m_gizmoLines;
  std::vector<LineVertex3D> m_quads;
  std::vector<PrimVertex> m_primitives;
  std::vector<PrimVertex> m_overlayPrims;

  bool m_initialized = false;
};
