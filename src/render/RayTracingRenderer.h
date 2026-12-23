// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "cad/CADMaterials.h" // FinishRow
#include "core/LightRig.h"
#include "render/ClipPlanes.h"

#include <glm/glm.hpp>
#include <memory>
#include <optional>
#include <unordered_map>
#include <vector>
#include <vulkan/vulkan.h>

// Forward declarations
struct Vertex3D;
class Mesh;

struct RTAccelerationStructure {
  VkAccelerationStructureKHR handle = VK_NULL_HANDLE;
  VkBuffer buffer = VK_NULL_HANDLE;
  VkDeviceMemory memory = VK_NULL_HANDLE;
  VkDeviceAddress deviceAddress = 0;
};

// Per-geometry behavior flags (must match closesthit.rchit).
enum RTGeometryFlags : uint32_t {
  // Shadow catcher: shows the environment darkened by shadow/AO instead of a
  // shaded surface — the ground plane under offline renders.
  RT_GEOM_SHADOW_CATCHER = 1u << 0,
  // The material comes per TRIANGLE from the geometry's triangle-material
  // buffer, not from materialIndex: a body whose faces carry their own
  // appearance (v164). Set by AddGeometry when it is handed one.
  RT_GEOM_PER_TRIANGLE_MATERIAL = 1u << 1,
};

// Which rays an instance is there for (the TLAS instance mask; kMaskAll and
// kMaskModel in still.glsl). The ground plane catches what the camera sees
// of the model's shadow and nothing else: it neither blocks nor returns light
// on its way between surfaces.
enum RTInstanceMask : uint32_t {
  RT_MASK_MODEL = 0x01u,
  RT_MASK_GROUND = 0x02u,
};

// A mesh: one tessellation's triangles and its BLAS, in object space. A mesh
// handed in with a key (the tessellation it was copied from) is KEPT across
// stills, so a still of a scene that only moved builds no BLAS at all; one
// without a key (a section cap, the ground, a body meshed for this still
// alone) lasts one scene (docs/rendering/still-render.md#building-the-scene).
// Its vertex, index and BLAS storage are ranges of the renderer's arenas
// (RTArena below), never buffers of its own.
struct RTMesh {
  // Keeps the key's address from being reused by another tessellation while
  // the mesh is cached under it. Null for a mesh of one scene.
  std::shared_ptr<const void> key;
  VkDeviceAddress vertexAddress = 0;
  VkDeviceAddress indexAddress = 0;
  uint32_t vertexCount = 0;
  uint32_t indexCount = 0;
  VkDeviceSize bytes = 0; // its data and BLAS ranges, for the garbage count
  // Its BLAS. Its `buffer` is an arena block's and its `memory` null: only
  // the handle is its own.
  RTAccelerationStructure blas;
  bool built = false;
  bool used = false; // placed in the scene being built
};

// A placement of a mesh in the scene: one TLAS instance and one
// GeometryInfo, with its own material and transform.
struct RTInstance {
  uint32_t mesh = 0;
  glm::mat4 transform{1.0f}; // object -> world
  uint32_t materialIndex = 0;
  uint32_t flags = 0; // RTGeometryFlags, forwarded to the closest-hit shader
  // One material index per triangle (RT_GEOM_PER_TRIANGLE_MATERIAL only).
  VkDeviceAddress triMaterialAddress = 0;
};

// Bump-allocated blocks, each ONE VkBuffer on ONE allocation, carved into
// ranges that are addressed (base address + offset), never bound. A scene of
// 3095 bodies made four allocations and one queue drain per body -- its
// vertex, index, BLAS and scratch buffers, and a submit to build each BLAS:
// 13 s of a 14 s still (docs/rendering/still-render.md#building-the-scene).
// Nothing is released singly: a scene's arenas are reset for the next one,
// the kept meshes' are freed whole once more of them is garbage than live.
struct RTArena {
  struct Block {
    VkBuffer buffer = VK_NULL_HANDLE;
    VkDeviceMemory memory = VK_NULL_HANDLE;
    VkDeviceAddress address = 0;
    void* mapped = nullptr; // host-visible blocks, mapped once
    VkDeviceSize size = 0;
    VkDeviceSize used = 0;
  };
  // Where a carved range is: its block, and its offset in that block.
  struct Range {
    size_t block = 0;
    VkDeviceSize offset = 0;
  };
  std::vector<Block> blocks;
};

struct RTMaterial {
  glm::vec3 baseColor;
  float metallic;
  glm::vec3 emissive;
  float roughness;
  glm::vec3 specular;
  float transmission;
  // Procedural surface pattern (matches the closest-hit `Material`):
  // x = CADMaterials::SurfacePattern, y = patternScale, z = patternContrast,
  // w = the pattern axis. std430: lands at offset 48.
  glm::vec4 procParams{0.0f};
  // x = glass's index of refraction (transmission > 0), y = a dielectric's
  // reflectance at normal incidence (MaterialProperties::reflectance); zw
  // unused. Offset 64.
  glm::vec4 optics{0.0f, 0.04f, 0.0f, 0.0f};
  // Brushing and clear coat (CADMaterials::RowOf). Offset 80, making the
  // struct 128 bytes: the SSBO upload is a blind memcpy of
  // sizeof(RTMaterial), mirrored by `Material` in closesthit.rchit and
  // section.rahit.
  CADMaterials::FinishRow finish;
};
static_assert(sizeof(RTMaterial) == 128,
              "RTMaterial must match the shaders' std430 Material");

// What stands behind a still where it sees no geometry, and what lights it
// (render_still `backdrop`, docs/rendering/still-render.md#backdrops).
// Studio and Environment are both lit by the studio HDRI; Sky is lit by the
// procedural sky it shows, and its key light is the sun. Declared opaque in
// ui/RendererSync.h, so the values are fixed and Studio is the zero.
enum class StillBackdrop : int { Studio = 0, Environment = 1, Sky = 2 };

// render_still's and the dialog's `bounces` (still-render.md#cost says what
// each costs).
inline constexpr int kDefaultStillBounces = 3;
inline constexpr int kMaxStillBounces = 16;

// Everything an offline still render needs from the app: output size, camera,
// and the shared IBL maps (same environment as the raster viewport, so both
// agree on lighting).
struct RTStillDesc {
  uint32_t width = 0;
  uint32_t height = 0;
  glm::mat4 view{1.0f};
  glm::mat4 proj{1.0f};
  glm::vec3 cameraPos{0.0f};
  VkImageView environment = VK_NULL_HANDLE; // full-res HDR (background)
  VkBuffer envTable = VK_NULL_HANDLE; // directions drawn from it (IBLTextures)
  VkImageView irradiance = VK_NULL_HANDLE;
  VkImageView prefilter = VK_NULL_HANDLE;
  VkImageView brdfLut = VK_NULL_HANDLE;
  VkSampler envSampler = VK_NULL_HANDLE;
  VkSampler lutSampler = VK_NULL_HANDLE;
  uint32_t prefilterMips = 1;
  // How far a ray may travel before it counts as a miss, and how far an
  // ambient-occlusion ray reaches. Both were literals in the shaders — 10000
  // and 2.0 — and both carry a UNIT: CAD works in millimetres, so nothing
  // more than 10 m from the camera existed to the ray tracer, and AO on a
  // 3 m dock reached 2 mm. MakeStillDesc derives them from the scene.
  float rayFar = 10000.0f;
  float aoRadius = 2.0f;
  // Studio: a neutral sweep behind the model instead of the HDRI photograph.
  // The HDRI still lights it and still fills its reflections — it just stops
  // being the background. Environment and Sky show the environment the maps
  // above were built from (the HDRI, or the procedural sky).
  StillBackdrop backdrop = StillBackdrop::Studio;
  // Where the lights stand and which way the environment faces — the
  // viewport's own rig for the same camera (core/LightRig.h), so a still is
  // lit the way the screen it came from is. MakeStillDesc fills it.
  conv::LightRig rig = conv::ModelLightRig();
  // The key light's intensity, as a multiple of conv::kKeyLight's. 1 in the
  // studio; a sky still's key is the sun, several times the sky's own light
  // (MakeStillDesc).
  float keyScale = 1.0f;
  // How many times light may bounce between opaque surfaces before it reaches
  // the camera (docs/rendering/still-render.md#light-between-surfaces). 0
  // traces none of it: the split-sum ambient under one AO ray.
  int bounces = kDefaultStillBounces;
  // debug_still_lighting: every direction shows this radiance, and the rig's
  // lights and the studio sweep are off.
  std::optional<float> uniformEnvironment;
  uint32_t seed = 0; // RNG seed; fixed seed -> deterministic image
  // Edges over the traced image, the way the viewport draws them. Without
  // them a row of butted boards renders as one continuous slab -- the single
  // biggest reason a still read as softer than the screen it came from.
  bool outlines = true;
  glm::vec3 outlineColor{0.2f, 0.2f, 0.2f};
  float outlineWidth = 1.5f; // pixels, at the still's own resolution
  // Section cuts, from ui::SectionPlanes -- the same array main.cpp hands
  // every raster renderer, so a still and the viewport cannot disagree about
  // what has been cut away. A ray tracer cannot discard in closest-hit, so
  // these are applied by an any-hit shader (section.rahit).
  ClipPlaneArray clipPlanes = NoClipPlanes();
};

class RayTracingRenderer {
public:
  RayTracingRenderer();
  ~RayTracingRenderer();

  // Initialization and cleanup
  bool Initialize(VkDevice device, VkPhysicalDevice physicalDevice,
                  VkQueue graphicsQueue, uint32_t queueFamily,
                  VkCommandPool commandPool);
  void Shutdown();

  // RT capability checking
  static bool IsRayTracingSupported(VkPhysicalDevice physicalDevice);
  bool IsInitialized() const { return m_isInitialized; }

  // The scene. A still builds one as BeginScene, then a mesh and an
  // instance per body (FindMesh first: a kept mesh needs no data), then
  // BuildAccelerationStructures. Kept meshes the scene did not place are
  // dropped there.
  void BeginScene();
  // The kept mesh with this key, marked as used by the scene; -1 if none.
  int64_t FindMesh(const void* key);
  // A mesh of `vertices` (object space). Kept under `key` when there is one,
  // for this scene only when not.
  uint32_t AddMesh(const std::vector<Vertex3D>& vertices,
                   const std::vector<uint32_t>& indices,
                   std::shared_ptr<const void> key = nullptr);
  uint32_t
  AddInstance(uint32_t mesh, const glm::mat4& transform, uint32_t materialIndex,
              uint32_t flags = 0,
              const std::vector<uint32_t>* triangleMaterials = nullptr);
  // A mesh of this scene alone placed where its vertices are.
  uint32_t
  AddGeometry(const std::vector<Vertex3D>& vertices,
              const std::vector<uint32_t>& indices, uint32_t materialIndex = 0,
              uint32_t flags = 0,
              const std::vector<uint32_t>* triangleMaterials = nullptr);
  // Drops every mesh, kept or not, and the TLAS (a device rebuild, exit).
  void ClearGeometry();
  void ClearMaterials() {
    m_materials.clear();
    m_nextMaterialId = 0;
  }
  size_t GeometryCount() const { return m_instances.size(); }
  // How many meshes are kept across stills, and how many BLAS the last
  // BuildAccelerationStructures built (the still's log line says both).
  size_t KeptMeshCount() const { return m_meshByKey.size(); }
  size_t LastBuiltBlasCount() const { return m_lastBuiltBlas; }
  bool HasTLAS() const { return m_topLevelAS.handle != VK_NULL_HANDLE; }

  // Material management
  uint32_t AddMaterial(const RTMaterial& material);
  void UpdateMaterial(uint32_t materialId, const RTMaterial& material);

  // Acceleration structure management
  bool BuildAccelerationStructures();

  // Rendering
  void Render(VkCommandBuffer commandBuffer, uint32_t currentFrame,
              const glm::mat4& view, const glm::mat4& projection,
              const glm::vec3& cameraPos);

  // ---- Offline still render (R4.3-R4.5) ----
  // On-demand path-traced still into an offscreen rgba32f image, accumulated
  // over N samples and read back to a PNG. Independent of the raster viewport.
  // Requires acceleration structures already built
  // (BuildAccelerationStructures).
  //   BeginStill  -> create the output image, UBO, per-body SSBOs, descriptor
  //                  set, and clear the accumulation buffer.
  //   RenderBatch -> dispatch `samplesInBatch` traces (one command buffer,
  //                  submit + wait); call repeatedly until firstSample reaches
  //                  the total. Cheap to batch for progress/cancel.
  //   ReadbackStill -> divide by totalSamples, tone::ToDisplay
  //                  (render/ToneCurve.h, the viewport's curve), write PNG;
  //                  with a `linearPath`, the mean itself beside it: scene
  //                  light, no curve and no outlines, as a float PFM
  //                  (docs/rendering/still-render.md#measuring-noise).
  //   EndStill    -> free the per-render resources.
  // A blurred still (docs/rendering/still-render.md#motion-blur) is one still
  // whose scene moves between its batches: AddStillOutlines at each stand,
  // then the next scene built (BeginScene ... BuildAccelerationStructures)
  // and MoveStill to go on in it with the light gathered so far kept. The
  // readback then divides by every sample taken, in scene light, and draws
  // the mean of the outlines added.
  bool BeginStill(const RTStillDesc& desc);
  bool MoveStill(const RTStillDesc& desc); // same size as BeginStill's
  bool AddStillOutlines();
  bool RenderBatch(uint32_t firstSample, uint32_t samplesInBatch);
  bool ReadbackStill(uint32_t totalSamples, const std::string& pngPath,
                     std::string* error = nullptr,
                     const std::string& linearPath = {});
  void EndStill();
  bool IsStillActive() const { return m_stillActive; }

  // Settings
  void SetRenderMode(bool useRayTracing) { m_useRayTracing = useRayTracing; }
  bool GetRenderMode() const { return m_useRayTracing; }

  void SetMaxRayDepth(uint32_t depth) { m_maxRayDepth = depth; }
  void SetSamplesPerPixel(uint32_t samples) { m_samplesPerPixel = samples; }

private:
  // RT extension function pointers
  struct RTFunctions {
    PFN_vkCreateAccelerationStructureKHR vkCreateAccelerationStructureKHR =
        nullptr;
    PFN_vkDestroyAccelerationStructureKHR vkDestroyAccelerationStructureKHR =
        nullptr;
    PFN_vkBuildAccelerationStructuresKHR vkBuildAccelerationStructuresKHR =
        nullptr;
    PFN_vkCmdBuildAccelerationStructuresKHR
        vkCmdBuildAccelerationStructuresKHR = nullptr;
    PFN_vkGetAccelerationStructureDeviceAddressKHR
        vkGetAccelerationStructureDeviceAddressKHR = nullptr;
    PFN_vkGetAccelerationStructureBuildSizesKHR
        vkGetAccelerationStructureBuildSizesKHR = nullptr;
    PFN_vkCreateRayTracingPipelinesKHR vkCreateRayTracingPipelinesKHR = nullptr;
    PFN_vkGetRayTracingShaderGroupHandlesKHR
        vkGetRayTracingShaderGroupHandlesKHR = nullptr;
    PFN_vkCmdTraceRaysKHR vkCmdTraceRaysKHR = nullptr;
  };

  // Initialization helpers
  bool LoadRTFunctions();
  bool CheckRTProperties();
  bool CreateRTPipeline();
  bool CreateRTDescriptorSets();
  bool CreateShaderBindingTable();

  // Still-render helpers
  void DestroyStillResources();
  bool BindStillScene(const RTStillDesc& desc);
  void FreeStillScene();
  void TransitionImage(VkCommandBuffer cb, VkImage image,
                       VkImageLayout oldLayout, VkImageLayout newLayout,
                       VkPipelineStageFlags srcStage,
                       VkPipelineStageFlags dstStage, VkAccessFlags srcAccess,
                       VkAccessFlags dstAccess);

  // Arena helpers: carve `size` bytes at `alignment` from the arena's last
  // block, or from a new one of at least kArenaBlock.
  RTArena::Range Carve(RTArena& arena, VkDeviceSize size,
                       VkDeviceSize alignment, VkBufferUsageFlags usage,
                       VkMemoryPropertyFlags properties);
  void DestroyArena(RTArena& arena);
  // Data copied into a data arena; its device address.
  VkDeviceAddress Upload(RTArena& arena, const void* data, VkDeviceSize size);
  // Destroys a mesh's BLAS handle (its storage is an arena's).
  void DropMesh(RTMesh& mesh);

  // Acceleration structure helpers
  bool CreateBottomLevelAS(); // the meshes not built yet
  bool CreateTopLevelAS();

  // Utility functions
  VkBuffer CreateBuffer(VkDeviceSize size, VkBufferUsageFlags usage,
                        VkMemoryPropertyFlags properties,
                        VkDeviceMemory& bufferMemory);
  VkDeviceAddress GetBufferDeviceAddress(VkBuffer buffer);
  void DestroyAccelerationStructure(RTAccelerationStructure& as);

  // Vulkan objects
  VkDevice m_device = VK_NULL_HANDLE;
  VkPhysicalDevice m_physicalDevice = VK_NULL_HANDLE;
  VkQueue m_graphicsQueue = VK_NULL_HANDLE;
  uint32_t m_queueFamily = 0;
  VkCommandPool m_commandPool = VK_NULL_HANDLE;

  // RT-specific objects
  RTFunctions m_rtFunctions;
  VkPipeline m_rtPipeline = VK_NULL_HANDLE;
  VkPipelineLayout m_rtPipelineLayout = VK_NULL_HANDLE;
  VkDescriptorSetLayout m_rtDescriptorSetLayout = VK_NULL_HANDLE;
  VkDescriptorPool m_rtDescriptorPool = VK_NULL_HANDLE;
  VkDescriptorSet m_rtDescriptorSet = VK_NULL_HANDLE;

  // Shader binding table
  VkBuffer m_shaderBindingTableBuffer = VK_NULL_HANDLE;
  VkDeviceMemory m_shaderBindingTableMemory = VK_NULL_HANDLE;
  VkStridedDeviceAddressRegionKHR m_raygenSBT{};
  VkStridedDeviceAddressRegionKHR m_missSBT{};
  VkStridedDeviceAddressRegionKHR m_hitSBT{};
  VkStridedDeviceAddressRegionKHR m_callableSBT{};

  // Acceleration structures
  RTAccelerationStructure m_bottomLevelAS;
  RTAccelerationStructure m_topLevelAS;

  // Geometry and materials. The kept meshes' data and BLAS live in the
  // first pair of arenas, a scene's own in the second, reset per scene.
  RTArena m_keptData;  // host-visible: vertices, indices
  RTArena m_keptBlas;  // device-local: BLAS storage
  RTArena m_sceneData; // host-visible: this scene's meshes, triangle materials
  RTArena m_sceneBlas; // device-local: this scene's meshes' BLAS
  // Bytes of the kept arenas whose mesh has been dropped. Past the live
  // bytes (and a block), BeginScene frees the kept arenas whole.
  VkDeviceSize m_keptGarbage = 0;
  VkDeviceSize m_keptLive = 0;
  size_t m_lastBuiltBlas = 0;
  // minAccelerationStructureScratchOffsetAlignment, for the BLAS builds that
  // share one scratch buffer.
  VkDeviceSize m_scratchAlignment = 256;
  // vkutil::TotalDeviceAllocations() when the scene was last cleared: what
  // building it cost is logged against this.
  uint64_t m_allocationsAtClear = 0;
  // Every mesh, kept or of this scene, by index; a dropped one is a null.
  std::vector<std::unique_ptr<RTMesh>> m_meshes;
  std::unordered_map<const void*, uint32_t> m_meshByKey;
  std::vector<RTInstance> m_instances;
  std::vector<RTMaterial> m_materials;
  uint32_t m_nextMaterialId = 0;

  // RT properties
  VkPhysicalDeviceRayTracingPipelinePropertiesKHR m_rtProperties{};

  // ---- Offline still-render resources (live between BeginStill/EndStill) ----
  bool m_stillActive = false;
  uint32_t m_stillWidth = 0;
  uint32_t m_stillHeight = 0;
  uint32_t m_stillSeed = 0;
  VkImage m_stillImage = VK_NULL_HANDLE; // rgba32f accumulation
  VkDeviceMemory m_stillImageMemory = VK_NULL_HANDLE;
  VkImageView m_stillImageView = VK_NULL_HANDLE;
  // Outline G-buffer (rgba32ui: packed face normal, hit distance, body id),
  // traced by primary-ray launches one strip of rows at a time, at
  // m_auxScale x the still so the edge mask can be averaged into coverage --
  // an aliased 1 px line is exactly the "cheap render" look this pass exists
  // to remove.
  VkImage m_auxImage = VK_NULL_HANDLE;
  VkDeviceMemory m_auxImageMemory = VK_NULL_HANDLE;
  VkImageView m_auxImageView = VK_NULL_HANDLE;
  uint32_t m_auxScale = 1;
  uint32_t m_auxStripRows = 1; // G-buffer rows per launch (the image's height)
  bool m_stillOutlines = true;
  bool m_stillHasClip = false; // any section plane live this render
  glm::vec3 m_stillOutlineColor{0.2f};
  float m_stillOutlineWidth = 1.5f;
  // Traces the outline G-buffer and returns the per-output-pixel edge
  // coverage in [0,1], or an empty vector when outlines are off.
  std::vector<float> TraceOutlineCoverage();
  // AddStillOutlines' sum, and how many it holds; 0: ReadbackStill traces.
  std::vector<float> m_stillCoverage;
  uint32_t m_stillOutlinesAdded = 0;
  VkBuffer m_stillUBO = VK_NULL_HANDLE; // camera + light UBO
  VkDeviceMemory m_stillUBOMemory = VK_NULL_HANDLE;
  VkBuffer m_stillGeomInfo = VK_NULL_HANDLE; // GeometryInfo[] SSBO
  VkDeviceMemory m_stillGeomInfoMemory = VK_NULL_HANDLE;
  VkBuffer m_stillMaterials = VK_NULL_HANDLE; // RTMaterial[] SSBO
  VkDeviceMemory m_stillMaterialsMemory = VK_NULL_HANDLE;

  // Settings
  bool m_isInitialized = false;
  bool m_useRayTracing = true;
  uint32_t m_maxRayDepth = 4;
  uint32_t m_samplesPerPixel = 1;
};