// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "render/FramesInFlight.h"

#include "cad/CADMaterials.h" // SurfacePattern (per-instance procParams)
#include "core/LightRig.h"
#include "render/ClipPlanes.h"
#include "render/IdSlots.h"
#include "render/SceneRenderer.h"
#include "render/VulkanCommon.h" // vkutil::StagingBatch (asset upload batching)

#include <algorithm>
#include <cmath>

#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <memory>
#include <optional>
#include <vector>
#include <vulkan/vulkan.h>

struct Vertex3D {
  glm::vec3 position;
  glm::vec3 normal;

  static VkVertexInputBindingDescription getBindingDescription();
  static std::vector<VkVertexInputAttributeDescription>
  getAttributeDescriptions();
};

// Vertex for unlit colored line/overlay geometry: sketch lines, gizmos, grids,
// datum axes, and translucent plane quads. Carries per-vertex color and no
// normal (the sketch pipeline is unlit). Distinct from Vertex3D, whose color
// moved to per-instance state with the renderer instancing split.
struct LineVertex3D {
  glm::vec3 position;
  glm::vec3 color;
};

struct Light {
  glm::vec4 direction; // xyz = direction, w = intensity
  glm::vec4 color;     // rgb = color, a = unused
};

// std140-clean by construction: mat4/vec4 members only, no scalars (the
// float-then-vec4 padding trap is documented in OutlineRenderer.h).
struct UniformBufferObject {
  glm::mat4 view;
  glm::mat4 proj;
  glm::vec4 viewPos;      // Camera position
  Light primaryLight;     // Main directional light
  Light fillLight;        // Fill light (opposite direction, lower intensity)
  Light rimLight;         // Rim light (side lighting)
  glm::vec4 ambientColor; // rgb = ambient color, a = intensity
  // Section clips (world): xyz = normal, w = dist; an all-zero slot is off.
  glm::vec4 clipPlanes[kMaxClipPlanes];
  glm::mat4 lightViewProj; // world -> key-light clip space (ShadowRenderer)
  // Key-light shadow params (S1): x = strength, y = normal-offset world
  // distance, z = shadow-map texel size (UV), w = enable (0/1).
  glm::vec4 shadowParams;
  // SSAO params (S2): xy = 1 / framebuffer size (gl_FragCoord -> AO uv),
  // z = enable (0/1), w = unused.
  // xy = gl_FragCoord -> AO uv scale, zw = its offset (the viewport rect).
  glm::vec4 aoParams;
  // x = AO enabled, yzw unused.
  glm::vec4 aoParams2;
  // World direction -> environment-map direction (conv::LightRig): the IBL
  // turns with the camera unless the lights are locked to the model. A mat4
  // because a std140 mat3 pads each column to a vec4 anyway.
  glm::mat4 envRotation;
};

// One opaque instance's draw data for the shadow pass (ShadowRenderer): the
// exact set the main pass's opaque loop draws, ghosts excluded.
struct ShadowCaster {
  VkBuffer vertexBuffer;
  VkBuffer indexBuffer;
  uint32_t indexCount;
  glm::mat4 transform;
};

// One tessellation, uploaded once and shared by any number of instances.
class MeshAsset {
public:
  // Counts, not a copy: the caller holds the mesh (the tessellation cache
  // keeps one), and a host copy here was a second one of every mesh drawn
  // that nothing read past the upload -- 126 MB on the FS car
  // (docs/rendering/README.md#the-tessellation-cache).
  uint32_t vertexCount = 0;
  uint32_t indexCount = 0;

  // In the renderer's BufferPool (docs/rendering/README.md#buffer-memory).
  VkBuffer vertexBuffer = VK_NULL_HANDLE;
  vkutil::PooledMemory vertexBufferMemory;
  VkBuffer indexBuffer = VK_NULL_HANDLE;
  vkutil::PooledMemory indexBufferMemory;

  // Local-space bounds, cached at (re)upload so the per-frame shadow
  // frustum fit only transforms 8 corners per instance.
  glm::vec3 bboxMin = glm::vec3(0.0f);
  glm::vec3 bboxMax = glm::vec3(0.0f);

  uint32_t refCount = 0; // live instances referencing this asset
};

// A run of an instance's INDEX buffer drawn with a look of its own: how a
// body whose faces carry their own appearance (v164) is drawn — one sub-draw
// per run, each with its own push constant, over the contiguous ranges the
// tessellation emits per B-Rep face. `own` false means the instance's look
// (so later SetInstanceColor/Material calls still reach the faces that have
// no override of their own).
struct MeshLookRun {
  uint32_t firstIndex = 0;
  uint32_t indexCount = 0;
  bool own = false;
  glm::vec3 baseColor{0.8f};
  glm::vec4 materialParams{0.0f, 0.5f, 0.5f, 0.04f};
  glm::vec4 procParams{0.0f};  // as MeshInstance::procParams
  CADMaterials::Finish finish; // as MeshInstance::finish
  uint32_t finishRow = 0;      // as MeshInstance::finishRow
};

// One drawn occurrence of an asset: everything that may vary between
// occurrences without re-uploading geometry. Rides in push constants per draw.
struct MeshInstance {
  uint32_t assetId = 0;
  glm::mat4 transform = glm::mat4(1.0f);

  // Albedo. Was baked into vertex colors before the asset/instance split;
  // per-instance so occurrences of one asset can differ in material.
  glm::vec4 baseColor = glm::vec4(0.8f, 0.8f, 0.8f, 1.0f);

  // PBR params: x = metallic, y = roughness, z = specular, w = dielectric
  // reflectance. Default = neutral dielectric so unassigned bodies read
  // predictably.
  glm::vec4 materialParams = glm::vec4(0.0f, 0.5f, 0.5f, 0.04f);

  // Procedural surface pattern, shaded in mesh.frag from local object-space
  // position: x = CADMaterials::SurfacePattern, y = patternScale,
  // z = patternContrast. w = the pattern axis (0/1/2), filled per-draw from
  // the asset bbox via CADMaterials::PatternAxis — not stored here, because
  // it belongs to the asset rather than to the instance. Default x = 0
  // (Flat) leaves every existing material unchanged.
  glm::vec4 procParams = glm::vec4(0.0f);

  // Brushing and clear coat (docs/rendering/materials.md#finishes). A look
  // that has one takes a row of the frame's finish buffer, whose index
  // Render finds for every look before it draws the first; 0 is none.
  CADMaterials::Finish finish;
  uint32_t finishRow = 0;

  // Face-highlight vertex ranges [start, end). Any number of selected
  // ranges (Ctrl+multi-select, measure pairs — the first rides in the main
  // draw's push constant, the rest are drawn as extra sub-draws); one hover
  // range.
  std::vector<glm::uvec2> selRanges;
  glm::uvec2 hoverRange = glm::uvec2(0);

  bool visible = true;

  // Empty: one draw of the whole asset in the instance's look. Otherwise the
  // runs cover the index buffer and each is its own draw (MeshLookRun).
  std::vector<MeshLookRun> runs;

  // Ghosted context geometry (A4 in-context editing): drawn by the alpha-
  // blended, depth-write-off ghost pipeline in a second pass after all
  // opaque instances. baseColor.a carries the opacity.
  bool ghost = false;
};

// gl_FragCoord -> AO-map uv, as a pure function so it can be tested without a
// GPU. The scene is drawn into a sub-rect of the framebuffer (panels take the
// rest) while every screen-space prepass fills its own target, so a lookup
// that divides by the FRAMEBUFFER size reads the wrong texel — the SSAO
// ghosting bug. Returns .xy = scale, .zw = offset: uv = coord * scale + off.
//
// Any future full-screen effect that consumes a prepass belongs here too; the
// invariant is that viewport origin maps to uv 0 and its far corner to uv 1,
// whatever the framebuffer around it.
inline glm::vec4 ViewportToTargetUV(int32_t viewportX, int32_t viewportY,
                                    uint32_t viewportWidth,
                                    uint32_t viewportHeight) {
  const glm::vec2 size(std::max(viewportWidth, 1u),
                       std::max(viewportHeight, 1u));
  const glm::vec2 scale = 1.0f / size;
  return glm::vec4(scale, -glm::vec2(viewportX, viewportY) * scale);
}

class MeshRenderer : public SceneRenderer {
public:
  MeshRenderer();
  ~MeshRenderer();

  bool Initialize(VkDevice device, VkPhysicalDevice physicalDevice,
                  VkRenderPass renderPass, VkQueue graphicsQueue,
                  uint32_t queueFamily, VkCommandPool commandPool,
                  VkSampleCountFlagBits samples = VK_SAMPLE_COUNT_1_BIT);
  void Shutdown() override;

  // Assets: shared tessellations (one GPU upload each)
  uint32_t CreateAsset(const std::vector<Vertex3D>& vertices,
                       const std::vector<uint32_t>& indices);

  // Collect the uploads of many CreateAsset calls behind one submit+wait
  // (vkutil::StagingBatch). Without this each asset drains the queue on its
  // own, which is most of the cost of building a large assembly. Begin before
  // a bulk build, End after; unpaired use is safe — Render() flushes any batch
  // still open, so a draw can never see an asset whose copy has not executed.
  void BeginAssetBatch();
  void EndAssetBatch();
  void UpdateAsset(uint32_t assetId, const std::vector<Vertex3D>& vertices,
                   const std::vector<uint32_t>& indices);

  // Keeps an asset alive with no instances referencing it, so a caller can
  // cache the upload across rebuilds. Without this, an assembly resync — which
  // removes every instance before re-adding them — destroys and re-uploads
  // every tessellation, which was ~4 s of a 5.9 s tab switch on a 299-part
  // import. Retain/Release move the same refCount AddInstance/RemoveInstance
  // do, so the last holder (instance or retainer) frees the buffers.
  void RetainAsset(uint32_t assetId);
  void ReleaseAsset(uint32_t assetId);
  // What the asset holds, device and host: its buffers as the pool sized
  // them and whatever the renderer keeps beside them. 0 for no such asset.
  // The tessellation cache's budget counts it
  // (docs/rendering/README.md#the-tessellation-cache).
  [[nodiscard]] size_t AssetBytes(uint32_t assetId) const;

  // Instances: drawn occurrences of an asset. Removing the last instance of
  // an asset destroys the asset's buffers too, unless a RetainAsset holds it.
  uint32_t AddInstance(uint32_t assetId,
                       const glm::mat4& transform = glm::mat4(1.0f));
  void RemoveInstance(uint32_t instanceId);
  // Draws the instance with another asset of the same topology, keeping its
  // transform, look and highlights: a display pose's route moved with its
  // run (docs/assemblies/README.md#routes-at-a-display-pose). The old asset
  // goes when this was its last holder, as RemoveInstance lets it go.
  void SetInstanceAsset(uint32_t instanceId, uint32_t assetId);
  void SetInstanceTransform(uint32_t instanceId, const glm::mat4& transform);
  // What an instance is actually rendering at. Exists so a test can assert
  // the RENDERER's state rather than recomputing the caller's arithmetic —
  // the difference between testing the path and testing the test.
  std::optional<glm::mat4> GetInstanceTransform(uint32_t instanceId) const;
  // Whether an instance draws in the ghost pass — alpha-blended with depth
  // writes OFF, so it occludes nothing. Exposed for the same reason as
  // GetInstanceTransform: a test should read the renderer's state rather than
  // trust that a setter did what its comment says.
  [[nodiscard]] bool IsInstanceGhost(uint32_t instanceId) const;
  void SetInstanceColor(uint32_t instanceId, const glm::vec3& albedo);
  // Albedo + PBR params in one shot. params is (metallic, roughness,
  // specular, reflectance).
  void SetInstanceMaterial(uint32_t instanceId, const glm::vec3& albedo,
                           const glm::vec4& params);
  // Procedural surface pattern. SurfacePattern::Flat restores the default
  // flat look. The pattern axis is derived per-draw from the asset's bbox
  // (CADMaterials::PatternAxis), so it is not passed here.
  void SetInstanceProcedural(uint32_t instanceId,
                             CADMaterials::SurfacePattern pattern,
                             float patternScale, float patternContrast);
  void SetInstanceVisible(uint32_t instanceId, bool visible);
  // Brushing and clear coat. Call after SetInstanceMaterial.
  void SetInstanceFinish(uint32_t instanceId,
                         const CADMaterials::Finish& finish);
  // Per-face looks (MeshLookRun): runs that tile the asset's index buffer.
  // Empty restores the single whole-asset draw.
  void SetInstanceLookRuns(uint32_t instanceId, std::vector<MeshLookRun> runs);
  // What an instance draws its runs with — for a test to read the renderer's
  // state rather than the caller's intent (see GetInstanceTransform).
  [[nodiscard]] std::vector<MeshLookRun>
  InstanceLookRuns(uint32_t instanceId) const;
  // Marks an instance as ghosted context geometry (A4): translucent
  // (`alpha`), no depth write, drawn after all opaque instances. Unsorted
  // blending — acceptable at reference-visual alphas (~0.25).
  void SetInstanceGhost(uint32_t instanceId, float alpha = 0.25f);
  // A ghost that is GLASS: the same see-through pass, shaded as glass in
  // mesh.frag — Fresnel reflection rising to grazing and the lights'
  // highlights at full strength over the see-through body, where a plain
  // ghost dims everything by its alpha. Marked by a NEGATIVE baseColor.a
  // (the push constant is at its 128-byte limit). Call after the material.
  void SetInstanceGlass(uint32_t instanceId, float alpha);

  // Transitional one-body-one-mesh API (asset + instance in one shot);
  // call sites migrate to the split API with assemblies A2.
  uint32_t AddMesh(const std::vector<Vertex3D>& vertices,
                   const std::vector<uint32_t>& indices);
  void UpdateMesh(uint32_t instanceId, const std::vector<Vertex3D>& vertices,
                  const std::vector<uint32_t>& indices);
  void RemoveMesh(uint32_t instanceId) { RemoveInstance(instanceId); }
  void SetMeshTransform(uint32_t instanceId, const glm::mat4& transform) {
    SetInstanceTransform(instanceId, transform);
  }
  void SetMeshColor(uint32_t instanceId, const glm::vec3& color) {
    SetInstanceColor(instanceId, color);
  }
  void SetMeshMaterial(uint32_t instanceId, const glm::vec3& albedo,
                       const glm::vec4& params) {
    SetInstanceMaterial(instanceId, albedo, params);
  }
  void SetMeshProcedural(uint32_t instanceId,
                         CADMaterials::SurfacePattern pattern,
                         float patternScale, float patternContrast) {
    SetInstanceProcedural(instanceId, pattern, patternScale, patternContrast);
  }

  // Face highlighting (vertex ranges within the instance's asset).
  // ADDITIVE per call — the per-frame selection projection clears first
  // (SyncSelectionHighlights), so several faces highlight together.
  //
  // `tint` picks the colour family (HighlightTint): the selection's amber
  // by default, or one of the simulation's boundary-condition tints, so a
  // fixed face and a loaded face read as what they ARE and not as "picked".
  // The push constant is at its 128-byte ceiling, so the tint rides in the
  // top four bits of the range's end (a vertex count never reaches 2^28) and
  // the vertex stage unpacks it — see mesh.vert.
  void SetFaceHighlight(uint32_t instanceId, uint32_t firstVertex,
                        uint32_t count, uint32_t tint = 0);
  // The tints SetFaceHighlight accepts. mesh.frag holds the palette in the
  // same order; a new entry goes in both.
  enum HighlightTint : uint32_t {
    kTintSelection = 0,
    kTintFixture = 1, // a fixed support, or a rigid contact patch
    kTintLoad = 2,    // a force or pressure face
    kTintKeep = 3,    // a topology keep face
    kTintBond = 4,    // a bonded interface (assembly studies)
  };
  static constexpr uint32_t kTintShift = 28;
  static constexpr uint32_t kRangeMask = (1u << kTintShift) - 1u;
  // The highlight ranges an instance carries, packed as SetFaceHighlight
  // stored them ({first, end | tint << 28}). Read by the GUI tests, which
  // assert that a boundary condition tints its face.
  std::vector<glm::uvec2> InstanceHighlightRanges(uint32_t instanceId) const;
  void SetFaceHover(uint32_t instanceId, uint32_t firstVertex, uint32_t count);
  void ClearFaceHighlight();
  void ClearFaceHover();

  // Highlights a whole instance (its full vertex range) WITHOUT clearing
  // others, so all instances of a selected occurrence highlight together
  // (assemblies A2). Pair with ClearFaceHighlight to deselect.
  void HighlightInstance(uint32_t instanceId);

  // Hovers a whole instance, the hover counterpart of HighlightInstance and
  // additive in the same way (ClearHoverPreviews clears every frame). An
  // assembly hovers OCCURRENCES, and lighting only the face under the cursor
  // showed a patch on a part and nothing at all on a glass pane, whose tint
  // is blended away at its own alpha.
  void HoverInstance(uint32_t instanceId);

  // What is hovered on an instance, as a vertex range: [0, vertex count) is
  // the whole of it. Read by the GUI tests.
  glm::uvec2 InstanceHoverRange(uint32_t instanceId);

  // Rendering. The section planes in `view.clips` discard the fragments
  // past them (world space: xyz = normal, w = distance; zero = none).
  void Render(VkCommandBuffer commandBuffer, uint32_t currentFrame,
              const SceneView& view) override;
  void HashContent(render::FrameKey& key) const override;

  // IBL textures for the fragment shader. Must be set BEFORE Initialize()
  // (descriptor sets bind them at creation).
  void SetIBL(VkImageView irradiance, VkImageView prefilter, VkImageView brdf,
              VkSampler envSampler, VkSampler lutSampler) {
    m_iblIrradiance = irradiance;
    m_iblPrefilter = prefilter;
    m_iblBrdf = brdf;
    m_iblEnvSampler = envSampler;
    m_iblLutSampler = lutSampler;
  }

  // Key-light shadow map (S1, ShadowRenderer). Like SetIBL, must be set
  // BEFORE Initialize() — the descriptor sets bind it at creation.
  void SetShadowMap(VkImageView shadowMap, VkSampler shadowSampler) {
    m_shadowMapView = shadowMap;
    m_shadowSampler = shadowSampler;
  }
  // View > Shadows toggle; off zeroes shadowParams.w so the shader skips
  // the lookup (the map itself may then hold stale contents — harmless).
  void SetShadowsEnabled(bool enabled) { m_shadowsEnabled = enabled; }
  // Per-frame light fit from ShadowRenderer::RecordShadowPass: the world ->
  // light-clip matrix plus the map's texel size in world units (drives the
  // normal-offset bias) and in UV (drives the PCF kernel step).
  void SetShadowState(const glm::mat4& lightViewProj, float texelWorldSize,
                      float texelUVSize) {
    m_lightViewProj = lightViewProj;
    m_shadowTexelWorld = texelWorldSize;
    m_shadowTexelUV = texelUVSize;
  }

  // Blurred SSAO map (S2, SSAORenderer). Like SetIBL/SetShadowMap, must be
  // set BEFORE Initialize() — the descriptor sets bind it at creation.
  void SetAOMap(VkImageView aoMap, VkSampler aoSampler) {
    m_aoMapView = aoMap;
    m_aoSampler = aoSampler;
  }
  // Rebinds the AO map after the SSAO targets were recreated on resize.
  // Call behind wait-idle only (the descriptor sets must not be in flight).
  void RebindAOMap(VkImageView aoMap);
  // Same for the shadow map after ShadowRenderer::SetResolution.
  void RebindShadowMap(VkImageView shadowMap);
  // View > Ambient Occlusion toggle; off zeroes aoParams2.x so the shader
  // skips the lookup (the map may then hold stale contents — harmless).
  void SetAOEnabled(bool enabled) { m_aoEnabled = enabled; }
  // Per-frame from SSAORenderer: 1 / full framebuffer size. The AO lookup
  // does NOT use it directly — see UpdateUniformBuffer, which maps
  // gl_FragCoord through the 3D VIEWPORT rect instead. The scene is drawn
  // into that sub-rect of the framebuffer (panels take the rest) while the
  // SSAO prepass draws the same projection across its whole target, so
  // dividing gl_FragCoord by the framebuffer size read the wrong texel and
  // painted displaced ghosts of nearby geometry onto flat faces.
  void SetAOState(const glm::vec2& invFullResolution) {
    m_aoInvSize = invFullResolution;
  }

  // Preferences > Lock lights to model (Settings::lockLightsToModel).
  void SetLightsLockedToModel(bool locked) { m_lightsLocked = locked; }
  // The rig for a camera at `view` (core/LightRig.h). The shadow pass reads
  // its key from here, with the SceneView the main pass then draws, so the
  // map is rendered from exactly the light the main pass shades with.
  conv::LightRig Rig(const glm::mat4& view) const {
    conv::LightRig rig = conv::StudioRig(view, m_lightsLocked);
    if (m_still) {
      rig.key = m_still->key;
      rig.envRotation = m_still->envRotation;
      // The shadow map's roll: any direction off the key does.
      const glm::vec3 side =
          std::abs(rig.key.z) < 0.9f ? glm::vec3(0, 0, 1) : glm::vec3(1, 0, 0);
      rig.up = glm::normalize(side - rig.key * glm::dot(side, rig.key));
    }
    return rig;
  }
  // An outdoor still's light (docs/rendering/still-render.md#outdoors): the
  // key is the sun, fixed in the world, at `keyScale` times the studio
  // key's strength, and the environment is turned by `envRotation` (the
  // sky's maps hold their sun at azimuth 0). Fill and rim stay the rig's.
  // Set for one capture and cleared after it.
  struct StillLighting {
    glm::vec3 key{0.0f, 0.0f, 1.0f};
    glm::mat3 envRotation{1.0f};
    float keyScale = 1.0f;
  };
  void SetStillLighting(const std::optional<StillLighting>& still) {
    m_still = still;
  }
  // Point the IBL bindings at other maps (the sky's for an outdoor still,
  // then back). Behind wait-idle only, as RebindAOMap.
  void RebindIBL(VkImageView irradiance, VkImageView prefilter,
                 VkImageView brdf, VkSampler envSampler, VkSampler lutSampler);

  // Shadow-pass draw list: every visible, non-ghost instance (ghosts don't
  // write depth in the main pass and must not cast), plus the combined
  // world-space bbox for the light frustum fit. Returns false when empty.
  // Also serves the SSAO depth+normal prepass, which draws the same set.
  bool GetShadowCasters(std::vector<ShadowCaster>& out, glm::vec3& bbMin,
                        glm::vec3& bbMax);

private:
  VkDevice m_device = VK_NULL_HANDLE;
  VkPhysicalDevice m_physicalDevice = VK_NULL_HANDLE;
  VkQueue m_graphicsQueue = VK_NULL_HANDLE;
  uint32_t m_queueFamily = 0;
  VkCommandPool m_commandPool = VK_NULL_HANDLE;

  // Pipeline
  VkRenderPass m_renderPass = VK_NULL_HANDLE;
  VkSampleCountFlagBits m_msaaSamples = VK_SAMPLE_COUNT_1_BIT;
  VkDescriptorSetLayout m_descriptorSetLayout = VK_NULL_HANDLE;
  VkPipelineLayout m_pipelineLayout = VK_NULL_HANDLE;
  VkPipeline m_graphicsPipeline = VK_NULL_HANDLE;
  // The renderer's first transparency (A4 ghosts): same shaders/layout,
  // alpha blend on, depth test on / depth write off.
  VkPipeline m_ghostPipeline = VK_NULL_HANDLE;
  // The opaque one with the finish code in its fragment shader (FINISHED in
  // mesh.frag): what a look with a finish row is drawn with. Ghosts and glass
  // have none.
  VkPipeline m_finishPipeline = VK_NULL_HANDLE;

  // Uniform buffers
  std::vector<VkBuffer> m_uniformBuffers;
  std::vector<VkDeviceMemory> m_uniformBuffersMemory;
  std::vector<void*> m_uniformBuffersMapped;

  // Descriptor sets
  VkDescriptorPool m_descriptorPool = VK_NULL_HANDLE;
  std::vector<VkDescriptorSet> m_descriptorSets;

  // Assets: ids are m_idBase + a 1-based slot index; removal leaves a null
  // hole so later ids stay stable. Instances: m_idBase + the count issued,
  // their holes squeezed out as they pile up (render/IdSlots.h).
  std::vector<std::unique_ptr<MeshAsset>> m_assets;
  render::IdSlots<MeshInstance> m_instances;
  // The instance `id` names (null when gone), a stale id logged once.
  MeshInstance* FindInstance(uint32_t id) const;
  // Above every id an earlier renderer in this process handed out
  // (docs/rendering/README.md#rebuilding-the-device): a rebuilt device's
  // renderer cannot mistake an id kept from the last one for its own, and
  // such an id is a logged no-op.
  uint32_t m_idBase = 0;
  static uint32_t s_idFloor; // the highest id handed out by a dead renderer
  bool m_staleIdLogged = false;
  size_t m_assetsIssued = 0, m_instancesIssued = 0; // survive Shutdown
  // The slot of `id` in a vector of `count`, or SIZE_MAX (not ours).
  size_t SlotOf(uint32_t id, size_t count) const;

  std::optional<StillLighting> m_still;
  // One storage buffer of CADMaterials::FinishRow per frame in flight
  // (binding 6), mapped for good; row 0 is no finish.
  struct FinishBuffer {
    VkBuffer buffer = VK_NULL_HANDLE;
    VkDeviceMemory memory = VK_NULL_HANDLE;
    CADMaterials::FinishRow* rows = nullptr;
    size_t capacity = 0;
  };
  std::vector<FinishBuffer> m_finishBuffers;

  // IBL texture handles (owned by IBLTextures; bound into descriptor sets).
  VkImageView m_iblIrradiance = VK_NULL_HANDLE;
  VkImageView m_iblPrefilter = VK_NULL_HANDLE;
  VkImageView m_iblBrdf = VK_NULL_HANDLE;
  VkSampler m_iblEnvSampler = VK_NULL_HANDLE;
  VkSampler m_iblLutSampler = VK_NULL_HANDLE;

  // Key-light shadow map (owned by ShadowRenderer; bound like the IBL maps).
  VkImageView m_shadowMapView = VK_NULL_HANDLE;
  VkSampler m_shadowSampler = VK_NULL_HANDLE;
  bool m_shadowsEnabled = true;
  glm::mat4 m_lightViewProj = glm::mat4(1.0f);
  float m_shadowTexelWorld = 0.0f;
  float m_shadowTexelUV = 0.0f;

  // Blurred SSAO map (owned by SSAORenderer; rebound on resize).
  VkImageView m_aoMapView = VK_NULL_HANDLE;
  VkSampler m_aoSampler = VK_NULL_HANDLE;
  bool m_aoEnabled = true;
  glm::vec2 m_aoInvSize = glm::vec2(0.0f);

  bool m_lightsLocked = false;

  // Constants
  // One slot per swapchain image, not per "frame in flight" — the caller
  // passes the image index. See render/FramesInFlight.h.
  static const int MAX_FRAMES_IN_FLIGHT = render::kMaxFramesInFlight;

  // Helper functions
  bool CreateDescriptorSetLayout();
  bool CreateGraphicsPipeline();
  bool CreateUniformBuffers();
  bool CreateDescriptorPool();
  // The finish rows every visible look needs this frame, written to `frame`'s
  // buffer (grown, and bound again, when it is too small).
  void UploadFinishes(uint32_t frame);
  bool CreateFinishBuffer(uint32_t frame, size_t rows);
  bool CreateDescriptorSets();

  MeshAsset* GetAsset(uint32_t assetId);
  MeshInstance* GetInstance(uint32_t instanceId);
  bool CreateAssetBuffers(MeshAsset* asset,
                          const std::vector<Vertex3D>& vertices,
                          const std::vector<uint32_t>& indices);
  // Open only between BeginAssetBatch/EndAssetBatch; CreateAssetBuffers uses
  // it when set and a one-shot batch of its own otherwise.
  std::unique_ptr<vkutil::StagingBatch> m_assetBatch;
  // The batches' staging, kept between them (vkutil::StagingArena). Freed
  // in Shutdown.
  vkutil::StagingArena m_stagingArena;
  // Where every asset's vertex and index buffers live: a few large blocks
  // rather than an allocation each. Freed in Shutdown, after the assets.
  vkutil::BufferPool m_bufferPool;
  // See OutlineRenderer: one device wait per batch of removals, not one per
  // asset destroyed. A resync of an assembly drops every instance in a row.
  bool m_deviceIdle = false;
  // Bumped by every asset (re)upload and free: buffers in the pool can come
  // back under a handle a freed one had, so HashContent cannot go by handles.
  uint64_t m_assetSerial = 0;
  void WaitDeviceIdleOnce();
  void DestroyAssetBuffers(MeshAsset* asset);
};
