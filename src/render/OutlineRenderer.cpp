// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "render/OutlineRenderer.h"
#include "render/DepthState.h"

#include "render/VulkanCommon.h"

#include "common/Logger.h"
#include "common/RuntimePaths.h"
#include "render/FramesInFlight.h"
#include "render/MeshRenderer.h"
#include <algorithm>
#include <array>
#include <chrono>
#include <climits>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <unistd.h>

uint32_t OutlineRenderer::s_idFloor = 0;

OutlineRenderer::OutlineRenderer()
    : m_idBase(s_idFloor), m_nextAssetId(s_idFloor + 1),
      m_nextMeshId(s_idFloor + 1) {}

OutlineRenderer::~OutlineRenderer() {
  Shutdown();
  // The next renderer starts above everything this one handed out.
  s_idFloor = std::max({s_idFloor, m_nextAssetId - 1, m_nextMeshId - 1});
}

size_t OutlineRenderer::SlotOf(uint32_t id, size_t count) const {
  if (id <= m_idBase) // 0, or a renderer's before the last device rebuild
    return SIZE_MAX;
  const size_t slot = static_cast<size_t>(id - m_idBase - 1);
  return slot < count ? slot : SIZE_MAX;
}

bool OutlineRenderer::Initialize(VkDevice device,
                                 VkPhysicalDevice physicalDevice,
                                 VkRenderPass renderPass, VkQueue graphicsQueue,
                                 uint32_t queueFamily,
                                 VkCommandPool commandPool,
                                 VkSampleCountFlagBits samples) {
  m_msaaSamples = samples;
  m_device = device;
  m_physicalDevice = physicalDevice;
  m_renderPass = renderPass;
  m_graphicsQueue = graphicsQueue;
  m_queueFamily = queueFamily;
  m_commandPool = commandPool;
  m_bufferPool.Init(device, physicalDevice);

  // Wide lines: a quick still draws its lines k times wider at k times the
  // size. app/GpuOwners.cpp enables the feature wherever the device has it.
  VkPhysicalDeviceFeatures features{};
  vkGetPhysicalDeviceFeatures(physicalDevice, &features);
  VkPhysicalDeviceProperties props{};
  vkGetPhysicalDeviceProperties(physicalDevice, &props);
  m_wideLines = features.wideLines == VK_TRUE;
  m_minLineWidth = m_wideLines ? props.limits.lineWidthRange[0] : 1.0f;
  m_maxLineWidth = m_wideLines ? props.limits.lineWidthRange[1] : 1.0f;

  LOG_INFO("OutlineRenderer: Initializing...");

  // Create descriptor set layout
  if (!CreateDescriptorSetLayout()) {
    LOG_ERROR("OutlineRenderer: Failed to create descriptor set layout");
    return false;
  }

  // Create pipelines
  if (!CreateOutlinePipeline()) {
    LOG_ERROR("OutlineRenderer: Failed to create outline pipeline");
    return false;
  }

  if (!CreateWireframePipeline()) {
    LOG_ERROR("OutlineRenderer: Failed to create wireframe pipeline");
    return false;
  }

  // Create uniform buffers
  if (!CreateUniformBuffers()) {
    LOG_ERROR("OutlineRenderer: Failed to create uniform buffers");
    return false;
  }

  // Create descriptor pool and sets
  if (!CreateDescriptorPool()) {
    LOG_ERROR("OutlineRenderer: Failed to create descriptor pool");
    return false;
  }

  if (!CreateDescriptorSets()) {
    LOG_ERROR("OutlineRenderer: Failed to create descriptor sets");
    return false;
  }

  m_isInitialized = true;
  LOG_INFO("OutlineRenderer: Initialization successful!");

  return true;
}

void OutlineRenderer::Shutdown() {
  if (m_device == VK_NULL_HANDLE)
    return;

  vkDeviceWaitIdle(m_device);

  // Cleanup instances, then the shapes they shared
  for (auto& mesh : m_meshes) {
    if (!mesh)
      continue;
    for (int f = 0; f < MAX_FRAMES_IN_FLIGHT; ++f) {
      m_bufferPool.DestroyBuffer(mesh->edgeIndexBuffers[f],
                                 mesh->edgeIndexBufferMemory[f]);
      mesh->edgeIndexMapped[f] = nullptr;
    }
  }
  for (auto& asset : m_assets) {
    if (!asset)
      continue;
    m_bufferPool.DestroyBuffer(asset->vertexBuffer, asset->vertexBufferMemory);
    m_bufferPool.DestroyBuffer(asset->indexBuffer, asset->indexBufferMemory);
  }
  m_bufferPool.Destroy();
  m_stagingArena.Destroy(m_device);

  // Cleanup uniform buffers
  for (size_t i = 0; i < m_outlineUniformBuffers.size(); i++) {
    vkutil::DestroyBuffer(m_device, m_outlineUniformBuffers[i],
                          m_outlineUniformBuffersMemory[i]);
    vkutil::DestroyBuffer(m_device, m_wireframeUniformBuffers[i],
                          m_wireframeUniformBuffersMemory[i]);
  }

  // Cleanup Vulkan objects
  if (m_descriptorPool != VK_NULL_HANDLE) {
    vkDestroyDescriptorPool(m_device, m_descriptorPool, nullptr);
  }
  if (m_outlinePipeline != VK_NULL_HANDLE) {
    vkDestroyPipeline(m_device, m_outlinePipeline, nullptr);
  }
  if (m_wireframePipeline != VK_NULL_HANDLE) {
    vkDestroyPipeline(m_device, m_wireframePipeline, nullptr);
  }
  if (m_outlinePipelineLayout != VK_NULL_HANDLE) {
    vkDestroyPipelineLayout(m_device, m_outlinePipelineLayout, nullptr);
  }
  if (m_wireframePipelineLayout != VK_NULL_HANDLE) {
    vkDestroyPipelineLayout(m_device, m_wireframePipelineLayout, nullptr);
  }
  if (m_outlineDescriptorSetLayout != VK_NULL_HANDLE) {
    vkDestroyDescriptorSetLayout(m_device, m_outlineDescriptorSetLayout,
                                 nullptr);
  }
  if (m_wireframeDescriptorSetLayout != VK_NULL_HANDLE) {
    vkDestroyDescriptorSetLayout(m_device, m_wireframeDescriptorSetLayout,
                                 nullptr);
  }

  m_isInitialized = false;
}

bool OutlineRenderer::CreateDescriptorSetLayout() {
  // Same layout for both outline and wireframe
  VkDescriptorSetLayoutBinding uboLayoutBinding{};
  uboLayoutBinding.binding = 0;
  uboLayoutBinding.descriptorType = VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER;
  uboLayoutBinding.descriptorCount = 1;
  uboLayoutBinding.stageFlags =
      VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT;

  VkDescriptorSetLayoutCreateInfo layoutInfo{};
  layoutInfo.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
  layoutInfo.bindingCount = 1;
  layoutInfo.pBindings = &uboLayoutBinding;

  if (vkCreateDescriptorSetLayout(m_device, &layoutInfo, nullptr,
                                  &m_outlineDescriptorSetLayout) !=
          VK_SUCCESS ||
      vkCreateDescriptorSetLayout(m_device, &layoutInfo, nullptr,
                                  &m_wireframeDescriptorSetLayout) !=
          VK_SUCCESS) {
    return false;
  }

  return true;
}

bool OutlineRenderer::CreateOutlinePipeline() {
  VkShaderModule vertShaderModule =
      vkutil::LoadShaderModule(m_device, "outline_vert.spv");
  VkShaderModule fragShaderModule =
      vkutil::LoadShaderModule(m_device, "outline_frag.spv");
  if (vertShaderModule == VK_NULL_HANDLE ||
      fragShaderModule == VK_NULL_HANDLE) {
    vkDestroyShaderModule(m_device, fragShaderModule, nullptr);
    vkDestroyShaderModule(m_device, vertShaderModule, nullptr);
    return false;
  }

  VkPipelineShaderStageCreateInfo vertShaderStageInfo{};
  vertShaderStageInfo.sType =
      VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
  vertShaderStageInfo.stage = VK_SHADER_STAGE_VERTEX_BIT;
  vertShaderStageInfo.module = vertShaderModule;
  vertShaderStageInfo.pName = "main";

  VkPipelineShaderStageCreateInfo fragShaderStageInfo{};
  fragShaderStageInfo.sType =
      VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
  fragShaderStageInfo.stage = VK_SHADER_STAGE_FRAGMENT_BIT;
  fragShaderStageInfo.module = fragShaderModule;
  fragShaderStageInfo.pName = "main";

  VkPipelineShaderStageCreateInfo shaderStages[] = {vertShaderStageInfo,
                                                    fragShaderStageInfo};

  // Vertex input
  VkVertexInputBindingDescription bindingDescription{};
  bindingDescription.binding = 0;
  bindingDescription.stride = sizeof(Vertex3D);
  bindingDescription.inputRate = VK_VERTEX_INPUT_RATE_VERTEX;

  std::array<VkVertexInputAttributeDescription, 2> attributeDescriptions{};
  attributeDescriptions[0].binding = 0;
  attributeDescriptions[0].location = 0;
  attributeDescriptions[0].format = VK_FORMAT_R32G32B32_SFLOAT;
  attributeDescriptions[0].offset = offsetof(Vertex3D, position);

  attributeDescriptions[1].binding = 0;
  attributeDescriptions[1].location = 1;
  attributeDescriptions[1].format = VK_FORMAT_R32G32B32_SFLOAT;
  attributeDescriptions[1].offset = offsetof(Vertex3D, normal);

  VkPipelineVertexInputStateCreateInfo vertexInputInfo{};
  vertexInputInfo.sType =
      VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO;
  vertexInputInfo.vertexBindingDescriptionCount = 1;
  vertexInputInfo.pVertexBindingDescriptions = &bindingDescription;
  vertexInputInfo.vertexAttributeDescriptionCount =
      static_cast<uint32_t>(attributeDescriptions.size());
  vertexInputInfo.pVertexAttributeDescriptions = attributeDescriptions.data();

  VkPipelineInputAssemblyStateCreateInfo inputAssembly{};
  inputAssembly.sType =
      VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO;
  inputAssembly.topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
  inputAssembly.primitiveRestartEnable = VK_FALSE;

  // Viewport and scissor (dynamic)
  VkPipelineViewportStateCreateInfo viewportState{};
  viewportState.sType = VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO;
  viewportState.viewportCount = 1;
  viewportState.scissorCount = 1;

  VkPipelineRasterizationStateCreateInfo rasterizer{};
  rasterizer.sType = VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO;
  rasterizer.depthClampEnable = VK_FALSE;
  rasterizer.rasterizerDiscardEnable = VK_FALSE;
  rasterizer.polygonMode = VK_POLYGON_MODE_FILL;
  rasterizer.lineWidth = 1.0f;
  rasterizer.cullMode = VK_CULL_MODE_NONE; // No culling for outlines
  rasterizer.frontFace = VK_FRONT_FACE_COUNTER_CLOCKWISE;
  rasterizer.depthBiasEnable = VK_FALSE;

  VkPipelineMultisampleStateCreateInfo multisampling{};
  multisampling.sType =
      VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO;
  multisampling.sampleShadingEnable = VK_FALSE;
  multisampling.rasterizationSamples = m_msaaSamples;

  VkPipelineDepthStencilStateCreateInfo depthStencil{};
  depthStencil.sType =
      VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO;
  depthStencil.depthTestEnable = VK_FALSE; // Disable depth testing for outlines
  depthStencil.depthWriteEnable = VK_FALSE; // Don't write depth for outlines
  depthStencil.depthCompareOp = VK_COMPARE_OP_ALWAYS;
  depthStencil.depthBoundsTestEnable = VK_FALSE;
  depthStencil.stencilTestEnable = VK_FALSE;

  VkPipelineColorBlendAttachmentState colorBlendAttachment{};
  colorBlendAttachment.colorWriteMask =
      VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT |
      VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT;
  colorBlendAttachment.blendEnable = VK_TRUE;
  colorBlendAttachment.srcColorBlendFactor = VK_BLEND_FACTOR_SRC_ALPHA;
  colorBlendAttachment.dstColorBlendFactor =
      VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
  colorBlendAttachment.colorBlendOp = VK_BLEND_OP_ADD;
  colorBlendAttachment.srcAlphaBlendFactor = VK_BLEND_FACTOR_ONE;
  // Alpha is "over": what a pixel's coverage says, which an outdoor still
  // reads (docs/rendering/still-render.md#outdoors); no colour depends on it.
  colorBlendAttachment.dstAlphaBlendFactor =
      VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
  colorBlendAttachment.alphaBlendOp = VK_BLEND_OP_ADD;

  VkPipelineColorBlendStateCreateInfo colorBlending{};
  colorBlending.sType =
      VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO;
  colorBlending.logicOpEnable = VK_FALSE;
  colorBlending.attachmentCount = 1;
  colorBlending.pAttachments = &colorBlendAttachment;

  std::vector<VkDynamicState> dynamicStates = {VK_DYNAMIC_STATE_VIEWPORT,
                                               VK_DYNAMIC_STATE_SCISSOR};

  VkPipelineDynamicStateCreateInfo dynamicState{};
  dynamicState.sType = VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO;
  dynamicState.dynamicStateCount = static_cast<uint32_t>(dynamicStates.size());
  dynamicState.pDynamicStates = dynamicStates.data();

  // Per-mesh model matrix (A2.5): a vertex-stage push constant so each mesh
  // draws at its own transform instead of the shared UBO identity.
  VkPushConstantRange pushRange{};
  pushRange.stageFlags = VK_SHADER_STAGE_VERTEX_BIT;
  pushRange.offset = 0;
  pushRange.size = sizeof(glm::mat4);

  VkPipelineLayoutCreateInfo pipelineLayoutInfo{};
  pipelineLayoutInfo.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
  pipelineLayoutInfo.setLayoutCount = 1;
  pipelineLayoutInfo.pSetLayouts = &m_outlineDescriptorSetLayout;
  pipelineLayoutInfo.pushConstantRangeCount = 1;
  pipelineLayoutInfo.pPushConstantRanges = &pushRange;

  if (vkCreatePipelineLayout(m_device, &pipelineLayoutInfo, nullptr,
                             &m_outlinePipelineLayout) != VK_SUCCESS) {
    vkDestroyShaderModule(m_device, fragShaderModule, nullptr);
    vkDestroyShaderModule(m_device, vertShaderModule, nullptr);
    return false;
  }

  VkGraphicsPipelineCreateInfo pipelineInfo{};
  pipelineInfo.sType = VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO;
  pipelineInfo.stageCount = 2;
  pipelineInfo.pStages = shaderStages;
  pipelineInfo.pVertexInputState = &vertexInputInfo;
  pipelineInfo.pInputAssemblyState = &inputAssembly;
  pipelineInfo.pViewportState = &viewportState;
  pipelineInfo.pRasterizationState = &rasterizer;
  pipelineInfo.pMultisampleState = &multisampling;
  pipelineInfo.pDepthStencilState = &depthStencil;
  pipelineInfo.pColorBlendState = &colorBlending;
  pipelineInfo.pDynamicState = &dynamicState;
  pipelineInfo.layout = m_outlinePipelineLayout;
  pipelineInfo.renderPass = m_renderPass;
  pipelineInfo.subpass = 0;

  if (vkCreateGraphicsPipelines(m_device, VK_NULL_HANDLE, 1, &pipelineInfo,
                                nullptr, &m_outlinePipeline) != VK_SUCCESS) {
    vkDestroyShaderModule(m_device, fragShaderModule, nullptr);
    vkDestroyShaderModule(m_device, vertShaderModule, nullptr);
    return false;
  }
  vkutil::NameObject(m_device, m_outlinePipeline, "outline: edges");

  vkDestroyShaderModule(m_device, fragShaderModule, nullptr);
  vkDestroyShaderModule(m_device, vertShaderModule, nullptr);

  return true;
}

bool OutlineRenderer::CreateWireframePipeline() {
  VkShaderModule vertShaderModule =
      vkutil::LoadShaderModule(m_device, "wireframe_vert.spv");
  VkShaderModule fragShaderModule =
      vkutil::LoadShaderModule(m_device, "wireframe_frag.spv");
  if (vertShaderModule == VK_NULL_HANDLE ||
      fragShaderModule == VK_NULL_HANDLE) {
    vkDestroyShaderModule(m_device, fragShaderModule, nullptr);
    vkDestroyShaderModule(m_device, vertShaderModule, nullptr);
    return false;
  }

  VkPipelineShaderStageCreateInfo vertShaderStageInfo{};
  vertShaderStageInfo.sType =
      VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
  vertShaderStageInfo.stage = VK_SHADER_STAGE_VERTEX_BIT;
  vertShaderStageInfo.module = vertShaderModule;
  vertShaderStageInfo.pName = "main";

  VkPipelineShaderStageCreateInfo fragShaderStageInfo{};
  fragShaderStageInfo.sType =
      VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
  fragShaderStageInfo.stage = VK_SHADER_STAGE_FRAGMENT_BIT;
  fragShaderStageInfo.module = fragShaderModule;
  fragShaderStageInfo.pName = "main";

  VkPipelineShaderStageCreateInfo shaderStages[] = {vertShaderStageInfo,
                                                    fragShaderStageInfo};

  // Vertex input (same as outline)
  VkVertexInputBindingDescription bindingDescription{};
  bindingDescription.binding = 0;
  bindingDescription.stride = sizeof(Vertex3D);
  bindingDescription.inputRate = VK_VERTEX_INPUT_RATE_VERTEX;

  std::array<VkVertexInputAttributeDescription, 2> attributeDescriptions{};
  attributeDescriptions[0].binding = 0;
  attributeDescriptions[0].location = 0;
  attributeDescriptions[0].format = VK_FORMAT_R32G32B32_SFLOAT;
  attributeDescriptions[0].offset = offsetof(Vertex3D, position);

  attributeDescriptions[1].binding = 0;
  attributeDescriptions[1].location = 1;
  attributeDescriptions[1].format = VK_FORMAT_R32G32B32_SFLOAT;
  attributeDescriptions[1].offset = offsetof(Vertex3D, normal);

  VkPipelineVertexInputStateCreateInfo vertexInputInfo{};
  vertexInputInfo.sType =
      VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO;
  vertexInputInfo.vertexBindingDescriptionCount = 1;
  vertexInputInfo.pVertexBindingDescriptions = &bindingDescription;
  vertexInputInfo.vertexAttributeDescriptionCount =
      static_cast<uint32_t>(attributeDescriptions.size());
  vertexInputInfo.pVertexAttributeDescriptions = attributeDescriptions.data();

  VkPipelineInputAssemblyStateCreateInfo inputAssembly{};
  inputAssembly.sType =
      VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO;
  inputAssembly.topology =
      VK_PRIMITIVE_TOPOLOGY_LINE_LIST; // Lines for wireframe
  inputAssembly.primitiveRestartEnable = VK_FALSE;

  // Viewport and scissor (dynamic)
  VkPipelineViewportStateCreateInfo viewportState{};
  viewportState.sType = VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO;
  viewportState.viewportCount = 1;
  viewportState.scissorCount = 1;

  VkPipelineRasterizationStateCreateInfo rasterizer{};
  rasterizer.sType = VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO;
  rasterizer.depthClampEnable = VK_FALSE;
  rasterizer.rasterizerDiscardEnable = VK_FALSE;
  rasterizer.polygonMode = VK_POLYGON_MODE_LINE;
  rasterizer.lineWidth = 1.0f;
  rasterizer.cullMode = VK_CULL_MODE_NONE;
  rasterizer.frontFace = VK_FRONT_FACE_COUNTER_CLOCKWISE;
  rasterizer.depthBiasEnable = VK_TRUE;
  // Pull wireframe toward camera
  rasterizer.depthBiasConstantFactor = camdepth::kTowardCamera;
  rasterizer.depthBiasClamp = 0.0f;
  rasterizer.depthBiasSlopeFactor = camdepth::kTowardCamera;

  VkPipelineMultisampleStateCreateInfo multisampling{};
  multisampling.sType =
      VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO;
  multisampling.sampleShadingEnable = VK_FALSE;
  multisampling.rasterizationSamples = m_msaaSamples;

  VkPipelineDepthStencilStateCreateInfo depthStencil{};
  depthStencil.sType =
      VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO;
  depthStencil.depthTestEnable = VK_TRUE;
  depthStencil.depthWriteEnable = VK_FALSE;
  // Stricter depth test to hide back edges
  depthStencil.depthCompareOp = camdepth::kNearer;
  depthStencil.depthBoundsTestEnable = VK_FALSE;
  depthStencil.stencilTestEnable = VK_FALSE;

  VkPipelineColorBlendAttachmentState colorBlendAttachment{};
  colorBlendAttachment.colorWriteMask =
      VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT |
      VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT;
  colorBlendAttachment.blendEnable = VK_TRUE;
  colorBlendAttachment.srcColorBlendFactor = VK_BLEND_FACTOR_SRC_ALPHA;
  colorBlendAttachment.dstColorBlendFactor =
      VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
  colorBlendAttachment.colorBlendOp = VK_BLEND_OP_ADD;
  colorBlendAttachment.srcAlphaBlendFactor = VK_BLEND_FACTOR_ONE;
  // Alpha is "over": what a pixel's coverage says, which an outdoor still
  // reads (docs/rendering/still-render.md#outdoors); no colour depends on it.
  colorBlendAttachment.dstAlphaBlendFactor =
      VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
  colorBlendAttachment.alphaBlendOp = VK_BLEND_OP_ADD;

  VkPipelineColorBlendStateCreateInfo colorBlending{};
  colorBlending.sType =
      VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO;
  colorBlending.logicOpEnable = VK_FALSE;
  colorBlending.attachmentCount = 1;
  colorBlending.pAttachments = &colorBlendAttachment;

  // The line width is set per draw (RenderWireframes): a quick still widens
  // the lines with the image.
  std::vector<VkDynamicState> dynamicStates = {VK_DYNAMIC_STATE_VIEWPORT,
                                               VK_DYNAMIC_STATE_SCISSOR,
                                               VK_DYNAMIC_STATE_LINE_WIDTH};

  VkPipelineDynamicStateCreateInfo dynamicState{};
  dynamicState.sType = VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO;
  dynamicState.dynamicStateCount = static_cast<uint32_t>(dynamicStates.size());
  dynamicState.pDynamicStates = dynamicStates.data();

  VkPushConstantRange pushRange{}; // per-mesh model matrix (A2.5)
  pushRange.stageFlags = VK_SHADER_STAGE_VERTEX_BIT;
  pushRange.offset = 0;
  pushRange.size = sizeof(glm::mat4);

  VkPipelineLayoutCreateInfo pipelineLayoutInfo{};
  pipelineLayoutInfo.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
  pipelineLayoutInfo.setLayoutCount = 1;
  pipelineLayoutInfo.pSetLayouts = &m_wireframeDescriptorSetLayout;
  pipelineLayoutInfo.pushConstantRangeCount = 1;
  pipelineLayoutInfo.pPushConstantRanges = &pushRange;

  if (vkCreatePipelineLayout(m_device, &pipelineLayoutInfo, nullptr,
                             &m_wireframePipelineLayout) != VK_SUCCESS) {
    vkDestroyShaderModule(m_device, fragShaderModule, nullptr);
    vkDestroyShaderModule(m_device, vertShaderModule, nullptr);
    return false;
  }

  VkGraphicsPipelineCreateInfo pipelineInfo{};
  pipelineInfo.sType = VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO;
  pipelineInfo.stageCount = 2;
  pipelineInfo.pStages = shaderStages;
  pipelineInfo.pVertexInputState = &vertexInputInfo;
  pipelineInfo.pInputAssemblyState = &inputAssembly;
  pipelineInfo.pViewportState = &viewportState;
  pipelineInfo.pRasterizationState = &rasterizer;
  pipelineInfo.pMultisampleState = &multisampling;
  pipelineInfo.pDepthStencilState = &depthStencil;
  pipelineInfo.pColorBlendState = &colorBlending;
  pipelineInfo.pDynamicState = &dynamicState;
  pipelineInfo.layout = m_wireframePipelineLayout;
  pipelineInfo.renderPass = m_renderPass;
  pipelineInfo.subpass = 0;

  if (vkCreateGraphicsPipelines(m_device, VK_NULL_HANDLE, 1, &pipelineInfo,
                                nullptr, &m_wireframePipeline) != VK_SUCCESS) {
    vkDestroyShaderModule(m_device, fragShaderModule, nullptr);
    vkDestroyShaderModule(m_device, vertShaderModule, nullptr);
    return false;
  }
  vkutil::NameObject(m_device, m_wireframePipeline, "outline: wireframe");

  vkDestroyShaderModule(m_device, fragShaderModule, nullptr);
  vkDestroyShaderModule(m_device, vertShaderModule, nullptr);

  return true;
}

// Placeholder implementations for the remaining methods
bool OutlineRenderer::CreateUniformBuffers() {
  VkDeviceSize outlineBufferSize = sizeof(OutlineUniformBufferObject);
  VkDeviceSize wireframeBufferSize = sizeof(WireframeUniformBufferObject);

  m_outlineUniformBuffers.resize(MAX_FRAMES_IN_FLIGHT);
  m_outlineUniformBuffersMemory.resize(MAX_FRAMES_IN_FLIGHT);
  m_wireframeUniformBuffers.resize(MAX_FRAMES_IN_FLIGHT);
  m_wireframeUniformBuffersMemory.resize(MAX_FRAMES_IN_FLIGHT);

  const VkMemoryPropertyFlags hostVisible =
      VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT |
      VK_MEMORY_PROPERTY_HOST_COHERENT_BIT;
  for (size_t i = 0; i < MAX_FRAMES_IN_FLIGHT; i++) {
    if (!vkutil::CreateBuffer(m_device, m_physicalDevice, outlineBufferSize,
                              VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT, hostVisible,
                              m_outlineUniformBuffers[i],
                              m_outlineUniformBuffersMemory[i])) {
      return false;
    }
    if (!vkutil::CreateBuffer(m_device, m_physicalDevice, wireframeBufferSize,
                              VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT, hostVisible,
                              m_wireframeUniformBuffers[i],
                              m_wireframeUniformBuffersMemory[i])) {
      return false;
    }
  }

  return true;
}

bool OutlineRenderer::CreateDescriptorPool() {
  std::array<VkDescriptorPoolSize, 1> poolSizes{};
  poolSizes[0].type = VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER;
  poolSizes[0].descriptorCount =
      static_cast<uint32_t>(MAX_FRAMES_IN_FLIGHT * 2); // outline + wireframe

  VkDescriptorPoolCreateInfo poolInfo{};
  poolInfo.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
  poolInfo.poolSizeCount = static_cast<uint32_t>(poolSizes.size());
  poolInfo.pPoolSizes = poolSizes.data();
  poolInfo.maxSets = static_cast<uint32_t>(MAX_FRAMES_IN_FLIGHT * 2);

  return vkCreateDescriptorPool(m_device, &poolInfo, nullptr,
                                &m_descriptorPool) == VK_SUCCESS;
}

bool OutlineRenderer::CreateDescriptorSets() {
  // Create outline descriptor sets
  std::vector<VkDescriptorSetLayout> outlineLayouts(
      MAX_FRAMES_IN_FLIGHT, m_outlineDescriptorSetLayout);
  VkDescriptorSetAllocateInfo outlineAllocInfo{};
  outlineAllocInfo.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
  outlineAllocInfo.descriptorPool = m_descriptorPool;
  outlineAllocInfo.descriptorSetCount =
      static_cast<uint32_t>(MAX_FRAMES_IN_FLIGHT);
  outlineAllocInfo.pSetLayouts = outlineLayouts.data();

  m_outlineDescriptorSets.resize(MAX_FRAMES_IN_FLIGHT);
  if (vkAllocateDescriptorSets(m_device, &outlineAllocInfo,
                               m_outlineDescriptorSets.data()) != VK_SUCCESS) {
    return false;
  }

  // Create wireframe descriptor sets
  std::vector<VkDescriptorSetLayout> wireframeLayouts(
      MAX_FRAMES_IN_FLIGHT, m_wireframeDescriptorSetLayout);
  VkDescriptorSetAllocateInfo wireframeAllocInfo{};
  wireframeAllocInfo.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
  wireframeAllocInfo.descriptorPool = m_descriptorPool;
  wireframeAllocInfo.descriptorSetCount =
      static_cast<uint32_t>(MAX_FRAMES_IN_FLIGHT);
  wireframeAllocInfo.pSetLayouts = wireframeLayouts.data();

  m_wireframeDescriptorSets.resize(MAX_FRAMES_IN_FLIGHT);
  if (vkAllocateDescriptorSets(m_device, &wireframeAllocInfo,
                               m_wireframeDescriptorSets.data()) !=
      VK_SUCCESS) {
    return false;
  }

  // Update descriptor sets
  for (size_t i = 0; i < MAX_FRAMES_IN_FLIGHT; i++) {
    // Outline
    VkDescriptorBufferInfo outlineBufferInfo{};
    outlineBufferInfo.buffer = m_outlineUniformBuffers[i];
    outlineBufferInfo.offset = 0;
    outlineBufferInfo.range = sizeof(OutlineUniformBufferObject);

    VkWriteDescriptorSet outlineDescriptorWrite{};
    outlineDescriptorWrite.sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
    outlineDescriptorWrite.dstSet = m_outlineDescriptorSets[i];
    outlineDescriptorWrite.dstBinding = 0;
    outlineDescriptorWrite.dstArrayElement = 0;
    outlineDescriptorWrite.descriptorType = VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER;
    outlineDescriptorWrite.descriptorCount = 1;
    outlineDescriptorWrite.pBufferInfo = &outlineBufferInfo;

    // Wireframe
    VkDescriptorBufferInfo wireframeBufferInfo{};
    wireframeBufferInfo.buffer = m_wireframeUniformBuffers[i];
    wireframeBufferInfo.offset = 0;
    wireframeBufferInfo.range = sizeof(WireframeUniformBufferObject);

    VkWriteDescriptorSet wireframeDescriptorWrite{};
    wireframeDescriptorWrite.sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
    wireframeDescriptorWrite.dstSet = m_wireframeDescriptorSets[i];
    wireframeDescriptorWrite.dstBinding = 0;
    wireframeDescriptorWrite.dstArrayElement = 0;
    wireframeDescriptorWrite.descriptorType = VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER;
    wireframeDescriptorWrite.descriptorCount = 1;
    wireframeDescriptorWrite.pBufferInfo = &wireframeBufferInfo;

    std::array<VkWriteDescriptorSet, 2> descriptorWrites = {
        outlineDescriptorWrite, wireframeDescriptorWrite};
    vkUpdateDescriptorSets(m_device,
                           static_cast<uint32_t>(descriptorWrites.size()),
                           descriptorWrites.data(), 0, nullptr);
  }

  return true;
}

// Utility function implementations will be added in the next part...
uint32_t OutlineRenderer::CreateAsset(const std::vector<Vertex3D>& vertices,
                                      const std::vector<uint32_t>& indices) {
  // Precompute edge adjacency once PER SHAPE; classification per view is then
  // a flat pass (see OutlineEdges.h). It used to run per instance, which is
  // the same answer computed once per placement of the same part.
  return CreateAsset(vertices, indices,
                     outline::BuildEdgeAdjacency(
                         vertices.empty() ? nullptr : &vertices[0].position,
                         vertices.size(), sizeof(Vertex3D), indices.data(),
                         indices.size(), 0.5f,
                         vertices.empty() ? nullptr : &vertices[0].normal));
}

uint32_t OutlineRenderer::CreateAsset(const std::vector<Vertex3D>& vertices,
                                      const std::vector<uint32_t>& indices,
                                      outline::EdgeAdjacency adjacency) {
  auto asset = std::make_unique<OutlineAsset>();
  asset->vertexCount = static_cast<uint32_t>(vertices.size());
  asset->indexCount = static_cast<uint32_t>(indices.size());

  // Both uploads used to drop the result — the VkBuffer-returning CreateBuffer
  // threw on failure, so nothing here checked, and a throw from inside AddMesh
  // would have unwound through the render loop. 0 is already this class's
  // invalid id (ids start at 1), so failure is reportable in the return.
  // Batched when a bulk build is in progress (BeginAssetBatch), one-shot
  // otherwise. StagingBatch nulls both out-handles on every failure path, so
  // the checked-return property this lambda was written for still holds.
  vkutil::StagingBatch oneShot(m_device, m_physicalDevice, m_commandPool,
                               m_graphicsQueue);
  vkutil::StagingBatch& batch = m_assetBatch ? *m_assetBatch : oneShot;
  auto uploadViaStaging = [&](VkDeviceSize size, const void* src,
                              VkBufferUsageFlags usage, VkBuffer& outBuffer,
                              vkutil::PooledMemory& outMemory) {
    return batch.Upload(size, src, usage, m_bufferPool, outBuffer, outMemory);
  };

  const VkDeviceSize vertexBufferSize = sizeof(Vertex3D) * vertices.size();
  const VkDeviceSize indexBufferSize = sizeof(uint32_t) * indices.size();
  if (vertexBufferSize == 0 || indexBufferSize == 0)
    return 0;

  if (!uploadViaStaging(vertexBufferSize, vertices.data(),
                        VK_BUFFER_USAGE_VERTEX_BUFFER_BIT, asset->vertexBuffer,
                        asset->vertexBufferMemory) ||
      !uploadViaStaging(indexBufferSize, indices.data(),
                        VK_BUFFER_USAGE_INDEX_BUFFER_BIT, asset->indexBuffer,
                        asset->indexBufferMemory)) {
    LOG_ERROR("OutlineRenderer: asset upload failed ({} vertices, {} indices)",
              vertices.size(), indices.size());
    // Flush first: a batch may hold a copy recorded against the buffer that
    // DID succeed, and freeing a pending transfer's destination is a
    // use-after-free once it executes.
    batch.Flush();
    m_bufferPool.DestroyBuffer(asset->vertexBuffer, asset->vertexBufferMemory);
    m_bufferPool.DestroyBuffer(asset->indexBuffer, asset->indexBufferMemory);
    return 0;
  }

  asset->adjacency = std::move(adjacency);

  const uint32_t assetId = m_nextAssetId++;
  m_assets.push_back(std::move(asset));
  m_assetSerial++;
  LOG_DEBUG("OutlineRenderer: asset {} with {} vertices, {} static edge "
            "indices, {} silhouette candidates",
            assetId, vertices.size(),
            m_assets.back()->adjacency.staticIndices.size(),
            m_assets.back()->adjacency.smoothEdges.size());
  return assetId;
}

uint32_t OutlineRenderer::AddInstance(uint32_t assetId,
                                      const glm::mat4& transform) {
  if (AssetSlot(assetId) == SIZE_MAX || !m_assets[AssetSlot(assetId)])
    return 0;
  OutlineAsset& asset = *m_assets[AssetSlot(assetId)];

  auto mesh = std::make_unique<OutlineMesh>();
  mesh->assetId = assetId;
  mesh->transform = transform;
  mesh->edgeIndices = asset.adjacency.staticIndices;
  mesh->staticIndexCount = static_cast<uint32_t>(mesh->edgeIndices.size());
  asset.refCount++;

  // Slot buffers are created ON DEMAND (EnsureEdgeBuffer, in the upload
  // path), not one per slot here: there are kMaxFramesInFlight slots for
  // capacity, but a real swapchain only ever touches 2-3 of them, and this
  // runs per INSTANCE — eagerly filling all eight would multiply the index
  // memory of a large assembly for slots nothing will ever bind.
  m_silhouettesDirty = true;

  // Ids stay dense and 1-based: a removed instance leaves a null hole rather
  // than shifting everyone after it.
  const uint32_t meshId = m_nextMeshId++;
  m_meshes.Add(meshId, std::move(mesh));
  return meshId;
}

uint32_t OutlineRenderer::AddMesh(const std::vector<Vertex3D>& vertices,
                                  const std::vector<uint32_t>& indices) {
  const uint32_t assetId = CreateAsset(vertices, indices);
  if (assetId == 0)
    return 0;
  return AddInstance(assetId);
}

size_t OutlineRenderer::AssetBytes(uint32_t assetId) const {
  const size_t slot = AssetSlot(assetId);
  if (slot == SIZE_MAX || !m_assets[slot])
    return 0;
  const OutlineAsset& a = *m_assets[slot];
  return sizeof(OutlineAsset) + a.vertexBufferMemory.size +
         a.indexBufferMemory.size + outline::AdjacencyBytes(a.adjacency);
}

size_t OutlineRenderer::AssetCount() const {
  size_t n = 0;
  for (const auto& asset : m_assets)
    if (asset)
      n++;
  return n;
}

size_t OutlineRenderer::MeshCount() const {
  size_t n = 0;
  for (const auto& mesh : m_meshes)
    if (mesh)
      n++;
  return n;
}

OutlineRenderer::OutlineAsset*
OutlineRenderer::AssetOf(const OutlineMesh& mesh) {
  if (AssetSlot(mesh.assetId) == SIZE_MAX)
    return nullptr;
  return m_assets[AssetSlot(mesh.assetId)].get();
}

const OutlineRenderer::OutlineAsset*
OutlineRenderer::AssetOf(const OutlineMesh& mesh) const {
  if (AssetSlot(mesh.assetId) == SIZE_MAX)
    return nullptr;
  return m_assets[AssetSlot(mesh.assetId)].get();
}

void OutlineRenderer::NoteCamera(const glm::mat4& view) {
  const glm::mat4 prevView = m_lastView;
  m_lastView = view;

  // Extract camera position from view matrix
  glm::mat4 invView = glm::inverse(view);
  glm::vec3 newCameraPosition = glm::vec3(invView[3]);

  // A significant move restarts the settle clock; silhouettes reclassify
  // once the camera has been still for silhouetteSettleMs (RefreshSilhouettes
  // via UpdateUniformBuffers). Static feature/boundary edges draw throughout.
  float cameraMoveDistance = glm::length(newCameraPosition - m_cameraPosition);
  float viewChangeAmount = glm::length(glm::vec3(view[0] - prevView[0]));

  if (cameraMoveDistance > 0.05f || viewChangeAmount > 0.05f) {
    m_lastCameraMove = std::chrono::steady_clock::now();
    m_silhouettesDirty = true;
  }

  m_cameraPosition = newCameraPosition;
}

void OutlineRenderer::WaitDeviceIdleOnce() {
  if (m_deviceIdle || m_device == VK_NULL_HANDLE)
    return;
  vkDeviceWaitIdle(m_device);
  m_deviceIdle = true;
}

void OutlineRenderer::Render(VkCommandBuffer commandBuffer,
                             uint32_t currentFrame, const SceneView& view) {
  // Before anything can return: the camera is tracked whether or not there
  // is anything to outline, so the first draw after a mesh arrives does not
  // read a stale camera as a move.
  NoteCamera(view.view);
  if (m_settleNextRender) {
    m_lastCameraMove = {};
    m_settleNextRender = false;
  }
  // Never draw from an asset whose staging copy has not executed (see
  // MeshRenderer::Render).
  EndAssetBatch();
  // Anything recorded here can reference a mesh's buffers next frame, so the
  // batch guarantee ends at the first recorded draw.
  m_deviceIdle = false;
  if (!m_isInitialized || m_settings.mode == OutlineMode::NONE ||
      m_meshes.empty()) {
    return;
  }

  // Per-frame resources are sized to MAX_FRAMES_IN_FLIGHT, but the caller
  // passes the swapchain image index (0..ImageCount-1), which exceeds that on
  // a >2-image swapchain. Wrap to stay in bounds (matches SSAORenderer); the
  // raw index overruns the uniform-buffer/descriptor-set arrays otherwise.
  // One slot per swapchain image, indexed directly (FramesInFlight.h).
  const uint32_t frame = render::FrameSlot(currentFrame, "OutlineRenderer");

  // Update uniform buffers for current frame
  UpdateUniformBuffers(frame, view);

  // Render based on mode
  switch (m_settings.mode) {
  case OutlineMode::EDGES:
  case OutlineMode::SILHOUETTE:
    RenderOutlines(commandBuffer, frame, view);
    break;

  case OutlineMode::WIREFRAME:
    RenderWireframes(commandBuffer, frame, view);
    break;

  default:
    break;
  }
}

void OutlineRenderer::HashContent(render::FrameKey& key) const {
  // Render flushes an open batch, and runs a silhouette pass that is due or
  // drops to the static edges while the camera moves: either draws edges
  // the last frame did not, which only Render can work out.
  if (m_assetBatch || m_settleNextRender ||
      (m_silhouettesDirty && m_settings.mode != OutlineMode::NONE &&
       !m_meshes.empty()))
    key.Unique();
  key.Pod(m_assetSerial);
  key.Pod(m_silhouettesShown);
  key.Pod(m_settings.mode);
  key.Pod(m_settings.outlineColor);
  key.Pod(m_settings.wireframeColor);
  key.Pod(m_settings.outlineWidth);
  key.Pod(m_settings.lineWidth);
  key.Pod(m_settings.rasterLineWidth);
  key.Pod(m_settings.enableDepthTest);
  key.Pod(m_settings.enableBlending);
  key.Pod(m_settings.liveSilhouettes);
  key.Pod(m_meshes.size());
  for (const auto& mesh : m_meshes) {
    if (!mesh) {
      key.Pod(uint32_t{0});
      continue;
    }
    key.Pod(mesh->assetId);
    key.Pod(mesh->transform);
    key.Pod(mesh->visible);
    // The edge list is rewritten in place (silhouettes, static edges); its
    // version moves with each rewrite.
    key.Pod(mesh->edgeVersion);
    key.Pod(mesh->edgeIndices.size());
  }
}

// Rest of utility functions (same as in MeshRenderer/RayTracingRenderer)

// Placeholder implementations for interface methods
void OutlineRenderer::UpdateMesh(uint32_t meshId,
                                 const std::vector<Vertex3D>& vertices,
                                 const std::vector<uint32_t>& indices) {
  // Placeholder
}

void OutlineRenderer::BeginAssetBatch() {
  if (m_assetBatch || m_device == VK_NULL_HANDLE)
    return;
  m_assetBatch = std::make_unique<vkutil::StagingBatch>(
      m_device, m_physicalDevice, m_commandPool, m_graphicsQueue,
      &m_stagingArena);
}

void OutlineRenderer::EndAssetBatch() {
  if (!m_assetBatch)
    return;
  m_assetBatch->Flush();
  m_assetBatch.reset();
}

void OutlineRenderer::RetainAsset(uint32_t assetId) {
  if (AssetSlot(assetId) == SIZE_MAX || !m_assets[AssetSlot(assetId)])
    return;
  m_assets[AssetSlot(assetId)]->refCount++;
}

void OutlineRenderer::ReleaseAsset(uint32_t assetId) {
  if (AssetSlot(assetId) == SIZE_MAX || !m_assets[AssetSlot(assetId)])
    return;
  OutlineAsset& asset = *m_assets[AssetSlot(assetId)];
  if (asset.refCount <= 0)
    return;
  if (--asset.refCount <= 0) {
    // Same batched wait as RemoveMesh: an in-flight frame may still hold
    // these buffers.
    WaitDeviceIdleOnce();
    m_bufferPool.DestroyBuffer(asset.vertexBuffer, asset.vertexBufferMemory);
    m_bufferPool.DestroyBuffer(asset.indexBuffer, asset.indexBufferMemory);
    m_assets[AssetSlot(assetId)].reset();
    m_assetSerial++;
  }
}

void OutlineRenderer::RemoveMesh(uint32_t meshId) {
  OutlineMesh* mesh = MeshOf(meshId);
  if (!mesh)
    return;

  // Wait before freeing buffers an in-flight frame may still reference —
  // once per batch of removals, not once per mesh (see m_deviceIdle).
  WaitDeviceIdleOnce();

  // The shape's buffers go when the LAST placement of it does, exactly as
  // MeshRenderer's assets do.
  if (OutlineAsset* asset = AssetOf(*mesh); asset && --asset->refCount <= 0) {
    m_bufferPool.DestroyBuffer(asset->vertexBuffer, asset->vertexBufferMemory);
    m_bufferPool.DestroyBuffer(asset->indexBuffer, asset->indexBufferMemory);
    m_assets[AssetSlot(mesh->assetId)].reset();
    m_assetSerial++;
  }
  for (int f = 0; f < MAX_FRAMES_IN_FLIGHT; ++f) {
    m_bufferPool.DestroyBuffer(mesh->edgeIndexBuffers[f],
                               mesh->edgeIndexBufferMemory[f]);
    mesh->edgeIndexMapped[f] = nullptr;
  }
  m_meshes.Remove(meshId);
}

uint32_t OutlineRenderer::AssetIdOf(uint32_t meshId) const {
  const OutlineMesh* mesh = MeshOf(meshId);
  return mesh ? mesh->assetId : 0;
}

void OutlineRenderer::SetMeshTransform(uint32_t meshId,
                                       const glm::mat4& transform) {
  if (OutlineMesh* mesh = MeshOf(meshId)) {
    if (mesh->transform != transform) {
      mesh->transform = transform;
      // Silhouettes are classified in mesh-local space against a transformed
      // camera, so a moved occurrence needs a fresh pass.
      m_silhouettesDirty = true;
    }
  }
}

void OutlineRenderer::SetMeshVisible(uint32_t meshId, bool visible) {
  if (OutlineMesh* mesh = MeshOf(meshId))
    mesh->visible = visible;
}

void OutlineRenderer::EnsureEdgeBuffer(OutlineMesh& mesh, uint32_t slot) {
  if (mesh.edgeIndexBuffers[slot] != VK_NULL_HANDLE)
    return;
  const OutlineAsset* asset = AssetOf(mesh);
  if (asset == nullptr)
    return;
  const VkDeviceSize bytes =
      sizeof(uint32_t) * asset->adjacency.MaxIndexCount();
  if (bytes == 0)
    return;
  if (!m_bufferPool.CreateBuffer(bytes, VK_BUFFER_USAGE_INDEX_BUFFER_BIT,
                                 VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT |
                                     VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
                                 mesh.edgeIndexBuffers[slot],
                                 mesh.edgeIndexBufferMemory[slot])) {
    LOG_ERROR("OutlineRenderer: edge index buffer alloc failed ({} bytes)",
              bytes);
    return; // left null; the draw path skips a slot with no buffer
  }
  // The block is mapped for its whole life; this is a pointer into it.
  mesh.edgeIndexMapped[slot] = mesh.edgeIndexBufferMemory[slot].mapped;
  // Nothing uploaded into it yet; the caller's version check fills it.
  mesh.uploadedVersion[slot] = 0;
  mesh.uploadedIndexCount[slot] = 0;
}

void OutlineRenderer::DropToStaticEdges() {
  for (auto& mesh : m_meshes) {
    if (mesh && mesh->edgeIndices.size() != mesh->staticIndexCount) {
      mesh->edgeIndices.resize(mesh->staticIndexCount);
      mesh->edgeVersion++;
    }
  }
  m_silhouettesShown = false;
}

void OutlineRenderer::RefreshSilhouettes() {
  const auto t0 = std::chrono::steady_clock::now();
  size_t meshCount = 0;
  size_t silhouetteIndices = 0;
  for (auto& mesh : m_meshes) {
    const OutlineAsset* asset = mesh ? AssetOf(*mesh) : nullptr;
    if (!asset || asset->adjacency.smoothEdges.empty()) {
      // Nothing view-dependent; the static prefix (already in edgeIndices)
      // is the whole wireframe.
      continue;
    }
    mesh->edgeIndices.resize(mesh->staticIndexCount);
    const glm::vec3 cameraLocal = glm::vec3(glm::inverse(mesh->transform) *
                                            glm::vec4(m_cameraPosition, 1.0f));
    outline::AppendSilhouetteIndices(asset->adjacency, cameraLocal,
                                     m_silhouetteScratch, mesh->edgeIndices);
    mesh->edgeVersion++;
    meshCount++;
    silhouetteIndices += mesh->edgeIndices.size() - mesh->staticIndexCount;
  }
  m_silhouettesShown = true;
  m_silhouettesDirty = false;

  const auto elapsed = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - t0);
  LOG_DEBUG("OutlineRenderer: silhouette pass: {} meshes, {} silhouette "
            "indices, {:.2f} ms",
            meshCount, silhouetteIndices, elapsed.count());
}

void OutlineRenderer::UpdateUniformBuffers(uint32_t currentFrame,
                                           const SceneView& view) {
  // Wireframe edge policy: while the camera moves, only the static
  // feature/boundary prefix draws; silhouettes are reclassified in one flat
  // pass once it has settled (or every change with liveSilhouettes).
  using clock = std::chrono::steady_clock;
  const bool settled = m_settings.liveSilhouettes ||
                       clock::now() - m_lastCameraMove >=
                           std::chrono::duration_cast<clock::duration>(
                               std::chrono::duration<float, std::milli>(
                                   m_settings.silhouetteSettleMs));

  if (!settled && m_silhouettesShown)
    DropToStaticEdges();
  if (settled && m_silhouettesDirty)
    RefreshSilhouettes();

  // Upload this frame slot's edge buffer where its content is stale. The
  // frame loop has already fence-waited this slot, so writing the mapped
  // buffer here cannot race an in-flight read.
  for (auto& mesh : m_meshes) {
    if (mesh)
      EnsureEdgeBuffer(*mesh, currentFrame);
    if (mesh && mesh->edgeIndexBuffers[currentFrame] != VK_NULL_HANDLE &&
        mesh->uploadedVersion[currentFrame] != mesh->edgeVersion) {
      memcpy(mesh->edgeIndexMapped[currentFrame], mesh->edgeIndices.data(),
             mesh->edgeIndices.size() * sizeof(uint32_t));
      mesh->uploadedIndexCount[currentFrame] =
          static_cast<uint32_t>(mesh->edgeIndices.size());
      mesh->uploadedVersion[currentFrame] = mesh->edgeVersion;
    }
  }

  // We need to update uniform buffer for each mesh individually, but for now
  // use identity
  // TODO: This should be updated per-mesh in the render loop
  glm::mat4 model = glm::mat4(1.0f);

  // Update outline uniform buffer
  OutlineUniformBufferObject outlineUBO{};
  outlineUBO.model = model;
  outlineUBO.view = view.view;
  outlineUBO.proj = view.proj;
  outlineUBO.viewPos = glm::vec4(m_cameraPosition, 1.0f);
  outlineUBO.outlineColor = m_settings.outlineColor;
  outlineUBO.outlineWidth = m_settings.outlineWidth;

  void* data;
  vkMapMemory(m_device, m_outlineUniformBuffersMemory[currentFrame], 0,
              sizeof(outlineUBO), 0, &data);
  memcpy(data, &outlineUBO, sizeof(outlineUBO));
  vkUnmapMemory(m_device, m_outlineUniformBuffersMemory[currentFrame]);

  // Update wireframe uniform buffer
  WireframeUniformBufferObject wireframeUBO{};
  wireframeUBO.model = model;
  for (int i = 0; i < kMaxClipPlanes; i++)
    wireframeUBO.clipPlanes[i] = view.clips[static_cast<size_t>(i)];
  wireframeUBO.view = view.view;
  wireframeUBO.proj = view.proj;
  wireframeUBO.viewPos = glm::vec4(m_cameraPosition, 1.0f);
  wireframeUBO.wireframeColor = m_settings.wireframeColor;
  // A line thinner than the narrowest the device draws is drawn that wide at
  // the coverage the thinner one would have had.
  if (m_settings.rasterLineWidth < m_minLineWidth)
    wireframeUBO.wireframeColor.a *=
        std::max(m_settings.rasterLineWidth, 0.0f) / m_minLineWidth;
  wireframeUBO.lineWidth = m_settings.lineWidth;

  vkMapMemory(m_device, m_wireframeUniformBuffersMemory[currentFrame], 0,
              sizeof(wireframeUBO), 0, &data);
  memcpy(data, &wireframeUBO, sizeof(wireframeUBO));
  vkUnmapMemory(m_device, m_wireframeUniformBuffersMemory[currentFrame]);
}

void OutlineRenderer::RenderOutlines(VkCommandBuffer commandBuffer,
                                     uint32_t currentFrame,
                                     const SceneView& view) {
  vkCmdBindPipeline(commandBuffer, VK_PIPELINE_BIND_POINT_GRAPHICS,
                    m_outlinePipeline);

  // Set dynamic viewport and scissor
  const VkViewport viewport = ViewportOf(view);
  vkCmdSetViewport(commandBuffer, 0, 1, &viewport);
  const VkRect2D scissor = ScissorOf(view);
  vkCmdSetScissor(commandBuffer, 0, 1, &scissor);

  vkCmdBindDescriptorSets(commandBuffer, VK_PIPELINE_BIND_POINT_GRAPHICS,
                          m_outlinePipelineLayout, 0, 1,
                          &m_outlineDescriptorSets[currentFrame], 0, nullptr);

  for (const auto& mesh : m_meshes) {
    const OutlineAsset* asset =
        mesh && mesh->visible ? AssetOf(*mesh) : nullptr;
    if (asset && asset->vertexBuffer != VK_NULL_HANDLE &&
        asset->indexBuffer != VK_NULL_HANDLE) {
      vkCmdPushConstants(commandBuffer, m_outlinePipelineLayout,
                         VK_SHADER_STAGE_VERTEX_BIT, 0, sizeof(glm::mat4),
                         &mesh->transform); // per-instance model (A2.5)
      VkBuffer vertexBuffers[] = {asset->vertexBuffer};
      VkDeviceSize offsets[] = {0};
      vkCmdBindVertexBuffers(commandBuffer, 0, 1, vertexBuffers, offsets);
      vkCmdBindIndexBuffer(commandBuffer, asset->indexBuffer, 0,
                           VK_INDEX_TYPE_UINT32);
      vkCmdDrawIndexed(commandBuffer, asset->indexCount, 1, 0, 0, 0);
    }
  }
}

void OutlineRenderer::RenderWireframes(VkCommandBuffer commandBuffer,
                                       uint32_t currentFrame,
                                       const SceneView& view) {
  vkCmdBindPipeline(commandBuffer, VK_PIPELINE_BIND_POINT_GRAPHICS,
                    m_wireframePipeline);

  // Set dynamic viewport and scissor
  const VkViewport viewport = ViewportOf(view);
  vkCmdSetViewport(commandBuffer, 0, 1, &viewport);
  const VkRect2D scissor = ScissorOf(view);
  vkCmdSetScissor(commandBuffer, 0, 1, &scissor);

  vkCmdSetLineWidth(commandBuffer, std::clamp(m_settings.rasterLineWidth,
                                              m_minLineWidth, m_maxLineWidth));

  vkCmdBindDescriptorSets(commandBuffer, VK_PIPELINE_BIND_POINT_GRAPHICS,
                          m_wireframePipelineLayout, 0, 1,
                          &m_wireframeDescriptorSets[currentFrame], 0, nullptr);

  for (const auto& mesh : m_meshes) {
    const OutlineAsset* asset =
        mesh && mesh->visible ? AssetOf(*mesh) : nullptr;
    if (asset && asset->vertexBuffer != VK_NULL_HANDLE &&
        mesh->edgeIndexBuffers[currentFrame] != VK_NULL_HANDLE &&
        mesh->uploadedIndexCount[currentFrame] > 0) {
      vkCmdPushConstants(commandBuffer, m_wireframePipelineLayout,
                         VK_SHADER_STAGE_VERTEX_BIT, 0, sizeof(glm::mat4),
                         &mesh->transform); // per-instance model (A2.5)
      VkBuffer vertexBuffers[] = {asset->vertexBuffer};
      VkDeviceSize offsets[] = {0};
      vkCmdBindVertexBuffers(commandBuffer, 0, 1, vertexBuffers, offsets);
      // Bind this frame slot's buffer and draw exactly what was uploaded to
      // it — the CPU-side list may already be newer.
      vkCmdBindIndexBuffer(commandBuffer, mesh->edgeIndexBuffers[currentFrame],
                           0, VK_INDEX_TYPE_UINT32);
      vkCmdDrawIndexed(commandBuffer, mesh->uploadedIndexCount[currentFrame], 1,
                       0, 0, 0);
    }
  }
}