// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "render/Screenshot.h"
#include "render/DepthState.h"

#include "render/PngEncode.h"
#include "render/VulkanCommon.h"

#include "common/Logger.h"
#include "core/Parallel.h"

// The ImGui test engine's capture tool writes its PNGs through stb; its copy
// is compiled here (CMakeLists.txt). Ours go through render/PngEncode.
#define STB_IMAGE_WRITE_IMPLEMENTATION
#include "thirdparty/stb_image_write.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <vector>

void MeasureFrame(const std::vector<uint8_t>& rgb, uint32_t width,
                  uint32_t height, FrameStats* stats) {
  // ~10k samples over the requested rect (the viewport): enough for a
  // stable modal-color fraction and a hash that changes when anything
  // visible changes.
  int rx = stats->x, ry = stats->y, rw = stats->w, rh = stats->h;
  if (rw <= 0 || rh <= 0) {
    rx = ry = 0;
    rw = static_cast<int>(width);
    rh = static_cast<int>(height);
  }
  rx = std::clamp(rx, 0, static_cast<int>(width) - 1);
  ry = std::clamp(ry, 0, static_cast<int>(height) - 1);
  rw = std::clamp(rw, 1, static_cast<int>(width) - rx);
  rh = std::clamp(rh, 1, static_cast<int>(height) - ry);
  const size_t total = size_t(rw) * rh;
  const size_t stride = std::max<size_t>(1, total / 10000);
  std::vector<uint32_t> counts(1u << 15, 0);
  uint32_t modal = 0;
  uint64_t h = 1469598103934665603ull;
  size_t sampled = 0;
  for (size_t s = 0; s < total; s += stride, sampled++) {
    const size_t i = (size_t(ry) + s / rw) * width + rx + s % rw;
    const uint8_t r = rgb[i * 3 + 0], g = rgb[i * 3 + 1], b = rgb[i * 3 + 2];
    const uint32_t bucket =
        (uint32_t(r >> 3) << 10) | (uint32_t(g >> 3) << 5) | uint32_t(b >> 3);
    modal = std::max(modal, ++counts[bucket]);
    for (const uint8_t c : {r, g, b}) {
      h ^= c;
      h *= 1099511628211ull;
    }
  }
  stats->dominantFraction = sampled ? float(modal) / sampled : 0.0f;
  stats->hash = h;
}

bool CaptureScreenshot(
    VkDevice device, VkPhysicalDevice physicalDevice, VkQueue queue,
    VkCommandPool commandPool, VkRenderPass renderPass, VkFormat format,
    uint32_t width, uint32_t height, const VkClearValue& clearValue,
    const std::function<void(VkCommandBuffer)>& recordScene,
    const std::string& outputPath, std::string* error,
    VkSampleCountFlagBits samples,
    const std::function<void(VkCommandBuffer)>& recordPrepass,
    FrameStats* stats, VkImageLayout colorFinalLayout, uint32_t repeat,
    const std::function<void()>& afterEachSubmit,
    std::vector<uint8_t>* pixelsOut, std::vector<uint8_t>* alphaOut) {
  auto fail = [&](const char* what) {
    if (error)
      *error = what;
    LOG_ERROR("Screenshot failed: {}", what);
    return false;
  };
  const bool msaa = samples != VK_SAMPLE_COUNT_1_BIT;

  // Offscreen color target we are allowed to copy from
  VkImageCreateInfo imageInfo{VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO};
  imageInfo.imageType = VK_IMAGE_TYPE_2D;
  imageInfo.format = format;
  imageInfo.extent = {width, height, 1};
  imageInfo.mipLevels = 1;
  imageInfo.arrayLayers = 1;
  imageInfo.samples = VK_SAMPLE_COUNT_1_BIT;
  imageInfo.tiling = VK_IMAGE_TILING_OPTIMAL;
  imageInfo.usage =
      VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT;
  imageInfo.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;

  VkImage image = VK_NULL_HANDLE;
  if (vkCreateImage(device, &imageInfo, nullptr, &image) != VK_SUCCESS)
    return fail("vkCreateImage");

  VkDeviceMemory imageMemory = VK_NULL_HANDLE;
  if (!vkutil::AllocateImageMemory(device, physicalDevice, image,
                                   VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT,
                                   imageMemory)) {
    vkDestroyImage(device, image, nullptr);
    return fail("image memory allocation");
  }
  vkutil::NameObject(device, image, "capture: colour");
  // AllocateImageMemory binds it: a second bind is VUID-vkBindImageMemory-
  // image-07460, which validation reported on every capture.

  VkImageViewCreateInfo viewInfo{VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO};
  viewInfo.image = image;
  viewInfo.viewType = VK_IMAGE_VIEW_TYPE_2D;
  viewInfo.format = format;
  viewInfo.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
  VkImageView view = VK_NULL_HANDLE;
  vkCreateImageView(device, &viewInfo, nullptr, &view);

  // Transient depth attachment to match the color+depth render pass.
  VkImageCreateInfo depthInfo{VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO};
  depthInfo.imageType = VK_IMAGE_TYPE_2D;
  depthInfo.format = VK_FORMAT_D32_SFLOAT;
  depthInfo.extent = {width, height, 1};
  depthInfo.mipLevels = 1;
  depthInfo.arrayLayers = 1;
  depthInfo.samples = samples;
  depthInfo.tiling = VK_IMAGE_TILING_OPTIMAL;
  depthInfo.usage = VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT;
  VkImage depthImage = VK_NULL_HANDLE;
  vkCreateImage(device, &depthInfo, nullptr, &depthImage);
  vkutil::NameObject(device, depthImage, "capture: depth");
  VkDeviceMemory depthMemory = VK_NULL_HANDLE;
  vkutil::AllocateImageMemory(device, physicalDevice, depthImage,
                              VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT, depthMemory);
  VkImageViewCreateInfo depthView{VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO};
  depthView.image = depthImage;
  depthView.viewType = VK_IMAGE_VIEW_TYPE_2D;
  depthView.format = VK_FORMAT_D32_SFLOAT;
  depthView.subresourceRange = {VK_IMAGE_ASPECT_DEPTH_BIT, 0, 1, 0, 1};
  VkImageView depthImageView = VK_NULL_HANDLE;
  vkCreateImageView(device, &depthView, nullptr, &depthImageView);

  // Transient multisampled color target that resolves into `image` (MSAA only),
  // mirroring the on-screen render pass's attachment order [msaaColor, depth,
  // resolve].
  VkImage msaaColorImage = VK_NULL_HANDLE;
  VkDeviceMemory msaaColorMemory = VK_NULL_HANDLE;
  VkImageView msaaColorView = VK_NULL_HANDLE;
  if (msaa) {
    VkImageCreateInfo cinfo{VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO};
    cinfo.imageType = VK_IMAGE_TYPE_2D;
    cinfo.format = format;
    cinfo.extent = {width, height, 1};
    cinfo.mipLevels = 1;
    cinfo.arrayLayers = 1;
    cinfo.samples = samples;
    cinfo.tiling = VK_IMAGE_TILING_OPTIMAL;
    cinfo.usage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT |
                  VK_IMAGE_USAGE_TRANSIENT_ATTACHMENT_BIT;
    vkCreateImage(device, &cinfo, nullptr, &msaaColorImage);
    vkutil::NameObject(device, msaaColorImage, "capture: multisampled colour");
    vkutil::AllocateImageMemory(device, physicalDevice, msaaColorImage,
                                VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT,
                                msaaColorMemory);
    VkImageViewCreateInfo cview{VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO};
    cview.image = msaaColorImage;
    cview.viewType = VK_IMAGE_VIEW_TYPE_2D;
    cview.format = format;
    cview.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
    vkCreateImageView(device, &cview, nullptr, &msaaColorView);
  }

  // Framebuffer attachments match the render pass: MSAA → [msaaColor, depth,
  // resolve=image]; single-sample → [image, depth].
  VkImageView attachments[3];
  uint32_t attachmentCount;
  if (msaa) {
    attachments[0] = msaaColorView;
    attachments[1] = depthImageView;
    attachments[2] = view;
    attachmentCount = 3;
  } else {
    attachments[0] = view;
    attachments[1] = depthImageView;
    attachmentCount = 2;
  }
  VkFramebufferCreateInfo fbInfo{VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO};
  fbInfo.renderPass = renderPass;
  fbInfo.attachmentCount = attachmentCount;
  fbInfo.pAttachments = attachments;
  fbInfo.width = width;
  fbInfo.height = height;
  fbInfo.layers = 1;
  VkFramebuffer framebuffer = VK_NULL_HANDLE;
  vkCreateFramebuffer(device, &fbInfo, nullptr, &framebuffer);

  // An empty path means MEASURE, not save: nothing is copied out and nothing
  // is encoded, so the loop below is render-submit-render and the GPU keeps
  // its clocks up.
  // Read back when there is somewhere for the pixels to go: a file, or the
  // caller's buffer (a quick render supersamples and writes its own PNG).
  const bool write = !outputPath.empty() || pixelsOut != nullptr;

  // Host-visible readback buffer
  const VkDeviceSize bufferSize = VkDeviceSize(width) * height * 4;
  VkBuffer buffer = VK_NULL_HANDLE;
  VkDeviceMemory bufferMemory = VK_NULL_HANDLE;
  if (write)
    vkutil::CreateReadbackBuffer(device, physicalDevice, bufferSize, buffer,
                                 bufferMemory);

  // One-shot command buffer: render the scene again, then copy out
  VkCommandBufferAllocateInfo cbInfo{
      VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO};
  cbInfo.commandPool = commandPool;
  cbInfo.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
  cbInfo.commandBufferCount = 1;
  VkCommandBuffer cb = VK_NULL_HANDLE;
  vkAllocateCommandBuffers(device, &cbInfo, &cb);

  // The same scene, `repeat` times into the same target. The render pass
  // clears and declares an UNDEFINED initial layout, so a re-run discards
  // what the last one left and needs no transition of its own. The command
  // buffer is re-recorded each pass (the pool carries
  // RESET_COMMAND_BUFFER_BIT, so beginning it again resets it).
  const uint32_t passes = std::max(1u, repeat);
  VkResult gpu = VK_SUCCESS; // the first submit or wait that failed
  for (uint32_t pass = 0; pass < passes && gpu == VK_SUCCESS; pass++) {
    const bool last = pass + 1 == passes;
    VkCommandBufferBeginInfo begin{VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};
    begin.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
    vkBeginCommandBuffer(cb, &begin);

    // Scene prepasses (shadow map) go before the render pass, as on-screen.
    if (recordPrepass)
      recordPrepass(cb);

    VkRenderPassBeginInfo rp{VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO};
    rp.renderPass = renderPass;
    rp.framebuffer = framebuffer;
    rp.renderArea.extent = {width, height};
    VkClearValue clears[2];
    clears[0] = clearValue;
    clears[1].depthStencil = camdepth::ClearValue();
    rp.clearValueCount = 2;
    rp.pClearValues = clears;
    vkCmdBeginRenderPass(cb, &rp, VK_SUBPASS_CONTENTS_INLINE);
    recordScene(cb);
    vkCmdEndRenderPass(cb);

    if (write && last) {
      // Transition from wherever the render pass left the image for the copy.
      VkImageMemoryBarrier barrier{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER};
      barrier.oldLayout = colorFinalLayout;
      barrier.newLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
      barrier.srcAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
      barrier.dstAccessMask = VK_ACCESS_TRANSFER_READ_BIT;
      barrier.image = image;
      barrier.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
      vkCmdPipelineBarrier(cb, VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT,
                           VK_PIPELINE_STAGE_TRANSFER_BIT, 0, 0, nullptr, 0,
                           nullptr, 1, &barrier);

      VkBufferImageCopy region{};
      region.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
      region.imageExtent = {width, height, 1};
      vkCmdCopyImageToBuffer(cb, image, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
                             buffer, 1, &region);
    }

    vkEndCommandBuffer(cb);

    VkSubmitInfo submit{VK_STRUCTURE_TYPE_SUBMIT_INFO};
    submit.commandBufferCount = 1;
    submit.pCommandBuffers = &cb;
    gpu = vkutil::NoteResult(vkQueueSubmit(queue, 1, &submit, VK_NULL_HANDLE));
    if (gpu == VK_SUCCESS)
      gpu = vkutil::NoteResult(vkQueueWaitIdle(queue));
    if (afterEachSubmit)
      afterEachSubmit();
  }

  // Measuring only: nothing to read back, nothing to encode. Nor when the
  // GPU failed it: what is in the buffer was never written.
  if (!write || gpu != VK_SUCCESS) {
    vkFreeCommandBuffers(device, commandPool, 1, &cb);
    vkDestroyFramebuffer(device, framebuffer, nullptr);
    vkDestroyImageView(device, view, nullptr);
    vkDestroyImage(device, image, nullptr);
    vkFreeMemory(device, imageMemory, nullptr);
    vkDestroyImageView(device, depthImageView, nullptr);
    vkDestroyImage(device, depthImage, nullptr);
    vkFreeMemory(device, depthMemory, nullptr);
    if (msaaColorView)
      vkDestroyImageView(device, msaaColorView, nullptr);
    if (msaaColorImage)
      vkDestroyImage(device, msaaColorImage, nullptr);
    if (msaaColorMemory)
      vkFreeMemory(device, msaaColorMemory, nullptr);
    if (gpu != VK_SUCCESS)
      return fail(gpu == VK_ERROR_DEVICE_LOST
                      ? "device_lost: the graphics device was lost"
                      : "the GPU refused the capture's submit");
    return true;
  }

  // BGRA (typical swapchain format) -> RGB PNG
  const uint8_t* src =
      static_cast<const uint8_t*>(vkutil::MapReadback(device, bufferMemory));
  std::vector<uint8_t> rgb(size_t(width) * height * 3);
  const bool bgra =
      (format == VK_FORMAT_B8G8R8A8_UNORM || format == VK_FORMAT_B8G8R8A8_SRGB);
  for (size_t i = 0; i < size_t(width) * height; i++) {
    rgb[i * 3 + 0] = src[i * 4 + (bgra ? 2 : 0)];
    rgb[i * 3 + 1] = src[i * 4 + 1];
    rgb[i * 3 + 2] = src[i * 4 + (bgra ? 0 : 2)];
  }
  if (alphaOut != nullptr) {
    alphaOut->resize(size_t(width) * height);
    for (size_t i = 0; i < size_t(width) * height; i++)
      (*alphaOut)[i] = src[i * 4 + 3];
  }
  vkUnmapMemory(device, bufferMemory);

  if (stats != nullptr)
    MeasureFrame(rgb, width, height, stats);

  const bool ok = outputPath.empty() ||
                  png::Write(outputPath, rgb.data(), width, height, 3);
  if (pixelsOut != nullptr)
    *pixelsOut = std::move(rgb);

  vkFreeCommandBuffers(device, commandPool, 1, &cb);
  vkDestroyFramebuffer(device, framebuffer, nullptr);
  vkDestroyImageView(device, view, nullptr);
  vkDestroyImage(device, image, nullptr);
  vkFreeMemory(device, imageMemory, nullptr);
  vkDestroyImageView(device, depthImageView, nullptr);
  vkDestroyImage(device, depthImage, nullptr);
  vkFreeMemory(device, depthMemory, nullptr);
  if (msaaColorView)
    vkDestroyImageView(device, msaaColorView, nullptr);
  if (msaaColorImage)
    vkDestroyImage(device, msaaColorImage, nullptr);
  if (msaaColorMemory)
    vkFreeMemory(device, msaaColorMemory, nullptr);
  vkDestroyBuffer(device, buffer, nullptr);
  vkFreeMemory(device, bufferMemory, nullptr);

  if (!ok)
    return fail("PNG encode/write");
  if (!outputPath.empty())
    LOG_INFO("Screenshot written to {}", outputPath);
  return true;
}

bool DownsampleRgb(const std::vector<uint8_t>& rgb, uint32_t width,
                   uint32_t height, uint32_t factor, std::vector<uint8_t>* out,
                   std::string* error, std::atomic<float>* progress,
                   const std::atomic<bool>* cancel, float progressShare) {
  const auto fail = [&](const std::string& m) {
    if (error)
      *error = m;
    return false;
  };
  if (factor == 0 || width % factor != 0 || height % factor != 0 ||
      rgb.size() != size_t(width) * height * 3)
    return fail("downsample: the frame is not a whole number of " +
                std::to_string(factor) + "x" + std::to_string(factor) +
                " blocks");
  if (factor == 1) { // nothing to average
    *out = rgb;
    return true;
  }
  // The average is of the ENCODED values, as the viewport's MSAA resolve
  // takes it (its UNORM target holds what the shaders encoded): the still's
  // anti-aliasing is then the viewport's own filter on a finer grid. A
  // linear-light average lost a third of a 1 px dark line's darkness against
  // a light face -- the faint lines of the quick still
  // (docs/rendering/still-render.md#lines-in-a-quick-still).
  const uint32_t w = width / factor, h = height / factor;
  const float inv = 1.0f / float(factor * factor);
  out->assign(size_t(w) * h * 3, 0);
  // A band of rows to the cores at a time, so a cancel is seen and the
  // progress moves between bands. Each pixel is its own, so the picture does
  // not depend on the threads.
  constexpr uint32_t kBand = 128;
  for (uint32_t y0 = 0; y0 < h; y0 += kBand) {
    if (cancel != nullptr && cancel->load())
      return fail("cancelled");
    if (progress != nullptr)
      progress->store(progressShare * float(y0) / float(h));
    parallel::For(std::min(kBand, h - y0), [&](size_t row) {
      const size_t y = y0 + row;
      for (uint32_t x = 0; x < w; x++)
        for (int c = 0; c < 3; c++) {
          float sum = 0.0f;
          for (uint32_t dy = 0; dy < factor; dy++)
            for (uint32_t dx = 0; dx < factor; dx++)
              sum += float(
                  rgb[((y * factor + dy) * width + x * factor + dx) * 3 + c]);
          (*out)[(y * w + x) * 3 + c] =
              static_cast<uint8_t>(std::lround(sum * inv));
        }
    });
  }
  if (cancel != nullptr && cancel->load())
    return fail("cancelled");
  if (progress != nullptr)
    progress->store(progressShare);
  return true;
}

bool DownsampleToPng(const std::vector<uint8_t>& rgb, uint32_t width,
                     uint32_t height, uint32_t factor, const std::string& path,
                     std::string* error, std::atomic<float>* progress,
                     const std::atomic<bool>* cancel) {
  // The average is most of the time until the encode, which reports nothing
  // until it is done: call it 60/40.
  constexpr float kAverageShare = 0.6f;
  std::vector<uint8_t> out;
  if (!DownsampleRgb(rgb, width, height, factor, &out, error, progress, cancel,
                     kAverageShare))
    return false;
  const uint32_t w = width / factor, h = height / factor;
  if (!png::Write(path, out.data(), w, h, 3, error))
    return false;
  if (progress != nullptr)
    progress->store(1.0f);
  LOG_INFO("Render written to {} ({}x{}, {}x supersampled)", path, w, h,
           factor);
  return true;
}
