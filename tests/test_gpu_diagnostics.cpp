// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// What the app says about the graphics device's memory and a lost device
// (docs/rendering/gpu-debugging.md#device-memory), without a device: the
// words, and that asking with none attached is safe. A real loss is
// device_loss_smoke's.

#include "render/GpuDiagnostics.h"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

using Catch::Matchers::ContainsSubstring;

TEST_CASE("GPU memory: a line per report, with or without a budget",
          "[gpu-diagnostics]") {
  gpudiag::MemoryReport r;
  CHECK_THAT(gpudiag::FormatMemory(r), ContainsSubstring("no device"));

  constexpr uint64_t kMb = 1024 * 1024;
  r.attached = true;
  r.heaps = {{.index = 0, .deviceLocal = true, .sizeBytes = 8188 * kMb},
             {.index = 1, .deviceLocal = false, .sizeBytes = 23768 * kMb}};
  // Sizes only: no number that looks like a measurement of zero.
  const std::string bare = gpudiag::FormatMemory(r);
  CHECK_THAT(bare, ContainsSubstring("heap 0 (device-local) 8188 MB"));
  CHECK_THAT(bare, ContainsSubstring("no VK_EXT_memory_budget"));
  CHECK_THAT(bare, !ContainsSubstring("used"));

  r.budget = true;
  r.heaps[0].usageBytes = 812 * kMb;
  r.heaps[0].budgetBytes = 7552 * kMb;
  CHECK_THAT(gpudiag::FormatMemory(r),
             ContainsSubstring("812 of 7552 MB budget used, 8188 MB"));
}

TEST_CASE("GPU fault: what the driver said, or why it said nothing",
          "[gpu-diagnostics]") {
  gpudiag::FaultReport r;
  CHECK_THAT(gpudiag::FormatFault(r).front(),
             ContainsSubstring("no VK_EXT_device_fault"));
  r.supported = true;
  r.asked = true;
  r.result = "VK_ERROR_OUT_OF_HOST_MEMORY";
  CHECK_THAT(gpudiag::FormatFault(r).front(),
             ContainsSubstring("did not answer (VK_ERROR_OUT_OF_HOST_MEMORY)"));

  r.result = "VK_SUCCESS";
  r.description = "MMU fault";
  r.addresses = {{"invalid read", 0xdead000, 4096}};
  r.vendor = {{"Xid", 0x6d, 0x1}};
  const std::vector<std::string> lines = gpudiag::FormatFault(r);
  REQUIRE(lines.size() == 3);
  CHECK_THAT(lines[0], ContainsSubstring("MMU fault"));
  CHECK_THAT(lines[1], ContainsSubstring("invalid read at 0x000000000dead000 "
                                         "(to within 4096 bytes)"));
  CHECK_THAT(lines[2], ContainsSubstring("Xid (code 0x6d, data 0x1)"));
}

TEST_CASE("GPU diagnostics: asked with no device, they answer",
          "[gpu-diagnostics]") {
  CHECK_FALSE(gpudiag::Memory().attached);
  CHECK_FALSE(gpudiag::QueryFault().supported);
  CHECK_THAT(gpudiag::DescribeLoss(/*injected=*/false),
             ContainsSubstring("GPU fault: none reported"));
}
