// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// The mean a blurred quick still is made with (render/LinearMean.h): of light,
// not of the bytes that encode it.

#include "render/LinearMean.h"

#include <catch2/catch_test_macros.hpp>

#include <cstdint>
#include <vector>

TEST_CASE("linear mean: pictures all alike come back byte for byte",
          "[render][tone]") {
  std::vector<uint8_t> every(256 * 3);
  for (size_t i = 0; i < every.size(); i++)
    every[i] = static_cast<uint8_t>(i / 3);
  for (const int n : {1, 3, 16, 256}) {
    render::LinearMean mean;
    for (int i = 0; i < n; i++)
      mean.Add(every);
    INFO(n << " of them");
    CHECK(mean.Take() == every);
  }
}

TEST_CASE("linear mean: half the light of white is 188, not 128",
          "[render][tone]") {
  render::LinearMean mean;
  // More than one chunk of work, so every chunk is seen to be summed.
  const size_t n = 400'000;
  mean.Add(std::vector<uint8_t>(n, 0));
  mean.Add(std::vector<uint8_t>(n, 255));
  CHECK(mean.Take() == std::vector<uint8_t>(n, 188));
}
