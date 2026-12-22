// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// The mean of several RGB8 pictures as a shutter open over them gathers
// light: decoded from sRGB, averaged in float, encoded once
// (docs/rendering/still-render.md#motion-blur). The pictures are past the
// tone curve already, so this is the mean of the light a screen would show,
// not of the scene's: a highlight the curve clipped smears no brighter than
// white.

#include "core/Parallel.h"
#include "render/ToneCurve.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace render {

class LinearMean {
public:
  // Adds one picture; every one is of the same size.
  void Add(const std::vector<uint8_t>& rgb) {
    if (m_sum.empty())
      m_sum.assign(rgb.size(), 0.0f);
    const std::array<float, 256>& linear = Decoded();
    Chunks([&](size_t from, size_t to) {
      for (size_t i = from; i < to; i++)
        m_sum[i] += linear[rgb[i]];
    });
    m_count++;
  }
  size_t Count() const { return m_count; }
  // The mean as RGB8. Of pictures all alike, that picture byte for byte.
  std::vector<uint8_t> Take() const {
    std::vector<uint8_t> out(m_sum.size());
    const float inv = 1.0f / static_cast<float>(m_count > 0 ? m_count : 1);
    Chunks([&](size_t from, size_t to) {
      for (size_t i = from; i < to; i++)
        out[i] = tone::ToByte(tone::SrgbEncode(m_sum[i] * inv));
    });
    return out;
  }

private:
  static const std::array<float, 256>& Decoded() {
    static const std::array<float, 256> table = [] {
      std::array<float, 256> t{};
      for (size_t i = 0; i < t.size(); i++)
        t[i] = tone::SrgbDecode(static_cast<float>(i) / 255.0f);
      return t;
    }();
    return table;
  }
  template <typename F> void Chunks(F&& body) const {
    constexpr size_t kChunk = size_t{1} << 17;
    const size_t n = m_sum.size();
    parallel::For((n + kChunk - 1) / kChunk, [&](size_t c) {
      body(c * kChunk, std::min(n, (c + 1) * kChunk));
    });
  }

  std::vector<float> m_sum;
  size_t m_count = 0;
};

} // namespace render
