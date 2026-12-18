// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "render/StillOutlines.h"

#include <glm/glm.hpp>
#include <glm/gtc/packing.hpp>

#include "core/Parallel.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstring>

namespace stilloutline {

Pen PenFor(float lineWidthPx, uint32_t scale) {
  // A line `w` texels across, centred on the marked texel: `core` texels
  // either side are covered, and whatever is left of the width is a fringe
  // ring at partial weight. So a 1 px line at 4x is 4 texels, not 3 or 5 --
  // an integer box could only step the width by half a pixel at a time.
  const float w = std::max(1.0f, lineWidthPx * static_cast<float>(scale));
  const float half = (w - 1.0f) * 0.5f;
  Pen pen;
  pen.core = static_cast<int>(std::floor(half));
  pen.fringe = half - static_cast<float>(pen.core);
  if (pen.fringe < 1e-3f)
    pen.fringe = 0.0f;
  return pen;
}

int HaloRows(float lineWidthPx, uint32_t scale) {
  // The pen reaches `reach` rows, and a texel's edge mark reads the row on
  // either side of it.
  return PenFor(lineWidthPx, scale).reach() + 1;
}

void Coverage(const Texel* strip, uint32_t auxWidth, uint32_t auxHeight,
              uint32_t stripRow0, uint32_t stripRows, uint32_t scale,
              float lineWidthPx, uint32_t outRow0, uint32_t outRow1,
              float* out) {
  (void)auxHeight; // the strip is already clipped to the image
  const uint32_t aw = auxWidth;
  const size_t count = static_cast<size_t>(aw) * stripRows;

  // Every pass below is row by row, and a row's result does not depend on
  // how the rows are shared out, so bands of rows go to the cores: a
  // 1280x720 still's 4x4 G-buffer is 15 M texels, and serially this was
  // most of the still's time once its scene was kept
  // (docs/rendering/still-render.md#outlines-on-a-traced-still).
  constexpr uint32_t kBandRows = 32;
  const auto bands = [](uint32_t rows) {
    return (static_cast<size_t>(rows) + kBandRows - 1) / kBandRows;
  };
  const auto rowsOf = [](size_t band, uint32_t rows) {
    const uint32_t y0 = static_cast<uint32_t>(band) * kBandRows;
    return std::pair<uint32_t, uint32_t>(y0, std::min(rows, y0 + kBandRows));
  };

  // Read in place: unpacked into arrays of their own, the strip's 4 M
  // texels were 100 MB allocated and filled per strip, which was most of
  // this pass.
  const auto nrmOf = [strip](size_t i) {
    const glm::vec2 nxy = glm::unpackHalf2x16(strip[i].nxy);
    const glm::vec2 nz = glm::unpackHalf2x16(strip[i].nz);
    return glm::vec3(nxy.x, nxy.y, nz.x);
  };
  const auto distOf = [strip](size_t i) {
    float d;
    std::memcpy(&d, &strip[i].dist, sizeof(float));
    return d;
  };
  const auto idOf = [strip](size_t i) { return strip[i].id; };

  constexpr float kFeatureCos = 0.5f;
  auto separated = [&](size_t a, size_t b) {
    if (idOf(a) != idOf(b))
      return true;
    if (idOf(a) == 0u) // both background: nothing to outline
      return false;
    // No depth test. A surface seen at a grazing angle changes distance fast
    // between neighbouring texels, so any threshold loose enough to ignore
    // that is too loose to catch the self-occlusion it would be for -- it
    // drew three times the lines the viewport does.
    return glm::dot(nrmOf(a), nrmOf(b)) < kFeatureCos;
  };
  // Mark the NEARER texel of a differing pair, not both: marking both doubles
  // every line, and putting it on the front surface keeps a silhouette on the
  // body instead of bleeding into the sky behind it.
  auto nearer = [&](size_t a, size_t b) {
    if (idOf(a) == 0u)
      return b;
    if (idOf(b) == 0u)
      return a;
    return distOf(a) <= distOf(b) ? a : b;
  };
  // A pair across two bands may mark the next band's row, which that
  // band's thread marks too: a set, so the order does not matter.
  std::vector<uint8_t> mark(count, 0);
  const auto setMark = [&](size_t k) {
    std::atomic_ref<uint8_t>(mark[k]).store(1, std::memory_order_relaxed);
  };
  parallel::For(bands(stripRows), [&](size_t band) {
    const auto [y0, y1] = rowsOf(band, stripRows);
    for (uint32_t y = y0; y < y1; ++y)
      for (uint32_t x = 0; x < aw; ++x) {
        const size_t i = static_cast<size_t>(y) * aw + x;
        if (x + 1 < aw && separated(i, i + 1))
          setMark(nearer(i, i + 1));
        if (y + 1 < stripRows && separated(i, i + aw))
          setMark(nearer(i, i + aw));
      }
  });

  // Chebyshev distance to the nearest mark, capped past the pen's reach:
  // along each row first (two sweeps), then down the columns.
  const Pen pen = PenFor(lineWidthPx, scale);
  const int reach = pen.reach();
  const uint8_t beyond = static_cast<uint8_t>(reach + 1);
  std::vector<uint8_t> across(count, beyond);
  parallel::For(bands(stripRows), [&](size_t band) {
    const auto [b0, b1] = rowsOf(band, stripRows);
    for (uint32_t y = b0; y < b1; ++y) {
      const size_t row = static_cast<size_t>(y) * aw;
      uint8_t d = beyond;
      for (uint32_t x = 0; x < aw; ++x) {
        d = mark[row + x] ? 0
                          : static_cast<uint8_t>(std::min<int>(beyond, d + 1));
        across[row + x] = d;
      }
      d = beyond;
      for (uint32_t x = aw; x-- > 0;) {
        d = mark[row + x] ? 0
                          : static_cast<uint8_t>(std::min<int>(beyond, d + 1));
        across[row + x] = std::min(across[row + x], d);
      }
    }
  });

  const uint32_t ow = aw / scale;
  const float inv = 1.0f / static_cast<float>(scale * scale);
  std::fill(out, out + static_cast<size_t>(outRow1 - outRow0) * ow, 0.0f);
  parallel::For(bands(outRow1 - outRow0), [&](size_t band) {
    const auto [r0, r1] = rowsOf(band, outRow1 - outRow0);
    for (uint32_t oy = outRow0 + r0; oy < outRow0 + r1; ++oy) {
      float* dst = out + static_cast<size_t>(oy - outRow0) * ow;
      for (uint32_t sy = 0; sy < scale; ++sy) {
        const int y = static_cast<int>(oy * scale + sy - stripRow0);
        const int y0 = std::max(0, y - reach);
        const int y1 = std::min(static_cast<int>(stripRows) - 1, y + reach);
        for (uint32_t x = 0; x < aw; ++x) {
          int d = beyond;
          for (int yy = y0; yy <= y1; ++yy)
            d = std::min(
                d, std::max(std::abs(yy - y),
                            static_cast<int>(
                                across[static_cast<size_t>(yy) * aw + x])));
          const float w = d <= pen.core                             ? 1.0f
                          : (d == pen.core + 1 && pen.fringe > 0.f) ? pen.fringe
                                                                    : 0.0f;
          dst[x / scale] += w * inv;
        }
      }
    }
  });
}

} // namespace stilloutline
