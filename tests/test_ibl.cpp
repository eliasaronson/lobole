// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "TestPaths.h"
#include "common/RuntimePaths.h"
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "render/IBL.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>

using Catch::Matchers::WithinAbs;
namespace fs = std::filesystem;

static bool Finite(const glm::vec4& c) {
  return std::isfinite(c.x) && std::isfinite(c.y) && std::isfinite(c.z);
}

TEST_CASE("IBL precompute produces sane maps from the studio HDR", "[ibl]") {
  const std::string hdr = std::string(TestSourceDir()) + "/assets/hdri/" +
                          std::string(RuntimePaths::kEnvironmentHdriFile);
  if (!fs::exists(hdr)) {
    WARN("HDR asset missing, skipping: " << hdr);
    return;
  }

  IBLPrecompute ibl;
  // Empty cache dir → always recompute (deterministic, no stale cache).
  REQUIRE(ibl.Build(hdr, ""));

  // Irradiance: right size, all finite, non-negative, and non-trivially bright
  // (a lit studio can't integrate to black everywhere).
  const auto& irr = ibl.Irradiance();
  REQUIRE(irr.width > 0);
  REQUIRE(irr.height > 0);
  REQUIRE(irr.pixels.size() == size_t(irr.width) * irr.height);
  double irrSum = 0.0;
  for (const auto& p : irr.pixels) {
    REQUIRE(Finite(p));
    CHECK(p.x >= 0.0f);
    CHECK(p.y >= 0.0f);
    CHECK(p.z >= 0.0f);
    irrSum += (p.x + p.y + p.z);
  }
  CHECK(irrSum > 0.0);

  // Prefilter: a mip chain with strictly decreasing dimensions, all finite.
  const auto& pf = ibl.Prefilter();
  REQUIRE(pf.size() >= 2);
  for (size_t i = 1; i < pf.size(); i++) {
    CHECK(pf[i].width <= pf[i - 1].width);
    CHECK(pf[i].height <= pf[i - 1].height);
  }
  for (const auto& m : pf)
    for (const auto& p : m.pixels)
      REQUIRE(Finite(p));

  // BRDF LUT: the split-sum integral is a pure function of (NdotV, roughness),
  // independent of the environment. Check the known corner: smooth grazing view
  // (high NdotV, low roughness) → scale≈1, bias≈0.
  const auto& brdf = ibl.BrdfLut();
  REQUIRE(brdf.width > 0);
  const auto& corner =
      brdf.pixels[size_t(0) * brdf.width + (brdf.width - 1)]; // row 0, last col
  CHECK_THAT(corner.x, WithinAbs(1.0f, 0.05f));               // scale (A)
  CHECK_THAT(corner.y, WithinAbs(0.0f, 0.05f));               // bias (B)
  for (const auto& p : brdf.pixels) {
    CHECK(p.x >= -0.01f);
    CHECK(p.x <= 1.01f);
    CHECK(p.y >= -0.01f);
    CHECK(p.y <= 1.01f);
  }

  // Optional: dump maps for manual inspection when LOBOLE_IBL_DUMP is set.
  if (const char* dir = std::getenv("LOBOLE_IBL_DUMP")) {
    ibl.DumpDebugPNGs(dir);
  }
}

namespace {
// IBL.cpp's DirToEquirectUV (world Z-up -> the HDRI's Y-polar map), restated
// so the test can find a direction's pixel.
glm::vec4 SkyAt(const IBLPrecompute::Image& img, const glm::vec3& world) {
  const glm::vec3 d = glm::normalize(world);
  const glm::vec3 e(d.x, d.z, -d.y);
  const float u = std::atan2(e.z, e.x) / (2.0f * 3.14159265f) + 0.5f;
  const float v = std::acos(std::clamp(e.y, -1.0f, 1.0f)) / 3.14159265f;
  const int x = std::clamp(int(u * img.width), 0, img.width - 1);
  const int y = std::clamp(int(v * img.height), 0, img.height - 1);
  return img.pixels[size_t(y) * img.width + x];
}
float Luma(const glm::vec4& c) {
  return 0.2126f * c.x + 0.7152f * c.y + 0.0722f * c.z;
}
} // namespace

// The procedural sky behind and over a `backdrop: sky` still
// (docs/rendering/still-render.md#the-sky): blue overhead, ground below the
// horizon, the sun where it was asked to stand — and it lights from that side
// once convolved.
TEST_CASE("Procedural sky: gradient, ground, sun, and it lights", "[ibl]") {
  const float el = glm::radians(40.0f);
  const glm::vec3 sun(std::cos(el), 0.0f, std::sin(el)); // toward +X
  const IBLPrecompute::Image sky = IBLPrecompute::GenerateSky(sun, 512, 256);
  REQUIRE(sky.pixels.size() == size_t(512) * 256);
  for (const auto& p : sky.pixels) {
    REQUIRE(Finite(p));
    REQUIRE(p.x >= 0.0f);
  }
  // Deterministic: a sky is a function of its sun.
  CHECK(IBLPrecompute::GenerateSky(sun, 512, 256).pixels == sky.pixels);

  const glm::vec4 zenith = SkyAt(sky, {0, 0, 1});
  CHECK(zenith.z > 2.0f * zenith.x); // blue overhead
  const glm::vec4 horizon = SkyAt(sky, {0, 1, 0.02f});
  CHECK(horizon.x > zenith.x); // paler at the horizon
  const glm::vec4 ground = SkyAt(sky, {0, 0.3f, -1});
  CHECK(ground.x >= ground.z);                         // not sky: a warm grey
  CHECK(Luma(SkyAt(sky, sun)) > 10.0f * Luma(zenith)); // the disc
  CHECK(Luma(SkyAt(sky, {-sun.x, 0, sun.z})) < Luma(SkyAt(sky, sun)) / 10.0f);

  IBLPrecompute ibl;
  ibl.BuildFromImage(sky);
  REQUIRE(ibl.PrefilterMipCount() > 0);
  // A face toward the sun gathers more light than one turned away from it,
  // and an upward face more than a downward one. Only somewhat more: the
  // sun's direct light is the still's KEY light, not the map's.
  CHECK(Luma(SkyAt(ibl.Irradiance(), {1, 0, 0})) >
        1.1f * Luma(SkyAt(ibl.Irradiance(), {-1, 0, 0})));
  CHECK(Luma(SkyAt(ibl.Irradiance(), {0, 0, 1})) >
        Luma(SkyAt(ibl.Irradiance(), {0, 0, -1})));
}

// What the still draws environment directions from
// (docs/rendering/still-render.md#light-between-surfaces): the table draws
// each cell as often as its `density` says, and the density follows the
// light and the solid angle.
TEST_CASE("Environment table: draws a cell as often as it says", "[ibl]") {
  IBLPrecompute::Image env;
  env.width = 16;
  env.height = 8;
  env.pixels.assign(16 * 8, glm::vec4(0.1f, 0.1f, 0.1f, 1.0f));
  env.pixels[2 * 16 + 5] = glm::vec4(40.0f, 40.0f, 40.0f, 1.0f); // a lamp
  const auto table = IBLPrecompute::BuildEnvTable(env);
  REQUIRE(table.width == 16);
  REQUIRE(table.height == 8);
  REQUIRE(table.entries.size() == 8 + 16 * 8);

  // How often a cell comes out: its row's share of the map, times its own
  // of the row.
  double total = 0.0, above = 0.0;
  for (int y = 0; y < 8; y++) {
    const double row = table.entries[y].upTo - above;
    REQUIRE(row >= 0.0);
    above = table.entries[y].upTo;
    double before = 0.0;
    for (int x = 0; x < 16; x++) {
      const auto& cell = table.entries[8 + y * 16 + x];
      REQUIRE(cell.upTo >= before);
      CHECK(row * (cell.upTo - before) * 16 * 8 ==
            Catch::Approx(cell.density).margin(1e-4));
      before = cell.upTo;
      total += cell.density;
    }
    CHECK(before == 1.0);
    // Where a draw in this row starts looking: never past what it seeks,
    // and at it wherever the number is that entry's own.
    const auto* cells = &table.entries[8 + y * 16];
    for (int k = 0; k < 16; k++) {
      int first = 0;
      while (first < 15 && cells[first].upTo <= k / 16.0f)
        first++;
      CHECK(cells[k].from == static_cast<uint32_t>(first));
    }
  }
  CHECK(above == 1.0);
  CHECK(total == Catch::Approx(16.0 * 8.0).epsilon(1e-4));

  // The lamp is drawn most, the texels a bilinear read finds its light in
  // are drawn too, and the poles' slivers least.
  const auto at = [&](int x, int y) {
    return table.entries[8 + y * 16 + x].density;
  };
  CHECK(at(5, 2) > at(6, 2));
  CHECK(at(6, 2) > 5.0f * at(9, 2));
  CHECK(at(9, 0) < at(9, 4));

  // A black map: evenly over the sphere, never a division by nothing.
  env.pixels.assign(16 * 8, glm::vec4(0.0f, 0.0f, 0.0f, 1.0f));
  const auto black = IBLPrecompute::BuildEnvTable(env);
  const auto dark = [&](int x, int y) {
    return black.entries[8 + y * 16 + x].density;
  };
  CHECK(dark(0, 3) > dark(0, 0));
  CHECK(dark(0, 3) == Catch::Approx(dark(7, 3)));

  // A map finer than the table: a small lamp's light is all in its cell.
  constexpr int kWide = 4 * IBLPrecompute::kEnvTableWidth;
  env.width = kWide;
  env.height = kWide / 2;
  env.pixels.assign(static_cast<size_t>(kWide) * (kWide / 2),
                    glm::vec4(0.1f, 0.1f, 0.1f, 1.0f));
  env.pixels[static_cast<size_t>(kWide / 4 + 1) * kWide + 4 * 100 + 1] =
      glm::vec4(4e4f, 4e4f, 4e4f, 1.0f);
  const auto fine = IBLPrecompute::BuildEnvTable(env);
  REQUIRE(fine.width == IBLPrecompute::kEnvTableWidth);
  const auto cell = [&](int x, int y) {
    return fine.entries[fine.height + y * fine.width + x].density;
  };
  CHECK(cell(100, fine.height / 2) > 1000.0f * cell(101, fine.height / 2));
}
