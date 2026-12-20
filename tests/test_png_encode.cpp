// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// The PNG writer (render/PngEncode.h): what a reader decodes is exactly the
// pixels given, the file does not depend on the thread count, and it costs
// a fraction of the stb encoder it replaced
// (docs/rendering/still-render.md#the-png-encoder).

#include "render/PngEncode.h"

#include "CostCheck.h"
#include "SameCore.h"

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <string>
#include <vector>

// A reader, and the encoder this one replaced, both static so they do not
// meet the app's copies at link time.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-function"
#pragma GCC diagnostic ignored "-Wmissing-field-initializers"
#define STB_IMAGE_STATIC
#define STB_IMAGE_IMPLEMENTATION
#include "thirdparty/stb_image.h"
#define STB_IMAGE_WRITE_STATIC
#define STB_IMAGE_WRITE_IMPLEMENTATION
#include "thirdparty/stb_image_write.h"
#pragma GCC diagnostic pop

namespace {

// Something with a rendered frame's statistics: a sky gradient, flat-shaded
// shapes with dark edges, and a little noise -- runs for the matcher, steps
// for the filters, and bytes that do not repeat.
std::vector<uint8_t> Frame(uint32_t w, uint32_t h, uint32_t channels) {
  std::vector<uint8_t> px(size_t(w) * h * channels);
  uint32_t seed = 12345;
  for (uint32_t y = 0; y < h; ++y)
    for (uint32_t x = 0; x < w; ++x) {
      seed = seed * 1664525u + 1013904223u;
      const float fx = float(x) / float(w), fy = float(y) / float(h);
      const float dx = fx - 0.5f, dy = fy - 0.55f;
      const float r = std::sqrt(dx * dx + dy * dy);
      uint8_t c[4] = {uint8_t(120 + 100 * fy), uint8_t(160 + 60 * fy), 235,
                      255};
      if (r < 0.3f) { // a shaded disc with an outline
        const uint8_t shade = uint8_t(90 + 120 * (0.3f - r) / 0.3f);
        c[0] = shade;
        c[1] = uint8_t(shade * 0.8f);
        c[2] = uint8_t(shade * 0.6f);
        if (r > 0.29f)
          c[0] = c[1] = c[2] = 20;
      }
      if (fy > 0.8f) { // a noisy ground
        c[0] = c[1] = c[2] = uint8_t(100 + (seed >> 28));
        c[3] = uint8_t(200 + (seed >> 29));
      }
      uint8_t* p = &px[(size_t(y) * w + x) * channels];
      if (channels == 1) {
        p[0] = c[0];
      } else if (channels == 2) {
        p[0] = c[0];
        p[1] = c[3];
      } else {
        for (uint32_t k = 0; k < channels; ++k)
          p[k] = c[k];
      }
    }
  return px;
}

std::vector<uint8_t> Decode(const std::vector<uint8_t>& file, uint32_t w,
                            uint32_t h, uint32_t channels) {
  int dw = 0, dh = 0, dc = 0;
  stbi_uc* q = stbi_load_from_memory(file.data(), int(file.size()), &dw, &dh,
                                     &dc, int(channels));
  if (q == nullptr || uint32_t(dw) != w || uint32_t(dh) != h ||
      uint32_t(dc) != channels) {
    stbi_image_free(q);
    return {};
  }
  std::vector<uint8_t> out(q, q + size_t(w) * h * channels);
  stbi_image_free(q);
  return out;
}

struct ScopedThreads {
  explicit ScopedThreads(const char* n) {
    if (const char* was = std::getenv("LOBOLE_SWEEP_THREADS"))
      m_was = was;
    setenv("LOBOLE_SWEEP_THREADS", n, 1);
  }
  ~ScopedThreads() {
    if (m_was.empty())
      unsetenv("LOBOLE_SWEEP_THREADS");
    else
      setenv("LOBOLE_SWEEP_THREADS", m_was.c_str(), 1);
  }
  std::string m_was;
};

void StbSink(void* ctx, void* data, int n) {
  auto* v = static_cast<std::vector<uint8_t>*>(ctx);
  v->insert(v->end(), static_cast<uint8_t*>(data),
            static_cast<uint8_t*>(data) + n);
}

double CpuMs(std::clock_t a, std::clock_t b) {
  return 1000.0 * double(b - a) / CLOCKS_PER_SEC;
}

} // namespace

TEST_CASE("A PNG decodes to exactly the pixels it was given", "[png]") {
  NOT_A_COST_CHECK("reads no time");
  struct Size {
    uint32_t w, h;
  };
  // One pixel; rows narrower than a pixel's filter reach; a single band;
  // many bands with a short last one.
  for (const Size s : {Size{1, 1}, Size{7, 3}, Size{300, 200}, Size{641, 517}})
    for (uint32_t channels = 1; channels <= 4; ++channels) {
      CAPTURE(s.w, s.h, channels);
      const std::vector<uint8_t> px = Frame(s.w, s.h, channels);
      const std::vector<uint8_t> file =
          png::Encode(px.data(), s.w, s.h, channels);
      REQUIRE(!file.empty());
      CHECK(Decode(file, s.w, s.h, channels) == px);
    }
  CHECK(png::BandCount(641, 517, 3) > 1);
}

TEST_CASE("A PNG reads rows a stride apart", "[png]") {
  NOT_A_COST_CHECK("reads no time");
  const uint32_t w = 33, h = 21, stride = w * 3 + 5;
  const std::vector<uint8_t> tight = Frame(w, h, 3);
  std::vector<uint8_t> padded(size_t(stride) * h, 0xAB);
  for (uint32_t y = 0; y < h; ++y)
    std::copy_n(&tight[size_t(y) * w * 3], w * 3, &padded[size_t(y) * stride]);
  CHECK(png::Encode(padded.data(), w, h, 3, stride) ==
        png::Encode(tight.data(), w, h, 3));
}

TEST_CASE("A PNG's bytes do not depend on the thread count", "[png]") {
  NOT_A_COST_CHECK("reads no time");
  const uint32_t w = 1280, h = 720;
  const std::vector<uint8_t> px = Frame(w, h, 3);
  REQUIRE(png::BandCount(w, h, 3) > 4);
  std::vector<uint8_t> one, all;
  {
    ScopedThreads t("1");
    one = png::Encode(px.data(), w, h, 3);
  }
  {
    ScopedThreads t("7");
    all = png::Encode(px.data(), w, h, 3);
  }
  CHECK(one == all);
  CHECK(Decode(all, w, h, 3) == px);
}

TEST_CASE("A PNG refuses a size it cannot hold", "[png]") {
  NOT_A_COST_CHECK("reads no time");
  const uint8_t px[3] = {1, 2, 3};
  CHECK(png::Encode(px, 0, 1, 3).empty());
  CHECK(png::Encode(px, 1, 1, 5).empty());
  std::string error;
  CHECK_FALSE(png::Write("/nonexistent-dir/x.png", px, 1, 1, 3, &error));
  CHECK(error.find("/nonexistent-dir/x.png") != std::string::npos);
}

// A COST check (docs/ui/testing.md#tests-that-time-things): the CPU a
// 720p frame's encode spends, against stb's on the same frame, both on one
// core. stb's was half of a quick still (139 ms of 250 on the FS car); this
// one spends about a third of its CPU and spreads it over every core.
TEST_CASE("A PNG costs a fraction of stb's encode", "[png]") {
  const uint32_t w = 1280, h = 720;
  const std::vector<uint8_t> px = Frame(w, h, 3);
  SameCore core; // and the encoder's threads with it
  double ours = 1e9, stb = 1e9;
  size_t oursBytes = 0, stbBytes = 0;
  for (int round = 0; round < 3; ++round) {
    std::clock_t t0 = std::clock();
    const std::vector<uint8_t> file = png::Encode(px.data(), w, h, 3);
    std::clock_t t1 = std::clock();
    ours = std::min(ours, CpuMs(t0, t1));
    oursBytes = file.size();
    std::vector<uint8_t> theirs;
    t0 = std::clock();
    stbi_write_png_to_func(StbSink, &theirs, int(w), int(h), 3, px.data(),
                           int(w) * 3);
    t1 = std::clock();
    stb = std::min(stb, CpuMs(t0, t1));
    stbBytes = theirs.size();
  }
  std::printf("PNG 1280x720: %.1f CPU ms, %zu bytes; stb %.1f CPU ms, %zu "
              "bytes\n",
              ours, oursBytes, stb, stbBytes);
  CHECK_COST(ours < 0.6 * stb);
  CHECK(oursBytes < stbBytes);
}
