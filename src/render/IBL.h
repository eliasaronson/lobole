// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include <glm/glm.hpp>

#include <cstdint>
#include <string>
#include <vector>

// Image-based lighting precompute (CPU). Loads an equirectangular HDR
// environment and derives the split-sum IBL inputs:
//   - irradiance: diffuse environment lighting, sampled by the surface normal
//   - prefiltered specular: a roughness mip chain, sampled by the reflection
//   - BRDF LUT: the environment BRDF (scale, bias) over (NdotV, roughness)
//
// All maps are held as float RGBA (irradiance/prefilter) or RG (BRDF). The
// Vulkan upload lives in the renderer; this stays GPU-free so the math is
// testable and dumpable to PNG. Results are cached to disk keyed by the source
// + parameters, so the (multi-second) convolution runs only once per HDR.
class IBLPrecompute {
public:
  // A single equirectangular float image (RGBA, row-major, origin top-left).
  struct Image {
    int width = 0;
    int height = 0;
    std::vector<glm::vec4> pixels; // size = width*height
  };

  // Loads the HDR and computes all maps (from cache when available). Returns
  // false if the HDR can't be loaded. `cacheDir` may be empty to disable the
  // cache.
  bool Build(const std::string& hdrPath, const std::string& cacheDir);

  // The same maps from an equirectangular image already in memory (the
  // procedural sky, GenerateSky). Not cached: a sky's convolution takes about
  // 0.2 s, and a cache file per sun direction would only pile up.
  void BuildFromImage(Image env);

  // A procedural outdoor sky as an equirectangular image in the same
  // convention as the HDRI (docs/rendering/still-render.md#the-sky): a
  // zenith-to-horizon gradient, a ground below the horizon, and a sun disc
  // with its glow standing at `sunToward` (a world direction, Z up, toward
  // the sun). Deterministic: the same direction gives the same pixels.
  static Image GenerateSky(const glm::vec3& sunToward, int width = 1024,
                           int height = 512);
  // The same sky's radiance along one world direction `d` (unit, Z up):
  // what GenerateSky writes at each pixel, and what a quick still behind
  // the model shows (docs/rendering/still-render.md#outdoors).
  static glm::vec3 SkyRadiance(const glm::vec3& d, const glm::vec3& sunToward);

  // An environment as a thing to DRAW directions from: the map in cells, at
  // most kEnvTableWidth by half that. `entries` is one per row of cells,
  // whose `upTo` is the share of the map's light in it and the rows above it,
  // and then the cells row by row: `upTo` the share of the ROW's light in the
  // cell and those before it, `density` how much likelier than an even draw
  // it is. A draw finds the row a number falls in and then the cell, which
  // carries numbers spread evenly over the unit square to directions spread
  // evenly over the light; an alias table's jumps lose that. `from` is where
  // to start looking: the k-th of n entries says which is the first past
  // k / n, a step or two before the one sought. Uploaded as is: EnvEntry in
  // src/shaders/still.glsl.
  static constexpr int kEnvTableWidth = 1024;
  struct EnvEntry {
    float upTo = 1.0f;
    float density = 0.0f;
    uint32_t from = 0;
  };
  struct EnvTable {
    int width = 0, height = 0; // in cells
    std::vector<EnvEntry> entries;
  };
  // The table over `env`, each texel weighed by the luminance the still's
  // bilinear read can find in it (its neighbours' share included, or the rim
  // of a small sun would be bright and never drawn) and by its solid angle.
  // A black map is drawn evenly over the sphere.
  static EnvTable BuildEnvTable(const Image& env);

  const Image& Environment() const { return m_env; } // full-res source HDR
  const Image& Irradiance() const { return m_irradiance; }
  const std::vector<Image>& Prefilter() const {
    return m_prefilter;
  } // mip 0..N-1
  const Image& BrdfLut() const { return m_brdf; }
  int PrefilterMipCount() const { return static_cast<int>(m_prefilter.size()); }

  // Writes irradiance / each prefilter mip / BRDF to PNGs under dir
  // (tone-mapped for HDR maps). For eyeballing the precompute in isolation.
  void DumpDebugPNGs(const std::string& dir) const;

private:
  Image m_env; // source equirectangular environment
  Image m_irradiance;
  std::vector<Image> m_prefilter;
  Image m_brdf;

  bool LoadHDR(const std::string& path);
  void ComputeIrradiance();
  void ComputePrefilter();
  void ComputeBRDF();

  void Precompute(const std::string& cachePath);
  bool LoadCache(const std::string& path);
  void SaveCache(const std::string& path) const;
};
