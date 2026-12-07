// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "render/OutlineEdges.h"

#include <algorithm>
#include <array>
#include <limits>
#include <map>

namespace outline {

namespace {
struct EdgeRef {
  uint64_t key; // (min vertex << 32) | max vertex
  uint32_t tri;
};
} // namespace

EdgeAdjacency BuildEdgeAdjacency(const glm::vec3* positions,
                                 size_t positionCount, size_t positionStride,
                                 const uint32_t* indices, size_t indexCount,
                                 float featureCos, const glm::vec3* normals) {
  EdgeAdjacency adj;
  const size_t triCount = indexCount / 3;
  if (triCount == 0 || positionCount == 0)
    return adj;

  auto pos = [&](uint32_t i) -> const glm::vec3& {
    return *reinterpret_cast<const glm::vec3*>(
        reinterpret_cast<const char*>(positions) + i * positionStride);
  };

  adj.triNormal.resize(triCount);
  adj.triCentroid.resize(triCount);

  std::vector<EdgeRef> refs;
  refs.reserve(indexCount);

  for (size_t t = 0; t < triCount; ++t) {
    const uint32_t v0 = indices[3 * t];
    const uint32_t v1 = indices[3 * t + 1];
    const uint32_t v2 = indices[3 * t + 2];
    const glm::vec3& p0 = pos(v0);
    const glm::vec3& p1 = pos(v1);
    const glm::vec3& p2 = pos(v2);

    const glm::vec3 n = glm::cross(p1 - p0, p2 - p0);
    const float len = glm::length(n);
    // Degenerate triangles get a zero normal instead of NaNs; their internal
    // edges are excluded from classification below.
    adj.triNormal[t] = len > 1e-12f ? n / len : glm::vec3(0.0f);
    adj.triCentroid[t] = (p0 + p1 + p2) / 3.0f;

    auto add = [&](uint32_t a, uint32_t b) {
      if (a > b)
        std::swap(a, b);
      refs.push_back({(uint64_t(a) << 32) | b, static_cast<uint32_t>(t)});
    };
    add(v0, v1);
    add(v1, v2);
    add(v2, v0);
  }

  std::sort(refs.begin(), refs.end(),
            [](const EdgeRef& a, const EdgeRef& b) { return a.key < b.key; });

  struct InternalEdge {
    uint32_t v0, v1, triA, triB;
    float normalDot;
    bool degenerate; // either triangle has zero area
  };
  std::vector<InternalEdge> internal;
  std::vector<std::pair<uint32_t, uint32_t>> boundary;
  std::vector<EdgeAdjacency::SmoothEdge> seams;

  for (size_t i = 0; i < refs.size();) {
    size_t j = i;
    while (j < refs.size() && refs[j].key == refs[i].key)
      ++j;
    const uint32_t a = static_cast<uint32_t>(refs[i].key >> 32);
    const uint32_t b = static_cast<uint32_t>(refs[i].key);
    if (j - i == 1) {
      boundary.emplace_back(a, b);
    } else if (j - i == 2) {
      const uint32_t triA = refs[i].tri;
      const uint32_t triB = refs[i + 1].tri;
      const glm::vec3& nA = adj.triNormal[triA];
      const glm::vec3& nB = adj.triNormal[triB];
      const bool degenerate = nA == glm::vec3(0.0f) || nB == glm::vec3(0.0f);
      internal.push_back(
          {a, b, triA, triB, degenerate ? 0.0f : glm::dot(nA, nB), degenerate});
    }
    // >2 adjacent triangles: non-manifold; ignored (matches the old
    // extractor, which only handled the 1- and 2-triangle cases).
    i = j;
  }

  // A B-Rep face is tessellated on its own, so a border between two faces
  // is two boundary edges, one each side, at the same place. Where the
  // faces meet tangentially -- the vertex normals agree across it, as along
  // a bent tube's arcs or round a fillet -- it is no edge a person sees: it
  // goes to the smooth edges (a silhouette candidate) instead of the static
  // ones, as most CAD hides tangent edges. Matched by position, rounded to
  // a grid far finer than any feature; one that finds no partner stays.
  std::vector<char> tangentSeam(boundary.size(), 0);
  if (normals != nullptr && !boundary.empty()) {
    auto nrm = [&](uint32_t i) -> const glm::vec3& {
      return *reinterpret_cast<const glm::vec3*>(
          reinterpret_cast<const char*>(normals) + i * positionStride);
    };
    glm::vec3 lo(std::numeric_limits<float>::max()), hi(-lo);
    for (const auto& [a, b] : boundary)
      for (const uint32_t v : {a, b}) {
        lo = glm::min(lo, pos(v));
        hi = glm::max(hi, pos(v));
      }
    const float cell = std::max(glm::length(hi - lo), 1e-6f) * 1e-6f;
    const auto snap = [&](uint32_t v) {
      const glm::vec3 q = glm::round((pos(v) - lo) / cell);
      return std::array<int64_t, 3>{static_cast<int64_t>(q.x),
                                    static_cast<int64_t>(q.y),
                                    static_cast<int64_t>(q.z)};
    };
    using Key = std::array<int64_t, 6>;
    std::map<Key, std::vector<size_t>> byPlace;
    for (size_t k = 0; k < boundary.size(); ++k) {
      auto pa = snap(boundary[k].first), pb = snap(boundary[k].second);
      if (pb < pa)
        std::swap(pa, pb);
      byPlace[{pa[0], pa[1], pa[2], pb[0], pb[1], pb[2]}].push_back(k);
    }
    constexpr float kTangentCos = 0.9990f; // about 2.5 degrees
    const auto sameAt = [&](uint32_t u, uint32_t w) {
      return snap(u) == snap(w) && glm::dot(nrm(u), nrm(w)) > kTangentCos;
    };
    for (const auto& [key, ks] : byPlace) {
      (void)key;
      if (ks.size() != 2)
        continue;
      const auto [a, b] = boundary[ks[0]];
      const auto [c, d] = boundary[ks[1]];
      const bool tangent =
          (sameAt(a, c) && sameAt(b, d)) || (sameAt(a, d) && sameAt(b, c));
      if (!tangent)
        continue;
      tangentSeam[ks[0]] = 1;
      tangentSeam[ks[1]] = 2; // the pair's second: drawn by the first
    }
    // Each seam's two sides' triangles, for the silhouette test.
    std::map<uint64_t, uint32_t> triOf;
    for (const EdgeRef& r : refs)
      triOf.emplace(r.key, r.tri);
    for (const auto& [key, ks] : byPlace) {
      (void)key;
      if (ks.size() != 2 || tangentSeam[ks[0]] != 1)
        continue;
      const auto keyOf = [](std::pair<uint32_t, uint32_t> e) {
        return (uint64_t(std::min(e.first, e.second)) << 32) |
               std::max(e.first, e.second);
      };
      seams.push_back({boundary[ks[0]].first, boundary[ks[0]].second,
                       triOf.at(keyOf(boundary[ks[0]])),
                       triOf.at(keyOf(boundary[ks[1]]))});
    }
  }

  auto classify = [&](float cosThreshold) {
    adj.staticIndices.clear();
    adj.smoothEdges.clear();
    for (size_t k = 0; k < boundary.size(); ++k) {
      if (tangentSeam[k] != 0)
        continue;
      adj.staticIndices.push_back(boundary[k].first);
      adj.staticIndices.push_back(boundary[k].second);
    }
    adj.smoothEdges.insert(adj.smoothEdges.end(), seams.begin(), seams.end());
    for (const auto& e : internal) {
      if (e.degenerate) {
        // The old extractor computed NaN normals for zero-area triangles, so
        // their edges never passed any dot-product test — keep them out of
        // both sets to match.
        continue;
      }
      if (e.normalDot < cosThreshold) {
        adj.staticIndices.push_back(e.v0);
        adj.staticIndices.push_back(e.v1);
      } else {
        adj.smoothEdges.push_back({e.v0, e.v1, e.triA, e.triB});
      }
    }
  };

  classify(featureCos);
  // Lenient fallback (old extractor behavior): if almost nothing qualified,
  // retry at cos(36°) so simple smooth meshes still show structure.
  if (adj.staticIndices.size() < 6)
    classify(0.8f);

  return adj;
}

void AppendSilhouetteIndices(const EdgeAdjacency& adj,
                             const glm::vec3& cameraLocal,
                             SilhouetteScratch& scratch,
                             std::vector<uint32_t>& out) {
  const size_t triCount = adj.triNormal.size();
  scratch.facing.resize(triCount);
  for (size_t t = 0; t < triCount; ++t) {
    scratch.facing[t] =
        glm::dot(adj.triNormal[t], cameraLocal - adj.triCentroid[t]) > 0.0f;
  }
  for (const auto& e : adj.smoothEdges) {
    if (scratch.facing[e.triA] != scratch.facing[e.triB]) {
      out.push_back(e.v0);
      out.push_back(e.v1);
    }
  }
}

} // namespace outline
