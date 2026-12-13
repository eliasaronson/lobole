// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/mesh/MeshBlob.h"

#include <cmath>
#include <cstring>

namespace mesh {

namespace {

// Little-endian as written: every platform the app builds for is.
constexpr char kMeshMagic[8] = {'L', 'O', 'B', 'M', 'E', 'S', 'H', '1'};

} // namespace

std::string ToBlob(const TriMesh& m) {
  const uint64_t nv = m.positions.size(), nt = m.triangles.size();
  std::string out;
  out.reserve(8 + 24 + nv * 24 + nt * 12);
  out.append(kMeshMagic, 8);
  const auto put = [&](const void* p, size_t n) {
    out.append(static_cast<const char*>(p), n);
  };
  put(&nv, 8);
  put(&nt, 8);
  put(&m.quantum, 8);
  put(m.positions.data(), nv * sizeof(glm::dvec3));
  put(m.triangles.data(), nt * sizeof(m.triangles[0]));
  return out;
}

// False with `why` on anything that is not a whole blob of ours.
bool FromBlob(std::string_view blob, TriMesh& m, std::string& why) {
  if (blob.size() < 32 || std::memcmp(blob.data(), kMeshMagic, 8) != 0) {
    why = "it is not a mesh blob";
    return false;
  }
  uint64_t nv = 0, nt = 0;
  std::memcpy(&nv, blob.data() + 8, 8);
  std::memcpy(&nt, blob.data() + 16, 8);
  std::memcpy(&m.quantum, blob.data() + 24, 8);
  // Each count bounded by the size before it is multiplied.
  if (nv > blob.size() / 24 || nt > blob.size() / 12 ||
      blob.size() != 32 + nv * 24 + nt * 12 || nt == 0) {
    why = "its counts do not match its size";
    return false;
  }
  m.positions.resize(nv);
  m.triangles.resize(nt);
  std::memcpy(m.positions.data(), blob.data() + 32, nv * 24);
  std::memcpy(m.triangles.data(), blob.data() + 32 + nv * 24, nt * 12);
  for (const glm::dvec3& p : m.positions)
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
      why = "it holds a position that is not a number";
      return false;
    }
  for (const auto& t : m.triangles)
    for (uint32_t v : t)
      if (v >= nv) {
        why = "a triangle names a vertex it does not hold";
        return false;
      }
  BuildAdjacency(m);
  return true;
}

} // namespace mesh
