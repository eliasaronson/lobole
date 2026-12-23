// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "cad/FaceSelector.h"
#include "common/Logger.h"
#include "core/mesh/MeshBvh.h"
#include "render/Camera.h"
#include "render/MeshRenderer.h"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>

FaceSelector::FaceSelector() {}

FaceSelector::~FaceSelector() { Clear(); }

void FaceSelector::AddMesh(
    uint32_t meshId, const std::vector<Vertex3D>& vertices,
    const std::vector<uint32_t>& indices,
    const std::vector<uint32_t>& triangleFaces, const glm::mat4& transform,
    const std::vector<std::vector<glm::vec3>>& edgePolylines, bool solid,
    std::shared_ptr<const mesh::Bvh> bvh) {
  AddMesh(meshId,
          BuildPickGeometry(vertices, indices, triangleFaces, edgePolylines,
                            solid, std::move(bvh)),
          transform);
}

void FaceSelector::AddMesh(uint32_t meshId,
                           std::shared_ptr<const PickGeometry> geometry,
                           const glm::mat4& transform,
                           std::optional<PickOrder> order) {
  if (!geometry)
    return;
  auto meshData = std::make_unique<MeshData>();
  meshData->meshId = meshId;
  meshData->order = order.value_or(PickOrder{0, 0, meshId});
  meshData->geo = std::move(geometry);
  meshData->transform = transform;
  Place(*meshData);
  // Trace, not info: an assembly registers one per placement, and the FS
  // car's open wrote 3570 of these lines.
  LOG_TRACE("FaceSelector: Adding mesh {} with {} triangles ({} faces)", meshId,
            meshData->geo->indices.size() / 3, meshData->geo->faces.size());
  m_meshes.push_back(std::move(meshData));
  m_pickMemo.valid = false;
}

std::shared_ptr<const PickGeometry> FaceSelector::BuildPickGeometry(
    const std::vector<Vertex3D>& vertices, const std::vector<uint32_t>& indices,
    const std::vector<uint32_t>& triangleFaces,
    const std::vector<std::vector<glm::vec3>>& edgePolylines, bool solid,
    std::shared_ptr<const mesh::Bvh> bvh) {
  auto geo = std::make_shared<PickGeometry>();
  geo->solid = solid;
  if (bvh && bvh->Mesh().triangles.size() == indices.size() / 3)
    geo->bvh = std::move(bvh);
  geo->positions.reserve(vertices.size());
  for (const Vertex3D& v : vertices)
    geo->positions.push_back(v.position);
  geo->indices = indices;
  geo->edgePolylines = edgePolylines;

  // Without face info, treat each triangle as its own face
  if (triangleFaces.size() == indices.size() / 3) {
    geo->triangleFaces = triangleFaces;
  } else {
    geo->triangleFaces.resize(indices.size() / 3);
    for (size_t t = 0; t < geo->triangleFaces.size(); t++)
      geo->triangleFaces[t] = static_cast<uint32_t>(t);
  }

  const auto cover = [&geo](const glm::vec3& p) {
    if (!geo->hasBounds) {
      geo->boundsMin = geo->boundsMax = p;
      geo->hasBounds = true;
    } else {
      geo->boundsMin = glm::min(geo->boundsMin, p);
      geo->boundsMax = glm::max(geo->boundsMax, p);
    }
  };
  for (const auto& poly : geo->edgePolylines)
    for (const glm::vec3& p : poly)
      cover(p);

  if (geo->triangleFaces.empty())
    return geo;

  const uint32_t faceCount =
      *std::max_element(geo->triangleFaces.begin(), geo->triangleFaces.end()) +
      1;
  geo->faces.resize(faceCount);
  std::vector<glm::vec3> weightedCenter(faceCount, glm::vec3(0.0f));
  std::vector<uint32_t> minVertex(faceCount, UINT32_MAX);
  std::vector<uint32_t> maxVertex(faceCount, 0);

  for (size_t t = 0; t < geo->triangleFaces.size(); t++) {
    const uint32_t faceId = geo->triangleFaces[t];
    const uint32_t i0 = geo->indices[t * 3];
    const uint32_t i1 = geo->indices[t * 3 + 1];
    const uint32_t i2 = geo->indices[t * 3 + 2];
    const glm::vec3& v0 = geo->positions[i0];
    const glm::vec3& v1 = geo->positions[i1];
    const glm::vec3& v2 = geo->positions[i2];
    // The box rides along with the walk that visits every triangle, so it
    // cannot disagree with the geometry a pick will test.
    cover(v0);
    cover(v1);
    cover(v2);

    PickGeometry::LocalFace& face = geo->faces[faceId];
    const glm::vec3 cross = glm::cross(v1 - v0, v2 - v0);
    const float area = 0.5f * glm::length(cross);
    face.areaNormal += cross * 0.5f;
    weightedCenter[faceId] += area * (v0 + v1 + v2) / 3.0f;
    face.area += area;
    minVertex[faceId] = std::min({minVertex[faceId], i0, i1, i2});
    maxVertex[faceId] = std::max({maxVertex[faceId], i0, i1, i2});
  }

  for (uint32_t f = 0; f < faceCount; f++) {
    PickGeometry::LocalFace& face = geo->faces[f];
    if (minVertex[f] != UINT32_MAX) {
      face.firstVertex = minVertex[f];
      face.vertexCount = maxVertex[f] - minVertex[f] + 1;
    }
    if (face.area > 0.0f)
      face.centre = weightedCenter[f] / face.area;
  }
  return geo;
}

const PickGeometry* FaceSelector::GeometryOf(uint32_t meshId) const {
  const MeshData* mesh = Find(meshId);
  return mesh != nullptr ? mesh->geo.get() : nullptr;
}

const FaceSelector::MeshData* FaceSelector::Find(uint32_t meshId) const {
  for (const auto& mesh : m_meshes)
    if (mesh->meshId == meshId)
      return mesh.get();
  return nullptr;
}

void FaceSelector::UpdateMeshTransform(uint32_t meshId,
                                       const glm::mat4& transform) {
  for (auto& mesh : m_meshes) {
    if (mesh->meshId == meshId) {
      mesh->transform = transform;
      Place(*mesh);
      m_pickMemo.valid = false;
      break;
    }
  }
}

void FaceSelector::RemoveMesh(uint32_t meshId) {
  m_meshes.erase(
      std::remove_if(m_meshes.begin(), m_meshes.end(),
                     [meshId](const std::unique_ptr<MeshData>& mesh) {
                       return mesh->meshId == meshId;
                     }),
      m_meshes.end());
  m_pickMemo.valid = false;

  // Clear selection if it was on the removed mesh
  if (m_hasSelection && m_selectedMeshId == meshId) {
    ClearSelection();
  }
  if (m_hasHover && m_hoveredMeshId == meshId) {
    ClearHover();
  }
}

void FaceSelector::Clear() {
  m_meshes.clear();
  m_pickMemo.valid = false;
  ClearSelection();
  ClearHover();
}

void FaceSelector::Place(MeshData& meshData) {
  const glm::mat4& m = meshData.transform;
  meshData.invTransform = glm::inverse(m);
  const glm::mat3 basis(m);
  const float det = glm::determinant(basis);
  meshData.normalToWorld = glm::transpose(glm::mat3(meshData.invTransform)) *
                           (det < 0.0f ? -1.0f : 1.0f);
  // A similarity's columns are orthogonal and of one length. The tolerance
  // is float noise on a composed placement, far under any real shear.
  const float l0 = glm::dot(basis[0], basis[0]);
  const float l1 = glm::dot(basis[1], basis[1]);
  const float l2 = glm::dot(basis[2], basis[2]);
  const float tol = 1e-4f * std::max({l0, l1, l2});
  meshData.similarity = std::abs(l0 - l1) <= tol && std::abs(l0 - l2) <= tol &&
                        std::abs(glm::dot(basis[0], basis[1])) <= tol &&
                        std::abs(glm::dot(basis[0], basis[2])) <= tol &&
                        std::abs(glm::dot(basis[1], basis[2])) <= tol;

  // The world box of the local one: its eight corners, placed. Looser than
  // the placed vertices' own box under a rotation, never smaller, which is
  // all a prune needs.
  const PickGeometry& geo = *meshData.geo;
  meshData.hasBounds = geo.hasBounds;
  meshData.boundsMin = glm::vec3(0.0f);
  meshData.boundsMax = glm::vec3(0.0f);
  if (!geo.hasBounds)
    return;
  for (int c = 0; c < 8; c++) {
    const glm::vec3 local((c & 1) ? geo.boundsMax.x : geo.boundsMin.x,
                          (c & 2) ? geo.boundsMax.y : geo.boundsMin.y,
                          (c & 4) ? geo.boundsMax.z : geo.boundsMin.z);
    const glm::vec3 p(m * glm::vec4(local, 1.0f));
    if (c == 0) {
      meshData.boundsMin = meshData.boundsMax = p;
    } else {
      meshData.boundsMin = glm::min(meshData.boundsMin, p);
      meshData.boundsMax = glm::max(meshData.boundsMax, p);
    }
  }
}

Face FaceSelector::WorldFace(const MeshData& mesh, uint32_t faceIndex) {
  const PickGeometry::LocalFace& local = mesh.geo->faces[faceIndex];
  Face face{};
  face.meshId = mesh.meshId;
  face.faceIndex = faceIndex;
  face.firstVertex = local.firstVertex;
  face.vertexCount = local.vertexCount;
  // The world sum of the triangles' cross products is det(M) M^-T times the
  // local one, which is normalToWorld's direction: the same answer the walk
  // over placed triangles gave, mirrored placements included.
  const glm::vec3 n = mesh.normalToWorld * local.areaNormal;
  const float len = glm::length(n);
  face.normal = (len > 1e-8f) ? n / len : glm::vec3(0, 0, 1);
  if (local.area <= 1e-12f) {
    face.center = glm::vec3(0.0f);
  } else if (mesh.similarity) {
    face.center = glm::vec3(mesh.transform * glm::vec4(local.centre, 1.0f));
  } else {
    // A shear or an uneven scale changes the triangles' areas by different
    // factors, so the weights change too: walk the face, placed.
    const PickGeometry& geo = *mesh.geo;
    glm::vec3 weighted(0.0f);
    float total = 0.0f;
    for (size_t t = 0; t < geo.triangleFaces.size(); t++) {
      if (geo.triangleFaces[t] != faceIndex)
        continue;
      const glm::vec3 v0(mesh.transform *
                         glm::vec4(geo.positions[geo.indices[t * 3]], 1.0f));
      const glm::vec3 v1(
          mesh.transform *
          glm::vec4(geo.positions[geo.indices[t * 3 + 1]], 1.0f));
      const glm::vec3 v2(
          mesh.transform *
          glm::vec4(geo.positions[geo.indices[t * 3 + 2]], 1.0f));
      const float area = 0.5f * glm::length(glm::cross(v1 - v0, v2 - v0));
      weighted += area * (v0 + v1 + v2) / 3.0f;
      total += area;
    }
    face.center = total > 1e-12f ? weighted / total : glm::vec3(0.0f);
  }
  return face;
}

Ray FaceSelector::ScreenToWorldRay(float screenX, float screenY,
                                   int screenWidth, int screenHeight,
                                   const Camera& camera) const {
  // Vulkan conventions, matching Camera's projection exactly: NDC y points
  // down (the projection carries the Y-flip).
  float ndcX = (2.0f * screenX) / screenWidth - 1.0f;
  float ndcY = (2.0f * screenY) / screenHeight - 1.0f;

  LOG_TRACE("Ray: Screen({}, {}) -> NDC({}, {})", screenX, screenY, ndcX, ndcY);

  // The ray through the pixel, from the projection's own x and y scales
  // rather than by unprojecting two depths through inverse(proj * view):
  // that inverse is float, and its far point lies 50 viewing distances out,
  // so at 20-40 m the difference of two large points is what the direction
  // was made of. The view is rigid, so its inverse is exact enough.
  const glm::mat4& view = camera.GetViewMatrix();
  const glm::mat4& proj = camera.GetProjectionMatrix();
  const glm::vec3 dirView(ndcX / proj[0][0], ndcY / proj[1][1], -1.0f);
  const glm::mat4 viewInv = glm::inverse(view);
  const glm::vec3 eye(viewInv[3]);
  const glm::vec3 dirWorld = glm::normalize(glm::mat3(viewInv) * dirView);

  Ray ray;
  // From the near plane (view z = -near), where the drawn picture starts.
  ray.origin = eye + glm::mat3(viewInv) * dirView * camera.GetNearPlane();
  ray.direction = dirWorld;
  ray.lens = camera.LensScale();

  LOG_TRACE("Ray: Origin({}, {}, {}), Dir({}, {}, {})", ray.origin.x,
            ray.origin.y, ray.origin.z, ray.direction.x, ray.direction.y,
            ray.direction.z);

  return ray;
}

void FaceSelector::SetClipPlanes(std::span<const glm::vec4> planes) {
  // Pushed every frame, so the memoized pick is forgotten only when the
  // planes actually differ from what it was picked against.
  size_t n = 0;
  bool same = true;
  for (const glm::vec4& p : planes) {
    if (glm::length(glm::vec3(p)) <= 1e-6f) // an all-zero slot is disabled
      continue;
    same = same && n < m_clipPlanes.size() && m_clipPlanes[n] == p;
    n++;
  }
  if (same && n == m_clipPlanes.size())
    return;
  m_clipPlanes.clear(); // keeps the capacity
  for (const glm::vec4& p : planes)
    if (glm::length(glm::vec3(p)) > 1e-6f)
      m_clipPlanes.push_back(p);
  m_pickMemo.valid = false;
}

bool FaceSelector::ClippedOut(const glm::vec3& p) const {
  for (const glm::vec4& plane : m_clipPlanes)
    if (glm::dot(glm::vec3(plane), p) > plane.w)
      return true;
  return false;
}

bool FaceSelector::KeptInterval(const Ray& ray, float& tEnter, float& tExit,
                                glm::vec3& enterN) const {
  tEnter = 0.0f; // the eye, never behind it
  tExit = std::numeric_limits<float>::max();
  enterN = glm::vec3(0.0f);
  for (const glm::vec4& plane : m_clipPlanes) {
    const glm::vec3 n(plane);
    const float nd = glm::dot(n, ray.direction);
    // Signed distance of the origin past the plane: positive = removed.
    const float no = glm::dot(n, ray.origin) - plane.w;
    if (std::abs(nd) < 1e-12f) {
      // Parallel: the whole ray is on one side of this plane.
      if (no > 0.0f)
        return false;
      continue;
    }
    const float t = -no / nd;
    if (nd > 0.0f) {
      tExit = std::min(tExit, t); // crossing INTO the removed half
    } else if (t > tEnter) {
      tEnter = t; // crossing out of it: the last one wins
      enterN = glm::normalize(n);
    }
  }
  return tEnter <= tExit;
}

// Slab test against a world-space AABB. Callers check `hasBounds` first: a
// mesh with no triangles has nothing to hit, and an empty box must read as a
// MISS rather than as everywhere.
bool FaceSelector::RayHitsBounds(const Ray& ray, const glm::vec3& boundsMin,
                                 const glm::vec3& boundsMax) {
  float tMin = 0.0f;
  float tMax = std::numeric_limits<float>::max();
  for (int a = 0; a < 3; a++) {
    const float d = ray.direction[a];
    if (std::abs(d) < 1e-12f) {
      // Parallel to this pair of planes: inside them, or nowhere.
      if (ray.origin[a] < boundsMin[a] || ray.origin[a] > boundsMax[a])
        return false;
      continue;
    }
    const float inv = 1.0f / d;
    float t0 = (boundsMin[a] - ray.origin[a]) * inv;
    float t1 = (boundsMax[a] - ray.origin[a]) * inv;
    if (t0 > t1)
      std::swap(t0, t1);
    tMin = std::max(tMin, t0);
    tMax = std::min(tMax, t1);
    if (tMin > tMax)
      return false;
  }
  return true;
}

RayHit FaceSelector::PickFace(const Ray& ray) const {
  // A ray from a cursor that is not over the window (ImGui's -FLT_MAX
  // position) is NaN, and a NaN ray passes every bounds test: it swept every
  // triangle of the scene, each frame the cursor was elsewhere, and found
  // nothing. It meets nothing, at no cost.
  if (!std::isfinite(ray.origin.x + ray.origin.y + ray.origin.z +
                     ray.direction.x + ray.direction.y + ray.direction.z))
    return RayHit{};
  if (m_pickMemo.valid && m_pickMemo.ray.origin == ray.origin &&
      m_pickMemo.ray.direction == ray.direction)
    return m_pickMemo.hit;
  const RayHit hit = PickFaceUncached(ray);
  m_pickMemo = {true, ray, hit};
  return hit;
}

RayHit FaceSelector::PickFaceUncached(const Ray& ray) const {
  RayHit closestHit;
  closestHit.distance = std::numeric_limits<float>::max();

  // What a section leaves of this ray. The clip planes are half-spaces and
  // their intersection with a line is ONE interval, so the per-triangle test
  // below is two float compares rather than a dot product per plane — this
  // loop is the most expensive thing in a frame the cursor is over the
  // viewport (docs/rendering/README.md#picking) and must not grow.
  float tEnter = 0.0f;
  float tExit = std::numeric_limits<float>::max();
  glm::vec3 enterNormal(0.0f);
  if (!KeptInterval(ray, tEnter, tExit, enterNormal))
    return closestHit; // every point on the ray is cut away
  const bool sectioned = !m_clipPlanes.empty() && tEnter > 0.0f;

  LOG_TRACE("Testing ray against {} meshes", m_meshes.size());

  // Whether a hit at `distance` on `mesh` replaces the nearest so far.
  // Within one placement the nearer wins outright; between two, depths
  // within kPickTieRelative are a tie, settled by PickOrder rather than by
  // which placement this loop reached first.
  const MeshData* closestOwner = nullptr;
  const auto beats = [&](float distance, const MeshData& mesh) {
    if (closestOwner == nullptr || closestOwner == &mesh)
      return distance < closestHit.distance;
    const float tie =
        kPickTieRelative * std::max(distance, closestHit.distance);
    if (distance < closestHit.distance - tie)
      return true;
    if (distance > closestHit.distance + tie)
      return false;
    return mesh.order < closestOwner->order;
  };

  for (const auto& mesh : m_meshes) {
    // The box first. On an assembly the ray crosses one or two parts and
    // misses the rest, and a MISS used to cost exactly as much as a hit —
    // every triangle of every occurrence, whether the ray came near it or
    // not. On a 241-occurrence engine that was 42% of the app's CPU, every
    // frame the cursor was over the viewport
    // (docs/rendering/README.md#picking).
    if (!mesh->hasBounds ||
        !RayHitsBounds(ray, mesh->boundsMin, mesh->boundsMax))
      continue;

    // The ray goes into MESH space; the vertices stay where they are. The
    // local direction is deliberately NOT renormalised, so `t` remains the
    // parameter along the WORLD ray — distances stay comparable between
    // meshes of different scale, and the hit point comes back exactly.
    Ray local;
    local.origin = glm::vec3(mesh->invTransform * glm::vec4(ray.origin, 1.0f));
    local.direction = glm::mat3(mesh->invTransform) * ray.direction;

    // The last boundary this ray crossed BEFORE the cut, and whether it went
    // in there rather than out: entering last means the ray was inside this
    // solid where it met the plane, so what a viewer sees at the cut is this
    // body's section cap. Orientation of the last crossing rather than
    // parity of all of them, because a ray through the shared edge of two
    // adjacent faces reports two hits at the same t — which flips a parity
    // count and leaves an orientation test alone.
    float lastCrossing = -1.0f;
    bool lastCrossingEnters = false;
    uint32_t lastCrossingFace = 0;

    // A large mesh body walks its tree instead (kPickBvhTriangles). The
    // same two answers: the nearest hit in the kept interval, and the last
    // crossing before the cut, found by casting back from where it starts.
    const PickGeometry& geo = *mesh->geo;
    if (geo.bvh) {
      const mesh::Bvh& bvh = *geo.bvh;
      const glm::dvec3 o(local.origin), d(local.direction);
      const double t0 = std::max(double(tEnter), 0.0);
      const double tMax = double(tExit) - t0;
      if (tMax >= 0.0) {
        const mesh::Bvh::Hit h = bvh.Ray(o + d * t0, d, tMax);
        if (h.hit && h.t + t0 > 0.0 && beats(float(h.t + t0), *mesh)) {
          const float distance = float(h.t + t0);
          closestOwner = mesh.get();
          const glm::vec3 n(bvh.Mesh().AreaNormal(h.triangle));
          closestHit.hit = true;
          closestHit.cap = false;
          closestHit.distance = distance;
          closestHit.point = ray.origin + ray.direction * distance;
          closestHit.normal = glm::normalize(mesh->normalToWorld * n);
          closestHit.meshId = mesh->meshId;
          closestHit.faceIndex = geo.triangleFaces[h.triangle];
        }
      }
      if (sectioned && geo.solid) {
        const mesh::Bvh::Hit back =
            bvh.Ray(o + d * double(tEnter), -d, double(tEnter));
        if (back.hit) {
          lastCrossing = float(double(tEnter) - back.t);
          lastCrossingEnters =
              glm::dot(d, bvh.Mesh().AreaNormal(back.triangle)) < 0.0;
          lastCrossingFace = geo.triangleFaces[back.triangle];
        }
      }
      if (sectioned && geo.solid && lastCrossingEnters &&
          tEnter <= closestHit.distance) {
        closestOwner = mesh.get();
        closestHit.hit = true;
        closestHit.cap = true;
        closestHit.distance = tEnter;
        closestHit.point = ray.origin + ray.direction * tEnter;
        closestHit.normal = enterNormal;
        closestHit.meshId = mesh->meshId;
        closestHit.faceIndex = lastCrossingFace;
      }
      continue;
    }

    // Test every triangle; the hit maps back to its B-Rep face
    for (size_t t = 0; t < geo.triangleFaces.size(); t++) {
      const glm::vec3& v0 = geo.positions[geo.indices[t * 3]];
      const glm::vec3& v1 = geo.positions[geo.indices[t * 3 + 1]];
      const glm::vec3& v2 = geo.positions[geo.indices[t * 3 + 2]];

      float distance;
      glm::vec3 hitPoint;
      if (RayTriangleIntersect(local, v0, v1, v2, distance, hitPoint)) {
        if (distance <= 0.0f)
          continue;
        if (distance < tEnter) {
          // Cut away: invisible, and so unpickable. On the way past, it is a
          // crossing of this solid's boundary — remember the last one.
          if (geo.solid && distance > lastCrossing) {
            lastCrossing = distance;
            // In MESH space, where the tessellation's winding is reliably
            // outward. A mirrored placement reverses winding, so the world
            // normal there points INWARD (docs/rendering/README.md#picking
            // pins that quirk) — and a mirrored occurrence would then read
            // every entry as an exit. The mapping preserves inside/outside,
            // so the local sign is the physical one.
            lastCrossingEnters =
                glm::dot(local.direction, glm::cross(v1 - v0, v2 - v0)) < 0.0f;
            lastCrossingFace = geo.triangleFaces[t];
          }
          continue;
        }
        if (distance > tExit)
          continue; // cut away by a second section, past the kept wedge
        if (beats(distance, *mesh)) {
          const uint32_t faceId = geo.triangleFaces[t];
          closestOwner = mesh.get();
          closestHit.hit = true;
          closestHit.cap = false;
          closestHit.distance = distance;
          // From the WORLD ray at the same parameter, not by transforming
          // the local point back: same answer, one fewer matrix.
          closestHit.point = ray.origin + ray.direction * distance;
          // Geometric normal of the hit triangle (points outward)
          closestHit.normal = glm::normalize(mesh->normalToWorld *
                                             glm::cross(v1 - v0, v2 - v0));
          closestHit.meshId = mesh->meshId;
          closestHit.faceIndex = faceId;
        }
      }
    }

    // Inside this body at the cut: the cap is what is visible there, and it
    // sits at the plane — in front of anything the ray goes on to reach,
    // including this same body's far wall. `<=` so it also wins against a
    // surface lying exactly on the plane, which is the cap's own outline.
    if (sectioned && geo.solid && lastCrossingEnters &&
        tEnter <= closestHit.distance) {
      closestOwner = mesh.get();
      closestHit.hit = true;
      closestHit.cap = true;
      closestHit.distance = tEnter;
      closestHit.point = ray.origin + ray.direction * tEnter;
      // The cap faces out of the kept material, which is where the plane's
      // normal points (material is removed where dot(n, p) > w).
      closestHit.normal = enterNormal;
      closestHit.meshId = mesh->meshId;
      closestHit.faceIndex = lastCrossingFace;
    }

    LOG_TRACE("  Mesh {}: {} faces checked", mesh->meshId, geo.faces.size());
  }

  // Always show hit/miss results, but only detailed info occasionally
  if (closestHit.hit) {
    LOG_DEBUG("HIT: face {} on mesh {} (dist: {})", closestHit.faceIndex,
              closestHit.meshId, closestHit.distance);
  } else {
    LOG_TRACE("MISS: No face intersection found");
  }

  return closestHit;
}

EdgeHit FaceSelector::PickEdge(const Ray& ray) const {
  return PickEdge(ray, PickFace(ray));
}

EdgeHit FaceSelector::PickEdge(const Ray& ray, const RayHit& occluder) const {
  // Pick radius as an angle off the ray (~0.8° ≈ a handful of pixels through
  // the default lens, and as many through any other), so the tolerance tracks
  // zoom without needing the camera.
  const float tanPickAngle = 0.014f * ray.lens;
  constexpr float kMinRadius = 1e-4f; // absolute floor very close to the eye

  EdgeHit best;
  float bestAngular = std::numeric_limits<float>::max();

  // Occlusion reference: the surface the same ray hits first. Checked per
  // candidate inside the loop — an occluded edge can be the *angular* best
  // (e.g. a view down a box diagonal lines up the far corner's edges with
  // the near corner's) and must lose to a visible one, not veto the pick.
  // This is a depth tolerance, not a screen-pick tolerance: scaling it by
  // camera distance admits visibly hidden edges on ordinary-sized parts.
  constexpr float kOcclusionDepthEpsilon = 1e-2f; // mm, tessellation slack

  for (const auto& mesh : m_meshes) {
    // The edges of a mesh the ray cannot reach cannot be picked either. The
    // box is grown by the pick radius at the mesh's own depth, because an
    // edge is pickable from slightly OUTSIDE the surface it bounds — a
    // silhouette edge is exactly on the box, and clipping it to the box
    // would make the outline of every part unclickable.
    if (!mesh->hasBounds)
      continue;
    {
      const glm::vec3 c = 0.5f * (mesh->boundsMin + mesh->boundsMax);
      const float depth = glm::dot(c - ray.origin, ray.direction);
      const float pad =
          std::max(tanPickAngle * std::max(depth, 0.0f), kMinRadius);
      if (!RayHitsBounds(ray, mesh->boundsMin - glm::vec3(pad),
                         mesh->boundsMax + glm::vec3(pad)))
        continue;
    }
    const auto& polylines = mesh->geo->edgePolylines;
    for (size_t e = 0; e < polylines.size(); e++) {
      const auto& poly = polylines[e];
      for (size_t i = 0; i + 1 < poly.size(); i++) {
        const glm::vec3 p0 =
            glm::vec3(mesh->transform * glm::vec4(poly[i], 1.0f));
        const glm::vec3 p1 =
            glm::vec3(mesh->transform * glm::vec4(poly[i + 1], 1.0f));

        // Closest approach between the ray (o + t·d, t ≥ 0) and the
        // segment p0 + s·(p1 − p0), s ∈ [0,1].
        const glm::vec3 u = ray.direction; // unit
        const glm::vec3 v = p1 - p0;
        const glm::vec3 w = ray.origin - p0;
        const float b = glm::dot(u, v);
        const float c = glm::dot(v, v);
        const float d = glm::dot(u, w);
        const float ee = glm::dot(v, w);
        const float denom = c - b * b; // ≥ 0; 0 when parallel
        float s = (denom > 1e-12f) ? (ee - b * d) / denom : 0.0f;
        s = glm::clamp(s, 0.0f, 1.0f);
        const glm::vec3 onSeg = p0 + s * v;
        const float t = glm::dot(onSeg - ray.origin, u);
        if (t <= 0.0f)
          continue; // behind the eye
        const float perp = glm::length(onSeg - (ray.origin + t * u));

        const float radius = std::max(tanPickAngle * t, kMinRadius);
        if (perp > radius)
          continue;
        // Cut away by a section: invisible, so unpickable. Tested on the
        // point itself (it is near the ray, not on it) and only here, once a
        // candidate is already under the cursor.
        if (ClippedOut(onSeg))
          continue;
        // An edge behind the first-hit surface isn't pickable. Edges
        // on its boundary/silhouette have the same ray depth apart
        // from tessellation noise, so only a small absolute slack is
        // appropriate. The former 5%-of-camera-distance allowance
        // made hidden, differently oriented edges win a click.
        //
        // That comparison settles a convex edge, whose faces fall away from
        // it. Beside a CONCAVE edge the cursor's ray lands on one of the
        // edge's own faces, which rises toward the eye: nearer than the edge
        // by far more than the slack, so an inside corner was never picked.
        // Deeper than the cursor's surface therefore only raises the
        // question, and the sight line to the edge point itself answers it.
        if (occluder.hit && t > occluder.distance + kOcclusionDepthEpsilon) {
          Ray sight;
          sight.origin = ray.origin;
          const float reach = glm::length(onSeg - ray.origin);
          sight.direction = (onSeg - ray.origin) / reach;
          const RayHit inFront = PickFace(sight);
          if (inFront.hit && inFront.distance < reach - kOcclusionDepthEpsilon)
            continue;
        }
        const float angular = perp / t;
        // Ties go to the NEAREST, and the tie case is not exotic: looking
        // straight down a bore, the ray is COLLINEAR with every rim in the
        // stack, so `perp` is zero for all of them and every angular error is
        // zero. A strictly-less comparison then leaves the winner to mesh
        // registration order, and it handed back the bottom rim of the lowest
        // plate — 20 mm behind the cursor, with nothing occluding it because
        // you are looking through the hole. A fastener derived from that goes
        // in from the wrong side and looks plausible.
        //
        // One hundredth of the pick radius: well under a pixel, so this only
        // fires between edges nobody could aim between, and no pick that was
        // already decided changes.
        const float angularTie = tanPickAngle * 0.01f;
        const bool first = !best.hit;
        const bool better = angular < bestAngular - angularTie;
        const bool nearerTie =
            !first && angular < bestAngular + angularTie && t < best.distance;
        if (first || better || nearerTie) {
          // The bar stays the BEST angle seen, not the accepted one, so a run
          // of nearer-but-slightly-worse candidates cannot walk it outward.
          bestAngular = std::min(bestAngular, angular);
          best.hit = true;
          best.distance = t;
          best.point = onSeg;
          best.meshId = mesh->meshId;
          best.edgeIndex = static_cast<uint32_t>(e);
        }
      }
    }
  }

  return best;
}

bool FaceSelector::RayTriangleIntersect(const Ray& ray, const glm::vec3& v0,
                                        const glm::vec3& v1,
                                        const glm::vec3& v2, float& distance,
                                        glm::vec3& hitPoint) const {
  const float EPSILON = 0.0000001f;

  glm::vec3 edge1 = v1 - v0;
  glm::vec3 edge2 = v2 - v0;
  glm::vec3 h = glm::cross(ray.direction, edge2);
  float a = glm::dot(edge1, h);

  if (a > -EPSILON && a < EPSILON) {
    return false; // Ray is parallel to triangle
  }

  float f = 1.0f / a;
  glm::vec3 s = ray.origin - v0;
  float u = f * glm::dot(s, h);

  if (u < 0.0f || u > 1.0f) {
    return false;
  }

  glm::vec3 q = glm::cross(s, edge1);
  float v = f * glm::dot(ray.direction, q);

  if (v < 0.0f || u + v > 1.0f) {
    return false;
  }

  float t = f * glm::dot(edge2, q);

  if (t > EPSILON) {
    distance = t;
    hitPoint = ray.origin + ray.direction * t;
    return true;
  }

  return false; // Line intersection but not ray intersection
}

const Face* FaceSelector::GetSelectedFace() const {
  if (!m_hasSelection)
    return nullptr;
  const MeshData* mesh = Find(m_selectedMeshId);
  if (mesh == nullptr || m_selectedFaceIndex >= mesh->geo->faces.size())
    return nullptr;
  m_selectedFace = WorldFace(*mesh, m_selectedFaceIndex);
  return &m_selectedFace;
}

const Face* FaceSelector::GetHoveredFace() const {
  if (!m_hasHover)
    return nullptr;
  const MeshData* mesh = Find(m_hoveredMeshId);
  if (mesh == nullptr || m_hoveredFaceIndex >= mesh->geo->faces.size())
    return nullptr;
  m_hoveredFace = WorldFace(*mesh, m_hoveredFaceIndex);
  return &m_hoveredFace;
}

void FaceSelector::SetSelectedFace(uint32_t meshId, uint32_t faceIndex) {
  m_selectedMeshId = meshId;
  m_selectedFaceIndex = faceIndex;
  m_hasSelection = true;
}

void FaceSelector::SetHoveredFace(uint32_t meshId, uint32_t faceIndex) {
  m_hoveredMeshId = meshId;
  m_hoveredFaceIndex = faceIndex;
  m_hasHover = true;
}

void FaceSelector::ClearSelection() {
  m_hasSelection = false;
  m_selectedMeshId = 0;
  m_selectedFaceIndex = 0;
}

void FaceSelector::ClearHover() {
  m_hasHover = false;
  m_hoveredMeshId = 0;
  m_hoveredFaceIndex = 0;
}

bool FaceSelector::GetFaceVertexRange(uint32_t meshId, uint32_t faceIndex,
                                      uint32_t& firstVertex,
                                      uint32_t& vertexCount) const {
  const MeshData* mesh = Find(meshId);
  if (mesh == nullptr || faceIndex >= mesh->geo->faces.size())
    return false;
  firstVertex = mesh->geo->faces[faceIndex].firstVertex;
  vertexCount = mesh->geo->faces[faceIndex].vertexCount;
  return vertexCount > 0;
}

bool FaceSelector::ForEachFaceTriangle(
    uint32_t meshId, uint32_t faceIndex,
    const std::function<void(const glm::vec3&, const glm::vec3&,
                             const glm::vec3&)>& fn) const {
  const MeshData* mesh = Find(meshId);
  if (mesh == nullptr || faceIndex >= mesh->geo->faces.size())
    return false;
  const PickGeometry& geo = *mesh->geo;
  const auto world = [&](uint32_t idx) {
    return glm::vec3(mesh->transform * glm::vec4(geo.positions[idx], 1.0f));
  };
  for (size_t t = 0; t < geo.triangleFaces.size(); t++) {
    if (geo.triangleFaces[t] != faceIndex)
      continue;
    fn(world(geo.indices[t * 3]), world(geo.indices[t * 3 + 1]),
       world(geo.indices[t * 3 + 2]));
  }
  return true;
}

float FaceSelector::GetFaceArea(uint32_t meshId, uint32_t faceIndex) const {
  float area = 0.0f;
  ForEachFaceTriangle(
      meshId, faceIndex,
      [&](const glm::vec3& a, const glm::vec3& b, const glm::vec3& c) {
        area += 0.5f * glm::length(glm::cross(b - a, c - a));
      });
  return area;
}

glm::vec3 FaceSelector::GetFaceNormal(uint32_t meshId,
                                      uint32_t faceIndex) const {
  const MeshData* mesh = Find(meshId);
  if (mesh == nullptr || faceIndex >= mesh->geo->faces.size())
    return glm::vec3(0.0f, 0.0f, 1.0f); // Default normal
  return WorldFace(*mesh, faceIndex).normal;
}

glm::vec3 FaceSelector::GetFaceCenter(uint32_t meshId,
                                      uint32_t faceIndex) const {
  const MeshData* mesh = Find(meshId);
  if (mesh == nullptr || faceIndex >= mesh->geo->faces.size())
    return glm::vec3(0.0f); // Default center
  return WorldFace(*mesh, faceIndex).center;
}
