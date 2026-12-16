// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// The pair checks a motion run makes, shared by the run (MotionStudy.cpp)
// and the range search (MateRange.cpp): every body of a flattened assembly
// placed with its world box, the box test, the mesh classification and the
// exact boolean (non-destructive:
// docs/inspect/README.md#query-booleans-are-non-destructive).
// Internal to src/core: nothing outside those two reads it.

#include "core/AssemblySolve.h"
#include "core/Measure.h"
#include "core/MotionStudy.h"

#include <glm/glm.hpp>

#include <cstdint>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace collide {
class Mesh;
class ExactContactCache;
} // namespace collide

namespace motion::pairs {

// What a clash check keys a body by: its top-level occurrence and, inside a
// FLEXIBLE placement (v129), the occurrence of that placement's sub-assembly
// it belongs to — a plunger and its barrel are two keys under one root, and
// are checked against each other. {root, 0} everywhere else.
using Key = std::pair<uint64_t, uint64_t>;

// One placed body at one pose, for the pair sweep.
struct Placed {
  Key key; // {top-level occurrence, inner occurrence or 0}
  std::string name;
  const Body* body = nullptr;
  glm::dmat4 world{1.0};
  glm::dvec3 lo{0.0}, hi{0.0}; // world box
};

// One pair's answer.
struct Hit {
  bool cached = false;
  bool hit = false, known = false;
  bool touching = false; // a mesh check: met on the surface only
  // false: an open mesh body crosses the other, a clash that bounds no
  // volume (docs/inspect/README.md#mesh-bodies-in-the-contact-checks)
  bool volumeKnown = true;
  double volume = 0.0, deflection = 0.0;
  glm::dvec3 centroid{0.0}, bboxMin{0.0}, bboxMax{0.0};
  // The press fits the exact check relieved (Measure::SetContact).
  std::vector<Measure::SetContact::PressFit> pressFits;
  // ... and the snap hooks' noses.
  std::vector<Measure::SetContact::SnapEngagement> snaps;
};

// The collision mesh of a LOCAL body, built once (on the calling thread:
// tessellating mutates the shape) and placed by matrix after. A mesh body's
// is its own triangles, whatever the deflection asked.
std::shared_ptr<const collide::Mesh> MeshFor(MeshCache& cache, const Body& body,
                                             double deflectionMm);

// The exact boolean, volume only (`hit` = more than 1e-9 mm3 of overlap).
Hit ExactHit(const Placed& a, const Placed& b,
             collide::ExactContactCache* contacts);
// The exact answer without a boolean, or nullopt: one `contacts` holds (null:
// none), or, given both bodies' meshes, a clear pair they prove apart
// (Measure::ProvenApart), which `contacts` then holds as it would the
// boolean's. Writes nothing to the bodies.
std::optional<Hit> KnownHit(const Placed& a, const Placed& b,
                            const collide::Mesh* meshA,
                            const collide::Mesh* meshB,
                            collide::ExactContactCache* contacts);
// The meshes: overlapping, touching (met on a surface only) or clear.
Hit MeshHit(const Placed& a, const Placed& b, MeshCache& meshes,
            double deflectionMm);
bool BoxesOverlap(const Placed& a, const Placed& b);

// Every visible, non-reference body of the flattened assembly, placed.
// `flexible` holds the roots whose insides are keyed per leaf.
std::vector<Placed> PlaceBodies(const AssemblyDocument& asmDoc,
                                const std::vector<assembly::FlatInstance>& flat,
                                const std::set<uint64_t>& flexible);

} // namespace motion::pairs
