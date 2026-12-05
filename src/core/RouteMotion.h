// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// A route against what is around it, and over a motion
// (docs/assemblies/routing.md#clearance, #over-a-motion): the clearance of
// its tube to every other body, and its checks re-solved at every sample a
// motion study stored, at the length it was cut to. Pure: the assembly, a
// study's samples and the resolvers in, the rows out. The route solve itself
// is core/RouteSolve.h.

#include "core/AssemblySolve.h"
#include "core/MotionStudy.h"
#include "core/Occurrence.h"
#include "core/Route.h"
#include "core/RouteSolve.h"

#include <glm/glm.hpp>

#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace collide {
class Mesh;
}

namespace route {

// The assembly as a study's sample left it: every top-level placement, and
// every moving occurrence inside a flexible placement.
AssemblyDocument PosedAt(const AssemblyDocument& asmDoc,
                         const motion::Sample& s);

// The bodies a run is measured against at one pose: every visible,
// non-reference body of the flattened assembly but the route parts', each
// with its world placement and box. `to`, when not empty, narrows them to
// the leaves under those occurrences (paths of ids from the top: a root,
// or a root and the ids inside it).
class Neighbours {
public:
  Neighbours(const AssemblyDocument& asmDoc,
             const assembly::PartResolver& parts,
             const assembly::AssemblyResolver& assemblies,
             const std::vector<std::vector<uint64_t>>& to = {});
  const std::string& Error() const { return m_error; }

  struct Gap {
    bool any = false;    // a body within the horizon
    double gapMm = 0.0;  // the tube's surface to the body's, less the
                         // mesh's deflection; negative: in it
    std::string body;    // the leaf's path, "Systems (car)/Cooling/..."
    glm::dvec3 at{0.0};  // the centreline point it is nearest
    bool inside = false; // the centreline is inside the body
    double deflectionMm = 0.0;
  };
  // The least gap between `s`'s tube and the bodies, looked for within
  // `horizonMm` of its surface (none nearer: `any` false). A stop's own part
  // is not measured, nor is anything within a stop's stub (and a diameter)
  // of it along the run: the fitting it is in, the clip it passes.
  // `nearest`, when given, gets the nearest few bodies, one row each.
  Gap Clearance(const Route& r, const Solved& s, const Resolution& res,
                double horizonMm, std::vector<Gap>* nearest = nullptr) const;

private:
  struct Leaf {
    std::string path;
    uint64_t root = 0;
    std::vector<uint64_t> inner;
    glm::dmat4 world{1.0}, inverse{1.0};
    mutable std::shared_ptr<const collide::Mesh> mesh;
    const CADShape* shape = nullptr;
    glm::dvec3 lo{0.0}, hi{0.0};
  };
  std::vector<Leaf> m_leaves;
  std::string m_error;
};

// How far past its `clearanceMm` a clearance looks for the nearest body:
// one further than that is reported as "nothing within" it.
inline constexpr double kClearanceHorizonMm = 50.0;

// The clearance check's row (docs/assemblies/routing.md#clearance) of a
// route that declares `clearanceMm`, at this pose: `g` looked for within
// `horizonMm` of the run's surface.
Check ClearanceCheck(const Route& r, const Neighbours::Gap& g, double limitMm,
                     double horizonMm);

// A route's checks over a motion study (docs/assemblies/routing.md
// #over-a-motion). Each sample's poses the assembly (PosedAt), the route is
// resolved there and built at the length it was cut to (its fixed length,
// else the length it has now: a hose is cut once), and the worst of each
// check is kept with the sample it is at.
struct MotionIn {
  const AssemblyDocument* asmDoc = nullptr;
  assembly::PartResolver parts;
  assembly::AssemblyResolver assemblies;
  const motion::Result* run = nullptr;
  std::vector<RouteType> projectTypes;
  std::vector<const Route*> routes;
  bool clearance = true; // measure the routes that declare clearance_mm
  std::vector<std::vector<uint64_t>> clearanceTo;
};
struct PoseRow {
  size_t index = 0;
  double t = 0.0, driver = 0.0;
  bool built = false;
  std::string error;
  double lengthMm = 0.0, tautMm = 0.0, reachMm = 0.0;
  double minRadiusMm = 0.0; // 0: straight
  std::optional<double> clearanceMm;
  std::string nearest;
};
struct RouteMotion {
  uint64_t route = 0;
  std::string error;  // the route could not be checked at all
  bool moves = false; // a node moves relative to the others
  double heldLengthMm = 0.0;
  std::string held; // "fixed", "as cut" (slack or taut), "slack" (a tree)
  std::vector<Check> checks;
  std::vector<PoseRow> poses;
};
std::vector<RouteMotion> OverMotion(const MotionIn& in);

} // namespace route
