// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// An ASSEMBLY CUT (docs/assemblies/README.md#assembly-cuts): a cut the
// assembly makes through the parts it places -- a hole drilled through a
// stack, a slot through a housing and its cover -- where they stand, leaving
// each part's own document as designed. An object of the assembly in its one
// id space, like an opening; what it cuts is a copy of each placed part
// (Document::CutByAssembly), made by assembly::Flatten, so everything that
// reads the placed geometry (render, mass, BOM, STEP, drawings, sections,
// clashes) reads the cut, and the mates and the solve read the part as
// designed.
//
// Plain data and the geometry of one cut in one part's frame; Flatten applies
// it (core/AssemblySolve.cpp).

#include "core/OpeningCut.h"

#include <glm/glm.hpp>

#include <cstdint>
#include <string>
#include <vector>

struct Body;

// An outline cut out of a plane (`extrude`), or round holes at points on it
// (`hole`).
enum class AssemblyCutKind { Extrude, Hole };

struct AssemblyCut {
  uint64_t id = 0;
  std::string name;
  AssemblyCutKind kind = AssemblyCutKind::Extrude;
  // The occurrence of this document the plane rides (a cut drawn on a part's
  // face moves with that part); 0 = the assembly's own frame.
  uint64_t on = 0;
  // Its plane, in `on`'s frame. The cut goes INTO -normal (the normal points
  // out of the material, as a face's does); xDir is the outlines' U axis.
  opening::Plane plane;
  // Extrude: closed outlines in the plane's (u, v), mm.
  std::vector<opening::Loop> profile;
  // Hole: the drilled diameter, mm, at each point of `points` (the plane's
  // (u, v)). With a fit (`fitThread` "M6", `fitKind` close | normal | loose)
  // the diameter is derived from it (parts::HoleDiameter) and kept here.
  double holeDiameterMm = 0.0;
  std::string fitThread;
  std::string fitKind;
  std::vector<glm::dvec2> points;
  // How far: through everything on the cut's side of the plane (and on both
  // sides with `bothSides`), or `depthMm` from the plane.
  bool throughAll = true;
  bool bothSides = false;
  double depthMm = 0.0;
  // The occurrences of this document it cuts (a sub-assembly placement: every
  // part under it). Empty: every part it passes through.
  std::vector<uint64_t> targets;

  bool operator==(const AssemblyCut&) const = default;
};

namespace assemblycut {

// "extrude" | "hole", and back (false for anything else).
const char* KindName(AssemblyCutKind k);
[[nodiscard]] bool KindFromName(const std::string& name, AssemblyCutKind& out);

// What is wrong with the cut as data, or "": a plane that is not one, an
// extrude with no outline or one that is not closed, a hole with no point or
// no size, a depth that is not positive. Checked before anything changes.
std::string Refusal(const AssemblyCut& cut);

// The closed outlines it cuts in its plane: the profile, or a circle of the
// hole's diameter at each point.
std::vector<opening::Loop> LoopsOf(const AssemblyCut& cut);

// One prism in a part's frame: `loops` on a plane whose origin is the
// prism's START, swept `lengthMm` along -normal.
struct Tool {
  opening::Plane plane;
  double lengthMm = 0.0;
  // How far past the cut's own plane, along the normal, the prism starts
  // beyond the hair every tool starts outside it: a through cut keyed from
  // past the part's far side (ToolIn). Not in the key: a pushed cut starts
  // on the cut's plane (AssemblyCutPush.h).
  double pastPlaneMm = 0.0;
  std::vector<opening::Loop> loops;
  uint64_t tag = 0; // names the faces it makes (the cut's id, high bit set)
};

// The cut placed in a part's frame. `planeToPart` takes the cut's plane frame
// (its `on` frame) to the part's; `lo`/`hi` is the part's box, which sets how
// far a through cut reaches. False when the part lies wholly on the side of
// the plane the cut does not go to.
[[nodiscard]] bool ToolIn(const AssemblyCut& cut, const glm::dmat4& planeToPart,
                          const glm::dvec3& lo, const glm::dvec3& hi,
                          Tool& out);

// A key of the tools as geometry in the part's frame: two placements cut the
// same way in their own frames have one key (rounded to 1e-6 mm), and a
// circle's key does not depend on the plane's x direction, so a part turning
// about its hole's axis keeps it.
uint64_t KeyOf(const std::vector<Tool>& tools);

// The bodies with every tool subtracted (reference and mesh bodies are left
// as they are), and what each tool removed, mm^3, in order. `error` names a
// boolean the kernel could not make; the bodies are then the input's.
struct Result {
  std::vector<Body> bodies;
  std::vector<double> removedMm3;
  std::string error;
};
Result Cut(const std::vector<Body>& bodies, const std::vector<Tool>& tools);

} // namespace assemblycut
