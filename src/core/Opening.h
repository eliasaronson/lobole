// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// The opening solve (docs/assemblies/routing.md#openings): pure. Given a
// panel body as it is before the opening's own feature, and what passes
// through it -- a route's centreline and tube, or a part's bodies -- all in
// the panel part's frame, it finds where each crosses the panel, the
// section each needs cut there grown by the clearance, and shapes it. The
// app gathers the inputs and writes the cut (ui/OpeningActions.h).

#include "cad/CADKernel.h"
#include "core/OpeningCut.h"

#include <glm/glm.hpp>

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace opening {

// The solver's revision, hashed into every key: raise it with any change to
// what Build or Merge returns for the same inputs, so an outline a build
// with other code wrote is solved again.
inline constexpr int kRevision = 1;

[[nodiscard]] const char* ShapeName(OpeningShape s);
[[nodiscard]] std::optional<OpeningShape> ShapeFromName(const std::string& s);
[[nodiscard]] std::string ShapeNames(); // "'round', 'outline' or 'rect'"

using Path = std::vector<glm::dvec2>;
using Paths = std::vector<Path>;

// One thing passing, in the panel part's frame.
struct Passing {
  size_t through = 0; // its index in the opening's `through`
  std::string what;   // "route 'Coolant'", "'Bracket'"
  // A run: its centreline (each branch a polyline) and its tube's radius.
  std::vector<std::vector<glm::dvec3>> lines;
  double radiusMm = 0.0;
  // A part: its bodies.
  std::vector<CADShape> bodies;
  OpeningShape shape = OpeningShape::Round;
};

// Where one thing crosses the panel.
struct Crossing {
  size_t through = 0;
  std::string what;
  OpeningShape shape = OpeningShape::Round;
  Plane plane;              // the face it crosses, normal out of the body
  double thicknessMm = 0.0; // the panel's, face to face, there
  glm::dvec3 at{0.0};       // a run's entry, a part's section's centre
  glm::dvec3 dir{0.0};      // a run's direction through it (0 for a part)
  double angleDeg = 0.0;    // a run's angle from the face's normal
  Paths region;             // what passes, grown by the clearance
  Loop shaped;              // the region shaped: the outline it needs
  // The face's outline in the plane's coordinates (outer first, then its
  // holes) and area, before any opening: what the webs and the open
  // fraction are measured against.
  Paths face;
  double faceAreaMm2 = 0.0;
};

// A sheet-metal panel's bend, in the part's frame: a crossing on it is
// refused naming it.
struct Bend {
  std::string name; // the feature that made it
  glm::dvec3 axisOrigin{0.0}, axisDir{0.0, 0.0, 1.0};
  double radiusMm = 0.0; // inside
};

struct Ask {
  CADShape panel; // the body as it is before the opening's feature
  std::string panelName;
  std::vector<Passing> passing;
  double clearanceMm = 0.0;
  std::vector<Bend> bends; // a sheet-metal body's
  double sheetThicknessMm = 0.0;
};

struct Solved {
  std::vector<Crossing> crossings;
  std::string error; // something does not cross, named, with its distance
};

// Every crossing of everything in `ask` through the panel body. A run
// crossing a face that is not flat, or whose two faces are not parallel
// there, a part touching the panel without passing through it, and anything
// that does not reach the panel at all are errors, naming it.
Solved Build(const Ask& ask);

// One crossing of one opening, as Merge reads it.
struct Placed {
  uint64_t opening = 0;
  double minWebMm = 0.0; // 0: twice the panel's thickness there
  const Crossing* crossing = nullptr;
};

// What one opening was cut by, after the merge.
struct Outline {
  uint64_t opening = 0;
  size_t cut = 0;            // index into Merged::cuts
  std::vector<size_t> loops; // indices into that cut's loops
};

struct Merged {
  std::vector<Cut> cuts;
  std::vector<Outline> outlines; // one per opening and face it is cut on
};

// The crossings of every opening of one panel body: on each face plane,
// shaped outlines nearer one another than the larger of their webs are made
// one (a polygon round them both); the rest keep their shape. One Cut per
// plane, as deep as the thickest crossing on it.
Merged Merge(const std::vector<Placed>& placed);

// A loop as a polygon: a circle's circumscribed (every point of the circle
// inside it), a polygon as it is. Counter-clockwise.
Path LoopPath(const Loop& l);

// What the checks say about one opening's outlines on its face.
struct Measured {
  double areaMm2 = 0.0;               // of the outlines it is cut by
  double webToEdgeMm = 0.0;           // to the face's outer edge; 0 for a notch
  bool notch = false;                 // an outline reaches past that edge
  std::optional<double> webToOtherMm; // to the nearest other outline there
  double openFraction = 0.0;          // of the face, every outline on it
};
Measured Measure(const Merged& merged, const Outline& o,
                 const Crossing& anyCrossing);

// What an opening's last solve found, for list_openings and the answers of
// the calls that moved it (ui::SyncOpenings).
struct Report {
  uint64_t partSlot = 0; // the panel's part
  uint64_t bodyId = 0;   // the body cut
  glm::dmat4 world{1.0}; // the panel's placement: its part frame to the
                         // assembly's, where the answers state positions
  std::vector<Crossing> crossings;
  std::vector<Cut> cuts;          // every cut of that body, merged
  std::vector<Outline> outlines;  // this opening's, into `cuts`
  std::vector<Measured> measured; // parallel to `outlines`
  // Per crossing: the least gap actually left, measured on the built
  // panel; nullopt where it could not be measured.
  std::vector<std::optional<double>> gapMm;
  // The other placements of the panel's part, which show the cut too.
  std::vector<uint64_t> alsoShownBy;
};

// The least gap left at crossing `c` between what passes (`p`) and the
// panel body as BUILT (`built`, the cut in it), near the crossing: a run's
// tube along its direction there, a part's bodies against the panel within
// the crossing's reach. 0 where they touch or overlap; nullopt when the
// kernel cannot say.
std::optional<double> GapAt(const Crossing& c, const Passing& p,
                            const CADShape& built);

// The least distance between two closed polygons' boundaries, 0 when they
// cross.
double PathGap(const Path& a, const Path& b);

} // namespace opening
