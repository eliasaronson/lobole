// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// Whether a sweep crosses itself, asked before it is built. MakePipeShell
// sweeps a section through itself without complaint and BRepCheck passes
// the solid; only check_geometry's deep check sees it
// (docs/modeling/README.md#a-sweep-that-crosses-itself-is-refused).

#include "core/features/SweepFeature.h" // SweepFrame

#include <BRepOffsetAPI_MakePipeShell.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Dir.hxx>
#include <gp_Pnt.hxx>

#include <optional>
#include <string>
#include <vector>

namespace sweepcheck {

// Sets `shell` up as SweepSectionsAlongSpine sweeps: mitred corners, the
// frame (or the guide, which supersedes it) and the sections, in order.
// False when a section is null.
bool Configure(BRepOffsetAPI_MakePipeShell& shell,
               const std::vector<TopoDS_Wire>& profiles, SweepFrame frame,
               const TopoDS_Wire& guide, bool scaleToGuide,
               const gp_Dir& binormal);

// Two places on `spine` closer than 2 `radius` that lie further apart along
// it than pi `radius`: where a tube of that radius runs through itself
// (a bend no tighter than the radius keeps nearer places 2r apart). The
// path is sampled at most r/8 apart (up to 20000 points).
struct SelfApproach {
  double distance = 0.0;
  gp_Pnt a, b;
};
std::optional<SelfApproach> PathSelfApproach(const TopoDS_Wire& spine,
                                             double radius);

// Where the swept body crosses itself.
struct Crossing {
  enum class Kind {
    // The path bends tighter than the section reaches toward the bend's
    // centre: the inside of the bend folds back through itself.
    Fold,
    // The section runs into the body further along the path.
    Meet,
  };
  Kind kind = Kind::Fold;
  gp_Pnt at;            // where
  double along = 0.0;   // how far along the path, mm, at `at`
  double alongTo = 0.0; // Meet: how far along the part it runs into is
  double bend = 0.0;    // Fold: the path's bend radius there, mm
  double reach = 0.0;   // Fold: how far the section reaches toward its centre
  double length = 0.0;  // the path's length, mm
};

// What the check did, for tests and the timings it is held to.
struct Stats {
  bool detailed = false; // past the quick test, the sections were sampled
  int sections = 0;
  int points = 0; // per section
};

// Whether sweeping `profiles` along `spine` as SweepSectionsAlongSpine does
// crosses itself. First the path alone: when no place on it bends tighter
// than the sections reach from it, and it comes back nowhere within twice
// that reach, no two sections can meet, which answers every ordinary sweep.
// Otherwise the sweep's own sections (MakePipeShell::Simulate) are sampled
// along the path, and the body's side, a mesh of their boundaries, is asked
// for a section that folds back against the way the path goes and for two
// stretches of it that cross. So a flat profile wide across a gentle bend,
// which a bounding radius would refuse, passes.
std::optional<Crossing> CrossesItself(const std::vector<TopoDS_Wire>& profiles,
                                      const TopoDS_Wire& spine,
                                      SweepFrame frame,
                                      const TopoDS_Wire& guide = TopoDS_Wire(),
                                      bool scaleToGuide = false,
                                      const gp_Dir& binormal = gp_Dir(0, 0, 1),
                                      Stats* stats = nullptr);

// The refusal: "<what> runs into itself: ...", with the numbers.
std::string Sentence(const Crossing& c, const std::string& what);

} // namespace sweepcheck
