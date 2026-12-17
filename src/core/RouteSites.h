// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// Where clips can hold a run (docs/assemblies/routing.md#clip-sites): the
// supports a route wants so that no stretch between two holds is longer
// than a spacing, each support's window along the centreline, and in each
// window the places a clip may sit -- off a stop's stub, on a straight of a
// hard line or where a hose turns less than the clip's bore allows, over a
// surface of the bodies it may be fixed to that stands square to the run at
// the clip's reach (or further, by a stand-off). Pure: a solved route and
// route::Fields in, the sites out. It changes nothing; clip_route
// (ui/RouteActions.h) places clips there.

#include "core/Route.h"
#include "core/RouteField.h"
#include "core/RouteMotion.h"
#include "core/RouteSolve.h"

#include <glm/glm.hpp>

#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace collide {
class Mesh;
}

namespace route {

// The clip a site is for: how far its seat stands from its bore's axis,
// how wide it is along the run, its bore, and -- when it is a part -- its
// mesh in its bore frame (origin on the bore's axis, Z along it), what its
// clearance to the bodies around is measured with.
struct ClipShape {
  double reachMm = 0.0; // the bore's axis to the seat's plane
  double widthMm = 0.0; // along the run
  double boreMm = 0.0;  // 0: the run's own diameter (no play)
  std::optional<double>
      stubMm; // the bore frame's route stub, when it states one
  // The direction from the bore's axis to its seat, in the bore frame (unit,
  // square to Z).
  glm::dvec3 seatDir{0.0, -1.0, 0.0};
  std::shared_ptr<const collide::Mesh> mesh;
  glm::dmat4 meshToBore{
      1.0}; // the mesh's (the part's) frame into the bore frame
};

// A spacer under a clip that stands off its surface: how much of the
// stand-off it fills, and its body in the frame on its face against the
// surface (Z toward the clip).
struct SpacerShape {
  double heightMm = 0.0;
  std::shared_ptr<const collide::Mesh> mesh;
  glm::dmat4 meshToFoot{1.0};
};

// How far a run may turn under a clip of `clip`'s width before it no longer
// passes through its bore: the play the bore leaves over the width
// (atan((bore - od) / width)), at least kSquareDeg.
inline constexpr double kSquareDeg = 1.0; // clip_off_straight's axis tolerance
double ClipPlayDeg(const ClipShape& clip, double odMm);

// Where a spacer's foot frame stands under a clip at `foot` on a surface
// facing the run along `n`: its Z the clip seat's normal, its X along the
// run. A hard line's clip lies along its straight, leaning off the surface
// by as much as the run does, and the spacer leans with it (welded or bonded
// at that angle) so the bolt through the clip's ear stays on the spacer's
// hole; a hose's or cable's clip is turned square (ClipAxis), and the spacer
// stands square off the surface.
glm::dmat4 SpacerFootFrame(const Route& r, const ClipShape& clip,
                           const SpacerShape& spacer, const glm::dvec3& foot,
                           const glm::dvec3& t, const glm::dvec3& n);

// The clip's bore frame in the assembly at a site: its origin at `origin`,
// its Z along the run's direction `t`, its seat toward -`n` (the surface's
// normal toward the run, square to `t`).
glm::dmat4 ClipBoreFrame(const ClipShape& clip, const glm::dvec3& origin,
                         const glm::dvec3& t, const glm::dvec3& n);

// The axis a clip's bore is placed along at a site: the run's direction
// `t`, and for a hose or cable -- which follows its clip -- that direction
// turned square to the surface's normal `n` (by no more than the bore's
// play: the square rule), so the clip's seat lies flat on the surface, or
// on a spacer standing square off it, and the run passes straight through
// its bore. A hard line's clip lies along its straight.
glm::dvec3 ClipAxis(const Route& r, const glm::dvec3& t, const glm::dvec3& n);

// One place a clip may sit: at arc length `sMm` along branch `branch` (from
// its first node), the run there and the surface under it.
struct SiteCandidate {
  size_t branch = 0;
  double sMm = 0.0;
  glm::dvec3 at{0.0};        // the centreline point
  glm::dvec3 direction{0.0}; // the run's direction there
  size_t leaf = SIZE_MAX;    // index into the `on` field's leaves
  std::string on;            // its path
  uint64_t onRoot = 0;       // the leaf, as a mate's connector names it
  std::vector<uint64_t> onInner;
  size_t onBody = 0;
  glm::dvec3 foot{0.0};    // the nearest point of its surface
  glm::dvec3 normal{0.0};  // out of the surface, toward the run
  double offsetMm = 0.0;   // the run's axis to the surface
  double standOffMm = 0.0; // what a spacer must make up; 0 when it seats
  std::optional<double> clearanceMm; // the clip's own gap to keep_clear
  std::string clearOf;               // the body that gap is to
  double spanBeforeMm = 0.0, spanAfterMm = 0.0; // to the holds either side
  // "" when it is a candidate; else the rule it breaks, in words
  std::string rule;     // "stub", "bend", "turn", "square", "edge",
                        // "too_near", "too_far", "clearance", "inside",
                        // "spacer", "motion"
  std::string rejected; // the sentence
  int sample = -1;      // the motion sample a "motion" rejection is at
  bool checkedOverMotion = false;
  // The clip's placement at this site (bore frame to the assembly): its
  // bore on the run at `at` (seated: on the surface at the clip's reach),
  // its Z along `direction`, its seat toward the surface.
  glm::dmat4 boreFrame{1.0};
};

// One support the route wants: its window along a branch, its candidates
// best first (seated before stood off, then nearest the window's middle),
// and the one chosen (-1: none, `unsupported`).
struct SiteWindow {
  size_t branch = 0;
  double loMm = 0.0, hiMm = 0.0;     // the window, arc length along the branch
  uint64_t fromNode = 0, toNode = 0; // the holds bounding its stretch
  std::vector<SiteCandidate> candidates;
  int chosen = -1;
  // with no candidate: the nearest surface and why it was not taken, and
  // the longest stretch between holds that leaves
  std::string nearestBody;
  double nearestMm = 0.0;
  std::string why;
  double stretchMm = 0.0;
};

// Scores a candidate over a motion (stage 6): "" when it holds at every
// sample, else why not, with the sample. Null: none asked.
using SiteMotionCheck =
    std::function<std::string(SiteCandidate& c, int* sample)>;

struct SitesIn {
  const Route* route = nullptr;
  const Solved* solved = nullptr;
  const std::vector<ResolvedNode>* nodes = nullptr; // the route resolved
  double spacingMm = 0.0;
  std::optional<uint64_t> from, to; // a chain's nodes bounding the search
  ClipShape clip;
  double maxStandOffMm = 0.0;
  const Field* on = nullptr;        // the bodies a clip may be fixed to
  const Field* keepClear = nullptr; // the bodies its clip keeps clear of
  SiteMotionCheck overMotion;
  // Under a clip that stands off: such a place is a site only where it fills
  // the stand-off (its thickness within half the run's diameter of it) clear
  // of `keepClear`.
  std::optional<SpacerShape> spacer;
};

struct Sites {
  std::string error; // refused: nothing searched
  double spacingMm = 0.0;
  double stepMm = 0.0; // how finely the run was walked
  double playDeg = 0.0;
  std::vector<SiteWindow> supports;
  // branches between two breakouts that take no clip: what holds the run
  // round them is near enough to keep the spacing through them
  std::vector<size_t> bridged;
  // every place a rule turned down, nearest the windows' middles first
  std::vector<SiteCandidate> rejected;
  // the longest stretch between holds once the chosen sites hold it
  double longestMm = 0.0;
};

// The supports `in.route` wants and where each may go
// (docs/assemblies/routing.md#clip-sites).
Sites FindClipSites(const SitesIn& in);

// How many times a clip at a place has been measured against a body round it
// in this process, and how many times walked to tell a touch from an overlap:
// what a test counts to show that a search asks only what it has to.
uint64_t ClipClearanceTests();
uint64_t ClipOverlapWalks();

// The site at the centreline point nearest `point` on leaf `leaf` of `in.on`,
// judged by the same rules (its spans left 0): what clip_route re-examines
// a site it is handed with. `found` false when the branch has no point
// there.
SiteCandidate SiteAt(const SitesIn& in, const glm::dvec3& point, size_t leaf,
                     bool* found);

// A clip's site over a motion study (docs/assemblies/routing.md
// #clip-sites-over-a-motion): the check FindClipSites asks of each
// candidate. One on a body that keeps its place relative to every stop of
// the run passes as it is; one on a body that moves relative to them is
// clipped in where it stands now -- the route with a stop there solved,
// then held as a motion holds it (HoldOverMotion: cut once) -- and built at
// every sample with the clip riding its body. The first sample where that
// run does not build, or where a span to the clip bends under its radius,
// rejects it, naming the sample. Built blind (no clearance steering).
// Null with `why` when the route cannot be held over the study at all.
struct SitesMotionIn {
  MotionIn motion; // the assembly, resolvers, the study's run, project types
  const Route* route = nullptr;
  Section section;
  std::vector<std::vector<uint64_t>> onPaths; // what the search's `on` is of
  double clipBoreMm = 0.0;
  std::optional<double> clipStubMm;
};
// In two steps, as a motion's check is (PrepareOverMotion): the documents
// read, then the rest, which any thread may do. `on` is the search's
// (SitesIn::on); it and `in.route` outlive the check, which two threads may
// ask at once.
struct SitesMotionWork;
std::shared_ptr<SitesMotionWork>
PrepareClipSitesOverMotion(const SitesMotionIn& in);
SiteMotionCheck ClipSitesOverMotion(SitesMotionWork& work, const Field& on,
                                    std::string* why,
                                    const Progress& progress = {});

// `r` and its resolution with a clip stop `clip` inserted at arc length `s`
// of branch `branch` of `solved` (a chain: between the nodes it falls
// between; a tree: its segment split): what a site is judged with.
void WithClip(Route& r, Resolution& res, const Solved& solved, size_t branch,
              double s, const ResolvedNode& clip);

} // namespace route
