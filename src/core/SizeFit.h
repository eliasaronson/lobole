// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// The size that builds (docs/modeling/README.md#the-size-that-fits): what a
// feature whose size does not build says instead of "too large?". One
// search for every feature whose failure a different number cures -- a
// blend's radius (core/BlendFit.h holds its bounds and sentences), a
// Shell's wall, a Draft's angle, an Offset Face's distance, a taper, a
// Rib's thickness -- its budget, its memo and the hint the RPC and the GUI
// read (FitHint, core/Feature.h).

#include "core/Feature.h" // CADShape, FitHint

#include <Message_ProgressIndicator.hxx>
#include <Message_ProgressRange.hxx>

#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <vector>

namespace fit {

// What a bound is about: the face's width from the edge, the width between
// two picked edges, a face's curvature toward the round, a circle's axis
// (a face of revolution leaning toward it from the rim ends there), two
// blends meeting across a planar face, an edge bending in a planar face
// (core/BlendFit.h); the thickness under a face an Offset Face moves in, the
// angle at which a taper closes its profile up.
enum class BoundKind {
  Width,
  Between,
  Curvature,
  Rim,
  Meet,
  Bend,
  Thickness,
  Taper
};

// What cannot fit, for the cost of a look: nothing above `size` does, and
// something below it may still fail. `why` is the geometric fact ("face
// 'F' is 15 mm wide between the two picked edges, so the rounds meet at
// 7.5 mm"), `element` the name of the face or edge it is about.
struct Bound {
  double size = 0.0; // mm, or degrees for an angle's
  std::string why;
  std::string element;
  BoundKind kind = BoundKind::Width;
};

// `v` rounded down to three significant digits: every candidate is one, so
// the size reported is a size that was built. 7.4925 -> 7.49.
double RoundDown3(double v);
// `v` rounded up to three significant digits, for a size whose sizes that
// build lie above a minimum: 1.4925 -> 1.5, so the size reported is on the
// side that builds.
double RoundUp3(double v);

// A size in mm (or degrees) as the sentences print it: 7.49, 10, 0.3.
std::string Mm(double v);

// The steps after the first candidate: a fixed count, so the answer does not
// depend on how busy the machine is.
inline constexpr int kSearchSteps = 8;

// The least blend a search builds: ten times the 1e-4 mm the blend builder
// approximates the faces it rebuilds to (ChFi3d's tolapp3d). Under it a
// round is mostly its approximation, and the builder walks it in steps of
// its size: a 0.6 um round along a pad's 60 mm spline built in 2 s, and
// its faces took 24 s to weigh.
inline constexpr double kLeastBlend = 1e-3; // mm

// What the search established, in the size's magnitude (a signed field --
// an inward offset, a draft leaning out -- is searched on its magnitude and
// reported with its sign, HintOf). `fits` is the largest candidate that
// built (none: nothing did), `fails` the least size known to fail (the
// asked size, or less). `bound` is set when the bound's own candidate
// built, so the bound is why that is the limit.
struct Answer {
  double asked = 0.0;
  std::optional<double> fits;
  double fails = 0.0;
  bool stopped = false;
  // Set when the search went no lower because the next candidate was under
  // SearchOptions::least: the size nothing under was tried.
  double least = 0.0;
  std::optional<Bound> bound;
  // A size the search's bracket said could not build, which did: the
  // builder is not consistent on these edges (OpenCASCADE fails a blend at
  // scattered sizes where its ends meet free-form faces at shallow angles).
  // The one nearest the asked size that was found (ProbeOutside).
  std::optional<double> alsoBuilds;
};

// Thrown by a search's `builds` when its build was stopped part way (a
// Shell's deadline ran out inside the offset): that candidate neither
// built nor failed.
struct Stopped {};

// How a search runs: `steps` after the first candidate, and whether the
// seed is a bound (nothing above it fits, so where its candidate builds it
// is the answer) or only a first guess, after which the search goes on
// between it and the least that failed (a Shell's half its thinnest wall),
// or above it where it built (a Draft's default angle).
struct SearchOptions {
  int steps = kSearchSteps;
  bool seedIsBound = true;
  // No candidate under it is built (a Shell's search passes 0).
  double least = kLeastBlend;
};

// After a search that found no bound: tries a few sizes the bracket says
// cannot build -- above the asked size when nothing built, between the
// largest that built and the asked size otherwise -- and keeps in
// `alsoBuilds` the one nearest the asked size that does. A builder that
// fails at scattered sizes otherwise gets a sentence saying nothing builds,
// or naming a largest when a larger one builds. `cap`, when set, is a size
// past which nothing is tried (a bound that refuses). Up to three builds.
void ProbeOutside(Answer& a, const std::function<bool(double)>& builds,
                  const std::function<bool()>& stop, std::optional<double> cap);

// The largest size that builds, given that `asked` does not. The first
// candidate sits just under `bound` when it is below the asked size (where
// the bound is a true limit, `seedIsBound`, this is the only build); then
// `steps` steps between the largest that built (or zero) and the least that
// failed. `Answer::bound` is set when the seed's candidate is the answer.
// `builds` builds one candidate; `stop` is asked before each, and a stopped
// search reports the bracket it has.
Answer LargestThatBuilds(double asked, const std::optional<Bound>& bound,
                         const std::function<bool(double)>& builds,
                         const std::function<bool()>& stop,
                         SearchOptions options = {});

// Candidates built by every search in this process: what the test of the
// memo below counts.
std::uint64_t CandidatesBuilt();

// Seconds of CPU the calling thread has used: what a search's budget is
// measured in (a busy machine slows the wall clock, not this).
double ThreadCpuS();

// What a search may spend (docs/modeling/README.md#what-a-search-costs):
// three times the CPU the failing build at the asked size cost, at least
// half a second, and nothing at all when that build cost more than 4 s --
// a body that slow to build once is refused with the size asked, unsearched.
// `Spent` is the search's `stop`: asked before each candidate, it is true
// once another build as costly as the failing one would pass the allowance.
// A builder that takes a progress range is handed `Range()`, which stops it
// part way at the allowance (it then throws Stopped from `builds`).
inline constexpr double kSearchShare = 3.0;
inline constexpr double kSearchMaxDrawS = 4.0;
inline constexpr double kSearchLeastS = 0.5;
class Budget {
public:
  // After a failing build that cost `drawS` of CPU; `clock` reads CPU
  // seconds (a test hands one that its fake builder advances).
  explicit Budget(double drawS, std::function<double()> clock = ThreadCpuS);
  // The failing build cost more than kSearchMaxDrawS: no search.
  [[nodiscard]] bool None() const { return m_none; }
  [[nodiscard]] double AllowanceS() const { return m_allowance; }
  [[nodiscard]] double SpentS() const;
  // Also true when the build off the frame was cancelled (heavy::Cancelled).
  [[nodiscard]] bool Spent() const;
  [[nodiscard]] Message_ProgressRange Range();
  // The builder handed Range() was stopped by it.
  [[nodiscard]] bool Expired() const;

private:
  std::function<double()> m_clock;
  double m_draw = 0.0;
  double m_start = 0.0;
  double m_allowance = 0.0;
  bool m_none = false;
  Handle(Message_ProgressIndicator) m_deadline;
};

// What the last search on this thread cost, for the cost test
// (tests/test_size_fit.cpp): the failing build's CPU and the search's.
struct SearchCost {
  double drawS = 0.0;
  double searchS = 0.0;
};
SearchCost LastSearchCost();
void NoteSearchCost(SearchCost c);

// The answer kept with a feature's executed state (copied with it by
// CopyDerivedState), keyed on the input body, the elements (a blend's edges,
// a Shell's open faces, a Draft's faces) and the operation (an EdgeBlendOp,
// or one of the k*Op below): a feature that stays broken is regenerated
// again and again, and a size dragged further past the limit searches once.
inline constexpr int kShellOp = 100;
inline constexpr int kDraftOp = 101;
inline constexpr int kOffsetOp = 102;
// A Shell's search: an offset costs seconds where a blend costs
// milliseconds, so four steps after its first guess. A Draft's, an Offset
// Face's, a taper's and a Rib's are as costly.
inline constexpr int kShellSearchSteps = 4;
struct Memo {
  CADShape body;
  std::vector<int> edges;
  int op = -1;
  Answer answer;
  // The answer for `asked`, when this one holds for it: the same input and
  // a size at or above the one known to fail.
  [[nodiscard]] std::optional<Answer> For(const CADShape& input,
                                          const std::vector<int>& elements,
                                          int operation, double asked) const;
};

// Where nothing builds on several elements, which of them stop it: each
// element built alone at `size` (`buildsAlone(k)` for `names[k]`, at most
// `mostTried` of them, until `stop`), as a clause to append to the
// feature's sentence -- "; alone at 0.002 mm, edge 'E' does not build
// either: leave it out", or "; each edge builds alone at 0.002 mm, so it is
// the edges together that do not". Empty when there is one element or the
// search was stopped before it found anything. `kind` is the element's
// word ("edge", "face"), `unit` the size's, `blends` what to do
// with a set that does not build together ("round them in separate
// blends").
//
// With `buildsTogether` (a set of indices builds at `size`), where every
// element builds alone the set is narrowed to a few that do not build
// together -- halved while a half still fails, then one at a time left
// out while the rest still fail, at most `mostTogether` builds (48: a few
// minutes on a heavy body, where the search by hand took longer) -- and
// named: "; each edge builds alone at 0.002 mm, but 'B' and 'C' do not
// build together: round them in separate blends". A fillet over a walled
// diffuser named nothing, and the generator bisected two hundred edges by
// hand.
struct ElementWords {
  const char* kind = "edge";
  const char* unit = " mm"; // as printed after the number: " mm", "°"
  const char* apart = "round them in separate blends";
};
std::string StoppingElements(
    const std::vector<std::string>& names, double size,
    const std::function<bool(size_t)>& buildsAlone,
    const std::function<bool()>& stop, size_t mostTried = 64,
    const std::function<bool(const std::vector<size_t>&)>& buildsTogether = {},
    size_t mostTogether = 48, ElementWords words = {});
// A blend's: edges, mm.
inline std::string StoppingEdges(
    const std::vector<std::string>& names, double size,
    const std::function<bool(size_t)>& buildsAlone,
    const std::function<bool()>& stop, size_t mostTried = 64,
    const std::function<bool(const std::vector<size_t>&)>& buildsTogether = {},
    size_t mostTogether = 48) {
  return StoppingElements(names, size, buildsAlone, stop, mostTried,
                          buildsTogether, mostTogether);
}

// The FitHint for an answer: the feature's field `param`, its unit ("mm" |
// "deg"), the side the sizes that build lie on, the sign the field's value
// carries (the answer is in magnitudes), basis "built".
FitHint HintOf(const Answer& a, const std::string& param, const char* unit,
               const char* side = "at_most", double sign = 1.0);

// The feature types with a field a size search or a rule's least answers
// (Feature::FitParams): what a fit "reduce" on any other is refused naming.
// test_conventions.cpp holds every type that answers FitParams to it.
const std::vector<std::string>& FitFeatureTypes();

// The one build that confirms a rule's least (an Edge Flange's radius or
// length, a Jog's height, side "at_least"): whether `probe` -- a clone of
// the feature with that field set to it -- builds on a copy of the context's
// bodies, the copies topology only so nothing is written onto the cached
// ones. A probe that fails does not confirm in turn (no recursion).
bool BuildsOnACopy(Feature& probe, const RegenContext& ctx);

// A sentence's tail for an answer: "; the largest angle that builds is 3.2°"
// -- `what` the field's word ("angle", "offset"), `unit` its printed unit
// (" mm", "°"), `sign` as HintOf's. A stopped search reports its bracket,
// nothing that builds says how far down it looked.
std::string LargestClause(const Answer& a, const std::string& what,
                          const char* unit, double sign = 1.0);

} // namespace fit
