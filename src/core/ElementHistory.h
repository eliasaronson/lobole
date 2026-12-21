// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include <BRepTools_History.hxx>
#include <Message_ProgressRange.hxx>
#include <TopTools_ListOfShape.hxx>

#include "cad/CADKernel.h"
#include "core/ElementMap.h"
#include "core/Feature.h"                 // Body
#include "core/features/BooleanFeature.h" // BooleanOp
#include "core/features/FilletFeature.h"  // EdgeBlendOp

#include <glm/glm.hpp>

#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <vector>

class BRepTools_History;

// Propagation of stable element names through history-reporting OCC operations
// (topological naming, T5). Each function keeps the OCC maker alive, folds its
// Modified/Generated/IsDeleted reports into a BRepTools_History, and rewrites
// the inputs' MappedNames onto the result shape: a face/edge the op leaves
// untouched keeps its name verbatim; a Modified element appends ";M<tag>"; a
// Generated element appends ";G<tag>"; when one input becomes several, each
// piece is told apart by the faces only it touches, "<name>;M<tag>[a|b]"
// (docs/modeling/toponaming.md#split-pieces), with an ordinal ".<i>" only
// where nothing else does; whatever history misses is named by the U/L
// fallback passes; and a last pass leaves no two elements one name. Names key
// on the result's face/edge indices (the same walk GenerateMesh, picking and
// ElementMap use), so references keep resolving across regenerations.
namespace topo {

// A clean-up of a boolean's result that is part of the same operation: given
// the boolean's result, returns the cleaned shape and records its history
// from that result in `history` (OCC's Modified/Generated/Removed), or
// returns a null shape for "leave it as it is". The boolean's own history is
// composed with it (BRepTools_History::Merge) before anything is named, so a
// face the clean-up leaves alone is named exactly as the bare boolean names
// it, and two pieces it merges take the one name their original had. A
// modelled thread uses it to merge away the footprint its square end draws
// on a shoulder (ThreadFeature.cpp).
using RefineResult = std::function<TopoDS_Shape(const TopoDS_Shape& result,
                                                BRepTools_History& history)>;

// Boolean of two named shapes. `out` receives the propagated map for the
// result (boolean section edges not reached by history seed "<tag>/seam<i>").
// Returns an invalid CADShape on failure, with `out` cleared and, when OCC
// reported a reason, a diagnostic in *error (may be null). Either input
// map may be empty — the op still runs, the result just carries fewer names.
// `fuzzy` > 0 runs it with OCC's fuzzy option at that tolerance and
// NON-destructively (cad::BuildNonDestructive): the one retry a refused body
// boolean gets (CheckedBooleanNamed, core/BodyMode.h). `refine` (optional)
// cleans the result up before it is named (RefineResult). `progress`
// (optional) is the range the kernel reports to and asks whether to stop:
// a direct edit's deadline (directedit::MakeDeadline) ends a boolean that
// outruns it, which then fails as one that did not complete. `ranOn`
// (optional) receives the copies of the operands the kernel ran on: a face
// of the result that the boolean kept whole is THEIR face, never the
// caller's (BooleanRefusal skips the target's kept faces by that identity).
struct BooleanOperands {
  TopoDS_Shape target, tool;
};
CADShape BooleanNamed(BooleanOp op, const CADShape& target,
                      const ElementMap& targetMap, const CADShape& tool,
                      const ElementMap& toolMap, uint64_t featureTag,
                      ElementMap& out, std::string* error = nullptr,
                      double fuzzy = 0.0, const RefineResult& refine = {},
                      const Message_ProgressRange& progress = {},
                      BooleanOperands* ranOn = nullptr);

// Names for `result` from a history the caller built itself, for a chain of
// operations that stands for one boolean of `target` and `tool` (the worm
// wheel's teeth cut by replication, WormGear.h's CutSpacesBySectors): every
// face and edge of either input is placed as BooleanNamed places it —
// kept, ";M", ";G" — then the U/L passes. There are no section edges.
ElementMap NamesThroughHistory(const CADShape& target,
                               const ElementMap& targetMap,
                               const CADShape& tool, const ElementMap& toolMap,
                               const BRepTools_History& history,
                               const CADShape& result, uint64_t featureTag);
// The same for an operation on ONE shape (Refine's UnifySameDomain): a face
// it leaves alone keeps its name verbatim, so a refined body's bearing seat
// is still the reference a study load, a fit or a mate made to it.
//
// `keepWholeFaces` false drops that last rule: a direct edit
// (core/DirectEdit.h) MEANS the faces it reports modified -- a face
// it offset, extended or trimmed is "<name>;M<tag>" even when one input face
// became it whole, so what referenced the face sees that it moved.
ElementMap NamesThroughHistory(const CADShape& input, const ElementMap& map,
                               const BRepTools_History& history,
                               const CADShape& result, uint64_t featureTag,
                               bool keepWholeFaces = true);

// The names, in `map`, of the faces of `whole` that are also faces of `part`
// (a builder's report naming some of its input's faces: a compound of them,
// or one face), in index order. A face of `part` that is no face of `whole`
// is left out.
std::vector<std::string> FaceNamesIn(const TopoDS_Shape& part,
                                     const TopoDS_Shape& whole,
                                     const ElementMap& map);

// Every face and edge of `shape`, as the argument list BRepTools_History's
// template constructor needs to be built from a maker (handing it the solid
// alone yields a silently empty history): for an operation on one shape --
// a shell, a draft -- named through NamesThroughHistory above.
TopTools_ListOfShape HistoryArguments(const TopoDS_Shape& shape);

// The edges the blend builder takes in for `edgeIndices`, contour by
// contour, when they are only added, not built (on a copy): the picked
// edges and every edge its tangent propagation adds, as indices of `body`'s
// edge map, and whether the contour closes on itself. What the size that
// fits measures two blends meeting across a face against
// (docs/modeling/README.md#bounds-that-refuse). Empty when the builder
// refused the edges.
struct BlendContour {
  std::vector<int> edges;
  bool closed = false;
};
std::vector<BlendContour> EdgeBlendContours(const CADShape& body,
                                            const std::vector<int>& edgeIndices,
                                            EdgeBlendOp op);

// What the blend builder says when the edges are only added, not built
// (EdgeBlendNamed's first half, on a copy): the tangent-chain walk failing,
// or an edge it took into no contour. Empty when it took them all. Cheap
// beside the build: Feature::WhyRefusedOn asks it.
std::string EdgeBlendRefusal(const CADShape& body, const ElementMap& bodyMap,
                             const std::vector<int>& edgeIndices,
                             EdgeBlendOp op, double radiusOrDistance);

// Constant-radius fillet or chamfer of the given edges (edgeIndex space,
// the ElementMap convention). Blend faces are named
// "<spineEdgeName>;G<featureTag>" via the maker's Generated (the spine edge
// is removed-but-generating, so its own name dies — references to it fail,
// as intended); adjacent support faces keep their names via Modified; fillet
// corner patches are covered by the U-then-L fallback. On failure returns an
// invalid CADShape and, when OCC reports faulty contours, a diagnostic in
// *error (may be null), and in *failure (may be null) whether it was the
// build that failed -- a size that may not fit -- rather than the edges, and
// where the faulty contours are (" — near (x, y, z)", or empty). It builds
// on the body with the splits it meets merged (MergeBesideBlend), or, with
// `merge` false, on the body as it is.
struct EdgeBlendFailure {
  bool atBuild = false;
  std::string places;
  // Not a failure: the builder's tangent walk ran on past a crease to an
  // edge nobody picked, and blended it (the feature's warning).
  std::string runOn;
};
CADShape EdgeBlendNamed(const CADShape& body, const ElementMap& bodyMap,
                        const std::vector<int>& edgeIndices, EdgeBlendOp op,
                        double radiusOrDistance, uint64_t featureTag,
                        ElementMap& out, std::string* error,
                        EdgeBlendFailure* failure = nullptr, bool merge = true);

// The same blend built and not named: what the size search (core/BlendFit.h)
// tries. Invalid when the builder failed. `merge` false: the body is one
// BlendBody already gave, its splits merged.
CADShape EdgeBlendUnnamed(const CADShape& body,
                          const std::vector<int>& edgeIndices, EdgeBlendOp op,
                          double radiusOrDistance, bool merge = true);

// What a blend builds on (docs/modeling/README.md#a-blend-beside-a-split):
// `shape` with every split the blend meets merged -- an edge between two
// faces on one surface (what an `add` leaves until a Refine) that shares a
// vertex with an edge of the blend, picked or brought in by its tangent
// chain, or lies between two planes one of which the blend touches -- and
// nothing else. `edges` are the picked edges' indices on the
// merged shape; `history` runs from `shape` to it, null when nothing was
// merged (then `merged` is `shape` itself and `edges` the input's).
struct MergedForBlend {
  TopoDS_Shape merged;
  std::vector<int> edges;
  Handle(BRepTools_History) history;
};
MergedForBlend MergeBesideBlend(const TopoDS_Shape& shape,
                                const std::vector<int>& edgeIndices,
                                EdgeBlendOp op);

// The body the size that fits measures (core/BlendFit.h): `body` merged as
// MergeBesideBlend merges it, its faces named as the input's (a merged face
// by its first piece), and the picked edges' indices on it in `edges`.
// `body` itself, unchanged, when nothing is merged.
Body BlendBody(const Body& body, const std::vector<int>& edgeIndices,
               EdgeBlendOp op, std::vector<int>& edges);

// Fixed names for a primitive's output (box/sphere/cylinder/import): every
// face "<prefix>/face<i>" in index order — stable because a primitive's
// topology never changes with its dimensions — then the U/L passes for its
// edges. The memo's "Primitives: fixed names" rule, so blends can reference
// primitive edges too. `prefix` is normally the feature tag; a multi-body
// import appends its body ordinal ("<tag>/b1") so two bodies of one feature
// never share names.
void NamePrimitiveElements(const CADShape& shape, const std::string& prefix,
                           ElementMap& out);

// Names for one connected piece of an already-named shape. Every face and
// edge of `part` that IS an element of `whole` (same TopoDS shape, which a
// TopExp walk of a compound guarantees) takes that element's name. No history
// is involved and none is needed: the pieces of a split share their faces with
// the shape they came out of. Used where a fused result is split back into
// connected solids — a pattern's instances, which may touch and merge.
void NamesOfSubShape(const CADShape& whole, const ElementMap& wholeMap,
                     const CADShape& part, ElementMap& out);

// The U and L fallback passes alone, for builders whose history already
// seeded `map` (extrude/revolve): U — a named face names its still-unnamed
// boundary edges "<faceName>;U<localIdx>" (localIdx is the edge's place
// among every unique boundary edge, named or not, sorted by the edge's own
// geometry -- its midpoint, then length, curve type and end points -- never
// by the order the kernel handed the face back, which follows shape
// addresses; edges whose keys tie take no U name); L —
// an unnamed face takes its sorted boundary-edge names joined with ',' plus
// ";L". OCC history is genuinely incomplete for lower-dimensional elements,
// so these are what give edges (fillet spines!) their stable names.
void ApplyFallbackPasses(const CADShape& shape, ElementMap& map);

// The fallback passes, then every name made unique (a repeated one takes
// ".1", ".2"... in index order, the first keeping it): how every naming
// operation ends (BooleanNamed's result included).
void ApplyFinishNames(const CADShape& shape, ElementMap& map);

// Why `name` does not resolve on `map`, as the error a feature reports:
// "<what> '<name>' was split by <feature> into '<a>' and '<b>'; pick the one
// you meant" when the face or edge it named is now several pieces (none, or
// more than one, bounded by all it was bounded by), else "<what> '<name>' no
// longer exists". `featureLabel` names the splitting feature ("Slot (4)");
// without one it is "feature 4". The ONE builder of that sentence:
// tests/test_conventions.cpp fails on the literal anywhere else.
//
// A piece whose whole is there without any step of the feature that split
// it -- the cut moved off the part -- is not gone: it says so with
// PieceNowWhole's sentence, `picked` (the ref's recorded count, 0 unknown)
// in it.
enum class ElementKind { Face, Edge };
std::string
UnresolvedReason(const ElementMap& map, const std::string& name,
                 ElementKind kind, const std::string& what,
                 const std::function<std::string(uint64_t)>& featureLabel = {},
                 uint32_t picked = 0);
// The same for a reference during a regeneration: the bodies `ref.featureId`
// created are searched, and features are named from the context.
std::string UnresolvedReason(const RegenContext& ctx, const ElementRef& ref,
                             ElementKind kind, const std::string& what);
// The same over a list of bodies, features named by id.
std::string UnresolvedReason(const std::vector<Body>& bodies,
                             const ElementRef& ref, ElementKind kind,
                             const std::string& what);

// ---- Pick counts (docs/modeling/toponaming.md#pick-counts) -----------------
// A reference records how many pieces the element it names was one of when
// it was picked (ElementRef::pieces); a feature whose result depends on the
// extent of what it picked refuses one that now covers more or less.

// The sketch pieces of `entity` in the sketch feature `tag` swept: the
// entities split from it (SketchFeature::splitFrom, transitively), and the
// sketch's label ("Sketch S (3)"). Empty when it swept none.
struct SketchSplit {
  std::vector<uint32_t> pieces;
  std::string sketch;
};
using SketchSplits = std::function<SketchSplit(uint64_t tag, uint32_t entity)>;
SketchSplits
SketchSplitsOf(const std::vector<std::unique_ptr<Feature>>& features);
SketchSplits SketchSplitsOf(const RegenContext& ctx);

// The current elements of `map` that are pieces of what `name` names, in
// index order: the pieces a feature split its stem into ("<stem>[a|b]"),
// the stem itself when whole, and the faces a sketch split made of its
// entity ("<tag>/g<id>" beside "<tag>/g<piece>"). Empty when none is there.
std::vector<int> PieceIndicesOf(const ElementMap& map, const std::string& name,
                                ElementKind kind,
                                const SketchSplits& sketches = {});
// Their count: what a pick records as ElementRef::pieces.
uint32_t PiecesOf(const ElementMap& map, const std::string& name,
                  ElementKind kind, const SketchSplits& sketches = {});

// How a feature names what it picked in a pick-count error.
struct PickCheck {
  std::string what;  // "edge", "open face", "face to draft"
  std::string verb;  // "re-pick it to <verb> the whole edge": "blend"
  std::string field; // the JSON key RepickHint::field names: "edges"
  // A blend's: whether the builder takes in `others` along with `resolved`
  // (one tangent chain), so a count grown by them builds the same solid.
  std::function<bool(int resolved, const std::vector<int>& others)> absorbs;
};

// The check every such feature runs after its refs resolved on `body`, and
// before it builds: two refs on one element ("fewer"), a piece that is its
// whole again or a whole that is a piece now ("grown"), an element that is
// more pieces than were picked ("more"). The error, or "" -- and then every
// unrecorded count (0) in `refs` is recorded. `hint` (may be null) receives
// the re-pick the sentence names. The ONE builder of these sentences:
// tests/test_conventions.cpp fails on their literals anywhere else.
std::string PickCountChanged(const Body& body, std::vector<ElementRef>& refs,
                             ElementKind kind, const PickCheck& check,
                             const SketchSplits& sketches,
                             const std::function<std::string(uint64_t)>& label,
                             RepickHint* hint);
std::string PickCountChanged(const RegenContext& ctx, const Body& body,
                             std::vector<ElementRef>& refs, ElementKind kind,
                             const PickCheck& check, RepickHint* hint);
// The same for refs the feature resolves itself, later: on the one body
// they all land on, or "" when they do not -- the feature's own resolution
// then says why.
std::string PickCountChanged(const RegenContext& ctx,
                             std::vector<ElementRef>& refs, ElementKind kind,
                             const PickCheck& check, RepickHint* hint);

// "<what> '<name>' was 1 of <picked> pieces when picked and is the whole
// <kind> '<whole>' now (<cause>)<measure>; re-pick it": the grown sentence,
// for UnresolvedReason's piece whose splitting feature no longer touches it.
std::string PieceNowWhole(const std::string& what, const std::string& name,
                          ElementKind kind, uint32_t picked,
                          const std::string& whole, const std::string& cause,
                          const std::string& measure = {});

// The body a reference lands on. Pattern copies and split pieces keep the
// createdBy of the feature that made them, so an id alone does not say which
// body: this is the ONE body with `ref.featureId` whose map resolves
// `ref.name`. Null with `why` set when none does (UnresolvedReason; or, when
// no body has that id but another resolves the name -- a ref naming the
// feature that MADE the element rather than the one that created its body
// -- the id to use instead) or when two do (both named). `what` is the
// element's role in the error ("edge", "face to draft"); `label` names a
// feature by id ("Slot (4)"), "feature 4" without one.
const Body*
FindOwningBody(const std::vector<Body>& bodies, const ElementRef& ref,
               ElementKind kind, const std::string& what, std::string* why,
               const std::function<std::string(uint64_t)>& label = {});
Body* FindOwningBody(RegenContext& ctx, const ElementRef& ref, ElementKind kind,
                     const std::string& what, std::string* why);
// FindOwningBody for every ref of one feature, which must all land on the
// same body: null with `why` naming the two bodies when they do not.
const Body*
FindOwningBodyOfAll(const std::vector<Body>& bodies,
                    const std::vector<ElementRef>& refs, ElementKind kind,
                    const std::string& what, std::string* why,
                    const std::function<std::string(uint64_t)>& label = {});
Body* FindOwningBodyOfAll(RegenContext& ctx,
                          const std::vector<ElementRef>& refs, ElementKind kind,
                          const std::string& what, std::string* why);

// 0-based index of `edge` within `shape`'s deduplicated edge order
// (TopExp::MapShapes(TopAbs_EDGE) first-appearance order) — the edgeIndex
// convention ElementMap::edgeNames uses. -1 if absent.
int EdgeIndexOf(const TopoDS_Shape& shape, const TopoDS_Shape& edge);

// An interior point of a polyline: the point at half its total arc length.
// The geometric probe for ResolveEdgeOnBody MUST be interior, never an
// endpoint. A straight B-Rep edge tessellates to just its two endpoints, so
// `poly[poly.size()/2]` is an endpoint — a vertex shared by every edge meeting
// there — which makes ResolveEdgeOnBody's point-to-polyline match resolve to an
// arbitrary incident edge (the "second blend edge snaps to a neighbour" bug).
glm::vec3 PolylineArcMidpoint(const std::vector<glm::vec3>& poly);

// Resolve a picked edge onto another state of its body — by name when
// `pickedName` still resolves on `input`, else geometrically: `probe` (an
// INTERIOR point of the displayed edge — use PolylineArcMidpoint, not an
// endpoint) must lie on the input edge. Edge picking uses this to store blend
// refs against the blend's INPUT body rather than its displayed (already
// blended) output, whose toponames embed the blend's own tag. nullopt = no
// counterpart on `input` (e.g. an edge the blend itself created).
std::optional<ElementRef> ResolveEdgeOnBody(const Body& input,
                                            const std::string& pickedName,
                                            const glm::vec3& probe);

} // namespace topo
