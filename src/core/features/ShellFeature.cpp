// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/features/ShellFeature.h"

#include "cad/Integrate.h"
#include "cad/OccPatches.h"
#include "cad/OccSignals.h"
#include "core/BlendFit.h"
#include "core/DirectEdit.h" // MakeDeadline, BuilderBudgetS
#include "core/HeavyBuild.h" // Cancelled
#include "core/Measure.h"    // InvalidReasons
#include "core/ModelSpace.h"
#include "core/features/OffsetFaceFeature.h" // WallsUnder

#include "common/Logger.h"
#include "core/ElementHistory.h"

#include <BRepAlgoAPI_Cut.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepBuilderAPI_MakeSolid.hxx>
#include <BRepClass3d.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepGProp.hxx>
#include <BRepLib.hxx>
#include <BRepOffsetAPI_MakeThickSolid.hxx>
#include <BRepTools_History.hxx>
#include <BRep_Builder.hxx>
#include <GProp_GProps.hxx>
#include <Standard_Failure.hxx>
#include <Standard_Type.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_ListOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Iterator.hxx>
#include <TopoDS_Shell.hxx>
#include <TopoDS_Solid.hxx>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <optional>
#include <string>
#include <vector>

namespace {

std::string Mm(double v) {
  char buf[32];
  std::snprintf(buf, sizeof buf, "%.4g", v);
  return buf;
}

// The offset builder's tolerance, under the wall it builds: the 1e-3 it
// always had for an ordinary wall, a hundredth of one under 0.1 mm.
double OffsetTolerance(double thickness) {
  return std::min(1.0e-3, 1.0e-2 * thickness);
}

// A solid of one closed shell, the right way out.
TopoDS_Solid SolidOf(const TopoDS_Shell& shell) {
  TopoDS_Solid solid = BRepBuilderAPI_MakeSolid(shell).Solid();
  BRepLib::OrientClosedSolid(solid);
  return solid;
}

// The offset builder's answer to a face opened where the cavity's wall
// would end -- the flat floor of a blind hole level with the inside of the
// wall: it keeps the floor on the outer shell and makes the cavity a closed
// shell of its own whose end lies on it, two faces on each other with no
// wall between. BRepCheck passes that; a self-interference check and every
// boolean on the body refuse it. Cutting each cavity from the solid of the
// outer shell is the shell asked for: where the two lie on each other
// neither is left, and the cavity opens into the hole. A cavity is said to
// touch when it comes within `touch`, the offset's own tolerance, of the
// outer shell, which no wall the offset made does. `shape` is replaced and
// the cut's history merged into `history`; empty, or why the cut failed.
// Through the two, an opened face reads as modified into the rim the cut
// leaves round the opening, and would hand it its name; the rim is made
// from the opened face (`opened`), as an opening's rim is.
std::string OpenTouchingCavities(TopoDS_Shape& shape, double touch,
                                 const TopTools_ListOfShape& opened,
                                 BRepTools_History& history) {
  std::vector<TopoDS_Shape> solids;
  for (TopExp_Explorer ex(shape, TopAbs_SOLID); ex.More(); ex.Next())
    solids.push_back(ex.Current());
  double openedArea = 0.0;
  for (const TopoDS_Shape& face : opened) {
    GProp_GProps props;
    BRepGProp::SurfaceProperties(face, props);
    openedArea += props.Mass();
  }
  bool changed = false;
  for (TopoDS_Shape& solidShape : solids) {
    const TopoDS_Solid solid = TopoDS::Solid(solidShape);
    const TopoDS_Shell outer = BRepClass3d::OuterShell(solid);
    std::vector<TopoDS_Shell> inner;
    bool touches = false;
    for (TopoDS_Iterator it(solid); it.More(); it.Next()) {
      if (it.Value().ShapeType() != TopAbs_SHELL || it.Value().IsSame(outer))
        continue;
      inner.push_back(TopoDS::Shell(it.Value()));
      const BRepExtrema_DistShapeShape gap(outer, inner.back());
      touches = touches || (gap.IsDone() && gap.Value() <= touch);
    }
    if (!touches)
      continue;
    TopTools_ListOfShape args, tools;
    BRep_Builder builder;
    TopoDS_Compound all;
    builder.MakeCompound(all);
    const TopoDS_Solid outerSolid = SolidOf(outer);
    args.Append(outerSolid);
    builder.Add(all, args.First());
    for (const TopoDS_Shell& cavity : inner) {
      tools.Append(SolidOf(cavity));
      builder.Add(all, tools.Last());
    }
    BRepAlgoAPI_Cut cut;
    cut.SetArguments(args);
    cut.SetTools(tools);
    cut.Build();
    if (!cut.IsDone() || cut.HasErrors())
      return "shell left its cavity lying on the outside where a face was "
             "opened, and cutting it open there failed";
    // A cavity that only lies on the outer shell is all inside it, so the
    // cut takes what the offset said it took, to the sheet `touch` thick a
    // gap at the opening leaves. One that takes less runs out through a face
    // that was to keep its wall (the offset forgot a pocket: its walls and
    // floor went with the cut, a valid solid with a hole nobody asked for).
    const double offset = cad::VolumeOf(solid),
                 left = cad::VolumeOf(cut.Shape());
    if (std::abs(left - offset) >
        touch * openedArea + 1e-6 * std::abs(cad::VolumeOf(outerSolid)))
      return "shell missed a wall it should keep: OpenCASCADE's cavity does "
             "not stay inside the body (with its walls the shell would hold " +
             Mm(offset) + " mm3, and opened there it holds " + Mm(left) +
             " mm3)";
    TopoDS_Shape opened;
    int count = 0;
    for (TopExp_Explorer ex(cut.Shape(), TopAbs_SOLID); ex.More(); ex.Next())
      opened = ex.Current(), count++;
    if (count != 1)
      return "shell left its cavity lying on the outside where a face was "
             "opened, and cutting it open there left " +
             std::to_string(count) + " solids";
    history.Merge(BRepTools_History(topo::HistoryArguments(all), cut));
    solidShape = opened;
    changed = true;
  }
  if (!changed)
    return {};
  for (const TopoDS_Shape& face : opened) {
    const TopTools_ListOfShape rims = history.Modified(face);
    for (const TopoDS_Shape& rim : rims)
      history.AddGenerated(face, rim);
  }
  if (solids.size() == 1) {
    shape = solids.front();
  } else {
    TopoDS_Compound c;
    BRep_Builder builder;
    builder.MakeCompound(c);
    for (const TopoDS_Shape& s : solids)
      builder.Add(c, s);
    shape = c;
  }
  return {};
}

// One build of the shell of `body` from `input`, a copy of the body's shape.
// Empty on success with `out` and `map` set, else why it failed.
std::string ShellOnce(const Body& body, const TopoDS_Shape& input,
                      const TopTools_ListOfShape& remove, double thickness,
                      const Message_ProgressRange& range, uint64_t featureTag,
                      std::optional<CADShape>& out, ElementMap& map) {
  try {
    // Negative offset hollows inward, leaving a wall of `thickness`; the
    // selected faces are removed (open shell).
    BRepOffsetAPI_MakeThickSolid maker;
    // In an OCC signal scope (cad/OccSignals.h): the offset builder faults
    // rather than failing on walls it cannot make.
    if (const auto why = occsig::RunCatchingOccSignals([&] {
          maker.MakeThickSolidByJoin(
              input, remove, -thickness, OffsetTolerance(thickness),
              BRepOffset_Skin, Standard_False, Standard_False, GeomAbs_Arc,
              Standard_False, range);
        }))
      return "shell failed inside OpenCASCADE (" + *why +
             "); a thinner wall usually builds";
    if (!maker.IsDone())
      return "shell failed (wall too thick for the geometry?)";
    TopoDS_Shape built = maker.Shape();
    const Handle(BRepTools_History) history =
        new BRepTools_History(topo::HistoryArguments(input), maker);
    if (std::string no = OpenTouchingCavities(built, OffsetTolerance(thickness),
                                              remove, *history);
        !no.empty())
      return no + "; a thinner wall usually builds";
    CADShape result(built);
    if (!result.IsValid() || result.Volume() < 1e-9)
      return "shell produced no solid (an empty result); a thinner wall "
             "usually builds";
    if (const std::string bad = Measure::InvalidReasons(result); !bad.empty())
      return "shell produced an invalid solid (" + bad +
             "); a thinner wall usually builds";
    // OCC can report success and hand back the INPUT solid (a wall thicker
    // than the geometry allows, or an offset that self-intersects around a
    // hole). Opening a face always removes material, so a result that did
    // not shrink is a silent failure — and it used to commit as a no-op
    // feature that looked fine in the tree.
    // Two different failures, told apart: the input handed back unchanged,
    // and a result that GREW (an offset that went outward somewhere).
    const double before = body.shape.Volume(), after = result.Volume();
    if (std::abs(after - before) <= 1e-9 * std::max(1.0, before))
      return "shell had no effect: OpenCASCADE handed the body back "
             "unchanged (" +
             Mm(before) + " mm3) for a " + Mm(thickness) +
             " mm wall; a thinner wall, or another open face, usually builds";
    if (after > before)
      return "shell grew the body from " + Mm(before) + " to " + Mm(after) +
             " mm3 for a " + Mm(thickness) +
             " mm wall: an offset went outward. A thinner wall, or another "
             "open face, usually builds";
    // A shell hollows INWARD, so it can never reach past the body's own
    // outside. The offset builder sometimes moved a face outward instead (a
    // revolve with a bore in its floor, shelled 4.6 mm: its floor went 4.6
    // mm down) and the result was a valid, wrong solid (tools/fuzz.py).
    {
      glm::dvec3 lo0, hi0, lo1, hi1;
      body.shape.GetBoundingBox(lo0, hi0, /*tight=*/true);
      result.GetBoundingBox(lo1, hi1, /*tight=*/true);
      const double slack = 1e-6 * glm::length(hi0 - lo0) + 1e-6;
      for (int a = 0; a < 3; a++) {
        const double past = std::max(lo0[a] - lo1[a], hi1[a] - hi0[a]);
        if (past > slack)
          return "shell grew the body " + std::to_string(past) +
                 " mm past its own outside along " + std::string(1, "xyz"[a]) +
                 ": OpenCASCADE offset a face the wrong way. A thinner "
                 "wall, or another open face, usually builds";
      }
    }
    // Valid to BRepCheck and wrong: a face of the shell lying on one it
    // does not bound (an opened floor between walls kept as a lid of no
    // thickness, where OpenTouchingCavities did not open it), or an edge a
    // micrometre long where two offset faces nearly meet; and an end the
    // builder could not close, left open by a gap its tolerances cover
    // (docs/modeling/README.md#a-reshaping-feature-keeps-only-a-valid-solid).
    if (const std::string gap = Measure::LooseGapLeft(body.shape, result);
        !gap.empty())
      return "shell left a solid that crosses itself (" + gap +
             "); a thinner wall usually builds";
    if (const std::string grew =
            Measure::ToleranceGrowth({body.shape}, {result});
        !grew.empty())
      return "shell " + grew + "; a thinner wall usually builds";
    // Names through the builder's own history: a face a shell leaves alone
    // keeps its name, one it moved keeps it with ";M<id>", one it made from
    // an edge or a face is named by that ";G<id>". Fresh "<id>/faceN" names
    // numbered the faces in the order the builder happened to hand them
    // back, which changed from one run to the next: a draft on a shelled
    // body's inner wall picked a different face after a rebuild from nothing
    // (tools/fuzz.py). Built on a copy, the names come through the copy:
    // BRepBuilderAPI_Copy rebuilds the shape sub-shape for sub-shape, so the
    // copy's explorer order -- and with it every index-keyed name of the
    // body's map -- is the body's. (Through a history from the body to the
    // copy, every face the shell left alone read as modified, ";M<id>".)
    // A cavity cut open (OpenTouchingCavities) is in the same history.
    map = topo::NamesThroughHistory(CADShape(input), body.elementMap, *history,
                                    result, featureTag);
    out = std::move(result);
    return {};
  } catch (const Standard_Failure& e) {
    // An OCC message can be empty ("shell failed:" said nothing); its type
    // still says what threw.
    const char* said = e.GetMessageString();
    return std::string("shell failed: OpenCASCADE threw ") +
           e.DynamicType()->Name() +
           (said != nullptr && *said ? std::string(" (") + said + ")" : "") +
           "; a thinner wall usually builds";
  }
}

// The builder's reason with the wall that fits after it
// (docs/modeling/README.md#the-size-that-fits): "...; the largest wall that
// fits is 0.7 mm". Its own advice to try a thinner wall goes, since this
// says which.
std::string WithWallThatFits(std::string why, const fit::Answer& a) {
  for (const char* advice : {"; a thinner wall usually builds"})
    if (why.ends_with(advice))
      why.resize(why.size() - std::string_view(advice).size());
  if (a.stopped)
    return why + (a.fits ? "; a wall of " + fit::Mm(*a.fits) +
                               " mm builds and " + fit::Mm(a.fails) +
                               " mm does not (the search ran out of time)"
                         : std::string("; the search for a wall that fits "
                                       "ran out of time"));
  if (a.fits)
    return why + "; the largest wall that fits is " + fit::Mm(*a.fits) + " mm";
  return why + "; no wall builds, down to " + fit::Mm(a.fails) + " mm";
}

} // namespace

ShellFeature::ShellFeature(const std::string& name, uint64_t bodyId,
                           std::vector<ElementRef> openFaces, double thickness)
    : bodyId(bodyId), openFaces(std::move(openFaces)), thickness(thickness) {
  m_name = name;
}

double Round125Down(double raw) {
  const double decade = std::pow(10.0, std::floor(std::log10(raw)));
  const double mant = raw / decade;
  return decade * (mant >= 5.0 ? 5.0 : mant >= 2.0 ? 2.0 : 1.0);
}

namespace {

// Why a wall of `thickness` cannot be shelled out of `body` with the faces
// `open` removed, naming the wall that would fit; empty when nothing here
// says it cannot (the kernel may still refuse). Under an open face the body
// is as thick as a line from it inward runs before it leaves the solid
// (directedit::WallsUnder), and the face the line leaves through moves
// toward the opening by the wall: a wall at or past that thickness breaks
// through. The offset builder took 5-42 s on a gear's flanks to fail, or
// "had no effect" on a body already thin-walled, whose bounding box is not
// its wall. Only under the open faces: where two kept faces face each other
// across less than two walls, the builder can still make a valid shell (a
// bore beside the outside merges into the cavity, tests/fuzz/cases/
// rebuild-139.jsonl), so that is the kernel's to answer.
std::string WallObjection(const Body& body, const std::vector<int>& open,
                          double thickness) {
  if (thickness <= 1e-9)
    return "shell thickness must be positive";
  // A wall at least half the body's thinnest extent leaves no cavity, and
  // BRepOffset given one far past it (1e308) crashed inside the offset
  // builder rather than failing (hostile_params_smoke).
  glm::dvec3 lo, hi;
  body.shape.GetBoundingBox(lo, hi);
  const glm::dvec3 ext = hi - lo;
  const double thinnest = std::min({ext.x, ext.y, ext.z});
  if (!InModelSpace(thickness) || thickness >= 0.5 * thinnest)
    return "shell thickness " + Mm(thickness) +
           " mm is at least half the body's thinnest extent (" + Mm(thinnest) +
           " mm): a wall that thick leaves no cavity";
  const auto walls = directedit::WallsUnder(body, open);
  std::optional<double> limit;
  int at = -1;
  for (size_t i = 0; i < open.size(); i++) {
    if (!walls[i] ||
        std::find(open.begin(), open.end(), walls[i]->exitFace) != open.end())
      continue; // nothing kept across from it
    if (!limit || walls[i]->thickness < *limit) {
      limit = walls[i]->thickness;
      at = open[i];
    }
  }
  if (!limit || thickness < *limit - 1e-9)
    return {};
  const std::string* name = body.elementMap.NameOf(at);
  return "a shell wall of " + Mm(thickness) + " mm breaks through the open " +
         (name != nullptr ? "face '" + *name + "'" : "face") +
         ": the body is " + Mm(*limit) + " mm thick under it. A wall under " +
         Mm(*limit) + " mm (" + Mm(Round125Down(0.5 * *limit)) +
         " mm, say) fits";
}

} // namespace

std::optional<double> ThinnestWall(const Body& body) {
  std::vector<int> all(static_cast<size_t>(body.shape.FaceCount()));
  for (size_t i = 0; i < all.size(); i++)
    all[i] = static_cast<int>(i);
  std::optional<double> least;
  for (const auto& w : directedit::WallsUnder(body, all))
    if (w && (!least || w->thickness < *least))
      least = w->thickness;
  return least;
}

namespace {
// An open face referenced by another feature's id than the shelled body's:
// the body that holds the name says which id to use, as a Fillet's
// refusal does (the face's maker, list_elements' made_by, is not its
// body's creator once a later feature has touched it).
std::string ForeignOpenFace(const std::vector<Body>& bodies,
                            const std::vector<ElementRef>& openFaces,
                            uint64_t bodyId) {
  for (const ElementRef& ref : openFaces) {
    if (ref.featureId == bodyId)
      continue;
    for (const Body& b : bodies)
      if (b.elementMap.Resolve(ref.name))
        return "open face '" + ref.name + "' is named by feature " +
               std::to_string(ref.featureId) + ", but the face is on the " +
               "body feature " + std::to_string(b.createdBy) + " created" +
               (b.createdBy == bodyId
                    ? ": reference it as {feature_id: " +
                          std::to_string(bodyId) + "} (its body's created_by)"
                    : std::string(", not on the shelled body (") +
                          std::to_string(bodyId) + ")");
    return "all open faces must belong to the shelled body (" +
           std::to_string(bodyId) + "); '" + ref.name + "' of feature " +
           std::to_string(ref.featureId) + " is not on it";
  }
  return {};
}
} // namespace

std::string ShellFeature::WhyRefusedOn(const std::vector<Body>& input,
                                       const Document& doc) const {
  (void)doc;
  if (openFaces.empty())
    return {};
  if (std::string no = ForeignOpenFace(input, openFaces, bodyId); !no.empty())
    return no;
  std::string why;
  const Body* body = topo::FindOwningBodyOfAll(
      input, openFaces, topo::ElementKind::Face, "open face", &why);
  if (body == nullptr)
    return why;
  std::vector<int> open;
  for (const ElementRef& ref : openFaces)
    open.push_back(*body->elementMap.Resolve(ref.name));
  return WallObjection(*body, open, thickness);
}

bool ShellFeature::Execute(RegenContext& ctx) {
  if (std::string no = ForeignOpenFace(ctx.bodies, openFaces, bodyId);
      !no.empty()) {
    SetError(no);
    return false;
  }
  // Shell needs at least one open face to hollow through (the standard shell
  // semantics in commercial CAD). A sealed hollow shell is a v2 (a manual
  // offset+cut).
  if (openFaces.empty()) {
    SetError(std::none_of(ctx.bodies.begin(), ctx.bodies.end(),
                          [&](const Body& b) { return b.createdBy == bodyId; })
                 ? "the body to shell no longer exists"
                 : "shell needs at least one open face to remove");
    return false;
  }
  // The body that holds the open faces: a pattern's copies and a split's
  // pieces share the createdBy, and the first of them is not always it.
  std::string why;
  Body* const body = topo::FindOwningBodyOfAll(
      ctx, openFaces, topo::ElementKind::Face, "open face", &why);
  if (body == nullptr) {
    SetError(why);
    return false;
  }
  // A pick that covers more or less than it did is refused
  // (docs/modeling/toponaming.md#pick-counts).
  {
    topo::PickCheck check;
    check.what = "open face";
    check.verb = "open";
    check.field = "open_faces";
    RepickHint repick;
    if (const std::string changed = topo::PickCountChanged(
            ctx, *body, openFaces, topo::ElementKind::Face, check, &repick);
        !changed.empty()) {
      SetError(changed, std::move(repick));
      return false;
    }
  }
  // Collect the faces to remove by their stable names -> current indices ->
  // TopoDS_Face (TopExp_Explorer 0-based order, the ElementMap convention).
  std::vector<int> removeIdx;
  for (const ElementRef& ref : openFaces)
    removeIdx.push_back(*body->elementMap.Resolve(ref.name));
  if (std::string no = WallObjection(*body, removeIdx, thickness);
      !no.empty()) {
    SetError(no);
    return false;
  }
  const TopoDS_Shape& shape = body->shape.GetShape();
  TopTools_ListOfShape facesToRemove;
  int i = 0;
  for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More(); ex.Next(), i++) {
    if (std::find(removeIdx.begin(), removeIdx.end(), i) != removeIdx.end())
      facesToRemove.Append(ex.Current());
  }

  // Stock OCC's offset builder answers by where its input lives in memory,
  // not only by what it is: MakeShells quilts the faces in the order of a map
  // hashed on shape ADDRESS, so a drilled box shelled through a bore's floor
  // came back an invalid solid of five times the volume one build in seven
  // (tests/fuzz/cases/rebuild-139.jsonl, and "A shell builds the same
  // wherever its input lives in memory"). Our builds carry the fix
  // (nix/patches/occt-shell-cap-order.patch); a build against an unpatched
  // OCC -- CI's Ubuntu job, apt's -- still draws. Every bad answer is caught
  // by the checks below, so a failed attempt is retried on a copy of the
  // input -- the same solid at new addresses -- and a shell is refused only
  // when every draw failed. `attempts` bounds what an honest refusal (a wall
  // too thick for the geometry) costs.
  //
  // The first attempt is on a copy too. The offset builder WRITES to its
  // input -- apt's 7.6 raised every edge of a body to its own 1e-3
  // tolerance, and did so on a shell it then refused -- and the body's shape
  // is the previous feature's cached result. A refused shell left the part
  // unlike a rebuild from nothing (tests/fuzz_seeds_smoke.py, on CI's
  // Ubuntu job). The copy is topology only; the geometry is shared.
  //
  // With the patch the draws are fewer -- the same input mostly gives the
  // same answer, and the four more draws of every honest refusal were a
  // fifth of an action-matrix sweep -- but not none: the arc joins'
  // offset faces were still registered in address order, and the
  // toolmaker's clamp's M3 screw built on some copies and not on others.
  // occt-offset-arc-bind-order.patch (upstream's OCCT#1600) fixes that
  // order too, and with it a copy answers as the original does (one answer
  // over 100 draws of each of the screw's eight shells, where six had up to
  // six), so a second draw would only repeat the first. The offset
  // builder's Intersection mode is not a draw: on the matrix's shells it
  // built 106 the arc joins refused, but the one it built on random design
  // 33 left a body the next cut could not cut (it added material), so a
  // refusal is the better answer.
  //
  // Every draw shares one budget, the direct edits' (directedit::
  // BuilderBudgetS, by the faces the offset moves -- all of them): the
  // offset builder stops at its progress checks. A 0.02 mm wall on the
  // worm (golden/v146-worm) ran minutes past the budget inside one
  // edge/face intersection that never looked at it; our kernel asks there
  // too (occt-offset-inter3d-progress.patch).
  const int attempts = occpatch::Carries("occt-offset-arc-bind-order") ? 1
                       : occpatch::Carries("occt-shell-cap-order")     ? 2
                                                                       : 5;
  const double budget =
      directedit::BuilderBudgetS(static_cast<size_t>(body->shape.FaceCount()));
  const Handle(Message_ProgressIndicator) deadline =
      directedit::MakeDeadline(budget);
  std::string error;
  bool gaveUp = false;
  const double drawStart = fit::ThreadCpuS();
  for (int attempt = 0; attempt < attempts; attempt++) {
    BRepBuilderAPI_Copy copy(shape, /*copyGeom=*/false, /*copyMesh=*/false);
    TopTools_ListOfShape remove;
    for (const TopoDS_Shape& f : facesToRemove)
      remove.Append(copy.ModifiedShape(f));
    std::optional<CADShape> result;
    ElementMap map;
    std::string why = ShellOnce(*body, copy.Shape(), remove, thickness,
                                deadline->Start(), GetId(), result, map);
    if (!why.empty() && directedit::Expired(deadline)) {
      error = "shell gave up after " + std::to_string(int(budget)) +
              " s: offsetting this body's " +
              std::to_string(body->shape.FaceCount()) + " faces by a wall of " +
              Mm(thickness) +
              " mm costs more; a thicker wall, or fewer faces, builds faster";
      gaveUp = true;
      break;
    }
    if (why.empty()) {
      if (attempt > 0)
        LOG_INFO("ShellFeature '{}': built on attempt {} of {}", m_name,
                 attempt + 1, attempts);
      body->shape = std::move(*result);
      body->elementMap = std::move(map);
      return true;
    }
    error = std::move(why);
  }
  // What the wall asked cost: the search may spend three times it, and none
  // when it took more than a few seconds (fit::Budget). Inside the whole
  // budget a body of 200 faces searched for minutes, and every refusal of it
  // paid that (the action matrix's gear wheel, 60 s a shell and over).
  const double drawS = fit::ThreadCpuS() - drawStart;
  if (gaveUp || drawS > fit::kSearchMaxDrawS) {
    SetError(error);
    LOG_ERROR("ShellFeature '{}': {} ({} attempts)", m_name, error, attempts);
    return false;
  }
  // The wall does not build: search for the one that does, inside the same
  // deadline (docs/modeling/README.md#the-size-that-fits). The first guess
  // is half the body's thinnest wall, then four steps; an offset costs
  // seconds where a blend costs milliseconds.
  const double asked = thickness.value;
  std::optional<fit::Answer> answer =
      fitMemo.For(body->shape, removeIdx, fit::kShellOp, asked);
  if (!answer) {
    fit::Budget budget(drawS);
    std::optional<fit::Bound> guess;
    if (const auto thin = ThinnestWall(*body))
      guess = fit::Bound{0.5 * *thin, {}, {}, fit::BoundKind::Width};
    answer = fit::LargestThatBuilds(
        asked, guess,
        [&](double wall) {
          BRepBuilderAPI_Copy copy(shape, /*copyGeom=*/false,
                                   /*copyMesh=*/false);
          TopTools_ListOfShape remove;
          for (const TopoDS_Shape& f : facesToRemove)
            remove.Append(copy.ModifiedShape(f));
          std::optional<CADShape> result;
          ElementMap map;
          const bool built = ShellOnce(*body, copy.Shape(), remove, wall,
                                       budget.Range(), GetId(), result, map)
                                 .empty();
          if (!built && budget.Expired())
            throw fit::Stopped{};
          return built;
        },
        [&] { return budget.Spent(); },
        {.steps = fit::kShellSearchSteps, .seedIsBound = false, .least = 0.0});
    fit::NoteSearchCost({drawS, budget.SpentS()});
    fitMemo = fit::Memo{body->shape, removeIdx, fit::kShellOp, *answer};
  }
  FitHint hint = fit::HintOf(*answer, "thickness", "mm");
  error = WithWallThatFits(std::move(error), *answer);
  SetError(error, std::move(hint));
  LOG_ERROR("ShellFeature '{}': {} ({} attempts)", m_name, error, attempts);
  return false;
}
