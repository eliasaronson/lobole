// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/features/OffsetFaceFeature.h"

#include "common/Logger.h"
#include "core/ElementHistory.h"
#include "core/Measure.h"
#include "core/ModelSpace.h"
#include "core/features/ReplaceFaceFeature.h"

#include <BRepBuilderAPI_Copy.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeSolid.hxx>
#include <BRepLib.hxx>
#include <BRepOffset_MakeOffset.hxx>
#include <BRepTools.hxx>
#include <BRepTools_History.hxx>
#include <BRep_Tool.hxx>
#include <GeomAPI_ProjectPointOnSurf.hxx>
#include <GeomLProp_SLProps.hxx>
#include <Geom_OffsetSurface.hxx>
#include <Geom_Surface.hxx>
#include <IntCurvesFace_ShapeIntersector.hxx>
#include <Precision.hxx>
#include <Standard_Failure.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Solid.hxx>
#include <gp_Lin.hxx>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <optional>

OffsetFaceFeature::OffsetFaceFeature(const std::string& name, uint64_t bodyId,
                                     std::vector<ElementRef> faces,
                                     double distance)
    : bodyId(bodyId), faces(std::move(faces)), distance(distance) {
  m_name = name;
}

namespace directedit {

namespace {

std::string Mm(double v) {
  char buf[48];
  std::snprintf(buf, sizeof(buf), "%.4g", v);
  return buf;
}

TopoDS_Face FaceAt(const TopoDS_Shape& shape, int index) {
  int i = 0;
  for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More(); ex.Next(), i++)
    if (i == index)
      return TopoDS::Face(ex.Current());
  return {};
}

// Whether two of the picked faces meet tangentially along an edge.
bool TangentAmongPicked(const Picked& picked) {
  const TopoDS_Shape& shape = picked.body->shape.GetShape();
  TopTools_IndexedMapOfShape faces;
  TopExp::MapShapes(shape, TopAbs_FACE, faces);
  TopTools_IndexedDataMapOfShapeListOfShape parents;
  TopExp::MapShapesAndAncestors(shape, TopAbs_EDGE, TopAbs_FACE, parents);
  for (const int i : picked.indices) {
    const TopoDS_Face face = FaceAt(shape, i);
    for (TopExp_Explorer ex(face, TopAbs_EDGE); ex.More(); ex.Next()) {
      const int at = parents.FindIndex(ex.Current());
      if (at == 0)
        continue;
      for (const TopoDS_Shape& other : parents(at)) {
        const int oi = faces.FindIndex(other) - 1;
        if (other.IsSame(face) ||
            std::find(picked.indices.begin(), picked.indices.end(), oi) ==
                picked.indices.end())
          continue;
        if (Measure::EdgeIsSmooth(TopoDS::Edge(ex.Current()), face,
                                  TopoDS::Face(other)))
          return true;
      }
    }
  }
  return false;
}

// A face on `face`'s surface offset by `distance` along its outward normal
// (the canonical surface where there is one: a cylinder of another radius),
// over the face's own UV box; null when the surface does not offset.
TopoDS_Face OffsetSurfaceFace(const TopoDS_Face& face, double distance) {
  const Handle(Geom_Surface) surf = BRep_Tool::Surface(face);
  if (surf.IsNull())
    return {};
  const double sign = face.Orientation() == TopAbs_REVERSED ? -1.0 : 1.0;
  Handle(Geom_Surface) moved;
  try {
    const Handle(Geom_OffsetSurface) off =
        new Geom_OffsetSurface(surf, sign * distance);
    moved = off->Surface();
    if (moved.IsNull())
      moved = off;
    double u0, u1, v0, v1;
    BRepTools::UVBounds(face, u0, u1, v0, v1);
    BRepBuilderAPI_MakeFace mk(moved, u0, u1, v0, v1, 1e-7);
    return mk.IsDone() ? mk.Face() : TopoDS_Face();
  } catch (const Standard_Failure&) {
    return {};
  }
}

// A picked face whose neighbour across an edge meets it tangentially and is
// not itself picked: offsetting one without the other tears them apart.
std::string TangentNeighbour(const Picked& picked) {
  const TopoDS_Shape& shape = picked.body->shape.GetShape();
  TopTools_IndexedMapOfShape faces;
  TopExp::MapShapes(shape, TopAbs_FACE, faces);
  TopTools_IndexedDataMapOfShapeListOfShape parents;
  TopExp::MapShapesAndAncestors(shape, TopAbs_EDGE, TopAbs_FACE, parents);
  for (size_t k = 0; k < picked.indices.size(); k++) {
    const TopoDS_Face face = FaceAt(shape, picked.indices[k]);
    for (TopExp_Explorer ex(face, TopAbs_EDGE); ex.More(); ex.Next()) {
      const TopoDS_Edge& edge = TopoDS::Edge(ex.Current());
      const int at = parents.FindIndex(edge);
      if (at == 0)
        continue;
      for (const TopoDS_Shape& other : parents(at)) {
        if (other.IsSame(face))
          continue;
        const int oi = faces.FindIndex(other) - 1;
        if (oi < 0 || std::find(picked.indices.begin(), picked.indices.end(),
                                oi) != picked.indices.end())
          continue;
        if (!Measure::EdgeIsSmooth(edge, face, TopoDS::Face(other)))
          continue;
        const std::string* on = picked.body->elementMap.NameOf(oi);
        const std::string otherName = on ? *on : "face " + std::to_string(oi);
        return "offsetting " +
               DescribeFace(*picked.body, picked.indices[k], picked.names[k]) +
               " would tear it from " +
               DescribeFace(*picked.body, oi, otherName) +
               ", which meets it tangentially (a fillet?): offset both "
               "together";
      }
    }
  }
  return {};
}

// BRepOffset_MakeOffset reports an offset face as GENERATED from the face it
// offset; to the edit it is that face, moved: Modified, so it is named
// "<name>;M<tag>" (the history the naming reads, through this adapter).
struct OffsetHistory {
  BRepOffset_MakeOffset& maker;
  TopTools_ListOfShape scratch;
  const TopTools_ListOfShape& Modified(const TopoDS_Shape& s) {
    if (s.ShapeType() != TopAbs_FACE)
      return maker.Modified(s);
    scratch.Clear();
    for (const TopoDS_Shape& m : maker.Modified(s))
      scratch.Append(m);
    for (const TopoDS_Shape& g : maker.Generated(s))
      if (g.ShapeType() == TopAbs_FACE)
        scratch.Append(g);
    return scratch;
  }
  const TopTools_ListOfShape& Generated(const TopoDS_Shape& s) {
    if (s.ShapeType() != TopAbs_FACE)
      return maker.Generated(s);
    scratch.Clear();
    for (const TopoDS_Shape& g : maker.Generated(s))
      if (g.ShapeType() != TopAbs_FACE)
        scratch.Append(g);
    return scratch;
  }
  Standard_Boolean IsDeleted(const TopoDS_Shape& s) {
    if (s.ShapeType() == TopAbs_FACE && !Modified(s).IsEmpty())
      return Standard_False;
    return maker.IsDeleted(s);
  }
};

} // namespace

std::vector<std::optional<WallUnder>>
WallsUnder(const Body& body, const std::vector<int>& faceIndices) {
  return WallsUnder(body.shape.GetShape(), faceIndices);
}

std::vector<std::optional<WallUnder>>
WallsUnder(const TopoDS_Shape& shape, const std::vector<int>& faceIndices) {
  std::vector<std::optional<WallUnder>> out(faceIndices.size());
  if (shape.IsNull())
    return out;
  TopTools_IndexedMapOfShape faces;
  TopExp::MapShapes(shape, TopAbs_FACE, faces);
  IntCurvesFace_ShapeIntersector hit;
  hit.Load(shape, Precision::Confusion());
  for (size_t k = 0; k < faceIndices.size(); k++) {
    const TopoDS_Face face = FaceAt(shape, faceIndices[k]);
    if (face.IsNull())
      continue;
    const auto inset = Measure::FaceInsetOf(face);
    if (!inset)
      continue;
    const Handle(Geom_Surface) surf = BRep_Tool::Surface(face);
    if (surf.IsNull())
      continue;
    const gp_Pnt p(inset->point.x, inset->point.y, inset->point.z);
    GeomAPI_ProjectPointOnSurf proj(p, surf);
    if (!proj.IsDone() || proj.NbPoints() == 0)
      continue;
    double u = 0.0, v = 0.0;
    proj.LowerDistanceParameters(u, v);
    GeomLProp_SLProps props(surf, u, v, 1, Precision::Confusion());
    if (!props.IsNormalDefined())
      continue;
    gp_Dir n = props.Normal();
    if (face.Orientation() == TopAbs_REVERSED)
      n.Reverse();
    // Inward: against the outward normal.
    const gp_Lin line(p, n.Reversed());
    hit.Perform(line, 1e-6, Precision::Infinite());
    if (!hit.IsDone())
      continue;
    for (int i = 1; i <= hit.NbPnt(); i++) {
      const double w = hit.WParameter(i);
      if (w > 1e-5 && (!out[k] || w < out[k]->thickness))
        out[k] = WallUnder{w, faces.FindIndex(hit.Face(i)) - 1};
    }
  }
  return out;
}

std::optional<double> ThicknessUnder(const Body& body, int faceIndex) {
  const auto w = WallsUnder(body, {faceIndex});
  if (!w.front())
    return std::nullopt;
  return w.front()->thickness;
}

std::string OffsetFaces(const Picked& picked, double distance, uint64_t tag,
                        CADShape& out, ElementMap& map, const std::string& op,
                        bool* sizeCures) {
  const Body& body = *picked.body;
  if (sizeCures != nullptr)
    *sizeCures = false;
  if (!InModelSpace(distance) || std::abs(distance) < 1e-6)
    return op + " distance " + Mm(distance) +
           " mm is not a distance to move a face by";
  // A face whose tangent neighbour (a fillet) is not offset with it: the
  // two surfaces never meet again, and BRepOffset quietly offsets the whole
  // tangent chain instead -- faces nobody picked.
  if (std::string tear = TangentNeighbour(picked); !tear.empty())
    return tear;
  if (std::string why = FreeformNeighbour(picked, op, "moves along");
      !why.empty())
    return why;
  if (distance < 0.0) {
    for (size_t k = 0; k < picked.indices.size(); k++) {
      const auto t = ThicknessUnder(body, picked.indices[k]);
      if (t && -distance >= *t - 1e-6)
        return "offsetting `" + picked.names[k] + "` by " + Mm(distance) +
               " mm consumes the body: it is " + Mm(*t) + " mm thick there";
    }
  }
  // From here on what fails is the builders' or the checks' answer at this
  // distance, which another distance may not share.
  if (sizeCures != nullptr)
    *sizeCures = true;
  Expect expect;
  expect.volume =
      distance > 0.0 ? Expect::Volume::Grows : Expect::Volume::Shrinks;
  expect.faces = Expect::Faces::Modified;
  expect.bboxGrowth = std::max(0.0, distance);

  // A face offset is that face put onto its own surface offset by the
  // distance -- a plane moved, a cylinder of another radius -- which Replace
  // Face's cells build exactly (directedit::ReplaceOnto), one face at a time.
  // The offset builder is kept for a set whose faces meet tangentially (a
  // top, its round and the wall below): one face at a time, a moved face no
  // longer meets its unmoved tangent neighbour at all. Elsewhere it refused
  // walls it should move (an imported holder with cradles cut across it: no
  // error, no shape), faulted inside BRepOffset_Inter2d and ran past any
  // budget in its 3D intersections (tools/action_matrix.py's fuzz designs),
  // where the cells do not.
  if (TangentAmongPicked(picked)) {
    // The offset builder quilts its faces in an order that follows addresses
    // (MakeShells; patched in our OCC, nix/patches/occt-shell-cap-order.patch,
    // not in apt's): a result that fails the checks is built again on a fresh
    // copy, as Shell's is, and refused only when every draw failed.
    constexpr int kAttempts = 5;
    // One budget for every draw: five of them at the full budget each is
    // how an honest refusal became a hang.
    const Handle(Message_ProgressIndicator) deadline =
        MakeDeadline(BuilderBudgetS(picked.names.size()));
    std::string error;
    for (int attempt = 0; attempt < kAttempts; attempt++) {
      const Copied copy = CopyFor(body, picked.indices);
      BRepOffset_MakeOffset maker;
      error = Guarded(op + " of " + NameList(picked.names), [&] {
        maker.Initialize(copy.shape, 0.0, Precision::Confusion(),
                         BRepOffset_Skin,
                         /*Intersection=*/Standard_True,
                         /*SelfInter=*/Standard_False, GeomAbs_Intersection,
                         /*Thickening=*/Standard_False,
                         /*RemoveIntEdges=*/Standard_False);
        for (const TopoDS_Shape& f : copy.faces)
          maker.SetOffsetOnFace(TopoDS::Face(f), distance);
        maker.MakeOffsetShape(deadline->Start());
      });
      if (error.empty() && Expired(deadline)) {
        error = op + " of " + NameList(picked.names) + " gave up after " +
                std::to_string(int(BuilderBudgetS(picked.names.size()))) +
                " s: the faces around them are too costly to offset";
        if (sizeCures != nullptr)
          *sizeCures = false;
        return error; // a draw again would cost as much
      }
      // A fault is not drawn again: the builder long-jumped out of its own
      // frames, and running it once more on that heap is how a caught fault
      // becomes an uncaught one (tests/test_direct_edit.cpp's battery holder).
      if (!error.empty()) {
        if (error.find("inside OpenCASCADE") != std::string::npos)
          break;
        continue;
      }
      if (!maker.IsDone() || maker.Shape().IsNull()) {
        error = op + " of " + NameList(picked.names) + " by " + Mm(distance) +
                " mm did not build (OpenCASCADE offset error " +
                std::to_string(static_cast<int>(maker.Error())) + ")";
        continue;
      }
      TopoDS_Shape shape = maker.Shape();
      // Skin mode hands back the offset SHELL where it could not close it into
      // a solid itself (a bore offset into its block): a closed shell is the
      // solid's boundary, made one again, its faces the same.
      if (!TopExp_Explorer(shape, TopAbs_SOLID).More()) {
        TopExp_Explorer shell(shape, TopAbs_SHELL);
        if (shell.More()) {
          BRepBuilderAPI_MakeSolid solid(TopoDS::Shell(shell.Current()));
          if (solid.IsDone()) {
            TopoDS_Solid made = solid.Solid();
            BRepLib::OrientClosedSolid(made);
            shape = made;
          }
        }
      }
      OffsetHistory adapter{maker, {}};
      BRepTools_History history(topo::HistoryArguments(copy.shape), adapter);
      ElementMap names =
          NameThrough(copy.shape, body.elementMap, history, shape, tag);
      const CADShape result(shape);
      RestoreUntouched(body, result, names, tag, picked.names);
      error = CheckResult(body, picked, result, names, tag, expect, op);
      if (error.empty()) {
        if (attempt > 0)
          LOG_INFO("{}: built on attempt {} of {}", op, attempt + 1, kAttempts);
        out = result;
        map = names;
        return {};
      }
    }
    return error;
  }
  Body step = body;
  for (size_t k = 0; k < picked.names.size(); k++) {
    // An earlier step may have trimmed it: then it reads ";M<tag>".
    std::string name = picked.names[k];
    auto at = step.elementMap.Resolve(name);
    if (!at) {
      name += ";M" + std::to_string(tag);
      at = step.elementMap.Resolve(name);
    }
    const auto info = at ? Measure::DescribeFaceAt(step, *at) : std::nullopt;
    if (!info)
      return op + " of " + NameList(picked.names) + ": `" + picked.names[k] +
             "` is gone after the faces before it moved";
    CADShape next;
    ElementMap names;
    std::string why;
    if (info->kind == "plane") {
      const glm::dvec3 n = glm::normalize(info->normal);
      why = ReplaceOntoPlane(step, *at, name, info->centroid + n * distance, n,
                             "its plane moved " + Mm(distance) + " mm", tag,
                             next, names, op);
    } else {
      const TopoDS_Face moved =
          OffsetSurfaceFace(FaceAt(step.shape.GetShape(), *at), distance);
      if (moved.IsNull())
        return op + " of " + DescribeFace(step, *at, name) +
               ": its surface does not offset by " + Mm(distance) + " mm";
      why = ReplaceOntoSurfaceOf(step, *at, name, moved,
                                 "its surface offset " + Mm(distance) + " mm",
                                 tag, next, names, op);
    }
    if (!why.empty())
      return why;
    // Moving a face of area A by d adds or takes about A d: more where its
    // neighbours flare, less where they close in or it is curved, never by
    // a factor of three for a distance the face's own size allows. A cell
    // builder that kept only part of the volume between the face and its
    // target (a neighbour slicing it), or more (a dent filled), still
    // passes every other check.
    {
      const double moved = next.Volume() - step.shape.Volume();
      const double about = info->area * distance;
      if (!(moved / about > 1.0 / 3.0 && moved / about < 3.0))
        return op + " of " + DescribeFace(step, *at, name) + " by " +
               Mm(distance) + " mm changed the volume by " + Mm(moved) +
               " mm³, where moving its area that far changes it by about " +
               Mm(about) + " mm³: OpenCASCADE built the wrong solid";
    }
    step.shape = next;
    step.elementMap = names;
  }
  // Each face moved once, under this edit's tag; the faces a later step
  // trimmed again read one ";M<tag>", and an earlier step's moved face is
  // still its own name.
  for (auto& [i, n] : step.elementMap.names)
    n = CollapseSteps(n, tag);
  for (auto& [i, n] : step.elementMap.edgeNames)
    n = CollapseSteps(n, tag);
  RestoreUntouched(body, step.shape, step.elementMap, tag, picked.names);
  if (std::string bad = CheckResult(body, picked, step.shape, step.elementMap,
                                    tag, expect, op);
      !bad.empty())
    return bad;
  out = step.shape;
  map = step.elementMap;
  return {};
}

} // namespace directedit

bool OffsetFaceFeature::Execute(RegenContext& ctx) {
  if (faces.empty())
    return true; // previewing, nothing picked (WhyIncomplete)
  directedit::Picked picked;
  if (std::string why = directedit::ResolvePicked(
          ctx, bodyId, faces, fingerprints, "offset", picked);
      !why.empty()) {
    SetError(why);
    return false;
  }
  // A pick that covers more or less than it did is refused
  // (docs/modeling/toponaming.md#pick-counts).
  {
    topo::PickCheck check;
    check.what = "face to offset";
    check.verb = "offset";
    check.field = "faces";
    RepickHint repick;
    if (const std::string changed = topo::PickCountChanged(
            ctx, *picked.body, faces, topo::ElementKind::Face, check, &repick);
        !changed.empty()) {
      SetError(changed, std::move(repick));
      return false;
    }
  }
  const Body& body = *picked.body;
  const double sign = distance < 0.0 ? -1.0 : 1.0;
  const double asked = std::abs(distance.value);
  // Inward, the thickness under a face is a bound that refuses: an offset
  // through it consumes the body, and is not built
  // (docs/modeling/README.md#the-size-that-fits).
  std::optional<fit::Bound> past;
  if (distance < 0.0 && std::isfinite(asked))
    for (size_t k = 0; k < picked.indices.size(); k++) {
      const auto t = directedit::ThicknessUnder(body, picked.indices[k]);
      if (t && asked >= *t - 1e-6 && (!past || *t < past->size))
        past =
            fit::Bound{*t,
                       "offsetting `" + picked.names[k] + "` by " +
                           fit::Mm(distance) + " mm consumes the body: it is " +
                           fit::Mm(*t) + " mm thick there",
                       picked.names[k], fit::BoundKind::Thickness};
    }
  std::string why;
  const double drawStart = fit::ThreadCpuS();
  if (!past) {
    CADShape result;
    ElementMap map;
    bool cures = false;
    why = directedit::OffsetFaces(picked, distance, GetId(), result, map,
                                  "Offset Face", &cures);
    if (why.empty()) {
      picked.body->shape = result;
      picked.body->elementMap = map;
      return true;
    }
    if (!cures) {
      SetError(why);
      LOG_ERROR("OffsetFaceFeature '{}': {}", m_name, why);
      return false;
    }
  }
  // The distance does not build: search the one that does, on its
  // magnitude, inside three times what the failing build cost (fit::Budget);
  // past the thickness, from just under it.
  const double drawS = past ? 0.0 : fit::ThreadCpuS() - drawStart;
  fit::Budget budget(drawS);
  if (budget.None()) {
    SetError(why);
    LOG_ERROR("OffsetFaceFeature '{}': {}", m_name, why);
    return false;
  }
  // Each candidate on a copy of the body, topology only: the cells'
  // booleans write onto their arguments, and the body is the previous
  // feature's cached result.
  Body copy = body;
  copy.shape = CADShape(
      BRepBuilderAPI_Copy(body.shape.GetShape(), false, false).Shape());
  const auto buildsAt = [&](const std::vector<size_t>& ks, double d) {
    directedit::Picked some = picked;
    some.body = &copy;
    some.indices.clear();
    some.names.clear();
    for (const size_t k : ks) {
      some.indices.push_back(picked.indices[k]);
      some.names.push_back(picked.names[k]);
    }
    CADShape r;
    ElementMap m;
    return directedit::OffsetFaces(some, sign * d, GetId(), r, m).empty();
  };
  std::vector<size_t> all(picked.indices.size());
  for (size_t k = 0; k < all.size(); k++)
    all[k] = k;
  const int op = static_cast<int>(sign) * fit::kOffsetOp;
  std::optional<fit::Answer> answer =
      fitMemo.For(body.shape, picked.indices, op, asked);
  if (!answer) {
    answer = fit::LargestThatBuilds(
        asked, past, [&](double d) { return buildsAt(all, d); },
        [&] { return budget.Spent(); },
        {.seedIsBound = past.has_value(), .least = 1e-3});
    fit::NoteSearchCost({drawS, budget.SpentS()});
    fitMemo = fit::Memo{body.shape, picked.indices, op, *answer};
  }
  std::string culprits;
  if (!answer->fits && !answer->stopped && all.size() > 1)
    culprits = fit::StoppingElements(
        picked.names, answer->fails,
        [&](size_t k) { return buildsAt({k}, answer->fails); },
        [&] { return budget.Spent(); }, 16, {}, 0,
        {.kind = "face", .unit = " mm", .apart = "offset them separately"});
  FitHint hint = fit::HintOf(*answer, "distance_mm", "mm", "at_most", sign);
  if (past) {
    hint.basis = "bound";
    hint.element = past->element;
    why = past->why;
  }
  SetError(why + fit::LargestClause(*answer, "offset", " mm", sign) + culprits,
           std::move(hint));
  LOG_ERROR("OffsetFaceFeature '{}': {}", m_name, GetError());
  return false;
}
