// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/features/DraftFeature.h"
#include "cad/OccSignals.h"
#include "core/Angles.h"
#include "core/Measure.h" // InvalidReasons

#include "common/Logger.h"
#include "core/ElementHistory.h"
#include "core/features/ShellFeature.h" // Round125Down

#include <BRepAdaptor_Surface.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepOffsetAPI_DraftAngle.hxx>
#include <BRepTools_History.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <Standard_Failure.hxx>
#include <Standard_Type.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopTools_ListOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Vertex.hxx>
#include <gp_Cylinder.hxx>
#include <gp_Dir.hxx>
#include <gp_Lin.hxx>
#include <gp_Pln.hxx>
#include <gp_Pnt.hxx>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <numbers>

DraftFeature::DraftFeature(const std::string& name, uint64_t bodyId,
                           std::vector<ElementRef> faces, double angleDeg,
                           PlaneType neutralPlane)
    : bodyId(bodyId), faces(std::move(faces)), angleDeg(angleDeg),
      neutralPlane(neutralPlane) {
  m_name = name;
}

namespace {
glm::dvec3 PlaneNormal(PlaneType t) {
  switch (t) {
  case PlaneType::XY:
    return {0, 0, 1};
  case PlaneType::XZ:
    return {0, 1, 0};
  case PlaneType::YZ:
    return {1, 0, 0};
  }
  return {0, 0, 1};
}
} // namespace

// A face square to the pull (its normal along it) cannot be tapered about
// the neutral plane: DraftAngle silently no-ops it. Refused before the
// kernel sees it, by WhyRefusedOn and Execute alike.
static std::string PerpendicularFace(const Body& body,
                                     const std::vector<int>& idx,
                                     const std::vector<ElementRef>& faces,
                                     const glm::dvec3& n) {
  for (size_t k = 0; k < idx.size(); k++) {
    glm::dvec3 fc, fn, fu;
    if (body.shape.FacePlane(idx[k], fc, fn, fu) &&
        std::abs(glm::dot(glm::normalize(fn), n)) > 0.99)
      return "the drafted face '" + faces[k].name +
             "' is perpendicular to the pull direction (pick a side face, "
             "or a different neutral plane)";
  }
  return {};
}

// Two faces on one surface: coplanar planes, or coaxial cylinders of one
// radius. What an `add` leaves split until a Refine.
static bool OnOneSurface(const TopoDS_Face& a, const TopoDS_Face& b) {
  const BRepAdaptor_Surface sa(a, false), sb(b, false);
  if (sa.GetType() != sb.GetType())
    return false;
  constexpr double lin = 1e-5, ang = 1e-9;
  if (sa.GetType() == GeomAbs_Plane) {
    const gp_Pln pa = sa.Plane(), pb = sb.Plane();
    return pa.Axis().Direction().IsParallel(pb.Axis().Direction(), ang) &&
           pa.Distance(pb.Location()) <= lin;
  }
  if (sa.GetType() == GeomAbs_Cylinder) {
    const gp_Cylinder ca = sa.Cylinder(), cb = sb.Cylinder();
    return std::abs(ca.Radius() - cb.Radius()) <= lin &&
           ca.Axis().Direction().IsParallel(cb.Axis().Direction(), ang) &&
           gp_Lin(ca.Axis()).Distance(cb.Location()) <= lin;
  }
  return false;
}

// A drafted face that goes on, on its own surface, into a face the draft
// leaves (a sheet-metal wall's end face and the blank's below it, split by
// the bend's tangent line): tilting the one about the neutral plane, the
// edge between them is where the tilted surface meets the untilted one,
// which is at the neutral plane, not near the edge. The builder put that
// edge's vertices there and covered the distance with their tolerance,
// 1.3e154 mm on the hem-inset golden's wall, and BRepCheck passed the solid
// that made. Only an edge on the neutral plane itself stays put.
static std::string SplitFromUndrafted(const Body& body,
                                      const std::vector<int>& idx,
                                      const std::vector<ElementRef>& faces,
                                      const gp_Pln& neutral) {
  const TopoDS_Shape& shape = body.shape.GetShape();
  std::vector<TopoDS_Face> all;
  for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More(); ex.Next())
    all.push_back(TopoDS::Face(ex.Current()));
  const auto indexOf = [&](const TopoDS_Shape& f) {
    for (size_t i = 0; i < all.size(); i++)
      if (all[i].IsSame(f))
        return static_cast<int>(i);
    return -1;
  };
  TopTools_IndexedDataMapOfShapeListOfShape edgeFaces;
  TopExp::MapShapesAndAncestors(shape, TopAbs_EDGE, TopAbs_FACE, edgeFaces);
  for (size_t k = 0; k < idx.size(); k++) {
    if (idx[k] < 0 || idx[k] >= static_cast<int>(all.size()))
      continue;
    const TopoDS_Face& face = all[static_cast<size_t>(idx[k])];
    for (TopExp_Explorer ex(face, TopAbs_EDGE); ex.More(); ex.Next()) {
      const TopoDS_Edge& edge = TopoDS::Edge(ex.Current());
      if (BRep_Tool::Degenerated(edge) || !edgeFaces.Contains(edge))
        continue;
      TopoDS_Vertex v0, v1;
      TopExp::Vertices(edge, v0, v1);
      if (!v0.IsNull() && !v1.IsNull() &&
          neutral.Distance(BRep_Tool::Pnt(v0)) <= 1e-6 &&
          neutral.Distance(BRep_Tool::Pnt(v1)) <= 1e-6)
        continue; // the hinge of the tilt
      for (const TopoDS_Shape& other : edgeFaces.FindFromKey(edge)) {
        const int at = indexOf(other);
        if (other.IsSame(face) || at < 0 ||
            std::find(idx.begin(), idx.end(), at) != idx.end() ||
            !OnOneSurface(face, TopoDS::Face(other)))
          continue;
        const std::string* name = body.elementMap.NameOf(at);
        return "the drafted face '" + faces[k].name + "' goes on, on its own " +
               (BRepAdaptor_Surface(face, false).GetType() == GeomAbs_Plane
                    ? "plane"
                    : "cylinder") +
               ", into face '" + (name != nullptr ? *name : "?") +
               "', which is not drafted: a draft cannot tilt one without the "
               "other (draft that face as well, or Refine the body so they "
               "are one face)";
      }
    }
  }
  return {};
}

// The draft builder's history as BRepTools_History reads it, with a face
// the draft tilted reported as MODIFIED. BRepOffsetAPI_DraftAngle reports a
// face it gave a new surface only as Generated from the face (its Modified
// is empty for it), so every drafted face was named "<face>;G<draft>", as
// if the draft had made it out of nothing: a face appearance, or anything
// else that follows a face through a modification, lost it (a 2 deg draft
// of the painted v164 golden's walls unpainted its end). Read as modified,
// one input face become one drafted face whole keeps its name, as a
// shell's faces do (docs/modeling/toponaming.md).
namespace {
struct DraftHistory {
  BRepOffsetAPI_DraftAngle& draft;
  TopTools_ListOfShape modified, generated;
  Standard_Boolean IsDeleted(const TopoDS_Shape& s) {
    return draft.IsDeleted(s);
  }
  // Modified and Generated hand back one member list of the builder's:
  // each is copied out before the other is asked.
  void Split(const TopoDS_Shape& s) {
    modified.Clear();
    generated.Clear();
    for (const TopoDS_Shape& m : draft.Modified(s))
      modified.Append(m);
    for (const TopoDS_Shape& g : draft.Generated(s))
      (s.ShapeType() == TopAbs_FACE && g.ShapeType() == TopAbs_FACE ? modified
                                                                    : generated)
          .Append(g);
  }
  const TopTools_ListOfShape& Modified(const TopoDS_Shape& s) {
    Split(s);
    return modified;
  }
  const TopTools_ListOfShape& Generated(const TopoDS_Shape& s) {
    Split(s);
    return generated;
  }
};
} // namespace

std::optional<double> DefaultDraftAngleDeg(const Body& body, PlaneType neutral,
                                           std::optional<double> thinnestWall) {
  if (!body.shape.IsValid())
    return std::nullopt;
  glm::dvec3 lo, hi;
  body.shape.GetBoundingBox(lo, hi);
  const glm::dvec3 ext = hi - lo;
  const double reach = glm::dot(ext, PlaneNormal(neutral));
  const double wall = thinnestWall && *thinnestWall > 0.0
                          ? *thinnestWall
                          : std::min({ext.x, ext.y, ext.z});
  if (!(reach > 0.0) || !(wall > 0.0) || !std::isfinite(reach + wall))
    return std::nullopt;
  const double deg = std::atan(0.1 * wall / reach) * 180.0 / std::numbers::pi;
  return std::min(kDraftDefaultMaxDeg, Round125Down(deg));
}

// The neutral plane: at the body's bbox min along the pull axis, so the
// base stays put and faces taper away from it.
static gp_Pln NeutralPlaneOf(const Body& body, const glm::dvec3& n) {
  glm::dvec3 bmin, bmax;
  body.shape.GetBoundingBox(bmin, bmax);
  const glm::dvec3 base = n * glm::dot(bmin, n); // point on the pull axis
  return gp_Pln(gp_Pnt(base.x, base.y, base.z), gp_Dir(n.x, n.y, n.z));
}

std::string DraftFeature::WhyRefusedOn(const std::vector<Body>& input,
                                       const Document& doc) const {
  (void)doc;
  if (faces.empty())
    return {};
  for (const ElementRef& ref : faces)
    if (ref.featureId != bodyId)
      return "all drafted faces must belong to the same body";
  std::string why;
  const Body* body = topo::FindOwningBodyOfAll(
      input, faces, topo::ElementKind::Face, "drafted face", &why);
  if (body == nullptr)
    return why;
  std::vector<int> idx;
  for (const ElementRef& ref : faces)
    idx.push_back(*body->elementMap.Resolve(ref.name));
  const glm::dvec3 n = PlaneNormal(neutralPlane);
  if (std::string no = PerpendicularFace(*body, idx, faces, n); !no.empty())
    return no;
  return SplitFromUndrafted(*body, idx, faces, NeutralPlaneOf(*body, n));
}

namespace {

// One draft of `idx` (faces of `body`) by `angleDeg`, on a copy: the result
// and its names, or why not. `sizeCures` says whether another angle may
// build where this one did not (docs/modeling/README.md#the-size-that-fits):
// a build not done, a kernel fault, an invalid result or a loose gap; not
// "no effect", nor a face the builder will not take at all.
struct DraftBuilt {
  std::string error;
  bool sizeCures = false;
  CADShape shape;
  ElementMap map;
  double maxTaper = 0.0, farthest = 0.0;
};

DraftBuilt DraftOnce(const Body& body, const std::vector<int>& idx,
                     const glm::dvec3& n, double angleDeg, uint64_t tag,
                     bool named) {
  DraftBuilt out;
  // On a copy, topology only, as Shell's and the blend's are: the body is
  // the previous feature's cached result, which the draft builder writes its
  // p-curves and tolerances onto, and a draft that faulted part-way left it
  // half-written for undo to serve. A copy keeps the explorer order, and
  // with it every index-keyed name.
  const TopoDS_Shape shape =
      BRepBuilderAPI_Copy(body.shape.GetShape(), false, false).Shape();
  const gp_Dir pull(n.x, n.y, n.z);
  const gp_Pln neutral = NeutralPlaneOf(body, n);
  const double angleRad = angles::ToRadians(angleDeg);
  const auto fail = [&](std::string why, bool cures) {
    out.error = std::move(why);
    out.sizeCures = cures;
    return std::move(out);
  };
  try {
    BRepOffsetAPI_DraftAngle draft(shape);
    int applied = 0;
    int i = 0;
    for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More(); ex.Next(), i++) {
      if (std::find(idx.begin(), idx.end(), i) == idx.end())
        continue;
      {
        // How far the face's far end lies from the neutral plane, from its
        // own bounding box: the tilt is about the neutral plane, so a face
        // that starts above it moves by its whole distance from it, not by
        // its own height (a 1 mm boss on a 50 mm part moves 50 tan(a)).
        // This is the number that explains a surprising result -- 25
        // degrees sounds modest until you notice it moves the face nearly
        // a millimetre on a 2 mm wall.
        Bnd_Box fbox;
        BRepBndLib::Add(ex.Current(), fbox);
        if (!fbox.IsVoid()) {
          double xmin, ymin, zmin, xmax, ymax, zmax;
          fbox.Get(xmin, ymin, zmin, xmax, ymax, zmax);
          const double base = neutral.Location().XYZ().Dot(pull.XYZ());
          const double reach = std::max(
              std::abs(glm::dot(glm::dvec3(xmin, ymin, zmin), n) - base),
              std::abs(glm::dot(glm::dvec3(xmax, ymax, zmax), n) - base));
          out.farthest = std::max(out.farthest, reach);
          out.maxTaper = std::max(out.maxTaper, reach * std::tan(angleRad));
        }
      }
      draft.Add(TopoDS::Face(ex.Current()), pull, angleRad, neutral);
      if (!draft.AddDone())
        return fail("draft rejected a face (not tiltable about the neutral "
                    "plane?)",
                    false);
      applied++;
    }
    if (applied == 0)
      return fail("no drafted faces resolved", false);
    // Faulted on ordinary designs (a draft after a chamfer and a shell:
    // SIGSEGV in Draft_Modification::Perform, tools/fuzz.py). In a signal
    // scope it is a failed draft, not a dead app (cad/OccSignals.h).
    if (const auto why = occsig::RunCatchingOccSignals([&] { draft.Build(); }))
      return fail("draft failed inside OpenCASCADE (" + *why +
                      "); a smaller angle, or the faces one at a time, "
                      "usually builds",
                  true);
    if (!draft.IsDone())
      return fail("draft failed (the builder could not tilt the faces this "
                  "far)",
                  true);
    CADShape result(draft.Shape());
    // OCC can report success and hand back the input solid (the same trap
    // ShellFeature hit): tapering a face always moves material, so an
    // unchanged volume means the draft did not happen.
    if (result.IsValid() &&
        std::abs(result.Volume() - body.shape.Volume()) <
            1e-9 * std::max(1.0, std::abs(body.shape.Volume())))
      return fail("draft had no effect: the angle is too small, or these "
                  "faces cannot tilt about this neutral plane",
                  false);
    if (!result.IsValid() || result.Volume() < 1e-9)
      return fail("draft produced an invalid solid", true);
    if (const std::string bad = Measure::InvalidReasons(result); !bad.empty())
      return fail("draft produced an invalid solid (" + bad +
                      "); a smaller angle, or the faces one at a time, "
                      "usually builds",
                  true);
    // Valid to BRepCheck and wrong: an edge the builder could not place,
    // its vertices' tolerance covering the distance
    // (docs/modeling/README.md#a-reshaping-feature-keeps-only-a-valid-solid).
    if (const std::string gap = Measure::LooseGapLeft(body.shape, result);
        !gap.empty())
      return fail("draft left a solid that crosses itself (" + gap +
                      "): a face it tilts meets one it leaves there; draft "
                      "that face as well",
                  true);
    if (named) {
      // Names through the builder's own history: a face a draft leaves alone
      // keeps its name, one it moved keeps it with ";M<id>", one it made from
      // an edge or a face is named by that ";G<id>". Fresh "<id>/faceN" names
      // numbered the faces in the order the builder happened to hand them
      // back, which changed from one run to the next: a draft on a shelled
      // body's inner wall picked a different face after a rebuild from nothing
      // (tools/fuzz.py). Fresh names only if no history is to be had.
      ElementMap map;
      {
        TopTools_ListOfShape args = topo::HistoryArguments(shape);
        DraftHistory reported{draft, {}, {}};
        const Handle(BRepTools_History) history =
            new BRepTools_History(args, reported);
        if (!history.IsNull())
          map = topo::NamesThroughHistory(CADShape(shape), body.elementMap,
                                          *history, result, tag);
        else
          topo::NamePrimitiveElements(result, std::to_string(tag), map);
      }
      out.map = std::move(map);
    }
    out.shape = std::move(result);
    return out;
  } catch (const Standard_Failure& e) {
    // An OCC message can be empty ("shell failed:" said nothing); its type
    // still says what threw.
    const char* said = e.GetMessageString();
    return fail(
        std::string("draft failed: OpenCASCADE threw ") +
            e.DynamicType()->Name() +
            (said != nullptr && *said ? std::string(" (") + said + ")" : "") +
            "; a smaller angle, or the faces one at a time, usually "
            "builds",
        true);
  }
}

// The sentence's own advice goes where the angle that builds is named.
std::string WithoutAdvice(std::string why) {
  for (const char* advice :
       {"; a smaller angle, or the faces one at a time, usually builds",
        "; a smaller angle, or the faces one at a time, usually "
        "builds"})
    if (why.ends_with(advice))
      why.resize(why.size() - std::string_view(advice).size());
  return why;
}

} // namespace

bool DraftFeature::Execute(RegenContext& ctx) {
  if (faces.empty()) {
    if (std::none_of(ctx.bodies.begin(), ctx.bodies.end(),
                     [&](const Body& b) { return b.createdBy == bodyId; })) {
      SetError("the body to draft no longer exists");
      return false;
    }
    return true; // previewing: no faces picked yet
  }
  for (const ElementRef& ref : faces) {
    if (ref.featureId != bodyId) {
      SetError("all drafted faces must belong to the same body");
      return false;
    }
  }
  // The body that holds the faces: a pattern's copies and a split's pieces
  // share the createdBy, and the first of them is not always it.
  std::string why;
  Body* const body = topo::FindOwningBodyOfAll(
      ctx, faces, topo::ElementKind::Face, "drafted face", &why);
  if (body == nullptr) {
    SetError(why);
    return false;
  }
  // A pick that covers more or less than it did is refused
  // (docs/modeling/toponaming.md#pick-counts).
  {
    topo::PickCheck check;
    check.what = "drafted face";
    check.verb = "draft";
    check.field = "faces";
    RepickHint repick;
    if (const std::string changed = topo::PickCountChanged(
            ctx, *body, faces, topo::ElementKind::Face, check, &repick);
        !changed.empty()) {
      SetError(changed, std::move(repick));
      return false;
    }
  }

  // Resolve face names -> current indices -> TopoDS_Face (TopExp_Explorer
  // 0-based order, the ElementMap convention).
  std::vector<int> idx;
  for (const ElementRef& ref : faces)
    idx.push_back(*body->elementMap.Resolve(ref.name));
  if (std::string no =
          PerpendicularFace(*body, idx, faces, PlaneNormal(neutralPlane));
      !no.empty()) {
    SetError(no);
    return false;
  }
  if (std::string no = SplitFromUndrafted(
          *body, idx, faces, NeutralPlaneOf(*body, PlaneNormal(neutralPlane)));
      !no.empty()) {
    SetError(no);
    return false;
  }

  const glm::dvec3 n = PlaneNormal(neutralPlane);
  const double volumeBefore = body->shape.Volume();
  const double drawStart = fit::ThreadCpuS();
  DraftBuilt built = DraftOnce(*body, idx, n, angleDeg, GetId(), true);
  if (built.error.empty()) {
    const CADShape& result = built.shape;
    const double maxTaper = built.maxTaper, farthest = built.farthest;
    // A draft that reshapes a large part of the body is valid geometry and
    // almost always a mistake: an angle that sounds modest travels a long way
    // on a tall face, and on a shelled part the taper can cut clean through
    // the wall into the cavity. Advise, with the two numbers that explain it,
    // and let the model stand. (A 2 mm box with 0.25 mm walls drafted 25 deg
    // loses 46% of its volume — the case that prompted this.)
    const double volumeAfter = result.Volume();
    const double changed =
        volumeBefore > 1e-12
            ? std::abs(volumeAfter - volumeBefore) / volumeBefore
            : 0.0;
    if (changed > 0.25) {
      char msg[256];
      std::snprintf(msg, sizeof(msg),
                    "%.3g deg moves a drafted face by up to %.3g mm (%.3g mm "
                    "from the neutral plane) and changes the body by %.0f%% "
                    "— check the angle and the neutral plane",
                    angleDeg.value, maxTaper, farthest, changed * 100.0);
      SetWarning(msg);
    }
    body->shape = std::move(built.shape);
    body->elementMap = std::move(built.map);
    return true;
  }
  if (!built.sizeCures) {
    SetError(built.error);
    return false;
  }
  // The angle does not build: search the one that does
  // (docs/modeling/README.md#the-size-that-fits), on the angle's magnitude,
  // inside three times what this build cost (fit::Budget). The first guess
  // is the Draft tool's default for the body, which is not a bound: where
  // it builds the search goes on above it.
  const double drawS = fit::ThreadCpuS() - drawStart;
  const double sign = angleDeg < 0.0 ? -1.0 : 1.0;
  const double asked = std::abs(angleDeg.value);
  fit::Budget budget(drawS);
  if (budget.None()) {
    SetError(built.error);
    return false;
  }
  const auto buildsAt = [&](const std::vector<int>& faces, double deg) {
    return DraftOnce(*body, faces, n, sign * deg, GetId(), false).error.empty();
  };
  // Keyed on the side the angle leans and the neutral plane too: either
  // changes what builds on the same faces.
  const int op = static_cast<int>(sign) *
                 (fit::kDraftOp * 4 + static_cast<int>(neutralPlane));
  std::optional<fit::Answer> answer = fitMemo.For(body->shape, idx, op, asked);
  if (!answer) {
    std::optional<fit::Bound> guess;
    if (const auto d = DefaultDraftAngleDeg(*body, neutralPlane, std::nullopt))
      guess = fit::Bound{*d, {}, {}, fit::BoundKind::Width};
    answer = fit::LargestThatBuilds(
        asked, guess, [&](double deg) { return buildsAt(idx, deg); },
        [&] { return budget.Spent(); }, {.seedIsBound = false, .least = 1e-3});
    fit::NoteSearchCost({drawS, budget.SpentS()});
    fitMemo = fit::Memo{body->shape, idx, op, *answer};
  }
  // Nothing builds on several faces: which of them stop it.
  std::string culprits;
  if (!answer->fits && !answer->stopped && idx.size() > 1) {
    std::vector<std::string> names;
    for (const ElementRef& ref : faces)
      names.push_back(ref.name);
    culprits = fit::StoppingElements(
        names, answer->fails,
        [&](size_t k) { return buildsAt({idx[k]}, answer->fails); },
        [&] { return budget.Spent(); }, 16, {}, 0,
        {.kind = "face",
         .unit = "°",
         .apart = "draft them in separate "
                  "drafts"});
  }
  SetError("draft angle " + fit::Mm(angleDeg) +
               "° does not build: " + WithoutAdvice(built.error) +
               fit::LargestClause(*answer, "angle", "°", sign) + culprits,
           fit::HintOf(*answer, "angle_deg", "deg", "at_most", sign));
  LOG_ERROR("DraftFeature '{}': {}", m_name, GetError());
  return false;
}
