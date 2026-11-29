// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/SphericalActions.h"

#include "core/AssemblySolve.h"
#include "core/Document.h"
#include "core/ThreadStandards.h"
#include "core/features/SphericalFeatures.h"
#include "core/parts/SphericalTable.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/BearingActions.h" // AddMateAsPlaced
#include "ui/DocumentSlots.h"

#include <BRepAdaptor_Surface.hxx>
#include <BRepClass3d_SolidClassifier.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
#include <memory>

namespace ui {

namespace {

std::string Mm(double v) {
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%.4g", v);
  return buf;
}

// The generated part named `name`, made (and filed with the standard parts)
// when it is not there yet; the id of the one feature it is made of comes
// back in `featureId`. Leaves the assembly tab active.
uint64_t StandardPart(AppState& state, const std::string& name,
                      const std::function<std::unique_ptr<Feature>()>& make,
                      uint64_t& featureId) {
  uint64_t partId = PartIdByName(state, name);
  if (partId == 0) {
    const int assemblyTab = state.activePart;
    AddPart(state, name);
    PartSlot& slot = state.parts[static_cast<size_t>(state.activePart)];
    slot.folder = kStandardPartsFolder;
    CreateFolder(state, kStandardPartsFolder);
    partId = slot.id;
    state.document->AddFeature(make());
    if (assemblyTab >= 0 && assemblyTab < static_cast<int>(state.parts.size()))
      SetActivePart(state, static_cast<size_t>(assemblyTab));
  }
  featureId = 0;
  if (const Document* doc = PartDocById(state, partId))
    if (doc->FeatureCount() == 1)
      featureId = doc->GetFeatures()[0]->GetId();
  return partId;
}

constexpr const char* kNotHere =
    " is a bought part placed in an ASSEMBLY, not geometry in a part — on a "
    "part tab it would be machined by CAM and counted as the part's own "
    "mass. Switch to an assembly tab (set_active_part) and place it there.";

// The two pieces and the ball mate between them, at one pose. Every refusal
// is the caller's, before this runs.
SwivelPlacement
PlaceSwivel(AppState& state, const std::string& outerName,
            const std::function<std::unique_ptr<Feature>()>& makeOuter,
            const std::string& designation, double alphaDeg,
            const glm::dvec3& position, const glm::dquat& orientation,
            std::string* error) {
  SwivelPlacement out;
  uint64_t outerFeature = 0, innerFeature = 0;
  const uint64_t outerPart =
      StandardPart(state, outerName, makeOuter, outerFeature);
  const std::string innerName = outerName + " inner ring";
  const uint64_t innerPart = StandardPart(
      state, innerName,
      [&] {
        return std::make_unique<SphericalInnerRingFeature>(innerName,
                                                           designation);
      },
      innerFeature);
  if (state.assembly == nullptr || outerFeature == 0 || innerFeature == 0) {
    if (error)
      *error = "could not make the parts of " + outerName;
    return out;
  }
  SnapshotAssembly(state);
  Occurrence outer;
  outer.partId = outerPart;
  outer.name = outerName;
  outer.position = position;
  outer.orientation = orientation;
  out.outer = state.assembly->AddOccurrence(outer);
  Occurrence inner;
  inner.partId = innerPart;
  inner.name = innerName;
  inner.position = position;
  inner.orientation = orientation;
  out.inner = state.assembly->AddOccurrence(inner);
  // The swivel: the housing about the ball's centre, within the
  // catalogue's tilt angle. Both spheres' frames are the piece's own axes
  // at the centre (a sphere's connector), so as placed the rotation is the
  // identity and the cone is measured from the bore axis.
  Mate swivelMate;
  swivelMate.name = "Swivel";
  swivelMate.type = MateType::Ball;
  swivelMate.flipped = false;
  swivelMate.a.occurrenceId = out.inner;
  swivelMate.a.anchor.face = {innerFeature, std::to_string(innerFeature) + "/" +
                                                swivel::kSphere};
  swivelMate.b.occurrenceId = out.outer;
  swivelMate.b.anchor.face = {outerFeature, std::to_string(outerFeature) + "/" +
                                                swivel::kSphere};
  swivelMate.coneRad = ExprAngle::FromDegrees(alphaDeg);
  out.mate = state.assembly->AddMate(swivelMate);
  out.part = outerName;
  return out;
}

std::string SphericalPartName(const std::string& designation) {
  return "ISO 12240-1 " + designation;
}
std::string RodEndPartName(const std::string& designation) {
  return "ISO 12240-4 " + designation;
}

// +X (a rod end's shank, eye to end) turned onto `to`, the shortest way.
glm::dquat AlignXTo(const glm::dvec3& to) {
  const glm::dvec3 from(1.0, 0.0, 0.0);
  const double dot = glm::dot(from, to);
  if (dot < -0.999999)
    return glm::dquat(0.0, 0.0, 0.0, 1.0); // 180 degrees about Z
  if (dot > 0.999999)
    return glm::dquat(1.0, 0.0, 0.0, 0.0);
  const glm::dvec3 c = glm::cross(from, to);
  return glm::normalize(glm::dquat(1.0 + dot, c.x, c.y, c.z));
}

bool SameThread(const threads::Standard& a, const threads::Standard& b) {
  return std::abs(a.majorDia - b.majorDia) < 1e-9 &&
         std::abs(a.pitch - b.pitch) < 1e-9;
}

std::string Hand(bool right) { return right ? "right-hand" : "left-hand"; }

} // namespace

SwivelPlacement AddSphericalBearing(AppState& state,
                                    const std::string& designation,
                                    const glm::dvec3& position,
                                    const glm::dquat& orientation,
                                    std::string* error) {
  if (state.assembly == nullptr) {
    if (error)
      *error = std::string("a spherical plain bearing") + kNotHere;
    return {};
  }
  std::string why;
  const parts::SphericalBearingRow* row =
      parts::FindSphericalBearing(designation, &why);
  if (row == nullptr) {
    if (error)
      *error = why;
    return {};
  }
  const std::string name = SphericalPartName(row->designation);
  return PlaceSwivel(
      state, name,
      [&] {
        return std::make_unique<SphericalBearingFeature>(name,
                                                         row->designation);
      },
      row->designation, row->alphaDeg, position, orientation, error);
}

SwivelPlacement AddRodEnd(AppState& state, const std::string& designation,
                          const glm::dvec3& position,
                          const glm::dquat& orientation, std::string* error) {
  if (state.assembly == nullptr) {
    if (error)
      *error = std::string("a rod end") + kNotHere;
    return {};
  }
  std::string why;
  const parts::RodEndRow* row = parts::FindRodEnd(designation, &why);
  if (row == nullptr) {
    if (error)
      *error = why;
    return {};
  }
  const std::string name = RodEndPartName(row->designation);
  return PlaceSwivel(
      state, name,
      [&] { return std::make_unique<RodEndFeature>(name, row->designation); },
      row->designation, row->alphaDeg, position, orientation, error);
}

RodEndFit FitRodEnd(AppState& state, const RimPick& pick,
                    const RodEndRequest& request) {
  RodEndFit fit;
  const auto fail = [&](const std::string& why) -> RodEndFit {
    fit.ok = false;
    fit.why = why;
    return fit;
  };
  if (state.assembly == nullptr)
    return fail(std::string("a rod end") + kNotHere);

  // The threaded face, on every placement that answers to the pick.
  struct On {
    const assembly::FlatInstance* inst;
    const Body* body;
    const ThreadRegion* region;
  };
  std::vector<On> found;
  bool faceSeen = false;
  const std::vector<assembly::FlatInstance> flat = FlattenActiveAssembly(state);
  for (const assembly::FlatInstance& inst : flat) {
    if (inst.part == nullptr || !inst.visible)
      continue;
    if (pick.occurrence != 0 &&
        (inst.rootOccurrenceId != pick.occurrence ||
         (!pick.innerPath.empty() && inst.innerIds != pick.innerPath)))
      continue;
    for (const Body& body : inst.part->GetBodies()) {
      if (body.createdBy != pick.element.featureId)
        continue;
      if (body.elementMap.Resolve(pick.element.name))
        faceSeen = true;
      for (const ThreadRegion& region : body.threadRegions)
        if (region.face.name == pick.element.name)
          found.push_back({&inst, &body, &region});
    }
  }
  if (found.empty())
    return fail(faceSeen ? "that face carries no thread a rod end can engage "
                           "— tap the hole (a Hole with a tapped fit) or "
                           "put a Thread with engagement on it"
                         : "that pick is on no placed part — pick the "
                           "threaded face of a tapped hole or a stud");
  if (found.size() > 1) {
    std::string where;
    for (const On& o : found)
      where += (where.empty() ? "" : ", ") + o.inst->path + " (occurrence " +
               std::to_string(o.inst->rootOccurrenceId) + ")";
    return fail("that face is on " + std::to_string(found.size()) +
                " placements — " + where + ". Say which occurrence you mean.");
  }
  const On& on = found.front();
  const ThreadRegion& region = *on.region;
  std::string threadWhy;
  const auto spec = threads::Resolve(region.designation, &threadWhy);
  if (!spec)
    return fail("the thread on that face (" + region.designation +
                ") is not one the thread tables carry");
  fit.thread = spec->standard.designation;
  fit.male = !region.external; // a tapped hole takes a male shank
  fit.rightHand = region.rightHand;
  const std::string what =
      std::string(region.external ? "an external " : "a tapped ") + fit.thread +
      " " + Hand(fit.rightHand) + " thread";

  // Which rod ends it takes.
  std::vector<const parts::RodEndRow*> rows;
  for (const parts::RodEndRow& r : parts::AllRodEnds()) {
    const auto t = threads::Resolve(r.thread, nullptr);
    if (t && SameThread(t->standard, spec->standard) && r.male == fit.male &&
        r.rightHand == fit.rightHand)
      rows.push_back(&r);
  }
  for (const parts::RodEndRow* r : rows)
    fit.candidates.push_back(r->designation);
  std::string list;
  for (const std::string& c : fit.candidates)
    list += (list.empty() ? "" : ", ") + c;
  if (rows.empty())
    return fail(what + " takes no rod end this build carries — they are " +
                parts::KnownRodEnds());
  const parts::RodEndRow* row = nullptr;
  if (!request.designation.empty()) {
    std::string why;
    const parts::RodEndRow* named =
        parts::FindRodEnd(request.designation, &why);
    if (named == nullptr)
      return fail(why);
    if (std::find(rows.begin(), rows.end(), named) == rows.end()) {
      const auto t = threads::Resolve(named->thread, nullptr);
      std::string mismatch;
      if (named->male != fit.male)
        mismatch = std::string("has a ") + (named->male ? "male" : "female") +
                   " shank";
      else if (!t || !SameThread(t->standard, spec->standard))
        mismatch = "is threaded " + named->thread;
      else
        mismatch = "is " + Hand(named->rightHand);
      return fail(named->designation + " " + mismatch + ", and this is " +
                  what + ". It takes " + list + ".");
    }
    row = named;
  } else {
    std::vector<const parts::RodEndRow*> inSeries;
    for (const parts::RodEndRow* r : rows)
      if (request.series.empty() || request.series == r->series)
        inSeries.push_back(r);
    if (inSeries.size() != 1)
      return fail(inSeries.empty()
                      ? "series \"" + request.series +
                            "\" has no rod end for " + what + " — it takes " +
                            list
                      : what + " takes " + list +
                            ". Say which (designation, or series K or E).");
    row = inSeries.front();
  }
  fit.designation = row->designation;

  // The thread's span, in the part's frame: the face's axis and the length
  // the region covers.
  const auto index = on.body->elementMap.Resolve(region.face.name);
  if (!index)
    return fail("the threaded face no longer resolves on its part");
  TopoDS_Face face;
  {
    int i = 0;
    for (TopExp_Explorer ex(on.body->shape.GetShape(), TopAbs_FACE); ex.More();
         ex.Next(), i++)
      if (i == *index) {
        face = TopoDS::Face(ex.Current());
        break;
      }
  }
  if (face.IsNull())
    return fail("the threaded face no longer resolves on its part");
  const BRepAdaptor_Surface surface(face);
  if (surface.GetType() != GeomAbs_Cylinder)
    return fail("the threaded face is not a cylinder");
  const gp_Cylinder cyl = surface.Cylinder();
  double lo = surface.FirstVParameter(), hi = surface.LastVParameter();
  if (lo > hi)
    std::swap(lo, hi);
  if (region.length > 0)
    hi = std::min(hi, lo + region.length);
  const gp_Pnt o = cyl.Location();
  const gp_Dir d = cyl.Axis().Direction();
  const glm::dvec3 axis(d.X(), d.Y(), d.Z());
  const glm::dvec3 base(o.X(), o.Y(), o.Z());
  const glm::dvec3 ends[2] = {base + lo * axis, base + hi * axis};
  const double spanLen = hi - lo;

  // Which end is open: past it, just outside a hole's wall (or on a stud's
  // axis) is air; past the other is the part's material.
  glm::dvec3 radial = glm::cross(axis, glm::dvec3(0, 0, 1));
  if (glm::length(radial) < 1e-6)
    radial = glm::cross(axis, glm::dvec3(1, 0, 0));
  radial = glm::normalize(radial);
  const glm::dvec3 radial2 = glm::cross(axis, radial);
  const double probeR =
      region.external ? 0.0 : spec->standard.majorDia / 2.0 + 0.3;
  const auto open = [&](int e) {
    const glm::dvec3 out = e == 0 ? -axis : axis;
    const glm::dvec3 at = ends[e] + 0.3 * out;
    for (int k = 0; k < 4; k++) {
      const double t = k * 0.5 * 3.14159265358979323846;
      const glm::dvec3 p =
          at + probeR * (std::cos(t) * radial + std::sin(t) * radial2);
      BRepClass3d_SolidClassifier c(on.body->shape.GetShape(),
                                    gp_Pnt(p.x, p.y, p.z), 1e-6);
      if (c.State() != TopAbs_OUT)
        return false;
      if (probeR == 0.0)
        break;
    }
    return true;
  };
  const bool open0 = open(0), open1 = open(1);
  if (open0 == open1)
    return fail(std::string("this ") + what + " is " +
                (open0 ? "open at both ends" : "open at neither end") +
                ", so it does not say which way the rod end goes in — place "
                "it with add_rod_end");
  const int mouth = open0 ? 0 : 1;
  const glm::dvec3 inward = mouth == 0 ? axis : -axis; // part frame

  // In: the shorter thread's length, the shank's +X along the thread.
  fit.engagementMm = std::min(row->threadLen, spanLen);
  const glm::dmat4& world = on.inst->world;
  const glm::dvec3 u =
      glm::normalize(glm::dvec3(world * glm::dvec4(inward, 0)));
  const glm::dvec3 mouthW = glm::dvec3(world * glm::dvec4(ends[mouth], 1.0));
  const glm::dvec3 endFace = mouthW + u * fit.engagementMm;
  fit.position = endFace - u * row->h;
  fit.orientation = AlignXTo(u);
  fit.summary = row->designation + std::string(" ") +
                (fit.male ? "into " : "onto ") + what + ", " +
                Mm(fit.engagementMm) + " mm engaged (its thread " +
                Mm(row->threadLen) + ", the part's " + Mm(spanLen) +
                "), swivel ±" + Mm(row->alphaDeg) + "°";
  fit.ok = true;
  if (request.dryRun)
    return fit;

  std::string error;
  const std::string name = RodEndPartName(row->designation);
  fit.placed = PlaceSwivel(
      state, name,
      [&] { return std::make_unique<RodEndFeature>(name, row->designation); },
      row->designation, row->alphaDeg, fit.position, fit.orientation, &error);
  if (fit.placed.outer == 0)
    return fail(error);
  // Held where it was screwed to: the shank's thread fastened to the
  // picked face as placed. A rod end is turned to adjust a link's length —
  // that is an edit of this mate's offset, not a free DOF.
  uint64_t housingFeature = 0;
  if (const Occurrence* occ = state.assembly->FindById(fit.placed.outer))
    if (const RodEndFeature* f = SoleRodEndOf(OccurrencePartDoc(state, *occ)))
      housingFeature = f->GetId();
  Mate m;
  m.name = "Thread";
  m.type = MateType::Fastened;
  m.a.occurrenceId = on.inst->rootOccurrenceId;
  m.a.innerPath = on.inst->innerIds;
  m.a.anchor.face = pick.element;
  m.b.occurrenceId = fit.placed.outer;
  m.b.anchor.face = {housingFeature,
                     std::to_string(housingFeature) + "/" + swivel::kThread};
  fit.threadMate = housingFeature != 0 ? AddMateAsPlaced(state, m) : 0;
  return fit;
}

} // namespace ui
