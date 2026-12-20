// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/SpringActions.h"

#include "common/Logger.h"
#include "core/Angles.h"
#include "core/AssemblySolve.h"
#include "core/Command.h"
#include "core/Document.h"
#include "core/Spring.h"
#include "core/SpringEquilibrium.h"
#include "core/features/CurveFeature.h"
#include "core/features/PipeFeature.h"
#include "ui/AppActionsInternal.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/DocumentSlots.h"
#include "ui/MotionActions.h"

#include <glm/gtc/matrix_transform.hpp>

#include <algorithm>
#include <cmath>
#include <format>
#include <limits>
#include <memory>

namespace ui {

namespace {

uint64_t ActiveSlotId(const AppState& state) {
  return state.activePart >= 0 &&
                 static_cast<size_t>(state.activePart) < state.parts.size()
             ? state.parts[static_cast<size_t>(state.activePart)].id
             : 0;
}

std::string FreeTabName(const AppState& state, const std::string& base) {
  if (PartIdByName(state, base) == 0)
    return base;
  for (int i = 2;; i++) {
    const std::string name = base + " " + std::to_string(i);
    if (PartIdByName(state, name) == 0)
      return name;
  }
}

// A part slot for spring `springId` of assembly `asmSlotId`, filed in the
// Springs folder and not activated (a tab switch nobody asked for reads as
// a bug), as a route's part is made.
uint64_t MakeSpringPart(AppState& state, const std::string& name,
                        uint64_t asmSlotId, uint64_t springId) {
  EnsureParts(state);
  PartSlot slot;
  slot.id = state.nextPartId++;
  slot.name = FreeTabName(state, name);
  slot.kind = DocKind::Part;
  slot.folder = kSpringsFolder;
  slot.doc = std::make_unique<Document>();
  slot.doc->SetProjectSymbols(&state.projectSymbols);
  slot.doc->SetProjectParameters(&state.projectParameters);
  slot.doc->SetSpringOwner({asmSlotId, springId});
  slot.commands = std::make_unique<CommandStack>();
  const uint64_t id = slot.id;
  state.parts.push_back(std::move(slot));
  CreateFolder(state, kSpringsFolder);
  state.projectMetaDirty = true;
  return id;
}

// One Curve3D + Pipe pair of a spring part, in its own frame: its origin at
// end a, its Z toward end b.
struct PipeSpec {
  std::string pathName, pipeName;
  Curve3DKind kind = Curve3DKind::Helix;
  // a helix's
  double radius = 0.0, pitch = 0.0, turns = 0.0;
  // a straight's, along Z
  double z0 = 0.0, z1 = 0.0;
  double od = 0.0;
};

std::vector<PipeSpec> SpecsAt(const Spring& s, double lengthMm) {
  std::vector<PipeSpec> out;
  if (s.kind == SpringKind::Torsion) {
    // About the hinge's axis, close wound; its legs are not drawn, so the
    // angle does not change it.
    PipeSpec p;
    p.pipeName = s.name;
    p.pathName = s.name + " coil";
    p.kind = Curve3DKind::Helix;
    p.radius = s.coilDMm / 2.0;
    p.turns = s.coils;
    p.pitch = spring::TorsionPitchMm(s);
    p.od = s.wireDMm;
    out.push_back(p);
    return out;
  }
  if (s.kind == SpringKind::Spring) {
    // Its length is over the wire, end to end, as a spring's free and solid
    // lengths are: the wire's centre runs from half a wire in at end a to
    // half a wire short of end b, and at solid each turn sits on the last.
    // (A helix from the end itself drew the coil a wire longer than the
    // spring, into the seats it stands on.)
    PipeSpec p;
    p.pipeName = s.name;
    p.pathName = s.name + " coil";
    p.kind = Curve3DKind::Helix;
    p.radius = s.coilDMm / 2.0;
    p.turns = s.coils > 1.0 ? s.coils - 1.0 : s.coils;
    p.z0 = s.wireDMm / 2.0;
    p.pitch = (lengthMm - s.wireDMm) / p.turns;
    p.od = s.wireDMm;
    out.push_back(p);
    return out;
  }
  // A damper: its body from end a, its rod (as long as the body) into it
  // from end b.
  PipeSpec body;
  body.pipeName = s.name + " body";
  body.pathName = body.pipeName + " axis";
  body.kind = Curve3DKind::BentPath;
  body.z0 = 0.0;
  body.z1 = s.bodyLengthMm;
  body.od = s.bodyDMm;
  PipeSpec rod = body;
  rod.pipeName = s.name + " rod";
  rod.pathName = rod.pipeName + " axis";
  rod.z0 = lengthMm - s.bodyLengthMm;
  rod.z1 = lengthMm;
  rod.od = s.rodDMm;
  out.push_back(body);
  out.push_back(rod);
  return out;
}

bool Near(double a, double b) { return std::abs(a - b) <= 1e-6; }

bool Holds(const CurveFeature& cv, const PipeFeature& pipe, const PipeSpec& p,
           const std::string& material) {
  if (cv.kind != p.kind || cv.GetName() != p.pathName ||
      pipe.GetName() != p.pipeName || pipe.pathId != cv.GetId() ||
      !Near(pipe.outerDiameter.value, p.od) ||
      pipe.wallThickness.value != 0.0 || pipe.GetMaterial() != material)
    return false;
  if (p.kind == Curve3DKind::Helix)
    return Near(cv.radius.value, p.radius) && Near(cv.turns.value, p.turns) &&
           Near(cv.pitch.value * p.turns, p.pitch * p.turns) &&
           Near(cv.axisOrigin.z, p.z0);
  return cv.points.size() == 2 && Near(cv.points[0].z, p.z0) &&
         Near(cv.points[1].z, p.z1);
}

// Writes the spring at `lengthMm` into its part, keeping the features' ids
// (a measurement naming the coil's faces still resolves). Nothing is
// written when the part already holds that length to a nanometre. Returns
// whether it wrote.
bool WriteSpringPart(Document& part, const Spring& s, double lengthMm) {
  const std::vector<PipeSpec> specs = SpecsAt(s, lengthMm);
  bool inPlace = part.FeatureCount() == 2 * specs.size();
  bool same = inPlace;
  for (size_t k = 0; k < specs.size() && inPlace; k++) {
    const auto* cv = dynamic_cast<const CurveFeature*>(part.GetFeature(2 * k));
    const auto* pipe =
        dynamic_cast<const PipeFeature*>(part.GetFeature(2 * k + 1));
    inPlace = cv != nullptr && pipe != nullptr;
    same = same && inPlace && Holds(*cv, *pipe, specs[k], s.material);
  }
  if (same)
    return false;
  Document::BulkEdit bulk(part);
  if (!inPlace)
    while (part.FeatureCount() > 0)
      (void)part.RemoveFeature(part.FeatureCount() - 1);
  for (size_t k = 0; k < specs.size(); k++) {
    const PipeSpec& p = specs[k];
    auto cv = std::make_unique<CurveFeature>(p.pathName, p.kind);
    if (p.kind == Curve3DKind::Helix) {
      cv->axisOrigin = glm::dvec3(0.0, 0.0, p.z0);
      cv->axisDir = glm::dvec3(0.0, 0.0, 1.0);
      cv->radius = p.radius;
      cv->pitch = p.pitch;
      cv->turns = p.turns;
    } else {
      cv->points = {glm::dvec3(0.0, 0.0, p.z0), glm::dvec3(0.0, 0.0, p.z1)};
      cv->radius = p.od; // a straight has no corner to bend
    }
    uint64_t pathId = 0;
    if (inPlace) {
      pathId = part.GetFeature(2 * k)->GetId();
      cv->SetId(pathId);
      (void)part.ReplaceFeature(2 * k, std::move(cv));
    } else {
      part.AddFeature(std::move(cv));
      pathId = part.GetFeature(part.FeatureCount() - 1)->GetId();
    }
    auto pipe = std::make_unique<PipeFeature>(p.pipeName, pathId, p.od, 0.0);
    if (!s.material.empty())
      pipe->SetMaterial(s.material);
    if (inPlace) {
      pipe->SetId(part.GetFeature(2 * k + 1)->GetId());
      (void)part.ReplaceFeature(2 * k + 1, std::move(pipe));
    } else {
      part.AddFeature(std::move(pipe));
    }
  }
  return true;
}

bool SamePlacement(const glm::dmat4& a, const glm::dmat4& b) {
  for (int c = 0; c < 4; c++)
    for (int r = 0; r < 3; r++)
      if (std::abs(a[c][r] - b[c][r]) > 1e-9)
        return false;
  return true;
}

void SweepSpringOrphans(AppState& state, const AssemblyDocument& asmDoc,
                        uint64_t asmSlotId) {
  for (size_t i = state.parts.size(); i-- > 0;) {
    if (static_cast<int>(i) == state.activePart)
      continue;
    const Document* d = SlotDoc(state, i);
    if (d == nullptr || d->SpringOwnerOf().assembly != asmSlotId ||
        asmDoc.FindSpringById(d->SpringOwnerOf().spring) != nullptr)
      continue;
    std::string why;
    if (!DeletePart(state, i, &why))
      LOG_INFO("spring part '{}' kept: {}", state.parts[i].name, why);
  }
}

const AssemblyDocument* AssemblyOfSlot(const AppState& state, uint64_t slot) {
  for (size_t i = 0; i < state.parts.size(); i++)
    if (state.parts[i].id == slot)
      return static_cast<int>(i) == state.activePart
                 ? state.assembly.get()
                 : state.parts[i].assembly.get();
  return nullptr;
}

} // namespace

SpringSyncReport SyncSprings(AppState& state, AssemblyDocument& asmDoc,
                             uint64_t asmSlotId) {
  SpringSyncReport report;
  if (asmDoc.GetSprings().empty())
    return report;
  const assembly::PartResolver parts = PartResolverFor(state);
  const assembly::AssemblyResolver asms = AssemblyResolverFor(state);
  bool moved = false;
  for (Spring& s : asmDoc.GetSprings()) {
    std::string why;
    const auto ends = spring::ResolveEnds(asmDoc, s, parts, asms, &why);
    if (!ends) {
      s.error = why;
      s.endsResolved = false;
      report.errored++;
      continue;
    }
    s.endsResolved = true;
    s.endOccA = ends->occA;
    s.endOccB = ends->occB;
    s.endLocalA = ends->localA;
    s.endLocalB = ends->localB;
    s.endFrameA = ends->frameA;
    s.endFrameB = ends->frameB;
    if (s.kind == SpringKind::Torsion) {
      const glm::dmat4 wa = asmDoc.FindById(ends->occA)->Rigid();
      const double nearRad = asmDoc.FindMateById(s.mateId)->rotation;
      s.angleRad = spring::AngleAt(
          *ends, wa, asmDoc.FindById(ends->occB)->Rigid(), nearRad);
      // the live part: the spring writes it, not a configuration
      Document* part = PartDocById(state, s.partId);
      if (part == nullptr || part->SpringOwnerOf().spring != s.id ||
          part->SpringOwnerOf().assembly != asmSlotId) {
        s.error = "its part (slot " + std::to_string(s.partId) +
                  ") is gone: remove the spring and add it again";
        report.errored++;
        continue;
      }
      if (Occurrence* occ = asmDoc.FindById(s.occurrenceId)) {
        const glm::dmat4 want = spring::TorsionPlacement(s, wa * ends->frameA);
        if (!SamePlacement(occ->Rigid(), want)) {
          assembly::DecomposeRigid(want, occ->position, occ->orientation);
          moved = true;
        }
      }
      if (WriteSpringPart(*part, s, 0.0))
        report.written++;
      s.writtenStamp = part->SaveStamp();
      s.error = spring::StateWhy(s, s.angleRad);
      if (!s.error.empty())
        report.errored++;
      continue;
    }
    const glm::dvec3 a = glm::dvec3(asmDoc.FindById(ends->occA)->Rigid() *
                                    glm::dvec4(ends->localA, 1.0));
    const glm::dvec3 b = glm::dvec3(asmDoc.FindById(ends->occB)->Rigid() *
                                    glm::dvec4(ends->localB, 1.0));
    const double L = glm::length(b - a);
    s.lengthMm = L;
    // the live part: the spring writes it, not a configuration
    Document* part = PartDocById(state, s.partId);
    if (part == nullptr || part->SpringOwnerOf().spring != s.id ||
        part->SpringOwnerOf().assembly != asmSlotId) {
      s.error = "its part (slot " + std::to_string(s.partId) +
                ") is gone: remove the spring and add it again";
      report.errored++;
      continue;
    }
    if (Occurrence* occ = asmDoc.FindById(s.occurrenceId)) {
      const glm::dmat4 want = spring::Placement(a, b);
      if (!SamePlacement(occ->Rigid(), want)) {
        assembly::DecomposeRigid(want, occ->position, occ->orientation);
        moved = true;
      }
    }
    s.error = spring::StateWhy(s, L);
    if (!s.error.empty()) {
      report.errored++;
      continue; // its part keeps the last length it could stand at
    }
    if (WriteSpringPart(*part, s, L))
      report.written++;
    s.builtLengthMm = L;
    s.writtenStamp = part->SaveStamp();
  }
  if (moved || report.written > 0)
    asmDoc.BumpVersion();
  return report;
}

void RestoreSpringParts(AppState& state, AssemblyDocument& asmDoc,
                        uint64_t asmSlotId) {
  for (Spring& s : asmDoc.GetSprings()) {
    // the live part: the spring writes it, not a configuration
    const Document* part = PartDocById(state, s.partId);
    if (part != nullptr && part->SpringOwnerOf().spring == s.id &&
        part->SpringOwnerOf().assembly == asmSlotId)
      continue;
    s.partId = MakeSpringPart(state, s.name, asmSlotId, s.id);
    if (Occurrence* occ = asmDoc.FindById(s.occurrenceId)) {
      occ->partId = s.partId;
    } else {
      Occurrence o;
      o.name = s.name;
      o.partId = s.partId;
      o.fixed = true;
      s.occurrenceId = asmDoc.AddOccurrence(o);
    }
  }
  SweepSpringOrphans(state, asmDoc, asmSlotId);
}

std::string SpringRefusal(AppState& state, const Spring& s) {
  if (!state.assembly)
    return "the active document is not an assembly: a spring joins parts of "
           "one (set_active_part)";
  if (std::string why = spring::Refusal(s); !why.empty())
    return why;
  if (s.kind == SpringKind::Torsion) {
    const Mate* m = state.assembly->FindMateById(s.mateId);
    if (m == nullptr)
      return "no mate " + std::to_string(s.mateId) + " here (list_mates)";
    if (std::string why = spring::TorsionMateRefusal(*m); !why.empty())
      return why;
    std::string why;
    const auto ends =
        spring::ResolveEnds(*state.assembly, s, PartResolverFor(state),
                            AssemblyResolverFor(state), &why);
    if (!ends)
      return why;
    const double t = spring::AngleAt(
        *ends, state.assembly->FindById(ends->occA)->Rigid(),
        state.assembly->FindById(ends->occB)->Rigid(), m->rotation);
    if (std::string st = spring::StateWhy(s, t); !st.empty())
      return "where the assembly stands " + st;
    return {};
  }
  for (const SpringEnd* e : {&s.a, &s.b}) {
    const std::string label = e == &s.a ? "end a" : "end b";
    const Occurrence* o = state.assembly->FindById(e->at.occurrenceId);
    if (o == nullptr)
      return label + ": no occurrence " + std::to_string(e->at.occurrenceId) +
             " (list_occurrences)";
    // the live part: the spring writes it, not a configuration
    const Document* d = PartDocById(state, o->partId);
    if (d != nullptr &&
        (d->RouteOwnerOf().IsSet() || d->SpringOwnerOf().IsSet()))
      return label + " is on '" + o->name +
             "', which is a route's or a spring's own part: a spring joins "
             "the parts it is fitted to";
    if (!e->pointMm && e->at.anchor.frameId == 0)
      return label + " is a Frame of a part (`frame`) or a point in its "
                     "coordinates (`point_mm`)";
  }
  std::string why;
  const auto ends =
      spring::ResolveEnds(*state.assembly, s, PartResolverFor(state),
                          AssemblyResolverFor(state), &why);
  if (!ends)
    return why;
  if (ends->occA == ends->occB)
    return "both ends are on '" + state.assembly->FindById(ends->occA)->name +
           "': a spring between two points of one placement never changes "
           "length; put its ends on the two parts it acts between";
  const glm::dvec3 a =
      glm::dvec3(state.assembly->FindById(ends->occA)->Rigid() *
                 glm::dvec4(ends->localA, 1.0));
  const glm::dvec3 b =
      glm::dvec3(state.assembly->FindById(ends->occB)->Rigid() *
                 glm::dvec4(ends->localB, 1.0));
  const double L = glm::length(b - a);
  if (L < 1e-6)
    return "its two ends stand at one point: a spring needs a length "
           "between them";
  if (std::string st = spring::StateWhy(s, L); !st.empty())
    return "where the assembly stands " + st;
  return {};
}

uint64_t AddSpring(AppState& state, Spring s, std::string* error) {
  if (std::string why = SpringRefusal(state, s); !why.empty()) {
    if (error)
      *error = why;
    return 0;
  }
  const uint64_t asmSlotId = ActiveSlotId(state);
  SnapshotAssembly(state);
  const bool unnamed = s.name.empty();
  const SpringKind kind = s.kind;
  const uint64_t id = state.assembly->AddSpring(std::move(s));
  Spring* added = state.assembly->FindSpringById(id);
  if (unnamed)
    added->name = (kind == SpringKind::Damper    ? "Damper "
                   : kind == SpringKind::Torsion ? "Torsion spring "
                                                 : "Spring ") +
                  std::to_string(id);
  added->partId = MakeSpringPart(state, added->name, asmSlotId, id);
  Occurrence o;
  o.name = added->name;
  o.partId = added->partId;
  o.fixed = true;
  const uint64_t occ = state.assembly->AddOccurrence(o);
  state.assembly->FindSpringById(id)->occurrenceId = occ;
  (void)SyncSprings(state, *state.assembly, asmSlotId);
  return id;
}

bool SetSpring(AppState& state, uint64_t id, Spring s, std::string* error) {
  const Spring* old =
      state.assembly ? state.assembly->FindSpringById(id) : nullptr;
  if (old == nullptr) {
    if (error)
      *error = "no spring " + std::to_string(id) + " here (list_springs)";
    return false;
  }
  s.id = id;
  s.partId = old->partId;
  s.occurrenceId = old->occurrenceId;
  if (std::string why = SpringRefusal(state, s); !why.empty()) {
    if (error)
      *error = why;
    return false;
  }
  SnapshotAssembly(state);
  *state.assembly->FindSpringById(id) = std::move(s); // transient cleared
  state.assembly->BumpVersion();
  (void)SyncSprings(state, *state.assembly, ActiveSlotId(state));
  return true;
}

bool RemoveSpring(AppState& state, uint64_t id, std::string* error) {
  const Spring* s =
      state.assembly ? state.assembly->FindSpringById(id) : nullptr;
  if (s == nullptr) {
    if (error)
      *error = "no spring " + std::to_string(id) + " here (list_springs)";
    return false;
  }
  SnapshotAssembly(state);
  (void)state.assembly->RemoveOccurrence(s->occurrenceId);
  (void)state.assembly->RemoveSpring(id);
  SweepSpringOrphans(state, *state.assembly, ActiveSlotId(state));
  return true;
}

uint64_t MakeSpringBetween(AppState& state, const SpringEnd& a,
                           const SpringEnd& b, std::string* why) {
  const auto fail = [&](std::string w) {
    if (why)
      *why = std::move(w);
    return uint64_t{0};
  };
  if (!state.assembly)
    return fail("the active document is not an assembly");
  Spring s;
  s.kind = SpringKind::Spring;
  s.a = a;
  s.b = b;
  std::string w;
  const auto ends =
      spring::ResolveEnds(*state.assembly, s, PartResolverFor(state),
                          AssemblyResolverFor(state), &w);
  if (!ends)
    return fail(w);
  const glm::dvec3 pa =
      glm::dvec3(state.assembly->FindById(ends->occA)->Rigid() *
                 glm::dvec4(ends->localA, 1.0));
  const glm::dvec3 pb =
      glm::dvec3(state.assembly->FindById(ends->occB)->Rigid() *
                 glm::dvec4(ends->localB, 1.0));
  const double L = glm::length(pb - pa);
  if (L < 1e-6)
    return fail("its two ends stand at one point: drag to a frame or a part "
                "away from where it starts");
  // Derived from what it spans (docs/assemblies/README.md#springs-in-the-gui).
  s.freeLengthMm = L;
  s.coilDMm = L / 4.0;
  s.wireDMm = s.coilDMm / 8.0;
  s.coils = std::max(2.0, std::round(L / (3.0 * s.wireDMm)));
  s.rateNPerMm = spring::CoilRateNPerMm(s.wireDMm, s.coilDMm, s.coils);
  return AddSpring(state, std::move(s), why);
}

uint64_t MakeTorsionSpringOn(AppState& state, uint64_t mateId,
                             std::string* why) {
  const auto fail = [&](std::string w) {
    if (why)
      *why = std::move(w);
    return uint64_t{0};
  };
  if (!state.assembly)
    return fail("the active document is not an assembly");
  const Mate* m = state.assembly->FindMateById(mateId);
  if (m == nullptr)
    return fail("that mate is gone");
  if (std::string w = spring::TorsionMateRefusal(*m); !w.empty())
    return fail(w);
  Spring s;
  s.kind = SpringKind::Torsion;
  s.mateId = mateId;
  std::string w;
  const auto ends =
      spring::ResolveEnds(*state.assembly, s, PartResolverFor(state),
                          AssemblyResolverFor(state), &w);
  if (!ends)
    return fail(w);
  // Derived from what it acts on (docs/assemblies/README.md
  // #springs-in-the-gui): the thinner side's smallest extent.
  double thin = 0.0;
  for (const uint64_t occ : {m->a.occurrenceId, m->b.occurrenceId}) {
    const Occurrence* o = state.assembly->FindById(occ);
    const Document* part = o ? OccurrencePartDoc(state, *o) : nullptr;
    if (part == nullptr)
      continue;
    glm::dvec3 lo(std::numeric_limits<double>::infinity()), hi(-lo);
    for (const Body& b : part->GetBodies()) {
      glm::dvec3 blo, bhi;
      b.shape.GetBoundingBox(blo, bhi);
      lo = glm::min(lo, blo);
      hi = glm::max(hi, bhi);
    }
    if (!(hi.x >= lo.x))
      continue;
    const glm::dvec3 ext = hi - lo;
    const double least = std::min({ext.x, ext.y, ext.z});
    if (least > 0.0 && (thin == 0.0 || least < thin))
      thin = least;
  }
  if (thin <= 0.0)
    return fail("neither side of the mate is a part with a solid to size "
                "the spring by");
  s.freeAngleDeg = angles::ToDegrees(spring::AngleAt(
      *ends, state.assembly->FindById(ends->occA)->Rigid(),
      state.assembly->FindById(ends->occB)->Rigid(), m->rotation));
  s.coilDMm = thin / 2.0;
  s.wireDMm = s.coilDMm / 8.0;
  s.coils = 5.0;
  s.rateNmmPerRad = spring::TorsionRateNmmPerRad(s.wireDMm, s.coilDMm, s.coils);
  return AddSpring(state, std::move(s), why);
}

std::string SpringDesignation(const Spring& s) {
  if (s.kind == SpringKind::Torsion)
    return std::format("torsion spring, wire {:.6g} mm, coil {:.6g} mm, "
                       "{:.6g} coils, free at {:.6g} deg, {:.6g} N*mm/rad",
                       s.wireDMm, s.coilDMm, s.coils, s.freeAngleDeg,
                       s.rateNmmPerRad.value_or(0.0)) +
           (s.preloadNmm != 0.0
                ? std::format(", preload {:.6g} N*mm", s.preloadNmm)
                : std::string());
  if (s.kind == SpringKind::Damper)
    return std::format("damper, body {:.6g} x {:.6g} mm, rod {:.6g} mm, "
                       "{:.6g} N*s/mm",
                       s.bodyDMm, s.bodyLengthMm, s.rodDMm, s.dampingNsPerMm);
  const std::string rate = s.rateNPerMm
                               ? std::format("{:.6g} N/mm", *s.rateNPerMm)
                               : std::string("rate by table");
  return std::format("coil spring, wire {:.6g} mm, coil {:.6g} mm, {:.6g} "
                     "coils, free {:.6g} mm, {}",
                     s.wireDMm, s.coilDMm, s.coils, s.freeLengthMm, rate) +
         (s.preloadN != 0.0 ? std::format(", preload {:.6g} N", s.preloadN)
                            : std::string());
}

std::string SpringOwnerLabel(const AppState& state, const Document& part) {
  const Document::SpringOwner& o = part.SpringOwnerOf();
  if (!o.IsSet())
    return {};
  std::string label = "spring " + std::to_string(o.spring);
  for (size_t i = 0; i < state.parts.size(); i++) {
    if (state.parts[i].id != o.assembly)
      continue;
    if (const AssemblyDocument* a = AssemblyOfSlot(state, o.assembly))
      if (const Spring* s = a->FindSpringById(o.spring))
        label = std::string(s->kind == SpringKind::Damper    ? "damper '"
                            : s->kind == SpringKind::Torsion ? "torsion "
                                                               "spring '"
                                                             : "spring '") +
                s->name + "' (id " + std::to_string(o.spring) + ")";
    return label + " in assembly '" + state.parts[i].name + "'";
  }
  return label;
}

const Spring* SpringOfPart(const AppState& state, const Document& part) {
  const Document::SpringOwner& o = part.SpringOwnerOf();
  if (!o.IsSet())
    return nullptr;
  const AssemblyDocument* a = AssemblyOfSlot(state, o.assembly);
  return a != nullptr ? a->FindSpringById(o.spring) : nullptr;
}

bool IsSpringPart(AppState& state, uint64_t partId) {
  const Document* d = PartDocById(state, partId);
  return d != nullptr && d->SpringOwnerOf().IsSet();
}

const Spring* SpringOfOccurrence(const AppState& state, uint64_t occurrenceId) {
  if (!state.assembly)
    return nullptr;
  for (const Spring& s : state.assembly->GetSprings())
    if (s.occurrenceId == occurrenceId)
      return &s;
  return nullptr;
}

std::string SpringPartEditRefusal(const AppState& state, const Document* doc,
                                  uint64_t stampBefore) {
  if (doc == nullptr || !doc->SpringOwnerOf().IsSet() ||
      doc->SaveStamp() == stampBefore)
    return {};
  if (const Spring* s = SpringOfPart(state, *doc);
      s != nullptr && s->writtenStamp == doc->SaveStamp())
    return {}; // the spring's own write
  return "this part is the output of " + SpringOwnerLabel(state, *doc) +
         ": its coil is written from where its ends stand, so an edit here "
         "would be lost at its next solve. Change the spring (set_spring) on "
         "its assembly's tab instead";
}

bool SpringPlaybackWorld(const AppState& state, const Occurrence& o,
                         glm::dmat4& out) {
  if (state.motionPlaybackStudy == 0 || !state.assembly)
    return false;
  const Spring* s = SpringOfOccurrence(state, o.id);
  if (s == nullptr || !s->endsResolved)
    return false;
  const auto worldOf = [&](uint64_t occ) {
    glm::dmat4 w;
    if (MotionPlaybackWorld(state, occ, w))
      return w;
    const Occurrence* x = state.assembly->FindById(occ);
    return x ? x->Rigid() : glm::dmat4(1.0);
  };
  if (s->kind == SpringKind::Torsion) {
    // Its coil turns with the hinge's a side; it does not change shape.
    out = spring::TorsionPlacement(*s, worldOf(s->endOccA) * s->endFrameA);
    return true;
  }
  if (!(s->builtLengthMm > 0.0))
    return false;
  const glm::dvec3 a =
      glm::dvec3(worldOf(s->endOccA) * glm::dvec4(s->endLocalA, 1.0));
  const glm::dvec3 b =
      glm::dvec3(worldOf(s->endOccB) * glm::dvec4(s->endLocalB, 1.0));
  const double L = glm::length(b - a);
  if (L < 1e-9)
    return false;
  out = glm::scale(spring::Placement(a, b),
                   glm::dvec3(1.0, 1.0, L / s->builtLengthMm));
  return true;
}

double SpringPartLength(const Document& part, const Spring& s) {
  constexpr double kNone = std::numeric_limits<double>::quiet_NaN();
  if (s.kind == SpringKind::Spring) {
    // SpecsAt: a helix of `turns` at pitch (length - wire) / turns.
    const auto* cv = part.FeatureCount() == 2
                         ? dynamic_cast<const CurveFeature*>(part.GetFeature(0))
                         : nullptr;
    if (cv == nullptr || cv->kind != Curve3DKind::Helix)
      return kNone;
    return cv->pitch * cv->turns + s.wireDMm;
  }
  if (s.kind == SpringKind::Damper) {
    // SpecsAt: the rod's axis ends at the length.
    const auto* rod =
        part.FeatureCount() == 4
            ? dynamic_cast<const CurveFeature*>(part.GetFeature(2))
            : nullptr;
    if (rod == nullptr || rod->points.size() != 2)
      return kNone;
    return rod->points[1].z;
  }
  return kNone;
}

namespace {

AssemblyDocument& SettleTarget(AppState& state) {
  if (!state.assembly)
    throw std::runtime_error(
        "the active document is not an assembly: springs settle parts of "
        "one; switch tabs with set_active_part (see list_parts)");
  return *state.assembly;
}

std::optional<assembly::AssemblyMass> MassFor(AppState& state,
                                              const reactions::Request& r) {
  if (!r.gravity && r.accelerationG == glm::dvec3(0.0))
    return std::nullopt;
  return assembly::MassProperties(*state.assembly, PartResolverFor(state),
                                  AssemblyResolverFor(state),
                                  LaidUpResolverFor(state));
}

} // namespace

equilibrium::Result
SettleSprings(AppState& state, const reactions::Request& request, bool leave) {
  AssemblyDocument& asmDoc = SettleTarget(state);
  const auto mass = MassFor(state, request);
  equilibrium::Result rest = equilibrium::Settle(
      asmDoc, PartResolverFor(state), AssemblyResolverFor(state), request,
      mass ? &*mass : nullptr);
  if (leave) {
    SnapshotAssembly(state);
    equilibrium::ApplyRest(asmDoc, rest);
    SolveActiveAssembly(state);
    asmDoc.BumpVersion();
  }
  return rest;
}

std::vector<equilibrium::SampleRest>
SettleSpringsOver(AppState& state, const reactions::Request& request,
                  uint64_t studyId) {
  AssemblyDocument& asmDoc = SettleTarget(state);
  const MotionStudy* study = asmDoc.FindMotionStudyById(studyId);
  if (study == nullptr) {
    std::string have;
    for (const MotionStudy& s : asmDoc.GetMotionStudies())
      have += (have.empty() ? "" : ", ") + std::to_string(s.id) + " (" +
              s.name + ")";
    throw std::runtime_error(
        "no motion study with id " + std::to_string(studyId) +
        "; studies here: " + (have.empty() ? "none" : have));
  }
  const auto mass = MassFor(state, request);
  return equilibrium::SettleOver(asmDoc, PartResolverFor(state),
                                 AssemblyResolverFor(state), request,
                                 mass ? &*mass : nullptr, *study);
}

} // namespace ui
