// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/AssemblyActions.h"

#include "core/cam/CamToolpath.h" // StockBounds (the placement snap)
#include "imgui.h" // KeyCtrl: the placement drag snaps unless Ctrl says free
#include "ui/CamPanel.h" // ActiveCamSetup, RefreshCamToolpaths (the placement gizmo)
#include "ui/CamTool.h" // RunCamVerification
#include "ui/DocumentSlots.h"
#include "ui/JobActions.h" // JobPlacedBodies
#include "ui/ProjectActions.h"
#include "ui/SelectionPipeline.h"
#include "ui/ViewActions.h"

#include "ui/FeatureEditor.h" // PickSlot, kMateSessionSlot (U7c mate slots)

#include "cad/CADKernel.h" // CADKernel::ImportedModel (import)
#include "cad/CADMaterials.h"
#include "cad/CADMeshConverter.h"
#include "cad/FaceSelector.h"
#include "common/Logger.h"
#include "core/AssemblySolve.h"
#include "core/Command.h"
#include "core/ElementOrigin.h"
#include "core/Feature.h"
#include "core/MassProps.h"
#include "core/Measure.h"
#include "core/PatternMate.h"
#include "core/drawing/DrawingCallout.h"
#include "core/drawing/DrawingDimension.h"
#include "core/drawing/DrawingExport.h"
#include "core/drawing/DrawingProjection.h"
#include "core/drawing/DrawingRender.h"
#include "core/features/BooleanFeature.h"
#include "core/features/DatumAxisFeature.h"
#include "core/features/DatumPlaneFeature.h"
#include "core/features/ExtrudeFeature.h"
#include "core/features/FastenerFeature.h"
#include "core/features/FilletFeature.h"
#include "core/features/HoleFeature.h"
#include "core/features/HolePatternFeature.h"
#include "core/io/Autosaver.h"
#include "core/io/GitVault.h"
#include "core/io/ImportAssembly.h"
#include "core/io/Serialization.h"
#include "core/parts/AxisStack.h"
#include "core/parts/FastenerProfile.h"
#include "core/parts/FastenerTable.h"
#include "render/Camera.h"
#include "render/FieldRenderer.h"
#include "render/IBLTextures.h"
#include "render/MeshRenderer.h"
#include "render/OutlineRenderer.h"
#include "render/RayTracingRenderer.h"
#include "render/SketchRenderer.h"
#include "render/VulkanCommon.h"
#include "ui/DragMath.h"
#include "ui/PatternMateActions.h" // PlacedPatterns

#include "core/features/PatternFeature.h"
#include "core/features/RevolveFeature.h"
#include "core/features/SketchFeature.h"
#include "core/sketch/SketchProfile.h"
#include "ui/PreviewFeature.h"
#include "ui/SketchInteraction.h" // SketchUVToScreen
#include <nlohmann/json.hpp>

#include <glm/gtc/matrix_transform.hpp> // glm::translate
#include <glm/gtc/quaternion.hpp>       // glm::mat4_cast

#include "ui/AppActionsInternal.h"
#include "ui/AppState.h"
#include <algorithm>
#include <cfloat>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <limits>
#include <map>
#include <set>
#include <unordered_map>
#include <unordered_set>

#include <OSD.hxx>              // per-thread signal handler (prewarm workers)
#include <Standard_Failure.hxx> // ...and what it converts faults into

#include <atomic>
#include <thread>

// Putting a standard fastener in a hole: deriving which one from the hole it
// is dropped on, sizing it to the stack it has to span, and mating it to
// every interface along the way.
// Split out of AssemblyActions.cpp (docs/architecture.md#the-ui-actions-layer).
// AssemblyActions.h still declares everything it declared.

namespace ui {

namespace {
// AddFastener's body. `snapshot` is whether it takes its own undo step: a
// lone placement does, a fit takes ONE for the whole joint before its first
// piece (docs/parts/README.md#placing-is-one-undo-step).
uint64_t PlaceFastener(AppState& state, const std::string& standard,
                       const std::string& size, double length,
                       const std::string& drive, const glm::dvec3& position,
                       const glm::dquat& orientation, std::string* error,
                       uint64_t ridesOn, std::string* warning, bool snapshot) {
  const auto fail = [&](const std::string& why) -> uint64_t {
    if (error)
      *error = why;
    return 0;
  };
  if (state.assembly == nullptr)
    return fail("a fastener is a bought part placed in an ASSEMBLY, not "
                "geometry in a part — on a part tab it would be machined by "
                "CAM, counted as the part's own mass, and reported by "
                "check_geometry as a disconnected body. Switch to an assembly "
                "tab (set_active_part) and place it there.");

  // Built once, off to the side, purely to name the spec and to let the table
  // refuse an unstocked one BEFORE a document exists for it. A refusal that
  // arrives after a tab has been created leaves the tab behind.
  FastenerFeature probe("", standard, size, length);
  probe.drive = drive;
  {
    Document scratch;
    auto copy = std::make_unique<FastenerFeature>(probe);
    scratch.AddFeature(std::move(copy));
    if (scratch.GetBodies().empty())
      return fail(scratch.GetFeature(0)->GetError());
  }
  const std::string designation = probe.Designation();

  // One part per spec: an existing one with this designation is THE part, and
  // every occurrence of it aggregates in the BOM for free.
  uint64_t partId = PartIdByName(state, designation);
  if (partId == 0) {
    const int assemblyTab = state.activePart;
    AddPart(state, designation); // switches tabs, like the importer's
    PartSlot& slot = state.parts[static_cast<size_t>(state.activePart)];
    slot.folder = kStandardPartsFolder;
    CreateFolder(state, kStandardPartsFolder);
    partId = slot.id;
    auto feature = std::make_unique<FastenerFeature>(probe);
    feature->SetName(designation);
    state.document->AddFeature(std::move(feature));
    // Back to the assembly the caller was on: creating the part is a side
    // effect of placing one, and a tab switch the caller did not ask for is
    // the kind of thing that reads as a bug.
    if (assemblyTab >= 0 && assemblyTab < static_cast<int>(state.parts.size()))
      SetActivePart(state, static_cast<size_t>(assemblyTab));
  }
  if (state.assembly == nullptr)
    return fail("could not return to the assembly after creating " +
                designation);

  // Every refusal is behind us, and the assembly is about to change.
  if (snapshot)
    SnapshotAssembly(state);
  Occurrence occ;
  occ.partId = partId;
  occ.name = designation;
  occ.position = position;
  occ.orientation = orientation;
  // Attached to the part it bears on, so it travels with that part and cannot
  // be dragged out of its hole on its own (docs/parts/README.md). The
  // offset is whatever the two poses already imply, expressed in the parent's
  // frame — quaternion arithmetic rather than a matrix round trip, which is
  // exact for a rigid placement and needs no decomposition.
  if (const Occurrence* parent =
          ridesOn != 0 ? state.assembly->FindById(ridesOn) : nullptr) {
    const glm::dquat inv = glm::inverse(parent->orientation);
    occ.attachedTo = ridesOn;
    occ.attachOffset = inv * (position - parent->position);
    occ.attachRotation = inv * orientation;
  }
  const uint64_t id = state.assembly->AddOccurrence(occ);
  // ...and to the HOLE it sits in, so it follows the hole when that moves
  // inside the part (docs/parts/README.md#attached-and-mated). A piece put
  // down off any hole rides the part's frame, and the caller hears why.
  if (Occurrence* placed = state.assembly->FindById(id);
      placed != nullptr && placed->attachedTo != 0 &&
      !assembly::BindRiderToHole(*state.assembly, *placed,
                                 PartResolverFor(state),
                                 AssemblyResolverFor(state)) &&
      warning != nullptr)
    *warning = placed->name + " " + placed->attachWarning;
  return id;
}
} // namespace

uint64_t AddFastener(AppState& state, const std::string& standard,
                     const std::string& size, double length,
                     const std::string& drive, const glm::dvec3& position,
                     const glm::dquat& orientation, std::string* error,
                     uint64_t ridesOn, std::string* warning) {
  return PlaceFastener(state, standard, size, length, drive, position,
                       orientation, error, ridesOn, warning, true);
}

namespace {
// +Z (a fastener's own reach direction) rotated onto `to`.
//
// Written out rather than pulled from glm's experimental quaternion header,
// which this file does not otherwise need and which errors unless a global
// GLM_ENABLE_EXPERIMENTAL is defined.
glm::dquat AlignZTo(const glm::dvec3& to) {
  const glm::dvec3 from(0.0, 0.0, 1.0);
  const double dot = glm::dot(from, to);
  if (dot < -0.999999)
    return glm::dquat(0.0, 1.0, 0.0, 0.0); // 180 degrees about X
  if (dot > 0.999999)
    return glm::dquat(1.0, 0.0, 0.0, 0.0);
  const glm::dvec3 c = glm::cross(from, to);
  return glm::normalize(glm::dquat(1.0 + dot, c.x, c.y, c.z));
}

// One dimension of a companion part (a washer's thickness), refusing by name
// when the standard is not the kind the caller asked it to be. A "washer"
// that turns out to be a nut would place silently and be found by eye.
std::optional<double> CompanionDim(const std::string& standard,
                                   parts::Kind wanted, const std::string& size,
                                   std::initializer_list<const char*> columns,
                                   std::string* why) {
  const parts::Profile* profile = parts::ProfileFor(standard);
  if (profile == nullptr) {
    *why = "\"" + standard +
           "\" is not a standard this build makes — it makes " +
           parts::KnownStandards();
    return std::nullopt;
  }
  if (profile->kind != wanted) {
    *why = profile->designation + " is a " + profile->what + ", not a " +
           (wanted == parts::Kind::Nut ? "nut" : "washer");
    return std::nullopt;
  }
  const auto dims = parts::Dimensions(standard, size, why);
  if (!dims)
    return std::nullopt;
  for (const char* column : columns) {
    const auto it = dims->find(column);
    if (it != dims->end())
      return it->second;
  }
  *why = profile->designation + " " + size + " has no thickness to stack";
  return std::nullopt;
}

// The planar face an axis crosses at `t`, named the way a mate connector
// wants it: whose body owns it, and the face's mapped name.
//
// A bolt joins two parts, and a mate between parts anchors on FACES — so the
// joint a fastener makes has to be found in the same geometry its traversal
// already walked. Perpendicular to the axis, at the right distance along it,
// facing `outward`.
//
// Coplanar candidates (a stepped part has them) are broken by centroid
// distance to the axis, and it is worth saying why that crude tiebreak is
// enough: every face in the running is in the SAME PLANE, so picking the
// other one moves nothing — the mate's in-plane dx/dy absorb the difference
// and the joint holds identically. The tiebreak decides which face the mate
// is LABELLED with, not where anything ends up.
//
// With it, the RIM: the face's circular edge centred on the axis, which the
// mate snaps its connector to (the hole's centre), so the joint holds the
// two HOLES together. Anchored on the faces alone, it held their centroids
// apart by the dx/dy measured at the fit: on the pan/tilt head a heavier
// camera grew the yoke and the worm blocks unevenly, the centroids moved
// against the holes, and every bolted block missed its joint by 5 mm
// (generators/pantilt/README.md). A face with a rim on the axis is the
// hole's, and wins over a coplanar one without.
struct InterfaceFace {
  ElementRef face;
  ElementRef rim; // unset when the face has no circle on the axis
};

std::optional<InterfaceFace> FaceAcrossAxis(const assembly::FlatInstance& inst,
                                            const glm::dvec3& origin,
                                            const glm::dvec3& along, double t,
                                            const glm::dvec3& outward) {
  if (inst.part == nullptr)
    return std::nullopt;
  constexpr double kSquare = 0.999; // perpendicular enough to the axis
  constexpr double kOnPlane = 0.05; // mm off the expected station
  constexpr double kOnAxis = 1e-3;  // mm: a rim's centre ON the axis
  const glm::dvec3 at = origin + along * t;
  std::optional<InterfaceFace> best;
  double nearest = 0.0;
  std::vector<CADShape::FaceSnap> snaps;
  for (const Body& body : inst.part->GetBodies()) {
    for (const auto& [faceIndex, name] : body.elementMap.names) {
      glm::dvec3 o, n, xHint;
      if (!body.shape.FacePlane(faceIndex, o, n, xHint))
        continue; // not planar: FaceAxis would answer, a bolt face is a plane
      const glm::dvec3 nw =
          glm::normalize(glm::dvec3(inst.world * glm::dvec4(n, 0.0)));
      if (glm::dot(nw, outward) < kSquare)
        continue;
      const glm::dvec3 ow = glm::dvec3(inst.world * glm::dvec4(o, 1.0));
      if (std::abs(glm::dot(ow - at, along)) > kOnPlane)
        continue;
      const auto info = Measure::DescribeFaceAt(body, faceIndex);
      if (!info)
        continue;
      const glm::dvec3 c =
          glm::dvec3(inst.world * glm::dvec4(info->centroid, 1.0)) - at;
      const double off = glm::length(c - glm::dot(c, along) * along);
      ElementRef rim;
      snaps.clear();
      body.shape.FaceSnapPoints(faceIndex, snaps);
      for (const CADShape::FaceSnap& sp : snaps) {
        if (!sp.circleCenter)
          continue;
        const glm::dvec3 p =
            glm::dvec3(inst.world * glm::dvec4(sp.point, 1.0)) - at;
        const std::string* edge = body.elementMap.EdgeNameOf(sp.edgeIndex);
        if (edge != nullptr &&
            glm::length(p - glm::dot(p, along) * along) < kOnAxis) {
          rim = ElementRef{body.createdBy, *edge};
          break;
        }
      }
      if (best) {
        if (best->rim.IsSet() && !rim.IsSet())
          continue;
        if (best->rim.IsSet() == rim.IsSet() && off >= nearest)
          continue;
      }
      best = InterfaceFace{ElementRef{body.createdBy, name}, rim};
      nearest = off;
    }
  }
  return best;
}

// Hold two parts a fastener clamps to each other: a fastened mate across the
// interface between them, in the pose they are ALREADY in
// (docs/parts/README.md).
//
// Attaching the hardware to the parts makes the screw follow its plate. It
// does not make the plates follow each other, so before this a bolted joint
// tore open the moment either part was dragged — and the Mates list, where a
// person looks to see what holds an assembly together, stayed empty.
//
// `tA` is where the axis LEAVES a and `tB` where it ENTERS b: the two faces
// that touch, which is the interface a person would have picked by hand. A
// gap between them is not an error here — it is an unmodelled gasket or a
// defect, the traversal already says which in the summary, and the mate holds
// whatever is actually there.
//
// The DOFs are MEASURED, never assumed: both connector frames are resolved
// through the same ConnectorLocalFrame the solver uses, and flip/rotation/
// offset/dx/dy come out of the transform between them. So the solve that
// follows moves nothing — which is the whole requirement, since the parts
// are already where the person put them and a mate that "corrects" them is
// a mate that breaks the model it was meant to record.
//
// Returns the mate's id, or 0 if the geometry could not name both faces or
// the two frames are not square to one axis — no mate is better than a wrong
// one, and the fastener itself is placed either way.
uint64_t JoinAcrossInterface(AppState& state, const assembly::FlatInstance& a,
                             double tA, const assembly::FlatInstance& b,
                             double tB, const glm::dvec3& centre,
                             const glm::dvec3& axis) {
  const glm::dvec3 into = -axis;
  const std::optional<InterfaceFace> faceA =
      FaceAcrossAxis(a, centre, into, tA, into);
  const std::optional<InterfaceFace> faceB =
      FaceAcrossAxis(b, centre, into, tB, axis);
  if (!faceA || !faceB)
    return 0;

  Mate mate;
  mate.type = MateType::Fastened;
  mate.name = "Bolted";
  mate.bolted = true; // the mark, not the name (a rename keeps it)
  mate.a.occurrenceId = a.rootOccurrenceId;
  mate.a.innerPath = a.innerIds;
  mate.a.anchor.face = faceA->face;
  mate.a.anchor.snapEdge = faceA->rim;
  mate.b.occurrenceId = b.rootOccurrenceId;
  mate.b.innerPath = b.innerIds;
  mate.b.anchor.face = faceB->face;
  mate.b.anchor.snapEdge = faceB->rim;

  const assembly::PartResolver resolve = PartResolverFor(state);
  const assembly::AssemblyResolver asmResolve = AssemblyResolverFor(state);
  const auto fa = assembly::ConnectorLocalFrame(mate.a, *state.assembly,
                                                resolve, nullptr, asmResolve);
  const auto fb = assembly::ConnectorLocalFrame(mate.b, *state.assembly,
                                                resolve, nullptr, asmResolve);
  const Occurrence* occA = state.assembly->FindById(mate.a.occurrenceId);
  const Occurrence* occB = state.assembly->FindById(mate.b.occurrenceId);
  if (!fa || !fb || occA == nullptr || occB == nullptr)
    return 0;

  // What the solver will compose: world(b's frame) = world(a's frame) · adjust.
  const glm::dmat4 wa = OccurrenceMatrix(*occA) * *fa;
  const glm::dmat4 wb = OccurrenceMatrix(*occB) * *fb;
  const glm::dmat4 rel = glm::inverse(wa) * wb;

  // Read the mate's DOFs off `rel`. A fastened adjust is T(dx,dy,offset) ·
  // Rz(rotation) · [Rx(180)], and both frames' Z lie along the same hole
  // axis, so it can express this transform exactly — but only if it really
  // is of that form, which the check below insists on rather than assumes.
  mate.flipped = rel[2][2] < 0.0;
  mate.rotation = std::atan2(rel[0][1], rel[0][0]);
  mate.dx = rel[3][0];
  mate.dy = rel[3][1];
  mate.offset = rel[3][2];
  glm::dmat4 adjust(1.0);
  adjust = glm::translate(
      adjust, glm::dvec3(mate.dx.value, mate.dy.value, mate.offset.value));
  adjust = glm::rotate(adjust, mate.rotation.value, glm::dvec3(0.0, 0.0, 1.0));
  if (mate.flipped)
    adjust = glm::rotate(adjust, glm::pi<double>(), glm::dvec3(1.0, 0.0, 0.0));
  for (int c = 0; c < 4; c++)
    for (int r = 0; r < 4; r++)
      if (std::abs(adjust[c][r] - rel[c][r]) > 1e-3)
        return 0; // the two faces are not square to one axis: say nothing

  return state.assembly->AddMate(mate);
}
} // namespace

std::vector<std::vector<Measure::RadiusCover>>
FastenerCoversOn(AppState& state, const AssemblyDocument& assembly,
                 uint64_t partId, size_t* fasteners) {
  auto flat = assembly::Flatten(assembly, PartResolverFor(state),
                                AssemblyResolverFor(state));
  if (!flat)
    throw std::runtime_error("the assembly cannot be walked: " + flat.error());
  // Every fastener's bearing face, in the world of the assembly: its
  // bearing face is its own z = 0 with its body at -z, so out of the
  // material is its -z.
  std::vector<Measure::RadiusCover> world;
  for (const assembly::FlatInstance& inst : *flat) {
    const FastenerFeature* f = SoleFastenerOf(inst.part);
    if (f == nullptr || !inst.visible)
      continue;
    const std::optional<FastenerBearing> b = BearingOf(*f);
    if (!b)
      continue;
    Measure::RadiusCover c;
    c.centre = glm::dvec3(inst.world * glm::dvec4(0.0, 0.0, 0.0, 1.0));
    c.outward = glm::normalize(
        glm::dvec3(inst.world * glm::dvec4(0.0, 0.0, -1.0, 0.0)));
    c.radius = b->radius;
    c.to = b->sunk;
    world.push_back(c);
  }
  // Into the frame of each placement of the part. A mirrored placement is
  // the part's other hand, a different shape, and says nothing about this
  // one's rims.
  std::vector<std::vector<Measure::RadiusCover>> out;
  for (const assembly::FlatInstance& inst : *flat) {
    if (inst.partId != partId || inst.mirrored)
      continue;
    const glm::dmat4 toPart = glm::inverse(inst.world);
    std::vector<Measure::RadiusCover>& local = out.emplace_back();
    for (Measure::RadiusCover c : world) {
      c.centre = glm::dvec3(toPart * glm::dvec4(c.centre, 1.0));
      c.outward = glm::dvec3(toPart * glm::dvec4(c.outward, 0.0));
      local.push_back(c);
    }
  }
  if (out.empty())
    throw std::runtime_error(
        "the assembly does not place this part (unmirrored), so nothing in "
        "it covers the part's edges");
  if (fasteners != nullptr)
    *fasteners = world.size();
  return out;
}

namespace {
// FitFastenerToHole's body. `ownStep` is whether a placement takes its own
// undo step: a lone fit does, a pattern's fits share ONE taken before the
// first (docs/parts/README.md#placing-is-one-undo-step).
FastenerFit FitOne(AppState& state, const RimPick& rim,
                   const FastenerRequest& request, bool ownStep) {
  FastenerFit fit;
  const auto fail = [&](const std::string& why) -> FastenerFit {
    fit.ok = false;
    fit.why = why;
    return fit;
  };
  if (state.assembly == nullptr)
    return fail("a fastener goes in an ASSEMBLY — switch to the assembly tab "
                "and pick the rim of the hole it passes through");

  const parts::Profile* screwProfile = parts::ProfileFor(request.standard);
  if (screwProfile == nullptr)
    return fail("\"" + request.standard +
                "\" is not a standard this build makes — it makes " +
                parts::KnownStandards());
  if (screwProfile->kind != parts::Kind::Screw)
    return fail(screwProfile->designation + " is a " + screwProfile->what +
                ", which does not pass through a hole — ask for a screw and "
                "put this on it with `nut` or `washer`");
  // An inch screw is fitted with inch hardware and read against the inch
  // clearance table (docs/parts/README.md#inch-joints); a metric nut or
  // washer on it is refused by name rather than by a table that does not
  // stock "1/4-20".
  const auto sameSeries = [&](const std::string& standard,
                              const char* what) -> std::string {
    const parts::Profile* p = parts::ProfileFor(standard);
    if (p == nullptr || p->inch == screwProfile->inch)
      return {};
    if (screwProfile->inch)
      return screwProfile->designation + " is an inch screw and " +
             p->designation + " a metric " + what + "; " +
             (std::string(what) == "nut"
                  ? "its nut is ASME B18.2.2 (nut: \"asme_b18_2_2\")"
                  : "this build has no inch washer, so leave the washers "
                    "off");
    return screwProfile->designation + " is a metric screw and " +
           p->designation + " an inch " + what;
  };
  if (!request.nut.empty())
    if (std::string why = sameSeries(request.nut, "nut"); !why.empty())
      return fail(why);
  if (request.washerUnderHead || request.washerUnderNut)
    if (std::string why = sameSeries(request.washer, "washer"); !why.empty())
      return fail(why);

  // Every placed leaf, once: the rim is on one of them and the stack is made
  // of the rest.
  const auto tPhase0 = std::chrono::steady_clock::now();
  const std::vector<assembly::FlatInstance> flat = FlattenActiveAssembly(state);
  const auto tPhaseFlat = std::chrono::steady_clock::now();
  std::vector<parts::PlacedBody> placed;
  // EVERY instance the element resolves on, not the first. An ElementRef is
  // unique within a PART; in an assembly it names one rim per placement of
  // that part, so collecting the candidates is what makes the ambiguity
  // visible instead of silently resolved.
  struct RimOn {
    const assembly::FlatInstance* inst;
    glm::dvec3 centre;
    glm::dvec3 axis;
    double radius;
  };
  std::vector<RimOn> candidates;
  std::optional<Measure::RimCircle> openRim; // a rim that does not close
  for (const assembly::FlatInstance& inst : flat) {
    if (inst.part == nullptr || !inst.visible)
      continue;
    for (const Body& body : inst.part->GetBodies()) {
      if (body.reference)
        continue; // a derived ghost is not the occurrence's matter
      parts::PlacedBody pb;
      pb.body = &body;
      pb.world = inst.world;
      pb.part = inst.path.empty() ? body.name : inst.path;
      pb.partId = inst.partId;
      pb.occurrence = inst.rootOccurrenceId;
      placed.push_back(pb);
    }
    // An ElementRef names a feature, and a part that does not contain that
    // feature cannot carry the rim — Measure::Describe's own first test, for
    // free. Worth the two lines: this loop runs over every leaf in the
    // assembly (302 on the OM615) and describes each one's geometry, which
    // was HALF of a fit's time; a bolt's rim lives on one part
    // (docs/parts/README.md#fitting-a-fastener-what-the-axis-crosses).
    const auto& instBodies = inst.part->GetBodies();
    if (std::none_of(instBodies.begin(), instBodies.end(), [&](const Body& b) {
          return b.createdBy == rim.element.featureId;
        }))
      continue;
    // The rim, in the frame the assembly puts it in. Described in the part's
    // own space and then placed, because that is where the ElementRef means
    // something.
    //
    // An ARC is a rim too. The faces round a hole split its rim wherever
    // they meet it — a seat that was two faces before the hole was cut, a
    // slot across it — and the pick lands on one piece. Every edge of the
    // body on the same circle is gathered, and the fit is to the whole
    // circle; only arcs that do not close it are refused, in those terms.
    const std::optional<Measure::RimCircle> circle =
        Measure::RimCircleOf(inst.part->GetBodies(), rim.element);
    if (!circle)
      continue;
    if (!circle->Closed()) {
      openRim = *circle;
      continue;
    }
    candidates.push_back(
        {&inst,
         glm::dvec3(inst.world * glm::dvec4(glm::dvec3(circle->centre), 1.0)),
         glm::normalize(glm::dvec3(inst.world *
                                   glm::dvec4(glm::dvec3(circle->axis), 0.0))),
         circle->radius});
  }
  if (candidates.empty() && openRim) {
    std::ostringstream why;
    why.precision(4);
    why << "this rim is " << openRim->arcs
        << (openRim->arcs == 1 ? " arc" : " arcs") << " covering "
        << openRim->coveredDeg
        << "° of its circle, and a fastener seats on a whole one. Pick "
           "the rim of a hole that goes all the way round — one circular "
           "edge, or arcs of one circle that close it.";
    return fail(why.str());
  }
  if (candidates.empty())
    return fail("pick the RIM of the hole — a circular edge, the one the head "
                "sits against. A cylindrical face has an axis but no "
                "direction, so it cannot say which end the fastener goes in "
                "from; the rim says both.");

  const RimOn* chosen = nullptr;
  if (rim.occurrence != 0) {
    for (const RimOn& c : candidates)
      if (c.inst->rootOccurrenceId == rim.occurrence &&
          (rim.innerPath.empty() || c.inst->innerIds == rim.innerPath))
        chosen = &c;
    if (chosen == nullptr) {
      std::string where;
      for (const RimOn& c : candidates)
        where += (where.empty() ? "" : ", ") + c.inst->path + " (" +
                 std::to_string(c.inst->rootOccurrenceId) + ")";
      return fail("occurrence " + std::to_string(rim.occurrence) +
                  " does not carry that rim — it is on " + where);
    }
  } else if (candidates.size() == 1) {
    chosen = &candidates.front();
  } else {
    // Refused, not guessed — and the ambiguity is wider than it first looks.
    // An element name is unique within a DOCUMENT, so it is shared not only
    // by every placement of one part but by every part built the same way:
    // two plates drawn with the same three features carry the same feature
    // ids and the same mapped names. Taking the first put the fastener at the
    // near end of a two-plate joint, which reads as correct in the viewport.
    std::string where;
    for (const RimOn& c : candidates)
      where += (where.empty() ? "" : ", ") + c.inst->path + " (occurrence " +
               std::to_string(c.inst->rootOccurrenceId) + ")";
    return fail("that element is on " + std::to_string(candidates.size()) +
                " placements — " + where +
                ". An element name is unique within a PART, so every "
                "placement of it and every part built the same way carry the "
                "same one; say which occurrence you mean. A pick in the "
                "viewport carries it, a name on its own does not.");
  }
  glm::dvec3 centre = chosen->centre;
  glm::dvec3 axis = chosen->axis;
  const double radius = chosen->radius;

  // Which size the hole is for. ASK IT FIRST: a hole that records its fit
  // states the answer outright, and reading a diameter backwards out of the
  // clearance table only guesses at it — a guess the dock round showed is
  // weak, since 48% of whole millimetres from 1 to 160 are some size's
  // clearance and a Ø32 ladder rung reads as an M30
  // (docs/modeling/holes-and-threads.md#hole).
  std::string why;
  const HoleFeature* drilled =
      drawing::FindHoleForRef(*chosen->inst->part, rim.element.name, radius);
  bool tapped = false;
  if (drilled != nullptr && !drilled->FitThread().empty()) {
    fit.size = drilled->FitThread();
    fit.clearance = drilled->fitKind;
    tapped = drilled->fitKind == "tapped";
  } else if (!request.size.empty()) {
    // The caller broke the tie. Believe the SIZE, but not that this hole is
    // one: a size whose clearances do not include this diameter would put an
    // M12 in an M6 hole and report it as derived.
    const auto fits = parts::ClearanceFits(request.size, &why);
    if (!fits)
      return fail(why);
    std::string matched;
    for (const auto& [column, value] : *fits)
      // An inch drawing's three decimals: half a thousandth of an inch
      // (parts::InchSizeForClearance's tolerance), 0.005 mm metric.
      if (std::abs(value - radius * 2.0) <
          (parts::InchNominal(request.size) ? 0.0005 * 25.4 + 1e-9 : 0.005))
        matched = column;
    if (matched.empty()) {
      std::ostringstream no;
      no.precision(4);
      no << "this hole is " << radius * 2.0 << " mm across, which is not a "
         << request.size << " clearance —";
      for (const auto& [column, value] : *fits)
        no << " " << column << " " << value << ",";
      no.seekp(-1, std::ios_base::end);
      no << " are. Pass the size the hole IS for, or pick another rim.";
      return fail(no.str());
    }
    fit.size = request.size;
    fit.clearance = matched;
  } else if (screwProfile->inch) {
    // An inch hole names a nominal size ("1/4"); the screw is the one its
    // standard makes at that size, which for a UNC table is one.
    const auto nominal = parts::InchSizeForClearance(radius * 2.0, &why);
    if (!nominal)
      return fail(why + " — so which " + screwProfile->designation +
                  " it is for cannot be read from it. Say the size outright.");
    std::string error;
    const parts::TableFile* screws = parts::Load(screwProfile->stem, &error);
    if (screws == nullptr)
      return fail(error);
    std::vector<std::string> sizes;
    for (const std::string& key : screws->tables.front().order)
      if (parts::InchNominal(key) == nominal->first)
        sizes.push_back(key);
    if (sizes.size() != 1)
      return fail("this hole is a " + nominal->first + " in " +
                  nominal->second + " clearance (ASME B18.2.8), and " +
                  screwProfile->designation +
                  (sizes.empty() ? " makes no " + nominal->first + " in screw"
                                 : " makes more than one at that size") +
                  " — pass `size`.");
    fit.size = sizes.front();
    fit.clearance = nominal->second;
  } else {
    const auto thread = parts::ThreadForClearance(radius * 2.0, &why);
    if (!thread) {
      // An inch hole asked for a metric screw: say what it IS for, which
      // is the fix, rather than only that it is no metric clearance.
      if (const auto inch = parts::InchSizeForClearance(radius * 2.0, nullptr))
        return fail(why + " It is a " + inch->first + " in " + inch->second +
                    " clearance (ASME B18.2.8): an inch screw fits it "
                    "(standard: \"asme_b18_3\", nut: \"asme_b18_2_2\").");
      return fail(why);
    }
    fit.size = thread->first;
    fit.clearance = thread->second;
  }

  // A countersunk screw sinks its head INTO the part, so it needs a
  // countersunk hole and the rim picked has to be the COUNTERSINK's, not the
  // bore's. This was a blanket refusal until holes could describe themselves;
  // the three questions below are the ones that refusal was standing in for
  // (docs/parts/README.md).
  if (screwProfile->lengthOverHead) {
    if (drilled == nullptr || drilled->kind != HoleKind::Countersink)
      return fail(screwProfile->designation +
                  " sinks its head into the part, so it needs a COUNTERSUNK "
                  "hole — this one is not, and the head would end up inside "
                  "solid material. Countersink the hole, or use a screw whose "
                  "head stands proud (iso4762, iso14579, iso7380, iso4017, "
                  "iso4014).");
    if (std::abs(radius * 2.0 - drilled->csDiameter) > 1e-3)
      return fail("pick the rim of the COUNTERSINK, not the bore — the head "
                  "sits in the cone, so " +
                  Mm(drilled->csDiameter) +
                  " across is the edge it bears on and " +
                  Mm(drilled->diameter) + " is the hole under it.");
    // Deep enough for the head? A countersink shallower than the head leaves
    // it standing proud of a surface that was machined to swallow it, which
    // is not something you can see at render distance.
    const auto dims = parts::Dimensions(screwProfile->stem, fit.size, &why);
    if (!dims)
      return fail(why);
    const auto csh = dims->find("csh_height");
    if (csh != dims->end() && drilled->csDepth < csh->second - 1e-6)
      return fail("the countersink is " + Mm(drilled->csDepth) +
                  " deep and an " + fit.size + " " + screwProfile->designation +
                  " head is " + Mm(csh->second) +
                  " — the head would stand proud of a surface cut to take it. "
                  "Deepen the countersink, or use a smaller screw.");
    if (request.washerUnderHead)
      return fail("a washer does not go under a countersunk head — the head "
                  "bears on the cone, not on the surface.");
  }

  // Down the axis, from the rim. The direction is chosen by which way there is
  // material to pass through: an axis has no sign, and picking the wrong one
  // would send the screw out into space.
  const double reach = 10000.0;
  std::vector<parts::StackSegment> stack = parts::TraverseAxis(
      placed, glm::dvec3(centre), glm::dvec3(-axis), radius, reach);
  const auto startsInPickedPart = [&](const auto& segments) {
    return std::any_of(segments.begin(), segments.end(), [&](const auto& seg) {
      return seg.partId == chosen->inst->partId &&
             seg.occurrence == chosen->inst->rootOccurrenceId &&
             seg.enter < 1e-3 && seg.thickness() > 1e-3;
    });
  };
  if (!startsInPickedPart(stack)) {
    axis = -axis; // an axis has no sign; take the way with material in it
    stack = parts::TraverseAxis(placed, glm::dvec3(centre), glm::dvec3(-axis),
                                radius, reach);
  }
  if (!startsInPickedPart(stack)) {
    for (const double sign : {-1.0, 1.0}) {
      const auto solid = parts::TraverseAxis(placed, glm::dvec3(centre),
                                             glm::dvec3(axis) * sign, 0, 1.0);
      if (startsInPickedPart(solid))
        return fail("that circular edge is the end of a SOLID in " +
                    chosen->inst->path + ", not a hole");
    }
    return fail("nothing lies along that hole's axis — the rim was picked on "
                "a surface feature rather than on a joint, so there is no "
                "stack for a fastener to span");
  }

  // The decomposition. Gaps are SPANNED and named rather than silently added:
  // a gap is either an unmodelled gasket or two parts that were meant to touch
  // and do not, and the geometry cannot tell those apart. Saying so is what
  // makes the second kind visible; contact_report reports it independently.
  // The optional SECOND pick: where the joint ends, when the axis carries on
  // past it. Resolved the same way the rim was, then projected onto the axis
  // — a point off the line is a mis-pick and says so rather than silently
  // sizing the screw to its shadow.
  double truncate = 0.0; // 0 = span everything on the axis
  if (request.farEnd.element.IsSet()) {
    // Every placement that answers to this name, not the first of them. A
    // name is unique within a PART, so both cart sides of a grill — mirror
    // parts built by the same code, so the same feature ids and the same
    // mapped names — carry it, and taking the first answered a bolt on the
    // right-hand side with the left-hand side's hole, 624 mm away. The rim
    // above has always refused that; this said it resolved "the same way"
    // and did not.
    std::vector<const assembly::FlatInstance*> carry;
    std::vector<glm::dvec3> where;
    for (const assembly::FlatInstance& inst : flat) {
      if (inst.part == nullptr || !inst.visible)
        continue;
      if (request.farEnd.occurrence != 0 &&
          inst.rootOccurrenceId != request.farEnd.occurrence)
        continue;
      if (!request.farEnd.innerPath.empty() &&
          inst.innerIds != request.farEnd.innerPath)
        continue;
      if (const std::optional<glm::dvec3> c = Measure::CentreOf(
              inst.part->GetBodies(), request.farEnd.element)) {
        carry.push_back(&inst);
        where.push_back(*c);
      }
    }
    if (carry.size() > 1) {
      std::string names;
      for (const assembly::FlatInstance* inst : carry)
        names += (names.empty() ? "" : ", ") + inst->path + " (occurrence " +
                 std::to_string(inst->rootOccurrenceId) + ")";
      return fail("that far end is on " + std::to_string(carry.size()) +
                  " placements — " + names +
                  ". Say which occurrence you mean: the second pick takes one "
                  "the same way the rim does.");
    }
    const assembly::FlatInstance* on = carry.empty() ? nullptr : carry.front();
    std::optional<glm::dvec3> local;
    if (!where.empty())
      local = where.front();
    if (!local)
      return fail("the far end you picked is not on any visible part — pick "
                  "the rim the fastener should stop at");
    const glm::dvec3 end = glm::dvec3(on->world * glm::dvec4(*local, 1.0));
    const glm::dvec3 alongAxis = end - centre;
    truncate = glm::dot(alongAxis, -axis);
    const double offLine = glm::length(alongAxis - (-axis) * truncate);
    if (offLine > 1.0)
      return fail("that far end is " + Mm(offLine) +
                  " off this hole's axis — the second pick says where the "
                  "joint ENDS, so it has to be on the same line as the rim "
                  "you started from.");
    if (truncate <= 1e-3)
      return fail("that far end is on the head's side of the rim — it names "
                  "where the fastener stops, which has to be past where it "
                  "starts.");
  }

  // The bundle above measured PLATE THICKNESS. What stops the screw is a
  // different question, and needs the on-axis ray the bundle deliberately does
  // not cast: anything solid ON the axis is either a blind hole's floor or a
  // plate whose hole does not line up, and telling those apart is the
  // difference between an M6x8 and a bolt through solid metal.
  const std::vector<parts::StackSegment> onAxis = parts::TraverseAxis(
      placed, glm::dvec3(centre), glm::dvec3(-axis), 0.0, reach);
  // Where the joint ends, from the same helper `check_fasteners` uses, so the
  // two cannot drift apart
  // (docs/parts/README.md#deriving-a-fastener-from-a-hole) — thread bound
  // included, or the two would disagree about a tapped boss the moment the
  // check re-derived it.
  // The thread a tapped hole records is the full designation, which for an
  // inch screw names its series ("1/4-20 UNC"; the inch tables are UNC).
  const std::string threadName =
      screwProfile->inch ? fit.size + " UNC" : fit.size;
  const double threadEnds = parts::ThreadEndAlong(
      placed, glm::dvec3(centre), glm::dvec3(-axis), threadName);
  const auto range = parts::LengthRange(screwProfile->stem, fit.size, nullptr);
  const parts::JointExtent extent = parts::JointEnd(
      stack, onAxis, truncate, threadEnds, range ? range->second : 0.0);
  fit.blind = extent.blind;
  // The summary is bounded by the JOINT, not by the far-end pick alone: in a
  // blind hole the screw reaches the floor, so listing the block's full
  // thickness beside a grip that stops at the floor made the decomposition
  // disagree with the number next to it ("grip 45: plate 20, base 60").
  const double counted = extent.end;

  std::ostringstream summary;
  summary.precision(4);
  double previousExit = 0.0;
  bool first = true;
  std::string beyond; // what the axis carries on into, past the second pick
  for (const parts::StackSegment& seg : stack) {
    // Past the second pick: named, but not counted. Listing it as part of the
    // joint made the summary's own numbers add up to something other than the
    // grip beside them — found the first time a real casing was bolted, where
    // "grip 65: ... DE rib 30 ..." totalled 95.
    if (seg.enter >= counted - 1e-6) {
      beyond += (beyond.empty() ? "" : ", ") + seg.part;
      continue;
    }
    if (!first && seg.enter - previousExit > 1e-3)
      summary << ", gap " << (seg.enter - previousExit);
    const double within = std::min(seg.exit, counted) - seg.enter;
    summary << (first ? "" : ", ") << seg.part << " " << within;
    if (seg.exit > counted + 1e-6)
      summary << " (of " << seg.thickness() << ")";
    previousExit = std::min(seg.exit, counted);
    first = false;
  }
  // What else is on the axis, and how thick. A washer under the head pushes
  // the head out by its own thickness, so it lengthens the screw — deriving
  // the length and THEN adding hardware is how a joint ends up one washer
  // short, which looks perfectly right in a viewport.
  double underHead = 0.0, underNut = 0.0, nutHeight = 0.0;
  if (request.washerUnderHead) {
    const auto h = CompanionDim(request.washer, parts::Kind::Washer, fit.size,
                                {"h", "h_max"}, &why);
    if (!h)
      return fail(why);
    underHead = *h;
  }
  if (!request.nut.empty()) {
    if (fit.blind)
      return fail("there is no far side to put a nut on — the axis stops "
                  "inside " +
                  stack.back().part +
                  ", which is a blind hole. Tap it and leave the nut off.");
    const auto m = CompanionDim(request.nut, parts::Kind::Nut, fit.size,
                                {"m", "h_max"}, &why);
    if (!m)
      return fail(why);
    nutHeight = *m;
    if (request.washerUnderNut) {
      const auto h = CompanionDim(request.washer, parts::Kind::Washer, fit.size,
                                  {"h", "h_max"}, &why);
      if (!h)
        return fail(why);
      underNut = *h;
    }
  } else if (request.washerUnderNut) {
    return fail("a washer under the nut needs a nut — ask for one (nut: "
                "\"iso4032\"), or drop the washer.");
  }

  std::optional<double> length;
  if (!fit.blind) {
    // Clear all the way: a through joint, and the screw spans the lot — the
    // plates, the washers at both ends, and enough thread to fill the nut.
    // "Enough" is the nut's own height, which is the shortest length at which
    // every one of its threads is engaged; a nut hanging off the last two is
    // the failure this rule exists to prevent.
    // Truncated at the second pick when there is one: everything between the
    // two is still in the stack, so the washers and the nut are still found —
    // only the far END moves in.
    fit.grip = underHead + extent.end + underNut + nutHeight;
    length = parts::SnapLength(request.standard, fit.size, fit.grip, &why);
  } else {
    const double blocked = extent.end;
    // Material ON the axis, right at the rim: this is not a hole at all. It
    // is the end of a SOLID — a boss, a pin, a shaft — whose end cap has a
    // circular edge like any bore does.
    //
    // Found by dogfooding the dock
    // (docs/parts/README.md#deriving-a-fastener-from-a-hole): every circular
    // edge in a 49-part assembly was one of these, and the refusal a person got
    // was about plates and reaching past things, which never once said "that
    // is a solid". A circular edge is not a hole, and on a real model it
    // usually is not.
    if (blocked < 1e-6)
      return fail("that circular edge is the end of a SOLID, not a hole — the "
                  "axis runs straight into " +
                  onAxis.front().part +
                  " from the rim. A boss, a pin and a bore all have a circle "
                  "at the end; pick the rim of one a fastener can pass "
                  "through.");
    // Which plate the obstruction is in. The LAST one means a blind hole —
    // the screw threads into it. An EARLIER one means the axis runs into
    // material it should have passed through, which is a misalignment and a
    // refusal, because the alternative is a bolt drawn through solid metal.
    const parts::StackSegment* blocking = parts::SegmentAt(stack, blocked);
    if (blocking == nullptr)
      return fail("something solid sits on this hole's axis " + Mm(blocked) +
                  " out, clear of every plate the hole passes through — a "
                  "fastener cannot reach past it");

    // Blocked at a part's ENTRY FACE means that part has no hole on this axis
    // at all, whether or not it is the last in the stack. That is a
    // misalignment, and it is worth separating from a blind hole: told "the
    // hole is 0 mm deep" a person goes looking for a drilling depth, when what
    // is wrong is that two holes do not line up.
    // Into the PART, not the body it stops in (parts::PartEnter).
    const double partEnter = parts::PartEnter(stack, *blocking);
    const double into = blocked - partEnter;
    if (into < 1e-3)
      return fail("there is no hole on this axis in " + blocking->part +
                  " — the axis meets its face " + Mm(blocked) +
                  " out and stops. Its hole is not lined up with this one, so "
                  "a fastener here would pass through solid material.");
    // The last part IN THE JOINT, which is not `stack.back()` when a far end
    // was picked. The stack is deliberately untruncated — everything between
    // the two picks is still traversed, so the washers and the nut are still
    // found — but this question is "does the blind hole sit at the END of the
    // joint", and a far end is precisely the caller saying where that is.
    //
    // Reading stack.back() raw refused a perfectly ordinary joint: an
    // air-cooled barrel's head bolts stop in a blind hole 30 mm down, and
    // their axis carries on 158 mm further into a crank web that the bolt
    // does not touch and was told not to (generators/aircooled_engine.py).
    // A far-end pick says where the joint ends — and so does the THREAD the
    // screw engages, for the same reason: what the axis meets past either is
    // not part of this joint. Without the second, a screw into a tapped boss
    // bored right through was refused for not reaching whatever stood behind
    // it, which it is not meant to reach and has a thread instead.
    const parts::StackSegment* jointEnd = &stack.back();
    const double bound = truncate > 0.0 ? truncate : threadEnds;
    if (bound > 0.0)
      for (const parts::StackSegment& seg : stack)
        if (seg.enter < bound - 1e-6)
          jointEnd = &seg;
    if (blocking->partId != jointEnd->partId)
      return fail("the axis runs into " + blocking->part + " " + Mm(into) +
                  " in — its hole does not go all the way through, so a "
                  "fastener cannot reach the parts beyond it." +
                  (truncate > 0.0
                       ? ""
                       : std::string(" If the bolt is not meant to reach "
                                     "them, pick a `far_end` on the part it "
                                     "does stop in.")));

    // A blind hole bounds the length from ABOVE: the screw must not bottom
    // out. Take the longest stocked length that fits, which is also the most
    // thread engaged.
    // A blind hole a screw can bite in is a TAPPED one. A clearance hole of
    // the same depth looks identical and holds nothing — the plan promised
    // this refusal and could not make it until a hole could say which it is.
    //
    // Ask the part the axis STOPS in, which is not the part whose rim was
    // picked once the screw passes through anything on its way. Reading the
    // picked hole's own fit refused the most ordinary joint there is — a
    // screw through two clearance holes into a tapped standoff — because
    // the hole it enters is, quite correctly, a clearance hole.
    const HoleFeature* biteIn = drilled;
    if (blocking->partId != chosen->inst->partId) {
      biteIn = nullptr;
      for (const assembly::FlatInstance& inst : flat) {
        if (inst.part == nullptr || inst.partId != blocking->partId)
          continue;
        for (const auto& feature : inst.part->GetFeatures()) {
          const auto* h = dynamic_cast<const HoleFeature*>(feature.get());
          if (h == nullptr ||
              (h->FitThread() != fit.size && h->FitThread() != threadName))
            continue;
          biteIn = h;
          if (h->fitKind == "tapped")
            break; // a tapped one settles it; a clearance one keeps looking
        }
        if (biteIn != nullptr && biteIn->fitKind == "tapped")
          break;
      }
    }
    if (biteIn != nullptr && !biteIn->FitThread().empty() &&
        biteIn->fitKind != "tapped")
      return fail("the blind hole in " + blocking->part + " is a " +
                  biteIn->fitKind + " CLEARANCE hole for " +
                  biteIn->FitThread() +
                  ", not a tapped one — a machine screw has nothing to bite "
                  "in it. Tap it, or put a nut on the far side.");
    const double engagement = *parts::NominalDiameter(fit.size); // ~1x d
    fit.grip = underHead + blocked;
    if (into < engagement)
      return fail("the hole is only " + Mm(into) + " deep in " +
                  blocking->part + ", which is less than the " +
                  Mm(engagement) + " of thread an " + fit.size +
                  " needs to hold. Drill deeper, or use a smaller size.");
    length = parts::SnapLengthDown(request.standard, fit.size, fit.grip, &why);
    if (length && *length < underHead + partEnter + engagement - 1e-3)
      return fail("no stocked " + fit.size + " length reaches " +
                  blocking->part + " with " + Mm(engagement) +
                  " of thread engagement; the longest fitting screw is " +
                  Mm(*length));
  }
  if (!length)
    return fail(why + " (the stack is " + summary.str() + ")");
  fit.length = *length;

  std::ostringstream head;
  head.precision(4);
  // An inch screw by its inch length, as its designation writes it.
  if (screwProfile->inch)
    head << fit.size << " x " << InchLength(fit.length / 25.4);
  else
    head << fit.size << "x" << fit.length;
  head << " — grip " << fit.grip << ": ";
  if (underHead > 0.0)
    head << "washer " << underHead << ", ";
  head << summary.str();
  if (underNut > 0.0)
    head << ", washer " << underNut;
  if (nutHeight > 0.0)
    head << ", nut " << nutHeight;
  // Naming what the joint deliberately stops short of is the confirmation
  // that the second pick did what you meant by it.
  if (!beyond.empty())
    head << "; the axis carries on into " << beyond;
  fit.summary = head.str();

  // WHERE each piece goes, worked out whether or not anything is placed.
  // Every fastener is built with its bearing face on z = 0 and its body
  // below, so all four of these are the same two questions: where is the
  // face, and which way is "away from the material".
  const glm::dvec3 into = -axis;          // down the hole
  const glm::dquat down = AlignZTo(into); // head end: body points back out
  const glm::dquat up = AlignZTo(axis); // far end: body points out the far side
  const glm::dvec3 exit = centre + into * extent.end;

  // Which occurrence each piece rides on. The head end bears on the part the
  // rim was picked in; the far end on the last part the JOINT reaches.
  //
  // "The joint", not "the axis": with a second pick the two differ, and the
  // difference is the whole reason the second pick exists. Measured on the
  // alternator, where the bolt circle runs on into a cast rib the bolts stop
  // short of — taking the axis's last segment attached the nut to the RIB,
  // which is a part it never touches, so the nut followed the wrong casting
  // and the joint made no mate at all (there is no face on the rib at the
  // flange's back).
  //
  // And the joint is where JointEnd says it ends, not merely the second pick:
  // a joint ended by a gap no screw spans (the pan/tilt head's block screws,
  // whose line runs on 200 mm up into the camera) put its nut on the camera
  // and bolted the cradle to the yoke, and the head could not tilt. A part
  // is in the joint when the joint reaches INTO it, which keeps the part a
  // blind screw ends inside.
  const uint64_t headOn = chosen->inst->rootOccurrenceId;
  const double joinEnds = extent.end;
  const auto inJoint = [&](const parts::StackSegment& seg) {
    return seg.enter < joinEnds - 1e-3;
  };
  uint64_t farOn = headOn;
  double farthest = 0.0;
  for (const parts::StackSegment& seg : stack)
    if (seg.exit > farthest && inJoint(seg)) {
      farthest = seg.exit;
      farOn = seg.occurrence;
    }

  fit.plan.push_back({request.standard, fit.size, fit.length,
                      centre - into * underHead, down, headOn});
  if (underHead > 0.0)
    fit.plan.push_back({request.washer, fit.size, 0.0, centre, down, headOn});
  if (underNut > 0.0)
    fit.plan.push_back({request.washer, fit.size, 0.0, exit, up, farOn});
  if (!request.nut.empty())
    fit.plan.push_back(
        {request.nut, fit.size, 0.0, exit + axis * -underNut, up, farOn});

  if (request.dryRun) {
    fit.ok = true;
    return fit;
  }

  const auto tPhasePlan = std::chrono::steady_clock::now();
  // The whole joint is one undo step: the screw, its washers, its nut and
  // the mates that hold the parts
  // (docs/parts/README.md#placing-is-one-undo-step).
  if (ownStep)
    SnapshotAssembly(state);
  // The commit just walks the plan. It used to recompute the same arithmetic
  // a second time, which is how a preview and a placement come to disagree.
  for (size_t i = 0; i < fit.plan.size(); i++) {
    const PlannedPart& part = fit.plan[i];
    // The drive is the SCREW's — it is first — because a washer has no recess
    // and handing it one is refused by the standard that does not have it.
    std::string loose;
    const uint64_t id =
        PlaceFastener(state, part.standard, part.size, part.length,
                      i == 0 ? request.drive : std::string{}, part.position,
                      part.orientation, &fit.why, part.ridesOn, &loose, false);
    if (id == 0) {
      if (fit.placed.empty() && ownStep) // nothing changed: no undo step
        DropAssemblySnapshot(state);
      return fail(fit.why);
    }
    if (!loose.empty())
      fit.warnings.push_back(std::move(loose));
    fit.placed.push_back(id);
    for (const Occurrence& o : state.assembly->GetOccurrences())
      if (o.id == id)
        fit.parts.push_back(o.name);
  }
  fit.occurrence = fit.placed.front();
  const auto tPhaseParts = std::chrono::steady_clock::now();

  // And the joint itself. Placing the hardware is not the same as holding the
  // parts together: the screw rides its plate, the nut rides the far one, and
  // until this the parts were still free of each other — drag one and the
  // bolt tore in half.
  //
  // Every INTERFACE the joint spans, not just its two ends. Three plates
  // bolted together are two interfaces, and mating only the outer two leaves
  // the middle one floating — the alternator's stator, clamped between two
  // housings and joined to neither, which is the reported bug one layer in.
  // Consecutive pairs are a chain, so this stays a tree the solver can place.
  //
  // Once per bolt AND per interface. Every bolt across an interface gets its
  // own mate, anchored at ITS hole — so deleting one bolt leaves the parts
  // held by the others, which is what a bolt pattern means.
  //
  // This used to stop at the first bolt, because a mate between an
  // already-connected pair closes a loop and A3 reported a loop as
  // over-constrained rather than solving it. A6 closes loops, and a bolt
  // pattern is the redundant-BUT-CONSISTENT case it exists to handle: the
  // extra mates are satisfied, add no constraint, and `solve_assembly` names
  // them in `redundant_mates` instead of erroring
  // (docs/assemblies/solver.md#closing-loops).
  {
    const auto instFor = [&](uint64_t occ) -> const assembly::FlatInstance* {
      for (const assembly::FlatInstance& inst : flat)
        if (inst.rootOccurrenceId == occ && inst.part != nullptr)
          return &inst;
      return nullptr;
    };
    // The parts the joint actually spans, in axis order — hardware excluded
    // (a washer from an earlier bolt down this same hole is not a part being
    // clamped) and everything past a second pick's cut left out, because
    // that is precisely what the second pick said.
    std::vector<const parts::StackSegment*> spanned;
    for (const parts::StackSegment& seg : stack) {
      if (!inJoint(seg))
        continue;
      // the live part: being a fastener is not a configuration's
      if (SoleFastenerOf(PartDocById(state, seg.partId)) != nullptr)
        continue;
      if (!spanned.empty() && spanned.back()->occurrence == seg.occurrence)
        continue;
      spanned.push_back(&seg);
    }
    // ONLY HARDWARE where a pattern mate already locates the two parts by
    // their holes (docs/assemblies/README.md#fasteners-in-a-pattern): an
    // interface whose two leaves a pattern mate joins, with a hole of its
    // patterns on this axis, gets no Bolted mate -- the pattern mate is the
    // joint, and a second mate held where the parts happen to stand would
    // only fight it. The fit names it as `locatedBy`.
    struct Located { // copies: adding a mate below moves the mate list
      uint64_t mate = 0;
      Connector a, b;
    };
    std::vector<Located> located;
    if (std::any_of(state.assembly->GetMates().begin(),
                    state.assembly->GetMates().end(),
                    [](const Mate& m) { return assembly::IsPatternMate(m); })) {
      const std::vector<PlacedPattern> patterns = PlacedPatterns(state);
      const auto sideOf = [&](const Connector& c) -> const PlacedPattern* {
        for (const PlacedPattern& pp : patterns)
          if (pp.occurrence == c.occurrenceId && pp.innerPath == c.innerPath &&
              pp.pattern != nullptr &&
              pp.pattern->GetId() == c.anchor.patternId)
            return &pp;
        return nullptr;
      };
      const auto onAxis = [&](const PlacedPattern& pp) {
        if (std::abs(glm::dot(pp.axis, axis)) < std::cos(glm::radians(1.0)))
          return false;
        for (const PlacedPattern::Hole& h : pp.holes) {
          const glm::dvec3 d = h.world - centre;
          if (glm::length(d - glm::dot(d, axis) * axis) <= radius)
            return true;
        }
        return false;
      };
      for (const Mate& m : state.assembly->GetMates()) {
        if (!assembly::IsPatternMate(m))
          continue;
        const PlacedPattern* pa = sideOf(m.a);
        const PlacedPattern* pb = sideOf(m.b);
        if (pa != nullptr && pb != nullptr && (onAxis(*pa) || onAxis(*pb)))
          located.push_back({m.id, m.a, m.b});
      }
    }
    const auto leafIs = [](const assembly::FlatInstance& f,
                           const Connector& c) {
      return f.rootOccurrenceId == c.occurrenceId && f.innerIds == c.innerPath;
    };
    for (size_t i = 0; i + 1 < spanned.size(); i++) {
      const parts::StackSegment& nearSeg = *spanned[i];
      const parts::StackSegment& next = *spanned[i + 1];
      if (nearSeg.occurrence == next.occurrence)
        continue; // the same part twice down the axis is not an interface
      const assembly::FlatInstance* a = instFor(nearSeg.occurrence);
      const assembly::FlatInstance* b = instFor(next.occurrence);
      if (a == nullptr || b == nullptr)
        continue;
      const auto by =
          std::find_if(located.begin(), located.end(), [&](const Located& l) {
            return (leafIs(*a, l.a) && leafIs(*b, l.b)) ||
                   (leafIs(*a, l.b) && leafIs(*b, l.a));
          });
      if (by != located.end()) {
        if (fit.locatedBy == 0)
          fit.locatedBy = by->mate;
        continue;
      }
      if (const uint64_t id = JoinAcrossInterface(state, *a, nearSeg.exit, *b,
                                                  next.enter, centre, axis))
        fit.mates.push_back(id);
    }
  }

  fit.ok = true;
  {
    const auto ms = [](auto a, auto b) {
      return std::chrono::duration<double, std::milli>(b - a).count();
    };
    const auto now = std::chrono::steady_clock::now();
    // Kept, at DEBUG: the next "why is fitting slow" is READ rather than
    // re-profiled, which is how SyncAssemblyRenderers earns its phase line.
    // Derive is the axis traversal and the rim search; place is the hardware;
    // mates are the joint
    // (docs/parts/README.md#fitting-a-fastener-what-the-axis-crosses).
    LOG_DEBUG("fit_fastener phases: flatten {:.1f} ms, derive {:.1f}, place "
              "{:.1f}, mates {:.1f} (total {:.1f})",
              ms(tPhase0, tPhaseFlat), ms(tPhaseFlat, tPhasePlan),
              ms(tPhasePlan, tPhaseParts), ms(tPhaseParts, now),
              ms(tPhase0, now));
  }
  return fit;
}
} // namespace

FastenerFit FitFastenerToHole(AppState& state, const RimPick& rim,
                              const FastenerRequest& request) {
  return FitOne(state, rim, request, /*ownStep=*/true);
}

// ---- Fasteners in a pattern -------------------------------------------------
// (docs/assemblies/README.md#fasteners-in-a-pattern)

std::vector<ScrewLine> PlacedScrewLines(AppState& state) {
  std::vector<ScrewLine> out;
  if (!state.assembly)
    return out;
  for (const assembly::FlatInstance& leaf : FlattenActiveAssembly(state)) {
    const FastenerFeature* f = SoleFastenerOf(leaf.part);
    if (f == nullptr || !leaf.visible)
      continue;
    const parts::Profile* profile = parts::ProfileFor(f->standard);
    if (profile != nullptr && profile->kind != parts::Kind::Screw)
      continue;
    const std::optional<double> d = parts::NominalDiameter(f->size);
    ScrewLine line;
    line.occurrence = leaf.rootOccurrenceId;
    line.name = leaf.path;
    line.origin = glm::dvec3(leaf.world[3]);
    line.axis = glm::normalize(glm::dvec3(leaf.world[2]));
    line.radius = d ? *d * 0.5 : 0.5;
    line.length = f->length;
    out.push_back(std::move(line));
  }
  return out;
}

const ScrewLine* ScrewThrough(const std::vector<ScrewLine>& lines,
                              const glm::dvec3& at, const glm::dvec3& axis) {
  for (const ScrewLine& s : lines) {
    if (std::abs(glm::dot(s.axis, axis)) < std::cos(glm::radians(1.0)))
      continue;
    const glm::dvec3 d = at - s.origin;
    const double along = glm::dot(d, s.axis);
    if (s.length > 0.0 && (along < -1.0 || along > s.length + 1.0))
      continue;
    if (glm::length(d - along * s.axis) <= s.radius)
      return &s;
  }
  return nullptr;
}

namespace {
// The Holes standing on `pattern` in `part` that regenerated.
std::vector<const HoleFeature*> HolesOn(const Document& part,
                                        const HolePatternFeature& pattern) {
  std::vector<const HoleFeature*> out;
  for (const auto& f : part.GetFeatures())
    if (const auto* h = dynamic_cast<const HoleFeature*>(f.get());
        h != nullptr && h->patternId == pattern.GetId() && !h->IsSuppressed())
      out.push_back(h);
  return out;
}
} // namespace

std::optional<ElementRef> RimOfPatternHole(const Document& part,
                                           const HolePatternFeature& pattern,
                                           uint32_t holeId, std::string* why) {
  const auto refuse = [&](std::string w) -> std::optional<ElementRef> {
    if (why != nullptr)
      *why = std::move(w);
    return std::nullopt;
  };
  std::set<uint64_t> holes;
  for (const HoleFeature* h : HolesOn(part, pattern))
    holes.insert(h->GetId());
  if (holes.empty())
    return refuse("'" + pattern.GetName() +
                  "' has no Hole: the part is not drilled. Add a Hole on the "
                  "pattern (Hole {pattern: " +
                  std::to_string(pattern.GetId()) + "})");
  // Lowest along the joint frame's Z: the joint frame stands on the face
  // the parts meet at, its Z out of the part, so the mouth farthest down it
  // is the one on the far side, where the head goes.
  const glm::dmat4 toJoint = glm::inverse(pattern.JointFrame());
  std::optional<ElementRef> best;
  double lowest = 0.0;
  std::vector<CADShape::FaceSnap> snaps;
  for (const Body& body : part.GetBodies()) {
    if (body.reference)
      continue;
    for (const auto& [faceIndex, name] : body.elementMap.names) {
      const topo::ElementOrigin o = topo::DecodeElementName(name);
      if (!o.ok || !holes.contains(o.madeBy) || o.entity != holeId ||
          (o.role != topo::ElementRole::Bore &&
           o.role != topo::ElementRole::Countersink))
        continue;
      snaps.clear();
      body.shape.FaceSnapPoints(faceIndex, snaps);
      for (const CADShape::FaceSnap& sp : snaps) {
        if (!sp.circleCenter)
          continue;
        const std::string* edge = body.elementMap.EdgeNameOf(sp.edgeIndex);
        if (edge == nullptr)
          continue;
        const double z = (toJoint * glm::dvec4(sp.point, 1.0)).z;
        if (best && z >= lowest - 1e-6)
          continue;
        best = ElementRef{body.createdBy, *edge};
        lowest = z;
      }
    }
  }
  if (!best)
    return refuse("hole " + std::to_string(holeId) + " of '" +
                  pattern.GetName() +
                  "' has no rim: the Holes on the pattern cut nothing there "
                  "(its centre meets no material, or a later feature took "
                  "the bore away)");
  return best;
}

std::optional<PatternPick> PatternOfRim(AppState& state, const RimPick& rim) {
  if (!state.assembly || !rim.element.IsSet())
    return std::nullopt;
  for (const assembly::FlatInstance& leaf : FlattenActiveAssembly(state)) {
    if (leaf.part == nullptr ||
        (rim.occurrence != 0 && leaf.rootOccurrenceId != rim.occurrence) ||
        (!rim.innerPath.empty() && leaf.innerIds != rim.innerPath))
      continue;
    const std::optional<Measure::RimCircle> circle =
        Measure::RimCircleOf(leaf.part->GetBodies(), rim.element);
    if (!circle)
      continue;
    const glm::dvec3 c(circle->centre);
    const glm::dvec3 ax = glm::normalize(glm::dvec3(circle->axis));
    for (const auto& f : leaf.part->GetFeatures()) {
      const auto* hp = dynamic_cast<const HolePatternFeature*>(f.get());
      if (hp == nullptr || hp->IsSuppressed() || !hp->GetError().empty() ||
          HolesOn(*leaf.part, *hp).empty())
        continue;
      const glm::dvec3 jz = glm::normalize(assembly::HandedPoint(
          glm::dvec3(hp->JointFrame()[2]), leaf.mirrored));
      if (std::abs(glm::dot(jz, ax)) < std::cos(glm::radians(1.0)))
        continue;
      for (const PatternHole& h : hp->Holes()) {
        const glm::dvec3 d =
            assembly::HandedPoint(h.position, leaf.mirrored) - c;
        if (glm::length(d - glm::dot(d, ax) * ax) < 1e-3)
          return PatternPick{leaf.rootOccurrenceId, leaf.innerIds, hp->GetId()};
      }
    }
  }
  return std::nullopt;
}

PatternFastenerFit FitFastenersToPattern(AppState& state,
                                         const PatternPick& pick,
                                         const FastenerRequest& request) {
  PatternFastenerFit out;
  const auto fail = [&](std::string why) -> PatternFastenerFit {
    out.ok = false;
    out.why = std::move(why);
    out.fits.clear();
    out.holes.clear();
    return out;
  };
  if (state.assembly == nullptr)
    return fail("a fastener goes in an ASSEMBLY — switch to the assembly tab "
                "and name the pattern there");
  if (request.farEnd.element.IsSet())
    return fail("a far end says where ONE hole's joint ends, on its axis, "
                "and a pattern's holes stand on as many axes: fill the "
                "pattern without one, or fit that hole from its rim");
  const Occurrence* occ = state.assembly->FindById(pick.occurrence);
  if (occ == nullptr)
    return fail("occurrence " + std::to_string(pick.occurrence) +
                " is not in this assembly");
  const std::vector<assembly::FlatInstance> flat = FlattenActiveAssembly(state);
  const assembly::FlatInstance* leaf = nullptr;
  int under = 0;
  for (const assembly::FlatInstance& f : flat)
    if (f.rootOccurrenceId == pick.occurrence) {
      under++;
      if (f.innerIds == pick.innerPath)
        leaf = &f;
    }
  if (leaf == nullptr)
    return fail(pick.innerPath.empty() && under > 1
                    ? "'" + occ->name +
                          "' places a sub-assembly: name the part the "
                          "pattern is on with inner_path"
                    : "inner_path names no part placed under '" + occ->name +
                          "'");
  if (leaf->part == nullptr)
    return fail("'" + leaf->path + "' has no part loaded");
  const auto* hp = dynamic_cast<const HolePatternFeature*>(
      leaf->part->FindFeatureById(pick.featureId));
  if (hp == nullptr) {
    std::string names;
    for (const auto& f : leaf->part->GetFeatures())
      if (dynamic_cast<const HolePatternFeature*>(f.get()) != nullptr)
        names += (names.empty() ? "" : ", ") + f->GetName() + " (" +
                 std::to_string(f->GetId()) + ")";
    return fail("feature " + std::to_string(pick.featureId) +
                " is no hole pattern of '" + leaf->path + "'" +
                (names.empty() ? std::string(", which has none")
                               : " -- its patterns: " + names));
  }
  out.label = leaf->path + "/" + hp->GetName();
  if (hp->IsSuppressed())
    return fail("'" + out.label + "' is suppressed");
  if (!hp->GetError().empty())
    return fail("'" + out.label + "' did not regenerate: " + hp->GetError());
  if (HolesOn(*leaf->part, *hp).empty())
    return fail("'" + out.label +
                "' has no Hole: the part is not drilled. Add a Hole on the "
                "pattern (Hole {pattern: " +
                std::to_string(hp->GetId()) + "}) in its part first");

  FastenerRequest req = request;
  req.dryRun = true;
  if (!hp->thread.empty()) {
    if (!req.size.empty() && req.size != hp->thread)
      return fail("'" + out.label + "' is a joint for " + hp->thread +
                  ", not " + req.size +
                  ": the size is the pattern's thread, so leave `size` out");
    req.size = hp->thread;
  }

  // A hole a placed screw already runs through.
  const std::vector<ScrewLine> screws = PlacedScrewLines(state);
  for (const PlacedPattern& pp : PlacedPatterns(state, {pick.occurrence})) {
    if (pp.innerPath != pick.innerPath || pp.pattern == nullptr ||
        pp.pattern->GetId() != pick.featureId)
      continue;
    for (const PlacedPattern::Hole& h : pp.holes)
      if (const ScrewLine* s = ScrewThrough(screws, h.world, pp.axis))
        return fail("hole " + std::to_string(h.id) + " of '" + out.label +
                    "' already has a fastener (" + s->name +
                    "): fill the others from their rims, or delete it "
                    "first");
  }

  // The parts the joint clamps are the ones the pattern mates join: from
  // this pattern, the pattern mated to it, the one mated to THAT (a spacer
  // between panel and tab), in order. A nutted joint ends at the far face of
  // the last of them, as a far-end pick would say: read off the axis alone,
  // a tab screw whose line carries on into a panel 28 mm further down read
  // as a blind hole, and its nut was refused.
  std::vector<PlacedPattern> chain;
  if (!request.nut.empty()) {
    const std::vector<PlacedPattern> placed = PlacedPatterns(state);
    uint64_t curOcc = pick.occurrence, curPat = pick.featureId;
    std::vector<uint64_t> curInner = pick.innerPath;
    std::set<uint64_t> usedMates;
    for (bool grew = true; grew;) {
      grew = false;
      for (const Mate& m : state.assembly->GetMates()) {
        if (!assembly::IsPatternMate(m) || usedMates.contains(m.id))
          continue;
        const auto on = [&](const Connector& c) {
          return c.occurrenceId == curOcc && c.innerPath == curInner &&
                 c.anchor.patternId == curPat;
        };
        const Connector* other = on(m.a) ? &m.b : on(m.b) ? &m.a : nullptr;
        if (other == nullptr)
          continue;
        usedMates.insert(m.id);
        for (const PlacedPattern& pp : placed)
          if (pp.occurrence == other->occurrenceId &&
              pp.innerPath == other->innerPath && pp.pattern != nullptr &&
              pp.pattern->GetId() == other->anchor.patternId)
            chain.push_back(pp);
        curOcc = other->occurrenceId;
        curInner = other->innerPath;
        curPat = other->anchor.patternId;
        grew = true;
        break;
      }
    }
  }
  const assembly::PartResolver partById = PartResolverFor(state);
  const auto unmirroredDoc = [&](const assembly::FlatInstance& f) {
    if (f.mirrored && partById)
      if (const Document* d = partById(f.partId, f.configurationId))
        return d;
    return f.part;
  };
  glm::dmat4 leafWorld(1.0);
  for (const assembly::FlatInstance& f : flat)
    if (&f == leaf)
      leafWorld = f.world;
  // The far end of hole `h`'s joint: the rim of the last chained pattern's
  // hole on its axis, on the side away from that pattern's joint frame.
  // RimOfPatternHole compares body geometry against the unmirrored JointFrame,
  // while `leaf->part` on a mirrored leaf carries MirroredBody geometry, so
  // resolve the unmirrored document for rim selection.
  const auto farEndOf = [&](const PatternHole& h) -> std::optional<RimPick> {
    const glm::dvec3 at = glm::dvec3(
        leafWorld *
        glm::dvec4(assembly::HandedPoint(h.position, leaf->mirrored), 1.0));
    const glm::dvec3 ax = glm::normalize(glm::dvec3(
        leafWorld *
        glm::dvec4(assembly::HandedPoint(glm::dvec3(hp->JointFrame()[2]),
                                         leaf->mirrored),
                   0.0)));
    for (auto it = chain.rbegin(); it != chain.rend(); ++it) {
      for (const PlacedPattern::Hole& ph : it->holes) {
        const glm::dvec3 d = ph.world - at;
        if (glm::length(d - glm::dot(d, ax) * ax) > 0.1)
          continue;
        const assembly::FlatInstance* pl = nullptr;
        for (const assembly::FlatInstance& f : flat)
          if (f.rootOccurrenceId == it->occurrence &&
              f.innerIds == it->innerPath)
            pl = &f;
        if (pl == nullptr || pl->part == nullptr)
          break;
        std::string ignored;
        if (const std::optional<ElementRef> r = RimOfPatternHole(
                *unmirroredDoc(*pl), *it->pattern, ph.id, &ignored))
          return RimPick{it->occurrence, *r, it->innerPath};
        break;
      }
    }
    return std::nullopt;
  };

  // Every hole derived dry before anything is placed: one refusal refuses
  // them all.
  std::vector<RimPick> rims;
  std::vector<FastenerRequest> reqs;
  const Document* leafDoc = unmirroredDoc(*leaf);
  for (const PatternHole& h : hp->Holes()) {
    std::string why;
    const std::optional<ElementRef> rim =
        RimOfPatternHole(*leafDoc, *hp, h.id, &why);
    if (!rim)
      return fail("hole " + std::to_string(h.id) + " of '" + out.label +
                  "': " + why);
    RimPick rp{pick.occurrence, *rim, leaf->innerIds};
    FastenerRequest hreq = req;
    FastenerFit f;
    if (const std::optional<RimPick> farRim = farEndOf(h)) {
      hreq.farEnd = *farRim;
      f = FitOne(state, rp, hreq, /*ownStep=*/false);
      if (!f.ok)
        hreq = req;
    }
    if (!hreq.farEnd.element.IsSet())
      f = FitOne(state, rp, hreq, /*ownStep=*/false);
    if (!f.ok)
      return fail("hole " + std::to_string(h.id) + " of '" + out.label +
                  "': " + f.why);
    out.holes.push_back(h.id);
    out.fits.push_back(std::move(f));
    rims.push_back(std::move(rp));
    reqs.push_back(std::move(hreq));
  }
  const auto isPick = [&](const Connector& c) {
    return c.occurrenceId == pick.occurrence && c.innerPath == pick.innerPath &&
           c.anchor.patternId == pick.featureId;
  };
  for (const Mate& m : state.assembly->GetMates())
    if (assembly::IsPatternMate(m) && (isPick(m.a) || isPick(m.b))) {
      out.locatedBy = m.id;
      break;
    }
  if (request.dryRun) {
    out.ok = true;
    return out;
  }

  // Placed as ONE undo step: every hole's hardware and whatever mates the
  // interfaces no pattern mate covers take.
  SnapshotAssembly(state);
  std::vector<FastenerFit> done;
  for (size_t k = 0; k < rims.size(); k++) {
    reqs[k].dryRun = false;
    FastenerFit f = FitOne(state, rims[k], reqs[k], /*ownStep=*/false);
    if (!f.ok) {
      // The dry run derived this hole; a refusal now is a fault, and the
      // joints already placed go back with the step.
      if (done.empty() && f.placed.empty())
        DropAssemblySnapshot(state);
      else
        (void)UndoAssembly(state);
      return fail("hole " + std::to_string(out.holes[k]) + " of '" + out.label +
                  "': " + f.why + " (nothing was placed)");
    }
    if (out.locatedBy == 0)
      out.locatedBy = f.locatedBy;
    done.push_back(std::move(f));
  }
  out.fits = std::move(done);
  out.ok = true;
  return out;
}

} // namespace ui
