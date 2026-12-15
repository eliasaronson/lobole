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
#include "core/DatumFrame.h"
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
#include "core/features/BearingFeature.h"
#include "core/features/BooleanFeature.h"
#include "core/features/DatumAxisFeature.h"
#include "core/features/DatumPlaneFeature.h"
#include "core/features/ExtrudeFeature.h"
#include "core/features/FastenerFeature.h"
#include "core/features/FilletFeature.h"
#include "core/features/FrameFeature.h"
#include "core/features/HoleFeature.h"
#include "core/features/HolePatternFeature.h"
#include "core/features/HoseClampFeature.h"
#include "core/features/RetainingRingFeature.h"
#include "core/features/SphericalFeatures.h"
#include "core/io/Autosaver.h"
#include "core/io/GitVault.h"
#include "core/io/ImportAssembly.h"
#include "core/io/ReadContext.h"
#include "core/io/Serialization.h"
#include "core/parts/AxisStack.h"
#include "core/parts/BoltJoint.h"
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
#include "ui/DerivedActions.h"
#include "ui/DragMath.h"
#include "ui/JointTool.h"
#include "ui/PatternMateActions.h" // PlacedPatterns

#include "core/features/DerivedFeature.h"
#include "core/features/PatternFeature.h"
#include "core/features/RevolveFeature.h"
#include "core/features/SketchFeature.h"
#include "core/sketch/SketchProfile.h"
#include "ui/PreviewFeature.h"
#include "ui/SketchInteraction.h" // SketchUVToScreen
#include <functional>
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
                       uint64_t ridesOn, std::string* warning, bool snapshot,
                       const std::string& propertyClass) {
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
  probe.propertyClass = propertyClass;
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
                     uint64_t ridesOn, std::string* warning,
                     const std::string& propertyClass) {
  return PlaceFastener(state, standard, size, length, drive, position,
                       orientation, error, ridesOn, warning, true,
                       propertyClass);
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
// Shared validation for rim, through, and along paths: checks active assembly,
// screw standard, and series compatibility of nut/washers.
bool ValidateFastenerRequest(AppState& state, const FastenerRequest& request,
                             const parts::Profile*& screwProfile,
                             std::string& why) {
  if (state.assembly == nullptr) {
    why = "a fastener goes in an ASSEMBLY — switch to the assembly tab "
          "and pick the rim of the hole it passes through";
    return false;
  }
  screwProfile = parts::ProfileFor(request.standard);
  if (screwProfile == nullptr) {
    why = "\"" + request.standard +
          "\" is not a standard this build makes — it makes " +
          parts::KnownStandards();
    return false;
  }
  if (screwProfile->kind != parts::Kind::Screw) {
    why = screwProfile->designation + " is a " + screwProfile->what +
          ", which does not pass through a hole — ask for a screw and "
          "put this on it with `nut` or `washer`";
    return false;
  }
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
  if (!request.nut.empty()) {
    if (why = sameSeries(request.nut, "nut"); !why.empty())
      return false;
  }
  if (request.washerUnderHead || request.washerUnderNut) {
    if (why = sameSeries(request.washer, "washer"); !why.empty())
      return false;
  }
  return true;
}

bool ResolveFarEnd(const std::vector<assembly::FlatInstance>& flat,
                   const RimPick& farEnd, const glm::dvec3& centre,
                   const glm::dvec3& into, double& truncate, std::string& why) {
  truncate = 0.0;
  if (!farEnd.element.IsSet())
    return true;
  std::vector<const assembly::FlatInstance*> carry;
  std::vector<glm::dvec3> where;
  for (const assembly::FlatInstance& inst : flat) {
    if (inst.part == nullptr || !inst.visible)
      continue;
    if (farEnd.occurrence != 0 && inst.rootOccurrenceId != farEnd.occurrence)
      continue;
    if (!farEnd.innerPath.empty() && inst.innerIds != farEnd.innerPath)
      continue;
    if (const std::optional<glm::dvec3> c =
            Measure::CentreOf(inst.part->GetBodies(), farEnd.element)) {
      carry.push_back(&inst);
      where.push_back(*c);
    }
  }
  if (carry.size() > 1) {
    std::string names;
    for (const assembly::FlatInstance* inst : carry)
      names += (names.empty() ? "" : ", ") + inst->path + " (occurrence " +
               std::to_string(inst->rootOccurrenceId) + ")";
    why = "that far end is on " + std::to_string(carry.size()) +
          " placements — " + names +
          ". Say which occurrence you mean: the second pick takes one "
          "the same way the rim does.";
    return false;
  }
  if (where.empty()) {
    why = "the far end you picked is not on any visible part — pick "
          "the rim the fastener should stop at";
    return false;
  }
  const glm::dvec3 end =
      glm::dvec3(carry.front()->world * glm::dvec4(where.front(), 1.0));
  const glm::dvec3 alongAxis = end - centre;
  truncate = glm::dot(alongAxis, into);
  const double offLine = glm::length(alongAxis - into * truncate);
  if (offLine > 1.0) {
    why = "that far end is " + Mm(offLine) +
          " off this hole's axis — the second pick says where the "
          "joint ENDS, so it has to be on the same line as the rim "
          "you started from.";
    return false;
  }
  if (truncate <= 1e-3) {
    why = "that far end is on the head's side of the rim — it names "
          "where the fastener stops, which has to be past where it "
          "starts.";
    return false;
  }
  return true;
}

// testing::FailFastenerPlacementAfter's count: pieces still to place before
// one is refused (-1: none is).
int g_failPlacementAfter = -1;

// Takes the assembly back to its last snapshot and forgets the step: a
// placement that failed half way leaves neither its parts nor a redo.
void UndoAssemblyStepUnrecorded(AppState& state) {
  auto& h = state.assemblyHistory;
  const size_t redo = h.redo.size();
  if (!UndoAssembly(state))
    return;
  if (h.redo.size() > redo) {
    h.redo.pop_back();
    h.redoStamps.pop_back();
  }
}

bool CommitFastenerJoint(AppState& state,
                         const std::vector<assembly::FlatInstance>& flat,
                         const FastenerRequest& request,
                         const glm::dvec3& centre, const glm::dvec3& axis,
                         double radius,
                         const std::vector<parts::StackSegment>& stack,
                         double joinEnds, bool ownStep, FastenerFit& fit) {
  if (ownStep)
    SnapshotAssembly(state);
  for (size_t i = 0; i < fit.plan.size(); i++) {
    const PlannedPart& part = fit.plan[i];
    std::string loose;
    uint64_t id = 0;
    if (g_failPlacementAfter == 0) {
      g_failPlacementAfter = -1;
      fit.why = "placing " + part.standard + " " + part.size +
                " failed (testing::FailFastenerPlacementAfter)";
    } else {
      if (g_failPlacementAfter > 0)
        --g_failPlacementAfter;
      id = PlaceFastener(state, part.standard, part.size, part.length,
                         i == 0 ? request.drive : std::string{}, part.position,
                         part.orientation, &fit.why, part.ridesOn, &loose,
                         false, i == 0 ? request.propertyClass : std::string{});
    }
    if (id == 0) {
      // Nothing of a refused joint stays: the screw placed before its nut
      // failed goes too, and so does the step.
      // (Without its own step the caller's step takes it back: it reads
      // `placed` to know there is something to take.)
      if (ownStep) {
        if (!fit.placed.empty())
          UndoAssemblyStepUnrecorded(state);
        else
          DropAssemblySnapshot(state);
        fit.placed.clear();
        fit.parts.clear();
      }
      fit.ok = false;
      return false;
    }
    if (!loose.empty())
      fit.warnings.push_back(std::move(loose));
    fit.placed.push_back(id);
    for (const Occurrence& o : state.assembly->GetOccurrences())
      if (o.id == id)
        fit.parts.push_back(o.name);
  }
  fit.occurrence = fit.placed.front();

  const auto inJoint = [&](const parts::StackSegment& seg) {
    return seg.enter < joinEnds - 1e-3;
  };
  // The leaf a segment is in, by its whole path: a sub-assembly may place
  // one part twice, and the root and the part alone name either.
  const auto instFor =
      [&](const parts::StackSegment& seg) -> const assembly::FlatInstance* {
    for (const assembly::FlatInstance& inst : flat)
      if (inst.rootOccurrenceId == seg.occurrence &&
          inst.partId == seg.partId && inst.innerIds == seg.innerIds &&
          inst.part != nullptr)
        return &inst;
    return nullptr;
  };
  std::vector<const parts::StackSegment*> spanned;
  for (const parts::StackSegment& seg : stack) {
    if (!inJoint(seg))
      continue;
    const assembly::FlatInstance* si = instFor(seg);
    if (si != nullptr && SoleFastenerOf(si->part) != nullptr)
      continue;
    if (!spanned.empty() && spanned.back()->occurrence == seg.occurrence &&
        spanned.back()->partId == seg.partId &&
        spanned.back()->innerIds == seg.innerIds)
      continue;
    spanned.push_back(&seg);
  }
  struct Located {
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
            pp.pattern != nullptr && pp.pattern->GetId() == c.anchor.patternId)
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
  const auto leafIs = [](const assembly::FlatInstance& f, const Connector& c) {
    return f.rootOccurrenceId == c.occurrenceId && f.innerIds == c.innerPath;
  };
  for (size_t i = 0; i + 1 < spanned.size(); i++) {
    const parts::StackSegment& nearSeg = *spanned[i];
    const parts::StackSegment& next = *spanned[i + 1];
    if (nearSeg.occurrence == next.occurrence &&
        nearSeg.partId == next.partId && nearSeg.innerIds == next.innerIds)
      continue;
    const assembly::FlatInstance* a = instFor(nearSeg);
    const assembly::FlatInstance* b = instFor(next);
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
  fit.ok = true;
  return true;
}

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
  const parts::Profile* screwProfile = nullptr;
  if (std::string why;
      !ValidateFastenerRequest(state, request, screwProfile, why))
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
      pb.innerIds = inst.innerIds;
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
  if (std::string farWhy;
      !ResolveFarEnd(flat, request.farEnd, centre, -axis, truncate, farWhy))
    return fail(farWhy);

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
    // ...and past a lock nut, the thread its locking element holds on
    // (docs/parts/README.md#thread-past-a-lock-nut).
    length = parts::SnapLength(
        request.standard, fit.size,
        fit.grip + parts::ThreadPastNut(request.nut, fit.size), &why);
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

  // The class at the derived size, before anything is placed: a dry run
  // hears the refusal a placement would give.
  if (!request.propertyClass.empty()) {
    std::string why;
    if (!parts::ClassFor(request.propertyClass, fit.size, &why)) {
      fit.why = why;
      return fit;
    }
  }

  if (request.dryRun) {
    fit.ok = true;
    return fit;
  }

  const auto tPhasePlan = std::chrono::steady_clock::now();
  if (!CommitFastenerJoint(state, flat, request, centre, axis, radius, stack,
                           joinEnds, ownStep, fit))
    return fit;
  const auto tPhaseParts = std::chrono::steady_clock::now();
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
        UndoAssemblyStepUnrecorded(state);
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

namespace {

CommandStack* CommandsOfPart(AppState& state, Document& part) {
  if (state.document.get() == &part)
    return state.commands.get();
  for (PartSlot& slot : state.parts)
    if (slot.doc.get() == &part) {
      if (!slot.commands)
        slot.commands = std::make_unique<CommandStack>();
      return slot.commands.get();
    }
  return nullptr;
}

struct BatchFeature {
  std::unique_ptr<Feature> feature;
  std::function<void(Feature&)> prepare;
};

class PreparedAddFeatureCommand : public Command {
public:
  PreparedAddFeatureCommand(std::unique_ptr<Feature> feature,
                            std::function<void(Feature&)> prepare)
      : m_feature(std::move(feature)), m_prepare(std::move(prepare)) {}

  std::string Description() const override { return m_desc; }

  bool Execute(Document& doc) override {
    if (!m_prepared && m_prepare) {
      m_prepare(*m_feature);
      m_prepared = true;
    }
    m_desc = "Add " + m_feature->TypeName();
    m_index = doc.FeatureCount();
    doc.AddFeature(std::move(m_feature));
    return true;
  }

  void Undo(Document& doc) override { m_feature = doc.RemoveFeature(m_index); }

  void ShiftFeatureIndices(size_t at, int delta) override {
    ShiftIndex(m_index, at, delta);
  }

private:
  std::unique_ptr<Feature> m_feature;
  std::function<void(Feature&)> m_prepare;
  bool m_prepared = false;
  std::string m_desc;
  size_t m_index = 0;
};

bool ExecuteFeatureBatch(AppState& state, Document& doc,
                         std::vector<BatchFeature> features,
                         const std::string& label, std::string& why) {
  CommandStack* cmds = CommandsOfPart(state, doc);
  if (cmds == nullptr) {
    why = "that part has no undo history";
    return false;
  }
  const size_t beforeCount = doc.FeatureCount();
  std::vector<std::unique_ptr<Command>> steps;
  steps.reserve(features.size());
  for (auto& item : features)
    steps.push_back(std::make_unique<PreparedAddFeatureCommand>(
        std::move(item.feature), std::move(item.prepare)));
  auto composite = std::make_unique<CompositeCommand>(std::move(steps), label);
  if (!cmds->Execute(std::move(composite), doc)) {
    why = "could not add features to part";
    return false;
  }
  if (!doc.Regenerate()) {
    // Roll back on regen error.
    (void)cmds->Undo(doc);
    why = "hole regeneration failed";
    return false;
  }
  for (size_t i = beforeCount; i < doc.FeatureCount(); i++) {
    const Feature* f = doc.GetFeature(i);
    if (f != nullptr && !f->GetError().empty()) {
      why = f->GetError();
      (void)cmds->Undo(doc);
      return false;
    }
  }
  return true;
}

// Everything one fit_fastener call changes -- holes on each part's own
// stack, placements on the assembly's -- held as ONE edit
// (docs/parts/README.md#placing-is-one-undo-step). Abandon() takes all of it
// back and puts every redo stack as it was, so a refused or failed call
// changes nothing; Commit() leaves one assembly step whose undo and redo take
// the holes with it (AssemblyHistory::partSteps).
class FastenerEdit {
public:
  explicit FastenerEdit(AppState& state)
      : m_state(state), m_asmUndo(state.assemblyHistory.undo.size()),
        m_asmRedo(state.assemblyHistory.redo),
        m_asmRedoStamps(state.assemblyHistory.redoStamps) {}
  FastenerEdit(const FastenerEdit&) = delete;
  FastenerEdit& operator=(const FastenerEdit&) = delete;

  // Before the first command on `doc`: where its stack stands.
  void Touch(Document& doc) {
    for (const Part& p : m_parts)
      if (p.doc == &doc)
        return;
    CommandStack* cs = CommandsOfPart(m_state, doc);
    if (cs == nullptr)
      return;
    uint64_t slotId = 0;
    for (size_t i = 0; i < m_state.parts.size(); i++)
      if (m_state.parts[i].doc.get() == &doc ||
          (static_cast<int>(i) == m_state.activePart &&
           m_state.document.get() == &doc))
        slotId = m_state.parts[i].id;
    m_parts.push_back({slotId, &doc, cs, cs->UndoDepth(), cs->MarkRedo()});
  }

  void Abandon() {
    auto& h = m_state.assemblyHistory;
    while (h.undo.size() > m_asmUndo && UndoAssembly(m_state)) {
    }
    h.redo = m_asmRedo;
    h.redoStamps = m_asmRedoStamps;
    bool any = false;
    for (auto it = m_parts.rbegin(); it != m_parts.rend(); ++it) {
      if (it->cs->RollbackSince(it->depth, *it->doc) > 0) {
        it->doc->Regenerate();
        any = true;
      }
      if (it->cs->UndoDepth() == it->depth)
        (void)it->cs->RestoreRedo(it->redo);
    }
    if (any)
      RefreshLinks(m_state, /*notice=*/false, /*follow=*/true);
    m_parts.clear();
  }

  void Commit(const std::string& label) {
    auto& h = m_state.assemblyHistory;
    std::vector<std::pair<uint64_t, uint64_t>> steps;
    // The assembly's steps since the mark become one: the state before the
    // first, stamped as the last, carrying every part edit linked to any.
    if (h.undo.size() > m_asmUndo) {
      for (size_t i = m_asmUndo; i < h.undoStamps.size(); i++)
        if (auto it = h.partSteps.find(h.undoStamps[i]);
            it != h.partSteps.end()) {
          steps.insert(steps.end(), it->second.begin(), it->second.end());
          h.partSteps.erase(it);
        }
      const uint64_t last = h.undoStamps.back();
      h.undo.resize(m_asmUndo + 1);
      h.undoStamps.resize(m_asmUndo + 1);
      h.undoStamps.back() = last;
    }
    for (const Part& p : m_parts) {
      if (p.cs->UndoDepth() <= p.depth)
        continue;
      p.cs->CoalesceSince(p.depth, label);
      steps.emplace_back(p.slotId, p.cs->TopUndoStamp());
    }
    if (h.undo.size() > m_asmUndo && !steps.empty())
      h.partSteps[h.undoStamps.back()] = std::move(steps);
    m_parts.clear();
  }

private:
  struct Part {
    uint64_t slotId;
    Document* doc;
    CommandStack* cs;
    size_t depth;
    CommandStack::RedoMark redo;
  };
  AppState& m_state;
  size_t m_asmUndo;
  std::vector<AssemblyDocument> m_asmRedo;
  std::vector<uint64_t> m_asmRedoStamps;
  std::vector<Part> m_parts;
};

std::string NonDrillableReason(const Document* doc,
                               const std::string& displayName) {
  if (doc == nullptr)
    return displayName + " has no loaded part";
  if (SoleFastenerOf(doc) != nullptr || SoleBearingOf(doc) != nullptr ||
      SoleSphericalBearingOf(doc) != nullptr || SoleRodEndOf(doc) != nullptr ||
      SoleInnerRingOf(doc) != nullptr || SoleRetainingRingOf(doc) != nullptr ||
      SoleHoseClampOf(doc) != nullptr)
    return displayName + " is a standard part and cannot be drilled";
  if (doc->RouteOwnerOf().IsSet())
    return displayName + " is a route part and cannot be drilled";
  if (doc->SpringOwnerOf().IsSet())
    return displayName + " is a spring's part and cannot be drilled";
  if (doc->PartSource().kind == partsource::Kind::Bought) {
    const partsource::Source& src = doc->PartSource();
    std::string detail;
    if (!src.vendor.empty() || !src.partNumber.empty())
      detail = " (" + src.vendor +
               (!src.vendor.empty() && !src.partNumber.empty() ? " " : "") +
               src.partNumber + ")";
    return displayName + " is a bought part" + detail +
           " and cannot be drilled";
  }
  for (const Body& b : doc->GetBodies())
    if (!b.reference && b.IsMesh())
      return MeshBodyRefusal(b, "drilling " + displayName);
  return {};
}

std::vector<parts::PlacedBody>
BuildPlacedBodies(const std::vector<assembly::FlatInstance>& flat) {
  std::vector<parts::PlacedBody> placed;
  for (const assembly::FlatInstance& inst : flat) {
    if (inst.part == nullptr || !inst.visible)
      continue;
    for (const Body& body : inst.part->GetBodies()) {
      if (body.reference)
        continue;
      parts::PlacedBody pb;
      pb.body = &body;
      pb.world = inst.world;
      pb.part = inst.path.empty() ? body.name : inst.path;
      pb.partId = inst.partId;
      pb.occurrence = inst.rootOccurrenceId;
      pb.innerIds = inst.innerIds;
      placed.push_back(pb);
    }
  }
  return placed;
}

const assembly::FlatInstance*
FindFlatLeaf(const std::vector<assembly::FlatInstance>& flat,
             uint64_t occurrence, const std::vector<uint64_t>& innerPath,
             const AssemblyDocument& asmDoc, std::string& why) {
  const Occurrence* occ = asmDoc.FindById(occurrence);
  if (occ == nullptr) {
    why =
        "occurrence " + std::to_string(occurrence) + " is not in this assembly";
    return nullptr;
  }
  const assembly::FlatInstance* found = nullptr;
  int under = 0;
  for (const assembly::FlatInstance& f : flat) {
    if (f.rootOccurrenceId == occurrence) {
      under++;
      if (f.innerIds == innerPath)
        found = &f;
    }
  }
  if (found == nullptr || found->part == nullptr) {
    why = (innerPath.empty() && under > 1)
              ? "'" + occ->name +
                    "' places a sub-assembly: pass `inner_path` down to a part"
              : "'" + occ->name + "' names no visible part";
    return nullptr;
  }
  return found;
}

std::vector<std::string>
OtherPlacementsOf(const std::vector<assembly::FlatInstance>& flat,
                  uint64_t partId, uint64_t occId,
                  const std::vector<uint64_t>& innerPath) {
  std::vector<std::string> out;
  for (const assembly::FlatInstance& inst : flat) {
    if (inst.part == nullptr || !inst.visible || inst.partId != partId)
      continue;
    if (inst.rootOccurrenceId == occId && inst.innerIds == innerPath)
      continue;
    out.push_back(inst.path.empty() ? std::to_string(inst.rootOccurrenceId)
                                    : inst.path);
  }
  return out;
}

std::optional<std::pair<std::string, std::string>>
PatternMateCrossing(AppState& state, const assembly::FlatInstance& a,
                    const assembly::FlatInstance& b) {
  if (!state.assembly)
    return std::nullopt;
  const auto leafIs = [](const assembly::FlatInstance& f, const Connector& c) {
    return f.rootOccurrenceId == c.occurrenceId && f.innerIds == c.innerPath;
  };
  const auto patName = [&](const assembly::FlatInstance& f,
                           uint64_t pid) -> std::string {
    if (f.part)
      if (const Feature* feat = f.part->FindFeatureById(pid))
        return feat->GetName();
    return std::to_string(pid);
  };
  for (const Mate& m : state.assembly->GetMates()) {
    if (!assembly::IsPatternMate(m))
      continue;
    if (leafIs(a, m.a) && leafIs(b, m.b))
      return std::make_pair(m.name, patName(a, m.a.anchor.patternId));
    if (leafIs(a, m.b) && leafIs(b, m.a))
      return std::make_pair(m.name, patName(a, m.b.anchor.patternId));
  }
  return std::nullopt;
}

bool HasMaterialPastExit(const Document& doc, const glm::dvec3& localOrigin,
                         const glm::dvec3& localDir, double exitDist,
                         double probeRadius) {
  std::vector<parts::PlacedBody> own;
  for (const Body& b : doc.GetBodies()) {
    if (b.reference || !b.shape.IsValid())
      continue;
    parts::PlacedBody pb;
    pb.body = &b;
    pb.world = glm::dmat4(1.0);
    own.push_back(pb);
  }
  for (const parts::StackSegment& seg :
       parts::TraverseAxis(own, localOrigin, localDir, probeRadius, 10000.0)) {
    if (seg.exit > exitDist + 1e-2)
      return true;
  }
  return false;
}

std::string FmtDia(double v) {
  std::ostringstream s;
  s.precision(4);
  s << v;
  return s.str();
}

} // namespace

FastenerFit FitFastenerThrough(AppState& state, const ThroughPick& picked,
                               const FastenerRequest& request) {
  FastenerFit fit;
  ThroughPick through = picked;
  const auto fail = [&](const std::string& why) -> FastenerFit {
    fit.ok = false;
    fit.why = why;
    return fit;
  };
  const parts::Profile* screwProfile = nullptr;
  if (std::string why;
      !ValidateFastenerRequest(state, request, screwProfile, why))
    return fail(why);

  if (through.holes != "require" && through.holes != "drill")
    return fail("\"" + through.holes +
                "\" is not a valid `holes` mode — accepted: require, drill");
  if (through.holes == "require" && !through.fit.empty())
    return fail("`fit` sizes the holes fit_fastener drills, and with holes "
                "\"require\" it drills none: drop `fit`, or ask for holes "
                "\"drill\"");
  if (through.fit.empty())
    through.fit = "normal";
  if (through.fit != "close" && through.fit != "normal" &&
      through.fit != "loose")
    return fail("\"" + through.fit +
                "\" is not a valid `fit` — accepted: close, normal, loose");
  const bool wantDrill = through.holes == "drill";

  if (!std::isfinite(through.atMm.x) || !std::isfinite(through.atMm.y) ||
      !std::isfinite(through.atMm.z))
    return fail("through.at_mm must hold finite numbers");
  if (through.direction && (!std::isfinite(through.direction->x) ||
                            !std::isfinite(through.direction->y) ||
                            !std::isfinite(through.direction->z) ||
                            glm::length(*through.direction) < 1e-9))
    return fail("through.direction must be a non-zero [dx, dy, dz] vector");

  if (request.size.empty())
    return fail("fit_fastener {through} requires `size` (e.g. \"M6\")");
  const std::optional<double> nominal = parts::NominalDiameter(request.size);
  if (!nominal)
    return fail("\"" + request.size + "\" is not a valid thread size");
  std::string why;
  if (!parts::Dimensions(screwProfile->stem, request.size, &why))
    return fail(why);

  const parts::Fit clearanceFitEnum = *parts::FitFromName(through.fit);
  double clearanceDrillDia = 0.0;
  if (wantDrill) {
    const auto d =
        parts::HoleDiameter(request.size, clearanceFitEnum, 0.0, &why);
    if (!d)
      return fail(why);
    clearanceDrillDia = *d;
  }

  double underHead = 0.0, underNut = 0.0, nutHeight = 0.0;
  if (request.washerUnderHead) {
    const auto h = CompanionDim(request.washer, parts::Kind::Washer,
                                request.size, {"h", "h_max"}, &why);
    if (!h)
      return fail(why);
    underHead = *h;
  }
  if (!request.nut.empty()) {
    const auto m = CompanionDim(request.nut, parts::Kind::Nut, request.size,
                                {"m", "h_max"}, &why);
    if (!m)
      return fail(why);
    nutHeight = *m;
    if (request.washerUnderNut) {
      const auto h = CompanionDim(request.washer, parts::Kind::Washer,
                                  request.size, {"h", "h_max"}, &why);
      if (!h)
        return fail(why);
      underNut = *h;
    }
  } else if (request.washerUnderNut) {
    return fail("a washer under the nut needs a nut — ask for one (nut: "
                "\"iso4032\"), or drop the washer.");
  }

  std::vector<assembly::FlatInstance> flat = FlattenActiveAssembly(state);
  const assembly::FlatInstance* startLeaf = FindFlatLeaf(
      flat, through.occurrence, through.innerPath, *state.assembly, why);
  if (startLeaf == nullptr)
    return fail(why);

  Connector headConn;
  headConn.occurrenceId = through.occurrence;
  headConn.innerPath = through.innerPath;
  const std::optional<glm::dvec3> toward =
      through.direction
          ? std::optional<glm::dvec3>(-glm::normalize(*through.direction))
          : std::nullopt;
  FaceAtPointResult faceRes =
      FaceAtPoint(state, headConn, through.atMm, toward);
  // A point at the mouth of a hole already there -- a row's site over the
  // holes it requires -- has no face under it: the face is the one around
  // the hole, read just outside the widest clearance hole of the size, in
  // the plane square to the stated direction. Without a direction there is
  // no plane to look in, and the point stays refused.
  if (!faceRes.face.IsSet() && through.direction) {
    const glm::dvec3 d = glm::normalize(*through.direction);
    const glm::dvec3 u = glm::normalize(glm::cross(
        d, std::abs(d.z) < 0.9 ? glm::dvec3(0, 0, 1) : glm::dvec3(1, 0, 0)));
    const glm::dvec3 v = glm::cross(d, u);
    const double mouth =
        0.5 * parts::WidestClearance(request.size, nullptr).value_or(*nominal) +
        0.25;
    for (int k = 0; k < 8 && !faceRes.face.IsSet(); k++) {
      const double a = k * M_PI / 4.0;
      const glm::dvec3 at =
          through.atMm + mouth * (std::cos(a) * u + std::sin(a) * v);
      FaceAtPointResult around = FaceAtPoint(state, headConn, at, toward);
      if (around.face.IsSet() && glm::dot(around.normal, d) < -1.0 + 1e-6)
        faceRes = std::move(around);
    }
  }
  if (!faceRes.face.IsSet())
    return fail(faceRes.why);

  const glm::dvec3 dir =
      through.direction ? glm::normalize(*through.direction) : -faceRes.normal;
  if (through.direction && glm::dot(dir, faceRes.normal) > -1e-6)
    return fail("through.direction points out of the face on '" +
                startLeaf->path + "', not into the material");

  glm::dvec3 origin = through.atMm;
  for (const Body& b : startLeaf->part->GetBodies()) {
    if (b.reference || b.createdBy != faceRes.face.featureId)
      continue;
    if (const auto idx = b.elementMap.Resolve(faceRes.face.name)) {
      glm::dvec3 fo(0.0), fn(0.0), fx(0.0);
      if (b.shape.FacePlane(*idx, fo, fn, fx)) {
        const glm::dvec3 wo =
            glm::dvec3(startLeaf->world * glm::dvec4(fo, 1.0));
        const glm::dvec3 wn =
            glm::normalize(glm::dvec3(startLeaf->world * glm::dvec4(fn, 0.0)));
        origin -= wn * glm::dot(origin - wo, wn);
      }
      break;
    }
  }

  const std::vector<parts::PlacedBody> placed = BuildPlacedBodies(flat);
  const double widest =
      parts::WidestClearance(request.size, nullptr).value_or(*nominal);
  const double probeRadius = std::max(widest * 0.5, clearanceDrillDia * 0.5);
  const double reach = 10000.0;
  std::vector<parts::StackSegment> stack =
      parts::TraverseAxis(placed, origin, dir, probeRadius, reach);
  const std::vector<parts::StackSegment> onAxis =
      parts::TraverseAxis(placed, origin, dir, 0.0, reach);

  const auto startsInStartLeaf = [&] {
    return std::any_of(stack.begin(), stack.end(), [&](const auto& seg) {
      return seg.partId == startLeaf->partId &&
             seg.occurrence == startLeaf->rootOccurrenceId &&
             seg.enter < 1e-3 && seg.thickness() > 1e-3;
    });
  };
  if (!startsInStartLeaf())
    return fail("the axis from that point does not pass through '" +
                startLeaf->path + "'");

  double truncate = 0.0;
  if (!ResolveFarEnd(flat, request.farEnd, origin, dir, truncate, why))
    return fail(why);

  const std::string threadName =
      screwProfile->inch ? request.size + " UNC" : request.size;
  const double threadEnds =
      parts::ThreadEndAlong(placed, origin, dir, threadName);
  const auto range =
      parts::LengthRange(screwProfile->stem, request.size, nullptr);
  const double maxSpan = range ? range->second : 0.0;

  // Clip stack at far_end, at a gap > maxSpan, or (when nut is empty) at an
  // existing thread end.
  double bound = truncate > 0.0 ? truncate : 1e30;
  if (request.nut.empty() && threadEnds > 0.0)
    bound = std::min(bound, threadEnds);
  if (maxSpan > 0.0) {
    double reached = -1.0;
    for (const parts::StackSegment& seg : stack) {
      if (seg.enter >= bound - 1e-6)
        break;
      if (reached >= 0.0 && seg.enter - reached > maxSpan) {
        bound = std::min(bound, reached);
        break;
      }
      reached = std::max(reached, seg.exit);
    }
  }

  std::vector<parts::StackSegment> jointSegs;
  std::string beyond;
  for (const parts::StackSegment& seg : stack) {
    if (seg.enter >= bound - 1e-6) {
      beyond += (beyond.empty() ? "" : ", ") + seg.part;
      continue;
    }
    jointSegs.push_back(seg);
  }
  if (jointSegs.empty())
    return fail("no layers lie within the joint bounds");

  // Filter `onAxis` to find real blind floors (stopping inside a segment, past
  // its entry face) vs entry hits (meaning "no hole yet").
  std::vector<parts::StackSegment> blindAxis;
  for (const parts::StackSegment& oa : onAxis) {
    if (oa.enter >= bound - 1e-6)
      continue;
    const parts::StackSegment* host = parts::SegmentAt(jointSegs, oa.enter);
    if (host != nullptr && oa.enter > parts::PartEnter(jointSegs, *host) + 1e-3)
      blindAxis.push_back(oa);
  }
  // Skip unused `JointEnd` here (`groups` + `bores` below track blind stops).
  (void)blindAxis;

  // Group joint segments into contiguous layer runs per leaf placement (so a
  // round tube's two walls are one layer with passes = 2).
  struct LayerGroup {
    const assembly::FlatInstance* inst = nullptr;
    std::vector<parts::StackSegment> segs;
    double enter = 0.0;
    double exit = 0.0;
    bool existingBlindFloor = false;
    double blindFloorAt = 0.0;
    bool existingTapped = false;
  };
  std::vector<LayerGroup> groups;
  // The leaf the segment is in: its root, the path below it AND the part,
  // since a sub-assembly may place one part twice.
  const auto instForSeg = [&](const parts::StackSegment& s) {
    for (const assembly::FlatInstance& inst : flat)
      if (inst.rootOccurrenceId == s.occurrence && inst.partId == s.partId &&
          inst.innerIds == s.innerIds && inst.part != nullptr)
        return &inst;
    return static_cast<const assembly::FlatInstance*>(nullptr);
  };
  for (const parts::StackSegment& seg : jointSegs) {
    const assembly::FlatInstance* inst = instForSeg(seg);
    if (inst == nullptr)
      continue;
    // Skip already-placed fastener hardware in the stack past layer 0.
    if (!groups.empty() && SoleFastenerOf(inst->part) != nullptr)
      continue;
    const double segEnd =
        (truncate > 0.0 && seg.exit > truncate) ? truncate : seg.exit;
    if (!groups.empty() &&
        groups.back().inst->rootOccurrenceId == inst->rootOccurrenceId &&
        groups.back().inst->innerIds == inst->innerIds &&
        groups.back().inst->partId == inst->partId) {
      groups.back().segs.push_back(seg);
      groups.back().exit = std::max(groups.back().exit, segEnd);
    } else {
      LayerGroup g;
      g.inst = inst;
      g.segs.push_back(seg);
      g.enter = seg.enter;
      g.exit = segEnd;
      groups.push_back(std::move(g));
    }
  }
  if (groups.empty())
    return fail("no solid layers found along that axis");

  // Pending drill operation (deduplicated per partId + local axis line).
  struct DrillPlan {
    uint64_t partId = 0;
    std::string holeName;
    glm::dvec3 localOrigin{0.0};
    glm::dvec3 localDir{0.0};
    double enter = 0.0;
    double exit = 0.0;
    double drillDia = 0.0;
    std::string fitKind;
    bool tapped = false;
    bool throughBody = false;
    parts::AxisFaceHit entryHit;
    bool sheetMetal = false;
    bool allowFaceRef = false;
  };
  std::vector<DrillPlan> drillPlans;
  std::vector<std::string> allSharedBy;
  std::string firstRefusal;
  const auto recordRefusal = [&](const std::string& r) {
    if (firstRefusal.empty())
      firstRefusal = r;
  };

  const std::string screwDesignation = [&] {
    std::string d = screwProfile->designation + " " + request.size;
    return d;
  }();

  fit.layers.reserve(groups.size());
  double jointLimitEnd = groups.back().exit;
  bool jointBlind = false;

  for (size_t gi = 0; gi < groups.size(); gi++) {
    LayerGroup& g = groups[gi];
    const bool isLast = (gi + 1 == groups.size());
    FastenerFit::ThroughLayerResult lr;
    lr.part = g.inst->path;
    lr.occurrence = g.inst->rootOccurrenceId;
    lr.thicknessMm = g.exit - g.enter;
    lr.passes = static_cast<int>(g.segs.size());

    // Placed bodies of this single leaf only.
    std::vector<parts::PlacedBody> ownPlaced;
    for (const Body& b : g.inst->part->GetBodies()) {
      if (b.reference)
        continue;
      parts::PlacedBody pb;
      pb.body = &b;
      pb.world = g.inst->world;
      pb.part = g.inst->path;
      pb.partId = g.inst->partId;
      pb.occurrence = g.inst->rootOccurrenceId;
      pb.innerIds = g.inst->innerIds;
      ownPlaced.push_back(pb);
    }
    const std::vector<parts::BoreOnAxis> bores = parts::BoresOnAxis(
        ownPlaced, origin, dir, g.exit + 1.0, *nominal * 0.5);

    // Inspect each interval of this layer.
    int undrilledIntervals = 0;
    double undrilledEnter = 1e30, undrilledExit = -1e30;
    std::string layerError;
    double existingDia = 0.0;
    std::string existingFit;
    bool existingTapped = false;
    std::string existingFeature;

    for (const parts::StackSegment& seg : g.segs) {
      bool hitEntrySolid = false;
      bool hitFloorInside = false;
      double floorAt = 0.0;
      for (const parts::StackSegment& oa : onAxis) {
        if (oa.occurrence != seg.occurrence || oa.partId != seg.partId)
          continue;
        if (oa.enter <= seg.enter + 1e-3 && oa.exit > seg.enter + 1e-3) {
          hitEntrySolid = true;
          break;
        }
        if (oa.enter > seg.enter + 1e-3 && oa.enter < seg.exit - 1e-3) {
          hitFloorInside = true;
          floorAt = oa.enter;
          break;
        }
      }
      // Look for the bore covering [seg.enter, seg.exit].
      const parts::BoreOnAxis* matchingBore = nullptr;
      for (const parts::BoreOnAxis& b : bores) {
        if (b.exit > seg.enter + 1e-3 && b.enter < seg.exit - 1e-3) {
          matchingBore = &b;
          break;
        }
      }
      // On a curved/angled wall (like a round tube's inner cylinder), the
      // perimeter probe enters slightly earlier than the centre ray while no
      // cylindrical bore exists on the axis — solid undrilled material.
      if (hitFloorInside && matchingBore == nullptr) {
        hitEntrySolid = true;
        hitFloorInside = false;
      }
      if (hitEntrySolid) {
        undrilledIntervals++;
        undrilledEnter = std::min(undrilledEnter, seg.enter);
        undrilledExit = std::max(undrilledExit, seg.exit);
        continue;
      }
      if (matchingBore != nullptr) {
        existingFeature = matchingBore->feature;
        existingDia = matchingBore->diameter;
        if (matchingBore->tapped) {
          if (!matchingBore->thread.empty() &&
              matchingBore->thread != request.size &&
              matchingBore->thread != threadName) {
            layerError = "existing hole in " + g.inst->path +
                         " is tapped for " + matchingBore->thread + ", not " +
                         request.size;
            break;
          }
          if (matchingBore->offset > 0.01) {
            layerError = "existing tapped hole in " + g.inst->path + " is " +
                         FmtDia(matchingBore->offset) +
                         " mm off this axis (misaligned)";
            break;
          }
          if (!isLast || !request.nut.empty()) {
            layerError = "existing hole in " + g.inst->path +
                         " is tapped for " + request.size +
                         ", which cannot be passed through to " +
                         (request.nut.empty() ? "layers beyond" : "a nut");
            break;
          }
          existingTapped = true;
          existingFit = "tapped";
          g.existingTapped = true;
          if (hitFloorInside) {
            g.existingBlindFloor = true;
            g.blindFloorAt = floorAt;
            jointBlind = true;
            jointLimitEnd = floorAt;
          } else {
            jointBlind = true;
            jointLimitEnd = std::min(jointLimitEnd, matchingBore->exit);
          }
        } else {
          // A bore no wider than the screw is not a clearance hole: an M6
          // does not pass a 6.0 mm bore.
          if (matchingBore->diameter <= *nominal + 1e-3) {
            layerError = "existing hole in " + g.inst->path + " is " +
                         Mm(matchingBore->diameter) +
                         " across, which is too small for " + request.size +
                         " to pass";
            break;
          }
          const double radialClr =
              std::max(0.0, (matchingBore->diameter - *nominal) * 0.5);
          if (matchingBore->offset > radialClr + 0.01) {
            layerError = "existing hole in " + g.inst->path + " (" +
                         Mm(matchingBore->diameter) + ") stands " +
                         FmtDia(matchingBore->offset) +
                         " mm off this axis (misaligned)";
            break;
          }
          if (hitFloorInside) {
            layerError =
                isLast ? "the blind hole in " + g.inst->path +
                             " is a clearance hole, not tapped — tap it or "
                             "drill through with a nut"
                       : "the hole in " + g.inst->path +
                             " does not go all the way through";
            break;
          }
        }
      } else if (hitFloorInside) {
        layerError = g.inst->path + " has an obstruction on the axis " +
                     Mm(floorAt - g.enter) + " into the part";
        break;
      }
    }

    if (!layerError.empty()) {
      lr.status = "refused";
      lr.reason = layerError;
      if (existingDia > 0.0)
        lr.diameterMm = existingDia;
      recordRefusal(layerError);
      fit.layers.push_back(std::move(lr));
      continue;
    }

    if (undrilledIntervals == 0) {
      lr.status = "has_hole";
      lr.diameterMm = existingDia;
      lr.tapped = existingTapped;
      lr.fit = existingFit;
      lr.holeFeature = existingFeature;
      fit.layers.push_back(std::move(lr));
      continue;
    }

    // Layer needs drilling.
    if (!wantDrill) {
      lr.status = "refused";
      lr.reason = g.inst->path +
                  " has no hole on this axis (pass holes: \"drill\" to "
                  "match-drill it)";
      recordRefusal(lr.reason);
      fit.layers.push_back(std::move(lr));
      continue;
    }

    const Document* liveDoc = PartDocById(state, g.inst->partId);
    if (const std::string nonDrill = NonDrillableReason(liveDoc, g.inst->path);
        !nonDrill.empty()) {
      lr.status = "refused";
      lr.reason = nonDrill;
      recordRefusal(nonDrill);
      fit.layers.push_back(std::move(lr));
      continue;
    }

    // Check pattern mates across either adjacent interface.
    std::string patRefusal;
    if (gi > 0) {
      if (const auto pm =
              PatternMateCrossing(state, *groups[gi - 1].inst, *g.inst))
        patRefusal = g.inst->path + " carries hole pattern '" + pm->second +
                     "' for pattern mate '" + pm->first +
                     "' across its interface with " +
                     groups[gi - 1].inst->path +
                     " — add the hole to the pattern instead";
    }
    if (patRefusal.empty() && gi + 1 < groups.size()) {
      if (const auto pm =
              PatternMateCrossing(state, *g.inst, *groups[gi + 1].inst))
        patRefusal = g.inst->path + " carries hole pattern '" + pm->second +
                     "' for pattern mate '" + pm->first +
                     "' across its interface with " +
                     groups[gi + 1].inst->path +
                     " — add the hole to the pattern instead";
    }
    if (!patRefusal.empty()) {
      lr.status = "refused";
      lr.reason = patRefusal;
      recordRefusal(patRefusal);
      fit.layers.push_back(std::move(lr));
      continue;
    }

    // Check feature room on the target part.
    if (const std::string room = readctx::CheckFeatureRoom(*liveDoc, 2);
        !room.empty()) {
      lr.status = "refused";
      lr.reason = room;
      recordRefusal(room);
      fit.layers.push_back(std::move(lr));
      continue;
    }

    // Map axis into unmirrored part space for drilling & sheet-metal checks.
    const glm::dmat4 toInstLocal = glm::inverse(g.inst->world);
    const glm::dvec3 instLocalOrigin =
        glm::dvec3(toInstLocal * glm::dvec4(origin, 1.0));
    const glm::dvec3 instLocalDir =
        glm::normalize(glm::dvec3(toInstLocal * glm::dvec4(dir, 0.0)));
    const glm::dvec3 docOrigin =
        assembly::HandedPoint(instLocalOrigin, g.inst->mirrored);
    const glm::dvec3 docDir =
        glm::normalize(assembly::HandedPoint(instLocalDir, g.inst->mirrored));

    parts::AxisFaceHit entryHit, exitHit;
    parts::RayIntervalFaces(liveDoc->GetBodies(), docOrigin, docDir,
                            undrilledEnter, undrilledExit, probeRadius,
                            &entryHit, &exitHit);

    const bool isSheet =
        liveDoc->SheetMetal().has_value() ||
        std::any_of(liveDoc->GetBodies().begin(), liveDoc->GetBodies().end(),
                    [](const Body& b) { return !b.bends.empty(); });
    if (isSheet) {
      if (entryHit.isBend || exitHit.isBend) {
        lr.status = "refused";
        lr.reason = "the axis crosses a bend in " + g.inst->path +
                    " — a sheet-metal hole cannot be drilled on a bend";
        recordRefusal(lr.reason);
        fit.layers.push_back(std::move(lr));
        continue;
      }
      if (!entryHit.planar) {
        lr.status = "refused";
        lr.reason =
            "the axis does not meet a flat panel face in " + g.inst->path;
        recordRefusal(lr.reason);
        fit.layers.push_back(std::move(lr));
        continue;
      }
    }

    const bool layerTapped = (isLast && request.nut.empty());
    const parts::Fit layerFitEnum =
        layerTapped ? parts::Fit::Tapped : clearanceFitEnum;
    const auto drillDiaOpt =
        parts::HoleDiameter(request.size, layerFitEnum, 0.0, &why);
    if (!drillDiaOpt) {
      lr.status = "refused";
      lr.reason = why;
      recordRefusal(why);
      fit.layers.push_back(std::move(lr));
      continue;
    }
    const double drillDia = *drillDiaOpt;
    if (layerTapped && (undrilledExit - undrilledEnter) < *nominal - 1e-3) {
      lr.status = "refused";
      lr.reason = "last layer " + g.inst->path + " is only " +
                  Mm(undrilledExit - undrilledEnter) +
                  " thick, less than the " + Mm(*nominal) +
                  " of thread engagement an " + request.size +
                  " needs — add a nut";
      recordRefusal(lr.reason);
      fit.layers.push_back(std::move(lr));
      continue;
    }

    // Check whether we can cut `through = true` (single body, single segment,
    // no material beyond exit in this part) or strictly bounded to
    // [undrilledEnter, undrilledExit].
    const bool singleBody =
        std::count_if(liveDoc->GetBodies().begin(), liveDoc->GetBodies().end(),
                      [](const Body& b) { return !b.reference; }) == 1;
    const bool hasBeyond = HasMaterialPastExit(*liveDoc, docOrigin, docDir,
                                               undrilledExit, probeRadius);
    const bool parallelToEntry =
        entryHit.planar &&
        glm::dot(-entryHit.localNormal, docDir) > std::cos(glm::radians(1.0));
    const bool useFaceRef = entryHit.planar && !entryHit.elementName.empty() &&
                            entryHit.createdBy != 0 &&
                            (isSheet || parallelToEntry);
    const bool throughBody =
        singleBody && g.segs.size() == 1 && !hasBeyond && useFaceRef;

    const std::vector<std::string> shared = OtherPlacementsOf(
        flat, g.inst->partId, g.inst->rootOccurrenceId, g.inst->innerIds);
    for (const std::string& sh : shared)
      if (std::find(allSharedBy.begin(), allSharedBy.end(), sh) ==
          allSharedBy.end())
        allSharedBy.push_back(sh);

    const std::string holeName = screwDesignation + " hole " +
                                 std::to_string(liveDoc->FeatureCount() + 1);

    // Deduplicate drill operations when the same part is placed multiple times
    // along the same local axis.
    bool alreadyPlanned = false;
    for (const DrillPlan& dp : drillPlans) {
      if (dp.partId != g.inst->partId)
        continue;
      if (std::abs(std::abs(glm::dot(dp.localDir, docDir)) - 1.0) > 1e-4)
        continue;
      const glm::dvec3 pDiff = (docOrigin + docDir * undrilledEnter) -
                               (dp.localOrigin + dp.localDir * dp.enter);
      if (glm::length(pDiff - glm::dot(pDiff, dp.localDir) * dp.localDir) <
              1e-3 &&
          dp.tapped == layerTapped) {
        alreadyPlanned = true;
        lr.holeFeature = dp.holeName;
        break;
      }
    }
    if (!alreadyPlanned) {
      DrillPlan dp;
      dp.partId = g.inst->partId;
      dp.holeName = holeName;
      dp.localOrigin = docOrigin;
      dp.localDir = docDir;
      dp.enter = undrilledEnter;
      dp.exit = undrilledExit;
      dp.drillDia = drillDia;
      dp.fitKind = layerTapped ? "tapped" : through.fit;
      dp.tapped = layerTapped;
      dp.throughBody = throughBody;
      dp.entryHit = entryHit;
      dp.sheetMetal = isSheet;
      dp.allowFaceRef = useFaceRef;
      drillPlans.push_back(std::move(dp));
      lr.holeFeature = holeName;
    }

    lr.status = "drill";
    lr.diameterMm = drillDia;
    lr.fit = layerTapped ? "tapped" : through.fit;
    lr.tapped = layerTapped;
    lr.passes = undrilledIntervals;
    lr.sharedBy = shared;
    lr.ghostOrigin = origin + dir * undrilledEnter;
    lr.ghostAxis = dir;
    lr.ghostLength = undrilledExit - undrilledEnter;
    fit.layers.push_back(std::move(lr));
  }

  // Compute sizing & fastener plan (even on dry_run with a refusal if geometry
  // allows, so dry_run returns the full picture).
  const double stackEnd = jointBlind ? jointLimitEnd : groups.back().exit;
  if (!request.nut.empty() && jointBlind) {
    recordRefusal("there is no far side to put a nut on — the axis stops "
                  "inside " +
                  groups.back().inst->path + ", which is a blind tapped hole");
  }

  std::optional<double> length;
  fit.size = request.size;
  fit.clearance = wantDrill ? parts::FitName(clearanceFitEnum)
                            : (!fit.layers.empty() ? fit.layers.front().fit
                                                   : std::string{});
  fit.blind = request.nut.empty();
  if (!request.nut.empty()) {
    fit.grip = underHead + stackEnd + underNut + nutHeight;
    length = parts::SnapLength(
        request.standard, fit.size,
        fit.grip + parts::ThreadPastNut(request.nut, fit.size), &why);
  } else {
    const LayerGroup& lastG = groups.back();
    const double lastEnter = lastG.enter;
    const double engagement = *nominal;
    fit.grip = underHead + stackEnd;
    if (stackEnd - lastEnter < engagement - 1e-3) {
      recordRefusal("the thread depth in " + lastG.inst->path + " (" +
                    Mm(stackEnd - lastEnter) + ") is less than the " +
                    Mm(engagement) + " an " + fit.size + " needs to hold");
    } else {
      length =
          parts::SnapLengthDown(request.standard, fit.size, fit.grip, &why);
      if (length && *length < underHead + lastEnter + engagement - 1e-3) {
        recordRefusal("no stocked " + fit.size + " length reaches " +
                      lastG.inst->path + " with " + Mm(engagement) +
                      " of thread engagement; longest fitting screw is " +
                      Mm(*length));
        length.reset();
      }
    }
  }
  if (!length && firstRefusal.empty())
    recordRefusal(why);
  if (length) {
    fit.length = *length;
    // Validate the screw standard/length/drive before mutating anything.
    FastenerFeature probe("", request.standard, fit.size, fit.length);
    probe.drive = request.drive;
    probe.propertyClass = request.propertyClass;
    Document scratch;
    scratch.AddFeature(std::make_unique<FastenerFeature>(probe));
    if (scratch.GetBodies().empty())
      recordRefusal(scratch.GetFeature(0)->GetError());
  }

  // Build summary string.
  {
    std::ostringstream head;
    head.precision(4);
    if (fit.length > 0.0) {
      if (screwProfile->inch)
        head << fit.size << " x " << InchLength(fit.length / 25.4);
      else
        head << fit.size << "x" << fit.length;
    } else {
      head << fit.size;
    }
    head << " — grip " << fit.grip << ": ";
    if (underHead > 0.0)
      head << "washer " << underHead << ", ";
    double prevExit = 0.0;
    for (size_t i = 0; i < groups.size(); i++) {
      const LayerGroup& g = groups[i];
      const FastenerFit::ThroughLayerResult& lr = fit.layers[i];
      if (i > 0 && g.enter - prevExit > 1e-3)
        head << ", gap " << (g.enter - prevExit);
      if (i > 0)
        head << ", ";
      head << g.inst->path << " " << lr.thicknessMm;
      if (lr.status == "drill") {
        head << " (drilled " << FmtDia(lr.diameterMm);
        if (lr.passes > 1)
          head << " twice";
        if (lr.tapped)
          head << " tapped";
        head << ")";
      } else if (lr.status == "has_hole" && lr.diameterMm > 0.0) {
        head << " (hole " << FmtDia(lr.diameterMm);
        if (lr.tapped)
          head << " tapped";
        head << ")";
      }
      prevExit = g.exit;
    }
    if (underNut > 0.0)
      head << ", washer " << underNut;
    if (nutHeight > 0.0)
      head << ", nut " << nutHeight;
    if (!beyond.empty())
      head << "; the axis carries on into " << beyond;
    fit.summary = head.str();
  }

  if (fit.length > 0.0) {
    const glm::dvec3 into = dir;
    const glm::dvec3 outHead = -dir;
    const glm::dquat down = AlignZTo(into);
    const glm::dquat up = AlignZTo(outHead);
    const glm::dvec3 exitPt = origin + into * stackEnd;
    const uint64_t headOn = startLeaf->rootOccurrenceId;
    const uint64_t farOn = groups.back().inst->rootOccurrenceId;
    fit.plan.push_back({request.standard, fit.size, fit.length,
                        origin - into * underHead, down, headOn});
    if (underHead > 0.0)
      fit.plan.push_back({request.washer, fit.size, 0.0, origin, down, headOn});
    if (underNut > 0.0)
      fit.plan.push_back({request.washer, fit.size, 0.0, exitPt, up, farOn});
    if (!request.nut.empty())
      fit.plan.push_back({request.nut, fit.size, 0.0,
                          exitPt + outHead * -underNut, up, farOn});
  }
  fit.sharedBy = std::move(allSharedBy);

  if (request.dryRun) {
    fit.refusal = firstRefusal;
    fit.why = firstRefusal;
    fit.ok = firstRefusal.empty();
    return fit;
  }

  if (!firstRefusal.empty())
    return fail(firstRefusal);

  // Commit phase: drill every pending part, then place: ONE edit, taken
  // back whole if any step of it fails.
  FastenerEdit edit(state);
  bool drilled = false;
  for (const DrillPlan& dp : drillPlans) {
    // Edit the live part document when drilling holes.
    Document* doc = PartDocById(state, dp.partId);
    if (doc == nullptr) {
      edit.Abandon();
      return fail("target part disappeared before drilling");
    }
    const bool needsMargin =
        !dp.throughBody && !dp.entryHit.planar &&
        !HasMaterialPastExit(*doc, dp.localOrigin, dp.localDir, dp.exit,
                             probeRadius);
    // A curved entry (a tube's wall) dips inside the hole's footprint by at
    // most the drill's radius (the sagitta of a wall at least that round):
    // the hole starts that far out so its first cut is in air.
    const double leadIn = 0.5 * dp.drillDia;
    const double safeStart = [&] {
      if (!needsMargin)
        return dp.enter;
      const double shifted = dp.enter - leadIn;
      for (const Body& b : doc->GetBodies())
        if (!b.reference && b.shape.IsValid() &&
            b.shape.ContainsPoint(dp.localOrigin + dp.localDir * shifted))
          return dp.enter;
      return shifted;
    }();
    const double safeDepth =
        (dp.exit - safeStart) + (needsMargin ? leadIn : 0.0);

    const glm::dvec3 pStart = dp.localOrigin + dp.localDir * safeStart;
    glm::dvec3 skNormal = -dp.localDir;
    if (dp.sheetMetal && dp.entryHit.planar)
      skNormal = dp.entryHit.localNormal;
    const glm::dvec3 nUnit = glm::normalize(skNormal);
    const glm::dvec3 upHint =
        std::abs(nUnit.z) < 0.9 ? glm::dvec3(0, 0, 1) : glm::dvec3(1, 0, 0);
    const glm::dvec3 skX = glm::normalize(glm::cross(upHint, nUnit));
    SketchPlane skPlane(pStart, nUnit, skX);
    auto sk = std::make_unique<SketchFeature>(dp.holeName + " sketch", skPlane);
    glm::dvec2 uv(0.0);
    if (dp.allowFaceRef) {
      sk->faceRef = ElementRef{dp.entryHit.createdBy, dp.entryHit.elementName};
      for (const Body& b : doc->GetBodies()) {
        if (b.createdBy != dp.entryHit.createdBy)
          continue;
        if (const auto idx = b.elementMap.Resolve(dp.entryHit.elementName)) {
          glm::dvec3 fo(0.0), fn(0.0), fx(0.0);
          if (b.shape.FacePlane(*idx, fo, fn, fx)) {
            const SketchPlane fp(fo, fn, fx);
            uv = fp.WorldToPlane(pStart);
          }
          break;
        }
      }
    }
    sk->AddEntity(sketch::Point{uv, 1});
    SketchFeature* skRaw = sk.get();

    auto hole = std::make_unique<HoleFeature>(dp.holeName, 0, HoleKind::Simple,
                                              dp.drillDia, safeDepth);
    hole->fitThread = request.size;
    hole->fitKind = dp.fitKind;
    hole->through = dp.throughBody;
    if (!dp.throughBody) {
      hole->pointAngleDeg = 180.0;
      if (dp.tapped)
        hole->threadDepth = safeDepth;
    }

    std::vector<BatchFeature> batch;
    batch.push_back({std::move(sk), nullptr});
    batch.push_back({std::move(hole), [skRaw](Feature& f) {
                       static_cast<HoleFeature&>(f).sketchId = skRaw->GetId();
                     }});
    std::string drillWhy;
    edit.Touch(*doc);
    if (!ExecuteFeatureBatch(state, *doc, std::move(batch),
                             "Drill " + dp.holeName, drillWhy)) {
      edit.Abandon();
      return fail("drilling " + dp.holeName + " failed: " + drillWhy);
    }
    drilled = true;
  }
  if (drilled) {
    RefreshLinks(state, /*notice=*/false, /*follow=*/true);
    flat = FlattenActiveAssembly(state);
    const std::vector<parts::PlacedBody> newPlaced = BuildPlacedBodies(flat);
    stack = parts::TraverseAxis(newPlaced, origin, dir, probeRadius, reach);
  }

  if (!CommitFastenerJoint(state, flat, request, origin, -dir,
                           std::max(*nominal * 0.5, clearanceDrillDia * 0.5),
                           stack, stackEnd, /*ownStep=*/true, fit)) {
    edit.Abandon();
    fit.placed.clear();
    fit.parts.clear();
    fit.occurrence = 0;
    return fit;
  }
  edit.Commit("Fasten " + fit.size);
  return fit;
}

// ---- Stage 4: A row of fasteners (fit_fastener {along}) ---------------------

AlongFastenerFit FitFastenersAlong(AppState& state, const AlongPick& picked,
                                   const FastenerRequest& request) {
  AlongFastenerFit out;
  AlongPick along = picked;
  const auto fail = [&](const std::string& why) -> AlongFastenerFit {
    out.ok = false;
    out.why = why;
    return out;
  };
  const parts::Profile* screwProfile = nullptr;
  if (std::string why;
      !ValidateFastenerRequest(state, request, screwProfile, why))
    return fail(why);

  if (along.edge.IsSet() == along.face.IsSet())
    return fail(along.edge.IsSet()
                    ? "fit_fastener {along} takes `edge` or `face`, not both"
                    : "fit_fastener {along} needs `edge` or `face`");
  if (along.pitchMm.has_value() == along.count.has_value())
    return fail(along.pitchMm.has_value()
                    ? "fit_fastener {along} takes `pitch_mm` or `count`, not "
                      "both"
                    : "fit_fastener {along} requires `pitch_mm` or `count`");
  if (along.pitchMm &&
      (!std::isfinite(*along.pitchMm) || *along.pitchMm <= 0.0))
    return fail("along.pitch_mm must be positive");
  if (along.count && *along.count < 1)
    return fail("along.count must be at least 1");
  if (along.edgeDistanceMm &&
      (!std::isfinite(*along.edgeDistanceMm) || *along.edgeDistanceMm < 0.0))
    return fail("along.edge_distance_mm must be non-negative");
  if (along.endDistanceMm &&
      (!std::isfinite(*along.endDistanceMm) || *along.endDistanceMm < 0.0))
    return fail("along.end_distance_mm must be non-negative");
  if (along.holes.empty())
    return fail("fit_fastener {along} needs `holes`: \"drill\" (drill the row "
                "through every part it crosses) or \"require\" (every part "
                "already has its holes)");
  if (along.holes != "drill" && along.holes != "require")
    return fail("\"" + along.holes +
                "\" is not a valid `holes` mode — accepted: drill, require");
  if (along.holes == "require" && !along.fit.empty())
    return fail("`fit` sizes the holes fit_fastener drills, and with holes "
                "\"require\" it drills none: drop `fit`, or ask for holes "
                "\"drill\"");
  if (along.holes == "drill" && along.fit.empty())
    along.fit = "normal";
  if (along.holes == "drill" && along.fit != "close" && along.fit != "normal" &&
      along.fit != "loose")
    return fail("\"" + along.fit +
                "\" is not a valid `fit` — accepted: close, normal, loose");

  if (request.size.empty())
    return fail("fit_fastener {along} requires `size` (e.g. \"M5\")");
  const std::optional<double> nominal = parts::NominalDiameter(request.size);
  if (!nominal)
    return fail("\"" + request.size + "\" is not a valid thread size");
  std::string why;
  if (!parts::Dimensions(screwProfile->stem, request.size, &why))
    return fail(why);
  // The holes a row would drill, which size its sites even when it drills
  // none (holes "require": the footprint each site must clear).
  const parts::Fit clearanceFitEnum =
      *parts::FitFromName(along.fit.empty() ? "normal" : along.fit);
  const auto holeDiaOpt =
      parts::HoleDiameter(request.size, clearanceFitEnum, 0.0, &why);
  if (!holeDiaOpt)
    return fail(why);
  const double holeDia = *holeDiaOpt;
  const double holeR = holeDia * 0.5;

  // Bearing footprints for clearance checks against edges & openings.
  double headFootR = holeR;
  if (request.washerUnderHead) {
    const auto b =
        BearingOf(FastenerFeature("", request.washer, request.size, 0.0));
    if (!b)
      return fail("washer \"" + request.washer + "\" has no dimensions for " +
                  request.size);
    headFootR = std::max(headFootR, b->radius);
  } else if (const auto b = BearingOf(
                 FastenerFeature("", request.standard, request.size, 10.0))) {
    headFootR = std::max(headFootR, b->radius);
  }
  double farFootR = holeR;
  if (!request.nut.empty()) {
    if (request.washerUnderNut) {
      const auto b =
          BearingOf(FastenerFeature("", request.washer, request.size, 0.0));
      if (!b)
        return fail("washer \"" + request.washer + "\" has no dimensions for " +
                    request.size);
      farFootR = std::max(farFootR, b->radius);
    } else if (const auto b = BearingOf(
                   FastenerFeature("", request.nut, request.size, 0.0))) {
      farFootR = std::max(farFootR, b->radius);
    }
  } else if (request.washerUnderNut) {
    return fail("a washer under the nut needs a nut — ask for one (nut: "
                "\"iso4032\"), or drop the washer.");
  }

  const std::vector<assembly::FlatInstance> flat = FlattenActiveAssembly(state);
  const assembly::FlatInstance* ownerLeaf = FindFlatLeaf(
      flat, along.occurrence, along.innerPath, *state.assembly, why);
  if (ownerLeaf == nullptr)
    return fail(why);
  // Check drillability on the live part document.
  const Document* ownerLiveDoc = PartDocById(state, ownerLeaf->partId);
  if (const std::string nonDrill =
          NonDrillableReason(ownerLiveDoc, ownerLeaf->path);
      along.holes == "drill" && !nonDrill.empty())
    return fail(nonDrill);

  const std::vector<parts::PlacedBody> placed = BuildPlacedBodies(flat);
  const double widest =
      parts::WidestClearance(request.size, nullptr).value_or(*nominal);
  const double probeRadius = std::max(widest * 0.5, holeR);
  const auto range =
      parts::LengthRange(screwProfile->stem, request.size, nullptr);
  const double maxSpan = range ? range->second : 0.0;

  // Candidate sites in `ownerLeaf->part`'s frame (the instance's geometry,
  // before world transform).
  struct CandidateSite {
    glm::dvec3 localPt{0.0};
    glm::dvec3 worldPt{0.0};
  };
  std::vector<CandidateSite> candidates;
  glm::dvec3 localHeadNormal{0.0};
  int panelBodyIdx = -1;
  int panelFaceIdx = -1;
  ElementRef panelFaceRef;
  double headBodyThickness = 0.0;

  const auto makeStations = [&](double spanLen, double endDist,
                                bool userEndDist) -> std::vector<double> {
    std::vector<double> s;
    if (along.count) {
      const int n = *along.count;
      if (n == 1) {
        s.push_back(0.5 * spanLen);
      } else {
        // A span shorter than two end distances: the ends come in by a
        // quarter of the half-span (an eighth of it), so `count` still
        // spreads over the span rather than collapsing to its middle.
        const double effEnd = (!userEndDist && spanLen < 2.0 * endDist)
                                  ? 0.25 * (0.5 * spanLen)
                                  : endDist;
        const double usable = spanLen - 2.0 * effEnd;
        if (usable >= 0.0) {
          for (int k = 0; k < n; k++)
            s.push_back(effEnd + usable * k / (n - 1));
        } else if (!userEndDist) {
          s.push_back(0.5 * spanLen);
        }
      }
      return s;
    }
    const double pitch = *along.pitchMm;
    const double usable = spanLen - 2.0 * endDist;
    if (usable < -1e-6) {
      if (!userEndDist && spanLen > 1e-6)
        s.push_back(0.5 * spanLen);
      return s;
    }
    const int n = static_cast<int>(std::floor(usable / pitch + 1e-6)) + 1;
    const double used = (n - 1) * pitch;
    const double start = 0.5 * (spanLen - used);
    for (int k = 0; k < n; k++)
      s.push_back(start + k * pitch);
    return s;
  };

  const double defaultDist = 2.0 * *nominal;
  const double endDist = along.endDistanceMm.value_or(defaultDist);
  const bool userEdgeDist = along.edgeDistanceMm.has_value();
  const double edgeDist = along.edgeDistanceMm.value_or(defaultDist);

  if (along.edge.IsSet()) {
    int edgeBodyIdx = -1, edgeIdx = -1;
    for (size_t bi = 0; bi < ownerLeaf->part->GetBodies().size(); bi++) {
      const Body& b = ownerLeaf->part->GetBodies()[bi];
      if (b.reference || b.createdBy != along.edge.featureId)
        continue;
      if (const auto idx = b.elementMap.ResolveEdge(along.edge.name)) {
        edgeBodyIdx = static_cast<int>(bi);
        edgeIdx = *idx;
        break;
      }
    }
    if (edgeIdx < 0)
      return fail("edge '" + along.edge.name + "' does not resolve on '" +
                  ownerLeaf->path + "'");
    const Body& body =
        ownerLeaf->part->GetBodies()[static_cast<size_t>(edgeBodyIdx)];
    const std::vector<int> adj = Measure::AdjacentFaceIndices(body, edgeIdx);
    struct CandFace {
      int faceIdx = -1;
      double area = 0.0;
      glm::dvec3 normal{0.0};
      bool hitsSecondPart = false;
    };
    std::vector<CandFace> planarCands;
    for (int fi : adj) {
      glm::dvec3 fo(0.0), fn(0.0), fx(0.0);
      if (!body.shape.FacePlane(fi, fo, fn, fx))
        continue;
      const auto info = Measure::DescribeFaceAt(body, fi);
      if (!info)
        continue;
      CandFace cf{fi, info->area, fn, false};
      if (const auto mid = Measure::SampleEdgeOnFace(body, edgeIdx, fi, 0.5)) {
        const auto sMid = Measure::SampleEdgeOnFace(body, edgeIdx, fi,
                                                    0.5 * mid->totalLengthMm);
        if (sMid) {
          // Probe just inside the edge -- by the screw's radius, or the
          // edge distance if that is less -- for whatever lies under this
          // face: the face that meets a second part is the one to drill.
          const glm::dvec3 pLocal =
              sMid->point + sMid->inward * std::min(edgeDist, 0.5 * *nominal);
          const glm::dvec3 pWorld =
              glm::dvec3(ownerLeaf->world * glm::dvec4(pLocal, 1.0));
          const glm::dvec3 dWorld = glm::normalize(
              glm::dvec3(ownerLeaf->world * glm::dvec4(-fn, 0.0)));
          std::set<uint64_t> occs;
          for (const parts::StackSegment& seg :
               parts::TraverseAxis(placed, pWorld, dWorld, probeRadius,
                                   maxSpan > 0.0 ? maxSpan : 1000.0)) {
            const Document* segDoc = nullptr;
            for (const assembly::FlatInstance& f : flat)
              if (f.rootOccurrenceId == seg.occurrence &&
                  f.partId == seg.partId) {
                segDoc = f.part;
                break;
              }
            if (SoleFastenerOf(segDoc) == nullptr)
              occs.insert(seg.occurrence);
          }
          cf.hitsSecondPart = occs.size() >= 2;
        }
      }
      planarCands.push_back(cf);
    }
    if (planarCands.empty())
      return fail("edge '" + along.edge.name + "' of '" + ownerLeaf->path +
                  "' does not border a flat panel face");
    std::sort(planarCands.begin(), planarCands.end(),
              [](const CandFace& a, const CandFace& b) {
                if (a.hitsSecondPart != b.hitsSecondPart)
                  return a.hitsSecondPart > b.hitsSecondPart;
                return a.area > b.area;
              });
    panelBodyIdx = edgeBodyIdx;
    panelFaceIdx = planarCands.front().faceIdx;
    localHeadNormal = planarCands.front().normal;
    if (const std::string* fn = body.elementMap.NameOf(panelFaceIdx))
      panelFaceRef = ElementRef{body.createdBy, *fn};

    const auto midSample =
        Measure::SampleEdgeOnFace(body, edgeIdx, panelFaceIdx, 0.0);
    if (!midSample)
      return fail("could not sample edge '" + along.edge.name + "'");
    const double edgeLen = midSample->totalLengthMm;
    // Determine effective inward offset: defaults to 2*d, or the centre of the
    // overlap when the overlap under the edge is narrower than 2 * (2*d).
    // Sample multiple stations so a single mid-span cutout does not skew the
    // whole row inward.
    double effEdgeDist = edgeDist;
    if (!userEdgeDist) {
      double inLo = -1.0, inHi = -1.0;
      const glm::dvec3 dWorld = glm::normalize(
          glm::dvec3(ownerLeaf->world * glm::dvec4(-localHeadNormal, 0.0)));
      for (double frac : {0.2, 0.5, 0.8}) {
        const auto smp = Measure::SampleEdgeOnFace(body, edgeIdx, panelFaceIdx,
                                                   frac * edgeLen);
        if (!smp)
          continue;
        double sLo = -1.0, sHi = -1.0;
        for (double probeIn = 0.5; probeIn <= edgeDist * 2.5; probeIn += 1.0) {
          const glm::dvec3 pLocal = smp->point + smp->inward * probeIn;
          const glm::dvec3 pWorld =
              glm::dvec3(ownerLeaf->world * glm::dvec4(pLocal, 1.0));
          const auto segs = parts::TraverseAxis(
              placed, pWorld, dWorld, 0.0, maxSpan > 0.0 ? maxSpan : 1000.0);
          std::set<uint64_t> occs;
          for (const auto& sg : segs) {
            const Document* sgDoc = nullptr;
            for (const assembly::FlatInstance& f : flat)
              if (f.rootOccurrenceId == sg.occurrence &&
                  f.partId == sg.partId) {
                sgDoc = f.part;
                break;
              }
            if (SoleFastenerOf(sgDoc) == nullptr)
              occs.insert(sg.occurrence);
          }
          if (occs.size() >= 2) {
            if (sLo < 0.0)
              sLo = probeIn;
            sHi = probeIn;
          } else if (sHi >= 0.0) {
            break;
          }
        }
        if (sLo >= 0.0) {
          inLo = (inLo < 0.0) ? sLo : std::min(inLo, sLo);
          inHi = (inHi < 0.0) ? sHi : std::max(inHi, sHi);
        }
      }
      if (inLo >= 0.0 && (inHi - inLo) < 2.0 * edgeDist) {
        effEdgeDist = 0.5 * (inLo + inHi);
      }
    }

    for (double s :
         makeStations(edgeLen, endDist, along.endDistanceMm.has_value())) {
      const auto smp =
          Measure::SampleEdgeOnFace(body, edgeIdx, panelFaceIdx, s);
      if (!smp)
        continue;
      const glm::dvec3 lp = smp->point + smp->inward * effEdgeDist;
      const glm::dvec3 wp = glm::dvec3(ownerLeaf->world * glm::dvec4(lp, 1.0));
      candidates.push_back({lp, wp});
    }
  } else {
    for (size_t bi = 0; bi < ownerLeaf->part->GetBodies().size(); bi++) {
      const Body& b = ownerLeaf->part->GetBodies()[bi];
      if (b.reference || b.createdBy != along.face.featureId)
        continue;
      if (const auto idx = b.elementMap.Resolve(along.face.name)) {
        panelBodyIdx = static_cast<int>(bi);
        panelFaceIdx = *idx;
        break;
      }
    }
    if (panelFaceIdx < 0)
      return fail("face '" + along.face.name + "' does not resolve on '" +
                  ownerLeaf->path + "'");
    const Body& body =
        ownerLeaf->part->GetBodies()[static_cast<size_t>(panelBodyIdx)];
    const auto span = Measure::PlanarFaceAxis(body, panelFaceIdx);
    if (!span)
      return fail("face '" + along.face.name + "' on '" + ownerLeaf->path +
                  "' is not planar");
    panelFaceRef = along.face;
    localHeadNormal = span->normal;
    const double faceLen = span->maxS - span->minS;
    const double midW = 0.5 * (span->minW + span->maxW);
    for (double s :
         makeStations(faceLen, endDist, along.endDistanceMm.has_value())) {
      const double absS = span->minS + s;
      const glm::dvec3 lp =
          span->origin + span->longDir * absS + span->perpDir * midW;
      const glm::dvec3 wp = glm::dvec3(ownerLeaf->world * glm::dvec4(lp, 1.0));
      candidates.push_back({lp, wp});
    }
  }

  if (candidates.empty())
    return fail("no candidate fastener sites fit along that span");

  const glm::dvec3 worldDrillDir = glm::normalize(
      glm::dvec3(ownerLeaf->world * glm::dvec4(-localHeadNormal, 0.0)));

  // Evaluate each candidate site.
  struct KeptSite {
    glm::dvec3 localPt{0.0};
    glm::dvec3 worldPt{0.0};
    std::vector<const assembly::FlatInstance*> layerInsts;
    std::vector<parts::StackSegment> layerSegs;
    FastenerFit dryFit;
  };
  std::vector<KeptSite> kept;
  std::vector<std::string> allSharedBy;

  for (const CandidateSite& cand : candidates) {
    const auto skip = [&](const std::string& reason) {
      out.skipped.push_back({cand.worldPt, reason});
    };
    const std::vector<parts::StackSegment> stack = parts::TraverseAxis(
        placed, cand.worldPt, worldDrillDir, probeRadius, 10000.0);
    const bool inOwner =
        std::any_of(stack.begin(), stack.end(), [&](const auto& seg) {
          return seg.partId == ownerLeaf->partId &&
                 seg.occurrence == ownerLeaf->rootOccurrenceId &&
                 seg.enter < 1e-3 && seg.thickness() > 1e-3;
        });
    if (!inOwner) {
      skip("site misses " + ownerLeaf->path + " (over an opening or off face)");
      continue;
    }

    // Clip to maxSpan gap.
    std::vector<parts::StackSegment> jointSegs;
    double reached = -1.0;
    for (const parts::StackSegment& seg : stack) {
      if (maxSpan > 0.0 && reached >= 0.0 && seg.enter - reached > maxSpan)
        break;
      jointSegs.push_back(seg);
      reached = std::max(reached, seg.exit);
    }

    // Group contiguous layers (non-fastener).
    struct SiteLayer {
      const assembly::FlatInstance* inst = nullptr;
      double enter = 0.0, exit = 0.0;
      int segCount = 0;
    };
    std::vector<SiteLayer> siteLayers;
    for (const parts::StackSegment& seg : jointSegs) {
      const assembly::FlatInstance* inst = nullptr;
      for (const assembly::FlatInstance& f : flat)
        if (f.rootOccurrenceId == seg.occurrence && f.partId == seg.partId &&
            f.innerIds == seg.innerIds && f.part != nullptr) {
          inst = &f;
          break;
        }
      if (inst == nullptr || SoleFastenerOf(inst->part) != nullptr)
        continue;
      if (!siteLayers.empty() &&
          siteLayers.back().inst->rootOccurrenceId == inst->rootOccurrenceId &&
          siteLayers.back().inst->innerIds == inst->innerIds &&
          siteLayers.back().inst->partId == inst->partId) {
        siteLayers.back().exit = std::max(siteLayers.back().exit, seg.exit);
        siteLayers.back().segCount++;
      } else {
        siteLayers.push_back({inst, seg.enter, seg.exit, 1});
      }
    }
    if (siteLayers.size() < 2) {
      skip("crosses only " + ownerLeaf->path + " (needs at least two parts)");
      continue;
    }
    if (headBodyThickness <= 0.0)
      headBodyThickness = siteLayers.front().exit - siteLayers.front().enter;

    // Check every layer's boundary/opening clearance +
    // sheet-metal/drillability.
    std::string siteSkip;
    for (size_t li = 0; li < siteLayers.size(); li++) {
      const SiteLayer& sl = siteLayers[li];
      const Document* liveDoc = PartDocById(state, sl.inst->partId);
      if (along.holes == "drill") {
        if (const std::string nd = NonDrillableReason(liveDoc, sl.inst->path);
            !nd.empty()) {
          siteSkip = nd;
          break;
        }
      }
      const glm::dmat4 toInst = glm::inverse(sl.inst->world);
      const glm::dvec3 instOrigin =
          glm::dvec3(toInst * glm::dvec4(cand.worldPt, 1.0));
      const glm::dvec3 instDir =
          glm::normalize(glm::dvec3(toInst * glm::dvec4(worldDrillDir, 0.0)));
      const glm::dvec3 docOrigin =
          assembly::HandedPoint(instOrigin, sl.inst->mirrored);
      const glm::dvec3 docDir =
          glm::normalize(assembly::HandedPoint(instDir, sl.inst->mirrored));

      parts::AxisFaceHit eHit, xHit;
      parts::RayIntervalFaces(liveDoc->GetBodies(), docOrigin, docDir, sl.enter,
                              sl.exit, probeRadius, &eHit, &xHit);
      const bool isSheet =
          liveDoc->SheetMetal().has_value() ||
          std::any_of(liveDoc->GetBodies().begin(), liveDoc->GetBodies().end(),
                      [](const Body& b) { return !b.bends.empty(); });
      if (isSheet && (eHit.isBend || xHit.isBend)) {
        siteSkip = "crosses a sheet-metal bend in " + sl.inst->path;
        break;
      }

      // With holes "require" a layer's own hole on this axis is the joint's
      // hole, not an opening the footprint must clear (measured from beside
      // the axis, its wall read as an edge 0.4 mm away and skipped every
      // site): where it lies is its designer's call, and the through joint
      // each site becomes checks its size and its line.
      if (along.holes == "require") {
        std::vector<parts::PlacedBody> own;
        for (const Body& b : sl.inst->part->GetBodies()) {
          if (b.reference)
            continue;
          parts::PlacedBody pb;
          pb.body = &b;
          pb.world = sl.inst->world;
          pb.part = sl.inst->path;
          pb.partId = sl.inst->partId;
          pb.occurrence = sl.inst->rootOccurrenceId;
          pb.innerIds = sl.inst->innerIds;
          own.push_back(pb);
        }
        const auto bores = parts::BoresOnAxis(own, cand.worldPt, worldDrillDir,
                                              sl.exit + 1.0, *nominal * 0.5);
        if (std::any_of(bores.begin(), bores.end(), [&](const auto& b) {
              return b.enter < sl.exit && b.exit > sl.enter;
            }))
          continue;
      }
      const double reqR =
          (li == 0) ? headFootR
                    : (li + 1 == siteLayers.size() ? farFootR : holeR);
      for (const parts::AxisFaceHit* hit : {&eHit, &xHit}) {
        if (hit->bodyIndex < 0 || hit->faceIndex < 0)
          continue;
        const Body& b =
            liveDoc->GetBodies()[static_cast<size_t>(hit->bodyIndex)];
        const auto clr =
            Measure::FacePointClearance(b, hit->faceIndex, hit->localPoint);
        if (!clr)
          continue;
        if (!clr->inside) {
          siteSkip = "over an opening or outside boundary of " + sl.inst->path;
          break;
        }
        if (clr->clearanceMm < reqR - 1e-3) {
          siteSkip = "in " + sl.inst->path + ", clearance " +
                     Mm(clr->clearanceMm) + " is less than footprint " +
                     Mm(reqR);
          break;
        }
      }
      if (!siteSkip.empty())
        break;
    }
    if (!siteSkip.empty()) {
      skip(siteSkip);
      continue;
    }

    // Dry-run sizing & layer check using Through logic.
    ThroughPick tp;
    tp.occurrence = along.occurrence;
    tp.innerPath = along.innerPath;
    tp.atMm = cand.worldPt;
    tp.direction = worldDrillDir;
    tp.holes = along.holes;
    tp.fit = along.fit;
    FastenerRequest dryReq = request;
    dryReq.dryRun = true;
    const FastenerFit dryFit = FitFastenerThrough(state, tp, dryReq);
    if (!dryFit.ok) {
      skip(dryFit.why);
      continue;
    }

    KeptSite ks;
    ks.localPt = cand.localPt;
    ks.worldPt = cand.worldPt;
    for (const SiteLayer& sl : siteLayers) {
      ks.layerInsts.push_back(sl.inst);
      ks.layerSegs.push_back({sl.inst->path, sl.inst->partId,
                              sl.inst->rootOccurrenceId, sl.enter, sl.exit,
                              sl.inst->innerIds});
      for (const std::string& sh :
           OtherPlacementsOf(flat, sl.inst->partId, sl.inst->rootOccurrenceId,
                             sl.inst->innerIds))
        if (std::find(allSharedBy.begin(), allSharedBy.end(), sh) ==
            allSharedBy.end())
          allSharedBy.push_back(sh);
    }
    ks.dryFit = dryFit;
    kept.push_back(std::move(ks));
  }

  out.sharedBy = std::move(allSharedBy);
  if (kept.empty()) {
    if (request.dryRun) {
      out.ok = true;
      return out;
    }
    std::string msg = "no site along that row cleared the stack";
    if (!out.skipped.empty())
      msg += " (first skipped: " + out.skipped.front().reason + ")";
    return fail(msg);
  }

  if (request.dryRun) {
    out.fits.reserve(kept.size());
    for (const KeptSite& ks : kept)
      out.fits.push_back(ks.dryFit);
    out.ok = true;
    return out;
  }

  if (along.holes == "require") {
    // All layers already have holes: place via FitFastenerThrough per site,
    // as ONE edit -- a later site refused takes the earlier ones back.
    FastenerEdit edit(state);
    for (const KeptSite& ks : kept) {
      ThroughPick tp;
      tp.occurrence = along.occurrence;
      tp.innerPath = along.innerPath;
      tp.atMm = ks.worldPt;
      tp.direction = worldDrillDir;
      tp.holes = "require";
      tp.fit = along.fit;
      FastenerRequest r = request;
      r.dryRun = false;
      FastenerFit f = FitFastenerThrough(state, tp, r);
      if (!f.ok) {
        edit.Abandon();
        out.fits.clear();
        out.locatedBy = 0;
        return fail(f.why);
      }
      if (out.locatedBy == 0 && f.locatedBy != 0)
        out.locatedBy = f.locatedBy;
      out.fits.push_back(std::move(f));
    }
    edit.Commit("Fasten a row of " + request.size);
    out.ok = true;
    return out;
  }

  // Create HolePattern on owner part (meeting face or Frame), copy into each
  // subsequent layer, drill Hole on each, and fill with FitFastenersToPattern.
  // Add HolePattern on the live part.
  Document* ownerDoc = PartDocById(state, ownerLeaf->partId);
  if (ownerDoc == nullptr)
    return fail("owner part disappeared");
  if (const std::string room = readctx::CheckFeatureRoom(*ownerDoc, 3);
      !room.empty())
    return fail(room);

  // Determine the owner part's meeting face (exit face of first layer along
  // worldDrillDir).
  const glm::dmat4 toOwnerInst = glm::inverse(ownerLeaf->world);
  const glm::dvec3 ownerInstOrigin =
      glm::dvec3(toOwnerInst * glm::dvec4(kept.front().worldPt, 1.0));
  const glm::dvec3 ownerInstDir =
      glm::normalize(glm::dvec3(toOwnerInst * glm::dvec4(worldDrillDir, 0.0)));
  const glm::dvec3 ownerDocOrigin =
      assembly::HandedPoint(ownerInstOrigin, ownerLeaf->mirrored);
  const glm::dvec3 ownerDocDir =
      glm::normalize(assembly::HandedPoint(ownerInstDir, ownerLeaf->mirrored));
  parts::AxisFaceHit ownerEntryHit, ownerExitHit;
  parts::RayIntervalFaces(ownerDoc->GetBodies(), ownerDocOrigin, ownerDocDir,
                          0.0, headBodyThickness, probeRadius, &ownerEntryHit,
                          &ownerExitHit);

  // Align the joint frame's +X with the row direction so straight-row sites
  // lie on v = 0 (symmetric under copy's v -> -v).
  std::vector<glm::dvec3> docSites;
  docSites.reserve(kept.size());
  for (const KeptSite& ks : kept) {
    const glm::dvec3 il = glm::dvec3(toOwnerInst * glm::dvec4(ks.worldPt, 1.0));
    docSites.push_back(assembly::HandedPoint(il, ownerLeaf->mirrored));
  }
  glm::dvec3 rowX(1.0, 0.0, 0.0);
  if (docSites.size() >= 2) {
    const glm::dvec3 span = docSites.back() - docSites.front();
    const glm::dvec3 proj = span - ownerDocDir * glm::dot(span, ownerDocDir);
    if (glm::length(proj) > 1e-6)
      rowX = glm::normalize(proj);
  }

  // The pattern, its copies, their holes and the fasteners: ONE edit.
  FastenerEdit edit(state);
  const auto rollbackAll = [&] { edit.Abandon(); };

  std::vector<BatchFeature> ownerBatch;
  const std::string patBaseName =
      request.size + " row " + std::to_string(ownerDoc->FeatureCount() + 1);
  auto ownerPat = std::make_unique<HolePatternFeature>(patBaseName);
  glm::dmat4 anchorFrame(1.0);
  bool ownerUsesFace = false;
  if (ownerExitHit.planar && !ownerExitHit.elementName.empty() &&
      ownerExitHit.createdBy != 0) {
    for (const Body& b : ownerDoc->GetBodies()) {
      if (b.createdBy != ownerExitHit.createdBy)
        continue;
      uint64_t splitBy = 0;
      if (const auto idx = assembly::FollowedFace(
              b.elementMap, ownerExitHit.elementName, &splitBy)) {
        if (const auto jf = datumframe::JointFaceFrame(b.shape, *idx)) {
          ownerPat->face =
              ElementRef{ownerExitHit.createdBy, ownerExitHit.elementName};
          anchorFrame = *jf;
          ownerUsesFace = true;
        }
      }
      break;
    }
  }
  FrameFeature* ownerFrameRaw = nullptr;
  if (!ownerUsesFace) {
    auto fr = std::make_unique<FrameFeature>(patBaseName + " frame",
                                             FrameKind::Explicit);
    const glm::dvec3 pExit = docSites.front() + ownerDocDir * headBodyThickness;
    fr->origin[0] = pExit.x;
    fr->origin[1] = pExit.y;
    fr->origin[2] = pExit.z;
    fr->zAxis = ownerDocDir;
    fr->xAxis = rowX;
    ownerFrameRaw = fr.get();
    anchorFrame[0] = glm::dvec4(rowX, 0.0);
    anchorFrame[2] = glm::dvec4(ownerDocDir, 0.0);
    anchorFrame[1] =
        glm::dvec4(glm::normalize(glm::cross(ownerDocDir, rowX)), 0.0);
    anchorFrame[3] = glm::dvec4(pExit, 1.0);
    ownerBatch.push_back({std::move(fr), nullptr});
  }

  // Position joint frame origin at docSites[0] projected onto anchor plane,
  // rotated so joint X aligns with rowX.
  const glm::dvec3 axX(anchorFrame[0]), axY(anchorFrame[1]),
      axO(anchorFrame[3]);
  const glm::dvec3 d0 = docSites.front() - axO;
  ownerPat->origin[0] = glm::dot(d0, axX);
  ownerPat->origin[1] = glm::dot(d0, axY);
  const glm::dvec3 rowProj =
      rowX -
      glm::dvec3(anchorFrame[2]) * glm::dot(rowX, glm::dvec3(anchorFrame[2]));
  const double rotRad =
      std::atan2(glm::dot(rowProj, axY), glm::dot(rowProj, axX));
  ownerPat->rotationDeg = ExprValue(glm::degrees(rotRad));
  ownerPat->thread = request.size;

  const glm::dvec3 jOrigin =
      axO + axX * ownerPat->origin[0] + axY * ownerPat->origin[1];
  const glm::dvec3 jX =
      glm::normalize(axX * std::cos(rotRad) + axY * std::sin(rotRad));
  const glm::dvec3 jY =
      glm::normalize(glm::cross(glm::dvec3(anchorFrame[2]), jX));
  for (const glm::dvec3& ds : docSites) {
    const glm::dvec3 rel = ds - jOrigin;
    ownerPat->points.emplace_back(glm::dot(rel, jX), glm::dot(rel, jY));
  }
  ownerPat->pointExprs.assign(ownerPat->points.size(), Vec2Exprs{});
  HolePatternFeature* ownerPatRaw = ownerPat.get();

  const bool ownerSingleBody =
      std::count_if(ownerDoc->GetBodies().begin(), ownerDoc->GetBodies().end(),
                    [](const Body& b) { return !b.reference; }) == 1;
  const bool ownerThrough =
      ownerSingleBody &&
      !HasMaterialPastExit(*ownerDoc, ownerDocOrigin, ownerDocDir,
                           headBodyThickness, probeRadius);
  auto ownerHole = std::make_unique<HoleFeature>(
      patBaseName + " holes", 0, HoleKind::Simple, holeDia, headBodyThickness);
  ownerHole->fitKind = along.fit;
  ownerHole->through = ownerThrough;
  if (!ownerThrough)
    ownerHole->pointAngleDeg = 180.0;
  const std::string ownerHoleName = ownerHole->GetName();

  ownerBatch.push_back({std::move(ownerPat), [ownerFrameRaw](Feature& f) {
                          if (ownerFrameRaw != nullptr)
                            static_cast<HolePatternFeature&>(f).frameId =
                                ownerFrameRaw->GetId();
                        }});
  ownerBatch.push_back({std::move(ownerHole), [ownerPatRaw](Feature& f) {
                          static_cast<HoleFeature&>(f).patternId =
                              ownerPatRaw->GetId();
                        }});
  edit.Touch(*ownerDoc);
  if (!ExecuteFeatureBatch(state, *ownerDoc, std::move(ownerBatch),
                           "Row pattern " + patBaseName, why)) {
    rollbackAll();
    return fail("creating hole pattern on " + ownerLeaf->path +
                " failed: " + why);
  }
  const uint64_t ownerPatId = ownerPatRaw->GetId();
  out.holesCut.push_back(ownerLeaf->path + ": " + ownerHoleName);
  out.patternId = ownerPatId;

  // World joint frame of the owner pattern.
  const glm::dvec3 worldJOrigin = glm::dvec3(
      ownerLeaf->world *
      glm::dvec4(assembly::HandedPoint(jOrigin, ownerLeaf->mirrored), 1.0));
  const glm::dvec3 worldJX = glm::normalize(glm::dvec3(
      ownerLeaf->world *
      glm::dvec4(assembly::HandedPoint(jX, ownerLeaf->mirrored), 0.0)));

  // Copy into every other layer ANY kept site crosses (deduplicated by
  // partId): a row across two brackets drills both, each from the first
  // site that crosses it -- its depth, and whether it is that site's last
  // layer (tapped), are that site's.
  struct LayerAt {
    const assembly::FlatInstance* inst = nullptr;
    const KeptSite* site = nullptr;
    size_t index = 0; // in site->layerInsts
  };
  std::vector<LayerAt> layersToCopy;
  std::set<uint64_t> copiedParts{ownerLeaf->partId};
  for (const KeptSite& ks : kept)
    for (size_t li = 1; li < ks.layerInsts.size(); li++)
      if (copiedParts.insert(ks.layerInsts[li]->partId).second)
        layersToCopy.push_back({ks.layerInsts[li], &ks, li});
  for (const LayerAt& layer : layersToCopy) {
    const assembly::FlatInstance* inst = layer.inst;
    const KeptSite& site = *layer.site;
    const size_t li = layer.index;
    // Edit the live part document when copying the pattern.
    Document* docK = PartDocById(state, inst->partId);
    if (docK == nullptr) {
      rollbackAll();
      return fail("layer part '" + inst->path + "' not loaded");
    }
    if (const std::string room = readctx::CheckFeatureRoom(*docK, 3);
        !room.empty()) {
      rollbackAll();
      return fail(room);
    }

    const parts::StackSegment& segK = site.layerSegs[li];
    const glm::dmat4 toK = glm::inverse(inst->world);
    const glm::dvec3 kPt = assembly::HandedPoint(
        glm::dvec3(toK * glm::dvec4(worldJOrigin, 1.0)), inst->mirrored);
    const glm::dvec3 kDrillDir = glm::normalize(assembly::HandedPoint(
        glm::dvec3(toK * glm::dvec4(worldDrillDir, 0.0)), inst->mirrored));
    const glm::dvec3 kRowX = glm::normalize(assembly::HandedPoint(
        glm::dvec3(toK * glm::dvec4(worldJX, 0.0)), inst->mirrored));
    const glm::dvec3 kSite0 = assembly::HandedPoint(
        glm::dvec3(toK * glm::dvec4(site.worldPt, 1.0)), inst->mirrored);

    parts::AxisFaceHit kEntryHit, kExitHit;
    parts::RayIntervalFaces(docK->GetBodies(), kSite0, kDrillDir, segK.enter,
                            segK.exit, probeRadius, &kEntryHit, &kExitHit);

    const std::string copyName =
        patBaseName + " copy " + std::to_string(docK->FeatureCount() + 1);
    auto copyPat = std::make_unique<HolePatternFeature>(copyName);
    copyPat->facing = HolePatternFeature::Facing::Opposed;
    std::vector<BatchFeature> kBatch;

    glm::dmat4 kAnchor(1.0);
    bool kUsesFace = false;
    if (kEntryHit.planar && !kEntryHit.elementName.empty() &&
        kEntryHit.createdBy != 0) {
      for (const Body& b : docK->GetBodies()) {
        if (b.createdBy != kEntryHit.createdBy)
          continue;
        uint64_t splitBy = 0;
        if (const auto idx = assembly::FollowedFace(
                b.elementMap, kEntryHit.elementName, &splitBy)) {
          if (const auto jf = datumframe::JointFaceFrame(b.shape, *idx)) {
            copyPat->face =
                ElementRef{kEntryHit.createdBy, kEntryHit.elementName};
            kAnchor = *jf;
            kUsesFace = true;
          }
        }
        break;
      }
    }
    FrameFeature* kFrameRaw = nullptr;
    if (!kUsesFace) {
      auto fr = std::make_unique<FrameFeature>(copyName + " frame",
                                               FrameKind::Explicit);
      const glm::dvec3 pAt = kSite0 + kDrillDir * segK.enter;
      fr->origin[0] = pAt.x;
      fr->origin[1] = pAt.y;
      fr->origin[2] = pAt.z;
      fr->zAxis = -kDrillDir;
      fr->xAxis = kRowX;
      kFrameRaw = fr.get();
      kAnchor[0] = glm::dvec4(kRowX, 0.0);
      kAnchor[2] = glm::dvec4(-kDrillDir, 0.0);
      kAnchor[1] =
          glm::dvec4(glm::normalize(glm::cross(-kDrillDir, kRowX)), 0.0);
      kAnchor[3] = glm::dvec4(pAt, 1.0);
      kBatch.push_back({std::move(fr), nullptr});
    }

    const glm::dvec3 kaX(kAnchor[0]), kaY(kAnchor[1]), kaZ(kAnchor[2]),
        kaO(kAnchor[3]);
    const glm::dvec3 kd = kPt - kaO;
    copyPat->origin[0] = glm::dot(kd, kaX);
    copyPat->origin[1] = glm::dot(kd, kaY);
    const glm::dvec3 kxProj = kRowX - kaZ * glm::dot(kRowX, kaZ);
    const double kRot =
        std::atan2(glm::dot(kxProj, kaY), glm::dot(kxProj, kaX));
    copyPat->rotationDeg = ExprValue(glm::degrees(kRot));

    copyPat->copy = true;
    copyPat->sourcePart = ownerLeaf->partId;
    copyPat->sourcePattern = ownerPatId;
    for (const PartSlot& slot : state.parts) {
      if (slot.id == ownerLeaf->partId) {
        copyPat->sourceName = slot.name;
        break;
      }
    }
    if (copyPat->sourceName.empty())
      copyPat->sourceName = ownerLeaf->path;
    if (const std::string pWhy =
            derived::TakePatternSnapshot(*copyPat, *ownerDoc);
        !pWhy.empty()) {
      rollbackAll();
      return fail("copying pattern into " + inst->path + " failed: " + pWhy);
    }
    HolePatternFeature* copyPatRaw = copyPat.get();

    const bool isLast = (li + 1 == site.layerInsts.size());
    const bool kTapped = isLast && request.nut.empty();
    const bool kSingleBody =
        std::count_if(docK->GetBodies().begin(), docK->GetBodies().end(),
                      [](const Body& b) { return !b.reference; }) == 1;
    const bool kThrough =
        kSingleBody &&
        !HasMaterialPastExit(*docK, kSite0, kDrillDir, segK.exit, probeRadius);
    const double kDepth = segK.exit - segK.enter;
    auto kHole = std::make_unique<HoleFeature>(
        copyName + " holes", 0, HoleKind::Simple, holeDia, kDepth);
    kHole->fitKind = kTapped ? "tapped" : along.fit;
    kHole->through = kThrough;
    if (!kThrough) {
      kHole->pointAngleDeg = 180.0;
      if (kTapped)
        kHole->threadDepth = kDepth;
    }
    const std::string kHoleName = kHole->GetName();

    kBatch.push_back({std::move(copyPat), [kFrameRaw](Feature& f) {
                        if (kFrameRaw != nullptr)
                          static_cast<HolePatternFeature&>(f).frameId =
                              kFrameRaw->GetId();
                      }});
    kBatch.push_back({std::move(kHole), [copyPatRaw](Feature& f) {
                        static_cast<HoleFeature&>(f).patternId =
                            copyPatRaw->GetId();
                      }});
    edit.Touch(*docK);
    if (!ExecuteFeatureBatch(state, *docK, std::move(kBatch),
                             "Copy row pattern " + copyName, why)) {
      rollbackAll();
      return fail("drilling copied pattern in " + inst->path +
                  " failed: " + why);
    }
    out.holesCut.push_back(inst->path + ": " + kHoleName);
  }

  RefreshLinks(state, /*notice=*/false, /*follow=*/true);

  FastenerRequest patReq = request;
  patReq.dryRun = false;
  patReq.farEnd = {};
  const PatternFastenerFit pf = FitFastenersToPattern(
      state, {ownerLeaf->rootOccurrenceId, ownerLeaf->innerIds, ownerPatId},
      patReq);
  if (!pf.ok) {
    rollbackAll();
    out.holesCut.clear();
    out.patternId = 0;
    return fail(pf.why);
  }
  edit.Commit("Fasten a row of " + request.size);
  out.pattern = pf.label;
  out.fits = pf.fits;
  out.locatedBy = pf.locatedBy;
  out.ok = true;
  return out;
}

namespace testing {
void FailFastenerPlacementAfter(int pieces) { g_failPlacementAfter = pieces; }
} // namespace testing

} // namespace ui
