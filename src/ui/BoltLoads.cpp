// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/BoltLoads.h"

#include "cad/CADMaterials.h"
#include "core/AssemblySolve.h"
#include "core/features/FastenerFeature.h"
#include "core/fem/FemSolver.h"
#include "core/fem/FemStudy.h"
#include "core/fem/SimDocument.h"
#include "core/fem/SimMigration.h"
#include "core/parts/AxisStack.h"
#include "core/parts/FastenerProfile.h"
#include "core/parts/FastenerTable.h"
#include "ui/AppActionsInternal.h" // SlotSim
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/SimRunActions.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <numbers>
#include <set>

// What a bolt carries, in an assembly
// (docs/parts/README.md#what-a-bolt-carries). The joint is derived from the
// stack the screw stands in -- its layers, washers, nut or tapped part, each
// layer's material and hole -- as check_fasteners derives the joint's
// length (ui::CheckFasteners), so the two read one assembly the same way.

namespace ui {

namespace {

struct LayerMaterial {
  double youngMPa = 0.0;
  double yieldMPa = 0.0;
  std::string why;
};

LayerMaterial MaterialOfSlug(const std::string& slug) {
  LayerMaterial out;
  if (slug.empty()) {
    out.why = "it has no material";
    return out;
  }
  CADMaterials::MaterialType type;
  if (!CADMaterials::MaterialLibrary::TryMaterialTypeFromString(slug, type)) {
    out.why = "its material '" + slug + "' is not in the library";
    return out;
  }
  const auto& m = CADMaterials::MaterialLibrary::GetMaterial(type);
  out.youngMPa = m.youngGPa * 1000.0;
  out.yieldMPa = m.yieldMPa;
  if (out.youngMPa <= 0.0 || out.yieldMPa <= 0.0)
    out.why = "its material '" + slug + "' has no " +
              (out.youngMPa <= 0.0 ? "modulus" : "yield strength");
  return out;
}

// A leaf's material: the placement's, else its first solid body's.
std::string SlugOf(const assembly::FlatInstance& inst) {
  if (!inst.material.empty())
    return inst.material;
  if (inst.part != nullptr)
    for (const Body& b : inst.part->GetBodies())
      if (!b.reference)
        return b.material;
  return {};
}

// One structural layer or washer of a joint, in stack order.
struct JointLayer {
  uint64_t occurrence = 0;
  uint64_t partId = 0;
  std::vector<uint64_t> innerIds;
  std::string name;
  size_t leaf = 0; // index into the flattened leaves
  double enter = 0.0, exit = 0.0, material = 0.0;
  bool hardware = false;
};

// The derived joint of one screw.
struct DerivedJoint {
  std::string why;
  parts::BoltJointInput input;
  std::vector<JointLayer> layers; // structural and washers, head to tip
  std::vector<size_t> structural; // indices into `layers`
  glm::dvec3 origin{0.0}, axis{0.0, 0.0, 1.0};
  // The nut's placement (0: the screw threads into its last layer).
  uint64_t nutOccurrence = 0;
};

} // namespace

// Derives every structural layer, washer and the nut or tapped layer of the
// screw `screwLeaf`, and fills the joint's numbers (no load).
static DerivedJoint DeriveJoint(const AssemblyDocument& asmDoc,
                                const std::vector<assembly::FlatInstance>& flat,
                                const std::vector<parts::PlacedBody>& all,
                                const std::vector<size_t>& owner,
                                size_t screwLeaf) {
  DerivedJoint out;
  const assembly::FlatInstance& leaf = flat[screwLeaf];
  const FastenerFeature* screw = SoleFastenerOf(leaf.part);
  const parts::Profile* profile =
      screw ? parts::ProfileFor(screw->standard) : nullptr;
  if (screw == nullptr || profile == nullptr ||
      profile->kind != parts::Kind::Screw) {
    out.why = "is not a screw";
    return out;
  }
  std::string why;
  const auto thread = parts::MetricThread(screw->size, &why);
  if (!thread) {
    out.why = "its thread is not one the check reads: " + why;
    return out;
  }
  parts::BoltJointInput& in = out.input;
  in.thread = *thread;
  if (screw->propertyClass.empty()) {
    in.classWhy = "'" + screw->Designation() +
                  "' has no property class (place it with property_class)";
  } else if (const auto c =
                 parts::ClassFor(screw->propertyClass, screw->size, &why)) {
    in.cls = *c;
  } else {
    in.classWhy = why;
  }
  in.boltYoungMPa = MaterialOfSlug(SlugOf(leaf)).youngMPa;
  in.screwLength = screw->length;
  in.plainLength =
      profile->partlyThreaded
          ? screw->length - parts::ThreadLengthB(thread->d, screw->length)
          : 0.0;
  if (const auto b = BearingOf(*screw))
    in.headBearing = 2.0 * b->radius;
  if (const Occurrence* occ = asmDoc.FindById(leaf.rootOccurrenceId);
      occ != nullptr && leaf.innerIds.empty()) {
    in.preloadN = occ->tightening.preloadN;
    in.torqueNm = occ->tightening.torqueNm;
    in.friction = occ->tightening.friction;
  }

  const glm::dvec3 origin(leaf.world * glm::dvec4(0.0, 0.0, 0.0, 1.0));
  const glm::dvec3 axis =
      glm::normalize(glm::dvec3(leaf.world * glm::dvec4(0.0, 0.0, 1.0, 0.0)));
  out.origin = origin;
  out.axis = axis;
  std::vector<parts::PlacedBody> others;
  for (size_t b = 0; b < all.size(); b++)
    if (owner[b] != screwLeaf)
      others.push_back(all[b]);
  const std::optional<double> loose =
      parts::WidestClearance(screw->size, nullptr);
  const double probe = loose ? *loose * 0.5 : thread->d * 0.5;
  constexpr double kReach = 10000.0;
  const std::vector<parts::StackSegment> stack =
      parts::TraverseAxis(others, origin, axis, probe, kReach);
  if (stack.empty()) {
    out.why = "spans nothing";
    return out;
  }
  const std::vector<parts::StackSegment> onAxis =
      parts::TraverseAxis(others, origin, axis, 0.0, kReach);
  // Whose segment: the leaf it came from, and the fastener it is, if one.
  const auto leafOf = [&](const parts::StackSegment& seg) -> size_t {
    for (size_t b = 0; b < all.size(); b++)
      if (all[b].occurrence == seg.occurrence && all[b].partId == seg.partId &&
          all[b].innerIds == seg.innerIds)
        return owner[b];
    return flat.size();
  };
  const auto riderOf =
      [&](const parts::StackSegment& seg) -> const parts::Profile* {
    const size_t l = leafOf(seg);
    if (l >= flat.size())
      return nullptr;
    const FastenerFeature* f = SoleFastenerOf(flat[l].part);
    return f ? parts::ProfileFor(f->standard) : nullptr;
  };
  // Its nut: the first along the axis (ui::CheckFasteners' rule).
  double nutEnds = 0.0;
  const FastenerFeature* nut = nullptr;
  for (const parts::StackSegment& seg : stack) {
    const parts::Profile* r = riderOf(seg);
    if (r == nullptr || r->kind != parts::Kind::Nut)
      continue;
    nutEnds = seg.exit;
    nut = SoleFastenerOf(flat[leafOf(seg)].part);
    out.nutOccurrence = flat[leafOf(seg)].rootOccurrenceId;
    break;
  }
  const double threadEnds =
      parts::ThreadEndAlong(others, origin, axis, screw->size);
  const auto range = parts::LengthRange(profile->stem, screw->size, nullptr);
  const parts::JointExtent extent = parts::JointEnd(
      stack, onAxis, nutEnds, threadEnds, range ? range->second : 0.0);
  if (nut != nullptr)
    if (const auto b = BearingOf(*nut))
      in.nutBearing = 2.0 * b->radius;

  // The layers: every segment in the joint but the nut, merged per
  // placement where one runs on (two bodies of a part, two walls of a tube
  // with nothing between them that is not air).
  for (const parts::StackSegment& seg : stack) {
    if (seg.enter >= extent.end - 1e-3)
      break;
    const parts::Profile* r = riderOf(seg);
    if (r != nullptr && r->kind != parts::Kind::Washer)
      continue; // the nut, or another screw crossing
    const size_t l = leafOf(seg);
    if (l >= flat.size())
      continue;
    const double exit = std::min(seg.exit, extent.end);
    if (!out.layers.empty()) {
      JointLayer& last = out.layers.back();
      if (last.occurrence == seg.occurrence && last.partId == seg.partId &&
          last.innerIds == seg.innerIds) {
        last.exit = exit;
        last.material += exit - seg.enter;
        continue;
      }
    }
    JointLayer layer;
    layer.occurrence = seg.occurrence;
    layer.partId = seg.partId;
    layer.innerIds = seg.innerIds;
    layer.name = flat[l].path.empty() ? seg.part : flat[l].path;
    layer.leaf = l;
    layer.enter = seg.enter;
    layer.exit = exit;
    layer.material = exit - seg.enter;
    layer.hardware = r != nullptr;
    out.layers.push_back(layer);
  }
  for (size_t i = 0; i < out.layers.size(); i++)
    if (!out.layers[i].hardware)
      out.structural.push_back(i);
  if (out.structural.empty()) {
    out.why = "clamps no part";
    return out;
  }

  // Each layer's hole and the edge round it.
  std::vector<parts::PlacedBody> layerBodies;
  for (const JointLayer& l : out.layers)
    for (size_t b = 0; b < all.size(); b++)
      if (owner[b] == l.leaf)
        layerBodies.push_back(all[b]);
  const std::vector<parts::BoreOnAxis> bores = parts::BoresOnAxis(
      layerBodies, origin, axis, screw->length, thread->d * 0.5);
  const auto boreOf = [&](const JointLayer& l) -> const parts::BoreOnAxis* {
    for (const parts::BoreOnAxis& b : bores)
      if (b.occurrence == l.occurrence && b.partId == l.partId)
        return &b;
    return nullptr;
  };
  // In-plane directions round the axis.
  const glm::dvec3 e1 = glm::normalize(
      std::abs(axis.x) < 0.9 ? glm::cross(axis, glm::dvec3(1, 0, 0))
                             : glm::cross(axis, glm::dvec3(0, 1, 0)));
  const glm::dvec3 e2 = glm::cross(axis, e1);
  constexpr int kEdgeRays = 24;

  const bool tappedJoint = nut == nullptr;
  for (size_t k = 0; k < out.layers.size(); k++) {
    const JointLayer& l = out.layers[k];
    parts::BoltJointInput::Layer layer;
    layer.name = l.name;
    layer.enter = l.enter;
    layer.thickness = l.material;
    layer.hardware = l.hardware;
    const LayerMaterial mat = MaterialOfSlug(SlugOf(flat[l.leaf]));
    layer.youngMPa = mat.youngMPa;
    layer.yieldMPa = mat.yieldMPa;
    layer.materialWhy = mat.why;
    const bool last = !l.hardware && k == out.structural.back();
    if (tappedJoint && last) {
      layer.tapped = true;
      layer.engaged =
          std::clamp(screw->length - l.enter, 0.0, std::max(l.material, 0.0));
    }
    if (const parts::BoreOnAxis* b = boreOf(l))
      layer.bore = b->diameter;
    if (!l.hardware) {
      std::vector<parts::PlacedBody> own;
      for (size_t b = 0; b < all.size(); b++)
        if (owner[b] == l.leaf)
          own.push_back(all[b]);
      const glm::dvec3 at =
          origin + axis * (l.enter + 0.5 * (l.exit - l.enter));
      std::optional<double> least;
      for (int r = 0; r < kEdgeRays; r++) {
        const double a = 2.0 * std::numbers::pi * r / kEdgeRays;
        const glm::dvec3 dir = std::cos(a) * e1 + std::sin(a) * e2;
        const auto segs = parts::TraverseAxis(own, at, dir, 0.0, kReach);
        if (segs.empty())
          continue;
        least = std::min(least.value_or(segs.front().exit), segs.front().exit);
      }
      layer.edgeDistance = least;
    }
    in.layers.push_back(layer);
  }
  // The hole under the head's bearing face: the first layer's.
  if (!in.layers.empty() && in.layers.front().bore)
    in.headHole = *in.layers.front().bore;
  return out;
}

// Every visible solid body of the flattened assembly, with the leaf it is
// placed by.
static void PlacedBodiesOf(const std::vector<assembly::FlatInstance>& flat,
                           std::vector<parts::PlacedBody>& all,
                           std::vector<size_t>& owner) {
  for (size_t i = 0; i < flat.size(); i++) {
    if (flat[i].part == nullptr || !flat[i].visible)
      continue;
    for (const Body& body : flat[i].part->GetBodies()) {
      if (body.reference)
        continue;
      parts::PlacedBody pb;
      pb.body = &body;
      pb.world = flat[i].world;
      pb.part = flat[i].path.empty() ? body.name : flat[i].path;
      pb.partId = flat[i].partId;
      pb.occurrence = flat[i].rootOccurrenceId;
      pb.innerIds = flat[i].innerIds;
      all.push_back(pb);
      owner.push_back(i);
    }
  }
}

// The top-level placement of a screw, as a leaf of `flat`.
static std::optional<size_t>
ScrewLeafOf(const std::vector<assembly::FlatInstance>& flat, uint64_t occ) {
  for (size_t i = 0; i < flat.size(); i++)
    if (flat[i].rootOccurrenceId == occ && flat[i].innerIds.empty()) {
      const FastenerFeature* f = SoleFastenerOf(flat[i].part);
      const parts::Profile* p = f ? parts::ProfileFor(f->standard) : nullptr;
      if (p != nullptr && p->kind == parts::Kind::Screw)
        return i;
      return std::nullopt;
    }
  return std::nullopt;
}

fem::PreloadedBolt
PreloadedBoltOf(const AssemblyDocument& asmDoc,
                const std::vector<assembly::FlatInstance>& flat,
                uint64_t screwOccurrence) {
  fem::PreloadedBolt out;
  const auto leaf = ScrewLeafOf(flat, screwOccurrence);
  if (!leaf) {
    out.why = "is not a placed screw (a preload is a screw's)";
    return out;
  }
  const FastenerFeature* screw = SoleFastenerOf(flat[*leaf].part);
  out.name = screw->Designation();
  std::vector<parts::PlacedBody> all;
  std::vector<size_t> owner;
  PlacedBodiesOf(flat, all, owner);
  const DerivedJoint joint = DeriveJoint(asmDoc, flat, all, owner, *leaf);
  if (!joint.why.empty()) {
    out.why = joint.why;
    return out;
  }
  const auto bearing = BearingOf(*screw);
  if (bearing && bearing->sunk > 0.0) {
    out.why = "has a countersunk head, which bears on its cone; a preload "
              "is modelled on flat bearing faces";
    return out;
  }
  if (joint.structural.size() == 1 && joint.nutOccurrence == 0) {
    out.why = "threads into the one part it passes, so it clamps nothing";
    return out;
  }
  const parts::BoltJointInput& in = joint.input;
  const parts::BoltJointResult res = parts::EvaluateBoltJoint(in);
  if (!(res.boltStiffness > 0.0)) {
    out.why = in.boltYoungMPa > 0.0
                  ? "has no grip to be stiff over"
                  : "has no material with a modulus, so no stiffness";
    return out;
  }
  out.origin = joint.origin;
  out.axis = joint.axis;
  out.stiffnessNmm = res.boltStiffness;
  out.gripMm = res.grip;
  out.preloadN = res.preloadN;
  out.preloadBasis = res.preloadBasis;
  out.hardware.push_back(screwOccurrence);
  if (joint.nutOccurrence != 0)
    out.hardware.push_back(joint.nutOccurrence);
  const auto washerRadius = [&](const JointLayer& l) -> std::optional<double> {
    const FastenerFeature* w = SoleFastenerOf(flat[l.leaf].part);
    if (w == nullptr)
      return std::nullopt;
    const auto b = BearingOf(*w);
    return b ? std::optional<double>(b->radius) : std::nullopt;
  };
  for (const JointLayer& l : joint.layers)
    if (l.hardware)
      out.hardware.push_back(l.occurrence);
  // The head's side: under a washer, the washer's outside bears.
  const size_t first = joint.structural.front();
  const JointLayer& top = joint.layers[first];
  out.headOccurrence = top.occurrence;
  out.headAtMm = top.enter;
  out.headRadiusMm = 0.5 * in.headBearing;
  if (first > 0)
    if (const auto r = washerRadius(joint.layers[first - 1]))
      out.headRadiusMm = *r;
  if (!(out.headRadiusMm > 0.0)) {
    out.why = "has no bearing diameter under its head in the tables";
    return out;
  }
  // The nut's side, or the thread's.
  const size_t last = joint.structural.back();
  const JointLayer& bottom = joint.layers[last];
  const parts::BoltJointInput::Layer& lastIn = in.layers[last];
  out.nutOccurrence = bottom.occurrence;
  if (lastIn.tapped) {
    out.tapped = true;
    out.threadFromMm = bottom.enter;
    out.threadToMm = bottom.enter + lastIn.engaged;
    out.boreRadiusMm = 0.5 * lastIn.bore.value_or(in.thread.d);
    if (!(lastIn.engaged > 0.0)) {
      out.why = "engages no thread in '" + bottom.name + "'";
      return out;
    }
  } else {
    out.nutAtMm = bottom.exit;
    out.nutRadiusMm = 0.5 * in.nutBearing;
    if (last + 1 < joint.layers.size())
      if (const auto r = washerRadius(joint.layers[last + 1]))
        out.nutRadiusMm = *r;
    if (!(out.nutRadiusMm > 0.0)) {
      out.why = "has no bearing diameter under its nut in the tables";
      return out;
    }
  }
  return out;
}

using FemResults_Interface = fem::FemResults::InterfaceForce;
using InterfaceMap =
    std::map<std::pair<uint64_t, uint64_t>, FemResults_Interface>;

// The interface forces of the study's load case, keyed on the two
// occurrences (the lower id first), refused when the result is not one
// they can be read off honestly: missing, stale, not a linear static solve
// of a bonded group, or solved before interface forces were kept.
using BoltForceMap = std::map<uint64_t, fem::FemResults::BoltForce>;

static std::optional<InterfaceMap>
StudyInterfaces(AppState& state, const StudyBoltLoads& want,
                BoltLoadReport& report, BoltForceMap& bolts, std::string* why) {
  const auto refuse = [&](const std::string& w) -> std::optional<InterfaceMap> {
    if (why)
      *why = w;
    return std::nullopt;
  };
  const uint64_t docId = state.parts[state.activePart].id;
  std::vector<const fem::SimDocument*> sims;
  for (size_t k : SimulationSlotsFor(state, docId))
    sims.push_back(SlotSim(state, k));
  const fem::SimDocument* sim =
      fem::SimulationHoldingStudy(sims, docId, want.study);
  const fem::Study* st = sim ? sim->FindStudy(want.study) : nullptr;
  if (st == nullptr)
    return refuse("no simulation of this assembly holds study " +
                  std::to_string(want.study) + " (see list_studies)");
  report.study = st->name;
  if (st->type != fem::AnalysisType::Static || st->IsBeam())
    return refuse("study '" + st->name +
                  "' is not a solid static study: interface forces are read "
                  "off a linear static solve");
  if (fem::IsNonlinear(*st))
    return refuse("study '" + st->name +
                  "' is solved past linear (large deformation or a contact): "
                  "interface forces are read off a linear static solve");
  if (st->thermalLoad.On())
    return refuse("study '" + st->name +
                  "' carries a thermal load: its element forces include the "
                  "thermal strain, which a bolt group's share does not");
  const fem::StudyRuntime* rt = sim->StudyResults(want.study);
  if (rt == nullptr)
    return refuse("study '" + st->name + "' has no result: run_study it");
  if (SimStudyStale(state, *sim, want.study))
    return refuse("study '" + st->name +
                  "''s result is stale (the study, the simulation or the "
                  "assembly changed since it was solved): run_study it");
  // The load case.
  size_t k = 0;
  if (!st->loadCases.empty()) {
    if (!want.loadCase && !want.caseIndex) {
      std::string names;
      for (const fem::LoadCase& c : st->loadCases)
        names += (names.empty() ? "" : ", ") + c.name;
      return refuse("study '" + st->name + "' has " +
                    std::to_string(st->loadCases.size()) +
                    " load cases; name the one to read with `case` (" + names +
                    ")");
    }
    if (want.caseIndex) {
      k = *want.caseIndex;
      if (k >= st->loadCases.size())
        return refuse("study '" + st->name + "' has no load case " +
                      std::to_string(k));
    } else {
      k = st->loadCases.size();
      for (size_t i = 0; i < st->loadCases.size(); i++)
        if (st->loadCases[i].name == *want.loadCase)
          k = i;
      if (k == st->loadCases.size())
        return refuse("study '" + st->name + "' has no load case '" +
                      *want.loadCase + "'");
    }
    report.loadCase = st->loadCases[k].name;
  } else if (want.loadCase || (want.caseIndex && *want.caseIndex != 0)) {
    return refuse("study '" + st->name + "' has no load cases");
  }
  InterfaceMap out;
  bool read = false;
  for (const fem::StudyBodyResult& b : rt->bodies) {
    const fem::FemResults* r = &b.results;
    if (!b.cases.empty()) {
      if (k >= b.cases.size())
        continue;
      r = &b.cases[k];
    }
    if (!r->interfacesRead)
      continue;
    read = true;
    for (const FemResults_Interface& f : r->interfaces)
      out[{f.occurrenceA, f.occurrenceB}] = f;
    // The screws the study preloads (docs/simulation/README.md#bolt-preload).
    for (const fem::FemResults::BoltForce& b : r->bolts)
      bolts[b.screw] = b;
  }
  if (!read)
    return refuse("study '" + st->name +
                  "''s result carries no interface forces: it bonds no "
                  "parts into one group, or was solved before they were "
                  "kept (run_study it again)");
  return out;
}

std::optional<BoltLoadReport> CheckBoltLoads(AppState& state,
                                             const BoltLoadsRequest& request,
                                             std::string* why) {
  const auto refuse =
      [&](const std::string& w) -> std::optional<BoltLoadReport> {
    if (why)
      *why = w;
    return std::nullopt;
  };
  if (state.assembly == nullptr)
    return refuse("the active document is not an assembly");
  if (request.study && !request.stated.empty())
    return refuse("loads are stated or read from a study, not both");
  if (request.slipFriction &&
      !(*request.slipFriction > 0.0 && *request.slipFriction < 1.0))
    return refuse("slip_friction is a coefficient between 0 and 1, not " +
                  std::to_string(*request.slipFriction));
  const std::vector<assembly::FlatInstance> flat = FlattenActiveAssembly(state);
  // The screw each load names: a top-level placement of a screw.
  const auto screwLeaf = [&](uint64_t occ) { return ScrewLeafOf(flat, occ); };
  struct Want {
    size_t leaf = 0;
    double axialN = 0.0, shearN = 0.0;
    std::vector<double> planeShear; // from a study: per interface
    std::vector<std::pair<uint64_t, uint64_t>> pairs;
    std::string why;
    // From a study that preloads the screw: its tension there, and the
    // least clamp across its interfaces (unset: none read, `clampWhy`).
    std::optional<fem::FemResults::BoltForce> bolt;
    std::optional<double> clampN;
    std::string clampWhy;
  };
  std::vector<Want> wants;
  std::set<uint64_t> named;
  for (const StatedBoltLoad& load : request.stated) {
    if (load.screws.empty())
      return refuse("a load names no screw");
    for (double v : {load.axialN, load.shearN})
      if (!std::isfinite(v) || v < 0.0)
        return refuse("axial_n and shear_n are forces of 0 or more, N");
    const double share = load.group ? 1.0 / load.screws.size() : 1.0;
    for (uint64_t occ : load.screws) {
      if (!named.insert(occ).second)
        return refuse("screw " + std::to_string(occ) +
                      " is named by two loads; state its load once");
      const auto leaf = screwLeaf(occ);
      if (!leaf) {
        const Occurrence* o = state.assembly->FindById(occ);
        return refuse(o == nullptr ? "no occurrence " + std::to_string(occ)
                                   : "'" + o->name +
                                         "' is not a placed screw (a load is "
                                         "carried by a screw)");
      }
      Want want;
      want.leaf = *leaf;
      want.axialN = load.axialN * share;
      want.shearN = load.shearN * share;
      wants.push_back(std::move(want));
    }
  }

  std::vector<parts::PlacedBody> all;
  std::vector<size_t> owner;
  PlacedBodiesOf(flat, all, owner);

  BoltLoadReport report;
  std::map<size_t, DerivedJoint> joints;
  const auto jointOf = [&](size_t leaf) -> DerivedJoint& {
    auto it = joints.find(leaf);
    if (it == joints.end())
      it = joints
               .emplace(leaf,
                        DeriveJoint(*state.assembly, flat, all, owner, leaf))
               .first;
    return it->second;
  };
  BoltForceMap studyBolts;
  if (request.study) {
    std::string w;
    const auto read =
        StudyInterfaces(state, *request.study, report, studyBolts, &w);
    if (!read)
      return refuse(w);
    // Every interface a placed screw crosses that the study carries a
    // force across: its screws, as a group.
    struct Crossing {
      size_t want = 0;
      size_t plane = 0;
      glm::dvec3 at{0.0}, axis{0.0};
      bool upperIsA = false;
    };
    std::map<std::pair<uint64_t, uint64_t>, std::vector<Crossing>> groups;
    std::set<uint64_t> members;
    for (const auto& [key, f] : *read) {
      members.insert(key.first);
      members.insert(key.second);
    }
    for (size_t i = 0; i < flat.size(); i++) {
      if (!flat[i].innerIds.empty() || !screwLeaf(flat[i].rootOccurrenceId))
        continue;
      DerivedJoint& joint = jointOf(i);
      if (!joint.why.empty() || joint.structural.size() < 2)
        continue;
      Want want;
      want.leaf = i;
      want.planeShear.assign(joint.structural.size() - 1, 0.0);
      if (const auto it = studyBolts.find(flat[i].rootOccurrenceId);
          it != studyBolts.end())
        want.bolt = it->second;
      bool any = false;
      for (size_t k = 0; k + 1 < joint.structural.size(); k++) {
        const JointLayer& up = joint.layers[joint.structural[k]];
        const JointLayer& lo = joint.layers[joint.structural[k + 1]];
        if (!members.contains(up.occurrence) ||
            !members.contains(lo.occurrence) || up.occurrence == lo.occurrence)
          continue;
        const std::pair<uint64_t, uint64_t> key{
            std::min(up.occurrence, lo.occurrence),
            std::max(up.occurrence, lo.occurrence)};
        if (!read->contains(key)) {
          want.why = "the study carries nothing across '" + up.name + " / " +
                     lo.name +
                     "': its meshes share no node there (they do not touch, "
                     "or are not bonded in one group)";
          continue;
        }
        any = true;
        Crossing c;
        c.want = wants.size();
        c.plane = k;
        c.axis = joint.axis;
        c.at = joint.origin + joint.axis * up.exit;
        c.upperIsA = up.occurrence == key.first;
        groups[key].push_back(c);
        want.pairs.push_back(key);
      }
      if (want.bolt && !any && want.why.empty())
        want.clampWhy = "the study carries nothing across an interface this "
                        "screw clamps";
      if (any || !want.why.empty() || want.bolt)
        wants.push_back(std::move(want));
    }
    for (const auto& [key, crossings] : groups) {
      // A preloaded screw's clamp is in this interface's force: one beside
      // it that the study does not preload would read that clamp as its
      // own load (docs/simulation/README.md#bolt-preload).
      bool preloaded = false, plain = false;
      for (const Crossing& c : crossings)
        (wants[c.want].bolt ? preloaded : plain) = true;
      if (preloaded && plain)
        for (const Crossing& c : crossings)
          if (!wants[c.want].bolt)
            wants[c.want].why =
                "the study preloads another screw across this interface, "
                "whose clamp its force carries: preload this one in the "
                "study too (add_load type: preload), or check it from a "
                "study without preloads";
      const FemResults_Interface& f = read->at(key);
      std::vector<glm::dvec3> at;
      for (const Crossing& c : crossings)
        at.push_back(c.at);
      const glm::dvec3 centroid = parts::Centroid(at);
      // The moment about the group's centroid, from the one about the
      // origin: M_c = M_o - c x F.
      const glm::dvec3 mc = f.momentNmm - glm::cross(centroid, f.forceN);
      const std::vector<glm::dvec3> shares =
          parts::ShareGroupLoad(at, crossings.front().axis, f.forceN, mc);
      for (size_t i = 0; i < crossings.size(); i++) {
        const Crossing& c = crossings[i];
        // The force on the layer below from the one above: the share is
        // on B from A, and A is the lower occurrence id.
        const glm::dvec3 onLower = c.upperIsA ? shares[i] : -shares[i];
        const double pull = -glm::dot(onLower, c.axis);
        const glm::dvec3 across = onLower - glm::dot(onLower, c.axis) * c.axis;
        Want& want = wants[c.want];
        want.planeShear[c.plane] = glm::length(across);
        if (want.bolt) {
          // Pressed together by the clamp: the pull is its negative.
          want.clampN = std::min(want.clampN.value_or(-pull), -pull);
          continue;
        }
        want.axialN = std::max(want.axialN, pull);
      }
    }
  }
  for (const Want& w : wants) {
    BoltCheck check;
    const assembly::FlatInstance& leaf = flat[w.leaf];
    const FastenerFeature* screw = SoleFastenerOf(leaf.part);
    check.occurrence = leaf.rootOccurrenceId;
    check.part = screw->Designation();
    check.propertyClass = screw->propertyClass;
    check.size = screw->size;
    check.studyInterfaces = w.pairs;
    DerivedJoint joint = jointOf(w.leaf);
    if (!joint.why.empty() || !w.why.empty()) {
      check.why = !joint.why.empty() ? joint.why : w.why;
      parts::BoltRow r;
      r.check = "load";
      r.verdict = "unchecked";
      r.why = check.why;
      check.result.rows.push_back(r);
      report.bolts.push_back(std::move(check));
      continue;
    }
    for (const JointLayer& l : joint.layers)
      check.layers.push_back(l.name);
    const size_t planes = joint.structural.size() - 1;
    for (size_t k = 0; k < planes; k++)
      check.interfaces.push_back(joint.layers[joint.structural[k]].name +
                                 " / " +
                                 joint.layers[joint.structural[k + 1]].name);
    parts::BoltJointInput& in = joint.input;
    in.loaded = true;
    in.slipFriction = request.slipFriction;
    in.axialN = w.axialN;
    // Stated: shared equally among its interfaces. From a study: each
    // interface's own. Each layer bears the shear of the interfaces it
    // stands on.
    if (request.study)
      in.planeShearN = w.planeShear;
    else
      in.planeShearN.assign(planes, planes > 0 ? w.shearN / planes : 0.0);
    in.layerForceN.assign(joint.structural.size(), 0.0);
    for (size_t i = 0; i < joint.structural.size(); i++)
      in.layerForceN[i] = (i > 0 ? in.planeShearN[i - 1] : 0.0) +
                          (i < planes ? in.planeShearN[i] : 0.0);
    if (w.bolt) {
      parts::BoltJointInput::Solved sv;
      sv.preloadN = w.bolt->preloadN;
      sv.boltN = w.bolt->forceN;
      sv.clampN = w.clampN;
      sv.clampWhy = w.clampWhy;
      in.solved = sv;
      // What the parts pull the screw with: its tension less the clamp.
      in.axialN = w.clampN ? std::max(w.bolt->forceN - *w.clampN, 0.0) : 0.0;
      check.boltN = w.bolt->forceN;
      check.clampN = w.clampN;
    }
    check.axialN = in.axialN;
    check.planeShearN = in.planeShearN;
    check.result = parts::EvaluateBoltJoint(in);
    if (planes == 0 && w.shearN > 0.0) {
      parts::BoltRow r;
      r.check = "shear";
      r.verdict = "unchecked";
      r.why = "the screw spans no interface between two parts, so no plane "
              "carries the stated shear";
      check.result.rows.push_back(r);
    }
    report.bolts.push_back(std::move(check));
  }
  for (const BoltCheck& b : report.bolts)
    for (const parts::BoltRow& r : b.result.rows)
      (r.verdict == "pass"   ? report.pass
       : r.verdict == "fail" ? report.fail
                             : report.unchecked)++;
  return report;
}

bool SetFastenerTightening(AppState& state, uint64_t occurrence,
                           const std::optional<BoltTightening>& tightening,
                           std::string* why) {
  const auto refuse = [&](const std::string& w) {
    if (why)
      *why = w;
    return false;
  };
  if (state.assembly == nullptr)
    return refuse("the active document is not an assembly");
  Occurrence* occ = state.assembly->FindById(occurrence);
  if (occ == nullptr)
    return refuse("no occurrence " + std::to_string(occurrence));
  const FastenerFeature* f = SoleFastenerOf(OccurrencePartDoc(state, *occ));
  const parts::Profile* p = f ? parts::ProfileFor(f->standard) : nullptr;
  if (p == nullptr || p->kind != parts::Kind::Screw)
    return refuse("'" + occ->name + "' is not a screw: a preload is a screw's");
  const BoltTightening next = tightening.value_or(BoltTightening{});
  if (occ->tightening == next)
    return true;
  SnapshotAssembly(state);
  occ->tightening = next;
  state.assembly->BumpVersion();
  return true;
}

} // namespace ui
