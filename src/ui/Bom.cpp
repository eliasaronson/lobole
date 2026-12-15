// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/AssemblyActions.h"
#include "ui/AssemblyCutActions.h"

#include "core/cam/CamToolpath.h" // StockBounds (the placement snap)
#include "imgui.h" // KeyCtrl: the placement drag snaps unless Ctrl says free
#include "ui/CamPanel.h" // ActiveCamSetup, RefreshCamToolpaths (the placement gizmo)
#include "ui/CamTool.h" // RunCamVerification
#include "ui/DocumentSlots.h"
#include "ui/JobActions.h"      // JobPlacedBodies
#include "ui/PartSources.h"     // FillRowSource (the source columns)
#include "ui/PrintJobActions.h" // PrintedMassOf (a printed row's mass)
#include "ui/ProjectActions.h"
#include "ui/RouteActions.h" // RouteOfPart (a route row's length)
#include "ui/SelectionPipeline.h"
#include "ui/SpringActions.h" // SpringOfPart (a spring row's designation)
#include "ui/ViewActions.h"

#include "ui/FeatureEditor.h" // PickSlot, kMateSessionSlot (U7c mate slots)

#include "cad/CADKernel.h" // CADKernel::ImportedModel (import)
#include "cad/CADMaterials.h"
#include "cad/CADMeshConverter.h"
#include "cad/FaceSelector.h"
#include "cad/KernelThreads.h" // BooleanWorkers (the screws side by side)
#include "common/Logger.h"
#include "core/AssemblySolve.h"
#include "core/Command.h"
#include "core/Feature.h"
#include "core/MassProps.h"
#include "core/Measure.h"
#include "core/Parallel.h"
#include "core/drawing/DrawingCallout.h"
#include "core/drawing/DrawingDimension.h"
#include "core/drawing/DrawingExport.h"
#include "core/drawing/DrawingProjection.h"
#include "core/drawing/DrawingRender.h"
#include "core/features/BearingFeature.h"
#include "core/features/BooleanFeature.h"
#include "core/features/DatumAxisFeature.h"
#include "core/features/DatumPlaneFeature.h"
#include "core/features/DerivedFeature.h"
#include "core/features/ExtrudeFeature.h"
#include "core/features/FastenerFeature.h"
#include "core/features/FilletFeature.h"
#include "core/features/HoleFeature.h"
#include "core/features/HoseClampFeature.h"
#include "core/features/RetainingRingFeature.h"
#include "core/features/SphericalFeatures.h"
#include "core/fem/FemShellStudy.h" // LaidUpMasses (a laminate row's mass)
#include "core/fem/SimDocument.h"
#include "core/io/Autosaver.h"
#include "core/io/GitVault.h"
#include "core/io/ImportAssembly.h"
#include "core/io/Serialization.h"
#include "core/parts/AxisStack.h"
#include "core/parts/FastenerProfile.h"
#include "core/parts/FastenerTable.h"
#include "core/parts/RetainingRingTable.h"
#include "render/Camera.h"
#include "render/FieldRenderer.h"
#include "render/IBLTextures.h"
#include "render/MeshRenderer.h"
#include "render/OutlineRenderer.h"
#include "render/RayTracingRenderer.h"
#include "render/SketchRenderer.h"
#include "render/VulkanCommon.h"
#include "ui/DragMath.h"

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
#include <exception>
#include <filesystem>
#include <fstream>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <unordered_map>
#include <unordered_set>

#include <OSD.hxx>              // per-thread signal handler (prewarm workers)
#include <Standard_Failure.hxx> // ...and what it converts faults into

#include <atomic>
#include <thread>

// The bill of materials, and the fastener checks that read the same stack:
// what parts an assembly is made of, how many of each, and whether every
// bolt in it is long enough for the joint it spans.
//
// Pure functions of a document -- no renderer, no ImGui -- so unlike most of
// the assembly code this can be tested headlessly.
// Split out of AssemblyActions.cpp (docs/architecture.md#the-ui-actions-layer).
// AssemblyActions.h still declares everything it declared.

namespace ui {

namespace {
// How far along the axis the LAST material is — the maximum exit, not the
// last segment's.
//
// `TraverseAxis` orders by where each solid is entered, which is not the same
// order as where they are left once anything overlaps: a plate moved down past
// a nut is entered after the washer and left after the nut. Reading the end of
// the ordered list said a stale screw still reached, which is precisely the
// case the check exists for.
double LastExit(const std::vector<parts::StackSegment>& stack) {
  double out = 0.0;
  for (const parts::StackSegment& seg : stack)
    out = std::max(out, seg.exit);
  return out;
}

// A screw's thread pitch: its standard's `P` for the size, else the coarse
// metric pitch, else an inch size's threads per inch ("1/4-20").
std::optional<double> PitchOf(const FastenerFeature& screw) {
  if (const auto dims = parts::Dimensions(screw.standard, screw.size, nullptr))
    if (const auto it = dims->find("P"); it != dims->end() && it->second > 0)
      return it->second;
  if (const auto p = parts::CoarsePitch(screw.size, nullptr))
    return *p;
  const size_t dash = screw.size.rfind('-');
  if (dash != std::string::npos && parts::InchNominal(screw.size)) {
    try {
      const double tpi = std::stod(screw.size.substr(dash + 1));
      if (tpi > 0.0)
        return 25.4 / tpi;
    } catch (...) {
    }
  }
  return std::nullopt;
}
} // namespace

// A standard part's standard and designation, derived from its one
// standard feature (docs/parts/README.md#bom-and-drawings): what makes it
// bought without being told (docs/assemblies/README.md#part-sources).
bool StandardOf(const Document* part, std::string& standard,
                std::string& designation) {
  standard.clear();
  designation.clear();
  if (const FastenerFeature* screw = SoleFastenerOf(part)) {
    standard = screw->standard;
    designation = screw->Designation();
  } else if (const BearingFeature* bearing = SoleBearingOf(part)) {
    standard = "iso15"; // docs/parts/README.md#bearings
    designation = bearing->designation;
  } else if (const SphericalBearingFeature* ge = SoleSphericalBearingOf(part)) {
    standard = "iso12240-1";
    designation = ge->designation;
  } else if (const RodEndFeature* rod = SoleRodEndOf(part)) {
    standard = "iso12240-4";
    designation = rod->designation;
  } else if (const HoseClampFeature* clamp = SoleHoseClampOf(part)) {
    // docs/parts/README.md#hose-clamps: "din3017-1", "A 20-32x9".
    standard = "din3017-1";
    designation = clamp->Designation();
  } else if (const RetainingRingFeature* ring = SoleRetainingRingOf(part)) {
    // docs/parts/README.md#retaining-rings: "din471", "25x1.2".
    parts::RetainingRingStandard which{};
    const parts::RetainingRingRow* row =
        parts::RetainingRingStandardFromString(ring->standard, which)
            ? parts::FindRetainingRing(which, ring->size)
            : nullptr;
    if (row != nullptr) {
      standard = ring->standard;
      designation = parts::RetainingRingSize(*row);
    }
  }
  return !standard.empty();
}

BomTable ComputeBom(AppState& state) {
  if (!state.assembly)
    return {};
  return ComputeBomOf(state, FlattenActiveAssembly(state));
}

Measure::LaidUpBodies LaidUpOf(AppState& state, uint64_t partId,
                               uint64_t configurationId, const Document& part,
                               const std::string& material,
                               const std::string& partName,
                               std::vector<std::string>* warnings) {
  // A body a part simulation's shells give a laminate weighs what it is
  // built of (docs/simulation/README.md#laid-up-mass). Two simulations
  // laying one body up to different masses keep the first, and say so.
  Measure::LaidUpBodies out;
  std::vector<size_t> sims;
  for (size_t s = 0; s < state.parts.size(); s++) {
    if (state.parts[s].kind != DocKind::Simulation)
      continue;
    const fem::SimDocument* sim = SlotSim(state, s);
    if (sim != nullptr && sim->Subject().kind == fem::SubjectKind::Part &&
        sim->Subject().docId == partId &&
        sim->Subject().configuration == configurationId &&
        !sim->Geometry().shells.empty())
      sims.push_back(s);
  }
  if (sims.empty())
    return out;
  // Each body's density, kg/m^3, where the laminate leaves its material.
  const std::vector<Body>& bodies = part.GetBodies();
  const auto solid = Measure::MassOfBodies(bodies, nullptr, material);
  std::vector<double> rho(bodies.size(), 0.0);
  if (solid)
    for (size_t b = 0, i = 0; b < bodies.size(); b++) {
      if (bodies[b].reference)
        continue;
      if (i < solid->bodies.size() && solid->bodies[i].massKnown)
        rho[b] = solid->bodies[i].density;
      i++;
    }
  for (const size_t s : sims) {
    const fem::SimDocument* sim = SlotSim(state, s);
    std::vector<fem::LaidUpMass> got;
    std::string why;
    if (!fem::LaidUpMasses(part, sim->Geometry(), rho, got, &why)) {
      if (warnings)
        warnings->push_back("part '" + partName + "': simulation '" +
                            state.parts[s].name +
                            "' lays it up, but its shells do not resolve (" +
                            why + "), so it is weighed solid");
      continue;
    }
    for (const fem::LaidUpMass& m : got) {
      const auto [it, fresh] =
          out.emplace(static_cast<size_t>(m.bodyIndex),
                      Measure::LaidUp{m.massG, state.parts[s].name});
      if (!fresh && warnings &&
          std::abs(it->second.massG - m.massG) >
              1e-3 * std::max(it->second.massG, m.massG))
        warnings->push_back("part '" + partName + "': body '" +
                            bodies[m.bodyIndex].name + "' is laid up by '" +
                            it->second.simulation + "' and '" +
                            state.parts[s].name +
                            "' to different masses; the first is weighed");
    }
  }
  return out;
}

Measure::LaidUpBodies LaidUpOf(AppState& state, const Document& part) {
  for (size_t s = 0; s < state.parts.size(); s++)
    if (state.parts[s].kind == DocKind::Part && SlotDoc(state, s) == &part)
      return LaidUpOf(state, state.parts[s].id, part.ActiveConfiguration(),
                      part, "", state.parts[s].name, nullptr);
  return {};
}

assembly::LaidUpResolver LaidUpResolverFor(AppState& state) {
  return [&state](const assembly::FlatInstance& inst) {
    if (inst.part == nullptr)
      return Measure::LaidUpBodies{};
    return LaidUpOf(state, inst.partId, inst.configurationId, *inst.part,
                    inst.material, inst.path, nullptr);
  };
}

BomTable ComputeBomOf(AppState& state,
                      const std::vector<assembly::FlatInstance>& leaves) {
  BomTable table;
  // Every row weighs its part's bodies (Measure::MassOfBodies), one after
  // another; the integrals are memoized by TShape, so they are taken first,
  // each distinct body once, on every core: the rows below then read the
  // memo, the same figures bit for bit. A car's first BOM integrated two
  // thousand bodies on one thread (docs/performance/README.md#generator-rpcs).
  {
    std::vector<const CADShape*> shapes;
    std::unordered_set<const void*> seen;
    for (const assembly::FlatInstance& inst : leaves) {
      if (!inst.visible || !inst.inBom || inst.part == nullptr ||
          inst.part->IsReference())
        continue;
      for (const Body& b : inst.part->GetBodies())
        if (!b.reference && !b.IsMesh() && b.shape.IsValid() &&
            seen.insert(b.shape.GeometryId()).second)
          shapes.push_back(&b.shape);
    }
    if (shapes.size() > 1)
      parallel::For(shapes.size(), [&](size_t i) {
        // what fails here fails again where the row asks, and says so there
        try {
          CADShape::MassProps mp;
          (void)shapes[i]->ComputeMassProps(mp);
        } catch (...) {
        }
      });
  }
  // A5: aggregate over the LEAF parts of the whole tree, so a sub-assembly
  // placed twice doubles its parts' quantities. The per-unit BOM needs no
  // code of its own — it is this same function on that assembly's tab.
  std::vector<std::string> rowWears; // each row's material override
  // A swivel's ball is bought with its bearing or rod end
  // (docs/parts/README.md#spherical-plain-bearings-and-rod-ends): folded
  // into that row's mass, not a row of its own -- unless its bearing is not
  // placed, when it is listed like any part.
  struct Ball {
    const assembly::FlatInstance* inst;
    std::string designation;
  };
  std::vector<Ball> balls;
  const auto addLeaf = [&](const assembly::FlatInstance& inst) {
    if (!inst.visible || !inst.inBom ||
        (inst.part != nullptr && inst.part->IsReference()))
      return; // hidden, suppressed, out-of-BOM, or reference part: out of BOM
    // One line per part, configuration and material: what is made, and
    // what it is made of.
    BomRow* row = nullptr;
    for (size_t i = 0; i < table.rows.size(); i++)
      if (table.rows[i].partId == inst.partId &&
          table.rows[i].configurationId == inst.configurationId &&
          table.rows[i].mirrored == inst.mirrored &&
          table.rows[i].cutKey == inst.cutKey && rowWears[i] == inst.material) {
        row = &table.rows[i];
        break;
      }
    if (row) {
      row->quantity++;
      row->rootOccurrences.push_back(inst.rootOccurrenceId);
      return;
    }
    BomRow fresh;
    fresh.partId = inst.partId;
    fresh.configurationId = inst.configurationId;
    fresh.quantity = 1;
    fresh.rootOccurrences.push_back(inst.rootOccurrenceId);
    for (const PartSlot& slot : state.parts)
      if (slot.kind == DocKind::Part && slot.id == inst.partId)
        fresh.partName = slot.name;
    const Document* part = inst.part; // in the placement's configuration
    // The hand (docs/assemblies/README.md#mirrored-occurrences): the part's
    // own names for its two hands, else "<part> (mirrored)" for the
    // opposite one.
    fresh.mirrored = inst.mirrored;
    if (part != nullptr) {
      const Document::HandNames& hands = part->GetHandNames();
      const std::string& named =
          inst.mirrored ? hands.mirrored : hands.asModelled;
      if (!named.empty())
        fresh.partName = named;
      else if (inst.mirrored)
        fresh.partName += " (mirrored)";
    }
    fresh.cutKey = inst.cutKey;
    if (inst.cutKey != 0) {
      fresh.cutInAssembly = CutNamesOf(state, inst);
      fresh.partName += " (cut in assembly)";
    }
    if (part != nullptr && inst.configurationId != 0)
      if (const Configuration* cfg =
              part->FindConfiguration(inst.configurationId))
        fresh.configuration = cfg->name;
    StandardOf(part, fresh.standard, fresh.designation);
    // A spring's part: what to order it as (docs/assemblies/README.md
    // #springs), from the spring the live part is the output of.
    if (const Document* live = PartDocById(state, inst.partId))
      if (const Spring* sp = SpringOfPart(state, *live))
        fresh.designation = SpringDesignation(*sp);
    // A route's part: its run's length (its route stamp is on
    // the live part; a configuration's copy may not carry it)
    if (const Document* live = PartDocById(state, inst.partId))
      if (const Route* rt = RouteOfPart(state, *live);
          rt != nullptr && rt->solved)
        fresh.lengthMm = rt->solved->lengthMm;
    if (!part) {
      fresh.partName = "(missing part)"; // dangling reference — mass unknown
      table.warnings.push_back("'" + inst.path +
                               "' references a missing part — mass unknown");
    } else if (const Measure::LaidUpBodies laid =
                   LaidUpOf(state, inst.partId, inst.configurationId, *part,
                            inst.material, fresh.partName, &table.warnings);
               const auto mass =
                   Measure::MassOfPart(*part, nullptr, inst.material, &laid)) {
      fresh.unitVolume = mass->volume;
      fresh.massKnown = mass->massKnown;
      fresh.unitMassG = mass->massG;
      fresh.overridden = mass->overridden;
      fresh.laidUp = mass->laidUp;
      for (const Measure::BodyMass& bm : mass->bodies)
        if (fresh.laidUpIn.empty() && !bm.laidUpIn.empty())
          fresh.laidUpIn = bm.laidUpIn;
      for (size_t i = 0; i < mass->bodies.size(); i++) {
        if (i == 0)
          fresh.material = mass->bodies[i].material;
        else if (mass->bodies[i].material != fresh.material) {
          fresh.material = "mixed";
          break;
        }
      }
      for (const Measure::BodyMass& bm : mass->bodies)
        if (!bm.massKnown)
          table.warnings.push_back(
              "part '" + fresh.partName + "': body '" + bm.name + "' has " +
              (bm.material.empty() ? "no material" : "no density") +
              " — mass unknown");
      // Printed: what it weighs as it prints, each body's printed share of
      // its solid mass (docs/tolerances/README.md#printed-mass).
      if (part->PrintProcess()) {
        fresh.printed = true;
        fresh.printedKnown = true;
        size_t i = 0;
        for (const Body& b : part->GetBodies()) {
          if (b.reference)
            continue;
          const Measure::BodyMass* bm =
              i < mass->bodies.size() ? &mass->bodies[i] : nullptr;
          i++;
          // mass_properties' printed mass: the body's density, else (no
          // material) its filament's, the process's.
          std::string why;
          const auto pm = PrintedMassOf(state, *part, b, &why);
          double density = bm != nullptr && bm->massKnown ? bm->density : 0.0;
          if (pm && !(density > 0.0)) {
            const BodyPrint bp = PrintOf(state, *part, b);
            if (const auto f = FilamentOf(b, bp.process, &why))
              density =
                  CADMaterials::MaterialLibrary::GetMaterial(
                      CADMaterials::MaterialLibrary::MaterialTypeFromString(*f))
                      .density;
          }
          if (pm && density > 0.0) {
            fresh.unitPrintedMassG += density * pm->effectiveMm3 * 1e-6;
            continue;
          }
          if (why.empty())
            why = "body '" + b.name + "' has no density";
          fresh.printedKnown = false;
          fresh.unitPrintedMassG = 0.0;
          fresh.printedWhy = why;
          table.warnings.push_back("part '" + fresh.partName +
                                   "': no printed mass: " + why);
          break;
        }
      }
    }
    // Its plates: every printed part holding a Derived copy of it.
    for (const PartSlot& slot : state.parts) {
      if (slot.kind != DocKind::Part || slot.id == inst.partId)
        continue;
      const Document* plate = PartDocById(state, slot.id);
      if (plate == nullptr || plate->IsReference() || !plate->PrintProcess())
        continue;
      int pieces = 0;
      for (const auto& f : plate->GetFeatures())
        if (const auto* dv = dynamic_cast<const DerivedFeature*>(f.get()))
          if (dv->sourcePart == inst.partId && !dv->reference &&
              !f->IsSuppressed())
            pieces++;
      if (pieces > 0)
        fresh.plates.emplace_back(slot.name, pieces);
    }
    // Where it comes from (docs/assemblies/README.md#part-sources).
    FillRowSource(state, part, fresh);
    table.rows.push_back(std::move(fresh));
    rowWears.push_back(inst.material);
  };
  for (const assembly::FlatInstance& inst : leaves) {
    // Hidden or suppressed, out of BOM (a driver dummy, a fixture), or a
    // reference part (a skeleton, an envelope), here or above.
    if (!inst.visible || !inst.inBom ||
        (inst.part != nullptr && inst.part->IsReference()))
      continue;
    if (const SphericalInnerRingFeature* ball = SoleInnerRingOf(inst.part))
      balls.push_back({&inst, ball->designation});
    else
      addLeaf(inst);
  }
  struct Folded {
    int balls = 0;
    double massG = 0.0, volume = 0.0;
  };
  std::map<size_t, Folded> folded; // by row index
  for (const Ball& b : balls) {
    std::optional<size_t> into;
    for (size_t i = 0; i < table.rows.size(); i++)
      if ((table.rows[i].standard == "iso12240-1" ||
           table.rows[i].standard == "iso12240-4") &&
          table.rows[i].designation == b.designation)
        into = i;
    if (!into) {
      addLeaf(*b.inst);
      continue;
    }
    Folded& f = folded[*into];
    f.balls++;
    const auto mass =
        Measure::MassOfPart(*b.inst->part, nullptr, b.inst->material);
    if (!mass || !mass->massKnown) {
      table.rows[*into].massKnown = false;
      continue;
    }
    f.massG += mass->massG;
    f.volume += mass->volume;
  }
  // Each hand's row names the other's, when the part is placed in both.
  for (size_t i = 0; i < table.rows.size(); i++)
    for (size_t k = 0; k < table.rows.size(); k++)
      if (k != i && table.rows[k].partId == table.rows[i].partId &&
          table.rows[k].configurationId == table.rows[i].configurationId &&
          table.rows[k].mirrored != table.rows[i].mirrored &&
          rowWears[k] == rowWears[i])
        table.rows[i].pair = static_cast<int>(k);
  // Per unit: a bearing's balls over the bearings they belong to.
  for (const auto& [i, f] : folded) {
    BomRow& r = table.rows[i];
    r.unitMassG += f.massG / r.quantity;
    r.unitVolume += f.volume / r.quantity;
    if (f.balls != r.quantity)
      table.warnings.push_back(
          "'" + r.partName + "': " + std::to_string(f.balls) +
          " inner rings for " + std::to_string(r.quantity) +
          " placed -- their mass is shared out over them");
  }
  for (const BomRow& r : table.rows) {
    if (r.massKnown)
      table.totalMassG += r.unitMassG * r.quantity;
    else
      table.massKnown = false;
    if (r.madeMassKnown())
      table.totalMadeMassG += r.madeMassG() * r.quantity;
    else
      table.madeMassKnown = false;
  }
  if (!table.massKnown)
    table.totalMassG = 0.0;
  if (!table.madeMassKnown)
    table.totalMadeMassG = 0.0;
  // The spools: each loom's wires, by type, colour and part number.
  for (const BomRow& row : table.rows) {
    // the live part: it carries the route stamp
    const Document* live = PartDocById(state, row.partId);
    const Route* rt = live != nullptr ? RouteOfPart(state, *live) : nullptr;
    if (rt == nullptr || !rt->solved)
      continue;
    const route::Solved& s = *rt->solved;
    for (size_t w = 0; w < s.section.wires.size() && w < s.wireRuns.size();
         w++) {
      const route::ResolvedWire& wire = s.section.wires[w];
      BomWireSpool* spool = nullptr;
      for (BomWireSpool& x : table.wires)
        if (x.type == wire.type && x.gaugeMm2 == wire.gaugeMm2 &&
            x.odMm == wire.odMm && x.colour == wire.colour &&
            x.partNumber == wire.partNumber)
          spool = &x;
      if (spool == nullptr) {
        table.wires.push_back({wire.type, wire.gaugeMm2, wire.odMm, wire.colour,
                               wire.partNumber});
        spool = &table.wires.back();
      }
      const double L = s.wireRuns[w].cutLengthMm * row.quantity;
      spool->wires += row.quantity;
      spool->lengthMm += L;
      spool->massG += wire.kgPerM * L;
      if (std::find(spool->routes.begin(), spool->routes.end(), rt->name) ==
          spool->routes.end())
        spool->routes.push_back(rt->name);
    }
  }
  return table;
}

FastenerReport CheckFasteners(AppState& state, const std::set<uint64_t>* only,
                              bool stacks) {
  FastenerReport report;
  std::vector<FastenerCheck>& out = report.findings;
  if (!state.assembly)
    return report;
  // A piece whose HOLE no longer resolves stands where the hole used to be
  // (docs/parts/README.md#attached-and-mated). That is the finding: what its
  // axis now crosses is a measurement of the wrong place.
  std::set<uint64_t> lost;
  for (const Occurrence& o : state.assembly->GetOccurrences()) {
    if (o.attachError.empty() || (only != nullptr && !only->contains(o.id)))
      continue;
    lost.insert(o.id);
    const FastenerFeature* f = SoleFastenerOf(OccurrencePartDoc(state, o));
    FastenerCheck lostOne;
    lostOne.occurrence = o.id;
    lostOne.part = f != nullptr ? f->Designation() : o.name;
    lostOne.why = "is not in its hole: " + o.attachError +
                  ". Re-fit it from the rim, or delete it.";
    lostOne.kind = "not_in_hole";
    out.push_back(std::move(lostOne));
  }
  const std::vector<assembly::FlatInstance> flat = FlattenActiveAssembly(state);

  // Every body once, tagged with the instance it came from, so a fastener can
  // be left out of its OWN traversal without leaving out its twin.
  std::vector<parts::PlacedBody> all;
  std::vector<size_t> owner;
  for (size_t i = 0; i < flat.size(); i++) {
    if (flat[i].part == nullptr || !flat[i].visible)
      continue;
    for (const Body& body : flat[i].part->GetBodies()) {
      if (body.reference)
        continue; // a derived ghost is not the occurrence's matter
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

  // Which fasteners are judged, in the order their findings are reported:
  // a screw this build can size. A nut or a washer spans nothing; the
  // screw is the claim.
  std::vector<size_t> screws;
  for (size_t i = 0; i < flat.size(); i++) {
    const FastenerFeature* screw = SoleFastenerOf(flat[i].part);
    if (screw == nullptr || !flat[i].visible ||
        lost.contains(flat[i].rootOccurrenceId) ||
        (only != nullptr && !only->contains(flat[i].rootOccurrenceId)))
      continue;
    const parts::Profile* profile = parts::ProfileFor(screw->standard);
    if (profile == nullptr || profile->kind != parts::Kind::Screw)
      continue;
    if (!parts::NominalDiameter(screw->size)) {
      // A screw this build cannot size. Not a finding — nothing is known to
      // be wrong — but not an examination either.
      report.skipped++;
      continue;
    }
    report.examined++;
    screws.push_back(i);
  }

  // One screw's judgement: what is wrong with it, or nothing. It reads the
  // document and writes nothing, so the screws are judged side by side
  // (below).
  const auto judge = [&](size_t i,
                         FastenerStack* rec) -> std::optional<FastenerCheck> {
    const FastenerFeature* screw = SoleFastenerOf(flat[i].part);
    const parts::Profile* profile = parts::ProfileFor(screw->standard);
    const std::optional<double> nominal = parts::NominalDiameter(screw->size);
    // Probed past the LOOSEST hole this size is drilled to, not past the
    // thread: a placed fastener knows its size and its axis but not the bore
    // it went through, and a ray offset by the thread radius runs down the
    // inside of the clearance and finds nothing. A hole wider than "Loose"
    // would make this cry wolf, which is the right way round for a check.
    const std::optional<double> bore =
        parts::WidestClearance(screw->size, nullptr);
    const double probe = bore ? *bore * 0.5 : *nominal * 0.5;

    // Its own placement IS the derivation: the bearing face is the frame's
    // z = 0 and the shank runs +Z, so the rim and the axis come back out of
    // the matrix with nothing stored.
    const glm::dvec3 origin(flat[i].world * glm::dvec4(0.0, 0.0, 0.0, 1.0));
    const glm::dvec3 axis = glm::normalize(
        glm::dvec3(flat[i].world * glm::dvec4(0.0, 0.0, 1.0, 0.0)));

    std::vector<parts::PlacedBody> others;
    for (size_t b = 0; b < all.size(); b++)
      if (owner[b] != i)
        others.push_back(all[b]);

    FastenerCheck finding;
    finding.occurrence = flat[i].rootOccurrenceId;
    finding.part = screw->Designation();

    const double reach = 10000.0;
    const std::vector<parts::StackSegment> stack =
        parts::TraverseAxis(others, origin, axis, probe, reach);
    if (rec != nullptr) {
      rec->occurrence = flat[i].rootOccurrenceId;
      rec->path = flat[i].path;
      rec->part = screw->Designation();
      rec->standard = screw->standard;
      rec->size = screw->size;
      rec->propertyClass = screw->propertyClass;
      rec->lengthMm = screw->length;
      rec->origin = origin;
      rec->axis = axis;
      rec->material = flat[i].material;
      if (rec->material.empty())
        for (const Body& b : flat[i].part->GetBodies())
          if (!b.reference) {
            rec->material = b.material;
            break;
          }
      rec->pitchMm = PitchOf(*screw);
    }
    if (stack.empty()) {
      finding.why = "spans nothing — there is no material on its axis, so it "
                    "is holding the two halves of the air together";
      finding.kind = "spans_nothing";
      return finding;
    }
    // Everything the shank has to reach through, WASHERS AND NUT INCLUDED:
    // they are occurrences on the same axis, so re-traversing finds them the
    // same way it found them when the length was derived.
    //
    // Bounded by its OWN NUT when it has one. A joint ends where its nut
    // ends — that is what a nut is — and the axis beyond is somebody else's
    // material. Without this the check re-derived the untruncated stack and
    // called three correctly sized alternator through-bolts 21.6 mm short,
    // because the bolt-circle line carries on into a cast rib the bolts were
    // deliberately not spanning (docs/parts/README.md). A check that cries wolf
    // on a correct model is worse than no check.
    //
    // Derived rather than recorded: the nut's own placement says where the
    // joint ends, so a far-end override needs to store nothing to be
    // respected here.
    // What actually STOPS this screw, on the axis rather than beside it.
    // Cast here rather than at the end: it is half the answer to where the
    // joint ends, and reading it only afterwards is how the grip came to
    // ignore blind holes entirely.
    const std::vector<parts::StackSegment> onAxis = parts::TraverseAxis(
        others, glm::dvec3(origin), glm::dvec3(axis), 0.0, reach);
    double nutEnds = 0.0;
    // By occurrence AND part: inside a sub-assembly every leaf shares the
    // top-level occurrence, and keyed by that alone a panel read as the nut
    // screwed beside it, so a weld nut under a panel was never found.
    const auto riderOn =
        [&](const parts::StackSegment& seg) -> const parts::Profile* {
      for (size_t b = 0; b < all.size(); b++)
        if (all[b].occurrence == seg.occurrence && all[b].partId == seg.partId)
          if (const FastenerFeature* f = SoleFastenerOf(flat[owner[b]].part))
            return parts::ProfileFor(f->standard);
      return nullptr;
    };

    // What it stands in, for the caller that asked: every layer within its
    // length, its own nut and the thread past it, and the box of the screw
    // with its hardware. Read before the judgement, which may stop early.
    if (rec != nullptr) {
      const auto box = [&](size_t b) {
        if (all[b].body == nullptr || !all[b].body->shape.IsValid())
          return;
        glm::dvec3 lo, hi;
        all[b].body->shape.GetBoundingBox(lo, hi);
        for (int c = 0; c < 8; c++) {
          const glm::dvec3 p((c & 1) ? hi.x : lo.x, (c & 2) ? hi.y : lo.y,
                             (c & 4) ? hi.z : lo.z);
          const glm::dvec3 w(all[b].world * glm::dvec4(p, 1.0));
          rec->boxMin = glm::min(rec->boxMin, w);
          rec->boxMax = glm::max(rec->boxMax, w);
        }
      };
      rec->boxMin = glm::dvec3(std::numeric_limits<double>::max());
      rec->boxMax = glm::dvec3(-std::numeric_limits<double>::max());
      for (size_t b = 0; b < all.size(); b++)
        if (owner[b] == i)
          box(b);
      double nutEnd = 0.0;
      std::vector<size_t> layerOf; // each layer's first segment
      for (const parts::StackSegment& seg : stack) {
        const FastenerFeature* hw = nullptr;
        std::vector<size_t> bodies;
        for (size_t b = 0; b < all.size(); b++)
          if (all[b].occurrence == seg.occurrence &&
              all[b].partId == seg.partId && all[b].innerIds == seg.innerIds) {
            bodies.push_back(b);
            if (hw == nullptr)
              hw = SoleFastenerOf(flat[owner[b]].part);
          }
        const parts::Profile* prof =
            hw != nullptr ? parts::ProfileFor(hw->standard) : nullptr;
        if (seg.enter < screw->length - 1e-3) {
          // A placement's bodies that overlap along the axis are one layer
          // (a part of three bodies is one ear, not three); one crossed
          // again further on (a clevis's far ear) is another.
          bool merged = false;
          for (size_t k = 0; k < rec->layers.size() && !merged; k++)
            if (stack[layerOf[k]].occurrence == seg.occurrence &&
                stack[layerOf[k]].partId == seg.partId &&
                stack[layerOf[k]].innerIds == seg.innerIds &&
                seg.enter <= rec->layers[k].exitMm + 1e-3) {
              rec->layers[k].exitMm = std::max(rec->layers[k].exitMm, seg.exit);
              merged = true;
            }
          if (!merged) {
            rec->layers.push_back({seg.part,
                                   hw != nullptr ? hw->Designation() : "",
                                   seg.enter, seg.exit});
            layerOf.push_back(static_cast<size_t>(&seg - stack.data()));
          }
        }
        if (hw == nullptr || seg.enter >= screw->length + 1e-3)
          continue;
        // its washers and nut, in its box
        for (size_t b : bodies)
          box(b);
        if (prof != nullptr && prof->kind == parts::Kind::Nut) {
          // the first nut, and a jam nut tight against it
          if (rec->nut.empty()) {
            rec->nut = hw->Designation();
            nutEnd = seg.exit;
          } else if (seg.enter <= nutEnd + 1e-3)
            nutEnd = std::max(nutEnd, seg.exit);
        }
      }
      if (!rec->nut.empty())
        rec->pastNutMm = screw->length - nutEnd;
    }

    // The LAYERS the shank runs through, hardware left out: a hole there
    // whose axis is off the screw's by more than the clearance round it, or
    // material with no hole at all. Either is a screw drawn through solid
    // metal, which the length rules below would read as some other fault --
    // a plate with no hole is a "blind hole" with nothing to bite
    // (docs/parts/README.md#checking-placed-fasteners).
    {
      // Only the placements the probe found along the shank: a hole's
      // wall is looked for face by face, and the axis crosses few parts.
      const double shank = screw->length;
      std::vector<parts::PlacedBody> layers;
      for (size_t b = 0; b < all.size(); b++) {
        if (owner[b] == i || SoleFastenerOf(flat[owner[b]].part) != nullptr)
          continue;
        const bool crossed = std::any_of(
            stack.begin(), stack.end(), [&](const parts::StackSegment& seg) {
              return seg.occurrence == all[b].occurrence &&
                     seg.partId == all[b].partId && seg.enter < shank;
            });
        if (crossed)
          layers.push_back(all[b]);
      }
      // Off its axis: by more than the radial clearance the hole leaves
      // round this size (none in a tapped one), and a hundredth for the
      // arithmetic.
      constexpr double kAlignTolMm = 0.01;
      for (const parts::BoreOnAxis& b :
           parts::BoresOnAxis(layers, origin, axis, shank, *nominal * 0.5)) {
        const double clearance =
            b.tapped ? 0.0 : std::max(0.0, (b.diameter - *nominal) * 0.5);
        if (b.offset <= clearance + kAlignTolMm)
          continue;
        finding.kind = "misaligned";
        finding.layer = b.part;
        finding.distanceMm = b.offset;
        char off[32];
        std::snprintf(off, sizeof off, "%.2f", b.offset);
        char room[32];
        std::snprintf(room, sizeof room, "%.2f", clearance);
        finding.why = "is not on the axis of its hole in " + b.part +
                      ": the hole (" +
                      (b.feature.empty() ? std::string() : b.feature + ", ") +
                      Mm(b.diameter) + " across) stands " + off +
                      " mm off the screw's axis, " + "and an " + screw->size +
                      " in it has " + room +
                      " mm of radial clearance, so the shank is in the "
                      "hole's wall. Move the hole onto the screw, or re-fit "
                      "the screw from the rim.";
        break;
      }
      if (finding.why.empty()) {
        // No hole: material ON the axis from where the layer begins, within
        // the shank. A floor inside the part is a blind hole's, and the
        // length rules below judge that.
        for (const parts::StackSegment& seg :
             parts::TraverseAxis(layers, origin, axis, 0.0, shank)) {
          const double overlap =
              std::min(seg.exit, shank) - std::max(seg.enter, 0.0);
          if (overlap <= 1e-3)
            continue;
          const parts::StackSegment* in = nullptr;
          for (const parts::StackSegment& s : stack)
            if (s.occurrence == seg.occurrence && s.partId == seg.partId &&
                s.enter <= seg.enter + 1e-3 && s.exit >= seg.enter - 1e-3)
              in = &s;
          const double partEnter =
              in != nullptr ? parts::PartEnter(stack, *in) : seg.enter;
          if (seg.enter - partEnter > 1e-3)
            continue;
          finding.kind = "no_hole";
          finding.layer = seg.part;
          finding.overlapMm = overlap;
          finding.why = "passes through " + seg.part +
                        " where it has no hole: the shank runs " + Mm(overlap) +
                        " through its material from " +
                        Mm(std::max(seg.enter, 0.0)) +
                        " down the axis. Drill the hole -- on the joint's "
                        "pattern, if it has one -- or move the screw into it.";
          break;
        }
      }
      if (!finding.why.empty()) {
        return finding;
      }
    }
    // ITS nut: the FIRST one along the axis, and any jam nut tight against
    // it. Taking the last one found the nut of the bolt facing this one from
    // the other side of the cart — 646 mm away, past the joint, past the
    // grease tray's rail in between — and the joint then read as blind on
    // that rail, so four correct side-shelf bolts were reported as having no
    // thread in a part they do not touch.
    std::string nutStandard; // its own nut's, for the thread past it
    for (const parts::StackSegment& seg : stack) {
      const parts::Profile* rider = riderOn(seg);
      if (rider == nullptr || rider->kind != parts::Kind::Nut)
        continue;
      if (nutEnds <= 0.0) {
        nutEnds = seg.exit;
        for (size_t b = 0; b < all.size() && nutStandard.empty(); b++)
          if (all[b].occurrence == seg.occurrence &&
              all[b].partId == seg.partId)
            if (const FastenerFeature* f = SoleFastenerOf(flat[owner[b]].part))
              nutStandard = f->standard;
      } else if (seg.enter <= nutEnds + 1e-3)
        nutEnds = std::max(nutEnds, seg.exit);
      else
        break;
    }
    // A thread ends a joint the way a nut does — and a screw into a tapped
    // BOSS has no nut to end it, so without this the re-derivation ran on
    // down the axis and reported "0 mm of thread" in whatever it found
    // there. The threads are in the model; nothing was reading them.
    const double threadEnds = parts::ThreadEndAlong(
        others, glm::dvec3(origin), glm::dvec3(axis), screw->size);
    // The SAME answer fit_fastener derived from, from the same helper.
    const auto range = parts::LengthRange(profile->stem, screw->size, nullptr);
    const parts::JointExtent extent = parts::JointEnd(
        stack, onAxis, nutEnds, threadEnds, range ? range->second : 0.0);
    const double grip = extent.end;

    // A nut BURIED IN A PART, which is the other way a joint comes apart and
    // which the rule above would otherwise hide. Bounding the grip at the nut
    // says "the joint ends here" — true only while the nut is clear of the
    // parts. Move a plate in a redesign and leave the hardware behind and the
    // nut ends up INSIDE it: the screw still reaches its own nut, so the
    // length is not what is wrong and nothing else here would say a word.
    //
    // Straddling is the test, not "material beyond the nut". Material beyond
    // a nut is ordinary — the alternator's bolt circle runs on into a cast
    // rib the bolts deliberately do not span — but a part that STARTS before
    // the nut ends and CONTINUES past it has the nut embedded in it, and
    // there is no correct model that looks like that.
    if (nutEnds > 0.0) {
      for (const parts::StackSegment& seg : stack) {
        if (riderOn(seg) != nullptr)
          continue; // hardware; the nut cannot be buried in its own washer
        if (seg.enter >= nutEnds - 1e-3 || seg.exit <= nutEnds + 1e-3)
          continue;
        finding.why = "has its nut buried in " + seg.part +
                      ": that part runs "
                      "from " +
                      Mm(seg.enter) + " to " + Mm(seg.exit) +
                      " down the axis and the nut ends at " + Mm(nutEnds) +
                      ", so the nut is inside the material instead of "
                      "bearing on it and the joint clamps nothing. Something "
                      "moved out from under this fastener — re-fit it from "
                      "the rim.";
        finding.kind = "nut_buried";
        break;
      }
      if (!finding.why.empty()) {
        return finding;
      }
    }
    // TWO DIFFERENT RULES, and applying the through one to a blind joint is
    // what made every blind-hole screw in a model read as too short.
    //
    // A through screw must SPAN its stack: anything less and the nut is not
    // reached. A blind screw must not BOTTOM OUT, and is derived by snapping
    // DOWN to a stocked length, so it is shorter than its hole is deep by
    // construction — "it does not reach the far side" is not a defect there,
    // it is the definition. What can be wrong with a blind screw is that too
    // little thread is engaged in the part it threads into.
    if (!extent.blind) {
      // Past a lock nut, the thread its locking element holds on: the
      // stack it must span ends that far past the nut
      // (docs/parts/README.md#thread-past-a-lock-nut).
      const double past =
          nutEnds > 0.0 ? parts::ThreadPastNut(nutStandard, screw->size) : 0.0;
      if (screw->length < grip - 1e-3) {
        finding.why = "is " + Mm(grip - screw->length) +
                      " too short: its stack is now " + Mm(grip) +
                      " and it is " + Mm(screw->length) +
                      " under the head. Re-fit it, or re-derive from the rim.";
        finding.kind = "too_short";
        return finding;
      }
      if (screw->length < grip + past - 1e-3) {
        finding.why = "stands " + Mm(screw->length - grip) +
                      " past its lock nut, and a lock nut's locking element "
                      "holds on " +
                      Mm(past) +
                      " (two pitches) of thread past it: the stack is " +
                      Mm(grip) + " and it is " + Mm(screw->length) +
                      " under the head. Re-fit it from the rim.";
        finding.kind = "too_short";
        return finding;
      }
      // The other way a stack changes under a screw: it got THINNER (a
      // plate made thinner, the nut following its face in), and the screw
      // now stands out past its nut by more than a stocked length's step.
      // The fit snaps UP to the shortest length that spans, so a screw a
      // shorter stocked length would span is longer than any fit makes.
      const std::optional<double> needed =
          parts::SnapLength(screw->standard, screw->size, grip + past, nullptr);
      if (needed && *needed < screw->length - 1e-3) {
        finding.why = "is longer than its stack needs: the stack is now " +
                      Mm(grip) + ", it is " + Mm(screw->length) +
                      " under the head, and a stocked " + Mm(*needed) +
                      " spans it. Re-fit it from the rim.";
        finding.kind = "too_long";
        return finding;
      }
      return std::nullopt;
    }
    if (screw->length > grip + 1e-3) {
      finding.why = "bottoms out: the hole is " + Mm(grip) +
                    " deep and the screw is " + Mm(screw->length) +
                    " long, so it lands on the floor and clamps nothing.";
      finding.kind = "bottoms_out";
      return finding;
    }
    // Enough thread in the part it threads into — the same bar fit_fastener
    // holds a derivation to (~1x the nominal diameter), asked of the screw
    // that is actually there.
    if (const parts::StackSegment* threads = parts::SegmentAt(stack, grip)) {
      // Into the part, through every body of it (parts::PartEnter).
      const double enter = parts::PartEnter(stack, *threads);
      const double engaged = screw->length - enter;
      if (engaged < *nominal - 1e-3) {
        finding.why = "has only " + Mm(std::max(engaged, 0.0)) +
                      " of thread in " + threads->part + ": an " + screw->size +
                      " needs " + Mm(*nominal) + " to hold, and the hole is " +
                      Mm(grip - enter) +
                      " deep. Use a longer screw, or drill and tap deeper.";
        finding.kind = "thread_short";
        return finding;
      }
    }
    return std::nullopt;
  };

  // Side by side: each screw casts its rays down a 10 m axis through the
  // whole assembly, and a car's 615 took 230 s one after another. Nothing
  // here writes to a shape -- rays and classifiers only read them, as the
  // attachment check's screws do on its workers -- once the boxes the rays
  // are pruned by, memoized ON the shape, are filled here, single-threaded
  // (core/Parallel.h). The findings go back in screw order, and the first
  // screw's exception (by that order) is the one rethrown, so the answer is
  // the serial loop's whatever the thread count.
  for (const parts::PlacedBody& pb : all) {
    glm::dvec3 lo, hi;
    if (pb.body != nullptr && pb.body->shape.IsValid())
      pb.body->shape.GetBoundingBox(lo, hi);
  }
  std::vector<std::optional<FastenerCheck>> judged(screws.size());
  if (stacks)
    report.stacks.resize(screws.size());
  std::vector<std::exception_ptr> failed(screws.size());
  const size_t budget = parallel::Workers();
  parallel::For(
      screws.size(),
      [&](size_t k) {
        ArmOccSignalHandlers();
        try {
          judged[k] = judge(screws[k], stacks ? &report.stacks[k] : nullptr);
        } catch (...) {
          failed[k] = std::current_exception();
        }
      },
      std::min(budget, cad::BooleanWorkers(budget)));
  for (size_t k = 0; k < screws.size(); k++) {
    if (failed[k])
      std::rethrow_exception(failed[k]);
    if (judged[k])
      out.push_back(std::move(*judged[k]));
  }
  return report;
}

std::string BomToCsv(const BomTable& bom) {
  auto field = [](const std::string& s) {
    if (s.find_first_of(",\"\n") == std::string::npos)
      return s;
    std::string quoted = "\"";
    for (char c : s) {
      if (c == '"')
        quoted += '"';
      quoted += c;
    }
    return quoted + "\"";
  };
  // `standard` and `designation` are the two columns a purchase order needs
  // and the panel has no room for: blank on a part somebody made, filled on
  // a bought one, so a filter on either splits the list in two.
  // The printed columns weigh a printed part as it prints (blank for one
  // not printed, or whose print is not stated), and `plates` says where
  // its pieces print ("plate 1 x16; plate 2 x2").
  // `hand` is as_modelled or mirrored: a left and a right of one part are
  // two rows (docs/assemblies/README.md#mirrored-occurrences).
  // `source` (bought | made | unsourced), `vendor`, `part_number`,
  // `process` and `output` say where it comes from and what makes it
  // (docs/assemblies/README.md#part-sources).
  std::string csv =
      "part,configuration,hand,quantity,standard,designation,"
      "source,vendor,part_number,process,output,"
      "material,unit_volume_mm3,unit_mass_g,total_mass_g,"
      "printed_unit_mass_g,printed_total_mass_g,plates,length_mm\n";
  char buf[64];
  auto num = [&buf](double v) {
    snprintf(buf, sizeof buf, "%.6g", v);
    return std::string(buf);
  };
  for (const BomRow& r : bom.rows) {
    csv += field(r.partName) + "," + field(r.configuration) + "," +
           (r.mirrored ? "mirrored" : "as_modelled") + "," +
           std::to_string(r.quantity) + "," + field(r.standard) + "," +
           field(r.designation) + "," + r.source + "," + field(r.vendor) + "," +
           field(r.partNumber) + "," + r.process + "," + field(r.output) + "," +
           field(r.material) + "," + num(r.unitVolume) + ",";
    if (r.massKnown)
      csv += num(r.unitMassG) + "," + num(r.unitMassG * r.quantity);
    else
      csv += ",";
    csv += ",";
    if (r.printed && r.printedKnown)
      csv +=
          num(r.unitPrintedMassG) + "," + num(r.unitPrintedMassG * r.quantity);
    else
      csv += ",";
    std::string plates;
    for (const auto& [name, n] : r.plates)
      plates += (plates.empty() ? "" : "; ") + name + " x" + std::to_string(n);
    csv += "," + field(plates) + ",";
    if (r.lengthMm)
      csv += num(*r.lengthMm);
    csv += "\n";
  }
  // The printed total is the whole as made: printed rows printed, the
  // rest solid; blank when any row's is unknown.
  csv += "total,,,,,,,,,,,,,,";
  if (bom.massKnown)
    csv += num(bom.totalMassG);
  csv += ",,";
  if (bom.madeMassKnown)
    csv += num(bom.totalMadeMassG);
  csv += ",,\n";
  return csv;
}

// At `ui` scope because FastenerActions.cpp formats the same figures in
// its own refusals, and two spellings of "how many millimetres" drift.

// Millimetres as a person writes them: "12 mm", "3.5 mm" — not the six
// decimal places std::to_string gives, which makes a refusal read like a
// stack trace.
std::string Mm(double v) {
  std::ostringstream out;
  out.precision(4);
  // -0.0 prints as "-0", and a refusal reading "the axis meets its face -0 mm
  // out" reads as a broken message rather than a measurement. (-0.0 == 0.0 is
  // true, so this assignment is what normalises the sign.)
  if (v == 0.0)
    v = 0.0;
  out << v << " mm";
  return out.str();
}

} // namespace ui
