// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/PrintCheckActions.h"

#include "cad/CADMaterials.h"
#include "core/Document.h"
#include "core/PrintAllowance.h"
#include "core/PrintSettings.h"
#include "core/features/SnapHookFeature.h"
#include "core/mesh/TriMesh.h"
#include "ui/PrintJobActions.h"

#include <cstdio>
#include <stdexcept>

namespace ui {

PrintCheckPlan PreparePrintCheck(AppState& state, const Document& part,
                                 const std::set<uint64_t>* only,
                                 const PrintCheckAsk& ask) {
  PrintCheckPlan plan;
  PrintCheckRun& run = plan.run;
  std::vector<const Body*>& bodies = plan.bodies;
  const auto& all = part.GetBodies();
  for (size_t i = 0; i < all.size(); ++i) {
    // Derived reference bodies are other parts' geometry: never printed,
    // as never exported.
    if (all[i].reference ||
        (all[i].shape.GetShape().IsNull() && !all[i].IsMesh()))
      continue;
    if (only != nullptr && !only->contains(all[i].createdBy))
      continue;
    bodies.push_back(&all[i]);
    run.bodyIndex.push_back(static_cast<int>(i));
  }
  if (bodies.empty())
    throw std::runtime_error(
        all.empty()
            ? "the part has no bodies to print"
            : (part.IsReference()
                   ? "this is a reference part: nothing that prints"
                   : "only reference bodies (derived ghosts): nothing that "
                     "prints"));
  // A mesh body prints when it closes; an open one is refused, naming its
  // holes. A part is checked as meshes or as B-Rep, not as both
  // (docs/interchange/README.md#mesh-bodies).
  size_t meshes = 0;
  for (const Body* b : bodies) {
    if (!b->IsMesh())
      continue;
    meshes++;
    if (!b->mesh->Closed()) {
      const std::vector<double> loops = mesh::BoundaryLoops(*b->mesh);
      char buf[96];
      std::snprintf(buf, sizeof buf, "%zu hole%s, the longest rim %.1f mm",
                    loops.size(), loops.size() == 1 ? "" : "s",
                    loops.empty() ? 0.0 : loops.front());
      throw std::runtime_error(
          "body '" + b->name + "' is an open mesh (" +
          (loops.empty() ? std::string("not edge-manifold") : buf) +
          "), which does not print: close " +
          (loops.size() == 1 ? "it" : "them") +
          " in MeshLab, Blender or the scanning app and re-import it");
    }
  }
  if (meshes > 0 && meshes < bodies.size())
    throw std::runtime_error(
        "check_print reads a part of mesh bodies off their triangles and a "
        "part of B-Rep bodies off their faces; this one mixes them: check "
        "the mesh bodies or the others, with `bodies`");

  printcheck::Options& o = run.options;
  if (ask.up)
    o.up = *ask.up;
  const auto& proc = part.PrintProcess();
  if (proc)
    run.process = printfit::Label(*proc);

  // A limit the caller states, else the process's, else none: an item with
  // no limit is skipped, never judged against a number nobody chose.
  bool overhang = true, bridge = true;
  if (ask.maxOverhangDeg) {
    o.maxOverhangDeg = *ask.maxOverhangDeg;
    run.overhangFrom = "asked";
  } else if (proc && printfit::MaxOverhangDeg(*proc) > 0.0) {
    o.maxOverhangDeg = printfit::MaxOverhangDeg(*proc);
    run.overhangFrom = "process";
    run.overhangSource = printfit::MaxOverhangSource(*proc);
  } else {
    overhang = false;
  }
  if (ask.maxBridgeMm) {
    o.maxBridgeMm = *ask.maxBridgeMm;
    run.bridgeFrom = "asked";
  } else if (proc && printfit::MaxBridgeMm(*proc) > 0.0) {
    o.maxBridgeMm = printfit::MaxBridgeMm(*proc);
    run.bridgeFrom = "process";
    run.bridgeSource = printfit::MaxBridgeSource(*proc);
  } else {
    bridge = false;
  }
  o.overhangAllowanceMm2 = ask.overhangAllowanceMm2.value_or(0.0);
  if (ask.minGapMm) {
    o.gapSideMm = *ask.minGapMm;
    run.gapFrom = "asked";
  } else if (proc) {
    if (const printfit::Table* t = printfit::Find(*proc);
        t != nullptr && printfit::SmallestGapSideMm(*t) > 0.0) {
      o.gapSideMm = printfit::SmallestGapSideMm(*t);
      run.gapFrom = "process";
    }
  }
  // The chords export_stl meshes this print at (ui::ExportPartStl).
  if (ask.stlDeflectionMm) {
    o.stlDeflectionMm = *ask.stlDeflectionMm;
    run.deflectionFrom = "asked";
  } else if (proc && printfit::StlDeflectionMm(*proc) > 0.0) {
    o.stlDeflectionMm = printfit::StlDeflectionMm(*proc);
    run.deflectionFrom =
        proc->profile && proc->profile->stlDeflectionMm > 0.0 ? "profile"
        : printfit::BuiltinStlDeflectionMm(proc->process, proc->material) > 0.0
            ? "material"
            : "gap";
  }

  // The air a face needs over another piece (printfit::MinAirMm): stated,
  // else the print's; a process that is not FDM has none, and says so.
  std::string noAir;
  if (ask.minAirMm) {
    o.minAirMm = *ask.minAirMm;
    run.airFrom = "asked";
  } else if (proc && printfit::MinAirMm(*proc) > 0.0) {
    o.minAirMm = printfit::MinAirMm(*proc);
    run.airFrom = printfit::MinAirFrom(*proc);
    run.airSource = printfit::MinAirSource(*proc);
  } else if (proc) {
    noAir = printfit::MinAirSource(*proc) + "; state min_air_mm";
  }

  // The build volume is the printer's, so only a profile states one
  // (v179): the built-in tables are a process, not a printer, and nothing
  // guesses one.
  if (proc && proc->profile && proc->profile->bedMm) {
    const auto& b = *proc->profile->bedMm;
    o.bedMm = glm::dvec3(b[0], b[1], b[2]);
    o.bedExcludeMm = proc->profile->bedExcludeMm; // v181
  } else if (proc && proc->profile) {
    o.bedNote = "print profile '" + proc->profile->name +
                "' states no bed_mm, the printer's build volume (Settings, "
                "Print profiles; or save_print_profile)";
  } else if (proc) {
    o.bedNote = "the part is printed on the built-in " + run.process +
                " table, which is no printer's: print it with a profile "
                "that states bed_mm";
  } else {
    o.bedNote = "the part has no print process, so no printer to fit "
                "(set_print_process with a profile that states bed_mm)";
  }

  // The slender limit: stated, else the profile's, else the built-in one,
  // unmeasured and said so; a process that is not FDM has none.
  bool slender = true;
  if (ask.slenderRatio) {
    o.slenderRatio = *ask.slenderRatio;
    run.slenderFrom = "asked";
  } else if (proc && printfit::SlenderRatio(*proc) > 0.0) {
    o.slenderRatio = printfit::SlenderRatio(*proc);
    run.slenderFrom = printfit::SlenderFrom(*proc);
    run.slenderSource = printfit::SlenderSource(*proc);
  } else if (proc) {
    o.slenderRatio = 0.0;
    run.slenderSource = printfit::SlenderSource(*proc);
  } else {
    // Unprinted: the built-in limit still says what a standing piece
    // needs, but nothing chose to print it, so the item is skipped.
    slender = false;
  }
  // Each body's brim as the print job writes it: a plate's copy carries its
  // source part's settings.
  o.brimMm.clear();
  for (const Body* b : bodies) {
    const printset::Settings st = PrintOf(state, part, *b).settings;
    o.brimMm.push_back(
        printset::BrimWidening(st.brim.value_or(printset::Brim::None)));
  }

  // What is meant to bend: the part's snap hooks that built, on the bodies
  // being checked, with the printed material's stiffness and what its
  // layers take (docs/tolerances/README.md#flex).
  o.flex.clear();
  if (proc) {
    CADMaterials::MaterialType type;
    const bool known = CADMaterials::MaterialLibrary::TryMaterialTypeFromString(
        proc->material, type);
    for (size_t i = 0; known && i < part.FeatureCount(); ++i) {
      const auto* hook =
          dynamic_cast<const SnapHookFeature*>(part.GetFeature(i));
      if (hook == nullptr || !hook->report.valid || hook->IsSuppressed())
        continue;
      const auto on =
          std::find_if(bodies.begin(), bodies.end(), [&](const Body* b) {
            return b->createdBy == hook->face.featureId;
          });
      if (on == bodies.end())
        continue;
      const auto& row = CADMaterials::MaterialLibrary::GetMaterial(type);
      printcheck::FlexMember m;
      m.name = hook->GetName();
      m.body = static_cast<int>(on - bodies.begin());
      m.axis = hook->report.axis;
      m.thickness = hook->report.toward;
      m.root = hook->report.at;
      // The root fillet on the nose's side: where the bend stretches it.
      const std::string seed = std::to_string(hook->GetId()) + "/" +
                               SnapHookFeature::kRootFilletFront;
      for (const auto& [index, name] : (*on)->elementMap.names)
        if (name == seed || name.rfind(seed + ";", 0) == 0)
          m.rootFace = index;
      m.rootStrainPct = hook->report.strain.rootPct;
      m.youngMPa = row.youngGPa * 1000.0;
      m.interlayerMPa = row.interlayerMPa;
      m.designFactor = hook->report.designFactor;
      o.flex.push_back(std::move(m));
    }
    for (const PrintCheckAsk::Flex& f : ask.flex) {
      const auto on =
          std::find_if(bodies.begin(), bodies.end(),
                       [&](const Body* b) { return b->createdBy == f.body; });
      if (!known || on == bodies.end())
        continue;
      const auto& row = CADMaterials::MaterialLibrary::GetMaterial(type);
      printcheck::FlexMember m;
      m.name = f.name;
      m.body = static_cast<int>(on - bodies.begin());
      m.axis = f.axis;
      m.thickness = f.bends;
      glm::dvec3 lo, hi;
      (*on)->shape.GetBoundingBox(lo, hi, true);
      m.root = 0.5 * (lo + hi);
      m.rootStrainPct = f.rootStrainPct;
      m.youngMPa = row.youngGPa * 1000.0;
      m.interlayerMPa = row.interlayerMPa;
      m.designFactor = f.designFactor > 0.0 ? f.designFactor : 1.0;
      o.flex.push_back(std::move(m));
    }
  }

  plan.meshes = meshes > 0;
  plan.printed = proc.has_value();
  plan.overhang = overhang;
  plan.bridge = bridge;
  plan.slender = slender;
  plan.noAir = noAir;
  return plan;
}

PrintCheckRun RunPrintCheck(PrintCheckPlan plan) {
  PrintCheckRun run = std::move(plan.run);
  const printcheck::Options& o = run.options;
  run.report = plan.meshes ? printcheck::CheckMeshes(plan.bodies, o)
                           : printcheck::Check(plan.bodies, o);
  const std::string unprinted =
      "the part has no print process: set_print_process, or state ";
  if (!plan.overhang) {
    run.report.overhang.status = printcheck::Status::Skipped;
    run.report.overhang.note = unprinted + "max_overhang_deg";
    // The worst angle stands on its own; an area past a limit nobody chose
    // does not.
    run.report.overhang.limitDeg = 0.0;
    run.report.overhang.areaMm2 = 0.0;
    run.report.overhang.faces.clear();
  }
  if (!plan.bridge) {
    run.report.bridges.status = printcheck::Status::Skipped;
    run.report.bridges.note = unprinted + "max_bridge_mm";
    run.report.bridges.limitMm = 0.0;
  }
  if (!o.minAirMm)
    run.report.stacking.note =
        plan.noAir.empty() ? unprinted + "min_air_mm" : plan.noAir;
  if (!plan.printed)
    run.report.flex.note = "the part has no print process, so nothing says "
                           "how a member that bends lies to its layers: "
                           "set_print_process";
  if (!plan.slender) {
    run.report.slender.status = printcheck::Status::Skipped;
    run.report.slender.note = unprinted + "max_slender_ratio";
  } else if (o.slenderRatio <= 0.0) {
    run.report.slender.note = run.slenderSource + "; state max_slender_ratio";
  }
  return run;
}

PrintCheckRun RunPrintCheck(AppState& state, const Document& part,
                            const std::set<uint64_t>* only,
                            const PrintCheckAsk& ask) {
  return RunPrintCheck(PreparePrintCheck(state, part, only, ask));
}

} // namespace ui
