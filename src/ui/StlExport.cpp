// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/StlExport.h"

#include "cad/CADKernel.h"
#include "cad/MeshShape.h"
#include "core/Document.h"
#include "core/PrintAllowance.h"
#include "ui/AssemblyActions.h" // FlattenActiveAssembly

#include <cmath>
#include <cstdio>
#include <vector>

namespace ui {

namespace {

std::string Mm(double v) {
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%.4g", v);
  return buf;
}

} // namespace

std::expected<ChordChoice, std::string>
PartChordDeviation(const Document& part, std::optional<double> asked,
                   const std::string& param) {
  if (asked && !(std::isfinite(*asked) && *asked > 0.0))
    return std::unexpected(
        param + " must be a positive chord deviation in mm, not " + Mm(*asked));
  ChordChoice r;
  // What the part's print asks for, when it is printed.
  double printed = 0.0;
  if (const auto& proc = part.PrintProcess()) {
    printed = printfit::StlDeflectionMm(*proc);
    if (const printfit::Table* t = printfit::Find(*proc))
      r.smallestGapSideMm = printfit::SmallestGapSideMm(*t);
  }
  if (asked) {
    r.mm = *asked;
    r.from = "asked";
  } else if (printed > 0.0) {
    r.mm = printed;
    const auto& proc = *part.PrintProcess();
    r.from =
        proc.profile && proc.profile->stlDeflectionMm > 0.0 ? "profile"
        : printfit::BuiltinStlDeflectionMm(proc.process, proc.material) > 0.0
            ? "material"
            : "gap";
  } else {
    r.mm = kUnprintedDeflectionMm;
    r.from = "default";
  }
  if (r.smallestGapSideMm > 0.0)
    r.chordShare = r.mm / r.smallestGapSideMm;
  // Exported as asked -- the caller may know its slicer -- but SAID: a
  // chord may sit its whole deviation inside a round surface, so each side
  // of a gap can close by that much.
  if (asked && printed > 0.0 && *asked > printed + 1e-12) {
    char pct[16];
    std::snprintf(pct, sizeof(pct), "%.0f%%", 100.0 * r.chordShare);
    r.warning = param + " " + Mm(*asked) +
                " mm is coarser than this printed part's print asks (" +
                Mm(printed) + " mm): the chords can take up to " + Mm(*asked) +
                " mm, " + pct + " of the smallest gap (" +
                Mm(r.smallestGapSideMm) + " mm a side)";
  }
  return r;
}

std::expected<StlExportResult, std::string>
ExportPartStl(const Document& part, const std::string& path, int bodyIndex,
              std::optional<double> deflectionMm) {
  const auto chords =
      PartChordDeviation(part, deflectionMm, "stl_deflection_mm");
  if (!chords)
    return std::unexpected(chords.error());
  // Derived reference bodies are other parts' geometry: never exported.
  std::vector<const Body*> bodies;
  for (const Body& b : part.GetBodies())
    if (!b.reference)
      bodies.push_back(&b);
  if (bodies.empty())
    return std::unexpected(
        part.GetBodies().empty()
            ? "no bodies to export"
            : (part.IsReference()
                   ? "this is a reference part; nothing to export"
                   : "only reference bodies (derived ghosts); nothing to "
                     "export"));
  if (bodyIndex >= static_cast<int>(bodies.size()))
    return std::unexpected("body index out of range");

  StlExportResult r;
  r.deflectionMm = chords->mm;
  r.deflectionFrom = chords->from;
  r.smallestGapSideMm = chords->smallestGapSideMm;
  r.chordShare = chords->chordShare;
  r.warning = chords->warning;

  if (bodyIndex >= 0) {
    const Body* only = bodies[static_cast<size_t>(bodyIndex)];
    bodies = {only};
  }
  r.bodies = bodies.size();
  // A mesh body's triangles go out as they are (its triangulation-only
  // shape, which the mesher leaves alone); the B-Rep bodies are fused and
  // meshed at the deflection.
  CADShape shape;
  std::vector<CADShape> shapes, meshes;
  for (const Body* b : bodies) {
    if (b->IsMesh())
      meshes.push_back(cad::TriangulationShape(*b->mesh));
    else
      shapes.push_back(b->shape);
  }
  r.meshBodies = meshes.size();
  if (shapes.size() == 1)
    shape = shapes.front();
  else if (!shapes.empty())
    // STL is single-shape: several bodies are fused, as every CAD does --
    // those that may touch, in one boolean (CADShape::UnionOf).
    shape = CADShape::UnionOf(shapes);
  if (!shapes.empty())
    // Watertightness of the SOURCE B-Rep (not the mesh): a non-watertight
    // input still exports -- the report says whether to trust the STL.
    r.shells = Measure::AnalyzeWatertight(shape);
  if (!meshes.empty()) {
    if (shape.IsValid())
      meshes.insert(meshes.begin(), shape);
    shape = CADShape::CompoundOf(meshes);
  }
  if (!CADKernel::Instance().SaveSTL(path, shape, r.deflectionMm,
                                     kStlAngularDeflectionRad))
    return std::unexpected("could not write " + path);
  return r;
}

std::expected<StlExportResult, std::string>
ExportAssemblyStl(AppState& state, const std::string& path,
                  std::optional<double> deflectionMm) {
  StlExportResult r;
  r.deflectionMm = deflectionMm.value_or(kUnprintedDeflectionMm);
  r.deflectionFrom = deflectionMm ? "asked" : "default";
  // The walk export_visual takes (BuildVisualExportItems): visible leaves at
  // their solved placements, never exploded, derived ghosts left out. In
  // double, not the visual items' float matrices.
  std::vector<CADShape> shapes, meshes;
  for (const assembly::FlatInstance& inst : FlattenActiveAssembly(state)) {
    if (!inst.visible || inst.part == nullptr)
      continue;
    for (const Body& b : inst.part->GetBodies()) {
      if (b.reference || (!b.shape.IsValid() && !b.IsMesh()))
        continue;
      if (b.IsMesh())
        meshes.push_back(
            cad::TriangulationShape(*b.mesh).Transformed(inst.world));
      else
        shapes.push_back(b.shape.Transformed(inst.world));
    }
  }
  r.bodies = shapes.size() + meshes.size();
  r.meshBodies = meshes.size();
  if (r.bodies == 0)
    return std::unexpected("the assembly places no visible body: nothing to "
                           "export");
  if (!shapes.empty())
    // Whether every placed solid is closed: the SOURCE B-Reps, as a part's.
    r.shells = Measure::AnalyzeWatertight(CADShape::CompoundOf(shapes));
  shapes.insert(shapes.end(), meshes.begin(), meshes.end());
  if (!CADKernel::Instance().SaveSTL(path, CADShape::CompoundOf(shapes),
                                     r.deflectionMm, kStlAngularDeflectionRad))
    return std::unexpected("could not write " + path);
  return r;
}

std::string StlExportSummary(const StlExportResult& r) {
  std::string s = "chords " + Mm(r.deflectionMm) + " mm";
  if (r.smallestGapSideMm > 0.0) {
    char pct[16];
    std::snprintf(pct, sizeof(pct), "%.0f%%", 100.0 * r.chordShare);
    s += std::string(", ") + pct + " of the " + Mm(r.smallestGapSideMm) +
         " mm gap a side";
  }
  return s;
}

} // namespace ui
