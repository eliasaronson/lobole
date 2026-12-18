// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/StlExport.h"

#include "cad/CADKernel.h"
#include "cad/MeshShape.h"

#include "core/BodyMode.h" // SolidsOverlapAt
#include "core/Document.h"
#include "core/MeshCollide.h"
#include "core/PrintAllowance.h"
#include "ui/AssemblyActions.h" // FlattenActiveAssembly
#include <Precision.hxx>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <numeric>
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

namespace {
// The non-reference bodies an export writes (derived reference bodies are
// other parts' geometry, never exported), only `bodyIndex`'s when >= 0.
std::expected<std::vector<const Body*>, std::string>
ExportedBodies(const Document& part, int bodyIndex) {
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
  if (bodyIndex >= 0)
    return std::vector<const Body*>{bodies[static_cast<size_t>(bodyIndex)]};
  return bodies;
}

// Which of `shapes` may meet: their boxes overlap, and their triangles at
// `deflectionMm` come within twice the deflection of both (each triangle
// lies within its deflection of the surface it stands for), or one lies
// inside the other. Pairs that pass neither are clear of each other, and
// fusing them would only cost the kernel's intersection of every face:
// meshing gears 0.1 mm apart, whose boxes all overlap, made a planetary's
// export spend 10 s fusing five pieces that do not touch.
std::vector<std::vector<size_t>> MayMeet(const std::vector<CADShape>& shapes,
                                         double deflectionMm) {
  const size_t n = shapes.size();
  std::vector<glm::dvec3> lo(n), hi(n);
  for (size_t i = 0; i < n; i++)
    shapes[i].GetBoundingBox(lo[i], hi[i]);
  std::vector<std::shared_ptr<const collide::Mesh>> meshes(n);
  const auto meshOf = [&](size_t i) {
    if (!meshes[i])
      meshes[i] = collide::Mesh::Build(shapes[i], deflectionMm);
    return meshes[i];
  };
  std::vector<size_t> parent(n);
  std::iota(parent.begin(), parent.end(), size_t{0});
  const auto find = [&](size_t x) {
    while (parent[x] != x)
      x = parent[x] = parent[parent[x]];
    return x;
  };
  const glm::dmat4 at(1.0);
  for (size_t i = 0; i < n; i++)
    for (size_t j = i + 1; j < n; j++) {
      const glm::dvec3 pad(Precision::Confusion());
      if (!glm::all(glm::lessThanEqual(lo[i] - pad, hi[j] + pad)) ||
          !glm::all(glm::lessThanEqual(lo[j] - pad, hi[i] + pad)))
        continue; // the boxes apart: UnionOf would not fuse them either
      const auto a = meshOf(i), b = meshOf(j);
      bool meet = !a || !b || a->Empty() || b->Empty();
      if (!meet) {
        const double cutoff = 2.0 * (a->Deflection() + b->Deflection()) + 1e-3;
        meet = a->AnyWithin(at, *b, at, cutoff).has_value() ||
               a->OneInsideOther(at, *b, at);
      }
      if (meet)
        parent[std::max(find(i), find(j))] = std::min(find(i), find(j));
    }
  std::vector<std::vector<size_t>> groups(n);
  for (size_t i = 0; i < n; i++)
    groups[find(i)].push_back(i);
  std::erase_if(groups, [](const std::vector<size_t>& g) { return g.empty(); });
  return groups;
}

// The solid the bodies make together: `shapes` with those that meet fused,
// checked, or the shapes as they are when the kernel got a fuse wrong, `why`
// then naming the bodies and what was wrong with it. Those that cannot meet
// at `deflectionMm` (MayMeet) are written as they are, unfused.
CADShape FusedOrApart(const std::vector<CADShape>& shapes,
                      const std::vector<std::string>& names,
                      double deflectionMm, std::string& why) {
  if (shapes.size() > 1 && deflectionMm > 0.0) {
    const std::vector<std::vector<size_t>> apart =
        MayMeet(shapes, deflectionMm);
    if (apart.size() > 1) {
      std::vector<CADShape> pieces;
      for (const std::vector<size_t>& g : apart) {
        std::vector<CADShape> s;
        std::vector<std::string> nm;
        for (const size_t i : g) {
          s.push_back(shapes[i]);
          nm.push_back(names[i]);
        }
        std::string w;
        pieces.push_back(s.size() == 1 ? s.front()
                                       : FusedOrApart(s, nm, 0.0, w));
        if (!w.empty())
          why += (why.empty() ? "" : "; ") + w;
      }
      return CADShape::CompoundOf(pieces);
    }
  }
  std::vector<std::vector<size_t>> groups;
  CADShape fused = CADShape::UnionOf(shapes, &groups);
  if (groups.empty() && fused.IsValid())
    return fused; // no boolean ran
  if (!fused.IsValid()) {
    why = "OpenCASCADE could not fuse them";
  } else {
    // A union holds each of its operands and no more than all of them.
    double sum = 0.0, largest = 0.0;
    for (const CADShape& s : shapes) {
      sum += s.Volume();
      largest = std::max(largest, s.Volume());
    }
    const double v = fused.Volume(), tol = 1e-6 * sum;
    const Measure::GeometryReport report = Measure::CheckGeometry(fused);
    if (v < largest - tol || v > sum + tol)
      why = "fused, they hold " + Mm(v) + " mm3, and apart " + Mm(sum) + " mm3";
    else if (!report.valid)
      why = "fused, they are not a valid solid (" +
            (report.reasons.empty() ? std::string("BRepCheck rejects it")
                                    : report.reasons.front()) +
            ")";
    else if (const auto at = SolidsOverlapAt(fused))
      why = "fused, two solids still overlap at (" + Mm(at->x) + ", " +
            Mm(at->y) + ", " + Mm(at->z) + ")";
    else
      return fused;
  }
  std::string which;
  for (const std::vector<size_t>& g : groups)
    for (const size_t i : g)
      which += (which.empty() ? "'" : ", '") + names[i] + "'";
  why = "bodies " + which +
        " touch or overlap and were written as they are, "
        "each its own shell: " +
        why + ". A Boolean union of them in the part says where they go wrong";
  return CADShape::CompoundOf(shapes);
}
} // namespace

std::expected<StlExportResult, std::string>
ExportPartStl(const Document& part, const std::string& path, int bodyIndex,
              std::optional<double> deflectionMm) {
  const auto chords =
      PartChordDeviation(part, deflectionMm, "stl_deflection_mm");
  if (!chords)
    return std::unexpected(chords.error());
  const auto exported = ExportedBodies(part, bodyIndex);
  if (!exported)
    return std::unexpected(exported.error());
  const std::vector<const Body*>& bodies = *exported;

  StlExportResult r;
  r.deflectionMm = chords->mm;
  r.deflectionFrom = chords->from;
  r.smallestGapSideMm = chords->smallestGapSideMm;
  r.chordShare = chords->chordShare;
  r.warning = chords->warning;

  r.bodies = bodies.size();
  // A mesh body's triangles go out as they are (its triangulation-only
  // shape, which the mesher leaves alone); the B-Rep bodies are fused and
  // meshed at the deflection.
  CADShape shape;
  std::vector<CADShape> shapes, meshes;
  std::vector<std::string> names;
  for (const Body* b : bodies) {
    if (b->IsMesh()) {
      meshes.push_back(cad::TriangulationShape(*b->mesh));
    } else {
      shapes.push_back(b->shape);
      names.push_back(b->name);
    }
  }
  r.meshBodies = meshes.size();
  if (shapes.size() == 1)
    shape = shapes.front();
  else if (!shapes.empty()) {
    // STL is one soup of triangles, and a slicer fills what it encloses:
    // bodies that meet are fused, so no wall runs through the solid they
    // make together -- in one boolean (CADShape::UnionOf), checked.
    std::string apart;
    shape = FusedOrApart(shapes, names, r.deflectionMm, apart);
    if (!apart.empty())
      r.warning += (r.warning.empty() ? "" : "; ") + apart;
  }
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

std::expected<BrepExportResult, std::string>
ExportPartBrep(const Document& part, const std::string& path, int bodyIndex) {
  const auto bodies = ExportedBodies(part, bodyIndex);
  if (!bodies)
    return std::unexpected(bodies.error());
  BrepExportResult r;
  r.bodies = bodies->size();
  std::vector<CADShape> shapes;
  for (const Body* b : *bodies) {
    if (b->IsMesh()) {
      // Its triangulation, which BREP keeps whole.
      shapes.push_back(cad::TriangulationShape(*b->mesh));
      continue;
    }
    shapes.push_back(b->shape);
    if (const std::string why = Measure::InvalidReasons(b->shape);
        !why.empty()) {
      r.valid = false;
      r.warning += (r.warning.empty() ? "body '" : "; body '") + b->name +
                   "' is not a valid solid (" + why + ")";
    }
  }
  if (!r.valid)
    r.warning += ": written as the part has it";
  if (!CADKernel::Instance().SaveBREP(path, shapes.size() == 1
                                                ? shapes.front()
                                                : CADShape::CompoundOf(shapes)))
    return std::unexpected(
        "OpenCASCADE could not write " + path +
        " (BRepTools::Write failed: the disk full or the file not writable, "
        "or a shape it cannot write -- run check_geometry)");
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
