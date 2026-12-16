// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/fem/FemMeshEstimate.h"
#include "core/fem/FemMemory.h"

#include "cad/Integrate.h"
#include "core/features/OffsetFaceFeature.h" // directedit::WallsUnder
#include "core/fem/Calculix.h"               // AvailableMemoryBytes

#include <BRepAdaptor_Surface.hxx>
#include <BRepGProp.hxx>
#include <BRepLProp_SLProps.hxx>
#include <BRepTools.hxx>
#include <BRepTopAdaptor_FClass2d.hxx>
#include <GProp_GProps.hxx>
#include <Precision.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <gp_Pnt2d.hxx>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <memory>
#include <numeric>
#include <vector>

namespace fem {

namespace {

// Netgen's defaults for what the curvature lets a face's size be: h <=
// 1 / (curvature x curvaturesafety), the local size growing from there by
// `grading` a millimetre (MeshingParameters::curvaturesafety, grading).
constexpr double kCurvatureSafety = 2.0;
constexpr double kGrading = 0.3;
constexpr int kSamplesPerSide = 12;

// The curvature-limited size sampled over `face`, graded within it; empty
// when nothing on it is curved enough to be smaller than `flatAbove`.
std::vector<std::pair<double, double>> CurveSizes(const TopoDS_Face& face,
                                                  double flatAbove) {
  std::vector<std::pair<double, double>> out;
  BRepAdaptor_Surface surf(face, true);
  const GeomAbs_SurfaceType type = surf.GetType();
  if (type == GeomAbs_Plane)
    return out;
  double u0 = 0.0, u1 = 0.0, v0 = 0.0, v1 = 0.0;
  BRepTools::UVBounds(face, u0, u1, v0, v1);
  if (!(u1 > u0) || !(v1 > v0))
    return out;
  BRepTopAdaptor_FClass2d inside(face, Precision::PConfusion());
  struct Sample {
    gp_Pnt p;
    double weight;
    double h;
  };
  std::vector<Sample> samples;
  bool curved = false;
  const int n = kSamplesPerSide;
  for (int i = 0; i < n; ++i)
    for (int j = 0; j < n; ++j) {
      const double u = u0 + (u1 - u0) * (i + 0.5) / n;
      const double v = v0 + (v1 - v0) * (j + 0.5) / n;
      if (inside.Perform(gp_Pnt2d(u, v)) != TopAbs_IN)
        continue;
      BRepLProp_SLProps props(surf, u, v, 2, Precision::Confusion());
      const gp_Vec du = props.D1U(), dv = props.D1V();
      const double weight = du.Crossed(dv).Magnitude();
      if (!(weight > 0.0))
        continue;
      double h = std::numeric_limits<double>::infinity();
      if (props.IsCurvatureDefined()) {
        const double k = std::max(std::abs(props.MaxCurvature()),
                                  std::abs(props.MinCurvature()));
        if (k > 1e-9)
          h = 1.0 / (k * kCurvatureSafety);
      }
      curved = curved || h < flatAbove;
      samples.push_back({props.Value(), weight, h});
    }
  if (!curved || samples.empty())
    return out;
  double total = 0.0;
  for (const Sample& s : samples)
    total += s.weight;
  out.reserve(samples.size());
  for (const Sample& s : samples) {
    double h = s.h;
    for (const Sample& o : samples)
      h = std::min(h, o.h + kGrading * s.p.Distance(o.p));
    out.emplace_back(s.weight / total, h);
  }
  return out;
}

std::string DescribeAt(const TopoDS_Shape& shape, int index, double areaMm2) {
  int i = 0;
  for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More(); ex.Next(), ++i) {
    if (i != index)
      continue;
    GProp_GProps props;
    BRepGProp::SurfaceProperties(ex.Current(), props);
    const gp_Pnt c = props.CentreOfMass();
    char buf[160];
    std::snprintf(buf, sizeof buf,
                  "the face of %.0f mm2 centred at (%.1f, %.1f, %.1f)", areaMm2,
                  c.X(), c.Y(), c.Z());
    return buf;
  }
  return {};
}

} // namespace

MeshWalls MeasureWalls(const TopoDS_Shape& shape) {
  MeshWalls w;
  if (shape.IsNull())
    return w;
  for (TopExp_Explorer ex(shape, TopAbs_SOLID); ex.More(); ex.Next()) {
    cad::IntegrateOptions volumeOnly;
    volumeOnly.area = false;
    w.volumeMm3 += std::abs(cad::Integrate(ex.Current(), volumeOnly).volume);
  }
  std::vector<int> all;
  // A size no curvature restricts: past the shape's own extent nothing does.
  const double flatAbove = AutoMeshSize(shape) * 15.0;
  for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More(); ex.Next()) {
    GProp_GProps props;
    BRepGProp::SurfaceProperties(ex.Current(), props);
    w.faceAreaMm2.push_back(std::abs(props.Mass()));
    w.faceCurveSizes.push_back(
        CurveSizes(TopoDS::Face(ex.Current()), flatAbove));
    all.push_back(static_cast<int>(all.size()));
  }
  w.areaMm2 = std::accumulate(w.faceAreaMm2.begin(), w.faceAreaMm2.end(), 0.0);
  w.faceWallMm.assign(all.size(), 0.0);
  const auto walls = directedit::WallsUnder(shape, all);
  for (size_t f = 0; f < walls.size(); ++f) {
    if (!walls[f])
      continue;
    w.faceWallMm[f] = walls[f]->thickness;
    if (w.thinnestFace < 0 || walls[f]->thickness < w.thinnestMm) {
      w.thinnestFace = static_cast<int>(f);
      w.thinnestMm = walls[f]->thickness;
    }
  }
  if (w.thinnestFace >= 0)
    w.thinnestAt =
        DescribeAt(shape, w.thinnestFace,
                   w.faceAreaMm2[static_cast<size_t>(w.thinnestFace)]);
  return w;
}

MeshEstimate EstimateMesh(const TopoDS_Shape& shape,
                          const MeshSettings& settings) {
  const double size =
      settings.maxSize > 0.0 ? settings.maxSize : AutoMeshSize(shape);
  MeshEstimate e =
      settings.walls
          ? EstimateFromWalls(*settings.walls, size, settings.faceSizes)
          : EstimateFromWalls(MeasureWalls(shape), size, settings.faceSizes);
  e.solveBytes = static_cast<uint64_t>(
      e.tets * static_cast<double>(settings.solveBytesPerTet));
  return e;
}

std::optional<FemMesh> MeshWithinMemory(const TopoDS_Shape& shape,
                                        MeshSettings settings,
                                        std::string* error) {
  if (!settings.walls)
    settings.walls = std::make_shared<const MeshWalls>(MeasureWalls(shape));
  if (settings.availableBytes == 0) {
    settings.availableBytes = AvailableMemoryBytes();
    settings.availableFromMachine = true;
  }
  const MeshEstimate e = EstimateMesh(shape, settings);
  TraceMemoryEstimate("mesh", 0, static_cast<uint64_t>(e.tets),
                      std::max(e.bytes, e.solveBytes));
  if (std::string why = MeshMemoryRefusal(e, settings.availableBytes);
      !why.empty()) {
    if (error)
      *error = RecordMeshMemoryRefusal(e, settings.availableBytes,
                                       settings.availableFromMachine,
                                       std::move(why));
    return std::nullopt;
  }
  return Mesh(shape, settings, error);
}

} // namespace fem
