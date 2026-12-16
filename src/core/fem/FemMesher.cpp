// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/fem/FemMesher.h"
#include "cad/Integrate.h"
#include "core/fem/FemMemory.h"

#include "common/Logger.h"

#include <BRepAdaptor_Surface.hxx>
#include <BRepBndLib.hxx>
#include <BRepGProp.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <GProp_GProps.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Edge.hxx>

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <limits>
#include <map>
#include <mutex>
#include <string>
#include <vector>

#ifdef HAVE_NETGEN
// Netgen's C++ meshing interface. Every netgen symbol is confined to this
// translation unit. OCCGEOMETRY gates the OCCGeometry class in occgeom.hpp and
// is defined here (locally) rather than globally; the ABI-matching defines
// (PARALLEL, -fabi-version=17, ...) come from the nglib target in CMakeLists.
// See the FEM0 spike: the C nglib API cannot attribute surface elements to OCC
// faces, and mismatching netgen's build defines heap-corrupts the process.
#define OCCGEOMETRY
#include <meshing.hpp>
#include <occgeom.hpp>
#endif

namespace fem {

namespace {

// Auto element size when the study leaves it at 0: a fraction of the bounding
// box diagonal, the same adaptive spirit as CADKernel tessellation deflection.
double AutoSize(const TopoDS_Shape& shape) {
  Bnd_Box box;
  BRepBndLib::Add(shape, box);
  if (box.IsVoid())
    return 1.0;
  double xmin, ymin, zmin, xmax, ymax, zmax;
  box.Get(xmin, ymin, zmin, xmax, ymax, zmax);
  const double diag =
      std::sqrt((xmax - xmin) * (xmax - xmin) + (ymax - ymin) * (ymax - ymin) +
                (zmax - zmin) * (zmax - zmin));
  return diag > 0 ? diag / 15.0 : 1.0;
}

// The volume of every solid of `shape` (mm^3; 0 for one with none), and in
// `error` how well it is known: the face-by-face integrator's uncertainty
// (docs/inspect/README.md#the-face-by-face-integrator).
[[maybe_unused]] double ShapeVolume(const TopoDS_Shape& shape, double& error) {
  double v = 0.0;
  error = 0.0;
  cad::IntegrateOptions volumeOnly;
  volumeOnly.area = false;
  for (TopExp_Explorer ex(shape, TopAbs_SOLID); ex.More(); ex.Next()) {
    const cad::Integral m = cad::Integrate(ex.Current(), volumeOnly);
    v += std::abs(m.volume);
    error += m.volumeUncertainty;
  }
  return v;
}

// Normalized tetrahedron shape quality from its four corners, in [0,1]:
// 72*sqrt(3) * V / (sum of squared edge lengths)^(3/2). 1 for a regular tet,
// -> 0 for a sliver. Midside nodes don't enter the linear shape metric.
double TetQuality(const glm::dvec3& a, const glm::dvec3& b, const glm::dvec3& c,
                  const glm::dvec3& d) {
  const double vol = std::abs(glm::dot(b - a, glm::cross(c - a, d - a))) / 6.0;
  double sumSq = 0.0;
  const glm::dvec3 p[4] = {a, b, c, d};
  for (int i = 0; i < 4; ++i)
    for (int j = i + 1; j < 4; ++j) {
      const glm::dvec3 e = p[i] - p[j];
      sumSq += glm::dot(e, e);
    }
  if (sumSq <= 0)
    return 0.0;
  const double q = 72.0 * std::sqrt(3.0) * vol / std::pow(sumSq, 1.5);
  return q < 0 ? 0 : (q > 1 ? 1 : q);
}

// WHERE the face is, in the model, not just which slot it occupies in a
// list the caller cannot see. "face 13 of 90" is unresolvable — the numbering
// is OCC's explorer order, no RPC hands it out, and the body name in the
// message is the last feature that touched the shape. Its kind, its area and
// its middle are enough to find it by eye or by list_elements.
std::string DescribeFace(const TopTools_IndexedMapOfShape& faceMap,
                         int oneBased) {
  if (oneBased < 1 || oneBased > faceMap.Extent())
    return "face not in the map";
  const TopoDS_Face face = TopoDS::Face(faceMap(oneBased));
  const char* kind = "a face";
  switch (BRepAdaptor_Surface(face).GetType()) {
  case GeomAbs_Plane:
    kind = "a plane";
    break;
  case GeomAbs_Cylinder:
    kind = "a cylinder";
    break;
  case GeomAbs_Cone:
    kind = "a cone";
    break;
  case GeomAbs_Sphere:
    kind = "a sphere";
    break;
  case GeomAbs_Torus:
    kind = "a torus";
    break;
  case GeomAbs_BSplineSurface:
  case GeomAbs_BezierSurface:
    kind = "a spline surface";
    break;
  default:
    break;
  }
  GProp_GProps props;
  BRepGProp::SurfaceProperties(face, props);
  const gp_Pnt c = props.CentreOfMass();
  const auto mm = [](double v) {
    std::string s = std::to_string(v);
    const size_t dot = s.find('.');
    return dot == std::string::npos ? s : s.substr(0, dot + 3);
  };
  std::string out = std::string(kind) + ", area " + mm(props.Mass()) +
                    " mm2, centred at (" + mm(c.X()) + ", " + mm(c.Y()) + ", " +
                    mm(c.Z()) + ")";
  // A sliver edge is the usual reason, and it is invisible: BRepCheck passes
  // it and no picture shows a 5e-6 mm edge. Say so, and where.
  double shortest = 1e30;
  gp_Pnt at;
  for (TopExp_Explorer ex(face, TopAbs_EDGE); ex.More(); ex.Next()) {
    const TopoDS_Edge& e = TopoDS::Edge(ex.Current());
    if (BRep_Tool::Degenerated(e))
      continue;
    GProp_GProps lp;
    BRepGProp::LinearProperties(e, lp);
    if (lp.Mass() < shortest) {
      shortest = lp.Mass();
      at = lp.CentreOfMass();
    }
  }
  if (shortest < 1e-3) {
    char buf[200];
    std::snprintf(buf, sizeof buf,
                  "; it has an edge %.2g mm long at (%.2f, %.2f, %.2f) -- "
                  "two faces meant to coincide that miss by that much",
                  shortest, at.X(), at.Y(), at.Z());
    out += buf;
  }
  return out;
}

// ---- The mesh estimate (docs/simulation/README.md#the-mesh-estimate) ----
//
// Netgen meshes a wall thinner than its element size ONE element through
// (flat tets, not tets the wall's size), and holds its size on a curved face
// to about 1 / (curvature x curvaturesafety), graded from there. So each
// face gets its share of the volume (by area) and the size there, h =
// min(maxh, a refinement, its curvature's size at each sample:
// MeshWalls::faceCurveSizes), and the cells of that share are counted, one
// layer through its wall t at least:
//   cells = sum_f (A_f / S) V / (h_f^2 min(h_f, t_f)),
// kTetsPerCell a cell of a wall no thicker than h (one layer of flat tets)
// and kTetsPerCellThick a cell of one that is filled.
// After the surface phase the same sum is taken over the triangles Netgen
// made (each one's own edge for h, its face's wall for t), with
// kTetsPerCellSurface.
//
// FITTED to Netgen 6.2.2605 (tests/test_fem_mesh_estimate.cpp's hidden
// "[mesh-calibrate]" case prints the table; peak bytes are the process's
// VmHWM over the call, malloc trimmed first). A 60 x 60 plate, a tube of
// 15 mm radius and 80 long, and an 80 x 40 x 20 sealed box skin, each wall
// t thick, meshed at h (t @ h: made, and made / estimated before / after
// the surface):
//   plate 0.5 @ 0.5: 111 k tets, 289 MB  1.29 / 1.29  @ 1.5: 1.19 / 1.18
//   plate 1   @ 1:    25 k,       74 MB  1.16 / 1.16  @ 3:   1.25 / 1.17
//   plate 2   @ 2:   6.2 k,       18 MB  1.16 / 1.17  @ 6:   1.46 / 1.19
//   tube  0.5 @ 0.5: 203 k,      557 MB  1.14 / 1.15  @ 1.5: 1.16 / 1.16
//   tube  1   @ 10:  1.0 k (its curvature sets it)    1.21 / 1.20
//   tube  2   @ 20:  0.9 k (the same)                 1.07 / 1.17
//   skin  0.5 @ 0.5: 304 k,      627 MB  1.16 / 1.15  @ 1.5: 1.16 / 1.16
//   skin  1   @ 1:    74 k,      187 MB  1.15 / 1.15  @ 3:   1.13 / 1.17
// with the constants at 6 (the table's ratios: kTetsPerCell = 7 and
// kTetsPerCellSurface = 6.6 centre them), and a carbon front wing (2.2 L of
// 1.1-1.8 mm skin over 1.25 m2, spline airfoils): at h 40, 20 and 10 its
// surface was 275-310 k triangles whatever h said, 517 k tets at h 20 (peak
// 1.36 GB, 133 s), 562 k estimated before and 673 k after the surface. A
// mesh under ~1000 tets is set by the part's faces and edges, not h (a
// plate 2 mm thick at h 40: 300 tets): kMinTetsPerFace. Peak bytes ran
// 2.1-3.0 KB a tet past 10 k tets (the wing 2.6 KB): kBytesPerTet = 3 KB.
// A filled wall, the plate 10 mm thick meshed finer than it (made /
// estimated at 6 a cell, before / after): h 5 1.1 k tets 0.56 / 0.65,
// h 3 6.0 k 0.64 / 0.69, h 2 23 k 0.72 / 0.78, h 1.2 69 k (57 MB) 0.48 /
// 0.51 -- about 4 a cell, kTetsPerCellThick, and 830 B a tet,
// kBytesPerTetThick; a body's bytes a tet are blended by its thin share.
constexpr double kTetsPerCell = 7.0;
constexpr double kTetsPerCellSurface = 6.6;
constexpr double kTetsPerCellThick = 4.0;
constexpr double kMinTetsPerFace = 20.0;
constexpr double kNodesPerTet = 2.0;
constexpr double kBaseBytes = 5e6;
constexpr double kBytesPerTet = 3000.0;
constexpr double kBytesPerTetThick = 900.0;

std::atomic<std::size_t> gNetgenRuns{0};

std::string Count(double n) {
  char buf[32];
  if (n >= 1e6)
    std::snprintf(buf, sizeof buf, "%.1fM", n / 1e6);
  else if (n >= 1e4)
    std::snprintf(buf, sizeof buf, "%.0fk", n / 1e3);
  else
    std::snprintf(buf, sizeof buf, "%.0f", n);
  return buf;
}

std::string Bytes(double bytes) {
  char buf[32];
  if (bytes >= 1e9)
    std::snprintf(buf, sizeof buf, "%.1f GB", bytes / 1e9);
  else
    std::snprintf(buf, sizeof buf, "%.0f MB", bytes / 1e6);
  return buf;
}

std::string Area(double mm2) {
  char buf[32];
  if (mm2 >= 1e4)
    std::snprintf(buf, sizeof buf, "%.2f m2", mm2 / 1e6);
  else
    std::snprintf(buf, sizeof buf, "%.0f mm2", mm2);
  return buf;
}

// The cells of each face's share of the volume over the cell its size and
// wall set: a wall no thicker than the size is one layer (thin), a thicker
// one is filled (thick), and Netgen puts a different number of tets in a
// cell of each.
struct Cells {
  double thin = 0.0, thick = 0.0;
  void Add(double shareVolume, double h, double t) {
    if (!(h > 0.0) || !(t > 0.0))
      return;
    const double c = shareVolume / (h * h * std::min(h, t));
    (h >= t ? thin : thick) += c;
  }
  double Total() const { return thin + thick; }
  double Tets(double perThinCell) const {
    return perThinCell * thin + kTetsPerCellThick * thick;
  }
  // The share of the tets that are in thin walls.
  double ThinShare(double perThinCell) const {
    const double all = Tets(perThinCell);
    return all > 0.0 ? perThinCell * thin / all : 1.0;
  }
};

} // namespace

std::size_t NetgenRuns() { return gNetgenRuns.load(); }

uint64_t MeshBytesForTets(double tets, double thinShare) {
  const double perTet = kBytesPerTetThick + (kBytesPerTet - kBytesPerTetThick) *
                                                std::clamp(thinShare, 0.0, 1.0);
  return static_cast<uint64_t>(kBaseBytes + perTet * std::max(0.0, tets));
}

MeshEstimate
EstimateFromWalls(const MeshWalls& walls, double sizeMm,
                  const std::vector<std::pair<int, double>>& faceSizes) {
  MeshEstimate e;
  e.sizeMm = sizeMm;
  e.meanWallMm = walls.MeanWallMm();
  e.thinnestMm = walls.thinnestMm;
  e.thinnestAt = walls.thinnestAt;
  e.sheetAreaMm2 = 0.5 * walls.areaMm2;
  if (!(sizeMm > 0.0) || !(walls.volumeMm3 > 0.0))
    return e;
  std::map<int, double> refined;
  for (const auto& [face, size] : faceSizes)
    if (size > 0.0) {
      auto [it, fresh] = refined.emplace(face, size);
      if (!fresh)
        it->second = std::min(it->second, size);
    }
  const double S = walls.areaMm2;
  Cells cells, flatCells;
  if (S > 0.0 && !walls.faceAreaMm2.empty()) {
    for (size_t f = 0; f < walls.faceAreaMm2.size(); ++f) {
      const double t = f < walls.faceWallMm.size() && walls.faceWallMm[f] > 0.0
                           ? walls.faceWallMm[f]
                           : e.meanWallMm;
      double h = sizeMm;
      if (auto it = refined.find(static_cast<int>(f)); it != refined.end())
        h = std::min(h, it->second);
      const double share = walls.faceAreaMm2[f] / S * walls.volumeMm3;
      flatCells.Add(share, h, t);
      if (f < walls.faceCurveSizes.size() && !walls.faceCurveSizes[f].empty())
        for (const auto& [weight, curveH] : walls.faceCurveSizes[f])
          cells.Add(weight * share, std::min(h, curveH), t);
      else
        cells.Add(share, h, t);
    }
  } else {
    cells.thick = walls.volumeMm3 / (sizeMm * sizeMm * sizeMm);
    flatCells = cells;
  }
  e.curveFactor = flatCells.Total() > 0.0
                      ? cells.Tets(kTetsPerCell) / flatCells.Tets(kTetsPerCell)
                      : 1.0;
  const double wall = walls.thinnestMm > 0.0 ? walls.thinnestMm : e.meanWallMm;
  e.wallSizeMm = wall > 0.0 && wall < sizeMm ? wall : 0.0;
  // A coarse mesh of a small part is set by its faces and edges, not its
  // size: a floor of kMinTetsPerFace a face.
  e.tets =
      std::max(cells.Tets(kTetsPerCell),
               kMinTetsPerFace * static_cast<double>(walls.faceAreaMm2.size()));
  e.nodes = kNodesPerTet * e.tets;
  e.bytes = MeshBytesForTets(e.tets, cells.ThinShare(kTetsPerCell));
  return e;
}

std::string RecordMeshMemoryRefusal(const MeshEstimate& e,
                                    uint64_t availableBytes, bool machine,
                                    std::string message) {
  return RefuseForMemory({"mesh", 0, static_cast<uint64_t>(e.tets),
                          std::max(e.bytes, e.solveBytes), availableBytes,
                          std::move(message), machine});
}

std::string MeshMemoryRefusal(const MeshEstimate& e, uint64_t availableBytes) {
  const uint64_t peak = std::max(e.bytes, e.solveBytes);
  if (availableBytes == 0 || peak == 0 ||
      static_cast<double>(peak) <=
          kMeshRefuseShare * static_cast<double>(availableBytes))
    return {};
  const std::string from = e.fromSurface ? " (estimated from the " +
                                               Count(e.surfaceTriangles) +
                                               " surface triangles Netgen made)"
                                         : std::string();
  char buf[400];
  std::snprintf(buf, sizeof buf, "~%s tets%s: ~%s to mesh",
                Count(e.tets).c_str(), from.c_str(),
                Bytes(static_cast<double>(e.bytes)).c_str());
  std::string out = buf;
  if (e.solveBytes > 0) {
    std::snprintf(buf, sizeof buf,
                  " and ~%s for the static solve to assemble its "
                  "stiffness (%.0f KB an element)",
                  Bytes(static_cast<double>(e.solveBytes)).c_str(),
                  e.tets > 0.0 ? e.solveBytes / e.tets / 1e3 : 0.0);
    out += buf;
  }
  std::snprintf(buf, sizeof buf,
                ", and this instance has %s (past %.0f %% of it the "
                "mesh is not started)",
                Bytes(static_cast<double>(availableBytes)).c_str(),
                100.0 * kMeshRefuseShare);
  out += buf;
  // What sets the count.
  const bool thin = e.wallSizeMm > 0.0;
  const bool curved = e.curveFactor > 2.0;
  if (thin) {
    std::snprintf(buf, sizeof buf,
                  "; its walls are %.2f mm (twice its volume over its area) "
                  "over %s",
                  e.meanWallMm, Area(e.sheetAreaMm2).c_str());
    out += buf;
    if (e.thinnestMm > 0.0) {
      std::snprintf(buf, sizeof buf, ", %.2f mm at the thinnest", e.thinnestMm);
      out += buf;
      if (!e.thinnestAt.empty())
        out += " (under " + e.thinnestAt + ")";
    }
    out += ", which Netgen meshes one element through";
  }
  if (curved) {
    std::snprintf(buf, sizeof buf,
                  "%s its curved faces hold Netgen's elements finer than "
                  "the mesh size (%.3g mm), %.0f times the elements that "
                  "size alone gives, so a coarser mesh_size barely shrinks "
                  "it",
                  thin ? ", and" : ";", e.sizeMm, e.curveFactor);
    out += buf;
  } else {
    std::snprintf(buf, sizeof buf,
                  "%s the mesh size (%.3g mm) sets the count: a coarser "
                  "mesh_size, with refinements where the stress is, "
                  "shrinks it",
                  thin ? ", and" : ";", e.sizeMm);
    out += buf;
  }
  if (thin)
    out += ". A wall this thin is a shell's to model: set_sim_geometry "
           "{shells: [{faces: one side of the wall}]} solves it as shell "
           "elements (docs/simulation/README.md#shell-studies), and a "
           "symmetry cut (set_sim_geometry) halves a solid model";
  else
    out += ". A symmetry cut (set_sim_geometry) halves the model";
  return out;
}

double AutoMeshSize(const TopoDS_Shape& shape) { return AutoSize(shape); }

#ifdef HAVE_NETGEN

namespace {

// Netgen keeps every shape's meshing properties (a face's maxh among them)
// in a STATIC table keyed by shape (OCCGeometry::global_shape_property_
// indices / global_shape_properties), shared by every mesh in the process
// and not thread-safe. OCCGeometry's constructor copies a shape's entry into
// its own GeometryFace, and OCCGeometry::MeshFace adds an entry for every
// face it meshes, refined or not. So one lock covers a whole Mesh() -- from
// setting the properties until the volume mesh and its second order are done
// -- and every entry for a shape of ours is taken out again when it returns
// (docs/simulation/README.md#meshing).
std::mutex& NetgenTableMutex() {
  static std::mutex m;
  return m;
}

// Netgen has no remove call: the indexed map is rebuilt without the shapes
// of `shape`, each dropped entry reset to the default properties first, so
// nothing of ours outlives the mesh (the table would otherwise grow with
// every run and hold every meshed copy alive). Caller holds the lock.
void ForgetNetgenProperties(const TopoDS_Shape& shape) {
  TopTools_IndexedMapOfShape ours;
  TopExp::MapShapes(shape, ours);
  ours.Add(shape);
  auto& index = netgen::OCCGeometry::global_shape_property_indices;
  auto& props = netgen::OCCGeometry::global_shape_properties;
  bool any = false;
  for (int i = 1; i <= index.Extent() && !any; ++i)
    any = ours.Contains(index(i));
  if (!any)
    return;
  TopTools_IndexedMapOfShape keptIndex;
  std::vector<netgen::ShapeProperties> keptProps;
  for (int i = 1; i <= index.Extent(); ++i) {
    if (ours.Contains(index(i))) {
      if (static_cast<size_t>(i - 1) < props.size())
        props[i - 1] = netgen::ShapeProperties{};
      continue;
    }
    keptIndex.Add(index(i));
    keptProps.push_back(static_cast<size_t>(i - 1) < props.size()
                            ? std::move(props[i - 1])
                            : netgen::ShapeProperties{});
  }
  index = std::move(keptIndex);
  props = std::move(keptProps);
}

// The estimate from the surface Netgen made: each triangle's share of the
// volume over the cell its own edge and its face's wall set.
MeshEstimate SurfaceEstimate(const netgen::Mesh& m, const MeshWalls& walls,
                             const MeshEstimate& before) {
  MeshEstimate e = before;
  e.fromSurface = true;
  const int nse = m.GetNSE();
  std::vector<double> area(static_cast<size_t>(std::max(nse, 0)));
  std::vector<double> edge(area.size());
  std::vector<int> face(area.size());
  double S = 0.0;
  for (netgen::SurfaceElementIndex si(0); si < nse; ++si) {
    const netgen::Element2d& se = m[si];
    if (se.GetNP() < 3)
      continue;
    const netgen::Point<3> a = m[se.PNum(1)], b = m[se.PNum(2)],
                           c = m[se.PNum(3)];
    const netgen::Vec<3> ab = b - a, ac = c - a, bc = c - b;
    const size_t i = static_cast<size_t>(int(si));
    area[i] = 0.5 * Cross(ab, ac).Length();
    edge[i] = (ab.Length() + ac.Length() + bc.Length()) / 3.0;
    face[i] = m.GetFaceDescriptor(se.GetIndex()).SurfNr() - 1;
    S += area[i];
  }
  if (!(S > 0.0))
    return e;
  const double V = walls.volumeMm3;
  const double mean = walls.MeanWallMm();
  Cells cells;
  for (size_t i = 0; i < area.size(); ++i) {
    const int f = face[i];
    const double t = f >= 0 &&
                             static_cast<size_t>(f) < walls.faceWallMm.size() &&
                             walls.faceWallMm[f] > 0.0
                         ? walls.faceWallMm[f]
                         : mean;
    cells.Add(area[i] / S * V, edge[i], t);
  }
  e.surfaceTriangles = static_cast<double>(std::max(nse, 0));
  e.tets = cells.Tets(kTetsPerCellSurface);
  e.nodes = kNodesPerTet * e.tets;
  e.bytes = MeshBytesForTets(e.tets, cells.ThinShare(kTetsPerCellSurface));
  return e;
}

} // namespace

bool Available() { return true; }

int NetgenPropertyEntries(const TopoDS_Shape& shape) {
  std::lock_guard<std::mutex> lock(NetgenTableMutex());
  TopTools_IndexedMapOfShape ours;
  TopExp::MapShapes(shape, ours);
  ours.Add(shape);
  const auto& index = netgen::OCCGeometry::global_shape_property_indices;
  int n = 0;
  for (int i = 1; i <= index.Extent(); ++i)
    if (ours.Contains(index(i)))
      ++n;
  return n;
}

std::optional<FemMesh> Mesh(const TopoDS_Shape& shape,
                            const MeshSettings& settings, std::string* error) {
  auto fail = [&](const std::string& m) -> std::optional<FemMesh> {
    if (error)
      *error = m;
    return std::nullopt;
  };
  if (shape.IsNull())
    return fail("cannot mesh a null shape");

  // OCC face index (our TopExp_Explorer 0-based order) for a netgen surfnr.
  // The FEM0 spike verified geo.fmap agrees with the explorer order, but we
  // resolve through OCC's own IndexedMap rather than assume it.
  TopTools_IndexedMapOfShape faceMap;
  TopExp::MapShapes(shape, TopAbs_FACE, faceMap);

  // The property table, held for the whole mesh and emptied of our shapes
  // on every way out, an exception's included.
  std::lock_guard<std::mutex> lock(NetgenTableMutex());
  struct Forget {
    const TopoDS_Shape& shape;
    ~Forget() { ForgetNetgenProperties(shape); }
  } forget{shape};

  std::optional<std::pair<MeshEstimate, std::string>> refusedOnMemory;
  try {
    netgen::MeshingParameters mp;
    mp.maxh = settings.maxSize > 0 ? settings.maxSize : AutoSize(shape);
    mp.uselocalh = true;
    mp.optsteps3d = 3;

    // Per-face refinements through the face's shape properties, as Netgen's
    // python `face.maxh` sets them: Netgen grades that size into the face's
    // edges and the volume behind it. The legacy SetFaceMaxH array sized the
    // face's own triangles only, so a fine face met coarse tets head on and
    // left slivers (one gave a peak 50 % high). Set BEFORE the geometry is
    // built: OCCGeometry's constructor copies each face's properties then.
    // A refinement also takes the grading from Netgen's 0.3 to 0.2, which
    // lifts the worst tet of a refined hole from ~0.13-0.25 to ~0.35.
    bool refined = false;
    for (const auto& [faceIndex, size] : settings.faceSizes) {
      if (size <= 0 || faceIndex < 0 || faceIndex >= faceMap.Extent())
        continue;
      netgen::ShapeProperties& prop =
          netgen::OCCGeometry::GetProperties(faceMap(faceIndex + 1));
      prop.maxh = std::min(prop.maxh, size);
      refined = true;
    }
    if (refined)
      mp.grading = 0.2;

    gNetgenRuns.fetch_add(1);
    netgen::OCCGeometry geo(shape);

    auto ngmesh = std::make_shared<netgen::Mesh>();
    // Non-owning geometry handle: the mesh must not free our stack geometry.
    ngmesh->SetGeometry(std::shared_ptr<netgen::NetgenGeometry>(
        &geo, [](netgen::NetgenGeometry*) {}));

    // Surface phase first, then verify every face actually meshed, then the
    // volume phase. Netgen's volume mesher walks into corrupt memory when
    // handed an incomplete surface mesh (measured: "SURFACE MESHING ERROR
    // OCCURRED IN 2 FACES" followed by a double-free abort that took the
    // whole app down) — the failure must be caught BETWEEN the phases,
    // where it is still a clean, reportable error.
    mp.perfstepsstart = netgen::MESHCONST_ANALYSE;
    mp.perfstepsend = netgen::MESHCONST_OPTSURFACE;
    int rc = geo.GenerateMesh(ngmesh, mp);
    if (rc != 0)
      return fail("surface meshing failed (netgen returned " +
                  std::to_string(rc) + ")");
    for (int i = 0; i < geo.facemeshstatus.Size(); ++i)
      if (geo.facemeshstatus[i] <= 0)
        return fail("surface meshing failed on face " + std::to_string(i + 1) +
                    " of " + std::to_string(geo.facemeshstatus.Size()) + " (" +
                    DescribeFace(faceMap, i + 1) +
                    ") — the shape may have sliver/degenerate faces, or the "
                    "mesh size may not suit its smallest features. Refine "
                    "the model there, or Refine the body to heal the seams "
                    "a long boolean chain leaves");
    // The estimate again, from the triangles Netgen made, and the volume
    // phase not started past the limit
    // (docs/simulation/README.md#the-mesh-estimate).
    MeshEstimate before, after;
    if (settings.walls) {
      before = EstimateFromWalls(*settings.walls, mp.maxh, settings.faceSizes);
      before.solveBytes = static_cast<uint64_t>(
          before.tets * static_cast<double>(settings.solveBytesPerTet));
      after = SurfaceEstimate(*ngmesh, *settings.walls, before);
      after.solveBytes = static_cast<uint64_t>(
          after.tets * static_cast<double>(settings.solveBytesPerTet));
      TraceMemoryEstimate("mesh_surface", 0, static_cast<uint64_t>(after.tets),
                          std::max(after.bytes, after.solveBytes));
      if (std::string why = MeshMemoryRefusal(after, settings.availableBytes);
          !why.empty()) {
        // Refused outside the try: the refusal's hook may throw (a test's
        // skip, FemMemory.h), which the catch-all below would read as
        // Netgen's.
        refusedOnMemory.emplace(after, std::move(why));
        goto refused_on_memory;
      }
    }
    mp.perfstepsstart = netgen::MESHCONST_MESHVOLUME;
    mp.perfstepsend = netgen::MESHCONST_OPTVOLUME;
    rc = geo.GenerateMesh(ngmesh, mp);
    if (rc != 0) {
      // Where to look: the smallest face and the thinnest wall. Netgen
      // says only that it failed, and a sliver a cut left on a wall (a
      // slot 0.5 mm into a 2 mm wall) is what it fails on; the body name
      // alone sent a generator bisecting features.
      std::string where;
      int smallest = 0;
      double smallestArea = std::numeric_limits<double>::infinity();
      for (int i = 1; i <= faceMap.Extent(); ++i) {
        GProp_GProps g;
        BRepGProp::SurfaceProperties(faceMap(i), g);
        if (g.Mass() < smallestArea) {
          smallestArea = g.Mass();
          smallest = i;
        }
      }
      if (smallest > 0) {
        char area[64];
        std::snprintf(area, sizeof area, "%.3g mm2", smallestArea);
        where += "; its smallest face is face " + std::to_string(smallest) +
                 " of " + std::to_string(faceMap.Extent()) + " (" +
                 DescribeFace(faceMap, smallest) + ", " + area + ")";
      }
      if (settings.walls && settings.walls->thinnestMm > 0.0) {
        char wall[96];
        std::snprintf(wall, sizeof wall,
                      "; its thinnest wall is %.3g mm against a %.3g mm "
                      "element",
                      settings.walls->thinnestMm, mp.maxh);
        where += wall;
        if (!settings.walls->thinnestAt.empty())
          where += " (" + settings.walls->thinnestAt + ")";
      }
      return fail("volume meshing failed (netgen returned " +
                  std::to_string(rc) + ")" + where +
                  ": a sliver or a wall thinner than the mesh is where it "
                  "usually fails -- check_geometry, or a finer mesh_size_mm "
                  "there");
    }

    // Second order with geometry adaption: midside nodes projected onto the
    // true surface rather than linearly interpolated.
    geo.GetRefinement().MakeSecondOrder(*ngmesh);

    const int np = ngmesh->GetNP();
    const int ne = ngmesh->GetNE();
    const int nse = ngmesh->GetNSE();
    if (np <= 0 || ne <= 0)
      return fail("meshing produced an empty mesh");

    FemMesh out;
    out.nodes.resize(np);
    for (int i = 1; i <= np; ++i) {
      const auto& pt = (*ngmesh)[netgen::PointIndex(i)];
      out.nodes[i - 1] = glm::dvec3(pt(0), pt(1), pt(2));
    }

    // netgen tet10 PNum -> our canonical slot (see FemMesh doc + FEM0 spike):
    //   corners 1..4; PNum 5..10 = edges (1,2)(1,3)(1,4)(2,3)(2,4)(3,4).
    static const int kTetRemap[10] = {1, 2, 3, 4, 5, 8, 6, 7, 9, 10};
    out.tets.reserve(ne);
    double worst = 1.0;
    for (netgen::ElementIndex ei(0); ei < ne; ++ei) {
      const netgen::Element& el = (*ngmesh)[ei];
      if (el.GetNP() != 10)
        return fail("expected tet10 elements from second-order meshing");
      std::array<int, 10> t;
      for (int k = 0; k < 10; ++k)
        t[k] = int(el.PNum(kTetRemap[k])) - 1;
      out.tets.push_back(t);
      out.tetDomain.push_back(std::max(0, el.GetIndex() - 1));
      worst = std::min(worst, TetQuality(out.nodes[t[0]], out.nodes[t[1]],
                                         out.nodes[t[2]], out.nodes[t[3]]));
    }

    // netgen tri6 PNum -> canonical (corners 1..3; PNum 4,5,6 = edges
    // (2,3)(1,3)(1,2)); canonical is corners then edges (0,1)(1,2)(2,0).
    static const int kTriRemap[6] = {1, 2, 3, 6, 4, 5};
    out.boundary.reserve(nse);
    for (netgen::SurfaceElementIndex si(0); si < nse; ++si) {
      const netgen::Element2d& se = (*ngmesh)[si];
      if (se.GetNP() != 6)
        continue; // skip any non-tri6 facets defensively
      const int surfnr = ngmesh->GetFaceDescriptor(se.GetIndex()).SurfNr();
      FemMesh::BoundaryTri tri;
      for (int k = 0; k < 6; ++k)
        tri.nodes[k] = int(se.PNum(kTriRemap[k])) - 1;
      // surfnr is 1-based over the same map as our 0-based face index.
      tri.faceIndex = surfnr - 1;
      out.boundary.push_back(tri);
    }

    // Midside nodes projected onto a tight curve can fold an element
    // (docs/simulation/README.md#curved-elements-that-fold): those are
    // straightened, and one still folded after is refused.
    // The mesh fills its shape, or it is not that shape's mesh: measured
    // before anything is straightened, which moves the boundary off it.
    out.stats.volumeMm3 = MeshVolume(out);
    out.stats.shapeVolumeMm3 =
        ShapeVolume(shape, out.stats.shapeVolumeErrorMm3);
    if (std::string why = MeshVolumeRefusal(out, out.stats.shapeVolumeMm3,
                                            out.stats.shapeVolumeErrorMm3);
        !why.empty())
      return fail(why);
    const std::size_t moved = StraightenFoldedTets(out);
    if (moved)
      LOG_INFO("fem mesh: straightened {} midside nodes of elements their "
               "curved edges folded",
               moved);
    if (std::string why = FoldedTetRefusal(out); !why.empty())
      return fail(why);

    out.stats.straightenedNodes = moved;
    out.stats.nodeCount = std::size_t(np);
    out.stats.tetCount = std::size_t(ne);
    out.stats.worstQuality = worst;
    out.stats.estimate = before;
    out.stats.surfaceEstimate = after;
    out.stats.availableBytes = settings.availableBytes;
    if (settings.walls)
      LOG_INFO("fem mesh: estimated {:.0f} tets ({:.0f} from the surface), "
               "made {}",
               before.tets, after.tets, ne);
    return out;
  } catch (const std::exception& e) {
    return fail(std::string("meshing failed: ") + e.what());
  } catch (...) {
    return fail("meshing failed (netgen threw an unknown exception)");
  }
refused_on_memory:
  return fail(RecordMeshMemoryRefusal(
      refusedOnMemory->first, settings.availableBytes,
      settings.availableFromMachine, std::move(refusedOnMemory->second)));
}

std::optional<ShellFaceMesh> MeshShellFaces(const TopoDS_Shape& shape,
                                            const std::vector<int>& faces,
                                            const MeshSettings& settings,
                                            std::string* error) {
  auto fail = [&](const std::string& m) -> std::optional<ShellFaceMesh> {
    if (error)
      *error = m;
    return std::nullopt;
  };
  if (shape.IsNull())
    return fail("cannot mesh a null shape");
  std::vector<TopoDS_Shape> all;
  for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More(); ex.Next())
    all.push_back(ex.Current());
  // The faces as one compound: they share the solid's edges, so Netgen
  // meshes those once and the triangles either side conform.
  TopoDS_Compound picked;
  BRep_Builder builder;
  builder.MakeCompound(picked);
  for (const int f : faces) {
    if (f < 0 || f >= static_cast<int>(all.size()))
      return fail("face " + std::to_string(f) + " is not one of the body's " +
                  std::to_string(all.size()));
    builder.Add(picked, all[f]);
  }
  std::lock_guard<std::mutex> lock(NetgenTableMutex());
  struct Forget {
    const TopoDS_Shape& shape;
    ~Forget() { ForgetNetgenProperties(shape); }
  } forget{picked};
  try {
    netgen::MeshingParameters mp;
    mp.maxh = settings.maxSize > 0 ? settings.maxSize : AutoSize(shape);
    mp.uselocalh = true;
    bool refined = false;
    for (const auto& [faceIndex, size] : settings.faceSizes) {
      if (size <= 0 ||
          std::find(faces.begin(), faces.end(), faceIndex) == faces.end())
        continue;
      netgen::ShapeProperties& prop =
          netgen::OCCGeometry::GetProperties(all[faceIndex]);
      prop.maxh = std::min(prop.maxh, size);
      refined = true;
    }
    for (const auto& [at, size] : settings.pointSizes) {
      if (size <= 0)
        continue;
      mp.meshsize_points.Append(netgen::MeshingParameters::MeshSizePoint(
          netgen::Point<3>(at.x, at.y, at.z), size));
      refined = true;
    }
    if (refined)
      mp.grading = 0.2;
    gNetgenRuns.fetch_add(1);
    netgen::OCCGeometry geo(picked, 2);
    auto ngmesh = std::make_shared<netgen::Mesh>();
    ngmesh->SetGeometry(std::shared_ptr<netgen::NetgenGeometry>(
        &geo, [](netgen::NetgenGeometry*) {}));
    mp.perfstepsstart = netgen::MESHCONST_ANALYSE;
    mp.perfstepsend = netgen::MESHCONST_OPTSURFACE;
    const int rc = geo.GenerateMesh(ngmesh, mp);
    if (rc != 0)
      return fail("surface meshing failed (netgen returned " +
                  std::to_string(rc) + ")");
    TopTools_IndexedMapOfShape faceMap;
    TopExp::MapShapes(picked, TopAbs_FACE, faceMap);
    for (int i = 0; i < geo.facemeshstatus.Size(); ++i)
      if (geo.facemeshstatus[i] <= 0)
        return fail("surface meshing failed on a picked face (" +
                    DescribeFace(faceMap, i + 1) +
                    "): it may be a sliver, or the mesh size may not suit "
                    "its smallest features");
    // The compound's faces back to the body's.
    std::vector<int> original(faceMap.Extent(), -1);
    for (int k = 1; k <= faceMap.Extent(); ++k)
      for (const int f : faces)
        if (all[f].IsSame(faceMap(k))) {
          original[k - 1] = f;
          break;
        }
    ShellFaceMesh out;
    const int np = ngmesh->GetNP();
    out.nodes.resize(np);
    for (int i = 1; i <= np; ++i) {
      const auto& pt = (*ngmesh)[netgen::PointIndex(i)];
      out.nodes[i - 1] = glm::dvec3(pt(0), pt(1), pt(2));
    }
    const int nse = ngmesh->GetNSE();
    out.tris.reserve(nse);
    out.triFace.reserve(nse);
    for (netgen::SurfaceElementIndex si(0); si < nse; ++si) {
      const netgen::Element2d& se = (*ngmesh)[si];
      if (se.GetNP() != 3)
        return fail("expected triangles from Netgen's surface mesh");
      const int surfnr = ngmesh->GetFaceDescriptor(se.GetIndex()).SurfNr();
      const int face =
          surfnr >= 1 && surfnr <= static_cast<int>(original.size())
              ? original[surfnr - 1]
              : -1;
      if (face < 0)
        return fail("Netgen's surface mesh named a face that was not picked");
      out.tris.push_back(
          {int(se.PNum(1)) - 1, int(se.PNum(2)) - 1, int(se.PNum(3)) - 1});
      out.triFace.push_back(face);
    }
    if (out.tris.empty())
      return fail("the picked faces meshed to no triangles");
    // One node where two faces' meshes meet: Netgen gives a shared edge's
    // points to each face it bounds, so coincident points are merged (to
    // a millionth of the size), and the faces' triangles join.
    {
      const double tol = 1e-6 * mp.maxh;
      std::map<std::array<long long, 3>, std::vector<int>> grid;
      std::vector<int> to(out.nodes.size(), -1);
      std::vector<glm::dvec3> kept;
      const auto cell = [&](const glm::dvec3& p) {
        return std::array<long long, 3>{std::llround(p.x / (10 * tol)),
                                        std::llround(p.y / (10 * tol)),
                                        std::llround(p.z / (10 * tol))};
      };
      for (size_t i = 0; i < out.nodes.size(); ++i) {
        const glm::dvec3& p = out.nodes[i];
        const auto c = cell(p);
        int found = -1;
        for (long long dx = -1; dx <= 1 && found < 0; ++dx)
          for (long long dy = -1; dy <= 1 && found < 0; ++dy)
            for (long long dz = -1; dz <= 1 && found < 0; ++dz) {
              const auto it = grid.find({c[0] + dx, c[1] + dy, c[2] + dz});
              if (it == grid.end())
                continue;
              for (const int k : it->second)
                if (glm::length(kept[k] - p) <= tol) {
                  found = k;
                  break;
                }
            }
        if (found < 0) {
          found = static_cast<int>(kept.size());
          kept.push_back(p);
          grid[c].push_back(found);
        }
        to[i] = found;
      }
      // Points no triangle uses (Netgen keeps a vertex or two) are dropped.
      std::vector<int> used(kept.size(), -1);
      std::vector<glm::dvec3> nodes;
      for (auto& t : out.tris)
        for (int& v : t) {
          const int k = to[v];
          if (used[k] < 0) {
            used[k] = static_cast<int>(nodes.size());
            nodes.push_back(kept[k]);
          }
          v = used[k];
        }
      out.nodes = std::move(nodes);
    }
    LOG_INFO("fem shell mesh: {} faces, {} triangles, {} nodes", faces.size(),
             out.tris.size(), out.nodes.size());
    return out;
  } catch (const std::exception& e) {
    return fail(std::string("surface meshing failed: ") + e.what());
  } catch (...) {
    return fail("surface meshing failed (netgen threw an unknown exception)");
  }
}

#else // !HAVE_NETGEN

bool Available() { return false; }

std::optional<ShellFaceMesh> MeshShellFaces(const TopoDS_Shape&,
                                            const std::vector<int>&,
                                            const MeshSettings&,
                                            std::string* error) {
  if (error)
    *error = "built without FEM support (Netgen not found at build time)";
  return std::nullopt;
}

int NetgenPropertyEntries(const TopoDS_Shape&) { return 0; }

std::optional<FemMesh> Mesh(const TopoDS_Shape&, const MeshSettings&,
                            std::string* error) {
  if (error)
    *error = "built without FEM support (Netgen not found at build time)";
  return std::nullopt;
}

#endif // HAVE_NETGEN

// --- Curved tet10 that fold ------------------------------------------------

namespace {

// det J of tet `X` at natural point (r, s, t): J_jk = sum_i dN_i/dk X_i[j],
// with the solver's shape functions (FemSolverInternal.h, TetShapeGrad).
double DetJ(const glm::dvec3 X[10], double r, double s, double t) {
  const double L[4] = {1 - r - s - t, r, s, t};
  static const double dL[4][3] = {
      {-1, -1, -1}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
  static const int edge[6][2] = {{0, 1}, {1, 2}, {0, 2},
                                 {0, 3}, {1, 3}, {2, 3}};
  double J[3][3] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}};
  const auto add = [&](const glm::dvec3& x, const double g[3]) {
    for (int j = 0; j < 3; ++j)
      for (int k = 0; k < 3; ++k)
        J[j][k] += g[k] * x[j];
  };
  for (int i = 0; i < 4; ++i) {
    const double f = 4 * L[i] - 1;
    const double g[3] = {f * dL[i][0], f * dL[i][1], f * dL[i][2]};
    add(X[i], g);
  }
  for (int e = 0; e < 6; ++e) {
    const int a = edge[e][0], b = edge[e][1];
    double g[3];
    for (int k = 0; k < 3; ++k)
      g[k] = 4 * (dL[a][k] * L[b] + L[a] * dL[b][k]);
    add(X[4 + e], g);
  }
  return J[0][0] * (J[1][1] * J[2][2] - J[1][2] * J[2][1]) -
         J[0][1] * (J[1][0] * J[2][2] - J[1][2] * J[2][0]) +
         J[0][2] * (J[1][0] * J[2][1] - J[1][1] * J[2][0]);
}

// The 20 multi-indices of degree 3 over four barycentric coordinates: the
// lattice det J is sampled on, and the Bernstein basis it is written in.
struct Cubic {
  int idx[20][4];
  double toBernstein[20][20]; // Bernstein coefficients from lattice values
  Cubic() {
    int n = 0;
    for (int i = 0; i <= 3; ++i)
      for (int j = 0; j <= 3 - i; ++j)
        for (int k = 0; k <= 3 - i - j; ++k) {
          idx[n][0] = i;
          idx[n][1] = j;
          idx[n][2] = k;
          idx[n][3] = 3 - i - j - k;
          ++n;
        }
    // M[p][q] = B_q(lattice point p) = 3!/(q!) prod L_p^q; invert it.
    static const double fact[4] = {1, 1, 2, 6};
    double M[20][40];
    for (int p = 0; p < 20; ++p)
      for (int q = 0; q < 20; ++q) {
        double v = 6.0;
        for (int c = 0; c < 4; ++c)
          v *= std::pow(idx[p][c] / 3.0, idx[q][c]) / fact[idx[q][c]];
        M[p][q] = v;
        M[p][20 + q] = p == q ? 1.0 : 0.0;
      }
    for (int c = 0; c < 20; ++c) {
      int piv = c;
      for (int r = c + 1; r < 20; ++r)
        if (std::abs(M[r][c]) > std::abs(M[piv][c]))
          piv = r;
      for (int k = 0; k < 40; ++k)
        std::swap(M[c][k], M[piv][k]);
      const double d = M[c][c];
      for (int k = 0; k < 40; ++k)
        M[c][k] /= d;
      for (int r = 0; r < 20; ++r)
        if (r != c && M[r][c] != 0.0) {
          const double f = M[r][c];
          for (int k = 0; k < 40; ++k)
            M[r][k] -= f * M[c][k];
        }
    }
    for (int p = 0; p < 20; ++p)
      for (int q = 0; q < 20; ++q)
        toBernstein[p][q] = M[p][20 + q];
  }
};
const Cubic& TheCubic() {
  static const Cubic c;
  return c;
}

using Bary = std::array<double, 4>;

// Whether det J keeps `sign` over the sub-tet with barycentric corners `c`:
// +1 proven, -1 not (with `at`, the natural point found), 0 undecided at the
// depth cap (every sample right, the bound not yet tight).
int Certify(const glm::dvec3 X[10], const std::array<Bary, 4>& c, int sign,
            int depth, Bary& at) {
  const Cubic& cu = TheCubic();
  double v[20];
  for (int p = 0; p < 20; ++p) {
    Bary b{0, 0, 0, 0};
    for (int k = 0; k < 4; ++k)
      for (int m = 0; m < 4; ++m)
        b[m] += (cu.idx[p][k] / 3.0) * c[k][m];
    v[p] = sign * DetJ(X, b[1], b[2], b[3]);
    if (!(v[p] > 0.0)) {
      at = b;
      return -1;
    }
  }
  bool proven = true;
  for (int q = 0; q < 20 && proven; ++q) {
    double bq = 0.0;
    for (int p = 0; p < 20; ++p)
      bq += cu.toBernstein[q][p] * v[p];
    proven = bq > 0.0;
  }
  if (proven)
    return 1;
  constexpr int kMaxDepth = 5;
  if (depth >= kMaxDepth)
    return 0;
  const auto mid = [&](int a, int b) {
    Bary m;
    for (int k = 0; k < 4; ++k)
      m[k] = 0.5 * (c[a][k] + c[b][k]);
    return m;
  };
  const Bary m01 = mid(0, 1), m02 = mid(0, 2), m03 = mid(0, 3), m12 = mid(1, 2),
             m13 = mid(1, 3), m23 = mid(2, 3);
  const std::array<Bary, 4> sub[8] = {
      {c[0], m01, m02, m03}, {m01, c[1], m12, m13}, {m02, m12, c[2], m23},
      {m03, m13, m23, c[3]}, {m01, m02, m03, m13},  {m01, m02, m12, m13},
      {m02, m03, m13, m23},  {m02, m12, m13, m23}};
  int worst = 1;
  for (const auto& s : sub) {
    const int r = Certify(X, s, sign, depth + 1, at);
    if (r < 0)
      return -1;
    worst = std::min(worst, r);
  }
  return worst;
}

// Whether tet `t` folds against `sign`; `at` the point where it does.
bool Folds(const FemMesh& mesh, std::size_t t, int sign, glm::dvec3& at) {
  glm::dvec3 X[10];
  for (int i = 0; i < 10; ++i)
    X[i] = mesh.nodes[mesh.tets[t][i]];
  const std::array<Bary, 4> whole = {Bary{1, 0, 0, 0}, Bary{0, 1, 0, 0},
                                     Bary{0, 0, 1, 0}, Bary{0, 0, 0, 1}};
  Bary b;
  if (Certify(X, whole, sign, 0, b) >= 0)
    return false;
  // The natural point's place: the shape functions at it.
  const double L[4] = {b[0], b[1], b[2], b[3]};
  static const int edge[6][2] = {{0, 1}, {1, 2}, {0, 2},
                                 {0, 3}, {1, 3}, {2, 3}};
  at = glm::dvec3(0.0);
  for (int i = 0; i < 4; ++i)
    at += L[i] * (2 * L[i] - 1) * X[i];
  for (int e = 0; e < 6; ++e)
    at += 4 * L[edge[e][0]] * L[edge[e][1]] * X[4 + e];
  return true;
}

} // namespace

int MeshOrientation(const FemMesh& mesh) {
  std::size_t pos = 0, neg = 0;
  for (const auto& t : mesh.tets) {
    const glm::dvec3 a = mesh.nodes[t[0]];
    const double v =
        glm::dot(mesh.nodes[t[1]] - a,
                 glm::cross(mesh.nodes[t[2]] - a, mesh.nodes[t[3]] - a));
    (v >= 0 ? pos : neg) += 1;
  }
  if (pos == 0 && neg == 0)
    return 0;
  return pos >= neg ? 1 : -1;
}

std::vector<TetFold> FoldedTets(const FemMesh& mesh, std::size_t limit) {
  std::vector<TetFold> out;
  const int sign = MeshOrientation(mesh);
  if (sign == 0)
    return out;
  for (std::size_t t = 0; t < mesh.tets.size() && out.size() < limit; ++t) {
    glm::dvec3 at;
    if (Folds(mesh, t, sign, at))
      out.push_back({static_cast<int>(t), at});
  }
  return out;
}

std::string FoldedTetRefusal(const FemMesh& mesh) {
  const std::vector<TetFold> f = FoldedTets(mesh, 1);
  if (f.empty())
    return "";
  char buf[160];
  std::snprintf(buf, sizeof buf, "(%.4g, %.4g, %.4g) mm", f[0].at.x, f[0].at.y,
                f[0].at.z);
  return "the mesh has an element that folds: its curved edges turn it inside "
         "out at " +
         std::string(buf) + " (element " + std::to_string(f[0].tet + 1) +
         " of " + std::to_string(mesh.tets.size()) +
         "), so it cannot be integrated; a finer mesh size there, or a "
         "larger fillet radius, gives the curve more elements";
}

TetMeasure MeasureTet(const FemMesh& mesh, std::size_t tet, int sign) {
  TetMeasure m;
  const auto& t = mesh.tets[tet];
  glm::dvec3 X[10];
  for (int i = 0; i < 10; ++i)
    X[i] = mesh.nodes[t[i]];
  m.shape = TetQuality(X[0], X[1], X[2], X[3]);
  double len = 0.0;
  for (int i = 0; i < 4; ++i)
    for (int j = i + 1; j < 4; ++j)
      len += glm::length(X[i] - X[j]);
  m.size = len / 6.0;
  const Cubic& cu = TheCubic();
  double lo = 0.0, hi = 0.0;
  for (int p = 0; p < 20; ++p) {
    const double d =
        (sign < 0 ? -1.0 : 1.0) *
        DetJ(X, cu.idx[p][1] / 3.0, cu.idx[p][2] / 3.0, cu.idx[p][3] / 3.0);
    lo = p == 0 ? d : std::min(lo, d);
    hi = p == 0 ? d : std::max(hi, d);
  }
  m.jacobian = hi > 0.0 ? std::clamp(lo / hi, -1.0, 1.0) : -1.0;
  return m;
}

double MeshVolume(const FemMesh& mesh) {
  // Closed Newton-Cotes of degree 3 on a tetrahedron: the corners at 1/40
  // and the face centres at 9/40 of the reference volume, 1/6.
  static const double pts[8][3] = {{0, 0, 0},
                                   {1, 0, 0},
                                   {0, 1, 0},
                                   {0, 0, 1},
                                   {1.0 / 3, 1.0 / 3, 1.0 / 3},
                                   {0, 1.0 / 3, 1.0 / 3},
                                   {1.0 / 3, 0, 1.0 / 3},
                                   {1.0 / 3, 1.0 / 3, 0}};
  double v = 0.0;
  for (const auto& t : mesh.tets) {
    glm::dvec3 X[10];
    for (int i = 0; i < 10; ++i)
      X[i] = mesh.nodes[t[i]];
    double e = 0.0;
    for (int p = 0; p < 8; ++p)
      e += (p < 4 ? 1.0 : 9.0) * DetJ(X, pts[p][0], pts[p][1], pts[p][2]);
    v += std::abs(e) / 240.0;
  }
  return v;
}

double MeshVolumeSlack(const FemMesh& mesh, double volume, double shapeError) {
  double slack = 0.0;
  for (const FemMesh::BoundaryTri& tri : mesh.boundary) {
    const glm::dvec3 a = mesh.nodes[tri.nodes[0]], b = mesh.nodes[tri.nodes[1]],
                     c = mesh.nodes[tri.nodes[2]];
    const double area = 0.5 * glm::length(glm::cross(b - a, c - a));
    const double sag =
        std::max({glm::length(mesh.nodes[tri.nodes[3]] - 0.5 * (a + b)),
                  glm::length(mesh.nodes[tri.nodes[4]] - 0.5 * (b + c)),
                  glm::length(mesh.nodes[tri.nodes[5]] - 0.5 * (c + a))});
    slack += area * sag;
  }
  return slack + std::max(shapeError, 0.0) + 1e-5 * std::abs(volume);
}

std::string MeshVolumeRefusal(const FemMesh& mesh, double shapeVolume,
                              double shapeError) {
  if (!(shapeVolume > 0.0) || mesh.tets.empty())
    return "";
  const double v = MeshVolume(mesh);
  const double slack = MeshVolumeSlack(mesh, shapeVolume, shapeError);
  if (std::abs(v - shapeVolume) <= slack)
    return "";
  char buf[400];
  std::snprintf(buf, sizeof buf,
                "the mesh does not fill its shape: its elements hold %.6g "
                "mm3 and the body %.6g mm3, %.3g mm3 apart where the "
                "curved faces' deflection accounts for %.3g; the mesher "
                "%s, so nothing is solved on it (a finer mesh size, or "
                "repairing the body, is the way on)",
                v, shapeVolume, std::abs(v - shapeVolume), slack,
                v < shapeVolume ? "left part of the body empty"
                                : "meshed more than the body");
  return buf;
}

std::size_t StraightenFoldedTets(FemMesh& mesh) {
  const int sign = MeshOrientation(mesh);
  if (sign == 0)
    return 0;
  static const int edge[6][2] = {{0, 1}, {1, 2}, {0, 2},
                                 {0, 3}, {1, 3}, {2, 3}};
  std::vector<std::size_t> check(mesh.tets.size());
  for (std::size_t t = 0; t < check.size(); ++t)
    check[t] = t;
  std::vector<std::vector<int>> tetsOf; // built at the first fold
  std::vector<char> moved(mesh.nodes.size(), 0);
  std::size_t count = 0;
  // Each pass straightens what it finds and checks the tets that share a
  // moved node; a node straightened once stays put, so it ends.
  while (!check.empty()) {
    std::vector<std::size_t> next;
    std::vector<char> queued(mesh.tets.size(), 0);
    for (std::size_t t : check) {
      glm::dvec3 at;
      if (!Folds(mesh, t, sign, at))
        continue;
      if (tetsOf.empty()) {
        tetsOf.resize(mesh.nodes.size());
        for (std::size_t u = 0; u < mesh.tets.size(); ++u)
          for (int v : mesh.tets[u])
            tetsOf[v].push_back(static_cast<int>(u));
      }
      const auto& tet = mesh.tets[t];
      for (int e = 0; e < 6; ++e) {
        const int m = tet[4 + e];
        if (moved[m])
          continue;
        moved[m] = 1;
        mesh.nodes[m] =
            0.5 * (mesh.nodes[tet[edge[e][0]]] + mesh.nodes[tet[edge[e][1]]]);
        ++count;
        for (int u : tetsOf[m])
          if (!queued[u]) {
            queued[u] = 1;
            next.push_back(static_cast<std::size_t>(u));
          }
      }
    }
    check = std::move(next);
  }
  return count;
}

} // namespace fem
