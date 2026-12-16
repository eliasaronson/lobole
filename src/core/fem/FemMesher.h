// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// FEM tetrahedral meshing (Netgen, gated HAVE_NETGEN). GUI-free core code.
//
// Confines every Netgen type to FemMesher.cpp: this header exposes only plain
// data (glm/std) so the solver, RPCs and tests never see netgen headers. When
// the app is built without Netgen (HAVE_NETGEN undefined) Mesh() returns
// std::nullopt with a "built without FEM support" error, mirroring the
// HAVE_PLANEGCS stub discipline.

#include <TopoDS_Shape.hxx>

#include <glm/glm.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace fem {

// The walls a shape is made of, measured before it is meshed
// (docs/simulation/README.md#the-mesh-estimate): what MeasureWalls
// (FemMeshEstimate.h) ray-casts, kept as plain data so Mesh() can estimate
// the mesh again between its surface and volume phases.
struct MeshWalls {
  double volumeMm3 = 0.0;
  double areaMm2 = 0.0;
  // Per face, in TopExp_Explorer order: its area and the wall under it, from
  // a point well inside the face along its inward normal to where the line
  // leaves the solid; 0 where it could not be measured (the mean wall is
  // taken there).
  std::vector<double> faceAreaMm2;
  std::vector<double> faceWallMm;
  // Per face, the size its curvature lets Netgen use, sampled over it:
  // {share of the face's area, size mm}, each sample's size 1 / (curvature
  // x Netgen's curvaturesafety) graded from its neighbours' as Netgen
  // grades its local size. Empty for a face with no curvature to speak of
  // (a plane): the mesh size is its size.
  std::vector<std::vector<std::pair<double, double>>> faceCurveSizes;
  // 2V/S: the thin-wall identity, exact for a uniform sheet.
  double MeanWallMm() const {
    return areaMm2 > 0.0 ? 2.0 * volumeMm3 / areaMm2 : 0.0;
  }
  // The thinnest measured wall, and the face it was measured from
  // (described: its kind, area and middle); -1 / empty when none was.
  int thinnestFace = -1;
  double thinnestMm = 0.0;
  std::string thinnestAt;
};

// What a mesh is estimated to cost before it is made, and again after the
// surface phase from what Netgen made.
struct MeshEstimate {
  double sizeMm = 0.0;     // the global size Netgen is given
  double wallSizeMm = 0.0; // the size the thinnest wall sets, when smaller
  double tets = 0.0;
  double nodes = 0.0; // tet10 nodes
  uint64_t bytes = 0; // Mesh()'s peak, Netgen's and the result's
  // The solve that follows, when the caller says one does
  // (MeshSettings::solveBytesPerTet): its peak, which on a static study is
  // the stiffness's assembly.
  uint64_t solveBytes = 0;
  bool fromSurface = false;
  // The estimate over what the mesh size alone would give: past 1, the
  // body's curved faces hold Netgen's elements finer than the size.
  double curveFactor = 1.0;
  double surfaceTriangles = 0.0; // fromSurface: how many Netgen made
  double meanWallMm = 0.0;
  double thinnestMm = 0.0;
  std::string thinnestAt;
  // The area the thin walls cover: half the surface, a sheet's one side.
  double sheetAreaMm2 = 0.0;
};

// The arithmetic of the estimate, fitted to measured Netgen runs (the
// table is at the constants' definition, FemMesher.cpp). `faceSizes` are a
// study's refinements, by face index, as MeshSettings holds them.
MeshEstimate
EstimateFromWalls(const MeshWalls& walls, double sizeMm,
                  const std::vector<std::pair<int, double>>& faceSizes = {});
// The bytes a mesh of `tets` tet10 takes at its peak while Mesh() makes it,
// `thinShare` of them in walls one element through (which cost more a tet
// than a filled solid's).
uint64_t MeshBytesForTets(double tets, double thinShare = 1.0);
// The in-house static solve's peak a tet10, which its assembly sets
// (docs/simulation/README.md#the-stiffness-assembly). On the CPU: K's lower
// triangle built in place in its preconditioner's order, and the
// incomplete Cholesky factor beside it. On the GPU, which never assembles
// K: the host's fp64 element matrices (for the residual) and the
// multigrid's coarse blocks and factor; the fp32 element matrices go
// straight to the device. MEASURED (peak over what was resident before the
// solve, a tet; 22 threads, an RTX 4060 laptop GPU):
//
//                       CPU         GPU         before (either path)
//   mesh        tets    B/tet    s  B/tet    s  B/tet  CPU s  GPU s
//   plate 2.0   10128    5338  4.1              29472    9.6
//   plate 1.2   24191    5573 18.0              29655   53.7
//   plate 0.8   82847    5340 83.7              29531    236
//   slab 24     41472    4778 29.0   8343  2.0  28970   38.6    3.9
//   slab 32     98304    4771 76.3   8392  4.5  29114    111    9.8
//   slab 40    192000    4804  162   6943  9.7  29196    257   18.4
//
// (plates: a 60 x 60 x 4 mm plate Netgen-meshed at h mm, CPU only,
// tests/test_fem_mesh_estimate.cpp's hidden "[solve-calibrate]"; slabs: n x
// n x n/2 cubes of six tets, both paths, tests/test_femgpu.cpp's hidden
// "[gpu-solve-calibrate]"; "before" is the triplet assembly these replaced.)
// The FS front wing's skin as a solid, 534 k tets at 20 mm, solved on the
// GPU under MemoryMax=8G with the instance's peak at 4.1 GB, its mesh's. A
// direct solve (up to kIterativeAboveDofs, a few thousand elements) is its
// factor's, which BucklingMemoryEstimate bounds.
inline constexpr uint64_t kCpuStaticSolveBytesPerTet = 6000;
inline constexpr uint64_t kGpuStaticSolveBytesPerTet = 8500;
// What a run that has not started yet is estimated at: the GPU's, which is
// tried first where there is one, and bounds the CPU's.
inline constexpr uint64_t kStaticSolveBytesPerTet =
    kGpuStaticSolveBytesPerTet > kCpuStaticSolveBytesPerTet
        ? kGpuStaticSolveBytesPerTet
        : kCpuStaticSolveBytesPerTet;

// Past this share of the instance's memory a mesh is refused before it is
// started; past kMeshWarnShare it is made and the mesh report says so.
inline constexpr double kMeshRefuseShare = 0.8;
inline constexpr double kMeshWarnShare = 0.4;
// The refusal for `e` against `availableBytes` (the instance's memory:
// AvailableMemoryBytes); empty when it fits, or when nothing is known.
[[nodiscard]] std::string MeshMemoryRefusal(const MeshEstimate& e,
                                            uint64_t availableBytes);
// A run's refusal of `e` (MeshMemoryRefusal's `message`), recorded as the
// run's memory refusal (fem::RefuseForMemory) and returned.
// `machine`: `availableBytes` is the machine's free memory, not a caller's
// figure (MemoryRefusal::machine).
std::string RecordMeshMemoryRefusal(const MeshEstimate& e,
                                    uint64_t availableBytes, bool machine,
                                    std::string message);

// Meshing controls for one body. Sizes are in millimetres (the document unit).
struct MeshSettings {
  // Global maximum element size; 0 = auto (bounding-box diagonal / 15, the
  // adaptive-deflection spirit of CADKernel tessellation).
  double maxSize = 0.0;
  // Per-face overrides keyed by TopExp_Explorer(TopAbs_FACE) 0-based index
  // (the same face order picking, ElementMap and the rest of the code use).
  // Set as the face's Netgen shape property, which grades the size into its
  // edges and the volume behind it; any refinement also takes Netgen's
  // grading from 0.3 to 0.2.
  std::vector<std::pair<int, double>> faceSizes;
  // Sizes at points (mm, mm), graded out from each as a face's is: how the
  // convergence check refines a shell's peak, whose face is often the
  // whole wall (docs/simulation/README.md#a-peak-that-has-settled). Read by
  // MeshShellFaces only.
  std::vector<std::pair<glm::dvec3, double>> pointSizes;
  // Not what the mesh is (no mesh key reads them): with `walls` set, Mesh()
  // estimates the mesh again after its surface phase and does not start the
  // volume phase past kMeshRefuseShare of `availableBytes`
  // (docs/simulation/README.md#the-mesh-estimate). MeshWithinMemory
  // (FemMeshEstimate.h) sets both.
  std::shared_ptr<const MeshWalls> walls;
  uint64_t availableBytes = 0;
  // `availableBytes` is the machine's free memory (MeshWithinMemory read
  // it), not a caller's figure: fem::MemoryRefusal::machine.
  bool availableFromMachine = false;
  // The bytes a tet the run that follows takes (kStaticSolveBytesPerTet for
  // an in-house static study); 0 for a mesh alone.
  uint64_t solveBytesPerTet = 0;
};

// A second-order tetrahedral mesh. Node coordinates are millimetres. Element
// and boundary node indices are 0-based into `nodes`.
struct FemMesh {
  // tet10 corner+midside node ordering, canonical for the solver:
  //   0..3   = corner nodes
  //   4 = edge(0,1), 5 = edge(1,2), 6 = edge(2,0),
  //   7 = edge(0,3), 8 = edge(1,3), 9 = edge(2,3)
  std::vector<glm::dvec3> nodes;
  std::vector<std::array<int, 10>> tets;
  // The 0-based domain (netgen: the solid) each tet lies in, parallel to
  // `tets`; empty means one domain. A mesh over several glued solids (an
  // assembly study's bonded group, S2) carries a material per domain.
  std::vector<int> tetDomain;

  // Boundary surface triangles (6-node tri6: 3 corners then 3 edge-midsides),
  // each tagged with the 0-based OCC face index it lies on — the anchor for
  // applying face boundary conditions.
  struct BoundaryTri {
    std::array<int, 6> nodes;
    int faceIndex;
  };
  std::vector<BoundaryTri> boundary;

  struct Stats {
    std::size_t nodeCount = 0;
    std::size_t tetCount = 0;
    // Minimum normalized shape quality across all tets, in [0,1]:
    // 1 = regular tetrahedron, -> 0 = degenerate sliver. Surfaced so a study
    // can warn on a bad mesh before trusting its stresses.
    double worstQuality = 0.0;
    // Midside nodes the fold check moved back to their straight edges
    // (StraightenFoldedTets); 0 on a mesh that needed none.
    std::size_t straightenedNodes = 0;
    // The mesh's volume and the B-Rep's it was made from (mm^3), as Mesh()
    // measured them before anything was straightened; 0 on a mesh not made
    // by Mesh() (a hand-built one, a result read back).
    double volumeMm3 = 0.0;
    double shapeVolumeMm3 = 0.0;
    // How well the B-Rep's own volume is known (mm^3): the error its
    // integration over curved faces reports.
    double shapeVolumeErrorMm3 = 0.0;
    // What the mesh was estimated to be before it was made, and after its
    // surface phase (docs/simulation/README.md#the-mesh-estimate), beside
    // the counts above so the fit can be audited from any run; tets = 0
    // when no estimate was made (MeshSettings::walls unset). Not saved.
    MeshEstimate estimate;
    MeshEstimate surfaceEstimate;
    uint64_t availableBytes = 0;
  } stats;
};

// Meshes `shape` (a single solid) to second order. Returns std::nullopt and
// sets *error (when non-null) on failure or when built without Netgen.
std::optional<FemMesh> Mesh(const TopoDS_Shape& shape,
                            const MeshSettings& settings, std::string* error);

// The faces `faces` (indices into `shape`'s TopExp_Explorer faces) of a
// solid triangulated by Netgen's surface phase alone, first order: one
// conforming mesh across the edges they share, what a shell model is made
// from (docs/simulation/README.md#shell-studies). Corners lie on the faces
// (mm); each triangle carries its face's index. `settings`' size and its
// refinements of those faces apply.
struct ShellFaceMesh {
  std::vector<glm::dvec3> nodes;
  std::vector<std::array<int, 3>> tris;
  std::vector<int> triFace;
};
std::optional<ShellFaceMesh> MeshShellFaces(const TopoDS_Shape& shape,
                                            const std::vector<int>& faces,
                                            const MeshSettings& settings,
                                            std::string* error);

// How many times this process has handed a shape to Netgen: a test's way
// to see that a refused mesh never reached it.
std::size_t NetgenRuns();

// True when the build links Netgen; lets callers surface a clear message
// instead of a generic meshing failure.
bool Available();

// The element size Mesh() uses for `shape` when its settings leave maxSize
// at 0: a fifteenth of its bounding-box diagonal.
double AutoMeshSize(const TopoDS_Shape& shape);

// How many entries Netgen's process-wide shape property table holds for
// `shape` or any of its sub-shapes. Mesh() takes out every entry it made
// before it returns, so this reads 0 after a mesh (a test's check; 0 without
// Netgen). docs/simulation/README.md#meshing.
int NetgenPropertyEntries(const TopoDS_Shape& shape);

// Curved tet10 that fold (docs/simulation/README.md#curved-elements-that-fold).
// A tet10 whose midside nodes sit on a curved surface can turn its Jacobian's
// sign somewhere inside while its corners look sound; every integrator takes
// |detJ|, so such an element would be integrated as if it were whole. The
// mesh's orientation is the sign most tets' corner volumes have (Netgen's is
// negative); an element is sound when det J keeps that sign over all of it,
// proven from the Bernstein coefficients of det J (a cubic), subdividing
// where they are inconclusive (Johnen, Remacle and Geuzaine). `at` is a point
// where det J has the wrong sign, or is zero.
struct TetFold {
  int tet = -1;
  glm::dvec3 at{0.0};
};
// +1 or -1; 0 for a mesh with no tets.
int MeshOrientation(const FemMesh& mesh);
// Every folded tet, at most `limit` of them (in tet order).
std::vector<TetFold> FoldedTets(const FemMesh& mesh, std::size_t limit = 64);
// The refusal for the first folded tet, naming where it is; empty when none.
[[nodiscard]] std::string FoldedTetRefusal(const FemMesh& mesh);
// Straightens every folded tet: its midside nodes back to the middles of its
// straight edges (a node shared with a sound neighbour moves too, and its
// neighbours are checked again). Returns how many midside nodes moved; a
// tet still folded after (one whose corners are inverted) is left to
// FoldedTetRefusal.
std::size_t StraightenFoldedTets(FemMesh& mesh);

// What one element measures (docs/simulation/README.md#the-mesh-you-look-at).
// `shape` is the corner tetrahedron's normalized quality (1 = regular, -> 0 a
// sliver: Stats::worstQuality is its minimum). `jacobian` is the scaled
// Jacobian of the curved element, the least det J over the largest on the
// degree-3 lattice the fold certification samples: 1 for a straight-sided
// element, falling as its curved edges crowd a corner, <= 0 folded. `size`
// is the mean length of its six straight edges (mm). `sign` is
// MeshOrientation's.
struct TetMeasure {
  double shape = 0.0;
  double jacobian = 0.0;
  double size = 0.0;
  // The worse of shape and jacobian: the one number an element is coloured
  // and listed by.
  double Quality() const { return shape < jacobian ? shape : jacobian; }
};
TetMeasure MeasureTet(const FemMesh& mesh, std::size_t tet, int sign);

// The mesh's volume (mm^3): each tet10's |det J| integrated exactly (det J
// is a cubic, and the rule used is exact for one).
double MeshVolume(const FemMesh& mesh);
// How far a sound mesh's volume may sit from its B-Rep's (mm^3): the volume
// between the curved boundary triangles and their flat chords -- each
// triangle's area times the sag of its midside nodes, which is what the
// mesh's own deflection leaves room for -- then `shapeError`, how well the
// B-Rep's volume is itself known, and a hundred-thousandth of the volume
// for rounding.
double MeshVolumeSlack(const FemMesh& mesh, double volume,
                       double shapeError = 0.0);
// The refusal for a mesh whose volume is not its shape's (a region the
// mesher left empty, a solid it dropped); empty when it is, and when
// `shapeVolume` is not positive (not a solid).
[[nodiscard]] std::string MeshVolumeRefusal(const FemMesh& mesh,
                                            double shapeVolume,
                                            double shapeError = 0.0);

} // namespace fem
