// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// What a mesh says about itself, all at once
// (docs/simulation/README.md#the-mesh-report): its counts, its worst
// elements and where they are, walls it crossed with one element, what the
// fold check straightened, refinements that did not take, its volume against
// its shape's, and on a mesh over several glued solids whether they share
// their interface. Plain data from a FemMesh; nothing here needs the mesher.

#include "core/fem/FemMesher.h"

#include <glm/glm.hpp>

#include <cstddef>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

namespace fem {

struct MeshBodyReport {
  std::size_t nodes = 0;
  std::size_t tets = 0;
  std::size_t boundaryTris = 0;

  // Per tet, parallel to mesh.tets: what the mesh view colours by.
  std::vector<float> quality; // TetMeasure::Quality
  std::vector<float> size;    // mm
  double sizeMin = 0.0, sizeMean = 0.0, sizeMax = 0.0;

  // The worst elements, worst first, at most the limit ReportMesh was given.
  struct Element {
    int tet = -1;
    glm::dvec3 at{0.0}; // its centroid, mm
    double quality = 0.0;
    double shape = 0.0;
    double jacobian = 0.0;
    double size = 0.0; // mm
  };
  std::vector<Element> worst;
  double worstQuality = 0.0; // worst.front().quality; 1 on an empty mesh

  // A wall crossed by ONE element: tets whose corners all lie on the
  // boundary and reach two faces that share no node, grouped by that pair.
  // A tet10 bends right one through (docs/simulation/README.md#meshing), so
  // this is something to know, not an error: a contact or a stress gradient
  // through the wall wants more.
  struct ThinWall {
    int faceA = -1, faceB = -1; // 0-based face indices of the meshed shape
    std::size_t tets = 0;
    double thicknessMm = 0.0; // the least distance between the two faces'
                              // corners over those tets
    glm::dvec3 at{0.0};       // the thinnest such tet's centroid
  };
  std::vector<ThinWall> thinWalls;

  // What the fold check did (docs/simulation/README.md
  // #curved-elements-that-fold).
  std::size_t straightenedNodes = 0;

  // A refinement that did not take: the face's elements are not near the
  // size it asked for.
  struct RefinementMiss {
    int faceIndex = -1;
    double askedMm = 0.0;
    double gotMm = 0.0; // mean edge of the face's triangles; 0 = none on it
    glm::dvec3 at{0.0};
    std::string why;
  };
  std::vector<RefinementMiss> refinementMisses;

  // The volume check Mesh() refuses on (0 when the mesh was not made by it).
  double volumeMm3 = 0.0;
  double shapeVolumeMm3 = 0.0;
  double volumeSlackMm3 = 0.0;

  // What the mesh was estimated to be before Netgen started and after its
  // surface phase, and the memory the instance had
  // (docs/simulation/README.md#the-mesh-estimate); tets = 0 on a mesh made
  // without one (read back from a file, built by hand).
  MeshEstimate estimate;
  MeshEstimate surfaceEstimate;
  uint64_t availableBytes = 0;

  // A mesh over several glued solids: each pair of domains and the element
  // faces they share, and nodes that coincide without being shared (a seam
  // that looks bonded and carries nothing).
  int domains = 1;
  struct Interface {
    int domainA = 0, domainB = 0;
    std::size_t sharedFaces = 0;
    glm::dvec3 at{0.0};
  };
  std::vector<Interface> interfaces;
  std::size_t unsharedNodes = 0;
  glm::dvec3 unsharedAt{0.0};
  // Domains that share no element face with any other: glued to nothing.
  std::vector<int> looseDomains;
};

// A thin wall a tet10 mesh crosses with one element whose elements are
// long against the wall and its curvature
// (docs/simulation/README.md#coarse-tet10-on-a-thin-wall): per face, the
// wall (the median distance across it of the tets that cross it alone),
// the elements' longest edge h, the angle between neighbouring triangles
// (h / R on a curved face), and their measure h^2 / (R t), each triangle's
// weighed by its area. A curved quadratic element that long against its
// wall locks in membrane, so the wall reads stiff: measured, a 1.2 mm tube
// at R 20 half as soft as it is at 10-20 mm elements (measure 4 and over),
// within 3 % at 4 mm (0.7). A flat wall measures 0: one tet10 through it
// bends right.
struct CoarseWallFace {
  int face = -1;
  double wallMm = 0.0;
  double elementMm = 0.0;
  double radiusMm = 0.0; // 0: flat
  double measure = 0.0;
  glm::dvec3 at{0.0}; // the face's worst triangle's middle
};
inline constexpr double kCoarseWallMeasure = 1.0;
// The faces of `mesh` past `threshold`, worst first.
std::vector<CoarseWallFace> CoarseWalls(const FemMesh& mesh,
                                        double threshold = kCoarseWallMeasure);

// `asked` is what the mesh was made with (its per-face refinements are
// checked against what came out); `autoSize` the global size used when
// asked.maxSize is 0.
MeshBodyReport ReportMesh(const FemMesh& mesh, const MeshSettings& asked,
                          double autoSize, std::size_t worstLimit = 12);

} // namespace fem
