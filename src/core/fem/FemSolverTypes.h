// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// The few value types of the solver's interface (core/fem/FemSolver.h) that
// wide headers hold -- the app state's shell surface and contact cache -- kept
// apart so those headers need not parse the solver
// (docs/architecture.md#precompiled-headers).

#include <cstdint>
#include <string>
#include <vector>

namespace fem {

// The surface of a shell result a stress is read at
// (docs/simulation/README.md#shell-studies): at each node the worse of the
// top and the bottom, the top (the side the wall was picked on), the
// mid-surface or the bottom.
enum class ShellSurface { Worst, Top, Mid, Bottom };

// Where a meshed body touches a rigid support, as the imprint found it: the
// faces of the meshed body's imprinted shape that it shares with the rigid
// body (indices into the shape MeshPlannedStudy meshes), and the rigid
// body's ORIGINAL faces that carry the patch, which is what a picture can
// tint. Assembly studies only.
struct ContactPatch {
  uint64_t rigidOccurrenceId = 0;
  std::string rigidName;
  int meshedBody = 0; // index into StudyPlan::bodies
  std::vector<int> meshedFaces;
  int rigidBody = 0; // index into the rigid occurrence's placed bodies
  std::vector<int> rigidFaces;
};
// Where two bonded members share a face (S2): the ORIGINAL faces on each
// side that carry the seam, for the picture.
struct BondPatch {
  uint64_t occurrenceA = 0, occurrenceB = 0;
  int bodyA = 0, bodyB = 0; // indices into each occurrence's placed bodies
  std::vector<int> facesA, facesB;
};
} // namespace fem
