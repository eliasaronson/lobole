// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// Apart from the FEM jobs (ui/TopoJob.h) because the app state holds it by
// value, and the jobs reach the whole solver interface.

#include "core/fem/FemMeshReport.h"

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace ui {

// The mesh the Mesh action made, kept so it can be looked at
// (docs/simulation/README.md#the-mesh-you-look-at): each body's elements,
// and its report. Session state: nothing of it is saved.
struct MeshReport {
  struct Body {
    std::string name;
    size_t nodes = 0;
    size_t elements = 0;
    double worstQuality = 0.0;
    int bodyIndex = -1;
    // Shared, so the view and a check read the mesh a later Mesh replaces.
    std::shared_ptr<const fem::FemMesh> mesh;
    fem::MeshBodyReport report;
  };
  std::vector<Body> bodies;
  std::string error; // non-empty = the meshing failed, and why
  double seconds = 0.0;
  // What it was made from: the document's version and the study's mesh
  // settings as text. Either moving makes it stale; a load does neither.
  uint64_t docVersion = 0;
  std::string settingsKey;
  // Unique per mesh made in the session: the renderer's key.
  uint64_t epoch = 0;
};

} // namespace ui
