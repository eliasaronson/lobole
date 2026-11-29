// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// The mesh estimate (docs/simulation/README.md#the-mesh-estimate): what a
// tet mesh of a shape will cost, from the walls it is made of, before
// Netgen is handed it -- and the one way a study meshes, refusing a mesh
// the instance cannot hold and naming the wall that makes it so.

#include "core/fem/FemMesher.h"

#include <TopoDS_Shape.hxx>

#include <cstdint>
#include <optional>
#include <string>

namespace fem {

// The shape's volume, area, and the wall under every face (one ray from a
// point well inside it along its inward normal: directedit::WallsUnder).
MeshWalls MeasureWalls(const TopoDS_Shape& shape);

// The estimate for `shape` meshed with `settings` (its maxSize, or the auto
// size when 0, and its refinements).
MeshEstimate EstimateMesh(const TopoDS_Shape& shape,
                          const MeshSettings& settings);

// Mesh(), estimated first: refused before Netgen starts when the estimate
// passes kMeshRefuseShare of the instance's memory (settings.availableBytes,
// or AvailableMemoryBytes() when 0), and estimated again between Netgen's
// surface and volume phases. Every study mesh goes through here.
std::optional<FemMesh> MeshWithinMemory(const TopoDS_Shape& shape,
                                        MeshSettings settings,
                                        std::string* error);

} // namespace fem
