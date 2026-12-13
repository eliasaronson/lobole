// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// A mesh as bytes: a header, the counts, double positions and uint32
// triangles, little-endian as written. What the geometry cache bakes a mesh
// body into, and what a swept volume's snapshot carries its bodies in.

#include "core/mesh/TriMesh.h"

#include <string>
#include <string_view>

namespace mesh {

std::string ToBlob(const TriMesh& m);
// False with `why` on anything that is not a whole blob: checked whole
// before any of it is used, the counts against the size and every index
// against the count. Builds the adjacency.
bool FromBlob(std::string_view blob, TriMesh& m, std::string& why);

} // namespace mesh
