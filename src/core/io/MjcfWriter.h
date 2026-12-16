// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// A sim::Model as MuJoCo's MJCF
// (docs/interchange/README.md#exporting-mjcf-and-urdf). Pure text: the
// caller writes the meshes and the file.

#include "core/io/SimModel.h"

#include <string>
#include <vector>

namespace sim {

// `meshDir` is the folder the mesh files are in, relative to the file.
std::string WriteMjcf(const Model& model, const std::vector<MeshFile>& meshes,
                      const std::string& modelName, const std::string& meshDir);

// "1.25", "-3e-07": a number as both writers spell it (round-trips a double
// to 9 significant figures).
std::string Num(double v);

} // namespace sim
