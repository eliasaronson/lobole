// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// A sim::Model as URDF (docs/interchange/README.md#exporting-mjcf-and-urdf).
// URDF holds a tree: loops, springs, tendons, actuators and contact
// exclusions have no place in it, and each is listed in `notHeld`. URDF has
// no `ref`, so each link's frame is its joint's at mate value 0 and a
// joint's coordinate is still its mate's value. Pure text.

#include "core/io/SimModel.h"

#include <string>
#include <vector>

namespace sim {

struct UrdfText {
  std::string xml;
  std::vector<NotMapped> notHeld; // beside the model's own not_mapped
  size_t links = 0, joints = 0;
};

// `meshDir` is the folder the mesh files are in, relative to the file.
UrdfText WriteUrdf(const Model& model, const std::vector<MeshFile>& meshes,
                   const std::string& robotName, const std::string& meshDir);

} // namespace sim
