// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include <glm/glm.hpp>

#include <array>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

// The 3MF core specification's model, written: meshes, objects made of
// components, build items, base materials and metadata, in millimetres, as a
// zip every entry of which is deflated
// (docs/interchange/README.md#exporting-3mf). No geometry here: the caller
// meshes and places. The plain export (ui/ThreeMfExport.h) and the print job
// (core/io/PrintJob3mf.h, which adds Bambu's parts) both write through it.
namespace threemf {

// A core base material: a name and a display colour, sRGB 0..1.
struct BaseMaterial {
  std::string name;
  glm::vec3 srgb{0.8f};
};

struct Component {
  size_t object = 0;         // index into Model::objects, BEFORE this one
  glm::dmat4 transform{1.0}; // affine; the object into its parent
};

// A mesh object (triangles set) or a components object (components set),
// never both.
struct Object {
  std::string name;
  std::vector<glm::dvec3> vertices; // mm
  std::vector<std::array<uint32_t, 3>> triangles;
  // Per triangle, a base material other than the object's own; -1 is the
  // object's. Empty: every triangle is the object's.
  std::vector<int> triangleMaterials;
  std::vector<Component> components;
  int material = -1; // index into Model::materials; -1 none
};

struct Item {
  size_t object = 0;
  glm::dmat4 transform{1.0};
  std::string partNumber;          // the core `partnumber`; "" leaves it out
  bool printableAttribute = false; // writes printable="1"
};

struct Model {
  // Extra namespaces on <model>, prefix -> URI.
  std::vector<std::pair<std::string, std::string>> namespaces;
  // <metadata name=...>value</metadata>, in order.
  std::vector<std::pair<std::string, std::string>> metadata;
  std::vector<BaseMaterial> materials;
  std::vector<Object> objects;
  std::vector<Item> items;
};

// XML text escaped for an attribute or element.
[[nodiscard]] std::string Escape(const std::string& s);

// 3D/3dmodel.model. Objects are ids 1..n in order; the base materials, when
// there are any, one group of id n+1. Throws on a component or item naming
// an object that is not before it, or a material index out of range.
[[nodiscard]] std::string ModelXml(const Model& model);

// The core parts: [Content_Types].xml, _rels/.rels and the model.
[[nodiscard]] std::vector<std::pair<std::string, std::string>>
CoreEntries(const Model& model);

// A zip of `entries` (path -> content), every entry deflated, dated the zip
// epoch so the same content zips to the same bytes. Throws past 4 GB.
[[nodiscard]] std::string
Zip(const std::vector<std::pair<std::string, std::string>>& entries);

// The model's 3MF: Zip(CoreEntries(model)).
[[nodiscard]] std::string Archive(const Model& model);

// "#RRGGBB" of an sRGB colour.
[[nodiscard]] std::string DisplayColor(const glm::vec3& srgb);

} // namespace threemf
