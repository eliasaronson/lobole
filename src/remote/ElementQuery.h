// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// The one element selector (docs/inspect/README.md#query-geometry):
// list_elements' maker filter and query_geometry's matcher, in one place so
// the two cannot disagree.

#include "core/ElementMap.h"
#include "core/ElementOrigin.h"
#include "remote/RpcParams.h"

#include <glm/glm.hpp>

#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <vector>

class Document;
struct Body;
namespace ui {
struct AppState;
}

namespace remote {

// What made an element, in a role: list_elements' `made_by`, `role`,
// `entity` and `via`, read off the element's stable name.
struct ElementFilter {
  bool hasMadeBy = false, hasRole = false;
  uint64_t madeBy = 0;
  // A Template instance's features (docs/modeling/templates.md#names): what
  // the instance made is what any of them made.
  std::set<uint64_t> madeByAlso;
  std::string madeByLabel; // "feature 4 (Pocket, Extrude)"
  topo::ElementRole role = topo::ElementRole::Unknown;
  std::string roleAsked;
  uint32_t entity = 0;
  uint64_t via = 0; // a Derived feature of the listed part

  [[nodiscard]] bool Any() const {
    return hasMadeBy || hasRole || entity != 0 || via != 0;
  }
  // Everything but the role and entity: what the "why" counts roles over.
  [[nodiscard]] bool MatchesMaker(const topo::ElementOrigin& o) const;
  [[nodiscard]] bool Matches(const topo::ElementOrigin& o) const;
  // Why nothing matched: what the maker DID make, by role.
  [[nodiscard]] std::string WhyNothing(const std::vector<Body>& bodies) const;
};

// `listed` is the part whose features `made_by` and `via` name; null on a
// job tab (made_by is then an id).
ElementFilter ParseElementFilter(ui::AppState& state, Document* listed,
                                 const RpcParams& p);

struct GeometryQuery;

// One side of an edge query's `between`: faces by name, or a face query.
struct BetweenSide {
  std::vector<std::string> names;
  std::shared_ptr<GeometryQuery> query;
  std::optional<size_t> expectedCount; // the side query's, when it gave one
};

// The element query (docs/inspect/README.md#query-geometry): what made the
// element (`maker`), what it is, where it is, and for an edge, the faces it
// joins.
struct GeometryQuery {
  bool faces = true;
  std::string geometryType;
  double angleTol = 0.0; // radians
  double radiusTol = 0.01;
  std::optional<glm::dvec3> normal, axis, nearPoint, onPoint;
  double maxDistance = 1e30;
  std::optional<double> radius, minArea, maxArea, minLength, maxLength;
  ElementFilter maker;   // an element without a stable name fails it
  bool circular = false; // an edge that is a circle or an arc
  std::optional<std::array<BetweenSide, 2>> between;
};

// `listed` as for ParseElementFilter: where made_by and via name features.
GeometryQuery ParseGeometryQuery(ui::AppState& state, Document* listed,
                                 const RpcParams& p, bool faces);

// One element a query matched, described.
struct ElementMatch {
  size_t body = 0;
  int index = 0;
  std::string kind;
  double area = 0.0, length = 0.0, radius = 0.0;
  bool hasRadius = false, hasAxis = false;
  glm::dvec3 point{0.0}, normal{0.0}, axis{0.0};
  const std::string* name = nullptr; // its stable name, if it has one
};

// Every element of `bodies` (only body `onlyBody` when >= 0) the query
// matches, in body then element order, handed to `visit`; returns how many.
size_t RunGeometryQuery(const std::vector<Body>& bodies, const GeometryQuery& q,
                        int onlyBody,
                        const std::function<void(const ElementMatch&)>& visit);

// The keys a query object may carry where it stands for an element list
// (an element field of a feature, a side of `between`): the accepted set a
// refusal names.
extern const char* const kElementQueryKeys[];

// The element field of a feature type that takes a query in place of its
// list -- Fillet/Chamfer `edges`, Shell `open_faces`, Draft `faces` -- or
// nullptr; `faces` says which kind of element it lists.
const char* ElementQueryField(const std::string& type, bool* faces = nullptr);

// True when `spec` is such a feature with a query object in that field.
bool HoldsElementQuery(const nlohmann::json& spec);

// The query in `spec`'s element field resolved against `bodies` (the
// feature's input) to the stable names it matches, all on one body; the
// field is replaced by [{feature_id, element}]. Refused when the query
// carries a key it does not accept, lacks expected_count, matches another
// count than that (naming what it found), matches on more than one body, or
// matches an element with no stable name. `doc` is where made_by and via
// name features.
std::vector<ElementRef> ResolveElementQuery(ui::AppState& state, Document& doc,
                                            const std::vector<Body>& bodies,
                                            nlohmann::json& spec);

} // namespace remote
