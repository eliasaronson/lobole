// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "remote/ElementQuery.h"

#include "core/Document.h"
#include "core/Feature.h"
#include "core/Measure.h"
#include "core/features/DerivedFeature.h"
#include "core/features/PatternFeature.h"
#include "remote/RemoteHelpers.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h" // PartDocById

#include <BRepBndLib.hxx>
#include <Bnd_Box.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS_Shape.hxx>

#include <cmath>
#include <map>
#include <stdexcept>

using nlohmann::json;

namespace remote {

namespace {

// A feature of `doc` by id or by name, for a filter; refused by name.
Feature* FeatureParam(Document& doc, const json& j, const char* what) {
  if (j.is_number_unsigned() || j.is_number_integer()) {
    if (Feature* f = doc.FindFeatureById(j.get<uint64_t>()))
      return f;
    throw std::runtime_error(std::string(what) + ": no feature with id " +
                             j.dump() + " in this part (get_state lists them)");
  }
  if (j.is_string()) {
    // A sketch is often named for the feature it drives ("Slab", and the
    // Slab extrude): it makes no faces, so it is not what a face was made
    // by. Anything else sharing a name is ambiguous and said so.
    std::vector<Feature*> hits;
    for (size_t i = 0; i < doc.FeatureCount(); i++)
      if (doc.GetFeature(i)->GetName() == j.get<std::string>() &&
          doc.GetFeature(i)->TypeName() != "Sketch")
        hits.push_back(doc.GetFeature(i));
    if (hits.size() == 1)
      return hits.front();
    if (hits.empty()) {
      for (size_t i = 0; i < doc.FeatureCount(); i++)
        if (doc.GetFeature(i)->GetName() == j.get<std::string>())
          throw std::runtime_error(
              std::string(what) + ": " + j.dump() +
              " is a Sketch, which makes no faces -- name the feature that "
              "used it (an extrude, a cut, a hole)");
      throw std::runtime_error(std::string(what) + ": no feature named " +
                               j.dump() +
                               " in this part (get_state lists them)");
    }
    std::string ids;
    for (const Feature* f : hits)
      ids += (ids.empty() ? "" : ", ") + std::to_string(f->GetId()) + " (" +
             f->TypeName() + ")";
    throw std::runtime_error(
        std::string(what) + ": " + std::to_string(hits.size()) +
        " features are named " + j.dump() + ": " + ids + " -- pass the id");
  }
  throw std::runtime_error(std::string(what) +
                           " is a feature id or a feature name");
}

} // namespace

bool ElementFilter::MatchesMaker(const topo::ElementOrigin& o) const {
  if (via != 0) {
    if (o.derived.empty() || o.derived.front().derivedId != via)
      return false;
  } else if (hasMadeBy && !o.derived.empty()) {
    return false; // a copy's ids are its SOURCE's: say `via`
  }
  return !hasMadeBy || o.madeBy == madeBy || madeByAlso.contains(o.madeBy);
}

bool ElementFilter::Matches(const topo::ElementOrigin& o) const {
  if (!MatchesMaker(o))
    return false;
  if (hasRole && o.role != role)
    return false;
  return entity == 0 || o.entity == entity;
}

std::string ElementFilter::WhyNothing(const std::vector<Body>& bodies) const {

  std::map<std::string, int> roles;
  for (const Body& b : bodies)
    for (const auto& [idx, name] : b.elementMap.names) {
      const topo::ElementOrigin o = topo::DecodeElementName(name);
      if (MatchesMaker(o))
        roles[topo::ElementRoleName(o.role)]++;
    }
  const std::string who = hasMadeBy ? madeByLabel : "the filter";
  if (roles.empty())
    return who +
           " made no face that is on this part now: it made none (a "
           "sketch, a datum), everything it made was cut away since, or " +
           (via != 0 ? "it is not in that Derived copy"
                     : "the faces came in through a Derived copy (say "
                       "`via`)");
  std::string made;
  for (const auto& [r, n] : roles)
    made += (made.empty() ? "" : ", ") + r + " x" + std::to_string(n);
  std::string asked = roleAsked;
  if (entity != 0)
    asked += (asked.empty() ? "" : " ") + std::string("from entity ") +
             std::to_string(entity);
  std::string out = who + " made " + made + " -- none " + asked;
  if (roles.count("positional"))
    out += ". It names its faces by position (a shell, loft, sweep, "
           "import...), so they have no role but `positional`";
  return out;
}

ElementFilter ParseElementFilter(ui::AppState& state, Document* listed,
                                 const RpcParams& p) {
  ElementFilter f;
  Document* makers = listed; // where `made_by` names a feature
  if (p.contains("via")) {
    if (listed == nullptr)
      throw std::runtime_error("via names a Derived feature of a part: pass "
                               "`part` with it");
    Feature* d = FeatureParam(*listed, p.at("via"), "via");
    const auto* derived = dynamic_cast<const DerivedFeature*>(d);
    if (derived == nullptr)
      throw std::runtime_error("via: feature " + std::to_string(d->GetId()) +
                               " is a " + d->TypeName() +
                               ", not a Derived copy");
    f.via = d->GetId();
    makers = ui::PartDocById(state, derived->sourcePart);
  }
  if (p.contains("made_by")) {
    f.hasMadeBy = true;
    const json& mb = p.at("made_by");
    const int owner =
        makers != nullptr && mb.is_number_integer() &&
                makers->FindFeatureById(mb.get<uint64_t>()) == nullptr
            ? makers->OwnerIndex(mb.get<uint64_t>())
            : -1;
    if (owner >= 0) {
      // A feature a Template instance expanded into: not in the tree, but
      // the faces it made are named under its id.
      f.madeBy = mb.get<uint64_t>();
      f.madeByLabel =
          "feature " + std::to_string(f.madeBy) +
          " (inside the template instance '" +
          makers->GetFeature(static_cast<size_t>(owner))->GetName() + "')";
    } else if (makers != nullptr) {
      Feature* m = FeatureParam(*makers, mb, "made_by");
      f.madeBy = m->GetId();
      f.madeByLabel = "feature " + std::to_string(m->GetId()) + " (" +
                      m->GetName() + ", " + m->TypeName() + ")";
      // A pattern's copies keep its SOURCE's names with an instance (#2),
      // so the faces a pattern made are its source's, every copy included.
      if (const auto* pat = dynamic_cast<const PatternFeature*>(m)) {
        f.madeBy = pat->sourceId;
        f.madeByLabel += ", whose copies are feature " +
                         std::to_string(pat->sourceId) + "'s";
      }
      // A template instance made what its expanded features made.
      m->VisitOwnedIds([&](uint64_t id) { f.madeByAlso.insert(id); });
    } else if (mb.is_number()) {
      f.madeBy = mb.get<uint64_t>();
      f.madeByLabel = "feature " + std::to_string(f.madeBy);
    } else {
      throw std::runtime_error("made_by by name needs `part` on a job tab");
    }
  }
  if (p.contains("role")) {
    f.roleAsked = p.at("role").get<std::string>();
    std::string r = f.roleAsked;
    if (r == "floor")
      r = "end_cap";
    else if (r == "walls")
      r = "side";
    if (!topo::ElementRoleFromString(r, f.role))
      throw std::runtime_error("role '" + f.roleAsked +
                               "' is not one of: " + topo::ElementRoleList() +
                               " (and floor = end_cap, walls = side)");
    f.hasRole = true;
  }
  f.entity = p.value("entity", uint32_t{0});
  return f;
}

GeometryQuery ParseGeometryQuery(const RpcParams& p, bool faces) {
  GeometryQuery q;
  q.faces = faces;
  q.geometryType = p.value("geometry_type", "");
  q.angleTol = glm::radians(p.value("angle_tol_deg", 5.0));
  q.radiusTol = p.value("radius_tol", 0.01);
  const auto point3 = [&](const char* key) {
    return Vec3Param(p.at(key), std::string(key) + " (mm)");
  };
  // A direction is any non-zero length: [0, 0, 0] normalised to NaN and
  // matched nothing, which read as "no such face".
  const auto direction = [&](const char* key) {
    const glm::dvec3 v = Vec3Param(p.at(key), key);
    const double len = glm::length(v);
    if (!(len > 0.0) || !std::isfinite(len))
      throw std::runtime_error(std::string(key) +
                               " is a direction and cannot be zero");
    return v / len;
  };
  if (p.contains("near_point") && p.contains("on_point"))
    throw std::runtime_error(
        "near_point and on_point both read max_distance; give one — "
        "near_point measures to a face's centroid or an edge's midpoint, "
        "on_point to the element itself");
  if (p.contains("normal"))
    q.normal = direction("normal");
  if (p.contains("axis"))
    q.axis = direction("axis");
  if (p.contains("near_point"))
    q.nearPoint = point3("near_point");
  if (p.contains("on_point"))
    q.onPoint = point3("on_point");
  q.maxDistance = p.value("max_distance", q.onPoint ? 1e-3 : 1e30);
  if (!(q.maxDistance >= 0.0))
    throw std::runtime_error("max_distance must be >= 0 mm");
  if (p.contains("radius"))
    q.radius = p.at("radius").get<double>();
  if (p.contains("min_area"))
    q.minArea = p.at("min_area").get<double>();
  if (p.contains("max_area"))
    q.maxArea = p.at("max_area").get<double>();
  if (p.contains("min_length"))
    q.minLength = p.at("min_length").get<double>();
  if (p.contains("max_length"))
    q.maxLength = p.at("max_length").get<double>();
  return q;
}

size_t RunGeometryQuery(const std::vector<Body>& bodies, const GeometryQuery& q,
                        int onlyBody,
                        const std::function<void(const ElementMatch&)>& visit) {
  const bool wantFaces = q.faces;
  size_t count = 0;
  constexpr int kElementCap = 20000; // runaway guard, not a real limit
  for (size_t bi = 0; bi < bodies.size(); bi++) {
    if (onlyBody >= 0 && bi != static_cast<size_t>(onlyBody))
      continue;
    // Stable names where toponaming assigned one; unnamed elements still
    // match (patterns aren't named yet) and are addressable by index.
    const std::map<int, std::string>& names =
        wantFaces ? bodies[bi].elementMap.names
                  : bodies[bi].elementMap.edgeNames;
    // An on_point query keeps only elements within max_distance of the
    // point, and an element's box is never farther from it than the
    // element: a body or an element whose box is past it is passed over
    // before it is described (an area integral and a classification
    // each). A tab's face found on an 82-body frame described every face
    // of every member, 50 ms a call.
    std::vector<TopoDS_Shape> elems; // by index, when on_point
    if (q.onPoint) {
      const TopoDS_Shape& shape = bodies[bi].shape.GetShape();
      if (shape.IsNull())
        continue; // described as no element at all
      const gp_Pnt at(q.onPoint->x, q.onPoint->y, q.onPoint->z);
      const Bnd_Box point(at, at);
      Bnd_Box whole; // the exact geometry's: no point of the body is nearer
      BRepBndLib::Add(shape, whole, false);
      if (whole.IsVoid() || whole.Distance(point) > q.maxDistance)
        continue;
      if (wantFaces) {
        for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More(); ex.Next())
          elems.push_back(ex.Current());
      } else {
        TopTools_IndexedMapOfShape edges; // EdgeAt's order
        TopExp::MapShapes(shape, TopAbs_EDGE, edges);
        for (int k = 1; k <= edges.Extent(); ++k)
          elems.push_back(edges(k));
      }
    }
    for (int idx = 0; idx < kElementCap; idx++) {
      if (q.onPoint) {
        if (static_cast<size_t>(idx) >= elems.size())
          break;
        Bnd_Box box;
        BRepBndLib::Add(elems[static_cast<size_t>(idx)], box);
        const gp_Pnt at(q.onPoint->x, q.onPoint->y, q.onPoint->z);
        if (box.IsVoid() || box.Distance(Bnd_Box(at, at)) > q.maxDistance)
          continue;
      }
      ElementMatch e;
      e.body = bi;
      e.index = idx;
      if (wantFaces) {
        const auto fi = Measure::DescribeFaceAt(bodies[bi], idx);
        if (!fi)
          break;
        e.kind = fi->kind;
        e.area = fi->area;
        e.point = fi->centroid;
        e.normal = fi->normal;
        e.radius = fi->radius;
        e.hasRadius = fi->hasRadius;
        e.axis = fi->axis;
        e.hasAxis = fi->hasAxis;
      } else {
        const auto ei = Measure::DescribeEdgeAt(bodies[bi], idx);
        if (!ei)
          break;
        e.kind = ei->kind;
        e.length = ei->length;
        e.point = ei->midpoint;
        e.radius = ei->radius;
        e.hasRadius = ei->hasRadius;
        e.axis = ei->axis;
        e.hasAxis = ei->hasAxis;
      }
      if (!q.geometryType.empty() && e.kind != q.geometryType)
        continue;
      if (q.normal && (glm::length(e.normal) < 0.5 ||
                       glm::dot(glm::normalize(e.normal), *q.normal) <
                           std::cos(q.angleTol)))
        continue;
      // Axis sign is arbitrary (a cylinder axis has no outward), so |dot|.
      if (q.axis &&
          (!e.hasAxis || std::abs(glm::dot(glm::normalize(e.axis), *q.axis)) <
                             std::cos(q.angleTol)))
        continue;
      if (q.radius &&
          (!e.hasRadius || std::abs(e.radius - *q.radius) > q.radiusTol))
        continue;
      if (q.minArea && e.area < *q.minArea)
        continue;
      if (q.maxArea && e.area > *q.maxArea)
        continue;
      if (q.minLength && e.length < *q.minLength)
        continue;
      if (q.maxLength && e.length > *q.maxLength)
        continue;
      if (q.nearPoint && glm::length(e.point - *q.nearPoint) > q.maxDistance)
        continue;
      // Last: the one filter that runs an extrema per element.
      if (q.onPoint && !Measure::DistanceToElementAt(bodies[bi], wantFaces, idx,
                                                     *q.onPoint, q.maxDistance))
        continue;
      if (const auto it = names.find(idx); it != names.end())
        e.name = &it->second;
      count++;
      visit(e);
    }
  }
  return count;
}

} // namespace remote
