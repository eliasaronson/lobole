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
#include <TopTools_DataMapOfShapeInteger.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS_Shape.hxx>

#include <algorithm>
#include <cmath>
#include <cstdio>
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

// How many faces (explorer order) or edges (MapShapes order) the body has:
// the indices DescribeFaceAt and DescribeEdgeAt take.
int ElementCount(const Body& body, bool faces) {
  const TopoDS_Shape& shape = body.shape.GetShape();
  if (shape.IsNull())
    return 0;
  if (faces) {
    int n = 0;
    for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More(); ex.Next())
      ++n;
    return n;
  }
  TopTools_IndexedMapOfShape edges;
  TopExp::MapShapes(shape, TopAbs_EDGE, edges);
  return edges.Extent();
}

// For each edge of the body (MapShapes order), the faces it bounds, by
// face index (explorer order, the first appearance of a face).
std::vector<std::vector<int>> EdgeFaceIndices(const Body& body) {
  const TopoDS_Shape& shape = body.shape.GetShape();
  if (shape.IsNull())
    return {};
  TopTools_IndexedMapOfShape edges;
  TopExp::MapShapes(shape, TopAbs_EDGE, edges);
  TopTools_IndexedDataMapOfShapeListOfShape parents;
  TopExp::MapShapesAndAncestors(shape, TopAbs_EDGE, TopAbs_FACE, parents);
  TopTools_DataMapOfShapeInteger faceIndex;
  int k = 0;
  for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More(); ex.Next(), k++)
    if (!faceIndex.IsBound(ex.Current()))
      faceIndex.Bind(ex.Current(), k);
  std::vector<std::vector<int>> out(edges.Extent());
  for (int e = 1; e <= edges.Extent(); e++) {
    const int at = parents.FindIndex(edges(e));
    if (at == 0)
      continue;
    for (const TopoDS_Shape& f : parents(at)) {
      if (!faceIndex.IsBound(f))
        continue;
      const int fi = faceIndex.Find(f);
      if (std::find(out[e - 1].begin(), out[e - 1].end(), fi) ==
          out[e - 1].end())
        out[e - 1].push_back(fi);
    }
  }
  return out;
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

GeometryQuery ParseGeometryQuery(ui::AppState& state, Document* listed,
                                 const RpcParams& p, bool faces) {
  GeometryQuery q;
  q.faces = faces;
  q.maker = ParseElementFilter(state, listed, p);
  if (p.contains("circular")) {
    if (!p.at("circular").is_boolean())
      throw std::runtime_error("circular is true or false");
    q.circular = p.at("circular").get<bool>();
    if (q.circular && faces)
      throw std::runtime_error(
          "circular is for edges (a circle or an arc); a round face is "
          "geometry_type cylinder, cone, sphere or torus");
  }
  if (p.contains("between")) {
    if (faces)
      throw std::runtime_error("between is for edges: the edges joining a "
                               "face of one side to a face of the other");
    const json& b = p.at("between");
    if (!b.is_array() || b.size() != 2)
      throw std::runtime_error(
          "between is [a, b], each side a face name, a list of them or a "
          "face query");
    std::array<BetweenSide, 2> sides;
    for (size_t k = 0; k < 2; k++) {
      const json& side = b.at(k);
      BetweenSide& out = sides[k];
      if (side.is_string()) {
        out.names.push_back(side.get<std::string>());
      } else if (side.is_array()) {
        for (const json& n : side) {
          if (!n.is_string())
            throw std::runtime_error("between: a side's list holds face "
                                     "names, and " +
                                     n.dump() + " is not one");
          out.names.push_back(n.get<std::string>());
        }
        if (out.names.empty())
          throw std::runtime_error("between: a side lists no face");
      } else if (side.is_object()) {
        for (auto it = side.begin(); it != side.end(); ++it) {
          bool known = false;
          for (const char* const* k2 = kElementQueryKeys; *k2 != nullptr; ++k2)
            known = known || it.key() == *k2;
          if (!known || it.key() == "between" || it.key() == "circular" ||
              it.key() == "body") {
            std::string accepted;
            for (const char* const* k2 = kElementQueryKeys; *k2 != nullptr;
                 ++k2)
              if (std::string(*k2) != "between" &&
                  std::string(*k2) != "circular" && std::string(*k2) != "body")
                accepted += (accepted.empty() ? "" : ", ") + std::string(*k2);
            throw std::runtime_error("between: a side's face query takes no '" +
                                     it.key() + "' (accepted: " + accepted +
                                     ")");
          }
        }
        const RpcParams sp{side};
        out.query = std::make_shared<GeometryQuery>(
            ParseGeometryQuery(state, listed, sp, true));
        if (side.contains("expected_count"))
          out.expectedCount = side.at("expected_count").get<size_t>();
      } else {
        throw std::runtime_error(
            "between: each side is a face name, a list of them or a face "
            "query, and " +
            side.dump() + " is none of those");
      }
    }
    q.between = std::move(sides);
  }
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
  // `between`'s sides, per body: the faces each side names or matches.
  std::vector<std::array<std::set<int>, 2>> sides;
  if (q.between) {
    sides.resize(bodies.size());
    for (size_t k = 0; k < 2; k++) {
      const BetweenSide& side = (*q.between)[k];
      size_t found = 0;
      for (size_t bi = 0; bi < bodies.size(); bi++) {
        if (onlyBody >= 0 && bi != static_cast<size_t>(onlyBody))
          continue;
        for (const std::string& n : side.names)
          if (const auto at = bodies[bi].elementMap.Resolve(n)) {
            sides[bi][k].insert(*at);
            found++;
          }
        if (side.query)
          found += RunGeometryQuery(
              bodies, *side.query, static_cast<int>(bi),
              [&](const ElementMatch& f) { sides[bi][k].insert(f.index); });
      }
      if (!side.query)
        for (const std::string& n : side.names) {
          bool anywhere = false;
          for (size_t bi = 0; bi < bodies.size(); bi++)
            if ((onlyBody < 0 || bi == static_cast<size_t>(onlyBody)) &&
                bodies[bi].elementMap.Resolve(n))
              anywhere = true;
          if (!anywhere)
            throw std::runtime_error(
                "between: no face named '" + n + "' on " +
                (onlyBody >= 0 ? "that body" : "the part") +
                " (list_elements names them)");
        }
      if (side.expectedCount && found != *side.expectedCount)
        throw std::runtime_error(
            "between: side " + std::to_string(k + 1) +
            "'s face query matched " + std::to_string(found) + " face" +
            (found == 1 ? "" : "s") + ", and its expected_count is " +
            std::to_string(*side.expectedCount));
    }
  }
  for (size_t bi = 0; bi < bodies.size(); bi++) {
    if (onlyBody >= 0 && bi != static_cast<size_t>(onlyBody))
      continue;
    const int elementCount =
        std::min(kElementCap, ElementCount(bodies[bi], wantFaces));
    const std::vector<std::vector<int>> joins =
        q.between ? EdgeFaceIndices(bodies[bi])
                  : std::vector<std::vector<int>>{};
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
    for (int idx = 0; idx < elementCount; idx++) {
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
      if (const auto it = names.find(idx); it != names.end())
        e.name = &it->second;
      // What made it is read off its name, before anything is described:
      // an element with no name was made by nothing a filter can name.
      if (q.maker.Any() && (e.name == nullptr ||
                            !q.maker.Matches(topo::DecodeElementName(*e.name))))
        continue;
      if (q.between) {
        const std::vector<int> none;
        const std::vector<int>& fs = static_cast<size_t>(idx) < joins.size()
                                         ? joins[static_cast<size_t>(idx)]
                                         : none;
        bool joinsSides = false;
        for (const int a : fs)
          for (const int b : fs)
            joinsSides = joinsSides || (a != b && sides[bi][0].contains(a) &&
                                        sides[bi][1].contains(b));
        if (!joinsSides)
          continue;
      }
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
      if (q.circular && e.kind != "circle" && e.kind != "arc")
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
      count++;
      visit(e);
    }
  }
  return count;
}

const char* const kElementQueryKeys[] = {
    "angle_tol_deg", "axis",       "between",        "body",
    "circular",      "entity",     "expected_count", "geometry_type",
    "made_by",       "max_area",   "max_distance",   "max_length",
    "min_area",      "min_length", "near_point",     "normal",
    "on_point",      "radius",     "radius_tol",     "role",
    "via",           nullptr};

const char* ElementQueryField(const std::string& type, bool* faces) {
  const auto out = [&](const char* field, bool f) {
    if (faces != nullptr)
      *faces = f;
    return field;
  };
  if (type == "Fillet" || type == "Chamfer")
    return out("edges", false);
  if (type == "Shell")
    return out("open_faces", true);
  if (type == "Draft")
    return out("faces", true);
  return nullptr;
}

bool HoldsElementQuery(const json& spec) {
  if (!spec.is_object() || !spec.contains("type") ||
      !spec.at("type").is_string())
    return false;
  const char* field = ElementQueryField(spec.at("type").get<std::string>());
  return field != nullptr && spec.contains(field) && spec.at(field).is_object();
}

namespace {

std::string AcceptedQueryKeys() {
  std::string out;
  for (const char* const* k = kElementQueryKeys; *k != nullptr; ++k)
    out += (out.empty() ? "" : ", ") + std::string(*k);
  return out;
}

std::string Mm(const glm::dvec3& v) {
  char buf[96];
  std::snprintf(buf, sizeof buf, "[%.4g, %.4g, %.4g]", v.x, v.y, v.z);
  return buf;
}

} // namespace

std::vector<ElementRef> ResolveElementQuery(ui::AppState& state, Document& doc,
                                            const std::vector<Body>& bodies,
                                            json& spec) {
  const std::string type = spec.value("type", std::string{});
  bool faces = false;
  const char* field = ElementQueryField(type, &faces);
  if (field == nullptr || !spec.contains(field) || !spec.at(field).is_object())
    throw std::runtime_error(type + ": no element query to resolve");
  const json q = spec.at(field);
  const std::string where = type + "." + field;
  const char* what = faces ? "face" : "edge";
  const auto plural = [&](size_t n) {
    return std::to_string(n) + " " + what + (n == 1 ? "" : "s");
  };
  for (auto it = q.begin(); it != q.end(); ++it) {
    bool known = false;
    for (const char* const* k = kElementQueryKeys; *k != nullptr; ++k)
      known = known || it.key() == *k;
    if (!known)
      throw std::runtime_error(where + ": the query takes no '" + it.key() +
                               "' (accepted: " + AcceptedQueryKeys() + ")");
  }
  if (!q.contains("expected_count"))
    throw std::runtime_error(
        where + ": a query needs expected_count, how many " + what +
        "s it is meant to match -- one that matched twelve where four were "
        "meant would build, look right and be wrong");
  if (!q.at("expected_count").is_number_integer() ||
      q.at("expected_count").get<long long>() < 0)
    throw std::runtime_error(where + ": expected_count is a whole number >= 0");
  const size_t expected = q.at("expected_count").get<size_t>();
  int only = -1;
  if (q.contains("body")) {
    only = IntParam(q.at("body"), where + ": body (a body's index; get_state "
                                          "lists the bodies, in this order)");
    if (only < 0 || static_cast<size_t>(only) >= bodies.size())
      throw std::runtime_error(
          where + ": " +
          IndexError("body", only, bodies.size(), "get_state lists bodies"));
  }
  const RpcParams qp{q};
  const GeometryQuery gq = ParseGeometryQuery(state, &doc, qp, faces);
  // A Shell, or a Draft that names its body, looks at that body only.
  uint64_t bodyId = 0;
  if (spec.contains("body_id") && spec.at("body_id").is_number_integer())
    bodyId = spec.at("body_id").get<uint64_t>();
  struct Hit {
    size_t body;
    int index;
    std::string kind;
    glm::dvec3 point;
    std::optional<std::string> name;
  };
  std::vector<Hit> hits;
  RunGeometryQuery(bodies, gq, only, [&](const ElementMatch& e) {
    if (bodyId != 0 && bodies[e.body].createdBy != bodyId)
      return;
    hits.push_back({e.body, e.index, e.kind, e.point,
                    e.name != nullptr ? std::optional(*e.name) : std::nullopt});
  });
  const auto label = [&](const Hit& h) {
    return h.name ? *h.name
                  : std::string(what) + " " + std::to_string(h.index) +
                        " of body " + std::to_string(h.body) + " (a " + h.kind +
                        " at " + Mm(h.point) + " mm, no name)";
  };
  if (hits.size() != expected) {
    constexpr size_t kNamed = 12;
    std::string listed;
    for (size_t i = 0; i < hits.size() && i < kNamed; i++)
      listed += (listed.empty() ? "" : ", ") + label(hits[i]);
    if (hits.size() > kNamed)
      listed += ", and " + std::to_string(hits.size() - kNamed) + " more";
    throw std::runtime_error(
        where + ": the query matched " + plural(hits.size()) +
        ", and expected_count is " + std::to_string(expected) +
        (hits.empty() ? std::string() : ": " + listed) +
        " -- correct expected_count or narrow the query (query_geometry "
        "takes the same object). The document is unchanged");
  }
  std::map<size_t, size_t> perBody;
  for (const Hit& h : hits)
    perBody[h.body]++;
  if (perBody.size() > 1) {
    std::string which;
    for (const auto& [b, n] : perBody)
      which += (which.empty() ? "" : ", ") + std::string("body ") +
               std::to_string(b) + " '" + bodies[b].name + "' x" +
               std::to_string(n);
    throw std::runtime_error(where + ": the query matched " + what + "s on " +
                             std::to_string(perBody.size()) + " bodies (" +
                             which + "), and a " + type +
                             " works on one -- add body: <index>. The "
                             "document is unchanged");
  }
  std::vector<ElementRef> refs;
  for (const Hit& h : hits) {
    if (!h.name)
      throw std::runtime_error(
          where + ": the query matched " + label(h) +
          ", which has no stable name, so the " + type +
          " could not follow it through a regeneration -- narrow the query "
          "to leave it out. The document is unchanged");
    refs.push_back(ElementRef{bodies[h.body].createdBy, *h.name});
  }
  json list = json::array();
  for (const ElementRef& r : refs)
    list.push_back({{"feature_id", r.featureId}, {"element", r.name}});
  spec[field] = std::move(list);
  return refs;
}

} // namespace remote
