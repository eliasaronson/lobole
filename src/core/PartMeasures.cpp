// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/PartMeasures.h"

#include "core/Measure.h"
#include "core/MeasureRadius.h"
#include "core/MeshMeasure.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace partmeasure {

namespace {

std::string Known(const std::vector<std::string>& known, size_t cap) {
  if (known.empty())
    return "none exist yet";
  std::string out;
  const size_t shown = std::min(known.size(), cap);
  for (size_t i = 0; i < shown; i++)
    out += (i ? ", " : "") + known[i];
  if (known.size() > shown)
    out += ", +" + std::to_string(known.size() - shown) + " more";
  return out;
}

} // namespace

std::set<uint64_t> ResolveBodies(const Document& doc,
                                 const nlohmann::json& list, const char* what) {
  if (!list.is_array() || list.empty())
    throw std::runtime_error(std::string("`") + what +
                             "` is a non-empty list of body names or the "
                             "feature ids that created them");
  const auto known = [&] {
    std::vector<std::string> v;
    for (const Body& b : doc.GetBodies())
      v.push_back("'" + b.name + "' (" + std::to_string(b.createdBy) + ")");
    return Known(v, 40);
  };
  std::set<uint64_t> out;
  for (const nlohmann::json& e : list) {
    bool hit = false;
    if (e.is_number_unsigned()) {
      const uint64_t id = e.get<uint64_t>();
      for (const Body& b : doc.GetBodies())
        if (b.createdBy == id) {
          out.insert(id);
          hit = true;
        }
      if (!hit)
        throw std::runtime_error(std::string(what) +
                                 ": no body was created "
                                 "by feature " +
                                 std::to_string(id) + "; bodies: " + known());
    } else if (e.is_string()) {
      const std::string name = e.get<std::string>();
      for (const Body& b : doc.GetBodies())
        if (b.name == name) {
          out.insert(b.createdBy);
          hit = true;
        }
      if (!hit)
        throw std::runtime_error(std::string(what) + ": no body '" + name +
                                 "'; bodies: " + known());
    } else {
      throw std::runtime_error(std::string(what) +
                               " entries are body names or feature ids, not " +
                               e.dump());
    }
  }
  return out;
}

Measure::DocumentMass MassOf(const std::vector<Body>& bodies,
                             const Measure::LaidUpBodies* laidUp,
                             const Measure::PartShare* share) {
  std::string err;
  const auto mass = Measure::MassOfBodies(bodies, &err, {}, laidUp, share);
  if (!mass)
    throw std::runtime_error(err);
  if (mass->bodies.empty())
    throw std::runtime_error(
        bodies.empty() ? "no bodies"
                       : "only reference bodies (derived ghosts), which "
                         "weigh nothing here; set reference: false on the "
                         "Derived feature to count one");
  return *mass;
}

Measure::DocumentMass MassOf(const Document& part,
                             const Measure::LaidUpBodies* laidUp) {
  std::string why;
  const std::optional<Measure::PartShare> share =
      Measure::PartShareOf(part, &why);
  if (!why.empty())
    throw std::runtime_error(why);
  return MassOf(part.GetBodies(), laidUp, share ? &*share : nullptr);
}

Section SectionOf(const std::vector<Body>& bodies, const glm::dvec3& origin,
                  const glm::dvec3& normal, bool enclosed) {
  const auto area = Measure::CrossSectionArea(bodies, origin, normal);
  if (!area)
    throw std::runtime_error(
        "section failed — the plane may cut no body at all; check the "
        "bodies' bbox_min/bbox_max in get_state against the plane");
  Section s;
  s.openBodies = Measure::OpenAtSection(bodies, origin, normal);
  s.openMeshes = meshmeasure::Section(bodies, origin, normal, false).openBodies;
  const bool open = !s.openBodies.empty() || !s.openMeshes.empty();
  if (!open || *area > 0.0)
    s.area = *area;
  if (open) {
    std::string names;
    for (const auto* list : {&s.openBodies, &s.openMeshes})
      for (const std::string& n : *list)
        names += (names.empty() ? "'" : ", '") + n + "'";
    const bool one = s.openBodies.size() + s.openMeshes.size() == 1;
    s.openNote =
        names + (one ? " is" : " are") +
        " open: the surfaces the plane cuts (an open shell or mesh, or closed "
        "shells one inside another) do not say where the material is, so " +
        (s.area ? "the area is the other bodies' alone"
                : "this cut has no area") +
        ". Close " +
        (s.openBodies.empty() ? "the mesh's holes"
                              : "the part in the source CAD") +
        ", or section a solid modelled in its place";
  }
  if (enclosed && open) {
    s.enclosedNote = "not measured: " + s.openNote;
  } else if (enclosed) {
    const auto inside = Measure::SectionEnclosedArea(bodies, origin, normal);
    if (!inside)
      throw std::runtime_error("enclosed area failed -- see the log");
    s.enclosed = *inside;
    // Zero with material cut is the ring not closing HERE, which is worth
    // saying: a wall with a door or a window in it at this height is
    // open, and a plane above the openings encloses the room.
    if (*inside <= 0.0 && *area > 0.0)
      s.enclosedNote =
          "the cut material rings nothing at this plane: an opening (a "
          "door, a window, a gap between bodies) breaks the ring. Cut "
          "where it is whole, e.g. above the openings";
  }
  return s;
}

SectionReading SectionAreaMeasure(const Document& doc,
                                  const nlohmann::json& m) {
  glm::dvec3 origin(0.0), normal(0.0, 0.0, 1.0);
  if (m.contains("base_plane")) {
    const std::string bp = m.at("base_plane").get<std::string>();
    normal = bp == "xz"   ? glm::dvec3(0, 1, 0)
             : bp == "yz" ? glm::dvec3(1, 0, 0)
                          : glm::dvec3(0, 0, 1);
    origin = normal * m.at("offset").get<double>();
  } else {
    const auto& o = m.at("origin");
    const auto& n = m.at("normal");
    origin = {o[0].get<double>(), o[1].get<double>(), o[2].get<double>()};
    normal = {n[0].get<double>(), n[1].get<double>(), n[2].get<double>()};
  }
  std::vector<Body> chosen;
  const std::vector<Body>* bodies = &doc.GetBodies();
  if (m.contains("bodies")) {
    const std::set<uint64_t> ids = ResolveBodies(doc, m.at("bodies"), "bodies");
    for (const Body& b : doc.GetBodies())
      if (ids.count(b.createdBy) != 0)
        chosen.push_back(b);
    bodies = &chosen;
  }
  const bool enclosed = m.at("of").get<std::string>() == "enclosed";
  const Section s = SectionOf(*bodies, origin, normal, enclosed);
  if (!s.openNote.empty())
    throw std::runtime_error("section area cannot be measured: " + s.openNote);
  SectionReading r;
  r.value = enclosed ? *s.enclosed : *s.area;
  if (enclosed)
    r.detail["material_area"] = *s.area;
  if (!s.enclosedNote.empty())
    r.detail["note"] = s.enclosedNote;
  return r;
}

size_t BodyCount(const Document& doc) {
  size_t n = 0;
  for (const Body& b : doc.GetBodies())
    n += b.reference ? 0 : 1;
  return n;
}

glm::dvec3 BoxSize(const Document& doc) {
  bool any = false;
  glm::dvec3 lo(0.0), hi(0.0);
  for (const Body& b : doc.GetBodies()) {
    if (b.reference)
      continue;
    glm::dvec3 mn(0.0), mx(0.0);
    BodyBounds(b, mn, mx, /*tight=*/true);
    lo = any ? glm::min(lo, mn) : mn;
    hi = any ? glm::max(hi, mx) : mx;
    any = true;
  }
  if (!any)
    throw std::runtime_error("the part has no body to measure a box of");
  return hi - lo;
}

namespace {

glm::dvec3 Vec3Of(const nlohmann::json& v, const std::string& what) {
  if (!v.is_array() || v.size() != 3 ||
      !std::all_of(v.begin(), v.end(),
                   [](const nlohmann::json& c) { return c.is_number(); }))
    throw std::runtime_error("min_radius " + what + " is [x, y, z], not " +
                             v.dump());
  return {v[0].get<double>(), v[1].get<double>(), v[2].get<double>()};
}

} // namespace

Measure::RadiusQuery RadiusQueryFrom(const nlohmann::json& m) {
  Measure::RadiusQuery q;
  const bool facing = m.contains("facing"), away = m.contains("away_from");
  if (facing && away)
    throw std::runtime_error(
        "min_radius takes `facing` (one way) or `away_from` (a way that "
        "follows the surface round a point or an axis), not both");
  if ((facing || away) != m.contains("within_deg"))
    throw std::runtime_error(
        "min_radius takes `facing` ([x, y, z], the way the surface faces) "
        "or `away_from` ({origin_mm, direction?}) with `within_deg` (how "
        "far from it a normal may lean), both or neither");
  if (!facing && !away)
    return q;
  if (facing) {
    const glm::dvec3 d = Vec3Of(m.at("facing"), "facing (a direction)");
    if (!(glm::length(d) > 1e-12))
      throw std::runtime_error("min_radius facing has no length: it is the "
                               "way the surface faces");
    q.facing = glm::normalize(d);
  } else {
    const nlohmann::json& a = m.at("away_from");
    if (!a.is_object() || !a.contains("origin_mm"))
      throw std::runtime_error(
          "min_radius away_from is {origin_mm: [x, y, z]} (away from a "
          "point) or {origin_mm, direction: [x, y, z]} (away from the axis "
          "through it), not " +
          a.dump());
    for (const auto& [k, v] : a.items())
      if (k != "origin_mm" && k != "direction")
        throw std::runtime_error("min_radius away_from does not take `" + k +
                                 "`: it takes origin_mm and direction");
    q.awayFrom = Vec3Of(a.at("origin_mm"), "away_from.origin_mm");
    if (a.contains("direction")) {
      const glm::dvec3 d =
          Vec3Of(a.at("direction"), "away_from.direction (an axis)");
      if (!(glm::length(d) > 1e-12))
        throw std::runtime_error("min_radius away_from.direction has no "
                                 "length: it is the axis's");
      q.awayAxis = glm::normalize(d);
    }
  }
  const nlohmann::json& w = m.at("within_deg");
  if (!w.is_number() || !(w.get<double>() > 0.0 && w.get<double>() <= 180.0))
    throw std::runtime_error("min_radius within_deg is an angle above 0 and "
                             "up to 180, not " +
                             w.dump());
  q.withinDeg = w.get<double>();
  return q;
}

RadiusReading
MinRadius(const Document& doc, const nlohmann::json& m,
          const std::vector<std::vector<Measure::RadiusCover>>* covers) {
  Measure::RadiusQuery q = RadiusQueryFrom(m);
  if (covers != nullptr)
    q.covers = *covers;
  std::vector<Body> chosen;
  const std::vector<Body>* bodies = &doc.GetBodies();
  if (m.contains("bodies")) {
    const std::set<uint64_t> ids = ResolveBodies(doc, m.at("bodies"), "bodies");
    for (const Body& b : doc.GetBodies())
      if (ids.count(b.createdBy) != 0)
        chosen.push_back(b);
    bodies = &chosen;
  }
  const auto r = Measure::MinConvexRadius(*bodies, q);
  if (!r)
    throw std::runtime_error("min_radius: " + r.error());
  RadiusReading out;
  out.detail["faces"] = r->faces;
  out.detail["edges"] = r->edges;
  if (covers != nullptr)
    out.detail["covered_edges"] = r->coveredEdges;
  if (!r->found) {
    // Nothing convex faces that way: no edge there is too sharp.
    out.value = std::numeric_limits<double>::max();
    out.detail["none"] = true;
    out.detail["why"] = q.facing || q.awayFrom
                            ? "nothing convex faces that way"
                            : "nothing on the surface is convex";
    return out;
  }
  out.value = r->radiusMm;
  out.detail["sharp"] = r->sharp;
  out.detail["at_mm"] = {r->at.x, r->at.y, r->at.z};
  out.detail["normal"] = {r->normal.x, r->normal.y, r->normal.z};
  out.detail["body"] = r->body;
  if (r->faceIndex >= 0)
    out.detail["face_index"] = r->faceIndex;
  if (r->edgeIndex >= 0)
    out.detail["edge_index"] = r->edgeIndex;
  if (r->element.IsSet())
    out.detail["element"] = {{"feature_id", r->element.featureId},
                             {"element", r->element.name}};
  return out;
}

} // namespace partmeasure
