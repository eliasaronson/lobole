// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/MotionValue.h"

#include "cad/CADKernel.h"
#include "core/Requirements.h"
#include "core/RouteMotion.h"
#include "core/mesh/TriMesh.h"

#include <TopLoc_Location.hxx>
#include <gp_Quaternion.hxx>
#include <gp_Trsf.hxx>

#include "core/Angles.h"
#include "core/io/Serialization.h"

#include <glm/gtc/quaternion.hpp>

#include <algorithm>
#include <cmath>
#include <format>
#include <limits>
#include <map>
#include <stdexcept>
#include <unordered_map>

namespace motionvalue {

using json = nlohmann::json;

namespace {

[[noreturn]] void Refuse(const std::string& what, const std::string& why) {
  throw std::runtime_error("motion_value " + what + ": " + why);
}

void OnlyKeys(const json& j, std::initializer_list<const char*> ok,
              const std::string& what) {
  for (auto it = j.begin(); it != j.end(); ++it) {
    bool known = false;
    for (const char* k : ok)
      known = known || it.key() == k;
    if (!known) {
      std::string list;
      for (const char* k : ok)
        list += (list.empty() ? "" : ", ") + std::string(k);
      Refuse(what, "unknown key '" + it.key() + "' (accepted: " + list + ")");
    }
  }
}

glm::dvec3 Vec3(const json& v, const std::string& what, bool unit) {
  if (!v.is_array() || v.size() != 3 ||
      !std::all_of(v.begin(), v.end(),
                   [](const json& c) { return c.is_number(); }))
    Refuse(what, "is three numbers [x, y, z], not " + v.dump());
  const glm::dvec3 out{v[0].get<double>(), v[1].get<double>(),
                       v[2].get<double>()};
  if (!std::isfinite(out.x) || !std::isfinite(out.y) || !std::isfinite(out.z))
    Refuse(what, "holds a number that is not finite");
  if (unit) {
    const double len = glm::length(out);
    if (!(len > 1e-12))
      Refuse(what, "has no length: it is a direction");
    return out / len;
  }
  return out;
}

uint64_t OccurrenceId(const json& j, const char* key, const std::string& what) {
  if (!j.contains(key))
    Refuse(what,
           std::string("names its `") + key + "` (a top-level occurrence id)");
  const json& o = j.at(key);
  if (!o.is_number_integer() || o.get<int64_t>() <= 0)
    Refuse(what, std::string("`") + key +
                     "` is a top-level occurrence id "
                     "(list_occurrences), not " +
                     o.dump());
  return o.get<uint64_t>();
}

// `path` [placement, occurrence]: a moving occurrence inside a flexible
// placement, as a study's trace names one.
std::pair<uint64_t, uint64_t> PathOf(const json& j, const std::string& what) {
  const json& p = j.at("path");
  if (!p.is_array() || p.size() != 2 ||
      !std::all_of(p.begin(), p.end(), [](const json& v) {
        return v.is_number_integer() && v.get<int64_t>() > 0;
      }))
    Refuse(what, "`path` is [placement, occurrence]: a flexible placement's "
                 "id and the id of a moving occurrence of its sub-assembly, "
                 "not " +
                     p.dump());
  return {p[0].get<uint64_t>(), p[1].get<uint64_t>()};
}

Connector AnchorOf(uint64_t occurrence, const json& anchor,
                   const std::string& what) {
  try {
    return DocumentIO::ParseConnector(
        {{"occurrence", occurrence}, {"anchor", anchor}});
  } catch (const std::exception& e) {
    Refuse(what, std::string("`anchor` is a mate anchor ({frame: id} | "
                             "{origin: true} | {face: {feature_id, element}, "
                             "snap_edge?, snap_edge2?}): ") +
                     e.what());
  }
}

Point PointOf(const json& j, const std::string& what);
Direction DirectionOf(const json& j, const std::string& what);

Plane PlaneOf(const json& j, const std::string& what) {
  if (!j.is_object())
    Refuse(what, "is a plane {normal, through?}, not " + j.dump());
  OnlyKeys(j, {"normal", "through"}, what);
  if (!j.contains("normal"))
    Refuse(what, "needs `normal`, a direction");
  Plane p;
  p.normal = std::make_shared<Direction>(
      DirectionOf(j.at("normal"), what + ".normal"));
  if (j.contains("through"))
    p.through =
        std::make_shared<Point>(PointOf(j.at("through"), what + ".through"));
  return p;
}

Line LineOf(const json& j, const std::string& what) {
  if (!j.is_object())
    Refuse(what,
           std::string("is a line (") + kLineForms + "), not " + j.dump());
  if (j.contains("through")) {
    OnlyKeys(j, {"through"}, what);
    const json& arr = j.at("through");
    if (!arr.is_array() || arr.size() != 2)
      Refuse(what + ".through", "is two points [a, b], not " + arr.dump());
    Line l;
    l.kind = Line::Kind::Through;
    l.a = std::make_shared<Point>(PointOf(arr[0], what + ".through[0]"));
    l.b = std::make_shared<Point>(PointOf(arr[1], what + ".through[1]"));
    return l;
  }
  if (j.contains("point") || j.contains("direction")) {
    OnlyKeys(j, {"point", "direction"}, what);
    if (!j.contains("point"))
      Refuse(what, "needs `point`, a point");
    if (!j.contains("direction"))
      Refuse(what, "needs `direction`, a direction");
    Line l;
    l.kind = Line::Kind::PointDir;
    l.a = std::make_shared<Point>(PointOf(j.at("point"), what + ".point"));
    l.dir = std::make_shared<Direction>(
        DirectionOf(j.at("direction"), what + ".direction"));
    return l;
  }
  Refuse(what, std::string("is a line (accepted: ") + kLineForms + "), not " +
                   j.dump());
}

Point PointOf(const json& j, const std::string& what) {
  const auto badShape = [&]() -> void {
    Refuse(what, std::string("is a point {occurrence, point_mm | anchor} or a "
                             "construction (accepted: ") +
                     kPointConstructions + "), not " + j.dump().substr(0, 200));
  };
  if (!j.is_object())
    badShape();
  if (j.contains("intersect")) {
    Point::Intersect ic;
    const json& iv = j.at("intersect");
    if (iv.is_array()) {
      OnlyKeys(j, {"intersect", "plane"}, what);
      if (iv.size() != 2)
        Refuse(what + ".intersect", "takes two lines [a, b]");
      if (!j.contains("plane"))
        Refuse(what, "intersect needs `plane` {normal, through?}");
      ic.a = LineOf(iv[0], what + ".intersect[0]");
      ic.b = LineOf(iv[1], what + ".intersect[1]");
      ic.plane = PlaneOf(j.at("plane"), what + ".plane");
    } else if (iv.is_object()) {
      OnlyKeys(j, {"intersect"}, what);
      if (!iv.contains("plane"))
        Refuse(what + ".intersect", "needs `plane` {normal, through?}");
      if (iv.contains("lines")) {
        OnlyKeys(iv, {"lines", "plane"}, what + ".intersect");
        const json& lines = iv.at("lines");
        if (!lines.is_array() || lines.size() != 2)
          Refuse(what + ".intersect.lines", "takes two lines [a, b]");
        ic.a = LineOf(lines[0], what + ".intersect.lines[0]");
        ic.b = LineOf(lines[1], what + ".intersect.lines[1]");
      } else {
        OnlyKeys(iv, {"a", "b", "plane"}, what + ".intersect");
        if (!iv.contains("a") || !iv.contains("b"))
          Refuse(what + ".intersect",
                 "takes two lines (`a` and `b`, or `lines: [a, b]`)");
        ic.a = LineOf(iv.at("a"), what + ".intersect.a");
        ic.b = LineOf(iv.at("b"), what + ".intersect.b");
      }
      ic.plane = PlaneOf(iv.at("plane"), what + ".intersect.plane");
    } else {
      Refuse(what + ".intersect",
             "is two lines [a, b] with `plane`, or {a, b, plane}");
    }
    return Point{std::move(ic)};
  }
  if (j.contains("instant_centre")) {
    OnlyKeys(j, {"instant_centre"}, what);
    const json& sub = j.at("instant_centre");
    if (!sub.is_object())
      Refuse(what + ".instant_centre",
             "is {of: occurrence, relative_to?: occurrence, plane}");
    OnlyKeys(sub, {"of", "relative_to", "plane"}, what + ".instant_centre");
    Point::InstantCentre ic;
    ic.of = OccurrenceId(sub, "of", what + ".instant_centre");
    if (sub.contains("relative_to"))
      ic.relativeTo =
          OccurrenceId(sub, "relative_to", what + ".instant_centre");
    if (!sub.contains("plane"))
      Refuse(what + ".instant_centre", "needs `plane` {normal, through?}");
    ic.plane = PlaneOf(sub.at("plane"), what + ".instant_centre.plane");
    return Point{std::move(ic)};
  }
  if (j.contains("lowest_on")) {
    OnlyKeys(j, {"lowest_on"}, what);
    const json& sub = j.at("lowest_on");
    if (!sub.is_object())
      Refuse(what + ".lowest_on",
             "is {circle: {centre, axis, radius_mm}, along}");
    OnlyKeys(sub, {"circle", "along"}, what + ".lowest_on");
    if (!sub.contains("circle") || !sub.at("circle").is_object())
      Refuse(what + ".lowest_on", "needs `circle` {centre, axis, radius_mm}");
    const json& cj = sub.at("circle");
    OnlyKeys(cj, {"centre", "axis", "radius_mm"}, what + ".lowest_on.circle");
    if (!cj.contains("centre") || !cj.contains("axis") ||
        !cj.contains("radius_mm"))
      Refuse(what + ".lowest_on.circle",
             "needs `centre`, `axis` and `radius_mm`");
    if (!cj.at("radius_mm").is_number())
      Refuse(what + ".lowest_on.circle.radius_mm",
             "is a positive number (mm), not " + cj.at("radius_mm").dump());
    const double radius = cj.at("radius_mm").get<double>();
    if (!std::isfinite(radius) || !(radius > 0.0))
      Refuse(what + ".lowest_on.circle.radius_mm",
             "is more than 0 mm, not " + cj.at("radius_mm").dump());
    if (!sub.contains("along"))
      Refuse(what + ".lowest_on", "needs `along`, a direction");
    Point::LowestOn lo;
    lo.circle.centre = std::make_shared<Point>(
        PointOf(cj.at("centre"), what + ".lowest_on.circle.centre"));
    lo.circle.axis = std::make_shared<Direction>(
        DirectionOf(cj.at("axis"), what + ".lowest_on.circle.axis"));
    lo.circle.radiusMm = radius;
    lo.along = std::make_shared<Direction>(
        DirectionOf(sub.at("along"), what + ".lowest_on.along"));
    return Point{std::move(lo)};
  }
  if (j.contains("mirror")) {
    OnlyKeys(j, {"mirror"}, what);
    const json& sub = j.at("mirror");
    if (!sub.is_object())
      Refuse(what + ".mirror", "is {point, plane}");
    OnlyKeys(sub, {"point", "plane"}, what + ".mirror");
    if (!sub.contains("point"))
      Refuse(what + ".mirror", "needs `point`, a point");
    if (!sub.contains("plane"))
      Refuse(what + ".mirror", "needs `plane` {normal, through?}");
    Point::Mirror m;
    m.point = std::make_shared<Point>(
        PointOf(sub.at("point"), what + ".mirror.point"));
    m.plane = PlaneOf(sub.at("plane"), what + ".mirror.plane");
    return Point{std::move(m)};
  }
  if (!j.contains("occurrence") && !j.contains("path"))
    badShape();
  OnlyKeys(j, {"occurrence", "path", "point_mm", "anchor"}, what);
  Point::Fixed p;
  if (j.contains("occurrence") == j.contains("path"))
    Refuse(what, "names ONE of `occurrence` (a top-level occurrence) and "
                 "`path` ([placement, occurrence] inside a flexible "
                 "placement)");
  if (j.contains("path"))
    std::tie(p.occurrence, p.inner) = PathOf(j, what);
  else
    p.occurrence = OccurrenceId(j, "occurrence", what);
  if (j.contains("point_mm") == j.contains("anchor"))
    Refuse(what, "takes ONE of `point_mm` (in the part's coordinates) and "
                 "`anchor` (a mate anchor: its origin)");
  if (j.contains("anchor")) {
    p.anchored = true;
    p.connector = AnchorOf(p.occurrence, j.at("anchor"), what);
    if (p.inner != 0)
      p.connector.innerPath = {p.inner};
  } else {
    p.local = Vec3(j.at("point_mm"), what + ".point_mm", false);
  }
  return Point{std::move(p)};
}

Direction DirectionOf(const json& j, const std::string& what) {
  if (j.is_array()) {
    return Direction{Direction::World{Vec3(j, what, true)}};
  }
  const auto badShape = [&]() -> void {
    Refuse(what,
           std::string("is a direction: [x, y, z] in the assembly's frame, "
                       "{occurrence, direction | anchor}, or a construction "
                       "(accepted: ") +
               kDirectionConstructions + "), not " + j.dump().substr(0, 200));
  };
  if (!j.is_object())
    badShape();
  if (j.contains("velocity")) {
    OnlyKeys(j, {"velocity"}, what);
    const json& sub = j.at("velocity");
    if (!sub.is_object())
      Refuse(what + ".velocity", "is {of: point, relative_to?: occurrence}");
    OnlyKeys(sub, {"of", "relative_to"}, what + ".velocity");
    if (!sub.contains("of"))
      Refuse(what + ".velocity", "needs `of`, a point");
    Direction::Velocity v;
    v.of =
        std::make_shared<Point>(PointOf(sub.at("of"), what + ".velocity.of"));
    if (sub.contains("relative_to"))
      v.relativeTo = OccurrenceId(sub, "relative_to", what + ".velocity");
    return Direction{std::move(v)};
  }
  if (j.contains("square_to")) {
    const auto parseIn = [](const json& inObj, const std::string& w) {
      if (!inObj.is_object())
        Refuse(w, "is {normal: direction}");
      OnlyKeys(inObj, {"normal"}, w);
      if (!inObj.contains("normal"))
        Refuse(w, "needs `normal`, a direction");
      return std::make_shared<Direction>(
          DirectionOf(inObj.at("normal"), w + ".normal"));
    };
    Direction::SquareTo sq;
    if (j.contains("in")) {
      OnlyKeys(j, {"square_to", "in"}, what);
      sq.direction = std::make_shared<Direction>(
          DirectionOf(j.at("square_to"), what + ".square_to"));
      sq.normal = parseIn(j.at("in"), what + ".in");
    } else {
      OnlyKeys(j, {"square_to"}, what);
      const json& sub = j.at("square_to");
      if (!sub.is_object())
        Refuse(what + ".square_to", "is {direction, in: {normal}}");
      OnlyKeys(sub, {"direction", "in"}, what + ".square_to");
      if (!sub.contains("direction"))
        Refuse(what + ".square_to", "needs `direction`, a direction");
      if (!sub.contains("in"))
        Refuse(what + ".square_to", "needs `in` {normal}");
      sq.direction = std::make_shared<Direction>(
          DirectionOf(sub.at("direction"), what + ".square_to.direction"));
      sq.normal = parseIn(sub.at("in"), what + ".square_to.in");
    }
    return Direction{std::move(sq)};
  }
  if (j.contains("mirror")) {
    OnlyKeys(j, {"mirror"}, what);
    const json& sub = j.at("mirror");
    if (!sub.is_object())
      Refuse(what + ".mirror", "is {direction, plane}");
    OnlyKeys(sub, {"direction", "plane"}, what + ".mirror");
    if (!sub.contains("direction"))
      Refuse(what + ".mirror", "needs `direction`, a direction");
    if (!sub.contains("plane"))
      Refuse(what + ".mirror", "needs `plane` {normal, through?}");
    Direction::Mirror m;
    m.direction = std::make_shared<Direction>(
        DirectionOf(sub.at("direction"), what + ".mirror.direction"));
    m.plane = PlaneOf(sub.at("plane"), what + ".mirror.plane");
    return Direction{std::move(m)};
  }
  if (!j.contains("occurrence") && !j.contains("path"))
    badShape();
  OnlyKeys(j, {"occurrence", "path", "direction", "anchor"}, what);
  Direction::Occurrence d;
  if (j.contains("occurrence") == j.contains("path"))
    Refuse(what, "names ONE of `occurrence` (a top-level occurrence) and "
                 "`path` ([placement, occurrence] inside a flexible "
                 "placement)");
  if (j.contains("path"))
    std::tie(d.occurrence, d.inner) = PathOf(j, what);
  else
    d.occurrence = OccurrenceId(j, "occurrence", what);
  if (j.contains("direction") == j.contains("anchor"))
    Refuse(what, "takes ONE of `direction` (in the part's coordinates) and "
                 "`anchor` (a mate anchor: its Z)");
  if (j.contains("anchor")) {
    d.anchored = true;
    d.connector = AnchorOf(d.occurrence, j.at("anchor"), what);
    if (d.inner != 0)
      d.connector.innerPath = {d.inner};
  } else {
    d.vec = Vec3(j.at("direction"), what + ".direction", true);
  }
  return Direction{std::move(d)};
}

Reading ReadingOf(const json& j, const std::string& what) {
  if (!j.is_object() || !j.contains("quantity") ||
      !j.at("quantity").is_string())
    Refuse(what, std::string("is {quantity: ") + kQuantities + ", ...}, not " +
                     j.dump().substr(0, 200));
  const std::string q = j.at("quantity").get<std::string>();
  Reading r;
  const auto need = [&](const char* key, const char* is) {
    if (!j.contains(key))
      Refuse(what, "quantity " + q + " needs `" + key + "`, " + is);
  };
  if (q == "angle") {
    OnlyKeys(j, {"quantity", "a", "b", "about"}, what);
    need("a", "a direction");
    need("b", "a direction");
    r.quantity = Quantity::Angle;
    r.da = DirectionOf(j.at("a"), what + ".a");
    r.db = DirectionOf(j.at("b"), what + ".b");
    if (j.contains("about"))
      r.axis = Vec3(j.at("about"), what + ".about", true);
  } else if (q == "distance") {
    OnlyKeys(j, {"quantity", "a", "b", "along"}, what);
    need("a", "a point");
    need("b", "a point");
    r.quantity = Quantity::Distance;
    r.pa = PointOf(j.at("a"), what + ".a");
    r.pb = PointOf(j.at("b"), what + ".b");
    if (j.contains("along"))
      r.axis = Vec3(j.at("along"), what + ".along", true);
  } else if (q == "position") {
    OnlyKeys(j, {"quantity", "a", "along"}, what);
    need("a", "a point");
    need("along", "the direction [x, y, z] in the assembly's frame its "
                  "coordinate is measured along");
    r.quantity = Quantity::Position;
    r.pa = PointOf(j.at("a"), what + ".a");
    r.axis = Vec3(j.at("along"), what + ".along", true);
  } else if (q == "mate") {
    OnlyKeys(j, {"quantity", "mate"}, what);
    need("mate", "a mate id (list_mates)");
    if (!j.at("mate").is_number_integer() || j.at("mate").get<int64_t>() <= 0)
      Refuse(what,
             "`mate` is a mate id (list_mates), not " + j.at("mate").dump());
    r.quantity = Quantity::Mate;
    r.mate = j.at("mate").get<uint64_t>();
  } else if (q == "extent") {
    OnlyKeys(j, {"quantity", "of", "along"}, what);
    need("of", "an occurrence id or id chain \"2/17\", or a list of them");
    need("along", "the direction [x, y, z] in the assembly's frame the "
                  "reach is measured along");
    r.quantity = Quantity::Extent;
    const json& of = j.at("of");
    if (of.is_array()) {
      if (of.empty())
        Refuse(what, "`of` names at least one occurrence");
      for (const json& c : of)
        r.of.push_back(req::OccurrenceChain(c, what + ".of"));
    } else {
      r.of.push_back(req::OccurrenceChain(of, what + ".of"));
    }
    r.axis = Vec3(j.at("along"), what + ".along", true);
  } else {
    Refuse(what,
           "unknown quantity '" + q + "' (accepted: " + kQuantities + ")");
  }
  return r;
}

std::string UnitOf(const Reading& r, const AssemblyDocument& asmDoc) {
  switch (r.quantity) {
  case Quantity::Angle:
    return "deg";
  case Quantity::Distance:
  case Quantity::Position:
  case Quantity::Extent:
    return "mm";
  case Quantity::Mate:
    break;
  }
  const Mate* m = asmDoc.FindMateById(r.mate);
  return m && m->type == MateType::Slider ? "mm" : "deg";
}

// --- Recursive walkers over Point / Direction / Line / Plane -----------------

void OccurrencesIn(const Point& p, std::vector<uint64_t>& out);
void OccurrencesIn(const Direction& d, std::vector<uint64_t>& out);

// While WhyNot collects: the placements a `path` enters, which must be
// flexible. One collection at a time per thread.
thread_local std::vector<uint64_t>* t_pathRoots = nullptr;

void OccurrencesIn(const Plane& pl, std::vector<uint64_t>& out) {
  OccurrencesIn(*pl.normal, out);
  if (pl.through)
    OccurrencesIn(*pl.through, out);
}

void OccurrencesIn(const Line& l, std::vector<uint64_t>& out) {
  OccurrencesIn(*l.a, out);
  if (l.kind == Line::Kind::Through)
    OccurrencesIn(*l.b, out);
  else
    OccurrencesIn(*l.dir, out);
}

void OccurrencesIn(const Point& p, std::vector<uint64_t>& out) {
  std::visit(
      [&](const auto& v) {
        using T = std::decay_t<decltype(v)>;
        if constexpr (std::is_same_v<T, Point::Fixed>) {
          out.push_back(v.occurrence);
          if (v.inner != 0 && t_pathRoots)
            t_pathRoots->push_back(v.occurrence);
        } else if constexpr (std::is_same_v<T, Point::Intersect>) {
          OccurrencesIn(v.a, out);
          OccurrencesIn(v.b, out);
          OccurrencesIn(v.plane, out);
        } else if constexpr (std::is_same_v<T, Point::InstantCentre>) {
          out.push_back(v.of);
          if (v.relativeTo)
            out.push_back(*v.relativeTo);
          OccurrencesIn(v.plane, out);
        } else if constexpr (std::is_same_v<T, Point::LowestOn>) {
          OccurrencesIn(*v.circle.centre, out);
          OccurrencesIn(*v.circle.axis, out);
          OccurrencesIn(*v.along, out);
        } else if constexpr (std::is_same_v<T, Point::Mirror>) {
          OccurrencesIn(*v.point, out);
          OccurrencesIn(v.plane, out);
        }
      },
      p.value);
}

void OccurrencesIn(const Direction& d, std::vector<uint64_t>& out) {
  std::visit(
      [&](const auto& v) {
        using T = std::decay_t<decltype(v)>;
        if constexpr (std::is_same_v<T, Direction::World>) {
        } else if constexpr (std::is_same_v<T, Direction::Occurrence>) {
          out.push_back(v.occurrence);
          if (v.inner != 0 && t_pathRoots)
            t_pathRoots->push_back(v.occurrence);
        } else if constexpr (std::is_same_v<T, Direction::Velocity>) {
          OccurrencesIn(*v.of, out);
          if (v.relativeTo)
            out.push_back(*v.relativeTo);
        } else if constexpr (std::is_same_v<T, Direction::SquareTo>) {
          OccurrencesIn(*v.direction, out);
          OccurrencesIn(*v.normal, out);
        } else if constexpr (std::is_same_v<T, Direction::Mirror>) {
          OccurrencesIn(*v.direction, out);
          OccurrencesIn(v.plane, out);
        }
      },
      d.value);
}

void Occurrences(const Reading& r, std::vector<uint64_t>& out) {
  switch (r.quantity) {
  case Quantity::Angle:
    OccurrencesIn(r.da, out);
    OccurrencesIn(r.db, out);
    break;
  case Quantity::Distance:
    OccurrencesIn(r.pb, out);
    [[fallthrough]];
  case Quantity::Position:
    OccurrencesIn(r.pa, out);
    break;
  case Quantity::Mate:
    break;
  case Quantity::Extent:
    for (const std::vector<uint64_t>& chain : r.of)
      out.push_back(chain.front());
    break;
  }
}

void Mates(const Reading& r, std::vector<uint64_t>& out) {
  if (r.quantity == Quantity::Mate)
    out.push_back(r.mate);
}

// --- Anchor resolution and sample-wise evaluation ----------------------------

// The local frame (columns X, Y, Z, origin) an anchor names in its
// occurrence's part coordinates, resolved once: the run moves the
// occurrence, never the anchor on it.
struct Frames {
  const AssemblyDocument& asmDoc;
  const assembly::PartResolver& parts;
  const assembly::AssemblyResolver& assemblies;
  glm::dmat4 Of(const Connector& c, const std::string& what) const {
    std::string why;
    const auto f =
        assembly::ConnectorLocalFrame(c, asmDoc, parts, &why, assemblies);
    if (!f)
      throw std::runtime_error(
          what + "'s anchor on occurrence " + std::to_string(c.occurrenceId) +
          " does not resolve" + (why.empty() ? std::string() : ": " + why));
    if (c.innerPath.size() != 1)
      return *f;
    // On a moving part of a flexible placement: the frame resolves in the
    // placement's own space, at the part's pose there; carried back into
    // the part's own coordinates, which the run moves.
    const Occurrence* F = asmDoc.FindById(c.occurrenceId);
    const AssemblyDocument* sub =
        F && assemblies ? assemblies(F->partId) : nullptr;
    const Occurrence* k = sub ? sub->FindById(c.innerPath.front()) : nullptr;
    if (k == nullptr)
      throw std::runtime_error(what + ": occurrence " +
                               std::to_string(c.innerPath.front()) +
                               " is not in the placement " +
                               std::to_string(c.occurrenceId) + " names");
    return glm::inverse(assembly::InnerPlacement(*F, *k)) * *f;
  }
};

struct ResolvedReading {
  const Reading* reading = nullptr;
  std::string what;
  bool mateTurns = true;
};

struct EvalContext {
  const Frames& frames;
  std::vector<double> driver;
  std::vector<const motion::Sample*> samples;
  std::vector<std::unordered_map<uint64_t, glm::dmat4>> worlds;
  std::unordered_map<const Connector*, glm::dvec3> anchorPoint;
  std::unordered_map<const Connector*, glm::dvec3> anchorDir;
  std::unordered_map<const void*, std::vector<std::optional<glm::dvec3>>>
      pointCache;
  std::unordered_map<const void*, std::vector<std::optional<glm::dvec3>>>
      dirCache;

  // Every moving occurrence inside a flexible placement, by its path.
  std::vector<std::map<std::pair<uint64_t, uint64_t>, glm::dmat4>> leaves;

  const glm::dmat4& World(uint64_t occ, size_t i,
                          const std::string& what) const {
    const auto it = worlds[i].find(occ);
    if (it == worlds[i].end())
      throw std::runtime_error(what + ": the run does not place occurrence " +
                               std::to_string(occ));
    return it->second;
  }
  // ...or, with `inner`, the moving occurrence of that placement. One the
  // run does not move inside its placement is refused, naming those it
  // does: it rides on the placement, which is what to name.
  const glm::dmat4& World(uint64_t occ, uint64_t inner, size_t i,
                          const std::string& what) const {
    if (inner == 0)
      return World(occ, i, what);
    const auto it = leaves[i].find({occ, inner});
    if (it != leaves[i].end())
      return it->second;
    std::string moving;
    for (const auto& [key, w] : leaves[i])
      if (key.first == occ)
        moving += (moving.empty() ? "" : ", ") + std::to_string(key.second);
    throw std::runtime_error(
        what + ": occurrence " + std::to_string(inner) +
        " does not move inside placement " + std::to_string(occ) +
        " over this run, so it rides on the placement: name the placement "
        "itself (moving inside it: " +
        (moving.empty() ? std::string("none") : moving) + ")");
  }
};

void ResolveAnchors(const Point& p, EvalContext& ctx, const std::string& what);
void ResolveAnchors(const Direction& d, EvalContext& ctx,
                    const std::string& what);

void ResolveAnchors(const Plane& pl, EvalContext& ctx,
                    const std::string& what) {
  ResolveAnchors(*pl.normal, ctx, what + ".normal");
  if (pl.through)
    ResolveAnchors(*pl.through, ctx, what + ".through");
}

void ResolveAnchors(const Line& l, EvalContext& ctx, const std::string& what) {
  ResolveAnchors(*l.a, ctx, what);
  if (l.kind == Line::Kind::Through)
    ResolveAnchors(*l.b, ctx, what);
  else
    ResolveAnchors(*l.dir, ctx, what);
}

void ResolveAnchors(const Point& p, EvalContext& ctx, const std::string& what) {
  std::visit(
      [&](const auto& v) {
        using T = std::decay_t<decltype(v)>;
        if constexpr (std::is_same_v<T, Point::Fixed>) {
          if (v.anchored)
            ctx.anchorPoint[&v.connector] =
                glm::dvec3(ctx.frames.Of(v.connector, what)[3]);
        } else if constexpr (std::is_same_v<T, Point::Intersect>) {
          ResolveAnchors(v.a, ctx, what + ".intersect");
          ResolveAnchors(v.b, ctx, what + ".intersect");
          ResolveAnchors(v.plane, ctx, what + ".plane");
        } else if constexpr (std::is_same_v<T, Point::InstantCentre>) {
          ResolveAnchors(v.plane, ctx, what + ".plane");
        } else if constexpr (std::is_same_v<T, Point::LowestOn>) {
          ResolveAnchors(*v.circle.centre, ctx, what + ".circle.centre");
          ResolveAnchors(*v.circle.axis, ctx, what + ".circle.axis");
          ResolveAnchors(*v.along, ctx, what + ".along");
        } else if constexpr (std::is_same_v<T, Point::Mirror>) {
          ResolveAnchors(*v.point, ctx, what + ".mirror");
          ResolveAnchors(v.plane, ctx, what + ".plane");
        }
      },
      p.value);
}

void ResolveAnchors(const Direction& d, EvalContext& ctx,
                    const std::string& what) {
  std::visit(
      [&](const auto& v) {
        using T = std::decay_t<decltype(v)>;
        if constexpr (std::is_same_v<T, Direction::World>) {
        } else if constexpr (std::is_same_v<T, Direction::Occurrence>) {
          if (v.anchored)
            ctx.anchorDir[&v.connector] =
                glm::normalize(glm::dvec3(ctx.frames.Of(v.connector, what)[2]));
        } else if constexpr (std::is_same_v<T, Direction::Velocity>) {
          ResolveAnchors(*v.of, ctx, what + ".velocity");
        } else if constexpr (std::is_same_v<T, Direction::SquareTo>) {
          ResolveAnchors(*v.direction, ctx, what + ".square_to");
          ResolveAnchors(*v.normal, ctx, what + ".normal");
        } else if constexpr (std::is_same_v<T, Direction::Mirror>) {
          ResolveAnchors(*v.direction, ctx, what + ".mirror");
          ResolveAnchors(v.plane, ctx, what + ".plane");
        }
      },
      d.value);
}

ResolvedReading ResolveReading(const Reading& r, EvalContext& ctx,
                               const std::string& what) {
  ResolvedReading rr;
  rr.reading = &r;
  rr.what = what;
  switch (r.quantity) {
  case Quantity::Angle:
    ResolveAnchors(r.da, ctx, what + ".a");
    ResolveAnchors(r.db, ctx, what + ".b");
    break;
  case Quantity::Distance:
    ResolveAnchors(r.pb, ctx, what + ".b");
    [[fallthrough]];
  case Quantity::Position:
    ResolveAnchors(r.pa, ctx, what + ".a");
    break;
  case Quantity::Mate: {
    const Mate* m = ctx.frames.asmDoc.FindMateById(r.mate);
    if (m == nullptr)
      throw std::runtime_error(what + ": mate " + std::to_string(r.mate) +
                               " is gone");
    if (m->type == MateType::Cylindrical || m->type == MateType::Planar ||
        m->type == MateType::Ball || m->type == MateType::Fastened)
      throw std::runtime_error(
          what + ": mate " + std::to_string(r.mate) +
          " is not a revolute or a slider, so it has no one value to read");
    rr.mateTurns = m->type == MateType::Revolute;
    break;
  }
  case Quantity::Extent:
    break;
  }
  return rr;
}

glm::dmat4 RigidInverse(const glm::dmat4& m) {
  const glm::dmat3 rt = glm::transpose(glm::dmat3(m));
  const glm::dvec3 t = glm::dvec3(m[3]);
  glm::dmat4 out(rt);
  out[3] = glm::dvec4(-(rt * t), 1.0);
  return out;
}

// Derivative at `at` of the parabola through (x0, y0), (x1, y1), (x2, y2).
glm::dvec3 Deriv3(double x0, double x1, double x2, double at,
                  const glm::dvec3& y0, const glm::dvec3& y1,
                  const glm::dvec3& y2, const std::string& what) {
  const double d0 = (x0 - x1) * (x0 - x2);
  const double d1 = (x1 - x0) * (x1 - x2);
  const double d2 = (x2 - x0) * (x2 - x1);
  if (std::abs(d0) < 1e-24 || std::abs(d1) < 1e-24 || std::abs(d2) < 1e-24)
    throw std::runtime_error(what + ": repeated driver values in samples");
  return y0 * ((2.0 * at - x1 - x2) / d0) + y1 * ((2.0 * at - x0 - x2) / d1) +
         y2 * ((2.0 * at - x0 - x1) / d2);
}

// Logarithm on SO(3): axis-angle rotation vector theta * u for dR in SO(3).
glm::dvec3 RotationVector(const glm::dmat3& dR) {
  glm::dquat q = glm::normalize(glm::quat_cast(dR));
  if (q.w < 0.0)
    q = -q;
  const glm::dvec3 v(q.x, q.y, q.z);
  const double sinHalf = glm::length(v);
  if (sinHalf < 1e-12)
    return 2.0 * v;
  const double angle = 2.0 * std::atan2(sinHalf, q.w);
  return (angle / sinHalf) * v;
}

glm::dvec3 EvalPoint(const Point& p, size_t i, EvalContext& ctx,
                     const std::string& what);
glm::dvec3 EvalDirection(const Direction& d, size_t i, EvalContext& ctx,
                         const std::string& what);

struct EvalPlane {
  glm::dvec3 normal{0.0};
  glm::dvec3 through{0.0};
};

EvalPlane EvaluatePlane(const Plane& pl, size_t i, EvalContext& ctx,
                        const std::string& what) {
  EvalPlane out;
  out.normal = EvalDirection(*pl.normal, i, ctx, what + ".normal");
  if (pl.through)
    out.through = EvalPoint(*pl.through, i, ctx, what + ".through");
  return out;
}

glm::dvec3 ProjectToPlane(const glm::dvec3& p, const EvalPlane& pl) {
  return p - glm::dot(p - pl.through, pl.normal) * pl.normal;
}

glm::dvec3 EvalPoint(const Point& p, size_t i, EvalContext& ctx,
                     const std::string& what) {
  auto& vec = ctx.pointCache[&p];
  if (vec.empty())
    vec.resize(ctx.samples.size());
  if (vec[i])
    return *vec[i];

  const glm::dvec3 result = std::visit(
      [&](const auto& v) -> glm::dvec3 {
        using T = std::decay_t<decltype(v)>;
        if constexpr (std::is_same_v<T, Point::Fixed>) {
          const glm::dvec3 local =
              v.anchored ? ctx.anchorPoint.at(&v.connector) : v.local;
          return glm::dvec3(ctx.World(v.occurrence, v.inner, i, what) *
                            glm::dvec4(local, 1.0));
        } else if constexpr (std::is_same_v<T, Point::Intersect>) {
          const EvalPlane pl = EvaluatePlane(v.plane, i, ctx, what + ".plane");
          const auto lineInPlane = [&](const Line& l, const char* tag) {
            const glm::dvec3 p0 =
                ProjectToPlane(EvalPoint(*l.a, i, ctx, what), pl);
            const glm::dvec3 dRaw = l.kind == Line::Kind::Through
                                        ? EvalPoint(*l.b, i, ctx, what) -
                                              EvalPoint(*l.a, i, ctx, what)
                                        : EvalDirection(*l.dir, i, ctx, what);
            const glm::dvec3 dProj =
                dRaw - glm::dot(dRaw, pl.normal) * pl.normal;
            const double len = glm::length(dProj);
            if (!(len > 1e-12))
              throw std::runtime_error(
                  what + ": " + tag +
                  " has no direction in the plane at sample " +
                  std::to_string(i));
            return std::pair{p0, dProj / len};
          };
          const auto [p1, u1] = lineInPlane(v.a, "first line");
          const auto [p2, u2] = lineInPlane(v.b, "second line");
          const double det = glm::dot(glm::cross(u1, u2), pl.normal);
          if (std::abs(det) < 1e-9)
            throw std::runtime_error(
                what + ": lines are parallel in the plane at sample " +
                std::to_string(i));
          const double t1 = glm::dot(glm::cross(p2 - p1, u2), pl.normal) / det;
          return p1 + t1 * u1;
        } else if constexpr (std::is_same_v<T, Point::InstantCentre>) {
          const size_t n = ctx.samples.size();
          if (n < 3)
            throw std::runtime_error(
                what + ": instant_centre needs three samples; the study has " +
                std::to_string(n));
          const size_t c = std::clamp<size_t>(i, 1, n - 2);
          const auto relPose = [&](size_t k) -> glm::dmat4 {
            const glm::dmat4& wA = ctx.World(v.of, k, what);
            if (!v.relativeTo)
              return wA;
            return RigidInverse(ctx.World(*v.relativeTo, k, what)) * wA;
          };
          const glm::dmat4 Ti = relPose(i);
          const glm::dmat3 RiT = glm::transpose(glm::dmat3(Ti));
          glm::dvec3 pos[3];
          glm::dvec3 rot[3];
          for (size_t m = 0; m < 3; m++) {
            const size_t k = c - 1 + m;
            const glm::dmat4 Tk = k == i ? Ti : relPose(k);
            pos[m] = glm::dvec3(Tk[3]);
            rot[m] =
                k == i ? glm::dvec3(0.0) : RotationVector(glm::dmat3(Tk) * RiT);
          }
          const double at = ctx.driver[i];
          const double x0 = ctx.driver[c - 1], x1 = ctx.driver[c],
                       x2 = ctx.driver[c + 1];
          glm::dvec3 pRel = pos[i - (c - 1)];
          glm::dvec3 v0 = Deriv3(x0, x1, x2, at, pos[0], pos[1], pos[2], what);
          glm::dvec3 omega =
              Deriv3(x0, x1, x2, at, rot[0], rot[1], rot[2], what);
          if (v.relativeTo) {
            const glm::dmat4& wB = ctx.World(*v.relativeTo, i, what);
            const glm::dmat3 rB(wB);
            pRel = glm::dvec3(wB * glm::dvec4(pRel, 1.0));
            v0 = rB * v0;
            omega = rB * omega;
          }
          const EvalPlane pl = EvaluatePlane(v.plane, i, ctx, what + ".plane");
          const double omegaN = glm::dot(omega, pl.normal);
          if (std::abs(omegaN) <= 1e-9)
            throw std::runtime_error(
                what + ": occurrence " + std::to_string(v.of) +
                " only translates in the plane at sample " + std::to_string(i));
          const glm::dvec3 pPlane = ProjectToPlane(pRel, pl);
          const glm::dvec3 vPlane = v0 + glm::cross(omega, pPlane - pRel);
          return pPlane + glm::cross(pl.normal, vPlane) / omegaN;
        } else if constexpr (std::is_same_v<T, Point::LowestOn>) {
          const glm::dvec3 centre =
              EvalPoint(*v.circle.centre, i, ctx, what + ".circle.centre");
          const glm::dvec3 axis =
              EvalDirection(*v.circle.axis, i, ctx, what + ".circle.axis");
          const glm::dvec3 along =
              EvalDirection(*v.along, i, ctx, what + ".along");
          const glm::dvec3 radial = along - glm::dot(along, axis) * axis;
          const double len = glm::length(radial);
          if (!(len > 1e-12))
            throw std::runtime_error(
                what + ": `along` lies along the circle's axis at sample " +
                std::to_string(i) +
                ", so no point on the circle is farthest along it");
          return centre + v.circle.radiusMm * (radial / len);
        } else if constexpr (std::is_same_v<T, Point::Mirror>) {
          const glm::dvec3 pt = EvalPoint(*v.point, i, ctx, what + ".mirror");
          const EvalPlane pl = EvaluatePlane(v.plane, i, ctx, what + ".plane");
          return pt - 2.0 * glm::dot(pt - pl.through, pl.normal) * pl.normal;
        }
      },
      p.value);

  vec[i] = result;
  return result;
}

glm::dvec3 EvalDirection(const Direction& d, size_t i, EvalContext& ctx,
                         const std::string& what) {
  auto& vec = ctx.dirCache[&d];
  if (vec.empty())
    vec.resize(ctx.samples.size());
  if (vec[i])
    return *vec[i];

  const glm::dvec3 result = std::visit(
      [&](const auto& v) -> glm::dvec3 {
        using T = std::decay_t<decltype(v)>;
        if constexpr (std::is_same_v<T, Direction::World>) {
          return v.vec;
        } else if constexpr (std::is_same_v<T, Direction::Occurrence>) {
          const glm::dvec3 local =
              v.anchored ? ctx.anchorDir.at(&v.connector) : v.vec;
          return glm::normalize(
              glm::dvec3(ctx.World(v.occurrence, v.inner, i, what) *
                         glm::dvec4(local, 0.0)));
        } else if constexpr (std::is_same_v<T, Direction::Velocity>) {
          const size_t n = ctx.samples.size();
          if (n < 3)
            throw std::runtime_error(
                what + ": velocity needs three samples; the study has " +
                std::to_string(n));
          const size_t c = std::clamp<size_t>(i, 1, n - 2);
          glm::dvec3 pts[3];
          for (size_t m = 0; m < 3; m++) {
            const size_t k = c - 1 + m;
            glm::dvec3 pt = EvalPoint(*v.of, k, ctx, what + ".velocity");
            if (v.relativeTo)
              pt = glm::dvec3(RigidInverse(ctx.World(*v.relativeTo, k, what)) *
                              glm::dvec4(pt, 1.0));
            pts[m] = pt;
          }
          glm::dvec3 vel =
              Deriv3(ctx.driver[c - 1], ctx.driver[c], ctx.driver[c + 1],
                     ctx.driver[i], pts[0], pts[1], pts[2], what);
          if (v.relativeTo)
            vel = glm::dvec3(ctx.World(*v.relativeTo, i, what) *
                             glm::dvec4(vel, 0.0));
          const double len = glm::length(vel);
          if (!(len > 1e-12))
            throw std::runtime_error(what + ": point does not move at sample " +
                                     std::to_string(i));
          return vel / len;
        } else if constexpr (std::is_same_v<T, Direction::SquareTo>) {
          const glm::dvec3 dir =
              EvalDirection(*v.direction, i, ctx, what + ".square_to");
          const glm::dvec3 normal =
              EvalDirection(*v.normal, i, ctx, what + ".normal");
          const glm::dvec3 proj = dir - glm::dot(dir, normal) * normal;
          const double len = glm::length(proj);
          if (!(len > 1e-12))
            throw std::runtime_error(
                what + ": direction lies along the plane's normal at sample " +
                std::to_string(i));
          return glm::normalize(glm::cross(normal, proj / len));
        } else if constexpr (std::is_same_v<T, Direction::Mirror>) {
          const glm::dvec3 dir =
              EvalDirection(*v.direction, i, ctx, what + ".mirror");
          const EvalPlane pl = EvaluatePlane(v.plane, i, ctx, what + ".plane");
          return glm::normalize(dir -
                                2.0 * glm::dot(dir, pl.normal) * pl.normal);
        }
      },
      d.value);

  vec[i] = result;
  return result;
}

// The signed angle from b to a seen along `about` (right-handed), or the
// angle between them, degrees.
double AngleDeg(glm::dvec3 a, glm::dvec3 b,
                const std::optional<glm::dvec3>& about) {
  if (about) {
    a -= glm::dot(a, *about) * *about;
    b -= glm::dot(b, *about) * *about;
    if (glm::length(a) < 1e-9 || glm::length(b) < 1e-9)
      throw std::runtime_error("a direction lies along `about`, so it has no "
                               "angle seen along it");
    return angles::ToDegrees(
        std::atan2(glm::dot(glm::cross(b, a), *about), glm::dot(a, b)));
  }
  const double c = glm::dot(glm::normalize(a), glm::normalize(b));
  return angles::ToDegrees(std::acos(std::clamp(c, -1.0, 1.0)));
}

// The farthest the bodies under `r.of` reach along `r.axis` at sample `i`:
// the assembly posed there, each body turned so the axis is X, and its
// tight box's far side (a B-Rep's exact to its tolerance; a mesh body's
// farthest vertex).
double ExtentAt(const Reading& r, size_t i, EvalContext& ctx,
                const std::string& what) {
  const AssemblyDocument posed =
      route::PosedAt(ctx.frames.asmDoc, *ctx.samples[i]);
  // world -> a frame whose X is the axis: rows are the frame's axes.
  const glm::dvec3 x = glm::normalize(*r.axis);
  const glm::dvec3 seed =
      std::abs(x.x) < 0.9 ? glm::dvec3(1, 0, 0) : glm::dvec3(0, 1, 0);
  const glm::dvec3 y = glm::normalize(glm::cross(x, seed));
  const glm::dvec3 z = glm::cross(x, y);
  const glm::dmat3 toAxis = glm::transpose(glm::dmat3(x, y, z));
  const glm::dquat q = glm::normalize(glm::quat_cast(toAxis));
  gp_Trsf turn;
  turn.SetRotation(gp_Quaternion(q.x, q.y, q.z, q.w));
  bool any = false;
  double reach = -std::numeric_limits<double>::max();
  for (const std::vector<uint64_t>& chain : r.of) {
    std::string why;
    if (assembly::OccurrenceAtChain(posed, chain, ctx.frames.assemblies,
                                    &why) == nullptr)
      throw std::runtime_error(what + ": occurrence " +
                               req::OccurrenceChainText(chain) +
                               " does not resolve: " + why);
    for (const Body& b : assembly::OccurrenceChainBodies(
             posed, ctx.frames.parts, ctx.frames.assemblies, chain)) {
      if (b.IsMesh()) {
        for (const glm::dvec3& p : b.mesh->positions) {
          reach = std::max(reach, glm::dot(p, x));
          any = true;
        }
      } else if (!b.shape.GetShape().IsNull()) {
        const CADShape turned(b.shape.GetShape().Moved(TopLoc_Location(turn)));
        glm::dvec3 lo, hi;
        turned.GetBoundingBox(lo, hi, true);
        reach = std::max(reach, hi.x);
        any = true;
      }
    }
  }
  if (!any)
    throw std::runtime_error(what + ": nothing visible under the occurrences "
                                    "it reads");
  return reach;
}

double ReadAt(const ResolvedReading& rr, size_t i, EvalContext& ctx) {
  const Reading& r = *rr.reading;
  switch (r.quantity) {
  case Quantity::Angle: {
    const glm::dvec3 a = EvalDirection(r.da, i, ctx, rr.what + ".a");
    const glm::dvec3 b = EvalDirection(r.db, i, ctx, rr.what + ".b");
    return AngleDeg(a, b, r.axis);
  }
  case Quantity::Distance: {
    const glm::dvec3 a = EvalPoint(r.pa, i, ctx, rr.what + ".a");
    const glm::dvec3 b = EvalPoint(r.pb, i, ctx, rr.what + ".b");
    return r.axis ? glm::dot(a - b, *r.axis) : glm::length(a - b);
  }
  case Quantity::Position: {
    const glm::dvec3 a = EvalPoint(r.pa, i, ctx, rr.what + ".a");
    return glm::dot(a, *r.axis);
  }
  case Quantity::Extent:
    return ExtentAt(r, i, ctx, rr.what);
  case Quantity::Mate:
    for (const motion::Sample::MateValue& mv : ctx.samples[i]->mates)
      if (mv.path.empty() && mv.mate == r.mate)
        return rr.mateTurns ? angles::ToDegrees(mv.rotation) : mv.offset;
    throw std::runtime_error(rr.what + ": mate " + std::to_string(r.mate) +
                             " does not move in this study");
  }
  return 0.0;
}

// A signed angle about an axis, followed across +-180 so a curve through
// it stays one curve.
void Unwrap(std::vector<double>& v) {
  for (size_t i = 1; i < v.size(); i++) {
    while (v[i] - v[i - 1] > 180.0)
      v[i] -= 360.0;
    while (v[i] - v[i - 1] < -180.0)
      v[i] += 360.0;
  }
}

std::vector<double> EvaluateReadingSeries(const Reading& r, EvalContext& ctx,
                                          const std::string& what) {
  const ResolvedReading rr = ResolveReading(r, ctx, what);
  const size_t n = ctx.samples.size();
  std::vector<double> vals;
  vals.reserve(n);
  for (size_t i = 0; i < n; i++)
    vals.push_back(ReadAt(rr, i, ctx));
  if (r.quantity == Quantity::Angle && r.axis)
    Unwrap(vals);
  return vals;
}

bool IsConstructedPoint(const Point& p) {
  return !std::holds_alternative<Point::Fixed>(p.value);
}

const Point* PrimaryConstructedPoint(const Reading& r) {
  if (r.quantity == Quantity::Position && IsConstructedPoint(r.pa))
    return &r.pa;
  if (r.quantity == Quantity::Distance) {
    if (IsConstructedPoint(r.pa))
      return &r.pa;
    if (IsConstructedPoint(r.pb))
      return &r.pb;
  }
  return nullptr;
}

const char* TakeName(Take t) {
  switch (t) {
  case Take::At:
    return "at";
  case Take::Slope:
    return "slope";
  case Take::Min:
    return "min";
  case Take::Max:
    return "max";
  case Take::Span:
    return "span";
  }
  return "";
}

} // namespace

Spec ParseSpec(const json& m, bool needTake) {
  Spec s;
  const bool hasReading = m.contains("reading");
  const bool hasReadings = m.contains("readings");
  const bool hasExpr = m.contains("expression");
  if (hasReading && (hasReadings || hasExpr))
    Refuse("reading",
           "takes ONE of `reading` and a formula (`readings` + `expression`)");
  if (!hasReading && !hasReadings && !hasExpr)
    Refuse("reading", std::string("is required: {quantity: ") + kQuantities +
                          ", ...} or a formula (`readings` + `expression`)");
  if (hasReading) {
    if (m.contains("unit"))
      Refuse("unit",
             "is only for a formula reading (`readings` + `expression`): a "
             "single `reading` carries its own unit");
    s.reading = ReadingOf(m.at("reading"), "reading");
  } else {
    if (!hasReadings || !hasExpr)
      Refuse("readings",
             "a formula reading needs both `readings` (name -> reading) and "
             "`expression`");
    const json& rds = m.at("readings");
    if (!rds.is_object() || rds.empty())
      Refuse("readings", "is a non-empty object: name -> reading");
    const auto& engine = ExpressionEngine::Default();
    for (auto it = rds.begin(); it != rds.end(); ++it) {
      if (!engine.IsValidParameterName(it.key()))
        Refuse("readings",
               "'" + it.key() + "' is not a name an expression can use");
      s.readings.emplace(it.key(),
                         ReadingOf(it.value(), "readings." + it.key()));
    }
    const json& ex = m.at("expression");
    if (!ex.is_string() || ex.get<std::string>().empty())
      Refuse("expression", "is a non-empty expression string");
    const std::string exprText = ex.get<std::string>();
    const auto compiled = engine.Compile(exprText);
    if (!compiled)
      Refuse("expression",
             "'" + exprText + "' does not parse: " + compiled.error().message +
                 " (at " + std::to_string(compiled.error().offset) + ")");
    s.expression = exprText;
    if (m.contains("unit")) {
      const json& u = m.at("unit");
      if (!u.is_string() || u.get<std::string>().empty())
        Refuse("unit", "is a non-empty unit string, not " + u.dump());
      s.unit = u.get<std::string>();
    }
  }
  if (m.contains("against"))
    s.against = ReadingOf(m.at("against"), "against");
  if (m.contains("take")) {
    const json& t = m.at("take");
    const std::string v = t.is_string() ? t.get<std::string>() : t.dump();
    if (v == "at")
      s.take = Take::At;
    else if (v == "slope")
      s.take = Take::Slope;
    else if (v == "min")
      s.take = Take::Min;
    else if (v == "max")
      s.take = Take::Max;
    else if (v == "span")
      s.take = Take::Span;
    else
      Refuse("take", "unknown take '" + v + "' (accepted: " + kTakes + ")");
  } else if (needTake) {
    Refuse("take", std::string("is required: what number of the curve is "
                               "held (accepted: ") +
                       kTakes + ")");
  }
  const bool reads = s.take == Take::At || s.take == Take::Slope;
  if (m.contains("at")) {
    if (!m.at("at").is_number())
      Refuse("at", "is a number, in the against reading's unit (the "
                   "driver's when there is none), not " +
                       m.at("at").dump());
    if (!reads)
      Refuse("at", std::string("is read only by take at and slope, not ") +
                       (s.take ? TakeName(*s.take) : "the curve alone"));
    s.at = m.at("at").get<double>();
  } else if (reads) {
    Refuse("at", std::string("is required by take ") + TakeName(*s.take) +
                     ": the against reading's value (the driver's when "
                     "there is none) it is read at");
  }
  return s;
}

std::string WhyNot(const AssemblyDocument& asmDoc, const Spec& spec) {
  std::vector<uint64_t> occs;
  std::vector<uint64_t> mates;
  std::vector<uint64_t> pathRoots;
  const auto collect = [&](const Reading& r) {
    t_pathRoots = &pathRoots;
    Occurrences(r, occs);
    t_pathRoots = nullptr;
    Mates(r, mates);
  };
  if (spec.reading)
    collect(*spec.reading);
  for (const auto& [name, r] : spec.readings)
    collect(r);
  if (spec.against)
    collect(*spec.against);
  for (uint64_t id : occs)
    if (asmDoc.FindById(id) == nullptr)
      return "occurrence " + std::to_string(id) +
             " is not a top-level occurrence of the assembly (list "
             "occurrences)";
  for (uint64_t id : pathRoots)
    if (const Occurrence* o = asmDoc.FindById(id); o && !o->flexible) {
      std::string flexible;
      for (const Occurrence& f : asmDoc.GetOccurrences())
        if (f.flexible)
          flexible += (flexible.empty() ? "" : ", ") + std::to_string(f.id) +
                      " (" + f.name + ")";
      return "a path enters placement " + std::to_string(id) + " (" + o->name +
             "), which is not flexible, so nothing inside it moves on its "
             "own: name the placement itself (flexible placements: " +
             (flexible.empty() ? std::string("none") : flexible) + ")";
    }
  for (uint64_t id : mates)
    if (asmDoc.FindMateById(id) == nullptr)
      return "mate " + std::to_string(id) + " is gone";
  return "";
}

Series Evaluate(const AssemblyDocument& asmDoc,
                const assembly::PartResolver& parts,
                const assembly::AssemblyResolver& assemblies,
                const MotionStudy& study, const motion::Result& result,
                const Spec& spec, const SymbolTable& projectSymbols) {
  if (const std::string why = WhyNot(asmDoc, spec); !why.empty())
    throw std::runtime_error(why);
  if (!result.error.empty())
    throw std::runtime_error("motion study " + std::to_string(study.id) +
                             " did not run: " + result.error);
  const Frames frames{asmDoc, parts, assemblies};
  EvalContext ctx{frames, {}, {}, {}, {}, {}, {}, {}, {}};
  const bool turns = study.driverDof == MateDof::Rotation;
  size_t unsolved = 0;
  for (const motion::Sample& s : result.samples) {
    if (!s.solved) {
      unsolved++;
      continue;
    }
    ctx.samples.push_back(&s);
    ctx.driver.push_back(turns ? angles::ToDegrees(s.value) : s.value);
    std::unordered_map<uint64_t, glm::dmat4> worlds;
    worlds.reserve(s.worlds.size());
    for (const auto& [occ, w] : s.worlds)
      worlds.emplace(occ, w);
    ctx.worlds.push_back(std::move(worlds));
    std::map<std::pair<uint64_t, uint64_t>, glm::dmat4> leaves;
    for (const motion::Sample::LeafWorld& l : s.leaves)
      leaves[{l.root, l.occurrence}] = l.world;
    ctx.leaves.push_back(std::move(leaves));
  }
  if (unsolved > 0)
    throw std::runtime_error(std::to_string(unsolved) + " of " +
                             std::to_string(result.samples.size()) +
                             " samples of motion study " +
                             std::to_string(study.id) +
                             " did not solve, so the reading there is "
                             "unknown");
  if (ctx.samples.empty())
    throw std::runtime_error("motion study " + std::to_string(study.id) +
                             " has no sample to read");

  Series out;
  out.driverUnit = turns ? "deg" : "mm";
  out.driver = ctx.driver;
  out.xUnit = spec.against ? UnitOf(*spec.against, asmDoc) : out.driverUnit;

  const Point* constructedPt = nullptr;
  if (spec.reading) {
    out.yUnit = UnitOf(*spec.reading, asmDoc);
    out.y = EvaluateReadingSeries(*spec.reading, ctx, "reading");
    constructedPt = PrimaryConstructedPoint(*spec.reading);
  } else {
    out.yUnit = spec.unit.value_or("unitless");
    const auto compiled = ExpressionEngine::Default().Compile(*spec.expression);
    if (!compiled)
      throw std::runtime_error("motion_value expression '" + *spec.expression +
                               "': " + compiled.error().message);
    std::map<std::string, std::vector<double>> seriesMap;
    for (const auto& [name, r] : spec.readings) {
      seriesMap.emplace(name,
                        EvaluateReadingSeries(r, ctx, "readings." + name));
      if (!constructedPt)
        constructedPt = PrimaryConstructedPoint(r);
    }
    const size_t n = ctx.samples.size();
    out.y.reserve(n);
    for (size_t i = 0; i < n; i++) {
      SymbolTable sym = projectSymbols;
      for (const auto& [name, vals] : seriesMap)
        sym[name] = vals[i];
      const auto v = (*compiled)->Evaluate(sym);
      if (!v)
        throw std::runtime_error("motion_value expression '" +
                                 *spec.expression + "' at sample " +
                                 std::to_string(i) + ": " + v.error().message);
      out.y.push_back(*v);
    }
  }

  out.x = spec.against ? EvaluateReadingSeries(*spec.against, ctx, "against")
                       : out.driver;

  if (constructedPt) {
    const auto it = ctx.pointCache.find(constructedPt);
    if (it != ctx.pointCache.end() && it->second.size() == out.y.size()) {
      std::vector<glm::dvec3> pts;
      pts.reserve(out.y.size());
      for (const auto& opt : it->second)
        if (opt)
          pts.push_back(*opt);
      if (pts.size() == out.y.size())
        out.pointsMm = std::move(pts);
    }
  }
  return out;
}

Value TakeOf(const Series& s, const Spec& spec) {
  if (!spec.take)
    throw std::runtime_error("motion_value: no take was asked for");
  const size_t n = s.y.size();
  Value v;
  v.unit = s.yUnit;
  const Take take = *spec.take;
  if (take == Take::Min || take == Take::Max || take == Take::Span) {
    const auto lo = std::min_element(s.y.begin(), s.y.end());
    const auto hi = std::max_element(s.y.begin(), s.y.end());
    if (take == Take::Min) {
      v.value = *lo;
      v.sample = static_cast<size_t>(lo - s.y.begin());
    } else if (take == Take::Max) {
      v.value = *hi;
      v.sample = static_cast<size_t>(hi - s.y.begin());
    } else {
      v.value = *hi - *lo;
      v.sample = static_cast<size_t>(hi - s.y.begin());
    }
    return v;
  }
  const double at = *spec.at;
  const std::string what = spec.against ? "the against reading" : "the driver";
  if (n < 2)
    throw std::runtime_error("one sample has no curve to read at " +
                             std::format("{:.6g} {}", at, s.xUnit));
  // Monotonic over the samples, or `at` names more than one place.
  const double dir = s.x[1] - s.x[0];
  for (size_t i = 1; i < n; i++) {
    const double step = s.x[i] - s.x[i - 1];
    if (step == 0.0 || (step > 0.0) != (dir > 0.0))
      throw std::runtime_error(std::format(
          "{} turns back over the study (at sample {}, driver {:.6g} {}), so "
          "{:.6g} {} names more than one place on the curve: read it over a "
          "study that moves it one way",
          what, i, s.driver[i], s.driverUnit, at, s.xUnit));
  }
  const double lo = std::min(s.x.front(), s.x.back());
  const double hi = std::max(s.x.front(), s.x.back());
  const double eps = 1e-9 * std::max(1.0, hi - lo);
  if (at < lo - eps || at > hi + eps)
    throw std::runtime_error(std::format(
        "{} reaches {:.6g}..{:.6g} {} over the study, not {:.6g}: a value "
        "outside the samples is not extrapolated",
        what, lo, hi, s.xUnit, at));
  // The segment holding `at`.
  size_t i = 0;
  while (i + 2 < n && !((s.x[i] - at) * (s.x[i + 1] - at) <= 0.0))
    i++;
  const size_t nearest =
      std::abs(s.x[i] - at) <= std::abs(s.x[i + 1] - at) ? i : i + 1;
  v.sample = nearest;
  if (take == Take::At) {
    const double t = (at - s.x[i]) / (s.x[i + 1] - s.x[i]);
    v.value = s.y[i] + t * (s.y[i + 1] - s.y[i]);
    return v;
  }
  // The slope of the parabola through the three samples round `at`.
  if (n < 3)
    throw std::runtime_error("a slope needs three samples; the study has " +
                             std::to_string(n));
  const size_t c = std::clamp<size_t>(nearest, 1, n - 2);
  const double x0 = s.x[c - 1], x1 = s.x[c], x2 = s.x[c + 1];
  const double y0 = s.y[c - 1], y1 = s.y[c], y2 = s.y[c + 1];
  v.value = y0 * (2 * at - x1 - x2) / ((x0 - x1) * (x0 - x2)) +
            y1 * (2 * at - x0 - x2) / ((x1 - x0) * (x1 - x2)) +
            y2 * (2 * at - x0 - x1) / ((x2 - x0) * (x2 - x1));
  v.unit = s.yUnit + "/" + s.xUnit;
  return v;
}

json SeriesJson(const Series& s) {
  json samples = json::array();
  for (size_t i = 0; i < s.y.size(); i++)
    samples.push_back({{"driver", s.driver[i]}, {"x", s.x[i]}, {"y", s.y[i]}});
  json out{{"driver_unit", s.driverUnit},
           {"x_unit", s.xUnit},
           {"y_unit", s.yUnit},
           {"samples", samples}};
  if (s.pointsMm) {
    json pts = json::array();
    for (const glm::dvec3& p : *s.pointsMm)
      pts.push_back({p.x, p.y, p.z});
    out["points_mm"] = std::move(pts);
  }
  return out;
}

} // namespace motionvalue
