// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/MotionValue.h"

#include "core/Angles.h"
#include "core/io/Serialization.h"

#include <algorithm>
#include <cmath>
#include <format>
#include <limits>
#include <map>
#include <stdexcept>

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

uint64_t OccurrenceId(const json& j, const std::string& what) {
  if (!j.contains("occurrence"))
    Refuse(what, "names its `occurrence` (a top-level occurrence id)");
  const json& o = j.at("occurrence");
  if (!o.is_number_integer() || o.get<int64_t>() <= 0)
    Refuse(what, "`occurrence` is a top-level occurrence id "
                 "(list_occurrences), not " +
                     o.dump());
  return o.get<uint64_t>();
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

Point PointOf(const json& j, const std::string& what) {
  if (!j.is_object())
    Refuse(what, "is a point {occurrence, point_mm: [x, y, z] in its part's "
                 "coordinates} or {occurrence, anchor}, not " +
                     j.dump());
  OnlyKeys(j, {"occurrence", "point_mm", "anchor"}, what);
  Point p;
  p.occurrence = OccurrenceId(j, what);
  if (j.contains("point_mm") == j.contains("anchor"))
    Refuse(what, "takes ONE of `point_mm` (in the part's coordinates) and "
                 "`anchor` (a mate anchor: its origin)");
  if (j.contains("anchor")) {
    p.anchored = true;
    p.connector = AnchorOf(p.occurrence, j.at("anchor"), what);
  } else {
    p.local = Vec3(j.at("point_mm"), what + ".point_mm", false);
  }
  return p;
}

Direction DirectionOf(const json& j, const std::string& what) {
  Direction d;
  if (j.is_array()) {
    d.world = true;
    d.vec = Vec3(j, what, true);
    return d;
  }
  if (!j.is_object())
    Refuse(what, "is a direction: [x, y, z] in the assembly's frame, "
                 "{occurrence, direction: [x, y, z] in its part's "
                 "coordinates} or {occurrence, anchor} (its Z), not " +
                     j.dump());
  OnlyKeys(j, {"occurrence", "direction", "anchor"}, what);
  d.occurrence = OccurrenceId(j, what);
  if (j.contains("direction") == j.contains("anchor"))
    Refuse(what, "takes ONE of `direction` (in the part's coordinates) and "
                 "`anchor` (a mate anchor: its Z)");
  if (j.contains("anchor")) {
    d.anchored = true;
    d.connector = AnchorOf(d.occurrence, j.at("anchor"), what);
  } else {
    d.vec = Vec3(j.at("direction"), what + ".direction", true);
  }
  return d;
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
    return "mm";
  case Quantity::Mate:
    break;
  }
  const Mate* m = asmDoc.FindMateById(r.mate);
  return m && m->type == MateType::Slider ? "mm" : "deg";
}

void Occurrences(const Reading& r, std::vector<uint64_t>& out) {
  switch (r.quantity) {
  case Quantity::Angle:
    for (const Direction* d : {&r.da, &r.db})
      if (!d->world)
        out.push_back(d->occurrence);
    break;
  case Quantity::Distance:
    out.push_back(r.pb.occurrence);
    [[fallthrough]];
  case Quantity::Position:
    out.push_back(r.pa.occurrence);
    break;
  case Quantity::Mate:
    break;
  }
}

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
    return *f;
  }
};

// A reading with its anchors resolved: every point and direction in its
// occurrence's coordinates.
struct Local {
  Quantity quantity = Quantity::Angle;
  uint64_t occA = 0, occB = 0; // 0: fixed in the assembly frame
  glm::dvec3 a{0.0}, b{0.0};
  std::optional<glm::dvec3> axis;
  uint64_t mate = 0;
  bool mateTurns = true;
};

Local Resolve(const Reading& r, const Frames& frames, const std::string& what) {
  Local l;
  l.quantity = r.quantity;
  l.axis = r.axis;
  l.mate = r.mate;
  const auto point = [&](const Point& p, const std::string& w) {
    if (!p.anchored)
      return p.local;
    return glm::dvec3(frames.Of(p.connector, w)[3]);
  };
  const auto dir = [&](const Direction& d, const std::string& w,
                       uint64_t& occ) {
    occ = d.world ? 0 : d.occurrence;
    if (!d.anchored)
      return d.vec;
    return glm::normalize(glm::dvec3(frames.Of(d.connector, w)[2]));
  };
  switch (r.quantity) {
  case Quantity::Angle:
    l.a = dir(r.da, what + ".a", l.occA);
    l.b = dir(r.db, what + ".b", l.occB);
    break;
  case Quantity::Distance:
    l.occB = r.pb.occurrence;
    l.b = point(r.pb, what + ".b");
    [[fallthrough]];
  case Quantity::Position:
    l.occA = r.pa.occurrence;
    l.a = point(r.pa, what + ".a");
    break;
  case Quantity::Mate: {
    const Mate* m = frames.asmDoc.FindMateById(r.mate);
    if (m == nullptr)
      throw std::runtime_error(what + ": mate " + std::to_string(r.mate) +
                               " is gone");
    if (m->type == MateType::Cylindrical || m->type == MateType::Planar ||
        m->type == MateType::Ball || m->type == MateType::Fastened)
      throw std::runtime_error(
          what + ": mate " + std::to_string(r.mate) +
          " is not a revolute or a slider, so it has no one value to read");
    l.mateTurns = m->type == MateType::Revolute;
    break;
  }
  }
  return l;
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

double ReadAt(const Local& l, const motion::Sample& s,
              const std::map<uint64_t, glm::dmat4>& worlds,
              const std::string& what) {
  const auto world = [&](uint64_t occ) -> const glm::dmat4& {
    static const glm::dmat4 kIdentity{1.0};
    if (occ == 0)
      return kIdentity;
    const auto it = worlds.find(occ);
    if (it == worlds.end())
      throw std::runtime_error(what + ": the run does not place occurrence " +
                               std::to_string(occ));
    return it->second;
  };
  switch (l.quantity) {
  case Quantity::Angle: {
    const glm::dvec3 a = glm::dvec3(world(l.occA) * glm::dvec4(l.a, 0.0));
    const glm::dvec3 b = glm::dvec3(world(l.occB) * glm::dvec4(l.b, 0.0));
    return AngleDeg(a, b, l.axis);
  }
  case Quantity::Distance: {
    const glm::dvec3 a = glm::dvec3(world(l.occA) * glm::dvec4(l.a, 1.0));
    const glm::dvec3 b = glm::dvec3(world(l.occB) * glm::dvec4(l.b, 1.0));
    return l.axis ? glm::dot(a - b, *l.axis) : glm::length(a - b);
  }
  case Quantity::Position: {
    const glm::dvec3 a = glm::dvec3(world(l.occA) * glm::dvec4(l.a, 1.0));
    return glm::dot(a, *l.axis);
  }
  case Quantity::Mate:
    for (const motion::Sample::MateValue& mv : s.mates)
      if (mv.path.empty() && mv.mate == l.mate)
        return l.mateTurns ? angles::ToDegrees(mv.rotation) : mv.offset;
    throw std::runtime_error(what + ": mate " + std::to_string(l.mate) +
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
  if (!m.contains("reading"))
    Refuse("reading",
           std::string("is required: {quantity: ") + kQuantities + ", ...}");
  s.reading = ReadingOf(m.at("reading"), "reading");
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
  Occurrences(spec.reading, occs);
  if (spec.against)
    Occurrences(*spec.against, occs);
  for (uint64_t id : occs)
    if (asmDoc.FindById(id) == nullptr)
      return "occurrence " + std::to_string(id) +
             " is not a top-level occurrence of the assembly (list "
             "occurrences)";
  for (const Reading* r :
       {&spec.reading, spec.against ? &*spec.against : nullptr})
    if (r && r->quantity == Quantity::Mate &&
        asmDoc.FindMateById(r->mate) == nullptr)
      return "mate " + std::to_string(r->mate) + " is gone";
  return "";
}

Series Evaluate(const AssemblyDocument& asmDoc,
                const assembly::PartResolver& parts,
                const assembly::AssemblyResolver& assemblies,
                const MotionStudy& study, const motion::Result& result,
                const Spec& spec) {
  if (const std::string why = WhyNot(asmDoc, spec); !why.empty())
    throw std::runtime_error(why);
  if (!result.error.empty())
    throw std::runtime_error("motion study " + std::to_string(study.id) +
                             " did not run: " + result.error);
  const Frames frames{asmDoc, parts, assemblies};
  const Local reading = Resolve(spec.reading, frames, "reading");
  std::optional<Local> against;
  if (spec.against)
    against = Resolve(*spec.against, frames, "against");
  const bool turns = study.driverDof == MateDof::Rotation;
  Series out;
  out.driverUnit = turns ? "deg" : "mm";
  out.yUnit = UnitOf(spec.reading, asmDoc);
  out.xUnit = spec.against ? UnitOf(*spec.against, asmDoc) : out.driverUnit;
  size_t unsolved = 0;
  for (const motion::Sample& s : result.samples) {
    if (!s.solved) {
      unsolved++;
      continue;
    }
    std::map<uint64_t, glm::dmat4> worlds;
    for (const auto& [occ, w] : s.worlds)
      worlds.emplace(occ, w);
    const double d = turns ? angles::ToDegrees(s.value) : s.value;
    out.driver.push_back(d);
    out.y.push_back(ReadAt(reading, s, worlds, "reading"));
    out.x.push_back(against ? ReadAt(*against, s, worlds, "against") : d);
  }
  if (unsolved > 0)
    throw std::runtime_error(std::to_string(unsolved) + " of " +
                             std::to_string(result.samples.size()) +
                             " samples of motion study " +
                             std::to_string(study.id) +
                             " did not solve, so the reading there is "
                             "unknown");
  if (out.y.empty())
    throw std::runtime_error("motion study " + std::to_string(study.id) +
                             " has no sample to read");
  if (spec.reading.quantity == Quantity::Angle && spec.reading.axis)
    Unwrap(out.y);
  if (spec.against && spec.against->quantity == Quantity::Angle &&
      spec.against->axis)
    Unwrap(out.x);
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
  return {{"driver_unit", s.driverUnit},
          {"x_unit", s.xUnit},
          {"y_unit", s.yUnit},
          {"samples", samples}};
}

} // namespace motionvalue
