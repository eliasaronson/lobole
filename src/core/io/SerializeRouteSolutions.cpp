// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// A route's saved solution (v268,
// docs/assemblies/routing.md#a-saved-solution): the route::Solved its last
// build returned, with the keys it was built at, beside the route's file.
// Derived: a reopened route whose keys still match reads its run from here
// instead of solving again. Every number is written exactly -- the bulk
// arrays as f64 in the bin, the rest as json numbers, which nlohmann
// writes as the shortest text that reads back to the same double -- so a
// reopened route answers bit for bit what it answered when it was saved.

#include "core/InputHash.h"
#include "core/RouteSolve.h"
#include "core/io/SerializationInternal.h"

#include <cmath>
#include <stdexcept>

using json = nlohmann::json;

namespace {

// A double as json: a number, or the text of one that is not finite (json
// has no infinity; a check's limit may be one).
json D(double v) {
  if (std::isfinite(v))
    return v;
  return std::isnan(v) ? "nan" : (v > 0 ? "inf" : "-inf");
}

double DFrom(const json& j, const char* name) {
  if (j.is_number())
    return j.get<double>();
  if (j.is_string()) {
    const std::string s = j.get<std::string>();
    if (s == "inf")
      return std::numeric_limits<double>::infinity();
    if (s == "-inf")
      return -std::numeric_limits<double>::infinity();
    if (s == "nan")
      return std::numeric_limits<double>::quiet_NaN();
  }
  throw std::runtime_error(std::string("`") + name + "` is not a number");
}

json V3(const glm::dvec3& v) { return json::array({D(v.x), D(v.y), D(v.z)}); }

glm::dvec3 V3From(const json& j, const char* name) {
  if (!j.is_array() || j.size() != 3)
    throw std::runtime_error(std::string("`") + name +
                             "` is not three numbers");
  return {DFrom(j[0], name), DFrom(j[1], name), DFrom(j[2], name)};
}

json OptV3(const std::optional<glm::dvec3>& v) {
  return v ? V3(*v) : json(nullptr);
}

std::optional<glm::dvec3> OptV3From(const json& j, const char* key) {
  if (!j.contains(key) || j.at(key).is_null())
    return std::nullopt;
  return V3From(j.at(key), key);
}

std::vector<double> Flat(const std::vector<glm::dvec3>& v) {
  std::vector<double> out;
  out.reserve(3 * v.size());
  for (const glm::dvec3& p : v) {
    out.push_back(p.x);
    out.push_back(p.y);
    out.push_back(p.z);
  }
  return out;
}

std::vector<glm::dvec3> Unflat(const std::vector<double>& v, const char* name) {
  if (v.size() % 3 != 0)
    throw std::runtime_error(std::string("`") + name +
                             "` is not three numbers a point");
  std::vector<glm::dvec3> out;
  out.reserve(v.size() / 3);
  for (size_t i = 0; i < v.size(); i += 3)
    out.emplace_back(v[i], v[i + 1], v[i + 2]);
  return out;
}

json OptD(const std::optional<double>& v) { return v ? D(*v) : json(nullptr); }

std::optional<double> OptDFrom(const json& j, const char* key) {
  if (!j.contains(key) || j.at(key).is_null())
    return std::nullopt;
  return DFrom(j.at(key), key);
}

} // namespace

json RouteSectionToJson(const route::Section& s) {
  json wires = json::array();
  for (const route::ResolvedWire& w : s.wires)
    wires.push_back({{"name", w.name},
                     {"from", w.from},
                     {"to", w.to},
                     {"type", w.type},
                     {"od_mm", D(w.odMm)},
                     {"gauge_mm2", OptD(w.gaugeMm2)},
                     {"kg_per_m", D(w.kgPerM)},
                     {"min_bend_radius_mm", D(w.minBendRadiusMm)},
                     {"colour", w.colour},
                     {"part_number", w.partNumber}});
  return {{"type", s.type},
          {"od_mm", D(s.odMm)},
          {"wall_mm", D(s.wallMm)},
          {"min_bend_radius_mm", D(s.minBendRadiusMm)},
          {"min_bend_ratio", OptD(s.minBendRatio)},
          {"former_radius_mm", D(s.formerRadiusMm)},
          {"kg_per_m", OptD(s.kgPerM)},
          {"material", s.material},
          {"colour", s.colour},
          {"wires", std::move(wires)},
          {"fill", D(s.fill)},
          {"sleeve", s.sleeve},
          {"sleeve_wall_mm", D(s.sleeveWallMm)},
          {"sleeve_bend_ratio", D(s.sleeveBendRatio)},
          {"sleeve_kg_per_m", D(s.sleeveKgPerM)},
          {"sleeve_od_mm", D(s.sleeveOdMm)}};
}

route::Section RouteSectionFromJson(const json& j) {
  route::Section s;
  s.type = j.at("type").get<std::string>();
  s.odMm = DFrom(j.at("od_mm"), "od_mm");
  s.wallMm = DFrom(j.at("wall_mm"), "wall_mm");
  s.minBendRadiusMm = DFrom(j.at("min_bend_radius_mm"), "min_bend_radius_mm");
  s.minBendRatio = OptDFrom(j, "min_bend_ratio");
  s.formerRadiusMm = DFrom(j.at("former_radius_mm"), "former_radius_mm");
  s.kgPerM = OptDFrom(j, "kg_per_m");
  s.material = j.at("material").get<std::string>();
  s.colour = j.at("colour").get<std::string>();
  for (const json& w : j.at("wires")) {
    route::ResolvedWire r;
    r.name = w.at("name").get<std::string>();
    r.from = w.at("from").get<uint64_t>();
    r.to = w.at("to").get<uint64_t>();
    r.type = w.at("type").get<std::string>();
    r.odMm = DFrom(w.at("od_mm"), "od_mm");
    r.gaugeMm2 = OptDFrom(w, "gauge_mm2");
    r.kgPerM = DFrom(w.at("kg_per_m"), "kg_per_m");
    r.minBendRadiusMm = DFrom(w.at("min_bend_radius_mm"), "min_bend_radius_mm");
    r.colour = w.at("colour").get<std::string>();
    r.partNumber = w.at("part_number").get<std::string>();
    s.wires.push_back(std::move(r));
  }
  s.fill = DFrom(j.at("fill"), "fill");
  s.sleeve = j.at("sleeve").get<std::string>();
  s.sleeveWallMm = DFrom(j.at("sleeve_wall_mm"), "sleeve_wall_mm");
  s.sleeveBendRatio = DFrom(j.at("sleeve_bend_ratio"), "sleeve_bend_ratio");
  s.sleeveKgPerM = DFrom(j.at("sleeve_kg_per_m"), "sleeve_kg_per_m");
  s.sleeveOdMm = DFrom(j.at("sleeve_od_mm"), "sleeve_od_mm");
  return s;
}

namespace {

std::vector<uint64_t> Ids(const json& j) {
  return j.get<std::vector<uint64_t>>();
}

std::vector<int> Indices(const std::vector<size_t>& v) {
  return std::vector<int>(v.begin(), v.end());
}

} // namespace

json RouteSolutionToJson(const route::Solved& s, uint64_t key,
                         uint64_t fieldKey) {
  ResultArrayWriter w;
  const auto f64 = [&](const std::vector<double>& v) { return w.F64(v); };
  const auto pts = [&](const std::vector<glm::dvec3>& v) {
    return w.F64(Flat(v));
  };
  json nodes = json::array();
  for (const route::SolvedNode& n : s.nodes)
    nodes.push_back({{"id", n.id},
                     {"at", V3(n.at)},
                     {"z", OptV3(n.z)},
                     {"clip", n.clip},
                     {"offset_mm", D(n.offsetMm)},
                     {"soft", n.soft},
                     {"turned_deg", D(n.turnedDeg)}});
  json bends = json::array();
  for (const route::Solved::Bend& b : s.bends)
    bends.push_back({D(b.angleDeg), D(b.straightBeforeMm), D(b.rollDeg)});
  json checks = json::array();
  for (const route::Check& c : s.checks)
    checks.push_back(
        {{"name", c.name},
         {"status", c.status},
         {"value", D(c.value)},
         {"limit", D(c.limit)},
         {"where", OptV3(c.where)},
         {"node", c.node},
         {"note", c.note},
         {"sample", c.sample},
         {"span", c.span ? json::array({c.span->first, c.span->second})
                         : json(nullptr)}});
  json segments = json::array();
  for (const route::Solved::Segment& g : s.segments)
    segments.push_back(
        {{"from", g.from},
         {"to", g.to},
         {"diameter_mm", D(g.diameterMm)},
         {"branch", g.branch},
         {"length_mm", D(g.lengthMm)},
         {"taut_mm", D(g.tautMm)},
         {"reach_mm", D(g.reachMm)},
         {"min_radius_mm", D(g.minRadiusMm)},
         {"tightest_at", OptV3(g.tightestAt)},
         {"span", g.span ? json::array({g.span->first, g.span->second})
                         : json(nullptr)}});
  json branches = json::array();
  for (const route::Solved::Branch& b : s.branches)
    branches.push_back({{"nodes", b.nodes},
                        {"hermite_points", pts(b.hermitePoints)},
                        {"hermite_tangents", pts(b.hermiteTangents)},
                        {"samples", pts(b.samples)},
                        {"sample_s", f64(b.sampleS)},
                        {"node_s", f64(b.nodeS)},
                        {"length_mm", D(b.lengthMm)},
                        {"diameter_mm", D(b.diameterMm)},
                        {"min_bend_radius_mm", D(b.minBendRadiusMm)},
                        {"min_radius_mm", D(b.minRadiusMm)},
                        {"mass_g", OptD(b.massG)},
                        {"wires", w.Index(Indices(b.wires))}});
  json wireRuns = json::array();
  for (const route::Solved::WireRun& r : s.wireRuns)
    wireRuns.push_back({{"path", r.path}, {"cut_length_mm", D(r.cutLengthMm)}});
  json steered = json::array();
  for (const route::Solved::Steered& st : s.steered)
    steered.push_back(
        {{"at", V3(st.at)}, {"from", V3(st.from)}, {"body", st.body}});
  std::vector<double> reads, frames;
  for (const route::Box& b : s.reads.boxes)
    for (const double v : {b.lo.x, b.lo.y, b.lo.z, b.hi.x, b.hi.y, b.hi.z})
      reads.push_back(v);
  for (const glm::dmat4& m : s.nodeFrames)
    for (int c = 0; c < 4; c++)
      for (int r = 0; r < 4; r++)
        frames.push_back(m[c][r]);
  json out{{"kind", "route-solution"},
           {"revision", route::kSolverRevision},
           {"key", inputhash::Hex(key)},
           {"field_key", inputhash::Hex(fieldKey)},
           {"nodes", std::move(nodes)},
           {"corners", pts(s.corners)},
           {"former_radius_mm", D(s.formerRadiusMm)},
           {"length_mm", D(s.lengthMm)},
           {"min_radius_mm", D(s.minRadiusMm)},
           {"taut_mm", D(s.tautMm)},
           {"reach_mm", D(s.reachMm)},
           {"bends", std::move(bends)},
           {"checks", std::move(checks)},
           {"section", RouteSectionToJson(s.section)},
           {"length_mode", s.lengthMode},
           {"segments", std::move(segments)},
           {"hermite_points", pts(s.hermitePoints)},
           {"hermite_tangents", pts(s.hermiteTangents)},
           {"samples", pts(s.samples)},
           {"sample_s", f64(s.sampleS)},
           {"node_s", f64(s.nodeS)},
           {"branches", std::move(branches)},
           {"wire_runs", std::move(wireRuns)},
           {"steered", std::move(steered)},
           {"reads", f64(reads)},
           {"node_frames", f64(frames)}};
  out[kResultData] = w.Take();
  out["bin_bytes"] = out[kResultData].get_binary().size();
  return out;
}

std::shared_ptr<const route::Solved>
RouteSolutionFromJson(const json& j, const std::string& what, uint64_t* key,
                      uint64_t* fieldKey) {
  if (j.value("kind", std::string()) != "route-solution")
    throw std::runtime_error(what + " is not a route solution");
  // Another solver's run is not this one's answer: read as none, so the
  // route builds (a stale solution is not an error).
  if (j.value("revision", 0) != route::kSolverRevision)
    return nullptr;
  if (!inputhash::FromHex(j.value("key", std::string()), *key) ||
      !inputhash::FromHex(j.value("field_key", std::string()), *fieldKey))
    throw std::runtime_error(what + " has no key");
  const ResultArrayReader bin(j, what);
  const auto pts = [&](const json& ref, const char* name) {
    return Unflat(bin.Reals(ref, name), name);
  };
  auto s = std::make_shared<route::Solved>();
  for (const json& n : j.at("nodes")) {
    route::SolvedNode sn;
    sn.id = n.at("id").get<uint64_t>();
    sn.at = V3From(n.at("at"), "at");
    sn.z = OptV3From(n, "z");
    sn.clip = n.at("clip").get<bool>();
    sn.offsetMm = DFrom(n.at("offset_mm"), "offset_mm");
    sn.soft = n.at("soft").get<bool>();
    sn.turnedDeg = DFrom(n.at("turned_deg"), "turned_deg");
    s->nodes.push_back(sn);
  }
  s->corners = pts(j.at("corners"), "corners");
  s->formerRadiusMm = DFrom(j.at("former_radius_mm"), "former_radius_mm");
  s->lengthMm = DFrom(j.at("length_mm"), "length_mm");
  s->minRadiusMm = DFrom(j.at("min_radius_mm"), "min_radius_mm");
  s->tautMm = DFrom(j.at("taut_mm"), "taut_mm");
  s->reachMm = DFrom(j.at("reach_mm"), "reach_mm");
  for (const json& b : j.at("bends")) {
    if (!b.is_array() || b.size() != 3)
      throw std::runtime_error(what + ": a bend is not three numbers");
    s->bends.push_back(
        {DFrom(b[0], "bends"), DFrom(b[1], "bends"), DFrom(b[2], "bends")});
  }
  const auto optSpanFrom =
      [&](const json& x) -> std::optional<std::pair<uint64_t, uint64_t>> {
    if (!x.contains("span") || x.at("span").is_null())
      return std::nullopt;
    const json& sp = x.at("span");
    if (!sp.is_array() || sp.size() != 2)
      throw std::runtime_error(what + ": `span` is two node ids");
    return std::pair<uint64_t, uint64_t>{sp[0].get<uint64_t>(),
                                         sp[1].get<uint64_t>()};
  };
  for (const json& c : j.at("checks")) {
    route::Check k;
    k.name = c.at("name").get<std::string>();
    k.status = c.at("status").get<std::string>();
    k.value = DFrom(c.at("value"), "value");
    k.limit = DFrom(c.at("limit"), "limit");
    k.where = OptV3From(c, "where");
    k.node = c.at("node").get<uint64_t>();
    k.note = c.at("note").get<std::string>();
    k.sample = c.at("sample").get<int>();
    k.span = optSpanFrom(c);
    s->checks.push_back(std::move(k));
  }
  s->section = RouteSectionFromJson(j.at("section"));
  s->lengthMode = j.at("length_mode").get<std::string>();
  for (const json& g : j.at("segments")) {
    route::Solved::Segment seg;
    seg.from = g.at("from").get<uint64_t>();
    seg.to = g.at("to").get<uint64_t>();
    seg.diameterMm = DFrom(g.at("diameter_mm"), "diameter_mm");
    seg.branch = g.at("branch").get<size_t>();
    seg.lengthMm = DFrom(g.at("length_mm"), "length_mm");
    seg.tautMm = DFrom(g.at("taut_mm"), "taut_mm");
    seg.reachMm = DFrom(g.at("reach_mm"), "reach_mm");
    seg.minRadiusMm = DFrom(g.at("min_radius_mm"), "min_radius_mm");
    seg.tightestAt = OptV3From(g, "tightest_at");
    seg.span = optSpanFrom(g);
    s->segments.push_back(seg);
  }
  s->hermitePoints = pts(j.at("hermite_points"), "hermite_points");
  s->hermiteTangents = pts(j.at("hermite_tangents"), "hermite_tangents");
  s->samples = pts(j.at("samples"), "samples");
  s->sampleS = bin.Reals(j.at("sample_s"), "sample_s");
  s->nodeS = bin.Reals(j.at("node_s"), "node_s");
  for (const json& b : j.at("branches")) {
    route::Solved::Branch br;
    br.nodes = Ids(b.at("nodes"));
    br.hermitePoints = pts(b.at("hermite_points"), "hermite_points");
    br.hermiteTangents = pts(b.at("hermite_tangents"), "hermite_tangents");
    br.samples = pts(b.at("samples"), "samples");
    br.sampleS = bin.Reals(b.at("sample_s"), "sample_s");
    br.nodeS = bin.Reals(b.at("node_s"), "node_s");
    br.lengthMm = DFrom(b.at("length_mm"), "length_mm");
    br.diameterMm = DFrom(b.at("diameter_mm"), "diameter_mm");
    br.minBendRadiusMm =
        DFrom(b.at("min_bend_radius_mm"), "min_bend_radius_mm");
    br.minRadiusMm = DFrom(b.at("min_radius_mm"), "min_radius_mm");
    br.massG = OptDFrom(b, "mass_g");
    for (const int i : bin.Indices(b.at("wires"), "wires")) {
      if (i < 0 || static_cast<size_t>(i) >= s->section.wires.size())
        throw std::runtime_error(what + ": a branch names no wire " +
                                 std::to_string(i));
      br.wires.push_back(static_cast<size_t>(i));
    }
    s->branches.push_back(std::move(br));
  }
  for (const json& r : j.at("wire_runs"))
    s->wireRuns.push_back(
        {Ids(r.at("path")), DFrom(r.at("cut_length_mm"), "cut_length_mm")});
  for (const json& st : j.at("steered"))
    s->steered.push_back({V3From(st.at("at"), "at"),
                          V3From(st.at("from"), "from"),
                          st.at("body").get<std::string>()});
  const std::vector<double> reads = bin.Reals(j.at("reads"), "reads");
  if (reads.size() % 6 != 0)
    throw std::runtime_error(what + ": `reads` is not six numbers a box");
  for (size_t i = 0; i < reads.size(); i += 6) {
    route::Box b;
    b.lo = {reads[i], reads[i + 1], reads[i + 2]};
    b.hi = {reads[i + 3], reads[i + 4], reads[i + 5]};
    s->reads.boxes.push_back(b);
  }
  const std::vector<double> frames =
      bin.Reals(j.at("node_frames"), "node_frames");
  if (frames.size() % 16 != 0)
    throw std::runtime_error(what +
                             ": `node_frames` is not sixteen numbers a frame");
  for (size_t i = 0; i < frames.size(); i += 16) {
    glm::dmat4 m(1.0);
    for (int c = 0; c < 4; c++)
      for (int r = 0; r < 4; r++)
        m[c][r] = frames[i + 4 * c + r];
    s->nodeFrames.push_back(m);
  }
  return s;
}
