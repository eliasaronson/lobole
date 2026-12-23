// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// A routing problem as a folder (docs/assemblies/routing.md
// #a-problem-as-a-file): `problem.json`, and `problem.bin` holding its bulk
// arrays. Every number is written exactly, as a route's saved solution is
// (SerializeRouteSolutions.cpp), so the problem read back solves to the
// bits it solved to when it was written. Not a project: nothing in one
// names it, and a file of another format is refused, not migrated.

#include "core/MeshCollide.h"
#include "core/RouteProblem.h"
#include "core/io/Serialization.h"
#include "core/io/SerializationInternal.h"

#include <cstring>
#include <filesystem>
#include <fstream>
#include <map>
#include <set>
#include <stdexcept>
#include <tuple>

using json = nlohmann::json;
namespace fs = std::filesystem;

namespace {

constexpr int kProblemFormat = 1;
constexpr const char* kKind = "route-problem";

json V3(const glm::dvec3& v) { return json::array({v.x, v.y, v.z}); }
glm::dvec3 V3From(const json& j) {
  if (!j.is_array() || j.size() != 3)
    throw std::runtime_error("a point is not three numbers");
  return {j[0].get<double>(), j[1].get<double>(), j[2].get<double>()};
}

json M4(const glm::dmat4& m) {
  json out = json::array();
  for (int c = 0; c < 4; c++)
    for (int r = 0; r < 4; r++)
      out.push_back(m[c][r]);
  return out;
}
glm::dmat4 M4From(const json& j) {
  if (!j.is_array() || j.size() != 16)
    throw std::runtime_error("a placement is not sixteen numbers");
  glm::dmat4 m(1.0);
  for (int c = 0; c < 4; c++)
    for (int r = 0; r < 4; r++)
      m[c][r] = j[static_cast<size_t>(4 * c + r)].get<double>();
  return m;
}

json BoxTo(const route::Box& b) {
  return json::array({b.lo.x, b.lo.y, b.lo.z, b.hi.x, b.hi.y, b.hi.z});
}
route::Box BoxFrom(const json& j) {
  if (!j.is_array() || j.size() != 6)
    throw std::runtime_error("a box is not six numbers");
  route::Box b;
  b.lo = {j[0].get<double>(), j[1].get<double>(), j[2].get<double>()};
  b.hi = {j[3].get<double>(), j[4].get<double>(), j[5].get<double>()};
  return b;
}

json NodeTo(const route::ResolvedNode& n, const route::NodeHold& h) {
  json j{{"id", n.id},
         {"label", n.label},
         {"stop", n.stop},
         {"at", V3(n.at)},
         {"z", V3(n.z)},
         {"radius_mm", n.radiusMm},
         {"frame", M4(n.frame)},
         {"swivel_deg", n.swivelDeg},
         {"on",
          {{"occurrence", h.occurrence},
           {"inner_path", h.innerPath},
           {"world", M4(h.world)},
           {"mirrored", h.mirrored}}}};
  if (n.boreMm)
    j["bore_mm"] = *n.boreMm;
  if (n.stubMm)
    j["stub_mm"] = *n.stubMm;
  if (n.internalMm)
    j["internal_mm"] = *n.internalMm;
  if (n.hasSwivelAxis)
    j["swivel_axis"] = V3(n.swivelAxis);
  return j;
}

void NodeFrom(const json& j, route::ResolvedNode& n, route::NodeHold& h) {
  n.id = j.at("id").get<uint64_t>();
  n.label = j.at("label").get<std::string>();
  n.stop = j.at("stop").get<bool>();
  n.at = V3From(j.at("at"));
  n.z = V3From(j.at("z"));
  n.radiusMm = j.at("radius_mm").get<double>();
  n.frame = M4From(j.at("frame"));
  n.swivelDeg = j.at("swivel_deg").get<double>();
  const auto opt = [&](const char* key, std::optional<double>& v) {
    if (j.contains(key))
      v = j.at(key).get<double>();
  };
  opt("bore_mm", n.boreMm);
  opt("stub_mm", n.stubMm);
  opt("internal_mm", n.internalMm);
  if (j.contains("swivel_axis")) {
    n.swivelAxis = V3From(j.at("swivel_axis"));
    n.hasSwivelAxis = true;
  }
  const json& on = j.at("on");
  h.occurrence = on.at("occurrence").get<uint64_t>();
  h.innerPath = on.at("inner_path").get<std::vector<uint64_t>>();
  h.world = M4From(on.at("world"));
  h.mirrored = on.at("mirrored").get<bool>();
}

// A mesh with its equal corners once each.
json MeshTo(const collide::Mesh& m, ResultArrayWriter& w) {
  const collide::Mesh::Raw raw = m.ToRaw();
  std::map<std::tuple<double, double, double>, int> at;
  std::vector<double> points;
  std::vector<int> corners;
  bool floats = true;
  for (const glm::dvec3& c : raw.corners) {
    const auto [it, fresh] =
        at.try_emplace({c.x, c.y, c.z}, static_cast<int>(at.size()));
    if (fresh)
      for (int k = 0; k < 3; k++) {
        // -0 and 0 are one key here: written as 0, which no query tells apart
        const double v = c[k] + 0.0;
        points.push_back(v);
        floats = floats && static_cast<double>(static_cast<float>(v)) == v;
      }
    corners.push_back(it->second);
  }
  return {
      {"points", floats ? w.F32(points) : w.F64(points)},
      {"corners", w.Index(corners)},
      {"faces", w.Index({raw.faces.begin(), raw.faces.end()})},
      {"inner", w.Index({raw.inner.begin(), raw.inner.end()})},
      {"plane_faces", w.Index({raw.planeFaces.begin(), raw.planeFaces.end()})},
      {"deflection_mm", raw.deflection},
      {"open", raw.open}};
}

std::shared_ptr<const collide::Mesh> MeshFrom(const json& j,
                                              const ResultArrayReader& bin) {
  const std::vector<glm::dvec3> points = bin.Vec3s(j.at("points"), "points");
  const std::vector<int> corners = bin.Indices(j.at("corners"), "corners");
  const std::vector<int> faces = bin.Indices(j.at("faces"), "faces");
  const std::vector<int> inner = bin.Indices(j.at("inner"), "inner");
  const std::vector<int> planes =
      bin.Indices(j.at("plane_faces"), "plane_faces");
  if (corners.size() != 3 * faces.size() || inner.size() != faces.size())
    throw std::runtime_error("a mesh's corners, faces and inner edges differ "
                             "in number");
  collide::Mesh::Raw raw;
  raw.corners.reserve(corners.size());
  for (const int c : corners) {
    if (c < 0 || static_cast<size_t>(c) >= points.size())
      throw std::runtime_error("a mesh names no point " + std::to_string(c));
    raw.corners.push_back(points[static_cast<size_t>(c)]);
  }
  for (const int f : faces) {
    if (f < 0)
      throw std::runtime_error("a triangle is on face " + std::to_string(f));
    raw.faces.push_back(static_cast<uint32_t>(f));
  }
  for (const int k : inner)
    raw.inner.push_back(static_cast<uint8_t>(k & 7));
  for (const int k : planes)
    raw.planeFaces.push_back(k != 0 ? 1 : 0);
  raw.deflection = j.at("deflection_mm").get<double>();
  raw.open = j.at("open").get<bool>();
  return collide::Mesh::FromRaw(raw);
}

// The other route's run as an obstacle reads it: MakeTube's and
// SharedStretches' fields.
json RunTo(const route::Solved& s, ResultArrayWriter& w) {
  json nodes = json::array(), branches = json::array();
  for (const route::SolvedNode& n : s.nodes) {
    json j{{"id", n.id}, {"at", V3(n.at)}};
    if (n.z)
      j["z"] = V3(*n.z);
    nodes.push_back(std::move(j));
  }
  for (const route::Solved::Branch& b : s.branches) {
    std::vector<double> flat;
    for (const glm::dvec3& p : b.samples)
      flat.insert(flat.end(), {p.x, p.y, p.z});
    branches.push_back({{"nodes", b.nodes},
                        {"samples", w.F64(flat)},
                        {"sample_s", w.F64(b.sampleS)},
                        {"node_s", w.F64(b.nodeS)},
                        {"length_mm", b.lengthMm},
                        {"diameter_mm", b.diameterMm},
                        {"min_radius_mm", b.minRadiusMm}});
  }
  return {{"nodes", std::move(nodes)}, {"branches", std::move(branches)}};
}

std::shared_ptr<const route::Solved> RunFrom(const json& j,
                                             const ResultArrayReader& bin) {
  auto s = std::make_shared<route::Solved>();
  for (const json& n : j.at("nodes")) {
    route::SolvedNode sn;
    sn.id = n.at("id").get<uint64_t>();
    sn.at = V3From(n.at("at"));
    if (n.contains("z"))
      sn.z = V3From(n.at("z"));
    s->nodes.push_back(sn);
  }
  for (const json& b : j.at("branches")) {
    route::Solved::Branch br;
    br.nodes = b.at("nodes").get<std::vector<uint64_t>>();
    br.samples = bin.Vec3s(b.at("samples"), "samples");
    br.sampleS = bin.Reals(b.at("sample_s"), "sample_s");
    br.nodeS = bin.Reals(b.at("node_s"), "node_s");
    if (br.sampleS.size() != br.samples.size())
      throw std::runtime_error("a run's samples and their lengths differ in "
                               "number");
    br.lengthMm = b.at("length_mm").get<double>();
    br.diameterMm = b.at("diameter_mm").get<double>();
    br.minRadiusMm = b.at("min_radius_mm").get<double>();
    s->branches.push_back(std::move(br));
  }
  return s;
}

} // namespace

namespace DocumentIO {

bool WriteRouteProblem(const route::Problem& p, const std::string& folder,
                       std::string* error) {
  try {
    const fs::path dir = folder;
    std::error_code ec;
    if (fs::exists(dir, ec)) {
      if (!fs::is_directory(dir, ec))
        throw std::runtime_error("it is a file, not a folder");
      for (const auto& e : fs::directory_iterator(dir)) {
        const std::string name = e.path().filename().string();
        if (name != "problem.json" && name != "problem.bin")
          throw std::runtime_error(
              "the folder holds '" + name +
              "', which is not a routing problem's: name a new folder");
      }
    }
    fs::create_directories(dir);
    ResultArrayWriter w;
    json routes = json::array(), bodies = json::array(), others = json::array(),
         meshes = json::array(), region = json::array();
    for (const route::ProblemRoute& r : p.routes) {
      json nodes = json::array();
      for (size_t i = 0; i < r.res.nodes.size(); i++)
        nodes.push_back(NodeTo(r.res.nodes[i], r.holds.at(i)));
      routes.push_back({{"route", RouteToJson(r.route)},
                        {"section", RouteSectionToJson(r.section)},
                        {"nodes", std::move(nodes)}});
    }
    // one mesh for every body that shares it
    std::map<const collide::Mesh*, size_t> meshAt;
    for (const route::FieldLeaf& l : p.bodies) {
      json b{{"path", l.path},        {"root", l.root},
             {"inner_path", l.inner}, {"body", l.body},
             {"name", l.bodyName},    {"world", M4(l.world)},
             {"box", BoxTo(l.box)}};
      if (!l.passedBy.empty())
        b["passed_by"] = l.passedBy;
      if (!l.fitFor.empty())
        b["fit_for"] = l.fitFor;
      if (l.mesh) {
        const auto [it, fresh] =
            meshAt.try_emplace(l.mesh.get(), meshes.size());
        if (fresh)
          meshes.push_back(MeshTo(*l.mesh, w));
        b["mesh"] = it->second;
      }
      bodies.push_back(std::move(b));
    }
    for (const route::Problem::Other& o : p.others)
      others.push_back(
          {{"route", RouteToJson(o.route)}, {"run", RunTo(*o.run, w)}});
    for (const route::Box& b : p.region.boxes)
      region.push_back(BoxTo(b));
    json j{{"kind", kKind},
           {"format", kProblemFormat},
           {"routes", std::move(routes)},
           {"region", std::move(region)},
           {"bodies", std::move(bodies)},
           {"meshes", std::move(meshes)},
           {"others", std::move(others)}};
    const json data = w.Take();
    const auto& bytes = data.get_binary();
    j["bin_bytes"] = bytes.size();
    std::ofstream bin(dir / "problem.bin", std::ios::binary);
    bin.write(reinterpret_cast<const char*>(bytes.data()),
              static_cast<std::streamsize>(bytes.size()));
    bin.close();
    if (!bin)
      throw std::runtime_error("problem.bin could not be written");
    std::string why;
    if (!WriteTextAtomic(dir / "problem.json", j.dump(1) + "\n", &why))
      throw std::runtime_error(why);
    return true;
  } catch (const std::exception& e) {
    if (error)
      *error = "'" + folder + "': " + e.what();
    return false;
  }
}

bool ReadRouteProblem(const std::string& folder, route::Problem& out,
                      std::string* error) {
  try {
    const fs::path dir = folder;
    std::ifstream in(dir / "problem.json");
    if (!in)
      throw std::runtime_error("it holds no problem.json: a routing problem "
                               "is the folder export_route_problem writes");
    json j = json::parse(in);
    if (!j.is_object() || j.value("kind", std::string()) != kKind)
      throw std::runtime_error("problem.json is not a routing problem");
    if (j.value("format", 0) != kProblemFormat)
      throw std::runtime_error("problem.json is of format " +
                               j.value("format", json(nullptr)).dump() +
                               "; this build reads format " +
                               std::to_string(kProblemFormat) +
                               ": export it again");
    std::ifstream bin(dir / "problem.bin", std::ios::binary);
    std::vector<unsigned char> bytes((std::istreambuf_iterator<char>(bin)),
                                     std::istreambuf_iterator<char>());
    if (bytes.size() != j.at("bin_bytes").get<size_t>())
      throw std::runtime_error(
          "problem.bin is " + std::to_string(bytes.size()) +
          " bytes (expected " + j.at("bin_bytes").dump() + ")");
    j[kResultData] = json::binary(std::move(bytes));
    const ResultArrayReader arrays(j, "the routing problem");
    route::Problem p;
    std::set<uint64_t> ids;
    for (const json& rj : j.at("routes")) {
      route::ProblemRoute r;
      r.route = RouteFromJson(rj.at("route"));
      r.section = RouteSectionFromJson(rj.at("section"));
      for (const json& n : rj.at("nodes"))
        NodeFrom(n, r.res.nodes.emplace_back(), r.holds.emplace_back());
      if (r.res.nodes.size() != r.route.nodes.size())
        throw std::runtime_error(
            "route '" + r.route.name + "' has " +
            std::to_string(r.route.nodes.size()) + " nodes and " +
            std::to_string(r.res.nodes.size()) + " resolved");
      for (size_t i = 0; i < r.res.nodes.size(); i++)
        if (r.res.nodes[i].id != r.route.nodes[i].id)
          throw std::runtime_error("route '" + r.route.name + "' node " +
                                   std::to_string(r.route.nodes[i].id) +
                                   " is resolved as node " +
                                   std::to_string(r.res.nodes[i].id));
      if (!ids.insert(r.route.id).second)
        throw std::runtime_error("route " + std::to_string(r.route.id) +
                                 " is in it twice");
      p.routes.push_back(std::move(r));
    }
    if (p.routes.empty())
      throw std::runtime_error("it holds no route");
    for (const json& b : j.at("region"))
      p.region.boxes.push_back(BoxFrom(b));
    std::vector<std::shared_ptr<const collide::Mesh>> meshes;
    for (const json& m : j.at("meshes"))
      meshes.push_back(MeshFrom(m, arrays));
    for (const json& b : j.at("bodies")) {
      route::FieldLeaf l;
      l.path = b.at("path").get<std::string>();
      l.root = b.at("root").get<uint64_t>();
      l.inner = b.at("inner_path").get<std::vector<uint64_t>>();
      l.body = b.at("body").get<size_t>();
      l.bodyName = b.at("name").get<std::string>();
      l.world = M4From(b.at("world"));
      l.inverse = glm::inverse(l.world);
      l.box = BoxFrom(b.at("box"));
      if (b.contains("passed_by"))
        l.passedBy = b.at("passed_by").get<std::vector<uint64_t>>();
      if (b.contains("fit_for"))
        l.fitFor = b.at("fit_for").get<std::vector<uint64_t>>();
      if (b.contains("mesh"))
        l.mesh = meshes.at(b.at("mesh").get<size_t>());
      p.bodies.push_back(std::move(l));
    }
    for (const json& o : j.at("others")) {
      route::Problem::Other other{RouteFromJson(o.at("route")),
                                  RunFrom(o.at("run"), arrays)};
      if (!ids.insert(other.route.id).second)
        throw std::runtime_error("route " + std::to_string(other.route.id) +
                                 " is in it twice");
      p.others.push_back(std::move(other));
    }
    out = std::move(p);
    return true;
  } catch (const std::exception& e) {
    if (error)
      *error = "'" + folder + "': " + e.what();
    return false;
  }
}

} // namespace DocumentIO
