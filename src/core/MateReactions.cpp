// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/MateReactions.h"

#include "core/Attachment.h"
#include "core/Spring.h"

#include "core/ContactFollower.h"

#include "core/Angles.h"
#include "core/Conventions.h"
#include "core/Handedness.h"
#include "core/io/Serialization.h"

#include <nlohmann/json.hpp>

#ifdef HAVE_EIGEN
#include <Eigen/Dense>
#endif

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>
#include <numeric>
#include <set>
#include <stdexcept>
#include <unordered_map>

using nlohmann::json;

namespace reactions {

namespace {

[[noreturn]] void Refuse(const std::string& what) {
  throw std::runtime_error(what);
}

std::string Num(double v) {
  char buf[64];
  std::snprintf(buf, sizeof buf, "%.6g", v);
  return buf;
}

glm::dvec3 Vec3(const json& j, const std::string& what) {
  if (!j.is_array() || j.size() != 3 || !j[0].is_number() ||
      !j[1].is_number() || !j[2].is_number())
    Refuse(what + " is [x, y, z], three numbers; got " + j.dump());
  const glm::dvec3 v(j[0].get<double>(), j[1].get<double>(),
                     j[2].get<double>());
  if (!std::isfinite(v.x) || !std::isfinite(v.y) || !std::isfinite(v.z))
    Refuse(what + " must be finite; got " + j.dump());
  return v;
}

json Arr(const glm::dvec3& v) { return json::array({v.x, v.y, v.z}); }

void OnlyKeys(const json& j, std::initializer_list<const char*> keys,
              const std::string& what) {
  for (const auto& [k, v] : j.items()) {
    bool ok = false;
    for (const char* key : keys)
      ok = ok || k == key;
    if (!ok) {
      std::string list;
      for (const char* key : keys)
        list += (list.empty() ? "" : ", ") + std::string(key);
      Refuse(what + ": unknown key '" + k + "'; accepted: " + list);
    }
  }
}

const char* TypeWord(MateType t) {
  switch (t) {
  case MateType::Fastened:
    return "fastened";
  case MateType::Revolute:
    return "revolute";
  case MateType::Slider:
    return "slider";
  case MateType::Cylindrical:
    return "cylindrical";
  case MateType::Planar:
    return "planar";
  case MateType::Ball:
    return "ball";
  }
  return "fastened";
}

} // namespace

// ---- the request ------------------------------------------------------------

bool LoadSpec::operator==(const LoadSpec& o) const {
  const auto anchorJson = [](const std::optional<Connector>& c) {
    return c ? DocumentIO::ConnectorJson(*c) : json();
  };
  return name == o.name && occurrence == o.occurrence && pointMm == o.pointMm &&
         forceN == o.forceN && momentNmm == o.momentNmm && inPart == o.inPart &&
         anchorJson(anchor) == anchorJson(o.anchor);
}

Request ParseRequest(const json& j) {
  Request r;
  if (j.contains("loads")) {
    const json& ls = j.at("loads");
    if (!ls.is_array())
      Refuse("loads is a list of {occurrence, point_mm | anchor, force_n?, "
             "moment_n_mm?, frame?, name?}; got " +
             ls.dump());
    for (size_t i = 0; i < ls.size(); i++) {
      const json& l = ls[i];
      const std::string what = "loads[" + std::to_string(i) + "]";
      if (!l.is_object())
        Refuse(what +
               " is {occurrence, point_mm | anchor, force_n?, "
               "moment_n_mm?, frame?, name?}; got " +
               l.dump());
      OnlyKeys(l,
               {"occurrence", "point_mm", "anchor", "force_n", "moment_n_mm",
                "frame", "name"},
               what);
      LoadSpec s;
      if (!l.contains("occurrence") || !l.at("occurrence").is_number_unsigned())
        Refuse(what + " names its `occurrence` (a top-level occurrence id)");
      s.occurrence = l.at("occurrence").get<uint64_t>();
      if (l.contains("point_mm") == l.contains("anchor"))
        Refuse(what + " is at `point_mm` [x, y, z] (the part's coordinates, "
                      "mm) or at `anchor` (a mate anchor's origin: {frame: "
                      "id} | {origin: true} | {face: {feature_id, element}, "
                      "snap_edge?, snap_edge2?}), exactly one");
      if (l.contains("point_mm"))
        s.pointMm = Vec3(l.at("point_mm"), what + ".point_mm");
      else {
        try {
          s.anchor = DocumentIO::ParseConnector(
              {{"occurrence", s.occurrence}, {"anchor", l.at("anchor")}});
        } catch (const std::exception& e) {
          Refuse(what +
                 ".anchor is a mate anchor ({frame: id} | {origin: "
                 "true} | {face: {feature_id, element}, snap_edge?, "
                 "snap_edge2?}): " +
                 e.what());
        }
      }
      if (!l.contains("force_n") && !l.contains("moment_n_mm"))
        Refuse(what + " carries `force_n` [x, y, z] (N), `moment_n_mm` "
                      "[x, y, z] (N*mm), or both");
      if (l.contains("force_n"))
        s.forceN = Vec3(l.at("force_n"), what + ".force_n");
      if (l.contains("moment_n_mm"))
        s.momentNmm = Vec3(l.at("moment_n_mm"), what + ".moment_n_mm");
      if (l.contains("frame")) {
        const json& f = l.at("frame");
        if (!f.is_string() || (f.get<std::string>() != "assembly" &&
                               f.get<std::string>() != "part"))
          Refuse(what +
                 ".frame is 'assembly' (the vectors in the assembly's "
                 "frame) or 'part' (in the part's, turning with it); "
                 "got " +
                 f.dump());
        s.inPart = f.get<std::string>() == "part";
      }
      if (l.contains("name")) {
        if (!l.at("name").is_string())
          Refuse(what + ".name is a string; got " + l.at("name").dump());
        s.name = l.at("name").get<std::string>();
      }
      r.loads.push_back(std::move(s));
    }
  }
  if (j.contains("gravity")) {
    if (!j.at("gravity").is_boolean())
      Refuse("gravity is true or false (each moving part's weight, 9.81 m/s^2 "
             "down -Z); got " +
             j.at("gravity").dump());
    r.gravity = j.at("gravity").get<bool>();
  }
  if (j.contains("acceleration_g"))
    r.accelerationG = Vec3(j.at("acceleration_g"), "acceleration_g");
  if (j.contains("hold")) {
    const json& hs = j.at("hold");
    if (!hs.is_array())
      Refuse("hold is a list of {mate}: the mates whose free DOF the case "
             "holds; got " +
             hs.dump());
    for (size_t i = 0; i < hs.size(); i++) {
      const json& h = hs[i];
      const std::string what = "hold[" + std::to_string(i) + "]";
      if (!h.is_object())
        Refuse(what + " is {mate}; got " + h.dump());
      OnlyKeys(h, {"mate"}, what);
      if (!h.contains("mate") || !h.at("mate").is_number_unsigned())
        Refuse(what + " names its `mate` (a mate id)");
      r.hold.push_back({h.at("mate").get<uint64_t>()});
    }
  }
  if (j.contains("speed_rpm") && j.contains("speed_mm_s"))
    Refuse("a case has one driver speed: speed_rpm (a rotation study's "
           "driver) or speed_mm_s (an offset study's), not both");
  for (const char* key : {"speed_rpm", "speed_mm_s"}) {
    if (!j.contains(key))
      continue;
    const json& v = j.at(key);
    if (!v.is_number() || !std::isfinite(v.get<double>()) ||
        v.get<double>() <= 0.0)
      Refuse(
          std::string(key) + " is the motion study driver's steady " +
          (std::string(key) == "speed_rpm" ? "speed in rpm" : "speed in mm/s") +
          ", a number above 0; got " + v.dump());
    (std::string(key) == "speed_rpm" ? r.speedRpm : r.speedMmS) =
        v.get<double>();
  }
  return r;
}

const char* QuantityName(Quantity q) {
  switch (q) {
  case Quantity::Force:
    return "force";
  case Quantity::Shear:
    return "shear";
  case Quantity::Axial:
    return "axial";
  case Quantity::Moment:
    return "moment";
  case Quantity::Bending:
    return "bending";
  case Quantity::Torque:
    return "torque";
  case Quantity::Hold:
    return "hold";
  }
  return "force";
}

Quantity ParseQuantity(const std::string& word) {
  for (const Quantity q :
       {Quantity::Force, Quantity::Shear, Quantity::Axial, Quantity::Moment,
        Quantity::Bending, Quantity::Torque, Quantity::Hold})
    if (word == QuantityName(q))
      return q;
  Refuse("unknown quantity '" + word +
         "' (accepted: force, shear, axial, moment, bending, torque, hold)");
}

bool QuantityIsMoment(Quantity q) {
  return q == Quantity::Moment || q == Quantity::Bending ||
         q == Quantity::Torque;
}

void CheckSpeed(const Request& r, const AssemblyDocument& asmDoc,
                const MotionStudy* study) {
  if (!r.speedRpm && !r.speedMmS)
    return;
  const char* key = r.speedRpm ? "speed_rpm" : "speed_mm_s";
  if (study == nullptr)
    Refuse(std::string(key) +
           " is a motion study driver's speed: the inertia it puts on the "
           "parts is read from the study's samples, so it stands at a "
           "motion study (where the assembly stands nothing moves)");
  const bool turns = study->driverDof == MateDof::Rotation;
  // The inertia does work on the driver: what holds it is what drives the
  // mechanism at that speed.
  const bool held =
      study->driverPath.empty() &&
      std::any_of(r.hold.begin(), r.hold.end(), [&](const HoldSpec& h) {
        return h.mate == study->driverMate;
      });
  if (!held)
    Refuse("at a driver speed the parts' inertia does work on the driver, "
           "mate " +
           (asmDoc.FindMateById(study->driverMate) != nullptr
                ? "'" + asmDoc.FindMateById(study->driverMate)->name + "' "
                : std::string()) +
           "(id " + std::to_string(study->driverMate) + ") of motion study '" +
           study->name +
           "': hold it (hold: [{mate: " + std::to_string(study->driverMate) +
           "}]), and its `held` is the torque or force that drives the "
           "mechanism at that speed");
  if (turns && r.speedMmS)
    Refuse("motion study '" + study->name +
           "' turns its driver: its speed is speed_rpm, not speed_mm_s");
  if (!turns && r.speedRpm)
    Refuse("motion study '" + study->name +
           "' slides its driver: its speed is speed_mm_s, not speed_rpm");
}

json RequestJson(const Request& r) {
  json j = json::object();
  if (!r.loads.empty()) {
    json ls = json::array();
    for (const LoadSpec& s : r.loads) {
      json l = {{"occurrence", s.occurrence}};
      if (s.pointMm)
        l["point_mm"] = Arr(*s.pointMm);
      else if (s.anchor)
        l["anchor"] = DocumentIO::ConnectorJson(*s.anchor).at("anchor");
      if (s.forceN != glm::dvec3(0.0) || s.momentNmm == glm::dvec3(0.0))
        l["force_n"] = Arr(s.forceN);
      if (s.momentNmm != glm::dvec3(0.0))
        l["moment_n_mm"] = Arr(s.momentNmm);
      if (s.inPart)
        l["frame"] = "part";
      if (!s.name.empty())
        l["name"] = s.name;
      ls.push_back(std::move(l));
    }
    j["loads"] = std::move(ls);
  }
  if (r.gravity)
    j["gravity"] = true;
  if (r.accelerationG != glm::dvec3(0.0))
    j["acceleration_g"] = Arr(r.accelerationG);
  if (!r.hold.empty()) {
    json hs = json::array();
    for (const HoldSpec& h : r.hold)
      hs.push_back({{"mate", h.mate}});
    j["hold"] = std::move(hs);
  }
  if (r.speedRpm)
    j["speed_rpm"] = *r.speedRpm;
  if (r.speedMmS)
    j["speed_mm_s"] = *r.speedMmS;
  return j;
}

// ---- the problem ------------------------------------------------------------

Components Carried(MateType type) {
  switch (type) {
  case MateType::Fastened:
    return {true, true, true, true, true, true};
  case MateType::Revolute:
    return {true, true, true, true, true, false};
  case MateType::Slider:
    return {true, true, false, true, true, true};
  case MateType::Cylindrical:
    return {true, true, false, true, true, false};
  case MateType::Planar:
    return {false, false, true, true, true, false};
  case MateType::Ball:
    return {true, true, true, false, false, false};
  }
  return {true, true, true, true, true, true};
}

Components Free(MateType type) {
  Components c = Carried(type);
  for (bool& b : c)
    b = !b;
  return c;
}

int ComponentOf(MateDof dof) { return dof == MateDof::Rotation ? 5 : 2; }

#ifdef HAVE_EIGEN
namespace {

// One column of the equilibrium matrix, or the loads' right-hand side: a
// wrench put on bodies. Rows are 6 per moving body: the force (N), then the
// moment about `centre` divided by `scale` (N), so every row is in newtons
// and the matrix is conditioned at the assembly's size.
struct Frame {
  glm::dvec3 centre{0.0};
  double scale = 1.0;
};

void AddWrench(Eigen::Ref<Eigen::VectorXd> col, int body, double sign,
               const glm::dvec3& force, const glm::dvec3& moment,
               const glm::dvec3& point, const Frame& fr) {
  if (body < 0)
    return;
  const glm::dvec3 m = moment + glm::cross(point - fr.centre, force);
  for (int k = 0; k < 3; k++) {
    col(6 * body + k) += sign * force[k];
    col(6 * body + 3 + k) += sign * m[k] / fr.scale;
  }
}

// A wrench component of a joint as a column: one unit of it (N, or N*mm
// for a moment), on b and against a.
void AddComponent(Eigen::Ref<Eigen::VectorXd> col, const Joint& j, int k,
                  int bodyA, int bodyB, double amount, const Frame& fr) {
  const glm::dvec3 axis = j.axes[k % 3];
  const glm::dvec3 f = k < 3 ? axis * amount : glm::dvec3(0.0);
  const glm::dvec3 m = k < 3 ? glm::dvec3(0.0) : axis * amount;
  AddWrench(col, bodyB, 1.0, f, m, j.pointMm, fr);
  AddWrench(col, bodyA, -1.0, f, m, j.pointMm, fr);
}

struct Unknown {
  enum Kind { Component, Relation } kind = Component;
  size_t index = 0; // joint or coupling
  int component = 0;
  double unit = 1.0; // physical amount per unit of the unknown
};

struct DisjointSet {
  std::vector<int> parent;
  explicit DisjointSet(size_t n) : parent(n) {
    std::iota(parent.begin(), parent.end(), 0);
  }
  int Find(int x) {
    while (parent[x] != x)
      x = parent[x] = parent[parent[x]];
    return x;
  }
  void Join(int a, int b) { parent[Find(a)] = Find(b); }
};

// One closed part of the graph of bodies and mates, solved on its own.
struct Block {
  int root = -1;           // the body it hangs from; -1: the ground, or nothing
  std::vector<int> bodies; // the root left out
  std::vector<size_t> joints, couplings;
};

struct GraphEdge {
  int a = 0, b = 0;
  int joint = -1; // -1: only says its two ends belong to one block
};

// The biconnected parts of the graph `edges` draw over `nodes` nodes that
// reach `start`, each after every part that hangs from it. A part meets the
// rest of the graph on its way to `start` in one node, its root; the edges
// of block i are the ones with blockOf[edge] == i.
std::vector<Block> BlocksFrom(int start, int nodes,
                              const std::vector<GraphEdge>& edges,
                              std::vector<int>& blockOf) {
  std::vector<std::vector<int>> at(nodes);
  for (size_t e = 0; e < edges.size(); e++) {
    at[edges[e].a].push_back(static_cast<int>(e));
    at[edges[e].b].push_back(static_cast<int>(e));
  }
  std::vector<Block> out;
  blockOf.assign(edges.size(), -1);
  std::vector<int> seen(nodes, 0), low(nodes, 0), open;
  struct Visit {
    int node, by; // the edge it was reached by
    size_t next = 0;
  };
  // Tarjan's walk, its stack ours: a chain of mates is as deep as it is long.
  std::vector<Visit> walk{{start, -1}};
  int clock = 0;
  seen[start] = low[start] = ++clock;
  while (!walk.empty()) {
    Visit& v = walk.back();
    if (v.next < at[v.node].size()) {
      const int e = at[v.node][v.next++];
      if (e == v.by)
        continue;
      const int w = edges[e].a == v.node ? edges[e].b : edges[e].a;
      if (seen[w] == 0) {
        open.push_back(e);
        seen[w] = low[w] = ++clock;
        walk.push_back({w, e});
      } else if (seen[w] < seen[v.node]) {
        open.push_back(e);
        low[v.node] = std::min(low[v.node], seen[w]);
      }
      continue;
    }
    const Visit done = v;
    walk.pop_back();
    if (walk.empty())
      break;
    const int up = walk.back().node;
    low[up] = std::min(low[up], low[done.node]);
    if (low[done.node] < seen[up])
      continue;
    Block b;
    b.root = up;
    std::set<int> in;
    for (int e = -1; e != done.by;) {
      e = open.back();
      open.pop_back();
      blockOf[e] = static_cast<int>(out.size());
      in.insert({edges[e].a, edges[e].b});
    }
    in.erase(up);
    b.bodies.assign(in.begin(), in.end());
    out.push_back(std::move(b));
  }
  return out;
}

} // namespace

Solution Solve(const Problem& problem) {
  Solution out;
  out.joints.resize(problem.joints.size());
  // What each torsion spring passes across its mate, about the axis.
  for (const SpringLoad& sl : problem.springs)
    if (sl.torsion && sl.joint >= 0 &&
        static_cast<size_t>(sl.joint) < out.joints.size())
      out.joints[static_cast<size_t>(sl.joint)].springMomentNmm.z +=
          sl.momentNmm;

  // The moving bodies, indexed; ground is -1.
  std::unordered_map<uint64_t, int> bodyIndex;
  std::vector<const Body*> moving;
  std::set<uint64_t> ground;
  for (const Body& b : problem.bodies) {
    if (b.ground) {
      ground.insert(b.occurrence);
      continue;
    }
    bodyIndex[b.occurrence] = static_cast<int>(moving.size());
    moving.push_back(&b);
  }
  const auto indexOf = [&](uint64_t occ) {
    const auto it = bodyIndex.find(occ);
    return it == bodyIndex.end() ? -1 : it->second;
  };
  const auto nameOf = [&](uint64_t occ) -> std::string {
    for (const Body& b : problem.bodies)
      if (b.occurrence == occ)
        return b.name;
    return std::to_string(occ);
  };

  // The frame the rows are written in.
  Frame fr;
  {
    glm::dvec3 sum(0.0);
    size_t n = 0;
    for (const Joint& j : problem.joints) {
      sum += j.pointMm;
      n++;
    }
    for (const Load& l : problem.loads) {
      sum += l.pointMm;
      n++;
    }
    if (n > 0)
      fr.centre = sum / static_cast<double>(n);
    double spread = 0.0;
    for (const Joint& j : problem.joints)
      spread = std::max(spread, glm::length(j.pointMm - fr.centre));
    for (const Load& l : problem.loads)
      spread = std::max(spread, glm::length(l.pointMm - fr.centre));
    fr.scale = std::max(1.0, spread);
  }

  // The loads' totals, about the assembly's origin.
  for (const Load& l : problem.loads) {
    if (indexOf(l.occurrence) < 0)
      continue;
    out.appliedForceN += l.forceN;
    out.appliedMomentNmm += l.momentNmm + glm::cross(l.pointMm, l.forceN);
  }

  // Parts of the assembly that share no moving body are separate problems:
  // the ground splits them.
  const size_t nb = moving.size();
  DisjointSet sets(nb);
  for (const Joint& j : problem.joints) {
    const int a = indexOf(j.a), b = indexOf(j.b);
    if (a >= 0 && b >= 0)
      sets.Join(a, b);
  }
  for (const Coupling& c : problem.couplings) {
    int first = -1;
    for (const Coupling::Term& t : c.terms) {
      const Joint& j = problem.joints[t.joint];
      for (const int s : {indexOf(j.a), indexOf(j.b)}) {
        if (s < 0)
          continue;
        if (first < 0)
          first = s;
        else
          sets.Join(first, s);
      }
    }
  }
  std::map<int, std::vector<int>> components; // root -> bodies
  for (size_t i = 0; i < nb; i++)
    components[sets.Find(static_cast<int>(i))].push_back(static_cast<int>(i));

  std::vector<double> componentLoad(nb, 0.0);
  for (const Load& l : problem.loads)
    if (const int i = indexOf(l.occurrence); i >= 0)
      componentLoad[sets.Find(i)] +=
          glm::length(l.forceN) + glm::length(l.momentNmm) / fr.scale;

  // Joints and couplings by component.
  const auto componentOfJoint = [&](const Joint& j) {
    const int a = indexOf(j.a), b = indexOf(j.b);
    return a >= 0 ? sets.Find(a) : b >= 0 ? sets.Find(b) : -1;
  };

  // Each of them is solved block by block (docs/assemblies/README.md
  // #mate-reactions, "The solve"): the graph of its bodies and mates, the
  // ground one node, falls into parts that meet in one body each. All the
  // load beyond that body crosses it, so a block is solved with the body it
  // hangs from held, and hands it the sum of its loads. A mate's column is
  // opposite on its two bodies, so the held body's rows say nothing the
  // others do not: the blocks' answers are the whole system's, the
  // least-norm one included, at a cost of the largest loop instead of the
  // whole assembly's.
  std::map<int, std::vector<Block>> blocksOf; // by component
  {
    const int groundNode = static_cast<int>(nb);
    const auto node = [&](uint64_t occ) {
      const int i = indexOf(occ);
      return i < 0 ? groundNode : i;
    };
    std::vector<GraphEdge> edges;
    for (size_t k = 0; k < problem.joints.size(); k++)
      if (const int a = node(problem.joints[k].a),
          b = node(problem.joints[k].b);
          a != b)
        edges.push_back({a, b, static_cast<int>(k)});
    // A relation's mates are solved together: a ring through their bodies,
    // each once (a ring that passes the ground twice ties nothing).
    for (const Coupling& c : problem.couplings) {
      std::set<int> through;
      for (const Coupling::Term& t : c.terms)
        through.insert(
            {node(problem.joints[t.joint].a), node(problem.joints[t.joint].b)});
      const std::vector<int> ring(through.begin(), through.end());
      for (size_t i = 0; i < ring.size() && ring.size() > 1; i++)
        edges.push_back({ring[i], ring[(i + 1) % ring.size()]});
    }
    std::vector<int> blockOf;
    std::vector<Block> blocks =
        BlocksFrom(groundNode, groundNode + 1, edges, blockOf);
    std::vector<int> ofJoint(problem.joints.size(), -1);
    for (size_t e = 0; e < edges.size(); e++)
      if (edges[e].joint >= 0 && blockOf[e] >= 0) {
        ofJoint[edges[e].joint] = blockOf[e];
        blocks[blockOf[e]].joints.push_back(edges[e].joint);
      }
    for (size_t k = 0; k < problem.couplings.size(); k++) {
      const Coupling& c = problem.couplings[k];
      if (!c.terms.empty() && ofJoint[c.terms[0].joint] >= 0)
        blocks[ofJoint[c.terms[0].joint]].couplings.push_back(k);
    }
    for (Block& b : blocks) {
      if (b.root == groundNode)
        b.root = -1;
      blocksOf[sets.Find(b.bodies.front())].push_back(std::move(b));
    }
    // What no mate ties to the ground has no body to hang from: whole.
    for (const auto& [root, bodies] : components) {
      if (blocksOf.count(root))
        continue;
      Block whole;
      whole.bodies = bodies;
      for (size_t k = 0; k < problem.joints.size(); k++)
        if (componentOfJoint(problem.joints[k]) == root)
          whole.joints.push_back(k);
      for (size_t k = 0; k < problem.couplings.size(); k++) {
        const Coupling& c = problem.couplings[k];
        if (!c.terms.empty() &&
            componentOfJoint(problem.joints[c.terms[0].joint]) == root)
          whole.couplings.push_back(k);
      }
      blocksOf[root].push_back(std::move(whole));
    }
  }

  // The load on each body, and what the blocks solved so far hand it.
  Eigen::VectorXd onBody = Eigen::VectorXd::Zero(6 * static_cast<int>(nb));
  for (const Load& l : problem.loads)
    AddWrench(onBody, indexOf(l.occurrence), 1.0, l.forceN, l.momentNmm,
              l.pointMm, fr);
  std::map<int, double> loadNorm; // by component, of the loads as given
  for (const auto& [root, bodies] : components) {
    double sum = 0.0;
    for (const int b : bodies)
      sum += onBody.segment(6 * b, 6).squaredNorm();
    loadNorm[root] = std::sqrt(sum);
  }

  const auto solveBlock = [&](const Block& block, double componentNorm) {
    const std::vector<int>& bodies = block.bodies;
    const std::vector<size_t>& joints = block.joints;
    const std::vector<size_t>& couplings = block.couplings;

    // Local row numbering.
    std::unordered_map<int, int> local;
    for (size_t i = 0; i < bodies.size(); i++)
      local[bodies[i]] = static_cast<int>(i);
    const auto row = [&](uint64_t occ) {
      const int g = indexOf(occ);
      return g < 0 || g == block.root ? -1 : local.at(g);
    };
    const int rows = 6 * static_cast<int>(bodies.size());

    std::vector<Unknown> unknowns;
    for (const size_t k : joints) {
      const Joint& j = problem.joints[k];
      const Components carried = Carried(j.joint ? MateType::Fastened : j.type);
      for (int c = 0; c < 6; c++)
        if (carried[c] || j.held)
          unknowns.push_back(
              {Unknown::Component, k, c, c < 3 ? 1.0 : fr.scale});
    }
    for (const size_t k : couplings)
      unknowns.push_back({Unknown::Relation, k, 0, 1.0});

    const int cols = static_cast<int>(unknowns.size());
    Eigen::MatrixXd A = Eigen::MatrixXd::Zero(rows, std::max(cols, 1));
    for (int u = 0; u < cols; u++) {
      const Unknown& un = unknowns[u];
      if (un.kind == Unknown::Component) {
        const Joint& j = problem.joints[un.index];
        AddComponent(A.col(u), j, un.component, row(j.a), row(j.b), un.unit,
                     fr);
      } else {
        for (const Coupling::Term& t : problem.couplings[un.index].terms) {
          const Joint& j = problem.joints[t.joint];
          AddComponent(A.col(u), j, ComponentOf(t.dof), row(j.a), row(j.b),
                       t.coefficient, fr);
        }
      }
    }
    // Normalise the relation columns: their coefficients carry units.
    for (int u = 0; u < cols; u++)
      if (unknowns[u].kind == Unknown::Relation) {
        const double n = A.col(u).norm();
        if (n > 0.0) {
          A.col(u) /= n;
          unknowns[u].unit = 1.0 / n;
        }
      }

    Eigen::VectorXd loads = Eigen::VectorXd::Zero(rows);
    for (size_t i = 0; i < bodies.size(); i++) {
      const int r = 6 * static_cast<int>(i);
      loads.segment(r, 6) = onBody.segment(6 * bodies[i], 6);
      if (block.root >= 0)
        onBody.segment(6 * block.root, 6) += loads.segment(r, 6);
    }
    const Eigen::VectorXd rhs = -loads;
    // What rounding is measured against: the component's loads, since a
    // block whose own cancel is left with their noise.
    const double loadScale = std::max(rhs.norm(), componentNorm);

    // Thin: the null spaces are read off what the range leaves. Two bodies
    // welded at eighty points are 480 unknowns in 6 equations, and the full
    // V of a frame of them was seconds.
    Eigen::BDCSVD<Eigen::MatrixXd> svd(A, Eigen::ComputeThinU |
                                              Eigen::ComputeThinV);
    const Eigen::VectorXd& sv = svd.singularValues();
    const double smax = sv.size() > 0 ? sv(0) : 0.0;
    int rank = 0;
    if (cols > 0)
      for (int i = 0; i < sv.size(); i++)
        if (sv(i) > 1e-9 * std::max(smax, 1e-300))
          rank++;

    // A free motion the loads do work on: the part of the loads no
    // combination of mate reactions can answer.
    const Eigen::MatrixXd& U = svd.matrixU();
    Eigen::VectorXd unbalanced = rhs;
    unbalanced -= U.leftCols(rank) * (U.leftCols(rank).transpose() * rhs);
    if (unbalanced.norm() > 1e-9 * std::max(loadScale, 1e-12)) {
      // The motion: u. The loads' work along it, N*mm, and what each free
      // DOF moves by along it (mm, or rad).
      const Eigen::VectorXd& u = unbalanced;
      const double work = loads.dot(u);
      double best = 0.0, bestMove = 0.0;
      size_t bestJoint = 0;
      int bestComponent = -1;
      for (const size_t k : joints) {
        const Joint& j = problem.joints[k];
        if (j.held || j.joint)
          continue;
        const Components free = Free(j.type);
        for (int c = 0; c < 6; c++) {
          if (!free[c])
            continue;
          Eigen::VectorXd col = Eigen::VectorXd::Zero(rows);
          AddComponent(col, j, c, row(j.a), row(j.b), 1.0, fr);
          const double move = col.dot(u);
          const double weight = std::abs(move) * (c < 3 ? 1.0 : fr.scale);
          if (weight > best) {
            best = weight;
            bestMove = move;
            bestJoint = k;
            bestComponent = c;
          }
        }
      }
      if (bestComponent >= 0 && best > 1e-9 * u.norm()) {
        const Joint& j = problem.joints[bestJoint];
        const double q = work / bestMove;
        const bool turn = bestComponent >= 3;
        static const char* kAxis[] = {"X", "Y", "Z"};
        Refuse("the loads do work on a free degree of freedom: mate '" +
               j.name + "' (" + TypeWord(j.type) + ", id " +
               std::to_string(j.mate) + ") " + (turn ? "turns" : "slides") +
               " under them " + (turn ? "about" : "along") +
               " its connector's " + kAxis[bestComponent % 3] + " with " +
               Num(std::abs(q)) + (turn ? " N*mm" : " N") +
               " on it. Hold it for the case (hold: [{mate: " +
               std::to_string(j.mate) +
               "}]), or add the mate or relation that carries it");
      }
      // No mate moves: a body hangs on nothing.
      int worst = 0;
      double worstNorm = -1.0;
      for (size_t i = 0; i < bodies.size(); i++) {
        const double n = u.segment(6 * static_cast<int>(i), 6).norm();
        if (n > worstNorm) {
          worstNorm = n;
          worst = static_cast<int>(i);
        }
      }
      Refuse("occurrence '" + moving[bodies[worst]]->name + "' (id " +
             std::to_string(moving[bodies[worst]]->occurrence) +
             ") is loaded and held by nothing that can carry it: no mate "
             "joins it to a fixed occurrence in that direction");
    }

    Eigen::VectorXd x = Eigen::VectorXd::Zero(cols);
    if (cols > 0 && rank > 0) {
      const Eigen::MatrixXd& V = svd.matrixV();
      for (int i = 0; i < rank; i++)
        x += V.col(i) * (U.col(i).dot(rhs) / sv(i));
    }
    // Which unknowns the least norm chose among: the null space of A.
    std::vector<bool> shared(cols, false);
    if (rank < cols) {
      // The rows of a whole V are unit vectors: what the range's columns
      // leave of one is its share of the null space (squared, > 1e-6²).
      const Eigen::MatrixXd& V = svd.matrixV();
      for (int u = 0; u < cols; u++)
        if (1.0 - V.row(u).head(rank).squaredNorm() > 1e-12)
          shared[u] = true;
    }

    const Eigen::VectorXd residual = A.leftCols(std::max(cols, 0)) * x - rhs;
    for (size_t i = 0; i < bodies.size(); i++) {
      const int r = 6 * static_cast<int>(i);
      out.residualN = std::max(out.residualN, residual.segment(r, 3).norm());
      out.residualNmm = std::max(out.residualNmm,
                                 residual.segment(r + 3, 3).norm() * fr.scale);
    }

    for (int u = 0; u < cols; u++) {
      const Unknown& un = unknowns[u];
      const double amount = x(u) * un.unit;
      // A cam only pushes its follower: a contact asked to pull it on
      // means the follower lifts off under these loads.
      if (un.kind == Unknown::Relation) {
        const Coupling& c = problem.couplings[un.index];
        // b's term is -1: what the contact puts on b's DOF is -amount.
        const double onB = -amount;
        if (c.push != 0 && c.push * onB < -1e-9 * std::max(loadScale, 1.0))
          Refuse("relation '" + c.name +
                 "' (contact): under these loads the follower lifts off its "
                 "cam -- holding it there would take " +
                 Num(std::abs(onB)) +
                 " (N, or N*mm for a turn) pulling it on along its DOF, "
                 "which a cam cannot give");
      }
      const auto put = [&](size_t jointIndex, int c, double v, bool relation) {
        const Joint& j = problem.joints[jointIndex];
        JointReaction& jr = out.joints[jointIndex];
        const glm::dvec3 axis = j.axes[c % 3];
        if (relation) {
          if (c < 3)
            jr.relationForceN[c] += v;
          else
            jr.relationMomentNmm[c - 3] += v;
          return;
        }
        if (c < 3)
          jr.forceN += axis * v;
        else
          jr.momentNmm += axis * v;
        if (Free(j.type)[c] && !j.joint) {
          if (c < 3)
            jr.heldForceN[c] += v;
          else
            jr.heldMomentNmm[c - 3] += v;
        }
      };
      if (un.kind == Unknown::Component) {
        put(un.index, un.component, amount, false);
        if (shared[u])
          out.joints[un.index].indeterminate = true;
      } else {
        for (const Coupling::Term& t : problem.couplings[un.index].terms) {
          put(t.joint, ComponentOf(t.dof), amount * t.coefficient, true);
          if (shared[u])
            out.joints[t.joint].indeterminate = true;
        }
      }
    }
  };
  for (const auto& [root, bodies] : components) {
    const std::vector<Block>& blocks = blocksOf.at(root);
    for (const Block& block : blocks) {
      if (componentLoad[root] != 0.0) {
        solveBlock(block, loadNorm[root]);
        continue;
      }
      for (const size_t k : block.joints)
        out.joints[k].unloaded = true;
    }
  }

  // What the ground puts on the moving bodies.
  for (size_t k = 0; k < problem.joints.size(); k++) {
    const Joint& j = problem.joints[k];
    const JointReaction& r = out.joints[k];
    const bool aGround = indexOf(j.a) < 0, bGround = indexOf(j.b) < 0;
    if (aGround == bGround)
      continue;
    // The relation's share too: the model passes it through the ground.
    const glm::dvec3 f = r.forceN + j.axes * r.relationForceN;
    const glm::dvec3 m = r.momentNmm + j.axes * r.relationMomentNmm;
    const double sign = aGround ? 1.0 : -1.0;
    out.groundForceN += sign * f;
    out.groundMomentNmm += sign * (m + glm::cross(j.pointMm, f));
  }
  for (size_t k = 0; k < problem.joints.size(); k++)
    if (out.joints[k].indeterminate) {
      out.determinate = false;
      out.sharedAmong.push_back(problem.joints[k].mate);
    }
  (void)nameOf;
  (void)ground;
  return out;
}

#else
Solution Solve(const Problem&) {
  Refuse("this build has no Eigen, which the statics are solved with");
}
#endif

// ---- from an assembly
// ---------------------------------------------------------

namespace {

bool IsLinear(RelationKind k) {
  switch (k) {
  case RelationKind::Gear:
  case RelationKind::Rack:
  case RelationKind::Screw:
  case RelationKind::Linear:
  case RelationKind::Chain:
  case RelationKind::Worm:
  case RelationKind::LinearN:
  case RelationKind::Epicyclic:
  case RelationKind::Planet:
  case RelationKind::Sum:
    return true;
  default:
    return false;
  }
}

std::string MateList(const AssemblyDocument& asmDoc) {
  std::string out;
  for (const Mate& m : asmDoc.GetMates())
    out +=
        (out.empty() ? "" : ", ") + std::to_string(m.id) + " (" + m.name + ")";
  return out.empty() ? "none" : out;
}

// Where a joint mate's weld is, in b's placement: the middle of the toe
// lines its two faces share (attach::WeldToes, which a drawing's weld note
// points at), at the pose the assembly stands in. nullopt when a side is
// mirrored or inside a sub-assembly, or no toe is found: the joint point
// is then b's connector origin.
std::optional<glm::dvec3> WeldMiddle(const AssemblyDocument& asmDoc,
                                     const Mate& m,
                                     const assembly::PartResolver& parts) {
  if (!parts || !m.a.innerPath.empty() || !m.b.innerPath.empty())
    return std::nullopt;
  const Occurrence* oa = asmDoc.FindById(m.a.occurrenceId);
  const Occurrence* ob = asmDoc.FindById(m.b.occurrenceId);
  if (oa == nullptr || ob == nullptr || oa->mirror || ob->mirror ||
      oa->refKind != OccurrenceRef::Part || ob->refKind != OccurrenceRef::Part)
    return std::nullopt;
  const auto leaf = [&](const Occurrence& o) {
    assembly::FlatInstance f;
    f.partId = o.partId;
    f.configurationId = o.configurationId;
    f.part = parts(o.partId, o.configurationId);
    f.world = o.Rigid();
    f.rootOccurrenceId = o.id;
    return f;
  };
  const assembly::FlatInstance la = leaf(*oa), lb = leaf(*ob);
  if (la.part == nullptr || lb.part == nullptr)
    return std::nullopt;
  glm::dvec3 sum(0.0);
  size_t n = 0;
  for (const std::vector<glm::dvec3>& toe : attach::WeldToes(
           la, m.a.anchor.face, lb, m.b.anchor.face, attach::kJointTouchMm))
    for (const glm::dvec3& p : toe) {
      sum += p;
      n++;
    }
  if (n == 0)
    return std::nullopt;
  return glm::dvec3(glm::inverse(lb.world) * glm::dvec4(sum / double(n), 1.0));
}

std::string OccurrenceList(const AssemblyDocument& asmDoc) {
  std::string out;
  for (const Occurrence& o : asmDoc.GetOccurrences())
    out +=
        (out.empty() ? "" : ", ") + std::to_string(o.id) + " (" + o.name + ")";
  return out.empty() ? "none" : out;
}

} // namespace

Prepared Prepare(const AssemblyDocument& asmDoc,
                 const assembly::PartResolver& parts,
                 const assembly::AssemblyResolver& asms, const Request& request,
                 const assembly::AssemblyMass* mass) {
  Prepared out;
  out.gravity = request.gravity;
  out.accelerationG = request.accelerationG;
  if (request.speedRpm)
    out.speed = *request.speedRpm * angles::kTwoPi / 60.0;
  else if (request.speedMmS)
    out.speed = *request.speedMmS;

  std::unordered_map<uint64_t, size_t> bodyOf;
  bool anyFixed = false;
  for (const Occurrence& o : asmDoc.GetOccurrences()) {
    if (asmDoc.OccurrenceSuppressed(o.id))
      continue;
    if (o.flexible)
      Refuse("occurrence '" + o.name + "' (id " + std::to_string(o.id) +
             ") is a flexible placement: reactions inside it are not solved "
             "from here. Ask in its own assembly, or make it rigid "
             "(set_occurrence_flexible)");
    Prepared::PBody b;
    b.occurrence = o.id;
    b.name = o.name;
    b.ground = o.fixed;
    b.mirrored = o.mirror;
    b.standing = o.Rigid();
    anyFixed = anyFixed || o.fixed;
    bodyOf[o.id] = out.bodies.size();
    out.bodies.push_back(std::move(b));
  }
  if (!anyFixed)
    Refuse("nothing in the assembly is fixed, so nothing reacts the loads: "
           "fix the occurrence the mechanism stands on "
           "(set_occurrence_fixed)");

  std::set<uint64_t> held;
  for (const HoldSpec& h : request.hold) {
    const Mate* m = asmDoc.FindMateById(h.mate);
    if (m == nullptr)
      Refuse("hold: no mate with id " + std::to_string(h.mate) +
             "; mates here: " + MateList(asmDoc));
    if (m->type == MateType::Fastened || m->joint)
      Refuse("hold: mate '" + m->name + "' (" + TypeWord(m->type) +
             ") has no free degree of freedom to hold");
    if (asmDoc.MateSuppressed(m->id))
      Refuse("hold: mate '" + m->name +
             "' is suppressed in the configuration it is solved "
             "under");
    held.insert(h.mate);
  }

  std::unordered_map<uint64_t, size_t> jointOf;
  for (const Mate& m : asmDoc.GetMates()) {
    if (asmDoc.MateSuppressed(m.id))
      continue;
    if (MateErrored(m))
      Refuse("mate '" + m.name + "' (id " + std::to_string(m.id) +
             ") is in error (" + m.error +
             "): the statics need the assembly solved. Fix it, or suppress "
             "it in a configuration");
    const auto a = bodyOf.find(m.a.occurrenceId);
    const auto b = bodyOf.find(m.b.occurrenceId);
    if (a == bodyOf.end() || b == bodyOf.end())
      continue;
    if (out.bodies[a->second].ground && out.bodies[b->second].ground)
      continue; // both on ground: nothing the statics can know
    if (m.a.occurrenceId == m.b.occurrenceId)
      continue;
    Prepared::PJoint pj;
    pj.joint.mate = m.id;
    pj.joint.name = m.name;
    pj.joint.type = m.type;
    pj.joint.joint = m.joint.has_value();
    pj.joint.a = m.a.occurrenceId;
    pj.joint.b = m.b.occurrenceId;
    pj.joint.held = held.count(m.id) > 0;
    std::string why;
    const auto fa =
        assembly::MateConnectorFrame(m, false, asmDoc, parts, &why, asms);
    const auto fb =
        fa ? assembly::MateConnectorFrame(m, true, asmDoc, parts, &why, asms)
           : std::nullopt;
    if (!fa || !fb)
      Refuse("mate '" + m.name + "': a connector does not resolve" +
             (why.empty() ? std::string() : ": " + why));
    pj.localA = *fa;
    pj.localB = *fb;
    if (m.joint)
      pj.weldLocalB = WeldMiddle(asmDoc, m, parts);
    jointOf[m.id] = out.joints.size();
    out.joints.push_back(std::move(pj));
  }
  for (const uint64_t h : held)
    if (!jointOf.count(h)) {
      const Mate* m = asmDoc.FindMateById(h);
      Refuse("hold: mate '" + m->name +
             "' joins two fixed occurrences, which nothing moves");
    }

  for (const Relation& r : asmDoc.GetRelations()) {
    if (asmDoc.RelationSuppressed(r.id))
      continue;
    const bool contactRel = r.kind == RelationKind::Contact;
    const bool tableRel = r.kind == RelationKind::Table2D;
    if (!IsLinear(r.kind) && !contactRel && !tableRel)
      Refuse(std::string("relation '") + r.name + "' (" +
             DocumentIO::RelationKindToString(r.kind) +
             ") is not linear, and the statics carry load through gear, "
             "rack, screw, linear, chain, worm, linear_n, epicyclic, planet, "
             "sum, table_2d and contact relations only; suppress it in a "
             "configuration for the case (a cam's contact forces are "
             "check_followers')");
    if (tableRel && (!r.error.empty() || r.terms.size() != 3))
      Refuse("relation '" + r.name + "' (table_2d) is broken" +
             (r.error.empty() ? std::string() : ": " + r.error));
    if (contactRel && (!r.error.empty() || !r.contactModel))
      Refuse("relation '" + r.name + "' (contact) is broken" +
             (r.error.empty() ? std::string() : ": " + r.error));
    Coupling c;
    c.relation = r.id;
    c.name = r.name;
    const auto term = [&](uint64_t mate, const std::vector<uint64_t>& path,
                          MateDof dof, double coefficient) {
      if (!path.empty())
        Refuse("relation '" + r.name +
               "' couples a mate inside a flexible placement, which the "
               "statics do not reach");
      const auto it = jointOf.find(mate);
      if (it == jointOf.end())
        return; // a mate between fixed occurrences: it moves nothing
      const Mate* m = asmDoc.FindMateById(mate);
      if (!Free(m->type)[ComponentOf(dof)])
        Refuse("relation '" + r.name + "' moves mate '" + m->name + "' (" +
               TypeWord(m->type) + ") along a DOF it does not have free");
      c.terms.push_back({it->second, dof, coefficient});
    };
    if (contactRel) {
      // Linear at a pose: b = q(a), its slope set where a stands (At).
      c.contact = r.contactModel;
      c.mateA = r.mateA;
      c.dofA = r.dofA;
      c.aHere = assembly::MateDofValue(*asmDoc.FindMateById(r.mateA), r.dofA);
      c.push = r.grooved ? 0 : -r.toward;
      const size_t before = c.terms.size();
      term(r.mateA, r.mateAPath, r.dofA, 1.0);
      if (c.terms.size() > before)
        c.aTerm = static_cast<int>(before);
      term(r.mateB, r.mateBPath, r.dofB, -1.0);
    } else if (tableRel) {
      // Linear at a pose: driven = T(x, y), its partials set where x and y
      // stand (At), the driven DOF's term -1.
      c.table2d = std::make_shared<const Relation::Table2D>(r.table2d);
      c.outDof = r.terms[2].dof;
      for (size_t k = 0; k < 2; k++) {
        const RelationTerm& t = r.terms[k];
        c.inMate[k] = t.mate;
        c.inDof[k] = t.dof;
        c.inHere[k] =
            assembly::MateDofValue(*asmDoc.FindMateById(t.mate), t.dof);
        const size_t before = c.terms.size();
        term(t.mate, t.path, t.dof, 0.0);
        if (c.terms.size() > before)
          c.inTerm[k] = static_cast<int>(before);
      }
      term(r.terms[2].mate, r.terms[2].path, r.terms[2].dof, -1.0);
    } else if (r.HasTerms()) {
      for (const RelationTerm& t : r.terms)
        term(t.mate, t.path, t.dof, static_cast<double>(t.coefficient));
    } else {
      term(r.mateA, r.mateAPath, r.dofA, static_cast<double>(r.ratio));
      term(r.mateB, r.mateBPath, r.dofB, -1.0);
    }
    if (!c.terms.empty())
      out.couplings.push_back(std::move(c));
  }

  for (const LoadSpec& s : request.loads) {
    const auto it = bodyOf.find(s.occurrence);
    if (it == bodyOf.end()) {
      const Occurrence* o = asmDoc.FindById(s.occurrence);
      Refuse(o ? "a load on occurrence '" + o->name +
                     "', which the configuration it is solved under suppresses"
               : "a load names occurrence " + std::to_string(s.occurrence) +
                     ", which is not a top-level occurrence here: " +
                     OccurrenceList(asmDoc));
    }
    const Prepared::PBody& body = out.bodies[it->second];
    if (body.ground)
      Refuse("a load on occurrence '" + body.name +
             "', which is fixed: it goes straight to ground and loads no "
             "mate. Put it on the part that carries it");
    Prepared::PLoad pl;
    pl.spec = s;
    if (s.pointMm) {
      pl.localPoint =
          body.mirrored
              ? glm::dvec3(hand::Reflection() * glm::dvec4(*s.pointMm, 1.0))
              : *s.pointMm;
    } else {
      std::string why;
      const auto f =
          assembly::ConnectorLocalFrame(*s.anchor, asmDoc, parts, &why, asms);
      if (!f)
        Refuse("a load's anchor on occurrence '" + body.name +
               "' does not resolve" +
               (why.empty() ? std::string() : ": " + why));
      pl.localPoint = glm::dvec3((*f)[3]);
    }
    out.loads.push_back(std::move(pl));
  }

  // Every spring's force is a load on its two ends
  // (docs/assemblies/README.md#springs): one that does not stand cannot
  // say what it pushes with.
  for (const Spring& sp : asmDoc.GetSprings()) {
    std::string why;
    const auto ends = spring::ResolveEnds(asmDoc, sp, parts, asms, &why);
    if (!ends)
      Refuse(std::string(spring::KindName(sp.kind)) + " '" + sp.name +
             "' does not stand (" + why +
             "), so the force it puts on its ends is not known");
    Prepared::PSpring ps;
    ps.spring = sp;
    ps.occA = ends->occA;
    ps.occB = ends->occB;
    ps.localA = ends->localA;
    ps.localB = ends->localB;
    ps.frameA = ends->frameA;
    ps.frameB = ends->frameB;
    if (sp.kind == SpringKind::Torsion) {
      if (const auto j = jointOf.find(sp.mateId); j != jointOf.end())
        ps.joint = static_cast<int>(j->second);
      ps.nearRad = asmDoc.FindMateById(sp.mateId)->rotation;
    }
    out.springs.push_back(std::move(ps));
  }

  if (NeedsMass(request)) {
    if (mass == nullptr)
      Refuse("internal: gravity, an acceleration or a speed needs the "
             "assembly's masses");
    const auto bodyAt = [&](uint64_t occ) -> Prepared::PBody* {
      const auto it = bodyOf.find(occ);
      return it == bodyOf.end() ? nullptr : &out.bodies[it->second];
    };
    std::map<uint64_t, glm::dvec3> moment; // world, g*mm
    // What each body is made of, for its inertia about its centre.
    std::map<uint64_t, std::vector<assembly::PointInertia>> pieces;
    const auto add = [&](uint64_t occ, double g, const glm::dvec3& com,
                         const glm::dmat3& inertia, const std::string& what,
                         bool known) {
      Prepared::PBody* b = bodyAt(occ);
      if (b == nullptr || b->ground)
        return;
      if (!known)
        Refuse("occurrence '" + b->name + "' moves and its mass is unknown (" +
               what +
               "): give its part a material or a mass, or leave gravity, "
               "acceleration_g and the speed out");
      b->massG += g;
      moment[occ] += g * com;
      pieces[occ].push_back({g, com, inertia});
    };
    for (const assembly::OccurrenceMass& om : mass->occurrences)
      if (!om.chain.empty())
        add(om.chain.front(), om.massG, om.centerOfMass, om.inertiaGmm2,
            om.name, om.massKnown);
    for (const assembly::ItemMass& im : mass->items) {
      if (im.hidden)
        continue;
      uint64_t occ = 0;
      if (!im.on.empty())
        occ = im.on.front();
      else if (!im.via.empty())
        occ = im.via.front();
      else
        continue; // at a point of the assembly: on the ground
      if (im.place == "spread")
        continue; // weighed in what it is spread over
      if (!im.resolved)
        Refuse("mass item '" + im.name + "' does not resolve (" + im.why + ")");
      add(occ, im.massG, im.centerOfMass, im.inertiaGmm2, im.name, true);
    }
    for (Prepared::PBody& b : out.bodies) {
      if (b.ground || b.massG <= 0.0)
        continue;
      const glm::dvec3 com = moment[b.occurrence] / b.massG;
      b.comLocal = glm::dvec3(glm::inverse(b.standing) * glm::dvec4(com, 1.0));
      // Into the placement's axes, to be turned with it at each pose.
      const glm::dmat3 rot(b.standing);
      b.inertiaLocal = glm::transpose(rot) *
                       assembly::InertiaAbout(pieces[b.occurrence], com) * rot;
    }
  }
  return out;
}

Problem At(const Prepared& prepared,
           const std::function<glm::dmat4(uint64_t occurrence)>& worldOf) {
  return At(prepared, worldOf, {});
}

std::function<std::optional<double>(uint64_t, MateDof)>
SampleMateValues(const motion::Sample& sample) {
  return [&sample](uint64_t mate, MateDof dof) -> std::optional<double> {
    for (const motion::Sample::MateValue& mv : sample.mates)
      if (mv.path.empty() && mv.mate == mate)
        return dof == MateDof::Rotation ? mv.rotation : mv.offset;
    return std::nullopt;
  };
}

Problem At(const Prepared& prepared,
           const std::function<glm::dmat4(uint64_t occurrence)>& worldOf,
           const std::function<std::optional<double>(uint64_t mate,
                                                     MateDof dof)>& mateValue) {
  Problem p;
  std::unordered_map<uint64_t, glm::dmat4> world;
  std::unordered_map<uint64_t, const Prepared::PBody*> body;
  for (const Prepared::PBody& b : prepared.bodies) {
    const glm::dmat4 w = worldOf(b.occurrence);
    world[b.occurrence] = w;
    body[b.occurrence] = &b;
    p.bodies.push_back({b.occurrence, b.name, b.ground, w});
  }
  for (const Prepared::PJoint& pj : prepared.joints) {
    Joint j = pj.joint;
    const glm::dmat4 wa = world.at(j.a) * pj.localA;
    const glm::dmat4 wb = world.at(j.b) * pj.localB;
    j.pointMm =
        pj.weldLocalB
            ? glm::dvec3(world.at(j.b) * glm::dvec4(*pj.weldLocalB, 1.0))
            : glm::dvec3(wb[3]);
    j.axes = glm::dmat3(glm::normalize(glm::dvec3(wa[0])),
                        glm::normalize(glm::dvec3(wa[1])),
                        glm::normalize(glm::dvec3(wa[2])));
    p.joints.push_back(std::move(j));
  }
  p.couplings = prepared.couplings;
  // A contact's a term: the slope of its table where a stands here.
  for (Coupling& c : p.couplings) {
    if (!c.contact || c.aTerm < 0)
      continue;
    std::optional<double> a;
    if (mateValue)
      a = mateValue(c.mateA, c.dofA);
    double slope = 0.0;
    contact::Value(*c.contact, a.value_or(c.aHere), &slope);
    c.terms[c.aTerm].coefficient = slope;
  }
  // A table's x and y terms: its partial derivatives where they stand here.
  for (Coupling& c : p.couplings) {
    if (!c.table2d)
      continue;
    std::array<double, 2> in = c.inHere;
    for (size_t k = 0; k < 2; k++)
      if (mateValue)
        if (const std::optional<double> v = mateValue(c.inMate[k], c.inDof[k]))
          in[k] = *v;
    double dx = 0.0, dy = 0.0;
    Table2DValue(*c.table2d, c.inDof[0] == MateDof::Rotation,
                 c.inDof[1] == MateDof::Rotation, c.outDof == MateDof::Rotation,
                 in[0], in[1], &dx, &dy);
    if (c.inTerm[0] >= 0)
      c.terms[c.inTerm[0]].coefficient = dx;
    if (c.inTerm[1] >= 0)
      c.terms[c.inTerm[1]].coefficient = dy;
  }
  for (const Prepared::PLoad& pl : prepared.loads) {
    const glm::dmat4& w = world.at(pl.spec.occurrence);
    const Prepared::PBody& b = *body.at(pl.spec.occurrence);
    Load l;
    l.occurrence = pl.spec.occurrence;
    l.name = pl.spec.name;
    l.pointMm = glm::dvec3(w * glm::dvec4(pl.localPoint, 1.0));
    if (pl.spec.inPart) {
      // The part's own vectors, reflected onto a mirror image first (a
      // moment is an axial vector: it changes sign under a reflection).
      const glm::dmat3 r(w);
      const glm::dmat3 s(hand::Reflection());
      l.forceN = b.mirrored ? r * (s * pl.spec.forceN) : r * pl.spec.forceN;
      l.momentNmm =
          b.mirrored ? r * (-(s * pl.spec.momentNmm)) : r * pl.spec.momentNmm;
    } else {
      l.forceN = pl.spec.forceN;
      l.momentNmm = pl.spec.momentNmm;
    }
    p.loads.push_back(std::move(l));
  }
  // Each spring at its length here, pushing its ends apart (or pulling
  // them together), on the ends that are not ground. A damper is still in
  // statics: it carries nothing.
  for (const Prepared::PSpring& ps : prepared.springs) {
    if (ps.spring.kind == SpringKind::Torsion) {
      // About the mate's axis: b turned by the moment, a the other way.
      const spring::Ends ends{ps.occA,   ps.occB,   ps.localA,
                              ps.localB, ps.frameA, ps.frameB};
      const double t = spring::AngleAt(ends, world.at(ps.occA),
                                       world.at(ps.occB), ps.nearRad);
      if (const std::string st = spring::StateWhy(ps.spring, t); !st.empty())
        Refuse(st);
      SpringLoad sl;
      sl.spring = ps.spring.id;
      sl.name = ps.spring.name;
      sl.kind = SpringKind::Torsion;
      sl.torsion = true;
      sl.angleRad = t;
      sl.momentNmm = spring::MomentNmm(ps.spring, t);
      sl.joint = ps.joint;
      p.springs.push_back(sl);
      if (sl.momentNmm == 0.0)
        continue;
      const glm::dmat4 fa = world.at(ps.occA) * ps.frameA;
      const glm::dvec3 axis = glm::normalize(glm::dvec3(fa[2]));
      const glm::dvec3 at(fa[3]);
      const std::string name = "torsion spring '" + ps.spring.name + "'";
      if (!body.at(ps.occA)->ground)
        p.loads.push_back(
            {ps.occA, name, at, glm::dvec3(0.0), -sl.momentNmm * axis});
      if (!body.at(ps.occB)->ground)
        p.loads.push_back(
            {ps.occB, name, at, glm::dvec3(0.0), sl.momentNmm * axis});
      continue;
    }
    const glm::dvec3 a =
        glm::dvec3(world.at(ps.occA) * glm::dvec4(ps.localA, 1.0));
    const glm::dvec3 b =
        glm::dvec3(world.at(ps.occB) * glm::dvec4(ps.localB, 1.0));
    const double L = glm::length(b - a);
    if (const std::string st = spring::StateWhy(ps.spring, L); !st.empty())
      Refuse(st);
    SpringLoad sl;
    sl.spring = ps.spring.id;
    sl.name = ps.spring.name;
    sl.lengthMm = L;
    sl.kind = ps.spring.kind;
    if (ps.spring.kind == SpringKind::Spring) {
      std::string why;
      const auto f = spring::ForceN(ps.spring, L, &why);
      if (!f)
        Refuse(why);
      sl.forceN = *f;
    }
    p.springs.push_back(sl);
    if (sl.forceN == 0.0 || L < 1e-9)
      continue;
    const glm::dvec3 dir = (b - a) / L;
    const std::string name = "spring '" + ps.spring.name + "'";
    if (!body.at(ps.occA)->ground)
      p.loads.push_back({ps.occA, name, a, -sl.forceN * dir, glm::dvec3(0.0)});
    if (!body.at(ps.occB)->ground)
      p.loads.push_back({ps.occB, name, b, sl.forceN * dir, glm::dvec3(0.0)});
  }
  // Gravity and the inertial load: each moving body's mass at its centre,
  // m (g - a), in newtons from grams and m/s^2.
  const glm::dvec3 accel = prepared.accelerationG * glm::length(conv::kGravity);
  const glm::dvec3 perKg =
      (prepared.gravity ? conv::kGravity : glm::dvec3(0.0)) - accel;
  if (perKg != glm::dvec3(0.0))
    for (const Prepared::PBody& b : prepared.bodies) {
      if (b.ground || b.massG <= 0.0)
        continue;
      Load l;
      l.occurrence = b.occurrence;
      l.name = prepared.gravity ? "weight" : "inertia";
      l.pointMm =
          glm::dvec3(world.at(b.occurrence) * glm::dvec4(b.comLocal, 1.0));
      l.forceN = b.massG / 1000.0 * perKg;
      p.loads.push_back(std::move(l));
    }
  return p;
}

namespace {

// The weights of three samples' values at driver values `x` for the first
// and the second derivative at `at`: the quadratic through them (Lagrange),
// so the spacing need not be even.
struct Weights {
  std::array<double, 3> d1{}, d2{};
};
Weights QuadraticWeights(const std::array<double, 3>& x, double at) {
  Weights w;
  for (int i = 0; i < 3; i++) {
    const int j = (i + 1) % 3, k = (i + 2) % 3;
    const double den = (x[i] - x[j]) * (x[i] - x[k]);
    w.d1[i] = ((at - x[j]) + (at - x[k])) / den;
    w.d2[i] = 2.0 / den;
  }
  return w;
}

glm::dvec3 Vee(const glm::dmat3& m) {
  // The axial vector of m's skew part (glm is column-major: m[col][row]).
  return 0.5 *
         glm::dvec3(m[1][2] - m[2][1], m[2][0] - m[0][2], m[0][1] - m[1][0]);
}

// The rotation vector of a proper rotation (axis times angle, radians).
glm::dvec3 RotationVector(const glm::dmat3& r) {
  const double c =
      std::clamp((r[0][0] + r[1][1] + r[2][2] - 1.0) * 0.5, -1.0, 1.0);
  const double angle = std::acos(c);
  const glm::dvec3 v = Vee(r); // sin(angle) * axis
  const double s = std::sin(angle);
  if (s < 1e-6)
    return v * (1.0 + angle * angle / 6.0); // angle/sin(angle), small
  return v * (angle / s);
}

const glm::dmat4* WorldIn(const motion::Sample& s, uint64_t occ) {
  for (const auto& [id, w] : s.worlds)
    if (id == occ)
      return &w;
  return nullptr;
}

// Whether the run ends in the pose it started in, a whole number of turns
// of a rotation's driver on: its ends are then one pose, and a derivative
// there reads across them.
bool Wraps(const motion::Result& run) {
  const size_t n = run.samples.size();
  if (n < 4)
    return false;
  const motion::Sample &first = run.samples.front(), &last = run.samples.back();
  const double turns = std::abs(last.value - first.value) / angles::kTwoPi;
  if (turns < 0.5 || std::abs(turns - std::round(turns)) > 1e-9)
    return false;
  if (first.worlds.size() != last.worlds.size())
    return false;
  for (const auto& [occ, w] : first.worlds) {
    const glm::dmat4* o = WorldIn(last, occ);
    if (o == nullptr)
      return false;
    for (int c = 0; c < 4; c++)
      for (int r = 0; r < 4; r++)
        if (std::abs(w[c][r] - (*o)[c][r]) > (c == 3 ? 1e-6 : 1e-9))
          return false;
  }
  return true;
}

} // namespace

Problem AtSample(const Prepared& prepared, const motion::Result& run,
                 size_t i) {
  const size_t n = run.samples.size();
  if (i >= n)
    Refuse("sample " + std::to_string(i) + " is outside the run, which has " +
           std::to_string(n));
  const motion::Sample& smp = run.samples[i];
  if (!smp.solved)
    Refuse("sample " + std::to_string(i) +
           " did not solve, so it has no pose to load");
  const auto worldAt = [&](const motion::Sample& s, uint64_t occ) {
    if (const glm::dmat4* w = WorldIn(s, occ))
      return *w;
    for (const Prepared::PBody& b : prepared.bodies)
      if (b.occurrence == occ)
        return b.standing;
    return glm::dmat4(1.0);
  };
  Problem p = At(
      prepared, [&](uint64_t occ) { return worldAt(smp, occ); },
      SampleMateValues(smp));
  if (prepared.speed <= 0.0)
    return p;

  // The three samples a derivative at i reads, and their driver values.
  if (n < 3)
    Refuse("a speed's inertia is read from neighbouring samples, and the "
           "run has " +
           std::to_string(n) + ": run the study with three or more");
  const bool wraps = Wraps(run);
  const double span = run.samples.back().value - run.samples.front().value;
  std::array<size_t, 3> at{};
  std::array<double, 3> x{};
  if (i > 0 && i + 1 < n) {
    at = {i - 1, i, i + 1};
    x = {run.samples[i - 1].value, smp.value, run.samples[i + 1].value};
  } else if (wraps) {
    // The ends are one pose: across them, a whole turn away.
    if (i == 0) {
      at = {n - 2, 0, 1};
      x = {run.samples[n - 2].value - span, smp.value, run.samples[1].value};
    } else {
      at = {n - 2, n - 1, 1};
      x = {run.samples[n - 2].value, smp.value, run.samples[1].value + span};
    }
  } else if (i == 0) {
    at = {0, 1, 2};
    x = {smp.value, run.samples[1].value, run.samples[2].value};
  } else {
    at = {n - 3, n - 2, n - 1};
    x = {run.samples[n - 3].value, run.samples[n - 2].value, smp.value};
  }
  // Each step the difference spans: a neighbour that did not solve, or a
  // step across a branch jump, is no acceleration. (A step merely
  // re-solved finer, `refined`, kept its branch: the run's first step
  // always is.)
  for (const size_t k : at) {
    const motion::Sample& s = run.samples[k];
    if (!s.solved)
      Refuse("sample " + std::to_string(i) +
             ": its inertia at speed reads neighbouring sample " +
             std::to_string(k) + ", which did not solve");
  }
  std::vector<size_t> steps; // the sample each step ends at
  for (int k = 0; k < 2; k++) {
    const size_t a = at[k], b = at[k + 1];
    // Across the ends, n-2 -> 0 is the step to n-1, and n-1 -> 1 the
    // step to 1.
    steps.push_back(b == a + 1 ? b : b == 0 ? n - 1 : b);
  }
  for (const size_t k : steps) {
    const motion::Sample& s = run.samples[k];
    if (s.branchJump)
      Refuse("sample " + std::to_string(i) +
             ": its inertia at speed reads the step to sample " +
             std::to_string(k) +
             ", where the linkage jumped branch "
             "(mate '" +
             s.branchJump->name +
             "'): a difference across a jump is not an acceleration");
  }
  const Weights wts = QuadraticWeights(x, smp.value);
  const double w = prepared.speed;
  for (const Prepared::PBody& b : prepared.bodies) {
    if (b.ground || b.massG <= 0.0)
      continue;
    const glm::dmat4 here = worldAt(smp, b.occurrence);
    const glm::dmat3 rot(here);
    const glm::dmat3 rt = glm::transpose(rot);
    // The centre's path, and the turn from here to each neighbour as a
    // rotation vector phi (world): at the sample phi' is omega_q, per unit
    // of the driver, and phi'' its rate (the log map's second-order term,
    // phi' x phi' / 2, is zero). Differencing the turn itself, not the
    // matrix, is exact for a steady turn about one axis.
    glm::dvec3 c2(0.0), p1(0.0), p2(0.0);
    for (int k = 0; k < 3; k++) {
      const glm::dmat4 wk = worldAt(run.samples[at[k]], b.occurrence);
      const glm::dvec3 ck(wk * glm::dvec4(b.comLocal, 1.0));
      c2 += wts.d2[k] * ck;
      const glm::dvec3 phi = RotationVector(glm::dmat3(wk) * rt);
      p1 += wts.d1[k] * phi;
      p2 += wts.d2[k] * phi;
    }
    const glm::dvec3 omega = p1 * w;
    const glm::dvec3 alpha = p2 * (w * w);
    const glm::dvec3 accel = c2 * (w * w);          // mm/s^2
    const glm::dmat3 I = rot * b.inertiaLocal * rt; // g mm^2, world
    Inertial in;
    in.occurrence = b.occurrence;
    in.name = b.name;
    in.pointMm = glm::dvec3(here * glm::dvec4(b.comLocal, 1.0));
    // g * mm/s^2 = 1e-6 N; g mm^2 / s^2 = 1e-9 N*m = 1e-6 N*mm.
    in.forceN = -b.massG * 1e-6 * accel;
    in.momentNmm = -(I * alpha + glm::cross(omega, I * omega)) * 1e-6;
    p.loads.push_back({b.occurrence, "inertia at speed", in.pointMm, in.forceN,
                       in.momentNmm});
    p.inertia.push_back(std::move(in));
  }
  return p;
}

RunSolve SolveRun(const Prepared& prepared, const motion::Result& run) {
  RunSolve out;
  for (size_t i = 0; i < run.samples.size(); i++)
    if (!run.samples[i].solved)
      Refuse("sample " + std::to_string(i) +
             " of the run did not solve, and the worst of the run could be "
             "there: fix the motion or run it where it solves");
  for (size_t i = 0; i < run.samples.size(); i++) {
    try {
      out.problems.push_back(AtSample(prepared, run, i));
      out.solutions.push_back(Solve(out.problems.back()));
    } catch (const std::exception& e) {
      const std::string what = e.what();
      Refuse(what.rfind("sample ", 0) == 0
                 ? what
                 : "sample " + std::to_string(i) + ": " + what);
    }
  }
  return out;
}

double QuantityOf(const Joint& j, const JointReaction& r, Quantity q) {
  const glm::dvec3 z = j.axes[2];
  const double axial = glm::dot(r.forceN, z);
  const double torque = glm::dot(r.momentNmm, z);
  switch (q) {
  case Quantity::Force:
    return glm::length(r.forceN);
  case Quantity::Shear:
    return glm::length(r.forceN - axial * z);
  case Quantity::Axial:
    return std::abs(axial);
  case Quantity::Moment:
    return glm::length(r.momentNmm);
  case Quantity::Bending:
    return glm::length(r.momentNmm - torque * z);
  case Quantity::Torque:
    return std::abs(torque);
  case Quantity::Hold:
    if (!j.held)
      Refuse("mate '" + j.name +
             "' is not held in the case: `hold` reads what a held mate "
             "carries along its free DOFs");
    return glm::length(r.heldForceN);
  }
  return 0.0;
}

WorstAt PickWorst(const RunSolve& solved, uint64_t mate, Quantity q) {
  WorstAt best;
  bool any = false;
  for (size_t i = 0; i < solved.problems.size(); i++) {
    const Problem& p = solved.problems[i];
    for (size_t k = 0; k < p.joints.size(); k++) {
      if (p.joints[k].mate != mate)
        continue;
      const double v =
          QuantityOf(p.joints[k], solved.solutions[i].joints[k], q);
      // The first of equal samples: a later one wins only by more than
      // the solve's own noise.
      if (!any || v > best.value + 1e-9 * std::max(1.0, std::abs(best.value))) {
        best = {i, v};
        any = true;
      }
    }
  }
  if (!any)
    Refuse(solved.problems.empty()
               ? std::string("the run has no samples")
               : "mate " + std::to_string(mate) +
                     " carries nothing the statics can know (not a mate "
                     "here, suppressed, or between two fixed occurrences)");
  return best;
}

WorstAt WorstSample(const Prepared& prepared, const motion::Result& run,
                    uint64_t mate, Quantity q) {
  return PickWorst(SolveRun(prepared, run), mate, q);
}

InPart ToPart(const glm::dmat4& world, bool mirrored, const glm::dvec3& point,
              const glm::dvec3& force, const glm::dvec3& moment) {
  const glm::dmat4 inv = glm::inverse(world);
  const glm::dmat3 r = glm::transpose(glm::dmat3(world));
  InPart out;
  out.pointMm = glm::dvec3(inv * glm::dvec4(point, 1.0));
  out.forceN = r * force;
  out.momentNmm = r * moment;
  if (mirrored) {
    const glm::dmat3 s(hand::Reflection());
    out.pointMm = s * out.pointMm;
    out.forceN = s * out.forceN;
    out.momentNmm = -(s * out.momentNmm);
  }
  return out;
}

bool NeedsMass(const Request& r) {
  return r.gravity || r.accelerationG != glm::dvec3(0.0) || r.speedRpm ||
         r.speedMmS;
}

uint64_t CaseConfiguration(const AssemblyDocument& asmDoc,
                           const ReactionCase& c) {
  if (c.configuration)
    return *c.configuration;
  if (c.motionStudy != 0)
    if (const MotionStudy* s = asmDoc.FindMotionStudyById(c.motionStudy))
      if (s->configuration)
        return *s->configuration;
  return asmDoc.ActiveConfiguration();
}

std::unique_ptr<AssemblyDocument>
UnderConfiguration(const AssemblyDocument& asmDoc, uint64_t configuration,
                   const assembly::PartResolver& parts,
                   const assembly::AssemblyResolver& asms, bool solvePose) {
  if (configuration == asmDoc.ActiveConfiguration())
    return nullptr;
  const Configuration* named = nullptr;
  if (configuration != 0) {
    named = asmDoc.FindConfiguration(configuration);
    if (named == nullptr) {
      std::string have;
      for (const Configuration& k : asmDoc.GetConfigurations())
        have += (have.empty() ? "" : ", ") + std::to_string(k.id) + " (" +
                k.name + ")";
      Refuse("the case is solved under configuration " +
             std::to_string(configuration) +
             ", which the assembly does not have; configurations: " +
             (have.empty() ? std::string("none") : have) + " (0 = the base)");
    }
  }
  auto under = std::make_unique<AssemblyDocument>(asmDoc);
  under->SetActiveConfigurationRaw(configuration);
  if (solvePose) {
    // Where the assembly stands under it: the solve starts from the pose
    // it has now, so a configuration that only takes mates out stays put.
    const assembly::SolveReport r = assembly::Solve(*under, parts, asms);
    if (r.erroredMates > 0 || !r.loopsClosed) {
      std::string which;
      for (const Mate& m : under->GetMates())
        if (MateErrored(m) && !under->MateSuppressed(m.id))
          which += (which.empty() ? "" : ", ") + ("'" + m.name + "'");
      Refuse(
          "the assembly does not solve under configuration '" +
          (named ? named->name : std::string("base")) + "'" +
          (which.empty() ? std::string() : " (mates in error: " + which + ")") +
          (r.loopsClosed
               ? std::string()
               : ", a loop left " + std::to_string(r.residualMm) + " mm open"));
    }
  }
  return under;
}

SolvedCase SolveCase(const AssemblyDocument& asmDoc,
                     const assembly::PartResolver& parts,
                     const assembly::AssemblyResolver& asms,
                     const ReactionCase& c, const assembly::AssemblyMass* mass,
                     const motion::Result* run, const RunSolve* shared) {
  SolvedCase out;
  const MotionStudy* study = nullptr;
  if (c.motionStudy != 0) {
    study = asmDoc.FindMotionStudyById(c.motionStudy);
    if (study == nullptr)
      Refuse("the case stands at motion study " +
             std::to_string(c.motionStudy) +
             ", which the assembly no longer has");
  }
  CheckSpeed(c.request, asmDoc, study);
  out.prepared = Prepare(asmDoc, parts, asms, c.request, mass);
  if (study == nullptr) {
    out.problem = At(out.prepared,
                     [&](uint64_t id) { return asmDoc.FindById(id)->Rigid(); });
    out.solution = Solve(out.problem);
    return out;
  }
  if (run == nullptr)
    Refuse("the case stands at a sample of motion study '" + study->name +
           "', which has no current run: run_motion_study first");
  if (c.worst) {
    std::optional<RunSolve> own;
    if (shared == nullptr)
      own = SolveRun(out.prepared, *run);
    const RunSolve& all = shared != nullptr ? *shared : *own;
    const WorstAt w = PickWorst(all, c.worst->mate, c.worst->quantity);
    out.problem = all.problems[w.sample];
    out.solution = all.solutions[w.sample];
    out.sample = w.sample;
    out.driver = run->samples[w.sample].value;
    return out;
  }
  if (c.sample >= run->samples.size())
    Refuse("the case stands at sample " + std::to_string(c.sample) +
           " of motion study '" + study->name + "', whose run has " +
           std::to_string(run->samples.size()));
  if (!run->samples[c.sample].solved)
    Refuse("sample " + std::to_string(c.sample) + " of motion study '" +
           study->name + "' did not solve, so it has no pose to load");
  out.problem = AtSample(out.prepared, *run, c.sample);
  out.solution = Solve(out.problem);
  out.sample = c.sample;
  out.driver = run->samples[c.sample].value;
  return out;
}

InPart OnSide(const SolvedCase& s, size_t k, bool onA) {
  const Joint& j = s.problem.joints.at(k);
  const JointReaction& r = s.solution.joints.at(k);
  const uint64_t occ = onA ? j.a : j.b;
  glm::dmat4 world(1.0);
  for (const Body& b : s.problem.bodies)
    if (b.occurrence == occ)
      world = b.world;
  bool mirrored = false;
  for (const Prepared::PBody& b : s.prepared.bodies)
    if (b.occurrence == occ)
      mirrored = b.mirrored;
  const double sign = onA ? -1.0 : 1.0;
  return ToPart(world, mirrored, j.pointMm, sign * r.forceN,
                sign * r.momentNmm);
}

int JointOf(const SolvedCase& s, uint64_t mate) {
  for (size_t k = 0; k < s.problem.joints.size(); k++)
    if (s.problem.joints[k].mate == mate)
      return static_cast<int>(k);
  return -1;
}

} // namespace reactions
