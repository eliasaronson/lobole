// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/io/SimModel.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <numbers>
#include <set>

namespace sim {

namespace {

struct Unions {
  std::map<uint64_t, uint64_t> parent;
  void Add(uint64_t x) { parent.try_emplace(x, x); }
  uint64_t Find(uint64_t x) {
    uint64_t r = x;
    while (parent.at(r) != r)
      r = parent.at(r);
    while (parent.at(x) != r)
      x = std::exchange(parent.at(x), r);
    return r;
  }
  // The world (0) stays a root, so its group is always found as 0.
  void Unite(uint64_t a, uint64_t b) {
    a = Find(a);
    b = Find(b);
    if (a == b)
      return;
    if (b == 0)
      std::swap(a, b);
    parent[b] = a;
  }
};

std::string Quoted(const Ref& r) {
  std::string s = r.name.empty()
                      ? "#" + std::to_string(r.id)
                      : "'" + r.name + "' (id " + std::to_string(r.id) + ")";
  if (!r.path.empty()) {
    s += " [path";
    for (uint64_t p : r.path)
      s += " " + std::to_string(p);
    s += "]";
  }
  return s;
}

const char* MateTypeWord(MateType t) {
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
  return "?";
}

double DofScale(MateDof d) { return d == MateDof::Offset ? 1e-3 : 1.0; }

glm::dvec3 Col(const glm::dmat4& m, int c) { return glm::dvec3(m[c]); }

// The inertia of masses about `centre`, world axes (parallel axis theorem).
glm::dmat3 InertiaAboutCentre(const std::vector<MassIn>& ms,
                              const glm::dvec3& centre) {
  glm::dmat3 out(0.0);
  for (const MassIn& m : ms) {
    const glm::dvec3 d = m.centre - centre;
    glm::dmat3 shift(glm::dot(d, d));
    shift -= glm::outerProduct(d, d);
    out += m.inertia + m.kg * shift;
  }
  return out;
}

std::string Members(const Body& b) {
  std::string s;
  for (size_t i = 0; i < b.members.size() && i < 4; i++)
    s += (i ? ", " : "") + b.members[i];
  if (b.members.size() > 4)
    s += " and " + std::to_string(b.members.size() - 4) + " more";
  return s;
}

} // namespace

std::optional<Collision> CollisionFromName(const std::string& s) {
  if (s == "hull")
    return Collision::Hull;
  if (s == "none")
    return Collision::None;
  return std::nullopt;
}
std::optional<Drivers> DriversFromName(const std::string& s) {
  if (s == "position")
    return Drivers::Position;
  if (s == "velocity")
    return Drivers::Velocity;
  if (s == "none")
    return Drivers::None;
  return std::nullopt;
}
const char* CollisionList() { return "hull, none"; }
const char* DriversList() { return "position, velocity, none"; }

std::string XmlName(const std::string& s) {
  std::string out;
  for (unsigned char c : s) {
    if (std::isalnum(c) || c == '_' || c == '-' || c == '.')
      out += static_cast<char>(c);
    else if (!out.empty() && out.back() != '_')
      out += '_';
  }
  while (!out.empty() && out.back() == '_')
    out.pop_back();
  if (out.empty() || std::isdigit(static_cast<unsigned char>(out[0])))
    out = "n_" + out;
  return out;
}

size_t Model::JointCount() const {
  size_t n = 0;
  for (const Body& b : bodies)
    n += b.joints.size();
  return n;
}

size_t Model::EqualityCount() const {
  return connects.size() + couplings.size() + linearTendons.size() +
         pins.size();
}

std::expected<Model, std::string> Build(const Input& in, const Options& opt) {
  Model m;
  m.collision = opt.collision;
  m.notMapped = in.notMapped;
  const auto skip = [&](const char* kind, const Ref& r, std::string why) {
    m.notMapped.push_back({kind, r, std::move(why)});
  };

  // ---- Units into rigid bodies -------------------------------------------
  Unions uf;
  uf.Add(0);
  std::map<uint64_t, const UnitIn*> unitOf;
  for (const UnitIn& u : in.units) {
    unitOf[u.key] = &u;
    uf.Add(u.key);
    if (u.grounded)
      uf.Unite(0, u.key);
  }
  for (const MergeIn& g : in.merges)
    if (unitOf.contains(g.a) && unitOf.contains(g.b))
      uf.Unite(g.a, g.b);
  std::map<uint64_t, const MateIn*> mateOf;
  std::vector<const MateIn*> movable;
  for (const MateIn& mt : in.mates) {
    mateOf[mt.key] = &mt;
    if (!unitOf.contains(mt.a) || !unitOf.contains(mt.b)) {
      skip("mate", mt.ref,
           "a side is on an occurrence the model does not hold (hidden, "
           "suppressed or placing nothing)");
      continue;
    }
    if (mt.type == MateType::Fastened || mt.joint)
      uf.Unite(mt.a, mt.b);
    else
      movable.push_back(&mt);
  }

  std::map<uint64_t, int> bodyOfRoot;
  m.bodies.push_back({});
  m.bodies[0].name = "world";
  bodyOfRoot[0] = 0;
  std::vector<std::vector<const UnitIn*>> unitsOfBody(1);
  for (const UnitIn& u : in.units) {
    const uint64_t r = uf.Find(u.key);
    auto it = bodyOfRoot.find(r);
    if (it == bodyOfRoot.end()) {
      it = bodyOfRoot.emplace(r, static_cast<int>(m.bodies.size())).first;
      m.bodies.push_back({});
      unitsOfBody.emplace_back();
    }
    m.bodies[it->second].members.push_back(u.label);
    unitsOfBody[it->second].push_back(&u);
  }
  const auto bodyFor = [&](uint64_t unit) {
    return bodyOfRoot.at(uf.Find(unit));
  };
  std::set<std::string> taken{"world"};
  const auto unique = [&](std::string base) {
    std::string name = base;
    for (int k = 2; taken.contains(name); k++)
      name = base + "_" + std::to_string(k);
    taken.insert(name);
    return name;
  };
  std::vector<double> extent(m.bodies.size(), 0.0);
  for (size_t i = 1; i < m.bodies.size(); i++)
    m.bodies[i].name = unique(XmlName(m.bodies[i].members.front()));

  // Mass, centre and inertia; the body's frame stands at its centre of
  // mass on the world's axes, as exported.
  for (size_t i = 0; i < m.bodies.size(); i++) {
    Body& b = m.bodies[i];
    std::vector<MassIn> ms;
    std::vector<std::string> unknown;
    for (const UnitIn* u : unitsOfBody[i]) {
      ms.insert(ms.end(), u->masses.begin(), u->masses.end());
      unknown.insert(unknown.end(), u->unknownMass.begin(),
                     u->unknownMass.end());
      extent[i] = std::max(extent[i], u->extentM);
    }
    double kg = 0.0;
    glm::dvec3 moment(0.0);
    for (const MassIn& x : ms) {
      kg += x.kg;
      moment += x.kg * x.centre;
    }
    if (i == 0)
      continue; // the world does not move: its mass says nothing
    if (!unknown.empty())
      return std::unexpected(
          "body " + b.name + " (" + Members(b) +
          ") moves, and its mass is unknown: " + unknown.front() +
          (unknown.size() > 1
               ? " and " + std::to_string(unknown.size() - 1) + " more"
               : "") +
          " has a body with no density. Give it a material "
          "(set_material) or a mass, or ground it (fixed)");
    if (!(kg > 0.0))
      return std::unexpected(
          "body " + b.name + " (" + Members(b) +
          ") moves, and has no mass: it places no body with a density. "
          "A physics engine cannot move a massless body; give it a body "
          "with a material, merge it into what holds it (a fastened mate), "
          "or ground it");
    b.mass = kg;
    b.world = moment / kg;
    b.inertia = InertiaAboutCentre(ms, b.world);
  }

  // ---- The spanning tree ---------------------------------------------------
  std::set<uint64_t> named; // mates a relation, a driver, a hold or a torsion
                            // spring reads: wanted as joints, not closures
  for (const RelationIn& r : in.relations) {
    named.insert(r.mateA);
    named.insert(r.mateB);
    for (const RelationIn::Term& t : r.terms)
      named.insert(t.mate);
  }
  for (const DriverIn& d : in.drivers)
    named.insert(d.mate);
  for (const HoldIn& h : in.holds)
    named.insert(h.mate);
  for (const SpringIn& s : in.springs)
    if (s.kind == SpringKind::Torsion)
      named.insert(s.mate);
  const auto rank = [&](const MateIn* mt) {
    if (mt->type == MateType::Slider || mt->type == MateType::Cylindrical ||
        mt->type == MateType::Planar)
      return 0; // cannot close a loop: take them first
    return named.contains(mt->key) ? 1 : 2;
  };
  std::stable_sort(
      movable.begin(), movable.end(),
      [&](const MateIn* x, const MateIn* y) { return rank(x) < rank(y); });
  Unions tree;
  for (size_t i = 0; i < m.bodies.size(); i++)
    tree.Add(i);
  std::vector<std::vector<std::pair<int, const MateIn*>>> adj(m.bodies.size());
  std::vector<const MateIn*> closures;
  std::set<std::pair<int, int>> joined;
  std::map<std::pair<int, int>, const MateIn*> joinedBy;
  for (const MateIn* mt : movable) {
    const int b1 = bodyFor(mt->a), b2 = bodyFor(mt->b);
    if (b1 == b2) {
      skip("mate", mt->ref,
           "its two sides are one rigid body (fastened, joint or rider "
           "links join them), so it holds nothing");
      continue;
    }
    const std::pair<int, int> pair{std::min(b1, b2), std::max(b1, b2)};
    if (tree.Find(b1) != tree.Find(b2)) {
      tree.Unite(b1, b2);
      adj[b1].push_back({b2, mt});
      adj[b2].push_back({b1, mt});
      joinedBy[pair] = mt;
      continue;
    }
    if (mt->type == MateType::Slider || mt->type == MateType::Cylindrical ||
        mt->type == MateType::Planar)
      return std::unexpected(
          std::string(MateTypeWord(mt->type)) + " mate " + Quoted(mt->ref) +
          " closes a loop that no revolute or ball mate closes: MuJoCo "
          "holds a closed loop by points (an equality connect), which a " +
          MateTypeWord(mt->type) +
          " mate is not, so the mechanism would get the wrong freedom. "
          "Close the loop with a revolute or a ball mate");
    closures.push_back(mt);
  }

  // Parents, from the world down; a component with nothing grounded floats.
  std::vector<int> parent(m.bodies.size(), -2);
  std::vector<const MateIn*> by(m.bodies.size(), nullptr);
  const auto walk = [&](int root) {
    std::vector<int> queue{root};
    for (size_t q = 0; q < queue.size(); q++)
      for (const auto& [next, mt] : adj[queue[q]])
        if (parent[next] == -2) {
          parent[next] = queue[q];
          by[next] = mt;
          queue.push_back(next);
        }
  };
  parent[0] = -1;
  walk(0);
  std::vector<int> floaters;
  for (size_t i = 1; i < m.bodies.size(); i++) {
    if (parent[i] != -2)
      continue;
    // The heaviest body of this component is its root.
    std::vector<int> comp;
    for (size_t j = 1; j < m.bodies.size(); j++)
      if (parent[j] == -2 && tree.Find(j) == tree.Find(i))
        comp.push_back(static_cast<int>(j));
    const int root =
        *std::max_element(comp.begin(), comp.end(), [&](int x, int y) {
          return m.bodies[x].mass < m.bodies[y].mass;
        });
    if (!opt.floating) {
      const bool grounded = !m.bodies[0].members.empty();
      return std::unexpected(
          "body " + m.bodies[root].name + " (" + Members(m.bodies[root]) +
          ") is held to " + (grounded ? "nothing grounded" : "nothing") +
          " by any chain of mates" +
          (grounded ? "" : " (no occurrence is fixed)") +
          ": a physics engine would let it fall. Ground an occurrence "
          "(fixed), mate it to one, or pass floating: true to give it a "
          "free joint (a vehicle, a walking robot)");
    }
    parent[root] = 0;
    walk(root);
    floaters.push_back(root);
  }
  for (const int f : floaters) {
    Joint j;
    j.type = Joint::Type::Free;
    j.name = unique(m.bodies[f].name + "_free");
    m.bodies[f].joints.push_back(j);
  }

  // Bodies listed parents first, as an XML tree is written: the order the
  // walk found them in.
  for (size_t i = 0; i < m.bodies.size(); i++)
    m.bodies[i].parent = parent[i];

  // Geometry into each body's frame.
  for (size_t i = 0; i < m.bodies.size(); i++)
    for (const UnitIn* u : unitsOfBody[i])
      for (const GeomIn& g : u->geoms) {
        Geom out;
        out.mesh = g.mesh;
        out.pos = Col(g.world, 3) - m.bodies[i].world;
        out.quat = glm::normalize(glm::quat_cast(glm::dmat3(g.world)));
        out.rgba = g.rgba;
        out.collide = g.collide && opt.collision != Collision::None;
        m.bodies[i].geoms.push_back(out);
      }

  // ---- Joints, in the child of each tree mate ------------------------------
  std::map<std::pair<uint64_t, std::string>, std::pair<int, size_t>> jointAt;
  const auto mateBase = [&](const MateIn* mt) {
    std::string base = XmlName(mt->ref.name.empty() ? "mate" : mt->ref.name);
    for (uint64_t p : mt->ref.path)
      base += "_" + std::to_string(p);
    return base + "_" + std::to_string(mt->ref.id);
  };
  for (size_t c = 1; c < m.bodies.size(); c++) {
    const MateIn* mt = by[c];
    if (mt == nullptr)
      continue;
    Body& body = m.bodies[c];
    const bool childIsB = bodyFor(mt->b) == static_cast<int>(c);
    const double s = childIsB ? 1.0 : -1.0;
    const glm::dvec3 ax = glm::normalize(Col(mt->frameA, 0));
    const glm::dvec3 ay = glm::normalize(Col(mt->frameA, 1));
    const glm::dvec3 az = glm::normalize(Col(mt->frameA, 2));
    const glm::dvec3 anchor = Col(mt->frameB, 3) - body.world;
    const std::string base = mateBase(mt);
    const auto add = [&](Joint::Type type, const char* role,
                         const glm::dvec3& axis, double ref,
                         const std::optional<RangeIn>& range, MateDof dof,
                         const std::string& suffix) {
      Joint j;
      j.type = type;
      j.name = unique(base + suffix);
      j.pos = anchor;
      j.axis = axis;
      j.ref = ref;
      j.range = range;
      j.mate = mt->ref;
      j.dof = dof;
      jointAt[{mt->key, role}] = {static_cast<int>(c), body.joints.size()};
      body.joints.push_back(std::move(j));
    };
    using T = Joint::Type;
    switch (mt->type) {
    case MateType::Revolute:
      add(T::Hinge, "rotation", s * az, mt->rotation, mt->rotationRange,
          MateDof::Rotation, "");
      break;
    case MateType::Slider:
      add(T::Slide, "offset", s * az, mt->offset, mt->offsetRange,
          MateDof::Offset, "");
      break;
    case MateType::Cylindrical:
      add(T::Slide, "offset", s * az, mt->offset, mt->offsetRange,
          MateDof::Offset, "_slide");
      add(T::Hinge, "rotation", s * az, mt->rotation, mt->rotationRange,
          MateDof::Rotation, "_turn");
      break;
    case MateType::Planar: {
      // b = a * T(dx, dy, gap) * Rz(rotation): from a's side, translate in
      // its plane, then turn; from b's, turn first, then translate in the
      // turned frame (MuJoCo applies a body's joints in order).
      const auto slides = [&] {
        add(T::Slide, "dx", s * ax, mt->dx, mt->dxRange, MateDof::Offset, "_x");
        add(T::Slide, "dy", s * ay, mt->dy, mt->dyRange, MateDof::Offset, "_y");
        if (mt->offsetRange)
          add(T::Slide, "offset", s * az, mt->offset, mt->offsetRange,
              MateDof::Offset, "_gap");
      };
      if (childIsB)
        slides();
      add(T::Hinge, "rotation", s * az, mt->rotation, mt->rotationRange,
          MateDof::Rotation, "_turn");
      if (!childIsB)
        slides();
      break;
    }
    case MateType::Ball: {
      std::optional<RangeIn> cone;
      if (mt->coneRad) {
        cone = RangeIn{0.0, *mt->coneRad};
        skip("mate", mt->ref,
             "its cone is written as the ball joint's range, which MuJoCo "
             "applies to the whole rotation from where it was exported, not "
             "only the tilt of its axis");
      }
      add(T::Ball, "ball", az, 0.0, cone, MateDof::Rotation, "");
      break;
    }
    case MateType::Fastened:
      break;
    }
    const auto unranged = [&](const std::optional<RangeIn>& r,
                              const char* what) {
      if (!r)
        skip("mate", mt->ref,
             std::string("its ") + what +
                 " has no range, so it is written unlimited; mate_range "
                 "finds where it stops");
    };
    if (mt->type == MateType::Slider || mt->type == MateType::Cylindrical)
      unranged(mt->offsetRange, "offset");
    if (mt->type == MateType::Planar) {
      unranged(mt->dxRange, "dx");
      unranged(mt->dyRange, "dy");
    }
  }
  const auto jointFor = [&](uint64_t mate,
                            MateDof dof) -> std::optional<std::string> {
    const auto it =
        jointAt.find({mate, dof == MateDof::Offset ? "offset" : "rotation"});
    if (it == jointAt.end())
      return std::nullopt;
    return m.bodies[it->second.first].joints[it->second.second].name;
  };
  const auto jointRef = [&](uint64_t mate, MateDof dof) -> Joint* {
    const auto it =
        jointAt.find({mate, dof == MateDof::Offset ? "offset" : "rotation"});
    if (it == jointAt.end())
      return nullptr;
    return &m.bodies[it->second.first].joints[it->second.second];
  };
  const auto whyNoJoint = [&](uint64_t mate, MateDof dof) {
    const auto it = mateOf.find(mate);
    if (it == mateOf.end())
      return std::string("a mate it reads is not in the model");
    const MateIn* mt = it->second;
    const std::string what =
        std::string(MateTypeWord(mt->type)) + " mate " + Quoted(mt->ref);
    if (mt->type == MateType::Fastened || mt->joint)
      return what + " is rigid: its sides are one body";
    for (const MateIn* c : closures)
      if (c == mt)
        return what + " closes a loop, which an equality holds: it has no "
                      "joint coordinate";
    return what + " has no joint for its " +
           (dof == MateDof::Offset ? "offset" : "rotation");
  };

  // ---- Loop closures --------------------------------------------------------
  for (const MateIn* mt : closures) {
    const int b1 = bodyFor(mt->a), b2 = bodyFor(mt->b);
    const glm::dvec3 p0 = Col(mt->frameB, 3);
    m.connects.push_back({b1, b2, p0 - m.bodies[b1].world, mt->ref});
    if (mt->type == MateType::Revolute) {
      // Two points on the axis hold it as a hinge: as far apart as the
      // bodies are big, so the pair is well conditioned.
      const double l = std::max({extent[b1], extent[b2], 0.01});
      const glm::dvec3 p1 = p0 + l * glm::normalize(Col(mt->frameA, 2));
      m.connects.push_back({b1, b2, p1 - m.bodies[b1].world, mt->ref});
    }
    m.loopClosures.push_back(mt->ref);
    const std::pair<int, int> pair{std::min(b1, b2), std::max(b1, b2)};
    if (const auto it = joinedBy.find(pair); it != joinedBy.end())
      skip("mate", mt->ref,
           "redundant: its two bodies are already joined by mate " +
               Quoted(it->second->ref) +
               "; held as an equality too, which MuJoCo solves softly");
    else
      joinedBy[pair] = mt;
  }

  // Mated neighbours do not collide: a pin in its bore touches by design.
  {
    std::set<std::pair<int, int>> seen;
    for (const MateIn* mt : movable) {
      const int b1 = bodyFor(mt->a), b2 = bodyFor(mt->b);
      if (b1 == b2)
        continue;
      const std::pair<int, int> pair{std::min(b1, b2), std::max(b1, b2)};
      if (seen.insert(pair).second)
        m.excludes.push_back({pair.first, pair.second});
    }
  }

  // ---- Relations -----------------------------------------------------------
  const std::string collides =
      opt.collision == Collision::Hull
          ? "; the two still touch as their convex hulls do"
          : "";
  for (const RelationIn& r : in.relations) {
    switch (r.kind) {
    case RelationKind::Gear:
    case RelationKind::Rack:
    case RelationKind::Screw:
    case RelationKind::Linear:
    case RelationKind::Chain:
    case RelationKind::Worm: {
      const auto ja = jointFor(r.mateA, r.dofA);
      const auto jb = jointFor(r.mateB, r.dofB);
      if (!ja || !jb) {
        skip("relation", r.ref,
             !ja ? whyNoJoint(r.mateA, r.dofA) : whyNoJoint(r.mateB, r.dofB));
        break;
      }
      m.couplings.push_back(
          {*jb, *ja, r.ratio * DofScale(r.dofB) / DofScale(r.dofA), r.ref});
      break;
    }
    case RelationKind::LinearN:
    case RelationKind::Epicyclic:
    case RelationKind::Planet:
    case RelationKind::Sum: {
      LinearTendon t;
      t.relation = r.ref;
      std::string why;
      for (const RelationIn::Term& term : r.terms) {
        const auto j = jointFor(term.mate, term.dof);
        if (!j) {
          why = whyNoJoint(term.mate, term.dof);
          break;
        }
        t.terms.push_back({*j, term.coefficient / DofScale(term.dof)});
      }
      if (!why.empty()) {
        skip("relation", r.ref, why);
        break;
      }
      t.name = unique("relation_" + XmlName(r.ref.name.empty()
                                                ? std::to_string(r.ref.id)
                                                : r.ref.name));
      m.linearTendons.push_back(std::move(t));
      break;
    }
    case RelationKind::Cam:
      skip("relation", r.ref,
           "a cam's lift table is not a polynomial of its input, so no "
           "joint equality holds it: its follower moves only as its own "
           "joint lets it" +
               collides);
      break;
    case RelationKind::Contact:
      skip("relation", r.ref,
           "a contact relation is the cam's geometry read as a table, which "
           "no joint equality holds: its follower moves only as its own "
           "joint lets it" +
               collides);
      break;
    case RelationKind::Intermittent:
      skip("relation", r.ref,
           "an intermittent drive (a Geneva, a carry) steps once a period "
           "and stands still between, which no joint equality holds: its "
           "follower moves only as its own joint lets it" +
               collides);
      break;
    case RelationKind::Freewheel:
      skip("relation", r.ref,
           "a freewheel drives one way and slips the other, which no joint "
           "equality holds: its two joints are left uncoupled" +
               collides);
      break;
    case RelationKind::Click:
      skip("relation", r.ref,
           "a click lets its joint travel one way only, which no joint "
           "equality or range holds: the joint is left free both ways");
      break;
    case RelationKind::Table2D:
      skip("relation", r.ref,
           "a table over two inputs is not a polynomial of one joint, so "
           "no joint equality holds it: its driven joint is left free");
      break;
    }
  }

  // ---- Springs, dampers, torsion springs ------------------------------------
  double stiffestPeriod = 0.0;
  const auto period = [&](double inertia, double k) {
    if (!(inertia > 0.0) || !(k > 0.0))
      return;
    const double t = 2.0 * std::numbers::pi * std::sqrt(inertia / k);
    if (stiffestPeriod == 0.0 || t < stiffestPeriod)
      stiffestPeriod = t;
  };
  // A body's inertia about an axis through `at` (world).
  const auto aboutAxis = [&](int b, const glm::dvec3& at,
                             const glm::dvec3& axis) {
    const Body& body = m.bodies[b];
    const glm::dvec3 r = body.world - at;
    const glm::dvec3 perp = r - glm::dot(r, axis) * axis;
    return glm::dot(axis, body.inertia * axis) +
           body.mass * glm::dot(perp, perp);
  };
  for (const SpringIn& sp : in.springs) {
    if (!sp.unresolved.empty()) {
      skip("spring", sp.ref, "its ends do not resolve: " + sp.unresolved);
      continue;
    }
    if (sp.kind == SpringKind::Torsion) {
      Joint* j = jointRef(sp.mate, MateDof::Rotation);
      if (j == nullptr) {
        skip("spring", sp.ref, whyNoJoint(sp.mate, MateDof::Rotation));
        continue;
      }
      if (!(sp.rateNmPerRad > 0.0)) {
        skip("spring", sp.ref, "a torsion spring with no rate");
        continue;
      }
      // moment = preload + rate (free - angle) = rate (springref - angle)
      const double ref = sp.freeAngleRad + sp.preloadNm / sp.rateNmPerRad;
      const double k = j->stiffness + sp.rateNmPerRad;
      j->springref = (j->stiffness * j->springref + sp.rateNmPerRad * ref) / k;
      j->stiffness = k;
      const auto it = jointAt.find({sp.mate, "rotation"});
      const int b = it->second.first;
      period(aboutAxis(b, m.bodies[b].world + j->pos, j->axis),
             sp.rateNmPerRad);
      continue;
    }
    if (sp.table) {
      skip("spring", sp.ref,
           "its force is a table, not a rate: MuJoCo's tendon spring is "
           "linear, so it is left out");
      continue;
    }
    const int ba = unitOf.contains(sp.unitA) ? bodyFor(sp.unitA) : -1;
    const int bb = unitOf.contains(sp.unitB) ? bodyFor(sp.unitB) : -1;
    if (ba < 0 || bb < 0) {
      skip("spring", sp.ref,
           "an end is on an occurrence the model does not "
           "hold");
      continue;
    }
    if (ba == bb) {
      skip("spring", sp.ref,
           "both its ends are on one rigid body, so it does nothing");
      continue;
    }
    const std::string stem =
        "spring_" + std::to_string(sp.ref.id) +
        (sp.ref.path.empty() ? "" : "_" + std::to_string(sp.ref.path.back()));
    Site sa{unique(stem + "_a"), sp.endA - m.bodies[ba].world};
    Site sb{unique(stem + "_b"), sp.endB - m.bodies[bb].world};
    SpatialTendon t;
    t.name = unique(XmlName(sp.ref.name.empty() ? stem : sp.ref.name));
    t.site1 = sa.name;
    t.site2 = sb.name;
    t.spring = sp.ref;
    m.bodies[ba].sites.push_back(sa);
    m.bodies[bb].sites.push_back(sb);
    if (sp.kind == SpringKind::Spring) {
      t.stiffness = sp.rateNPerM;
      t.springlength = sp.freeLengthM +
                       (sp.rateNPerM > 0.0 ? sp.preloadN / sp.rateNPerM : 0.0);
      // The moving end's mass against the rate: the lighter of the two.
      double mass = 0.0;
      for (const int b : {ba, bb})
        if (b != 0 && (mass == 0.0 || m.bodies[b].mass < mass))
          mass = m.bodies[b].mass;
      period(mass, sp.rateNPerM);
    } else {
      t.damping = sp.dampingNsPerM;
    }
    if (sp.maxLengthM && sp.solidLengthM > 0.0)
      t.range = RangeIn{sp.solidLengthM, *sp.maxLengthM};
    m.spatialTendons.push_back(std::move(t));
  }

  if (opt.timestepS) {
    m.timestep = *opt.timestepS;
    m.timestepFrom = "stated";
  } else if (stiffestPeriod > 0.0 &&
             stiffestPeriod / 20.0 < kDefaultTimestepS) {
    m.timestep = stiffestPeriod / 20.0;
    m.timestepFrom = "springs";
  } else {
    m.timestep = kDefaultTimestepS;
    m.timestepFrom = "default";
  }

  // ---- Drivers and holds --------------------------------------------------
  // The inertia (or mass) a joint moves: every body below it.
  std::vector<std::vector<int>> children(m.bodies.size());
  for (size_t i = 1; i < m.bodies.size(); i++)
    if (m.bodies[i].parent >= 0)
      children[m.bodies[i].parent].push_back(static_cast<int>(i));
  const auto subtree = [&](int b) {
    std::vector<int> out{b};
    for (size_t q = 0; q < out.size(); q++)
      for (int c : children[out[q]])
        out.push_back(c);
    return out;
  };
  if (opt.drivers != Drivers::None) {
    std::set<std::string> driven;
    for (const DriverIn& d : in.drivers) {
      const auto it = jointAt.find(
          {d.mate, d.dof == MateDof::Offset ? "offset" : "rotation"});
      if (it == jointAt.end()) {
        skip("motion_study", d.study,
             "its driver has no joint: " + whyNoJoint(d.mate, d.dof));
        continue;
      }
      const auto [b, k] = it->second;
      const Joint& j = m.bodies[b].joints[k];
      if (!driven.insert(j.name).second)
        continue; // another study drives the same joint: one actuator
      double inertia = 0.0;
      for (const int s : subtree(b))
        inertia += j.type == Joint::Type::Hinge
                       ? aboutAxis(s, m.bodies[b].world + j.pos, j.axis)
                       : m.bodies[s].mass;
      // Critically damped at a natural period of 50 timesteps.
      const double w = 2.0 * std::numbers::pi / (50.0 * m.timestep);
      Actuator a;
      a.name = unique("drive_" + XmlName(d.study.name.empty()
                                             ? std::to_string(d.study.id)
                                             : d.study.name));
      a.joint = j.name;
      a.study = d.study;
      a.velocity = opt.drivers == Drivers::Velocity;
      if (a.velocity) {
        a.kv = inertia * w;
      } else {
        a.kp = inertia * w * w;
        a.kv = 2.0 * inertia * w;
        a.ctrlrange = RangeIn{std::min({d.from, d.to, j.ref}),
                              std::max({d.from, d.to, j.ref})};
        a.ctrl = j.ref;
      }
      m.actuators.push_back(std::move(a));
    }
  }
  for (const HoldIn& h : in.holds) {
    const auto it = jointAt.find(
        {h.mate, h.dof == MateDof::Offset ? "offset" : "rotation"});
    if (it == jointAt.end()) {
      skip(h.ownerKind.c_str(), h.owner,
           "a hold it makes is not written: " + whyNoJoint(h.mate, h.dof));
      continue;
    }
    const Joint& j = m.bodies[it->second.first].joints[it->second.second];
    Pin p;
    p.name = unique("hold_" +
                    XmlName(h.owner.name.empty() ? std::to_string(h.owner.id)
                                                 : h.owner.name) +
                    "_" + j.name);
    p.joint = j.name;
    p.value = h.value;
    p.ref = j.ref;
    p.active = h.active;
    p.owner = h.owner;
    p.ownerKind = h.ownerKind;
    m.pins.push_back(std::move(p));
  }
  return m;
}

} // namespace sim
