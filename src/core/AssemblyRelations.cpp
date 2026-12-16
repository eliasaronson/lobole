// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// Relations over several mates, and the checks a relation passes before it
// is made (docs/assemblies/relations.md#relations-over-several-mates).

#include "core/AssemblySolve.h"
#include "core/io/Serialization.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <optional>
#include <string>

namespace assembly {

namespace {
const char* DofWord(MateDof d) {
  return d == MateDof::Rotation ? "rotation" : "slide";
}

std::string MateWord(const Mate& m) {
  return "mate " + std::to_string(m.id) +
         (m.name.empty() ? std::string() : " (" + m.name + ")");
}
} // namespace

bool DeriveFromTeeth(Relation& r) {
  switch (r.kind) {
  case RelationKind::Gear:
  case RelationKind::Chain:
    if (r.teethA <= 0 || r.teethB <= 0)
      return false;
    // Meshing outside, the pair counter-rotates; a chain, a belt or a gear
    // meshing INSIDE a ring keeps the sense.
    r.ratio = static_cast<double>(r.teethA) / r.teethB *
              (r.kind == RelationKind::Chain || r.internal ? 1.0 : -1.0);
    return true;
  case RelationKind::Epicyclic: {
    if (r.terms.size() != 3 || r.terms[0].teeth <= 0 || r.terms[1].teeth <= 0)
      return false;
    if ((r.planetTeethSun > 0) != (r.planetTeethRing > 0) ||
        r.planetTeethSun < 0 || r.planetTeethRing < 0)
      return false;
    // Willis: (sun - carrier) / (ring - carrier) = -zr/zs, so
    // zs*sun + zr*ring - (zs + zr)*carrier = 0. A stepped planet meshes the
    // sun with zp1 and the ring with zp2 on one shaft: on the carrier the
    // planet turns -(zs/zp1) of the sun and the ring zp2/zr of the planet,
    // so the ring counts as zr*zp1/zp2.
    const double zs = r.terms[0].teeth;
    const double zr = r.planetTeethSun > 0
                          ? static_cast<double>(r.terms[1].teeth) *
                                r.planetTeethSun / r.planetTeethRing
                          : r.terms[1].teeth;
    r.terms[0].coefficient = zs;
    r.terms[1].coefficient = zr;
    r.terms[2].coefficient = -(zs + zr);
    return true;
  }
  case RelationKind::Planet: {
    if (r.terms.size() != 3 || r.terms[0].teeth <= 0 || r.terms[2].teeth <= 0)
      return false;
    // On its carrier a planet meshes with the sun as an external pair:
    // planet_rel = -(zs/zp) * (sun - carrier).
    const double zs = r.terms[0].teeth, zp = r.terms[2].teeth;
    r.terms[0].coefficient = zs / zp;
    r.terms[1].coefficient = -zs / zp;
    r.terms[2].coefficient = 1.0;
    return true;
  }
  default:
    return false;
  }
}

Relation MakeEpicyclic(RelationTerm sun, RelationTerm ring,
                       RelationTerm carrier, int teethSun, int teethRing,
                       int planetTeethSun, int planetTeethRing) {
  Relation r;
  r.kind = RelationKind::Epicyclic;
  r.planetTeethSun = planetTeethSun;
  r.planetTeethRing = planetTeethRing;
  r.mateA = r.mateB = 0;
  sun.teeth = teethSun;
  ring.teeth = teethRing;
  carrier.teeth = 0;
  for (RelationTerm* t : {&sun, &ring, &carrier})
    t->dof = MateDof::Rotation;
  r.terms = {std::move(sun), std::move(ring), std::move(carrier)};
  r.ratio = 1.0; // unused; never zero
  (void)DeriveFromTeeth(r);
  return r;
}

Relation MakePlanet(RelationTerm planet, RelationTerm sun, RelationTerm carrier,
                    int teethPlanet, int teethSun) {
  Relation r;
  r.kind = RelationKind::Planet;
  r.mateA = r.mateB = 0;
  planet.teeth = teethPlanet;
  sun.teeth = teethSun;
  carrier.teeth = 0;
  for (RelationTerm* t : {&sun, &carrier, &planet})
    t->dof = MateDof::Rotation;
  // The planet LAST: with the sun driven and nothing else, the walk holds
  // the carrier (the first open member) and solves the planet's spin.
  r.terms = {std::move(sun), std::move(carrier), std::move(planet)};
  r.ratio = 1.0;
  (void)DeriveFromTeeth(r);
  return r;
}

bool RelationTermHasTeeth(const Relation& r, size_t index) {
  if (r.kind == RelationKind::Epicyclic)
    return index == 0 || index == 1; // sun, ring
  if (r.kind == RelationKind::Planet)
    return index == 0 || index == 2; // sun, planet
  return false;
}

std::string RelationTermRole(const Relation& r, size_t index) {
  static const char* kEpicyclic[] = {"sun", "ring", "carrier"};
  static const char* kPlanet[] = {"sun", "carrier", "planet"};
  if (index < 3 && r.kind == RelationKind::Epicyclic)
    return kEpicyclic[index];
  if (index < 3 && r.kind == RelationKind::Planet)
    return kPlanet[index];
  static const char* kTwoInputs[] = {"x", "y", "driven"};
  if (index < 3 && r.TwoInputs())
    return kTwoInputs[index];
  return "term " + std::to_string(index + 1);
}

std::string RelationProblem(const AssemblyDocument& doc, const Relation& r,
                            const AssemblyResolver& asmById) {
  struct Side {
    std::string role;
    uint64_t mate;
    const std::vector<uint64_t>* path;
    MateDof dof;
  };
  std::vector<Side> sides;
  if (r.TwoInputs()) {
    const char* kind = DocumentIO::RelationKindToString(r.kind);
    if (r.terms.size() != 3)
      return std::string("a ") + kind +
             " relation has two inputs, x and y, and a driven mate";
    for (size_t i = 0; i < 3; i++) {
      const RelationTerm& t = r.terms[i];
      const std::string role = RelationTermRole(r, i);
      if (t.mate == 0)
        return "no " + role + " picked — a " + kind +
               " relation reads two mates that turn or slide and drives a "
               "third";
      if (!t.path.empty())
        return std::string("a ") + kind +
               " relation's members are this assembly's mates: one inside "
               "a flexible placement is not built for it";
      if (r.kind == RelationKind::Sum && i < 2 &&
          (!std::isfinite(t.coefficient) || t.coefficient == 0.0))
        return "input " + role +
               "'s ratio is zero; an input that counts for nothing is not "
               "an input — use a linear relation from the other";
      sides.push_back({role, t.mate, &t.path, t.dof});
    }
    if (r.kind == RelationKind::Table2D)
      if (std::string why = Table2DError(r.table2d); !why.empty())
        return why;
    if (r.kind == RelationKind::Table2D &&
        ((r.table2d.periodicX && r.terms[0].dof != MateDof::Rotation) ||
         (r.table2d.periodicY && r.terms[1].dof != MateDof::Rotation)))
      return "a periodic grid spans one turn, and that input slides";
  } else if (r.HasTerms()) {
    const bool fixed3 = r.kind != RelationKind::LinearN;
    if (fixed3 && r.terms.size() != 3)
      return std::string("an ") +
             (r.kind == RelationKind::Epicyclic
                  ? "epicyclic relation has three members: sun, ring and "
                    "carrier"
                  : "planet relation has three members: sun, carrier and "
                    "planet");
    if (r.terms.size() < 2)
      return "a linear_n relation needs at least two terms "
             "[{mate, dof, coefficient}, ...]";
    for (size_t i = 0; i < r.terms.size(); i++) {
      const RelationTerm& t = r.terms[i];
      const std::string role = RelationTermRole(r, i);
      if (t.mate == 0)
        return "no " + role + " picked — " +
               (r.kind == RelationKind::Epicyclic
                    ? "an epicyclic relation needs a sun, a ring and a "
                      "carrier, each a mate that turns"
                : r.kind == RelationKind::Planet
                    ? "a planet relation needs a planet, a sun and a carrier"
                    : "every term names a mate");
      if (!std::isfinite(t.coefficient) || t.coefficient == 0.0)
        return role + "'s coefficient is zero; a term that counts for "
                      "nothing is not a member — leave it out";
      if (fixed3 && RelationTermHasTeeth(r, i) && t.teeth <= 0)
        return "the " + role + "'s tooth count must be positive";
      if (r.kind == RelationKind::Epicyclic && i == 0 &&
          ((r.planetTeethSun > 0) != (r.planetTeethRing > 0) ||
           r.planetTeethSun < 0 || r.planetTeethRing < 0))
        return "a stepped planet has two tooth counts, the gear meshing the "
               "sun and the one meshing the ring, both whole numbers above "
               "zero";
      sides.push_back({role, t.mate, &t.path, t.dof});
    }
  } else {
    sides.push_back({"a", r.mateA, &r.mateAPath, r.dofA});
    if (r.kind != RelationKind::Click) // a click is ONE mate's DOF
      sides.push_back({"b", r.mateB, &r.mateBPath, r.dofB});
    if ((r.kind == RelationKind::Gear || r.kind == RelationKind::Chain) &&
        (r.teethA > 0 || r.teethB > 0) && (r.teethA <= 0 || r.teethB <= 0))
      return "a gear ratio from teeth needs both tooth counts (positive)";
    if (r.internal && r.kind != RelationKind::Gear)
      return "internal is a gear's: a gear meshing inside a ring";
  }
  if (r.kind != RelationKind::Epicyclic &&
      (r.planetTeethSun != 0 || r.planetTeethRing != 0))
    return "stepped planet teeth are an epicyclic's";
  for (size_t i = 0; i < sides.size(); i++) {
    const Side& s = sides[i];
    std::string why;
    const Mate* m = MateAtPath(doc, *s.path, s.mate, asmById, &why);
    if (m == nullptr)
      return s.role + ": " + why;
    if (!MateHasDof(m->type, s.dof))
      return MateWord(*m) + " has no " + DofWord(s.dof) + " for the " + s.role +
             " — pick a mate that " +
             (s.dof == MateDof::Rotation ? "turns (revolute or cylindrical)"
                                         : "slides (slider or cylindrical)");
    for (size_t k = 0; k < i; k++)
      if (sides[k].mate == s.mate && *sides[k].path == *s.path &&
          sides[k].dof == s.dof)
        return MateWord(*m) + " is both the " + sides[k].role + " and the " +
               s.role + " — each member is a " +
               (r.TwoInputs() ? "degree of freedom" : "mate") + " of its own";
  }
  return {};
}

bool IsDirected(const Relation& r) {
  switch (r.kind) {
  case RelationKind::Cam:
  case RelationKind::Contact:
  case RelationKind::Intermittent:
  case RelationKind::Sum:
  case RelationKind::Table2D:
    return true;
  default:
    return false;
  }
}

std::vector<DofNode> DirectedInputs(const Relation& r) {
  if (!IsDirected(r))
    return {};
  if (r.TwoInputs()) {
    std::vector<DofNode> out;
    for (size_t k = 0; k + 1 < r.terms.size(); k++)
      out.push_back({r.terms[k].mate, r.terms[k].dof});
    return out;
  }
  return {{r.mateA, r.dofA}};
}

std::vector<DofNode> DirectedOutputs(const Relation& r) {
  if (!IsDirected(r))
    return {};
  if (r.TwoInputs())
    return r.terms.empty() ? std::vector<DofNode>{}
                           : std::vector<DofNode>{
                                 {r.terms.back().mate, r.terms.back().dof}};
  std::vector<DofNode> out{{r.mateB, r.dofB}};
  if (r.kind == RelationKind::Contact && r.rollerMate != 0)
    out.push_back({r.rollerMate, MateDof::Rotation});
  return out;
}

std::string DriveCycle(const AssemblyDocument& asmDoc, const Relation& r) {
  if (!IsDirected(r))
    return {};
  // Nodes are (mate, dof); every relation an edge, labelled by it.
  using Node = std::pair<uint64_t, int>;
  const auto key = [](const DofNode& n) { return Node{n.mate, int(n.dof)}; };
  struct Edge {
    Node to;
    const Relation* via;
  };
  std::map<Node, std::vector<Edge>> out;
  for (const Relation& o : asmDoc.GetRelations()) {
    if (&o == &r || (r.id != 0 && o.id == r.id) ||
        asmDoc.RelationSuppressed(o.id))
      continue;
    if (IsDirected(o)) {
      for (const DofNode& f : DirectedInputs(o))
        for (const DofNode& t : DirectedOutputs(o))
          out[key(f)].push_back({key(t), &o});
    } else if (o.HasTerms()) {
      for (size_t i = 0; i < o.terms.size(); i++)
        for (size_t j = 0; j < o.terms.size(); j++)
          if (i != j)
            out[{o.terms[i].mate, int(o.terms[i].dof)}].push_back(
                {{o.terms[j].mate, int(o.terms[j].dof)}, &o});
    } else {
      const Node a{o.mateA, int(o.dofA)}, b{o.mateB, int(o.dofB)};
      if (!(a == b)) {
        out[a].push_back({b, &o});
        out[b].push_back({a, &o});
      }
    }
  }
  std::vector<Node> goals;
  for (const DofNode& n : DirectedInputs(r))
    goals.push_back(key(n));
  std::map<Node, std::pair<Node, const Relation*>> came;
  std::vector<Node> todo;
  for (const DofNode& n : DirectedOutputs(r))
    if (!came.count(key(n))) {
      came[key(n)] = {key(n), &r};
      todo.push_back(key(n));
    }
  const auto isGoal = [&](const Node& n) {
    return std::find(goals.begin(), goals.end(), n) != goals.end();
  };
  std::optional<Node> found;
  for (const Node& n : todo)
    if (isGoal(n))
      found = n;
  for (size_t i = 0; i < todo.size() && !found; i++)
    for (const Edge& e : out[todo[i]])
      if (!came.count(e.to)) {
        came[e.to] = {todo[i], e.via};
        todo.push_back(e.to);
        if (isGoal(e.to)) {
          found = e.to;
          break;
        }
      }
  if (!found)
    return {};
  const auto mateName = [&](Node n) {
    return "mate " + std::to_string(n.first) + "'s " +
           DocumentIO::MateDofToString(MateDof(n.second));
  };
  const std::string self =
      r.kind == RelationKind::Contact
          ? "this contact"
          : "this " + std::string(DocumentIO::RelationKindToString(r.kind));
  const auto relName = [&](const Relation* v) {
    if (v == &r && r.id == 0)
      return self;
    std::string s = "relation " + std::to_string(v->id) + " (" +
                    DocumentIO::RelationKindToString(v->kind);
    if (!v->name.empty())
      s += " '" + v->name + "'";
    return s + ")";
  };
  std::vector<std::string> steps;
  for (Node n = *found;;) {
    const auto& [prev, via] = came.at(n);
    steps.push_back(relName(via) + " moves " + mateName(n));
    if (prev == n)
      break;
    n = prev;
  }
  std::reverse(steps.begin(), steps.end());
  std::string chain;
  for (const std::string& st : steps)
    chain += (chain.empty() ? "" : ", then ") + st;
  std::string goalWord = "its input";
  if (r.kind == RelationKind::Contact)
    goalWord = "the cam's driver";
  else if (r.TwoInputs())
    for (size_t k = 0; k + 1 < r.terms.size(); k++)
      if (key({r.terms[k].mate, r.terms[k].dof}) == *found)
        goalWord = "its input " + RelationTermRole(r, k);
  const std::string lead =
      r.kind == RelationKind::Contact
          ? "this contact's follower would drive its own cam: "
          : self + " would drive its own input: ";
  return lead + chain + ", " + goalWord +
         ". A loop of drives has no order to solve in: remove one of them";
}

} // namespace assembly
