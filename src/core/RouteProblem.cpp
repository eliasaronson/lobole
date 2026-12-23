// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/RouteProblem.h"

#include "core/InputHash.h"

#include <algorithm>

namespace route {

glm::dvec3 NodeHold::ToWorld(glm::dvec3 p) const {
  // as Resolve places a via
  if (mirrored)
    p.y = -p.y;
  return glm::dvec3(world * glm::dvec4(p, 1.0));
}

glm::dvec3 NodeHold::ToPart(const glm::dvec3& p) const {
  glm::dvec3 q(glm::inverse(world) * glm::dvec4(p, 1.0));
  if (mirrored)
    q.y = -q.y;
  return q;
}

Reach ProblemRegion(const std::vector<ProblemRoute>& routes, double marginMm) {
  Reach out;
  for (const ProblemRoute& r : routes) {
    const Reach reads = BlindReads(r.route, r.section, r.res);
    out.boxes.insert(out.boxes.end(), reads.boxes.begin(), reads.boxes.end());
    if (marginMm > 0.0) {
      Box b;
      for (const ResolvedNode& n : r.res.nodes)
        b.Add(n.at);
      out.boxes.push_back(b.Grown(marginMm));
    }
  }
  return out;
}

namespace {

// Whether each box of `reads` lies in one of `region`'s.
bool Covers(const Reach& region, const Reach& reads) {
  return std::all_of(reads.boxes.begin(), reads.boxes.end(), [&](const Box& b) {
    return std::any_of(region.boxes.begin(), region.boxes.end(),
                       [&](const Box& r) {
                         return glm::all(glm::lessThanEqual(r.lo, b.lo)) &&
                                glm::all(glm::greaterThanEqual(r.hi, b.hi));
                       });
  });
}

} // namespace

std::shared_ptr<const Solved>
SolveProblem(const Problem& p, size_t i,
             const std::vector<std::shared_ptr<const Solved>>& solved,
             std::string* why) {
  return SolveProblemRoute(p, p.routes[i], i, solved, why);
}

std::shared_ptr<const Solved>
SolveProblemRoute(const Problem& p, const ProblemRoute& r, size_t i,
                  const std::vector<std::shared_ptr<const Solved>>& solved,
                  std::string* why, std::shared_ptr<const Field>* field) {
  // The runs before it, in solve order.
  std::vector<const Route*> all{&r.route};
  std::vector<std::shared_ptr<const Solved>> runs{nullptr};
  for (const Problem::Other& o : p.others) {
    all.push_back(&o.route);
    runs.push_back(o.run);
  }
  for (size_t k = 0; k < p.routes.size() && k < solved.size(); k++)
    if (k != i) {
      all.push_back(&p.routes[k].route);
      runs.push_back(solved[k]);
    }
  std::vector<Tube> before;
  if (r.route.clearanceMm)
    for (const size_t k : SolveOrder(all)) {
      if (k == 0)
        break;
      if (runs[k])
        before.push_back(MakeTube(*all[k], runs[k]));
    }
  bool outside = false;
  const auto run = BuildAround(
      r.route, r.section, r.res, why,
      [&](const Reach& reads) -> std::shared_ptr<const Field> {
        if (!Covers(p.region, reads)) {
          outside = true;
          return nullptr;
        }
        std::vector<FieldLeaf> leaves;
        for (const size_t l : Meeting(p.bodies, reads))
          leaves.push_back(p.bodies[l]);
        uint64_t key = 0;
        auto all = WithTubes(std::make_shared<const Field>(std::move(leaves)),
                             TubeLeaves(r.route, r.res.nodes, SizeOf(r.section),
                                        before, reads, &key));
        if (field)
          *field = all;
        return all;
      });
  if (outside) {
    if (why)
      *why = "the solve of route '" + r.route.name +
             "' reads outside the region the problem holds the bodies of";
    return nullptr;
  }
  return run;
}

std::vector<ProblemRun> SolveProblem(const Problem& p) {
  std::vector<ProblemRun> out(p.routes.size());
  std::vector<std::shared_ptr<const Solved>> solved(p.routes.size());
  std::vector<const Route*> order;
  for (const ProblemRoute& r : p.routes)
    order.push_back(&r.route);
  for (const size_t i : SolveOrder(order)) {
    out[i].run = SolveProblem(p, i, solved, &out[i].why);
    solved[i] = out[i].run;
  }
  return out;
}

uint64_t RunDigest(const Solved& s) {
  inputhash::Hasher h;
  const auto vec = [&](const glm::dvec3& v) {
    for (int k = 0; k < 3; k++)
      h.F64(v[k]);
  };
  h.F64(s.lengthMm);
  h.F64(s.minRadiusMm);
  for (const Solved::Branch& b : s.branches) {
    h.U64(b.samples.size());
    for (const glm::dvec3& q : b.samples)
      vec(q);
    for (const glm::dvec3& q : b.hermitePoints)
      vec(q);
    for (const glm::dvec3& q : b.hermiteTangents)
      vec(q);
  }
  h.U64(s.steered.size());
  for (const Check& c : s.checks) {
    h.Str(c.name);
    h.Str(c.status);
    h.Str(c.note);
    h.F64(c.value);
    h.F64(c.limit);
  }
  return h.Digest();
}

} // namespace route
