// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/AssemblyQueries.h"

#include "core/Document.h"
#include "core/Measure.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace asmquery {

void Bound(Leaf& leaf) {
  leaf.bounded =
      Measure::WorldBounds(leaf.bodies, glm::dmat4(1.0), leaf.lo, leaf.hi);
}

std::vector<Leaf> Leaves(const std::vector<assembly::FlatInstance>& flat,
                         bool bounds) {
  std::vector<Leaf> out;
  for (const assembly::FlatInstance& inst : flat) {
    if (!inst.visible || inst.part == nullptr)
      continue;
    Leaf leaf;
    for (const Body& b : inst.part->GetBodies()) {
      if (b.reference)
        continue; // a derived ghost is not the occurrence's matter
      leaf.bodies.push_back(PlacedBody(b, inst.world));
    }
    if (leaf.bodies.empty())
      continue;
    leaf.chain.push_back(inst.rootOccurrenceId);
    leaf.chain.insert(leaf.chain.end(), inst.innerIds.begin(),
                      inst.innerIds.end());
    // The sweep's label: a top-level occurrence's name, else the path of
    // names down to the leaf.
    for (const assembly::FlatInstance::Level& l : inst.levels)
      leaf.label += (leaf.label.empty() ? "" : "/") + l.name;
    leaf.label += (leaf.label.empty() ? "" : "/") + inst.name;
    if (bounds)
      Bound(leaf);
    out.push_back(std::move(leaf));
  }
  return out;
}

std::vector<size_t> Under(const std::vector<Leaf>& leaves,
                          const std::vector<uint64_t>& chain) {
  std::vector<size_t> out;
  for (size_t i = 0; i < leaves.size(); ++i)
    if (leaves[i].chain.size() >= chain.size() &&
        std::equal(chain.begin(), chain.end(), leaves[i].chain.begin()))
      out.push_back(i);
  return out;
}

double BoxGap(const Leaf& a, const Leaf& b) {
  if (!a.bounded || !b.bounded)
    return std::numeric_limits<double>::infinity();
  const glm::dvec3 d =
      glm::max(glm::max(a.lo - b.hi, b.lo - a.hi), glm::dvec3(0.0));
  return glm::length(d);
}

std::vector<Pair> PairsWithin(const std::vector<Leaf>& leaves,
                              const std::vector<size_t>& as,
                              const std::vector<size_t>& bs, double gap,
                              size_t& boxCleared) {
  std::vector<Pair> out;
  boxCleared = 0;
  for (size_t x : as)
    for (size_t y : bs) {
      if (x == y)
        continue;
      const double g = BoxGap(leaves[x], leaves[y]);
      if (!(g <= gap)) {
        boxCleared++;
        continue;
      }
      out.push_back({x, y, g});
    }
  std::stable_sort(out.begin(), out.end(), [](const Pair& p, const Pair& q) {
    return p.boxGap < q.boxGap;
  });
  return out;
}

Reach Distance(const Leaf& a, const Leaf& b, bool exact, double cutoff) {
  Reach r;
  // The meshes first, either way: a mode-exact pair they put past the
  // cut-off needs no exact distance.
  double best = std::numeric_limits<double>::infinity(), bestTol = 0.0;
  bool any = false;
  for (const Body& x : a.bodies)
    for (const Body& y : b.bodies) {
      if (x.shape.GetShape().IsNull() || y.shape.GetShape().IsNull())
        continue;
      // Pruned at the cut-off plus this pair's own deflections (a mesh
      // distance under that may be within), and at the best so far (a
      // hair past it, as Measure::MeshGap asks).
      double below = best * (1.0 + 1e-9) + 1e-12;
      const auto ma = collide::Find(x.shape), mb = collide::Find(y.shape);
      if (std::isfinite(cutoff) && ma && mb)
        below = std::min(below, cutoff + ma->Deflection() + mb->Deflection() +
                                    1e-9 * (1.0 + cutoff));
      const collide::Gap g = collide::Distance(x.shape, glm::dmat4(1.0),
                                               y.shape, glm::dmat4(1.0), below);
      if (!g.known)
        continue;
      any = true;
      if (g.distance < best) {
        best = g.distance;
        bestTol = g.tolerance;
      }
    }
  if (!any)
    return r;
  if (!exact || !std::isfinite(best)) {
    r.known = true;
    r.distance = best;
    r.tolerance = exact ? 0.0 : bestTol;
    return r;
  }
  const Measure::Target ta{&a.bodies, glm::dmat4(1.0), {}};
  const Measure::Target tb{&b.bodies, glm::dmat4(1.0), {}};
  if (const auto d =
          Measure::DistanceBetween(ta, tb, Measure::DistanceKind::Minimum)) {
    r.known = true;
    r.distance = d->distance;
  }
  return r;
}

} // namespace asmquery
