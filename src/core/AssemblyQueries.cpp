// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/AssemblyQueries.h"

#include "core/Document.h"
#include "core/Measure.h"

#include <algorithm>
#include <limits>

namespace asmquery {

std::vector<Leaf> Leaves(const std::vector<assembly::FlatInstance>& flat) {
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
    leaf.bounded =
        Measure::WorldBounds(leaf.bodies, glm::dmat4(1.0), leaf.lo, leaf.hi);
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

} // namespace asmquery
