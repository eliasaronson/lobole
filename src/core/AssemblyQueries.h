// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "core/AssemblySolve.h"
#include "core/Feature.h"

#include <glm/glm.hpp>

#include <cstdint>
#include <string>
#include <vector>

// Questions put to the LEAVES of an assembly tree: which parts of one named
// side clash with which of another
// (docs/inspect/README.md#leaf-pairs-of-two-named-sides). The tree is the
// flattened one (assembly::Flatten), each leaf at its solved placement; the
// RPCs in src/remote/RemoteContact.cpp run the pairs on the sweep's workers.

namespace asmquery {

// A visible part at the end of its chain, its bodies placed in the world,
// labelled and referred to as the interference sweep labels and refers to
// one: a top-level occurrence by its name and id, one inside a
// sub-assembly by its path of names ("Unit/Pod") and id chain ("2/17").
struct Leaf {
  std::vector<uint64_t> chain;
  std::string label;
  std::vector<Body> bodies; // world-placed; a derived ghost left out
  glm::dvec3 lo{0.0}, hi{0.0};
  bool bounded = false; // false: no box (no valid shape), pairs with nothing
};

// Every visible leaf with matter, in the flattened order.
std::vector<Leaf> Leaves(const std::vector<assembly::FlatInstance>& flat);

// The leaves under `chain`: the leaf it names, or every leaf of the
// sub-assembly it names, at any depth.
std::vector<size_t> Under(const std::vector<Leaf>& leaves,
                          const std::vector<uint64_t>& chain);

// The gap between two leaves' boxes, 0 when they meet; infinite when
// either has none.
double BoxGap(const Leaf& a, const Leaf& b);

// The pairs of a leaf of `as` and a leaf of `bs` whose boxes come within
// `gap`, nearest box first (ties in the order given); `boxCleared` counts
// the rest. A leaf in both lists is never paired with itself.
struct Pair {
  size_t a = 0, b = 0; // into the leaves
  double boxGap = 0.0;
};
std::vector<Pair> PairsWithin(const std::vector<Leaf>& leaves,
                              const std::vector<size_t>& as,
                              const std::vector<size_t>& bs, double gap,
                              size_t& boxCleared);

} // namespace asmquery
