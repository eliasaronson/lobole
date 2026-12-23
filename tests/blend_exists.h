// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// The scoreboard's own answer to "is there a rolling-ball blend here?"
// (docs/modeling/README.md#the-blend-scoreboard), worked out from the solid
// with no blend builder: the geometric class of an edge set, and whether a
// ball of radius r rolls along it. Closed form, for planes and cylinders
// only; everything else is Unknown.

#include <TopoDS_Shape.hxx>

#include <string>
#include <vector>

namespace blendscore {

enum class Exists { Yes, No, Unknown };
const char* ExistsName(Exists e);

struct Decision {
  // "<supports> <convexity> <kind>[ <what stops v1>]", e.g.
  // "cylinder+plane convex rim", "plane concave edge overflow".
  std::string cls;
  // The set is of a class stage 1's solver takes
  // (docs/plans/blend-solver.md), and shown to be: every contact curve
  // followed, none leaving its face. So it is the closed form's Yes, and a
  // set of the right surfaces that could not be decided does not count.
  bool v1 = false;
  Exists exists = Exists::Unknown;
  std::string why; // of a No or an Unknown
};

// The decision for a Fillet of radius `r` on `picked` (edge indices of
// `solid`), whose contours, tangent chains included, are `contours` as the
// builder walks them; empty, where it took the edges into none, they are walked
// here.
Decision Decide(const TopoDS_Shape& solid, const std::vector<int>& picked,
                const std::vector<std::vector<int>>& contours, double r);

} // namespace blendscore
