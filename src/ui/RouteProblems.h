// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// The routes of the assembly in front as a routing problem
// (docs/assemblies/routing.md#a-problem-as-a-file): what core/RouteProblem.h
// solves without the project.

#include "core/RouteProblem.h"

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace ui {

struct AppState;

// A problem read off the documents, its bodies not fetched yet: Read on the
// main thread, Finish on any (the bodies not meshed before are meshed from
// copies made at Read).
class RouteProblemRead {
public:
  // `routes` (ids; every one of the active assembly, solvable where the
  // parts stand) with every body their solves read and every one within
  // `marginMm` (the most any of them answers) of the box round each route's
  // nodes, and the assembly's
  // other routes' runs near. False with `why`.
  bool Read(AppState& state, const std::vector<uint64_t>& routes,
            const std::function<double(const route::ProblemRoute&)>& marginMm,
            std::string* why);
  route::Problem Finish();

private:
  route::Problem m_problem;
  std::shared_ptr<route::Leaves> m_leaves;
};

} // namespace ui
