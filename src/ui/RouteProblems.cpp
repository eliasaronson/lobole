// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/RouteProblems.h"

#include "core/MeshCollide.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"

#include <algorithm>

namespace ui {

bool RouteProblemRead::Read(
    AppState& state, const std::vector<uint64_t>& ids,
    const std::function<double(const route::ProblemRoute&)>& marginMm,
    std::string* why) {
  const auto refuse = [&](const std::string& text) {
    if (why)
      *why = text;
    return false;
  };
  m_problem = {};
  m_leaves.reset();
  if (!state.assembly)
    return refuse("the active document is not an assembly");
  const AssemblyDocument& a = *state.assembly;
  const assembly::PartResolver parts = PartResolverFor(state);
  const assembly::AssemblyResolver subs = AssemblyResolverFor(state);
  // the definition alone: no run, no keys
  const auto definition = [](const Route& r) {
    Route d = r;
    d.solved = nullptr;
    d.settled = nullptr;
    d.recent.clear();
    d.error.clear();
    d.solvedKey = d.solvedFieldKey = d.writtenStamp = 0;
    return d;
  };
  for (const size_t k : route::SolveOrder(a.GetRoutes())) {
    const Route& r = a.GetRoutes()[k];
    if (std::find(ids.begin(), ids.end(), r.id) == ids.end())
      continue;
    route::ProblemRoute pr;
    pr.route = definition(r);
    std::string text;
    const auto section =
        route::ResolveSection(r, state.projectRouteTypes, &text);
    if (!section)
      return refuse("route '" + r.name + "': " + text);
    pr.section = *section;
    pr.res = route::Resolve(a, r, *section, parts, subs);
    if (!pr.res.error.empty())
      return refuse("route '" + r.name + "': " + pr.res.error);
    for (const RouteNode& n : r.nodes) {
      std::string path = std::to_string(n.at.occurrenceId);
      for (const uint64_t id : n.at.innerPath)
        path += "/" + std::to_string(id);
      const auto hit = assembly::ResolvePath(a, path, parts, subs);
      if (!hit)
        return refuse("route '" + r.name + "': " + hit.error());
      pr.holds.push_back(
          {n.at.occurrenceId, n.at.innerPath, hit->world, hit->mirrored});
    }
    m_problem.routes.push_back(std::move(pr));
  }
  double margin = 0.0;
  for (const route::ProblemRoute& r : m_problem.routes)
    margin = std::max(margin, marginMm(r));
  m_problem.region = route::ProblemRegion(m_problem.routes, margin);
  for (const size_t k : route::SolveOrder(a.GetRoutes())) {
    const Route& r = a.GetRoutes()[k];
    if (!r.solved || std::find(ids.begin(), ids.end(), r.id) != ids.end())
      continue;
    const route::Tube t = route::MakeTube(r, r.solved);
    // a pair may ask more than either's box shows: what the larger
    // clearance adds
    const double pad = r.clearanceMm.value_or(0.0);
    if (std::any_of(t.boxes.begin(), t.boxes.end(), [&](const route::Box& b) {
          return m_problem.region.Meets(b.Grown(pad));
        }))
      m_problem.others.push_back({definition(r), r.solved});
  }
  m_leaves = std::make_shared<route::Leaves>(a, parts, subs);
  if (!m_leaves->Error().empty())
    return refuse(m_leaves->Error());
  m_leaves->MeshOnCopies(std::make_shared<collide::ShapeCopies>(),
                         &m_problem.region);
  return true;
}

route::Problem RouteProblemRead::Finish() {
  if (m_leaves && !m_problem.region.Empty())
    m_problem.bodies = m_leaves->Take(m_problem.region)->Leaves();
  m_leaves.reset();
  return std::move(m_problem);
}

} // namespace ui
