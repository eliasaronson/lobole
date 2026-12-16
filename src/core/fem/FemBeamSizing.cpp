// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/fem/FemBeamSizing.h"

#include "core/fem/FemSolver.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#include <stdexcept>

namespace fem::beam {
namespace {

constexpr double kAtLimit = 1.0 + 1e-9;

// One round's solves, kept for what the next step is chosen by.
struct Solved {
  std::vector<StudyRuntime> runs;
  SizingReading reading;
};

bool SolveAll(const SizingProblem& p, Solved& out, std::string* error) {
  const auto fail = [&](std::string why) {
    if (error)
      *error = std::move(why);
    return false;
  };
  std::map<std::string, size_t> groupOf;
  for (size_t g = 0; g < p.groups.size(); g++)
    for (const std::string& m : p.groups[g].members)
      groupOf[m] = g;
  out = Solved{};
  out.runs.resize(p.studies.size());
  out.reading.worst.resize(p.groups.size());
  std::set<std::string> bent;
  for (size_t s = 0; s < p.studies.size(); s++) {
    const std::string name = p.studies[s].study.name;
    std::string err;
    if (!RunBeamStudy(p.studies[s], out.runs[s], &err))
      return fail("study '" + name + "': " + err);
    const StudyRun& run = *out.runs[s].beam;
    out.reading.massKg.push_back(run.model.MassKg());
    for (size_t c = 0; c < run.solution.cases.size(); c++) {
      const CaseResult& cr = run.solution.cases[c];
      const std::vector<MemberPeak> peaks = MemberPeaks(run.model, cr);
      for (size_t k = 0; k < peaks.size(); k++) {
        const ModelMember& m = run.model.members[k];
        const MemberRatios r = RatiosOf(m, peaks[k], run.limits[c]);
        if (!r.stress)
          return fail("'" + m.body +
                      "' has nothing to be judged by in study '" + name +
                      "': its material (" + m.material.name +
                      ") has no yield strength, and no allowable_mpa is "
                      "stated (set_study)");
        if (!r.buckling && peaks[k].axialMin < 0.0)
          bent.insert(m.body);
        const auto judge = [&](const char* kind, double ratio) {
          SizingVerdict v{s, cr.name, m.body, kind, ratio};
          if (const auto g = groupOf.find(m.body); g != groupOf.end())
            if (SizingVerdict& w = out.reading.worst[g->second];
                w.member.empty() || ratio > w.ratio)
              w = v;
          if (ratio > kAtLimit)
            out.reading.over.push_back(std::move(v));
        };
        judge("stress", *r.stress);
        if (r.buckling)
          judge("buckling", *r.buckling);
      }
    }
  }
  out.reading.notJudged.assign(bent.begin(), bent.end());
  for (const SizingTarget& t : p.targets) {
    SizingReading::Target row;
    try {
      const BeamQuantityReading v = ReadStudyQuantity(
          p.studies[t.study].study, out.runs[t.study], t.measure, p.symbols);
      row.value = v.value;
      row.caseName = v.detail.value("case", std::string());
    } catch (const std::exception& e) {
      return fail("requirement " + std::to_string(t.requirement) + ": " +
                  e.what());
    }
    const double slack = 1e-9 * std::abs(t.bound);
    row.met =
        t.atLeast ? row.value >= t.bound - slack : row.value <= t.bound + slack;
    out.reading.targets.push_back(std::move(row));
  }
  return true;
}

// Every member's strain energy in case `caseName` of a solved study ("" its
// only case, or every case's sum when the reading named none), by name.
std::map<std::string, double> EnergyIn(const StudyRun& run,
                                       const std::string& caseName) {
  std::map<std::string, double> out;
  for (const CaseResult& c : run.solution.cases) {
    if (!caseName.empty() && c.name != caseName)
      continue;
    const std::vector<MemberPeak> peaks = MemberPeaks(run.model, c);
    for (size_t k = 0; k < peaks.size(); k++)
      out[run.model.members[k].body] += peaks[k].strainEnergyMJ;
  }
  return out;
}

void SetSizes(SizingProblem& p, const std::vector<size_t>& rung) {
  std::map<std::string, const SizeStep*> size;
  for (size_t g = 0; g < p.groups.size(); g++)
    for (const std::string& m : p.groups[g].members)
      size[m] = &p.groups[g].ladder[rung[g]];
  for (StudyInputs& s : p.studies)
    for (MemberInput& m : s.part.members)
      if (const auto it = size.find(m.body); it != size.end()) {
        m.frame.outerDiameter = it->second->od;
        m.wall = it->second->wall;
      }
}

} // namespace

bool SizingReading::Met() const {
  return std::all_of(targets.begin(), targets.end(),
                     [](const Target& t) { return t.met; });
}

bool JudgeSizes(const SizingProblem& problem, SizingReading& out,
                std::string* error) {
  Solved solved;
  if (!SolveAll(problem, solved, error))
    return false;
  out = std::move(solved.reading);
  return true;
}

bool SizeMembers(SizingProblem p, const SizingControl& control,
                 SizingResult& out, std::string* error) {
  out = SizingResult{};
  out.rung.assign(p.groups.size(), 0);
  int steps = 0;
  std::map<std::string, size_t> groupOf;
  for (size_t g = 0; g < p.groups.size(); g++) {
    steps += static_cast<int>(p.groups[g].ladder.size()) - 1;
    for (const std::string& m : p.groups[g].members)
      groupOf[m] = g;
  }
  const int most = p.maxRounds > 0 ? p.maxRounds : steps + 1;
  const auto canStep = [&](size_t g) {
    return out.rung[g] + 1 < p.groups[g].ladder.size();
  };

  while (true) {
    if (control.cancelled && control.cancelled()) {
      out.stoppedBy = "cancelled";
      out.feasible = false;
      return true;
    }
    SetSizes(p, out.rung);
    Solved now;
    if (!SolveAll(p, now, error))
      return false;
    out.last = now.reading;
    if (out.rounds.empty())
      out.first = now.reading;
    SizingRound& round = out.rounds.emplace_back();
    for (const SizingVerdict& w : now.reading.worst)
      round.worstRatio = std::max(round.worstRatio, w.ratio);
    for (const SizingVerdict& v : now.reading.over)
      round.worstRatio = std::max(round.worstRatio, v.ratio);
    for (const SizingReading::Target& t : now.reading.targets)
      round.targets.push_back(t.value);
    if (control.progress)
      control.progress(static_cast<int>(out.rounds.size()), most);

    std::map<size_t, SizingMove> moves;
    const auto move = [&](size_t g, std::string kind, SizingVerdict because,
                          size_t target) {
      moves.try_emplace(g, SizingMove{g, out.rung[g], out.rung[g] + 1,
                                      std::move(kind), std::move(because),
                                      target});
    };
    if (now.reading.Holds()) {
      size_t unmet = 0;
      while (unmet < now.reading.targets.size() &&
             now.reading.targets[unmet].met)
        unmet++;
      if (unmet == now.reading.targets.size()) {
        out.feasible = true;
        out.stoppedBy = "holds";
        return true;
      }
      // The step that stiffens most for its mass. To first order the work
      // the loads do falls by U dA / A' when a member storing U goes from
      // area A to A' = A + dA, and the mass grows by rho L dA: the best is
      // the most energy per gram the group would then weigh.
      const SizingTarget& t = p.targets[unmet];
      const std::map<std::string, double> energy = EnergyIn(
          *now.runs[t.study].beam, now.reading.targets[unmet].caseName);
      const FrameModel& model = now.runs[t.study].beam->model;
      std::optional<size_t> best;
      double bestGain = 0.0;
      for (size_t g = 0; g < p.groups.size(); g++) {
        if (!canStep(g))
          continue;
        const SizeStep& next = p.groups[g].ladder[out.rung[g] + 1];
        const double area = Section::Tube(next.od, next.wall, 0.0).area;
        double stored = 0.0, mass = 0.0;
        for (const ModelMember& m : model.members)
          if (const auto it = groupOf.find(m.body);
              it != groupOf.end() && it->second == g) {
            stored += energy.at(m.body);
            mass += area * m.pathLength * m.material.densityKgM3;
          }
        // A material with no density is ranked by volume.
        const double gain = mass > 0.0 ? stored / mass : stored;
        if (gain > bestGain) {
          bestGain = gain;
          best = g;
        }
      }
      if (best)
        move(*best, "stiffness", {}, unmet);
    } else {
      std::vector<SizingVerdict> stuck;
      std::map<size_t, SizingVerdict> need; // per group, its worst
      for (const SizingVerdict& v : now.reading.over) {
        const auto it = groupOf.find(v.member);
        if (it == groupOf.end() || !canStep(it->second)) {
          stuck.push_back(v);
          continue;
        }
        SizingVerdict& n = need[it->second];
        if (n.member.empty() || v.ratio > n.ratio)
          n = v;
      }
      for (const auto& [g, v] : need)
        move(g, v.kind, v, 0);
      // Only what cannot step is over: the neighbour at one of its joints
      // that carries most there steps in its place.
      if (moves.empty())
        for (const SizingVerdict& v : stuck) {
          const StudyRun& run = *now.runs[v.study].beam;
          const std::map<std::string, double> energy =
              EnergyIn(run, v.caseName);
          std::map<size_t, double> beside;
          for (const ModelJoint& j : run.model.joints) {
            const std::string& a = run.model.members[j.joint.a].body;
            const std::string& b = run.model.members[j.joint.b].body;
            if (a != v.member && b != v.member)
              continue;
            const std::string& other = a == v.member ? b : a;
            if (const auto it = groupOf.find(other);
                it != groupOf.end() && canStep(it->second))
              beside[it->second] =
                  std::max(beside[it->second], energy.at(other));
          }
          const auto best = std::max_element(
              beside.begin(), beside.end(),
              [](const auto& x, const auto& y) { return x.second < y.second; });
          if (best != beside.end())
            move(best->first, "relief", v, 0);
        }
    }
    if (moves.empty()) {
      out.stoppedBy = "ladders";
      return true;
    }
    if (static_cast<int>(out.rounds.size()) >= most) {
      out.stoppedBy = "max_rounds";
      return true;
    }
    for (auto& [g, m] : moves) {
      out.rung[g] = m.to;
      round.moves.push_back(std::move(m));
    }
  }
}

} // namespace fem::beam
