// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "remote/RemoteBeamSizing.h"

#include "core/Document.h"
#include "core/Requirements.h"
#include "core/features/PipeFeature.h"
#include "core/fem/FemBeamSizing.h"
#include "core/fem/SimDocument.h"
#include "core/fem/SimStudy.h"
#include "core/io/Serialization.h"
#include "core/tube/Rules.h"
#include "remote/RemoteHelpers.h"
#include "remote/RemoteProject.h"
#include "remote/RemoteRequirements.h"
#include "remote/RemoteSimulation.h"
#include "remote/results/SimulationResults.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/BackgroundJobs.h"
#include "ui/DerivedActions.h"
#include "ui/DocumentSlots.h"
#include "ui/SimRunActions.h"
#include "ui/VariableActions.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <deque>
#include <map>
#include <mutex>
#include <set>
#include <stdexcept>
#include <thread>

using nlohmann::json;

namespace remote {
namespace {

namespace beam = fem::beam;

constexpr const char* kKind = "size_members";

std::atomic<int> g_holdMs{-1};
int HoldMs() {
  int ms = g_holdMs.load();
  if (ms < 0) {
    const char* env = std::getenv("LOBOLE_TEST_SIZING_MS");
    ms = env ? std::max(0, std::atoi(env)) : 0;
    g_holdMs.store(ms);
  }
  return ms;
}

// A Pipe the sizes are set on, and the group that sizes it.
struct PlannedPipe {
  uint64_t part = 0, feature = 0;
  size_t group = 0;
  double od = 0.0, wall = 0.0; // as planned from, so an edit since shows
};

struct PlannedStudy {
  uint64_t simSlot = 0, study = 0, part = 0;
  std::string simulation;
};

struct SizingPlan {
  beam::SizingProblem problem;
  std::vector<PlannedStudy> studies; // beside problem.studies
  std::vector<PlannedPipe> pipes;
  std::vector<std::string> targetNames; // beside problem.targets
  bool apply = false;
};

// One body of one studied part.
struct MemberRef {
  size_t study = 0;
  const beam::MemberInput* in = nullptr;
};

void RefuseKeys(const json& j, std::initializer_list<const char*> takes,
                const std::string& what) {
  for (const auto& [key, v] : j.items())
    if (std::none_of(takes.begin(), takes.end(),
                     [&](const char* k) { return key == k; })) {
      std::string list;
      for (const char* k : takes)
        list += (list.empty() ? "" : ", ") + std::string(k);
      throw std::runtime_error(what + " does not take `" + key +
                               "`: it takes " + list);
    }
}

std::vector<std::string> Names(const json& v, const std::string& what) {
  if (!v.is_array() || v.empty())
    throw std::runtime_error(what + " is a non-empty list of names, not " +
                             v.dump());
  std::vector<std::string> out;
  for (const json& n : v) {
    if (!n.is_string())
      throw std::runtime_error(what + " holds names, not " + n.dump());
    out.push_back(n.get<std::string>());
  }
  return out;
}

void ReadStudies(ui::AppState& state, const RpcParams& p, SizingPlan& plan) {
  const json& list = p.at("studies");
  if (!list.is_array() || list.empty())
    throw std::runtime_error(
        "studies is a non-empty list of beam studies, each an id in the "
        "simulation in front or {simulation, study}");
  for (const json& e : list) {
    json where = json::object();
    json id = e;
    if (e.is_object()) {
      RefuseKeys(e, {"simulation", "study"}, "an entry of studies");
      if (!e.contains("study"))
        throw std::runtime_error("an entry of studies is an id or "
                                 "{simulation, study}; got " +
                                 e.dump());
      id = e.at("study");
      if (e.contains("simulation"))
        where["simulation"] = e.at("simulation");
    }
    if (!id.is_number_unsigned())
      throw std::runtime_error("a study is named by its id, not " + id.dump());
    PlannedStudy s;
    s.study = id.get<uint64_t>();
    s.simSlot = SimulationSlotFor(state, RpcParams{where});
    if (s.simSlot == 0)
      throw std::runtime_error("the part in front has no simulation; name "
                               "one: {simulation, study}");
    const fem::SimDocument* sim = ui::SimBySlotId(state, s.simSlot);
    s.simulation = state.parts[*ui::SlotIndexById(state, s.simSlot)].name;
    const std::string named =
        "study " + std::to_string(s.study) + " of '" + s.simulation + "'";
    const fem::Study* study = sim->FindStudy(s.study);
    if (study == nullptr) {
      std::vector<std::string> have;
      for (const fem::Study& x : sim->GetStudies())
        have.push_back(std::to_string(x.id) + " '" + x.name + "'");
      throw std::runtime_error("'" + s.simulation + "' has no study " +
                               std::to_string(s.study) +
                               "; it has: " + KnownList(have));
    }
    for (const PlannedStudy& have : plan.studies)
      if (have.simSlot == s.simSlot && have.study == s.study)
        throw std::runtime_error(named + " is listed twice");
    if (!study->IsBeam())
      throw std::runtime_error(named + " is a solid study, and size_members "
                                       "sizes by beam studies (set_study "
                                       "model: beam)");
    if (fem::EffectiveSolver(*study) == fem::Solver::Calculix)
      throw std::runtime_error(named +
                               " solves on CalculiX, an external program run "
                               "again each round; set its solver: auto to size "
                               "by it, and check the result on CalculiX after");
    if (sim->Subject().configuration != 0)
      throw std::runtime_error(
          named + " analyses one configuration of its part, and the sizes are "
                  "set on the part's own Pipes: make the simulation analyse "
                  "the part itself (set_simulation configuration)");
    s.part = sim->Subject().docId;
    std::string why;
    beam::StudyInputs in;
    if (!fem::GatherSimBeamStudy(ui::SimContextFor(state, *sim), s.study, in,
                                 &why))
      throw std::runtime_error(named + ": " + why);
    // MembersOfPart puts every body of a Pipe on the Pipe's own path, so a
    // mirrored or patterned copy would be sized where it is not.
    std::map<uint64_t, const beam::MemberInput*> seed;
    for (const beam::MemberInput& m : in.part.members)
      if (const auto [it, first] = seed.try_emplace(m.pipe, &m); !first)
        throw std::runtime_error(
            named + ": '" + it->second->body + "' and '" + m.body +
            "' are one Pipe's bodies (a mirror or a pattern), and the beam "
            "model puts both on that Pipe's own path: give each its own Pipe "
            "and name them together in `groups`");
    plan.problem.studies.push_back(std::move(in));
    plan.studies.push_back(std::move(s));
  }
}

// Union-find over the members' names.
struct Joined {
  std::map<std::string, std::string> up;
  std::string Root(std::string n) {
    up.try_emplace(n, n);
    while (up.at(n) != n)
      n = up.at(n);
    return n;
  }
  void Join(const std::string& a, const std::string& b) {
    up[Root(b)] = Root(a);
  }
};

std::string Quoted(const std::vector<std::string>& names) {
  std::string out;
  for (const std::string& n : names)
    out += (out.empty() ? "'" : ", '") + n + "'";
  return out;
}

double Area(double od, double wall) {
  return beam::Section::Tube(od, wall, 0.0).area;
}
double Inertia(double od, double wall) {
  return beam::Section::Tube(od, wall, 0.0).inertia;
}
bool Stronger(double od, double wall, double thanOd, double thanWall) {
  return Area(od, wall) > Area(thanOd, thanWall) * (1.0 + 1e-9) &&
         Inertia(od, wall) > Inertia(thanOd, thanWall) * (1.0 + 1e-9);
}

void ReadGroups(const RpcParams& p, SizingPlan& plan) {
  // Every member by name, and the bodies of each Pipe.
  std::map<std::string, std::vector<MemberRef>> members;
  std::vector<std::string> order;
  std::map<std::pair<uint64_t, uint64_t>, std::vector<std::string>> byPipe;
  std::map<std::string, std::set<std::string>> byPipeName;
  for (size_t s = 0; s < plan.problem.studies.size(); s++)
    for (const beam::MemberInput& m : plan.problem.studies[s].part.members) {
      if (!members.contains(m.body))
        order.push_back(m.body);
      members[m.body].push_back({s, &m});
      byPipe[{plan.studies[s].part, m.pipe}].push_back(m.body);
      byPipeName[m.frame.name].insert(m.body);
    }
  // A name in the request: a body, else every body of the Pipes so called.
  const auto resolve = [&](const std::string& name, const std::string& where) {
    if (members.contains(name))
      return std::vector<std::string>{name};
    const auto it = byPipeName.find(name);
    if (it == byPipeName.end())
      throw std::runtime_error(where + ": no member is called '" + name +
                               "'; the members are " +
                               KnownList(order, order.size()));
    return std::vector<std::string>(it->second.begin(), it->second.end());
  };

  // One Pipe's bodies are one tube size, and so are the groups asked for.
  Joined joined;
  for (const auto& [pipe, bodies] : byPipe)
    for (const std::string& b : bodies)
      joined.Join(bodies.front(), b);
  if (p.contains("groups")) {
    const json& groups = p.at("groups");
    if (!groups.is_array())
      throw std::runtime_error(
          "groups is a list of lists of member names, sized together");
    std::map<std::string, size_t> in;
    for (size_t g = 0; g < groups.size(); g++) {
      const std::string where = "groups[" + std::to_string(g) + "]";
      std::string first;
      for (const std::string& n : Names(groups[g], where))
        for (const std::string& b : resolve(n, where)) {
          if (const auto [it, fresh] = in.try_emplace(b, g);
              !fresh && it->second != g)
            throw std::runtime_error("'" + b + "' is in two groups");
          if (first.empty())
            first = b;
          joined.Join(first, b);
        }
    }
  }
  std::map<std::string, size_t> groupOfRoot;
  std::vector<beam::SizingGroup>& out = plan.problem.groups;
  for (const std::string& name : order) {
    const auto [it, fresh] =
        groupOfRoot.try_emplace(joined.Root(name), out.size());
    if (fresh)
      out.emplace_back();
    out[it->second].members.push_back(name);
  }

  // The ladders asked for, by group.
  std::vector<std::optional<std::vector<std::string>>> asked(out.size());
  if (p.contains("ladders")) {
    const json& ladders = p.at("ladders");
    if (!ladders.is_array())
      throw std::runtime_error(
          "ladders is a list of {members: [names], sizes: [designations, "
          "smallest first]}");
    for (size_t l = 0; l < ladders.size(); l++) {
      const std::string where = "ladders[" + std::to_string(l) + "]";
      const json& e = ladders[l];
      if (!e.is_object() || !e.contains("members") || !e.contains("sizes"))
        throw std::runtime_error(where + " is {members, sizes}; got " +
                                 e.dump());
      RefuseKeys(e, {"members", "sizes"}, where);
      const std::vector<std::string> sizes =
          Names(e.at("sizes"), where + " sizes");
      std::set<size_t> mine;
      for (const std::string& n : Names(e.at("members"), where + " members"))
        for (const std::string& b : resolve(n, where))
          mine.insert(groupOfRoot.at(joined.Root(b)));
      for (const size_t g : mine) {
        if (asked[g])
          throw std::runtime_error(Quoted(out[g].members) +
                                   " has two ladders: members sized together "
                                   "take one");
        asked[g] = sizes;
      }
    }
  }

  for (size_t g = 0; g < out.size(); g++) {
    beam::SizingGroup& group = out[g];
    const std::string who = Quoted(group.members);
    const beam::MemberInput& first = *members.at(group.members.front())[0].in;
    const double od = first.frame.outerDiameter, wall = first.wall;
    double tightest = 0.0; // the members' tightest bend, 0 for none
    std::string expr;
    std::set<std::pair<uint64_t, uint64_t>> pipes;
    for (const std::string& name : group.members)
      for (const MemberRef& r : members.at(name)) {
        const beam::MemberInput& m = *r.in;
        if (std::abs(m.frame.outerDiameter - od) > 1e-9 ||
            std::abs(m.wall - wall) > 1e-9)
          throw std::runtime_error(
              "'" + first.body + "' is " + tube::Designation(od, wall) +
              " and '" + m.body + "' in '" + plan.studies[r.study].simulation +
              "' is " + tube::Designation(m.frame.outerDiameter, m.wall) +
              ": members sized together start from one size");
        if (m.stock != first.stock)
          throw std::runtime_error("'" + first.body + "' is of " + first.stock +
                                   " and '" + m.body + "' of " + m.stock +
                                   ": members sized together are one material");
        for (const tube::Bend& b : m.frame.bends)
          if (b.radius > 0.0 && (tightest == 0.0 || b.radius < tightest))
            tightest = b.radius;
        if (!m.odExpr.empty() || !m.wallExpr.empty())
          expr = m.frame.name;
        if (pipes.insert({plan.studies[r.study].part, m.pipe}).second)
          plan.pipes.push_back({plan.studies[r.study].part, m.pipe, g,
                                m.frame.outerDiameter, m.wall});
      }
    group.ladder.push_back({tube::Designation(od, wall), od, wall});
    const std::vector<std::string> sizes =
        asked[g] ? *asked[g] : tube::SizesFor(first.stock);
    if (sizes.empty())
      throw std::runtime_error(
          who + ": no tube of '" + first.stock +
          "' is stocked (tube sizes are kept for " +
          KnownList(tube::Materials(), tube::Materials().size()) +
          "); set the body's material to one of them");
    std::optional<tube::Size> before;
    for (const std::string& d : sizes) {
      std::string why;
      const std::optional<tube::Size> size =
          tube::LookupSize(first.stock, d, &why);
      if (!size)
        throw std::runtime_error(who + ": " + why);
      if (asked[g] && before &&
          !Stronger(size->outerDiameter, size->wallThickness,
                    before->outerDiameter, before->wallThickness))
        throw std::runtime_error(
            who +
            ": a ladder goes up, each size larger than the one before "
            "in area and in second moment, and " +
            size->designation + " is not larger than " + before->designation);
      before = size;
      // What is not stronger than it has is below it: a member never steps
      // down.
      const beam::SizeStep& top = group.ladder.back();
      if (!Stronger(size->outerDiameter, size->wallThickness, top.od, top.wall))
        continue;
      const double needs = tube::MinBendRadius(first.stock, size->outerDiameter,
                                               size->wallThickness);
      if (tightest > 0.0 && tightest < needs - 1e-9) {
        if (asked[g])
          throw std::runtime_error(
              who + ": " + size->designation + " is bent no tighter than " +
              std::to_string(needs) + " mm (centreline), and a bend here is " +
              std::to_string(tightest) + " mm");
        continue;
      }
      group.ladder.push_back(
          {size->designation, size->outerDiameter, size->wallThickness});
    }
    if (group.ladder.size() > 1 && !expr.empty())
      throw std::runtime_error(
          "'" + expr +
          "' takes its size from an expression, which a step up its ladder "
          "would overwrite: give it a ladder of its present size alone (" +
          group.ladder.front().designation + "), or set its size as a number");
  }
}

void ReadTargets(ui::AppState& state, const RpcParams& p, SizingPlan& plan) {
  if (!p.contains("stiffness"))
    return;
  const json& list = p.at("stiffness");
  if (!list.is_array())
    throw std::runtime_error("stiffness is a list of requirement ids");
  for (const json& id : list) {
    const auto at = std::find_if(
        state.requirements.begin(), state.requirements.end(),
        [&](const req::Requirement& r) {
          return id.is_number_unsigned() && r.id == id.get<uint64_t>();
        });
    if (at == state.requirements.end())
      throw std::runtime_error("stiffness: no requirement " + id.dump() +
                               " (list_requirements has them)");
    const req::Requirement& r = *at;
    const std::string named =
        "requirement " + std::to_string(r.id) + " '" + r.name + "'";
    const std::string q = r.measure.value("quantity", std::string());
    const bool atLeast = q == "torsional_stiffness";
    if (r.Kind() != "study_result" ||
        (!atLeast && q != "max_displacement" && q != "displacement_at") ||
        r.bound.kind != (atLeast ? "at_least" : "at_most"))
      throw std::runtime_error(
          "stiffness: " + named +
          " is not a stiffness: it takes study_result requirements on "
          "torsional_stiffness (at_least), max_displacement or "
          "displacement_at (at_most)");
    for (const beam::SizingTarget& have : plan.problem.targets)
      if (have.requirement == r.id)
        throw std::runtime_error("stiffness: " + named + " is listed twice");
    beam::SizingTarget t;
    t.requirement = r.id;
    t.measure = r.measure;
    t.atLeast = atLeast;
    const uint64_t sid = r.measure.at("study").get<uint64_t>();
    size_t found = 0;
    for (size_t s = 0; s < plan.studies.size(); s++)
      if (plan.studies[s].study == sid &&
          plan.studies[s].part == r.Document()) {
        t.study = s;
        found++;
      }
    if (found != 1)
      throw std::runtime_error("stiffness: " + named + " reads study " +
                               std::to_string(sid) +
                               (found == 0 ? ", which is not one of `studies`"
                                           : ", an id two of `studies` have"));
    t.bound = r.bound.value.value;
    if (r.bound.value.Bound()) {
      const auto v = ExpressionEngine::Default().EvaluateText(
          r.bound.value.expr, state.projectSymbols);
      if (!v)
        throw std::runtime_error("stiffness: " + named + " bound '" +
                                 r.bound.value.expr +
                                 "': " + v.error().message);
      t.bound = *v;
    }
    plan.targetNames.push_back(r.name);
    plan.problem.targets.push_back(std::move(t));
  }
}

SizingPlan PlanSizing(ui::AppState& state, const RpcParams& p) {
  // rpc-params: apply, async, groups, ladders, max_rounds, outlive_client
  // rpc-params: stiffness, studies
  if (const ui::BackgroundJob* j = ui::FindBackgroundJob(state, kKind))
    throw std::runtime_error("a size_members search is running (job " +
                             std::to_string(j->id) +
                             "): wait for it, or cancel_study {job}");
  SizingPlan plan;
  plan.apply = p.value("apply", false);
  (void)p.value("async", false);
  (void)p.value("outlive_client", false);
  if (p.contains("max_rounds")) {
    plan.problem.maxRounds = IntParam(p.at("max_rounds"), "max_rounds");
    if (plan.problem.maxRounds < 1)
      throw std::runtime_error("max_rounds is at least 1");
  }
  ReadStudies(state, p, plan);
  ReadGroups(p, plan);
  ReadTargets(state, p, plan);
  plan.problem.symbols = state.projectSymbols;
  // A study that does not solve, a member with nothing to be judged by and a
  // target that cannot be read are the request's, said before a job starts.
  beam::SizingReading now;
  std::string why;
  if (!beam::JudgeSizes(plan.problem, now, &why))
    throw std::runtime_error(why);
  return plan;
}

SizingVerdictRow RowOf(const SizingPlan& plan, const beam::SizingVerdict& v,
                       std::optional<bool> atTop = std::nullopt) {
  SizingVerdictRow row;
  row.member = v.member;
  row.kind = v.kind;
  row.ratio = v.ratio;
  row.simulation = plan.studies[v.study].simulation;
  row.study = plan.studies[v.study].study;
  if (!v.caseName.empty())
    row.case_ = v.caseName;
  row.at_top = atTop;
  return row;
}

SizingStepRow RowOf(const SizingPlan& plan, const beam::SizingMove& m) {
  const beam::SizingGroup& g = plan.problem.groups[m.group];
  SizingStepRow row;
  row.members = g.members;
  row.from = g.ladder[m.from].designation;
  row.to = g.ladder[m.to].designation;
  row.why = m.kind;
  if (m.kind == "stiffness")
    row.requirement = plan.problem.targets[m.target].requirement;
  else
    row.because = RowOf(plan, m.because);
  return row;
}

SizeMembersAnswer AnswerOf(ui::AppState& state, const SizingPlan& plan,
                           const beam::SizingResult& r, double seconds,
                           uint64_t job) {
  SizeMembersAnswer out{};
  out.job = job;
  out.seconds = seconds;
  out.stopped_by = r.stoppedBy;
  out.cancelled = r.stoppedBy == "cancelled";
  out.feasible = r.feasible;
  out.rounds.emplace();
  std::vector<const beam::SizingMove*> last(plan.problem.groups.size());
  for (const beam::SizingRound& round : r.rounds) {
    SizingRoundRow& row = out.rounds->emplace_back();
    row.max_ratio = round.worstRatio;
    if (!plan.problem.targets.empty())
      row.stiffness = round.targets;
    for (const beam::SizingMove& m : round.moves) {
      row.steps.push_back(RowOf(plan, m));
      last[m.group] = &m;
    }
  }
  if (r.rounds.empty())
    return out; // cancelled before anything was solved
  std::map<std::string, size_t> groupOf;
  out.groups.emplace();
  for (size_t g = 0; g < plan.problem.groups.size(); g++) {
    const beam::SizingGroup& group = plan.problem.groups[g];
    const beam::SizeStep& now = group.ladder[r.rung[g]];
    const bool top = r.rung[g] + 1 == group.ladder.size();
    for (const std::string& m : group.members)
      groupOf[m] = g;
    SizingGroupRow& row = out.groups->emplace_back();
    row.members = group.members;
    row.before = group.ladder.front().designation;
    row.after = now.designation;
    row.od_mm = now.od;
    row.wall_mm = now.wall;
    row.worst = RowOf(plan, r.last.worst[g], top);
    if (last[g] != nullptr)
      row.set_by = RowOf(plan, *last[g]);
  }
  out.over.emplace();
  for (const beam::SizingVerdict& v : r.last.over) {
    const size_t g = groupOf.at(v.member);
    out.over->push_back(
        RowOf(plan, v, r.rung[g] + 1 == plan.problem.groups[g].ladder.size()));
  }
  if (!plan.problem.targets.empty()) {
    out.stiffness.emplace();
    for (size_t t = 0; t < plan.problem.targets.size(); t++) {
      const beam::SizingTarget& target = plan.problem.targets[t];
      const beam::SizingReading::Target& read = r.last.targets[t];
      SizingTargetRow& row = out.stiffness->emplace_back();
      row.requirement = target.requirement;
      row.name = plan.targetNames[t];
      if (!read.caseName.empty())
        row.case_ = read.caseName;
      row.value = read.value;
      row.unit = target.atLeast ? "N*m/deg" : "mm";
      row.bound = target.bound;
      row.met = read.met;
    }
  }
  out.parts.emplace();
  std::set<uint64_t> seen;
  for (size_t s = 0; s < plan.studies.size(); s++) {
    if (!seen.insert(plan.studies[s].part).second)
      continue;
    SizingPartRow& row = out.parts->emplace_back();
    row.part = plan.studies[s].part;
    if (const auto at = ui::SlotIndexById(state, row.part))
      row.name = state.parts[*at].name;
    row.mass_before_kg = r.first.massKg[s];
    row.mass_after_kg = r.last.massKg[s];
  }
  out.not_judged = r.last.notJudged;
  return out;
}

// The sizes found, set on their Pipes as one undo step, and the studies
// solved again on the rebuilt parts: an edit they do not hold on is taken
// back. `out` says which, with every touched part's regen.
void Apply(ui::AppState& state, const SizingPlan& plan,
           const beam::SizingResult& r, SizeMembersAnswer& out) {
  if (!plan.apply)
    return;
  out.applied = false;
  if (!r.feasible) {
    out.not_applied =
        out.cancelled.value_or(false)
            ? "the search was cancelled"
            : "the sizes it reached do not hold everything (over, stiffness)";
    return;
  }
  struct Edit {
    size_t index = 0;
    json after;
  };
  std::map<uint64_t, std::vector<Edit>> edits; // by part
  std::vector<ui::ProjectVarSnapshot::FeatureState> restore;
  for (const PlannedPipe& pipe : plan.pipes) {
    const beam::SizeStep& to =
        plan.problem.groups[pipe.group].ladder[r.rung[pipe.group]];
    const Document* doc = ui::PartDocById(state, pipe.part);
    size_t index = 0;
    const auto* f = doc != nullptr
                        ? dynamic_cast<const PipeFeature*>(
                              doc->FindFeatureById(pipe.feature, &index))
                        : nullptr;
    if (f == nullptr || f->outerDiameter.value != pipe.od ||
        f->wallThickness.value != pipe.wall) {
      out.not_applied = "a Pipe it sized was edited or removed while it ran; "
                        "nothing was changed: run it again";
      return;
    }
    if (r.rung[pipe.group] == 0)
      continue;
    std::unique_ptr<Feature> copy = f->Clone();
    auto& made = dynamic_cast<PipeFeature&>(*copy);
    made.outerDiameter = to.od;
    made.wallThickness = to.wall;
    restore.push_back({pipe.part, pipe.feature, DocumentIO::FeatureToJson(*f)});
    edits[pipe.part].push_back({index, DocumentIO::FeatureToJson(*copy)});
  }
  const auto reported = SnapshotReportedStates(state);
  if (!edits.empty()) {
    ui::PushProjectVarUndoWithFeatures(state, std::move(restore));
    for (const auto& [part, list] : edits) {
      Document& doc = *ui::PartDocById(state, part);
      Document::BulkEdit bulk(doc);
      for (const Edit& e : list)
        doc.ReplaceFeature(e.index, DocumentIO::FeatureFromJson(e.after));
    }
    ui::RefreshLinks(state);
    // Judged on the parts as they now are.
    beam::SizingProblem rebuilt = plan.problem;
    beam::SizingReading now;
    std::string why;
    bool holds = true;
    for (size_t s = 0; s < plan.studies.size() && holds; s++) {
      const fem::SimDocument* sim =
          ui::SimBySlotId(state, plan.studies[s].simSlot);
      holds = sim != nullptr &&
              fem::GatherSimBeamStudy(ui::SimContextFor(state, *sim),
                                      plan.studies[s].study, rebuilt.studies[s],
                                      &why);
      if (!holds && why.empty())
        why = "a study it sized by is gone";
    }
    if (holds && !beam::JudgeSizes(rebuilt, now, &why))
      holds = false;
    if (holds && !now.Holds()) {
      holds = false;
      const beam::SizingVerdict& v = now.over.front();
      why = "'" + v.member + "' is at " + std::to_string(v.ratio) + " of its " +
            v.kind + " limit" +
            (v.caseName.empty() ? std::string()
                                : " in case '" + v.caseName + "'");
    }
    if (holds && !now.Met()) {
      holds = false;
      why = "a stiffness requirement is not met";
    }
    if (!holds) {
      ui::UndoProjectVars(state);
      state.projectVarHistory.redo.pop_back();
      out.not_applied = "on the rebuilt parts the sizes do not hold (" + why +
                        "); the edit was taken back";
      return;
    }
  }
  out.applied = true;
  ProjectRegenSummary regen;
  regen.ok = true;
  std::set<uint64_t> parts;
  for (const PlannedStudy& s : plan.studies)
    parts.insert(s.part);
  for (const uint64_t part : parts) {
    RegenSummary one = RegenSummaryOf(*ui::PartDocById(state, part));
    regen.ok = regen.ok && one.ok;
    // The rows name features alone, so each says whose it is.
    const std::string of =
        parts.size() > 1
            ? state.parts[*ui::SlotIndexById(state, part)].name + ": "
            : std::string();
    for (RegenFailed& f : one.failed) {
      f.name = of + f.name;
      regen.failed.push_back(std::move(f));
    }
    for (RegenWarning& w : one.warnings) {
      w.name = of + w.name;
      regen.warnings.push_back(std::move(w));
    }
    if (one.owners) {
      if (!regen.owners)
        regen.owners.emplace();
      for (RegenOwner& o : *one.owners)
        regen.owners->push_back({of + o.owner, o.error});
    }
  }
  out.regen = std::move(regen);
  AddProjectRegen(state, out.regen);
  std::vector<RequirementChange> moved =
      RequirementChangesAfterCall(state, reported);
  if (!moved.empty())
    out.requirements = std::move(moved);
}

struct Kept {
  std::optional<SizeMembersAnswer> answer;
  std::string error;
};
struct Store {
  std::deque<std::pair<uint64_t, Kept>> answers;
  uint64_t last = 0;
};
Store& Answers() {
  static Store store;
  return store;
}
void Keep(uint64_t job, Kept answer) {
  Store& s = Answers();
  s.answers.emplace_back(job, std::move(answer));
  while (s.answers.size() > 8)
    s.answers.pop_front();
  s.last = job;
}

SizeMembersAnswer KeptSizing(uint64_t job) {
  for (auto it = Answers().answers.rbegin(); it != Answers().answers.rend();
       ++it)
    if (it->first == job) {
      if (!it->second.answer)
        throw std::runtime_error("size_members (job " + std::to_string(job) +
                                 ") failed: " + it->second.error);
      return *it->second.answer;
    }
  std::vector<std::string> have;
  for (const auto& [id, a] : Answers().answers)
    have.push_back(std::to_string(id));
  throw std::runtime_error("no size_members job " + std::to_string(job) +
                           "; the jobs kept: " + KnownList(have));
}

struct Run {
  SizingPlan plan;
  beam::SizingResult result;
  std::string error;
  std::atomic<bool> cancel{false}, finished{false};
  std::atomic<int> rounds{0}, most{1};
  std::chrono::steady_clock::time_point started;
  std::thread thread;
  Run() = default;
  Run(const Run&) = delete;
  Run& operator=(const Run&) = delete;
  ~Run() {
    cancel.store(true);
    if (thread.joinable())
      thread.join();
  }
  void Search() {
    beam::SizingControl control;
    control.cancelled = [this] { return cancel.load(); };
    control.progress = [this](int done, int of) {
      rounds.store(done);
      most.store(of);
      for (int ms = HoldMs(); ms > 0 && !cancel.load(); ms -= 5)
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    };
    try {
      if (!beam::SizeMembers(plan.problem, control, result, &error) &&
          error.empty())
        error = "the search did not finish";
    } catch (const std::exception& e) {
      error = e.what();
    }
  }
  double Seconds() const {
    return std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                         started)
        .count();
  }
};

// The search's answer, applied and kept: on the main thread, when it is done.
void FinishSizing(ui::AppState& state, Run& run, uint64_t job) {
  if (!run.error.empty()) {
    Keep(job, {std::nullopt, run.error});
    return;
  }
  // A cancel that came after the last round still keeps the edit out.
  if (run.cancel.load()) {
    run.result.stoppedBy = "cancelled";
    run.result.feasible = false;
  }
  try {
    SizeMembersAnswer out =
        AnswerOf(state, run.plan, run.result, run.Seconds(), job);
    Apply(state, run.plan, run.result, out);
    out.seconds = run.Seconds();
    Keep(job, {std::move(out), {}});
  } catch (const std::exception& e) {
    run.error = e.what();
    Keep(job, {std::nullopt, run.error});
  }
}

uint64_t StartSizing(ui::AppState& state, SizingPlan plan, uint64_t owner) {
  auto run = std::make_shared<Run>();
  run->plan = std::move(plan);
  run->started = std::chrono::steady_clock::now();
  auto job = std::make_unique<ui::BackgroundJob>();
  job->kind = kKind;
  job->label = "Size members";
  job->cancellable = true;
  job->owner = owner;
  job->fraction.store(0.0);
  ui::BackgroundJob* raw = job.get();
  job->finish = [run, raw](ui::AppState& st) {
    if (raw->cancel.load())
      run->cancel.store(true);
    raw->label = "Size members: round " + std::to_string(run->rounds.load());
    raw->fraction.store(std::min(1.0, static_cast<double>(run->rounds.load()) /
                                          std::max(1, run->most.load())));
    if (!run->finished.load(std::memory_order_acquire))
      return false;
    run->thread.join();
    FinishSizing(st, *run, raw->id);
    raw->error = run->error;
    return true;
  };
  job->done.store(true);
  const uint64_t id = ui::StartBackgroundJob(state, std::move(job)).id;
  run->thread = std::thread([r = run.get()] {
    r->Search();
    r->finished.store(true, std::memory_order_release);
  });
  return id;
}

class SizingWait : public Parking {
public:
  explicit SizingWait(uint64_t job) : m_job(job) {}
  Next Poll(ui::AppState& state, const RpcParams& p, json& answer) override {
    if (ui::FindBackgroundJobById(state, m_job))
      return Next::Wait;
    for (const char* k : {"apply", "async", "groups", "ladders", "max_rounds",
                          "outlive_client", "stiffness", "studies"})
      if (p.contains(k))
        (void)p.at(k);
    answer = Answer(KeptSizing(m_job));
    return Next::Answer;
  }
  [[nodiscard]] std::string Waiting(const ui::AppState&) const override {
    return "its size_members job";
  }

private:
  uint64_t m_job;
};

} // namespace

void SetTestSizingHold(int ms) { g_holdMs.store(std::max(0, ms)); }

std::unique_ptr<Parking> ParkBeamSizingRequest(ui::AppState& state,
                                               const std::string& method,
                                               const json& request) {
  if (method != kKind || !request.is_object() ||
      request.value("async", json(false)) != json(false))
    return nullptr;
  try {
    ui::ReapBackgroundJobs(state);
    ui::RefreshLinks(state);
    SizingPlan plan = PlanSizing(state, RpcParams{request});
    const bool outlive =
        request.value("outlive_client", json(false)) == json(true);
    return std::make_unique<SizingWait>(
        StartSizing(state, std::move(plan), outlive ? 0 : state.rpcConnection));
  } catch (...) {
    return nullptr; // the handler refuses it in its own words
  }
}

std::optional<json> HandleBeamSizingRpc(ui::AppState& state,
                                        const std::string& m,
                                        const RpcParams& p) {
  if (m == "size_members") {
    ui::ReapBackgroundJobs(state);
    ui::RefreshLinks(state);
    SizingPlan plan = PlanSizing(state, p);
    if (p.value("async", false)) {
      SizeMembersAnswer out{};
      out.started = true;
      out.job = StartSizing(
          state, std::move(plan),
          p.value("outlive_client", false) ? 0 : state.rpcConnection);
      return Answer(out);
    }
    // Not parked (a caller in-process, a test): run it here.
    Run run;
    run.plan = std::move(plan);
    run.started = std::chrono::steady_clock::now();
    run.Search();
    FinishSizing(state, run, 0);
    return Answer(KeptSizing(0));
  }
  if (m == "size_members_result") {
    ui::ReapBackgroundJobs(state);
    const ui::BackgroundJob* running = ui::FindBackgroundJob(state, kKind);
    const uint64_t job = p.contains("job")    ? p.at("job").get<uint64_t>()
                         : running != nullptr ? running->id
                                              : Answers().last;
    if (const ui::BackgroundJob* j = ui::FindBackgroundJobById(state, job);
        j != nullptr && j->kind == kKind) {
      SizeMembersAnswer out{};
      out.job = job;
      out.running = true;
      out.fraction = j->fraction.load();
      out.label = j->label;
      return Answer(out);
    }
    if (!p.contains("job") && Answers().answers.empty())
      throw std::runtime_error("no size_members has run");
    return Answer(KeptSizing(job));
  }
  return std::nullopt;
}

} // namespace remote
