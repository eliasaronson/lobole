// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "remote/RemoteReactions.h"

#include "core/Angles.h"
#include "core/AssemblySolve.h"
#include "core/MateReactions.h"
#include "core/MotionStudy.h"
#include "core/Occurrence.h"
#include "core/Spring.h"
#include "remote/results/ReactionResults.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/MotionActions.h"
#include "ui/ReactionActions.h"

#include <glm/glm.hpp>

#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#include <span>
#include <stdexcept>
#include <unordered_map>

using nlohmann::json;

namespace remote {
namespace {

// describe: one row per `m ==` branch below — extend together.
constexpr MethodDoc ReactionsMethods[] = {
    {"mate_reactions",
     "The statics of the active assembly: per mate the force and moment it "
     "carries under loads, where it stands or at a motion study's samples "
     "(docs/assemblies/README.md#mate-reactions). Every top-level occurrence "
     "is a rigid body, the fixed ones ground. `loads`: [{occurrence, "
     "point_mm (part coordinates) | anchor (a mate anchor's origin), force_n "
     "(N), moment_n_mm (N*mm), frame?: 'assembly' (default) | 'part' (the "
     "vectors turn with it), name?}]; `gravity`: each moving part's weight, "
     "9.81 m/s^2 down -Z; `acceleration_g` [x, y, z]: the assembly "
     "accelerating, in g (each moving part's mass against it); `hold`: "
     "[{mate}], mates whose free DOF the case holds (a damper). A free DOF "
     "the loads do work on is refused naming the mate and the force or "
     "torque on it. Each spring's force is a load on its two ends "
     "(`springs` per pose; one solid or past its maximum is refused); a "
     "flexible placement, a mate in error or a relation "
     "that is not linear (a contact is, at its pose, and refused where the "
     "follower would lift off) is refused. `study` with `sample` | `samples` "
     "(omitted: all) reads a stored run. Per pose, per mate: force_n and "
     "moment_n_mm (what a puts on b, at b's connector origin, world), axial_n "
     "and torque_n_mm along a's connector Z, shear_n and bending_n_mm across "
     "it, on_a/on_b in each part's coordinates, `held` and `relation` along "
     "its free DOFs in a's connector axes, and `indeterminate` (the mates "
     "over-constrain: least-norm, in `shared_among`); `applied` and "
     "`ground` (about the origin) balance. Changes nothing.",
     "loads?:object[], gravity?:bool, acceleration_g?:number[3], "
     "hold?:object[], study?:int>=0, sample?:int>=0, samples?:int[], "
     "case?:int>=0",
     remote::ReadOnly, remote::Returns<MateReactionsAnswer>()},
    {"add_reaction_case",
     "Keep a mate_reactions request as a named reaction case. It is what "
     "a study's mate_reaction load, a mate_reaction requirement and the "
     "panel read (docs/assemblies/README.md#reaction-cases): {name, loads?, "
     "gravity?, acceleration_g? (g), hold?} as "
     "mate_reactions takes them (`gravity`: each moving part's weight, 9.81 "
     "m/s^2 down -Z), and motion_study? with sample? (the pose: "
     "that sample of the study's stored run; omitted, where the assembly "
     "stands). Solved now and answered as mate_reactions answers a pose; a "
     "case that does not solve is refused, naming why. One undo step.",
     "name:string, loads?:object[], gravity?:bool, "
     "acceleration_g?:number[3], hold?:object[], motion_study?:int>=0, "
     "sample?:int>=0",
     remote::NoFlags, remote::Returns<ReactionCaseAnswer>()},
    {"set_reaction_case",
     "Change a reaction case of the active assembly. {id, and any of "
     "add_reaction_case's fields}, each given replacing its own (loads and "
     "hold whole; `gravity` each moving part's weight, 9.81 m/s^2 down -Z); "
     "motion_study 0 stands the case where the assembly "
     "stands. Refused as add_reaction_case is, and an id that is not a "
     "case. One undo step.",
     "id:int>=0, name?:string, loads?:object[], gravity?:bool, "
     "acceleration_g?:number[3], hold?:object[], motion_study?:int>=0, "
     "sample?:int>=0",
     remote::NoFlags, remote::Returns<ReactionCaseAnswer>()},
    {"remove_reaction_case",
     "Remove a reaction case of the active assembly: {id}. One undo step. "
     "Refused while a study's mate_reaction load reads it, naming the "
     "studies; a mate_reaction requirement reading it becomes unresolved.",
     "id:int>=0", remote::NoFlags, remote::Returns<ReactionCaseRemoved>()},
    {"list_reaction_cases",
     "The active assembly's reaction cases, each solved now. Each as "
     "add_reaction_case states it, with `determinate`, `shared_among` (the "
     "mates "
     "sharing a load by least norm), `applied` (the loads' total about the "
     "origin, N and N*mm) and `residual_n`; or `refused`, why it does not "
     "solve now (a mate gone, a run gone stale).",
     "", remote::ReadOnly, remote::Returns<ReactionCasesList>()},
};

AssemblyDocument& NeedAssembly(ui::AppState& state, const std::string& m) {
  if (!state.assembly)
    throw std::runtime_error(
        m + " answers for an assembly, and the active document is not one: "
            "switch tabs with set_active_part (see list_parts)");
  return *state.assembly;
}

std::array<double, 3> A3(const glm::dvec3& v) { return {v.x, v.y, v.z}; }

const char* TypeWord(MateType t) {
  switch (t) {
  case MateType::Fastened:
    return "fastened";
  case MateType::Revolute:
    return "revolute";
  case MateType::Slider:
    return "slider";
  case MateType::Cylindrical:
    return "cylindrical";
  case MateType::Planar:
    return "planar";
  case MateType::Ball:
    return "ball";
  }
  return "fastened";
}

ReactionSide SideOf(uint64_t occ, const glm::dmat4& world, bool mirrored,
                    const glm::dvec3& point, const glm::dvec3& f,
                    const glm::dvec3& m) {
  const reactions::InPart in = reactions::ToPart(world, mirrored, point, f, m);
  return ReactionSide{occ, A3(in.pointMm), A3(in.forceN), A3(in.momentNmm)};
}

ReactionPose PoseOf(const reactions::Prepared& prep,
                    const reactions::Problem& pr,
                    const reactions::Solution& s) {
  std::unordered_map<uint64_t, bool> mirrored;
  for (const reactions::Prepared::PBody& b : prep.bodies)
    mirrored[b.occurrence] = b.mirrored;
  std::unordered_map<uint64_t, glm::dmat4> world;
  for (const reactions::Body& b : pr.bodies)
    world[b.occurrence] = b.world;
  std::set<size_t> coupled;
  for (const reactions::Coupling& c : pr.couplings)
    for (const reactions::Coupling::Term& t : c.terms)
      coupled.insert(t.joint);

  ReactionPose out;
  for (size_t k = 0; k < pr.joints.size(); k++) {
    const reactions::Joint& j = pr.joints[k];
    const reactions::JointReaction& r = s.joints[k];
    const glm::dvec3 z = j.axes[2];
    const double axial = glm::dot(r.forceN, z);
    const double torque = glm::dot(r.momentNmm, z);
    MateReactionRow row{.mate = j.mate,
                        .name = j.name,
                        .type = TypeWord(j.type),
                        .point_mm = A3(j.pointMm),
                        .force_n = A3(r.forceN),
                        .moment_n_mm = A3(r.momentNmm),
                        .force_magnitude_n = glm::length(r.forceN),
                        .moment_magnitude_n_mm = glm::length(r.momentNmm),
                        .axial_n = axial,
                        .shear_n = glm::length(r.forceN - axial * z),
                        .torque_n_mm = torque,
                        .bending_n_mm = glm::length(r.momentNmm - torque * z),
                        .on_a = SideOf(j.a, world.at(j.a), mirrored[j.a],
                                       j.pointMm, -r.forceN, -r.momentNmm),
                        .on_b = SideOf(j.b, world.at(j.b), mirrored[j.b],
                                       j.pointMm, r.forceN, r.momentNmm),
                        .indeterminate = r.indeterminate,
                        .held = {},
                        .relation = {},
                        .spring = {},
                        .unloaded = {}};
    if (j.held)
      row.held = ReactionAlongDofs{A3(r.heldForceN), A3(r.heldMomentNmm)};
    if (coupled.count(k))
      row.relation =
          ReactionAlongDofs{A3(r.relationForceN), A3(r.relationMomentNmm)};
    if (r.springMomentNmm != glm::dvec3(0.0) ||
        std::any_of(pr.springs.begin(), pr.springs.end(),
                    [&](const reactions::SpringLoad& l) {
                      return l.torsion && l.joint == static_cast<int>(k);
                    }))
      row.spring =
          ReactionAlongDofs{A3(glm::dvec3(0.0)), A3(r.springMomentNmm)};
    if (r.unloaded)
      row.unloaded = true;
    out.mates.push_back(std::move(row));
  }
  out.applied = ReactionTotal{A3(s.appliedForceN), A3(s.appliedMomentNmm)};
  out.ground = ReactionTotal{A3(s.groundForceN), A3(s.groundMomentNmm)};
  out.residual_n = s.residualN;
  out.residual_n_mm = s.residualNmm;
  out.determinate = s.determinate;
  out.shared_among = s.sharedAmong;
  if (!pr.springs.empty()) {
    out.springs.emplace();
    for (const reactions::SpringLoad& l : pr.springs) {
      ReactionSpring row{.spring = l.spring,
                         .name = l.name,
                         .kind = spring::KindName(l.kind),
                         .length_mm = {},
                         .force_n = {},
                         .mate = {},
                         .angle_deg = {},
                         .moment_n_mm = {}};
      if (l.torsion) {
        if (l.joint >= 0)
          row.mate = pr.joints[static_cast<size_t>(l.joint)].mate;
        row.angle_deg = angles::ToDegrees(l.angleRad);
        row.moment_n_mm = l.momentNmm;
      } else {
        row.length_mm = l.lengthMm;
        row.force_n = l.forceN;
      }
      out.springs->push_back(std::move(row));
    }
  }
  return out;
}

ReactionCaseDef DefOf(const ReactionCase& c) {
  ReactionCaseDef d{.id = c.id,
                    .name = c.name,
                    .loads = {},
                    .gravity = c.request.gravity,
                    .acceleration_g = A3(c.request.accelerationG),
                    .hold = {},
                    .motion_study = {},
                    .sample = {}};
  const json wire = reactions::RequestJson(c.request);
  for (size_t i = 0; i < c.request.loads.size(); i++) {
    const reactions::LoadSpec& l = c.request.loads[i];
    ReactionCaseLoad row{.occurrence = l.occurrence,
                         .point_mm = {},
                         .anchor = {},
                         .force_n = A3(l.forceN),
                         .moment_n_mm = A3(l.momentNmm),
                         .frame = l.inPart ? "part" : "assembly",
                         .name = {}};
    if (l.pointMm)
      row.point_mm = A3(*l.pointMm);
    else
      row.anchor = FreeObject{wire.at("loads").at(i).at("anchor")};
    if (!l.name.empty())
      row.name = l.name;
    d.loads.push_back(std::move(row));
  }
  for (const reactions::HoldSpec& h : c.request.hold)
    d.hold.push_back(h.mate);
  if (c.motionStudy != 0) {
    d.motion_study = c.motionStudy;
    d.sample = c.sample;
  }
  return d;
}

// The case's fields `p` gives, read into `c`: the request's four keys
// (each replacing its own) and the pose; `name`, when given, its name (the
// branch reads it: add_reaction_case requires one, set_reaction_case not).
void ReadCase(const RpcParams& p, const AssemblyDocument& asmDoc,
              ReactionCase& c, const std::optional<std::string>& name) {
  // rpc-params: loads, gravity, acceleration_g, hold, motion_study, sample
  if (name) {
    c.name = *name;
    if (c.name.empty())
      throw std::runtime_error("a reaction case needs a name");
    for (const ReactionCase& o : asmDoc.GetReactionCases())
      if (o.id != c.id && o.name == c.name)
        throw std::runtime_error("the assembly has a reaction case named '" +
                                 c.name + "' already (id " +
                                 std::to_string(o.id) + ")");
  }
  json req = reactions::RequestJson(c.request);
  for (const char* k : {"loads", "gravity", "acceleration_g", "hold"})
    if (p.contains(k))
      req[k] = p.at(k);
  c.request = reactions::ParseRequest(req);
  if (p.contains("motion_study")) {
    c.motionStudy = p.at("motion_study").get<uint64_t>();
    if (c.motionStudy == 0) {
      if (p.contains("sample"))
        throw std::runtime_error("sample is a motion study's: with "
                                 "motion_study 0 the case stands where the "
                                 "assembly stands");
      c.sample = 0;
    } else {
      if (asmDoc.FindMotionStudyById(c.motionStudy) == nullptr) {
        std::string have;
        for (const MotionStudy& s : asmDoc.GetMotionStudies())
          have += (have.empty() ? "" : ", ") + std::to_string(s.id) + " (" +
                  s.name + ")";
        throw std::runtime_error(
            "no motion study with id " + std::to_string(c.motionStudy) +
            "; studies here: " + (have.empty() ? "none" : have));
      }
      if (!p.contains("sample"))
        throw std::runtime_error("a case on a motion study stands at one of "
                                 "its run's samples: give `sample`");
    }
  }
  if (p.contains("sample")) {
    if (c.motionStudy == 0)
      throw std::runtime_error("sample indexes a motion study's run: name "
                               "the `motion_study`");
    const int64_t i = p.at("sample").get<int64_t>();
    if (i < 0)
      throw std::runtime_error("sample is a sample's index, 0 or more");
    c.sample = static_cast<size_t>(i);
  }
}

// The case solved now, or refused with its own words.
std::shared_ptr<const reactions::SolvedCase>
SolveOrRefuse(ui::AppState& state, const AssemblyDocument& asmDoc,
              const ReactionCase& c) {
  std::string why;
  auto solved = ui::SolvedReactionCase(state, asmDoc, c, &why);
  if (!solved)
    throw std::runtime_error("reaction case '" + c.name + "': " + why);
  return solved;
}

ReactionPose CasePose(const ReactionCase& c, const reactions::SolvedCase& s) {
  ReactionPose pose = PoseOf(s.prepared, s.problem, s.solution);
  if (c.motionStudy != 0)
    pose.sample = c.sample;
  return pose;
}

} // namespace

std::span<const MethodDoc> ReactionsMethodDocs() { return ReactionsMethods; }

std::optional<json> HandleReactionsRpc(ui::AppState& state,
                                       const std::string& m,
                                       const RpcParams& p) {
  if (m == "mate_reactions" && p.contains("case")) {
    // rpc-params: case
    AssemblyDocument& asmDoc = NeedAssembly(state, m);
    for (const char* k : {"loads", "gravity", "acceleration_g", "hold", "study",
                          "sample", "samples"})
      if (p.contains(k))
        throw std::runtime_error(
            std::string("`case` is the request and its pose: `") + k +
            "` beside it would be a second one; set_reaction_case changes "
            "the case");
    const uint64_t id = p.at("case").get<uint64_t>();
    const ReactionCase* c = asmDoc.FindReactionCaseById(id);
    if (c == nullptr)
      throw std::runtime_error("no reaction case with id " +
                               std::to_string(id) + " (list_reaction_cases)");
    const auto solved = SolveOrRefuse(state, asmDoc, *c);
    MateReactionsAnswer out;
    out.case_ = c->id;
    out.poses.push_back(CasePose(*c, *solved));
    return remote::Answer(out);
  }
  if (m == "add_reaction_case") {
    // rpc-params: loads, gravity, acceleration_g
    // rpc-params: hold, motion_study, sample
    AssemblyDocument& asmDoc = NeedAssembly(state, m);
    ReactionCase c;
    ReadCase(p, asmDoc, c, p.at("name").get<std::string>());
    const auto solved = SolveOrRefuse(state, asmDoc, c);
    ui::SnapshotAssembly(state);
    c.id = asmDoc.AddReactionCase(c);
    return remote::Answer(ReactionCaseAnswer{DefOf(c), CasePose(c, *solved)});
  }
  if (m == "set_reaction_case") {
    // rpc-params: loads, gravity, acceleration_g
    // rpc-params: hold, motion_study, sample
    AssemblyDocument& asmDoc = NeedAssembly(state, m);
    const uint64_t id = p.at("id").get<uint64_t>();
    const ReactionCase* was = asmDoc.FindReactionCaseById(id);
    if (was == nullptr)
      throw std::runtime_error("set_reaction_case: " + std::to_string(id) +
                               " is not a reaction case of this assembly "
                               "(list_reaction_cases)");
    ReactionCase c = *was;
    ReadCase(p, asmDoc, c,
             p.contains("name")
                 ? std::optional<std::string>(p.at("name").get<std::string>())
                 : std::nullopt);
    const auto solved = SolveOrRefuse(state, asmDoc, c);
    if (!(c == *was)) {
      ui::SnapshotAssembly(state);
      *asmDoc.FindReactionCaseById(id) = c;
      asmDoc.BumpVersion();
    }
    return remote::Answer(ReactionCaseAnswer{DefOf(c), CasePose(c, *solved)});
  }
  if (m == "remove_reaction_case") {
    // rpc-params: id
    AssemblyDocument& asmDoc = NeedAssembly(state, m);
    const uint64_t id = p.at("id").get<uint64_t>();
    if (asmDoc.FindReactionCaseById(id) == nullptr)
      throw std::runtime_error("remove_reaction_case: " + std::to_string(id) +
                               " is not a reaction case of this assembly "
                               "(list_reaction_cases)");
    if (const std::vector<std::string> readers =
            ui::ReactionCaseReaders(state, id);
        !readers.empty()) {
      std::string list;
      for (const std::string& r : readers)
        list += (list.empty() ? "" : ", ") + r;
      throw std::runtime_error(
          "remove_reaction_case: a study's mate_reaction load reads it (" +
          list + "): remove those loads first");
    }
    ui::SnapshotAssembly(state);
    asmDoc.RemoveReactionCase(id);
    return remote::Answer(ReactionCaseRemoved{id});
  }
  if (m == "list_reaction_cases") {
    // rpc-params: none
    AssemblyDocument& asmDoc = NeedAssembly(state, m);
    ReactionCasesList out;
    for (const ReactionCase& c : asmDoc.GetReactionCases()) {
      ReactionCaseState row{.case_ = DefOf(c),
                            .determinate = {},
                            .shared_among = {},
                            .applied = {},
                            .residual_n = {},
                            .refused = {}};
      std::string why;
      if (const auto s = ui::SolvedReactionCase(state, asmDoc, c, &why)) {
        row.determinate = s->solution.determinate;
        row.shared_among = s->solution.sharedAmong;
        row.applied = ReactionTotal{A3(s->solution.appliedForceN),
                                    A3(s->solution.appliedMomentNmm)};
        row.residual_n = s->solution.residualN;
      } else {
        row.refused = why;
      }
      out.cases.push_back(std::move(row));
    }
    return remote::Answer(out);
  }
  if (m == "mate_reactions") {
    // rpc-params: loads, gravity, acceleration_g, hold
    AssemblyDocument& asmDoc = NeedAssembly(state, m);
    for (const char* k : {"loads", "gravity", "acceleration_g", "hold"})
      if (p.contains(k))
        (void)p.at(k);
    const reactions::Request request = reactions::ParseRequest(p.raw_view());

    // Which poses: where it stands, or samples of a stored run.
    const bool hasSample = p.contains("sample"),
               hasSamples = p.contains("samples");
    if ((hasSample || hasSamples) && !p.contains("study"))
      throw std::runtime_error("sample and samples index a motion study's "
                               "run: name the `study`");
    if (hasSample && hasSamples)
      throw std::runtime_error("give `sample` (one) or `samples` (a list), "
                               "not both");
    const MotionStudy* study = nullptr;
    const motion::Result* run = nullptr;
    std::vector<size_t> samples;
    if (p.contains("study")) {
      const uint64_t id = p.at("study").get<uint64_t>();
      study = asmDoc.FindMotionStudyById(id);
      if (study == nullptr) {
        std::string have;
        for (const MotionStudy& s : asmDoc.GetMotionStudies())
          have += (have.empty() ? "" : ", ") + std::to_string(s.id) + " (" +
                  s.name + ")";
        throw std::runtime_error(
            "no motion study with id " + std::to_string(id) +
            "; studies here: " + (have.empty() ? "none" : have));
      }
      run = ui::MotionResultFor(state, id);
      if (run == nullptr || ui::MotionResultStale(state, id))
        throw std::runtime_error(
            "mate_reactions reads a stored run, and study " +
            std::to_string(id) + " has " +
            (run ? "a stale one (" + ui::MotionStaleWhy(state, id) + ")"
                 : std::string("none")) +
            ": run_motion_study first");
      const size_t n = run->samples.size();
      const auto take = [&](int64_t i) {
        if (i < 0 || static_cast<size_t>(i) >= n)
          throw std::runtime_error("sample " + std::to_string(i) +
                                   " is outside the run, which has " +
                                   std::to_string(n) + " (0.." +
                                   std::to_string(n == 0 ? 0 : n - 1) + ")");
        if (!run->samples[static_cast<size_t>(i)].solved)
          throw std::runtime_error("sample " + std::to_string(i) +
                                   " did not solve, so it has no pose to load");
        samples.push_back(static_cast<size_t>(i));
      };
      if (hasSample)
        take(p.at("sample").get<int64_t>());
      else if (hasSamples)
        for (const json& i : p.at("samples"))
          take(i.get<int64_t>());
      else
        for (size_t i = 0; i < n; i++)
          take(static_cast<int64_t>(i));
    }

    const bool needMass =
        request.gravity || request.accelerationG != glm::dvec3(0.0);
    std::optional<assembly::AssemblyMass> mass;
    if (needMass)
      mass = assembly::MassProperties(asmDoc, ui::PartResolverFor(state),
                                      ui::AssemblyResolverFor(state),
                                      ui::LaidUpResolverFor(state));
    const reactions::Prepared prep = reactions::Prepare(
        asmDoc, ui::PartResolverFor(state), ui::AssemblyResolverFor(state),
        request, mass ? &*mass : nullptr);

    MateReactionsAnswer out;
    if (study == nullptr) {
      const reactions::Problem pr = reactions::At(
          prep, [&](uint64_t id) { return asmDoc.FindById(id)->Rigid(); });
      out.poses.push_back(PoseOf(prep, pr, reactions::Solve(pr)));
      return remote::Answer(out);
    }
    const bool turns = study->driverDof == MateDof::Rotation;
    out.study = study->id;
    out.driver_unit = turns ? "deg" : "mm";
    std::map<uint64_t, MateReactionWorst> worst;
    for (const size_t i : samples) {
      const motion::Sample& smp = run->samples[i];
      const reactions::Problem pr = reactions::At(
          prep,
          [&](uint64_t id) {
            for (const auto& [occ, w] : smp.worlds)
              if (occ == id)
                return w;
            return asmDoc.FindById(id)->Rigid();
          },
          reactions::SampleMateValues(smp));
      reactions::Solution s;
      try {
        s = reactions::Solve(pr);
      } catch (const std::exception& e) {
        throw std::runtime_error("sample " + std::to_string(i) + ": " +
                                 e.what());
      }
      ReactionPose pose = PoseOf(prep, pr, s);
      pose.sample = i;
      pose.driver = turns ? angles::ToDegrees(smp.value) : smp.value;
      for (const MateReactionRow& row : pose.mates) {
        auto it = worst.find(row.mate);
        if (it == worst.end() ||
            row.force_magnitude_n > it->second.force_magnitude_n)
          worst[row.mate] =
              MateReactionWorst{row.mate, row.name, i, row.force_magnitude_n,
                                row.moment_magnitude_n_mm};
      }
      out.poses.push_back(std::move(pose));
    }
    std::vector<MateReactionWorst> w;
    for (auto& [id, row] : worst)
      w.push_back(std::move(row));
    out.worst = std::move(w);
    return remote::Answer(out);
  }
  return std::nullopt;
}

} // namespace remote
