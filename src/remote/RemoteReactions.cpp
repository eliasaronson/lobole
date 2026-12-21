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
     "(omitted: all) reads a stored run; `speed_rpm` (a rotation study's "
     "driver, rpm) or `speed_mm_s` (an offset study's, mm/s) adds each "
     "moving part's inertia at that steady speed, read from the "
     "neighbouring samples (the driver must be held: its `held` is what "
     "drives it), answered per pose as `inertia` [{occurrence, inertial_n, "
     "inertial_n_mm at its centre of mass}]. Per pose, per mate: force_n and "
     "moment_n_mm (what a puts on b, at b's connector origin, world), axial_n "
     "and torque_n_mm along a's connector Z, shear_n and bending_n_mm across "
     "it, on_a/on_b in each part's coordinates, `held` and `relation` along "
     "its free DOFs in a's connector axes, and `indeterminate` (the mates "
     "over-constrain: least-norm, in `shared_among`); `applied` and "
     "`ground` (about the origin) balance. Over a study `worst` names per "
     "mate and quantity the sample where it is largest (the first of equal "
     "ones), `value` in N or N*mm: `quantities` (default ['force']) from "
     "force, shear, axial, moment, bending, torque, hold. `configuration` "
     "(an id, 0 = the base) is the one whose mates, relations and "
     "occurrences carry the loads: by default the study's over a run, else "
     "the active one; where the assembly stands under another, it is solved "
     "in it first (docs/assemblies/README.md#a-cases-configuration). "
     "Changes nothing.",
     "loads?:object[], gravity?:bool, acceleration_g?:number[3], "
     "hold?:object[], speed_rpm?:number>0, speed_mm_s?:number>0, "
     "study?:int>=0, sample?:int>=0, samples?:int[], quantities?:string[], "
     "case?:int>=0, configuration?:int>=0",
     remote::ReadOnly, remote::Returns<MateReactionsAnswer>()},
    {"add_reaction_case",
     "Keep a mate_reactions request as a named reaction case. It is what "
     "a study's mate_reaction load, a mate_reaction requirement and the "
     "panel read (docs/assemblies/README.md#reaction-cases): {name, loads?, "
     "gravity?, acceleration_g? (g), hold?} as "
     "mate_reactions takes them (`gravity`: each moving part's weight, 9.81 "
     "m/s^2 down -Z), speed_rpm? or speed_mm_s? (the study driver's steady "
     "speed, rpm or mm/s, as mate_reactions takes it; 0 none), and "
     "motion_study? with sample? (the pose: that sample of the study's "
     "stored run) or worst? {mate, quantity} (the sample of the run where "
     "that mate's quantity is largest, chosen at every solve: force, "
     "shear, axial, moment, bending, torque or hold; "
     "docs/assemblies/README.md#worst-cases); with neither, where the "
     "assembly stands. configuration? (an id, 0 = the base): the "
     "configuration it is solved under, whose mates, relations and "
     "occurrences carry the loads; unset, the motion study's, else the "
     "active one (docs/assemblies/README.md#a-cases-configuration). "
     "Solved now and answered as mate_reactions answers a "
     "pose, with the sample and driver_deg | driver_mm it stands at; a "
     "case that does not solve is refused, naming why. One undo step.",
     "name:string, loads?:object[], gravity?:bool, "
     "acceleration_g?:number[3], hold?:object[], speed_rpm?:number>=0, "
     "speed_mm_s?:number>=0, motion_study?:int>=0, sample?:int>=0, "
     "worst?:object, configuration?:int|null",
     remote::NoFlags, remote::Returns<ReactionCaseAnswer>()},
    {"set_reaction_case",
     "Change a reaction case of the active assembly. {id, and any of "
     "add_reaction_case's fields}, each given replacing its own (loads and "
     "hold whole; `gravity` each moving part's weight, 9.81 m/s^2 down -Z); "
     "motion_study 0 stands the case where the assembly "
     "stands; `sample` replaces a `worst` and `worst` a sample; speed_rpm "
     "(rpm) or speed_mm_s (mm/s) replaces either speed, 0 none; "
     "configuration null unsets it. Refused as "
     "add_reaction_case is, and an id that is not a case. One undo step.",
     "id:int>=0, name?:string, loads?:object[], gravity?:bool, "
     "acceleration_g?:number[3], hold?:object[], speed_rpm?:number>=0, "
     "speed_mm_s?:number>=0, motion_study?:int>=0, sample?:int>=0, "
     "worst?:object, configuration?:int|null",
     remote::NoFlags, remote::Returns<ReactionCaseAnswer>()},
    {"add_worst_reaction_cases",
     "A part's reaction cases from a motion: for every mate of `occurrence` "
     "(id or name; the mates load_cases_from_reactions loads) and each of "
     "`quantities` (default ['force', 'moment']; force, shear, axial, "
     "moment, bending, torque, hold), one worst case on `motion_study` "
     "named '<name>: <quantity> at <mate>' (`name` defaults to the "
     "occurrence's), each with the same request: loads?, gravity?, "
     "acceleration_g? (g), hold?, speed_rpm? (rpm) or speed_mm_s? (mm/s), "
     "configuration? as add_reaction_case takes them "
     "(docs/assemblies/README.md#worst-cases). Every case is solved before "
     "any is added: one that does not solve, or a name the assembly has, "
     "refuses the call and adds none. Answers each case with the sample it "
     "chose, the driver there and its value (N or N*mm), "
     "`shared_instants` (cases at one sample, all kept, since an edit can "
     "move them apart) and `skipped` (a mate between two fixed "
     "occurrences, a hold on a mate not held). One undo step.",
     "motion_study:int>=0, occurrence:int|string, quantities?:string[], "
     "name?:string, loads?:object[], gravity?:bool, "
     "acceleration_g?:number[3], hold?:object[], speed_rpm?:number>0, "
     "speed_mm_s?:number>0, configuration?:int>=0",
     remote::NoFlags, remote::Returns<WorstReactionCases>()},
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
     "origin, N and N*mm), `residual_n` and, on a motion study, the "
     "`sample` it stands at (a worst case's choice) with driver_deg | "
     "driver_mm; or `refused`, why it does not solve now (a mate gone, a "
     "run gone stale).",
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
  if (!pr.inertia.empty()) {
    out.inertia.emplace();
    for (const reactions::Inertial& in : pr.inertia)
      out.inertia->push_back(ReactionInertia{in.occurrence, in.name,
                                             A3(in.pointMm), A3(in.forceN),
                                             A3(in.momentNmm)});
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
                    .speed_rpm = c.request.speedRpm,
                    .speed_mm_s = c.request.speedMmS,
                    .motion_study = {},
                    .sample = {},
                    .worst = {},
                    .configuration = c.configuration};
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
    if (c.worst)
      d.worst = ReactionCaseWorst{c.worst->mate,
                                  reactions::QuantityName(c.worst->quantity)};
    else
      d.sample = c.sample;
  }
  return d;
}

std::string MateNames(const AssemblyDocument& asmDoc) {
  std::string have;
  for (const Mate& m : asmDoc.GetMates())
    have +=
        (have.empty() ? "" : ", ") + std::to_string(m.id) + " (" + m.name + ")";
  return have.empty() ? "none" : have;
}

// A `configuration` param: an id the assembly has, or 0 for the base;
// null is none (the default the case's pose gives).
std::optional<uint64_t> ReadConfiguration(const json& v,
                                          const AssemblyDocument& asmDoc) {
  if (v.is_null())
    return std::nullopt;
  if (!v.is_number_unsigned())
    throw std::runtime_error("configuration is a configuration's id (0 = "
                             "the base, null = the default); got " +
                             v.dump());
  const uint64_t c = v.get<uint64_t>();
  if (c != 0 && asmDoc.FindConfiguration(c) == nullptr) {
    std::string have;
    for (const Configuration& k : asmDoc.GetConfigurations())
      have += (have.empty() ? "" : ", ") + std::to_string(k.id) + " (" +
              k.name + ")";
    throw std::runtime_error(
        "configuration: no configuration " + std::to_string(c) +
        "; configurations: " + (have.empty() ? std::string("none") : have) +
        " (0 = the base)");
  }
  return c;
}

// A worst case's {mate, quantity}, the mate one of the assembly's.
ReactionCase::Worst ReadWorst(const json& w, const AssemblyDocument& asmDoc) {
  if (!w.is_object() || !w.contains("mate") ||
      !w.at("mate").is_number_unsigned() || !w.contains("quantity") ||
      !w.at("quantity").is_string() || w.size() != 2)
    throw std::runtime_error("worst is {mate: a mate id, quantity: force | "
                             "shear | axial | moment | bending | torque | "
                             "hold}; got " +
                             w.dump());
  ReactionCase::Worst out;
  out.mate = w.at("mate").get<uint64_t>();
  if (asmDoc.FindMateById(out.mate) == nullptr)
    throw std::runtime_error("worst: no mate with id " +
                             std::to_string(out.mate) +
                             "; mates here: " + MateNames(asmDoc));
  out.quantity = reactions::ParseQuantity(w.at("quantity").get<std::string>());
  return out;
}

// The request's keys `p` gives, each replacing its own in `req` (the
// request as JSON); a speed of 0 is none, and one speed replaces the other.
void TakeRequestKeys(const RpcParams& p, json& req) {
  // rpc-params: loads, gravity, acceleration_g, hold, speed_rpm, speed_mm_s
  for (const char* k : {"loads", "gravity", "acceleration_g", "hold"})
    if (p.contains(k))
      req[k] = p.at(k);
  if (p.contains("speed_rpm") && p.contains("speed_mm_s"))
    throw std::runtime_error("a case has one driver speed: speed_rpm (a "
                             "rotation study's driver) or speed_mm_s (an "
                             "offset study's), not both");
  for (const char* k : {"speed_rpm", "speed_mm_s"}) {
    if (!p.contains(k))
      continue;
    req.erase("speed_rpm");
    req.erase("speed_mm_s");
    const json& v = p.at(k);
    if (!(v.is_number() && v.get<double>() == 0.0))
      req[k] = v;
  }
}

// The request `p` states, alone.
reactions::Request RequestOf(const RpcParams& p) {
  json req = json::object();
  TakeRequestKeys(p, req);
  return reactions::ParseRequest(req);
}

// The case's fields `p` gives, read into `c`: the request's four keys
// (each replacing its own) and the pose; `name`, when given, its name (the
// branch reads it: add_reaction_case requires one, set_reaction_case not).
void ReadCase(const RpcParams& p, const AssemblyDocument& asmDoc,
              ReactionCase& c, const std::optional<std::string>& name) {
  // rpc-params: loads, gravity, acceleration_g, hold, motion_study, sample
  // rpc-params: worst, speed_rpm, speed_mm_s, configuration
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
  TakeRequestKeys(p, req);
  c.request = reactions::ParseRequest(req);
  if (p.contains("sample") && p.contains("worst"))
    throw std::runtime_error("a case stands at one `sample` of the run or at "
                             "its `worst`, not both");
  if (p.contains("motion_study")) {
    c.motionStudy = p.at("motion_study").get<uint64_t>();
    if (c.motionStudy == 0) {
      if (p.contains("sample") || p.contains("worst"))
        throw std::runtime_error(
            std::string(p.contains("sample") ? "sample" : "worst") +
            " is a motion study's: with motion_study 0 the case stands "
            "where the assembly stands");
      c.sample = 0;
      c.worst.reset();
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
      if (!p.contains("sample") && !p.contains("worst"))
        throw std::runtime_error(
            "a case on a motion study stands at one of its run's samples "
            "or at the run's worst for a mate: give `sample` (its index) or "
            "`worst` {mate, quantity}");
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
    c.worst.reset();
  }
  if (p.contains("worst")) {
    if (c.motionStudy == 0)
      throw std::runtime_error("worst chooses a sample of a motion study's "
                               "run: name the `motion_study`");
    c.worst = ReadWorst(p.at("worst"), asmDoc);
    c.sample = 0;
  }
  if (p.contains("configuration"))
    c.configuration = ReadConfiguration(p.at("configuration"), asmDoc);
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

// The driver at a solved case's sample, in its unit.
void DriverOf(const AssemblyDocument& asmDoc, const ReactionCase& c,
              const reactions::SolvedCase& s, std::optional<double>& deg,
              std::optional<double>& mm) {
  const MotionStudy* study = asmDoc.FindMotionStudyById(c.motionStudy);
  if (!s.sample || study == nullptr)
    return;
  if (study->driverDof == MateDof::Rotation)
    deg = angles::ToDegrees(s.driver);
  else
    mm = s.driver;
}

ReactionPose CasePose(const AssemblyDocument& asmDoc, const ReactionCase& c,
                      const reactions::SolvedCase& s) {
  ReactionPose pose = PoseOf(s.prepared, s.problem, s.solution);
  if (s.sample)
    pose.sample = *s.sample;
  DriverOf(asmDoc, c, s, pose.driver_deg, pose.driver_mm);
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
    for (const char* k : {"loads", "gravity", "acceleration_g", "hold",
                          "speed_rpm", "speed_mm_s", "study", "sample",
                          "samples", "quantities", "configuration"})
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
    out.poses.push_back(CasePose(asmDoc, *c, *solved));
    return remote::Answer(out);
  }
  if (m == "add_reaction_case") {
    // rpc-params: loads, gravity, acceleration_g, configuration
    // rpc-params: hold, motion_study, sample, worst, speed_rpm, speed_mm_s
    AssemblyDocument& asmDoc = NeedAssembly(state, m);
    ReactionCase c;
    ReadCase(p, asmDoc, c, p.at("name").get<std::string>());
    const auto solved = SolveOrRefuse(state, asmDoc, c);
    ui::SnapshotAssembly(state);
    c.id = asmDoc.AddReactionCase(c);
    return remote::Answer(
        ReactionCaseAnswer{DefOf(c), CasePose(asmDoc, c, *solved)});
  }
  if (m == "set_reaction_case") {
    // rpc-params: loads, gravity, acceleration_g, configuration
    // rpc-params: hold, motion_study, sample, worst, speed_rpm, speed_mm_s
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
    return remote::Answer(
        ReactionCaseAnswer{DefOf(c), CasePose(asmDoc, c, *solved)});
  }
  if (m == "add_worst_reaction_cases") {
    // rpc-params: loads, gravity, acceleration_g, hold, configuration
    AssemblyDocument& asmDoc = NeedAssembly(state, m);
    const uint64_t studyId = p.at("motion_study").get<uint64_t>();
    const MotionStudy* study = asmDoc.FindMotionStudyById(studyId);
    if (study == nullptr) {
      std::string have;
      for (const MotionStudy& s : asmDoc.GetMotionStudies())
        have += (have.empty() ? "" : ", ") + std::to_string(s.id) + " (" +
                s.name + ")";
      throw std::runtime_error(
          "no motion study with id " + std::to_string(studyId) +
          "; studies here: " + (have.empty() ? "none" : have));
    }
    // The occurrence, by id or name, at the top level.
    const json& o = p.at("occurrence");
    const Occurrence* occ = nullptr;
    for (const Occurrence& have : asmDoc.GetOccurrences())
      if ((o.is_string() && have.name == o.get<std::string>()) ||
          (o.is_number_unsigned() && have.id == o.get<uint64_t>()))
        occ = &have;
    if (occ == nullptr) {
      std::string have;
      for (const Occurrence& x : asmDoc.GetOccurrences())
        have += (have.empty() ? "" : ", ") + std::to_string(x.id) + " (" +
                x.name + ")";
      throw std::runtime_error("the assembly has no occurrence " + o.dump() +
                               " at its top level; occurrences here: " +
                               (have.empty() ? "none" : have));
    }
    std::vector<reactions::Quantity> quantities;
    if (p.contains("quantities")) {
      for (const json& q : p.at("quantities")) {
        if (!q.is_string())
          throw std::runtime_error("quantities is a list of words (force, "
                                   "shear, axial, moment, bending, torque, "
                                   "hold); got " +
                                   q.dump());
        const reactions::Quantity w =
            reactions::ParseQuantity(q.get<std::string>());
        if (std::find(quantities.begin(), quantities.end(), w) ==
            quantities.end())
          quantities.push_back(w);
      }
      if (quantities.empty())
        throw std::runtime_error("quantities names one or more; omit it for "
                                 "force and moment");
    } else {
      quantities = {reactions::Quantity::Force, reactions::Quantity::Moment};
    }
    const std::string base =
        p.contains("name") ? p.at("name").get<std::string>() : occ->name;
    if (base.empty())
      throw std::runtime_error("name is what the cases' names start with: "
                               "give one, or omit it for the occurrence's");
    const reactions::Request request = RequestOf(p);
    reactions::CheckSpeed(request, asmDoc, study);
    // The configuration every case is solved under, and the assembly as it
    // has it: what says which mates are out.
    ReactionCase probe;
    probe.motionStudy = studyId;
    if (p.contains("configuration"))
      probe.configuration = ReadConfiguration(p.at("configuration"), asmDoc);
    const uint64_t configuration = reactions::CaseConfiguration(asmDoc, probe);
    const std::unique_ptr<AssemblyDocument> copy =
        reactions::UnderConfiguration(asmDoc, configuration,
                                      ui::PartResolverFor(state),
                                      ui::AssemblyResolverFor(state), false);
    const AssemblyDocument& under = copy ? *copy : asmDoc;
    std::set<uint64_t> held;
    for (const reactions::HoldSpec& h : request.hold)
      held.insert(h.mate);

    // Its mates, as load_cases_from_reactions loads them: those with one
    // side on it.
    WorstReactionCases out;
    out.occurrence = occ->name;
    std::vector<ReactionCase> cases;
    for (const Mate& mt : asmDoc.GetMates()) {
      const bool onA = mt.a.occurrenceId == occ->id && mt.a.innerPath.empty();
      const bool onB = mt.b.occurrenceId == occ->id && mt.b.innerPath.empty();
      if (onA == onB)
        continue;
      const Occurrence* other =
          asmDoc.FindById(onA ? mt.b.occurrenceId : mt.a.occurrenceId);
      if (under.MateSuppressed(mt.id)) {
        out.skipped.push_back({mt.id, mt.name,
                               "suppressed in the configuration the cases "
                               "are solved under"});
        continue;
      }
      if (occ->fixed && other != nullptr && other->fixed) {
        out.skipped.push_back({mt.id, mt.name,
                               "between two fixed occurrences: the statics "
                               "knows no load on it"});
        continue;
      }
      for (const reactions::Quantity q : quantities) {
        if (q == reactions::Quantity::Hold && !held.count(mt.id)) {
          out.skipped.push_back(
              {mt.id, mt.name, "not held, so it has no `hold` quantity"});
          continue;
        }
        ReactionCase c;
        c.name = base + ": " + reactions::QuantityName(q) + " at " + mt.name;
        c.request = request;
        c.motionStudy = studyId;
        c.configuration = probe.configuration;
        c.worst = ReactionCase::Worst{mt.id, q};
        for (const ReactionCase& have : asmDoc.GetReactionCases())
          if (have.name == c.name)
            throw std::runtime_error(
                "the assembly has a reaction case named '" + c.name +
                "' already (id " + std::to_string(have.id) +
                "): give another `name`");
        cases.push_back(std::move(c));
      }
    }
    if (cases.empty())
      throw std::runtime_error(
          "occurrence '" + occ->name + "' has no mate the statics loads" +
          (out.skipped.empty() ? std::string(" (it is in no mate)")
                               : " (" + out.skipped.front().name + ": " +
                                     out.skipped.front().why + ")"));
    // Every case solved before any is added.
    const bool turns = study->driverDof == MateDof::Rotation;
    std::vector<std::shared_ptr<const reactions::SolvedCase>> solved;
    for (const ReactionCase& c : cases)
      solved.push_back(SolveOrRefuse(state, asmDoc, c));
    ui::SnapshotAssembly(state);
    std::map<size_t, std::vector<uint64_t>> at;
    for (size_t i = 0; i < cases.size(); i++) {
      ReactionCase& c = cases[i];
      const reactions::SolvedCase& sc = *solved[i];
      const int k = reactions::JointOf(sc, c.worst->mate);
      c.id = asmDoc.AddReactionCase(c);
      WorstReactionCase row{
          .id = c.id,
          .name = c.name,
          .mate = c.worst->mate,
          .quantity = reactions::QuantityName(c.worst->quantity),
          .sample = sc.sample.value_or(0),
          .driver_deg = {},
          .driver_mm = {},
          .value = k < 0 ? 0.0
                         : reactions::QuantityOf(
                               sc.problem.joints[static_cast<size_t>(k)],
                               sc.solution.joints[static_cast<size_t>(k)],
                               c.worst->quantity)};
      if (turns)
        row.driver_deg = angles::ToDegrees(sc.driver);
      else
        row.driver_mm = sc.driver;
      at[row.sample].push_back(c.id);
      out.cases.push_back(std::move(row));
    }
    for (auto& [sample, ids] : at)
      if (ids.size() > 1)
        out.shared_instants.push_back({sample, std::move(ids)});
    return remote::Answer(out);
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
                            .sample = {},
                            .driver_deg = {},
                            .driver_mm = {},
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
        row.sample = s->sample;
        DriverOf(asmDoc, c, *s, row.driver_deg, row.driver_mm);
      } else {
        row.refused = why;
      }
      out.cases.push_back(std::move(row));
    }
    return remote::Answer(out);
  }
  if (m == "mate_reactions") {
    // rpc-params: loads, gravity, acceleration_g, hold, speed_rpm
    // rpc-params: speed_mm_s, configuration
    AssemblyDocument& asmDoc = NeedAssembly(state, m);
    for (const char* k : {"loads", "gravity", "acceleration_g", "hold",
                          "speed_rpm", "speed_mm_s"})
      if (p.contains(k))
        (void)p.at(k);
    const reactions::Request request = reactions::ParseRequest(p.raw_view());
    std::optional<uint64_t> named;
    if (p.contains("configuration"))
      named = ReadConfiguration(p.at("configuration"), asmDoc);
    // Which quantities `worst` names: force unless asked.
    std::vector<reactions::Quantity> quantities;
    if (p.contains("quantities")) {
      if (!p.contains("study"))
        throw std::runtime_error("quantities pick what `worst` names over a "
                                 "motion study's run: name the `study`");
      for (const json& q : p.at("quantities")) {
        if (!q.is_string())
          throw std::runtime_error("quantities is a list of words (force, "
                                   "shear, axial, moment, bending, torque, "
                                   "hold); got " +
                                   q.dump());
        const reactions::Quantity w =
            reactions::ParseQuantity(q.get<std::string>());
        if (std::find(quantities.begin(), quantities.end(), w) ==
            quantities.end())
          quantities.push_back(w);
      }
      if (quantities.empty())
        throw std::runtime_error("quantities names one or more; omit it for "
                                 "force");
    } else {
      quantities.push_back(reactions::Quantity::Force);
    }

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

    reactions::CheckSpeed(request, asmDoc, study);
    // Solved under the configuration named, else the study's, else the
    // active one -- as a reaction case is.
    ReactionCase probe;
    probe.motionStudy = study != nullptr ? study->id : 0;
    probe.configuration = named;
    const std::unique_ptr<AssemblyDocument> copy =
        reactions::UnderConfiguration(
            asmDoc, reactions::CaseConfiguration(asmDoc, probe),
            ui::PartResolverFor(state), ui::AssemblyResolverFor(state),
            study == nullptr);
    const AssemblyDocument& under = copy ? *copy : asmDoc;
    const bool needMass = reactions::NeedsMass(request);
    std::optional<assembly::AssemblyMass> mass;
    if (needMass)
      mass = assembly::MassProperties(under, ui::PartResolverFor(state),
                                      ui::AssemblyResolverFor(state),
                                      ui::LaidUpResolverFor(state));
    const reactions::Prepared prep = reactions::Prepare(
        under, ui::PartResolverFor(state), ui::AssemblyResolverFor(state),
        request, mass ? &*mass : nullptr);

    MateReactionsAnswer out;
    if (study == nullptr) {
      const reactions::Problem pr = reactions::At(
          prep, [&](uint64_t id) { return under.FindById(id)->Rigid(); });
      out.poses.push_back(PoseOf(prep, pr, reactions::Solve(pr)));
      return remote::Answer(out);
    }
    const bool turns = study->driverDof == MateDof::Rotation;
    out.study = study->id;
    out.driver_unit = turns ? "deg" : "mm";
    // The samples solved, as a worst case solves them
    // (reactions::PickWorst reads the same).
    reactions::RunSolve solved;
    for (const size_t i : samples) {
      const motion::Sample& smp = run->samples[i];
      try {
        solved.problems.push_back(reactions::AtSample(prep, *run, i));
        solved.solutions.push_back(reactions::Solve(solved.problems.back()));
      } catch (const std::exception& e) {
        const std::string what = e.what();
        throw std::runtime_error(what.rfind("sample ", 0) == 0
                                     ? what
                                     : "sample " + std::to_string(i) + ": " +
                                           what);
      }
      ReactionPose pose =
          PoseOf(prep, solved.problems.back(), solved.solutions.back());
      pose.sample = i;
      pose.driver = turns ? angles::ToDegrees(smp.value) : smp.value;
      out.poses.push_back(std::move(pose));
    }
    // Per mate (in the poses' order) and quantity, the worst sample; `hold`
    // only for the mates held.
    std::vector<MateReactionWorst> w;
    if (!out.poses.empty())
      for (size_t k = 0; k < solved.problems.front().joints.size(); k++) {
        const reactions::Joint& j = solved.problems.front().joints[k];
        for (const reactions::Quantity q : quantities) {
          if (q == reactions::Quantity::Hold && !j.held)
            continue;
          const reactions::WorstAt at = reactions::PickWorst(solved, j.mate, q);
          const MateReactionRow& row = out.poses[at.sample].mates[k];
          w.push_back(MateReactionWorst{
              j.mate, j.name, reactions::QuantityName(q), samples[at.sample],
              at.value, row.force_magnitude_n, row.moment_magnitude_n_mm});
        }
      }
    out.worst = std::move(w);
    return remote::Answer(out);
  }
  return std::nullopt;
}

} // namespace remote
