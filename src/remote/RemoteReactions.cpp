// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "remote/RemoteReactions.h"

#include "core/Angles.h"
#include "core/AssemblySolve.h"
#include "core/MateReactions.h"
#include "core/MotionStudy.h"
#include "core/Occurrence.h"
#include "remote/results/ReactionResults.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/MotionActions.h"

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
     "torque on it; a flexible placement, a mate in error or a relation "
     "that is not linear is refused. `study` with `sample` | `samples` "
     "(omitted: all) reads a stored run. Per pose, per mate: force_n and "
     "moment_n_mm (what a puts on b, at b's connector origin, world), axial_n "
     "and torque_n_mm along a's connector Z, shear_n and bending_n_mm across "
     "it, on_a/on_b in each part's coordinates, `held` and `relation` along "
     "its free DOFs in a's connector axes, and `indeterminate` (the mates "
     "over-constrain: least-norm, in `shared_among`); `applied` and "
     "`ground` (about the origin) balance. Changes nothing.",
     "loads?:object[], gravity?:bool, acceleration_g?:number[3], "
     "hold?:object[], study?:int>=0, sample?:int>=0, samples?:int[]",
     remote::NoFlags, remote::Returns<MateReactionsAnswer>()},
};

AssemblyDocument& NeedAssembly(ui::AppState& state) {
  if (!state.assembly)
    throw std::runtime_error(
        "mate_reactions answers for an assembly, and the active document is "
        "not one: switch tabs with set_active_part (see list_parts)");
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
                        .unloaded = {}};
    if (j.held)
      row.held = ReactionAlongDofs{A3(r.heldForceN), A3(r.heldMomentNmm)};
    if (coupled.count(k))
      row.relation =
          ReactionAlongDofs{A3(r.relationForceN), A3(r.relationMomentNmm)};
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
  return out;
}

} // namespace

std::span<const MethodDoc> ReactionsMethodDocs() { return ReactionsMethods; }

std::optional<json> HandleReactionsRpc(ui::AppState& state,
                                       const std::string& m,
                                       const RpcParams& p) {
  if (m == "mate_reactions") {
    // rpc-params: loads, gravity, acceleration_g, hold
    AssemblyDocument& asmDoc = NeedAssembly(state);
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
      const reactions::Problem pr = reactions::At(prep, [&](uint64_t id) {
        for (const auto& [occ, w] : smp.worlds)
          if (occ == id)
            return w;
        return asmDoc.FindById(id)->Rigid();
      });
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
