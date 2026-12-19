// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "remote/RemoteSprings.h"

#include "core/Angles.h"
#include "core/MotionStudy.h"
#include "core/Occurrence.h"
#include "core/Spring.h"
#include "core/SpringEquilibrium.h"
#include "core/io/Serialization.h"
#include "ui/AppState.h"
#include "ui/MotionActions.h"
#include "ui/SpringActions.h"

#include <glm/glm.hpp>

#include <cmath>
#include <map>
#include <stdexcept>

using nlohmann::json;

namespace remote {
namespace {

// describe: one row per `m ==` branch below — extend together.
constexpr MethodDoc SpringsMethods[] = {
    {"add_spring",
     "A spring or a damper between two occurrences of the active assembly "
     "(docs/assemblies/README.md#springs). `a`, `b`: {occurrence, "
     "inner_path?, frame (a Frame's id) | point_mm (part coordinates)}. "
     "kind 'spring': free_length_mm, rate_n_per_mm (N/mm) | table "
     "[{length_mm, force_n}], preload_n? (N, the force at the free length), "
     "wire_d_mm, coil_d_mm (mean), coils; force = preload + rate (free - "
     "length), positive pushing the ends apart; solid at coils x wire. kind "
     "'damper': damping_n_s_per_mm (N*s/mm), body_d_mm, body_length_mm, "
     "rod_d_mm; bottomed at the body's length, the rod out at twice it. "
     "Either: max_length_mm?, material?, name?. kind 'torsion', no ends: "
     "`mate` (a revolute or cylindrical, id or name), rate_n_mm_per_rad, "
     "free_angle_deg, preload_n_mm?, min/max_angle_deg?, and its coil; "
     "moment = preload + rate (free - angle) N*mm about the mate's axis, "
     "angle its rotation. It writes a part (a helix "
     "and a pipe; a damper's body and rod) whose placement follows its ends "
     "at every solve: the BOM, STEP and renders take it. Refused when it "
     "would stand solid or past a limit where the assembly stands. One "
     "undo step; not in a batch (it makes a tab).",
     "kind:string, a?:object, b?:object, mate?:int|string, name?:string, "
     "free_length_mm?:number>0, rate_n_per_mm?:number>=0, table?:object[], "
     "preload_n?:number, wire_d_mm?:number>0, coil_d_mm?:number>0, "
     "coils?:number>0, damping_n_s_per_mm?:number>0, body_d_mm?:number>0, "
     "body_length_mm?:number>0, rod_d_mm?:number>0, "
     "max_length_mm?:number>0, rate_n_mm_per_rad?:number>=0, "
     "free_angle_deg?:number, preload_n_mm?:number, min_angle_deg?:number, "
     "max_angle_deg?:number, material?:string",
     NotInBatch, Returns<SpringRow>()},
    {"set_spring",
     "Change spring `spring` (id or name): any of add_spring's fields, each "
     "given replacing its own (null clears rate_n_per_mm, table, "
     "max_length_mm, min/max_angle_deg or material). Refused as add_spring "
     "is. One undo step.",
     "spring:int|string, kind?:string, a?:object, b?:object, "
     "mate?:int|string, name?:string, "
     "free_length_mm?:number>0, rate_n_per_mm?:number>=0|null, "
     "table?:object[]|null, preload_n?:number, wire_d_mm?:number>0, "
     "coil_d_mm?:number>0, coils?:number>0, damping_n_s_per_mm?:number>0, "
     "body_d_mm?:number>0, body_length_mm?:number>0, rod_d_mm?:number>0, "
     "max_length_mm?:number>0|null, rate_n_mm_per_rad?:number>=0, "
     "free_angle_deg?:number, preload_n_mm?:number, "
     "min_angle_deg?:number|null, max_angle_deg?:number|null, "
     "material?:string|null",
     NoFlags, Returns<SpringRow>()},
    {"remove_spring",
     "Remove spring `spring` (id or name) with its part and placement. One "
     "undo step; not in a batch (it deletes a tab).",
     "spring:int|string", NotInBatch, Returns<SpringRemoved>()},
    {"list_springs",
     "The active assembly's springs and dampers, each as add_spring states "
     "it, with where its ends stand (a.at_mm, b.at_mm), length_mm, force_n "
     "(N; a damper's null), solid_length_mm and state (ok, solid, "
     "over_max), or `error` when it does not stand (its part keeps its last "
     "good length). A torsion spring: angle_deg, moment_n_mm (N*mm).",
     "", ReadOnly, Returns<SpringList>()},
    {"spring_report",
     "Each spring over motion study `study`'s stored, current run: per "
     "sample its length_mm, length_per_driver (mm per degree or per mm of "
     "the driver), force_n and state (ok, solid, over_max); its range, the "
     "samples where it is solid or past its maximum, and `refused`; a "
     "torsion spring's angle_deg, angle_per_driver and moment_n_mm. A "
     "damper's force needs `driver_speed`: the driver's speed, deg/s for a "
     "turning driver, mm/s for a sliding one. `clean`: no spring refused "
     "at any sample. Changes nothing.",
     "study:int>=0, driver_speed?:number", ReadOnly, Returns<SpringReport>()},
    {"spring_equilibrium",
     "Where the active assembly comes to rest under its springs: the free "
     "revolute, slider and cylindrical mate values (none driven, held or "
     "set by a relation; one per loop's freedom) settle where the springs, "
     "`gravity` (each moving part's weight, 9.81 m/s^2 down -Z), "
     "`acceleration_g` and `loads` balance, as mate_reactions takes them; "
     "`hold`: [{mate}] stays put. Dampers carry nothing at rest. Per free "
     "DOF its start, value (deg or mm), force_left and stiffness; each "
     "spring's length_mm and force_n; the occurrences moved; `residual`. "
     "Refused naming why: no free DOF, nothing acting, neutral, unstable, "
     "unbounded, or a load the springs can't hold (a limit reached, a "
     "spring solid or past its maximum). `leave`: stay at rest (one undo "
     "step). `study`: the rest at every sample, the driver held there "
     "(docs/assemblies/README.md#the-rest-pose).",
     "loads?:object[], gravity?:bool, acceleration_g?:number[3], "
     "hold?:object[], leave?:bool, study?:int>=0",
     NoFlags, Returns<SpringEquilibriumAnswer>()},
};

AssemblyDocument& NeedAssembly(ui::AppState& state, const std::string& m) {
  if (!state.assembly)
    throw std::runtime_error(
        m + ": the active document is not an assembly -- a spring joins "
            "parts of one; switch tabs with set_active_part (see list_parts)");
  return *state.assembly;
}

std::array<double, 3> A3(const glm::dvec3& v) { return {v.x, v.y, v.z}; }

// A rest as the answer gives it: rotations in degrees, and the
// occurrences it moved from where `asmDoc` stands.
// Where each top-level occurrence stands, by id: what a rest moved it from.
using Standing = std::map<uint64_t, std::pair<std::string, glm::dmat4>>;
Standing StandingOf(const AssemblyDocument& asmDoc) {
  Standing out;
  for (const Occurrence& o : asmDoc.GetOccurrences())
    out[o.id] = {o.name, o.Rigid()};
  return out;
}

RestPose RestPoseOf(const Standing& standing, const equilibrium::Result& r) {
  RestPose out{.coordinates = {},
               .springs = {},
               .occurrences = {},
               .residual = r.residual,
               .iterations = r.iterations,
               .dampers = r.dampers,
               .note = {}};
  for (const equilibrium::Coordinate& c : r.coordinates) {
    const bool turn = c.dof == MateDof::Rotation;
    out.coordinates.push_back(
        {.mate = c.mate,
         .name = c.name,
         .dof = turn ? "rotation" : "offset",
         .unit = turn ? "deg" : "mm",
         .start = turn ? angles::ToDegrees(c.start) : c.start,
         .value = turn ? angles::ToDegrees(c.value) : c.value,
         .force_left = c.forceLeft,
         .force_unit = turn ? "N*mm" : "N",
         .stiffness = turn ? angles::ToRadians(c.stiffness) : c.stiffness});
  }
  for (const equilibrium::SpringAt& s : r.springs) {
    RestSpring row{.spring = s.spring,
                   .name = s.name,
                   .kind = s.torsion ? "torsion" : "spring",
                   .length_mm = {},
                   .force_n = {},
                   .angle_deg = {},
                   .moment_n_mm = {}};
    if (s.torsion) {
      row.angle_deg = angles::ToDegrees(s.angleRad);
      row.moment_n_mm = s.momentNmm;
    } else {
      row.length_mm = s.lengthMm;
      row.force_n = s.forceN;
    }
    out.springs.push_back(std::move(row));
  }
  for (const auto& [id, w] : r.worlds) {
    const auto it = standing.find(id);
    if (it == standing.end())
      continue;
    const glm::dmat4& was = it->second.second;
    const glm::dvec3 at(w[3]);
    const double moved = glm::length(at - glm::dvec3(was[3]));
    const double turned = glm::length(glm::dvec3(w[0]) - glm::dvec3(was[0])) +
                          glm::length(glm::dvec3(w[1]) - glm::dvec3(was[1]));
    if (moved > 1e-9 || turned > 1e-12)
      out.occurrences.push_back({id, it->second.first, A3(at), moved});
  }
  if (r.dampers > 0)
    out.note = std::to_string(r.dampers) +
               (r.dampers == 1 ? " damper carries" : " dampers carry") +
               " nothing at rest (a damper's force needs a speed) and took no "
               "part";
  return out;
}

const Spring& SpringArg(const AssemblyDocument& a, const json& v) {
  for (const Spring& s : a.GetSprings())
    if ((v.is_number_unsigned() && s.id == v.get<uint64_t>()) ||
        (v.is_string() && s.name == v.get<std::string>()))
      return s;
  std::string names;
  for (const Spring& s : a.GetSprings())
    names += (names.empty() ? "" : ", ") + s.name + " (" +
             std::to_string(s.id) + ")";
  throw std::runtime_error("no spring " + v.dump() + " here; springs: " +
                           (names.empty() ? "none" : names));
}

SpringEndRow EndRowOf(const AssemblyDocument& a, const Spring& s, bool b) {
  const SpringEnd& e = b ? s.b : s.a;
  SpringEndRow row{.occurrence = e.at.occurrenceId,
                   .inner_path = {},
                   .frame = {},
                   .point_mm = {},
                   .at_mm = {}};
  if (!e.at.innerPath.empty())
    row.inner_path = e.at.innerPath;
  if (e.pointMm)
    row.point_mm = A3(*e.pointMm);
  else
    row.frame = e.at.anchor.frameId;
  if (s.endsResolved) {
    if (const Occurrence* o = a.FindById(b ? s.endOccB : s.endOccA))
      row.at_mm = A3(glm::dvec3(o->Rigid() *
                                glm::dvec4(b ? s.endLocalB : s.endLocalA, 1)));
  }
  return row;
}

SpringRow RowOf(const AssemblyDocument& a, const Spring& s) {
  const bool torsion = s.kind == SpringKind::Torsion;
  SpringRow r{.id = s.id,
              .name = s.name,
              .kind = spring::KindName(s.kind),
              .a = {},
              .b = {},
              .mate = {},
              .rate_n_mm_per_rad = {},
              .free_angle_deg = {},
              .preload_n_mm = {},
              .min_angle_deg = {},
              .max_angle_deg = {},
              .free_length_mm = {},
              .rate_n_per_mm = {},
              .table = {},
              .preload_n = {},
              .wire_d_mm = {},
              .coil_d_mm = {},
              .coils = {},
              .damping_n_s_per_mm = {},
              .body_d_mm = {},
              .body_length_mm = {},
              .rod_d_mm = {},
              .solid_length_mm = {},
              .max_length_mm = spring::MaxLengthMm(s),
              .material = {},
              .part_id = s.partId,
              .occurrence = s.occurrenceId,
              .length_mm = {},
              .force_n = {},
              .angle_deg = {},
              .moment_n_mm = {},
              .state = {},
              .error = {}};
  if (!torsion) {
    r.a = EndRowOf(a, s, false);
    r.b = EndRowOf(a, s, true);
    r.solid_length_mm = spring::SolidLengthMm(s);
  }
  if (torsion) {
    r.mate = s.mateId;
    r.rate_n_mm_per_rad = s.rateNmmPerRad;
    r.free_angle_deg = s.freeAngleDeg;
    r.preload_n_mm = s.preloadNmm;
    r.min_angle_deg = s.minAngleDeg;
    r.max_angle_deg = s.maxAngleDeg;
    r.wire_d_mm = s.wireDMm;
    r.coil_d_mm = s.coilDMm;
    r.coils = s.coils;
  } else if (s.kind == SpringKind::Spring) {
    r.free_length_mm = s.freeLengthMm;
    r.rate_n_per_mm = s.rateNPerMm;
    if (!s.table.empty()) {
      std::vector<SpringTableRowR> t;
      for (const SpringTableRow& row : s.table)
        t.push_back({row.lengthMm, row.forceN});
      r.table = std::move(t);
    }
    r.preload_n = s.preloadN;
    r.wire_d_mm = s.wireDMm;
    r.coil_d_mm = s.coilDMm;
    r.coils = s.coils;
  } else {
    r.damping_n_s_per_mm = s.dampingNsPerMm;
    r.body_d_mm = s.bodyDMm;
    r.body_length_mm = s.bodyLengthMm;
    r.rod_d_mm = s.rodDMm;
  }
  if (!s.material.empty())
    r.material = s.material;
  if (torsion && s.endsResolved && std::isfinite(s.angleRad)) {
    r.angle_deg = angles::ToDegrees(s.angleRad);
    r.moment_n_mm = spring::MomentNmm(s, s.angleRad);
    r.state = spring::StateName(spring::StateAt(s, s.angleRad));
  } else if (s.endsResolved && std::isfinite(s.lengthMm)) {
    r.length_mm = s.lengthMm;
    r.state = spring::StateName(spring::StateAt(s, s.lengthMm));
    if (s.kind == SpringKind::Spring)
      if (const auto f = spring::ForceN(s, s.lengthMm, nullptr))
        r.force_n = *f;
  }
  if (!s.error.empty())
    r.error = s.error;
  return r;
}

// The definition's keys out of the call, each read through `p` so the
// dispatcher knows it was looked at.
json FieldsOf(const RpcParams& p) {
  json given = json::object();
  for (const std::string& k : DocumentIO::SpringFieldKeys())
    if (p.contains(k))
      given[k] = p.at(k);
  return given;
}

// `base` with the fields `p` gives (add_spring's and set_spring's). A new
// spring needs its kind and both ends. A kind changed clears the other
// kind's fields: they would be refused beside it, and were never stated
// for it.
Spring SpringFromParams(const AssemblyDocument& asmDoc, const RpcParams& p,
                        Spring base, bool adding) {
  json given = FieldsOf(p);
  const auto kindOf = [&]() -> std::optional<SpringKind> {
    if (!given.contains("kind"))
      return std::nullopt;
    const std::string k = given.at("kind").get<std::string>();
    const auto kind = spring::KindFromName(k);
    if (!kind)
      throw std::runtime_error("kind '" + k + "' is not one of " +
                               spring::KindList());
    return kind;
  };
  const std::optional<SpringKind> kind = kindOf();
  if (adding && (!kind || (*kind == SpringKind::Torsion
                               ? !given.contains("mate")
                               : !given.contains("a") || !given.contains("b"))))
    throw std::runtime_error(
        "add_spring needs `kind` (" + std::string(spring::KindList()) +
        ") and its two ends `a` and `b`, or for a torsion spring its `mate`");
  // A mate by its name too, as list_mates names it.
  if (given.contains("mate") && given.at("mate").is_string()) {
    const std::string name = given.at("mate").get<std::string>();
    uint64_t id = 0;
    for (const Mate& m : asmDoc.GetMates())
      if (m.name == name)
        id = m.id;
    if (id == 0) {
      std::string names;
      for (const Mate& m : asmDoc.GetMates())
        names += (names.empty() ? "" : ", ") + m.name + " (" +
                 std::to_string(m.id) + ")";
      throw std::runtime_error("no mate '" + name + "' here; mates: " +
                               (names.empty() ? "none" : names));
    }
    given["mate"] = id;
  }
  if (!adding && kind && *kind != base.kind) {
    // A kind changed clears the other kind's fields; a torsion spring has
    // no ends, nor a spring a mate.
    Spring fresh;
    fresh.name = base.name;
    if (*kind != SpringKind::Torsion && base.kind != SpringKind::Torsion) {
      fresh.a = base.a;
      fresh.b = base.b;
      fresh.maxLengthMm = base.maxLengthMm;
    }
    fresh.material = base.material;
    base = std::move(fresh);
  }
  DocumentIO::ReadSpringFields(given, base);
  return base;
}

SpringRow AnswerFor(ui::AppState& state, uint64_t id) {
  const Spring* s = state.assembly->FindSpringById(id);
  if (s == nullptr)
    throw std::runtime_error("spring " + std::to_string(id) + " is gone");
  return RowOf(*state.assembly, *s);
}

} // namespace

std::span<const MethodDoc> SpringsMethodDocs() { return SpringsMethods; }

std::vector<MotionSpring> SpringsOverRun(const AssemblyDocument& asmDoc,
                                         const motion::Result& run, bool rows,
                                         std::optional<double> driverSpeed) {
  std::vector<MotionSpring> out;
  for (const Spring& s : asmDoc.GetSprings()) {
    const bool torsion = s.kind == SpringKind::Torsion;
    MotionSpring m{.spring = s.id,
                   .name = s.name,
                   .kind = spring::KindName(s.kind),
                   .min_length_mm = {},
                   .max_length_mm = {},
                   .min_force_n = {},
                   .max_force_n = {},
                   .min_angle_deg = {},
                   .max_angle_deg = {},
                   .min_moment_n_mm = {},
                   .max_moment_n_mm = {},
                   .solid_at = {},
                   .over_max_at = {},
                   .under_min_at = {},
                   .refused = {},
                   .samples = {}};
    if (!s.endsResolved) {
      m.refused = "'" + s.name + "' does not stand: " + s.error;
      out.push_back(std::move(m));
      continue;
    }
    const spring::Ends ends{s.endOccA,   s.endOccB,   s.endLocalA,
                            s.endLocalB, s.endFrameA, s.endFrameB};
    const spring::OverRun o = spring::Over(s, ends, asmDoc, run, driverSpeed);
    if (torsion) {
      m.min_angle_deg = angles::ToDegrees(o.minLengthMm);
      m.max_angle_deg = angles::ToDegrees(o.maxLengthMm);
      m.min_moment_n_mm = o.minForceN;
      m.max_moment_n_mm = o.maxForceN;
      m.under_min_at = o.underMinAt;
    } else {
      m.min_length_mm = o.minLengthMm;
      m.max_length_mm = o.maxLengthMm;
      m.min_force_n = o.minForceN;
      m.max_force_n = o.maxForceN;
    }
    m.solid_at = o.solidAt;
    m.over_max_at = o.overMaxAt;
    if (!o.refused.empty())
      m.refused = o.refused;
    if (rows) {
      std::vector<SpringSampleRow> v;
      for (const spring::SampleRow& r : o.rows) {
        SpringSampleRow row{.sample = r.sample,
                            .driver = r.driver,
                            .solved = r.solved,
                            .length_mm = {},
                            .length_per_driver = {},
                            .force_n = {},
                            .angle_deg = {},
                            .angle_per_driver = {},
                            .moment_n_mm = {},
                            .why = {},
                            .state = spring::StateName(r.state)};
        if (torsion) {
          // Radians per driver unit here; spring_report turns a turning
          // driver's into degrees per degree.
          row.angle_deg = angles::ToDegrees(r.lengthMm);
          row.angle_per_driver = angles::ToDegrees(r.lengthPerDriver);
          row.moment_n_mm = r.forceN;
        } else {
          row.length_mm = r.lengthMm;
          row.length_per_driver = r.lengthPerDriver;
          row.force_n = r.forceN;
        }
        if (!r.forceN && !r.forceWhy.empty())
          row.why = r.forceWhy;
        v.push_back(std::move(row));
      }
      m.samples = std::move(v);
    }
    out.push_back(std::move(m));
  }
  return out;
}

std::optional<json> HandleSpringsRpc(ui::AppState& state, const std::string& m,
                                     const RpcParams& p) {
  if (m == "list_springs") {
    // rpc-params: none
    AssemblyDocument& a = NeedAssembly(state, m);
    SpringList out;
    for (const Spring& s : a.GetSprings())
      out.springs.push_back(RowOf(a, s));
    return remote::Answer(out);
  }
  if (m == "add_spring") {
    // rpc-params: kind, a, b, name, free_length_mm, rate_n_per_mm, table
    // rpc-params: preload_n, wire_d_mm, coil_d_mm, coils
    // rpc-params: damping_n_s_per_mm, body_d_mm, body_length_mm, rod_d_mm
    // rpc-params: max_length_mm, material, mate, rate_n_mm_per_rad
    // rpc-params: free_angle_deg, preload_n_mm, min_angle_deg, max_angle_deg
    Spring s = SpringFromParams(NeedAssembly(state, m), p, Spring{}, true);
    std::string why;
    const uint64_t id = ui::AddSpring(state, std::move(s), &why);
    if (id == 0)
      throw std::runtime_error("add_spring: " + why);
    return remote::Answer(AnswerFor(state, id));
  }
  if (m == "set_spring") {
    // rpc-params: spring, kind, a, b, name, free_length_mm, rate_n_per_mm
    // rpc-params: table, preload_n, wire_d_mm, coil_d_mm, coils
    // rpc-params: damping_n_s_per_mm, body_d_mm, body_length_mm, rod_d_mm
    // rpc-params: max_length_mm, material, mate, rate_n_mm_per_rad
    // rpc-params: free_angle_deg, preload_n_mm, min_angle_deg, max_angle_deg
    AssemblyDocument& a = NeedAssembly(state, m);
    const uint64_t id = SpringArg(a, p.at("spring")).id;
    Spring s = SpringFromParams(a, p, SpringArg(a, p.at("spring")), false);
    std::string why;
    if (!ui::SetSpring(state, id, std::move(s), &why))
      throw std::runtime_error("set_spring: " + why);
    return remote::Answer(AnswerFor(state, id));
  }
  if (m == "remove_spring") {
    // rpc-params: spring
    AssemblyDocument& a = NeedAssembly(state, m);
    const uint64_t id = SpringArg(a, p.at("spring")).id;
    std::string why;
    if (!ui::RemoveSpring(state, id, &why))
      throw std::runtime_error("remove_spring: " + why);
    return remote::Answer(SpringRemoved{id});
  }
  if (m == "spring_report") {
    // rpc-params: study, driver_speed
    AssemblyDocument& a = NeedAssembly(state, m);
    const uint64_t id = p.at("study").get<uint64_t>();
    const MotionStudy* study = a.FindMotionStudyById(id);
    if (study == nullptr) {
      std::string have;
      for (const MotionStudy& s : a.GetMotionStudies())
        have += (have.empty() ? "" : ", ") + std::to_string(s.id) + " (" +
                s.name + ")";
      throw std::runtime_error(
          "no motion study with id " + std::to_string(id) +
          "; studies here: " + (have.empty() ? "none" : have));
    }
    std::optional<double> speed;
    if (p.contains("driver_speed")) {
      const json& v = p.at("driver_speed");
      if (!v.is_number() || !std::isfinite(v.get<double>()))
        throw std::runtime_error("driver_speed is a number: deg/s for a "
                                 "turning driver, mm/s for a sliding one");
      speed = v.get<double>();
    }
    const motion::Result* run = ui::MotionResultFor(state, id);
    if (run == nullptr || ui::MotionResultStale(state, id))
      throw std::runtime_error(
          "spring_report reads a stored run, and study " + std::to_string(id) +
          " has " +
          (run ? "a stale one (" + ui::MotionStaleWhy(state, id) + ")"
               : std::string("none")) +
          ": run_motion_study first");
    const bool turns = study->driverDof == MateDof::Rotation;
    SpringReport out{.study = id,
                     .driver_unit = turns ? "deg" : "mm",
                     .driver_speed = speed,
                     .clean = true,
                     .springs = {}};
    // The run's values are radians for a turning driver: a speed in deg/s
    // is radians/s here, and the rate per driver unit is per degree.
    const std::optional<double> perDriver =
        speed
            ? std::optional<double>(turns ? angles::ToRadians(*speed) : *speed)
            : std::nullopt;
    out.springs = SpringsOverRun(a, *run, true, perDriver);
    for (MotionSpring& ms : out.springs) {
      if (ms.refused)
        out.clean = false;
      if (turns && ms.samples)
        for (SpringSampleRow& r : *ms.samples) {
          r.driver = angles::ToDegrees(r.driver);
          if (r.length_per_driver)
            r.length_per_driver = angles::ToRadians(*r.length_per_driver);
          if (r.angle_per_driver)
            r.angle_per_driver = angles::ToRadians(*r.angle_per_driver);
        }
    }
    return remote::Answer(out);
  }
  if (m == "spring_equilibrium") {
    // rpc-params: loads, gravity, acceleration_g, hold, leave, study
    AssemblyDocument& a = NeedAssembly(state, m);
    for (const char* k : {"loads", "gravity", "acceleration_g", "hold"})
      if (p.contains(k))
        (void)p.at(k);
    const reactions::Request request = reactions::ParseRequest(p.raw_view());
    const bool leave = p.value("leave", false);
    SpringEquilibriumAnswer out{.rest = {},
                                .left = false,
                                .study = {},
                                .driver_unit = {},
                                .samples = {},
                                .refused_samples = {}};
    if (p.contains("study")) {
      if (leave)
        throw std::runtime_error(
            "spring_equilibrium: `leave` stands the assembly at one rest, and "
            "a study has one per sample; leave it out with `study`");
      const uint64_t id = p.at("study").get<uint64_t>();
      const Standing standing = StandingOf(a);
      const auto rows = ui::SettleSpringsOver(state, request, id);
      const MotionStudy* study = a.FindMotionStudyById(id);
      const bool turns = study->driverDof == MateDof::Rotation;
      out.study = id;
      out.driver_unit = turns ? "deg" : "mm";
      out.samples.emplace();
      size_t refused = 0;
      for (const equilibrium::SampleRest& r : rows) {
        RestSample row{.sample = r.sample,
                       .driver = turns ? angles::ToDegrees(r.driver) : r.driver,
                       .rest = {},
                       .refused = {}};
        if (r.rest)
          row.rest = RestPoseOf(standing, *r.rest);
        else {
          row.refused = r.refused;
          refused++;
        }
        out.samples->push_back(std::move(row));
      }
      out.refused_samples = refused;
      return remote::Answer(out);
    }
    // Read before `leave` moves it: what each occurrence moved from.
    const Standing before = StandingOf(a);
    const equilibrium::Result rest = ui::SettleSprings(state, request, leave);
    out.rest = RestPoseOf(before, rest);
    out.left = leave;
    return remote::Answer(out);
  }
  return std::nullopt;
}

} // namespace remote
