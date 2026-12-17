// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "remote/RemoteBeam.h"

#include "core/Angles.h"
#include "core/Document.h"
#include "core/Receipt.h"
#include "core/fem/FemBeamStudy.h"
#include "core/fem/FemSolver.h"
#include "remote/RemoteHelpers.h"
#include "remote/RpcParams.h"

#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>

using json = nlohmann::json;

namespace remote {
namespace {

// One coordinate: a number, or the text of an expression of the variables,
// evaluated now so a name the part does not have is refused here.
ExprValue Coordinate(const json& v, const SymbolTable& symbols,
                     const std::string& what) {
  ExprValue out;
  if (v.is_number()) {
    out = v.get<double>();
    return out;
  }
  if (v.is_string()) {
    out.expr = v.get<std::string>();
    std::string why;
    if (!EvaluateSlot(ExprSlot(out, ExprQuantity::Length, what), symbols, &why))
      throw std::runtime_error(what + " '" + out.expr + "': " + why);
    return out;
  }
  throw std::runtime_error(what + " is a number (mm) or an expression of the "
                                  "variables, as text");
}

std::array<ExprValue, 3> PointOf(const json& v, const SymbolTable& symbols,
                                 const std::string& what) {
  if (!v.is_array() || v.size() != 3)
    throw std::runtime_error("'" + what + "' must be [x, y, z] (mm); got " +
                             v.dump());
  return {Coordinate(v[0], symbols, what + "[0]"),
          Coordinate(v[1], symbols, what + "[1]"),
          Coordinate(v[2], symbols, what + "[2]")};
}

std::array<double, 3> V3(const glm::dvec3& v) { return {v.x, v.y, v.z}; }
std::array<double, 3> V3(const std::array<double, 6>& v, int off) {
  return {v[off], v[off + 1], v[off + 2]};
}

} // namespace

void ReadBeamLoad(const RpcParams& p, fem::Load& l, const Document& part,
                  const fem::Study& study, const SymbolTable& symbols) {
  using LT = fem::LoadType;
  const std::string type = fem::LoadTypeToString(l.type);
  if (!fem::IsBeamLoad(l.type))
    throw std::runtime_error(std::string("a ") + type +
                             " load is a solid study's; a beam study takes " +
                             fem::kBeamLoadTypeNames +
                             ", each at a point on the frame (point_mm)");
  const auto refuse = [&](const char* key, const std::string& why) {
    if (p.contains(key))
      throw std::runtime_error(std::string("a ") + type +
                               " load on a beam study does not take `" + key +
                               "`" + (why.empty() ? "" : ": " + why));
  };
  for (const char* key : {"face", "region", "occurrence", "contact_with"})
    refuse(key, "it is anchored at a point (point_mm) or a joint");
  for (const char* key :
       {"magnitude", "magnitude_expr", "fix_rotation", "friction", "frame",
        "dx_mm", "dy_mm", "dz_mm", "dx_mm_expr", "dy_mm_expr", "dz_mm_expr",
        "force_n_expr"})
    refuse(key, "");

  // --- a spread load: a wrench at a point, carried to points ----------
  if (l.type == LT::Spread) {
    for (const char* key : {"joint", "hold", "torque_nmm", "torque_nmm_expr",
                            "axis_origin_mm", "axis_dir", "direction"})
      refuse(key, "a spread load is {point_mm, force_n, moment_nmm?, "
                  "points_mm, link?}");
    if (!p.contains("point_mm") || !p.contains("points_mm") ||
        !p.contains("force_n"))
      throw std::runtime_error(
          "a spread load is the force (force_n [x, y, z], N) and moment "
          "(moment_nmm, N*mm, optional) acting at point_mm, carried to "
          "points_mm by forces alone: all of point_mm, force_n and "
          "points_mm");
    l.atMm = PointOf(p.at("point_mm"), symbols, "point_mm");
    const json& pts = p.at("points_mm");
    if (!pts.is_array() || pts.empty())
      throw std::runtime_error("points_mm is a list of [x, y, z] (mm), one "
                               "or more");
    for (size_t i = 0; i < pts.size(); i++)
      l.pointsMm.push_back(
          PointOf(pts[i], symbols, "points_mm[" + std::to_string(i) + "]"));
    l.forceN = Vec3Param(p.at("force_n"), "force_n");
    if (p.contains("moment_nmm"))
      l.momentNmm = Vec3Param(p.at("moment_nmm"), "moment_nmm");
    // What the run would refuse, refused now: points that cannot carry
    // the moment.
    std::vector<glm::dvec3> at;
    for (const auto& pt : l.pointsMm)
      at.push_back({pt[0].value, pt[1].value, pt[2].value});
    std::string why;
    if (fem::beam::SpreadForces(
            at, {l.atMm[0].value, l.atMm[1].value, l.atMm[2].value}, l.forceN,
            l.momentNmm, &why)
            .empty())
      throw std::runtime_error("a spread load: " + why);
    if (p.contains("link")) {
      if (!p.at("link").is_boolean())
        throw std::runtime_error("link is true or false");
      l.link = p.at("link").get<bool>();
    }
  } else {
    // --- the anchor -----------------------------------------------------
    const int anchors = (p.contains("point_mm") ? 1 : 0) +
                        (p.contains("points_mm") ? 1 : 0) +
                        (p.contains("joint") ? 1 : 0);
    if (anchors != 1)
      throw std::runtime_error(
          std::string("a ") + type +
          " load on a beam study is anchored by exactly one of point_mm "
          "([x, y, z], mm), points_mm (a couple's points) or joint ([member, "
          "member])");
    if (l.type == LT::Couple && !p.contains("points_mm"))
      throw std::runtime_error("a couple acts through two points or more: "
                               "points_mm [[x, y, z], ...] (mm)");
    if (l.type != LT::Couple && p.contains("points_mm"))
      throw std::runtime_error(std::string("points_mm is a couple's; a ") +
                               type + " acts at one point (point_mm)");
    if (p.contains("point_mm"))
      l.pointsMm.push_back(PointOf(p.at("point_mm"), symbols, "point_mm"));
    if (p.contains("points_mm")) {
      const json& pts = p.at("points_mm");
      if (!pts.is_array())
        throw std::runtime_error("points_mm is a list of [x, y, z] (mm)");
      for (size_t i = 0; i < pts.size(); i++)
        l.pointsMm.push_back(
            PointOf(pts[i], symbols, "points_mm[" + std::to_string(i) + "]"));
    }
    if (p.contains("joint")) {
      const json& j = p.at("joint");
      if (!j.is_array() || j.size() != 2 || !j[0].is_string() ||
          !j[1].is_string())
        throw std::runtime_error("joint is [member, member]: two members by "
                                 "name (their bodies' or their Pipes')");
      l.joint = {j[0].get<std::string>(), j[1].get<std::string>()};
    }
    if (p.contains("link")) {
      if (!p.at("link").is_boolean())
        throw std::runtime_error("link is true or false");
      if (p.contains("joint"))
        throw std::runtime_error("link ties a point to the frame; a joint is "
                                 "on it already");
      l.link = p.at("link").get<bool>();
    }
  }

  // --- the type's own -------------------------------------------------
  if (l.type != LT::Held)
    refuse("hold", "hold is a held support's");
  if (l.type != LT::Force && l.type != LT::Spread)
    refuse("force_n", "force_n is a force's or a spread load's");
  if (l.type != LT::Moment && l.type != LT::Spread)
    refuse("moment_nmm", "moment_nmm is a moment's or a spread load's");
  if (l.type != LT::Couple && l.type != LT::Spread)
    for (const char* key : {"torque_nmm", "torque_nmm_expr", "axis_origin_mm",
                            "axis_dir", "direction"})
      refuse(key, std::string(key).starts_with("direction")
                      ? "a force's is force_n [x, y, z]"
                      : "it is a couple's");
  if (l.type == LT::Held) {
    if (!p.contains("hold") || !p.at("hold").is_array())
      throw std::runtime_error("a held support names what it holds: hold, "
                               "any of x, y, z, rx, ry, rz");
    for (const json& d : p.at("hold")) {
      int k = -1;
      for (int i = 0; i < 6; i++)
        if (d.is_string() && d.get<std::string>() == fem::kBeamDofNames[i])
          k = i;
      if (k < 0)
        throw std::runtime_error("hold names " + d.dump() +
                                 "; a held beam support holds x, y, z, rx, "
                                 "ry or rz");
      bool& slot = k < 3 ? l.hold[k] : l.holdRotation[k - 3];
      if (slot)
        throw std::runtime_error("hold names " +
                                 std::string(fem::kBeamDofNames[k]) + " twice");
      slot = true;
    }
  }
  const auto vector = [&](const char* key, const char* unit) {
    if (!p.contains(key))
      throw std::runtime_error(std::string("a ") + type + " needs `" + key +
                               "`, [x, y, z] (" + unit + ")");
    const glm::dvec3 v = Vec3Param(p.at(key), key);
    if (glm::length(v) <= 0.0)
      throw std::runtime_error(std::string("`") + key + "` is zero");
    l.magnitude = ExprValue(glm::length(v));
    l.direction = v / glm::length(v);
  };
  if (l.type == LT::Force)
    vector("force_n", "N");
  if (l.type == LT::Moment)
    vector("moment_nmm", "N*mm");
  if (l.type == LT::Couple) {
    if (!ExprParam(p, "torque_nmm", l.magnitude, symbols))
      throw std::runtime_error("a couple needs torque_nmm (N*mm, "
                               "right-handed about axis_dir)");
    if (!p.contains("axis_origin_mm") || !p.contains("axis_dir"))
      throw std::runtime_error("a couple turns about an axis: axis_origin_mm "
                               "([x, y, z], mm) and axis_dir");
    l.axisOrigin = Vec3Param(p.at("axis_origin_mm"), "axis_origin_mm");
    l.axisDirection = Vec3Param(p.at("axis_dir"), "axis_dir");
    if (!l.HasAxis())
      throw std::runtime_error("axis_dir is zero");
    if (p.contains("direction")) {
      l.direction = Vec3Param(p.at("direction"), "direction");
      if (glm::length(l.direction) <= 0.0)
        throw std::runtime_error("direction is zero");
      l.hasDirection = true;
    }
  }

  // --- its case --------------------------------------------------------
  // A support may hold in one case only, naming it; one naming none holds
  // in every case (docs/simulation/README.md#supports-per-load-case).
  if (p.contains("case")) {
    l.loadCase = p.at("case").get<std::string>();
    if (study.FindLoadCase(l.loadCase) < 0) {
      std::string names;
      for (const fem::LoadCase& c : study.loadCases)
        names += (names.empty() ? "" : ", ") + c.name;
      throw std::runtime_error("the study has no load case '" + l.loadCase +
                               "'" +
                               (names.empty() ? std::string(" (it has none)")
                                              : " (it has " + names + ")"));
    }
  } else if (!study.loadCases.empty() && !fem::IsSupport(l.type)) {
    throw std::runtime_error("the study has load cases, so a load names its "
                             "case");
  }
  if (const std::string why = fem::LoadModelRefusal(study.model, l);
      !why.empty())
    throw std::runtime_error(why);

  // --- the anchor resolves onto the frame, now ------------------------
  fem::beam::PartMembers members = fem::beam::MembersOfPart(part);
  if (!members.refused.empty())
    throw std::runtime_error(members.refused);
  if (members.members.empty())
    throw std::runtime_error("this part has no tube members to anchor on: a "
                             "member is a Pipe swept along a bent path");
  std::vector<fem::beam::Anchor> anchors_;
  if (l.OnJoint()) {
    fem::beam::Anchor a;
    a.joint = l.joint;
    anchors_.push_back(a);
  }
  for (const auto& pt : l.pointsMm) {
    fem::beam::Anchor a;
    a.point = glm::dvec3(pt[0].value, pt[1].value, pt[2].value);
    a.link = l.link;
    anchors_.push_back(a);
  }
  for (fem::beam::MemberInput& m : members.members) {
    // Geometry only: the anchor's question is where, not how stiff.
    m.material.youngMPa = 1.0;
    m.material.poisson = 0.3;
  }
  fem::beam::FrameModel model;
  std::string why;
  if (!fem::beam::BuildFrameModel(members.members, anchors_, model, &why))
    throw std::runtime_error(why);
}

BeamStudyResult BeamResultsOf(const fem::Study& study,
                              const fem::StudyRuntime& rt, bool stale,
                              const RpcParams* probes) {
  const fem::beam::StudyRun& run = *rt.beam;
  const fem::beam::FrameModel& model = run.model;
  const bool withNodes = probes && probes->value("nodes", false);
  // The probe: a least-squares rotation of points about an axis.
  struct Probe {
    std::vector<int> nodes;
    double offset = 0.0;
    glm::dvec3 origin{0.0}, axis{0.0};
  };
  std::optional<Probe> probe;
  if (probes && probes->contains("rotation")) {
    const json& r = probes->at("rotation");
    if (!r.is_object() || !r.contains("points_mm") ||
        !r.contains("axis_origin_mm") || !r.contains("axis_dir"))
      throw std::runtime_error("rotation is {points_mm: [[x, y, z], ...], "
                               "axis_origin_mm, axis_dir}");
    for (const auto& [k, v] : r.items())
      if (k != "points_mm" && k != "axis_origin_mm" && k != "axis_dir")
        throw std::runtime_error("rotation does not take `" + k +
                                 "`: it takes points_mm, axis_origin_mm, "
                                 "axis_dir");
    Probe pr;
    pr.origin = Vec3Param(r.at("axis_origin_mm"), "rotation.axis_origin_mm");
    pr.axis = Vec3Param(r.at("axis_dir"), "rotation.axis_dir");
    if (glm::length(pr.axis) <= 0.0)
      throw std::runtime_error("rotation.axis_dir is zero");
    pr.axis = glm::normalize(pr.axis);
    if (!r.at("points_mm").is_array() || r.at("points_mm").empty())
      throw std::runtime_error("rotation.points_mm is a list of [x, y, z]");
    for (const json& pt : r.at("points_mm")) {
      double d = 0.0;
      const int n = fem::beam::NearestNode(
          model, Vec3Param(pt, "rotation.points_mm"), &d);
      pr.nodes.push_back(n);
      pr.offset = std::max(pr.offset, d);
    }
    probe = pr;
  }
  // Results for some members: each a body or a Pipe name, refused naming
  // them when unknown.
  std::vector<bool> asked(model.members.size(), true);
  std::optional<std::vector<std::string>> askedNames;
  if (probes && probes->contains("members")) {
    const json& ms = probes->at("members");
    std::string known;
    for (const fem::beam::ModelMember& mm : model.members)
      known += (known.empty() ? "" : ", ") + mm.body;
    if (!ms.is_array() || ms.empty())
      throw std::runtime_error("members is a list of member names (" + known +
                               ")");
    std::fill(asked.begin(), asked.end(), false);
    askedNames.emplace();
    for (const json& n : ms) {
      if (!n.is_string())
        throw std::runtime_error("members holds names, not " + n.dump());
      const std::string name = n.get<std::string>();
      bool found = false;
      for (size_t k = 0; k < model.members.size(); k++)
        if (model.members[k].body == name || model.members[k].name == name) {
          asked[k] = true;
          found = true;
        }
      if (!found)
        throw std::runtime_error("no member is called '" + name +
                                 "': the members are " + known);
      askedNames->push_back(name);
    }
  }

  BeamStudyResult out{};
  out.type = "static";
  out.model = "beam";
  out.solver = rt.solver;
  out.solve_seconds = rt.solveSeconds;
  out.stale = stale;
  out.nodes = model.nodes.size();
  out.elements = model.elements.size();
  out.dof = run.solution.dof;
  out.max_von_mises = rt.maxVonMises;
  out.max_vm_body = rt.maxVmBody;
  out.max_vm_at = V3(rt.maxVmAt);
  out.max_displacement = rt.maxDisplacement;
  out.max_disp_at = V3(rt.maxDispAt);
  // Solved on CalculiX: how far the in-house solve of the same model is
  // (docs/simulation/README.md#a-beam-study-on-calculix).
  if (run.agreement.compared)
    out.in_house_agreement = BeamInHouseAgreement{run.agreement.displacementRel,
                                                  run.agreement.combinedRel};
  // The frame as modelled.
  double pathMass = 0.0;
  for (const fem::beam::ModelMember& m : model.members) {
    pathMass += m.section.area * m.pathLength * m.material.densityKgM3 * 1e-9;
    BeamFrameMember& row = out.frame.members.emplace_back();
    row.name = m.body;
    row.member = m.name;
    row.od_mm = m.section.od;
    row.wall_mm = m.section.wall;
    row.material = m.material.name;
    row.path_length_mm = m.pathLength;
    row.modelled_mm = {m.span[0], m.span[1]};
    row.elements = m.elements.size();
  }
  for (const fem::beam::ModelJoint& j : model.joints) {
    BeamFrameJoint& row = out.frame.joints.emplace_back();
    row.members = {model.members[j.joint.a].body,
                   model.members[j.joint.b].body};
    row.kind = tube::FrameJointKindName(j.joint.kind);
    row.at_mm = V3(j.joint.pb);
    row.eccentricity_mm = j.joint.eccentricity;
    row.linked = j.linked;
  }
  for (const tube::FrameJoints::Loose& u : model.unattached) {
    BeamFrameUnattached& row = out.frame.unattached.emplace_back();
    row.member = model.members[u.member].body;
    row.end = u.end == 0 ? "start" : "end";
    if (std::isfinite(u.nearest))
      row.nearest_path_mm = u.nearest;
  }
  for (const auto& [name, why] : model.notModelled)
    out.frame.not_modelled.push_back(BeamFrameNotModelled{name, why});
  out.frame.mass_kg = model.MassKg();
  out.frame.path_mass_kg = pathMass;
  out.frame.mass_basis =
      "mass_kg is the model's, each section times its length "
      "node to node; path_mass_kg the whole design paths "
      "(a mitred end's overrun included); the cut list's "
      "lengths are the metal's";

  double worstFos = std::numeric_limits<double>::infinity();
  std::string worstMember, worstCase;
  bool anyYield = false;
  for (size_t c = 0; c < run.solution.cases.size(); c++) {
    const fem::beam::CaseResult& r = run.solution.cases[c];
    const std::vector<fem::beam::MemberPeak> peaks =
        fem::beam::MemberPeaks(model, r);
    BeamCaseResult cj{};
    cj.name = r.name;
    const fem::beam::CaseLimits& limits = run.limits[c];
    if (limits.allowableMPa > 0.0)
      cj.allowable_mpa = limits.allowableMPa;
    cj.buckling_safety_factor = limits.bucklingSafety;
    double peak = 0.0, fibrePeak = 0.0;
    std::string peakAt, fibreAt;
    for (size_t k = 0; k < peaks.size(); k++) {
      if (!asked[k])
        continue;
      const fem::beam::MemberPeak& pk = peaks[k];
      BeamMemberPeakRow row{};
      row.name = model.members[k].body;
      row.axial_n = pk.axial;
      row.axial_max_n = pk.axialMax;
      row.axial_min_n = pk.axialMin;
      row.shear_n = pk.shear;
      row.torque_nmm = pk.torque;
      row.moment_nmm = pk.moment;
      row.axial_stress_mpa = pk.axialStress;
      row.bending_stress_mpa = pk.bendingStress;
      row.combined_stress_mpa = pk.combined;
      row.at_mm = pk.combinedAtMm;
      row.fibre_stress_mpa = pk.fibre;
      row.fibre_at_mm = pk.fibreAtMm;
      const fem::beam::MemberRatios ratios =
          fem::beam::RatiosOf(model.members[k], pk, limits);
      if (ratios.stress)
        row.stress_ratio = *ratios.stress;
      if (ratios.buckling)
        row.buckling_ratio = *ratios.buckling;
      row.buckling_length_mm = model.members[k].bucklingLengthMm;
      row.strain_energy_mj = pk.strainEnergyMJ;
      if (pk.factorOfSafety > 0.0) {
        row.factor_of_safety = pk.factorOfSafety;
        anyYield = true;
        if (pk.factorOfSafety < worstFos) {
          worstFos = pk.factorOfSafety;
          worstMember = model.members[k].body;
          worstCase = r.name;
        }
      }
      if (pk.combined > peak) {
        peak = pk.combined;
        peakAt = model.members[k].body;
      }
      if (pk.fibre > fibrePeak) {
        fibrePeak = pk.fibre;
        fibreAt = model.members[k].body;
      }
      cj.members.push_back(std::move(row));
    }
    for (const auto& [id, f] : r.reactions)
      cj.reactions.push_back(BeamReactionRow{id, V3(f, 0), V3(f, 3)});
    for (const fem::Load& l : study.loads) {
      if (fem::IsSupport(l.type))
        continue;
      if (!study.loadCases.empty() && l.loadCase != r.name)
        continue;
      for (const auto& [id, nodes] : run.loadNodes) {
        if (id != l.id)
          continue;
        BeamLoadPointsRow ptRow{};
        ptRow.load = l.id;
        ptRow.type = fem::LoadTypeToString(l.type);
        for (const int n : nodes)
          ptRow.points.push_back(BeamNodeDisplacement{
              V3(model.nodes[n].p), V3(r.u[n], 0), V3(r.u[n], 3)});
        cj.load_points.push_back(std::move(ptRow));
      }
    }
    double dmax = 0.0;
    for (const auto& u : r.u)
      dmax = std::max(dmax, std::sqrt(u[0] * u[0] + u[1] * u[1] + u[2] * u[2]));
    cj.max_combined_stress_mpa = peak;
    cj.max_at = peakAt;
    cj.max_fibre_stress_mpa = fibrePeak;
    cj.max_fibre_at = fibreAt;
    cj.max_displacement_mm = dmax;
    cj.residual = r.residual;
    if (withNodes) {
      cj.nodes.emplace();
      for (size_t n = 0; n < model.nodes.size(); n++)
        cj.nodes->push_back(BeamNodeDisplacement{V3(model.nodes[n].p),
                                                 V3(r.u[n], 0), V3(r.u[n], 3)});
    }
    if (probe) {
      const double theta = fem::beam::RotationAbout(r, model, probe->nodes,
                                                    probe->origin, probe->axis);
      BeamRotationProbe pj{};
      pj.rotation_deg = angles::ToDegrees(theta);
      pj.nodes = probe->nodes.size();
      pj.farthest_point_from_its_node_mm = probe->offset;
      // The case's one couple about the same axis: its torque over the
      // twist is the frame's torsional stiffness.
      const auto& couples = run.couples[c];
      const fem::beam::StudyRun::Couple* about = nullptr;
      int count = 0;
      for (const auto& cp : couples) {
        const glm::dvec3 off = cp.origin - probe->origin;
        const bool same =
            std::abs(std::abs(glm::dot(cp.axis, probe->axis)) - 1.0) < 1e-9 &&
            glm::length(off - probe->axis * glm::dot(off, probe->axis)) < 1e-6;
        if (same) {
          about = &cp;
          count++;
        }
      }
      if (count == 1 && std::abs(theta) > 0.0) {
        const double sign = glm::dot(about->axis, probe->axis) > 0 ? 1 : -1;
        pj.torque_nm = about->torqueNmm * 1e-3 * sign;
        pj.torsional_stiffness_nm_per_deg =
            about->torqueNmm * 1e-3 * sign / angles::ToDegrees(theta);
      } else {
        pj.torsional_stiffness_nm_per_deg.reset();
        pj.why_no_stiffness =
            count == 0 ? "the case has no couple about this axis"
                       : "the case has more than one couple about this axis";
      }
      cj.rotation = std::move(pj);
    }
    out.cases.push_back(std::move(cj));
  }
  if (askedNames)
    out.members_asked = std::move(*askedNames);
  out.not_checked = {
      "a bent tube's extra flexibility (the ovalisation Karman's factor "
      "describes) and its wall thinned on the outside of the bend: each bend "
      "is a chain of straight elements of the tube's own section, stiffer "
      "and stronger than the bent metal",
      "the joints' own flexibility and the stress concentration at a weld: "
      "a joint is rigid, and a member's stress is its section's, not the "
      "peak a shell model of the joint would find",
      "buckling past Euler's load on one straight member between its joints, "
      "pinned at both ends (buckling_ratio, null on a bent member): the "
      "frame's own buckling modes, and a compressed member's bending grown "
      "by its axial force (a beam study is linear static)",
      "any body that is not a tube member (listed in frame.not_modelled): "
      "a tab, a gusset or a panel left out is a lower bound on stiffness"};

  receipt::Receipt rec;
  const receipt::Oracle solver{"in_house/beam", rt.solver};
  if (stale) {
    rec.Unverifiable("the results describe the current geometry", solver,
                     "the part changed after this study was solved — these "
                     "numbers are the previous geometry's. Re-run the study "
                     "before believing them");
  } else if (!anyYield) {
    rec.Unverifiable("no member yields", solver,
                     "no member's material has a yield strength, so there is "
                     "no factor of safety");
  } else {
    receipt::Claim cl(
        !askedNames ? "no member yields (factor of safety >= 1)"
                    : "no member asked for yields (factor of safety >= 1)",
        solver,
        worstFos >= 1.0 ? receipt::Verdict::Pass : receipt::Verdict::Fail);
    cl.basis = receipt::Basis::Predicted;
    cl.value = worstFos;
    cl.unit = "x";
    cl.note = "Timoshenko beams on " + std::to_string(model.elements.size()) +
              " elements, rigid joints; the least is " + worstMember +
              (worstCase.empty() ? std::string() : " in case " + worstCase) +
              ", its combined stress sqrt(sigma^2 + 3 tau^2) with the axial "
              "and bending and the torsion and shear stresses each at their "
              "peak (conservative). Not the weld's stress concentration, and "
              "the bends modelled straight (not_checked)";
    rec.Add(std::move(cl));
  }
  out.receipt = ReceiptOf(rec);
  return out;
}

} // namespace remote
