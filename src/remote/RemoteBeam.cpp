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

json V3(const glm::dvec3& v) { return json::array({v.x, v.y, v.z}); }
json V3(const std::array<double, 6>& v, int off) {
  return json::array({v[off], v[off + 1], v[off + 2]});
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
    throw std::runtime_error(std::string("points_mm is a couple's; a ") + type +
                             " acts at one point (point_mm)");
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

  // --- the type's own -------------------------------------------------
  if (l.type != LT::Held)
    refuse("hold", "hold is a held support's");
  if (l.type != LT::Force)
    refuse("force_n", "force_n is a force's");
  if (l.type != LT::Moment)
    refuse("moment_nmm", "moment_nmm is a moment's");
  if (l.type != LT::Couple)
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
  if (fem::IsSupport(l.type)) {
    refuse("case", "a support holds in every case");
  } else if (p.contains("case")) {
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
  } else if (!study.loadCases.empty()) {
    throw std::runtime_error("the study has load cases, so a load names its "
                             "case");
  }
  if (const std::string why = fem::LoadModelRefusal(study.model, l);
      !why.empty())
    throw std::runtime_error(why);

  // --- the anchor resolves onto the frame, now ------------------------
  fem::beam::PartMembers members = fem::beam::MembersOfPart(part);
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

json BeamResultsJson(const RpcParams& p, const fem::Study& study,
                     const fem::StudyRuntime& rt, bool stale, bool probes) {
  const fem::beam::StudyRun& run = *rt.beam;
  const fem::beam::FrameModel& model = run.model;
  const bool withNodes = probes && p.value("nodes", false);
  // The probe: a least-squares rotation of points about an axis.
  struct Probe {
    std::vector<int> nodes;
    double offset = 0.0;
    glm::dvec3 origin{0.0}, axis{0.0};
  };
  std::optional<Probe> probe;
  if (probes && p.contains("rotation")) {
    const json& r = p.at("rotation");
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

  json out{{"type", "static"},
           {"model", "beam"},
           {"solver", rt.solver},
           {"solve_seconds", rt.solveSeconds},
           {"stale", stale},
           {"nodes", model.nodes.size()},
           {"elements", model.elements.size()},
           {"dof", run.solution.dof},
           {"max_von_mises", rt.maxVonMises},
           {"max_vm_body", rt.maxVmBody},
           {"max_vm_at", V3(rt.maxVmAt)},
           {"max_displacement", rt.maxDisplacement},
           {"max_disp_at", V3(rt.maxDispAt)}};
  // The frame as modelled.
  double pathMass = 0.0;
  json members = json::array();
  for (const fem::beam::ModelMember& m : model.members) {
    pathMass += m.section.area * m.pathLength * m.material.densityKgM3 * 1e-9;
    members.push_back({{"name", m.body},
                       {"member", m.name},
                       {"od_mm", m.section.od},
                       {"wall_mm", m.section.wall},
                       {"material", m.material.name},
                       {"path_length_mm", m.pathLength},
                       {"modelled_mm", json::array({m.span[0], m.span[1]})},
                       {"elements", m.elements.size()}});
  }
  json joints = json::array();
  for (const fem::beam::ModelJoint& j : model.joints)
    joints.push_back({{"members", json::array({model.members[j.joint.a].body,
                                               model.members[j.joint.b].body})},
                      {"kind", tube::FrameJointKindName(j.joint.kind)},
                      {"at_mm", V3(j.joint.pb)},
                      {"eccentricity_mm", j.joint.eccentricity},
                      {"linked", j.linked}});
  json loose = json::array();
  for (const tube::FrameJoints::Loose& u : model.unattached)
    loose.push_back(
        {{"member", model.members[u.member].body},
         {"end", u.end == 0 ? "start" : "end"},
         {"nearest_path_mm",
          std::isfinite(u.nearest) ? json(u.nearest) : json(nullptr)}});
  json notModelled = json::array();
  for (const auto& [name, why] : model.notModelled)
    notModelled.push_back({{"body", name}, {"why", why}});
  out["frame"] = {{"members", std::move(members)},
                  {"joints", std::move(joints)},
                  {"unattached", std::move(loose)},
                  {"not_modelled", std::move(notModelled)},
                  {"mass_kg", model.MassKg()},
                  {"path_mass_kg", pathMass},
                  {"mass_basis",
                   "mass_kg is the model's, each section times its length "
                   "node to node; path_mass_kg the whole design paths "
                   "(a mitred end's overrun included); the cut list's "
                   "lengths are the metal's"}};

  json cases = json::array();
  double worstFos = std::numeric_limits<double>::infinity();
  std::string worstMember, worstCase;
  bool anyYield = false;
  for (size_t c = 0; c < run.solution.cases.size(); c++) {
    const fem::beam::CaseResult& r = run.solution.cases[c];
    const std::vector<fem::beam::MemberPeak> peaks =
        fem::beam::MemberPeaks(model, r);
    json mem = json::array();
    double peak = 0.0, fibrePeak = 0.0;
    std::string peakAt, fibreAt;
    for (size_t k = 0; k < peaks.size(); k++) {
      const fem::beam::MemberPeak& pk = peaks[k];
      json row{{"name", model.members[k].body},
               {"axial_n", pk.axial},
               {"shear_n", pk.shear},
               {"torque_nmm", pk.torque},
               {"moment_nmm", pk.moment},
               {"axial_stress_mpa", pk.axialStress},
               {"bending_stress_mpa", pk.bendingStress},
               {"combined_stress_mpa", pk.combined},
               {"at_mm", pk.combinedAtMm},
               {"fibre_stress_mpa", pk.fibre},
               {"fibre_at_mm", pk.fibreAtMm}};
      row["factor_of_safety"] =
          pk.factorOfSafety > 0.0 ? json(pk.factorOfSafety) : json(nullptr);
      if (pk.factorOfSafety > 0.0) {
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
      mem.push_back(std::move(row));
    }
    json reactions = json::array();
    for (const auto& [id, f] : r.reactions)
      reactions.push_back(
          {{"load", id}, {"force_n", V3(f, 0)}, {"moment_nmm", V3(f, 3)}});
    json points = json::array();
    for (const fem::Load& l : study.loads) {
      if (fem::IsSupport(l.type))
        continue;
      if (!study.loadCases.empty() && l.loadCase != r.name)
        continue;
      for (const auto& [id, nodes] : run.loadNodes) {
        if (id != l.id)
          continue;
        json at = json::array();
        for (const int n : nodes)
          at.push_back({{"at_mm", V3(model.nodes[n].p)},
                        {"displacement_mm", V3(r.u[n], 0)},
                        {"rotation_rad", V3(r.u[n], 3)}});
        points.push_back({{"load", l.id},
                          {"type", fem::LoadTypeToString(l.type)},
                          {"points", std::move(at)}});
      }
    }
    double dmax = 0.0;
    for (const auto& u : r.u)
      dmax = std::max(dmax, std::sqrt(u[0] * u[0] + u[1] * u[1] + u[2] * u[2]));
    json cj{{"name", r.name},
            {"members", std::move(mem)},
            {"max_combined_stress_mpa", peak},
            {"max_at", peakAt},
            {"max_fibre_stress_mpa", fibrePeak},
            {"max_fibre_at", fibreAt},
            {"max_displacement_mm", dmax},
            {"reactions", std::move(reactions)},
            {"load_points", std::move(points)},
            {"residual", r.residual}};
    if (withNodes) {
      json nodes = json::array();
      for (size_t n = 0; n < model.nodes.size(); n++)
        nodes.push_back({{"at_mm", V3(model.nodes[n].p)},
                         {"displacement_mm", V3(r.u[n], 0)},
                         {"rotation_rad", V3(r.u[n], 3)}});
      cj["nodes"] = std::move(nodes);
    }
    if (probe) {
      const double theta = fem::beam::RotationAbout(r, model, probe->nodes,
                                                    probe->origin, probe->axis);
      json pj{{"rotation_deg", angles::ToDegrees(theta)},
              {"nodes", probe->nodes.size()},
              {"farthest_point_from_its_node_mm", probe->offset}};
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
        pj["torque_nm"] = about->torqueNmm * 1e-3 * sign;
        pj["torsional_stiffness_nm_per_deg"] =
            about->torqueNmm * 1e-3 * sign / angles::ToDegrees(theta);
      } else {
        pj["torsional_stiffness_nm_per_deg"] = nullptr;
        pj["why_no_stiffness"] =
            count == 0 ? "the case has no couple about this axis"
                       : "the case has more than one couple about this axis";
      }
      cj["rotation"] = std::move(pj);
    }
    cases.push_back(std::move(cj));
  }
  out["cases"] = std::move(cases);
  out["not_checked"] = json::array(
      {"a bent tube's extra flexibility (the ovalisation Karman's factor "
       "describes) and its wall thinned on the outside of the bend: each bend "
       "is a chain of straight elements of the tube's own section, stiffer "
       "and stronger than the bent metal",
       "the joints' own flexibility and the stress concentration at a weld: "
       "a joint is rigid, and a member's stress is its section's, not the "
       "peak a shell model of the joint would find",
       "buckling of a member or of the frame (a beam study is linear static)",
       "any body that is not a tube member (listed in frame.not_modelled): "
       "a tab, a gusset or a panel left out is a lower bound on stiffness"});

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
    receipt::Claim cl("no member yields (factor of safety >= 1)", solver,
                      worstFos >= 1.0 ? receipt::Verdict::Pass
                                      : receipt::Verdict::Fail);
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
  AttachReceipt(out, rec);
  return out;
}

double BeamProbe(const fem::StudyRuntime& rt, const std::string& quantity,
                 const std::string& member, const glm::dvec3* at,
                 std::string* unit) {
  const fem::beam::StudyRun& run = *rt.beam;
  const fem::beam::FrameModel& model = run.model;
  if (quantity == "member_stress" || quantity == "member_fos") {
    const int k = model.FindMember(member);
    if (k < 0) {
      std::string names;
      for (const auto& m : model.members)
        names += (names.empty() ? "" : ", ") + m.body;
      throw std::runtime_error("the frame has no member '" + member +
                               "' (it has " + names + ")");
    }
    double worst = quantity == "member_fos"
                       ? std::numeric_limits<double>::infinity()
                       : 0.0;
    for (const fem::beam::CaseResult& r : run.solution.cases) {
      const fem::beam::MemberPeak pk = fem::beam::MemberPeaks(model, r)[k];
      if (quantity == "member_stress")
        worst = std::max(worst, pk.combined);
      else if (pk.factorOfSafety > 0.0)
        worst = std::min(worst, pk.factorOfSafety);
    }
    if (quantity == "member_fos" && !std::isfinite(worst))
      throw std::runtime_error(member + "'s material has no yield strength, "
                                        "so it has no factor of safety");
    if (unit)
      *unit = quantity == "member_fos" ? "x" : "MPa";
    return worst;
  }
  if (quantity == "displacement") {
    if (at == nullptr)
      throw std::runtime_error("a beam study's displacement is read at a "
                               "point: at_mm [x, y, z]");
    const int n = fem::beam::NearestNode(model, *at);
    double worst = 0.0;
    for (const fem::beam::CaseResult& r : run.solution.cases)
      worst = std::max(worst,
                       std::sqrt(r.u[n][0] * r.u[n][0] + r.u[n][1] * r.u[n][1] +
                                 r.u[n][2] * r.u[n][2]));
    if (unit)
      *unit = "mm";
    return worst;
  }
  throw std::runtime_error("a beam study's probe reads member_stress or "
                           "member_fos (with member) or displacement (at "
                           "at_mm); '" +
                           quantity + "' is not one");
}

} // namespace remote
