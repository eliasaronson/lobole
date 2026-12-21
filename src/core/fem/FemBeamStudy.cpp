// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/fem/FemBeamStudy.h"

#include "core/fem/Calculix.h"

#include "cad/CADMaterials.h"
#include "core/Angles.h"
#include "core/Document.h"
#include "core/Expression.h"
#include "core/fem/FemSolver.h"
#include "core/fem/FemStudy.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <stdexcept>

namespace fem::beam {

int NearestNode(const FrameModel& model, const glm::dvec3& p,
                double* distance) {
  int best = -1;
  double bd = std::numeric_limits<double>::infinity();
  for (size_t i = 0; i < model.nodes.size(); i++) {
    const double d = glm::length(model.nodes[i].p - p);
    if (d < bd) {
      bd = d;
      best = static_cast<int>(i);
    }
  }
  if (distance)
    *distance = bd;
  return best;
}

namespace {

// Everything up to the solve: the study's numbers evaluated, the model with
// a node for every point, the supports and the cases. False with the
// reason, and in `code` the StudyProblem code it is.
struct Prepared {
  Study study;
  std::shared_ptr<StudyRun> run;
  std::vector<Support> supports;
  // Per support, the load case it holds in ("" = every case): a frame held
  // at other wheels in each case (docs/simulation/README.md#beam-studies).
  std::vector<std::string> supportCase;
  std::vector<CaseLoads> cases;
  std::vector<std::string> names;
  // The supports case `c` is held by.
  std::vector<Support> SupportsOf(size_t c) const {
    std::vector<Support> out;
    for (size_t i = 0; i < supports.size(); i++)
      if (supportCase[i].empty() || supportCase[i] == cases[c].name)
        out.push_back(supports[i]);
    return out;
  }
};

// The study's numbers and the part's members (StudyInputs), and the
// StudyProblem code of a refusal.
bool Gather(const Document& doc, const Study& studyIn, StudyInputs& out,
            std::string* error, std::string* code) {
  const auto failAs = [&](const char* c, std::string why) {
    if (error)
      *error = std::move(why);
    if (code)
      *code = c;
    return false;
  };
  const auto fail = [&](std::string why) {
    return failAs("plan", std::move(why));
  };
  Study& study = out.study;
  study = studyIn;
  std::string err;
  if (!EvaluateStudyExprs(study, doc.Symbols(), &err))
    return failAs("expression", err);
  if (const std::string why = StudyModelRefusal(study.model, study.type);
      !why.empty())
    return fail(why);
  for (const Load& l : study.loads)
    if (const std::string why = LoadModelRefusal(study.model, l); !why.empty())
      return failAs("anchor", "load " + std::to_string(l.id) + ": " + why);
  if (const std::string why = BeamLimitsRefusal(study); !why.empty())
    return fail(why);

  PartMembers& part = out.part;
  part = MembersOfPart(doc);
  if (!part.refused.empty())
    return fail(part.refused);
  // Each member in the material its body is solved with: the study's own,
  // else the body's library row.
  for (MemberInput& m : part.members) {
    const Body* body = nullptr;
    for (const Body& b : doc.GetBodies())
      if (b.name == m.solid)
        body = &b;
    const CADMaterials::MaterialProperties row =
        body ? StudyMaterialRow(study, *body)
             : StudyMaterialRow(study, std::string{});
    m.material.youngMPa = row.youngGPa * 1000.0;
    m.material.poisson = row.poisson;
    m.material.densityKgM3 = row.density;
    m.material.yieldMPa = row.yieldMPa;
    m.material.name = row.name;
  }
  return true;
}

// What case `c` allows (docs/simulation/README.md#what-a-case-allows): its
// own, else the study's, else the members' yields and a factor of 1. False
// with the reason for an expression that gives nothing to hold to.
bool LimitsOf(const Study& study, const LoadCase* c, CaseLimits& out,
              std::string* error) {
  const auto pick = [&](const ExprValue& own, const ExprValue& shared,
                        double none, const char* what, double& into) {
    into = none;
    for (const ExprValue* v : {&own, &shared}) {
      if (v->value == 0.0 && !v->Bound())
        continue;
      if (!(v->value > 0.0) || !std::isfinite(v->value)) {
        if (error)
          *error = std::string(what) + " '" + v->expr + "' is " +
                   std::to_string(v->value) + ", and it has to be above 0";
        return false;
      }
      into = v->value;
      return true;
    }
    return true;
  };
  const BeamLimits none;
  const BeamLimits& own = c != nullptr ? c->limits : none;
  return pick(own.allowableMPa, study.limits.allowableMPa, 0.0, "allowable_mpa",
              out.allowableMPa) &&
         pick(own.bucklingSafety, study.limits.bucklingSafety, 1.0,
              "buckling_safety_factor", out.bucklingSafety);
}

bool Prepare(const StudyInputs& in, Prepared& out, std::string* error,
             std::string* code) {
  const auto failAs = [&](const char* c, std::string why) {
    if (error)
      *error = std::move(why);
    if (code)
      *code = c;
    return false;
  };
  const auto fail = [&](std::string why) {
    return failAs("plan", std::move(why));
  };
  Study& study = out.study;
  study = in.study;
  const PartMembers& part = in.part;
  std::string err;

  // Every point a load names, in order; the model gives each a node.
  std::vector<Anchor> anchors;
  std::vector<std::pair<size_t, size_t>> range; // per load: [first, end)
  for (const Load& l : study.loads) {
    const size_t first = anchors.size();
    if (l.OnJoint()) {
      Anchor a;
      a.joint = l.joint;
      anchors.push_back(a);
    }
    for (const auto& p : l.pointsMm) {
      Anchor a;
      a.point = glm::dvec3(p[0].value, p[1].value, p[2].value);
      a.link = l.link;
      a.onBody = l.onBody;
      anchors.push_back(a);
    }
    range.push_back({first, anchors.size()});
  }
  out.run = std::make_shared<StudyRun>();
  StudyRun* run = out.run.get();
  if (!BuildFrameModel(part.members, anchors, run->model, &err))
    return failAs(part.members.empty() ? "plan" : "anchor", err);
  run->model.notModelled = part.notModelled;
  for (size_t i = 0; i < study.loads.size(); i++) {
    std::vector<int> nodes;
    for (size_t a = range[i].first; a < range[i].second; a++)
      nodes.push_back(run->model.anchorNodes[a]);
    run->loadNodes.push_back({study.loads[i].id, std::move(nodes)});
  }

  // Supports, shared by every case.
  std::vector<Support>& supports = out.supports;
  for (size_t i = 0; i < study.loads.size(); i++) {
    const Load& l = study.loads[i];
    if (!IsSupport(l.type))
      continue;
    Support s;
    s.id = l.id;
    if (l.type == LoadType::Fixed)
      s.hold.fill(true);
    else if (l.type == LoadType::Pinned)
      s.hold = {true, true, true, false, false, false};
    else
      for (int k = 0; k < 3; ++k) {
        s.hold[k] = l.hold[k];
        s.hold[3 + k] = l.holdRotation[k];
      }
    if (!l.loadCase.empty() &&
        std::none_of(study.loadCases.begin(), study.loadCases.end(),
                     [&](const LoadCase& c) { return c.name == l.loadCase; }))
      return fail("support " + std::to_string(l.id) + " names load case '" +
                  l.loadCase + "', which the study does not have");
    for (const int n : run->loadNodes[i].second) {
      s.node = n;
      supports.push_back(s);
      out.supportCase.push_back(l.loadCase);
    }
  }
  // The cases: each case's loads (every load when the study has none).
  std::vector<std::string>& names = out.names;
  if (study.loadCases.empty())
    names.push_back("");
  for (const LoadCase& c : study.loadCases)
    names.push_back(c.name);
  for (size_t c = 0; c < names.size(); c++)
    if (!LimitsOf(study,
                  study.loadCases.empty() ? nullptr : &study.loadCases[c],
                  run->limits.emplace_back(), &err))
      return failAs("expression",
                    (names[c].empty() ? std::string()
                                      : "load case '" + names[c] + "': ") +
                        err);
  std::vector<CaseLoads>& cases = out.cases;
  for (const std::string& name : names) {
    CaseLoads c;
    c.name = name;
    c.gravity = study.gravity;
    std::vector<StudyRun::Couple> couples;
    for (size_t i = 0; i < study.loads.size(); i++) {
      const Load& l = study.loads[i];
      if (IsSupport(l.type) || (!study.loadCases.empty() && l.loadCase != name))
        continue;
      const std::vector<int>& nodes = run->loadNodes[i].second;
      const double dl = glm::length(l.direction);
      if ((l.type == LoadType::Force || l.type == LoadType::Moment) &&
          dl <= 0.0)
        return fail("load " + std::to_string(l.id) + ": its direction is zero");
      const glm::dvec3 dir = dl > 0.0 ? l.direction / dl : glm::dvec3(0.0);
      if (l.type == LoadType::Force || l.type == LoadType::Moment) {
        const glm::dvec3 v = dir * l.magnitude.value;
        const int off = l.type == LoadType::Moment ? 3 : 0;
        std::array<double, 6> f{};
        for (int k = 0; k < 3; ++k)
          f[off + k] = v[k];
        c.nodal.push_back({nodes.front(), f});
      } else if (l.type == LoadType::Couple) {
        std::vector<glm::dvec3> at;
        for (const int n : nodes)
          at.push_back(run->model.nodes[n].p);
        const std::vector<glm::dvec3> forces = CoupleForces(
            at, l.axisOrigin, l.axisDirection, l.magnitude.value,
            l.hasDirection ? std::optional<glm::dvec3>(dir) : std::nullopt,
            &err);
        if (forces.empty())
          return fail("load " + std::to_string(l.id) + ": " + err);
        for (size_t k = 0; k < nodes.size(); k++)
          c.nodal.push_back(
              {nodes[k], {forces[k].x, forces[k].y, forces[k].z, 0, 0, 0}});
        couples.push_back({l.id, l.axisOrigin, glm::normalize(l.axisDirection),
                           l.magnitude.value, nodes});
      } else if (l.type == LoadType::Spread) {
        // A bolt group: the wrench at the point carried to the nodes the
        // points landed on (docs/simulation/README.md#a-spread-load).
        std::vector<glm::dvec3> at;
        for (const int n : nodes)
          at.push_back(run->model.nodes[n].p);
        const glm::dvec3 from(l.atMm[0].value, l.atMm[1].value,
                              l.atMm[2].value);
        const std::vector<glm::dvec3> forces =
            SpreadForces(at, from, l.forceN, l.momentNmm, &err);
        if (forces.empty())
          return fail("load " + std::to_string(l.id) + ": " + err);
        for (size_t k = 0; k < nodes.size(); k++)
          c.nodal.push_back(
              {nodes[k], {forces[k].x, forces[k].y, forces[k].z, 0, 0, 0}});
      }
    }
    run->couples.push_back(std::move(couples));
    cases.push_back(std::move(c));
  }
  if (supports.empty())
    return failAs("no_support",
                  "a beam study needs a support: fixed, pinned or held at a "
                  "point on the frame (add_load type: fixed, point_mm)");
  bool loaded = glm::dot(study.gravity, study.gravity) > 0.0;
  for (const CaseLoads& c : cases)
    loaded = loaded || !c.nodal.empty();
  if (!loaded)
    return failAs("no_loads", "a beam study needs a load: a force, a "
                              "moment, a couple or gravity");
  // Each case by the supports it is held by.
  for (size_t c = 0; c < cases.size(); c++) {
    const std::vector<Support> held = out.SupportsOf(c);
    const std::string which = cases[c].name.empty()
                                  ? std::string()
                                  : "load case '" + cases[c].name + "': ";
    if (held.empty())
      return failAs("no_support", which + "no support holds in it: give it one "
                                          "(add_load type: fixed, case)");
    if (const std::string free = FreeRigidMotion(run->model, held);
        !free.empty())
      return failAs("no_support", which + free);
  }
  return true;
}

// The cases grouped by the supports they are held by, each group solved on
// one factorisation, the answers put back in the study's case order.
template <class SolveFn>
bool SolveByGroups(const Prepared& p, Solution& out, SolveFn solve,
                   std::string* error) {
  std::vector<std::vector<size_t>> groups; // case indices
  std::vector<std::vector<size_t>> keys;   // their supports' indices
  for (size_t c = 0; c < p.cases.size(); c++) {
    std::vector<size_t> key;
    for (size_t i = 0; i < p.supports.size(); i++)
      if (p.supportCase[i].empty() || p.supportCase[i] == p.cases[c].name)
        key.push_back(i);
    const auto it = std::find(keys.begin(), keys.end(), key);
    if (it == keys.end()) {
      keys.push_back(key);
      groups.push_back({c});
    } else {
      groups[it - keys.begin()].push_back(c);
    }
  }
  out = Solution{};
  out.cases.resize(p.cases.size());
  for (size_t g = 0; g < groups.size(); g++) {
    std::vector<Support> held;
    for (size_t i : keys[g])
      held.push_back(p.supports[i]);
    std::vector<CaseLoads> cases;
    for (size_t c : groups[g])
      cases.push_back(p.cases[c]);
    Solution part;
    if (!solve(held, cases, part, error))
      return false;
    out.solver = part.solver;
    out.dof = std::max(out.dof, part.dof);
    for (size_t k = 0; k < groups[g].size(); k++)
      out.cases[groups[g][k]] = std::move(part.cases[k]);
  }
  return true;
}

} // namespace

std::vector<StudyProblem> CheckBeamStudy(const Document& doc,
                                         const Study& study) {
  StudyInputs in;
  Prepared p;
  std::string err, code;
  if (Gather(doc, study, in, &err, &code) && Prepare(in, p, &err, &code))
    return {};
  StudyProblem problem;
  problem.code = code;
  problem.message = err;
  return {problem};
}

bool GatherStudyInputs(const Document& doc, const Study& study,
                       StudyInputs& out, std::string* error) {
  return Gather(doc, study, out, error, nullptr);
}

bool RunBeamStudy(const Document& doc, const Study& study, StudyRuntime& rt,
                  std::string* error, const SolveOptions& options) {
  StudyInputs in;
  return GatherStudyInputs(doc, study, in, error) &&
         RunBeamStudy(in, rt, error, options);
}

bool RunBeamStudy(const StudyInputs& in, StudyRuntime& rt, std::string* error,
                  const SolveOptions& options) {
  Prepared p;
  if (!Prepare(in, p, error, nullptr))
    return false;
  const auto fail = [&](std::string why) {
    if (error)
      *error = std::move(why);
    return false;
  };
  std::string err;
  const Study& study = p.study;
  StudyRun* run = p.run.get();
  const std::vector<std::string>& names = p.names;
  if (!SolveByGroups(
          p, run->solution,
          [&](const std::vector<Support>& held,
              const std::vector<CaseLoads>& cases, Solution& sol,
              std::string* why) {
            return Solve(run->model, held, cases, sol, why);
          },
          &err))
    return fail(err);
  // On CalculiX (docs/simulation/README.md#a-beam-study-on-calculix): its
  // answer is the result, the in-house one beside it is the agreement.
  if (options.calculix) {
    Solution ccx;
    if (!SolveByGroups(
            p, ccx,
            [&](const std::vector<Support>& held,
                const std::vector<CaseLoads>& cases, Solution& sol,
                std::string* why) {
              return BeamOnCalculix(run->model, held, cases, options, sol, why);
            },
            &err))
      return fail(err);
    double dIn = 0.0, dCx = 0.0, sIn = 0.0, sCx = 0.0;
    const auto peaks = [&](const Solution& sol, double& d, double& vm) {
      for (const CaseResult& c : sol.cases) {
        for (const auto& u : c.u)
          d = std::max(d, std::sqrt(u[0] * u[0] + u[1] * u[1] + u[2] * u[2]));
        for (const auto& e : c.ends)
          vm = std::max({vm, e[0].combined, e[1].combined});
      }
    };
    peaks(run->solution, dIn, sIn);
    peaks(ccx, dCx, sCx);
    const auto rel = [](double a, double b) {
      const double m = std::max(std::abs(a), std::abs(b));
      return m > 0.0 ? std::abs(a - b) / m : 0.0;
    };
    run->agreement.compared = true;
    run->agreement.displacementRel = rel(dCx, dIn);
    run->agreement.combinedRel = rel(sCx, sIn);
    run->solution = std::move(ccx);
  }

  rt = StudyRuntime{};
  rt.solver = run->solution.solver;
  if (!study.loadCases.empty())
    rt.caseNames = names;
  for (const CaseResult& c : run->solution.cases) {
    const std::vector<MemberPeak> peaks = MemberPeaks(run->model, c);
    for (size_t k = 0; k < peaks.size(); k++)
      if (peaks[k].combined > rt.maxVonMises) {
        rt.maxVonMises = peaks[k].combined;
        rt.maxVmBody = run->model.members[k].body;
        rt.maxVmAt =
            tube::PointAlong(run->model.members[k].path, peaks[k].combinedAtMm);
      }
    for (size_t n = 0; n < c.u.size(); n++) {
      const double d = std::sqrt(c.u[n][0] * c.u[n][0] + c.u[n][1] * c.u[n][1] +
                                 c.u[n][2] * c.u[n][2]);
      if (d > rt.maxDisplacement) {
        rt.maxDisplacement = d;
        rt.maxDispAt = run->model.nodes[n].p;
        const int m = run->model.nodes[n].member;
        rt.maxDispBody = m >= 0 ? run->model.members[m].body : "";
      }
    }
  }
  if (study.material)
    run->material = kStudyMaterialName;
  rt.beam = std::move(p.run);
  return true;
}

namespace {

glm::dvec3 EvalPointVec3(const nlohmann::json& v, const SymbolTable& symbols,
                         const char* what) {
  if (!v.is_array() || v.size() != 3)
    throw std::runtime_error(std::string("`") + what +
                             "` is a point [x, y, z] mm");
  glm::dvec3 out(0.0);
  for (int k = 0; k < 3; k++) {
    if (v[k].is_number()) {
      out[k] = v[k].get<double>();
    } else if (v[k].is_string()) {
      const auto ev = ExpressionEngine::Default().EvaluateText(
          v[k].get<std::string>(), symbols);
      if (!ev)
        throw std::runtime_error("cannot evaluate `" + std::string(what) +
                                 "`: " + ev.error().message);
      out[k] = *ev;
    } else {
      throw std::runtime_error(std::string("`") + what +
                               "` components must be numbers or expressions");
    }
  }
  return out;
}

constexpr MemberQuantity kMemberQuantities[] = {
    {"member_axial_max", "axial_max_n", "N"},
    {"member_axial_min", "axial_min_n", "N", true},
    {"member_stress_ratio", "stress_ratio", ""},
    {"member_buckling_ratio", "buckling_ratio", ""},
    {"member_strain_energy", "strain_energy_mj", "mJ"},
    {"stress_ratio", "stress_ratio", "", false, false},
    {"buckling_ratio", "buckling_ratio", "", false, false},
};
constexpr const char* kFrameQuantities[] = {
    "max_displacement", "max_von_mises", "factor_of_safety",
    "member_stress",    "member_fos",    "torsional_stiffness",
    "displacement_at"};

std::optional<double> ReadingOf(const MemberQuantity& q, const ModelMember& m,
                                const MemberPeak& p, const CaseLimits& limits) {
  const std::string key = q.rowKey;
  if (key == "axial_max_n")
    return p.axialMax;
  if (key == "axial_min_n")
    return p.axialMin;
  if (key == "strain_energy_mj")
    return p.strainEnergyMJ;
  const MemberRatios r = RatiosOf(m, p, limits);
  return key == "stress_ratio" ? r.stress : r.buckling;
}

} // namespace

const MemberQuantity* MemberQuantityOf(const std::string& quantity) {
  for (const MemberQuantity& q : kMemberQuantities)
    if (quantity == q.name)
      return &q;
  return nullptr;
}

std::string BeamQuantityList() {
  std::string out;
  for (const char* q : kFrameQuantities)
    out += (out.empty() ? "" : ", ") + std::string(q);
  for (const MemberQuantity& q : kMemberQuantities)
    out += std::string(", ") + q.name;
  return out;
}

bool IsBeamQuantity(const std::string& quantity) {
  return MemberQuantityOf(quantity) != nullptr ||
         std::any_of(std::begin(kFrameQuantities), std::end(kFrameQuantities),
                     [&](const char* q) { return quantity == q; });
}

BeamQuantityReading WorstOverMembers(const MemberQuantity& q,
                                     const std::string& member,
                                     const std::vector<MemberReadings>& cases) {
  BeamQuantityReading out;
  out.unit = q.unit;
  const bool buckling = std::string(q.rowKey) == "buckling_ratio";
  std::optional<double> best;
  bool found = false;
  std::vector<std::string> missed;
  for (const MemberReadings& c : cases)
    for (const MemberReadings::Row& row : c.rows) {
      if (!member.empty() && row.member != member)
        continue;
      found = true;
      if (!row.value) {
        // A bent member that is never compressed has nothing to buckle.
        if ((!buckling || row.compressed || !member.empty()) &&
            std::find(missed.begin(), missed.end(), row.member) == missed.end())
          missed.push_back(row.member);
        continue;
      }
      if (best && (q.least ? *row.value >= *best : *row.value <= *best))
        continue;
      best = row.value;
      out.detail["case"] = c.caseName;
      out.detail["member"] = row.member;
    }
  if (!found)
    throw std::runtime_error("the beam study has no member '" + member +
                             "' (its members are named by their bodies)");
  if (!best)
    throw std::runtime_error(
        buckling ? "no buckling ratio: " +
                       (member.empty() ? "every member is bent"
                                       : "'" + member + "' is bent") +
                       ", and Euler's load is a straight member's"
                 : "no stress ratio: no allowable is stated (set_study "
                   "allowable_mpa) and the material has no yield strength");
  out.value = *best;
  if (!missed.empty())
    out.detail["not_judged"] = missed;
  return out;
}

BeamQuantityReading ReadStudyQuantity(const Study& study,
                                      const StudyRuntime& rt,
                                      const nlohmann::json& measure,
                                      const SymbolTable& symbols) {
  if (!rt.beam)
    throw std::runtime_error("the beam study has no solved result");
  const StudyRun& run = *rt.beam;
  const FrameModel& model = run.model;

  // Which load cases to inspect: the named/indexed one, or every case.
  std::vector<size_t> caseIndices;
  if (measure.contains("case") && !measure.at("case").is_null()) {
    const nlohmann::json& want = measure.at("case");
    for (size_t k = 0; k < run.solution.cases.size(); k++) {
      if ((want.is_string() &&
           run.solution.cases[k].name == want.get<std::string>()) ||
          (want.is_number() && want.get<size_t>() == k))
        caseIndices.push_back(k);
    }
    if (caseIndices.empty())
      throw std::runtime_error("the study has no load case " + want.dump());
  } else {
    caseIndices.reserve(run.solution.cases.size());
    for (size_t k = 0; k < run.solution.cases.size(); k++)
      caseIndices.push_back(k);
  }

  const std::string q = measure.at("quantity").get<std::string>();
  BeamQuantityReading out;
  const auto worst = [&](auto read, bool least) {
    double best = least ? std::numeric_limits<double>::infinity() : 0.0;
    std::string at;
    for (const size_t k : caseIndices) {
      const std::optional<double> v = read(k, run.solution.cases[k]);
      if (!v)
        continue;
      if (least ? *v < best : *v > best) {
        best = *v;
        at = run.solution.cases[k].name;
      }
    }
    if (!at.empty() || caseIndices.size() == 1)
      out.detail["case"] = at;
    return best;
  };

  if (const MemberQuantity* mq = MemberQuantityOf(q)) {
    std::vector<MemberReadings> cases;
    for (const size_t k : caseIndices) {
      const CaseResult& cr = run.solution.cases[k];
      MemberReadings& c = cases.emplace_back();
      c.caseName = cr.name;
      const std::vector<MemberPeak> peaks = MemberPeaks(model, cr);
      for (size_t i = 0; i < peaks.size(); i++)
        c.rows.push_back(
            {model.members[i].body,
             ReadingOf(*mq, model.members[i], peaks[i], run.limits[k]),
             peaks[i].axialMin < 0.0});
    }
    return WorstOverMembers(*mq, measure.value("member", std::string()), cases);
  }
  if (q == "max_displacement") {
    out.value = worst(
        [](size_t, const CaseResult& c) -> std::optional<double> {
          double dmax = 0.0;
          for (const auto& u : c.u)
            dmax = std::max(dmax,
                            std::sqrt(u[0] * u[0] + u[1] * u[1] + u[2] * u[2]));
          return dmax;
        },
        false);
    out.unit = "mm";
  } else if (q == "max_von_mises") {
    out.value = worst(
        [&](size_t, const CaseResult& c) -> std::optional<double> {
          double peak = 0.0;
          for (const MemberPeak& pk : MemberPeaks(model, c))
            peak = std::max(peak, pk.combined);
          return peak;
        },
        false);
    out.unit = "MPa";
  } else if (q == "factor_of_safety" || q == "member_fos" ||
             q == "member_stress") {
    const std::string want = measure.value("member", std::string());
    bool found = want.empty();
    const bool fos = q != "member_stress";
    out.value = worst(
        [&](size_t, const CaseResult& c) -> std::optional<double> {
          const std::vector<MemberPeak> peaks = MemberPeaks(model, c);
          std::optional<double> v;
          for (size_t k = 0; k < peaks.size(); k++) {
            if (!want.empty() && model.members[k].body != want)
              continue;
            found = true;
            if (fos) {
              if (peaks[k].factorOfSafety <= 0.0)
                continue;
              v = v ? std::min(*v, peaks[k].factorOfSafety)
                    : peaks[k].factorOfSafety;
            } else {
              v = v ? std::max(*v, peaks[k].combined) : peaks[k].combined;
            }
          }
          return v;
        },
        fos);
    if (!found)
      throw std::runtime_error("the beam study has no member '" + want +
                               "' (its members are named by their bodies)");
    if (fos && !std::isfinite(out.value))
      throw std::runtime_error("no factor of safety: no member's material "
                               "has a yield strength");
    out.unit = fos ? "" : "MPa";
    if (!want.empty())
      out.detail["member"] = want;
  } else if (q == "torsional_stiffness") {
    if (!measure.contains("rotation"))
      throw std::runtime_error(
          "torsional_stiffness requires rotation: {points_mm, "
          "axis_origin_mm, axis_dir}");
    const nlohmann::json& r = measure.at("rotation");
    if (!r.is_object() || !r.contains("points_mm") ||
        !r.contains("axis_origin_mm") || !r.contains("axis_dir"))
      throw std::runtime_error("rotation is {points_mm: [[x, y, z], ...], "
                               "axis_origin_mm, axis_dir}");
    for (const auto& [k, v] : r.items())
      if (k != "points_mm" && k != "axis_origin_mm" && k != "axis_dir")
        throw std::runtime_error("rotation does not take `" + k +
                                 "`: it takes points_mm, axis_origin_mm, "
                                 "axis_dir");
    const glm::dvec3 origin = EvalPointVec3(r.at("axis_origin_mm"), symbols,
                                            "rotation.axis_origin_mm");
    glm::dvec3 axis =
        EvalPointVec3(r.at("axis_dir"), symbols, "rotation.axis_dir");
    if (glm::length(axis) <= 0.0)
      throw std::runtime_error("rotation.axis_dir is zero");
    axis = glm::normalize(axis);
    if (!r.at("points_mm").is_array() || r.at("points_mm").empty())
      throw std::runtime_error("rotation.points_mm is a list of [x, y, z]");
    std::vector<int> nodes;
    for (const nlohmann::json& pt : r.at("points_mm"))
      nodes.push_back(
          NearestNode(model, EvalPointVec3(pt, symbols, "rotation.points_mm")));

    double least = std::numeric_limits<double>::infinity();
    std::string why;
    for (const size_t c : caseIndices) {
      const CaseResult& cr = run.solution.cases[c];
      const double theta = RotationAbout(cr, model, nodes, origin, axis);
      const auto& couples = run.couples[c];
      const StudyRun::Couple* about = nullptr;
      int count = 0;
      for (const StudyRun::Couple& cp : couples) {
        const glm::dvec3 off = cp.origin - origin;
        const bool same =
            std::abs(std::abs(glm::dot(cp.axis, axis)) - 1.0) < 1e-9 &&
            glm::length(off - axis * glm::dot(off, axis)) < 1e-6;
        if (same) {
          about = &cp;
          count++;
        }
      }
      if (count == 1 && std::abs(theta) > 0.0) {
        const double sign = glm::dot(about->axis, axis) > 0 ? 1.0 : -1.0;
        const double deg = angles::ToDegrees(theta);
        const double k = std::abs(about->torqueNmm * 1e-3 * sign / deg);
        if (k < least) {
          least = k;
          out.detail["case"] = cr.name;
          out.detail["rotation_deg"] = deg;
        }
      } else {
        why = count == 0 ? "the case has no couple about this axis"
                         : "the case has more than one couple about this axis";
      }
    }
    if (!std::isfinite(least))
      throw std::runtime_error("no torsional stiffness: " +
                               (why.empty() ? std::string("no case") : why));
    out.value = least;
    out.unit = "N*m/deg";
  } else if (q == "displacement_at") {
    if (!measure.contains("at"))
      throw std::runtime_error("displacement_at requires at: [x, y, z]");
    const glm::dvec3 p = EvalPointVec3(measure.at("at"), symbols, "at");
    double best = 0.0, off = std::numeric_limits<double>::infinity();
    for (const size_t c : caseIndices) {
      const CaseResult& cr = run.solution.cases[c];
      int closest = -1;
      double nd = std::numeric_limits<double>::infinity();
      for (size_t n = 0; n < model.nodes.size(); n++) {
        const double d = glm::length(model.nodes[n].p - p);
        if (d < nd) {
          nd = d;
          closest = static_cast<int>(n);
        }
      }
      if (closest < 0 || static_cast<size_t>(closest) >= cr.u.size())
        continue;
      off = nd;
      const auto& u = cr.u[closest];
      best = std::max(best, std::sqrt(u[0] * u[0] + u[1] * u[1] + u[2] * u[2]));
    }
    out.value = best;
    out.unit = "mm";
    out.detail["node_offset_mm"] =
        std::isfinite(off) ? nlohmann::json(off) : nlohmann::json(nullptr);
  } else {
    throw std::runtime_error("a beam study answers " + BeamQuantityList() +
                             "; " + q + " is not one of them");
  }
  return out;
}

} // namespace fem::beam
