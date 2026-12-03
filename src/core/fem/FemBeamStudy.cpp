// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/fem/FemBeamStudy.h"

#include "core/fem/Calculix.h"

#include "cad/CADMaterials.h"
#include "core/Document.h"
#include "core/fem/FemSolver.h"
#include "core/fem/FemStudy.h"

#include <algorithm>
#include <cmath>
#include <limits>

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
  std::vector<CaseLoads> cases;
  std::vector<std::string> names;
};

bool Prepare(const Document& doc, const Study& studyIn, Prepared& out,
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

  PartMembers part = MembersOfPart(doc);
  // Each member in the material its body is solved with: the study's own,
  // else the body's library row.
  for (MemberInput& m : part.members) {
    const Body* body = nullptr;
    for (const Body& b : doc.GetBodies())
      if (b.name == m.body)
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
    for (const int n : run->loadNodes[i].second) {
      s.node = n;
      supports.push_back(s);
    }
  }
  // The cases: each case's loads (every load when the study has none).
  std::vector<std::string>& names = out.names;
  if (study.loadCases.empty())
    names.push_back("");
  for (const LoadCase& c : study.loadCases)
    names.push_back(c.name);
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
  if (const std::string free = FreeRigidMotion(run->model, supports);
      !free.empty())
    return failAs("no_support", free);
  return true;
}

} // namespace

std::vector<StudyProblem> CheckBeamStudy(const Document& doc,
                                         const Study& study) {
  Prepared p;
  std::string err, code;
  if (Prepare(doc, study, p, &err, &code))
    return {};
  StudyProblem problem;
  problem.code = code;
  problem.message = err;
  return {problem};
}

bool RunBeamStudy(const Document& doc, const Study& studyIn, StudyRuntime& rt,
                  std::string* error, const SolveOptions& options) {
  Prepared p;
  if (!Prepare(doc, studyIn, p, error, nullptr))
    return false;
  const auto fail = [&](std::string why) {
    if (error)
      *error = std::move(why);
    return false;
  };
  std::string err;
  const Study& study = p.study;
  StudyRun* run = p.run.get();
  const std::vector<Support>& supports = p.supports;
  const std::vector<CaseLoads>& cases = p.cases;
  const std::vector<std::string>& names = p.names;
  if (!Solve(run->model, supports, cases, run->solution, &err))
    return fail(err);
  // On CalculiX (docs/simulation/README.md#a-beam-study-on-calculix): its
  // answer is the result, the in-house one beside it is the agreement.
  if (options.calculix) {
    Solution ccx;
    if (!BeamOnCalculix(run->model, supports, cases, options, ccx, &err))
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

} // namespace fem::beam
