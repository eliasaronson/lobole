// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/Optimize.h"

#include "cad/KernelThreads.h"
#include "core/Expression.h"
#include "core/Parallel.h"

#include <Eigen/Dense>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <format>
#include <limits>
#include <map>
#include <random>
#include <set>
#include <stdexcept>
#include <thread>

namespace optimize {

std::string MethodName(Method m) {
  switch (m) {
  case Method::LM:
    return "lm";
  case Method::Grid:
    return "grid";
  case Method::Pattern:
    return "pattern";
  }
  return "lm";
}

bool MethodFromString(const std::string& s, Method& out) {
  if (s == "lm") {
    out = Method::LM;
    return true;
  }
  if (s == "grid") {
    out = Method::Grid;
    return true;
  }
  if (s == "pattern") {
    out = Method::Pattern;
    return true;
  }
  return false;
}

namespace {

using CacheKey = std::vector<std::string>;

CacheKey KeyOf(const std::vector<double>& values) {
  CacheKey k;
  k.reserve(values.size());
  for (double v : values)
    k.push_back(sweep::ValueText(v == 0.0 ? 0.0 : v));
  return k;
}

double SnapDiscrete(const std::vector<double>& allowed, double x,
                    size_t* outIdx = nullptr) {
  if (allowed.empty()) {
    if (outIdx)
      *outIdx = 0;
    return x;
  }
  size_t best = 0;
  double dist = std::abs(allowed[0] - x);
  for (size_t i = 1; i < allowed.size(); i++) {
    const double d = std::abs(allowed[i] - x);
    if (d < dist) {
      dist = d;
      best = i;
    }
  }
  if (outIdx)
    *outIdx = best;
  return allowed[best];
}

std::vector<double> ClampPoint(const Spec& spec, std::vector<double> x) {
  for (size_t j = 0; j < spec.variables.size() && j < x.size(); j++) {
    const Variable& v = spec.variables[j];
    if (v.discrete)
      x[j] = SnapDiscrete(v.values, x[j]);
    else
      x[j] = std::clamp(x[j], v.min, v.max);
  }
  return x;
}

double RequirementResidual(const sweep::PointReading& pr) {
  if (pr.state == "unresolved")
    return 1000.0;
  if (pr.clash)
    return 10.0 + std::cbrt(std::max(0.0, pr.overlapVolume));
  if (!pr.isNumeric || !pr.value)
    return pr.state == "pass" ? 0.0 : 1.0;

  const double v = *pr.value;
  if (pr.boundKind == "within") {
    const double mid = 0.5 * (pr.limitMin + pr.limitMax);
    const double hw = std::max(1e-12, 0.5 * (pr.limitMax - pr.limitMin));
    return (v - mid) / hw;
  }
  const double scale = std::abs(pr.limit) > 1e-12 ? std::abs(pr.limit) : 1.0;
  if (pr.boundKind == "at_most")
    return v <= pr.limit ? 0.0 : (v - pr.limit) / scale;
  if (pr.boundKind == "at_least")
    return v >= pr.limit ? 0.0 : (pr.limit - v) / scale;
  return pr.state == "pass" ? 0.0 : 1.0;
}

double RequirementViolation(const sweep::PointReading& pr, double residual) {
  if (pr.state == "pass")
    return 0.0;
  if (pr.boundKind == "within" && pr.isNumeric && pr.value &&
      pr.state == "fail") {
    const double hw = std::max(1e-12, 0.5 * (pr.limitMax - pr.limitMin));
    const double out = *pr.value < pr.limitMin ? pr.limitMin - *pr.value
                                               : *pr.value - pr.limitMax;
    return std::max(0.0, out / hw);
  }
  return std::abs(residual);
}

struct ScoredPoint {
  PointResult point;
  std::vector<double> activeResiduals;
  std::vector<double> minValues;
};

ScoredPoint ScorePoint(const Spec& spec, const sweep::PointEval& ev) {
  ScoredPoint out;
  out.point.values = ev.values;

  std::set<uint64_t> satSet(spec.satisfy.begin(), spec.satisfy.end());
  const bool filterSatisfy = !satSet.empty();
  bool allSatPass = true;
  double residSq = 0.0;
  double violSq = 0.0;

  std::map<uint64_t, double> readingValueById;
  std::map<uint64_t, std::string> readingStateById;
  for (const sweep::PointReading& pr : ev.readings) {
    if (pr.value)
      readingValueById[pr.id] = *pr.value;
    readingStateById[pr.id] = pr.state;

    const bool selected = !filterSatisfy || satSet.contains(pr.id);
    if (!selected)
      continue;

    const double r = RequirementResidual(pr);
    RequirementResult rr;
    rr.id = pr.id;
    rr.name = pr.name;
    rr.state = pr.state;
    rr.value = pr.value;
    rr.unit = pr.unit;
    rr.residual = r;
    rr.note = pr.note;
    out.point.requirements.push_back(std::move(rr));

    residSq += r * r;
    const double viol = RequirementViolation(pr, r);
    violSq += viol * viol;
    if (pr.state != "pass")
      allSatPass = false;

    // For LM residual vector: if `minimise` is active and a `within` req
    // already passes, hold 0 inside bounds rather than pulling toward midpoint.
    if (!spec.minimise.empty() && pr.boundKind == "within" &&
        pr.state == "pass")
      out.activeResiduals.push_back(0.0);
    else if (pr.boundKind == "within" && pr.state != "pass" && pr.isNumeric &&
             pr.value)
      out.activeResiduals.push_back(r);
    else
      out.activeResiduals.push_back(viol > 0.0 ? viol : r);
  }

  // A model that does not build (a broken feature, a sketch that does not
  // solve, an assembly whose mates or expressions fail) is infeasible
  // whatever its readings say.
  const bool modelOk = ev.regenOk && ev.sketchesOk && ev.assembliesOk;
  if (!modelOk) {
    violSq += 1e6;
    residSq += 1e6;
    out.activeResiduals.push_back(1000.0);
  }

  out.point.feasible = modelOk && allSatPass;
  out.point.violation = violSq;

  double minCost = 0.0;
  bool minOk = true;
  if (!spec.minimise.empty()) {
    SymbolTable exprScope = ev.symbols;
    for (size_t j = 0; j < spec.variables.size() && j < ev.values.size(); j++)
      exprScope[spec.variables[j].name] = ev.values[j];
    for (const MinimiseTarget& mt : spec.minimise) {
      if (mt.isRequirement) {
        const auto it = readingValueById.find(mt.requirementId);
        if (it == readingValueById.end()) {
          minOk = false;
          out.minValues.push_back(1000.0);
          minCost += 1e6;
        } else {
          out.minValues.push_back(it->second);
          minCost += it->second;
        }
      } else {
        const auto evRes =
            ExpressionEngine::Default().EvaluateText(mt.expression, exprScope);
        if (!evRes || !std::isfinite(*evRes)) {
          minOk = false;
          out.minValues.push_back(1000.0);
          minCost += 1e6;
        } else {
          out.minValues.push_back(*evRes);
          minCost += *evRes;
        }
      }
    }
  }
  if (!minOk)
    out.point.feasible = false;

  out.point.minimiseCost = minCost;
  if (out.point.feasible)
    out.point.cost = !spec.minimise.empty() ? minCost : residSq;
  else
    out.point.cost = 1e6 + violSq;
  return out;
}

bool IsBetter(const PointResult& a, const PointResult& b) {
  if (a.feasible != b.feasible)
    return a.feasible;
  if (!a.feasible)
    return a.violation < b.violation;
  if (a.cost != b.cost)
    return a.cost < b.cost;
  return a.minimiseCost < b.minimiseCost;
}

class EvalManager {
public:
  EvalManager(const Inputs& in, sweep::Evaluator& evaluator,
              sweep::Progress& sweepProg, Progress& optProg,
              std::chrono::steady_clock::time_point started)
      : m_in(in), m_evaluator(evaluator), m_sweepProg(sweepProg),
        m_optProg(optProg), m_started(started) {}

  double Elapsed() const {
    return std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                         m_started)
        .count();
  }

  // The user's cancel first; the budget's watcher also cancels the copies'
  // progress, which is the budget, not the user.
  std::string CheckStopBeforeBatch() const {
    if (m_optProg.cancel.load())
      return "cancelled";
    if (Elapsed() >= m_in.spec.budgetS)
      return "budget";
    if (m_uniqueEvals >= m_in.spec.maxEvaluations)
      return "max_evaluations";
    return {};
  }

  // Evaluates `raw` (clamped/snapped), answering from the cache where it
  // can and evaluating the unique uncached points in parallel, up to what is
  // left of max_evaluations. Answer i is raw[i]'s, or empty when it was not
  // evaluated (the cap, the budget or cancel came first, or the point was
  // cut short), and `stopReason` then says which.
  std::vector<std::optional<ScoredPoint>>
  Evaluate(const std::vector<std::vector<double>>& raw, size_t& startEvals,
           std::string& stopReason) {
    stopReason.clear();
    std::vector<std::optional<ScoredPoint>> out(raw.size());
    std::vector<std::vector<double>> uncachedPts;
    std::vector<CacheKey> uncachedKeys;
    std::map<CacheKey, size_t> pendingIndex;
    std::vector<size_t> mapToPending(raw.size(), size_t(-1));

    for (size_t i = 0; i < raw.size(); i++) {
      const std::vector<double> pt = ClampPoint(m_in.spec, raw[i]);
      const CacheKey key = KeyOf(pt);
      if (const auto hit = m_cache.find(key); hit != m_cache.end()) {
        out[i] = hit->second;
        continue;
      }
      if (const auto pit = pendingIndex.find(key); pit != pendingIndex.end()) {
        mapToPending[i] = pit->second;
        continue;
      }
      if (m_uniqueEvals + uncachedPts.size() >= m_in.spec.maxEvaluations) {
        if (stopReason.empty())
          stopReason = "max_evaluations";
        continue;
      }
      const size_t idx = uncachedPts.size();
      pendingIndex.emplace(key, idx);
      uncachedKeys.push_back(key);
      uncachedPts.push_back(pt);
      mapToPending[i] = idx;
    }
    if (uncachedPts.empty())
      return out;
    if (const std::string preStop = CheckStopBeforeBatch(); !preStop.empty()) {
      stopReason = preStop;
      return out;
    }
    const std::vector<sweep::PointEval> evals =
        m_evaluator.EvaluateBatch(uncachedPts, m_sweepProg);
    std::vector<std::optional<ScoredPoint>> fresh(uncachedPts.size());
    for (size_t k = 0; k < uncachedPts.size() && k < evals.size(); k++) {
      // A point never started (empty values) or cut short by a cancel is
      // not a reading of the design: neither cached nor counted.
      if (evals[k].values.empty() || !evals[k].complete)
        continue;
      ScoredPoint sp = ScorePoint(m_in.spec, evals[k]);
      m_cache[uncachedKeys[k]] = sp;
      m_uniqueEvals++;
      startEvals++;
      m_optProg.evaluations.store(m_uniqueEvals);
      if (!m_best || IsBetter(sp.point, *m_best))
        m_best = sp.point;
      fresh[k] = std::move(sp);
    }
    for (size_t i = 0; i < raw.size(); i++)
      if (!out[i] && mapToPending[i] != size_t(-1))
        out[i] = fresh[mapToPending[i]];
    if (m_optProg.cancel.load())
      stopReason = "cancelled";
    else if (Elapsed() >= m_in.spec.budgetS)
      stopReason = "budget";
    else if (stopReason.empty() && m_uniqueEvals >= m_in.spec.maxEvaluations)
      stopReason = "max_evaluations";
    {
      std::lock_guard lock(m_optProg.mutex);
      if (m_best)
        m_optProg.label = std::format(
            "{}, {} evaluations of {}, best {} (cost {:.4g})",
            MethodName(m_in.spec.method), m_uniqueEvals,
            m_in.spec.maxEvaluations,
            m_best->feasible ? "feasible" : "not yet feasible", m_best->cost);
    }
    return out;
  }

  size_t UniqueEvaluations() const { return m_uniqueEvals; }
  const std::optional<PointResult>& Best() const { return m_best; }

private:
  const Inputs& m_in;
  sweep::Evaluator& m_evaluator;
  sweep::Progress& m_sweepProg;
  Progress& m_optProg;
  std::chrono::steady_clock::time_point m_started;
  std::map<CacheKey, ScoredPoint> m_cache;
  size_t m_uniqueEvals = 0;
  std::optional<PointResult> m_best;
};

std::vector<std::vector<double>> BuildStartPoints(const Spec& spec) {
  const size_t n = spec.variables.size();
  std::vector<std::vector<double>> starts;
  std::vector<double> base(n);
  for (size_t j = 0; j < n; j++)
    base[j] = spec.variables[j].value;
  starts.push_back(ClampPoint(spec, base));

  std::mt19937_64 rng(spec.seed == 0 ? 0x9e3779b97f4a7c15ULL : spec.seed);
  for (int s = 1; s < spec.starts; s++) {
    std::vector<double> pt(n);
    for (size_t j = 0; j < n; j++) {
      const Variable& v = spec.variables[j];
      if (v.discrete) {
        std::uniform_int_distribution<size_t> dist(0, v.values.size() - 1);
        pt[j] = v.values[dist(rng)];
      } else {
        std::uniform_real_distribution<double> dist(v.min, v.max);
        pt[j] = dist(rng);
      }
    }
    starts.push_back(std::move(pt));
  }
  return starts;
}

void RunLM(const Inputs& in, EvalManager& mgr, Output& out) {
  const Spec& spec = in.spec;
  const size_t n = spec.variables.size();
  const std::vector<std::vector<double>> starts = BuildStartPoints(spec);
  bool anyConverged = false;
  std::string stopReason;

  for (size_t s = 0; s < starts.size(); s++) {
    if (const std::string pre = mgr.CheckStopBeforeBatch(); !pre.empty()) {
      stopReason = pre;
      break;
    }
    StartResult sr;
    sr.values = starts[s];

    std::string stop;
    const auto initRes = mgr.Evaluate({sr.values}, sr.evaluations, stop);
    if (!stop.empty())
      stopReason = stop;
    if (!initRes.front()) {
      sr.cost = std::numeric_limits<double>::infinity();
      out.starts.push_back(std::move(sr));
      break;
    }

    ScoredPoint cur = *initRes.front();
    sr.cost = cur.point.cost;
    double lambda = 1e-2;
    bool converged = false;

    for (int iter = 0; iter < 128; iter++) {
      if (const std::string pre = mgr.CheckStopBeforeBatch(); !pre.empty()) {
        stopReason = pre;
        break;
      }

      // Build residual vector for LM: satisfaction constraints first, plus
      // normalised minimise target when present.
      const auto makeResiduals = [&](const ScoredPoint& sp) {
        std::vector<double> r;
        const double satW =
            (!spec.minimise.empty() && !sp.point.feasible) ? 20.0 : 1.0;
        for (double a : sp.activeResiduals)
          r.push_back(satW * a);
        if (!spec.minimise.empty()) {
          const double minW = sp.point.feasible ? 1.0 : 0.05;
          for (size_t k = 0; k < sp.minValues.size(); k++) {
            const double val = sp.minValues[k];
            const double baseVal = cur.minValues[k];
            const double target =
                baseVal - std::max(1.0, std::abs(baseVal) * 0.25);
            const double scale = std::max(1.0, std::abs(baseVal) * 0.25);
            r.push_back(minW * (val - target) / scale);
          }
        }
        return r;
      };

      const std::vector<double> r0 = makeResiduals(cur);
      if (r0.empty()) {
        converged = cur.point.feasible;
        break;
      }
      // Early convergence if all satisfy pass and no minimise targets exist
      // and all residuals are already tiny.
      double r0Sq = 0.0;
      for (double v : r0)
        r0Sq += v * v;
      if (spec.minimise.empty() && cur.point.feasible && r0Sq < 1e-12) {
        converged = true;
        break;
      }

      // Finite-difference step per variable, keeping inside bounds.
      std::vector<double> steps(n, 0.0);
      std::vector<std::vector<double>> perturbed;
      std::vector<size_t> perturbedCols;
      for (size_t j = 0; j < n; j++) {
        const Variable& v = spec.variables[j];
        const double span = v.max - v.min;
        if (span <= 0.0)
          continue;
        const double d = std::min(span * 0.25, std::max(1e-4, 1e-3 * span));
        double h = d;
        if (cur.point.values[j] + h > v.max)
          h = -d;
        if (cur.point.values[j] + h < v.min || cur.point.values[j] + h > v.max)
          continue;
        steps[j] = h;
        std::vector<double> pj = cur.point.values;
        pj[j] += h;
        perturbed.push_back(std::move(pj));
        perturbedCols.push_back(j);
      }

      if (perturbed.empty())
        break;

      const auto fdRes = mgr.Evaluate(perturbed, sr.evaluations, stop);
      if (!stop.empty())
        stopReason = stop;
      if (std::any_of(fdRes.begin(), fdRes.end(),
                      [](const auto& r) { return !r.has_value(); }))
        break; // a column missing: no Jacobian to step on

      const Eigen::Index m = static_cast<Eigen::Index>(r0.size());
      Eigen::MatrixXd J =
          Eigen::MatrixXd::Zero(m, static_cast<Eigen::Index>(n));
      Eigen::VectorXd rv(m);
      for (Eigen::Index i = 0; i < m; i++)
        rv(i) = r0[static_cast<size_t>(i)];

      for (size_t p = 0; p < fdRes.size(); p++) {
        const size_t j = perturbedCols[p];
        const std::vector<double> rp = makeResiduals(*fdRes[p]);
        const double invH = 1.0 / steps[j];
        for (Eigen::Index i = 0;
             i < m && i < static_cast<Eigen::Index>(rp.size()); i++)
          J(i, static_cast<Eigen::Index>(j)) =
              (rp[static_cast<size_t>(i)] - r0[static_cast<size_t>(i)]) * invH;
      }

      const Eigen::MatrixXd JtJ = J.transpose() * J;
      const Eigen::VectorXd g = J.transpose() * rv;

      bool accepted = false;
      for (int tr = 0; tr < 8; tr++) {
        if (const std::string pre = mgr.CheckStopBeforeBatch(); !pre.empty()) {
          stopReason = pre;
          break;
        }
        Eigen::MatrixXd A = JtJ;
        for (Eigen::Index j = 0; j < static_cast<Eigen::Index>(n); j++)
          A(j, j) += lambda * std::max(1.0, JtJ(j, j));
        const Eigen::VectorXd dx = A.ldlt().solve(-g);

        std::vector<double> cand(n);
        double relStep = 0.0;
        for (size_t j = 0; j < n; j++) {
          const Variable& v = spec.variables[j];
          const double span = std::max(1e-12, v.max - v.min);
          cand[j] =
              std::clamp(cur.point.values[j] + dx(static_cast<Eigen::Index>(j)),
                         v.min, v.max);
          relStep =
              std::max(relStep, std::abs(cand[j] - cur.point.values[j]) / span);
        }

        if (relStep < 1e-5) {
          if (cur.point.feasible)
            converged = true;
          break;
        }

        const auto candRes = mgr.Evaluate({cand}, sr.evaluations, stop);
        if (!stop.empty())
          stopReason = stop;
        if (!candRes.front())
          break;
        const ScoredPoint& cs = *candRes.front();
        if (IsBetter(cs.point, cur.point)) {
          cur = cs;
          sr.values = cur.point.values;
          sr.cost = cur.point.cost;
          lambda = std::max(1e-9, lambda * 0.3);
          accepted = true;
          if (cur.point.feasible && relStep < 1e-4)
            converged = true;
          break;
        }
        lambda *= 5.0;
        if (lambda > 1e9)
          break;
      }

      if (converged || !stopReason.empty())
        break;
      if (!accepted && lambda > 1e9) {
        if (cur.point.feasible)
          converged = true;
        break;
      }
    }

    sr.values = cur.point.values;
    sr.cost = cur.point.cost;
    out.starts.push_back(std::move(sr));
    anyConverged = anyConverged || converged;
    if (!stopReason.empty())
      break;
  }

  out.stoppedBy = !stopReason.empty()
                      ? stopReason
                      : (anyConverged ? std::string("converged")
                                      : std::string("completed"));
}

void RunGrid(const Inputs& in, EvalManager& mgr, Output& out) {
  const Spec& spec = in.spec;
  const size_t n = spec.variables.size();
  size_t total = 1;
  for (const Variable& v : spec.variables) {
    if (!v.discrete || v.values.empty())
      throw std::runtime_error("method `grid` requires discrete variables");
    if (total > std::numeric_limits<size_t>::max() / v.values.size())
      throw std::runtime_error("grid search product overflows size_t");
    total *= v.values.size();
  }
  if (total > spec.maxEvaluations)
    throw std::runtime_error("grid has " + std::to_string(total) +
                             " combinations, above max_evaluations (" +
                             std::to_string(spec.maxEvaluations) + ")");

  std::vector<std::vector<double>> points;
  points.reserve(total);
  std::vector<size_t> idx(n, 0);
  for (;;) {
    std::vector<double> pt(n);
    for (size_t j = 0; j < n; j++)
      pt[j] = spec.variables[j].values[idx[j]];
    points.push_back(std::move(pt));

    size_t carry = n;
    while (carry > 0) {
      carry--;
      idx[carry]++;
      if (idx[carry] < spec.variables[carry].values.size())
        break;
      idx[carry] = 0;
      if (carry == 0)
        goto done_enum;
    }
    if (n == 0)
      break;
  }
done_enum:

  StartResult sr;
  if (!points.empty())
    sr.values = points.front();
  std::string stop;
  (void)mgr.Evaluate(points, sr.evaluations, stop);
  if (mgr.Best()) {
    sr.values = mgr.Best()->values;
    sr.cost = mgr.Best()->cost;
  } else {
    sr.cost = std::numeric_limits<double>::infinity();
  }
  out.starts.push_back(std::move(sr));
  out.stoppedBy = stop.empty() ? std::string("completed") : stop;
}

void RunPattern(const Inputs& in, EvalManager& mgr, Output& out) {
  const Spec& spec = in.spec;
  const size_t n = spec.variables.size();
  const std::vector<std::vector<double>> starts = BuildStartPoints(spec);
  bool anyConverged = false;
  std::string stopReason;

  for (size_t s = 0; s < starts.size(); s++) {
    if (const std::string pre = mgr.CheckStopBeforeBatch(); !pre.empty()) {
      stopReason = pre;
      break;
    }
    StartResult sr;
    sr.values = starts[s];
    std::string stop;
    const auto initRes = mgr.Evaluate({sr.values}, sr.evaluations, stop);
    if (!stop.empty())
      stopReason = stop;
    if (!initRes.front()) {
      sr.cost = std::numeric_limits<double>::infinity();
      out.starts.push_back(std::move(sr));
      break;
    }

    ScoredPoint cur = *initRes.front();
    sr.cost = cur.point.cost;

    std::vector<double> step(n, 0.0);
    for (size_t j = 0; j < n; j++)
      if (!spec.variables[j].discrete)
        step[j] = (spec.variables[j].max - spec.variables[j].min) * 0.25;

    bool converged = false;
    for (int iter = 0; iter < 128; iter++) {
      if (const std::string pre = mgr.CheckStopBeforeBatch(); !pre.empty()) {
        stopReason = pre;
        break;
      }

      std::vector<std::vector<double>> neighbors;
      for (size_t j = 0; j < n; j++) {
        const Variable& v = spec.variables[j];
        if (v.discrete) {
          size_t idx = 0;
          SnapDiscrete(v.values, cur.point.values[j], &idx);
          if (idx > 0) {
            auto p = cur.point.values;
            p[j] = v.values[idx - 1];
            neighbors.push_back(std::move(p));
          }
          if (idx + 1 < v.values.size()) {
            auto p = cur.point.values;
            p[j] = v.values[idx + 1];
            neighbors.push_back(std::move(p));
          }
        } else if (step[j] > 0.0) {
          for (double dir : {-1.0, 1.0}) {
            const double nxt =
                std::clamp(cur.point.values[j] + dir * step[j], v.min, v.max);
            if (std::abs(nxt - cur.point.values[j]) > 1e-12) {
              auto p = cur.point.values;
              p[j] = nxt;
              neighbors.push_back(std::move(p));
            }
          }
        }
      }

      if (neighbors.empty()) {
        if (cur.point.feasible)
          converged = true;
        break;
      }

      const auto candRes = mgr.Evaluate(neighbors, sr.evaluations, stop);
      if (!stop.empty())
        stopReason = stop;

      const ScoredPoint* bestCand = nullptr;
      for (const auto& c : candRes)
        if (c && (bestCand == nullptr || IsBetter(c->point, bestCand->point)))
          bestCand = &*c;

      if (bestCand != nullptr && IsBetter(bestCand->point, cur.point)) {
        const std::vector<double> prevVals = cur.point.values;
        cur = *bestCand;
        // Hooke-Jeeves pattern extrapolation along successful move.
        std::vector<double> pattern(n);
        for (size_t j = 0; j < n; j++)
          pattern[j] = 2.0 * cur.point.values[j] - prevVals[j];
        pattern = ClampPoint(spec, pattern);
        if (pattern != cur.point.values && stopReason.empty()) {
          const auto patRes = mgr.Evaluate({pattern}, sr.evaluations, stop);
          if (!stop.empty())
            stopReason = stop;
          if (patRes.front() && IsBetter(patRes.front()->point, cur.point))
            cur = *patRes.front();
        }
        sr.values = cur.point.values;
        sr.cost = cur.point.cost;
      } else {
        double maxRel = 0.0;
        for (size_t j = 0; j < n; j++) {
          if (spec.variables[j].discrete)
            continue;
          step[j] *= 0.5;
          const double span =
              std::max(1e-12, spec.variables[j].max - spec.variables[j].min);
          maxRel = std::max(maxRel, step[j] / span);
        }
        if (maxRel < 1e-3) {
          if (cur.point.feasible)
            converged = true;
          break;
        }
      }
      if (!stopReason.empty())
        break;
    }

    sr.values = cur.point.values;
    sr.cost = cur.point.cost;
    out.starts.push_back(std::move(sr));
    anyConverged = anyConverged || converged;
    if (!stopReason.empty())
      break;
  }

  out.stoppedBy = !stopReason.empty()
                      ? stopReason
                      : (anyConverged ? std::string("converged")
                                      : std::string("completed"));
}

} // namespace

Output Run(const Inputs& in, Progress& progress) {
  const auto started = std::chrono::steady_clock::now();
  Output out;
  out.method = MethodName(in.spec.method);

  size_t desiredWorkers = 1;
  if (in.spec.method == Method::Grid) {
    desiredWorkers =
        std::max<size_t>(1, cad::BooleanWorkers(parallel::Workers()));
  } else {
    const size_t nVars = std::max<size_t>(1, in.spec.variables.size());
    const size_t maxBatch = in.spec.method == Method::LM ? nVars : 2 * nVars;
    desiredWorkers = std::max<size_t>(
        1, std::min(cad::BooleanWorkers(parallel::Workers()), maxBatch));
  }

  sweep::Inputs sweepIn = in.sweep;
  if (sweepIn.studyBudgetS <= 0.0)
    sweepIn.studyBudgetS = in.spec.budgetS;
  if (sweepIn.motionBudgetS <= 0.0)
    sweepIn.motionBudgetS = in.spec.budgetS;

  sweep::Evaluator evaluator(sweepIn, desiredWorkers, started);
  sweep::Progress sweepProg;
  EvalManager mgr(in, evaluator, sweepProg, progress, started);

  // The copies' progress is cancelled by the user's cancel and by the budget
  // running out, so a batch under way stops at its next point (and a motion
  // or study solve under way is cut short, its point then not kept) rather
  // than running past budget_s.
  struct CancelBridge {
    Progress& opt;
    sweep::Progress& sw;
    std::chrono::steady_clock::time_point deadline;
    std::atomic<bool> stop{false};
    std::thread watcher;
    CancelBridge(Progress& o, sweep::Progress& s,
                 std::chrono::steady_clock::time_point d)
        : opt(o), sw(s), deadline(d) {
      watcher = std::thread([this] {
        while (!stop.load()) {
          if (opt.cancel.load() ||
              std::chrono::steady_clock::now() >= deadline) {
            sw.cancel.store(true);
            break;
          }
          std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
      });
    }
    ~CancelBridge() {
      stop.store(true);
      if (watcher.joinable())
        watcher.join();
    }
  } bridge(progress, sweepProg,
           started + std::chrono::duration_cast<std::chrono::nanoseconds>(
                         std::chrono::duration<double>(in.spec.budgetS)));

  switch (in.spec.method) {
  case Method::LM:
    RunLM(in, mgr, out);
    break;
  case Method::Grid:
    RunGrid(in, mgr, out);
    break;
  case Method::Pattern:
    RunPattern(in, mgr, out);
    break;
  }

  out.best = mgr.Best();
  out.feasible = out.best && out.best->feasible;
  out.evaluations = mgr.UniqueEvaluations();
  out.cancelled = progress.cancel.load() || out.stoppedBy == "cancelled";
  return out;
}

} // namespace optimize
