// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/DesignSweep.h"

#include "cad/CADKernel.h" // ArmOccSignalHandlers
#include "cad/CADMaterials.h"
#include "cad/KernelThreads.h"
#include "core/Angles.h"
#include "core/AssemblySolve.h"
#include "core/Measure.h"
#include "core/MeshCollide.h"
#include "core/MotionStudy.h"
#include "core/MotionValue.h"
#include "core/Occurrence.h"
#include "core/Parallel.h"
#include "core/PartMeasures.h"
#include "core/features/SketchFeature.h"
#include "core/fem/FemBeamStudy.h"
#include "core/fem/SimStudy.h"
#include "core/io/Serialization.h"
#include "core/sketch/SketchSolver.h"

#include <Standard_Failure.hxx>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <format>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <thread>

using json = nlohmann::json;

namespace sweep {

std::string ValueText(double v) { return std::format("{:.17g}", v); }

std::shared_ptr<const fem::StudyRuntime> StudyCache::Find(uint64_t hash) {
  std::lock_guard lock(mutex);
  const auto it = byHash.find(hash);
  return it == byHash.end() ? nullptr : it->second;
}

void StudyCache::Put(uint64_t hash,
                     std::shared_ptr<const fem::StudyRuntime> rt) {
  std::lock_guard lock(mutex);
  if (!byHash.contains(hash) && byHash.size() >= kCapacity)
    byHash.erase(byHash.begin()); // the cache is a convenience, not a record
  byHash[hash] = std::move(rt);
}

std::shared_ptr<const motion::Result> MotionCache::Find(uint64_t hash) {
  std::lock_guard lock(mutex);
  const auto it = byHash.find(hash);
  return it == byHash.end() ? nullptr : it->second;
}

void MotionCache::Put(uint64_t hash,
                      std::shared_ptr<const motion::Result> res) {
  std::lock_guard lock(mutex);
  if (!byHash.contains(hash) && byHash.size() >= kCapacity)
    byHash.erase(byHash.begin());
  byHash[hash] = std::move(res);
}

ClearanceInputs::~ClearanceInputs() {
  if (copies)
    for (const std::vector<Body>* side : {&A, &B})
      for (const Body& b : *side)
        collide::Forget(b.shape);
}

namespace {

// Each side's bodies where a pose puts them: placed copies, for the
// kernel's calls that take one placement a side.
std::vector<Body> Placed(const std::vector<Body>& side,
                         const std::vector<glm::dmat4>& per) {
  std::vector<Body> out;
  out.reserve(side.size());
  for (size_t i = 0; i < side.size(); i++)
    out.push_back(PlacedBody(side[i], per[i]));
  return out;
}

const glm::dmat4& Of(const std::vector<glm::dmat4>& per, size_t i,
                     const glm::dmat4& all) {
  return per.empty() ? all : per[i];
}

std::optional<double>
Gap(const std::vector<Body>& A, const glm::dmat4& xa0,
    const std::vector<Body>& B, const glm::dmat4& xb0, bool mesh,
    double* overlap = nullptr,
    double below = std::numeric_limits<double>::infinity(),
    std::vector<collide::Mesh::TriSeed>* seeds = nullptr,
    const std::vector<glm::dmat4>& perA = {},
    const std::vector<glm::dmat4>& perB = {}) {
  if (mesh) {
    double best = std::numeric_limits<double>::infinity();
    bool known = false;
    if (seeds != nullptr)
      seeds->resize(A.size() * B.size());
    size_t k = 0;
    for (size_t ia = 0; ia < A.size(); ia++)
      for (size_t ib = 0; ib < B.size(); ib++) {
        const Body& ba = A[ia];
        const Body& bb = B[ib];
        const glm::dmat4& xa = Of(perA, ia, xa0);
        const glm::dmat4& xb = Of(perB, ib, xb0);
        collide::Mesh::TriSeed* seed = seeds ? &(*seeds)[k] : nullptr;
        ++k;
        // A mesh body: its triangles against the other's, MeshBvh's
        // distance (docs/inspect/README.md#mesh-bodies).
        if (ba.IsMesh() || bb.IsMesh()) {
          const collide::Gap g = collide::MeshBodyDistance(
              {&ba.shape, ba.mesh}, xa, {&bb.shape, bb.mesh}, xb);
          if (!g.known)
            continue;
          known = true;
          best = std::min(best, g.distance - g.tolerance);
          continue;
        }
        const collide::Gap t =
            collide::Distance(ba.shape, xa, bb.shape, xb, 0.0);
        if (!t.known)
          continue;
        known = true;
        const double limit = std::min(best, below) + t.tolerance;
        const collide::Gap g =
            collide::Distance(ba.shape, xa, bb.shape, xb, limit, seed);
        if (g.distance - g.tolerance < best)
          best = g.distance - g.tolerance;
      }
    if (!known)
      return std::nullopt;
    return best;
  }
  const std::optional<Measure::SetContact> c =
      perA.empty() && perB.empty()
          ? Measure::ContactBetween(A, xa0, B, xb0, true)
          : Measure::ContactBetween(perA.empty() ? A : Placed(A, perA),
                                    perA.empty() ? xa0 : glm::dmat4(1.0),
                                    perB.empty() ? B : Placed(B, perB),
                                    perB.empty() ? xb0 : glm::dmat4(1.0), true);
  if (!c || !c->distanceKnown)
    return std::nullopt;
  if (c->volume > 1e-9) {
    if (overlap)
      *overlap = c->volume;
    return -std::numeric_limits<double>::infinity();
  }
  return c->distance;
}

double MeshFloor(const std::vector<Body>& A, const glm::dmat4& xa,
                 const std::vector<Body>& B, const glm::dmat4& xb,
                 const std::vector<glm::dmat4>& perA = {},
                 const std::vector<glm::dmat4>& perB = {}) {
  double floor = std::numeric_limits<double>::infinity();
  for (size_t ia = 0; ia < A.size(); ia++)
    for (size_t ib = 0; ib < B.size(); ib++) {
      const Body& ba = A[ia];
      const Body& bb = B[ib];
      if (ba.shape.GetShape().IsNull() || bb.shape.GetShape().IsNull())
        continue;
      const collide::Gap g = collide::Distance(ba.shape, Of(perA, ia, xa),
                                               bb.shape, Of(perB, ib, xb));
      if (!g.known)
        return -std::numeric_limits<double>::infinity();
      floor = std::min(floor, g.distance - g.tolerance);
    }
  return floor;
}

} // namespace

void SmallestGap(const ClearanceInputs& in, ClearanceReading& out,
                 const std::atomic<bool>& cancel,
                 std::atomic<double>& fraction) {
  const size_t n = in.poses.size();
  const size_t threads =
      in.maxThreads > 0 ? in.maxThreads : parallel::MachineWorkers();
  double worst = std::numeric_limits<double>::infinity();
  size_t worstAt = 0, measured = 0, exact = 0;
  std::vector<collide::Mesh::TriSeed> seeds;
  double clashVolume = 0.0;
  const auto take = [&](size_t i) {
    const ClearanceInputs::Pose& p = in.poses[i];
    double overlap = 0.0;
    const auto g =
        Gap(in.A, p.xa, in.B, p.xb, in.mesh, &overlap,
            in.mesh ? worst : std::numeric_limits<double>::infinity(), &seeds,
            p.perA, p.perB);
    if (!g)
      return;
    measured++;
    if (*g < worst) {
      worst = *g;
      worstAt = i;
      clashVolume = overlap;
    }
  };
  const auto stopped = [&] {
    if (cancel.load())
      throw std::runtime_error("cancelled");
  };
  const auto until =
      std::chrono::steady_clock::now() + std::chrono::milliseconds(in.holdMs);
  while (std::chrono::steady_clock::now() < until) {
    stopped();
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  if (in.mesh) {
    if (n > 0) {
      stopped();
      take(0);
      fraction.store(1.0 / static_cast<double>(n));
    }
    if (n > 1) {
      const std::vector<collide::Mesh::TriSeed> first = seeds;
      std::vector<std::optional<double>> got(n);
      std::atomic<double> best{worst};
      std::atomic<size_t> asked{1};
      parallel::For(
          n - 1,
          [&](size_t k) {
            if (cancel.load())
              return;
            const size_t i = k + 1;
            const ClearanceInputs::Pose& p = in.poses[i];
            std::vector<collide::Mesh::TriSeed> own = first;
            const double b = best.load(std::memory_order_relaxed);
            const double below =
                std::isfinite(b) ? b + std::abs(b) * 1e-9 + 1e-12 : b;
            got[i] = Gap(in.A, p.xa, in.B, p.xb, true, nullptr, below, &own,
                         p.perA, p.perB);
            if (got[i]) {
              double seen = best.load(std::memory_order_relaxed);
              while (*got[i] < seen &&
                     !best.compare_exchange_weak(seen, *got[i],
                                                 std::memory_order_relaxed))
                ;
            }
            fraction.store(static_cast<double>(asked.fetch_add(1) + 1) /
                           static_cast<double>(n));
          },
          threads);
      stopped();
      for (size_t i = 1; i < n; i++) {
        if (!got[i])
          continue;
        measured++;
        if (*got[i] < worst) {
          worst = *got[i];
          worstAt = i;
        }
      }
    }
  } else {
    std::vector<double> floors(n, 0.0);
    if (n > 0) {
      stopped();
      floors[0] = MeshFloor(in.A, in.poses[0].xa, in.B, in.poses[0].xb,
                            in.poses[0].perA, in.poses[0].perB);
    }
    if (n > 1)
      parallel::For(
          n - 1,
          [&](size_t k) {
            if (cancel.load())
              return;
            const ClearanceInputs::Pose& p = in.poses[k + 1];
            floors[k + 1] = MeshFloor(in.A, p.xa, in.B, p.xb, p.perA, p.perB);
          },
          threads);
    stopped();
    fraction.store(0.2);
    std::vector<std::pair<double, size_t>> order;
    order.reserve(n);
    for (size_t i = 0; i < n; i++)
      order.emplace_back(floors[i], i);
    std::stable_sort(
        order.begin(), order.end(),
        [](const auto& a, const auto& b) { return a.first < b.first; });
    for (size_t k = 0; k < order.size(); k++) {
      if (order[k].first >= worst)
        break;
      stopped();
      take(order[k].second);
      exact++;
      fraction.store(0.2 + 0.8 * static_cast<double>(k + 1) /
                               static_cast<double>(order.size()));
    }
  }
  if (measured == 0) {
    if (!in.overStudy)
      throw std::runtime_error("the gap could not be measured (no "
                               "tessellation, or the kernel declined it)");
    throw std::runtime_error("no sample of motion study " +
                             std::to_string(in.studyId) + " could be measured");
  }
  out = ClearanceReading{};
  out.unit = "mm";
  out.detail = {{"mode", in.mesh ? "mesh" : "exact"}};
  if (clashVolume > 0.0) {
    out.pass = false;
    out.detail["clash"] = true;
    out.detail["overlap_volume_mm3"] = clashVolume;
    out.detail["reason"] = std::format(
        "clashing: the two overlap by {:.6g} mm^3 (the exact check's "
        "intersection); how deep is not measured, so there is no gap to "
        "report",
        clashVolume);
  } else {
    out.value = worst;
  }
  if (!in.overStudy)
    return;
  out.detail["samples"] = in.mesh ? measured : n;
  if (!in.mesh)
    out.detail["exact_samples"] = exact;
  const ClearanceInputs::Pose& w = in.poses[worstAt];
  if (in.manyStudies ? w.turns : in.turns)
    out.detail["smallest_at_driver_deg"] = angles::ToDegrees(w.driver);
  else
    out.detail["smallest_at_driver_mm"] = w.driver;
  if (in.manyStudies) {
    out.detail["smallest_at_study"] = w.study;
    out.detail["smallest_at_sample"] = w.sample;
  }
}

std::vector<Chunk> PlanChunks(const Spec& spec) {
  std::vector<Chunk> chunks;
  const size_t n = spec.variables.size();
  std::vector<double> base(n);
  for (size_t i = 0; i < n; i++)
    base[i] = spec.variables[i].value;
  const int samples = std::max(2, spec.samples);
  for (size_t i = 0; i < n; i++) {
    Chunk c;
    c.variable = static_cast<int>(i);
    const Variable& v = spec.variables[i];
    for (int k = 0; k < samples; k++) {
      std::vector<double> p = base;
      // Ends exact: the last sample is `max`, not min + (samples-1)*step.
      p[i] = k == samples - 1 ? v.max
                              : v.min + (v.max - v.min) * k / (samples - 1);
      c.points.push_back(std::move(p));
    }
    chunks.push_back(std::move(c));
  }
  if (spec.corners && n > 0) {
    Chunk c;
    for (size_t mask = 0; mask < (size_t{1} << n); mask++) {
      std::vector<double> p(n);
      for (size_t i = 0; i < n; i++)
        p[i] = (mask >> i) & 1 ? spec.variables[i].max : spec.variables[i].min;
      c.points.push_back(std::move(p));
    }
    std::vector<double> centre(n);
    for (size_t i = 0; i < n; i++)
      centre[i] = (spec.variables[i].min + spec.variables[i].max) / 2.0;
    c.points.push_back(std::move(centre));
    chunks.push_back(std::move(c));
  }
  return chunks;
}

size_t PlannedCount(const Spec& spec) {
  size_t count = 0;
  for (const Chunk& c : PlanChunks(spec))
    count += c.points.size();
  return count + spec.variables.size() * 2 * static_cast<size_t>(spec.refine);
}

namespace {

std::string Num(double v) { return std::format("{:.6g}", v); }

// What every worker of one run shares: when it started (the budgets run from
// there), how many FEM studies and motion studies were solved and reused,
// their elapsed times, and whether either budget ran out.
struct RunShared {
  std::chrono::steady_clock::time_point started =
      std::chrono::steady_clock::now();
  std::mutex solveMutex;
  std::atomic<size_t> solved{0}, reused{0};
  std::atomic<bool> budgetSpent{false};
  std::atomic<size_t> motionSolved{0}, motionReused{0};
  std::atomic<bool> motionBudgetSpent{false};
  std::mutex secondsMutex;
  double solveSeconds = 0.0;
  double motionSeconds = 0.0;
  double Elapsed() const {
    return std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                         started)
        .count();
  }
};

// One worker's copies: the project variables and tables as the app had
// them, rebuilt parts read back from their saved form against them, static
// parts of any measured assembly loaded once, depth-ordered assembly copies
// cloned & solved cleanly per point, and base sketch DOFs.
struct Worker {
  std::vector<Parameter> params;
  SymbolTable cells;
  SymbolTable symbols; // what every copy's project scope points at
  std::vector<std::unique_ptr<Document>> docs; // aligned with Inputs::parts
  std::map<std::pair<uint64_t, uint64_t>, std::unique_ptr<Document>>
      staticDocs; // static parts in assembly subtrees: {partId, cfg}
  std::map<std::pair<uint64_t, uint64_t>, std::unique_ptr<Document>>
      configuredDocs; // rebuilt parts configured != active, cleared on Apply
  std::vector<uint64_t> asmOrder; // deepest sub-assemblies first
  std::map<uint64_t, std::string> asmNames;
  std::map<uint64_t, std::unique_ptr<AssemblyDocument>> baseAssemblies;
  std::map<uint64_t, std::unique_ptr<AssemblyDocument>> workingAssemblies;
  std::map<uint64_t, std::string> asmErrors;
  std::map<std::pair<uint64_t, uint64_t>, std::shared_ptr<const motion::Result>>
      pointMotions; // per-point {asmId, studyId}
  std::map<std::pair<size_t, uint64_t>, int> baseDof; // {part, sketch} -> dof
  json base;
  // Each study measure's simulation, this worker's own clone (a solve
  // stores its meshes and result on it), aligned with Inputs::studies.
  std::vector<fem::SimDocument> sims;
  RunShared* shared = nullptr;
  Progress* progress = nullptr;

  Worker() = default;
  Worker(const Worker&) = delete;
  Worker& operator=(const Worker&) = delete;

  void Evaluate() {
    SymbolTable fresh;
    EvaluateParameterTable(params, fresh, &cells, {});
    symbols = std::move(fresh);
  }
};

const Document* DocById(const Inputs& in, const Worker& w, uint64_t id,
                        size_t* index = nullptr) {
  for (size_t k = 0; k < in.parts.size(); k++)
    if (in.parts[k].id == id) {
      if (index)
        *index = k;
      return w.docs[k].get();
    }
  return nullptr;
}

const Document* ResolvePartOn(const Inputs& in, Worker& w, uint64_t id,
                              uint64_t configuration) {
  if (const Document* rebuilt = DocById(in, w, id)) {
    if (configuration == 0 || rebuilt->ActiveConfiguration() == configuration)
      return rebuilt;
    const std::pair<uint64_t, uint64_t> key{id, configuration};
    if (const auto it = w.configuredDocs.find(key);
        it != w.configuredDocs.end())
      return it->second.get();
    if (rebuilt->FindConfiguration(configuration) == nullptr)
      return nullptr;
    auto copy = std::make_unique<Document>(*rebuilt);
    copy->SetActiveConfiguration(configuration);
    const Document* ptr = copy.get();
    w.configuredDocs.emplace(key, std::move(copy));
    return ptr;
  }
  if (const auto it = w.staticDocs.find({id, configuration});
      it != w.staticDocs.end())
    return it->second.get();
  if (configuration != 0)
    if (const auto it = w.staticDocs.find({id, 0}); it != w.staticDocs.end())
      return it->second.get();
  return nullptr;
}

const AssemblyDocument* ResolveAsmOn(const Worker& w, uint64_t id) {
  const auto it = w.workingAssemblies.find(id);
  return it == w.workingAssemblies.end() ? nullptr : it->second.get();
}

void SolveAssembliesOn(const Inputs& in, Worker& w) {
  w.workingAssemblies.clear();
  w.asmErrors.clear();
  w.pointMotions.clear();
  w.configuredDocs.clear();
  if (w.asmOrder.empty())
    return;
  for (const uint64_t id : w.asmOrder) {
    const auto it = w.baseAssemblies.find(id);
    if (it != w.baseAssemblies.end() && it->second)
      w.workingAssemblies[id] = std::make_unique<AssemblyDocument>(*it->second);
  }
  const assembly::PartResolver partById =
      [&in, &w](uint64_t id, uint64_t cfg) -> const Document* {
    return ResolvePartOn(in, w, id, cfg);
  };
  const assembly::AssemblyResolver asmById =
      [&w](uint64_t id) -> const AssemblyDocument* {
    return ResolveAsmOn(w, id);
  };
  for (const uint64_t id : w.asmOrder) {
    AssemblyDocument& asmDoc = *w.workingAssemblies[id];
    (void)assembly::EvaluateExprs(asmDoc, w.symbols);
    const assembly::SolveReport rep =
        assembly::Solve(asmDoc, partById, asmById, {}, /*diagnose=*/false);
    std::string err;
    if (!asmDoc.ExprProblems().empty())
      err = asmDoc.ExprProblems().front().error;
    if (rep.erroredMates > 0) {
      std::string msg = std::to_string(rep.erroredMates) + " mate(s) failed";
      err = err.empty() ? msg : err + "; " + msg;
    }
    if (!rep.loopsClosed) {
      std::string msg =
          "loops did not close (residual " + Num(rep.residualMm) + " mm)";
      err = err.empty() ? msg : err + "; " + msg;
    }
    if (!err.empty())
      w.asmErrors[id] = std::move(err);
  }
}

struct SketchState {
  uint64_t id = 0;
  std::string name;
  bool ok = true;
  int dof = -1;
  std::vector<size_t> conflicting;
  std::string why;
};

std::vector<SketchState> Sketches(const Document& doc) {
  std::vector<SketchState> out;
  for (size_t i = 0; i < doc.FeatureCount(); i++) {
    const auto* sk = dynamic_cast<const SketchFeature*>(doc.GetFeature(i));
    if (sk == nullptr || sk->constraints.empty() || doc.EffectiveSuppressed(i))
      continue;
    sketch::Solver solver;
    solver.Load(*sk);
    const sketch::SolveResult r = solver.Solve();
    SketchState s;
    s.id = sk->GetId();
    s.name = sk->GetName();
    s.dof = r.dof;
    s.conflicting = r.conflictingConstraints;
    // A value edit the regeneration refused keeps the previous geometry
    // and says so: the sketch did not take this point's values.
    const std::string& warning = sk->GetWarning();
    const bool kept =
        warning.find("keeping the previous geometry") != std::string::npos;
    s.ok = r.ok && !kept && sk->GetError().empty();
    if (kept)
      s.why = warning;
    else if (!r.ok)
      s.why = "does not solve";
    out.push_back(std::move(s));
  }
  return out;
}

// The scope an `expression` requirement reads on the copies, or why it
// cannot.
const SymbolTable* ScopeOn(const Inputs& in, const Worker& w,
                           const req::Requirement& r, SymbolTable& storage,
                           std::string& why) {
  if (!r.measure.contains("document"))
    return &w.symbols;
  const Document* doc = DocById(in, w, r.Document());
  if (doc == nullptr) {
    why = "its part is not rebuilt";
    return nullptr;
  }
  if (!r.measure.contains("configuration"))
    return &doc->Symbols();
  const uint64_t cfg = r.measure.at("configuration").get<uint64_t>();
  if (cfg != 0 && doc->FindConfiguration(cfg) == nullptr) {
    why = "configuration " + std::to_string(cfg) + " is gone";
    return nullptr;
  }
  storage = doc->SymbolsIn(cfg);
  return &storage;
}

// One requirement measured on the copies: {id, name, state, value?, unit?,
// note?}, its bound read in the scope it reads.
// A study requirement measured on the copies (docs/requirements/README.md
// #design-sweep): its study planned on the rebuilt part, keyed by the run's
// input hash, read from the cache or meshed and solved here, and the
// reading taken from the runtime as study_results and probe_study take it.
// `value` unset with `why` when it cannot be read.
void MeasureStudyOn(const Inputs& in, Worker& w, size_t index,
                    std::optional<double>& value, std::string& unit,
                    std::string& why, json& row) {
  const StudyMeasure& sm = in.studies[index];
  const req::Requirement& r = sm.requirement;
  size_t k = 0;
  const Document* doc = DocById(in, w, sm.part, &k);
  if (doc == nullptr) {
    why = "its part is not rebuilt";
    return;
  }
  fem::SimDocument& sim = w.sims[index];
  const fem::Study* study = sim.FindStudy(sm.study);
  if (study == nullptr) {
    why = "study " + std::to_string(sm.study) + " is gone";
    return;
  }
  fem::SimContext ctx;
  ctx.sim = &sim;
  ctx.part = doc;
  ctx.subjectStamps = {{sm.part, 1}};
  fem::ConvergeOptions conv;
  conv.mode = study->converge;
  conv.autoSeconds = in.convergeAutoS;
  const uint64_t key = fem::SimStudyInputKey(ctx, sm.study);
  if (key == 0) {
    std::string err;
    fem::StudyPlan plan;
    if (!fem::PlanSimStudy(ctx, sm.study, plan, &err))
      why = "the study does not plan here: " + err;
    else
      why = "the study's inputs do not hash here";
    return;
  }
  const uint64_t hash = fem::RunInputKey(key, conv);
  row["input_hash"] = std::format("0x{:016x}", hash);
  std::shared_ptr<const fem::StudyRuntime> rt;
  if (in.studyCache)
    rt = in.studyCache->Find(hash);
  if (rt) {
    row["reused"] = true;
    w.shared->reused.fetch_add(1);
  } else {
    std::unique_lock lock(w.shared->solveMutex);
    // Another worker may have solved these inputs while this one waited.
    if (in.studyCache)
      rt = in.studyCache->Find(hash);
    if (rt) {
      row["reused"] = true;
      w.shared->reused.fetch_add(1);
    } else {
      if (w.shared->Elapsed() >= in.studyBudgetS ||
          w.shared->budgetSpent.load()) {
        w.shared->budgetSpent.store(true);
        why = std::format("the study budget of {} s was spent before this "
                          "point; nothing was solved for it",
                          Num(in.studyBudgetS));
        return;
      }
      if (w.progress != nullptr) {
        std::lock_guard pl(w.progress->mutex);
        w.progress->label += ": solving '" + study->name + "'";
      }
      const auto t0 = std::chrono::steady_clock::now();
      fem::SolveOptions opts;
      const double budget = in.studyBudgetS;
      RunShared* shared = w.shared;
      Progress* progress = w.progress;
      opts.cancelled = [shared, progress, budget] {
        return (progress != nullptr && progress->cancel.load()) ||
               shared->Elapsed() >= budget;
      };
      auto whole = std::make_shared<fem::StudyRuntime>();
      std::string err;
      const bool ok =
          fem::RunSimStudy(sim, ctx, sm.study, *whole, conv, opts, &err);
      const double took =
          std::chrono::duration<double>(std::chrono::steady_clock::now() - t0)
              .count();
      {
        std::lock_guard sl(w.shared->secondsMutex);
        w.shared->solveSeconds += took;
      }
      if (!ok) {
        if (w.shared->Elapsed() >= budget) {
          w.shared->budgetSpent.store(true);
          why = std::format("the study budget of {} s ran out while this "
                            "point solved",
                            Num(budget));
        } else {
          why = "the study did not solve: " + err;
        }
        return;
      }
      fem::KeepWhatIsRead(*whole);
      whole->inputHash = hash;
      rt = whole;
      if (in.studyCache)
        in.studyCache->Put(hash, rt);
      row["reused"] = false;
      row["solve_s"] = took;
      w.shared->solved.fetch_add(1);
    }
  }
  // The reading, as the check takes it.
  const std::string kind = r.Kind();
  const json& m = r.measure;
  if (study->IsBeam() && kind == "study_result") {
    const fem::beam::BeamQuantityReading br =
        fem::beam::ReadStudyQuantity(*study, *rt, m, doc->Symbols());
    value = br.value;
    unit = br.unit;
    return;
  }
  int caseIdx = 0;
  if (m.contains("case")) {
    const json& want = m.at("case");
    caseIdx = -1;
    for (size_t c = 0; c < rt->caseNames.size(); ++c)
      if ((want.is_string() && rt->caseNames[c] == want.get<std::string>()) ||
          (want.is_number_unsigned() && want.get<size_t>() == c))
        caseIdx = static_cast<int>(c);
    if (caseIdx < 0) {
      why = "the study has no load case " + want.dump();
      return;
    }
  }
  if (kind == "study_result") {
    const std::string q = m.at("quantity").get<std::string>();
    double disp = 0.0, vm = 0.0, fos = 0.0;
    bool haveFos = false;
    for (const fem::StudyBodyResult& b : rt->bodies) {
      const fem::FemResults& res = b.Case(caseIdx);
      disp = std::max(disp, res.maxDisplacement);
      vm = std::max(vm, res.maxVonMises);
      std::string material;
      if (b.bodyIndex >= 0 &&
          static_cast<size_t>(b.bodyIndex) < doc->GetBodies().size())
        material = doc->GetBodies()[b.bodyIndex].material;
      const double yield = fem::StudyMaterialRow(*study, material).yieldMPa;
      const double f = res.factorOfSafety > 0 ? res.factorOfSafety
                       : yield > 0 && res.maxVonMises > 0
                           ? yield / res.maxVonMises
                           : 0.0;
      if (f > 0 && (!haveFos || f < fos)) {
        fos = f;
        haveFos = true;
      }
    }
    if (q == "max_displacement") {
      value = disp;
      unit = "mm";
    } else if (q == "max_von_mises") {
      value = vm;
      unit = "MPa";
    } else if (q == "factor_of_safety") {
      if (haveFos)
        value = fos;
      else
        why = "no factor of safety: a material without a yield strength, or "
              "no stress";
    } else {
      why = "a sweep reads max_displacement, max_von_mises and "
            "factor_of_safety of a static study; " +
            q + " is not swept";
    }
    return;
  }
  // study_probe on one face.
  const json& fj = m.at("face");
  const ElementRef face = fj.is_string()
                              ? ElementRef{0, fj.get<std::string>()}
                              : ElementRef{fj.value("feature_id", uint64_t{0}),
                                           fj.value("element", std::string{})};
  fem::ResolvedFace rf;
  std::string err;
  if (!fem::ResolveFace(*doc, face, "probe", rf, &err)) {
    why = err;
    return;
  }
  const fem::StudyBodyResult* body = nullptr;
  for (const fem::StudyBodyResult& b : rt->bodies)
    if (b.bodyIndex == rf.bodyIndex)
      body = &b;
  if (body == nullptr) {
    why = "face '" + face.name + "' is on a body the study did not solve";
    return;
  }
  const fem::FemResults& res = body->Case(caseIdx);
  const std::string q = m.value("quantity", std::string("translation"));
  if (q == "von_mises_max" || q == "von_mises_mean") {
    const auto st = fem::FaceStressOf(body->mesh, res.vonMises, rf.faceIndex);
    if (!st) {
      why = "the face carries no stress in the study's result";
      return;
    }
    value = q == "von_mises_max" ? st->maxMPa : st->meanMPa;
    unit = "MPa";
    return;
  }
  const auto fm =
      fem::FitFaceMotion(body->mesh, res.displacement, rf.faceIndex);
  if (!fm) {
    why = "face '" + face.name + "' has no triangles in the study's mesh";
    return;
  }
  if (q == "translation") {
    value = glm::length(fm->translation);
    unit = "mm";
  } else if (q == "rotation") {
    if (!fm->rotationDetermined) {
      why = "the face's nodes lie on a line: its rotation is not determined";
      return;
    }
    value = glm::degrees(glm::length(fm->rotation));
    unit = "deg";
  } else {
    why = q + " is not swept (a sweep reads translation, rotation, "
              "von_mises_max and von_mises_mean of one face)";
  }
}

std::shared_ptr<const motion::Result>
MeasureMotionRun(const Inputs& in, Worker& w, uint64_t asmId, uint64_t studyId,
                 bool needClashes, json& row, std::string& why) {
  if (const auto hit = w.pointMotions.find({asmId, studyId});
      hit != w.pointMotions.end()) {
    if (!needClashes || hit->second->checkedClashes) {
      row["reused"] = true;
      return hit->second;
    }
  }
  const AssemblyDocument* asmDoc = ResolveAsmOn(w, asmId);
  if (asmDoc == nullptr) {
    why = "assembly " + std::to_string(asmId) + " is not loaded";
    return nullptr;
  }
  const MotionStudy* baseStudy = asmDoc->FindMotionStudyById(studyId);
  if (baseStudy == nullptr) {
    why = "motion study " + std::to_string(studyId) + " is gone";
    return nullptr;
  }
  bool effNeedClashes = needClashes;
  for (const MotionMeasure& mm : in.motions)
    if (mm.assembly == asmId && mm.study == studyId && mm.needClashes)
      effNeedClashes = true;
  MotionStudy eff = *baseStudy;
  if (!effNeedClashes)
    eff.checkClash = false;

  const assembly::PartResolver parts =
      [&in, &w](uint64_t id, uint64_t cfg) -> const Document* {
    return ResolvePartOn(in, w, id, cfg);
  };
  const assembly::AssemblyResolver asms =
      [&w](uint64_t id) -> const AssemblyDocument* {
    return ResolveAsmOn(w, id);
  };
  const uint64_t hash = motion::InputKey(*asmDoc, parts, asms, eff);
  row["motion_input_hash"] = std::format("0x{:016x}", hash);

  std::shared_ptr<const motion::Result> res;
  if (in.motionCache)
    res = in.motionCache->Find(hash);
  if (res) {
    row["reused"] = true;
    w.shared->motionReused.fetch_add(1);
    w.pointMotions[{asmId, studyId}] = res;
    return res;
  }

  // Unlike a FEM solve (one at a time: its meshes are the memory), the
  // workers solve their motions side by side -- a search's Jacobian columns
  // are its points -- each on its own copies. Two workers at the same inputs
  // may both solve them; the cache keeps one.
  const bool hasBudget = in.motionBudgetS > 0.0;
  if (w.shared->motionBudgetSpent.load() ||
      (hasBudget && w.shared->Elapsed() >= in.motionBudgetS)) {
    w.shared->motionBudgetSpent.store(true);
    why = std::format("the motion budget of {} s was spent before this point; "
                      "nothing was solved for it",
                      Num(in.motionBudgetS));
    return nullptr;
  }
  if (w.progress != nullptr) {
    std::lock_guard pl(w.progress->mutex);
    w.progress->label += ": motion '" + baseStudy->name + "'";
  }
  const double budget = in.motionBudgetS;
  RunShared* shared = w.shared;
  Progress* progress = w.progress;
  const auto cancelledFn = [shared, progress, budget, hasBudget] {
    return (progress != nullptr && progress->cancel.load()) ||
           (hasBudget && shared->Elapsed() >= budget);
  };
  const auto t0 = std::chrono::steady_clock::now();
  motion::MeshCache meshes;
  auto ran = std::make_shared<motion::Result>(motion::Run(
      *asmDoc, parts, asms, eff, cancelledFn, nullptr, &meshes, nullptr));
  const double took =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - t0)
          .count();
  {
    std::lock_guard sl(w.shared->secondsMutex);
    w.shared->motionSeconds += took;
  }
  if (ran->cancelled) {
    if (hasBudget && w.shared->Elapsed() >= budget) {
      w.shared->motionBudgetSpent.store(true);
      why = std::format("the motion budget of {} s ran out while this point "
                        "solved",
                        Num(budget));
    } else {
      why = "cancelled";
    }
    return nullptr;
  }
  if (!ran->error.empty()) {
    why = ran->error;
    return nullptr;
  }
  ran->inputHash = hash;
  res = ran;
  if (in.motionCache)
    in.motionCache->Put(hash, res);
  w.pointMotions[{asmId, studyId}] = res;
  row["reused"] = false;
  row["motion_solve_s"] = took;
  w.shared->motionSolved.fetch_add(1);
  return res;
}

void MeasureMotionCleanOn(const Inputs& in, Worker& w,
                          const req::Requirement& r,
                          std::optional<bool>& verdictPass, std::string& why,
                          json& row) {
  const uint64_t asmId = r.Document();
  const json& m = r.measure;
  const uint64_t sid = m.at("study").get<uint64_t>();
  const std::shared_ptr<const motion::Result> res =
      MeasureMotionRun(in, w, asmId, sid, /*needClashes=*/true, row, why);
  if (!res)
    return;
  const AssemblyDocument* asmDoc = ResolveAsmOn(w, asmId);
  const MotionStudy* study =
      asmDoc ? asmDoc->FindMotionStudyById(sid) : nullptr;
  const bool turns = study && study->driverDof == MateDof::Rotation;
  const auto driver = [turns](double v) {
    return turns ? std::format("{:.6g} deg", angles::ToDegrees(v))
                 : std::format("{:.6g} mm", v);
  };
  struct PairSeen {
    size_t samples = 0;
    double first = 0.0;
    bool rigid = false;
  };
  std::map<std::pair<std::string, std::string>, PairSeen> pairs;
  std::vector<double> unsolvedAt;
  std::vector<std::string> findings;
  for (const motion::Sample& s : res->samples) {
    if (!s.solved)
      unsolvedAt.push_back(s.value);
    for (const motion::Clash& c : s.clashes) {
      PairSeen& seen = pairs[std::minmax(c.aName, c.bName)];
      if (seen.samples++ == 0)
        seen.first = s.value;
      seen.rigid = seen.rigid || c.rigid;
    }
    if (s.branchJump)
      findings.push_back("'" + s.branchJump->name + "' jumped branch at " +
                         driver(s.branchJump->atValue));
  }
  for (const auto& [names, seen] : pairs)
    findings.push_back(
        "'" + names.first + "' clashes with '" + names.second + "' " +
        (seen.rigid ? std::string("(rigid to each other, a standing clash)")
                    : "at " + std::to_string(seen.samples) + " of " +
                          std::to_string(res->samples.size()) +
                          " samples, first at " + driver(seen.first)));
  if (!unsolvedAt.empty())
    findings.push_back(std::to_string(unsolvedAt.size()) +
                       " samples did not solve, first at " +
                       driver(unsolvedAt.front()));
  if (res->stoppedBy)
    findings.push_back(motion::LimitStopText(*res->stoppedBy, turns));
  bool covers = true;
  if (m.value("whole_range", false) && study && asmDoc) {
    const assembly::AssemblyResolver asms =
        [&w](uint64_t id) -> const AssemblyDocument* {
      return ResolveAsmOn(w, id);
    };
    std::string mWhy;
    const Mate* d = assembly::MateAtPath(*asmDoc, study->driverPath,
                                         study->driverMate, asms, &mWhy);
    const RangedValue rv = turns ? RangedValue::Rotation : RangedValue::Offset;
    const std::optional<MateRange> range =
        d ? assembly::RangeOf(*d, rv) : std::nullopt;
    const double lo = std::min(study->from, study->to);
    const double hi = std::max(study->from, study->to);
    const double tol = turns ? 1e-9 : 1e-6;
    if (d == nullptr) {
      covers = false;
      findings.push_back("whole_range: " + mWhy);
    } else if (!range) {
      covers = false;
      findings.push_back("whole_range: '" + d->name + "' has no " +
                         assembly::RangedValueName(rv) + " range to cover");
    } else if (lo > range->min + tol || hi < range->max - tol) {
      covers = false;
      findings.push_back("whole_range: the study drives '" + d->name +
                         "' over " + assembly::FormatRangedValue(rv, lo) +
                         " .. " + assembly::FormatRangedValue(rv, hi) +
                         ", not its whole range");
    }
  }
  verdictPass = res->clean && !res->cancelled && covers;
  if (!*verdictPass && !findings.empty()) {
    for (size_t i = 0; i < findings.size(); i++)
      why += (i ? "; " : "") + findings[i];
  }
}

void MeasureClearanceOn(const Inputs& in, Worker& w, const req::Requirement& r,
                        std::optional<double>& value, std::string& unit,
                        bool& clash, double& overlapVolume, std::string& why,
                        json& row) {
  unit = "mm";
  const uint64_t asmId = r.Document();
  const AssemblyDocument* asmDoc = ResolveAsmOn(w, asmId);
  if (asmDoc == nullptr) {
    why = "assembly " + std::to_string(asmId) + " is not loaded";
    return;
  }
  const assembly::PartResolver parts =
      [&in, &w](uint64_t id, uint64_t cfg) -> const Document* {
    return ResolvePartOn(in, w, id, cfg);
  };
  const assembly::AssemblyResolver asms =
      [&w](uint64_t id) -> const AssemblyDocument* {
    return ResolveAsmOn(w, id);
  };
  const json& m = r.measure;
  const std::vector<uint64_t> a = req::OccurrenceChain(m.at("a"), "a"),
                              b = req::OccurrenceChain(m.at("b"), "b");
  ClearanceInputs ci;
  ci.mesh = m.value("mode", std::string("mesh")) == "mesh";
  ci.copies = false; // worker owns its staticDocs and docs exclusively
  ci.maxThreads = 1; // avoid oversubscribing across parallel sweep workers
  ci.A = assembly::OccurrenceChainBodies(*asmDoc, parts, asms, a);
  ci.B = assembly::OccurrenceChainBodies(*asmDoc, parts, asms, b);
  if (ci.A.empty() || ci.B.empty()) {
    why = "one side places no visible matter (hidden, or a part with no "
          "bodies), so there is no gap";
    return;
  }
  if (!m.contains("motion_study")) {
    ci.poses.push_back({});
  } else {
    for (const std::vector<uint64_t>* side : {&a, &b}) {
      bool flexible = false;
      std::string atWhy;
      if (assembly::OccurrenceAtChain(*asmDoc, *side, asms, &atWhy,
                                      &flexible) == nullptr) {
        why = atWhy;
        return;
      }
      if (flexible) {
        why = "occurrence " + req::OccurrenceChainText(*side) +
              " is inside a flexible placement, where it moves on its own";
        return;
      }
    }
    ci.studyId = m.at("motion_study").get<uint64_t>();
    ci.overStudy = true;
    const std::shared_ptr<const motion::Result> res = MeasureMotionRun(
        in, w, asmId, ci.studyId, /*needClashes=*/false, row, why);
    if (!res)
      return;
    const MotionStudy* study = asmDoc->FindMotionStudyById(ci.studyId);
    ci.turns = study && study->driverDof == MateDof::Rotation;
    const Occurrence* oa = asmDoc->FindById(a.front());
    const Occurrence* ob = asmDoc->FindById(b.front());
    if (oa == nullptr || ob == nullptr) {
      why = "an occurrence is gone";
      return;
    }
    const glm::dmat4 invA = glm::inverse(oa->Rigid());
    const glm::dmat4 invB = glm::inverse(ob->Rigid());
    const auto worldOf = [](const motion::Sample& s,
                            uint64_t id) -> std::optional<glm::dmat4> {
      for (const auto& [occ, xf] : s.worlds)
        if (occ == id)
          return xf;
      return std::nullopt;
    };
    size_t unsolved = 0;
    for (const motion::Sample& s : res->samples) {
      if (!s.solved) {
        unsolved++;
        continue;
      }
      const auto wa = worldOf(s, a.front()), wb = worldOf(s, b.front());
      if (!wa || !wb)
        continue;
      ci.poses.push_back({*wa * invA, *wb * invB, s.value});
    }
    if (unsolved > 0) {
      why = std::to_string(unsolved) + " of " +
            std::to_string(res->samples.size()) + " samples of motion study " +
            std::to_string(ci.studyId) + " did not solve";
      return;
    }
    if (ci.poses.empty()) {
      why = "no sample of motion study " + std::to_string(ci.studyId) +
            " could be measured";
      return;
    }
  }
  ClearanceReading cr;
  std::atomic<bool> neverCancel{false};
  const std::atomic<bool>& cancel =
      w.progress ? w.progress->cancel : neverCancel;
  std::atomic<double> fraction{0.0};
  SmallestGap(ci, cr, cancel, fraction);
  if (cr.detail.value("clash", false)) {
    clash = true;
    overlapVolume = cr.detail.value("overlap_volume_mm3", 0.0);
    why = cr.detail.value("reason", std::string("clashing"));
    return;
  }
  value = cr.value;
}

void MeasureMotionValueOn(const Inputs& in, Worker& w,
                          const req::Requirement& r,
                          std::optional<double>& value, std::string& unit,
                          std::string& why, json& row) {
  const uint64_t asmId = r.Document();
  const json& m = r.measure;
  const uint64_t sid = m.at("study").get<uint64_t>();
  const std::shared_ptr<const motion::Result> res =
      MeasureMotionRun(in, w, asmId, sid, /*needClashes=*/false, row, why);
  if (!res)
    return;
  const AssemblyDocument* asmDoc = ResolveAsmOn(w, asmId);
  const MotionStudy* study =
      asmDoc ? asmDoc->FindMotionStudyById(sid) : nullptr;
  if (asmDoc == nullptr || study == nullptr) {
    why = "motion study " + std::to_string(sid) + " is gone";
    return;
  }
  const assembly::PartResolver parts =
      [&in, &w](uint64_t id, uint64_t cfg) -> const Document* {
    return ResolvePartOn(in, w, id, cfg);
  };
  const assembly::AssemblyResolver asms =
      [&w](uint64_t id) -> const AssemblyDocument* {
    return ResolveAsmOn(w, id);
  };
  const motionvalue::Spec spec = motionvalue::ParseSpec(m, /*needTake=*/true);
  if (const std::string bad = motionvalue::WhyNot(*asmDoc, spec);
      !bad.empty()) {
    why = bad;
    return;
  }
  const motionvalue::Series series = motionvalue::Evaluate(
      *asmDoc, parts, asms, *study, *res, spec, w.symbols);
  const motionvalue::Value v = motionvalue::TakeOf(series, spec);
  value = v.value;
  unit = v.unit;
}

PointReading MeasureOn(const Inputs& in, Worker& w, const req::Requirement& r) {
  PointReading out;
  out.id = r.id;
  out.name = r.name;
  out.boundKind = r.IsNumeric() ? r.bound.kind : std::string("pass");
  out.limit = r.bound.value;
  out.limitMin = r.bound.min;
  out.limitMax = r.bound.max;
  out.isNumeric = r.IsNumeric();

  json row{{"id", r.id}, {"name", r.name}};
  const std::string kind = r.Kind();
  std::optional<double> value;
  std::optional<bool> verdictPass;
  bool clash = false;
  double overlapVolume = 0.0;
  std::string unit, why;
  SymbolTable storage;
  const SymbolTable* boundScope = &w.symbols;
  try {
    if (kind == "expression") {
      const SymbolTable* scope = ScopeOn(in, w, r, storage, why);
      if (scope != nullptr) {
        boundScope = scope;
        const req::ExpressionReading reading = req::EvaluateIn(
            r.measure.at("expression").get<std::string>(), *scope);
        if (reading.value)
          value = reading.value;
        else
          why = reading.error;
      }
      unit = r.measure.value("unit", std::string("mm"));
    } else if (kind == "motion_value") {
      MeasureMotionValueOn(in, w, r, value, unit, why, row);
    } else if (kind == "clearance") {
      MeasureClearanceOn(in, w, r, value, unit, clash, overlapVolume, why, row);
    } else if (kind == "motion_clean") {
      MeasureMotionCleanOn(in, w, r, verdictPass, why, row);
    } else {
      const Document* doc = DocById(in, w, r.Document());
      if (doc == nullptr) {
        why = "its part is not rebuilt";
      } else if (kind == "mass" || kind == "volume" ||
                 kind == "centre_of_mass" || kind == "moment_of_inertia") {
        const Measure::DocumentMass m = partmeasure::MassOf(*doc);
        const std::string axis = r.measure.value("axis", std::string());
        if (kind == "volume") {
          value = m.volume;
          unit = "mm3";
        } else if (!m.massKnown) {
          why = "no mass: a body has no material density";
        } else if (kind == "mass") {
          value = m.massG;
          unit = "g";
        } else if (kind == "centre_of_mass") {
          value = m.centerOfMass[axis == "x" ? 0 : axis == "y" ? 1 : 2];
          unit = "mm";
        } else {
          const int k = axis == "xx" ? 0 : axis == "yy" ? 1 : 2;
          value = m.inertiaGmm2[k][k] * 1e-9; // g mm2 -> kg m2
          unit = "kg m2";
        }
      } else if (kind == "section_area") {
        value = partmeasure::SectionAreaMeasure(*doc, r.measure).value;
        unit = "mm2";
      } else if (kind == "body_count") {
        value = static_cast<double>(partmeasure::BodyCount(*doc));
        unit = "bodies";
      } else if (kind == "bbox") {
        const glm::dvec3 size = partmeasure::BoxSize(*doc);
        const std::string axis = r.measure.at("axis").get<std::string>();
        value = axis == "x" ? size.x : axis == "y" ? size.y : size.z;
        unit = "mm";
      } else if (kind == "min_radius") {
        value = partmeasure::MinRadius(*doc, r.measure).value;
        unit = "mm";
      } else if (kind == "study_result" || kind == "study_probe") {
        for (size_t i = 0; i < in.studies.size(); ++i)
          if (in.studies[i].requirement.id == r.id)
            MeasureStudyOn(in, w, i, value, unit, why, row);
      } else if (kind == "reported") {
        why = "computed outside the app by '" +
              r.measure.value("by", std::string()) +
              "': a design sweep does not run external scripts";
      }
    }
  } catch (const Standard_Failure& e) {
    why = std::string("the measure failed: ") +
          (e.GetMessageString() ? e.GetMessageString() : "OpenCASCADE failure");
  } catch (const std::exception& e) {
    why = e.what();
  }
  out.unit = unit;
  if (!unit.empty())
    row["unit"] = unit;

  // Resolve bound expressions against the measurement scope when available.
  const req::Bound& b = r.bound;
  double lim = b.value, lo = b.min, hi = b.max;
  bool boundsOk = true;
  if (r.IsNumeric()) {
    const auto side = [&](const std::string& text, double& dest) {
      if (text.empty())
        return true;
      const req::ExpressionReading v = req::EvaluateIn(text, *boundScope);
      if (!v.value) {
        if (why.empty())
          why = "bound '" + text + "': " + v.error;
        return false;
      }
      dest = *v.value;
      return true;
    };
    boundsOk =
        side(b.value.expr, lim) && side(b.min.expr, lo) && side(b.max.expr, hi);
    out.limit = lim;
    out.limitMin = lo;
    out.limitMax = hi;
  }

  if (clash) {
    out.clash = true;
    out.overlapVolume = overlapVolume;
    out.state = "fail";
    out.note = why;
    row["state"] = "fail";
    row["clash"] = true;
    row["overlap_volume_mm3"] = overlapVolume;
    if (!why.empty())
      row["note"] = why;
    out.row = std::move(row);
    return out;
  }

  if (verdictPass) {
    out.state = *verdictPass ? "pass" : "fail";
    out.note = *verdictPass ? std::string() : why;
    row["state"] = out.state;
    if (!*verdictPass && !why.empty())
      row["note"] = why;
    out.row = std::move(row);
    return out;
  }

  if (!value) {
    out.state = "unresolved";
    out.note = why.empty() ? std::string("could not be measured") : why;
    row["state"] = "unresolved";
    row["note"] = out.note;
    out.row = std::move(row);
    return out;
  }
  out.value = *value;
  row["value"] = *value;
  if (!boundsOk) {
    out.state = "unresolved";
    out.note = why;
    row["state"] = "unresolved";
    row["note"] = why;
    out.row = std::move(row);
    return out;
  }
  const bool pass = req::Holds(b, *value, lim, lo, hi);
  out.state = pass ? "pass" : "fail";
  row["state"] = out.state;
  if (!pass) {
    const std::string u = unit.empty() ? "" : " " + unit;
    out.note = "measured " + Num(*value) + u + ", must be " +
               (b.kind == "at_most"    ? "<= " + Num(lim)
                : b.kind == "at_least" ? ">= " + Num(lim)
                                       : Num(lo) + " .. " + Num(hi)) +
               u;
    row["note"] = out.note;
  }
  out.row = std::move(row);
  return out;
}

// Evaluates every part/sketch/assembly/requirement at the worker's current
// state and populates `PointEval` (and its JSON summary).
PointEval EvaluatePoint(const Inputs& in, Worker& w,
                        const std::vector<double>& values, bool isBase) {
  PointEval eval;
  eval.values = values;
  eval.symbols = w.symbols;
  json parts = json::array();
  json reasons = json::array();
  for (size_t k = 0; k < in.parts.size(); k++) {
    const Document& doc = *w.docs[k];
    json p{{"document", in.parts[k].id}, {"name", in.parts[k].name}};
    json broken = json::array();
    for (size_t i = 0; i < doc.FeatureCount(); i++) {
      const Feature* f = doc.GetFeature(i);
      if (f->GetError().empty())
        continue;
      broken.push_back({{"feature_id", f->GetId()},
                        {"name", f->GetName()},
                        {"error", f->GetError()}});
      reasons.push_back("'" + in.parts[k].name + "': '" + f->GetName() + "' " +
                        f->GetError());
      eval.regenOk = false;
    }
    p["regen"] = broken.empty() ? "ok" : "broken";
    if (!broken.empty())
      p["broken"] = broken;
    json sketches = json::array();
    for (const SketchState& s : Sketches(doc)) {
      const auto key = std::make_pair(k, s.id);
      if (isBase)
        w.baseDof[key] = s.dof;
      const auto it = w.baseDof.find(key);
      const bool moved = it != w.baseDof.end() && it->second != s.dof;
      if (s.ok && !moved)
        continue;
      json sj{{"feature_id", s.id},
              {"name", s.name},
              {"ok", s.ok},
              {"dof", s.dof},
              {"conflicting", s.conflicting}};
      if (!s.why.empty())
        sj["why"] = s.why;
      sketches.push_back(std::move(sj));
      if (!s.ok) {
        eval.sketchesOk = false;
        reasons.push_back("'" + in.parts[k].name + "': sketch '" + s.name +
                          "' " + (s.why.empty() ? "does not solve" : s.why));
      }
    }
    if (!sketches.empty())
      p["sketches"] = sketches;
    try {
      const Measure::DocumentMass m = partmeasure::MassOf(doc);
      p["volume_mm3"] = m.volume;
      p["mass_g"] = m.massKnown ? json(m.massG) : json(nullptr);
    } catch (const std::exception& e) {
      p["volume_mm3"] = nullptr;
      p["mass_g"] = nullptr;
      p["mass_note"] = e.what();
    }
    parts.push_back(std::move(p));
  }
  for (const uint64_t asmId : in.activeAssemblies) {
    if (const auto it = w.asmErrors.find(asmId);
        it != w.asmErrors.end() && !it->second.empty()) {
      const auto nit = w.asmNames.find(asmId);
      const std::string name =
          nit != w.asmNames.end() ? nit->second : std::to_string(asmId);
      reasons.push_back("assembly '" + name + "': " + it->second);
      eval.assembliesOk = false;
    }
  }
  json reqs = json::array();
  std::vector<req::Requirement> all = in.requirements;
  for (const StudyMeasure& sm : in.studies)
    all.push_back(sm.requirement);
  eval.readings.reserve(all.size());
  for (const req::Requirement& r : all) {
    PointReading pr = MeasureOn(in, w, r);
    if (pr.state != "pass")
      reasons.push_back("requirement '" + r.name + "' " + pr.state +
                        (pr.note.empty() ? std::string() : ": " + pr.note));
    reqs.push_back(pr.row);
    eval.readings.push_back(std::move(pr));
  }
  eval.ok = reasons.empty();
  for (const json& r : reasons)
    eval.reasons.push_back(r.get<std::string>());
  eval.record = {{"parts", parts}, {"requirements", reqs}, {"ok", eval.ok}};
  if (!reasons.empty())
    eval.record["why"] = reasons;
  return eval;
}

json Record(const Inputs& in, Worker& w, bool isBase) {
  std::vector<double> vals;
  vals.reserve(in.spec.variables.size());
  for (const Variable& v : in.spec.variables)
    vals.push_back(v.value);
  return EvaluatePoint(in, w, vals, isBase).record;
}

// The copies at `values`: each swept variable's expression overridden by
// its value, as a configuration overrides one, so its dependents follow.
void Apply(const Inputs& in, Worker& w, const std::vector<double>& values) {
  const auto& vars = in.spec.variables;
  for (size_t j = 0; j < vars.size(); j++) {
    if (vars[j].part != 0)
      continue;
    for (Parameter& p : w.params)
      if (p.name == vars[j].name)
        p.expression = ValueText(values[j]);
  }
  w.Evaluate();
  for (size_t k = 0; k < in.parts.size(); k++) {
    Document& doc = *w.docs[k];
    Document::BulkEdit bulk(doc); // one regeneration, whatever changed
    for (size_t j = 0; j < vars.size(); j++) {
      if (vars[j].part != in.parts[k].id)
        continue;
      const Parameter* had = doc.FindParameter(vars[j].name);
      doc.SetParameter(vars[j].name, ValueText(values[j]),
                       had ? had->comment : std::string());
    }
  }
  SolveAssembliesOn(in, w);
}

void Load(const Inputs& in, Worker& w, bool evaluateBase) {
  for (const StudyMeasure& sm : in.studies)
    w.sims.push_back(sm.sim->Clone());
  w.params = in.projectParameters;
  lookuptable::AddCellSymbols(in.tables, w.cells);
  w.Evaluate();
  for (size_t k = 0; k < in.parts.size(); k++) {
    const PartCopy& part = in.parts[k];
    auto doc = DocumentIO::Load(
        part.file.string(), DocumentIO::ProjectScope{&w.symbols, &w.params});
    if (!doc)
      throw std::runtime_error("the copy of '" + part.name +
                               "' could not be read back: " + doc.error());
    for (const SketchState& s : Sketches(**doc))
      w.baseDof[{k, s.id}] = s.dof;
    w.docs.push_back(std::move(*doc));
  }
  for (const StaticPartCopy& sp : in.staticParts) {
    auto doc = DocumentIO::Load(
        sp.file.string(), DocumentIO::ProjectScope{&w.symbols, &w.params});
    if (!doc)
      throw std::runtime_error("the static copy of part " +
                               std::to_string(sp.id) +
                               " could not be read back: " + doc.error());
    w.staticDocs[{sp.id, sp.configuration}] = std::move(*doc);
  }
  for (const AssemblyCopy& ac : in.assemblies) {
    auto asmDoc = DocumentIO::LoadAssembly(ac.file.string());
    if (!asmDoc)
      throw std::runtime_error("the copy of assembly '" + ac.name +
                               "' could not be read back: " + asmDoc.error());
    w.asmNames[ac.id] = ac.name;
    w.baseAssemblies[ac.id] = std::move(*asmDoc);
  }
  if (!w.baseAssemblies.empty()) {
    std::map<uint64_t, int> depthOf;
    const std::function<int(uint64_t, int)> depth = [&](uint64_t id,
                                                        int level) -> int {
      if (level > 8)
        return 0;
      if (const auto hit = depthOf.find(id); hit != depthOf.end())
        return hit->second;
      int deepest = 0;
      if (const auto it = w.baseAssemblies.find(id);
          it != w.baseAssemblies.end() && it->second) {
        for (const Occurrence& occ : it->second->GetOccurrences()) {
          if (occ.refKind == OccurrenceRef::Assembly &&
              w.baseAssemblies.contains(occ.partId))
            deepest = std::max(deepest, depth(occ.partId, level + 1) + 1);
        }
      }
      depthOf[id] = deepest;
      return deepest;
    };
    std::vector<std::pair<int, uint64_t>> ordered;
    ordered.reserve(w.baseAssemblies.size());
    for (const auto& [id, ptr] : w.baseAssemblies)
      ordered.emplace_back(depth(id, 0), id);
    std::stable_sort(
        ordered.begin(), ordered.end(),
        [](const auto& a, const auto& b) { return a.first < b.first; });
    w.asmOrder.reserve(ordered.size());
    for (const auto& [lvl, id] : ordered) {
      (void)lvl;
      w.asmOrder.push_back(id);
    }
    SolveAssembliesOn(in, w);
  }
  if (evaluateBase)
    w.base = Record(in, w, /*isBase=*/true);
}

bool Hold(const Inputs& in, const Progress& progress) {
  const auto until =
      std::chrono::steady_clock::now() + std::chrono::milliseconds(in.holdMs);
  while (std::chrono::steady_clock::now() < until) {
    if (progress.cancel.load())
      return false;
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  return !progress.cancel.load();
}

json PointJson(const Inputs& in, const std::vector<double>& values,
               json record) {
  json v = json::object();
  for (size_t j = 0; j < in.spec.variables.size(); j++)
    v[in.spec.variables[j].name] = values[j];
  record["values"] = v;
  return record;
}

std::string Why(const json& record) {
  std::string out;
  for (const json& r : record.value("why", json::array()))
    out += (out.empty() ? "" : "; ") + r.get<std::string>();
  return out;
}

// One side of a variable's walk from its own value: the last good value
// before the first failing one, nearest the base first.
struct Bracket {
  std::optional<double> lastOk;
  std::optional<double> failed;
  std::string why;
};

Bracket Side(double base, bool baseOk, const std::vector<double>& at,
             const std::vector<const json*>& records, bool below) {
  std::vector<size_t> order;
  for (size_t k = 0; k < at.size(); k++)
    if (below ? at[k] < base : at[k] > base)
      order.push_back(k);
  std::sort(order.begin(), order.end(), [&](size_t a, size_t b) {
    return below ? at[a] > at[b] : at[a] < at[b];
  });
  Bracket out;
  if (baseOk)
    out.lastOk = base;
  for (size_t k : order) {
    if (records[k]->at("ok").get<bool>()) {
      out.lastOk = at[k];
      continue;
    }
    out.failed = at[k];
    out.why = Why(*records[k]);
    return out;
  }
  out.lastOk.reset();
  return out;
}

struct ChunkResult {
  json points = json::array();
  json firstFailure; // variable chunks only: {below?, above?}
};

void RunChunk(const Inputs& in, Worker& w, const Chunk& chunk, ChunkResult& out,
              Progress& progress, size_t planned) {
  const auto& vars = in.spec.variables;
  std::vector<double> at;
  std::vector<json> records;
  const auto label = [&](const std::vector<double>& values) {
    std::string text;
    if (chunk.variable >= 0) {
      text = vars[chunk.variable].name + " = " + Num(values[chunk.variable]);
    } else {
      for (size_t j = 0; j < vars.size(); j++)
        text += (j ? ", " : "") + vars[j].name + " = " + Num(values[j]);
    }
    std::lock_guard lock(progress.mutex);
    progress.label = text + " (" + std::to_string(progress.done.load() + 1) +
                     " of " + std::to_string(planned) + ")";
  };
  const auto runPoint = [&](const std::vector<double>& values) -> bool {
    if (!Hold(in, progress))
      return false;
    label(values);
    Apply(in, w, values);
    json rec = Record(in, w, false);
    out.points.push_back(PointJson(in, values, rec));
    if (chunk.variable >= 0) {
      at.push_back(values[chunk.variable]);
      records.push_back(std::move(rec));
    }
    progress.done.fetch_add(1);
    return true;
  };
  for (const std::vector<double>& values : chunk.points)
    if (!runPoint(values))
      return;
  if (chunk.variable < 0)
    return;
  const Variable& v = vars[chunk.variable];
  const bool baseOk = w.base.at("ok").get<bool>();
  const auto bracket = [&](bool below) {
    std::vector<const json*> refs;
    for (const json& r : records)
      refs.push_back(&r);
    return Side(v.value, baseOk, at, refs, below);
  };
  json ff = json::object();
  for (bool below : {true, false}) {
    Bracket b = bracket(below);
    if (!b.failed)
      continue;
    // Bisect the bracket: each midpoint either moves the last good value
    // toward the failure or the failure toward it.
    for (int k = 0; k < in.spec.refine && b.lastOk; k++) {
      std::vector<double> values(vars.size());
      for (size_t j = 0; j < vars.size(); j++)
        values[j] = vars[j].value;
      values[chunk.variable] = (*b.lastOk + *b.failed) / 2.0;
      if (!runPoint(values))
        break;
      b = bracket(below);
    }
    json side{{"failed", *b.failed}, {"why", b.why}};
    side["last_ok"] = b.lastOk ? json(*b.lastOk) : json(nullptr);
    ff[below ? "below" : "above"] = std::move(side);
  }
  out.firstFailure = std::move(ff);
}

} // namespace

json Run(const Inputs& in, Progress& progress) {
  RunShared shared;
  const std::vector<Chunk> chunks = PlanChunks(in.spec);
  const size_t planned = PlannedCount(in.spec);
  std::vector<ChunkResult> results(chunks.size());
  std::atomic<size_t> next{0};
  std::mutex baseMutex;
  json base;
  std::string error;
  std::mutex errorMutex;
  // Each chunk regenerates the document: booleans, which a kernel with a
  // shared error-handler stack makes slower the more threads run them
  // (cad/KernelThreads.h).
  const size_t workers = std::max<size_t>(
      1, std::min(cad::BooleanWorkers(parallel::Workers()), chunks.size()));
  parallel::For(workers, [&](size_t workerIndex) {
    // OCC's signal handler is per thread; a pool thread has none yet.
    ArmOccSignalHandlers();
    try {
      if (progress.cancel.load())
        return;
      Worker w;
      w.shared = &shared;
      w.progress = &progress;
      Load(in, w, /*evaluateBase=*/workerIndex == 0);
      if (workerIndex == 0) {
        std::lock_guard lock(baseMutex);
        base = w.base;
      }
      for (size_t c = next.fetch_add(1); c < chunks.size();
           c = next.fetch_add(1)) {
        if (progress.cancel.load())
          return;
        RunChunk(in, w, chunks[c], results[c], progress, planned);
      }
    } catch (const Standard_Failure& e) {
      std::lock_guard lock(errorMutex);
      error = std::string("OpenCASCADE: ") +
              (e.GetMessageString() ? e.GetMessageString() : "failure");
      progress.cancel.store(true);
    } catch (const std::exception& e) {
      std::lock_guard lock(errorMutex);
      error = e.what();
      progress.cancel.store(true);
    }
  });
  if (!error.empty())
    throw std::runtime_error(error);
  json points = json::array();
  json firstFailure = json::object();
  for (size_t c = 0; c < chunks.size(); c++) {
    for (json& p : results[c].points)
      points.push_back(std::move(p));
    if (chunks[c].variable >= 0 && results[c].firstFailure.is_object() &&
        !results[c].firstFailure.empty())
      firstFailure[in.spec.variables[chunks[c].variable].name] =
          results[c].firstFailure;
  }
  json baseValues = json::object();
  for (const Variable& v : in.spec.variables)
    baseValues[v.name] = v.value;
  if (base.is_object())
    base["values"] = baseValues;
  json out{{"points", points},
           {"base", base},
           {"first_failure", firstFailure},
           {"cancelled", progress.cancel.load()}};
  if (!in.studies.empty())
    out["studies"] = {{"solved", shared.solved.load()},
                      {"reused", shared.reused.load()},
                      {"solve_seconds", shared.solveSeconds},
                      {"budget_s", in.studyBudgetS},
                      {"budget_spent", shared.budgetSpent.load()}};
  if (!in.motions.empty())
    out["motions"] = {{"solved", shared.motionSolved.load()},
                      {"reused", shared.motionReused.load()},
                      {"solve_seconds", shared.motionSeconds},
                      {"budget_s", in.motionBudgetS},
                      {"budget_spent", shared.motionBudgetSpent.load()}};
  return out;
}

struct Evaluator::Impl {
  Inputs in;
  RunShared shared;
  std::vector<std::unique_ptr<Worker>> workers;

  Impl(const Inputs& inputs, size_t workerCount,
       std::chrono::steady_clock::time_point started)
      : in(inputs) {
    shared.started = started;
    const size_t n = std::max<size_t>(1, workerCount);
    workers.resize(n);
    std::string error;
    std::mutex errorMutex;
    parallel::For(n, [&](size_t idx) {
      ArmOccSignalHandlers();
      try {
        auto w = std::make_unique<Worker>();
        w->shared = &shared;
        Load(in, *w, /*evaluateBase=*/false);
        workers[idx] = std::move(w);
      } catch (const Standard_Failure& e) {
        std::lock_guard lock(errorMutex);
        error = std::string("OpenCASCADE: ") +
                (e.GetMessageString() ? e.GetMessageString() : "failure");
      } catch (const std::exception& e) {
        std::lock_guard lock(errorMutex);
        error = e.what();
      }
    });
    if (!error.empty())
      throw std::runtime_error(error);
  }
};

Evaluator::Evaluator(const Inputs& in, size_t workerCount,
                     std::chrono::steady_clock::time_point started)
    : m_impl(std::make_unique<Impl>(in, workerCount, started)) {}

Evaluator::~Evaluator() = default;

size_t Evaluator::Workers() const { return m_impl->workers.size(); }

std::vector<PointEval>
Evaluator::EvaluateBatch(const std::vector<std::vector<double>>& points,
                         Progress& progress) {
  std::vector<PointEval> out(points.size());
  if (points.empty())
    return out;
  const size_t activeWorkers =
      std::max<size_t>(1, std::min(m_impl->workers.size(), points.size()));
  std::atomic<size_t> next{0};
  std::string error;
  std::mutex errorMutex;
  parallel::For(activeWorkers, [&](size_t workerIdx) {
    ArmOccSignalHandlers();
    Worker& w = *m_impl->workers[workerIdx];
    w.progress = &progress;
    try {
      for (size_t i = next.fetch_add(1); i < points.size();
           i = next.fetch_add(1)) {
        if (progress.cancel.load() || !Hold(m_impl->in, progress))
          return;
        {
          // What this worker measures; a solve appends what it waits on.
          std::string text;
          const auto& vars = m_impl->in.spec.variables;
          for (size_t j = 0; j < vars.size() && j < points[i].size(); j++)
            text += (j ? ", " : "") + vars[j].name + " = " + Num(points[i][j]);
          std::lock_guard lock(progress.mutex);
          progress.label = std::move(text);
        }
        Apply(m_impl->in, w, points[i]);
        out[i] = EvaluatePoint(m_impl->in, w, points[i], /*isBase=*/false);
        out[i].complete = !progress.cancel.load();
        progress.done.fetch_add(1);
      }
    } catch (const Standard_Failure& e) {
      std::lock_guard lock(errorMutex);
      error = std::string("OpenCASCADE: ") +
              (e.GetMessageString() ? e.GetMessageString() : "failure");
      progress.cancel.store(true);
    } catch (const std::exception& e) {
      std::lock_guard lock(errorMutex);
      error = e.what();
      progress.cancel.store(true);
    }
    w.progress = nullptr;
  });
  if (!error.empty())
    throw std::runtime_error(error);
  return out;
}

size_t Evaluator::StudiesSolved() const { return m_impl->shared.solved.load(); }
size_t Evaluator::StudiesReused() const { return m_impl->shared.reused.load(); }
double Evaluator::StudySeconds() const { return m_impl->shared.solveSeconds; }
bool Evaluator::StudyBudgetSpent() const {
  return m_impl->shared.budgetSpent.load();
}
size_t Evaluator::MotionsSolved() const {
  return m_impl->shared.motionSolved.load();
}
size_t Evaluator::MotionsReused() const {
  return m_impl->shared.motionReused.load();
}
double Evaluator::MotionSeconds() const { return m_impl->shared.motionSeconds; }
bool Evaluator::MotionBudgetSpent() const {
  return m_impl->shared.motionBudgetSpent.load();
}

} // namespace sweep
