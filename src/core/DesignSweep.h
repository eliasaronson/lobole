// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// The design sweep (docs/requirements/README.md#design-sweep): the model
// regenerated over ranges of its variables, on copies, to find where it
// stops building or stops meeting its requirements.
//
// A design RANGE is not a tolerance. A tolerance is variation about a
// nominal the model already has and drives no geometry; a range is over the
// variables themselves, and every value in it is a different nominal the
// model is regenerated at. A sweep's points are configurations nobody saved.
//
// This file is the planning, the walk over the points and what a point
// records. It knows no AppState: the app (src/remote/RemoteRequirements.cpp)
// checks the request, writes each part it rebuilds to its saved form with a
// copy of the project variables and tables, and runs this on a worker, which
// reads them back as ReadProject's parallel load does -- so no OCC shape is
// shared with the open document.

#include "core/Document.h"
#include "core/LookupTable.h"
#include "core/MotionStudy.h"
#include "core/Occurrence.h"
#include "core/Requirements.h"
#include "core/fem/SimDocument.h"

#include <nlohmann/json.hpp>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

namespace sweep {

inline constexpr int kDefaultSamples = 5;
inline constexpr int kMaxSamples = 33;
inline constexpr int kMaxRefine = 8;
inline constexpr int kMaxCornerVariables = 8;
inline constexpr size_t kDefaultMaxPoints = 64;
inline constexpr size_t kMaxPointsCeiling = 256;

struct Variable {
  std::string name;
  double min = 0.0, max = 0.0;
  uint64_t part = 0;  // 0: a project variable; else the part whose local one
  double value = 0.0; // its value now: the base every other point varies from
};

struct Spec {
  std::vector<Variable> variables;
  int samples = kDefaultSamples; // per variable, ends included
  bool corners = false;          // the box's corners and its centre too
  int refine = 0;                // bisections of each bracket found
};

// The points a spec plans, in walk order: one chunk per variable (its
// samples, evenly spaced, the others at their values), then -- corners --
// one of the box's 2^n corners and its centre. Each point is every swept
// variable's value, in `variables` order.
struct Chunk {
  int variable = -1; // -1: the corners chunk
  std::vector<std::vector<double>> points;
};
std::vector<Chunk> PlanChunks(const Spec& spec);

// What a spec costs at most: every sample and corner, and `refine`
// bisections on each side of each variable.
size_t PlannedCount(const Spec& spec);

// One part the sweep rebuilds: its slot id, its name, and its saved form.
struct PartCopy {
  uint64_t id = 0;
  std::string name;
  std::filesystem::path file;
};

// One assembly (top-level or nested sub-assembly) a sweep measures: its slot
// id, its name, and its saved form.
struct AssemblyCopy {
  uint64_t id = 0;
  std::string name;
  std::filesystem::path file;
};

// A non-rebuilt part in a measured assembly's subtree, saved once in its
// placed configuration so each worker loads independent B-Reps.
struct StaticPartCopy {
  uint64_t id = 0;
  uint64_t configuration = 0;
  std::filesystem::path file;
};

// A motion study a sweep solves at every point for `motion_value`,
// `clearance {motion_study}` or `motion_clean`. Kinematics-only unless
// `needClashes` is true (e.g., `motion_clean`).
struct MotionMeasure {
  uint64_t assembly = 0;
  uint64_t study = 0;
  bool needClashes = false;
};

// A study requirement a sweep measures (docs/requirements/README.md
// #design-sweep): at every point its simulation's study is planned on the
// rebuilt part, meshed and solved, unless a run of the same inputs is in
// the cache.
struct StudyMeasure {
  req::Requirement requirement;
  uint64_t part = 0; // the rebuilt part's slot id: the simulation's subject
  uint64_t study = 0;
  // The simulation as it is now, without its results (its meshes kept,
  // shared): each worker solves on a clone of its own.
  std::shared_ptr<const fem::SimDocument> sim;
};

// What a study solved at a sweep's point answers, by its run's input hash
// (fem::RunInputKey of fem::SimStudyInputKey): a rerun of the sweep, or a
// point whose inputs a stored result was solved at, solves nothing. The
// app keeps one for the session; workers read and write it under `mutex`.
struct StudyCache {
  std::mutex mutex;
  std::map<uint64_t, std::shared_ptr<const fem::StudyRuntime>> byHash;
  static constexpr size_t kCapacity = 64;
  std::shared_ptr<const fem::StudyRuntime> Find(uint64_t hash);
  void Put(uint64_t hash, std::shared_ptr<const fem::StudyRuntime> rt);
};

// What a motion study solved at a sweep's point answers, by its run's input
// hash (motion::InputKey of the effective MotionStudy).
struct MotionCache {
  std::mutex mutex;
  std::map<uint64_t, std::shared_ptr<const motion::Result>> byHash;
  static constexpr size_t kCapacity = 64;
  std::shared_ptr<const motion::Result> Find(uint64_t hash);
  void Put(uint64_t hash, std::shared_ptr<const motion::Result> res);
};

// Shared clearance measurement inputs and solver used by both
// RemoteRequirements::MeasureClearance and DesignSweep.
struct ClearanceInputs {
  std::vector<Body> A, B;
  struct Pose {
    glm::dmat4 xa{1.0}, xb{1.0};
    double driver = 0.0;
    // Per body of A and of B, when a side's bodies move apart -- a whole
    // flexible placement, whose parts move on their own -- the matrix that
    // carries each from where it stands now; empty = xa / xb for every one.
    std::vector<glm::dmat4> perA, perB;
    // Where it was taken, when over several studies: the study, the sample
    // and whether its driver turns.
    uint64_t study = 0;
    size_t sample = 0;
    bool turns = false;
  };
  std::vector<Pose> poses;
  bool mesh = true;
  bool copies = false;
  bool overStudy = false;
  bool turns = false;       // the driver is a rotation, held in radians
  uint64_t studyId = 0;     // for the messages
  bool manyStudies = false; // name the study and sample of the smallest
  int holdMs = 0;           // TestHoldMs
  size_t maxThreads = 0;    // 0 = parallel::MachineWorkers()
  ClearanceInputs() = default;
  ClearanceInputs(const ClearanceInputs&) = delete;
  ClearanceInputs& operator=(const ClearanceInputs&) = delete;
  ~ClearanceInputs();
};

struct ClearanceReading {
  std::optional<double> value;
  std::string unit = "mm";
  bool pass = true;
  nlohmann::json detail;
};

void SmallestGap(const ClearanceInputs& in, ClearanceReading& out,
                 const std::atomic<bool>& cancel,
                 std::atomic<double>& fraction);

struct Inputs {
  Spec spec;
  std::vector<Parameter> projectParameters;
  std::vector<lookuptable::Table> tables;
  std::vector<PartCopy> parts;
  std::vector<AssemblyCopy> assemblies;
  std::vector<StaticPartCopy> staticParts;
  // Top-level assemblies solved and measured at each point.
  std::vector<uint64_t> activeAssemblies;
  // Measured at every point: `expression`, `mass`, `volume`,
  // `section_area`, `body_count`, `bbox`, `min_radius` of a rebuilt part,
  // and `motion_value`, `clearance`, `motion_clean` of a measured assembly.
  std::vector<req::Requirement> requirements;
  // Measured at every point too, each by a solve (or a cached one), under
  // `studyBudgetS` of solving in all: once it is spent, a point's study
  // reads unresolved, saying so, and the answer says `budget_spent`.
  std::vector<StudyMeasure> studies;
  std::vector<MotionMeasure> motions;
  double studyBudgetS = 0.0;
  double motionBudgetS = 0.0;
  double convergeAutoS = 0.0; // the converge_auto_s preference
  std::shared_ptr<StudyCache> studyCache;
  std::shared_ptr<MotionCache> motionCache;
  int holdMs = 0; // tests: how long each point waits first, cancellable
};

// What a running sweep reports, written by its workers and read by the
// app's main thread.
struct Progress {
  std::atomic<bool> cancel{false};
  std::atomic<size_t> done{0};
  std::mutex mutex;
  std::string label; // "cam_d = 27.5 (7 of 15)"; under `mutex`
};

// Structured reading of one requirement at an evaluated point, used by both
// DesignSweep and Optimize.
struct PointReading {
  uint64_t id = 0;
  std::string name;
  std::string state; // "pass" | "fail" | "unresolved"
  std::optional<double> value;
  std::string unit;
  std::string note;
  std::string boundKind; // "at_most" | "at_least" | "within" | "pass"
  double limit = 0.0;
  double limitMin = 0.0;
  double limitMax = 0.0;
  bool isNumeric = true;
  bool clash = false;
  double overlapVolume = 0.0;
  nlohmann::json row; // serialized sweep requirement row
};

// Structured result of evaluating one point on a worker's copies.
struct PointEval {
  std::vector<double> values;
  bool ok = true;
  bool regenOk = true;
  bool sketchesOk = true;
  bool assembliesOk = true; // every measured assembly's mates and exprs stand
  // False when a cancel (the user's, or a search's budget) was raised while
  // the point was measured: a motion or study solve may have been cut short,
  // so its readings are not the design's and a search must not keep them.
  bool complete = true;
  std::vector<std::string> reasons;
  std::vector<PointReading> readings;
  SymbolTable symbols;   // evaluated project symbols at this point
  nlohmann::json record; // {parts, requirements, ok, why?}
};

// Holds `workerCount` isolated copies of the sweep's inputs and evaluates
// batches of points in parallel on them, keeping each worker's regen cache
// warm across evaluations. Used by Optimize (and shares the evaluation engine
// with Run).
class Evaluator {
public:
  Evaluator(const Inputs& in, size_t workerCount,
            std::chrono::steady_clock::time_point started =
                std::chrono::steady_clock::now());
  ~Evaluator();
  Evaluator(const Evaluator&) = delete;
  Evaluator& operator=(const Evaluator&) = delete;

  size_t Workers() const;
  std::vector<PointEval>
  EvaluateBatch(const std::vector<std::vector<double>>& points,
                Progress& progress);

  size_t StudiesSolved() const;
  size_t StudiesReused() const;
  double StudySeconds() const;
  bool StudyBudgetSpent() const;
  size_t MotionsSolved() const;
  size_t MotionsReused() const;
  double MotionSeconds() const;
  bool MotionBudgetSpent() const;

private:
  struct Impl;
  std::unique_ptr<Impl> m_impl;
};

// Runs the sweep on the calling thread and the workers it starts (at most
// parallel::Workers(), each walking its chunks in order on its own copy, so
// the regen cache re-executes only what the variable reaches). Cancel stops
// it between points and keeps what was measured. Returns {points, base,
// first_failure, cancelled}; throws when a copy cannot be read back.
nlohmann::json Run(const Inputs& in, Progress& progress);

// The value written into a copy for a swept variable: a number the
// evaluator reads back exactly.
std::string ValueText(double v);

} // namespace sweep
