// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// Clearance over a motion, through flexible placements
// (docs/assemblies/README.md#nearest-approach-over-a-motion): where a run
// put every LEAF of the assembly -- a moving part inside a flexible
// placement as well as a top-level one -- and, from that, what comes
// nearest to what over one or several studies. Pure: the assembly, the
// runs and the resolvers in; the main thread gathers the bodies, a worker
// may measure them.

#include "core/AssemblySolve.h"
#include "core/Feature.h"
#include "core/MotionStudy.h"
#include "core/Occurrence.h"

#include <glm/glm.hpp>

#include <atomic>
#include <cstdint>
#include <expected>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace motion {

// A leaf part of the flattened assembly by its id chain: the top-level
// occurrence, then the ids below it (FlatInstance::rootOccurrenceId and
// innerIds).
using LeafKey = std::vector<uint64_t>;

// Every leaf's world placement: as the assembly stands (`s` null), or as
// sample `s` of a run left it (route::PosedAt, then Flatten), which is
// where a moving occurrence inside a flexible placement is too.
std::expected<std::map<LeafKey, glm::dmat4>, std::string>
LeafPosesAt(const AssemblyDocument& asmDoc, const assembly::PartResolver& parts,
            const assembly::AssemblyResolver& assemblies,
            const Sample* s = nullptr);

// Whether `leaf` lies at or under `chain` (a chain of ids from the top).
bool Under(const LeafKey& leaf, const std::vector<uint64_t>& chain);

// One study's run as a reading over it sees it: the study, whether its
// driver turns, and the run.
struct StudyRun {
  uint64_t study = 0;
  bool turns = false;
  const Result* result = nullptr;
};

// Every solved sample of `runs`, and per sample the matrix carrying each
// leaf from where it stands now to where the sample puts it, for the
// leaves `want` (empty = every leaf). Refuses a run with an unsolved
// sample, naming how many: the answer there is unknown, not the best of the
// rest.
struct Moves {
  struct At {
    uint64_t study = 0;
    size_t sample = 0;
    double driver = 0.0; // rad or mm
    bool turns = false;
    std::map<LeafKey, glm::dmat4> move;
  };
  std::vector<At> samples;
};
std::expected<Moves, std::string>
MovesOver(const AssemblyDocument& asmDoc, const assembly::PartResolver& parts,
          const assembly::AssemblyResolver& assemblies,
          const std::vector<StudyRun>& runs,
          const std::vector<LeafKey>& want = {});

// The visible, non-reference bodies at or under `chain`, placed where they
// stand now, each with the leaf it belongs to.
struct ChainBodies {
  std::vector<Body> bodies;
  std::vector<LeafKey> leaves; // one per body
};
ChainBodies BodiesUnder(const AssemblyDocument& asmDoc,
                        const assembly::PartResolver& parts,
                        const assembly::AssemblyResolver& assemblies,
                        const std::vector<uint64_t>& chain);

// --- The nearest pairs over a motion ----------------------------------------

struct NearestLeaf {
  LeafKey key;
  std::string name;         // the display path, "Corner/Upright"
  std::vector<Body> bodies; // where they stand now
  glm::dvec3 lo{0.0}, hi{0.0};
  // The leaf's reference envelopes (a swept volume, a hull) as matter: a
  // leaf apart from its part's matter, measured only when a chain names it
  // and its part places nothing else, never by default.
  bool envelope = false;
};

struct NearestIn {
  std::vector<NearestLeaf> leaves;
  // Per sample, per leaf (by index), the move from now.
  struct At {
    uint64_t study = 0;
    size_t sample = 0;
    double driver = 0.0;
    bool turns = false;
    std::vector<glm::dmat4> move;
  };
  std::vector<At> samples;
  std::vector<size_t> of, against;                 // leaf indices
  std::vector<std::pair<size_t, size_t>> excepted; // leaf index pairs
  double withinMm = 0.0;
  bool exact = false;
  size_t limit = 10;
  bool copies = false;   // the bodies are the worker's own copies
  size_t maxThreads = 0; // 0 = parallel::MachineWorkers()
  NearestIn() = default;
  NearestIn(const NearestIn&) = delete;
  NearestIn& operator=(const NearestIn&) = delete;
  ~NearestIn();
};

struct NearestPair {
  size_t a = 0, b = 0; // leaf indices
  bool clash = false;
  double gapMm = 0.0;     // when not a clash
  double volumeMm3 = 0.0; // when a clash: the exact overlap
  uint64_t study = 0;
  size_t sample = 0;
  double driver = 0.0;
  bool turns = false;
};

struct NearestOut {
  std::vector<NearestPair> pairs; // clashes first, then nearest first
  size_t pairsScreened = 0;       // after the rigid ones were dropped
  size_t pairsMeasured = 0;       // whose boxes came within withinMm
  size_t pairsRigid = 0;          // never moved relative to each other
  size_t pairsWithin = 0;         // all of them within withinMm, before limit
  double deflectionMm = 0.0;      // the coarsest mesh tolerance (mesh mode)
};

// Gathers the leaves, the samples and the pairs on the main thread: `of`
// (default: every leaf that moves over the runs) against `against`
// (default: every visible leaf), `except` pairs of chains left out. A mesh
// body is a leaf's matter like any other, measured by its triangles; a
// chain whose parts place no matter is their reference envelopes, which no
// default takes. Refuses a chain that does not resolve or places no visible
// matter, a mesh body in exact mode (naming it), an unsolved sample, and a
// request with no pair left to measure, naming why.
struct NearestAsk {
  std::vector<std::vector<uint64_t>> of, against;
  std::vector<std::pair<std::vector<uint64_t>, std::vector<uint64_t>>> except;
  double withinMm = 0.0;
  bool exact = false;
  size_t limit = 10;
};
std::expected<void, std::string>
PrepareNearest(const AssemblyDocument& asmDoc,
               const assembly::PartResolver& parts,
               const assembly::AssemblyResolver& assemblies,
               const std::vector<StudyRun>& runs, const NearestAsk& ask,
               bool copies, NearestIn& in);

// The measure, on any thread: the broad phase on the leaves' boxes at every
// sample, then per pair the distance of the meshes at the samples whose
// boxes are nearest first, each bounded by the pair's best so far; `exact`
// asks the kernel at the samples whose mesh floor can still hold the
// minimum. A pair that overlaps is a clash with its volume (the exact
// check's), never a negative gap.
NearestOut Nearest(const NearestIn& in, const std::atomic<bool>& cancel,
                   std::atomic<double>& fraction);

} // namespace motion
