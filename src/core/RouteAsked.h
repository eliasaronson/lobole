// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// What a route's solve asked of the bodies and runs around it, and the runs
// solved lately (docs/assemblies/routing.md#what-a-solve-asked).
//
// A solve may read every leaf in the region round its blind run
// (Solved::reads), but what it asks is narrower: is anything nearer this
// point than so far. `Asked` is every such point with how far from it a leaf
// could have changed the answer, so the same solve over a field that differs
// only further away than that gives the same run, bit for bit.

#include "core/Route.h"
#include "core/RouteField.h"

#include <glm/glm.hpp>

#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <list>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

struct Route;

namespace route {

struct Resolution;
struct Section;
struct SteerSeed;

struct Asked {
  // The points asked about in one cube of space: their box (rounded
  // outward), and the furthest from any of them a leaf's box could be and
  // still have mattered.
  struct Cell {
    glm::vec3 lo{0.0f}, hi{0.0f};
    float reach = 0.0f;
  };
  struct Layer {
    std::vector<Cell> cells;
    struct Block {
      glm::vec3 lo{0.0f}, hi{0.0f};
      float reach = 0.0f;
      uint32_t start = 0, count = 0;
    };
    std::vector<Block> blocks; // the cells in runs, each run's box
    // Whether a leaf in `b`, measured `extraMm` nearer than its box, could
    // have changed an answer.
    bool Near(const Box& b, double extraMm) const;
  };
  Layer bodies, runs;
  // The leaves near what was asked, of the field it was asked of (KeyOver).
  uint64_t key = 0;

  // The leaves that could have changed an answer, as one hash: the bodies by
  // what and where they are, to the bit, and another route's run by its
  // stretch near the points. `bodies` in the field's order; `tubes` in any.
  uint64_t KeyOver(const std::vector<const FieldLeaf*>& bodies,
                   const std::vector<FieldLeaf>& tubes) const;
  size_t Bytes() const {
    return sizeof(*this) +
           (bodies.cells.size() + runs.cells.size()) * sizeof(Cell) +
           (bodies.blocks.size() + runs.blocks.size()) * sizeof(Layer::Block);
  }
};

// Gathers an Asked while a solve runs. One thread's: branches steered side
// by side each have their own, merged after.
class AskedLog {
public:
  // `pts` were measured against the leaves `m` reads, and one whose surface
  // is further than `reachMm` from every probe's could not have mattered.
  void Add(const std::vector<Probe>& pts, double reachMm, Measure m);
  void Merge(const AskedLog& o);
  Asked Freeze() const;

private:
  struct Cell {
    glm::dvec3 lo{0.0}, hi{0.0};
    double reach = 0.0;
  };
  using Cells = std::unordered_map<uint64_t, Cell>;
  static Asked::Layer Frozen(const Cells& cells);
  Cells m_bodies, m_runs;
};

// Every node of `res` to the bit: Resolution::key rounds a place to the
// nanometre, which a saved run is recognised by.
uint64_t NodesKey(const Resolution& res);

// Runs solved lately, by everything their solve read: a motion study's
// routes are asked for again by every report over it, and an undo brings
// back a pose already solved. Bounded; the least lately used goes first.
// Any thread.
class RunStore {
public:
  // What a build of `r` at `res` from `seeds` reads but for its field.
  static uint64_t KeyOf(const Route& r, const Resolution& res,
                        const std::vector<SteerSeed>* seeds, bool field);
  // The run stored under `key` that `same` says was solved in the field
  // there is now (a run without a clearance reads none), or null.
  std::shared_ptr<const Solved>
  Find(uint64_t key, const std::function<bool(const Solved&)>& same);
  void Add(uint64_t key, std::shared_ptr<const Solved> run);
  void Clear();
  size_t Count() const;

  // The app's one store.
  static RunStore& Shared();

private:
  static constexpr size_t kBytes = size_t{192} << 20;
  struct Entry {
    uint64_t key = 0;
    std::shared_ptr<const Solved> run;
    size_t bytes = 0;
  };
  mutable std::mutex m_mutex;
  std::list<Entry> m_entries; // the latest used first
  std::unordered_multimap<uint64_t, std::list<Entry>::iterator> m_byKey;
  size_t m_bytes = 0;
};

// What a route keeping a clearance is steered against, as a caller has it:
// the flattened assembly (`bodies`; an error in it: unchecked, as no bodies
// at all) and the runs solved before the route.
struct Surroundings {
  const Leaves* bodies = nullptr;
  const std::vector<Tube>* before = nullptr;
};
struct StoredBuild {
  std::shared_ptr<const Solved> run; // null: it does not build (`why`)
  bool reused = false;               // from the store: nothing was solved
  // over `around`: the field the run was steered against, when `wantField`
  // (Field::Worst of the run reads it), and its key (CombineKeys)
  std::shared_ptr<const Field> field;
  uint64_t fieldKey = 0;
};
// BuildAround of `r` against `around` -- Build without it -- or the same
// run from the store when everything that solve asked reads the same now.
// On the main thread (Leaves::Take meshes).
StoredBuild BuildStored(const Route& r, const Section& section,
                        const Resolution& res, std::string* why,
                        const Surroundings* around,
                        const std::vector<SteerSeed>* seeds = nullptr,
                        bool wantField = false,
                        RunStore& store = RunStore::Shared());

} // namespace route
