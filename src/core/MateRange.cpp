// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/MateRange.h"

#include "cad/KernelThreads.h"

#include "core/Angles.h"
#include "core/Document.h"
#include "core/MateRangeSeats.h"
#include "core/Measure.h"
#include "core/MeshCollide.h"
#include "core/MotionPairs.h"
#include "core/Parallel.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <deque>
#include <map>
#include <set>
#include <tuple>

namespace motion {

namespace {

using pairs::Key;
using pairs::Placed;
using seats::Ball;
using seats::Revolution;

constexpr double kTurn = 2.0 * 3.14159265358979323846;

// The step a derived search takes is at least the bound over this many: a
// sliver of sheet at the end of a long arm would otherwise ask for tens of
// thousands of solves. A count, not a length.
constexpr double kMaxSteps = 2000.0;
// Poses kept behind the walk, to step back to when the meshes missed a
// shallow overlap at the step before the one that found it.
constexpr size_t kKeep = 8;

const char* TypeWord(MateType t) {
  switch (t) {
  case MateType::Fastened:
    return "fastened";
  case MateType::Revolute:
    return "revolute";
  case MateType::Slider:
    return "slider";
  case MateType::Cylindrical:
    return "cylindrical";
  case MateType::Planar:
    return "planar";
  case MateType::Ball:
    return "ball";
  }
  return "?";
}

std::string MateLabel(const Mate& m) {
  return "mate " + std::to_string(m.id) +
         (m.name.empty() ? std::string() : " ('" + m.name + "')");
}

// What Solve changes: every placement and every mate's value. Restored
// element by element, so the driver pointer stays.
struct Pose {
  std::vector<Occurrence> occurrences;
  std::vector<Mate> mates;
  double value = 0.0;
  Pose() = default;
  Pose(const AssemblyDocument& d, double v)
      : occurrences(d.GetOccurrences()), mates(d.GetMates()), value(v) {}
  void Restore(AssemblyDocument& d) const {
    auto& o = d.GetOccurrences();
    auto& m = d.GetMates();
    for (size_t k = 0; k < o.size() && k < occurrences.size(); k++)
      o[k] = occurrences[k];
    for (size_t k = 0; k < m.size() && k < mates.size(); k++)
      m[k] = mates[k];
  }
};

// A body of one part at one pose: the key it moves with and the body (two
// occurrences of one part share their Body).
using BodyId = std::pair<Key, const Body*>;
using PairId = std::pair<BodyId, BodyId>;

PairId MakePair(const Placed& a, const Placed& b) {
  BodyId x{a.key, a.body}, y{b.key, b.body};
  return x < y ? PairId{x, y} : PairId{y, x};
}

bool SameMatrix(const glm::dmat4& a, const glm::dmat4& b, double tol) {
  for (int c = 0; c < 4; c++)
    for (int r = 0; r < 4; r++)
      if (std::abs(a[c][r] - b[c][r]) > tol)
        return false;
  return true;
}

// The box corners of a body in its own coordinates.
std::array<glm::dvec3, 8> Corners(const glm::dvec3& lo, const glm::dvec3& hi) {
  std::array<glm::dvec3, 8> c;
  for (int k = 0; k < 8; k++)
    c[k] = {k & 1 ? hi.x : lo.x, k & 2 ? hi.y : lo.y, k & 4 ? hi.z : lo.z};
  return c;
}

struct LocalBox {
  glm::dvec3 lo{0.0}, hi{0.0};
  bool ok = false;
};

class Search {
public:
  Search(const AssemblyDocument& asmDocIn, const assembly::PartResolver& parts,
         const assembly::AssemblyResolver& assemblies, const RangeAsk& ask,
         const std::function<bool()>& cancelled,
         const std::function<void(double)>& progress, MeshCache& meshes,
         RangeResult& out)
      : m_asm(asmDocIn), m_parts(parts), m_assemblies(assemblies), m_ask(ask),
        m_cancelled(cancelled), m_progress(progress), m_meshes(meshes),
        m_out(out) {}

  void Run() {
    // The copy: the driver's own range is what is being found, so it does
    // not hold the drive.
    if (Mate* m = m_asm.FindMateById(m_ask.mate)) {
      if (m_ask.dof == MateDof::Rotation)
        m->rotationRange.reset();
      else
        m->offsetRange.reset();
    }
    m_ex = m_assemblies ? assembly::ExpandFlexible(m_asm, m_parts, m_assemblies)
                        : assembly::FlexibleExpansion{m_asm};
    for (const assembly::FlexibleUnit& u : m_ex.units)
      if (u.error.empty())
        m_flexible.insert(u.root);
    m_driver = m_ex.doc.FindMateById(m_ask.mate);
    if (m_driver == nullptr) {
      m_out.error = "mate " + std::to_string(m_ask.mate) + " is gone";
      return;
    }
    m_out.turns = m_ask.dof == MateDof::Rotation;
    const double v0 = assembly::MateDofValue(*m_driver, m_ask.dof);
    m_out.start = v0;
    std::string why;
    if (!SolveAt(v0, &why)) {
      m_out.error = "the assembly does not solve where the mate stands: " + why;
      return;
    }
    if (!Place(m_start)) {
      m_out.error = "the assembly does not flatten where the mate stands";
      return;
    }
    const Pose base(m_ex.doc, v0);
    for (const Placed& p : m_start)
      m_startWorld.emplace(p.key, p.world);
    glm::dvec3 lo(1e300), hi(-1e300);
    for (const Placed& p : m_start) {
      lo = glm::min(lo, p.lo);
      hi = glm::max(hi, p.hi);
    }
    const double diag = m_start.empty() ? 0.0 : glm::length(hi - lo);
    if (!(diag > 0.0)) {
      m_out.error = "the assembly places no matter: there is nothing to "
                    "collide";
      return;
    }

    // Which parts move, and how fast: a probe a hair each way. The bound
    // for a slide is the box of everything: past it a part moving that far
    // has left everything else behind.
    const double boundGuess = m_out.turns ? kTurn : diag;
    const double probe = 1e-4 * boundGuess;
    double rate = 0.0;
    std::set<Key> moving;
    bool probed = false;
    std::string probeWhy;
    for (const double sgn : {1.0, -1.0}) {
      base.Restore(m_ex.doc);
      std::vector<Placed> at;
      if (!SolveAt(v0 + sgn * probe, &probeWhy) || !Place(at))
        continue;
      probed = true;
      std::map<Key, glm::dmat4> w;
      for (const Placed& p : at)
        w.emplace(p.key, p.world);
      for (const Placed& p : m_start) {
        const auto it = w.find(p.key);
        if (it == w.end() || SameMatrix(it->second, p.world, 1e-12 * diag))
          continue;
        moving.insert(p.key);
        const LocalBox& b = Box(p.body);
        if (!b.ok)
          continue;
        for (const glm::dvec3& c : Corners(b.lo, b.hi)) {
          const glm::dvec3 now = glm::dvec3(it->second * glm::dvec4(c, 1.0));
          const glm::dvec3 was = glm::dvec3(p.world * glm::dvec4(c, 1.0));
          rate = std::max(rate, glm::length(now - was) / probe);
        }
      }
      break;
    }
    base.Restore(m_ex.doc);
    if (!probed) {
      // Locked where it stands, both ways.
      for (RangeEnd* e : {&m_out.up, &m_out.down}) {
        e->state = probeWhy.find("limit") != std::string::npos
                       ? RangeEnd::State::Limit
                       : RangeEnd::State::Locked;
        e->value = v0;
        e->why = probeWhy;
      }
      return;
    }
    if (moving.empty() || !(rate > 0.0)) {
      m_out.error = "driving " + MateLabel(*m_asm.FindMateById(m_ask.mate)) +
                    " moves nothing (a configuration that holds it, or "
                    "nothing placed on its moving side)";
      return;
    }
    for (const Placed& p : m_start)
      if (moving.count(p.key) &&
          std::find(m_out.moving.begin(), m_out.moving.end(), p.name) ==
              m_out.moving.end())
        m_out.moving.push_back(p.name);

    // The step: the fastest point moves at most half the thinnest body that
    // moves or that the moving ones can reach, so nothing passes through
    // anything between two steps.
    m_out.rateMm = rate;
    m_out.bound = m_out.turns ? kTurn : diag / rate;
    glm::dvec3 rlo(1e300), rhi(-1e300);
    for (const Placed& p : m_start)
      if (moving.count(p.key)) {
        rlo = glm::min(rlo, p.lo);
        rhi = glm::max(rhi, p.hi);
      }
    const double reach =
        m_out.turns ? std::min(2.0 * rate, diag) : m_out.bound * rate;
    rlo -= glm::dvec3(reach);
    rhi += glm::dvec3(reach);
    double thin = 1e300;
    for (const Placed& p : m_start) {
      const bool inReach =
          moving.count(p.key) ||
          !(p.lo.x > rhi.x || p.hi.x < rlo.x || p.lo.y > rhi.y ||
            p.hi.y < rlo.y || p.lo.z > rhi.z || p.hi.z < rlo.z);
      const LocalBox& b = Box(p.body);
      if (!inReach || !b.ok)
        continue;
      const glm::dvec3 e = b.hi - b.lo;
      const double least = std::min({e.x, e.y, e.z});
      if (least > 0.0)
        thin = std::min(thin, least);
    }
    if (thin > 1e299)
      thin = diag;
    m_out.thinMm = thin;
    m_out.stepStated = m_ask.step > 0.0;
    m_out.step = m_out.stepStated
                     ? m_ask.step
                     : std::max(0.5 * thin / rate, m_out.bound / kMaxSteps);
    m_out.resolution = std::min(1e-3 * thin / rate, 0.25 * m_out.step);

    for (int dir = 0; dir < 2 && !m_out.cancelled; dir++) {
      base.Restore(m_ex.doc);
      m_dirShare = dir;
      Walk(dir == 0 ? 1.0 : -1.0, base, dir == 0 ? m_out.up : m_out.down);
    }
  }

private:
  const LocalBox& Box(const Body* b) {
    const auto it = m_boxes.find(b);
    if (it != m_boxes.end())
      return it->second;
    LocalBox box;
    std::vector<Body> one(1);
    one[0].shape = b->shape;
    box.ok = Measure::WorldBounds(one, glm::dmat4(1.0), box.lo, box.hi);
    return m_boxes.emplace(b, box).first->second;
  }

  bool SolveAt(double v, std::string* why) {
    assembly::SetMateDof(*m_driver, m_ask.dof, v);
    assembly::PropagateRelations(m_ex.doc, m_driver->id, m_parts);
    const assembly::SolveReport rep =
        assembly::Solve(m_ex.doc, m_parts, m_assemblies,
                        {m_driver->id, m_ask.dof}, /*diagnose=*/false);
    m_out.solves++;
    if (!rep.limits.empty()) {
      const assembly::SolveReport::Limit& l = rep.limits.front();
      if (why)
        *why = "'" + l.name + "' reaches its " +
               assembly::RangedValueName(l.value) + " limit " +
               assembly::FormatRangedValue(l.value, l.bound);
      return false;
    }
    if (rep.erroredMates == 0 && rep.loopsClosed)
      return true;
    if (why) {
      std::string names;
      int n = 0;
      for (const Mate& m : m_ex.doc.GetMates()) {
        if (m.error.empty())
          continue;
        if (n++ < 3) {
          const auto it = m_ex.mateOf.find(m.id);
          const std::string label =
              m.name.empty() ? "mate " + std::to_string(it == m_ex.mateOf.end()
                                                            ? m.id
                                                            : it->second.second)
                             : "'" + m.name + "'";
          names += (names.empty() ? "" : "; ") + label + ": " + m.error;
        }
      }
      *why = (!rep.loopsClosed ? "the loop does not close (it misses by " +
                                     std::to_string(rep.residualMm) + " mm)"
                               : std::string("the solve fails")) +
             (names.empty() ? std::string() : " -- " + names);
    }
    return false;
  }

  // The bodies where the last solve put them.
  bool Place(std::vector<Placed>& placed) {
    const bool collapse = !m_ex.units.empty();
    if (collapse)
      assembly::CollapseFlexible(m_ex, m_asm, nullptr);
    const AssemblyDocument& solved = collapse ? m_asm : m_ex.doc;
    auto flat = assembly::Flatten(solved, m_parts, m_assemblies);
    if (!flat)
      return false;
    placed = pairs::PlaceBodies(solved, *flat, m_flexible);
    return true;
  }

  bool Moved(const Key& a, const Key& b, const std::map<Key, glm::dmat4>& w) {
    const auto a0 = m_startWorld.find(a), b0 = m_startWorld.find(b);
    const auto a1 = w.find(a), b1 = w.find(b);
    if (a0 == m_startWorld.end() || b0 == m_startWorld.end() || a1 == w.end() ||
        b1 == w.end())
      return true;
    return !SameMatrix(glm::inverse(a0->second) * b0->second,
                       glm::inverse(a1->second) * b1->second, 1e-9);
  }

  // A body where the mate stood (one key and one body); null when it was
  // not placed there. Whether a pair already overlapped there is asked once,
  // exactly, the first time the meshes put the pair up (m_preclash).
  const Placed* StartOf(const BodyId& id) const {
    for (const Placed& p : m_start)
      if (p.key == id.first && p.body == id.second)
        return &p;
    return nullptr;
  }

  static RangePair PairOf(const Placed& a, const Placed& b) {
    RangePair r;
    r.a = a.key.first;
    r.aInner = a.key.second;
    r.b = b.key.first;
    r.bInner = b.key.second;
    r.aName = a.name;
    r.bName = b.name;
    return r;
  }

  struct Clash {
    PairId id;
    RangePair pair;
  };

  // The pairs the motion moved that clash exactly at `placed`: box, then
  // mesh, then the boolean. `forced` pairs skip the mesh (near the first
  // touch a mesh can miss an overlap shallower than its deflection).
  std::vector<Clash> Check(const std::vector<Placed>& placed,
                           const std::set<PairId>& forced) {
    std::map<Key, glm::dmat4> w;
    for (const Placed& p : placed)
      w.emplace(p.key, p.world);
    // The candidates: pairs the motion moved whose boxes meet.
    struct Cand {
      size_t a, b;
      PairId id;
      bool forced = false, mesh = false, preclash = false;
      pairs::Hit start, now;
    };
    std::vector<Cand> cands;
    std::map<std::pair<Key, Key>, bool> moved;
    for (size_t i = 0; i < placed.size(); i++)
      for (size_t j = i + 1; j < placed.size(); j++) {
        const Placed& a = placed[i];
        const Placed& b = placed[j];
        if (a.key == b.key || !pairs::BoxesOverlap(a, b))
          continue;
        const auto kk =
            a.key < b.key ? std::pair{a.key, b.key} : std::pair{b.key, a.key};
        auto mv = moved.find(kk);
        if (mv == moved.end())
          mv = moved.emplace(kk, Moved(a.key, b.key, w)).first;
        if (!mv->second)
          continue; // rigid to each other: the motion cannot change it
        const PairId id = MakePair(a, b);
        if (const auto it = m_preclash.find(id);
            it != m_preclash.end() && it->second)
          continue; // clashing where the mate stands: left out
        Cand c{i, j, id};
        c.forced = forced.count(id) != 0;
        cands.push_back(std::move(c));
      }
    m_out.pairsScreened += cands.size();
    // A seat already known answers its pair before the meshes, which pierce
    // at a seat and are the dearest there: clear, as the boolean would say
    // (docs/assemblies/README.md#a-seat-is-asked-once).
    std::vector<char> seated(cands.size(), 0);
    for (size_t k = 0; k < cands.size(); k++) {
      const Cand& c = cands[k];
      if (!m_clear.count(c.id) && !m_sockets.count(c.id))
        continue;
      const glm::dmat4 rel = RelOf(placed[c.a], placed[c.b], c.id);
      if (Kept(c.id, rel) || InSocket(c.id, rel, /*ask=*/false)) {
        seated[k] = 1;
        m_out.exactReused++;
      }
    }
    // The meshes, every one built here first: the cache is one map, and
    // building one writes to its shape.
    for (size_t k = 0; k < cands.size(); k++)
      if (!cands[k].forced && !seated[k]) {
        (void)pairs::MeshFor(m_meshes, *placed[cands[k].a].body, 0.0);
        (void)pairs::MeshFor(m_meshes, *placed[cands[k].b].body, 0.0);
      }
    parallel::For(cands.size(), [&](size_t k) {
      Cand& c = cands[k];
      c.mesh = !seated[k] &&
               (c.forced ||
                pairs::MeshHit(placed[c.a], placed[c.b], m_meshes, 0.0).hit);
    });
    std::vector<size_t> exact;
    for (size_t k = 0; k < cands.size(); k++) {
      m_out.meshChecks += cands[k].forced || seated[k] ? 0 : 1;
      if (cands[k].mesh)
        exact.push_back(k);
    }
    // The booleans on the kernel's workers: where the pair stood at the
    // start when that is not known yet, and where it stands now.
    std::vector<const Placed*> startA(exact.size(), nullptr),
        startB(exact.size(), nullptr);
    // B's pose in A's frame (A the pair's first body), and whether a pose
    // kept clear answers it, or one body is a ball turning in the other's
    // socket -- asked here the first time, from then on before the meshes.
    std::vector<glm::dmat4> rel(exact.size());
    std::vector<char> reused(exact.size(), 0);
    for (size_t e = 0; e < exact.size(); e++) {
      Cand& c = cands[exact[e]];
      rel[e] = RelOf(placed[c.a], placed[c.b], c.id);
      if (!m_preclash.count(c.id)) {
        startA[e] = StartOf(c.id.first);
        startB[e] = StartOf(c.id.second);
        if (startA[e] && startB[e])
          continue; // its start is asked first
      }
      if (Kept(c.id, rel[e]) || InSocket(c.id, rel[e])) {
        reused[e] = 1;
        c.now.known = true;
      }
    }
    parallel::For(
        exact.size(),
        [&](size_t e) {
          Cand& c = cands[exact[e]];
          if (startA[e] && startB[e] &&
              pairs::BoxesOverlap(*startA[e], *startB[e])) {
            c.start = pairs::ExactHit(*startA[e], *startB[e], nullptr);
            c.preclash = c.start.hit;
          }
          if (!c.preclash && !reused[e])
            c.now = pairs::ExactHit(placed[c.a], placed[c.b], nullptr);
        },
        cad::BooleanWorkers(parallel::Workers()));
    std::vector<Clash> out;
    for (size_t e = 0; e < exact.size(); e++) {
      Cand& c = cands[exact[e]];
      if (startA[e] && startB[e]) {
        const bool asked = pairs::BoxesOverlap(*startA[e], *startB[e]);
        m_out.exactChecks += asked;
        m_preclash.emplace(c.id, c.preclash);
        if (c.preclash) {
          RangePair r = PairOf(*startA[e], *startB[e]);
          r.volume = c.start.volume;
          r.centroid = c.start.centroid;
          m_out.excluded.push_back(std::move(r));
          continue;
        }
        if (asked && c.start.known)
          Keep(c.id, glm::inverse(startA[e]->world) * startB[e]->world);
      }
      if (reused[e]) {
        m_out.exactReused++;
        continue;
      }
      m_out.exactChecks++;
      if (c.now.known && !c.now.hit)
        Keep(c.id, rel[e]);
      if (!c.now.hit)
        continue;
      Clash cl{c.id, PairOf(placed[c.a], placed[c.b])};
      cl.pair.volume = c.now.volume;
      cl.pair.centroid = c.now.centroid;
      out.push_back(std::move(cl));
    }
    std::sort(out.begin(), out.end(), [](const Clash& x, const Clash& y) {
      return x.pair.volume > y.pair.volume;
    });
    return out;
  }

  const Revolution& RevolutionFor(const Body* b) {
    const auto it = m_revolutions.find(b);
    if (it != m_revolutions.end())
      return it->second;
    return m_revolutions.emplace(b, seats::RevolutionOf(*b)).first->second;
  }
  const Ball& BallFor(const Body* b) {
    const auto it = m_balls.find(b);
    if (it != m_balls.end())
      return it->second;
    return m_balls.emplace(b, seats::BallOf(*b)).first->second;
  }

  // Whether one body of the pair is a ball turning in a socket of the
  // other's (docs/assemblies/README.md#a-seat-is-asked-once), asked the
  // first time the pair needs an exact check, at that pose (`rel`: B in
  // A's frame); then whether this pose keeps the ball's centre on the
  // socket's, where no turn of it can clash.
  struct Socket {
    int ball = -1; // the pair's body that is the ball: 0 A, 1 B; -1 none
    glm::dvec3 centre{0.0}; // the ball's, in its own frame
    glm::dvec3 at{0.0};     // the socket's, in the other's frame
  };
  // B's pose in A's frame, A the pair's first body.
  static glm::dmat4 RelOf(const Placed& x, const Placed& y, const PairId& id) {
    const bool inOrder = BodyId{x.key, x.body} == id.first;
    const Placed& a = inOrder ? x : y;
    const Placed& b = inOrder ? y : x;
    return glm::inverse(a.world) * b.world;
  }

  // `ask` false: only a socket found already answers.
  bool InSocket(const PairId& id, const glm::dmat4& rel, bool ask = true) {
    auto it = m_sockets.find(id);
    if (it == m_sockets.end()) {
      if (!ask)
        return false;
      Socket s;
      const Body* a = id.first.second;
      const Body* b = id.second.second;
      if (const Ball& bb = BallFor(b); bb.ok) {
        const glm::dvec3 at(rel * glm::dvec4(bb.c, 1.0));
        if (seats::SocketClear(*a, at, bb.r))
          s = {1, bb.c, at};
      }
      if (const Ball& ba = BallFor(a); s.ball < 0 && ba.ok) {
        const glm::dvec3 at(glm::inverse(rel) * glm::dvec4(ba.c, 1.0));
        if (seats::SocketClear(*b, at, ba.r))
          s = {0, ba.c, at};
      }
      it = m_sockets.emplace(id, s).first;
    }
    const Socket& s = it->second;
    if (s.ball < 0)
      return false;
    const glm::dmat4 into = s.ball == 1 ? rel : glm::inverse(rel);
    return glm::length(glm::dvec3(into * glm::dvec4(s.centre, 1.0)) - s.at) <=
           seats::kCentreTolerance;
  }

  // A pose of the pair, B in A's frame, the exact check found clear at.
  bool Kept(const PairId& id, const glm::dmat4& rel) {
    const auto it = m_clear.find(id);
    if (it == m_clear.end())
      return false;
    const Revolution& a = RevolutionFor(id.first.second);
    const Revolution& b = RevolutionFor(id.second.second);
    for (const glm::dmat4& k : it->second)
      if (seats::SameUpToTurns(k, rel, a, b))
        return true;
    return false;
  }
  void Keep(const PairId& id, const glm::dmat4& rel) {
    if (!Kept(id, rel))
      m_clear[id].push_back(rel);
  }

  static std::set<PairId> Ids(const std::vector<Clash>& cs) {
    std::set<PairId> s;
    for (const Clash& c : cs)
      s.insert(c.id);
    return s;
  }

  // From `lo` (solves) toward `hiValue` (does not): the last value that
  // solves, to the resolution, and what the solve said past it.
  void LockedEnd(Pose lo, double hiValue, std::string why, RangeEnd& end) {
    double hi = hiValue;
    while (std::abs(hi - lo.value) > m_out.resolution && !Cancelled()) {
      const double mid = 0.5 * (lo.value + hi);
      lo.Restore(m_ex.doc);
      std::string w;
      if (SolveAt(mid, &w))
        lo = Pose(m_ex.doc, mid);
      else {
        hi = mid;
        why = w;
      }
    }
    end.state = why.find(" limit ") != std::string::npos
                    ? RangeEnd::State::Limit
                    : RangeEnd::State::Locked;
    end.value = lo.value;
    end.why = why;
  }

  bool Cancelled() {
    if (m_cancelled && m_cancelled())
      m_out.cancelled = true;
    return m_out.cancelled;
  }

  void Walk(double sgn, const Pose& base, RangeEnd& end) {
    const double v0 = base.value;
    std::deque<Pose> behind{base}; // clear poses, the latest last
    for (size_t k = 1;; k++) {
      if (Cancelled())
        return;
      const double travel = std::min(double(k) * m_out.step, m_out.bound);
      const double v = v0 + sgn * travel;
      end.steps = k;
      if (m_progress)
        m_progress(0.5 * m_dirShare + 0.5 * travel / m_out.bound);
      std::string why;
      std::vector<Placed> at;
      if (!SolveAt(v, &why)) {
        LockedEnd(behind.back(), v, why, end);
        return;
      }
      if (!Place(at)) {
        LockedEnd(behind.back(), v, "the assembly does not flatten", end);
        return;
      }
      std::vector<Clash> hits = Check(at, {});
      if (hits.empty()) {
        behind.emplace_back(m_ex.doc, v);
        if (behind.size() > kKeep)
          behind.pop_front();
        if (travel >= m_out.bound) {
          end.state = RangeEnd::State::Free;
          end.value = v;
          return;
        }
        continue;
      }
      // The clash lies after the latest pose that is clear of it. The mesh
      // said clear there, which a shallow overlap can pass: ask exactly,
      // stepping back while it clashes.
      double hiValue = v;
      while (behind.size() > 1) {
        behind.back().Restore(m_ex.doc);
        std::vector<Placed> back;
        if (!Place(back))
          break;
        std::vector<Clash> there = Check(back, Ids(hits));
        if (there.empty())
          break;
        hits = std::move(there);
        hiValue = behind.back().value;
        behind.pop_back();
      }
      Bisect(behind.back(), hiValue, std::move(hits), end);
      return;
    }
  }

  void Bisect(Pose lo, double hi, std::vector<Clash> hits, RangeEnd& end) {
    while (std::abs(hi - lo.value) > m_out.resolution && !Cancelled()) {
      const double mid = 0.5 * (lo.value + hi);
      lo.Restore(m_ex.doc);
      std::string why;
      std::vector<Placed> at;
      if (!SolveAt(mid, &why) || !Place(at)) {
        // The solve fails before the parts meet.
        LockedEnd(lo, mid, why, end);
        return;
      }
      std::vector<Clash> there = Check(at, Ids(hits));
      if (there.empty())
        lo = Pose(m_ex.doc, mid);
      else {
        hi = mid;
        hits = std::move(there);
      }
    }
    end.state = RangeEnd::State::Collides;
    end.value = lo.value;
    end.clashAt = hi;
    end.pair = hits.front().pair;
  }

  AssemblyDocument m_asm; // the copy
  const assembly::PartResolver& m_parts;
  const assembly::AssemblyResolver& m_assemblies;
  const RangeAsk& m_ask;
  const std::function<bool()>& m_cancelled;
  const std::function<void(double)>& m_progress;
  MeshCache& m_meshes;
  RangeResult& m_out;

  assembly::FlexibleExpansion m_ex;
  std::set<uint64_t> m_flexible;
  Mate* m_driver = nullptr;
  std::vector<Placed> m_start;
  std::map<Key, glm::dmat4> m_startWorld;
  std::map<const Body*, LocalBox> m_boxes;
  std::map<PairId, bool> m_preclash;
  std::map<const Body*, Revolution> m_revolutions;
  std::map<const Body*, Ball> m_balls;
  std::map<PairId, Socket> m_sockets;
  std::map<PairId, std::vector<glm::dmat4>> m_clear; // Kept, Keep
  int m_dirShare = 0;
};

} // namespace

std::string WhyNotRange(const AssemblyDocument& asmDoc, uint64_t mateId,
                        std::optional<MateDof> dof,
                        const assembly::AssemblyResolver& assemblies,
                        MateDof* resolved) {
  const Mate* m = asmDoc.FindMateById(mateId);
  if (m == nullptr) {
    std::string have;
    for (const Mate& o : asmDoc.GetMates())
      have += (have.empty() ? "" : ", ") + std::to_string(o.id) +
              (o.name.empty() ? std::string() : " (" + o.name + ")");
    return "no mate " + std::to_string(mateId) +
           "; mates: " + (have.empty() ? std::string("none") : have);
  }
  const char* kinds = "a range is found for one value that turns or slides: "
                      "a revolute's rotation, a slider's offset, or a "
                      "cylindrical's rotation or offset (named by `dof`)";
  if (m->type != MateType::Revolute && m->type != MateType::Slider &&
      m->type != MateType::Cylindrical)
    return MateLabel(*m) + " is a " + TypeWord(m->type) + " mate; " + kinds +
           (m->type == MateType::Ball
                ? "; a ball turns about every axis, and its cone is set by "
                  "hand"
                : std::string());
  if (!dof) {
    if (m->type == MateType::Cylindrical)
      return MateLabel(*m) +
             " is cylindrical: it turns and slides, so name which "
             "(`dof`: rotation | offset)";
    dof = m->type == MateType::Slider ? MateDof::Offset : MateDof::Rotation;
  }
  if (!assembly::MateHasDof(m->type, *dof))
    return MateLabel(*m) + " is a " + TypeWord(m->type) + " mate and has no " +
           (*dof == MateDof::Rotation ? "rotation" : "offset") + "; " + kinds;
  // Whatever keeps a motion study from driving it, it keeps the search from
  // driving it too.
  MotionStudy s;
  s.driverMate = mateId;
  s.driverDof = *dof;
  s.from = s.to = assembly::MateDofValue(*m, *dof);
  s.samples = 2;
  s.checkClash = false;
  if (std::string why = WhyNot(asmDoc, s, assemblies); !why.empty())
    return why;
  if (resolved)
    *resolved = *dof;
  return {};
}

RangeResult
FindRange(const AssemblyDocument& asmDoc, const assembly::PartResolver& parts,
          const assembly::AssemblyResolver& assemblies, const RangeAsk& ask,
          const std::function<bool()>& cancelled,
          const std::function<void(double)>& progress, MeshCache* meshes) {
  const auto t0 = std::chrono::steady_clock::now();
  RangeResult out;
  out.error = WhyNotRange(asmDoc, ask.mate, ask.dof, assemblies);
  if (out.error.empty()) {
    MeshCache own;
    Search s(asmDoc, parts, assemblies, ask, cancelled, progress,
             meshes ? *meshes : own, out);
    s.Run();
  }
  out.seconds =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - t0)
          .count();
  return out;
}

std::string RangeEndText(const RangeResult& r, const RangeEnd& e) {
  const auto fmt = [&](double v) {
    char buf[64];
    if (r.turns)
      std::snprintf(buf, sizeof buf, "%.2f°", angles::ToDegrees(v));
    else
      std::snprintf(buf, sizeof buf, "%.3f mm", v);
    return std::string(buf);
  };
  switch (e.state) {
  case RangeEnd::State::Free:
    return r.turns ? "free: nothing collides over a full turn"
                   : "free: nothing collides over " +
                         fmt(std::abs(e.value - r.start)) + " of travel";
  case RangeEnd::State::Collides:
    return fmt(e.value) + ": " + e.pair.aName + " hits " + e.pair.bName;
  case RangeEnd::State::Locked:
    return fmt(e.value) + ": locked -- " + e.why;
  case RangeEnd::State::Limit:
    return fmt(e.value) + ": held -- " + e.why;
  }
  return {};
}

} // namespace motion
