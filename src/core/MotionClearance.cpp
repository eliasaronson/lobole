// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/MotionClearance.h"

#include "core/Document.h"
#include "core/Measure.h"
#include "core/MeshCollide.h"
#include "core/MeshMeasure.h"
#include "core/Parallel.h"
#include "core/RouteMotion.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <mutex>
#include <set>

namespace motion {

namespace {

constexpr double kInf = std::numeric_limits<double>::infinity();

LeafKey KeyOf(const assembly::FlatInstance& inst) {
  LeafKey k{inst.rootOccurrenceId};
  k.insert(k.end(), inst.innerIds.begin(), inst.innerIds.end());
  return k;
}

std::string ChainText(const std::vector<uint64_t>& chain) {
  std::string s;
  for (uint64_t id : chain)
    s += (s.empty() ? "" : "/") + std::to_string(id);
  return s;
}

// Whether two rigid placements are the same, to well under what any gap
// reads: a pair whose relative placement never moves cannot be made to
// come nearer by the motion.
bool Same(const glm::dmat4& a, const glm::dmat4& b) {
  for (int c = 0; c < 4; c++)
    for (int r = 0; r < 3; r++)
      if (std::abs(a[c][r] - b[c][r]) > (c == 3 ? 1e-6 : 1e-9))
        return false;
  return true;
}

void BoxOf(const glm::dvec3& lo, const glm::dvec3& hi, const glm::dmat4& m,
           glm::dvec3& outLo, glm::dvec3& outHi) {
  outLo = glm::dvec3(kInf);
  outHi = glm::dvec3(-kInf);
  for (int k = 0; k < 8; k++) {
    const glm::dvec3 c((k & 1) ? hi.x : lo.x, (k & 2) ? hi.y : lo.y,
                       (k & 4) ? hi.z : lo.z);
    const glm::dvec3 w(m * glm::dvec4(c, 1.0));
    outLo = glm::min(outLo, w);
    outHi = glm::max(outHi, w);
  }
}

// The box of placed bodies, a mesh body's as well as a B-Rep's.
bool BoundsOf(const std::vector<Body>& bodies, glm::dvec3& lo, glm::dvec3& hi) {
  lo = glm::dvec3(kInf);
  hi = glm::dvec3(-kInf);
  bool any = false;
  for (const Body& b : bodies) {
    glm::dvec3 bl, bh;
    if (!BodyBounds(b, bl, bh))
      continue;
    lo = glm::min(lo, bl);
    hi = glm::max(hi, bh);
    any = true;
  }
  return any;
}

double BoxDistance(const glm::dvec3& aLo, const glm::dvec3& aHi,
                   const glm::dvec3& bLo, const glm::dvec3& bHi) {
  const glm::dvec3 d =
      glm::max(glm::dvec3(0.0), glm::max(aLo - bHi, bLo - aHi));
  return glm::length(d);
}

// The meshes' gap between two placed body sets, each tessellation's
// deflection subtracted: what a clearance in mesh mode reads. nullopt when
// no pair has triangles; infinity when nothing is nearer than `below`.
std::optional<double> MeshGap(const std::vector<Body>& A, const glm::dmat4& xa,
                              const std::vector<Body>& B, const glm::dmat4& xb,
                              double below, double* tolerance) {
  double best = kInf;
  bool known = false;
  for (const Body& ba : A)
    for (const Body& bb : B) {
      if (ba.IsMesh() || bb.IsMesh()) {
        // A mesh body's triangles, MeshBvh's distance
        // (docs/inspect/README.md#mesh-bodies).
        const collide::Gap g = collide::MeshBodyDistance(
            {&ba.shape, ba.mesh}, xa, {&bb.shape, bb.mesh}, xb);
        if (!g.known)
          continue;
        known = true;
        if (tolerance)
          *tolerance = std::max(*tolerance, g.tolerance);
        best = std::min(best, g.distance - g.tolerance);
        continue;
      }
      if (ba.shape.GetShape().IsNull() || bb.shape.GetShape().IsNull())
        continue;
      const collide::Gap t = collide::Distance(ba.shape, xa, bb.shape, xb, 0.0);
      if (!t.known)
        continue;
      known = true;
      if (tolerance)
        *tolerance = std::max(*tolerance, t.tolerance);
      const double limit = std::min(best, below) + t.tolerance;
      const collide::Gap g =
          collide::Distance(ba.shape, xa, bb.shape, xb, limit);
      if (g.distance - g.tolerance < best)
        best = g.distance - g.tolerance;
    }
  if (!known)
    return std::nullopt;
  return best;
}

bool AnyMesh(const std::vector<Body>& bodies) {
  return std::any_of(bodies.begin(), bodies.end(),
                     [](const Body& b) { return b.IsMesh(); });
}

// Where meshes meet: the exact overlap and gap, the kernel's for two
// B-Reps, the triangles' intersected (manifold) when a mesh body is in it.
std::optional<Measure::SetContact> ContactAt(const std::vector<Body>& A,
                                             const glm::dmat4& xa,
                                             const std::vector<Body>& B,
                                             const glm::dmat4& xb) {
  if (!AnyMesh(A) && !AnyMesh(B))
    return Measure::ContactBetween(A, xa, B, xb, true);
  const auto placed = [](const std::vector<Body>& side, const glm::dmat4& xf) {
    std::vector<Body> out;
    out.reserve(side.size());
    for (const Body& b : side)
      out.push_back(PlacedBody(b, xf));
    return out;
  };
  std::string why;
  const auto ov = meshmeasure::Interference(placed(A, xa), placed(B, xb), why);
  if (!ov)
    return std::nullopt;
  Measure::SetContact c;
  c.volume = ov->volume;
  c.distance = ov->distance;
  c.distanceKnown = true;
  return c;
}

} // namespace

bool Under(const LeafKey& leaf, const std::vector<uint64_t>& chain) {
  return !chain.empty() && leaf.size() >= chain.size() &&
         std::equal(chain.begin(), chain.end(), leaf.begin());
}

std::expected<std::map<LeafKey, glm::dmat4>, std::string>
LeafPosesAt(const AssemblyDocument& asmDoc, const assembly::PartResolver& parts,
            const assembly::AssemblyResolver& assemblies, const Sample* s) {
  std::optional<AssemblyDocument> posed;
  if (s != nullptr)
    posed.emplace(route::PosedAt(asmDoc, *s));
  const auto flat =
      assembly::Flatten(posed ? *posed : asmDoc, parts, assemblies);
  if (!flat)
    return std::unexpected(flat.error());
  std::map<LeafKey, glm::dmat4> out;
  for (const assembly::FlatInstance& inst : *flat)
    out[KeyOf(inst)] = inst.world;
  return out;
}

std::expected<Moves, std::string>
MovesOver(const AssemblyDocument& asmDoc, const assembly::PartResolver& parts,
          const assembly::AssemblyResolver& assemblies,
          const std::vector<StudyRun>& runs, const std::vector<LeafKey>& want) {
  const auto now = LeafPosesAt(asmDoc, parts, assemblies, nullptr);
  if (!now)
    return std::unexpected(now.error());
  for (const StudyRun& r : runs) {
    size_t unsolved = 0;
    for (const Sample& s : r.result->samples)
      unsolved += s.solved ? 0 : 1;
    if (unsolved > 0)
      return std::unexpected(std::to_string(unsolved) + " of " +
                             std::to_string(r.result->samples.size()) +
                             " samples of motion study " +
                             std::to_string(r.study) +
                             " did not solve, so the answer there is unknown");
    if (r.result->samples.empty())
      return std::unexpected("motion study " + std::to_string(r.study) +
                             " has no samples");
  }
  // A leaf under a placement that is not flexible moves with it: its move
  // is the placement's, read off the sample's worlds. Only a flexible
  // placement's parts need the assembly posed and walked.
  const auto flexibleRoot = [&](uint64_t root) {
    const Occurrence* o = asmDoc.FindById(root);
    return o != nullptr && o->flexible;
  };
  std::vector<LeafKey> keys = want;
  if (keys.empty())
    for (const auto& [k, w] : *now)
      keys.push_back(k);
  bool anyFlexible = false;
  for (const LeafKey& k : keys)
    anyFlexible = anyFlexible || flexibleRoot(k.front());
  std::map<uint64_t, glm::dmat4> rootNow;
  for (const Occurrence& o : asmDoc.GetOccurrences())
    rootNow[o.id] = o.Rigid();
  Moves out;
  for (const StudyRun& r : runs)
    for (size_t i = 0; i < r.result->samples.size(); i++) {
      const Sample& s = r.result->samples[i];
      std::optional<std::map<LeafKey, glm::dmat4>> at;
      if (anyFlexible) {
        auto got = LeafPosesAt(asmDoc, parts, assemblies, &s);
        if (!got)
          return std::unexpected(got.error());
        at = std::move(*got);
      }
      std::map<uint64_t, glm::dmat4> rootMove;
      for (const auto& [id, w] : s.worlds)
        if (const auto it = rootNow.find(id); it != rootNow.end())
          rootMove[id] = w * glm::inverse(it->second);
      Moves::At m;
      m.study = r.study;
      m.sample = i;
      m.driver = s.value;
      m.turns = r.turns;
      for (const LeafKey& k : keys) {
        if (!flexibleRoot(k.front())) {
          const auto it = rootMove.find(k.front());
          if (it != rootMove.end())
            m.move[k] = it->second;
          continue;
        }
        const auto a = at->find(k);
        const auto n = now->find(k);
        if (a != at->end() && n != now->end())
          m.move[k] = a->second * glm::inverse(n->second);
      }
      out.samples.push_back(std::move(m));
    }
  return out;
}

ChainBodies BodiesUnder(const AssemblyDocument& asmDoc,
                        const assembly::PartResolver& parts,
                        const assembly::AssemblyResolver& assemblies,
                        const std::vector<uint64_t>& chain) {
  ChainBodies out;
  const auto flat = assembly::Flatten(asmDoc, parts, assemblies);
  if (!flat)
    return out;
  for (const assembly::FlatInstance& inst : *flat) {
    if (!inst.visible || inst.part == nullptr)
      continue;
    const LeafKey key = KeyOf(inst);
    if (!Under(key, chain))
      continue;
    for (const Body& b : inst.part->GetBodies()) {
      if (b.reference)
        continue;
      out.bodies.push_back(PlacedBody(b, inst.world));
      out.leaves.push_back(key);
    }
  }
  return out;
}

NearestIn::~NearestIn() {
  if (copies)
    for (const NearestLeaf& l : leaves)
      for (const Body& b : l.bodies)
        collide::Forget(b.shape);
}

std::expected<void, std::string>
PrepareNearest(const AssemblyDocument& asmDoc,
               const assembly::PartResolver& parts,
               const assembly::AssemblyResolver& assemblies,
               const std::vector<StudyRun>& runs, const NearestAsk& ask,
               bool copies, NearestIn& in) {
  const auto flat = assembly::Flatten(asmDoc, parts, assemblies);
  if (!flat)
    return std::unexpected(flat.error());
  in.copies = copies;
  in.withinMm = ask.withinMm;
  in.exact = ask.exact;
  in.limit = ask.limit;
  for (const assembly::FlatInstance& inst : *flat) {
    if (!inst.visible || inst.part == nullptr)
      continue;
    // The leaf's matter, and apart from it its reference envelopes.
    NearestLeaf leaf, envelope;
    leaf.key = envelope.key = KeyOf(inst);
    leaf.name = envelope.name = inst.path;
    envelope.envelope = true;
    for (const Body& b : inst.part->GetBodies()) {
      const bool isEnvelope = assembly::IsReferenceEnvelope(b);
      if ((b.reference && !isEnvelope) ||
          (!b.IsMesh() && b.shape.GetShape().IsNull()))
        continue;
      Body nb = PlacedBody(b, inst.world);
      nb.reference = false;
      if (copies && !nb.IsMesh())
        nb.shape = nb.shape.DetachedUnlocated().LocatedLike(nb.shape);
      (isEnvelope ? envelope : leaf).bodies.push_back(std::move(nb));
    }
    for (NearestLeaf* l : {&leaf, &envelope}) {
      if (l->bodies.empty() || !BoundsOf(l->bodies, l->lo, l->hi))
        continue;
      in.leaves.push_back(std::move(*l));
    }
  }
  // Every chain asked for resolves and places matter, or the call is
  // refused naming it.
  const auto indicesUnder = [&](const std::vector<uint64_t>& chain,
                                const std::string& what)
      -> std::expected<std::vector<size_t>, std::string> {
    std::string why;
    if (assembly::OccurrenceAtChain(asmDoc, chain, assemblies, &why) == nullptr)
      return std::unexpected(what + " " + ChainText(chain) +
                             " does not resolve: " + why);
    // Its matter, or -- when it places none -- its envelopes.
    std::vector<size_t> out;
    for (const bool envelopes : {false, true}) {
      for (size_t i = 0; i < in.leaves.size(); i++)
        if (in.leaves[i].envelope == envelopes &&
            Under(in.leaves[i].key, chain))
          out.push_back(i);
      if (!out.empty())
        break;
    }
    if (out.empty())
      return std::unexpected(what + " " + ChainText(chain) +
                             " places no visible matter (hidden, or a part "
                             "with no bodies)");
    return out;
  };
  std::set<size_t> of, against;
  for (const auto& c : ask.of) {
    const auto got = indicesUnder(c, "of");
    if (!got)
      return std::unexpected(got.error());
    of.insert(got->begin(), got->end());
  }
  for (const auto& c : ask.against) {
    const auto got = indicesUnder(c, "against");
    if (!got)
      return std::unexpected(got.error());
    against.insert(got->begin(), got->end());
  }
  for (const auto& [ca, cb] : ask.except) {
    const auto ia = indicesUnder(ca, "except");
    if (!ia)
      return std::unexpected(ia.error());
    const auto ib = indicesUnder(cb, "except");
    if (!ib)
      return std::unexpected(ib.error());
    for (size_t x : *ia)
      for (size_t y : *ib)
        in.excepted.emplace_back(std::min(x, y), std::max(x, y));
  }
  std::vector<LeafKey> keys;
  for (const NearestLeaf& l : in.leaves)
    keys.push_back(l.key);
  const auto moves = MovesOver(asmDoc, parts, assemblies, runs, keys);
  if (!moves)
    return std::unexpected(moves.error());
  for (const Moves::At& m : moves->samples) {
    NearestIn::At at;
    at.study = m.study;
    at.sample = m.sample;
    at.driver = m.driver;
    at.turns = m.turns;
    at.move.reserve(in.leaves.size());
    for (const NearestLeaf& l : in.leaves) {
      const auto it = m.move.find(l.key);
      at.move.push_back(it != m.move.end() ? it->second : glm::dmat4(1.0));
    }
    in.samples.push_back(std::move(at));
  }
  if (in.samples.empty())
    return std::unexpected("the studies have no samples to measure");
  // By default: what MOVES over the runs, against everything -- every
  // leaf's matter, never an envelope, which is not.
  if (ask.of.empty())
    for (size_t i = 0; i < in.leaves.size(); i++)
      for (const NearestIn::At& at : in.samples)
        if (!in.leaves[i].envelope &&
            !Same(at.move[i], in.samples.front().move[i])) {
          of.insert(i);
          break;
        }
  if (ask.against.empty())
    for (size_t i = 0; i < in.leaves.size(); i++)
      if (!in.leaves[i].envelope)
        against.insert(i);
  // A mesh body's triangles are its geometry: the kernel has no faces of it
  // to measure exactly.
  if (in.exact)
    for (const std::set<size_t>* side : {&of, &against})
      for (size_t i : *side)
        if (const std::string why =
                meshmeasure::ExactRefusal(in.leaves[i].bodies);
            !why.empty())
          return std::unexpected("'" + in.leaves[i].name + "': " + why);
  if (of.empty())
    return std::unexpected(
        "nothing moves over the studies' samples, so nothing comes nearer: "
        "name the parts with `of`");
  in.of.assign(of.begin(), of.end());
  in.against.assign(against.begin(), against.end());
  std::sort(in.excepted.begin(), in.excepted.end());
  return {};
}

NearestOut Nearest(const NearestIn& in, const std::atomic<bool>& cancel,
                   std::atomic<double>& fraction) {
  NearestOut out;
  const size_t nS = in.samples.size();
  // Every leaf's box at every sample.
  std::vector<std::vector<std::pair<glm::dvec3, glm::dvec3>>> box(
      in.leaves.size());
  std::vector<char> used(in.leaves.size(), 0);
  for (size_t i : in.of)
    used[i] = 1;
  for (size_t i : in.against)
    used[i] = 1;
  for (size_t i = 0; i < in.leaves.size(); i++) {
    if (!used[i])
      continue;
    box[i].resize(nS);
    for (size_t s = 0; s < nS; s++)
      BoxOf(in.leaves[i].lo, in.leaves[i].hi, in.samples[s].move[i],
            box[i][s].first, box[i][s].second);
  }
  // The pairs, each once, the rigid ones dropped.
  std::set<std::pair<size_t, size_t>> seen;
  struct Cand {
    size_t a, b;
    std::vector<std::pair<double, size_t>> order; // box distance, sample
  };
  std::vector<Cand> cands;
  for (size_t a : in.of)
    for (size_t b : in.against) {
      if (a == b)
        continue;
      const std::pair<size_t, size_t> key{std::min(a, b), std::max(a, b)};
      if (!seen.insert(key).second)
        continue;
      if (std::binary_search(in.excepted.begin(), in.excepted.end(), key))
        continue;
      bool rigid = true;
      const glm::dmat4 rel0 = glm::inverse(in.samples.front().move[key.first]) *
                              in.samples.front().move[key.second];
      for (size_t s = 1; s < nS && rigid; s++)
        rigid = Same(glm::inverse(in.samples[s].move[key.first]) *
                         in.samples[s].move[key.second],
                     rel0);
      if (rigid) {
        out.pairsRigid++;
        continue;
      }
      out.pairsScreened++;
      Cand c{key.first, key.second, {}};
      for (size_t s = 0; s < nS; s++) {
        const double d = BoxDistance(box[c.a][s].first, box[c.a][s].second,
                                     box[c.b][s].first, box[c.b][s].second);
        if (d <= in.withinMm)
          c.order.emplace_back(d, s);
      }
      if (c.order.empty())
        continue;
      std::stable_sort(c.order.begin(), c.order.end());
      cands.push_back(std::move(c));
    }
  out.pairsMeasured = cands.size();
  fraction.store(0.05);

  // The meshes, pair by pair in parallel: the least gap and where, each
  // sample's distance bounded by the best so far.
  struct Got {
    std::optional<double> gap; // mesh, deflections subtracted
    size_t at = 0;             // index into in.samples
    double tolerance = 0.0;
    std::vector<std::pair<double, size_t>> floors; // exact mode
  };
  std::vector<Got> got(cands.size());
  std::atomic<size_t> done{0};
  parallel::For(
      cands.size(),
      [&](size_t k) {
        if (cancel.load())
          return;
        const Cand& c = cands[k];
        const NearestLeaf& A = in.leaves[c.a];
        const NearestLeaf& B = in.leaves[c.b];
        Got& g = got[k];
        double best = kInf;
        for (const auto& [boxD, s] : c.order) {
          if (!in.exact && boxD >= std::min(best, in.withinMm) &&
              std::isfinite(best))
            break;
          const glm::dmat4& ma = in.samples[s].move[c.a];
          const glm::dmat4& mb = in.samples[s].move[c.b];
          const std::optional<double> d =
              MeshGap(A.bodies, ma, B.bodies, mb,
                      in.exact ? kInf : std::min(best, in.withinMm) + 1e-9,
                      &g.tolerance);
          if (!d)
            continue;
          if (in.exact)
            g.floors.emplace_back(*d, s);
          if (*d < best) {
            best = *d;
            g.at = s;
          }
        }
        if (std::isfinite(best))
          g.gap = best;
        fraction.store(
            0.05 + 0.75 * static_cast<double>(done.fetch_add(1) + 1) /
                       static_cast<double>(std::max<size_t>(1, cands.size())));
      },
      in.maxThreads > 0 ? in.maxThreads : parallel::MachineWorkers());
  if (cancel.load())
    return out;

  // The kernel, serially (a boolean writes into its arguments): where the
  // meshes meet, whether it is a clash and how much; in exact mode, the
  // samples whose mesh floor can still hold the pair's least gap.
  for (size_t k = 0; k < cands.size(); k++) {
    if (cancel.load())
      return out;
    const Cand& c = cands[k];
    Got& g = got[k];
    out.deflectionMm = std::max(out.deflectionMm, g.tolerance);
    const NearestLeaf& A = in.leaves[c.a];
    const NearestLeaf& B = in.leaves[c.b];
    NearestPair p;
    p.a = c.a;
    p.b = c.b;
    bool have = false;
    const auto exactAt = [&](size_t s) -> std::optional<Measure::SetContact> {
      return ContactAt(A.bodies, in.samples[s].move[c.a], B.bodies,
                       in.samples[s].move[c.b]);
    };
    if (in.exact) {
      std::stable_sort(g.floors.begin(), g.floors.end());
      double best = kInf;
      for (const auto& [floor, s] : g.floors) {
        if (floor >= best || floor > in.withinMm)
          break;
        const auto r = exactAt(s);
        if (!r)
          continue;
        if (r->volume > 1e-9) {
          p.clash = true;
          p.volumeMm3 = r->volume;
          p.sample = s;
          have = true;
          break;
        }
        if (r->distanceKnown && r->distance < best) {
          best = r->distance;
          p.gapMm = best;
          p.sample = s;
          have = true;
        }
      }
    } else if (g.gap) {
      p.gapMm = *g.gap;
      p.sample = g.at;
      have = true;
      if (*g.gap <= 0.0) {
        // The meshes meet: the kernel says whether that is a clash, with
        // its volume, or a touch.
        if (const auto r = exactAt(g.at)) {
          if (r->volume > 1e-9) {
            p.clash = true;
            p.volumeMm3 = r->volume;
          } else {
            p.gapMm = r->distanceKnown ? r->distance : 0.0;
          }
        } else {
          p.gapMm = 0.0;
        }
      }
    }
    fraction.store(0.8 + 0.2 * static_cast<double>(k + 1) /
                             static_cast<double>(cands.size()));
    if (!have || (!p.clash && p.gapMm > in.withinMm))
      continue;
    const NearestIn::At& at = in.samples[p.sample];
    p.study = at.study;
    p.driver = at.driver;
    p.turns = at.turns;
    p.sample = at.sample;
    out.pairs.push_back(p);
  }
  out.pairsWithin = out.pairs.size();
  std::stable_sort(out.pairs.begin(), out.pairs.end(),
                   [](const NearestPair& x, const NearestPair& y) {
                     if (x.clash != y.clash)
                       return x.clash;
                     if (x.clash)
                       return x.volumeMm3 > y.volumeMm3;
                     return x.gapMm < y.gapMm;
                   });
  if (out.pairs.size() > in.limit)
    out.pairs.resize(in.limit);
  fraction.store(1.0);
  return out;
}

} // namespace motion
