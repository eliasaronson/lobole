// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/MotionSweep.h"

#include "core/Document.h"
#include "core/MeshOperand.h"
#include "core/Parallel.h"
#include "core/Requirements.h"
#include "core/RouteMotion.h"
#include "core/features/CradleFeature.h"
#include "core/mesh/MeshBlob.h"
#include "core/mesh/MeshBvh.h"

#include <glm/gtc/quaternion.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <map>
#include <thread>

namespace motion {

namespace {

double Now() {
  return std::chrono::duration<double>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

std::string Num(double v) {
  char buf[64];
  std::snprintf(buf, sizeof buf, "%.3g", v);
  return buf;
}

// The relative screw b·a⁻¹: unit axis `u` through `c` (perpendicular to u
// from the origin), turn `theta` (0..pi) and slide `d` along u. A pure
// translation has theta 0 and the whole move in `t`.
struct Screw {
  glm::dvec3 u{0.0, 0.0, 1.0}, c{0.0}, t{0.0};
  double theta = 0.0, d = 0.0;
};

Screw ScrewOf(const glm::dmat4& a, const glm::dmat4& b) {
  const glm::dmat4 r = b * glm::inverse(a);
  Screw s;
  s.t = glm::dvec3(r[3]);
  glm::dquat q = glm::quat_cast(glm::dmat3(r));
  if (q.w < 0.0)
    q = -q;
  const double sinHalf = glm::length(glm::dvec3(q.x, q.y, q.z));
  s.theta = 2.0 * std::atan2(sinHalf, q.w);
  if (s.theta < 1e-12) {
    s.theta = 0.0;
    return s;
  }
  s.u = glm::dvec3(q.x, q.y, q.z) / sinHalf;
  s.d = glm::dot(s.t, s.u);
  const glm::dvec3 tp = s.t - s.d * s.u;
  // The axis point solving (I - Rot) c = tp, c perpendicular to u.
  s.c = 0.5 * (tp + glm::cross(s.u, tp) / std::tan(0.5 * s.theta));
  return s;
}

glm::dmat4 ScrewMatrix(const Screw& s, double f) {
  if (s.theta == 0.0) {
    glm::dmat4 m(1.0);
    m[3] = glm::dvec4(f * s.t, 1.0);
    return m;
  }
  const glm::dmat3 rot =
      glm::mat3_cast(glm::angleAxis(f * s.theta, s.u)); // about the axis
  glm::dmat4 m(rot);
  m[3] = glm::dvec4(s.c - rot * s.c + f * s.d * s.u, 1.0);
  return m;
}

void Corners(const glm::dvec3& lo, const glm::dvec3& hi, glm::dvec3 out[8]) {
  for (int c = 0; c < 8; c++)
    out[c] = glm::dvec3((c & 1) ? hi.x : lo.x, (c & 2) ? hi.y : lo.y,
                        (c & 4) ? hi.z : lo.z);
}

// The box, in the frame, of the body box [lo, hi] carried by `pose`.
void PosedBox(const glm::dmat4& pose, const glm::dvec3& lo,
              const glm::dvec3& hi, glm::dvec3& plo, glm::dvec3& phi) {
  glm::dvec3 cs[8];
  Corners(lo, hi, cs);
  plo = glm::dvec3(std::numeric_limits<double>::max());
  phi = -plo;
  for (const glm::dvec3& c : cs) {
    const glm::dvec3 q = glm::dvec3(pose * glm::dvec4(c, 1.0));
    plo = glm::min(plo, q);
    phi = glm::max(phi, q);
  }
}

} // namespace

glm::dmat4 ScrewAt(const glm::dmat4& a, const glm::dmat4& b, double s) {
  if (s <= 0.0)
    return a;
  if (s >= 1.0)
    return b;
  return ScrewMatrix(ScrewOf(a, b), s) * a;
}

int ScrewStepCount(const glm::dmat4& a, const glm::dmat4& b,
                   const glm::dvec3& lo, const glm::dvec3& hi, double stepMm) {
  if (!(stepMm > 0.0))
    return 1;
  const Screw s = ScrewOf(a, b);
  glm::dvec3 cs[8];
  Corners(lo, hi, cs);
  double reach = 0.0;
  for (const glm::dvec3& c : cs) {
    const glm::dvec3 p = glm::dvec3(a * glm::dvec4(c, 1.0));
    double travel = 0.0;
    if (s.theta == 0.0) {
      travel = glm::length(s.t);
    } else {
      const glm::dvec3 off = p - s.c;
      const double r = glm::length(off - glm::dot(off, s.u) * s.u);
      travel = r * s.theta + std::abs(s.d);
    }
    reach = std::max(reach, travel);
  }
  const double n = std::ceil(reach / stepMm);
  return int(std::clamp(n, 1.0, double(kMaxScrewSteps)));
}

std::vector<glm::dmat4> Poses(const SweptBody& body, double stepMm) {
  std::vector<glm::dmat4> out;
  if (!body.mesh || body.mesh->triangles.empty())
    return out;
  glm::dvec3 lo, hi;
  body.mesh->Bounds(lo, hi);
  for (const std::vector<glm::dmat4>& path : body.paths) {
    for (size_t i = 0; i < path.size(); i++) {
      if (i == 0) {
        out.push_back(path[0]);
        continue;
      }
      const glm::dmat4& a = path[i - 1];
      const glm::dmat4& b = path[i];
      if (a == b)
        continue; // a dwell adds nothing
      const int n = ScrewStepCount(a, b, lo, hi, stepMm);
      const Screw s = ScrewOf(a, b);
      for (int k = 1; k < n; k++)
        out.push_back(ScrewMatrix(s, double(k) / n) * a);
      out.push_back(b);
    }
  }
  return out;
}

double SweepMemoryBudgetBytes() { return cradle::MemoryBudgetBytes(); }

namespace {

// The cost law, the Cradle's (CradleFeature.cpp): a node query of the field
// about 2 µs of CPU shared by the workers, manifold's level set 0.9 µs a
// node on one thread.
constexpr double kQueryS = 2.0e-6;
constexpr double kLevelSetNodeS = 0.9e-6;

struct PoseBox {
  size_t body = 0;
  glm::dmat4 inverse{1.0};
  glm::ivec3 lo{0}, hi{-1}; // node index range, inclusive
};

// Every pose of every body at `stepMm`, with its banded node range on
// `grid` (empty grid: the range is not filled).
std::vector<PoseBox> PoseBoxes(const std::vector<SweptBody>& bodies,
                               double stepMm, const mesh::PocketGrid& grid,
                               double band, glm::dvec3* boxLo,
                               glm::dvec3* boxHi) {
  std::vector<PoseBox> out;
  glm::dvec3 all0(std::numeric_limits<double>::max()), all1(-all0);
  for (size_t b = 0; b < bodies.size(); b++) {
    if (!bodies[b].mesh || bodies[b].mesh->triangles.empty())
      continue;
    glm::dvec3 lo, hi;
    bodies[b].mesh->Bounds(lo, hi);
    for (const glm::dmat4& pose : Poses(bodies[b], stepMm)) {
      glm::dvec3 plo, phi;
      PosedBox(pose, lo, hi, plo, phi);
      all0 = glm::min(all0, plo);
      all1 = glm::max(all1, phi);
      PoseBox pb;
      pb.body = b;
      pb.inverse = glm::inverse(pose);
      if (!grid.Empty()) {
        const double h = grid.cellMm;
        for (int a = 0; a < 3; a++) {
          pb.lo[a] = std::max(
              0, int(std::floor((plo[a] - band - grid.origin[a]) / h)));
          pb.hi[a] =
              std::min(grid.nodes[a] - 1,
                       int(std::ceil((phi[a] + band - grid.origin[a]) / h)));
        }
      }
      out.push_back(pb);
    }
  }
  if (boxLo != nullptr) {
    *boxLo = all0;
    *boxHi = all1;
  }
  return out;
}

mesh::PocketGrid GridOver(const glm::dvec3& lo, const glm::dvec3& hi,
                          double grow, double h) {
  mesh::PocketGrid g;
  g.cellMm = h;
  g.origin = lo - glm::dvec3(grow);
  for (int a = 0; a < 3; a++)
    g.nodes[a] = int(std::ceil((hi[a] - lo[a] + 2.0 * grow) / h)) + 1;
  return g;
}

double Diagonal(const glm::dvec3& lo, const glm::dvec3& hi, double grow) {
  return glm::length(hi - lo + glm::dvec3(2.0 * grow));
}

} // namespace

SweepPlan PlanSweep(const std::vector<SweptBody>& bodies, double clearanceMm,
                    double resolutionMm) {
  SweepPlan plan;
  plan.clearanceMm = clearanceMm;
  if (!(clearanceMm >= 0.0) || !std::isfinite(clearanceMm)) {
    plan.refusal = "clearance_mm must be 0 or more (it is " + Num(clearanceMm) +
                   "): the gap kept round the swept bodies, 0 for the swept "
                   "surface itself";
    return plan;
  }
  if (resolutionMm != 0.0 &&
      (!(resolutionMm > 0.0) || !std::isfinite(resolutionMm))) {
    plan.refusal =
        "resolution_mm must be more than 0 (it is " + Num(resolutionMm) + ")";
    return plan;
  }
  double tess = 0.0;
  size_t withPoses = 0;
  for (const SweptBody& b : bodies)
    if (b.mesh && !b.mesh->triangles.empty() && !b.paths.empty()) {
      withPoses++;
      tess = std::max(tess, b.deflectionMm);
    }
  if (withPoses == 0) {
    plan.refusal = "there is nothing to sweep: no body with triangles and "
                   "poses";
    return plan;
  }
  // The cell: stated, or a hundredth of the envelope's diagonal -- its box
  // over the samples first, then over the poses that cell interpolates, so
  // a turn's arc between two samples is in the box it is derived from.
  const mesh::PocketGrid none;
  glm::dvec3 lo, hi;
  double h = resolutionMm;
  if (h == 0.0) {
    (void)PoseBoxes(bodies, std::numeric_limits<double>::infinity(), none, 0.0,
                    &lo, &hi);
    const double h0 = Diagonal(lo, hi, clearanceMm) / 100.0;
    (void)PoseBoxes(bodies, h0, none, 0.0, &lo, &hi);
    h = Diagonal(lo, hi, clearanceMm) / 100.0;
    plan.derivedCell = true;
  }
  if (!(h > 0.0)) {
    plan.refusal = "the swept bodies have no extent";
    return plan;
  }
  const auto planAt = [&](double cell, SweepPlan& p) {
    p.cellMm = cell;
    const double band = clearanceMm + 2.0 * cell;
    glm::dvec3 blo, bhi;
    (void)PoseBoxes(bodies, cell, none, 0.0, &blo, &bhi);
    p.lo = blo;
    p.hi = bhi;
    p.grid = GridOver(blo, bhi, band, cell);
    const std::vector<PoseBox> boxes =
        PoseBoxes(bodies, cell, p.grid, band, nullptr, nullptr);
    p.poses = boxes.size();
    p.nodeQueries = 0;
    for (const PoseBox& pb : boxes) {
      const glm::ivec3 n = glm::max(pb.hi - pb.lo + 1, glm::ivec3(0));
      p.nodeQueries += size_t(n.x) * size_t(n.y) * size_t(n.z);
    }
    p.memoryBytes = mesh::PocketBytes(p.grid);
    const double workers =
        double(std::max<size_t>(1, parallel::MachineWorkers()));
    p.estimateS = kQueryS * double(p.nodeQueries) / workers +
                  kLevelSetNodeS * double(p.grid.Cells());
    p.deviationMm = mesh::PocketDeviationMm(cell) + 0.5 * cell + tess;
    return p.memoryBytes <= SweepMemoryBudgetBytes();
  };
  if (planAt(h, plan))
    return plan;
  // Past the memory bound: the finest cell that fits, in steps of 5%.
  double fits = 0.0;
  for (double c = h * 1.05; c < h * 1e3; c *= 1.05) {
    SweepPlan trial;
    trial.clearanceMm = clearanceMm;
    if (planAt(c, trial)) {
      fits = c;
      break;
    }
  }
  plan.refusal =
      std::string("a sweep at ") +
      (plan.derivedCell ? "the derived resolution (a hundredth of the "
                          "envelope's diagonal) of "
                        : "resolution_mm ") +
      Num(h) + " mm is " + std::to_string(plan.grid.Cells()) +
      " grid nodes, about " +
      Num(plan.memoryBytes / (1024.0 * 1024.0 * 1024.0)) + " GB, past the " +
      Num(SweepMemoryBudgetBytes() / (1024.0 * 1024.0 * 1024.0)) +
      " GB a sweep may hold" +
      (fits > 0.0 ? ": resolution_mm " + Num(fits) + " fits"
                  : ": no resolution fits; sweep fewer occurrences or a "
                    "smaller clearance");
  return plan;
}

bool SweptField(const std::vector<SweptBody>& bodies, const SweepPlan& plan,
                mesh::TriMesh& out, SweepStats& stats, std::string& error,
                const std::function<bool()>& cancelled,
                const std::function<void(double)>& progress) {
  stats = SweepStats{};
  if (!plan.refusal.empty()) {
    error = plan.refusal;
    return false;
  }
  const mesh::PocketGrid& grid = plan.grid;
  if (grid.Empty()) {
    error = "the sweep has no grid";
    return false;
  }
  const double h = grid.cellMm, c = plan.clearanceMm;
  const double band = c + 2.0 * h;
  const std::vector<PoseBox> boxes =
      PoseBoxes(bodies, h, grid, band, nullptr, nullptr);
  // One tree a body, in its own coordinates: every pose asks the same one.
  std::vector<std::unique_ptr<mesh::Bvh>> trees(bodies.size());
  std::vector<char> closed(bodies.size(), 0);
  for (size_t b = 0; b < bodies.size(); b++) {
    if (!bodies[b].mesh || bodies[b].mesh->triangles.empty())
      continue;
    trees[b] = std::make_unique<mesh::Bvh>(bodies[b].mesh);
    if (!bodies[b].mesh->neighbour.empty()) {
      closed[b] = bodies[b].mesh->Closed();
    } else {
      mesh::TriMesh probe = *bodies[b].mesh;
      mesh::BuildAdjacency(probe);
      closed[b] = probe.Closed();
    }
  }

  const std::thread::id caller = std::this_thread::get_id();
  std::atomic<bool> stop{false};
  const auto checkCancel = [&] {
    if (std::this_thread::get_id() == caller && cancelled && cancelled())
      stop = true;
    return stop.load(std::memory_order_relaxed);
  };
  // The field's share of the progress, from the estimate's two terms.
  const double fieldCost = kQueryS * double(plan.nodeQueries) /
                           double(std::max<size_t>(1, parallel::Workers()));
  const double levelCost = kLevelSetNodeS * double(grid.Cells());
  const double fieldShare =
      fieldCost + levelCost > 0.0 ? fieldCost / (fieldCost + levelCost) : 0.5;
  const auto report = [&](double f) {
    if (std::this_thread::get_id() == caller && progress)
      progress(f);
  };

  const int nx = grid.nodes.x, ny = grid.nodes.y, nz = grid.nodes.z;
  std::vector<float> field(grid.Cells(), float(band));
  std::atomic<size_t> bandNodes{0}, windings{0}, rowsDone{0};
  const double t0 = Now();
  // A row (fixed j) of the grid is one worker's: every pose whose banded
  // box holds it writes its nodes there and nowhere else.
  parallel::For(size_t(ny), [&](size_t jRow) {
    if (checkCancel())
      return;
    const int j = int(jRow);
    size_t myBand = 0, myWind = 0;
    for (const PoseBox& pb : boxes) {
      if (j < pb.lo.y || j > pb.hi.y)
        continue;
      const mesh::Bvh& tree = *trees[pb.body];
      const bool isClosed = closed[pb.body] != 0;
      for (int i = pb.lo.x; i <= pb.hi.x; i++) {
        float* col = field.data() + (size_t(j) * nx + i) * nz;
        bool prevPastBand = false, prevInside = false, first = true;
        for (int k = pb.lo.z; k <= pb.hi.z; k++) {
          const glm::dvec3 p = grid.origin + glm::dvec3(i, j, k) * h;
          const glm::dvec3 q = glm::dvec3(pb.inverse * glm::dvec4(p, 1.0));
          const mesh::Bvh::Closest cp = tree.ClosestPoint(q, band);
          const bool pastBand = !cp.found;
          bool inside;
          // Between two nodes both past the band (> h/2 off the surface)
          // a column of a CLOSED body cannot cross it; an open one's inside
          // ends at no surface, so there every node asks.
          if (isClosed && pastBand && prevPastBand && !first) {
            inside = prevInside;
          } else {
            inside = std::abs(tree.Winding(q)) > 0.5;
            myWind++;
          }
          if (!pastBand)
            myBand++;
          const double d = pastBand ? band : cp.distance;
          const float v = float(inside ? -d : d);
          if (v < col[k])
            col[k] = v;
          prevPastBand = pastBand;
          prevInside = inside;
          first = false;
        }
      }
    }
    bandNodes += myBand;
    windings += myWind;
    const size_t done = ++rowsDone;
    report(fieldShare * double(done) / double(ny));
  });
  stats.bandNodes = bandNodes;
  stats.windingCalls = windings;
  stats.fieldS = Now() - t0;
  if (stop || checkCancel()) {
    stats.cancelled = true;
    return false;
  }
  const double t1 = Now();
  mesh::TriMesh result;
  bool levelCancelled = false;
  double quantum = 0.0;
  for (const SweptBody& b : bodies)
    if (b.mesh)
      quantum = std::max(quantum, b.mesh->quantum);
  const bool ok = mesh::Contour(
      field, grid, c, band, [&] { return checkCancel(); },
      [&](double f) { report(fieldShare + (1.0 - fieldShare) * f); }, quantum,
      result, levelCancelled, error);
  stats.levelSetS = Now() - t1;
  if (levelCancelled || stop) {
    stats.cancelled = true;
    return false;
  }
  if (!ok)
    return false;
  if (result.triangles.empty()) {
    error = "the envelope is empty";
    return false;
  }
  out = std::move(result);
  return true;
}

// ---- Collect ---------------------------------------------------------------

namespace {

bool UnderChain(const assembly::FlatInstance& inst,
                const std::vector<uint64_t>& chain) {
  return !chain.empty() && inst.rootOccurrenceId == chain.front() &&
         inst.innerIds.size() >= chain.size() - 1 &&
         std::equal(chain.begin() + 1, chain.end(), inst.innerIds.begin());
}

// Whether one chain is the other or lies under it.
bool Overlap(const std::vector<uint64_t>& a, const std::vector<uint64_t>& b) {
  const size_t n = std::min(a.size(), b.size());
  return n > 0 && std::equal(a.begin(), a.begin() + n, b.begin());
}

} // namespace

std::string Collect(const AssemblyDocument& asmDoc,
                    const assembly::PartResolver& parts,
                    const assembly::AssemblyResolver& assemblies,
                    const std::vector<const Result*>& runs,
                    const SweepSource& source, std::vector<SweptBody>& out) {
  out.clear();
  if (source.of.empty())
    return "name the occurrences to sweep (`of`: occurrence ids or id chains "
           "such as \"2/17\")";
  if (runs.empty())
    return "name the motion studies whose runs it sweeps";
  for (const std::vector<uint64_t>& chain : source.of) {
    std::string why;
    if (assembly::OccurrenceAtChain(asmDoc, chain, assemblies, &why) == nullptr)
      return "occurrence " + req::OccurrenceChainText(chain) +
             " does not resolve: " + why;
    if (!source.frame.empty() && Overlap(chain, source.frame))
      return "the frame " + req::OccurrenceChainText(source.frame) +
             " is, or holds, the swept occurrence " +
             req::OccurrenceChainText(chain) +
             ": in its own frame it does not move";
  }
  if (!source.frame.empty()) {
    std::string why;
    if (assembly::OccurrenceAtChain(asmDoc, source.frame, assemblies, &why) ==
        nullptr)
      return "the frame " + req::OccurrenceChainText(source.frame) +
             " does not resolve: " + why;
  }
  std::string frameRef;
  for (uint64_t id : source.frame)
    frameRef += (frameRef.empty() ? "" : "/") + std::to_string(id);
  // One SweptBody per (leaf path, body index), in the order first seen.
  std::map<std::pair<std::string, size_t>, size_t> index;
  for (size_t r = 0; r < runs.size(); r++) {
    const Result& run = *runs[r];
    if (run.samples.empty())
      return "run " + std::to_string(r + 1) + " has no samples";
    for (SweptBody& b : out)
      b.paths.emplace_back();
    for (size_t si = 0; si < run.samples.size(); si++) {
      const Sample& s = run.samples[si];
      if (!s.solved)
        return "sample " + std::to_string(si) + " of run " +
               std::to_string(r + 1) + " did not solve (residual " +
               Num(s.residualMm) +
               " mm): an unsolved pose is not the mechanism, so it is not "
               "swept";
      const AssemblyDocument posed = route::PosedAt(asmDoc, s);
      glm::dmat4 toFrame(1.0);
      if (!frameRef.empty()) {
        const auto hit =
            assembly::ResolvePath(posed, frameRef, parts, assemblies);
        if (!hit)
          return "the frame " + frameRef + " does not resolve: " + hit.error();
        toFrame = glm::inverse(hit->world);
      }
      const auto flat = assembly::Flatten(posed, parts, assemblies);
      if (!flat)
        return flat.error();
      for (const assembly::FlatInstance& inst : *flat) {
        if (!inst.visible || inst.part == nullptr)
          continue;
        if (std::none_of(source.of.begin(), source.of.end(),
                         [&](const std::vector<uint64_t>& ch) {
                           return UnderChain(inst, ch);
                         }))
          continue;
        std::string key = std::to_string(inst.rootOccurrenceId);
        for (uint64_t id : inst.innerIds)
          key += "/" + std::to_string(id);
        const std::vector<Body>& bodies = inst.part->GetBodies();
        for (size_t bi = 0; bi < bodies.size(); bi++) {
          const Body& body = bodies[bi];
          if (body.reference)
            continue; // a ghost is not the occurrence's matter
          auto [it, fresh] = index.try_emplace({key, bi}, out.size());
          if (fresh) {
            SweptBody sb;
            sb.name = inst.path + "/" + body.name;
            sb.partId = inst.partId;
            double used = 0.0;
            sb.mesh = meshop::Triangles(body, 0.0, used);
            sb.deflectionMm = used;
            if (!sb.mesh || sb.mesh->triangles.empty()) {
              index.erase(it);
              continue;
            }
            sb.paths.resize(r + 1);
            out.push_back(std::move(sb));
          }
          out[it->second].paths[r].push_back(toFrame * inst.world);
        }
      }
    }
  }
  // A leaf the runs did not all place at every sample has a path with a
  // gap; one present in only some runs keeps the paths it has.
  for (SweptBody& b : out)
    std::erase_if(b.paths,
                  [](const std::vector<glm::dmat4>& p) { return p.empty(); });
  if (out.empty())
    return "nothing visible to sweep under " + [&] {
      std::string t;
      for (const auto& ch : source.of)
        t += (t.empty() ? "" : ", ") + req::OccurrenceChainText(ch);
      return t;
    }() + " (hidden, or only reference bodies)";
  return {};
}

// ---- The snapshot's bytes --------------------------------------------------

namespace {

constexpr char kSweptMagic[8] = {'L', 'O', 'B', 'S', 'W', 'E', 'P', '1'};

void PutU64(std::string& out, uint64_t v) {
  out.append(reinterpret_cast<const char*>(&v), 8);
}

struct Reader {
  std::string_view in;
  size_t at = 0;
  bool Take(void* p, size_t n) {
    if (n > in.size() - at)
      return false;
    std::memcpy(p, in.data() + at, n);
    at += n;
    return true;
  }
  bool U64(uint64_t& v) { return Take(&v, 8); }
};

} // namespace

std::string EncodeSwept(const std::vector<SweptBody>& bodies) {
  std::string out(kSweptMagic, 8);
  PutU64(out, bodies.size());
  for (const SweptBody& b : bodies) {
    PutU64(out, b.name.size());
    out += b.name;
    out.append(reinterpret_cast<const char*>(&b.deflectionMm), 8);
    const std::string blob = b.mesh ? mesh::ToBlob(*b.mesh) : std::string();
    PutU64(out, blob.size());
    out += blob;
    PutU64(out, b.paths.size());
    for (const std::vector<glm::dmat4>& path : b.paths) {
      PutU64(out, path.size());
      for (const glm::dmat4& m : path)
        out.append(reinterpret_cast<const char*>(&m[0][0]), 16 * 8);
    }
  }
  return out;
}

bool DecodeSwept(std::string_view bytes, std::vector<SweptBody>& out,
                 std::string& why) {
  out.clear();
  if (bytes.size() < 16 || std::memcmp(bytes.data(), kSweptMagic, 8) != 0) {
    why = "it is not a swept volume's snapshot";
    return false;
  }
  Reader r{bytes, 8};
  uint64_t count = 0;
  const auto bad = [&](const char* what) {
    why = std::string("the snapshot is damaged: ") + what;
    out.clear();
    return false;
  };
  if (!r.U64(count) || count > bytes.size())
    return bad("its body count");
  for (uint64_t i = 0; i < count; i++) {
    SweptBody b;
    uint64_t n = 0;
    if (!r.U64(n) || n > bytes.size() - r.at)
      return bad("a name");
    b.name.assign(bytes.data() + r.at, n);
    r.at += n;
    if (!r.Take(&b.deflectionMm, 8) || !std::isfinite(b.deflectionMm))
      return bad("a deflection");
    if (!r.U64(n) || n > bytes.size() - r.at)
      return bad("a mesh");
    auto m = std::make_shared<mesh::TriMesh>();
    std::string meshWhy;
    if (!mesh::FromBlob(bytes.substr(r.at, n), *m, meshWhy))
      return bad(meshWhy.c_str());
    r.at += n;
    b.mesh = std::move(m);
    uint64_t paths = 0;
    if (!r.U64(paths) || paths > bytes.size())
      return bad("a path count");
    for (uint64_t p = 0; p < paths; p++) {
      uint64_t poses = 0;
      if (!r.U64(poses) || poses > (bytes.size() - r.at) / 128)
        return bad("a pose count");
      std::vector<glm::dmat4> path(poses);
      for (glm::dmat4& m4 : path) {
        r.Take(&m4[0][0], 128);
        for (int c = 0; c < 4; c++)
          for (int k = 0; k < 4; k++)
            if (!std::isfinite(m4[c][k]))
              return bad("a pose that is not a number");
      }
      b.paths.push_back(std::move(path));
    }
    out.push_back(std::move(b));
  }
  if (r.at != bytes.size())
    return bad("bytes past its end");
  return true;
}

} // namespace motion
