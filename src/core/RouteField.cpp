// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/RouteField.h"

#include "core/BentPath.h"
#include "core/Document.h"
#include "core/InputHash.h"
#include "core/MeshCollide.h"
#include "core/Occurrence.h"
#include "core/RouteSolve.h"
#include "core/features/OpeningFeature.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <map>
#include <random>
#include <tuple>

namespace route {

namespace {

std::string Fmt(double v) {
  char buf[32];
  std::snprintf(buf, sizeof buf, "%.4g", v);
  return buf;
}

std::atomic<uint64_t> g_leavesMade{0};

// A number no other process draws: what a leaf without a chain hash is
// keyed under, so its key never matches one another process saved.
uint64_t ProcessSalt() {
  static const uint64_t salt = [] {
    std::random_device rd;
    return (static_cast<uint64_t>(rd()) << 32) ^ rd() ^
           static_cast<uint64_t>(
               std::chrono::steady_clock::now().time_since_epoch().count());
  }();
  return salt;
}

} // namespace

bool LeafBefore(const FieldLeaf& a, const FieldLeaf& b) {
  return std::tie(a.path, a.root, a.inner, a.body) <
         std::tie(b.path, b.root, b.inner, b.body);
}

Field::Field(std::vector<FieldLeaf> leaves) : m_leaves(std::move(leaves)) {
  std::stable_sort(m_leaves.begin(), m_leaves.end(), LeafBefore);
}

std::vector<char> Field::Own(const Route& r, Measure m) const {
  std::vector<char> own(m_leaves.size(), 0);
  for (size_t i = 0; i < m_leaves.size(); i++) {
    const bool tube = m_leaves[i].tube != nullptr;
    if ((m == Measure::Bodies && tube) || (m == Measure::Routes && !tube) ||
        (tube && m_leaves[i].route == r.id))
      own[i] = 1;
  }
  for (const RouteNode& n : r.nodes)
    if (n.kind == RouteNodeKind::Stop)
      for (size_t i = 0; i < m_leaves.size(); i++)
        if (m_leaves[i].root == n.at.occurrenceId &&
            m_leaves[i].inner == n.at.innerPath)
          own[i] = own[i] ? own[i] : 1;
  for (size_t i = 0; i < m_leaves.size(); i++)
    if (std::find(m_leaves[i].fitFor.begin(), m_leaves[i].fitFor.end(), r.id) !=
        m_leaves[i].fitFor.end())
      own[i] = 1;
  for (size_t i = 0; i < m_leaves.size(); i++)
    if (!own[i] &&
        std::find(m_leaves[i].passedBy.begin(), m_leaves[i].passedBy.end(),
                  r.id) != m_leaves[i].passedBy.end())
      own[i] = 2;
  return own;
}

bool Field::HasRoutes(const Route& r) const {
  for (const FieldLeaf& l : m_leaves)
    if (l.tube && l.route != r.id)
      return true;
  return false;
}

namespace {

// Which probes of `pts` a run through its opening in leaf `l` is not
// measured against `l` at: the stretches whose centreline is inside the
// panel, each widened along the run by (r + horizon) / sin(angle to the
// face) -- the reach within which the tube's surface comes nearer the
// face's plane than the clearance only because it is passing through the
// hole there. Beyond it, the panel is measured as any body is.
//
// A stretch is found by the probes inside the panel -- those not measured,
// next to a stop, among them -- and, where none is, by the run from one probe
// to the next meeting its surface: a 1.5 mm sheet stands between two probes
// 2 mm apart. A panel crossed unseen was measured uncut, as if the hose ran
// through the metal.
std::vector<char> Crossed(const FieldLeaf& l, const std::vector<Probe>& pts,
                          double horizonMm) {
  std::vector<char> skip(pts.size(), 0);
  std::vector<char> inside(pts.size(), 0);
  std::vector<double> arc(pts.size(), 0.0);
  std::vector<glm::dvec3> local(pts.size());
  for (size_t i = 0; i < pts.size(); i++) {
    if (i > 0)
      arc[i] = arc[i - 1] + glm::length(pts[i].p - pts[i - 1].p);
    local[i] = glm::dvec3(l.inverse * glm::dvec4(pts[i].p, 1.0));
    const glm::dvec3& q = pts[i].p;
    if (q.x < l.box.lo.x || q.x > l.box.hi.x || q.y < l.box.lo.y ||
        q.y > l.box.hi.y || q.z < l.box.lo.z || q.z > l.box.hi.z)
      continue;
    inside[i] = l.mesh->Contains(local[i]) ? 1 : 0;
  }
  // The probes not measured for a stretch [from, to] of the run (arc
  // lengths) inside the panel, `at` the middle of it (the panel's frame) and
  // `dir` the run's direction across it.
  const auto pass = [&](double from, double to, const glm::dvec3& at,
                        const glm::dvec3& dir, double radius) {
    // the face's normal there: the nearest surface from inside the wall
    const collide::Mesh::PointHit c = l.mesh->ClosestTo(at);
    double sinA = 1.0;
    if (c.found && glm::length(dir) > 1e-9) {
      const glm::dvec3 n = glm::dmat3(l.world) * (at - c.point);
      if (glm::length(n) > 1e-9)
        sinA = std::abs(glm::dot(glm::normalize(dir), glm::normalize(n)));
    }
    const double reach = (radius + horizonMm) / std::max(sinA, 0.1);
    const double lo = from - reach, hi = to + reach;
    for (size_t k = 0; k < pts.size(); k++)
      if (arc[k] >= lo && arc[k] <= hi)
        skip[k] = 1;
  };
  for (size_t i = 0; i < pts.size();) {
    if (!inside[i]) {
      if (i + 1 < pts.size() && !inside[i + 1] && !pts[i + 1].first) {
        const glm::dvec3 d = pts[i + 1].p - pts[i].p;
        Box seg;
        seg.Add(pts[i].p);
        seg.Add(pts[i + 1].p);
        if (seg.Meets(l.box))
          if (const std::vector<collide::Mesh::RayHit> hits =
                  l.mesh->SegmentAll(local[i], local[i + 1]);
              !hits.empty()) {
            const double len = glm::length(d);
            pass(arc[i] + hits.front().t * len, arc[i] + hits.back().t * len,
                 0.5 * (hits.front().point + hits.back().point), d,
                 pts[i].radius);
          }
      }
      i++;
      continue;
    }
    size_t j = i;
    while (j + 1 < pts.size() && inside[j + 1])
      j++;
    const size_t a = i > 0 ? i - 1 : i, b = j + 1 < pts.size() ? j + 1 : j;
    const size_t m = (i + j) / 2;
    // Probes are at most a couple of millimetres apart: a step either side.
    const double step =
        std::max(a < i ? arc[i] - arc[a] : 0.0, b > j ? arc[b] - arc[j] : 0.0);
    pass(arc[i] - step, arc[j] + step, local[m], pts[b].p - pts[a].p,
         pts[m].radius);
    i = j + 1;
  }
  return skip;
}

} // namespace

FieldGap Field::Least(const std::vector<Probe>& pts, double horizonMm,
                      const std::vector<char>& own,
                      std::vector<FieldGap>* perLeaf,
                      double stopBelowMm) const {
  FieldGap best;
  if (perLeaf)
    perLeaf->assign(m_leaves.size(), FieldGap{});
  if (pts.empty())
    return best;
  Box run;
  double rMax = 0.0;
  bool any = false;
  for (const Probe& pt : pts) {
    if (!pt.measured)
      continue;
    any = true;
    run.Add(pt.p);
    rMax = std::max(rMax, pt.radius);
  }
  if (!any)
    return best;
  const double reachOut = horizonMm + rMax;
  const Box within = run.Grown(reachOut);
  for (size_t li = 0; li < m_leaves.size(); li++) {
    const FieldLeaf& l = m_leaves[li];
    const char mark = li < own.size() ? own[li] : 0;
    if (mark == 1 || !l.box.Meets(within))
      continue;
    if (l.tube) {
      // another route's run: the distance to its centreline, less both
      // radii, its pad and what the run may be off its polyline
      const TubeLine& t = *l.tube;
      const double outer = t.radiusMm + t.padMm + t.deflectionMm;
      const Box lb = l.box.Grown(reachOut);
      FieldGap g;
      double bestHere = std::numeric_limits<double>::infinity();
      for (const Probe& pt : pts) {
        if (!pt.measured)
          continue;
        if (pt.p.x < lb.lo.x || pt.p.x > lb.hi.x || pt.p.y < lb.lo.y ||
            pt.p.y > lb.hi.y || pt.p.z < lb.lo.z || pt.p.z > lb.hi.z)
          continue;
        const double below = std::min(bestHere, horizonMm) + pt.radius + outer;
        size_t seg = 0;
        const double d = t.Distance(pt.p, below, nullptr, nullptr, &seg);
        if (!std::isfinite(d))
          continue;
        // alongside the stretch the two share: not measured
        if (seg < t.shared.size() && t.shared[seg])
          continue;
        const double gap = d - outer - pt.radius;
        if (gap < bestHere) {
          bestHere = gap;
          g.any = true;
          g.gapMm = gap;
          g.body = l.path;
          g.leaf = li;
          g.at = pt.p;
          g.inside = d < t.radiusMm;
          g.deflectionMm = t.deflectionMm;
          if (gap < stopBelowMm && perLeaf == nullptr)
            return g;
        }
      }
      if (!g.any)
        continue;
      if (perLeaf)
        (*perLeaf)[li] = g;
      if (!best.any || g.gapMm < best.gapMm)
        best = g;
      continue;
    }
    if (!l.mesh || l.mesh->Empty())
      continue;
    const std::vector<char> crossed =
        mark == 2 ? Crossed(l, pts, horizonMm) : std::vector<char>{};
    const double defl = l.mesh->Deflection();
    const Box lb = l.box.Grown(reachOut);
    FieldGap g;
    double bestHere = std::numeric_limits<double>::infinity();
    // The last point's side of the surface, while no surface came within
    // its `below`: a point nearer it than that is on the same side (the
    // segment between them crosses no surface), so the ray count that says
    // inside or out is asked again only near a surface. The probes run
    // along the run in order.
    //
    // Which points are asked and which inherit is part of the answer: a
    // body whose ray count disagrees with itself across a segment no
    // surface crosses (solids overlapping in one body) answers by where it
    // was asked. So `below`, and with it the chain, is the same however a
    // caller asks: a shortcut that narrows it for one caller (a bound from
    // another span, the least of the bodies before) changed a hose's run
    // over a motion.
    bool chain = false, chainInside = false;
    glm::dvec3 chainAt{0.0};
    double chainBelow = 0.0;
    for (size_t pi = 0; pi < pts.size(); pi++) {
      const Probe& pt = pts[pi];
      if (!pt.measured)
        continue;
      if (!crossed.empty() && crossed[pi]) {
        chain = false;
        continue;
      }
      // points beyond the body's box by more than the horizon
      if (pt.p.x < lb.lo.x || pt.p.x > lb.hi.x || pt.p.y < lb.lo.y ||
          pt.p.y > lb.hi.y || pt.p.z < lb.lo.z || pt.p.z > lb.hi.z) {
        chain = false;
        continue;
      }
      const glm::dvec3 local = glm::dvec3(l.inverse * glm::dvec4(pt.p, 1.0));
      const double below = std::min(bestHere, horizonMm) + pt.radius + defl;
      double d = l.mesh->DistanceTo(local, below);
      const bool inBox =
          local.x >= l.mesh->Min().x && local.x <= l.mesh->Max().x &&
          local.y >= l.mesh->Min().y && local.y <= l.mesh->Max().y &&
          local.z >= l.mesh->Min().z && local.z <= l.mesh->Max().z;
      const bool inside =
          inBox && (chain && glm::length(local - chainAt) < chainBelow
                        ? chainInside
                        : l.mesh->Contains(local));
      chain = !std::isfinite(d) && below > 0.0;
      chainInside = inside;
      chainAt = local;
      chainBelow = below;
      // inside, how deep: the bound above is for a gap, and a point deeper
      // than it would read as on the surface
      if (inside)
        d = l.mesh->DistanceTo(local);
      if (!std::isfinite(d) && !inside)
        continue;
      double gap = inside ? -(std::isfinite(d) ? d : 0.0) - pt.radius
                          : d - pt.radius - defl;
      // A gap that would be the least so far, to a body with planes: what
      // the triangles it is nearest may be off their faces, which on a
      // plane is nothing (collide::Mesh::DistanceLessDeflection).
      double offHere = defl;
      if (!inside && gap < bestHere && l.mesh->HasPlanes()) {
        const double e = l.mesh->DistanceLessDeflection(local, d);
        offHere = d - e;
        gap = e - pt.radius;
      }
      if (gap < bestHere) {
        bestHere = gap;
        g.any = true;
        g.gapMm = gap;
        g.body = l.path;
        g.leaf = li;
        g.at = pt.p;
        g.inside = inside;
        g.deflectionMm = inside ? defl : offHere;
        if (gap < stopBelowMm && perLeaf == nullptr)
          return g;
      }
    }
    if (!g.any)
      continue;
    if (perLeaf)
      (*perLeaf)[li] = g;
    if (!best.any || g.gapMm < best.gapMm)
      best = g;
  }
  return best;
}

std::vector<std::vector<char>>
Field::Passed(const std::vector<Probe>& pts, double horizonMm,
              const std::vector<char>& own) const {
  std::vector<std::vector<char>> out(m_leaves.size());
  for (size_t li = 0; li < m_leaves.size(); li++)
    if (li < own.size() && own[li] == 2 && m_leaves[li].mesh &&
        !m_leaves[li].mesh->Empty())
      out[li] = Crossed(m_leaves[li], pts, horizonMm);
  return out;
}

FieldGap Field::Gap(const glm::dvec3& point, double radius, double horizonMm,
                    const std::vector<char>& own) const {
  return Least({Probe{point, radius}}, horizonMm, own);
}

glm::dvec3 Field::Away(size_t leaf, const glm::dvec3& point) const {
  if (leaf < m_leaves.size() && m_leaves[leaf].tube) {
    // out from the other run's centreline, square to it
    glm::dvec3 at{0.0}, along{0.0};
    const double d = m_leaves[leaf].tube->Distance(
        point, std::numeric_limits<double>::infinity(), &at, &along);
    if (!std::isfinite(d))
      return glm::dvec3(0.0);
    glm::dvec3 out = point - at;
    if (glm::length(out) < 1e-9) {
      // on its axis: square to it, about the axis it is least along
      const glm::dvec3 a = glm::abs(along);
      const glm::dvec3 ref = a.x <= a.y && a.x <= a.z ? glm::dvec3(1, 0, 0)
                             : a.y <= a.z             ? glm::dvec3(0, 1, 0)
                                                      : glm::dvec3(0, 0, 1);
      out = glm::cross(along, ref);
      if (glm::length(out) < 1e-12)
        return glm::dvec3(0.0);
    }
    return glm::normalize(out);
  }
  if (leaf >= m_leaves.size() || !m_leaves[leaf].mesh)
    return glm::dvec3(0.0);
  const FieldLeaf& l = m_leaves[leaf];
  const glm::dvec3 local = glm::dvec3(l.inverse * glm::dvec4(point, 1.0));
  const collide::Mesh::PointHit c = l.mesh->ClosestTo(local);
  if (!c.found)
    return glm::dvec3(0.0);
  glm::dvec3 d = local - c.point;
  if (l.mesh->Contains(local))
    d = -d;
  if (glm::length(d) < 1e-9) {
    // on the surface: out from the body's middle
    d = local - 0.5 * (l.mesh->Min() + l.mesh->Max());
    if (glm::length(d) < 1e-9)
      return glm::dvec3(0.0);
  }
  const glm::dvec3 w = glm::dmat3(l.world) * d;
  return w / glm::length(w);
}

std::vector<Probe> BranchProbes(const Solved::Branch& b,
                                const std::vector<ResolvedNode>& nodes,
                                std::vector<double>* arc) {
  if (arc)
    arc->clear();
  std::vector<Probe> pts;
  const double rad = 0.5 * b.diameterMm;
  std::vector<std::pair<double, double>> skip; // arc-length intervals
  for (size_t k = 0; k < b.nodes.size() && k < b.nodeS.size(); k++)
    for (const ResolvedNode& n : nodes)
      if (n.id == b.nodes[k] && n.stop) {
        const double w = n.stubMm.value_or(1.5 * b.diameterMm) + b.diameterMm;
        skip.push_back({b.nodeS[k] - w, b.nodeS[k] + w});
      }
  const auto skipped = [&](double sa) {
    for (const auto& [a, z] : skip)
      if (sa >= a && sa <= z)
        return true;
    return false;
  };
  for (size_t i = 0; i + 1 < b.samples.size(); i++) {
    const glm::dvec3 a = b.samples[i], z = b.samples[i + 1];
    const double l = glm::length(z - a);
    const int k = std::max(1, static_cast<int>(std::ceil(l / 2.0)));
    for (int j = 0; j < k; j++) {
      const double f = static_cast<double>(j) / k;
      pts.push_back({.p = a + f * (z - a),
                     .radius = rad,
                     .measured = !skipped(b.sampleS[i] + f * l)});
      if (arc)
        arc->push_back(b.sampleS[i] + f * l);
    }
  }
  if (!b.samples.empty()) {
    pts.push_back({.p = b.samples.back(),
                   .radius = rad,
                   .measured = !skipped(b.sampleS.back())});
    if (arc)
      arc->push_back(b.sampleS.back());
  }
  if (!pts.empty())
    pts.front().first = true;
  return pts;
}

FieldGap Field::Worst(const Route& r, const Solved& s,
                      const std::vector<ResolvedNode>& nodes, double horizonMm,
                      std::vector<FieldGap>* nearest, Measure m) const {
  std::vector<Probe> pts;
  for (const Solved::Branch& b : s.branches) {
    const std::vector<Probe> more = BranchProbes(b, nodes);
    pts.insert(pts.end(), more.begin(), more.end());
  }
  std::vector<FieldGap> perLeaf;
  const FieldGap best =
      Least(pts, horizonMm, Own(r, m), nearest ? &perLeaf : nullptr);
  if (nearest) {
    // one row a body (its path), the nearest first
    std::map<std::string, FieldGap> perBody;
    for (const FieldGap& g : perLeaf) {
      if (!g.any)
        continue;
      auto it = perBody.find(g.body);
      if (it == perBody.end() || g.gapMm < it->second.gapMm)
        perBody[g.body] = g;
    }
    nearest->clear();
    for (const auto& [path, g] : perBody)
      nearest->push_back(g);
    std::stable_sort(
        nearest->begin(), nearest->end(),
        [](const FieldGap& a, const FieldGap& b) { return a.gapMm < b.gapMm; });
    if (nearest->size() > 5)
      nearest->resize(5);
  }
  return best;
}

Leaves::Leaves(const AssemblyDocument& asmDoc,
               const assembly::PartResolver& parts,
               const assembly::AssemblyResolver& assemblies,
               const std::vector<std::vector<uint64_t>>& to) {
  g_leavesMade++;
  auto flat = assembly::Flatten(asmDoc, parts, assemblies);
  if (!flat) {
    m_error = flat.error();
    return;
  }
  const auto under = [&](const assembly::FlatInstance& inst) {
    if (to.empty())
      return true;
    for (const std::vector<uint64_t>& p : to) {
      if (p.empty() || p[0] != inst.rootOccurrenceId ||
          p.size() - 1 > inst.innerIds.size())
        continue;
      if (std::equal(p.begin() + 1, p.end(), inst.innerIds.begin()))
        return true;
    }
    return false;
  };
  for (const assembly::FlatInstance& inst : *flat) {
    if (!inst.visible || inst.part == nullptr || inst.part->AssemblyOutput() ||
        !under(inst))
      continue;
    // A panel the assembly cuts openings in is measured as it is before
    // them: a run through its opening never depends on the cut
    // (docs/assemblies/routing.md#a-route-through-its-opening).
    // Its bodies before the Opening feature, keyed by that history's chain
    // hash: from the regeneration cache or, opened from saved geometry, the
    // history rebuilt (BodiesBefore). Read only from the cache, a part opened
    // baked was measured cut and keyed by its tip, so every route near a
    // panel missed its saved run's key on open and was solved again.
    const std::vector<Body>* input = &inst.part->GetBodies();
    uint64_t content = inst.part->TipChainHash();
    // A datum changes no body (Feature::IsDatum): the bodies after the last
    // feature that is not one are these, keyed by its chain hash, so a Frame
    // added to a part solves no route near it again. Only while the chain
    // covers the whole history (no rollback bar short of its end).
    if (const size_t n = inst.part->FeatureCount();
        n > 1 && content != 0 && inst.part->ChainHashAt(n - 1) == content)
      for (size_t k = n - 1; k > 0 && inst.part->GetFeature(k)->IsDatum();
           k--) {
        const size_t before = inst.part->ChainHashAt(k - 1);
        if (before == 0)
          break;
        content = before;
      }
    for (size_t k = 0; k < inst.part->FeatureCount(); k++)
      if (dynamic_cast<const OpeningFeature*>(inst.part->GetFeature(k))) {
        if (k > 0)
          if (const size_t key = inst.part->ChainHashAt(k - 1); key != 0) {
            m_held.push_back(BodiesBefore(*inst.part, k));
            input = m_held.back().get();
            content = key;
          }
        break;
      }
    const std::vector<Body>& bodies = *input;
    for (size_t bi = 0; bi < bodies.size(); bi++) {
      const Body& b = bodies[bi];
      if (b.reference || !b.shape.IsValid())
        continue;
      L l;
      l.leaf.path = inst.path;
      l.leaf.root = inst.rootOccurrenceId;
      l.leaf.inner = inst.innerIds;
      l.leaf.body = bi;
      l.leaf.bodyName = b.name;
      l.leaf.world = inst.world;
      l.shape = std::make_shared<const CADShape>(b.shape);
      l.part = inst.part;
      glm::dvec3 lo, hi;
      b.shape.GetBoundingBox(lo, hi);
      l.local.Add(lo);
      l.local.Add(hi);
      if (const Occurrence* root = asmDoc.FindById(inst.rootOccurrenceId))
        l.rootAt = root->Rigid();
      l.content = content;
      l.createdBy = b.createdBy;
      l.instance = inst.part->InstanceId();
      l.version = inst.part->Version();
      l.mirrored = inst.mirrored;
      Place(l);
      m_leaves.push_back(std::move(l));
    }
  }
  // The routes each panel's openings let through.
  bool passed = false;
  for (const Opening& o : asmDoc.GetOpenings())
    for (L& l : m_leaves)
      if (l.leaf.root == o.panelOccurrence && l.leaf.inner == o.panelPath &&
          (o.panelBody == 0 || o.panelBody == l.createdBy))
        for (const OpeningThrough& t : o.through)
          if (t.route != 0 &&
              std::find(l.leaf.passedBy.begin(), l.leaf.passedBy.end(),
                        t.route) == l.leaf.passedBy.end()) {
            l.leaf.passedBy.push_back(t.route);
            passed = true;
          }
  // A grommet seated in an opening is the fitting its route passes.
  for (const Opening& o : asmDoc.GetOpenings())
    if (o.allowance && o.allowance->part != 0)
      for (L& l : m_leaves)
        if (l.leaf.root == o.allowance->part)
          for (const OpeningThrough& t : o.through)
            if (t.route != 0 &&
                std::find(l.leaf.fitFor.begin(), l.leaf.fitFor.end(),
                          t.route) == l.leaf.fitFor.end()) {
              l.leaf.fitFor.push_back(t.route);
              passed = true;
            }
  if (passed)
    for (L& l : m_leaves) {
      std::sort(l.leaf.passedBy.begin(), l.leaf.passedBy.end());
      std::sort(l.leaf.fitFor.begin(), l.leaf.fitFor.end());
      Place(l);
    }
  std::stable_sort(
      m_leaves.begin(), m_leaves.end(),
      [](const L& a, const L& b) { return LeafBefore(a.leaf, b.leaf); });
}

uint64_t Leaves::MadeCount() { return g_leavesMade.load(); }

void Leaves::Place(L& l) {
  const glm::dmat4& w = l.leaf.world;
  l.leaf.inverse = glm::inverse(w);
  l.leaf.box = Box{};
  const glm::dvec3 lo = l.local.lo, hi = l.local.hi;
  for (int k = 0; k < 8; k++) {
    const glm::dvec3 c((k & 1) ? hi.x : lo.x, (k & 2) ? hi.y : lo.y,
                       (k & 4) ? hi.z : lo.z);
    l.leaf.box.Add(glm::dvec3(w * glm::dvec4(c, 1.0)));
  }
  inputhash::Hasher h;
  if (l.content != 0) {
    h.U64(1);
    h.U64(l.content);
  } else {
    h.U64(ProcessSalt());
    h.U64(l.instance);
    h.U64(l.version);
  }
  h.U64(l.mirrored ? 1 : 0);
  h.U64(l.leaf.body);
  // how a run through its opening is told from one in the metal (Crossed):
  // a run saved under another rule was steered off a panel it passes
  if (!l.leaf.passedBy.empty())
    h.U64(2);
  for (const uint64_t r : l.leaf.passedBy)
    h.U64(r);
  h.U64(l.leaf.fitFor.size());
  for (const uint64_t r : l.leaf.fitFor)
    h.U64(r);
  // where it stands, to the nanometre (and its axes to 1e-9) a settled run
  // is compared at: re-placed a few ULP off, it is the same leaf
  for (int c = 0; c < 4; c++)
    for (int rr = 0; rr < 3; rr++)
      h.U64(
          static_cast<uint64_t>(std::llround(w[c][rr] * (c == 3 ? 1e6 : 1e9))));
  l.identity = h.Digest();
  // To the bit, and by the names and ids a solve answers and skips it by.
  inputhash::Hasher e;
  e.U64(l.identity);
  e.Str(l.leaf.path);
  e.U64(l.leaf.root);
  e.U64(l.leaf.inner.size());
  for (const uint64_t id : l.leaf.inner)
    e.U64(id);
  for (int c = 0; c < 4; c++)
    for (int rr = 0; rr < 4; rr++)
      e.F64(w[c][rr]);
  l.leaf.identity = e.Digest();
  // collide::Mesh::Build's 0.2% of the mesh's diagonal, which its body's
  // box is no smaller than but for rounding
  l.leaf.deflectionMm = 0.00205 * glm::length(hi - lo) + 1e-6;
}

bool Leaves::Repose(const AssemblyDocument& asmDoc) {
  bool moved = false;
  for (L& l : m_leaves) {
    const Occurrence* root = asmDoc.FindById(l.leaf.root);
    if (root == nullptr)
      continue;
    const glm::dmat4 now = root->Rigid();
    if (now == l.rootAt)
      continue;
    l.leaf.world = now * glm::inverse(l.rootAt) * l.leaf.world;
    l.rootAt = now;
    Place(l);
    moved = true;
  }
  return moved;
}

std::optional<std::vector<glm::dmat4>>
Leaves::WorldsIn(const std::vector<assembly::FlatInstance>& flat) const {
  std::map<std::pair<uint64_t, std::vector<uint64_t>>,
           const assembly::FlatInstance*>
      at;
  for (const assembly::FlatInstance& inst : flat)
    at[{inst.rootOccurrenceId, inst.innerIds}] = &inst;
  std::vector<glm::dmat4> out;
  out.reserve(m_leaves.size());
  for (const L& l : m_leaves) {
    const auto it = at.find({l.leaf.root, l.leaf.inner});
    if (it == at.end() || it->second->part != l.part || !it->second->visible)
      return std::nullopt;
    out.push_back(it->second->world);
  }
  return out;
}

void Leaves::MeshOnCopies(const std::shared_ptr<collide::ShapeCopies>& copies,
                          const Reach* within) {
  std::vector<const CADShape*> shapes;
  for (const L& l : m_leaves)
    if (within == nullptr || within->Meets(l.leaf.box))
      shapes.push_back(l.shape.get());
  collide::CopyUnmeshed(shapes, *copies);
  m_copies = copies;
}

Leaves Leaves::PlacedAt(const std::vector<glm::dmat4>& worlds) const {
  Leaves out(*this);
  for (size_t i = 0; i < out.m_leaves.size() && i < worlds.size(); i++)
    if (worlds[i] != out.m_leaves[i].leaf.world) {
      out.m_leaves[i].leaf.world = worlds[i];
      Place(out.m_leaves[i]);
    }
  return out;
}

namespace {

// Whether `b` meets `reads`, its boxes' bound asked first: most leaves of a
// car are nowhere near one route.
struct ReachTest {
  const Reach& reads;
  Box bound;
  explicit ReachTest(const Reach& r) : reads(r) {
    for (const Box& x : r.boxes)
      bound.Add(x);
  }
  bool Meets(const Box& b) const { return bound.Meets(b) && reads.Meets(b); }
};

} // namespace

uint64_t Leaves::Key(const Reach& reads) const {
  const ReachTest test(reads);
  inputhash::Hasher h;
  uint64_t n = 0;
  for (const L& l : m_leaves)
    if (test.Meets(l.leaf.box)) {
      h.U64(l.identity);
      n++;
    }
  h.U64(n);
  return h.Digest();
}

uint64_t KeyOver(const std::vector<FieldLeaf>& leaves,
                 const std::vector<uint64_t>& identity, const Reach& reads) {
  // Leaves::Key's hash, leaf for leaf
  const ReachTest test(reads);
  inputhash::Hasher h;
  uint64_t n = 0;
  for (size_t i = 0; i < leaves.size(); i++)
    if (test.Meets(leaves[i].box)) {
      h.U64(identity[i]);
      n++;
    }
  h.U64(n);
  return h.Digest();
}

std::vector<size_t> Meeting(const std::vector<FieldLeaf>& leaves,
                            const Reach& reads) {
  const ReachTest test(reads);
  std::vector<size_t> out;
  for (size_t i = 0; i < leaves.size(); i++)
    if (test.Meets(leaves[i].box))
      out.push_back(i);
  return out;
}

std::vector<const FieldLeaf*> Leaves::Near(const Reach& reads) const {
  const ReachTest test(reads);
  std::vector<const FieldLeaf*> out;
  for (const L& l : m_leaves)
    if (test.Meets(l.leaf.box))
      out.push_back(&l.leaf);
  return out;
}

std::shared_ptr<const Field> Leaves::Take(const Reach& reads) const {
  const ReachTest test(reads);
  std::vector<const CADShape*> shapes;
  for (const L& l : m_leaves)
    if (test.Meets(l.leaf.box))
      shapes.push_back(l.shape.get());
  if (m_copies)
    collide::WarmOnCopies(shapes, *m_copies);
  else
    collide::WarmAll(shapes);
  std::vector<FieldLeaf> leaves;
  for (const L& l : m_leaves)
    if (test.Meets(l.leaf.box)) {
      FieldLeaf f = l.leaf;
      f.mesh = collide::Cached(*l.shape);
      leaves.push_back(std::move(f));
    }
  return std::make_shared<const Field>(std::move(leaves));
}

TubeLine::TubeLine(std::vector<glm::dvec3> pts, double radius, double pad,
                   double deflection, std::vector<char> sharedSegments)
    : points(std::move(pts)), radiusMm(radius), padMm(pad),
      deflectionMm(deflection), shared(std::move(sharedSegments)) {
  for (size_t i = 0; i + 1 < points.size(); i += kChunk) {
    Box b;
    for (size_t k = i; k <= std::min(i + kChunk, points.size() - 1); k++)
      b.Add(points[k]);
    chunks.push_back(b);
  }
  if (points.size() == 1) {
    Box b;
    b.Add(points[0]);
    chunks.push_back(b);
  }
}

double TubeLine::Distance(const glm::dvec3& p, double below, glm::dvec3* at,
                          glm::dvec3* along, size_t* segment) const {
  double best = below;
  bool found = false;
  const auto boxDistance = [&](const Box& b) {
    const glm::dvec3 d = glm::max(glm::max(b.lo - p, p - b.hi), glm::dvec3(0));
    return glm::length(d);
  };
  for (size_t c = 0; c < chunks.size(); c++) {
    if (boxDistance(chunks[c]) >= best)
      continue;
    const size_t i0 = c * kChunk;
    const size_t i1 = std::min(i0 + kChunk, points.size() - 1);
    if (i0 == i1) { // one point
      const double d = glm::length(p - points[i0]);
      if (d < best) {
        best = d;
        found = true;
        if (at)
          *at = points[i0];
        if (along)
          *along = glm::dvec3(0, 0, 1);
        if (segment)
          *segment = SIZE_MAX;
      }
      continue;
    }
    for (size_t i = i0; i < i1; i++) {
      const glm::dvec3 a = points[i], ab = points[i + 1] - a;
      const double l2 = glm::dot(ab, ab);
      const double t =
          l2 > 0.0 ? std::clamp(glm::dot(p - a, ab) / l2, 0.0, 1.0) : 0.0;
      const glm::dvec3 q = a + t * ab;
      const double d = glm::length(p - q);
      if (d < best) {
        best = d;
        found = true;
        if (at)
          *at = q;
        if (along)
          *along = l2 > 0.0 ? ab / std::sqrt(l2) : glm::dvec3(0, 0, 1);
        if (segment)
          *segment = i;
      }
    }
  }
  return found ? best : std::numeric_limits<double>::infinity();
}

bool Steers(const Route& r) {
  return r.kind != RouteKind::Rigid && r.clearanceMm.has_value();
}

std::vector<size_t> SolveOrder(const std::vector<const Route*>& routes) {
  std::vector<size_t> order(routes.size());
  for (size_t i = 0; i < order.size(); i++)
    order[i] = i;
  std::stable_sort(order.begin(), order.end(), [&](size_t a, size_t b) {
    const Route& x = *routes[a];
    const Route& y = *routes[b];
    const int sx = Steers(x) ? 1 : 0, sy = Steers(y) ? 1 : 0;
    return std::tuple(sx, -x.priority, x.id) <
           std::tuple(sy, -y.priority, y.id);
  });
  return order;
}

std::vector<size_t> SolveOrder(const std::vector<Route>& routes) {
  std::vector<const Route*> ptrs;
  for (const Route& r : routes)
    ptrs.push_back(&r);
  return SolveOrder(ptrs);
}

Tube MakeTube(const Route& r, std::shared_ptr<const Solved> run) {
  Tube t;
  t.route = r.id;
  t.name = r.name;
  t.clearanceMm = r.clearanceMm;
  t.bundledWith = r.bundledWith;
  t.run = std::move(run);
  inputhash::Hasher h;
  h.U64(r.id);
  if (t.run)
    for (size_t bi = 0; bi < t.run->branches.size(); bi++) {
      const Solved::Branch& b = t.run->branches[bi];
      if (b.samples.empty())
        continue;
      t.branchOf.push_back(bi);
      // how far the run may be off its polyline between two samples: the
      // sagitta of its longest curved chord on its tightest bend. A rigid
      // run is straights and arcs on its one former, each arc sampled every
      // bentpath::kArcSampleRad and each straight at its ends: a chord
      // longer than an arc's step is a straight, on its line (it was the
      // longest chord, and a long straight's c^2/8R padded the tube by
      // most of its length)
      const double arcChord =
          r.kind == RouteKind::Rigid && b.minRadiusMm > 0.0
              ? 2.0 * b.minRadiusMm * std::sin(0.5 * bentpath::kArcSampleRad) +
                    1e-6
              : std::numeric_limits<double>::infinity();
      double chord = 0.0;
      for (size_t i = 0; i + 1 < b.samples.size(); i++) {
        const double c = glm::length(b.samples[i + 1] - b.samples[i]);
        if (c <= arcChord)
          chord = std::max(chord, c);
      }
      const double rad = 0.5 * b.diameterMm;
      const double defl =
          b.minRadiusMm > 0.0
              ? std::min(chord * chord / (8.0 * b.minRadiusMm), chord)
              : 0.0;
      auto line = std::make_shared<const TubeLine>(b.samples, rad, 0.0, defl);
      Box box;
      for (const glm::dvec3& q : b.samples)
        box.Add(q);
      t.boxes.push_back(box.Grown(rad + defl));
      t.lines.push_back(std::move(line));
      h.U64(b.samples.size());
      for (const glm::dvec3& q : b.samples)
        for (int k = 0; k < 3; k++)
          h.U64(static_cast<uint64_t>(std::llround(q[k] * 1e6)));
      h.U64(static_cast<uint64_t>(std::llround(b.diameterMm * 1e6)));
      h.U64(static_cast<uint64_t>(std::llround(b.minRadiusMm * 1e6)));
    }
  t.identity = h.Digest();
  return t;
}

RunSize SizeOf(const Section& s) {
  RunSize z;
  if (s.Loom()) {
    std::vector<size_t> all(s.wires.size());
    for (size_t i = 0; i < all.size(); i++)
      all[i] = i;
    z.radiusMm = 0.5 * s.BundleMm(all);
    z.bendMm = s.BundleBendMm(all);
  } else {
    z.radiusMm = 0.5 * s.odMm;
    z.bendMm = s.minBendRadiusMm;
  }
  return z;
}

double BundleLeadMm(double apartMm, double bendMm) {
  if (!(apartMm > 0.0))
    return 0.0;
  if (!(bendMm > 0.0))
    return apartMm;
  constexpr double kQuarter = 0.5 * 3.14159265358979323846;
  if (apartMm >= bendMm)
    return kQuarter * bendMm + (apartMm - bendMm);
  return bendMm * std::acos(1.0 - apartMm / bendMm);
}

SharedStretch SharedStretches(const Route& r,
                              const std::vector<ResolvedNode>& nodes,
                              const RunSize& size, const Tube& t) {
  SharedStretch out;
  out.perBranch.resize(t.lines.size());
  out.named = std::find(r.bundledWith.begin(), r.bundledWith.end(), t.route) !=
                  r.bundledWith.end() ||
              std::find(t.bundledWith.begin(), t.bundledWith.end(), r.id) !=
                  t.bundledWith.end();
  if (!t.run)
    return out;
  const double limit =
      std::max(r.clearanceMm.value_or(0.0), t.clearanceMm.value_or(0.0));
  // r's stops in its node order: which are next to each other
  std::vector<size_t> stopRank(nodes.size(), SIZE_MAX);
  {
    size_t k = 0;
    for (size_t i = 0; i < nodes.size(); i++)
      if (nodes[i].stop)
        stopRank[i] = k++;
  }
  for (size_t li = 0; li < t.lines.size(); li++) {
    const Solved::Branch& b = t.run->branches[t.branchOf[li]];
    const double rE = 0.5 * b.diameterMm;
    // each of the branch's nodes that is a stop: r's stop sharing it (the
    // nearest), and that stop's distance off it
    struct Hit {
      size_t k;    // along the branch
      size_t mine; // r's node
      double apart;
    };
    std::vector<Hit> hits;
    std::vector<char> isStop(b.nodes.size(), 0);
    for (size_t k = 0; k < b.nodes.size() && k < b.nodeS.size(); k++) {
      const SolvedNode* o = nullptr;
      for (const SolvedNode& sn : t.run->nodes)
        if (sn.id == b.nodes[k] && sn.z)
          o = &sn;
      if (o == nullptr)
        continue;
      isStop[k] = 1;
      size_t best = SIZE_MAX;
      double bestApart = std::numeric_limits<double>::infinity();
      for (size_t i = 0; i < nodes.size(); i++) {
        const ResolvedNode& n = nodes[i];
        if (!n.stop)
          continue;
        const double apart = glm::length(o->at - n.at);
        const bool oneBore =
            apart < 1e-6 &&
            std::abs(std::abs(glm::dot(*o->z, n.z)) - 1.0) < 1e-9;
        const bool together = out.named && apart < size.radiusMm + rE + limit;
        if ((oneBore || together) && apart < bestApart) {
          best = i;
          bestApart = oneBore ? 0.0 : apart;
        }
      }
      if (best != SIZE_MAX)
        hits.push_back({k, best, bestApart});
    }
    auto& iv = out.perBranch[li];
    for (const Hit& h : hits) {
      const ResolvedNode& n = nodes[h.mine];
      const double stub = n.stubMm.value_or(1.5 * 2.0 * size.radiusMm);
      const double lead =
          BundleLeadMm(size.radiusMm + rE + limit - h.apart, size.bendMm);
      const double s = b.nodeS[h.k];
      iv.push_back({s - stub - lead, s + stub + lead});
    }
    // two shared stops next to each other along both runs: the span between
    for (size_t q = 0; q + 1 < hits.size(); q++) {
      const Hit& a = hits[q];
      const Hit& z = hits[q + 1];
      bool between = false;
      for (size_t k = a.k + 1; k < z.k; k++)
        between = between || isStop[k];
      const size_t ra = stopRank[a.mine], rz = stopRank[z.mine];
      if (between || ra == SIZE_MAX || rz == SIZE_MAX ||
          (ra > rz ? ra - rz : rz - ra) != 1)
        continue;
      iv.push_back({b.nodeS[a.k], b.nodeS[z.k]});
    }
    std::sort(iv.begin(), iv.end());
  }
  return out;
}

namespace {

// What a pair asks beyond `r`'s own clearance: the larger of the two
// routes' clearances, less r's.
double PadFor(const Route& r, const Tube& t) {
  if (!r.clearanceMm || !t.clearanceMm)
    return 0.0;
  return std::max(0.0, *t.clearanceMm - *r.clearanceMm);
}

// Line `branch` of `t`'s segments in the stretch `st` holds there.
std::vector<char> SharedSegments(const Tube& t, size_t branch,
                                 const SharedStretch& st) {
  if (branch >= st.perBranch.size() || st.perBranch[branch].empty())
    return {};
  const Solved::Branch& b = t.run->branches[t.branchOf[branch]];
  std::vector<char> seg(b.samples.size() > 0 ? b.samples.size() - 1 : 0, 0);
  for (size_t i = 0; i < seg.size() && i + 1 < b.sampleS.size(); i++)
    for (const auto& [lo, hi] : st.perBranch[branch])
      if (std::max(lo, b.sampleS[i]) < std::min(hi, b.sampleS[i + 1]))
        seg[i] = 1;
  return seg;
}

FieldLeaf LeafOf(const Tube& t, size_t branch, double pad,
                 const SharedStretch& st) {
  FieldLeaf f;
  f.path = "route '" + t.name + "'";
  f.body = branch;
  f.route = t.route;
  const TubeLine& base = *t.lines[branch];
  std::vector<char> shared = SharedSegments(t, branch, st);
  f.tube = pad > 0.0 || !shared.empty()
               ? std::make_shared<const TubeLine>(base.points, base.radiusMm,
                                                  pad, base.deflectionMm,
                                                  std::move(shared))
               : t.lines[branch];
  f.box = t.boxes[branch].Grown(pad);
  f.bundle = st.Any()   ? FieldLeaf::Bundle::Shares
             : st.named ? FieldLeaf::Bundle::NamedOnly
                        : FieldLeaf::Bundle::None;
  return f;
}

} // namespace

std::vector<FieldLeaf> TubeLeaves(const Route& r,
                                  const std::vector<ResolvedNode>& nodes,
                                  const RunSize& size,
                                  const std::vector<Tube>& before,
                                  const Reach& reads, uint64_t* key) {
  std::vector<FieldLeaf> out;
  inputhash::Hasher h;
  uint64_t n = 0;
  if (!reads.Empty())
    for (const Tube& t : before) {
      if (t.route == r.id)
        continue;
      const double pad = PadFor(r, t);
      std::optional<SharedStretch> st;
      for (size_t b = 0; b < t.lines.size(); b++) {
        if (!reads.Meets(t.boxes[b].Grown(pad)))
          continue;
        if (!st)
          st = SharedStretches(r, nodes, size, t);
        h.U64(t.identity);
        h.U64(b);
        h.U64(static_cast<uint64_t>(std::llround(pad * 1e6)));
        // the stretch it shares, to the nanometre, and whether it is named
        h.U64(st->named ? 1 : 0);
        h.U64(st->perBranch[b].size());
        for (const auto& [lo, hi] : st->perBranch[b]) {
          h.U64(static_cast<uint64_t>(std::llround(lo * 1e6)));
          h.U64(static_cast<uint64_t>(std::llround(hi * 1e6)));
        }
        n++;
        out.push_back(LeafOf(t, b, pad, *st));
      }
    }
  if (key) {
    h.U64(n);
    *key = n == 0 ? 0 : h.Digest();
  }
  return out;
}

uint64_t CombineKeys(uint64_t bodies, uint64_t tubes) {
  if (tubes == 0)
    return bodies;
  inputhash::Hasher h;
  h.U64(bodies);
  h.U64(tubes);
  return h.Digest();
}

std::shared_ptr<const Field> WithTubes(std::shared_ptr<const Field> bodies,
                                       std::vector<FieldLeaf> tubes) {
  if (!bodies || tubes.empty())
    return bodies;
  std::vector<FieldLeaf> all = bodies->Leaves();
  for (FieldLeaf& t : tubes)
    all.push_back(std::move(t));
  return std::make_shared<const Field>(std::move(all));
}

std::vector<PairGap> PairGaps(const std::vector<PairRoute>& routes,
                              uint64_t only) {
  std::vector<const Route*> ptrs;
  for (const PairRoute& p : routes)
    ptrs.push_back(p.route);
  const std::vector<size_t> order = SolveOrder(ptrs);
  std::vector<Tube> tubes(routes.size());
  for (size_t i = 0; i < routes.size(); i++)
    if (routes[i].run)
      tubes[i] = MakeTube(*routes[i].route, routes[i].run);
  std::vector<PairGap> out;
  for (size_t jo = 0; jo < order.size(); jo++) {
    const PairRoute& L = routes[order[jo]];
    if (!L.run)
      continue;
    const Route& lr = *L.route;
    std::vector<Probe> probes;
    Box run;
    double rMax = 0.0;
    for (const Solved::Branch& b : L.run->branches) {
      std::vector<Probe> more = BranchProbes(b, L.nodes);
      probes.insert(probes.end(), more.begin(), more.end());
      rMax = std::max(rMax, 0.5 * b.diameterMm);
    }
    for (const Probe& q : probes)
      run.Add(q.p);
    if (probes.empty())
      continue;
    for (size_t io = 0; io < jo; io++) {
      const PairRoute& E = routes[order[io]];
      const Tube& t = tubes[order[io]];
      if (!E.run || (only != 0 && only != lr.id && only != t.route))
        continue;
      std::optional<double> limit;
      if (lr.clearanceMm || t.clearanceMm)
        limit =
            std::max(lr.clearanceMm.value_or(0.0), t.clearanceMm.value_or(0.0));
      const double pad = PadFor(lr, t);
      const double horizon =
          (lr.clearanceMm ? *lr.clearanceMm : limit.value_or(0.0)) +
          kClearanceHorizonMm;
      std::vector<FieldLeaf> leaves;
      std::optional<SharedStretch> st;
      for (size_t b = 0; b < t.lines.size(); b++)
        if (t.boxes[b].Grown(pad).Meets(run.Grown(horizon + rMax))) {
          if (!st)
            st = SharedStretches(lr, L.nodes, SizeOf(L.run->section), t);
          leaves.push_back(LeafOf(t, b, pad, *st));
        }
      if (leaves.empty())
        continue;
      const FieldLeaf::Bundle bundle = leaves.front().bundle;
      const Field f(std::move(leaves));
      FieldGap g = f.Least(probes, horizon, {});
      if (!g.any)
        continue;
      g.gapMm += pad;
      PairGap pg;
      pg.earlier = t.route;
      pg.later = lr.id;
      pg.earlierName = t.name;
      pg.laterName = lr.name;
      pg.gap = g;
      pg.limitMm = limit;
      pg.bundle = bundle;
      out.push_back(std::move(pg));
    }
  }
  return out;
}

namespace {

Check RouteRow(const Route& r, const std::string& other, bool yields,
               double gapMm, double limitMm, const glm::dvec3& at, bool inside,
               double deflectionMm, FieldLeaf::Bundle bundle) {
  Check c;
  c.name = "route_clearance";
  c.limit = limitMm;
  c.value = gapMm;
  c.where = at;
  c.status = gapMm + 1e-9 >= limitMm ? "pass" : "fail";
  c.note = (inside ? "the run passes through route '" + other + "'"
                   : "the run's surface is " + Fmt(gapMm) + " mm from route '" +
                         other + "''s") +
           " (centreline to centreline less both radii" +
           (deflectionMm > 0.01
                ? " and its " + Fmt(deflectionMm) + " mm off its samples"
                : std::string()) +
           "; " +
           (yields ? "it yields to '" + other + "', solved before it"
                   : "'" + other + "' yields to it") +
           "); the pair keeps " + Fmt(limitMm) + " mm clear" +
           (bundle == FieldLeaf::Bundle::Shares
                ? std::string(" outside the stretch the two share at a stop")
            : bundle == FieldLeaf::Bundle::NamedOnly
                ? "; `bundled_with` names the pair, but no stop of the two "
                  "stands together, so it is measured along its whole length "
                  "(a bundle is exempt only where it shares a clip or a stop)"
                : std::string());
  return c;
}

} // namespace

std::optional<Check> RouteClearanceCheck(const Route& r,
                                         const std::vector<PairGap>& pairs) {
  const PairGap* worst = nullptr;
  for (const PairGap& p : pairs) {
    if ((p.earlier != r.id && p.later != r.id) || !p.limitMm)
      continue;
    if (!worst || p.gap.gapMm - *p.limitMm < worst->gap.gapMm - *worst->limitMm)
      worst = &p;
  }
  if (worst == nullptr) {
    if (!r.clearanceMm)
      return std::nullopt;
    Check c;
    c.name = "route_clearance";
    c.status = "pass";
    c.limit = *r.clearanceMm;
    c.value = *r.clearanceMm + kClearanceHorizonMm;
    c.note = "no other route within " + Fmt(c.value) +
             " mm of the run's surface, which is as far as it looks";
    return c;
  }
  const bool later = worst->later == r.id;
  return RouteRow(r, later ? worst->earlierName : worst->laterName, later,
                  worst->gap.gapMm, *worst->limitMm, worst->gap.at,
                  worst->gap.inside, worst->gap.deflectionMm, worst->bundle);
}

Check RouteClearanceRow(const Route& r, const Field& field, const FieldGap& g) {
  const double horizon = *r.clearanceMm + kClearanceHorizonMm;
  if (!g.any) {
    Check c;
    c.name = "route_clearance";
    c.status = "pass";
    c.limit = *r.clearanceMm;
    c.value = horizon;
    c.note = "no route solved before it within " + Fmt(horizon) +
             " mm of the run's surface, which is as far as it looks";
    return c;
  }
  const FieldLeaf& l = field.Leaves()[g.leaf];
  const double pad = l.tube ? l.tube->padMm : 0.0;
  std::string other = l.path;
  if (other.rfind("route '", 0) == 0 && other.size() > 8)
    other = other.substr(7, other.size() - 8);
  return RouteRow(r, other, true, g.gapMm + pad, *r.clearanceMm + pad, g.at,
                  g.inside, g.deflectionMm, l.bundle);
}

Check ClearanceCheck(const Route& r, const FieldGap& g, double limitMm,
                     double horizonMm) {
  Check c;
  c.name = "clearance";
  c.limit = limitMm;
  if (!g.any) {
    c.status = "pass";
    c.value = horizonMm;
    c.note = "nothing within " + Fmt(horizonMm) +
             " mm of the run's surface, which is as far as it looks (without "
             "sag: the run is the shape the solve gives it, with no gravity)";
    return c;
  }
  c.value = g.gapMm;
  c.where = g.at;
  c.status = g.gapMm + 1e-9 >= limitMm ? "pass" : "fail";
  c.note = (g.inside ? "the run passes through '" + g.body + "'"
                     : "the run's surface is " + Fmt(g.gapMm) + " mm from '" +
                           g.body + "'") +
           (g.inside || g.deflectionMm > 0.01
                ? " (to its mesh, less its " + Fmt(g.deflectionMm) +
                      " mm deflection; without sag)"
                : std::string(" (to a plane of it, which its mesh holds "
                              "exactly; without sag)")) +
           "; the " + KindName(r.kind) + " keeps " + Fmt(limitMm) + " mm clear";
  return c;
}

} // namespace route
