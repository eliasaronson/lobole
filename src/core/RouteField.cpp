// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/RouteField.h"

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

bool LeafBefore(const FieldLeaf& a, const FieldLeaf& b) {
  return std::tie(a.path, a.root, a.inner, a.body) <
         std::tie(b.path, b.root, b.inner, b.body);
}

} // namespace

Field::Field(std::vector<FieldLeaf> leaves) : m_leaves(std::move(leaves)) {
  std::stable_sort(m_leaves.begin(), m_leaves.end(), LeafBefore);
}

std::vector<char> Field::Own(const Route& r) const {
  std::vector<char> own(m_leaves.size(), 0);
  for (const RouteNode& n : r.nodes)
    if (n.kind == RouteNodeKind::Stop)
      for (size_t i = 0; i < m_leaves.size(); i++)
        if (m_leaves[i].root == n.at.occurrenceId &&
            m_leaves[i].inner == n.at.innerPath)
          own[i] = 1;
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

namespace {

// Which probes of `pts` a run through its opening in leaf `l` is not
// measured against `l` at: the stretches whose centreline is inside the
// panel, each widened along the run by (r + horizon) / sin(angle to the
// face) -- the reach within which the tube's surface comes nearer the
// face's plane than the clearance only because it is passing through the
// hole there. Beyond it, the panel is measured as any body is.
std::vector<char> Crossed(const FieldLeaf& l, const std::vector<Probe>& pts,
                          double horizonMm) {
  std::vector<char> skip(pts.size(), 0);
  std::vector<char> inside(pts.size(), 0);
  std::vector<double> arc(pts.size(), 0.0);
  bool any = false;
  for (size_t i = 0; i < pts.size(); i++) {
    if (i > 0)
      arc[i] = arc[i - 1] + glm::length(pts[i].p - pts[i - 1].p);
    const glm::dvec3& q = pts[i].p;
    if (q.x < l.box.lo.x || q.x > l.box.hi.x || q.y < l.box.lo.y ||
        q.y > l.box.hi.y || q.z < l.box.lo.z || q.z > l.box.hi.z)
      continue;
    const glm::dvec3 local = glm::dvec3(l.inverse * glm::dvec4(pts[i].p, 1.0));
    inside[i] = l.mesh->Contains(local) ? 1 : 0;
    any = any || inside[i];
  }
  if (!any)
    return skip;
  for (size_t i = 0; i < pts.size();) {
    if (!inside[i]) {
      i++;
      continue;
    }
    size_t j = i;
    while (j + 1 < pts.size() && inside[j + 1])
      j++;
    // The run's direction across the stretch, and the face's normal at its
    // middle: the nearest surface from inside the wall.
    const size_t a = i > 0 ? i - 1 : i, b = j + 1 < pts.size() ? j + 1 : j;
    glm::dvec3 dir = pts[b].p - pts[a].p;
    const size_t m = (i + j) / 2;
    const glm::dvec3 local = glm::dvec3(l.inverse * glm::dvec4(pts[m].p, 1.0));
    const collide::Mesh::PointHit c = l.mesh->ClosestTo(local);
    double sinA = 1.0;
    if (c.found && glm::length(dir) > 1e-9) {
      glm::dvec3 n = glm::dmat3(l.world) * (local - c.point);
      if (glm::length(n) > 1e-9)
        sinA = std::abs(glm::dot(glm::normalize(dir), glm::normalize(n)));
    }
    const double reach = (pts[m].radius + horizonMm) / std::max(sinA, 0.1);
    // Probes are at most a couple of millimetres apart: a step either side.
    const double step =
        std::max(a < i ? arc[i] - arc[a] : 0.0, b > j ? arc[b] - arc[j] : 0.0);
    const double lo = arc[i] - reach - step, hi = arc[j] + reach + step;
    for (size_t k = 0; k < pts.size(); k++)
      if (arc[k] >= lo && arc[k] <= hi)
        skip[k] = 1;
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
  for (const Probe& pt : pts) {
    run.Add(pt.p);
    rMax = std::max(rMax, pt.radius);
  }
  const double reachOut = horizonMm + rMax;
  const Box within = run.Grown(reachOut);
  for (size_t li = 0; li < m_leaves.size(); li++) {
    const FieldLeaf& l = m_leaves[li];
    const char mark = li < own.size() ? own[li] : 0;
    if (mark == 1 || !l.box.Meets(within) || !l.mesh || l.mesh->Empty())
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

FieldGap Field::Gap(const glm::dvec3& point, double radius, double horizonMm,
                    const std::vector<char>& own) const {
  return Least({Probe{point, radius}}, horizonMm, own);
}

glm::dvec3 Field::Away(size_t leaf, const glm::dvec3& point) const {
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
      if (skipped(b.sampleS[i] + f * l))
        continue;
      pts.push_back({a + f * (z - a), rad});
      if (arc)
        arc->push_back(b.sampleS[i] + f * l);
    }
  }
  if (!b.samples.empty() && !skipped(b.sampleS.back())) {
    pts.push_back({b.samples.back(), rad});
    if (arc)
      arc->push_back(b.sampleS.back());
  }
  return pts;
}

FieldGap Field::Worst(const Route& r, const Solved& s,
                      const std::vector<ResolvedNode>& nodes, double horizonMm,
                      std::vector<FieldGap>* nearest) const {
  std::vector<Probe> pts;
  for (const Solved::Branch& b : s.branches) {
    std::vector<Probe> more = BranchProbes(b, nodes);
    pts.insert(pts.end(), more.begin(), more.end());
  }
  std::vector<FieldGap> perLeaf;
  const FieldGap best =
      Least(pts, horizonMm, Own(r), nearest ? &perLeaf : nullptr);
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
    if (!inst.visible || inst.part == nullptr ||
        inst.part->RouteOwnerOf().IsSet() || !under(inst))
      continue;
    // A panel the assembly cuts openings in is measured as it is before
    // them: a run through its opening never depends on the cut
    // (docs/assemblies/routing.md#a-route-through-its-opening).
    const std::vector<Body>* input = &inst.part->GetBodies();
    uint64_t content = inst.part->TipChainHash();
    for (size_t k = 0; k < inst.part->FeatureCount(); k++)
      if (dynamic_cast<const OpeningFeature*>(inst.part->GetFeature(k))) {
        if (k > 0)
          if (const std::vector<Body>* before =
                  inst.part->CachedBodiesAfter(k - 1)) {
            input = before;
            content = inst.part->ChainHashAt(k - 1);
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
      l.leaf.world = inst.world;
      l.shape = &b.shape;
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

std::shared_ptr<const Field> Leaves::Take(const Reach& reads) const {
  const ReachTest test(reads);
  std::vector<const CADShape*> shapes;
  for (const L& l : m_leaves)
    if (test.Meets(l.leaf.box))
      shapes.push_back(l.shape);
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
