// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/RouteMotion.h"

#include "core/Document.h"
#include "core/MeshCollide.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <map>

namespace route {

namespace {

std::string Fmt(double v) {
  char buf[32];
  std::snprintf(buf, sizeof buf, "%.4g", v);
  return buf;
}

void SetRigid(Occurrence& o, const glm::dmat4& w) {
  o.position = glm::dvec3(w[3]);
  o.orientation = glm::normalize(glm::quat_cast(glm::dmat3(w)));
  o.positionExpr = {};
}

// The shortest run's place in a chain: a route without segments, or one
// whose segments make no breakout.
bool IsChain(const Route& r) {
  if (r.segments.empty())
    return true;
  std::map<uint64_t, int> degree;
  for (const auto& [a, b] : r.segments) {
    degree[a]++;
    degree[b]++;
  }
  for (const auto& [id, d] : degree)
    if (d >= 3)
      return false;
  return true;
}

// How far the nodes' places have moved relative to each other between two
// resolutions of one route: the largest change of a distance between two
// nodes, or of a stop's axis against another node (as a distance at the
// run's scale). 0 when they moved as one body.
double RelativeMove(const Resolution& a, const Resolution& b) {
  double worst = 0.0;
  const size_t n = std::min(a.nodes.size(), b.nodes.size());
  for (size_t i = 0; i < n; i++)
    for (size_t j = i + 1; j < n; j++) {
      const glm::dvec3 da = a.nodes[j].at - a.nodes[i].at,
                       db = b.nodes[j].at - b.nodes[i].at;
      worst = std::max(worst, std::abs(glm::length(da) - glm::length(db)));
      if (a.nodes[i].stop)
        worst = std::max(worst, std::abs(glm::dot(a.nodes[i].z, da) -
                                         glm::dot(b.nodes[i].z, db)));
      if (a.nodes[j].stop)
        worst = std::max(worst, std::abs(glm::dot(a.nodes[j].z, da) -
                                         glm::dot(b.nodes[j].z, db)));
    }
  return worst;
}

} // namespace

AssemblyDocument PosedAt(const AssemblyDocument& asmDoc,
                         const motion::Sample& s) {
  AssemblyDocument p = asmDoc;
  for (const auto& [id, w] : s.worlds)
    if (Occurrence* o = p.FindById(id))
      SetRigid(*o, w);
  for (const motion::Sample::LeafWorld& l : s.leaves) {
    Occurrence* o = p.FindById(l.root);
    if (o == nullptr)
      continue;
    // A flexible placement keeps its moving occurrences' poses in its own
    // frame (InnerPose).
    const glm::dmat4 local = glm::inverse(o->Rigid()) * l.world;
    InnerPose ip;
    ip.occurrence = l.occurrence;
    ip.position = glm::dvec3(local[3]);
    ip.orientation = glm::normalize(glm::quat_cast(glm::dmat3(local)));
    bool set = false;
    for (InnerPose& q : o->innerPoses)
      if (q.occurrence == l.occurrence) {
        q = ip;
        set = true;
      }
    if (!set)
      o->innerPoses.push_back(ip);
  }
  return p;
}

Neighbours::Neighbours(const AssemblyDocument& asmDoc,
                       const assembly::PartResolver& parts,
                       const assembly::AssemblyResolver& assemblies,
                       const std::vector<std::vector<uint64_t>>& to) {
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
    for (const Body& b : inst.part->GetBodies()) {
      if (b.reference || !b.shape.IsValid())
        continue;
      Leaf l;
      l.path = inst.path;
      l.root = inst.rootOccurrenceId;
      l.inner = inst.innerIds;
      l.world = inst.world;
      l.inverse = glm::inverse(inst.world);
      l.shape = &b.shape;
      glm::dvec3 lo, hi;
      b.shape.GetBoundingBox(lo, hi);
      l.lo = glm::dvec3(std::numeric_limits<double>::infinity());
      l.hi = -l.lo;
      for (int k = 0; k < 8; k++) {
        const glm::dvec3 c((k & 1) ? hi.x : lo.x, (k & 2) ? hi.y : lo.y,
                           (k & 4) ? hi.z : lo.z);
        const glm::dvec3 w = glm::dvec3(inst.world * glm::dvec4(c, 1.0));
        l.lo = glm::min(l.lo, w);
        l.hi = glm::max(l.hi, w);
      }
      m_leaves.push_back(std::move(l));
    }
  }
}

Neighbours::Gap Neighbours::Clearance(const Route& r, const Solved& s,
                                      const Resolution& res, double horizonMm,
                                      std::vector<Gap>* nearest) const {
  Gap best;
  // The points measured: each branch's centreline at 2 mm at most, with
  // its tube's radius, outside every stop's stub (and a diameter) of it.
  struct Pt {
    glm::dvec3 p;
    double radius;
  };
  std::vector<Pt> pts;
  glm::dvec3 lo(std::numeric_limits<double>::infinity()), hi = -lo;
  double rMax = 0.0;
  for (const Solved::Branch& b : s.branches) {
    const double rad = 0.5 * b.diameterMm;
    rMax = std::max(rMax, rad);
    std::vector<std::pair<double, double>> skip; // arc-length intervals
    for (size_t k = 0; k < b.nodes.size() && k < b.nodeS.size(); k++)
      for (const ResolvedNode& n : res.nodes)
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
        const double sa = b.sampleS[i] + f * l;
        if (skipped(sa))
          continue;
        const glm::dvec3 p = a + f * (z - a);
        pts.push_back({p, rad});
        lo = glm::min(lo, p);
        hi = glm::max(hi, p);
      }
    }
    if (!b.samples.empty() && !skipped(b.sampleS.back())) {
      pts.push_back({b.samples.back(), rad});
      lo = glm::min(lo, b.samples.back());
      hi = glm::max(hi, b.samples.back());
    }
  }
  if (pts.empty())
    return best;
  // A stop's own part holds the run there: not a neighbour.
  std::vector<std::pair<uint64_t, std::vector<uint64_t>>> own;
  for (const RouteNode& n : r.nodes)
    if (n.kind == RouteNodeKind::Stop)
      own.push_back({n.at.occurrenceId, n.at.innerPath});
  const double reachOut = horizonMm + rMax;
  std::map<std::string, Gap> perBody;
  for (const Leaf& l : m_leaves) {
    if (l.lo.x > hi.x + reachOut || l.hi.x < lo.x - reachOut ||
        l.lo.y > hi.y + reachOut || l.hi.y < lo.y - reachOut ||
        l.lo.z > hi.z + reachOut || l.hi.z < lo.z - reachOut)
      continue;
    bool isOwn = false;
    for (const auto& [root, inner] : own)
      isOwn = isOwn || (root == l.root && inner == l.inner);
    if (isOwn)
      continue;
    if (!l.mesh)
      l.mesh = collide::Cached(*l.shape);
    if (!l.mesh || l.mesh->Empty())
      continue;
    const double defl = l.mesh->Deflection();
    Gap g;
    double bestHere = std::numeric_limits<double>::infinity();
    for (const Pt& pt : pts) {
      // points beyond the body's box by more than the horizon
      if (pt.p.x < l.lo.x - reachOut || pt.p.x > l.hi.x + reachOut ||
          pt.p.y < l.lo.y - reachOut || pt.p.y > l.hi.y + reachOut ||
          pt.p.z < l.lo.z - reachOut || pt.p.z > l.hi.z + reachOut)
        continue;
      const glm::dvec3 local = glm::dvec3(l.inverse * glm::dvec4(pt.p, 1.0));
      const double below = std::min(bestHere, horizonMm) + pt.radius + defl;
      const double d = l.mesh->DistanceTo(local, below);
      const bool inBox =
          local.x >= l.mesh->Min().x && local.x <= l.mesh->Max().x &&
          local.y >= l.mesh->Min().y && local.y <= l.mesh->Max().y &&
          local.z >= l.mesh->Min().z && local.z <= l.mesh->Max().z;
      const bool inside = inBox && l.mesh->Contains(local);
      if (!std::isfinite(d) && !inside)
        continue;
      const double gap = inside ? -(std::isfinite(d) ? d : 0.0) - pt.radius
                                : d - pt.radius - defl;
      if (gap < bestHere) {
        bestHere = gap;
        g.any = true;
        g.gapMm = gap;
        g.body = l.path;
        g.at = pt.p;
        g.inside = inside;
        g.deflectionMm = defl;
      }
    }
    if (!g.any)
      continue;
    auto it = perBody.find(l.path);
    if (it == perBody.end() || g.gapMm < it->second.gapMm)
      perBody[l.path] = g;
    if (!best.any || g.gapMm < best.gapMm)
      best = g;
  }
  if (nearest) {
    nearest->clear();
    for (const auto& [path, g] : perBody)
      nearest->push_back(g);
    std::sort(nearest->begin(), nearest->end(),
              [](const Gap& a, const Gap& b) { return a.gapMm < b.gapMm; });
    if (nearest->size() > 5)
      nearest->resize(5);
  }
  return best;
}

Check ClearanceCheck(const Route& r, const Neighbours::Gap& g, double limitMm,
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
           " (to its mesh, less its " + Fmt(g.deflectionMm) +
           " mm deflection; without sag); the " + KindName(r.kind) + " keeps " +
           Fmt(limitMm) + " mm clear";
  return c;
}

std::vector<RouteMotion> OverMotion(const MotionIn& in) {
  std::vector<RouteMotion> out(in.routes.size());
  const AssemblyDocument& asmDoc = *in.asmDoc;
  struct Per {
    std::optional<Section> section;
    Route held; // as built at every pose
    Resolution res0;
    double moveMax = 0.0;
    size_t moveAt = 0;
    bool chain = true;
    std::vector<std::optional<Check>> worst; // by check name order below
  };
  std::vector<Per> per(in.routes.size());
  bool anyClearance = false;
  for (size_t k = 0; k < in.routes.size(); k++) {
    const Route& r = *in.routes[k];
    RouteMotion& o = out[k];
    o.route = r.id;
    std::string why;
    per[k].section = ResolveSection(r, in.projectTypes, &why);
    if (!per[k].section) {
      o.error = why;
      continue;
    }
    // A run cut to a length is checked from that length, wherever its
    // parts stand now; one that is as long as it is built needs its build.
    if (!r.fixedLengthMm && (!r.error.empty() || !r.solved)) {
      o.error = "it does not build where its parts stand now, and it has "
                "no fixed length to hold over the study" +
                (r.error.empty() ? std::string() : ": " + r.error);
      continue;
    }
    per[k].res0 = Resolve(asmDoc, r, *per[k].section, in.parts, in.assemblies);
    if (!per[k].res0.error.empty()) {
      o.error = per[k].res0.error;
      continue;
    }
    Route held = r;
    per[k].chain = IsChain(r);
    if (r.kind == RouteKind::Rigid) {
      o.held = "bent";
      o.heldLengthMm = r.solved ? r.solved->lengthMm : 0.0;
    } else if (r.fixedLengthMm) {
      o.held = "fixed";
      o.heldLengthMm = *r.fixedLengthMm;
    } else if (per[k].chain) {
      // a hose is cut once: at every pose it is the length it has now
      o.held = "as cut";
      o.heldLengthMm = r.solved->lengthMm;
      held.fixedLengthMm = r.solved->lengthMm;
      held.slackPct.reset();
    } else {
      // a tree has no one cut length: each branch takes its slack again
      o.held = "slack";
      o.heldLengthMm = r.solved->lengthMm;
    }
    per[k].held = std::move(held);
    anyClearance = anyClearance || (in.clearance && r.clearanceMm);
  }
  const auto worse = [](const Check& a, const Check& b) {
    // whether a is the worse of two rows of one check
    if (a.status == "fail" && b.status != "fail")
      return true;
    if (b.status == "fail" && a.status != "fail")
      return false;
    if (a.name == "bend_radius" || a.name == "clearance") {
      const double va = a.value <= 0.0 && a.name == "bend_radius"
                            ? std::numeric_limits<double>::infinity()
                            : a.value;
      const double vb = b.value <= 0.0 && b.name == "bend_radius"
                            ? std::numeric_limits<double>::infinity()
                            : b.value;
      return va < vb;
    }
    return a.value > b.value; // clip_spacing: the longer
  };
  for (size_t si = 0; si < in.run->samples.size(); si++) {
    const motion::Sample& smp = in.run->samples[si];
    std::optional<AssemblyDocument> posed;
    std::optional<Neighbours> around;
    for (size_t k = 0; k < in.routes.size(); k++) {
      RouteMotion& o = out[k];
      if (!o.error.empty())
        continue;
      Per& p = per[k];
      const Route& r = *in.routes[k];
      PoseRow row;
      row.index = si;
      row.t = smp.t;
      row.driver = smp.value;
      if (!smp.solved) {
        row.error = "the study's sample did not solve: no pose to check";
        o.poses.push_back(row);
        continue;
      }
      if (!posed)
        posed = PosedAt(asmDoc, smp);
      const Resolution res =
          Resolve(*posed, p.held, *p.section, in.parts, in.assemblies);
      if (!res.error.empty()) {
        row.error = res.error;
        o.poses.push_back(row);
        continue;
      }
      const double mv = RelativeMove(p.res0, res);
      if (mv > p.moveMax) {
        p.moveMax = mv;
        p.moveAt = si;
      }
      std::string why;
      // the run taut here, and the shortest that keeps its radius
      if (r.kind != RouteKind::Rigid && p.chain) {
        Route taut = p.held;
        taut.fixedLengthMm.reset();
        taut.slackPct.reset();
        std::string tw;
        if (const auto t = Build(taut, *p.section, res, &tw)) {
          row.tautMm = t->tautMm;
          row.reachMm = t->reachMm;
        }
      }
      const auto built = Build(p.held, *p.section, res, &why);
      if (!built) {
        row.error = why;
        o.poses.push_back(row);
        continue;
      }
      row.built = true;
      row.lengthMm = built->lengthMm;
      row.minRadiusMm = built->minRadiusMm;
      std::vector<Check> rows;
      for (const Check& c : built->checks)
        if (c.name == "bend_radius" || c.name == "clip_spacing" ||
            c.name == "clip_off_straight")
          rows.push_back(c);
      if (in.clearance && r.clearanceMm) {
        if (!around)
          around.emplace(*posed, in.parts, in.assemblies, in.clearanceTo);
        const double horizon = *r.clearanceMm + kClearanceHorizonMm;
        const Neighbours::Gap g = around->Clearance(r, *built, res, horizon);
        rows.push_back(ClearanceCheck(r, g, *r.clearanceMm, horizon));
        if (g.any) {
          row.clearanceMm = g.gapMm;
          row.nearest = g.body;
        }
      }
      // the worst of each row so far, by name and node
      for (Check c : rows) {
        c.sample = static_cast<int>(si);
        bool placed = false;
        for (std::optional<Check>& w : p.worst)
          if (w && w->name == c.name && w->node == c.node) {
            if (worse(c, *w))
              w = c;
            placed = true;
          }
        if (!placed)
          p.worst.push_back(c);
      }
      o.poses.push_back(row);
    }
  }
  (void)anyClearance;
  // Each route's rows over the study.
  for (size_t k = 0; k < in.routes.size(); k++) {
    RouteMotion& o = out[k];
    if (!o.error.empty())
      continue;
    Per& p = per[k];
    const Route& r = *in.routes[k];
    o.moves = p.moveMax > 1e-6;
    for (const std::optional<Check>& w : p.worst)
      if (w)
        o.checks.push_back(*w);
    // fit does not change with the pose
    if (r.solved)
      for (const Check& c : r.solved->checks)
        if (c.name == "fit")
          o.checks.push_back(c);
    // poses where it did not build
    const PoseRow* firstFail = nullptr;
    size_t fails = 0;
    double reachMax = -1.0, reachMin = std::numeric_limits<double>::infinity();
    double tautMax = -1.0, tautMin = std::numeric_limits<double>::infinity();
    const PoseRow* reachAt = nullptr;
    for (const PoseRow& row : o.poses) {
      if (!row.built && row.error.rfind("does_not_reach", 0) != 0) {
        fails++;
        if (!firstFail)
          firstFail = &row;
      }
      if (row.reachMm > 0.0) {
        if (row.reachMm > reachMax) {
          reachMax = row.reachMm;
          reachAt = &row;
        }
        reachMin = std::min(reachMin, row.reachMm);
        tautMax = std::max(tautMax, row.tautMm);
        tautMin = std::min(tautMin, row.tautMm);
      }
    }
    if (firstFail) {
      Check c;
      c.name = "builds";
      c.status = "fail";
      c.value = static_cast<double>(fails);
      c.sample = static_cast<int>(firstFail->index);
      c.note = "it does not build at " + std::to_string(fails) + " of " +
               std::to_string(o.poses.size()) + " samples, first at sample " +
               std::to_string(firstFail->index) + ": " + firstFail->error;
      o.checks.push_back(c);
    }
    if (r.kind == RouteKind::Rigid) {
      Check c;
      c.name = "moves";
      c.value = p.moveMax;
      c.limit = 0.01;
      c.status = p.moveMax <= 0.01 ? "pass" : "fail";
      c.sample = o.moves ? static_cast<int>(p.moveAt) : -1;
      c.note = o.moves && c.status == "fail"
                   ? "its nodes move " + Fmt(p.moveMax) +
                         " mm relative to each other over the study, first "
                         "most at sample " +
                         std::to_string(p.moveAt) +
                         ": a hard line cannot follow that (a hose can)"
                   : std::string("its nodes keep their places relative to "
                                 "each other over the study");
      o.checks.push_back(c);
    } else if (p.chain && reachAt != nullptr) {
      Check reach;
      reach.name = "does_not_reach";
      reach.value = o.heldLengthMm;
      reach.limit = reachMax;
      reach.sample = static_cast<int>(reachAt->index);
      reach.status = o.heldLengthMm + 1e-6 >= reachMax ? "pass" : "fail";
      reach.note =
          "cut to " + Fmt(o.heldLengthMm) + " mm (" + o.held +
          "); the shortest run keeping its radius is at most " + Fmt(reachMax) +
          " mm, at sample " + std::to_string(reachAt->index) +
          (reach.status == "pass"
               ? std::string(": it reaches at every sample")
               : ": " + Fmt(reachMax - o.heldLengthMm) + " mm short there");
      o.checks.push_back(reach);
      Check lc;
      lc.name = "length_change";
      lc.value = reachMax - reachMin;
      lc.limit = o.heldLengthMm;
      lc.status = reach.status;
      lc.sample = reach.sample;
      lc.note = "over the study the shortest run keeping its radius is " +
                Fmt(reachMin) + " to " + Fmt(reachMax) +
                " mm (the run that bends least " + Fmt(tautMin) + " to " +
                Fmt(tautMax) + " mm); it is cut to " + Fmt(o.heldLengthMm) +
                " mm";
      o.checks.push_back(lc);
    } else if (!p.chain) {
      Check lc;
      lc.name = "length_change";
      lc.status = "unchecked";
      lc.note = "a tree has no one cut length: each branch takes its "
                "slack again at every sample";
      o.checks.push_back(lc);
    }
  }
  return out;
}

} // namespace route
