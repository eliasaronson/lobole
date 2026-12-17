// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/RouteSites.h"

#include "core/Angles.h"
#include "core/MeshCollide.h"
#include "core/Parallel.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <format>
#include <iterator>
#include <map>
#include <set>
#include <tuple>

namespace route {

namespace {

std::atomic<uint64_t> g_clearanceTests{0};
std::atomic<uint64_t> g_overlapWalks{0};

// A seat touches its surface within a joint's touch (attach::kJointTouchMm):
// what add_mate {joint} accepts as touching.
constexpr double kSeatTouchMm = 0.1;

std::string Mm(double v) { return std::format("{:.1f} mm", v); }

// A point of a branch and the run's direction there, at arc length `s`.
struct Along {
  glm::dvec3 p{0.0}, t{0.0, 0.0, 1.0};
};
Along At(const Solved::Branch& b, double s) {
  Along out;
  const auto& S = b.sampleS;
  if (b.samples.size() < 2)
    return out;
  size_t i =
      static_cast<size_t>(std::upper_bound(S.begin(), S.end(), s) - S.begin());
  i = std::clamp<size_t>(i, 1, S.size() - 1) - 1;
  const double len = S[i + 1] - S[i];
  const double f = len > 0.0 ? std::clamp((s - S[i]) / len, 0.0, 1.0) : 0.0;
  out.p = b.samples[i] + f * (b.samples[i + 1] - b.samples[i]);
  const glm::dvec3 d = b.samples[i + 1] - b.samples[i];
  const double dl = glm::length(d);
  if (dl > 0.0)
    out.t = d / dl;
  return out;
}

// The most the run turns from its direction at `s` within `half` of it.
double TurnDeg(const Solved::Branch& b, double s, double half) {
  const glm::dvec3 t0 = At(b, s).t;
  double worst = 0.0;
  for (size_t i = 0; i + 1 < b.samples.size(); i++) {
    if (b.sampleS[i + 1] < s - half || b.sampleS[i] > s + half)
      continue;
    const glm::dvec3 d = b.samples[i + 1] - b.samples[i];
    const double l = glm::length(d);
    if (l <= 0.0)
      continue;
    worst =
        std::max(worst, std::acos(std::clamp(glm::dot(t0, d / l), -1.0, 1.0)));
  }
  return angles::ToDegrees(worst);
}

const ResolvedNode* NodeById(const std::vector<ResolvedNode>& nodes,
                             uint64_t id) {
  for (const ResolvedNode& n : nodes)
    if (n.id == id)
      return &n;
  return nullptr;
}

struct Hold {
  double s = 0.0;
  uint64_t node = 0;
  bool stop = false; // else a breakout: half the spacing either side of it
  bool free = false; // a chain's via end: nothing to hold
};

} // namespace

// The clip's frame at a site: its bore's origin at `origin`, Z along `t`,
// its seat toward -`n` (square to `t`).
glm::dmat4 ClipBoreFrame(const ClipShape& clip, const glm::dvec3& origin,
                         const glm::dvec3& t, const glm::dvec3& n) {
  glm::dvec3 m = -n - glm::dot(-n, t) * t;
  const double ml = glm::length(m);
  if (ml < 1e-12) {
    m = std::abs(t.z) < 0.9 ? glm::cross(t, glm::dvec3(0, 0, 1))
                            : glm::cross(t, glm::dvec3(1, 0, 0));
    m = glm::normalize(m);
  } else {
    m /= ml;
  }
  const glm::dvec3 d =
      glm::normalize(clip.seatDir - clip.seatDir.z * glm::dvec3(0, 0, 1));
  const glm::dvec3 zb(0, 0, 1);
  // bore frame basis [d, z x d, z] onto world [m, t x m, t]
  glm::dmat3 from(d, glm::cross(zb, d), zb);
  glm::dmat3 to(m, glm::cross(t, m), t);
  const glm::dmat3 R = to * glm::transpose(from);
  glm::dmat4 out(R);
  out[3] = glm::dvec4(origin, 1.0);
  return out;
}

glm::dvec3 ClipAxis(const Route& r, const glm::dvec3& t, const glm::dvec3& n) {
  if (r.kind == RouteKind::Rigid)
    return t;
  const glm::dvec3 s = t - glm::dot(t, n) * n;
  return glm::length(s) > 1e-9 ? glm::normalize(s) : t;
}

glm::dmat4 SpacerFootFrame(const Route& r, const ClipShape& clip,
                           const SpacerShape& spacer, const glm::dvec3& foot,
                           const glm::dvec3& t, const glm::dvec3& n) {
  const glm::dvec3 ax = ClipAxis(r, t, n);
  glm::dvec3 ns = n - glm::dot(n, ax) * ax;
  ns = glm::length(ns) > 1e-9 ? glm::normalize(ns) : n;
  glm::dvec3 x = ax - glm::dot(ax, ns) * ns;
  x = glm::length(x) > 1e-9
          ? glm::normalize(x)
          : glm::normalize(glm::cross(n, std::abs(n.z) < 0.9
                                             ? glm::dvec3(0, 0, 1)
                                             : glm::dvec3(1, 0, 0)));
  const double lift = clip.reachMm + spacer.heightMm;
  glm::dmat4 w(1.0);
  w[0] = glm::dvec4(x, 0.0);
  w[1] = glm::dvec4(glm::cross(ns, x), 0.0);
  w[2] = glm::dvec4(ns, 0.0);
  w[3] = glm::dvec4(foot + n * lift - ns * lift, 1.0);
  return w;
}

double ClipPlayDeg(const ClipShape& clip, double odMm) {
  const double bore = clip.boreMm > 0.0 ? clip.boreMm : odMm;
  const double play =
      clip.widthMm > 0.0 && bore > odMm
          ? angles::ToDegrees(std::atan((bore - odMm) / clip.widthMm))
          : 0.0;
  return std::max(kSquareDeg, play);
}

namespace {

// The run's diameter on branch `bi`: a loom's branch is the bundle of the
// wires through it, thinner than the route's whole section.
double BranchOd(const SitesIn& in, size_t bi) {
  const Solved::Branch& b = in.solved->branches[bi];
  return b.diameterMm > 0.0 ? b.diameterMm : in.solved->section.odMm;
}

// The body-free rules at arc length `s` of branch `bi`: "" when a clip may
// sit there, else the rule, with `why`.
std::string RunRule(const SitesIn& in, size_t bi, double s, double playDeg,
                    std::string* why) {
  const Solved::Branch& b = in.solved->branches[bi];
  const double half = 0.5 * in.clip.widthMm;
  const double od = BranchOd(in, bi);
  if (in.clip.boreMm > 0.0 && in.clip.boreMm + 1e-9 < od) {
    *why = "the clip's " + Mm(in.clip.boreMm) + " bore does not pass the " +
           Mm(od) + " run here";
    return "fit";
  }
  for (size_t i = 0; i < b.nodes.size(); i++) {
    const ResolvedNode* n = NodeById(*in.nodes, b.nodes[i]);
    if (n == nullptr || !n->stop)
      continue;
    const double stub = n->stubMm.value_or(1.5 * od);
    if (std::abs(s - b.nodeS[i]) < stub + half) {
      *why = "within the stub of " + n->label + " (" + Mm(stub) +
             " and half the clip's width)";
      return "stub";
    }
  }
  const double turn = TurnDeg(b, s, half);
  if (turn > playDeg) {
    if (in.route->kind == RouteKind::Rigid) {
      *why = std::format("on a bend of the line: the run turns {:.1f} degrees "
                         "under the clip, and a hard line's clip sits on a "
                         "straight",
                         turn);
      return "bend";
    }
    *why = std::format("the run turns {:.1f} degrees over the clip's {} width, "
                       "more than the {:.1f} its bore allows",
                       turn, Mm(in.clip.widthMm), playDeg);
    return "turn";
  }
  return "";
}

// Whether the clip's mesh, placed by `xf`, may come nearer body `k` than
// `below`, which is lowered to a distance they do come to (a hair over it),
// so that Mesh::Closest looks for little more than the answer. The walk
// over two trees of boxes tells little of a frame of long slivers: asked
// first at the clip's middle, most bodies are out of reach of all of it, and
// the rest are brought near by going from the nearest point of the one to
// the nearest of the other a few times.
bool NearerThan(const collide::Mesh& clip, const glm::dmat4& xf,
                const FieldLeaf& k, double& below) {
  const glm::dvec3 mid = 0.5 * (clip.Min() + clip.Max());
  const double half = 0.5 * glm::length(clip.Max() - clip.Min());
  const glm::dmat4 toBody = k.inverse * xf;
  const glm::dmat4 toClip = glm::inverse(toBody);
  const auto map = [](const glm::dmat4& m, const glm::dvec3& p) {
    return glm::dvec3(m * glm::dvec4(p, 1.0));
  };
  collide::Mesh::PointHit at =
      k.mesh->ClosestTo(map(toBody, mid), half + below + 1e-3);
  if (!at.found)
    return false;
  for (int i = 0; i < 4; i++) {
    // (each a distance the two attain, less than the last)
    const collide::Mesh::PointHit on = clip.ClosestTo(map(toClip, at.point));
    if (!on.found)
      break;
    below = std::min(below, on.distance * (1.0 + 1e-9) + 1e-6);
    at = k.mesh->ClosestTo(map(toBody, on.point), on.distance + 1e-6);
    if (!at.found || at.distance > on.distance - 1e-3)
      break;
    below = std::min(below, at.distance * (1.0 + 1e-9) + 1e-6);
  }
  return true;
}

// The candidate on leaf `li` at arc length `s`, judged. `rule` empty when it
// is one; `found` false when the leaf has no surface within the search.
SiteCandidate Judge(const SitesIn& in, size_t bi, double s, size_t li,
                    double playDeg, bool* found) {
  SiteCandidate c;
  c.branch = bi;
  c.sMm = s;
  const Solved::Branch& b = in.solved->branches[bi];
  const Along a = At(b, s);
  c.at = a.p;
  c.direction = a.t;
  const FieldLeaf& leaf = in.on->Leaves()[li];
  c.leaf = li;
  c.on = leaf.path;
  c.onRoot = leaf.root;
  c.onInner = leaf.inner;
  c.onBody = leaf.body;
  *found = false;
  if (!leaf.mesh)
    return c;
  const double search = in.clip.reachMm + in.maxStandOffMm + kSeatTouchMm;
  const glm::dvec3 local = glm::dvec3(leaf.inverse * glm::dvec4(a.p, 1.0));
  const collide::Mesh::PointHit hit = leaf.mesh->ClosestTo(local, search);
  if (!hit.found)
    return c;
  *found = true;
  c.foot = glm::dvec3(leaf.world * glm::dvec4(hit.point, 1.0));
  c.offsetMm = hit.distance;
  const glm::dvec3 out = a.p - c.foot;
  c.normal = c.offsetMm > 1e-12
                 ? out / c.offsetMm
                 : glm::normalize(
                       glm::dvec3(leaf.world * glm::dvec4(hit.normal, 0.0)));
  c.boreFrame =
      ClipBoreFrame(in.clip, a.p, ClipAxis(*in.route, a.t, c.normal), c.normal);
  std::string why;
  if (const std::string r = RunRule(in, bi, s, playDeg, &why); !r.empty()) {
    c.rule = r;
    c.rejected = why;
    return c;
  }
  if (leaf.mesh->Contains(local)) {
    c.rule = "inside";
    c.rejected = "the run passes inside '" + leaf.path + "' here";
    return c;
  }
  if (hit.crease) {
    c.rule = "edge";
    c.rejected = "the nearest surface of '" + leaf.path +
                 "' is an edge or corner, not a face a seat stands on";
    return c;
  }
  const double sq = std::abs(glm::dot(c.normal, a.t));
  const double sqDeg =
      90.0 - angles::ToDegrees(std::acos(std::clamp(sq, 0.0, 1.0)));
  if (sqDeg > playDeg) {
    c.rule = "square";
    c.rejected =
        std::format("the surface of '{}' here faces {:.1f} degrees off "
                    "square to the run (the clip allows {:.1f})",
                    leaf.path, sqDeg, playDeg);
    return c;
  }
  const double tol = std::max(kSeatTouchMm, leaf.mesh->Deflection());
  if (c.offsetMm < in.clip.reachMm - tol) {
    c.rule = "too_near";
    c.rejected = "the surface of '" + leaf.path + "' is " + Mm(c.offsetMm) +
                 " from the run's axis, nearer than the clip's reach of " +
                 Mm(in.clip.reachMm) + ": the clip would stand in it";
    return c;
  }
  if (c.offsetMm > in.clip.reachMm + tol) {
    c.standOffMm = c.offsetMm - in.clip.reachMm;
    if (c.standOffMm > in.maxStandOffMm + tol) {
      c.rule = "too_far";
      c.rejected = "the surface of '" + leaf.path + "' is " + Mm(c.offsetMm) +
                   " from the run's axis: a stand-off of " + Mm(c.standOffMm) +
                   ", more than the " + Mm(in.maxStandOffMm) + " allowed";
      return c;
    }
    if (in.spacer && std::abs(c.standOffMm - in.spacer->heightMm) >
                         0.5 * in.solved->section.odMm) {
      c.rule = "spacer";
      c.rejected = "the run stands " + Mm(c.standOffMm) + " off '" + leaf.path +
                   "', and the spacer is " + Mm(in.spacer->heightMm) +
                   " thick: the clip on it would hold the run " +
                   Mm(std::abs(c.standOffMm - in.spacer->heightMm)) +
                   " off where it passes";
      return c;
    }
  } else {
    // seated: the bore stands the clip's reach off the surface, on it
    c.boreFrame = ClipBoreFrame(in.clip, c.foot + c.normal * in.clip.reachMm,
                                ClipAxis(*in.route, a.t, c.normal), c.normal);
  }
  if (in.clip.mesh && in.keepClear) {
    const glm::dmat4 xf = c.boreFrame * in.clip.meshToBore;
    Box box;
    for (int k = 0; k < 8; k++) {
      const glm::dvec3 corner(
          (k & 1) ? in.clip.mesh->Max().x : in.clip.mesh->Min().x,
          (k & 2) ? in.clip.mesh->Max().y : in.clip.mesh->Min().y,
          (k & 4) ? in.clip.mesh->Max().z : in.clip.mesh->Min().z);
      box.Add(glm::dvec3(xf * glm::dvec4(corner, 1.0)));
    }
    const double horizon = in.clip.widthMm + in.clip.reachMm;
    const Box around = box.Grown(horizon);
    const std::vector<FieldLeaf>& leaves = in.keepClear->Leaves();
    std::vector<std::pair<double, size_t>> close; // its box's gap, the leaf
    for (size_t i = 0; i < leaves.size(); i++) {
      const FieldLeaf& k = leaves[i];
      if (!k.mesh || !k.box.Meets(around))
        continue;
      if (k.root == leaf.root && k.inner == leaf.inner && k.body == leaf.body)
        continue; // the surface it sits on
      close.push_back(
          {glm::length(glm::max(glm::max(k.box.lo - box.hi, box.lo - k.box.hi),
                                glm::dvec3(0.0))),
           i});
    }
    // The first body it runs into, or the nearest (the first of several as
    // near). Distances first, the bodies whose boxes are nearest first, each
    // looked for only a hair past the least so far. A least above 0 says no
    // triangles cross, and what is left of the overlap is whether one body
    // is inside the other: the walk that asks it all was a third of a
    // loom's search (docs/assemblies/routing.md#clip-sites).
    std::vector<std::pair<double, size_t>> byGap = close;
    std::stable_sort(
        byGap.begin(), byGap.end(),
        [](const auto& x, const auto& y) { return x.first < y.first; });
    double least = std::numeric_limits<double>::infinity();
    size_t of = SIZE_MAX;
    for (const auto& [gap, i] : byGap) {
      double below = std::min(horizon, least * (1.0 + 1e-9) + 1e-9);
      if (gap > below + 1e-3) // a mesh is a float's rounding off its box
        break;
      if (!NearerThan(*in.clip.mesh, xf, leaves[i], below))
        continue;
      g_clearanceTests.fetch_add(1, std::memory_order_relaxed);
      const double d =
          in.clip.mesh->Closest(xf, *leaves[i].mesh, leaves[i].world, below)
              .distance;
      if (std::isfinite(d) && (d < least || (d == least && i < of))) {
        least = d;
        of = i;
      }
    }
    for (const auto& [gap, i] : close) {
      const FieldLeaf& k = leaves[i];
      if (least <= 0.0)
        g_overlapWalks.fetch_add(1, std::memory_order_relaxed);
      if (least > 0.0 ? in.clip.mesh->OneInsideOther(xf, *k.mesh, k.world)
                      : in.clip.mesh->Overlaps(xf, *k.mesh, k.world)) {
        least = -1.0;
        of = i;
        break;
      }
    }
    if (of != SIZE_MAX)
      c.clearOf = leaves[of].path;
    if (std::isfinite(least)) {
      c.clearanceMm = std::max(least, 0.0);
      if (least < 0.0) {
        c.rule = "clearance";
        c.rejected = "the clip would run into '" + c.clearOf + "'";
        return c;
      }
    }
  }
  if (in.spacer && in.spacer->mesh && in.keepClear && c.standOffMm > 0.0) {
    const glm::dmat4 xf =
        SpacerFootFrame(*in.route, in.clip, *in.spacer, c.foot, a.t, c.normal) *
        in.spacer->meshToFoot;
    for (const FieldLeaf& k : in.keepClear->Leaves()) {
      if (!k.mesh ||
          (k.root == leaf.root && k.inner == leaf.inner && k.body == leaf.body))
        continue; // the surface its foot stands on
      if (in.spacer->mesh->Overlaps(xf, *k.mesh, k.world)) {
        c.rule = "spacer";
        c.rejected = "the spacer under the clip would run into '" + k.path +
                     "' on its way from '" + leaf.path + "'";
        return c;
      }
    }
  }
  return c;
}

bool Better(const SiteCandidate& a, const SiteCandidate& b, double mid) {
  const bool sa = a.standOffMm <= 0.0, sb = b.standOffMm <= 0.0;
  if (sa != sb)
    return sa;
  const double da = std::abs(a.sMm - mid), db = std::abs(b.sMm - mid);
  if (da != db)
    return da < db;
  return a.on < b.on;
}

} // namespace

uint64_t ClipOverlapWalks() {
  return g_overlapWalks.load(std::memory_order_relaxed);
}

uint64_t ClipClearanceTests() {
  return g_clearanceTests.load(std::memory_order_relaxed);
}

SiteCandidate SiteAt(const SitesIn& in, const glm::dvec3& point, size_t leaf,
                     bool* found) {
  *found = false;
  SiteCandidate best;
  if (!in.solved || !in.on || leaf >= in.on->Leaves().size())
    return best;
  double bestD = std::numeric_limits<double>::infinity();
  size_t bi = 0;
  double s = 0.0;
  for (size_t k = 0; k < in.solved->branches.size(); k++) {
    double d = 0.0;
    const double sk = NearestArcLength(in.solved->branches[k], point, &d);
    if (d < bestD) {
      bestD = d;
      bi = k;
      s = sk;
    }
  }
  if (!std::isfinite(bestD))
    return best;
  return Judge(in, bi, s, leaf, ClipPlayDeg(in.clip, BranchOd(in, bi)), found);
}

Sites FindClipSites(const SitesIn& in) {
  Sites out;
  out.spacingMm = in.spacingMm;
  if (in.route == nullptr || in.solved == nullptr || in.nodes == nullptr) {
    out.error = "the route has no solved run to search along";
    return out;
  }
  if (!(in.spacingMm > 0.0)) {
    out.error = "no spacing: give spacing_mm, or set the route's "
                "max_unsupported_mm";
    return out;
  }
  if (!(in.clip.reachMm > 0.0) || !(in.clip.widthMm > 0.0)) {
    out.error = "the clip's reach and width are above 0";
    return out;
  }
  if (in.on == nullptr) {
    out.error = "no bodies to fix a clip to";
    return out;
  }
  const double S = in.spacingMm;
  out.stepMm = 0.5 * in.clip.widthMm;
  out.playDeg = ClipPlayDeg(in.clip, in.solved->section.odMm);

  // Which nodes end more than one branch: the breakouts.
  std::map<uint64_t, int> ends;
  for (const Solved::Branch& b : in.solved->branches)
    if (!b.nodes.empty()) {
      ends[b.nodes.front()]++;
      ends[b.nodes.back()]++;
    }
  const bool tree = in.solved->branches.size() > 1;
  if (tree && (in.from || in.to)) {
    out.error = "`from` and `to` bound the search along a chain; a tree's is "
                "searched whole";
    return out;
  }

  // One branch's supports. `reach`: how far from a breakout the nearest hold
  // on each branch of it may be -- half the spacing, unless a branch beyond
  // it is bridged.
  struct Searched {
    std::vector<SiteWindow> supports;
    std::vector<SiteCandidate> rejected;
    double longestMm = 0.0;
    size_t broken = 0; // stretches no choice of sites keeps
  };
  using Reach = std::map<uint64_t, double>;
  const auto search = [&](size_t bi, const Reach& reach) {
    Searched got;
    const Solved::Branch& b = in.solved->branches[bi];
    if (b.nodes.size() < 2 || b.samples.size() < 2)
      return got;
    // the play the bore leaves this branch's bundle
    const double playDeg = ClipPlayDeg(in.clip, BranchOd(in, bi));
    std::vector<Hold> holds;
    for (size_t i = 0; i < b.nodes.size(); i++) {
      const ResolvedNode* n = NodeById(*in.nodes, b.nodes[i]);
      const bool end = i == 0 || i + 1 == b.nodes.size();
      if (n != nullptr && n->stop)
        holds.push_back({b.nodeS[i], n->id, true, false});
      else if (end)
        holds.push_back({b.nodeS[i], b.nodes[i], false, ends[b.nodes[i]] < 2});
    }
    double lo = 0.0, hi = b.lengthMm > 0.0 ? b.lengthMm : b.sampleS.back();
    if (in.from || in.to) {
      for (size_t i = 0; i < b.nodes.size(); i++) {
        if (in.from && b.nodes[i] == *in.from)
          lo = b.nodeS[i];
        if (in.to && b.nodes[i] == *in.to)
          hi = b.nodeS[i];
      }
      if (lo > hi)
        std::swap(lo, hi);
    }
    for (size_t h = 0; h + 1 < holds.size(); h++) {
      const Hold& A = holds[h];
      const Hold& B = holds[h + 1];
      if (A.free || B.free)
        continue; // a via end holds nothing, and asks nothing
      if (B.s <= lo + 1e-9 || A.s >= hi - 1e-9)
        continue;
      const double L = B.s - A.s;
      const auto within = [&](const Hold& at) {
        const auto r = reach.find(at.node);
        return at.stop ? S : r != reach.end() ? r->second : 0.5 * S;
      };
      const double la = within(A), lb = within(B);
      int k = 0;
      if (L > la + lb - S + 1e-9)
        k = std::max(1,
                     static_cast<int>(std::ceil((L - la - lb) / S - 1e-9)) + 1);
      if (k == 0) {
        got.longestMm = std::max(got.longestMm, L);
        continue;
      }
      const size_t first = got.supports.size();
      for (int i = 1; i <= k; i++) {
        SiteWindow w;
        w.branch = bi;
        w.fromNode = A.node;
        w.toNode = B.node;
        w.loMm = std::max(A.s, B.s - lb - (k - i) * S);
        w.hiMm = std::min(B.s, A.s + la + (i - 1) * S);
        const double mid = 0.5 * (w.loMm + w.hiMm);
        const int n = std::max(
            1, static_cast<int>(std::ceil((w.hiMm - w.loMm) / out.stepMm)));
        double nearest = std::numeric_limits<double>::infinity();
        std::string nearestWhy;
        // Every place of the window on every body, judged side by side:
        // Judge reads only the field's meshes and the solved run (both
        // immutable), and the clip's clearance against what lies about each
        // place is most of a search's time -- a loom's took 24-80 s on one
        // thread. Gathered in (place, body) order, as one thread visits
        // them, so the answer is the same to the bit.
        const size_t nLeaves = in.on->Leaves().size();
        struct Judged {
          SiteCandidate c;
          bool found = false;
        };
        std::vector<Judged> judged(static_cast<size_t>(n + 1) * nLeaves);
        parallel::For(judged.size(), [&](size_t k) {
          const size_t j = k / nLeaves, li = k % nLeaves;
          const double s = w.loMm + (w.hiMm - w.loMm) * static_cast<int>(j) / n;
          judged[k].c = Judge(in, bi, s, li, playDeg, &judged[k].found);
        });
        for (int j = 0; j <= n; j++) {
          const double s = w.loMm + (w.hiMm - w.loMm) * j / n;
          bool anyBody = false;
          std::string runWhy;
          const std::string runRule = RunRule(in, bi, s, playDeg, &runWhy);
          for (size_t li = 0; li < nLeaves; li++) {
            Judged& here = judged[static_cast<size_t>(j) * nLeaves + li];
            if (!here.found)
              continue;
            SiteCandidate c = std::move(here.c);
            anyBody = true;
            if (c.offsetMm < nearest) {
              nearest = c.offsetMm;
              w.nearestBody = c.on;
              w.nearestMm = c.offsetMm;
              nearestWhy = c.rejected;
            }
            if (c.rule.empty())
              w.candidates.push_back(std::move(c));
            else
              got.rejected.push_back(std::move(c));
          }
          if (!anyBody && !runRule.empty()) {
            SiteCandidate c;
            c.branch = bi;
            c.sMm = s;
            const Along a = At(b, s);
            c.at = a.p;
            c.direction = a.t;
            c.rule = runRule;
            c.rejected = runWhy;
            got.rejected.push_back(std::move(c));
          }
        }
        if (in.overMotion)
          parallel::For(w.candidates.size(), [&](size_t ci) {
            SiteCandidate& c = w.candidates[ci];
            int sample = -1;
            const std::string why = in.overMotion(c, &sample);
            c.checkedOverMotion = true;
            if (!why.empty()) {
              c.rule = "motion";
              c.rejected = why;
              c.sample = sample;
            }
          });
        std::vector<SiteCandidate> keep;
        std::string motionWhy;
        for (SiteCandidate& c : w.candidates) {
          if (c.rule == "motion" && motionWhy.empty())
            motionWhy = "on '" + c.on + "', " + c.rejected;
          (c.rule.empty() ? keep : got.rejected).push_back(std::move(c));
        }
        if (keep.empty() && !motionWhy.empty())
          nearestWhy = motionWhy;
        w.candidates = std::move(keep);
        std::sort(w.candidates.begin(), w.candidates.end(),
                  [&](const SiteCandidate& x, const SiteCandidate& y) {
                    return Better(x, y, mid);
                  });
        if (w.candidates.empty()) {
          if (std::isfinite(nearest))
            w.why = nearestWhy.empty()
                        ? "its surface is not square to the run here"
                        : nearestWhy;
          else
            w.why = "no surface of the bodies it may be fixed to within " +
                    Mm(in.clip.reachMm + in.maxStandOffMm) +
                    " of the run (the clip's reach and the stand-off "
                    "allowed)";
        }
        got.supports.push_back(std::move(w));
      }
      // One candidate per window such that every gap keeps its limit: a
      // search best first, back when a window has nothing within reach of
      // the one before.
      const size_t count = got.supports.size() - first;
      std::vector<int> pick(count, -1);
      const auto limitAfter = [&](size_t i) { return i == 0 ? la : S; };
      std::function<bool(size_t, double)> place = [&](size_t i,
                                                      double prev) -> bool {
        if (i == count)
          return B.s - prev <= lb + 1e-9;
        const SiteWindow& w = got.supports[first + i];
        for (size_t c = 0; c < w.candidates.size(); c++) {
          const double s = w.candidates[c].sMm;
          if (s - prev > limitAfter(i) + 1e-9 || s < prev)
            continue;
          pick[i] = static_cast<int>(c);
          if (place(i + 1, s))
            return true;
        }
        pick[i] = -1;
        return false;
      };
      if (!place(0, A.s)) {
        got.broken++;
        // No placement keeps the spacing: the best of each window that has
        // one, in order, so the run is held as well as it can be.
        double prev = A.s;
        for (size_t i = 0; i < count; i++) {
          const SiteWindow& w = got.supports[first + i];
          pick[i] = -1;
          for (size_t c = 0; c < w.candidates.size(); c++)
            if (w.candidates[c].sMm >= prev) {
              pick[i] = static_cast<int>(c);
              break;
            }
          if (pick[i] >= 0)
            prev = w.candidates[static_cast<size_t>(pick[i])].sMm;
        }
      }
      // The holds as chosen, the spans each candidate would leave, and the
      // stretch an unsupported window leaves.
      std::vector<double> held{A.s};
      for (size_t i = 0; i < count; i++) {
        SiteWindow& w = got.supports[first + i];
        w.chosen = pick[i];
        if (pick[i] >= 0)
          held.push_back(w.candidates[static_cast<size_t>(pick[i])].sMm);
      }
      held.push_back(B.s);
      for (size_t i = 0; i + 1 < held.size(); i++)
        got.longestMm = std::max(got.longestMm, held[i + 1] - held[i]);
      for (size_t i = 0; i < count; i++) {
        SiteWindow& w = got.supports[first + i];
        double before = A.s, after = B.s;
        for (size_t j = 0; j < count; j++) {
          if (j == i || pick[j] < 0)
            continue;
          const double s = got.supports[first + j]
                               .candidates[static_cast<size_t>(pick[j])]
                               .sMm;
          if (j < i)
            before = std::max(before, s);
          else
            after = std::min(after, s);
        }
        for (SiteCandidate& c : w.candidates) {
          c.spanBeforeMm = c.sMm - before;
          c.spanAfterMm = after - c.sMm;
        }
        if (w.chosen < 0)
          w.stretchMm = after - before;
      }
    }
    return got;
  };
  std::vector<Searched> found;
  for (size_t bi = 0; bi < in.solved->branches.size(); bi++)
    found.push_back(search(bi, {}));

  // A branch between two breakouts, shorter than the spacing, that no clip
  // can hold is BRIDGED: the holds round it are placed near enough that the
  // run through it keeps the spacing too. Taken only where that leaves fewer
  // stretches broken (docs/assemblies/routing.md#clip-sites).
  struct Link {
    uint64_t to = 0;
    double mm = 0.0;
  };
  std::map<uint64_t, std::vector<Link>> links;
  std::vector<char> bridged(found.size(), 0);
  for (size_t bi = 0; bi < found.size(); bi++) {
    const Solved::Branch& b = in.solved->branches[bi];
    if (found[bi].supports.size() != 1 || found[bi].broken == 0 ||
        !found[bi].supports.front().candidates.empty())
      continue;
    const uint64_t u = b.nodes.front(), v = b.nodes.back();
    const SiteWindow& w = found[bi].supports.front();
    const ResolvedNode *nu = NodeById(*in.nodes, u),
                       *nv = NodeById(*in.nodes, v);
    if (w.fromNode != u || w.toNode != v || ends[u] < 2 || ends[v] < 2 ||
        (nu && nu->stop) || (nv && nv->stop))
      continue; // a stop, at an end of it or along it, holds it there
    const double mm = b.nodeS.back() - b.nodeS.front();
    links[u].push_back({v, mm});
    links[v].push_back({u, mm});
    bridged[bi] = 1;
  }
  // how far each breakout is from the others it is bridged to
  std::map<uint64_t, std::map<uint64_t, double>> apart;
  for (const auto& [from, unused] : links) {
    std::vector<uint64_t> open{from};
    apart[from][from] = 0.0;
    while (!open.empty()) {
      const uint64_t u = open.back();
      open.pop_back();
      for (const Link& l : links[u])
        if (apart[from].emplace(l.to, apart[from][u] + l.mm).second)
          open.push_back(l.to);
    }
  }
  Reach reach;
  for (const auto& [from, to] : apart) {
    double across = 0.0; // the longest way between two of them
    for (const auto& [u, unused] : to)
      for (const auto& [v, mm] : apart[u])
        across = std::max(across, mm);
    if (across < S)
      reach[from] = 0.5 * (S - across);
  }
  if (!reach.empty()) {
    std::vector<Searched> again = found;
    size_t was = 0, is = 0;
    for (size_t bi = 0; bi < found.size(); bi++) {
      const Solved::Branch& b = in.solved->branches[bi];
      if (b.nodes.empty())
        continue;
      const uint64_t u = b.nodes.front(), v = b.nodes.back();
      bridged[bi] = bridged[bi] && reach.contains(u);
      if (bridged[bi]) {
        again[bi].supports.clear(); // it wants none
        again[bi].broken = 0;
        again[bi].longestMm = 0.0;
      } else if (reach.contains(u) || reach.contains(v)) {
        again[bi] = search(bi, reach);
      }
      was += found[bi].broken;
      is += again[bi].broken;
    }
    if (is < was) {
      found = std::move(again);
      // the stretches through them: from the nearest hold on each branch
      // leaving a breakout, across, to the nearest on another
      struct Exit {
        uint64_t at = 0;
        double mm = 0.0;
      };
      std::vector<Exit> exits;
      for (size_t bi = 0; bi < found.size(); bi++) {
        const Solved::Branch& b = in.solved->branches[bi];
        if (bridged[bi]) {
          out.bridged.push_back(bi);
          continue;
        }
        if (b.nodes.empty())
          continue;
        for (const bool front : {true, false}) {
          const uint64_t at = front ? b.nodes.front() : b.nodes.back();
          if (!reach.contains(at))
            continue;
          const double s0 = front ? b.nodeS.front() : b.nodeS.back();
          double least = b.nodeS.back() - b.nodeS.front();
          for (size_t i = 0; i < b.nodes.size(); i++)
            if (const ResolvedNode* n = NodeById(*in.nodes, b.nodes[i]);
                n != nullptr && n->stop)
              least = std::min(least, std::abs(b.nodeS[i] - s0));
          for (const SiteWindow& w : found[bi].supports)
            if (w.chosen >= 0)
              least = std::min(
                  least,
                  std::abs(w.candidates[static_cast<size_t>(w.chosen)].sMm -
                           s0));
          exits.push_back({at, least});
        }
      }
      for (size_t i = 0; i < exits.size(); i++)
        for (size_t k = i + 1; k < exits.size(); k++)
          if (const auto& to = apart[exits[i].at];
              exits[i].at != exits[k].at && to.contains(exits[k].at))
            out.longestMm = std::max(
                out.longestMm, exits[i].mm + to.at(exits[k].at) + exits[k].mm);
    }
  }
  for (Searched& f : found) {
    out.longestMm = std::max(out.longestMm, f.longestMm);
    std::move(f.supports.begin(), f.supports.end(),
              std::back_inserter(out.supports));
    std::move(f.rejected.begin(), f.rejected.end(),
              std::back_inserter(out.rejected));
  }
  std::sort(out.rejected.begin(), out.rejected.end(),
            [](const SiteCandidate& x, const SiteCandidate& y) {
              if (x.branch != y.branch)
                return x.branch < y.branch;
              if (x.sMm != y.sMm)
                return x.sMm < y.sMm;
              return x.on < y.on;
            });
  return out;
}

void WithClip(Route& r, Resolution& res, const Solved& solved, size_t branch,
              double s, const ResolvedNode& clip) {
  RouteNode n;
  n.id = clip.id;
  n.kind = RouteNodeKind::Stop;
  n.name = "clip";
  const Solved::Branch& b = solved.branches[branch];
  size_t i = 0;
  while (i + 2 < b.nodes.size() && b.nodeS[i + 1] <= s)
    i++;
  const uint64_t a = b.nodes[i],
                 c = b.nodes[std::min(i + 1, b.nodes.size() - 1)];
  if (r.segments.empty()) {
    size_t at = 0;
    for (size_t k = 0; k < r.nodes.size(); k++)
      if (r.nodes[k].id == a)
        at = k + 1;
    r.nodes.insert(r.nodes.begin() + static_cast<std::ptrdiff_t>(at), n);
    res.nodes.insert(res.nodes.begin() + static_cast<std::ptrdiff_t>(at), clip);
    return;
  }
  for (size_t k = 0; k < r.segments.size(); k++) {
    auto& [x, y] = r.segments[k];
    if ((x == a && y == c) || (x == c && y == a)) {
      const uint64_t other = y;
      y = n.id;
      r.segments.insert(r.segments.begin() + static_cast<std::ptrdiff_t>(k) + 1,
                        {n.id, other});
      break;
    }
  }
  r.nodes.push_back(n);
  res.nodes.push_back(clip);
}

struct SitesMotionWork {
  SitesMotionIn in;
  std::shared_ptr<MotionWork> motion;
  Resolution res0;
  // per sample: where each body a clip may be fixed to stands; unset where
  // the sample did not solve
  using Worlds =
      std::map<std::tuple<uint64_t, std::vector<uint64_t>, size_t>, glm::dmat4>;
  std::vector<std::optional<Worlds>> worlds;
};

std::shared_ptr<SitesMotionWork>
PrepareClipSitesOverMotion(const SitesMotionIn& in) {
  auto work = std::make_shared<SitesMotionWork>();
  work->in = in;
  MotionIn mi = in.motion;
  mi.routes = {in.route};
  mi.clearance = false;
  work->motion = PrepareOverMotion(mi);
  work->res0 =
      Resolve(*mi.asmDoc, *in.route, in.section, mi.parts, mi.assemblies);
  for (const motion::Sample& smp : mi.run->samples) {
    std::optional<SitesMotionWork::Worlds>& w = work->worlds.emplace_back();
    if (!smp.solved)
      continue;
    const Leaves leaves(PosedAt(*mi.asmDoc, smp), mi.parts, mi.assemblies,
                        in.onPaths);
    w.emplace();
    for (size_t i = 0; i < leaves.Size(); i++) {
      const FieldLeaf& l = leaves.LeafAt(i);
      (*w)[{l.root, l.inner, l.body}] = l.world;
    }
  }
  work->in.motion = {}; // the documents: read
  return work;
}

SiteMotionCheck ClipSitesOverMotion(SitesMotionWork& work, const Field& on,
                                    std::string* why,
                                    const Progress& progress) {
  struct State {
    SitesMotionIn in;
    const Field* on = nullptr;
    RouteMotion m;
    Resolution res0;
    struct Pose {
      Resolution res;
      SitesMotionWork::Worlds world;
    };
    std::vector<Pose> poses;
    std::vector<size_t> index; // sample index of each pose
  };
  auto st = std::make_shared<State>();
  st->in = work.in;
  st->on = &on;
  std::vector<RouteMotion> ms = OverMotion(*work.motion, progress);
  if (progress.Stop())
    return {};
  if (ms.empty() || !ms[0].error.empty()) {
    if (why)
      *why = ms.empty() ? "the route was not held over the study" : ms[0].error;
    return {};
  }
  st->m = std::move(ms[0]);
  st->res0 = work.res0;
  if (!st->res0.error.empty()) {
    if (why)
      *why = st->res0.error;
    return {};
  }
  for (size_t k = 0; k < work.worlds.size(); k++) {
    if (!work.worlds[k])
      continue;
    State::Pose p;
    p.res = HeldAt(*work.motion, 0, k, st->m);
    if (!p.res.error.empty())
      continue;
    p.world = *work.worlds[k];
    st->poses.push_back(std::move(p));
    st->index.push_back(k);
  }
  return [st](SiteCandidate& c, int* sample) -> std::string {
    const SitesMotionIn& in = st->in;
    if (c.leaf >= st->on->Leaves().size() || !in.route->solved)
      return {};
    const FieldLeaf& L = st->on->Leaves()[c.leaf];
    const auto key = std::make_tuple(L.root, L.inner, L.body);
    const glm::dmat4 local = L.inverse * c.boreFrame;
    // Does its body move relative to the run's stops?
    bool moves = false;
    for (const State::Pose& p : st->poses) {
      const auto it = p.world.find(key);
      if (it == p.world.end())
        continue;
      for (size_t i = 0; i < p.res.nodes.size() && !moves; i++) {
        if (!p.res.nodes[i].stop)
          continue;
        const ResolvedNode* n0 = nullptr;
        for (const ResolvedNode& x : st->res0.nodes)
          if (x.id == p.res.nodes[i].id)
            n0 = &x;
        if (n0 == nullptr)
          continue;
        const glm::dmat4 a = glm::inverse(n0->frame) * L.world;
        const glm::dmat4 b = glm::inverse(p.res.nodes[i].frame) * it->second;
        for (int col = 0; col < 4 && !moves; col++)
          for (int row = 0; row < 3 && !moves; row++)
            moves = std::abs(a[col][row] - b[col][row]) > 1e-6;
      }
      if (moves)
        break;
    }
    if (!moves)
      return {};
    uint64_t next = 1;
    for (const RouteNode& n : in.route->nodes)
      next = std::max(next, n.id + 1);
    ResolvedNode clip;
    clip.id = next;
    clip.label = std::format("the clip at {:.0f} mm", c.sMm);
    clip.stop = true;
    clip.boreMm = in.clipBoreMm > 0.0 ? std::optional<double>(in.clipBoreMm)
                                      : std::nullopt;
    clip.stubMm = in.clipStubMm;
    const auto place = [&](ResolvedNode& n, const glm::dmat4& f) {
      n.frame = f;
      n.at = glm::dvec3(f[3]);
      n.z = glm::normalize(glm::dvec3(f[2]));
    };
    place(clip, c.boreFrame);
    Route clipped = *in.route;
    clipped.solved = nullptr;
    Resolution res0 = st->res0;
    WithClip(clipped, res0, *in.route->solved, c.branch, c.sMm, clip);
    std::string w;
    const auto built = Build(clipped, in.section, res0, &w);
    if (!built)
      return "clipped here, the run does not build where the parts stand: " + w;
    clipped.solved = built;
    const Held held = HoldOverMotion(clipped);
    for (size_t k = 0; k < st->poses.size(); k++) {
      const State::Pose& p = st->poses[k];
      const auto it = p.world.find(key);
      if (it == p.world.end())
        continue;
      Resolution res = p.res;
      Route probe = held.route;
      probe.nodes = in.route->nodes;
      probe.segments = in.route->segments;
      place(clip, it->second * local);
      WithClip(probe, res, *in.route->solved, c.branch, c.sMm, clip);
      probe.nodes = held.route.nodes; // the held route's own, clip included
      probe.segments = held.route.segments;
      const auto s = Build(probe, in.section, res, &w);
      const int si = static_cast<int>(st->index[k]);
      if (!s) {
        *sample = si;
        return std::format("at sample {} the run clipped here does not "
                           "build: {}",
                           si, w);
      }
      for (const Solved::Segment& g : s->segments)
        if ((g.from == clip.id || g.to == clip.id) && g.minRadiusMm > 0.0 &&
            g.minRadiusMm < in.section.minBendRadiusMm - 1e-9) {
          *sample = si;
          return std::format("at sample {} the span to the clip bends on "
                             "{:.1f} mm, under its {:.1f} mm",
                             si, g.minRadiusMm, in.section.minBendRadiusMm);
        }
    }
    return {};
  };
}

} // namespace route
