// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/RouteCarry.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <unordered_map>

namespace route {

namespace {

std::vector<double> ArcLengths(const std::vector<glm::dvec3>& p) {
  std::vector<double> s(p.size(), 0.0);
  for (size_t i = 1; i < p.size(); i++)
    s[i] = s[i - 1] + glm::length(p[i] - p[i - 1]);
  return s;
}

glm::dquat RotationOf(const glm::dmat4& m) {
  glm::dmat3 r(m);
  for (int i = 0; i < 3; i++) {
    const double l = glm::length(r[i]);
    if (l > 1e-12)
      r[i] /= l;
  }
  return glm::normalize(glm::quat_cast(r));
}

// The shorter way from a to b, t along it.
glm::dquat Blend(const glm::dquat& a, glm::dquat b, double t) {
  if (glm::dot(a, b) < 0.0)
    b = -b;
  return glm::normalize(glm::slerp(a, b, t));
}

double Smooth(double u) {
  u = std::clamp(u, 0.0, 1.0);
  return u * u * (3.0 - 2.0 * u);
}

// The line's direction at each point: the mean of the segments either side.
std::vector<glm::dvec3> Tangents(const std::vector<glm::dvec3>& p) {
  std::vector<glm::dvec3> t(p.size(), glm::dvec3(0.0, 0.0, 1.0));
  for (size_t i = 0; i < p.size(); i++) {
    glm::dvec3 d(0.0);
    if (i + 1 < p.size() && glm::length(p[i + 1] - p[i]) > 1e-12)
      d += glm::normalize(p[i + 1] - p[i]);
    if (i > 0 && glm::length(p[i] - p[i - 1]) > 1e-12)
      d += glm::normalize(p[i] - p[i - 1]);
    if (glm::length(d) > 1e-12)
      t[i] = glm::normalize(d);
    else if (i > 0)
      t[i] = t[i - 1];
  }
  return t;
}

// The least turn taking unit a onto unit b.
glm::dquat Between(const glm::dvec3& a, const glm::dvec3& b) {
  const double c = glm::dot(a, b);
  if (c > 1.0 - 1e-12)
    return glm::dquat(1.0, 0.0, 0.0, 0.0);
  if (c < -1.0 + 1e-12) {
    glm::dvec3 axis = glm::cross(a, glm::dvec3(1.0, 0.0, 0.0));
    if (glm::length(axis) < 1e-6)
      axis = glm::cross(a, glm::dvec3(0.0, 1.0, 0.0));
    return glm::angleAxis(glm::pi<double>(), glm::normalize(axis));
  }
  return glm::normalize(glm::dquat(a, b));
}

glm::dvec3 Perpendicular(const glm::dvec3& t) {
  glm::dvec3 n = glm::cross(t, glm::dvec3(0.0, 0.0, 1.0));
  if (glm::length(n) < 1e-6)
    n = glm::cross(t, glm::dvec3(1.0, 0.0, 0.0));
  return glm::normalize(n);
}

glm::dquat FrameQuat(const glm::dvec3& t, const glm::dvec3& n) {
  const glm::dvec3 b = glm::cross(t, n);
  return glm::normalize(glm::quat_cast(glm::dmat3(t, n, b)));
}

} // namespace

std::vector<RunLine> RunLines(const Solved& run) {
  std::vector<RunLine> out;
  for (const Solved::Branch& b : run.branches) {
    if (b.samples.size() < 2)
      continue;
    RunLine l;
    l.points = b.samples;
    l.s = ArcLengths(b.samples);
    l.nodes = b.nodes;
    l.nodeS = b.nodeS;
    l.nodeS.resize(l.nodes.size(), l.s.back());
    out.push_back(std::move(l));
  }
  if (out.empty() && run.samples.size() >= 2) {
    RunLine l;
    l.points = run.samples;
    l.s = ArcLengths(run.samples);
    for (size_t i = 0; i < run.nodes.size(); i++) {
      l.nodes.push_back(run.nodes[i].id);
      l.nodeS.push_back(i < run.nodeS.size() ? run.nodeS[i] : l.s.back());
    }
    out.push_back(std::move(l));
  }
  // The solve measures along its curve and the points are chords of it:
  // the nodes' arc lengths taken to the chords' measure, so the last node
  // stands at the last point exactly.
  for (RunLine& l : out) {
    const double along = l.nodeS.empty() ? 0.0 : l.nodeS.back();
    if (along > 1e-12)
      for (double& s : l.nodeS)
        s *= l.s.back() / along;
  }
  return out;
}

Carry CarryByNodes(const std::vector<RunLine>& lines,
                   const std::map<uint64_t, glm::dmat4>& moves) {
  Carry c;
  for (const RunLine& l : lines) {
    Carry::Line cl;
    cl.from = l.points;
    cl.to.resize(l.points.size());
    cl.turn.resize(l.points.size());
    // The nodes along the line in order of arc length, each with its move.
    std::vector<std::pair<double, glm::dmat4>> at;
    for (size_t i = 0; i < l.nodes.size(); i++) {
      const auto m = moves.find(l.nodes[i]);
      at.emplace_back(l.nodeS[i],
                      m == moves.end() ? glm::dmat4(1.0) : m->second);
    }
    std::stable_sort(at.begin(), at.end(), [](const auto& a, const auto& b) {
      return a.first < b.first;
    });
    if (at.empty())
      at.emplace_back(0.0, glm::dmat4(1.0));
    std::vector<glm::dquat> q;
    for (const auto& [s, m] : at)
      q.push_back(RotationOf(m));
    size_t i = 0;
    for (size_t k = 0; k < l.points.size(); k++) {
      const double s = l.s[k];
      while (i + 1 < at.size() && at[i + 1].first <= s)
        i++;
      const glm::dvec4 p(l.points[k], 1.0);
      if (i + 1 >= at.size() || s <= at[i].first) {
        const size_t j = s <= at.front().first ? 0 : i;
        cl.to[k] = glm::dvec3(at[j].second * p);
        cl.turn[k] = q[j];
        continue;
      }
      const double span = at[i + 1].first - at[i].first;
      const double w = span > 1e-12 ? Smooth((s - at[i].first) / span) : 1.0;
      cl.to[k] = (1.0 - w) * glm::dvec3(at[i].second * p) +
                 w * glm::dvec3(at[i + 1].second * p);
      cl.turn[k] = Blend(q[i], q[i + 1], w);
    }
    c.lines.push_back(std::move(cl));
  }
  return c;
}

Carry CarryOnto(const std::vector<RunLine>& lines,
                const std::vector<std::vector<glm::dvec3>>& onto,
                const std::vector<glm::dquat>& startTurn,
                const std::map<uint64_t, glm::dvec3>& nodesAt) {
  Carry c;
  if (lines.size() != onto.size() || startTurn.size() != lines.size())
    return c;
  for (size_t li = 0; li < lines.size(); li++) {
    const RunLine& l = lines[li];
    const std::vector<glm::dvec3>& n = onto[li];
    if (l.points.size() < 2 || n.size() < 2)
      return {};
    const std::vector<double> ns = ArcLengths(n);
    const double A = l.s.back(), B = ns.back();
    if (A <= 1e-9 || B <= 1e-9)
      return {};
    const std::vector<glm::dvec3> to = Tangents(l.points), tn = Tangents(n);
    Carry::Line cl;
    cl.from = l.points;
    cl.to.resize(l.points.size());
    cl.turn.resize(l.points.size());
    // Knots (old arc length, new arc length): the ends, and each inner
    // node placed, at the place of the new line nearest it -- kept only
    // while both rise, so the map runs one way.
    std::vector<std::pair<double, double>> knots{{0.0, 0.0}};
    for (size_t i = 0; i < l.nodes.size() && i < l.nodeS.size(); i++) {
      const auto at = nodesAt.find(l.nodes[i]);
      if (at == nodesAt.end() || l.nodeS[i] <= 1e-9 || l.nodeS[i] >= A - 1e-9)
        continue;
      double best = std::numeric_limits<double>::infinity(), bestS = 0.0;
      for (size_t q = 0; q + 1 < n.size(); q++) {
        const glm::dvec3 d = n[q + 1] - n[q];
        const double dd = glm::dot(d, d);
        const double u =
            dd > 1e-24
                ? std::clamp(glm::dot(at->second - n[q], d) / dd, 0.0, 1.0)
                : 0.0;
        const glm::dvec3 p = n[q] + u * d;
        const double dist = glm::dot(at->second - p, at->second - p);
        if (dist < best) {
          best = dist;
          bestS = ns[q] + u * (ns[q + 1] - ns[q]);
        }
      }
      if (l.nodeS[i] > knots.back().first && bestS > knots.back().second &&
          bestS < B)
        knots.emplace_back(l.nodeS[i], bestS);
    }
    knots.emplace_back(A, B);
    const auto mapped = [&](double s) {
      size_t q = 0;
      while (q + 2 < knots.size() && knots[q + 1].first < s)
        q++;
      const double span = knots[q + 1].first - knots[q].first;
      const double u = span > 1e-12
                           ? std::clamp((s - knots[q].first) / span, 0.0, 1.0)
                           : 0.0;
      return knots[q].second + u * (knots[q + 1].second - knots[q].second);
    };
    glm::dvec3 nOld = Perpendicular(to[0]);
    glm::dvec3 tPrevNew(0.0), nNew(0.0);
    size_t j = 0;
    for (size_t k = 0; k < l.points.size(); k++) {
      const double s = mapped(l.s[k]);
      while (j + 2 < n.size() && ns[j + 1] < s)
        j++;
      const double seg = ns[j + 1] - ns[j];
      const double u =
          seg > 1e-12 ? std::clamp((s - ns[j]) / seg, 0.0, 1.0) : 0.0;
      cl.to[k] = glm::mix(n[j], n[j + 1], u);
      glm::dvec3 t = glm::mix(tn[j], tn[j + 1], u);
      t = glm::length(t) > 1e-12 ? glm::normalize(t) : tn[j];
      if (k == 0) {
        nNew = startTurn[li] * nOld;
        nNew = nNew - t * glm::dot(nNew, t);
        nNew =
            glm::length(nNew) > 1e-9 ? glm::normalize(nNew) : Perpendicular(t);
      } else {
        nOld = glm::normalize(Between(to[k - 1], to[k]) * nOld);
        nNew = glm::normalize(Between(tPrevNew, t) * nNew);
        // keep both frames orthonormal against drift
        nOld = glm::normalize(nOld - to[k] * glm::dot(nOld, to[k]));
        nNew = glm::normalize(nNew - t * glm::dot(nNew, t));
      }
      tPrevNew = t;
      cl.turn[k] = glm::normalize(FrameQuat(t, nNew) *
                                  glm::inverse(FrameQuat(to[k], nOld)));
    }
    c.lines.push_back(std::move(cl));
  }
  return c;
}

glm::dvec3 CarriedAt(const Carry& c, uint32_t line, uint32_t seg, double t) {
  const Carry::Line& l = c.lines.at(line);
  if (l.to.size() < 2)
    return l.to.empty() ? glm::dvec3(0.0) : l.to[0];
  const size_t s = std::min<size_t>(seg, l.to.size() - 2);
  return glm::mix(l.to[s], l.to[s + 1], t);
}

std::vector<Bound> Bind(const std::vector<RunLine>& lines,
                        const std::vector<glm::dvec3>& points, double reachMm) {
  struct Seg {
    uint32_t line, seg;
    glm::dvec3 a, b;
  };
  std::vector<Seg> segs;
  double longest = 0.0;
  for (uint32_t li = 0; li < lines.size(); li++)
    for (uint32_t k = 0; k + 1 < lines[li].points.size(); k++) {
      segs.push_back({li, k, lines[li].points[k], lines[li].points[k + 1]});
      longest = std::max(longest, glm::length(segs.back().b - segs.back().a));
    }
  std::vector<Bound> out(points.size());
  if (segs.empty())
    return out;
  // A grid of cells, each listing the segments whose box (grown by the
  // reach) meets it: a point looks at its own cell's.
  const double reach = std::max(reachMm, 0.1);
  const double h = std::max({longest, 2.0 * reach, 1.0});
  const auto cell = [h](double v) {
    return static_cast<int64_t>(std::floor(v / h));
  };
  const auto key = [](int64_t x, int64_t y, int64_t z) {
    return (static_cast<uint64_t>(x & 0x1fffff) << 42) |
           (static_cast<uint64_t>(y & 0x1fffff) << 21) |
           static_cast<uint64_t>(z & 0x1fffff);
  };
  std::unordered_map<uint64_t, std::vector<uint32_t>> grid;
  for (uint32_t i = 0; i < segs.size(); i++) {
    const glm::dvec3 lo = glm::min(segs[i].a, segs[i].b) - reach;
    const glm::dvec3 hi = glm::max(segs[i].a, segs[i].b) + reach;
    for (int64_t x = cell(lo.x); x <= cell(hi.x); x++)
      for (int64_t y = cell(lo.y); y <= cell(hi.y); y++)
        for (int64_t z = cell(lo.z); z <= cell(hi.z); z++)
          grid[key(x, y, z)].push_back(i);
  }
  const auto nearest = [&](const glm::dvec3& p, const Seg& s, double& t) {
    const glm::dvec3 d = s.b - s.a;
    const double dd = glm::dot(d, d);
    t = dd > 1e-24 ? std::clamp(glm::dot(p - s.a, d) / dd, 0.0, 1.0) : 0.0;
    const glm::dvec3 q = s.a + t * d;
    return glm::dot(p - q, p - q);
  };
  for (size_t pi = 0; pi < points.size(); pi++) {
    const glm::dvec3& p = points[pi];
    double best = std::numeric_limits<double>::infinity(), bestT = 0.0;
    uint32_t bestSeg = 0;
    const auto look = [&](uint32_t i) {
      double t = 0.0;
      const double d = nearest(p, segs[i], t);
      if (d < best) {
        best = d;
        bestT = t;
        bestSeg = i;
      }
    };
    const auto it = grid.find(key(cell(p.x), cell(p.y), cell(p.z)));
    if (it != grid.end())
      for (uint32_t i : it->second)
        look(i);
    // Nothing within the reach: every segment, so a far point still binds.
    if (best > reach * reach)
      for (uint32_t i = 0; i < segs.size(); i++)
        look(i);
    out[pi] = {segs[bestSeg].line, segs[bestSeg].seg, bestT};
  }
  return out;
}

namespace {
void At(const Carry& c, const Bound& b, glm::dvec3& from, glm::dvec3& to,
        glm::dquat& turn) {
  const Carry::Line& l = c.lines.at(b.line);
  const size_t s = std::min<size_t>(b.seg, l.from.size() - 2);
  const double t = b.t;
  from = glm::mix(l.from[s], l.from[s + 1], t);
  to = glm::mix(l.to[s], l.to[s + 1], t);
  // Neighbouring samples turn little apart: a normalised mix is their slerp
  // to well under a micron at a tube's radius, at a fraction of the cost.
  glm::dquat b1 = l.turn[s + 1];
  if (glm::dot(l.turn[s], b1) < 0.0)
    b1 = -b1;
  turn = glm::normalize(l.turn[s] * (1.0 - t) + b1 * t);
}
} // namespace

glm::dvec3 MovePoint(const Carry& c, const Bound& b, const glm::dvec3& p) {
  glm::dvec3 from, to;
  glm::dquat turn;
  At(c, b, from, to, turn);
  return to + turn * (p - from);
}

glm::dvec3 TurnDirection(const Carry& c, const Bound& b, const glm::dvec3& d) {
  glm::dvec3 from, to;
  glm::dquat turn;
  At(c, b, from, to, turn);
  return turn * d;
}

void Move(const Carry& c, const Bound& b, const glm::dvec3& p,
          const glm::dvec3& d, glm::dvec3& movedP, glm::dvec3& turnedD) {
  glm::dvec3 from, to;
  glm::dquat turn;
  At(c, b, from, to, turn);
  movedP = to + turn * (p - from);
  turnedD = turn * d;
}

} // namespace route
