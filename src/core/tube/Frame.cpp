// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/tube/Frame.h"

#include "core/Angles.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <utility>

namespace tube {
namespace {

std::string Mm(double v) {
  std::ostringstream s;
  s.precision(1);
  s << std::fixed << v;
  return s.str();
}

// The closest approach of `p` to a member's centreline, and how far along it
// that lands. The polyline IS the metal — sampled from the curve the feature
// built, arcs and all — so this needs no knowledge of bends.
struct Hit {
  double distance = 0.0;
  double at = 0.0; // 0..1 along the polyline, by length
  double atMm = 0.0, totalMm = 0.0;
  glm::dvec3 point{0.0}; // the closest point on the polyline
  bool valid = false;
};

Hit Closest(const std::vector<glm::dvec3>& line, const glm::dvec3& p) {
  Hit best;
  if (line.size() < 2)
    return best;
  double run = 0.0, total = 0.0;
  for (size_t i = 0; i + 1 < line.size(); i++)
    total += glm::length(line[i + 1] - line[i]);
  if (total <= 0.0)
    return best;
  for (size_t i = 0; i + 1 < line.size(); i++) {
    const glm::dvec3 ab = line[i + 1] - line[i];
    const double len = glm::length(ab);
    const double t =
        len < 1e-12
            ? 0.0
            : std::clamp(glm::dot(p - line[i], ab) / (len * len), 0.0, 1.0);
    const glm::dvec3 q = line[i] + t * ab;
    const double d = glm::length(p - q);
    if (!best.valid || d < best.distance) {
      best = {d, (run + t * len) / total, run + t * len, total, q, true};
    }
    run += len;
  }
  return best;
}

// A member's line with each point's arc length from its start.
struct Line {
  const std::vector<glm::dvec3>* pts = nullptr;
  std::vector<double> s;
  double length = 0.0;
};

Line LineOf(const FrameMember& m) {
  Line l;
  l.pts = m.path.size() >= 2 ? &m.path : &m.centreline;
  l.s.resize(l.pts->size(), 0.0);
  for (size_t i = 1; i < l.pts->size(); i++)
    l.s[i] = l.s[i - 1] + glm::length((*l.pts)[i] - (*l.pts)[i - 1]);
  l.length = l.s.empty() ? 0.0 : l.s.back();
  return l;
}

// The closest points of segments [p1, q1] and [p2, q2]: the parameters
// along each (Ericson, Real-Time Collision Detection 5.1.9).
void SegmentClosest(const glm::dvec3& p1, const glm::dvec3& q1,
                    const glm::dvec3& p2, const glm::dvec3& q2, double& s,
                    double& t) {
  const glm::dvec3 d1 = q1 - p1, d2 = q2 - p2, r = p1 - p2;
  const double a = glm::dot(d1, d1), e = glm::dot(d2, d2), f = glm::dot(d2, r);
  constexpr double eps = 1e-18;
  if (a <= eps && e <= eps) {
    s = t = 0.0;
    return;
  }
  if (a <= eps) {
    s = 0.0;
    t = std::clamp(f / e, 0.0, 1.0);
    return;
  }
  const double c = glm::dot(d1, r);
  if (e <= eps) {
    t = 0.0;
    s = std::clamp(-c / a, 0.0, 1.0);
    return;
  }
  const double b = glm::dot(d1, d2);
  const double denom = a * e - b * b;
  s = denom > eps * a * e ? std::clamp((b * f - c * e) / denom, 0.0, 1.0) : 0.0;
  t = (b * s + f) / e;
  if (t < 0.0) {
    t = 0.0;
    s = std::clamp(-c / a, 0.0, 1.0);
  } else if (t > 1.0) {
    t = 1.0;
    s = std::clamp((b - c) / a, 0.0, 1.0);
  }
}

struct Approach {
  bool valid = false;
  double d = 0.0, sa = 0.0, sb = 0.0;
  glm::dvec3 pa{0.0}, pb{0.0};
};

// The closest approach of line `a` over arc length [a0, a1] to line `b`
// over [b0, b1]. Of two approaches equally close (a member running along
// its neighbour), the one nearer `prefer` on `a` wins.
Approach Closest(const Line& a, double a0, double a1, const Line& b, double b0,
                 double b1, double prefer) {
  Approach best;
  const auto& A = *a.pts;
  const auto& B = *b.pts;
  for (size_t i = 0; i + 1 < A.size(); i++) {
    const double s0 = std::max(a.s[i], a0), s1 = std::min(a.s[i + 1], a1);
    if (s1 < s0)
      continue;
    const double la = a.s[i + 1] - a.s[i];
    const auto at = [&](double s) {
      return la <= 0.0 ? A[i] : A[i] + (A[i + 1] - A[i]) * ((s - a.s[i]) / la);
    };
    const glm::dvec3 p1 = at(s0), q1 = at(s1);
    for (size_t j = 0; j + 1 < B.size(); j++) {
      const double t0 = std::max(b.s[j], b0), t1 = std::min(b.s[j + 1], b1);
      if (t1 < t0)
        continue;
      const double lb = b.s[j + 1] - b.s[j];
      const auto bt = [&](double s) {
        return lb <= 0.0 ? B[j]
                         : B[j] + (B[j + 1] - B[j]) * ((s - b.s[j]) / lb);
      };
      const glm::dvec3 p2 = bt(t0), q2 = bt(t1);
      double u = 0.0, v = 0.0;
      SegmentClosest(p1, q1, p2, q2, u, v);
      Approach h;
      h.valid = true;
      h.pa = p1 + (q1 - p1) * u;
      h.pb = p2 + (q2 - p2) * v;
      h.sa = s0 + (s1 - s0) * u;
      h.sb = t0 + (t1 - t0) * v;
      h.d = glm::length(h.pa - h.pb);
      // Closer by more than a micron wins outright; within it, nearer the
      // end it was asked about.
      if (!best.valid || h.d < best.d - 1e-6 ||
          (h.d < best.d + 1e-6 &&
           std::abs(h.sa - prefer) < std::abs(best.sa - prefer)))
        best = h;
    }
  }
  return best;
}

// The stretch of a member's path its end can meet something along: past a
// mitred end's overrun (one OD) and a neighbour's radius, never past the
// member's middle.
std::array<double, 2> EndStretch(const FrameMember& m, const Line& line,
                                 int end, double otherOd) {
  const double reach =
      std::min(2.0 * m.outerDiameter + otherOd, 0.5 * line.length);
  return end == 0 ? std::array<double, 2>{0.0, reach}
                  : std::array<double, 2>{line.length - reach, line.length};
}

} // namespace

std::vector<size_t>
AtItsEnds(const FrameMember& member, const std::vector<size_t>& named,
          const std::function<const FrameMember*(size_t)>& at) {
  if (named.size() < 2)
    return named;
  const Line line = LineOf(member);
  std::vector<size_t> touching;
  size_t nearest = named.front();
  double least = std::numeric_limits<double>::infinity();
  for (const size_t n : named) {
    const FrameMember& other = *at(n);
    const Line theirs = LineOf(other);
    double d = std::numeric_limits<double>::infinity();
    for (int end = 0; end < 2; end++) {
      const auto w = EndStretch(member, line, end, other.outerDiameter);
      const Approach h = Closest(line, w[0], w[1], theirs, 0.0, theirs.length,
                                 end == 0 ? 0.0 : line.length);
      if (h.valid)
        d = std::min(d, h.d);
    }
    if (d <= 0.5 * (member.outerDiameter + other.outerDiameter))
      touching.push_back(n);
    if (d < least) {
      least = d;
      nearest = n;
    }
  }
  return touching.empty() ? std::vector<size_t>{nearest} : touching;
}

const char* FrameJointKindName(FrameJoint::Kind kind) {
  switch (kind) {
  case FrameJoint::Kind::Cope:
    return "cope";
  case FrameJoint::Kind::Mitre:
    return "mitre";
  case FrameJoint::Kind::Near:
    return "near";
  }
  return "near";
}

glm::dvec3 PointAlong(const std::vector<glm::dvec3>& line, double s) {
  if (line.empty())
    return glm::dvec3(0.0);
  double run = 0.0;
  for (size_t i = 0; i + 1 < line.size(); i++) {
    const double len = glm::length(line[i + 1] - line[i]);
    if (s <= run + len || i + 2 == line.size()) {
      const double t = len <= 0.0 ? 0.0 : std::clamp((s - run) / len, 0.0, 1.0);
      return line[i] + (line[i + 1] - line[i]) * t;
    }
    run += len;
  }
  return line.front();
}

FrameJoints FindJoints(const std::vector<FrameMember>& members) {
  FrameJoints out;
  std::vector<Line> lines;
  lines.reserve(members.size());
  for (const FrameMember& m : members)
    lines.push_back(LineOf(m));
  for (const Line& l : lines)
    out.length.push_back(l.length);
  const auto index = [&](const std::string& name) -> int {
    for (size_t k = 0; k < members.size(); k++)
      if (members[k].name == name)
        return static_cast<int>(k);
    return -1;
  };
  const auto window = [&](size_t k, int end, double otherOd) {
    return EndStretch(members[k], lines[k], end, otherOd);
  };
  const auto endAt = [&](size_t k, int end) {
    return end == 0 ? 0.0 : lines[k].length;
  };
  // Which ends are joined, and by what.
  std::vector<std::array<bool, 2>> joined(members.size(), {false, false});
  const auto add = [&](FrameJoint j) {
    // The same joint found from both sides (a mitre listed by each member,
    // a cope and its neighbour's end there) is one joint.
    for (const FrameJoint& o : out.joints) {
      const double od =
          std::max(members[j.a].outerDiameter, members[j.b].outerDiameter);
      // Each side's point against the same member's side of the other.
      const bool same = o.a == j.a && o.b == j.b;
      const bool swapped = o.a == j.b && o.b == j.a;
      if ((same && glm::length(o.pa - j.pa) < od &&
           glm::length(o.pb - j.pb) < od) ||
          (swapped && glm::length(o.pa - j.pb) < od &&
           glm::length(o.pb - j.pa) < od))
        return;
    }
    out.joints.push_back(j);
  };

  for (size_t k = 0; k < members.size(); k++) {
    const FrameMember& m = members[k];
    if (lines[k].length <= 0.0)
      continue;
    for (const bool mitre : {false, true}) {
      for (const std::string& name : mitre ? m.mitredTo : m.copedTo) {
        const int n = index(name);
        if (n < 0 || static_cast<size_t>(n) == k || lines[n].length <= 0.0)
          continue;
        const double od = members[n].outerDiameter;
        // Each end of this member against the neighbour (a mitre: against
        // each of ITS ends too); the closer end is the joined one, and both
        // are when both touch it (a member coped to the same rail at each
        // end).
        Approach hit[2];
        for (int end = 0; end < 2; end++) {
          const auto wa = window(k, end, od);
          if (!mitre) {
            hit[end] = Closest(lines[k], wa[0], wa[1], lines[n], 0.0,
                               lines[n].length, endAt(k, end));
            continue;
          }
          for (int other = 0; other < 2; other++) {
            const auto wb = window(n, other, m.outerDiameter);
            const Approach h = Closest(lines[k], wa[0], wa[1], lines[n], wb[0],
                                       wb[1], endAt(k, end));
            if (h.valid && (!hit[end].valid || h.d < hit[end].d))
              hit[end] = h;
          }
        }
        // Joined where the metal touches (the axes within the two radii);
        // where neither end does, the closer one within the two diameters
        // (an eccentric joint: a support landing off its node). Farther,
        // the Cope's neighbour is not at this member's ends at all -- a
        // mirrored body of the same Pipe, on the far side of the frame.
        const double touch = 0.5 * (m.outerDiameter + od);
        const double reach = m.outerDiameter + od;
        const bool anyTouch = (hit[0].valid && hit[0].d <= touch) ||
                              (hit[1].valid && hit[1].d <= touch);
        for (int end = 0; end < 2; end++) {
          const Approach& h = hit[end];
          const Approach& o = hit[1 - end];
          if (!h.valid)
            continue;
          const bool closer = !o.valid || h.d <= o.d;
          if (!(h.d <= touch || (!anyTouch && closer && h.d <= reach)))
            continue;
          FrameJoint j;
          j.kind = mitre ? FrameJoint::Kind::Mitre : FrameJoint::Kind::Cope;
          j.a = k;
          j.b = static_cast<size_t>(n);
          j.endA = end;
          j.sa = h.sa;
          j.sb = h.sb;
          j.pa = h.pa;
          j.pb = h.pb;
          j.eccentricity = h.d;
          joined[k][end] = true;
          add(j);
        }
      }
    }
  }
  // A neighbour's joint at THIS member's end joins that end too: a cross
  // member coped onto a rail where the rail itself ends (a corner).
  for (const FrameJoint& j : out.joints) {
    const double touch =
        0.5 * (members[j.a].outerDiameter + members[j.b].outerDiameter);
    for (int end = 0; end < 2; end++)
      if (std::abs(j.sb - endAt(j.b, end)) <= touch)
        joined[j.b][end] = true;
  }
  // An end no Cope names joins the nearest path within one OD of it.
  for (size_t k = 0; k < members.size(); k++) {
    if (lines[k].length <= 0.0)
      continue;
    for (int end = 0; end < 2; end++) {
      if (joined[k][end])
        continue;
      Approach best;
      size_t who = 0;
      for (size_t n = 0; n < members.size(); n++) {
        if (n == k || lines[n].length <= 0.0)
          continue;
        const auto wa = window(k, end, members[n].outerDiameter);
        // From the END to the path: the nearest the end's own stretch comes.
        const Approach h = Closest(lines[k], wa[0], wa[1], lines[n], 0.0,
                                   lines[n].length, endAt(k, end));
        if (h.valid && (!best.valid || h.d < best.d)) {
          best = h;
          who = n;
        }
      }
      if (best.valid && best.d <= members[k].outerDiameter) {
        FrameJoint j;
        j.kind = FrameJoint::Kind::Near;
        j.a = k;
        j.b = who;
        j.endA = end;
        j.sa = best.sa;
        j.sb = best.sb;
        j.pa = best.pa;
        j.pb = best.pb;
        j.eccentricity = best.d;
        joined[k][end] = true;
        add(j);
      } else {
        out.unattached.push_back(
            {k, end,
             best.valid ? best.d : std::numeric_limits<double>::infinity()});
      }
    }
  }
  // Each member's span between its end joints.
  out.span.assign(members.size(), {0.0, 0.0});
  for (size_t k = 0; k < members.size(); k++) {
    double lo = lines[k].length, hi = 0.0;
    for (const FrameJoint& j : out.joints) {
      if (j.a == k) {
        lo = std::min(lo, j.sa);
        hi = std::max(hi, j.sa);
      }
      if (j.b == k) {
        lo = std::min(lo, j.sb);
        hi = std::max(hi, j.sb);
      }
    }
    out.span[k] = {joined[k][0] && lo <= hi ? lo : 0.0,
                   joined[k][1] && lo <= hi ? hi : lines[k].length};
    if (out.span[k][1] < out.span[k][0])
      out.span[k] = {0.0, lines[k].length};
  }
  return out;
}

CheckResult CheckFrame(const std::vector<FrameMember>& members) {
  CheckResult out;
  out.membersChecked = static_cast<int>(members.size());
  for (const FrameMember& m : members)
    out.bendsChecked += static_cast<int>(m.bends.size());

  out.notChecked.emplace_back(
      "how STIFF the frame is: that is a beam study's question "
      "(add_study model: beam, docs/simulation/README.md#beam-studies), so an "
      "empty violations list is not a claim about torsional stiffness");
  out.notChecked.emplace_back(
      "whether a PANEL braces a bay: a floor or a firewall triangulates the "
      "bay it spans as surely as a diagonal does, and nothing here can see "
      "one");

  // The joint graph, on the members' PATHS and their Copes: the one a beam
  // model is built on (docs/tube/README.md#the-joint-graph). Its nodes are
  // its joints, each a point on two members' paths; joints within a tube's
  // width along one member are one node.
  const FrameJoints graph = FindJoints(members);
  double widest = 0.0;
  for (const FrameMember& m : members)
    widest = std::max(widest, m.outerDiameter);
  const double weld = std::max(widest, 1.0);
  struct Station {
    size_t member = 0;
    double s = 0.0;
    glm::dvec3 p{0.0};
  };
  std::vector<Station> stations;
  std::vector<size_t> parent;
  const auto find = [&](size_t i) {
    while (parent[i] != i)
      i = parent[i] = parent[parent[i]];
    return i;
  };
  const auto unite = [&](size_t i, size_t j) { parent[find(i)] = find(j); };
  for (const FrameJoint& j : graph.joints) {
    stations.push_back({j.a, j.sa, j.pa});
    stations.push_back({j.b, j.sb, j.pb});
    parent.push_back(parent.size());
    parent.push_back(parent.size());
    unite(parent.size() - 2, parent.size() - 1);
  }
  for (size_t i = 0; i < stations.size(); i++)
    for (size_t k = i + 1; k < stations.size(); k++)
      if (stations[i].member == stations[k].member &&
          std::abs(stations[i].s - stations[k].s) <
              std::max(members[stations[i].member].outerDiameter, 1.0))
        unite(i, k);
  std::map<size_t, size_t> nodeOf; // root station -> node index
  std::vector<glm::dvec3> nodeP;
  std::vector<int> nodeN;
  for (size_t i = 0; i < stations.size(); i++) {
    const size_t r = find(i);
    auto [it, fresh] = nodeOf.try_emplace(r, nodeP.size());
    if (fresh) {
      nodeP.push_back(glm::dvec3(0.0));
      nodeN.push_back(0);
    }
    nodeP[it->second] += stations[i].p;
    nodeN[it->second]++;
  }
  for (size_t i = 0; i < nodeP.size(); i++)
    nodeP[i] /= static_cast<double>(nodeN[i]);
  // Each node with the members that END at it (an end a joint joined, a
  // mitre's both ends, a neighbour's end the joint lands on): the nodes a
  // frame is built at.
  struct Node {
    glm::dvec3 p{0.0};
    std::vector<size_t> enders;
  };
  std::vector<Node> nodes(nodeP.size());
  for (size_t i = 0; i < nodeP.size(); i++)
    nodes[i].p = nodeP[i];
  for (size_t i = 0; i < graph.joints.size(); i++) {
    const FrameJoint& j = graph.joints[i];
    const double touch =
        0.5 * (members[j.a].outerDiameter + members[j.b].outerDiameter);
    nodes[nodeOf[find(2 * i)]].enders.push_back(j.a);
    const double len = graph.length[j.b];
    if (j.kind == FrameJoint::Kind::Mitre || j.sb <= touch ||
        j.sb >= len - touch)
      nodes[nodeOf[find(2 * i + 1)]].enders.push_back(j.b);
  }

  // --- 1. a member welded to nothing at one end ------------------------
  for (const FrameJoints::Loose& l : graph.unattached) {
    const FrameMember& m = members[l.member];
    out.violations.push_back(
        {"member_end_unattached",
         m.name + " is welded to nothing at one end — a member carried at "
                  "one end is a lever, and a space frame has no levers",
         m.name, 0, 0.0, 0.0});
  }

  // --- 2. a joint landing on a neighbour's bend ------------------------
  // The tube there is a torus, thinned by the bending, with no straight to
  // fit against. A bend reaches radius*tan(angle/2) either side of the
  // corner it was drawn from.
  for (const FrameMember& m : members) {
    if (m.centreline.size() < 2)
      continue;
    const double rm = m.outerDiameter * 0.5;
    for (const glm::dvec3& end : {m.centreline.front(), m.centreline.back()}) {
      for (const FrameMember& o : members) {
        if (&o == &m)
          continue;
        for (size_t b = 0; b < o.bends.size() && b < o.corners.size(); b++) {
          const double tangent =
              o.bends[b].radius *
              std::tan(angles::ToRadians(o.bends[b].angleDeg) * 0.5);
          const double d = glm::length(end - o.corners[b]);
          if (d < tangent + rm) {
            out.violations.push_back(
                {"joint_on_a_bend",
                 m.name + " joins " + o.name + " on its bend " +
                     std::to_string(b + 1) + ", which reaches " + Mm(tangent) +
                     " mm either side of that corner — move the joint clear "
                     "of it",
                 m.name, static_cast<int>(b) + 1, d, tangent + rm});
          }
        }
      }
    }
  }

  // --- 3. nodes a frame cannot be built at -----------------------------
  // docs/tube/README.md#nodes-and-the-through-member. Where three or more
  // ends meet, one member runs THROUGH — past the node, or capped across it
  // with every other end coped to it. A mitre is a plane between two tubes:
  // with more ends there is a plane per pair, and the part of a
  // cross-section no plane reaches stands past the node as a fin.
  const auto has = [](const std::vector<std::string>& names,
                      const std::string& name) {
    return std::find(names.begin(), names.end(), name) != names.end();
  };
  for (const Node& n : nodes) {
    std::vector<size_t> enders = n.enders;
    std::sort(enders.begin(), enders.end());
    enders.erase(std::unique(enders.begin(), enders.end()), enders.end());
    if (enders.size() < 3)
      continue;
    double widest_end = 0.0;
    for (const size_t k : enders)
      widest_end = std::max(widest_end, members[k].outerDiameter * 0.5);
    bool through = false;
    for (size_t k = 0; k < members.size() && !through; k++) {
      const FrameMember& t = members[k];
      const double rt = t.outerDiameter * 0.5;
      const Hit h = Closest(t.centreline, n.p);
      if (!h.valid || h.distance > rt + widest_end + weld)
        continue;
      const bool ends_here =
          std::binary_search(enders.begin(), enders.end(), k);
      // Runs on past the node, clear of its own ends.
      if (!ends_here && h.distance <= rt + widest_end && h.atMm > rt &&
          h.atMm < h.totalMm - rt) {
        through = true;
        break;
      }
      // Or every other end here is coped to it: it is capped across the
      // node, which is a through member the frame's Copes say so.
      bool all = true;
      for (const size_t e : enders) {
        if (e != k && !has(members[e].copedTo, t.name)) {
          all = false;
          break;
        }
      }
      through = all;
    }
    std::string names;
    for (const size_t k : enders)
      names += (names.empty() ? "" : ", ") + members[k].name;
    const std::string at =
        "(" + Mm(n.p.x) + ", " + Mm(n.p.y) + ", " + Mm(n.p.z) + ")";
    if (!through) {
      out.violations.push_back(
          {"node_without_through_member",
           std::to_string(enders.size()) + " ends meet near " + at + " (" +
               names +
               ") and no member runs through the node. Run one of them "
               "through it — bent through, or capped flush across it — and "
               "cope the others to it; mitred to each other, the part of a "
               "cross-section no plane reaches is left past the node",
           members[enders.front()].name, 0, static_cast<double>(enders.size()),
           2.0});
    }
    // A member mitred to two or more of the others at this end — said on
    // its own only where something does run through (the finding above
    // already says the node's ends are mitred to each other).
    for (const size_t k : enders) {
      if (!through)
        break;
      std::vector<std::string> mitred;
      for (const size_t e : enders) {
        if (e != k && has(members[k].mitredTo, members[e].name))
          mitred.push_back(members[e].name);
      }
      if (mitred.size() < 2)
        continue;
      std::string list;
      for (const std::string& nm : mitred)
        list += (list.empty() ? "" : " and ") + nm;
      out.violations.push_back(
          {"mitre_at_crowded_node",
           members[k].name + " is mitred to " + list + " at one end, near " +
               at +
               ": a mitre is a plane between TWO tubes, and the part of its "
               "cross-section none of the planes reaches stands past the node "
               "as a fin. Run one member through this node and cope the "
               "others to it",
           members[k].name, 0, static_cast<double>(mitred.size()), 1.0});
    }
  }

  // --- 4. a coped end drawn on past its neighbour ----------------------
  // A cope is a saddle cut from the node outward: on tubes of one diameter
  // its horns reach only to the node. Metal drawn past the node at a coped
  // end is cut by nothing and stands proud of the frame (only a mitred end
  // is drawn long, and its plane takes the overrun).
  for (const FrameMember& m : members) {
    if (m.centreline.size() < 2 || m.copedTo.empty())
      continue;
    for (const bool front : {true, false}) {
      // The last stretch of the member's axis, from its END inward, in
      // 1 mm steps: where it came closest to the neighbour, and how far
      // before the end that was.
      std::vector<glm::dvec3> line = m.centreline;
      if (front)
        std::reverse(line.begin(), line.end());
      const glm::dvec3 end = line.back();
      // Never past the member's middle: the neighbour its OTHER end is
      // coped to is that end's business.
      double length = 0.0;
      for (size_t i = 0; i + 1 < line.size(); i++)
        length += glm::length(line[i + 1] - line[i]);
      const double reach = std::min(4.0 * m.outerDiameter, 0.5 * length);
      for (const FrameMember& o : members) {
        if (&o == &m || !has(m.copedTo, o.name))
          continue;
        const double ro = o.outerDiameter * 0.5;
        const Hit at_end = Closest(o.centreline, end);
        if (!at_end.valid || at_end.distance <= ro + 1.0)
          continue; // the end is inside the neighbour: cut by its cope
        double run = 0.0, closest = at_end.distance, back = 0.0;
        for (size_t i = line.size() - 1; i > 0 && run < reach; i--) {
          const glm::dvec3 seg = line[i - 1] - line[i];
          const double len = glm::length(seg);
          for (double t = 0.0; t < len && run + t < reach; t += 1.0) {
            const Hit h = Closest(o.centreline, line[i] + seg * (t / len));
            if (h.valid && h.distance < closest) {
              closest = h.distance;
              back = run + t;
            }
          }
          run += len;
        }
        // Its axis went INTO the neighbour and out the other side: the end
        // stands outside it, past the joint, cut by nothing.
        if (closest < ro && back > 1.0) {
          const double proud = at_end.distance - ro;
          out.violations.push_back(
              {"metal_past_node",
               m.name + " runs " + Mm(proud) + " mm out past " + o.name +
                   ", which it is coped to: a cope's saddle reaches only to "
                   "the node, so the metal beyond it is cut by nothing and "
                   "stands proud of the frame. End the member at the node "
                   "(only a mitred end is drawn long)",
               m.name, 0, proud, 1.0});
        }
      }
    }
  }

  // --- 5. a bay with nothing across it ---------------------------------
  // On the joint graph's nodes: a member is cut at every joint on it, so a
  // T-joint makes two edges out of one tube and the graph is the frame a
  // pin-jointed analysis would see.
  std::set<std::pair<size_t, size_t>> edges;
  for (size_t k = 0; k < members.size(); k++) {
    std::vector<std::pair<double, size_t>> on;
    for (size_t i = 0; i < stations.size(); i++)
      if (stations[i].member == k)
        on.push_back({stations[i].s, nodeOf[find(i)]});
    std::sort(on.begin(), on.end());
    for (size_t i = 0; i + 1 < on.size(); i++) {
      if (on[i].second == on[i + 1].second)
        continue;
      edges.insert({std::min(on[i].second, on[i + 1].second),
                    std::max(on[i].second, on[i + 1].second)});
    }
  }
  std::map<size_t, std::set<size_t>> adj;
  for (const auto& [a, b] : edges) {
    adj[a].insert(b);
    adj[b].insert(a);
  }
  const auto joined = [&](size_t a, size_t b) {
    return edges.count({std::min(a, b), std::max(a, b)}) > 0;
  };

  // A four-bar loop u-v-w-x with neither diagonal present. In a pin-jointed
  // frame that is a mechanism whatever its shape — four joints and four bars
  // in space leave two degrees of freedom — so no coplanarity test is
  // needed, and a welded joint only turns the mechanism into bending.
  // A bay has two diagonals, and the loop below reaches it from either of
  // them, so it is remembered by its four corners rather than counted twice.
  std::set<std::vector<size_t>> seen;
  int bays = 0;
  for (const auto& [u, nu] : adj) {
    for (const auto& [w, nw] : adj) {
      if (w <= u || joined(u, w))
        continue;
      std::vector<size_t> shared;
      std::set_intersection(nu.begin(), nu.end(), nw.begin(), nw.end(),
                            std::back_inserter(shared));
      for (size_t i = 0; i < shared.size(); i++) {
        for (size_t j = i + 1; j < shared.size(); j++) {
          if (joined(shared[i], shared[j]))
            continue; // the other diagonal is there: the bay is braced
          // A BAY is a face — four members round a roughly flat loop, which
          // is what a shear panel or a diagonal would close. A skew
          // four-cycle is a mechanism too in pin-jointed theory, but as a
          // FINDING it is noise: a dense frame has combinatorially many, and
          // a check that reports forty of them on a frame somebody just
          // triangulated teaches nothing. Flat to 5% of its own diagonal.
          const glm::dvec3& a = nodeP[u];
          const glm::dvec3& b = nodeP[shared[i]];
          const glm::dvec3& c = nodeP[w];
          const glm::dvec3& e = nodeP[shared[j]];
          const glm::dvec3 n = glm::cross(c - a, b - a);
          const double area = glm::length(n);
          const double span = std::max(glm::length(c - a), glm::length(e - b));
          if (area < 1e-9 || span < 1e-9)
            continue;
          const double out_of_plane =
              std::abs(glm::dot(glm::normalize(n), e - a));
          if (out_of_plane > 0.05 * span)
            continue;
          std::vector<size_t> corners = {u, w, shared[i], shared[j]};
          std::sort(corners.begin(), corners.end());
          if (!seen.insert(corners).second)
            continue;
          bays++;
          if (bays <= 12) {
            out.violations.push_back(
                {"bay_not_triangulated",
                 "a four-member bay has no diagonal across it: it carries its "
                 "load by BENDING its welds, which is what a space frame "
                 "exists not to do. Its corners are near (" +
                     Mm(nodeP[u].x) + ", " + Mm(nodeP[u].y) + ", " +
                     Mm(nodeP[u].z) + ") and (" + Mm(nodeP[w].x) + ", " +
                     Mm(nodeP[w].y) + ", " + Mm(nodeP[w].z) + ")",
                 {},
                 0,
                 0.0,
                 0.0});
          }
        }
      }
    }
  }
  if (bays > 12) {
    out.notChecked.emplace_back(
        "another " + std::to_string(bays - 12) +
        " untriangulated bays beyond the first twelve, not listed one by one");
  }
  return out;
}

} // namespace tube
