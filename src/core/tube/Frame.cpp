// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/tube/Frame.h"

#include "core/Angles.h"

#include <algorithm>
#include <cmath>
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

} // namespace

CheckResult CheckFrame(const std::vector<FrameMember>& members) {
  CheckResult out;
  out.membersChecked = static_cast<int>(members.size());
  for (const FrameMember& m : members)
    out.bendsChecked += static_cast<int>(m.bends.size());

  out.notChecked.emplace_back(
      "how STIFF the frame is: that is a beam model's question and this "
      "build meshes solids, so an empty violations list is not a claim about "
      "torsional stiffness");
  out.notChecked.emplace_back(
      "whether a PANEL braces a bay: a floor or a firewall triangulates the "
      "bay it spans as surely as a diagonal does, and nothing here can see "
      "one");

  // --- the joints ------------------------------------------------------
  // A node is where member ends meet. Ends within a tube's width of each
  // other are the same joint.
  struct Node {
    glm::dvec3 p{0.0};
    int count = 0;
    std::vector<size_t> enders; // members with an end here (once per end)
  };
  std::vector<Node> nodes;
  double widest = 0.0;
  for (const FrameMember& m : members)
    widest = std::max(widest, m.outerDiameter);
  const double weld = std::max(widest, 1.0);

  const auto nodeFor = [&](const glm::dvec3& p) {
    for (size_t i = 0; i < nodes.size(); i++) {
      if (glm::length(nodes[i].p - p) < weld)
        return i;
    }
    nodes.push_back({p, 0, {}});
    return nodes.size() - 1;
  };

  for (size_t k = 0; k < members.size(); k++) {
    const FrameMember& m = members[k];
    if (m.centreline.size() < 2)
      continue;
    for (const glm::dvec3& end : {m.centreline.front(), m.centreline.back()}) {
      Node& n = nodes[nodeFor(end)];
      n.count++;
      n.enders.push_back(k);
    }
  }

  // --- 1. a member welded to nothing at one end ------------------------
  for (const FrameMember& m : members) {
    if (m.centreline.size() < 2)
      continue;
    const double rm = m.outerDiameter * 0.5;
    for (const glm::dvec3& end : {m.centreline.front(), m.centreline.back()}) {
      bool held = false;
      for (const FrameMember& o : members) {
        if (&o == &m)
          continue;
        const Hit h = Closest(o.centreline, end);
        if (h.valid && h.distance < rm + o.outerDiameter * 0.5) {
          held = true;
          break;
        }
      }
      if (!held) {
        out.violations.push_back(
            {"member_end_unattached",
             m.name + " is welded to nothing at one end — a member carried at "
                      "one end is a lever, and a space frame has no levers",
             m.name, 0, 0.0, 0.0});
      }
    }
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
  // Edges: a member is cut at every node that lies on it, so a T-joint makes
  // two edges out of one tube and the graph is the frame a pin-jointed
  // analysis would see.
  std::set<std::pair<size_t, size_t>> edges;
  for (const FrameMember& m : members) {
    if (m.centreline.size() < 2)
      continue;
    std::vector<std::pair<double, size_t>> on;
    for (size_t i = 0; i < nodes.size(); i++) {
      const Hit h = Closest(m.centreline, nodes[i].p);
      if (h.valid && h.distance < weld)
        on.push_back({h.at, i});
    }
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
          const glm::dvec3& a = nodes[u].p;
          const glm::dvec3& b = nodes[shared[i]].p;
          const glm::dvec3& c = nodes[w].p;
          const glm::dvec3& e = nodes[shared[j]].p;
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
                     Mm(nodes[u].p.x) + ", " + Mm(nodes[u].p.y) + ", " +
                     Mm(nodes[u].p.z) + ") and (" + Mm(nodes[w].p.x) + ", " +
                     Mm(nodes[w].p.y) + ", " + Mm(nodes[w].p.z) + ")",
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
