// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/RouteSolve.h"

#include "core/Angles.h"
#include "core/BentPath.h"
#include "core/Document.h"
#include "core/InputHash.h"
#include "core/Parallel.h"
#include "core/RouteHermite.h"
#include "core/features/FrameFeature.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <functional>
#include <limits>
#include <map>

namespace route {

namespace {

std::atomic<uint64_t> g_builds{0};
thread_local uint64_t t_builds = 0;

constexpr double kInfinity = std::numeric_limits<double>::infinity();

std::string Fmt(double v) {
  char buf[32];
  std::snprintf(buf, sizeof buf, "%.4g", v);
  return buf;
}

std::string NodeLabel(const RouteNode& n) {
  return n.name.empty()
             ? "node " + std::to_string(n.id)
             : "'" + n.name + "' (node " + std::to_string(n.id) + ")";
}

// The part document a connector's path ends at (the part whose frame a stop
// names), or null.
const Document* LeafPart(const AssemblyDocument& asmDoc, const Connector& c,
                         const assembly::PartResolver& parts,
                         const assembly::AssemblyResolver& assemblies) {
  const Occurrence* o = asmDoc.FindById(c.occurrenceId);
  for (const uint64_t id : c.innerPath) {
    if (o == nullptr || o->refKind != OccurrenceRef::Assembly || !assemblies)
      return nullptr;
    const AssemblyDocument* sub = assemblies(o->partId);
    o = sub != nullptr ? sub->FindById(id) : nullptr;
  }
  if (o == nullptr || o->refKind != OccurrenceRef::Part || !parts)
    return nullptr;
  return parts(o->partId, o->configurationId);
}

void HashVec(inputhash::Hasher& h, const glm::dvec3& v) {
  h.F64(v.x);
  h.F64(v.y);
  h.F64(v.z);
}

// The distance from `p` to the segment a-b, and the parameter of the
// nearest point.
double SegmentDistance(const glm::dvec3& p, const glm::dvec3& a,
                       const glm::dvec3& b) {
  const glm::dvec3 d = b - a;
  const double l2 = glm::dot(d, d);
  const double t =
      l2 > 0.0 ? std::clamp(glm::dot(p - a, d) / l2, 0.0, 1.0) : 0.0;
  return glm::length(p - (a + d * t));
}

} // namespace

std::optional<Section> ResolveSection(const Route& r,
                                      const std::vector<RouteType>& project,
                                      std::string* why) {
  const auto fail = [&](const std::string& s) -> std::optional<Section> {
    if (why)
      *why = s;
    return std::nullopt;
  };
  Section s;
  if (!r.wires.empty()) {
    // A loom: its section is its wires' bundle in its sleeve.
    s.fill = r.fill.value_or(0.75);
    const RouteType* sl = FindType(project, r.sleeve);
    if (sl == nullptr)
      return fail("no sleeve type '" + r.sleeve +
                  "' in the library; the nearest are: " +
                  NearTypeNames(project, r.sleeve) + " (list_route_types)");
    if (sl->role != TypeRole::Sleeve)
      return fail("'" + sl->name + "' is a " + TypeKindName(*sl) +
                  " type, and a loom's `sleeve` names a sleeve type");
    s.sleeve = sl->name;
    s.sleeveWallMm = sl->wallMm;
    s.sleeveBendRatio = sl->minBendRatio.value_or(0.0);
    s.sleeveKgPerM = sl->kgPerM.value_or(0.0);
    s.sleeveOdMm = sl->odMm;
    s.material = sl->material;
    s.colour = sl->colour;
    for (const RouteWire& w : r.wires) {
      ResolvedWire rw;
      rw.name = w.name;
      rw.from = w.from;
      rw.to = w.to;
      rw.colour = w.colour;
      rw.partNumber = w.partNumber;
      if (!w.type.empty()) {
        const RouteType* t = FindType(project, w.type);
        if (t == nullptr)
          return fail("wire '" + w.name + "': no wire type '" + w.type +
                      "' in the library; the nearest are: " +
                      NearTypeNames(project, w.type) + " (list_route_types)");
        if (t->role != TypeRole::Wire)
          return fail("wire '" + w.name + "': '" + t->name + "' is a " +
                      TypeKindName(*t) + " type, not a wire type");
        rw.type = t->name;
        rw.odMm = t->odMm;
        rw.gaugeMm2 = t->gaugeMm2;
        rw.kgPerM = t->kgPerM.value_or(0.0);
        rw.minBendRadiusMm = t->minBendRadiusMm
                                 ? *t->minBendRadiusMm
                                 : t->minBendRatio.value_or(0.0) * t->odMm;
        if (rw.partNumber.empty())
          rw.partNumber = t->name;
      } else {
        rw.odMm = w.odMm;
        rw.gaugeMm2 = w.gaugeMm2;
        rw.kgPerM = w.kgPerM.value_or(0.0);
      }
      s.wires.push_back(std::move(rw));
    }
    std::vector<size_t> all(s.wires.size());
    for (size_t i = 0; i < all.size(); i++)
      all[i] = i;
    s.odMm = s.BundleMm(all);
    s.minBendRadiusMm = s.BundleBendMm(all);
    s.minBendRatio = s.sleeveBendRatio;
    return s;
  }
  if (!r.type.empty()) {
    const RouteType* t = FindType(project, r.type);
    if (t == nullptr)
      return fail("no route type '" + r.type +
                  "' in the library; the nearest are: " +
                  NearTypeNames(project, r.type) + " (list_route_types)");
    if (t->role != TypeRole::Run)
      return fail("'" + t->name + "' is a " + TypeKindName(*t) +
                  " type: a run's `type` is a hose, cable or rigid one (a "
                  "wire goes in a loom's `wires`, a sleeve in its `sleeve`)");
    if (t->kind != r.kind)
      return fail("route type '" + t->name + "' is a " + KindName(t->kind) +
                  ", and this route is a " + KindName(r.kind));
    s.type = t->name;
    s.odMm = t->odMm;
    s.wallMm = t->wallMm;
    s.minBendRatio = t->minBendRatio;
    s.minBendRadiusMm = t->minBendRadiusMm
                            ? *t->minBendRadiusMm
                            : t->minBendRatio.value_or(0.0) * t->odMm;
    s.formerRadiusMm = t->formerRadiusMm.value_or(s.minBendRadiusMm);
    s.kgPerM = t->kgPerM;
    s.material = t->material;
    s.colour = t->colour;
    return s;
  }
  const RouteSectionSpec& c = r.section;
  if (!(c.odMm > 0.0))
    return fail("a route names a `type` from the library, or states its "
                "section in full: `od_mm`, `wall_mm` and `min_bend_radius_mm` "
                "or `min_bend_ratio`");
  if (c.minBendRadiusMm.has_value() == c.minBendRatio.has_value())
    return fail("a custom section states its minimum bend as ONE of "
                "`min_bend_radius_mm` or `min_bend_ratio`: nothing assumes "
                "one for it");
  s.odMm = c.odMm;
  s.wallMm = c.wallMm;
  s.minBendRatio = c.minBendRatio;
  s.minBendRadiusMm =
      c.minBendRadiusMm ? *c.minBendRadiusMm : *c.minBendRatio * c.odMm;
  s.formerRadiusMm = c.formerRadiusMm.value_or(s.minBendRadiusMm);
  s.kgPerM = c.kgPerM;
  s.material = c.material;
  return s;
}

std::string ShapeRefusal(const Route& r) {
  if (r.kind == RouteKind::Rigid &&
      (r.slackPct || r.fixedLengthMm || !r.spans.empty()))
    return "a rigid line is as long as its bends make it: `slack_pct`, "
           "`fixed_length_mm` and `spans` are a hose's or a cable's";
  if (r.slackPct && r.fixedLengthMm)
    return "a run is `slack_pct` longer than taut OR cut to "
           "`fixed_length_mm`, not both";
  if (r.slackPct && !(std::isfinite(*r.slackPct) && *r.slackPct >= 0.0))
    return "`slack_pct` is 0 or more";
  if (r.fixedLengthMm &&
      !(std::isfinite(*r.fixedLengthMm) && *r.fixedLengthMm > 0.0))
    return "`fixed_length_mm` is above 0";
  if (r.maxUnsupportedMm &&
      !(std::isfinite(*r.maxUnsupportedMm) && *r.maxUnsupportedMm > 0.0))
    return "`max_unsupported_mm` is above 0";
  if (r.clearanceMm &&
      !(std::isfinite(*r.clearanceMm) && *r.clearanceMm >= 0.0))
    return "`clearance_mm` is 0 or more";
  if (r.nodes.size() < 2)
    return "a route runs between at least two nodes: a stop {stop: "
           "{occurrence, frame}} or a via point {via: {occurrence, "
           "point_mm}} at each end";
  for (const RouteNode& n : r.nodes) {
    const std::string what = "node " + std::to_string(n.id) +
                             (n.name.empty() ? "" : " '" + n.name + "'");
    if (n.swivelDeg != 0.0 || !n.about.empty()) {
      if (n.kind != RouteNodeKind::Stop)
        return what +
               " is a via point: only a stop takes `swivel_deg` or `about`";
      if (r.kind == RouteKind::Rigid)
        return what + ": a hard line's stops hold their frames' directions: "
                      "`swivel_deg` is a hose's or a cable's";
      if (!(std::isfinite(n.swivelDeg) && n.swivelDeg > 0.0 &&
            n.swivelDeg <= 180.0))
        return what + ": `swivel_deg` is above 0 and at most 180 degrees";
      if (!n.about.empty() && n.about != "x" && n.about != "y")
        return what +
               ": `about` is 'x' or 'y' (an axis of the frame the "
               "stop turns about), got '" +
               n.about + "'";
      if (n.swivelDeg > 90.0 && n.about.empty())
        return what +
               ": `swivel_deg` above 90 degrees needs `about` ('x' or 'y')";
    }
    if (n.radiusMm == 0.0)
      continue;
    if (!(std::isfinite(n.radiusMm) && n.radiusMm > 0.0))
      return what + ": a soft via's `radius_mm` is above 0";
    if (n.kind == RouteNodeKind::Stop)
      return what + " is a stop: the run passes its frame's origin, so it "
                    "takes no `radius_mm` (a via point does)";
    if (r.kind == RouteKind::Rigid)
      return what + ": a hard line bends at its via points, so they are "
                    "where it bends, not soft (`radius_mm` is a hose's or "
                    "a cable's)";
  }
  for (size_t i = 0; i < r.nodes.size(); i++)
    for (size_t j = i + 1; j < r.nodes.size(); j++)
      if (r.nodes[i].id == r.nodes[j].id)
        return "two nodes share id " + std::to_string(r.nodes[i].id);
  if (!r.segments.empty() && r.kind == RouteKind::Rigid)
    return "a hard line has no breakout: its nodes in order are its run "
           "(no `segments`)";
  if (!r.wires.empty() && r.kind != RouteKind::Cable)
    return std::string("only a cable carries wires; this route is a ") +
           KindName(r.kind);
  {
    std::string why;
    const auto tree = MakeTree(r, &why);
    if (!tree)
      return why;
    for (size_t i = 0; i < r.nodes.size(); i++)
      if (tree->Degree(i) >= 3) {
        if (r.nodes[i].kind == RouteNodeKind::Stop)
          return "node " + std::to_string(r.nodes[i].id) + " is a stop with " +
                 std::to_string(tree->Degree(i)) +
                 " segments: a stop passes the run along its Z, so a "
                 "breakout is a via point (put a clip beside it)";
        if (r.fixedLengthMm)
          return "a route that branches has no one cut length: give it "
                 "`slack_pct`, not `fixed_length_mm`";
        if (r.nodes[i].radiusMm > 0.0)
          return "node " + std::to_string(r.nodes[i].id) +
                 " is a breakout, where its branches meet: it is held, "
                 "not soft (no `radius_mm`)";
      }
    for (size_t i = 0; i < r.nodes.size(); i++)
      if (r.nodes[i].radiusMm > 0.0 && tree->Degree(i) < 2)
        return "node " + std::to_string(r.nodes[i].id) +
               " is an end of the route: it is where the run ends, not a "
               "place it passes near (no `radius_mm`)";
    if (!r.spans.empty()) {
      const auto validSpanPairs = [&]() {
        std::vector<std::pair<size_t, size_t>> pairs;
        std::vector<char> edgeSeen(tree->edges.size(), 0);
        const auto other = [&](size_t e, size_t u) {
          return tree->edges[e].first == u ? tree->edges[e].second
                                           : tree->edges[e].first;
        };
        for (size_t root = 0; root < r.nodes.size(); root++) {
          if (tree->Degree(root) == 2)
            continue;
          for (const size_t e0 : tree->touching[root]) {
            if (edgeSeen[e0])
              continue;
            size_t cur = root, e = e0;
            std::optional<size_t> lastStop;
            if (r.nodes[cur].kind == RouteNodeKind::Stop)
              lastStop = cur;
            for (;;) {
              edgeSeen[e] = 1;
              const size_t next = other(e, cur);
              if (r.nodes[next].kind == RouteNodeKind::Stop) {
                if (lastStop)
                  pairs.push_back({*lastStop, next});
                lastStop = next;
              }
              if (tree->Degree(next) != 2)
                break;
              e = tree->touching[next][0] == e ? tree->touching[next][1]
                                               : tree->touching[next][0];
              cur = next;
            }
          }
        }
        return pairs;
      };
      const auto pairs = validSpanPairs();
      const auto describePairs = [&]() {
        if (pairs.empty())
          return std::string("none (fewer than two stops on a branch)");
        std::string s;
        for (size_t k = 0; k < pairs.size(); k++) {
          if (k > 0)
            s += ", ";
          s += NodeLabel(r.nodes[pairs[k].first]) + " to " +
               NodeLabel(r.nodes[pairs[k].second]);
        }
        return s;
      };
      std::vector<std::pair<size_t, size_t>> seenSpans;
      for (size_t si = 0; si < r.spans.size(); si++) {
        const RouteSpan& sp = r.spans[si];
        const std::string what = "spans[" + std::to_string(si) + "]";
        if (sp.slackPct.has_value() == sp.lengthMm.has_value())
          return what + " states ONE of `slack_pct` or `length_mm`, not both "
                        "and not neither";
        if (sp.slackPct &&
            !(std::isfinite(*sp.slackPct) && *sp.slackPct >= 0.0))
          return what + ": `slack_pct` is 0 or more";
        if (sp.lengthMm && !(std::isfinite(*sp.lengthMm) && *sp.lengthMm > 0.0))
          return what + ": `length_mm` is above 0";
        size_t ia = SIZE_MAX, ib = SIZE_MAX;
        for (size_t k = 0; k < r.nodes.size(); k++) {
          if (r.nodes[k].id == sp.from)
            ia = k;
          if (r.nodes[k].id == sp.to)
            ib = k;
        }
        if (ia == SIZE_MAX || ib == SIZE_MAX)
          return what + ": the route has no node " +
                 std::to_string(ia == SIZE_MAX ? sp.from : sp.to);
        if (ia == ib)
          return what + ": `from` and `to` are both " + NodeLabel(r.nodes[ia]);
        if (r.nodes[ia].kind != RouteNodeKind::Stop ||
            r.nodes[ib].kind != RouteNodeKind::Stop) {
          const size_t bad = r.nodes[ia].kind != RouteNodeKind::Stop ? ia : ib;
          return what + ": " + NodeLabel(r.nodes[bad]) +
                 " is a via point, not a stop; consecutive stops are: " +
                 describePairs();
        }
        const size_t lo = std::min(ia, ib), hi = std::max(ia, ib);
        bool isConsecutive = false;
        for (const auto& [pa, pb] : pairs)
          if ((pa == lo && pb == hi) || (pa == hi && pb == lo))
            isConsecutive = true;
        if (!isConsecutive) {
          std::vector<size_t> parent(r.nodes.size(), SIZE_MAX);
          std::vector<bool> vis(r.nodes.size(), false);
          std::vector<size_t> st{ia};
          vis[ia] = true;
          while (!st.empty()) {
            const size_t u = st.back();
            st.pop_back();
            if (u == ib)
              break;
            for (const size_t e : tree->touching[u]) {
              const size_t v = tree->edges[e].first == u ? tree->edges[e].second
                                                         : tree->edges[e].first;
              if (!vis[v]) {
                vis[v] = true;
                parent[v] = u;
                st.push_back(v);
              }
            }
          }
          std::string reason = "are not consecutive stops";
          for (size_t v = parent[ib]; v != SIZE_MAX && v != ia; v = parent[v]) {
            if (tree->Degree(v) >= 3) {
              reason = "crosses breakout " + NodeLabel(r.nodes[v]) +
                       " (a span lies within one branch)";
              break;
            }
            if (r.nodes[v].kind == RouteNodeKind::Stop) {
              reason = "passes stop " + NodeLabel(r.nodes[v]) + " between them";
              break;
            }
          }
          return what + ": " + NodeLabel(r.nodes[ia]) + " and " +
                 NodeLabel(r.nodes[ib]) + " " + reason +
                 "; consecutive stops are: " + describePairs();
        }
        for (const auto& [sa, sb] : seenSpans)
          if (sa == lo && sb == hi)
            return what + ": span between " + NodeLabel(r.nodes[ia]) + " and " +
                   NodeLabel(r.nodes[ib]) + " is stated twice";
        seenSpans.push_back({lo, hi});
      }
    }
    if (!r.wires.empty()) {
      if (!r.type.empty() || r.section.odMm > 0.0)
        return "a loom's section is its wires' bundle in its sleeve: it "
               "takes no `type` or stated section beside its `wires`";
      if (r.sleeve.empty())
        return "a loom states its `sleeve` (list_route_types kind "
               "sleeve): how tight a bundle bends is the sleeve's ratio of "
               "its diameter, and nothing assumes one";
      if (r.fill &&
          !(std::isfinite(*r.fill) && *r.fill > 0.0 && *r.fill <= 1.0))
        return "`fill` is above 0 and at most 1";
      for (size_t i = 0; i < r.wires.size(); i++) {
        const RouteWire& w = r.wires[i];
        const std::string what =
            "wire '" + w.name + "' (wires[" + std::to_string(i) + "])";
        if (w.name.empty())
          return "wires[" + std::to_string(i) +
                 "] needs a `name` (its circuit)";
        for (size_t j = 0; j < i; j++)
          if (r.wires[j].name == w.name)
            return "two wires are named '" + w.name +
                   "': a cut list names each once";
        for (const uint64_t end : {w.from, w.to}) {
          size_t at = SIZE_MAX;
          for (size_t k = 0; k < r.nodes.size(); k++)
            if (r.nodes[k].id == end)
              at = k;
          if (at == SIZE_MAX)
            return what + ": the route has no node " + std::to_string(end);
          if (tree->Degree(at) != 1)
            return what + ": node " + std::to_string(end) +
                   " is not an end of the route: a wire runs from end to "
                   "end (a connector), not from a clip or a breakout";
        }
        if (w.from == w.to)
          return what + " starts and ends at node " + std::to_string(w.from);
        if (w.type.empty()) {
          if (!(w.odMm > 0.0) || !(w.kgPerM && *w.kgPerM > 0.0))
            return what + " names a wire `type`, or states its `od_mm` and "
                          "`kg_per_m`: a loom is as thick and as heavy as "
                          "its wires";
        } else if (w.odMm > 0.0 || w.kgPerM || w.gaugeMm2) {
          return what + ": its `type` gives its od_mm, gauge_mm2 and "
                        "kg_per_m, so stating them beside it would "
                        "contradict it";
        }
      }
    } else if (!r.sleeve.empty() || r.fill) {
      return "a `sleeve` and a `fill` are a loom's: give its `wires`";
    }
  }
  if (!r.type.empty() && r.section.odMm > 0.0)
    return "a route names a `type` OR states its section in full, not both: "
           "the type is the catalogue entry its numbers come from";
  if (r.wires.empty() && r.type.empty() && !(r.section.odMm > 0.0))
    return "a route names a `type` from the library (list_route_types), or "
           "states its section in full (`od_mm`, `wall_mm`, "
           "`min_bend_radius_mm` or `min_bend_ratio`)";
  if (r.type.empty() && r.kind != RouteKind::Cable &&
      !(r.section.wallMm > 0.0 && r.section.wallMm < r.section.odMm / 2.0))
    return std::string("a ") + KindName(r.kind) +
           " needs `wall_mm`, above 0 and under half its diameter";
  if (r.section.formerRadiusMm && r.kind != RouteKind::Rigid)
    return "only a rigid line is bent on a former (`former_radius_mm`)";
  return {};
}

Resolution Resolve(const AssemblyDocument& asmDoc, const Route& r,
                   const Section& section, const assembly::PartResolver& parts,
                   const assembly::AssemblyResolver& assemblies) {
  Resolution out;
  inputhash::Hasher h;
  h.U64(static_cast<uint64_t>(kSolverRevision));
  h.U64(static_cast<uint64_t>(r.kind));
  h.Str(section.type);
  for (const double v : {section.odMm, section.wallMm, section.minBendRadiusMm,
                         section.formerRadiusMm, section.kgPerM.value_or(-1.0)})
    h.F64(v);
  h.Str(section.material);
  h.Str(section.colour);
  h.Str(r.name);
  h.F64(r.slackPct.value_or(-1.0));
  h.F64(r.fixedLengthMm.value_or(-1.0));
  h.F64(r.maxUnsupportedMm.value_or(-1.0));
  h.F64(r.clearanceMm.value_or(-1.0));
  h.U64(r.segments.size());
  for (const auto& [a, b] : r.segments) {
    h.U64(a);
    h.U64(b);
  }
  h.U64(r.spans.size());
  for (const RouteSpan& sp : r.spans) {
    h.U64(sp.from);
    h.U64(sp.to);
    h.F64(sp.slackPct.value_or(-1.0));
    h.F64(sp.lengthMm.value_or(-1.0));
  }
  h.F64(section.fill);
  h.Str(section.sleeve);
  for (const double v : {section.sleeveWallMm, section.sleeveBendRatio,
                         section.sleeveKgPerM, section.sleeveOdMm})
    h.F64(v);
  h.U64(section.wires.size());
  for (const ResolvedWire& w : section.wires) {
    h.Str(w.name);
    h.Str(w.type);
    h.Str(w.colour);
    h.Str(w.partNumber);
    h.U64(w.from);
    h.U64(w.to);
    for (const double v :
         {w.odMm, w.kgPerM, w.minBendRadiusMm, w.gaugeMm2.value_or(-1.0)})
      h.F64(v);
  }
  for (const RouteNode& n : r.nodes) {
    ResolvedNode rn;
    rn.id = n.id;
    rn.label = NodeLabel(n);
    rn.stop = n.kind == RouteNodeKind::Stop;
    const Occurrence* occ = asmDoc.FindById(n.at.occurrenceId);
    if (occ == nullptr) {
      out.error = (rn.stop ? "stop " : "via point ") + rn.label +
                  ": occurrence " + std::to_string(n.at.occurrenceId) +
                  " is gone";
      return out;
    }
    if (asmDoc.OccurrenceSuppressed(occ->id) || !occ->visible) {
      out.error = (rn.stop ? "stop " : "via point ") + rn.label + " is on '" +
                  occ->name +
                  "', which the active configuration suppresses or which is "
                  "hidden: the run has nothing to pass through there";
      return out;
    }
    if (rn.stop) {
      std::string why;
      const auto local =
          assembly::ConnectorLocalFrame(n.at, asmDoc, parts, &why, assemblies);
      if (!local) {
        out.error = "stop " + rn.label + " on '" + occ->name +
                    "' does not resolve" + (why.empty() ? "" : ": " + why);
        return out;
      }
      const glm::dmat4 world = occ->Rigid() * *local;
      rn.at = glm::dvec3(world[3]);
      rn.z = glm::normalize(glm::dvec3(world[2]));
      rn.frame = world;
      rn.swivelDeg = n.swivelDeg;
      if (n.about == "x") {
        rn.swivelAxis = glm::normalize(glm::dvec3(world[0]));
        rn.hasSwivelAxis = true;
      } else if (n.about == "y") {
        rn.swivelAxis = glm::normalize(glm::dvec3(world[1]));
        rn.hasSwivelAxis = true;
      }
      if (const Document* part = LeafPart(asmDoc, n.at, parts, assemblies))
        if (const auto* fr = dynamic_cast<const FrameFeature*>(
                part->FindFeatureById(n.at.anchor.frameId));
            fr != nullptr && fr->route) {
          rn.boreMm = fr->route->boreMm.value;
          if (fr->route->stubMm)
            rn.stubMm = fr->route->stubMm->value;
          if (fr->route->internalMm)
            rn.internalMm = fr->route->internalMm->value;
        }
    } else {
      std::string path = std::to_string(occ->id);
      for (const uint64_t id : n.at.innerPath)
        path += "/" + std::to_string(id);
      const auto hit = assembly::ResolvePath(asmDoc, path, parts, assemblies);
      if (!hit) {
        out.error =
            "via point " + rn.label + " does not resolve: " + hit.error();
        return out;
      }
      // On the opposite hand the part's coordinates are reflected about its
      // own XZ plane (Document::Mirrored), and the placement is proper.
      glm::dvec3 p = n.pointMm;
      if (hit->mirrored)
        p.y = -p.y;
      rn.at = glm::dvec3(hit->world * glm::dvec4(p, 1.0));
      rn.radiusMm = n.radiusMm;
      rn.frame = hit->world;
    }
    h.U64(rn.id);
    h.Str(rn.label); // a check's note names the node by it
    // what it is on: a clearance leaves a stop's own part out
    h.U64(n.at.occurrenceId);
    h.U64(n.at.innerPath.size());
    for (const uint64_t id : n.at.innerPath)
      h.U64(id);
    h.U64(n.at.anchor.frameId);
    h.U64(rn.stop ? 1 : 0);
    HashVec(h, rn.at);
    HashVec(h, rn.z);
    h.F64(rn.boreMm.value_or(-1.0));
    h.F64(rn.stubMm.value_or(-1.0));
    h.F64(rn.internalMm.value_or(-1.0));
    h.F64(rn.radiusMm);
    h.F64(rn.swivelDeg);
    h.Str(n.about);
    if (rn.hasSwivelAxis)
      HashVec(h, rn.swivelAxis);
    out.nodes.push_back(std::move(rn));
  }
  out.key = h.Digest();
  return out;
}

namespace {

// The circle's centre through three points (an arc piece's a, mid, b).
glm::dvec3 Circumcentre(const glm::dvec3& a, const glm::dvec3& b,
                        const glm::dvec3& c) {
  const glm::dvec3 ab = b - a, ac = c - a, n = glm::cross(ab, ac);
  const double n2 = glm::dot(n, n);
  if (n2 < 1e-24)
    return 0.5 * (a + c);
  return a + (glm::dot(ac, ac) * glm::cross(n, ab) +
              glm::dot(ab, ab) * glm::cross(ac, n)) /
                 (2.0 * n2);
}

void AddSample(Solved& s, const glm::dvec3& p) {
  if (!s.samples.empty() && glm::length(p - s.samples.back()) < 1e-12)
    return;
  s.sampleS.push_back(
      s.samples.empty() ? 0.0
                        : s.sampleS.back() + glm::length(p - s.samples.back()));
  s.samples.push_back(p);
}

// Each stop's fit: the run's diameter where it passes (`diam`, per node: a
// loom's is its branch's bundle) against the frame's route bore.
void Fit(const std::vector<ResolvedNode>& nodes,
         const std::vector<double>& diam, Solved& solved) {
  for (size_t i = 0; i < nodes.size(); i++) {
    const ResolvedNode& n = nodes[i];
    if (!n.stop)
      continue;
    Check c;
    c.name = "fit";
    c.node = n.id;
    c.where = n.at;
    c.value = diam[i];
    if (!n.boreMm) {
      c.status = "unchecked";
      c.note = "stop " + n.label +
               "'s frame has no route bore (a Frame's "
               "`route: {bore_mm}`), so its fit is unchecked";
    } else {
      c.limit = *n.boreMm;
      c.status = diam[i] <= *n.boreMm + 1e-9 ? "pass" : "fail";
      c.note = "the run's " + Fmt(diam[i]) + " mm through stop " + n.label +
               "'s " + Fmt(*n.boreMm) + " mm bore";
    }
    solved.checks.push_back(c);
  }
}

// clip_spacing, when the route declares a longest unsupported run: the
// longest stretch between two stops (ports and clips; a via point holds
// nothing) with no stop between them. Along a chain that is consecutive
// stops by arc length (Solved::nodeS); through a tree, any two stops whose
// path passes no other, the path's length the sum of its segments.
void Spacing(const Route& r, const std::vector<ResolvedNode>& nodes,
             const Tree* tree, Solved& solved) {
  if (!r.maxUnsupportedMm)
    return;
  Check c;
  c.name = "clip_spacing";
  c.limit = *r.maxUnsupportedMm;
  double longest = -1.0;
  size_t from = 0, to = 0;
  std::optional<glm::dvec3> mid;
  if (tree == nullptr) {
    size_t prev = SIZE_MAX;
    for (size_t i = 0; i < nodes.size(); i++) {
      if (!nodes[i].stop)
        continue;
      if (prev != SIZE_MAX) {
        const double run = solved.nodeS[i] - solved.nodeS[prev];
        if (run > longest) {
          longest = run;
          from = prev;
          to = i;
        }
      }
      prev = i;
    }
    if (longest >= 0.0) {
      const double half = 0.5 * (solved.nodeS[from] + solved.nodeS[to]);
      for (size_t k = 0; k + 1 < solved.samples.size(); k++)
        if (solved.sampleS[k + 1] >= half) {
          mid = solved.samples[k];
          break;
        }
    }
  } else {
    // each edge's length: its segment's
    std::vector<double> edgeLen(tree->edges.size(), 0.0);
    for (size_t e = 0; e < tree->edges.size(); e++)
      for (const Solved::Segment& g : solved.segments) {
        const uint64_t a = nodes[tree->edges[e].first].id,
                       b = nodes[tree->edges[e].second].id;
        if ((g.from == a && g.to == b) || (g.from == b && g.to == a))
          edgeLen[e] = g.lengthMm;
      }
    for (size_t s = 0; s < nodes.size(); s++) {
      if (!nodes[s].stop)
        continue;
      // outward from stop s, not through another stop
      std::vector<double> dist(nodes.size(), -1.0);
      std::vector<size_t> stack{s};
      dist[s] = 0.0;
      while (!stack.empty()) {
        const size_t u = stack.back();
        stack.pop_back();
        for (const size_t e : tree->touching[u]) {
          const size_t v = tree->edges[e].first == u ? tree->edges[e].second
                                                     : tree->edges[e].first;
          if (dist[v] >= 0.0)
            continue;
          dist[v] = dist[u] + edgeLen[e];
          if (nodes[v].stop) {
            if (v > s && dist[v] > longest) {
              longest = dist[v];
              from = s;
              to = v;
            }
            continue;
          }
          stack.push_back(v);
        }
      }
    }
    if (longest >= 0.0)
      mid = 0.5 * (nodes[from].at + nodes[to].at);
  }
  if (longest < 0.0) {
    c.status = "unchecked";
    c.note = "the run has fewer than two stops: nothing holds it to measure "
             "between";
  } else {
    c.value = longest;
    c.node = nodes[to].id;
    c.where =
        mid ? *mid : nodes[from].at + 0.5 * (nodes[to].at - nodes[from].at);
    c.status = longest <= *r.maxUnsupportedMm + 1e-9 ? "pass" : "fail";
    c.note = "the longest run between stops is " + Fmt(longest) + " mm, from " +
             nodes[from].label + " to " + nodes[to].label +
             "; a clip at least every " + Fmt(*r.maxUnsupportedMm) + " mm" +
             (c.status == "pass" ? std::string()
                                 : std::string(": add a clip between them"));
  }
  solved.checks.push_back(c);
}

// The minimum of f on [lo, hi]: the best of 9 samples, then golden
// section between its neighbours. `f(x, against)` answers f(x) exactly when
// it is no greater than `against`, and otherwise any value above `against`
// that f(x) is no less than: each value the search asks is asked against
// the one it is to be compared with, and only one that can win is needed
// exactly -- the same comparisons, so the same minimum, as with f exact.
double MinimiseScalar(const std::function<double(double, double)>& f, double lo,
                      double hi, int n = 8) {
  constexpr double kInf = std::numeric_limits<double>::infinity();
  int best = 0;
  double fb = kInf;
  for (int i = 0; i <= n; i++) {
    const double v = f(lo + (hi - lo) * i / n, fb - 1e-15);
    if (v < fb - 1e-15) {
      fb = v;
      best = i;
    }
  }
  const double h = (hi - lo) / n;
  double a = lo + h * std::max(best - 1, 0), b = lo + h * std::min(best + 1, n);
  constexpr double kR = 0.6180339887498949;
  double c = b - kR * (b - a), d = a + kR * (b - a);
  // the one kept from each comparison is the lesser: exact
  double fc = f(c, kInf);
  double fd = f(d, fc);
  for (int i = 0; i < 14; i++) {
    if (fc < fd) {
      b = d;
      d = c;
      fd = fc;
      c = b - kR * (b - a);
      fc = f(c, fd);
    } else {
      a = c;
      c = d;
      fc = fd;
      d = a + kR * (b - a);
      fd = f(d, fc);
    }
  }
  const double x = 0.5 * (a + b);
  return f(x, fb) <= fb ? x : lo + h * best;
}

// A branch against the bodies around it (docs/assemblies/routing.md
// #clearance): what the solve scores its choices by when the route keeps a
// clearance and its blind run does not. A choice's violation is the
// clearance less the least gap of the spans it shapes, 0 when they clear.
struct ChainField {
  const Field* field = nullptr;
  std::vector<char> own; // the leaves a stop of the route is a frame of
  double clearance = 0.0;
  // `stopAbove`: once the violation is known to be above it, that is
  // answered (no less than it, and above `stopAbove`).
  // `stopped`, when given, says whether the answer is such a bound.
  double Violation(const std::vector<Probe>& pts, FieldGap* at = nullptr,
                   double stopAbove = std::numeric_limits<double>::infinity(),
                   bool* stopped = nullptr) const {
    const double stopBelow = clearance - stopAbove;
    const FieldGap g = field->Least(pts, clearance, own, nullptr, stopBelow);
    if (at)
      *at = g;
    // Least answers at the first gap under its stop, and only then is one
    // under it: whether the answer is a bound, not the least
    if (stopped)
      *stopped = g.any && g.gapMm < stopBelow;
    return g.any ? std::max(0.0, clearance - g.gapMm) : 0.0;
  }
};

// The points of a span built as `shape` that the clearance measures: the
// span sampled as its branch is (Solved::Branch::samples), at 2 mm at most,
// outside the first `skip0` and the last `skip1` of it (a stop's stub and a
// diameter: BranchProbes).
std::vector<Probe> SpanProbes(const hermite::Pieces& shape, double radius,
                              double skip0, double skip1) {
  std::vector<glm::dvec3> line;
  const int perPiece =
      std::max(8, 48 / static_cast<int>(std::max<size_t>(shape.size(), 1)));
  for (const hermite::Span& pc : shape)
    for (int k = 0; k <= perPiece; k++) {
      const glm::dvec3 p = pc.At(k / static_cast<double>(perPiece));
      if (line.empty() || glm::length(p - line.back()) >= 1e-12)
        line.push_back(p);
    }
  double total = 0.0;
  for (size_t i = 0; i + 1 < line.size(); i++)
    total += glm::length(line[i + 1] - line[i]);
  std::vector<Probe> pts;
  double s = 0.0;
  const auto keep = [&](double sa) {
    return sa >= skip0 && sa <= total - skip1;
  };
  for (size_t i = 0; i + 1 < line.size(); i++) {
    const glm::dvec3 a = line[i], z = line[i + 1];
    const double l = glm::length(z - a);
    const int k = std::max(1, static_cast<int>(std::ceil(l / 2.0)));
    for (int j = 0; j < k; j++) {
      const double f = static_cast<double>(j) / k;
      if (keep(s + f * l))
        pts.push_back({a + f * (z - a), radius});
    }
    s += l;
  }
  if (!line.empty() && keep(total))
    pts.push_back({line.back(), radius});
  return pts;
}

// One branch of a hose or cable: a chain of nodes, one cubic Hermite span
// per pair of consecutive ones (docs/assemblies/routing.md#flexible-routes).
// An end that is a breakout takes the direction the tree gives it (`t0`
// leaving the first node, `t1` arriving at the last), or -- `free0`,
// `free1` -- the direction whose taut first (last) span bends least.
struct ChainIn {
  std::vector<ResolvedNode> nodes;
  std::optional<glm::dvec3> t0, t1;
  bool free0 = false, free1 = false;
  double odMm = 0.0;
  double rMin = 0.0;
  // A steering try's warm start: where the last kept run passed each soft
  // via (by id). The vias given here start there, settled (RelaxSoftVias).
  std::vector<std::pair<uint64_t, glm::dvec3>> warm;
};
struct ChainOut {
  Solved::Branch branch;
  std::vector<Solved::Segment> segs; // one per pair of consecutive nodes
  double minR = std::numeric_limits<double>::infinity();
  glm::dvec3 minAt{0.0};
  double tautTotal = 0.0, reachTotal = 0.0;
  std::string lengthMode;
  // each soft via's id and where the run passes it
  std::vector<std::pair<uint64_t, glm::dvec3>> moved;
  struct Turned {
    uint64_t id = 0;
    glm::dvec3 z{0.0};
    double deg = 0.0;
  };
  std::vector<Turned> turned;
};

void AddSampleTo(Solved::Branch& b, const glm::dvec3& p) {
  if (!b.samples.empty() && glm::length(p - b.samples.back()) < 1e-12)
    return;
  b.sampleS.push_back(
      b.samples.empty() ? 0.0
                        : b.sampleS.back() + glm::length(p - b.samples.back()));
  b.samples.push_back(p);
}

// The free end direction of a span whose other end's is held: that of the
// circular arc through both ends meeting the held direction -- the held
// one reflected across the plane square to the chord. L x
// integral(kappa^2 ds) is at least the square of the total turning, equal
// on a circular arc, so no shape between those ends bends less. (A search
// over the direction scoring the taut cubic found cusped loops whose
// sampled energy read low: a leg 100 mm long swung out 300 mm.) `out`:
// the direction leaving p0, the held one `other` arriving at p1; else the
// direction arriving at p1, `other` leaving p0.
glm::dvec3 FreeDirection(const glm::dvec3& p0, const glm::dvec3& p1,
                         const glm::dvec3& other, bool out) {
  (void)out; // the reflection is its own inverse: either end alike
  const glm::dvec3 c = glm::normalize(p1 - p0);
  const glm::dvec3 d = 2.0 * glm::dot(c, other) * c - other;
  const double l = glm::length(d);
  return l > 1e-9 ? d / l : c;
}

// Soft via points (docs/assemblies/routing.md#soft-via-points): each moves
// inside its ball to where the run through it bends least. Scored as the
// solve builds it: the taut span (hermite::Taut) between each pair of span
// ends, each node's direction the one the solve gives it (a via's
// Catmull-Rom, the others' held in `held`); a via's score is the tightest
// radius of the spans its place shapes (the two it ends and their
// neighbours, whose directions it turns), and it moves only to a place that
// raises it -- a pattern search over its ball (the six axes and the
// corner's inside, at its radius, a half and a quarter of it), in sweeps
// over the vias. (A cheaper proxy -- each span a cubic with its chord's
// tangents -- moved vias near a port to places the taut run bent tighter
// through.)
// With `viol` (a route keeping a clearance) a place is scored by the
// violation of those spans first (core/RouteField.h), their radius second:
// a move is taken when it lowers the violation, or keeps it and raises the
// radius.
// With `settled` (a steering try: docs/assemblies/routing.md#clearance) the
// vias marked there stay where the last kept run passed them, and only the
// others -- the steering point being tried -- are searched.
void RelaxSoftVias(
    std::vector<glm::dvec3>& P,
    const std::vector<std::optional<glm::dvec3>>& held,
    const std::vector<double>& radius, const std::vector<glm::dvec3>& centre,
    const std::function<double(size_t, const hermite::Span&, double)>* viol =
        nullptr,
    const std::vector<char>* settled = nullptr) {
  const size_t n = P.size();
  std::vector<char> searched(n, 1);
  if (settled)
    for (size_t i = 0; i < n; i++)
      searched[i] = !(*settled)[i];
  const auto dirAt = [&](size_t i) {
    if (held[i])
      return *held[i];
    const glm::dvec3 d = P[i + 1 < n ? i + 1 : i] - P[i > 0 ? i - 1 : i];
    const double l = glm::length(d);
    return l > 1e-9 ? d / l : glm::dvec3(1, 0, 0);
  };
  // Each span's taut shape, radius and violation, by span and ends: a
  // via's search asks the spans its place does not reach again and again
  // (a neighbour's held direction), and a step back to where it was.
  // Exact keys, so a hit answers what the miss did.
  struct Memo {
    size_t index = 0;
    hermite::Span sp;
    double radius = 0.0;
    double viol = std::numeric_limits<double>::quiet_NaN(); // not yet asked
    bool exact = false; // else `viol` is only a bound it is no less than
  };
  std::map<std::array<double, 13>, Memo> memo;
  std::vector<std::optional<hermite::Span>> lastSpan(n);
  const auto spanAt = [&](size_t i) -> Memo& {
    const glm::dvec3 a = dirAt(i), b = dirAt(i + 1);
    const std::array<double, 13> key{static_cast<double>(i),
                                     P[i].x,
                                     P[i].y,
                                     P[i].z,
                                     a.x,
                                     a.y,
                                     a.z,
                                     P[i + 1].x,
                                     P[i + 1].y,
                                     P[i + 1].z,
                                     b.x,
                                     b.y,
                                     b.z};
    auto it = memo.find(key);
    if (it == memo.end()) {
      Memo m;
      m.index = i;
      // keeping a clearance, a place is a step from the last one asked of
      // this span: its taut shape refined from that one's
      m.sp = viol != nullptr && lastSpan[i]
                 ? hermite::TautNear({P[i], a, P[i + 1], b}, *lastSpan[i])
                 : hermite::Taut({P[i], a, P[i + 1], b});
      lastSpan[i] = m.sp;
      const double r = hermite::MinRadius(m.sp);
      m.radius = std::isinf(r) ? 1e12 : r;
      it = memo.emplace(key, m).first;
    }
    return it->second;
  };
  const auto spanRadius = [&](size_t i) {
    if (glm::length(P[i + 1] - P[i]) < 1e-6)
      return 0.0;
    return spanAt(i).radius;
  };
  struct Score {
    double viol = 0.0, radius = 0.0;
    bool Above(const Score& o) const {
      return viol < o.viol - 1e-6 ||
             (viol <= o.viol + 1e-6 && radius > o.radius * (1.0 + 1e-6));
    }
  };
  // `against`: the score to beat. While it violates nothing, a place that
  // does not raise the radius cannot beat it, so its violation -- the
  // field's work -- is not asked. While it does, the spans are asked one
  // by one, and once one violates more than it, the place cannot beat it:
  // the rest are not built, and that span's field stops at the first place
  // that says so. A score that cannot beat `against` is answered as such
  // and nothing else of it is read.
  // each span's violation when last asked: the likeliest to settle a score
  std::vector<double> lastViol(n, 0.0);
  const auto score = [&](size_t v, const Score* against = nullptr) {
    Score sc;
    sc.radius = std::numeric_limits<double>::infinity();
    std::vector<size_t> spansOf;
    for (size_t i = v >= 2 ? v - 2 : 0; i <= v + 1 && i + 1 < n; i++)
      spansOf.push_back(i);
    const auto degenerate = [&](size_t i) {
      return viol == nullptr || glm::length(P[i + 1] - P[i]) < 1e-6;
    };
    if (against == nullptr || against->viol <= 1e-6) {
      std::vector<Memo*> asked;
      for (const size_t i : spansOf) {
        if (degenerate(i)) {
          sc.radius = std::min(sc.radius, spanRadius(i));
          continue;
        }
        Memo& m = spanAt(i);
        sc.radius = std::min(sc.radius, m.radius);
        asked.push_back(&m);
      }
      if (against && !(sc.radius > against->radius * (1.0 + 1e-6))) {
        sc.viol = std::numeric_limits<double>::infinity();
        return sc;
      }
      for (Memo* m : asked) {
        if (!m->exact) {
          m->viol =
              (*viol)(m->index, m->sp, std::numeric_limits<double>::infinity());
          m->exact = true;
        }
        lastViol[m->index] = m->viol;
        sc.viol = std::max(sc.viol, m->viol);
      }
      return sc;
    }
    // Against a place that violates: the spans already built first (one of
    // them may settle it), then the one that violated most when last asked,
    // each span's violation as soon as it is built.
    const double bound = against->viol + 1e-6;
    std::vector<std::pair<int, double>> order(n, {0, 0.0});
    for (const size_t i : spansOf) {
      const glm::dvec3 a = dirAt(i), b = dirAt(i + 1);
      const bool built = degenerate(i) ||
                         memo.contains({static_cast<double>(i), P[i].x, P[i].y,
                                        P[i].z, a.x, a.y, a.z, P[i + 1].x,
                                        P[i + 1].y, P[i + 1].z, b.x, b.y, b.z});
      order[i] = {built ? 0 : 1, -lastViol[i]};
    }
    std::stable_sort(spansOf.begin(), spansOf.end(),
                     [&](size_t x, size_t y) { return order[x] < order[y]; });
    for (const size_t i : spansOf) {
      if (degenerate(i)) {
        sc.radius = std::min(sc.radius, spanRadius(i));
        continue;
      }
      Memo& m = spanAt(i);
      sc.radius = std::min(sc.radius, m.radius);
      if (std::isnan(m.viol) || (!m.exact && m.viol <= bound)) {
        m.viol = (*viol)(m.index, m.sp, bound);
        m.exact = !(m.viol > bound);
      }
      lastViol[i] = m.viol;
      sc.viol = std::max(sc.viol, m.viol);
      if (sc.viol > bound)
        return sc; // cannot beat it
    }
    return sc;
  };
  const auto project = [&](size_t v, glm::dvec3 x) {
    const glm::dvec3 d = x - centre[v];
    const double l = glm::length(d);
    return l > radius[v] ? centre[v] + d * (radius[v] / l) : x;
  };
  // the one point a steering try searches: nothing else moves, so a second
  // sweep would start where the first ended
  const int sweeps = settled ? 1 : 3;
  for (int sweep = 0; sweep < sweeps; sweep++) {
    bool moved = false;
    for (size_t v = 1; v + 1 < n; v++) {
      if (!(radius[v] > 0.0) || !searched[v])
        continue;
      Score best = score(v);
      // the corner's inside: from the point toward its neighbours' middle
      glm::dvec3 inside = 0.5 * (P[v - 1] + P[v + 1]) - P[v];
      const double il = glm::length(inside);
      inside = il > 1e-9 ? inside / il : glm::dvec3(0.0);
      const glm::dvec3 dirs[] = {inside,    -inside,    {1, 0, 0}, {-1, 0, 0},
                                 {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}};
      // a steering try's point goes on the way it last went first
      size_t first = 0;
      for (const double f : {1.0, 0.5, 0.25}) {
        bool better = true;
        for (int step = 0; better && step < 24; step++) {
          better = false;
          const glm::dvec3 from = P[v];
          for (size_t k = 0; k < std::size(dirs); k++) {
            const size_t di = settled ? (first + k) % std::size(dirs) : k;
            const glm::dvec3& d = dirs[di];
            if (glm::length(d) < 0.5)
              continue;
            const glm::dvec3 x = project(v, from + d * (f * radius[v]));
            if (glm::length(x - from) < 1e-6)
              continue;
            P[v] = x;
            const Score sc = score(v, &best);
            if (sc.Above(best)) {
              best = sc;
              better = true;
              moved = true;
              first = di;
              break;
            }
            P[v] = from;
          }
        }
      }
    }
    if (!moved)
      break;
  }
}

// What a span is built as at a length (docs/assemblies/routing.md#reach):
// the cubic of that length (AtLength: its taut shape's ratio, or the
// roundest of that length when that bends under the minimum); and when even
// that bends tighter than `rMin`, arc-straight-arc of that length on the
// largest radius that makes it, when there is one. A span already round
// enough keeps its cubic.
hermite::Pieces ShapeAt(const hermite::Ends& e, const hermite::Span& taut,
                        double length, double rMin, bool* met) {
  const auto at = hermite::AtLength(e, length, rMin, &taut);
  *met = at.met;
  if (at.met && (rMin <= 0.0 || hermite::MinRadius(at.span) >= rMin))
    return {at.span};
  if (rMin > 0.0) {
    const hermite::Csc c = hermite::ArcStraightArcOfLength(e, length, rMin);
    if (c.ok) {
      *met = true;
      return c.pieces;
    }
  }
  return {at.span};
}

// A stated span mapped onto a branch's node indices `lo .. hi - 1`.
struct StatedGroup {
  size_t lo = 0, hi = 0;
  uint64_t from = 0, to = 0;
  std::optional<double> slackPct;
  std::optional<double> lengthMm;
  double stubs = 0.0;
  double tautCurve = 0.0, reachCurve = 0.0;
  double targetCurve = 0.0, targetTotal = 0.0;
};

struct StopDirResult {
  glm::dvec3 dir{0.0};
  double minR = 0.0;
  double angleDeg = 0.0;
  bool improved = false;
};

// Best direction for stop `k` within `maxAngleDeg` of `zBase` (or about
// `*aboutAxis` when set): minimizes clearance violation first (when `cf` is
// non-null), then maximizes the tightest radius of its adjacent spans.
StopDirResult BestStopDirection(
    const Route& r, const ChainIn& in, const std::vector<glm::dvec3>& P,
    const std::vector<glm::dvec3>& T, double stubA, double stubB, size_t k,
    const glm::dvec3& zBase, double maxAngleDeg, const glm::dvec3* aboutAxis,
    const std::vector<int>& segGroup, const std::vector<StatedGroup>& groups,
    const std::vector<double>& taut, const std::vector<double>& reach,
    double uStubs, double uTautSum, double uReachSum, double statedSumTotal,
    const std::function<double(size_t, const hermite::Pieces&, double, bool*)>&
        spanViol,
    const ChainField* cf) {
  const std::vector<ResolvedNode>& nodes = in.nodes;
  const size_t n = nodes.size();
  const auto dirVec = [](const glm::dvec3& v, const glm::dvec3& fallback) {
    const double l = glm::length(v);
    return l > 1e-9 ? v / l : fallback;
  };
  const double maxRad = angles::ToRadians(maxAngleDeg);
  const int nSamples = maxRad > 0.55 * M_PI ? 16 : 8;

  // Orthonormal basis for 2D cone, or Rodrigues rotation about `*aboutAxis`.
  const glm::dvec3 e1 = glm::normalize(
      glm::cross(zBase, std::abs(zBase.z) < 0.9 ? glm::dvec3(0, 0, 1)
                                                : glm::dvec3(1, 0, 0)));
  const glm::dvec3 e2 = glm::normalize(glm::cross(zBase, e1));
  const auto dirCone = [&](double a, double b) {
    const double rad = std::hypot(a, b);
    if (rad < 1e-8) {
      const double sc = 1.0 - rad * rad / 6.0;
      return glm::normalize(std::cos(rad) * zBase + sc * (a * e1 + b * e2));
    }
    return glm::normalize(std::cos(rad) * zBase +
                          (std::sin(rad) / rad) * (a * e1 + b * e2));
  };
  const auto dirAxis = [&](double theta) {
    const glm::dvec3 ax = *aboutAxis;
    return glm::normalize(std::cos(theta) * zBase +
                          std::sin(theta) * glm::cross(ax, zBase) +
                          (1.0 - std::cos(theta)) * glm::dot(ax, zBase) * ax);
  };

  std::vector<size_t> touched;
  if (k == 0) {
    touched.push_back(0);
    if (n > 2 && !nodes[1].stop && stubA > 1e-9)
      touched.push_back(1);
  } else if (k + 1 == n) {
    touched.push_back(n - 2);
    if (n > 2 && !nodes[n - 2].stop && stubB > 1e-9)
      touched.push_back(n - 3);
  } else {
    touched.push_back(k - 1);
    touched.push_back(k);
  }

  const auto targetLenFor = [&](size_t i, double tautNew, double reachNew,
                                bool& reachable) {
    reachable = true;
    if (segGroup[i] >= 0) {
      const StatedGroup& g = groups[static_cast<size_t>(segGroup[i])];
      const double otherTaut = g.tautCurve - taut[i];
      const double otherReach = g.reachCurve - reach[i];
      if (g.lengthMm) {
        const double remG = *g.lengthMm - g.stubs;
        if (reachNew + otherReach > remG + 1e-6) {
          reachable = false;
          return 0.0;
        }
        if (g.hi - g.lo == 1)
          return remG;
        const double tot = tautNew + otherTaut;
        return std::max(reachNew, tot > 1e-9 ? remG * tautNew / tot : remG);
      }
      const double tot = tautNew + otherTaut;
      const double remG =
          (tot + g.stubs) * (1.0 + *g.slackPct / 100.0) - g.stubs;
      if (g.hi - g.lo == 1)
        return remG;
      return tot > 1e-9 ? remG * tautNew / tot : tautNew;
    }
    const double otherTaut = uTautSum - taut[i];
    const double otherReach = uReachSum - reach[i];
    if (r.fixedLengthMm) {
      const double remU = *r.fixedLengthMm - statedSumTotal - uStubs;
      if (reachNew + otherReach > remU + 1e-6) {
        reachable = false;
        return 0.0;
      }
      const double tot = tautNew + otherTaut;
      return std::max(reachNew, tot > 1e-9 ? remU * tautNew / tot : remU);
    }
    if (r.slackPct && *r.slackPct > 0.0) {
      const double tot = tautNew + otherTaut;
      const double remU = (tot + uStubs) * (1.0 + *r.slackPct / 100.0) - uStubs;
      return tot > 1e-9 ? remU * tautNew / tot : tautNew;
    }
    return tautNew;
  };

  struct EvalOut {
    double score = 1e12;
    double minR = 0.0;
    bool exact = true;
  };

  const auto evalDir = [&](const glm::dvec3& d, double reg, double against) {
    EvalOut res;
    std::vector<glm::dvec3> Pd = P, Td = T;
    if (k == 0) {
      Pd[0] = nodes[0].at + d * stubA;
      Td[0] = d;
      if (n > 2 && !nodes[1].stop && stubA > 1e-9)
        Td[1] = dirVec(Pd[2] - Pd[0], Td[1]);
    } else if (k + 1 == n) {
      Pd[n - 1] = nodes[n - 1].at + d * stubB;
      Td[n - 1] = -d;
      if (n > 2 && !nodes[n - 2].stop && stubB > 1e-9)
        Td[n - 2] = dirVec(Pd[n - 1] - Pd[n - 3], Td[n - 2]);
    } else {
      Td[k] = glm::dot(d, P[k + 1] - P[k - 1]) >= 0.0 ? d : -d;
    }
    double minR = kInfinity;
    std::vector<std::pair<size_t, hermite::Pieces>> built;
    built.reserve(touched.size());
    for (const size_t i : touched) {
      if (glm::length(Pd[i + 1] - Pd[i]) < 1e-6)
        return res;
      const hermite::Ends e{Pd[i], Td[i], Pd[i + 1], Td[i + 1]};
      const hermite::Span tautSp = hermite::Taut(e);
      const double tautLen = hermite::Length(tautSp);
      const hermite::Csc c =
          hermite::ArcStraightArc(e, std::max(in.rMin, 1e-3));
      const double reachLen = c.ok ? std::min(c.lengthMm, tautLen) : tautLen;
      bool reachable = true;
      const double L = targetLenFor(i, tautLen, reachLen, reachable);
      if (!reachable)
        return res;
      hermite::Pieces pieces;
      if (std::abs(L - tautLen) > 1e-6 ||
          (in.rMin > 0.0 && hermite::MinRadius(tautSp) < in.rMin)) {
        bool met = false;
        pieces = ShapeAt(e, tautSp, L, in.rMin, &met);
        if (!met)
          return res;
      } else {
        pieces = {tautSp};
      }
      const double rSeg = hermite::MinRadius(pieces);
      minR = std::min(minR, rSeg);
      if (cf)
        built.push_back({i, std::move(pieces)});
    }
    res.minR = minR;
    const double cap = 1e9;
    const double rTerm = std::min(minR, cap);
    double viol = 0.0;
    if (cf) {
      const double vStop = std::isfinite(against)
                               ? std::max(0.0, (against + cap - reg) / 1e6)
                               : kInfinity;
      bool stopped = false;
      for (const auto& [i, pcs] : built) {
        const double v = spanViol(i, pcs, vStop, &stopped);
        if (stopped) {
          const double bnd = 1e6 * v - cap + reg;
          if (bnd > against) {
            res.exact = false;
            res.score = bnd;
            return res;
          }
          viol = std::max(viol, spanViol(i, pcs, kInfinity, nullptr));
        } else {
          viol = std::max(viol, v);
        }
      }
    }
    res.score = 1e6 * viol - rTerm + reg;
    return res;
  };

  glm::dvec3 bestDir = zBase;
  double bestMinR = evalDir(zBase, 0.0, kInfinity).minR;
  double stillScore = evalDir(zBase, 0.0, kInfinity).score;
  double bestScore = stillScore;
  if (aboutAxis) {
    struct Scored {
      double value = 0.0;
      bool exact = false;
    };
    std::map<double, Scored> memo;
    const auto score = [&](double th, double against) {
      const auto [it, fresh] = memo.try_emplace(th);
      if (fresh || (!it->second.exact && !(it->second.value > against))) {
        const EvalOut ev = evalDir(dirAxis(th), 1e-6 * th * th, against);
        it->second = {ev.score, ev.exact};
      }
      return it->second.value;
    };
    const double g =
        MinimiseScalar([&](double th, double vs) { return score(th, vs); },
                       -maxRad, maxRad, nSamples);
    const glm::dvec3 cand = dirAxis(g);
    const EvalOut ev = evalDir(cand, 1e-6 * g * g, kInfinity);
    if (ev.score < stillScore - 1e-9) {
      bestDir = cand;
      bestMinR = ev.minR;
      bestScore = ev.score;
    }
  } else {
    struct Scored {
      double value = 0.0;
      bool exact = false;
    };
    std::map<std::pair<double, double>, Scored> memo;
    const auto score = [&](double a, double b, double against) {
      const auto [it, fresh] = memo.try_emplace({a, b});
      if (fresh || (!it->second.exact && !(it->second.value > against))) {
        const EvalOut ev =
            evalDir(dirCone(a, b), 1e-6 * (a * a + b * b), against);
        it->second = {ev.score, ev.exact};
      }
      return it->second.value;
    };
    double ga = 0.0, gb = 0.0;
    ga = MinimiseScalar([&](double a, double vs) { return score(a, gb, vs); },
                        -maxRad, maxRad, nSamples);
    const double bLim = std::sqrt(std::max(0.0, maxRad * maxRad - ga * ga));
    if (bLim > 1e-9)
      gb = MinimiseScalar([&](double b, double vs) { return score(ga, b, vs); },
                          -bLim, bLim, nSamples);
    const double aLim = std::sqrt(std::max(0.0, maxRad * maxRad - gb * gb));
    if (aLim > 1e-9)
      ga = MinimiseScalar([&](double a, double vs) { return score(a, gb, vs); },
                          -aLim, aLim, nSamples);
    if (std::abs(ga) > 1e-4 && std::abs(gb) > 1e-4 && bLim > 1e-9) {
      const double bLim2 = std::sqrt(std::max(0.0, maxRad * maxRad - ga * ga));
      if (bLim2 > 1e-9)
        gb = MinimiseScalar(
            [&](double b, double vs) { return score(ga, b, vs); }, -bLim2,
            bLim2, nSamples);
    }
    const glm::dvec3 cand = dirCone(ga, gb);
    const EvalOut ev = evalDir(cand, 1e-6 * (ga * ga + gb * gb), kInfinity);
    if (ev.score < stillScore - 1e-9) {
      bestDir = cand;
      bestMinR = ev.minR;
      bestScore = ev.score;
    }
  }

  const double angDeg = angles::ToDegrees(
      std::acos(std::clamp(glm::dot(zBase, bestDir), -1.0, 1.0)));
  return {bestDir, bestMinR, angDeg, bestScore < stillScore - 1e-9};
}

std::string TowardText(const glm::dvec3& z0, const glm::dvec3& d) {
  glm::dvec3 p = d - glm::dot(d, z0) * z0;
  const double pl = glm::length(p);
  if (pl < 1e-9)
    return "its axis";
  p /= pl;
  const char* names[3][2] = {{"+X", "-X"}, {"+Y", "-Y"}, {"+Z", "-Z"}};
  for (int axis = 0; axis < 3; axis++)
    if (std::abs(p[axis]) >= 0.95)
      return p[axis] > 0.0 ? names[axis][0] : names[axis][1];
  return "(" + Fmt(p.x) + ", " + Fmt(p.y) + ", " + Fmt(p.z) + ")";
}

// `cf`: the field its choices are scored against (violation first, radius
// second), null for the run blind.
bool SolveChain(const Route& r, const ChainIn& in, ChainOut& out,
                std::string* why, const ChainField* cf = nullptr,
                bool allowFold = false) {
  const std::vector<ResolvedNode>& nodes = in.nodes;
  const size_t n = nodes.size();
  const double defaultStub = 1.5 * in.odMm;
  // What of span i the clearance does not measure, from each end: a stop's
  // stub and a diameter, less the end stub the span starts past
  // (BranchProbes).
  const auto skipAt = [&](size_t i) {
    if (!nodes[i].stop)
      return 0.0;
    const double stub = nodes[i].stubMm.value_or(defaultStub);
    return i == 0 || i + 1 == n ? in.odMm : stub + in.odMm;
  };
  // `stopAbove` and `stopped` as ChainField::Violation takes them
  const std::function<double(size_t, const hermite::Pieces&, double, bool*)>
      spanViol = [&](size_t i, const hermite::Pieces& shape, double stopAbove,
                     bool* stopped) {
        if (stopped)
          *stopped = false;
        if (cf == nullptr)
          return 0.0;
        return cf->Violation(
            SpanProbes(shape, 0.5 * in.odMm, skipAt(i), skipAt(i + 1)), nullptr,
            stopAbove, stopped);
      };
  const std::function<double(size_t, const hermite::Span&, double)>
      spanViolTaut = [&](size_t i, const hermite::Span& sp, double stopAbove) {
        return cf->Violation(SpanProbes(hermite::Pieces{sp}, 0.5 * in.odMm,
                                        skipAt(i), skipAt(i + 1)),
                             nullptr, stopAbove);
      };
  // Each node's span end: an end stop's stub end, else the node itself.
  std::vector<glm::dvec3> P(n), T(n);
  double stubA = 0.0, stubB = 0.0;
  for (size_t i = 0; i < n; i++) {
    P[i] = nodes[i].at;
    if (nodes[i].stop && (i == 0 || i + 1 == n)) {
      const double st = nodes[i].stubMm.value_or(defaultStub);
      P[i] = nodes[i].at + nodes[i].z * st;
      (i == 0 ? stubA : stubB) = st;
    }
  }
  const auto dir = [](const glm::dvec3& v, const glm::dvec3& fallback) {
    const double l = glm::length(v);
    return l > 1e-9 ? v / l : fallback;
  };
  // Soft vias first: where the run passes them decides every direction.
  {
    bool any = false;
    std::vector<double> rad(n, 0.0);
    std::vector<glm::dvec3> centre = P;
    std::vector<std::optional<glm::dvec3>> held(n);
    for (size_t i = 0; i < n; i++) {
      if (!nodes[i].stop && i > 0 && i + 1 < n)
        rad[i] = nodes[i].radiusMm;
      any = any || rad[i] > 0.0;
      if (nodes[i].stop && i == 0)
        held[i] = nodes[i].z;
      else if (nodes[i].stop && i + 1 == n)
        held[i] = -nodes[i].z;
      else if (i == 0 && in.t0)
        held[i] = *in.t0;
      else if (i + 1 == n && in.t1)
        held[i] = *in.t1;
    }
    // a clip's sense is its axis's nearer one, read from the declared
    // places, and held while the vias move
    for (size_t i = 1; i + 1 < n; i++)
      if (nodes[i].stop)
        held[i] = glm::dot(nodes[i].z, P[i + 1] - P[i - 1]) >= 0.0
                      ? nodes[i].z
                      : -nodes[i].z;
    if (any) {
      std::vector<char> settled(n, 0);
      for (size_t i = 0; i < n; i++)
        for (const auto& [id, at] : in.warm)
          if (rad[i] > 0.0 && id == nodes[i].id) {
            P[i] = at;
            settled[i] = 1;
          }
      RelaxSoftVias(P, held, rad, centre, cf ? &spanViolTaut : nullptr,
                    in.warm.empty() ? nullptr : &settled);
      for (size_t i = 0; i < n; i++)
        if (rad[i] > 0.0)
          out.moved.push_back({nodes[i].id, P[i]});
    }
  }
  for (size_t i = 0; i < n; i++) {
    const glm::dvec3 prev = P[i > 0 ? i - 1 : i],
                     next = P[i + 1 < n ? i + 1 : i];
    const glm::dvec3 chord = dir(next - prev, glm::dvec3(1, 0, 0));
    if (nodes[i].stop && i == 0)
      T[i] = nodes[i].z; // leaves the port along its +Z
    else if (nodes[i].stop && i + 1 == n)
      T[i] = -nodes[i].z;   // arrives along its -Z
    else if (nodes[i].stop) // a clip: its axis, the sense that turns least
      T[i] =
          glm::dot(nodes[i].z, next - prev) >= 0.0 ? nodes[i].z : -nodes[i].z;
    else if (i == 0 && in.t0) // a breakout's trunk
      T[i] = *in.t0;
    else if (i + 1 == n && in.t1)
      T[i] = *in.t1;
    else // a via point: Catmull-Rom; at an end, toward its neighbour
      T[i] = chord;
  }
  for (size_t i = 0; i + 1 < n; i++)
    if (glm::length(P[i + 1] - P[i]) < 1e-6) {
      if (why)
        *why = "nodes " + nodes[i].label + " and " + nodes[i + 1].label +
               " meet at one point (a stop's stub end counts): the run has "
               "nothing to span between them";
      return false;
    }
  // A branch leaving a breakout off its trunk: the direction that bends
  // least, its far end's held.
  if (in.free0)
    T[0] = FreeDirection(P[0], P[1], T[1], true);
  if (in.free1)
    T[n - 1] = FreeDirection(P[n - 2], P[n - 1], T[n - 2], false);

  const double Rmin = in.rMin;
  std::vector<hermite::Ends> ends(n - 1);
  std::vector<hermite::Span> spans(n - 1);
  std::vector<double> taut(n - 1), reach(n - 1);
  double tautSum = 0.0, reachSum = 0.0;
  const auto recomputeEnds = [&]() {
    tautSum = 0.0;
    reachSum = 0.0;
    for (size_t i = 0; i + 1 < n; i++) {
      ends[i] = {P[i], T[i], P[i + 1], T[i + 1]};
      spans[i] = hermite::Taut(ends[i]);
      taut[i] = hermite::Length(spans[i]);
      tautSum += taut[i];
      const hermite::Csc c =
          hermite::ArcStraightArc(ends[i], std::max(Rmin, 1e-3));
      reach[i] = c.ok ? std::min(c.lengthMm, taut[i]) : taut[i];
      reachSum += reach[i];
    }
  };
  recomputeEnds();

  // Map stated spans onto this branch's segments `0 .. n-2`.
  std::vector<int> segGroup(n - 1, -1);
  std::vector<StatedGroup> groups;
  for (const RouteSpan& sp : r.spans) {
    size_t ia = SIZE_MAX, ib = SIZE_MAX;
    for (size_t i = 0; i < n; i++) {
      if (nodes[i].id == sp.from)
        ia = i;
      if (nodes[i].id == sp.to)
        ib = i;
    }
    if (ia == SIZE_MAX || ib == SIZE_MAX)
      continue;
    const size_t lo = std::min(ia, ib), hi = std::max(ia, ib);
    StatedGroup g;
    g.lo = lo;
    g.hi = hi;
    g.from = sp.from;
    g.to = sp.to;
    g.slackPct = sp.slackPct;
    g.lengthMm = sp.lengthMm;
    g.stubs = (lo == 0 ? stubA : 0.0) + (hi == n - 1 ? stubB : 0.0);
    const int gi = static_cast<int>(groups.size());
    for (size_t i = lo; i < hi; i++)
      segGroup[i] = gi;
    groups.push_back(g);
  }
  const double uStubs =
      (segGroup[0] < 0 ? stubA : 0.0) + (segGroup[n - 2] < 0 ? stubB : 0.0);
  const auto updateGroupStats = [&](double& uTautSum, double& uReachSum,
                                    double& statedSumTotal) {
    uTautSum = 0.0;
    uReachSum = 0.0;
    statedSumTotal = 0.0;
    for (StatedGroup& g : groups) {
      g.tautCurve = 0.0;
      g.reachCurve = 0.0;
      for (size_t i = g.lo; i < g.hi; i++) {
        g.tautCurve += taut[i];
        g.reachCurve += reach[i];
      }
      if (g.lengthMm) {
        g.targetTotal = *g.lengthMm;
      } else {
        g.targetTotal =
            (g.tautCurve + g.stubs) * (1.0 + g.slackPct.value_or(0.0) / 100.0);
      }
      g.targetCurve = g.targetTotal - g.stubs;
      statedSumTotal += g.targetTotal;
    }
    for (size_t i = 0; i + 1 < n; i++)
      if (segGroup[i] < 0) {
        uTautSum += taut[i];
        uReachSum += reach[i];
      }
  };

  // Swivel stops (`swivel_deg`): turn each within its cone (or about `about`)
  // to minimize clearance violation first, then maximize tightest radius.
  size_t swivelCount = 0;
  for (size_t i = 0; i < n; i++)
    if (nodes[i].stop && nodes[i].swivelDeg > 0.0)
      swivelCount++;
  if (swivelCount > 0) {
    std::vector<glm::dvec3> zCur(n);
    std::vector<double> turnedDeg(n, 0.0);
    for (size_t i = 0; i < n; i++)
      zCur[i] = nodes[i].z;
    const int sweeps = swivelCount > 1 ? 2 : 1;
    for (int sw = 0; sw < sweeps; sw++) {
      bool anyMoved = false;
      for (size_t k = 0; k < n; k++) {
        if (!nodes[k].stop || !(nodes[k].swivelDeg > 0.0))
          continue;
        double uTaut = 0.0, uReach = 0.0, statedSum = 0.0;
        updateGroupStats(uTaut, uReach, statedSum);
        const StopDirResult res = BestStopDirection(
            r, in, P, T, stubA, stubB, k, nodes[k].z, nodes[k].swivelDeg,
            nodes[k].hasSwivelAxis ? &nodes[k].swivelAxis : nullptr, segGroup,
            groups, taut, reach, uStubs, uTaut, uReach, statedSum, spanViol,
            cf);
        if (res.improved && glm::length(res.dir - zCur[k]) > 1e-7) {
          zCur[k] = res.dir;
          turnedDeg[k] = res.angleDeg;
          if (k == 0) {
            P[0] = nodes[0].at + res.dir * stubA;
            T[0] = res.dir;
            if (n > 2 && !nodes[1].stop && stubA > 1e-9)
              T[1] = dir(P[2] - P[0], T[1]);
          } else if (k + 1 == n) {
            P[n - 1] = nodes[n - 1].at + res.dir * stubB;
            T[n - 1] = -res.dir;
            if (n > 2 && !nodes[n - 2].stop && stubB > 1e-9)
              T[n - 2] = dir(P[n - 1] - P[n - 3], T[n - 2]);
          } else {
            T[k] = glm::dot(res.dir, P[k + 1] - P[k - 1]) >= 0.0 ? res.dir
                                                                 : -res.dir;
          }
          recomputeEnds();
          anyMoved = true;
        }
      }
      if (!anyMoved)
        break;
    }
    for (size_t k = 0; k < n; k++)
      if (nodes[k].stop && nodes[k].swivelDeg > 0.0)
        out.turned.push_back({nodes[k].id, zCur[k], turnedDeg[k]});
  }

  const double stubs = stubA + stubB;
  const double tautTotal = tautSum + stubs;
  const double reachTotal = reachSum + stubs;
  out.tautTotal = tautTotal;
  out.reachTotal = reachTotal;
  std::vector<hermite::Pieces> shape(n - 1);
  for (size_t i = 0; i + 1 < n; i++)
    shape[i] = {spans[i]};

  if (!groups.empty()) {
    double uTautSum = 0.0, uReachSum = 0.0, statedSumTotal = 0.0;
    updateGroupStats(uTautSum, uReachSum, statedSumTotal);
    std::vector<size_t> unstated;
    for (size_t i = 0; i + 1 < n; i++)
      if (segGroup[i] < 0)
        unstated.push_back(i);
    for (const StatedGroup& g : groups) {
      const double gReachTotal = g.reachCurve + g.stubs;
      if (g.lengthMm && *g.lengthMm < gReachTotal - 1e-6) {
        if (why)
          *why = "does_not_reach: span from " + nodes[g.lo].label + " to " +
                 nodes[g.hi].label + " has length " + Fmt(*g.lengthMm) +
                 " mm, which is " + Fmt(gReachTotal - *g.lengthMm) +
                 " mm short of the " + Fmt(gReachTotal) +
                 " mm the shortest run keeping its " + Fmt(Rmin) +
                 " mm radius takes where its parts stand now (arc, straight, "
                 "arc): cut it longer, or move its ends closer";
        return false;
      }
    }
    double uTargetCurve = uTautSum;
    if (r.fixedLengthMm) {
      out.lengthMode = "fixed";
      const double remTotal = *r.fixedLengthMm - statedSumTotal;
      if (unstated.empty()) {
        if (remTotal < -1e-6) {
          if (why)
            *why = "does_not_reach: its fixed length " + Fmt(*r.fixedLengthMm) +
                   " mm is " + Fmt(-remTotal) +
                   " mm short of the stated spans (" + Fmt(statedSumTotal) +
                   " mm)";
          return false;
        }
        if (remTotal > 1e-6) {
          if (why)
            *why = "its fixed length " + Fmt(*r.fixedLengthMm) + " mm leaves " +
                   Fmt(remTotal) + " mm with no unstated span to take it";
          return false;
        }
        uTargetCurve = 0.0;
      } else {
        const double uReachTotal = uReachSum + uStubs;
        if (remTotal < uReachTotal - 1e-6) {
          std::string names;
          for (size_t k = 0; k < unstated.size(); k++) {
            if (k > 0)
              names += ", ";
            names += nodes[unstated[k]].label + " to " +
                     nodes[unstated[k] + 1].label;
          }
          if (why)
            *why = "does_not_reach: fixed_length_mm " + Fmt(*r.fixedLengthMm) +
                   " mm less the stated spans (" + Fmt(statedSumTotal) +
                   " mm) leaves " + Fmt(remTotal) +
                   " mm for the remaining spans (" + names + "), which is " +
                   Fmt(uReachTotal - remTotal) + " mm short of the " +
                   Fmt(uReachTotal) + " mm their shortest run keeping its " +
                   Fmt(Rmin) + " mm radius takes";
          return false;
        }
        uTargetCurve = remTotal - uStubs;
      }
    } else if (r.slackPct && *r.slackPct > 0.0) {
      out.lengthMode = "slack";
      uTargetCurve = (uTautSum + uStubs) * (1.0 + *r.slackPct / 100.0) - uStubs;
    } else {
      bool anyFixed = false, anySlack = false;
      for (const StatedGroup& g : groups) {
        anyFixed = anyFixed || g.lengthMm.has_value();
        anySlack = anySlack || (g.slackPct && *g.slackPct > 0.0);
      }
      out.lengthMode = anyFixed ? "fixed" : (anySlack ? "slack" : "taut");
    }

    // Turn vias inside any group that has length to place, and allocate extra
    // length per group independently.
    const auto solveGroup = [&](const std::vector<size_t>& idx,
                                double groupTarget, double groupTaut,
                                double groupReach,
                                std::vector<double>& target) -> bool {
      if (idx.empty())
        return true;
      if (groupTarget < groupTaut - 1e-6) {
        const double frac =
            groupTaut - groupReach > 1e-9
                ? (groupTarget - groupReach) / (groupTaut - groupReach)
                : 1.0;
        for (const size_t i : idx)
          target[i] = reach[i] + (taut[i] - reach[i]) * frac;
        return true;
      }
      double curTaut = groupTaut;
      if (groupTarget - curTaut > 1e-6 && idx.size() > 1) {
        const std::vector<glm::dvec3> crT = T;
        std::vector<double> share(n - 1, 0.0);
        for (const size_t i : idx)
          share[i] = taut[i] * groupTarget / std::max(curTaut, 1e-9);
        for (size_t pos = 0; pos + 1 < idx.size(); pos++) {
          if (idx[pos] + 1 != idx[pos + 1])
            continue;
          const size_t v = idx[pos + 1];
          if (nodes[v].stop)
            continue;
          const glm::dvec3 cr = T[v];
          const glm::dvec3 e1 = glm::normalize(
              glm::cross(cr, std::abs(cr.z) < 0.9 ? glm::dvec3(0, 0, 1)
                                                  : glm::dvec3(1, 0, 0)));
          const glm::dvec3 e2 = glm::cross(cr, e1);
          const double both = share[v - 1] + share[v];
          const size_t v0 = v - 1;
          double ga = 0.0, gb = 0.0;
          const auto scoreOf = [&](double a, double b, double against,
                                   bool& exact) {
            exact = true;
            const glm::dvec3 d =
                glm::normalize(cr + std::tan(a) * e1 + std::tan(b) * e2);
            const hermite::Ends e0{P[v - 1], T[v - 1], P[v], d};
            const hermite::Ends e1_{P[v], d, P[v + 1], T[v + 1]};
            const double c0 = glm::length(P[v] - P[v - 1]),
                         c1 = glm::length(P[v + 1] - P[v]);
            const hermite::Span even0{e0.p0, e0.p1, e0.t0, e0.t1};
            const hermite::Span even1{e1_.p0, e1_.p1, e1_.t0, e1_.t1};
            const auto a0 =
                hermite::AtLength(e0, both * c0 / (c0 + c1), 0.0, &even0);
            const auto a1 =
                hermite::AtLength(e1_, both * c1 / (c0 + c1), 0.0, &even1);
            if (!a0.met || !a1.met)
              return 1e12;
            const double cap = 10.0 * both;
            const double reg = 1e-6 * (a * a + b * b);
            double vl = 0.0;
            if (cf) {
              const double vStop =
                  std::isfinite(against)
                      ? std::max(0.0, (against + cap - reg) / 1e6)
                      : kInfinity;
              const auto above = [&](double lb) {
                const double bound = 1e6 * lb - cap + reg;
                return bound > against ? std::optional<double>(bound)
                                       : std::nullopt;
              };
              bool stopped = false;
              const double first = spanViol(v0, {a0.span}, vStop, &stopped);
              if (stopped) {
                if (const auto bnd = above(first)) {
                  exact = false;
                  return *bnd;
                }
              } else {
                const double second =
                    spanViol(v0 + 1, {a1.span}, vStop, &stopped);
                if (!stopped) {
                  vl = std::max(first, second);
                } else if (const auto bnd = above(second)) {
                  exact = false;
                  return *bnd;
                }
              }
              if (stopped)
                vl = std::max(spanViol(v0, {a0.span}, kInfinity, nullptr),
                              spanViol(v0 + 1, {a1.span}, kInfinity, nullptr));
            }
            return 1e6 * vl -
                   std::min({hermite::MinRadius(a0.span),
                             hermite::MinRadius(a1.span), cap}) +
                   reg;
          };
          struct Scored {
            double value = 0.0;
            bool exact = false;
          };
          std::map<std::pair<double, double>, Scored> scored;
          const auto score = [&](double a, double b, double against) {
            const auto [it, fresh] = scored.try_emplace({a, b});
            if (fresh || (!it->second.exact && !(it->second.value > against))) {
              bool exact = true;
              it->second.value = scoreOf(a, b, against, exact);
              it->second.exact = exact;
            }
            return it->second.value;
          };
          constexpr double kTurn = 1.2;
          ga = MinimiseScalar(
              [&](double a, double vs) { return score(a, gb, vs); }, -kTurn,
              kTurn);
          gb = MinimiseScalar(
              [&](double b, double vs) { return score(ga, b, vs); }, -kTurn,
              kTurn);
          ga = MinimiseScalar(
              [&](double a, double vs) { return score(a, gb, vs); }, -kTurn,
              kTurn);
          const double still = score(0.0, 0.0, kInfinity);
          if (score(ga, gb, still) < still)
            T[v] = glm::normalize(cr + std::tan(ga) * e1 + std::tan(gb) * e2);
        }
        auto ends2 = ends;
        auto spans2 = spans;
        auto taut2 = taut;
        double sum2 = 0.0;
        for (const size_t i : idx) {
          if (T[i] != crT[i] || T[i + 1] != crT[i + 1]) {
            ends2[i] = {P[i], T[i], P[i + 1], T[i + 1]};
            spans2[i] = hermite::Taut(ends2[i]);
            taut2[i] = hermite::Length(spans2[i]);
          }
          sum2 += taut2[i];
        }
        if (sum2 < groupTarget - 1e-6) {
          for (const size_t i : idx) {
            ends[i] = ends2[i];
            spans[i] = spans2[i];
            taut[i] = taut2[i];
          }
          curTaut = sum2;
        } else {
          T = crT;
        }
      }
      for (const size_t i : idx)
        target[i] = taut[i];
      const double extra = groupTarget - curTaut;
      if (extra > 1e-6) {
        if (idx.size() == 1) {
          target[idx[0]] = groupTarget;
          return true;
        }
        std::vector<double> rr(n - 1, 0.0), vv(n - 1, 0.0);
        for (const size_t i : idx) {
          rr[i] = hermite::MinRadius(spans[i]);
          vv[i] =
              cf == nullptr ? 0.0 : spanViol(i, {spans[i]}, kInfinity, nullptr);
        }
        struct Next {
          bool known = false, met = true;
          hermite::Span shape;
          double r = 0.0;
          bool vKnown = false, bound = false;
          double v = 0.0;
        };
        std::vector<Next> next(n - 1);
        const auto stepOn = [&](size_t i, double L,
                                double stopAbove) -> const Next& {
          Next& x = next[i];
          if (!x.known) {
            if (L <= taut[i] + 1e-9) {
              x.shape = spans[i];
            } else {
              const auto at = hermite::AtLength(ends[i], L, 0.0, &spans[i]);
              x.met = at.met;
              x.shape = at.span;
            }
            x.r = x.met ? hermite::MinRadius(x.shape) : 0.0;
            x.known = true;
          }
          if (cf == nullptr || !x.met) {
            x.v = cf == nullptr ? 0.0 : kInfinity;
            return x;
          }
          if (x.vKnown && (!x.bound || x.v > stopAbove))
            return x;
          bool stopped = false;
          x.v = spanViol(i, {x.shape}, stopAbove, &stopped);
          if (stopped && !(x.v > stopAbove)) {
            x.v = spanViol(i, {x.shape}, kInfinity, nullptr);
            stopped = false;
          }
          x.bound = stopped;
          x.vKnown = true;
          return x;
        };
        constexpr int kSteps = 24;
        const double step = extra / kSteps;
        for (int k = 0; k < kSteps; k++) {
          size_t best = idx[0];
          double bestMin = -1.0, bestOwn = -1.0, bestR = 0.0;
          double bestV = kInfinity, bestVj = 0.0;
          for (const size_t j : idx) {
            const double stopAbove = cf != nullptr && std::isfinite(bestV)
                                         ? bestV + 1e-9
                                         : kInfinity;
            const Next at = stepOn(j, target[j] + step, stopAbove);
            const double rj = at.r, vj = at.v;
            double m = rj, mv = vj;
            for (const size_t i : idx)
              if (i != j) {
                m = std::min(m, rr[i]);
                mv = std::max(mv, vv[i]);
              }
            const bool fewer = cf != nullptr && mv < bestV - 1e-9;
            const bool same = cf == nullptr || mv <= bestV + 1e-9;
            if (fewer ||
                (same && (m > bestMin * (1.0 + 1e-9) ||
                          (m >= bestMin * (1.0 - 1e-9) && rj > bestOwn)))) {
              best = j;
              bestMin = m;
              bestOwn = rj;
              bestR = rj;
              bestV = mv;
              bestVj = vj;
            }
          }
          target[best] += step;
          rr[best] = bestR;
          vv[best] = bestVj;
          next[best] = Next{};
        }
      }
      return true;
    };

    std::vector<double> target = taut;
    for (const StatedGroup& g : groups) {
      std::vector<size_t> idx;
      for (size_t i = g.lo; i < g.hi; i++)
        idx.push_back(i);
      (void)solveGroup(idx, g.targetCurve, g.tautCurve, g.reachCurve, target);
    }
    (void)solveGroup(unstated, uTargetCurve, uTautSum, uReachSum, target);
    for (size_t i = 0; i + 1 < n; i++) {
      shape[i] = {spans[i]};
      if (std::abs(target[i] - taut[i]) > 1e-6) {
        bool met = false;
        shape[i] = ShapeAt(ends[i], spans[i], target[i], Rmin, &met);
        if (!met) {
          if (why)
            *why = "the span from " + nodes[i].label + " to " +
                   nodes[i + 1].label + " cannot be made " + Fmt(target[i]) +
                   " mm long";
          return false;
        }
      } else if (Rmin > 0.0 && hermite::MinRadius(spans[i]) < Rmin) {
        bool met = false;
        shape[i] = ShapeAt(ends[i], spans[i], taut[i], Rmin, &met);
      }
    }
  } else {
    double spanTotal = tautSum;
    bool shorter = false; // a fixed length between the reach and taut
    if (r.fixedLengthMm) {
      out.lengthMode = "fixed";
      if (*r.fixedLengthMm < reachTotal - 1e-6) {
        if (why)
          *why = "does_not_reach: its fixed length " + Fmt(*r.fixedLengthMm) +
                 " mm is " + Fmt(reachTotal - *r.fixedLengthMm) +
                 " mm short of the " + Fmt(reachTotal) +
                 " mm the shortest run keeping its " + Fmt(Rmin) +
                 " mm radius takes where its parts stand now (arc, straight, "
                 "arc): cut it longer, or move its ends closer";
        return false;
      }
      spanTotal = *r.fixedLengthMm - stubs;
      shorter = spanTotal < tautSum - 1e-6;
    } else if (r.slackPct && *r.slackPct > 0.0) {
      out.lengthMode = "slack";
      spanTotal = tautTotal * (1.0 + *r.slackPct / 100.0) - stubs;
    } else {
      out.lengthMode = "taut";
    }
    if (shorter) {
      const double frac = tautSum - reachSum > 1e-9
                              ? (spanTotal - reachSum) / (tautSum - reachSum)
                              : 1.0;
      for (size_t i = 0; i + 1 < n; i++) {
        const double L = reach[i] + (taut[i] - reach[i]) * frac;
        bool met = false;
        shape[i] = ShapeAt(ends[i], spans[i], L, Rmin, &met);
        if (!met) {
          if (why)
            *why = "the span from " + nodes[i].label + " to " +
                   nodes[i + 1].label + " cannot be made " + Fmt(L) +
                   " mm long";
          return false;
        }
      }
    } else {
      if (spanTotal - tautSum > 1e-6) {
        const std::vector<glm::dvec3> crT = T;
        std::vector<double> share(n - 1);
        for (size_t i = 0; i + 1 < n; i++)
          share[i] = taut[i] * spanTotal / std::max(tautSum, 1e-9);
        for (size_t v = 1; v + 1 < n; v++) {
          if (nodes[v].stop)
            continue;
          const glm::dvec3 cr = T[v];
          const glm::dvec3 e1 = glm::normalize(
              glm::cross(cr, std::abs(cr.z) < 0.9 ? glm::dvec3(0, 0, 1)
                                                  : glm::dvec3(1, 0, 0)));
          const glm::dvec3 e2 = glm::cross(cr, e1);
          const double both = share[v - 1] + share[v];
          const size_t v0 = v - 1;
          double ga = 0.0, gb = 0.0;
          const auto scoreOf = [&](double a, double b, double against,
                                   bool& exact) {
            exact = true;
            const glm::dvec3 d =
                glm::normalize(cr + std::tan(a) * e1 + std::tan(b) * e2);
            const hermite::Ends e0{P[v - 1], T[v - 1], P[v], d};
            const hermite::Ends e1_{P[v], d, P[v + 1], T[v + 1]};
            const double c0 = glm::length(P[v] - P[v - 1]),
                         c1 = glm::length(P[v + 1] - P[v]);
            const hermite::Span even0{e0.p0, e0.p1, e0.t0, e0.t1};
            const hermite::Span even1{e1_.p0, e1_.p1, e1_.t0, e1_.t1};
            const auto a0 =
                hermite::AtLength(e0, both * c0 / (c0 + c1), 0.0, &even0);
            const auto a1 =
                hermite::AtLength(e1_, both * c1 / (c0 + c1), 0.0, &even1);
            if (!a0.met || !a1.met)
              return 1e12;
            const double cap = 10.0 * both;
            const double reg = 1e-6 * (a * a + b * b);
            double vl = 0.0;
            if (cf) {
              const double vStop =
                  std::isfinite(against)
                      ? std::max(0.0, (against + cap - reg) / 1e6)
                      : kInfinity;
              const auto above = [&](double lb) {
                const double bound = 1e6 * lb - cap + reg;
                return bound > against ? std::optional<double>(bound)
                                       : std::nullopt;
              };
              bool stopped = false;
              const double first = spanViol(v0, {a0.span}, vStop, &stopped);
              if (stopped) {
                if (const auto bnd = above(first)) {
                  exact = false;
                  return *bnd;
                }
              } else {
                const double second =
                    spanViol(v0 + 1, {a1.span}, vStop, &stopped);
                if (!stopped) {
                  vl = std::max(first, second);
                } else if (const auto bnd = above(second)) {
                  exact = false;
                  return *bnd;
                }
              }
              if (stopped)
                vl = std::max(spanViol(v0, {a0.span}, kInfinity, nullptr),
                              spanViol(v0 + 1, {a1.span}, kInfinity, nullptr));
            }
            return 1e6 * vl -
                   std::min({hermite::MinRadius(a0.span),
                             hermite::MinRadius(a1.span), cap}) +
                   reg;
          };
          struct Scored {
            double value = 0.0;
            bool exact = false;
          };
          std::map<std::pair<double, double>, Scored> scored;
          const auto score = [&](double a, double b, double against) {
            const auto [it, fresh] = scored.try_emplace({a, b});
            if (fresh || (!it->second.exact && !(it->second.value > against))) {
              bool exact = true;
              it->second.value = scoreOf(a, b, against, exact);
              it->second.exact = exact;
            }
            return it->second.value;
          };
          constexpr double kTurn = 1.2;
          ga = MinimiseScalar(
              [&](double a, double vs) { return score(a, gb, vs); }, -kTurn,
              kTurn);
          gb = MinimiseScalar(
              [&](double b, double vs) { return score(ga, b, vs); }, -kTurn,
              kTurn);
          ga = MinimiseScalar(
              [&](double a, double vs) { return score(a, gb, vs); }, -kTurn,
              kTurn);
          const double still = score(0.0, 0.0, kInfinity);
          if (score(ga, gb, still) < still)
            T[v] = glm::normalize(cr + std::tan(ga) * e1 + std::tan(gb) * e2);
        }
        auto ends2 = ends;
        auto spans2 = spans;
        auto taut2 = taut;
        double sum2 = 0.0;
        for (size_t i = 0; i + 1 < n; i++) {
          if (T[i] != crT[i] || T[i + 1] != crT[i + 1]) {
            ends2[i] = {P[i], T[i], P[i + 1], T[i + 1]};
            spans2[i] = hermite::Taut(ends2[i]);
            taut2[i] = hermite::Length(spans2[i]);
          }
          sum2 += taut2[i];
        }
        if (sum2 < spanTotal - 1e-6) {
          ends = std::move(ends2);
          spans = std::move(spans2);
          taut = std::move(taut2);
          tautSum = sum2;
        } else {
          T = crT;
        }
      }
      std::vector<double> target = taut;
      const double extra = spanTotal - tautSum;
      if (extra > 1e-6) {
        const auto radiusAt = [&](size_t i, double L) {
          if (L <= taut[i] + 1e-9)
            return hermite::MinRadius(spans[i]);
          const auto at = hermite::AtLength(ends[i], L, 0.0, &spans[i]);
          return at.met ? hermite::MinRadius(at.span) : 0.0;
        };
        const auto violAt = [&](size_t i, double L) {
          if (cf == nullptr)
            return 0.0;
          if (L <= taut[i] + 1e-9)
            return spanViol(i, {spans[i]}, kInfinity, nullptr);
          const auto at = hermite::AtLength(ends[i], L, 0.0, &spans[i]);
          return at.met ? spanViol(i, {at.span}, kInfinity, nullptr)
                        : std::numeric_limits<double>::infinity();
        };
        std::vector<double> rr(n - 1), vv(n - 1, 0.0);
        for (size_t i = 0; i + 1 < n; i++) {
          rr[i] = radiusAt(i, target[i]);
          vv[i] = violAt(i, target[i]);
        }
        struct Next {
          bool known = false, met = true;
          hermite::Span shape;
          double r = 0.0;
          bool vKnown = false, bound = false;
          double v = 0.0;
        };
        std::vector<Next> next(n - 1);
        const auto stepOn = [&](size_t i, double L,
                                double stopAbove) -> const Next& {
          Next& x = next[i];
          if (!x.known) {
            if (L <= taut[i] + 1e-9) {
              x.shape = spans[i];
            } else {
              const auto at = hermite::AtLength(ends[i], L, 0.0, &spans[i]);
              x.met = at.met;
              x.shape = at.span;
            }
            x.r = x.met ? hermite::MinRadius(x.shape) : 0.0;
            x.known = true;
          }
          if (cf == nullptr || !x.met) {
            x.v = cf == nullptr ? 0.0 : std::numeric_limits<double>::infinity();
            return x;
          }
          if (x.vKnown && (!x.bound || x.v > stopAbove))
            return x;
          bool stopped = false;
          x.v = spanViol(i, {x.shape}, stopAbove, &stopped);
          if (stopped && !(x.v > stopAbove)) {
            x.v = spanViol(i, {x.shape}, kInfinity, nullptr);
            stopped = false;
          }
          x.bound = stopped;
          x.vKnown = true;
          return x;
        };
        constexpr int kSteps = 24;
        const double step = extra / kSteps;
        for (int k = 0; k < kSteps; k++) {
          size_t best = 0;
          double bestMin = -1.0, bestOwn = -1.0, bestR = 0.0;
          double bestV = std::numeric_limits<double>::infinity(), bestVj = 0.0;
          for (size_t j = 0; j + 1 < n; j++) {
            const double stopAbove = cf != nullptr && std::isfinite(bestV)
                                         ? bestV + 1e-9
                                         : kInfinity;
            const Next at = stepOn(j, target[j] + step, stopAbove);
            const double rj = at.r;
            const double vj = at.v;
            double m = rj, mv = vj;
            for (size_t i = 0; i + 1 < n; i++)
              if (i != j) {
                m = std::min(m, rr[i]);
                mv = std::max(mv, vv[i]);
              }
            const bool fewer = cf != nullptr && mv < bestV - 1e-9;
            const bool same = cf == nullptr || mv <= bestV + 1e-9;
            if (fewer ||
                (same && (m > bestMin * (1.0 + 1e-9) ||
                          (m >= bestMin * (1.0 - 1e-9) && rj > bestOwn)))) {
              best = j;
              bestMin = m;
              bestOwn = rj;
              bestR = rj;
              bestV = mv;
              bestVj = vj;
            }
          }
          target[best] += step;
          rr[best] = bestR;
          vv[best] = bestVj;
          next[best] = Next{};
        }
      }
      for (size_t i = 0; i + 1 < n; i++) {
        shape[i] = {spans[i]};
        if (target[i] > taut[i] + 1e-6) {
          bool met = false;
          shape[i] = ShapeAt(ends[i], spans[i], target[i], Rmin, &met);
          if (!met) {
            if (why)
              *why = "the span from " + nodes[i].label + " to " +
                     nodes[i + 1].label + " cannot be made " + Fmt(target[i]) +
                     " mm long";
            return false;
          }
        } else if (Rmin > 0.0 && hermite::MinRadius(spans[i]) < Rmin) {
          bool met = false;
          shape[i] = ShapeAt(ends[i], spans[i], taut[i], Rmin, &met);
        }
      }
    }
  }

  // The centreline: the first stub, the spans, the last stub.
  Solved::Branch& b = out.branch;
  for (const ResolvedNode& nd : nodes)
    b.nodes.push_back(nd.id);
  b.diameterMm = in.odMm;
  b.minBendRadiusMm = Rmin;
  auto& hp = b.hermitePoints;
  auto& ht = b.hermiteTangents;
  if (stubA > 1e-9) {
    hp.push_back(nodes.front().at);
    ht.push_back(glm::dvec3(0.0));
    ht.push_back(glm::dvec3(0.0));
    AddSampleTo(b, nodes.front().at);
  }
  // Stop-to-stop span for each segment (ignoring non-stop / steering nodes).
  std::vector<size_t> prevStop(n, SIZE_MAX), nextStop(n, SIZE_MAX);
  for (size_t i = 0; i < n; i++) {
    if (nodes[i].stop)
      prevStop[i] = i;
    else if (i > 0)
      prevStop[i] = prevStop[i - 1];
  }
  for (size_t i = n; i-- > 0;) {
    if (nodes[i].stop)
      nextStop[i] = i;
    else if (i + 1 < n)
      nextStop[i] = nextStop[i + 1];
  }

  double minR = std::numeric_limits<double>::infinity();
  glm::dvec3 minAt = P.front();
  size_t minSpanIdx = 0;
  double s = stubA;
  b.nodeS.assign(n, 0.0);
  for (size_t i = 0; i + 1 < n; i++) {
    b.nodeS[i] = i == 0 ? 0.0 : s;
    const int perPiece = std::max(
        8, 48 / static_cast<int>(std::max<size_t>(shape[i].size(), 1)));
    for (const hermite::Span& pc : shape[i]) {
      hp.push_back(pc.p0);
      ht.push_back(pc.m0);
      ht.push_back(pc.m1);
      for (int k = 0; k <= perPiece; k++)
        AddSampleTo(b, pc.At(k / static_cast<double>(perPiece)));
    }
    const double L = hermite::Length(shape[i]);
    glm::dvec3 where{0.0};
    const double rad = hermite::MinRadius(shape[i], &where);
    Solved::Segment seg;
    seg.from = nodes[i].id;
    seg.to = nodes[i + 1].id;
    seg.diameterMm = in.odMm;
    const double stubsHere =
        (i == 0 ? stubA : 0.0) + (i + 2 == n ? stubB : 0.0);
    seg.lengthMm = L + stubsHere;
    seg.tautMm = taut[i] + stubsHere;
    seg.reachMm = reach[i] + stubsHere;
    seg.minRadiusMm = std::isinf(rad) ? 0.0 : rad;
    if (!std::isinf(rad))
      seg.tightestAt = where;
    if (prevStop[i] != SIZE_MAX && nextStop[i + 1] != SIZE_MAX)
      seg.span = {nodes[prevStop[i]].id, nodes[nextStop[i + 1]].id};
    out.segs.push_back(seg);
    if (rad < minR) {
      minR = rad;
      minAt = where;
      minSpanIdx = i;
    }
    s += L;
  }
  hp.push_back(P.back());
  if (stubB > 1e-9) {
    ht.push_back(glm::dvec3(0.0));
    ht.push_back(glm::dvec3(0.0));
    hp.push_back(nodes.back().at);
  }
  AddSampleTo(b, nodes.back().at);
  b.lengthMm = s + stubB;
  b.nodeS[n - 1] = b.lengthMm;
  b.minRadiusMm = std::isinf(minR) ? 0.0 : minR;
  out.minR = minR;
  out.minAt = minAt;
  // A run bent tighter than its own radius folds through itself: no tube
  // can be swept along it (the Pipe refuses it), so it does not build --
  // an error, where a bend under the type's minimum is a finding. The 5 %
  // is the swept arcs' own tolerance against the sampled curvature. A span
  // that turns back on itself (MinRadius 0) is the same fold.
  if (!allowFold && !std::isinf(minR) && minR < 1.05 * in.odMm / 2.0) {
    if (why) {
      *why = (minR <= 0.0
                  ? "the run folds back on itself at ("
                  : "the run bends on a " + Fmt(minR) + " mm radius at (") +
             Fmt(minAt.x) + ", " + Fmt(minAt.y) + ", " + Fmt(minAt.z) +
             (minR <= 0.0 ? ")"
                          : "), tighter than its own " + Fmt(in.odMm / 2.0) +
                                " mm radius") +
             ": the tube would fold through itself -- " +
             (out.lengthMode == "taut"
                  ? std::string("move a node so the run turns more gently "
                                "there")
                  : std::string("its length cannot be placed without a "
                                "fold (a span whose ends point along its "
                                "chord, as between two coaxial clips, "
                                "lengthens only by folding back): add a via "
                                "point off the line, or cut it shorter"));
      // Advise which stop turn within 90 degrees avoids the fold.
      double uTaut = 0.0, uReach = 0.0, statedSum = 0.0;
      updateGroupStats(uTaut, uReach, statedSum);
      std::vector<size_t> candStops;
      if (prevStop[minSpanIdx] != SIZE_MAX)
        candStops.push_back(prevStop[minSpanIdx]);
      if (nextStop[minSpanIdx + 1] != SIZE_MAX &&
          (candStops.empty() || candStops.back() != nextStop[minSpanIdx + 1]))
        candStops.push_back(nextStop[minSpanIdx + 1]);
      std::string advice;
      double bestAdviceR = 1.05 * in.odMm / 2.0;
      for (const size_t sk : candStops) {
        const StopDirResult adv =
            BestStopDirection(r, in, P, T, stubA, stubB, sk, nodes[sk].z, 90.0,
                              nullptr, segGroup, groups, taut, reach, uStubs,
                              uTaut, uReach, statedSum, spanViol, nullptr);
        if (adv.improved && adv.angleDeg > 1e-3 && adv.minR >= bestAdviceR) {
          bestAdviceR = adv.minR;
          advice = "; " + nodes[sk].label + " turned " + Fmt(adv.angleDeg) +
                   " degrees toward " + TowardText(nodes[sk].z, adv.dir) +
                   " this span takes its length on a " + Fmt(adv.minR) +
                   " mm radius";
        }
      }
      *why += advice;
    }
    return false;
  }
  return true;
}

// A steering point's node id: above any a route gives its own nodes.
constexpr uint64_t kSteerBase = uint64_t{1} << 62;

// The route-wide bound on steering (docs/assemblies/routing.md#clearance).
struct SteerBudget {
  int left = 8;  // points a route keeps, over its branches
  int kept = 0;  // points kept
  int tried = 0; // points tried
  double reachMm = 0.0;
};

// A branch's probes by declared span (the span from the k-th declared node
// to the next): steering points are not declared.
std::vector<std::vector<Probe>>
ProbesBySpan(const Solved::Branch& b, const std::vector<ResolvedNode>& nodes,
             size_t declaredSpans) {
  std::vector<std::vector<Probe>> out(declaredSpans);
  std::vector<size_t> spanOf(b.nodes.size(), 0);
  size_t d = 0;
  for (size_t k = 0; k < b.nodes.size(); k++) {
    if (b.nodes[k] < kSteerBase && k > 0)
      d++;
    spanOf[k] = std::min(d, declaredSpans - 1);
  }
  std::vector<double> arc;
  const std::vector<Probe> all = BranchProbes(b, nodes, &arc);
  for (size_t i = 0; i < all.size(); i++) {
    size_t k = 0;
    while (k + 1 < b.nodeS.size() && b.nodeS[k + 1] <= arc[i])
      k++;
    out[spanOf[k]].push_back(all[i]);
  }
  return out;
}

// A branch whose blind run comes nearer a body than its clearance
// (docs/assemblies/routing.md#clearance): its length, via directions and
// soft vias placed clear, then steering points added at the worst place,
// moved off the body by the shortfall and a tenth of the diameter, and the
// chain solved again through each as through a soft via (its ball: how far
// it moved). A point is kept only when the branch's worst violation falls;
// one that does not is removed and its span is finished. At most three a
// span and the budget's a route; none further than the reach from the
// blind run. `out` is replaced by the least-violating run found, its
// steering points stripped from its nodes and segments and listed in
// `steered`.
void SteerChain(const Route& r, const ChainIn& in, ChainOut& out,
                const ChainField& cf, SteerBudget& budget,
                std::vector<Solved::Steered>& steered,
                const std::vector<SteerSeed>& seeds = {}) {
  const auto violation = [&](const ChainOut& o, FieldGap* at = nullptr) {
    return cf.Violation(BranchProbes(o.branch, in.nodes), at);
  };
  const ChainOut blind = out;
  double bestV = violation(out);
  if (bestV <= 1e-9 && !(out.minR < in.rMin * (1.0 - 1e-9)))
    return; // clear and round enough blind: that run, bit for bit
  ChainOut best = out;
  std::vector<ResolvedNode> bestNodes = in.nodes;
  // A run is not made clear by bending it tighter than the section allows:
  // one that keeps its minimum radius keeps it, and one already under it
  // gets no tighter.
  const auto roundEnough = [&](const ChainOut& o) {
    const double floor = std::min(in.rMin, best.minR);
    return o.minR >= floor * (1.0 - 1e-9);
  };
  // 2. the length, via directions and soft vias placed clear
  {
    ChainOut placed;
    std::string w;
    if (SolveChain(r, in, placed, &w, &cf) && roundEnough(placed)) {
      const double v = violation(placed);
      if (v < bestV - 1e-6 ||
          (v <= bestV + 1e-6 && placed.minR > best.minR * (1.0 + 1e-9))) {
        best = std::move(placed);
        bestV = v;
      }
    }
  }
  // 3. steering points
  const size_t declared = in.nodes.size() - 1;
  std::vector<int> perSpan(declared, 0);
  std::vector<char> done(declared, 0);
  struct Pt {
    uint64_t id;
    glm::dvec3 from;
    std::string body;
  };
  std::vector<Pt> pts;
  uint64_t nextId = kSteerBase;
  // The span of `best` a place falls in, and the node it follows there.
  const auto placeOf = [&](const glm::dvec3& at) {
    const double sa = NearestArcLength(best.branch, at);
    size_t after = 0;
    while (after + 2 < best.branch.nodeS.size() &&
           best.branch.nodeS[after + 1] <= sa)
      after++;
    return std::pair<double, size_t>{sa, after};
  };
  // the place on the blind run nearest `at`
  const auto onBlind = [&](const glm::dvec3& at) {
    const double sa = NearestArcLength(blind.branch, at);
    const Solved::Branch& b = blind.branch;
    for (size_t k = 0; k + 1 < b.samples.size(); k++)
      if (b.sampleS[k + 1] >= sa) {
        const double f = (sa - b.sampleS[k]) /
                         std::max(1e-12, b.sampleS[k + 1] - b.sampleS[k]);
        return b.samples[k] + f * (b.samples[k + 1] - b.samples[k]);
      }
    return b.samples.empty() ? at : b.samples.back();
  };
  // The points an earlier run kept (a motion's previous sample, the run
  // before a drag), all at once, each free to settle within the clearance
  // and a tenth of the diameter of where it was carried: kept when that
  // run violates no more than the best so far, so a run steered round one
  // side of a body stays on it while it clears there.
  if (!seeds.empty() && budget.left > 0) {
    std::vector<std::pair<double, size_t>> order; // arc length, seed
    std::vector<size_t> afterOf(seeds.size());
    for (size_t k = 0; k < seeds.size(); k++) {
      const auto [sa, after] = placeOf(seeds[k].at);
      afterOf[k] = after;
      order.push_back({sa, k});
    }
    std::stable_sort(order.begin(), order.end());
    if (order.size() > static_cast<size_t>(budget.left))
      order.resize(static_cast<size_t>(budget.left));
    std::vector<ResolvedNode> trial = bestNodes;
    std::vector<Pt> seeded;
    // from the last along the run back, so each goes in after its node
    for (size_t j = order.size(); j-- > 0;) {
      const SteerSeed& sd = seeds[order[j].second];
      ResolvedNode sn;
      sn.id = nextId + j;
      sn.label = "a steering point";
      sn.at = sd.at;
      sn.radiusMm = cf.clearance + 0.1 * in.odMm;
      trial.insert(trial.begin() +
                       static_cast<std::ptrdiff_t>(afterOf[order[j].second]) +
                       1,
                   sn);
      seeded.insert(seeded.begin(), {sn.id, onBlind(sd.at), sd.body});
    }
    nextId += order.size();
    ChainIn tin = in;
    tin.nodes = trial;
    ChainOut o;
    std::string w;
    budget.tried += static_cast<int>(order.size());
    if (SolveChain(r, tin, o, &w, &cf) && roundEnough(o)) {
      const double v = violation(o);
      if (v <= bestV + 1e-6) {
        best = std::move(o);
        bestV = v;
        bestNodes = std::move(trial);
        for (size_t j = 0; j < order.size(); j++)
          perSpan[std::min(afterOf[order[j].second], declared - 1)]++;
        budget.left -= static_cast<int>(order.size());
        budget.kept += static_cast<int>(order.size());
        pts.insert(pts.end(), seeded.begin(), seeded.end());
      }
    }
  }
  while (budget.left > 0 && bestV > 1e-6) {
    // the worst span not finished
    const std::vector<std::vector<Probe>> bySpan =
        ProbesBySpan(best.branch, in.nodes, declared);
    size_t span = SIZE_MAX;
    double worst = 0.0;
    FieldGap g;
    for (size_t k = 0; k < declared; k++) {
      if (done[k] || perSpan[k] >= 3 || bySpan[k].empty())
        continue;
      FieldGap gk;
      const double v = cf.Violation(bySpan[k], &gk);
      if (v > worst + 1e-9) {
        worst = v;
        span = k;
        g = gk;
      }
    }
    if (span == SIZE_MAX)
      break;
    const glm::dvec3 away = cf.field->Away(g.leaf, g.at);
    if (glm::length(away) < 0.5) {
      done[span] = 1;
      continue;
    }
    glm::dvec3 q = g.at + away * (cf.clearance - g.gapMm + 0.1 * in.odMm);
    // no further than the reach from the blind run
    {
      double d = 0.0;
      const double sa = NearestArcLength(blind.branch, q, &d);
      if (d > budget.reachMm) {
        glm::dvec3 on = q;
        for (size_t k = 0; k + 1 < blind.branch.samples.size(); k++)
          if (blind.branch.sampleS[k + 1] >= sa) {
            const double f = (sa - blind.branch.sampleS[k]) /
                             std::max(1e-12, blind.branch.sampleS[k + 1] -
                                                 blind.branch.sampleS[k]);
            on = blind.branch.samples[k] +
                 f * (blind.branch.samples[k + 1] - blind.branch.samples[k]);
            break;
          }
        q = on + (q - on) * (budget.reachMm / d);
      }
    }
    // where it goes: after the node the worst place follows
    const double sa = NearestArcLength(best.branch, g.at);
    size_t after = 0;
    while (after + 2 < best.branch.nodeS.size() &&
           best.branch.nodeS[after + 1] <= sa)
      after++;
    ResolvedNode sn;
    sn.id = nextId++;
    sn.label = "a steering point";
    sn.at = q;
    sn.radiusMm = glm::length(q - g.at);
    std::vector<ResolvedNode> trial = bestNodes;
    trial.insert(trial.begin() + static_cast<std::ptrdiff_t>(after) + 1, sn);
    ChainIn tin = in;
    tin.nodes = trial;
    // the vias where the run kept last passed them, held there: only the
    // new point is searched
    tin.warm = best.moved;
    ChainOut o;
    std::string w;
    budget.tried++;
    double v = std::numeric_limits<double>::infinity();
    if (SolveChain(r, tin, o, &w, &cf) && roundEnough(o))
      v = violation(o);
    if (v < bestV - 1e-3) {
      best = std::move(o);
      bestV = v;
      bestNodes = std::move(trial);
      perSpan[span]++;
      budget.left--;
      budget.kept++;
      pts.push_back({sn.id, g.at, g.body});
    } else {
      done[span] = 1;
    }
  }
  // 4. A clear run that bends tighter than the section allows: a steering
  // point at its tightest place, free inside the steer reach, searched as
  // a soft via is (clear first, then round); kept only while the run stays
  // clear and its tightest bend opens. A run clear blind was the answer
  // even when it failed bend_radius, though a run through one more free
  // point passed both.
  for (int rounding = 0;
       rounding < 3 && budget.left > 0 && bestV <= 1e-6 &&
       std::isfinite(best.minR) && best.minR < in.rMin * (1.0 - 1e-9);
       rounding++) {
    const glm::dvec3 at = best.minAt;
    const auto [sa, after] = placeOf(at);
    (void)sa;
    ResolvedNode sn;
    sn.id = nextId++;
    sn.label = "a steering point";
    sn.at = at;
    sn.radiusMm = budget.reachMm;
    std::vector<ResolvedNode> trial = bestNodes;
    trial.insert(trial.begin() + static_cast<std::ptrdiff_t>(after) + 1, sn);
    ChainIn tin = in;
    tin.nodes = trial;
    tin.warm = best.moved;
    ChainOut o;
    std::string w;
    budget.tried++;
    if (!SolveChain(r, tin, o, &w, &cf) || violation(o) > 1e-6 ||
        !(o.minR > best.minR * (1.0 + 1e-3)))
      break;
    best = std::move(o);
    bestNodes = std::move(trial);
    budget.left--;
    budget.kept++;
    pts.push_back({sn.id, at, std::string()});
  }
  // the steering points out of the nodes and the segments
  if (!pts.empty()) {
    std::vector<glm::dvec3> at(pts.size());
    for (size_t k = 0; k < pts.size(); k++) {
      at[k] = bestNodes[0].at;
      for (const ResolvedNode& nd : bestNodes)
        if (nd.id == pts[k].id)
          at[k] = nd.at;
      for (const auto& [id, p] : best.moved)
        if (id == pts[k].id)
          at[k] = p;
      steered.push_back({at[k], pts[k].from, pts[k].body});
    }
    Solved::Branch& b = best.branch;
    std::vector<uint64_t> ids;
    std::vector<double> ss;
    for (size_t k = 0; k < b.nodes.size(); k++)
      if (b.nodes[k] < kSteerBase) {
        ids.push_back(b.nodes[k]);
        ss.push_back(b.nodeS[k]);
      }
    b.nodes = std::move(ids);
    b.nodeS = std::move(ss);
    std::vector<Solved::Segment> segs;
    for (const Solved::Segment& g2 : best.segs) {
      if (g2.from < kSteerBase) {
        segs.push_back(g2);
      } else {
        Solved::Segment& m = segs.back();
        m.lengthMm += g2.lengthMm;
        m.tautMm += g2.tautMm;
        m.reachMm += g2.reachMm;
        if (g2.minRadiusMm > 0.0 &&
            (m.minRadiusMm <= 0.0 || g2.minRadiusMm < m.minRadiusMm)) {
          m.minRadiusMm = g2.minRadiusMm;
          m.tightestAt = g2.tightestAt;
        }
      }
      segs.back().to = g2.to;
    }
    best.segs = std::move(segs);
    std::vector<std::pair<uint64_t, glm::dvec3>> moved;
    for (const auto& mv : best.moved)
      if (mv.first < kSteerBase)
        moved.push_back(mv);
    best.moved = std::move(moved);
  }
  out = std::move(best);
}

// The bend_radius row of a branch (or of the whole run, a chain's).
Check BendCheck(const Route& r, double minR, const glm::dvec3& minAt,
                double Rmin, const std::string& lengthMode,
                const std::string& where) {
  Check c;
  c.name = "bend_radius";
  c.limit = Rmin;
  if (std::isinf(minR)) {
    c.status = "pass";
    c.note = where + "a straight run: no bend";
    return c;
  }
  c.value = minR;
  c.where = minAt;
  c.status = minR + 1e-6 >= Rmin ? "pass" : "fail";
  c.note = where + "its tightest bend is " + Fmt(minR) + " mm; the " +
           KindName(r.kind) + " bends no tighter than " + Fmt(Rmin) + " mm" +
           (c.status == "pass" ? std::string()
            : lengthMode == "taut"
                ? std::string(": taut, no shape between its ends bends "
                              "gently enough -- move a node")
                : std::string(": its length cannot be placed without a "
                              "fold (a span whose ends point along its "
                              "chord lengthens only by folding back) -- "
                              "add a via point off the line, or cut it "
                              "shorter"));
  return c;
}

// A hose or a cable: its tree in branches, each a chain solved on its own
// (docs/assemblies/routing.md#branching). A breakout's trunk -- its first
// two segments -- passes through it along the Catmull-Rom direction of its
// two neighbours; every further branch leaves it in the direction that
// bends it least. A loom's branch takes the bundle of the wires through it.
// With `around` (a route keeping a clearance) each branch is solved blind,
// the field is asked for the box those runs can read, and a branch that
// comes too near a body is steered (SteerChain); `field` gets the field.
std::shared_ptr<Solved> BuildFlexible(const Route& r, const Section& section,
                                      const std::vector<ResolvedNode>& nodes,
                                      std::shared_ptr<Solved> solved,
                                      std::string* why, const FieldFor* around,
                                      std::shared_ptr<const Field>* field,
                                      SteerBudget& budget,
                                      const std::vector<SteerSeed>* seeds) {
  std::vector<uint64_t> ids;
  for (const ResolvedNode& nd : nodes)
    ids.push_back(nd.id);
  const auto tree = MakeTree(ids, r.segments, why);
  if (!tree)
    return nullptr;
  const size_t n = nodes.size();
  const Tree& t = *tree;
  const auto other = [&](size_t e, size_t u) {
    return t.edges[e].first == u ? t.edges[e].second : t.edges[e].first;
  };
  // The branches: from the first node that is not a run's middle, each
  // walked from a junction (an end or a breakout) to the next.
  struct Br {
    std::vector<size_t> idx, edges;
  };
  std::vector<Br> brs;
  std::vector<size_t> edgeBranch(t.edges.size(), SIZE_MAX);
  {
    size_t root = 0;
    while (root < n && t.Degree(root) == 2)
      root++;
    std::vector<size_t> queue{root};
    for (size_t qi = 0; qi < queue.size(); qi++) {
      const size_t j = queue[qi];
      for (const size_t e0 : t.touching[j]) {
        if (edgeBranch[e0] != SIZE_MAX)
          continue;
        Br b;
        b.idx.push_back(j);
        size_t cur = j, e = e0;
        for (;;) {
          const size_t next = other(e, cur);
          b.idx.push_back(next);
          b.edges.push_back(e);
          edgeBranch[e] = brs.size();
          if (t.Degree(next) != 2) {
            queue.push_back(next);
            break;
          }
          e = t.touching[next][0] == e ? t.touching[next][1]
                                       : t.touching[next][0];
          cur = next;
        }
        brs.push_back(std::move(b));
      }
    }
  }
  // Each wire's path: the unique one through the tree.
  std::vector<std::vector<size_t>> wirePath(section.wires.size()),
      wireEdges(section.wires.size());
  std::vector<std::vector<size_t>> brWires(brs.size());
  const auto indexOf = [&](uint64_t id) {
    for (size_t i = 0; i < n; i++)
      if (nodes[i].id == id)
        return i;
    return SIZE_MAX;
  };
  for (size_t w = 0; w < section.wires.size(); w++) {
    const size_t a = indexOf(section.wires[w].from),
                 z = indexOf(section.wires[w].to);
    std::vector<size_t> parentEdge(n, SIZE_MAX);
    std::vector<bool> seen(n, false);
    std::vector<size_t> stack{a};
    seen[a] = true;
    while (!stack.empty()) {
      const size_t u = stack.back();
      stack.pop_back();
      for (const size_t e : t.touching[u]) {
        const size_t v = other(e, u);
        if (seen[v])
          continue;
        seen[v] = true;
        parentEdge[v] = e;
        stack.push_back(v);
      }
    }
    for (size_t v = z; v != a; v = other(parentEdge[v], v)) {
      wirePath[w].push_back(v);
      wireEdges[w].push_back(parentEdge[v]);
    }
    wirePath[w].push_back(a);
    std::reverse(wirePath[w].begin(), wirePath[w].end());
    for (const size_t e : wireEdges[w]) {
      auto& list = brWires[edgeBranch[e]];
      if (list.empty() || list.back() != w)
        list.push_back(w);
    }
  }
  // Each branch's diameter and how tight it may bend.
  std::vector<double> brD(brs.size()), brR(brs.size());
  for (size_t k = 0; k < brs.size(); k++) {
    if (section.Loom()) {
      if (brWires[k].empty()) {
        if (why)
          *why = "the branch from " + nodes[brs[k].idx.front()].label + " to " +
                 nodes[brs[k].idx.back()].label +
                 " carries no wire: every branch of a loom carries one (give "
                 "a wire that ends there)";
        return nullptr;
      }
      brD[k] = section.BundleMm(brWires[k]);
      brR[k] = section.BundleBendMm(brWires[k]);
    } else {
      brD[k] = section.odMm;
      brR[k] = section.minBendRadiusMm;
    }
  }
  // A breakout's trunk direction: from its first segment's neighbour to its
  // second's (a leaf stop's span starts at its stub's end).
  const auto spanEnd = [&](size_t v, size_t e) {
    if (nodes[v].stop && t.Degree(v) == 1)
      return nodes[v].at +
             nodes[v].z * nodes[v].stubMm.value_or(1.5 * brD[edgeBranch[e]]);
    return nodes[v].at;
  };
  const auto trunk = [&](size_t b) {
    const size_t e1 = t.touching[b][0], e2 = t.touching[b][1];
    const glm::dvec3 d = spanEnd(other(e2, b), e2) - spanEnd(other(e1, b), e1);
    const double l = glm::length(d);
    return l > 1e-9 ? d / l : glm::dvec3(1, 0, 0);
  };
  // the direction leaving breakout b along edge e, when e is its trunk's
  const auto outOf = [&](size_t b, size_t e) -> std::optional<glm::dvec3> {
    if (t.Degree(b) < 3)
      return std::nullopt;
    if (e == t.touching[b][0])
      return -trunk(b);
    if (e == t.touching[b][1])
      return trunk(b);
    return std::nullopt;
  };
  std::vector<ChainOut> outs(brs.size());
  std::vector<ChainIn> ins(brs.size());
  std::vector<size_t> segOfEdge(t.edges.size());
  for (size_t k = 0; k < brs.size(); k++) {
    const Br& b = brs[k];
    ChainIn& in = ins[k];
    for (const size_t i : b.idx)
      in.nodes.push_back(nodes[i]);
    in.odMm = brD[k];
    in.rMin = brR[k];
    const size_t a = b.idx.front(), z = b.idx.back();
    if (t.Degree(a) >= 3) {
      in.t0 = outOf(a, b.edges.front());
      in.free0 = !in.t0;
    }
    if (t.Degree(z) >= 3) {
      if (const auto d = outOf(z, b.edges.back()))
        in.t1 = -*d;
      else
        in.free1 = true;
    }
    if (!SolveChain(r, in, outs[k], why))
      return nullptr;
  }
  // The box a steered run can read: the blind runs grown by how far a
  // steering point may move them (twice the stiffest branch's minimum
  // radius), the clearance, the tube's radius and the horizon.
  if (r.clearanceMm) {
    double rMax = 0.0, rBend = 0.0;
    for (size_t k = 0; k < brs.size(); k++) {
      rMax = std::max(rMax, 0.5 * brD[k]);
      rBend = std::max(rBend, brR[k]);
    }
    budget.reachMm = 2.0 * rBend;
    const double grow =
        budget.reachMm + *r.clearanceMm + rMax + kClearanceHorizonMm;
    for (size_t k = 0; k < brs.size(); k++)
      solved->reads.AddLine(outs[k].branch.samples, grow, grow);
    if (around && *around)
      *field = (*around)(solved->reads);
    if (*field) {
      ChainField cf;
      cf.field = field->get();
      cf.own = (*field)->Own(r);
      cf.clearance = *r.clearanceMm;
      // A loom's branches steered at once, each with the whole budget left
      // (the field is immutable, a branch touches nothing of another's);
      // then taken in branch order, as one after another would spend the
      // budget: a branch that kept fewer points than were left by then
      // never met the bound and is what a serial walk builds, and one that
      // met it is steered again with what is left. The answer does not
      // depend on the threads.
      struct Spec {
        ChainOut out;
        SteerBudget budget;
        std::vector<Solved::Steered> steered;
      };
      // each seed to the branch whose blind run passes nearest it
      std::vector<std::vector<SteerSeed>> brSeeds(brs.size());
      if (seeds)
        for (const SteerSeed& sd : *seeds) {
          size_t bestK = 0;
          double bestD = std::numeric_limits<double>::infinity();
          for (size_t k = 0; k < brs.size(); k++) {
            double d = 0.0;
            (void)NearestArcLength(outs[k].branch, sd.at, &d);
            if (d < bestD) {
              bestD = d;
              bestK = k;
            }
          }
          if (bestD <= budget.reachMm)
            brSeeds[bestK].push_back(sd);
        }
      std::vector<Spec> spec(brs.size());
      parallel::For(brs.size(), [&](size_t k) {
        spec[k].out = outs[k];
        spec[k].budget.left = budget.left;
        spec[k].budget.reachMm = budget.reachMm;
        SteerChain(r, ins[k], spec[k].out, cf, spec[k].budget, spec[k].steered,
                   brSeeds[k]);
      });
      for (size_t k = 0; k < brs.size(); k++) {
        if (spec[k].budget.kept < budget.left) {
          outs[k] = std::move(spec[k].out);
          budget.left -= spec[k].budget.kept;
          budget.kept += spec[k].budget.kept;
          budget.tried += spec[k].budget.tried;
          solved->steered.insert(solved->steered.end(), spec[k].steered.begin(),
                                 spec[k].steered.end());
        } else {
          SteerChain(r, ins[k], outs[k], cf, budget, solved->steered,
                     brSeeds[k]);
        }
      }
    }
  }
  for (size_t k = 0; k < brs.size(); k++) {
    const Br& b = brs[k];
    for (const auto& [id, at] : outs[k].moved)
      for (SolvedNode& sn : solved->nodes)
        if (sn.id == id) {
          sn.soft = true;
          sn.offsetMm = glm::length(at - sn.at);
          sn.at = at;
        }
    for (const ChainOut::Turned& tn : outs[k].turned)
      for (SolvedNode& sn : solved->nodes)
        if (sn.id == tn.id) {
          sn.z = tn.z;
          sn.turnedDeg = tn.deg;
        }
    for (size_t i = 0; i < b.edges.size(); i++)
      segOfEdge[b.edges[i]] = solved->segments.size() + i;
    for (Solved::Segment g : outs[k].segs) {
      g.branch = k;
      solved->segments.push_back(g);
    }
  }
  solved->lengthMode = outs.front().lengthMode;
  double minR = std::numeric_limits<double>::infinity();
  glm::dvec3 minAt{0.0};
  double total = 0.0;
  for (size_t k = 0; k < brs.size(); k++) {
    Solved::Branch br = outs[k].branch;
    br.wires = brWires[k];
    if (section.Loom()) {
      double g = 0.0;
      for (const size_t w : br.wires)
        g += section.wires[w].kgPerM * br.lengthMm; // kg/m * mm = g
      if (!section.sleeve.empty() && section.sleeveOdMm > 0.0)
        g += section.sleeveKgPerM * (br.diameterMm / section.sleeveOdMm) *
             br.lengthMm;
      br.massG = g;
    }
    total += br.lengthMm;
    if (outs[k].minR < minR) {
      minR = outs[k].minR;
      minAt = outs[k].minAt;
    }
    solved->branches.push_back(std::move(br));
  }
  solved->lengthMm = total;
  solved->minRadiusMm = std::isinf(minR) ? 0.0 : minR;
  if (brs.size() == 1) {
    // a chain: its centreline is the run's (Solved::hermitePoints, nodeS)
    const Solved::Branch& b = solved->branches.front();
    solved->tautMm = outs[0].tautTotal;
    solved->reachMm = outs[0].reachTotal;
    solved->hermitePoints = b.hermitePoints;
    solved->hermiteTangents = b.hermiteTangents;
    solved->samples = b.samples;
    solved->sampleS = b.sampleS;
    if (r.segments.empty()) // in the nodes' order
      solved->nodeS = b.nodeS;
  }
  // Each wire's cut length: its path's segments and both ends' connectors.
  for (size_t w = 0; w < section.wires.size(); w++) {
    Solved::WireRun run;
    for (const size_t v : wirePath[w])
      run.path.push_back(nodes[v].id);
    for (const size_t e : wireEdges[w])
      run.cutLengthMm += solved->segments[segOfEdge[e]].lengthMm;
    run.cutLengthMm += nodes[wirePath[w].front()].internalMm.value_or(0.0) +
                       nodes[wirePath[w].back()].internalMm.value_or(0.0);
    solved->wireRuns.push_back(std::move(run));
  }

  if (brs.size() == 1) {
    solved->checks.push_back(BendCheck(r, outs[0].minR, outs[0].minAt, brR[0],
                                       solved->lengthMode, ""));
  } else {
    for (size_t k = 0; k < brs.size(); k++) {
      Check c =
          BendCheck(r, outs[k].minR, outs[k].minAt, brR[k], solved->lengthMode,
                    "the branch from " + nodes[brs[k].idx.front()].label +
                        " to " + nodes[brs[k].idx.back()].label + ": ");
      c.node = nodes[brs[k].idx.back()].id;
      solved->checks.push_back(c);
    }
  }
  if (r.fixedLengthMm) {
    Check c;
    c.name = "does_not_reach";
    c.status = "pass";
    c.value = *r.fixedLengthMm;
    c.limit = outs[0].reachTotal;
    c.note = "its " + Fmt(*r.fixedLengthMm) +
             " mm reaches: the shortest run keeping its " + Fmt(brR[0]) +
             " mm radius is " + Fmt(outs[0].reachTotal) +
             " mm here (arc, straight, arc), the one that bends least " +
             Fmt(outs[0].tautTotal) + " mm";
    solved->checks.push_back(c);
  }
  for (const RouteSpan& sp : r.spans) {
    if (!sp.lengthMm)
      continue;
    double spReach = 0.0, spTaut = 0.0;
    for (const Solved::Segment& g : solved->segments)
      if (g.span && ((g.span->first == sp.from && g.span->second == sp.to) ||
                     (g.span->first == sp.to && g.span->second == sp.from))) {
        spReach += g.reachMm;
        spTaut += g.tautMm;
      }
    if (spReach > 0.0) {
      Check c;
      c.name = "does_not_reach";
      c.status = "pass";
      c.value = *sp.lengthMm;
      c.limit = spReach;
      c.node = sp.to;
      c.span = {sp.from, sp.to};
      c.note = "span " + nodes[indexOf(sp.from)].label + " to " +
               nodes[indexOf(sp.to)].label + "'s " + Fmt(*sp.lengthMm) +
               " mm reaches: the shortest run keeping its radius is " +
               Fmt(spReach) + " mm here (taut " + Fmt(spTaut) + " mm)";
      solved->checks.push_back(c);
    }
  }
  // the diameter at each node: its branch's (a breakout's, its trunk's)
  std::vector<double> diam(n, section.odMm);
  for (size_t k = brs.size(); k-- > 0;)
    for (const size_t i : brs[k].idx)
      diam[i] = brD[k];
  Fit(nodes, diam, *solved);
  Spacing(r, nodes, r.segments.empty() ? nullptr : &t, *solved);
  return solved;
}

} // namespace

double NearestArcLength(const Solved& s, const glm::dvec3& p,
                        double* distance) {
  double best = std::numeric_limits<double>::infinity(), at = 0.0;
  for (size_t k = 0; k + 1 < s.samples.size(); k++) {
    const glm::dvec3 a = s.samples[k], b = s.samples[k + 1], d = b - a;
    const double l2 = glm::dot(d, d);
    const double t =
        l2 > 0.0 ? std::clamp(glm::dot(p - a, d) / l2, 0.0, 1.0) : 0.0;
    const double dist = glm::length(p - (a + d * t));
    if (dist < best) {
      best = dist;
      at = s.sampleS[k] + t * (s.sampleS[k + 1] - s.sampleS[k]);
    }
  }
  if (distance)
    *distance = s.samples.size() == 1 ? glm::length(p - s.samples[0]) : best;
  return at;
}

double NearestArcLength(const Solved::Branch& b, const glm::dvec3& p,
                        double* distance) {
  Solved s;
  s.samples = b.samples;
  s.sampleS = b.sampleS;
  return NearestArcLength(s, p, distance);
}

std::optional<Tree> MakeTree(const Route& r, std::string* why) {
  std::vector<uint64_t> ids;
  for (const RouteNode& n : r.nodes)
    ids.push_back(n.id);
  return MakeTree(ids, r.segments, why);
}

std::optional<Tree>
MakeTree(const std::vector<uint64_t>& ids,
         const std::vector<std::pair<uint64_t, uint64_t>>& segments,
         std::string* why) {
  const auto fail = [&](const std::string& w) -> std::optional<Tree> {
    if (why)
      *why = w;
    return std::nullopt;
  };
  Tree t;
  const size_t n = ids.size();
  t.touching.resize(n);
  const auto indexOf = [&](uint64_t id) {
    for (size_t i = 0; i < n; i++)
      if (ids[i] == id)
        return i;
    return SIZE_MAX;
  };
  if (segments.empty()) {
    for (size_t i = 0; i + 1 < n; i++)
      t.edges.push_back({i, i + 1});
  } else {
    for (const auto& [a, b] : segments) {
      const size_t ia = indexOf(a), ib = indexOf(b);
      if (ia == SIZE_MAX || ib == SIZE_MAX)
        return fail("segment [" + std::to_string(a) + ", " + std::to_string(b) +
                    "] names node " + std::to_string(ia == SIZE_MAX ? a : b) +
                    ", which the route does not have");
      if (ia == ib)
        return fail("segment [" + std::to_string(a) + ", " + std::to_string(b) +
                    "] joins a node to itself");
      t.edges.push_back({ia, ib});
    }
  }
  // a union-find: an edge joining two nodes already joined closes a loop
  std::vector<size_t> up(n);
  for (size_t i = 0; i < n; i++)
    up[i] = i;
  const auto find = [&](size_t i) {
    while (up[i] != i)
      i = up[i] = up[up[i]];
    return i;
  };
  for (size_t e = 0; e < t.edges.size(); e++) {
    const auto [a, b] = t.edges[e];
    const size_t ra = find(a), rb = find(b);
    if (ra == rb)
      return fail("segment [" + std::to_string(ids[a]) + ", " +
                  std::to_string(ids[b]) +
                  "] closes a loop: a route is a tree, so that each wire's "
                  "path from end to end is the only one (split it, or make "
                  "two routes)");
    up[ra] = rb;
    t.touching[a].push_back(e);
    t.touching[b].push_back(e);
  }
  for (size_t i = 1; i < n; i++)
    if (find(i) != find(0))
      return fail("node " + std::to_string(ids[i]) +
                  " is joined to no segment reaching node " +
                  std::to_string(ids[0]) +
                  ": a route is one piece (give its segment, or make it a "
                  "route of its own)");
  return t;
}

namespace {

// The clearance row of a route that keeps one: measured against `field`,
// or unchecked without one; a failing row says what the solve tried.
void ClearanceRow(const Route& r, const std::vector<ResolvedNode>& nodes,
                  const Field* field, const SteerBudget& budget,
                  Solved& solved) {
  Check c;
  if (field == nullptr) {
    c.name = "clearance";
    c.status = "unchecked";
    c.limit = *r.clearanceMm;
    c.note = "this solve was given no bodies to measure against (a live "
             "preview, a probe); route_report measures it";
    solved.checks.push_back(c);
    return;
  }
  const double horizon = *r.clearanceMm + kClearanceHorizonMm;
  c = ClearanceCheck(r, field->Worst(r, solved, nodes, horizon), *r.clearanceMm,
                     horizon);
  if (c.status == "fail") {
    if (r.kind == RouteKind::Rigid)
      c.note += ": a hard line is bent where its via points are, not "
                "steered -- move a via point";
    else
      c.note +=
          ": " +
          (budget.kept == 0 ? std::string("no steering point moved it clear")
                            : std::to_string(budget.kept) + " steering point" +
                                  (budget.kept == 1 ? "" : "s")) +
          " within the " + Fmt(budget.reachMm) +
          " mm it may move (twice its minimum bend radius), " +
          std::to_string(budget.tried) +
          " tried; give it a via beyond, more length, or a smaller "
          "clearance";
  }
  solved.checks.push_back(c);
}

std::shared_ptr<const Solved> BuildWith(const Route& r, const Section& section,
                                        const Resolution& res, std::string* why,
                                        const FieldFor* around,
                                        const std::vector<SteerSeed>* seeds) {
  g_builds++;
  t_builds++;
  auto solved = std::make_shared<Solved>();
  solved->section = section;
  const auto& nodes = res.nodes;
  if (nodes.size() < 2) {
    if (why)
      *why = "a route runs between at least two nodes";
    return nullptr;
  }
  for (size_t i = 0; i < nodes.size(); i++) {
    SolvedNode sn;
    sn.id = nodes[i].id;
    sn.at = nodes[i].at;
    if (nodes[i].stop)
      sn.z = nodes[i].z;
    sn.clip = nodes[i].stop && i > 0 && i + 1 < nodes.size();
    solved->nodes.push_back(sn);
    solved->nodeFrames.push_back(nodes[i].frame);
  }
  if (r.kind != RouteKind::Rigid) {
    SteerBudget budget;
    std::shared_ptr<const Field> field;
    auto built = BuildFlexible(r, section, nodes, solved, why, around, &field,
                               budget, seeds);
    if (built && r.clearanceMm)
      ClearanceRow(r, nodes, field.get(), budget, *built);
    return built;
  }
  solved->lengthMode = "bent";

  // RIGID: line-arc-line on the former. The corners are the ends, the stubs'
  // ends and the via points; a clip does not drive the path, it is checked
  // to sit on a straight (clip_off_straight below).
  const double R = section.formerRadiusMm;
  // A stop at an end keeps `stub` of straight out of its frame before the
  // bend begins, so its corner stands stub + the bend's tangent out along
  // its Z: found by a few passes, the turn depending on where the corner is.
  struct End {
    bool stop = false;
    glm::dvec3 o{0.0}, z{0.0};
    double stub = 0.0;
  };
  // The run leaves a port along its +Z, and arrives at the far one along
  // its -Z: either way the corner stands out along +Z.
  const auto endOf = [&](const ResolvedNode& n) {
    End e;
    e.stop = n.stop;
    e.o = n.at;
    e.z = n.z;
    e.stub = n.stubMm.value_or(1.5 * section.odMm);
    return e;
  };
  const End a = endOf(nodes.front()), b = endOf(nodes.back());
  std::vector<glm::dvec3> vias;
  for (size_t i = 1; i + 1 < nodes.size(); i++)
    if (!nodes[i].stop)
      vias.push_back(nodes[i].at);
  double ta = 0.0, tb = 0.0;
  std::vector<glm::dvec3> pts;
  const auto assemble = [&](bool final) {
    pts.clear();
    pts.push_back(a.o);
    if (a.stop)
      pts.push_back(a.o + a.z * (a.stub + ta));
    pts.insert(pts.end(), vias.begin(), vias.end());
    if (b.stop)
      pts.push_back(b.o + b.z * (b.stub + tb));
    pts.push_back(b.o);
    // a stub corner on its origin (stub 0 and no turn) is no corner
    if (final)
      pts.erase(std::unique(pts.begin(), pts.end(),
                            [](const glm::dvec3& p, const glm::dvec3& q) {
                              return glm::length(p - q) < 1e-9;
                            }),
                pts.end());
  };
  // The tangent length of the bend at corner i. At an end's stub corner the
  // run comes out of the frame along its Z (into the far one along -Z):
  // that, not the difference of two points, is the turn's incoming (or
  // outgoing) direction -- with a stub of 0 the corner starts ON the origin,
  // and a zero-length difference read as no bend lost the first leg.
  const auto tangentAt = [&](size_t i) {
    if (i == 0 || i + 1 >= pts.size())
      return 0.0;
    glm::dvec3 u = pts[i] - pts[i - 1], v = pts[i + 1] - pts[i];
    if (a.stop && i == 1)
      u = a.z;
    if (b.stop && i + 2 == pts.size())
      v = -b.z;
    if (glm::length(u) < 1e-9 || glm::length(v) < 1e-9)
      return 0.0;
    const double turn =
        std::atan2(glm::length(glm::cross(u, v)), glm::dot(u, v));
    return turn < M_PI - 1e-3 ? R * std::tan(turn / 2.0) : 0.0;
  };
  for (int pass = 0; pass < 12; pass++) {
    assemble(false);
    const double na = a.stop ? tangentAt(1) : 0.0;
    const double nb = b.stop ? tangentAt(pts.size() - 2) : 0.0;
    const bool done = std::abs(na - ta) < 1e-9 && std::abs(nb - tb) < 1e-9;
    ta = na;
    tb = nb;
    if (done)
      break;
  }
  assemble(true);
  std::string bendWhy;
  const auto plan = bentpath::Build(pts, R, &bendWhy);
  if (!plan) {
    if (why)
      *why = "the line cannot be bent on its " + Fmt(R) +
             " mm former: " + bendWhy +
             " (the points are the ends, each stop's stub end and "
             "the via points, in order)";
    return nullptr;
  }
  solved->corners = pts;
  solved->formerRadiusMm = R;
  solved->lengthMm = plan->length;
  solved->minRadiusMm = plan->bends.empty() ? 0.0 : R;
  for (const bentpath::Bend& bd : plan->bends)
    solved->bends.push_back({bd.angleDeg, bd.straightBefore, bd.rollDeg});

  // bend_radius: the former against the tube's minimum.
  {
    Check c;
    c.name = "bend_radius";
    c.limit = section.minBendRadiusMm;
    if (plan->bends.empty()) {
      c.status = "pass";
      c.note = "a straight run: no bend";
    } else {
      c.value = R;
      c.where = plan->bends.front().corner;
      c.status = R + 1e-9 >= section.minBendRadiusMm ? "pass" : "fail";
      c.note = "bent on a " + Fmt(R) +
               " mm former; the tube bends no "
               "tighter than " +
               Fmt(section.minBendRadiusMm) + " mm";
    }
    solved->checks.push_back(c);
  }
  // The centreline sampled (an arc every few degrees), each node's arc
  // length along it, and the segments between consecutive nodes.
  for (const bentpath::Piece& pc : plan->pieces) {
    if (!pc.arc) {
      AddSample(*solved, pc.a);
      AddSample(*solved, pc.b);
      continue;
    }
    const glm::dvec3 c = Circumcentre(pc.a, pc.mid, pc.b);
    const glm::dvec3 u = pc.a - c, w = pc.b - c;
    const double ang =
        std::atan2(glm::length(glm::cross(u, w)), glm::dot(u, w));
    const glm::dvec3 axis = glm::normalize(glm::cross(u, w));
    const int steps = std::max(2, static_cast<int>(std::ceil(ang / 0.05)));
    for (int k = 0; k <= steps; k++) {
      const double t = ang * k / steps;
      AddSample(*solved,
                c + u * std::cos(t) + glm::cross(axis, u) * std::sin(t));
    }
  }
  solved->nodeS.resize(nodes.size());
  for (size_t i = 0; i < nodes.size(); i++)
    solved->nodeS[i] = i == 0 ? 0.0
                       : i + 1 == nodes.size()
                           ? plan->length
                           : NearestArcLength(*solved, nodes[i].at);
  std::vector<size_t> prevStop(nodes.size(), SIZE_MAX),
      nextStop(nodes.size(), SIZE_MAX);
  for (size_t i = 0; i < nodes.size(); i++) {
    if (nodes[i].stop)
      prevStop[i] = i;
    else if (i > 0)
      prevStop[i] = prevStop[i - 1];
  }
  for (size_t i = nodes.size(); i-- > 0;) {
    if (nodes[i].stop)
      nextStop[i] = i;
    else if (i + 1 < nodes.size())
      nextStop[i] = nextStop[i + 1];
  }
  for (size_t i = 0; i + 1 < nodes.size(); i++) {
    Solved::Segment seg;
    seg.from = nodes[i].id;
    seg.to = nodes[i + 1].id;
    seg.lengthMm = solved->nodeS[i + 1] - solved->nodeS[i];
    seg.diameterMm = section.odMm;
    if (prevStop[i] != SIZE_MAX && nextStop[i + 1] != SIZE_MAX)
      seg.span = {nodes[prevStop[i]].id, nodes[nextStop[i + 1]].id};
    for (const bentpath::Bend& bd : plan->bends) {
      const double sb = NearestArcLength(*solved, bd.corner);
      if (sb >= solved->nodeS[i] - 1e-9 && sb <= solved->nodeS[i + 1] + 1e-9) {
        seg.minRadiusMm = R;
        seg.tightestAt = bd.corner;
      }
    }
    solved->segments.push_back(seg);
  }
  // clip_off_straight: a clip on a hard line sits on a straight, its axis
  // along it.
  const double posTol = 0.05 * section.odMm, angTolDeg = 1.0;
  for (size_t i = 1; i + 1 < nodes.size(); i++) {
    if (!nodes[i].stop)
      continue;
    const ResolvedNode& n = nodes[i];
    double best = 1e300;
    const bentpath::Piece* on = nullptr;
    for (const bentpath::Piece& pc : plan->pieces) {
      if (pc.arc)
        continue;
      const double d = SegmentDistance(n.at, pc.a, pc.b);
      if (d < best) {
        best = d;
        on = &pc;
      }
    }
    Check c;
    c.name = "clip_off_straight";
    c.node = n.id;
    c.where = n.at;
    c.limit = posTol;
    if (on == nullptr) {
      c.status = "fail";
      c.note = "clip " + n.label + ": the line has no straight to sit on";
    } else {
      const glm::dvec3 dir = glm::normalize(on->b - on->a);
      const double angDeg = angles::ToDegrees(
          std::acos(std::clamp(std::abs(glm::dot(dir, n.z)), 0.0, 1.0)));
      c.value = best;
      if (best > posTol) {
        c.status = "fail";
        c.note = "clip " + n.label + " is " + Fmt(best) +
                 " mm off the nearest straight (within " + Fmt(posTol) +
                 " mm, 5% of the diameter, passes): move a via point so a "
                 "straight runs through it";
      } else if (angDeg > angTolDeg) {
        c.status = "fail";
        c.note = "clip " + n.label + "'s axis is " + Fmt(angDeg) +
                 " degrees off the straight through it (within 1 passes)";
      } else {
        c.status = "pass";
        c.note = "clip " + n.label + " on a straight";
      }
    }
    solved->checks.push_back(c);
  }
  Fit(nodes, std::vector<double>(nodes.size(), section.odMm), *solved);
  Spacing(r, nodes, nullptr, *solved);
  // one branch, end to end: what the part and the report read alike
  Solved::Branch line;
  for (const ResolvedNode& nd : nodes)
    line.nodes.push_back(nd.id);
  line.lengthMm = plan->length;
  line.diameterMm = section.odMm;
  line.minBendRadiusMm = section.minBendRadiusMm;
  line.minRadiusMm = solved->minRadiusMm;
  line.samples = solved->samples;
  line.sampleS = solved->sampleS;
  line.nodeS = solved->nodeS;
  solved->branches.push_back(std::move(line));
  if (r.clearanceMm) {
    // measured, never steered
    const double grow =
        *r.clearanceMm + 0.5 * section.odMm + kClearanceHorizonMm;
    solved->reads.AddLine(solved->samples, grow, grow);
    std::shared_ptr<const Field> field;
    if (around && *around)
      field = (*around)(solved->reads);
    ClearanceRow(r, nodes, field.get(), SteerBudget{}, *solved);
  }
  return solved;
}

} // namespace

std::shared_ptr<const Solved> Build(const Route& r, const Section& section,
                                    const Resolution& res, std::string* why,
                                    const Field* around,
                                    const std::vector<SteerSeed>* seeds) {
  if (around == nullptr)
    return BuildWith(r, section, res, why, nullptr, seeds);
  const FieldFor given = [around](const Reach&) {
    return std::shared_ptr<const Field>(std::shared_ptr<const Field>(), around);
  };
  return BuildWith(r, section, res, why, &given, seeds);
}

std::shared_ptr<const Solved>
BuildAround(const Route& r, const Section& section, const Resolution& res,
            std::string* why, const FieldFor& around,
            const std::vector<SteerSeed>* seeds) {
  return BuildWith(r, section, res, why, &around, seeds);
}

namespace {
// Thrown by BlindReads' field request to stop the build there.
struct ReadsTaken {};
} // namespace

Reach BlindReads(const Route& r, const Section& section,
                 const Resolution& nodes) {
  if (!r.clearanceMm)
    return {};
  Reach out;
  const FieldFor take =
      [&out](const Reach& reads) -> std::shared_ptr<const Field> {
    out = reads;
    throw ReadsTaken{};
  };
  std::string why;
  try {
    (void)BuildWith(r, section, nodes, &why, &take, nullptr);
  } catch (const ReadsTaken&) {
  }
  g_builds--; // a look ahead, not a build: BuildCount counts solves
  t_builds--;
  return out;
}

std::vector<SteerSeed> CarrySteering(const Solved& s, const Resolution& to) {
  std::vector<SteerSeed> out;
  if (s.nodeFrames.size() != s.nodes.size())
    return out;
  for (const Solved::Steered& st : s.steered) {
    // the declared node nearest it, where the solve read it
    size_t closest = SIZE_MAX;
    double closestD = std::numeric_limits<double>::infinity();
    for (size_t i = 0; i < s.nodes.size(); i++) {
      const glm::dvec3 at(s.nodeFrames[i][3]);
      const double d = glm::length(st.at - at);
      if (d < closestD) {
        closestD = d;
        closest = i;
      }
    }
    if (closest == SIZE_MAX)
      continue;
    for (const ResolvedNode& n : to.nodes)
      if (n.id == s.nodes[closest].id) {
        const glm::dmat4 carry = n.frame * glm::inverse(s.nodeFrames[closest]);
        out.push_back({glm::dvec3(carry * glm::dvec4(st.at, 1.0)), st.body});
      }
  }
  return out;
}

std::vector<DirectionAdvice> AdviseDirections(const Route& r,
                                              const Section& section,
                                              const Resolution& res,
                                              const Solved* solved) {
  std::vector<DirectionAdvice> out;
  if (r.kind == RouteKind::Rigid)
    return out;
  const auto& nodes = res.nodes;
  if (nodes.size() < 2)
    return out;
  std::vector<uint64_t> ids;
  ids.reserve(nodes.size());
  for (const ResolvedNode& nd : nodes)
    ids.push_back(nd.id);
  std::string why;
  const auto tree = MakeTree(ids, r.segments, &why);
  if (!tree)
    return out;
  const Tree& t = *tree;
  const size_t n = nodes.size();
  const auto other = [&](size_t e, size_t u) {
    return t.edges[e].first == u ? t.edges[e].second : t.edges[e].first;
  };
  struct Br {
    std::vector<size_t> idx, edges;
  };
  std::vector<Br> brs;
  std::vector<size_t> edgeBranch(t.edges.size(), SIZE_MAX);
  {
    size_t root = 0;
    while (root < n && t.Degree(root) == 2)
      root++;
    std::vector<size_t> queue{root};
    for (size_t qi = 0; qi < queue.size(); qi++) {
      const size_t j = queue[qi];
      for (const size_t e0 : t.touching[j]) {
        if (edgeBranch[e0] != SIZE_MAX)
          continue;
        Br b;
        b.idx.push_back(j);
        size_t cur = j, e = e0;
        for (;;) {
          const size_t next = other(e, cur);
          b.idx.push_back(next);
          b.edges.push_back(e);
          edgeBranch[e] = brs.size();
          if (t.Degree(next) != 2) {
            queue.push_back(next);
            break;
          }
          e = t.touching[next][0] == e ? t.touching[next][1]
                                       : t.touching[next][0];
          cur = next;
        }
        brs.push_back(std::move(b));
      }
    }
  }
  const auto indexOf = [&](uint64_t id) {
    for (size_t i = 0; i < n; i++)
      if (nodes[i].id == id)
        return i;
    return SIZE_MAX;
  };
  std::vector<std::vector<size_t>> brWires(brs.size());
  for (size_t w = 0; w < section.wires.size(); w++) {
    const size_t a = indexOf(section.wires[w].from),
                 z = indexOf(section.wires[w].to);
    if (a == SIZE_MAX || z == SIZE_MAX)
      continue;
    std::vector<size_t> parentEdge(n, SIZE_MAX);
    std::vector<bool> seen(n, false);
    std::vector<size_t> stack{a};
    seen[a] = true;
    while (!stack.empty()) {
      const size_t u = stack.back();
      stack.pop_back();
      for (const size_t e : t.touching[u]) {
        const size_t v = other(e, u);
        if (seen[v])
          continue;
        seen[v] = true;
        parentEdge[v] = e;
        stack.push_back(v);
      }
    }
    for (size_t v = z; v != a && parentEdge[v] != SIZE_MAX;
         v = other(parentEdge[v], v)) {
      auto& list = brWires[edgeBranch[parentEdge[v]]];
      if (list.empty() || list.back() != w)
        list.push_back(w);
    }
  }
  std::vector<double> brD(brs.size()), brR(brs.size());
  for (size_t k = 0; k < brs.size(); k++) {
    if (section.Loom()) {
      if (brWires[k].empty())
        return out;
      brD[k] = section.BundleMm(brWires[k]);
      brR[k] = section.BundleBendMm(brWires[k]);
    } else {
      brD[k] = section.odMm;
      brR[k] = section.minBendRadiusMm;
    }
  }
  const auto spanEnd = [&](size_t v, size_t e) {
    if (nodes[v].stop && t.Degree(v) == 1)
      return nodes[v].at +
             nodes[v].z * nodes[v].stubMm.value_or(1.5 * brD[edgeBranch[e]]);
    return nodes[v].at;
  };
  const auto trunk = [&](size_t b) {
    const size_t e1 = t.touching[b][0], e2 = t.touching[b][1];
    const glm::dvec3 d = spanEnd(other(e2, b), e2) - spanEnd(other(e1, b), e1);
    const double l = glm::length(d);
    return l > 1e-9 ? d / l : glm::dvec3(1, 0, 0);
  };
  const auto outOf = [&](size_t b, size_t e) -> std::optional<glm::dvec3> {
    if (t.Degree(b) < 3)
      return std::nullopt;
    if (e == t.touching[b][0])
      return -trunk(b);
    if (e == t.touching[b][1])
      return trunk(b);
    return std::nullopt;
  };

  for (size_t k = 0; k < brs.size(); k++) {
    const Br& b = brs[k];
    ChainIn in;
    for (const size_t i : b.idx)
      in.nodes.push_back(nodes[i]);
    in.odMm = brD[k];
    in.rMin = brR[k];
    const size_t a = b.idx.front(), z = b.idx.back();
    if (t.Degree(a) >= 3) {
      in.t0 = outOf(a, b.edges.front());
      in.free0 = !in.t0;
    }
    if (t.Degree(z) >= 3) {
      if (const auto d = outOf(z, b.edges.back()))
        in.t1 = -*d;
      else
        in.free1 = true;
    }
    // Check which segments on branch `k` failed bend_radius or folded.
    ChainOut diag;
    std::string dw;
    if (!SolveChain(r, in, diag, &dw, nullptr, /*allowFold=*/true))
      continue;
    std::vector<double> segR(diag.segs.size(), 0.0);
    if (solved && k < solved->branches.size()) {
      for (size_t si = 0; si < diag.segs.size(); si++) {
        double rSeg = diag.segs[si].minRadiusMm;
        for (const Solved::Segment& sg : solved->segments)
          if (sg.branch == k && sg.from == diag.segs[si].from &&
              sg.to == diag.segs[si].to) {
            rSeg = sg.minRadiusMm;
            break;
          }
        segR[si] = rSeg;
      }
    } else {
      for (size_t si = 0; si < diag.segs.size(); si++)
        segR[si] = diag.segs[si].minRadiusMm;
    }
    const size_t bn = in.nodes.size();
    std::vector<size_t> prevStop(bn, SIZE_MAX), nextStop(bn, SIZE_MAX);
    for (size_t i = 0; i < bn; i++) {
      if (in.nodes[i].stop)
        prevStop[i] = i;
      else if (i > 0)
        prevStop[i] = prevStop[i - 1];
    }
    for (size_t i = bn; i-- > 0;) {
      if (in.nodes[i].stop)
        nextStop[i] = i;
      else if (i + 1 < bn)
        nextStop[i] = nextStop[i + 1];
    }
    std::vector<char> adviseStop(bn, 0);
    const double foldLim = 1.05 * in.odMm / 2.0;
    for (size_t si = 0; si < diag.segs.size(); si++) {
      const double sr = segR[si];
      const bool segFailed =
          (sr > 0.0 && sr < brR[k] - 1e-6) ||
          (diag.segs[si].tightestAt.has_value() && sr < foldLim);
      if (!segFailed)
        continue;
      if (prevStop[si] != SIZE_MAX)
        adviseStop[prevStop[si]] = 1;
      if (nextStop[si + 1] != SIZE_MAX)
        adviseStop[nextStop[si + 1]] = 1;
    }
    // Prepare P, T, groups, etc., at the solved state for BestStopDirection.
    const double defaultStub = 1.5 * in.odMm;
    std::vector<glm::dvec3> P(bn), T(bn);
    double stubA = 0.0, stubB = 0.0;
    for (size_t i = 0; i < bn; i++) {
      P[i] = in.nodes[i].at;
      if (in.nodes[i].stop && (i == 0 || i + 1 == bn)) {
        const double st = in.nodes[i].stubMm.value_or(defaultStub);
        P[i] = in.nodes[i].at + in.nodes[i].z * st;
        (i == 0 ? stubA : stubB) = st;
      }
    }
    const auto dirV = [](const glm::dvec3& v, const glm::dvec3& fallback) {
      const double l = glm::length(v);
      return l > 1e-9 ? v / l : fallback;
    };
    for (size_t i = 0; i < bn; i++) {
      const glm::dvec3 prev = P[i > 0 ? i - 1 : i],
                       next = P[i + 1 < bn ? i + 1 : i];
      if (in.nodes[i].stop && i == 0)
        T[i] = in.nodes[i].z;
      else if (in.nodes[i].stop && i + 1 == bn)
        T[i] = -in.nodes[i].z;
      else if (in.nodes[i].stop)
        T[i] = glm::dot(in.nodes[i].z, next - prev) >= 0.0 ? in.nodes[i].z
                                                           : -in.nodes[i].z;
      else if (i == 0 && in.t0)
        T[i] = *in.t0;
      else if (i + 1 == bn && in.t1)
        T[i] = *in.t1;
      else
        T[i] = dirV(next - prev, glm::dvec3(1, 0, 0));
    }
    if (in.free0)
      T[0] = FreeDirection(P[0], P[1], T[1], true);
    if (in.free1)
      T[bn - 1] = FreeDirection(P[bn - 2], P[bn - 1], T[bn - 2], false);
    std::vector<double> taut(bn - 1), reach(bn - 1);
    for (size_t i = 0; i + 1 < bn; i++) {
      const hermite::Ends e{P[i], T[i], P[i + 1], T[i + 1]};
      const hermite::Span sp = hermite::Taut(e);
      taut[i] = hermite::Length(sp);
      const hermite::Csc c =
          hermite::ArcStraightArc(e, std::max(in.rMin, 1e-3));
      reach[i] = c.ok ? std::min(c.lengthMm, taut[i]) : taut[i];
    }
    std::vector<int> segGroup(bn - 1, -1);
    std::vector<StatedGroup> groups;
    for (const RouteSpan& sp : r.spans) {
      size_t ia = SIZE_MAX, ib = SIZE_MAX;
      for (size_t i = 0; i < bn; i++) {
        if (in.nodes[i].id == sp.from)
          ia = i;
        if (in.nodes[i].id == sp.to)
          ib = i;
      }
      if (ia == SIZE_MAX || ib == SIZE_MAX)
        continue;
      const size_t lo = std::min(ia, ib), hi = std::max(ia, ib);
      StatedGroup g;
      g.lo = lo;
      g.hi = hi;
      g.from = sp.from;
      g.to = sp.to;
      g.slackPct = sp.slackPct;
      g.lengthMm = sp.lengthMm;
      g.stubs = (lo == 0 ? stubA : 0.0) + (hi == bn - 1 ? stubB : 0.0);
      for (size_t i = lo; i < hi; i++) {
        segGroup[i] = static_cast<int>(groups.size());
        g.tautCurve += taut[i];
        g.reachCurve += reach[i];
      }
      g.targetTotal = g.lengthMm ? *g.lengthMm
                                 : (g.tautCurve + g.stubs) *
                                       (1.0 + g.slackPct.value_or(0.0) / 100.0);
      g.targetCurve = g.targetTotal - g.stubs;
      groups.push_back(g);
    }
    double uTaut = 0.0, uReach = 0.0, statedSum = 0.0;
    for (const StatedGroup& g : groups)
      statedSum += g.targetTotal;
    for (size_t i = 0; i + 1 < bn; i++)
      if (segGroup[i] < 0) {
        uTaut += taut[i];
        uReach += reach[i];
      }
    const double uStubs =
        (segGroup[0] < 0 ? stubA : 0.0) + (segGroup[bn - 2] < 0 ? stubB : 0.0);
    const std::function<double(size_t, const hermite::Pieces&, double, bool*)>
        noViol;
    for (size_t sk = 0; sk < bn; sk++) {
      if (!adviseStop[sk])
        continue;
      const StopDirResult adv =
          BestStopDirection(r, in, P, T, stubA, stubB, sk, in.nodes[sk].z, 90.0,
                            nullptr, segGroup, groups, taut, reach, uStubs,
                            uTaut, uReach, statedSum, noViol, nullptr);
      bool dup = false;
      for (const DirectionAdvice& ex : out)
        if (ex.node == in.nodes[sk].id)
          dup = true;
      if (!dup) {
        DirectionAdvice d;
        d.node = in.nodes[sk].id;
        d.direction = adv.dir;
        d.angleDeg = adv.angleDeg;
        d.radiusMm = std::isinf(adv.minR) ? 0.0 : adv.minR;
        out.push_back(d);
      }
    }
  }
  return out;
}

uint64_t BuildCount() { return g_builds.load(); }
uint64_t ThreadBuildCount() { return t_builds; }

} // namespace route
