// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/RouteSolve.h"

#include "core/Angles.h"
#include "core/BentPath.h"
#include "core/Document.h"
#include "core/InputHash.h"
#include "core/RouteHermite.h"
#include "core/features/FrameFeature.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <functional>
#include <limits>

namespace route {

namespace {

std::atomic<uint64_t> g_builds{0};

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
  if (!r.type.empty()) {
    const RouteType* t = FindType(project, r.type);
    if (t == nullptr)
      return fail("no route type '" + r.type +
                  "' in the library; the nearest are: " +
                  NearTypeNames(project, r.type) + " (list_route_types)");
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
  if (r.kind == RouteKind::Rigid && (r.slackPct || r.fixedLengthMm))
    return "a rigid line is as long as its bends make it: `slack_pct` and "
           "`fixed_length_mm` are a hose's or a cable's";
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
  if (r.nodes.size() < 2)
    return "a route runs between at least two nodes: a stop {stop: "
           "{occurrence, frame}} or a via point {via: {occurrence, "
           "point_mm}} at each end";
  for (size_t i = 0; i < r.nodes.size(); i++)
    for (size_t j = i + 1; j < r.nodes.size(); j++)
      if (r.nodes[i].id == r.nodes[j].id)
        return "two nodes share id " + std::to_string(r.nodes[i].id);
  if (!r.type.empty() && r.section.odMm > 0.0)
    return "a route names a `type` OR states its section in full, not both: "
           "the type is the catalogue entry its numbers come from";
  if (r.type.empty() && !(r.section.odMm > 0.0))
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
      if (const Document* part = LeafPart(asmDoc, n.at, parts, assemblies))
        if (const auto* fr = dynamic_cast<const FrameFeature*>(
                part->FindFeatureById(n.at.anchor.frameId));
            fr != nullptr && fr->route) {
          rn.boreMm = fr->route->boreMm.value;
          if (fr->route->stubMm)
            rn.stubMm = fr->route->stubMm->value;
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
    }
    h.U64(rn.id);
    h.U64(rn.stop ? 1 : 0);
    HashVec(h, rn.at);
    HashVec(h, rn.z);
    h.F64(rn.boreMm.value_or(-1.0));
    h.F64(rn.stubMm.value_or(-1.0));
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

// The checks every kind makes: each stop's fit, and -- when the route
// declares a longest unsupported run -- the spacing of its stops along the
// centreline (Solved::nodeS).
void FitAndSpacing(const Route& r, const Section& section,
                   const std::vector<ResolvedNode>& nodes, Solved& solved) {
  for (const ResolvedNode& n : nodes) {
    if (!n.stop)
      continue;
    Check c;
    c.name = "fit";
    c.node = n.id;
    c.where = n.at;
    c.value = section.odMm;
    if (!n.boreMm) {
      c.status = "unchecked";
      c.note = "stop " + n.label +
               "'s frame has no route bore (a Frame's "
               "`route: {bore_mm}`), so its fit is unchecked";
    } else {
      c.limit = *n.boreMm;
      c.status = section.odMm <= *n.boreMm + 1e-9 ? "pass" : "fail";
      c.note = "the run's " + Fmt(section.odMm) + " mm through stop " +
               n.label + "'s " + Fmt(*n.boreMm) + " mm bore";
    }
    solved.checks.push_back(c);
  }
  if (!r.maxUnsupportedMm)
    return;
  // Between consecutive stops (ports and clips): a via point holds nothing.
  Check c;
  c.name = "clip_spacing";
  c.limit = *r.maxUnsupportedMm;
  double longest = -1.0;
  size_t from = 0, to = 0, prev = SIZE_MAX;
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
  if (longest < 0.0) {
    c.status = "unchecked";
    c.note = "the run has fewer than two stops: nothing holds it to measure "
             "between";
  } else {
    c.value = longest;
    c.node = nodes[to].id;
    c.where = nodes[from].at + 0.5 * (nodes[to].at - nodes[from].at);
    const double mid = 0.5 * (solved.nodeS[from] + solved.nodeS[to]);
    for (size_t k = 0; k + 1 < solved.samples.size(); k++)
      if (solved.sampleS[k + 1] >= mid) {
        c.where = solved.samples[k];
        break;
      }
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
// section between its neighbours.
double MinimiseScalar(const std::function<double(double)>& f, double lo,
                      double hi) {
  constexpr int n = 8;
  int best = 0;
  double fb = std::numeric_limits<double>::infinity();
  for (int i = 0; i <= n; i++) {
    const double v = f(lo + (hi - lo) * i / n);
    if (v < fb - 1e-15) {
      fb = v;
      best = i;
    }
  }
  const double h = (hi - lo) / n;
  double a = lo + h * std::max(best - 1, 0), b = lo + h * std::min(best + 1, n);
  constexpr double kR = 0.6180339887498949;
  double c = b - kR * (b - a), d = a + kR * (b - a);
  double fc = f(c), fd = f(d);
  for (int i = 0; i < 14; i++) {
    if (fc < fd) {
      b = d;
      d = c;
      fd = fc;
      c = b - kR * (b - a);
      fc = f(c);
    } else {
      a = c;
      c = d;
      fc = fd;
      d = a + kR * (b - a);
      fd = f(d);
    }
  }
  const double x = 0.5 * (a + b);
  return f(x) <= fb ? x : lo + h * best;
}

// A hose or a cable: one cubic Hermite span per pair of consecutive nodes
// (docs/assemblies/routing.md#flexible-routes).
std::shared_ptr<Solved> BuildFlexible(const Route& r, const Section& section,
                                      const std::vector<ResolvedNode>& nodes,
                                      std::shared_ptr<Solved> solved,
                                      std::string* why) {
  const size_t n = nodes.size();
  const double defaultStub = 1.5 * section.odMm;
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
    else // a via point: Catmull-Rom; at an end, toward its neighbour
      T[i] = chord;
  }
  for (size_t i = 0; i + 1 < n; i++)
    if (glm::length(P[i + 1] - P[i]) < 1e-6) {
      if (why)
        *why = "nodes " + nodes[i].label + " and " + nodes[i + 1].label +
               " meet at one point (a stop's stub end counts): the run has "
               "nothing to span between them";
      return nullptr;
    }

  std::vector<hermite::Ends> ends(n - 1);
  std::vector<hermite::Span> spans(n - 1);
  std::vector<double> taut(n - 1);
  double tautSum = 0.0;
  for (size_t i = 0; i + 1 < n; i++) {
    ends[i] = {P[i], T[i], P[i + 1], T[i + 1]};
    spans[i] = hermite::Taut(ends[i]);
    taut[i] = hermite::Length(spans[i]);
    tautSum += taut[i];
  }
  const double stubs = stubA + stubB;
  const double tautTotal = tautSum + stubs;
  double spanTotal = tautSum;
  if (r.fixedLengthMm) {
    solved->lengthMode = "fixed";
    if (*r.fixedLengthMm < tautTotal - 1e-6) {
      if (why)
        *why = "does_not_reach: its fixed length " + Fmt(*r.fixedLengthMm) +
               " mm is " + Fmt(tautTotal - *r.fixedLengthMm) +
               " mm short of the " + Fmt(tautTotal) +
               " mm the run takes taut where its parts stand now: cut it "
               "longer, or move its ends closer";
      return nullptr;
    }
    spanTotal = *r.fixedLengthMm - stubs;
  } else if (r.slackPct && *r.slackPct > 0.0) {
    solved->lengthMode = "slack";
    spanTotal = tautTotal * (1.0 + *r.slackPct / 100.0) - stubs;
  } else {
    solved->lengthMode = "taut";
  }
  const double Rmin = section.minBendRadiusMm;
  // The extra length goes where it bends the run least: in equal steps,
  // each to the span whose taking it leaves the route's tightest radius
  // largest. (Shared in proportion to taut length, a long near-straight
  // span took most of it, and a cubic whose ends point along its chord can
  // only lengthen by folding back: a cusp.)
  // A via point holds the run's position, not its direction. Taut, the
  // run passes it along the Catmull-Rom direction; given length to place,
  // each via's direction turns (up to ~70 degrees, two angles, by golden
  // sections) to the one whose two spans, sharing their length, bend
  // least tightly: a cubic whose ends are held along its chord could only
  // take the length by folding.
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
      double ga = 0.0, gb = 0.0;
      const auto score = [&](double a, double b) {
        const glm::dvec3 d =
            glm::normalize(cr + std::tan(a) * e1 + std::tan(b) * e2);
        const hermite::Ends e0{P[v - 1], T[v - 1], P[v], d};
        const hermite::Ends e1_{P[v], d, P[v + 1], T[v + 1]};
        // (scored cheaply: the length split by the chords, each span with
        // equal magnitudes; the shapes are solved properly below)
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
        return -std::min({hermite::MinRadius(a0.span),
                          hermite::MinRadius(a1.span), cap}) +
               1e-6 * (a * a + b * b);
      };
      constexpr double kTurn = 1.2; // radians, each way
      ga =
          MinimiseScalar([&](double a) { return score(a, gb); }, -kTurn, kTurn);
      gb =
          MinimiseScalar([&](double b) { return score(ga, b); }, -kTurn, kTurn);
      ga =
          MinimiseScalar([&](double a) { return score(a, gb); }, -kTurn, kTurn);
      if (score(ga, gb) < score(0.0, 0.0))
        T[v] = glm::normalize(cr + std::tan(ga) * e1 + std::tan(gb) * e2);
    }
    // The spans a turned via touches, taut again; kept only while the run
    // still has length to place (a turn that made it longer taut than its
    // length is undone).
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
    std::vector<double> r(n - 1);
    for (size_t i = 0; i + 1 < n; i++)
      r[i] = radiusAt(i, target[i]);
    constexpr int kSteps = 24;
    const double step = extra / kSteps;
    for (int k = 0; k < kSteps; k++) {
      size_t best = 0;
      double bestMin = -1.0, bestOwn = -1.0, bestR = 0.0;
      for (size_t j = 0; j + 1 < n; j++) {
        const double rj = radiusAt(j, target[j] + step);
        double m = rj;
        for (size_t i = 0; i + 1 < n; i++)
          if (i != j)
            m = std::min(m, r[i]);
        if (m > bestMin * (1.0 + 1e-9) ||
            (m >= bestMin * (1.0 - 1e-9) && rj > bestOwn)) {
          best = j;
          bestMin = m;
          bestOwn = rj;
          bestR = rj;
        }
      }
      target[best] += step;
      r[best] = bestR;
    }
  }
  for (size_t i = 0; i + 1 < n; i++) {
    if (target[i] > taut[i] + 1e-6) {
      const auto at = hermite::AtLength(ends[i], target[i], Rmin, &spans[i]);
      if (!at.met) {
        if (why)
          *why = "the span from " + nodes[i].label + " to " +
                 nodes[i + 1].label + " cannot be made " + Fmt(target[i]) +
                 " mm long";
        return nullptr;
      }
      spans[i] = at.span;
    } else if (Rmin > 0.0 && hermite::MinRadius(spans[i]) < Rmin) {
      // taut and too tight: the roundest of its length
      spans[i] = hermite::AtLength(ends[i], taut[i], Rmin, &spans[i]).span;
    }
  }

  // The centreline: the first stub, the spans, the last stub.
  auto& hp = solved->hermitePoints;
  auto& ht = solved->hermiteTangents;
  if (stubA > 1e-9) {
    hp.push_back(nodes.front().at);
    ht.push_back(glm::dvec3(0.0));
    ht.push_back(glm::dvec3(0.0));
    AddSample(*solved, nodes.front().at);
  }
  double minR = std::numeric_limits<double>::infinity();
  glm::dvec3 minAt = P.front();
  double s = stubA;
  solved->nodeS.assign(n, 0.0);
  for (size_t i = 0; i + 1 < n; i++) {
    solved->nodeS[i] = i == 0 ? 0.0 : s;
    hp.push_back(spans[i].p0);
    ht.push_back(spans[i].m0);
    ht.push_back(spans[i].m1);
    for (int k = 0; k <= 48; k++)
      AddSample(*solved, spans[i].At(k / 48.0));
    const double L = hermite::Length(spans[i]);
    glm::dvec3 where{0.0};
    const double rad = hermite::MinRadius(spans[i], &where);
    Solved::Segment seg;
    seg.from = nodes[i].id;
    seg.to = nodes[i + 1].id;
    seg.lengthMm = L + (i == 0 ? stubA : 0.0) + (i + 2 == n ? stubB : 0.0);
    seg.tautMm = taut[i] + (i == 0 ? stubA : 0.0) + (i + 2 == n ? stubB : 0.0);
    seg.minRadiusMm = std::isinf(rad) ? 0.0 : rad;
    if (!std::isinf(rad))
      seg.tightestAt = where;
    solved->segments.push_back(seg);
    if (rad < minR) {
      minR = rad;
      minAt = where;
    }
    s += L;
  }
  hp.push_back(P.back());
  if (stubB > 1e-9) {
    ht.push_back(glm::dvec3(0.0));
    ht.push_back(glm::dvec3(0.0));
    hp.push_back(nodes.back().at);
  }
  AddSample(*solved, nodes.back().at);
  solved->lengthMm = s + stubB;
  solved->nodeS[n - 1] = solved->lengthMm;
  solved->minRadiusMm = std::isinf(minR) ? 0.0 : minR;
  // A run bent tighter than its own radius folds through itself: no tube
  // can be swept along it (the Pipe refuses it), so it does not build --
  // an error, where a bend under the type's minimum is a finding. The 5 %
  // is the swept arcs' own tolerance against the sampled curvature.
  if (!std::isinf(minR) && minR < 1.05 * section.odMm / 2.0) {
    if (why)
      *why = "the run bends on a " + Fmt(minR) + " mm radius at (" +
             Fmt(minAt.x) + ", " + Fmt(minAt.y) + ", " + Fmt(minAt.z) +
             "), tighter than its own " + Fmt(section.odMm / 2.0) +
             " mm radius: the tube would fold through itself -- " +
             (solved->lengthMode == "taut"
                  ? std::string("move a node so the run turns more gently "
                                "there")
                  : std::string("its length cannot be placed without a "
                                "fold: add a via point off the line, or "
                                "cut it shorter"));
    return nullptr;
  }

  {
    Check c;
    c.name = "bend_radius";
    c.limit = Rmin;
    if (std::isinf(minR)) {
      c.status = "pass";
      c.note = "a straight run: no bend";
    } else {
      c.value = minR;
      c.where = minAt;
      c.status = minR + 1e-6 >= Rmin ? "pass" : "fail";
      c.note = "its tightest bend is " + Fmt(minR) + " mm; the " +
               KindName(r.kind) + " bends no tighter than " + Fmt(Rmin) +
               " mm" +
               (c.status == "pass" ? std::string()
                : solved->lengthMode == "taut"
                    ? std::string(": taut, no shape between its ends bends "
                                  "gently enough -- move a node")
                    : std::string(": its length cannot be placed without a "
                                  "fold (a span whose ends point along its "
                                  "chord lengthens only by folding back) -- "
                                  "add a via point off the line, or cut it "
                                  "shorter"));
    }
    solved->checks.push_back(c);
  }
  if (r.fixedLengthMm) {
    Check c;
    c.name = "does_not_reach";
    c.status = "pass";
    c.value = *r.fixedLengthMm;
    c.limit = tautTotal;
    c.note = "its " + Fmt(*r.fixedLengthMm) + " mm reaches: taut it would be " +
             Fmt(tautTotal) + " mm here";
    solved->checks.push_back(c);
  }
  FitAndSpacing(r, section, nodes, *solved);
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

std::shared_ptr<const Solved> Build(const Route& r, const Section& section,
                                    const Resolution& res, std::string* why) {
  g_builds++;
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
  }
  if (r.kind != RouteKind::Rigid)
    return BuildFlexible(r, section, nodes, solved, why);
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
  for (size_t i = 0; i + 1 < nodes.size(); i++) {
    Solved::Segment seg;
    seg.from = nodes[i].id;
    seg.to = nodes[i + 1].id;
    seg.lengthMm = solved->nodeS[i + 1] - solved->nodeS[i];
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
  FitAndSpacing(r, section, nodes, *solved);
  return solved;
}

uint64_t BuildCount() { return g_builds.load(); }

} // namespace route
