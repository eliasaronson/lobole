// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/RouteMotion.h"

#include "core/Document.h"
#include "core/Parallel.h"
#include "core/RouteAsked.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <exception>
#include <limits>
#include <map>
#include <mutex>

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
                       const std::vector<std::vector<uint64_t>>& to)
    : m_leaves(asmDoc, parts, assemblies, to) {}

Neighbours::Gap Neighbours::Clearance(const Route& r, const Solved& s,
                                      const Resolution& res, double horizonMm,
                                      std::vector<Gap>* nearest) const {
  double rMax = 0.0;
  for (const Solved::Branch& b : s.branches)
    rMax = std::max(rMax, 0.5 * b.diameterMm);
  Reach run;
  for (const Solved::Branch& b : s.branches)
    run.AddLine(b.samples, horizonMm + rMax, horizonMm + rMax);
  if (run.Empty()) {
    if (nearest)
      nearest->clear();
    return {};
  }
  const auto field = m_leaves.Take(run);
  return field->Worst(r, s, res.nodes, horizonMm, nearest);
}

namespace {

// Whether segment `g` lies in span `sp` (either way round).
bool InSpan(const Solved::Segment& g, const RouteSpan& sp) {
  return g.span && ((g.span->first == sp.from && g.span->second == sp.to) ||
                    (g.span->first == sp.to && g.span->second == sp.from));
}

} // namespace

Held HoldOverMotion(const Route& r) {
  Held h;
  h.route = r;
  const bool chain = IsChain(r);
  if (r.kind == RouteKind::Rigid) {
    h.mode = "bent";
    h.lengthMm = r.solved ? r.solved->lengthMm : 0.0;
    return h;
  }
  if (r.fixedLengthMm) {
    h.mode = "fixed";
    h.lengthMm = *r.fixedLengthMm;
  } else {
    // a hose is cut once: at every pose it is the length it has now; a
    // tree has no one cut length, each branch takes its slack again
    h.mode = chain ? "as cut" : "slack";
    h.lengthMm = r.solved ? r.solved->lengthMm : 0.0;
  }
  if (!chain || !r.solved)
    return h;
  // each span stating slack cut to the length it has now
  for (RouteSpan& sp : h.route.spans) {
    if (sp.lengthMm)
      continue;
    double cut = 0.0;
    for (const Solved::Segment& g : r.solved->segments)
      if (InSpan(g, sp))
        cut += g.lengthMm;
    sp.lengthMm = cut;
    sp.slackPct.reset();
  }
  if (r.fixedLengthMm)
    return h;
  h.route.slackPct.reset();
  if (r.spans.empty()) {
    h.route.fixedLengthMm = r.solved->lengthMm;
    return h;
  }
  // the rest of the run cut to what it has now: the spans' own lengths and
  // what the unstated ones have (none: the spans are the whole run)
  double stated = 0.0, rest = 0.0;
  bool unstated = false;
  for (const RouteSpan& sp : h.route.spans)
    stated += *sp.lengthMm;
  for (const Solved::Segment& g : r.solved->segments) {
    bool covered = false;
    for (const RouteSpan& sp : r.spans)
      covered = covered || InSpan(g, sp);
    if (!covered) {
      unstated = true;
      rest += g.lengthMm;
    }
  }
  if (unstated)
    h.route.fixedLengthMm = stated + rest;
  return h;
}

namespace {
// `res`, its turned stops pointing as the motion holds them.
Resolution Turned(Resolution res, const RouteMotion& m) {
  if (!res.error.empty())
    return res;
  for (ResolvedNode& nd : res.nodes)
    for (const auto& [id, local] : m.heldZ)
      if (nd.id == id) {
        nd.z = glm::normalize(glm::dmat3(nd.frame) * local);
        nd.swivelDeg = 0.0;
      }
  return res;
}
} // namespace

Resolution ResolveHeld(const RouteMotion& m, const AssemblyDocument& posed,
                       const Section& section,
                       const assembly::PartResolver& parts,
                       const assembly::AssemblyResolver& assemblies) {
  return Turned(Resolve(posed, m.heldRoute, section, parts, assemblies), m);
}

bool WorseOverMotion(const Check& a, const Check& b) {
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
  if (a.name == "route_clearance") // the further under its pair's limit
    return a.value - a.limit < b.value - b.limit;
  if (a.name == "does_not_reach")
    return a.limit > b.limit; // the larger reach to cover
  return a.value > b.value;   // clip_spacing: the longer
}

namespace {

// What a motion's check keeps of one route.
struct Per {
  struct SpanStat {
    uint64_t from = 0, to = 0;
    double heldMm = 0.0;
    bool hasHeld = false;
    bool fixed = false;
    double reachMin = std::numeric_limits<double>::infinity();
    double reachMax = -1.0;
    double tautMin = std::numeric_limits<double>::infinity();
    double tautMax = -1.0;
    size_t reachAt = 0;
  };
  std::optional<Section> section;
  Route held; // as built at every pose
  Resolution res0;
  double moveMax = 0.0;
  size_t moveAt = 0;
  bool chain = true;
  bool hasSwivel = false;
  std::map<uint64_t, double> heldTurnedDeg; // by node id
  std::vector<SpanStat> spanStats;
  bool hasUnstated = false;
  double unstatedHeldMm = 0.0;
  double unstatedReachMin = std::numeric_limits<double>::infinity();
  double unstatedReachMax = -1.0;
  double unstatedTautMin = std::numeric_limits<double>::infinity();
  double unstatedTautMax = -1.0;
  size_t unstatedReachAt = 0;
  std::vector<std::optional<Check>> worst; // by check name order below
  // the run built at the sample before, what its steering starts from,
  // and the last run that was steered, and at which sample
  std::shared_ptr<const Solved> last, lastSteered;
  size_t lastSteeredAt = 0;
  // where it first passed a body on the other side than the last sample
  // steered round it, which sample that was, and how often
  size_t sideChanges = 0, sideAt = 0, sideFrom = 0;
  std::string sideBody;
};

// The rows one route gives at one sample: its own, and the one against the
// other routes there. Kept apart until every sample is done, then read in
// order.
struct SampleRows {
  std::vector<Check> own;
  std::optional<Check> pair;
};

} // namespace

struct MotionWork {
  std::vector<Route> routes; // as the document has them
  std::vector<RouteMotion> out;
  std::vector<Per> per;
  bool clearance = true;
  bool narrowed = false; // `clearanceTo` names the bodies a row measures
  struct At {
    bool solved = false;
    double t = 0.0, value = 0.0;
    std::vector<Resolution> res; // by route, as held but for its turned stops
    // where the bodies stand: the standing leaves' places, or, when the
    // pose is not those leaves moved, leaves of its own
    std::vector<glm::dmat4> steer, around;
    std::shared_ptr<const Leaves> steerOwn, aroundOwn;
  };
  std::vector<At> samples;
  std::shared_ptr<Leaves> steer, around; // where the parts stand

  Leaves SteerAt(size_t si) const {
    const At& a = samples[si];
    return a.steerOwn ? *a.steerOwn : steer->PlacedAt(a.steer);
  }
  Leaves AroundAt(size_t si) const {
    const At& a = samples[si];
    return a.aroundOwn ? *a.aroundOwn : around->PlacedAt(a.around);
  }
};

std::shared_ptr<MotionWork> PrepareOverMotion(const MotionIn& in) {
  auto work = std::make_shared<MotionWork>();
  work->clearance = in.clearance;
  work->narrowed = !in.clearanceTo.empty();
  work->out.resize(in.routes.size());
  work->per.resize(in.routes.size());
  for (const Route* r : in.routes)
    work->routes.push_back(*r);
  std::vector<RouteMotion>& out = work->out;
  std::vector<Per>& per = work->per;
  const AssemblyDocument& asmDoc = *in.asmDoc;
  bool keeps = false;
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
    per[k].chain = IsChain(r);
    for (const RouteNode& n : r.nodes)
      if (n.kind == RouteNodeKind::Stop && n.swivelDeg > 0.0)
        per[k].hasSwivel = true;
    Held held = HoldOverMotion(r);
    o.held = held.mode;
    o.heldLengthMm = held.lengthMm;
    if (!r.spans.empty() && r.kind != RouteKind::Rigid) {
      double statedHeldSum = 0.0;
      for (const RouteSpan& sp : held.route.spans) {
        Per::SpanStat st;
        st.from = sp.from;
        st.to = sp.to;
        st.fixed = sp.lengthMm.has_value();
        for (const RouteSpan& own : r.spans)
          if (own.from == sp.from && own.to == sp.to)
            st.fixed = own.lengthMm.has_value();
        if (sp.lengthMm) {
          st.heldMm = *sp.lengthMm;
          st.hasHeld = true;
          statedHeldSum += st.heldMm;
        }
        per[k].spanStats.push_back(st);
      }
      if (r.solved)
        for (const Solved::Segment& g : r.solved->segments) {
          bool covered = false;
          for (const RouteSpan& sp : r.spans)
            covered = covered || InSpan(g, sp);
          per[k].hasUnstated = per[k].hasUnstated || !covered;
        }
      if (per[k].chain)
        per[k].unstatedHeldMm = o.heldLengthMm - statedHeldSum;
    }
    o.heldRoute = held.route;
    per[k].held = std::move(held.route);
    keeps = keeps || (in.clearance && r.clearanceMm);
  }
  // Everything the samples read of the documents, here: what follows works on
  // it alone.
  if (keeps) {
    work->steer = std::make_shared<Leaves>(asmDoc, in.parts, in.assemblies);
    if (work->narrowed)
      work->around = std::make_shared<Leaves>(asmDoc, in.parts, in.assemblies,
                                              in.clearanceTo);
  }
  for (const motion::Sample& smp : in.run->samples) {
    MotionWork::At& at = work->samples.emplace_back();
    at.solved = smp.solved;
    at.t = smp.t;
    at.value = smp.value;
    at.res.resize(in.routes.size());
    if (!smp.solved)
      continue;
    const AssemblyDocument posed = PosedAt(asmDoc, smp);
    for (size_t k = 0; k < in.routes.size(); k++)
      if (out[k].error.empty())
        at.res[k] = Resolve(posed, per[k].held, *per[k].section, in.parts,
                            in.assemblies);
    if (!keeps)
      continue;
    const auto flat = assembly::Flatten(posed, in.parts, in.assemblies);
    const auto place = [&](const Leaves& here, std::vector<glm::dmat4>& worlds,
                           std::shared_ptr<const Leaves>& own,
                           const std::vector<std::vector<uint64_t>>& to) {
      std::optional<std::vector<glm::dmat4>> w;
      if (flat && here.Error().empty())
        w = here.WorldsIn(*flat);
      if (w)
        worlds = std::move(*w);
      else
        own =
            std::make_shared<const Leaves>(posed, in.parts, in.assemblies, to);
    };
    place(*work->steer, at.steer, at.steerOwn, {});
    if (work->around)
      place(*work->around, at.around, at.aroundOwn, in.clearanceTo);
  }
  return work;
}

void MeshOnCopies(MotionWork& work,
                  const std::shared_ptr<collide::ShapeCopies>& copies) {
  const auto set = [&copies](std::shared_ptr<Leaves>& l) {
    if (l)
      l->MeshOnCopies(copies);
  };
  set(work.steer);
  set(work.around);
  for (MotionWork::At& at : work.samples)
    for (std::shared_ptr<const Leaves>* own : {&at.steerOwn, &at.aroundOwn})
      if (*own) {
        auto copy = std::make_shared<Leaves>(**own);
        copy->MeshOnCopies(copies);
        *own = std::move(copy);
      }
}

size_t MotionSteps(const MotionWork& work) {
  return work.samples.size() * work.routes.size();
}

Resolution HeldAt(const MotionWork& work, size_t k, size_t si,
                  const RouteMotion& m) {
  return Turned(work.samples[si].res[k], m);
}

std::vector<RouteMotion> OverMotion(const MotionIn& in) {
  return OverMotion(*PrepareOverMotion(in));
}

std::vector<RouteMotion> OverMotion(MotionWork& work,
                                    const Progress& progress) {
  std::vector<RouteMotion>& out = work.out;
  std::vector<Per>& per = work.per;
  const size_t nRoutes = work.routes.size(), nSamples = work.samples.size();
  using SpanStat = Per::SpanStat;
  bool anySwivel = false;
  for (size_t k = 0; k < nRoutes; k++)
    anySwivel = anySwivel || (out[k].error.empty() && per[k].hasSwivel);
  // Swivel direction is chosen once, for the worst sample, and held across
  // all samples: a fitting is tightened once.
  const std::vector<Tube> noTubes;
  if (anySwivel) {
    struct SwivelWorst {
      int failKind = -1; // 2 = fold/build fail, 1 = does_not_reach, 0 = built
      double viol = 0.0;
      double invMinR = -1.0;
      double reachMm = -1.0;
      bool BetterThan(const SwivelWorst& o) const {
        if (failKind != o.failKind)
          return failKind > o.failKind;
        if (std::abs(viol - o.viol) > 1e-9)
          return viol > o.viol;
        if (std::abs(invMinR - o.invMinR) > 1e-9)
          return invMinR > o.invMinR;
        return reachMm > o.reachMm;
      }
    };
    // each sample's on a thread of its own, then compared in sample order
    std::vector<std::vector<std::optional<SwivelWorst>>> scores(
        nSamples, std::vector<std::optional<SwivelWorst>>(nRoutes));
    parallel::For(nSamples, [&](size_t si) {
      if (!work.samples[si].solved || progress.Stop())
        return;
      std::optional<Leaves> steerAgainst;
      for (size_t k = 0; k < nRoutes; k++) {
        if (!out[k].error.empty() || !per[k].hasSwivel)
          continue;
        const Per& p = per[k];
        const Route& r = work.routes[k];
        const Resolution& res = work.samples[si].res[k];
        if (!res.error.empty())
          continue;
        std::string why;
        const bool keeps = work.clearance && r.clearanceMm.has_value();
        std::shared_ptr<const Field> field;
        std::shared_ptr<const Solved> built;
        if (keeps) {
          if (!steerAgainst)
            steerAgainst.emplace(work.SteerAt(si));
          const Surroundings against{&*steerAgainst, &noTubes};
          const StoredBuild b = BuildStored(p.held, *p.section, res, &why,
                                            &against, nullptr, true);
          built = b.run;
          field = b.field;
        } else {
          built = BuildStored(p.held, *p.section, res, &why, nullptr).run;
        }
        SwivelWorst sc;
        if (!built) {
          sc.failKind = why.rfind("does_not_reach", 0) == 0 ? 1 : 2;
        } else {
          sc.failKind = 0;
          if (keeps && field) {
            const double horizon = *r.clearanceMm + kClearanceHorizonMm;
            const Neighbours::Gap g =
                field->Worst(r, *built, res.nodes, horizon);
            if (g.any)
              sc.viol = std::max(0.0, *r.clearanceMm - g.gapMm);
          }
          sc.invMinR =
              built->minRadiusMm > 0.0 ? 1.0 / built->minRadiusMm : 0.0;
          sc.reachMm = built->reachMm;
        }
        scores[si][k] = sc;
      }
    });
    parallel::For(nRoutes, [&](size_t k) {
      std::optional<size_t> worst; // the sample
      for (size_t si = 0; si < nSamples; si++)
        if (scores[si][k] &&
            (!worst || scores[si][k]->BetterThan(*scores[*worst][k])))
          worst = si;
      if (!worst || progress.Stop())
        return;
      Per& p = per[k];
      const Route& r = work.routes[k];
      const Resolution& res = work.samples[*worst].res[k];
      std::string why;
      const bool keeps = work.clearance && r.clearanceMm.has_value();
      std::shared_ptr<const Solved> built;
      if (keeps) {
        const Leaves steerAgainst = work.SteerAt(*worst);
        const Surroundings against{&steerAgainst, &noTubes};
        built = BuildStored(p.held, *p.section, res, &why, &against).run;
      } else {
        built = BuildStored(p.held, *p.section, res, &why, nullptr).run;
      }
      if (!built) {
        Route taut = p.held;
        taut.fixedLengthMm.reset();
        taut.slackPct.reset();
        taut.spans.clear();
        built = BuildStored(taut, *p.section, res, &why, nullptr).run;
      }
      if (built && built->nodes.size() == res.nodes.size())
        for (size_t i = 0; i < res.nodes.size(); i++)
          if (res.nodes[i].stop && res.nodes[i].swivelDeg > 0.0 &&
              built->nodes[i].z) {
            out[k].heldZ.push_back(
                {res.nodes[i].id,
                 glm::normalize(glm::inverse(glm::dmat3(res.nodes[i].frame)) *
                                *built->nodes[i].z)});
            p.heldTurnedDeg[res.nodes[i].id] = built->nodes[i].turnedDeg;
          }
    });
  }
  const auto worse = WorseOverMotion;
  // the worst of each row so far, by name and node
  const auto keepWorst = [&](Per& p, Check c, size_t si) {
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
  };
  // In solve order at every sample, each route keeping a clearance steered
  // against the runs built before it there as well as the bodies
  // (docs/assemblies/routing.md#routes-keep-clear-of-each-other).
  //
  // A run starts from the steering its route took at the sample before, and
  // yields to the routes before it at its own sample: nothing else ties two
  // of them. So the samples go side by side, each taking the routes in order
  // and each route only once the sample before is done with it
  // (docs/assemblies/routing.md#over-a-motion).
  std::vector<const Route*> routes;
  for (const Route& r : work.routes)
    routes.push_back(&r);
  const std::vector<size_t> order = SolveOrder(routes);
  std::vector<std::vector<SampleRows>> rowsAt(nSamples,
                                              std::vector<SampleRows>(nRoutes));
  for (RouteMotion& o : out)
    if (o.error.empty())
      o.poses.resize(nSamples);
  std::mutex turnMutex;
  std::condition_variable turn;
  std::vector<size_t> taken(nSamples, 0); // of `order`, done with
  std::exception_ptr thrown;
  const auto oneSample = [&](size_t si) {
    const MotionWork::At& smp = work.samples[si];
    std::optional<Neighbours> around;   // what the rows measure against
    std::optional<Leaves> steerAgainst; // what a run is steered against
    std::vector<Tube> tubes;            // the runs built here so far
    std::vector<PairRoute> builtHere;
    std::vector<size_t> builtK;
    const auto oneRoute = [&](size_t k) {
      RouteMotion& o = out[k];
      if (!o.error.empty())
        return;
      Per& p = per[k];
      const Route& r = work.routes[k];
      PoseRow& row = o.poses[si];
      row.index = si;
      row.t = smp.t;
      row.driver = smp.value;
      if (!smp.solved) {
        row.error = "the study's sample did not solve: no pose to check";
        return;
      }
      const Resolution res = Turned(smp.res[k], o);
      if (!res.error.empty()) {
        row.error = res.error;
        return;
      }
      const double mv = RelativeMove(p.res0, res);
      if (mv > p.moveMax) {
        p.moveMax = mv;
        p.moveAt = si;
      }
      std::string why;
      // the run taut here, and the shortest that keeps its radius
      if (r.kind != RouteKind::Rigid && (p.chain || !r.spans.empty())) {
        Route taut = p.held;
        taut.fixedLengthMm.reset();
        taut.slackPct.reset();
        taut.spans.clear();
        std::string tw;
        if (const auto t =
                BuildStored(taut, *p.section, res, &tw, nullptr).run) {
          if (p.chain) {
            row.tautMm = t->tautMm;
            row.reachMm = t->reachMm;
          }
          if (!r.spans.empty()) {
            double uTaut = 0.0, uReach = 0.0;
            for (const Solved::Segment& g : t->segments) {
              bool matched = false;
              if (g.span)
                for (size_t spi = 0; spi < p.spanStats.size(); spi++) {
                  SpanStat& st = p.spanStats[spi];
                  if ((g.span->first == st.from && g.span->second == st.to) ||
                      (g.span->first == st.to && g.span->second == st.from)) {
                    matched = true;
                  }
                }
              if (!matched) {
                uTaut += g.tautMm;
                uReach += g.reachMm;
              }
            }
            for (SpanStat& st : p.spanStats) {
              double spTaut = 0.0, spReach = 0.0;
              for (const Solved::Segment& g : t->segments)
                if (g.span &&
                    ((g.span->first == st.from && g.span->second == st.to) ||
                     (g.span->first == st.to && g.span->second == st.from))) {
                  spTaut += g.tautMm;
                  spReach += g.reachMm;
                }
              if (spReach > 0.0) {
                if (spReach > st.reachMax) {
                  st.reachMax = spReach;
                  st.reachAt = si;
                }
                st.reachMin = std::min(st.reachMin, spReach);
                st.tautMin = std::min(st.tautMin, spTaut);
                st.tautMax = std::max(st.tautMax, spTaut);
              }
            }
            if (p.hasUnstated && uReach > 0.0) {
              if (uReach > p.unstatedReachMax) {
                p.unstatedReachMax = uReach;
                p.unstatedReachAt = si;
              }
              p.unstatedReachMin = std::min(p.unstatedReachMin, uReach);
              p.unstatedTautMin = std::min(p.unstatedTautMin, uTaut);
              p.unstatedTautMax = std::max(p.unstatedTautMax, uTaut);
            }
          }
        }
      }
      // A route keeping a clearance is built as its solve would build it
      // here: steered against this pose's bodies, starting from the
      // points the sample before kept.
      const bool keeps = work.clearance && r.clearanceMm.has_value();
      std::shared_ptr<const Field> field;
      std::vector<SteerSeed> seeds;
      // (the first sample's: the document's run, where its parts stand)
      if (keeps && (p.last || r.solved))
        seeds = CarrySteering(p.last ? *p.last : *r.solved, res);
      std::shared_ptr<const Solved> built;
      if (keeps) {
        if (!steerAgainst)
          steerAgainst.emplace(work.SteerAt(si));
        // A run already solved here -- by the report of another route that
        // yields to the same ones -- is that run
        // (docs/assemblies/routing.md#what-a-solve-asked).
        const Surroundings against{&*steerAgainst, &tubes};
        const StoredBuild b =
            BuildStored(p.held, *p.section, res, &why, &against, &seeds, true);
        built = b.run;
        field = b.field;
      } else {
        built = BuildStored(p.held, *p.section, res, &why, nullptr).run;
      }
      if (!built) {
        row.error = why;
        return;
      }
      row.built = true;
      row.lengthMm = built->lengthMm;
      row.minRadiusMm = built->minRadiusMm;
      row.steered = built->steered.size();
      for (const SolvedNode& sn : built->nodes)
        if (const auto it = p.heldTurnedDeg.find(sn.id);
            it != p.heldTurnedDeg.end()) {
          SolvedNode t = sn;
          t.turnedDeg = it->second;
          row.turned.push_back(t);
        }
      std::vector<Check>& rows = rowsAt[si][k].own;
      for (const Check& c : built->checks)
        if (c.name == "bend_radius" || c.name == "clip_spacing" ||
            c.name == "clip_off_straight")
          rows.push_back(c);
      if (keeps) {
        const double horizon = *r.clearanceMm + kClearanceHorizonMm;
        Neighbours::Gap g;
        if (!work.narrowed && field) {
          // the solve's own row, against what it was steered against
          g = field->Worst(r, *built, res.nodes, horizon, nullptr,
                           Measure::Bodies);
          for (const Check& c : built->checks)
            if (c.name == "clearance")
              rows.push_back(c);
        } else {
          if (!around)
            around.emplace(work.narrowed ? work.AroundAt(si)
                                         : work.SteerAt(si));
          g = around->Clearance(r, *built, res, horizon);
          rows.push_back(ClearanceCheck(r, g, *r.clearanceMm, horizon));
        }
        if (g.any) {
          row.clearanceMm = g.gapMm;
          row.nearest = g.body;
        }
        // A point of the last sample steered that is now across a body from
        // the point that holds the run off it here: between the two samples
        // the run would pass through it.
        if (field && p.lastSteered && !built->steered.empty())
          for (const SteerSeed& was : CarrySteering(*p.lastSteered, res))
            for (const Solved::Steered& now : built->steered) {
              if (now.body != was.body)
                continue;
              std::vector<Probe> across;
              const double len = glm::length(now.at - was.at);
              const int k = std::max(1, static_cast<int>(std::ceil(len / 2.0)));
              for (int j = 0; j <= k; j++)
                across.push_back(
                    {glm::mix(was.at, now.at, j / static_cast<double>(k)),
                     0.0});
              const FieldGap cut = field->Least(across, 0.0, field->Own(r));
              if (cut.any && cut.inside && cut.body == now.body) {
                if (p.sideChanges++ == 0) {
                  p.sideAt = si;
                  p.sideFrom = p.lastSteeredAt;
                  p.sideBody = now.body;
                }
                break;
              }
            }
        p.last = built;
        if (!built->steered.empty()) {
          p.lastSteered = built;
          p.lastSteeredAt = si;
        }
      }
      tubes.push_back(MakeTube(p.held, built));
      builtHere.push_back({&r, built, res.nodes});
      builtK.push_back(k);
    };
    for (size_t q = 0; q < order.size(); q++) {
      if (si > 0) {
        std::unique_lock lock(turnMutex);
        turn.wait(lock, [&] { return taken[si - 1] > q; });
      }
      // (the turn is passed on whatever happens: a sample waits for it)
      try {
        if (!progress.Stop())
          oneRoute(order[q]);
      } catch (...) {
        std::lock_guard lock(turnMutex);
        if (!thrown)
          thrown = std::current_exception();
      }
      {
        std::lock_guard lock(turnMutex);
        taken[si] = q + 1;
      }
      turn.notify_all();
      if (progress.step)
        progress.step();
    }
    if (progress.Stop())
      return;
    // The routes' gaps to each other here, each pair measured from the
    // later one's side as its solve measures it.
    if (builtHere.size() > 1) {
      const std::vector<PairGap> pairs = PairGaps(builtHere);
      for (size_t b = 0; b < builtK.size(); b++) {
        const size_t k = builtK[b];
        const Route& r = work.routes[k];
        rowsAt[si][k].pair = RouteClearanceCheck(r, pairs);
        PoseRow& row = out[k].poses[si];
        for (const PairGap& pg : pairs)
          if ((pg.earlier == r.id || pg.later == r.id) &&
              (!row.routeGapMm || pg.gap.gapMm < *row.routeGapMm)) {
            row.routeGapMm = pg.gap.gapMm;
            row.nearestRoute =
                pg.earlier == r.id ? pg.laterName : pg.earlierName;
          }
      }
    } else if (builtK.size() == 1) {
      const size_t k = builtK.front();
      rowsAt[si][k].pair = RouteClearanceCheck(work.routes[k], {});
    }
  };
  // (the samples are taken in order, so the one a sample waits for is always
  // on a thread or done)
  parallel::For(nSamples, oneSample);
  if (thrown)
    std::rethrow_exception(thrown);
  if (progress.Stop())
    return out;
  for (size_t si = 0; si < nSamples; si++)
    for (size_t k = 0; k < nRoutes; k++) {
      for (const Check& c : rowsAt[si][k].own)
        keepWorst(per[k], c, si);
      if (rowsAt[si][k].pair)
        keepWorst(per[k], *rowsAt[si][k].pair, si);
    }
  // Each route's rows over the study.
  for (size_t k = 0; k < nRoutes; k++) {
    RouteMotion& o = out[k];
    if (!o.error.empty())
      continue;
    Per& p = per[k];
    const Route& r = work.routes[k];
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
    if (firstFail || p.sideChanges > 0) {
      Check c;
      c.name = "builds";
      c.status = "fail";
      c.value = static_cast<double>(fails + p.sideChanges);
      c.sample = static_cast<int>(firstFail ? firstFail->index : p.sideAt);
      if (firstFail)
        c.note = "it does not build at " + std::to_string(fails) + " of " +
                 std::to_string(o.poses.size()) + " samples, first at sample " +
                 std::to_string(firstFail->index) + ": " + firstFail->error;
      if (p.sideChanges > 0) {
        if (!c.note.empty())
          c.note += "; and ";
        c.note += "it passes '" + p.sideBody +
                  "' on the other side at sample " + std::to_string(p.sideAt) +
                  " than at sample " + std::to_string(p.sideFrom) + " (" +
                  std::to_string(p.sideChanges) +
                  (p.sideChanges == 1 ? " time" : " times") +
                  "): between them it would pass through it -- give it a "
                  "via on the side it should keep";
      }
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
    } else if (!r.spans.empty()) {
      const auto labelOf = [&](uint64_t nid) {
        for (const ResolvedNode& nd : p.res0.nodes)
          if (nd.id == nid)
            return nd.label;
        return "node " + std::to_string(nid);
      };
      for (const SpanStat& st : p.spanStats) {
        if (st.reachMax < 0.0)
          continue;
        const std::string tag =
            "span " + labelOf(st.from) + " to " + labelOf(st.to) + ": ";
        if (st.hasHeld) {
          Check reach;
          reach.name = "does_not_reach";
          reach.value = st.heldMm;
          reach.limit = st.reachMax;
          reach.sample = static_cast<int>(st.reachAt);
          reach.node = st.to;
          reach.span = {st.from, st.to};
          reach.status = st.heldMm + 1e-6 >= st.reachMax ? "pass" : "fail";
          reach.note =
              tag + "cut to " + Fmt(st.heldMm) + " mm (" +
              (st.fixed ? "fixed" : "as cut") +
              "); the shortest run keeping its radius is at most " +
              Fmt(st.reachMax) + " mm, at sample " +
              std::to_string(st.reachAt) +
              (reach.status == "pass"
                   ? std::string(": it reaches at every sample")
                   : ": " + Fmt(st.reachMax - st.heldMm) + " mm short there");
          o.checks.push_back(reach);
          Check lc;
          lc.name = "length_change";
          lc.value = st.reachMax - st.reachMin;
          lc.limit = st.heldMm;
          lc.status = reach.status;
          lc.sample = reach.sample;
          lc.node = st.to;
          lc.span = {st.from, st.to};
          lc.note = tag +
                    "over the study the shortest run keeping its radius "
                    "is " +
                    Fmt(st.reachMin) + " to " + Fmt(st.reachMax) +
                    " mm (the run that bends least " + Fmt(st.tautMin) +
                    " to " + Fmt(st.tautMax) + " mm); it is cut to " +
                    Fmt(st.heldMm) + " mm";
          o.checks.push_back(lc);
        } else {
          Check lc;
          lc.name = "length_change";
          lc.value = st.reachMax - st.reachMin;
          lc.status = "unchecked";
          lc.node = st.to;
          lc.span = {st.from, st.to};
          lc.note = tag +
                    "on a tree a span with slack takes its slack again "
                    "at every sample (shortest keeping its radius " +
                    Fmt(st.reachMin) + " to " + Fmt(st.reachMax) + " mm)";
          o.checks.push_back(lc);
        }
      }
      if (p.hasUnstated) {
        if (p.chain && p.unstatedReachMax > 0.0) {
          Check reach;
          reach.name = "does_not_reach";
          reach.value = p.unstatedHeldMm;
          reach.limit = p.unstatedReachMax;
          reach.sample = static_cast<int>(p.unstatedReachAt);
          reach.status =
              p.unstatedHeldMm + 1e-6 >= p.unstatedReachMax ? "pass" : "fail";
          reach.note =
              "remaining spans cut to " + Fmt(p.unstatedHeldMm) + " mm (" +
              o.held + "); the shortest run keeping their radius is at most " +
              Fmt(p.unstatedReachMax) + " mm, at sample " +
              std::to_string(p.unstatedReachAt) +
              (reach.status == "pass"
                   ? std::string(": they reach at every sample")
                   : ": " + Fmt(p.unstatedReachMax - p.unstatedHeldMm) +
                         " mm short there");
          o.checks.push_back(reach);
          Check lc;
          lc.name = "length_change";
          lc.value = p.unstatedReachMax - p.unstatedReachMin;
          lc.limit = p.unstatedHeldMm;
          lc.status = reach.status;
          lc.sample = reach.sample;
          lc.note =
              "remaining spans: over the study the shortest run keeping their "
              "radius is " +
              Fmt(p.unstatedReachMin) + " to " + Fmt(p.unstatedReachMax) +
              " mm (the run that bends least " + Fmt(p.unstatedTautMin) +
              " to " + Fmt(p.unstatedTautMax) + " mm); cut to " +
              Fmt(p.unstatedHeldMm) + " mm";
          o.checks.push_back(lc);
        } else if (!p.chain) {
          Check lc;
          lc.name = "length_change";
          lc.status = "unchecked";
          lc.note = "a tree has no one cut length: its remaining branches take "
                    "their slack again at every sample";
          o.checks.push_back(lc);
        }
      }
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
