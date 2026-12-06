// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/RouteMotion.h"

#include "core/Document.h"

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
    // the run built at the sample before, what its steering starts from,
    // and the last run that was steered, and at which sample
    std::shared_ptr<const Solved> last, lastSteered;
    size_t lastSteeredAt = 0;
    // where it first passed a body on the other side than the last sample
    // steered round it, which sample that was, and how often
    size_t sideChanges = 0, sideAt = 0, sideFrom = 0;
    std::string sideBody;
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
    std::optional<Neighbours> around;   // what the rows measure against
    std::optional<Leaves> steerAgainst; // what a run is steered against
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
      // A route keeping a clearance is built as its solve would build it
      // here: steered against this pose's bodies, starting from the
      // points the sample before kept.
      const bool keeps = in.clearance && r.clearanceMm.has_value();
      std::shared_ptr<const Field> field;
      std::vector<SteerSeed> seeds;
      // (the first sample's: the document's run, where its parts stand)
      if (keeps && (p.last || r.solved))
        seeds = CarrySteering(p.last ? *p.last : *r.solved, res);
      std::shared_ptr<const Solved> built;
      if (keeps) {
        if (!steerAgainst)
          steerAgainst.emplace(*posed, in.parts, in.assemblies);
        const FieldFor fieldFor =
            [&](const Reach& reads) -> std::shared_ptr<const Field> {
          if (!steerAgainst->Error().empty())
            return nullptr;
          field = steerAgainst->Take(reads);
          return field;
        };
        built = BuildAround(p.held, *p.section, res, &why, fieldFor, &seeds);
      } else {
        built = Build(p.held, *p.section, res, &why);
      }
      if (!built) {
        row.error = why;
        o.poses.push_back(row);
        continue;
      }
      row.built = true;
      row.lengthMm = built->lengthMm;
      row.minRadiusMm = built->minRadiusMm;
      row.steered = built->steered.size();
      std::vector<Check> rows;
      for (const Check& c : built->checks)
        if (c.name == "bend_radius" || c.name == "clip_spacing" ||
            c.name == "clip_off_straight")
          rows.push_back(c);
      if (keeps) {
        const double horizon = *r.clearanceMm + kClearanceHorizonMm;
        Neighbours::Gap g;
        if (in.clearanceTo.empty() && field) {
          // the solve's own row, against what it was steered against
          g = field->Worst(r, *built, res.nodes, horizon);
          for (const Check& c : built->checks)
            if (c.name == "clearance")
              rows.push_back(c);
        } else {
          if (!around)
            around.emplace(*posed, in.parts, in.assemblies, in.clearanceTo);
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
