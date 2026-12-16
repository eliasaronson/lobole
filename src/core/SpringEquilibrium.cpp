// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/SpringEquilibrium.h"

#include "core/Angles.h"
#include "core/Configuration.h"
#include "core/MotionStudy.h"
#include "core/Spring.h"

#ifdef HAVE_EIGEN
#include <Eigen/Dense>
#endif

#include <glm/gtc/quaternion.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <optional>
#include <set>
#include <stdexcept>
#include <unordered_map>

namespace equilibrium {

namespace {

[[noreturn]] void Refuse(const std::string& what) {
  throw std::runtime_error(what);
}

std::string Num(double v) {
  char buf[48];
  std::snprintf(buf, sizeof buf, "%.4g", std::abs(v) < 5e-13 ? 0.0 : v);
  return buf;
}

// A coordinate's value in its own unit for a message: "12.5 deg", "3.2 mm".
std::string ValueText(MateDof dof, double v) {
  return dof == MateDof::Rotation ? Num(angles::ToDegrees(v)) + " deg"
                                  : Num(v) + " mm";
}
// A generalised force on it: N*mm about a turn, N along a slide.
std::string ForceText(MateDof dof, double q) {
  return dof == MateDof::Rotation ? Num(q) + " N*mm" : Num(q) + " N";
}

// The force law, carried past a table's ends along its end segments: the
// search may pass through a length the rest must not stand at, and the
// final pose is checked against the real law (spring::StateWhy, ForceN).
// A torsion spring's is its moment, at its angle (`lengthMm` the angle).
double SearchForce(const Spring& s, double lengthMm) {
  if (s.kind == SpringKind::Torsion)
    return spring::MomentNmm(s, lengthMm);
  if (s.kind == SpringKind::Damper)
    return 0.0;
  if (s.rateNPerMm)
    return s.preloadN + *s.rateNPerMm * (s.freeLengthMm - lengthMm);
  const auto& t = s.table;
  if (t.empty())
    return 0.0;
  if (t.size() == 1)
    return t.front().forceN;
  size_t i = 1;
  while (i + 1 < t.size() && lengthMm > t[i].lengthMm)
    i++;
  const double f =
      (lengthMm - t[i - 1].lengthMm) / (t[i].lengthMm - t[i - 1].lengthMm);
  return t[i - 1].forceN + f * (t[i].forceN - t[i - 1].forceN);
}

// The steepest the law gets, N/mm (a torsion spring's N*mm/rad): what
// scales the stiffness it can give.
double RateScale(const Spring& s) {
  if (s.kind == SpringKind::Torsion)
    return s.rateNmmPerRad.value_or(0.0);
  if (s.kind == SpringKind::Damper)
    return 0.0;
  if (s.rateNPerMm)
    return std::abs(*s.rateNPerMm);
  double k = 0.0;
  for (size_t i = 1; i < s.table.size(); i++)
    k = std::max(k, std::abs((s.table[i].forceN - s.table[i - 1].forceN) /
                             (s.table[i].lengthMm - s.table[i - 1].lengthMm)));
  return k;
}

// What a solve may change: the placements and the mate and relation state.
struct Saved {
  std::vector<std::pair<glm::dvec3, glm::dquat>> occ;
  std::vector<Mate> mates;
  std::vector<Relation> relations;
};

struct Coord {
  uint64_t mate = 0;
  std::string name;
  MateDof dof = MateDof::Rotation;
  double lo = -std::numeric_limits<double>::infinity();
  double hi = std::numeric_limits<double>::infinity();
  bool ranged = false;
  double start = 0.0;
  std::string Label() const {
    return "mate '" + name + "''s " +
           (dof == MateDof::Rotation ? "rotation" : "offset");
  }
};

struct PoseAt {
  bool ok = false;
  std::string why;
  std::unordered_map<uint64_t, glm::dmat4> world;
  Saved state;
};

struct Forces {
  bool ok = false;
  std::vector<double> q;     // generalised force per coordinate
  std::vector<double> scale; // the loads' own size along it
};

glm::dvec3 RotationVector(const glm::dmat3& r) {
  glm::dquat q = glm::quat_cast(r);
  if (q.w < 0.0)
    q = -q;
  const glm::dvec3 v(q.x, q.y, q.z);
  const double s = glm::length(v);
  if (s < 1e-300)
    return glm::dvec3(0.0);
  return v * (2.0 * std::atan2(s, q.w) / s);
}

class Engine {
public:
  Engine(AssemblyDocument& work, const reactions::Prepared& prep,
         const assembly::PartResolver& parts,
         const assembly::AssemblyResolver& asms)
      : work_(work), prep_(prep), parts_(parts), asms_(asms) {
    loadsOnly_ = prep;
    loadsOnly_.springs.clear();
  }

  // The configuration the coordinates are held in: the active one on the
  // copy, or one made for the purpose (a motion study's holds do the same).
  void EnsureConfiguration() {
    if (work_.ActiveConfiguration() != 0 &&
        work_.FindConfiguration(work_.ActiveConfiguration()) != nullptr)
      return;
    Configuration c;
    c.id = (uint64_t{1} << 57) + 2;
    c.name = "(rest pose holds)";
    work_.GetConfigurations().push_back(std::move(c));
    work_.SetActiveConfigurationRaw(work_.GetConfigurations().back().id);
  }

  void Hold(uint64_t mate, MateDof dof, double value) {
    Configuration* c = work_.FindConfiguration(work_.ActiveConfiguration());
    MateOverride* o = nullptr;
    for (MateOverride& cand : c->mateOverrides)
      if (cand.mate == mate)
        o = &cand;
    if (o == nullptr) {
      c->mateOverrides.push_back({});
      o = &c->mateOverrides.back();
      o->mate = mate;
    }
    if (dof == MateDof::Rotation)
      o->rotation = ExprAngle::FromRadians(value);
    else
      o->offset = ExprValue(value);
  }

  // The holds as the pins and held mates leave them: what every pose
  // starts from before it holds its coordinates.
  void Freeze() {
    base_ = work_.FindConfiguration(work_.ActiveConfiguration())->mateOverrides;
  }

  Saved Save() const {
    Saved s;
    for (const Occurrence& o : work_.GetOccurrences())
      s.occ.emplace_back(o.position, o.orientation);
    s.mates = work_.GetMates();
    s.relations = work_.GetRelations();
    return s;
  }
  void Restore(const Saved& s) {
    auto& occs = work_.GetOccurrences();
    for (size_t i = 0; i < occs.size() && i < s.occ.size(); i++) {
      occs[i].position = s.occ[i].first;
      occs[i].orientation = s.occ[i].second;
    }
    work_.GetMates() = s.mates;
    work_.GetRelations() = s.relations;
  }

  // The assembly solved with the coordinates at `q`, from `seed`.
  PoseAt Pose(const std::vector<Coord>& coords, const std::vector<double>& q,
              const Saved& seed) {
    Restore(seed);
    work_.FindConfiguration(work_.ActiveConfiguration())->mateOverrides = base_;
    for (size_t i = 0; i < coords.size(); i++)
      Hold(coords[i].mate, coords[i].dof, q[i]);
    solves_++;
    const assembly::SolveReport rep =
        assembly::Solve(work_, parts_, asms_, {}, false);
    PoseAt out;
    out.ok = rep.erroredMates == 0 && rep.loopsClosed && rep.limits.empty();
    if (!out.ok) {
      if (!rep.loopsClosed)
        out.why = "a loop does not close (" + Num(rep.residualMm) + " mm)";
      else if (!rep.limits.empty())
        out.why = "mate '" + rep.limits.front().name + "' would pass its " +
                  assembly::RangedValueName(rep.limits.front().value) +
                  " limit";
      else
        for (const Mate& m : work_.GetMates())
          if (MateErrored(m)) {
            out.why = "mate '" + m.name + "': " + m.error;
            break;
          }
    }
    for (const reactions::Prepared::PBody& b : prep_.bodies)
      if (const Occurrence* o = work_.FindById(b.occurrence))
        out.world[b.occurrence] = o->Rigid();
    out.state = Save();
    return out;
  }

  // Every load but the springs at a pose: the stated loads and the weights.
  std::vector<reactions::Load> LoadsAt(const PoseAt& p) const {
    return reactions::At(loadsOnly_,
                         [&](uint64_t id) { return p.world.at(id); })
        .loads;
  }

  // A spring's length at a pose; a torsion spring's angle (radians), on
  // the turn nearest its mate's where the search started.
  double SpringLength(const reactions::Prepared::PSpring& ps,
                      const PoseAt& p) const {
    if (ps.spring.kind == SpringKind::Torsion)
      return spring::AngleAt(spring::Ends{ps.occA, ps.occB, ps.localA,
                                          ps.localB, ps.frameA, ps.frameB},
                             p.world.at(ps.occA), p.world.at(ps.occB),
                             ps.nearRad);
    const glm::dvec3 a =
        glm::dvec3(p.world.at(ps.occA) * glm::dvec4(ps.localA, 1.0));
    const glm::dvec3 b =
        glm::dvec3(p.world.at(ps.occB) * glm::dvec4(ps.localB, 1.0));
    return glm::length(b - a);
  }

  // The generalised forces at `p0` (the pose at `q`): each load's virtual
  // work along each coordinate, from the poses a step `h` either side.
  Forces At(const std::vector<Coord>& coords, const std::vector<double>& q,
            const PoseAt& p0, const std::vector<double>& h) {
    Forces f;
    const size_t n = coords.size();
    f.q.assign(n, 0.0);
    f.scale.assign(n, 0.0);
    const std::vector<reactions::Load> loads = LoadsAt(p0);
    std::vector<double> length0, force0;
    for (const auto& ps : prep_.springs) {
      length0.push_back(SpringLength(ps, p0));
      force0.push_back(SearchForce(ps.spring, length0.back()));
    }
    for (size_t i = 0; i < n; i++) {
      std::vector<double> qp = q, qm = q;
      qp[i] = std::min(q[i] + h[i], coords[i].hi);
      qm[i] = std::max(q[i] - h[i], coords[i].lo);
      const double span = qp[i] - qm[i];
      if (span <= 0.0)
        return f;
      PoseAt pp = qp[i] == q[i] ? p0 : Pose(coords, qp, p0.state);
      PoseAt pm = qm[i] == q[i] ? p0 : Pose(coords, qm, p0.state);
      if (!pp.ok || !pm.ok)
        return f;
      for (const reactions::Load& l : loads) {
        const glm::dmat4 inv0 = glm::inverse(p0.world.at(l.occurrence));
        const glm::dvec3 a = glm::dvec3(pp.world.at(l.occurrence) * inv0 *
                                        glm::dvec4(l.pointMm, 1.0));
        const glm::dvec3 b = glm::dvec3(pm.world.at(l.occurrence) * inv0 *
                                        glm::dvec4(l.pointMm, 1.0));
        const glm::dvec3 v = (a - b) / span;
        f.q[i] += glm::dot(l.forceN, v);
        f.scale[i] += glm::length(l.forceN) * glm::length(v);
        if (l.momentNmm != glm::dvec3(0.0)) {
          const glm::dvec3 w =
              RotationVector(
                  glm::dmat3(pp.world.at(l.occurrence)) *
                  glm::transpose(glm::dmat3(pm.world.at(l.occurrence)))) /
              span;
          f.q[i] += glm::dot(l.momentNmm, w);
          f.scale[i] += glm::length(l.momentNmm) * glm::length(w);
        }
      }
      for (size_t s = 0; s < prep_.springs.size(); s++) {
        const double dl = (SpringLength(prep_.springs[s], pp) -
                           SpringLength(prep_.springs[s], pm)) /
                          span;
        f.q[i] += force0[s] * dl;
        f.scale[i] += std::abs(force0[s] * dl);
      }
    }
    f.ok = true;
    return f;
  }

  int Solves() const { return solves_; }
  AssemblyDocument& Work() { return work_; }

private:
  AssemblyDocument& work_;
  const reactions::Prepared& prep_;
  reactions::Prepared loadsOnly_;
  std::vector<MateOverride> base_;
  const assembly::PartResolver& parts_;
  const assembly::AssemblyResolver& asms_;
  int solves_ = 0;
};

const char* TypeWord(MateType t) {
  switch (t) {
  case MateType::Ball:
    return "ball";
  case MateType::Planar:
    return "planar";
  default:
    return "";
  }
}

} // namespace

void ApplyRest(AssemblyDocument& asmDoc, const Result& rest) {
  for (const Result::MateAt& at : rest.mates)
    if (Mate* m = asmDoc.FindMateById(at.mate)) {
      // Only what moved: a value that stands still keeps its expression.
      const auto moved = [](double a, double b) {
        return std::abs(a - b) > 1e-12 * std::max(1.0, std::abs(b));
      };
      if (moved(m->rotation, at.rotation))
        m->rotation = ExprAngle::FromRadians(at.rotation);
      if (moved(m->offset, at.offset))
        m->offset = ExprValue(at.offset);
      if (moved(m->dx, at.dx))
        m->dx = ExprValue(at.dx);
      if (moved(m->dy, at.dy))
        m->dy = ExprValue(at.dy);
      m->ballRotation = at.ballRotation;
    }
}

#ifdef HAVE_EIGEN

namespace {

// The rest of `work`, which it is left at (the coordinates written as its
// mates' values) when one is found, and left as it was when refused.
Result SettleOn(AssemblyDocument& work, const reactions::Prepared& prepared,
                const reactions::Request& request, const std::vector<Pin>& pins,
                const assembly::PartResolver& parts,
                const assembly::AssemblyResolver& asms) {
  // A torsion spring's angle is read on the turn nearest its mate's here:
  // over a study's samples the mate may have turned far from where the
  // problem was prepared.
  reactions::Prepared prep = prepared;
  for (reactions::Prepared::PSpring& ps : prep.springs)
    if (ps.spring.kind == SpringKind::Torsion)
      if (const Mate* m = work.FindMateById(ps.spring.mateId))
        ps.nearRad = m->rotation;
  Engine eng(work, prep, parts, asms);
  // Whatever happens, the copy's configurations go back as they were (the
  // holds were the search's), and a refusal leaves its pose too.
  struct Guard {
    AssemblyDocument& work;
    Engine& eng;
    std::vector<Configuration> configurations;
    uint64_t active;
    Saved state;
    bool settled = false;
    ~Guard() {
      if (!settled)
        eng.Restore(state);
      work.GetConfigurations() = configurations;
      work.SetActiveConfigurationRaw(active);
    }
  } guard{work, eng, work.GetConfigurations(), work.ActiveConfiguration(),
          eng.Save()};
  eng.EnsureConfiguration();

  std::set<uint64_t> held;
  for (const reactions::HoldSpec& h : request.hold)
    held.insert(h.mate);
  std::set<std::pair<uint64_t, int>> pinned;
  for (const Pin& p : pins) {
    eng.Hold(p.mate, p.dof, p.value);
    pinned.insert({p.mate, static_cast<int>(p.dof)});
  }
  // A held mate stands where it is, round a loop too.
  for (const Mate& m : work.GetMates())
    if (held.count(m.id))
      for (MateDof d : {MateDof::Rotation, MateDof::Offset})
        if (assembly::MateHasDof(m.type, d) &&
            !pinned.count({m.id, static_cast<int>(d)}))
          eng.Hold(m.id, d, assembly::MateDofValue(m, d));
  eng.Freeze();

  // What a relation sets is not free.
  std::set<std::pair<uint64_t, int>> dependent;
  for (const Relation& r : work.GetRelations()) {
    if (work.RelationSuppressed(r.id))
      continue;
    // Two inputs drive their third forward: it is set, they settle.
    if (r.TwoInputs() && r.terms.size() == 3) {
      dependent.insert(
          {r.terms.back().mate, static_cast<int>(r.terms.back().dof)});
      continue;
    }
    if (r.HasTerms())
      Refuse("relation '" + r.name +
             "' couples several mates, and the rest pose does not settle "
             "through such a relation yet: suppress it in a configuration, "
             "or hold its mates (`hold`)");
    dependent.insert({r.mateB, static_cast<int>(r.dofB)});
  }

  std::unordered_map<uint64_t, bool> ground;
  for (const reactions::Prepared::PBody& b : prep.bodies)
    ground[b.occurrence] = b.ground;
  const Configuration* cfg = work.ActiveConfig();

  // The candidates: every DOF a mate leaves free that moves something and
  // nothing else sets.
  std::vector<Coord> cands;
  for (const Mate& m : work.GetMates()) {
    if (work.MateSuppressed(m.id) || m.joint || m.type == MateType::Fastened ||
        m.a.occurrenceId == m.b.occurrenceId)
      continue;
    const auto a = ground.find(m.a.occurrenceId);
    const auto b = ground.find(m.b.occurrenceId);
    if (a == ground.end() || b == ground.end() || (a->second && b->second))
      continue;
    if (held.count(m.id))
      continue;
    if (m.type == MateType::Ball || m.type == MateType::Planar)
      Refuse("mate '" + m.name + "' is a " + TypeWord(m.type) +
             " mate, and the rest pose settles revolute, slider and "
             "cylindrical mates only: hold it (`hold`) for this, or make it "
             "one of those");
    for (MateDof d : {MateDof::Rotation, MateDof::Offset}) {
      if (!reactions::Free(m.type)[reactions::ComponentOf(d)])
        continue;
      if (pinned.count({m.id, static_cast<int>(d)}) ||
          dependent.count({m.id, static_cast<int>(d)}))
        continue;
      if (const MateOverride* o = cfg ? cfg->OverrideForMate(m.id) : nullptr;
          o && ((d == MateDof::Rotation && o->rotation) ||
                (d == MateDof::Offset && o->offset)))
        continue;
      Coord c;
      c.mate = m.id;
      c.name = m.name;
      c.dof = d;
      c.start = assembly::MateDofValue(m, d);
      if (const auto r = assembly::RangeOf(m, d == MateDof::Rotation
                                                  ? RangedValue::Rotation
                                                  : RangedValue::Offset)) {
        c.lo = r->min;
        c.hi = r->max;
        c.ranged = true;
      }
      cands.push_back(std::move(c));
    }
  }

  // Where it stands, solved with the pins: the start.
  const Saved initial = eng.Save();
  PoseAt base = eng.Pose({}, {}, initial);
  if (!base.ok)
    Refuse("the assembly does not solve where it stands with what is held "
           "(" +
           base.why + "), so there is no pose to settle from");

  // The size of the mechanism: what a slide's step and a turn's lever are
  // measured against.
  double lc = 1.0;
  {
    glm::dvec3 lo(std::numeric_limits<double>::infinity()), hi(-lo);
    const auto take = [&](const glm::dvec3& p) {
      lo = glm::min(lo, p);
      hi = glm::max(hi, p);
    };
    const reactions::Problem pr = reactions::At(
        [&] {
          reactions::Prepared c = prep;
          c.springs.clear();
          return c;
        }(),
        [&](uint64_t id) { return base.world.at(id); });
    for (const reactions::Joint& j : pr.joints)
      take(j.pointMm);
    for (const reactions::Load& l : pr.loads)
      take(l.pointMm);
    for (const auto& ps : prep.springs) {
      take(glm::dvec3(base.world.at(ps.occA) * glm::dvec4(ps.localA, 1.0)));
      take(glm::dvec3(base.world.at(ps.occB) * glm::dvec4(ps.localB, 1.0)));
    }
    if (lo.x <= hi.x)
      lc = std::max(lc, glm::length(hi - lo));
  }

  // Which candidates are coordinates: held with those already taken, a
  // small move of one must still let every loop close. Round a four-bar the
  // first revolute is taken and the other three follow it.
  std::vector<Coord> coords;
  std::vector<double> q;
  for (const Coord& c : cands) {
    const double step = c.dof == MateDof::Rotation ? 0.02 : 0.02 * lc;
    double v = c.start + step;
    if (v > c.hi)
      v = c.start - step;
    if (v < c.lo)
      continue; // a range narrower than the step: it stands still
    std::vector<Coord> with = coords;
    with.push_back(c);
    std::vector<double> qv = q;
    qv.push_back(v);
    const PoseAt p = eng.Pose(with, qv, base.state);
    if (!p.ok)
      continue;
    double moved = 0.0;
    for (const auto& [id, w] : p.world)
      moved = std::max(
          moved,
          glm::length(glm::dvec3(w[3]) - glm::dvec3(base.world.at(id)[3])) +
              lc * glm::length(glm::dvec3(w[0]) -
                               glm::dvec3(base.world.at(id)[0])));
    if (moved < 1e-9 * lc)
      continue;
    coords.push_back(c);
    q.push_back(c.start);
  }
  if (coords.empty())
    Refuse("no free degree of freedom: every mate that moves is driven, "
           "held, fixed by a configuration or set by a relation, so there is "
           "nothing to settle");
  const size_t n = coords.size();

  int dampers = 0;
  double ref = 0.0; // the loads' size, N*mm
  {
    for (const reactions::Load& l : eng.LoadsAt(base))
      ref += glm::length(l.forceN) * lc + glm::length(l.momentNmm);
    for (const auto& ps : prep.springs) {
      if (ps.spring.kind == SpringKind::Damper) {
        dampers++;
        continue;
      }
      // A torsion spring's moment and rate are already N*mm a radian.
      const double reach = ps.spring.kind == SpringKind::Torsion ? 1.0 : lc;
      ref +=
          std::abs(SearchForce(ps.spring, eng.SpringLength(ps, base))) * reach +
          RateScale(ps.spring) * reach * reach;
    }
  }
  if (ref <= 0.0)
    Refuse("nothing acts on the free degrees of freedom (" +
           coords.front().Label() +
           (n > 1 ? " and " + std::to_string(n - 1) + " more" : "") +
           "): no spring, weight or load. Add `gravity`, a load or a "
           "spring");

  std::vector<double> unit(n), hq(n), hk(n), maxStep(n);
  for (size_t i = 0; i < n; i++) {
    const bool turn = coords[i].dof == MateDof::Rotation;
    unit[i] = turn ? 1.0 : lc;
    hq[i] = turn ? 1e-4 : 1e-4 * lc;
    hk[i] = turn ? 1e-3 : 1e-3 * lc;
    maxStep[i] = turn ? 0.5 : 0.5 * lc;
  }
  const auto worst = [&](const Forces& f, const std::vector<double>& at,
                         bool freeOnly) {
    double w = 0.0;
    for (size_t i = 0; i < n; i++) {
      if (freeOnly && ((at[i] <= coords[i].lo && f.q[i] < 0.0) ||
                       (at[i] >= coords[i].hi && f.q[i] > 0.0)))
        continue;
      w = std::max(w, std::abs(f.q[i]) * unit[i]);
    }
    return w / ref;
  };

  PoseAt cur = eng.Pose(coords, q, base.state);
  Forces fq = eng.At(coords, q, cur, hq);
  if (!cur.ok || !fq.ok)
    Refuse("the assembly does not solve a small step from where it stands (" +
           cur.why + "), so its rest cannot be searched for");

  // The stiffness, d(-Q)/dq, scaled to N*mm per unit move, symmetrised.
  const auto stiffness =
      [&](const std::vector<double>& at,
          const PoseAt& p) -> std::optional<Eigen::MatrixXd> {
    Eigen::MatrixXd k(n, n);
    for (size_t j = 0; j < n; j++) {
      std::vector<double> ap = at, am = at;
      ap[j] = std::min(at[j] + hk[j], coords[j].hi);
      am[j] = std::max(at[j] - hk[j], coords[j].lo);
      const double span = ap[j] - am[j];
      if (span <= 0.0)
        return std::nullopt;
      const PoseAt pp = ap[j] == at[j] ? p : eng.Pose(coords, ap, p.state);
      const PoseAt pm = am[j] == at[j] ? p : eng.Pose(coords, am, p.state);
      if (!pp.ok || !pm.ok)
        return std::nullopt;
      const Forces fp = eng.At(coords, ap, pp, hq);
      const Forces fm = eng.At(coords, am, pm, hq);
      if (!fp.ok || !fm.ok)
        return std::nullopt;
      for (size_t i = 0; i < n; i++)
        k(static_cast<Eigen::Index>(i), static_cast<Eigen::Index>(j)) =
            -(fp.q[i] - fm.q[i]) / span * unit[i] * unit[j];
    }
    return Eigen::MatrixXd(0.5 * (k + k.transpose()));
  };

  constexpr int kMaxIterations = 100;
  constexpr double kSettled = 1e-9; // worst force left / ref
  constexpr double kStalled = 1e-5; // accepted when no step improves it
  constexpr double kNeutral = 1e-7; // stiffness / ref
  int iterations = 0, escapes = 0;
  Eigen::MatrixXd kAtRest;
  while (true) {
    if (iterations++ >= kMaxIterations) {
      std::string left;
      for (size_t i = 0; i < n; i++)
        left += (left.empty() ? "" : ", ") + coords[i].Label() + " " +
                ForceText(coords[i].dof, fq.q[i]);
      Refuse("found no rest in " + std::to_string(kMaxIterations) +
             " steps: the generalised forces left are " + left);
    }
    // Free: not pressed onto a limit.
    std::vector<size_t> freeIx;
    for (size_t i = 0; i < n; i++)
      if (!((q[i] <= coords[i].lo && fq.q[i] < 0.0) ||
            (q[i] >= coords[i].hi && fq.q[i] > 0.0)))
        freeIx.push_back(i);
    const auto kOpt = stiffness(q, cur);
    if (!kOpt)
      Refuse("the assembly does not solve a small step from the pose the "
             "search reached, so its stiffness there is not known");
    const Eigen::MatrixXd& k = *kOpt;
    const double left = worst(fq, q, true);

    const size_t nf = freeIx.size();
    Eigen::MatrixXd kf(nf, nf);
    Eigen::VectorXd gf(nf);
    for (size_t a = 0; a < nf; a++) {
      gf(static_cast<Eigen::Index>(a)) = fq.q[freeIx[a]] * unit[freeIx[a]];
      for (size_t b = 0; b < nf; b++)
        kf(static_cast<Eigen::Index>(a), static_cast<Eigen::Index>(b)) =
            k(static_cast<Eigen::Index>(freeIx[a]),
              static_cast<Eigen::Index>(freeIx[b]));
    }
    Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> es;
    if (nf > 0)
      es.compute(kf);

    if (left <= kSettled || nf == 0) {
      // A balance. Stable when the energy curves up every free way.
      if (nf > 0 && es.eigenvalues()(0) < -kNeutral * ref && escapes < 3) {
        // A maximum or a saddle: leave it the way the energy falls.
        escapes++;
        const Eigen::VectorXd v = es.eigenvectors().col(0);
        std::vector<double> dq(n, 0.0);
        double scale = 0.0;
        for (size_t a = 0; a < nf; a++) {
          dq[freeIx[a]] = v(static_cast<Eigen::Index>(a)) * unit[freeIx[a]];
          scale = std::max(scale, std::abs(dq[freeIx[a]]) / maxStep[freeIx[a]]);
        }
        bool moved = false;
        for (double sign : {1.0, -1.0}) {
          std::vector<double> q1 = q;
          for (size_t i = 0; i < n; i++)
            q1[i] = std::clamp(q[i] + sign * 0.2 * dq[i] / scale, coords[i].lo,
                               coords[i].hi);
          PoseAt p1 = eng.Pose(coords, q1, cur.state);
          if (!p1.ok)
            continue;
          Forces f1 = eng.At(coords, q1, p1, hq);
          if (!f1.ok)
            continue;
          q = q1;
          cur = std::move(p1);
          fq = std::move(f1);
          moved = true;
          break;
        }
        if (moved)
          continue;
      }
      kAtRest = k;
      break;
    }

    // A Newton step on the free coordinates, each curvature taken by its
    // size so a step never climbs (and a flat one is held to the trust
    // region).
    const double floor =
        std::max(kNeutral * ref, 1e-6 * es.eigenvalues().cwiseAbs().maxCoeff());
    Eigen::VectorXd lam = es.eigenvalues().cwiseAbs().cwiseMax(floor);
    const Eigen::VectorXd stepScaled =
        es.eigenvectors() *
        (es.eigenvectors().transpose() * gf).cwiseQuotient(lam);
    std::vector<double> d(n, 0.0);
    double over = 1.0;
    for (size_t a = 0; a < nf; a++) {
      const size_t i = freeIx[a];
      d[i] = stepScaled(static_cast<Eigen::Index>(a)) * unit[i];
      over = std::max(over, std::abs(d[i]) / maxStep[i]);
    }
    for (double& x : d)
      x /= over;

    bool accepted = false;
    double t = 1.0;
    for (int halve = 0; halve < 16 && !accepted; halve++, t *= 0.5) {
      std::vector<double> q1 = q;
      for (size_t i = 0; i < n; i++)
        q1[i] = std::clamp(q[i] + t * d[i], coords[i].lo, coords[i].hi);
      if (q1 == q)
        break;
      PoseAt p1 = eng.Pose(coords, q1, cur.state);
      if (!p1.ok)
        continue;
      Forces f1 = eng.At(coords, q1, p1, hq);
      if (!f1.ok)
        continue;
      // The energy's change along the step, by the trapezoid rule.
      double dv = 0.0;
      for (size_t i = 0; i < n; i++)
        dv -= 0.5 * (fq.q[i] + f1.q[i]) * (q1[i] - q[i]);
      if (dv < 0.0 || (dv <= 1e-12 * ref && worst(f1, q1, true) < left)) {
        q = std::move(q1);
        cur = std::move(p1);
        fq = std::move(f1);
        accepted = true;
      }
    }
    for (size_t i = 0; i < n; i++)
      if (!coords[i].ranged && coords[i].dof == MateDof::Offset &&
          std::abs(q[i] - coords[i].start) > 20.0 * lc)
        Refuse("unbounded: nothing stops " + coords[i].Label() +
               ", which had "
               "slid " +
               ValueText(MateDof::Offset, q[i] - coords[i].start) +
               " when the search stopped -- no spring holds it there and it "
               "has no limit. Add a spring or a limit (set_mate "
               "offset_range_mm)");
    if (!accepted) {
      if (left <= kStalled) {
        kAtRest = k;
        break;
      }
      std::string list;
      for (size_t i = 0; i < n; i++)
        list += (list.empty() ? "" : ", ") + coords[i].Label() + " " +
                ForceText(coords[i].dof, fq.q[i]);
      Refuse("the search for the rest stalled with forces left (" + list +
             "): the energy has no lower pose near it the solve can reach");
    }
  }

  // At rest. What is pressed onto a limit is a load the springs do not
  // hold.
  for (size_t i = 0; i < n; i++) {
    const bool low = q[i] <= coords[i].lo && fq.q[i] < 0.0;
    const bool high = q[i] >= coords[i].hi && fq.q[i] > 0.0;
    if ((low || high) && std::abs(fq.q[i]) * unit[i] > kSettled * ref)
      Refuse("the springs do not hold the load: it drives " +
             coords[i].Label() + " onto its limit at " +
             ValueText(coords[i].dof, q[i]) + ", pressing on it with " +
             ForceText(coords[i].dof, fq.q[i]) +
             ". A stiffer spring, more preload or less load would hold it "
             "inside");
  }
  {
    std::vector<size_t> freeIx;
    for (size_t i = 0; i < n; i++)
      if (!((q[i] <= coords[i].lo && fq.q[i] < 0.0) ||
            (q[i] >= coords[i].hi && fq.q[i] > 0.0)))
        freeIx.push_back(i);
    if (!freeIx.empty()) {
      const size_t nf = freeIx.size();
      Eigen::MatrixXd kf(nf, nf);
      for (size_t a = 0; a < nf; a++)
        for (size_t b = 0; b < nf; b++)
          kf(static_cast<Eigen::Index>(a), static_cast<Eigen::Index>(b)) =
              kAtRest(static_cast<Eigen::Index>(freeIx[a]),
                      static_cast<Eigen::Index>(freeIx[b]));
      Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> es(kf);
      const double lmin = es.eigenvalues()(0);
      Eigen::Index big = 0;
      es.eigenvectors().col(0).cwiseAbs().maxCoeff(&big);
      const Coord& c = coords[freeIx[static_cast<size_t>(big)]];
      if (lmin < -kNeutral * ref)
        Refuse("unstable: the only balance found is one moving " + c.Label() +
               " away from lowers the energy (a maximum, as a pendulum "
               "stood upright), and no stable rest was found from it");
      if (lmin <= kNeutral * ref)
        Refuse("neutral: nothing holds " + c.Label() + " at " +
               ValueText(c.dof, q[freeIx[static_cast<size_t>(big)]]) +
               " -- no spring, weight or load changes as it moves, so it has "
               "no one rest. Hold it (`hold`), or add what acts on it");
    }
  }

  Result out;
  out.iterations = iterations;
  out.dampers = dampers;
  for (const auto& ps : prep.springs) {
    if (ps.spring.kind == SpringKind::Damper)
      continue;
    const double len = eng.SpringLength(ps, cur);
    if (const std::string st = spring::StateWhy(ps.spring, len); !st.empty())
      Refuse("the springs do not hold the load: at the rest found, spring " +
             st);
    if (ps.spring.kind == SpringKind::Torsion) {
      SpringAt at;
      at.spring = ps.spring.id;
      at.name = ps.spring.name;
      at.torsion = true;
      at.angleRad = len;
      at.momentNmm = spring::MomentNmm(ps.spring, len);
      out.springs.push_back(std::move(at));
      continue;
    }
    std::string why;
    const auto f = spring::ForceN(ps.spring, len, &why);
    if (!f)
      Refuse("the springs do not hold the load: at the rest found, " + why);
    SpringAt at;
    at.spring = ps.spring.id;
    at.name = ps.spring.name;
    at.lengthMm = len;
    at.forceN = *f;
    out.springs.push_back(std::move(at));
  }
  for (size_t i = 0; i < n; i++) {
    Coordinate c;
    c.mate = coords[i].mate;
    c.name = coords[i].name;
    c.dof = coords[i].dof;
    c.start = coords[i].start;
    c.value = q[i];
    c.forceLeft = fq.q[i];
    c.stiffness =
        kAtRest(static_cast<Eigen::Index>(i), static_cast<Eigen::Index>(i)) /
        (unit[i] * unit[i]);
    out.coordinates.push_back(std::move(c));
  }
  out.residual = worst(fq, q, false);
  for (const Occurrence& o : work.GetOccurrences())
    out.worlds.emplace_back(o.id, cur.world.count(o.id) ? cur.world.at(o.id)
                                                        : o.Rigid());
  // The copy is left at rest, the coordinates written as its mates' own
  // values and the holds made for the search taken back, so the next
  // sample of a study starts here.
  eng.Restore(cur.state);
  for (const Coord& c : coords)
    for (Mate& m : work.GetMates())
      if (m.id == c.mate)
        assembly::SetMateDof(m, c.dof, q[&c - coords.data()]);
  for (const Mate& m : work.GetMates())
    out.mates.push_back(
        {m.id, m.rotation, m.offset, m.dx, m.dy, m.ballRotation});
  out.solves = eng.Solves();
  guard.settled = true;
  return out;
}

} // namespace

Result Settle(const AssemblyDocument& asmDoc,
              const assembly::PartResolver& parts,
              const assembly::AssemblyResolver& asms,
              const reactions::Request& request,
              const assembly::AssemblyMass* mass,
              const std::vector<Pin>& pins) {
  const reactions::Prepared prep =
      reactions::Prepare(asmDoc, parts, asms, request, mass);
  AssemblyDocument work = asmDoc;
  return SettleOn(work, prep, request, pins, parts, asms);
}

std::vector<SampleRest> SettleOver(const AssemblyDocument& asmDoc,
                                   const assembly::PartResolver& parts,
                                   const assembly::AssemblyResolver& asms,
                                   const reactions::Request& request,
                                   const assembly::AssemblyMass* mass,
                                   const MotionStudy& study) {
  if (const std::string why = motion::WhyNot(asmDoc, study, asms); !why.empty())
    Refuse(why);
  if (!study.driverPath.empty())
    Refuse("the study drives a mate inside a flexible placement, which the "
           "rest pose does not reach");
  AssemblyDocument work = asmDoc;
  if (study.configuration)
    work.SetActiveConfigurationRaw(*study.configuration);
  std::vector<Pin> holds;
  for (size_t k = 0; k < study.holds.size(); k++) {
    if (const std::string why =
            motion::WhyNotHold(asmDoc, study, k, parts, asms);
        !why.empty())
      Refuse(why);
    const MotionHold& h = study.holds[k];
    if (!h.path.empty())
      Refuse("the study holds a mate inside a flexible placement, which the "
             "rest pose does not reach");
    holds.push_back({h.mate, h.dof, h.value});
  }
  const reactions::Prepared prep =
      reactions::Prepare(work, parts, asms, request, mass);
  const auto pinsAt = [&](double v) {
    std::vector<Pin> pins = holds;
    pins.push_back({study.driverMate, study.driverDof, v});
    return pins;
  };

  const int samples = std::max(1, static_cast<int>(study.samples));
  const double from = motion::ValueAt(study, 0.0);
  const double to = motion::ValueAt(study, 1.0);
  // Walked to the start from where the driver stands, at the study's own
  // step, so a loop stays on its branch and the rest is followed there.
  {
    const Mate* d = work.FindMateById(study.driverMate);
    const double v0 = d ? assembly::MateDofValue(*d, study.driverDof) : from;
    const double step =
        samples > 1 ? std::abs(to - from) / (samples - 1) : std::abs(from - v0);
    const int walk =
        step > 0.0 ? static_cast<int>(std::ceil(std::abs(from - v0) / step))
                   : 0;
    for (int w = 1; w < walk; w++) {
      try {
        (void)SettleOn(work, prep, request, pinsAt(v0 + (from - v0) * w / walk),
                       parts, asms);
      } catch (const std::exception&) {
        // A pose on the way that does not settle: the walk goes on from
        // the last one that did.
      }
    }
  }
  std::vector<SampleRest> out;
  for (int i = 0; i < samples; i++) {
    SampleRest r;
    r.sample = static_cast<size_t>(i);
    r.driver = motion::ValueAt(
        study, samples > 1 ? static_cast<double>(i) / (samples - 1) : 0.0);
    try {
      r.rest = SettleOn(work, prep, request, pinsAt(r.driver), parts, asms);
    } catch (const std::exception& e) {
      r.refused = e.what();
    }
    out.push_back(std::move(r));
  }
  return out;
}

#else

Result Settle(const AssemblyDocument&, const assembly::PartResolver&,
              const assembly::AssemblyResolver&, const reactions::Request&,
              const assembly::AssemblyMass*, const std::vector<Pin>&) {
  Refuse("this build has no Eigen, which the rest pose is solved with");
}
std::vector<SampleRest>
SettleOver(const AssemblyDocument&, const assembly::PartResolver&,
           const assembly::AssemblyResolver&, const reactions::Request&,
           const assembly::AssemblyMass*, const MotionStudy&) {
  Refuse("this build has no Eigen, which the rest pose is solved with");
}

#endif

} // namespace equilibrium
