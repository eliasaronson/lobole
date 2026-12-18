// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/AssemblyLoopSolve.h"
#include "core/Angles.h"
#include "core/AssemblySolve.h" // ClampToCone

#include <glm/gtc/constants.hpp>
#include <glm/gtc/matrix_transform.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <unordered_set>

#ifdef HAVE_EIGEN
#include <Eigen/Dense>
#endif

namespace assembly {

// THE definition of a mate's adjustment, in double like everything it
// composes: a chain of float matrices left ~1e-3 mm of noise at 100 mm
// scale, enough to swamp the loop solver's finite-difference Jacobian and
// stall it just short of closing.
glm::dmat4 MateAdjustFor(bool flipped, double rotation, double offset,
                         double dx, double dy, const glm::dquat& ballRotation) {
  glm::dmat4 a(1.0);
  a = glm::translate(a, glm::dvec3(dx, dy, offset));
  a = glm::rotate(a, rotation, glm::dvec3(0.0, 0.0, 1.0));
  a *= glm::mat4_cast(ballRotation);
  if (flipped)
    a = glm::rotate(a, glm::pi<double>(), glm::dvec3(1.0, 0.0, 0.0));
  return a;
}

bool DeriveMateDofs(const glm::dmat4& rel, MateDerive how, bool& flipped,
                    double& rotation, double& dx, double& dy, double& offset,
                    glm::dquat& ballRotation) {
  // A fastened adjust is T(dx,dy,offset) * Rz(rotation) * B * [Rx(180)].
  // Square frames need no B: the rotation part is then the third column's
  // sign and one atan2, and the translation IS the fourth column.
  const bool over = rel[2][2] < 0.0;
  const double turn = std::atan2(rel[0][1], rel[0][0]);
  const glm::dquat none(1.0, 0.0, 0.0, 0.0);
  const double tx = how == MateDerive::Pose ? rel[3][0] : 0.0;
  const double ty = how == MateDerive::Pose ? rel[3][1] : 0.0;
  const double tz = how == MateDerive::Pose ? rel[3][2] : 0.0;

  // Compose it back and see whether that is what we were given. `Twist`
  // discards the translation deliberately, so only the rotation is checked
  // there — but it is checked, which is what separates "turned a quarter
  // out" from "these two frames are skew and no turn will seat them".
  // A twist tolerates what a placement read off a screen carries (1e-3);
  // a pose holds the parts where they lie, so anything past rounding noise
  // goes into B rather than being squared away.
  const glm::dmat4 back = MateAdjustFor(over, turn, tz, tx, ty, none);
  const double tol = how == MateDerive::Twist ? 1e-3 : 1e-9;
  bool square = true;
  for (int c = 0; c < 3; c++)
    for (int r = 0; r < 3; r++)
      if (std::abs(back[c][r] - rel[c][r]) > tol)
        square = false;

  glm::dquat ball = none;
  if (!square) {
    // A twist is read about the connector axis, and skew frames have no
    // common one: refused. A pose only has to HOLD the parts where they
    // are, and the adjust's B carries whatever turn Rz and the flip leave,
    // so it always can: B = Rz(-turn) * R * [Rx(180)]^-1.
    if (how == MateDerive::Twist)
      return false;
    const glm::dmat3 rot(rel);
    glm::dmat3 unflip(1.0);
    if (over)
      unflip = glm::dmat3(
          glm::rotate(glm::dmat4(1.0), glm::pi<double>(), glm::dvec3(1, 0, 0)));
    const glm::dmat3 untwist(
        glm::rotate(glm::dmat4(1.0), -turn, glm::dvec3(0, 0, 1)));
    ball =
        glm::normalize(glm::quat_cast(untwist * rot * glm::transpose(unflip)));
  }

  flipped = over;
  rotation = turn;
  dx = tx;
  dy = ty;
  offset = tz;
  ballRotation = ball;
  return true;
}

int MateDofCount(MateType type) {
  switch (type) {
  case MateType::Fastened:
    return 0;
  case MateType::Revolute: // rotation about Z
  case MateType::Slider:   // translation along Z
    return 1;
  case MateType::Cylindrical: // both
    return 2;
  case MateType::Planar: // dx, dy, spin
  case MateType::Ball:   // free 3-axis rotation
    return 3;
  }
  return 0;
}

namespace {

// A loop closes when its error transform is the identity; this is the
// tolerance on that, in mm. Deliberately the 1e-3 the A3 consistency check
// already used, so "closed" keeps meaning what it meant.
constexpr double kCloseTolMm = 1e-3;
// Where a closed loop is taken to before its pose is kept: far under any
// tolerance, at the rounding of placements a metre or so across.
constexpr double kSettledMm = 1e-10;

glm::dmat4 AdjustOfD(const LoopMate& m) {
  return MateAdjustFor(m.flipped, m.rotation, m.offset, m.dx, m.dy,
                       m.ballRotation);
}

// Rotation vector of R (axis * angle). Via the quaternion rather than the
// matrix-log series: the series needs separate branches at 0 and at pi, and
// this one is well conditioned everywhere.
glm::dvec3 LogSo3(const glm::dmat3& rot) {
  glm::dquat q = glm::normalize(glm::quat_cast(rot));
  if (q.w < 0.0) // shortest path: -q is the same rotation
    q = glm::dquat(-q.w, -q.x, -q.y, -q.z);
  const glm::dvec3 v(q.x, q.y, q.z);
  const double vn = glm::length(v);
  if (vn < 1e-15)
    return glm::dvec3(0.0);
  return v * (2.0 * std::atan2(vn, q.w) / vn);
}

glm::dquat ExpSo3(const glm::dvec3& w) {
  const double th = glm::length(w);
  if (th < 1e-15)
    return glm::dquat(1.0, 0.0, 0.0, 0.0);
  const glm::dvec3 axis = w / th;
  const double s = std::sin(th * 0.5);
  return glm::dquat(std::cos(th * 0.5), axis.x * s, axis.y * s, axis.z * s);
}

// q layout: each mate contributes MateDofCount(type) entries, in mate order.
struct Packing {
  std::vector<int> columnOf; // per mate -> first column, -1 when it has none
  int cols = 0;
};

} // namespace

int DofColumn(MateType type, MateDof dof, int firstColumn) {
  if (firstColumn < 0)
    return -1;
  // Mirrors SeedQ/AdjustAt's packing order per type.
  switch (type) {
  case MateType::Revolute:
    return dof == MateDof::Rotation ? firstColumn : -1;
  case MateType::Slider:
    return dof == MateDof::Offset ? firstColumn : -1;
  case MateType::Cylindrical:
    return dof == MateDof::Rotation ? firstColumn : firstColumn + 1;
  case MateType::Planar:
    return dof == MateDof::Rotation ? firstColumn + 2 : -1;
  case MateType::Ball:
  case MateType::Fastened:
    break;
  }
  return -1;
}

namespace {

Packing PackDofs(const std::vector<LoopMate>& mates) {
  Packing p;
  p.columnOf.assign(mates.size(), -1);
  for (size_t i = 0; i < mates.size(); i++) {
    const int n = MateDofCount(mates[i].type);
    if (n == 0)
      continue;
    p.columnOf[i] = p.cols;
    p.cols += n;
  }
  return p;
}

std::vector<double> SeedQ(const std::vector<LoopMate>& mates,
                          const Packing& pack) {
  std::vector<double> q(static_cast<size_t>(pack.cols), 0.0);
  for (size_t i = 0; i < mates.size(); i++) {
    const int c = pack.columnOf[i];
    if (c < 0)
      continue;
    const LoopMate& m = mates[i];
    switch (m.type) {
    case MateType::Revolute:
      q[c] = m.rotation;
      break;
    case MateType::Slider:
      q[c] = m.offset;
      break;
    case MateType::Cylindrical:
      q[c] = m.rotation;
      q[c + 1] = m.offset;
      break;
    case MateType::Planar:
      q[c] = m.dx;
      q[c + 1] = m.dy;
      q[c + 2] = m.rotation;
      break;
    case MateType::Ball: // a DELTA on the seed quaternion: starts at zero
    case MateType::Fastened:
      break;
    }
  }
  return q;
}

// Mate i's adjustment at the given q, without writing q into the LoopMate.
//
// Scalars are absolute (seeded from the stored pose); the ball rotation is a
// so(3) DELTA composed onto its seed, which keeps the unknown unconstrained —
// no unit-norm side condition for the solver to maintain.
glm::dmat4 AdjustAt(const LoopMate& seed, int col,
                    const std::vector<double>& q) {
  if (col < 0)
    return AdjustOfD(seed);
  switch (seed.type) {
  case MateType::Revolute:
    return MateAdjustFor(seed.flipped, q[col], seed.offset, seed.dx, seed.dy,
                         seed.ballRotation);
  case MateType::Slider:
    return MateAdjustFor(seed.flipped, seed.rotation, q[col], seed.dx, seed.dy,
                         seed.ballRotation);
  case MateType::Cylindrical:
    return MateAdjustFor(seed.flipped, q[col], q[col + 1], seed.dx, seed.dy,
                         seed.ballRotation);
  case MateType::Planar:
    return MateAdjustFor(seed.flipped, q[col + 2], seed.offset, q[col],
                         q[col + 1], seed.ballRotation);
  case MateType::Ball:
    return MateAdjustFor(
        seed.flipped, seed.rotation, seed.offset, seed.dx, seed.dy,
        glm::normalize(seed.ballRotation *
                       ExpSo3(glm::dvec3(q[col], q[col + 1], q[col + 2]))));
  case MateType::Fastened:
    break;
  }
  return AdjustOfD(seed);
}

// Written back into LoopMate fields ONCE, at the end.
std::vector<LoopMate> ApplyQ(const std::vector<LoopMate>& seed,
                             const Packing& pack,
                             const std::vector<double>& q) {
  std::vector<LoopMate> out = seed;
  for (size_t i = 0; i < out.size(); i++) {
    const int c = pack.columnOf[i];
    if (c < 0)
      continue;
    LoopMate& m = out[i];
    switch (m.type) {
    case MateType::Revolute:
      m.rotation = q[c];
      break;
    case MateType::Slider:
      m.offset = q[c];
      break;
    case MateType::Cylindrical:
      m.rotation = q[c];
      m.offset = q[c + 1];
      break;
    case MateType::Planar:
      m.dx = q[c];
      m.dy = q[c + 1];
      m.rotation = q[c + 2];
      break;
    case MateType::Ball: {
      // No step leaves the seed as it is, bit for bit: normalized again, its
      // last digit moved on every solve, and the solve writes it back, so a
      // converged loop changed the assembly's input key each time it was
      // solved (docs/requirements/README.md#input-hashes-read-the-design).
      const glm::dvec3 w(q[c], q[c + 1], q[c + 2]);
      if (w != glm::dvec3(0.0))
        m.ballRotation = glm::normalize(seed[i].ballRotation * ExpSo3(w));
      break;
    }
    case MateType::Fastened:
      break;
    }
  }
  return out;
}

// ONE tree walk, in double, driven by per-mate adjustments the caller chose.
// Both the public EvaluateTree and every residual evaluation inside the
// solver go through here, so there is no second copy of the composition to
// drift.
std::unordered_map<uint64_t, glm::dmat4>
WalkTree(const LoopProblem& problem, const std::vector<glm::dmat4>& adjust) {
  std::unordered_map<uint64_t, glm::dmat4> world;
  for (const auto& [id, m] : problem.anchor)
    world[id] = m;
  // In placement order, so every edge's `from` is already known.
  for (const LoopTreeEdge& e : problem.tree) {
    const auto from = world.find(e.from);
    if (from == world.end())
      continue; // a forest the caller built wrong; place what we can
    const LoopMate& m = problem.mates[e.mate];
    const glm::dmat4 fa(m.fa), fb(m.fb);
    world[e.to] = e.reversed
                      ? from->second * fb * glm::inverse(adjust[e.mate]) *
                            glm::inverse(fa)
                      : from->second * fa * adjust[e.mate] * glm::inverse(fb);
  }
  return world;
}

// The closure error of one cut mate as a 6-vector: translation in mm, then
// rotation scaled BY a characteristic length so it is also in mm — mixing raw
// mm with raw radians would make "close enough" depend on the document's units
// and on how big the part is.
//
// Decoupled ([t; log R]) rather than a true SE(3) log ([V^-1 t; log R]): the
// two have the same zero set and the same rank structure there, which is all a
// root-find and a rank count use, and this one has no V^-1 edge cases.
void CutResidual(const LoopMate& m, const glm::dmat4& adjust,
                 const std::unordered_map<uint64_t, glm::dmat4>& world,
                 double charLength, double* out) {
  const auto ita = world.find(m.aOcc);
  const auto itb = world.find(m.bOcc);
  if (ita == world.end() || itb == world.end()) {
    for (int i = 0; i < 6; i++)
      out[i] = 0.0;
    return;
  }
  const glm::dmat4 expected = ita->second * glm::dmat4(m.fa) * adjust;
  const glm::dmat4 actual = itb->second * glm::dmat4(m.fb);
  const glm::dmat4 err = glm::inverse(expected) * actual;
  const glm::dvec3 t(err[3]);
  const glm::dvec3 w = LogSo3(glm::dmat3(err));
  out[0] = t.x;
  out[1] = t.y;
  out[2] = t.z;
  out[3] = w.x * charLength;
  out[4] = w.y * charLength;
  out[5] = w.z * charLength;
}

// The spread of the placed occurrences, floored at 1 mm. Computed once from
// the SEED placement and then held fixed: a characteristic length that moved
// with q would move the objective under the solver.
double
CharacteristicLength(const std::unordered_map<uint64_t, glm::dmat4>& world) {
  bool any = false;
  glm::dvec3 lo(0.0), hi(0.0);
  for (const auto& [id, m] : world) {
    (void)id;
    const glm::dvec3 t(m[3]);
    if (!any) {
      lo = hi = t;
      any = true;
    } else {
      lo = glm::min(lo, t);
      hi = glm::max(hi, t);
    }
  }
  return std::max(1.0, any ? glm::length(hi - lo) : 0.0);
}

std::vector<glm::dmat4> AdjustsFrom(const std::vector<LoopMate>& mates) {
  std::vector<glm::dmat4> a;
  a.reserve(mates.size());
  for (const LoopMate& m : mates)
    a.push_back(AdjustOfD(m));
  return a;
}

} // namespace

std::unordered_map<uint64_t, glm::dmat4>
EvaluateTree(const LoopProblem& problem, const std::vector<LoopMate>& mates) {
  std::vector<glm::dmat4> adjust;
  adjust.reserve(problem.mates.size());
  for (size_t i = 0; i < problem.mates.size(); i++)
    adjust.push_back(AdjustOfD(i < mates.size() ? mates[i] : problem.mates[i]));
  return WalkTree(problem, adjust);
}

#ifdef HAVE_EIGEN

namespace {

// The diagnosis's extra unknowns: one connector of mate `mate` may tilt, by
// the rotation vector (q[column], q[column + 1], 0) in that connector's own
// frame, about its own origin. Connector A's tilt is composed BEFORE the
// joint motion — a revolute then turns about the tilted axis, a slider
// slides along it — and connector B's AFTER it, where it tilts the part that
// rides the joint. Both are needed: a wrong frame on B cannot be expressed as
// one on A (for a revolute, only at a single joint angle; for a slider, not
// at all).
struct Tilt {
  int mate = -1; // index into LoopProblem::mates; -1 = no tilt (the solve)
  bool onB = false;
  int column = 0;
  // Out: the tilt reached (radians) and the joint columns' own mobility with
  // it held.
  double angle = 0.0;
  int jointDof = 0;
};

glm::dmat4 TiltAt(const std::vector<double>& q, int column) {
  const size_t c = static_cast<size_t>(column);
  return glm::mat4_cast(ExpSo3(glm::dvec3(q[c], q[c + 1], 0.0)));
}

// ---- Limits (docs/assemblies/README.md#mate-limits) ------------------------

// Each column's box, and every ball's cone over its three columns.
struct Bounds {
  bool any = false;
  bool boxed = false; // any column has a box (else only cones)
  std::vector<double> lo, hi;
  // Which limit each column is, for the report: its mate and value.
  std::vector<int> mateOf;
  std::vector<RangedValue> valueOf;
  struct Cone {
    size_t mate = 0;
    int column = 0;
    double rad = 0.0;
  };
  std::vector<Cone> cones;
};

constexpr double kInf = std::numeric_limits<double>::infinity();

Bounds BoundsFor(const std::vector<LoopMate>& mates, const Packing& pack,
                 int cols) {
  Bounds b;
  b.lo.assign(static_cast<size_t>(cols), -kInf);
  b.hi.assign(static_cast<size_t>(cols), kInf);
  b.mateOf.assign(static_cast<size_t>(cols), -1);
  b.valueOf.assign(static_cast<size_t>(cols), RangedValue::Rotation);
  const auto box = [&](int col, size_t mate, RangedValue v,
                       const std::optional<MateRange>& r) {
    if (col < 0 || !r)
      return;
    const size_t c = static_cast<size_t>(col);
    b.lo[c] = r->min;
    b.hi[c] = std::max(r->min, r->max);
    b.mateOf[c] = static_cast<int>(mate);
    b.valueOf[c] = v;
    b.any = b.boxed = true;
  };
  for (size_t i = 0; i < mates.size(); i++) {
    const LoopMate& m = mates[i];
    const int c = pack.columnOf[i];
    if (c < 0)
      continue;
    switch (m.type) {
    case MateType::Revolute:
      box(c, i, RangedValue::Rotation, m.rotationRange);
      break;
    case MateType::Slider:
      box(c, i, RangedValue::Offset, m.offsetRange);
      break;
    case MateType::Cylindrical:
      box(c, i, RangedValue::Rotation, m.rotationRange);
      box(c + 1, i, RangedValue::Offset, m.offsetRange);
      break;
    case MateType::Planar:
      box(c, i, RangedValue::Dx, m.dxRange);
      box(c + 1, i, RangedValue::Dy, m.dyRange);
      box(c + 2, i, RangedValue::Rotation, m.rotationRange);
      break;
    case MateType::Ball:
      if (m.coneRad) {
        b.cones.push_back({i, c, *m.coneRad});
        b.any = true;
      }
      break;
    case MateType::Fastened:
      break;
    }
  }
  return b;
}

// The tilt of Z a ball's columns give it, on its seed.
double ConeTilt(const LoopMate& seed, const std::vector<double>& q, int c) {
  const size_t k = static_cast<size_t>(c);
  const glm::dquat rot = glm::normalize(
      seed.ballRotation * ExpSo3(glm::dvec3(q[k], q[k + 1], q[k + 2])));
  const glm::dvec3 z = rot * glm::dvec3(0.0, 0.0, 1.0);
  return std::acos(std::clamp(z.z, -1.0, 1.0));
}

// Every ball's tilt brought back inside its cone.
void ProjectCones(const Bounds& b, const std::vector<LoopMate>& mates,
                  std::vector<double>& q) {
  for (const Bounds::Cone& cone : b.cones) {
    const LoopMate& seed = mates[cone.mate];
    const size_t k = static_cast<size_t>(cone.column);
    const glm::dquat rot = glm::normalize(
        seed.ballRotation * ExpSo3(glm::dvec3(q[k], q[k + 1], q[k + 2])));
    const glm::dquat held = ClampToCone(ExprAngle::FromRadians(cone.rad), rot);
    if (held == rot)
      continue;
    // Back to a delta on the seed, which is what the columns hold.
    const glm::dquat delta =
        glm::normalize(glm::conjugate(seed.ballRotation) * held);
    const glm::dvec3 w = LogSo3(glm::mat3_cast(delta));
    q[k] = w.x;
    q[k + 1] = w.y;
    q[k + 2] = w.z;
  }
}

// One damped step `d` from `x` that stays inside the boxes: the least
// squares step with a value the step would take past a bound HELD at that
// bound and the step solved again for the others; a held value is let go
// where the model does better with it moving back inside (the sign of the
// quadratic model's slope along it). `A` is the damped normal matrix and
// `g` = -J^T r. Projecting an unbounded step back into the box instead
// spreads the motion over every value, the ones at a limit cannot take
// their share, and a loop resting on a limit creeps and stalls -- which is
// what another CAD's solver found and replaced with this.
Eigen::VectorXd BoundedStep(const Eigen::MatrixXd& A, const Eigen::VectorXd& g,
                            const std::vector<double>& x, const Bounds& b) {
  const int n = static_cast<int>(x.size());
  std::vector<int> held(static_cast<size_t>(n), 0); // -1 at lo, +1 at hi
  Eigen::VectorXd move = Eigen::VectorXd::Zero(n);
  Eigen::VectorXd last;
  for (int pass = 0; pass < 3 * n + 3; pass++) {
    Eigen::MatrixXd M = A;
    Eigen::VectorXd rhs = g;
    for (int p = 0; p < n; p++) {
      if (held[static_cast<size_t>(p)] == 0)
        continue;
      const double d = move[p];
      for (int q = 0; q < n; q++)
        if (q != p)
          rhs[q] -= M(q, p) * d;
      M.row(p).setZero();
      M.col(p).setZero();
      M(p, p) = 1.0;
      rhs[p] = d;
    }
    const Eigen::VectorXd d = M.ldlt().solve(rhs);
    if (!d.allFinite())
      return d;
    bool changed = false;
    for (int p = 0; p < n; p++) {
      const size_t k = static_cast<size_t>(p);
      if (held[k] != 0)
        continue;
      if (x[k] + d[p] < b.lo[k]) {
        held[k] = -1;
        move[p] = b.lo[k] - x[k];
        changed = true;
      } else if (x[k] + d[p] > b.hi[k]) {
        held[k] = 1;
        move[p] = b.hi[k] - x[k];
        changed = true;
      }
    }
    if (!changed)
      for (int p = 0; p < n; p++) {
        const size_t k = static_cast<size_t>(p);
        if (held[k] == 0)
          continue;
        const double slope = A.row(p).dot(d) - g[p];
        if ((held[k] < 0 && slope < 0.0) || (held[k] > 0 && slope > 0.0)) {
          held[k] = 0;
          changed = true;
        }
      }
    if (!changed)
      return d;
    last = d;
  }
  return last;
}

// The limits a loop that did not close stands against: at the bound, with
// the residual's descent (-g) pointing out of the range.
std::vector<LoopLimit> BindingLimits(const Bounds& b,
                                     const std::vector<LoopMate>& mates,
                                     const std::vector<double>& q,
                                     const Eigen::VectorXd& g) {
  std::vector<LoopLimit> out;
  for (size_t c = 0; c < b.lo.size(); c++) {
    if (b.mateOf[c] < 0)
      continue;
    const double tol = 1e-9 * (1 + std::abs(q[c]));
    const double descent = -g[static_cast<int>(c)];
    const bool lo = std::abs(q[c] - b.lo[c]) <= tol && descent < 0.0;
    const bool hi = std::abs(q[c] - b.hi[c]) <= tol && descent > 0.0;
    if (lo || hi)
      out.push_back({mates[static_cast<size_t>(b.mateOf[c])].id, b.valueOf[c],
                     hi ? b.hi[c] : b.lo[c], hi});
  }
  for (const Bounds::Cone& cone : b.cones)
    if (ConeTilt(mates[cone.mate], q, cone.column) >= cone.rad - 1e-9)
      out.push_back({mates[cone.mate].id, RangedValue::Cone, cone.rad, true});
  return out;
}

// ---- The same inputs give the same pose -------------------------------------
// (docs/assemblies/solver.md#the-same-inputs-give-the-same-pose)

// A ball's rotation at the columns `q` holds for it: its seed with the delta
// composed on.
glm::dquat BallAt(const LoopMate& seed, const std::vector<double>& q, int c) {
  const size_t k = static_cast<size_t>(c);
  return glm::normalize(seed.ballRotation *
                        ExpSo3(glm::dvec3(q[k], q[k + 1], q[k + 2])));
}

// Whether a step from `q` to `qn` takes a value that was inside its range out
// of it. A value already outside (a file that says so) may stay there.
bool LeavesRange(const Bounds& b, const std::vector<LoopMate>& mates,
                 const std::vector<double>& q, const std::vector<double>& qn) {
  for (size_t c = 0; c < b.lo.size(); c++) {
    const bool was = q[c] >= b.lo[c] && q[c] <= b.hi[c];
    if (was && (qn[c] < b.lo[c] || qn[c] > b.hi[c]))
      return true;
  }
  for (const Bounds::Cone& cone : b.cones) {
    const double now = ConeTilt(mates[cone.mate], qn, cone.column);
    if (now > cone.rad && now > ConeTilt(mates[cone.mate], q, cone.column))
      return true;
  }
  return false;
}

// A part held only by two balls -- a tie rod, a pushrod, a damper's body and
// shaft between their two eyes, an upright before its third ball joint is
// mated -- turns freely about the line through the balls' centres: nothing
// any mate, relation or pin says changes when it does. Only where it was
// placed says where it stands about that line, and that is the solve's to
// keep: an upright turned to some other spin is placed somewhere its builder
// never put it, and a part fastened to it as it then lies holds it there
// (docs/assemblies/solver.md#the-same-inputs-give-the-same-pose).
//
// The loop solve's steps leave the spin wherever they happen to take it, so
// the same inputs reached from two poses gave two spins. This turns each such
// segment back to the spin its SEED had, carried to the line it ends on by
// the least turn that takes the seed's line there (a swing, with no part
// about either line). That is a function of the seed and the solved line
// alone, not of the path the steps took: a segment whose line did not move
// stands as seeded, and one swung from A to B and back from B to A stands
// where it did, because the swing back is the swing there undone.
//
// A segment is the occurrences joined by every mate that is not a ball
// (fastened, revolute, slider...), and it qualifies when exactly two balls
// cross its boundary, no anchor is in it, and the two centres are apart.
// Turning the whole segment rigidly changes none of its own mates, so only
// the two balls' columns are written.
void SettleSpins(const LoopProblem& problem, const Packing& pack,
                 const Bounds& bounds,
                 const std::unordered_map<uint64_t, glm::dmat4>& seedWorld,
                 const std::unordered_map<uint64_t, glm::dmat4>& world,
                 std::vector<double>& q) {
  std::vector<size_t> edges;
  for (const LoopTreeEdge& e : problem.tree)
    edges.push_back(e.mate);
  for (size_t i : problem.cut)
    edges.push_back(i);
  std::unordered_map<uint64_t, uint64_t> parent;
  const std::function<uint64_t(uint64_t)> find = [&](uint64_t x) -> uint64_t {
    auto it = parent.find(x);
    if (it == parent.end() || it->second == x)
      return x;
    const uint64_t root = find(it->second);
    parent[x] = root;
    return root;
  };
  // Every other mate joins its two sides, the ones the walk did not use as
  // well (a joint judged after the pass, one whose frames did not resolve):
  // a segment something else also holds is not free to turn.
  std::vector<bool> walked(problem.mates.size(), false);
  for (size_t i : edges)
    walked[i] = true;
  for (size_t i = 0; i < problem.mates.size(); i++) {
    const LoopMate& m = problem.mates[i];
    parent.emplace(m.aOcc, m.aOcc);
    parent.emplace(m.bOcc, m.bOcc);
    if (m.type == MateType::Ball && walked[i])
      continue;
    const uint64_t ra = find(m.aOcc), rb = find(m.bOcc);
    if (ra != rb)
      parent[ra] = rb;
  }
  std::unordered_set<uint64_t> anchored;
  for (const auto& [occ, at] : problem.anchor)
    anchored.insert(find(occ));
  // Each segment's boundary balls, in edge order (so the result does not
  // depend on a hash map's order).
  struct End {
    size_t mate;
    bool insideB; // the segment is the ball's B side
  };
  std::vector<uint64_t> roots;
  std::unordered_map<uint64_t, std::vector<End>> ends;
  for (size_t i : edges) {
    const LoopMate& m = problem.mates[i];
    if (m.type != MateType::Ball || pack.columnOf[i] < 0)
      continue;
    const uint64_t ra = find(m.aOcc), rb = find(m.bOcc);
    if (ra == rb)
      continue;
    for (const auto& [root, insideB] :
         {std::pair<uint64_t, bool>{ra, false}, {rb, true}}) {
      auto& list = ends[root];
      if (list.empty())
        roots.push_back(root);
      list.push_back({i, insideB});
    }
  }
  const glm::dvec3 z(0.0, 0.0, 1.0);
  for (uint64_t root : roots) {
    const std::vector<End>& e = ends[root];
    if (e.size() != 2 || anchored.count(root) != 0 || e[0].mate == e[1].mate)
      continue;
    // The centres: each ball's connector origin on the segment's side, at
    // the seed and as solved; and the segment's orientation, read off its
    // first ball's inside connector, at both.
    glm::dvec3 centre[2], seedCentre[2];
    glm::dmat3 frame[2]; // the inside connector's world orientation
    glm::dmat3 seedFrame0(1.0);
    bool placed = true;
    for (int k = 0; k < 2; k++) {
      const LoopMate& m = problem.mates[e[k].mate];
      const uint64_t inside = e[k].insideB ? m.bOcc : m.aOcc;
      const glm::dmat4& f = e[k].insideB ? m.fb : m.fa;
      const auto wi = world.find(inside), si = seedWorld.find(inside);
      if (wi == world.end() || si == seedWorld.end()) {
        placed = false;
        break;
      }
      const glm::dmat4 now = wi->second * f, then = si->second * f;
      centre[k] = glm::dvec3(now[3]);
      seedCentre[k] = glm::dvec3(then[3]);
      frame[k] = glm::dmat3(now);
      if (k == 0)
        seedFrame0 = glm::dmat3(then);
    }
    if (!placed)
      continue;
    const glm::dvec3 span = centre[1] - centre[0];
    const glm::dvec3 seedSpan = seedCentre[1] - seedCentre[0];
    if (glm::length(span) < 1e-6 || glm::length(seedSpan) < 1e-6)
      continue;
    const glm::dvec3 u = glm::normalize(span);
    // Where the seed's orientation lands when swung, by the least turn, from
    // the seed's line onto the solved one; the turn about u that takes the
    // solved segment there is the spin the steps added.
    const glm::dvec3 u0 = glm::normalize(seedSpan);
    const double c = glm::dot(u0, u);
    if (c < -0.5)
      continue; // a segment turned end for end is no small swing
    const glm::dvec3 sxv = glm::cross(u0, u);
    const glm::dquat swing =
        glm::normalize(glm::dquat(1.0 + c, sxv.x, sxv.y, sxv.z));
    const glm::dquat want = swing * glm::quat_cast(seedFrame0);
    const glm::dquat back =
        glm::normalize(want * glm::conjugate(glm::quat_cast(frame[0])));
    double best =
        2.0 *
        std::atan2(glm::dot(glm::dvec3(back.x, back.y, back.z), u), back.w);
    if (best > glm::pi<double>())
      best -= glm::two_pi<double>();
    else if (best < -glm::pi<double>())
      best += glm::two_pi<double>();
    // Each ball's rotation with the segment turned by t about u: on the B
    // side the turn composes after the ball, on the A side before it (past
    // the mate's own twist). In the connector's frame, so exact.
    glm::dquat seedRot[2];
    glm::dvec3 axis[2];
    for (int k = 0; k < 2; k++) {
      const LoopMate& m = problem.mates[e[k].mate];
      seedRot[k] = BallAt(m, q, pack.columnOf[e[k].mate]);
      glm::dvec3 local = glm::transpose(frame[k]) * u;
      if (e[k].insideB) {
        if (m.flipped) // B is followed by Rx(pi): the axis seen through it
          local = glm::dvec3(local.x, -local.y, -local.z);
      } else {
        local = glm::dvec3(glm::rotate(glm::dmat4(1.0), -m.rotation, z) *
                           glm::dvec4(local, 0.0));
      }
      axis[k] = glm::normalize(local);
    }
    const auto turned = [&](int k, double t) {
      const glm::dquat by = glm::angleAxis(t, axis[k]);
      return e[k].insideB ? glm::normalize(seedRot[k] * by)
                          : glm::normalize(glm::conjugate(by) * seedRot[k]);
    };
    if (!std::isfinite(best) || std::abs(best) < 1e-12)
      continue;
    std::vector<double> qn = q;
    for (int k = 0; k < 2; k++) {
      const LoopMate& m = problem.mates[e[k].mate];
      const glm::dquat delta =
          glm::normalize(glm::conjugate(m.ballRotation) * turned(k, best));
      const glm::dvec3 w = LogSo3(glm::mat3_cast(delta));
      const size_t c = static_cast<size_t>(pack.columnOf[e[k].mate]);
      qn[c] = w.x;
      qn[c + 1] = w.y;
      qn[c + 2] = w.z;
    }
    if (!LeavesRange(bounds, problem.mates, q, qn))
      q = std::move(qn);
  }
}

// Solves ONE connected component. SolveLoops below partitions first, so this
// never sees unknowns that cannot influence its residuals. With `tilt` set it
// is the diagnosis's re-solve: two more columns, everything else identical.
LoopSolution SolveComponent(const LoopProblem& problem, Tilt* tilt = nullptr) {
  LoopSolution sol;
  if (problem.cut.empty())
    return sol; // loop-free: the caller keeps its closed-form path
  sol.ran = true;

  const Packing pack = PackDofs(problem.mates);
  const bool tilting = tilt != nullptr && tilt->mate >= 0;
  const int jointCols = pack.cols;
  const int cols = jointCols + (tilting ? 2 : 0);
  if (tilting)
    tilt->column = jointCols;
  // Relations whose DOFs are both unknowns here are rows; one that names a
  // DOF the mate lacks was refused at creation and is skipped, not guessed.
  struct RelationRow {
    int colA, colB;
    double ratio, phase;
    bool rotationB;
    std::vector<std::pair<double, double>> lift; // cam only (v88)
    // A relation over several mates (v171): (column, coefficient) per term,
    // the coefficients already divided by the largest.
    std::vector<std::pair<int, double>> terms;
    std::function<double(double)> value; // intermittent (v174)
    // table_2d (v301): terms are [x, y, driven], the row driven - T(x, y)
    std::function<double(double, double)> value2;
  };
  std::vector<RelationRow> relRows;
  for (const LoopRelation& r : problem.relations) {
    if (!r.terms.empty()) {
      RelationRow row{-1, -1, 0.0, 0.0, true, {}, {}};
      double scale = 0.0;
      for (const LoopRelation::Term& t : r.terms)
        scale = std::max(scale, std::abs(t.coefficient));
      bool all = scale > 0.0;
      for (const LoopRelation::Term& t : r.terms) {
        const int c =
            DofColumn(problem.mates[t.mate].type, t.dof, pack.columnOf[t.mate]);
        if (c < 0) {
          all = false;
          break;
        }
        row.terms.emplace_back(c, t.coefficient / scale);
        // Weighed as a rotation (by the characteristic length) only when
        // every member turns; a mixed row stays in its own units.
        row.rotationB = row.rotationB && t.dof == MateDof::Rotation;
      }
      if (!all)
        continue;
      row.phase = r.phase / scale;
      if (r.value2 && row.terms.size() == 3) {
        // In the driven DOF's own unit, weighed as a rotation when it turns.
        row.rotationB = r.terms[2].dof == MateDof::Rotation;
        row.value2 = r.value2;
      }
      relRows.push_back(std::move(row));
      continue;
    }
    const int ca =
        DofColumn(problem.mates[r.mateA].type, r.dofA, pack.columnOf[r.mateA]);
    const int cb =
        DofColumn(problem.mates[r.mateB].type, r.dofB, pack.columnOf[r.mateB]);
    if (ca < 0 || cb < 0)
      continue;
    relRows.push_back(
        {ca, cb, r.ratio, r.phase, r.dofB == MateDof::Rotation, r.lift});
    relRows.back().value = r.value;
  }
  // A pinned DOF is one more row: q[col] - value = 0. It is a row rather
  // than a removed column so an over-driven mechanism reports a residual
  // instead of silently refusing to move — the same treatment relations get.
  struct PinRow {
    int col;
    double value;
    bool rotation;
  };
  std::vector<PinRow> pinRows;
  for (const LoopPin& pin : problem.pinned) {
    if (pin.mate >= problem.mates.size())
      continue;
    const int col = DofColumn(problem.mates[pin.mate].type, pin.dof,
                              pack.columnOf[pin.mate]);
    if (col < 0)
      continue;
    pinRows.push_back({col, pin.value, pin.dof == MateDof::Rotation});
  }
  const int cutRows = static_cast<int>(problem.cut.size()) * 6;
  const int rows = cutRows + static_cast<int>(relRows.size()) +
                   static_cast<int>(pinRows.size());
  std::vector<double> q = SeedQ(problem.mates, pack);
  q.resize(static_cast<size_t>(cols), 0.0); // a tilt starts at zero

  // Mate limits (docs/assemblies/README.md#mate-limits): a box on the
  // scalar columns and a cone on a ball's three. Every step stays inside
  // them (BoundedStep); with none set nothing below costs a thing. A seed
  // already outside (a file that says so) is not moved here: if the loop
  // closes as it stands, the solve reports the value outside its range.
  const Bounds bounds = BoundsFor(problem.mates, pack, cols);

  const double charLen =
      CharacteristicLength(WalkTree(problem, AdjustsFrom(problem.mates)));

  std::unordered_map<uint64_t, glm::dmat4> world;
  const auto residualAt = [&](const std::vector<double>& qq, Eigen::VectorXd& r,
                              bool keepWorld) {
    std::vector<glm::dmat4> adjust(problem.mates.size());
    for (size_t i = 0; i < problem.mates.size(); i++)
      adjust[i] = AdjustAt(problem.mates[i], pack.columnOf[i], qq);
    if (tilting) {
      glm::dmat4& a = adjust[static_cast<size_t>(tilt->mate)];
      a = tilt->onB ? a * TiltAt(qq, tilt->column)
                    : TiltAt(qq, tilt->column) * a;
    }
    auto w = WalkTree(problem, adjust);
    r.resize(rows);
    for (size_t k = 0; k < problem.cut.size(); k++) {
      const size_t mi = problem.cut[k];
      double v[6];
      CutResidual(problem.mates[mi], adjust[mi], w, charLen, v);
      for (int i = 0; i < 6; i++)
        r[static_cast<int>(k) * 6 + i] = v[i];
    }
    // A relation row in the same units as the cut rows: a rotation residual
    // is scaled by the characteristic length, as the cut rows' rotational
    // part is, so radians and millimetres weigh alike in the least squares.
    for (size_t k = 0; k < relRows.size(); k++) {
      const RelationRow& rr = relRows[k];
      if (rr.value2) {
        const double v =
            qq[rr.terms[2].first] -
            rr.value2(qq[rr.terms[0].first], qq[rr.terms[1].first]);
        r[cutRows + static_cast<int>(k)] = rr.rotationB ? v * charLen : v;
        continue;
      }
      if (!rr.terms.empty()) {
        double v = -rr.phase;
        for (const auto& [col, c] : rr.terms)
          v += c * qq[col];
        r[cutRows + static_cast<int>(k)] = rr.rotationB ? v * charLen : v;
        continue;
      }
      // A cam reads its lift table where the others multiply by a ratio.
      // The residual is still "what B is, less what A says it should be",
      // and the numeric Jacobian differentiates the spline — which is why
      // the profile is interpolated smoothly rather than as a polyline.
      // A turning follower's table is in degrees, as RelationValue reads it.
      const double lift = rr.lift.empty() ? 0.0 : CamLift(rr.lift, qq[rr.colA]);
      const double want =
          rr.value ? rr.value(qq[rr.colA])
          : rr.lift.empty()
              ? rr.ratio * qq[rr.colA] + rr.phase
              : (rr.rotationB ? angles::ToRadians(lift) : lift) + rr.phase;
      const double v = qq[rr.colB] - want;
      r[cutRows + static_cast<int>(k)] = rr.rotationB ? v * charLen : v;
    }
    // The pinned rows, in the same units as the rest.
    const int pinBase = cutRows + static_cast<int>(relRows.size());
    for (size_t k = 0; k < pinRows.size(); k++) {
      const PinRow& pr = pinRows[k];
      const double v = qq[pr.col] - pr.value;
      r[pinBase + static_cast<int>(k)] = pr.rotation ? v * charLen : v;
    }
    if (keepWorld)
      world = std::move(w);
  };

  Eigen::VectorXd r;
  residualAt(q, r, true);
  // Where the seed stands: what a free spin is kept to (SettleSpins).
  const std::unordered_map<uint64_t, glm::dmat4> seedWorld = world;

  // Levenberg-Marquardt. LM rather than Gauss-Newton for the damping term,
  // which is also what will keep drag stable through a singular configuration
  // (a linkage at full extension) when that stage arrives.
  Eigen::MatrixXd jac(rows, std::max(cols, 1));
  const auto buildJacobian = [&](const std::vector<double>& qq,
                                 const Eigen::VectorXd& r0) {
    Eigen::VectorXd rh;
    for (int c = 0; c < cols; c++) {
      std::vector<double> qh = qq;
      const double h = 1e-7 * std::max(1.0, std::abs(qq[c]));
      qh[c] += h;
      residualAt(qh, rh, false);
      jac.col(c) = (rh - r0) / h;
    }
  };

  constexpr int kMaxIterations = 100;
  constexpr double kStepTol = 1e-12;
  constexpr double kConvergeMm = kCloseTolMm * 0.01;
  double lambda = 1e-3;
  for (int iter = 0; cols > 0 && iter < kMaxIterations; iter++) {
    sol.iterations = iter + 1;
    if (r.lpNorm<Eigen::Infinity>() < kConvergeMm)
      break;
    buildJacobian(q, r);
    const Eigen::MatrixXd jtj = jac.transpose() * jac;
    const Eigen::VectorXd jtr = jac.transpose() * r;
    // A DOF that changes NO residual is not being solved for, and must not
    // be moved. Marquardt's damping is RELATIVE — lambda * jtj(i,i) — so a
    // column of zeros gets a zero diagonal as well, and the solve hands that
    // unknown whatever satisfies 0 = 0.
    //
    // It is not a corner case: every bolt a fastener fits across an
    // interface is a mate, so a bolted joint between two parts that were
    // already mated closes a small loop, and everything hanging off that
    // component is then inside the loop problem. On the grill it was the
    // lid: its hinge is nowhere near the loop the handle's two bolts close,
    // and the lid came out standing 443 degrees open — with the loop closed
    // to a ten-thousandth of a millimetre and every mate "satisfied".
    // "No influence" is measured in the residual's own units: a column norm
    // is millimetres of loop error per unit of DOF (the rotation rows are
    // scaled by the characteristic length, so a radian and a millimetre
    // weigh alike). A DOF that cannot move the loop by the tolerance it has
    // to close to — 1e-3 mm — when moved a WHOLE unit is not solving
    // anything: a real linkage's columns are tens or hundreds of mm per
    // radian, and the grill's free hinges came back at 8e-7 to 3.4e-6,
    // which is what a finite difference through a metre-wide tree cancels
    // to rather than a derivative. A relative test cannot help here, since
    // on this assembly EVERY column was that noise.
    std::vector<bool> frozen(static_cast<size_t>(cols), false);
    int live = 0;
    for (int i = 0; i < cols; i++) {
      frozen[static_cast<size_t>(i)] =
          std::sqrt(std::max(0.0, jtj(i, i))) <= kCloseTolMm;
      live += frozen[static_cast<size_t>(i)] ? 0 : 1;
    }
    if (live == 0)
      break; // nothing here can move the residual; the poses stand
    bool stepped = false, tiny = false;
    // A bounded LM (BoundedStep): a value the step would take past its
    // limit is held at it and the others solved again. The Jacobian is the
    // one above either way.
    for (int backoff = 0; backoff < 16; backoff++) {
      Eigen::MatrixXd damped = jtj;
      Eigen::VectorXd rhs = -jtr;
      for (int i = 0; i < cols; i++) {
        if (frozen[static_cast<size_t>(i)]) {
          damped.row(i).setZero();
          damped.col(i).setZero();
          damped(i, i) = 1.0;
          rhs[i] = 0.0;
          continue;
        }
        damped(i, i) += lambda * std::max(1e-12, jtj(i, i));
      }
      const Eigen::VectorXd step =
          bounds.boxed ? BoundedStep(damped, rhs, q, bounds)
                       : Eigen::VectorXd(damped.ldlt().solve(rhs));
      if (!step.allFinite()) {
        lambda *= 10.0;
        continue;
      }
      std::vector<double> qn = q;
      for (int i = 0; i < cols; i++)
        qn[i] += step[i];
      // A box step lands ON a bound, never past it (above); a ball's cone
      // is not a box, and its tilt is brought back to the cone here.
      if (!bounds.cones.empty())
        ProjectCones(bounds, problem.mates, qn);
      Eigen::VectorXd rn;
      residualAt(qn, rn, false);
      if (rn.squaredNorm() < r.squaredNorm()) {
        q = std::move(qn);
        r = std::move(rn);
        lambda = std::max(1e-12, lambda * 0.3);
        stepped = true;
        tiny = step.lpNorm<Eigen::Infinity>() < kStepTol;
        break;
      }
      lambda *= 10.0;
    }
    if (!stepped || tiny)
      break; // at a minimum, or no downhill step exists
  }

  residualAt(q, r, true);

  // The same inputs give the same pose
  // (docs/assemblies/solver.md#the-same-inputs-give-the-same-pose). LM stops
  // where the loop closes to 1e-5 mm, and where inside that it stops depends
  // on where it started: the last pose. A closed loop is taken on to the
  // rounding floor by Newton steps on the Jacobian the rank below needs
  // anyway (each one a single walk), and the spins nothing holds are turned
  // back to the seed's, carried by a swing to the line they end on. A loop
  // already there takes no step and keeps its bits.
  bool haveJacobian = false;
  if (!tilting && cols > 0 && r.lpNorm<Eigen::Infinity>() < kCloseTolMm) {
    buildJacobian(q, r);
    haveJacobian = true;
    std::vector<int> live;
    for (int c = 0; c < cols; c++)
      if (jac.col(c).norm() > kCloseTolMm)
        live.push_back(c);
    if (!live.empty()) {
      Eigen::MatrixXd jl(rows, static_cast<int>(live.size()));
      for (size_t k = 0; k < live.size(); k++)
        jl.col(static_cast<int>(k)) = jac.col(live[k]);
      // A direction the loop leaves free is no part of the step: its
      // singular value is finite-difference noise, not a derivative.
      Eigen::CompleteOrthogonalDecomposition<Eigen::MatrixXd> cod;
      cod.setThreshold(1e-7);
      cod.compute(jl);
      for (int it = 0; it < 8; it++) {
        const double now = r.lpNorm<Eigen::Infinity>();
        if (now <= kSettledMm)
          break;
        const Eigen::VectorXd d = cod.solve(-r);
        if (!d.allFinite())
          break;
        std::vector<double> qn = q;
        for (size_t k = 0; k < live.size(); k++)
          qn[static_cast<size_t>(live[k])] += d[static_cast<int>(k)];
        if (bounds.any && LeavesRange(bounds, problem.mates, q, qn))
          break;
        Eigen::VectorXd rn;
        residualAt(qn, rn, false);
        if (!(rn.lpNorm<Eigen::Infinity>() < 0.5 * now))
          break; // at the floor: what is left is rounding
        q = std::move(qn);
        r = std::move(rn);
      }
    }
    residualAt(q, r, true);
    const std::vector<double> before = q;
    SettleSpins(problem, pack, bounds, seedWorld, world, q);
    if (q != before) {
      Eigen::VectorXd rs;
      residualAt(q, rs, false);
      // A spin is exact: the loop stays closed as it was. Anything else is
      // a segment this got wrong, and the pose stands as the solve left it.
      if (rs.lpNorm<Eigen::Infinity>() <=
          std::max(kSettledMm, 2.0 * r.lpNorm<Eigen::Infinity>()))
        residualAt(q, r, true);
      else
        q = before;
    }
  }

  sol.residualMm = r.lpNorm<Eigen::Infinity>();
  sol.converged = sol.residualMm < kCloseTolMm;
  sol.solved = ApplyQ(problem.mates, pack, q);
  sol.world = world;

  // Which cut mates could not close, by their own residual block — and by
  // how much, each its own: the component's worst belongs to one of them.
  std::vector<bool> conflicts(problem.cut.size(), false);
  for (size_t k = 0; k < problem.cut.size(); k++) {
    double worst = 0.0;
    for (int i = 0; i < 6; i++)
      worst = std::max(worst, std::abs(r[static_cast<int>(k) * 6 + i]));
    if (worst > kCloseTolMm) {
      conflicts[k] = true;
      sol.conflicting.push_back(problem.mates[problem.cut[k]].id);
      sol.conflictingMm.push_back(worst);
    }
  }

  // Rank at the solution. DOF = cols - rank(J), and the ROWS that find no
  // pivot are the redundant ones — Ondsel's SingularMatrixError rows and
  // SolveSpace's CalculateRank, here as a column-pivoted QR of J^T so the
  // permutation runs over the rows of J.
  //
  // Grubler would be cheaper and wrong: a planar four-bar scores 6*3-5*4 = -2
  // ("over-constrained") when its mobility is 1, because three of the six loop
  // equations are identically zero and only a rank can see that.
  std::vector<int> dependentRows(problem.cut.size(), 0);
  if (cols == 0) {
    // Every cut mate adds rows and no unknowns — the three-bolts-through-a-
    // flange case. Rank is 0, so every row is dependent.
    sol.dof = 0;
    for (size_t k = 0; k < problem.cut.size(); k++)
      dependentRows[k] = 6;
  } else {
    if (!haveJacobian)
      buildJacobian(q, r);
    // Which limits hold a loop that did not close: an unknown standing at
    // its bound whose descent direction points out of the range.
    if (bounds.any && !sol.converged && !tilting) {
      const Eigen::VectorXd g = jac.transpose() * r;
      sol.limits = BindingLimits(bounds, problem.mates, q, g);
    }
    const Eigen::ColPivHouseholderQR<Eigen::MatrixXd> qr(jac.transpose());
    const int rank = static_cast<int>(qr.rank());
    sol.dof = cols - rank;
    // Only a cut mate's own six rows count toward its redundancy. The
    // relation and pin rows below them can be dependent too (two relations
    // over the same pair of mates that disagree), and indexing by one of
    // them ran past the table: the heap corruption a car's suspension,
    // placed flexible under a base keeping two such relations, aborted on.
    const auto& perm = qr.colsPermutation().indices();
    for (int i = rank; i < static_cast<int>(perm.size()); i++)
      if (perm[i] < cutRows)
        dependentRows[static_cast<size_t>(perm[i]) / 6]++;
    if (tilting) {
      // The mobility of the mechanism the tilt made, with the tilt HELD:
      // only the joint columns count.
      //
      // Relative threshold, not Eigen's default near machine epsilon: a tilt
      // that restores a planar linkage restores it only to the closure
      // tolerance, so its structurally-zero rows come back as finite-
      // difference noise around 1e-5 of the real pivots, and the default
      // counts that noise as rank.
      tilt->jointDof = 0;
      if (jointCols > 0) {
        Eigen::ColPivHouseholderQR<Eigen::MatrixXd> jq(jac.leftCols(jointCols));
        jq.setThreshold(1e-4);
        tilt->jointDof = jointCols - static_cast<int>(jq.rank());
      }
      const size_t c = static_cast<size_t>(tilt->column);
      tilt->angle = std::hypot(q[c], q[c + 1]);
    }
  }

  // A mate is REDUNDANT only when ALL SIX of its rows are dependent: remove it
  // and nothing about the assembly changes. Some dependent rows is the normal
  // case and says nothing — a planar four-bar's closing joint has three
  // structurally-zero rows (no z, no tilt) while being the very thing that
  // makes it a linkage, and reporting that one as redundant would be exactly
  // backwards.
  for (size_t k = 0; k < problem.cut.size(); k++) {
    if (conflicts[k] || dependentRows[k] < 6)
      continue; // did not close => a conflict, never a redundancy
    const uint64_t id = problem.mates[problem.cut[k]].id;
    if (std::find(sol.redundant.begin(), sol.redundant.end(), id) ==
        sol.redundant.end())
      sol.redundant.push_back(id);
  }

  return sol;
}

// Connected components of the mate graph, each as a standalone problem, with
// a map back to the parent's mate indices.
struct Component {
  LoopProblem sub;
  std::vector<size_t> mateIndex; // sub index -> index in the parent
};

std::vector<Component> SplitIntoComponents(const LoopProblem& p) {
  // Union-find over occurrence ids; every mate joins its two sides. With
  // `splitAtAnchors` an anchor joins nothing: it stands still in the loop
  // pass, so what meets only there is independent. A mate is keyed by a side
  // that moves; one with both sides anchored by its own side, and anchors
  // unite only through such mates, so the two kinds of root never mix.
  std::unordered_set<uint64_t> anchored;
  if (p.splitAtAnchors)
    for (const auto& [occ, at] : p.anchor)
      anchored.insert(occ);
  const auto isAnchored = [&](uint64_t occ) {
    return anchored.count(occ) != 0;
  };
  const auto keyOf = [&](const LoopMate& m) {
    return isAnchored(m.aOcc) && !isAnchored(m.bOcc) ? m.bOcc : m.aOcc;
  };
  std::unordered_map<uint64_t, uint64_t> parent;
  const std::function<uint64_t(uint64_t)> find = [&](uint64_t x) -> uint64_t {
    auto it = parent.find(x);
    if (it == parent.end() || it->second == x)
      return x;
    const uint64_t root = find(it->second);
    parent[x] = root; // path compression
    return root;
  };
  const auto unite = [&](uint64_t a, uint64_t b) {
    parent.emplace(a, a);
    parent.emplace(b, b);
    const uint64_t ra = find(a), rb = find(b);
    if (ra != rb)
      parent[ra] = rb;
  };
  for (const LoopMate& m : p.mates)
    if (isAnchored(m.aOcc) == isAnchored(m.bOcc))
      unite(m.aOcc, m.bOcc);
  // A relation joins its mates' components too. Two fixed occurrences no
  // mate joins are two anchors, so a cam turning in one and its follower's
  // loop grounded on the other were two problems: the relation was a row in
  // neither, and the follower's loop solve moved the slide the relation had
  // just set back towards where the loop last closed (the woodcutter's
  // panels, each fixed: generators/woodcutter/README.md).
  for (const LoopRelation& r : p.relations) {
    if (!r.terms.empty()) {
      for (const LoopRelation::Term& t : r.terms)
        if (t.mate < p.mates.size())
          unite(keyOf(p.mates[r.terms.front().mate]), keyOf(p.mates[t.mate]));
      continue;
    }
    if (r.mateA < p.mates.size() && r.mateB < p.mates.size())
      unite(keyOf(p.mates[r.mateA]), keyOf(p.mates[r.mateB]));
  }

  std::unordered_map<uint64_t, size_t> slot; // component root -> index
  std::vector<Component> out;
  const auto slotFor = [&](uint64_t occ) -> size_t {
    const uint64_t root = find(occ);
    const auto it = slot.find(root);
    if (it != slot.end())
      return it->second;
    slot[root] = out.size();
    out.emplace_back();
    return out.size() - 1;
  };

  std::vector<size_t> subIndexOf(p.mates.size(), 0);
  for (size_t i = 0; i < p.mates.size(); i++) {
    Component& c = out[slotFor(keyOf(p.mates[i]))];
    subIndexOf[i] = c.sub.mates.size();
    c.sub.mates.push_back(p.mates[i]);
    c.mateIndex.push_back(i);
  }
  // Split at anchors, each component carries the anchors it reaches from.
  std::vector<std::unordered_set<uint64_t>> anchorsOf;
  const auto needAnchor = [&](size_t slot, uint64_t occ) {
    if (!isAnchored(occ))
      return;
    if (anchorsOf.size() < out.size())
      anchorsOf.resize(out.size());
    anchorsOf[slot].insert(occ);
  };
  for (const LoopTreeEdge& e : p.tree) {
    if (isAnchored(e.to))
      continue; // inside an anchored cluster: it stands as an anchor
    const size_t slot = slotFor(keyOf(p.mates[e.mate]));
    needAnchor(slot, e.from);
    out[slot].sub.tree.push_back(
        {subIndexOf[e.mate], e.from, e.to, e.reversed});
  }
  for (size_t i : p.cut) {
    const size_t slot = slotFor(keyOf(p.mates[i]));
    needAnchor(slot, p.mates[i].aOcc);
    needAnchor(slot, p.mates[i].bOcc);
    out[slot].sub.cut.push_back(subIndexOf[i]);
  }
  if (p.splitAtAnchors) {
    anchorsOf.resize(out.size());
    for (size_t k = 0; k < out.size(); k++)
      for (const auto& [occ, at] : p.anchor)
        if (anchorsOf[k].count(occ) != 0)
          out[k].sub.anchor.emplace_back(occ, at);
  } else {
    for (const auto& [occ, at] : p.anchor)
      out[slotFor(occ)].sub.anchor.emplace_back(occ, at);
  }
  for (const LoopPin& pin : p.pinned) {
    if (pin.mate >= p.mates.size())
      continue;
    Component& c = out[slotFor(keyOf(p.mates[pin.mate]))];
    c.sub.pinned.push_back({subIndexOf[pin.mate], pin.dof, pin.value});
  }
  // Every relation's mates are in one component now (above); the checks
  // stay so a relation naming a mate out of range is skipped, not a row.
  for (const LoopRelation& r : p.relations) {
    if (!r.terms.empty()) {
      const size_t s0 = slotFor(keyOf(p.mates[r.terms.front().mate]));
      bool one = true;
      for (const LoopRelation::Term& t : r.terms)
        one = one && slotFor(keyOf(p.mates[t.mate])) == s0;
      if (!one)
        continue;
      LoopRelation sub = r;
      for (LoopRelation::Term& t : sub.terms)
        t.mate = subIndexOf[t.mate];
      out[s0].sub.relations.push_back(std::move(sub));
      continue;
    }
    const size_t sa = slotFor(keyOf(p.mates[r.mateA]));
    const size_t sb = slotFor(keyOf(p.mates[r.mateB]));
    if (sa != sb)
      continue;
    LoopRelation sub = r;
    sub.mateA = subIndexOf[r.mateA];
    sub.mateB = subIndexOf[r.mateB];
    out[sa].sub.relations.push_back(sub);
  }
  return out;
}

bool CarriesAxis(MateType type) {
  return type == MateType::Revolute || type == MateType::Cylindrical ||
         type == MateType::Slider;
}

// The diagnosis proper, for a component whose plain solve left `conflicting`.
LoopDiagnosis Diagnose(const LoopProblem& problem,
                       const std::vector<uint64_t>& conflicting) {
  LoopDiagnosis d;
  d.conflicting = conflicting;
  if (conflicting.empty())
    return d; // it closes: nothing to explain
  for (size_t i = 0; i < problem.mates.size(); i++) {
    if (!CarriesAxis(problem.mates[i].type))
      continue;
    for (const bool onB : {false, true}) {
      Tilt tilt;
      tilt.mate = static_cast<int>(i);
      tilt.onB = onB;
      const LoopSolution s = SolveComponent(problem, &tilt);
      LoopTiltTrial t;
      t.mate = problem.mates[i].id;
      t.connector = onB ? 'b' : 'a';
      t.tiltRad = tilt.angle;
      t.residualMm = s.residualMm;
      t.dof = tilt.jointDof;
      t.closes = s.residualMm < kCloseTolMm;
      d.trials.push_back(t);
    }
  }
  // Closing is not enough to accuse a mate. A loop with a tilt allowed at
  // one joint has as many unknowns as it has equations, so a tilt at almost
  // ANY joint downstream of the fault closes it — at one isolated pose, as a
  // rigid spatial linkage. Only a tilt that undoes the fault gives back the
  // mechanism's mobility (a planar four-bar's one DOF), so the suspects are
  // the closing trials of the HIGHEST mobility, and a tie is reported as a
  // tie.
  int best = -1;
  for (const LoopTiltTrial& t : d.trials)
    if (t.closes)
      best = std::max(best, t.dof);
  for (const LoopTiltTrial& t : d.trials) {
    if (!t.closes || t.dof != best)
      continue;
    auto same =
        std::find_if(d.suspects.begin(), d.suspects.end(),
                     [&](const LoopTiltTrial& s) { return s.mate == t.mate; });
    if (same == d.suspects.end())
      d.suspects.push_back(t);
    else
      same->connector = 0; // both sides do: which one is wrong is unknown
  }
  return d;
}

} // namespace

LoopDiagnosis DiagnoseLoop(const LoopProblem& problem) {
  return Diagnose(problem, SolveComponent(problem).conflicting);
}

LoopSolution SolveLoops(const LoopProblem& problem) {
  LoopSolution sol;
  if (problem.cut.empty())
    return sol;

  // Partition first. Without it, one small loop in a large assembly still
  // builds a Jacobian with a column per mate in the WHOLE document, and each
  // column costs a full tree walk — quadratic in the size of the model for a
  // loop that involves four parts. Independent loops also stay independent:
  // ten of them are ten small solves, not one system ten times as wide.
  sol.solved = problem.mates;
  for (const Component& c : SplitIntoComponents(problem)) {
    if (c.sub.cut.empty())
      continue; // a mate TREE: the caller's closed-form placement stands
    const auto t0 = std::chrono::steady_clock::now();
    const LoopSolution part = SolveComponent(c.sub);
    if (!part.unavailable.empty())
      return part;
    sol.ran = true;
    sol.iterations = std::max(sol.iterations, part.iterations);
    sol.dof += part.dof;
    sol.residualMm = std::max(sol.residualMm, part.residualMm);
    sol.converged = sol.ran && (sol.conflicting.empty() && part.converged &&
                                (sol.residualMm < kCloseTolMm));
    for (uint64_t id : part.redundant)
      sol.redundant.push_back(id);
    for (uint64_t id : part.conflicting)
      sol.conflicting.push_back(id);
    for (double mm : part.conflictingMm)
      sol.conflictingMm.push_back(mm);
    for (const LoopLimit& l : part.limits)
      sol.limits.push_back(l);
    if (problem.diagnose && !part.conflicting.empty())
      sol.diagnoses.push_back(Diagnose(c.sub, part.conflicting));
    for (size_t i = 0; i < part.solved.size(); i++)
      sol.solved[c.mateIndex[i]] = part.solved[i];
    for (const auto& [id, m] : part.world)
      sol.world[id] = m;
    LoopComponentStat st;
    st.ms = std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - t0)
                .count();
    st.occurrences = static_cast<int>(part.world.size());
    st.anchors = static_cast<int>(c.sub.anchor.size());
    st.mates = static_cast<int>(c.sub.mates.size());
    st.cols = PackDofs(c.sub.mates).cols;
    st.cuts = static_cast<int>(c.sub.cut.size());
    st.rows = st.cuts * 6 + static_cast<int>(c.sub.relations.size()) +
              static_cast<int>(c.sub.pinned.size());
    st.iterations = part.iterations;
    st.residualMm = part.residualMm;
    for (size_t k = 0; k < c.sub.cut.size() && k < 3; k++)
      st.cutMates.push_back(c.sub.mates[c.sub.cut[k]].id);
    sol.stats.push_back(std::move(st));
  }
  sol.converged = sol.conflicting.empty() && sol.residualMm < kCloseTolMm;
  return sol;
}

#else

LoopSolution SolveLoops(const LoopProblem& problem) {
  LoopSolution sol;
  if (problem.cut.empty())
    return sol;
  sol.ran = true;
  sol.unavailable =
      "this build has no Eigen, so mate loops are reported, not solved";
  return sol;
}

LoopDiagnosis DiagnoseLoop(const LoopProblem&) { return {}; }

#endif

} // namespace assembly
