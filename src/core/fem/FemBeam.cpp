// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/fem/FemBeam.h"
#include "core/fem/FemSolver.h"

#include "core/Document.h"
#include "core/features/CopeFeature.h"
#include "core/features/CurveFeature.h"
#include "core/features/PipeFeature.h"
#include "core/tube/CutList.h"

#ifdef HAVE_FEM_SOLVER
#include <Eigen/Dense>
#include <Eigen/Sparse>
#include <Eigen/SparseCholesky>
#endif

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <map>
#include <numbers>
#include <set>
#include <sstream>
#include <tuple>

namespace fem::beam {
namespace {

std::string Mm(double v) {
  std::ostringstream s;
  s.precision(1);
  s << std::fixed << v;
  return s.str();
}

std::string At(const glm::dvec3& p) {
  return "(" + Mm(p.x) + ", " + Mm(p.y) + ", " + Mm(p.z) + ")";
}

// A unit direction in words: its largest component positive, each to three
// places, a rounding's -0 and 1e-17 read as 0.
std::string Dir(glm::dvec3 d) {
  d = glm::normalize(d);
  int big = 0;
  for (int k = 1; k < 3; k++)
    if (std::abs(d[k]) > std::abs(d[big]))
      big = k;
  if (d[big] < 0.0)
    d = -d;
  std::string out = "(";
  for (int k = 0; k < 3; k++) {
    double v = std::round(d[k] * 1000.0) / 1000.0;
    if (v == 0.0)
      v = 0.0;
    std::ostringstream s;
    s << v;
    out += (k ? ", " : "") + s.str();
  }
  return out + ")";
}

// The closest point of `line` over arc length [s0, s1] to `p`.
struct Foot {
  double d = std::numeric_limits<double>::infinity();
  double s = 0.0;
  glm::dvec3 q{0.0};
};
Foot FootOn(const std::vector<glm::dvec3>& line, double s0, double s1,
            const glm::dvec3& p) {
  Foot best;
  double run = 0.0;
  for (size_t i = 0; i + 1 < line.size(); i++) {
    const glm::dvec3 ab = line[i + 1] - line[i];
    const double len = glm::length(ab);
    const double lo = std::max(run, s0), hi = std::min(run + len, s1);
    if (hi >= lo && len > 0.0) {
      const double t = std::clamp(glm::dot(p - line[i], ab) / (len * len),
                                  (lo - run) / len, (hi - run) / len);
      const glm::dvec3 q = line[i] + ab * t;
      const double d = glm::length(p - q);
      if (d < best.d)
        best = {d, run + t * len, q};
    }
    run += len;
  }
  return best;
}

} // namespace

Section Section::Tube(double od, double wall, double poisson) {
  Section s;
  s.od = od;
  s.wall = wall;
  const double ro = 0.5 * od;
  const double ri = wall <= 0.0 || wall >= ro ? 0.0 : std::max(0.0, ro - wall);
  constexpr double pi = std::numbers::pi;
  s.area = pi * (ro * ro - ri * ri);
  s.inertia = pi / 4.0 * (ro * ro * ro * ro - ri * ri * ri * ri);
  s.polar = 2.0 * s.inertia;
  const double m = ri / ro, m2 = m * m, nu = poisson;
  const double a = (1.0 + m2) * (1.0 + m2);
  s.shearFactor =
      6.0 * (1.0 + nu) * a / ((7.0 + 6.0 * nu) * a + (20.0 + 12.0 * nu) * m2);
  return s;
}

double SectionVonMises(const Section& s, const std::array<double, 6>& f,
                       double* atDeg) {
  // At angle phi round the outer surface, y = c cos phi, z = c sin phi:
  //   sigma = N/A + (My z - Mz y) / I
  //   tau   = T c / J - (2 Vy / A) sin phi + (2 Vz / A) cos phi
  // (tangential, counter-clockwise about x; the transverse shear's thin-wall
  // flow, 2V/A at the neutral axis and zero at the extreme fibre). The
  // largest von Mises over a degree's steps: a trigonometric polynomial of
  // degree two, so the step costs under 2e-4 of it.
  const double c = 0.5 * s.od;
  const double N = f[0], Vy = f[1], Vz = f[2], T = f[3], My = f[4], Mz = f[5];
  double best = 0.0, bestAt = 0.0;
  for (int k = 0; k < 360; k++) {
    const double phi = k * std::numbers::pi / 180.0;
    const double cp = std::cos(phi), sp = std::sin(phi);
    const double sigma = N / s.area + (My * c * sp - Mz * c * cp) / s.inertia;
    const double tau =
        T * c / s.polar - 2.0 * Vy / s.area * sp + 2.0 * Vz / s.area * cp;
    const double vm = std::sqrt(sigma * sigma + 3.0 * tau * tau);
    if (vm > best) {
      best = vm;
      bestAt = k;
    }
  }
  if (atDeg)
    *atDeg = bestAt;
  return best;
}

EndForces EndForcesOf(const Section& s, const std::array<double, 6>& sec) {
  EndForces ef;
  ef.section = sec;
  ef.axialSigned = sec[0];
  ef.axial = std::abs(sec[0]);
  ef.shear = std::hypot(sec[1], sec[2]);
  ef.torque = std::abs(sec[3]);
  ef.moment = std::hypot(sec[4], sec[5]);
  const double cfib = 0.5 * s.od;
  ef.axialStress = ef.axial / s.area;
  ef.bendingStress = ef.moment * cfib / s.inertia;
  ef.torsionStress = ef.torque * cfib / s.polar;
  ef.shearStress = 2.0 * ef.shear / s.area;
  const double sigma = ef.axialStress + ef.bendingStress;
  ef.fibre =
      std::sqrt(sigma * sigma + 3.0 * ef.torsionStress * ef.torsionStress);
  ef.combined = SectionVonMises(s, sec);
  return ef;
}

std::optional<double> EulerLoadN(const ModelMember& m) {
  if (m.bent || !(m.bucklingLengthMm > 0.0))
    return std::nullopt;
  constexpr double pi = std::numbers::pi;
  return pi * pi * m.material.youngMPa * m.section.inertia /
         (m.bucklingLengthMm * m.bucklingLengthMm);
}

double ElementEnergyMJ(const Section& s, const Material& m, double L,
                       const std::array<double, 6>& a,
                       const std::array<double, 6>& b) {
  if (!(L > 0.0))
    return 0.0;
  const double E = m.youngMPa, G = m.ShearMPa();
  // dMy/ds = Vz and dMz/ds = -Vy (dM/ds = -t x F), so each moment is the
  // quadratic with those end slopes. Three Gauss points integrate its
  // square exactly.
  const double bend[2] = {0.5 * L * (a[2] - b[2]), -0.5 * L * (a[1] - b[1])};
  const double at = 0.5 * std::sqrt(0.6);
  double u = 0.0;
  for (const auto& [x, w] :
       {std::pair{0.5 - at, 5.0 / 18.0}, std::pair{0.5, 8.0 / 18.0},
        std::pair{0.5 + at, 5.0 / 18.0}}) {
    const auto lin = [&](int k) { return a[k] + (b[k] - a[k]) * x; };
    const double n = lin(0), vy = lin(1), vz = lin(2), t = lin(3);
    const double my = lin(4) + bend[0] * x * (1.0 - x);
    const double mz = lin(5) + bend[1] * x * (1.0 - x);
    u += w * (n * n / (2.0 * E * s.area) +
              (vy * vy + vz * vz) / (2.0 * s.shearFactor * G * s.area) +
              t * t / (2.0 * G * s.polar) +
              (my * my + mz * mz) / (2.0 * E * s.inertia));
  }
  return u * L;
}

MemberRatios RatiosOf(const ModelMember& m, const MemberPeak& p,
                      const CaseLimits& limits) {
  MemberRatios r;
  const double allowable =
      limits.allowableMPa > 0.0 ? limits.allowableMPa : m.material.yieldMPa;
  if (allowable > 0.0)
    r.stress = p.combined / allowable;
  if (const std::optional<double> euler = EulerLoadN(m))
    r.buckling = std::max(0.0, -p.axialMin) * limits.bucklingSafety / *euler;
  return r;
}

int FrameModel::FindMember(const std::string& name) const {
  for (size_t k = 0; k < members.size(); k++)
    if (members[k].body == name)
      return static_cast<int>(k);
  for (size_t k = 0; k < members.size(); k++)
    if (members[k].name == name)
      return static_cast<int>(k);
  return -1;
}

double FrameModel::MassKg() const {
  double kg = 0.0;
  for (const Element& e : elements) {
    const ModelMember& m = members[e.member];
    const double len = glm::length(nodes[e.b].p - nodes[e.a].p);
    kg += m.section.area * len * m.material.densityKgM3 * 1e-9;
  }
  return kg;
}

bool BuildFrameModel(const std::vector<MemberInput>& members,
                     const std::vector<Anchor>& anchors, FrameModel& out,
                     std::string* error) {
  out = FrameModel{};
  const auto fail = [&](std::string why) {
    if (error)
      *error = std::move(why);
    return false;
  };
  if (members.empty())
    return fail("the part has no tube members: a member is a Pipe swept "
                "along a bent path (docs/tube/README.md)");
  std::vector<tube::FrameMember> frames;
  frames.reserve(members.size());
  for (const MemberInput& m : members) {
    frames.push_back(m.frame);
    if (frames.back().path.size() < 2)
      frames.back().path = frames.back().centreline;
  }
  const tube::FrameJoints graph = tube::FindJoints(frames);
  out.unattached = graph.unattached;

  for (size_t k = 0; k < members.size(); k++) {
    ModelMember mm;
    mm.name = members[k].frame.name;
    mm.body = members[k].body;
    mm.solid = members[k].solid;
    mm.material = members[k].material;
    mm.section = Section::Tube(members[k].frame.outerDiameter, members[k].wall,
                               mm.material.poisson);
    mm.path = frames[k].path;
    mm.pathLength = graph.length[k];
    mm.span = graph.span[k];
    if (mm.section.area <= 0.0)
      return fail(mm.name + " has no section: its outer diameter is " +
                  Mm(members[k].frame.outerDiameter) + " mm");
    out.members.push_back(std::move(mm));
  }

  // --- the stations every member is cut at ---------------------------
  struct Station {
    double s = 0.0;
    bool hard = false; // a joint, an anchor or a span end
  };
  std::vector<std::vector<Station>> stations(members.size());
  const auto clampToSpan = [&](size_t k, double s) {
    return std::clamp(s, out.members[k].span[0], out.members[k].span[1]);
  };
  for (size_t k = 0; k < members.size(); k++) {
    const ModelMember& m = out.members[k];
    stations[k].push_back({m.span[0], true});
    stations[k].push_back({m.span[1], true});
    // The bend's chords: the path is sampled so the sag of each stays
    // under a hundredth of the OD (MembersOfPart), and every sample in the
    // span is a node.
    double run = 0.0;
    for (size_t i = 0; i < m.path.size(); i++) {
      if (i > 0)
        run += glm::length(m.path[i] - m.path[i - 1]);
      if (run > m.span[0] && run < m.span[1])
        stations[k].push_back({run, false});
    }
  }
  for (const tube::FrameJoint& j : graph.joints) {
    stations[j.a].push_back({clampToSpan(j.a, j.sa), true});
    stations[j.b].push_back({clampToSpan(j.b, j.sb), true});
  }
  // What holds each member against buckling: its joints and its two ends
  // (a load's or a support's node braces nothing by itself).
  for (size_t k = 0; k < members.size(); k++) {
    ModelMember& m = out.members[k];
    std::vector<double> braced;
    for (const Station& x : stations[k])
      if (x.hard)
        braced.push_back(x.s);
    std::sort(braced.begin(), braced.end());
    for (size_t i = 1; i < braced.size(); i++)
      m.bucklingLengthMm =
          std::max(m.bucklingLengthMm, braced[i] - braced[i - 1]);
    const glm::dvec3 a = tube::PointAlong(m.path, m.span[0]);
    const glm::dvec3 b = tube::PointAlong(m.path, m.span[1]);
    // Straight within a hundredth of the OD, as the joints' paths are read.
    double run = 0.0;
    for (size_t i = 0; i < m.path.size() && glm::length(b - a) > 0.0; i++) {
      if (i > 0)
        run += glm::length(m.path[i] - m.path[i - 1]);
      if (run > m.span[0] && run < m.span[1] &&
          glm::length(glm::cross(m.path[i] - a, glm::normalize(b - a))) >
              0.01 * m.section.od)
        m.bent = true;
    }
  }
  // Each point anchor: its foot on the nearest member's span.
  struct Resolved {
    int member = -1;
    double s = 0.0, d = 0.0;
  };
  std::vector<Resolved> resolved(anchors.size());
  for (size_t i = 0; i < anchors.size(); i++) {
    const Anchor& a = anchors[i];
    if (a.IsJoint())
      continue;
    Foot best;
    int who = -1;
    for (size_t k = 0; k < members.size(); k++) {
      if (a.onBody != 0 && members[k].createdBy != a.onBody)
        continue;
      const ModelMember& m = out.members[k];
      const Foot f = FootOn(m.path, m.span[0], m.span[1], a.point);
      if (f.d < best.d) {
        best = f;
        who = static_cast<int>(k);
      }
    }
    if (who < 0 && a.onBody != 0)
      return fail("the point " + At(a.point) +
                  " is on a face of the body feature " +
                  std::to_string(a.onBody) +
                  " made, and no member of the frame is that body: a beam "
                  "study models its tubes only");
    if (who < 0)
      return fail("no member to anchor " + At(a.point) + " on");
    const double od = out.members[who].section.od;
    if (best.d > od && !a.link)
      return fail("the point " + At(a.point) + " is " + Mm(best.d) +
                  " mm from the nearest member's path (" +
                  out.members[who].body + ", " + Mm(od) +
                  " mm OD): farther than one OD from every path. Move it "
                  "onto a member, or say link: true to tie it to that "
                  "nearest point by a rigid offset (a tab)");
    resolved[i] = {who, best.s, best.d};
    stations[who].push_back({best.s, true});
  }

  // --- nodes and elements --------------------------------------------
  // Stations closer than a hundredth of the OD are one node: a joint on a
  // chord's end is not two nodes a micron apart.
  std::vector<std::vector<std::pair<double, int>>> nodesOn(members.size());
  for (size_t k = 0; k < members.size(); k++) {
    ModelMember& m = out.members[k];
    std::vector<Station>& st = stations[k];
    std::sort(st.begin(), st.end(),
              [](const Station& x, const Station& y) { return x.s < y.s; });
    const double tol = std::max(0.01 * m.section.od, 1e-6);
    std::vector<Station> merged;
    for (const Station& x : st) {
      if (!merged.empty() && x.s - merged.back().s < tol) {
        // A hard station wins its place over a chord's.
        if (x.hard && !merged.back().hard)
          merged.back() = x;
        merged.back().hard = merged.back().hard || x.hard;
        continue;
      }
      merged.push_back(x);
    }
    for (const Station& x : merged) {
      const int id = static_cast<int>(out.nodes.size());
      out.nodes.push_back(
          {tube::PointAlong(m.path, x.s), static_cast<int>(k), x.s});
      nodesOn[k].push_back({x.s, id});
    }
    for (size_t i = 0; i + 1 < nodesOn[k].size(); i++) {
      m.elements.push_back(static_cast<int>(out.elements.size()));
      out.elements.push_back({nodesOn[k][i].second, nodesOn[k][i + 1].second,
                              static_cast<int>(k), nodesOn[k][i].first,
                              nodesOn[k][i + 1].first});
    }
  }
  const auto nodeAt = [&](size_t k, double s) {
    const auto& on = nodesOn[k];
    int best = on.front().second;
    double bd = std::numeric_limits<double>::infinity();
    for (const auto& [at, id] : on)
      if (std::abs(at - s) < bd) {
        bd = std::abs(at - s);
        best = id;
      }
    return best;
  };

  // --- joints: merged where the paths meet, linked where they miss ----
  std::vector<int> parent(out.nodes.size());
  for (size_t i = 0; i < parent.size(); i++)
    parent[i] = static_cast<int>(i);
  const auto find = [&](int i) {
    while (parent[i] != i)
      i = parent[i] = parent[parent[i]];
    return i;
  };
  for (const tube::FrameJoint& j : graph.joints) {
    ModelJoint mj;
    mj.joint = j;
    mj.nodeA = nodeAt(j.a, clampToSpan(j.a, j.sa));
    mj.nodeB = nodeAt(j.b, clampToSpan(j.b, j.sb));
    const double smaller =
        std::min(out.members[j.a].section.od, out.members[j.b].section.od);
    if (j.eccentricity <= 0.01 * smaller) {
      const int ra = find(mj.nodeA), rb = find(mj.nodeB);
      if (ra != rb)
        parent[ra] = rb; // the neighbour's point is the node's
    } else {
      mj.linked = true;
      out.links.push_back({mj.nodeB, mj.nodeA});
    }
    out.joints.push_back(mj);
  }
  // Anchors: a node on the path, or one at the point linked to it.
  out.anchorNodes.assign(anchors.size(), -1);
  out.anchorOffsets.assign(anchors.size(), 0.0);
  for (size_t i = 0; i < anchors.size(); i++) {
    const Anchor& a = anchors[i];
    if (a.IsJoint()) {
      const int ka = out.FindMember(a.joint[0]);
      const int kb = out.FindMember(a.joint[1]);
      if (ka < 0 || kb < 0)
        return fail("joint: no member named '" +
                    (ka < 0 ? a.joint[0] : a.joint[1]) +
                    "' in the frame (a member is named by its body or its "
                    "Pipe)");
      for (const ModelJoint& mj : out.joints) {
        const auto [x, y] = std::pair{static_cast<int>(mj.joint.a),
                                      static_cast<int>(mj.joint.b)};
        if ((x == ka && y == kb) || (x == kb && y == ka)) {
          out.anchorNodes[i] = mj.nodeB;
          break;
        }
      }
      if (out.anchorNodes[i] < 0)
        return fail("joint: " + a.joint[0] + " and " + a.joint[1] +
                    " do not meet in the frame's joint graph");
      continue;
    }
    const Resolved& r = resolved[i];
    const int on = nodeAt(r.member, r.s);
    out.anchorOffsets[i] = r.d;
    if (a.link && r.d > 0.01 * out.members[r.member].section.od) {
      const int id = static_cast<int>(out.nodes.size());
      out.nodes.push_back({a.point, -1, 0.0});
      parent.push_back(id);
      out.links.push_back({on, id});
      out.anchorNodes[i] = id;
    } else {
      out.anchorNodes[i] = on;
    }
  }

  // --- compact the merged nodes ---------------------------------------
  std::vector<int> remap(out.nodes.size(), -1);
  std::vector<Node> kept;
  for (size_t i = 0; i < out.nodes.size(); i++) {
    const int r = find(static_cast<int>(i));
    if (remap[r] < 0) {
      remap[r] = static_cast<int>(kept.size());
      kept.push_back(out.nodes[r]);
    }
    remap[i] = remap[r];
  }
  out.nodes = std::move(kept);
  std::vector<Element> elements;
  std::vector<int> elementRemap(out.elements.size(), -1);
  for (size_t i = 0; i < out.elements.size(); i++) {
    Element e = out.elements[i];
    e.a = remap[e.a];
    e.b = remap[e.b];
    if (e.a == e.b)
      continue;
    elementRemap[i] = static_cast<int>(elements.size());
    elements.push_back(e);
  }
  out.elements = std::move(elements);
  for (ModelMember& m : out.members) {
    std::vector<int> es;
    for (const int e : m.elements)
      if (elementRemap[e] >= 0)
        es.push_back(elementRemap[e]);
    m.elements = std::move(es);
  }
  for (Link& l : out.links) {
    l.master = remap[l.master];
    l.slave = remap[l.slave];
  }
  for (ModelJoint& j : out.joints) {
    j.nodeA = remap[j.nodeA];
    j.nodeB = remap[j.nodeB];
  }
  for (int& n : out.anchorNodes)
    n = remap[n];
  return true;
}

PartMembers MembersOfPart(const Document& doc) {
  PartMembers out;
  const std::vector<tube::MemberBody> bodies = tube::MemberBodies(doc);
  std::set<const Body*> isMember;
  // Every length of tube, and how many each Pipe made: one is named by its
  // Pipe (what a Cope names), several (a mirror, a pattern) by their bodies.
  struct One {
    const tube::MemberBody* of = nullptr;
    const tube::TubeLength* tube = nullptr;
    std::string body;
  };
  std::vector<One> all;
  std::map<uint64_t, int> perPipe;
  for (const tube::MemberBody& mb : bodies) {
    isMember.insert(mb.body);
    if (out.refused.empty())
      out.refused = mb.problem;
    for (size_t i = 0; i < mb.lengths.size(); i++) {
      all.push_back({&mb, &mb.lengths[i],
                     i == 0 ? mb.body->name
                            : mb.body->name + " #" + std::to_string(i + 1)});
      perPipe[mb.pipe->GetId()]++;
    }
  }
  const auto passed = [](const One& m, uint64_t id) {
    const std::vector<uint64_t>& by = m.tube->through;
    return std::find(by.begin(), by.end(), id) != by.end();
  };
  for (const One& one : all) {
    const tube::MemberBody& mb = *one.of;
    MemberInput in;
    in.body = one.body;
    in.solid = mb.body->name;
    in.createdBy = mb.body->createdBy;
    in.pipe = mb.pipe->GetId();
    in.pipeName = mb.pipe->GetName();
    in.frame.name = perPipe[in.pipe] > 1 ? one.body : in.pipeName;
    in.frame.outerDiameter = mb.pipe->outerDiameter;
    in.wall = mb.pipe->wallThickness;
    in.odExpr = mb.pipe->outerDiameter.expr;
    in.wallExpr = mb.pipe->wallThickness.expr;
    in.stock = mb.body->material;
    // The path sampled so a chord's sag stays under a hundredth of the OD:
    // a bend is a chain of straight elements no coarser than that.
    for (const auto& [p, at] : tube::SampleCurve(
             one.tube->path, std::max(0.01 * in.frame.outerDiameter, 1e-3)))
      in.frame.path.push_back(p);
    in.frame.centreline = in.frame.path;
    for (const bentpath::Bend& b : one.tube->bends) {
      in.frame.bends.push_back(
          {b.angleDeg, b.radius, b.straightBefore, b.rollDeg});
      in.frame.corners.push_back(b.corner);
    }
    out.members.push_back(std::move(in));
  }
  // The joints each member's Copes cut, by the neighbours' member names. A
  // copy has its original's, against whichever copy of the neighbour is at
  // its own ends.
  for (size_t k = 0; k < all.size(); k++) {
    tube::FrameMember& frame = out.members[k].frame;
    for (size_t c = 0; c < doc.FeatureCount(); c++) {
      const auto* cope = dynamic_cast<const CopeFeature*>(doc.GetFeature(c));
      if (cope == nullptr || cope->IsSuppressed() ||
          !passed(all[k], cope->memberId))
        continue;
      for (const auto& [ids, into] :
           {std::pair{&cope->against, &frame.copedTo},
            std::pair{&cope->mitre, &frame.mitredTo}}) {
        for (const uint64_t id : *ids) {
          std::vector<size_t> named;
          for (size_t n = 0; n < all.size(); n++)
            if (n != k && passed(all[n], id))
              named.push_back(n);
          for (const size_t n : tube::AtItsEnds(frame, named, [&](size_t n) {
                 return &out.members[n].frame;
               }))
            into->push_back(out.members[n].frame.name);
        }
      }
    }
  }
  for (const Body& b : doc.GetBodies()) {
    if (b.reference || isMember.count(&b))
      continue;
    if (out.refused.empty())
      out.refused = tube::TubeWithoutAPath(doc, b);
    out.notModelled.push_back(
        {b.name, "not a tube member (no Pipe on a bent path made it): "
                 "left out of the beam model, so whatever it stiffens is "
                 "not counted and the answer is a lower bound on "
                 "stiffness"});
  }
  return out;
}

// --- the solve -------------------------------------------------------

std::vector<glm::dvec3> SpreadForces(const std::vector<glm::dvec3>& points,
                                     const glm::dvec3& at,
                                     const glm::dvec3& force,
                                     const glm::dvec3& moment,
                                     std::string* error) {
  const size_t n = points.size();
  if (n == 0) {
    if (error)
      *error = "a spread load needs a point to carry it";
    return {};
  }
  Eigen::MatrixXd A =
      Eigen::MatrixXd::Zero(6, 3 * static_cast<Eigen::Index>(n));
  double reach = 0.0;
  for (size_t i = 0; i < n; i++) {
    const glm::dvec3 r = points[i] - at;
    reach = std::max(reach, glm::length(r));
    const Eigen::Index c = 3 * static_cast<Eigen::Index>(i);
    A.block<3, 3>(0, c).setIdentity();
    // (r x f): the cross-product matrix of r.
    A(3, c + 1) = -r.z;
    A(3, c + 2) = r.y;
    A(4, c + 0) = r.z;
    A(4, c + 2) = -r.x;
    A(5, c + 0) = -r.y;
    A(5, c + 1) = r.x;
  }
  Eigen::VectorXd b(6);
  b << force.x, force.y, force.z, moment.x, moment.y, moment.z;
  const Eigen::VectorXd x = A.completeOrthogonalDecomposition().solve(b);
  // A moment the points cannot carry is left over: refused, not dropped.
  const Eigen::VectorXd left = A * x - b;
  const double scale =
      glm::length(force) + glm::length(moment) / std::max(reach, 1.0);
  if (left.tail<3>().norm() >
          1e-9 * std::max(scale, 1.0) * std::max(reach, 1.0) ||
      left.head<3>().norm() > 1e-9 * std::max(scale, 1.0)) {
    if (error) {
      char buf[160];
      std::snprintf(buf, sizeof(buf),
                    "its points cannot carry its moment by forces alone "
                    "(%.4g N*mm of it is left: %s)",
                    left.tail<3>().norm(),
                    n == 1 ? "one point carries no moment"
                           : "the points lie on a line the moment turns "
                             "about");
      *error = buf;
    }
    return {};
  }
  std::vector<glm::dvec3> out(n);
  for (size_t i = 0; i < n; i++)
    out[i] = {x(3 * i), x(3 * i + 1), x(3 * i + 2)};
  return out;
}

std::vector<glm::dvec3> CoupleForces(const std::vector<glm::dvec3>& points,
                                     const glm::dvec3& origin,
                                     const glm::dvec3& axisIn, double torqueNmm,
                                     const std::optional<glm::dvec3>& direction,
                                     std::string* error) {
  std::vector<glm::dvec3> out;
  const double al = glm::length(axisIn);
  if (al <= 0.0) {
    if (error)
      *error = "a couple needs an axis with a direction";
    return out;
  }
  const glm::dvec3 axis = axisIn / al;
  std::vector<glm::dvec3> dirs;
  std::vector<double> levers;
  double sum = 0.0;
  for (const glm::dvec3& p : points) {
    const glm::dvec3 r = p - origin;
    if (direction) {
      const glm::dvec3 d = glm::normalize(*direction);
      const double lever = glm::dot(axis, glm::cross(r, d));
      dirs.push_back(lever >= 0.0 ? d : -d);
      levers.push_back(std::abs(lever));
    } else {
      const glm::dvec3 rp = r - axis * glm::dot(r, axis);
      const double lever = glm::length(rp);
      dirs.push_back(lever > 0.0 ? glm::cross(axis, rp / lever)
                                 : glm::dvec3(0.0));
      levers.push_back(lever);
    }
    sum += levers.back();
  }
  if (sum <= 1e-9) {
    if (error)
      *error = "a couple's points have no lever about its axis: every one "
               "lies on it";
    return out;
  }
  const double f = torqueNmm / sum;
  for (const glm::dvec3& d : dirs)
    out.push_back(d * f);
  return out;
}

double RotationAbout(const CaseResult& r, const FrameModel& model,
                     const std::vector<int>& nodes, const glm::dvec3& origin,
                     const glm::dvec3& axisIn) {
  const glm::dvec3 axis = glm::normalize(axisIn);
  double num = 0.0, den = 0.0;
  for (const int n : nodes) {
    const glm::dvec3 t = glm::cross(axis, model.nodes[n].p - origin);
    const glm::dvec3 u(r.u[n][0], r.u[n][1], r.u[n][2]);
    num += glm::dot(u, t);
    den += glm::dot(t, t);
  }
  return den > 0.0 ? num / den : 0.0;
}

std::vector<MemberPeak> MemberPeaks(const FrameModel& model,
                                    const CaseResult& r) {
  std::vector<MemberPeak> out(model.members.size());
  std::vector<bool> seen(model.members.size(), false);
  for (size_t e = 0; e < model.elements.size() && e < r.ends.size(); e++) {
    const Element& el = model.elements[e];
    MemberPeak& p = out[el.member];
    const ModelMember& mm = model.members[el.member];
    p.strainEnergyMJ +=
        ElementEnergyMJ(mm.section, mm.material,
                        glm::length(model.nodes[el.b].p - model.nodes[el.a].p),
                        r.ends[e][0].section, r.ends[e][1].section);
    for (int end = 0; end < 2; end++) {
      const EndForces& f = r.ends[e][end];
      p.axial = std::max(p.axial, f.axial);
      p.axialMax =
          seen[el.member] ? std::max(p.axialMax, f.axialSigned) : f.axialSigned;
      p.axialMin =
          seen[el.member] ? std::min(p.axialMin, f.axialSigned) : f.axialSigned;
      seen[el.member] = true;
      p.shear = std::max(p.shear, f.shear);
      p.torque = std::max(p.torque, f.torque);
      p.moment = std::max(p.moment, f.moment);
      p.axialStress = std::max(p.axialStress, f.axialStress);
      p.bendingStress = std::max(p.bendingStress, f.bendingStress);
      if (f.fibre > p.fibre) {
        p.fibre = f.fibre;
        p.fibreAtMm = end == 0 ? el.sa : el.sb;
      }
      if (f.combined > p.combined) {
        p.combined = f.combined;
        p.combinedAtMm = end == 0 ? el.sa : el.sb;
      }
    }
  }
  for (size_t k = 0; k < out.size(); k++) {
    const double y = model.members[k].material.yieldMPa;
    out[k].factorOfSafety =
        y > 0.0 && out[k].combined > 0.0 ? y / out[k].combined : 0.0;
  }
  return out;
}

namespace {

// The rigid groups: every node's root (the node whose six DOF it follows)
// and its offset from it. A support's node is its group's root, so a held
// DOF is a held DOF of the reduced system.
struct Groups {
  std::vector<int> root;
  std::vector<glm::dvec3> offset; // x_node - x_root
  std::vector<int> dofOf;         // per root: its first reduced DOF, else -1
  int dofs = 0;
};

bool GroupsOf(const FrameModel& model, const std::vector<Support>& supports,
              Groups& g, std::string* error) {
  const size_t n = model.nodes.size();
  std::vector<std::vector<int>> adj(n);
  for (const Link& l : model.links) {
    adj[l.master].push_back(l.slave);
    adj[l.slave].push_back(l.master);
  }
  std::vector<bool> supported(n, false);
  for (const Support& s : supports)
    supported[s.node] = true;
  g.root.assign(n, -1);
  g.offset.assign(n, glm::dvec3(0.0));
  // Visit supported nodes first, so a group with one is rooted there.
  std::vector<int> order;
  for (size_t i = 0; i < n; i++)
    if (supported[i])
      order.push_back(static_cast<int>(i));
  for (size_t i = 0; i < n; i++)
    if (!supported[i])
      order.push_back(static_cast<int>(i));
  for (const int start : order) {
    if (g.root[start] >= 0)
      continue;
    std::vector<int> stack = {start};
    g.root[start] = start;
    while (!stack.empty()) {
      const int i = stack.back();
      stack.pop_back();
      for (const int j : adj[i]) {
        if (g.root[j] >= 0)
          continue; // a rigid link between two nodes already rigid: redundant
        g.root[j] = start;
        stack.push_back(j);
      }
    }
  }
  for (size_t i = 0; i < n; i++) {
    g.offset[i] = model.nodes[i].p - model.nodes[g.root[i]].p;
    if (supported[i] && g.root[i] != static_cast<int>(i)) {
      if (error)
        *error = "two supports at " + At(model.nodes[i].p) + " and " +
                 At(model.nodes[g.root[i]].p) +
                 " are in one rigid group (tied by rigid links): hold the "
                 "group at one of them";
      return false;
    }
  }
  g.dofOf.assign(n, -1);
  for (size_t i = 0; i < n; i++)
    if (g.root[i] == static_cast<int>(i)) {
      g.dofOf[i] = g.dofs;
      g.dofs += 6;
    }
  return true;
}

// Node `i`'s six DOF from its root's: u_i = S u_root, S = [I, -[d]x; 0, I].
std::array<std::array<double, 6>, 6> Follow(const glm::dvec3& d) {
  std::array<std::array<double, 6>, 6> s{};
  for (int k = 0; k < 6; k++)
    s[k][k] = 1.0;
  // theta x d = -d x theta: rows of -[d]x
  s[0][4] = d.z;
  s[0][5] = -d.y;
  s[1][3] = -d.z;
  s[1][5] = d.x;
  s[2][3] = d.y;
  s[2][4] = -d.x;
  return s;
}

// The element's local axes: x along it, y and z any pair square to it (a
// circular section has no preferred one).
glm::dmat3 LocalAxes(const glm::dvec3& a, const glm::dvec3& b) {
  const glm::dvec3 ex = glm::normalize(b - a);
  const glm::dvec3 ref =
      std::abs(ex.z) < 0.9 ? glm::dvec3(0, 0, 1) : glm::dvec3(0, 1, 0);
  const glm::dvec3 ey = glm::normalize(glm::cross(ref, ex));
  const glm::dvec3 ez = glm::cross(ex, ey);
  return glm::dmat3(ex, ey, ez); // columns
}

using Mat12 = std::array<std::array<double, 12>, 12>;

// The two-node Timoshenko beam's stiffness in its local axes: exact at the
// nodes for a prismatic member under end loads (the shear flexibility
// enters through phi = 12 E I / (k G A L^2)).
Mat12 LocalStiffness(const Section& s, const Material& m, double L) {
  Mat12 k{};
  const double E = m.youngMPa, G = m.ShearMPa();
  const double EA = E * s.area / L, GJ = G * s.polar / L;
  k[0][0] = k[6][6] = EA;
  k[0][6] = k[6][0] = -EA;
  k[3][3] = k[9][9] = GJ;
  k[3][9] = k[9][3] = -GJ;
  const double EI = E * s.inertia;
  const double phi = 12.0 * EI / (s.shearFactor * G * s.area * L * L);
  const double a = 12.0 * EI / (L * L * L * (1.0 + phi));
  const double b = 6.0 * EI / (L * L * (1.0 + phi));
  const double c = (4.0 + phi) * EI / (L * (1.0 + phi));
  const double d = (2.0 - phi) * EI / (L * (1.0 + phi));
  // v (1, 7) with theta_z (5, 11): sign +; w (2, 8) with theta_y (4, 10): -
  constexpr std::array<std::tuple<int, int, double>, 2> planes = {
      std::tuple{1, 5, 1.0}, std::tuple{2, 4, -1.0}};
  for (const auto& [v, th, sg] : planes) {
    const int vi = v, ti = th, vj = v + 6, tj = th + 6;
    k[vi][vi] = k[vj][vj] = a;
    k[vi][vj] = k[vj][vi] = -a;
    k[vi][ti] = k[ti][vi] = sg * b;
    k[vi][tj] = k[tj][vi] = sg * b;
    k[vj][ti] = k[ti][vj] = -sg * b;
    k[vj][tj] = k[tj][vj] = -sg * b;
    k[ti][ti] = k[tj][tj] = c;
    k[ti][tj] = k[tj][ti] = d;
  }
  return k;
}

// The element's consistent load for a uniform line load `q` (N/mm, world):
// q L / 2 at each end, and the fixed-end moments L^2/12 (e x q) and its
// negative (which hold for a Timoshenko beam too: by symmetry the shear
// does not move them).
std::array<double, 12> LineLoad(const glm::dvec3& a, const glm::dvec3& b,
                                const glm::dvec3& q) {
  const double L = glm::length(b - a);
  const glm::dvec3 e = (b - a) / L;
  const glm::dvec3 f = q * (0.5 * L);
  const glm::dvec3 m = glm::cross(e, q) * (L * L / 12.0);
  return {f.x, f.y, f.z, m.x, m.y, m.z, f.x, f.y, f.z, -m.x, -m.y, -m.z};
}

// What the assembly keeps of each element: its axes, its local stiffness
// and its length (0: a degenerate element, skipped).
struct Prepared {
  glm::dmat3 R;
  Mat12 kl;
  double L = 0.0;
};

void DofsOf(const Groups& g, int node, std::array<int, 6>& idx,
            std::array<std::array<double, 6>, 6>& S) {
  const int r = g.root[node];
  for (int k = 0; k < 6; k++)
    idx[k] = g.dofOf[r] + k;
  S = Follow(g.offset[node]);
}

// Every element's global stiffness carried to its nodes' roots' DOF.
void Assemble(const FrameModel& model, const Groups& g,
              std::vector<Prepared>& prep, Eigen::SparseMatrix<double>& Kall) {
  prep.assign(model.elements.size(), Prepared{});
  Kall.resize(g.dofs, g.dofs);
  std::vector<Eigen::Triplet<double>> all;
  for (size_t e = 0; e < model.elements.size(); e++) {
    const Element& el = model.elements[e];
    const ModelMember& m = model.members[el.member];
    const glm::dvec3 a = model.nodes[el.a].p, b = model.nodes[el.b].p;
    Prepared& p = prep[e];
    p.L = glm::length(b - a);
    if (p.L <= 1e-9)
      continue;
    p.R = LocalAxes(a, b);
    p.kl = LocalStiffness(m.section, m.material, p.L);
    // Global element stiffness kg = T^T kl T, T = blockdiag(R^T x4).
    Eigen::Matrix<double, 12, 12> kl, T = Eigen::Matrix<double, 12, 12>::Zero();
    for (int i = 0; i < 12; i++)
      for (int j = 0; j < 12; j++)
        kl(i, j) = p.kl[i][j];
    for (int blk = 0; blk < 4; blk++)
      for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
          T(3 * blk + i, 3 * blk + j) = p.R[i][j]; // row i = axis i
    const Eigen::Matrix<double, 12, 12> kg = T.transpose() * kl * T;
    // Carried through each node's follow matrix to its root's DOF.
    Eigen::Matrix<double, 12, 12> S = Eigen::Matrix<double, 12, 12>::Zero();
    std::array<int, 12> idx{};
    for (int side = 0; side < 2; side++) {
      std::array<int, 6> ix{};
      std::array<std::array<double, 6>, 6> Sn{};
      DofsOf(g, side == 0 ? el.a : el.b, ix, Sn);
      for (int i = 0; i < 6; i++) {
        idx[6 * side + i] = ix[i];
        for (int j = 0; j < 6; j++)
          S(6 * side + i, 6 * side + j) = Sn[i][j];
      }
    }
    const Eigen::Matrix<double, 12, 12> kr = S.transpose() * kg * S;
    for (int i = 0; i < 12; i++)
      for (int j = 0; j < 12; j++)
        if (kr(i, j) != 0.0)
          all.emplace_back(idx[i], idx[j], kr(i, j));
  }
  Kall.setFromTriplets(all.begin(), all.end());
}

// The reduced load vector of case `c` (its nodal loads and gravity's
// consistent line loads), and each element's fixed-end forces.
bool LoadVector(const FrameModel& model, const Groups& g,
                const std::vector<Prepared>& prep, const CaseLoads& c,
                Eigen::VectorXd& Fall,
                std::vector<std::array<double, 12>>& fixedEnd,
                std::string* error) {
  Fall = Eigen::VectorXd::Zero(g.dofs);
  fixedEnd.assign(model.elements.size(), std::array<double, 12>{});
  const auto addAt = [&](int node, const std::array<double, 6>& f) {
    std::array<int, 6> ix{};
    std::array<std::array<double, 6>, 6> S{};
    DofsOf(g, node, ix, S);
    for (int j = 0; j < 6; j++)
      for (int i = 0; i < 6; i++)
        Fall(ix[j]) += S[i][j] * f[i]; // S^T f
  };
  for (const auto& [node, f] : c.nodal)
    addAt(node, f);
  const bool gravity = glm::dot(c.gravity, c.gravity) > 0.0;
  for (size_t e = 0; e < model.elements.size(); e++) {
    if (!gravity || prep[e].L <= 1e-9)
      continue;
    const Element& el = model.elements[e];
    const ModelMember& m = model.members[el.member];
    if (m.material.densityKgM3 <= 0.0) {
      if (error)
        *error = m.body + "'s material (" + m.material.name +
                 ") has no density, and the case has gravity";
      return false;
    }
    // kg/m^3 * mm^2 * m/s^2 -> N/mm: rho A g 1e-9.
    const glm::dvec3 q =
        c.gravity * (m.material.densityKgM3 * m.section.area * 1e-9);
    fixedEnd[e] = LineLoad(model.nodes[el.a].p, model.nodes[el.b].p, q);
    std::array<double, 6> fa{}, fb{};
    for (int i = 0; i < 6; i++) {
      fa[i] = fixedEnd[e][i];
      fb[i] = fixedEnd[e][6 + i];
    }
    addAt(el.a, fa);
    addAt(el.b, fb);
  }
  return true;
}

} // namespace

std::string FreeRigidMotion(const FrameModel& model,
                            const std::vector<Support>& supports) {
#ifdef HAVE_FEM_SOLVER
  // Per connected piece of the frame (elements and links join nodes): the
  // rows its supports hold against its six rigid motions, u = v + w x x.
  const size_t n = model.nodes.size();
  std::vector<int> comp(n, -1);
  std::vector<std::vector<int>> adj(n);
  for (const Element& e : model.elements) {
    adj[e.a].push_back(e.b);
    adj[e.b].push_back(e.a);
  }
  for (const Link& l : model.links) {
    adj[l.master].push_back(l.slave);
    adj[l.slave].push_back(l.master);
  }
  int pieces = 0;
  for (size_t i = 0; i < n; i++) {
    if (comp[i] >= 0)
      continue;
    std::vector<int> stack = {static_cast<int>(i)};
    comp[i] = pieces;
    while (!stack.empty()) {
      const int x = stack.back();
      stack.pop_back();
      for (const int y : adj[x])
        if (comp[y] < 0) {
          comp[y] = pieces;
          stack.push_back(y);
        }
    }
    pieces++;
  }
  for (int c = 0; c < pieces; c++) {
    Eigen::Matrix<double, 6, 6> gram = Eigen::Matrix<double, 6, 6>::Zero();
    glm::dvec3 any(0.0);
    bool seen = false;
    for (size_t i = 0; i < n; i++)
      if (comp[i] == c && !seen) {
        any = model.nodes[i].p;
        seen = true;
      }
    // About the supports' centroid, the rotation scaled by their reach
    // (w = w' / reach): a held rotation and a held translation then weigh
    // alike. About an arbitrary node a metre away, two fixed supports'
    // rotations weighed a millionth of their translations and read as free.
    glm::dvec3 centre(0.0);
    int held = 0;
    for (const Support& s : supports)
      if (comp[s.node] == c) {
        centre += model.nodes[s.node].p;
        held++;
      }
    if (held > 0)
      any = centre / double(held);
    double reach = 1.0;
    for (const Support& s : supports)
      if (comp[s.node] == c)
        reach = std::max(reach, glm::length(model.nodes[s.node].p - any));
    for (const Support& s : supports) {
      if (comp[s.node] != c)
        continue;
      const glm::dvec3 x = (model.nodes[s.node].p - any) / reach;
      for (int k = 0; k < 6; k++) {
        if (!s.hold[k])
          continue;
        Eigen::Matrix<double, 6, 1> row = Eigen::Matrix<double, 6, 1>::Zero();
        glm::dvec3 d(0.0);
        d[k % 3] = 1.0;
        if (k < 3) {
          const glm::dvec3 xd = glm::cross(x, d);
          row << d.x, d.y, d.z, xd.x, xd.y, xd.z;
        } else {
          row << 0, 0, 0, d.x, d.y, d.z;
        }
        gram += row * row.transpose();
      }
    }
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6>> es(gram);
    const double top = std::max(es.eigenvalues()(5), 1.0);
    if (es.eigenvalues()(0) > 1e-9 * top)
      continue;
    const Eigen::Matrix<double, 6, 1> v = es.eigenvectors().col(0);
    const glm::dvec3 slide(v(0), v(1), v(2)),
        w = glm::dvec3(v(3), v(4), v(5)) / reach;
    std::string where;
    if (pieces > 1) {
      for (size_t k = 0; k < model.members.size(); k++)
        for (const int e : model.members[k].elements)
          if (comp[model.elements[e].a] == c && where.empty())
            where = " (the piece of the frame with " + model.members[k].body +
                    " in it)";
    }
    if (glm::length(w) > 1e-6 * std::max(1.0, glm::length(slide))) {
      const glm::dvec3 dir = glm::normalize(w);
      // u = v + w x x is parallel to w on the axis: x = (w x v) / |w|^2.
      const glm::dvec3 p = any + glm::cross(w, slide) / glm::dot(w, w);
      return "the frame" + where + " is free to turn about an axis along " +
             Dir(dir) + " through " + At(p) +
             ": its supports do not hold that rotation. Hold it at a point "
             "off that axis, or hold the rotation (fixed)";
    }
    return "the frame" + where + " is free to slide along " + Dir(slide) +
           ": no support holds that direction. Hold it";
  }
  return {};
#else
  (void)model;
  (void)supports;
  return {};
#endif
}

bool Solve(const FrameModel& model, const std::vector<Support>& supports,
           const std::vector<CaseLoads>& cases, Solution& out,
           std::string* error) {
  out = Solution{};
  const auto fail = [&](std::string why) {
    if (error)
      *error = std::move(why);
    return false;
  };
#ifndef HAVE_FEM_SOLVER
  (void)model;
  (void)supports;
  (void)cases;
  return fail("this build has no FEM solver (Eigen was not found)");
#else
  if (model.elements.empty())
    return fail("the frame has no elements to solve");
  if (supports.empty())
    return fail("a beam study needs a support: fixed, pinned or held at a "
                "point on the frame");
  for (const ModelMember& m : model.members)
    if (m.material.youngMPa <= 0.0 || m.material.poisson <= 0.0 ||
        m.material.poisson >= 0.5)
      return fail(m.body + "'s material (" + m.material.name +
                  ") has no stiffness data: set a material with a modulus "
                  "and a Poisson's ratio");
  if (const std::string free = FreeRigidMotion(model, supports); !free.empty())
    return fail(free);
  Groups g;
  if (!GroupsOf(model, supports, g, error))
    return false;

  // Held reduced DOF.
  std::vector<bool> held(g.dofs, false);
  for (const Support& s : supports)
    for (int k = 0; k < 6; k++)
      if (s.hold[k])
        held[g.dofOf[s.node] + k] = true;
  std::vector<int> freeIndex(g.dofs, -1);
  int nfree = 0;
  for (int i = 0; i < g.dofs; i++)
    if (!held[i])
      freeIndex[i] = nfree++;
  out.dof = nfree;

  // Assembly: each element's global 12x12 carried to its nodes' roots.
  std::vector<Prepared> prep;
  Eigen::SparseMatrix<double> Kall;
  Assemble(model, g, prep, Kall);
  const auto dofsOf = [&](int node, std::array<int, 6>& idx,
                          std::array<std::array<double, 6>, 6>& S) {
    DofsOf(g, node, idx, S);
  };
  // The free-free block.
  Eigen::SparseMatrix<double> K(nfree, nfree);
  {
    std::vector<Eigen::Triplet<double>> t;
    for (int c = 0; c < Kall.outerSize(); ++c)
      for (Eigen::SparseMatrix<double>::InnerIterator it(Kall, c); it; ++it) {
        const int i = freeIndex[it.row()], j = freeIndex[it.col()];
        if (i >= 0 && j >= 0)
          t.emplace_back(i, j, it.value());
      }
    K.setFromTriplets(t.begin(), t.end());
  }
  Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> ldlt;
  ldlt.compute(K);
  if (ldlt.info() != Eigen::Success)
    return fail("the frame's stiffness could not be factored: it is a "
                "mechanism (a member free to turn on its own axis, a joint "
                "that does not hold)");

  for (const CaseLoads& c : cases) {
    // The reduced load vector: nodal loads and gravity's line loads.
    Eigen::VectorXd Fall;
    std::vector<std::array<double, 12>> fixedEnd;
    if (!LoadVector(model, g, prep, c, Fall, fixedEnd, error))
      return false;
    Eigen::VectorXd F(nfree);
    for (int i = 0; i < g.dofs; i++)
      if (freeIndex[i] >= 0)
        F(freeIndex[i]) = Fall(i);
    const Eigen::VectorXd x = ldlt.solve(F);
    if (ldlt.info() != Eigen::Success || !x.allFinite())
      return fail("the frame's solve did not finish: it is a mechanism");
    const double fn = F.norm();
    CaseResult r;
    r.name = c.name;
    r.residual = fn > 0.0 ? (K * x - F).norm() / fn : 0.0;
    if (r.residual > 1e-6) {
      std::ostringstream s;
      s << "the frame's solve left a residual of " << r.residual
        << " of the load (accepted: 1e-6): its stiffness is near singular, "
           "a mechanism the supports do not see";
      return fail(s.str());
    }
    Eigen::VectorXd uall = Eigen::VectorXd::Zero(g.dofs);
    for (int i = 0; i < g.dofs; i++)
      if (freeIndex[i] >= 0)
        uall(i) = x(freeIndex[i]);
    // Every node's six DOF.
    r.u.resize(model.nodes.size());
    for (size_t i = 0; i < model.nodes.size(); i++) {
      std::array<int, 6> ix{};
      std::array<std::array<double, 6>, 6> S{};
      dofsOf(static_cast<int>(i), ix, S);
      for (int k = 0; k < 6; k++) {
        double v = 0.0;
        for (int j = 0; j < 6; j++)
          v += S[k][j] * uall(ix[j]);
        r.u[i][k] = v;
      }
    }
    // Reactions: K u - F on the held DOF, at the support's node.
    const Eigen::VectorXd Ru = Kall * uall - Fall;
    for (const Support& s : supports) {
      std::array<double, 6> rr{};
      for (int k = 0; k < 6; k++)
        rr[k] = s.hold[k] ? Ru(g.dofOf[s.node] + k) : 0.0;
      bool merged = false;
      for (auto& [id, sum] : r.reactions)
        if (id == s.id) {
          for (int k = 0; k < 6; k++)
            sum[k] += rr[k];
          merged = true;
        }
      if (!merged)
        r.reactions.push_back({s.id, rr});
    }
    // Section forces per element end: kl T u - T f_fixed, and stresses.
    r.ends.resize(model.elements.size());
    for (size_t e = 0; e < model.elements.size(); e++) {
      const Prepared& p = prep[e];
      if (p.L <= 1e-9)
        continue;
      const Element& el = model.elements[e];
      const ModelMember& m = model.members[el.member];
      std::array<double, 12> ul{}, fl{};
      for (int side = 0; side < 2; side++) {
        const auto& ug = r.u[side == 0 ? el.a : el.b];
        for (int blk = 0; blk < 2; blk++)
          for (int i = 0; i < 3; i++) {
            double v = 0.0, w = 0.0;
            for (int j = 0; j < 3; j++) {
              v += p.R[i][j] * ug[3 * blk + j];
              w += p.R[i][j] * fixedEnd[e][6 * side + 3 * blk + j];
            }
            ul[6 * side + 3 * blk + i] = v;
            fl[6 * side + 3 * blk + i] = w;
          }
      }
      for (int side = 0; side < 2; side++) {
        double f[6];
        for (int i = 0; i < 6; i++) {
          double v = -fl[6 * side + i];
          for (int j = 0; j < 12; j++)
            v += p.kl[6 * side + i][j] * ul[j];
          f[i] = v;
        }
        // The section's own: the internal forces on the cut whose outward
        // normal is +x (minus the force on the element at its start).
        std::array<double, 6> sec{};
        for (int i = 0; i < 6; i++)
          sec[i] = side == 0 ? -f[i] : f[i];
        r.ends[e][side] = EndForcesOf(m.section, sec);
      }
    }
    out.cases.push_back(std::move(r));
  }
  return true;
#endif
}

glm::dmat3 ElementAxes(const FrameModel& model, int e) {
  const Element& el = model.elements[e];
  return LocalAxes(model.nodes[el.a].p, model.nodes[el.b].p);
}

bool CompleteGiven(const FrameModel& model,
                   const std::vector<Support>& supports,
                   const std::vector<CaseLoads>& cases,
                   const std::vector<GivenCase>& given,
                   const std::string& solverName, Solution& out,
                   std::string* error) {
  out = Solution{};
  out.solver = solverName;
  const auto fail = [&](std::string why) {
    if (error)
      *error = std::move(why);
    return false;
  };
#ifndef HAVE_FEM_SOLVER
  (void)model;
  (void)supports;
  (void)cases;
  (void)given;
  return fail("this build has no FEM solver (Eigen was not found)");
#else
  if (given.size() != cases.size())
    return fail("the answer has " + std::to_string(given.size()) +
                " cases, and the study " + std::to_string(cases.size()));
  Groups g;
  if (!GroupsOf(model, supports, g, error))
    return false;
  std::vector<Prepared> prep;
  Eigen::SparseMatrix<double> Kall;
  Assemble(model, g, prep, Kall);
  // The unknowns: every root's rotation that no support holds. Its
  // translations are given.
  std::vector<bool> held(g.dofs, false);
  for (const Support& s : supports)
    for (int k = 3; k < 6; k++)
      if (s.hold[k])
        held[g.dofOf[s.node] + k] = true;
  std::vector<int> freeIndex(g.dofs, -1);
  int nfree = 0;
  for (size_t i = 0; i < model.nodes.size(); i++)
    if (g.root[i] == static_cast<int>(i))
      for (int k = 3; k < 6; k++)
        if (!held[g.dofOf[i] + k])
          freeIndex[g.dofOf[i] + k] = nfree++;
  out.dof = g.dofs;
  Eigen::SparseMatrix<double> K(nfree, nfree);
  {
    std::vector<Eigen::Triplet<double>> t;
    for (int c = 0; c < Kall.outerSize(); ++c)
      for (Eigen::SparseMatrix<double>::InnerIterator it(Kall, c); it; ++it) {
        const int i = freeIndex[it.row()], j = freeIndex[it.col()];
        if (i >= 0 && j >= 0)
          t.emplace_back(i, j, it.value());
      }
    K.setFromTriplets(t.begin(), t.end());
  }
  Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> ldlt;
  if (nfree > 0) {
    ldlt.compute(K);
    if (ldlt.info() != Eigen::Success)
      return fail("the rotations of the frame's nodes could not be solved "
                  "from the translations given: a member is free to turn "
                  "on its own axis");
  }
  for (size_t ci = 0; ci < cases.size(); ci++) {
    const CaseLoads& c = cases[ci];
    const GivenCase& gc = given[ci];
    if (gc.translation.size() != model.nodes.size() ||
        gc.sections.size() != model.elements.size())
      return fail("the answer does not cover every node and element");
    Eigen::VectorXd Fall;
    std::vector<std::array<double, 12>> fixedEnd;
    if (!LoadVector(model, g, prep, c, Fall, fixedEnd, error))
      return false;
    // The given translations on every root; the rotations solved.
    Eigen::VectorXd uall = Eigen::VectorXd::Zero(g.dofs);
    for (size_t i = 0; i < model.nodes.size(); i++)
      if (g.root[i] == static_cast<int>(i))
        for (int k = 0; k < 3; k++)
          uall(g.dofOf[i] + k) = gc.translation[i][k];
    CaseResult r;
    r.name = c.name;
    if (nfree > 0) {
      const Eigen::VectorXd rest = Fall - Kall * uall;
      Eigen::VectorXd F(nfree);
      for (int i = 0; i < g.dofs; i++)
        if (freeIndex[i] >= 0)
          F(freeIndex[i]) = rest(i);
      const Eigen::VectorXd x = ldlt.solve(F);
      if (ldlt.info() != Eigen::Success || !x.allFinite())
        return fail("the rotations of the frame's nodes did not solve");
      const double fn = F.norm();
      r.residual = fn > 0.0 ? (K * x - F).norm() / fn : 0.0;
      for (int i = 0; i < g.dofs; i++)
        if (freeIndex[i] >= 0)
          uall(i) = x(freeIndex[i]);
    }
    r.u.resize(model.nodes.size());
    for (size_t i = 0; i < model.nodes.size(); i++) {
      std::array<int, 6> ix{};
      std::array<std::array<double, 6>, 6> S{};
      DofsOf(g, static_cast<int>(i), ix, S);
      for (int k = 0; k < 6; k++) {
        double v = 0.0;
        for (int j = 0; j < 6; j++)
          v += S[k][j] * uall(ix[j]);
        r.u[i][k] = v;
      }
      // A node's own translation is the program's, not its root's carried.
      for (int k = 0; k < 3; k++)
        r.u[i][k] = gc.translation[i][k];
    }
    // The ends, and what each element pushes on its nodes: at its start the
    // section's forces, at its end their negative (world axes).
    r.ends.resize(model.elements.size());
    std::vector<glm::dvec3> onForce(model.nodes.size(), glm::dvec3(0.0)),
        onMoment(model.nodes.size(), glm::dvec3(0.0));
    for (size_t e = 0; e < model.elements.size(); e++) {
      const Element& el = model.elements[e];
      const ModelMember& m = model.members[el.member];
      const glm::dmat3 R = ElementAxes(model, static_cast<int>(e));
      for (int side = 0; side < 2; side++) {
        const std::array<double, 6>& sec = gc.sections[e][side];
        r.ends[e][side] = EndForcesOf(m.section, sec);
        const glm::dvec3 f = R * glm::dvec3(sec[0], sec[1], sec[2]);
        const glm::dvec3 mo = R * glm::dvec3(sec[3], sec[4], sec[5]);
        const int n = side == 0 ? el.a : el.b;
        const double sg = side == 0 ? 1.0 : -1.0;
        onForce[n] += sg * f;
        onMoment[n] += sg * mo;
      }
    }
    for (const auto& [node, f] : c.nodal) {
      onForce[node] += glm::dvec3(f[0], f[1], f[2]);
      onMoment[node] += glm::dvec3(f[3], f[4], f[5]);
    }
    // A support balances its rigid group: every node of it, its moment
    // taken about the support's node.
    for (const Support& s : supports) {
      glm::dvec3 rf(0.0), rm(0.0);
      for (size_t i = 0; i < model.nodes.size(); i++) {
        if (g.root[i] != s.node)
          continue;
        rf -= onForce[i];
        rm -= onMoment[i] + glm::cross(g.offset[i], onForce[i]);
      }
      std::array<double, 6> rr{};
      for (int k = 0; k < 3; k++) {
        rr[k] = s.hold[k] ? rf[k] : 0.0;
        rr[3 + k] = s.hold[3 + k] ? rm[k] : 0.0;
      }
      bool merged = false;
      for (auto& [id, sum] : r.reactions)
        if (id == s.id) {
          for (int k = 0; k < 6; k++)
            sum[k] += rr[k];
          merged = true;
        }
      if (!merged)
        r.reactions.push_back({s.id, rr});
    }
    out.cases.push_back(std::move(r));
  }
  return true;
#endif
}

double ArcLengthOn(const FrameModel& model, int member, const glm::dvec3& p,
                   glm::dvec3* foot) {
  const ModelMember& m = model.members[member];
  const Foot f =
      FootOn(m.path, 0.0, std::numeric_limits<double>::infinity(), p);
  if (foot)
    *foot = f.q;
  return f.s;
}

SurfaceSample SampleSurface(const FrameModel& model, const CaseResult& r,
                            int member, const glm::dvec3& p,
                            MemberField field) {
  SurfaceSample out;
  const ModelMember& m = model.members[member];
  if (m.elements.empty() || r.u.size() != model.nodes.size() ||
      r.ends.size() != model.elements.size())
    return out;
  const double s = ArcLengthOn(model, member, p);
  // The element the point's foot lies in (the first or last past the span).
  int e = m.elements.front();
  for (const int k : m.elements) {
    e = k;
    if (s <= model.elements[k].sb)
      break;
  }
  const Element& el = model.elements[e];
  const double len = el.sb - el.sa;
  const double xi = len > 0.0 ? std::clamp((s - el.sa) / len, 0.0, 1.0) : 0.0;
  const auto endValue = [&](int side) {
    const EndForces& f = r.ends[e][side];
    switch (field) {
    case MemberField::Combined:
    case MemberField::FactorOfSafety:
      return f.combined;
    case MemberField::Fibre:
      return f.fibre;
    case MemberField::AxialStress:
      return f.axialSigned / m.section.area;
    case MemberField::Bending:
      return f.bendingStress;
    case MemberField::AxialForce:
      return f.axialSigned;
    case MemberField::Displacement:
      break;
    }
    return 0.0;
  };

  // The centreline's motion and the section's turn at xi.
  const glm::dvec3 pa = model.nodes[el.a].p, pb = model.nodes[el.b].p;
  const double L = glm::length(pb - pa);
  const glm::dvec3 t = L > 0.0 ? (pb - pa) / L : glm::dvec3(1, 0, 0);
  const auto& A = r.u[el.a];
  const auto& B = r.u[el.b];
  const glm::dvec3 ua(A[0], A[1], A[2]), ub(B[0], B[1], B[2]);
  const glm::dvec3 ta(A[3], A[4], A[5]), tb(B[3], B[4], B[5]);
  const double x2 = xi * xi, x3 = x2 * xi;
  const double h1 = 1.0 - 3.0 * x2 + 2.0 * x3, h2 = L * (xi - 2.0 * x2 + x3),
               h3 = 3.0 * x2 - 2.0 * x3, h4 = L * (x3 - x2);
  const glm::dvec3 axA = glm::dot(ua, t) * t, axB = glm::dot(ub, t) * t;
  const glm::dvec3 centre = (1.0 - xi) * axA + xi * axB + h1 * (ua - axA) +
                            h2 * glm::cross(ta, t) + h3 * (ub - axB) +
                            h4 * glm::cross(tb, t);
  const glm::dvec3 turn = (1.0 - xi) * ta + xi * tb;
  const glm::dvec3 c = pa + xi * (pb - pa);
  out.displacement = centre + glm::cross(turn, p - c);

  if (field == MemberField::Displacement) {
    out.value = glm::length(out.displacement);
  } else {
    out.value = (1.0 - xi) * endValue(0) + xi * endValue(1);
    if (field == MemberField::FactorOfSafety) {
      const double y = m.material.yieldMPa;
      out.value = y <= 0.0          ? 0.0
                  : out.value > 0.0 ? y / out.value
                                    : kUnboundedFactor;
    }
  }
  return out;
}

} // namespace fem::beam
