// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// Shell elements (docs/simulation/README.md#shell-studies): the element on
// structured meshes against closed forms and MacNeal and Harder's
// benchmarks, before any mesher is involved. The same benchmarks through
// the RPC, on Netgen's meshes, are reference cases
// (tests/fem_reference/shell_*).

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "core/fem/FemShell.h"
#include "core/fem/FemShellStudy.h"

#include <BRepAdaptor_Surface.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>

#include <Eigen/Dense>

#include <cmath>
#include <cstdio>
#include <functional>
#include <numbers>
#include <vector>

using namespace fem::shell;
using Catch::Approx;

namespace {

constexpr double kPi = std::numbers::pi;

fem::Material Mat(double e, double nu, double rho = 0.0) {
  fem::Material m;
  m.youngMPa = e;
  m.poisson = nu;
  m.densityTPerMM3 = rho;
  return m;
}

// An nu x nv grid over (u, v) in [0,1]^2 mapped by `at`, its quads split
// on alternating diagonals, normals from the triangles around each node.
struct Grid {
  Model model;
  int nu = 0, nv = 0;
  int Node(int i, int j) const { return j * (nu + 1) + i; }
};
Grid MakeGrid(int nu, int nv,
              const std::function<glm::dvec3(double, double)>& at,
              const Section& sec) {
  Grid g;
  g.nu = nu;
  g.nv = nv;
  for (int j = 0; j <= nv; ++j)
    for (int i = 0; i <= nu; ++i)
      g.model.nodes.push_back(at(double(i) / nu, double(j) / nv));
  for (int j = 0; j < nv; ++j)
    for (int i = 0; i < nu; ++i) {
      const int a = g.Node(i, j), b = g.Node(i + 1, j),
                c = g.Node(i + 1, j + 1), d = g.Node(i, j + 1);
      if ((i + j) % 2 == 0) {
        g.model.tris.push_back({a, b, c});
        g.model.tris.push_back({a, c, d});
      } else {
        g.model.tris.push_back({a, b, d});
        g.model.tris.push_back({b, c, d});
      }
    }
  g.model.normals.assign(g.model.nodes.size(), glm::dvec3(0.0));
  for (const auto& t : g.model.tris) {
    const glm::dvec3 n = glm::cross(g.model.nodes[t[1]] - g.model.nodes[t[0]],
                                    g.model.nodes[t[2]] - g.model.nodes[t[0]]);
    for (int k = 0; k < 3; ++k)
      g.model.normals[t[k]] += n;
  }
  for (glm::dvec3& n : g.model.normals)
    n = glm::normalize(n);
  g.model.sections = {sec};
  g.model.triSection.assign(g.model.tris.size(), 0);
  return g;
}

Hold HoldOf(int node, std::initializer_list<int> dofs) {
  Hold h;
  h.node = node;
  for (int d : dofs)
    h.dof[d] = true;
  return h;
}

// A uniform load per area over every element, as nodal forces.
void AddAreaLoad(const Model& m, const glm::dvec3& perArea, Case& c) {
  for (const auto& t : m.tris) {
    const double a =
        0.5 * glm::length(glm::cross(m.nodes[t[1]] - m.nodes[t[0]],
                                     m.nodes[t[2]] - m.nodes[t[0]]));
    const glm::dvec3 f = perArea * (a / 3.0);
    for (int k = 0; k < 3; ++k)
      c.nodal.push_back({t[k], {f.x, f.y, f.z, 0, 0, 0}});
  }
}

std::vector<CaseResult> Solve(const Model& m, const std::vector<Hold>& h,
                              const Case& c) {
  std::string err;
  auto r = SolveStatic(m, h, {c}, &err);
  INFO(err);
  REQUIRE(r);
  return *r;
}

// A square plate, a x a, t thick, under q, w at its centre over q a^4 / D.
double PlateCoefficient(int n, bool clamped, double t = 1.0) {
  const double a = 100.0, E = 210000.0, nu = 0.3, q = 0.01;
  Grid g = MakeGrid(
      n, n, [&](double u, double v) { return glm::dvec3(a * u, a * v, 0.0); },
      Section::Isotropic(Mat(E, nu), t));
  std::vector<Hold> holds;
  for (int j = 0; j <= n; ++j)
    for (int i = 0; i <= n; ++i)
      if (i == 0 || j == 0 || i == n || j == n) {
        if (clamped)
          holds.push_back(HoldOf(g.Node(i, j), {0, 1, 2, 3, 4, 5}));
        else
          holds.push_back(HoldOf(g.Node(i, j), {2}));
      }
  if (!clamped) {
    holds.push_back(HoldOf(g.Node(0, 0), {0, 1}));
    holds.push_back(HoldOf(g.Node(n, 0), {1}));
  }
  Case c;
  c.pressure.clear();
  for (size_t e = 0; e < g.model.tris.size(); ++e)
    c.pressure.push_back({int(e), q});
  const auto r = Solve(g.model, holds, c);
  const double D = E * t * t * t / (12.0 * (1.0 - nu * nu));
  return -r[0].u[g.Node(n / 2, n / 2)][2] / (q * a * a * a * a / D);
}

} // namespace

TEST_CASE("shell element: six rigid motions and no other zero energy",
          "[fem][shells]") {
  Model m;
  m.nodes = {{0.3, -0.2, 0.1}, {10.0, 1.0, 2.0}, {2.0, 7.0, -1.0}};
  m.tris = {{0, 1, 2}};
  const glm::dvec3 n = glm::normalize(
      glm::cross(m.nodes[1] - m.nodes[0], m.nodes[2] - m.nodes[0]));
  m.normals = {n, n, n};
  m.sections = {Section::Isotropic(Mat(70000.0, 0.33), 0.8)};
  for (const bool flip : {false, true}) {
    if (flip)
      m.normals = {-n, -n, -n};
    const auto k = ElementStiffness(m, 0);
    Eigen::Matrix<double, 18, 18> K;
    for (int a = 0; a < 18; ++a)
      for (int b = 0; b < 18; ++b)
        K(a, b) = k[a * 18 + b];
    CHECK((K - K.transpose()).norm() <= 1e-9 * K.norm());
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 18, 18>> es(K);
    const auto ev = es.eigenvalues();
    const double top = ev.maxCoeff();
    for (int i = 0; i < 6; ++i)
      CHECK(std::abs(ev(i)) < 1e-9 * top);
    CHECK(ev(6) > 1e-9 * top);
    // A rigid rotation does no work.
    const glm::dvec3 w(0.3, -0.7, 0.2), t0(1.0, 2.0, 3.0);
    Eigen::Matrix<double, 18, 1> u;
    for (int i = 0; i < 3; ++i) {
      const glm::dvec3 d = t0 + glm::cross(w, m.nodes[i]);
      u.segment<3>(6 * i) << d.x, d.y, d.z;
      u.segment<3>(6 * i + 3) << w.x, w.y, w.z;
    }
    CHECK((K * u).norm() <= 1e-9 * K.norm() * u.norm());
  }
}

TEST_CASE("shell plate: simply supported and clamped under pressure",
          "[fem][shells]") {
  // Timoshenko & Woinowsky-Krieger, Theory of Plates and Shells: w = 0.00406
  // q a^4 / D simply supported (table 8), 0.00126 clamped (table 35).
  for (const int n : {8, 16, 32}) {
    const double ss = PlateCoefficient(n, false);
    const double cl = PlateCoefficient(n, true);
    std::printf("plate n=%d: simply supported %.6f (%.2f %%), clamped %.6f "
                "(%.2f %%)\n",
                n, ss, 100 * (ss / 0.00406 - 1), cl, 100 * (cl / 0.00126 - 1));
    if (n == 32) {
      CHECK(ss == Approx(0.00406).epsilon(0.01));
      CHECK(cl == Approx(0.00126).epsilon(0.015));
    }
  }
  // Thin: the shear stabilised, nothing locks at a/t = 10000.
  const double thin = PlateCoefficient(16, false, 0.01);
  std::printf("plate a/t 10000, n=16: %.6f\n", thin);
  CHECK(thin == Approx(0.00406).epsilon(0.03));
}

TEST_CASE("shell: a cantilever strip in bending, stretch and in-plane bending",
          "[fem][shells]") {
  // 100 x 10 x 1, nu = 0 so the strip is a beam: P L^3 / 3EI out of plane
  // and in its plane, F L / EA along it.
  const double L = 100.0, b = 10.0, t = 1.0, E = 200000.0;
  Grid g = MakeGrid(
      80, 8, [&](double u, double v) { return glm::dvec3(L * u, b * v, 0.0); },
      Section::Isotropic(Mat(E, 0.0), t));
  std::vector<Hold> holds;
  for (int j = 0; j <= g.nv; ++j)
    holds.push_back(HoldOf(g.Node(0, j), {0, 1, 2, 3, 4, 5}));
  const auto tip = [&](int dir) {
    Case c;
    for (int j = 0; j < g.nv; ++j) {
      EdgeLoad e{g.Node(g.nu, j), g.Node(g.nu, j + 1), glm::dvec3(0.0)};
      e.forcePerMm[dir] = 1.0 / b;
      c.edges.push_back(e);
    }
    const auto r = Solve(g.model, holds, c);
    double s = 0.0;
    for (int j = 0; j <= g.nv; ++j)
      s += r[0].u[g.Node(g.nu, j)][dir];
    return s / (g.nv + 1);
  };
  const double out = tip(2), in = tip(1), along = tip(0);
  const double Iout = b * t * t * t / 12.0, Iin = t * b * b * b / 12.0;
  std::printf("strip: out %.6g (%.3g), in-plane %.6g (%.3g), along %.6g\n", out,
              L * L * L / (3 * E * Iout), in, L * L * L / (3 * E * Iin), along);
  CHECK(out == Approx(L * L * L / (3 * E * Iout)).epsilon(0.01));
  // In-plane: bending plus shear, L/b = 10; the clamp also holds the
  // root's shear warping, which Timoshenko's beam leaves free.
  const double G = E / 2.0;
  CHECK(in == Approx(L * L * L / (3 * E * Iin) + L / (5.0 / 6.0 * G * b * t))
                  .epsilon(0.02));
  CHECK(along == Approx(L / (E * b * t)).epsilon(1e-6));
}

TEST_CASE("shell: a tie carries a node on its master as a rigid link",
          "[fem][shells]") {
  // A cantilever strip cut across its middle, the outer half's cut nodes
  // tied to the inner's: coincident, it is the uncut strip; lifted dz off
  // it, the link turns with the joint and the tip's deflection is the
  // same (a rigid offset moves the outer half, it does not strain it).
  const double L = 100.0, b = 10.0, E = 200000.0;
  const auto strip = [&](double dz, bool cut, glm::dvec3* tipU,
                         glm::dvec3* jointSlaveU, glm::dvec3* jointMasterR) {
    Grid g = MakeGrid(
        40, 4,
        [&](double u, double v) { return glm::dvec3(L * u, b * v, 0.0); },
        Section::Isotropic(Mat(E, 0.3), 1.0));
    Model& m = g.model;
    const int half = g.nu / 2;
    std::vector<int> dup(m.nodes.size(), -1);
    if (cut) {
      for (int j = 0; j <= g.nv; ++j) {
        const int a = g.Node(half, j);
        dup[a] = static_cast<int>(m.nodes.size());
        m.nodes.push_back(m.nodes[a] + glm::dvec3(0, 0, dz));
        m.normals.push_back(m.normals[a]);
        m.ties.push_back({dup[a], a});
      }
      for (int j = 0; j <= g.nv; ++j)
        for (int i = half + 1; i <= g.nu; ++i)
          m.nodes[g.Node(i, j)].z += dz;
      // The outer half's elements: every element right of the cut.
      for (auto& t : m.tris) {
        const double cx =
            (m.nodes[t[0]].x + m.nodes[t[1]].x + m.nodes[t[2]].x) / 3.0;
        if (cx > L / 2)
          for (int& v : t)
            if (dup[v] >= 0)
              v = dup[v];
      }
    }
    std::vector<Hold> holds;
    for (int j = 0; j <= g.nv; ++j)
      holds.push_back(HoldOf(g.Node(0, j), {0, 1, 2, 3, 4, 5}));
    Case c;
    for (int j = 0; j <= g.nv; ++j)
      c.nodal.push_back({g.Node(g.nu, j), {0.2, 0, -1.0, 0, 0, 0}});
    const auto r = Solve(m, holds, c);
    *tipU = glm::dvec3(0.0);
    for (int j = 0; j <= g.nv; ++j)
      *tipU +=
          glm::dvec3(r[0].u[g.Node(g.nu, j)][0], r[0].u[g.Node(g.nu, j)][1],
                     r[0].u[g.Node(g.nu, j)][2]) /
          double(g.nv + 1);
    const int a = g.Node(half, 2);
    const int s = cut ? dup[a] : a;
    *jointSlaveU = glm::dvec3(r[0].u[s][0], r[0].u[s][1], r[0].u[s][2]);
    // The master's motion carried to the slave: u + theta x r.
    *jointMasterR =
        glm::dvec3(r[0].u[a][0], r[0].u[a][1], r[0].u[a][2]) +
        glm::cross(glm::dvec3(r[0].u[a][3], r[0].u[a][4], r[0].u[a][5]),
                   m.nodes[s] - m.nodes[a]);
  };
  glm::dvec3 whole, cutTip, lifted, su, mu;
  strip(0.0, false, &whole, &su, &mu);
  strip(0.0, true, &cutTip, &su, &mu);
  CHECK(cutTip.z == Approx(whole.z).epsilon(1e-9));
  CHECK(cutTip.x == Approx(whole.x).epsilon(1e-9));
  strip(2.0, true, &lifted, &su, &mu);
  std::printf("tied strip: whole %.6g, cut %.6g, lifted 2 mm %.6g\n", whole.z,
              cutTip.z, lifted.z);
  // The axial load on the lifted half bends the inner one (its line is 2
  // mm off), so only the transverse deflection's share of a pure bend is
  // compared: the slave follows its master exactly.
  CHECK(glm::length(su - mu) <= 1e-12 * (1.0 + glm::length(mu)));
  CHECK(lifted.z == Approx(whole.z).epsilon(1e-3));

  // Malformed ties are refused.
  Grid g = MakeGrid(
      2, 2, [&](double u, double v) { return glm::dvec3(u, v, 0.0); },
      Section::Isotropic(Mat(E, 0.3), 1.0));
  g.model.ties = {{1, 0}, {2, 1}};
  std::string err;
  CHECK_FALSE(
      SolveStatic(g.model, {HoldOf(0, {0, 1, 2, 3, 4, 5})}, {Case{}}, &err));
  CHECK(err.find("master and another's slave") != std::string::npos);
}

TEST_CASE("shell: Scordelis-Lo roof", "[fem][shells]") {
  // MacNeal & Harder (1985): R 25, L 50, 40 degrees, t 0.25, E 4.32e8,
  // nu 0, 90 per unit area of gravity; diaphragms at the ends. The free
  // edge's midpoint moves 0.3024 down. A quarter: x along the axis.
  const double R = 25.0, L = 50.0, t = 0.25;
  for (const int n : {8, 16, 24}) {
    Grid g = MakeGrid(
        n, n,
        [&](double u, double v) {
          const double phi = (40.0 * kPi / 180.0) * v; // from the crown
          return glm::dvec3(0.5 * L * u, R * std::sin(phi), R * std::cos(phi));
        },
        Section::Isotropic(Mat(4.32e8, 0.0), t));
    std::vector<Hold> holds;
    for (int j = 0; j <= n; ++j) {
      // x = 0: the diaphragm, uy = uz = 0 (and the rotation about x).
      holds.push_back(HoldOf(g.Node(0, j), {1, 2, 3}));
      // x = L/2: symmetry, ux = 0, ry = rz = 0.
      holds.push_back(HoldOf(g.Node(n, j), {0, 4, 5}));
    }
    for (int i = 0; i <= n; ++i) // the crown: symmetry in y
      holds.push_back(HoldOf(g.Node(i, 0), {1, 3, 5}));
    Case c;
    AddAreaLoad(g.model, glm::dvec3(0, 0, -90.0), c);
    const auto r = Solve(g.model, holds, c);
    const double w = -r[0].u[g.Node(n, n)][2];
    std::printf("Scordelis-Lo n=%d: %.5f (%.2f %%)\n", n, w,
                100 * (w / 0.3024 - 1));
    if (n == 24)
      CHECK(w == Approx(0.3024).epsilon(0.03));
  }
}

TEST_CASE("shell: pinched cylinder with diaphragms", "[fem][shells]") {
  // MacNeal & Harder: R 300, L 600, t 3, E 3e6, nu 0.3, a unit pinch at the
  // middle; 1.8248e-5 under the load. An eighth: y along the axis.
  const double R = 300.0, L = 600.0, t = 3.0;
  for (const int n : {16, 32}) {
    Grid g = MakeGrid(
        n, n,
        [&](double u, double v) {
          const double phi = 0.5 * kPi * v;
          return glm::dvec3(R * std::cos(phi), 0.5 * L * u, R * std::sin(phi));
        },
        Section::Isotropic(Mat(3e6, 0.3), t));
    std::vector<Hold> holds;
    for (int j = 0; j <= n; ++j) {
      holds.push_back(HoldOf(g.Node(0, j), {0, 2, 4})); // the diaphragm
      holds.push_back(HoldOf(g.Node(n, j), {1, 3, 5})); // y = L/2
    }
    for (int i = 0; i <= n; ++i) {
      holds.push_back(HoldOf(g.Node(i, 0), {2, 3, 4})); // z = 0
      holds.push_back(HoldOf(g.Node(i, n), {0, 4, 5})); // x = 0
    }
    Case c;
    c.nodal.push_back({g.Node(n, n), {0, 0, -0.25, 0, 0, 0}});
    const auto r = Solve(g.model, holds, c);
    const double w = -r[0].u[g.Node(n, n)][2];
    std::printf("pinched cylinder n=%d: %.5g (%.2f %%)\n", n, w,
                100 * (w / 1.8248e-5 - 1));
    if (n == 32)
      CHECK(w == Approx(1.8248e-5).epsilon(0.06));
  }
}

TEST_CASE("shell: pinched hemisphere with an 18 degree hole", "[fem][shells]") {
  // MacNeal & Harder: R 10, t 0.04, E 6.825e7, nu 0.3, forces of 2 in and
  // out at the equator a quarter turn apart; 0.094 along the load. A
  // quarter.
  const double R = 10.0, t = 0.04;
  for (const int n : {16, 32}) {
    Grid g = MakeGrid(
        n, n,
        [&](double u, double v) {
          const double th = 0.5 * kPi * u;
          const double ph = kPi / 2 - (kPi / 2 - 18.0 * kPi / 180.0) * v;
          return glm::dvec3(R * std::sin(ph) * std::cos(th),
                            R * std::sin(ph) * std::sin(th), R * std::cos(ph));
        },
        Section::Isotropic(Mat(6.825e7, 0.3), t));
    std::vector<Hold> holds;
    for (int j = 0; j <= n; ++j) {
      holds.push_back(HoldOf(g.Node(0, j), {1, 3, 5})); // y = 0
      holds.push_back(HoldOf(g.Node(n, j), {0, 4, 5})); // x = 0
    }
    holds.push_back(HoldOf(g.Node(n / 2, 0), {2})); // the equator, in z
    Case c;
    c.nodal.push_back({g.Node(0, 0), {1.0, 0, 0, 0, 0, 0}});
    c.nodal.push_back({g.Node(n, 0), {0, -1.0, 0, 0, 0, 0}});
    const auto r = Solve(g.model, holds, c);
    const double w = r[0].u[g.Node(0, 0)][0];
    std::printf("hemisphere n=%d: %.5f (%.2f %%)\n", n, w,
                100 * (w / 0.094 - 1));
    if (n == 32)
      CHECK(w == Approx(0.094).epsilon(0.03));
  }
}

TEST_CASE("shell: twisted beam", "[fem][shells]") {
  // MacNeal & Harder: L 12, width 1.1, t 0.32, E 29e6, nu 0.22, twisted 90
  // degrees; a unit tip load in the tip's plane (in-plane: across the
  // root's width), 5.424e-3, and across the tip (out-of-plane: along the
  // root's width), 1.754e-3.
  const double L = 12.0, b = 1.1, t = 0.32;
  Grid g = MakeGrid(
      48, 4,
      [&](double u, double v) {
        const double a = 0.5 * kPi * u, s = b * (v - 0.5);
        return glm::dvec3(L * u, s * std::cos(a), s * std::sin(a));
      },
      Section::Isotropic(Mat(29e6, 0.22), t));
  std::vector<Hold> holds;
  for (int j = 0; j <= g.nv; ++j)
    holds.push_back(HoldOf(g.Node(0, j), {0, 1, 2, 3, 4, 5}));
  const auto tip = [&](int dir) {
    Case c;
    for (int j = 0; j <= g.nv; ++j) {
      Dof6 f{};
      f[dir] = (j == 0 || j == g.nv ? 0.5 : 1.0) / g.nv;
      c.nodal.push_back({g.Node(g.nu, j), f});
    }
    const auto r = Solve(g.model, holds, c);
    return r[0].u[g.Node(g.nu, g.nv / 2)][dir];
  };
  const double in = tip(2), out = tip(1);
  std::printf("twisted beam: in-plane %.5g (%.2f %%), out-of-plane %.5g "
              "(%.2f %%)\n",
              in, 100 * (in / 5.424e-3 - 1), out, 100 * (out / 1.754e-3 - 1));
  CHECK(in == Approx(5.424e-3).epsilon(0.02));
  CHECK(out == Approx(1.754e-3).epsilon(0.02));
}

TEST_CASE("shell: a cantilever strip's first frequencies", "[fem][shells]") {
  // nu 0: the strip is an Euler-Bernoulli beam, f = (1.8751^2 / 2 pi)
  // sqrt(E I / (rho A L^4)) (Blevins, ch. 8).
  const double L = 100.0, b = 10.0, t = 1.0, E = 200000.0, rho = 7.85e-9;
  Grid g = MakeGrid(
      40, 4, [&](double u, double v) { return glm::dvec3(L * u, b * v, 0.0); },
      Section::Isotropic(Mat(E, 0.0, rho), t));
  std::vector<Hold> holds;
  for (int j = 0; j <= g.nv; ++j)
    holds.push_back(HoldOf(g.Node(0, j), {0, 1, 2, 3, 4, 5}));
  std::string err;
  double mass = 0.0;
  const auto modes = SolveModes(g.model, holds, 3, &err, {}, &mass);
  INFO(err);
  REQUIRE(modes);
  const double I = b * t * t * t / 12.0, A = b * t;
  const double f1 = 1.8751 * 1.8751 / (2 * kPi) *
                    std::sqrt(E * I / (rho * A * L * L * L * L));
  std::printf("strip modes: %.2f %.2f %.2f Hz (beam %.2f)\n",
              (*modes)[0].frequencyHz, (*modes)[1].frequencyHz,
              (*modes)[2].frequencyHz, f1);
  CHECK((*modes)[0].frequencyHz == Approx(f1).epsilon(0.01));
  CHECK(mass == Approx(rho * L * b * t * 1000.0).epsilon(1e-9));
}

TEST_CASE("shell: supports that leave a motion free are named",
          "[fem][shells]") {
  Grid g = MakeGrid(
      4, 4, [&](double u, double v) { return glm::dvec3(10 * u, 10 * v, 0.0); },
      Section::Isotropic(Mat(200000.0, 0.3), 1.0));
  // A plate pinned along one edge turns about it.
  std::vector<Hold> holds;
  for (int i = 0; i <= 4; ++i)
    holds.push_back(HoldOf(g.Node(i, 0), {0, 1, 2}));
  const std::string why = FreeRigidMotion(g.model, holds);
  INFO(why);
  CHECK(why.find("turn about an axis along (1, 0, 0)") != std::string::npos);
  Case c;
  c.nodal.push_back({g.Node(2, 4), {0, 0, 1, 0, 0, 0}});
  std::string err;
  CHECK_FALSE(SolveStatic(g.model, holds, {c}, &err));
  CHECK(err.find("free to turn") != std::string::npos);
  // Clamped, it holds.
  for (Hold& h : holds)
    h.dof = {true, true, true, true, true, true};
  CHECK(FreeRigidMotion(g.model, holds).empty());
}

namespace {

// A box's face whose outward normal is `n`.
int FaceAlong(const TopoDS_Shape& s, const glm::dvec3& n) {
  int i = 0;
  for (TopExp_Explorer ex(s, TopAbs_FACE); ex.More(); ex.Next(), ++i) {
    const TopoDS_Face f = TopoDS::Face(ex.Current());
    BRepAdaptor_Surface a(f);
    if (a.GetType() != GeomAbs_Plane)
      continue;
    gp_Dir d = a.Plane().Axis().Direction();
    if (f.Orientation() == TopAbs_REVERSED)
      d.Reverse();
    if (glm::dot(glm::dvec3(d.X(), d.Y(), d.Z()), n) > 0.999)
      return i;
  }
  return -1;
}

fem::Load LoadOf(fem::LoadType type, uint64_t id, double mag = 0.0,
                 glm::dvec3 dir = glm::dvec3(0.0)) {
  fem::Load l;
  l.type = type;
  l.id = id;
  l.magnitude = mag;
  l.direction = dir;
  return l;
}

// A 100 x 100 x 1 steel plate, its top face the shell, solved through the
// study's own mesh and solve with `loads` (face, load).
fem::StudyRuntime
PlateStudy(const std::function<std::vector<std::pair<int, fem::Load>>(
               const TopoDS_Shape&)>& loads,
           double size = 4.0) {
  const TopoDS_Shape box = BRepPrimAPI_MakeBox(100.0, 100.0, 1.0).Shape();
  fem::StudyPlan plan;
  plan.type = fem::AnalysisType::Static;
  fem::StudyBodyPlan bp;
  bp.bodyName = "Plate";
  bp.shape = box;
  bp.settings.maxSize = size;
  bp.mat = Mat(210000.0, 0.3, 7.85e-9);
  bp.mat.yieldMPa = 250.0;
  auto sp = std::make_shared<fem::ShellPlan>();
  sp->faces = {FaceAlong(box, {0, 0, 1})};
  sp->thickness = {1.0};
  sp->modelledVolumeMm3 = sp->bodyVolumeMm3 = 1e4;
  bp.shell = sp;
  bp.loads = loads(box);
  plan.bodies.push_back(bp);
  fem::StudyJobInput in;
  std::string err;
  REQUIRE(fem::MeshPlannedStudy(plan, in, &err));
  fem::StudyRuntime rt;
  const bool ok = fem::SolvePreparedStudy(in, rt, &err);
  INFO(err);
  REQUIRE(ok);
  return rt;
}

} // namespace

TEST_CASE("shell study: a plate meshed by Netgen, held and loaded on faces",
          "[fem][shells]") {
  // Clamped on its four rims, a pressure on its top: 0.00126 q a^4 / D
  // down at the middle, and the clamps carry the whole load.
  const double q = 0.01, a = 100.0, D = 210000.0 / (12.0 * (1 - 0.09));
  const auto clamped = [&](bool bottom) {
    return PlateStudy([&](const TopoDS_Shape& s) {
      std::vector<std::pair<int, fem::Load>> l;
      for (const glm::dvec3 n : {glm::dvec3(1, 0, 0), glm::dvec3(-1, 0, 0),
                                 glm::dvec3(0, 1, 0), glm::dvec3(0, -1, 0)})
        l.push_back({FaceAlong(s, n), LoadOf(fem::LoadType::Fixed, 1)});
      l.push_back({FaceAlong(s, {0, 0, bottom ? -1.0 : 1.0}),
                   LoadOf(fem::LoadType::Pressure, 2, q)});
      return l;
    });
  };
  for (const bool bottom : {false, true}) {
    const fem::StudyRuntime rt = clamped(bottom);
    REQUIRE(rt.bodies.size() == 1);
    const fem::StudyBodyResult& b = rt.bodies[0];
    CHECK(b.shell.on);
    CHECK(b.mesh.tets.empty());
    double wMid = 0.0, best = 1e9;
    for (size_t i = 0; i < b.mesh.nodes.size(); ++i) {
      const double d =
          glm::length(glm::dvec2(b.mesh.nodes[i]) - glm::dvec2(50.0, 50.0));
      if (d < best) {
        best = d;
        wMid = b.results.displacement[i].z;
      }
    }
    const double coeff = wMid / (q * a * a * a * a / D);
    std::printf("Netgen plate, clamped, pressure on the %s: %.6f\n",
                bottom ? "bottom" : "top", coeff);
    // The top's pressure pushes it down, the bottom's up.
    CHECK(coeff == Approx(bottom ? 0.00126 : -0.00126).epsilon(0.03));
    REQUIRE(b.results.reactions.size() == 1);
    CHECK(b.results.reactions[0].forceN.z ==
          Approx(bottom ? -q * a * a : q * a * a).epsilon(1e-6));
    // The worse surface: in tension at the clamp's top or bottom, the
    // middle's two surfaces equal and opposite.
    CHECK(b.results.maxVonMises > 0.0);
    CHECK(b.results.stressTop.size() == b.mesh.nodes.size());
  }
  // In-plane: clamped on one rim, pulled on the other, the plate carries
  // F / (a t) and stretches F a / (E a t).
  const fem::StudyRuntime rt = PlateStudy([&](const TopoDS_Shape& s) {
    return std::vector<std::pair<int, fem::Load>>{
        {FaceAlong(s, {-1, 0, 0}), LoadOf(fem::LoadType::Fixed, 1)},
        {FaceAlong(s, {1, 0, 0}),
         LoadOf(fem::LoadType::Force, 2, 1000.0, {1, 0, 0})}};
  });
  const fem::StudyBodyResult& b = rt.bodies[0];
  double tip = 0.0;
  int n = 0;
  for (size_t i = 0; i < b.mesh.nodes.size(); ++i)
    if (b.mesh.nodes[i].x > 100.0 - 1e-6) {
      tip += b.results.displacement[i].x;
      ++n;
    }
  tip /= n;
  // The clamp holds the root's Poisson contraction: a little stiffer.
  CHECK(tip == Approx(1000.0 * 100.0 / (210000.0 * 100.0)).epsilon(0.02));
  CHECK(b.results.reactions[0].forceN.x == Approx(-1000.0).epsilon(1e-6));
}
