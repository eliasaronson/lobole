// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// Shell elements (docs/simulation/README.md#shell-studies): the element on
// structured meshes against closed forms and MacNeal and Harder's
// benchmarks, before any mesher is involved. The same benchmarks through
// the RPC, on Netgen's meshes, are reference cases
// (tests/fem_reference/shell_*).

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "MemoryRefusal.h"
#include "core/Document.h"
#include "core/Feature.h"
#include "core/fem/FemShell.h"
#include "core/fem/FemShellStudy.h"
#include "core/io/SerializeSimulation.h" // LayupFromJson, LayupToJson

#include <BRepAdaptor_Surface.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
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
  CHECK_FALSE_RUN(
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
#ifndef HAVE_SPECTRA
  SKIP("built without Spectra: no modal solve");
#endif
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
  CHECK_FALSE_RUN(SolveStatic(g.model, holds, {c}, &err));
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

// A 100 x 100 x 1 steel plate, its top face the shell, with `loads`
// (face, load): the plan a study makes of it.
fem::StudyPlan
PlatePlan(const std::function<std::vector<std::pair<int, fem::Load>>(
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
  return plan;
}

// The plate solved through the study's own mesh and solve.
fem::StudyRuntime
PlateStudy(const std::function<std::vector<std::pair<int, fem::Load>>(
               const TopoDS_Shape&)>& loads,
           double size = 4.0) {
  const fem::StudyPlan plan = PlatePlan(loads, size);
  fem::StudyJobInput in;
  std::string err;
  REQUIRE_RUN(fem::MeshPlannedStudy(plan, in, &err));
  fem::StudyRuntime rt;
  const bool ok = fem::SolvePreparedStudy(in, rt, &err);
  INFO(err);
  REQUIRE(ok);
  return rt;
}

} // namespace

TEST_CASE("shell study: a plate meshed by Netgen, held and loaded on faces",
          "[fem][shells]") {
  MEMORY_CEILING(0.013, 9000, 0);
#ifndef HAVE_NETGEN
  SKIP("built without Netgen: no study mesh");
#endif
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

// A force at a point of the wall (docs/simulation/README.md
// #a-force-at-a-point) lands on the element under it: the clamped square
// plate under a central load deflects 0.00560 P a^2 / D (Timoshenko, Table
// 31), the clamps carry it all, and a point off the wall is refused.
TEST_CASE("shell study: a force at a point of the wall", "[fem][shells]") {
  MEMORY_CEILING(0.015, 10000, 0);
#ifndef HAVE_NETGEN
  SKIP("built without Netgen: no study mesh");
#endif
  const double P = 10.0, a = 100.0, D = 210000.0 / (12.0 * (1 - 0.09));
  const auto plan = [&](glm::dvec3 at) {
    return PlatePlan([&](const TopoDS_Shape& s) {
      std::vector<std::pair<int, fem::Load>> l;
      for (const glm::dvec3 n : {glm::dvec3(1, 0, 0), glm::dvec3(-1, 0, 0),
                                 glm::dvec3(0, 1, 0), glm::dvec3(0, -1, 0)})
        l.push_back({FaceAlong(s, n), LoadOf(fem::LoadType::Fixed, 1)});
      fem::Load f = LoadOf(fem::LoadType::Force, 2, P, {0, 0, -1});
      f.point = at;
      f.hasPoint = true;
      l.push_back({FaceAlong(s, {0, 0, 1}), f});
      return l;
    });
  };
  {
    fem::StudyJobInput in;
    std::string err;
    REQUIRE_RUN(fem::MeshPlannedStudy(plan({50.0, 50.0, 0.5}), in, &err));
    fem::StudyRuntime rt;
    const bool ok = fem::SolvePreparedStudy(in, rt, &err);
    INFO(err);
    REQUIRE(ok);
    const fem::StudyBodyResult& b = rt.bodies[0];
    double wMid = 0.0, best = 1e9;
    for (size_t i = 0; i < b.mesh.nodes.size(); ++i) {
      const double d =
          glm::length(glm::dvec2(b.mesh.nodes[i]) - glm::dvec2(50.0, 50.0));
      if (d < best) {
        best = d;
        wMid = b.results.displacement[i].z;
      }
    }
    std::printf("Netgen plate, clamped, a force at its middle: %.6f\n",
                -wMid / (P * a * a / D));
    CHECK(-wMid / (P * a * a / D) == Approx(0.00560).epsilon(0.03));
    REQUIRE(b.results.reactions.size() == 1);
    CHECK(b.results.reactions[0].forceN.z == Approx(P).epsilon(1e-6));
  }
  {
    // Its peak is a singularity (the moment under a point grows as the log
    // of the mesh): the convergence check refines round it and does not
    // call it settled.
    fem::ConvergeOptions always;
    always.mode = fem::ConvergeMode::Always;
    fem::StudyJobInput in;
    fem::StudyRuntime rt;
    std::string err;
    REQUIRE_RUN(
        fem::SolveConverged(plan({50.0, 50.0, 0.5}), in, rt, always, &err));
    const fem::Convergence& c = rt.convergence;
    REQUIRE(c.checked);
    INFO("last change " << c.lastChangePct << " %");
    CHECK_FALSE(c.converged);
    CHECK(c.stopped == "steps");
  }
  fem::StudyJobInput in;
  std::string err;
  CHECK_FALSE_RUN(fem::MeshPlannedStudy(plan({50.0, 50.0, 5.0}), in, &err));
  CHECK(err.find("mm from the mid-surface") != std::string::npos);
}

// The convergence check refines a shell as it does a solid
// (docs/simulation/README.md#a-peak-that-has-settled): the faces under the
// peak meshed at half the size, until it moves under 2 %. A clamped square
// plate under a pressure peaks at the middle of each clamped rim, where
// Timoshenko's Table 35 gives M = 0.0513 q a^2 (nu = 0.3): 6 M / t^2 across
// the rim and nu of it along it (the rim does not curve along itself).
TEST_CASE("shell study: the convergence check refines a shell's face",
          "[fem][shells][converge]") {
  MEMORY_CEILING(0.038, 28000, 0);
#ifndef HAVE_NETGEN
  SKIP("built without Netgen: no study mesh");
#endif
  const double q = 0.01, a = 100.0;
  const fem::StudyPlan plan = PlatePlan(
      [&](const TopoDS_Shape& s) {
        std::vector<std::pair<int, fem::Load>> l;
        for (const glm::dvec3 n : {glm::dvec3(1, 0, 0), glm::dvec3(-1, 0, 0),
                                   glm::dvec3(0, 1, 0), glm::dvec3(0, -1, 0)})
          l.push_back({FaceAlong(s, n), LoadOf(fem::LoadType::Fixed, 1)});
        l.push_back(
            {FaceAlong(s, {0, 0, 1}), LoadOf(fem::LoadType::Pressure, 2, q)});
        return l;
      },
      6.0);
  fem::ConvergeOptions always;
  always.mode = fem::ConvergeMode::Always;
  fem::StudyJobInput in;
  fem::StudyRuntime rt;
  std::string err;
  const bool ok = fem::SolveConverged(plan, in, rt, always, &err);
  INFO(err);
  REQUIRE(ok);
  const fem::Convergence& c = rt.convergence;
  INFO(c.why);
  REQUIRE(c.checked);
  REQUIRE(c.steps.size() >= 2);
  // The shell's own face, refined, and the mesh finer for it.
  CHECK(c.steps[1].refined.size() == 1);
  CHECK(c.steps[1].refined[0].face ==
        FaceAlong(BRepPrimAPI_MakeBox(100.0, 100.0, 1.0).Shape(), {0, 0, 1}));
  CHECK(c.steps.back().nodes > c.steps.front().nodes);
  REQUIRE(rt.bodies.size() == 1);
  CHECK(rt.bodies[0].shell.on);
  CHECK(rt.bodies[0].mesh.tets.empty());
  const double sx = 6.0 * 0.0513 * q * a * a, sy = 0.3 * sx;
  const double vm = std::sqrt(sx * sx - sx * sy + sy * sy);
  std::vector<double> peaks;
  for (const fem::ConvergenceStep& st : c.steps)
    peaks.push_back(st.peaks.at(0).mpa);
  INFO("peaks " << peaks.front() << " .. " << peaks.back() << " against " << vm
                << " MPa, last change " << c.lastChangePct << " %");
  CHECK(c.converged);
  CHECK(rt.bodies[0].results.maxVonMises == Approx(vm).epsilon(0.03));
  // The coarse mesh's peak was further from it.
  CHECK(std::abs(peaks.front() - vm) > std::abs(peaks.back() - vm));
}

namespace {

// A prism of the polygon `p` (x, z), `len` along +y.
TopoDS_Shape Prism(const std::vector<std::array<double, 2>>& p, double len) {
  BRepBuilderAPI_MakePolygon poly;
  for (const auto& q : p)
    poly.Add(gp_Pnt(q[0], 0.0, q[1]));
  poly.Close();
  const TopoDS_Face f = BRepBuilderAPI_MakeFace(poly.Wire()).Face();
  return BRepPrimAPI_MakePrism(f, gp_Vec(0.0, len, 0.0)).Shape();
}

// The face of `s` whose outward normal is `n` and whose middle is nearest
// `near`.
int FaceNear(const TopoDS_Shape& s, const glm::dvec3& n,
             const glm::dvec3& near) {
  int i = 0, best = -1;
  double bestD = 1e300;
  for (TopExp_Explorer ex(s, TopAbs_FACE); ex.More(); ex.Next(), ++i) {
    const TopoDS_Face f = TopoDS::Face(ex.Current());
    BRepAdaptor_Surface a(f);
    if (a.GetType() != GeomAbs_Plane)
      continue;
    gp_Dir d = a.Plane().Axis().Direction();
    if (f.Orientation() == TopAbs_REVERSED)
      d.Reverse();
    if (glm::dot(glm::dvec3(d.X(), d.Y(), d.Z()), glm::normalize(n)) < 0.999)
      continue;
    const gp_Pnt c = a.Value(0.5 * (a.FirstUParameter() + a.LastUParameter()),
                             0.5 * (a.FirstVParameter() + a.LastVParameter()));
    const double dd = glm::length(glm::dvec3(c.X(), c.Y(), c.Z()) - near);
    if (dd < bestD) {
      bestD = dd;
      best = i;
    }
  }
  return best;
}

} // namespace

// A support on a rim face holds the rim's own row of nodes, not every node
// within half the wall of it: a 200 x 20 x 12 steel strip, its top face the
// shell (12 mm wall), held (translations) at both end rims, simply
// supported, under a pressure. On 4 mm elements, under half the wall, the
// old rule held the first rows too, clamped the ends and read the strip
// stiffer than on 8 mm elements; now the two meshes agree with each other
// and with Timoshenko's simply supported beam.
TEST_CASE("shell study: a rim support holds the rim's own nodes",
          "[fem][shells]") {
  MEMORY_CEILING(0.0032, 4200, 0);
#ifndef HAVE_NETGEN
  SKIP("built without Netgen: no study mesh");
#endif
  const double L = 200.0, b = 20.0, t = 12.0, q = 0.1, E = 210000.0, nu = 0.3;
  const auto run = [&](double size) {
    const TopoDS_Shape box = BRepPrimAPI_MakeBox(L, b, t).Shape();
    fem::StudyPlan plan;
    plan.type = fem::AnalysisType::Static;
    fem::StudyBodyPlan bp;
    bp.bodyName = "Strip";
    bp.shape = box;
    bp.settings.maxSize = size;
    bp.mat = Mat(E, nu, 7.85e-9);
    bp.mat.yieldMPa = 250.0;
    auto sp = std::make_shared<fem::ShellPlan>();
    sp->faces = {FaceAlong(box, {0, 0, 1})};
    sp->thickness = {t};
    sp->modelledVolumeMm3 = sp->bodyVolumeMm3 = L * b * t;
    bp.shell = sp;
    bp.loads = {
        {FaceAlong(box, {-1, 0, 0}), LoadOf(fem::LoadType::Held, 1)},
        {FaceAlong(box, {1, 0, 0}), LoadOf(fem::LoadType::Held, 2)},
        {FaceAlong(box, {0, 0, 1}), LoadOf(fem::LoadType::Pressure, 3, q)}};
    // Held, not clamped: translations only.
    for (int k = 0; k < 2; ++k)
      bp.loads[k].second.hold = {true, true, true};
    plan.bodies.push_back(bp);
    fem::StudyJobInput in;
    std::string err;
    REQUIRE_RUN(fem::MeshPlannedStudy(plan, in, &err));
    fem::StudyRuntime rt;
    const bool ok = fem::SolvePreparedStudy(in, rt, &err);
    INFO(err);
    REQUIRE(ok);
    const fem::StudyBodyResult& r = rt.bodies[0];
    double w = 0.0, best = 1e9;
    int heldOffRim = 0;
    for (size_t i = 0; i < r.mesh.nodes.size(); ++i) {
      const double d = glm::length(glm::dvec2(r.mesh.nodes[i]) -
                                   glm::dvec2(0.5 * L, 0.5 * b));
      if (d < best) {
        best = d;
        w = r.results.displacement[i].z;
      }
      const double x = r.mesh.nodes[i].x;
      if (glm::length(r.results.displacement[i]) < 1e-12 && x > 1e-6 &&
          x < L - 1e-6)
        ++heldOffRim;
    }
    return std::pair{w, heldOffRim};
  };
  const auto [coarse, coarseHeld] = run(8.0);
  const auto [fine, fineHeld] = run(4.0);
  const double I = b * t * t * t / 12.0, G = E / (2.0 * (1.0 + nu));
  const double p = q * b;
  const double beam = 5.0 * p * std::pow(L, 4) / (384.0 * E * I) +
                      p * L * L / (8.0 * (5.0 / 6.0) * G * b * t);
  std::printf("rim support: w %.6f (8 mm), %.6f (4 mm), beam %.6f; held "
              "off the rim %d, %d\n",
              coarse, fine, beam, coarseHeld, fineHeld);
  // Nothing is held but the two rims' own rows.
  CHECK(coarseHeld == 0);
  CHECK(fineHeld == 0);
  CHECK(fine == Approx(coarse).epsilon(0.03));
  // A strip, not a beam: a little stiffer across (Poisson), never 13 %.
  CHECK(-fine == Approx(beam).epsilon(0.08));
}

TEST_CASE("shell study: a section closed by a filled trailing edge is tied "
          "shut, and matches its solid",
          "[fem][shells][slow][asan_slow]") {
  MEMORY_CEILING(0.57, 38000, 67000);
#ifndef HAVE_NETGEN
  SKIP("built without Netgen: no study mesh");
#endif
  // A wedge-section tube, 1 mm walls, its trailing 4 mm filled and ending
  // in a 2 mm blunt face: the shell is the outer upper and lower walls and
  // the nose, the blunt face a rim of neither. Untied, the shell's section
  // is open at the trailing edge (a C, soft in torsion); tied across the
  // fill it is closed, as the solid is. A cantilever 120 long, clamped at
  // its root, pushed down at its tip off the section's middle: twist and
  // bend together. Measured: tied 0.313 mm against tet10's 0.301 at 1.5
  // mm (+4.1 %); untied (the open C) 0.661.
  const double L = 120.0;
  const TopoDS_Shape outer =
      Prism({{{0, 0}}, {{40, 4}}, {{40, 6}}, {{0, 10}}}, L);
  const double off = 1.0 / std::cos(std::atan(0.1));
  const TopoDS_Shape inner = Prism({{{1, 0.1 + off}},
                                    {{36, 3.6 + off}},
                                    {{36, 10 - 3.6 - off}},
                                    {{1, 10 - 0.1 - off}}},
                                   L);
  const TopoDS_Shape body = BRepAlgoAPI_Cut(outer, inner).Shape();
  const glm::dvec3 upN(0.1, 0.0, 1.0), downN(0.1, 0.0, -1.0);
  const int top = FaceNear(body, upN, {20, L / 2, 8});
  const int bottom = FaceNear(body, downN, {20, L / 2, 2});
  const int nose = FaceNear(body, {-1, 0, 0}, {0, L / 2, 5});
  const int root = FaceNear(body, {0, -1, 0}, {35, 0, 5});
  REQUIRE(top >= 0);
  REQUIRE(bottom >= 0);
  REQUIRE(nose >= 0);
  REQUIRE(root >= 0);
  const auto run = [&](bool asShell, double size, size_t* ties) {
    fem::StudyPlan plan;
    plan.type = fem::AnalysisType::Static;
    fem::StudyBodyPlan bp;
    bp.bodyName = "Wedge";
    bp.shape = body;
    bp.settings.maxSize = size;
    bp.mat = Mat(70000.0, 0.3, 1.6e-9);
    bp.mat.yieldMPa = 600.0;
    if (asShell) {
      auto sp = std::make_shared<fem::ShellPlan>();
      sp->faces = {top, bottom, nose};
      std::sort(sp->faces.begin(), sp->faces.end());
      sp->thickness = {1.0, 1.0, 1.0};
      sp->meanWallMm = 1.0;
      sp->modelledVolumeMm3 = sp->bodyVolumeMm3 = 1e4;
      bp.shell = sp;
    }
    bp.loads.push_back({root, LoadOf(fem::LoadType::Fixed, 1)});
    fem::Load push = LoadOf(fem::LoadType::Force, 2, 20.0, {0, 0, -1});
    push.region.kind = fem::LoadRegion::Kind::Sphere;
    push.region.center = {36.0, L - 5.0, 6.4};
    push.region.radiusMm = 6.0;
    bp.loads.push_back({top, push});
    plan.bodies.push_back(bp);
    fem::StudyJobInput in;
    std::string err;
    REQUIRE_RUN(fem::MeshPlannedStudy(plan, in, &err));
    if (ties)
      *ties = in.bodies[0].shell ? in.bodies[0].shell->model.ties.size() : 0;
    fem::StudyRuntime rt;
    const bool ok = fem::SolvePreparedStudy(in, rt, &err);
    INFO(err);
    REQUIRE(ok);
    // The tip's trailing edge, down.
    const fem::StudyBodyResult& b = rt.bodies[0];
    double w = 0.0, best = 1e300;
    for (size_t i = 0; i < b.mesh.nodes.size(); ++i) {
      const double d = glm::length(b.mesh.nodes[i] - glm::dvec3(40, L, 5));
      if (d < best) {
        best = d;
        w = b.results.displacement[i].z;
      }
    }
    return w;
  };
  size_t ties = 0;
  const double shell = run(true, 2.0, &ties);
  const double solid = run(false, 1.5, nullptr);
  std::printf("wedge: shell %.5f (%zu nodes tied), tet10 %.5f\n", shell, ties,
              solid);
  CHECK(ties > 0);
  CHECK(shell == Approx(solid).epsilon(0.05));
}

TEST_CASE("shell study: a web standing on a flange's far side is tied to "
          "it, and the T matches its solid",
          "[fem][shells][slow][asan_slow]") {
  MEMORY_CEILING(0.37, 31000, 52000);
#ifndef HAVE_NETGEN
  SKIP("built without Netgen: no study mesh");
#endif
  // A T-beam: a 40 x 1 flange and a 1.5 mm web 19 tall standing on it,
  // one solid, 150 long, clamped at its root and pushed down at the
  // web's tip. The shell is the flange's bottom (outer) face and one side
  // of the web: the web's foot is an edge on the flange's top face, which
  // is not meshed, so the web meets the flange's mid-surface only through
  // the solid between them -- a T-junction. Tied, the two act as one
  // section: measured 0.1282 mm at the flange's tip against tet10's
  // 0.1278 at 1.5 mm (+0.3 %). Untied, the flange is a piece of its own
  // and does not move.
  const double L = 150.0;
  const TopoDS_Shape body = Prism({{{-20, 0}},
                                   {{20, 0}},
                                   {{20, 1}},
                                   {{0.75, 1}},
                                   {{0.75, 20}},
                                   {{-0.75, 20}},
                                   {{-0.75, 1}},
                                   {{-20, 1}}},
                                  L);
  const int flange = FaceNear(body, {0, 0, -1}, {0, L / 2, 0});
  const int web = FaceNear(body, {1, 0, 0}, {0.75, L / 2, 10});
  const int root = FaceNear(body, {0, -1, 0}, {0, 0, 1});
  const int top = FaceNear(body, {0, 0, 1}, {0, L / 2, 20});
  REQUIRE(flange >= 0);
  REQUIRE(web >= 0);
  REQUIRE(root >= 0);
  REQUIRE(top >= 0);
  const auto run = [&](bool asShell, double size, size_t* ties) {
    fem::StudyPlan plan;
    plan.type = fem::AnalysisType::Static;
    fem::StudyBodyPlan bp;
    bp.bodyName = "T";
    bp.shape = body;
    bp.settings.maxSize = size;
    bp.mat = Mat(70000.0, 0.3, 2.7e-9);
    bp.mat.yieldMPa = 300.0;
    if (asShell) {
      auto sp = std::make_shared<fem::ShellPlan>();
      sp->faces = {std::min(flange, web), std::max(flange, web)};
      sp->thickness = {flange < web ? 1.0 : 1.5, flange < web ? 1.5 : 1.0};
      sp->meanWallMm = 1.2;
      sp->modelledVolumeMm3 = sp->bodyVolumeMm3 = 1e4;
      bp.shell = sp;
    }
    bp.loads.push_back({root, LoadOf(fem::LoadType::Fixed, 1)});
    fem::Load push = LoadOf(fem::LoadType::Force, 2, 20.0, {0, 0, -1});
    push.region.kind = fem::LoadRegion::Kind::Sphere;
    push.region.center = {0.0, L - 3.0, 20.0};
    push.region.radiusMm = 4.0;
    bp.loads.push_back({top, push});
    plan.bodies.push_back(bp);
    fem::StudyJobInput in;
    std::string err;
    REQUIRE_RUN(fem::MeshPlannedStudy(plan, in, &err));
    if (ties)
      *ties = in.bodies[0].shell ? in.bodies[0].shell->model.ties.size() : 0;
    fem::StudyRuntime rt;
    const bool ok = fem::SolvePreparedStudy(in, rt, &err);
    INFO(err);
    REQUIRE(ok);
    // The tip of the flange, down.
    const fem::StudyBodyResult& b = rt.bodies[0];
    double w = 0.0, best = 1e300;
    for (size_t i = 0; i < b.mesh.nodes.size(); ++i) {
      const double d = glm::length(b.mesh.nodes[i] - glm::dvec3(0, L, 0));
      if (d < best) {
        best = d;
        w = b.results.displacement[i].z;
      }
    }
    return w;
  };
  size_t ties = 0;
  const double shell = run(true, 2.0, &ties);
  const double solid = run(false, 1.5, nullptr);
  std::printf("T-beam: shell %.5f (%zu nodes tied), tet10 %.5f\n", shell, ties,
              solid);
  CHECK(ties > 0);
  CHECK(shell == Approx(solid).epsilon(0.05));
}

// ---- Laminates (docs/simulation/README.md#laminates) ----------------------

namespace {

// Reddy's ply (Mechanics of Laminated Composite Plates and Shells, 2nd ed.,
// the material of his Navier tables): E1/E2 = 25, G12 = G13 = 0.5 E2, G23 =
// 0.2 E2, nu12 = 0.25; E2 = 10 GPa here.
PlyMaterial ReddyPly() {
  PlyMaterial p;
  p.name = "reddy";
  p.e2 = 10000.0;
  p.e1 = 25.0 * p.e2;
  p.g12 = p.g13 = 0.5 * p.e2;
  p.g23 = 0.2 * p.e2;
  p.nu12 = 0.25;
  p.density = 1.6e-9;
  return p;
}

Section CrossPly(double h, const glm::dvec3& ref = {1, 0, 0},
                 double turn = 0.0) {
  std::vector<Ply> plies;
  for (const double a : {0.0, 90.0, 90.0, 0.0})
    plies.push_back({0, h / 4.0, a + turn});
  return Section::Laminate({ReddyPly()}, plies, ref);
}

// The Navier series of first-order shear deformation theory for a
// simply supported (SS-1) specially orthotropic plate a x a under a uniform
// q: w at the middle, and the curvatures there (Reddy, ch. 6/7).
struct Navier {
  double w = 0.0, kx = 0.0, ky = 0.0;
};
Navier NavierPlate(const Section& s, double a, double q) {
  const double D11 = s.D[0], D12 = s.D[1], D22 = s.D[4], D66 = s.D[8];
  const double S55 = s.S[0], S44 = s.S[3];
  Navier out;
  for (int m = 1; m < 400; m += 2)
    for (int n = 1; n < 400; n += 2) {
      const double al = m * kPi / a, be = n * kPi / a;
      Eigen::Matrix3d K;
      K << S55 * al * al + S44 * be * be, S55 * al, S44 * be, S55 * al,
          D11 * al * al + D66 * be * be + S55, (D12 + D66) * al * be, S44 * be,
          (D12 + D66) * al * be, D66 * al * al + D22 * be * be + S44;
      const Eigen::Vector3d F(16.0 * q / (kPi * kPi * m * n), 0.0, 0.0);
      const Eigen::Vector3d x = K.fullPivLu().solve(F);
      // w = W sin sin, phi_x = X cos sin, phi_y = Y sin cos, at the middle.
      const double sm = std::sin(m * kPi / 2), sn = std::sin(n * kPi / 2);
      out.w += x(0) * sm * sn;
      out.kx += -al * x(1) * sm * sn; // d(phi_x)/dx
      out.ky += -be * x(2) * sm * sn;
    }
  return out;
}

} // namespace

TEST_CASE("laminate: classical laminate theory's ABD and the ply rotation",
          "[fem][shells]") {
  const PlyMaterial p = ReddyPly();
  const std::array<double, 9> q = PlyStiffness(p);
  const double nu21 = p.nu12 * p.e2 / p.e1, d = 1 - p.nu12 * nu21;
  CHECK(q[0] == Approx(p.e1 / d));
  CHECK(q[4] == Approx(p.e2 / d));
  CHECK(q[1] == Approx(p.nu12 * p.e2 / d));
  CHECK(q[8] == Approx(p.g12));
  // Turned 90 degrees the ply's axes swap; at 45 the textbook terms.
  const std::array<double, 9> q90 = PlyStiffnessAt(p, kPi / 2);
  CHECK(q90[0] == Approx(q[4]));
  CHECK(q90[4] == Approx(q[0]));
  CHECK(std::abs(q90[2]) < 1e-9 * q[0]);
  const std::array<double, 9> q45 = PlyStiffnessAt(p, kPi / 4);
  CHECK(q45[0] == Approx(0.25 * (q[0] + 2 * (q[1] + 2 * q[8]) + q[4])));
  CHECK(q45[2] == Approx(0.25 * (q[0] - q[4])));
  // [0/90/90/0], 1 mm: A = t/2 (Q0 + Q90), B = 0, D11 the 0s' outer
  // quarters (7/8 of t^3/12) and the 90s' inner (1/8).
  const Section s = CrossPly(1.0);
  CHECK(s.thicknessMm == Approx(1.0));
  CHECK(s.A[0] == Approx(0.5 * (q[0] + q[4])));
  for (double b : s.B)
    CHECK(std::abs(b) < 1e-12 * s.A[0]);
  CHECK(s.D[0] == Approx((7.0 * q[0] + q[4]) / 8.0 / 12.0));
  CHECK(s.D[4] == Approx((7.0 * q[4] + q[0]) / 8.0 / 12.0));
  CHECK(s.S[0] == Approx(5.0 / 6.0 * 0.5 * (p.g13 + p.g23)));
  CHECK(s.massPerArea == Approx(1.6e-9));
  // [0/90], unsymmetric: B11 = (Q90 - Q0) t^2 / 8.
  const Section u =
      Section::Laminate({p}, {{0, 0.5, 0.0}, {0, 0.5, 90.0}}, {1, 0, 0});
  CHECK(u.B[0] == Approx((q[4] - q[0]) / 8.0));
}

TEST_CASE("laminate: a ply's failure indices", "[fem][shells]") {
  PlyMaterial p = ReddyPly();
  p.strengths = true;
  p.xt = 1500, p.xc = 1200, p.yt = 50, p.yc = 250, p.s12 = 70;
  // Each strength alone reads 1 on both criteria.
  const struct {
    double s1, s2, t12;
    const char* mode;
  } at[] = {{1500, 0, 0, "fibre_tension"}, {-1200, 0, 0, "fibre_compression"},
            {0, 50, 0, "matrix_tension"},  {0, -250, 0, "matrix_compression"},
            {0, 0, 70, "shear"},           {0, 0, -70, "shear"}};
  for (const auto& c : at) {
    const PlyFailure f = PlyFailureOf(p, c.s1, c.s2, c.t12);
    CHECK(f.maxStress == Approx(1.0));
    CHECK(std::string(f.mode) == c.mode);
    CHECK(f.tsaiWu == Approx(1.0));
    // Half the stress: max stress halves; Tsai-Wu's index is the inverse
    // of the strength ratio, so it halves too.
    const PlyFailure h = PlyFailureOf(p, c.s1 / 2, c.s2 / 2, c.t12 / 2);
    CHECK(h.maxStress == Approx(0.5));
    CHECK(h.tsaiWu == Approx(0.5));
  }
  // Combined, by hand: s1 = 600, s2 = 20, t12 = 30.
  const double F1 = 1 / 1500.0 - 1 / 1200.0, F2 = 1 / 50.0 - 1 / 250.0;
  const double F11 = 1 / (1500.0 * 1200), F22 = 1 / (50.0 * 250);
  const double F66 = 1 / (70.0 * 70), F12 = -0.5 * std::sqrt(F11 * F22);
  const double a = F11 * 360000 + F22 * 400 + F66 * 900 + 2 * F12 * 12000;
  const double b = F1 * 600 + F2 * 20;
  const double R = (-b + std::sqrt(b * b + 4 * a)) / (2 * a);
  const PlyFailure f = PlyFailureOf(p, 600, 20, 30);
  CHECK(f.tsaiWu == Approx(1.0 / R));
  CHECK(f.maxStress == Approx(30.0 / 70.0));
  CHECK(std::string(f.mode) == "shear");
  // No strengths, no index.
  CHECK(PlyFailureOf(ReddyPly(), 600, 20, 30).tsaiWu == 0.0);
}

TEST_CASE("laminate: a [0/90]s plate under pressure against Navier",
          "[fem][shells]") {
  // Simply supported (SS-1: w and the edge's tangential rotation held),
  // a/h = 100 and 10, uniform q, on a structured mesh: the middle's
  // deflection and the bottom ply's stresses against the series.
  const double a = 100.0, q = 0.01;
  for (const double h : {1.0, 10.0}) {
    // The plies' axes from a reference direction the mesh does not follow:
    // the plate turned 30 degrees in its plane and the layup with it.
    for (const double turn : {0.0, 30.0, -1.0}) {
      // -1: unturned, the edges' tangential rotations held too (SS-1 as
      // Navier's series assumes it, a hard support).
      const bool hard = turn < 0.0;
      const double c = hard ? 1.0 : std::cos(turn * kPi / 180),
                   s = hard ? 0.0 : std::sin(turn * kPi / 180);
      const Section sec = CrossPly(h, {c, s, 0.0});
      // The hard support on a finer mesh: what is left of the error is the
      // mesh's (+0.69 % at 32 a side, a/h 100).
      const int n = hard ? 64 : 32;
      Grid g = MakeGrid(
          n, n,
          [&](double u, double v) {
            const double x = a * u, y = a * v;
            return glm::dvec3(c * x - s * y, s * x + c * y, 0.0);
          },
          sec);
      std::vector<Hold> holds;
      for (int j = 0; j <= n; ++j)
        for (int i = 0; i <= n; ++i) {
          if (i != 0 && j != 0 && i != n && j != n)
            continue;
          // Across the plate; the edge's tangential rotation is left free
          // (a soft support), which at these a/h moves the middle by
          // under the tolerance.
          Hold hd = HoldOf(g.Node(i, j), {2});
          if (hard && (i == 0 || i == n))
            hd.dof[3] = true;
          if (hard && (j == 0 || j == n))
            hd.dof[4] = true;
          holds.push_back(hd);
        }
      holds.push_back(HoldOf(g.Node(0, 0), {0, 1, 5}));
      holds.push_back(HoldOf(g.Node(n, 0), {1}));
      Case cs;
      for (size_t e = 0; e < g.model.tris.size(); ++e)
        cs.pressure.push_back({int(e), q});
      const auto r = Solve(g.model, holds, cs);
      const double w = -r[0].u[g.Node(n / 2, n / 2)][2];
      const Navier nv = NavierPlate(sec, a, q);
      std::printf("[0/90]s a/h %.0f turned %.0f%s: w %.6g, Navier %.6g "
                  "(%+.2f %%)\n",
                  a / h, hard ? 0.0 : turn, hard ? " hard" : "", w, nv.w,
                  100 * (w / nv.w - 1));
      CHECK(w == Approx(nv.w).epsilon(hard ? 0.005 : h > 1.0 ? 0.03 : 0.015));
      // The bottom 0 ply's fibre stress peaks at the middle: Q z k, the
      // series' w along the load (-z), so its curvatures turned over.
      const std::array<double, 9> q0 = PlyStiffness(ReddyPly());
      const double z = -0.5 * h;
      const double s1 = -(q0[0] * z * nv.kx + q0[1] * z * nv.ky);
      REQUIRE(r[0].plies.size() == 1);
      REQUIRE(r[0].plies[0].size() == 4);
      const auto& pk = r[0].plies[0][0];
      std::printf("  bottom ply sigma1 %.5g, Navier %.5g (%+.2f %%)\n",
                  pk.sigma1Max, s1, 100 * (pk.sigma1Max / s1 - 1));
      CHECK(pk.sigma1Max == Approx(s1).epsilon(0.04));
      // Symmetric: the top 0 ply in compression as much.
      CHECK(-r[0].plies[0][3].sigma1Min == Approx(pk.sigma1Max).epsilon(1e-6));
    }
  }
}

// A sandwich's core carries its shear (docs/simulation/README.md
// #sandwich-cores): a cantilever strip of two thin faces on a soft core
// against Allen's sandwich beam, P L^3 / 3D + P L / S with S = G_c d^2 / c
// -- whose second term, a third of the tip's motion here, a section
// without core shear misses.
TEST_CASE("laminate: a sandwich's core shear against Allen's beam",
          "[fem][shells]") {
  const double L = 200.0, b = 20.0, tf = 0.5, c = 10.0, Ef = 60000.0, Gc = 30.0;
  PlyMaterial face;
  face.name = "face";
  face.e1 = face.e2 = Ef;
  face.g12 = face.g13 = face.g23 = 0.5 * Ef;
  face.nu12 = 0.0;
  PlyMaterial core;
  core.name = "core";
  core.e1 = core.e2 = 1.0;
  core.g12 = 0.5;
  core.g13 = core.g23 = Gc;
  core.nu12 = 0.0;
  const auto section = [&](bool marked) {
    std::vector<Ply> plies = {
        {0, tf, 0.0, false}, {1, c, 0.0, marked}, {0, tf, 0.0, false}};
    return Section::Laminate({face, core}, plies, {1, 0, 0});
  };
  const Section sandwich = section(true);
  const double d = c + tf; // between the faces' centroids
  CHECK(sandwich.S[0] == Approx(Gc * d * d / c));
  CHECK(sandwich.S[3] == Approx(Gc * d * d / c));
  const double D = sandwich.D[0];
  CHECK(D == Approx(Ef * 2.0 *
                    (std::pow(0.5 * c + tf, 3) - std::pow(0.5 * c, 3)) / 3.0)
                 .epsilon(1e-3)); // the core's own 1 MPa is noise

  const auto tip = [&](const Section& sec) {
    Grid g = MakeGrid(
        80, 8, [&](double u, double v) { return glm::dvec3(L * u, b * v, 0); },
        sec);
    std::vector<Hold> holds;
    for (int j = 0; j <= g.nv; ++j)
      holds.push_back(HoldOf(g.Node(0, j), {0, 1, 2, 3, 4, 5}));
    Case cs;
    for (int j = 0; j < g.nv; ++j) {
      EdgeLoad e{g.Node(g.nu, j), g.Node(g.nu, j + 1), glm::dvec3(0.0)};
      e.forcePerMm[2] = 1.0 / b; // 1 N in all
      cs.edges.push_back(e);
    }
    const auto r = Solve(g.model, holds, cs);
    double s = 0.0;
    for (int j = 0; j <= g.nv; ++j)
      s += r[0].u[g.Node(g.nu, j)][2];
    return s / (g.nv + 1);
  };
  const double bending = L * L * L / (3.0 * D * b);
  const double shear = L / (Gc * d * d / c * b);
  const double got = tip(sandwich);
  std::printf("sandwich: tip %.6g, Allen %.6g (bending %.6g + shear %.6g)\n",
              got, bending + shear, bending, shear);
  CHECK(got == Approx(bending + shear).epsilon(0.02));
  // Unmarked, the faces' 5/6 makes it near-rigid in shear: the core's
  // share of the motion is lost.
  CHECK(tip(section(false)) < bending + 0.2 * shear);
}

TEST_CASE("laminate: a core lies between two faces, once", "[fem][shells]") {
  fem::Layup l;
  fem::PlyMaterialSpec m;
  m.name = "m";
  m.e1Gpa = m.e2Gpa = 10.0;
  m.g12Gpa = m.g13Gpa = m.g23Gpa = 4.0;
  m.nu12 = 0.3;
  m.densityKgM3 = 1500.0;
  l.materials = {m};
  l.plies = {
      {"m", 1.0, 0.0, false}, {"m", 5.0, 0.0, true}, {"m", 1.0, 0.0, false}};
  CHECK(fem::LayupRefusal(l).empty());
  l.plies[0].core = true;
  CHECK(fem::LayupRefusal(l).find("bottom") != std::string::npos);
  l.plies[0].core = false;
  l.plies[2].core = true;
  CHECK(fem::LayupRefusal(l).find("one core") != std::string::npos);
}

// A sandwich beam in three-point bending (docs/simulation/README.md
// #a-cores-strength): simply supported over L, a line load P at mid-span.
// Each half carries V = P/2, so the core's shear stress is V / (b d) and it
// fails at P = 2 tau b d (Allen); the top face at mid-span is pressed by
// M = P L / 4 and wrinkles at 0.5 (E_f E_c G_c)^(1/3) (Hoff and Mautner).
// The model's indices at a reference load name the failure loads.
TEST_CASE("sandwich: core shear and face wrinkling in three-point bending",
          "[fem][shells]") {
  const double L = 300.0, b = 20.0, tf = 0.5, c = 10.0, Ef = 60000.0, Gc = 30.0,
               Ec = 100.0, tauL = 1.2, tauW = 0.8;
  PlyMaterial face;
  face.name = "face";
  face.e1 = face.e2 = Ef;
  face.g12 = face.g13 = face.g23 = 0.5 * Ef;
  face.nu12 = 0.0;
  PlyMaterial core;
  core.name = "core";
  core.e1 = core.e2 = 1.0;
  core.g12 = 0.5;
  core.g13 = core.g23 = Gc;
  core.nu12 = 0.0;
  core.coreStrengths = true;
  core.tauL = tauL;
  core.tauW = tauW;
  core.e3 = Ec;
  // The core's ribbon (its 1 axis) along the span, then across it.
  const auto run = [&](double coreAngle,
                       const PlyMaterial& cm) -> fem::SandwichPeak {
    const std::vector<Ply> plies = {
        {0, tf, 0.0, false}, {1, c, coreAngle, true}, {0, tf, 0.0, false}};
    Grid g = MakeGrid(
        120, 8, [&](double u, double v) { return glm::dvec3(L * u, b * v, 0); },
        Section::Laminate({face, cm}, plies, {1, 0, 0}));
    std::vector<Hold> holds;
    for (int j = 0; j <= g.nv; ++j) {
      holds.push_back(HoldOf(g.Node(0, j), {2}));
      holds.push_back(HoldOf(g.Node(g.nu, j), {2}));
    }
    holds.push_back(HoldOf(g.Node(0, 0), {0, 1}));
    holds.push_back(HoldOf(g.Node(g.nu, 0), {1}));
    Case cs;
    for (int j = 0; j < g.nv; ++j) {
      EdgeLoad e{g.Node(g.nu / 2, j), g.Node(g.nu / 2, j + 1), glm::dvec3(0.0)};
      e.forcePerMm[2] = -1.0 / b; // P = 1 N
      cs.edges.push_back(e);
    }
    const auto r = Solve(g.model, holds, cs);
    REQUIRE(r[0].sandwich.size() == 1);
    REQUIRE(r[0].sandwich[0].has_value());
    return *r[0].sandwich[0];
  };
  const double d = c + tf;
  const fem::SandwichPeak along = run(0.0, core);
  CHECK(along.corePly == 1);
  CHECK(along.leverMm == Approx(d));
  REQUIRE(along.shearRead);
  const double shearAllen = 2.0 * tauL * b * d;
  std::printf("sandwich core shear: fails at %.6g N, Allen %.6g N\n",
              1.0 / along.shearIndex, shearAllen);
  CHECK(1.0 / along.shearIndex == Approx(shearAllen).epsilon(0.03));
  CHECK(along.tauLMax == Approx(0.5 / (b * d)).epsilon(0.03));
  CHECK(along.tauWMax < 0.05 * along.tauLMax);
  // Turned 90 degrees the span's shear is across the ribbon: W's strength.
  const fem::SandwichPeak across = run(90.0, core);
  REQUIRE(across.shearRead);
  CHECK(1.0 / across.shearIndex == Approx(2.0 * tauW * b * d).epsilon(0.03));

  // Wrinkling: the top face's outer fibre at mid-span, M / D through the
  // section's own bending stiffness (the faces' centroids are d apart, its
  // outer fibre c/2 + tf from the middle).
  REQUIRE(along.wrinklingRead);
  CHECK(along.wrinklingPly == 2); // the top face
  const Section sec = Section::Laminate(
      {face, core},
      {{0, tf, 0.0, false}, {1, c, 0.0, true}, {0, tf, 0.0, false}}, {1, 0, 0});
  const double critical = 0.5 * std::cbrt(Ef * Ec * Gc);
  const double perNewton = (L / 4.0 / b) / sec.D[0] * Ef * (0.5 * c + tf);
  std::printf("sandwich wrinkling: at %.6g N, Hoff-Mautner %.6g N\n",
              1.0 / along.wrinkling, critical / perNewton);
  CHECK(1.0 / along.wrinkling == Approx(critical / perNewton).epsilon(0.03));

  // A core that states no strength is not read as one of zero: no index.
  PlyMaterial bare = core;
  bare.coreStrengths = false;
  bare.tauL = bare.tauW = 0.0;
  bare.e3 = 0.0;
  const fem::SandwichPeak unread = run(0.0, bare);
  CHECK_FALSE(unread.shearRead);
  CHECK(unread.shearIndex == 0.0);
  CHECK(unread.shearElement == -1);
  CHECK_FALSE(unread.wrinklingRead);
  // ... its shear stress is still the section's.
  CHECK(unread.tauLMax == Approx(along.tauLMax).epsilon(1e-6));
}

TEST_CASE("laminate: a core's strength is a core's, stated whole",
          "[fem][shells]") {
  fem::Layup l;
  fem::PlyMaterialSpec face;
  face.name = "face";
  face.e1Gpa = face.e2Gpa = 60.0;
  face.g12Gpa = face.g13Gpa = face.g23Gpa = 5.0;
  face.nu12 = 0.1;
  face.densityKgM3 = 1600.0;
  fem::PlyMaterialSpec core = face;
  core.name = "core";
  core.e1Gpa = core.e2Gpa = 0.001;
  core.g12Gpa = 0.0005;
  core.g13Gpa = core.g23Gpa = 0.03;
  core.nu12 = 0.0;
  core.densityKgM3 = 50.0;
  core.coreStrengths = true;
  core.tauLMpa = 1.2;
  core.tauWMpa = 0.8;
  core.e3Gpa = 0.1;
  l.materials = {face, core};
  l.plies = {{"face", 0.5, 0.0, false},
             {"core", 10.0, 0.0, true},
             {"face", 0.5, 0.0, false}};
  CHECK(fem::LayupRefusal(l).empty());
  l.materials[1].tauWMpa = 0.0;
  CHECK(fem::LayupRefusal(l).find("shear strength") != std::string::npos);
  l.materials[1].tauWMpa = 0.8;
  l.materials[1].e3Gpa = -1.0;
  CHECK(fem::LayupRefusal(l).find("e3_gpa") != std::string::npos);
  l.materials[1].e3Gpa = 0.1;
  // On a material no core ply names, it would be read nowhere.
  l.materials[0].coreStrengths = true;
  l.materials[0].tauLMpa = l.materials[0].tauWMpa = 5.0;
  CHECK(fem::LayupRefusal(l).find("no core ply names it") != std::string::npos);

  // The JSON: two of a honeycomb, one of a foam, never a mix or a half.
  const auto read = [](const std::string& core) {
    return nlohmann::json::parse(
        R"({"reference_direction": [1, 0, 0], "materials": {
          "face": {"e1_gpa": 60, "e2_gpa": 60, "g12_gpa": 5, "nu12": 0.1,
                   "g13_gpa": 5, "g23_gpa": 5, "density_kg_m3": 1600},
          "core": {"e1_gpa": 0.001, "e2_gpa": 0.001, "g12_gpa": 0.0005,
                   "nu12": 0, "g13_gpa": 0.03, "g23_gpa": 0.03,
                   "density_kg_m3": 50)" +
        core + R"(}},
          "plies": [{"material": "face", "thickness_mm": 0.5, "angle_deg": 0},
                    {"material": "core", "thickness_mm": 10, "angle_deg": 0,
                     "core": true},
                    {"material": "face", "thickness_mm": 0.5, "angle_deg": 0}]})");
  };
  // The materials come back in the object's (name) order.
  const auto named = [](const fem::Layup& l, const std::string& name) {
    for (const fem::PlyMaterialSpec& m : l.materials)
      if (m.name == name)
        return m;
    FAIL("no material " << name);
    return fem::PlyMaterialSpec{};
  };
  const fem::Layup foam =
      DocumentIO::LayupFromJson(read(R"(, "tau_mpa": 0.9)"), "test");
  CHECK(named(foam, "core").coreStrengths);
  CHECK(named(foam, "core").tauLMpa == 0.9);
  CHECK(named(foam, "core").tauWMpa == 0.9);
  CHECK_FALSE(named(foam, "face").coreStrengths);
  CHECK(DocumentIO::LayupToJson(foam)["materials"]["core"]["tau_mpa"] == 0.9);
  const fem::Layup comb = DocumentIO::LayupFromJson(
      read(R"(, "tau_l_mpa": 1.2, "tau_w_mpa": 0.8, "e3_gpa": 0.1)"), "test");
  CHECK(named(comb, "core").tauWMpa == 0.8);
  CHECK(named(comb, "core").e3Gpa == 0.1);
  CHECK(DocumentIO::LayupFromJson(DocumentIO::LayupToJson(comb), "again") ==
        comb);
  CHECK_THROWS_WITH(
      DocumentIO::LayupFromJson(read(R"(, "tau_l_mpa": 1.2)"), "test"),
      Catch::Matchers::ContainsSubstring("come together"));
  CHECK_THROWS_WITH(DocumentIO::LayupFromJson(
                        read(R"(, "tau_mpa": 1, "tau_l_mpa": 1.2)"), "test"),
                    Catch::Matchers::ContainsSubstring("not both"));
}

// A shell tied to a solid in a modal study (docs/simulation/README.md
// #a-shell-tied-to-a-solid): a cantilever strip carrying a heavy tet10
// tied to its tip rings as Rayleigh's beam with a tip mass,
// f = (1/2 pi) sqrt(3 E I / L^3 / (M + 33/140 m)).
TEST_CASE("shell: a tied solid's mass rings with the shell", "[fem][shells]") {
#ifndef HAVE_SPECTRA
  SKIP("built without Spectra: no modal solve");
#endif
  const double L = 100.0, b = 10.0, t = 1.0, E = 200000.0, rho = 7.85e-9;
  Grid g = MakeGrid(
      40, 4, [&](double u, double v) { return glm::dvec3(L * u, b * v, 0.0); },
      Section::Isotropic(Mat(E, 0.0, rho), t));
  Model& m = g.model;
  const int tip = g.Node(g.nu, g.nv / 2);
  const double beam = rho * L * b * t; // t
  const double M = 10.0 * beam;        // the solid's mass
  const double h = 2.0;                // its size
  const double rhoTip = M / (h * h * h / 6.0);
  m.solid.firstNode = static_cast<int>(m.nodes.size());
  m.solid.materials = {Mat(E, 0.3, rhoTip)};
  const glm::dvec3 c0 = m.nodes[tip] - glm::dvec3(0.25 * h);
  const glm::dvec3 corner[4] = {c0, c0 + glm::dvec3(h, 0, 0),
                                c0 + glm::dvec3(0, h, 0),
                                c0 + glm::dvec3(0, 0, h)};
  const int edge[6][2] = {{0, 1}, {1, 2}, {2, 0}, {0, 3}, {1, 3}, {2, 3}};
  std::array<int, 10> tet{};
  for (int k = 0; k < 10; ++k) {
    tet[k] = static_cast<int>(m.nodes.size());
    m.nodes.push_back(
        k < 4 ? corner[k]
              : 0.5 * (corner[edge[k - 4][0]] + corner[edge[k - 4][1]]));
    m.normals.push_back(glm::dvec3(0, 0, 1));
    m.ties.push_back({tet[k], tip});
  }
  m.solid.tets = {tet};
  m.solid.tetMaterial = {0};
  std::vector<Hold> holds;
  for (int j = 0; j <= g.nv; ++j)
    holds.push_back(HoldOf(g.Node(0, j), {0, 1, 2, 3, 4, 5}));
  std::string err;
  double mass = 0.0;
  const auto modes = SolveModes(m, holds, 2, &err, {}, &mass);
  INFO(err);
  REQUIRE(modes);
  const double I = b * t * t * t / 12.0;
  const double f =
      std::sqrt(3.0 * E * I / (L * L * L) / (M + 33.0 / 140.0 * beam)) /
      (2.0 * kPi);
  std::printf("tied tip mass: %.3f Hz (Rayleigh %.3f)\n",
              (*modes)[0].frequencyHz, f);
  CHECK((*modes)[0].frequencyHz == Approx(f).epsilon(0.02));
  CHECK(mass == Approx((beam + M) * 1000.0).epsilon(1e-6));
}

// A laid-up body weighs its plies (docs/simulation/README.md#laid-up-mass):
// a 10 mm sandwich panel modelled as a solid of its skin's CFRP weighs its
// two 0.5 mm skins and its 9 mm honeycomb, which is what the BOM counts.
TEST_CASE("laminate: a laid-up body weighs its plies, not its solid",
          "[fem][shells][mass]") {
  Document doc;
  doc.AddFeature(std::make_unique<BoxFeature>("Panel", glm::dvec3(0.0), 100.0,
                                              100.0, 10.0));
  REQUIRE(doc.Regenerate());
  REQUIRE(doc.GetBodies().size() == 1);
  const auto ply = [](const char* name, double rho, double e) {
    fem::PlyMaterialSpec m;
    m.name = name;
    m.e1Gpa = m.e2Gpa = e;
    m.g12Gpa = m.g13Gpa = m.g23Gpa = 0.4 * e;
    m.nu12 = 0.1;
    m.densityKgM3 = rho;
    return m;
  };
  fem::ShellRegion r;
  r.body = doc.GetBodies()[0].name;
  r.layup.materials = {ply("skin", 1550.0, 60.0), ply("core", 48.0, 0.1)};
  r.layup.plies = {{"skin", 0.5, 0.0, false},
                   {"core", 9.0, 0.0, true},
                   {"skin", 0.5, 0.0, false}};
  fem::SimGeometry g;
  g.shells = {r};
  std::vector<fem::LaidUpMass> out;
  std::string err;
  const bool ok = fem::LaidUpMasses(doc, g, {1550.0}, out, &err);
  INFO(err);
  REQUIRE(ok);
  REQUIRE(out.size() == 1);
  // 100 x 100 mm of (2 x 0.5 mm x 1550 + 9 mm x 48) kg/m^3 = 19.82 g; the
  // solid would be 155 g.
  CHECK(out[0].massG ==
        Approx(1e4 * (2 * 0.5 * 1550.0 + 9.0 * 48.0) * 1e-6).epsilon(1e-3));
  CHECK(out[0].laminateAreaMm2 == Approx(1e4).epsilon(1e-6));
  // No layup, nothing laid up: the body is weighed solid.
  g.shells[0].layup = {};
  g.shells[0].thickness = ExprValue(10.0);
  REQUIRE(fem::LaidUpMasses(doc, g, {1550.0}, out, &err));
  CHECK(out.empty());
}
