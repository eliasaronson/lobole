// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/fem/FemShell.h"
#include "core/fem/FemMemory.h"

#include "core/Angles.h"
#include "core/fem/FemSolverInternal.h" // a tied tet10's mass

#include <numbers>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <numeric>

#ifdef HAVE_FEM_SOLVER
#include <Eigen/Dense>
#include <Eigen/OrderingMethods>
#include <Eigen/Sparse>
#include <Eigen/SparseCholesky>
#endif
#ifdef HAVE_SPECTRA
#include <Spectra/MatOp/SparseSymMatProd.h>
#include <Spectra/SymGEigsShiftSolver.h>
#endif

namespace fem::shell {

namespace {

// The shear stabilisation of Lyly, Stenberg and Vihinen (Comput. Mech. 1993):
// the transverse shear stiffness scaled by t^2 / (t^2 + alpha h^2), h the
// element's longest edge. A thick element keeps its shear; a thin one's
// shear energy becomes a penalty that converges with the mesh instead of
// locking it.
constexpr double kShearStabilisation = 0.1;
// The drilling penalty: alpha G t A (omega_mean - theta_membrane)^2, which
// holds the one motion Allman's membrane leaves free (every corner turning
// alike with no displacement) and ties a corner's drilling rotation to the
// membrane's, which is what a neighbour out of the element's plane bends
// with. Measured (tests/test_fem_shell.cpp): flat plates, the
// Scordelis-Lo roof, the pinched cylinder and the hemisphere move under
// 0.3 % between 1e-3 and 1; the twisted beam, all warped facets, is 14 %
// flexible at 1e-3 and within 0.7 % of MacNeal and Harder from 0.1.
constexpr double kDrillPenalty = 0.1;

using M3 = std::array<double, 9>;

M3 PlaneStress(double e, double nu) {
  const double c = e / (1.0 - nu * nu);
  return {c, c * nu, 0.0, c * nu, c, 0.0, 0.0, 0.0, c * (1.0 - nu) / 2.0};
}

// An element in its own axes: the corners' local coordinates, the frame
// (rows e1, e2, e3: local = R world) and the corner order that makes the
// frame's normal agree with the model's normals.
struct Frame {
  std::array<int, 3> order{0, 1, 2}; // local corner k is the element's order[k]
  double x[3]{}, y[3]{};
  glm::dvec3 e1{0.0}, e2{0.0}, e3{0.0};
  double area = 0.0;
  double longest = 0.0;
  // A laminate's: the angle of its reference direction, projected onto the
  // element, from e1 about e3; `square` when the direction is within 6
  // degrees of the element's normal and has no direction in it to give.
  double phi = 0.0;
  bool square = false;
};

bool FrameOf(const Model& m, int e, Frame& f) {
  const std::array<int, 3>& t = m.tris[e];
  glm::dvec3 p[3] = {m.nodes[t[0]], m.nodes[t[1]], m.nodes[t[2]]};
  glm::dvec3 n = glm::cross(p[1] - p[0], p[2] - p[0]);
  glm::dvec3 hint(0.0);
  if (!m.normals.empty())
    hint = m.normals[t[0]] + m.normals[t[1]] + m.normals[t[2]];
  if (glm::dot(n, hint) < 0.0) {
    f.order = {0, 2, 1};
    std::swap(p[1], p[2]);
    n = -n;
  }
  const double twiceArea = glm::length(n);
  const double l01 = glm::length(p[1] - p[0]);
  if (!(twiceArea > 0.0) || !(l01 > 0.0))
    return false;
  f.e3 = n / twiceArea;
  f.e1 = (p[1] - p[0]) / l01;
  f.e2 = glm::cross(f.e3, f.e1);
  for (int k = 0; k < 3; ++k) {
    f.x[k] = glm::dot(p[k] - p[0], f.e1);
    f.y[k] = glm::dot(p[k] - p[0], f.e2);
  }
  f.area = 0.5 * twiceArea;
  f.longest =
      std::max({l01, glm::length(p[2] - p[1]), glm::length(p[0] - p[2])});
  const int si = m.triSection.empty() ? 0 : m.triSection[e];
  if (si >= 0 && si < static_cast<int>(m.sections.size()) &&
      m.sections[si].Layered()) {
    const glm::dvec3 r = m.sections[si].reference;
    const glm::dvec3 rp = r - glm::dot(r, f.e3) * f.e3;
    f.square = glm::length(rp) < 0.1 * glm::length(r);
    f.phi = std::atan2(glm::dot(rp, f.e2), glm::dot(rp, f.e1));
  }
  // A sliver the frame cannot carry: its area under a millionth of its
  // longest edge squared.
  return f.area > 1e-9 * f.longest * f.longest;
}

const Section& SectionOf(const Model& m, int e) {
  const int s = m.triSection.empty() ? 0 : m.triSection[e];
  return m.sections[s];
}

// The element's strain operators at area coordinates L, on its local DOF
// (corner-major, six a corner: u v w rx ry rz in its own axes).
struct Ops {
  double bm[3][18]{}; // membrane strain exx, eyy, gxy
  double th[18]{};    // the membrane's own rotation, (dv/dx - du/dy) / 2
};

// Allman's membrane: the quadratic (LST) field whose midside displacements
// the corner rotations set, u_m = (u_i + u_j)/2 + (w_j - w_i)/8 (y_j - y_i,
// x_i - x_j) on the edge from corner i to corner j.
void MembraneAt(const Frame& f, const double L[3], Ops& o) {
  const double b[3] = {f.y[1] - f.y[2], f.y[2] - f.y[0], f.y[0] - f.y[1]};
  const double c[3] = {f.x[2] - f.x[1], f.x[0] - f.x[2], f.x[1] - f.x[0]};
  const double inv = 1.0 / (2.0 * f.area);
  // dN/dx, dN/dy of the six LST functions: corners, then edges 01, 12, 20.
  double dx[6], dy[6];
  for (int i = 0; i < 3; ++i) {
    dx[i] = (4.0 * L[i] - 1.0) * b[i] * inv;
    dy[i] = (4.0 * L[i] - 1.0) * c[i] * inv;
  }
  const int ei[3] = {0, 1, 2}, ej[3] = {1, 2, 0};
  for (int k = 0; k < 3; ++k) {
    const int i = ei[k], j = ej[k];
    dx[3 + k] = 4.0 * (L[j] * b[i] + L[i] * b[j]) * inv;
    dy[3 + k] = 4.0 * (L[j] * c[i] + L[i] * c[j]) * inv;
  }
  // Each LST node's (u, v) on the corner DOF: coefficient rows.
  for (int n = 0; n < 6; ++n) {
    // (dof, coefficient) pairs for u and for v of LST node n.
    std::array<std::pair<int, double>, 4> cu{}, cv{};
    int nu = 0, nv = 0;
    if (n < 3) {
      cu[nu++] = {6 * n + 0, 1.0};
      cv[nv++] = {6 * n + 1, 1.0};
    } else {
      const int i = ei[n - 3], j = ej[n - 3];
      const double dyij = f.y[j] - f.y[i], dxij = f.x[j] - f.x[i];
      cu[nu++] = {6 * i + 0, 0.5};
      cu[nu++] = {6 * j + 0, 0.5};
      cu[nu++] = {6 * j + 5, dyij / 8.0};
      cu[nu++] = {6 * i + 5, -dyij / 8.0};
      cv[nv++] = {6 * i + 1, 0.5};
      cv[nv++] = {6 * j + 1, 0.5};
      cv[nv++] = {6 * j + 5, -dxij / 8.0};
      cv[nv++] = {6 * i + 5, dxij / 8.0};
    }
    for (int q = 0; q < nu; ++q) {
      const auto [d, a] = cu[q];
      o.bm[0][d] += dx[n] * a;
      o.bm[2][d] += dy[n] * a;
      o.th[d] -= 0.5 * dy[n] * a;
    }
    for (int q = 0; q < nv; ++q) {
      const auto [d, a] = cv[q];
      o.bm[1][d] += dy[n] * a;
      o.bm[2][d] += dx[n] * a;
      o.th[d] += 0.5 * dx[n] * a;
    }
  }
}

// The curvature (kxx, kyy, 2kxy), constant: beta_x = ry, beta_y = -rx.
void CurvatureOf(const Frame& f, double bk[3][18]) {
  const double b[3] = {f.y[1] - f.y[2], f.y[2] - f.y[0], f.y[0] - f.y[1]};
  const double c[3] = {f.x[2] - f.x[1], f.x[0] - f.x[2], f.x[1] - f.x[0]};
  const double inv = 1.0 / (2.0 * f.area);
  for (int r = 0; r < 3; ++r)
    for (int d = 0; d < 18; ++d)
      bk[r][d] = 0.0;
  for (int i = 0; i < 3; ++i) {
    bk[0][6 * i + 4] = b[i] * inv;
    bk[1][6 * i + 3] = -c[i] * inv;
    bk[2][6 * i + 4] = c[i] * inv;
    bk[2][6 * i + 3] = -b[i] * inv;
  }
}

// MITC3's transverse shear at natural coordinates (r, s) = (L1, L2) (corner
// 0 at the origin): the covariant shears tied at the edge midpoints, the
// field e_r = e_r(A) + c s, e_s = e_s(B) - c r whose tangential shear along
// each edge is the compatible one at its middle (Lee & Bathe, Comput.
// Struct. 82 (2004) 945).
void ShearAt(const Frame& f, double r, double s, double bs[2][18]) {
  const double gr[2] = {f.x[1] - f.x[0], f.y[1] - f.y[0]};
  const double gs[2] = {f.x[2] - f.x[0], f.y[2] - f.y[0]};
  // A covariant shear e_g = dw/dg + beta . g with beta the mean of corners
  // i, j: w from corner 0 to `to`.
  const auto tied = [&](const double g[2], int to, int i, int j,
                        double out[18]) {
    for (int d = 0; d < 18; ++d)
      out[d] = 0.0;
    out[6 * 0 + 2] -= 1.0;
    out[6 * to + 2] += 1.0;
    for (const int k : {i, j}) {
      out[6 * k + 4] += 0.5 * g[0];  // beta_x = ry
      out[6 * k + 3] += -0.5 * g[1]; // beta_y = -rx
    }
  };
  double erA[18], esB[18], erC[18], esC[18];
  tied(gr, 1, 0, 1, erA);
  tied(gs, 2, 0, 2, esB);
  tied(gr, 1, 1, 2, erC);
  tied(gs, 2, 1, 2, esC);
  double er[18], es[18];
  for (int d = 0; d < 18; ++d) {
    const double cc = (esB[d] - erA[d]) - (esC[d] - erC[d]);
    er[d] = erA[d] + cc * s;
    es[d] = esB[d] - cc * r;
  }
  // [e_r; e_s] = J gamma, J's rows g_r and g_s.
  const double det = gr[0] * gs[1] - gr[1] * gs[0];
  const double ji[2][2] = {{gs[1] / det, -gr[1] / det},
                           {-gs[0] / det, gr[0] / det}};
  for (int d = 0; d < 18; ++d) {
    bs[0][d] = ji[0][0] * er[d] + ji[0][1] * es[d];
    bs[1][d] = ji[1][0] * er[d] + ji[1][1] * es[d];
  }
}

// A laminate's A, B, D and S in an element's axes: each ply's stiffness
// turned by its angle plus the element's `phi`, summed through the
// thickness (z from the mid-surface).
struct Stiffness {
  double thicknessMm = 0.0;
  std::array<double, 9> A{}, B{}, D{};
  std::array<double, 4> S{};
};

// A sandwich's core ply and the lever between its faces' centroids (Allen):
// {-1, 0} without a core, or with a face missing (refused upstream).
struct CoreLever {
  int core = -1;
  double d = 0.0, thickness = 0.0;
};

CoreLever CoreLeverOf(const Section& sec) {
  CoreLever out;
  for (size_t i = 0; i < sec.plies.size(); ++i)
    if (sec.plies[i].core)
      out.core = static_cast<int>(i);
  if (out.core < 0)
    return out;
  double total = 0.0;
  for (const Ply& p : sec.plies)
    total += p.thicknessMm;
  double z = -0.5 * total, below = 0.0, belowZ = 0.0, above = 0.0, aboveZ = 0.0;
  for (size_t i = 0; i < sec.plies.size(); ++i) {
    const double t = sec.plies[i].thicknessMm, mid = z + 0.5 * t;
    if (static_cast<int>(i) < out.core) {
      below += t;
      belowZ += t * mid;
    } else if (static_cast<int>(i) > out.core) {
      above += t;
      aboveZ += t * mid;
    } else {
      out.thickness = t;
    }
    z += t;
  }
  if (below > 0.0 && above > 0.0 && out.thickness > 0.0)
    out.d = aboveZ / above - belowZ / below;
  else
    out.core = -1;
  return out;
}

Stiffness LaminateAt(const Section& sec, double phi) {
  Stiffness k;
  double total = 0.0;
  for (const Ply& p : sec.plies)
    total += p.thicknessMm;
  k.thicknessMm = total;
  double z0 = -0.5 * total;
  for (const Ply& p : sec.plies) {
    const PlyMaterial& pm = sec.plyMaterials[p.material];
    const double th = angles::ToRadians(p.angleDeg) + phi;
    const std::array<double, 9> q = PlyStiffnessAt(pm, th);
    const double z1 = z0 + p.thicknessMm;
    const double d1 = z1 - z0, d2 = 0.5 * (z1 * z1 - z0 * z0),
                 d3 = (z1 * z1 * z1 - z0 * z0 * z0) / 3.0;
    for (int i = 0; i < 9; ++i) {
      k.A[i] += q[i] * d1;
      k.B[i] += q[i] * d2;
      k.D[i] += q[i] * d3;
    }
    // Transverse shear: gamma_13 = c gxz + s gyz, gamma_23 = -s gxz + c gyz.
    const double c = std::cos(th), sn = std::sin(th);
    const double T[2][2] = {{c, sn}, {-sn, c}};
    const double G[2] = {pm.g13, pm.g23};
    for (int i = 0; i < 2; ++i)
      for (int j = 0; j < 2; ++j) {
        double v = 0.0;
        for (int a = 0; a < 2; ++a)
          v += T[a][i] * G[a] * T[a][j];
        k.S[2 * i + j] += 5.0 / 6.0 * v * d1;
      }
    z0 = z1;
  }
  // A sandwich (docs/simulation/README.md#sandwich-cores): the core alone
  // carries the transverse shear, over the lever between the faces'
  // centroids, S = G_c d^2 / c (Allen, Analysis and Design of Structural
  // Sandwich Panels, 1969). The faces' 5/6 above is replaced.
  const CoreLever lever = CoreLeverOf(sec);
  if (lever.core >= 0) {
    const double d = lever.d, cThick = lever.thickness;
    const Ply& p = sec.plies[lever.core];
    const PlyMaterial& pm = sec.plyMaterials[p.material];
    const double th = angles::ToRadians(p.angleDeg) + phi;
    const double c = std::cos(th), sn = std::sin(th);
    const double T[2][2] = {{c, sn}, {-sn, c}};
    const double G[2] = {pm.g13, pm.g23};
    for (int i = 0; i < 2; ++i)
      for (int j = 0; j < 2; ++j) {
        double v = 0.0;
        for (int a = 0; a < 2; ++a)
          v += T[a][i] * G[a] * T[a][j];
        k.S[2 * i + j] = v * d * d / cThick;
      }
  }
  return k;
}

Stiffness ElementStiffnessOf(const Section& sec, const Frame& f) {
  if (sec.Layered())
    return LaminateAt(sec, f.phi);
  Stiffness k;
  k.thicknessMm = sec.thicknessMm;
  k.A = sec.A;
  k.B = sec.B;
  k.D = sec.D;
  k.S = sec.S;
  return k;
}

// The three midside points, weight A/3 each: exact for a quadratic.
constexpr double kMid[3][3] = {
    {0.5, 0.5, 0.0}, {0.0, 0.5, 0.5}, {0.5, 0.0, 0.5}};

using Mat18 = std::array<double, 324>;

// K in the element's own axes and corner order.
Mat18 LocalStiffness(const Frame& f, const Section& section) {
  const Stiffness sec = ElementStiffnessOf(section, f);
  Mat18 k{};
  const auto addBtDB = [&](const double* const* bRow, int nr, const double* Dm,
                           const double* const* cRow, int nc, double w) {
    // k += w B^T D C, B (nr x 18), D (nr x nc), C (nc x 18).
    double dc[3][18];
    for (int r = 0; r < nr; ++r)
      for (int d = 0; d < 18; ++d) {
        double s = 0.0;
        for (int q = 0; q < nc; ++q)
          s += Dm[r * nc + q] * cRow[q][d];
        dc[r][d] = s;
      }
    for (int a = 0; a < 18; ++a)
      for (int r = 0; r < nr; ++r) {
        const double ba = bRow[r][a] * w;
        if (ba == 0.0)
          continue;
        for (int d = 0; d < 18; ++d)
          k[a * 18 + d] += ba * dc[r][d];
      }
  };
  double bk[3][18];
  CurvatureOf(f, bk);
  const double* kRows[3] = {bk[0], bk[1], bk[2]};
  // Bending: constant curvature.
  addBtDB(kRows, 3, sec.D.data(), kRows, 3, f.area);
  const bool coupled = std::any_of(sec.B.begin(), sec.B.end(),
                                   [](double v) { return v != 0.0; });
  const double t = sec.thicknessMm;
  const double stab =
      t * t / (t * t + kShearStabilisation * f.longest * f.longest);
  std::array<double, 4> S = sec.S;
  for (double& v : S)
    v *= stab;
  const double drillG = sec.A[8]; // the in-plane shear stiffness, G t
  double gMean[18]{};
  for (int q = 0; q < 3; ++q) {
    const double* L = kMid[q];
    Ops o;
    MembraneAt(f, L, o);
    const double* mRows[3] = {o.bm[0], o.bm[1], o.bm[2]};
    const double w = f.area / 3.0;
    addBtDB(mRows, 3, sec.A.data(), mRows, 3, w);
    if (coupled) {
      addBtDB(mRows, 3, sec.B.data(), kRows, 3, w);
      addBtDB(kRows, 3, sec.B.data(), mRows, 3, w);
    }
    double bs[2][18];
    ShearAt(f, L[1], L[2], bs);
    const double* sRows[2] = {bs[0], bs[1]};
    addBtDB(sRows, 2, S.data(), sRows, 2, w);
    for (int d = 0; d < 18; ++d)
      gMean[d] += o.th[d] / 3.0;
  }
  // The drilling penalty on (mean corner rotation - the membrane's own
  // rotation), its mean over the element.
  double g[18];
  for (int d = 0; d < 18; ++d)
    g[d] = -gMean[d];
  for (int i = 0; i < 3; ++i)
    g[6 * i + 5] += 1.0 / 3.0;
  const double kd = kDrillPenalty * drillG * f.area;
  for (int a = 0; a < 18; ++a)
    for (int d = 0; d < 18; ++d)
      k[a * 18 + d] += kd * g[a] * g[d];
  return k;
}

// Local (own axes, own corner order) to world (the element's corner order).
Mat18 ToWorld(const Frame& f, const Mat18& kl) {
  // T: local DOF = T world DOF, per corner blockdiag(R, R); local corner k
  // is element corner order[k].
  const double R[3][3] = {{f.e1.x, f.e1.y, f.e1.z},
                          {f.e2.x, f.e2.y, f.e2.z},
                          {f.e3.x, f.e3.y, f.e3.z}};
  // kt = kl T (18 x 18, columns in world DOF of local corner order).
  Mat18 kt{};
  for (int a = 0; a < 18; ++a)
    for (int cb = 0; cb < 6; ++cb)  // corner and block
      for (int j = 0; j < 3; ++j) { // world component
        double s = 0.0;
        for (int i = 0; i < 3; ++i) // local component
          s += kl[a * 18 + 3 * cb + i] * R[i][j];
        kt[a * 18 + 3 * cb + j] = s;
      }
  Mat18 kw{};
  // T^T kt, and the corners back to the element's order.
  int pos[3];
  for (int k = 0; k < 3; ++k)
    pos[k] = f.order[k];
  for (int rb = 0; rb < 6; ++rb)
    for (int j = 0; j < 3; ++j)
      for (int c = 0; c < 18; ++c) {
        double s = 0.0;
        for (int i = 0; i < 3; ++i)
          s += R[i][j] * kt[(3 * rb + i) * 18 + c];
        const int row = 6 * pos[rb / 2] + 3 * (rb % 2) + j;
        const int col = 6 * pos[c / 6] + c % 6;
        kw[row * 18 + col] = s;
      }
  return kw;
}

void VecToWorld(const Frame& f, const double* local, double* world) {
  // world = R^T local per 3-block; local corner k -> element corner order[k].
  for (int k = 0; k < 3; ++k)
    for (int b = 0; b < 2; ++b) {
      const double* l = local + 6 * k + 3 * b;
      double* w = world + 6 * f.order[k] + 3 * b;
      const glm::dvec3 v = l[0] * f.e1 + l[1] * f.e2 + l[2] * f.e3;
      w[0] = v.x;
      w[1] = v.y;
      w[2] = v.z;
    }
}

void VecToLocal(const Frame& f, const double* world, double* local) {
  for (int k = 0; k < 3; ++k)
    for (int b = 0; b < 2; ++b) {
      const double* w = world + 6 * f.order[k] + 3 * b;
      const glm::dvec3 v(w[0], w[1], w[2]);
      double* l = local + 6 * k + 3 * b;
      l[0] = glm::dot(v, f.e1);
      l[1] = glm::dot(v, f.e2);
      l[2] = glm::dot(v, f.e3);
    }
}

bool Fail(std::string* error, const std::string& m) {
  if (error)
    *error = m;
  return false;
}

// A direction with its largest component positive, so a free motion reads
// the same whichever sign the eigensolver gave it.
glm::dvec3 Canonical(glm::dvec3 v) {
  int k = 0;
  for (int i = 1; i < 3; ++i)
    if (std::abs(v[i]) > std::abs(v[k]))
      k = i;
  return v[k] < 0.0 ? -v : v;
}

std::string Vec(const glm::dvec3& v) {
  char buf[96];
  std::snprintf(
      buf, sizeof buf, "(%.4g, %.4g, %.4g)", std::abs(v.x) < 1e-12 ? 0.0 : v.x,
      std::abs(v.y) < 1e-12 ? 0.0 : v.y, std::abs(v.z) < 1e-12 ? 0.0 : v.z);
  return buf;
}

} // namespace

std::array<double, 9> PlyStiffness(const PlyMaterial& m) {
  const double nu21 = m.e1 > 0.0 ? m.nu12 * m.e2 / m.e1 : 0.0;
  const double d = 1.0 - m.nu12 * nu21;
  const double q11 = m.e1 / d, q22 = m.e2 / d, q12 = m.nu12 * m.e2 / d;
  return {q11, q12, 0.0, q12, q22, 0.0, 0.0, 0.0, m.g12};
}

namespace {
// Engineering strain (xx, yy, xy) into axes at `a`: rows of T.
void StrainRotation(double a, double T[3][3]) {
  const double c = std::cos(a), s = std::sin(a);
  const double r[3][3] = {{c * c, s * s, c * s},
                          {s * s, c * c, -c * s},
                          {-2.0 * c * s, 2.0 * c * s, c * c - s * s}};
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j)
      T[i][j] = r[i][j];
}
} // namespace

std::array<double, 9> PlyStiffnessAt(const PlyMaterial& m, double angleRad) {
  const std::array<double, 9> q = PlyStiffness(m);
  double T[3][3];
  StrainRotation(angleRad, T);
  std::array<double, 9> out{};
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j) {
      double v = 0.0;
      for (int a = 0; a < 3; ++a)
        for (int b = 0; b < 3; ++b)
          v += T[a][i] * q[3 * a + b] * T[b][j];
      out[3 * i + j] = v;
    }
  return out;
}

std::array<double, 3> StrainToPly(const std::array<double, 3>& e,
                                  double angleRad) {
  double T[3][3];
  StrainRotation(angleRad, T);
  std::array<double, 3> out{};
  for (int i = 0; i < 3; ++i)
    out[i] = T[i][0] * e[0] + T[i][1] * e[1] + T[i][2] * e[2];
  return out;
}

PlyFailure PlyFailureOf(const PlyMaterial& m, double s1, double s2,
                        double t12) {
  PlyFailure f;
  if (!m.strengths)
    return f;
  const struct {
    double r;
    const char* mode;
  } ratios[] = {
      {s1 >= 0.0 ? s1 / m.xt : -s1 / m.xc,
       s1 >= 0.0 ? "fibre_tension" : "fibre_compression"},
      {s2 >= 0.0 ? s2 / m.yt : -s2 / m.yc,
       s2 >= 0.0 ? "matrix_tension" : "matrix_compression"},
      {std::abs(t12) / m.s12, "shear"},
  };
  for (const auto& r : ratios)
    if (r.r > f.maxStress || f.mode[0] == '\0') {
      f.maxStress = r.r;
      f.mode = r.mode;
    }
  const double F1 = 1.0 / m.xt - 1.0 / m.xc, F2 = 1.0 / m.yt - 1.0 / m.yc;
  const double F11 = 1.0 / (m.xt * m.xc), F22 = 1.0 / (m.yt * m.yc);
  const double F66 = 1.0 / (m.s12 * m.s12);
  const double F12 = -0.5 * std::sqrt(F11 * F22);
  // F(R s) = a R^2 + b R = 1: R the strength ratio, the index 1/R.
  const double a =
      F11 * s1 * s1 + F22 * s2 * s2 + F66 * t12 * t12 + 2.0 * F12 * s1 * s2;
  const double b = F1 * s1 + F2 * s2;
  if (a > 0.0)
    f.tsaiWu = 2.0 * a / (-b + std::sqrt(b * b + 4.0 * a));
  else if (b > 0.0)
    f.tsaiWu = b;
  return f;
}

Section Section::Laminate(std::vector<PlyMaterial> materials,
                          std::vector<Ply> plies, const glm::dvec3& reference) {
  Section s;
  s.plyMaterials = std::move(materials);
  s.plies = std::move(plies);
  s.reference = reference;
  const Stiffness k = LaminateAt(s, 0.0);
  s.thicknessMm = k.thicknessMm;
  s.A = k.A;
  s.B = k.B;
  s.D = k.D;
  s.S = k.S;
  double z0 = -0.5 * k.thicknessMm;
  for (const Ply& p : s.plies) {
    const double rho = s.plyMaterials[p.material].density;
    const double z1 = z0 + p.thicknessMm;
    s.massPerArea += rho * (z1 - z0);
    s.rotaryPerArea += rho * (z1 * z1 * z1 - z0 * z0 * z0) / 3.0;
    z0 = z1;
  }
  s.material.densityTPerMM3 =
      k.thicknessMm > 0.0 ? s.massPerArea / k.thicknessMm : 0.0;
  return s;
}

Section Section::Isotropic(const Material& m, double t) {
  Section s;
  s.thicknessMm = t;
  s.material = m;
  s.Q = PlaneStress(m.youngMPa, m.poisson);
  for (int i = 0; i < 9; ++i) {
    s.A[i] = t * s.Q[i];
    s.D[i] = t * t * t / 12.0 * s.Q[i];
  }
  const double g = m.youngMPa / (2.0 * (1.0 + m.poisson));
  s.S = {5.0 / 6.0 * g * t, 0.0, 0.0, 5.0 / 6.0 * g * t};
  s.massPerArea = m.densityTPerMM3 * t;
  s.rotaryPerArea = m.densityTPerMM3 * t * t * t / 12.0;
  return s;
}

double VonMises(const Stress& s) {
  const double a = s[0] - s[1], b = s[1] - s[2], c = s[2] - s[0];
  return std::sqrt(0.5 * (a * a + b * b + c * c) +
                   3.0 * (s[3] * s[3] + s[4] * s[4] + s[5] * s[5]));
}

std::array<double, 324> ElementStiffness(const Model& model, int element) {
  Frame f;
  if (!FrameOf(model, element, f))
    return {};
  return ToWorld(f, LocalStiffness(f, SectionOf(model, element)));
}

std::array<double, 324> ElementMass(const Model& model, int element) {
  std::array<double, 324> m{};
  const std::array<int, 3>& t = model.tris[element];
  const double area =
      0.5 * glm::length(glm::cross(model.nodes[t[1]] - model.nodes[t[0]],
                                   model.nodes[t[2]] - model.nodes[t[0]]));
  const Section& s = SectionOf(model, element);
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j) {
      const double w = area / 12.0 * (i == j ? 2.0 : 1.0);
      for (int c = 0; c < 3; ++c) {
        m[(6 * i + c) * 18 + 6 * j + c] = w * s.massPerArea;
        m[(6 * i + 3 + c) * 18 + 6 * j + 3 + c] = w * s.rotaryPerArea;
      }
    }
  return m;
}

std::string FreeRigidMotion(const Model& model,
                            const std::vector<Hold>& holds) {
  if (holds.empty())
    return "has no support: nothing holds it";
  glm::dvec3 c(0.0);
  for (const glm::dvec3& p : model.nodes)
    c += p;
  c /= std::max<size_t>(1, model.nodes.size());
  double size = 0.0;
  for (const glm::dvec3& p : model.nodes)
    size = std::max(size, glm::length(p - c));
  if (!(size > 0.0))
    size = 1.0;
  double G[6][6]{};
  const auto addRow = [&](const double r[6]) {
    for (int i = 0; i < 6; ++i)
      for (int j = 0; j < 6; ++j)
        G[i][j] += r[i] * r[j];
  };
  for (const Hold& h : holds) {
    const glm::dvec3 p = (model.nodes[h.node] - c) / size;
    for (int k = 0; k < 3; ++k) {
      glm::dvec3 e(0.0);
      e[k] = 1.0;
      if (h.dof[k]) {
        const glm::dvec3 pe = glm::cross(p, e);
        const double r[6] = {e.x, e.y, e.z, pe.x, pe.y, pe.z};
        addRow(r);
      }
      if (h.dof[3 + k]) {
        // A rotation, scaled as the translations are (omega = theta / size).
        const double r[6] = {0, 0, 0, e.x, e.y, e.z};
        addRow(r);
      }
    }
  }
#ifdef HAVE_FEM_SOLVER
  Eigen::Matrix<double, 6, 6> g;
  for (int i = 0; i < 6; ++i)
    for (int j = 0; j < 6; ++j)
      g(i, j) = G[i][j];
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6>> es(g);
  const double top = std::max(es.eigenvalues().maxCoeff(), 1e-300);
  if (es.eigenvalues()(0) > 1e-10 * top)
    return {};
  const Eigen::Matrix<double, 6, 1> v = es.eigenvectors().col(0);
  const glm::dvec3 t(v(0), v(1), v(2));
  const glm::dvec3 w(v(3), v(4), v(5));
  if (glm::length(w) < 1e-6 * std::max(1e-300, glm::length(t)))
    return "is free to move along " + Vec(Canonical(glm::normalize(t)));
  const glm::dvec3 axis = Canonical(glm::normalize(w));
  const glm::dvec3 through = c + size * glm::cross(w, t) / glm::dot(w, w);
  return "is free to turn about an axis along " + Vec(axis) + " through " +
         Vec(through) + " mm";
#else
  (void)G;
  return {};
#endif
}

#ifdef HAVE_FEM_SOLVER

namespace {

using SpMat = Eigen::SparseMatrix<double, Eigen::ColMajor, int>;

double Since(std::chrono::steady_clock::time_point t0) {
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0)
      .count();
}

// The free DOF of the model in the factor's order: nodes ordered by AMD on
// the node graph, each node's free DOF consecutive.
// A tied node's DOF are its master's (Model::ties): `master` is the node
// that carries them (itself when untied) and `arm` x_s - x_m. The 6 x 6
// that carries them is T = [[I, -[r]x], [0, I]].
struct Numbering {
  std::vector<std::array<int, 6>> index;  // per node, -1 where held
  std::vector<int> nodeOrder;             // new position -> node
  std::vector<std::vector<int>> adjacent; // per node, its neighbours and itself
  std::vector<int> master;
  std::vector<glm::dvec3> arm;
  bool tied = false;
  int dofs = 0;
};

// u_s = T u_m.
void Carried(const glm::dvec3& r, const double* um, double* us) {
  const glm::dvec3 d = glm::cross(glm::dvec3(um[3], um[4], um[5]), r);
  for (int k = 0; k < 3; ++k) {
    us[k] = um[k] + d[k];
    us[3 + k] = um[3 + k];
  }
}

// f_m += T^T f_s: the force, and its moment about the master.
void CarryLoad(const glm::dvec3& r, const double* fs, double* fm) {
  const glm::dvec3 mo = glm::cross(r, glm::dvec3(fs[0], fs[1], fs[2]));
  for (int k = 0; k < 3; ++k) {
    fm[k] += fs[k];
    fm[3 + k] += fs[3 + k] + mo[k];
  }
}

// Each tie well formed: one master a slave, a master never a slave itself,
// a slave never held (its reaction would be its master's).
bool CheckTies(const Model& m, const std::vector<Hold>& holds,
               std::string* error) {
  const int nn = static_cast<int>(m.nodes.size());
  std::vector<char> slave(nn, 0), held(nn, 0);
  for (const Hold& h : holds)
    if (h.node >= 0 && h.node < nn &&
        std::any_of(h.dof.begin(), h.dof.end(), [](bool b) { return b; }))
      held[h.node] = 1;
  for (const Tie& t : m.ties) {
    if (t.slave < 0 || t.slave >= nn || t.master < 0 || t.master >= nn ||
        t.slave == t.master)
      return Fail(error, "a shell tie names a node the model does not have");
    if (slave[t.slave]++)
      return Fail(error, "shell node " + std::to_string(t.slave) +
                             " is tied to two masters");
    if (held[t.slave])
      return Fail(error, "shell node " + std::to_string(t.slave) +
                             " is both held and tied");
  }
  for (const Tie& t : m.ties)
    if (slave[t.master])
      return Fail(error, "shell node " + std::to_string(t.master) +
                             " is a tie's master and another's slave");
  return true;
}

Numbering Number(const Model& m, const std::vector<Hold>& holds) {
  Numbering n;
  const int nn = static_cast<int>(m.nodes.size());
  n.master.resize(nn);
  std::iota(n.master.begin(), n.master.end(), 0);
  n.arm.assign(nn, glm::dvec3(0.0));
  for (const Tie& t : m.ties) {
    n.master[t.slave] = t.master;
    n.arm[t.slave] = m.nodes[t.slave] - m.nodes[t.master];
    n.tied = true;
  }
  n.adjacent.assign(nn, {});
  for (const std::array<int, 3>& t : m.tris)
    for (int a = 0; a < 3; ++a)
      for (int b = 0; b < 3; ++b)
        n.adjacent[n.master[t[a]]].push_back(n.master[t[b]]);
  for (const std::array<int, 10>& t : m.solid.tets)
    for (int a = 0; a < 10; ++a)
      for (int b = 0; b < 10; ++b)
        n.adjacent[n.master[t[a]]].push_back(n.master[t[b]]);
  for (int i = 0; i < nn; ++i) {
    std::vector<int>& a = n.adjacent[i];
    a.push_back(i);
    std::sort(a.begin(), a.end());
    a.erase(std::unique(a.begin(), a.end()), a.end());
  }
  // AMD on the node graph.
  {
    std::vector<Eigen::Triplet<double>> t;
    for (int i = 0; i < nn; ++i)
      for (int j : n.adjacent[i])
        t.emplace_back(i, j, 1.0);
    SpMat g(nn, nn);
    g.setFromTriplets(t.begin(), t.end());
    Eigen::PermutationMatrix<Eigen::Dynamic, Eigen::Dynamic, int> pinv;
    Eigen::AMDOrdering<int> amd;
    amd(g, pinv); // pinv.indices()[new] = old
    n.nodeOrder.assign(pinv.indices().data(), pinv.indices().data() + nn);
  }
  std::vector<std::array<bool, 6>> held(nn);
  for (std::array<bool, 6>& h : held)
    h.fill(false);
  for (const Hold& h : holds)
    for (int k = 0; k < 6; ++k)
      held[h.node][k] = held[h.node][k] || h.dof[k];
  n.index.assign(nn, {-1, -1, -1, -1, -1, -1});
  // A solid node's rotations carry nothing: not numbered.
  for (int node : n.nodeOrder)
    if (n.master[node] == node)
      for (int k = 0; k < (m.IsSolidNode(node) ? 3 : 6); ++k)
        if (!held[node][k])
          n.index[node][k] = n.dofs++;
  return n;
}

// The lower triangle of the pattern, built in place: every free DOF pair
// two adjacent nodes share.
SpMat LowerPattern(const Numbering& n) {
  SpMat K(n.dofs, n.dofs);
  Eigen::VectorXi count = Eigen::VectorXi::Zero(n.dofs);
  const int nn = static_cast<int>(n.index.size());
  for (int j = 0; j < nn; ++j)
    for (int b = 0; b < 6; ++b) {
      const int col = n.index[j][b];
      if (col < 0)
        continue;
      for (int i : n.adjacent[j])
        for (int a = 0; a < 6; ++a)
          if (n.index[i][a] >= col)
            ++count(col);
    }
  K.reserve(count);
  // Rows in increasing order a column: collect then insert.
  std::vector<int> rows;
  for (int j = 0; j < nn; ++j)
    for (int b = 0; b < 6; ++b) {
      const int col = n.index[j][b];
      if (col < 0)
        continue;
      rows.clear();
      for (int i : n.adjacent[j])
        for (int a = 0; a < 6; ++a)
          if (n.index[i][a] >= col)
            rows.push_back(n.index[i][a]);
      std::sort(rows.begin(), rows.end());
      for (int r : rows)
        K.insert(r, col) = 0.0;
    }
  K.makeCompressed();
  return K;
}

// One element's matrix over `nodes` (six DOF a node, node-major) into the
// lower triangle, each tied corner carried on its master (T^T k T).
void AddElement(const Numbering& n, const int* nodes, int count,
                std::vector<double>& ke, SpMat& K) {
  const int dim = 6 * count;
  bool tied = false;
  for (int k = 0; k < count; ++k)
    tied = tied || n.master[nodes[k]] != nodes[k];
  if (tied) {
    // Each corner's T is I but for -[r]x from its master's rotations into
    // its translations: k T adds k[:, transl] (-[r]x) to the rotation
    // columns, and T^T does the same to the rows.
    for (int k = 0; k < count; ++k) {
      const glm::dvec3 r = n.arm[nodes[k]];
      if (r == glm::dvec3(0.0))
        continue;
      const double A[3][3] = {{0, r.z, -r.y}, {-r.z, 0, r.x}, {r.y, -r.x, 0}};
      // Columns.
      for (int a = 0; a < dim; ++a)
        for (int j = 0; j < 3; ++j) {
          double v = 0.0;
          for (int i = 0; i < 3; ++i)
            v += ke[a * dim + 6 * k + i] * A[i][j];
          ke[a * dim + 6 * k + 3 + j] += v;
        }
      // Rows.
      for (int b = 0; b < dim; ++b)
        for (int j = 0; j < 3; ++j) {
          double v = 0.0;
          for (int i = 0; i < 3; ++i)
            v += A[i][j] * ke[(6 * k + i) * dim + b];
          ke[(6 * k + 3 + j) * dim + b] += v;
        }
    }
  }
  std::vector<int> idx(dim);
  for (int k = 0; k < count; ++k)
    for (int c = 0; c < 6; ++c)
      idx[6 * k + c] = n.index[n.master[nodes[k]]][c];
  for (int a = 0; a < dim; ++a) {
    if (idx[a] < 0)
      continue;
    for (int b = 0; b < dim; ++b) {
      if (idx[b] < 0 || idx[a] < idx[b])
        continue;
      const double v = ke[a * dim + b];
      if (v != 0.0)
        K.coeffRef(idx[a], idx[b]) += v;
    }
  }
}

// A tet10's stiffness in the six-DOF layout (its rotations zero).
std::vector<double> SolidElement(const Model& m, int t) {
  const std::array<int, 10>& tet = m.solid.tets[t];
  std::array<glm::dvec3, 10> x;
  for (int k = 0; k < 10; ++k)
    x[k] = m.nodes[tet[k]];
  const Material& mat =
      m.solid
          .materials[m.solid.tetMaterial.empty() ? 0 : m.solid.tetMaterial[t]];
  const std::array<double, 900> k3 =
      Tet10Stiffness(x, mat.youngMPa, mat.poisson);
  std::vector<double> k6(60 * 60, 0.0);
  for (int a = 0; a < 10; ++a)
    for (int i = 0; i < 3; ++i)
      for (int b = 0; b < 10; ++b)
        for (int j = 0; j < 3; ++j)
          k6[(6 * a + i) * 60 + 6 * b + j] = k3[(3 * a + i) * 30 + 3 * b + j];
  return k6;
}

void AddSolids(const Model& m, const Numbering& n, SpMat& K) {
  for (size_t t = 0; t < m.solid.tets.size(); ++t) {
    std::vector<double> k6 = SolidElement(m, int(t));
    AddElement(n, m.solid.tets[t].data(), 10, k6, K);
  }
}

// The tied solids' consistent mass (a tet10's, by the four-point rule the
// solid modal solve uses), into `M`; each node's share into `nodeMass`.
void AddSolidMasses(const Model& m, const Numbering& n, SpMat& M,
                    std::vector<double>& nodeMass) {
  for (size_t t = 0; t < m.solid.tets.size(); ++t) {
    const std::array<int, 10>& tet = m.solid.tets[t];
    const Material& mat =
        m.solid.materials[m.solid.tetMaterial.empty() ? 0
                                                      : m.solid.tetMaterial[t]];
    const double rho = mat.densityTPerMM3;
    Eigen::Vector3d X[10];
    for (int k = 0; k < 10; ++k)
      X[k] = Eigen::Vector3d(m.nodes[tet[k]].x, m.nodes[tet[k]].y,
                             m.nodes[tet[k]].z);
    double me[10][10] = {};
    for (const auto& g : fem::internal::kTetGauss) {
      Eigen::Matrix<double, 6, 30> B; // only detJ is wanted here
      const double dV =
          fem::internal::kTetW *
          std::abs(fem::internal::StrainDisp(X, g[0], g[1], g[2], B));
      double N[10];
      fem::internal::TetShape(g[0], g[1], g[2], N);
      for (int i = 0; i < 10; ++i)
        for (int j = 0; j < 10; ++j)
          me[i][j] += rho * dV * N[i] * N[j];
    }
    std::vector<double> m6(60 * 60, 0.0);
    for (int a = 0; a < 10; ++a)
      for (int b = 0; b < 10; ++b) {
        for (int d = 0; d < 3; ++d)
          m6[(6 * a + d) * 60 + 6 * b + d] = me[a][b];
        nodeMass[tet[a]] += me[a][b];
      }
    AddElement(n, tet.data(), 10, m6, M);
  }
}

// Adds every element's matrix (`of`) into the lower triangle `K`.
template <class Of>
void AddLower(const Model& m, const Numbering& n, SpMat& K, Of of) {
  for (size_t e = 0; e < m.tris.size(); ++e) {
    std::array<double, 324> ke = of(static_cast<int>(e));
    const std::array<int, 3>& t = m.tris[e];
    int idx[18];
    for (int k = 0; k < 3; ++k)
      for (int c = 0; c < 6; ++c)
        idx[6 * k + c] = n.index[n.master[t[k]]][c];
    if (n.tied && (n.master[t[0]] != t[0] || n.master[t[1]] != t[1] ||
                   n.master[t[2]] != t[2])) {
      // T^T ke T, T the corners' carry (identity for an untied one).
      double T[18][18]{};
      for (int k = 0; k < 3; ++k) {
        for (int c = 0; c < 6; ++c)
          T[6 * k + c][6 * k + c] = 1.0;
        const glm::dvec3 r = n.arm[t[k]];
        // -[r]x on the rotations, into the translations.
        const double A[3][3] = {{0, r.z, -r.y}, {-r.z, 0, r.x}, {r.y, -r.x, 0}};
        for (int i = 0; i < 3; ++i)
          for (int j = 0; j < 3; ++j)
            T[6 * k + i][6 * k + 3 + j] = A[i][j];
      }
      double kt[18][18];
      for (int a = 0; a < 18; ++a)
        for (int b = 0; b < 18; ++b) {
          double v = 0.0;
          for (int c = 0; c < 18; ++c)
            v += ke[a * 18 + c] * T[c][b];
          kt[a][b] = v;
        }
      for (int a = 0; a < 18; ++a)
        for (int b = 0; b < 18; ++b) {
          double v = 0.0;
          for (int c = 0; c < 18; ++c)
            v += T[c][a] * kt[c][b];
          ke[a * 18 + b] = v;
        }
    }
    for (int a = 0; a < 18; ++a) {
      if (idx[a] < 0)
        continue;
      for (int b = 0; b < 18; ++b) {
        if (idx[b] < 0 || idx[a] < idx[b])
          continue;
        const double v = ke[a * 18 + b];
        if (v != 0.0)
          K.coeffRef(idx[a], idx[b]) += v;
      }
    }
  }
}

// The exact non-zeros of K's LDLT factor in the natural order (the order
// K is built in): Eigen's own elimination-tree count, without allocating
// the factor.
uint64_t FactorNonZeros(const SpMat& lower) {
  const int n = static_cast<int>(lower.rows());
  // The upper triangle's columns: the lower's rows.
  std::vector<int> start(n + 1, 0);
  for (int c = 0; c < n; ++c)
    for (SpMat::InnerIterator it(lower, c); it; ++it)
      if (it.row() > c)
        ++start[it.row() + 1];
  for (int i = 0; i < n; ++i)
    start[i + 1] += start[i];
  std::vector<int> rows(start[n]);
  std::vector<int> fill(start.begin(), start.end() - 1);
  for (int c = 0; c < n; ++c)
    for (SpMat::InnerIterator it(lower, c); it; ++it)
      if (it.row() > c)
        rows[fill[it.row()]++] = c;
  std::vector<int> parent(n, -1), tags(n);
  uint64_t total = 0;
  for (int k = 0; k < n; ++k) {
    tags[k] = k;
    for (int p = start[k]; p < start[k + 1]; ++p) {
      int i = rows[p];
      for (; tags[i] != k; i = parent[i]) {
        if (parent[i] == -1)
          parent[i] = k;
        ++total;
        tags[i] = k;
      }
    }
  }
  return total;
}

uint64_t FactorBytes(uint64_t nonZeros, size_t dofs) {
  // L's values and row indices, its column starts, D, and the factor's
  // per-column workspace.
  return nonZeros * 12 + static_cast<uint64_t>(dofs) * 40;
}

std::string Gb(double bytes) {
  char b[32];
  std::snprintf(b, sizeof b, "%.2f GB", bytes / 1e9);
  return b;
}

using Ldlt =
    Eigen::SimplicialLDLT<SpMat, Eigen::Lower, Eigen::NaturalOrdering<int>>;

// Factors K, refusing one that will not fit or does not hold.
bool Factor(const Model& m, const std::vector<Hold>& holds, const SpMat& K,
            Ldlt& ldlt, const Options& options, SolveStats& st,
            std::string* error) {
  st.factorNonZeros = FactorNonZeros(K);
  st.factorBytes = FactorBytes(st.factorNonZeros, st.dofs);
  if (options.sized)
    options.sized(st.factorBytes, st.dofs);
  const uint64_t kBytes = static_cast<uint64_t>(K.nonZeros()) * 12;
  TraceMemoryEstimate("shell_factor", st.dofs, 0, st.factorBytes + kBytes);
  if (options.factorLimitBytes > 0 &&
      st.factorBytes + kBytes > options.factorLimitBytes) {
    char buf[400];
    std::snprintf(buf, sizeof buf,
                  "the shell model's direct factor (%zu degrees of freedom, "
                  "%llu non-zeros) would take %s with its stiffness, over the "
                  "%s this run may use; a coarser mesh size solves it",
                  st.dofs, static_cast<unsigned long long>(st.factorNonZeros),
                  Gb(double(st.factorBytes + kBytes)).c_str(),
                  Gb(double(options.factorLimitBytes)).c_str());
    return Fail(error, RefuseForMemory({"shell_factor", st.dofs, 0,
                                        st.factorBytes + kBytes,
                                        options.factorLimitBytes, buf,
                                        options.factorLimitFromMachine}));
  }
  if (options.cancelled && options.cancelled())
    return Fail(error, "cancelled");
  const auto t0 = std::chrono::steady_clock::now();
  ldlt.compute(K);
  st.factorSeconds = Since(t0);
  const auto singular = [&]() {
    const std::string free = FreeRigidMotion(m, holds);
    return Fail(error,
                free.empty()
                    ? std::string("the shell's stiffness did not "
                                  "factor: a part of it the supports "
                                  "do not hold (a piece the mesh left "
                                  "unconnected)")
                    : "the shell " + free + ": hold it with another support");
  };
  if (ldlt.info() != Eigen::Success)
    return singular();
  const Eigen::VectorXd d = ldlt.vectorD();
  if (d.size() > 0) {
    const double top = d.cwiseAbs().maxCoeff();
    if (!(d.minCoeff() > 1e-13 * top))
      return singular();
  }
  return true;
}

// Every element in its frame, checked.
bool Frames(const Model& m, std::vector<Frame>& frames, std::string* error) {
  if (m.sections.empty())
    return Fail(error, "the shell model has no section");
  frames.resize(m.tris.size());
  for (size_t e = 0; e < m.tris.size(); ++e)
    if (!FrameOf(m, static_cast<int>(e), frames[e])) {
      const std::array<int, 3>& t = m.tris[e];
      return Fail(
          error,
          "shell element " + std::to_string(e) + " at " +
              Vec((m.nodes[t[0]] + m.nodes[t[1]] + m.nodes[t[2]]) / 3.0) +
              " mm is degenerate (no area)");
    }
  for (size_t e = 0; e < m.tris.size(); ++e)
    if (frames[e].square) {
      const std::array<int, 3>& t = m.tris[e];
      return Fail(
          error,
          "the layup's reference direction " +
              Vec(SectionOf(m, int(e)).reference) +
              " is square to the shell at " +
              Vec((m.nodes[t[0]] + m.nodes[t[1]] + m.nodes[t[2]]) / 3.0) +
              " mm (within 6 degrees of its normal), so it gives "
              "the plies no direction there; state one that lies "
              "along the surface");
    }
  return true;
}

Stress Tensor(const Frame& f, const double s[3]) {
  // sigma_world = R^T sigma_local R, sigma_local in-plane only.
  const glm::dvec3 a = f.e1, b = f.e2;
  glm::dmat3 out(0.0);
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j)
      out[i][j] = s[0] * a[i] * a[j] + s[1] * b[i] * b[j] +
                  s[2] * (a[i] * b[j] + b[i] * a[j]);
  return {out[0][0], out[1][1], out[2][2], out[0][1], out[1][2], out[2][0]};
}

} // namespace

std::optional<std::vector<CaseResult>>
SolveStatic(const Model& m, const std::vector<Hold>& holds,
            const std::vector<Case>& cases, std::string* error,
            const Options& options, SolveStats* statsOut) {
  SolveStats st;
  std::vector<Frame> frames;
  if (!Frames(m, frames, error))
    return std::nullopt;
  if (const std::string free = FreeRigidMotion(m, holds); !free.empty()) {
    Fail(error, "the shell " + free + ": hold it with another support");
    return std::nullopt;
  }
  if (!CheckTies(m, holds, error))
    return std::nullopt;
  const size_t nn = m.nodes.size();
  // Another program's translations (Options::given): every node's
  // translation is held where it was given, and only the rotations solved.
  const std::vector<Given>* given = options.given;
  std::vector<Hold> solveHolds = holds;
  if (given) {
    if (!m.ties.empty() || m.solid.On()) {
      Fail(error, "a given answer is for a shell model with no ties and no "
                  "solid elements");
      return std::nullopt;
    }
    if (given->size() != cases.size()) {
      Fail(error, "the given answer has " + std::to_string(given->size()) +
                      " cases, and the study " + std::to_string(cases.size()));
      return std::nullopt;
    }
    for (const Given& g : *given)
      if (g.translation.size() != nn || g.reactionN.size() != nn) {
        Fail(error, "the given answer does not cover every node");
        return std::nullopt;
      }
    for (size_t i = 0; i < nn; ++i)
      solveHolds.push_back(
          {static_cast<int>(i), {true, true, true, false, false, false}});
  }
  const auto t0 = std::chrono::steady_clock::now();
  const Numbering num = Number(m, solveHolds);
  st.dofs = static_cast<size_t>(num.dofs);
  std::vector<Mat18> ke(m.tris.size());
  for (size_t e = 0; e < m.tris.size(); ++e)
    ke[e] = ToWorld(frames[e], LocalStiffness(frames[e], SectionOf(m, int(e))));
  SpMat K = LowerPattern(num);
  AddLower(m, num, K, [&](int e) { return ke[e]; });
  AddSolids(m, num, K);
  st.assembleSeconds = Since(t0);
  Ldlt ldlt;
  if (num.dofs > 0 && !Factor(m, holds, K, ldlt, options, st, error))
    return std::nullopt;

  std::vector<CaseResult> out;
  for (const Case& c : cases) {
    if (options.cancelled && options.cancelled()) {
      Fail(error, "cancelled");
      return std::nullopt;
    }
    std::vector<Dof6> f(nn, Dof6{});
    CaseResult r;
    r.name = c.name;
    const auto addForce = [&](int node, const glm::dvec3& F) {
      for (int k = 0; k < 3; ++k)
        f[node][k] += F[k];
      r.appliedN += F;
      r.appliedMomentNmm += glm::cross(m.nodes[node], F);
    };
    for (const auto& [node, v] : c.nodal) {
      addForce(node, glm::dvec3(v[0], v[1], v[2]));
      for (int k = 0; k < 3; ++k)
        f[node][3 + k] += v[3 + k];
      r.appliedMomentNmm += glm::dvec3(v[3], v[4], v[5]);
    }
    // A force per length along an edge: half to each end, and the moments
    // Allman's membrane takes it with (its midside share through the
    // drilling rotations), so an edge in tension is the uniform stress
    // exactly.
    for (const EdgeLoad& el : c.edges) {
      const glm::dvec3 d = m.nodes[el.b] - m.nodes[el.a];
      const double len = glm::length(d);
      const glm::dvec3 F = 0.5 * len * el.forcePerMm;
      addForce(el.a, F);
      addForce(el.b, F);
      glm::dvec3 n = m.normals.empty() ? glm::dvec3(0.0)
                                       : m.normals[el.a] + m.normals[el.b];
      if (glm::dot(n, n) > 0.0) {
        n = glm::normalize(n);
        const glm::dvec3 q = el.forcePerMm - glm::dot(el.forcePerMm, n) * n;
        const glm::dvec3 mb = (len / 12.0) * glm::dot(glm::cross(q, d), n) * n;
        for (int k = 0; k < 3; ++k) {
          f[el.b][3 + k] += mb[k];
          f[el.a][3 + k] -= mb[k];
        }
      }
    }
    for (const auto& [e, p] : c.pressure) {
      const Frame& fr = frames[e];
      const glm::dvec3 F = -p * fr.area / 3.0 * fr.e3;
      for (int k = 0; k < 3; ++k)
        addForce(m.tris[e][k], F);
    }
    if (glm::dot(c.gravity, c.gravity) > 0.0)
      for (size_t e = 0; e < m.tris.size(); ++e) {
        const double w =
            SectionOf(m, int(e)).massPerArea * frames[e].area / 3.0;
        for (int k = 0; k < 3; ++k)
          addForce(m.tris[e][k], w * c.gravity);
      }
    if (glm::dot(c.gravity, c.gravity) > 0.0)
      for (size_t t = 0; t < m.solid.tets.size(); ++t) {
        const auto& q = m.solid.tets[t];
        const glm::dvec3 a = m.nodes[q[1]] - m.nodes[q[0]],
                         b = m.nodes[q[2]] - m.nodes[q[0]],
                         d = m.nodes[q[3]] - m.nodes[q[0]];
        const double vol = std::abs(glm::dot(a, glm::cross(b, d))) / 6.0;
        const Material& mat = m.solid.materials[m.solid.tetMaterial.empty()
                                                    ? 0
                                                    : m.solid.tetMaterial[t]];
        const double mass = mat.densityTPerMM3 * vol;
        for (int k = 0; k < 10; ++k)
          addForce(q[k], (k < 4 ? -0.05 : 0.2) * mass * c.gravity);
      }
    // A tied node's load on its master.
    std::vector<Dof6> fc = f;
    for (const Tie& t : m.ties) {
      CarryLoad(num.arm[t.slave], f[t.slave].data(), fc[t.master].data());
      fc[t.slave] = Dof6{};
    }
    // The given translations' forces on the free rotations, moved to the
    // load's side.
    const size_t caseIndex = out.size();
    if (given)
      for (size_t e = 0; e < m.tris.size(); ++e) {
        const std::array<int, 3>& t = m.tris[e];
        for (int a = 0; a < 18; ++a) {
          double s = 0.0;
          for (int b = 0; b < 18; ++b)
            if (b % 6 < 3)
              s += ke[e][a * 18 + b] *
                   (*given)[caseIndex].translation[t[b / 6]][b % 6];
          fc[t[a / 6]][a % 6] -= s;
        }
      }
    Eigen::VectorXd F = Eigen::VectorXd::Zero(num.dofs);
    for (size_t i = 0; i < nn; ++i)
      for (int k = 0; k < 6; ++k)
        if (num.index[i][k] >= 0)
          F(num.index[i][k]) += fc[i][k];
    Eigen::VectorXd x =
        num.dofs > 0 ? Eigen::VectorXd(ldlt.solve(F)) : Eigen::VectorXd();
    // Iterative refinement on the same factor: a wall many times another's
    // (an endplate beside a skin) puts K's condition where the factor's
    // rounding shows; a step or two takes it back to the arithmetic's.
    const double fn = F.norm();
    for (int step = 0; step < 3 && x.allFinite() && fn > 0.0; ++step) {
      const Eigen::VectorXd res = F - K.selfadjointView<Eigen::Lower>() * x;
      if (res.norm() <= 1e-12 * fn)
        break;
      x += ldlt.solve(res);
    }
    if (!x.allFinite()) {
      Fail(error, "the shell's solve did not finish (a value not finite)");
      return std::nullopt;
    }
    const Eigen::VectorXd res =
        num.dofs > 0
            ? Eigen::VectorXd(K.selfadjointView<Eigen::Lower>() * x - F)
            : Eigen::VectorXd();
    r.residual = fn > 0.0 ? res.norm() / fn : 0.0;
    if (r.residual > 1e-6) {
      char buf[240];
      std::snprintf(buf, sizeof buf,
                    "the shell's solve left a residual of %.3g of the load "
                    "(accepted: 1e-6): its stiffness is near singular",
                    r.residual);
      Fail(error, buf);
      return std::nullopt;
    }
    r.u.assign(nn, Dof6{});
    for (size_t i = 0; i < nn; ++i)
      for (int k = 0; k < 6; ++k)
        if (num.index[i][k] >= 0)
          r.u[i][k] = x(num.index[i][k]);
    if (given)
      for (size_t i = 0; i < nn; ++i)
        for (int k = 0; k < 3; ++k)
          r.u[i][k] = (*given)[caseIndex].translation[i][k];
    for (const Tie& t : m.ties)
      Carried(num.arm[t.slave], r.u[t.master].data(), r.u[t.slave].data());

    // Internal forces: the reactions, and each element's strains.
    std::vector<Dof6> fint(nn, Dof6{});
    r.membrane.resize(m.tris.size());
    r.bending.resize(m.tris.size());
    r.shear.resize(m.tris.size());
    std::vector<Stress> sT(nn, Stress{}), sM(nn, Stress{}), sB(nn, Stress{});
    std::vector<double> wsum(nn, 0.0);
    for (size_t e = 0; e < m.tris.size(); ++e) {
      const std::array<int, 3>& t = m.tris[e];
      double ug[18], ul[18];
      for (int k = 0; k < 3; ++k)
        for (int d = 0; d < 6; ++d)
          ug[6 * k + d] = r.u[t[k]][d];
      for (int a = 0; a < 18; ++a) {
        double s = 0.0;
        for (int b = 0; b < 18; ++b)
          s += ke[e][a * 18 + b] * ug[b];
        fint[t[a / 6]][a % 6] += s;
      }
      const Frame& fr = frames[e];
      VecToLocal(fr, ug, ul);
      const Section& section = SectionOf(m, int(e));
      const Stiffness sec = ElementStiffnessOf(section, fr);
      Ops o;
      const double cen[3] = {1.0 / 3, 1.0 / 3, 1.0 / 3};
      MembraneAt(fr, cen, o);
      double bk[3][18];
      CurvatureOf(fr, bk);
      double bs[2][18];
      ShearAt(fr, 1.0 / 3, 1.0 / 3, bs);
      double eps[3]{}, kap[3]{}, gam[2]{};
      for (int d = 0; d < 18; ++d) {
        for (int q = 0; q < 3; ++q) {
          eps[q] += o.bm[q][d] * ul[d];
          kap[q] += bk[q][d] * ul[d];
        }
        gam[0] += bs[0][d] * ul[d];
        gam[1] += bs[1][d] * ul[d];
      }
      const double tt = sec.thicknessMm;
      const double stab =
          tt * tt / (tt * tt + kShearStabilisation * fr.longest * fr.longest);
      for (int q = 0; q < 3; ++q) {
        double nq = 0.0, mq = 0.0;
        for (int p = 0; p < 3; ++p) {
          nq += sec.A[3 * q + p] * eps[p] + sec.B[3 * q + p] * kap[p];
          mq += sec.B[3 * q + p] * eps[p] + sec.D[3 * q + p] * kap[p];
        }
        r.membrane[e][q] = nq;
        r.bending[e][q] = mq;
      }
      for (int q = 0; q < 2; ++q)
        r.shear[e][q] =
            stab * (sec.S[2 * q] * gam[0] + sec.S[2 * q + 1] * gam[1]);
      // Surface stresses: the strain at z = +-t/2 through Q (a laminate's
      // through the ply there, turned into the element's axes).
      double sl[3][3]; // top, mid, bottom; local xx yy xy
      const double zs[3] = {0.5 * tt, 0.0, -0.5 * tt};
      for (int s = 0; s < 3; ++s) {
        double ez[3];
        for (int q = 0; q < 3; ++q)
          ez[q] = eps[q] + zs[s] * kap[q];
        std::array<double, 9> Qz = section.Q;
        if (section.Layered()) {
          // The ply at z: the top's top ply, the bottom's bottom, the
          // middle's the one the mid-surface lies in (the upper at a
          // boundary).
          double z0 = -0.5 * tt;
          size_t at = 0;
          for (size_t k = 0; k < section.plies.size(); ++k) {
            const double z1 = z0 + section.plies[k].thicknessMm;
            if (zs[s] >= z0 - 1e-12 * tt)
              at = k;
            z0 = z1;
          }
          if (s == 2)
            at = 0;
          const Ply& ply = section.plies[at];
          Qz = PlyStiffnessAt(section.plyMaterials[ply.material],
                              angles::ToRadians(ply.angleDeg) + fr.phi);
        }
        for (int q = 0; q < 3; ++q) {
          double v = 0.0;
          for (int p = 0; p < 3; ++p)
            v += Qz[3 * q + p] * ez[p];
          sl[s][q] = v;
        }
      }
      // Each ply's stress in its own axes at its bottom and top, and its
      // failure indices.
      if (section.Layered()) {
        const int si = m.triSection.empty() ? 0 : m.triSection[e];
        if (r.plies.empty())
          r.plies.resize(m.sections.size());
        std::vector<PlyPeak>& peaks = r.plies[si];
        if (peaks.empty())
          peaks.resize(section.plies.size());
        const glm::dvec3 mid =
            (m.nodes[t[0]] + m.nodes[t[1]] + m.nodes[t[2]]) / 3.0;
        double z0 = -0.5 * tt;
        for (size_t k = 0; k < section.plies.size(); ++k) {
          const Ply& ply = section.plies[k];
          const PlyMaterial& pm = section.plyMaterials[ply.material];
          const double th = angles::ToRadians(ply.angleDeg) + fr.phi;
          const std::array<double, 9> q = PlyStiffness(pm);
          PlyPeak& pk = peaks[k];
          for (const double z : {z0, z0 + ply.thicknessMm}) {
            const std::array<double, 3> e12 = StrainToPly(
                {eps[0] + z * kap[0], eps[1] + z * kap[1], eps[2] + z * kap[2]},
                th);
            const double s1 = q[0] * e12[0] + q[1] * e12[1];
            const double s2 = q[3] * e12[0] + q[4] * e12[1];
            const double t12 = q[8] * e12[2];
            pk.sigma1Max = std::max(pk.sigma1Max, s1);
            pk.sigma1Min = std::min(pk.sigma1Min, s1);
            pk.sigma2Max = std::max(pk.sigma2Max, s2);
            pk.sigma2Min = std::min(pk.sigma2Min, s2);
            pk.tau12Max = std::max(pk.tau12Max, std::abs(t12));
            const PlyFailure fl = PlyFailureOf(pm, s1, s2, t12);
            if (pm.strengths &&
                (pk.maxStressElement < 0 || fl.maxStress > pk.maxStress)) {
              pk.maxStress = fl.maxStress;
              pk.mode = fl.mode;
              pk.maxStressElement = static_cast<int>(e);
              pk.maxStressAt = mid;
            }
            if (pm.strengths &&
                (pk.tsaiWuElement < 0 || fl.tsaiWu > pk.tsaiWu)) {
              pk.tsaiWu = fl.tsaiWu;
              pk.tsaiWuElement = static_cast<int>(e);
              pk.tsaiWuAt = mid;
            }
          }
          z0 += ply.thicknessMm;
        }
        // A sandwich: its core's shear stress, the section's shear force
        // over the lever between the faces (Allen), and its faces'
        // wrinkling (Hoff and Mautner)
        // (docs/simulation/README.md#a-cores-strength).
        if (const CoreLever lever = CoreLeverOf(section); lever.core >= 0) {
          if (r.sandwich.empty())
            r.sandwich.resize(m.sections.size());
          if (!r.sandwich[si]) {
            SandwichPeak fresh;
            fresh.corePly = lever.core;
            fresh.leverMm = lever.d;
            r.sandwich[si] = fresh;
          }
          SandwichPeak& sw = *r.sandwich[si];
          const Ply& cp = section.plies[lever.core];
          const PlyMaterial& cm = section.plyMaterials[cp.material];
          const double thc = angles::ToRadians(cp.angleDeg) + fr.phi;
          const double cc = std::cos(thc), sc = std::sin(thc);
          const double qx = r.shear[e][0], qy = r.shear[e][1];
          const double tauL = (cc * qx + sc * qy) / lever.d;
          const double tauW = (-sc * qx + cc * qy) / lever.d;
          sw.tauLMax = std::max(sw.tauLMax, std::abs(tauL));
          sw.tauWMax = std::max(sw.tauWMax, std::abs(tauW));
          if (cm.coreStrengths) {
            sw.shearRead = true;
            const double index = std::hypot(tauL / cm.tauL, tauW / cm.tauW);
            if (sw.shearElement < 0 || index > sw.shearIndex) {
              sw.shearIndex = index;
              sw.shearElement = static_cast<int>(e);
              sw.shearAt = mid;
            }
          }
          if (cm.e3 > 0.0) {
            sw.wrinklingRead = true;
            double zf = -0.5 * tt;
            for (size_t k = 0; k < section.plies.size(); ++k) {
              const Ply& ply = section.plies[k];
              const double z0f = zf;
              zf += ply.thicknessMm;
              if (static_cast<int>(k) == lever.core)
                continue;
              const PlyMaterial& pm = section.plyMaterials[ply.material];
              const double th = angles::ToRadians(ply.angleDeg) + fr.phi;
              const std::array<double, 9> q = PlyStiffness(pm);
              for (const double z : {z0f, zf}) {
                const std::array<double, 3> e12 =
                    StrainToPly({eps[0] + z * kap[0], eps[1] + z * kap[1],
                                 eps[2] + z * kap[2]},
                                th);
                const double sig[2] = {q[0] * e12[0] + q[1] * e12[1],
                                       q[3] * e12[0] + q[4] * e12[1]};
                for (int a = 0; a < 2; ++a) {
                  if (!(sig[a] < 0.0))
                    continue;
                  // The core's transverse shear modulus in the direction
                  // the face is pressed along.
                  const double rel =
                      th + (a == 1 ? 0.5 * std::numbers::pi : 0.0) - thc;
                  const double gc = cm.g13 * std::cos(rel) * std::cos(rel) +
                                    cm.g23 * std::sin(rel) * std::sin(rel);
                  const double ef = a == 0 ? pm.e1 : pm.e2;
                  const double critical = 0.5 * std::cbrt(ef * cm.e3 * gc);
                  const double index = -sig[a] / critical;
                  if (sw.wrinklingElement < 0 || index > sw.wrinkling) {
                    sw.wrinkling = index;
                    sw.wrinklingPly = static_cast<int>(k);
                    sw.wrinklingElement = static_cast<int>(e);
                    sw.wrinklingAt = mid;
                  }
                }
              }
            }
          }
        }
      }
      const Stress gT = Tensor(fr, sl[0]), gM = Tensor(fr, sl[1]),
                   gB = Tensor(fr, sl[2]);
      for (int k = 0; k < 3; ++k) {
        const int nd = t[k];
        wsum[nd] += fr.area;
        for (int q = 0; q < 6; ++q) {
          sT[nd][q] += fr.area * gT[q];
          sM[nd][q] += fr.area * gM[q];
          sB[nd][q] += fr.area * gB[q];
        }
      }
    }
    if (m.solid.On()) {
      const int first = m.solid.firstNode;
      r.solidStress.assign(nn - first, Stress{});
      std::vector<double> vsum(nn - first, 0.0);
      // tet10 corners and midsides in natural coordinates.
      static const double kAt[10][3] = {
          {0, 0, 0},     {1, 0, 0},     {0, 1, 0},   {0, 0, 1},
          {0.5, 0, 0},   {0.5, 0.5, 0}, {0, 0.5, 0}, {0, 0, 0.5},
          {0.5, 0, 0.5}, {0, 0.5, 0.5}};
      for (size_t t = 0; t < m.solid.tets.size(); ++t) {
        const auto& q = m.solid.tets[t];
        std::vector<double> k6 = SolidElement(m, int(t));
        double ug[60];
        for (int k = 0; k < 10; ++k)
          for (int d = 0; d < 6; ++d)
            ug[6 * k + d] = d < 3 ? r.u[q[k]][d] : 0.0;
        for (int a = 0; a < 60; ++a) {
          if (a % 6 >= 3)
            continue;
          double v = 0.0;
          for (int b = 0; b < 60; ++b)
            v += k6[a * 60 + b] * ug[b];
          fint[q[a / 6]][a % 6] += v;
        }
        std::array<glm::dvec3, 10> x, u;
        for (int k = 0; k < 10; ++k) {
          x[k] = m.nodes[q[k]];
          u[k] = glm::dvec3(r.u[q[k]][0], r.u[q[k]][1], r.u[q[k]][2]);
        }
        const Material& mat = m.solid.materials[m.solid.tetMaterial.empty()
                                                    ? 0
                                                    : m.solid.tetMaterial[t]];
        const glm::dvec3 a = x[1] - x[0], b = x[2] - x[0], d = x[3] - x[0];
        const double vol = std::abs(glm::dot(a, glm::cross(b, d))) / 6.0;
        for (int k = 0; k < 10; ++k) {
          const std::array<double, 6> sg = Tet10Stress(
              x, u, mat.youngMPa, mat.poisson, kAt[k][0], kAt[k][1], kAt[k][2]);
          const int at = q[k] - first;
          vsum[at] += vol;
          for (int c = 0; c < 6; ++c)
            r.solidStress[at][c] += vol * sg[c];
        }
      }
      for (size_t i = 0; i < vsum.size(); ++i)
        if (vsum[i] > 0.0)
          for (int c = 0; c < 6; ++c)
            r.solidStress[i][c] /= vsum[i];
    }
    r.reaction.assign(nn, Dof6{});
    for (const Hold& h : holds)
      for (int k = 0; k < 6; ++k)
        if (h.dof[k])
          r.reaction[h.node][k] = given && k < 3
                                      ? (*given)[caseIndex].reactionN[h.node][k]
                                      : fint[h.node][k] - f[h.node][k];
    r.top.resize(nn);
    r.mid.resize(nn);
    r.bottom.resize(nn);
    r.vmTop.resize(nn);
    r.vmMid.resize(nn);
    r.vmBottom.resize(nn);
    for (size_t i = 0; i < nn; ++i) {
      const double w = wsum[i] > 0.0 ? 1.0 / wsum[i] : 0.0;
      for (int q = 0; q < 6; ++q) {
        r.top[i][q] = sT[i][q] * w;
        r.mid[i][q] = sM[i][q] * w;
        r.bottom[i][q] = sB[i][q] * w;
      }
      r.vmTop[i] = VonMises(r.top[i]);
      r.vmMid[i] = VonMises(r.mid[i]);
      r.vmBottom[i] = VonMises(r.bottom[i]);
    }
    out.push_back(std::move(r));
  }
  if (statsOut)
    *statsOut = st;
  return out;
}

#ifdef HAVE_SPECTRA
namespace {
// (K - sigma M)^-1, both lower triangles, as Spectra's shift-invert takes it.
class ShiftInvert {
public:
  using Scalar = double;
  ShiftInvert(const SpMat& k, const SpMat& m) : k_(k), m_(m) {}
  Eigen::Index rows() const { return k_.rows(); }
  Eigen::Index cols() const { return k_.rows(); }
  void set_shift(const Scalar& sigma) {
    if (sigma == 0.0)
      solver_.compute(k_);
    else {
      const SpMat a = k_ - sigma * m_;
      solver_.compute(a);
    }
    ok_ = solver_.info() == Eigen::Success;
  }
  bool ok() const { return ok_; }
  void perform_op(const Scalar* xIn, Scalar* yOut) const {
    Eigen::Map<const Eigen::VectorXd> x(xIn, k_.rows());
    Eigen::Map<Eigen::VectorXd> y(yOut, k_.rows());
    y = solver_.solve(x);
  }

private:
  const SpMat& k_;
  const SpMat& m_;
  Ldlt solver_;
  bool ok_ = false;
};
} // namespace
#endif

std::optional<std::vector<Mode>>
SolveModes(const Model& m, const std::vector<Hold>& holds, int numModes,
           std::string* error, const Options& options, double* massKg,
           SolveStats* statsOut) {
#ifndef HAVE_SPECTRA
  (void)m, (void)holds, (void)numModes, (void)options, (void)massKg,
      (void)statsOut;
  Fail(error, "built without Spectra: no modal solve");
  return std::nullopt;
#else
  SolveStats st;
  std::vector<Frame> frames;
  if (!Frames(m, frames, error))
    return std::nullopt;
  if (const std::string free = FreeRigidMotion(m, holds); !free.empty()) {
    Fail(error, "the shell " + free + ": hold it with another support");
    return std::nullopt;
  }
  if (!CheckTies(m, holds, error))
    return std::nullopt;
  const auto t0 = std::chrono::steady_clock::now();
  const Numbering num = Number(m, holds);
  st.dofs = static_cast<size_t>(num.dofs);
  SpMat K = LowerPattern(num);
  SpMat M = K;
  AddLower(m, num, K, [&](int e) {
    return ToWorld(frames[e], LocalStiffness(frames[e], SectionOf(m, e)));
  });
  AddLower(m, num, M, [&](int e) { return ElementMass(m, e); });
  // A solid tied to the shell (docs/simulation/README.md
  // #a-shell-tied-to-a-solid): its tets' stiffness and mass, its surface
  // carried by the shell through the same ties.
  const size_t nn = m.nodes.size();
  std::vector<double> nodeMass(nn, 0.0);
  if (m.solid.On()) {
    AddSolids(m, num, K);
    AddSolidMasses(m, num, M, nodeMass);
  }
  st.assembleSeconds = Since(t0);
  // The factor is the shift-invert's; sized and refused as a static one.
  st.factorNonZeros = FactorNonZeros(K);
  st.factorBytes = FactorBytes(st.factorNonZeros, st.dofs);
  const uint64_t kBytes = static_cast<uint64_t>(K.nonZeros()) * 24;
  TraceMemoryEstimate("shell_modal", st.dofs, 0, st.factorBytes + kBytes);
  if (options.factorLimitBytes > 0 &&
      st.factorBytes + kBytes > options.factorLimitBytes) {
    Fail(error,
         RefuseForMemory(
             {"shell_modal", st.dofs, 0, st.factorBytes + kBytes,
              options.factorLimitBytes,
              "the shell model's modal solve (" + std::to_string(st.dofs) +
                  " degrees of freedom) would take " +
                  Gb(double(st.factorBytes + kBytes)) + ", over the " +
                  Gb(double(options.factorLimitBytes)) +
                  " this run may use; a coarser mesh size solves it",
              options.factorLimitFromMachine}));
    return std::nullopt;
  }
  const int n = num.dofs;
  const int nev = std::min(numModes, n - 1);
  if (nev < 1) {
    Fail(error, "the shell model is too small for the modes asked");
    return std::nullopt;
  }
  const int ncv = std::min(std::max(2 * nev + 1, 20), n);
  ShiftInvert op(K, M);
  Spectra::SparseSymMatProd<double> bop(M);
  Spectra::SymGEigsShiftSolver<ShiftInvert, Spectra::SparseSymMatProd<double>,
                               Spectra::GEigsMode::ShiftInvert>
      geigs(op, bop, nev, ncv, 0.0);
  if (!op.ok()) {
    Fail(error, "the shell's stiffness did not factor: a part the supports "
                "do not hold");
    return std::nullopt;
  }
  try {
    geigs.init();
    geigs.compute(Spectra::SortRule::LargestMagn, 1000, 1e-10,
                  Spectra::SortRule::SmallestAlge);
  } catch (const std::exception& e) {
    Fail(error, std::string("the shell's eigensolve failed: ") + e.what());
    return std::nullopt;
  }
  if (geigs.info() != Spectra::CompInfo::Successful) {
    Fail(error, "the shell's eigensolve did not converge");
    return std::nullopt;
  }
  const Eigen::VectorXd evals = geigs.eigenvalues();
  const Eigen::MatrixXd evecs = geigs.eigenvectors();
  // Each node's translational mass (the consistent mass's row sum).
  double total = 0.0;
  for (const double w : nodeMass)
    total += w; // the tied solids'
  for (size_t e = 0; e < m.tris.size(); ++e) {
    const double w = SectionOf(m, int(e)).massPerArea * frames[e].area / 3.0;
    for (int k = 0; k < 3; ++k)
      nodeMass[m.tris[e][k]] += w;
    total += 3.0 * w;
  }
  if (massKg)
    *massKg = total * 1000.0;
  std::vector<Mode> modes;
  std::vector<int> order(evals.size());
  std::iota(order.begin(), order.end(), 0);
  std::sort(order.begin(), order.end(),
            [&](int a, int b) { return evals(a) < evals(b); });
  for (int q : order) {
    const Eigen::VectorXd phi = evecs.col(q);
    Mode md;
    md.frequencyHz = std::sqrt(std::max(evals(q), 0.0)) / (2.0 * M_PI);
    md.shape.assign(nn, Dof6{});
    double top = 0.0;
    glm::dvec3 part(0.0);
    for (size_t i = 0; i < nn; ++i) {
      const int carrier = num.master[i];
      Dof6 mine{};
      for (int k = 0; k < 6; ++k)
        if (num.index[carrier][k] >= 0)
          mine[k] = phi(num.index[carrier][k]);
      if (carrier != static_cast<int>(i))
        Carried(num.arm[i], Dof6(mine).data(), mine.data());
      md.shape[i] = mine;
      const glm::dvec3 u(md.shape[i][0], md.shape[i][1], md.shape[i][2]);
      top = std::max(top, glm::length(u));
      part += nodeMass[i] * u;
    }
    const double modal = phi.dot(M.selfadjointView<Eigen::Lower>() * phi);
    if (modal > 0.0)
      md.effectiveMassKg = 1000.0 * part * part / modal;
    if (top > 0.0)
      for (Dof6& d : md.shape)
        for (double& v : d)
          v /= top;
    modes.push_back(std::move(md));
  }
  if (statsOut)
    *statsOut = st;
  return modes;
#endif
}

#else // !HAVE_FEM_SOLVER

std::optional<std::vector<CaseResult>>
SolveStatic(const Model&, const std::vector<Hold>&, const std::vector<Case>&,
            std::string* error, const Options&, SolveStats*) {
  Fail(error, "built without Eigen: no shell solve");
  return std::nullopt;
}
std::optional<std::vector<Mode>> SolveModes(const Model&,
                                            const std::vector<Hold>&, int,
                                            std::string* error, const Options&,
                                            double*, SolveStats*) {
  Fail(error, "built without Eigen: no shell solve");
  return std::nullopt;
}

#endif

} // namespace fem::shell
