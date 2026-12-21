// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/fem/FemSolver.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <iterator>
#include <limits>
#include <map>

#ifdef HAVE_FEM_SOLVER
#include "common/Logger.h"
#include "core/Parallel.h"
#include "core/fem/Calculix.h" // AvailableMemoryBytes
#include "core/fem/FemMemory.h"
#include "core/fem/FemSolverInternal.h"
#include "core/fem/FemTopo.h" // TopoLinearSolver, the external solver's seam

#include <Eigen/Dense>
#include <Eigen/IterativeLinearSolvers>
#include <Eigen/SparseCholesky>
#include <Eigen/SparseCore>
#endif

#ifdef HAVE_SPECTRA
#include <Spectra/MatOp/SparseCholesky.h>
#include <Spectra/MatOp/SparseSymMatProd.h>
#include <Spectra/SymGEigsShiftSolver.h>
#include <Spectra/SymGEigsSolver.h>
#endif

namespace fem {

#ifdef HAVE_FEM_SOLVER

bool SolverAvailable() { return true; }
#ifdef HAVE_SPECTRA
bool ModalAvailable() { return true; }
#else
bool ModalAvailable() { return false; }
#endif

// The element math (shape functions, Gauss rules, elasticity matrix) and the
// system-building helpers live in FemSolverInternal.h, shared with the
// topology-optimization loop (FemTopo.cpp).
using namespace internal;

std::array<double, 900> Tet10Stiffness(const std::array<glm::dvec3, 10>& nodes,
                                       double youngMPa, double poisson) {
  Vector3d X[10];
  for (int i = 0; i < 10; ++i)
    X[i] = Vector3d(nodes[i].x, nodes[i].y, nodes[i].z);
  const auto D = Elasticity(youngMPa, poisson);
  Eigen::Matrix<double, 30, 30> Ke = Eigen::Matrix<double, 30, 30>::Zero();
  for (const auto& g : kTetGauss) {
    Eigen::Matrix<double, 6, 30> B;
    const double detJ = StrainDisp(X, g[0], g[1], g[2], B);
    Ke += (kTetW * std::abs(detJ)) * (B.transpose() * D * B);
  }
  std::array<double, 900> out;
  for (int i = 0; i < 30; ++i)
    for (int j = 0; j < 30; ++j)
      out[i * 30 + j] = Ke(i, j);
  return out;
}

std::array<double, 6> Tet10Stress(const std::array<glm::dvec3, 10>& nodes,
                                  const std::array<glm::dvec3, 10>& disp,
                                  double youngMPa, double poisson, double r,
                                  double s, double t) {
  Vector3d X[10];
  Eigen::Matrix<double, 30, 1> ue;
  for (int i = 0; i < 10; ++i) {
    X[i] = Vector3d(nodes[i].x, nodes[i].y, nodes[i].z);
    ue(3 * i + 0) = disp[i].x;
    ue(3 * i + 1) = disp[i].y;
    ue(3 * i + 2) = disp[i].z;
  }
  Eigen::Matrix<double, 6, 30> B;
  StrainDisp(X, r, s, t, B);
  const Eigen::Matrix<double, 6, 1> sig =
      Elasticity(youngMPa, poisson) * (B * ue);
  return {sig(0), sig(1), sig(2), sig(3), sig(4), sig(5)};
}

std::optional<FemResults> Solve(const FemMesh& mesh, const Material& material,
                                const std::vector<int>& fixedNodes,
                                const std::vector<FaceLoad>& loads,
                                std::string* error,
                                const glm::dvec3& gravityAccel) {
  return Solve(mesh, std::vector<Material>{material}, fixedNodes, loads, error,
               gravityAccel);
}

std::optional<FemResults>
Solve(const FemMesh& mesh, const std::vector<Material>& byDomain,
      const std::vector<int>& fixedNodes, const std::vector<FaceLoad>& loads,
      std::string* error, const glm::dvec3& gravityAccel) {
  auto all =
      SolveCases(mesh, byDomain, fixedNodes, {loads}, error, gravityAccel);
  if (!all)
    return std::nullopt;
  return std::move(all->front());
}

namespace {

// The relative residual |K u - f| / |f| an iterative answer (and a direct
// one) is held to before it is used.
constexpr double kAcceptResidual = 1e-6;

// A planted element bug, for the reference suite's check that it can see
// one (docs/simulation/README.md#reference-cases): with
// LOBOLE_TEST_PLANT_GAUSS_WEIGHT set, the static solve's stiffness weighs
// the first of a tet10's four Gauss points 1.25 times. Read once; 1 always
// but under that switch.
double PlantedGaussWeight() {
  static const double w =
      std::getenv("LOBOLE_TEST_PLANT_GAUSS_WEIGHT") ? 1.25 : 1.0;
  return w;
}

// What holds a mesh, as the reduced system SolveCases and SolveBuckling both
// solve in: each held node's DOF in its own frame (R's columns; a node also
// fixed is fixed, all three held, its frame immaterial), a tie's master
// eliminated in terms of its slaves, and the free DOF compacted.
struct TieElim {
  int master = -1;                            // full DOF index
  std::vector<std::pair<int, double>> slaves; // full DOF, factor
};
struct Reduction {
  int nNodes = 0;
  // Each held DOF's displacement in its node's frame (zero but on a
  // prescribed displacement), and whether any is not zero.
  std::vector<double> prescribed;
  bool anyPrescribed = false;
  std::vector<int> frameOf;
  std::vector<Eigen::Matrix3d> frames;
  std::vector<TieElim> elims;
  std::vector<int> tieOfDof;
  DofMap dofs;
  bool AnyFrame() const { return !frames.empty(); }
  // A full DOF as free ones: itself, a tie's master as its slaves, a held
  // one as nothing.
  void Expand(int d, std::vector<std::pair<int, double>>& out) const {
    out.clear();
    if (dofs.map[d] >= 0)
      out.push_back({dofs.map[d], 1.0});
    else if (tieOfDof[d] >= 0)
      for (const auto& [sd, f] : elims[tieOfDof[d]].slaves)
        out.push_back({dofs.map[sd], f});
  }
  // A node's local vector from its x, y, z one, and back.
  Vector3d ToLocal(int n, const Vector3d& v) const {
    return frameOf[n] < 0 ? v : Vector3d(frames[frameOf[n]].transpose() * v);
  }
  Vector3d ToGlobal(int n, const Vector3d& v) const {
    return frameOf[n] < 0 ? v : Vector3d(frames[frameOf[n]] * v);
  }
  // An element matrix in x, y, z taken into the frames its held nodes are
  // held in (T^T Ke T), as the reduced system holds them.
  void Rotate(const std::array<int, 10>& tet,
              Eigen::Matrix<double, 30, 30>& Ke) const {
    if (!AnyFrame())
      return;
    bool rotated = false;
    Eigen::Matrix<double, 30, 30> T = Eigen::Matrix<double, 30, 30>::Identity();
    for (int i = 0; i < 10; ++i)
      if (frameOf[tet[i]] >= 0) {
        T.block<3, 3>(3 * i, 3 * i) = frames[frameOf[tet[i]]];
        rotated = true;
      }
    if (rotated)
      Ke = T.transpose() * Ke * T;
  }
  // Whether any of the element's DOF is a tie's master.
  bool Tied(const std::array<int, 10>& tet) const {
    if (elims.empty())
      return false;
    for (int a = 0; a < 30; ++a)
      if (tieOfDof[3 * tet[a / 3] + (a % 3)] >= 0)
        return true;
    return false;
  }
  // Every (row, column, value) an element matrix, already rotated, puts in
  // the reduced system, in the order its entries are summed: held DOF are
  // skipped, and a tie's master spreads over its slaves. `lowerOnly` keeps
  // the entries on and below the diagonal.
  template <typename Emit>
  void ForEachEntry(const std::array<int, 10>& tet,
                    const Eigen::Matrix<double, 30, 30>& Ke, bool lowerOnly,
                    Emit&& emit) const {
    if (Tied(tet)) {
      std::array<std::vector<std::pair<int, double>>, 30> ex;
      for (int a = 0; a < 30; ++a)
        Expand(3 * tet[a / 3] + (a % 3), ex[a]);
      for (int a = 0; a < 30; ++a)
        for (const auto& [ga, fa] : ex[a])
          for (int b = 0; b < 30; ++b)
            for (const auto& [gb, fb] : ex[b])
              if (!lowerOnly || gb <= ga)
                emit(ga, gb, fa * fb * Ke(a, b));
      return;
    }
    for (int a = 0; a < 30; ++a) {
      const int ga = dofs.map[3 * tet[a / 3] + (a % 3)];
      if (ga < 0)
        continue;
      for (int b = 0; b < 30; ++b) {
        const int gb = dofs.map[3 * tet[b / 3] + (b % 3)];
        if (gb < 0 || (lowerOnly && gb > ga))
          continue;
        emit(ga, gb, Ke(a, b));
      }
    }
  }
  // An element matrix in x, y, z scattered into the reduced system as
  // triplets: what the assembly was before it was built in place, kept for
  // the test that holds the two equal (ReducedStiffnessForTest).
  void Scatter(const std::array<int, 10>& tet, Eigen::Matrix<double, 30, 30> Ke,
               std::vector<Eigen::Triplet<double>>& out, bool lowerOnly) const {
    Rotate(tet, Ke);
    ForEachEntry(tet, Ke, lowerOnly, [&](int ga, int gb, double v) {
      out.emplace_back(ga, gb, v);
    });
  }
  // A vector over every node in x, y, z, reduced.
  Eigen::VectorXd Reduce(const Eigen::VectorXd& full) const {
    Eigen::VectorXd r = Eigen::VectorXd::Zero(dofs.nFree);
    for (int n = 0; n < nNodes; ++n) {
      const Vector3d v = ToLocal(n, full.segment<3>(3 * n));
      for (int k = 0; k < 3; ++k)
        if (dofs.map[3 * n + k] >= 0)
          r(dofs.map[3 * n + k]) += v(k);
        else if (tieOfDof[3 * n + k] >= 0)
          for (const auto& [sd, f] : elims[tieOfDof[3 * n + k]].slaves)
            r(dofs.map[sd]) += f * v(k);
    }
    return r;
  }
  // Node `n`'s displacement in x, y, z from a reduced one (a held DOF is
  // its prescribed value, zero but on a prescribed displacement).
  glm::dvec3 NodeDisplacement(const Eigen::VectorXd& u, int n) const {
    Vector3d d(0, 0, 0);
    for (int k = 0; k < 3; ++k) {
      const int g = dofs.map[3 * n + k];
      if (g >= 0)
        d(k) = u(g);
      else if (tieOfDof[3 * n + k] >= 0)
        for (const auto& [sd, f] : elims[tieOfDof[3 * n + k]].slaves)
          d(k) += f * u(dofs.map[sd]);
      else
        d(k) = prescribed[3 * n + k];
    }
    d = ToGlobal(n, d);
    return glm::dvec3(d(0), d(1), d(2));
  }
};

Reduction MakeReduction(const FemMesh& mesh, const Supports& supports) {
  Reduction red;
  const int nNodes = static_cast<int>(mesh.nodes.size());
  red.nNodes = nNodes;
  std::vector<char> isFixed(nNodes, 0);
  for (int n : supports.fixedNodes)
    if (n >= 0 && n < nNodes)
      isFixed[n] = 1;
  red.frameOf.assign(nNodes, -1);
  red.prescribed.assign(3 * nNodes, 0.0);
  std::vector<char> heldDof(3 * nNodes, 0);
  for (int n = 0; n < nNodes; ++n)
    if (isFixed[n])
      heldDof[3 * n] = heldDof[3 * n + 1] = heldDof[3 * n + 2] = 1;
  for (const HeldNode& h : supports.held) {
    if (h.node < 0 || h.node >= nNodes || isFixed[h.node])
      continue;
    if (red.frameOf[h.node] < 0) {
      Eigen::Matrix3d R;
      for (int k = 0; k < 3; ++k)
        R.col(k) = Vector3d(h.frame[k].x, h.frame[k].y, h.frame[k].z);
      red.frameOf[h.node] = static_cast<int>(red.frames.size());
      red.frames.push_back(R);
    }
    for (int k = 0; k < 3; ++k)
      if (h.held[k] && !heldDof[3 * h.node + k]) {
        heldDof[3 * h.node + k] = 1;
        red.prescribed[3 * h.node + k] = h.value[k];
        red.anyPrescribed = red.anyPrescribed || h.value[k] != 0.0;
      }
  }
  // Ties, eliminated in order. Each tie's terms are first written over the
  // DOF still free: a held DOF is zero, and an earlier tie's master is its
  // expansion. Its largest term is then the MASTER, eliminated as
  // u_m = sum_s f_s u_s over the others (f_s = -c_s / c_m), and substituted
  // into every earlier tie that names it as a slave -- so a DOF two pins
  // share (a bore split into two faces, both held from turning) keeps both
  // ties, and every tie's slaves are free DOF at the end. A tie left with one
  // term holds it; with none (it repeats earlier ones), nothing.
  red.tieOfDof.assign(3 * nNodes, -1);
  // Sorted by DOF, duplicates summed, terms that cancel to nothing dropped.
  const auto tidy = [](std::vector<std::pair<int, double>>& v, double scale) {
    std::sort(v.begin(), v.end(),
              [](const auto& a, const auto& b) { return a.first < b.first; });
    size_t w = 0;
    for (size_t i = 0; i < v.size();) {
      std::pair<int, double> t = v[i++];
      while (i < v.size() && v[i].first == t.first)
        t.second += v[i++].second;
      if (std::abs(t.second) > 1e-12 * scale)
        v[w++] = t;
    }
    v.resize(w);
  };
  // `d` is no longer free: every earlier tie naming it as a slave takes
  // `expr` (its value over free DOF; empty when it is held) instead.
  const auto substitute = [&](int d,
                              const std::vector<std::pair<int, double>>& expr) {
    for (TieElim& e : red.elims) {
      const auto it =
          std::find_if(e.slaves.begin(), e.slaves.end(),
                       [d](const auto& sf) { return sf.first == d; });
      if (it == e.slaves.end())
        continue;
      const double f = it->second;
      double scale = 0.0;
      for (const auto& [sd, sf] : e.slaves)
        scale = std::max(scale, std::abs(sf));
      e.slaves.erase(it);
      for (const auto& [xd, xf] : expr)
        e.slaves.push_back({xd, f * xf});
      tidy(e.slaves, scale);
    }
  };
  for (const Tie& tie : supports.ties) {
    std::vector<std::pair<int, double>> live;
    double scale = 0.0;
    for (const Tie::Entry& e : tie.entries) {
      if (e.node < 0 || e.node >= nNodes || e.k < 0 || e.k > 2 ||
          red.frameOf[e.node] < 0 || e.coef == 0.0)
        continue;
      const int d = 3 * e.node + e.k;
      scale = std::max(scale, std::abs(e.coef));
      if (red.tieOfDof[d] >= 0)
        for (const auto& [sd, f] : red.elims[red.tieOfDof[d]].slaves)
          live.push_back({sd, e.coef * f});
      else if (!heldDof[d])
        live.push_back({d, e.coef});
    }
    tidy(live, scale);
    if (live.empty())
      continue;
    if (live.size() == 1) {
      heldDof[live[0].first] = 1;
      substitute(live[0].first, {});
      continue;
    }
    size_t m = 0;
    for (size_t i = 1; i < live.size(); ++i)
      if (std::abs(live[i].second) > std::abs(live[m].second))
        m = i;
    TieElim te;
    te.master = live[m].first;
    for (size_t i = 0; i < live.size(); ++i)
      if (i != m)
        te.slaves.push_back({live[i].first, -live[i].second / live[m].second});
    heldDof[te.master] = 1;
    substitute(te.master, te.slaves);
    red.tieOfDof[te.master] = static_cast<int>(red.elims.size());
    red.elims.push_back(std::move(te));
  }
  // DOF reduction map: -1 for held DOFs, else a compacted free-DOF index.
  red.dofs.map.assign(3 * nNodes, -1);
  for (int d = 0; d < 3 * nNodes; ++d)
    if (!heldDof[d])
      red.dofs.map[d] = red.dofs.nFree++;
  return red;
}

// The reduced system built in place (docs/simulation/README.md
// #the-stiffness-assembly). Triplets were 900 an element, 16 bytes each,
// and setFromTriplets' transposed copy of them as much again: ~30 KB an
// element at the peak, where K itself is about 4. Here the pattern comes
// first, from the mesh's node adjacency, and the element matrices are
// summed into it.
//
// Every (row, column) the reduced system holds, as a compressed
// column-major matrix of zeros: all the free DOF of every two nodes one
// element shares (zeros among them, as the triplets kept them), and every
// pair of DOF a tied element's expansion names. `lowerOnly` keeps
// row >= column. Empty (0 x 0) when the count passes what Eigen's int
// indices hold. `Scalar` char is the pattern alone, for an ordering.
template <typename Scalar = double>
Eigen::SparseMatrix<Scalar>
ReducedPattern(const FemMesh& mesh, const Reduction& red, bool lowerOnly) {
  const int nNodes = red.nNodes;
  const int nFree = red.dofs.nFree;
  const std::vector<int>& map = red.dofs.map;
  const size_t nTets = mesh.tets.size();
  // The elements each node is in, in element order.
  std::vector<int64_t> nodeStart(static_cast<size_t>(nNodes) + 1, 0);
  for (const auto& tet : mesh.tets)
    for (int v : tet)
      ++nodeStart[static_cast<size_t>(v) + 1];
  for (int n = 0; n < nNodes; ++n)
    nodeStart[n + 1] += nodeStart[n];
  std::vector<int> nodeElems(static_cast<size_t>(nodeStart[nNodes]));
  {
    std::vector<int64_t> at(nodeStart.begin(), nodeStart.end() - 1);
    for (size_t t = 0; t < nTets; ++t)
      for (int v : mesh.tets[t])
        nodeElems[static_cast<size_t>(at[v]++)] = static_cast<int>(t);
  }
  // A tied element's pairs, by column then row: few (the elements on a
  // pin's bore), and each the whole of its expanded DOF set squared.
  std::vector<std::pair<int, int>> extra;
  if (!red.elims.empty()) {
    std::vector<std::pair<int, double>> ex;
    std::vector<int> set;
    for (const auto& tet : mesh.tets) {
      if (!red.Tied(tet))
        continue;
      set.clear();
      for (int a = 0; a < 30; ++a) {
        red.Expand(3 * tet[a / 3] + (a % 3), ex);
        for (const auto& [g, f] : ex)
          set.push_back(g);
      }
      std::sort(set.begin(), set.end());
      set.erase(std::unique(set.begin(), set.end()), set.end());
      for (int c : set)
        for (int r : set)
          if (!lowerOnly || r >= c)
            extra.push_back({c, r});
    }
    std::sort(extra.begin(), extra.end());
    extra.erase(std::unique(extra.begin(), extra.end()), extra.end());
  }
  std::vector<int64_t> extraStart(static_cast<size_t>(nFree) + 1, 0);
  for (const auto& [c, r] : extra)
    ++extraStart[static_cast<size_t>(c) + 1];
  for (int c = 0; c < nFree; ++c)
    extraStart[c + 1] += extraStart[c];

  // Column c's rows, for each column of node n: `fill` null counts them.
  std::vector<int64_t> count(static_cast<size_t>(nFree) + 1, 0);
  const auto columnsOf = [&](int n, std::vector<int>& nb,
                             std::vector<int>& rows, std::vector<int>& merged,
                             int* fill) {
    nb.clear();
    for (int64_t k = nodeStart[n]; k < nodeStart[n + 1]; ++k)
      for (int v : mesh.tets[static_cast<size_t>(nodeElems[k])])
        nb.push_back(v);
    std::sort(nb.begin(), nb.end());
    nb.erase(std::unique(nb.begin(), nb.end()), nb.end());
    // Free DOF numbers rise with 3 node + direction, so these are sorted.
    rows.clear();
    for (int m : nb)
      for (int k = 0; k < 3; ++k)
        if (map[3 * m + k] >= 0)
          rows.push_back(map[3 * m + k]);
    for (int k = 0; k < 3; ++k) {
      const int c = map[3 * n + k];
      if (c < 0)
        continue;
      const auto first = lowerOnly
                             ? std::lower_bound(rows.begin(), rows.end(), c)
                             : rows.begin();
      const auto* xb = extra.data() + extraStart[c];
      const auto* xe = extra.data() + extraStart[c + 1];
      if (xb == xe) {
        if (fill)
          std::copy(first, rows.end(), fill + count[c]);
        else
          count[static_cast<size_t>(c) + 1] = rows.end() - first;
        continue;
      }
      merged.clear();
      auto x = xb;
      for (auto it = first; it != rows.end() || x != xe;) {
        if (x == xe || (it != rows.end() && *it < x->second))
          merged.push_back(*it++);
        else if (it == rows.end() || x->second < *it)
          merged.push_back((x++)->second);
        else {
          merged.push_back(*it++);
          ++x;
        }
      }
      if (fill)
        std::copy(merged.begin(), merged.end(), fill + count[c]);
      else
        count[static_cast<size_t>(c) + 1] = static_cast<int64_t>(merged.size());
    }
  };
  constexpr size_t kNodeBlock = 1024;
  const size_t blocks =
      (static_cast<size_t>(nNodes) + kNodeBlock - 1) / kNodeBlock;
  const auto pass = [&](int* fill) {
    parallel::For(blocks, [&](size_t b) {
      std::vector<int> nb, rows, merged;
      const int lo = static_cast<int>(b * kNodeBlock);
      const int hi = std::min(nNodes, lo + static_cast<int>(kNodeBlock));
      for (int n = lo; n < hi; ++n)
        columnsOf(n, nb, rows, merged, fill);
    });
  };
  pass(nullptr);
  for (int c = 0; c < nFree; ++c)
    count[c + 1] += count[c];
  if (count[nFree] > std::numeric_limits<int>::max())
    return {};
  Eigen::SparseMatrix<Scalar> K(nFree, nFree);
  K.makeCompressed();
  K.resizeNonZeros(static_cast<Eigen::Index>(count[nFree]));
  int* outer = K.outerIndexPtr();
  for (int c = 0; c <= nFree; ++c)
    outer[c] = static_cast<int>(count[c]);
  pass(K.innerIndexPtr());
  std::fill(K.valuePtr(), K.valuePtr() + count[nFree], Scalar(0));
  return K;
}

// Every element's matrix, from `elementMatrix(t, Ke)` (false: a degenerate
// element), summed into `K`'s pattern (ReducedPattern's, same
// `lowerOnly`). Elements are computed in parallel chunks, then each column
// block sums its own entries, element by element in element order -- the
// order setFromTriplets summed the triplets in, so K is bit-for-bit what
// they built.
template <typename ElementMatrix>
bool AddElements(const FemMesh& mesh, const Reduction& red, bool lowerOnly,
                 ElementMatrix&& elementMatrix,
                 Eigen::SparseMatrix<double>& K) {
  const size_t nTets = mesh.tets.size();
  const int nFree = red.dofs.nFree;
  const std::vector<int>& map = red.dofs.map;
  const int* outer = K.outerIndexPtr();
  const int* inner = K.innerIndexPtr();
  double* val = K.valuePtr();
  const auto at = [&](int row, int col) -> double& {
    const int* p =
        std::lower_bound(inner + outer[col], inner + outer[col + 1], row);
    return val[p - inner];
  };
  constexpr size_t kChunk = 2048, kSub = 32;
  std::vector<Eigen::Matrix<double, 30, 30>> ke(std::min(kChunk, nTets));
  std::vector<char> ok(ke.size());
  const size_t colBlocks =
      std::min<size_t>(static_cast<size_t>(nFree), 2 * parallel::Workers());
  for (size_t first = 0; first < nTets; first += kChunk) {
    const size_t n = std::min(kChunk, nTets - first);
    parallel::For((n + kSub - 1) / kSub, [&](size_t s) {
      for (size_t e = s * kSub; e < std::min(n, (s + 1) * kSub); ++e) {
        ok[e] = elementMatrix(first + e, ke[e]);
        if (ok[e])
          red.Rotate(mesh.tets[first + e], ke[e]);
      }
    });
    for (size_t e = 0; e < n; ++e)
      if (!ok[e])
        return false;
    parallel::For(colBlocks, [&](size_t b) {
      const int lo = static_cast<int>(b * nFree / colBlocks);
      const int hi = static_cast<int>((b + 1) * nFree / colBlocks);
      for (size_t e = 0; e < n; ++e) {
        const auto& tet = mesh.tets[first + e];
        const Eigen::Matrix<double, 30, 30>& Ke = ke[e];
        if (red.Tied(tet)) {
          red.ForEachEntry(tet, Ke, lowerOnly, [&](int ga, int gb, double v) {
            if (gb >= lo && gb < hi)
              at(ga, gb) += v;
          });
          continue;
        }
        // One entry an element for each (row, column) here, so the order
        // within the element is free: by column, to skip the others'.
        int g[30];
        for (int a = 0; a < 30; ++a)
          g[a] = map[3 * tet[a / 3] + (a % 3)];
        for (int b = 0; b < 30; ++b) {
          const int gb = g[b];
          if (gb < lo || gb >= hi)
            continue;
          for (int a = 0; a < 30; ++a) {
            const int ga = g[a];
            if (ga < 0 || (lowerOnly && ga < gb))
              continue;
            at(ga, gb) += Ke(a, b);
          }
        }
      }
    });
  }
  return true;
}

// The CPU's iterative system: K's lower triangle in the fill-reducing
// order its incomplete Cholesky factor wants, P K P^T, and P. The order is
// Eigen's AMD on K's pattern alone (a byte an entry rather than K's
// twelve), which is the order IncompleteCholesky would have taken from K
// itself; K is built lower (AddElements) and moved into that order, and the
// factor is then taken in natural order, so it never holds a full copy of
// K of its own (docs/simulation/README.md#the-stiffness-assembly).
struct OrderedLower {
  Eigen::PermutationMatrix<Eigen::Dynamic, Eigen::Dynamic, int> P; // u_p = P u
  Eigen::SparseMatrix<double> K;                                   // lower
};
template <typename ElementMatrix>
bool BuildOrderedLower(const FemMesh& mesh, const Reduction& red,
                       ElementMatrix&& elementMatrix, OrderedLower& out,
                       std::string* why) {
  const int n = red.dofs.nFree;
  {
    Eigen::SparseMatrix<char> C = ReducedPattern<char>(mesh, red, false);
    if (C.rows() != n) {
      *why = "the stiffness matrix has more entries than its indices hold";
      return false;
    }
    Eigen::PermutationMatrix<Eigen::Dynamic, Eigen::Dynamic, int> pinv;
    Eigen::internal::minimum_degree_ordering(C, pinv);
    out.P = pinv.inverse();
  }
  Eigen::SparseMatrix<double> L = ReducedPattern(mesh, red, true);
  if (L.rows() != n) {
    *why = "the stiffness matrix has more entries than its indices hold";
    return false;
  }
  if (!AddElements(mesh, red, true, elementMatrix, L)) {
    *why = "mesh has a degenerate element";
    return false;
  }
  // Each entry (i, j) of the lower triangle to (p_i, p_j), the larger the
  // row, then every column sorted: its diagonal first, as the factor reads.
  const int* p = out.P.indices().data();
  const int* lo = L.outerIndexPtr();
  const int* li = L.innerIndexPtr();
  const double* lv = L.valuePtr();
  Eigen::SparseMatrix<double>& K = out.K;
  K.resize(n, n);
  K.makeCompressed();
  K.resizeNonZeros(L.nonZeros());
  int* outer = K.outerIndexPtr();
  std::fill(outer, outer + n + 1, 0);
  for (int c = 0; c < n; ++c)
    for (int k = lo[c]; k < lo[c + 1]; ++k)
      ++outer[std::min(p[li[k]], p[c]) + 1];
  for (int c = 0; c < n; ++c)
    outer[c + 1] += outer[c];
  {
    std::vector<int> at(outer, outer + n);
    int* inner = K.innerIndexPtr();
    double* val = K.valuePtr();
    for (int c = 0; c < n; ++c)
      for (int k = lo[c]; k < lo[c + 1]; ++k) {
        const int a = p[li[k]], b = p[c];
        const int slot = at[std::min(a, b)]++;
        inner[slot] = std::max(a, b);
        val[slot] = lv[k];
      }
  }
  L = Eigen::SparseMatrix<double>();
  constexpr int kColBlock = 4096;
  parallel::For(
      (static_cast<size_t>(n) + kColBlock - 1) / kColBlock, [&](size_t b) {
        std::vector<std::pair<int, double>> col;
        int* inner = K.innerIndexPtr();
        double* val = K.valuePtr();
        const int c0 = static_cast<int>(b) * kColBlock;
        for (int c = c0; c < std::min(n, c0 + kColBlock); ++c) {
          col.clear();
          for (int k = outer[c]; k < outer[c + 1]; ++k)
            col.push_back({inner[k], val[k]});
          std::sort(col.begin(), col.end(), [](const auto& x, const auto& y) {
            return x.first < y.first;
          });
          for (size_t k = 0; k < col.size(); ++k) {
            inner[outer[c] + k] = col[k].first;
            val[outer[c] + k] = col[k].second;
          }
        }
      });
  return true;
}

// Eigen's IncompleteCholesky (Lin and More's, the p largest entries a
// column kept, a diagonal shift raised on a non-positive pivot), in natural
// order on a lower triangle whose columns are sorted, with its bookkeeping
// flat: Eigen keeps a std::list node for every (column, column) update
// (~32 bytes an entry of the factor, three times the factor itself) and a
// copy of the scaled matrix for a retry, where this keeps three ints a
// column and scales the input again (docs/simulation/README.md
// #the-stiffness-assembly). The arithmetic is Eigen's, step for step.
class IcFactor {
public:
  bool Compute(const Eigen::SparseMatrix<double>& A) {
    using Index = Eigen::Index;
    const Index n = A.cols();
    m_scale = Eigen::VectorXd::Zero(n);
    {
      const int* cp = A.outerIndexPtr();
      const int* ri = A.innerIndexPtr();
      const double* v = A.valuePtr();
      for (Index j = 0; j < n; j++)
        for (int k = cp[j]; k < cp[j + 1]; k++) {
          m_scale(j) += v[k] * v[k];
          if (ri[k] != j)
            m_scale(ri[k]) += v[k] * v[k];
        }
    }
    m_scale = m_scale.cwiseSqrt().cwiseSqrt();
    for (Index j = 0; j < n; ++j)
      if (m_scale(j) > (std::numeric_limits<double>::min)())
        m_scale(j) = 1.0 / m_scale(j);
      else
        m_scale(j) = 1;
    double mindiag = std::numeric_limits<double>::max();
    // The scaled matrix, again for every retry.
    const auto load = [&]() {
      m_L = A;
      m_L.makeCompressed();
      double* vals = m_L.valuePtr();
      const int* colPtr = m_L.outerIndexPtr();
      const int* rowIdx = m_L.innerIndexPtr();
      mindiag = std::numeric_limits<double>::max();
      for (Index j = 0; j < n; j++) {
        for (int k = colPtr[j]; k < colPtr[j + 1]; k++)
          vals[k] *= (m_scale(j) * m_scale(rowIdx[k]));
        if (colPtr[j] == colPtr[j + 1] || rowIdx[colPtr[j]] != j)
          return false; // a column without its diagonal first
        mindiag = std::min(vals[colPtr[j]], mindiag);
      }
      return true;
    };
    if (!load())
      return false;
    double shift = 0;
    if (mindiag <= 0.)
      shift = kInitialShift - mindiag;
    std::vector<int> firstElt(n > 0 ? n - 1 : 0);
    Eigen::VectorXd col_vals(n);
    Eigen::VectorXi col_irow(n);
    Eigen::VectorXi col_pattern = Eigen::VectorXi::Constant(n, -1);
    // listCol[j], the columns that update column j in the order they were
    // added: head, tail, and each column's successor (a column is in one
    // list at a time).
    std::vector<int> head(n, -1), tail(n, -1), next(n, -1);
    const auto pushBack = [&](int list, int col) {
      next[col] = -1;
      if (tail[list] < 0)
        head[list] = col;
      else
        next[tail[list]] = col;
      tail[list] = col;
    };
    int iter = 0;
    for (;;) {
      double* vals = m_L.valuePtr();
      int* rowIdx = m_L.innerIndexPtr();
      const int* colPtr = m_L.outerIndexPtr();
      const auto updateList = [&](int col, int jk) {
        if (jk < colPtr[col + 1]) {
          int minpos = jk;
          for (int i = jk + 1; i < colPtr[col + 1]; ++i)
            if (rowIdx[i] < rowIdx[minpos])
              minpos = i;
          if (rowIdx[minpos] != rowIdx[jk]) {
            std::swap(rowIdx[jk], rowIdx[minpos]);
            std::swap(vals[jk], vals[minpos]);
          }
          firstElt[col] = jk;
          pushBack(rowIdx[jk], col);
        }
      };
      for (Index j = 0; j < n; j++)
        vals[colPtr[j]] += shift;
      Index j = 0;
      bool retry = false;
      for (; j < n; ++j) {
        double diag = vals[colPtr[j]];
        int col_nnz = 0;
        for (int i = colPtr[j] + 1; i < colPtr[j + 1]; i++) {
          const int l = rowIdx[i];
          col_vals(col_nnz) = vals[i];
          col_irow(col_nnz) = l;
          col_pattern(l) = col_nnz;
          col_nnz++;
        }
        for (int k = head[j]; k >= 0;) {
          const int after = next[k]; // updateList moves k to a later list
          int jk = firstElt[k];
          const double v_j_jk = vals[jk];
          jk += 1;
          for (int i = jk; i < colPtr[k + 1]; i++) {
            const int l = rowIdx[i];
            if (col_pattern[l] < 0) {
              col_vals(col_nnz) = vals[i] * v_j_jk;
              col_irow[col_nnz] = l;
              col_pattern(l) = col_nnz;
              col_nnz++;
            } else
              col_vals(col_pattern[l]) -= vals[i] * v_j_jk;
          }
          updateList(k, jk);
          k = after;
        }
        if (diag <= 0) {
          if (++iter >= 10)
            return false;
          shift = std::max(kInitialShift, 2.0 * shift);
          retry = true;
          break;
        }
        const double rdiag = std::sqrt(diag);
        vals[colPtr[j]] = rdiag;
        for (int k = 0; k < col_nnz; ++k) {
          const int i = col_irow[k];
          col_vals(k) /= rdiag;
          vals[colPtr[i]] -= col_vals(k) * col_vals(k);
        }
        const Index p = colPtr[j + 1] - colPtr[j] - 1;
        Eigen::Ref<Eigen::VectorXd> cvals = col_vals.head(col_nnz);
        Eigen::Ref<Eigen::VectorXi> cirow = col_irow.head(col_nnz);
        Eigen::internal::QuickSplit(cvals, cirow, p);
        int cpt = 0;
        for (int i = colPtr[j] + 1; i < colPtr[j + 1]; i++) {
          vals[i] = col_vals(cpt);
          rowIdx[i] = col_irow(cpt);
          col_pattern(col_irow(cpt)) = -1;
          cpt++;
        }
        updateList(static_cast<int>(j), colPtr[j] + 1);
      }
      if (!retry)
        return j == n;
      col_pattern.fill(-1);
      std::fill(head.begin(), head.end(), -1);
      std::fill(tail.begin(), tail.end(), -1);
      if (!load())
        return false;
    }
  }
  Eigen::VectorXd solve(const Eigen::VectorXd& b) const {
    Eigen::VectorXd x = m_scale.asDiagonal() * b;
    x = m_L.triangularView<Eigen::Lower>().solve(x);
    x = m_L.adjoint().triangularView<Eigen::Upper>().solve(x);
    x = m_scale.asDiagonal() * x;
    return x;
  }

private:
  static constexpr double kInitialShift = 1e-3; // Eigen's m_initialShift
  Eigen::SparseMatrix<double> m_L;
  Eigen::VectorXd m_scale;
};

// y = K x with K never assembled: each element's matrix applied to its own
// DOF of x, in parallel chunks, and the products summed into y in element
// order. False on a degenerate element.
template <typename ElementMatrix>
bool ApplyElements(const FemMesh& mesh, const Reduction& red,
                   ElementMatrix&& elementMatrix, const Eigen::VectorXd& x,
                   Eigen::VectorXd& y) {
  const size_t nTets = mesh.tets.size();
  y = Eigen::VectorXd::Zero(red.dofs.nFree);
  constexpr size_t kChunk = 8192, kSub = 32;
  std::vector<Eigen::Matrix<double, 30, 1>> fe(std::min(kChunk, nTets));
  std::vector<char> ok(fe.size());
  for (size_t first = 0; first < nTets; first += kChunk) {
    const size_t n = std::min(kChunk, nTets - first);
    parallel::For((n + kSub - 1) / kSub, [&](size_t s) {
      Eigen::Matrix<double, 30, 30> Ke;
      std::vector<std::pair<int, double>> ex;
      for (size_t e = s * kSub; e < std::min(n, (s + 1) * kSub); ++e) {
        const auto& tet = mesh.tets[first + e];
        ok[e] = elementMatrix(first + e, Ke);
        if (!ok[e])
          continue;
        red.Rotate(tet, Ke);
        Eigen::Matrix<double, 30, 1> xe;
        for (int b = 0; b < 30; ++b) {
          red.Expand(3 * tet[b / 3] + (b % 3), ex);
          double v = 0.0;
          for (const auto& [g, f] : ex)
            v += f * x(g);
          xe(b) = v;
        }
        fe[e] = Ke * xe;
      }
    });
    std::vector<std::pair<int, double>> ex;
    for (size_t e = 0; e < n; ++e) {
      if (!ok[e])
        return false;
      const auto& tet = mesh.tets[first + e];
      for (int a = 0; a < 30; ++a) {
        red.Expand(3 * tet[a / 3] + (a % 3), ex);
        for (const auto& [g, f] : ex)
          y(g) += f * fe[e](a);
      }
    }
  }
  return true;
}

} // namespace

namespace internal {
std::optional<ReducedStiffnessBuilds>
BuildReducedStiffnessForTest(const FemMesh& mesh, const Material& material,
                             const Supports& supports, bool lowerOnly) {
  const Reduction red = MakeReduction(mesh, supports);
  const auto D = Elasticity(material.youngMPa, material.poisson);
  const auto element = [&](size_t ti, Eigen::Matrix<double, 30, 30>& Ke) {
    Vector3d X[10];
    for (int i = 0; i < 10; ++i) {
      const auto& p = mesh.nodes[mesh.tets[ti][i]];
      X[i] = Vector3d(p.x, p.y, p.z);
    }
    Ke.setZero();
    for (const auto& g : kTetGauss) {
      Eigen::Matrix<double, 6, 30> B;
      const double detJ = StrainDisp(X, g[0], g[1], g[2], B);
      if (std::abs(detJ) < 1e-12)
        return false;
      Ke += (kTetW * std::abs(detJ)) * (B.transpose() * D * B);
    }
    return true;
  };
  ReducedStiffnessBuilds out;
  out.inPlace = ReducedPattern(mesh, red, lowerOnly);
  if (out.inPlace.rows() != red.dofs.nFree ||
      !AddElements(mesh, red, lowerOnly, element, out.inPlace))
    return std::nullopt;
  std::vector<Eigen::Triplet<double>> trip;
  for (size_t ti = 0; ti < mesh.tets.size(); ++ti) {
    Eigen::Matrix<double, 30, 30> Ke;
    element(ti, Ke);
    red.Scatter(mesh.tets[ti], Ke, trip, lowerOnly);
  }
  out.fromTriplets.resize(red.dofs.nFree, red.dofs.nFree);
  out.fromTriplets.setFromTriplets(trip.begin(), trip.end());
  out.x.resize(red.dofs.nFree);
  for (int i = 0; i < red.dofs.nFree; ++i)
    out.x(i) = std::sin(0.37 * i + 0.1) + 0.25 * std::cos(1.7 * i);
  if (!ApplyElements(mesh, red, element, out.x, out.applied))
    return std::nullopt;
  return out;
}
} // namespace internal

std::optional<std::vector<FemResults>>
SolveCases(const FemMesh& mesh, const std::vector<Material>& byDomain,
           const std::vector<int>& fixedNodes,
           const std::vector<std::vector<FaceLoad>>& cases, std::string* error,
           const glm::dvec3& gravityAccel, const SolveOptions& options,
           SolveReport* report) {
  Supports supports;
  supports.fixedNodes = fixedNodes;
  return SolveCases(mesh, byDomain, supports, cases, error, gravityAccel,
                    options, report);
}

std::optional<std::vector<FemResults>>
SolveCases(const FemMesh& mesh, const std::vector<Material>& byDomain,
           const Supports& supports,
           const std::vector<std::vector<FaceLoad>>& cases, std::string* error,
           const glm::dvec3& gravityAccel, const SolveOptions& options,
           SolveReport* report) {
  auto fail =
      [&](const std::string& m) -> std::optional<std::vector<FemResults>> {
    if (error)
      *error = m;
    return std::nullopt;
  };
  const int nNodes = static_cast<int>(mesh.nodes.size());
  if (nNodes == 0 || mesh.tets.empty())
    return fail("empty mesh");
  if (byDomain.empty())
    return fail("no material");
  for (const Material& m : byDomain)
    if (m.youngMPa <= 0)
      return fail("material has no stiffness data");
  // The material of tet `t`: its domain's, or the only one.
  const auto matOf = [&](size_t t) -> const Material& {
    const size_t d = mesh.tetDomain.empty() ? 0 : (size_t)mesh.tetDomain[t];
    return byDomain[std::min(d, byDomain.size() - 1)];
  };
  std::vector<Eigen::Matrix<double, 6, 6>> Ds;
  for (const Material& m : byDomain)
    Ds.push_back(Elasticity(m.youngMPa, m.poisson));
  const auto DOf = [&](size_t t) -> const Eigen::Matrix<double, 6, 6>& {
    const size_t d = mesh.tetDomain.empty() ? 0 : (size_t)mesh.tetDomain[t];
    return Ds[std::min(d, Ds.size() - 1)];
  };

  // Material groups for stress recovery: domains whose materials are the
  // same are one group (their stress is continuous between them), and a
  // node in elements of two groups is an interface node.
  std::vector<int> groupOfDomain(byDomain.size());
  std::vector<double> groupYield;
  for (size_t d = 0; d < byDomain.size(); ++d) {
    const Material& m = byDomain[d];
    int g = -1;
    for (size_t e = 0; e < d && g < 0; ++e) {
      const Material& o = byDomain[e];
      if (o.youngMPa == m.youngMPa && o.poisson == m.poisson &&
          o.expansionPerK == m.expansionPerK && o.yieldMPa == m.yieldMPa)
        g = groupOfDomain[e];
    }
    if (g < 0) {
      g = static_cast<int>(groupYield.size());
      groupYield.push_back(m.yieldMPa);
    }
    groupOfDomain[d] = g;
  }
  const auto groupOfTet = [&](size_t t) {
    const size_t d = mesh.tetDomain.empty() ? 0 : (size_t)mesh.tetDomain[t];
    return groupOfDomain[std::min(d, byDomain.size() - 1)];
  };
  std::vector<int> groupOfNode(nNodes, -1);
  std::vector<char> interfaceNode(nNodes, 0);
  for (size_t t = 0; t < mesh.tets.size(); ++t)
    for (int v : mesh.tets[t]) {
      const int g = groupOfTet(t);
      if (groupOfNode[v] < 0)
        groupOfNode[v] = g;
      else if (groupOfNode[v] != g)
        interfaceNode[v] = 1;
    }

  const Reduction red = MakeReduction(mesh, supports);
  const std::vector<int>& dofMap = red.dofs.map;
  const int nFree = red.dofs.nFree;
  const bool anyFrame = red.AnyFrame();
  if (nFree == 0)
    return fail("model is fully constrained (no free DOF)");
  const auto toLocal = [&](int n, const Vector3d& v) {
    return red.ToLocal(n, v);
  };

  // Each element's stiffness, with its own domain's elasticity (S2: a
  // bonded group of materials). False on a degenerate element.
  const auto elementStiffness = [&](size_t ti,
                                    Eigen::Matrix<double, 30, 30>& Ke) {
    const auto& tet = mesh.tets[ti];
    const Eigen::Matrix<double, 6, 6>& D = DOf(ti);
    Vector3d X[10];
    for (int i = 0; i < 10; ++i) {
      const auto& p = mesh.nodes[tet[i]];
      X[i] = Vector3d(p.x, p.y, p.z);
    }
    Ke.setZero();
    for (size_t gi = 0; gi < std::size(kTetGauss); ++gi) {
      const auto& g = kTetGauss[gi];
      Eigen::Matrix<double, 6, 30> B;
      // B (physical gradients) is orientation-independent; the volume measure
      // is |detJ|. Netgen orders tet corners with negative orientation, so
      // detJ is consistently < 0 — take the magnitude, reject only if ~0.
      const double detJ = StrainDisp(X, g[0], g[1], g[2], B);
      if (std::abs(detJ) < 1e-12)
        return false;
      const double w = gi == 0 ? kTetW * PlantedGaussWeight() : kTetW;
      Ke += (w * std::abs(detJ)) * (B.transpose() * D * B);
    }
    return true;
  };
  constexpr const char* kDegenerate = "mesh has a degenerate element";

  // Direct below the threshold: factorise once, every case one right-hand
  // side. Above it, each case solves iteratively -- the GPU first, else PCG
  // on K with one incomplete-Cholesky preconditioner -- however many cases
  // there are: the count never buys a factor. Both are held to the same
  // residual below.
  // An answer solved elsewhere (CalculiX) is checked, not solved for.
  const bool given = options.given != nullptr;
  const bool iterative = !given && nFree > options.iterativeAboveDofs;
  // An iterative solve goes to the external (GPU) solver when one is
  // offered and takes this system; the CPU's PCG is its fallback.
  const bool gpuCandidate = iterative && options.makeExternal && !anyFrame;

  // A run that will not fit is refused before it is started, with the
  // mesh's real count, rather than left to the machine's OOM killer
  // (docs/simulation/README.md#the-mesh-estimate): the assembled K and its
  // preconditioner on the CPU (kCpuStaticSolveBytesPerTet), the GPU's setup
  // when it takes the system (kGpuStaticSolveBytesPerTet).
  const uint64_t available =
      options.availableBytes ? options.availableBytes : AvailableMemoryBytes();
  // `final`: the run fails with it (the CPU's assembly), so it is recorded
  // as the run's memory refusal; the GPU's setup is only declined, since
  // the CPU then tries its own (fem::DeclineForMemory).
  const auto refusal = [&](uint64_t perTet, const char* what, bool final) {
    const uint64_t need = perTet * mesh.tets.size();
    TraceMemoryEstimate(final ? "static_assembly" : "gpu_setup", 0,
                        mesh.tets.size(), need);
    if (available == 0 || static_cast<double>(need) <=
                              kMeshRefuseShare * static_cast<double>(available))
      return std::string();
    char buf[440];
    std::snprintf(buf, sizeof(buf),
                  "a static solve of %zu elements would need about %.1f GB "
                  "to %s (%.1f KB an element), and this instance has %.1f "
                  "GB -- it was not started. A coarser mesh_size, or a "
                  "symmetry cut (set_sim_geometry), shrinks it; the mesh "
                  "report's estimate says what sets its count",
                  mesh.tets.size(), need / 1e9, what, perTet / 1e3,
                  available / 1e9);
    const MemoryRefusal r{final ? "static_assembly" : "gpu_setup",
                          0,
                          mesh.tets.size(),
                          need,
                          available,
                          buf,
                          options.availableBytes == 0};
    return final ? RefuseForMemory(r) : DeclineForMemory(r);
  };
  if (cases.empty())
    return fail("no load case to solve");

  // The CPU's system, assembled in place when the CPU reads it: a direct
  // solve or an answer from elsewhere takes K whole (ReducedPattern,
  // AddElements); a CPU-iterative one -- or a GPU solve that gave a case
  // up -- K's lower triangle in its preconditioner's order
  // (BuildOrderedLower), and solves in that order. A GPU solve that
  // succeeds builds neither; its residual is applied element by element.
  Eigen::SparseMatrix<double> K;
  OrderedLower ordered;
  bool haveK = false;
  const bool orderedForm = iterative && !given;
  std::string kWhy; // why K could not be had
  const auto assembleK = [&]() {
    if (haveK)
      return true;
    kWhy = refusal(kCpuStaticSolveBytesPerTet,
                   orderedForm ? "assemble its stiffness and its preconditioner"
                               : "assemble its stiffness",
                   true);
    if (!kWhy.empty())
      return false;
    if (orderedForm) {
      if (!BuildOrderedLower(mesh, red, elementStiffness, ordered, &kWhy))
        return false;
    } else {
      K = ReducedPattern(mesh, red, false);
      if (K.rows() != nFree) {
        kWhy = "the stiffness matrix has more entries than its indices hold";
        return false;
      }
      if (!AddElements(mesh, red, false, elementStiffness, K)) {
        kWhy = kDegenerate;
        return false;
      }
    }
    haveK = true;
    return true;
  };
  // K u, whichever K there is.
  const auto applyK = [&](const Eigen::VectorXd& u, Eigen::VectorXd& Ku) {
    if (!haveK)
      return ApplyElements(mesh, red, elementStiffness, u, Ku);
    if (!orderedForm) {
      Ku = K * u;
      return true;
    }
    const Eigen::VectorXd up = ordered.P * u;
    const Eigen::VectorXd y = ordered.K.selfadjointView<Eigen::Lower>() * up;
    Ku = ordered.P.inverse() * y;
    return true;
  };
  std::unique_ptr<TopoLinearSolver> external;
  std::string declined;
  if (iterative && options.makeExternal && anyFrame) {
    // The GPU's SpMV applies each element matrix relative to its first
    // node's translation, which holds only when every node is in x, y, z.
    declined = "a pin support (or a roller, held or cylindrical one) holds "
               "nodes in frames of their own, which the GPU solve does not "
               "take";
  } else if (gpuCandidate) {
    // Every element checked before the device is handed them: the GPU
    // would take a degenerate one's infinities for a system to solve.
    std::vector<char> bad(mesh.tets.size(), 0);
    parallel::For((mesh.tets.size() + 255) / 256, [&](size_t s) {
      Eigen::Matrix<double, 30, 30> Ke;
      for (size_t t = s * 256; t < std::min(mesh.tets.size(), (s + 1) * 256);
           ++t)
        bad[t] = !elementStiffness(t, Ke);
    });
    if (std::find(bad.begin(), bad.end(), 1) != bad.end())
      return fail(kDegenerate);
    // A GPU setup that will not fit leaves the CPU's smaller one to try.
    declined =
        refusal(kGpuStaticSolveBytesPerTet, "set up its GPU solve", false);
    if (declined.empty()) {
      external = options.makeExternal(&declined);
      if (external &&
          !external->SetupDomains(mesh, byDomain, dofMap, nFree, &declined))
        external.reset();
    }
  }
  if (!external && !assembleK())
    return fail(kWhy);

  // Consistent nodal load vector: the gravity body force every case shares,
  // then each case's face tractions (shared with the topology loop).
  // Loads are assembled over every node in x, y, z (the reactions need the
  // whole of them), then each node's taken into its frame and reduced.
  std::vector<int> allDofs(3 * nNodes);
  for (int d = 0; d < 3 * nNodes; ++d)
    allDofs[d] = d;
  Eigen::VectorXd Fall = Eigen::VectorXd::Zero(3 * nNodes);
  auto addNodal = [&](int node, const Vector3d& fv) {
    Fall.segment<3>(3 * node) += fv;
  };
  const auto reduce = [&](const Eigen::VectorXd& full) {
    return red.Reduce(full);
  };

  // Body force (gravity / self-weight): b = rho * g per unit volume, consistent
  // nodal loads f_i = integral rho*g*N_i dV. Units: rho in t/mm^3, g in mm/s^2
  // => t*mm/s^2/mm^3 = N/mm^3, integrated over mm^3 => N.
  if (gravityAccel.x != 0 || gravityAccel.y != 0 || gravityAccel.z != 0) {
    const Vector3d gvec(gravityAccel.x, gravityAccel.y, gravityAccel.z);
    for (size_t ti = 0; ti < mesh.tets.size(); ++ti) {
      const auto& tet = mesh.tets[ti];
      if (matOf(ti).densityTPerMM3 <= 0)
        continue;
      const Vector3d b = matOf(ti).densityTPerMM3 * gvec;
      Vector3d X[10];
      for (int i = 0; i < 10; ++i) {
        const auto& p = mesh.nodes[tet[i]];
        X[i] = Vector3d(p.x, p.y, p.z);
      }
      for (const auto& g : kTetGauss) {
        Eigen::Matrix<double, 6, 30> B; // only need detJ
        const double dV = kTetW * std::abs(StrainDisp(X, g[0], g[1], g[2], B));
        double N[10];
        TetShape(g[0], g[1], g[2], N);
        for (int i = 0; i < 10; ++i)
          addNodal(tet[i], (N[i] * dV) * b);
      }
    }
  }

  // A thermal load (docs/simulation/README.md
  // #the-thermal-load-on-a-static-study): the strain alpha (T - T0) on the
  // volumetric components, T interpolated at each Gauss point, its load
  // integral B^T D eps_th shared by every case as gravity is.
  const NodalTemperature* thermal = options.thermal.get();
  if (thermal && thermal->temperature.size() != static_cast<size_t>(nNodes))
    return fail("the temperature field is not one temperature per node");
  const auto thermalStrain = [&](size_t ti, const double N[10]) {
    Eigen::Matrix<double, 6, 1> e = Eigen::Matrix<double, 6, 1>::Zero();
    double T = 0.0;
    for (int i = 0; i < 10; ++i)
      T += N[i] * thermal->temperature[mesh.tets[ti][i]];
    const double v = matOf(ti).expansionPerK * (T - thermal->stressFreeC);
    e(0) = e(1) = e(2) = v;
    return e;
  };
  if (thermal) {
    for (size_t ti = 0; ti < mesh.tets.size(); ++ti) {
      if (matOf(ti).expansionPerK == 0.0)
        continue;
      const auto& tet = mesh.tets[ti];
      Vector3d X[10];
      for (int i = 0; i < 10; ++i) {
        const auto& p = mesh.nodes[tet[i]];
        X[i] = Vector3d(p.x, p.y, p.z);
      }
      Eigen::Matrix<double, 30, 1> fe = Eigen::Matrix<double, 30, 1>::Zero();
      for (const auto& g : kTetGauss) {
        Eigen::Matrix<double, 6, 30> B;
        const double dV = kTetW * std::abs(StrainDisp(X, g[0], g[1], g[2], B));
        double N[10];
        TetShape(g[0], g[1], g[2], N);
        fe += dV * (B.transpose() * (DOf(ti) * thermalStrain(ti, N)));
      }
      for (int i = 0; i < 10; ++i)
        addNodal(tet[i], fe.segment<3>(3 * i));
    }
  }

  // A prescribed displacement (docs/simulation/README.md
  // #rollers-held-directions-and-cylindrical-supports): the held DOF's
  // values moved to the right-hand side, f - K u_p, over the elements that
  // touch them. Not a load the part carries, so the reactions do not read
  // it.
  Eigen::VectorXd Fprescribed;
  if (red.anyPrescribed) {
    Eigen::VectorXd full = Eigen::VectorXd::Zero(3 * nNodes);
    std::vector<char> moved(nNodes, 0);
    for (int n = 0; n < nNodes; ++n) {
      Vector3d l(red.prescribed[3 * n], red.prescribed[3 * n + 1],
                 red.prescribed[3 * n + 2]);
      if (l.squaredNorm() == 0.0)
        continue;
      moved[n] = 1;
      full.segment<3>(3 * n) = red.ToGlobal(n, l);
    }
    Fprescribed = Eigen::VectorXd::Zero(3 * nNodes);
    for (size_t ti = 0; ti < mesh.tets.size(); ++ti) {
      const auto& tet = mesh.tets[ti];
      bool any = false;
      for (int v : tet)
        any = any || moved[v];
      if (!any)
        continue;
      Vector3d X[10];
      Eigen::Matrix<double, 30, 1> ue;
      for (int i = 0; i < 10; ++i) {
        const auto& p = mesh.nodes[tet[i]];
        X[i] = Vector3d(p.x, p.y, p.z);
        ue.segment<3>(3 * i) = full.segment<3>(3 * tet[i]);
      }
      Eigen::Matrix<double, 30, 1> fe = Eigen::Matrix<double, 30, 1>::Zero();
      for (const auto& g : kTetGauss) {
        Eigen::Matrix<double, 6, 30> B;
        const double detJ = StrainDisp(X, g[0], g[1], g[2], B);
        fe += (kTetW * std::abs(detJ)) * (B.transpose() * (DOf(ti) * (B * ue)));
      }
      for (int i = 0; i < 10; ++i)
        Fprescribed.segment<3>(3 * tet[i]) -= fe.segment<3>(3 * i);
    }
    Fprescribed = reduce(Fprescribed);
  }

  const char* solverName = !iterative ? kDirectSolverName
                           : external ? kGpuSolverName
                                      : kIterativeSolverName;
  if (options.solving && !given)
    options.solving(solverName);
  if (report) {
    *report = SolveReport{};
    report->solver = given ? options.givenName : std::string(solverName);
    if (iterative && !external && options.makeExternal)
      report->externalDeclined = declined;
  }
  // Said in the log as it happens, not only in the result: a CPU solve of a
  // big mesh takes minutes, and a run stopped before it ends has no result.
  if (iterative && !external && options.makeExternal && !declined.empty()) {
    LOG_INFO("fem: solving on the CPU, not the GPU: {}", declined);
    if (options.gpuDeclined && !given)
      options.gpuDeclined(declined);
  }
  if (options.cancelled && options.cancelled())
    return fail("cancelled");
  constexpr const char* kSingular =
      "model is insufficiently constrained (singular stiffness matrix)";
  // A rigid motion no support resists makes K singular, and is read from
  // the supports, exactly, before any solver is asked: a failed iterative
  // solve says nothing about why it failed, and a slow one is not a
  // singular one (docs/simulation/README.md#the-solver). An answer solved
  // elsewhere is checked against K whatever holds it (a contact's springs).
  if (!given) {
    const std::string free = FreeRigidMotion(mesh, supports);
    if (!free.empty())
      return fail(std::string(kSingular) + ": its supports leave it free to " +
                  free);
  }
  Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> direct;
  // On `ordered`, which is in the order it wants.
  IcFactor ic;
  bool icReady = false;
  // The CPU preconditioner, built when the CPU first needs it: a GPU solve
  // that succeeds never pays for it.
  const auto prepareIc = [&]() {
    if (!icReady) {
      icReady = ic.Compute(ordered.K);
    }
    return icReady;
  };
  if (iterative) {
    if (!external && !prepareIc())
      return fail("the CPU's preconditioner (an incomplete Cholesky factor "
                  "of K) could not be built");
  } else if (!given) {
    // A factor that will not fit is refused before it is started, with the
    // estimate, rather than left to the machine's OOM killer: the buckling
    // calibration (its factor and more) bounds a static one from above.
    // Only a caller that raises iterativeAboveDofs gets near it.
    const uint64_t estimate =
        BucklingMemoryEstimate(static_cast<size_t>(nFree));
    const uint64_t available = options.availableBytes ? options.availableBytes
                                                      : AvailableMemoryBytes();
    TraceMemoryEstimate("direct_solve", nFree, 0, estimate);
    if (available > 0 && estimate > available) {
      char buf[320];
      std::snprintf(buf, sizeof(buf),
                    "a direct solve of %d degrees of freedom would need about "
                    "%.2f GB, and %.2f GB is free -- it factors the stiffness, "
                    "so it was not started. A coarser mesh_size solves it",
                    nFree, estimate / 1e9, available / 1e9);
      return fail(RefuseForMemory({"direct_solve", static_cast<uint64_t>(nFree),
                                   0, estimate, available, buf,
                                   options.availableBytes == 0}));
    }
    direct.compute(K);
    if (direct.info() != Eigen::Success)
      return fail(kSingular);
  }
  // A cap no converging solve comes near (a well-posed tet10 model takes a
  // few hundred to a few thousand iterations; a thin plate at 900k DOF
  // several thousand).
  const int maxIterations = std::max(10000, nFree / 4);
  // Why the GPU gave a case up, carried into the CPU's error.
  std::string gpuWhy;
  int iterationsSoFar = 0; // every case's, for options.iterated
  std::vector<FemResults> all;
  all.reserve(cases.size());
  const Eigen::VectorXd Fgravity = Fall;
  for (const std::vector<FaceLoad>& loads : cases) {
    Eigen::VectorXd Fcase = Fgravity;
    {
      std::string loadErr;
      if (!AssembleFaceLoads(mesh, loads, allDofs, Fcase, &loadErr))
        return fail(loadErr);
    }
    Eigen::VectorXd F = reduce(Fcase);
    if (red.anyPrescribed)
      F += Fprescribed;
    Eigen::VectorXd u;
    bool gpuSolved = false;
    const size_t caseIndex = all.size();
    if (given) {
      // The answer in this system's DOF: each node's displacement in its
      // frame, its free directions kept. A direction this study holds that
      // the answer moved is not this study's answer; one the printed
      // precision moved is.
      const std::string& who = options.givenName;
      if (caseIndex >= options.given->size() ||
          (*options.given)[caseIndex].size() != static_cast<size_t>(nNodes))
        return fail("the answer from " + who +
                    " is not one displacement per node");
      const std::vector<glm::dvec3>& gu = (*options.given)[caseIndex];
      u = Eigen::VectorXd::Zero(nFree);
      double scale = 0.0, heldMove = 0.0;
      int heldNode = -1;
      for (int n = 0; n < nNodes; ++n) {
        const Vector3d d(gu[n].x, gu[n].y, gu[n].z);
        scale = std::max(scale, d.norm());
        const Vector3d l = toLocal(n, d);
        for (int k = 0; k < 3; ++k) {
          const int dof = 3 * n + k;
          if (dofMap[dof] >= 0)
            u(dofMap[dof]) = l(k);
          else if (red.tieOfDof[dof] < 0 &&
                   std::abs(l(k) - red.prescribed[dof]) > heldMove) {
            heldMove = std::abs(l(k) - red.prescribed[dof]);
            heldNode = n;
          }
        }
      }
      if (!u.allFinite())
        return fail("the answer from " + who + " is not finite");
      if (heldMove > (1e-6 + 4.0 * options.givenPrecision) * scale)
        return fail("the answer from " + who + " moves node " +
                    std::to_string(heldNode + 1) + " by " +
                    std::to_string(heldMove) +
                    " mm along a direction this study holds");
      // Held to the in-house rule against our own K. Printed to a few
      // digits, an exact answer leaves a residual of its own, at most
      // |K| |u| times the precision: the floor the rule stands on.
      const double fn = F.norm();
      const double residual = fn > 0 ? (K * u - F).norm() / fn : 0.0;
      const double floor = fn > 0 ? (K.cwiseAbs() * u.cwiseAbs()).norm() *
                                        options.givenPrecision / fn
                                  : 0.0;
      if (!(residual <= 1e-6 + floor))
        return fail("the answer from " + who +
                    " does not solve this study's own stiffness: |K u - f| / "
                    "|f| = " +
                    std::to_string(residual) + ", above 1e-6 plus the " +
                    std::to_string(floor) +
                    " its printed precision accounts for, so the deck and "
                    "the study it was written from differ");
      // That floor is wide: rounding is high-frequency noise, which K
      // amplifies. The energy balance is not: under rounding delta,
      // u . (K u - f) moves by delta . f + delta . K delta -- first order in
      // the precision, and first order in any difference between the deck
      // and the study -- plus the second-order term, which is what a soft
      // part shows: a 0.5 mm bent sheet stores little energy for how stiff
      // its elements are, and the exact answer rounded to the 7 digits ccx
      // prints read 8e-6 against a first-order floor of 2e-6
      // (docs/simulation/README.md#reading-the-answer-back). The first
      // term is bounded, |delta . f| <= p |u| . |f|; the second is a sum
      // over K's entries of independent roundings, whose cross terms
      // average out: its size is the diagonal's, p^2 sum K_ii u_i^2. (Every
      // entry's |K_ij| |u_i| |u_j| bounds it too, but forty neighbours a
      // row over, which let a deck 0.1 % stiffer than the study through.)
      const double work = u.dot(F);
      const double energy =
          work != 0.0 ? std::abs(u.dot(K * u - F)) / std::abs(work) : 0.0;
      const double p = options.givenPrecision;
      const double energyFloor =
          work != 0.0 ? 4.0 *
                            (p * u.cwiseAbs().dot(F.cwiseAbs()) +
                             p * p * u.cwiseAbs2().dot(K.diagonal())) /
                            std::abs(work)
                      : 0.0;
      if (!(energy <= 1e-6 + energyFloor))
        return fail("the answer from " + who +
                    " does not balance this study's own stiffness: |u . (K "
                    "u - f)| / |u . f| = " +
                    std::to_string(energy) + ", above 1e-6 plus the " +
                    std::to_string(energyFloor) +
                    " its printed precision accounts for, so the deck and "
                    "the study it was written from differ");
      if (report) {
        report->worstResidual = std::max(report->worstResidual, residual);
        report->worstResidualFloor =
            std::max(report->worstResidualFloor, floor);
        report->worstEnergyResidual =
            std::max(report->worstEnergyResidual, energy);
      }
    } else if (external) {
      std::vector<double> fv(F.data(), F.data() + F.size()), uv;
      LinearSolveControl control;
      // A decade inside the acceptance below.
      control.tolerance = 1e-7;
      control.cancelled = options.cancelled;
      if (options.iterated)
        control.iterated = [&](int n) {
          options.iterated(iterationsSoFar + n);
        };
      std::string why;
      const bool ok = external->SolveStrict(fv, uv, control, &why);
      iterationsSoFar += control.iterations;
      if (report)
        report->iterations += control.iterations;
      if (options.cancelled && options.cancelled())
        return fail("cancelled");
      // A device that went away is not one that cannot do the problem: the
      // solve fails, naming it, rather than starting over on the CPU.
      if (!ok && external->DeviceLost())
        return fail("the GPU was lost during the solve (" + why +
                    "); run it again");
      if (ok && static_cast<int>(uv.size()) == nFree) {
        u = Eigen::Map<const Eigen::VectorXd>(uv.data(), nFree);
        gpuSolved = true;
      } else {
        // Not an answer: finish this case and the rest on the CPU, from
        // where the GPU got to (Pcg drops a start worse than zero), and say
        // why the result names the CPU -- and the error, if the CPU fails
        // too.
        external.reset();
        if (options.solving)
          options.solving(kIterativeSolverName);
        if (report) {
          report->solver = kIterativeSolverName;
          report->externalDeclined = why;
        }
        gpuWhy = "; the GPU solve before it: " + why;
        if (options.gpuDeclined)
          options.gpuDeclined(why);
        LOG_WARN("fem: the GPU solve gave no answer ({}); finishing on the "
                 "CPU",
                 why);
        if (static_cast<int>(uv.size()) == nFree)
          u = Eigen::Map<const Eigen::VectorXd>(uv.data(), nFree);
        // The GPU's setup is freed first: K is assembled in its place.
        if (!assembleK())
          return fail(kWhy + gpuWhy);
        if (!prepareIc())
          return fail("the CPU's preconditioner (an incomplete Cholesky "
                      "factor of K) could not be built" +
                      gpuWhy);
      }
    }
    if (iterative && !given && !gpuSolved) {
      int its = 0;
      double rel = 0.0;
      // Two decades under the acceptance below, so the check never decides
      // a converged solve.
      std::function<void(int)> iterated;
      if (options.iterated)
        iterated = [&](int n) { options.iterated(iterationsSoFar + n); };
      // In the preconditioner's order, and back.
      const Eigen::VectorXd Fp = ordered.P * F;
      Eigen::VectorXd up;
      if (u.size() == nFree)
        up = ordered.P * u;
      const PcgOutcome o =
          Pcg(ordered.K.selfadjointView<Eigen::Lower>(), ic, Fp, up, 1e-8,
              maxIterations, options.cancelled, &its, &rel, iterated,
              options.stallIterations > 0 ? options.stallIterations
                                          : kPcgStallIterations);
      if (up.size() == nFree)
        u = ordered.P.inverse() * up;
      iterationsSoFar += its;
      if (report)
        report->iterations += its;
      if (o == PcgOutcome::Cancelled)
        return fail("cancelled");
      // A stall is the floor of what fp64 can gain, and an iterate there
      // that already meets the acceptance below is an answer: that check
      // holds it to K u = f as it holds a converged one. A GPU that falls
      // short stops on the same energy floor (TopoGpuSolver's Refine), a
      // little above its 1e-7, so its iterate, finished here, gained
      // nothing the window could see and was refused "stopped gaining" at
      // a residual of a few 1e-7 (the tea alarm's clip, one run in three).
      if (o != PcgOutcome::Converged &&
          !(o == PcgOutcome::Stalled && rel <= kAcceptResidual))
        return fail(PcgFailure(o, its, rel) + gpuWhy);
    } else if (!iterative && !given) {
      u = direct.solve(F);
      if (direct.info() != Eigen::Success)
        return fail("linear solve failed");
    }
    // SimplicialLDLT can factor a singular K (a rigid-body mode the fixed faces
    // didn't kill) with a near-zero pivot and still report Success, then return
    // a garbage solution. The robust signal is the residual: a genuine solution
    // satisfies K u = F, an under-constrained one does not. The iterative
    // answer is held to the same test, recomputed rather than trusted from
    // its recurrence.
    if (!given) {
      Eigen::VectorXd Ku;
      if (!applyK(u, Ku))
        return fail(kDegenerate);
      const double residual = F.norm() > 0 ? (Ku - F).norm() / F.norm() : 0.0;
      // The supports were checked above: a direct factor that misses is a
      // singular K they do not explain (a piece of the mesh nothing holds);
      // an iterative answer is held to its own tolerance before this.
      if (!u.allFinite() || residual > kAcceptResidual)
        return fail(iterative ? "the iterative solve's answer does not "
                                "satisfy K u = f: relative residual " +
                                    std::to_string(residual)
                              : std::string(kSingular));
      if (report)
        report->worstResidual = std::max(report->worstResidual, residual);
    }

    // Expand to full displacement (held DOFs are zero), back in x, y, z.
    FemResults out;
    out.displacement.resize(nNodes);
    for (int n = 0; n < nNodes; ++n)
      out.displacement[n] = red.NodeDisplacement(u, n);
    // The internal force K u at every node, less the applied load: what the
    // supports carry (zero, to the residual, where nothing holds).
    Eigen::VectorXd fint;
    if (supports.reactions)
      fint = Eigen::VectorXd::Zero(3 * nNodes);

    // Nodal stress recovery: evaluate element stress at each of its 10 nodes,
    // accumulate to global nodes weighted by element volume, then average --
    // over the elements of one material: where materials meet (a bonded
    // interface) each keeps its own average, since the stress is not
    // continuous there (docs/simulation/README.md
    // #stress-where-materials-meet).
    std::vector<Eigen::Matrix<double, 6, 1>> stressAccum(
        nNodes, Eigen::Matrix<double, 6, 1>::Zero());
    std::vector<double> weight(nNodes, 0.0);
    struct Shared {
      Eigen::Matrix<double, 6, 1> sum = Eigen::Matrix<double, 6, 1>::Zero();
      double weight = 0.0;
    };
    std::map<std::pair<int, int>, Shared> shared; // (node, material group)
    for (size_t ti = 0; ti < mesh.tets.size(); ++ti) {
      const auto& tet = mesh.tets[ti];
      const Eigen::Matrix<double, 6, 6>& D = DOf(ti);
      Vector3d X[10];
      Eigen::Matrix<double, 30, 1> ue;
      for (int i = 0; i < 10; ++i) {
        const auto& p = mesh.nodes[tet[i]];
        X[i] = Vector3d(p.x, p.y, p.z);
        const auto& d = out.displacement[tet[i]];
        ue(3 * i + 0) = d.x;
        ue(3 * i + 1) = d.y;
        ue(3 * i + 2) = d.z;
      }
      // Element volume (from the centroid Gauss sum) as the averaging weight.
      double vol = 0.0;
      for (const auto& g : kTetGauss) {
        Eigen::Matrix<double, 6, 30> B;
        vol += kTetW * std::abs(StrainDisp(X, g[0], g[1], g[2], B));
      }
      for (int i = 0; i < 10; ++i) {
        Eigen::Matrix<double, 6, 30> B;
        StrainDisp(X, kNodeRST[i][0], kNodeRST[i][1], kNodeRST[i][2], B);
        Eigen::Matrix<double, 6, 1> strain = B * ue;
        if (thermal) {
          // At its own node the field is that node's temperature.
          double Ni[10] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
          Ni[i] = 1.0;
          strain -= thermalStrain(ti, Ni);
        }
        const Eigen::Matrix<double, 6, 1> s = D * strain;
        if (interfaceNode[tet[i]]) {
          Shared& sh = shared[{tet[i], groupOfTet(ti)}];
          sh.sum += vol * s;
          sh.weight += vol;
        } else {
          stressAccum[tet[i]] += vol * s;
          weight[tet[i]] += vol;
        }
      }
      if (supports.reactions) {
        Eigen::Matrix<double, 30, 1> fe = Eigen::Matrix<double, 30, 1>::Zero();
        for (const auto& g : kTetGauss) {
          Eigen::Matrix<double, 6, 30> B;
          const double detJ = StrainDisp(X, g[0], g[1], g[2], B);
          fe += (kTetW * std::abs(detJ)) * (B.transpose() * (D * (B * ue)));
        }
        for (int i = 0; i < 10; ++i)
          fint.segment<3>(3 * tet[i]) += fe.segment<3>(3 * i);
      }
    }
    // Everything applied in this case, as one force: the load vector's sum.
    {
      Vector3d total = Vector3d::Zero();
      for (int n = 0; n < nNodes; ++n)
        total += Fcase.segment<3>(3 * n);
      out.appliedN = glm::dvec3(total(0), total(1), total(2));
      out.hasApplied = true;
    }
    if (supports.reactions) {
      out.nodeReaction.resize(nNodes);
      for (int n = 0; n < nNodes; ++n) {
        const Vector3d r = fint.segment<3>(3 * n) - Fcase.segment<3>(3 * n);
        out.nodeReaction[n] = glm::dvec3(r(0), r(1), r(2));
      }
    }

    out.vonMises.resize(nNodes, 0.0);
    out.stress.assign(nNodes, Stress{});
    // yield / von Mises at a node for one material group, the least kept,
    // at the node and over the whole result.
    const bool anyYield = std::any_of(groupYield.begin(), groupYield.end(),
                                      [](double y) { return y > 0; });
    if (anyYield)
      out.nodeFactorOfSafety.assign(nNodes, kUnboundedFactor);
    const auto readFoS = [&](int n, int group, double vm) {
      const double y = groupYield[group];
      if (!(y > 0 && vm > 0))
        return;
      out.nodeFactorOfSafety[n] = std::min(out.nodeFactorOfSafety[n], y / vm);
      if (out.factorOfSafety == 0.0 || y / vm < out.factorOfSafety) {
        out.factorOfSafety = y / vm;
        out.fosAt = mesh.nodes[n];
      }
    };
    for (int n = 0; n < nNodes; ++n) {
      if (weight[n] > 0) {
        const Eigen::Matrix<double, 6, 1> s = stressAccum[n] / weight[n];
        out.vonMises[n] = VonMises(s);
        for (int k = 0; k < 6; ++k)
          out.stress[n][k] = s(k);
        readFoS(n, groupOfNode[n], out.vonMises[n]);
      }
    }
    // An interface node shows the material whose von Mises is higher there,
    // and every material is read against its own yield.
    for (const auto& [key, sh] : shared) {
      if (!(sh.weight > 0))
        continue;
      const int n = key.first;
      const Eigen::Matrix<double, 6, 1> s = sh.sum / sh.weight;
      const double vm = VonMises(s);
      readFoS(n, key.second, vm);
      if (vm >= out.vonMises[n]) {
        out.vonMises[n] = vm;
        for (int k = 0; k < 6; ++k)
          out.stress[n][k] = s(k);
      }
    }
    for (int n = 0; n < nNodes; ++n) {
      if (out.vonMises[n] > out.maxVonMises) {
        out.maxVonMises = out.vonMises[n];
        out.maxVmNode = n;
        out.maxVmAt = mesh.nodes[n];
      }
      const double dmag = glm::length(out.displacement[n]);
      if (dmag > out.maxDisplacement) {
        out.maxDisplacement = dmag;
        out.maxDispNode = n;
        out.maxDispAt = mesh.nodes[n];
      }
    }
    all.push_back(std::move(out));
  }
  return all;
}

std::string FreeRigidMotion(const FemMesh& mesh, const Supports& supports,
                            glm::dvec3* axisDir, glm::dvec3* axisPoint,
                            bool* turns) {
  const int nNodes = static_cast<int>(mesh.nodes.size());
  if (nNodes == 0)
    return "move freely (the mesh is empty)";
  Vector3d lo(1e300, 1e300, 1e300), hi(-1e300, -1e300, -1e300),
      c = Vector3d::Zero();
  for (const glm::dvec3& p : mesh.nodes) {
    const Vector3d v(p.x, p.y, p.z);
    lo = lo.cwiseMin(v);
    hi = hi.cwiseMax(v);
    c += v;
  }
  c /= nNodes;
  const double L = std::max((hi - lo).norm(), 1e-9);
  // Each held direction d at x is the row [d, (x - c)/L x d]: its product
  // with a rigid motion (t, w) is d . (t + w x (x - c)/L), the motion's
  // displacement along d at x.
  Eigen::Matrix<double, 6, 6> G = Eigen::Matrix<double, 6, 6>::Zero();
  std::vector<char> fixed(nNodes, 0);
  const auto add = [&](int n, const Vector3d& d) {
    const glm::dvec3& p = mesh.nodes[n];
    Eigen::Matrix<double, 6, 1> row;
    row.head<3>() = d;
    row.tail<3>() = ((Vector3d(p.x, p.y, p.z) - c) / L).cross(d);
    G += row * row.transpose();
  };
  for (int n : supports.fixedNodes)
    if (n >= 0 && n < nNodes && !fixed[n]) {
      fixed[n] = 1;
      for (int k = 0; k < 3; ++k)
        add(n, Vector3d::Unit(k));
    }
  std::vector<const HeldNode*> heldOf(nNodes, nullptr);
  for (const HeldNode& h : supports.held)
    if (h.node >= 0 && h.node < nNodes && !fixed[h.node]) {
      heldOf[h.node] = &h;
      for (int k = 0; k < 3; ++k)
        if (h.held[k])
          add(h.node, Vector3d(h.frame[k].x, h.frame[k].y, h.frame[k].z));
    }
  for (const Tie& tie : supports.ties) {
    Eigen::Matrix<double, 6, 1> row = Eigen::Matrix<double, 6, 1>::Zero();
    for (const Tie::Entry& e : tie.entries) {
      if (e.node < 0 || e.node >= nNodes || !heldOf[e.node] || e.k < 0 ||
          e.k > 2)
        continue;
      const glm::dvec3& f = heldOf[e.node]->frame[e.k];
      const Vector3d d(f.x, f.y, f.z);
      const glm::dvec3& p = mesh.nodes[e.node];
      row.head<3>() += e.coef * d;
      row.tail<3>() += e.coef * ((Vector3d(p.x, p.y, p.z) - c) / L).cross(d);
    }
    G += row * row.transpose();
  }
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6>> eig(G);
  const auto& ev = eig.eigenvalues(); // ascending
  if (ev(5) > 0 && ev(0) > 1e-10 * ev(5))
    return {};
  const Eigen::Matrix<double, 6, 1> v = eig.eigenvectors().col(0);
  const Vector3d t = v.head<3>();
  const Vector3d w = v.tail<3>() / L; // the rotation rate, per mm
  char buf[200];
  if (v.tail<3>().norm() < 1e-6 * v.norm()) {
    const Vector3d d = t.normalized();
    std::snprintf(buf, sizeof(buf), "slide along (%.3g, %.3g, %.3g)", d.x(),
                  d.y(), d.z());
    if (axisDir)
      *axisDir = glm::dvec3(d.x(), d.y(), d.z());
    if (turns)
      *turns = false;
    return buf;
  }
  // The point the motion turns about: where u is along w.
  Vector3d d = w.normalized();
  const Vector3d p = c + w.cross(t) / w.squaredNorm();
  // Signed so the largest component is positive, as a face's axis is.
  int big = 0;
  for (int k = 1; k < 3; ++k)
    if (std::abs(d(k)) > std::abs(d(big)))
      big = k;
  if (d(big) < 0)
    d = -d;
  std::snprintf(buf, sizeof(buf),
                "turn about an axis along (%.3g, %.3g, %.3g) through "
                "(%.4g, %.4g, %.4g) mm",
                d.x(), d.y(), d.z(), p.x(), p.y(), p.z());
  if (axisDir)
    *axisDir = glm::dvec3(d.x(), d.y(), d.z());
  if (axisPoint)
    *axisPoint = glm::dvec3(p.x(), p.y(), p.z());
  if (turns)
    *turns = true;
  return buf;
}

namespace {

// LargeDeformationFields, or with `large` false the small-deformation
// stress of the same displacement (SmallDeformationFields).
FemResults DeformationFields(const FemMesh& mesh,
                             const std::vector<Material>& byDomain,
                             const std::vector<glm::dvec3>& displacement,
                             bool large, const NodalTemperature* thermal) {
  FemResults out;
  const size_t nNodes = mesh.nodes.size();
  out.displacement = displacement;
  out.displacement.resize(nNodes, glm::dvec3(0.0));
  std::vector<Eigen::Matrix3d> accum(nNodes, Eigen::Matrix3d::Zero());
  std::vector<double> weight(nNodes, 0.0);
  for (size_t ti = 0; ti < mesh.tets.size() && !byDomain.empty(); ++ti) {
    const size_t d = mesh.tetDomain.empty() ? 0 : (size_t)mesh.tetDomain[ti];
    const Material& m = byDomain[std::min(d, byDomain.size() - 1)];
    const double lam =
        m.youngMPa * m.poisson / ((1 + m.poisson) * (1 - 2 * m.poisson));
    const double mu = m.youngMPa / (2 * (1 + m.poisson));
    const auto& tet = mesh.tets[ti];
    Vector3d X[10], U[10];
    for (int i = 0; i < 10; ++i) {
      const glm::dvec3& p = mesh.nodes[tet[i]];
      const glm::dvec3& u = out.displacement[tet[i]];
      X[i] = Vector3d(p.x, p.y, p.z);
      U[i] = Vector3d(u.x, u.y, u.z);
    }
    double vol = 0.0;
    for (const auto& g : kTetGauss) {
      Eigen::Matrix<double, 6, 30> B;
      vol += kTetW * std::abs(StrainDisp(X, g[0], g[1], g[2], B));
    }
    for (int k = 0; k < 10; ++k) {
      double dN[10][3];
      TetShapeGrad(kNodeRST[k][0], kNodeRST[k][1], kNodeRST[k][2], dN);
      Eigen::Matrix3d J = Eigen::Matrix3d::Zero();
      for (int i = 0; i < 10; ++i)
        J += X[i] * Vector3d(dN[i][0], dN[i][1], dN[i][2]).transpose();
      const Eigen::Matrix3d invJt = J.inverse().transpose();
      // F = I + du/dX, with dN/dX = J^-T dN/d(rst).
      Eigen::Matrix3d F = Eigen::Matrix3d::Identity();
      for (int i = 0; i < 10; ++i)
        F +=
            U[i] * (invJt * Vector3d(dN[i][0], dN[i][1], dN[i][2])).transpose();
      // The thermal strain at this node, alpha (T - T0) I.
      Eigen::Matrix3d eth = Eigen::Matrix3d::Zero();
      if (thermal && thermal->temperature.size() == nNodes)
        eth = m.expansionPerK *
              (thermal->temperature[tet[k]] - thermal->stressFreeC) *
              Eigen::Matrix3d::Identity();
      if (!large) {
        // The linear strain and Hooke's law, as SolveCases recovers them.
        const Eigen::Matrix3d G = F - Eigen::Matrix3d::Identity();
        const Eigen::Matrix3d eps = 0.5 * (G + G.transpose()) - eth;
        accum[tet[k]] +=
            vol *
            (lam * eps.trace() * Eigen::Matrix3d::Identity() + 2.0 * mu * eps);
        weight[tet[k]] += vol;
        continue;
      }
      const Eigen::Matrix3d E =
          0.5 * (F.transpose() * F - Eigen::Matrix3d::Identity()) - eth;
      const Eigen::Matrix3d S =
          lam * E.trace() * Eigen::Matrix3d::Identity() + 2.0 * mu * E;
      const double detF = F.determinant();
      if (!(std::abs(detF) > 0.0))
        continue;
      accum[tet[k]] += vol * (F * S * F.transpose()) / detF;
      weight[tet[k]] += vol;
    }
  }
  out.vonMises.assign(nNodes, 0.0);
  out.stress.assign(nNodes, Stress{});
  for (size_t n = 0; n < nNodes; ++n) {
    if (weight[n] > 0) {
      const Eigen::Matrix3d c = accum[n] / weight[n];
      Eigen::Matrix<double, 6, 1> v;
      v << c(0, 0), c(1, 1), c(2, 2), c(0, 1), c(1, 2), c(2, 0);
      out.vonMises[n] = VonMises(v);
      for (int k = 0; k < 6; ++k)
        out.stress[n][k] = v(k);
    }
    if (out.vonMises[n] > out.maxVonMises) {
      out.maxVonMises = out.vonMises[n];
      out.maxVmNode = static_cast<int>(n);
      out.maxVmAt = mesh.nodes[n];
    }
    const double dmag = glm::length(out.displacement[n]);
    if (dmag > out.maxDisplacement) {
      out.maxDisplacement = dmag;
      out.maxDispNode = static_cast<int>(n);
      out.maxDispAt = mesh.nodes[n];
    }
  }
  return out;
}

} // namespace

FemResults LargeDeformationFields(const FemMesh& mesh,
                                  const std::vector<Material>& byDomain,
                                  const std::vector<glm::dvec3>& displacement,
                                  const NodalTemperature* thermal) {
  return DeformationFields(mesh, byDomain, displacement, true, thermal);
}

FemResults
IntegrationPointFields(const FemMesh& mesh,
                       const std::vector<glm::dvec3>& displacement,
                       const std::vector<std::array<Stress, 4>>& ipStress,
                       const std::vector<std::array<double, 4>>& ipScalar) {
  FemResults out;
  const size_t nNodes = mesh.nodes.size();
  out.displacement = displacement;
  out.displacement.resize(nNodes, glm::dvec3(0.0));
  const bool scalar = !ipScalar.empty();
  std::vector<Eigen::Matrix<double, 7, 1>> accum(
      nNodes, Eigen::Matrix<double, 7, 1>::Zero());
  std::vector<double> weight(nNodes, 0.0);
  // The point nearest corner j has barycentric kGA there and kGB at the
  // others: a linear field c has the value kGB sum(c) + (kGA - kGB) c_j.
  constexpr int kMid[6][2] = {{0, 1}, {1, 2}, {2, 0}, {0, 3}, {1, 3}, {2, 3}};
  for (size_t ti = 0; ti < mesh.tets.size() && ti < ipStress.size(); ++ti) {
    const auto& tet = mesh.tets[ti];
    Vector3d X[10];
    for (int i = 0; i < 10; ++i) {
      const glm::dvec3& p = mesh.nodes[tet[i]];
      X[i] = Vector3d(p.x, p.y, p.z);
    }
    double vol = 0.0;
    for (const auto& g : kTetGauss) {
      Eigen::Matrix<double, 6, 30> B;
      vol += kTetW * std::abs(StrainDisp(X, g[0], g[1], g[2], B));
    }
    Eigen::Matrix<double, 7, 1> ip[4],
        sum = Eigen::Matrix<double, 7, 1>::Zero();
    for (int k = 0; k < 4; ++k) {
      for (int c = 0; c < 6; ++c)
        ip[k](c) = ipStress[ti][k][c];
      ip[k](6) = scalar && ti < ipScalar.size() ? ipScalar[ti][k] : 0.0;
      sum += ip[k];
    }
    Eigen::Matrix<double, 7, 1> at[10];
    for (int j = 0; j < 4; ++j)
      at[j] = (ip[j] - kGB * sum) / (kGA - kGB);
    for (int m = 0; m < 6; ++m)
      at[4 + m] = 0.5 * (at[kMid[m][0]] + at[kMid[m][1]]);
    for (int i = 0; i < 10; ++i) {
      accum[tet[i]] += vol * at[i];
      weight[tet[i]] += vol;
    }
  }
  out.vonMises.assign(nNodes, 0.0);
  out.stress.assign(nNodes, Stress{});
  if (scalar)
    out.plasticStrain.assign(nNodes, 0.0);
  for (size_t n = 0; n < nNodes; ++n) {
    if (weight[n] > 0) {
      const Eigen::Matrix<double, 7, 1> v = accum[n] / weight[n];
      const Eigen::Matrix<double, 6, 1> sv = v.head<6>();
      out.vonMises[n] = VonMises(sv);
      for (int k = 0; k < 6; ++k)
        out.stress[n][k] = v(k);
      if (scalar)
        out.plasticStrain[n] = std::max(0.0, v(6));
    }
    if (out.vonMises[n] > out.maxVonMises) {
      out.maxVonMises = out.vonMises[n];
      out.maxVmNode = static_cast<int>(n);
      out.maxVmAt = mesh.nodes[n];
    }
    if (scalar && out.plasticStrain[n] > out.maxPlasticStrain) {
      out.maxPlasticStrain = out.plasticStrain[n];
      out.maxPeNode = static_cast<int>(n);
      out.maxPeAt = mesh.nodes[n];
    }
    const double dmag = glm::length(out.displacement[n]);
    if (dmag > out.maxDisplacement) {
      out.maxDisplacement = dmag;
      out.maxDispNode = static_cast<int>(n);
      out.maxDispAt = mesh.nodes[n];
    }
  }
  return out;
}

FemResults SmallDeformationFields(const FemMesh& mesh,
                                  const std::vector<Material>& byDomain,
                                  const std::vector<glm::dvec3>& displacement,
                                  const NodalTemperature* thermal) {
  return DeformationFields(mesh, byDomain, displacement, false, thermal);
}

#ifdef HAVE_SPECTRA
namespace {
// (K - sigma*M)^-1 by CHOLESKY, which is what the shift-invert eigensolve
// needs here: a modal study refuses without a support, so K is symmetric
// positive definite. Spectra's stock SymShiftInvert takes the sparse/sparse
// path instead — it EXPANDS both operands to full symmetric matrices and
// factorizes with SparseLU, storing an L and a U for a matrix that needs one
// triangle. On the ~500k-DOF bonded group of an assembly study that is
// gigabytes, and it does not fail politely: the process is killed and the
// study simply never answers.
class SpdShiftInvert {
public:
  using Scalar = double;
  // Both matrices hold their LOWER triangle only, which is all
  // SimplicialLDLT<Lower> and SparseSymMatProd<Lower> ever read.
  SpdShiftInvert(const Eigen::SparseMatrix<double>& k,
                 const Eigen::SparseMatrix<double>& m)
      : k(k), m(m) {}
  Eigen::Index rows() const { return k.rows(); }
  Eigen::Index cols() const { return k.rows(); }
  // The fill-reducing ordering and the factor's shape, no values: what the
  // factor will hold is known before a byte of it is written. A shift of
  // zero then factors on it.
  uint64_t Analyze() {
    solver.analyzePattern(k);
    analyzed = solver.info() == Eigen::Success;
    return analyzed ? solver.PlannedNonZeros() : 0;
  }
  void set_shift(const Scalar& sigma) {
    if (sigma == 0.0) {
      if (analyzed)
        solver.factorize(k);
      else
        solver.compute(k);
    } else {
      const Eigen::SparseMatrix<double> a = k - sigma * m;
      solver.compute(a);
    }
    factored = solver.info() == Eigen::Success;
  }
  bool ok() const { return factored; }
  void perform_op(const Scalar* xIn, Scalar* yOut) const {
    Eigen::Map<const Eigen::VectorXd> x(xIn, k.rows());
    Eigen::Map<Eigen::VectorXd> y(yOut, k.rows());
    y = solver.solve(x);
  }

private:
  const Eigen::SparseMatrix<double>& k;
  const Eigen::SparseMatrix<double>& m;
  // analyzePattern sizes the factor's storage, but matrixL() asserts until
  // a factorization has run (a Debug or sanitizer build aborts there), so
  // the planned size is read off the storage the analysis allocated.
  struct Ldlt
      : Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>, Eigen::Lower> {
    uint64_t PlannedNonZeros() const {
      return static_cast<uint64_t>(this->m_matrix.nonZeros());
    }
  };
  Ldlt solver;
  bool factored = false;
  bool analyzed = false;
};

// SpdShiftInvert with known modes set apart (a free-free study's six rigid
// motions, docs/simulation/README.md#free-free-modes): after the solve,
// y <- y - R (M R)^T y, R M-orthonormal, so the operator (K - sigma M)^-1 M
// keeps every other eigenpair and sends R's to zero. The projector is
// M-self-adjoint and commutes with the operator, so the product is a
// symmetric generalized problem Spectra can take. Null R: no projection.
class ProjectedShiftInvert {
public:
  using Scalar = double;
  ProjectedShiftInvert(const Eigen::SparseMatrix<double>& k,
                       const Eigen::SparseMatrix<double>& m,
                       const Eigen::MatrixXd* r, const Eigen::MatrixXd* mr)
      : inner(k, m), r(r), mr(mr) {}
  Eigen::Index rows() const { return inner.rows(); }
  Eigen::Index cols() const { return inner.cols(); }
  void set_shift(const Scalar& sigma) { inner.set_shift(sigma); }
  uint64_t Analyze() { return inner.Analyze(); }
  bool ok() const { return inner.ok(); }
  void perform_op(const Scalar* xIn, Scalar* yOut) const {
    inner.perform_op(xIn, yOut);
    if (r == nullptr)
      return;
    Eigen::Map<Eigen::VectorXd> y(yOut, inner.rows());
    y -= *r * (mr->transpose() * y);
  }

private:
  SpdShiftInvert inner;
  const Eigen::MatrixXd* r;
  const Eigen::MatrixXd* mr;
};
} // namespace

std::optional<std::vector<FemResults::ModeShape>>
SolveModal(const FemMesh& mesh, const Material& material,
           const std::vector<int>& fixedNodes, int numModes,
           std::string* error) {
  return SolveModal(mesh, std::vector<Material>{material}, fixedNodes, numModes,
                    error);
}

std::optional<std::vector<FemResults::ModeShape>>
SolveModal(const FemMesh& mesh, const std::vector<Material>& byDomain,
           const std::vector<int>& fixedNodes, int numModes,
           std::string* error) {
  if (fixedNodes.empty()) {
    if (error)
      *error = "modal analysis needs at least one fixed support";
    return std::nullopt;
  }
  Supports supports;
  supports.fixedNodes = fixedNodes;
  return SolveModal(mesh, byDomain, supports, numModes, error);
}

std::optional<std::vector<FemResults::ModeShape>>
SolveModal(const FemMesh& mesh, const std::vector<Material>& byDomain,
           const Supports& supports, int numModes, std::string* error,
           bool freeFree, double* massKg, uint64_t availableBytes,
           bool availableFromMachine) {
  auto fail = [&](const std::string& m)
      -> std::optional<std::vector<FemResults::ModeShape>> {
    if (error)
      *error = m;
    return std::nullopt;
  };
  const int nNodes = static_cast<int>(mesh.nodes.size());
  if (nNodes == 0 || mesh.tets.empty())
    return fail("empty mesh");
  if (byDomain.empty())
    return fail("no material");
  for (const Material& m : byDomain) {
    if (m.youngMPa <= 0)
      return fail("material has no stiffness data");
    if (m.densityTPerMM3 <= 0)
      return fail("material has no density (needed for modal mass)");
  }
  const auto matOf = [&](size_t t) -> const Material& {
    const size_t d = mesh.tetDomain.empty() ? 0 : (size_t)mesh.tetDomain[t];
    return byDomain[std::min(d, byDomain.size() - 1)];
  };
  std::vector<Eigen::Matrix<double, 6, 6>> Ds;
  for (const Material& m : byDomain)
    Ds.push_back(Elasticity(m.youngMPa, m.poisson));
  if (numModes < 1)
    numModes = 1;

  // Reduced-DOF map; the supports must hold every rigid motion so K is
  // positive-definite (sigma=0 shift-invert), or there are none at all
  // (free-free: a negative shift, below). A held node's DOF are taken in its
  // frame, as the static solve takes them.
  const bool unsupported = supports.fixedNodes.empty() &&
                           supports.held.empty() && supports.ties.empty();
  if (freeFree && !unsupported)
    return fail("a free-free modal study has no support: it is the part "
                "hanging free, and a support would make it another problem; "
                "remove the supports, or set free: false");
  if (!freeFree && unsupported)
    return fail("modal analysis needs at least one support (or free: true, "
                "the part with none: a free-free study)");
  for (const HeldNode& h : supports.held)
    for (int k = 0; k < 3; ++k)
      if (h.held[k] && h.value[k] != 0.0)
        return fail("a modal study holds its supports at zero: a mode has "
                    "no prescribed displacement");
  if (!freeFree)
    if (const std::string free = FreeRigidMotion(mesh, supports); !free.empty())
      return fail("model is insufficiently constrained (singular stiffness "
                  "matrix): its supports leave it free to " +
                  free);
  const Reduction red = MakeReduction(mesh, supports);
  const std::vector<int>& dofMap = red.dofs.map;
  const int nFree = red.dofs.nFree;
  const bool framed = red.AnyFrame() || !red.elims.empty();
  // A free-free study finds its six rigid modes and `numModes` elastic ones.
  constexpr int kRigidModes = 6;
  if (nFree < numModes + (freeFree ? kRigidModes : 0) + 1)
    return fail("mesh too small for the requested modes");
  // Each node's row of the consistent scalar mass matrix, summed over its
  // elements and every node (held or not): M r for a unit translation r,
  // what a mode's effective mass is read against.
  std::vector<double> nodeMass(nNodes, 0.0);

  // K and M, only the LOWER triangle of each: Spectra reads both operands
  // through selfadjointView<Lower>. K is built in place (AddElements); M
  // from triplets in a scoped pass, a third of K's (one direction's pairs).
  Eigen::SparseMatrix<double> K = ReducedPattern(mesh, red, true),
                              M(nFree, nFree);
  if (K.rows() != nFree)
    return fail("the stiffness matrix has more entries than its indices hold");
  {
    const auto element = [&](size_t ti, Eigen::Matrix<double, 30, 30>& Ke) {
      const auto& tet = mesh.tets[ti];
      const size_t dom =
          mesh.tetDomain.empty() ? 0 : (size_t)mesh.tetDomain[ti];
      const Eigen::Matrix<double, 6, 6>& D = Ds[std::min(dom, Ds.size() - 1)];
      Vector3d X[10];
      for (int i = 0; i < 10; ++i) {
        const auto& p = mesh.nodes[tet[i]];
        X[i] = Vector3d(p.x, p.y, p.z);
      }
      Ke.setZero();
      for (const auto& g : kTetGauss) {
        Eigen::Matrix<double, 6, 30> B;
        const double detJ = StrainDisp(X, g[0], g[1], g[2], B);
        if (std::abs(detJ) < 1e-12)
          return false;
        Ke += (kTetW * std::abs(detJ)) * (B.transpose() * D * B);
      }
      return true;
    };
    if (!AddElements(mesh, red, true, element, K))
      return fail("mesh has a degenerate element");
  }
  K.makeCompressed();
  {
    std::vector<Eigen::Triplet<double>> mt;
    mt.reserve(mesh.tets.size() * 165); // 10*11/2 pairs, three directions
    for (size_t ti = 0; ti < mesh.tets.size(); ++ti) {
      const auto& tet = mesh.tets[ti];
      const double rho = matOf(ti).densityTPerMM3;
      Vector3d X[10];
      for (int i = 0; i < 10; ++i) {
        const auto& p = mesh.nodes[tet[i]];
        X[i] = Vector3d(p.x, p.y, p.z);
      }
      Eigen::Matrix<double, 10, 10> Me = Eigen::Matrix<double, 10, 10>::Zero();
      for (const auto& g : kTetGauss) {
        Eigen::Matrix<double, 6, 30> B; // only detJ is wanted here
        const double dV = kTetW * std::abs(StrainDisp(X, g[0], g[1], g[2], B));
        double N[10];
        TetShape(g[0], g[1], g[2], N);
        for (int i = 0; i < 10; ++i)
          for (int j = 0; j < 10; ++j)
            Me(i, j) += rho * dV * N[i] * N[j];
      }
      for (int i = 0; i < 10; ++i)
        for (int j = 0; j < 10; ++j)
          nodeMass[tet[i]] += Me(i, j);
      // Consistent mass couples same-direction DOFs (block-diagonal in x/y/z);
      // a node held in its own frame takes it there, as K does.
      if (framed) {
        Eigen::Matrix<double, 30, 30> Me30 =
            Eigen::Matrix<double, 30, 30>::Zero();
        for (int i = 0; i < 10; ++i)
          for (int j = 0; j < 10; ++j)
            for (int d = 0; d < 3; ++d)
              Me30(3 * i + d, 3 * j + d) = Me(i, j);
        red.Scatter(tet, Me30, mt, true);
        continue;
      }
      for (int i = 0; i < 10; ++i)
        for (int j = 0; j < 10; ++j)
          for (int d = 0; d < 3; ++d) {
            const int ga = dofMap[3 * tet[i] + d];
            const int gb = dofMap[3 * tet[j] + d];
            if (ga >= 0 && gb >= 0 && ga >= gb)
              mt.emplace_back(ga, gb, Me(i, j));
          }
    }
    M.setFromTriplets(mt.begin(), mt.end());
  }
  M.makeCompressed();

  // Generalized eigenproblem K phi = lambda M phi, lowest eigenvalues via
  // shift-invert at sigma=0 (K is positive-definite here). Free-free, K is
  // singular on its six rigid motions, so the shift is negative: K - sigma M
  // is then positive definite, and every eigenvalue (all >= 0) is nearer to
  // it the lower it is. A millionth of the mean diagonal ratio, which is far
  // above an elastic mode's eigenvalue, sits below the first elastic one
  // and keeps K - sigma M conditioned (about 1e6 times K's own spread).
  // The body's mass (t) and centre, and, free-free, its six rigid motions
  // in the solved DOF (no support, so every node's x, y, z is free, in the
  // world frame): unit translations and small rotations about the centre,
  // made M-orthonormal.
  double totalMass = 0.0;
  glm::dvec3 centroid(0.0);
  for (int n = 0; n < nNodes; ++n) {
    totalMass += nodeMass[n];
    centroid += nodeMass[n] * mesh.nodes[n];
  }
  if (massKg)
    *massKg = totalMass * 1000.0; // t -> kg
  if (totalMass > 0)
    centroid /= totalMass;
  const auto Mx = [&](const Eigen::VectorXd& v) -> Eigen::VectorXd {
    return M.selfadjointView<Eigen::Lower>() * v;
  };
  const auto Kx = [&](const Eigen::VectorXd& v) -> Eigen::VectorXd {
    return K.selfadjointView<Eigen::Lower>() * v;
  };
  Eigen::MatrixXd rigid, rigidM; // nFree x 6: R, M R (free-free only)
  if (freeFree) {
    rigid.setZero(nFree, kRigidModes);
    for (int n = 0; n < nNodes; ++n) {
      const glm::dvec3 r = mesh.nodes[n] - centroid;
      const double rv[3] = {r.x, r.y, r.z};
      for (int d = 0; d < 3; ++d) {
        const int g = dofMap[3 * n + d];
        if (g < 0)
          continue;
        rigid(g, d) = 1.0;
        // Rotation about axis k: (e_k x r)_d.
        for (int k = 0; k < 3; ++k) {
          const int a = (k + 1) % 3, b = (k + 2) % 3;
          if (d == b)
            rigid(g, 3 + k) = rv[a];
          else if (d == a)
            rigid(g, 3 + k) = -rv[b];
        }
      }
    }
    rigidM.resize(nFree, kRigidModes);
    for (int k = 0; k < kRigidModes; ++k)
      rigidM.col(k) = Mx(rigid.col(k));
    // M-orthonormal: R <- R L^-T with L L^T = R^T M R.
    const Eigen::LLT<Eigen::MatrixXd> gram(rigid.transpose() * rigidM);
    if (gram.info() != Eigen::Success)
      return fail("a free-free study's body has no rigid motions to set "
                  "apart (its mesh has no mass)");
    const Eigen::MatrixXd Linv = gram.matrixL().solve(
        Eigen::MatrixXd::Identity(kRigidModes, kRigidModes));
    rigid = rigid * Linv.transpose();
    rigidM = rigidM * Linv.transpose();
  }

  // Generalized eigenproblem K phi = lambda M phi, lowest eigenvalues via
  // shift-invert at sigma=0 (K is positive-definite here). Free-free, K is
  // singular on its six rigid motions, which are known: they are set apart
  // (the operator projects them out, so it sees only the elastic modes;
  // asked for a six-fold eigenvalue the Lanczos iteration misses some of
  // it) and K - sigma M is factorized at a negative shift, where it is
  // positive definite and every elastic eigenvalue is nearer to it the
  // lower it is. A millionth of the mean diagonal ratio keeps it
  // conditioned (about 1e6 times K's own spread).
  double sigma = 0.0;
  if (freeFree) {
    double trK = 0.0, trM = 0.0;
    for (int d = 0; d < nFree; ++d) {
      trK += K.coeff(d, d);
      trM += M.coeff(d, d);
    }
    if (!(trK > 0) || !(trM > 0))
      return fail("a free-free study's mesh has no stiffness or no mass");
    sigma = -1e-6 * trK / trM;
  }
  using OpType = ProjectedShiftInvert;
  using BOpType = Spectra::SparseSymMatProd<double>;
  OpType op(K, M, freeFree ? &rigid : nullptr, freeFree ? &rigidM : nullptr);
  BOpType Bop(M);
  const int nev = std::min(numModes, nFree - (freeFree ? kRigidModes : 0) - 1);
  if (nev < 1)
    return fail("mesh too small for the requested modes");
  const int ncv = std::min(std::max(2 * nev + 1, 20), nFree);
  // The factor dominates (L is 62 % of a 694k-DOF wing's peak), and its
  // size is known exactly from the ordering before a value is written: a
  // solve that will not fit is refused here, not by the OOM killer.
  const uint64_t factorNonZeros = op.Analyze();
  const uint64_t need =
      ModalSolveBytes(factorNonZeros, static_cast<uint64_t>(K.nonZeros()),
                      static_cast<size_t>(nFree), ncv + nev);
  LOG_INFO("fem: modal solve of {} DOF: factor {} non-zeros, {:.2f} GB "
           "beside the mesh",
           nFree, factorNonZeros, need / 1e9);
  TraceMemoryEstimate("modal_solve", nFree, 0, need);
  if (availableBytes > 0 && need > availableBytes) {
    char buf[360];
    std::snprintf(buf, sizeof buf,
                  "a modal solve of %d degrees of freedom would need about "
                  "%.2f GB (its factor has %.3g non-zeros), and %.2f GB is "
                  "free -- its eigensolve factors the stiffness directly, so "
                  "it was not started. A coarser mesh_size solves it",
                  nFree, need / 1e9, static_cast<double>(factorNonZeros),
                  availableBytes / 1e9);
    return fail(
        RefuseForMemory({"modal_solve", static_cast<uint64_t>(nFree), 0, need,
                         availableBytes, buf, availableFromMachine}));
  }
  Spectra::SymGEigsShiftSolver<OpType, BOpType, Spectra::GEigsMode::ShiftInvert>
      geigs(op, Bop, nev, ncv, sigma);
  // The constructor sets the shift, which is where the factorization happens.
  if (!op.ok())
    return fail(
        freeFree ? std::string("a free-free study's shifted stiffness did not "
                               "factor")
                 : std::string("model is insufficiently constrained (singular "
                               "stiffness matrix)"));
  try {
    if (freeFree) {
      // Start in the elastic space: a start vector with a rigid part keeps
      // that part through the projection's rounding.
      Eigen::VectorXd start = Eigen::VectorXd::Ones(nFree);
      for (int i = 0; i < nFree; ++i)
        start(i) += std::sin(1.7 * i);
      start -= rigid * (rigidM.transpose() * start);
      geigs.init(start.data());
    } else {
      geigs.init();
    }
    geigs.compute(Spectra::SortRule::LargestMagn, 1000, 1e-10,
                  Spectra::SortRule::SmallestAlge);
  } catch (const std::exception& e) {
    return fail(std::string("modal eigensolver failed: ") + e.what());
  }
  if (geigs.info() != Spectra::CompInfo::Successful)
    return fail("modal eigensolver did not converge");
  const Eigen::VectorXd evals = geigs.eigenvalues(); // omega^2, ascending
  const Eigen::MatrixXd evecs = geigs.eigenvectors();

  constexpr double kTwoPi = 6.283185307179586;
  std::vector<FemResults::ModeShape> modes;
  // One mode from its shape in the solved DOF: its displacement normalized
  // to max |u| = 1 for display, and its effective mass along x, y, z.
  const auto addMode = [&](const Eigen::VectorXd& phi, double lambda,
                           bool rigidMode) {
    FemResults::ModeShape mode;
    mode.rigid = rigidMode;
    mode.frequencyHz = std::sqrt(std::max(lambda, 0.0)) / kTwoPi;
    mode.displacement.assign(nNodes, glm::dvec3(0, 0, 0));
    const double modalMass = phi.dot(Mx(phi));
    glm::dvec3 participation(0.0); // phi^T M r per direction
    double maxMag = 0.0;
    for (int n = 0; n < nNodes; ++n) {
      const glm::dvec3 u = red.NodeDisplacement(phi, n);
      mode.displacement[n] = u;
      participation += nodeMass[n] * u;
      maxMag = std::max(maxMag, glm::length(u));
    }
    if (modalMass > 0)
      mode.effectiveMassKg =
          1000.0 * participation * participation / modalMass; // t -> kg
    if (maxMag > 0)
      for (auto& u : mode.displacement)
        u /= maxMag;
    modes.push_back(std::move(mode));
  };
  // The rigid modes first: each its Rayleigh quotient r^T K r / r^T M r,
  // which a stiffness that holds rigid motion free makes zero to rounding.
  if (freeFree)
    for (int k = 0; k < kRigidModes; ++k) {
      const Eigen::VectorXd r = rigid.col(k);
      addMode(r, r.dot(Kx(r)) / r.dot(Mx(r)), true);
    }
  for (int m = 0; m < evals.size(); ++m)
    addMode(evecs.col(m), evals(m), false);
  return modes;
}

std::optional<std::vector<FemResults::ModeShape>>
SolveBuckling(const FemMesh& mesh, const std::vector<Material>& byDomain,
              const Supports& supports,
              const std::vector<glm::dvec3>& baseDisplacement, int numFactors,
              std::string* error) {
  auto fail = [&](const std::string& m)
      -> std::optional<std::vector<FemResults::ModeShape>> {
    if (error)
      *error = m;
    return std::nullopt;
  };
  const int nNodes = static_cast<int>(mesh.nodes.size());
  if (nNodes == 0 || mesh.tets.empty())
    return fail("empty mesh");
  if (byDomain.empty())
    return fail("no material");
  for (const Material& m : byDomain)
    if (m.youngMPa <= 0)
      return fail("material has no stiffness data");
  if (baseDisplacement.size() != mesh.nodes.size())
    return fail("the base state is not one displacement per node");
  std::vector<Eigen::Matrix<double, 6, 6>> Ds;
  for (const Material& m : byDomain)
    Ds.push_back(Elasticity(m.youngMPa, m.poisson));
  numFactors = std::max(numFactors, 1);

  const Reduction red = MakeReduction(mesh, supports);
  const int nFree = red.dofs.nFree;
  if (nFree == 0)
    return fail("model is fully constrained (no free DOF)");
  if (nFree < numFactors + 2)
    return fail("mesh too small for the requested buckling factors");

  // K and the geometric stiffness K_G, LOWER triangles only (all the
  // Cholesky factor and SparseSymMatProd<Lower> read), each in a scoped
  // pass. K_G at each of the four Gauss points: the base state's stress
  // sigma = D B u_e, and for every pair of nodes grad N_a . sigma . grad N_b
  // dV on the identity block -- the rule CalculiX's C3D10 uses.
  // Both in place on one pattern (AddElements).
  Eigen::SparseMatrix<double> K = ReducedPattern(mesh, red, true);
  if (K.rows() != nFree)
    return fail("the stiffness matrix has more entries than its indices hold");
  Eigen::SparseMatrix<double> A = K;
  for (int pass = 0; pass < 2; ++pass) {
    const auto element = [&](size_t ti, Eigen::Matrix<double, 30, 30>& Ke) {
      const auto& tet = mesh.tets[ti];
      const size_t dom =
          mesh.tetDomain.empty() ? 0 : (size_t)mesh.tetDomain[ti];
      const Eigen::Matrix<double, 6, 6>& D = Ds[std::min(dom, Ds.size() - 1)];
      Vector3d X[10];
      Eigen::Matrix<double, 30, 1> ue;
      for (int i = 0; i < 10; ++i) {
        const auto& p = mesh.nodes[tet[i]];
        X[i] = Vector3d(p.x, p.y, p.z);
        const auto& d = baseDisplacement[tet[i]];
        ue(3 * i + 0) = d.x;
        ue(3 * i + 1) = d.y;
        ue(3 * i + 2) = d.z;
      }
      Ke.setZero();
      for (const auto& g : kTetGauss) {
        Eigen::Matrix<double, 6, 30> B;
        const double detJ = StrainDisp(X, g[0], g[1], g[2], B);
        if (std::abs(detJ) < 1e-12)
          return false;
        const double w = kTetW * std::abs(detJ);
        if (pass == 0) {
          Ke += w * (B.transpose() * D * B);
          continue;
        }
        const Eigen::Matrix<double, 6, 1> s = D * (B * ue);
        Eigen::Matrix3d sig;
        sig << s(0), s(3), s(5), s(3), s(1), s(4), s(5), s(4), s(2);
        // The physical gradients, read back off B's diagonal entries.
        Eigen::Matrix<double, 3, 10> G;
        for (int i = 0; i < 10; ++i)
          G.col(i) = Vector3d(B(0, 3 * i), B(1, 3 * i + 1), B(2, 3 * i + 2));
        const Eigen::Matrix<double, 10, 10> S = G.transpose() * sig * G;
        // -K_G: the matrix whose largest eigenvalues are 1 / the smallest
        // positive factors.
        for (int a = 0; a < 10; ++a)
          for (int b = 0; b < 10; ++b)
            for (int k = 0; k < 3; ++k)
              Ke(3 * a + k, 3 * b + k) -= w * S(a, b);
      }
      return true;
    };
    if (!AddElements(mesh, red, true, element, pass == 0 ? K : A))
      return fail("mesh has a degenerate element");
  }
  K.makeCompressed();
  A.makeCompressed();

  // -K_G phi = mu K phi: K is the B matrix, positive definite once held,
  // and -K_G may be indefinite, which the Cholesky mode takes as it is.
  // lambda = 1 / mu; the largest |mu| are the factors nearest zero, of
  // either sign.
  using OpType = Spectra::SparseSymMatProd<double>;
  using BOpType = Spectra::SparseCholesky<double>;
  BOpType Bop(K);
  if (Bop.info() != Spectra::CompInfo::Successful)
    return fail(
        "model is insufficiently constrained (singular stiffness matrix)");
  OpType op(A);
  const auto solve = [&](Spectra::SortRule rule, int nev, Eigen::VectorXd& mu,
                         Eigen::MatrixXd& phi, std::string* why) {
    nev = std::min(nev, nFree - 2);
    const int ncv = std::min(std::max(2 * nev + 1, 20), nFree);
    Spectra::SymGEigsSolver<OpType, BOpType, Spectra::GEigsMode::Cholesky>
        geigs(op, Bop, nev, ncv);
    try {
      geigs.init();
      geigs.compute(rule, 1000, 1e-10, rule);
    } catch (const std::exception& e) {
      *why = std::string("the buckling eigensolve failed: ") + e.what();
      return false;
    }
    if (geigs.info() != Spectra::CompInfo::Successful) {
      *why = "the buckling eigensolve did not converge";
      return false;
    }
    mu = geigs.eigenvalues();
    phi = geigs.eigenvectors();
    return true;
  };
  Eigen::VectorXd mu;
  Eigen::MatrixXd phi;
  std::string why;
  if (!solve(Spectra::SortRule::LargestMagn, numFactors, mu, phi, &why))
    return fail(why);
  // Rounding leaves a mu of a few parts in 1e10 of the largest where there
  // is none (pure tension): below this it is no factor at all.
  double scale = 0.0;
  for (int m = 0; m < mu.size(); ++m)
    scale = std::max(scale, std::abs(mu(m)));
  if (!(scale > 0.0))
    return std::vector<FemResults::ModeShape>{}; // no stress, nothing buckles
  const double tiny = 1e-8 * scale;
  bool positive = false;
  for (int m = 0; m < mu.size(); ++m)
    positive = positive || mu(m) > tiny;
  // Every factor nearest zero is negative (the load mostly pulls): the
  // smallest positive one, if the load has one, is looked for on its own.
  std::vector<std::pair<double, Eigen::VectorXd>> found;
  for (int m = 0; m < mu.size(); ++m)
    if (std::abs(mu(m)) > tiny)
      found.push_back({mu(m), phi.col(m)});
  if (!positive) {
    Eigen::VectorXd mu2;
    Eigen::MatrixXd phi2;
    if (solve(Spectra::SortRule::LargestAlge, 1, mu2, phi2, &why) &&
        mu2.size() > 0 && mu2(0) > tiny)
      found.push_back({mu2(0), phi2.col(0)});
  }
  // Ascending by |factor|, i.e. descending by |mu|.
  std::sort(found.begin(), found.end(), [](const auto& a, const auto& b) {
    return std::abs(a.first) > std::abs(b.first);
  });
  std::vector<FemResults::ModeShape> modes;
  for (const auto& [m, v] : found) {
    FemResults::ModeShape mode;
    mode.factor = 1.0 / m;
    mode.displacement.resize(nNodes);
    double maxMag = 0.0;
    for (int n = 0; n < nNodes; ++n) {
      mode.displacement[n] = red.NodeDisplacement(v, n);
      maxMag = std::max(maxMag, glm::length(mode.displacement[n]));
    }
    if (maxMag > 0)
      for (auto& u : mode.displacement)
        u /= maxMag;
    modes.push_back(std::move(mode));
  }
  return modes;
}
#else  // !HAVE_SPECTRA
// Both overloads, and the single-material one delegates exactly as the real
// implementation does: a stub that covers only one of them links on a build
// with Spectra and fails on the build that needs the stub — which is the
// only build nobody compiles by accident (Ubuntu ships no Spectra, so the
// stock-container job is what catches it).
std::optional<std::vector<FemResults::ModeShape>>
SolveModal(const FemMesh&, const std::vector<Material>&,
           const std::vector<int>&, int, std::string* error) {
  if (error)
    *error = "built without modal support (Spectra not found)";
  return std::nullopt;
}
std::optional<std::vector<FemResults::ModeShape>>
SolveModal(const FemMesh&, const std::vector<Material>&, const Supports&, int,
           std::string* error, bool, double*, uint64_t, bool) {
  if (error)
    *error = "built without modal support (Spectra not found)";
  return std::nullopt;
}
std::optional<std::vector<FemResults::ModeShape>>
SolveModal(const FemMesh& mesh, const Material& material,
           const std::vector<int>& fixedNodes, int numModes,
           std::string* error) {
  return SolveModal(mesh, std::vector<Material>{material}, fixedNodes, numModes,
                    error);
}
std::optional<std::vector<FemResults::ModeShape>>
SolveBuckling(const FemMesh&, const std::vector<Material>&, const Supports&,
              const std::vector<glm::dvec3>&, int, std::string* error) {
  if (error)
    *error = "built without buckling support (Spectra not found)";
  return std::nullopt;
}
#endif // HAVE_SPECTRA

std::optional<std::vector<FemResults>>
SolveBoltedCases(const FemMesh& mesh, const std::vector<Material>& byDomain,
                 const Supports& supports,
                 const std::vector<std::vector<FaceLoad>>& cases,
                 const std::vector<BoltSpring>& bolts, std::string* error,
                 const glm::dvec3& gravityAccel, const SolveOptions& options,
                 SolveReport* report) {
  auto fail =
      [&](const std::string& m) -> std::optional<std::vector<FemResults>> {
    if (error)
      *error = m;
    return std::nullopt;
  };
  const size_t m = bolts.size(), nCases = cases.size();
  if (m == 0)
    return SolveCases(mesh, byDomain, supports, cases, error, gravityAccel,
                      options, report);
  if (nCases == 0)
    return fail("no load case to solve");
  for (const BoltSpring& b : bolts)
    if (!(b.stiffnessNmm > 0.0) || !(b.preloadN > 0.0) || b.headTris.empty() ||
        b.nutTris.empty())
      return fail("a preloaded screw has no stiffness, no preload or no "
                  "face to bear on");
  // The cases, the load every case shares alone (gravity, a prescribed
  // displacement), and a unit clamp per screw, on one K.
  std::vector<std::vector<FaceLoad>> all = cases;
  all.push_back({});
  for (const BoltSpring& b : bolts)
    all.push_back(BoltClamp(b, 1.0));
  Supports bare = supports;
  bare.reactions = false;
  SolveReport first;
  auto solved = SolveCases(mesh, byDomain, bare, all, error, gravityAccel,
                           options, &first);
  if (!solved)
    return std::nullopt;
  const int nNodes = static_cast<int>(mesh.nodes.size());
  // Each unit clamp's consistent nodal loads c_j: a screw's elongation
  // under u is -c_j . u (its nut's face moving away from its head's).
  std::vector<int> allDofs(3 * nNodes);
  for (int d = 0; d < 3 * nNodes; ++d)
    allDofs[d] = d;
  std::vector<Eigen::VectorXd> c(m);
  for (size_t j = 0; j < m; ++j) {
    c[j] = Eigen::VectorXd::Zero(3 * nNodes);
    std::string err;
    if (!AssembleFaceLoads(mesh, BoltClamp(bolts[j], 1.0), allDofs, c[j], &err))
      return fail("a preloaded screw's faces: " + err);
  }
  const auto dot = [&](size_t j, const std::vector<glm::dvec3>& u) {
    double sum = 0.0;
    for (int n = 0; n < nNodes; ++n)
      for (int k = 0; k < 3; ++k)
        sum += c[j](3 * n + k) * u[n][k];
    return sum;
  };
  // y_j = the unit clamp's answer, less what every case shares.
  const std::vector<glm::dvec3>& shared = (*solved)[nCases].displacement;
  std::vector<std::vector<glm::dvec3>> y(m);
  for (size_t j = 0; j < m; ++j) {
    y[j] = (*solved)[nCases + 1 + j].displacement;
    for (int n = 0; n < nNodes; ++n)
      y[j][n] -= shared[n];
  }
  // The joint's flexibility between the screws' faces, H = C^T Y, and the
  // screws' own, D^-1: a tension change dT = -(D^-1 + H)^-1 C^T x.
  Eigen::MatrixXd A(m, m);
  for (size_t i = 0; i < m; ++i)
    for (size_t j = 0; j < m; ++j)
      A(i, j) = dot(i, y[j]);
  A = 0.5 * (A + A.transpose()).eval();
  Eigen::VectorXd memberStiffness(m);
  for (size_t j = 0; j < m; ++j) {
    if (!(A(j, j) > 0.0))
      return fail("a preloaded screw's faces do not approach under its "
                  "clamp: the parts between them carry nothing");
    memberStiffness(j) = 1.0 / A(j, j);
    A(j, j) += 1.0 / bolts[j].stiffnessNmm;
  }
  const Eigen::LDLT<Eigen::MatrixXd> flex(A);
  if (flex.info() != Eigen::Success || !flex.isPositive())
    return fail("the preloaded screws' joint is not stiff between their "
                "faces");
  Eigen::VectorXd preload(m);
  for (size_t j = 0; j < m; ++j)
    preload(j) = bolts[j].preloadN;
  auto given = std::make_shared<std::vector<std::vector<glm::dvec3>>>();
  std::vector<std::vector<FaceLoad>> loaded = cases;
  std::vector<Eigen::VectorXd> tension(nCases);
  for (size_t k = 0; k < nCases; ++k) {
    const std::vector<glm::dvec3>& x = (*solved)[k].displacement;
    Eigen::VectorXd cx(m);
    for (size_t j = 0; j < m; ++j)
      cx(j) = dot(j, x);
    tension[k] = preload - flex.solve(cx);
    std::vector<glm::dvec3> u = x;
    for (size_t j = 0; j < m; ++j) {
      for (int n = 0; n < nNodes; ++n)
        u[n] += tension[k](j) * y[j][n];
      for (FaceLoad& f : BoltClamp(bolts[j], tension[k](j)))
        loaded[k].push_back(std::move(f));
    }
    given->push_back(std::move(u));
  }
  // Each answer held to K u = f with the screws' forces among its loads,
  // and its stresses and reactions read from it, as any answer's.
  SolveOptions check = options;
  check.given = given;
  check.givenName = first.solver;
  check.givenPrecision = 0.0;
  SolveReport second;
  auto out = SolveCases(mesh, byDomain, supports, loaded, error, gravityAccel,
                        check, &second);
  if (!out)
    return std::nullopt;
  for (size_t k = 0; k < nCases; ++k)
    for (size_t j = 0; j < m; ++j) {
      FemResults::BoltForce f;
      f.preloadN = bolts[j].preloadN;
      f.forceN = tension[k](j);
      f.stiffnessNmm = bolts[j].stiffnessNmm;
      f.memberStiffnessNmm = memberStiffness(j);
      (*out)[k].bolts.push_back(f);
    }
  if (report) {
    *report = first;
    report->worstResidual = std::max(first.worstResidual, second.worstResidual);
    report->worstEnergyResidual =
        std::max(first.worstEnergyResidual, second.worstEnergyResidual);
  }
  return out;
}

#else // !HAVE_FEM_SOLVER

bool SolverAvailable() { return false; }
bool ModalAvailable() { return false; }

FemResults SmallDeformationFields(const FemMesh&, const std::vector<Material>&,
                                  const std::vector<glm::dvec3>& displacement,
                                  const NodalTemperature*) {
  FemResults out;
  out.displacement = displacement;
  return out;
}
FemResults IntegrationPointFields(const FemMesh&,
                                  const std::vector<glm::dvec3>& displacement,
                                  const std::vector<std::array<Stress, 4>>&,
                                  const std::vector<std::array<double, 4>>&) {
  FemResults out;
  out.displacement = displacement;
  return out;
}
FemResults LargeDeformationFields(const FemMesh&, const std::vector<Material>&,
                                  const std::vector<glm::dvec3>& displacement,
                                  const NodalTemperature*) {
  FemResults out;
  out.displacement = displacement;
  return out;
}

std::string FreeRigidMotion(const FemMesh&, const Supports&, glm::dvec3*,
                            glm::dvec3*, bool*) {
  return {};
}

std::optional<std::vector<FemResults>>
SolveCases(const FemMesh&, const std::vector<Material>&, const Supports&,
           const std::vector<std::vector<FaceLoad>>&, std::string* error,
           const glm::dvec3&, const SolveOptions&, SolveReport*) {
  if (error)
    *error = "built without the FEM solver (Eigen)";
  return std::nullopt;
}

std::optional<FemResults> Solve(const FemMesh&, const std::vector<Material>&,
                                const std::vector<int>&,
                                const std::vector<FaceLoad>&,
                                std::string* error, const glm::dvec3&) {
  if (error)
    *error = "built without FEM solver support (Eigen not found)";
  return std::nullopt;
}

std::optional<FemResults> Solve(const FemMesh& mesh, const Material& material,
                                const std::vector<int>& fixedNodes,
                                const std::vector<FaceLoad>& loads,
                                std::string* error,
                                const glm::dvec3& gravityAccel) {
  return Solve(mesh, std::vector<Material>{material}, fixedNodes, loads, error,
               gravityAccel);
}

std::optional<std::vector<FemResults>>
SolveCases(const FemMesh&, const std::vector<Material>&,
           const std::vector<int>&, const std::vector<std::vector<FaceLoad>>&,
           std::string* error, const glm::dvec3&, const SolveOptions&,
           SolveReport*) {
  if (error)
    *error = "built without FEM solver support (Eigen not found)";
  return std::nullopt;
}

std::optional<std::vector<FemResults::ModeShape>>
SolveModal(const FemMesh&, const std::vector<Material>&,
           const std::vector<int>&, int, std::string* error) {
  if (error)
    *error = "built without FEM solver support (Eigen not found)";
  return std::nullopt;
}
std::optional<std::vector<FemResults::ModeShape>>
SolveModal(const FemMesh&, const std::vector<Material>&, const Supports&, int,
           std::string* error, bool, double*, uint64_t, bool) {
  if (error)
    *error = "built without FEM solver support (Eigen not found)";
  return std::nullopt;
}

std::optional<std::vector<FemResults::ModeShape>>
SolveModal(const FemMesh& mesh, const Material& material,
           const std::vector<int>& fixedNodes, int numModes,
           std::string* error) {
  return SolveModal(mesh, std::vector<Material>{material}, fixedNodes, numModes,
                    error);
}

std::optional<std::vector<FemResults::ModeShape>>
SolveBuckling(const FemMesh&, const std::vector<Material>&, const Supports&,
              const std::vector<glm::dvec3>&, int, std::string* error) {
  if (error)
    *error = "built without buckling support (Eigen not found)";
  return std::nullopt;
}

std::optional<std::vector<FemResults>>
SolveBoltedCases(const FemMesh&, const std::vector<Material>&, const Supports&,
                 const std::vector<std::vector<FaceLoad>>&,
                 const std::vector<BoltSpring>&, std::string* error,
                 const glm::dvec3&, const SolveOptions&, SolveReport*) {
  if (error)
    *error = "built without the FEM solver (Eigen)";
  return std::nullopt;
}

#endif // HAVE_FEM_SOLVER

uint64_t ModalSolveBytes(uint64_t factorNonZeros, uint64_t stiffnessNonZeros,
                         size_t dofs, int basisVectors) {
  // Measured on the FS car's rear wing at 694590 DOF (factor 187.6 M
  // non-zeros, K 24.7 M): 2.79 GB over the meshed study's resident set,
  // which the sum below counts as 2.73 GB (the allocator's own, and
  // Spectra's small matrices, are not in it): a tenth more bounds it.
  const uint64_t n = dofs;
  const uint64_t counted =
      12 * factorNonZeros + 24 * n +                   // L; columns, D
      12 * stiffnessNonZeros + 4 * n +                 // K permuted
      8 * n * static_cast<uint64_t>(basisVectors + 4); // basis, modes
  return counted + counted / 10;
}

std::optional<FaceMotion>
FitFaceMotion(const FemMesh& mesh, const std::vector<glm::dvec3>& displacement,
              int faceIndex) {
  return FitFaceMotion(mesh, displacement, std::vector<int>{faceIndex});
}

std::optional<FaceMotion>
FitFaceMotion(const FemMesh& mesh, const std::vector<glm::dvec3>& displacement,
              const std::vector<int>& faceIndices) {
  if (displacement.size() != mesh.nodes.size())
    return std::nullopt;
  const auto on = [&](int f) {
    return std::find(faceIndices.begin(), faceIndices.end(), f) !=
           faceIndices.end();
  };
  // Each node stands for a sixth of every triangle it is a node of, so a
  // finely meshed corner of the face does not outvote the rest of it.
  std::vector<double> weight(mesh.nodes.size(), 0.0);
  double area = 0.0;
  for (const FemMesh::BoundaryTri& t : mesh.boundary) {
    if (!on(t.faceIndex))
      continue;
    const glm::dvec3& a = mesh.nodes[t.nodes[0]];
    const double triArea =
        0.5 * glm::length(glm::cross(mesh.nodes[t.nodes[1]] - a,
                                     mesh.nodes[t.nodes[2]] - a));
    area += triArea;
    for (int n : t.nodes)
      weight[n] += triArea / 6.0;
  }
  if (area <= 0.0)
    return std::nullopt;

  FaceMotion out;
  out.area = area;
  double total = 0.0;
  for (std::size_t i = 0; i < weight.size(); ++i) {
    if (weight[i] <= 0.0)
      continue;
    ++out.nodes;
    total += weight[i];
    out.centroid += weight[i] * mesh.nodes[i];
    out.translation += weight[i] * displacement[i];
  }
  out.centroid /= total;
  out.translation /= total;

  // Least squares on u - t = theta x r over the nodes: with the centroid as
  // the origin the translation decouples, and theta solves the face's own
  // "inertia" system  sum w (|r|^2 I - r r^T) theta = sum w r x (u - t).
  glm::dmat3 a(0.0);
  glm::dvec3 b(0.0);
  for (std::size_t i = 0; i < weight.size(); ++i) {
    if (weight[i] <= 0.0)
      continue;
    const glm::dvec3 r = mesh.nodes[i] - out.centroid;
    a += weight[i] *
         (glm::dot(r, r) * glm::dmat3(1.0) - glm::outerProduct(r, r));
    b += weight[i] * glm::cross(r, displacement[i] - out.translation);
  }
  // Singular for nodes on one line (a rotation about it moves nothing).
  const double trace = a[0][0] + a[1][1] + a[2][2];
  if (trace > 0.0 &&
      std::abs(glm::determinant(a)) > 1e-12 * trace * trace * trace) {
    out.rotation = glm::inverse(a) * b;
    out.rotationDetermined = true;
  }
  double sq = 0.0;
  for (std::size_t i = 0; i < weight.size(); ++i) {
    if (weight[i] <= 0.0)
      continue;
    const glm::dvec3 e = displacement[i] - out.At(mesh.nodes[i]);
    sq += weight[i] * glm::dot(e, e);
  }
  out.rmsResidual = std::sqrt(sq / total);
  return out;
}

double MaxPrincipal(const Stress& s) {
  // The largest root of the characteristic cubic of a symmetric 3x3, in
  // closed form (Smith 1961): no iteration, and no Eigen, so a build
  // without the solver still reads a saved result.
  const double xx = s[0], yy = s[1], zz = s[2], xy = s[3], yz = s[4], zx = s[5];
  const double off = xy * xy + yz * yz + zx * zx;
  const double q = (xx + yy + zz) / 3.0;
  const double a = xx - q, b = yy - q, c = zz - q;
  const double p2 = a * a + b * b + c * c + 2.0 * off;
  if (p2 <= 1e-30 * (q * q + 1e-300))
    return q; // hydrostatic: every direction is principal
  const double p = std::sqrt(p2 / 6.0);
  // det((sigma - q I) / p) / 2, clamped against rounding.
  const double det =
      a * (b * c - yz * yz) - xy * (xy * c - yz * zx) + zx * (xy * yz - b * zx);
  const double r = std::clamp(det / (2.0 * p * p * p), -1.0, 1.0);
  return q + 2.0 * p * std::cos(std::acos(r) / 3.0);
}

double NormalStress(const Stress& s, const glm::dvec3& n) {
  const double len2 = glm::dot(n, n);
  if (len2 <= 0.0)
    return 0.0;
  const double x = n.x, y = n.y, z = n.z;
  return (s[0] * x * x + s[1] * y * y + s[2] * z * z +
          2.0 * (s[3] * x * y + s[4] * y * z + s[5] * z * x)) /
         len2;
}

std::vector<double> MaxPrincipalField(const FemResults& r) {
  std::vector<double> out;
  out.reserve(r.stress.size());
  for (const Stress& s : r.stress)
    out.push_back(MaxPrincipal(s));
  return out;
}

std::vector<double> AcrossLayersField(const FemResults& r,
                                      const glm::dvec3& n) {
  std::vector<double> out;
  out.reserve(r.stress.size());
  for (const Stress& s : r.stress)
    out.push_back(NormalStress(s, n));
  return out;
}

namespace {
// One direct strain from the direct stress along the same direction.
double StrainAlong(double sigma, const Stress& s, const Material& m) {
  if (m.youngMPa <= 0.0)
    return 0.0;
  return ((1.0 + m.poisson) * sigma - m.poisson * (s[0] + s[1] + s[2])) /
         m.youngMPa;
}
} // namespace

double MaxPrincipalStrain(const Stress& s, const Material& m) {
  // 1 + nu > 0, so the largest principal stress maps to the largest
  // principal strain.
  return StrainAlong(MaxPrincipal(s), s, m);
}

double NormalStrain(const Stress& s, const glm::dvec3& n, const Material& m) {
  if (glm::dot(n, n) <= 0.0)
    return 0.0;
  return StrainAlong(NormalStress(s, n), s, m);
}

std::vector<double> MaxPrincipalStrainField(const FemResults& r,
                                            const Material& m) {
  std::vector<double> out;
  out.reserve(r.stress.size());
  for (const Stress& s : r.stress)
    out.push_back(MaxPrincipalStrain(s, m));
  return out;
}

std::vector<double> AcrossLayersStrainField(const FemResults& r,
                                            const glm::dvec3& n,
                                            const Material& m) {
  std::vector<double> out;
  out.reserve(r.stress.size());
  for (const Stress& s : r.stress)
    out.push_back(NormalStrain(s, n, m));
  return out;
}

FieldPeak PeakOf(const FemMesh& mesh, const std::vector<double>& field) {
  FieldPeak out;
  if (field.empty() || field.size() != mesh.nodes.size())
    return out;
  for (size_t i = 0; i < field.size(); ++i)
    if (out.node < 0 || field[i] > out.value) {
      out.value = field[i];
      out.node = static_cast<int>(i);
      out.at = mesh.nodes[i];
    }
  return out;
}

std::optional<FaceStress> FaceStressOf(const FemMesh& mesh,
                                       const std::vector<double>& vonMises,
                                       int faceIndex) {
  return FaceStressOf(mesh, vonMises, std::vector<int>{faceIndex});
}

std::optional<FaceStress> FaceStressOf(const FemMesh& mesh,
                                       const std::vector<double>& vonMises,
                                       const std::vector<int>& faceIndices) {
  if (vonMises.size() != mesh.nodes.size())
    return std::nullopt;
  const auto on = [&](int f) {
    return std::find(faceIndices.begin(), faceIndices.end(), f) !=
           faceIndices.end();
  };
  FaceStress out;
  double weighted = 0.0;
  std::vector<char> seen(mesh.nodes.size(), 0);
  bool any = false;
  for (const FemMesh::BoundaryTri& t : mesh.boundary) {
    if (!on(t.faceIndex))
      continue;
    any = true;
    const glm::dvec3& a = mesh.nodes[t.nodes[0]];
    const double triArea =
        0.5 * glm::length(glm::cross(mesh.nodes[t.nodes[1]] - a,
                                     mesh.nodes[t.nodes[2]] - a));
    // The integral of the quadratic (tri6) interpolant over a flat
    // triangle: the corner shape functions integrate to zero and each
    // mid-side one to a third of the area.
    weighted +=
        triArea *
        (vonMises[t.nodes[3]] + vonMises[t.nodes[4]] + vonMises[t.nodes[5]]) /
        3.0;
    out.area += triArea;
    for (int n : t.nodes) {
      if (!seen[n]) {
        seen[n] = 1;
        ++out.nodes;
      }
      if (out.nodes == 1 || vonMises[n] > out.maxMPa) { // first, or larger
        out.maxMPa = vonMises[n];
        out.maxAt = mesh.nodes[n];
      }
    }
  }
  if (!any || out.area <= 0.0)
    return std::nullopt;
  out.meanMPa = weighted / out.area;
  return out;
}

namespace {

// The eigenvectors of a symmetric 3x3 matrix (columns of `v`), by Jacobi
// rotations: enough for a facet cloud's principal axes.
void SymmetricEigen3(double a[3][3], double v[3][3]) {
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j)
      v[i][j] = i == j ? 1.0 : 0.0;
  for (int sweep = 0; sweep < 50; ++sweep) {
    const double off =
        std::abs(a[0][1]) + std::abs(a[0][2]) + std::abs(a[1][2]);
    if (off < 1e-30)
      return;
    for (int p = 0; p < 2; ++p)
      for (int q = p + 1; q < 3; ++q) {
        if (std::abs(a[p][q]) < 1e-300)
          continue;
        const double theta = (a[q][q] - a[p][p]) / (2.0 * a[p][q]);
        const double t = (theta >= 0 ? 1.0 : -1.0) /
                         (std::abs(theta) + std::sqrt(theta * theta + 1.0));
        const double c = 1.0 / std::sqrt(t * t + 1.0), s = t * c;
        for (int k = 0; k < 3; ++k) {
          const double akp = a[k][p], akq = a[k][q];
          a[k][p] = c * akp - s * akq;
          a[k][q] = s * akp + c * akq;
        }
        for (int k = 0; k < 3; ++k) {
          const double apk = a[p][k], aqk = a[q][k];
          a[p][k] = c * apk - s * aqk;
          a[q][k] = s * apk + c * aqk;
        }
        for (int k = 0; k < 3; ++k) {
          const double vkp = v[k][p], vkq = v[k][q];
          v[k][p] = c * vkp - s * vkq;
          v[k][q] = s * vkp + c * vkq;
        }
      }
  }
}

// A support's rim as segments: each tri6 edge it shares with a boundary
// facet it does not hold, in two halves through the edge's midside node.
std::vector<std::pair<glm::dvec3, glm::dvec3>>
SupportRim(const FemMesh& mesh, const std::vector<int>& tris) {
  std::vector<char> on(mesh.boundary.size(), 0);
  for (int t : tris)
    if (t >= 0 && static_cast<size_t>(t) < on.size())
      on[t] = 1;
  // A facet edge by its corner pair: whether a held and a free facet use it.
  std::map<std::pair<int, int>, std::pair<int, int>> uses; // -> held, mid
  std::map<std::pair<int, int>, bool> free;
  static const int kEdge[3][3] = {{0, 1, 3}, {1, 2, 4}, {2, 0, 5}};
  for (size_t t = 0; t < mesh.boundary.size(); ++t) {
    const auto& n = mesh.boundary[t].nodes;
    for (const auto& e : kEdge) {
      const std::pair<int, int> key{std::min(n[e[0]], n[e[1]]),
                                    std::max(n[e[0]], n[e[1]])};
      if (on[t]) {
        auto& u = uses[key];
        u.first += 1;
        u.second = n[e[2]];
      } else {
        free[key] = true;
      }
    }
  }
  std::vector<std::pair<glm::dvec3, glm::dvec3>> out;
  for (const auto& [key, u] : uses)
    if (free.count(key)) {
      const glm::dvec3 mid = mesh.nodes[u.second];
      out.emplace_back(mesh.nodes[key.first], mid);
      out.emplace_back(mid, mesh.nodes[key.second]);
    }
  return out;
}

double SegmentDistance(const glm::dvec3& p, const glm::dvec3& a,
                       const glm::dvec3& b) {
  const glm::dvec3 ab = b - a;
  const double len2 = glm::dot(ab, ab);
  const double t =
      len2 > 0.0 ? std::clamp(glm::dot(p - a, ab) / len2, 0.0, 1.0) : 0.0;
  return glm::length(p - (a + t * ab));
}

} // namespace

double SupportAwayMm(const FemMesh& mesh, const std::vector<int>& tris,
                     LoadType type, const glm::dvec3& axisOrigin,
                     const glm::dvec3& axisDirection) {
  std::vector<glm::dvec3> pts;
  for (int t : tris)
    if (t >= 0 && static_cast<size_t>(t) < mesh.boundary.size())
      for (int k = 0; k < 3; ++k)
        pts.push_back(mesh.nodes[mesh.boundary[t].nodes[k]]);
  if (pts.empty())
    return 0.0;
  if (type == LoadType::Pin) {
    // A quarter of the bore's radius: the facets' mean distance from the
    // axis.
    const double len = glm::length(axisDirection);
    if (len <= 0.0)
      return 0.0;
    const glm::dvec3 d = axisDirection / len;
    double r = 0.0;
    for (const glm::dvec3& p : pts) {
      const glm::dvec3 v = p - axisOrigin;
      r += glm::length(v - glm::dot(v, d) * d);
    }
    return 0.25 * r / static_cast<double>(pts.size());
  }
  // A fixed face: a quarter of its facets' extent along their principal
  // axes, the largest of the three. A clamp's singular zone is the size of
  // the section it holds, not of its thinnest side, and the bending stress
  // a clamped member carries changes along it over that length too.
  glm::dvec3 c(0.0);
  for (const glm::dvec3& p : pts)
    c += p;
  c /= static_cast<double>(pts.size());
  double cov[3][3] = {};
  for (const glm::dvec3& p : pts) {
    const glm::dvec3 q = p - c;
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j)
        cov[i][j] += q[i] * q[j];
  }
  double axes[3][3];
  SymmetricEigen3(cov, axes);
  double largest = 0.0;
  for (int k = 0; k < 3; ++k) {
    const glm::dvec3 a(axes[0][k], axes[1][k], axes[2][k]);
    double lo = 1e300, hi = -1e300;
    for (const glm::dvec3& p : pts) {
      const double s = glm::dot(p, a);
      lo = std::min(lo, s);
      hi = std::max(hi, s);
    }
    largest = std::max(largest, hi - lo);
  }
  return 0.25 * largest;
}

std::vector<int> SupportEdgeZones(const FemMesh& mesh,
                                  const std::vector<SupportFacets>& supports) {
  const size_t nNodes = mesh.nodes.size();
  std::vector<int> zone(nNodes, -1);
  if (supports.empty())
    return {};
  bool anyRim = false;
  for (size_t si = 0; si < supports.size(); ++si) {
    if (supports[si].symmetry)
      continue; // a cut, not a support's edge
    const auto rim = SupportRim(mesh, supports[si].tris);
    if (rim.empty())
      continue;
    anyRim = true;
    // At least one element: every node of a tet that has a rim node.
    std::vector<char> edge(nNodes, 0);
    {
      std::vector<char> on(mesh.boundary.size(), 0);
      for (int t : supports[si].tris)
        if (t >= 0 && static_cast<size_t>(t) < on.size())
          on[t] = 1;
      std::vector<char> held(nNodes, 0);
      for (size_t t = 0; t < mesh.boundary.size(); ++t)
        if (on[t])
          for (int v : mesh.boundary[t].nodes)
            held[v] = 1;
      for (size_t t = 0; t < mesh.boundary.size(); ++t)
        if (!on[t])
          for (int v : mesh.boundary[t].nodes)
            if (held[v])
              edge[v] = 1;
    }
    for (const auto& tet : mesh.tets) {
      bool touches = false;
      for (int v : tet)
        touches = touches || edge[v];
      if (touches)
        for (int v : tet)
          if (zone[v] < 0)
            zone[v] = static_cast<int>(si);
    }
    // Within the support's reach of its rim, in millimetres: a grid of
    // cells that size holds the rim's segments, so a node looks in its own
    // cell and the 26 round it.
    const double reach = supports[si].awayMm;
    if (reach <= 0.0)
      continue;
    const double cell = reach;
    const auto key = [&](const glm::dvec3& p) {
      return std::array<long long, 3>{
          static_cast<long long>(std::floor(p.x / cell)),
          static_cast<long long>(std::floor(p.y / cell)),
          static_cast<long long>(std::floor(p.z / cell))};
    };
    std::map<std::array<long long, 3>, std::vector<int>> grid;
    for (size_t s = 0; s < rim.size(); ++s) {
      const auto a = key(glm::min(rim[s].first, rim[s].second));
      const auto b = key(glm::max(rim[s].first, rim[s].second));
      for (long long x = a[0]; x <= b[0]; ++x)
        for (long long y = a[1]; y <= b[1]; ++y)
          for (long long z = a[2]; z <= b[2]; ++z)
            grid[{x, y, z}].push_back(static_cast<int>(s));
    }
    for (size_t n = 0; n < nNodes; ++n) {
      if (zone[n] >= 0)
        continue;
      const auto k = key(mesh.nodes[n]);
      bool inReach = false;
      for (long long dx = -1; dx <= 1 && !inReach; ++dx)
        for (long long dy = -1; dy <= 1 && !inReach; ++dy)
          for (long long dz = -1; dz <= 1 && !inReach; ++dz) {
            const auto it = grid.find({k[0] + dx, k[1] + dy, k[2] + dz});
            if (it == grid.end())
              continue;
            for (int s : it->second)
              if (SegmentDistance(mesh.nodes[n], rim[s].first, rim[s].second) <=
                  reach) {
                inReach = true;
                break;
              }
          }
      if (inReach)
        zone[n] = static_cast<int>(si);
    }
  }
  if (!anyRim)
    return {};
  return zone;
}

FemResults::SupportEdgePeak
PeakAwayFromEdges(const FemMesh& mesh, const std::vector<double>& field,
                  int peakNode, const std::vector<int>& zones,
                  const std::vector<FemResults::SupportReaction>& supports) {
  FemResults::SupportEdgePeak out;
  const size_t n = mesh.nodes.size();
  if (zones.size() != n || field.size() != n || peakNode < 0 ||
      static_cast<size_t>(peakNode) >= n || zones[peakNode] < 0 ||
      static_cast<size_t>(zones[peakNode]) >= supports.size())
    return out;
  out.flagged = true;
  out.support = supports[zones[peakNode]].support;
  out.type = supports[zones[peakNode]].type;
  for (size_t i = 0; i < n; ++i)
    if (zones[i] < 0 && field[i] > out.awayMPa) {
      out.awayMPa = field[i];
      out.awayAt = mesh.nodes[i];
    }
  return out;
}

FemResults::SupportEdgePeak
FindSupportEdgePeak(const FemMesh& mesh, const FemResults& results,
                    const std::vector<SupportFacets>& supports) {
  std::vector<FemResults::SupportReaction> ids;
  for (const SupportFacets& sf : supports) {
    FemResults::SupportReaction r;
    r.support = sf.id;
    r.type = sf.type;
    ids.push_back(r);
  }
  return PeakAwayFromEdges(mesh, results.vonMises, results.maxVmNode,
                           SupportEdgeZones(mesh, supports), ids);
}

// Peak resident memory of a buckling run (mesh, base state, K, K_G, the
// Cholesky factor and the Lanczos basis), measured over the process's start
// (getrusage ru_maxrss) on the 10 x 10 x 200 steel column meshed by our
// pipeline at 5 to 1.35 mm, three factors: 5.7k DOF 45 MB, 16k 109 MB, 31k
// 186 MB, 66k 423 MB, 143k 1.17 GB, 205k 2.01 GB
// (test_fem_buckling.cpp's hidden "[buckling-calibrate]" case prints them).
// The factor fills in faster than the DOF count grows -- DOF^1.45 through the
// largest runs -- plus what is held before the matrix, and a tenth more,
// bounds every measured run from above (by 1.1x at 16k-205k, 1.35x at 5.7k).
uint64_t BucklingMemoryEstimate(size_t freeDofs) {
  constexpr double kBaseBytes = 60e6;
  constexpr double kCoefficient = 39.0; // bytes per DOF^1.45
  constexpr double kExponent = 1.45;
  constexpr double kMargin = 1.1;
  return static_cast<uint64_t>(
      kMargin *
      (kBaseBytes +
       kCoefficient * std::pow(static_cast<double>(freeDofs), kExponent)));
}

std::vector<FaceLoad> BoltClamp(const BoltSpring& bolt, double tensionN) {
  const double len = glm::length(bolt.axis);
  const glm::dvec3 a = len > 0.0 ? bolt.axis / len : glm::dvec3(0.0, 0.0, 1.0);
  const double sign = tensionN < 0.0 ? -1.0 : 1.0;
  FaceLoad head;
  head.type = LoadType::Force;
  head.tris = bolt.headTris;
  head.magnitude = std::abs(tensionN);
  head.direction = sign * a; // the head presses its part along the shank
  FaceLoad nut = head;
  nut.tris = bolt.nutTris;
  nut.direction = -sign * a; // the nut, or the thread, back towards it
  return {std::move(head), std::move(nut)};
}

std::vector<FemResults::InterfaceForce>
InterfaceForces(const FemMesh& mesh, const std::vector<Material>& byDomain,
                const std::vector<glm::dvec3>& displacement,
                const std::vector<uint64_t>& domainOccurrence) {
  std::vector<FemResults::InterfaceForce> out;
  const size_t nNodes = mesh.nodes.size();
  if (mesh.tetDomain.size() != mesh.tets.size() || byDomain.empty() ||
      displacement.size() != nNodes)
    return out;
  const size_t domains = domainOccurrence.size();
  // Which domains each node belongs to: a node of two or more lies on an
  // interface between them.
  std::vector<std::vector<int>> domainsOf(nNodes);
  for (size_t t = 0; t < mesh.tets.size(); ++t) {
    const int d = mesh.tetDomain[t];
    for (int n : mesh.tets[t]) {
      std::vector<int>& ds = domainsOf[n];
      if (std::find(ds.begin(), ds.end(), d) == ds.end())
        ds.push_back(d);
    }
  }
  // Each domain's own internal force at its interface nodes, f = K_e u_e
  // summed over its elements: the force the other side puts on it there.
  std::map<std::pair<int, int>, Vector3d> own; // (node, domain)
  std::vector<Eigen::Matrix<double, 6, 6>> Ds;
  for (const Material& m : byDomain)
    Ds.push_back(Elasticity(m.youngMPa, m.poisson));
  for (size_t t = 0; t < mesh.tets.size(); ++t) {
    const auto& tet = mesh.tets[t];
    bool touches = false;
    for (int n : tet)
      touches = touches || domainsOf[n].size() > 1;
    if (!touches)
      continue;
    const int d = mesh.tetDomain[t];
    const Eigen::Matrix<double, 6, 6>& D =
        Ds[std::min(static_cast<size_t>(d), Ds.size() - 1)];
    Vector3d X[10];
    Eigen::Matrix<double, 30, 1> ue;
    for (int i = 0; i < 10; ++i) {
      const glm::dvec3& p = mesh.nodes[tet[i]];
      X[i] = Vector3d(p.x, p.y, p.z);
      const glm::dvec3& u = displacement[tet[i]];
      ue.segment<3>(3 * i) = Vector3d(u.x, u.y, u.z);
    }
    Eigen::Matrix<double, 30, 1> fe = Eigen::Matrix<double, 30, 1>::Zero();
    for (const auto& g : kTetGauss) {
      Eigen::Matrix<double, 6, 30> B;
      const double detJ = StrainDisp(X, g[0], g[1], g[2], B);
      fe += (kTetW * std::abs(detJ)) * (B.transpose() * (D * (B * ue)));
    }
    for (int i = 0; i < 10; ++i)
      if (domainsOf[tet[i]].size() > 1) {
        auto [it, fresh] = own.try_emplace({tet[i], d}, Vector3d::Zero());
        it->second += fe.segment<3>(3 * i);
      }
  }
  // Per pair (A, B), A < B by domain: the force on B from A at the nodes
  // the two share. A node shared by three domains is shared by each pair.
  std::map<std::pair<int, int>, FemResults::InterfaceForce> pairs;
  for (const auto& [key, f] : own) {
    const auto [n, b] = key;
    for (int a : domainsOf[n]) {
      if (a == b)
        continue;
      const bool bIsSecond = a < b;
      const std::pair<int, int> pk =
          bIsSecond ? std::pair{a, b} : std::pair{b, a};
      FemResults::InterfaceForce& r = pairs[pk];
      // The force on the pair's second member from its first: B's own
      // internal force, or minus A's (the first's) at the same node.
      const Vector3d fb = bIsSecond ? f : Vector3d(-f);
      const glm::dvec3 F(fb(0), fb(1), fb(2));
      const glm::dvec3& x = mesh.nodes[n];
      // Summed from both sides: each node's force counted twice, halved
      // below. The two agree to the solve's residual.
      r.forceN += F;
      r.momentNmm += glm::cross(x, F);
      if (bIsSecond)
        r.nodes++;
    }
  }
  // Per pair of occurrences, the lower id first: a member of several bodies
  // is several domains, all one side of its interfaces.
  std::map<std::pair<uint64_t, uint64_t>, FemResults::InterfaceForce> byOcc;
  for (auto& [pk, r] : pairs) {
    const auto occ = [&](int d) -> uint64_t {
      return d >= 0 && static_cast<size_t>(d) < domains ? domainOccurrence[d]
                                                        : 0;
    };
    uint64_t a = occ(pk.first), b = occ(pk.second);
    if (a == 0 || b == 0 || a == b)
      continue; // two domains of one member: not an interface between parts
    double sign = 0.5; // each node summed from both sides, above
    if (b < a) {
      std::swap(a, b);
      sign = -0.5;
    }
    FemResults::InterfaceForce& m = byOcc[{a, b}];
    m.occurrenceA = a;
    m.occurrenceB = b;
    m.forceN += sign * r.forceN;
    m.momentNmm += sign * r.momentNmm;
    m.nodes += r.nodes;
  }
  for (auto& [k, r] : byOcc)
    out.push_back(r);
  return out;
}

} // namespace fem
