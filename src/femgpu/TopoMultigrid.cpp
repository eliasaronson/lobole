// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "femgpu/TopoMultigrid.h"

#include "core/Parallel.h"
#include "femgpu/TopoCgSolver.h" // MgGpuData

#include <Eigen/SparseCholesky>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <numeric>

namespace gpu {

namespace {

// The element matrix the GPU SpMV actually applies (fem_spmv.comp): the fp32
// Ke taken relative to the element's first node, S^T Ke' S with Ke' = Ke
// without node 0's rows and columns and S = I - (node 0's translation). In
// exact arithmetic it IS Ke; from fp32 entries it keeps the translation null
// space exact, which the plain rounded Ke does not — and the coarse space is
// made of exactly those rigid motions.
Eigen::Matrix<double, 30, 30> RelativeKe(const float* ke) {
  Eigen::Matrix<double, 30, 30> K = Eigen::Matrix<double, 30, 30>::Zero();
  for (int a = 3; a < 30; ++a)
    for (int b = 3; b < 30; ++b)
      K(a, b) = static_cast<double>(ke[a * 30 + b]);
  Eigen::Matrix<double, 30, 30> S = Eigen::Matrix<double, 30, 30>::Identity();
  for (int a = 0; a < 30; ++a)
    S(a, a % 3) -= 1.0;
  return S.transpose() * K * S;
}

// Assemble the fp64 sparse reduced stiffness from the packed fp32 element
// data (the same numbers the GPU consumes — oracle discipline from GPU0/1).
Eigen::SparseMatrix<double> AssembleA(const SpmvSystem& sys,
                                      const std::vector<float>& scales) {
  std::vector<Eigen::Triplet<double>> trip;
  trip.reserve(static_cast<size_t>(sys.nElems) * 400);
  for (int e = 0; e < sys.nElems; ++e) {
    const int32_t* dof = &sys.dof[static_cast<size_t>(e) * 30];
    float scratch[900];
    const Eigen::Matrix<double, 30, 30> Ke =
        RelativeKe(sys.KeOf(static_cast<size_t>(e), scratch));
    const double s = scales[e];
    for (int a = 0; a < 30; ++a) {
      if (dof[a] < 0)
        continue;
      for (int b = 0; b < 30; ++b)
        if (dof[b] >= 0)
          trip.emplace_back(dof[a], dof[b], s * Ke(a, b));
    }
  }
  Eigen::SparseMatrix<double> A(sys.nFree, sys.nFree);
  A.setFromTriplets(trip.begin(), trip.end());
  return A;
}

// lambda_max(D^-1 A) by power iteration (fp64) — aims the Chebyshev smoother.
double PowerLambdaMax(const Eigen::SparseMatrix<double>& A,
                      const Eigen::VectorXd& diag) {
  // A pseudo-random start, as on the GPU (TopoCgSolver::EstimateLambdaMax):
  // ones is nearly orthogonal to the top eigenvector.
  Eigen::VectorXd v(A.rows());
  uint32_t state = 0x2545f491u;
  for (Eigen::Index i = 0; i < v.size(); ++i) {
    state = state * 1664525u + 1013904223u;
    v[i] = static_cast<double>(state >> 8) / double(1u << 23) - 1.0;
  }
  double lambda = 1.0;
  for (int it = 0; it < 20; ++it) {
    Eigen::VectorXd w = diag.cwiseInverse().cwiseProduct(A * v);
    const double vw = v.dot(w), vv = v.squaredNorm();
    if (vv <= 0.0)
      break;
    lambda = vw / vv;
    const double n = w.norm();
    if (n <= 0.0)
      break;
    v = w / n;
  }
  return 1.1 * lambda; // Chebyshev must bound the spectrum from above
}

// Chebyshev correction z += q(D^-1 A)(r - A z) over [lmax/ratio, lmax]
// (Saad Alg. 12.1) — the smoother. Polynomial in D^-1 A composed with D^-1,
// self-adjoint, so the equal pre/post V-cycle stays a valid symmetric CG
// preconditioner.
void ChebSmooth(const Eigen::SparseMatrix<double>& A,
                const Eigen::VectorXd& invDiag, double lmax, int degree,
                const Eigen::VectorXd& r, Eigen::VectorXd& z) {
  constexpr double kSmoothRatio = 15.0; // smooth the top of the spectrum
  const double lmin = lmax / kSmoothRatio;
  const double theta = 0.5 * (lmax + lmin), delta = 0.5 * (lmax - lmin);
  const double sigma1 = theta / delta;

  Eigen::VectorXd rc = invDiag.cwiseProduct(r - A * z); // b - A' z in D^-1 A
  Eigen::VectorXd d = rc / theta;
  z += d;
  double rhoPrev = 1.0 / sigma1;
  for (int k = 1; k < degree; ++k) {
    const double rho = 1.0 / (2.0 * sigma1 - rhoPrev);
    rc -= invDiag.cwiseProduct(A * d);
    d = (rho * rhoPrev) * d + (2.0 * rho / delta) * rc;
    z += d;
    rhoPrev = rho;
  }
}

} // namespace

bool BuildMgSetup(const std::vector<double>& nodes, const SpmvSystem& sys,
                  const std::vector<int>& dofMap, MgSetup& out,
                  std::string* error) {
  auto fail = [&](const std::string& m) {
    if (error)
      *error = m;
    return false;
  };
  const int nNodes = static_cast<int>(nodes.size() / 3);
  if (nNodes <= 0 || sys.nElems <= 0)
    return fail("empty multigrid input");
  if (static_cast<int>(dofMap.size()) != 3 * nNodes)
    return fail("dofMap size mismatch");

  // ---- Node adjacency (clique per tet, corner+midside) --------------------
  // Derive each element's 10 nodes back from its DOF slots: slot 3i is node
  // i's x-DOF; fixed slots (-1) don't identify the node, so recover node ids
  // from the dof map by inverting where possible and fall back to scanning
  // the element's free slots. Simpler and fully robust: the caller packed
  // dof[30] from tet nodes in order, so reconstruct via dofMap inversion.
  std::vector<int> nodeOfFreeDof(sys.nFree, -1);
  for (int n = 0; n < nNodes; ++n)
    for (int k = 0; k < 3; ++k)
      if (dofMap[3 * n + k] >= 0)
        nodeOfFreeDof[dofMap[3 * n + k]] = n;

  // Each element's nodes that have a free DOF, sorted, flat: ten slots an
  // element and a count (a vector each was ~90 bytes an element).
  std::vector<int> elemNode(static_cast<size_t>(sys.nElems) * 10);
  std::vector<uint8_t> elemCount(sys.nElems, 0);
  for (int e = 0; e < sys.nElems; ++e) {
    int* en = &elemNode[static_cast<size_t>(e) * 10];
    int c = 0;
    for (int slot = 0; slot < 30; ++slot) {
      const int32_t g = sys.dof[static_cast<size_t>(e) * 30 + slot];
      if (g >= 0) {
        const int n = nodeOfFreeDof[g];
        if (c == 0 || en[c - 1] != n)
          en[c++] = n;
      }
    }
    std::sort(en, en + c);
    c = static_cast<int>(std::unique(en, en + c) - en);
    elemCount[e] = static_cast<uint8_t>(c);
  }
  const auto nodesOf = [&](int e) {
    const int* en = &elemNode[static_cast<size_t>(e) * 10];
    return std::pair<const int*, const int*>(en, en + elemCount[e]);
  };
  // Node adjacency (every other node of an element it is in), compressed:
  // the elements of each node, then each node's neighbours sorted and
  // unique, two passes (count, fill) over them.
  std::vector<int64_t> incStart(static_cast<size_t>(nNodes) + 1, 0);
  for (int e = 0; e < sys.nElems; ++e)
    for (auto [p, q] = nodesOf(e); p != q; ++p)
      ++incStart[static_cast<size_t>(*p) + 1];
  for (int n = 0; n < nNodes; ++n)
    incStart[n + 1] += incStart[n];
  std::vector<int> incElem(static_cast<size_t>(incStart[nNodes]));
  {
    std::vector<int64_t> at(incStart.begin(), incStart.end() - 1);
    for (int e = 0; e < sys.nElems; ++e)
      for (auto [p, q] = nodesOf(e); p != q; ++p)
        incElem[static_cast<size_t>(at[*p]++)] = e;
  }
  std::vector<int64_t> adjStart(static_cast<size_t>(nNodes) + 1, 0);
  std::vector<int> adjList;
  const auto neighbours = [&](int n, std::vector<int>& nb) {
    nb.clear();
    for (int64_t k = incStart[n]; k < incStart[n + 1]; ++k)
      for (auto [p, q] = nodesOf(incElem[k]); p != q; ++p)
        if (*p != n)
          nb.push_back(*p);
    std::sort(nb.begin(), nb.end());
    nb.erase(std::unique(nb.begin(), nb.end()), nb.end());
  };
  constexpr int kNodeBlock = 1024;
  const size_t nodeBlocks =
      (static_cast<size_t>(nNodes) + kNodeBlock - 1) / kNodeBlock;
  for (int fill = 0; fill < 2; ++fill) {
    if (fill) {
      for (int n = 0; n < nNodes; ++n)
        adjStart[n + 1] += adjStart[n];
      adjList.resize(static_cast<size_t>(adjStart[nNodes]));
    }
    parallel::For(nodeBlocks, [&](size_t b) {
      std::vector<int> nb;
      const int lo = static_cast<int>(b) * kNodeBlock;
      const int hi = std::min(nNodes, lo + kNodeBlock);
      for (int n = lo; n < hi; ++n) {
        neighbours(n, nb);
        if (fill)
          std::copy(nb.begin(), nb.end(), adjList.begin() + adjStart[n]);
        else
          adjStart[static_cast<size_t>(n) + 1] =
              static_cast<int64_t>(nb.size());
      }
    });
  }
  std::vector<int>().swap(incElem);
  std::vector<int64_t>().swap(incStart);
  struct Span {
    const int* b;
    const int* e;
    const int* begin() const { return b; }
    const int* end() const { return e; }
  };
  const auto adj = [&](int n) {
    return Span{adjList.data() + adjStart[n], adjList.data() + adjStart[n + 1]};
  };

  // ---- Two-phase aggregation (standard smoothed-aggregation shape) --------
  // Phase 1: a seed only where the whole clique neighborhood is unclaimed —
  // an independent set of full-size aggregates. Phase 2: every leftover node
  // joins the aggregate most represented among its neighbors (no fragments).
  // Greedy single-pass seeding fragments badly (later seeds find their
  // neighborhoods claimed and become 1-2 node aggregates), which left the
  // coarse space nearly half the fine one.
  out.aggOfNode.assign(nNodes, -1);
  int nAgg = 0;
  for (int seed = 0; seed < nNodes; ++seed) {
    if (out.aggOfNode[seed] >= 0)
      continue;
    bool clean = true;
    for (int nb : adj(seed))
      if (out.aggOfNode[nb] >= 0) {
        clean = false;
        break;
      }
    if (!clean)
      continue;
    const int a = nAgg++;
    out.aggOfNode[seed] = a;
    for (int nb : adj(seed))
      out.aggOfNode[nb] = a;
  }
  for (int n = 0; n < nNodes; ++n) {
    if (out.aggOfNode[n] >= 0)
      continue;
    // Most-connected neighboring aggregate.
    int best = -1, bestCount = 0;
    for (int nb : adj(n)) {
      const int a = out.aggOfNode[nb];
      if (a < 0)
        continue;
      int count = 0;
      for (int nb2 : adj(n))
        if (out.aggOfNode[nb2] == a)
          ++count;
      if (count > bestCount) {
        bestCount = count;
        best = a;
      }
    }
    if (best >= 0)
      out.aggOfNode[n] = best;
    else
      out.aggOfNode[n] = nAgg++; // truly isolated
  }
  out.nAgg = nAgg;
  out.nCoarse = 6 * nAgg;
  out.nFree = sys.nFree;

  // ---- Rigid-body prolongation over the reduced system --------------------
  std::vector<Eigen::Vector3d> centroid(nAgg, Eigen::Vector3d::Zero());
  std::vector<int> aggCount(nAgg, 0);
  for (int n = 0; n < nNodes; ++n) {
    const int a = out.aggOfNode[n];
    centroid[a] +=
        Eigen::Vector3d(nodes[3 * n], nodes[3 * n + 1], nodes[3 * n + 2]);
    aggCount[a]++;
  }
  for (int a = 0; a < nAgg; ++a)
    if (aggCount[a] > 0)
      centroid[a] /= aggCount[a];
  out.aggCentroid.resize(3 * nAgg);
  for (int a = 0; a < nAgg; ++a) {
    out.aggCentroid[3 * a + 0] = centroid[a].x();
    out.aggCentroid[3 * a + 1] = centroid[a].y();
    out.aggCentroid[3 * a + 2] = centroid[a].z();
  }

  std::vector<Eigen::Triplet<double>> pt;
  pt.reserve(static_cast<size_t>(sys.nFree) * 4);
  for (int n = 0; n < nNodes; ++n) {
    const int a = out.aggOfNode[n];
    const Eigen::Vector3d d =
        Eigen::Vector3d(nodes[3 * n], nodes[3 * n + 1], nodes[3 * n + 2]) -
        centroid[a];
    const int gx = dofMap[3 * n + 0], gy = dofMap[3 * n + 1],
              gz = dofMap[3 * n + 2];
    const int c = 6 * a;
    // u = t + omega x d
    if (gx >= 0) {
      pt.emplace_back(gx, c + 0, 1.0);
      pt.emplace_back(gx, c + 4, d.z());
      pt.emplace_back(gx, c + 5, -d.y());
    }
    if (gy >= 0) {
      pt.emplace_back(gy, c + 1, 1.0);
      pt.emplace_back(gy, c + 3, -d.z());
      pt.emplace_back(gy, c + 5, d.x());
    }
    if (gz >= 0) {
      pt.emplace_back(gz, c + 2, 1.0);
      pt.emplace_back(gz, c + 3, d.y());
      pt.emplace_back(gz, c + 4, -d.x());
    }
  }
  out.P.resize(sys.nFree, out.nCoarse);
  out.P.setFromTriplets(pt.begin(), pt.end());

  // ---- Per-element Galerkin blocks P^T Ke0 P ------------------------------
  // An element touches only the aggregates of its own nodes, so each block
  // is a small dense matrix scattered into (aggregate DOF) x (aggregate DOF)
  // coordinates. Only its LOWER triangle is kept -- all the coarse LDLT
  // reads -- and each entry as (slot in A_c's pattern, value): reassembly
  // per SIMP iteration is then one weighted pass into A_c's values, with no
  // triplets (docs/topopt/README.md#the-gpu-solver). Computed in parallel,
  // an element's entries at a bound of nc (nc + 1) / 2 and its zeros then
  // dropped in element order, as the triplets dropped them.
  const auto coarseOf = [&](int e, std::vector<int>& coarse) {
    coarse.clear();
    for (auto [p, q] = nodesOf(e); p != q; ++p)
      for (int k = 0; k < 6; ++k) {
        const int cd = 6 * out.aggOfNode[*p] + k;
        if (std::find(coarse.begin(), coarse.end(), cd) == coarse.end())
          coarse.push_back(cd);
      }
    std::sort(coarse.begin(), coarse.end());
  };
  std::vector<int64_t> bound(static_cast<size_t>(sys.nElems) + 1, 0);
  {
    std::vector<int> coarse;
    for (int e = 0; e < sys.nElems; ++e) {
      coarseOf(e, coarse);
      const int64_t nc = static_cast<int64_t>(coarse.size());
      bound[e + 1] = bound[e] + nc * (nc + 1) / 2;
    }
  }
  constexpr uint64_t kNone = ~uint64_t(0); // a zero entry, dropped below
  std::vector<uint64_t> key(static_cast<size_t>(bound[sys.nElems]));
  out.blockVal.assign(key.size(), 0.0);
  constexpr int kElemBlock = 64;
  parallel::For((static_cast<size_t>(sys.nElems) + kElemBlock - 1) / kElemBlock,
                [&](size_t blk) {
                  std::vector<int> coarse;
                  float scratch[900];
                  const int lo = static_cast<int>(blk) * kElemBlock;
                  const int hi = std::min(sys.nElems, lo + kElemBlock);
                  for (int e = lo; e < hi; ++e) {
                    const int32_t* dof = &sys.dof[static_cast<size_t>(e) * 30];
                    coarseOf(e, coarse);
                    const int nc = static_cast<int>(coarse.size());
                    // Local P: rows = the element's 30 slots, cols = local
                    // coarse dofs.
                    Eigen::MatrixXd Pl = Eigen::MatrixXd::Zero(30, nc);
                    for (int slot = 0; slot < 30; ++slot) {
                      const int32_t g = dof[slot];
                      if (g < 0)
                        continue;
                      // Row g of P has <=6 entries, all within this element's
                      // coarse set.
                      for (int c = 0; c < nc; ++c)
                        Pl(slot, c) = out.P.coeff(g, coarse[c]);
                    }
                    Eigen::MatrixXd Ke =
                        RelativeKe(sys.KeOf(static_cast<size_t>(e), scratch));
                    // Zero the fixed slots (they are absent from the reduced
                    // system).
                    for (int slot = 0; slot < 30; ++slot)
                      if (dof[slot] < 0) {
                        Ke.row(slot).setZero();
                        Ke.col(slot).setZero();
                      }
                    const Eigen::MatrixXd B =
                        Pl.transpose() * Ke * Pl; // nc x nc
                    int64_t at = bound[e];
                    for (int r = 0; r < nc; ++r)
                      for (int c = 0; c <= r; ++c, ++at)
                        if (B(r, c) != 0.0) {
                          key[at] = (static_cast<uint64_t>(coarse[r]) << 32) |
                                    static_cast<uint32_t>(coarse[c]);
                          out.blockVal[at] = B(r, c);
                        } else
                          key[at] = kNone;
                  }
                });
  out.elemBlockOffset.assign(static_cast<size_t>(sys.nElems) + 1, 0);
  {
    int64_t w = 0;
    for (int e = 0; e < sys.nElems; ++e) {
      for (int64_t i = bound[e]; i < bound[e + 1]; ++i)
        if (key[i] != kNone) {
          key[w] = key[i];
          out.blockVal[w++] = out.blockVal[i];
        }
      out.elemBlockOffset[e + 1] = w;
    }
    key.resize(w);
    out.blockVal.resize(w);
    out.blockVal.shrink_to_fit();
    std::vector<int64_t>().swap(bound);
  }
  // A_c's pattern: every (row, col) a block names, column-major.
  {
    std::vector<uint64_t> cols(key.size());
    for (size_t i = 0; i < key.size(); ++i)
      cols[i] = (key[i] << 32) | (key[i] >> 32); // (col, row)
    std::sort(cols.begin(), cols.end());
    cols.erase(std::unique(cols.begin(), cols.end()), cols.end());
    Eigen::SparseMatrix<double>& A = out.AcPattern;
    A.resize(out.nCoarse, out.nCoarse);
    A.makeCompressed();
    A.resizeNonZeros(static_cast<Eigen::Index>(cols.size()));
    int* outer = A.outerIndexPtr();
    int* inner = A.innerIndexPtr();
    std::fill(outer, outer + out.nCoarse + 1, 0);
    for (size_t i = 0; i < cols.size(); ++i) {
      ++outer[(cols[i] >> 32) + 1];
      inner[i] = static_cast<int>(cols[i] & 0xffffffffu);
    }
    for (int c = 0; c < out.nCoarse; ++c)
      outer[c + 1] += outer[c];
    std::fill(A.valuePtr(), A.valuePtr() + cols.size(), 0.0);
    // Each entry's slot in it.
    out.blockSlot.resize(key.size());
    parallel::For((key.size() + 4095) / 4096, [&](size_t blk) {
      const size_t lo = blk * 4096, hi = std::min(key.size(), lo + 4096);
      for (size_t i = lo; i < hi; ++i) {
        const int row = static_cast<int>(key[i] >> 32);
        const int col = static_cast<int>(key[i] & 0xffffffffu);
        const int* p =
            std::lower_bound(inner + outer[col], inner + outer[col + 1], row);
        out.blockSlot[i] = static_cast<int32_t>(p - inner);
      }
    });
  }
  return true;
}

Eigen::SparseMatrix<double> AssembleCoarse(const MgSetup& mg,
                                           const std::vector<float>& scales) {
  Eigen::SparseMatrix<double> Ac = mg.AcPattern;
  double* v = Ac.valuePtr();
  std::fill(v, v + Ac.nonZeros(), 0.0);
  const int nElems = static_cast<int>(mg.elemBlockOffset.size()) - 1;
  for (int e = 0; e < nElems; ++e) {
    const double s = scales[e];
    for (int64_t i = mg.elemBlockOffset[e]; i < mg.elemBlockOffset[e + 1]; ++i)
      v[mg.blockSlot[i]] += s * mg.blockVal[i];
  }
  return Ac;
}

bool MgCoarseSolver::UpdateScales(const std::vector<float>& scales,
                                  std::string* error) {
  // The same scales factor to the same matrix: a static solve's refinement
  // factors before its first inner solve, which would otherwise again.
  if (m_ready && scales == m_factoredScales)
    return true;
  const int nElems = static_cast<int>(m_setup.elemBlockOffset.size()) - 1;
  if (static_cast<int>(scales.size()) != nElems) {
    if (error)
      *error = "coarse update: scale count mismatch";
    return false;
  }
  Eigen::SparseMatrix<double> Ac = AssembleCoarse(m_setup, scales);
  double tr = 0.0;
  for (int i = 0; i < m_setup.nCoarse; ++i)
    tr += Ac.coeff(i, i);
  const double eps = 1e-10 * (tr / std::max(1, m_setup.nCoarse));
  Eigen::SparseMatrix<double> I(m_setup.nCoarse, m_setup.nCoarse);
  I.setIdentity();
  Ac += eps * I;
  if (!m_analyzed) {
    m_ldlt.analyzePattern(Ac);
    m_analyzed = true;
  }
  m_ldlt.factorize(Ac);
  if (m_ldlt.info() != Eigen::Success) {
    if (error)
      *error = "coarse factorization failed";
    m_ready = false;
    return false;
  }
  m_ready = true;
  m_factoredScales = scales;
  return true;
}

bool MgCoarseSolver::Solve(const float* rc, float* ec,
                           std::string* error) const {
  if (!m_ready) {
    if (error)
      *error = "coarse solver not factorized (UpdateScales first)";
    return false;
  }
  Eigen::VectorXd r(m_setup.nCoarse);
  for (int i = 0; i < m_setup.nCoarse; ++i)
    r[i] = rc[i];
  const Eigen::VectorXd e = m_ldlt.solve(r);
  for (int i = 0; i < m_setup.nCoarse; ++i)
    ec[i] = static_cast<float>(e[i]);
  return true;
}

bool MgCoarseSolver::Correct64(const std::vector<double>& r,
                               std::vector<double>& c,
                               std::string* error) const {
  if (!m_ready) {
    if (error)
      *error = "coarse solver not factorized (UpdateScales first)";
    return false;
  }
  const Eigen::Map<const Eigen::VectorXd> rv(
      r.data(), static_cast<Eigen::Index>(r.size()));
  const Eigen::VectorXd rc = m_setup.P.transpose() * rv;
  const Eigen::VectorXd e = m_ldlt.solve(rc);
  const Eigen::VectorXd cv = m_setup.P * e;
  c.assign(cv.data(), cv.data() + cv.size());
  return true;
}

std::shared_ptr<MgGpuData> MakeMgGpuData(const std::vector<double>& nodes,
                                         const SpmvSystem& sys,
                                         const std::vector<int>& dofMap,
                                         std::string* error) {
  MgSetup setup;
  if (!BuildMgSetup(nodes, sys, dofMap, setup, error))
    return nullptr;
  const int nNodes = static_cast<int>(nodes.size() / 3);
  auto mg = std::make_shared<MgGpuData>();
  mg->nNodes = nNodes;
  mg->nCoarse = setup.nCoarse;
  mg->nodeAgg.assign(setup.aggOfNode.begin(), setup.aggOfNode.end());
  mg->nodeOffset.resize(static_cast<size_t>(nNodes) * 3);
  mg->nodeDof.resize(static_cast<size_t>(nNodes) * 3);
  for (int n = 0; n < nNodes; ++n) {
    const int a = setup.aggOfNode[n];
    for (int k = 0; k < 3; ++k) {
      mg->nodeOffset[3 * n + k] =
          a >= 0 ? static_cast<float>(nodes[3 * n + k] -
                                      setup.aggCentroid[3 * a + k])
                 : 0.0f;
      mg->nodeDof[3 * n + k] = dofMap[3 * n + k];
    }
  }
  auto coarse = std::make_shared<MgCoarseSolver>(std::move(setup));
  mg->updateScales = [coarse](const std::vector<float>& s, std::string* e) {
    return coarse->UpdateScales(s, e);
  };
  mg->coarseSolve = [coarse](const float* rc, float* ec, std::string* e) {
    return coarse->Solve(rc, ec, e);
  };
  mg->coarseCorrect64 = [coarse](const std::vector<double>& r,
                                 std::vector<double>& c, std::string* e) {
    return coarse->Correct64(r, c, e);
  };
  return mg;
}

bool MgReferencePcg(const SpmvSystem& sys, const std::vector<float>& scales,
                    const MgSetup& mg, const Eigen::VectorXd& f,
                    Eigen::VectorXd& x, double tol, int maxIter,
                    int smootherDegree, MgRefStats* stats, std::string* error) {
  auto fail = [&](const std::string& m) {
    if (error)
      *error = m;
    return false;
  };
  if (static_cast<int>(scales.size()) != sys.nElems)
    return fail("scale count mismatch");

  const Eigen::SparseMatrix<double> A = AssembleA(sys, scales);
  Eigen::VectorXd diag = A.diagonal();
  for (int i = 0; i < diag.size(); ++i)
    if (diag[i] <= 0.0)
      return fail("non-positive diagonal (singular system)");
  const Eigen::VectorXd invDiag = diag.cwiseInverse();
  const double lmax = PowerLambdaMax(A, diag);

  // Coarse operator from the precomputed blocks + Tikhonov regularization
  // (partially-fixed aggregates leave semidefinite rigid modes).
  Eigen::SparseMatrix<double> Ac = AssembleCoarse(mg, scales);
  double tr = 0.0;
  for (int i = 0; i < mg.nCoarse; ++i)
    tr += Ac.coeff(i, i);
  const double eps = 1e-10 * (tr / std::max(1, mg.nCoarse));
  Eigen::SparseMatrix<double> I(mg.nCoarse, mg.nCoarse);
  I.setIdentity();
  Ac += eps * I;
  Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> coarse(Ac);
  if (coarse.info() != Eigen::Success)
    return fail("coarse factorization failed");

  // V(1,1) preconditioner application.
  auto applyM = [&](const Eigen::VectorXd& r) {
    Eigen::VectorXd z = Eigen::VectorXd::Zero(r.size());
    ChebSmooth(A, invDiag, lmax, smootherDegree, r, z);        // pre
    const Eigen::VectorXd rc = mg.P.transpose() * (r - A * z); // restrict
    z += mg.P * coarse.solve(rc);                              // correct
    ChebSmooth(A, invDiag, lmax, smootherDegree, r, z);        // post
    return z;
  };

  // Standard PCG (fp64).
  if (x.size() != sys.nFree)
    x = Eigen::VectorXd::Zero(sys.nFree);
  const double bb = f.squaredNorm();
  if (bb <= 0.0) {
    x.setZero();
    if (stats)
      *stats = {0, 0.0, true};
    return true;
  }
  const double target = tol * tol * bb;
  Eigen::VectorXd r = f - A * x;
  Eigen::VectorXd z = applyM(r);
  Eigen::VectorXd p = z;
  double rz = r.dot(z);
  int it = 0;
  double rr = r.squaredNorm();
  while (rr > target && it < maxIter) {
    const Eigen::VectorXd Ap = A * p;
    const double alpha = rz / p.dot(Ap);
    x += alpha * p;
    r -= alpha * Ap;
    z = applyM(r);
    const double rzNew = r.dot(z);
    p = z + (rzNew / rz) * p;
    rz = rzNew;
    rr = r.squaredNorm();
    ++it;
  }
  if (stats) {
    stats->iterations = it;
    stats->relResidual = std::sqrt(rr / bb);
    stats->converged = rr <= target;
  }
  return true;
}

} // namespace gpu
