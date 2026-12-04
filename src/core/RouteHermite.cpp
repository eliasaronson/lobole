// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/RouteHermite.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <limits>

namespace route::hermite {

namespace {

// The n-point Gauss-Legendre rule on [0, 1], found once by Newton on the
// Legendre polynomial (the textbook gauleg). 32 points: 16 read a long,
// sharply bent member's energy low, and the search then took a loop
// ten times the chord for the taut run.
template <int N> struct Rule {
  std::array<double, N> x{}, w{};
  Rule() {
    const int n = N;
    for (int i = 0; i < (n + 1) / 2; i++) {
      double z = std::cos(M_PI * (i + 0.75) / (n + 0.5));
      double pp = 0.0;
      for (int it = 0; it < 100; it++) {
        double p1 = 1.0, p2 = 0.0;
        for (int j = 0; j < n; j++) {
          const double p3 = p2;
          p2 = p1;
          p1 = ((2.0 * j + 1.0) * z * p2 - j * p3) / (j + 1);
        }
        pp = n * (z * p1 - p2) / (z * z - 1.0);
        const double z1 = z;
        z = z1 - p1 / pp;
        if (std::abs(z - z1) < 1e-15)
          break;
      }
      const double wt = 2.0 / ((1.0 - z * z) * pp * pp);
      // [-1, 1] -> [0, 1]
      x[i] = 0.5 * (1.0 - z);
      x[n - 1 - i] = 0.5 * (1.0 + z);
      w[i] = w[n - 1 - i] = 0.5 * wt;
    }
  }
};

template <int N> const Rule<N>& GaussRule() {
  static const Rule<N> rule;
  return rule;
}

// Length and integral(kappa^2 ds) in one pass.
template <int N = 32> void LengthEnergy(const Span& s, double& L, double& E) {
  const Rule<N>& g = GaussRule<N>();
  L = 0.0;
  E = 0.0;
  for (int i = 0; i < N; i++) {
    const glm::dvec3 d1 = s.D1(g.x[i]), d2 = s.D2(g.x[i]);
    const double sp = glm::length(d1);
    L += g.w[i] * sp;
    const double c = glm::length(glm::cross(d1, d2));
    // kappa^2 ds = |d1 x d2|^2 / |d1|^5 dt; a cusp's speed floored so a
    // degenerate member reads as very bent, not as NaN.
    const double spf = std::max(sp, 1e-9);
    E += g.w[i] * c * c / (spf * spf * spf * spf * spf);
  }
}

// The minimum of f on [lo, hi]: the best of n + 1 samples, then golden
// section between its neighbours. Deterministic, and continuous in f while
// f's best basin does not change.
double Minimise(const std::function<double(double)>& f, double lo, double hi,
                int n, int iters) {
  int best = 0;
  double fb = std::numeric_limits<double>::infinity();
  for (int i = 0; i <= n; i++) {
    const double x = lo + (hi - lo) * i / n;
    const double v = f(x);
    if (v < fb - 1e-15) {
      fb = v;
      best = i;
    }
  }
  const double h = (hi - lo) / n;
  double a = lo + h * std::max(best - 1, 0), b = lo + h * std::min(best + 1, n);
  constexpr double kR = 0.6180339887498949;
  double c = b - kR * (b - a), d = a + kR * (b - a);
  double fc = f(c), fd = f(d);
  for (int i = 0; i < iters; i++) {
    if (fc < fd) {
      b = d;
      d = c;
      fd = fc;
      c = b - kR * (b - a);
      fc = f(c);
    } else {
      a = c;
      c = d;
      fc = fd;
      d = a + kR * (b - a);
      fd = f(d);
    }
  }
  const double x = 0.5 * (a + b);
  return f(x) <= fb ? x : lo + h * best;
}

// The span with tangent magnitudes chord * exp(u +- s/2).
Span Member(const Ends& e, double scale, double s, double u) {
  Span sp;
  sp.p0 = e.p0;
  sp.p1 = e.p1;
  sp.m0 = e.t0 * (scale * std::exp(u + 0.5 * s));
  sp.m1 = e.t1 * (scale * std::exp(u - 0.5 * s));
  return sp;
}

double Scale(const Ends& e) { return std::max(glm::length(e.p1 - e.p0), 1e-3); }

constexpr double kSMax = 4.0;             // ratio of the two magnitudes, e^4
constexpr double kULo = -6.0, kUHi = 2.5; // the magnitudes over the chord

} // namespace

glm::dvec3 Span::At(double t) const {
  const double t2 = t * t, t3 = t2 * t;
  return (2 * t3 - 3 * t2 + 1) * p0 + (t3 - 2 * t2 + t) * m0 +
         (-2 * t3 + 3 * t2) * p1 + (t3 - t2) * m1;
}

glm::dvec3 Span::D1(double t) const {
  const double t2 = t * t;
  return (6 * t2 - 6 * t) * p0 + (3 * t2 - 4 * t + 1) * m0 +
         (-6 * t2 + 6 * t) * p1 + (3 * t2 - 2 * t) * m1;
}

glm::dvec3 Span::D2(double t) const {
  return (12 * t - 6) * p0 + (6 * t - 4) * m0 + (-12 * t + 6) * p1 +
         (6 * t - 2) * m1;
}

double Length(const Span& s) {
  double L = 0.0, E = 0.0;
  LengthEnergy(s, L, E);
  return L;
}

double Energy(const Span& s) {
  double L = 0.0, E = 0.0;
  LengthEnergy(s, L, E);
  return E;
}

double MinRadius(const Span& s, glm::dvec3* where) {
  const auto kappa = [&](double t) {
    const glm::dvec3 d1 = s.D1(t), d2 = s.D2(t);
    const double sp = glm::length(d1);
    if (sp < 1e-12)
      return std::numeric_limits<double>::infinity();
    return glm::length(glm::cross(d1, d2)) / (sp * sp * sp);
  };
  constexpr int n = 128;
  int best = 0;
  double kb = -1.0;
  for (int i = 0; i <= n; i++) {
    const double k = kappa(static_cast<double>(i) / n);
    if (k > kb) {
      kb = k;
      best = i;
    }
  }
  // refined between its neighbours
  const double t = Minimise([&](double x) { return -kappa(x); },
                            std::max(best - 1, 0) / double(n),
                            std::min(best + 1, n) / double(n), 4, 30);
  const double k = std::max(kb, kappa(t));
  const double tk = kappa(t) >= kb ? t : static_cast<double>(best) / n;
  if (where)
    *where = s.At(tk);
  if (std::isinf(k))
    return 0.0;
  if (k < 1e-12)
    return std::numeric_limits<double>::infinity();
  return 1.0 / k;
}

Span Taut(const Ends& e) {
  const double c = Scale(e);
  const auto f = [&](double s, double u) {
    double L = 0.0, E = 0.0;
    LengthEnergy<32>(Member(e, c, s, u), L, E);
    // A tie (a straight bends nowhere, whatever its magnitudes) goes to the
    // magnitudes nearest the chord, evenly shared.
    return L * E + 1e-6 * (s * s + u * u);
  };
  // The best cell of a coarse grid, then nested golden sections in the
  // cells round it: the scale for each ratio, then the ratio.
  // (Taut, neither magnitude is far from the chord: much shorter turns the
  // ends into corners, much longer into loops.)
  constexpr double uLo = -2.5, uHi = 2.0;
  constexpr int ns = 16, nu = 18;
  const double hs = 2.0 * kSMax / ns, hu = (uHi - uLo) / nu;
  int bi = 0, bj = 0;
  double fb = std::numeric_limits<double>::infinity();
  for (int i = 0; i <= ns; i++)
    for (int j = 0; j <= nu; j++) {
      const double v = f(-kSMax + hs * i, uLo + hu * j);
      if (v < fb - 1e-15) {
        fb = v;
        bi = i;
        bj = j;
      }
    }
  const double s0 = -kSMax + hs * bi, u0 = uLo + hu * bj;
  const auto bestU = [&](double s) {
    return Minimise([&](double u) { return f(s, u); }, u0 - hu, u0 + hu, 2, 16);
  };
  const double s = Minimise([&](double x) { return f(x, bestU(x)); }, s0 - hs,
                            s0 + hs, 2, 16);
  return Member(e, c, s, bestU(s));
}

AtLengthResult AtLength(const Ends& e, double lengthMm, double minRadiusMm,
                        const Span* taut) {
  const double c = Scale(e);
  AtLengthResult out;
  // For a ratio s, the scale u whose span is `lengthMm` long: from the
  // chord (u very negative) up, bracketed, then regula falsi (Illinois).
  const auto scaleFor = [&](double s, bool* ok) {
    double lo = kULo, hi = 0.0;
    double flo = Length(Member(e, c, s, lo)) - lengthMm;
    if (flo > 0.0) {
      *ok = false;
      return lo;
    }
    double fhi = Length(Member(e, c, s, hi)) - lengthMm;
    while (fhi < 0.0 && hi < 8.0) {
      lo = hi;
      flo = fhi;
      hi += 0.5;
      fhi = Length(Member(e, c, s, hi)) - lengthMm;
    }
    *ok = fhi >= 0.0;
    if (!*ok)
      return hi;
    int side = 0;
    double m = hi;
    for (int i = 0; i < 60 && hi - lo > 1e-13; i++) {
      m = (lo * fhi - hi * flo) / (fhi - flo);
      const double fm = Length(Member(e, c, s, m)) - lengthMm;
      if (std::abs(fm) < 1e-7)
        break;
      if (fm < 0.0) {
        lo = m;
        flo = fm;
        if (side == -1)
          fhi *= 0.5;
        side = -1;
      } else {
        hi = m;
        fhi = fm;
        if (side == 1)
          flo *= 0.5;
        side = 1;
      }
    }
    return m;
  };
  // The ratio of the two magnitudes stays the taut run's: the span grows
  // into its length the way it bends taut. (The least-energy member of a
  // given length is not unique: two mirror shapes, each with one end
  // looped wider, tie, and the search jumped between them as an end moved.)
  const Span t = taut != nullptr ? *taut : Taut(e);
  const double s0 = std::log(std::max(glm::length(t.m0), 1e-12) /
                             std::max(glm::length(t.m1), 1e-12));
  const auto member = [&](double s, bool* ok) {
    return Member(e, c, s, scaleFor(s, ok));
  };
  bool ok = true;
  out.span = member(s0, &ok);
  if (minRadiusMm > 0.0 && ok && MinRadius(out.span) < minRadiusMm) {
    // too tight: the roundest of this length
    const double s = Minimise(
        [&](double x) {
          bool k = true;
          const Span sp = member(x, &k);
          return (k ? 0.0 : 1e12) - std::min(MinRadius(sp), 1e9) +
                 1e-9 * (x - s0) * (x - s0);
        },
        -kSMax, kSMax, 16, 24);
    bool k = true;
    const Span sp = member(s, &k);
    if (k && MinRadius(sp) > MinRadius(out.span))
      out.span = sp;
  }
  out.met = ok && std::abs(Length(out.span) - lengthMm) < 1e-3;
  return out;
}

} // namespace route::hermite
