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
  // Span::D1's and D2's weights of p0, m0, p1 and m1 at each x, computed as
  // they compute them: LengthEnergy is the search's inner loop (thousands
  // of evaluations a taut span), and its sums are D1's and D2's, bit for
  // bit, without the weights worked out again at every point.
  std::array<double, N> a1{}, b1{}, c1{}, e1{}, a2{}, b2{}, c2{}, e2{};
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
    for (int i = 0; i < n; i++) {
      const double t = x[i], t2 = t * t;
      a1[i] = 6 * t2 - 6 * t;
      b1[i] = 3 * t2 - 4 * t + 1;
      c1[i] = -6 * t2 + 6 * t;
      e1[i] = 3 * t2 - 2 * t;
      a2[i] = 12 * t - 6;
      b2[i] = 6 * t - 4;
      c2[i] = -12 * t + 6;
      e2[i] = 6 * t - 2;
    }
  }
};

template <int N> const Rule<N>& GaussRule() {
  static const Rule<N> rule;
  return rule;
}

// Length and integral(kappa^2 ds) in one pass. Each point's terms are
// worked out first, as glm works out s.D1(t), s.D2(t), their lengths and
// cross product, component by component in the same order (so the same
// bits), in a loop of independent points the compiler can pair; then summed
// in order.
template <int N = 32> void LengthEnergy(const Span& s, double& L, double& E) {
  const Rule<N>& g = GaussRule<N>();
  alignas(16) double lw[N], ew[N];
  const double p0x = s.p0.x, p0y = s.p0.y, p0z = s.p0.z;
  const double m0x = s.m0.x, m0y = s.m0.y, m0z = s.m0.z;
  const double p1x = s.p1.x, p1y = s.p1.y, p1z = s.p1.z;
  const double m1x = s.m1.x, m1y = s.m1.y, m1z = s.m1.z;
  for (int i = 0; i < N; i++) {
    const double a1 = g.a1[i], b1 = g.b1[i], c1 = g.c1[i], e1 = g.e1[i];
    const double a2 = g.a2[i], b2 = g.b2[i], c2 = g.c2[i], e2 = g.e2[i];
    const double d1x = a1 * p0x + b1 * m0x + c1 * p1x + e1 * m1x;
    const double d1y = a1 * p0y + b1 * m0y + c1 * p1y + e1 * m1y;
    const double d1z = a1 * p0z + b1 * m0z + c1 * p1z + e1 * m1z;
    const double d2x = a2 * p0x + b2 * m0x + c2 * p1x + e2 * m1x;
    const double d2y = a2 * p0y + b2 * m0y + c2 * p1y + e2 * m1y;
    const double d2z = a2 * p0z + b2 * m0z + c2 * p1z + e2 * m1z;
    // glm::length(d1): sqrt(dot), dot summed x + y + z
    const double sp = std::sqrt(d1x * d1x + d1y * d1y + d1z * d1z);
    // glm::cross(d1, d2)
    const double cx = d1y * d2z - d2y * d1z;
    const double cy = d1z * d2x - d2z * d1x;
    const double cz = d1x * d2y - d2x * d1y;
    const double c = std::sqrt(cx * cx + cy * cy + cz * cz);
    lw[i] = g.w[i] * sp;
    // kappa^2 ds = |d1 x d2|^2 / |d1|^5 dt; a cusp's speed floored so a
    // degenerate member reads as very bent, not as NaN.
    const double spf = sp < 1e-9 ? 1e-9 : sp; // std::max(sp, 1e-9)
    ew[i] = g.w[i] * c * c / (spf * spf * spf * spf * spf);
  }
  L = 0.0;
  E = 0.0;
  for (int i = 0; i < N; i++) {
    L += lw[i];
    E += ew[i];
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
  glm::dvec3 prev = s.D1(0.0);
  for (int i = 0; i <= n; i++) {
    const double t = static_cast<double>(i) / n;
    // A direction that turns back between two samples is a fold: the span
    // runs past a point and back along its own line (no sample sees a
    // curvature there), or round a radius under a 128th of its parameter.
    const glm::dvec3 d1 = s.D1(t);
    if (i > 0 && glm::dot(prev, d1) < 0.0) {
      // where the speed is least between the two samples: the cusp
      double tc = t, sp = glm::length(d1);
      for (int k = 1; k < 8; k++) {
        const double u = (i - 1 + k / 8.0) / n;
        if (glm::length(s.D1(u)) < sp) {
          sp = glm::length(s.D1(u));
          tc = u;
        }
      }
      if (where)
        *where = s.At(tc);
      return 0.0;
    }
    prev = d1;
    const double k = kappa(t);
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

Span TautNear(const Ends& e, const Span& from) {
  const double c = Scale(e);
  const double a = glm::length(from.m0), b = glm::length(from.m1);
  const double cn = std::max(glm::length(from.p1 - from.p0), 1e-3);
  if (!(a > 1e-12) || !(b > 1e-12))
    return Taut(e);
  const double s0 =
      std::clamp(std::log(a / cn) - std::log(b / cn), -kSMax, kSMax);
  const double u0 = 0.5 * (std::log(a / cn) + std::log(b / cn));
  const auto f = [&](double s, double u) {
    double L = 0.0, E = 0.0;
    LengthEnergy<32>(Member(e, c, s, u), L, E);
    return L * E + 1e-6 * (s * s + u * u);
  };
  // the cells Taut's grid has, round the hint
  constexpr double uLo = -2.5, uHi = 2.0;
  constexpr int ns = 16, nu = 18;
  const double hs = 2.0 * kSMax / ns, hu = (uHi - uLo) / nu;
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

double Length(const Pieces& p) {
  double L = 0.0;
  for (const Span& s : p)
    L += Length(s);
  return L;
}

double MinRadius(const Pieces& p, glm::dvec3* where) {
  double best = std::numeric_limits<double>::infinity();
  for (const Span& s : p) {
    glm::dvec3 w{0.0};
    const double r = MinRadius(s, &w);
    if (r < best) {
      best = r;
      if (where)
        *where = w;
    }
  }
  return best;
}

namespace {

// The unit part of `d` square to unit `t`, or any unit square to `t`
// when `d` is along it.
glm::dvec3 Square(const glm::dvec3& t, const glm::dvec3& d) {
  glm::dvec3 n = d - glm::dot(t, d) * t;
  const double l = glm::length(n);
  if (l > 1e-12)
    return n / l;
  n = glm::cross(t, std::abs(t.z) < 0.9 ? glm::dvec3(0, 0, 1)
                                        : glm::dvec3(1, 0, 0));
  return glm::normalize(n);
}

double AngleBetween(const glm::dvec3& a, const glm::dvec3& b) {
  return std::atan2(glm::length(glm::cross(a, b)), glm::dot(a, b));
}

// Where an arc of radius r leaving its start along unit t ends when it has
// turned to unit d, from its start.
glm::dvec3 ArcShift(const glm::dvec3& t, const glm::dvec3& d, double r) {
  const double th = AngleBetween(t, d);
  return r * (std::sin(th) * t + (1.0 - std::cos(th)) * Square(t, d));
}

// The arc from `a` leaving along unit t, turning to unit d on radius r, as
// cubic pieces of at most a quarter turn each (a Hermite tangent of
// 4 tan(phi / 4) r reproduces the circle within 0.03 % at a quarter turn).
void ArcPieces(const glm::dvec3& a, const glm::dvec3& t, const glm::dvec3& d,
               double r, Pieces& out) {
  const double th = AngleBetween(t, d);
  if (th < 1e-9)
    return;
  const glm::dvec3 n = Square(t, d);
  const glm::dvec3 c = a + r * n;
  const int k = std::max(1, static_cast<int>(std::ceil(th / (M_PI / 2.0))));
  const double step = th / k;
  const double m = 4.0 * std::tan(step / 4.0) * r;
  for (int i = 0; i < k; i++) {
    const double f0 = step * i, f1 = step * (i + 1);
    Span s;
    s.p0 = c + r * (-n * std::cos(f0) + t * std::sin(f0));
    s.p1 = c + r * (-n * std::cos(f1) + t * std::sin(f1));
    s.m0 = m * (t * std::cos(f0) + n * std::sin(f0));
    s.m1 = m * (t * std::cos(f1) + n * std::sin(f1));
    out.push_back(s);
  }
}

} // namespace

Csc ArcStraightArc(const Ends& e, double radiusMm) {
  Csc out;
  out.radiusMm = radiusMm;
  const double r = radiusMm;
  const glm::dvec3 t0 = glm::normalize(e.t0), t1 = glm::normalize(e.t1);
  // The straight's direction d is where q1 - q0 points, q0 the end of the
  // first arc (turned from t0 to d) and q1 the start of the last (turned
  // from d to t1): found by iterating d <- (q1 - q0) / |q1 - q0|, damped,
  // from a few starts; the shortest that closes is the answer.
  const auto solve = [&](glm::dvec3 d, double& len, glm::dvec3& dOut) {
    for (int it = 0; it < 200; it++) {
      const glm::dvec3 q0 = e.p0 + ArcShift(t0, d, r);
      const glm::dvec3 q1 = e.p1 - ArcShift(d, t1, r);
      const glm::dvec3 g = q1 - q0;
      const double gl = glm::length(g);
      if (gl < 1e-9)
        break; // the two arcs meet: no straight between them
      const glm::dvec3 nd = g / gl;
      const double moved = glm::length(nd - d);
      d = glm::normalize(d + 0.5 * (nd - d));
      if (moved < 1e-11)
        break;
    }
    const glm::dvec3 q0 = e.p0 + ArcShift(t0, d, r);
    const glm::dvec3 q1 = e.p1 - ArcShift(d, t1, r);
    const glm::dvec3 g = q1 - q0;
    const double along = glm::dot(g, d);
    if (along < -1e-9 || glm::length(g - along * d) > 1e-6)
      return false;
    len =
        r * (AngleBetween(t0, d) + AngleBetween(d, t1)) + std::max(along, 0.0);
    dOut = d;
    return true;
  };
  const glm::dvec3 chord = e.p1 - e.p0;
  const double cl = glm::length(chord);
  std::vector<glm::dvec3> starts;
  if (cl > 1e-9)
    starts.push_back(chord / cl);
  starts.push_back(glm::normalize(t0 + t1));
  for (const glm::dvec3& s0 : {t0, t1})
    if (cl > 1e-9 && glm::length(chord / cl + s0) > 1e-9)
      starts.push_back(glm::normalize(chord / cl + s0));
  double best = std::numeric_limits<double>::infinity();
  glm::dvec3 bestD{0.0};
  for (const glm::dvec3& s0 : starts) {
    if (!(glm::length(s0) > 0.5))
      continue;
    double len = 0.0;
    glm::dvec3 d{0.0};
    if (solve(s0, len, d) && len < best) {
      best = len;
      bestD = d;
    }
  }
  if (!std::isfinite(best))
    return out;
  out.ok = true;
  out.lengthMm = best;
  const glm::dvec3 q0 = e.p0 + ArcShift(t0, bestD, r);
  const glm::dvec3 q1 = e.p1 - ArcShift(bestD, t1, r);
  ArcPieces(e.p0, t0, bestD, r, out.pieces);
  if (glm::length(q1 - q0) > 1e-9) {
    Span st;
    st.p0 = q0;
    st.p1 = q1;
    st.m0 = st.m1 = q1 - q0; // a straight: its chord as both tangents
    out.pieces.push_back(st);
  }
  ArcPieces(q1, bestD, t1, r, out.pieces);
  if (out.pieces.empty()) {
    Span st;
    st.p0 = e.p0;
    st.p1 = e.p1;
    st.m0 = st.m1 = e.p1 - e.p0;
    out.pieces.push_back(st);
  }
  return out;
}

Csc ArcStraightArcOfLength(const Ends& e, double lengthMm, double minRadiusMm) {
  Csc lo = ArcStraightArc(e, minRadiusMm);
  if (!lo.ok || lo.lengthMm > lengthMm + 1e-6)
    return {};
  if (std::abs(lo.lengthMm - lengthMm) < 1e-4)
    return lo;
  // grow the radius until the run is at least that long, then halve
  double rLo = minRadiusMm, rHi = minRadiusMm;
  Csc hi;
  for (int i = 0; i < 40; i++) {
    rHi *= 1.25;
    hi = ArcStraightArc(e, rHi);
    if (!hi.ok)
      return {}; // no radius between reaches that length
    if (hi.lengthMm >= lengthMm)
      break;
    rLo = rHi;
    lo = hi;
  }
  if (!hi.ok || hi.lengthMm < lengthMm)
    return {};
  for (int i = 0; i < 60; i++) {
    const double rm = 0.5 * (rLo + rHi);
    const Csc m = ArcStraightArc(e, rm);
    if (!m.ok)
      return {};
    if (m.lengthMm < lengthMm) {
      rLo = rm;
      lo = m;
    } else {
      rHi = rm;
      hi = m;
    }
    if (std::abs(hi.lengthMm - lengthMm) < 1e-4)
      break;
  }
  return std::abs(hi.lengthMm - lengthMm) < 1e-3 ? hi : Csc{};
}

} // namespace route::hermite
