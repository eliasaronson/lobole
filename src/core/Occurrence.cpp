// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/Occurrence.h"
#include "core/Angles.h"
#include "core/MotionStudy.h"
#include "core/fem/FemSolver.h" // OldStudies

#include <algorithm>
#include <array>
#include <cmath>

void AssemblyDocument::SettlePoses() {
  auto poses = std::make_shared<std::map<uint64_t, SettledPose>>();
  for (const Occurrence& o : m_occurrences)
    (*poses)[o.id] = {o.position, o.orientation};
  m_settled = std::move(poses);
}

const AssemblyDocument::SettledPose*
AssemblyDocument::Settled(uint64_t occurrenceId) const {
  if (!m_settled)
    return nullptr;
  const auto it = m_settled->find(occurrenceId);
  return it == m_settled->end() ? nullptr : &it->second;
}

uint64_t AssemblyDocument::AddOccurrence(Occurrence occ) {
  occ.id = m_nextId++;
  m_occurrences.push_back(std::move(occ));
  m_version++;
  return m_occurrences.back().id;
}

bool AssemblyDocument::RemoveOccurrence(uint64_t id) {
  const auto it =
      std::find_if(m_occurrences.begin(), m_occurrences.end(),
                   [id](const Occurrence& o) { return o.id == id; });
  if (it == m_occurrences.end())
    return false;
  m_occurrences.erase(it);
  m_version++;
  return true;
}

Occurrence* AssemblyDocument::FindById(uint64_t id) {
  for (Occurrence& o : m_occurrences)
    if (o.id == id)
      return &o;
  return nullptr;
}

const Occurrence* AssemblyDocument::FindById(uint64_t id) const {
  for (const Occurrence& o : m_occurrences)
    if (o.id == id)
      return &o;
  return nullptr;
}

uint64_t AssemblyDocument::AddMate(Mate mate) {
  mate.id = m_nextId++;
  m_mates.push_back(std::move(mate));
  m_version++;
  return m_mates.back().id;
}

bool AssemblyDocument::RemoveMate(uint64_t id) {
  const auto it = std::find_if(m_mates.begin(), m_mates.end(),
                               [id](const Mate& m) { return m.id == id; });
  if (it == m_mates.end())
    return false;
  m_mates.erase(it);
  m_version++;
  return true;
}

Mate* AssemblyDocument::FindMateById(uint64_t id) {
  for (Mate& m : m_mates)
    if (m.id == id)
      return &m;
  return nullptr;
}

const Mate* AssemblyDocument::FindMateById(uint64_t id) const {
  for (const Mate& m : m_mates)
    if (m.id == id)
      return &m;
  return nullptr;
}

uint64_t AssemblyDocument::AddExplodedView(ExplodedView view) {
  view.id = m_nextId++;
  m_explodedViews.push_back(std::move(view));
  m_version++;
  return m_explodedViews.back().id;
}

bool AssemblyDocument::RemoveExplodedView(uint64_t id) {
  const auto it =
      std::find_if(m_explodedViews.begin(), m_explodedViews.end(),
                   [id](const ExplodedView& v) { return v.id == id; });
  if (it == m_explodedViews.end())
    return false;
  m_explodedViews.erase(it);
  m_version++;
  return true;
}

ExplodedView* AssemblyDocument::FindExplodedViewById(uint64_t id) {
  for (ExplodedView& v : m_explodedViews)
    if (v.id == id)
      return &v;
  return nullptr;
}

const ExplodedView* AssemblyDocument::FindExplodedViewById(uint64_t id) const {
  for (const ExplodedView& v : m_explodedViews)
    if (v.id == id)
      return &v;
  return nullptr;
}

uint64_t AssemblyDocument::AddRelation(Relation relation) {
  relation.id = m_nextId++;
  m_relations.push_back(std::move(relation));
  m_version++;
  return m_relations.back().id;
}

bool AssemblyDocument::RemoveRelation(uint64_t id) {
  const auto it = std::find_if(m_relations.begin(), m_relations.end(),
                               [id](const Relation& r) { return r.id == id; });
  if (it == m_relations.end())
    return false;
  m_relations.erase(it);
  m_version++;
  return true;
}

Relation* AssemblyDocument::FindRelationById(uint64_t id) {
  for (Relation& r : m_relations)
    if (r.id == id)
      return &r;
  return nullptr;
}

const Relation* AssemblyDocument::FindRelationById(uint64_t id) const {
  for (const Relation& r : m_relations)
    if (r.id == id)
      return &r;
  return nullptr;
}

namespace {
// A periodic MONOTONE cubic (Fritsch-Carlson) through the table's points.
//
// Continuous in slope, which the loop solver's numeric Jacobian needs, AND
// incapable of overshooting the data — which a plain Catmull-Rom is not. The
// single-cylinder engine caught that: a 9 mm lobe with a long dwell made the
// spline dip 1.86 mm below zero between the lobe's close and its reopening,
// so a CLOSED valve travelled backwards into the head, and the motion study
// reported a 10.86 mm lift on a 9 mm cam
// (generators/README.md#single-cylinder-and-air-cooled-engines). A lift table
// is data, not a curve to be smoothed past its own values.
double CamAt(const std::vector<std::pair<double, double>>& t, double deg,
             double* slope) {
  const size_t n = t.size();
  const auto wrapDeg = [](double d) {
    d = std::fmod(d, 360.0);
    return d < 0.0 ? d + 360.0 : d;
  };
  deg = wrapDeg(deg);
  size_t i = 0;
  if (deg < t[0].first) {
    // BELOW the table's first angle, which is not "before the start" — the
    // profile is periodic, so it is inside the span that wraps past the end
    // of the turn. Leaving i at 0 here made u negative and the Hermite
    // cubic extrapolate backwards out of the interval its endpoints define:
    // a lobe whose table began at 74 degrees answered 60 mm of lift at 0,
    // on a cam whose whole rise is 8.
    i = n - 1;
    deg += 360.0;
  } else {
    while (i + 1 < n && t[i + 1].first <= deg)
      i++;
  }
  // Span i runs from point i to point i+1, wrapping past the end of the turn.
  const auto span = [&](size_t k) {
    const double a0 = t[k].first;
    const double a1 = (k + 1 < n) ? t[k + 1].first : t[0].first + 360.0;
    return a1 - a0;
  };
  const auto value = [&](long k) {
    const long m = static_cast<long>(n);
    return t[static_cast<size_t>(((k % m) + m) % m)].second;
  };
  const auto delta = [&](long k) {
    const long m = static_cast<long>(n);
    const size_t kk = static_cast<size_t>(((k % m) + m) % m);
    const double h = span(kk);
    return h <= 1e-12 ? 0.0 : (value(k + 1) - value(k)) / h;
  };
  // Tangents: the average of the neighbouring secants, then limited so the
  // interpolant cannot leave the interval its endpoints define.
  const auto tangent = [&](long k) {
    const double dPrev = delta(k - 1), dNext = delta(k);
    if (dPrev * dNext <= 0.0)
      return 0.0; // a turning point: flat, so no overshoot past it
    const double m = 0.5 * (dPrev + dNext);
    // Fritsch-Carlson: no more than three times either secant.
    const double lim = 3.0 * std::min(std::abs(dPrev), std::abs(dNext));
    return std::abs(m) > lim ? (m > 0 ? lim : -lim) : m;
  };
  const double h = span(i);
  if (h <= 1e-12) {
    if (slope)
      *slope = 0.0;
    return t[i].second;
  }
  const double u = (deg - t[i].first) / h;
  const double p0 = value(static_cast<long>(i));
  const double p1 = value(static_cast<long>(i) + 1);
  const double m0 = tangent(static_cast<long>(i)) * h;
  const double m1 = tangent(static_cast<long>(i) + 1) * h;
  const double u2 = u * u, u3 = u2 * u;
  const double out = (2 * u3 - 3 * u2 + 1) * p0 + (u3 - 2 * u2 + u) * m0 +
                     (-2 * u3 + 3 * u2) * p1 + (u3 - u2) * m1;
  if (slope) {
    const double dvdu = (6 * u2 - 6 * u) * p0 + (3 * u2 - 4 * u + 1) * m0 +
                        (-6 * u2 + 6 * u) * p1 + (3 * u2 - 2 * u) * m1;
    // mm per radian. `dvdu / h` is mm per DEGREE (the table's angles are
    // degrees), so this scales a RATE rather than converting an angle —
    // hence the bare factor instead of angles::ToDegrees.
    *slope = dvdu / h * angles::kDegPerRad;
  }
  return out;
}

} // namespace

double CamLift(const std::vector<std::pair<double, double>>& table,
               double angleRad, double* slopeOut) {
  if (table.empty()) {
    if (slopeOut)
      *slopeOut = 0.0;
    return 0.0;
  }
  if (table.size() == 1) {
    if (slopeOut)
      *slopeOut = 0.0;
    return table[0].second;
  }
  return CamAt(table, angles::ToDegrees(angleRad), slopeOut);
}

std::string
IntermittentTableError(const std::vector<std::pair<double, double>>& table) {
  if (table.size() < 2)
    return "a table law needs at least two (driver, step) points";
  for (const auto& [f, s] : table)
    if (!std::isfinite(f) || !std::isfinite(s))
      return "a table law's points are numbers";
  if (table.front() != std::pair{0.0, 0.0})
    return "a table law starts at (0, 0): the window opens where the last "
           "step ended";
  if (table.back() != std::pair{1.0, 1.0})
    return "a table law ends at (1, 1): the whole step, at the window's end";
  for (size_t k = 1; k < table.size(); k++) {
    if (!(table[k].first > table[k - 1].first))
      return "a table law's driver fractions rise, each past the last (point " +
             std::to_string(k) + " does not)";
    if (table[k].second < table[k - 1].second)
      return "a table law is monotone: its step fraction never falls (point " +
             std::to_string(k) + " does)";
  }
  return {};
}

double IntermittentLaw(const Relation::Intermittent& i, double t) {
  t = std::clamp(t, 0.0, 1.0);
  if (!i.table.empty()) {
    // The table, linear between its points (checked monotone from (0, 0)
    // to (1, 1) wherever one is made).
    const auto& tb = i.table;
    auto hi = std::lower_bound(tb.begin(), tb.end(), t,
                               [](const std::pair<double, double>& p,
                                  double v) { return p.first < v; });
    if (hi == tb.begin())
      return tb.front().second;
    if (hi == tb.end())
      return tb.back().second;
    const auto lo = hi - 1;
    const double w = (t - lo->first) / (hi->first - lo->first);
    return lo->second + w * (hi->second - lo->second);
  }
  if (i.slots <= 0)
    return t; // uniform: a gear-driven step
  // An external Geneva of N slots: the pin, at R = C sin(pi/N) from the
  // driver's axis, enters a slot radially and leaves it radially, the driver
  // turning 180 - 360/N degrees meanwhile. With alpha the driver's angle
  // from the line of centres, the slot (and the wheel) stands at
  // beta = atan2(R sin alpha, C - R cos alpha) off that line, from -pi/N at
  // entry to +pi/N at exit — closed form, so the relation is the geometry.
  const double half = M_PI / i.slots;
  const double k = std::sin(half); // R / C
  const double alpha = (t - 0.5) * (M_PI - 2.0 * half);
  const double beta =
      std::atan2(k * std::sin(alpha), 1.0 - k * std::cos(alpha));
  return (beta + half) / (2.0 * half);
}

double IntermittentValue(const Relation& r, double aRad) {
  const Relation::Intermittent& i = r.intermittent;
  const double period = angles::ToRadians(i.periodDeg);
  const double duration = angles::ToRadians(i.durationDeg);
  if (period <= 0.0 || duration <= 0.0)
    return 0.0; // refused at creation and reported by the solve
  const double x = (aRad - angles::ToRadians(i.startDeg)) / period;
  const double n = std::floor(x);
  const double u = (x - n) * period;
  const double s = u < duration ? IntermittentLaw(i, u / duration) : 1.0;
  const double step =
      r.dofB == MateDof::Rotation ? angles::ToRadians(i.step) : i.step;
  return step * (n + s);
}

std::string Table2DError(const Relation::Table2D& t) {
  const auto axis = [](const std::vector<double>& g, bool periodic,
                       const char* name) -> std::string {
    if (g.size() < 2)
      return std::string("input ") + name + "'s grid needs at least two points";
    for (size_t k = 0; k < g.size(); k++) {
      if (!std::isfinite(g[k]))
        return std::string("input ") + name + "'s grid points are numbers";
      if (k > 0 && !(g[k] > g[k - 1]))
        return std::string("input ") + name +
               "'s grid rises, each point past the last (point " +
               std::to_string(k + 1) + " does not)";
    }
    if (periodic && (g.front() < 0.0 || g.back() >= 360.0))
      return std::string("input ") + name +
             "'s grid is periodic, so it spans one turn: 0 <= deg < 360 "
             "(a point at 360 is the one at 0)";
    return {};
  };
  if (std::string why = axis(t.x, t.periodicX, "x"); !why.empty())
    return why;
  if (std::string why = axis(t.y, t.periodicY, "y"); !why.empty())
    return why;
  if (t.values.size() != t.x.size() * t.y.size())
    return "the table has " + std::to_string(t.values.size()) +
           " values where its grids ask for " + std::to_string(t.x.size()) +
           " x " + std::to_string(t.y.size());
  for (double v : t.values)
    if (!std::isfinite(v))
      return "the table's values are numbers";
  return {};
}

namespace {
// One axis of a table_2d: a cubic Hermite through (g[k], f(k)) at u, and its
// slope. Each tangent is the three-point difference of its neighbours (one-
// sided at a non-periodic end, the secant with two points) LIMITED as the
// cam's lift table's are (Fritsch-Carlson): zero where the data turns or
// stands still, and at most three times either neighbouring secant, so the
// curve never leaves the interval its two points span -- a valve shut on
// its seat does not dip into it between two zeros. Exact for data that
// rises (or falls) along the axis and is quadratic in it. Outside a
// non-periodic axis the end cell goes on along its end tangent, and
// `*outside` says so.
template <class Value>
double HermiteAxis(const std::vector<double>& g, bool periodic, Value f,
                   double u, double* slope, bool* outside) {
  const size_t n = g.size();
  if (slope)
    *slope = 0.0;
  if (n == 0)
    return 0.0;
  if (n == 1)
    return f(size_t(0));
  const double period = 360.0;
  // The node at index k (any integer) as (grid index, position): a
  // periodic grid repeats a turn either side.
  const auto node = [&](long k) -> std::pair<size_t, double> {
    if (!periodic)
      return {size_t(k), g[size_t(k)]};
    const long nn = long(n);
    const long q = k >= 0 ? k / nn : -((-k + nn - 1) / nn);
    const long i = k - q * nn;
    return {size_t(i), g[size_t(i)] + double(q) * period};
  };
  const auto secant = [&](long k) {
    const auto [i0, x0] = node(k);
    const auto [i1, x1] = node(k + 1);
    return (f(i1) - f(i0)) / (x1 - x0);
  };
  const auto limited = [](double m, double d) {
    if (m * d <= 0.0)
      return 0.0;
    return std::abs(m) > 3.0 * std::abs(d) ? 3.0 * d : m;
  };
  const auto tangent = [&](long k) -> double {
    const long last = long(n) - 1;
    if (!periodic && n == 2)
      return secant(0);
    if (!periodic && k == 0) {
      const double h0 = g[1] - g[0], h1 = g[2] - g[1];
      const double d0 = secant(0), d1 = secant(1);
      return limited(d0 + (d0 - d1) * h0 / (h0 + h1), d0);
    }
    if (!periodic && k == last) {
      const double a = g[n - 1] - g[n - 2], b = g[n - 2] - g[n - 3];
      const double da = secant(last - 1), db = secant(last - 2);
      return limited(da + (da - db) * a / (a + b), da);
    }
    const double d0 = secant(k - 1), d1 = secant(k);
    if (d0 * d1 <= 0.0)
      return 0.0;
    const double h0 = node(k).second - node(k - 1).second;
    const double h1 = node(k + 1).second - node(k).second;
    const double m = (h1 * d0 + h0 * d1) / (h0 + h1);
    const double lim = 3.0 * std::min(std::abs(d0), std::abs(d1));
    return std::abs(m) > lim ? std::copysign(lim, m) : m;
  };
  if (periodic) {
    // Into [g0, g0 + 360).
    u = g[0] + std::fmod(std::fmod(u - g[0], period) + period, period);
    if (u >= g[0] + period)
      u = g[0];
  } else if (const double tol = 1e-6 * std::max(1.0, g.back() - g.front());
             u < g.front() - tol || u > g.back() + tol) {
    if (outside)
      *outside = true;
    const long k = u < g.front() ? 0 : long(n) - 1;
    const double m = tangent(k);
    if (slope)
      *slope = m;
    return f(size_t(k)) + m * (u - g[size_t(k)]);
  } else {
    // An input a hair past an end stands on it: a DOF the loop solve holds
    // by a row comes back a few ulps off (a rack held at the grid's 15 mm
    // read 15.00000000001), and that is not outside the table.
    u = std::clamp(u, g.front(), g.back());
  }
  // The cell [node(c), node(c + 1)] holding u.
  long c = long(std::upper_bound(g.begin(), g.end(), u) - g.begin()) - 1;
  if (!periodic)
    c = std::clamp(c, 0L, long(n) - 2);
  const auto [i0, x0] = node(c);
  const auto [i1, x1] = node(c + 1);
  const double h = x1 - x0;
  const double t = (u - x0) / h;
  const double t2 = t * t, t3 = t2 * t;
  const double f0 = f(i0), f1 = f(i1);
  const double m0 = tangent(c), m1 = tangent(c + 1);
  if (slope)
    *slope = (6 * t2 - 6 * t) / h * f0 + (3 * t2 - 4 * t + 1) * m0 +
             (-6 * t2 + 6 * t) / h * f1 + (3 * t2 - 2 * t) * m1;
  return (2 * t3 - 3 * t2 + 1) * f0 + (t3 - 2 * t2 + t) * h * m0 +
         (-2 * t3 + 3 * t2) * f1 + (t3 - t2) * h * m1;
}

// T at (ux, uy) in the table's own units: each row along x, then the rows'
// values along y.
double Table2DAt(const Relation::Table2D& t, double ux, double uy, double* dy,
                 bool* outX, bool* outY) {
  const size_t ny = t.y.size();
  std::vector<double> rows(ny);
  for (size_t j = 0; j < ny; j++)
    rows[j] = HermiteAxis(
        t.x, t.periodicX,
        [&](size_t i) {
          const size_t k = i * ny + j;
          return k < t.values.size() ? t.values[k] : 0.0;
        },
        ux, nullptr, outX);
  return HermiteAxis(
      t.y, t.periodicY, [&](size_t j) { return rows[j]; }, uy, dy, outY);
}
} // namespace

double Table2DValue(const Relation::Table2D& t, bool turnX, bool turnY,
                    bool turnOut, double x, double y, double* dx, double* dy,
                    int* outside) {
  const double ux = turnX ? angles::ToDegrees(x) : x;
  const double uy = turnY ? angles::ToDegrees(y) : y;
  bool outX = false, outY = false;
  double vy = 0.0;
  const double v = Table2DAt(t, ux, uy, &vy, &outX, &outY);
  if (outside)
    *outside = outX ? 1 : outY ? 2 : 0;
  // Along x the rows' limited tangents make the value a function of x that
  // is not linear in the table, so its slope is a central difference, a
  // millionth of the grid's span either side (smooth: the curve's slope is
  // continuous across cells).
  double vx = 0.0;
  if (dx && t.x.size() >= 2) {
    const double h = 1e-6 * std::max(1.0, t.x.back() - t.x.front());
    vx = (Table2DAt(t, ux + h, uy, nullptr, nullptr, nullptr) -
          Table2DAt(t, ux - h, uy, nullptr, nullptr, nullptr)) /
         (2.0 * h);
  }
  // Back to the solve's units: a turning output's degrees to radians, and
  // a slope per degree of a turning input to per radian.
  const double out = turnOut ? angles::ToRadians(1.0) : 1.0;
  if (dx)
    *dx = vx * out * (turnX ? angles::ToDegrees(1.0) : 1.0);
  if (dy)
    *dy = vy * out * (turnY ? angles::ToDegrees(1.0) : 1.0);
  return v * out;
}

uint64_t AssemblyDocument::AddAssertion(ClearanceAssertion a) {
  a.id = m_nextId++;
  m_assertions.push_back(std::move(a));
  m_version++;
  return m_assertions.back().id;
}

bool AssemblyDocument::RemoveAssertion(uint64_t id) {
  const auto it =
      std::find_if(m_assertions.begin(), m_assertions.end(),
                   [id](const ClearanceAssertion& a) { return a.id == id; });
  if (it == m_assertions.end())
    return false;
  m_assertions.erase(it);
  m_version++;
  return true;
}

ClearanceAssertion* AssemblyDocument::FindAssertionById(uint64_t id) {
  for (ClearanceAssertion& a : m_assertions)
    if (a.id == id)
      return &a;
  return nullptr;
}

std::string MassItemRefusal(const MassItem& item) {
  if (item.name.empty())
    return "a mass item needs a name";
  if (!std::isfinite(item.massG) || item.massG <= 0.0)
    return "mass_g must be a positive number (grams), got " +
           std::to_string(item.massG);
  for (int k = 0; k < 3; k++)
    if (!std::isfinite(item.positionMm[k]))
      return "position_mm must be three finite numbers (mm)";
  switch (item.place) {
  case MassItem::Place::At:
    if (!item.occurrence.empty() || item.frameId != 0 ||
        !item.spreadOver.empty())
      return "an item at a point of the assembly names no occurrence";
    break;
  case MassItem::Place::On:
    if (item.occurrence.empty())
      return "an item riding on an occurrence names it";
    if (!item.spreadOver.empty())
      return "an item is at a point or spread_over occurrences, not both";
    break;
  case MassItem::Place::Spread:
    if (item.spreadOver.empty())
      return "spread_over names at least one occurrence";
    for (const auto& chain : item.spreadOver)
      if (chain.empty())
        return "spread_over names an empty occurrence chain";
    if (!item.occurrence.empty() || item.frameId != 0)
      return "an item is at a point or spread_over occurrences, not both";
    if (item.inertiaGmm2)
      return "a spread item has no inertia of its own: what it is spread "
             "over carries it";
    break;
  }
  if (item.inertiaGmm2) {
    const glm::dmat3& I = *item.inertiaGmm2;
    for (int r = 0; r < 3; r++)
      for (int c = 0; c < 3; c++) {
        if (!std::isfinite(I[c][r]))
          return "inertia_g_mm2 must be finite";
        if (std::abs(I[c][r] - I[r][c]) >
            1e-9 * std::max(1.0, std::abs(I[c][r])))
          return "inertia_g_mm2 must be symmetric (an inertia tensor)";
      }
    for (int k = 0; k < 3; k++)
      if (I[k][k] < 0.0)
        return "inertia_g_mm2's diagonal (its moments) must not be negative";
  }
  return {};
}

std::string MassGroupsRefusal(const std::vector<MassGroup>& groups) {
  const auto text = [](const std::vector<uint64_t>& c) {
    std::string t;
    for (const uint64_t id : c)
      t += (t.empty() ? "" : "/") + std::to_string(id);
    return t;
  };
  std::vector<std::pair<std::vector<uint64_t>, std::string>> held;
  std::vector<std::pair<uint64_t, std::string>> items;
  for (size_t g = 0; g < groups.size(); g++) {
    const MassGroup& group = groups[g];
    if (group.name.empty())
      return "a mass group needs a name";
    if (group.name == "ungrouped")
      return "'ungrouped' is what no group holds; name the group otherwise";
    for (size_t h = 0; h < g; h++) {
      if (groups[h].name == group.name)
        return "two mass groups are named '" + group.name + "'";
      if (group.id != 0 && groups[h].id == group.id)
        return "two mass groups have the id " + std::to_string(group.id);
    }
    if (group.members.empty())
      return "mass group '" + group.name + "' holds nothing";
    for (const MassGroupMember& m : group.members) {
      const bool occ = !m.occurrence.empty(), item = m.item != 0;
      if (occ == item)
        return "a member of mass group '" + group.name +
               "' is an occurrence or a mass item";
      if (item) {
        for (const auto& [id, by] : items)
          if (id == m.item)
            return "mass item " + std::to_string(id) + " is in '" + by +
                   "' and '" + group.name + "'";
        items.emplace_back(m.item, group.name);
        continue;
      }
      for (const auto& [chain, by] : held)
        if (chain == m.occurrence)
          return "occurrence " + text(chain) + " is in '" + by + "' and '" +
                 group.name + "'";
      held.emplace_back(m.occurrence, group.name);
    }
  }
  return {};
}

uint64_t AssemblyDocument::AddCut(AssemblyCut cut) {
  cut.id = m_nextId++;
  m_cuts.push_back(std::move(cut));
  m_version++;
  return m_cuts.back().id;
}

void AssemblyDocument::RestoreCut(AssemblyCut cut) {
  EnsureNextIdAtLeast(cut.id + 1);
  m_cuts.push_back(std::move(cut));
  m_version++;
}

bool AssemblyDocument::RemoveCut(uint64_t id) {
  const auto it =
      std::find_if(m_cuts.begin(), m_cuts.end(),
                   [id](const AssemblyCut& c) { return c.id == id; });
  if (it == m_cuts.end())
    return false;
  m_cuts.erase(it);
  m_version++;
  return true;
}

AssemblyCut* AssemblyDocument::FindCutById(uint64_t id) {
  for (AssemblyCut& c : m_cuts)
    if (c.id == id)
      return &c;
  return nullptr;
}

const AssemblyCut* AssemblyDocument::FindCutById(uint64_t id) const {
  for (const AssemblyCut& c : m_cuts)
    if (c.id == id)
      return &c;
  return nullptr;
}

uint64_t AssemblyDocument::AddMassItem(MassItem item) {
  item.id = m_nextId++;
  m_massItems.push_back(std::move(item));
  m_version++;
  return m_massItems.back().id;
}

void AssemblyDocument::RestoreMassItem(MassItem item) {
  EnsureNextIdAtLeast(item.id + 1);
  m_massItems.push_back(std::move(item));
  m_version++;
}

uint64_t AssemblyDocument::AddReactionCase(ReactionCase c) {
  c.id = m_nextId++;
  m_reactionCases.push_back(std::move(c));
  m_version++;
  return m_reactionCases.back().id;
}

void AssemblyDocument::RestoreReactionCase(ReactionCase c) {
  EnsureNextIdAtLeast(c.id + 1);
  m_reactionCases.push_back(std::move(c));
  m_version++;
}

bool AssemblyDocument::RemoveReactionCase(uint64_t id) {
  const auto it =
      std::find_if(m_reactionCases.begin(), m_reactionCases.end(),
                   [id](const ReactionCase& c) { return c.id == id; });
  if (it == m_reactionCases.end())
    return false;
  m_reactionCases.erase(it);
  m_version++;
  return true;
}

ReactionCase* AssemblyDocument::FindReactionCaseById(uint64_t id) {
  for (ReactionCase& c : m_reactionCases)
    if (c.id == id)
      return &c;
  return nullptr;
}

const ReactionCase* AssemblyDocument::FindReactionCaseById(uint64_t id) const {
  for (const ReactionCase& c : m_reactionCases)
    if (c.id == id)
      return &c;
  return nullptr;
}

bool AssemblyDocument::RemoveMassItem(uint64_t id) {
  const auto it = std::find_if(m_massItems.begin(), m_massItems.end(),
                               [id](const MassItem& m) { return m.id == id; });
  if (it == m_massItems.end())
    return false;
  m_massItems.erase(it);
  m_version++;
  return true;
}

MassItem* AssemblyDocument::FindMassItemById(uint64_t id) {
  for (MassItem& m : m_massItems)
    if (m.id == id)
      return &m;
  return nullptr;
}

const MassItem* AssemblyDocument::FindMassItemById(uint64_t id) const {
  for (const MassItem& m : m_massItems)
    if (m.id == id)
      return &m;
  return nullptr;
}

uint64_t AssemblyDocument::AddRoute(Route route) {
  route.id = m_nextId++;
  m_routes.push_back(std::move(route));
  m_version++;
  return m_routes.back().id;
}

bool AssemblyDocument::RemoveRoute(uint64_t id) {
  const auto it = std::find_if(m_routes.begin(), m_routes.end(),
                               [id](const Route& r) { return r.id == id; });
  if (it == m_routes.end())
    return false;
  m_routes.erase(it);
  // no route stays bundled with one that is gone
  for (Route& r : m_routes)
    std::erase(r.bundledWith, id);
  m_version++;
  return true;
}

Route* AssemblyDocument::FindRouteById(uint64_t id) {
  for (Route& r : m_routes)
    if (r.id == id)
      return &r;
  return nullptr;
}

const Route* AssemblyDocument::FindRouteById(uint64_t id) const {
  for (const Route& r : m_routes)
    if (r.id == id)
      return &r;
  return nullptr;
}

uint64_t AssemblyDocument::AddSpring(Spring spring) {
  spring.id = m_nextId++;
  m_springs.push_back(std::move(spring));
  m_version++;
  return m_springs.back().id;
}

void AssemblyDocument::RestoreSpring(Spring spring) {
  EnsureNextIdAtLeast(spring.id + 1);
  m_springs.push_back(std::move(spring));
  m_version++;
}

bool AssemblyDocument::RemoveSpring(uint64_t id) {
  const auto it = std::find_if(m_springs.begin(), m_springs.end(),
                               [id](const Spring& s) { return s.id == id; });
  if (it == m_springs.end())
    return false;
  m_springs.erase(it);
  m_version++;
  return true;
}

Spring* AssemblyDocument::FindSpringById(uint64_t id) {
  for (Spring& s : m_springs)
    if (s.id == id)
      return &s;
  return nullptr;
}

const Spring* AssemblyDocument::FindSpringById(uint64_t id) const {
  for (const Spring& s : m_springs)
    if (s.id == id)
      return &s;
  return nullptr;
}

uint64_t AssemblyDocument::AddOpening(Opening opening) {
  opening.id = m_nextId++;
  m_openings.push_back(std::move(opening));
  m_version++;
  return m_openings.back().id;
}

bool AssemblyDocument::RemoveOpening(uint64_t id) {
  const auto it = std::find_if(m_openings.begin(), m_openings.end(),
                               [id](const Opening& o) { return o.id == id; });
  if (it == m_openings.end())
    return false;
  m_openings.erase(it);
  m_version++;
  return true;
}

Opening* AssemblyDocument::FindOpeningById(uint64_t id) {
  for (Opening& o : m_openings)
    if (o.id == id)
      return &o;
  return nullptr;
}

const Opening* AssemblyDocument::FindOpeningById(uint64_t id) const {
  for (const Opening& o : m_openings)
    if (o.id == id)
      return &o;
  return nullptr;
}

uint64_t AssemblyDocument::AddMotionStudy(MotionStudy study) {
  study.id = m_nextId++;
  m_motionStudies.push_back(std::move(study));
  m_version++;
  return m_motionStudies.back().id;
}

bool AssemblyDocument::RemoveMotionStudy(uint64_t id) {
  const auto it =
      std::find_if(m_motionStudies.begin(), m_motionStudies.end(),
                   [id](const MotionStudy& s) { return s.id == id; });
  if (it == m_motionStudies.end())
    return false;
  m_motionStudies.erase(it);
  m_version++;
  return true;
}

MotionStudy* AssemblyDocument::FindMotionStudyById(uint64_t id) {
  for (MotionStudy& s : m_motionStudies)
    if (s.id == id)
      return &s;
  return nullptr;
}

const MotionStudy* AssemblyDocument::FindMotionStudyById(uint64_t id) const {
  for (const MotionStudy& s : m_motionStudies)
    if (s.id == id)
      return &s;
  return nullptr;
}

struct MotionResultCache {
  std::map<uint64_t, std::shared_ptr<const motion::Result>> byStudy;
};

std::shared_ptr<const motion::Result>
AssemblyDocument::MotionResult(uint64_t studyId) const {
  if (!m_motionResults)
    return nullptr;
  const auto it = m_motionResults->byStudy.find(studyId);
  return it == m_motionResults->byStudy.end() ? nullptr : it->second;
}

void AssemblyDocument::StoreMotionResult(
    uint64_t studyId, std::shared_ptr<const motion::Result> result) {
  if (!result) {
    if (m_motionResults)
      m_motionResults->byStudy.erase(studyId);
    return;
  }
  if (!m_motionResults)
    m_motionResults = std::make_shared<MotionResultCache>();
  m_motionResults->byStudy[studyId] = std::move(result);
}

std::vector<uint64_t> AssemblyDocument::MotionResultIds() const {
  std::vector<uint64_t> ids;
  if (m_motionResults)
    for (const auto& [id, result] : m_motionResults->byStudy)
      ids.push_back(id);
  return ids;
}

// ---- Configurations (C4) --------------------------------------------------

const Configuration* AssemblyDocument::FindConfiguration(uint64_t id) const {
  for (const Configuration& c : m_configurations)
    if (c.id == id)
      return &c;
  return nullptr;
}

Configuration* AssemblyDocument::FindConfiguration(uint64_t id) {
  for (Configuration& c : m_configurations)
    if (c.id == id)
      return &c;
  return nullptr;
}

Configuration& AssemblyDocument::AddConfiguration(const std::string& name) {
  Configuration c;
  c.id = m_nextId++;
  c.name =
      name.empty()
          ? ("Configuration " + std::to_string(m_configurations.size() + 1))
          : name;
  m_configurations.push_back(std::move(c));
  m_version++;
  return m_configurations.back();
}

bool AssemblyDocument::RemoveConfiguration(uint64_t id) {
  const auto it =
      std::find_if(m_configurations.begin(), m_configurations.end(),
                   [id](const Configuration& c) { return c.id == id; });
  if (it == m_configurations.end())
    return false;
  m_configurations.erase(it);
  if (m_activeConfiguration == id)
    m_activeConfiguration = 0;
  m_version++;
  return true;
}

void AssemblyDocument::RestoreConfiguration(Configuration cfg) {
  EnsureNextIdAtLeast(cfg.id + 1);
  m_configurations.push_back(std::move(cfg));
}

bool AssemblyDocument::SetActiveConfiguration(uint64_t id) {
  if (id != 0 && FindConfiguration(id) == nullptr)
    return false;
  m_activeConfiguration = id;
  m_version++; // renderers/solve resync against the new variant
  return true;
}

const Configuration* AssemblyDocument::ActiveConfig() const {
  return m_activeConfiguration == 0 ? nullptr
                                    : FindConfiguration(m_activeConfiguration);
}

bool AssemblyDocument::OccurrenceSuppressed(uint64_t occurrenceId) const {
  const Configuration* c = ActiveConfig();
  return c != nullptr && c->Suppresses(occurrenceId);
}

bool AssemblyDocument::MateSuppressed(uint64_t mateId) const {
  const Configuration* c = ActiveConfig();
  if (c == nullptr)
    return false;
  if (c->SuppressesMate(mateId))
    return true;
  for (const Mate& m : m_mates)
    if (m.id == mateId)
      return c->Suppresses(m.a.occurrenceId) || c->Suppresses(m.b.occurrenceId);
  return false;
}

bool AssemblyDocument::RelationSuppressed(uint64_t relationId) const {
  return RelationSuppressedIn(0, relationId);
}

const Configuration*
AssemblyDocument::ConfigurationFor(uint64_t configurationId) const {
  if (configurationId != 0)
    if (const Configuration* c = FindConfiguration(configurationId))
      return c;
  return ActiveConfig();
}

bool AssemblyDocument::MateSuppressedIn(uint64_t configurationId,
                                        uint64_t mateId) const {
  const Configuration* c = ConfigurationFor(configurationId);
  if (c == nullptr)
    return false;
  if (c->SuppressesMate(mateId))
    return true;
  for (const Mate& m : m_mates)
    if (m.id == mateId)
      return c->Suppresses(m.a.occurrenceId) || c->Suppresses(m.b.occurrenceId);
  return false;
}

bool AssemblyDocument::RelationSuppressedIn(uint64_t configurationId,
                                            uint64_t relationId) const {
  const Configuration* c = ConfigurationFor(configurationId);
  if (c == nullptr)
    return false;
  if (c->SuppressesRelation(relationId))
    return true;
  // A side named by a path (v129) is a mate of a sub-assembly: its id means
  // nothing here, so the question is whether the placement it is in is out.
  const auto sideOut = [&](uint64_t mate, const std::vector<uint64_t>& path) {
    return path.empty() ? MateSuppressedIn(configurationId, mate)
                        : c->Suppresses(path.front());
  };
  for (const Relation& r : m_relations)
    if (r.id == relationId) {
      // v171: a relation over several mates is out with ANY of them — an
      // equation missing a member would drive the rest wrong.
      if (r.HasTerms())
        return std::any_of(
            r.terms.begin(), r.terms.end(),
            [&](const RelationTerm& t) { return sideOut(t.mate, t.path); });
      return sideOut(r.mateA, r.mateAPath) || sideOut(r.mateB, r.mateBPath);
    }
  return false;
}

const MateOverride* AssemblyDocument::MateOverrideFor(uint64_t mateId) const {
  const Configuration* c = ActiveConfig();
  return c != nullptr ? c->OverrideForMate(mateId) : nullptr;
}

bool AssemblyDocument::OccurrenceSuppressedIn(uint64_t configurationId,
                                              uint64_t occurrenceId) const {
  if (configurationId == 0)
    return OccurrenceSuppressed(occurrenceId);
  const Configuration* c = FindConfiguration(configurationId);
  if (c == nullptr)
    return OccurrenceSuppressed(
        occurrenceId); // deleted: fall back, don't break
  return c->Suppresses(occurrenceId);
}

std::string MotionStudyDeflectionProblem(const MotionStudy& study) {
  const double d = study.clashDeflectionMm;
  if (d == 0.0)
    return {};
  if (!std::isfinite(d) || d < 0.0)
    return "clash_deflection_mm must be a positive number of millimetres "
           "(omit it, or pass null, to derive it from each body's size)";
  if (study.clashMode != "mesh")
    return "clash_deflection_mm sets the MESH check's tessellation, and "
           "clash_mode is '" +
           study.clashMode +
           "', which checks the B-Rep; use clash_mode mesh, or clear "
           "clash_deflection_mm with null";
  return {};
}
