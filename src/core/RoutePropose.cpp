// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/RoutePropose.h"

#include "core/MeshCollide.h"
#include "core/Parallel.h"

#include <fmt/format.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <queue>
#include <set>
#include <tuple>
#include <unordered_map>

namespace route {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kInf = std::numeric_limits<double>::infinity();

// The 26 headings of a cell graph.
struct Headings {
  std::array<glm::ivec3, 26> step;
  std::array<glm::dvec3, 26> unit;
  std::array<double, 26> cells;
  std::array<std::array<double, 26>, 26> angle;
  Headings() {
    size_t n = 0;
    for (int x = -1; x <= 1; x++)
      for (int y = -1; y <= 1; y++)
        for (int z = -1; z <= 1; z++)
          if (x != 0 || y != 0 || z != 0) {
            step[n] = {x, y, z};
            cells[n] = std::sqrt(static_cast<double>(x * x + y * y + z * z));
            unit[n] = glm::dvec3(x, y, z) / cells[n];
            n++;
          }
    for (size_t a = 0; a < 26; a++)
      for (size_t b = 0; b < 26; b++)
        angle[a][b] =
            std::acos(std::clamp(glm::dot(unit[a], unit[b]), -1.0, 1.0));
  }
};
const Headings& H() {
  static const Headings h;
  return h;
}

double AngleOf(const glm::dvec3& a, const glm::dvec3& b) {
  return std::acos(std::clamp(glm::dot(a, b), -1.0, 1.0));
}

// A place made dearer to pass: where a run stayed tight, or two contend.
struct Priced {
  glm::dvec3 at{0.0};
  double radiusMm = 0.0, price = 0.0;
};
// Another run a path would rather not come near: one it does not have to
// keep clear of (a later route yields), or one of the same proposal.
struct Shunned {
  std::shared_ptr<const TubeLine> line;
  Box box;
  double keepMm = 0.0; // centre to centre
  double price = 0.0;
};

// What a leg of a route asks of the space: the cells of a box, each cell's
// gap measured when first asked.
class Space {
public:
  Space(const Problem& p, const ProblemRoute& r,
        const std::vector<FieldLeaf>& tubes, const Box& box, double cell)
      : m_r(r), m_box(box), m_cell(cell), m_radius(0.5 * r.section.odMm),
        m_keep(*r.route.clearanceMm) {
    for (int k = 0; k < 3; k++)
      m_n[k] = std::max(
          1, static_cast<int>(std::ceil((box.hi[k] - box.lo[k]) / cell)));
    m_gap.assign(Count(), kUnknown);
    std::vector<FieldLeaf> all = p.bodies;
    all.insert(all.end(), tubes.begin(), tubes.end());
    const Field f(std::move(all));
    const std::vector<char> own = f.Own(r.route);
    // a stop's own part and a panel the run has an opening in are not
    // measured by the solve; the path goes through neither when it need not
    const Box within = box.Grown(Horizon() + m_radius);
    for (size_t i = 0; i < f.Leaves().size(); i++)
      if (f.Leaves()[i].box.Meets(within) &&
          !(f.Leaves()[i].tube && own[i] != 0))
        (own[i] == 0 ? m_hard : m_soft).push_back(f.Leaves()[i]);
  }

  static size_t CountFor(const Box& box, double cell) {
    size_t n = 1;
    for (int k = 0; k < 3; k++)
      n *= static_cast<size_t>(
          std::max(1.0, std::ceil((box.hi[k] - box.lo[k]) / cell)));
    return n;
  }
  size_t Count() const { return static_cast<size_t>(m_n[0]) * m_n[1] * m_n[2]; }
  double Cell() const { return m_cell; }
  double Horizon() const { return m_keep + 2.0 * m_cell; }
  bool In(const glm::ivec3& c) const {
    return c.x >= 0 && c.y >= 0 && c.z >= 0 && c.x < m_n[0] && c.y < m_n[1] &&
           c.z < m_n[2];
  }
  uint32_t Id(const glm::ivec3& c) const {
    return static_cast<uint32_t>(
        (static_cast<size_t>(c.z) * m_n[1] + c.y) * m_n[0] + c.x);
  }
  glm::ivec3 At(uint32_t id) const {
    const int x = static_cast<int>(id % m_n[0]);
    const int yz = static_cast<int>(id / m_n[0]);
    return {x, yz % m_n[1], yz / m_n[1]};
  }
  glm::ivec3 Of(const glm::dvec3& p) const {
    glm::ivec3 c(glm::floor((p - m_box.lo) / m_cell));
    return glm::clamp(c, glm::ivec3(0), m_n - 1);
  }
  glm::dvec3 Middle(const glm::ivec3& c) const {
    return m_box.lo + (glm::dvec3(c) + 0.5) * m_cell;
  }

  // The tube's gap at `q` to what it keeps clear of, less the clearance, no
  // further than two cells looked for. `body`, when given, what is nearest.
  double Slack(const glm::dvec3& q, std::string* body = nullptr) const {
    const FieldGap g = Block(q).hard.Gap(q, m_radius, Horizon(), {});
    if (body)
      *body = g.any ? g.body : std::string();
    return g.any ? std::min(g.gapMm - m_keep, 2.0 * m_cell) : 2.0 * m_cell;
  }
  // Slack, and no less room than touching in a part the run may be in: what
  // a path is drawn by.
  double Room(const glm::dvec3& q) const {
    double s = Slack(q);
    if (const Cells& b = Block(q); !b.soft.Leaves().empty())
      if (const FieldGap g = b.soft.Gap(q, m_radius, 2.0 * m_cell, {}); g.any)
        s = std::min(s, g.gapMm);
    return s;
  }
  // A cell's slack, kept.
  double SlackOf(uint32_t id) {
    float& v = m_gap[id];
    if (v == kUnknown) {
      const glm::dvec3 q = Middle(At(id));
      const Cells& b = Block(q);
      double s = Slack(q);
      // inside a part the run is not measured against: passable, dearer
      if (!b.soft.Leaves().empty()) {
        const FieldGap g = b.soft.Gap(q, m_radius, m_cell, {});
        if (g.any && g.gapMm < 0.0)
          s -= kOwn;
      }
      v = static_cast<float>(s);
    }
    return v;
  }
  // Whether a body stands between two places neither of which is in one.
  bool Crosses(const glm::dvec3& a, const glm::dvec3& b) const {
    for (const FieldLeaf& l : Block(0.5 * (a + b)).hard.Leaves())
      if (l.mesh && l.mesh->AnyHit(glm::dvec3(l.inverse * glm::dvec4(a, 1.0)),
                                   glm::dvec3(l.inverse * glm::dvec4(b, 1.0))))
        return true;
    return false;
  }
  double Radius() const { return m_radius; }
  double Keep() const { return m_keep; }
  // SlackOf less this: the place is in a part the run may be in.
  static constexpr double kOwn = 1e6;

private:
  static constexpr float kUnknown = 1e30f;
  static constexpr int kBlock = 8;
  struct Cells {
    Field hard, soft;
  };
  // The bodies near one block of cells, picked out once.
  const Cells& Block(const glm::dvec3& q) const {
    const glm::ivec3 b = Of(q) / kBlock;
    const uint32_t id = Id(b);
    const auto it = m_blocks.find(id);
    if (it != m_blocks.end())
      return it->second;
    Box box;
    box.Add(m_box.lo + glm::dvec3(b * kBlock) * m_cell);
    box.Add(m_box.lo + glm::dvec3((b + 1) * kBlock) * m_cell);
    // a place outside the grid is asked of the block at its edge
    const Box within = box.Grown(Horizon() + m_radius + 2.0 * m_cell);
    const auto pick = [&](const std::vector<FieldLeaf>& from) {
      std::vector<FieldLeaf> out;
      for (const FieldLeaf& l : from)
        if (l.box.Meets(within))
          out.push_back(l);
      return Field(std::move(out));
    };
    return m_blocks.emplace(id, Cells{pick(m_hard), pick(m_soft)})
        .first->second;
  }

  const ProblemRoute& m_r;
  Box m_box;
  double m_cell, m_radius, m_keep;
  glm::ivec3 m_n{1};
  std::vector<float> m_gap;
  std::vector<FieldLeaf> m_hard, m_soft;
  mutable std::unordered_map<uint32_t, Cells> m_blocks;
};

// Two consecutive stops: where the path starts and ends, which way, and how
// far round each the clearance is not measured.
struct Leg {
  size_t a = 0, b = 0; // into the route's stops
  glm::dvec3 p0{0.0}, d0{0.0}, p1{0.0}, d1{0.0};
  double free0 = 0.0, free1 = 0.0; // radius about the stops
  glm::dvec3 s0{0.0}, s1{0.0};     // the stops
  double turn0 = 0.0, turn1 = 0.0; // the angle a stop may turn, radians
};

struct Path {
  bool found = false;
  bool open = false; // no cell of it is closed
  std::vector<glm::dvec3> points;
  Proposal::Block block; // the worst closed place, when not open
  bool bounded = false;  // the state limit ended it
};

// The least cost from a cell to the goal with turns left out: what Search
// steers by. Worked out backwards from the goal, no further than asked
// (reverse resumable A*), each value final once given.
template <class Step> class ToGoal {
public:
  ToGoal(const Space& sp, uint32_t start, uint32_t goal, Step step)
      : m_sp(sp), m_start(sp.Middle(sp.At(start))), m_step(std::move(step)) {
    m_g.emplace(goal, 0.0);
    m_open.push({F(goal, 0.0), goal});
  }
  double Of(uint32_t id) {
    if (const auto it = m_done.find(id); it != m_done.end())
      return it->second;
    const Headings& h = H();
    while (!m_open.empty()) {
      const auto [f, c] = m_open.top();
      m_open.pop();
      if (m_done.count(c))
        continue;
      const double g = m_g.at(c);
      m_done.emplace(c, g);
      const glm::ivec3 at = m_sp.At(c);
      for (size_t d = 0; d < 26; d++) {
        const glm::ivec3 n = at + h.step[d];
        if (!m_sp.In(n))
          continue;
        const uint32_t k = m_sp.Id(n);
        if (m_done.count(k))
          continue;
        const double v = g + m_step(c, k, m_sp.Cell() * h.cells[d]);
        const auto [it, fresh] = m_g.try_emplace(k, v);
        if (!fresh && it->second <= v)
          continue;
        it->second = v;
        m_next.insert_or_assign(k, c);
        m_open.push({F(k, v), k});
      }
      if (c == id)
        return g;
    }
    return 0.0;
  }

  // The cells from one Of was asked of to the goal.
  std::vector<uint32_t> From(uint32_t id) const {
    std::vector<uint32_t> out{id};
    for (auto it = m_next.find(id); it != m_next.end();
         it = m_next.find(it->second))
      out.push_back(it->second);
    return out;
  }

private:
  double F(uint32_t id, double g) const {
    return g + glm::length(m_sp.Middle(m_sp.At(id)) - m_start);
  }
  const Space& m_sp;
  glm::dvec3 m_start;
  Step m_step;
  std::unordered_map<uint32_t, double> m_g, m_done;
  std::unordered_map<uint32_t, uint32_t> m_next;
  std::priority_queue<std::pair<double, uint32_t>,
                      std::vector<std::pair<double, uint32_t>>, std::greater<>>
      m_open;
};

// Shortest path over (cell, heading, steps since the last turn): a step
// costs its length, more where there is little room; a turn costs, more when
// it comes sooner after the last than the bend radius allows. A closed cell
// can be crossed at a price no open way reaches, so that where every way is
// closed the answer is the one least so, and names what closes it.
Path Search(Space& sp, const ProblemRoute& r, const Leg& leg,
            const std::vector<Priced>& priced,
            const std::vector<Shunned>& shunned, size_t maxStates,
            const std::atomic<bool>* cancel) {
  const Headings& h = H();
  const double cell = sp.Cell();
  const double bend = std::max(r.section.minBendRadiusMm, cell);
  const int kSince =
      std::clamp(static_cast<int>(std::ceil(0.785 * bend / cell)), 1, 6);
  constexpr double kClosed = 1000.0;
  const glm::ivec3 start = sp.Of(leg.p0), goal = sp.Of(leg.p1);
  const uint32_t goalId = sp.Id(goal);
  const double half = 0.87 * cell; // a cell's middle to its corner

  std::unordered_map<uint32_t, float> placeCost;
  // what a millimetre in this cell costs; at least 1
  const auto costOf = [&](uint32_t id) {
    const auto it = placeCost.find(id);
    if (it != placeCost.end())
      return static_cast<double>(it->second);
    const glm::dvec3 q = sp.Middle(sp.At(id));
    double s = sp.SlackOf(id);
    double c = 1.0;
    if (s < -0.5 * Space::kOwn) {
      s += Space::kOwn;
      c += 8.0;
    }
    const bool exempt = glm::length(q - leg.s0) <= leg.free0 + half ||
                        glm::length(q - leg.s1) <= leg.free1 + half;
    if (s >= 0.0)
      c += 0.5 * std::pow(std::max(0.0, 1.0 - s / (1.5 * cell)), 2.0);
    else if (exempt)
      c += 2.0;
    else if (s >= -half) // open somewhere in the cell, perhaps
      c += 1.0 + 6.0 * (-s / half);
    else
      c += kClosed * (1.0 + std::min(-s / (sp.Radius() + sp.Keep()), 4.0));
    for (const Priced& p : priced)
      if (const double d = glm::length(q - p.at); d < p.radiusMm)
        c += p.price * (1.0 - d / p.radiusMm);
    for (const Shunned& o : shunned) {
      const Box b = o.box.Grown(o.keepMm);
      if (glm::any(glm::lessThan(q, b.lo)) ||
          glm::any(glm::greaterThan(q, b.hi)))
        continue;
      const double d = o.line->Distance(q, o.keepMm + half);
      if (std::isfinite(d))
        c += o.price * std::min(1.0, (o.keepMm + half - d) / o.keepMm + 0.25);
    }
    placeCost.emplace(id, static_cast<float>(c));
    return c;
  };
  // From a cell to one beside it, `len` apart.
  const auto stepCost = [&](uint32_t a, uint32_t b, double len) {
    const double here = costOf(a), there = costOf(b);
    double g = 0.5 * (here + there) * len;
    // A sheet can stand between two cells that both have room.
    if (here < kClosed && there < kClosed) {
      const auto room = [&](uint32_t x) {
        double v = sp.SlackOf(x);
        if (v < -0.5 * Space::kOwn)
          v += Space::kOwn;
        return v + sp.Keep() + sp.Radius();
      };
      if (room(a) + room(b) < len &&
          sp.Crosses(sp.Middle(sp.At(a)), sp.Middle(sp.At(b))))
        g += kClosed * len;
    }
    return g;
  };
  const auto turnCost = [&](double angle, double sinceMm) {
    if (angle < 1e-6)
      return 0.0;
    const double need = bend * angle;
    const double lack = std::clamp(1.0 - sinceMm / need, 0.0, 1.0);
    return bend * angle * (0.35 + 3.0 * lack);
  };

  const glm::dvec3 end = sp.Middle(goal);
  ToGoal ahead(sp, sp.Id(start), goalId, stepCost);
  Path out;
  // The path through `cells`, and the worst closed place on it.
  const auto read = [&](const std::vector<uint32_t>& cells) {
    out.found = out.open = true;
    out.block.gapMm = kInf;
    const double need = sp.Keep();
    const auto closed = [&](const glm::dvec3& q, double slack) {
      out.open = false;
      if (slack + need < out.block.gapMm) {
        out.block.gapMm = slack + need;
        out.block.needMm = need;
        out.block.at = q;
        (void)sp.Slack(q, &out.block.body);
      }
    };
    out.points.push_back(leg.p0);
    for (size_t k = 0; k < cells.size(); k++) {
      const glm::dvec3 q = sp.Middle(sp.At(cells[k]));
      if (costOf(cells[k]) >= kClosed) {
        double s = sp.SlackOf(cells[k]);
        if (s < -0.5 * Space::kOwn)
          s += Space::kOwn;
        if (s < -half)
          closed(q, s);
      }
      if (k > 0) {
        const glm::dvec3 was = sp.Middle(sp.At(cells[k - 1]));
        if (sp.Crosses(was, q)) {
          const glm::dvec3 m = 0.5 * (was + q);
          closed(m, sp.Slack(m));
        }
      }
      if (k > 0 && k + 1 < cells.size())
        out.points.push_back(q);
    }
    out.points.push_back(leg.p1);
  };
  // Where every way is closed, turns do not matter: the least closed one is
  // the answer.
  (void)ahead.Of(sp.Id(start));
  read(ahead.From(sp.Id(start)));
  if (!out.open || (cancel != nullptr && cancel->load()))
    return out;
  out = {};

  struct State {
    uint32_t cell;
    uint8_t dir, since;
    bool done;
    uint32_t from;
    double g;
  };
  std::vector<State> states;
  std::unordered_map<uint64_t, uint32_t> index;
  const auto keyOf = [&](uint32_t c, size_t d, int s) {
    return (static_cast<uint64_t>(c) * 27 + d) * 8 + static_cast<uint64_t>(s);
  };
  using Open = std::tuple<double, uint32_t>; // f, the state's index
  std::priority_queue<Open, std::vector<Open>, std::greater<>> open;
  // (into a closed cell only the straight distance: asking what lies beyond
  // it would look through every wall)
  const auto left = [&](uint32_t c) {
    return costOf(c) < kClosed ? ahead.Of(c)
                               : glm::length(sp.Middle(sp.At(c)) - end);
  };
  const auto push = [&](uint32_t c, size_t d, int s, uint32_t from, double g) {
    const auto [it, fresh] =
        index.try_emplace(keyOf(c, d, s), static_cast<uint32_t>(states.size()));
    if (fresh)
      states.push_back({c, static_cast<uint8_t>(d), static_cast<uint8_t>(s),
                        false, from, g});
    else if (states[it->second].done || states[it->second].g <= g)
      return;
    states[it->second].from = from;
    states[it->second].g = g;
    open.push({g + left(c), it->second});
  };
  push(sp.Id(start), 26, 0, UINT32_MAX, 0.0);

  double bestEnd = kInf;
  uint32_t bestState = UINT32_MAX;
  size_t pops = 0;
  while (!open.empty()) {
    const auto [f, i] = open.top();
    open.pop();
    if (f >= bestEnd)
      break;
    if (states[i].done)
      continue;
    states[i].done = true;
    if ((++pops & 1023) == 0 && cancel != nullptr && cancel->load())
      return {};
    if (states.size() > maxStates) {
      out.bounded = true;
      break;
    }
    const State s = states[i];
    const double sinceMm = s.dir == 26 ? 0.25 * bend : (s.since + 1.0) * cell;
    if (s.cell == goalId) {
      const double turn =
          s.dir == 26
              ? 0.0
              : std::max(0.0, AngleOf(h.unit[s.dir], leg.d1) - leg.turn1);
      const double g = s.g + turnCost(turn, sinceMm);
      if (g < bestEnd) {
        bestEnd = g;
        bestState = i;
      }
      continue;
    }
    const glm::ivec3 c = sp.At(s.cell);
    for (size_t d = 0; d < 26; d++) {
      const double turn =
          s.dir == 26 ? std::max(0.0, AngleOf(leg.d0, h.unit[d]) - leg.turn0)
                      : h.angle[s.dir][d];
      if (turn > (s.dir == 26 ? 0.55 : 0.34) * kPi)
        continue;
      const glm::ivec3 n = c + h.step[d];
      if (!sp.In(n))
        continue;
      const uint32_t id = sp.Id(n);
      double g = s.g + stepCost(s.cell, id, cell * h.cells[d]);
      g += turnCost(turn, sinceMm);
      const bool turned = s.dir == 26 || d != s.dir;
      push(id, d, turned ? 0 : std::min<int>(s.since + 1, kSince), i, g);
    }
  }
  if (bestState == UINT32_MAX)
    return out;
  std::vector<uint32_t> cells;
  for (uint32_t i = bestState; i != UINT32_MAX; i = states[i].from)
    cells.push_back(states[i].cell);
  std::reverse(cells.begin(), cells.end());
  read(cells);
  return out;
}

// A cell path drawn as the hose would lie: its corners eased out over about a
// bend radius, held off what is near, at both ends along the leg's ways.
std::vector<glm::dvec3> Eased(const Space& sp, const ProblemRoute& r,
                              const Leg& leg,
                              const std::vector<glm::dvec3>& path) {
  double total = 0.0;
  for (size_t i = 1; i < path.size(); i++)
    total += glm::length(path[i] - path[i - 1]);
  const double step = std::max(0.5 * sp.Cell(), total / 400.0);
  const size_t n = static_cast<size_t>(std::ceil(total / step)) + 1;
  if (n < 7 || path.size() < 3)
    return path;
  std::vector<glm::dvec3> p;
  {
    size_t seg = 1;
    double done = 0.0;
    for (size_t i = 0; i < n; i++) {
      const double want = total * static_cast<double>(i) / (n - 1);
      while (seg + 1 < path.size() &&
             done + glm::length(path[seg] - path[seg - 1]) < want)
        done += glm::length(path[seg] - path[seg - 1]), seg++;
      const double len = glm::length(path[seg] - path[seg - 1]);
      const double t =
          len > 0.0 ? std::clamp((want - done) / len, 0.0, 1.0) : 0.0;
      p.push_back(path[seg - 1] + t * (path[seg] - path[seg - 1]));
    }
  }
  const double want = 0.1 * sp.Cell();
  const double probe = 0.25 * sp.Cell();
  const auto exempt = [&](const glm::dvec3& q) {
    return glm::length(q - leg.s0) < leg.free0 ||
           glm::length(q - leg.s1) < leg.free1;
  };
  // Bending spreads over m points in about m^4 / 16 turns; a bend radius is
  // what has to be eased.
  const double across = r.section.minBendRadiusMm / step;
  const int turns = std::clamp(
      static_cast<int>(across * across * across * across / 8.0), 200, 1200);
  std::vector<glm::dvec3> q = p;
  for (int t = 0; t < turns; t++) {
    double len = 0.0;
    for (size_t i = 1; i < n; i++)
      len += glm::length(p[i] - p[i - 1]);
    const double pitch = len / (n - 1);
    const double sway0 = leg.turn0 < 0.01 ? 1.0 : 0.0;
    const double sway1 = leg.turn1 < 0.01 ? 1.0 : 0.0;
    p[1] += sway0 * (p[0] + pitch * leg.d0 - p[1]);
    p[n - 2] += sway1 * (p[n - 1] - pitch * leg.d1 - p[n - 2]);
    q = p;
    for (size_t i = 1; i + 1 < n; i++) {
      const glm::dvec3 lap = p[i - 1] + p[i + 1] - 2.0 * p[i];
      glm::dvec3 to = 0.02 * lap;
      if (i >= 2 && i + 2 < n)
        to -= 0.06 * (p[i - 2] - 4.0 * p[i - 1] + 6.0 * p[i] - 4.0 * p[i + 1] +
                      p[i + 2]);
      q[i] = p[i] + to;
    }
    p = q;
    if (t % 4 == 3 || t + 1 == turns)
      for (size_t i = 2; i + 2 < n; i++) {
        if (exempt(p[i]))
          continue;
        const double room = sp.Room(p[i]);
        if (room >= want)
          continue;
        glm::dvec3 off(0.0);
        for (int a = 0; a < 3; a++) {
          glm::dvec3 e(0.0);
          e[a] = probe;
          off[a] = sp.Room(p[i] + e) - sp.Room(p[i] - e);
        }
        if (const double l = glm::length(off); l > 1e-9)
          p[i] += off / l * std::min(want - room, 0.5 * sp.Cell());
      }
  }
  return p;
}

double LineDistance(const glm::dvec3& p, const glm::dvec3& a,
                    const glm::dvec3& b) {
  const glm::dvec3 ab = b - a;
  const double l2 = glm::dot(ab, ab);
  const double t =
      l2 > 0.0 ? std::clamp(glm::dot(p - a, ab) / l2, 0.0, 1.0) : 0.0;
  return glm::length(p - (a + t * ab));
}

// The path's corners at a tolerance (Douglas and Peucker's), its ends left
// out.
std::vector<size_t> Corners(const std::vector<glm::dvec3>& p, double tol) {
  std::vector<size_t> out;
  const std::function<void(size_t, size_t)> split = [&](size_t a, size_t b) {
    size_t at = 0;
    double worst = tol;
    for (size_t i = a + 1; i < b; i++)
      if (const double d = LineDistance(p[i], p[a], p[b]); d > worst) {
        worst = d;
        at = i;
      }
    if (at == 0)
      return;
    split(a, at);
    out.push_back(at);
    split(at, b);
  };
  if (p.size() > 2)
    split(0, p.size() - 1);
  return out;
}

struct ViaAt {
  glm::dvec3 at{0.0};
  double radiusMm = 0.0;
  double s = 0.0; // along the leg's path, 0 to 1
};
using LegVias = std::vector<ViaAt>;

// How a run does between two stops.
struct LegScore {
  double violation = kInf; // 0: clear and round enough
  ProposedRun::Tight tight;
};
struct Judged {
  ProposedRun run;
  std::vector<LegScore> legs;
  double violation = kInf;
  double yields = 0.0; // of that, by coming near a path it gives way to
  double lengthMm = kInf;
  size_t vias = 0;
  bool Better(const Judged& o) const {
    const bool ok = violation <= 0.0, ook = o.violation <= 0.0;
    if (ok != ook)
      return ok;
    if (ok)
      return std::tuple(vias, lengthMm) < std::tuple(o.vias, o.lengthMm);
    return std::tuple(violation, vias, lengthMm) <
           std::tuple(o.violation, o.vias, o.lengthMm);
  }
};

// One route's search and its solves.
class Router {
public:
  Router(const Problem& p, size_t i, const ProposeLimits& limits,
         const std::atomic<bool>* cancel,
         std::chrono::steady_clock::time_point until)
      : m_p(p), m_i(i), m_r(p.routes[i]), m_limits(limits), m_cancel(cancel),
        m_until(until) {
    m_out.route = m_r.route.id;
    for (size_t k = 0; k < m_r.route.nodes.size(); k++) {
      m_nextId = std::max(m_nextId, m_r.route.nodes[k].id + 1);
      if (m_r.route.nodes[k].kind == RouteNodeKind::Stop)
        m_stops.push_back(k);
    }
    const double od = m_r.section.odMm;
    std::vector<glm::dvec3> dir(m_stops.size());
    const auto node = [&](size_t k) -> const ResolvedNode& {
      return m_r.res.nodes[m_stops[k]];
    };
    for (size_t k = 0; k < m_stops.size(); k++) {
      dir[k] = node(k).z;
      if (k + 1 == m_stops.size())
        dir[k] = -dir[k];
      else if (k > 0 && glm::dot(dir[k], node(k + 1).at - node(k - 1).at) < 0.0)
        dir[k] = -dir[k]; // a clip, in the sense the solve takes it
    }
    for (size_t k = 0; k + 1 < m_stops.size(); k++) {
      Leg l;
      l.a = k;
      l.b = k + 1;
      const ResolvedNode &a = node(k), &b = node(k + 1);
      const double sa = a.stubMm.value_or(1.5 * od),
                   sb = b.stubMm.value_or(1.5 * od);
      l.s0 = a.at;
      l.s1 = b.at;
      l.d0 = dir[k];
      l.d1 = dir[k + 1];
      l.p0 = a.at + (k == 0 ? sa * l.d0 : glm::dvec3(0.0));
      l.p1 = b.at - (k + 2 == m_stops.size() ? sb * l.d1 : glm::dvec3(0.0));
      l.free0 = sa + od;
      l.free1 = sb + od;
      l.turn0 = a.swivelDeg * kPi / 180.0;
      l.turn1 = b.swivelDeg * kPi / 180.0;
      m_legs.push_back(l);
      m_box.Add(l.p0);
      m_box.Add(l.p1);
      m_box.Add(l.s0);
      m_box.Add(l.s1);
    }
    m_box = m_box.Grown(SearchMarginMm(m_r));
    const double need = 0.5 * od + *m_r.route.clearanceMm;
    m_cell =
        std::clamp(m_r.section.minBendRadiusMm / 3.0, 0.5 * need, 1.0 * need);
    while (Space::CountFor(m_box, m_cell) > limits.cells)
      m_cell *= 1.1;
    m_out.cellMm = m_cell;
  }

  static double SearchMarginMm(const ProblemRoute& r) {
    Box b;
    for (const ResolvedNode& n : r.res.nodes)
      b.Add(n.at);
    return std::max(8.0 * r.section.minBendRadiusMm,
                    0.25 * glm::length(b.hi - b.lo));
  }

  // Whether the last search found a way between every two stops.
  bool Open() const {
    return std::all_of(m_paths.begin(), m_paths.end(),
                       [](const Path& p) { return p.open; });
  }
  double KeepMm() const { return *m_r.route.clearanceMm; }
  double Radius() const { return 0.5 * m_r.section.odMm; }
  const std::vector<Path>& Paths() const { return m_paths; }
  std::vector<Priced>& Prices() { return m_priced; }
  Proposal& Out() { return m_out; }
  bool Stopped() const { return !m_out.stopped.empty(); }
  bool Cancelled() const { return m_cancel != nullptr && m_cancel->load(); }

  // A path per leg, given the other runs to stay off.
  void FindPaths(const std::vector<Shunned>& shunned) {
    if (!m_space) {
      // the runs before it that are there already
      std::vector<Tube> before;
      std::vector<const Route*> all{&m_r.route};
      for (const Problem::Other& o : m_p.others)
        all.push_back(&o.route);
      bool later = false;
      for (const size_t k : SolveOrder(all)) {
        if (k == 0) {
          later = true;
          continue;
        }
        const Tube t = MakeTube(*all[k], m_p.others[k - 1].run);
        if (!later) {
          before.push_back(t);
          continue;
        }
        const double keep = std::max(KeepMm(), t.clearanceMm.value_or(0.0));
        for (size_t b = 0; b < t.lines.size(); b++)
          m_later.push_back({t.lines[b], t.boxes[b],
                             t.lines[b]->radiusMm + Radius() + keep, 2.0});
      }
      Reach reach;
      reach.boxes.push_back(m_box);
      uint64_t key = 0;
      m_tubes = TubeLeaves(m_r.route, m_r.res.nodes, SizeOf(m_r.section),
                           before, reach, &key);
      m_space = std::make_unique<Space>(m_p, m_r, m_tubes, m_box, m_cell);
    }
    std::vector<Shunned> off = m_later;
    off.insert(off.end(), shunned.begin(), shunned.end());
    for (const auto& [route, y] : m_yield)
      off.insert(off.end(), y.off.begin(), y.off.end());
    m_paths = SearchLegs(*m_space, off);
    // A gap a cell does not fit in may be there: where the way is closed,
    // it is looked for once more in cells half the size.
    if (!Open() && !m_finer && !Cancelled()) {
      m_finer = true;
      if (Space::CountFor(m_box, 0.5 * m_cell) <= m_limits.cells) {
        auto space =
            std::make_unique<Space>(m_p, m_r, m_tubes, m_box, 0.5 * m_cell);
        std::vector<Path> paths = SearchLegs(*space, off);
        const auto shut = [](const std::vector<Path>& v) {
          return std::count_if(v.begin(), v.end(),
                               [](const Path& p) { return !p.open; });
        };
        if (shut(paths) < shut(m_paths)) {
          m_paths = std::move(paths);
          m_space = std::move(space);
          m_cell *= 0.5;
          m_out.cellMm = m_cell;
        }
      }
    }
    m_eased.assign(m_legs.size(), {});
    for (size_t k = 0; k < m_legs.size(); k++)
      m_eased[k] = m_paths[k].open
                       ? Eased(*m_space, m_r, m_legs[k], m_paths[k].points)
                       : m_paths[k].points;
    for (const Path& p : m_paths)
      if (p.bounded)
        Stop("the search reached " + std::to_string(m_limits.states) +
             " places and headings between two stops");
  }

  struct Placed {
    Judged judged;
    std::vector<LegVias> pick;
  };
  // The best vias found for the paths as they are, against `solved` (the
  // proposal's routes solved so far).
  Placed Place(const std::vector<std::shared_ptr<const Solved>>& solved) {
    m_solved = &solved;
    std::vector<LegVias> pick(m_legs.size());
    Judged best = Judge(pick);
    const auto take = [&](const Judged& j, const std::vector<LegVias>& v) {
      if (!j.Better(best))
        return false;
      best = j;
      pick = v;
      return true;
    };
    std::map<size_t, Placed> byCount;
    // every leg at once by the same rule, then each leg its own best
    std::vector<std::vector<LegVias>> perLeg(m_legs.size());
    size_t most = 0;
    for (size_t k = 0; k < m_legs.size(); k++) {
      perLeg[k] = Candidates(k);
      most = std::max(most, perLeg[k].size());
    }
    if (best.violation > 0.0 && most > 0) {
      std::vector<std::vector<LegVias>> tries(most);
      for (size_t c = 0; c < most; c++)
        for (size_t k = 0; k < m_legs.size(); k++)
          tries[c].push_back(
              best.run.run && best.legs[k].violation <= 0.0 ? LegVias{}
              : perLeg[k].empty()
                  ? LegVias{}
                  : perLeg[k][std::min(c, perLeg[k].size() - 1)]);
      const std::vector<Judged> got = JudgeSome(tries);
      for (size_t c = 0; c < got.size(); c++)
        if (const auto it = byCount.find(got[c].vias);
            got[c].run.run &&
            (it == byCount.end() || got[c].Better(it->second.judged)))
          byCount.insert_or_assign(got[c].vias, Placed{got[c], tries[c]});
      std::vector<LegVias> mixed = pick;
      std::vector<double> least(m_legs.size(), kInf);
      std::vector<size_t> count(m_legs.size(), SIZE_MAX);
      if (best.run.run)
        for (size_t k = 0; k < m_legs.size(); k++) {
          least[k] = best.legs[k].violation;
          count[k] = 0;
        }
      for (size_t c = 0; c < got.size(); c++) {
        take(got[c], tries[c]);
        if (!got[c].run.run)
          continue;
        for (size_t k = 0; k < m_legs.size(); k++)
          if (std::tuple(got[c].legs[k].violation, tries[c][k].size()) <
              std::tuple(least[k], count[k])) {
            least[k] = got[c].legs[k].violation;
            count[k] = tries[c][k].size();
            mixed[k] = tries[c][k];
          }
      }
      if (m_legs.size() > 1)
        take(Judge(mixed), mixed);
    }
    // Moved and added to where it is still tight, from the best of each
    // number of vias: the way down from one can end short of clear where
    // another's does not.
    std::vector<Placed> starts{{best, pick}};
    for (const auto& [vias, p] : byCount)
      if (vias != best.vias && p.judged.run.run)
        starts.push_back(p);
    std::stable_sort(starts.begin() + 1, starts.end(),
                     [](const Placed& a, const Placed& b) {
                       return a.judged.violation < b.judged.violation;
                     });
    if (starts.size() > 3)
      starts.resize(3);
    for (Placed& from : starts) {
      if (best.violation <= 0.0 || !Open())
        break;
      Improve(from);
      take(from.judged, from.pick);
    }
    // As few as do the job: a via the run clears without goes. A share of
    // the solves is kept for it, so a long search does not end in a trail.
    m_pruning = true;
    while (best.violation <= 0.0 && best.vias > 0 && !Cancelled() && !m_late) {
      std::vector<std::vector<LegVias>> tries;
      for (size_t k = 0; k < m_legs.size(); k++)
        for (size_t v = 0; v < pick[k].size(); v++) {
          tries.push_back(pick);
          tries.back()[k].erase(tries.back()[k].begin() +
                                static_cast<std::ptrdiff_t>(v));
        }
      const std::vector<Judged> got = JudgeAll(tries);
      bool any = false;
      for (size_t c = 0; c < got.size(); c++)
        any = take(got[c], tries[c]) || any;
      if (!any)
        break;
    }
    m_pruning = false;
    return {std::move(best), std::move(pick)};
  }
  void Keep(Placed p) {
    m_last = std::move(p.judged);
    m_pick = std::move(p.pick);
  }
  // The run through its stops alone, kept: whether it is clear.
  bool Alone(const std::vector<std::shared_ptr<const Solved>>& solved) {
    m_solved = &solved;
    const std::vector<LegVias> none(m_legs.size());
    Keep({Judge(none), none});
    m_local = m_last;
    m_haveLocal = true;
    return m_last.violation <= 0.0;
  }
  // The vias it has, beside other runs than they were placed by: whether
  // they do as well.
  bool Holds(const std::vector<std::shared_ptr<const Solved>>& solved) {
    m_solved = &solved;
    Judged j = Judge(m_pick);
    if (j.violation > std::max(0.0, m_last.violation - 1e-9))
      return false;
    m_last = std::move(j);
    return true;
  }
  // The runs its own must leave room for, though the solve does not ask it:
  // where routes placed after it would run without it.
  void YieldTo(const ProblemRoute& r, std::shared_ptr<const Solved> run) {
    const Tube t = MakeTube(r.route, run);
    Yield y;
    y.route = &r;
    y.probes = BranchProbes(run->branches.front(), r.res.nodes);
    for (size_t l = 0; l < t.lines.size(); l++) {
      const double keep = std::max(KeepMm(), t.clearanceMm.value_or(0.0));
      y.off.push_back({t.lines[l], t.boxes[l],
                       t.lines[l]->radiusMm + Radius() + keep, 8.0});
      y.reach.boxes.push_back(t.boxes[l].Grown(keep + kClearanceHorizonMm));
    }
    m_yield.insert_or_assign(r.route.id, std::move(y));
    m_judged.clear();
  }

  const Judged& Last() const { return m_last; }
  const std::vector<LegVias>& Pick() const { return m_pick; }
  // The vias of the round kept, beside that round's other runs.
  void Restore(const std::vector<LegVias>& pick,
               const std::vector<std::shared_ptr<const Solved>>& solved) {
    m_solved = &solved;
    m_pick = pick;
    m_last = JudgeOne(pick);
  }

  // Where the last run stayed tight is dearer in the next search.
  void PriceTight() {
    for (const LegScore& s : m_last.legs)
      if (s.violation > 0.0 && std::isfinite(s.violation))
        m_priced.push_back({s.tight.at,
                            std::max(3.0 * m_cell, m_r.section.minBendRadiusMm),
                            4.0});
    if (!m_last.run.run)
      for (const Path& p : m_paths)
        if (p.points.size() > 2)
          m_priced.push_back(
              {p.points[p.points.size() / 2],
               std::max(4.0 * m_cell, 2.0 * m_r.section.minBendRadiusMm), 3.0});
  }

  void Finish() {
    m_out.local = m_local.run;
    m_out.best = m_last.run;
    const std::vector<RouteNode> nodes = NodesOf(m_pick);
    m_out.nodes = nodes;
    const ProblemRoute pr = With(nodes);
    for (const ResolvedNode& n : pr.res.nodes)
      m_out.at.push_back(n.at);
    if (m_last.run.run)
      m_out.crowds = Crowds(*m_last.run.run);
    m_out.solves = m_solves;
    m_out.status = "clear";
    if (!m_last.run.clear) {
      m_out.status = "tight";
      for (size_t k = 0; k < m_paths.size(); k++)
        if (m_paths[k].found && !m_paths[k].open &&
            !(m_last.run.run && m_last.legs[k].violation <= 0.0)) {
          Proposal::Block b = m_paths[k].block;
          b.from = m_r.route.nodes[m_stops[k]].id;
          b.to = m_r.route.nodes[m_stops[k + 1]].id;
          m_out.blocked.push_back(b);
          m_out.status = "no_path";
        }
    }
  }

private:
  // The others solved after it that `run` comes nearer than the two keep.
  std::vector<std::string> Crowds(const Solved& run) const {
    std::vector<const Route*> all{&m_r.route};
    for (const Problem::Other& o : m_p.others)
      all.push_back(&o.route);
    const std::vector<Probe> probes =
        BranchProbes(run.branches.front(), m_r.res.nodes);
    std::vector<std::string> out;
    bool later = false;
    for (const size_t k : SolveOrder(all)) {
      later = later || k == 0;
      if (k == 0 || !later || !all[k]->clearanceMm)
        continue; // one that states no clearance yields to nothing
      const auto names = [](const Route& a, const Route& b) {
        return std::find(a.bundledWith.begin(), a.bundledWith.end(), b.id) !=
               a.bundledWith.end();
      };
      if (names(m_r.route, *all[k]) || names(*all[k], m_r.route))
        continue;
      const Tube t = MakeTube(*all[k], m_p.others[k - 1].run);
      const double keep = std::max(KeepMm(), *all[k]->clearanceMm);
      bool close = false;
      for (const auto& l : t.lines)
        for (const Probe& q : probes)
          close =
              close ||
              (q.measured &&
               std::isfinite(l->Distance(q.p, keep + Radius() + l->radiusMm)));
      if (close)
        out.push_back(all[k]->name);
    }
    return out;
  }
  std::vector<Path> SearchLegs(Space& space, const std::vector<Shunned>& off) {
    std::vector<Path> out(m_legs.size());
    for (size_t k = 0; k < m_legs.size() && !Cancelled(); k++)
      out[k] = Search(space, m_r, m_legs[k], m_priced, off, m_limits.states,
                      m_cancel);
    return out;
  }
  void Stop(const std::string& why) {
    if (m_out.stopped.empty())
      m_out.stopped = why;
  }

  // Sets of vias worth trying along leg `k`'s path: its corners at falling
  // tolerances, and points spread evenly, each held and free to move.
  std::vector<LegVias> Candidates(size_t k) {
    std::vector<LegVias> out;
    if (k >= m_eased.size() || m_eased[k].size() < 3)
      return out;
    const std::vector<glm::dvec3>& p = m_eased[k];
    std::vector<double> s(p.size(), 0.0);
    for (size_t i = 1; i < p.size(); i++)
      s[i] = s[i - 1] + glm::length(p[i] - p[i - 1]);
    std::set<std::vector<size_t>> sets;
    for (const double t : {5.0, 3.5, 2.5, 1.8, 1.3, 0.9, 0.6, 0.3}) {
      const std::vector<size_t> c = Corners(p, t * m_cell);
      if (!c.empty() && c.size() <= static_cast<size_t>(m_limits.vias))
        sets.insert(c);
    }
    for (int n = 1; n <= std::min(4, m_limits.vias); n++) {
      std::vector<size_t> c;
      for (int i = 1; i <= n; i++) {
        const double want = s.back() * i / (n + 1);
        const size_t at = static_cast<size_t>(
            std::lower_bound(s.begin(), s.end(), want) - s.begin());
        if (at > 0 && at + 1 < p.size() && (c.empty() || at > c.back()))
          c.push_back(at);
      }
      if (!c.empty())
        sets.insert(c);
    }
    // the narrowest places, the narrowest first
    std::vector<std::pair<double, size_t>> narrow;
    std::vector<double> room(p.size(), kInf);
    for (size_t i = 1; i + 1 < p.size(); i++)
      room[i] = m_space->Slack(p[i]);
    for (size_t i = 1; i + 1 < p.size(); i++)
      if (room[i] < 0.75 * m_cell && room[i] <= room[i - 1] &&
          room[i] < room[i + 1])
        narrow.push_back({room[i], i});
    std::sort(narrow.begin(), narrow.end());
    for (size_t n = 1;
         n <= std::min(narrow.size(), static_cast<size_t>(m_limits.vias));
         n++) {
      std::vector<size_t> c;
      for (size_t i = 0; i < n; i++)
        c.push_back(narrow[i].second);
      std::sort(c.begin(), c.end());
      sets.insert(c);
    }
    std::vector<std::vector<size_t>> few(sets.begin(), sets.end());
    std::stable_sort(few.begin(), few.end(), [](const auto& a, const auto& b) {
      return a.size() < b.size();
    });
    // where the way is closed the solve is asked, not searched
    if (!m_paths[k].open)
      few.resize(1);
    for (const std::vector<size_t>& c : few)
      for (const int as : {0, 1, 2, 3}) {
        const bool soft = as % 2 == 1;
        LegVias v;
        for (const size_t i : c) {
          ViaAt a = as < 2 ? ViaAt{p[i]} : Centred(p[i]);
          a.s = s[i] / s.back();
          a.radiusMm = soft ? m_cell : 0.0;
          v.push_back(a);
        }
        out.push_back(std::move(v));
      }
    // A cable cut longer than its way bows out with the rest, and which way
    // is the via's to say: one about the path, off it all round.
    if (m_r.route.fixedLengthMm && m_paths[k].open)
      for (const double off : {0.4, 0.8})
        for (const double at : {0.5, 0.25, 0.375, 0.625, 0.75}) {
          const size_t i = static_cast<size_t>(at * (p.size() - 1));
          const glm::dvec3 along =
              glm::normalize(p[std::min(i + 1, p.size() - 1)] - p[i - 1]);
          const glm::dvec3 u = glm::normalize(
              glm::cross(along, std::abs(along.z) < 0.9 ? glm::dvec3(0, 0, 1)
                                                        : glm::dvec3(1, 0, 0)));
          const glm::dvec3 v = glm::cross(along, u);
          for (int w = 0; w < 8; w++) {
            const double a = 0.25 * kPi * w;
            const glm::dvec3 q = p[i] + off * m_r.section.minBendRadiusMm *
                                            (std::cos(a) * u + std::sin(a) * v);
            if (m_space->Room(q) >= 0.0)
              out.push_back({ViaAt{q, 0.0, at}});
          }
        }
    return out;
  }

  // The place within a cell of `q` with the most room, no more than wanted.
  ViaAt Centred(const glm::dvec3& q) const {
    const auto score = [&](const glm::dvec3& x) {
      return std::min(m_space->Slack(x), m_cell) - 0.05 * glm::length(x - q);
    };
    ViaAt best{q};
    double room = score(q);
    for (const double step : {0.25, 0.1, 0.04}) {
      const glm::dvec3 from = best.at;
      for (int x = -2; x <= 2; x++)
        for (int y = -2; y <= 2; y++)
          for (int z = -2; z <= 2; z++) {
            const glm::dvec3 o = from + glm::dvec3(x, y, z) * (step * m_cell);
            if (const double v = score(o); v > room + 1e-9) {
              room = v;
              best.at = o;
            }
          }
    }
    return best;
  }

  // Leg `k` of `pick` changed where its run is tight: a via put in there on
  // the path and on the run moved off, and the nearest via moved off.
  void Nudge(size_t k, const std::vector<LegVias>& pick,
             const ProposedRun::Tight& t,
             std::vector<std::vector<LegVias>>& tries) const {
    if (k >= m_eased.size() || m_eased[k].size() < 3)
      return; // its path is not searched for yet
    const std::vector<glm::dvec3>& p = m_eased[k];
    double total = 0.0, s = 0.0, at = 0.0, nearest = kInf;
    size_t onPath = 1;
    for (size_t i = 1; i < p.size(); i++)
      total += glm::length(p[i] - p[i - 1]);
    for (size_t i = 1; i + 1 < p.size(); i++) {
      s += glm::length(p[i] - p[i - 1]);
      if (const double d = glm::length(p[i] - t.at); d < nearest) {
        nearest = d;
        at = s / total;
        onPath = i;
      }
    }
    const auto put = [&](ViaAt v) {
      if (pick[k].size() >= static_cast<size_t>(m_limits.vias))
        return;
      for (const double rad : {0.0, m_cell}) {
        std::vector<LegVias> n = pick;
        v.radiusMm = rad;
        n[k].insert(std::upper_bound(n[k].begin(), n[k].end(), v,
                                     [](const ViaAt& a, const ViaAt& b) {
                                       return a.s < b.s;
                                     }),
                    v);
        tries.push_back(std::move(n));
      }
    };
    // a bend: each via moved, the larger steps first
    if (t.what == "bend_radius")
      for (const double f : {1.0, 2.0, 0.4, 0.15})
        for (size_t c = 0; c < pick[k].size(); c++)
          for (int a = 0; a < 3; a++)
            for (const double sign : {-1.0, 1.0}) {
              std::vector<LegVias> n = pick;
              n[k][c].at[a] += sign * f * m_cell;
              tries.push_back(std::move(n));
            }
    ViaAt v{p[onPath]};
    v.s = at;
    put(v);
    // off what it is near, by the direction in which the room grows
    glm::dvec3 off(0.0);
    const double step = 0.5 * m_cell;
    for (int a = 0; a < 3; a++) {
      glm::dvec3 e(0.0);
      e[a] = step;
      off[a] = m_space->Slack(t.at + e) - m_space->Slack(t.at - e);
    }
    if (glm::length(off) > 1e-9 && !t.body.empty()) {
      off = glm::normalize(off);
      const double lack = std::max(0.0, t.limitMm - t.valueMm);
      const double by = lack + 0.1 * m_cell;
      ViaAt w{t.at + off * by};
      w.s = at;
      put(w);
      if (!pick[k].empty()) {
        size_t c = 0;
        for (size_t i = 1; i < pick[k].size(); i++)
          if (std::abs(pick[k][i].s - at) < std::abs(pick[k][c].s - at))
            c = i;
        for (const double d : {1.2 * lack + 0.1, 1.5 * lack + 0.05 * m_cell, by,
                               2.0 * by, 4.0 * by}) {
          std::vector<LegVias> n = pick;
          n[k][c].at += off * d;
          tries.push_back(std::move(n));
        }
      }
    }
    if (!pick[k].empty()) {
      // the same vias, held or free
      for (const double rad : {0.0, 0.5 * m_cell, 2.0 * m_cell}) {
        std::vector<LegVias> n = pick;
        for (ViaAt& x : n[k])
          x.radiusMm = rad;
        tries.push_back(std::move(n));
      }
    }
  }

  // The route's nodes with `pick`'s vias, each on the part of the stop
  // nearer it along the leg, its point in that part's coordinates to a tenth
  // of a millimetre.
  std::vector<RouteNode> NodesOf(const std::vector<LegVias>& pick) const {
    std::vector<RouteNode> out;
    uint64_t id = m_nextId;
    const auto tenth = [](double v) { return std::round(v * 10.0) / 10.0; };
    for (size_t k = 0; k < m_stops.size(); k++) {
      out.push_back(m_r.route.nodes[m_stops[k]]);
      if (k >= pick.size())
        continue;
      for (const ViaAt& v : pick[k]) {
        const NodeHold& h = m_r.holds[m_stops[v.s <= 0.5 ? k : k + 1]];
        RouteNode n;
        n.id = id++;
        n.kind = RouteNodeKind::Via;
        n.at.occurrenceId = h.occurrence;
        n.at.innerPath = h.innerPath;
        const glm::dvec3 q = h.ToPart(v.at);
        n.pointMm = {tenth(q.x), tenth(q.y), tenth(q.z)};
        n.radiusMm = tenth(v.radiusMm);
        out.push_back(n);
      }
    }
    return out;
  }
  // The route through `nodes`, resolved.
  ProblemRoute With(const std::vector<RouteNode>& nodes) const {
    ProblemRoute r = m_r;
    r.route.nodes = nodes;
    r.res.nodes.clear();
    r.holds.clear();
    size_t stop = 0;
    for (const RouteNode& n : nodes) {
      if (n.kind == RouteNodeKind::Stop) {
        r.res.nodes.push_back(m_r.res.nodes[m_stops[stop]]);
        r.holds.push_back(m_r.holds[m_stops[stop]]);
        stop++;
        continue;
      }
      const NodeHold* h = nullptr;
      for (const NodeHold& x : m_r.holds)
        if (x.occurrence == n.at.occurrenceId && x.innerPath == n.at.innerPath)
          h = &x;
      ResolvedNode rn;
      rn.id = n.id;
      rn.label = "node " + std::to_string(n.id);
      rn.at = h->ToWorld(n.pointMm);
      rn.radiusMm = n.radiusMm;
      rn.frame = h->world;
      r.res.nodes.push_back(rn);
      r.holds.push_back(*h);
    }
    return r;
  }

  // A few steps of Nudge, each the best of its tries.
  void Improve(Placed& p) {
    for (int pass = 0; pass < 6 && p.judged.violation > 0.0 &&
                       p.judged.run.run && !Cancelled() && !Stopped();
         pass++) {
      std::vector<std::vector<LegVias>> tries;
      for (size_t k = 0; k < m_legs.size(); k++)
        if (p.judged.legs[k].violation > 0.0)
          Nudge(k, p.pick, p.judged.legs[k].tight, tries);
      const std::vector<Judged> got = JudgeSome(tries);
      bool any = false;
      for (size_t c = 0; c < got.size(); c++)
        if (got[c].Better(p.judged)) {
          p = Placed{got[c], tries[c]};
          any = true;
        }
      if (!any)
        break;
    }
  }

  Judged Judge(const std::vector<LegVias>& pick) {
    return JudgeAll({pick}).front();
  }
  std::vector<Judged>
  // In order, some at a time, no further once some of those are clear: one
  // not reached reads as one that does not build.
  JudgeSome(const std::vector<std::vector<LegVias>>& picks) {
    constexpr size_t kAtOnce = 8;
    std::vector<Judged> out;
    bool clear = false;
    for (size_t c = 0; c < picks.size() && !clear && !Cancelled();
         c += kAtOnce) {
      const auto from = picks.begin() + static_cast<std::ptrdiff_t>(c);
      const auto to = picks.begin() + static_cast<std::ptrdiff_t>(
                                          std::min(picks.size(), c + kAtOnce));
      for (Judged& j : JudgeAll({from, to})) {
        clear = clear || j.violation <= 0.0;
        out.push_back(std::move(j));
      }
    }
    out.resize(picks.size());
    return out;
  }
  std::vector<Judged> JudgeAll(const std::vector<std::vector<LegVias>>& picks) {
    if (m_judgedBy != *m_solved) {
      m_judged.clear();
      m_judgedBy = *m_solved;
    }
    // each set of vias solved once
    std::vector<Judged> out(picks.size());
    std::vector<std::vector<double>> keys;
    std::vector<size_t> ask;
    for (size_t c = 0; c < picks.size(); c++) {
      keys.push_back(KeyOf(picks[c]));
      if (m_judged.try_emplace(keys[c]).second)
        ask.push_back(c);
    }
    size_t n = ask.size();
    const size_t most =
        m_limits.solves - (m_pruning ? size_t{0} : m_limits.solves / 5);
    if (m_solves + n > most && m_haveLocal) {
      n = most > m_solves ? most - m_solves : 0;
      Stop("its " + std::to_string(m_limits.solves) + " solves are spent");
    }
    m_solves += n;
    std::atomic<bool> late{false};
    parallel::For(n, [&](size_t c) {
      if (Cancelled())
        return;
      if (m_haveLocal && std::chrono::steady_clock::now() > m_until) {
        late = true;
        return;
      }
      m_judged.at(keys[ask[c]]) = JudgeOne(picks[ask[c]]);
    });
    for (size_t c = 0; c < picks.size(); c++)
      out[c] = m_judged.at(keys[c]);
    m_late = m_late || late.load();
    if (late)
      Stop(fmt::format("its {:.3g} s are spent", m_limits.seconds));
    return out;
  }
  static std::vector<double> KeyOf(const std::vector<LegVias>& pick) {
    std::vector<double> k;
    for (const LegVias& l : pick) {
      k.push_back(static_cast<double>(l.size()));
      for (const ViaAt& v : l)
        k.insert(k.end(), {v.at.x, v.at.y, v.at.z, v.radiusMm});
    }
    return k;
  }
  Judged JudgeOne(const std::vector<LegVias>& pick) const {
    Judged j;
    for (const LegVias& v : pick)
      j.vias += v.size();
    const std::vector<RouteNode> nodes = NodesOf(pick);
    const ProblemRoute r = With(nodes);
    std::shared_ptr<const Field> field;
    j.run.run = SolveProblemRoute(m_p, r, m_i, *m_solved, &j.run.why, &field);
    j.legs.resize(m_legs.size());
    if (!j.run.run)
      return j;
    const Solved& s = *j.run.run;
    j.lengthMm = s.lengthMm;
    j.run.clear = true;
    for (const Check& c : s.checks)
      if (c.name == "clearance" || c.name == "route_clearance" ||
          c.name == "bend_radius") {
        if (c.status == "pass")
          continue;
        j.run.clear = false;
        j.run.tight.push_back(
            {c.name, {}, c.value, c.limit, c.where.value_or(glm::dvec3(0.0))});
      }
    // the same leg by leg, to say where
    const Solved::Branch& b = s.branches.front();
    std::vector<double> arc;
    const std::vector<Probe> probes = BranchProbes(b, r.res.nodes, &arc);
    const std::vector<char> own =
        field ? field->Own(r.route) : std::vector<char>{};
    size_t leg = 0;
    j.violation = 0.0;
    const double keep = KeepMm(), bend = m_r.section.minBendRadiusMm;
    for (size_t k = 0; k + 1 < nodes.size();) {
      size_t e = k + 1;
      while (nodes[e].kind != RouteNodeKind::Stop)
        e++;
      LegScore& ls = j.legs[leg];
      ls.violation = 0.0;
      double minR = kInf;
      for (size_t q = k; q < e; q++)
        if (s.segments[q].minRadiusMm > 0.0 &&
            s.segments[q].minRadiusMm < minR) {
          minR = s.segments[q].minRadiusMm;
          if (minR + 1e-6 < bend)
            ls.tight = {"bend_radius",
                        {},
                        minR,
                        bend,
                        s.segments[q].tightestAt.value_or(b.samples.front())};
        }
      if (minR + 1e-6 < bend)
        ls.violation = (bend - minR) / bend;
      if (field) {
        std::vector<Probe> part;
        for (size_t q = 0; q < probes.size(); q++)
          if (arc[q] >= b.nodeS[k] && arc[q] <= b.nodeS[e])
            part.push_back(probes[q]);
        const FieldGap g = field->Least(part, keep, own);
        if (g.any && g.gapMm + 1e-9 < keep) {
          const double v = (keep - g.gapMm) / (Radius() + keep);
          if (v >= ls.violation) {
            const FieldLeaf& l = field->Leaves()[g.leaf];
            ls.tight = {l.tube ? "route_clearance" : "clearance", g.body,
                        g.gapMm, keep, g.at};
          }
          ls.violation += v;
        }
      }
      j.violation += ls.violation;
      leg++;
      k = e;
    }
    // The leg a place on the run is on.
    const auto legAt = [&](const glm::dvec3& at) {
      size_t on = 0, nearest = 0;
      double d = kInf;
      for (size_t q = 0; q < probes.size(); q++)
        if (const double x = glm::length(probes[q].p - at); x < d) {
          d = x;
          nearest = q;
        }
      for (size_t k = 1, l = 0; k + 1 < nodes.size() && !probes.empty(); k++)
        if (nodes[k].kind == RouteNodeKind::Stop && arc[nearest] > b.nodeS[k])
          on = ++l;
      return on;
    };
    // The check looks closer than the probes do: a place only it found goes
    // to the leg it is on.
    for (ProposedRun::Tight& t : j.run.tight) {
      if (field && t.what != "bend_radius")
        t.body = field->Gap(t.at, Radius(), t.limitMm + 1.0, own).body;
      LegScore& ls = j.legs[legAt(t.at)];
      if (ls.violation > 0.0)
        continue;
      ls.tight = t;
      ls.violation = std::max(1e-6, std::abs(t.limitMm - t.valueMm) /
                                        std::max(t.limitMm, Radius()));
      j.violation += ls.violation;
    }
    for (const auto& [route, y] : m_yield) {
      uint64_t key = 0;
      const Field me(TubeLeaves(y.route->route, y.route->res.nodes,
                                SizeOf(y.route->section),
                                {MakeTube(r.route, j.run.run)}, y.reach, &key));
      const double keep = *y.route->route.clearanceMm;
      const FieldGap g = me.Least(y.probes, keep, me.Own(y.route->route));
      if (!g.any || g.gapMm + 1e-9 >= keep)
        continue;
      LegScore& ls = j.legs[legAt(g.at)];
      const double v = (keep - g.gapMm) / (Radius() + keep);
      if (ls.violation <= 0.0)
        ls.tight = {"yield", "route '" + y.route->route.name + "'", g.gapMm,
                    keep, g.at};
      ls.violation += v;
      j.violation += v;
      j.yields += v;
    }
    if (!j.run.clear && j.violation - j.yields <= 0.0)
      j.violation += 1e-3;
    if (j.run.clear)
      j.violation = j.yields;
    return j;
  }

  const Problem& m_p;
  size_t m_i;
  const ProblemRoute& m_r;
  const ProposeLimits& m_limits;
  const std::atomic<bool>* m_cancel;
  std::chrono::steady_clock::time_point m_until;
  uint64_t m_nextId = 1;
  std::vector<size_t> m_stops; // into the route's nodes
  std::vector<Leg> m_legs;
  Box m_box;
  double m_cell = 0.0;
  std::unique_ptr<Space> m_space;
  std::vector<FieldLeaf> m_tubes; // the runs there before it
  bool m_finer = false;           // cells half the size were tried
  std::vector<Shunned> m_later;
  struct Yield {
    std::vector<Shunned> off; // for the search
    // for the run: the other's, which asks how near this one comes as its
    // own solve will
    const ProblemRoute* route = nullptr;
    std::vector<Probe> probes;
    Reach reach;
  };
  std::map<uint64_t, Yield> m_yield;
  std::vector<Priced> m_priced;
  std::vector<Path> m_paths;
  std::vector<std::vector<glm::dvec3>> m_eased; // the paths, Eased
  const std::vector<std::shared_ptr<const Solved>>* m_solved = nullptr;
  Judged m_local, m_last;
  bool m_haveLocal = false;
  std::vector<LegVias> m_pick;
  // The runs judged, by their vias, beside the runs they were judged by.
  std::map<std::vector<double>, Judged> m_judged;
  std::vector<std::shared_ptr<const Solved>> m_judgedBy;
  size_t m_solves = 0;
  bool m_pruning = false, m_late = false;
  Proposal m_out;
};

// Where two of a proposal's paths come nearer than the pair keeps: the
// middle of each place, along `a`.
std::vector<glm::dvec3> Contended(const Router& a, const Router& b) {
  const double keep =
      a.Radius() + b.Radius() + std::max(a.KeepMm(), b.KeepMm());
  std::vector<glm::dvec3> out;
  std::vector<TubeLine> lines;
  for (const Path& p : b.Paths())
    if (p.points.size() > 1)
      lines.emplace_back(p.points, 0.0, 0.0, 0.0);
  for (const Path& p : a.Paths()) {
    glm::dvec3 sum(0.0);
    size_t n = 0;
    const auto flush = [&] {
      if (n > 0)
        out.push_back(sum / static_cast<double>(n));
      sum = glm::dvec3(0.0);
      n = 0;
    };
    for (const glm::dvec3& q : p.points) {
      bool close = false;
      for (const TubeLine& l : lines)
        close = close || std::isfinite(l.Distance(q, keep));
      if (!close) {
        flush();
        continue;
      }
      sum += q;
      n++;
    }
    flush();
  }
  return out;
}

} // namespace

std::string ProposeRefusal(const Route& r) {
  if (r.kind == RouteKind::Rigid)
    return "'" + r.name +
           "' is a hard line: its bends are where its via points are, and no "
           "path is proposed for one (a hose or a cable)";
  if (r.mirrorOf)
    return "'" + r.name + "' is the other hand of route " +
           std::to_string(r.mirrorOf->route) +
           ", whose path it takes: propose that one's";
  if (!r.segments.empty())
    return "'" + r.name +
           "' states `segments`: a path is proposed for a run from end to "
           "end, and where a loom branches is not chosen here";
  if (!r.clearanceMm)
    return "'" + r.name +
           "' states no `clearance_mm`: there is nothing for a path to keep "
           "(set_route {clearance_mm})";
  size_t stops = 0;
  for (const RouteNode& n : r.nodes)
    stops += n.kind == RouteNodeKind::Stop ? 1 : 0;
  if (r.nodes.empty() || r.nodes.front().kind != RouteNodeKind::Stop ||
      r.nodes.back().kind != RouteNodeKind::Stop || stops < 2)
    return "'" + r.name +
           "' does not run from a stop to a stop: a path is proposed between "
           "stops";
  return {};
}

double ProposeMarginMm(const ProblemRoute& r) {
  // what a run at the search box's edge reads: Solved::reads' reach, and as
  // much again as it may bulge
  return Router::SearchMarginMm(r) + 4.0 * r.section.minBendRadiusMm +
         *r.route.clearanceMm + 0.5 * r.section.odMm + kClearanceHorizonMm;
}

std::vector<Proposal> ProposePaths(const Problem& p,
                                   const ProposeLimits& limits,
                                   const std::atomic<bool>* cancel,
                                   std::atomic<double>* fraction) {
  const auto cancelled = [&] { return cancel != nullptr && cancel->load(); };
  const auto until = std::chrono::steady_clock::now() +
                     std::chrono::milliseconds(static_cast<int64_t>(
                         std::min(limits.seconds, 1e6) * 1e3));
  std::vector<Router> routers;
  routers.reserve(p.routes.size());
  for (size_t i = 0; i < p.routes.size(); i++)
    routers.emplace_back(p, i, limits, cancel, until);
  const size_t n = routers.size();
  std::vector<const Route*> list;
  for (const ProblemRoute& r : p.routes)
    list.push_back(&r.route);
  const std::vector<size_t> order = SolveOrder(list);

  // Two bundled may lie together: no place is contended between them.
  const auto together = [&](size_t a, size_t b) {
    const auto names = [&](size_t x, size_t y) {
      const std::vector<uint64_t>& with = p.routes[x].route.bundledWith;
      return std::find(with.begin(), with.end(), p.routes[y].route.id) !=
             with.end();
    };
    return names(a, b) || names(b, a);
  };
  // The whole set as last kept.
  std::vector<std::vector<LegVias>> kept(n);
  double keptViolation = kInf;
  size_t keptVias = 0;
  std::vector<std::shared_ptr<const Solved>> keptRuns(n);
  // Whose path is searched this round: at first those whose solve alone is
  // not clear.
  std::vector<char> again(n, 0);
  {
    std::vector<std::shared_ptr<const Solved>> solved(n);
    for (const size_t i : order) {
      again[i] = routers[i].Alone(solved) ? 0 : 1;
      solved[i] = routers[i].Last().run.run;
    }
  }
  for (int round = 0; round < limits.rounds && !cancelled(); round++) {
    // Each its own path, then those that contend for a place, priced there,
    // a few times.
    const auto shunned = [&](size_t i, double price) {
      std::vector<Shunned> out;
      for (size_t k = 0; k < n; k++)
        if (k != i && !together(i, k) && routers[k].Paths().empty() &&
            routers[k].Last().run.run) {
          // clear by its stops alone, it stands where it is
          const Tube t = MakeTube(p.routes[k].route, routers[k].Last().run.run);
          for (size_t b = 0; b < t.lines.size(); b++)
            out.push_back(
                {t.lines[b], t.boxes[b],
                 routers[i].Radius() + t.lines[b]->radiusMm +
                     std::max(routers[i].KeepMm(), routers[k].KeepMm()),
                 8.0});
        } else if (k != i && price > 0.0 && !together(i, k))
          for (const Path& path : routers[k].Paths())
            if (path.points.size() > 1) {
              auto line = std::make_shared<const TubeLine>(
                  path.points, routers[k].Radius(), 0.0, 0.0);
              Box b;
              for (const glm::dvec3& q : path.points)
                b.Add(q);
              out.push_back(
                  {std::move(line), b,
                   routers[i].Radius() + routers[k].Radius() +
                       std::max(routers[i].KeepMm(), routers[k].KeepMm()),
                   price});
            }
      return out;
    };
    std::vector<size_t> now;
    for (size_t i = 0; i < n; i++)
      if (again[i])
        now.push_back(i);
    std::vector<std::vector<Shunned>> off(n);
    for (const size_t i : now)
      off[i] = shunned(i, 3.0 * round);
    parallel::For(
        now.size(), [&](size_t k) { routers[now[k]].FindPaths(off[now[k]]); },
        4);
    double price = 4.0;
    for (int turn = 0; turn < 4 && n > 1 && !cancelled(); turn++) {
      std::set<size_t> move;
      for (size_t a = 0; a < n; a++)
        for (size_t b = a + 1; b < n; b++)
          if (!together(order[a], order[b]))
            for (const glm::dvec3& q :
                 Contended(routers[order[a]], routers[order[b]])) {
              const double reach = 2.0 * (routers[order[a]].Radius() +
                                          routers[order[b]].Radius() +
                                          std::max(routers[order[a]].KeepMm(),
                                                   routers[order[b]].KeepMm()));
              for (const size_t x : {order[a], order[b]}) {
                routers[x].Prices().push_back({q, reach, 1.0});
                move.insert(x);
              }
            }
      if (move.empty())
        break;
      for (const size_t i : order)
        if (move.count(i))
          routers[i].FindPaths(shunned(i, price));
      price *= 2.0;
    }
    if (cancelled())
      return {};
    // The solves, each route against those before it.
    std::vector<std::shared_ptr<const Solved>> solved(n);
    double violation = 0.0;
    size_t vias = 0;
    std::vector<std::vector<LegVias>> picks(n);
    for (size_t o = 0; o < n && !cancelled(); o++) {
      const size_t i = order[o];
      if (again[i] || !routers[i].Holds(solved))
        routers[i].Keep(routers[i].Place(solved));
      const Judged& j = routers[i].Last();
      solved[i] = j.run.run;
      violation += j.violation - j.yields;
      vias += j.vias;
      picks[i] = routers[i].Pick();
      if (fraction)
        fraction->store((round + static_cast<double>(o + 1) / n) /
                        limits.rounds);
    }
    if (cancelled())
      return {};
    if (std::tuple(violation, vias) < std::tuple(keptViolation, keptVias) ||
        round == 0) {
      keptViolation = violation;
      keptVias = vias;
      kept = picks;
      keptRuns = solved;
    }
    bool stopped = false;
    for (const Router& r : routers)
      stopped = stopped || r.Stopped();
    if (keptViolation <= 0.0 || stopped)
      break;
    std::fill(again.begin(), again.end(), 0);
    for (size_t o = 0; o < n && round + 1 < limits.rounds; o++) {
      const size_t i = order[o];
      if (routers[i].Last().violation - routers[i].Last().yields <= 0.0 ||
          !routers[i].Open())
        continue;
      // Those placed before it that stand by where it is tight: were it
      // better off without them, they leave room for the run it would have.
      std::vector<size_t> by;
      std::vector<std::shared_ptr<const Solved>> without = solved;
      for (size_t x = 0; x < n; x++) {
        if (x < o) {
          const size_t k = order[x];
          if (!solved[k])
            continue;
          const double reach =
              routers[i].Radius() + routers[k].Radius() +
              2.0 * std::max(routers[i].KeepMm(), routers[k].KeepMm());
          bool close = false;
          for (const LegScore& s : routers[i].Last().legs)
            if (s.violation > 0.0)
              for (const auto& l : MakeTube(p.routes[k].route, solved[k]).lines)
                close = close || std::isfinite(l->Distance(s.tight.at, reach));
          if (close) {
            by.push_back(k);
            without[k] = nullptr;
          }
        } else {
          without[order[x]] = nullptr;
        }
      }
      bool gave = false;
      if (!by.empty() && !cancelled()) {
        const Router::Placed ideal = routers[i].Place(without);
        if (ideal.judged.run.run &&
            ideal.judged.violation < routers[i].Last().violation) {
          for (const size_t k : by)
            routers[k].YieldTo(p.routes[i], ideal.judged.run.run);
          for (const size_t k : by)
            again[k] = 1;
          gave = true;
        }
      }
      again[i] = 1;
      if (!gave)
        routers[i].PriceTight();
    }
    if (std::find(again.begin(), again.end(), 1) == again.end())
      break;
  }
  if (cancelled())
    return {};
  std::vector<Proposal> out;
  for (size_t i = 0; i < n; i++) {
    routers[i].Restore(kept[i], keptRuns);
    routers[i].Finish();
    out.push_back(std::move(routers[i].Out()));
  }
  return out;
}

} // namespace route
