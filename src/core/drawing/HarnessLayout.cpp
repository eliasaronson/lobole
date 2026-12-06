// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/drawing/HarnessLayout.h"

#include "core/Occurrence.h"
#include "core/Route.h"
#include "core/RouteSolve.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
#include <map>

namespace drawing::harness {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;
const char* const kDia = "\xC3\x98"; // Ø

std::string Fmt0(double v) {
  char b[32];
  std::snprintf(b, sizeof b, "%.0f", v);
  return b;
}
std::string Fmt1(double v) {
  char b[32];
  std::snprintf(b, sizeof b, "%.1f", v);
  return b;
}
std::string FmtG(double v) {
  char b[32];
  std::snprintf(b, sizeof b, "%g", v);
  return b;
}

glm::dvec2 Dir(double a) { return {std::cos(a), std::sin(a)}; }

std::string NameOr(const Route& r, uint64_t id) {
  const RouteNode* n = r.FindNode(id);
  return n != nullptr && !n->name.empty() ? n->name
                                          : "node " + std::to_string(id);
}

} // namespace

// ---- What the layout reads ---------------------------------------------

std::optional<Input> InputOf(const Route& r, std::string* why) {
  if (r.kind == RouteKind::Rigid) {
    *why = "route '" + r.name +
           "' is a rigid line: a harness drawing lays out a hose or a cable "
           "(a hard line's drawing is its bend table)";
    return std::nullopt;
  }
  if (!r.solved) {
    *why = "route '" + r.name + "' has no solved run" +
           (r.error.empty() ? std::string() : ": " + r.error);
    return std::nullopt;
  }
  std::string treeWhy;
  const auto tree = route::MakeTree(r, &treeWhy);
  if (!tree) {
    *why = "route '" + r.name + "' is not a tree: " + treeWhy;
    return std::nullopt;
  }
  Input in;
  in.title = r.name;
  for (const RouteNode& n : r.nodes)
    in.nodes.push_back({n.id, n.name, n.kind == RouteNodeKind::Stop});
  const route::Solved& s = *r.solved;
  for (const auto& [i, j] : tree->edges) {
    const uint64_t a = r.nodes[i].id, b = r.nodes[j].id;
    const route::Solved::Segment* seg = nullptr;
    for (const route::Solved::Segment& g : s.segments)
      if ((g.from == a && g.to == b) || (g.from == b && g.to == a))
        seg = &g;
    if (seg == nullptr) {
      *why = "route '" + r.name + "' has no solved length between " +
             NameOr(r, a) + " and " + NameOr(r, b) + ": solve it again";
      return std::nullopt;
    }
    in.segments.push_back({a, b, seg->lengthMm, seg->diameterMm});
  }
  for (const route::Solved::Branch& b : s.branches) {
    if (b.nodes.empty())
      continue;
    // As the route part names its bodies: one branch is the route, a
    // loom's are each the node it runs to.
    in.branches.push_back({b.nodes, s.branches.size() == 1
                                        ? r.name
                                        : "to " + NameOr(r, b.nodes.back())});
  }
  return in;
}

std::vector<uint64_t> Ends(const Input& in) {
  std::map<uint64_t, int> degree;
  for (const Input::Segment& s : in.segments) {
    degree[s.a]++;
    degree[s.b]++;
  }
  std::vector<uint64_t> out;
  for (const Input::Node& n : in.nodes)
    if (degree[n.id] == 1)
      out.push_back(n.id);
  return out;
}

std::string NodeLabel(const Input& in, uint64_t id) {
  for (const Input::Node& n : in.nodes)
    if (n.id == id && !n.name.empty())
      return "'" + n.name + "' (node " + std::to_string(id) + ")";
  return "node " + std::to_string(id);
}

std::optional<uint64_t> FindNode(const Input& in, const std::string& given) {
  for (const Input::Node& n : in.nodes)
    if (!n.name.empty() && n.name == given)
      return n.id;
  for (const Input::Node& n : in.nodes)
    if (std::to_string(n.id) == given)
      return n.id;
  return std::nullopt;
}

const Layout::Node* Layout::Find(uint64_t id) const {
  for (const Node& n : nodes)
    if (n.id == id)
      return &n;
  return nullptr;
}

// ---- The layout ----------------------------------------------------------

std::optional<Layout> Lay(const Input& in, uint64_t root, std::string* why) {
  const size_t N = in.nodes.size();
  std::map<uint64_t, size_t> index;
  for (size_t i = 0; i < N; i++)
    index[in.nodes[i].id] = i;
  // Per node, the segments touching it in the route's order: a breakout's
  // first two are its trunk.
  std::vector<std::vector<size_t>> touching(N);
  for (size_t k = 0; k < in.segments.size(); k++) {
    const auto a = index.find(in.segments[k].a);
    const auto b = index.find(in.segments[k].b);
    if (a == index.end() || b == index.end() || a->second == b->second) {
      *why = "segment " + std::to_string(k) + " does not join two nodes";
      return std::nullopt;
    }
    touching[a->second].push_back(k);
    touching[b->second].push_back(k);
  }
  const auto ends = [&] {
    std::string list;
    for (const uint64_t e : Ends(in))
      list += (list.empty() ? "" : ", ") + NodeLabel(in, e);
    return list;
  };
  const auto rootIt = index.find(root);
  if (rootIt == index.end()) {
    *why = "no node " + std::to_string(root) +
           " in this route; its ends: " + ends();
    return std::nullopt;
  }
  if (in.segments.size() + 1 != N) {
    *why = "the route's segments are not a tree";
    return std::nullopt;
  }
  if (touching[rootIt->second].size() != 1) {
    *why = NodeLabel(in, root) +
           " is not an end of the route, and a harness is laid out from one "
           "of its ends: " +
           ends();
    return std::nullopt;
  }
  const auto other = [&](size_t seg, size_t node) {
    const size_t a = index.at(in.segments[seg].a);
    return a == node ? index.at(in.segments[seg].b) : a;
  };
  // How many ends lie beyond `seg`, leaving `from`: a subtree's share of its
  // parent's wedge.
  std::vector<std::map<size_t, int>> endsBeyond(N);
  std::function<int(size_t, size_t)> beyond = [&](size_t seg,
                                                  size_t from) -> int {
    if (const auto it = endsBeyond[from].find(seg);
        it != endsBeyond[from].end())
      return it->second;
    // Walked as a chain while it is one, so a long run costs no depth.
    size_t prevSeg = seg, node = other(seg, from);
    while (touching[node].size() == 2) {
      const size_t next =
          touching[node][0] == prevSeg ? touching[node][1] : touching[node][0];
      node = other(next, node);
      prevSeg = next;
    }
    int count = 0;
    if (touching[node].size() == 1)
      count = 1;
    else
      for (const size_t s : touching[node])
        if (s != prevSeg)
          count += beyond(s, node);
    endsBeyond[from][seg] = count;
    return count;
  };

  Layout out;
  out.root = root;
  out.title = in.title;
  for (const Input::Node& n : in.nodes)
    out.nodes.push_back({n.id, n.name, glm::dvec2(0.0),
                         touching[index.at(n.id)].size(), n.stop, -1});
  std::vector<bool> seen(N, false);
  seen[rootIt->second] = true;
  size_t reached = 1;

  // One branch from `start` along `seg` in direction `angle`, inside the
  // wedge lo..hi; then the branches beyond its far end.
  std::function<void(size_t, size_t, int, double, double, double, bool)> walk =
      [&](size_t start, size_t seg, int parent, double angle, double lo,
          double hi, bool straight) {
        Layout::Branch br;
        br.parent = parent;
        br.angleRad = angle;
        br.coneLoRad = lo;
        br.coneHiRad = hi;
        br.straight = straight;
        br.nodes.push_back(in.nodes[start].id);
        br.a = out.nodes[start].at;
        const glm::dvec2 d = Dir(angle);
        const size_t me = out.branches.size();
        out.branches.push_back({}); // its slot, so children number after it
        size_t node = start;
        glm::dvec2 at = br.a;
        while (true) {
          const size_t next = other(seg, node);
          const Input::Segment& s = in.segments[seg];
          Layout::Segment ls;
          ls.from = in.nodes[node].id;
          ls.to = in.nodes[next].id;
          ls.a = at;
          at += d * s.lengthMm;
          ls.b = at;
          ls.lengthMm = s.lengthMm;
          ls.diameterMm = s.diameterMm;
          ls.branch = me;
          br.segments.push_back(out.segments.size());
          out.segments.push_back(ls);
          br.lengthMm += s.lengthMm;
          br.diameterMm = std::max(br.diameterMm, s.diameterMm);
          out.nodes[next].at = at;
          out.nodes[next].branch = static_cast<int>(me);
          br.nodes.push_back(in.nodes[next].id);
          if (!seen[next]) {
            seen[next] = true;
            reached++;
          }
          if (touching[next].size() != 2) {
            node = next;
            break;
          }
          seg =
              touching[next][0] == seg ? touching[next][1] : touching[next][0];
          node = next;
        }
        br.b = at;
        // The solve's name for it: the branch with the same two ends.
        for (const Input::NamedBranch& nb : in.branches)
          if (nb.nodes.size() >= 2 && ((nb.nodes.front() == br.nodes.front() &&
                                        nb.nodes.back() == br.nodes.back()) ||
                                       (nb.nodes.front() == br.nodes.back() &&
                                        nb.nodes.back() == br.nodes.front())))
            br.name = nb.name;
        out.branches[me] = br;
        if (touching[node].size() < 3)
          return; // an end
        // A breakout: the run goes on straight along its trunk -- the other
        // of the first two segments the route lists here, when it came in on
        // one of them; else the child with the most ends.
        std::vector<size_t> kids;
        for (const size_t s : touching[node])
          if (s != seg)
            kids.push_back(s);
        const std::vector<size_t>& t = touching[node];
        size_t straightSeg = kids.front();
        if (t[0] == seg)
          straightSeg = t[1];
        else if (t[1] == seg)
          straightSeg = t[0];
        else
          for (const size_t k : kids)
            if (beyond(k, node) > beyond(straightSeg, node))
              straightSeg = k;
        double total = 0.0;
        for (const size_t k : kids)
          total += beyond(k, node);
        const double u = (hi - lo) / total;
        // The straight one's share centred on the incoming direction (as far
        // as the wedge allows), the others on either side of it, each to the
        // side with the more room for it, sharing their side by their ends.
        const double ws = beyond(straightSeg, node);
        const double half = 0.5 * ws * u;
        double s0 = std::max(lo, angle - half), s1 = std::min(hi, angle + half);
        double wRight = 0.0, wLeft = 0.0;
        std::vector<size_t> right, left;
        for (const size_t k : kids) {
          if (k == straightSeg)
            continue;
          const double w = beyond(k, node);
          if ((s0 - lo) / (wRight + w) >= (hi - s1) / (wLeft + w)) {
            right.push_back(k);
            wRight += w;
          } else {
            left.push_back(k);
            wLeft += w;
          }
        }
        // A side nobody takes is the straight one's.
        if (right.empty())
          s0 = lo;
        if (left.empty())
          s1 = hi;
        // A direction strictly inside its wedge, as near `want` as that
        // allows: the margin is what keeps two wedges' runs apart.
        const auto inside = [](double want, double a, double b) {
          const double m = std::min(0.1 * (b - a), 5.0 * kDeg);
          return std::clamp(want, a + m, b - m);
        };
        struct Kid {
          size_t seg;
          double lo, hi, angle;
          bool straight;
        };
        std::map<size_t, Kid> placed;
        placed[straightSeg] = {straightSeg, s0, s1, inside(angle, s0, s1),
                               true};
        double edge = s0; // the right side grows down from the straight one
        for (const size_t k : right) {
          const double a = edge - (s0 - lo) * beyond(k, node) / wRight;
          placed[k] = {k, a, edge, inside(angle - kFanDeg * kDeg, a, edge),
                       false};
          edge = a;
        }
        edge = s1; // the left side up from it
        for (const size_t k : left) {
          const double b = edge + (hi - s1) * beyond(k, node) / wLeft;
          placed[k] = {k, edge, b, inside(angle + kFanDeg * kDeg, edge, b),
                       false};
          edge = b;
        }
        for (const size_t k : kids) { // in the route's order
          const Kid& kid = placed.at(k);
          walk(node, k, static_cast<int>(me), kid.angle, kid.lo, kid.hi,
               kid.straight);
        }
      };
  const double half = kRootHalfConeDeg * kDeg;
  walk(rootIt->second, touching[rootIt->second][0], -1, 0.0, -half, half, true);
  if (reached != N) {
    *why = "the route's segments do not reach every node";
    return std::nullopt;
  }
  out.lo = glm::dvec2(0.0);
  out.hi = glm::dvec2(0.0);
  for (const Layout::Node& n : out.nodes) {
    out.lo = glm::min(out.lo, n.at);
    out.hi = glm::max(out.hi, n.at);
  }
  return out;
}

// ---- What the sheet draws ------------------------------------------------

namespace {

struct Painter {
  SheetGraphics g;
  glm::dvec2 lo{1e300}, hi{-1e300};
  // What a word must not land on: every run, every box, every word placed
  // before it, each a convex polygon on the sheet.
  std::vector<std::vector<glm::dvec2>> taken;
  size_t runs = 0; // the first `runs` of `taken` are the runs

  void Grow(glm::dvec2 p) {
    lo = glm::min(lo, p);
    hi = glm::max(hi, p);
  }
  void Line(glm::dvec2 a, glm::dvec2 b, double w) {
    g.lines.push_back({a, b, w});
    Grow(a);
    Grow(b);
  }
  // A run: drawn, and taken as wide as it is drawn.
  void Run(glm::dvec2 a, glm::dvec2 b, double w) {
    Line(a, b, w);
    const glm::dvec2 d = b - a;
    const double len = glm::length(d);
    if (len <= 0.0)
      return;
    const glm::dvec2 n = glm::dvec2(-d.y, d.x) / len * (0.5 * w);
    taken.push_back({a - n, b - n, b + n, a + n});
    runs = taken.size();
  }
  // Whether convex polygons `A` and `B` overlap (separating axes).
  static bool Overlap(const std::vector<glm::dvec2>& A,
                      const std::vector<glm::dvec2>& B) {
    for (const auto* P : {&A, &B})
      for (size_t i = 0; i < P->size(); i++) {
        const glm::dvec2 e = (*P)[(i + 1) % P->size()] - (*P)[i];
        const glm::dvec2 ax(-e.y, e.x);
        if (glm::dot(ax, ax) < 1e-18)
          continue;
        double a0 = 1e300, a1 = -1e300, b0 = 1e300, b1 = -1e300;
        for (const glm::dvec2& q : A) {
          a0 = std::min(a0, glm::dot(ax, q));
          a1 = std::max(a1, glm::dot(ax, q));
        }
        for (const glm::dvec2& q : B) {
          b0 = std::min(b0, glm::dot(ax, q));
          b1 = std::max(b1, glm::dot(ax, q));
        }
        if (a1 <= b0 || b1 <= a0)
          return false;
      }
    return true;
  }
  // `crossRuns`: a leader may cross a run, as a drafting leader does, but
  // never words or a box.
  bool Free(const std::vector<glm::dvec2>& poly, bool crossRuns = false) const {
    for (size_t i = crossRuns ? runs : 0; i < taken.size(); i++)
      if (Overlap(poly, taken[i]))
        return false;
    return true;
  }
  // The box a line of words takes: baseline at `pos` (its start, or its
  // middle when `center`), turned by `angle`, a little padding round it.
  static std::vector<glm::dvec2> TextBox(const std::string& s, glm::dvec2 pos,
                                         double h, double angle, bool center) {
    const double w = TextWidthMM(s, h);
    const glm::dvec2 u = Dir(angle), v(-u.y, u.x);
    const double pad = 0.3;
    const double x0 = (center ? -0.5 * w : 0.0) - pad, x1 = x0 + w + 2 * pad;
    const double y0 = -0.3 * h - pad, y1 = h + pad;
    return {pos + u * x0 + v * y0, pos + u * x1 + v * y0, pos + u * x1 + v * y1,
            pos + u * x0 + v * y1};
  }
  void Text(const std::string& s, glm::dvec2 pos, double h, double angle,
            bool center = true) {
    g.texts.push_back({pos, s, center, h, angle});
    const auto box = TextBox(s, pos, h, angle, center);
    for (const glm::dvec2& q : box)
      Grow(q);
    taken.push_back(box);
  }
  // The words at the first of `places` where they land on nothing taken;
  // false (and nothing drawn) when none is free.
  bool TextAt(const std::string& s, const std::vector<glm::dvec2>& places,
              double h, double angle) {
    for (const glm::dvec2& pos : places)
      if (Free(TextBox(s, pos, h, angle, true))) {
        Text(s, pos, h, angle);
        return true;
      }
    return false;
  }
  void Dot(glm::dvec2 c, double r) {
    std::vector<glm::dvec2> poly;
    for (int i = 0; i < 20; i++)
      poly.push_back(c + Dir(2.0 * kPi * i / 20.0) * r);
    g.fills.push_back(poly);
    taken.push_back(poly);
    Grow(c - glm::dvec2(r));
    Grow(c + glm::dvec2(r));
  }
};

// A text direction that reads from the left: `a` turned by half a turn
// when it would read upside down.
double Readable(double a) {
  while (a > kPi)
    a -= 2.0 * kPi;
  while (a <= -kPi)
    a += 2.0 * kPi;
  if (a > 0.5 * kPi + 1e-9)
    a -= kPi;
  else if (a < -0.5 * kPi - 1e-9)
    a += kPi;
  return a;
}

constexpr double kLengthText = 2.5; // a segment's length
constexpr double kBranchText = 3.0; // a branch's name
constexpr double kEndText = 3.5;    // a connector's name
constexpr double kNodeText = 2.5;   // a breakout's name

// Where a line of words `h` high stands off a run `hw` half wide: its
// baseline above the run so its box clears it, or below it.
double Above(double hw, double h) { return hw + 0.3 * h + 0.3 + 0.4; }
double Below(double hw, double h) { return hw + h + 0.3 + 0.4; }

} // namespace

Drawn Draw(const Layout& L, glm::dvec2 position, double scale) {
  Painter p;
  const auto P = [&](glm::dvec2 m) { return position + scale * m; };
  const auto lineW = [&](double dia) {
    return std::clamp(dia * scale, 0.35, 2.5);
  };
  // The runs first: nothing written lands on one.
  for (const Layout::Branch& b : L.branches)
    p.Run(P(b.a), P(b.b), lineW(b.diameterMm));
  // Every direction a run leaves each node in.
  std::map<uint64_t, std::vector<double>> leaving;
  for (const Layout::Segment& s : L.segments) {
    const glm::dvec2 d = s.b - s.a;
    const double a = std::atan2(d.y, d.x);
    leaving[s.from].push_back(a);
    leaving[s.to].push_back(a + kPi);
  }
  // A tick across the run at a clip or a via mid-run, a clip's the longer;
  // a dot at a breakout.
  for (const Layout::Node& n : L.nodes) {
    const glm::dvec2 at = P(n.at);
    const std::vector<double>& dirs = leaving[n.id];
    if (n.degree == 2 && !dirs.empty()) {
      const glm::dvec2 d = Dir(dirs[0]), nrm(-d.y, d.x);
      const double half = n.stop ? 1.8 : 1.0;
      p.Line(at - nrm * half, at + nrm * half, 0.25);
    } else if (n.degree >= 3) {
      double widest = 0.0;
      for (const Layout::Segment& s : L.segments)
        if (s.from == n.id || s.to == n.id)
          widest = std::max(widest, lineW(s.diameterMm));
      p.Dot(at, std::max(1.0, 0.5 * widest + 0.4));
    }
  }
  // A connector at every end: a box with its name off the end of its run,
  // stood further out along it until it lands on nothing, a line to it.
  for (const Layout::Node& n : L.nodes) {
    const std::vector<double>& dirs = leaving[n.id];
    if (n.degree != 1 || dirs.empty())
      continue;
    const glm::dvec2 at = P(n.at);
    const glm::dvec2 d = -Dir(dirs[0]); // outward
    const std::string name =
        n.name.empty() ? "node " + std::to_string(n.id) : n.name;
    const double W = TextWidthMM(name, kEndText) + 4.0, H = 6.5;
    // How far along -d from its centre the box's edge is: the run meets
    // the box there.
    const double hx =
        std::min(std::abs(d.x) > 1e-9 ? 0.5 * W / std::abs(d.x) : 1e300,
                 std::abs(d.y) > 1e-9 ? 0.5 * H / std::abs(d.y) : 1e300);
    const auto boxAt = [&](double stand) {
      const glm::dvec2 c = at + d * (stand + hx);
      const glm::dvec2 b0 = c - glm::dvec2(0.5 * W, 0.5 * H);
      const glm::dvec2 b1 = c + glm::dvec2(0.5 * W, 0.5 * H);
      return std::vector<glm::dvec2>{b0, {b1.x, b0.y}, b1, {b0.x, b1.y}};
    };
    double stand = 1.5;
    for (int i = 0; i < 40 && !p.Free(boxAt(stand)); i++)
      stand += 2.0;
    const std::vector<glm::dvec2> box = boxAt(stand);
    p.Line(at, at + d * stand, 0.25);
    for (size_t i = 0; i < 4; i++)
      p.Line(box[i], box[(i + 1) % 4], 0.35);
    p.taken.push_back(box);
    const glm::dvec2 c = 0.5 * (box[0] + box[2]);
    p.g.texts.push_back(
        {{c.x, c.y - 0.36 * kEndText}, name, true, kEndText, 0.0});
  }
  // A breakout's name in a gap between its runs, the widest first.
  for (const Layout::Node& n : L.nodes) {
    if (n.degree < 3 || n.name.empty())
      continue;
    const glm::dvec2 at = P(n.at);
    double dotR = 1.0;
    for (const Layout::Segment& sg : L.segments)
      if (sg.from == n.id || sg.to == n.id)
        dotR = std::max(dotR, 0.5 * lineW(sg.diameterMm) + 0.4);
    std::vector<double> a = leaving[n.id];
    for (double& x : a)
      x = std::atan2(std::sin(x), std::cos(x));
    std::sort(a.begin(), a.end());
    std::vector<std::pair<double, double>> gaps; // {width, middle}
    for (size_t i = 0; i < a.size(); i++) {
      const double from = a[i];
      const double to = i + 1 < a.size() ? a[i + 1] : a[0] + 2.0 * kPi;
      gaps.emplace_back(to - from, 0.5 * (from + to));
    }
    std::stable_sort(
        gaps.begin(), gaps.end(),
        [](const auto& x, const auto& y) { return x.first > y.first; });
    // Near it first; then further out in each gap, with a leader to the
    // dot, so a crowded breakout keeps its name.
    const double w = TextWidthMM(n.name, kNodeText);
    bool named = false;
    for (const double more :
         {0.0, 3.0, 6.0, 10.0, 15.0, 22.0, 30.0, 40.0, 55.0}) {
      for (const auto& [width, mid] : gaps) {
        const glm::dvec2 g = Dir(mid);
        // Beyond the words' box in every direction: a leader stops short.
        const double half = std::abs(g.x) * (0.5 * w + 0.3) +
                            std::abs(g.y) * (0.5 * kNodeText + 1.0) + 0.3;
        const glm::dvec2 c = at + g * (2.5 + more + half);
        const glm::dvec2 base{c.x, c.y - 0.4 * kNodeText};
        if (more > 3.0) {
          // The leader must land on nothing either, up to the words.
          const glm::dvec2 from = at + g * (dotR + 0.5), to = c - g * half;
          const glm::dvec2 nn(-g.y * 0.1, g.x * 0.1);
          if (!p.Free({from - nn, to - nn, to + nn, from + nn}, true) ||
              !p.Free(Painter::TextBox(n.name, base, kNodeText, 0.0, true)))
            continue;
          p.Text(n.name, base, kNodeText, 0.0);
          p.Line(from, to, 0.18);
          named = true;
          break;
        }
        if (p.TextAt(n.name, {base}, kNodeText, 0.0)) {
          named = true;
          break;
        }
      }
      if (named)
        break;
    }
  }
  // Each branch's name and bundle over it (or under it, or further along),
  // then each segment's length under its run where it fits and lands on
  // nothing.
  for (const Layout::Branch& b : L.branches) {
    std::string label = b.name;
    if (b.diameterMm > 0.0)
      label +=
          (label.empty() ? "" : "  ") + std::string(kDia) + Fmt1(b.diameterMm);
    if (b.segments.size() > 1)
      label +=
          (label.empty() ? "" : "  ") + std::string("L ") + Fmt0(b.lengthMm);
    if (label.empty())
      continue;
    const double a = Readable(b.angleRad);
    const glm::dvec2 u = Dir(a), v(-u.y, u.x);
    const double hw = 0.5 * lineW(b.diameterMm);
    std::vector<glm::dvec2> places;
    for (const double t : {0.5, 0.35, 0.65, 0.2, 0.8}) {
      const glm::dvec2 at = P(b.a) + (P(b.b) - P(b.a)) * t;
      places.push_back(at + v * Above(hw, kBranchText));
      places.push_back(at - v * Below(hw, kBranchText));
    }
    p.TextAt(label, places, kBranchText, a);
  }
  for (const Layout::Branch& b : L.branches) {
    const double a = Readable(b.angleRad);
    const glm::dvec2 u = Dir(a), v(-u.y, u.x);
    const double hw = 0.5 * lineW(b.diameterMm);
    for (const size_t k : b.segments) {
      const Layout::Segment& s = L.segments[k];
      const std::string t = Fmt0(s.lengthMm);
      if (TextWidthMM(t, kLengthText) + 2.0 > s.lengthMm * scale)
        continue;
      const glm::dvec2 mid = 0.5 * (P(s.a) + P(s.b));
      p.TextAt(
          t,
          {mid - v * Below(hw, kLengthText), mid + v * Above(hw, kLengthText)},
          kLengthText, a);
    }
  }
  // The caption, under it all.
  if (p.lo.x <= p.hi.x) {
    const Layout::Node* root = L.Find(L.root);
    const std::string rootName = root == nullptr || root->name.empty()
                                     ? "node " + std::to_string(L.root)
                                     : root->name;
    const std::string caption =
        "HARNESS " + L.title + ", FLAT FROM " + rootName;
    const double cx = 0.5 * (p.lo.x + p.hi.x);
    p.Text(caption, {cx, p.lo.y - 6.0}, 3.5, 0.0);
  }
  Drawn out;
  out.graphics = std::move(p.g);
  out.lo = p.lo;
  out.hi = p.hi;
  return out;
}

bool FitIn(const Layout& layout, double scale, glm::dvec2 boxLo,
           glm::dvec2 boxHi, glm::dvec2& position) {
  // Words keep their size whatever the scale, so the drawing's extent at
  // this scale is measured, not scaled.
  const Drawn d = Draw(layout, glm::dvec2(0.0), scale);
  const glm::dvec2 size = d.hi - d.lo;
  if (size.x > boxHi.x - boxLo.x || size.y > boxHi.y - boxLo.y)
    return false;
  position = 0.5 * (boxLo + boxHi) - 0.5 * (d.lo + d.hi);
  return true;
}

// ---- The tables ----------------------------------------------------------

namespace {

bool LoomReady(const Route& r, std::string* why) {
  if (r.wires.empty()) {
    *why = "route '" + r.name + "' has no wires (set_route_wires)";
    return false;
  }
  if (!r.solved ||
      r.solved->wireRuns.size() != r.solved->section.wires.size()) {
    *why = "route '" + r.name + "' has no solved run" +
           (r.error.empty() ? std::string() : ": " + r.error);
    return false;
  }
  return true;
}

std::string Gauge(const route::ResolvedWire& w) {
  return w.gaugeMm2 ? FmtG(*w.gaugeMm2) : std::string(kDia) + FmtG(w.odMm);
}

} // namespace

std::string WireTableText(const Route& r, const std::string& caption,
                          std::string* why) {
  if (!LoomReady(r, why))
    return {};
  const route::Solved& s = *r.solved;
  std::string out;
  if (!caption.empty())
    out += caption + "\n";
  out += "WIRE\tFROM\tTO\tmm\xC2\xB2\tCOLOUR\tCUT mm\tPART NO.";
  for (size_t i = 0; i < s.section.wires.size(); i++) {
    const route::ResolvedWire& w = s.section.wires[i];
    out += "\n" + w.name + "\t" + NameOr(r, w.from) + "\t" + NameOr(r, w.to) +
           "\t" + Gauge(w) + "\t" + w.colour + "\t" +
           Fmt0(s.wireRuns[i].cutLengthMm) + "\t" + w.partNumber;
  }
  return out;
}

std::string SpoolTableText(const Route& r, const std::string& caption,
                           std::string* why) {
  if (!LoomReady(r, why))
    return {};
  const route::Solved& s = *r.solved;
  struct Spool {
    const route::ResolvedWire* wire = nullptr;
    int pieces = 0;
    double lengthMm = 0.0, massG = 0.0;
  };
  std::vector<Spool> spools;
  for (size_t i = 0; i < s.section.wires.size(); i++) {
    const route::ResolvedWire& w = s.section.wires[i];
    Spool* sp = nullptr;
    for (Spool& x : spools)
      if (x.wire->type == w.type && x.wire->gaugeMm2 == w.gaugeMm2 &&
          x.wire->odMm == w.odMm && x.wire->colour == w.colour &&
          x.wire->partNumber == w.partNumber)
        sp = &x;
    if (sp == nullptr) {
      spools.push_back({&w});
      sp = &spools.back();
    }
    const double L = s.wireRuns[i].cutLengthMm;
    sp->pieces++;
    sp->lengthMm += L;
    sp->massG += w.kgPerM * L; // kg/m * mm = g
  }
  std::string out;
  if (!caption.empty())
    out += caption + "\n";
  out += "SPOOL\tmm\xC2\xB2\tCOLOUR\tPART NO.\tPIECES\tLENGTH mm\tMASS g";
  for (const Spool& sp : spools)
    out += "\n" +
           (sp.wire->type.empty() ? std::string(kDia) + FmtG(sp.wire->odMm)
                                  : sp.wire->type) +
           "\t" + Gauge(*sp.wire) + "\t" + sp.wire->colour + "\t" +
           sp.wire->partNumber + "\t" + std::to_string(sp.pieces) + "\t" +
           Fmt0(sp.lengthMm) + "\t" + Fmt1(sp.massG);
  // The sleeve over every branch, weighed as the solve weighs it: its
  // kg/m at the size it was weighed at, by the bundle's diameter.
  if (!s.section.sleeve.empty()) {
    double length = 0.0, mass = 0.0, dLo = 1e300, dHi = 0.0;
    for (const route::Solved::Branch& b : s.branches) {
      length += b.lengthMm;
      if (s.section.sleeveOdMm > 0.0)
        mass += s.section.sleeveKgPerM * (b.diameterMm / s.section.sleeveOdMm) *
                b.lengthMm;
      dLo = std::min(dLo, b.diameterMm);
      dHi = std::max(dHi, b.diameterMm);
    }
    out += "\nSLEEVE " + s.section.sleeve + "\t\t\t" + s.section.sleeve + "\t" +
           std::to_string(s.branches.size()) + "\t" + Fmt0(length) + "\t" +
           Fmt1(mass);
    if (!s.branches.empty())
      out += "\nBUNDLE " + std::string(kDia) + Fmt1(dLo) +
             (dHi - dLo > 0.05 ? " TO " + Fmt1(dHi) : std::string()) +
             " mm, FILL " + FmtG(s.section.fill);
  }
  return out;
}

} // namespace drawing::harness
