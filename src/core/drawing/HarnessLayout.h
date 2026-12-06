// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// The flattened harness drawing (docs/drawings/README.md#harness-views): a
// hose's or a cable's tree laid out flat on the sheet at true length from a
// picked root, the way a harness board is drawn. GUI-free and pure: it reads
// a route's tree and the lengths its solve measured, and returns where every
// node lands and the sheet graphics that draw it.
//
// The layout is in BRANCHES -- the chains between an end and a breakout --
// each drawn straight, so every segment of it keeps its length and its
// clips stand along it at their true distances. The root's branch leaves
// along +X. At a breakout the branch it came in on goes on straight (its
// trunk, the first two segments the route lists there), and the others fan
// out to either side. Every subtree is drawn inside a WEDGE of its parent's
// (its share of the angle by how many ends it has), and a straight run from
// a point inside a wedge stays inside it, so two subtrees can meet only at
// the breakout they leave: no two branches cross, however long they are.

#include "core/drawing/DrawingRender.h"

#include <glm/glm.hpp>

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

struct Route;
namespace route {
struct Solved;
}

namespace drawing::harness {

// The half angle of the wedge the whole tree is drawn in, about the root's
// +X, and the angle a branch leaves its trunk at when its wedge has room.
inline constexpr double kRootHalfConeDeg = 80.0;
inline constexpr double kFanDeg = 45.0;

// What the layout reads: the tree's nodes (in the route's order) and its
// segments with the length each measures along the run.
struct Input {
  struct Node {
    uint64_t id = 0;
    std::string name;  // "" = unnamed
    bool stop = false; // a Frame: a connector at an end, a clip mid-run
  };
  struct Segment {
    uint64_t a = 0, b = 0;
    double lengthMm = 0.0;
    double diameterMm = 0.0; // the run's (a loom's bundle) along it
  };
  // A branch of the solve, as the route part names its body: its nodes in
  // the solve's order and that name ("to Dash").
  struct NamedBranch {
    std::vector<uint64_t> nodes;
    std::string name;
  };
  std::vector<Node> nodes;
  std::vector<Segment> segments; // a tree, in the route's order
  std::vector<NamedBranch> branches;
  std::string title; // the route's name
};

// A route's tree as the layout reads it: its nodes, the segments its
// `segments` make (or its chain), each with the length its solve measured.
// nullopt with `why` for a rigid line (a hard line's drawing is its bend
// table), a route with no solved run, or a tree that does not hold.
std::optional<Input> InputOf(const Route& r, std::string* why);

// The ends of the tree: the nodes with one segment, in node order.
std::vector<uint64_t> Ends(const Input& in);
// "'Fuse block' (node 3)", or "node 3" for one with no name.
std::string NodeLabel(const Input& in, uint64_t id);
// The node `given` names -- its id, or its name -- or nullopt.
std::optional<uint64_t> FindNode(const Input& in, const std::string& given);

struct Layout {
  struct Node {
    uint64_t id = 0;
    std::string name;
    glm::dvec2 at{0.0}; // model mm, the root at the origin
    size_t degree = 0;
    bool stop = false;
    int branch = -1; // the branch it is in (a breakout: the one it ends)
  };
  struct Segment {
    uint64_t from = 0, to = 0; // from is the root's side
    glm::dvec2 a{0.0}, b{0.0};
    double lengthMm = 0.0;
    double diameterMm = 0.0;
    size_t branch = 0;
  };
  // A chain between two nodes that are not a run's middle, from the root's
  // side, drawn straight.
  struct Branch {
    std::vector<uint64_t> nodes;
    std::vector<size_t> segments; // indices into `segments`, in order
    glm::dvec2 a{0.0}, b{0.0};
    double angleRad = 0.0; // its direction
    double lengthMm = 0.0;
    double diameterMm = 0.0; // its widest segment
    // The wedge its own subtree is drawn in: its direction lies strictly
    // inside, and so does every branch beyond it.
    double coneLoRad = 0.0, coneHiRad = 0.0;
    int parent = -1;
    bool straight = false; // goes on in its parent's direction
    std::string name;      // the solve's name for it, "" when none
  };
  uint64_t root = 0;
  std::vector<Node> nodes; // in the input's order
  std::vector<Segment> segments;
  std::vector<Branch> branches; // the root's first, then depth first
  glm::dvec2 lo{0.0}, hi{0.0};  // the lines' bounds, model mm
  std::string title;

  const Node* Find(uint64_t id) const;
};

// Lays the tree out from `root`, which must be an end. nullopt with `why`
// naming the ends when it is not, or naming the node when there is none.
// Deterministic: the same input lays out the same, bit for bit.
std::optional<Layout> Lay(const Input& in, uint64_t root, std::string* why);

// What the sheet draws of a layout, placed: `position` is where the root
// lands (sheet mm) and `scale` the drawing:model ratio. The branches as
// lines as wide as their bundle at that scale (a hairline at least), a
// tick across the run at every node in a run's middle (a clip's longer),
// a dot and a name at a breakout, a box with its name at every end, each
// segment's length under its line, each branch's name, its bundle and
// (when it has clips) its length above, and the caption under the whole.
// No word lands on a run, a box or another word: a box stands further out
// along its run, a breakout's name further out in a gap with a leader
// (which may cross a run), a branch's name under its run or along it, and
// a word with nowhere to stand is left off. `lo`..`hi` bound all of it,
// words included.
struct Drawn {
  SheetGraphics graphics;
  glm::dvec2 lo{0.0}, hi{0.0};
};
Drawn Draw(const Layout& layout, glm::dvec2 position, double scale);

// The where `position` must stand for the drawing, words and all, to sit
// centred in the box `boxLo`..`boxHi` at `scale`; false when it does not fit
// there at that scale.
bool FitIn(const Layout& layout, double scale, glm::dvec2 boxLo,
           glm::dvec2 boxHi, glm::dvec2& position);

// A loom's wire table and its spool and sleeve summary, as table notes'
// text (drawing::IsTableText): rows by '\n', cells by '\t', `caption` (when
// given) a spanning first row. The wire table: one row per wire, WIRE,
// FROM, TO, its gauge, COLOUR, CUT mm (its path plus each end's
// internal_mm) and PART NO. The spools: per wire type, gauge, colour and
// part number its pieces, their length together and their mass, then the
// sleeve's length (every branch) and mass. Empty with `why` for a route
// with no wires or no solved run.
std::string WireTableText(const Route& r, const std::string& caption,
                          std::string* why);
std::string SpoolTableText(const Route& r, const std::string& caption,
                           std::string* why);

} // namespace drawing::harness
