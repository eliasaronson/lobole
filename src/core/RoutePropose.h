// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// Via points that lead a hose or cable clear of what is in its way
// (docs/assemblies/routing.md#a-proposed-path). The solve steers a run
// within about twice its bend radius; this looks at the whole space between
// the route's stops, once, when asked, and answers points a person may
// accept. Never part of a solve: a run stays a function of what is saved.
//
// The search is a guide only. What it answers is judged by the route's own
// solve (SolveProblem), and the figures are that run's.

#include "core/RouteProblem.h"

#include <atomic>
#include <cstddef>
#include <optional>
#include <string>
#include <vector>

namespace route {

// The work one ProposePaths may do. Counts, not seconds, so that equal
// inputs give an equal answer on any machine; `seconds` is the guard behind
// them, and an answer it cut short says so.
struct ProposeLimits {
  size_t cells = 6'000'000;  // the cells of one route's grid
  size_t states = 3'000'000; // places and headings one search may reach
  int rounds = 4;            // searches again round what stayed tight
  int vias = 6;              // between two stops
  size_t solves = 250;       // a route's, over every round
  double seconds = 300.0;    // all of it
};

// A run as its solve's checks read it.
struct ProposedRun {
  std::shared_ptr<const Solved> run; // null: it does not build (`why`)
  std::string why;
  bool clear = false; // clearance, route_clearance and bend_radius all hold
  // Where it is tightest against what it keeps, when it is not clear.
  struct Tight {
    std::string what; // "clearance", "route_clearance", "bend_radius"
    std::string body; // what it is near; "" for a bend
    double valueMm = 0.0, limitMm = 0.0;
    glm::dvec3 at{0.0};
  };
  std::vector<Tight> tight;
};

struct Proposal {
  uint64_t route = 0;
  // "clear": the run through `nodes` holds its clearance and bend radius.
  // "tight": it is the best found and does not (`best.tight`).
  // "no_path": nothing found, and the space between two stops is closed
  // (`blocked`).
  std::string status;
  // The route's nodes with the vias proposed: its stops, ids kept, and vias
  // of new ids. Without a via where the solve needs none.
  std::vector<RouteNode> nodes;
  std::vector<glm::dvec3> at; // where each node is, assembly frame
  ProposedRun best;           // the run through `nodes`
  ProposedRun local;          // the run through its stops alone
  // Where the way between two stops is closed: the body in it, the gap the
  // run would have there and what it needs.
  struct Block {
    uint64_t from = 0, to = 0;
    std::string body;
    glm::dvec3 at{0.0};
    double gapMm = 0.0, needMm = 0.0;
  };
  std::vector<Block> blocked;
  // The problem's other routes solved after this one that its run comes
  // nearer than they keep, by name: solved again beside it, they yield.
  std::vector<std::string> crowds;
  double cellMm = 0.0;
  size_t solves = 0;
  std::string stopped; // the limit that cut it short, "" for none
};

// Why no path is proposed for `r`, "" when one is: a hard line, a tree, a
// route that states no clearance, another's other hand.
std::string ProposeRefusal(const Route& r);

// How far from the box round a route's nodes ProposePaths looks, and so
// what margin its problem is read over (ProblemRegion).
double ProposeMarginMm(const ProblemRoute& r);

// A path for each of `p`'s routes (its vias, if it has any, are left out),
// together: they keep clear of one another as the solve orders them. In
// `p.routes` order. Any thread; `cancel` ends it early (an empty answer),
// `fraction` follows it.
std::vector<Proposal> ProposePaths(const Problem& p,
                                   const ProposeLimits& limits = {},
                                   const std::atomic<bool>* cancel = nullptr,
                                   std::atomic<double>* fraction = nullptr);

} // namespace route
