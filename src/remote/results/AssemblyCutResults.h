// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "remote/RpcResult.h"
#include "remote/results/CommonResults.h"

// What the assembly-cut RPCs answer (src/remote/RemoteAssemblyCuts.cpp,
// docs/assemblies/README.md#assembly-cuts). Result structs and their field
// lists only: tools/rpc_results_scan.py reads this file.
namespace remote {

// The cut's plane where it is now, in the assembly's frame.
struct AssemblyCutPlane {
  std::array<double, 3> origin_mm;
  std::array<double, 3> normal;
  std::array<double, 3> x_dir;
};
LOBOLE_RESULT(AssemblyCutPlane, origin_mm, normal, x_dir)

// One outline of an extrude cut, in the plane's (u, v): a circle or a
// polygon.
struct AssemblyCutLoop {
  std::optional<std::array<double, 2>> center_mm;
  std::optional<double> diameter_mm;
  std::optional<std::vector<std::array<double, 2>>> points_mm;
};
LOBOLE_RESULT(AssemblyCutLoop, center_mm, diameter_mm, points_mm)

// A part the cut takes material from: its path, top-level occurrence, part
// and how much it removes there.
struct AssemblyCutLeaf {
  std::string path;
  uint64_t occurrence;
  uint64_t part_id;
  double removed_mm3;
};
LOBOLE_RESULT(AssemblyCutLeaf, path, occurrence, part_id, removed_mm3)

struct AssemblyCutFit {
  std::string thread;
  std::string kind;
};
LOBOLE_RESULT(AssemblyCutFit, thread, kind)

struct AssemblyCutDef {
  uint64_t id;
  std::string name;
  std::string kind;
  std::optional<uint64_t> on;
  AssemblyCutPlane plane;
  std::optional<std::vector<AssemblyCutLoop>> profile;
  std::optional<double> diameter_mm;
  std::optional<AssemblyCutFit> fit;
  std::optional<std::vector<std::array<double, 2>>> points_mm;
  bool through_all;
  std::optional<bool> both_sides;
  std::optional<double> depth_mm;
  std::vector<uint64_t> targets;
  std::vector<AssemblyCutLeaf> cuts;
  std::optional<std::string> error;
};
LOBOLE_RESULT(AssemblyCutDef, id, name, kind, on, plane, profile, diameter_mm,
              fit, points_mm, through_all, both_sides, depth_mm, targets, cuts,
              error)

struct AssemblyCutAnswer {
  AssemblyCutDef cut;
};
LOBOLE_RESULT(AssemblyCutAnswer, cut)

struct AssemblyCutsList {
  std::vector<AssemblyCutDef> cuts;
  std::vector<uint64_t> errored;
};
LOBOLE_RESULT(AssemblyCutsList, cuts, errored)

struct AssemblyCutDeleted {
  uint64_t deleted;
};
LOBOLE_RESULT(AssemblyCutDeleted, deleted)

} // namespace remote
