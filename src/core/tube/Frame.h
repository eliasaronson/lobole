// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "core/tube/Check.h" // Bend, Violation, CheckResult

#include <glm/glm.hpp>

#include <string>
#include <vector>

// Is this frame a TRUSS? (docs/tube/README.md#checks)
//
// Every other check in this build is per-PROCESS — check_sheet_metal,
// check_tube, check_fasteners, check_fits — and none of them is structural.
// So a Formula Student chassis was built with no diagonal at all across the
// 570 mm between its bulkhead support and its front hoop, and nothing said
// so; finding it took a Python script written by hand.
//
// Questions answered on the member GRAPH rather than on geometry: is every
// member welded to something at both ends, does any joint land on a
// neighbour's bend, and is any bay a quadrilateral with nothing across it. A
// four-bar loop carries its load by BENDING its welds, which is the one
// thing a space frame exists not to do. And is every NODE buildable: where
// three or more ends meet, one member must run through (or be capped across
// it) with the others coped to it — a mitre is a plane between TWO tubes,
// and a member mitred to several at one end keeps a fin no plane reaches —
// and no coped end may run on past the neighbour it is coped to.
//
// What it cannot answer is stiffness. That is a beam model's question, and
// this build has only tet10 solids — so `notChecked` says so rather than
// letting an empty `violations` read as "this frame is stiff".
namespace tube {

// One member as the frame sees it: where its metal runs, how thick it is,
// and the corners it is bent round.
struct FrameMember {
  std::string name;
  std::vector<glm::dvec3> centreline; // sampled, in order along the member
  double outerDiameter = 0.0;
  std::vector<Bend> bends;
  std::vector<glm::dvec3> corners; // one per bend, same order
  // The joints the part's Cope features cut on this member, by neighbour
  // name: `copedTo` its fishmouths, `mitredTo` its mitres. Empty when the
  // caller has no Copes to read (the frame is then judged on geometry).
  std::vector<std::string> copedTo;
  std::vector<std::string> mitredTo;
};

// Checks the frame. `members` may be a single part's members or an
// assembly's — this cares only about where the metal is.
[[nodiscard]] CheckResult CheckFrame(const std::vector<FrameMember>& members);

} // namespace tube
