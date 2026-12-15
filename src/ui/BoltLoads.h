// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "core/Occurrence.h"
#include "core/parts/BoltJoint.h"

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

// What the screws of the active assembly carry
// (docs/parts/README.md#what-a-bolt-carries): each screw's joint derived
// from the stack it is in, as check_fasteners derives it, and judged under
// a load by parts::EvaluateBoltJoint.
class AssemblyDocument;
namespace assembly {
struct FlatInstance;
}
namespace fem {
struct PreloadedBolt;
}

namespace ui {

struct AppState;

// A load stated on screws: on each one listed (`screws`), or on a group
// (`group`), shared by count. Axial pulls the layers apart along the
// screw's axis; shear is across its interfaces, shared equally among them.
struct StatedBoltLoad {
  std::vector<uint64_t> screws;
  bool group = false;
  double axialN = 0.0;
  double shearN = 0.0;
};

// Loads read off a solved assembly study
// (docs/parts/README.md#loads-from-a-study): each bonded interface's force and
// moment, shared among the screws that cross it by the elastic bolt-group rule.
// `loadCase` names one of the study's load cases (by name, or its index);
// required when it has several.
struct StudyBoltLoads {
  uint64_t study = 0;
  std::optional<std::string> loadCase;
  std::optional<size_t> caseIndex;
};

struct BoltLoadsRequest {
  std::vector<StatedBoltLoad> stated;
  std::optional<StudyBoltLoads> study;
  // The faying surfaces' friction, for slip; unset: slip is unchecked.
  std::optional<double> slipFriction;
};

// One screw: what it is, its joint's layers and interfaces (the planes,
// head side first), the load it was judged under, and the rows. `why`
// non-empty: its joint could not be derived, and it has no rows.
struct BoltCheck {
  uint64_t occurrence = 0;
  std::string part;
  std::string propertyClass;
  std::string size;
  std::string why;
  std::vector<std::string> layers;
  std::vector<std::string> interfaces;
  double axialN = 0.0;
  std::vector<double> planeShearN;
  // From a study: the interfaces' occurrence pairs the loads came from.
  std::vector<std::pair<uint64_t, uint64_t>> studyInterfaces;
  // From a study that preloads it (docs/simulation/README.md#bolt-preload):
  // its tension there, and the least clamp across its interfaces.
  std::optional<double> boltN;
  std::optional<double> clampN;
  parts::BoltJointResult result;
};

struct BoltLoadReport {
  std::vector<BoltCheck> bolts;
  // From a study: its name and the load case read ("" without cases).
  std::string study;
  std::string loadCase;
  int pass = 0, fail = 0, unchecked = 0; // rows
};

// Every screw a load names. Refused (nullopt, `why`) before anything is
// judged: a screw named twice, an occurrence that is not a placed screw,
// a load that is not a number, an interface friction outside (0, 1).
[[nodiscard]] std::optional<BoltLoadReport>
CheckBoltLoads(AppState& state, const BoltLoadsRequest& request,
               std::string* why);

// A placed screw as a study's preload models it
// (docs/simulation/README.md#bolt-preload): the joint check_fasteners
// derives, read as the faces its head and its nut or thread bear on, its
// stiffness and its tightening. `why` says what it cannot be: not a screw,
// a countersunk head, a joint that clamps nothing, a screw with no modulus.
[[nodiscard]] fem::PreloadedBolt
PreloadedBoltOf(const AssemblyDocument& asmDoc,
                const std::vector<assembly::FlatInstance>& flat,
                uint64_t screwOccurrence);

// Sets the tightening of a screw's occurrence (nullopt removes it) as one
// undo step: refused, changing nothing, when the occurrence is not a placed
// screw.
[[nodiscard]] bool
SetFastenerTightening(AppState& state, uint64_t occurrence,
                      const std::optional<BoltTightening>& tightening,
                      std::string* why);

} // namespace ui
