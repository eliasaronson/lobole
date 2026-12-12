// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "core/Occurrence.h"
#include "core/PatternMate.h"
#include "ui/AppState.h"

#include <glm/glm.hpp>

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

class HolePatternFeature;
struct LineVertex3D;
struct SelectionItem;

// Pattern mates (docs/assemblies/README.md#pattern-mates): a part placed by
// its holes. What add_mate {patterns} and the Fasten by pattern tool share --
// the placed patterns, the plan that checks every pair before anything is
// made, and the step that makes the mates -- and the tool itself.
namespace ui {

// A hole pattern as the active assembly places it: the leaf it is on, the
// pattern, and its holes and axis in the assembly's frame.
struct PlacedPattern {
  uint64_t occurrence = 0;         // the top-level occurrence
  std::vector<uint64_t> innerPath; // down to the leaf, as a connector's
  std::string path;                // "Unit/Panel"
  uint64_t partId = 0;
  std::string partName;
  const HolePatternFeature* pattern = nullptr; // on the part as modelled
  std::string error; // the pattern did not regenerate (no holes then)
  struct Hole {
    uint32_t id = 0;
    glm::dvec3 world{0.0};
  };
  std::vector<Hole> holes;
  glm::dvec3 axis{0.0, 0.0, 1.0}; // the joint frame's Z in the assembly
  glm::dvec3 origin{0.0};         // the joint frame's origin there
};
// Every placed pattern of the active assembly, leaf by leaf in Flatten's
// order; with `occurrences` non-empty only those under these top-level
// occurrences.
std::vector<PlacedPattern>
PlacedPatterns(AppState& state, const std::vector<uint64_t>& occurrences = {});

// One pair of add_mate {patterns}: a connector on each side, its anchor a
// pattern (ConnectorAnchor::patternId).
struct PatternPair {
  Connector a, b;
};

// What the pairs would make, checked
// (docs/assemblies/README.md#pattern-mates): every refusal the call or the
// tool makes, before anything is changed.
struct PatternMatePlan {
  bool ok = false;
  std::string why; // the first refusal, without a caller's prefix
  // Per pair: the comparison, and its holes.
  std::vector<assembly::PatternComparison> comparisons;
  std::vector<int> holes;
  // A pair whose layouts differ beyond kPatternAlignMm, or a side that does
  // not resolve: its index, else -1.
  int badPair = -1;
  // `Bolted` mates on the same two leaves that the patterns would not put
  // where they are: each "Bolted (12) by 1.20 mm".
  std::vector<uint64_t> conflicting;
  std::string conflictText;
  // Fewer than two holes locate a part (named here) in all.
  bool oneHole = false;
  // The holes that would locate it all lie on one axis (named here).
  bool oneAxis = false;
};
// Plans `pairs`, each mate standing `offset` mm along a's joint Z. With
// `replaceFastenerMates` the conflicting Bolted mates do not refuse the
// plan; AddPatternMates removes them.
PatternMatePlan PlanPatternMates(AppState& state,
                                 const std::vector<PatternPair>& pairs,
                                 bool replaceFastenerMates,
                                 double offset = 0.0);

// The plan's mates added, one per pair (fastened, flipped, rotation 0,
// `offset` along a's joint Z, its text when bound), named `name` ("Pattern"
// when empty; " 2", " 3" after the first when there are several), with the
// conflicting Bolted mates removed when `replace`, as ONE undo step and one
// solve. The plan must be ok. Returns the ids, in the pairs' order.
std::vector<uint64_t>
AddPatternMates(AppState& state, const std::vector<PatternPair>& pairs,
                const PatternMatePlan& plan, const std::string& name,
                double offset, const std::string& offsetExpr, bool replace);

// The ids of the Bolted mates `plan` would replace, for the answer.
std::vector<uint64_t> ReplacedBolted(const PatternMatePlan& plan);

// ---- The Fasten by pattern tool ---------------------------------------------
// (###tb_mate_pattern; docs/assemblies/README.md#pattern-mates)

struct PatternMateTool {
  bool open = false;
  // The pairs listed, made complete; the pair being picked.
  std::vector<PatternPair> pairs;
  PatternPair pending;
  bool haveA = false, haveB = false;
  // What is wrong with the pairs (Add is disabled saying it), and the last
  // add's result.
  std::string why;
  std::string status;
  int added = 0;
};
PatternMateTool& PatternMateToolOf(AppState& state);
[[nodiscard]] bool PatternMateToolOpen(const AppState& state);
void OpenPatternMateTool(AppState& state);
void ClosePatternMateTool(AppState& state);
// Routed from SlotPickClicked for kPatternMateToolSlot: a click on a part
// names that side; the part's pattern nearest the click is taken.
void PatternMatePartPicked(AppState& state, const SelectionItem& item);
// The pending side set to placed pattern `pick` (the window's lists).
void SetPatternSide(AppState& state, bool second, const PlacedPattern& pick);
// Adds the pairs; false (with tool.why set) when refused.
bool AddPatternMatesFromTool(AppState& state);
// Copies the first side's pattern into the second side's part where the two
// stand in contact, then makes the mate (two undo steps: the part's, the
// assembly's). Empty, or why not.
std::string CopyPatternIntoPart(AppState& state);
void DrawPatternMateToolWindow(AppState& state);
// The marks of every placed pattern while the tool is open: a ring per hole
// (the chosen sides' brighter).
void AppendPatternMarks(AppState& state, std::vector<LineVertex3D>& lines);

} // namespace ui
