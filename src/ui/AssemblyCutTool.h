// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// The assembly Cut command
// (docs/assemblies/README.md#assembly-cuts-in-the-gui): click a face of a
// placed part and a hole (or a rectangle) is put there, drawn on the face
// before it is added; another click moves it. The size is derived from the part
// clicked until one is typed. The edits themselves are ui/AssemblyCutActions.h.

#include "core/AssemblyCut.h"

#include <glm/glm.hpp>

#include <cstdint>
#include <string>
#include <vector>

struct LineVertex3D;

namespace ui {

struct AppState;
struct SelectionItem;

struct AssemblyCutSession {
  bool open = false;
  uint64_t editing = 0; // the cut being changed, or 0 for a new one
  AssemblyCutKind kind = AssemblyCutKind::Hole;
  // Where it is drawn: the face clicked, the top-level occurrence it rides,
  // and the plane there (the assembly's frame).
  bool placed = false;
  uint64_t on = 0;
  opening::Plane plane;
  // Its size: a hole's diameter, a rectangle's sides. Derived from the part
  // clicked (a tenth of its smallest extent) until typed.
  double diameterMm = 0.0;
  double widthMm = 0.0;
  double heightMm = 0.0;
  bool sizeTyped = false;
  // A hole's points on the plane (a cut opened from the list keeps its own;
  // a new one is one hole where it was clicked), and an edited extrude's own
  // outlines, kept until a size is typed.
  std::vector<glm::dvec2> points{glm::dvec2(0.0)};
  std::vector<opening::Loop> profile;
  bool throughAll = true;
  double depthMm = 0.0;
  // What it cuts: every part it passes through, or these.
  bool everyPart = true;
  std::vector<uint64_t> targets;
  std::string why;    // why Add is refused
  std::string status; // what the last Add did
  // The outline on the face (assembly frame), and the check of the cut it
  // would make, redone when the cut changes.
  uint64_t previewKey = 0;
  std::vector<std::vector<glm::dvec3>> loops;
  std::string previewError;
  // The last push of a cut into its parts that was refused
  // (docs/assemblies/README.md#pushing-a-cut-into-the-parts): which cut, why
  // (shown on its row and in this window), and whether it was the
  // placements refusal that pushing into every placement would get past.
  uint64_t pushRefused = 0;
  std::string pushWhy;
  bool pushPlacements = false;
};

AssemblyCutSession& AssemblyCutSessionOf(AppState& state);
[[nodiscard]] bool AssemblyCutToolOpen(const AppState& state);
void OpenAssemblyCutTool(AppState& state);
// The tool on cut `id` of the active assembly: its fields to change.
void EditAssemblyCutInTool(AppState& state, uint64_t id);
void CloseAssemblyCutTool(AppState& state);
// Routed from SlotPickClicked: a face of a placed part, where
// state.slotPick.hitPoint says it was clicked. Places the cut there (moves
// it, once placed).
void AssemblyCutToolPicked(AppState& state, const SelectionItem& item);
// The cut the tool would add or set.
[[nodiscard]] AssemblyCut AssemblyCutFromTool(AppState& state);
// Adds it (or sets the one edited): one undo step. False with the session's
// `why` set when refused.
bool ApplyAssemblyCutTool(AppState& state);
// Pushes cut `id` into its parts (ui::PushAssemblyCut, every target), as
// the Model panel's menu and the assembly.push_cut command do: a refusal is
// kept in the session to be shown, and the tool closes on the cut it pushed
// away. False when refused.
bool PushAssemblyCutFromGui(AppState& state, uint64_t id, bool allPlacements);
void DrawAssemblyCutToolWindow(AppState& state);
// The outline before it is added, on top of the model.
void AppendAssemblyCutOverlay(AppState& state,
                              std::vector<LineVertex3D>& lines);

} // namespace ui
