// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/SketchToolbar.h"
#include "ui/Icons.h"
#include "ui/SelectionPipeline.h"

#include "core/features/ExtrudeFeature.h"
#include "core/features/HoleFeature.h"
#include "core/features/HolePatternFeature.h"
#include "core/features/RevolveFeature.h"
#include "core/features/SketchFeature.h"
#include "core/io/Serialization.h" // DocumentIO (break-link commit)
#include "core/parts/FastenerTable.h"
#include "core/sketch/SketchProfile.h"
#include "core/sketch/SketchSolver.h"
#include "core/sketch/SketchText.h"
#include "ui/CreateActions.h"
#include "ui/DerivedActions.h" // PatternSourceCandidates
#include "ui/ExprInput.h" // expression-capable numeric fields
#include "ui/FileDialogs.h"
#include "ui/ImportActions.h"
#include "ui/PreviewFeature.h"
#include "ui/ScanRelations.h"
#include "ui/SketchInteraction.h"
#include "ui/Theme.h" // DrivenDimensionColor

#include <cstdio>

#include "IconsFontAwesome6.h"
#include "imgui.h"

#include <algorithm>
#include <cfloat>
#include <cmath>
#include <cstdlib>
#include <set>

namespace ui {

namespace {
const char* ConstraintKindName(sketch::ConstraintKind k) {
  using K = sketch::ConstraintKind;
  switch (k) {
  case K::Coincident:
    return "coincident";
  case K::Horizontal:
    return "horizontal";
  case K::Vertical:
    return "vertical";
  case K::Parallel:
    return "parallel";
  case K::Perpendicular:
    return "perpendicular";
  case K::Equal:
    return "equal";
  case K::Distance:
    return "distance";
  case K::Radius:
    return "radius";
  case K::Angle:
    return "angle";
  case K::Tangent:
    return "tangent";
  case K::PointOnLine:
    return "point-on-line";
  case K::Symmetric:
    return "symmetric";
  case K::Midpoint:
    return "midpoint";
  case K::Fixed:
    return "fixed";
  case K::Concentric:
    return "concentric";
  case K::Collinear:
    return "collinear";
  case K::DistanceX:
    return "distance-x";
  case K::DistanceY:
    return "distance-y";
  case K::Diameter:
    return "diameter";
  case K::DistancePL:
    return "distance-pl";
  case K::Curvature:
    return "curvature (G2)";
  case K::ArcLength:
    return "arc length";
  case K::SplineJoint:
    return "smooth (C2)";
  }
  return "?";
}
} // namespace

namespace {

// Slot-style re-pick row for the op edit session (sources / mirror axis):
// click arms the mode, shown in the accent color while armed.
bool OpPickRow(const char* label, const std::string& value, bool armed,
               const char* id) {
  ImGui::AlignTextToFramePadding();
  ImGui::TextUnformatted(label);
  ImGui::SameLine(ImGui::GetFontSize() * 7.0f);
  if (armed) {
    const ImVec4 accent = ImGui::GetStyleColorVec4(ImGuiCol_NavCursor);
    ImGui::PushStyleColor(ImGuiCol_Button,
                          ImVec4(accent.x, accent.y, accent.z, 0.35f));
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered,
                          ImVec4(accent.x, accent.y, accent.z, 0.55f));
  }
  const bool clicked = ImGui::Button(
      ((armed ? "(pick in the sketch)" : value) + std::string(id)).c_str(),
      ImVec2(ImGui::GetFontSize() * 12.0f, 0.0f));
  if (armed)
    ImGui::PopStyleColor(2);
  return clicked;
}

// Derived-op edit session (U8 polish): live pattern parameter editors /
// linked-copy break-link for sketch->derived[edit.editOpIndex].
void DrawOpEditSession(AppState& state, SketchFeature& sketch) {
  SketchEditState& edit = state.sketchEdit;
  const size_t oi = static_cast<size_t>(edit.editOpIndex);
  const sketch::DerivedOp& op = sketch.derived[oi];

  // Sources row, shared by mirror and both pattern kinds: arming loads the
  // current sources into the selection for collect-phase editing.
  const auto sourcesRow = [&] {
    if (OpPickRow("Sources", std::to_string(op.sourceIds.size()) + " entities",
                  edit.opPickSources, "###opSources")) {
      edit.opPickSources = !edit.opPickSources;
      edit.opPickAxis = false;
      edit.selected.clear();
      if (edit.opPickSources)
        for (uint32_t sid : op.sourceIds)
          edit.selected.push_back({sid, sketch::kWholeEntity});
    }
  };

  if (op.kind == sketch::DerivedKind::LinkedCopy) {
    BeginToolWindowFrame(state, "Linked Copy");
    std::string srcName = "this sketch";
    if (op.sourceSketchId != 0) {
      Feature* src = state.document->FindFeatureById(op.sourceSketchId);
      srcName = src != nullptr ? src->GetName() : "(missing sketch)";
    }
    ImGui::Text("%zu entities from %s", op.sourceIds.size(), srcName.c_str());
    ImGui::Separator();
    if (ImGui::Button("Break link")) {
      // Keeps the outputs as free geometry (ids intact); one undo step.
      size_t idx = 0;
      if (ResolveActiveSketch(state, &idx) == &sketch) {
        nlohmann::json before = DocumentIO::FeatureToJson(sketch);
        sketch.BreakLink(oi);
        state.document->Regenerate();
        nlohmann::json after = DocumentIO::FeatureToJson(sketch);
        state.commands->PushApplied(
            std::make_unique<ModifyFeatureCommand>(idx, before, after));
      }
      edit.editOpIndex = -1;
      ImGui::End();
      return; // op list changed; redraw next frame
    }
    ImGui::SameLine();
    if (ImGui::Button("Close"))
      edit.editOpIndex = -1;
    ImGui::End();
    return;
  }

  if (op.kind == sketch::DerivedKind::Mirror) {
    BeginToolWindowFrame(state, "Mirror");
    sourcesRow();
    if (OpPickRow("Axis",
                  sketch::IsDatum(op.axisEntity)
                      ? std::string("datum axis")
                      : "line " + std::to_string(op.axisEntity),
                  edit.opPickAxis, "###opAxis")) {
      edit.opPickAxis = !edit.opPickAxis;
      edit.opPickSources = false;
    }
    ImGui::TextDisabled("Copies track the sources and the axis.");
    ImGui::Separator();
    if (ImGui::Button(ICON_FA_TRASH_CAN " Delete")) {
      RemovePattern(state, oi); // removes the op + its generated copies
      edit.editOpIndex = -1;
      edit.opPickSources = edit.opPickAxis = false;
      ImGui::End();
      return;
    }
    ImGui::SameLine();
    if (ImGui::Button("Close")) {
      edit.editOpIndex = -1;
      edit.opPickSources = edit.opPickAxis = false;
    }
    ImGui::End();
    return;
  }

  const bool circular = op.kind == sketch::DerivedKind::CircularPattern;
  BeginToolWindowFrame(state, circular ? "Circular Pattern" : "Linear Pattern");
  sourcesRow();
  // Every number a field that keeps its text: a count, a step or the angle
  // typed as an expression stays bound to it, and a plain number unbinds
  // (docs/sketching/README.md#patterns-that-are-expressions).
  sketch::DerivedOp next = op;
  bool changed = false;
  const auto countField = [&](const char* label, ExprInt& c, double lo) {
    double v = c.value;
    std::string expr = c.expr;
    ImGui::SetNextItemWidth(90);
    if (!ExprBoundDrag(state, label, &v, &expr, 0.1f, lo, 1000.0, "%.0f"))
      return;
    if (v != std::round(v)) { // a count is whole, never rounded
      state.sketchEdit.actionMsg = std::string(label) +
                                   ": a count is a whole number, and this "
                                   "comes out " +
                                   std::to_string(v);
      return;
    }
    c.value = static_cast<int>(std::lround(v));
    c.expr = expr;
    changed = true;
  };
  const auto pairField = [&](const char* label, glm::dvec2& v,
                             std::array<std::string, 2>& texts) {
    static const char* kAxes[] = {" u", " v"};
    for (int k = 0; k < 2; k++) {
      const std::string row = std::string(label) + kAxes[k];
      ImGui::SetNextItemWidth(90);
      changed |= ExprBoundDrag(state, row.c_str(), &v[k],
                               &texts[static_cast<size_t>(k)], 0.05f, 0.0, 0.0,
                               "%.3f");
    }
  };
  countField("Count", next.count, 2.0);
  if (circular) {
    pairField("Centre", next.vec, next.vecExpr);
    double angleDeg = glm::degrees(next.scalar);
    ImGui::SetNextItemWidth(90);
    if (ExprBoundDrag(state, "Angle", &angleDeg, &next.scalarExpr, 0.5f, -360.0,
                      360.0, "%.1f deg")) {
      next.scalar = glm::radians(angleDeg);
      changed = true;
    }
  } else {
    pairField("Step", next.vec, next.vecExpr);
    countField("Rows", next.count2, 1.0);
    if (next.count2 > 1)
      pairField("Row step", next.vec2, next.vec2Expr);
  }
  if (changed) {
    // Commits + REPLACES the sketch feature — `sketch`/`op` dangle after;
    // nothing below reads them.
    EditPatternOp(state, oi, next);
  }
  ImGui::Separator();
  if (ImGui::Button(ICON_FA_TRASH_CAN " Delete")) {
    RemovePattern(state, oi);
    edit.editOpIndex = -1;
    edit.opPickSources = edit.opPickAxis = false;
    ImGui::End();
    return;
  }
  ImGui::SameLine();
  if (ImGui::Button("Close")) {
    edit.editOpIndex = -1;
    edit.opPickSources = edit.opPickAxis = false;
  }
  ImGui::End();
}

// Reference-image session (U8 polish): opacity/hide/show-always edits,
// calibrate hand-off, delete — for edit.selectedImageId. Opened by the
// toolbar's Insert image button (on the fresh image) or an Operations row.
void DrawImageSession(AppState& state, SketchFeature& sketch) {
  SketchEditState& edit = state.sketchEdit;
  sketch::ReferenceImage* img = nullptr;
  for (auto& im : sketch.images)
    if (im.id == edit.selectedImageId)
      img = &im;
  if (img == nullptr) { // deleted/undone underneath the session
    edit.selectedImageId = 0;
    edit.tool = SketchTool::Select;
    return;
  }
  BeginToolWindowFrame(state, "Reference Image");
  ImGui::Text("Image %u  (%d x %d px)", img->id, img->widthPx, img->heightPx);
  ImGui::TextDisabled("Drag the image in the viewport to move it.");

  // Opacity and Hide are PERSISTED fields (format v49), so an edit to either
  // belongs on the undo stack. Opacity is a drag, so it follows the
  // HandleEdit recipe: JSON baseline when the slider is grabbed, exactly one
  // ModifyFeatureCommand when it is released — never one per frame.
  size_t sketchIdx = 0;
  const bool resolved = ResolveActiveSketch(state, &sketchIdx) == &sketch;
  const auto commitImageEdit = [&]() {
    if (!resolved || state.sketchEdit.imageEditBaseline.is_null())
      return;
    nlohmann::json after = DocumentIO::FeatureToJson(sketch);
    if (after != state.sketchEdit.imageEditBaseline) {
      state.commands->PushApplied(std::make_unique<ModifyFeatureCommand>(
          sketchIdx, state.sketchEdit.imageEditBaseline, after));
    }
    state.sketchEdit.imageEditBaseline = nlohmann::json();
  };

  ImGui::SetNextItemWidth(160);
  float op = static_cast<float>(img->opacity);
  if (ImGui::SliderFloat("Opacity", &op, 0.05f, 1.0f, "%.2f"))
    img->opacity = op; // live; the command lands on release
  if (ImGui::IsItemActivated() && resolved)
    state.sketchEdit.imageEditBaseline = DocumentIO::FeatureToJson(sketch);
  if (ImGui::IsItemDeactivatedAfterEdit())
    commitImageEdit();

  bool hidden = img->hidden;
  if (ImGui::Checkbox("Hide", &hidden)) {
    // One click, so grab and release are the same moment.
    if (resolved)
      state.sketchEdit.imageEditBaseline = DocumentIO::FeatureToJson(sketch);
    img->hidden = hidden;
    commitImageEdit();
  }
  // v166: keep it on screen once the sketch is closed, and in quick stills
  // (docs/sketching/README.md#reference-images-underlays).
  bool always = img->showAlways;
  if (ImGui::Checkbox("Show always", &always)) {
    if (resolved)
      state.sketchEdit.imageEditBaseline = DocumentIO::FeatureToJson(sketch);
    img->showAlways = always;
    commitImageEdit();
  }
  ImGui::SetItemTooltip("Draw this image whenever its sketch is shown, not "
                        "only while editing it - and in quick renders");
  ImGui::Separator();
  if (ImGui::Button("Calibrate...")) {
    edit.calibImageId = img->id;
    edit.calibStage = 0;
    edit.calibAlignAxis = false;
    edit.tool = SketchTool::CalibrateImage;
  }
  ImGui::SameLine();
  if (ImGui::Button("Delete")) {
    DeleteReferenceImageAction(state, img->id); // feature replaced
    edit.selectedImageId = 0;
    edit.tool = SketchTool::Select;
    ImGui::End();
    return;
  }
  ImGui::SameLine();
  if (ImGui::Button("Close###image_close")) {
    edit.selectedImageId = 0;
    edit.tool = SketchTool::Select;
  }
  ImGui::End();
}

} // namespace

namespace {
// The Hole pattern tool's second mode, "From another part"
// (docs/modeling/holes-and-threads.md#in-the-gui): the project's patterns by
// part -- in an in-context edit, the neighbours' -- one row each. Choosing
// one makes the next anchor pick a copy of it instead of a layout of the
// tool's own.
void DrawPatternCopyChoice(AppState& state) {
  const std::vector<PatternSource> sources = PatternSourceCandidates(state);
  const bool inContext = state.inContext.assemblySlotId != 0;
  ImGui::Separator();
  ImGui::TextDisabled(inContext ? "Or copy a neighbour's pattern:"
                                : "Or copy another part's pattern:");
  if (sources.empty())
    ImGui::TextDisabled(inContext ? "(no neighbour has a hole pattern)"
                                  : "(no other part has a hole pattern)");
  AppState::PatternCopyChoice& choice = state.patternCopy;
  for (const PatternSource& c : sources) {
    const std::string label =
        c.partName + " / " + c.patternName + " (" + std::to_string(c.holes) +
        (c.holes == 1 ? " hole)" : " holes)") + "###pattern_src_" +
        std::to_string(c.slotId) + "_" + std::to_string(c.patternId) + "_" +
        std::to_string(c.occurrenceId);
    const bool chosen = choice.slotId == c.slotId &&
                        choice.patternId == c.patternId &&
                        choice.occurrenceId == c.occurrenceId;
    if (ImGui::Selectable(label.c_str(), chosen)) {
      if (chosen)
        choice = {};
      else
        choice = {c.slotId, c.patternId, c.occurrenceId};
      state.sketchEdit.actionMsg.clear();
    }
  }
  if (choice.patternId != 0) {
    ImGui::PushTextWrapPos(0.0f);
    ImGui::TextUnformatted(
        choice.occurrenceId != 0
            ? "Pick the face of this part that touches it: the copy lands "
              "where the neighbour stands."
            : "Pick the face of this part the copy lands on - where you "
              "click is its origin, and the handle turns it - or a Frame in "
              "the tree.");
    ImGui::PopTextWrapPos();
  }
}
} // namespace

// The active sketch tool's session in the floating Tool window (U8a). Only
// tools with options/Apply/collected targets get a window — plain drawing
// tools are fully served by the staged prompt pill.
void DrawSketchToolWindow(AppState& state) {
  SketchEditState& edit = state.sketchEdit;

  if (edit.pickingPlane) {
    const bool hole = edit.purpose == SketchPurpose::Hole;
    const bool pattern = edit.purpose == SketchPurpose::HolePattern;
    const bool tmpl = edit.purpose == SketchPurpose::Template;
    const bool prim = edit.purpose == SketchPurpose::Primitive || tmpl;
    const std::string primPrompt =
        tmpl ? std::string("Pick a flat face or a plane for the template to "
                           "stand on. (Esc to cancel)")
             : std::string("Pick a flat face or a plane for the ") +
                   primitive::KindName(state.primitive.kind) +
                   " to stand on. (Esc to cancel)";
    BeginToolWindowFrame(state, hole      ? "Hole"
                                : pattern ? "Hole pattern"
                                : tmpl    ? "Insert template"
                                : prim
                                    ? primitive::KindName(state.primitive.kind)
                                    : "New Sketch");
    ImGui::TextWrapped(
        "%s",
        hole      ? "Step 1 of 3 - pick the FLAT face to drill into. (Esc to "
                    "cancel)"
        : pattern ? "Step 1 of 3 - pick the FLAT face the joint's holes go "
                    "through, or a Frame or datum plane in the tree. (Esc to "
                    "cancel)"
        : prim    ? primPrompt.c_str()
               : "Pick a plane or a model face to sketch on. (Esc to cancel)");
    if (pattern)
      DrawPatternCopyChoice(state);
    if ((prim || pattern) && !edit.actionMsg.empty()) {
      ImGui::PushTextWrapPos(0.0f);
      ImGui::TextColored(ImVec4(0.85f, 0.75f, 0.40f, 1.0f), "%s",
                         edit.actionMsg.c_str());
      ImGui::PopTextWrapPos();
    }
    if (ImGui::Button("Cancel")) {
      edit = SketchEditState{};
      state.patternCopy = {};
    }
    ImGui::End();
    return;
  }

  SketchFeature* sketch = ResolveActiveSketch(state);
  if (!sketch)
    return;

  // Derived-op edit session (double-click an Operations row in the Model
  // panel): pattern parameter editors / linked-copy break-link — the same
  // window the op's creating tool used.
  if (edit.editOpIndex >= 0) {
    if (static_cast<size_t>(edit.editOpIndex) >= sketch->derived.size()) {
      edit.editOpIndex = -1; // the op vanished (undo/delete)
      edit.opPickSources = edit.opPickAxis = false;
    } else {
      DrawOpEditSession(state, *sketch);
      return;
    }
  }

  const bool hasSession =
      edit.tool == SketchTool::Mirror || edit.tool == SketchTool::Fillet ||
      edit.tool == SketchTool::Pattern || edit.tool == SketchTool::Offset ||
      edit.tool == SketchTool::CalibrateImage ||
      edit.tool == SketchTool::Dimension || edit.tool == SketchTool::Image ||
      edit.tool == SketchTool::Text;
  if (!hasSession) {
    // The Scan relations session takes the window while no drawing tool
    // has one (ui/ScanRelations.h).
    if (edit.relationsOpen && !sketch->traced.empty()) {
      DrawScanRelationsSession(state, *sketch);
      return;
    }
    edit.litEntities.clear();
    // A Hole session gets a window of its own while placing centres — but
    // only when no per-tool session owns the window, so switching to e.g.
    // Pattern (to array the centres) still shows Pattern's options.
    if (IsHolePurpose(edit.purpose)) {
      const bool pattern = edit.purpose == SketchPurpose::HolePattern;
      size_t centres = 0;
      for (const sketch::Entity& e : sketch->entities)
        if (std::get_if<sketch::Point>(&e) != nullptr)
          centres++;
      BeginToolWindowFrame(state, pattern ? "Hole pattern" : "Hole");
      ImGui::TextWrapped(pattern
                             ? "Step 2 of 3 - click the joint's hole centres."
                             : "Step 2 of 3 - click the hole centres on the "
                               "face.");
      ImGui::Text("Centres: %zu", centres);
      bool toOptions = false, cancel = false;
      ImGui::BeginDisabled(centres == 0);
      if (ImGui::Button(pattern ? "Thread and holes (Enter)###hole_options"
                                : "Hole options (Enter)###hole_options"))
        toOptions = true;
      ImGui::EndDisabled();
      ImGui::SameLine();
      if (ImGui::Button("Cancel"))
        cancel = true;
      ImGui::End();
      // Both tear the session down, so act after End() (the image-session
      // rule).
      if (toOptions)
        BeginSketchHole(state);
      else if (cancel)
        CancelHoleSession(state);
    }
    return;
  }

  // The image session needs its image; if it vanished (undo), close.
  if (edit.tool == SketchTool::Image) {
    DrawImageSession(state, *sketch);
    return;
  }

  // Selection-count row, slot-style: the tool's source geometry.
  const auto geometryRow = [&](const char* label) {
    ImGui::AlignTextToFramePadding();
    ImGui::TextUnformatted(label);
    ImGui::SameLine(ImGui::GetFontSize() * 7.0f);
    if (edit.selected.empty())
      ImGui::TextDisabled("(click or box-select)");
    else
      ImGui::Text("%zu selected", edit.selected.size());
  };

  edit.litEntities.clear();
  switch (edit.tool) {
  case SketchTool::Mirror: {
    BeginToolWindowFrame(state, "Mirror");
    // Clickable step rows: pick which step you're editing.
    // The active step shows in the accent color; a tap in empty viewport
    // space also advances geometry → axis.
    const auto stepRow = [&](const char* label, const std::string& value,
                             const char* id, bool active, bool enabled) {
      ImGui::AlignTextToFramePadding();
      ImGui::TextUnformatted(label);
      ImGui::SameLine(ImGui::GetFontSize() * 7.0f);
      if (active) {
        const ImVec4 accent = ImGui::GetStyleColorVec4(ImGuiCol_NavCursor);
        ImGui::PushStyleColor(ImGuiCol_Button,
                              ImVec4(accent.x, accent.y, accent.z, 0.35f));
        ImGui::PushStyleColor(ImGuiCol_ButtonHovered,
                              ImVec4(accent.x, accent.y, accent.z, 0.55f));
      }
      const bool clicked =
          ImGui::Button((value + id).c_str(),
                        ImVec2(ImGui::GetFontSize() * 14.0f, 0.0f)) &&
          enabled;
      if (active)
        ImGui::PopStyleColor(2);
      return clicked;
    };
    if (stepRow("Geometry",
                edit.selected.empty()
                    ? "(click or box-select)"
                    : std::to_string(edit.selected.size()) + " selected",
                "###mirrorGeom", !edit.mirrorAxisPhase, true)) {
      edit.mirrorAxisPhase = false; // back to collecting
    }
    if (stepRow("Axis",
                edit.mirrorAxisPhase ? "(click an axis line)"
                                     : "(click here or tap empty space)",
                "###mirrorAxis", edit.mirrorAxisPhase,
                !edit.selected.empty())) {
      edit.mirrorAxisPhase = true;
    }
    ImGui::Checkbox("Linked##gen", &edit.linkGenerative);
    if (ImGui::IsItemHovered())
      ImGui::SetTooltip("Add symmetry constraints so the mirror tracks edits "
                        "(off = one-shot copy)");
    break;
  }
  case SketchTool::Fillet:
    // What to do is the prompt pill's alone (docs/ui/tool-sessions.md):
    // the window holds the radius and what it applies to.
    BeginToolWindowFrame(state, "Sketch Fillet");
    if (edit.filletRadius <= 0.0)
      FilletToolActivated(state);
    ImGui::SetNextItemWidth(90);
    ExprDragDouble(state, "Radius##fillet", &edit.filletRadius, 0.02f, 1e-6,
                   1e6, "%.3f");
    // The number above is the NEXT fillet's radius — an existing fillet does
    // not follow it, which reads as "the box does nothing" the first time.
    // The arc stays tangent-constrained, so a radius dimension resizes it.
    ImGui::TextDisabled("Applies to the next corner. To resize an existing\n"
                        "fillet, put a Dimension on its arc.");
    break;
  case SketchTool::Pattern: {
    BeginToolWindowFrame(state, "Sketch Pattern");
    geometryRow("Geometry");
    ImGui::RadioButton("Linear", !edit.patternCircular);
    if (ImGui::IsItemClicked())
      edit.patternCircular = false;
    ImGui::SameLine();
    ImGui::RadioButton("Circular", edit.patternCircular);
    if (ImGui::IsItemClicked())
      edit.patternCircular = true;
    // Each field keeps a typed expression: a linked pattern is bound to it
    // (docs/sketching/README.md#patterns-that-are-expressions).
    const auto count = [&](const char* label, int& c, std::string& text,
                           double lo) {
      double v = c;
      ImGui::SetNextItemWidth(90);
      if (!ExprBoundDrag(state, label, &v, &text, 0.1f, lo, 1000.0, "%.0f"))
        return;
      if (v != std::round(v)) { // a count is whole, never rounded
        edit.actionMsg = std::string(label) +
                         ": a count is a whole number, and this comes out " +
                         std::to_string(v);
        text.clear();
        return;
      }
      c = static_cast<int>(std::lround(v));
    };
    const auto pair = [&](const char* label, glm::dvec2& v,
                          std::array<std::string, 2>& texts) {
      static const char* kAxes[] = {" u##pat", " v##pat"};
      bool changed = false;
      for (int k = 0; k < 2; k++) {
        const std::string row = std::string(label) + kAxes[k];
        ImGui::SetNextItemWidth(90);
        changed |= ExprBoundDrag(state, row.c_str(), &v[k],
                                 &texts[static_cast<size_t>(k)], 0.05f, 0.0,
                                 0.0, "%.3f");
      }
      return changed;
    };
    count("Count##pat", edit.patternCount, edit.patternCountExpr, 2.0);
    if (!edit.patternCircular) {
      pair("Step", edit.patternStep, edit.patternStepExpr);
      // Second grid direction (v50): rows = 1 keeps the pattern a row.
      count("Rows##pat", edit.patternCount2, edit.patternCount2Expr, 1.0);
      if (edit.patternCount2 > 1)
        pair("Row step", edit.patternStep2, edit.patternStep2Expr);
    } else {
      // Centre: type coordinates, or Pick a sketch point — picking an
      // entity point stores its REFERENCE so the pattern tracks it (v51).
      if (pair("Centre", edit.patternCenter, edit.patternCenterExpr))
        edit.patternCenterRef = {0, 0}; // typing detaches the reference
      ImGui::SameLine();
      if (edit.patternPickCenter)
        ImGui::PushStyleColor(ImGuiCol_Button,
                              ImGui::GetStyleColorVec4(ImGuiCol_ButtonActive));
      if (ImGui::Button("Pick###patCenterPick"))
        edit.patternPickCenter = !edit.patternPickCenter;
      if (edit.patternPickCenter)
        ImGui::PopStyleColor();
      if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Click a sketch point to centre on (a point keeps "
                          "the pattern tracking it)");
      if (edit.patternCenterRef.entity != 0)
        ImGui::TextDisabled("Centred on point of entity %u",
                            edit.patternCenterRef.entity);
      ImGui::SetNextItemWidth(90);
      ExprBoundDrag(state, "Angle##pat", &edit.patternAngleDeg,
                    &edit.patternAngleExpr, 0.5f, -360.0, 360.0, "%.1f deg");
    }
    ImGui::Checkbox("Linked##pat", &edit.linkGenerative);
    ImGui::Separator();
    ImGui::BeginDisabled(edit.selected.empty());
    if (ImGui::Button("Apply##pat"))
      ApplyPattern(state);
    ImGui::EndDisabled();
    break;
  }
  case SketchTool::Offset:
    BeginToolWindowFrame(state, "Offset");
    geometryRow("Loop");
    ImGui::SetNextItemWidth(90);
    ExprDragDouble(state, "Distance##off", &edit.offsetDistance, 0.02f, -1e6,
                   1e6, "%.3f");
    ImGui::SameLine();
    ImGui::Checkbox("Round corners##off", &edit.offsetJoinArc);
    ImGui::Separator();
    ImGui::BeginDisabled(edit.selected.empty());
    if (ImGui::Button("Apply##off"))
      ApplyOffset(state);
    ImGui::EndDisabled();
    break;
  case SketchTool::CalibrateImage:
    BeginToolWindowFrame(state, "Calibrate Image");
    if (edit.calibStage < 2) {
      ImGui::TextWrapped("Click two points on the image a known distance apart "
                         "(e.g. the ends of a printed dimension).");
    } else {
      ImGui::TextUnformatted("Real distance between the two points:");
      ImGui::SetNextItemWidth(120);
      ExprInputDouble(state, "##calibdist", &edit.calibDistance, "%.4g");
      ImGui::Checkbox("Align to axis", &edit.calibAlignAxis);
      if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Also rotate the image so the two points sit on the "
                          "horizontal axis");
      if (ImGui::Button("Apply##calib")) {
        CalibrateReferenceImageAction(state, edit.calibImageId, edit.calibP1,
                                      edit.calibP2, edit.calibDistance,
                                      edit.calibAlignAxis);
        edit.calibStage = 0;
        edit.calibImageId = 0;
        edit.tool = SketchTool::Select;
        ImGui::End(); // the commit replaced the feature — redraw next frame
        return;
      }
      ImGui::SameLine();
      if (ImGui::Button("Re-pick##calib"))
        edit.calibStage = 0;
    }
    break;
  case SketchTool::Dimension: {
    BeginToolWindowFrame(state, "Dimension");
    if (edit.dimPlacing) {
      ImGui::TextDisabled("Click to place the dimension");
    } else if (edit.selected.empty()) {
      ImGui::TextDisabled("Pick points/lines/curves to dimension");
    } else {
      // Accumulated targets, each removable (kept in lockstep with the
      // parallel dimPickBody flags).
      for (size_t i = 0; i < edit.selected.size(); i++) {
        ImGui::PushID(static_cast<int>(i));
        if (ImGui::SmallButton("x")) {
          edit.selected.erase(edit.selected.begin() + static_cast<long>(i));
          if (i < edit.dimPickBody.size())
            edit.dimPickBody.erase(edit.dimPickBody.begin() +
                                   static_cast<long>(i));
          ImGui::PopID();
          break;
        }
        ImGui::SameLine();
        const bool body = i < edit.dimPickBody.size() && edit.dimPickBody[i];
        ImGui::Text("%s of entity %u", body ? "body" : "point",
                    edit.selected[i].entity);
        ImGui::PopID();
      }
    }
    break;
  }
  case SketchTool::Text: {
    // What the next click places -- and, once one is placed (or a selected
    // label armed the tool), that label's own fields: each committed change
    // is one undo record (docs/sketching/README.md#text).
    BeginToolWindowFrame(state, "Text");
    bool changed = false;
    char buf[256];
    std::snprintf(buf, sizeof(buf), "%s", edit.textString.c_str());
    ImGui::SetNextItemWidth(ImGui::GetFontSize() * 14.0f);
    if (ImGui::InputText("Text###tx_text", buf, sizeof(buf)))
      edit.textString = buf;
    changed |= ImGui::IsItemDeactivatedAfterEdit();
    ImGui::SetNextItemWidth(ImGui::GetFontSize() * 6.0f);
    changed |= ExprInputDouble(state, "Cap height (mm)###tx_height",
                               &edit.textHeight, "%.3g");
    const std::vector<std::string>& fonts = sketch::TextFontNames();
    const int fontIdx =
        std::clamp(edit.textFont, 0, static_cast<int>(fonts.size()) - 1);
    ImGui::SetNextItemWidth(ImGui::GetFontSize() * 8.0f);
    if (ImGui::BeginCombo("Font###tx_font",
                          fonts[static_cast<size_t>(fontIdx)].c_str())) {
      for (int i = 0; i < static_cast<int>(fonts.size()); i++) {
        const std::string& name = fonts[static_cast<size_t>(i)];
        const std::string label =
            name +
            (sketch::IsStrokeFont(name) ? " (single stroke)" : " (outline)");
        if (ImGui::Selectable(label.c_str(), edit.textFont == i)) {
          edit.textFont = i;
          changed = true;
        }
      }
      ImGui::EndCombo();
    }
    const char* hWords[] = {"left", "center", "right"};
    const char* vWords[] = {"baseline", "bottom", "middle", "top"};
    ImGui::SetNextItemWidth(ImGui::GetFontSize() * 6.0f);
    changed |= ImGui::Combo("###tx_halign", &edit.textHAlign, hWords, 3);
    ImGui::SameLine();
    ImGui::SetNextItemWidth(ImGui::GetFontSize() * 6.0f);
    changed |= ImGui::Combo("Align###tx_valign", &edit.textVAlign, vWords, 4);
    if (!edit.textError.empty()) {
      ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.0f, 0.45f, 0.35f, 1.0f));
      ImGui::TextWrapped("%s", edit.textError.c_str());
      ImGui::PopStyleColor();
    }
    ImGui::TextDisabled(edit.textEditId != 0
                            ? "Editing the placed label - click to place "
                              "another"
                            : "Click in the sketch to place the label");
    if (changed && edit.textEditId != 0) {
      ImGui::End(); // the commit replaces the feature: act after End()
      ApplyTextEdit(state);
      return;
    }
    break;
  }
  default:
    return; // unreachable (hasSession gate)
  }
  ImGui::End();
}

// Persistent sketch sections at the bottom of the Model panel while editing
// (U8a): reference images, constraint list, linked patterns, linked copies.
// The old Status section is gone — the DOF pill already says it.
void DrawSketchModelSections(AppState& state) {
  SketchEditState& edit = state.sketchEdit;
  size_t index = 0;
  SketchFeature* sketch = ResolveActiveSketch(state, &index);
  if (!sketch)
    return;

  // Operations: the sketch's transform-like ops — reference images,
  // patterns, linked copies, linked mirrors — as tree-style rows;
  // double-click opens the op's edit session in the Tool window (same
  // grammar as the model feature tree). Inserting images lives on the
  // sketch toolbar. Always shown while editing so the section is
  // discoverable.
  {
    ImGui::SeparatorText("Operations");
    if (sketch->images.empty() && sketch->derived.empty())
      ImGui::TextDisabled("None yet (patterns, linked copies, images)");
    for (const sketch::ReferenceImage& img : sketch->images) {
      char label[96];
      std::snprintf(label, sizeof(label),
                    ICON_FA_IMAGE "  Image %u (%dx%d)###img%u", img.id,
                    img.widthPx, img.heightPx, img.id);
      const bool open =
          edit.tool == SketchTool::Image && edit.selectedImageId == img.id;
      if (ImGui::Selectable(label, open,
                            ImGuiSelectableFlags_AllowDoubleClick) &&
          ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left)) {
        edit.selectedImageId = img.id;
        edit.tool = SketchTool::Image;
      }
    }
    for (size_t i = 0; i < sketch->derived.size(); i++) {
      const sketch::DerivedOp& op = sketch->derived[i];
      char label[96];
      if (op.kind == sketch::DerivedKind::LinkedCopy) {
        std::snprintf(label, sizeof(label), ICON_FA_LINK "  Linked copy (%zu)",
                      op.sourceIds.size());
      } else if (op.kind == sketch::DerivedKind::Mirror) {
        // The glyph of the tool that made the row (ui/Icons.h).
        std::snprintf(label, sizeof(label), "%s  Mirror (%zu)",
                      CommandIcon("sketch.mirror"), op.sourceIds.size());
      } else {
        std::snprintf(label, sizeof(label), "%s  %s pattern (x%d)",
                      CommandIcon("sketch.pattern"),
                      op.kind == sketch::DerivedKind::CircularPattern
                          ? "Circular"
                          : "Linear",
                      op.count.value);
      }
      // Highlight the op whose instance/source is currently selected.
      bool opSelected = false;
      for (const auto& r : edit.selected) {
        for (const auto& in : op.instances)
          opSelected |= (in.genId == r.entity);
        for (uint32_t sid : op.sourceIds)
          opSelected |= (sid == r.entity);
      }
      const bool open = edit.editOpIndex == static_cast<int>(i);
      if (opSelected && !open)
        ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.0f, 0.85f, 0.4f, 1.0f));
      const std::string id = std::string(label) + "###op" + std::to_string(i);
      if (ImGui::Selectable(id.c_str(), open,
                            ImGuiSelectableFlags_AllowDoubleClick) &&
          ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left)) {
        edit.editOpIndex = static_cast<int>(i);
        edit.opPickSources = edit.opPickAxis = false;
      }
      if (opSelected && !open)
        ImGui::PopStyleColor();
    }
    if (!sketch->images.empty() || !sketch->derived.empty())
      ImGui::TextDisabled("Double-click to edit");
  }

  // Constraint management (relational buttons live on the toolbar; the DOF
  // status lives in the pill). Conflicts still flagged here beside the list.
  if (!sketch->constraints.empty()) {
    ImGui::SeparatorText("Constraints");
    if (!edit.conflictingConstraints.empty())
      ImGui::TextColored(ImVec4(1.0f, 0.4f, 0.4f, 1.0f), "%zu conflicting",
                         edit.conflictingConstraints.size());
    if (ImGui::TreeNode("Constraints##list")) {
      std::set<size_t> bad(edit.conflictingConstraints.begin(),
                           edit.conflictingConstraints.end());
      int toDelete = -1, toToggle = -1;
      for (size_t i = 0; i < sketch->constraints.size(); i++) {
        ImGui::PushID(static_cast<int>(i));
        const sketch::Constraint& con = sketch->constraints[i];
        if (ImGui::SmallButton("x"))
          toDelete = static_cast<int>(i);
        ImGui::SameLine();
        const char* name = ConstraintKindName(con.kind);
        if (bad.count(i))
          ImGui::TextColored(ImVec4(1.0f, 0.4f, 0.4f, 1.0f), "%s", name);
        else if (con.driven)
          ImGui::TextColored(DrivenDimensionColor(), "(%s)", name);
        else
          ImGui::TextUnformatted(name);
        // A dimension switches between driving and driven here, as on its
        // label's context menu (docs/sketching/README.md#gui).
        if (sketch::IsDimension(con.kind)) {
          // One column for every row's toggle, at the row's own height.
          ImGui::SameLine(ImGui::GetFontSize() * 8.5f);
          ImGui::PushStyleVar(ImGuiStyleVar_FramePadding,
                              ImVec2(ImGui::GetStyle().FramePadding.x, 0.0f));
          bool driven = con.driven;
          if (ImGui::Checkbox("Driven", &driven))
            toToggle = static_cast<int>(i);
          ImGui::PopStyleVar();
        }
        ImGui::PopID();
      }
      ImGui::TreePop();
      if (toDelete >= 0) {
        // DeleteConstraint commits a ModifyFeatureCommand, replacing the
        // active feature — `sketch` dangles; redraw next frame.
        DeleteConstraint(state, static_cast<size_t>(toDelete));
        return;
      }
      if (toToggle >= 0) {
        // Same: SetConstraintDriven replaces the feature.
        const auto i = static_cast<size_t>(toToggle);
        SetConstraintDriven(state, i, !sketch->constraints[i].driven);
        return;
      }
    }
  }
}

// Add once a body exists; the first extrude starts the solid.
static ExtrudeMode DefaultBodyMode(const AppState& state) {
  return (state.document && !state.document->GetBodies().empty())
             ? ExtrudeMode::Add
             : ExtrudeMode::NewBody;
}

// U8b select-first: the loops containing any selected entity become the
// feature's regions — select a profile, hit Extrude, only that region
// fills. Nothing selected (or everything) = whole sketch (empty regions,
// today's behavior).
static std::vector<std::vector<uint32_t>>
RegionsFromSelection(const SketchFeature& sketch,
                     const std::vector<sketch::PointRef>& selected) {
  if (selected.empty())
    return {};
  std::set<uint32_t> selIds;
  for (const sketch::PointRef& r : selected)
    selIds.insert(r.entity);
  const std::vector<sketch::Loop> loops = sketch::BuildLoops(sketch.entities);
  std::vector<std::vector<uint32_t>> regions;
  for (const sketch::Loop& loop : loops) {
    std::vector<uint32_t> ids = sketch::LoopEntityIds(loop);
    for (uint32_t id : ids) {
      if (selIds.count(id)) {
        // The loop's whole pattern/mirror family rides along: a selected
        // bolt-circle hole means the bolt circle, not one fifth of it.
        for (std::vector<uint32_t>& r : sketch.SiblingRegions(ids))
          if (std::find(regions.begin(), regions.end(), r) == regions.end())
            regions.push_back(std::move(r));
        break;
      }
    }
  }
  if (regions.empty() || regions.size() == loops.size())
    return {}; // selection hit no loop / every loop: whole sketch
  return regions;
}

double
DefaultExtrudeDistance(const std::vector<Body>& bodies,
                       const SketchFeature& sketch, int mode,
                       const std::vector<std::vector<uint32_t>>& regions) {
  if (mode == std::to_underlying(ExtrudeMode::Cut)) {
    const glm::dvec3 n = sketch.plane.GetNormal();
    double lo = DBL_MAX, hi = -DBL_MAX;
    for (const Body& b : bodies) {
      if (!b.shape.IsValid())
        continue;
      glm::dvec3 bmin, bmax;
      BodyBounds(b, bmin, bmax, /*tight=*/true);
      for (int c = 0; c < 8; c++) {
        const glm::dvec3 corner((c & 1) ? bmax.x : bmin.x,
                                (c & 2) ? bmax.y : bmin.y,
                                (c & 4) ? bmax.z : bmin.z);
        lo = std::min(lo, glm::dot(corner, n));
        hi = std::max(hi, glm::dot(corner, n));
      }
    }
    if (hi > lo)
      return hi - lo;
  }
  // The profile is what its closed loops enclose -- the regions picked, when
  // some are; construction geometry and stray open chains are no part of
  // the solid.
  std::set<uint32_t> inLoops;
  if (!regions.empty()) {
    for (const std::vector<uint32_t>& region : regions)
      inLoops.insert(region.begin(), region.end());
  } else {
    for (const sketch::Loop& loop : sketch::BuildLoops(sketch.entities))
      for (uint32_t id : sketch::LoopEntityIds(loop))
        inLoops.insert(id);
  }
  double ulo = DBL_MAX, uhi = -DBL_MAX, vlo = DBL_MAX, vhi = -DBL_MAX;
  for (const sketch::Entity& e : sketch.entities) {
    if (inLoops.count(sketch::EntityId(e)) == 0)
      continue;
    for (const glm::dvec2& p : sketch::TessellateEntity(e)) {
      ulo = std::min(ulo, p.x);
      uhi = std::max(uhi, p.x);
      vlo = std::min(vlo, p.y);
      vhi = std::max(vhi, p.y);
    }
  }
  const double smaller = std::min(uhi - ulo, vhi - vlo);
  if (smaller > 0.0)
    return RoundDown125(smaller);
  return 1.0; // a profile with no extent extrudes to nothing at any distance
}

void BeginExtrudeOfSketch(AppState& state, SketchFeature& sketch,
                          std::vector<std::vector<uint32_t>> regions) {
  const int n = static_cast<int>(state.document->FeatureCount()) + 1;
  const ExtrudeMode mode = DefaultBodyMode(state);
  auto ext = std::make_unique<ExtrudeFeature>(
      "Extrude " + std::to_string(n), sketch.GetId(),
      DefaultExtrudeDistance(state.document->GetBodies(), sketch,
                             std::to_underlying(mode), regions),
      mode);
  ext->regions = std::move(regions);
  BeginPreviewFeature(state, std::move(ext));
}

SketchFeature* ClosedProfileSketch(AppState& state) {
  if (!state.document)
    return nullptr;
  const auto closed = [](Feature* f) -> SketchFeature* {
    auto* sk = dynamic_cast<SketchFeature*>(f);
    if (sk == nullptr || sketch::BuildLoops(sk->entities).empty())
      return nullptr;
    return sk;
  };
  // Select-first, then the most recent usable sketch (the CreateRib rule).
  if (SketchFeature* sel = closed(SelectedFeature(state)))
    return sel;
  for (size_t i = state.document->FeatureCount(); i > 0; i--)
    if (SketchFeature* sk = closed(state.document->GetFeature(i - 1)))
      return sk;
  return nullptr;
}

void BeginSketchExtrude(AppState& state) {
  SketchEditState& edit = state.sketchEdit;
  SketchFeature* sketch = ResolveActiveSketch(state);
  if (sketch == nullptr)
    return;
  if (sketch::BuildLoops(sketch->entities).empty()) {
    // Refused where the user is looking: the open ends are already marked
    // (docs/sketching/README.md#open-ends).
    const std::string where =
        sketch::OpenEndsWords(sketch::OpenEnds(sketch->entities));
    edit.actionMsg =
        "Not extruded: the sketch has no closed profile" +
        (where.empty() ? std::string() : " -- " + where + ", marked in red");
    return;
  }
  auto regions = RegionsFromSelection(*sketch, edit.selected);
  SketchFeature& sk = *sketch;
  edit = SketchEditState{}; // exit sketch mode so the solid + dialog show
  BeginExtrudeOfSketch(state, sk, std::move(regions));
}

void BeginRevolveOfSketch(AppState& state, SketchFeature& sketch,
                          std::vector<std::vector<uint32_t>> regions) {
  const int n = static_cast<int>(state.document->FeatureCount()) + 1;
  // Default the axis to the sketch's sole construction line if it has
  // exactly one; else a world axis that LIES IN the sketch's plane.
  //
  // It used to default to Y unconditionally, which is not in the plane of a
  // top-plane (XZ) sketch — so a revolve started there was born broken
  // ("revolve axis is not in the sketch plane") with nothing picked wrong.
  // Found by the U10 defaults gate.
  AxisRef axis;
  {
    const glm::dvec3 n = sketch.plane.GetNormal();
    // In-plane means perpendicular to the normal. Prefer the plane's own U
    // direction, then V, then whichever world axis is most perpendicular.
    const glm::dvec3 candidates[3] = {glm::dvec3(1, 0, 0), glm::dvec3(0, 1, 0),
                                      glm::dvec3(0, 0, 1)};
    const AxisRef::Kind kinds[3] = {AxisRef::Kind::X, AxisRef::Kind::Y,
                                    AxisRef::Kind::Z};
    int best = 1; // Y, the historical default
    double bestScore = -1.0;
    for (int i = 0; i < 3; i++) {
      if (std::abs(glm::dot(candidates[i], n)) > 1e-3)
        continue; // not in the plane
      // Among in-plane axes, the one closest to the sketch's V direction
      // makes the familiar "spin the profile about its vertical" default.
      const double score =
          std::abs(glm::dot(candidates[i], sketch.plane.GetVAxis()));
      if (score > bestScore) {
        bestScore = score;
        best = i;
      }
    }
    axis.kind = kinds[best];
  }
  uint32_t soleConstructionLine = 0;
  int constructionLines = 0;
  for (const auto& e : sketch.entities) {
    const auto* line = std::get_if<sketch::Line>(&e);
    if (line != nullptr && line->construction) {
      soleConstructionLine = line->id;
      constructionLines++;
    }
  }
  if (constructionLines == 1) {
    axis.kind = AxisRef::Kind::SketchLine;
    axis.sketchId = sketch.GetId();
    axis.entityId = soleConstructionLine;
  }
  auto rev = std::make_unique<RevolveFeature>("Revolve " + std::to_string(n),
                                              sketch.GetId(), 360.0,
                                              DefaultBodyMode(state));
  rev->axis = axis;
  rev->regions = std::move(regions);
  BeginPreviewFeature(state, std::move(rev));
}

namespace {
// The face being drilled, measured: a face-attached sketch carries the
// face's outline as construction geometry, so its extent IS the face's.
// Zero when the sketch has no such outline (a plane sketch, say).
glm::dvec2 FaceExtent(const SketchFeature& sketch) {
  glm::dvec2 lo(1e30), hi(-1e30);
  bool any = false;
  const auto note = [&](const glm::dvec2& p) {
    lo = glm::min(lo, glm::dvec2(p)), hi = glm::max(hi, glm::dvec2(p));
    any = true;
  };
  for (const sketch::Entity& e : sketch.entities) {
    if (const auto* l = std::get_if<sketch::Line>(&e); l && l->construction)
      note(l->a), note(l->b);
    else if (const auto* a = std::get_if<sketch::Arc>(&e); a && a->construction)
      note(a->center - glm::dvec2(a->radius)),
          note(a->center + glm::dvec2(a->radius));
    else if (const auto* c = std::get_if<sketch::Circle>(&e);
             c && c->construction)
      note(c->center - glm::dvec2(c->radius)),
          note(c->center + glm::dvec2(c->radius));
  }
  return any ? hi - lo : glm::dvec2(0.0);
}

// A first diameter for a hole in this face. The rule
// (docs/ui/tool-sessions.md#defaults-and-refusals): a default carrying
// millimetres is derived from what it acts on, never a literal. It used to be a
// literal 0.5 mm, which on an 80 x 60 plate drills something you cannot see and
// on a 5 m dock does not exist — "correct in the abstract and wrong against any
// real part" is exactly the failure that rule names.
//
// A tenth of the narrower side of the face lands on ~6 mm for a 60 mm-wide
// plate, which is a bolt hole. The fallback only applies when the face
// could not be measured at all.
double DefaultHoleDiameter(const SketchFeature& sketch) {
  const glm::dvec2 ext = FaceExtent(sketch);
  const double narrow = std::min(ext.x, ext.y);
  return narrow > 1e-6 ? narrow * 0.1 : 1.0;
}

// Hole centres placed so far in `sketch`.
size_t HolePointCount(const SketchFeature& sketch) {
  size_t n = 0;
  for (const sketch::Entity& e : sketch.entities)
    if (std::get_if<sketch::Point>(&e) != nullptr)
      n++;
  return n;
}
} // namespace

namespace {
// The Hole pattern tool's last step
// (docs/modeling/holes-and-threads.md#in-the-gui): the pattern on the
// sketch's anchor (its face, or the Frame or datum plane it is on) goes in
// as the pending companion, and a through Hole on it is the preview, its
// fit the pattern's thread at a normal clearance. The thread is derived
// from the face, never a literal: the clearance table's size whose normal
// hole is nearest the Hole tool's own first diameter. Accept commits both
// as one step.
void BeginHolePatternPreview(AppState& state, const SketchFeature& sketch,
                             uint64_t sketchId, double dia) {
  auto hp = std::make_unique<HolePatternFeature>(
      "Hole pattern " + std::to_string(state.document->FeatureCount() + 1));
  if (sketch.faceRef.IsSet())
    hp->face = sketch.faceRef;
  else
    hp->frameId = sketch.planeRef;
  hp->sketchId = sketchId;
  double best = 1e300;
  for (const std::string& sz : parts::ClearanceSizes(nullptr))
    if (const auto d =
            parts::HoleDiameter(sz, parts::Fit::Normal, 0.0, nullptr);
        d && std::abs(*d - dia) < best) {
      best = std::abs(*d - dia);
      hp->thread = sz;
    }
  state.document->AddFeature(std::move(hp));
  const uint64_t patternId =
      state.document->GetFeature(state.document->FeatureCount() - 1)->GetId();
  auto hole = std::make_unique<HoleFeature>(
      "Hole " + std::to_string(state.document->FeatureCount() + 1), 0,
      HoleKind::Simple, dia, dia * 2.0);
  hole->patternId = patternId;
  hole->fitKind = "normal";
  hole->through = true;
  BeginPreviewFeature(state, std::move(hole));
  state.pendingCompanionId = patternId;
}
} // namespace

bool CanBeginSketchHole(const AppState& state) {
  const auto* sk = dynamic_cast<const SketchFeature*>(
      state.document
          ? state.document->FindFeatureById(state.sketchEdit.activeSketchId)
          : nullptr);
  return sk != nullptr && HolePointCount(*sk) > 0;
}

void BeginSketchHole(AppState& state) {
  SketchEditState& edit = state.sketchEdit;
  SketchFeature* sketch = ResolveActiveSketch(state);
  if (sketch == nullptr)
    return;
  if (HolePointCount(*sketch) == 0) {
    edit.actionMsg = "Hole: click at least one centre point first (Esc "
                     "cancels).";
    return;
  }
  const int n = static_cast<int>(state.document->FeatureCount()) + 1;
  const uint64_t sketchId = edit.activeSketchId;
  const bool pattern = edit.purpose == SketchPurpose::HolePattern;
  edit = SketchEditState{}; // exit sketch mode so the preview + dialog show
  const double dia = DefaultHoleDiameter(*sketch);
  if (pattern) {
    BeginHolePatternPreview(state, *sketch, sketchId, dia);
    return;
  }
  // Blind depth follows the diameter (2x is an ordinary tapped depth) so it
  // is derived too — it only shows once "Through all" is unticked.
  auto hole = std::make_unique<HoleFeature>(
      "Hole " + std::to_string(n), sketchId, HoleKind::Simple, dia, dia * 2.0);
  hole->through = true; // the bolt-hole default; the dialog offers a depth
  BeginPreviewFeature(state, std::move(hole));
}

void CancelHoleSession(AppState& state) {
  size_t index = 0;
  SketchFeature* sketch = ResolveActiveSketch(state, &index);
  // Discard the auto-created sketch only when the user drew nothing in it —
  // a face-attached sketch's projected outline does not count as their work.
  const bool discard = sketch != nullptr && !HasUserGeometry(*sketch);
  state.sketchEdit = SketchEditState{};
  if (discard)
    state.commands->Execute(std::make_unique<RemoveFeatureCommand>(index),
                            *state.document);
  state.selection.Clear();
}

void BeginSketchRevolve(AppState& state) {
  SketchEditState& edit = state.sketchEdit;
  SketchFeature* sketch = ResolveActiveSketch(state);
  if (sketch == nullptr || sketch::BuildLoops(sketch->entities).empty())
    return;
  auto regions = RegionsFromSelection(*sketch, edit.selected);
  SketchFeature& sk = *sketch;
  edit = SketchEditState{};
  BeginRevolveOfSketch(state, sk, std::move(regions));
}

} // namespace ui
