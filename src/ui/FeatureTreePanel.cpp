// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/FeatureTreePanel.h"
#include "core/Units.h"
#include "ui/BackgroundJobs.h"
#include "ui/CreateActions.h" // HolePatternOnFrame
#include "ui/DerivedActions.h"
#include "ui/DockLayout.h" // PanelHeading
#include "ui/ExprInput.h"
#include "ui/FeatureBuildJob.h"
#include "ui/PanelTitles.h"
#include "ui/TemplateActions.h"
#include "ui/TemplatePanel.h"
#include "ui/TextFit.h"
#include "ui/Widgets.h"
#include <algorithm>

#include "cad/CADMaterials.h"
#include "cad/SketchPlane.h"
#include "core/Command.h"
#include "core/DatumFrame.h" // UnpublishedFrames (published Frame rows)
#include "core/Feature.h"
#include "core/MassProps.h" // Measure::MassOfBodies (mass-props section)
#include "core/features/DatumPlaneFeature.h"
#include "core/features/DerivedFeature.h"
#include "core/features/ExtrudeFeature.h"
#include "core/features/FilletFeature.h"
#include "core/features/FrameFeature.h"
#include "core/features/SketchFeature.h"
#include "core/features/TemplateFeature.h"
#include "core/io/Serialization.h"
#include "render/Camera.h"
#include "ui/FeatureEditor.h" // ArmSlot (blend edge re-pick)
#include "ui/Icons.h"
#include "ui/ListSelection.h"     // ListRowClicked / DeleteSelection
#include "ui/PrimitiveTool.h"     // a plane row answers the primitive pick
#include "ui/SelectionPipeline.h" // SelectFeature / SelectedFeatureId
#include "ui/SketchInteraction.h"
#include "ui/SketchToolbar.h" // DrawSketchModelSections (U8a)

#include "IconsFontAwesome6.h"
#include "imgui.h"

#include <cfloat>
#include <cmath>
#include <cstdio>
#include <unordered_map>
#include <vector>

namespace ui {

namespace {

// Mass properties for the active part, shown on demand (the OCC volume-props
// pass isn't per-frame cheap, so it's cached by document version). When the
// section is open the document's center of mass is stamped into AppState so
// the viewport draws a CoG marker. Lives at the bottom of the Model panel
// (U7e — was the Properties panel's last tenant).
void DrawMassPropertiesSection(AppState& state) {
  state.showCog = false;
  if (!state.document || state.document->GetBodies().empty())
    return;
  ImGui::Spacing();
  if (!SectionHeader("Mass properties"))
    return;

  static Measure::DocumentMass cache;
  static const void* cachedDoc = nullptr;
  static uint64_t cachedVersion = UINT64_MAX;
  static bool cachedOk = false;
  // The save stamp, not the Version: a part mass, a mass override and the
  // source's catalogue mass move what the part weighs without a rebuild.
  const uint64_t version = state.document->SaveStamp();
  if (cachedDoc != static_cast<const void*>(state.document.get()) ||
      cachedVersion != version) {
    const auto m = Measure::MassOfPart(*state.document);
    cachedOk = m.has_value();
    if (cachedOk)
      cache = *m;
    cachedDoc = state.document.get();
    cachedVersion = version;
  }
  if (!cachedOk) {
    ImGui::TextDisabled("Mass properties unavailable.");
    return;
  }

  TextEllipsis("Volume: " +
               units::FormatVolume(cache.volume, state.ActiveUnits()));
  double area = 0.0;
  for (const auto& b : cache.bodies)
    area += b.surfaceArea;
  ImGui::Text("Surface area: %.3f mm\xc2\xb2", area);
  if (cache.massKnown)
    ImGui::Text("Mass: %.3f g", cache.massG);
  else
    ImGui::TextDisabled("Mass: unknown (assign a material)");
  // Say when the number is not the materials' alone.
  if (!cache.overridden.empty()) {
    std::string names;
    for (const std::string& n : cache.overridden)
      names += (names.empty() ? "" : ", ") + n;
    TextDisabledWrapped("Includes a mass override: " + names);
  }
  // Where the total came from, when that is more than the materials
  // (docs/inspect/README.md#where-a-number-came-from).
  if (cache.massKnown &&
      !(cache.bySource.size() == 1 && cache.bySource.count("material"))) {
    std::string parts;
    for (const auto& [source, g] : cache.bySource) {
      char buf[64];
      snprintf(buf, sizeof buf, "%.1f g", g);
      parts += (parts.empty() ? "" : ", ") + source + " " + buf;
    }
    TextDisabledWrapped("By source: " + parts);
  }
  ImGui::Text("Center of mass:");
  ImGui::Text("  (%.3f, %.3f, %.3f)", cache.centerOfMass.x,
              cache.centerOfMass.y, cache.centerOfMass.z);

  // Draw the CoG marker in the viewport while this section is open.
  state.showCog = true;
  state.cogWorld = glm::vec3(cache.centerOfMass);
}

// Per-kind glyph for the feature tree (U5): the glyph of the command that
// makes that kind (ui/Icons.h), so a row looks like the button that made it.
const char* FeatureIcon(const std::string& type) {
  static const std::unordered_map<std::string, const char*> kCommandOf = {
      {"Sketch", "part.new_sketch"},
      {"Extrude", "part.extrude"},
      {"Revolve", "part.revolve"},
      {"Box", "part.box"},
      {"Sphere", "part.sphere"},
      {"Cylinder", "part.cylinder"},
      {"Boolean", "part.boolean"},
      {"Cradle", "part.cradle"},
      {"ConvexHull", "part.convex_hull"},
      {"Pattern", "part.pattern"},
      {"DatumPlane", "part.datum_plane"},
      {"DatumAxis", "part.datum_axis"},
      {"Frame", "part.frame"},
      {"Curve3D", "part.curve3d"},
      {"Pipe", "part.pipe"},
      {"Fillet", "part.fillet"},
      {"Chamfer", "part.chamfer"},
      {"Rib", "part.rib"},
      {"Thread", "part.thread"},
      {"Worm", "part.worm"},
      {"WormWheel", "part.worm_wheel"},
      {"CamProfile", "part.cam_profile"},
      {"SnapHook", "part.snap_hook"},
      {"Hole", "part.hole"},
      {"HolePattern", "part.hole_pattern"},
      {"Shell", "part.shell"},
      {"Draft", "part.draft"},
      {"DeleteFace", "part.delete_face"},
      {"OffsetFace", "part.offset_face"},
      {"MoveFace", "part.move_face"},
      {"ReplaceFace", "part.replace_face"},
      {"Split", "part.split"},
      {"Refine", "part.refine"},
      {"BaseFlange", "part.sheet_base_flange"},
      {"EdgeFlange", "part.sheet_edge_flange"},
      {"FlatPattern", "part.sheet_flat_pattern"},
      {"NormalCut", "part.sheet_normal_cut"},
      {"Opening", "part.hole"},
      {"CornerRelief", "part.sheet_corner_relief"},
      {"Hem", "part.sheet_hem"},
      {"Jog", "part.sheet_jog"},
      {"Fold", "part.sheet_fold"},
      {"Unfold", "part.sheet_unfold"},
      {"Refold", "part.sheet_refold"},
      {"Loft", "part.loft"},
      {"Sweep", "part.sweep"},
      {"Import", "file.import"},
      {"Derived", "part.derive"},
      {"Template", "part.template"},
      {"SweptVolume", "part.swept_volume"},
  };
  const auto it = kCommandOf.find(type);
  return it == kCommandOf.end() ? kUnknownIcon : CommandIcon(it->second);
}

// The rollback bar: a grabbable divider drawn where regeneration stops (or at
// the end of the list). Sets `dragging` while the user holds it.
PublishedFrameRefusal s_frameRefusal;

// The Frames a Template instance publishes, one row each under its own
// (docs/modeling/templates.md#in-the-gui): read off the definition, so an
// instance that is off or did not build still says what it would publish.
// A click selects the Frame as a click on its triad does; on an instance
// that publishes nothing it is refused, the reason in red under the row.
void PublishedFrameRows(AppState& state, const Document& doc,
                        const TemplateFeature& t) {
  std::vector<std::pair<uint64_t, std::string>> frames;
  for (const nlohmann::json& row : t.ExpandedRows())
    if (row.value("type", std::string{}) == "Frame")
      frames.emplace_back(row.value("id", uint64_t{0}),
                          row.value("name", std::string{}));
  if (frames.empty())
    return;
  std::string why;
  for (const datumframe::Unpublished& u : datumframe::UnpublishedFrames(doc))
    if (u.instance == t.GetId())
      why = u.why;
  ImGui::Indent(ImGui::GetFontSize() * 1.2f);
  for (const auto& [id, name] : frames) {
    if (!why.empty())
      ImGui::PushStyleColor(ImGuiCol_Text,
                            ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
    ImGui::TextUnformatted(FeatureIcon("Frame"));
    ImGui::SameLine();
    const std::string label = name + "###pubframe_" + std::to_string(id);
    if (ImGui::Selectable(
            label.c_str(),
            why.empty() &&
                IsSelected(state, SelectionItem::Kind::Feature, id))) {
      // The armed Hole pattern tool takes it as its anchor, as it takes a
      // row of the part's own Frames; refused, the tool says why too.
      const bool anchor =
          state.sketchEdit.pickingPlane &&
          state.sketchEdit.purpose == SketchPurpose::HolePattern;
      if (why.empty()) {
        s_frameRefusal = {};
        if (anchor)
          (void)HolePatternOnFrame(state, id);
        else
          state.selection.Replace({SelectionItem::Kind::Feature, id, {}});
        if (!anchor && state.slotPick.Active() &&
            IsFramePickSlot(state.slotPick.slot))
          SlotPickClicked(state, {SelectionItem::Kind::Feature, id, {}},
                          /*meshId=*/0, /*index=*/0);
      } else {
        s_frameRefusal = {id, why};
        if (anchor)
          state.sketchEdit.actionMsg = "Hole pattern: " + why;
      }
    }
    if (!why.empty())
      ImGui::PopStyleColor();
    if (ImGui::IsItemHovered())
      ImGui::SetTooltip(
          "%s", why.empty()
                    ? (t.GetName() + " / " + name +
                       ": published by the instance; an assembly names it "
                       "{instance, name}")
                          .c_str()
                    : why.c_str());
    if (s_frameRefusal.frameId == id && !s_frameRefusal.why.empty()) {
      ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.95f, 0.45f, 0.40f, 1.0f));
      ImGui::TextWrapped("%s", s_frameRefusal.why.c_str());
      ImGui::PopStyleColor();
    }
  }
  ImGui::Unindent(ImGui::GetFontSize() * 1.2f);
}

// Moves the active part's rollback bar as one undo step (none when it is
// already there).
void MoveRollback(AppState& state, int index) {
  if (state.document && state.commands)
    state.commands->Execute(std::make_unique<SetRollbackCommand>(index),
                            *state.document);
}

void RollbackBar(bool& dragging) {
  const ImVec4 accent = ImGui::GetStyleColorVec4(ImGuiCol_NavCursor);
  ImGui::PushStyleColor(ImGuiCol_Button,
                        ImVec4(accent.x, accent.y, accent.z, 0.45f));
  ImGui::PushStyleColor(ImGuiCol_ButtonHovered, accent);
  ImGui::PushStyleColor(ImGuiCol_ButtonActive, accent);
  ImGui::PushStyleVar(ImGuiStyleVar_FrameRounding, 2.0f);
  ImGui::Button("##RollbackBar", ImVec2(-FLT_MIN, 5.0f));
  ImGui::PopStyleVar();
  ImGui::PopStyleColor(3);
  if (ImGui::IsItemHovered()) {
    ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeNS);
    ImGui::SetTooltip("Rollback bar - drag to replay history up to a point");
  }
  if (ImGui::IsItemActive())
    dragging = true;
}

} // namespace

std::vector<uint64_t> FeaturesThatMadeThePick(const AppState& state) {
  std::vector<uint64_t> out;
  for (const SelectionItem& it : state.selection.items) {
    if (it.kind != SelectionItem::Kind::Face &&
        it.kind != SelectionItem::Kind::Edge)
      continue;
    if (it.element.featureId == 0)
      continue;
    if (std::find(out.begin(), out.end(), it.element.featureId) == out.end())
      out.push_back(it.element.featureId);
  }
  return out;
}

const char* FeatureRowBadge(const Feature& feature, bool rolledPast,
                            bool suppressed) {
  // Precedence matches the colour the row is already given, so the two
  // channels can never disagree: broken beats suppressed beats warned.
  // Suppressed and rolled-past are BOTH dimmed and were indistinguishable;
  // they get different glyphs, matching what their tooltips already said.
  if (suppressed)
    return ICON_FA_BAN;
  if (rolledPast)
    return ICON_FA_CLOCK_ROTATE_LEFT;
  if (!feature.GetError().empty())
    return ICON_FA_TRIANGLE_EXCLAMATION;
  if (!feature.GetWarning().empty())
    return ICON_FA_CIRCLE_EXCLAMATION; // a CIRCLE, not a smaller triangle
  return nullptr;
}

void DrawFeatureTreePanel(AppState& state) {
  BeginModelPanel();
  PanelHeading(kPanelModel);

  Document* doc = state.document.get();
  if (doc) {
    // Default geometry: the three base planes a sketch can be started on.
    // Named through SketchPlane so these rows always match the plane object
    // DefaultPlane(i) actually creates.
    ImGui::SeparatorText("Default geometry");
    // While a plane pick is armed (New Sketch, the Hole tool), these rows are
    // the pick: a single click on the NAMED plane is easier than hunting the
    // right quad in the viewport, and it used to do nothing at all.
    const bool armedForPlane = state.sketchEdit.pickingPlane;
    for (int i = 0; i < 3; i++) {
      if (ImGui::Selectable(
              SketchPlane::StandardPlaneName(static_cast<PlaneType>(i)), false,
              ImGuiSelectableFlags_AllowDoubleClick)) {
        const int n = static_cast<int>(doc->FeatureCount()) + 1;
        if (armedForPlane &&
            (state.sketchEdit.purpose == SketchPurpose::Primitive ||
             state.sketchEdit.purpose == SketchPurpose::Template)) {
          primitive::On on;
          on.world = static_cast<PlaneType>(i);
          if (std::string why = BeginPlacedOn(state, on); !why.empty())
            state.sketchEdit.actionMsg = why; // still armed
        } else if (armedForPlane &&
                   state.sketchEdit.purpose == SketchPurpose::HolePattern) {
          // No joint shares a base plane: still armed, and it says why.
          state.sketchEdit.actionMsg =
              "Hole pattern: a base plane is no anchor - pick a flat face, "
              "or a Frame in the tree.";
        } else if (armedForPlane) {
          const SketchPurpose purpose = state.sketchEdit.purpose;
          state.sketchEdit.pickingPlane = false;
          BeginSketchOnPlane(state, DefaultPlane(i),
                             "Sketch " + std::to_string(n), purpose);
        } else if (ImGui::IsMouseDoubleClicked(0)) {
          BeginSketchOnPlane(state, DefaultPlane(i),
                             "Sketch " + std::to_string(n));
        }
      }
    }
    if (armedForPlane)
      ImGui::TextDisabled("  ^ or click a plane / flat face in the viewport");

    ImGui::SeparatorText("Features");
    // A heavy feature building off the frame: the one progress bar, with
    // its cancel, where the feature is
    // (docs/ui/long-operations.md#heavy-features). The rest of the tree and the
    // viewport stay live.
    {
      const uint64_t slot = FeatureBuildSlotOf(state, doc);
      const auto track = state.featureBuilds.find(slot);
      if (const BackgroundJob* bg =
              track != state.featureBuilds.end()
                  ? FindBackgroundJobById(state, track->second.jobId)
                  : nullptr;
          bg != nullptr && !bg->reaped) {
        JobProgress jp;
        jp.status = FeatureBuildStatus(state);
        jp.fraction = bg->fraction.load();
        jp.cancellable = bg->cancellable;
        jp.cancelAsked = bg->cancel.load();
        jp.cancelId = "###feature_build_cancel";
        jp.cancelTip = "Stop building: the edit that made it is undone, or "
                       "the feature is left not built";
        if (DrawJobProgress(jp))
          CancelFeatureBuild(state, slot);
      }
    }
    // Transient refusal shown when a drag-reorder would dangle a reference
    // (fades after ~5 s). Written by the deferred-move handler below.
    static std::string moveError;
    static double moveErrorAt = -100.0;
    if (!moveError.empty()) {
      if (ImGui::GetTime() - moveErrorAt < 5.0) {
        ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.92f, 0.45f, 0.42f, 1.0f));
        ImGui::TextWrapped("%s", moveError.c_str());
        ImGui::PopStyleColor();
      } else {
        moveError.clear();
      }
    }
    const int rollback = doc->Rollback();
    // Where regeneration ACTUALLY stops — the user's bar, or the transient
    // one a sketch edit put in front of it. Rows past it really are skipped,
    // so they dim; the grabbable bar itself stays on `rollback`, since the
    // view marker is not something the user can drag.
    const int skipFrom = doc->EffectiveRollback();
    const size_t count = doc->FeatureCount();
    // Drag-reorder request captured this frame, applied after the list is
    // drawn (mutating the feature vector mid-loop invalidates iteration).
    int moveFrom = -1, moveTo = -1;
    // Inline rename (context menu > Rename): the row becomes a text field.
    static int renaming = -1;
    static char renameBuf[128];
    static bool renameFocus = false;
    // Rollback-bar drag: gap y positions collected this frame resolve the
    // drop target after the list is drawn.
    static bool draggingBar = false;
    std::vector<float> gapY; // screen y of the gap above row i; [count] = end
    // The rows as listed — what a Shift-click range spans (ListSelection.h).
    const std::vector<uint64_t> madeThePick = FeaturesThatMadeThePick(state);

    std::vector<uint64_t> featureOrder;
    featureOrder.reserve(count);
    for (size_t i = 0; i < count; i++)
      featureOrder.push_back(doc->GetFeature(i)->GetId());

    for (size_t i = 0; i < count; i++) {
      gapY.push_back(ImGui::GetCursorScreenPos().y);
      if (rollback >= 0 && i == static_cast<size_t>(rollback))
        RollbackBar(draggingBar);
      Feature* feature = doc->GetFeature(i);

      if (renaming == static_cast<int>(i)) {
        ImGui::SetNextItemWidth(-FLT_MIN);
        if (renameFocus) {
          ImGui::SetKeyboardFocusHere();
          renameFocus = false;
        }
        const bool entered =
            ImGui::InputText("##rename", renameBuf, sizeof(renameBuf),
                             ImGuiInputTextFlags_EnterReturnsTrue);
        if (entered || ImGui::IsItemDeactivatedAfterEdit()) {
          if (renameBuf[0] != '\0' && feature->GetName() != renameBuf) {
            nlohmann::json before = DocumentIO::FeatureToJson(*feature);
            feature->SetName(renameBuf);
            doc->Regenerate();
            nlohmann::json after = DocumentIO::FeatureToJson(*feature);
            state.commands->PushApplied(
                std::make_unique<ModifyFeatureCommand>(i, before, after));
          }
          renaming = -1;
        } else if (ImGui::IsItemDeactivated()) {
          renaming = -1; // escape / focus lost without an edit: cancel
        }
        continue;
      }

      // The rollback bar: features at/after the marker are skipped by
      // regeneration and render dimmed below the divider.
      const bool rolledPast =
          skipFrom >= 0 && i >= static_cast<size_t>(skipFrom);
      // Suffix keeps IDs unique and test paths stable even if names repeat
      const std::string label = feature->GetName() + "##" + std::to_string(i);
      // Datum planes double-click into a new sketch on them; sketches
      // double-click into EDIT mode (the Properties Edit Sketch button);
      // every other feature double-clicks into its editor — the Properties
      // panel's parameter widgets.
      auto* datum = dynamic_cast<DatumPlaneFeature*>(feature);
      auto* sketchFeat = dynamic_cast<SketchFeature*>(feature);
      const ImGuiSelectableFlags flags = ImGuiSelectableFlags_AllowDoubleClick;
      // Features that failed to regenerate show red, with the reason on
      // hover; suppressed and rolled-past features show dimmed.
      // Effective, not the feature's own flag: a feature the active
      // configuration turns off is off, and one it turns on (a flat pattern)
      // is on, whatever the authored model says.
      const bool suppressed = doc->EffectiveSuppressed(i);
      // Not built: a heavy feature building off the frame, its build
      // cancelled, or waiting behind one
      // (docs/ui/long-operations.md#heavy-features). Dimmed like a rolled-past
      // row, saying which on hover.
      const Document::BuildState build = doc->BuildStateOf(feature->GetId());
      const bool unbuilt = build != Document::BuildState::Built;
      const bool dimmed = suppressed || rolledPast || unbuilt;
      const bool errored = !dimmed && !feature->GetError().empty();
      const char* badge = FeatureRowBadge(*feature, rolledPast, suppressed);
      // A warning (built, but a likely-unintended no-op) tints amber — only
      // when the feature is neither broken nor dimmed, so error/dim win.
      const bool warned = !dimmed && !errored && !feature->GetWarning().empty();
      // A Derived copy, or a hole-pattern copy, whose source has moved wears
      // the warning tint (it built fine, but it is behind); a fresh one the
      // linked-copy blue, so "this is another part's geometry" reads at a
      // glance.
      auto* derivedFeat = dynamic_cast<DerivedFeature*>(feature);
      const bool isLink = derived::IsLink(*feature);
      const bool derivedStale =
          isLink && !dimmed && !errored &&
          DerivedStale(state, *feature) == std::optional<bool>{true};
      // A template instance whose library template has changed reads the
      // same way: it built, from the revision it records
      // (docs/modeling/templates.md#revisions).
      auto* templateFeat = dynamic_cast<TemplateFeature*>(feature);
      const bool templateChanged =
          templateFeat != nullptr && !dimmed && !errored &&
          TemplateChanged(state, *templateFeat) == std::optional<bool>{true};
      if (errored)
        ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.92f, 0.35f, 0.35f, 1.0f));
      else if (warned || derivedStale || templateChanged)
        ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.95f, 0.75f, 0.25f, 1.0f));
      else if (isLink && !dimmed)
        ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.60f, 0.75f, 0.95f, 1.0f));
      else if (dimmed)
        ImGui::PushStyleColor(ImGuiCol_Text,
                              ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
      // Per-kind glyph, drawn apart from the Selectable so item ids (and the
      // test refs built on them) stay exactly "<Name>##<index>".
      ImGui::TextUnformatted(FeatureIcon(feature->TypeName()));
      ImGui::SameLine(ImGui::GetFontSize() * 1.8f);
      // A cut leaves no body to click, so with a pattern's Source slot armed
      // the CUT'S OWN ROW is the pick — that is how a hole gets patterned in
      // the GUI at all (R14). Any other feature row keeps its normal click.
      auto* cutExt = dynamic_cast<ExtrudeFeature*>(feature);
      const bool armedForCutSource =
          state.slotPick.Active() &&
          state.slotPick.slot == static_cast<int>(PickSlot::PatternSource) &&
          cutExt != nullptr && cutExt->mode == ExtrudeMode::Cut;
      // A replaced face's target can be a plane the tree holds: a datum
      // plane's row or a sketch's row is the pick while that slot is armed.
      const bool armedForPlaneTarget =
          state.slotPick.Active() &&
          state.slotPick.slot ==
              static_cast<int>(PickSlot::ReplaceFaceTarget) &&
          (dynamic_cast<DatumPlaneFeature*>(feature) != nullptr ||
           dynamic_cast<SketchFeature*>(feature) != nullptr);
      // A Frame's row fills a Frame editor's armed pick, as its triad does
      // (docs/modeling/README.md#frames-in-the-editor).
      const bool armedForFrame =
          state.slotPick.Active() && IsFramePickSlot(state.slotPick.slot) &&
          dynamic_cast<FrameFeature*>(feature) != nullptr;
      // A plain click replaces the WHOLE selection (a feature row drops
      // picked faces, as it always has); Ctrl toggles, Shift ranges.
      if (ImGui::Selectable(
              label.c_str(),
              IsSelected(state, SelectionItem::Kind::Feature, feature->GetId()),
              flags)) {
        ListRowClicked(state, SelectionItem::Kind::Feature, feature->GetId(),
                       featureOrder, /*ownKindOnly=*/false);
        if (armedForCutSource) {
          // A Body item IS {createdBy, ""} — a feature id — so the cut's id
          // travels the same slot path a body pick does.
          SlotPickClicked(state, {SelectionItem::Kind::Body, feature->GetId()},
                          /*meshId=*/0, /*index=*/0);
        } else if (armedForPlaneTarget || armedForFrame) {
          SlotPickClicked(state,
                          {SelectionItem::Kind::Feature, feature->GetId()},
                          /*meshId=*/0, /*index=*/0);
        } else if (datum && state.sketchEdit.pickingPlane &&
                   (state.sketchEdit.purpose == SketchPurpose::Primitive ||
                    state.sketchEdit.purpose == SketchPurpose::Template)) {
          primitive::On on;
          on.kind = primitive::OnKind::PlaneFeature;
          on.featureId = datum->GetId();
          if (std::string why = BeginPlacedOn(state, on); !why.empty())
            state.sketchEdit.actionMsg = why;
        } else if (state.sketchEdit.pickingPlane &&
                   state.sketchEdit.purpose == SketchPurpose::HolePattern &&
                   dynamic_cast<FrameFeature*>(feature) != nullptr) {
          // A Frame row is the Hole pattern tool's anchor: the centres are
          // clicked on its XY plane -- or, from another part, the chosen
          // pattern is copied onto it. Features are added at the end; the
          // rows drawn stay valid.
          (void)HolePatternOnFrame(state, feature->GetId()); // or says why
        } else if (datum && state.sketchEdit.pickingPlane) {
          // A datum row IS the pick while one is armed, exactly as the base
          // planes are (U10) — a named plane in the tree beats hunting its
          // quad in the viewport.
          const SketchPurpose purpose = state.sketchEdit.purpose;
          state.sketchEdit.pickingPlane = false;
          const int n = static_cast<int>(doc->FeatureCount()) + 1;
          BeginSketchOnDatum(state, *datum, "Sketch " + std::to_string(n),
                             purpose);
        } else if (datum && ImGui::IsMouseDoubleClicked(0)) {
          const int n = static_cast<int>(doc->FeatureCount()) + 1;
          BeginSketchOnDatum(state, *datum, "Sketch " + std::to_string(n));
        } else if (sketchFeat && ImGui::IsMouseDoubleClicked(0)) {
          state.sketchEdit = SketchEditState{};
          state.sketchEdit.activeSketchId = sketchFeat->GetId();
          state.measure = MeasureState{}; // sketch mode replaces measure
          AlignCameraToSketch(state, sketchFeat->plane);
        } else if (ImGui::IsMouseDoubleClicked(0)) {
          // U7e: editing a committed feature is explicit — the Tool window.
          OpenFeatureEditor(state, feature->GetId());
        }
      }
      // Drag a row onto another to reorder (validated on drop). The row being
      // renamed `continue`s above, so it is never a drag source. Placed right
      // after the Selectable so it, not the tooltip below, is the drag item.
      if (ImGui::BeginDragDropSource(ImGuiDragDropFlags_None)) {
        int src = static_cast<int>(i);
        ImGui::SetDragDropPayload("REORDER_FEATURE", &src, sizeof(int));
        ImGui::Text("%s %s", FeatureIcon(feature->TypeName()),
                    feature->GetName().c_str());
        ImGui::EndDragDropSource();
      }
      if (ImGui::BeginDragDropTarget()) {
        if (const ImGuiPayload* pl =
                ImGui::AcceptDragDropPayload("REORDER_FEATURE")) {
          moveFrom = *static_cast<const int*>(pl->Data);
          moveTo = static_cast<int>(i);
        }
        ImGui::EndDragDropTarget();
      }
      // The state badge, right-aligned INSIDE the row rather than appended to
      // the label: the dock ships at 210 px and names already clip there, so
      // a trailing glyph in the layout would push the name further out of
      // view — trading one legibility problem for another. Drawn to the
      // window list at the row's own rect, so it costs the label nothing and
      // cannot change the item id the tests address.
      if (badge != nullptr) {
        const ImVec2 lo = ImGui::GetItemRectMin(), hi = ImGui::GetItemRectMax();
        const float w = ImGui::CalcTextSize(badge).x;
        ImGui::GetWindowDrawList()->AddText(ImVec2(hi.x - w - 4.0f, lo.y),
                                            ImGui::GetColorU32(ImGuiCol_Text),
                                            badge);
      }
      // ...and the mark for the row that made the picked face, in the
      // viewport's own highlight colour, drawn the same way and one slot
      // further in where the row already carries a state badge.
      if (std::find(madeThePick.begin(), madeThePick.end(), feature->GetId()) !=
          madeThePick.end()) {
        const ImVec2 lo = ImGui::GetItemRectMin(), hi = ImGui::GetItemRectMax();
        const float away =
            badge != nullptr ? ImGui::CalcTextSize(badge).x + 6.0f : 0.0f;
        const float w = ImGui::CalcTextSize(ICON_FA_CIRCLE_DOT).x;
        ImGui::GetWindowDrawList()->AddText(
            ImVec2(hi.x - w - 4.0f - away, lo.y),
            ImGui::GetColorU32(ImVec4(1.0f, 0.65f, 0.15f, 1.0f)),
            ICON_FA_CIRCLE_DOT);
      }
      if (errored) {
        ImGui::PopStyleColor();
        if (ImGui::IsItemHovered())
          ImGui::SetTooltip("%s", feature->GetError().c_str());
      } else if (warned) {
        ImGui::PopStyleColor();
        if (ImGui::IsItemHovered())
          ImGui::SetTooltip("%s", feature->GetWarning().c_str());
      } else if (templateChanged) {
        ImGui::PopStyleColor();
        if (ImGui::IsItemHovered())
          ImGui::SetTooltip("Template changed: '%s' in the library is not the "
                            "revision %llu this expands. Right-click > Update "
                            "from template.",
                            templateFeat->templateName.c_str(),
                            static_cast<unsigned long long>(
                                templateFeat->definition.revision));
      } else if (derivedStale) {
        ImGui::PopStyleColor();
        if (ImGui::IsItemHovered())
          ImGui::SetTooltip("Stale: '%s' has changed since this copy was "
                            "taken. Right-click > Update from source.",
                            derived::LinkSourceName(*feature).c_str());
      } else if (isLink && !dimmed) {
        ImGui::PopStyleColor();
        if (ImGui::IsItemHovered())
          ImGui::SetTooltip("%s copy of '%s'",
                            derivedFeat == nullptr   ? "Hole-pattern"
                            : derivedFeat->reference ? "Reference (ghost)"
                                                     : "Solid",
                            derived::LinkSourceName(*feature).c_str());
      } else if (dimmed && unbuilt && !suppressed && !rolledPast) {
        ImGui::PopStyleColor();
        if (ImGui::IsItemHovered())
          ImGui::SetTooltip(
              "%s", build == Document::BuildState::Building
                        ? "Building off the frame. Right-click > Cancel build."
                    : build == Document::BuildState::Cancelled
                        ? "Not built: its build was cancelled. Right-click > "
                          "Build."
                        : "Not built yet: waits on a feature before it");
      } else if (dimmed) {
        ImGui::PopStyleColor();
        if (ImGui::IsItemHovered())
          ImGui::SetTooltip(
              suppressed ? "Suppressed"
              : doc->ViewRollback() >= 0 && rollback < 0
                  ? "Built from the sketch being edited \xe2\x80\x94 hidden "
                    "until you finish"
                  : "After the rollback bar");
      }
      if (ImGui::BeginPopupContextItem()) {
        // Inside a multi-selection the right-click keeps it (Delete below
        // acts on all of it); outside, the row becomes the selection.
        ListRowContext(state, SelectionItem::Kind::Feature, feature->GetId(),
                       /*ownKindOnly=*/false);
        // U7e: the explicit path to the committed-feature editor session
        // (double-click is the shortcut).
        if (ImGui::MenuItem("Edit…")) {
          OpenFeatureEditor(state, feature->GetId());
        }
        if (ImGui::MenuItem("Rename")) {
          renaming = static_cast<int>(i);
          snprintf(renameBuf, sizeof(renameBuf), "%s",
                   feature->GetName().c_str());
          renameFocus = true;
        }
        // Suppress/unsuppress: skipped by regeneration, params kept. One
        // undoable edit (suppressed round-trips through the feature JSON).
        if (ImGui::MenuItem(suppressed ? "Unsuppress" : "Suppress")) {
          nlohmann::json before = DocumentIO::FeatureToJson(*feature);
          feature->SetSuppressed(!suppressed);
          doc->Regenerate();
          nlohmann::json after = DocumentIO::FeatureToJson(*feature);
          state.commands->PushApplied(
              std::make_unique<ModifyFeatureCommand>(i, before, after));
        }
        // A Derived copy's verbs (docs/modeling/derived.md), and a
        // hole-pattern copy's: retake the snapshot (one undo step), or
        // freeze it as an unlinked copy. Both replace the feature object (a
        // ModifyFeatureCommand), so `feature` is dangling afterwards: read
        // what the items need first, run at most one verb, and leave the row
        // like Delete does. (Reading the follow flag AFTER "Update from
        // source" had replaced the feature crashed the GUI suite in
        // LinkFollows' dynamic_cast.)
        if (isLink && derived::LinkSource(*feature) != 0) {
          const uint64_t linkId = feature->GetId();
          const bool following = derived::LinkFollows(*feature);
          bool replaced = false;
          std::string why;
          if (ImGui::MenuItem("Update from source###feat_derived_update")) {
            why = UpdateDerived(state, linkId);
            replaced = true;
          } else if (ImGui::MenuItem("Follow source###feat_derived_follow",
                                     nullptr, following)) {
            why = SetDerivedFollow(state, linkId, !following);
            replaced = true;
          } else if (ImGui::MenuItem("Break link###feat_derived_break")) {
            why = BreakDerivedLink(state, linkId);
            replaced = true;
          }
          if (!why.empty())
            state.sketchEdit.actionMsg = why;
          if (replaced) {
            ImGui::EndPopup();
            break; // feature list changed; redraw next frame
          }
        }
        // A template instance's verbs (docs/modeling/templates.md): follow
        // the library's revision, or hand its features to the tree. Both
        // replace the row, so leave it like Delete does.
        if (templateFeat != nullptr) {
          bool replaced = false;
          if (ImGui::MenuItem("Update from template###feat_template_update",
                              nullptr, false, templateChanged)) {
            if (const std::string why =
                    UpdateTemplateInstance(state, feature->GetId(), {});
                !why.empty())
              state.sketchEdit.actionMsg = why;
            replaced = true;
          }
          if (ImGui::MenuItem("Unlink template###feat_template_unlink")) {
            if (const std::string why = UnlinkTemplate(state, feature->GetId());
                !why.empty())
              state.sketchEdit.actionMsg = why;
            replaced = true;
          }
          if (replaced) {
            ImGui::EndPopup();
            break; // feature list changed; redraw next frame
          }
        }
        // The selection as a template (docs/modeling/templates.md#saving-one).
        if (ImGui::MenuItem("Save as template…###feat_save_template")) {
          std::vector<uint64_t> ids =
              SelectedIds(state, SelectionItem::Kind::Feature);
          if (ids.empty())
            ids.push_back(feature->GetId());
          OpenSaveTemplate(state, ids);
        }
        // Rollback bar: saved with the part, so each move is an undo step.
        if (build == Document::BuildState::Cancelled &&
            ImGui::MenuItem("Build###feat_build"))
          doc->RequestBuild(feature->GetId());
        if (build == Document::BuildState::Building &&
            ImGui::MenuItem("Cancel build###feat_cancel_build"))
          CancelFeatureBuild(state, FeatureBuildSlotOf(state, doc));
        if (ImGui::MenuItem("Rollback to here"))
          MoveRollback(state, static_cast<int>(i));
        if (rollback >= 0 && ImGui::MenuItem("Roll to end"))
          MoveRollback(state, -1);
        // A face-attached sketch can be re-pointed at another face (e.g. after
        // its face was consumed): arms face-picking for this sketch's faceRef.
        auto* sk = dynamic_cast<SketchFeature*>(feature);
        if (sk != nullptr && sk->faceRef.IsSet()) {
          if (ImGui::MenuItem("Reattach face…")) {
            state.sketchEdit = SketchEditState{};
            state.sketchEdit.pickingPlane = true;
            state.sketchEdit.reattachSketchId = sk->GetId();
          }
        }
        // A pick whose count changed: the re-pick its error names, as one
        // undo step (docs/modeling/toponaming.md#pick-counts).
        if (const auto& hint = feature->GetRepickHint()) {
          if (ImGui::MenuItem((hint->label + "###feat_repick").c_str())) {
            ApplyRepickHint(state, *feature, i, /*commit=*/true);
            ImGui::EndPopup();
            break; // the feature was replaced; redraw next frame
          }
        }
        // A fillet/chamfer's edges can be re-picked (e.g. after a ref went
        // dangling): arms the edge slot for this feature.
        auto* fil = dynamic_cast<FilletFeature*>(feature);
        if (fil != nullptr) {
          if (ImGui::MenuItem("Pick edges…")) {
            ArmSlot(state, *fil, PickSlot::BlendEdges);
          }
        }
        // A direct edit's faces likewise: the repair for a face gone
        // upstream, or a positional one that is no longer the face picked
        // (docs/modeling/README.md#direct-edit).
        if (const auto slot = DirectEditFaceSlot(*feature)) {
          if (ImGui::MenuItem(*slot == PickSlot::ReplaceFaceFace
                                  ? "Pick face…###pick_faces"
                                  : "Pick faces…###pick_faces")) {
            // The editor too: its list is where a face gone upstream is
            // removed ("x"), and the viewport where its successor is picked.
            OpenFeatureEditor(state, feature->GetId());
            ArmSlot(state, *feature, *slot);
          }
        }
        // The selection, not just this row: "Delete 3 features" when three
        // are picked, as one undo step (RemoveFeaturesCommand).
        const size_t picked =
            SelectedIds(state, SelectionItem::Kind::Feature).size();
        if (ImGui::MenuItem(
                (DeleteLabel(picked, "feature") + "###feat_delete").c_str())) {
          DeleteSelection(state);
          ImGui::EndPopup();
          break; // feature list changed; redraw next frame
        }
        ImGui::EndPopup();
      }
      if (templateFeat != nullptr)
        PublishedFrameRows(state, *doc, *templateFeat);
    }
    gapY.push_back(ImGui::GetCursorScreenPos().y);
    if (count > 0 && rollback < 0)
      RollbackBar(draggingBar); // parked at the end: full history replays

    // Resolve a rollback-bar drag: preview the nearest gap while held, move
    // the marker on release. SetRollback regenerates, so only on release.
    if (draggingBar) {
      const float my = ImGui::GetIO().MousePos.y;
      size_t best = 0;
      float bestD = FLT_MAX;
      for (size_t k = 0; k < gapY.size(); k++) {
        const float d = std::abs(my - gapY[k]);
        if (d < bestD) {
          bestD = d;
          best = k;
        }
      }
      if (ImGui::IsMouseDown(ImGuiMouseButton_Left)) {
        ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeNS);
        const ImVec2 wp = ImGui::GetWindowPos();
        const float x0 = wp.x + ImGui::GetStyle().WindowPadding.x;
        const float x1 =
            wp.x + ImGui::GetWindowWidth() - ImGui::GetStyle().WindowPadding.x;
        const ImVec4 accent = ImGui::GetStyleColorVec4(ImGuiCol_NavCursor);
        ImGui::GetWindowDrawList()->AddLine(ImVec2(x0, gapY[best]),
                                            ImVec2(x1, gapY[best]),
                                            ImGui::GetColorU32(accent), 2.0f);
      } else {
        draggingBar = false;
        MoveRollback(state, best == count ? -1 : static_cast<int>(best));
      }
    }
    if (count == 0) {
      TextDisabledWrapped("No features yet - start from the toolbar "
                          "above (or Ctrl+K)");
    }

    ImGui::SeparatorText("Bodies");
    // A committing menu action regenerates the document, which REBUILDS the
    // bodies vector — so every row draws from values copied up front, the
    // menu resolves the creator fresh by id, and the loop breaks after any
    // commit (the earlier `body.shape.Volume()` after the popup was a
    // use-after-free segfault).
    const size_t bodyCount = doc->GetBodies().size();
    for (size_t bi = 0; bi < bodyCount && bi < doc->GetBodies().size(); bi++) {
      const std::string bodyName = doc->GetBodies()[bi].name;
      const double bodyVolume = doc->GetBodies()[bi].shape.Volume();
      const uint64_t createdBy = doc->GetBodies()[bi].createdBy;
      ImGui::PushID(static_cast<int>(bi));
      const bool hidden = state.hiddenBodies.count(createdBy) != 0;
      // The glyph doubles as the visibility toggle (the eye every CAD tree
      // has); the context menu's Hide/Show stays as the discoverable path.
      ImGui::TextUnformatted(hidden ? ICON_FA_EYE_SLASH : ICON_FA_CUBES);
      if (ImGui::IsItemClicked()) {
        if (hidden)
          state.hiddenBodies.erase(createdBy);
        else
          state.hiddenBodies.insert(createdBy);
        state.gpu.syncedDocumentVersion = UINT64_MAX; // force renderer resync
      }
      if (ImGui::IsItemHovered())
        ImGui::SetTooltip(hidden ? "Show body" : "Hide body");
      ImGui::SameLine(ImGui::GetFontSize() * 1.8f);
      if (hidden)
        ImGui::PushStyleColor(ImGuiCol_Text,
                              ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
      // With a Body slot armed (Shell, Boolean, Pattern, Split, Refine…),
      // this named row IS a pick — the same rule the plane rows follow.
      // Clicking a body here used to do nothing at all, so the viewport was
      // the only way to fill a slot.
      const bool armedForBody =
          state.slotPick.Active() &&
          (state.slotPick.kinds &
           SelectionKindBit(SelectionItem::Kind::Body)) != 0;
      if (ImGui::Selectable((bodyName + "##body").c_str(), false,
                            ImGuiSelectableFlags_AllowOverlap) &&
          armedForBody) {
        SlotPickClicked(state, {SelectionItem::Kind::Body, createdBy, {}},
                        /*meshId=*/0, /*index=*/0);
      }
      if (hidden)
        ImGui::PopStyleColor();
      ImGui::OpenPopupOnItemClick("##bodyctx",
                                  ImGuiPopupFlags_MouseButtonRight);
      ImGui::SameLine();
      TextDisabledEllipsis(
          units::FormatVolume(bodyVolume, state.ActiveUnits()));

      bool committed = false;
      if (ImGui::BeginPopup("##bodyctx")) {
        if (ImGui::MenuItem(hidden ? "Show" : "Hide")) {
          if (hidden)
            state.hiddenBodies.erase(createdBy);
          else
            state.hiddenBodies.insert(createdBy);
          state.gpu.syncedDocumentVersion = UINT64_MAX; // force renderer resync
        }
        if (ImGui::BeginMenu("Material")) {
          using CADMaterials::MaterialLibrary;
          size_t creatorIndex = 0;
          Feature* creator = doc->FindFeatureById(createdBy, &creatorIndex);
          const auto setMaterial = [&](const std::string& slug) {
            if (creator == nullptr)
              return;
            nlohmann::json before = DocumentIO::FeatureToJson(*creator);
            creator->SetMaterial(slug);
            doc->Regenerate();
            nlohmann::json after = DocumentIO::FeatureToJson(*creator);
            state.commands->PushApplied(std::make_unique<ModifyFeatureCommand>(
                creatorIndex, before, after));
            committed = true; // the bodies vector was rebuilt: stop the loop
          };
          const std::string current =
              creator != nullptr ? creator->GetMaterial() : std::string{};
          if (ImGui::MenuItem("Default", nullptr, current.empty()))
            setMaterial({});
          for (auto type : MaterialLibrary::AllTypes()) {
            const auto& mat = MaterialLibrary::GetMaterial(type);
            if (ImGui::MenuItem(mat.name.c_str(), nullptr,
                                current == MaterialLibrary::Slug(type)))
              setMaterial(MaterialLibrary::Slug(type));
          }
          ImGui::EndMenu();
        }
        if (ImGui::BeginMenu("Mass override")) {
          // What the body WEIGHS over its material
          // (docs/inspect/README.md#mass-overrides): a density, or the one
          // body's mass. The fields start at what it weighs now, so a value
          // is edited from the body's own and never from a literal.
          size_t creatorIndex = 0;
          Feature* creator = doc->FindFeatureById(createdBy, &creatorIndex);
          if (creator != nullptr) {
            const MassOverride current = creator->GetMassOverride();
            static double s_density = 0.0, s_mass = 0.0;
            if (!ImGui::IsAnyItemActive()) {
              const auto now =
                  Measure::MassOfBodies({doc->GetBodies()[bi]}, nullptr);
              const bool known =
                  now && !now->bodies.empty() && now->bodies.front().massKnown;
              s_density = known ? now->bodies.front().density : 0.0;
              s_mass = known ? now->bodies.front().massG : 0.0;
            }
            const auto setOverride = [&](const MassOverride& next) {
              nlohmann::json before = DocumentIO::FeatureToJson(*creator);
              creator->SetMassOverride(next);
              doc->Regenerate(); // cache hit: a restamp
              nlohmann::json after = DocumentIO::FeatureToJson(*creator);
              state.commands->PushApplied(
                  std::make_unique<ModifyFeatureCommand>(creatorIndex, before,
                                                         after));
              committed = true; // bodies vector rebuilt: restart the loop
            };
            if (ImGui::MenuItem("None (the material's density)", nullptr,
                                !current.Any()) &&
                current.Any())
              setOverride({});
            ImGui::SetNextItemWidth(ImGui::GetFontSize() * 8.0f);
            ExprInputDouble(state, "Density (kg/m\xc2\xb3)##massov", &s_density,
                            "%.1f");
            if (ImGui::IsItemDeactivatedAfterEdit() && s_density > 0.0 &&
                std::isfinite(s_density))
              setOverride({s_density, {}});
            if (current.densityKgM3)
              ImGui::TextDisabled("(set)");
            ImGui::SetNextItemWidth(ImGui::GetFontSize() * 8.0f);
            ExprInputDouble(state, "Mass (g)##massov", &s_mass, "%.2f");
            if (ImGui::IsItemDeactivatedAfterEdit() && s_mass > 0.0 &&
                std::isfinite(s_mass))
              setOverride({{}, s_mass});
            if (current.massG)
              ImGui::TextDisabled("(set)");
          }
          ImGui::EndMenu();
        }
        if (ImGui::BeginMenu("Appearance")) {
          // V-appearance (v54): a visual override on top of the material.
          // Widgets show DERIVED values (the material's own color/roughness/
          // metallic where nothing is overridden — the U10 rule); edits go
          // live per tick and land as ONE undo step when the widget
          // releases.
          size_t creatorIndex = 0;
          Feature* creator = doc->FindFeatureById(createdBy, &creatorIndex);
          if (creator != nullptr) {
            static nlohmann::json s_before;
            static uint64_t s_editing = 0;
            const Appearance ap = creator->GetAppearance();
            const auto& mat =
                CADMaterials::MaterialLibrary::GetMaterialOrDefault(
                    creator->GetMaterial());
            glm::vec3 color = ap.color.value_or(mat.baseColor);
            float rough = ap.roughness.value_or(mat.roughness);
            float metal = ap.metallic.value_or(mat.metallic);
            const auto apply = [&](const Appearance& next) {
              if (s_editing != createdBy) {
                s_before = DocumentIO::FeatureToJson(*creator);
                s_editing = createdBy;
              }
              creator->SetAppearance(next);
              doc->Regenerate(); // cache hit: restamp + resync only
              state.gpu.syncedDocumentVersion = UINT64_MAX;
              committed = true; // bodies vector rebuilt: restart the loop
            };
            const auto endEdit = [&] {
              if (s_editing != createdBy)
                return;
              nlohmann::json after = DocumentIO::FeatureToJson(*creator);
              if (after != s_before)
                state.commands->PushApplied(
                    std::make_unique<ModifyFeatureCommand>(creatorIndex,
                                                           s_before, after));
              s_editing = 0;
            };
            if (ImGui::ColorEdit3("Color", &color.x,
                                  ImGuiColorEditFlags_NoInputs)) {
              Appearance next = ap;
              next.color = color;
              apply(next);
            }
            if (ImGui::IsItemDeactivatedAfterEdit())
              endEdit();
            // Paint has a colour of its own: the one shown, until picked.
            bool painted = ap.painted;
            if (ImGui::Checkbox("Painted", &painted)) {
              Appearance next = ap;
              next.painted = painted;
              if (painted)
                next.color = color;
              apply(next);
              endEdit();
            }
            if (ImGui::IsItemHovered())
              ImGui::SetTooltip("Paint hides the material's weave, grain and "
                                "metal; a colour alone tints them.");
            if (ImGui::SliderFloat("Roughness", &rough, 0.0f, 1.0f)) {
              Appearance next = ap;
              next.roughness = rough;
              apply(next);
            }
            if (ImGui::IsItemDeactivatedAfterEdit())
              endEdit();
            if (ImGui::SliderFloat("Metallic", &metal, 0.0f, 1.0f)) {
              Appearance next = ap;
              next.metallic = metal;
              apply(next);
            }
            if (ImGui::IsItemDeactivatedAfterEdit())
              endEdit();
            ImGui::BeginDisabled(!ap.Any());
            if (ImGui::MenuItem("Reset to material")) {
              apply(Appearance{});
              endEdit();
            }
            ImGui::EndDisabled();
          }
          ImGui::EndMenu();
        }
        ImGui::EndPopup();
      }
      ImGui::PopID();
      if (committed)
        break; // redraw next frame against the regenerated body list
    }

    // Apply a deferred drag-reorder now that the frame's drawing is done. The
    // command regenerates and, on a dependency violation, reverts itself and
    // reports the casualty; the new order shows next frame. Effect is already
    // applied by Execute(), so push (not re-Execute) it onto the undo stack.
    if (moveFrom >= 0 && moveTo >= 0 && moveFrom != moveTo) {
      auto cmd = std::make_unique<MoveFeatureCommand>(
          static_cast<size_t>(moveFrom), static_cast<size_t>(moveTo));
      if (cmd->Execute(*doc)) {
        moveError.clear();
        state.commands->PushApplied(std::move(cmd));
      } else {
        moveError = cmd->BrokenFeature().empty()
                        ? std::string("Can't reorder the feature there.")
                        : "Can't move here \xe2\x80\x94 it would break '" +
                              cmd->BrokenFeature() + "'.";
        moveErrorAt = ImGui::GetTime();
      }
    }
  }

  // Sketch-mode sections (U8a): images/constraints/patterns/linked copies
  // live here while a sketch is being edited (the Sketch panel is gone).
  DrawSketchModelSections(state);

  DrawMassPropertiesSection(state);

  ImGui::End();
}

const PublishedFrameRefusal& LastPublishedFrameRefusal() {
  return s_frameRefusal;
}

} // namespace ui
