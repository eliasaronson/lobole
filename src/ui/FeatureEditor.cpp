// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/FeatureEditor.h"
#include "core/features/ImportFeature.h"
#include "ui/AlignTool.h"
#include "ui/AssemblyActions.h"
#include "ui/AssemblyCutTool.h"
#include "ui/AttachTool.h"
#include "ui/BearingTool.h"
#include "ui/CamPanel.h"
#include "ui/CamTool.h"
#include "ui/DerivedActions.h"
#include "ui/FastenerTool.h"
#include "ui/FitTool.h"
#include "ui/ImportActions.h" // ImportReferrers
#include "ui/JointTool.h"
#include "ui/OpeningTool.h"
#include "ui/PatternMateActions.h"
#include "ui/TemplateActions.h"
#include "ui/ToleranceActions.h" // PrintedThreadFor
#include <functional>
#include <utility>

#include "cad/CADMaterials.h"
#include "cad/SketchPlane.h"
#include "core/DatumFrame.h" // published Frames in the Frame combos
#include "core/DirectEdit.h"
#include "core/Expression.h"
#include "core/Feature.h"
#include "core/FrameMath.h"
#include "core/Measure.h"
#include "core/PickedRefs.h"
#include "core/ThreadStandards.h"
#include "core/features/BaseFlangeFeature.h"
#include "core/features/BooleanFeature.h"
#include "core/features/CamProfileFeature.h"
#include "core/features/ConvexHullFeature.h"
#include "core/features/CornerReliefFeature.h"
#include "core/features/CradleFeature.h"
#include "core/features/CurveFeature.h"
#include "core/features/DatumAxisFeature.h"
#include "core/features/DatumPlaneFeature.h"
#include "core/features/DeleteFaceFeature.h"
#include "core/features/DerivedFeature.h"
#include "core/features/DraftFeature.h"
#include "core/features/EdgeFlangeFeature.h"
#include "core/features/ExtrudeFeature.h"
#include "core/features/FilletFeature.h"
#include "core/features/FlatPatternFeature.h"
#include "core/features/FoldFeature.h"
#include "core/features/FrameFeature.h"
#include "core/features/HemFeature.h"
#include "core/features/HoleFeature.h"
#include "core/features/HolePatternFeature.h"
#include "core/features/JogFeature.h"
#include "core/features/LoftFeature.h"
#include "core/features/MoveFaceFeature.h"
#include "core/features/NormalCutFeature.h"
#include "core/features/OffsetFaceFeature.h"
#include "core/features/PatternFeature.h"
#include "core/features/PipeFeature.h"
#include "core/features/RefineFeature.h"
#include "core/features/RefoldFeature.h"
#include "core/features/ReplaceFaceFeature.h"
#include "core/features/RevolveFeature.h"
#include "core/features/RibFeature.h"
#include "core/features/ShellFeature.h"
#include "core/features/SketchFeature.h"
#include "core/features/SnapHookFeature.h"
#include "core/features/SplitFeature.h"
#include "core/features/SweepFeature.h"
#include "core/features/SweptVolumeFeature.h"
#include "core/features/TemplateFeature.h"
#include "core/features/ThreadFeature.h"
#include "core/features/UnfoldFeature.h"
#include "core/features/WormFeature.h"
#include "core/io/Serialization.h"
#include "core/parts/FastenerTable.h"
#include "core/sketch/SketchProfile.h"
#include "render/Camera.h"
#include "ui/CreateActions.h"
#include "ui/SceneOverlays.h" // DatumHalfExtent
#include "ui/SketchInteraction.h"
#include "ui/SketchOverlay.h"
#include "ui/SketchToolbar.h" // DefaultExtrudeDistance
#include "ui/ViewActions.h"   // BodyProducers

#include "IconsFontAwesome6.h"
#include "imgui.h"
#include "imgui_internal.h" // GetCurrentWindowRead (LeftLabel auto-resize case)

#include "ui/ExprComplete.h"
#include "ui/ExprInput.h"         // expression-capable numeric fields
#include "ui/PanelLayout.h"       // LeftLabel / SmallButtonReserve (U4)
#include "ui/SelectionPipeline.h" // ParseRegionIds (U2 region slots)

#include <algorithm>
#include <cfloat>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

namespace ui {

namespace {

// Live-drag lifecycle: snapshot on activate, regenerate while changing, and
// (when committing) push one ModifyFeatureCommand spanning the whole drag.
void HandleEdit(AppState& state, Feature& feature, bool changedThisFrame,
                size_t index, bool commit) {
  Document& doc = *state.document;

  if (ImGui::IsItemActivated()) {
    state.editBaseline = DocumentIO::FeatureToJson(feature);
  }
  if (changedThisFrame) {
    doc.Regenerate();
  }
  if (!commit)
    return; // preview: mutate + regenerate only, no undo entry

  if (ImGui::IsItemDeactivatedAfterEdit()) {
    nlohmann::json after = DocumentIO::FeatureToJson(feature);
    if (after != state.editBaseline) {
      // Applied live during the drag: record only (see CommitDiscrete).
      state.commands->PushApplied(std::make_unique<ModifyFeatureCommand>(
          index, state.editBaseline, after));
    }
  } else if (ImGui::IsItemDeactivated()) {
    doc.Regenerate();
  }
}

bool DragDim(AppState& state, const char* label, double* value,
             float reserveRight = 0.0f, std::string* exprOut = nullptr,
             double minValue = 0.01) {
  LeftLabel(label, reserveRight);
  const std::string id = std::string("##") + label;
  // Expression-capable (double-click or Ctrl+click, type "width/2"): the
  // shared widget. `exprOut` is for the fields that can KEEP the text.
  return ExprDragDouble(state, id.c_str(), value, 0.05f, minValue, 1e6, "%.3f",
                        exprOut);
}

// Labels-left drop-in for ImGui::Combo.
bool LabeledCombo(const char* label, int* sel, const char* const items[],
                  int count) {
  LeftLabel(label);
  // "###" rather than "##": both hide the label, but "##" leaves the widget
  // with no NAME, and a nameless widget cannot be addressed by a test ref or
  // by a script — only by the numeric id ui_items reports. Every combo in the
  // app was unreachable that way (the Hole type combo over the RPC, the Loft
  // section combo in a GUI test). Same appearance, addressable as "###Type".
  const std::string id = std::string("###") + label;
  return ImGui::Combo(id.c_str(), sel, items, count);
}

// Labels-left drop-in for the xyz drag rows.
template <class T>
bool DragFloat3Row(AppState& state, const char* label, T* v) {
  LeftLabel(label);
  const std::string id = std::string("##") + label;
  return ExprDragFloat3(state, id.c_str(), v, 0.05f);
}

void CommitDiscrete(AppState& state, Feature& feature,
                    const nlohmann::json& before, size_t index, bool commit);

// A dialog pick slot (U3/U7): label left, the current value as a full-width
// button. Clicking arms the slot — viewport picks then fill it (the armed
// slot renders in the accent color); clicking again disarms. Kinds, label
// and prompt come from the feature's SlotSpecsFor table.
void PickSlotRow(AppState& state, const Feature& feature, PickSlot slot,
                 const std::string& value) {
  const std::vector<SlotSpec> specs = SlotSpecsFor(feature);
  const auto spec =
      std::find_if(specs.begin(), specs.end(),
                   [&](const SlotSpec& s) { return s.slot == slot; });
  if (spec == specs.end())
    return; // the feature's current state doesn't expose this slot
  const bool armed = state.slotPick.featureId == feature.GetId() &&
                     state.slotPick.slot == static_cast<int>(slot);
  LeftLabel(spec->label);
  if (armed) {
    const ImVec4 accent = ImGui::GetStyleColorVec4(ImGuiCol_NavCursor);
    ImGui::PushStyleColor(ImGuiCol_Button,
                          ImVec4(accent.x, accent.y, accent.z, 0.35f));
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered,
                          ImVec4(accent.x, accent.y, accent.z, 0.55f));
  }
  // "###" keeps the widget id stable while the shown value changes (tests
  // reference slots as "###slotN").
  const std::string text =
      (value.empty() ? std::string(armed ? "(pick in viewport)" : "(none)")
                     : value) +
      "###slot" + std::to_string(static_cast<int>(slot));
  if (ImGui::Button(text.c_str(), ImVec2(ImGui::CalcItemWidth(), 0.0f))) {
    if (armed)
      state.slotPick = {};
    else
      ArmSlot(state, feature, slot);
  }
  if (armed)
    ImGui::PopStyleColor(2);
  if (ImGui::IsItemHovered())
    ImGui::SetTooltip("%s", armed ? "Armed - pick in the viewport (Esc "
                                    "cancels); click to disarm"
                                  : "Click, then pick in the viewport");
}

// The picked-element rows under a multi slot: each ref removable with "x" —
// also the repair path for a dangling ref (its element is gone, so it can't
// be un-clicked in the viewport). One shared widget (U7) — was copy-pasted
// per feature.
void RefListRows(AppState& state, Feature& feature, size_t index, bool commit,
                 std::vector<ElementRef>& refs) {
  for (size_t e = 0; e < refs.size(); e++) {
    ImGui::PushID(static_cast<int>(e));
    if (ImGui::SmallButton("x")) {
      nlohmann::json before = DocumentIO::FeatureToJson(feature);
      refs.erase(refs.begin() + static_cast<long>(e));
      CommitDiscrete(state, feature, before, index, commit);
      ImGui::PopID();
      break; // list changed; redraw next frame
    }
    ImGui::SameLine();
    ImGui::TextDisabled("%s", refs[e].name.c_str());
    ImGui::PopID();
  }
}

// "Add the feature" under a direct edit's face list
// (docs/modeling/README.md#delete-face): grows the picks to the faces of the
// one feature they belong to -- a hole's bore takes its floor -- on the
// edit's INPUT body, and puts the result in the list, where the preview
// shows it before anything is accepted. Never done silently: a set no loop
// bounds stays as it was, and says why under the button.
void AddTheFeatureRow(AppState& state, Feature& feature, size_t index,
                      bool commit, std::vector<ElementRef>& faces) {
  static std::string why;
  static uint64_t whyFor = 0;
  ImGui::BeginDisabled(faces.empty());
  if (ImGui::Button("Add the feature###add_feature")) {
    why.clear();
    whyFor = feature.GetId();
    const std::vector<Body>* input =
        index > 0 ? state.document->CachedBodiesAfter(index - 1) : nullptr;
    const Body* body =
        input == nullptr
            ? nullptr
            : directedit::BodyHolding(*input, faces.front().featureId,
                                      faces.front().name);
    std::vector<int> seeds;
    for (const ElementRef& r : faces)
      if (body != nullptr)
        if (const auto at = body->elementMap.Resolve(r.name))
          seeds.push_back(*at);
    std::optional<std::vector<int>> grown;
    if (body == nullptr || seeds.size() != faces.size())
      why = "the picked faces are not on the edit's input body";
    else
      grown = directedit::FeatureFaces(*body, seeds, &why);
    if (grown) {
      nlohmann::json before = DocumentIO::FeatureToJson(feature);
      std::vector<ElementRef> next;
      for (const int i : *grown)
        if (const std::string* n = body->elementMap.NameOf(i))
          next.push_back({body->createdBy, *n});
      if (next.size() == grown->size()) {
        faces = std::move(next);
        CommitDiscrete(state, feature, before, index, commit);
      } else {
        why = "a face of the feature has no name to pick it by";
      }
    }
  }
  ImGui::EndDisabled();
  if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
    ImGui::SetTooltip("Grow the picks to the whole hole, boss or pocket "
                      "they belong to");
  if (!why.empty() && whyFor == feature.GetId())
    ImGui::TextColored(ImVec4(1.0f, 0.75f, 0.3f, 1.0f), "%s", why.c_str());
}

constexpr uint32_t SlotKind(SelectionItem::Kind k) {
  return 1u << static_cast<int>(k);
}

// The display label for a body reference (its producing feature's name).
std::string BodyRefLabel(AppState& state, uint64_t featureId) {
  if (featureId == 0 || !state.document)
    return "";
  if (Feature* f = state.document->FindFeatureById(featureId))
    return f->GetName();
  return "(missing)";
}

// Snapshot/mutate/commit for a discrete (non-drag) change like a combo.
void CommitDiscrete(AppState& state, Feature& feature,
                    const nlohmann::json& before, size_t index, bool commit) {
  state.document->Regenerate();
  if (!commit)
    return;
  nlohmann::json after = DocumentIO::FeatureToJson(feature);
  if (after != before) {
    // The live feature already holds the after-state: record without
    // executing, so the object (and every pointer the widgets still hold
    // this frame) survives. Execute would ReplaceFeature with an identical
    // copy — the dangling-pointer class behind the material-change segfault.
    state.commands->PushApplied(
        std::make_unique<ModifyFeatureCommand>(index, before, after));
  }
}

// A dimension that can be driven by an expression over the document's
// variables (variables plan V2). Literal fields keep the usual drag plus an
// "fx" button that switches to expression mode; expression fields show an
// editable text input with the evaluated value (or error) underneath and a
// "123" button back to a literal. Committing a plain number also reverts to
// a literal — expressions stay opt-in per field.
void ExprDim(AppState& state, Feature& feature, size_t index, bool commit,
             const char* label, std::string& exprText, double& value,
             double minValue = 0.01) {
  Document& doc = *state.document;
  ImGui::PushID(label);

  if (exprText.empty()) {
    std::string typed;
    const bool changed = DragDim(state, label, &value, SmallButtonReserve("fx"),
                                 &typed, minValue);
    // An expression typed straight into the field KEEPS ITS TEXT, exactly as
    // the fx field would. Otherwise "wall_d" collapses to the 20 it happened
    // to evaluate to the moment it commits, the next edit edits 20, and
    // nothing ever said the link to the variable was dropped. Set before
    // HandleEdit so the regeneration and the undo entry both see it.
    if (!typed.empty())
      exprText = typed;
    HandleEdit(state, feature, changed, index, commit);
    ImGui::SameLine();
    if (ImGui::SmallButton("fx")) {
      nlohmann::json before = DocumentIO::FeatureToJson(feature);
      char buf[64];
      snprintf(buf, sizeof(buf), "%g", value);
      exprText = buf;
      CommitDiscrete(state, feature, before, index, commit);
    }
    ImGui::PopID();
    return;
  }

  // One shared buffer; claimed by this field on activation (only one ImGui
  // item is ever active) — same recipe as the Variables panel cells.
  static std::string activeField;
  static char buf[256];
  const std::string key = std::to_string(feature.GetId()) + "/" + label;
  const bool editing = activeField == key;
  char tmp[sizeof(buf)];
  snprintf(tmp, sizeof(tmp), "%s", exprText.c_str());
  LeftLabel(label);
  const ExprFieldEvents ev =
      ExprCompletingInput(state, "##expr", editing ? buf : tmp, sizeof(buf));
  if (ev.activated) {
    activeField = key;
    snprintf(buf, sizeof(buf), "%s", exprText.c_str());
  }
  if (editing && ev.left) {
    activeField.clear();
    nlohmann::json before = DocumentIO::FeatureToJson(feature);
    char* end = nullptr;
    const double number = std::strtod(buf, &end);
    while (end != nullptr && *end == ' ') {
      end++;
    }
    if (end != buf && end != nullptr && *end == '\0') {
      exprText.clear(); // a plain number reverts the field to a literal
      value = number;
    } else {
      exprText = buf; // empty or symbolic: regen (re)evaluates it
    }
    CommitDiscrete(state, feature, before, index, commit);
  }

  if (!exprText.empty()) {
    const auto v =
        ExpressionEngine::Default().EvaluateText(exprText, doc.Symbols());
    if (v.has_value()) {
      ImGui::TextDisabled("= %.4g", *v);
    } else {
      ImGui::TextColored(ImVec4(0.95f, 0.45f, 0.45f, 1.0f), "%s",
                         v.error().message.c_str());
    }
    ImGui::SameLine();
    if (ImGui::SmallButton("123")) {
      nlohmann::json before = DocumentIO::FeatureToJson(feature);
      exprText.clear(); // back to a literal holding the last good value
      CommitDiscrete(state, feature, before, index, commit);
    }
  }
  ImGui::PopID();
}

// The same on an ExprValue: its text and its value.
void ExprDim(AppState& state, Feature& feature, size_t index, bool commit,
             const char* label, ExprValue& v, double minValue = 0.01) {
  ExprDim(state, feature, index, commit, label, v.expr, v.value, minValue);
}

// A vector the geometry reads whole, one ExprDim row per coordinate, as a
// Frame's origin is: each may be its own expression, kept and unbindable.
void ExprVec3(AppState& state, Feature& feature, size_t index, bool commit,
              const char* label, glm::dvec3& v, Vec3Exprs& texts,
              double minValue = -1e9) {
  static const char* kAxes[] = {" X", " Y", " Z"};
  for (int k = 0; k < 3; k++) {
    const std::string row = std::string(label) + kAxes[k];
    ExprDim(state, feature, index, commit, row.c_str(),
            texts[static_cast<size_t>(k)], v[k], minValue);
  }
}

FrameComboRefusal s_frameComboRefusal;

// A Frame a feature at `index` may stand on: the part's own earlier Frames,
// and those the earlier Template instances publish, "Barb / seat"
// (docs/modeling/templates.md#published-frames). An instance that publishes
// nothing now (suppressed, or not built) still lists its Frames, with `why`
// -- a choice the combo refuses, saying so.
struct FrameChoice {
  uint64_t id = 0;
  std::string label; // after "Frame "
  std::string why;
};
std::vector<FrameChoice> EarlierFrames(const Document& doc, size_t index) {
  std::vector<FrameChoice> out;
  const std::vector<datumframe::Unpublished> off =
      datumframe::UnpublishedFrames(doc);
  for (size_t i = 0; i < index && i < doc.FeatureCount(); i++) {
    const Feature* f = doc.GetFeature(i);
    if (dynamic_cast<const FrameFeature*>(f) != nullptr) {
      out.push_back({f->GetId(), f->GetName(), {}});
      continue;
    }
    const auto* t = dynamic_cast<const TemplateFeature*>(f);
    if (t == nullptr)
      continue;
    std::string why;
    for (const datumframe::Unpublished& u : off)
      if (u.instance == t->GetId())
        why = u.why;
    for (const nlohmann::json& row : t->ExpandedRows())
      if (row.value("type", std::string{}) == "Frame")
        out.push_back({row.value("id", uint64_t{0}),
                       t->GetName() + " / " + row.value("name", std::string{}),
                       why});
  }
  return out;
}

// A combo of "Part origin" or "Coordinates" (id 0) and the Frames a
// feature at `index` may stand on; a choice of one an instance does not
// publish now is refused, the reason in red under it. True when `frameId`
// changed.
bool FrameCombo(AppState& state, const Feature& feature, size_t index,
                const char* label, const char* none, uint64_t& frameId) {
  const std::vector<FrameChoice> frames = EarlierFrames(*state.document, index);
  std::vector<std::string> names{none};
  std::vector<uint64_t> ids{0};
  std::vector<std::string> whys{""};
  for (const FrameChoice& c : frames) {
    names.push_back("Frame " + c.label +
                    (c.why.empty() ? "" : " (not published)"));
    ids.push_back(c.id);
    whys.push_back(c.why);
  }
  int sel = 0;
  for (size_t i = 1; i < ids.size(); i++)
    if (ids[i] == frameId)
      sel = static_cast<int>(i);
  if (frameId != 0 && sel == 0) { // a Frame gone or later: say so, keep it
    names.push_back("Frame " + std::to_string(frameId) + " (missing)");
    ids.push_back(frameId);
    whys.emplace_back();
    sel = static_cast<int>(ids.size() - 1);
  }
  std::vector<const char*> items;
  for (const std::string& n : names)
    items.push_back(n.c_str());
  bool changed = false;
  if (LabeledCombo(label, &sel, items.data(), static_cast<int>(items.size()))) {
    const size_t k = static_cast<size_t>(sel);
    if (!whys[k].empty() && ids[k] != frameId) {
      s_frameComboRefusal = {feature.GetId(), label, whys[k]};
    } else {
      if (s_frameComboRefusal.featureId == feature.GetId() &&
          s_frameComboRefusal.row == label)
        s_frameComboRefusal = {};
      changed = ids[k] != frameId;
      frameId = ids[k];
    }
  }
  if (s_frameComboRefusal.featureId == feature.GetId() &&
      s_frameComboRefusal.row == label && !s_frameComboRefusal.why.empty()) {
    ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.95f, 0.45f, 0.40f, 1.0f));
    ImGui::TextWrapped("%s", s_frameComboRefusal.why.c_str());
    ImGui::PopStyleColor();
  }
  return changed;
}

// A datum's point (docs/modeling/README.md#datums-on-datums): "At" picks
// Coordinates or an earlier Frame of the part (feature `index`'s history);
// coordinates show their expression rows, a Frame where it resolved.
void DatumPointRow(AppState& state, Feature& feature, size_t index, bool commit,
                   const char* label, uint64_t& frameId, glm::dvec3& at,
                   Vec3Exprs& texts) {
  const std::string comboLabel = std::string(label) + " at";
  const uint64_t was = frameId;
  if (FrameCombo(state, feature, index, comboLabel.c_str(), "Coordinates",
                 frameId)) {
    const uint64_t now = frameId;
    frameId = was; // the feature as it was, for the undo step
    const nlohmann::json before = DocumentIO::FeatureToJson(feature);
    frameId = now;
    if (frameId != 0)
      texts = {}; // a point on a Frame has no numbers of its own
    CommitDiscrete(state, feature, before, index, commit);
  }
  if (frameId == 0)
    ExprVec3(state, feature, index, commit, label, at, texts);
  else
    ImGui::TextDisabled("  at (%.3f, %.3f, %.3f)", at.x, at.y, at.z);
}

// The integer sibling of ExprDim: a literal InputInt with an "fx" button to
// switch to an expression (evaluated against the parameter table; one that
// comes out fractional is the feature's error, never rounded).
void ExprCount(AppState& state, Feature& feature, size_t index, bool commit,
               const char* label, ExprInt& count) {
  Document& doc = *state.document;
  std::string& exprText = count.expr;
  int& value = count.value;
  ImGui::PushID(label);

  if (exprText.empty()) {
    LeftLabel(label, SmallButtonReserve("fx"));
    std::string typed;
    const bool changed = ExprInputInt(state, "##count", &value, &typed);
    if (!typed.empty())
      exprText = typed; // same as ExprDim: the text is the point
    HandleEdit(state, feature, changed, index, commit);
    if (value < 1)
      value = 1;
    ImGui::SameLine();
    if (ImGui::SmallButton("fx")) {
      nlohmann::json before = DocumentIO::FeatureToJson(feature);
      exprText = std::to_string(value);
      CommitDiscrete(state, feature, before, index, commit);
    }
    ImGui::PopID();
    return;
  }

  static std::string activeField;
  static char buf[128];
  const std::string key = std::to_string(feature.GetId()) + "/" + label;
  const bool editing = activeField == key;
  char tmp[sizeof(buf)];
  snprintf(tmp, sizeof(tmp), "%s", exprText.c_str());
  LeftLabel(label);
  const ExprFieldEvents ev =
      ExprCompletingInput(state, "##expr", editing ? buf : tmp, sizeof(buf));
  if (ev.activated) {
    activeField = key;
    snprintf(buf, sizeof(buf), "%s", exprText.c_str());
  }
  if (editing && ev.left) {
    activeField.clear();
    nlohmann::json before = DocumentIO::FeatureToJson(feature);
    char* end = nullptr;
    const long n = std::strtol(buf, &end, 10);
    while (end != nullptr && *end == ' ')
      end++;
    if (end != buf && end != nullptr && *end == '\0') {
      exprText.clear(); // a plain integer reverts to a literal
      value = std::max(1, static_cast<int>(n));
    } else {
      exprText = buf;
    }
    CommitDiscrete(state, feature, before, index, commit);
  }

  ExprInt probe = count; // evaluated as the regeneration will, on a copy
  std::string why;
  if (EvaluateSlot(ExprSlot(probe, "count"), doc.Symbols(), &why))
    ImGui::TextDisabled("= %d", probe.value);
  else
    ImGui::TextColored(ImVec4(0.95f, 0.45f, 0.45f, 1.0f), "%s", why.c_str());
  ImGui::SameLine();
  if (ImGui::SmallButton("123")) {
    nlohmann::json before = DocumentIO::FeatureToJson(feature);
    exprText.clear();
    CommitDiscrete(state, feature, before, index, commit);
  }
  ImGui::PopID();
}

// A reusable axis picker: global X/Y/Z, every earlier DatumAxisFeature by
// name, and (when sketchIdForLines names a sketch) that sketch's construction
// lines by entity id. Commits a change to owner.axis like a discrete combo.
void DrawAxisRefCombo(AppState& state, Feature& owner, AxisRef& axis,
                      size_t index, bool commit, uint64_t sketchIdForLines) {
  std::vector<std::string> labels = {"X", "Y", "Z"};
  std::vector<AxisRef> refs = {
      {AxisRef::Kind::X}, {AxisRef::Kind::Y}, {AxisRef::Kind::Z}};

  for (size_t i = 0; i < index; i++) {
    if (auto* da =
            dynamic_cast<DatumAxisFeature*>(state.document->GetFeature(i))) {
      AxisRef r;
      r.kind = AxisRef::Kind::DatumAxis;
      r.datumAxisId = da->GetId();
      labels.push_back(da->GetName());
      refs.push_back(r);
    }
  }

  // A custom axis (a point and a direction, set through the API) has no row
  // to pick it from; list the one this feature has, so the combo names it
  // instead of showing X, which it is not.
  if (axis.kind == AxisRef::Kind::Custom) {
    char buf[160];
    std::snprintf(buf, sizeof buf,
                  "Custom (%.3g, %.3g, %.3g) along (%.3g, %.3g, %.3g)",
                  axis.origin.x, axis.origin.y, axis.origin.z, axis.direction.x,
                  axis.direction.y, axis.direction.z);
    labels.push_back(buf);
    refs.push_back(axis);
  }

  if (sketchIdForLines != 0) {
    if (auto* sk = dynamic_cast<SketchFeature*>(
            state.document->FindFeatureById(sketchIdForLines))) {
      for (const auto& e : sk->entities) {
        const auto* line = std::get_if<sketch::Line>(&e);
        if (line == nullptr || !line->construction)
          continue; // only construction lines make sensible axes
        AxisRef r;
        r.kind = AxisRef::Kind::SketchLine;
        r.sketchId = sketchIdForLines;
        r.entityId = line->id;
        labels.push_back("Line " + std::to_string(line->id));
        refs.push_back(r);
      }
    }
  }

  int sel = 0;
  for (size_t i = 0; i < refs.size(); i++) {
    const AxisRef& r = refs[i];
    if (r.kind != axis.kind)
      continue;
    if ((r.kind == AxisRef::Kind::DatumAxis &&
         r.datumAxisId != axis.datumAxisId) ||
        (r.kind == AxisRef::Kind::SketchLine && r.entityId != axis.entityId))
      continue;
    sel = static_cast<int>(i);
    break;
  }

  std::vector<const char*> cstrs;
  cstrs.reserve(labels.size());
  for (const auto& s : labels)
    cstrs.push_back(s.c_str());
  if (LabeledCombo("Axis", &sel, cstrs.data(),
                   static_cast<int>(cstrs.size()))) {
    nlohmann::json before = DocumentIO::FeatureToJson(owner);
    axis = refs[static_cast<size_t>(sel)];
    CommitDiscrete(state, owner, before, index, commit);
  }
}

bool AcceptSketch(const Feature* f) {
  return dynamic_cast<const SketchFeature*>(f) != nullptr;
}
// A sketch (open chain) or a Curve3D — anything usable as a sweep/loft path or
// guide (mirrors SweepFeature's ResolveSweepPathWire).
// A sketch with at least one closed profile: what a cut is made from.
bool AcceptClosedSketch(const Feature* f) {
  const auto* sk = dynamic_cast<const SketchFeature*>(f);
  return sk != nullptr && !sketch::BuildLoops(sk->entities).empty();
}

// A sketch holding exactly one line: what a jog is located by.
bool AcceptJogLine(const Feature* f) {
  const auto* sk = dynamic_cast<const SketchFeature*>(f);
  if (sk == nullptr)
    return false;
  int lines = 0;
  for (const sketch::Entity& e : sk->entities)
    if (const auto* l = std::get_if<sketch::Line>(&e);
        l != nullptr && !l->construction)
      ++lines;
  return lines == 1;
}

bool AcceptPathLike(const Feature* f) {
  return dynamic_cast<const SketchFeature*>(f) != nullptr ||
         dynamic_cast<const CurveFeature*>(f) != nullptr;
}

// A combo over earlier features (index-filtered, i.e. only what this feature is
// allowed to reference) whose type passes `accept`, optionally led by a
// "(none)" = 0 entry. Reads/writes *target and commits like a discrete combo.
// The curve/sketch reference picker — the DrawAxisRefCombo of Curve3D-driven
// features.
void DrawFeatureRefCombo(AppState& state, Feature& owner, const char* label,
                         uint64_t* target, size_t index, bool commit,
                         bool allowNone, bool (*accept)(const Feature*)) {
  std::vector<std::string> labels;
  std::vector<uint64_t> ids;
  if (allowNone) {
    labels.emplace_back("(none)");
    ids.push_back(0);
  }
  for (size_t i = 0; i < index; i++) {
    Feature* f = state.document->GetFeature(i);
    if (accept(f)) {
      labels.push_back(f->GetName());
      ids.push_back(f->GetId());
    }
  }
  if (ids.empty()) {
    LeftLabel(label);
    ImGui::TextDisabled("(no candidates)");
    return;
  }
  int sel = 0;
  for (size_t i = 0; i < ids.size(); i++)
    if (ids[i] == *target) {
      sel = static_cast<int>(i);
      break;
    }
  std::vector<const char*> cstrs;
  cstrs.reserve(labels.size());
  for (const auto& s : labels)
    cstrs.push_back(s.c_str());
  if (LabeledCombo(label, &sel, cstrs.data(), static_cast<int>(cstrs.size()))) {
    nlohmann::json before = DocumentIO::FeatureToJson(owner);
    *target = ids[static_cast<size_t>(sel)];
    CommitDiscrete(state, owner, before, index, commit);
  }
}

// A datum fitted to a body (from_fit,
// docs/modeling/README.md#datums-on-a-scan): the body and the kind, shown;
// the seed point, editable; and what the last regeneration fitted there.
void DrawFitRefParams(AppState& state, Feature& f, meshfit::FitRef& fit,
                      const nlohmann::json& report, size_t index, bool commit) {
  const Feature* body = state.document->FindFeatureById(fit.bodyFeatureId);
  ImGui::Text("Fitted %s on %s", mesh::KindName(fit.kind),
              body != nullptr ? body->GetName().c_str() : "(missing)");
  HandleEdit(state, f, DragFloat3Row(state, "Point", &fit.pointMm.x), index,
             commit);
  if (fit.toleranceMm)
    ImGui::TextDisabled("Tolerance %.4g mm (its own)", *fit.toleranceMm);
  if (fit.clipSigma && *fit.clipSigma == 0)
    ImGui::TextDisabled("Every point used (no clip)");
  else if (fit.clipSigma)
    ImGui::TextDisabled("Clipped at %d sigma", *fit.clipSigma);
  if (fit.hints.Any())
    ImGui::TextWrapped("Hints: %s", fit.hints.Describe().c_str());
  if (report.is_object()) {
    ImGui::TextDisabled(
        "%zu triangles, %.3g mm RMS (%.3g max) within %.3g mm",
        report.value("triangles", size_t{0}), report.value("rms_mm", 0.0),
        report.value("max_mm", 0.0), report.value("tolerance_mm", 0.0));
    if (report.contains("radius_mm"))
      ImGui::TextDisabled("Radius %.4g mm", report.value("radius_mm", 0.0));
    if (report.contains("half_angle_deg"))
      ImGui::TextDisabled("Half angle %.4g deg",
                          report.value("half_angle_deg", 0.0));
    ImGui::TextDisabled("Used %zu points: sigma %.3g mm, form %.3g mm",
                        report.value("used", size_t{0}),
                        report.value("sigma_mm", 0.0),
                        report.value("form_mm", 0.0));
    if (report.contains("diameter_min_mm"))
      ImGui::TextDisabled("Diameter %.4g to %.4g mm",
                          report.value("diameter_min_mm", 0.0),
                          report.value("diameter_max_mm", 0.0));
    if (report.contains("warnings"))
      for (const auto& w : report.at("warnings"))
        ImGui::TextColored(ImVec4(0.95f, 0.6f, 0.3f, 1.0f), "%s",
                           w.get<std::string>().c_str());
  }
}

// Properties widgets for a datum plane: variant selector, parent (Offset/
// Angled), and the variant's expression-driven fields. Parent/kind/axis are
// discrete combos committed like the extrude Mode combo.
void DrawDatumPlaneParams(AppState& state, DatumPlaneFeature& dp, size_t index,
                          bool commit) {
  const auto discrete = [&](const nlohmann::json& before) {
    CommitDiscrete(state, dp, before, index, commit);
  };

  // A plane fitted to a body: its seed point, and what it fitted.
  if (dp.kind == DatumPlaneKind::FromFit) {
    DrawFitRefParams(state, dp, dp.fit, dp.FitReport(), index, commit);
    return;
  }
  // Variant.
  const char* kinds[] = {"Offset", "Angled", "Through 3 Points"};
  int kind = std::to_underlying(dp.kind);
  if (LabeledCombo("Type", &kind, kinds, 3)) {
    nlohmann::json before = DocumentIO::FeatureToJson(dp);
    dp.kind = static_cast<DatumPlaneKind>(kind);
    discrete(before);
  }

  // Parent plane (Offset/Angled only): the three base planes, then every
  // datum earlier in the history.
  if (dp.kind != DatumPlaneKind::ThroughPoints) {
    std::vector<const char*> labels = {SketchPlane::BasePlaneLabel(0),
                                       SketchPlane::BasePlaneLabel(1),
                                       SketchPlane::BasePlaneLabel(2)};
    std::vector<uint64_t> ids = {0, 0, 0}; // base planes carry id 0
    std::vector<PlaneType> bases = {PlaneType::XY, PlaneType::XZ,
                                    PlaneType::YZ};
    for (size_t i = 0; i < index; i++) {
      if (auto* other =
              dynamic_cast<DatumPlaneFeature*>(state.document->GetFeature(i))) {
        labels.push_back(other->GetName().c_str());
        ids.push_back(other->GetId());
        bases.push_back(PlaneType::XY);
      }
    }
    int sel = 0;
    if (dp.parentId != 0) {
      for (size_t i = 3; i < ids.size(); i++)
        if (ids[i] == dp.parentId)
          sel = static_cast<int>(i);
    } else {
      sel = static_cast<int>(dp.basePlane); // 0/1/2
    }
    if (LabeledCombo("Parent", &sel, labels.data(),
                     static_cast<int>(labels.size()))) {
      nlohmann::json before = DocumentIO::FeatureToJson(dp);
      dp.parentId = ids[static_cast<size_t>(sel)];
      dp.basePlane = bases[static_cast<size_t>(sel)];
      discrete(before);
    }
  }

  switch (dp.kind) {
  case DatumPlaneKind::Offset:
    ExprDim(state, dp, index, commit, "Offset", dp.offset);
    HandleEdit(state, dp, ImGui::Checkbox("Flip", &dp.flip), index, commit);
    break;
  case DatumPlaneKind::Angled: {
    DrawAxisRefCombo(state, dp, dp.axis, index, commit, /*sketch=*/0);
    ExprDim(state, dp, index, commit, "Angle (deg)", dp.angleDeg);
    break;
  }
  case DatumPlaneKind::ThroughPoints:
    DatumPointRow(state, dp, index, commit, "Point 1", dp.pFrame[0], dp.p0,
                  dp.pExpr[0]);
    DatumPointRow(state, dp, index, commit, "Point 2", dp.pFrame[1], dp.p1,
                  dp.pExpr[1]);
    DatumPointRow(state, dp, index, commit, "Point 3", dp.pFrame[2], dp.p2,
                  dp.pExpr[2]);
    break;
  }
}

// Properties widgets for a datum axis: kind selector plus the active variant's
// fields (world points, or the referenced sketch line shown read-only).
void DrawDatumAxisParams(AppState& state, DatumAxisFeature& da, size_t index,
                         bool commit) {
  if (da.kind == DatumAxisKind::FromFit) {
    DrawFitRefParams(state, da, da.fit, da.FitReport(), index, commit);
    return;
  }
  const char* kinds[] = {"Two Points", "Sketch Line", "Global X", "Global Y",
                         "Global Z"};
  int kind = std::to_underlying(da.kind);
  if (LabeledCombo("Type", &kind, kinds, 5)) {
    nlohmann::json before = DocumentIO::FeatureToJson(da);
    da.kind = static_cast<DatumAxisKind>(kind);
    CommitDiscrete(state, da, before, index, commit);
  }

  switch (da.kind) {
  case DatumAxisKind::TwoPoints:
    DatumPointRow(state, da, index, commit, "Point 1", da.pFrame[0], da.p0,
                  da.pExpr[0]);
    DatumPointRow(state, da, index, commit, "Point 2", da.pFrame[1], da.p1,
                  da.pExpr[1]);
    break;
  case DatumAxisKind::SketchLine:
    if (Feature* sk = state.document->FindFeatureById(da.sketchId)) {
      ImGui::Text("Line %u of %s", da.entityId, sk->GetName().c_str());
    } else {
      ImGui::TextColored(ImVec4(0.9f, 0.4f, 0.4f, 1.0f),
                         "Sketch line: missing");
    }
    break;
  case DatumAxisKind::GlobalX:
  case DatumAxisKind::GlobalY:
  case DatumAxisKind::GlobalZ:
  case DatumAxisKind::FromFit:
    break; // fully defined by the kind
  }
}

// A Frame as a pick row names it: "Barb / seat", or its id when it is gone.
std::string FrameLabel(const Document& doc, uint64_t id) {
  const std::string name = datumframe::DisplayName(doc, id);
  return name.empty() ? std::to_string(id) + " (missing)" : name;
}

// The shown value of a Frame's pick row: where the point is now.
std::string PointText(const glm::dvec3& p) {
  char buf[96];
  snprintf(buf, sizeof(buf), "(%.3g, %.3g, %.3g)", p.x, p.y, p.z);
  return buf;
}

// Properties widgets for a datum frame: kind, then the active variant's
// fields. Each variant's references are pick rows
// (docs/modeling/README.md#frames-in-the-editor): armed, a click on a face,
// an edge or a Frame's triad fills them, as the numbers and combos below
// them still do.
void DrawFrameParams(AppState& state, FrameFeature& fr, size_t index,
                     bool commit) {
  const char* kinds[] = {"Explicit", "From Element(s)", "Offset",
                         "Through points"};
  int kind = std::to_underlying(fr.kind);
  if (LabeledCombo("Type", &kind, kinds, 4)) {
    nlohmann::json before = DocumentIO::FeatureToJson(fr);
    const auto next = static_cast<FrameKind>(kind);
    if (next == FrameKind::Through && fr.kind != FrameKind::Through) {
      // Through the points the frame is at now: its origin, and one along
      // its Z by the scene's datum size -- the same Z, now standing on
      // points the editor can move or put on other Frames.
      const double reach = double(DatumHalfExtent(state));
      fr.throughOrigin = {0, fr.Origin(), {}};
      fr.toward = {0, fr.Origin() + reach * fr.ZAxis(), {}};
      fr.beside.reset(); // ticked on below; a seeded one would pin X
                         // where the next pick may well make it collinear
    }
    fr.kind = next;
    CommitDiscrete(state, fr, before, index, commit);
    // The new kind's first reference waits for the click: Offset its
    // parent, From element(s) its elements, the others their origin.
    if (const std::vector<SlotSpec> specs = SlotSpecsFor(fr); !specs.empty())
      ArmSlot(state, fr, specs.front().slot);
  }
  switch (fr.kind) {
  case FrameKind::Explicit:
    PickSlotRow(state, fr, PickSlot::FrameOrigin,
                PointText({fr.origin[0], fr.origin[1], fr.origin[2]}));
    PickSlotRow(state, fr, PickSlot::FrameAxis, PointText(fr.zAxis));
    ExprDim(state, fr, index, commit, "Origin X", fr.originExpr[0],
            fr.origin[0]);
    ExprDim(state, fr, index, commit, "Origin Y", fr.originExpr[1],
            fr.origin[1]);
    ExprDim(state, fr, index, commit, "Origin Z", fr.originExpr[2],
            fr.origin[2]);
    HandleEdit(state, fr, DragFloat3Row(state, "Z axis", &fr.zAxis.x), index,
               commit);
    HandleEdit(state, fr, DragFloat3Row(state, "X axis", &fr.xAxis.x), index,
               commit);
    break;
  case FrameKind::FromElement:
    PickSlotRow(state, fr, PickSlot::FrameElements,
                fr.elements.empty()
                    ? std::string()
                    : std::to_string(fr.elements.size()) +
                          (fr.elements.size() == 1 ? " element" : " elements"));
    RefListRows(state, fr, index, commit, fr.elements);
    HandleEdit(state, fr, ImGui::Checkbox("Flip Z", &fr.flip), index, commit);
    break;
  case FrameKind::Offset: {
    // Parent: the part origin or any earlier Frame, a published one too.
    PickSlotRow(state, fr, PickSlot::FrameParent,
                fr.parentId == 0
                    ? std::string("Part origin")
                    : "Frame " + FrameLabel(*state.document, fr.parentId));
    const uint64_t was = fr.parentId;
    if (FrameCombo(state, fr, index, "Parent", "Part origin", fr.parentId)) {
      const uint64_t now = fr.parentId;
      fr.parentId = was; // the feature as it was, for the undo step
      const nlohmann::json before = DocumentIO::FeatureToJson(fr);
      fr.parentId = now;
      CommitDiscrete(state, fr, before, index, commit);
    }
    ExprDim(state, fr, index, commit, "Offset X", fr.offsetExpr[0],
            fr.offset[0]);
    ExprDim(state, fr, index, commit, "Offset Y", fr.offsetExpr[1],
            fr.offset[1]);
    ExprDim(state, fr, index, commit, "Offset Z", fr.offsetExpr[2],
            fr.offset[2]);
    ExprDim(state, fr, index, commit, "Rotate X (deg)", fr.rotationExpr[0],
            fr.rotationDeg[0]);
    ExprDim(state, fr, index, commit, "Rotate Y (deg)", fr.rotationExpr[1],
            fr.rotationDeg[1]);
    ExprDim(state, fr, index, commit, "Rotate Z (deg)", fr.rotationExpr[2],
            fr.rotationDeg[2]);
    break;
  }
  case FrameKind::Through: {
    PickSlotRow(state, fr, PickSlot::FrameOrigin,
                PointText(fr.throughOrigin.at));
    PickSlotRow(state, fr, PickSlot::FrameToward, PointText(fr.toward.at));
    DatumPointRow(state, fr, index, commit, "Origin", fr.throughOrigin.frameId,
                  fr.throughOrigin.at, fr.throughOrigin.expr);
    DatumPointRow(state, fr, index, commit, "Toward", fr.toward.frameId,
                  fr.toward.at, fr.toward.expr);
    bool hasBeside = fr.beside.has_value();
    if (ImGui::Checkbox("X toward a point", &hasBeside)) {
      nlohmann::json before = DocumentIO::FeatureToJson(fr);
      if (hasBeside) // where X points now, by the datum size
        fr.beside = DatumPoint{
            0, fr.Origin() + double(DatumHalfExtent(state)) * fr.XAxis(), {}};
      else
        fr.beside.reset();
      CommitDiscrete(state, fr, before, index, commit);
    }
    if (fr.beside)
      DatumPointRow(state, fr, index, commit, "Beside", fr.beside->frameId,
                    fr.beside->at, fr.beside->expr);
    break;
  }
  }
}

// Properties widgets for a boolean: the operation plus two operand combos
// listing the body-producing features earlier in the history.
void DrawBooleanParams(AppState& state, BooleanFeature& boo, size_t index,
                       bool commit) {
  const char* ops[] = {"Union", "Subtract", "Intersect"};
  int op = std::to_underlying(boo.op);
  if (LabeledCombo("Operation", &op, ops, 3)) {
    nlohmann::json before = DocumentIO::FeatureToJson(boo);
    boo.op = static_cast<BooleanOp>(op);
    CommitDiscrete(state, boo, before, index, commit);
  }

  const auto producers = BodyProducers(*state.document, index);
  const auto operandCombo = [&](const char* label, uint64_t& operandId) {
    std::vector<const char*> labels;
    std::vector<uint64_t> ids;
    int sel = -1;
    for (size_t i = 0; i < producers.size(); i++) {
      labels.push_back(producers[i].second.c_str());
      ids.push_back(producers[i].first);
      if (producers[i].first == operandId) {
        sel = static_cast<int>(i);
      }
    }
    if (LabeledCombo(label, &sel, labels.data(),
                     static_cast<int>(labels.size())) &&
        sel >= 0) {
      nlohmann::json before = DocumentIO::FeatureToJson(boo);
      operandId = ids[static_cast<size_t>(sel)];
      CommitDiscrete(state, boo, before, index, commit);
    }
    if (operandId != 0 && sel < 0) {
      ImGui::SameLine();
      ImGui::TextColored(ImVec4(0.9f, 0.4f, 0.4f, 1.0f), "(missing)");
    }
  };
  // Pick slots first (click a body in the viewport); the combos below stay
  // as the precision path.
  PickSlotRow(state, boo, PickSlot::BooleanTarget,
              BodyRefLabel(state, boo.targetId));
  PickSlotRow(state, boo, PickSlot::BooleanTool,
              BodyRefLabel(state, boo.toolId));
  operandCombo("Target (list)", boo.targetId);
  operandCombo("Tool (list)", boo.toolId);
}

// A cradle: its block and scan, the clearance (the print process's gap
// unless set), the direction the object moves in, the sweep and the
// resolution (half the clearance unless set), and what the last build used.
void DrawCradleParams(AppState& state, CradleFeature& cr, size_t index,
                      bool commit) {
  PickSlotRow(state, cr, PickSlot::CradleTarget,
              BodyRefLabel(state, cr.targetId));
  PickSlotRow(state, cr, PickSlot::CradleTool, BodyRefLabel(state, cr.toolId));
  const auto toggle = [&](const char* label, bool& set, double& value,
                          double seed) {
    bool own = set;
    if (ImGui::Checkbox(label, &own)) {
      nlohmann::json before = DocumentIO::FeatureToJson(cr);
      set = own;
      if (own && !(value > 0.0))
        value = seed;
      CommitDiscrete(state, cr, before, index, commit);
    }
  };
  const nlohmann::json report = cr.ReportJson();
  double usedC = report.is_object() ? report.value("clearance_mm", 0.0) : 0.0;
  double usedH = report.is_object() ? report.value("resolution_mm", 0.0) : 0.0;
  // Seeded from what the last build used, else from the scan's own size (a
  // five-hundredth of its diagonal), never a literal.
  double scanDiag = 0.0;
  for (const Body& b : state.document->GetBodies())
    if (b.createdBy == cr.toolId) {
      glm::dvec3 lo, hi;
      if (BodyBounds(b, lo, hi))
        scanDiag = std::max(scanDiag, glm::length(hi - lo));
    }
  if (usedC <= 0.0)
    usedC = scanDiag / 500.0;
  if (usedH <= 0.0)
    usedH = usedC / 2.0;
  toggle("Own clearance", cr.hasClearance, cr.clearanceMm.value, usedC);
  if (cr.hasClearance)
    ExprDim(state, cr, index, commit, "Clearance (mm)", cr.clearanceMm, 0.001);
  else
    ImGui::TextDisabled("Clearance: the print process's gap a side");
  // The direction the object moves in: one of the six axes; another vector
  // (set over RPC) shows as custom.
  const char* dirs[] = {"Down (-Z)", "Up (+Z)", "-X", "+X", "-Y", "+Y"};
  const glm::dvec3 axes[] = {{0, 0, -1}, {0, 0, 1},  {-1, 0, 0},
                             {1, 0, 0},  {0, -1, 0}, {0, 1, 0}};
  int sel = -1;
  for (int i = 0; i < 6; i++)
    if (glm::length(glm::normalize(cr.direction) - axes[i]) < 1e-9)
      sel = i;
  if (AnyBound(cr.directionExpr))
    // A direction a variable drives: its texts, each kept and unbindable.
    ExprVec3(state, cr, index, commit, "Direction", cr.direction,
             cr.directionExpr);
  else if (sel < 0)
    ImGui::TextDisabled("Direction: custom [%g, %g, %g]", cr.direction.x,
                        cr.direction.y, cr.direction.z);
  if (LabeledCombo("Moves in", &sel, dirs, 6) && sel >= 0) {
    nlohmann::json before = DocumentIO::FeatureToJson(cr);
    cr.direction = axes[sel];
    cr.directionExpr = {}; // an axis picked is a literal again
    CommitDiscrete(state, cr, before, index, commit);
  }
  {
    bool sweep = cr.sweep;
    if (ImGui::Checkbox("Lifts out (no undercuts)", &sweep)) {
      nlohmann::json before = DocumentIO::FeatureToJson(cr);
      cr.sweep = sweep;
      CommitDiscrete(state, cr, before, index, commit);
    }
  }
  toggle("Own resolution", cr.hasResolution, cr.resolutionMm.value, usedH);
  if (cr.hasResolution)
    ExprDim(state, cr, index, commit, "Resolution (mm)", cr.resolutionMm,
            0.001);
  if (report.is_object())
    ImGui::TextDisabled("Cut at %.3g mm clearance, %.3g mm cells: within "
                        "%.3g mm of the scan",
                        report.value("clearance_mm", 0.0),
                        report.value("resolution_mm", 0.0),
                        report.value("deviation_mm", 0.0));
}

void DrawConvexHullParams(AppState& state, ConvexHullFeature& ch, size_t index,
                          bool commit) {
  bool ref = ch.reference;
  if (ImGui::Checkbox("Reference body", &ref)) {
    nlohmann::json before = DocumentIO::FeatureToJson(ch);
    ch.reference = ref;
    CommitDiscrete(state, ch, before, index, commit);
  }
  const nlohmann::json report = ch.ReportJson();
  const double usedDefl =
      report.is_object() ? report.value("deflection_mm", 0.0) : 0.0;
  bool customDefl = ch.hasDeflection;
  if (ImGui::Checkbox("Own deflection", &customDefl)) {
    nlohmann::json before = DocumentIO::FeatureToJson(ch);
    ch.hasDeflection = customDefl;
    if (customDefl && !(ch.deflectionMm.value > 0.0))
      ch.deflectionMm.value = usedDefl > 0.0 ? usedDefl : 0.05;
    CommitDiscrete(state, ch, before, index, commit);
  }
  if (ch.hasDeflection) {
    ExprDim(state, ch, index, commit, "Deflection (mm)", ch.deflectionMm, 1e-4);
  } else if (usedDefl > 0.0) {
    ImGui::TextDisabled("Deflection: %.4g mm (from box)", usedDefl);
  }
  PickSlotRow(state, ch, PickSlot::ConvexHullSources,
              ch.sources.empty()
                  ? ""
                  : std::to_string(ch.sources.size()) + " selected");
  for (size_t i = 0; i < ch.sources.size(); i++) {
    ImGui::PushID(static_cast<int>(i));
    const Feature* src = state.document
                             ? state.document->FindFeatureById(ch.sources[i])
                             : nullptr;
    const std::string label =
        src ? src->GetName() : ("#" + std::to_string(ch.sources[i]));
    if (ImGui::SmallButton("x")) {
      nlohmann::json before = DocumentIO::FeatureToJson(ch);
      ch.sources.erase(ch.sources.begin() + static_cast<ptrdiff_t>(i));
      CommitDiscrete(state, ch, before, index, commit);
      ImGui::PopID();
      break;
    }
    ImGui::SameLine();
    ImGui::TextUnformatted(label.c_str());
    ImGui::PopID();
  }
}

// A combo listing earlier body-producing features; sets `sourceId`.
void SourceBodyCombo(AppState& state, Feature& owner, uint64_t& sourceId,
                     size_t index, bool commit) {
  const auto producers = BodyProducers(*state.document, index);
  std::vector<const char*> labels;
  std::vector<uint64_t> ids;
  int sel = -1;
  for (size_t i = 0; i < producers.size(); i++) {
    labels.push_back(producers[i].second.c_str());
    ids.push_back(producers[i].first);
    if (producers[i].first == sourceId)
      sel = static_cast<int>(i);
  }
  if (LabeledCombo("Source", &sel, labels.data(),
                   static_cast<int>(labels.size())) &&
      sel >= 0) {
    nlohmann::json before = DocumentIO::FeatureToJson(owner);
    sourceId = ids[static_cast<size_t>(sel)];
    CommitDiscrete(state, owner, before, index, commit);
  }
  if (sourceId != 0 && sel < 0) {
    ImGui::SameLine();
    ImGui::TextColored(ImVec4(0.9f, 0.4f, 0.4f, 1.0f), "(missing)");
  }
}

// A plane picker (base planes + earlier datum planes); sets planeId/basePlane
// the same way DrawDatumPlaneParams' parent combo does.
// `onChanged` runs after the new plane is stored and BEFORE the commit, so
// anything derived from the plane (a split's offset) is part of the same
// edit rather than a second, uncommitted one.
void PlaneRefCombo(AppState& state, Feature& owner, uint64_t& planeId,
                   PlaneType& basePlane, size_t index, bool commit,
                   const std::function<void()>& onChanged = {}) {
  std::vector<const char*> labels = {SketchPlane::BasePlaneLabel(0),
                                     SketchPlane::BasePlaneLabel(1),
                                     SketchPlane::BasePlaneLabel(2)};
  std::vector<uint64_t> ids = {0, 0, 0};
  std::vector<PlaneType> bases = {PlaneType::XY, PlaneType::XZ, PlaneType::YZ};
  for (size_t i = 0; i < index; i++) {
    if (auto* dp =
            dynamic_cast<DatumPlaneFeature*>(state.document->GetFeature(i))) {
      labels.push_back(dp->GetName().c_str());
      ids.push_back(dp->GetId());
      bases.push_back(PlaneType::XY);
    }
  }
  int sel = 0;
  if (planeId != 0) {
    for (size_t i = 3; i < ids.size(); i++)
      if (ids[i] == planeId)
        sel = static_cast<int>(i);
  } else {
    sel = static_cast<int>(basePlane);
  }
  if (LabeledCombo("Plane", &sel, labels.data(),
                   static_cast<int>(labels.size()))) {
    nlohmann::json before = DocumentIO::FeatureToJson(owner);
    planeId = ids[static_cast<size_t>(sel)];
    basePlane = bases[static_cast<size_t>(sel)];
    if (onChanged)
      onChanged();
    CommitDiscrete(state, owner, before, index, commit);
  }
}

// Properties widgets for a mirror/pattern: kind, source body, and the kind's
// plane (mirror) or axis + count + spacing/angle (linear/circular).
void DrawPatternParams(AppState& state, PatternFeature& pat, size_t index,
                       bool commit) {
  const char* kinds[] = {"Mirror", "Linear", "Circular"};
  int kind = std::to_underlying(pat.kind);
  if (LabeledCombo("Type", &kind, kinds, 3)) {
    nlohmann::json before = DocumentIO::FeatureToJson(pat);
    pat.kind = static_cast<PatternKind>(kind);
    CommitDiscrete(state, pat, before, index, commit);
  }

  PickSlotRow(state, pat, PickSlot::PatternSource,
              BodyRefLabel(state, pat.sourceId));
  SourceBodyCombo(state, pat, pat.sourceId, index, commit);

  switch (pat.kind) {
  case PatternKind::Mirror:
    PlaneRefCombo(state, pat, pat.planeId, pat.basePlane, index, commit);
    break;
  case PatternKind::Linear:
    DrawAxisRefCombo(state, pat, pat.axis, index, commit, /*sketch=*/0);
    ExprCount(state, pat, index, commit, "Count", pat.count);
    ExprDim(state, pat, index, commit, "Spacing", pat.spacing);
    break;
  case PatternKind::Circular:
    DrawAxisRefCombo(state, pat, pat.axis, index, commit, /*sketch=*/0);
    ExprCount(state, pat, index, commit, "Count", pat.count);
    ExprDim(state, pat, index, commit, "Angle (deg)", pat.angleDeg);
    break;
  }
}

// Toggles `r` in a face-ref list (multi slots): present → removed.
bool ToggleRefInList(std::vector<ElementRef>& v, const ElementRef& r) {
  const auto it = std::find_if(v.begin(), v.end(), [&](const ElementRef& e) {
    return e.featureId == r.featureId && e.name == r.name;
  });
  if (it != v.end())
    v.erase(it);
  else
    v.push_back(r);
  return true;
}

// A direct edit's face list (docs/modeling/README.md#direct-edit): one body,
// named by the first face, as Draft's is. A face picked afresh is
// fingerprinted afresh, so re-picking a positional face that no longer
// matches its print is the repair it should be.
bool ToggleDirectFace(uint64_t& bodyId, std::vector<ElementRef>& faces,
                      directedit::Fingerprints& prints,
                      const SelectionItem& item) {
  if (item.kind != SelectionItem::Kind::Face)
    return false;
  if (faces.empty())
    bodyId = item.element.featureId;
  else if (item.element.featureId != bodyId)
    return false;
  prints.erase(item.element.name);
  ToggleRefInList(faces, item.element);
  return true;
}

// Where a pick puts a Frame's point and which way it aims Z
// (docs/modeling/README.md#frames-in-the-editor): a planar face's centroid
// and normal, a round face's or a circular edge's centre and axis, a
// straight edge's end nearest the click -- its vertex -- and its direction
// (the middle when the pick was no click), a Frame's origin and axes.
struct PickedPlace {
  glm::dvec3 point{0.0};
  glm::dvec3 z{0.0};
  glm::dvec3 x{0.0}; // a Frame's X, a planar face's in-plane axis; else 0
};

// An earlier Frame of feature `index`'s part that `item` (its triad, its
// row) names, or null with `why`.
const FrameFeature* PickedFrame(const AppState& state, size_t index,
                                const SelectionItem& item, std::string& why) {
  if (item.kind != SelectionItem::Kind::Feature || !state.document)
    return nullptr;
  for (const FrameChoice& c : EarlierFrames(*state.document, index))
    if (c.id == item.id) {
      why = c.why;
      return c.why.empty() ? dynamic_cast<const FrameFeature*>(
                                 datumframe::FindById(*state.document, c.id))
                           : nullptr;
    }
  const Feature* f = state.document->FindFeatureById(item.id);
  why = (f != nullptr ? "'" + f->GetName() + "'" : std::string("that"));
  why += dynamic_cast<const FrameFeature*>(f) != nullptr
             ? " is not a Frame before this one"
             : " is not a Frame";
  return nullptr;
}

bool PlaceOfPick(const AppState& state, size_t index, const SelectionItem& item,
                 PickedPlace& out, std::string& why) {
  if (item.kind == SelectionItem::Kind::Feature) {
    const FrameFeature* fr = PickedFrame(state, index, item, why);
    if (fr == nullptr)
      return false;
    out = {fr->Origin(), fr->ZAxis(), fr->XAxis()};
    return true;
  }
  if ((item.kind != SelectionItem::Kind::Face &&
       item.kind != SelectionItem::Kind::Edge) ||
      !state.document) {
    why = "a Frame takes a face, an edge or another Frame";
    return false;
  }
  // The bodies before the Frame, where its elements resolve; then what is
  // on screen (a later feature's face gives numbers as well).
  const std::vector<Body>* before =
      index > 0 ? state.document->CachedBodiesAfter(index - 1) : nullptr;
  for (const std::vector<Body>* bodies :
       {before, &state.document->GetBodies()}) {
    if (bodies == nullptr)
      continue;
    bool circular = false;
    std::string elementWhy;
    if (frame::ElementFrame(*bodies, item.element, out.point, out.z, out.x,
                            circular, elementWhy))
      return true;
    for (const Body& b : *bodies) {
      if (b.createdBy != item.element.featureId)
        continue;
      const auto edge = b.elementMap.ResolveEdge(item.element.name);
      if (!edge)
        continue;
      const auto info = Measure::DescribeEdgeAt(b, *edge);
      const auto lines = b.shape.GenerateEdgePolylines();
      const auto at = static_cast<size_t>(*edge);
      if (!info || info->kind != "line" || at >= lines.size() ||
          lines[at].size() < 2) {
        why = "edge '" + item.element.name +
              "' is neither straight nor circular; a Frame takes a line's "
              "end and direction, or a circle's centre and axis";
        return false;
      }
      const glm::dvec3 a(lines[at].front());
      const glm::dvec3 e(lines[at].back());
      out.z = glm::normalize(e - a);
      out.x = glm::dvec3(0.0);
      out.point = info->midpoint;
      // A click: the end nearer to it, the vertex the person aimed at.
      if (state.slotPick.Active()) {
        const glm::dvec3 hit = state.slotPick.hitPoint;
        out.point = glm::length(hit - a) <= glm::length(hit - e) ? a : e;
      }
      return true;
    }
    why = elementWhy;
  }
  return false;
}

// Writes one picked item into the feature field `slot` names. Returns true
// when the feature changed (the caller commits). The blend-edge case needs
// the pick's render handles (meshId/index) for the input-body remap; other
// slots ignore them.
bool ApplySlotItem(AppState& state, Feature& f, PickSlot slot,
                   const SelectionItem& item, uint32_t meshId, uint32_t index,
                   bool liveRegen = true) {
  switch (slot) {
  case PickSlot::ExtrudeEndFace:
    if (auto* ext = dynamic_cast<ExtrudeFeature*>(&f);
        ext != nullptr && item.kind == SelectionItem::Kind::Face) {
      ext->endTarget = item.element;
      return true;
    }
    return false;
  case PickSlot::BooleanTarget:
  case PickSlot::BooleanTool:
    if (auto* boo = dynamic_cast<BooleanFeature*>(&f);
        boo != nullptr && item.kind == SelectionItem::Kind::Body) {
      (slot == PickSlot::BooleanTarget ? boo->targetId : boo->toolId) = item.id;
      return true;
    }
    return false;
  case PickSlot::CradleTarget:
  case PickSlot::CradleTool:
    if (auto* cr = dynamic_cast<CradleFeature*>(&f);
        cr != nullptr && item.kind == SelectionItem::Kind::Body) {
      (slot == PickSlot::CradleTarget ? cr->targetId : cr->toolId) = item.id;
      return true;
    }
    return false;
  case PickSlot::FrameOrigin:
  case PickSlot::FrameAxis:
  case PickSlot::FrameToward:
  case PickSlot::FrameParent: {
    auto* fr = dynamic_cast<FrameFeature*>(&f);
    if (fr == nullptr || !state.document)
      return false;
    size_t at = state.document->FeatureCount();
    (void)state.document->FindFeatureById(fr->GetId(), &at);
    std::string why;
    const auto refuse = [&] {
      if (state.slotPick.Active() && state.slotPick.featureId == f.GetId())
        state.slotPick.miss = "Not taken: " + why;
      return false;
    };
    // A Frame is the parent, or the point a through Frame stands on.
    if (slot == PickSlot::FrameParent ||
        (fr->kind == FrameKind::Through &&
         item.kind == SelectionItem::Kind::Feature)) {
      const FrameFeature* on = PickedFrame(state, at, item, why);
      if (on == nullptr) {
        if (why.empty())
          why = "the parent is a Frame: its triad, or its row in the tree";
        return refuse();
      }
      uint64_t& id = slot == PickSlot::FrameParent ? fr->parentId
                     : slot == PickSlot::FrameToward
                         ? fr->toward.frameId
                         : fr->throughOrigin.frameId;
      if (slot != PickSlot::FrameParent)
        (slot == PickSlot::FrameToward ? fr->toward : fr->throughOrigin)
            .expr = {};
      id = on->GetId();
      return true;
    }
    PickedPlace place;
    if (!PlaceOfPick(state, at, item, place, why))
      return refuse();
    if (slot == PickSlot::FrameAxis) {
      fr->zAxis = place.z;
      // X square to the new Z: the element's own where it has one, else the
      // frame's X laid square (frame::Build's rule when it is parallel).
      fr->xAxis = frame::XAxis(frame::Build(
          glm::dvec3(0.0),
          glm::dot(place.x, place.x) > 0.0 ? place.x : fr->xAxis, place.z));
      return true;
    }
    if (fr->kind == FrameKind::Through) {
      (slot == PickSlot::FrameToward ? fr->toward : fr->throughOrigin) = {
          0, place.point, {}};
      return true;
    }
    for (int k = 0; k < 3; k++) {
      fr->origin[k] = place.point[k];
      fr->originExpr[k].clear();
    }
    return true;
  }
  case PickSlot::FrameElements:
    if (auto* fr = dynamic_cast<FrameFeature*>(&f);
        fr != nullptr && (item.kind == SelectionItem::Kind::Face ||
                          item.kind == SelectionItem::Kind::Edge))
      return ToggleRefInList(fr->elements, item.element);
    return false;
  case PickSlot::ExtrudeCutBodies:
    if (auto* ext = dynamic_cast<ExtrudeFeature*>(&f);
        ext != nullptr && ext->mode == ExtrudeMode::Cut &&
        item.kind == SelectionItem::Kind::Body && item.id != 0) {
      const auto it =
          std::find(ext->cutBodies.begin(), ext->cutBodies.end(), item.id);
      if (it == ext->cutBodies.end()) {
        ext->cutBodies.push_back(item.id);
        return true;
      }
      if (liveRegen) {
        ext->cutBodies.erase(it);
        return true;
      }
    }
    return false;
  case PickSlot::ConvexHullSources:
    if (auto* ch = dynamic_cast<ConvexHullFeature*>(&f);
        ch != nullptr && (item.kind == SelectionItem::Kind::Body ||
                          item.kind == SelectionItem::Kind::Feature)) {
      if (item.kind == SelectionItem::Kind::Feature && state.document) {
        const Feature* src = state.document->FindFeatureById(item.id);
        bool valid = dynamic_cast<const SketchFeature*>(src) != nullptr ||
                     dynamic_cast<const FrameFeature*>(src) != nullptr;
        if (!valid) {
          for (const Body& b : state.document->GetBodies()) {
            if (b.createdBy == item.id) {
              valid = true;
              break;
            }
          }
        }
        if (!valid)
          return false;
      }
      const auto it =
          std::find(ch->sources.begin(), ch->sources.end(), item.id);
      if (it == ch->sources.end()) {
        ch->sources.push_back(item.id);
        return true;
      }
      if (liveRegen) {
        ch->sources.erase(it);
        return true;
      }
      return false;
    }
    return false;
  case PickSlot::PatternSource:
    if (auto* pat = dynamic_cast<PatternFeature*>(&f);
        pat != nullptr && item.kind == SelectionItem::Kind::Body) {
      pat->sourceId = item.id;
      return true;
    }
    return false;
  case PickSlot::ShellBody:
    if (auto* sh = dynamic_cast<ShellFeature*>(&f);
        sh != nullptr && item.kind == SelectionItem::Kind::Body) {
      sh->bodyId = item.id;
      return true;
    }
    return false;
  case PickSlot::RibBody:
    if (auto* rb = dynamic_cast<RibFeature*>(&f);
        rb != nullptr && item.kind == SelectionItem::Kind::Body) {
      rb->bodyId = item.id;
      return true;
    }
    return false;
  case PickSlot::ThreadFace:
    if (auto* th = dynamic_cast<ThreadFeature*>(&f);
        th != nullptr && item.kind == SelectionItem::Kind::Face) {
      th->face = item.element;
      // In the tool, the face sizes the thread: the thread a scan on it
      // carries (pitch, size and hand read off it), else the metric size
      // the face carries -- not the M8 the tool opened with, which fitted
      // only an M8.
      if (state.pendingFeatureId == f.GetId()) {
        if (const auto scan =
                state.document != nullptr
                    ? ThreadFromScan(state.document->GetBodies(), th->face)
                    : std::nullopt) {
          th->designation = scan->designation;
          th->pitch = scan->pitch;
          th->rightHanded = scan->rightHanded;
          // Remembered so the window can say where the thread came from.
          state.scanSeed = {f.GetId(), 0.0, scan->designation, scan->pitch,
                            scan->rightHanded};
        } else if (const std::string size = ThreadForFace(state, th->face);
                   !size.empty()) {
          if (const auto row = threads::Lookup(size)) {
            th->designation = row->designation;
            th->pitch = row->pitch;
          }
        }
      }
      return true;
    }
    return false;
  case PickSlot::DeleteFaceFaces:
    if (auto* del = dynamic_cast<DeleteFaceFeature*>(&f))
      return ToggleDirectFace(del->bodyId, del->faces, del->fingerprints, item);
    return false;
  case PickSlot::OffsetFaceFaces:
    if (auto* off = dynamic_cast<OffsetFaceFeature*>(&f)) {
      const bool first = off->faces.empty();
      if (!ToggleDirectFace(off->bodyId, off->faces, off->fingerprints, item))
        return false;
      // The first face of a fresh tool derives the distance from itself.
      if (first && !off->faces.empty() && off->distance.expr.empty() &&
          state.pendingFeatureId == f.GetId())
        off->distance = SizeFromFace(state, off->faces.front(), off->distance);
      return true;
    }
    return false;
  case PickSlot::MoveFaceFaces:
    if (auto* mv = dynamic_cast<MoveFaceFeature*>(&f)) {
      const bool first = mv->faces.empty();
      if (!ToggleDirectFace(mv->bodyId, mv->faces, mv->fingerprints, item))
        return false;
      const bool literal =
          std::all_of(mv->translateExpr.begin(), mv->translateExpr.end(),
                      [](const std::string& e) { return e.empty(); });
      if (first && !mv->faces.empty() && literal &&
          state.pendingFeatureId == f.GetId())
        mv->translate = DefaultFaceMove(state, mv->faces);
      return true;
    }
    return false;
  case PickSlot::ReplaceFaceFace:
    if (auto* rp = dynamic_cast<ReplaceFaceFeature*>(&f);
        rp != nullptr && item.kind == SelectionItem::Kind::Face) {
      rp->fingerprints.erase(rp->face.name);
      rp->face = item.element;
      rp->bodyId = item.element.featureId;
      rp->fingerprints.erase(rp->face.name);
      return true;
    }
    return false;
  case PickSlot::ReplaceFaceTarget:
    if (auto* rp = dynamic_cast<ReplaceFaceFeature*>(&f)) {
      if (item.kind == SelectionItem::Kind::Face) {
        rp->fingerprints.erase(rp->targetFace.name);
        rp->targetKind = ReplaceTargetKind::Face;
        rp->targetFace = item.element;
        rp->fingerprints.erase(rp->targetFace.name);
        return true;
      }
      if (item.kind == SelectionItem::Kind::Feature && state.document) {
        const Feature* row = state.document->FindFeatureById(item.id);
        if (dynamic_cast<const DatumPlaneFeature*>(row) != nullptr) {
          rp->targetKind = ReplaceTargetKind::Plane;
          rp->targetId = item.id;
          rp->targetFace = {};
          return true;
        }
        if (dynamic_cast<const SketchFeature*>(row) != nullptr) {
          rp->targetKind = ReplaceTargetKind::Sketch;
          rp->targetId = item.id;
          rp->targetFace = {};
          return true;
        }
      }
    }
    return false;
  case PickSlot::CamHub:
    if (item.kind != SelectionItem::Kind::Face)
      return false;
    if (auto* cp = dynamic_cast<CamProfileFeature*>(&f)) {
      cp->face = item.element;
      cp->frameId = 0;
      return true;
    }
    return false;
  case PickSlot::SnapHookFace:
    if (item.kind != SelectionItem::Kind::Face)
      return false;
    if (auto* sh = dynamic_cast<SnapHookFeature*>(&f)) {
      sh->face = item.element;
      // A new face is a new plane: the hook starts at its middle, its
      // nose along the face, there to be seen and turned. On a curved face
      // any way will do, since the hook then says the face must be flat.
      sh->at.reset();
      sh->toward = glm::dvec3(1.0, 0.0, 0.0);
      if (state.document != nullptr)
        for (const Body& b : state.document->GetBodies()) {
          const auto idx = b.createdBy == item.element.featureId
                               ? b.elementMap.Resolve(item.element.name)
                               : std::nullopt;
          glm::dvec3 centre, normal, uAxis;
          if (idx && b.shape.FacePlane(*idx, centre, normal, uAxis))
            sh->toward = uAxis;
        }
      return true;
    }
    return false;
  case PickSlot::GearBlank:
    if (item.kind != SelectionItem::Kind::Face)
      return false;
    if (auto* wo = dynamic_cast<WormFeature*>(&f)) {
      wo->face = item.element;
      return true;
    }
    if (auto* ww = dynamic_cast<WormWheelFeature*>(&f)) {
      ww->face = item.element;
      return true;
    }
    return false;
  case PickSlot::FlatPatternBody:
    if (auto* fp = dynamic_cast<FlatPatternFeature*>(&f);
        fp != nullptr && item.kind == SelectionItem::Kind::Body) {
      fp->bodyId = item.id;
      return true;
    }
    return false;
  case PickSlot::CornerReliefBody:
    if (auto* cr = dynamic_cast<CornerReliefFeature*>(&f);
        cr != nullptr && item.kind == SelectionItem::Kind::Body) {
      cr->bodyId = item.id;
      return true;
    }
    return false;
  case PickSlot::HemEdges:
    if (auto* hm = dynamic_cast<HemFeature*>(&f);
        hm != nullptr && item.kind == SelectionItem::Kind::Edge) {
      if (!hm->edges.empty() &&
          item.element.featureId != hm->edges.front().featureId)
        return false;
      return ToggleRefInList(hm->edges, item.element);
    }
    return false;
  case PickSlot::UnfoldBody:
    if (auto* uf = dynamic_cast<UnfoldFeature*>(&f);
        uf != nullptr && item.kind == SelectionItem::Kind::Body) {
      uf->bodyId = item.id;
      return true;
    }
    return false;
  case PickSlot::EdgeFlangeEdges:
    if (auto* ef = dynamic_cast<EdgeFlangeFeature*>(&f);
        ef != nullptr && item.kind == SelectionItem::Kind::Edge) {
      // Every picked edge has to be on ONE sheet body — a flange bends a
      // panel, not two parts at once — so the first pick names the body and
      // a later edge from elsewhere is refused rather than left to break
      // regeneration. The same rule Shell's open faces follow.
      if (!ef->edges.empty() &&
          item.element.featureId != ef->edges.front().featureId)
        return false;
      return ToggleRefInList(ef->edges, item.element);
    }
    return false;
  case PickSlot::ShellOpenFaces:
    if (auto* sh = dynamic_cast<ShellFeature*>(&f);
        sh != nullptr && item.kind == SelectionItem::Kind::Face) {
      // Execute demands every open face belong to `bodyId`. The first face
      // therefore NAMES the body (overriding the default, since a face is the
      // more specific statement); once a list exists, a face from elsewhere is
      // refused rather than left to break regeneration.
      if (sh->openFaces.empty())
        sh->bodyId = item.element.featureId;
      else if (item.element.featureId != sh->bodyId)
        return false;
      const bool changed = ToggleRefInList(sh->openFaces, item.element);
      return changed;
    }
    return false;
  case PickSlot::DraftFaces:
    if (auto* dr = dynamic_cast<DraftFeature*>(&f);
        dr != nullptr && item.kind == SelectionItem::Kind::Face) {
      // Draft has no body slot at all, and Execute rejects faces whose
      // featureId != bodyId — so the picks have to write it (nothing in the
      // UI ever did, which is why the tool could not work from the GUI).
      if (dr->faces.empty())
        dr->bodyId = item.element.featureId;
      else if (item.element.featureId != dr->bodyId)
        return false;
      const bool changed = ToggleRefInList(dr->faces, item.element);
      if (dr->faces.empty())
        dr->bodyId = 0; // emptied the list: the next pick re-chooses the body
      return changed;
    }
    return false;
  case PickSlot::SplitBody:
    if (auto* sp = dynamic_cast<SplitFeature*>(&f);
        sp != nullptr && item.kind == SelectionItem::Kind::Body) {
      sp->bodyId = item.id;
      return true;
    }
    return false;
  case PickSlot::SplitKnifeFace:
    if (auto* sp = dynamic_cast<SplitFeature*>(&f);
        sp != nullptr && item.kind == SelectionItem::Kind::Face) {
      // The knife face must be a face OF the body being split, so the pick
      // sets both — picking a face on another body re-targets the split.
      sp->face = item.element;
      sp->bodyId = item.element.featureId;
      return true;
    }
    return false;
  case PickSlot::RefineBody:
    if (auto* rf = dynamic_cast<RefineFeature*>(&f);
        rf != nullptr && item.kind == SelectionItem::Kind::Body) {
      rf->bodyId = item.id;
      return true;
    }
    return false;
  case PickSlot::BlendEdges:
    if (auto* fil = dynamic_cast<FilletFeature*>(&f);
        fil != nullptr && item.kind == SelectionItem::Kind::Face) {
      // A face stands for the edges round it (commits internally too).
      // The click's point, when this pick is a click (a seeded preselection
      // has none, and resolves by name: nothing is blended yet).
      std::optional<glm::dvec3> probe;
      if (state.slotPick.Active() && state.slotPick.featureId == f.GetId())
        probe = state.slotPick.hitPoint;
      ApplyBlendFacePick(state, *fil, item.element, probe, liveRegen);
      return false;
    }
    if (auto* fil = dynamic_cast<FilletFeature*>(&f);
        fil != nullptr && item.kind == SelectionItem::Kind::Edge) {
      // Toggles + commits internally (the remap needs its own error path).
      const bool first = fil->edges.empty();
      ApplyBlendEdgePick(state, *fil, item.element, meshId, index, liveRegen);
      // The first edge of a fresh tool on a model at a scan: the size the
      // scan reads there (a round's radius, a chamfer's distance), not the
      // tenth of the body the tool opened with.
      if (first && fil->edges.size() == 1 && fil->radius.expr.empty() &&
          state.pendingFeatureId == f.GetId() && state.document != nullptr) {
        size_t at = 0;
        const std::vector<Body>* input =
            state.document->FindFeatureById(fil->GetId(), &at) != nullptr &&
                    at > 0
                ? state.document->CachedBodiesAfter(at - 1)
                : nullptr;
        if (input != nullptr)
          if (const auto size =
                  BlendFromScan(*input, fil->edges.front(),
                                fil->op == EdgeBlendOp::Chamfer)) {
            fil->radius = *size;
            state.scanSeed = {f.GetId(), *size, {}, 0.0, true};
            if (liveRegen)
              state.document->Regenerate();
          }
      }
      return false;
    }
    return false;
  case PickSlot::ExtrudeRegions:
  case PickSlot::RevolveRegions:
    if (item.kind == SelectionItem::Kind::SketchRegion) {
      const std::vector<uint32_t> ids = ParseRegionIds(item.element.name);
      std::vector<std::vector<uint32_t>>* regions = nullptr;
      uint64_t sketchId = 0;
      if (auto* ext = dynamic_cast<ExtrudeFeature*>(&f)) {
        regions = &ext->regions;
        sketchId = ext->sketchId;
      } else if (auto* rev = dynamic_cast<RevolveFeature*>(&f)) {
        regions = &rev->regions;
        sketchId = rev->sketchId;
      }
      if (regions != nullptr && !ids.empty()) {
        // One click picks the loop's whole pattern/mirror family (a linked
        // pattern is ONE thing — see SketchFeature::SiblingRegions); a click
        // on any already-picked member removes the family again. Ctrl narrows
        // it to THIS region alone — the four-of-five-holes intent, which the
        // family toggle would otherwise make unreachable by clicking.
        std::vector<std::vector<uint32_t>> family = {ids};
        if (!ImGui::GetIO().KeyCtrl && state.document != nullptr)
          if (auto* sk = dynamic_cast<SketchFeature*>(
                  state.document->FindFeatureById(sketchId)))
            family = sk->SiblingRegions(ids);
        const bool present =
            std::find(regions->begin(), regions->end(), ids) != regions->end();
        for (const std::vector<uint32_t>& r : family) {
          const auto it = std::find(regions->begin(), regions->end(), r);
          if (present) {
            if (it != regions->end())
              regions->erase(it);
          } else if (it == regions->end()) {
            regions->push_back(r);
          }
        }
        return true;
      }
    }
    return false;
  }
  return false;
}

} // namespace

std::vector<SlotSpec> SlotSpecsFor(const Feature& feature) {
  constexpr uint32_t kFace = SlotKind(SelectionItem::Kind::Face);
  constexpr uint32_t kEdge = SlotKind(SelectionItem::Kind::Edge);
  constexpr uint32_t kBody = SlotKind(SelectionItem::Kind::Body);
  constexpr uint32_t kRegion = SlotKind(SelectionItem::Kind::SketchRegion);

  if (auto* ext = dynamic_cast<const ExtrudeFeature*>(&feature)) {
    std::vector<SlotSpec> specs = {
        {PickSlot::ExtrudeRegions, "Profiles", kRegion, true,
         "Click sketch regions to extrude (a pattern picks together, "
         "Ctrl = one region; again removes; none = all)",
         /*required=*/false}};
    if (ext->endMode == ExtrudeEnd::UpToFace) {
      specs.push_back({PickSlot::ExtrudeEndFace, "Target face", kFace, false,
                       "Pick the face the extrude ends at"});
    }
    if (ext->mode == ExtrudeMode::Cut)
      specs.push_back({PickSlot::ExtrudeCutBodies, "Bodies", kBody, true,
                       "Click the bodies to cut (again removes; none = "
                       "every body)",
                       /*required=*/false});
    return specs;
  }
  if (dynamic_cast<const RevolveFeature*>(&feature) != nullptr) {
    return {{PickSlot::RevolveRegions, "Profiles", kRegion, true,
             "Click sketch regions to revolve (a pattern picks together, "
             "Ctrl = one region; again removes; none = all)",
             /*required=*/false}};
  }
  if (dynamic_cast<const BooleanFeature*>(&feature) != nullptr) {
    return {
        {PickSlot::BooleanTarget, "Target", kBody, false,
         "Pick the target body"},
        {PickSlot::BooleanTool, "Tool", kBody, false, "Pick the tool body"}};
  }
  if (dynamic_cast<const CradleFeature*>(&feature) != nullptr) {
    return {{PickSlot::CradleTarget, "Block", kBody, false,
             "Pick the block to cut the cradle from"},
            {PickSlot::CradleTool, "Scan", kBody, false,
             "Pick the scan to shape it to"}};
  }
  if (dynamic_cast<const ConvexHullFeature*>(&feature) != nullptr) {
    constexpr uint32_t kRow = SlotKind(SelectionItem::Kind::Feature);
    return {{PickSlot::ConvexHullSources, "Sources", kBody | kRow, true,
             "Click bodies or select sketches/frames (click again to remove)"}};
  }
  if (dynamic_cast<const PatternFeature*>(&feature) != nullptr) {
    return {{PickSlot::PatternSource, "Source", kBody, false,
             "Pick the body to pattern, or a cut's tree row to pattern "
             "the hole it makes"}};
  }
  if (dynamic_cast<const ShellFeature*>(&feature) != nullptr) {
    return {
        {PickSlot::ShellBody, "Body", kBody, false, "Pick the body to hollow"},
        {PickSlot::ShellOpenFaces, "Open faces", kFace, true,
         "Click faces to open (click again to remove)", /*required=*/false}};
  }
  if (dynamic_cast<const DraftFeature*>(&feature) != nullptr) {
    return {{PickSlot::DraftFaces, "Faces", kFace, true,
             "Click side faces to taper (click again to remove)"}};
  }
  if (dynamic_cast<const DeleteFaceFeature*>(&feature) != nullptr) {
    return {{PickSlot::DeleteFaceFaces, "Faces", kFace, true,
             "Click the faces to delete (click again to remove)"}};
  }
  if (dynamic_cast<const OffsetFaceFeature*>(&feature) != nullptr) {
    return {{PickSlot::OffsetFaceFaces, "Faces", kFace, true,
             "Click the faces to offset (click again to remove)"}};
  }
  if (dynamic_cast<const MoveFaceFeature*>(&feature) != nullptr) {
    return {{PickSlot::MoveFaceFaces, "Faces", kFace, true,
             "Click the faces of the hole or boss to move (click again to "
             "remove)"}};
  }
  if (dynamic_cast<const ReplaceFaceFeature*>(&feature) != nullptr) {
    constexpr uint32_t kRow = SlotKind(SelectionItem::Kind::Feature);
    return {{PickSlot::ReplaceFaceFace, "Face", kFace, false,
             "Pick the face to replace"},
            {PickSlot::ReplaceFaceTarget, "Onto", kFace | kRow, false,
             "Pick the face to put it onto, or a datum plane or sketch in "
             "the tree"}};
  }
  if (auto* fr = dynamic_cast<const FrameFeature*>(&feature)) {
    // docs/modeling/README.md#frames-in-the-editor. Every value but the
    // elements is set already (the part origin, Z up), so only those are
    // required; a new Frame arms its origin itself (CreateFrame).
    constexpr uint32_t kRow = SlotKind(SelectionItem::Kind::Feature);
    switch (fr->kind) {
    case FrameKind::Explicit:
      return {{PickSlot::FrameOrigin, "Origin from", kFace | kEdge | kRow,
               false,
               "Click where the origin goes: a face (its centre), an edge "
               "(near the end you want) or a Frame",
               /*required=*/false},
              {PickSlot::FrameAxis, "Z from", kFace | kEdge | kRow, false,
               "Click what Z follows: a face (its normal or axis), an edge "
               "or a Frame",
               /*required=*/false}};
    case FrameKind::FromElement:
      return {{PickSlot::FrameElements, "Elements", kFace | kEdge, true,
               "Click a face or a circular edge, or several circular ones "
               "for a bolt circle (again removes)"}};
    case FrameKind::Offset:
      return {{PickSlot::FrameParent, "Parent from", kRow, false,
               "Click the Frame this one hangs off (its triad or its row)",
               /*required=*/false}};
    case FrameKind::Through:
      return {{PickSlot::FrameOrigin, "Origin from", kFace | kEdge | kRow,
               false,
               "Click the origin: a Frame (it follows it), a face or an edge",
               /*required=*/false},
              {PickSlot::FrameToward, "Toward from", kFace | kEdge | kRow,
               false, "Click the point Z aims at: a Frame, a face or an edge",
               /*required=*/false}};
    }
    return {};
  }
  if (dynamic_cast<const RibFeature*>(&feature) != nullptr) {
    // Optional: bodyId 0 = nearest overlapping body.
    return {{PickSlot::RibBody, "Body", kBody, false,
             "Pick the body the rib attaches to", /*required=*/false}};
  }
  if (dynamic_cast<const ThreadFeature*>(&feature) != nullptr) {
    return {{PickSlot::ThreadFace, "Face", kFace, false,
             "Pick the cylindrical face to thread"}};
  }
  if (dynamic_cast<const CamProfileFeature*>(&feature) != nullptr) {
    return {{PickSlot::CamHub, "Hub", kFace, false,
             "Pick the shaft or hub the cam goes on: its cylindrical "
             "outside"}};
  }
  if (dynamic_cast<const SnapHookFeature*>(&feature) != nullptr) {
    return {{PickSlot::SnapHookFace, "Face", kFace, false,
             "Pick the flat face the hook grows from"}};
  }
  if (dynamic_cast<const WormFeature*>(&feature) != nullptr) {
    return {{PickSlot::GearBlank, "Blank", kFace, false,
             "Pick the worm blank's cylindrical outside: its tip"}};
  }
  if (dynamic_cast<const WormWheelFeature*>(&feature) != nullptr) {
    return {{PickSlot::GearBlank, "Blank", kFace, false,
             "Pick the wheel blank's cylindrical rim"}};
  }
  if (dynamic_cast<const EdgeFlangeFeature*>(&feature) != nullptr) {
    return {{PickSlot::EdgeFlangeEdges, "Edges", kEdge, true,
             "Click STRAIGHT edges of a flat panel (click again to remove). "
             "Which of a rim's two edges you pick decides which way the wall "
             "folds"}};
  }
  if (dynamic_cast<const CornerReliefFeature*>(&feature) != nullptr) {
    return {{PickSlot::CornerReliefBody, "Body", kBody, false,
             "Pick the sheet body whose corners to relieve"}};
  }
  if (dynamic_cast<const HemFeature*>(&feature) != nullptr) {
    return {{PickSlot::HemEdges, "Edges", kEdge, true,
             "Click STRAIGHT edges of a flat panel to hem (click again to "
             "remove). Which of a rim's two edges decides which way it folds"}};
  }
  if (dynamic_cast<const UnfoldFeature*>(&feature) != nullptr) {
    return {{PickSlot::UnfoldBody, "Body", kBody, false,
             "Pick the sheet body whose bends to lay flat"}};
  }
  if (dynamic_cast<const FlatPatternFeature*>(&feature) != nullptr) {
    return {{PickSlot::FlatPatternBody, "Body", kBody, false,
             "Pick the sheet body to lay flat"}};
  }
  if (auto* sp = dynamic_cast<const SplitFeature*>(&feature)) {
    std::vector<SlotSpec> specs = {
        {PickSlot::SplitBody, "Body", kBody, false, "Pick the body to split"}};
    if (sp->knife == SplitKnifeKind::Face) {
      specs.push_back({PickSlot::SplitKnifeFace, "Knife face", kFace, false,
                       "Pick a flat face to cut along (its plane, extended)"});
    }
    return specs;
  }
  if (dynamic_cast<const RefineFeature*>(&feature) != nullptr) {
    return {{PickSlot::RefineBody, "Body", kBody, false,
             "Pick the body to refine"}};
  }
  if (dynamic_cast<const FilletFeature*>(&feature) != nullptr) {
    return {{PickSlot::BlendEdges, "Edges", kEdge | kFace, true,
             "Click edges, or a face for all its edges, to add or remove "
             "them"}};
  }
  return {};
}

std::optional<PickSlot> DirectEditFaceSlot(const Feature& feature) {
  if (dynamic_cast<const DeleteFaceFeature*>(&feature) != nullptr)
    return PickSlot::DeleteFaceFaces;
  if (dynamic_cast<const OffsetFaceFeature*>(&feature) != nullptr)
    return PickSlot::OffsetFaceFaces;
  if (dynamic_cast<const MoveFaceFeature*>(&feature) != nullptr)
    return PickSlot::MoveFaceFaces;
  if (dynamic_cast<const ReplaceFaceFeature*>(&feature) != nullptr)
    return PickSlot::ReplaceFaceFace;
  return std::nullopt;
}

bool ArmSlot(AppState& state, const Feature& feature, PickSlot slot) {
  const std::vector<SlotSpec> specs = SlotSpecsFor(feature);
  const auto spec =
      std::find_if(specs.begin(), specs.end(),
                   [&](const SlotSpec& s) { return s.slot == slot; });
  if (spec == specs.end())
    return false;
  state.slotPick = {feature.GetId(), static_cast<int>(slot), spec->kinds,
                    spec->multi, spec->prompt};
  return true;
}

uint64_t ArmedBlendFeatureId(const AppState& state) {
  return state.slotPick.Active() &&
                 state.slotPick.slot == static_cast<int>(PickSlot::BlendEdges)
             ? state.slotPick.featureId
             : 0;
}

bool SlotFilled(const Feature& feature, PickSlot slot) {
  switch (slot) {
  case PickSlot::ExtrudeEndFace: {
    auto* ext = dynamic_cast<const ExtrudeFeature*>(&feature);
    return ext != nullptr && ext->endTarget.IsSet();
  }
  case PickSlot::BooleanTarget:
  case PickSlot::BooleanTool: {
    auto* boo = dynamic_cast<const BooleanFeature*>(&feature);
    return boo != nullptr &&
           (slot == PickSlot::BooleanTarget ? boo->targetId : boo->toolId) != 0;
  }
  case PickSlot::CradleTarget:
  case PickSlot::CradleTool: {
    auto* cr = dynamic_cast<const CradleFeature*>(&feature);
    return cr != nullptr &&
           (slot == PickSlot::CradleTarget ? cr->targetId : cr->toolId) != 0;
  }
  case PickSlot::ConvexHullSources: {
    auto* ch = dynamic_cast<const ConvexHullFeature*>(&feature);
    return ch != nullptr && !ch->sources.empty();
  }
  case PickSlot::PatternSource: {
    auto* pat = dynamic_cast<const PatternFeature*>(&feature);
    return pat != nullptr && pat->sourceId != 0;
  }
  case PickSlot::ShellBody: {
    auto* sh = dynamic_cast<const ShellFeature*>(&feature);
    return sh != nullptr && sh->bodyId != 0;
  }
  case PickSlot::ShellOpenFaces: {
    auto* sh = dynamic_cast<const ShellFeature*>(&feature);
    return sh != nullptr && !sh->openFaces.empty();
  }
  case PickSlot::DraftFaces: {
    auto* dr = dynamic_cast<const DraftFeature*>(&feature);
    return dr != nullptr && !dr->faces.empty();
  }
  case PickSlot::ExtrudeRegions: {
    auto* ext = dynamic_cast<const ExtrudeFeature*>(&feature);
    return ext != nullptr && !ext->regions.empty();
  }
  case PickSlot::ExtrudeCutBodies: {
    auto* ext = dynamic_cast<const ExtrudeFeature*>(&feature);
    return ext != nullptr && !ext->cutBodies.empty();
  }
  case PickSlot::RevolveRegions: {
    auto* rev = dynamic_cast<const RevolveFeature*>(&feature);
    return rev != nullptr && !rev->regions.empty();
  }
  case PickSlot::RibBody: {
    auto* rb = dynamic_cast<const RibFeature*>(&feature);
    return rb != nullptr && rb->bodyId != 0;
  }
  case PickSlot::ThreadFace: {
    auto* th = dynamic_cast<const ThreadFeature*>(&feature);
    return th != nullptr && !th->face.name.empty();
  }
  case PickSlot::DeleteFaceFaces: {
    auto* del = dynamic_cast<const DeleteFaceFeature*>(&feature);
    return del != nullptr && !del->faces.empty();
  }
  case PickSlot::OffsetFaceFaces: {
    auto* off = dynamic_cast<const OffsetFaceFeature*>(&feature);
    return off != nullptr && !off->faces.empty();
  }
  case PickSlot::MoveFaceFaces: {
    auto* mv = dynamic_cast<const MoveFaceFeature*>(&feature);
    return mv != nullptr && !mv->faces.empty();
  }
  case PickSlot::ReplaceFaceFace: {
    auto* rp = dynamic_cast<const ReplaceFaceFeature*>(&feature);
    return rp != nullptr && !rp->face.name.empty();
  }
  case PickSlot::ReplaceFaceTarget: {
    auto* rp = dynamic_cast<const ReplaceFaceFeature*>(&feature);
    if (rp == nullptr)
      return false;
    switch (rp->targetKind) {
    case ReplaceTargetKind::Face:
      return !rp->targetFace.name.empty();
    case ReplaceTargetKind::Sketch:
      return rp->targetId != 0;
    case ReplaceTargetKind::Plane:
      return true; // a base plane (0) or a datum
    }
    return false;
  }
  case PickSlot::CamHub: {
    auto* cp = dynamic_cast<const CamProfileFeature*>(&feature);
    return cp != nullptr && (!cp->face.name.empty() || cp->frameId != 0);
  }
  case PickSlot::SnapHookFace: {
    auto* sh = dynamic_cast<const SnapHookFeature*>(&feature);
    return sh != nullptr && !sh->face.name.empty();
  }
  case PickSlot::GearBlank: {
    if (auto* wo = dynamic_cast<const WormFeature*>(&feature))
      return !wo->face.name.empty();
    auto* ww = dynamic_cast<const WormWheelFeature*>(&feature);
    return ww != nullptr && !ww->face.name.empty();
  }
  case PickSlot::EdgeFlangeEdges: {
    auto* ef = dynamic_cast<const EdgeFlangeFeature*>(&feature);
    return ef != nullptr && !ef->edges.empty();
  }
  case PickSlot::CornerReliefBody: {
    auto* cr = dynamic_cast<const CornerReliefFeature*>(&feature);
    return cr != nullptr && cr->bodyId != 0;
  }
  case PickSlot::HemEdges: {
    auto* hm = dynamic_cast<const HemFeature*>(&feature);
    return hm != nullptr && !hm->edges.empty();
  }
  case PickSlot::UnfoldBody: {
    auto* uf = dynamic_cast<const UnfoldFeature*>(&feature);
    return uf != nullptr && uf->bodyId != 0;
  }
  case PickSlot::FlatPatternBody: {
    auto* fp = dynamic_cast<const FlatPatternFeature*>(&feature);
    return fp != nullptr && fp->bodyId != 0;
  }
  case PickSlot::BlendEdges: {
    auto* fil = dynamic_cast<const FilletFeature*>(&feature);
    return fil != nullptr && !fil->edges.empty();
  }
  case PickSlot::SplitBody: {
    auto* sp = dynamic_cast<const SplitFeature*>(&feature);
    return sp != nullptr && sp->bodyId != 0;
  }
  case PickSlot::SplitKnifeFace: {
    auto* sp = dynamic_cast<const SplitFeature*>(&feature);
    return sp != nullptr && !sp->face.name.empty();
  }
  case PickSlot::RefineBody: {
    auto* rf = dynamic_cast<const RefineFeature*>(&feature);
    return rf != nullptr && rf->bodyId != 0;
  }
  case PickSlot::FrameOrigin:
  case PickSlot::FrameAxis:
  case PickSlot::FrameParent:
  case PickSlot::FrameToward:
    return dynamic_cast<const FrameFeature*>(&feature) != nullptr;
  case PickSlot::FrameElements: {
    auto* fr = dynamic_cast<const FrameFeature*>(&feature);
    return fr != nullptr && !fr->elements.empty();
  }
  }
  return false;
}

bool IsFramePickSlot(int slot) {
  return slot >= static_cast<int>(PickSlot::FrameOrigin) &&
         slot <= static_cast<int>(PickSlot::FrameToward);
}

void ArmNextUnfilledSlot(AppState& state, const Feature& feature) {
  for (const SlotSpec& spec : SlotSpecsFor(feature)) {
    if (spec.required && !SlotFilled(feature, spec.slot)) {
      ArmSlot(state, feature, spec.slot);
      return;
    }
  }
  // Everything required is satisfied; disarm (unless a slot of ANOTHER
  // feature is armed — don't steal, though in practice sessions are sole).
  if (state.slotPick.featureId == feature.GetId())
    state.slotPick = {};
}

namespace {
// The bodies selected when an extrude started, for its Cut: it starts as a
// new body or an add, which take none, and the selection is the feature's
// own by the time the mode is switched (docs/ui/tool-sessions.md).
struct ExtrudeBodySeed {
  uint64_t featureId = 0;
  std::vector<SelectionItem> bodies;
};
ExtrudeBodySeed& BodySeed() {
  static ExtrudeBodySeed seed;
  return seed;
}
} // namespace

void SeedSlotsFromSelection(AppState& state, Feature& feature) {
  if (dynamic_cast<const ExtrudeFeature*>(&feature) != nullptr) {
    BodySeed() = {feature.GetId(), {}};
    for (const SelectionItem& item : state.selection.items)
      if (item.kind == SelectionItem::Kind::Body)
        BodySeed().bodies.push_back(item);
  }
  if (state.selection.Empty())
    return;
  std::vector<bool> consumed(state.selection.items.size(), false);
  bool changed = false;
  for (const SlotSpec& spec : SlotSpecsFor(feature)) {
    bool single = !spec.multi;
    for (size_t i = 0; i < state.selection.items.size(); i++) {
      if (consumed[i])
        continue;
      const SelectionItem& item = state.selection.items[i];
      if ((spec.kinds & SlotKind(item.kind)) == 0)
        continue;
      // Resolve the item's render handles when they exist — the blend edge
      // remap prefers anchoring on the displayed polyline.
      uint32_t mesh = 0, index = 0;
      if (item.kind == SelectionItem::Kind::Edge)
        ResolveEdgeItem(state, item, mesh, index);
      // liveRegen=false: ONE regen after the whole batch (below). A regen
      // between blend-edge toggles would execute the blend mid-seed, and
      // the remaining pre-picked names stop resolving on the now-blended
      // body — only the first pre-selected edge survived.
      if (ApplySlotItem(state, feature, spec.slot, item, mesh, index,
                        /*liveRegen=*/false)) {
        changed = true;
        consumed[i] = true;
      } else if ((item.kind == SelectionItem::Kind::Edge ||
                  item.kind == SelectionItem::Kind::Face) &&
                 spec.slot == PickSlot::BlendEdges) {
        consumed[i] = true; // blend edges commit internally
        changed = true;
      }
      if (single)
        break; // one item per single slot; the rest seed later slots
    }
  }
  if (changed && state.document)
    state.document->Regenerate();
}

namespace {
// Each non-feature tool session, in one place. Adding one is a row here and
// nothing else; test_conventions asserts every k*Slot sentinel appears.
const ToolSession kToolSessions[] = {
    {kMateSessionSlot,
     [](const AppState& s) {
       return s.assembly != nullptr && s.mateTool.active;
     },
     [](AppState& s, const SelectionItem& i) { MateConnectorPicked(s, i); }},
    {kSectionToolSlot,
     [](const AppState& s) {
       return s.document != nullptr && s.sectionToolOpen;
     },
     [](AppState& s, const SelectionItem& i) { SectionFacePicked(s, i); }},
    // A CAM pick lives as long as the JOB does, not the part document: since
    // v73 a setup belongs to a job tab, where `document` is null by
    // definition. Asking the old question disarmed the pick in the same frame
    // it was armed — silently, which is the exact failure this table's own
    // comment was written about.
    {kCamToolSlot, [](const AppState& s) { return s.job != nullptr; },
     [](AppState& s, const SelectionItem& i) { CamFacePicked(s, i); }},
    {kFastenerToolSlot,
     [](const AppState& s) {
       return s.assembly != nullptr && s.fastenerTool.open;
     },
     [](AppState& s, const SelectionItem& i) { FastenerRimPicked(s, i); }},
    {kBearingToolSlot,
     [](const AppState& s) {
       return s.assembly != nullptr && s.bearingTool.open;
     },
     [](AppState& s, const SelectionItem& i) { BearingSeatPicked(s, i); }},
    {kJointToolSlot,
     [](const AppState& s) {
       return s.assembly != nullptr && s.jointTool.open;
     },
     [](AppState& s, const SelectionItem& i) { JointFacePicked(s, i); }},
    {kOpeningToolSlot,
     [](const AppState& s) {
       return s.assembly != nullptr && OpeningToolOpen(s);
     },
     [](AppState& s, const SelectionItem& i) { OpeningToolPicked(s, i); }},
    {kAssemblyCutToolSlot,
     [](const AppState& s) {
       return s.assembly != nullptr && AssemblyCutToolOpen(s);
     },
     [](AppState& s, const SelectionItem& i) { AssemblyCutToolPicked(s, i); }},
    {kAttachToolSlot, [](const AppState& s) { return AttachToolOpen(s); },
     [](AppState& s, const SelectionItem& i) { AttachToolPicked(s, i); }},
    {kPatternMateToolSlot,
     [](const AppState& s) {
       return s.assembly != nullptr && PatternMateToolOpen(s);
     },
     [](AppState& s, const SelectionItem& i) { PatternMatePartPicked(s, i); }},
    {kAlignToolSlot,
     [](const AppState& s) {
       return s.document != nullptr && s.alignTool.open &&
              s.alignTool.document == s.document.get();
     },
     [](AppState& s, const SelectionItem& i) { AlignPointPicked(s, i); }},
    {kFitToolSlot,
     [](const AppState& s) {
       return s.document != nullptr && s.fitTool.open &&
              s.fitTool.document == s.document.get();
     },
     [](AppState& s, const SelectionItem& i) { FitPointPicked(s, i); }},
};
} // namespace

std::span<const ToolSession> ToolSessions() { return kToolSessions; }

const ToolSession* ToolSessionFor(uint64_t sentinel) {
  for (const ToolSession& t : kToolSessions)
    if (t.sentinel == sentinel)
      return &t;
  return nullptr;
}

void SlotPickClicked(AppState& state, const SelectionItem& item,
                     uint32_t meshId, uint32_t index) {
  if (!state.slotPick.Active())
    return;
  // One table, both questions (see ToolSession in the header). A session that
  // is not in it falls through to "is this a feature in the active document",
  // which on an assembly tab is never true.
  if (const ToolSession* session = ToolSessionFor(state.slotPick.featureId)) {
    session->consume(state, item);
    return;
  }
  if (!state.document)
    return;
  size_t featureIndex = 0;
  Feature* f =
      state.document->FindFeatureById(state.slotPick.featureId, &featureIndex);
  if (f == nullptr) {
    state.slotPick = {}; // the slot ends with its feature
    return;
  }
  const bool commit = f->GetId() != state.pendingFeatureId;
  nlohmann::json before = DocumentIO::FeatureToJson(*f);
  const bool applied =
      ApplySlotItem(state, *f, static_cast<PickSlot>(state.slotPick.slot), item,
                    meshId, index);
  if (applied)
    CommitDiscrete(state, *f, before, featureIndex, commit);
  // Auto-advance (U7b): a filled single slot hands off to the next unfilled
  // required one (boolean: target pick arms tool — pick, pick, done); multi
  // slots stay armed until the user moves on. A pick the slot refused with
  // a reason keeps it armed, the reason shown under it.
  if (!state.slotPick.multi && (applied || state.slotPick.miss.empty()))
    ArmNextUnfilledSlot(state, *f);
}

// The Derived editor (docs/modeling/derived.md): which part (or, in an
// in-context edit, which neighbour) the copy is taken from, as one button
// per candidate — a combo gathers with an empty label and cannot be gated —
// plus the reference flag. Choosing a source TAKES the snapshot, so the
// preview shows the copy at once and Accept has something to commit.
// A hole-pattern copy's source (docs/modeling/holes-and-threads.md
// #a-copy-from-another-part): what it copies, whether it is behind, Follow
// source and Update from source, as a Derived's editor has them.
// True when "Update from source" replaced the feature: `hp` is freed, and
// the caller must not draw another row from it.
[[nodiscard]] static bool DrawPatternCopySource(AppState& state,
                                                HolePatternFeature& hp,
                                                size_t index, bool commit) {
  const Document* srcDoc = nullptr;
  for (const PartSlot& slot : state.parts)
    if (slot.id == hp.sourcePart)
      srcDoc = slot.doc ? slot.doc.get() : state.document.get();
  const Feature* srcPat =
      srcDoc != nullptr ? srcDoc->FindFeatureById(hp.sourcePattern) : nullptr;
  if (hp.sourcePart == 0)
    ImGui::TextDisabled("Copy of %s (unlinked)", hp.sourceName.c_str());
  else
    ImGui::Text("Copy of %s / %s", hp.sourceName.c_str(),
                srcPat != nullptr ? srcPat->GetName().c_str() : "(missing)");
  if (hp.sourcePart == 0)
    return false;
  std::string staleWhy;
  const std::optional<bool> stale =
      DerivedStale(state, hp, state.document.get(), &staleWhy);
  if (!stale.has_value()) {
    ImGui::TextDisabled("(source not loaded; freshness unknown)");
  } else if (*stale) {
    ImGui::PushTextWrapPos(0.0f);
    ImGui::TextColored(
        ImVec4(0.95f, 0.75f, 0.25f, 1.0f), "%s",
        (ICON_FA_TRIANGLE_EXCLAMATION " Stale: " +
         (staleWhy.empty() ? std::string("the source has changed") : staleWhy))
            .c_str());
    ImGui::PopTextWrapPos();
  }
  HandleEdit(state, hp,
             ImGui::Checkbox("Follow source###pattern_follow", &hp.follow),
             index, commit);
  if (ImGui::IsItemHovered())
    ImGui::SetTooltip("Kept up with the source on its own: retaken when a "
                      "tab is shown, before a save or an export. Off, it "
                      "stays as taken until Update from source.");
  if (commit && ImGui::Button("Update from source###pattern_update")) {
    if (const std::string why = UpdateDerived(state, hp.GetId()); !why.empty())
      state.sketchEdit.actionMsg = why;
    return true;
  }
  return false;
}

void DrawDerivedParams(AppState& state, DerivedFeature& d, size_t index,
                       bool commit) {
  if (d.sourcePart == 0) {
    ImGui::TextDisabled("Source: none yet");
  } else {
    ImGui::Text("Source: %s (id %llu)", d.sourceName.c_str(),
                static_cast<unsigned long long>(d.sourcePart));
    std::string staleWhy;
    const std::optional<bool> stale =
        DerivedStale(state, d, state.document.get(), &staleWhy);
    if (!stale.has_value()) {
      ImGui::TextDisabled("(source not loaded; freshness unknown)");
    } else if (*stale) {
      ImGui::PushTextWrapPos(0.0f);
      ImGui::TextColored(
          ImVec4(0.95f, 0.75f, 0.25f, 1.0f), "%s",
          (ICON_FA_TRIANGLE_EXCLAMATION " Stale: " +
           (staleWhy.empty() ? std::string("the source has changed")
                             : staleWhy))
              .c_str());
      ImGui::PopTextWrapPos();
    }
  }
  const std::vector<DerivedSource> candidates = DerivedSourceCandidates(state);
  if (candidates.empty()) {
    ImGui::PushTextWrapPos(0.0f);
    ImGui::TextColored(ImVec4(0.85f, 0.75f, 0.40f, 1.0f),
                       ICON_FA_TRIANGLE_EXCLAMATION
                       " No other part to derive from — add one (File > New "
                       "Part) or open the assembly and edit this part in "
                       "context");
    ImGui::PopTextWrapPos();
  } else {
    ImGui::TextDisabled("Derive from:");
    for (const DerivedSource& c : candidates) {
      const std::string label =
          (c.occurrenceId ? ICON_FA_OBJECT_GROUP " " : ICON_FA_CUBE " ") +
          c.name + "###derive_src_" + std::to_string(c.slotId) + "_" +
          std::to_string(c.occurrenceId);
      const bool current =
          c.slotId == d.sourcePart &&
          (c.occurrenceId == 0 || d.position != glm::dvec3(0.0));
      if (ImGui::Selectable(label.c_str(), current)) {
        nlohmann::json before = DocumentIO::FeatureToJson(d);
        const std::string why = PointDerivedAt(state, d, c);
        if (why.empty()) {
          if (d.GetName() == "Derived")
            d.SetName(c.name + " (derived)");
          CommitDiscrete(state, d, before, index, commit);
        } else {
          state.sketchEdit.actionMsg = why;
        }
      }
    }
  }
  // The source's sketches (docs/modeling/derived.md#sketches): ticking one
  // copies it, and then the bodies only when they are named too.
  // Before a source is chosen, every candidate's sketches are offered: a
  // part that is only a sketch has no body to be chosen by.
  std::vector<uint64_t> offering;
  if (d.sourcePart != 0)
    offering.push_back(d.sourcePart);
  else
    for (const DerivedSource& c : candidates)
      if (c.occurrenceId == 0)
        offering.push_back(c.slotId);
  for (uint64_t from : offering) {
    const std::vector<SourceSketch> sketches = SourceSketches(state, from);
    if (!sketches.empty()) {
      ImGui::TextDisabled(
          "%s", (d.sourcePart != 0
                     ? std::string("Sketches to copy (then bodies only by "
                                   "name):")
                     : "Sketches of " +
                           std::string(std::find_if(
                                           candidates.begin(), candidates.end(),
                                           [&](const DerivedSource& c) {
                                             return c.slotId == from;
                                           })
                                           ->name) +
                           ":")
                    .c_str());
      for (const SourceSketch& sk : sketches) {
        bool on = std::find(d.sketches.begin(), d.sketches.end(), sk.id) !=
                  d.sketches.end();
        const std::string label =
            sk.name + "###derive_sketch_" + std::to_string(sk.id);
        if (!ImGui::Checkbox(label.c_str(), &on))
          continue;
        nlohmann::json before = DocumentIO::FeatureToJson(d);
        DerivedFeature trial = d;
        if (on)
          trial.sketches.push_back(sk.id);
        else
          std::erase(trial.sketches, sk.id);
        DerivedSource same;
        same.slotId = from;
        if (const std::string why = PointDerivedAt(state, trial, same);
            !why.empty()) {
          state.sketchEdit.actionMsg = why;
          continue;
        }
        if (d.GetName() == "Derived" && !trial.sketchSnapshot.empty())
          trial.SetName(trial.sketchSnapshot.front().name + " from " +
                        trial.sourceName);
        d = std::move(trial);
        CommitDiscrete(state, d, before, index, commit);
        return; // the feature object may have been replaced
      }
    }
  }
  HandleEdit(state, d,
             ImGui::Checkbox("Reference (a ghost to draw on, not this "
                             "part's matter)",
                             &d.reference),
             index, commit);
  HandleEdit(state, d,
             ImGui::Checkbox("Follow source###derived_follow", &d.follow),
             index, commit);
  if (ImGui::IsItemHovered())
    ImGui::SetTooltip("Kept up with the source on its own: retaken when a "
                      "tab is shown, before a save or an export. Off, it "
                      "stays as taken until Update from source.");
  // A sketch of this part on a copied one, with all of it projected.
  if (commit)
    for (const DerivedSketch& copied : d.sketchSnapshot) {
      const std::string label = "Sketch on " + copied.name +
                                "###derived_sketch_on_" +
                                std::to_string(copied.sourceSketch);
      if (ImGui::Button(label.c_str())) {
        if (const std::string why =
                SketchOnDerived(state, d.GetId(), copied.sourceSketch);
            !why.empty())
          state.sketchEdit.actionMsg = why;
        return; // the session moved on to the new sketch
      }
    }
  if (d.sourcePart != 0 && ImGui::Button("Update from source")) {
    if (const std::string why = UpdateDerived(state, d.GetId()); !why.empty())
      state.sketchEdit.actionMsg = why;
  }
}

// A swept volume's editor (docs/assemblies/README.md#swept-volumes): the
// assembly, its studies, the occurrences swept and the frame, each change
// taken again from the assembly; then the clearance and whether it is a
// reference body.
void DrawSweptVolumeParams(AppState& state, SweptVolumeFeature& sv,
                           size_t index, bool commit) {
  std::vector<const PartSlot*> assemblies;
  for (const PartSlot& slot : state.parts)
    if (slot.kind == DocKind::Assembly)
      assemblies.push_back(&slot);
  if (assemblies.empty()) {
    ImGui::PushTextWrapPos(0.0f);
    ImGui::TextColored(ImVec4(0.85f, 0.75f, 0.40f, 1.0f),
                       ICON_FA_TRIANGLE_EXCLAMATION
                       " No assembly to sweep: add one with a motion study "
                       "(File > New Assembly)");
    ImGui::PopTextWrapPos();
    return;
  }
  // Each change: the feature as it was, the edit, a take, the commit.
  const auto change = [&](const auto& edit) {
    const nlohmann::json before = DocumentIO::FeatureToJson(sv);
    edit();
    RetakeSweep(state, sv);
    CommitDiscrete(state, sv, before, index, commit);
  };
  std::vector<std::string> names;
  int sel = -1;
  for (size_t i = 0; i < assemblies.size(); i++) {
    names.push_back(assemblies[i]->name);
    if (assemblies[i]->id == sv.assembly)
      sel = static_cast<int>(i);
  }
  std::vector<const char*> items;
  for (const std::string& n : names)
    items.push_back(n.c_str());
  if (LabeledCombo("Assembly", &sel, items.data(),
                   static_cast<int>(items.size())) &&
      sel >= 0) {
    const uint64_t id = assemblies[sel]->id;
    change([&] { SweepDefaults(state, sv, id); });
    return;
  }
  const AssemblyDocument* a = AssemblyDocById(state, sv.assembly);
  if (a == nullptr)
    return;
  ImGui::TextDisabled("Over the runs of:");
  if (a->GetMotionStudies().empty())
    ImGui::TextDisabled("  (the assembly has no motion study)");
  for (const MotionStudy& study : a->GetMotionStudies()) {
    bool on = std::find(sv.studies.begin(), sv.studies.end(), study.id) !=
              sv.studies.end();
    const std::string label =
        study.name + "###sweep_study_" + std::to_string(study.id);
    if (ImGui::Checkbox(label.c_str(), &on)) {
      change([&] {
        if (on)
          sv.studies.push_back(study.id);
        else
          std::erase(sv.studies, study.id);
      });
      return;
    }
  }
  ImGui::TextDisabled("Sweep:");
  for (const Occurrence& o : a->GetOccurrences()) {
    const std::vector<uint64_t> chain{o.id};
    bool on = std::find(sv.of.begin(), sv.of.end(), chain) != sv.of.end();
    const std::string label = o.name + "###sweep_of_" + std::to_string(o.id);
    if (ImGui::Checkbox(label.c_str(), &on)) {
      change([&] {
        if (on)
          sv.of.push_back(chain);
        else
          std::erase(sv.of, chain);
      });
      return;
    }
  }
  // The frame: the assembly's, or an occurrence's -- the one that places
  // this part lands the envelope in the part's own coordinates.
  std::vector<std::string> frames{"Assembly"};
  std::vector<uint64_t> frameIds{0};
  int frame = 0;
  for (const Occurrence& o : a->GetOccurrences()) {
    frames.push_back(o.name);
    frameIds.push_back(o.id);
    if (sv.frame == std::vector<uint64_t>{o.id})
      frame = static_cast<int>(frameIds.size()) - 1;
  }
  std::vector<const char*> frameItems;
  for (const std::string& n : frames)
    frameItems.push_back(n.c_str());
  if (LabeledCombo("Frame", &frame, frameItems.data(),
                   static_cast<int>(frameItems.size())) &&
      frame >= 0) {
    change([&] {
      sv.frame.clear();
      if (frameIds[frame] != 0)
        sv.frame.push_back(frameIds[frame]);
    });
    return;
  }
  {
    bool own = sv.hasClearance;
    if (ImGui::Checkbox("Clearance###sweep_own_clearance", &own)) {
      const nlohmann::json before = DocumentIO::FeatureToJson(sv);
      sv.hasClearance = own;
      CommitDiscrete(state, sv, before, index, commit);
    }
  }
  if (sv.hasClearance)
    ExprDim(state, sv, index, commit, "Clearance (mm)", sv.clearanceMm, 0.0);
  else
    ImGui::TextDisabled("No clearance: the swept surface itself");
  HandleEdit(state, sv,
             ImGui::Checkbox("Reference (drawn and measured, not this part's "
                             "matter)###sweep_reference",
                             &sv.reference),
             index, commit);
  const nlohmann::json report = sv.ReportJson();
  if (report.is_object())
    ImGui::TextDisabled("%zu poses, %.3g mm cells: within %.3g mm of the "
                        "swept surface",
                        report.value("poses", size_t{0}),
                        report.value("resolution_mm", 0.0),
                        report.value("deviation_mm", 0.0));
}

// A template instance's editor (docs/modeling/templates.md#in-the-gui):
// which template (while it is a preview), whether the library has moved on,
// what it stands on, and one row per parameter -- a number (a literal or an
// expression over the part's variables), a string (its choices when the
// template lists them).
void DrawTemplateParams(AppState& state, TemplateFeature& tf, size_t index,
                        bool commit) {
  Document& doc = *state.document;
  if (!commit && !state.projectTemplates.empty()) {
    std::vector<const char*> names;
    int sel = 0;
    for (size_t i = 0; i < state.projectTemplates.size(); i++) {
      names.push_back(state.projectTemplates[i].name.c_str());
      if (state.projectTemplates[i].name == tf.templateName)
        sel = static_cast<int>(i);
    }
    if (LabeledCombo("Template", &sel, names.data(),
                     static_cast<int>(names.size()))) {
      const tmpl::Template& t = state.projectTemplates[sel];
      nlohmann::json params = nlohmann::json::object();
      for (const tmpl::Param& p : t.params)
        if (p.name != "on")
          params[p.name] = p.example;
      const nlohmann::json on = state.templateTool.on;
      try {
        tf.values = tmpl::ValuesFromRequest(t, params, &on);
        tf.templateName = t.name;
        tf.definition = t;
        tf.SetName(t.name);
        tf.ids.clear();
        tf.AssignIds([&doc] { return doc.AllocateId(); });
        state.templateTool.last = t.name;
      } catch (const std::exception& e) {
        state.sketchEdit.actionMsg = e.what();
      }
      doc.Regenerate();
      return; // the rows below are the old template's
    }
  } else {
    ImGui::Text("Template: %s", tf.templateName.c_str());
  }
  ImGui::TextDisabled("Revision %llu, %zu features",
                      static_cast<unsigned long long>(tf.definition.revision),
                      tf.definition.features.size());
  const std::optional<bool> changed = TemplateChanged(state, tf);
  if (!changed.has_value()) {
    ImGui::TextDisabled("(not in this project's library)");
  } else if (*changed) {
    ImGui::TextColored(ImVec4(0.95f, 0.75f, 0.25f, 1.0f),
                       ICON_FA_TRIANGLE_EXCLAMATION
                       " Template changed: the library's is not the one "
                       "this expands");
    if (commit && ImGui::Button("Update from template###tpl_update")) {
      if (const std::string why = UpdateTemplateInstance(state, tf.GetId(), {});
          !why.empty())
        state.sketchEdit.actionMsg = why;
      return; // the feature was replaced
    }
  }
  if (!tf.definition.comment.empty()) {
    ImGui::PushTextWrapPos(0.0f);
    ImGui::TextDisabled("%s", tf.definition.comment.c_str());
    ImGui::PopTextWrapPos();
  }
  for (const tmpl::Param& p : tf.definition.params) {
    auto it = tf.values.find(p.name);
    if (it == tf.values.end())
      continue;
    tmpl::Value& v = it->second;
    ImGui::PushID(p.name.c_str());
    switch (p.kind) {
    case tmpl::ParamKind::Length:
    case tmpl::ParamKind::Angle:
    case tmpl::ParamKind::Count:
      ExprDim(state, tf, index, commit, p.name.c_str(), v.expr, v.number, -1e9);
      break;
    case tmpl::ParamKind::String: {
      if (!p.choices.empty()) {
        std::vector<const char*> items;
        int sel = 0;
        for (size_t i = 0; i < p.choices.size(); i++) {
          items.push_back(p.choices[i].c_str());
          if (p.choices[i] == v.text)
            sel = static_cast<int>(i);
        }
        const nlohmann::json before = DocumentIO::FeatureToJson(tf);
        if (LabeledCombo(p.name.c_str(), &sel, items.data(),
                         static_cast<int>(items.size()))) {
          v.text = p.choices[sel];
          CommitDiscrete(state, tf, before, index, commit);
        }
      } else {
        static char buf[128];
        static std::string active;
        const std::string key = std::to_string(tf.GetId()) + "/" + p.name;
        if (active != key || !ImGui::IsAnyItemActive())
          std::snprintf(buf, sizeof(buf), "%s", v.text.c_str());
        LeftLabel(p.name.c_str());
        ImGui::InputText("###tpl_text", buf, sizeof(buf));
        if (ImGui::IsItemActivated()) {
          active = key;
          state.editBaseline = DocumentIO::FeatureToJson(tf);
        }
        if (ImGui::IsItemDeactivatedAfterEdit() && buf[0] != 0 &&
            v.text != buf) {
          const nlohmann::json before = state.editBaseline;
          v.text = buf;
          CommitDiscrete(state, tf, before, index, commit);
        }
      }
      break;
    }
    case tmpl::ParamKind::Reference: {
      std::string label = v.ref.is_string() ? v.ref.get<std::string>() : "";
      if (v.ref.is_object()) {
        const Feature* f =
            doc.FindFeatureById(v.ref.value("feature_id", uint64_t{0}));
        label = (v.ref.contains("element")
                     ? "face " + v.ref.value("element", std::string{}) + " of "
                     : std::string{}) +
                (f ? f->GetName() : std::string("(missing)"));
      }
      LeftLabel(p.name.c_str());
      ImGui::TextUnformatted(label.c_str());
      break;
    }
    }
    if (!p.comment.empty() && ImGui::IsItemHovered())
      ImGui::SetTooltip("%s", p.comment.c_str());
    ImGui::PopID();
  }
  if (commit && ImGui::Button("Unlink (plain features)###tpl_unlink")) {
    if (const std::string why = UnlinkTemplate(state, tf.GetId()); !why.empty())
      state.sketchEdit.actionMsg = why;
  }
}

// The worm's and the wheel's rows (docs/modeling/worm-gears.md): the pair's
// numbers, with what the blank derived and what the pair does — its lead
// angle and whether it self-locks — read back from the last regeneration.
static void DrawWormRows(AppState& state, Feature& feature, size_t index,
                         bool commit) {
  auto* wo = dynamic_cast<WormFeature*>(&feature);
  auto* ww = dynamic_cast<WormWheelFeature*>(&feature);
  double& module = wo ? wo->module.value : ww->module.value;
  std::string& moduleExpr = wo ? wo->module.expr : ww->module.expr;
  ExprInt& starts = wo ? wo->starts : ww->starts;
  ExprValue& pressure = wo ? wo->pressureDeg : ww->pressureDeg;
  bool& right = wo ? wo->rightHanded : ww->rightHanded;
  const nlohmann::json rep = wo ? wo->ReportJson() : ww->ReportJson();

  ExprDim(state, feature, index, commit, "Module", moduleExpr, module);
  if (module <= 0.0 && rep.is_object())
    ImGui::TextDisabled("from the blank: %.3f", rep.at("module").get<double>());
  // Each may be an expression of the variables; a count out of its range is
  // the feature's error at regeneration, which names the range.
  const auto length = [&](const char* label, ExprValue& v, const char* zero) {
    ExprDim(state, feature, index, commit, label, v, 0.0);
    if (v <= 0.0 && !v.Bound())
      ImGui::TextDisabled("%s", zero);
  };
  if (ww)
    ExprCount(state, feature, index, commit, "Teeth", ww->teeth);
  ExprCount(state, feature, index, commit, "Starts", starts);
  ExprDim(state, feature, index, commit, "Pressure angle", pressure);
  {
    nlohmann::json before = DocumentIO::FeatureToJson(feature);
    const char* hands[] = {"Right", "Left"};
    int hand = right ? 0 : 1;
    if (LabeledCombo("Hand", &hand, hands, 2)) {
      right = hand == 0;
      CommitDiscrete(state, feature, before, index, commit);
    }
  }
  if (wo) {
    length("Backlash", wo->backlash, "none");
    length("Length", wo->length, "full face");
  } else {
    length("Worm dia", ww->wormDiameter, "10 modules");
  }
  if (rep.is_object()) {
    if (ww)
      ImGui::TextDisabled("Centre distance %.3f, ratio %.0f:1, throat arc "
                          "%.0f deg",
                          rep.at("centre_distance").get<double>(),
                          rep.at("ratio").get<double>(),
                          rep.at("throat_arc_deg").get<double>());
    else
      ImGui::TextDisabled("Pitch dia %.3f, lead %.3f",
                          rep.at("pitch_diameter").get<double>(),
                          rep.at("lead").get<double>());
    const nlohmann::json& lk = rep.at("locking");
    ImGui::TextDisabled("Lead angle %.2f deg: %s dry, %s greased",
                        rep.at("lead_angle_deg").get<double>(),
                        lk.at(0).at("self_locking").get<bool>() ? "self-locking"
                                                                : "back-drives",
                        lk.at(1).at("self_locking").get<bool>()
                            ? "self-locking"
                            : "back-drives");
  }
  const ElementRef& face = wo ? wo->face : ww->face;
  PickSlotRow(state, feature, PickSlot::GearBlank,
              face.name.empty() ? "" : face.name);
}

// A cam profile's rows (docs/modeling/cam-profiles.md): its size (blank =
// from the hub), the follower it is cut for, which way it turns and where
// the solid goes; then what it built, read back from the last regeneration.
static void DrawCamProfileRows(AppState& state, Feature& feature, size_t index,
                               bool commit) {
  auto* cp = dynamic_cast<CamProfileFeature*>(&feature);
  const nlohmann::json rep = cp->ReportJson();
  ExprDim(state, feature, index, commit, "Base radius", cp->baseRadius);
  if (cp->baseRadius <= 0.0 && rep.is_object())
    ImGui::TextDisabled("from the hub: %.3f",
                        rep.at("base_radius_mm").get<double>());
  ExprDim(state, feature, index, commit, "Width", cp->width);
  if (cp->width <= 0.0 && rep.is_object())
    ImGui::TextDisabled("from the hub: %.3f", rep.at("width_mm").get<double>());
  {
    // The follower: a roller (the default, a third of the base radius), a
    // rounded knife or a flat face, sliding radially.
    nlohmann::json before = DocumentIO::FeatureToJson(feature);
    const char* kinds[] = {"Roller", "Knife", "Flat"};
    int kind = !cp->followerSet                                    ? 0
               : cp->follower.kind == cammech::FollowerKind::Knife ? 1
               : cp->follower.kind == cammech::FollowerKind::Flat  ? 2
                                                                   : 0;
    if (LabeledCombo("Follower", &kind, kinds, 3)) {
      const double base =
          rep.is_object() ? rep.at("base_radius_mm").get<double>() : 10.0;
      if (!cp->followerSet) {
        cp->followerSet = true;
        cp->follower.radiusMm = base / 3.0;
      }
      cp->follower.kind = kind == 1   ? cammech::FollowerKind::Knife
                          : kind == 2 ? cammech::FollowerKind::Flat
                                      : cammech::FollowerKind::Roller;
      CommitDiscrete(state, feature, before, index, commit);
    }
  }
  if (cp->followerSet && cp->follower.kind != cammech::FollowerKind::Flat)
    HandleEdit(state, feature,
               DragDim(state, "Follower radius", &cp->follower.radiusMm, 0.0f,
                       nullptr, 0.0),
               index, commit);
  {
    nlohmann::json before = DocumentIO::FeatureToJson(feature);
    const char* turns[] = {"Counter-clockwise", "Clockwise"};
    int turn = cp->ccw ? 0 : 1;
    if (LabeledCombo("Turns", &turn, turns, 2)) {
      cp->ccw = turn == 0;
      CommitDiscrete(state, feature, before, index, commit);
    }
  }
  {
    nlohmann::json before = DocumentIO::FeatureToJson(feature);
    const char* bodies[] = {"New body", "Add to hub"};
    int body = cp->newBody ? 0 : 1;
    if (LabeledCombo("Body", &body, bodies, 2)) {
      cp->newBody = body == 0;
      CommitDiscrete(state, feature, before, index, commit);
    }
  }
  if (rep.is_object()) {
    ImGui::TextDisabled("Rise %.3f, pressure angle up to %.1f deg at %.0f deg",
                        rep.contains("rise_mm")
                            ? rep.at("rise_mm").get<double>()
                            : rep.at("rise_deg").get<double>(),
                        rep.at("max_pressure_angle_deg").get<double>(),
                        rep.at("max_pressure_at_deg").get<double>());
    ImGui::TextDisabled("Fit within %.2g mm",
                        rep.at("fit_deviation_mm").get<double>());
  }
  PickSlotRow(state, feature, PickSlot::CamHub,
              cp->face.name.empty() ? "" : cp->face.name);
}

// A snap hook: its sizes, each saying what it was derived to when it is
// left at 0, then what that does to its root
// (docs/modeling/README.md#snap-hook).
static void DrawSnapHookRows(AppState& state, Feature& feature, size_t index,
                             bool commit) {
  auto* sh = dynamic_cast<SnapHookFeature*>(&feature);
  const nlohmann::json rep = sh->ReportJson();
  const auto size = [&](const char* label, ExprValue& v, const char* key,
                        const char* unit) {
    ExprDim(state, feature, index, commit, label, v);
    if (v.value <= 0.0 && v.expr.empty() && rep.is_object() &&
        rep.contains(key))
      ImGui::TextDisabled("derived: %.4g%s", rep.at(key).get<double>(), unit);
  };
  size("Length", sh->length, "length_mm", " mm");
  ExprDim(state, feature, index, commit, "Catch thickness", sh->catchThickness);
  size("Thickness", sh->thickness, "thickness_mm", " mm");
  size("Undercut", sh->undercut, "undercut_mm", " mm");
  size("Tip thickness", sh->tipThickness, "tip_thickness_mm", " mm");
  size("Width", sh->width, "width_mm", " mm");
  size("Lip", sh->lip, "lip_mm", " mm");
  size("Root radius", sh->rootRadius, "root_radius_mm", " mm");
  size("Ramp angle", sh->insertionDeg, "insertion_deg", " deg");
  size("Catch angle", sh->retentionDeg, "retention_deg", " deg");
  size("Design factor", sh->designFactor, "design_factor", "");
  // Where on the face: its middle until it is moved.
  {
    bool middle = !sh->at.has_value();
    if (ImGui::Checkbox("At the face's middle###snap_hook_middle", &middle)) {
      nlohmann::json before = DocumentIO::FeatureToJson(feature);
      if (middle)
        sh->at.reset();
      else
        sh->at = sh->report.valid ? sh->report.at : glm::dvec3(0.0);
      CommitDiscrete(state, feature, before, index, commit);
    }
    if (sh->at)
      HandleEdit(state, feature, DragFloat3Row(state, "At", &sh->at->x), index,
                 commit);
  }
  if (rep.is_object()) {
    const double strain = rep.at("root_strain_pct").get<double>();
    if (rep.contains("permissible_strain_pct")) {
      const bool measured = rep.at("limit_from") == "profile";
      ImGui::TextDisabled("Root strain %.2f %% of %.2f %% allowed", strain,
                          rep.at("permissible_strain_pct").get<double>());
      ImGui::TextDisabled(
          "%s: %.2f %% over %.3g, %s",
          measured ? "the print profile's snap strain"
                   : "the material's yield strain, NOT measured on a print",
          rep.at("limit_pct").get<double>(),
          rep.at("design_factor").get<double>(),
          rep.at("flex_plane") == "in_layer" ? "flexing in the layer plane"
          : rep.at("flex_plane") == "across_layers"
              ? "flexing across the layers"
              : "standing up the print direction");
    } else {
      ImGui::TextDisabled("Root strain %.2f %% (no print process, no limit)",
                          strain);
    }
    if (rep.contains("deflection_force_n")) {
      const nlohmann::json& out = rep.at("removal_force_n");
      if (out.is_null())
        ImGui::TextDisabled("Push in %.1f N; the catch locks",
                            rep.at("insertion_force_n").get<double>());
      else
        ImGui::TextDisabled("Push in %.1f N, pull out %.1f N",
                            rep.at("insertion_force_n").get<double>(),
                            out.get<double>());
    }
    ImGui::TextDisabled("Tip slope %.1f deg",
                        rep.at("tip_slope_deg").get<double>());
  }
  PickSlotRow(state, feature, PickSlot::SnapHookFace,
              sh->face.name.empty() ? "" : sh->face.name);
}

void DrawFeatureParamWidgets(AppState& state, Feature& feature, size_t index,
                             bool commit) {
  // A pick that covers more or less than it did: the sentence and the
  // re-pick it names (docs/modeling/toponaming.md#pick-counts).
  if (feature.GetRepickHint() && !feature.ErrorAfterEarlierFailure()) {
    ImGui::PushTextWrapPos(0.0f);
    ImGui::TextColored(ImVec4(0.90f, 0.40f, 0.40f, 1.0f),
                       ICON_FA_TRIANGLE_EXCLAMATION " %s",
                       feature.GetError().c_str());
    ImGui::PopTextWrapPos();
    if (ImGui::Button(
            (feature.GetRepickHint()->label + "###tw_repick").c_str())) {
      ApplyRepickHint(state, feature, index, commit);
      return; // the feature list may have changed under the widgets
    }
  }
  // Name
  static char nameBuf[128];
  static uint64_t nameBufId = 0;
  if (nameBufId != feature.GetId() || !ImGui::IsAnyItemActive()) {
    snprintf(nameBuf, sizeof(nameBuf), "%s", feature.GetName().c_str());
    nameBufId = feature.GetId();
  }
  LeftLabel("Name");
  ImGui::InputText("##Name", nameBuf, sizeof(nameBuf));
  if (ImGui::IsItemActivated()) {
    state.editBaseline = DocumentIO::FeatureToJson(feature);
  }
  if (ImGui::IsItemDeactivatedAfterEdit() && nameBuf[0] != '\0' &&
      feature.GetName() != nameBuf) {
    nlohmann::json before = state.editBaseline;
    feature.SetName(nameBuf);
    CommitDiscrete(state, feature, before, index, commit);
  }

  // Material — applies to any body this feature creates (index 0 = Default,
  // i.e. the empty slug; the rest mirror MaterialLibrary::AllTypes()). Datum
  // planes make no body, so the control is meaningless for them.
  if (dynamic_cast<DatumPlaneFeature*>(&feature) == nullptr) {
    using CADMaterials::MaterialLibrary;
    const auto& types = MaterialLibrary::AllTypes();
    int sel = 0;
    for (size_t i = 0; i < types.size(); ++i) {
      if (MaterialLibrary::Slug(types[i]) == feature.GetMaterial()) {
        sel = static_cast<int>(i) + 1;
        break;
      }
    }
    std::vector<const char*> labels;
    labels.reserve(types.size() + 1);
    labels.push_back("Default");
    for (auto t : types)
      labels.push_back(MaterialLibrary::GetMaterial(t).name.c_str());
    if (LabeledCombo("Material", &sel, labels.data(),
                     static_cast<int>(labels.size()))) {
      nlohmann::json before = DocumentIO::FeatureToJson(feature);
      feature.SetMaterial(sel == 0 ? std::string{}
                                   : MaterialLibrary::Slug(types[sel - 1]));
      CommitDiscrete(state, feature, before, index, commit);
    }
  }

  if (auto* box = dynamic_cast<BoxFeature*>(&feature)) {
    ExprVec3(state, feature, index, commit, "Position", box->position,
             box->positionExpr);
    // ExprDim, not DragDim: the "fx" button is what lets a variable drive
    // the dimension, and without it a primitive could not be parametric —
    // which meant a part built from primitives could not be configured.
    ExprDim(state, feature, index, commit, "Width", box->width);
    ExprDim(state, feature, index, commit, "Height", box->height);
    ExprDim(state, feature, index, commit, "Depth", box->depth);
  } else if (auto* sphere = dynamic_cast<SphereFeature*>(&feature)) {
    ExprVec3(state, feature, index, commit, "Center", sphere->center,
             sphere->centerExpr);
    ExprDim(state, feature, index, commit, "Radius", sphere->radius);
  } else if (auto* cyl = dynamic_cast<CylinderFeature*>(&feature)) {
    ExprVec3(state, feature, index, commit, "Center", cyl->center,
             cyl->centerExpr);
    HandleEdit(state, feature,
               DragFloat3Row(state, "Direction", &cyl->direction.x), index,
               commit);
    ExprDim(state, feature, index, commit, "Radius", cyl->radius);
    ExprDim(state, feature, index, commit, "Height", cyl->height);
  } else if (auto* import = dynamic_cast<ImportFeature*>(&feature)) {
    ImGui::TextDisabled("File: %s", import->path.c_str());
    // STL and BREP carry no unit (STEP declares its own), so which one the
    // file was drawn in is the user's to say: a metre mesh read as mm is a
    // part 1000x too small that otherwise looks fine.
    if (ImportFeature::TakesUnits(import->path)) {
      const std::vector<const char*> names = units::LengthNames();
      int sel = 0;
      for (size_t i = 0; i < names.size(); i++)
        if (std::string(names[i]) == units::ToString(import->lengthUnit))
          sel = static_cast<int>(i);
      const nlohmann::json before = DocumentIO::FeatureToJson(*import);
      if (LabeledCombo("File units", &sel, names.data(),
                       static_cast<int>(names.size())) &&
          units::LengthFromString(names[sel], import->lengthUnit))
        CommitDiscrete(state, feature, before, index, commit);
    }
    // Which axis of the FILE is up (docs/interchange/README.md#up-axis):
    // auto reads the header, and the line under it says what that decided
    // and why, so a part that arrived standing differently from the file is
    // explained where it is changed. One undoable modify, like the units.
    {
      static const char* kAxes[] = {"auto", "none", "+x", "-x",
                                    "+y",   "-y",   "-z"};
      int sel = 0;
      for (int i = 0; i < 7; i++)
        if (std::string(kAxes[i]) == interchange::ToString(import->upAxis))
          sel = i;
      const nlohmann::json before = DocumentIO::FeatureToJson(*import);
      if (LabeledCombo("Up axis", &sel, kAxes, 7) &&
          interchange::UpAxisFromString(kAxes[sel], import->upAxis))
        CommitDiscrete(state, feature, before, index, commit);
      LeftLabel("Turn");
      static const double tmin = -360.0, tmax = 360.0;
      HandleEdit(state, feature,
                 ExprDragDouble(state, "##Turn", &import->turnDeg, 0.5f, tmin,
                                tmax, "%.1f deg"),
                 index, commit);
      const interchange::UpDecision& up = import->UpApplied();
      if (!up.because.empty())
        ImGui::TextWrapped("Applied %s: %s", interchange::ToString(up.applied),
                           up.because.c_str());
    }
    // Where it is put (docs/interchange/README.md#placing-an-import): the
    // placement as numbers, each an undoable modify, and the Align tool,
    // which writes them from a floor, three points, the principal axes or
    // a known distance.
    {
      importplace::Placement& pl = import->placement;
      HandleEdit(state, feature,
                 DragFloat3Row(state, "Move (mm)", &pl.translateMm.x), index,
                 commit);
      HandleEdit(state, feature,
                 DragFloat3Row(state, "Turn (deg)", &pl.rotateDeg.x), index,
                 commit);
      LeftLabel("Scale");
      ImGui::SetNextItemWidth(-1);
      double sc = pl.scale;
      const bool scaled =
          ExprInputDouble(state, "##import_scale", &sc, "%.6g") && sc > 0.0 &&
          std::isfinite(sc);
      if (scaled)
        pl.scale = sc;
      HandleEdit(state, feature, scaled, index, commit);
      if (commit && ImGui::Button("Align...###import_align"))
        OpenAlignTool(state, import->GetId());
    }
    // What a mesh becomes: auto's choice, a mesh body, recognised surfaces
    // or a face per triangle (docs/interchange/README.md#mesh-bodies), and
    // with recognize or auto the fewest sides a round needs. Any change
    // renumbers every face, so while another feature refers to the import
    // it is shown, not offered.
    if (ImportFeature::IsMesh(import->path)) {
      const std::string users = ImportReferrers(*state.document, *import);
      ImGui::BeginDisabled(!users.empty());
      static const char* kReps[] = {"auto", "mesh", "recognize", "facets"};
      static const mesh::Representation kRepValues[] = {
          mesh::Representation::Auto, mesh::Representation::Mesh,
          mesh::Representation::Recognize, mesh::Representation::Facets};
      int sel = 0;
      for (int i = 0; i < 4; i++)
        if (kRepValues[i] == import->representation)
          sel = i;
      const nlohmann::json before = DocumentIO::FeatureToJson(*import);
      if (LabeledCombo("Mesh", &sel, kReps, 4)) {
        import->representation = kRepValues[sel];
        if (import->representation == mesh::Representation::Facets ||
            import->representation == mesh::Representation::Mesh)
          import->minSides = mesh::kDefaultMinSides;
        CommitDiscrete(state, feature, before, index, commit);
      }
      if (!import->RepresentationChosen().empty() &&
          import->representation == mesh::Representation::Auto)
        ImGui::TextWrapped("Auto chose %s: %s",
                           import->RepresentationChosen().c_str(),
                           import->RepresentationWhy().c_str());
      if (import->representation == mesh::Representation::Recognize ||
          import->representation == mesh::Representation::Auto) {
        LeftLabel("Min sides");
        int sides = import->minSides;
        ImGui::SetNextItemWidth(-1);
        if (ExprInputInt(state, "##MinSides", &sides) &&
            sides >= mesh::kMinSidesLowest && sides <= mesh::kMinSidesHighest &&
            sides != import->minSides) {
          const nlohmann::json was = DocumentIO::FeatureToJson(*import);
          import->minSides = sides;
          CommitDiscrete(state, feature, was, index, commit);
        }
      }
      ImGui::EndDisabled();
      if (!users.empty())
        ImGui::TextWrapped("Fixed while %s refer to its faces.", users.c_str());
      for (const ImportFeature::Recognized& r : import->RecognizedBodies())
        ImGui::TextWrapped("%s", r.recognition.Summary().c_str());
    }
  } else if (auto* d = dynamic_cast<DerivedFeature*>(&feature)) {
    DrawDerivedParams(state, *d, index, commit);
  } else if (auto* sw = dynamic_cast<SweptVolumeFeature*>(&feature)) {
    DrawSweptVolumeParams(state, *sw, index, commit);
  } else if (auto* tf = dynamic_cast<TemplateFeature*>(&feature)) {
    DrawTemplateParams(state, *tf, index, commit);
  } else if (auto* sk = dynamic_cast<SketchFeature*>(&feature)) {
    if (sk->planeRef != 0) {
      if (Feature* datum = state.document->FindFeatureById(sk->planeRef)) {
        ImGui::Text("Plane: %s", datum->GetName().c_str());
      } else {
        ImGui::TextColored(ImVec4(0.9f, 0.4f, 0.4f, 1.0f), "Plane: missing");
      }
    }
    glm::vec3 n = sk->plane.GetNormal();
    ImGui::Text("Plane normal: (%.2f, %.2f, %.2f)", n.x, n.y, n.z);
    ImGui::Text("Entities: %zu", sk->entities.size());
    if (ImGui::Button("Edit Sketch")) {
      state.sketchEdit = SketchEditState{};
      state.sketchEdit.activeSketchId = sk->GetId();
      state.measure = MeasureState{}; // sketch mode replaces the measure tool
      AlignCameraToSketch(state, sk->plane);
    }
  } else if (auto* dp = dynamic_cast<DatumPlaneFeature*>(&feature)) {
    DrawDatumPlaneParams(state, *dp, index, commit);
  } else if (auto* da = dynamic_cast<DatumAxisFeature*>(&feature)) {
    DrawDatumAxisParams(state, *da, index, commit);
  } else if (auto* fr = dynamic_cast<FrameFeature*>(&feature)) {
    DrawFrameParams(state, *fr, index, commit);
  } else if (auto* ext = dynamic_cast<ExtrudeFeature*>(&feature)) {
    const char* ends[] = {"Blind",       "Symmetric",
                          "Two-sided",   "Up to face",
                          "Through all", "Through all, both sides"};
    int end = std::to_underlying(ext->endMode);
    if (LabeledCombo("End", &end, ends, 6)) {
      nlohmann::json before = DocumentIO::FeatureToJson(*ext);
      ext->endMode = static_cast<ExtrudeEnd>(end);
      CommitDiscrete(state, feature, before, index, commit);
    }
    if (ext->endMode == ExtrudeEnd::UpToFace) {
      // Target face: a pick slot (U3) — arm it, click the face in the
      // viewport. Far saner than the old every-named-face combo.
      PickSlotRow(state, feature, PickSlot::ExtrudeEndFace,
                  ext->endTarget.IsSet() ? ext->endTarget.name : "");
    } else if (ext->endMode != ExtrudeEnd::ThroughAll &&
               ext->endMode != ExtrudeEnd::ThroughAllBoth) { // no distance
      ExprDim(state, feature, index, commit, "Distance", ext->distance);
    }
    if (ext->endMode == ExtrudeEnd::TwoSided) {
      ExprDim(state, feature, index, commit, "Distance 2", ext->distance2);
    }
    // A twist is a blind or symmetric extrude's (ExtrudeFeature::
    // WhyIncomplete refuses the rest, and says so in the window).
    if (ext->endMode == ExtrudeEnd::Blind ||
        ext->endMode == ExtrudeEnd::Symmetric) {
      ExprDim(state, feature, index, commit, "Twist (deg)", ext->twistDeg,
              /*minValue=*/-1e6); // either hand
      if (ext->twistDeg != 0.0 || !ext->twistDeg.expr.empty())
        HandleEdit(state, feature,
                   ImGui::Checkbox("Herringbone", &ext->herringbone), index,
                   commit);
    }
    // A taper is a blind solid extrude's
    // (docs/modeling/README.md#tapered-extrudes); WhyIncomplete says so for
    // the rest.
    if (ext->endMode == ExtrudeEnd::Blind && !ext->thin) {
      ExprDim(state, feature, index, commit, "Taper (deg)", ext->taperDeg,
              /*minValue=*/-89.9);
      if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Every wall leans in by this many degrees from the "
                          "extrude direction (negative leans out); 45 prints "
                          "the underside of a boss or a cam lobe");
    }
    if (ext->endMode == ExtrudeEnd::Blind ||
        ext->endMode == ExtrudeEnd::TwoSided ||
        ext->endMode == ExtrudeEnd::ThroughAll) // no effect otherwise
      HandleEdit(state, feature, ImGui::Checkbox("Reversed", &ext->reversed),
                 index, commit);

    HandleEdit(state, feature, ImGui::Checkbox("Thin", &ext->thin), index,
               commit);
    if (ext->thin) {
      ExprDim(state, feature, index, commit, "Thickness", ext->thinThickness);
      const char* sides[] = {"Outward", "Inward", "Both"};
      int side = std::to_underlying(ext->thinSide);
      if (LabeledCombo("Wall side", &side, sides, 3)) {
        nlohmann::json before = DocumentIO::FeatureToJson(*ext);
        ext->thinSide = static_cast<sketch::ThinSide>(side);
        CommitDiscrete(state, feature, before, index, commit);
      }
    }

    const char* modes[] = {"New Body", "Add", "Cut"};
    int mode = std::to_underlying(ext->mode);
    if (LabeledCombo("Mode", &mode, modes, 3)) {
      nlohmann::json before = DocumentIO::FeatureToJson(*ext);
      // In the tool, a distance still at the mode's default follows the
      // mode: a cut opens through the part, not a profile's width into it.
      // Measured on the bodies BEFORE it: the document's own already hold
      // this extrude's preview.
      const std::vector<Body>* prior =
          index > 0 ? state.document->CachedBodiesAfter(index - 1) : nullptr;
      if (state.pendingFeatureId == ext->GetId() && ext->distance.expr.empty())
        if (auto* sk = dynamic_cast<SketchFeature*>(
                state.document->FindFeatureById(ext->sketchId))) {
          const std::vector<Body> none;
          const std::vector<Body>& bodies = prior ? *prior : none;
          if (ext->distance ==
              DefaultExtrudeDistance(bodies, *sk, std::to_underlying(ext->mode),
                                     ext->regions))
            ext->distance =
                DefaultExtrudeDistance(bodies, *sk, mode, ext->regions);
        }
      ext->mode = static_cast<ExtrudeMode>(mode);
      // the bodies a cut is limited to are a cut's alone
      if (ext->mode != ExtrudeMode::Cut)
        ext->cutBodies.clear();
      else if (BodySeed().featureId == ext->GetId())
        for (const SelectionItem& item : BodySeed().bodies)
          (void)ApplySlotItem(state, feature, PickSlot::ExtrudeCutBodies, item,
                              0, 0, /*liveRegen=*/false);
      CommitDiscrete(state, feature, before, index, commit);
    }
    if (ext->mode == ExtrudeMode::Cut) {
      PickSlotRow(state, feature, PickSlot::ExtrudeCutBodies,
                  ext->cutBodies.empty()
                      ? "Every body"
                      : std::to_string(ext->cutBodies.size()) + " selected");
      for (size_t i = 0; i < ext->cutBodies.size(); i++) {
        ImGui::PushID(static_cast<int>(i));
        const Feature* by = state.document->FindFeatureById(ext->cutBodies[i]);
        const std::string label =
            by ? by->GetName() : ("#" + std::to_string(ext->cutBodies[i]));
        if (ImGui::SmallButton("x")) {
          nlohmann::json before = DocumentIO::FeatureToJson(*ext);
          ext->cutBodies.erase(ext->cutBodies.begin() +
                               static_cast<ptrdiff_t>(i));
          CommitDiscrete(state, feature, before, index, commit);
          ImGui::PopID();
          break;
        }
        ImGui::SameLine();
        ImGui::TextUnformatted(label.c_str());
        ImGui::PopID();
      }
    }

    if (Feature* src = state.document->FindFeatureById(ext->sketchId)) {
      ImGui::Text("Sketch: %s", src->GetName().c_str());
    } else {
      ImGui::TextColored(ImVec4(0.9f, 0.4f, 0.4f, 1.0f), "Sketch: missing");
    }
    PickSlotRow(state, feature, PickSlot::ExtrudeRegions,
                ext->regions.empty()
                    ? "All regions"
                    : std::to_string(ext->regions.size()) + " selected");
  } else if (auto* rev = dynamic_cast<RevolveFeature*>(&feature)) {
    ExprDim(state, feature, index, commit, "Angle (deg)", rev->angleDeg);
    DrawAxisRefCombo(state, feature, rev->axis, index, commit, rev->sketchId);
    HandleEdit(state, feature, ImGui::Checkbox("Symmetric", &rev->symmetric),
               index, commit);
    if (!rev->symmetric) // reversed has no effect on a symmetric sweep
      HandleEdit(state, feature, ImGui::Checkbox("Reversed", &rev->reversed),
                 index, commit);

    const char* modes[] = {"New Body", "Add", "Cut"};
    int mode = std::to_underlying(rev->mode);
    if (LabeledCombo("Mode", &mode, modes, 3)) {
      nlohmann::json before = DocumentIO::FeatureToJson(*rev);
      rev->mode = static_cast<ExtrudeMode>(mode);
      CommitDiscrete(state, feature, before, index, commit);
    }

    if (Feature* src = state.document->FindFeatureById(rev->sketchId)) {
      ImGui::Text("Sketch: %s", src->GetName().c_str());
    } else {
      ImGui::TextColored(ImVec4(0.9f, 0.4f, 0.4f, 1.0f), "Sketch: missing");
    }
    PickSlotRow(state, feature, PickSlot::RevolveRegions,
                rev->regions.empty()
                    ? "All regions"
                    : std::to_string(rev->regions.size()) + " selected");
  } else if (auto* boo = dynamic_cast<BooleanFeature*>(&feature)) {
    DrawBooleanParams(state, *boo, index, commit);
  } else if (auto* cr = dynamic_cast<CradleFeature*>(&feature)) {
    DrawCradleParams(state, *cr, index, commit);
  } else if (auto* ch = dynamic_cast<ConvexHullFeature*>(&feature)) {
    DrawConvexHullParams(state, *ch, index, commit);
  } else if (auto* pat = dynamic_cast<PatternFeature*>(&feature)) {
    DrawPatternParams(state, *pat, index, commit);
  } else if (auto* dr = dynamic_cast<DraftFeature*>(&feature)) {
    ExprDim(state, feature, index, commit, "Angle (deg)", dr->angleDeg);
    const char* planes[] = {"XY (pull +Z)", "XZ (pull +Y)", "YZ (pull +X)"};
    int pl = std::to_underlying(dr->neutralPlane);
    if (LabeledCombo("Neutral", &pl, planes, 3)) {
      nlohmann::json before = DocumentIO::FeatureToJson(*dr);
      dr->neutralPlane = static_cast<PlaneType>(pl);
      CommitDiscrete(state, feature, before, index, commit);
    }
    PickSlotRow(
        state, feature, PickSlot::DraftFaces,
        dr->faces.empty() ? "" : std::to_string(dr->faces.size()) + " picked");
    RefListRows(state, feature, index, commit, dr->faces);
  } else if (auto* del = dynamic_cast<DeleteFaceFeature*>(&feature)) {
    PickSlotRow(state, feature, PickSlot::DeleteFaceFaces,
                del->faces.empty()
                    ? ""
                    : std::to_string(del->faces.size()) + " picked");
    AddTheFeatureRow(state, feature, index, commit, del->faces);
    RefListRows(state, feature, index, commit, del->faces);
  } else if (auto* off = dynamic_cast<OffsetFaceFeature*>(&feature)) {
    ExprDim(state, feature, index, commit, "Distance", off->distance,
            /*minValue=*/-1e6);
    if (off->distance.expr.empty()) {
      // Out adds material, in removes it: the one choice a number's sign
      // hides.
      if (ImGui::Button("Flip###offset_flip")) {
        nlohmann::json before = DocumentIO::FeatureToJson(feature);
        off->distance = -off->distance;
        CommitDiscrete(state, feature, before, index, commit);
      }
      ImGui::SameLine();
      ImGui::TextDisabled("%s", off->distance >= 0.0
                                    ? "outward (adds material)"
                                    : "inward (removes material)");
    }
    PickSlotRow(state, feature, PickSlot::OffsetFaceFaces,
                off->faces.empty()
                    ? ""
                    : std::to_string(off->faces.size()) + " picked");
    RefListRows(state, feature, index, commit, off->faces);
  } else if (auto* mv = dynamic_cast<MoveFaceFeature*>(&feature)) {
    ExprDim(state, feature, index, commit, "Move X", mv->translateExpr[0],
            mv->translate.x, /*minValue=*/-1e6);
    ExprDim(state, feature, index, commit, "Move Y", mv->translateExpr[1],
            mv->translate.y, /*minValue=*/-1e6);
    ExprDim(state, feature, index, commit, "Move Z", mv->translateExpr[2],
            mv->translate.z, /*minValue=*/-1e6);
    ExprDim(state, feature, index, commit, "Rotate (deg)", mv->rotateDeg,
            /*minValue=*/-360.0);
    if (mv->rotateDeg != 0.0 || !mv->rotateDeg.expr.empty())
      DrawAxisRefCombo(state, feature, mv->axis, index, commit,
                       /*sketchIdForLines=*/0);
    PickSlotRow(
        state, feature, PickSlot::MoveFaceFaces,
        mv->faces.empty() ? "" : std::to_string(mv->faces.size()) + " picked");
    AddTheFeatureRow(state, feature, index, commit, mv->faces);
    RefListRows(state, feature, index, commit, mv->faces);
  } else if (auto* rp = dynamic_cast<ReplaceFaceFeature*>(&feature)) {
    PickSlotRow(state, feature, PickSlot::ReplaceFaceFace, rp->face.name);
    std::string onto;
    switch (rp->targetKind) {
    case ReplaceTargetKind::Face:
      onto = rp->targetFace.name;
      break;
    case ReplaceTargetKind::Sketch:
    case ReplaceTargetKind::Plane:
      if (rp->targetId != 0) {
        const Feature* row = state.document->FindFeatureById(rp->targetId);
        onto = row != nullptr ? row->GetName() : "(missing)";
      } else {
        onto = rp->basePlane == PlaneType::XY   ? "XY plane"
               : rp->basePlane == PlaneType::XZ ? "XZ plane"
                                                : "YZ plane";
      }
      break;
    }
    PickSlotRow(state, feature, PickSlot::ReplaceFaceTarget, onto);
  } else if (auto* ho = dynamic_cast<HoleFeature*>(&feature)) {
    const char* kinds[] = {"Simple", "Counterbore", "Countersink"};
    int k = std::to_underlying(ho->kind);
    if (LabeledCombo("Type", &k, kinds, 3)) {
      nlohmann::json before = DocumentIO::FeatureToJson(*ho);
      ho->kind = static_cast<HoleKind>(k);
      // Size the head from the bore. The class defaults are absolute
      // (Ø2 x 0.5), which on a Ø0.5 hole is a four-times-oversize crater —
      // switching Type used to disfigure the part instead of previewing a
      // head. Only re-seeds while the values are the untouched defaults.
      const bool cbUntouched = ho->cbDiameter == 2.0 && ho->cbDepth == 0.5;
      const bool csUntouched = ho->csDiameter == 2.0 && ho->csDepth == 0.5;
      if (ho->kind == HoleKind::Counterbore && cbUntouched) {
        ho->cbDiameter = ho->diameter * 2.0;
        ho->cbDepth = ho->diameter;
      } else if (ho->kind == HoleKind::Countersink && csUntouched) {
        ho->csDiameter = ho->diameter * 2.0; // 90 deg included angle
        ho->csDepth = ho->diameter * 0.5;
      }
      CommitDiscrete(state, feature, before, index, commit);
    }
    // What the hole is FOR (docs/modeling/holes-and-threads.md#hole). Chosen
    // from the vendored table's own list, so the picker cannot offer a size the
    // lookup would refuse — and picking one DERIVES the diameter, which is why
    // the diameter row goes read-only rather than staying an editable number
    // that the next regeneration would silently overwrite.
    // On a pattern with a thread, the pattern says what the joint is for
    // and the hole how it is drilled for it: the thread is the pattern's
    // (chosen here while the Hole pattern tool's pattern is still pending)
    // and the Fit is the hole's (docs/modeling/holes-and-threads.md
    // #a-hole-on-a-pattern).
    auto* onPattern = dynamic_cast<HolePatternFeature*>(
        ho->patternId != 0 ? state.document->FindFeatureById(ho->patternId)
                           : nullptr);
    // A pattern COPY still pending under the Hole tool's preview
    // (docs/modeling/holes-and-threads.md#in-the-gui): where it lands and
    // how it turns, edited in place as the viewport's turn handle does, and
    // on a Frame the facing, which nothing assumes.
    if (onPattern != nullptr && onPattern->copy && !commit &&
        state.pendingCompanionId == onPattern->GetId()) {
      ImGui::TextDisabled("Copy of %s", onPattern->sourceName.c_str());
      bool moved = false;
      moved |= ExprDragFloat2(state, "Origin##pattern_copy_origin",
                              onPattern->origin, 0.1f);
      double turn = onPattern->rotationDeg.value;
      LeftLabel("Turn (deg)");
      if (ExprDragDouble(state, "##pattern_copy_turn", &turn, 0.5f, -360.0,
                         360.0, "%.2f")) {
        onPattern->rotationDeg = ExprValue(turn);
        moved = true;
      }
      if (onPattern->frameId != 0) {
        const char* facings[] = {"(choose)", "opposed", "same"};
        int pick = !onPattern->facing                                       ? 0
                   : *onPattern->facing == HolePatternFeature::Facing::Same ? 2
                                                                            : 1;
        if (LabeledCombo("Facing", &pick, facings, 3) && pick != 0) {
          onPattern->facing = pick == 2 ? HolePatternFeature::Facing::Same
                                        : HolePatternFeature::Facing::Opposed;
          moved = true;
        }
      }
      if (moved)
        state.document->Regenerate();
    }
    if (onPattern != nullptr && !onPattern->thread.empty()) {
      const bool pendingPattern =
          !commit && !onPattern->copy &&
          state.pendingCompanionId == onPattern->GetId();
      if (pendingPattern) {
        static std::vector<std::string> threads;
        if (threads.empty())
          threads = parts::ClearanceSizes(nullptr);
        std::vector<const char*> items;
        int pick = 0;
        for (size_t i = 0; i < threads.size(); i++) {
          items.push_back(threads[i].c_str());
          if (threads[i] == onPattern->thread)
            pick = static_cast<int>(i);
        }
        if (!items.empty() && LabeledCombo("Thread", &pick, items.data(),
                                           static_cast<int>(items.size()))) {
          onPattern->thread = threads[static_cast<size_t>(pick)];
          state.document->Regenerate();
        }
      } else {
        LeftLabel("Thread");
        ImGui::Text("%s (pattern '%s')", onPattern->thread.c_str(),
                    onPattern->GetName().c_str());
      }
      const char* fits[] = {"close", "normal", "loose", "tapped"};
      int f = 1;
      for (int i = 0; i < 4; i++)
        if (ho->fitKind == fits[i])
          f = i;
      if (LabeledCombo("Fit", &f, fits, 4)) {
        nlohmann::json before = DocumentIO::FeatureToJson(*ho);
        ho->fitKind = fits[f];
        CommitDiscrete(state, feature, before, index, commit);
      }
    } else {
      static std::vector<std::string> sizes; // the table is immutable
      if (sizes.empty()) {
        sizes.push_back("(plain diameter)");
        for (const std::string& sz : parts::ClearanceSizes(nullptr))
          sizes.push_back(sz);
      }
      std::vector<const char*> items;
      items.reserve(sizes.size());
      for (const std::string& sz : sizes)
        items.push_back(sz.c_str());
      int pick = 0;
      for (size_t i = 1; i < sizes.size(); i++)
        if (sizes[i] == ho->fitThread)
          pick = static_cast<int>(i);
      if (LabeledCombo("Drilled for", &pick, items.data(),
                       static_cast<int>(items.size()))) {
        nlohmann::json before = DocumentIO::FeatureToJson(*ho);
        ho->fitThread = pick == 0 ? std::string{} : sizes[pick];
        if (!ho->fitThread.empty() && ho->fitKind.empty())
          ho->fitKind = "normal"; // the fit a clearance hole is unless said
        CommitDiscrete(state, feature, before, index, commit);
      }
      if (!ho->fitThread.empty()) {
        const char* fits[] = {"close", "normal", "loose", "tapped"};
        int f = 1;
        for (int i = 0; i < 4; i++)
          if (ho->fitKind == fits[i])
            f = i;
        if (LabeledCombo("Fit", &f, fits, 4)) {
          nlohmann::json before = DocumentIO::FeatureToJson(*ho);
          ho->fitKind = fits[f];
          CommitDiscrete(state, feature, before, index, commit);
        }
      }
    }
    ImGui::BeginDisabled(!ho->FitThread().empty());
    ExprDim(state, feature, index, commit, "Diameter", ho->diameter);
    ImGui::EndDisabled();
    if (!ho->FitThread().empty() &&
        ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) {
      ImGui::SetTooltip("Derived from the fit — set 'Drilled for' back to a "
                        "plain diameter to type one");
    }
    HandleEdit(state, feature, ImGui::Checkbox("Through all", &ho->through),
               index, commit);
    // How a hole across the print direction prints
    // (docs/modeling/holes-and-threads.md#printed-holes).
    {
      const char* printedNames[] = {"Round", "Teardrop", "Teardrop, flat"};
      int pr = std::to_underlying(ho->printed);
      if (LabeledCombo("Printed", &pr, printedNames, 3)) {
        nlohmann::json before = DocumentIO::FeatureToJson(*ho);
        ho->printed = static_cast<HolePrinted>(pr);
        CommitDiscrete(state, feature, before, index, commit);
      }
      if (ImGui::IsItemHovered())
        ImGui::SetTooltip("A hole across the print direction: its roof "
                          "raised to a 45-degree point, or to a flat no "
                          "wider than the process bridges, so it prints "
                          "without sagging. Needs the part's print process");
    }
    if (!ho->through)
      ExprDim(state, feature, index, commit, "Depth", ho->depth);
    // The floor's drill point and a tapped hole's thread depth, each 0 to
    // derive it (docs/modeling/holes-and-threads.md#hole).
    if (!ho->through) {
      ExprDim(state, feature, index, commit, "Drill point (deg)",
              ho->pointAngleDeg, 0.0);
      if (ImGui::IsItemHovered())
        ImGui::SetTooltip("The point's included angle at the floor; 0 "
                          "derives it (now %.0f: %s), 180 is flat",
                          ho->PointAngleUsed(),
                          ho->FitThread().empty()
                              ? "a plain diameter keeps a flat floor"
                              : "a jobber drill's, as a fit's drill is");
    }
    if (ho->fitKind == "tapped" && !ho->FitThread().empty()) {
      ExprDim(state, feature, index, commit, "Thread depth", ho->threadDepth);
      if (ImGui::IsItemHovered())
        ImGui::SetTooltip("How deep it is threaded from the mouth; 0 derives "
                          "it (now %.2f: %s)",
                          ho->ThreadDepthUsed(),
                          ho->through ? "the whole bore"
                                      : "the depth less a tap's lead, 3 "
                                        "pitches");
    }
    if (ho->kind == HoleKind::Counterbore) {
      ExprDim(state, feature, index, commit, "C'bore dia", ho->cbDiameter);
      ExprDim(state, feature, index, commit, "C'bore depth", ho->cbDepth);
    } else if (ho->kind == HoleKind::Countersink) {
      ExprDim(state, feature, index, commit, "C'sink dia", ho->csDiameter);
      ExprDim(state, feature, index, commit, "C'sink depth", ho->csDepth);
    }
    if (ho->patternId != 0) {
      if (onPattern != nullptr)
        ImGui::Text("Pattern: %s (%zu holes)", onPattern->GetName().c_str(),
                    onPattern->Holes().size());
      else
        ImGui::TextColored(ImVec4(0.9f, 0.4f, 0.4f, 1.0f), "Pattern: missing");
    } else if (Feature* src = state.document->FindFeatureById(ho->sketchId)) {
      // The centre count is the confirmation the user wants right here: it
      // says how many holes this feature will drill.
      size_t centres = 0;
      if (const auto* psk = dynamic_cast<const SketchFeature*>(src))
        for (const sketch::Entity& e : psk->entities)
          if (std::get_if<sketch::Point>(&e) != nullptr)
            centres++;
      ImGui::Text("Points: %s (%zu centres)", src->GetName().c_str(), centres);
    } else {
      ImGui::TextColored(ImVec4(0.9f, 0.4f, 0.4f, 1.0f), "Points: missing");
    }
  } else if (auto* cv = dynamic_cast<CurveFeature*>(&feature)) {
    const char* kinds[] = {"Fit spline", "Helix", "Control poly"};
    int k = std::to_underlying(cv->kind);
    if (LabeledCombo("Kind", &k, kinds, 3)) {
      nlohmann::json before = DocumentIO::FeatureToJson(*cv);
      cv->kind = static_cast<Curve3DKind>(k);
      CommitDiscrete(state, feature, before, index, commit);
    }
    if (cv->kind == Curve3DKind::Helix) {
      ExprVec3(state, feature, index, commit, "Origin", cv->axisOrigin,
               cv->axisOriginExpr);
      HandleEdit(state, feature, DragFloat3Row(state, "Axis", &cv->axisDir.x),
                 index, commit);
      ExprDim(state, feature, index, commit, "Radius", cv->radius);
      ExprDim(state, feature, index, commit, "Pitch", cv->pitch);
      ExprDim(state, feature, index, commit, "Turns", cv->turns);
      HandleEdit(state, feature,
                 ImGui::Checkbox("Right-handed", &cv->rightHanded), index,
                 commit);
    } else {
      if (cv->kind == Curve3DKind::ControlPoly) {
        ExprCount(state, feature, index, commit, "Degree", cv->degree);
        if (cv->degree < 1 && !cv->degree.Bound())
          cv->degree = 1;
      }
      HandleEdit(state, feature, ImGui::Checkbox("Closed", &cv->closed), index,
                 commit);
      // The 3D point list — each row a drag + remove, plus an append button.
      ImGui::Text("Points: %zu", cv->points.size());
      for (size_t p = 0; p < cv->points.size(); p++) {
        ImGui::PushID(static_cast<int>(p));
        if (ImGui::SmallButton("x")) {
          nlohmann::json before = DocumentIO::FeatureToJson(*cv);
          cv->points.erase(cv->points.begin() + static_cast<long>(p));
          if (p < cv->pointsExpr.size()) // its texts go with it
            cv->pointsExpr.erase(cv->pointsExpr.begin() + static_cast<long>(p));
          if (p < cv->pointFrames.size()) // and its Frame
            cv->pointFrames.erase(cv->pointFrames.begin() +
                                  static_cast<long>(p));
          CommitDiscrete(state, feature, before, index, commit);
          ImGui::PopID();
          break;
        }
        ImGui::SameLine();
        cv->pointsExpr.resize(cv->points.size());
        if (cv->PointFrame(p) != 0 || AnyBound(cv->pointsExpr[p])) {
          // A point on a Frame, or one a variable drives: the full row.
          ImGui::NewLine();
          if (cv->pointFrames.size() != cv->points.size())
            cv->pointFrames.resize(cv->points.size(), 0);
          DatumPointRow(state, feature, index, commit, "Point",
                        cv->pointFrames[p], cv->points[p], cv->pointsExpr[p]);
        } else {
          HandleEdit(state, feature,
                     ExprDragFloat3(state, "##pt", &cv->points[p].x, 0.05f),
                     index, commit);
          // Put the point on an earlier Frame: its origin, followed.
          ImGui::SameLine();
          if (ImGui::SmallButton("@"))
            ImGui::OpenPopup("on_frame");
          if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Put this point on a Frame");
          if (ImGui::BeginPopup("on_frame")) {
            bool any = false;
            for (size_t i = 0; i < index; i++) {
              auto* fr =
                  dynamic_cast<FrameFeature*>(state.document->GetFeature(i));
              if (fr == nullptr)
                continue;
              any = true;
              if (ImGui::Selectable(fr->GetName().c_str())) {
                nlohmann::json before = DocumentIO::FeatureToJson(*cv);
                cv->pointFrames.resize(cv->points.size(), 0);
                cv->pointFrames[p] = fr->GetId();
                cv->pointsExpr[p] = {};
                CommitDiscrete(state, feature, before, index, commit);
              }
            }
            if (!any)
              ImGui::TextDisabled("No Frame before this curve");
            ImGui::EndPopup();
          }
        }
        ImGui::PopID();
      }
      if (ImGui::Button("Add point")) {
        nlohmann::json before = DocumentIO::FeatureToJson(*cv);
        const glm::dvec3 last =
            cv->points.empty() ? glm::dvec3(0.0) : cv->points.back();
        cv->points.push_back(last + glm::dvec3(1.0, 0.0, 0.0));
        if (!cv->pointFrames.empty())
          cv->pointFrames.push_back(0);
        CommitDiscrete(state, feature, before, index, commit);
      }
    }
  } else if (auto* pi = dynamic_cast<PipeFeature*>(&feature)) {
    DrawFeatureRefCombo(state, feature, "Path", &pi->pathId, index, commit,
                        /*allowNone=*/false, AcceptPathLike);
    ExprDim(state, feature, index, commit, "Outer dia", pi->outerDiameter);
    // Wall allows 0 (a solid rod), so a plain drag (ExprDim's DragDim clamps to
    // >= 0.01).
    LeftLabel("Wall");
    static const double wmin = 0.0, wmax = 1e6;
    HandleEdit(state, feature,
               ExprDragDouble(state, "##Wall", &pi->wallThickness.value, 0.02f,
                              wmin, wmax,
                              pi->wallThickness <= 0.0 ? "solid" : "%.3f"),
               index, commit);
  } else if (auto* sw = dynamic_cast<SweepFeature*>(&feature)) {
    DrawFeatureRefCombo(state, feature, "Profile", &sw->profileSketchId, index,
                        commit, /*allowNone=*/false, AcceptSketch);
    DrawFeatureRefCombo(state, feature, "Path", &sw->pathSketchId, index,
                        commit,
                        /*allowNone=*/false, AcceptPathLike);
    DrawFeatureRefCombo(state, feature, "Guide", &sw->guideId, index, commit,
                        /*allowNone=*/true, AcceptPathLike);
    const char* frames[] = {"Corrected Frenet", "Frenet", "Fixed"};
    int fr = static_cast<int>(sw->frame);
    if (LabeledCombo("Frame", &fr, frames, 3)) {
      nlohmann::json before = DocumentIO::FeatureToJson(*sw);
      sw->frame = static_cast<SweepFrame>(fr);
      CommitDiscrete(state, feature, before, index, commit);
    }
  } else if (auto* lo = dynamic_cast<LoftFeature*>(&feature)) {
    // Sections (ordered), each removable.
    ImGui::Text("Sections: %zu", lo->sketchIds.size());
    for (size_t s = 0; s < lo->sketchIds.size(); s++) {
      ImGui::PushID(static_cast<int>(s));
      if (ImGui::SmallButton("x")) {
        nlohmann::json before = DocumentIO::FeatureToJson(*lo);
        lo->sketchIds.erase(lo->sketchIds.begin() + static_cast<long>(s));
        CommitDiscrete(state, feature, before, index, commit);
        ImGui::PopID();
        break;
      }
      ImGui::SameLine();
      Feature* src = state.document->FindFeatureById(lo->sketchIds[s]);
      ImGui::TextUnformatted(src ? src->GetName().c_str() : "(missing)");
      ImGui::PopID();
    }
    // Append a section: a combo of earlier sketches that resets each frame.
    {
      std::vector<std::string> labels = {"+ Add section"};
      std::vector<uint64_t> ids = {0};
      for (size_t i = 0; i < index; i++) {
        Feature* f = state.document->GetFeature(i);
        if (dynamic_cast<SketchFeature*>(f)) {
          labels.push_back(f->GetName());
          ids.push_back(f->GetId());
        }
      }
      std::vector<const char*> cstrs;
      for (const auto& s : labels)
        cstrs.push_back(s.c_str());
      int sel = 0;
      if (cstrs.size() > 1 &&
          LabeledCombo("Add", &sel, cstrs.data(),
                       static_cast<int>(cstrs.size())) &&
          ids[static_cast<size_t>(sel)] != 0) {
        nlohmann::json before = DocumentIO::FeatureToJson(*lo);
        lo->sketchIds.push_back(ids[static_cast<size_t>(sel)]);
        CommitDiscrete(state, feature, before, index, commit);
      }
    }
    // Optional spine + guide turn this into a guided loft (MakePipeShell).
    DrawFeatureRefCombo(state, feature, "Path", &lo->pathId, index, commit,
                        /*allowNone=*/true, AcceptPathLike);
    DrawFeatureRefCombo(state, feature, "Guide", &lo->guideId, index, commit,
                        /*allowNone=*/true, AcceptPathLike);
  } else if (dynamic_cast<WormFeature*>(&feature) != nullptr ||
             dynamic_cast<WormWheelFeature*>(&feature) != nullptr) {
    DrawWormRows(state, feature, index, commit);
  } else if (dynamic_cast<CamProfileFeature*>(&feature) != nullptr) {
    DrawCamProfileRows(state, feature, index, commit);
  } else if (dynamic_cast<SnapHookFeature*>(&feature) != nullptr) {
    DrawSnapHookRows(state, feature, index, commit);
  } else if (auto* hp = dynamic_cast<HolePatternFeature*>(&feature)) {
    // A joint's layout (docs/modeling/holes-and-threads.md#hole-patterns):
    // what it stands on, where on it, and the holes. A copy's source first
    // (docs/modeling/holes-and-threads.md#a-copy-from-another-part).
    if (hp->copy && DrawPatternCopySource(state, *hp, index, commit))
      return; // the feature object was replaced
    LeftLabel("Anchor");
    if (hp->frameId != 0) {
      const Feature* fr = state.document->FindFeatureById(hp->frameId);
      ImGui::Text("%s", fr != nullptr ? fr->GetName().c_str() : "(missing)");
    } else {
      ImGui::Text("%s",
                  hp->face.name.empty() ? "(none)" : hp->face.name.c_str());
    }
    ExprDim(state, feature, index, commit, "Origin U", hp->originExpr[0],
            hp->origin[0], -1e9);
    ExprDim(state, feature, index, commit, "Origin V", hp->originExpr[1],
            hp->origin[1], -1e9);
    ExprDim(state, feature, index, commit, "Turn (deg)", hp->rotationDeg,
            -360.0);
    if (hp->copy && hp->frameId != 0) {
      // How this part's Frame meets the source's: no default, the copy
      // fails until it is said (docs/modeling/holes-and-threads.md
      // #a-copy-from-another-part).
      const char* facings[] = {"(choose)", "opposed", "same"};
      int pick = !hp->facing                                       ? 0
                 : *hp->facing == HolePatternFeature::Facing::Same ? 2
                                                                   : 1;
      if (LabeledCombo("Facing", &pick, facings, 3) && pick != 0) {
        nlohmann::json before = DocumentIO::FeatureToJson(*hp);
        hp->facing = pick == 2 ? HolePatternFeature::Facing::Same
                               : HolePatternFeature::Facing::Opposed;
        CommitDiscrete(state, feature, before, index, commit);
      }
      if (ImGui::IsItemHovered())
        ImGui::SetTooltip("opposed: the Frame's Z points out of this part, "
                          "toward the source. same: both parts carry this "
                          "Frame, as skeleton modelling gives them.");
    }
    if (hp->copy) {
      LeftLabel("Thread");
      ImGui::Text("%s (from '%s')",
                  hp->thread.empty() ? "none" : hp->thread.c_str(),
                  hp->sourceName.c_str());
      ImGui::Text("Holes: %zu", hp->Holes().size());
    } else {
      static std::vector<std::string> threads;
      if (threads.empty()) {
        threads.push_back("(none: each hole states its size)");
        for (const std::string& sz : parts::ClearanceSizes(nullptr))
          threads.push_back(sz);
      }
      std::vector<const char*> items;
      int pick = 0;
      for (size_t i = 0; i < threads.size(); i++) {
        items.push_back(threads[i].c_str());
        if (i > 0 && threads[i] == hp->thread)
          pick = static_cast<int>(i);
      }
      if (LabeledCombo("Thread", &pick, items.data(),
                       static_cast<int>(items.size()))) {
        nlohmann::json before = DocumentIO::FeatureToJson(*hp);
        hp->thread = pick == 0 ? std::string{} : threads[pick];
        CommitDiscrete(state, feature, before, index, commit);
      }
    }
    if (hp->copy) {
      // its holes are the source's
    } else if (hp->sketchId != 0) {
      const Feature* sk = state.document->FindFeatureById(hp->sketchId);
      ImGui::Text("Centres: %s (%zu holes)",
                  sk != nullptr ? sk->GetName().c_str() : "(missing)",
                  hp->Holes().size());
    } else {
      hp->pointExprs.resize(hp->points.size());
      for (size_t i = 0; i < hp->points.size(); i++) {
        ImGui::PushID(static_cast<int>(i));
        const std::string u = "Hole " + std::to_string(i) + " u";
        const std::string v = "Hole " + std::to_string(i) + " v";
        ExprDim(state, feature, index, commit, u.c_str(), hp->pointExprs[i][0],
                hp->points[i].x, -1e9);
        ExprDim(state, feature, index, commit, v.c_str(), hp->pointExprs[i][1],
                hp->points[i].y, -1e9);
        ImGui::PopID();
      }
    }
    // The Holes standing on it.
    for (const auto& f : state.document->GetFeatures())
      if (const auto* h = dynamic_cast<const HoleFeature*>(f.get());
          h != nullptr && h->patternId == hp->GetId())
        ImGui::TextDisabled("Drilled by %s", h->GetName().c_str());
  } else if (auto* th = dynamic_cast<ThreadFeature*>(&feature)) {
    // Designation combo: the ISO series + Custom (manual pitch).
    const auto& series = threads::All();
    const bool known = threads::Lookup(th->designation).has_value();
    LeftLabel("Thread");
    if (ImGui::BeginCombo("##Thread",
                          known ? th->designation.c_str() : "Custom")) {
      for (const auto& s : series) {
        if (ImGui::Selectable(s.designation.c_str(),
                              th->designation == s.designation)) {
          nlohmann::json before = DocumentIO::FeatureToJson(*th);
          th->designation = s.designation;
          th->pitch = s.pitch;
          CommitDiscrete(state, feature, before, index, commit);
        }
      }
      if (ImGui::Selectable("Custom", !known)) {
        nlohmann::json before = DocumentIO::FeatureToJson(*th);
        th->designation = "custom";
        CommitDiscrete(state, feature, before, index, commit);
      }
      ImGui::EndCombo();
    }
    // A thread the scan on the picked face carries says so: its size,
    // pitch and hand were read, not guessed.
    if (const std::string note = ScanSeedNote(state, *th); !note.empty())
      ImGui::TextDisabled("%s", note.c_str());
    if (const auto row = threads::Lookup(th->designation)) {
      // The table's pitch is the only one a table thread takes. A stored
      // one that is not (a file written by hand) is the feature's error,
      // and shown as what it is -- never the table's number over another.
      LeftLabel("Pitch");
      if (threads::PitchError(*row, th->designation, th->pitch).empty()) {
        ImGui::Text("%.4g (from table)", th->pitch.value);
      } else {
        ImGui::TextColored(ImVec4(0.95f, 0.65f, 0.2f, 1.0f),
                           "%.4g -- %s is %.4g", th->pitch.value,
                           row->designation.c_str(), row->pitch);
        ImGui::SameLine();
        if (ImGui::SmallButton("Use the table's")) {
          nlohmann::json before = DocumentIO::FeatureToJson(*th);
          th->pitch = row->pitch;
          CommitDiscrete(state, feature, before, index, commit);
        }
      }
    } else {
      ExprDim(state, feature, index, commit, "Pitch", th->pitch);
      // A custom thread's flank angle: half the thread angle, 30 the ISO
      // profile, 45 one whose every flank prints without support
      // (docs/modeling/holes-and-threads.md#flank-angle). A table thread is
      // the standard's 30 and shows none.
      // Out of range is the feature's error, which names the range.
      ExprDim(state, feature, index, commit, "Flank angle", th->flankDeg,
              threads::kMinFlankDeg);
    }
    {
      ExprDim(state, feature, index, commit, "Length", th->length, 0.0);
      if (th->length <= 0.0 && !th->length.Bound())
        ImGui::TextDisabled("full face");
    }
    // The class: the series' own classes for the side the face is on (the
    // overlay knows which once the face resolves), or none.
    if (const auto spec = threads::Lookup(th->designation)) {
      const bool external = !th->overlay.valid || th->overlay.external;
      const auto& classes = threads::Classes(spec->series, external);
      LeftLabel("Class");
      if (ImGui::BeginCombo("###ThreadClass", th->threadClass.empty()
                                                  ? "(none)"
                                                  : th->threadClass.c_str())) {
        if (ImGui::Selectable("(none)", th->threadClass.empty())) {
          nlohmann::json before = DocumentIO::FeatureToJson(*th);
          th->threadClass.clear();
          CommitDiscrete(state, feature, before, index, commit);
        }
        for (const std::string& c : classes) {
          if (ImGui::Selectable(c.c_str(), th->threadClass == c)) {
            nlohmann::json before = DocumentIO::FeatureToJson(*th);
            th->threadClass = c;
            CommitDiscrete(state, feature, before, index, commit);
          }
        }
        ImGui::EndCombo();
      }
    }
    {
      // Modelled cuts the real helical groove (slow on a long thread, which
      // is why cosmetic stays the default); the hand is the helix's.
      nlohmann::json before = DocumentIO::FeatureToJson(*th);
      if (ImGui::Checkbox("Modeled", &th->modeled))
        CommitDiscrete(state, feature, before, index, commit);
      const char* hands[] = {"Right", "Left"};
      int hand = th->rightHanded ? 0 : 1;
      if (LabeledCombo("Hand", &hand, hands, 2)) {
        th->rightHanded = hand == 0;
        CommitDiscrete(state, feature, before, index, commit);
      }
    }
    PickSlotRow(state, feature, PickSlot::ThreadFace,
                th->face.name.empty() ? "" : th->face.name);
    // On a printed part: what the print wants this thread modelled at, the
    // same report add_feature returns
    // (docs/tolerances/README.md#printed-parts).
    if (state.document != nullptr)
      if (const auto r = PrintedThreadFor(*state.document, *th)) {
        ImGui::TextWrapped("%s", r->Sentence().c_str());
        for (const std::string& n : r->notes)
          ImGui::TextDisabled("%s", n.c_str());
      }
  } else if (auto* rb = dynamic_cast<RibFeature*>(&feature)) {
    ExprDim(state, feature, index, commit, "Thickness", rb->thickness);
    HandleEdit(state, feature, ImGui::Checkbox("Flip", &rb->flipDirection),
               index, commit);
    PickSlotRow(state, feature, PickSlot::RibBody,
                rb->bodyId == 0 ? "(nearest)"
                                : BodyRefLabel(state, rb->bodyId));
  } else if (auto* bf = dynamic_cast<BaseFlangeFeature*>(&feature)) {
    // No thickness row: a blank is cut from ONE sheet, so the gauge belongs
    // to the document and not to this feature. The Sheet Metal panel is where
    // it is changed.
    HandleEdit(state, feature, ImGui::Checkbox("Other side", &bf->reversed),
               index, commit);
  } else if (auto* ef = dynamic_cast<EdgeFlangeFeature*>(&feature)) {
    ExprDim(state, feature, index, commit, "Length", ef->length);
    const char* modes[] = {"Flat wall", "To outside mold line",
                           "To inside mold line"};
    int mode = std::to_underlying(ef->lengthMode);
    if (LabeledCombo("Length is", &mode, modes, 3)) {
      nlohmann::json before = DocumentIO::FeatureToJson(*ef);
      ef->lengthMode = static_cast<FlangeLengthMode>(mode);
      CommitDiscrete(state, feature, before, index, commit);
    }
    ExprDim(state, feature, index, commit, "Angle", ef->angleDeg);
    // 0 means "the document's", which is itself the material's minimum — so
    // the field shows what it will USE rather than a bare zero.
    ExprDim(state, feature, index, commit, "Radius", ef->radius);
    const char* positions[] = {"Material inside", "Material outside",
                               "Bend outside"};
    int pos = std::to_underlying(ef->position);
    if (LabeledCombo("Position", &pos, positions, 3)) {
      nlohmann::json before = DocumentIO::FeatureToJson(*ef);
      ef->position = static_cast<FlangePosition>(pos);
      CommitDiscrete(state, feature, before, index, commit);
    }
    HandleEdit(state, feature,
               ImGui::Checkbox("Close corners", &ef->closedCorners), index,
               commit);
    ExprDim(state, feature, index, commit, "Inset start", ef->offsetStart);
    ExprDim(state, feature, index, commit, "Inset end", ef->offsetEnd);
    PickSlotRow(
        state, feature, PickSlot::EdgeFlangeEdges,
        ef->edges.empty() ? "" : std::to_string(ef->edges.size()) + " picked");
    RefListRows(state, feature, index, commit, ef->edges);
  } else if (auto* nc = dynamic_cast<NormalCutFeature*>(&feature)) {
    DrawFeatureRefCombo(state, feature, "Profile", &nc->sketchId, index, commit,
                        /*allowNone=*/false, AcceptClosedSketch);
    ImGui::TextDisabled(nc->bodyId == 0 ? "Cuts the body it lands on"
                                        : "Cuts the named body");
  } else if (auto* cr = dynamic_cast<CornerReliefFeature*>(&feature)) {
    PickSlotRow(state, feature, PickSlot::CornerReliefBody,
                BodyRefLabel(state, cr->bodyId));
    const char* styles[] = {"Circular", "Rectangular"};
    int style = std::to_underlying(cr->style);
    if (LabeledCombo("Shape", &style, styles, 2)) {
      nlohmann::json before = DocumentIO::FeatureToJson(*cr);
      cr->style = static_cast<CornerReliefStyle>(style);
      CommitDiscrete(state, feature, before, index, commit);
    }
    // 0 is "from the bend": radius plus thickness, what clears both bends.
    ExprDim(state, feature, index, commit, "Size", cr->size);
  } else if (auto* hm = dynamic_cast<HemFeature*>(&feature)) {
    ExprDim(state, feature, index, commit, "Return", hm->length);
    const char* kinds[] = {"Closed", "Open"};
    int kind = std::to_underlying(hm->kind);
    if (LabeledCombo("Kind", &kind, kinds, 2)) {
      nlohmann::json before = DocumentIO::FeatureToJson(*hm);
      hm->kind = static_cast<HemKind>(kind);
      CommitDiscrete(state, feature, before, index, commit);
    }
    if (hm->kind == HemKind::Open)
      ExprDim(state, feature, index, commit, "Gap", hm->gap);
    HandleEdit(state, feature,
               ImGui::Checkbox("Outside the edge", &hm->outside), index,
               commit);
    // Where the hem stops short of each end of the edge: a hem running the
    // whole length of a pan's wall fuses to the wall beside it.
    ExprDim(state, feature, index, commit, "Inset start", hm->offsetStart);
    ExprDim(state, feature, index, commit, "Inset end", hm->offsetEnd);
    PickSlotRow(
        state, feature, PickSlot::HemEdges,
        hm->edges.empty() ? "" : std::to_string(hm->edges.size()) + " picked");
    RefListRows(state, feature, index, commit, hm->edges);
  } else if (auto* jg = dynamic_cast<JogFeature*>(&feature)) {
    // The line is not a pick in the viewport: it is the sketch drawn on the
    // panel, and the combo offers only sketches that hold exactly one.
    DrawFeatureRefCombo(state, feature, "Line", &jg->sketchId, index, commit,
                        /*allowNone=*/false, AcceptJogLine);
    ExprDim(state, feature, index, commit, "Height", jg->height);
    ExprDim(state, feature, index, commit, "Angle", jg->angleDeg);
    HandleEdit(state, feature, ImGui::Checkbox("Other side", &jg->flip), index,
               commit);
  } else if (auto* fo = dynamic_cast<FoldFeature*>(&feature)) {
    // The line, as a jog's: a sketch holding one line, drawn on the panel.
    DrawFeatureRefCombo(state, feature, "Line", &fo->sketchId, index, commit,
                        /*allowNone=*/false, AcceptJogLine);
    ExprDim(state, feature, index, commit, "Angle", fo->angleDeg);
    ExprDim(state, feature, index, commit, "Radius", fo->radius);
    // Unset, the radius is the stock's: say which number that is and where
    // it came from, as the Sheet Metal panel labels it.
    if (fo->radius.value <= 0.0 && fo->effectiveRadius > 0.0)
      ImGui::TextDisabled("Radius %.3g mm, from the %s", fo->effectiveRadius,
                          fo->radiusSource == "rules" ? "sheet-metal rules"
                                                      : "material's minimum");
    const char* positions[] = {"Line on the crease", "Line at bend start",
                               "Line at bend end"};
    int pos = std::to_underlying(fo->position);
    if (LabeledCombo("Position", &pos, positions, 3)) {
      nlohmann::json before = DocumentIO::FeatureToJson(*fo);
      fo->position = static_cast<sheet::FoldPosition>(pos);
      CommitDiscrete(state, feature, before, index, commit);
    }
    // Which side turns. Resolved once from the sheet; this swaps it, as a
    // click on the other side of the line in the viewport does.
    bool other = fo->side == FoldSide::Right;
    if (ImGui::Checkbox("Other side###fold_other_side", &other)) {
      nlohmann::json before = DocumentIO::FeatureToJson(*fo);
      fo->side = other ? FoldSide::Right : FoldSide::Left;
      CommitDiscrete(state, feature, before, index, commit);
    }
    bool away = fo->reverse;
    if (ImGui::Checkbox("Fold away###fold_away", &away)) {
      nlohmann::json before = DocumentIO::FeatureToJson(*fo);
      fo->reverse = away;
      CommitDiscrete(state, feature, before, index, commit);
    }
    if (!fo->zones.empty())
      ImGui::TextDisabled("%zu bend%s, each taking %.3g mm of flat sheet",
                          fo->zones.size(), fo->zones.size() == 1 ? "" : "s",
                          fo->allowance);
  } else if (auto* uf = dynamic_cast<UnfoldFeature*>(&feature)) {
    PickSlotRow(state, feature, PickSlot::UnfoldBody,
                BodyRefLabel(state, uf->bodyId));
    ImGui::TextDisabled(uf->bendFeatures.empty() ? "Every bend of the body"
                                                 : "The bends of %zu flange(s)",
                        uf->bendFeatures.size());
  } else if (auto* rf = dynamic_cast<RefoldFeature*>(&feature)) {
    // Which Unfold it closes is not a pick: it is the one still open, and a
    // Refold naming any other would fold up underneath a newer flat.
    const Feature* target = state.document->FindFeatureById(rf->unfoldId);
    ImGui::TextUnformatted(target != nullptr
                               ? ("Folds back: " + target->GetName()).c_str()
                               : "No open Unfold to fold back");
  } else if (auto* fp = dynamic_cast<FlatPatternFeature*>(&feature)) {
    PickSlotRow(state, feature, PickSlot::FlatPatternBody,
                BodyRefLabel(state, fp->bodyId));
  } else if (auto* sh = dynamic_cast<ShellFeature*>(&feature)) {
    ExprDim(state, feature, index, commit, "Thickness", sh->thickness);
    // As a blend's: the committed Shell's editor says why it is broken and
    // offers the wall that fits.
    if (commit && sh->GetFitHint() && !sh->ErrorAfterEarlierFailure()) {
      ImGui::PushTextWrapPos(0.0f);
      ImGui::TextColored(ImVec4(0.90f, 0.40f, 0.40f, 1.0f),
                         ICON_FA_TRIANGLE_EXCLAMATION " %s",
                         sh->GetError().c_str());
      ImGui::PopTextWrapPos();
      DrawFitButton(state, feature, index, commit);
    }
    PickSlotRow(state, feature, PickSlot::ShellBody,
                BodyRefLabel(state, sh->bodyId));
    PickSlotRow(state, feature, PickSlot::ShellOpenFaces,
                sh->openFaces.empty()
                    ? ""
                    : std::to_string(sh->openFaces.size()) + " picked");
    RefListRows(state, feature, index, commit, sh->openFaces);
  } else if (auto* sp = dynamic_cast<SplitFeature*>(&feature)) {
    const char* knives[] = {"Plane", "Face of the body"};
    int knife = std::to_underlying(sp->knife);
    if (LabeledCombo("Knife", &knife, knives, 2)) {
      nlohmann::json before = DocumentIO::FeatureToJson(*sp);
      sp->knife = static_cast<SplitKnifeKind>(knife);
      CommitDiscrete(state, feature, before, index, commit);
    }
    PickSlotRow(state, feature, PickSlot::SplitBody,
                BodyRefLabel(state, sp->bodyId));
    if (sp->knife == SplitKnifeKind::Plane) {
      PlaneRefCombo(state, feature, sp->datumId, sp->basePlane, index, commit,
                    [&] { RecenterSplitOffset(state, *sp); });
      ExprDim(state, feature, index, commit, "Offset", sp->offset);
    } else {
      PickSlotRow(state, feature, PickSlot::SplitKnifeFace,
                  sp->face.name.empty() ? "" : sp->face.name);
    }
  } else if (auto* rf = dynamic_cast<RefineFeature*>(&feature)) {
    PickSlotRow(state, feature, PickSlot::RefineBody,
                BodyRefLabel(state, rf->bodyId));
  } else if (auto* fil = dynamic_cast<FilletFeature*>(&feature)) {
    const char* ops[] = {"Fillet", "Chamfer"};
    int op = std::to_underlying(fil->op);
    if (LabeledCombo("Operation", &op, ops, 2)) {
      nlohmann::json before = DocumentIO::FeatureToJson(*fil);
      fil->op = static_cast<EdgeBlendOp>(op);
      CommitDiscrete(state, feature, before, index, commit);
    }
    ExprDim(state, feature, index, commit,
            fil->op == EdgeBlendOp::Chamfer ? "Distance" : "Radius",
            fil->radius);
    // A size the scan under the model gave the first edge says so, as a
    // Fold's radius names the rules it came from.
    if (const std::string note = ScanSeedNote(state, *fil); !note.empty())
      ImGui::TextDisabled("%s", note.c_str());
    // The committed feature's editor says why it is broken and offers the
    // size that fits; the tool window draws both under its own error line.
    if (commit && fil->GetFitHint() && !fil->ErrorAfterEarlierFailure()) {
      ImGui::PushTextWrapPos(0.0f);
      ImGui::TextColored(ImVec4(0.90f, 0.40f, 0.40f, 1.0f),
                         ICON_FA_TRIANGLE_EXCLAMATION " %s",
                         fil->GetError().c_str());
      ImGui::PopTextWrapPos();
      DrawFitButton(state, feature, index, commit);
    }

    // The edge collection as a regular multi slot (U7 — was EdgePickState).
    PickSlotRow(state, feature, PickSlot::BlendEdges,
                fil->edges.empty()
                    ? ""
                    : std::to_string(fil->edges.size()) + " picked");
    RefListRows(state, feature, index, commit, fil->edges);
  }
  // Every other feature whose size does not build (a Draft's angle, an
  // Offset Face's distance, a taper, a Rib's thickness, a flange's radius
  // or length, a Jog's height): the committed editor says why and offers
  // the size that builds, as a blend's and a Shell's do above their picks.
  if (commit && feature.GetFitHint() && !feature.ErrorAfterEarlierFailure() &&
      dynamic_cast<FilletFeature*>(&feature) == nullptr &&
      dynamic_cast<ShellFeature*>(&feature) == nullptr) {
    ImGui::PushTextWrapPos(0.0f);
    ImGui::TextColored(ImVec4(0.90f, 0.40f, 0.40f, 1.0f),
                       ICON_FA_TRIANGLE_EXCLAMATION " %s",
                       feature.GetError().c_str());
    ImGui::PopTextWrapPos();
    DrawFitButton(state, feature, index, commit);
  }
}

std::string ScanSeedNote(const AppState& state, const Feature& feature) {
  const AppState::ScanSeed& seed = state.scanSeed;
  if (seed.featureId == 0 || seed.featureId != feature.GetId() ||
      state.pendingFeatureId != feature.GetId())
    return {};
  if (const auto* fil = dynamic_cast<const FilletFeature*>(&feature)) {
    if (!seed.designation.empty() || !fil->radius.expr.empty() ||
        fil->radius.value != seed.size)
      return {};
    return fil->op == EdgeBlendOp::Chamfer ? "From the scan's chamfer"
                                           : "From the scan's round";
  }
  if (const auto* th = dynamic_cast<const ThreadFeature*>(&feature)) {
    if (seed.designation.empty() || seed.designation != th->designation ||
        seed.pitch != th->pitch.value || seed.rightHanded != th->rightHanded)
      return {};
    return "Size, pitch and hand from the scan";
  }
  return {};
}

bool DrawFitButton(AppState& state, Feature& feature, size_t index,
                   bool commit) {
  // The field the hint is about (Feature::FitField): a blend's radius, a
  // Shell's thickness, a Draft's angle -- no list of feature types here.
  const auto& hint = feature.GetFitHint();
  if (!hint || !hint->fitsMm || !state.document)
    return false;
  ExprValue* field = feature.FitField(hint->param);
  if (field == nullptr || field->Bound())
    return false;
  char label[64];
  std::snprintf(label, sizeof(label), "Use %s%s###tw_fit",
                fit::Mm(*hint->fitsMm).c_str(),
                hint->unit == "deg" ? "\u00b0" : " mm");
  if (!ImGui::Button(label))
    return false;
  const nlohmann::json before = DocumentIO::FeatureToJson(feature);
  *field = *hint->fitsMm;
  CommitDiscrete(state, feature, before, index, commit);
  return true;
}

bool ApplyRepickHint(AppState& state, Feature& feature, size_t index,
                     bool commit) {
  if (!state.document || !feature.GetRepickHint())
    return false;
  const RepickHint hint = *feature.GetRepickHint();
  const nlohmann::json before = DocumentIO::FeatureToJson(feature);
  if (!ApplyRepick(feature, hint))
    return false;
  CommitDiscrete(state, feature, before, index, commit);
  return true;
}

const FrameComboRefusal& LastFrameComboRefusal() { return s_frameComboRefusal; }

} // namespace ui
