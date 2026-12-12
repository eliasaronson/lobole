// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/FastenerTool.h"

#include "cad/CADKernel.h"
#include "cad/CADMeshConverter.h"
#include "core/Document.h"
#include "core/features/FastenerFeature.h"
#include "core/parts/FastenerProfile.h"
#include "render/MeshRenderer.h"
#include "ui/AssemblyActions.h"
#include "ui/FeatureEditor.h"  // PickSlot, kFastenerToolSlot
#include "ui/PreviewFeature.h" // BeginToolWindowFrame

#include "imgui.h"

#include <glm/gtc/matrix_transform.hpp>

namespace ui {

namespace {

// The standards this verb offers, from the profile table rather than a list
// of its own: screws whose head stands proud of the surface.
//
// Countersunk screws are not offered here. `FitFastenerToHole` accepts one
// only on a countersunk hole with the countersink's rim picked, and refuses it
// by name on a plain bore, where the head would end up inside solid material;
// that path is reached through the fit_fastener RPC
// (docs/modeling/holes-and-threads.md#hole). A nut and a washer are not here
// either: they do not pass through a hole, they are the far side of one,
// which is what the checkboxes below are.
std::vector<const parts::Profile*> OfferedStandards() {
  std::vector<const parts::Profile*> out;
  for (const parts::Profile& p : parts::AllProfiles())
    // An inch screw is fitted through fit_fastener (its nut is ASME
    // B18.2.2, docs/parts/README.md#inch-joints); the tool's nut and washer
    // toggles place the metric ones, so it does not offer one.
    if (p.kind == parts::Kind::Screw && !p.lengthOverHead && !p.inch)
      out.push_back(&p);
  return out;
}

FastenerRequest RequestOf(const AppState::FastenerTool& tool, bool dryRun) {
  FastenerRequest r;
  r.standard = tool.standard;
  r.nut = tool.nut;
  r.washerUnderHead = tool.washerUnderHead;
  r.washerUnderNut = tool.washerUnderNut;
  if (tool.throughMode)
    r.size = tool.size;
  r.dryRun = dryRun;
  r.farEnd = RimPick{tool.farOccurrence, tool.farElement};
  return r;
}

ThroughPick ThroughPickOf(const AppState::FastenerTool& tool) {
  ThroughPick p;
  p.occurrence = tool.throughOccurrence;
  p.innerPath = tool.throughInner;
  p.atMm = tool.throughPoint;
  p.holes = tool.drillMissing ? "drill" : "require";
  p.fit = tool.drillMissing ? tool.fit : std::string(); // sizes what it drills
  return p;
}

void ClearPatternOffer(AppState::FastenerTool& tool) {
  tool.patternOccurrence = 0;
  tool.patternInner.clear();
  tool.patternFeature = 0;
  tool.patternName.clear();
  tool.patternHoles = 0;
  tool.patternOk = false;
  tool.patternWhy.clear();
  tool.patternPlan.clear();
}

// Fill the pattern (docs/assemblies/README.md#fasteners-in-a-pattern): when
// the hole picked stands on a HolePattern with a Hole on it, the whole
// pattern dry-run, so the window can offer it and the ghost stand in every
// hole. Without a far end only: a far end is one axis's.
void RefreshPatternOffer(AppState& state) {
  AppState::FastenerTool& tool = state.fastenerTool;
  ClearPatternOffer(tool);
  if (!tool.rimElement.IsSet() || tool.farElement.IsSet())
    return;
  const std::optional<PatternPick> pick =
      PatternOfRim(state, RimPick{tool.rimOccurrence, tool.rimElement});
  if (!pick)
    return;
  tool.patternOccurrence = pick->occurrence;
  tool.patternInner = pick->innerPath;
  tool.patternFeature = pick->featureId;
  FastenerRequest r = RequestOf(tool, /*dryRun=*/true);
  r.farEnd = {};
  const PatternFastenerFit fit = FitFastenersToPattern(state, *pick, r);
  tool.patternName = fit.label;
  tool.patternHoles = static_cast<int>(fit.fits.size());
  tool.patternOk = fit.ok;
  tool.patternWhy = fit.why;
  for (const FastenerFit& f : fit.fits)
    tool.patternPlan.insert(tool.patternPlan.end(), f.plan.begin(),
                            f.plan.end());
}

} // namespace

void ArmFastenerRim(AppState& state) {
  state.slotPick = {kFastenerToolSlot, static_cast<int>(PickSlot::FastenerRim),
                    SelectionKindBit(SelectionItem::Kind::Edge),
                    /*multi=*/false,
                    "Pick the rim of the hole — the circular edge the head "
                    "sits against"};
}

void ArmFastenerFarEnd(AppState& state) {
  state.slotPick = {
      kFastenerToolSlot, static_cast<int>(PickSlot::FastenerFarEnd),
      SelectionKindBit(SelectionItem::Kind::Edge),
      /*multi=*/false,
      "Pick the rim where the joint ENDS — the far face the nut or the last "
      "thread bears on"};
}

void ArmFastenerPoint(AppState& state) {
  state.slotPick = {kFastenerToolSlot,
                    static_cast<int>(PickSlot::FastenerThroughPoint),
                    SelectionKindBit(SelectionItem::Kind::Face),
                    /*multi=*/false,
                    "Click a face where the bolt head bears — traverses and "
                    "drills the stack"};
}

void OpenFastenerTool(AppState& state) {
  state.fastenerTool = AppState::FastenerTool{};
  state.fastenerTool.open = true;
  // Opens ARMED: the pick is the whole verb, so asking for it immediately is
  // the honest first move rather than a window that waits to be understood.
  ArmFastenerRim(state);
}

void CloseFastenerTool(AppState& state) {
  state.fastenerTool.open = false;
  state.fastenerTool.plan.clear(); // SyncFastenerGhost drops the instances
  state.fastenerTool.throughLayers.clear();
  ClearPatternOffer(state.fastenerTool);
  if (state.slotPick.featureId == kFastenerToolSlot)
    state.slotPick = {};
}

namespace {
// The size a `through` joint starts at, from the parts it clamps: the
// largest of the offered sizes no thicker than the thinnest layer (a screw
// about as thick as the thinnest plate is the usual proportion), and the
// smallest when every layer is thinner. The stack is read with the smallest
// size, whose probe fits any bore.
std::string DerivedThroughSize(AppState& state,
                               const AppState::FastenerTool& tool) {
  static constexpr std::pair<const char*, double> kSizes[] = {
      {"M3", 3.0}, {"M4", 4.0},   {"M5", 5.0},  {"M6", 6.0},
      {"M8", 8.0}, {"M10", 10.0}, {"M12", 12.0}};
  AppState::FastenerTool probe = tool;
  probe.size = kSizes[0].first;
  const FastenerFit fit = FitFastenerThrough(state, ThroughPickOf(probe),
                                             RequestOf(probe, /*dryRun=*/true));
  double thinnest = 0.0;
  for (const auto& l : fit.layers)
    if (l.thicknessMm > 0.0 && (thinnest == 0.0 || l.thicknessMm < thinnest))
      thinnest = l.thicknessMm;
  const char* best = kSizes[0].first;
  for (const auto& [name, nominal] : kSizes)
    if (nominal <= thinnest + 1e-6)
      best = name;
  return best;
}
} // namespace

void RefreshFastenerFit(AppState& state) {
  AppState::FastenerTool& tool = state.fastenerTool;
  tool.ok = false;
  tool.summary.clear();
  tool.why.clear();
  tool.plan.clear();
  tool.throughLayers.clear();
  ClearPatternOffer(tool);
  if (tool.throughMode) {
    if (!tool.hasThroughPoint || tool.throughOccurrence == 0)
      return;
    if (tool.sizeDerived)
      tool.size = DerivedThroughSize(state, tool);
    const FastenerFit fit = FitFastenerThrough(
        state, ThroughPickOf(tool), RequestOf(tool, /*dryRun=*/true));
    tool.ok = fit.ok;
    tool.summary = fit.summary;
    tool.why = fit.why;
    tool.plan = fit.plan;
    tool.throughLayers = fit.layers;
    return;
  }
  if (!tool.rimElement.IsSet())
    return;
  const FastenerFit fit =
      FitFastenerToHole(state, RimPick{tool.rimOccurrence, tool.rimElement},
                        RequestOf(tool, /*dryRun=*/true));
  tool.ok = fit.ok;
  tool.summary = fit.summary;
  tool.why = fit.why;
  tool.plan = fit.plan;
  RefreshPatternOffer(state);
}

void FastenerRimPicked(AppState& state, const SelectionItem& item) {
  if (state.slotPick.slot == static_cast<int>(PickSlot::FastenerThroughPoint)) {
    if (item.kind != SelectionItem::Kind::Face || item.id == 0) {
      state.slotPick.miss =
          "that is not a face of a placed part — click a face where the bolt "
          "head sits";
      return;
    }
    state.fastenerTool.throughOccurrence = item.id;
    state.fastenerTool.throughInner = item.innerPath;
    state.fastenerTool.throughPoint = state.slotPick.hitPoint;
    state.fastenerTool.hasThroughPoint = true;
    state.slotPick = {};
    RefreshFastenerFit(state);
    return;
  }
  const bool farEnd =
      state.slotPick.slot == static_cast<int>(PickSlot::FastenerFarEnd);
  if (item.kind != SelectionItem::Kind::Edge || !item.element.IsSet()) {
    // The pipeline only offers what the slot asked for, so this is a
    // belt-and-braces case; say why rather than swallowing the click (U10).
    state.slotPick.miss =
        farEnd ? "that is not a circular edge — pick the rim where the joint "
                 "ends, on the far face"
               : "that is not a circular edge — pick the rim of the hole, the "
                 "edge the head sits against";
    return;
  }
  if (farEnd) {
    state.fastenerTool.farOccurrence = item.id;
    state.fastenerTool.farElement = item.element;
  } else {
    state.fastenerTool.rimOccurrence = item.id;
    state.fastenerTool.rimElement = item.element;
  }
  state.slotPick = {}; // filled; the window now offers Place
  // A far end that is not on this hole's axis, or is on the head's side of
  // it, is REFUSED by the fit and the refusal lands in `why` — where the
  // window already shows it. Storing the pick and letting the derivation
  // judge it beats a second copy of the geometry test here.
  RefreshFastenerFit(state);
}

namespace {

// What the ghost is currently drawing, as a string. Compared rather than
// diffed: four parts is not worth a smarter reconciliation, and a key that
// covers every input means no drift is possible.
std::string
GhostKey(const std::vector<PlannedPart>& plan,
         const std::vector<FastenerFit::ThroughLayerResult>& layers) {
  std::string key;
  for (const PlannedPart& p : plan) {
    key += p.standard + "/" + p.size + "/" + std::to_string(p.length) + "@";
    key += std::to_string(p.position.x) + "," + std::to_string(p.position.y) +
           "," + std::to_string(p.position.z) + ";";
    key += std::to_string(p.orientation.w) + "," +
           std::to_string(p.orientation.x) + "," +
           std::to_string(p.orientation.y) + "," +
           std::to_string(p.orientation.z) + "|";
  }
  for (const auto& l : layers) {
    if (l.status != "drill" || l.ghostLength <= 0.0 || l.diameterMm <= 0.0)
      continue;
    key += "H:" + std::to_string(l.diameterMm) + "/" +
           std::to_string(l.ghostLength) + "@" +
           std::to_string(l.ghostOrigin.x) + "," +
           std::to_string(l.ghostOrigin.y) + "," +
           std::to_string(l.ghostOrigin.z) + ";";
  }
  return key;
}

void ClearFastenerGhost(AppState& state) {
  if (state.meshRenderer)
    for (const uint32_t id : state.gpu.fastenerGhostInstances)
      state.meshRenderer->RemoveInstance(id);
  state.gpu.fastenerGhostInstances.clear();
  state.gpu.fastenerGhostKey.clear();
}

} // namespace

void SyncFastenerGhost(AppState& state) {
  const AppState::FastenerTool& tool = state.fastenerTool;
  // The joint about to be placed -- in every hole of the pattern when the
  // pick stands on one that can be filled (Fill the pattern).
  const std::vector<PlannedPart>& plan =
      tool.patternOk ? tool.patternPlan : tool.plan;
  const bool wanted = tool.open && (tool.ok || tool.patternOk) &&
                      !plan.empty() && state.meshRenderer;
  if (!wanted) {
    if (!state.gpu.fastenerGhostInstances.empty())
      ClearFastenerGhost(state);
    return;
  }
  const std::string key = GhostKey(
      plan, tool.throughMode ? tool.throughLayers
                             : std::vector<FastenerFit::ThroughLayerResult>{});
  if (key == state.gpu.fastenerGhostKey)
    return; // nothing moved; the every-frame path does nothing, as designed
  ClearFastenerGhost(state);

  // The same probe AddFastener uses to let the table refuse before a tab
  // exists: build the feature in a scratch document and read its body.
  // Distinctly BLUE, like the topology shape-guide ghost, rather than the
  // grey-blue a steel screw nearly is. Looked at against a white plate the
  // near-neutral tint read as washed-out geometry rather than as a preview,
  // which is the one thing a preview must not do.
  const glm::vec3 kGhostTint(0.35f, 0.62f, 1.0f);
  for (const PlannedPart& part : plan) {
    Document scratch;
    scratch.AddFeature(std::make_unique<FastenerFeature>(
        "", part.standard, part.size, part.length));
    if (scratch.GetBodies().empty())
      continue; // the fit already reported why; a ghost does not re-refuse
    const CADShape::Mesh mesh =
        scratch.GetBodies().front().shape.GenerateMesh();
    if (mesh.vertices.empty())
      continue;
    const uint32_t asset = state.meshRenderer->CreateAsset(
        CADMeshConverter::ConvertCADMeshToVertices(mesh), mesh.indices);
    if (asset == 0)
      continue;
    const glm::mat4 xf(glm::translate(glm::dmat4(1.0), part.position) *
                       glm::mat4_cast(part.orientation));
    const uint32_t id = state.meshRenderer->AddInstance(asset, xf);
    state.meshRenderer->SetInstanceColor(id, kGhostTint);
    state.meshRenderer->SetInstanceGhost(id, 0.55f); // after colour: sets alpha
    state.gpu.fastenerGhostInstances.push_back(id);
  }
  if (tool.throughMode) {
    const glm::vec3 kHoleTint(1.0f, 0.55f, 0.2f);
    for (const auto& l : tool.throughLayers) {
      if (l.status != "drill" || l.ghostLength <= 0.0 || l.diameterMm <= 0.0 ||
          glm::length(l.ghostAxis) < 1e-9)
        continue;
      const CADShape cyl = CADKernel::Instance().CreateCylinder(
          l.ghostOrigin, glm::normalize(l.ghostAxis), l.diameterMm * 0.5,
          l.ghostLength);
      if (!cyl.IsValid())
        continue;
      const CADShape::Mesh mesh = cyl.GenerateMesh();
      if (mesh.vertices.empty())
        continue;
      const uint32_t asset = state.meshRenderer->CreateAsset(
          CADMeshConverter::ConvertCADMeshToVertices(mesh), mesh.indices);
      if (asset == 0)
        continue;
      const uint32_t id =
          state.meshRenderer->AddInstance(asset, glm::mat4(1.0f));
      state.meshRenderer->SetInstanceColor(id, kHoleTint);
      state.meshRenderer->SetInstanceGhost(id, 0.45f);
      state.gpu.fastenerGhostInstances.push_back(id);
    }
  }
  state.gpu.fastenerGhostKey = key;
}

void DrawFastenerToolWindow(AppState& state) {
  BeginToolWindowFrame(state, "Fastener");
  AppState::FastenerTool& tool = state.fastenerTool;

  if (state.assembly == nullptr) {
    ImGui::TextWrapped(
        "A fastener is a bought part placed in an ASSEMBLY. Switch to an "
        "assembly tab and pick the rim of the hole it passes through.");
    if (ImGui::Button("Close###fastener_done_notab"))
      CloseFastenerTool(state);
    ImGui::End();
    return;
  }

  const bool armedRim =
      state.slotPick.featureId == kFastenerToolSlot &&
      state.slotPick.slot == static_cast<int>(PickSlot::FastenerRim);
  const bool armedPoint =
      state.slotPick.featureId == kFastenerToolSlot &&
      state.slotPick.slot == static_cast<int>(PickSlot::FastenerThroughPoint);
  const bool armedFar =
      state.slotPick.featureId == kFastenerToolSlot &&
      state.slotPick.slot == static_cast<int>(PickSlot::FastenerFarEnd);
  const bool havePick =
      tool.throughMode ? tool.hasThroughPoint : tool.rimElement.IsSet();

  ImGui::BeginDisabled(!tool.throughMode);
  if (ImGui::Button("From a rim###fastener_mode_rim")) {
    tool.throughMode = false;
    tool.hasThroughPoint = false;
    tool.throughOccurrence = 0;
    tool.throughLayers.clear();
    tool.farElement = {};
    tool.farOccurrence = 0;
    ArmFastenerRim(state);
    RefreshFastenerFit(state);
  }
  ImGui::EndDisabled();
  ImGui::SameLine();
  ImGui::BeginDisabled(tool.throughMode);
  if (ImGui::Button("Through a point###fastener_mode_through")) {
    tool.throughMode = true;
    tool.rimElement = {};
    tool.rimOccurrence = 0;
    tool.farElement = {};
    tool.farOccurrence = 0;
    ClearPatternOffer(tool);
    ArmFastenerPoint(state);
    RefreshFastenerFit(state);
  }
  ImGui::EndDisabled();
  ImGui::Separator();

  if (tool.throughMode) {
    ImGui::TextDisabled("Point");
    if (ImGui::Button(havePick ? "Re-pick point###fastener_pick_point"
                               : "Pick point###fastener_pick_point"))
      ArmFastenerPoint(state);
    ImGui::SameLine();
    if (armedPoint)
      ImGui::TextDisabled("click a face…");
    else if (havePick)
      ImGui::Text("occ %llu (%.1f, %.1f, %.1f)",
                  static_cast<unsigned long long>(tool.throughOccurrence),
                  tool.throughPoint.x, tool.throughPoint.y,
                  tool.throughPoint.z);
    else
      ImGui::TextDisabled("nothing picked");
  } else {
    ImGui::TextDisabled("Hole");
    if (ImGui::Button(havePick ? "Re-pick rim###fastener_pick"
                               : "Pick rim###fastener_pick"))
      ArmFastenerRim(state);
    ImGui::SameLine();
    if (armedRim)
      ImGui::TextDisabled("click a hole's rim…");
    else if (havePick)
      ImGui::Text("occurrence %llu",
                  static_cast<unsigned long long>(tool.rimOccurrence));
    else
      ImGui::TextDisabled("nothing picked");
  }

  // The optional SECOND pick, offered only once there is an axis for it to
  // mean something on. One pick derives — that is the verb — and this is for
  // the case the derivation cannot see: an axis that carries on past the
  // joint into material the fastener was never meant to span, which is what
  // an alternator's bolt circle running into a cast rib looks like
  // (docs/parts/README.md). Not shown before the rim, because a control that
  // cannot do anything yet is the defect this suite exists to catch (U10).
  if (havePick) {
    if (ImGui::Button(tool.farElement.IsSet() ? "Re-pick far end###fastener_far"
                                              : "Pick far end###fastener_far"))
      ArmFastenerFarEnd(state);
    ImGui::SameLine();
    if (armedFar) {
      ImGui::TextDisabled("click the rim it ends at…");
    } else if (tool.farElement.IsSet()) {
      ImGui::Text("ends at occurrence %llu",
                  static_cast<unsigned long long>(tool.farOccurrence));
      ImGui::SameLine();
      if (ImGui::Button("Clear###fastener_far_clear")) {
        tool.farElement = {};
        tool.farOccurrence = 0;
        RefreshFastenerFit(state);
      }
    } else {
      ImGui::TextDisabled("ends where the axis does");
    }
  }

  ImGui::Separator();
  ImGui::TextDisabled("Screw");
  // BUTTONS, not a combo: an ImGui combo gathers with an empty label, so a
  // test (or an agent) cannot address the choice at all — which cost a round
  // in the CAM work-origin work. One stable id per standard.
  bool changed = false;
  if (tool.throughMode) {
    ImGui::TextDisabled("Size");
    for (const char* sz : {"M3", "M4", "M5", "M6", "M8", "M10", "M12"}) {
      if (std::string(sz) != "M3")
        ImGui::SameLine();
      const bool active = tool.size == sz;
      ImGui::BeginDisabled(active);
      const std::string bid = std::string(sz) + "###fastener_size_" + sz;
      if (ImGui::Button(bid.c_str())) {
        tool.size = sz;
        tool.sizeDerived = false;
        changed = true;
      }
      ImGui::EndDisabled();
    }
  }
  const std::vector<const parts::Profile*> standards = OfferedStandards();
  for (const parts::Profile* profile : standards) {
    const parts::Profile& p = *profile;
    const bool active = tool.standard == p.name;
    ImGui::BeginDisabled(active);
    // The DESIGNATION and what it is, on one full-width row each. Four
    // buttons reading ISO 4762 / ISO 14579 / ISO 4017 / ISO 7380 said nothing
    // about the only thing the choice decides — reported from use — and the
    // words were already in the profile table, reachable only by hovering.
    const std::string id = p.designation + ":  " + parts::ShortDescription(p) +
                           "###fastener_std_" + p.name;
    if (ImGui::Button(id.c_str(), ImVec2(-FLT_MIN, 0.0f))) {
      tool.standard = p.name;
      changed = true;
    }
    ImGui::EndDisabled();
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
      ImGui::SetTooltip("%s", p.what.c_str());
  }

  ImGui::Separator();
  ImGui::TextDisabled("Joint");
  if (tool.throughMode) {
    changed |= ImGui::Checkbox("Drill missing holes###fastener_drill",
                               &tool.drillMissing);
    if (tool.drillMissing) {
      ImGui::TextDisabled("Fit");
      for (const char* f : {"close", "normal", "loose"}) {
        if (std::string(f) != "close")
          ImGui::SameLine();
        const bool active = tool.fit == f;
        ImGui::BeginDisabled(active);
        const std::string fid = std::string(f) + "###fastener_fit_" + f;
        if (ImGui::Button(fid.c_str())) {
          tool.fit = f;
          changed = true;
        }
        ImGui::EndDisabled();
      }
    }
  }
  changed |= ImGui::Checkbox("Washer under head###fastener_washer_head",
                             &tool.washerUnderHead);
  bool wantNut = !tool.nut.empty();
  if (ImGui::Checkbox("Nut on the far side###fastener_nut", &wantNut)) {
    tool.nut = wantNut ? "iso4032" : "";
    if (!wantNut)
      tool.washerUnderNut = false;
    changed = true;
  }
  ImGui::BeginDisabled(!wantNut);
  changed |= ImGui::Checkbox("Washer under nut###fastener_washer_nut",
                             &tool.washerUnderNut);
  ImGui::EndDisabled();

  ImGui::Separator();
  // The decomposition, before the commit. This line is the product: a gap
  // that should not be there, or a plate that is not the one you thought,
  // shows up HERE rather than afterwards in a bill of materials.
  if (changed)
    RefreshFastenerFit(state);
  if (!havePick) {
    ImGui::TextDisabled(
        tool.throughMode
            ? "Click a face where the bolt head bears; the stack and holes "
              "follow from it."
            : "Pick the rim of a hole; the size and length follow from it.");
  } else if (tool.ok) {
    ImGui::TextWrapped("%s", tool.summary.c_str());
  } else {
    ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.95f, 0.75f, 0.25f, 1.0f));
    ImGui::TextWrapped("%s", tool.why.c_str());
    ImGui::PopStyleColor();
  }
  if (tool.throughMode && !tool.throughLayers.empty()) {
    for (const auto& l : tool.throughLayers) {
      if (l.status == "drill")
        ImGui::Text("  %s: drill %.4g mm (%s%s)", l.part.c_str(), l.diameterMm,
                    l.fit.c_str(), l.passes > 1 ? ", twice" : "");
      else if (l.status == "has_hole")
        ImGui::Text("  %s: has hole (%.4g mm)", l.part.c_str(), l.diameterMm);
      else
        ImGui::TextColored(ImVec4(0.95f, 0.75f, 0.25f, 1.0f), "  %s: %s",
                           l.part.c_str(), l.reason.c_str());
    }
  }
  if (!state.slotPick.miss.empty()) {
    ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.95f, 0.75f, 0.25f, 1.0f));
    ImGui::TextWrapped("%s", state.slotPick.miss.c_str());
    ImGui::PopStyleColor();
  }
  if (tool.patternFeature != 0) {
    if (tool.patternOk) {
      ImGui::TextWrapped("The hole is one of %s: Fill the pattern puts this "
                         "joint in each of its %d holes.",
                         tool.patternName.c_str(), tool.patternHoles);
    } else {
      ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.95f, 0.75f, 0.25f, 1.0f));
      ImGui::TextWrapped("Fill the pattern: %s", tool.patternWhy.c_str());
      ImGui::PopStyleColor();
    }
  }

  ImGui::Separator();
  ImGui::BeginDisabled(!tool.ok);
  if (ImGui::Button("Place###fastener_place")) {
    const FastenerFit fit =
        tool.throughMode
            ? FitFastenerThrough(state, ThroughPickOf(tool),
                                 RequestOf(tool, /*dryRun=*/false))
            : FitFastenerToHole(state,
                                RimPick{tool.rimOccurrence, tool.rimElement},
                                RequestOf(tool, /*dryRun=*/false));
    if (fit.ok) {
      tool.placed++;
      tool.joined += static_cast<int>(fit.mates.size());
      // Straight back to picking. A flange of eight bolts is eight clicks,
      // not eight trips to the toolbar — and the options carry over, because
      // the next hole in a pattern takes the same screw.
      tool.rimElement = {};
      tool.rimOccurrence = 0;
      tool.hasThroughPoint = false;
      tool.throughOccurrence = 0;
      tool.throughInner.clear();
      tool.throughLayers.clear();
      // The far end goes with the rim it belonged to: it names an element on
      // a specific axis, and carrying it to the next hole would truncate a
      // joint against a face that is nowhere near it.
      tool.farElement = {};
      tool.farOccurrence = 0;
      tool.summary.clear();
      tool.ok = false;
      tool.plan.clear();
      ClearPatternOffer(tool);
      if (tool.throughMode)
        ArmFastenerPoint(state);
      else
        ArmFastenerRim(state);
    } else {
      tool.ok = false;
      tool.why = fit.why;
    }
  }
  ImGui::EndDisabled();
  // Fill the pattern: offered when the hole picked stands on a hole
  // pattern, its ghost already in every hole. Disabled saying why when one
  // hole refuses (U10).
  if (tool.patternFeature != 0) {
    ImGui::SameLine();
    ImGui::BeginDisabled(!tool.patternOk);
    const std::string label = "Fill the pattern (" +
                              std::to_string(tool.patternHoles) +
                              ")###fastener_fill_pattern";
    if (ImGui::Button(label.c_str())) {
      FastenerRequest r = RequestOf(tool, /*dryRun=*/false);
      r.farEnd = {};
      const PatternFastenerFit fit = FitFastenersToPattern(
          state,
          PatternPick{tool.patternOccurrence, tool.patternInner,
                      tool.patternFeature},
          r);
      if (fit.ok) {
        tool.placed += static_cast<int>(fit.fits.size());
        for (const FastenerFit& f : fit.fits)
          tool.joined += static_cast<int>(f.mates.size());
        tool.rimElement = {};
        tool.rimOccurrence = 0;
        tool.farElement = {};
        tool.farOccurrence = 0;
        tool.summary.clear();
        tool.ok = false;
        tool.plan.clear();
        ClearPatternOffer(tool);
        ArmFastenerRim(state);
      } else {
        tool.patternOk = false;
        tool.patternWhy = fit.why;
      }
    }
    ImGui::EndDisabled();
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
      ImGui::SetTooltip("%s", tool.patternOk
                                  ? ("A joint in every hole of " +
                                     tool.patternName + ", one undo step")
                                        .c_str()
                                  : tool.patternWhy.c_str());
  }
  ImGui::SameLine();
  if (ImGui::Button("Close###fastener_done"))
    CloseFastenerTool(state);
  if (tool.placed > 0) {
    ImGui::SameLine();
    // Say the JOINT happened, in the tool's own window. A mate that only
    // shows up if you think to look at the Mates list is a mate nobody knows
    // was made — the same "report it where you did it" rule the mutating
    // RPCs follow.
    if (tool.joined > 0)
      ImGui::TextDisabled("%d placed, %d joined", tool.placed, tool.joined);
    else
      ImGui::TextDisabled("%d placed", tool.placed);
  }

  ImGui::End();
}

} // namespace ui
