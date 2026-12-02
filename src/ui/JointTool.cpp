// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/JointTool.h"

#include "core/io/Serialization.h" // JointKindToString
#include "ui/AssemblyActions.h"
#include "ui/FeatureEditor.h"  // PickSlot, kJointToolSlot
#include "ui/PreviewFeature.h" // BeginToolWindowFrame

#include "imgui.h"

#include <format>
#include <stdexcept>

namespace ui {

namespace {

assembly::AssemblyResolver Resolver(AppState& state) {
  return [&state](uint64_t id) -> const AssemblyDocument* {
    return AssemblyDocById(state, id);
  };
}

void Record(AppState& state, const attach::Report& rep) {
  state.floatingOccurrences.clear();
  for (const std::vector<size_t>& piece : rep.floating)
    for (size_t i : piece)
      state.floatingOccurrences[rep.roots[i]].push_back(rep.has.at(i).line);
  size_t floating = 0;
  for (const auto& piece : rep.floating)
    floating += piece.size();
  state.attachmentSummary =
      floating == 0
          ? std::format("all {} parts are held to the ground", rep.checked)
          : std::format("{} of {} parts are not held to the ground, in {} "
                        "piece{}",
                        floating, rep.checked, rep.floating.size(),
                        rep.floating.size() == 1 ? "" : "s");
  state.attachmentChecked = true;
  state.attachmentVersion = state.assembly ? state.assembly->Version() : 0;
}

const char* KindLabel(JointKind k) {
  switch (k) {
  case JointKind::Weld:
    return "Weld";
  case JointKind::Braze:
    return "Braze";
  case JointKind::Bond:
    return "Bond";
  case JointKind::Press:
    return "Press fit";
  case JointKind::Clamp:
    return "Clamp";
  case JointKind::Clip:
    return "Clip";
  }
  return "Weld";
}

Joint ToolJoint(const AppState& state) {
  Joint j;
  j.kind = state.jointTool.kind;
  j.name = KindLabel(j.kind);
  j.a = state.jointTool.a;
  j.b = state.jointTool.b;
  return j;
}

// The picked faces' gap, and why Add is refused when it is.
void Refresh(AppState& state) {
  AppState::JointTool& tool = state.jointTool;
  tool.gapMm.reset();
  tool.why.clear();
  if (!(tool.haveA && tool.haveB) || !state.assembly)
    return;
  const attach::FaceGap g =
      attach::JointGap(ToolJoint(state), FlattenActiveAssembly(state));
  tool.gapMm = g.mm;
  if (!g.mm)
    tool.why = g.why;
  else if (*g.mm > attach::kJointTouchMm)
    tool.why = std::format("the faces are {:.2f} mm apart; a joint holds "
                           "faces that touch (within {:.2f} mm). Move the "
                           "part onto the face, or pick the face it is on",
                           *g.mm, attach::kJointTouchMm);
}

} // namespace

attach::Report CheckActiveAttachment(AppState& state,
                                     const std::vector<attach::LeafRef>& ground,
                                     const std::vector<attach::LeafRef>& only) {
  if (!state.assembly)
    throw std::runtime_error("the active document is not an assembly");
  const attach::Report rep =
      attach::Check(*state.assembly, FlattenActiveAssembly(state),
                    Resolver(state), ground, only);
  Record(state, rep);
  return rep;
}

void RunAttachmentCheck(AppState& state) {
  try {
    (void)CheckActiveAttachment(state, {}, {});
  } catch (const std::exception& e) {
    state.floatingOccurrences.clear();
    state.attachmentSummary = e.what();
    state.attachmentChecked = true;
    state.attachmentVersion = state.assembly ? state.assembly->Version() : 0;
  }
}

bool AttachmentMarksCurrent(const AppState& state) {
  return state.attachmentChecked && state.assembly &&
         state.attachmentVersion == state.assembly->Version();
}

std::vector<std::vector<std::string>> ActiveWeldments(AppState& state) {
  std::vector<std::vector<std::string>> out;
  if (!state.assembly)
    return out;
  const std::vector<assembly::FlatInstance> leaves =
      FlattenActiveAssembly(state);
  for (const std::vector<size_t>& piece :
       attach::Weldments(*state.assembly, leaves, Resolver(state))) {
    std::vector<std::string> names;
    for (size_t i : piece)
      names.push_back(leaves[i].path);
    out.push_back(std::move(names));
  }
  return out;
}

void ArmJointFace(AppState& state, bool second) {
  state.slotPick = {
      kJointToolSlot,
      static_cast<int>(second ? PickSlot::JointFaceB : PickSlot::JointFaceA),
      SelectionKindBit(SelectionItem::Kind::Connector), /*multi=*/false,
      second ? "Pick the face it is joined to, on another part"
             : "Pick a face of the joint, on the first part"};
}

void OpenJointTool(AppState& state) {
  const JointKind kind = state.jointTool.kind; // the last kind stays chosen
  state.jointTool = AppState::JointTool{};
  state.jointTool.kind = kind;
  state.jointTool.open = true;
  ArmJointFace(state, /*second=*/false);
}

void CloseJointTool(AppState& state) {
  state.jointTool.open = false;
  if (state.slotPick.featureId == kJointToolSlot)
    state.slotPick = {};
}

void JointFacePicked(AppState& state, const SelectionItem& item) {
  AppState::JointTool& tool = state.jointTool;
  if (item.kind != SelectionItem::Kind::Connector || !item.element.IsSet()) {
    state.slotPick.miss = "that is not a named face — pick a face of a part";
    return;
  }
  const bool second =
      state.slotPick.slot == static_cast<int>(PickSlot::JointFaceB);
  Connector c;
  c.occurrenceId = item.id;
  c.innerPath = item.innerPath;
  c.anchor.face = item.element;
  const Connector& other = second ? tool.a : tool.b;
  if ((second ? tool.haveA : tool.haveB) &&
      other.occurrenceId == c.occurrenceId && other.innerPath == c.innerPath) {
    state.slotPick.miss = "both faces are on the same part — pick a face on "
                          "the part it is joined to";
    return;
  }
  (second ? tool.b : tool.a) = c;
  (second ? tool.haveB : tool.haveA) = true;
  state.slotPick = {};
  if (!second && !tool.haveB)
    ArmJointFace(state, /*second=*/true);
  Refresh(state);
}

bool AddJointFromTool(AppState& state) {
  AppState::JointTool& tool = state.jointTool;
  Refresh(state);
  if (!state.assembly || !(tool.haveA && tool.haveB) || !tool.why.empty())
    return false;
  SnapshotAssembly(state);
  state.assembly->AddJoint(ToolJoint(state));
  tool.added++;
  // Back to picking: a tab is welded along more than one face, and a frame
  // carries many tabs.
  const JointKind kind = tool.kind;
  const int added = tool.added;
  tool = AppState::JointTool{};
  tool.open = true;
  tool.kind = kind;
  tool.added = added;
  ArmJointFace(state, /*second=*/false);
  return true;
}

void DrawJointToolWindow(AppState& state) {
  BeginToolWindowFrame(state, "Joint");
  AppState::JointTool& tool = state.jointTool;
  if (state.assembly == nullptr) {
    ImGui::TextWrapped("A joint holds two parts of an ASSEMBLY together. "
                       "Switch to an assembly tab.");
    if (ImGui::Button("Close###joint_done_notab"))
      CloseJointTool(state);
    ImGui::End();
    return;
  }

  ImGui::TextDisabled("Kind");
  for (JointKind k : {JointKind::Weld, JointKind::Braze, JointKind::Bond,
                      JointKind::Press, JointKind::Clamp, JointKind::Clip}) {
    if (k != JointKind::Weld && k != JointKind::Press)
      ImGui::SameLine();
    const bool active = tool.kind == k;
    ImGui::BeginDisabled(active);
    const std::string id = std::string(KindLabel(k)) + "###joint_kind_" +
                           DocumentIO::JointKindToString(k);
    if (ImGui::Button(id.c_str()))
      tool.kind = k;
    ImGui::EndDisabled();
  }

  const bool armedA =
      state.slotPick.featureId == kJointToolSlot &&
      state.slotPick.slot == static_cast<int>(PickSlot::JointFaceA);
  const bool armedB =
      state.slotPick.featureId == kJointToolSlot &&
      state.slotPick.slot == static_cast<int>(PickSlot::JointFaceB);
  const auto side = [&](bool second) {
    const bool have = second ? tool.haveB : tool.haveA;
    const bool armed = second ? armedB : armedA;
    const Connector& c = second ? tool.b : tool.a;
    const char* label = second ? "Face B" : "Face A";
    ImGui::TextDisabled("%s", label);
    ImGui::SameLine();
    const std::string id = std::string(have ? "Re-pick" : "Pick") +
                           (second ? "###joint_pick_b" : "###joint_pick_a");
    if (ImGui::Button(id.c_str()))
      ArmJointFace(state, second);
    ImGui::SameLine();
    if (armed)
      ImGui::TextDisabled("click a face…");
    else if (have) {
      const Occurrence* o = state.assembly->FindById(c.occurrenceId);
      ImGui::Text("%s", o != nullptr ? o->name.c_str() : "?");
    } else
      ImGui::TextDisabled("nothing picked");
  };
  ImGui::Separator();
  side(false);
  side(true);

  ImGui::Separator();
  if (!(tool.haveA && tool.haveB)) {
    ImGui::TextDisabled("Pick a face on each part; a joint holds faces that "
                        "touch.");
  } else if (tool.why.empty()) {
    ImGui::Text("faces touch (%.3f mm)", tool.gapMm.value_or(0.0));
  } else {
    ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.95f, 0.75f, 0.25f, 1.0f));
    ImGui::TextWrapped("%s", tool.why.c_str());
    ImGui::PopStyleColor();
  }
  if (!state.slotPick.miss.empty()) {
    ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.95f, 0.75f, 0.25f, 1.0f));
    ImGui::TextWrapped("%s", state.slotPick.miss.c_str());
    ImGui::PopStyleColor();
  }

  ImGui::Separator();
  ImGui::BeginDisabled(!(tool.haveA && tool.haveB) || !tool.why.empty());
  if (ImGui::Button("Add###joint_add"))
    (void)AddJointFromTool(state);
  ImGui::EndDisabled();
  ImGui::SameLine();
  if (ImGui::Button("Close###joint_done"))
    CloseJointTool(state);
  if (tool.added > 0) {
    ImGui::SameLine();
    ImGui::TextDisabled("%d added", tool.added);
  }
  ImGui::End();
}

} // namespace ui
