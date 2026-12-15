// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/AttachTool.h"

#include "core/AssemblySolve.h"
#include "core/InputHash.h"
#include "core/Measure.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"   // FlattenActiveAssembly, SelectOccurrence
#include "ui/FeatureEditor.h"     // PickSlot, kAttachToolSlot
#include "ui/FlexibleActions.h"   // AttachOccurrence, AttachRefusal
#include "ui/OccurrencePanel.h"   // OccurrenceLabel
#include "ui/PreviewFeature.h"    // BeginToolWindowFrame
#include "ui/SelectionPipeline.h" // SelectedOccurrenceIds

#include "imgui.h"

namespace ui {

namespace {

std::string Named(const AppState& state, uint64_t id) {
  if (!state.assembly || id == 0)
    return {};
  return "'" + OccurrenceLabel(state, *state.assembly, id) + "'";
}

void Disarm(AppState& state) {
  if (state.slotPick.featureId == kAttachToolSlot)
    state.slotPick = {};
}

// Arms the one pick the session still needs: the rider, then what it rides
// on -- a click on that part, or, seated on two faces, the faces themselves
// (the first names the part). Nothing armed once every pick is in: Attach
// (or Enter) is what is left.
void Arm(AppState& state) {
  const AttachSession& s = AttachSessionOf(state);
  const auto arm = [&](PickSlot slot, SelectionItem::Kind kind,
                       std::string prompt) {
    const std::string miss =
        state.slotPick.featureId == kAttachToolSlot ? state.slotPick.miss : "";
    state.slotPick = {kAttachToolSlot, static_cast<int>(slot),
                      SelectionKindBit(kind), /*multi=*/false,
                      std::move(prompt)};
    state.slotPick.miss = miss;
  };
  if (s.rider == 0) {
    arm(PickSlot::AttachRider, SelectionItem::Kind::Occurrence,
        "Click the part to attach");
  } else if (s.mode != AttachSeatMode::Faces) {
    if (s.parent == 0)
      arm(PickSlot::AttachParent, SelectionItem::Kind::Occurrence,
          "Click the part " + Named(state, s.rider) + " rides on");
    else
      Disarm(state);
  } else if (!s.face.IsSet()) {
    arm(PickSlot::AttachSeatFace, SelectionItem::Kind::Face,
        s.axis.IsSet() ? "Click the flat face it bears on"
                       : "Click the flat face it bears on and the round face "
                         "centring it, on the part it rides on");
  } else if (!s.axis.IsSet()) {
    arm(PickSlot::AttachSeatAxis, SelectionItem::Kind::Face,
        "Click the hole or shaft (a round face) centring it");
  } else {
    Disarm(state);
  }
}

// What a picked face is: "plane", "cylinder", "cone", ... ("" when it does
// not resolve), read off the placed part it was clicked on.
std::string FaceShape(AppState& state, const SelectionItem& item) {
  for (const assembly::FlatInstance& inst : FlattenActiveAssembly(state)) {
    if (inst.rootOccurrenceId != item.id || inst.innerIds != item.innerPath ||
        inst.part == nullptr)
      continue;
    if (const auto el = Measure::Describe(inst.part->GetBodies(), item.element))
      return el->shape;
  }
  return {};
}

// A picked face in words, as the window names it: "flat face of 'Plate'".
std::string FaceWords(const AppState& state, const std::string& shape,
                      uint64_t occ) {
  const char* what = shape == "plane"      ? "flat face"
                     : shape == "cylinder" ? "round face"
                     : shape == "cone"     ? "conical face"
                                           : "face";
  return std::string(what) + " of " + Named(state, occ);
}

// The seat as picked, or null in a mode that names none.
const AttachSeat* SeatOf(const AttachSession& s, AttachSeat& storage) {
  if (s.mode != AttachSeatMode::Faces)
    return nullptr;
  storage.face = s.face;
  storage.axis = s.axis;
  storage.innerPath = s.innerPath;
  return &storage;
}

// What is still to pick, in words, or "".
std::string Missing(const AttachSession& s) {
  if (s.rider == 0)
    return "Pick the part to attach.";
  if (s.mode == AttachSeatMode::Faces) {
    if (!s.face.IsSet() && !s.axis.IsSet())
      return "Pick the flat face it bears on and the round face centring "
             "it, on the part it rides on.";
    if (!s.face.IsSet())
      return "Pick the flat face it bears on.";
    if (!s.axis.IsSet())
      return "Pick the round face (a hole or a shaft) centring it.";
    return {};
  }
  if (s.parent == 0)
    return "Pick the part it rides on.";
  return {};
}

// AttachOccurrence's answer for the picks as they stand, asked again only
// when they or the assembly change.
void Recheck(AppState& state) {
  AttachSession& s = AttachSessionOf(state);
  inputhash::Hasher h;
  h.U64(s.rider);
  h.U64(s.parent);
  h.U64(static_cast<uint64_t>(s.mode));
  h.U64(s.face.featureId);
  h.Str(s.face.name);
  h.U64(s.axis.featureId);
  h.Str(s.axis.name);
  for (uint64_t id : s.innerPath)
    h.U64(id);
  h.U64(state.assembly ? state.assembly->Version() : 0);
  if (h.Digest() == s.checkedKey)
    return;
  s.checkedKey = h.Digest();
  s.why.clear();
  if (!state.assembly || !Missing(s).empty())
    return;
  AttachSeat seat;
  s.why = AttachRefusal(state, s.rider, s.parent, SeatOf(s, seat),
                        s.mode == AttachSeatMode::Hole, AttachWording::Gui);
}

void RefusalText(const std::string& text) {
  ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.95f, 0.5f, 0.4f, 1.0f));
  ImGui::TextWrapped("%s", text.c_str());
  ImGui::PopStyleColor();
}

} // namespace

AttachSession& AttachSessionOf(AppState& state) {
  if (!state.attachSession)
    state.attachSession = std::make_shared<AttachSession>();
  return *state.attachSession;
}

bool AttachToolOpen(const AppState& state) {
  return state.attachSession && state.attachSession->open &&
         state.assembly != nullptr &&
         state.attachSession->assembly == state.assembly.get();
}

void OpenAttachTool(AppState& state, uint64_t rider) {
  if (!state.assembly)
    return;
  AttachSession& s = AttachSessionOf(state);
  s = AttachSession{};
  s.open = true;
  s.assembly = state.assembly.get();
  // The editor shares the one tool window; the session takes it.
  state.asmEditOccurrence = 0;
  if (state.slotPick.featureId != kAttachToolSlot)
    state.slotPick = {};
  if (rider != 0) {
    s.rider = rider;
  } else {
    // Select-first: the first selected occurrence rides, a second is what
    // it rides on.
    const std::vector<uint64_t> picked = SelectedOccurrenceIds(state);
    if (!picked.empty())
      s.rider = picked.front();
    if (picked.size() >= 2)
      s.parent = picked[1];
  }
  if (s.rider != 0 && state.assembly->FindById(s.rider) == nullptr)
    s.rider = 0;
  if (s.rider != 0)
    SelectOccurrence(state, s.rider); // lit while its parent is picked
  Arm(state);
}

void CloseAttachTool(AppState& state) {
  if (state.attachSession)
    state.attachSession->open = false;
  Disarm(state);
}

bool AttachToolWantsOccurrence(const AppState& state) {
  return AttachToolOpen(state) && state.slotPick.featureId == kAttachToolSlot &&
         (state.slotPick.slot == static_cast<int>(PickSlot::AttachRider) ||
          state.slotPick.slot == static_cast<int>(PickSlot::AttachParent));
}

void AttachToolPicked(AppState& state, const SelectionItem& item) {
  if (!AttachToolOpen(state))
    return;
  AttachSession& s = AttachSessionOf(state);
  const int slot = state.slotPick.slot;
  if (slot == static_cast<int>(PickSlot::AttachRider) ||
      slot == static_cast<int>(PickSlot::AttachParent)) {
    if (item.kind != SelectionItem::Kind::Occurrence || item.id == 0) {
      state.slotPick.miss = "that is not a part -- click a part";
      return;
    }
    if (slot == static_cast<int>(PickSlot::AttachRider)) {
      if (item.id == s.parent) {
        state.slotPick.miss = "that is the part it would ride on -- click "
                              "the part to attach";
        return;
      }
      s.rider = item.id;
      SelectOccurrence(state, s.rider);
    } else {
      if (item.id == s.rider) {
        state.slotPick.miss = "that is " + Named(state, s.rider) +
                              ", the part being attached -- click the part "
                              "it rides on";
        return;
      }
      s.parent = item.id;
    }
    state.slotPick.miss.clear();
    Arm(state);
    return;
  }
  // One of the seat's two faces, in either order: the face says which.
  if (item.kind != SelectionItem::Kind::Face || item.id == 0 ||
      !item.element.IsSet()) {
    state.slotPick.miss = "that is not a face of a part -- click a face of "
                          "the part it rides on";
    return;
  }
  if (item.id == s.rider) {
    state.slotPick.miss = "that face is on " + Named(state, s.rider) +
                          ", the part being attached -- click a face of the "
                          "part it rides on";
    return;
  }
  const std::string shape = FaceShape(state, item);
  const bool flat = shape == "plane";
  const bool round = shape == "cylinder" || shape == "cone";
  if (!flat && !round) {
    state.slotPick.miss =
        "that face is " + (shape.empty() ? std::string("not one") : shape) +
        " -- pick the flat face it bears on, or the hole or shaft (a "
        "cylinder or a cone) centring it";
    return;
  }
  if (item.id != s.parent || item.innerPath != s.innerPath) {
    // A face on another part: that part is the parent now, and a face
    // picked on the last one is not part of its seat.
    s.parent = item.id;
    s.innerPath = item.innerPath;
    s.face = {};
    s.axis = {};
    s.faceWords.clear();
    s.axisWords.clear();
  }
  (flat ? s.face : s.axis) = item.element;
  (flat ? s.faceWords : s.axisWords) = FaceWords(state, shape, item.id);
  state.slotPick.miss.clear();
  Arm(state);
}

void SetAttachSeatMode(AppState& state, AttachSeatMode mode) {
  AttachSession& s = AttachSessionOf(state);
  if (s.mode == mode)
    return;
  s.mode = mode;
  if (mode != AttachSeatMode::Faces) {
    s.face = {};
    s.axis = {};
    s.innerPath.clear();
  }
  if (state.slotPick.featureId == kAttachToolSlot)
    state.slotPick.miss.clear();
  Arm(state);
}

bool ApplyAttachTool(AppState& state) {
  if (!AttachToolOpen(state))
    return false;
  AttachSession& s = AttachSessionOf(state);
  if (const std::string m = Missing(s); !m.empty()) {
    s.why = m;
    return false;
  }
  AttachSeat seat;
  std::string why;
  if (!AttachOccurrence(state, s.rider, s.parent, SeatOf(s, seat),
                        s.mode == AttachSeatMode::Hole, &why,
                        AttachWording::Gui)) {
    s.why = why;
    return false;
  }
  const uint64_t rider = s.rider;
  CloseAttachTool(state);
  SelectOccurrence(state, rider);
  return true;
}

void DrawAttachToolWindow(AppState& state) {
  if (!AttachToolOpen(state)) {
    CloseAttachTool(state);
    return;
  }
  AttachSession& s = AttachSessionOf(state);
  const AssemblyDocument& a = *state.assembly;
  if (s.rider != 0 && a.FindById(s.rider) == nullptr)
    s.rider = 0; // undone or deleted under the session
  if (s.parent != 0 && a.FindById(s.parent) == nullptr) {
    s.parent = 0;
    s.face = s.axis = {};
  }
  if (!state.slotPick.Active())
    Arm(state); // re-arms a pick a click elsewhere let go of
  BeginToolWindowFrame(state, "Attach");
  ImGui::TextDisabled("It rides on its parent where it stands: it moves "
                      "with it, and no mate solves it.");
  const bool armed = state.slotPick.featureId == kAttachToolSlot;
  const auto pickRow = [&](const char* label, const std::string& value,
                           PickSlot slot, const char* id,
                           const std::string& tip = {}) {
    const bool live = armed && state.slotPick.slot == static_cast<int>(slot);
    ImGui::TextUnformatted(label);
    ImGui::SameLine();
    if (live)
      ImGui::TextColored(ImVec4(0.45f, 0.75f, 1.0f, 1.0f), "%s",
                         value.empty() ? "(click it)" : value.c_str());
    else
      ImGui::TextUnformatted(value.empty() ? "-" : value.c_str());
    if (!tip.empty() && ImGui::IsItemHovered())
      ImGui::SetTooltip("%s", tip.c_str());
    ImGui::SameLine();
    return ImGui::SmallButton(id);
  };
  if (pickRow("Attach", Named(state, s.rider), PickSlot::AttachRider,
              "Pick###attach_pick_rider")) {
    s.rider = 0;
    Arm(state);
  }
  if (const Occurrence* r = a.FindById(s.rider); r && r->attachedTo != 0)
    ImGui::TextDisabled("(it rides on %s now)",
                        Named(state, r->attachedTo).c_str());
  if (pickRow("to", Named(state, s.parent), PickSlot::AttachParent,
              "Pick###attach_pick_parent")) {
    s.parent = 0;
    s.face = s.axis = {};
    s.innerPath.clear();
    if (s.mode == AttachSeatMode::Faces)
      SetAttachSeatMode(state, AttachSeatMode::Stands);
    Arm(state);
  }

  ImGui::Separator();
  ImGui::TextUnformatted("Seat");
  int mode = static_cast<int>(s.mode);
  bool modeChanged = false;
  modeChanged |=
      ImGui::RadioButton("Where it stands###attach_mode_stands", &mode, 0);
  if (ImGui::IsItemHovered())
    ImGui::SetTooltip("Its offset kept in the parent's frame: it follows the "
                      "part, not a hole in it.");
  modeChanged |=
      ImGui::RadioButton("On two faces###attach_mode_faces", &mode, 1);
  if (ImGui::IsItemHovered())
    ImGui::SetTooltip("Seated on a flat face of the parent and the round "
                      "face centring it: it follows them when the part "
                      "changes.");
  modeChanged |=
      ImGui::RadioButton("On the hole under it###attach_mode_hole", &mode, 2);
  if (ImGui::IsItemHovered())
    ImGui::SetTooltip("Seated on the hole it stands in, found as a placed "
                      "fastener's is.");
  if (modeChanged)
    SetAttachSeatMode(state, static_cast<AttachSeatMode>(mode));
  if (s.mode == AttachSeatMode::Faces) {
    // In words; the element's name, which the RPC takes, on hover.
    const auto named = [](const ElementRef& ref, const std::string& words) {
      return ref.IsSet() ? (words.empty() ? ref.name : words) : std::string();
    };
    if (pickRow("  Bears on", named(s.face, s.faceWords),
                PickSlot::AttachSeatFace, "Pick###attach_pick_face",
                s.face.name)) {
      s.face = {};
      s.faceWords.clear();
      Arm(state);
    }
    if (pickRow("  Centred by", named(s.axis, s.axisWords),
                PickSlot::AttachSeatAxis, "Pick###attach_pick_axis",
                s.axis.name)) {
      s.axis = {};
      s.axisWords.clear();
      Arm(state);
    }
  }

  Recheck(state);
  ImGui::Separator();
  if (armed && !state.slotPick.prompt.empty())
    ImGui::TextDisabled("%s", state.slotPick.prompt.c_str());
  if (armed && !state.slotPick.miss.empty()) {
    ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.95f, 0.75f, 0.25f, 1.0f));
    ImGui::TextWrapped("%s", state.slotPick.miss.c_str());
    ImGui::PopStyleColor();
  }
  const std::string missing = Missing(s);
  if (!missing.empty() && !armed)
    ImGui::TextDisabled("%s", missing.c_str());
  if (missing.empty() && !s.why.empty())
    RefusalText(s.why);
  const bool offered = missing.empty() && s.why.empty();
  ImGui::BeginDisabled(!offered);
  bool apply = ImGui::Button("Attach###attach_apply");
  ImGui::EndDisabled();
  if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled) && !offered)
    ImGui::SetTooltip("%s", missing.empty() ? s.why.c_str() : missing.c_str());
  ImGui::SameLine();
  const bool cancel = ImGui::Button("Cancel###attach_cancel");
  apply = apply || (offered && !ImGui::GetIO().WantTextInput &&
                    (ImGui::IsKeyPressed(ImGuiKey_Enter, false) ||
                     ImGui::IsKeyPressed(ImGuiKey_KeypadEnter, false)));
  ImGui::End();
  if (cancel)
    CloseAttachTool(state);
  else if (apply)
    (void)ApplyAttachTool(state);
}

} // namespace ui
