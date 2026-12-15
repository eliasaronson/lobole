// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/AssemblyCutTool.h"

#include "core/AssemblySolve.h"
#include "core/InputHash.h"
#include "core/io/Serialization.h"
#include "ui/AppActionsInternal.h" // LineVertex
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/AssemblyCutActions.h"
#include "ui/ExprInput.h"
#include "ui/FeatureEditor.h"  // PickSlot, kAssemblyCutToolSlot
#include "ui/PreviewFeature.h" // BeginToolWindowFrame

#include "imgui.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>

namespace ui {

namespace {

void Arm(AppState& state) {
  const AssemblyCutSession& s = AssemblyCutSessionOf(state);
  state.slotPick = {kAssemblyCutToolSlot,
                    static_cast<int>(PickSlot::AssemblyCutFace),
                    SelectionKindBit(SelectionItem::Kind::Face),
                    /*multi=*/true,
                    s.placed ? "Click a face to move the cut there"
                             : "Click a face of a part to cut there"};
}

std::string OccName(const AssemblyDocument& a, uint64_t id) {
  const Occurrence* o = a.FindById(id);
  return o == nullptr || o->name.empty() ? "occurrence " + std::to_string(id)
                                         : o->name;
}

// The size a new cut is given until one is typed: a tenth of the smallest
// extent of the part clicked (docs/ui/tool-sessions.md#defaults-and-refusals).
double DerivedSize(AppState& state, uint64_t occ,
                   const std::vector<uint64_t>& innerPath) {
  double least = std::numeric_limits<double>::infinity();
  for (const assembly::FlatInstance& inst : FlattenActiveAssembly(state)) {
    if (inst.rootOccurrenceId != occ || inst.innerIds != innerPath ||
        inst.part == nullptr)
      continue;
    for (const Body& b : inst.part->GetBodies()) {
      if (b.reference || !b.shape.IsValid())
        continue;
      glm::dvec3 lo, hi;
      b.shape.GetBoundingBox(lo, hi, /*tight=*/true);
      const glm::dvec3 d = hi - lo;
      least = std::min({least, d.x, d.y, d.z});
    }
  }
  return std::isfinite(least) && least > 0.0 ? 0.1 * least : 0.0;
}

void Refresh(AppState& state) {
  AssemblyCutSession& s = AssemblyCutSessionOf(state);
  if (!s.placed) {
    s.loops.clear();
    s.previewError.clear();
    s.previewKey = 0;
    return;
  }
  const AssemblyCut cut = AssemblyCutFromTool(state);
  inputhash::Hasher h;
  h.Str(DocumentIO::AssemblyCutToJson(cut).dump());
  h.U64(state.assembly->Version());
  h.U64(s.editing);
  if (h.Digest() == s.previewKey)
    return;
  s.previewKey = h.Digest();
  // The outline, on the face, in the assembly's frame.
  s.loops.clear();
  for (const opening::Loop& l : assemblycut::LoopsOf(cut)) {
    std::vector<glm::dvec3> pts;
    if (l.circle) {
      constexpr int kSegments = 48;
      for (int i = 0; i < kSegments; i++) {
        const double a = 2.0 * std::numbers::pi * i / kSegments;
        pts.push_back(s.plane.From(
            l.center + l.radius * glm::dvec2(std::cos(a), std::sin(a))));
      }
    } else {
      for (const glm::dvec2& q : l.points)
        pts.push_back(s.plane.From(q));
    }
    s.loops.push_back(std::move(pts));
  }
  s.previewError = AssemblyCutProblem(state, cut, s.editing);
}

} // namespace

AssemblyCutSession& AssemblyCutSessionOf(AppState& state) {
  if (!state.assemblyCutSession)
    state.assemblyCutSession = std::make_shared<AssemblyCutSession>();
  return *state.assemblyCutSession;
}

bool AssemblyCutToolOpen(const AppState& state) {
  return state.assemblyCutSession && state.assemblyCutSession->open;
}

void OpenAssemblyCutTool(AppState& state) {
  AssemblyCutSession& s = AssemblyCutSessionOf(state);
  s = AssemblyCutSession{};
  s.open = true;
  Arm(state);
}

void EditAssemblyCutInTool(AppState& state, uint64_t id) {
  if (!state.assembly)
    return;
  const AssemblyCut* c = state.assembly->FindCutById(id);
  if (c == nullptr)
    return;
  OpenAssemblyCutTool(state);
  AssemblyCutSession& s = AssemblyCutSessionOf(state);
  s.editing = id;
  s.kind = c->kind;
  s.on = c->on;
  s.plane = PlaneFromCutFrame(state, *c);
  s.placed = true;
  s.sizeTyped = true;
  if (c->kind == AssemblyCutKind::Hole) {
    s.diameterMm = c->holeDiameterMm;
    s.points = c->points;
  } else {
    // Its own outlines until a size is typed; the box round them reads as
    // its width and height.
    s.profile = c->profile;
    glm::dvec2 lo(1e300), hi(-1e300);
    for (const opening::Loop& l : c->profile) {
      if (l.circle) {
        lo = glm::min(lo, l.center - glm::dvec2(l.radius));
        hi = glm::max(hi, l.center + glm::dvec2(l.radius));
      }
      for (const glm::dvec2& q : l.points) {
        lo = glm::min(lo, q);
        hi = glm::max(hi, q);
      }
    }
    if (lo.x <= hi.x) {
      s.widthMm = hi.x - lo.x;
      s.heightMm = hi.y - lo.y;
    }
  }
  s.throughAll = c->throughAll;
  s.depthMm = c->depthMm;
  s.everyPart = c->targets.empty();
  s.targets = c->targets;
  Arm(state);
}

void CloseAssemblyCutTool(AppState& state) {
  if (state.assemblyCutSession) {
    state.assemblyCutSession->open = false;
    state.assemblyCutSession->loops.clear();
  }
  if (state.slotPick.featureId == kAssemblyCutToolSlot)
    state.slotPick = {};
}

void AssemblyCutToolPicked(AppState& state, const SelectionItem& item) {
  if (!state.assembly)
    return;
  if (item.kind != SelectionItem::Kind::Face || item.id == 0) {
    state.slotPick.miss = "that is not a face of a placed part -- click the "
                          "face the cut starts on";
    return;
  }
  AssemblyCutSession& s = AssemblyCutSessionOf(state);
  opening::Plane plane;
  std::string why;
  if (!CutPlaneOnFace(state, item.id, item.innerPath, state.slotPick.hitPoint,
                      plane, &why)) {
    state.slotPick.miss = why;
    return;
  }
  state.slotPick.miss.clear();
  s.on = item.id;
  s.plane = plane;
  s.placed = true;
  if (!s.sizeTyped) {
    const double d = DerivedSize(state, item.id, item.innerPath);
    s.diameterMm = d;
    s.widthMm = 2.0 * d;
    s.heightMm = d;
  }
  if (s.depthMm <= 0.0)
    s.depthMm = 10.0 * DerivedSize(state, item.id, item.innerPath);
  s.why.clear();
  s.status.clear();
  Arm(state);
}

AssemblyCut AssemblyCutFromTool(AppState& state) {
  const AssemblyCutSession& s = AssemblyCutSessionOf(state);
  AssemblyCut c;
  if (s.editing != 0 && state.assembly)
    if (const AssemblyCut* had = state.assembly->FindCutById(s.editing))
      c.name = had->name;
  c.kind = s.kind;
  c.on = s.on;
  c.plane = PlaneIntoCutFrame(state, s.on, s.plane);
  if (s.kind == AssemblyCutKind::Hole) {
    c.holeDiameterMm = s.diameterMm;
    c.points = s.points;
  } else if (!s.profile.empty()) {
    c.profile = s.profile;
  } else {
    opening::Loop l;
    const double w = 0.5 * s.widthMm, h = 0.5 * s.heightMm;
    l.points = {{-w, -h}, {w, -h}, {w, h}, {-w, h}};
    c.profile = {l};
  }
  c.throughAll = s.throughAll;
  c.depthMm = s.throughAll ? 0.0 : s.depthMm;
  if (!s.everyPart)
    c.targets = s.targets;
  return c;
}

bool ApplyAssemblyCutTool(AppState& state) {
  AssemblyCutSession& s = AssemblyCutSessionOf(state);
  if (!state.assembly) {
    s.why = "an assembly cut is made in an assembly: switch to its tab";
    return false;
  }
  if (!s.placed) {
    s.why = "click a face to put the cut there first";
    return false;
  }
  std::string why;
  AssemblyCut c = AssemblyCutFromTool(state);
  if (s.editing != 0) {
    if (!SetAssemblyCut(state, s.editing, std::move(c), &why)) {
      s.why = why;
      return false;
    }
    s.status = "changed";
  } else {
    const uint64_t id = AddAssemblyCut(state, std::move(c), &why);
    if (id == 0) {
      s.why = why;
      return false;
    }
    s.editing = id; // what Apply changes from here
    const AssemblyCut* added = state.assembly->FindCutById(id);
    s.status = "added " + (added ? added->name : std::string("it"));
  }
  s.why.clear();
  s.previewKey = 0;
  return true;
}

void AppendAssemblyCutOverlay(AppState& state,
                              std::vector<LineVertex3D>& lines) {
  if (!state.assembly || !AssemblyCutToolOpen(state))
    return;
  const AssemblyCutSession& s = *state.assemblyCutSession;
  const glm::vec3 color = s.previewError.empty()
                              ? glm::vec3(0.30f, 0.85f, 0.95f)
                              : glm::vec3(0.95f, 0.45f, 0.40f);
  for (const auto& loop : s.loops)
    for (size_t i = 0; i < loop.size(); i++) {
      lines.push_back(LineVertex(glm::vec3(loop[i]), color));
      lines.push_back(
          LineVertex(glm::vec3(loop[(i + 1) % loop.size()]), color));
    }
}

bool PushAssemblyCutFromGui(AppState& state, uint64_t id, bool allPlacements) {
  AssemblyCutSession& s = AssemblyCutSessionOf(state);
  const PushCutResult r =
      PushAssemblyCut(state, id, {}, allPlacements, PushCutWording::Gui);
  if (!r.ok) {
    s.pushRefused = id;
    s.pushWhy = r.why;
    s.pushPlacements = r.placementsRefusal;
    return false;
  }
  s.pushRefused = 0;
  s.pushWhy.clear();
  s.pushPlacements = false;
  if (s.open && s.editing == id) {
    if (r.cutRemoved)
      CloseAssemblyCutTool(state);
    else
      EditAssemblyCutInTool(state, id); // its targets, as they are now
  }
  return true;
}

void DrawAssemblyCutToolWindow(AppState& state) {
  BeginToolWindowFrame(state, "Cut");
  AssemblyCutSession& s = AssemblyCutSessionOf(state);
  if (state.assembly == nullptr) {
    ImGui::TextWrapped("An assembly cut goes through the parts an ASSEMBLY "
                       "places. Switch to an assembly tab.");
    if (ImGui::Button("Close###asmcut_done_notab"))
      CloseAssemblyCutTool(state);
    ImGui::End();
    return;
  }
  const AssemblyDocument& a = *state.assembly;
  ImGui::TextDisabled("Cut through the parts where they stand; each part "
                      "stays as designed.");
  const char* kinds[] = {"Hole", "Rectangle"};
  int kind = s.kind == AssemblyCutKind::Hole ? 0 : 1;
  ImGui::SetNextItemWidth(160.0f);
  if (ImGui::Combo("Shape###asmcut_kind", &kind, kinds, 2))
    s.kind = kind == 0 ? AssemblyCutKind::Hole : AssemblyCutKind::Extrude;
  if (!s.placed)
    ImGui::TextDisabled("Click a face of a part: the cut starts there.");
  else
    ImGui::TextDisabled("On '%s' at (%.2f, %.2f, %.2f); click to move it",
                        OccName(a, s.on).c_str(), s.plane.origin.x,
                        s.plane.origin.y, s.plane.origin.z);
  ImGui::SetNextItemWidth(120.0f);
  if (s.kind == AssemblyCutKind::Hole) {
    if (ExprInputDouble(state, "Diameter (mm)###asmcut_dia", &s.diameterMm,
                        "%.2f"))
      s.sizeTyped = true;
  } else {
    if (ExprInputDouble(state, "Width (mm)###asmcut_w", &s.widthMm, "%.2f")) {
      s.sizeTyped = true;
      s.profile.clear(); // a rectangle of the size typed from here
    }
    ImGui::SetNextItemWidth(120.0f);
    if (ExprInputDouble(state, "Height (mm)###asmcut_h", &s.heightMm, "%.2f")) {
      s.sizeTyped = true;
      s.profile.clear();
    }
  }
  ImGui::Checkbox("Through all###asmcut_through", &s.throughAll);
  if (!s.throughAll) {
    ImGui::SetNextItemWidth(120.0f);
    (void)ExprInputDouble(state, "Depth (mm)###asmcut_depth", &s.depthMm,
                          "%.2f");
  }
  ImGui::Checkbox("Every part it passes through###asmcut_every", &s.everyPart);
  if (!s.everyPart) {
    for (size_t i = 0; i < s.targets.size(); i++) {
      ImGui::BulletText("%s", OccName(a, s.targets[i]).c_str());
      ImGui::SameLine();
      const std::string x = "x###asmcut_drop_" + std::to_string(i);
      if (ImGui::SmallButton(x.c_str())) {
        s.targets.erase(s.targets.begin() + static_cast<std::ptrdiff_t>(i));
        break;
      }
    }
    ImGui::SetNextItemWidth(-1.0f);
    if (ImGui::BeginCombo("###asmcut_add_target", "Add a part to cut")) {
      for (const Occurrence& o : a.GetOccurrences()) {
        if (std::find(s.targets.begin(), s.targets.end(), o.id) !=
            s.targets.end())
          continue;
        const std::string label =
            OccName(a, o.id) + "###asmcut_target_" + std::to_string(o.id);
        if (ImGui::Selectable(label.c_str()))
          s.targets.push_back(o.id);
      }
      ImGui::EndCombo();
    }
  }
  Refresh(state);
  ImGui::Separator();
  const auto warn = [](const std::string& text) {
    ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.95f, 0.75f, 0.25f, 1.0f));
    ImGui::TextWrapped("%s", text.c_str());
    ImGui::PopStyleColor();
  };
  if (s.placed && !s.previewError.empty())
    warn(s.previewError);
  if (!s.why.empty())
    warn(s.why);
  bool pushAll = false;
  if (s.editing != 0 && s.pushRefused == s.editing && !s.pushWhy.empty()) {
    warn(s.pushWhy);
    // The refusal names this button: the Model panel's cut row has it too.
    if (s.pushPlacements &&
        ImGui::SmallButton("Push into every placement###asmcut_push_all"))
      pushAll = true;
  }
  if (!state.slotPick.miss.empty() &&
      state.slotPick.featureId == kAssemblyCutToolSlot)
    warn(state.slotPick.miss);
  ImGui::BeginDisabled(!s.placed || !s.previewError.empty());
  if (ImGui::Button(s.editing != 0 ? "Apply###asmcut_add" : "Add###asmcut_add"))
    (void)ApplyAssemblyCutTool(state);
  ImGui::EndDisabled();
  if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled) &&
      !s.previewError.empty())
    ImGui::SetTooltip("%s", s.previewError.c_str());
  ImGui::SameLine();
  if (ImGui::Button("Close###asmcut_done"))
    CloseAssemblyCutTool(state);
  if (!s.status.empty())
    ImGui::TextDisabled("%s", s.status.c_str());
  ImGui::End();
  if (pushAll)
    (void)PushAssemblyCutFromGui(state, s.editing, true);
}

} // namespace ui
