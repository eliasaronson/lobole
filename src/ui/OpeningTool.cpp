// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/OpeningTool.h"

#include "core/AssemblySolve.h"
#include "core/InputHash.h"
#include "core/Opening.h"
#include "core/io/Serialization.h"
#include "ui/AppActionsInternal.h" // LineVertex
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/ExprInput.h"
#include "ui/FeatureEditor.h" // PickSlot, kOpeningToolSlot
#include "ui/OpeningActions.h"
#include "ui/PreviewFeature.h" // BeginToolWindowFrame
#include "ui/RouteActions.h"   // EditRoutesOffFrame
#include "ui/RouteTool.h"      // RouteSession::live

#include "imgui.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>

namespace ui {

namespace {

void Arm(AppState& state) {
  const OpeningSession& s = OpeningSessionOf(state);
  state.slotPick = {
      kOpeningToolSlot,
      static_cast<int>(s.panel == 0 ? PickSlot::OpeningPanel
                                    : PickSlot::OpeningThrough),
      SelectionKindBit(SelectionItem::Kind::Connector), /*multi=*/s.panel != 0,
      s.panel == 0 ? "Pick the panel to cut"
                   : "Pick a route or a part that passes through it"};
}

std::string OccName(const AssemblyDocument& a, uint64_t id) {
  const Occurrence* o = a.FindById(id);
  return o == nullptr      ? "occurrence " + std::to_string(id)
         : o->name.empty() ? "occurrence " + std::to_string(id)
                           : o->name;
}

std::string ThroughName(const AssemblyDocument& a, const OpeningThrough& t) {
  if (t.route != 0) {
    const Route* r = a.FindRouteById(t.route);
    return "route '" + (r ? r->name : std::to_string(t.route)) + "'";
  }
  return "'" + OccName(a, t.occurrenceId) + "'";
}

// The route whose own part an occurrence places, or 0.
uint64_t RouteOfOccurrence(const AssemblyDocument& a, uint64_t occ) {
  for (const Route& r : a.GetRoutes())
    if (r.occurrenceId == occ)
      return r.id;
  return 0;
}

// The gap a new opening is given until one is typed: a route's own
// clearance_mm, else a tenth of what passes across -- a run's diameter, a
// part's smallest extent (docs/ui/tool-sessions.md#defaults-and-refusals).
double DerivedClearance(AppState& state, const OpeningThrough& t) {
  const AssemblyDocument& a = *state.assembly;
  if (t.route != 0) {
    const Route* r = a.FindRouteById(t.route);
    if (r == nullptr)
      return 0.0;
    if (r->clearanceMm)
      return *r->clearanceMm;
    double dia = 0.0;
    if (r->solved)
      for (const auto& b : r->solved->branches)
        dia = std::max(dia, b.diameterMm);
    return 0.1 * dia;
  }
  double least = std::numeric_limits<double>::infinity();
  for (const assembly::FlatInstance& inst : FlattenActiveAssembly(state)) {
    if (inst.rootOccurrenceId != t.occurrenceId || inst.part == nullptr)
      continue;
    for (const Body& b : inst.part->GetBodies()) {
      if (b.reference)
        continue;
      glm::dvec3 lo, hi;
      b.shape.GetBoundingBox(lo, hi);
      const glm::dvec3 d = hi - lo;
      least = std::min({least, d.x, d.y, d.z});
    }
  }
  return std::isfinite(least) ? 0.1 * least : 0.0;
}

// Whether the session's opening leaves the gap to the routes' own.
bool RoutesOwnClearance(const AppState& state, const OpeningSession& s) {
  if (s.clearanceTyped || s.through.empty())
    return false;
  for (const OpeningThrough& t : s.through) {
    const Route* r =
        t.route != 0 ? state.assembly->FindRouteById(t.route) : nullptr;
    if (r == nullptr || !r->clearanceMm)
      return false;
  }
  return true;
}

void AddThrough(AppState& state, const OpeningThrough& t) {
  OpeningSession& s = OpeningSessionOf(state);
  const auto at = std::find(s.through.begin(), s.through.end(), t);
  if (at != s.through.end()) {
    s.through.erase(at); // a second pick takes it out
  } else {
    if (s.through.empty() && !s.clearanceTyped)
      s.clearanceMm = DerivedClearance(state, t);
    s.through.push_back(t);
  }
  s.why.clear();
  s.status.clear();
}

void SetPanel(AppState& state, uint64_t occ, std::vector<uint64_t> path) {
  OpeningSession& s = OpeningSessionOf(state);
  s.panel = occ;
  s.panelPath = std::move(path);
  s.why.clear();
  s.status.clear();
  Arm(state);
}

const RouteSession* Routes(const AppState& state) {
  return state.routeSession.get();
}

// The live runs a drag has the routes on now (ui/RouteLive.h).
LiveRouteLines LiveLines(const AppState& state) {
  LiveRouteLines out;
  if (const RouteSession* rs = Routes(state))
    for (const auto& [id, live] : rs->live)
      if (!live.lines.empty())
        out[id] = live.lines;
  return out;
}

uint64_t PreviewKey(const AppState& state, const Opening& o,
                    const LiveRouteLines& live) {
  inputhash::Hasher h;
  h.Json(DocumentIO::OpeningToJson(o));
  h.U64(state.assembly->Version());
  for (const OpeningThrough& t : o.through)
    if (const auto it = live.find(t.route); t.route != 0 && it != live.end())
      for (const auto& line : it->second)
        for (const glm::dvec3& p : line) {
          h.F64(p.x);
          h.F64(p.y);
          h.F64(p.z);
        }
  return h.Digest();
}

void Refresh(AppState& state, const Opening& o, const LiveRouteLines& live,
             OpeningSession::Preview& p) {
  const uint64_t key = PreviewKey(state, o, live);
  if (key == p.key)
    return;
  p.key = key;
  p.error = PreviewOpening(state, o, live, p.loops);
}

} // namespace

OpeningSession& OpeningSessionOf(AppState& state) {
  if (!state.openingSession)
    state.openingSession = std::make_shared<OpeningSession>();
  return *state.openingSession;
}

bool OpeningToolOpen(const AppState& state) {
  return state.openingSession && state.openingSession->open;
}

void OpenOpeningTool(AppState& state) {
  OpeningSession& s = OpeningSessionOf(state);
  auto moving = std::move(s.moving);
  s = OpeningSession{};
  s.moving = std::move(moving);
  s.open = true;
  // What is selected when the command starts: the panel.
  const auto& picked = state.selection.items;
  if (state.assembly && picked.size() == 1 &&
      picked.front().kind == SelectionItem::Kind::Occurrence &&
      RouteOfOccurrence(*state.assembly, picked.front().id) == 0) {
    s.panel = picked.front().id;
    s.panelPath = picked.front().innerPath;
  }
  Arm(state);
}

void EditOpeningInTool(AppState& state, uint64_t id) {
  if (!state.assembly)
    return;
  const Opening* o = state.assembly->FindOpeningById(id);
  if (o == nullptr)
    return;
  OpenOpeningTool(state);
  OpeningSession& s = OpeningSessionOf(state);
  s.editing = id;
  s.panel = o->panelOccurrence;
  s.panelPath = o->panelPath;
  s.through = o->through;
  s.shape = o->shape;
  s.clearanceTyped = o->clearanceMm.has_value();
  s.clearanceMm = o->clearanceMm.value_or(
      o->through.empty() ? 0.0 : DerivedClearance(state, o->through.front()));
  Arm(state);
}

void CloseOpeningTool(AppState& state) {
  if (state.openingSession) {
    state.openingSession->open = false;
    state.openingSession->candidate = {};
  }
  if (state.slotPick.featureId == kOpeningToolSlot)
    state.slotPick = {};
}

void OpeningToolPicked(AppState& state, const SelectionItem& item) {
  if (!state.assembly)
    return;
  if (item.kind != SelectionItem::Kind::Connector) {
    state.slotPick.miss = "that is not a part -- click a part or a run";
    return;
  }
  OpeningSession& s = OpeningSessionOf(state);
  const uint64_t route = RouteOfOccurrence(*state.assembly, item.id);
  if (s.panel == 0) {
    if (route != 0) {
      state.slotPick.miss = "that is a route's run: the panel is a part it "
                            "passes through";
      return;
    }
    state.slotPick.miss.clear();
    SetPanel(state, item.id, item.innerPath);
    return;
  }
  OpeningThrough t;
  if (route != 0) {
    t.route = route;
  } else {
    if (item.id == s.panel && item.innerPath == s.panelPath) {
      state.slotPick.miss = "that is the panel: pick what passes through it";
      return;
    }
    t.occurrenceId = item.id;
    t.innerPath = item.innerPath;
  }
  state.slotPick.miss.clear();
  AddThrough(state, t);
}

Opening OpeningFromTool(AppState& state) {
  const OpeningSession& s = OpeningSessionOf(state);
  Opening o;
  if (s.editing != 0 && state.assembly)
    if (const Opening* had = state.assembly->FindOpeningById(s.editing))
      o = *had; // its name, study and allowance kept
  o.id = s.editing;
  o.panelOccurrence = s.panel;
  o.panelPath = s.panelPath;
  o.through = s.through;
  o.shape = s.shape;
  if (RoutesOwnClearance(state, s))
    o.clearanceMm.reset();
  else if (!(o.allowance && o.allowance->part != 0))
    o.clearanceMm = s.clearanceMm;
  o.error.clear();
  o.report = nullptr;
  o.solvedKey = 0;
  return o;
}

bool ApplyOpeningTool(AppState& state) {
  OpeningSession& s = OpeningSessionOf(state);
  if (!state.assembly) {
    s.why = "an opening is cut in an assembly: switch to its tab";
    return false;
  }
  if (s.panel == 0 || s.through.empty()) {
    s.why =
        s.panel == 0 ? "pick the panel first" : "pick what passes through it";
    return false;
  }
  // Solved off the frame as a route edit is
  // (docs/assemblies/routing.md#route-edits-off-the-frame): made once as a
  // trial, then again when the job lands, as one undo step.
  const uint64_t editing = s.editing;
  s.status = editing != 0 ? "changing..." : "adding...";
  s.why.clear();
  // the id the edit made (the trial's too, which the landing overwrites)
  const auto made = std::make_shared<uint64_t>(editing);
  EditRoutesOffFrame(
      state, editing != 0 ? "Solving the opening" : "Cutting the opening",
      [made, editing, o = OpeningFromTool(state)](AppState& st,
                                                  const RouteEditOutcome*) {
        std::string why;
        if (editing != 0)
          return SetOpening(st, editing, o, &why) ? std::string() : why;
        *made = AddOpening(st, o, &why);
        return *made != 0 ? std::string() : why;
      },
      [made, editing](AppState& st, const std::string& why) {
        if (!st.openingSession)
          return;
        OpeningSession& ss = *st.openingSession;
        ss.why = why;
        if (!why.empty()) {
          ss.status.clear();
          return;
        }
        ss.editing = *made; // what Apply changes from here
        const Opening* o =
            st.assembly ? st.assembly->FindOpeningById(*made) : nullptr;
        ss.status = editing != 0 ? "changed"
                                 : "added " + (o ? o->name : std::string("it"));
        ss.candidate = {};
      });
  return s.why.empty();
}

void UpdateOpeningPreviews(AppState& state) {
  if (!state.assembly) {
    if (state.openingSession)
      state.openingSession->moving.clear();
    return;
  }
  const LiveRouteLines live = LiveLines(state);
  if (live.empty() && !OpeningToolOpen(state)) {
    if (state.openingSession)
      state.openingSession->moving.clear();
    return;
  }
  OpeningSession& s = OpeningSessionOf(state);
  if (s.open && s.panel != 0 && !s.through.empty())
    Refresh(state, OpeningFromTool(state), live, s.candidate);
  else
    s.candidate = {};
  // Each opening a live run passes, where it crosses now.
  std::map<uint64_t, OpeningSession::Preview> next;
  for (const Opening& o : state.assembly->GetOpenings()) {
    if (s.open && o.id == s.editing)
      continue; // the tool's preview draws it
    bool moving = false;
    for (const OpeningThrough& t : o.through)
      moving = moving || (t.route != 0 && live.contains(t.route));
    if (!moving)
      continue;
    OpeningSession::Preview p;
    if (const auto it = s.moving.find(o.id); it != s.moving.end())
      p = std::move(it->second);
    Refresh(state, o, live, p);
    next[o.id] = std::move(p);
  }
  s.moving = std::move(next);
}

void AppendOpeningOverlay(AppState& state, std::vector<LineVertex3D>& lines) {
  if (!state.assembly || !state.openingSession)
    return;
  const OpeningSession& s = *state.openingSession;
  const auto draw = [&](const OpeningSession::Preview& p, glm::vec3 color) {
    for (const auto& loop : p.loops)
      for (size_t i = 0; i < loop.size(); i++) {
        lines.push_back(LineVertex(glm::vec3(loop[i]), color));
        lines.push_back(
            LineVertex(glm::vec3(loop[(i + 1) % loop.size()]), color));
      }
  };
  if (s.open)
    draw(s.candidate, glm::vec3(0.30f, 0.85f, 0.95f));
  for (const auto& [id, p] : s.moving)
    draw(p, glm::vec3(0.95f, 0.65f, 0.20f));
}

void DrawOpeningToolWindow(AppState& state) {
  BeginToolWindowFrame(state, "Opening");
  OpeningSession& s = OpeningSessionOf(state);
  if (state.assembly == nullptr) {
    ImGui::TextWrapped("An opening is cut where something passes through a "
                       "panel of an ASSEMBLY. Switch to an assembly tab.");
    if (ImGui::Button("Close###open_done_notab"))
      CloseOpeningTool(state);
    ImGui::End();
    return;
  }
  const AssemblyDocument& a = *state.assembly;
  ImGui::TextDisabled("Click the panel, then what passes through it -- or "
                      "choose them here.");
  // The panel.
  ImGui::TextDisabled("Panel");
  ImGui::SameLine();
  ImGui::SetNextItemWidth(-1.0f);
  const std::string panelLabel =
      s.panel == 0 ? std::string("the part to cut") : OccName(a, s.panel);
  if (ImGui::BeginCombo("###open_panel", panelLabel.c_str())) {
    for (const Occurrence& o : a.GetOccurrences()) {
      if (RouteOfOccurrence(a, o.id) != 0 || o.refKind != OccurrenceRef::Part)
        continue;
      const std::string label =
          OccName(a, o.id) + "###open_panel_" + std::to_string(o.id);
      if (ImGui::Selectable(label.c_str(), o.id == s.panel))
        SetPanel(state, o.id, {});
    }
    ImGui::EndCombo();
  }
  // What passes.
  ImGui::TextDisabled("Through");
  for (size_t i = 0; i < s.through.size(); i++) {
    ImGui::BulletText("%s", ThroughName(a, s.through[i]).c_str());
    ImGui::SameLine();
    const std::string x = "x###open_drop_" + std::to_string(i);
    if (ImGui::SmallButton(x.c_str())) {
      s.through.erase(s.through.begin() + static_cast<std::ptrdiff_t>(i));
      break;
    }
  }
  ImGui::SetNextItemWidth(-1.0f);
  if (ImGui::BeginCombo("###open_add_through", "Add a route or a part")) {
    for (const Route& r : a.GetRoutes()) {
      const std::string label =
          "route '" + r.name + "'###open_through_r" + std::to_string(r.id);
      OpeningThrough t;
      t.route = r.id;
      if (ImGui::Selectable(label.c_str()) &&
          std::find(s.through.begin(), s.through.end(), t) == s.through.end())
        AddThrough(state, t);
    }
    for (const Occurrence& o : a.GetOccurrences()) {
      if (o.id == s.panel || RouteOfOccurrence(a, o.id) != 0)
        continue;
      const std::string label =
          OccName(a, o.id) + "###open_through_o" + std::to_string(o.id);
      OpeningThrough t;
      t.occurrenceId = o.id;
      if (ImGui::Selectable(label.c_str()) &&
          std::find(s.through.begin(), s.through.end(), t) == s.through.end())
        AddThrough(state, t);
    }
    ImGui::EndCombo();
  }
  // The gap and the shape.
  if (RoutesOwnClearance(state, s)) {
    ImGui::TextDisabled("Clearance: the route's own");
    ImGui::SameLine();
    if (ImGui::SmallButton("Set###open_clear_set"))
      s.clearanceTyped = true;
  } else {
    ImGui::SetNextItemWidth(120.0f);
    if (ExprInputDouble(state, "Clearance (mm)###open_clear", &s.clearanceMm,
                        "%.2f")) {
      s.clearanceMm = std::max(0.0, s.clearanceMm); // a gap is 0 or more
      s.clearanceTyped = true;
    }
  }
  const char* shapes[] = {"as it passes", "round", "outline", "rect"};
  int shape = s.shape ? 1 + static_cast<int>(*s.shape) : 0;
  ImGui::SetNextItemWidth(160.0f);
  if (ImGui::Combo("Shape###open_shape", &shape, shapes, 4))
    s.shape = shape == 0 ? std::nullopt
                         : std::optional(static_cast<OpeningShape>(shape - 1));
  ImGui::Separator();
  const OpeningSession::Preview& p = s.candidate;
  if (s.panel == 0 || s.through.empty())
    ImGui::TextDisabled("Pick the panel and what passes through it.");
  else if (!p.error.empty()) {
    ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.95f, 0.75f, 0.25f, 1.0f));
    ImGui::TextWrapped("%s", p.error.c_str());
    ImGui::PopStyleColor();
  } else {
    ImGui::Text("%zu outline(s) on the panel", p.loops.size());
  }
  if (!s.why.empty()) {
    ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.95f, 0.75f, 0.25f, 1.0f));
    ImGui::TextWrapped("%s", s.why.c_str());
    ImGui::PopStyleColor();
  }
  if (!state.slotPick.miss.empty()) {
    ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.95f, 0.75f, 0.25f, 1.0f));
    ImGui::TextWrapped("%s", state.slotPick.miss.c_str());
    ImGui::PopStyleColor();
  }
  ImGui::BeginDisabled(s.panel == 0 || s.through.empty() || !p.error.empty());
  if (ImGui::Button(s.editing != 0 ? "Apply###open_add" : "Add###open_add"))
    (void)ApplyOpeningTool(state);
  ImGui::EndDisabled();
  if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled) &&
      !p.error.empty())
    ImGui::SetTooltip("%s", p.error.c_str());
  ImGui::SameLine();
  if (ImGui::Button("Close###open_done"))
    CloseOpeningTool(state);
  if (!s.status.empty())
    ImGui::TextDisabled("%s", s.status.c_str());
  ImGui::End();
}

} // namespace ui
