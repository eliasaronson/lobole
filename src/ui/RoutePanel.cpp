// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/RoutePanel.h"

#include "core/DatumFrame.h"
#include "core/Route.h"
#include "core/RouteField.h"
#include "core/RouteSolve.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h" // OccurrencePartDoc
#include "ui/BackgroundJob.h"
#include "ui/BackgroundJobs.h"
#include "ui/ExprInput.h"
#include "ui/RouteActions.h"
#include "ui/RouteTool.h"
#include "ui/TextFit.h"     // TextDisabledWrapped
#include "ui/ViewActions.h" // FitCameraToWorldBox
#include "ui/Widgets.h"

#include "IconsFontAwesome6.h"
#include "imgui.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <format>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace ui {

namespace {

const ImVec4 kBad(0.95f, 0.45f, 0.40f, 1.0f);
const ImVec4 kGood(0.45f, 0.80f, 0.45f, 1.0f);

std::string KindWord(RouteKind k) {
  return k == RouteKind::Rigid ? "hard line" : route::KindName(k);
}

std::string NodeLabel(AppState& state, const Route& r, const RouteNode& n) {
  if (!n.name.empty())
    return n.name;
  const Occurrence* o = state.assembly->FindById(n.at.occurrenceId);
  const std::string on = o ? o->name : std::string("(gone)");
  if (n.kind == RouteNodeKind::Via)
    return "via on " + on;
  (void)r;
  // The frame's own name, read off a part placed directly (a stop inside a
  // sub-assembly keeps its id).
  if (o != nullptr && n.at.innerPath.empty() &&
      o->refKind == OccurrenceRef::Part)
    if (const Document* part = OccurrencePartDoc(state, *o))
      if (const Feature* f = datumframe::FindById(*part, n.at.anchor.frameId))
        return on + ": " + f->GetName();
  return on + ": frame " + std::to_string(n.at.anchor.frameId);
}

// Makes `edit` with its solve off the frame (EditRoutesOffFrame), then
// keeps why it was refused, `refused` before it ("Not changed: ").
void EditOffFrame(AppState& state, const std::string& label,
                  std::function<std::string(AppState&)> edit,
                  std::string refused) {
  EditRoutesOffFrame(
      state, label,
      [edit = std::move(edit)](AppState& st, const RouteEditOutcome*) {
        return edit(st);
      },
      [refused = std::move(refused)](AppState& st, const std::string& why) {
        RouteSession& s = RouteSessionOf(st);
        s.panelMessage = why.empty() ? std::string() : refused + why;
      });
}

// Applies `r` to route `id` (one undo step) or keeps why it was refused.
void Apply(AppState& state, uint64_t id, Route r) {
  EditOffFrame(
      state, "Solving the route",
      [id, r = std::move(r)](AppState& st) {
        std::string why;
        (void)SetRoute(st, id, r, &why);
        return why;
      },
      "Not changed: ");
}

// A number committed with Enter (or by leaving the field): one edit, not
// one per keystroke.
bool NumberEdit(AppState& state, const char* label, double& v,
                const char* fmt) {
  ImGui::SetNextItemWidth(-FLT_MIN);
  // An expression ("2*od") commits as its value; a number on Enter or on
  // leaving the field.
  const bool changed = ExprInputDouble(state, label, &v, fmt);
  return ImGui::IsItemDeactivatedAfterEdit() ||
         (changed && !ImGui::IsItemActive());
}

bool TextEdit(const char* label, std::string& v, float width,
              const char* hint) {
  char buf[256];
  std::snprintf(buf, sizeof buf, "%s", v.c_str());
  ImGui::SetNextItemWidth(width);
  ImGui::InputTextWithHint(label, hint, buf, sizeof buf);
  if (ImGui::IsItemDeactivatedAfterEdit()) {
    v = buf;
    return true;
  }
  return false;
}

// The panel keeps the number being typed, since the route it shows is the
// document's, not a buffer: keyed by the field's id.
double& Edited(const std::string& id, double current) {
  static std::map<std::string, double> buffers;
  auto [it, fresh] = buffers.try_emplace(id, current);
  if (!ImGui::IsAnyItemActive() || fresh)
    it->second = current;
  return it->second;
}

void DrawTypeCombo(AppState& state, const Route& r) {
  if (!r.wires.empty()) {
    ImGui::TextDisabled("Section: its wires in %s", r.sleeve.c_str());
    return;
  }
  const std::string id = std::to_string(r.id);
  const std::string shown =
      r.type.empty() ? std::format("stated, {:.1f} mm", r.section.odMm)
                     : r.type;
  ImGui::SetNextItemWidth(-FLT_MIN);
  const bool open =
      ImGui::BeginCombo(("###route_type_" + id).c_str(), shown.c_str());
  if (ImGui::IsItemHovered())
    ImGui::SetTooltip("The run's type, from the library");
  if (!open)
    return;
  for (const std::vector<route::RouteType>* list :
       {&route::BuiltInTypes(),
        static_cast<const std::vector<route::RouteType>*>(
            &state.projectRouteTypes)})
    for (const route::RouteType& t : *list) {
      if (t.role != route::TypeRole::Run || t.kind != r.kind)
        continue;
      const std::string item = std::format(
          "{} ({:.2f} mm)###route_type_item_{}", t.name, t.odMm, t.name);
      if (ImGui::Selectable(item.c_str(), t.name == r.type) &&
          t.name != r.type) {
        Route next = r;
        next.type = t.name;
        next.section = RouteSectionSpec{};
        ImGui::EndCombo();
        Apply(state, r.id, std::move(next));
        return; // `r` is the route just replaced: stop walking it
      }
    }
  ImGui::EndCombo();
}

void DrawLength(AppState& state, const Route& r) {
  const std::string id = std::to_string(r.id);
  if (r.kind != RouteKind::Rigid) {
    const int mode = r.fixedLengthMm ? 2 : (r.slackPct ? 1 : 0);
    const char* modes[] = {"Taut", "Slack", "Cut length"};
    ImGui::SetNextItemWidth(100.0f);
    int chosen = mode;
    if (ImGui::Combo(("###route_length_mode_" + id).c_str(), &chosen, modes,
                     3) &&
        chosen != mode) {
      Route next = r;
      next.slackPct.reset();
      next.fixedLengthMm.reset();
      // A cut length starts at the length it has now; slack at 5 %.
      if (chosen == 1)
        next.slackPct = kNewRouteSlackPct;
      else if (chosen == 2 && r.solved)
        next.fixedLengthMm = std::round(r.solved->lengthMm);
      Apply(state, r.id, std::move(next));
      return;
    }
    if (mode == 1) {
      ImGui::SameLine();
      double& v = Edited("slack" + id, *r.slackPct);
      if (NumberEdit(state, ("###route_slack_" + id).c_str(), v, "%.1f %%")) {
        Route next = r;
        next.slackPct = v;
        Apply(state, r.id, std::move(next));
        return; // `r` is the route just replaced: stop reading it
      }
    } else if (mode == 2) {
      ImGui::SameLine();
      double& v = Edited("fixed" + id, *r.fixedLengthMm);
      if (NumberEdit(state, ("###route_fixed_" + id).c_str(), v, "%.1f mm")) {
        Route next = r;
        next.fixedLengthMm = v;
        Apply(state, r.id, std::move(next));
        return; // `r` is the route just replaced: stop reading it
      }
    }
  }
  if (const auto& s = r.solved) {
    ImGui::Text("%s %.1f mm",
                r.kind == RouteKind::Rigid ? "Cut length" : "Length",
                s->lengthMm);
    if (s->tautMm > 0.0)
      TextDisabledWrapped(
          std::format("taut {:.1f}, reach {:.1f}", s->tautMm, s->reachMm));
    if (s->minRadiusMm > 0.0)
      TextDisabledWrapped(std::format("tightest bend {:.1f} mm (min {:.1f})",
                                      s->minRadiusMm,
                                      s->section.minBendRadiusMm));
  }
}

// A hose's or cable's spans (docs/assemblies/routing.md#flexible-routes),
// one row each between consecutive stops: its length and taut, and whether
// it shares the route's slack or length or states its own -- a slack or a
// length, each one set_route.
void DrawSpans(AppState& state, const Route& r) {
  if (r.kind == RouteKind::Rigid || !r.solved || !r.segments.empty())
    return;
  struct Row {
    uint64_t from = 0, to = 0;
    double lengthMm = 0.0, tautMm = 0.0;
  };
  std::vector<Row> rows;
  for (const route::Solved::Segment& g : r.solved->segments) {
    if (!g.span)
      continue;
    if (rows.empty() || rows.back().from != g.span->first ||
        rows.back().to != g.span->second)
      rows.push_back({g.span->first, g.span->second, 0.0, 0.0});
    rows.back().lengthMm += g.lengthMm;
    rows.back().tautMm += g.tautMm;
  }
  if (rows.size() < 2)
    return; // one span is the route's own length
  ImGui::SeparatorText("Spans");
  const auto label = [&](uint64_t node) {
    const RouteNode* n = r.FindNode(node);
    return n ? NodeLabel(state, r, *n)
             : std::string("node ") + std::to_string(node);
  };
  for (const Row& row : rows) {
    const std::string sid = std::to_string(r.id) + "_" +
                            std::to_string(row.from) + "_" +
                            std::to_string(row.to);
    const RouteSpan* stated = nullptr;
    for (const RouteSpan& sp : r.spans)
      if (sp.from == row.from && sp.to == row.to)
        stated = &sp;
    TextDisabledWrapped(std::format("{} to {}: {:.1f} mm (taut {:.1f})",
                                    label(row.from), label(row.to),
                                    row.lengthMm, row.tautMm));
    const int mode = !stated ? 0 : stated->slackPct ? 1 : 2;
    // Shared: its share of the route's slack or length; Slack or Length:
    // its own, the rest sharing what is left.
    const char* modes[] = {"Shared", "Slack", "Length"};
    const char* ids[] = {"shared", "slack", "length"};
    const char* tips[] = {
        "This span takes its share of the route's slack or length",
        "This span takes a slack of its own (starting at the route's); the "
        "rest share the route's",
        "This span is cut to a length of its own (starting at the length it "
        "has); the rest share what is left"};
    int chosen = mode;
    for (int k = 0; k < 3; k++) {
      if (k > 0)
        ImGui::SameLine();
      if (ImGui::RadioButton(
              (std::string(modes[k]) + "###route_span_" + ids[k] + "_" + sid)
                  .c_str(),
              mode == k))
        chosen = k;
      if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", tips[k]);
    }
    if (chosen != mode) {
      Route next = r;
      std::erase_if(next.spans, [&](const RouteSpan& sp) {
        return sp.from == row.from && sp.to == row.to;
      });
      if (chosen > 0) {
        RouteSpan sp;
        sp.from = row.from;
        sp.to = row.to;
        if (chosen == 1)
          sp.slackPct = r.slackPct.value_or(kNewRouteSlackPct);
        else
          sp.lengthMm = std::round(row.lengthMm);
        next.spans.push_back(sp);
      }
      Apply(state, r.id, std::move(next));
      return;
    }
    if (mode == 0)
      continue;
    double& v =
        Edited("span" + sid, mode == 1 ? *stated->slackPct : *stated->lengthMm);
    if (NumberEdit(state, ("###route_span_value_" + sid).c_str(), v,
                   mode == 1 ? "%.1f %%" : "%.1f mm")) {
      Route next = r;
      for (RouteSpan& sp : next.spans)
        if (sp.from == row.from && sp.to == row.to)
          (mode == 1 ? sp.slackPct : sp.lengthMm) = v;
      Apply(state, r.id, std::move(next));
      return;
    }
  }
}

// Why a clearance of `mm` cannot be kept where the run leaves its ends: a
// body other than the stop's own part already nearer the end of a stop's
// stub (where the run starts to bend) than that. "" when none is.
std::string EndsTooNear(AppState& state, const Route& r, double mm) {
  std::string why;
  const auto section = route::ResolveSection(r, state.projectRouteTypes, &why);
  if (!section)
    return {};
  const assembly::PartResolver parts = PartResolverFor(state);
  const assembly::AssemblyResolver assemblies = AssemblyResolverFor(state);
  const route::Resolution res =
      route::Resolve(*state.assembly, r, *section, parts, assemblies);
  if (!res.error.empty())
    return {};
  const route::Leaves leaves(*state.assembly, parts, assemblies);
  if (!leaves.Error().empty())
    return {};
  const double radius = 0.5 * section->odMm;
  route::Reach ends;
  std::vector<glm::dvec3> at;
  for (const route::ResolvedNode& n : res.nodes)
    if (n.stop) {
      const glm::dvec3 p =
          n.at + n.z * (n.stubMm.value_or(1.5 * section->odMm) + section->odMm);
      at.push_back(p);
      route::Box b;
      b.Add(p);
      ends.boxes.push_back(b.Grown(mm + radius + 1.0));
    }
  const auto field = leaves.Take(ends);
  const std::vector<char> own = field->Own(r);
  for (const glm::dvec3& p : at) {
    const route::FieldGap g = field->Gap(p, radius, mm, own);
    if (g.any && g.gapMm < mm)
      return std::format("'{}' is {:.1f} mm from where the run leaves a "
                         "stop, under the {:.1f} mm it would keep (the tube's "
                         "radius): state a smaller clearance",
                         g.body, g.gapMm, mm);
  }
  return {};
}

// The clearance the solve keeps the run by (docs/assemblies/routing.md
// #clearance): off, or a distance; switched on at the tube's radius.
void DrawClearance(AppState& state, const Route& r) {
  const std::string id = std::to_string(r.id);
  RouteSession& s = RouteSessionOf(state);
  bool on = r.clearanceMm.has_value();
  if (ImGui::Checkbox(("Keep clear###route_clear_on_" + id).c_str(), &on)) {
    Route next = r;
    if (on) {
      const double od = r.solved ? r.solved->section.odMm : 0.0;
      const double mm = 0.5 * od;
      if (!(mm > 0.0)) {
        s.panelMessage = "Not changed: the run has no section to take a "
                         "clearance from (it does not build)";
        return;
      }
      if (std::string why = EndsTooNear(state, r, mm); !why.empty()) {
        s.panelMessage = "Not changed: " + why;
        return;
      }
      next.clearanceMm = mm;
    } else {
      next.clearanceMm.reset();
    }
    Apply(state, r.id, std::move(next));
    return;
  }
  if (ImGui::IsItemHovered())
    ImGui::SetTooltip("Keep the run this far from every other body: the "
                      "solve steers it round them");
  if (!r.clearanceMm)
    return;
  ImGui::SameLine();
  double& v = Edited("clear" + id, *r.clearanceMm);
  if (NumberEdit(state, ("###route_clearance_" + id).c_str(), v, "%.1f mm")) {
    if (v < 0.0) {
      s.panelMessage = "Not changed: a clearance is a distance, 0 or more";
      return;
    }
    Route next = r;
    next.clearanceMm = v;
    Apply(state, r.id, std::move(next));
    return;
  }
  // the row, with the body it is nearest
  if (r.solved)
    for (const route::Check& c : r.solved->checks)
      if (c.name == "clearance") {
        ImGui::PushStyleColor(ImGuiCol_Text, c.status == "fail" ? kBad : kGood);
        ImGui::TextWrapped("%s", c.note.c_str());
        ImGui::PopStyleColor();
      }
}

// Find clip sites (docs/assemblies/routing.md#in-the-gui): under a failing
// clip_spacing row, the clip part to use and the search; once found, what
// was found, Place (clip_route over the chosen sites, one undo step) and
// Clear. The sites are drawn on the run (AppendRouteOverlay) and a click on
// one toggles it.
void DrawClipSites(AppState& state, const Route& r) {
  RouteSession& s = RouteSessionOf(state);
  const std::string id = std::to_string(r.id);
  RouteSession::ClipSites& cs = s.clipSites;
  if (cs.route == r.id && cs.stamp != RouteWorldStamp(state, *state.assembly))
    cs = RouteSession::ClipSites{}; // found for the documents as they were
  const std::vector<ClipChoice> clips = ClipPartsFor(state, r);
  if (clips.empty()) {
    TextDisabledWrapped("To find clip sites, add a clip part: a Frame whose "
                        "route bore passes the run, and a Frame on the face "
                        "it is fixed by, square to it.");
    return;
  }
  size_t pick = 0;
  if (const auto it = s.clipPartFor.find(r.id); it != s.clipPartFor.end())
    for (size_t i = 0; i < clips.size(); i++)
      if (clips[i].part == it->second)
        pick = i;
  ImGui::SetNextItemWidth(-FLT_MIN);
  if (ImGui::BeginCombo(("###route_clip_part_" + id).c_str(),
                        clips[pick].name.c_str())) {
    for (size_t i = 0; i < clips.size(); i++)
      if (ImGui::Selectable((clips[i].name + "###route_clip_part_item_" +
                             std::to_string(clips[i].part))
                                .c_str(),
                            i == pick))
        s.clipPartFor[r.id] = clips[i].part;
    ImGui::EndCombo();
  }
  if (ImGui::IsItemHovered())
    ImGui::SetTooltip("The clip to place: %s (%.1f mm bore)",
                      clips[pick].name.c_str(), clips[pick].boreMm);
  if (BackgroundJob* job = s.clipSearchRoute == r.id
                               ? FindBackgroundJobById(state, s.clipSearch)
                               : nullptr) {
    JobProgress bar;
    bar.status = job->label;
    bar.cancelAsked = job->cancel.load();
    bar.cancelId = "###route_clips_cancel_" + id;
    bar.cancelTip = "Stop looking: nothing has been placed";
    if (DrawJobProgress(bar))
      CancelBackgroundJobById(state, s.clipSearch, "cancelled in the panel");
    return;
  }
  if (ImGui::Button(("Find clip sites###route_find_clips_" + id).c_str())) {
    std::string why;
    if (FindClipSitesInPanel(state, r.id, clips[pick], &why))
      s.panelMessage.clear();
    else
      s.panelMessage = "No clip sites: " + why;
  }
  if (ImGui::IsItemHovered())
    ImGui::SetTooltip("Where this clip can hold the run on what is placed, "
                      "at the route's max unsupported length.\nThe sites "
                      "are drawn on the run, the chosen ones solid: click "
                      "one to choose it or not.");
  if (cs.route != r.id)
    return;
  TextDisabledWrapped(cs.summary);
  int chosen = 0;
  for (const auto& site : cs.sites)
    chosen += site.chosen ? 1 : 0;
  ImGui::BeginDisabled(chosen == 0);
  if (ImGui::Button((std::format("Place {} clip{}###route_place_clips_{}",
                                 chosen, chosen == 1 ? "" : "s", id))
                        .c_str())) {
    std::string why;
    if (PlaceChosenClips(state, &why))
      s.panelMessage.clear();
    else
      s.panelMessage = "No clip placed: " + why;
  }
  ImGui::EndDisabled();
  ImGui::SameLine();
  if (ImGui::Button(("Clear###route_clear_clips_" + id).c_str()))
    cs = RouteSession::ClipSites{};
}

void DrawChecks(AppState& state, const Route& r) {
  if (!r.solved || r.solved->checks.empty())
    return;
  RouteSession& s = RouteSessionOf(state);
  ImGui::SeparatorText("Checks");
  int k = 0;
  bool failing = false; // clip_spacing: Find clip sites is offered
  for (const route::Check& c : r.solved->checks) {
    const ImVec4 col = c.status == "pass" ? kGood
                       : c.status == "fail"
                           ? kBad
                           : ImGui::GetStyle().Colors[ImGuiCol_TextDisabled];
    ImGui::PushStyleColor(ImGuiCol_Text, col);
    const std::string row =
        std::format("{} {}: {:.1f} / {:.1f}###route_check_{}_{}", c.status,
                    c.name, c.value, c.limit, r.id, k++);
    const bool clicked = ImGui::Selectable(row.c_str(), false);
    ImGui::PopStyleColor();
    if (ImGui::IsItemHovered() && !c.note.empty())
      ImGui::SetTooltip("%s%s", c.note.c_str(),
                        c.where ? "\nClick to frame where." : "");
    if (clicked && c.where) {
      s.marked = *c.where;
      const double half =
          std::max(10.0 * std::max(r.solved->section.odMm, 1.0), 20.0);
      FitCameraToWorldBox(state, glm::vec3(*c.where - half),
                          glm::vec3(*c.where + half));
    }
    if (c.name == "clip_spacing" && c.status == "fail")
      failing = true;
  }
  if (failing || s.clipSites.route == r.id)
    DrawClipSites(state, r);
}

// What a node row dragged onto another carries.
struct NodeDrag {
  uint64_t route = 0, node = 0;
};

void DrawNodes(AppState& state, const Route& r) {
  ImGui::SeparatorText("Nodes");
  RouteSession& s = RouteSessionOf(state);
  // A chain's order is its nodes', and a row dragged onto another moves it
  // there; a tree's is its segments', which a list cannot show.
  const bool chain = r.segments.empty();
  const float removeW = ImGui::GetFrameHeight();
  uint64_t doomed = 0;
  NodeDrag moved, onto;
  for (const RouteNode& n : r.nodes) {
    const std::string nid = std::to_string(r.id) + "_" + std::to_string(n.id);
    const std::string label = NodeLabel(state, r, n);
    const bool removable = r.nodes.size() > 2;
    const float rowW =
        ImGui::GetContentRegionAvail().x -
        (removable ? removeW + ImGui::GetStyle().ItemSpacing.x : 0.0f);
    ImGui::Selectable(
        (std::string(n.kind == RouteNodeKind::Stop ? ICON_FA_CIRCLE_DOT
                                                   : ICON_FA_CIRCLE) +
         " " + label + "###route_node_" + nid)
            .c_str(),
        false, ImGuiSelectableFlags_AllowOverlap, ImVec2(rowW, 0.0f));
    if (chain) {
      if (ImGui::BeginDragDropSource(ImGuiDragDropFlags_SourceNoDisableHover)) {
        const NodeDrag drag{r.id, n.id};
        ImGui::SetDragDropPayload("route_node", &drag, sizeof drag);
        ImGui::TextUnformatted(label.c_str());
        ImGui::EndDragDropSource();
      }
      if (ImGui::BeginDragDropTarget()) {
        if (const ImGuiPayload* pl =
                ImGui::AcceptDragDropPayload("route_node")) {
          NodeDrag from;
          std::memcpy(&from, pl->Data, sizeof from);
          if (from.route == r.id && from.node != n.id) {
            moved = from;
            onto = NodeDrag{r.id, n.id};
          }
        }
        ImGui::EndDragDropTarget();
      }
    }
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_DelayShort) &&
        ImGui::GetDragDropPayload() == nullptr)
      ImGui::SetTooltip("%s%s", label.c_str(),
                        chain ? "\nDrag onto another node to move it there"
                              : "");
    if (removable) {
      ImGui::SameLine();
      if (ImGui::SmallButton(
              (std::string(ICON_FA_XMARK) + "###route_node_remove_" + nid)
                  .c_str()))
        doomed = n.id;
      if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Remove this node from the run");
    }
    if (n.kind == RouteNodeKind::Via && r.kind != RouteKind::Rigid) {
      bool soft = n.radiusMm > 0.0;
      if (ImGui::Checkbox(("Soft###route_soft_" + nid).c_str(), &soft)) {
        Route next = r;
        for (RouteNode& m : next.nodes)
          if (m.id == n.id)
            // A ball the run's own size several times over: a place it
            // passes near, not a pin.
            m.radiusMm =
                soft ? std::round(3.0 * std::max(r.solved
                                                     ? r.solved->section.odMm
                                                     : 1.0,
                                                 1.0))
                     : 0.0;
        Apply(state, r.id, std::move(next));
        return; // `r` is the route just replaced
      }
      if (soft) {
        ImGui::SameLine();
        double& v = Edited("radius" + nid, n.radiusMm);
        if (NumberEdit(state, ("###route_radius_" + nid).c_str(), v,
                       "%.1f mm")) {
          Route next = r;
          for (RouteNode& m : next.nodes)
            if (m.id == n.id)
              m.radiusMm = v;
          Apply(state, r.id, std::move(next));
          return;
        }
      }
    }
  }
  // Applied after the rows are drawn: each replaces the route walked above.
  if (doomed != 0) {
    const uint64_t id = r.id;
    EditOffFrame(
        state, "Solving the route",
        [id, doomed](AppState& st) {
          std::string why;
          (void)RemoveRouteNode(st, id, doomed, &why);
          return why;
        },
        "Not removed: ");
  } else if (moved.node != 0) {
    EditOffFrame(
        state, "Solving the route",
        [moved, onto](AppState& st) {
          std::string why;
          (void)MoveRouteNode(st, moved.route, moved.node, onto.node, &why);
          return why;
        },
        "Not moved: ");
  }
}

void DrawWires(AppState& state, const Route& r) {
  if (r.wires.empty())
    return;
  ImGui::SeparatorText("Wires");
  // The ends of the tree, which is where a wire may run between.
  std::vector<uint64_t> ends;
  {
    std::string why;
    if (const auto tree = route::MakeTree(r, &why))
      for (size_t i = 0; i < r.nodes.size(); i++)
        if (tree->Degree(i) == 1)
          ends.push_back(r.nodes[i].id);
  }
  const std::string rid = std::to_string(r.id);
  // A panel is too narrow for six columns side by side: each wire is two
  // columns over three rows -- name and type, from and to, colour and part
  // number -- so every cell stays on screen and addressable.
  if (!ImGui::BeginTable(("###route_wires_" + rid).c_str(), 2,
                         ImGuiTableFlags_BordersOuter |
                             ImGuiTableFlags_BordersInnerH |
                             ImGuiTableFlags_SizingStretchSame))
    return;
  for (size_t i = 0; i < r.wires.size(); i++) {
    const RouteWire& w = r.wires[i];
    const std::string wid = rid + "_" + std::to_string(i);
    std::optional<RouteWire> changed;
    ImGui::TableNextRow();
    ImGui::TableNextColumn();
    std::string name = w.name;
    if (TextEdit(("###wire_name_" + wid).c_str(), name, -FLT_MIN, "wire")) {
      changed = w;
      changed->name = name;
    }
    ImGui::TableNextColumn();
    ImGui::SetNextItemWidth(-FLT_MIN);
    if (ImGui::BeginCombo(("###wire_type_" + wid).c_str(),
                          w.type.empty() ? "stated" : w.type.c_str())) {
      for (const std::vector<route::RouteType>* list :
           {&route::BuiltInTypes(),
            static_cast<const std::vector<route::RouteType>*>(
                &state.projectRouteTypes)})
        for (const route::RouteType& t : *list)
          if (t.role == route::TypeRole::Wire &&
              ImGui::Selectable((t.name + "###wt_" + t.name).c_str(),
                                t.name == w.type) &&
              t.name != w.type) {
            changed = w;
            changed->type = t.name;
            changed->odMm = 0.0;
            changed->kgPerM.reset();
            changed->gaugeMm2.reset();
          }
      ImGui::EndCombo();
    }
    ImGui::TableNextRow();
    for (int end = 0; end < 2; end++) {
      ImGui::TableNextColumn();
      const uint64_t cur = end == 0 ? w.from : w.to;
      const RouteNode* cn = r.FindNode(cur);
      ImGui::SetNextItemWidth(-FLT_MIN);
      const std::string cid =
          (end == 0 ? "###wire_from_" : "###wire_to_") + wid;
      const std::string shown =
          (end == 0 ? "from " : "to ") +
          (cn ? NodeLabel(state, r, *cn) : std::string("?"));
      if (ImGui::BeginCombo(cid.c_str(), shown.c_str())) {
        for (const uint64_t e : ends) {
          const RouteNode* en = r.FindNode(e);
          const std::string item =
              NodeLabel(state, r, *en) + "###end_" + std::to_string(e);
          if (ImGui::Selectable(item.c_str(), e == cur) && e != cur) {
            changed = w;
            (end == 0 ? changed->from : changed->to) = e;
          }
        }
        ImGui::EndCombo();
      }
    }
    ImGui::TableNextRow();
    ImGui::TableNextColumn();
    std::string colour = w.colour;
    if (TextEdit(("###wire_colour_" + wid).c_str(), colour, -FLT_MIN,
                 "colour")) {
      changed = w;
      changed->colour = colour;
    }
    ImGui::TableNextColumn();
    std::string pn = w.partNumber;
    if (TextEdit(("###wire_pn_" + wid).c_str(), pn, -FLT_MIN, "part no.")) {
      changed = w;
      changed->partNumber = pn;
    }
    if (changed) {
      Route next = r;
      next.wires[i] = *changed;
      ImGui::EndTable();
      Apply(state, r.id, std::move(next));
      return; // the route it walked has been replaced
    }
  }
  ImGui::EndTable();
}

void DrawDetails(AppState& state, const Route& r) {
  RouteSession& s = RouteSessionOf(state);
  ImGui::Indent();
  if (!r.error.empty()) {
    ImGui::PushStyleColor(ImGuiCol_Text, kBad);
    ImGui::TextWrapped("Does not build: %s", r.error.c_str());
    ImGui::PopStyleColor();
  }
  // Each part below may replace the route (an edit applied): the rest of
  // the frame reads it again by id, taken before the first of them.
  const uint64_t id = r.id;
  DrawTypeCombo(state, r);
  const auto again = [&]() -> const Route* {
    return state.assembly->FindRouteById(id);
  };
  if (const Route* cur = again())
    DrawLength(state, *cur);
  if (const Route* cur = again())
    DrawSpans(state, *cur);
  if (const Route* cur = again())
    DrawClearance(state, *cur);
  if (const Route* cur = again())
    DrawChecks(state, *cur);
  if (const Route* cur = again())
    DrawNodes(state, *cur);
  if (const Route* cur = again())
    DrawWires(state, *cur);
  if (!s.panelMessage.empty()) {
    ImGui::PushStyleColor(ImGuiCol_Text, kBad);
    ImGui::TextWrapped("%s", s.panelMessage.c_str());
    ImGui::PopStyleColor();
  }
  ImGui::Unindent();
}

} // namespace

void DrawRoutesSection(AppState& state) {
  AssemblyDocument& asmDoc = *state.assembly;
  const std::vector<Route>& routes = asmDoc.GetRoutes();
  int errored = 0;
  for (const Route& r : routes)
    errored += r.error.empty() ? 0 : 1;
  if (!SectionHeader(errored > 0 ? "Routes (some do not build)###route_section"
                                 : "Routes###route_section",
                     static_cast<int>(routes.size()), true))
    return;
  if (routes.empty()) {
    TextDisabledWrapped("None. A hose, cable or hard line: Route on the "
                        "toolbar, then drag from one port to another.");
    return;
  }
  // The runs an open found stale, solving off the frame: the saved ones
  // are drawn and listed until they land
  // (docs/assemblies/routing.md#solving-off-the-frame).
  if (const BackgroundJob* job = FindBackgroundJob(state, "route")) {
    JobProgress bar;
    bar.status = job->label + " (the saved runs are shown until they land)";
    bar.fraction = job->fraction.load();
    bar.cancelAsked = job->cancel.load();
    bar.cancelId = "###route_cancel_solve";
    bar.cancelTip = "Stop solving: the routes keep the runs they have, and "
                    "the next solve of the assembly builds them";
    if (DrawJobProgress(bar))
      (void)CancelBackgroundJobs(state, "route");
  }
  // An edit whose routes are solving: the run before it is shown until it
  // lands (docs/assemblies/routing.md#route-edits-off-the-frame).
  if (const BackgroundJob* job = FindBackgroundJob(state, "route_edit")) {
    JobProgress bar;
    bar.status = job->label + " (the run before the edit is shown until it "
                              "lands)";
    bar.fraction = job->fraction.load();
    bar.cancelAsked = job->cancel.load();
    bar.cancelId = "###route_cancel_edit";
    bar.cancelTip = "Stop solving: the edit is not made";
    if (DrawJobProgress(bar))
      (void)CancelBackgroundJobs(state, "route_edit");
  }
  RouteSession& s = RouteSessionOf(state);
  uint64_t doomed = 0;
  std::vector<uint64_t> ids;
  for (const Route& r : routes)
    ids.push_back(r.id);
  for (const uint64_t id : ids) {
    const Route* r = asmDoc.FindRouteById(id);
    if (r == nullptr)
      continue;
    const std::string rid = std::to_string(r->id);
    ListRowSpec row;
    const bool failed = !r->error.empty();
    row.glyph = failed ? ICON_FA_TRIANGLE_EXCLAMATION : ICON_FA_ROUTE;
    if (failed) {
      row.glyphColor = kBad;
      row.labelColor = kBad;
    }
    row.label = r->name + "###route_row_" + rid;
    row.selected = s.selectedRoute == r->id;
    row.tail = KindWord(r->kind) +
               (r->solved ? std::format(" {:.0f} mm", r->solved->lengthMm)
                          : std::string());
    row.tooltip = r->name + ": " + KindWord(r->kind) +
                  (r->type.empty() ? std::string() : ", " + r->type) +
                  (failed ? "\nDoes not build: " + r->error : std::string()) +
                  "\nClick for its checks, nodes and wires";
    row.menuId = "###route_ctx_" + rid;
    row.menu = [&doomed, rid = r->id]() {
      if (ImGui::MenuItem("Remove###route_remove"))
        doomed = rid;
    };
    const ListRowResult res = ListRow(row);
    if (res.clicked) {
      s.selectedRoute = s.selectedRoute == r->id ? 0 : r->id;
      s.marked.reset();
      s.panelMessage.clear();
    }
    if (s.selectedRoute == r->id)
      DrawDetails(state, *r);
  }
  if (doomed != 0) {
    std::string why;
    if (!RemoveRoute(state, doomed, &why))
      s.panelMessage = "Not removed: " + why;
    if (s.selectedRoute == doomed)
      s.selectedRoute = 0;
  }
}

} // namespace ui
