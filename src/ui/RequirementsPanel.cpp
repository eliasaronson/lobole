// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/RequirementsPanel.h"

#include "core/MotionStudy.h"
#include "core/Occurrence.h"
#include "core/Requirements.h"
#include "core/fem/SimDocument.h"
#include "ui/AppActionsInternal.h"
#include "ui/AppState.h"
#include "ui/BackgroundJobs.h"
#include "ui/DesignSweepPanel.h"
#include "ui/DockLayout.h" // PanelHeading
#include "ui/PanelTitles.h"
#include "ui/SimRunActions.h"
#include "ui/Widgets.h" // DrawJobProgress

#include "imgui.h"
#include "imgui_internal.h" // FindWindowByName, the Model panel's dock

#include <algorithm>
#include <cstdio>
#include <map>
#include <set>
#include <string>
#include <vector>

// The Requirements panel (docs/requirements/README.md#the-panel). It reads
// the rows list_requirements answers and starts the job check_requirements
// runs, through the engine the RPC module installs, so the panel and an
// agent see the same states and the same evidence.

namespace ui {

namespace {

RequirementsEngine& Engine() {
  static RequirementsEngine engine;
  return engine;
}

ImVec4 StateColour(const std::string& st) {
  if (st == "pass")
    return ImVec4(0.35f, 0.75f, 0.40f, 1.0f);
  if (st == "fail")
    return ImVec4(0.90f, 0.35f, 0.30f, 1.0f);
  if (st == "stale")
    return ImVec4(0.90f, 0.70f, 0.25f, 1.0f);
  return ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled);
}

std::string Number(double v) {
  char buf[64];
  std::snprintf(buf, sizeof buf, "%.4g", v);
  return buf;
}

std::map<uint64_t, RequirementRowDrawn>& Drawn() {
  static std::map<uint64_t, RequirementRowDrawn> drawn;
  return drawn;
}

std::map<std::string, RequirementGroupDrawn>& GroupsDrawn() {
  static std::map<std::string, RequirementGroupDrawn> groups;
  return groups;
}

std::map<std::string, std::string>& LastGroupState() {
  static std::map<std::string, std::string> last;
  return last;
}

std::string& SummaryDrawn() {
  static std::string summary;
  return summary;
}

std::string DocNameById(const AppState& state, uint64_t id) {
  for (const PartSlot& ps : state.parts)
    if (ps.id == id)
      return ps.name;
  return "#" + std::to_string(id);
}

std::string FemStudyLabel(AppState& state, uint64_t docId,
                          const nlohmann::json& studyRef) {
  const std::string docName = DocNameById(state, docId);
  std::string studyLabel = studyRef.is_string() ? studyRef.get<std::string>()
                                                : "#" + studyRef.dump();
  if (studyRef.is_number_unsigned()) {
    const uint64_t sid = studyRef.get<uint64_t>();
    for (size_t k = 0; k < state.parts.size(); ++k) {
      if (state.parts[k].id != docId)
        continue;
      std::vector<size_t> sims;
      if (state.parts[k].kind == DocKind::Simulation)
        sims.push_back(k);
      else
        sims = SimulationSlotsFor(state, docId);
      for (size_t sk : sims)
        if (const fem::SimDocument* sim = SlotSim(state, sk))
          if (const fem::Study* st = sim->FindStudy(sid))
            studyLabel = st->name;
    }
  }
  return docName + "/" + studyLabel;
}

std::string MotionStudyLabel(AppState& state, uint64_t docId,
                             const nlohmann::json& studyRef) {
  const std::string docName = DocNameById(state, docId);
  std::string studyLabel = studyRef.is_string() ? studyRef.get<std::string>()
                                                : "#" + studyRef.dump();
  if (studyRef.is_number_unsigned()) {
    const uint64_t sid = studyRef.get<uint64_t>();
    for (size_t k = 0; k < state.parts.size(); ++k) {
      if (state.parts[k].id != docId)
        continue;
      if (const AssemblyDocument* asmDoc = SlotAssembly(state, k))
        if (const MotionStudy* ms = asmDoc->FindMotionStudyById(sid))
          studyLabel = ms->name;
    }
  }
  return docName + "/" + studyLabel;
}

void AppendReportedTooltip(AppState& state, const nlohmann::json& row,
                           std::string& tip) {
  const nlohmann::json& m = row.at("measure");
  tip += "\ncomputed by " + m.value("by", std::string());
  if (row.contains("reported") && row.at("reported").is_object() &&
      row.at("reported").contains("version"))
    tip += " (script version " +
           row.at("reported").at("version").get<std::string>() + ")";
  if (m.contains("inputs") && m.at("inputs").is_object()) {
    const nlohmann::json& in = m.at("inputs");
    if (in.contains("documents") && in.at("documents").is_array() &&
        !in.at("documents").empty()) {
      std::string list;
      for (const nlohmann::json& d : in.at("documents"))
        list +=
            (list.empty() ? "" : ", ") + DocNameById(state, d.get<uint64_t>());
      tip += "\ninputs (documents): " + list;
    }
    if (in.contains("studies") && in.at("studies").is_array() &&
        !in.at("studies").empty()) {
      std::string list;
      for (const nlohmann::json& s : in.at("studies"))
        list += (list.empty() ? "" : ", ") +
                FemStudyLabel(state, s.at("document").get<uint64_t>(),
                              s.at("study"));
      tip += "\ninputs (studies): " + list;
    }
    if (in.contains("motion_studies") && in.at("motion_studies").is_array() &&
        !in.at("motion_studies").empty()) {
      std::string list;
      for (const nlohmann::json& s : in.at("motion_studies"))
        list += (list.empty() ? "" : ", ") +
                MotionStudyLabel(state, s.at("document").get<uint64_t>(),
                                 s.at("study"));
      tip += "\ninputs (motion): " + list;
    }
    if (in.contains("variables") && in.at("variables").is_array() &&
        !in.at("variables").empty()) {
      std::string list;
      for (const nlohmann::json& v : in.at("variables"))
        list += (list.empty() ? "" : ", ") + v.get<std::string>();
      tip += "\ninputs (variables): " + list;
    }
  }
  if (row.contains("detail") && row.at("detail").is_object() &&
      row.at("detail").contains("values") &&
      row.at("detail").at("values").is_object() &&
      !row.at("detail").at("values").empty()) {
    std::string vals;
    for (const auto& [k, v] : row.at("detail").at("values").items()) {
      const std::string vs = v.is_number()   ? Number(v.get<double>())
                             : v.is_string() ? v.get<std::string>()
                                             : v.dump();
      vals += (vals.empty() ? "" : ", ") + k + " " + vs;
    }
    tip += "\nvalues: " + vals;
  }
}

void DrawRequirementTable(const std::string& tableId,
                          const std::vector<const nlohmann::json*>& tableRows,
                          AppState& state) {
  const ImGuiTableFlags flags = ImGuiTableFlags_RowBg |
                                ImGuiTableFlags_BordersInnerH |
                                ImGuiTableFlags_SizingStretchProp;
  if (!ImGui::BeginTable(tableId.c_str(), 4, flags))
    return;
  // The state's width is set rather than fitted: the finding line below a
  // row starts in this column and runs across the table, and a fitted column
  // would grow to it.
  ImGui::TableSetupColumn("State", ImGuiTableColumnFlags_WidthFixed,
                          ImGui::CalcTextSize("unresolved").x);
  ImGui::TableSetupColumn("Requirement", ImGuiTableColumnFlags_WidthStretch);
  ImGui::TableSetupColumn("Value", ImGuiTableColumnFlags_WidthFixed);
  ImGui::TableSetupColumn("Bound", ImGuiTableColumnFlags_WidthFixed);
  ImGui::TableHeadersRow();
  for (const nlohmann::json* ptr : tableRows) {
    const nlohmann::json& row = *ptr;
    const std::string st = row.value("state", std::string());
    const std::string unit = row.value("unit", std::string());
    const uint64_t rid = row.value("id", uint64_t{0});
    const std::string id = std::to_string(rid);
    RequirementRowDrawn& drawn = Drawn()[rid];
    // A failing, unresolved, or waiting-for-script row's whole finding, one a
    // line.
    std::string finding;
    for (const std::string& line : req::FindingLines(row))
      finding += (finding.empty() ? "" : "\n") + line;
    ImGui::TableNextRow();
    ImGui::TableNextColumn();
    ImGui::TextColored(StateColour(st), "%s", st.c_str());
    ImGui::TableNextColumn();
    ImGui::Selectable(
        (row.value("name", std::string()) + "###req_row" + id).c_str(), false,
        ImGuiSelectableFlags_SpanAllColumns);
    if (ImGui::IsItemHovered()) {
      const std::string kind = row.at("measure").value("kind", std::string());
      std::string tip = kind;
      // An expression says what it reads and where.
      if (kind == "expression") {
        const nlohmann::json& m = row.at("measure");
        tip +=
            ": " + m.value("expression", std::string()) + "\nin " +
            (m.contains("document")
                 ? "part " + m.at("document").dump() +
                       (m.contains("configuration")
                            ? ", configuration " + m.at("configuration").dump()
                            : std::string(" (its active configuration)"))
                 : std::string("the project's variables"));
      } else if (kind == "reported") {
        AppendReportedTooltip(state, row, tip);
      }
      if (row.contains("source"))
        tip += "\n" + row.at("source").get<std::string>();
      if (row.contains("note") && st != "unresolved")
        tip += "\n" + row.at("note").get<std::string>();
      if (!finding.empty())
        tip += "\n" + finding;
      if (row.contains("checked_at"))
        tip += "\nchecked " + row.at("checked_at").get<std::string>() +
               " (revision " +
               std::to_string(row.value("evidence_revision", 0)) + ")";
      ImGui::SetTooltip("%s", tip.c_str());
    }
    ImGui::TableNextColumn();
    if (row.contains("value"))
      drawn.value = Number(row.at("value").get<double>()) +
                    (unit.empty() ? "" : " " + unit);
    else if (st == "pass" || st == "fail")
      drawn.value = st == "pass" ? "clean" : "findings";
    drawn.valueCellWidth = ImGui::GetContentRegionAvail().x;
    drawn.valueTextWidth = ImGui::CalcTextSize(drawn.value.c_str()).x;
    if (drawn.value.empty())
      ImGui::TextDisabled("-");
    else
      ImGui::TextUnformatted(drawn.value.c_str());
    ImGui::TableNextColumn();
    ImGui::TextUnformatted(req::BoundText(row).c_str());
    if (!finding.empty()) {
      // Under the row, across the whole table and wrapped to it: nothing to
      // hover for, and nothing cut off however narrow the panel is.
      ImGui::TableNextRow();
      ImGui::TableSetColumnIndex(0);
      const ImGuiTable* table = ImGui::GetCurrentTable();
      const float avail = table->WorkRect.Max.x - ImGui::GetCursorScreenPos().x;
      ImGui::PushClipRect(table->InnerClipRect.Min, table->InnerClipRect.Max,
                          false);
      ImGui::PushStyleColor(ImGuiCol_Text, StateColour(st));
      ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + avail);
      ImGui::TextUnformatted(finding.c_str());
      ImGui::PopTextWrapPos();
      ImGui::PopStyleColor();
      ImGui::PopClipRect();
      drawn.finding = finding;
      drawn.findingWidth = ImGui::GetItemRectSize().x;
      drawn.findingCellWidth = avail;
    }
  }
  ImGui::EndTable();
}

} // namespace

void SetRequirementsEngine(const RequirementsEngine& engine) {
  Engine() = engine;
}

const RequirementsEngine& GetRequirementsEngine() { return Engine(); }

void RefreshRequirementsInPlace(AppState& state) {
  if (Engine().refresh != nullptr && !state.requirements.empty())
    Engine().refresh(state);
}

const RequirementRowDrawn* RequirementRowDrawnForTest(uint64_t id) {
  const auto it = Drawn().find(id);
  return it == Drawn().end() ? nullptr : &it->second;
}

const RequirementGroupDrawn*
RequirementGroupDrawnForTest(const std::string& rule) {
  const auto it = GroupsDrawn().find(rule);
  return it == GroupsDrawn().end() ? nullptr : &it->second;
}

const std::string& RequirementsSummaryDrawnForTest() { return SummaryDrawn(); }

void DrawRequirementsPanel(AppState& state) {
  // The panel whose absence says the project states none.
  if (state.requirements.empty() || Engine().rows == nullptr)
    return;
  // A window that first appears after the dock homes were enforced would
  // float over the viewport: it goes where the Model panel is.
  if (ImGuiWindow* model = ImGui::FindWindowByName(kPanelModel);
      model != nullptr && model->DockId != 0)
    ImGui::SetNextWindowDockID(model->DockId, ImGuiCond_FirstUseEver);
  const bool visible = ImGui::Begin(kPanelRequirements, nullptr,
                                    ImGuiWindowFlags_NoFocusOnAppearing);
  if (!visible) {
    ImGui::End();
    return;
  }
  PanelHeading(kPanelRequirements);

  const nlohmann::json out = Engine().rows(state);
  const nlohmann::json& rows = out.at("requirements");
  const nlohmann::json& sum = out.at("summary");

  BackgroundJob* job = FindBackgroundJob(state, "requirements");
  if (job != nullptr) {
    // The bar every long operation draws (docs/ui/long-operations.md), and
    // with it the way to stop the check.
    JobProgress bar;
    bar.status = job->label;
    bar.fraction = job->fraction.load();
    bar.cancellable = job->cancellable;
    bar.cancelAsked = job->cancel.load();
    bar.cancelId = "###req_cancel";
    bar.cancelTip = "Stop checking: what was measured stays";
    if (DrawJobProgress(bar))
      CancelBackgroundJobs(state, "requirements");
  } else {
    if (ImGui::Button("Check###req_check"))
      Engine().check(state, ImGui::GetIO().KeyShift);
    if (ImGui::IsItemHovered())
      ImGui::SetTooltip(
          "Measure every requirement that is not current. A study whose "
          "inputs are unchanged answers from its stored result.\nShift: "
          "measure and run everything again.");
    // The ranges the requirements state, swept: offered when one bounds a
    // bare variable (docs/requirements/README.md#design-sweep).
    bool ranges = false;
    for (const req::Requirement& r : state.requirements)
      ranges = ranges || (r.Kind() == "expression" && r.bound.kind != "pass" &&
                          ExpressionEngine::Default().IsValidParameterName(
                              r.measure.value("expression", std::string())));
    if (ranges) {
      ImGui::SameLine();
      if (ImGui::Button("Sweep the ranges###req_sweep"))
        OpenDesignSweepFromRequirements(state);
      if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Regenerate copies of the model over the ranges "
                          "the requirements state, and find where it stops "
                          "building or meeting them. Changes nothing.");
    }
    int waitScript = 0;
    for (const nlohmann::json& row : rows) {
      const std::string st = row.value("state", std::string());
      if (row.at("measure").value("kind", std::string()) == "reported" &&
          st != "pass" && st != "fail")
        waitScript++;
    }
    ImGui::SameLine();
    // The rows' input hashes wait for the bodies' digests, taken off the
    // frame (docs/requirements/README.md#the-panel): every row "checking".
    if (sum.value("checking", 0) > 0) {
      SummaryDrawn() = "checking " + std::to_string(sum.value("checking", 0)) +
                       ": reading the model…";
      ImGui::TextDisabled("%s", SummaryDrawn().c_str());
    } else {
      char buf[256];
      std::snprintf(buf, sizeof buf,
                    "%d pass, %d fail, %d stale, %d unresolved, %d unchecked",
                    sum.value("pass", 0), sum.value("fail", 0),
                    sum.value("stale", 0), sum.value("unresolved", 0),
                    sum.value("unchecked", 0));
      std::string summaryLine = buf;
      if (waitScript > 0)
        summaryLine += waitScript == 1 ? " (1 waits for its script)"
                                       : " (" + std::to_string(waitScript) +
                                             " wait for their script)";
      SummaryDrawn() = summaryLine;
      ImGui::TextDisabled("%s", summaryLine.c_str());
    }
  }
  ImGui::Spacing();

  // The name takes what is left: a value or a bound clipped to "findi"
  // says nothing, and the name's tooltip and the finding line under it
  // give it back whole.
  Drawn().clear();
  GroupsDrawn().clear();
  std::vector<const nlohmann::json*> ungrouped;
  std::map<uint64_t, const nlohmann::json*> byId;
  for (const nlohmann::json& row : rows) {
    byId[row.value("id", uint64_t{0})] = &row;
    if (!row.contains("rule") || !row.at("rule").is_string() ||
        row.at("rule").get<std::string>().empty())
      ungrouped.push_back(&row);
  }
  if (!ungrouped.empty())
    DrawRequirementTable("###req_table", ungrouped, state);

  const nlohmann::json rules = out.value("rules", nlohmann::json::array());
  std::set<std::string> liveRules;
  for (const nlohmann::json& grp : rules) {
    const std::string rule = grp.value("rule", std::string());
    const std::string st = grp.value("state", std::string());
    liveRules.insert(rule);
    std::vector<const nlohmann::json*> grpRows;
    std::vector<uint64_t> grpIds;
    for (const nlohmann::json& idVal :
         grp.value("requirements", nlohmann::json::array())) {
      const uint64_t id = idVal.get<uint64_t>();
      grpIds.push_back(id);
      if (const auto it = byId.find(id); it != byId.end())
        grpRows.push_back(it->second);
    }
    if (auto it = LastGroupState().find(rule);
        it == LastGroupState().end() || it->second != st) {
      ImGui::SetNextItemOpen(st != "pass", ImGuiCond_Always);
      LastGroupState()[rule] = st;
    }
    ImGui::PushStyleColor(ImGuiCol_Text, StateColour(st));
    const std::string label = rule + " - " + st + " (" +
                              std::to_string(grpRows.size()) + ")###req_rule_" +
                              rule;
    const bool open = ImGui::CollapsingHeader(label.c_str());
    ImGui::PopStyleColor();
    GroupsDrawn()[rule] =
        RequirementGroupDrawn{rule, st, open, std::move(grpIds)};
    if (open && !grpRows.empty())
      DrawRequirementTable("###req_table_rule_" + rule, grpRows, state);
  }
  std::erase_if(LastGroupState(),
                [&](const auto& kv) { return !liveRules.contains(kv.first); });
  ImGui::End();
}

} // namespace ui
