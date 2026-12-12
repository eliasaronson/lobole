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
#include <unordered_map>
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

struct CachedRowView {
  const nlohmann::json* jsonRow = nullptr;
  uint64_t id = 0;
  std::string state;
  std::string stateText; // "pass (reported)" for a script's pass
  std::string rowLabel;
  std::string valueText;
  std::string boundText;
  std::string finding;
};

struct CachedGroupView {
  std::string rule;
  std::string state;
  std::string headerLabel;
  std::vector<size_t> rowIndices;
  std::vector<uint64_t> ids;
};

struct PanelViewCache {
  uint64_t version = ~0ull;
  const nlohmann::json* outPtr = nullptr;
  size_t rowsCount = 0;
  std::vector<CachedRowView> rows;
  std::vector<size_t> ungrouped;
  std::vector<CachedGroupView> groups;
  bool anyChecking = false;
  std::string summaryLine;
};

PanelViewCache& ViewCache() {
  static PanelViewCache cache;
  return cache;
}

void RebuildViewCache(const nlohmann::json& out, uint64_t version) {
  PanelViewCache& cache = ViewCache();
  cache.version = version;
  cache.outPtr = &out;
  cache.rows.clear();
  cache.ungrouped.clear();
  cache.groups.clear();

  const nlohmann::json& rows = out.at("requirements");
  const nlohmann::json& sum = out.at("summary");
  cache.rowsCount = rows.size();
  cache.rows.reserve(rows.size());
  std::unordered_map<uint64_t, size_t> indexById;
  indexById.reserve(rows.size());

  int waitScript = 0;
  for (const nlohmann::json& row : rows) {
    CachedRowView v;
    v.jsonRow = &row;
    v.id = row.value("id", uint64_t{0});
    v.state = row.value("state", std::string());
    const bool reported =
        row.at("measure").value("kind", std::string()) == "reported";
    // A pass on a script's word is not drawn as a measured one.
    v.stateText = reported && v.state == "pass" ? "pass (reported)" : v.state;
    v.rowLabel =
        row.value("name", std::string()) + "###req_row" + std::to_string(v.id);
    if (row.contains("value")) {
      const std::string unit = row.value("unit", std::string());
      v.valueText = Number(row.at("value").get<double>()) +
                    (unit.empty() ? "" : " " + unit);
    } else if (v.state == "pass" || v.state == "fail") {
      v.valueText = v.state == "pass" ? "clean" : "findings";
    }
    v.boundText = req::BoundText(row);
    for (const std::string& line : req::FindingLines(row))
      v.finding += (v.finding.empty() ? "" : "\n") + line;
    if (reported && v.state != "pass" && v.state != "fail")
      waitScript++;

    const size_t idx = cache.rows.size();
    indexById[v.id] = idx;
    if (!row.contains("rule") || !row.at("rule").is_string() ||
        row.at("rule").get<std::string>().empty())
      cache.ungrouped.push_back(idx);
    cache.rows.push_back(std::move(v));
  }

  cache.anyChecking = sum.value("checking", 0) > 0;
  if (cache.anyChecking) {
    cache.summaryLine = "checking " + std::to_string(sum.value("checking", 0)) +
                        ": reading the model…";
  } else {
    char buf[256];
    const int reportedPasses = sum.value("pass_reported", 0);
    std::snprintf(buf, sizeof buf, "%d pass, ", sum.value("pass", 0));
    cache.summaryLine = buf;
    if (reportedPasses > 0)
      cache.summaryLine +=
          std::to_string(reportedPasses) + " pass (reported), ";
    std::snprintf(buf, sizeof buf,
                  "%d fail, %d stale, %d unresolved, %d unchecked",
                  sum.value("fail", 0), sum.value("stale", 0),
                  sum.value("unresolved", 0), sum.value("unchecked", 0));
    cache.summaryLine += buf;
    if (waitScript > 0)
      cache.summaryLine += waitScript == 1 ? " (1 waits for its script)"
                                           : " (" + std::to_string(waitScript) +
                                                 " wait for their script)";
  }

  if (const auto rulesIt = out.find("rules");
      rulesIt != out.end() && rulesIt->is_array()) {
    cache.groups.reserve(rulesIt->size());
    for (const nlohmann::json& grp : *rulesIt) {
      CachedGroupView g;
      g.rule = grp.value("rule", std::string());
      g.state = grp.value("state", std::string());
      if (const auto idsIt = grp.find("requirements");
          idsIt != grp.end() && idsIt->is_array()) {
        g.ids.reserve(idsIt->size());
        g.rowIndices.reserve(idsIt->size());
        for (const nlohmann::json& idVal : *idsIt) {
          const uint64_t id = idVal.get<uint64_t>();
          g.ids.push_back(id);
          if (const auto it = indexById.find(id); it != indexById.end())
            g.rowIndices.push_back(it->second);
        }
      }
      std::string shown = g.state;
      if (const int n = grp.value("pass_reported", 0); n > 0)
        shown += " (" + std::to_string(n) + " reported)";
      g.headerLabel = g.rule + " - " + shown + " (" +
                      std::to_string(g.rowIndices.size()) + ")###req_rule_" +
                      g.rule;
      cache.groups.push_back(std::move(g));
    }
  }
}

void DrawRequirementTable(const std::string& tableId,
                          const std::vector<size_t>& rowIndices,
                          const std::vector<CachedRowView>& allRows,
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
  for (const size_t idx : rowIndices) {
    const CachedRowView& rv = allRows[idx];
    const nlohmann::json& row = *rv.jsonRow;
    const std::string& st = rv.state;
    RequirementRowDrawn& drawn = Drawn()[rv.id];
    ImGui::TableNextRow();
    ImGui::TableNextColumn();
    drawn.state = rv.stateText;
    ImGui::TextColored(StateColour(st), "%s", rv.stateText.c_str());
    ImGui::TableNextColumn();
    ImGui::Selectable(rv.rowLabel.c_str(), false,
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
      if (!rv.finding.empty())
        tip += "\n" + rv.finding;
      if (row.contains("checked_at"))
        tip += "\nchecked " + row.at("checked_at").get<std::string>() +
               " (revision " +
               std::to_string(row.value("evidence_revision", 0)) + ")";
      ImGui::SetTooltip("%s", tip.c_str());
    }
    ImGui::TableNextColumn();
    drawn.value = rv.valueText;
    drawn.valueCellWidth = ImGui::GetContentRegionAvail().x;
    drawn.valueTextWidth = ImGui::CalcTextSize(drawn.value.c_str()).x;
    if (drawn.value.empty())
      ImGui::TextDisabled("-");
    else
      ImGui::TextUnformatted(drawn.value.c_str());
    ImGui::TableNextColumn();
    ImGui::TextUnformatted(rv.boundText.c_str());
    if (!rv.finding.empty()) {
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
      ImGui::TextUnformatted(rv.finding.c_str());
      ImGui::PopTextWrapPos();
      ImGui::PopStyleColor();
      ImGui::PopClipRect();
      drawn.finding = rv.finding;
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

  const nlohmann::json& out = Engine().rows(state);
  const uint64_t rev =
      Engine().rowsVersion != nullptr ? Engine().rowsVersion() : 0;
  PanelViewCache& cache = ViewCache();
  if (rev == 0 || cache.version != rev || cache.outPtr != &out ||
      cache.rowsCount != out.at("requirements").size())
    RebuildViewCache(out, rev);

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
    ImGui::SameLine();
    SummaryDrawn() = cache.summaryLine;
    ImGui::TextDisabled("%s", cache.summaryLine.c_str());
  }
  ImGui::Spacing();

  // The name takes what is left: a value or a bound clipped to "findi"
  // says nothing, and the name's tooltip and the finding line under it
  // give it back whole.
  Drawn().clear();
  GroupsDrawn().clear();
  if (!cache.ungrouped.empty())
    DrawRequirementTable("###req_table", cache.ungrouped, cache.rows, state);

  std::set<std::string> liveRules;
  for (const CachedGroupView& grp : cache.groups) {
    liveRules.insert(grp.rule);
    if (auto it = LastGroupState().find(grp.rule);
        it == LastGroupState().end() || it->second != grp.state) {
      ImGui::SetNextItemOpen(grp.state != "pass", ImGuiCond_Always);
      LastGroupState()[grp.rule] = grp.state;
    }
    ImGui::PushStyleColor(ImGuiCol_Text, StateColour(grp.state));
    const bool open = ImGui::CollapsingHeader(grp.headerLabel.c_str());
    ImGui::PopStyleColor();
    GroupsDrawn()[grp.rule] =
        RequirementGroupDrawn{grp.rule, grp.state, open, grp.ids};
    if (open && !grp.rowIndices.empty())
      DrawRequirementTable("###req_table_rule_" + grp.rule, grp.rowIndices,
                           cache.rows, state);
  }
  std::erase_if(LastGroupState(),
                [&](const auto& kv) { return !liveRules.contains(kv.first); });
  ImGui::End();
}

} // namespace ui
