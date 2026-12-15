// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/VariablesPanel.h"
#include "ui/CatalogActions.h"
#include "ui/DesignSweepPanel.h"
#include "ui/LiteralsPanel.h"
#include "ui/PartSources.h" // DrawPartSourceSection
#include "ui/SheetMetalActions.h"
#include "ui/TablesPanel.h"
#include "ui/ToleranceActions.h"
#include "ui/Widgets.h"

#include "ui/DockLayout.h" // PanelHeading
#include "ui/ExprComplete.h"
#include "ui/PanelLayout.h"
#include "ui/PanelTitles.h"

#include "common/Logger.h"
#include "core/Command.h"
#include "core/Document.h"
#include "core/Units.h"
#include "ui/VariableActions.h"

#include "IconsFontAwesome6.h"
#include "imgui.h"
#include "imgui_internal.h"

#include <algorithm>
#include <cfloat>
#include <cstdio>
#include <cstring>
#include <map>
#include <string>
#include <vector>

namespace ui {

namespace {

// Persistent text for whichever cell is being edited. Every cell renders an
// InputText each frame, but only the active cell uses this buffer (claimed on
// activation); the rest are fed a per-frame temp seeded from the model, which
// is fine because ImGui keeps its own state for the active widget only.
struct CellEdit {
  std::string fieldId;
  char buf[256] = {};
};

// One editable row: a parameter plus which scope it lives in (Phase V). Project
// variables are shared by every part; part variables are the active document's
// local scope and shadow a same-named project var.
struct VarRow {
  Parameter param;
  bool isProject = true;
};

// A name no project OR active-part variable uses (var1, var2, ...).
std::string FreshName(const AppState& state) {
  for (int i = 1;; i++) {
    std::string name = "var" + std::to_string(i);
    const bool taken =
        FindProjectParameter(state, name) != nullptr ||
        (state.document && state.document->FindParameter(name) != nullptr);
    if (!taken)
      return name;
  }
}

// Document units (U13e). Here rather than in Preferences because they are a
// property of the DOCUMENT, not of the reader — Preferences would make a
// part authored in inches show as millimetres to whoever opened it next.
// This panel is already where the document's own parameters live.
//
// Display only: storage is millimetres, grams and degrees whatever these
// say, so changing one cannot move a vertex — which is also why it does not
// bump the document version. It is one undo step (SetUnitsCommand) and marks
// the project dirty, since it is written to the file.
void DrawUnitsSection(AppState& state, Document& doc) {
  if (!SectionHeader("Units###units_header"))
    return;

  units::System sys = doc.Units();
  bool changed = false;

  const auto combo = [&](const char* label, const char* id,
                         const std::vector<const char*>& names,
                         const char* current, auto&& apply) {
    LeftLabel(label);
    ImGui::SetNextItemWidth(-FLT_MIN);
    if (ImGui::BeginCombo(id, current)) {
      for (const char* n : names)
        if (ImGui::Selectable(n, std::strcmp(n, current) == 0)) {
          apply(n);
          changed = true;
        }
      ImGui::EndCombo();
    }
  };

  combo("Length", "###units_length", units::LengthNames(),
        units::ToString(sys.length), [&](const char* n) {
          // The parser refuses rather than substitutes, and these strings
          // come straight from its own name list — so a false here is a bug
          // in that pairing, not bad input.
          if (!units::LengthFromString(n, sys.length))
            LOG_ERROR("units: unknown length '{}'", n);
        });
  combo("Mass", "###units_mass", units::MassNames(), units::ToString(sys.mass),
        [&](const char* n) {
          if (!units::MassFromString(n, sys.mass))
            LOG_ERROR("units: unknown mass '{}'", n);
        });
  combo("Angle", "###units_angle", units::AngleNames(),
        units::ToString(sys.angle), [&](const char* n) {
          if (!units::AngleFromString(n, sys.angle))
            LOG_ERROR("units: unknown angle '{}'", n);
        });

  if (changed) {
    // Not a version bump — units are display-only, and bumping would mark
    // every solved study stale over a change that moves nothing — but a
    // saved change all the same, and an undoable one: the command moves the
    // save stamp.
    if (state.commands && state.document.get() == &doc)
      state.commands->Execute(std::make_unique<SetUnitsCommand>(sys), doc);
  }
  ImGui::Spacing();
}

std::string FormatCoordValuesSummary(const std::vector<VarRow>& rows,
                                     const FoldedVarEntry& g, bool* anyError) {
  std::string out;
  *anyError = false;
  bool first = true;
  for (int a = 0; a < 3; a++) {
    const int idx = g.axisIndices[static_cast<size_t>(a)];
    if (!first)
      out += ", ";
    first = false;
    if (idx < 0) {
      out += "-";
      continue;
    }
    const Parameter& p = rows[static_cast<size_t>(idx)].param;
    if (!p.error.empty()) {
      *anyError = true;
      out += "err";
    } else {
      char buf[32];
      std::snprintf(buf, sizeof(buf), "%.6g", p.value);
      out += buf;
    }
  }
  return out;
}

bool DrawFoldToggle(const char* id, bool defaultOpen = false) {
  ImGuiWindow* window = ImGui::GetCurrentWindow();
  ImGuiContext& g = *GImGui;
  (void)g;
  ImGuiStorage* storage = window->DC.StateStorage;
  const ImGuiID did = window->GetID(id);
  bool open = storage->GetInt(did, defaultOpen ? 1 : 0) != 0;
  const float fs = ImGui::GetFontSize();
  const float w = fs * 1.15f;
  const ImVec2 pos = window->DC.CursorPos;
  const ImRect bb(pos, ImVec2(pos.x + w, pos.y + ImGui::GetFrameHeight()));
  ImGui::ItemSize(bb, ImGui::GetStyle().FramePadding.y);
  if (ImGui::ItemAdd(bb, did)) {
    bool hovered = false, held = false;
    if (ImGui::ButtonBehavior(bb, did, &hovered, &held)) {
      open = !open;
      storage->SetInt(did, open ? 1 : 0);
      ImGui::MarkItemEdited(did);
    }
    const char* chevron = open ? ICON_FA_CHEVRON_DOWN : ICON_FA_CHEVRON_RIGHT;
    const ImVec2 cs = ImGui::CalcTextSize(chevron);
    window->DrawList->AddText(
        ImVec2(bb.Min.x + (w - cs.x) * 0.5f,
               bb.Min.y + (bb.GetHeight() - fs) * 0.5f),
        ImGui::GetColorU32(hovered ? ImGuiCol_Text : ImGuiCol_TextDisabled),
        chevron);
  }
  IMGUI_TEST_ENGINE_ITEM_INFO(did, id,
                              g.LastItemData.StatusFlags |
                                  ImGuiItemStatusFlags_Openable |
                                  (open ? ImGuiItemStatusFlags_Opened : 0));
  return open;
}

} // namespace

std::vector<FoldedVarEntry> FoldCoordinateVariables(
    const std::vector<std::pair<std::string, bool>>& items) {
  struct Key {
    bool isProject = true;
    std::string prefix;
    bool operator<(const Key& o) const {
      if (isProject != o.isProject)
        return isProject > o.isProject;
      return prefix < o.prefix;
    }
  };
  struct Bucket {
    int count = 0;
    std::array<int, 3> axisIndices{-1, -1, -1};
  };
  std::map<Key, Bucket> buckets;
  for (int i = 0; i < static_cast<int>(items.size()); i++) {
    std::string_view pfx;
    int axis = -1;
    if (!ParseCoordVarName(items[static_cast<size_t>(i)].first, pfx, axis))
      continue;
    Key k{items[static_cast<size_t>(i)].second, std::string(pfx)};
    Bucket& b = buckets[k];
    if (b.axisIndices[static_cast<size_t>(axis)] < 0) {
      b.axisIndices[static_cast<size_t>(axis)] = i;
      b.count++;
    }
  }

  std::vector<FoldedVarEntry> out;
  std::map<Key, bool> emitted;
  for (int i = 0; i < static_cast<int>(items.size()); i++) {
    std::string_view pfx;
    int axis = -1;
    if (ParseCoordVarName(items[static_cast<size_t>(i)].first, pfx, axis)) {
      Key k{items[static_cast<size_t>(i)].second, std::string(pfx)};
      const Bucket& b = buckets[k];
      if (b.count >= 2 && b.axisIndices[static_cast<size_t>(axis)] == i) {
        if (!emitted[k]) {
          emitted[k] = true;
          FoldedVarEntry e;
          e.isGroup = true;
          e.isProject = k.isProject;
          e.prefix = k.prefix;
          e.axisIndices = b.axisIndices;
          out.push_back(std::move(e));
        }
        continue;
      }
      if (b.count >= 2)
        continue;
    }
    FoldedVarEntry e;
    e.isGroup = false;
    e.isProject = items[static_cast<size_t>(i)].second;
    e.scalarIndex = i;
    out.push_back(std::move(e));
  }
  return out;
}

void DrawVariablesPanel(AppState& state) {
  // A secondary tab must never steal the shared node from Model on its
  // first appearance (fresh layout builds select the last-appearing tab).
  ImGui::Begin(kPanelVariables, nullptr, ImGuiWindowFlags_NoFocusOnAppearing);
  PanelHeading(kPanelVariables);
  DrawSheetMetalSection(state);
  DrawTolerancesSection(state);
  DrawPrintProcessSection(state);
  DrawPartSourceSection(state);
  DrawCatalogSection(state);
  DrawTablesSection(state);
  DrawLiteralsSection(state);
  // NOT `if (!state.document) return`, which is what this did until
  // 2026-09-01 — the same defect that made File > Save a silent no-op
  // everywhere but a part tab. `state.document` is NULL on an assembly or a
  // drawing tab, and PROJECT variables live on the AppState, are undoable
  // ACROSS tabs and drive every part. Bailing here made the one scope that
  // spans the project uneditable from two of the three kinds of tab, with a
  // blank panel and no reason given.
  //
  // Only the part-local half needs a document, so only the part-local half
  // asks for one. The units section does too: units are a property of a
  // document, not of the project.
  Document* doc = state.document.get();

  if (doc)
    DrawUnitsSection(state, *doc);

  static CellEdit edit;
  // Rename/delete refusals; shown under the table until the next action.
  static std::string actionError;

  // Add defaults to PROJECT scope (VD2: define a driving dimension once).
  if (ImGui::Button("+ Add variable")) {
    SetProjectVariable(state, FreshName(state), "0", "");
    actionError.clear();
  }

  // Full-width editable cell. Returns the committed text when this cell just
  // finished an edit, nullptr otherwise.
  // `complete` opts the cell into variable completion: right for a
  // definition (height = width * 2), wrong for the name being defined and
  // noise in a comment.
  const auto cellInput = [&](const char* id, const std::string& current,
                             float width = -FLT_MIN,
                             bool complete = false) -> const char* {
    const bool editing = edit.fieldId == id;
    char tmp[sizeof(edit.buf)];
    snprintf(tmp, sizeof(tmp), "%s", current.c_str());
    ImGui::SetNextItemWidth(width);
    char* text = editing ? edit.buf : tmp;
    bool activated = false;
    bool left = false;
    if (complete) {
      const ExprFieldEvents ev =
          ExprCompletingInput(state, id, text, sizeof(edit.buf));
      activated = ev.activated;
      left = ev.left;
    } else {
      ImGui::InputText(id, text, sizeof(edit.buf));
      activated = ImGui::IsItemActivated();
      left = ImGui::IsItemDeactivatedAfterEdit();
    }
    if (activated) {
      edit.fieldId = id;
      snprintf(edit.buf, sizeof(edit.buf), "%s", current.c_str());
    }
    if (editing && left) {
      edit.fieldId.clear();
      return edit.buf;
    }
    return nullptr;
  };

  // Redefine a variable in its scope (project or part-local).
  const auto setVar = [&](const VarRow& r, const std::string& expr,
                          const std::string& comment) {
    if (r.isProject) {
      SetProjectVariable(state, r.param.name, expr, comment);
    } else {
      state.commands->Execute(
          std::make_unique<SetVariableCommand>(r.param.name, expr, comment),
          *doc);
    }
  };

  // Named, not "##": a hidden-label table is an unaddressable ID scope, so
  // every cell inside it could only be reached by a "**" wildcard crawl —
  // which the test engine can take minutes over. `//Variables/###vars_table/
  // ###var_expr_project_len` resolves directly.
  // The table ADAPTS instead of truncating. Six columns in a 210 px dock
  // gave every header about 35 px, which rendered as "Sco… N… E… V C…" — a
  // header row that names nothing is worse than no header row. So: Scope
  // becomes a one-glyph badge (its two values are "P" and "L"), Comment
  // appears only when there is room for it, and "Expression" shortens to
  // "Expr" when there is not. Widen the dock and the full table comes back.
  const float availW = ImGui::GetContentRegionAvail().x;
  const bool wide = availW >= ImGui::GetFontSize() * 30.0f;
  const int columns = wide ? 6 : 2;
  if (ImGui::BeginTable("###vars_table", columns,
                        ImGuiTableFlags_Resizable | ImGuiTableFlags_RowBg |
                            ImGuiTableFlags_BordersInnerV |
                            ImGuiTableFlags_SizingStretchProp)) {
    // Blank header: the column is a badge, and "Scope" never fitted anyway.
    ImGui::TableSetupColumn("###scope", ImGuiTableColumnFlags_WidthFixed,
                            ImGui::GetFontSize() * 1.2f);
    ImGui::TableSetupColumn("Name", ImGuiTableColumnFlags_WidthStretch, 0.8f);
    if (wide) {
      ImGui::TableSetupColumn("Expression", ImGuiTableColumnFlags_WidthStretch,
                              1.4f);
      ImGui::TableSetupColumn("Value", ImGuiTableColumnFlags_WidthStretch,
                              0.7f);
      ImGui::TableSetupColumn("Comment", ImGuiTableColumnFlags_WidthStretch,
                              1.0f);
      // Sweep and delete, side by side.
      ImGui::TableSetupColumn("###del", ImGuiTableColumnFlags_WidthFixed,
                              ImGui::GetFontSize() * 3.2f);
      ImGui::TableHeadersRow(); // a header row of "N… E… V…" helps nobody
    }

    // Where each field goes. WIDE is a real table row, one column per
    // field. NARROW is two rows of two columns — badge + name, then the
    // expression and its value underneath — because five columns in a
    // 210 px dock leave 30 px each, and a 30 px name field is not a field.
    // Same reasoning as LeftLabel: when it will not fit beside, stack it.
    const auto cell = [&](int field) {
      if (wide) {
        ImGui::TableSetColumnIndex(field);
        return;
      }
      switch (field) {
      case 0: // badge, first cell of row A
        ImGui::TableSetColumnIndex(0);
        break;
      case 1: // name, rest of row A
        ImGui::TableSetColumnIndex(1);
        break;
      case 3: // "= 60" beside the name
        ImGui::SameLine();
        break;
      case 2: // the expression opens row B
        ImGui::TableNextRow();
        ImGui::TableSetColumnIndex(1);
        break;
      default: // delete, at the end of row B
        ImGui::SameLine();
        break;
      }
    };

    const auto drawScopeBadge = [&](bool isProject) {
      cell(0);
      ImGui::TextDisabled("%s", isProject ? "P" : "L");
      if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", isProject
                                    ? "Project variable — shared by every part"
                                    : "Local to this part — shadows a project "
                                      "variable of the same name");
    };

    const auto drawVarExprCell = [&](const VarRow& vr, float width) {
      const Parameter& vp = vr.param;
      const std::string exprId = std::string("###var_expr") +
                                 (vr.isProject ? "_project_" : "_part_") +
                                 vp.name;
      const bool err = !vp.error.empty();
      if (err)
        ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.95f, 0.45f, 0.45f, 1.0f));
      if (const char* text = cellInput(exprId.c_str(), vp.expression, width,
                                       /*complete=*/true)) {
        if (vp.expression != text) {
          setVar(vr, text, vp.comment);
          actionError.clear();
        }
      }
      if (err) {
        ImGui::PopStyleColor();
        if (ImGui::IsItemHovered())
          ImGui::SetTooltip("%s", vp.error.c_str());
      }
    };

    const auto drawScalarRow = [&](const VarRow& r, bool indented) {
      const Parameter& p = r.param;
      ImGui::TableNextRow();
      // Every cell carries a STABLE NAME instead of sitting in a PushID(i)
      // scope behind a "##" label. Both of those leave a widget reachable
      // only by numeric id (docs/ui/testing.md#making-a-widget-addressable),
      // and between them this panel could not be clicked by a test or an agent
      // at all — which is why a whole workstream had zero GUI coverage. The
      // scope is in the id because a part variable is allowed to shadow a
      // project one, so the name alone is not unique.
      const std::string rowId =
          std::string(r.isProject ? "_project_" : "_part_") + p.name;
      const std::string nameId = "###var_name" + rowId;
      const std::string commentId = "###var_comment" + rowId;
      const std::string delId = "x###var_del" + rowId;

      drawScopeBadge(r.isProject);

      // Name — commits a rename (rewrites referencing expressions).
      cell(1);
      if (indented) {
        ImGui::Dummy(ImVec2(ImGui::GetFontSize() * 1.1f, 0.0f));
        ImGui::SameLine(0.0f, 0.0f);
      }
      // The evaluated value sits beside the name when narrow, so the name
      // field gives it room; the expression below gets the whole row.
      const float nameWidth = wide ? -FLT_MIN : -(ImGui::GetFontSize() * 3.5f);
      if (const char* text = cellInput(nameId.c_str(), p.name, nameWidth)) {
        const std::string newName = text;
        if (!newName.empty() && newName != p.name) {
          const bool ok =
              r.isProject ? RenameProjectVariable(state, p.name, newName)
                          : RenamePartVariable(state, *doc, p.name, newName);
          if (ok) {
            actionError.clear();
          } else {
            actionError = "Cannot rename '" + p.name + "' to '" + newName +
                          "': invalid or already-used name.";
          }
        }
      }

      // Value — read-only result of the last evaluation. In a narrow panel
      // this sits beside the name ("length = 60"), which is how a person
      // reads a variable anyway; the expression gets the row below.
      const bool hasError = !p.error.empty();
      cell(3);
      if (hasError) {
        ImGui::TextColored(ImVec4(0.95f, 0.45f, 0.45f, 1.0f), "%s",
                           p.error.c_str());
        if (ImGui::IsItemHovered()) // the reason is longer than the column
          ImGui::SetTooltip("%s", p.error.c_str());
      } else {
        ImGui::Text("%.6g", p.value);
      }

      // Expression — commits a redefinition.
      cell(2);
      const float exprWidth =
          wide ? -FLT_MIN
               : -(SmallButtonReserve("x") + SmallButtonReserve("..."));
      drawVarExprCell(r, exprWidth);

      // Comment — only shown when the panel is wide enough to hold it.
      if (wide) {
        cell(4);
        if (const char* text = cellInput(commentId.c_str(), p.comment)) {
          if (p.comment != text)
            setVar(r, p.expression, text);
        }
      }

      // Sweep — the design sweep over this variable's range
      // (docs/requirements/README.md#design-sweep), on copies.
      cell(wide ? 5 : 9);
      if (ImGui::SmallButton(("...###var_sweep" + rowId).c_str()))
        OpenDesignSweepForVariable(
            state, p.name,
            r.isProject || state.activePart < 0
                ? 0
                : state.parts[static_cast<size_t>(state.activePart)].id);
      if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Sweep... -- regenerate copies of the model over a "
                          "range of '%s' and find where it breaks. Changes "
                          "nothing.",
                          p.name.c_str());
      ImGui::SameLine();

      // Delete — refused (with the referencing list) while referenced.
      if (ImGui::SmallButton(delId.c_str())) {
        std::vector<std::string> refs;
        const bool ok = r.isProject
                            ? RemoveProjectVariable(state, p.name, &refs)
                            : RemovePartVariable(state, *doc, p.name, &refs);
        if (ok) {
          actionError.clear();
        } else {
          actionError = "Cannot delete '" + p.name + "' — referenced by";
          for (const std::string& r2 : refs)
            actionError += " " + r2 + ",";
          if (!refs.empty())
            actionError.back() = '.';
        }
      }
    };

    // Copy: command execution below mutates the tables mid-loop. Project
    // variables first (the default scope), then the active part's local ones.
    std::vector<VarRow> rows;
    std::vector<std::pair<std::string, bool>> rowKeys;
    for (const Parameter& p : state.projectParameters) {
      rows.push_back({p, true});
      rowKeys.push_back({p.name, true});
    }
    if (doc)
      for (const Parameter& p : doc->GetParameters()) {
        rows.push_back({p, false});
        rowKeys.push_back({p.name, false});
      }
    const std::vector<FoldedVarEntry> entries =
        FoldCoordinateVariables(rowKeys);

    for (const FoldedVarEntry& entry : entries) {
      if (!entry.isGroup) {
        drawScalarRow(rows[static_cast<size_t>(entry.scalarIndex)], false);
        continue;
      }

      ImGui::TableNextRow();
      drawScopeBadge(entry.isProject);

      const std::string groupId =
          std::string(entry.isProject ? "_project_" : "_part_") + entry.prefix;
      const std::string toggleId = "###var_group" + groupId;

      cell(1);
      const bool open = DrawFoldToggle(toggleId.c_str(), false);
      ImGui::SameLine(0.0f, 2.0f);
      ImGui::AlignTextToFramePadding();

      bool anyError = false;
      const std::string summary =
          FormatCoordValuesSummary(rows, entry, &anyError);
      if (anyError)
        ImGui::TextColored(ImVec4(0.95f, 0.45f, 0.45f, 1.0f), "%s",
                           entry.prefix.c_str());
      else
        ImGui::TextUnformatted(entry.prefix.c_str());
      if (ImGui::IsItemHovered()) {
        std::string tip;
        for (int a = 0; a < 3; a++) {
          const int idx = entry.axisIndices[static_cast<size_t>(a)];
          if (idx < 0)
            continue;
          const Parameter& p = rows[static_cast<size_t>(idx)].param;
          if (!tip.empty())
            tip += '\n';
          if (!p.error.empty()) {
            tip += p.name + " = " + p.error;
          } else {
            char buf[32];
            std::snprintf(buf, sizeof(buf), "%.6g", p.value);
            tip += p.name + " = " + buf + "  (" + p.expression + ")";
          }
        }
        ImGui::SetTooltip("%s", tip.c_str());
      }

      cell(3);
      if (anyError)
        ImGui::TextColored(ImVec4(0.95f, 0.45f, 0.45f, 1.0f), "%s",
                           summary.c_str());
      else if (wide)
        ImGui::TextUnformatted(summary.c_str());
      else
        ImGui::TextDisabled("(%s)", summary.c_str());

      cell(2);
      if (open) {
        ImGui::TextDisabled("_x / _y / _z");
      } else {
        int nAxes = 0;
        for (int idx : entry.axisIndices)
          if (idx >= 0)
            nAxes++;
        const float innerGap = 2.0f;
        const float groupGap = ImGui::GetStyle().ItemSpacing.x;
        const float labelW = ImGui::CalcTextSize("X").x + innerGap;
        const float availCellW = ImGui::GetContentRegionAvail().x;
        const float totalOverhead =
            labelW * nAxes + groupGap * std::max(0, nAxes - 1);
        const float axisW =
            std::max(ImGui::GetFontSize() * 2.4f,
                     (availCellW - totalOverhead) / std::max(1, nAxes));
        static constexpr const char* kAxisLbl[3] = {"X", "Y", "Z"};
        int placed = 0;
        for (int a = 0; a < 3; a++) {
          const int idx = entry.axisIndices[static_cast<size_t>(a)];
          if (idx < 0)
            continue;
          const VarRow& mr = rows[static_cast<size_t>(idx)];
          if (placed > 0)
            ImGui::SameLine();
          placed++;
          ImGui::AlignTextToFramePadding();
          ImGui::TextDisabled("%s", kAxisLbl[a]);
          ImGui::SameLine(0.0f, innerGap);
          drawVarExprCell(mr, axisW);
        }
      }

      if (wide) {
        cell(4);
        std::string sharedComment;
        for (int a = 0; a < 3; a++) {
          const int idx = entry.axisIndices[static_cast<size_t>(a)];
          if (idx >= 0 &&
              !rows[static_cast<size_t>(idx)].param.comment.empty()) {
            sharedComment = rows[static_cast<size_t>(idx)].param.comment;
            break;
          }
        }
        if (!sharedComment.empty())
          ImGui::TextDisabled("%s", sharedComment.c_str());
        cell(5);
      }

      if (open) {
        for (int a = 0; a < 3; a++) {
          const int idx = entry.axisIndices[static_cast<size_t>(a)];
          if (idx >= 0)
            drawScalarRow(rows[static_cast<size_t>(idx)], true);
        }
      }
    }
    ImGui::EndTable();
  }

  if (!actionError.empty()) {
    ImGui::PushTextWrapPos(0.0f);
    ImGui::TextColored(ImVec4(0.95f, 0.45f, 0.45f, 1.0f), "%s",
                       actionError.c_str());
    ImGui::PopTextWrapPos();
  }

  ImGui::End();
}

} // namespace ui
