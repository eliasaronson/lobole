// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/HarnessDrawing.h"

#include "core/Occurrence.h"
#include "core/drawing/DrawingDimension.h"
#include "core/drawing/HarnessLayout.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/DocumentSlots.h"
#include "ui/DrawingActions.h"
#include "ui/RouteActions.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <iterator>

namespace ui {

namespace {

namespace hz = drawing::harness;

// The laid-out tree of a harness view, or nullopt with `why`.
std::optional<hz::Layout> LayoutOf(AppState& state, const DrawingView& view,
                                   std::string* why) {
  const Route* r =
      HarnessRoute(state, view.sourceDocId, view.harness.route, why);
  if (r == nullptr)
    return std::nullopt;
  const auto in = hz::InputOf(*r, why);
  if (!in)
    return std::nullopt;
  return hz::Lay(*in, view.harness.root, why);
}

// A table note's box, from its text: what stacking the tables measures.
glm::dvec2 TableSize(const std::string& text) {
  drawing::ResolvedNote n;
  n.text = text;
  n.pos = glm::dvec2(0.0);
  glm::dvec2 mn, mx;
  drawing::NoteBox(n, mn, mx);
  return mx - mn;
}

constexpr double kGapMM = 8.0;      // between the drawing and the tables
constexpr double kTableGapMM = 4.0; // between two tables

} // namespace

const Route* HarnessRoute(AppState& state, uint64_t assemblySlot,
                          uint64_t routeId, std::string* why) {
  AssemblyDocument* a = AssemblyDocById(state, assemblySlot);
  if (a == nullptr) {
    *why = "a harness view draws a route of an assembly, and its source is "
           "not one";
    return nullptr;
  }
  const Route* r = a->FindRouteById(routeId);
  if (r == nullptr) {
    *why = "route " + std::to_string(routeId) +
           " is no longer in the source assembly";
    return nullptr;
  }
  if (!r->solved && r->error.empty()) {
    // Never solved this session (its assembly was not shown): solved where
    // its occurrences stand, as a variable's edit solves it -- or, while a
    // heavy feature builds, once it lands (the drawing's requests wait for
    // that: ui::ReadsRoutes).
    if (SyncRoutes(state, *a, assemblySlot).deferred) {
      *why = "route '" + r->name +
             "' is solved once the heavy features still building land";
      return nullptr;
    }
    r = a->FindRouteById(routeId);
  }
  // A run whose solve is deferred is the one before the edit: drawn until
  // the solve lands (it bumps the assembly's version, so the view redraws);
  // a request for the sheet waits for it (ui::ReadsRoutes).
  if (r == nullptr || !r->solved) {
    *why = "route '" + (r ? r->name : std::to_string(routeId)) +
           "' has no solved run" +
           (r && !r->error.empty() ? ": " + r->error : std::string());
    return nullptr;
  }
  return r;
}

std::optional<drawing::SheetView>
HarnessSheetView(AppState& state, const DrawingView& view, std::string* why) {
  const auto layout = LayoutOf(state, view, why);
  if (!layout)
    return std::nullopt;
  const hz::Drawn d = hz::Draw(*layout, view.position, view.scale.value);
  drawing::SheetView sv;
  sv.viewId = view.id;
  sv.extras = d.graphics;
  sv.bboxMin = d.lo;
  sv.bboxMax = d.hi;
  sv.hasGeometry = d.lo.x <= d.hi.x;
  sv.solvedSourceVersion = DrawingSourceVersion(state, view.sourceDocId);
  sv.projectionStats.projectionHit = true; // nothing was projected
  return sv;
}

bool HarnessBox(AppState& state, const DrawingView& view, glm::dvec2& lo,
                glm::dvec2& hi) {
  std::string why;
  const auto layout = LayoutOf(state, view, &why);
  if (!layout)
    return false;
  lo = layout->lo;
  hi = layout->hi;
  return true;
}

std::string HarnessTableText(AppState& state, const DrawingView* view,
                             NoteTable table, const std::string& caption,
                             std::string* why) {
  if (view == nullptr || !view->harness.on) {
    *why = std::string("a ") + NoteTableToString(table) +
           " table is a harness view's loom: give it `view`, a harness view";
    return {};
  }
  const Route* r =
      HarnessRoute(state, view->sourceDocId, view->harness.route, why);
  if (r == nullptr)
    return {};
  return table == NoteTable::Wires ? hz::WireTableText(*r, caption, why)
                                   : hz::SpoolTableText(*r, caption, why);
}

std::vector<std::pair<uint64_t, std::string>>
HarnessRoutes(AppState& state, uint64_t assemblySlot) {
  std::vector<std::pair<uint64_t, std::string>> out;
  if (const AssemblyDocument* a = AssemblyDocById(state, assemblySlot))
    for (const Route& r : a->GetRoutes())
      if (r.kind != RouteKind::Rigid)
        out.emplace_back(r.id, r.name);
  return out;
}

std::vector<std::pair<uint64_t, std::string>>
HarnessEnds(AppState& state, uint64_t assemblySlot, uint64_t routeId) {
  std::vector<std::pair<uint64_t, std::string>> out;
  std::string why;
  const Route* r = HarnessRoute(state, assemblySlot, routeId, &why);
  if (r == nullptr)
    return out;
  const auto in = hz::InputOf(*r, &why);
  if (!in)
    return out;
  for (const uint64_t id : hz::Ends(*in)) {
    const RouteNode* n = r->FindNode(id);
    out.emplace_back(id, n != nullptr && !n->name.empty()
                             ? n->name
                             : "node " + std::to_string(id));
  }
  return out;
}

namespace {

// A harness placed on `sheet`, worked out to the last number before any of
// it is added: what AddHarnessView adds and WhyHarnessRefused asks.
struct HarnessPlan {
  const Route* route = nullptr;
  uint64_t root = 0;
  std::optional<hz::Layout> layout;
  std::string wires, spools; // table texts; empty without tables
  glm::dvec2 wiresAt{0.0}, spoolsAt{0.0};
  double scale = 0.0;
  glm::dvec2 position{0.0};
};

bool PlanHarness(AppState& state, const HarnessRequest& req, const Sheet& sheet,
                 HarnessPlan& plan, std::string* why) {
  const Route* r = HarnessRoute(state, req.assemblySlot, req.route, why);
  if (r == nullptr)
    return false;
  plan.route = r;
  const auto in = hz::InputOf(*r, why);
  if (!in)
    return false;
  const auto root = hz::FindNode(*in, req.root);
  if (!root) {
    std::string ends;
    for (const uint64_t e : hz::Ends(*in))
      ends += (ends.empty() ? "" : ", ") + hz::NodeLabel(*in, e);
    *why = "route '" + r->name + "' has no node '" + req.root +
           "'; a harness is laid out from one of its ends: " + ends;
    return false;
  }
  const auto layout = hz::Lay(*in, *root, why);
  if (!layout) {
    *why = "route '" + r->name + "': " + *why;
    return false;
  }
  if (req.scale && !(*req.scale > 0.0)) {
    *why = "scale must be positive";
    return false;
  }
  // The loom's tables: the wires standing on the title block, the spools
  // above them -- or beside them, when the two do not stand one above the
  // other.
  const SheetChrome chrome = ChromeOf(sheet);
  std::string wires, spools;
  if (req.tables && !r->wires.empty()) {
    wires = hz::WireTableText(*r, "WIRES: " + r->name, why);
    spools = hz::SpoolTableText(*r, "SPOOLS AND SLEEVE: " + r->name, why);
    if (wires.empty() || spools.empty())
      return false;
  }
  const double floor = chrome.titleBlockMax.y;
  const double room = chrome.borderMax.y - floor;
  glm::dvec2 wiresAt{0.0}, spoolsAt{0.0};
  double tablesLeft = chrome.borderMax.x;
  if (!wires.empty()) {
    const glm::dvec2 w = TableSize(wires), s = TableSize(spools);
    if (w.y > room || s.y > room) {
      // The smallest sheet of the same lie whose room above its title
      // block holds the taller table.
      std::string fits;
      for (const SheetSize size : {SheetSize::A4, SheetSize::A3, SheetSize::A2,
                                   SheetSize::A1, SheetSize::A0}) {
        Sheet bigger = sheet;
        bigger.size = size;
        const SheetChrome c = ChromeOf(bigger);
        if (c.borderMax.y - c.titleBlockMax.y >= std::max(w.y, s.y) &&
            c.borderMax.x - c.borderMin.x >= std::max(w.x, s.x) + 2 * kGapMM) {
          fits = SheetSizeToString(size);
          break;
        }
      }
      char buf[256];
      std::snprintf(buf, sizeof buf,
                    "route '%s''s wire table is %.0f mm tall and this sheet "
                    "has %.0f mm above its title block",
                    r->name.c_str(), std::max(w.y, s.y), room);
      *why = std::string(buf) +
             (fits.empty() ? std::string(": no sheet size holds it")
                           : ": an " + fits + " sheet holds it") +
             " (set_drawing_sheet), or add the view without `tables`";
      return false;
    }
    wiresAt = {chrome.borderMax.x, floor};
    tablesLeft = chrome.borderMax.x - w.x;
    if (w.y + kTableGapMM + s.y <= room) {
      spoolsAt = {chrome.borderMax.x, floor + w.y + kTableGapMM};
      tablesLeft = std::min(tablesLeft, chrome.borderMax.x - s.x);
    } else {
      spoolsAt = {tablesLeft - kTableGapMM, floor};
      tablesLeft = spoolsAt.x - s.x;
    }
  }
  // Where the drawing goes: left of the tables (and of the title block)
  // the whole height, or -- with no tables -- the larger of that and the
  // width above the title block.
  struct Region {
    glm::dvec2 lo, hi;
  };
  std::vector<Region> regions;
  const double leftEdge = std::min(tablesLeft, chrome.titleBlockMin.x);
  regions.push_back({chrome.borderMin + glm::dvec2(kGapMM),
                     {leftEdge - kGapMM, chrome.borderMax.y - kGapMM}});
  if (wires.empty())
    regions.push_back({{chrome.borderMin.x + kGapMM, floor + kGapMM},
                       chrome.borderMax - glm::dvec2(kGapMM)});
  static const double kStandard[] = {10.0, 5.0, 2.0,  1.0,  0.5,
                                     0.2,  0.1, 0.05, 0.02, 0.01};
  double scale = 0.0;
  glm::dvec2 position{0.0};
  if (req.scale) {
    scale = *req.scale;
    if (!req.position) {
      bool fit = false;
      for (const Region& g : regions)
        if (hz::FitIn(*layout, scale, g.lo, g.hi, position)) {
          fit = true;
          break;
        }
      if (!fit) { // centred on the first region, overhanging it
        hz::FitIn(*layout, scale, glm::dvec2(-1e9), glm::dvec2(1e9), position);
        position += 0.5 * (regions[0].lo + regions[0].hi);
      }
    }
  } else {
    // The largest standard scale at which it fits, words and all: a default
    // taken from what is drawn and the sheet it is drawn on.
    for (const double s : kStandard) {
      for (const Region& g : regions)
        if (hz::FitIn(*layout, s, g.lo, g.hi, position)) {
          scale = s;
          break;
        }
      if (scale > 0.0)
        break;
    }
    if (scale <= 0.0) {
      scale = kStandard[std::size(kStandard) - 1];
      hz::FitIn(*layout, scale, glm::dvec2(-1e9), glm::dvec2(1e9), position);
      position += 0.5 * (regions[0].lo + regions[0].hi);
    }
  }
  if (req.position)
    position = *req.position;
  plan.root = *root;
  plan.layout = layout;
  plan.wires = wires;
  plan.spools = spools;
  plan.wiresAt = wiresAt;
  plan.spoolsAt = spoolsAt;
  plan.scale = scale;
  plan.position = position;
  return true;
}

} // namespace

std::string WhyHarnessRefused(AppState& state, const HarnessRequest& req,
                              const Sheet& sheet) {
  HarnessPlan plan;
  std::string why;
  return PlanHarness(state, req, sheet, plan, &why) ? std::string() : why;
}

uint64_t AddHarnessView(AppState& state, const HarnessRequest& req,
                        HarnessPlaced& placed, std::string* why) {
  if (!state.drawing) {
    *why = "the active document is not a drawing";
    return 0;
  }
  // Everything is read and checked before the sheet changes.
  HarnessPlan plan;
  if (!PlanHarness(state, req, state.drawing->ActiveSheet(), plan, why))
    return 0;
  const Route* r = plan.route;
  const std::optional<uint64_t> root = plan.root;
  const auto& layout = plan.layout;
  const std::string& wires = plan.wires;
  const glm::dvec2 wiresAt = plan.wiresAt, spoolsAt = plan.spoolsAt;
  const double scale = plan.scale;
  const glm::dvec2 position = plan.position;
  DrawingView v;
  v.name = req.name.empty() ? "Harness " + r->name : req.name;
  v.sourceDocId = req.assemblySlot;
  v.scale = scale;
  v.position = position;
  v.showHidden = false;
  v.harness.on = true;
  v.harness.route = r->id;
  v.harness.root = *root;
  SnapshotDrawing(state);
  placed.view = state.drawing->AddView(v);
  placed.root = *root;
  placed.scale = scale;
  placed.position = position;
  if (!wires.empty()) {
    DrawingNote w;
    w.table = NoteTable::Wires;
    w.viewId = placed.view;
    w.text = "WIRES: " + r->name;
    w.pos = wiresAt;
    placed.wires = state.drawing->AddNote(w);
    DrawingNote s;
    s.table = NoteTable::Spools;
    s.viewId = placed.view;
    s.text = "SPOOLS AND SLEEVE: " + r->name;
    s.pos = spoolsAt;
    placed.spools = state.drawing->AddNote(s);
  }
  state.drawing->BumpVersion();
  ReassembleDrawingViews(state);
  const hz::Drawn d = hz::Draw(*layout, position, scale);
  placed.lo = d.lo;
  placed.hi = d.hi;
  return placed.view;
}

} // namespace ui
