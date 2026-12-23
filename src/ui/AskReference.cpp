// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/AskReference.h"

#include "core/Measure.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/DocumentSlots.h"
#include "ui/OccurrencePanel.h" // OccurrenceLabel
#include "ui/SelectionPipeline.h"
#include "ui/SimulationActions.h" // ActiveSlotId
#include "ui/TerminalPanel.h"

#include "imgui.h"
#include "imgui_internal.h" // ImTextCharFromUtf8

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace ui {

namespace {

constexpr int kNameMax = 40; // characters: enough to recognise it by

// ASCII a name keeps. Every other printable one means something to a shell,
// or starts something in an agent's prompt (`@`, `!`, `#`).
bool PlainAscii(unsigned int c) {
  return (c >= '0' && c <= '9') || (c >= 'A' && c <= 'Z') ||
         (c >= 'a' && c <= 'z') ||
         (c < 0x80 && std::strchr("-_.,:+/%", static_cast<int>(c)) != nullptr);
}

bool Blank(unsigned int c) {
  return c == ' ' || c == 0xA0 || (c >= 0x2000 && c <= 0x200A) || c == 0x202F ||
         c == 0x205F || c == 0x3000;
}

// Characters that draw nothing, or turn the text round them about.
bool Invisible(unsigned int c) {
  return (c >= 0x80 && c < 0xA0) || c == 0xAD || c == 0x034F || c == 0x061C ||
         c == 0x115F || c == 0x1160 || c == 0x17B4 || c == 0x17B5 ||
         (c >= 0x180B && c <= 0x180F) || (c >= 0x200B && c <= 0x200F) ||
         (c >= 0x2028 && c <= 0x202E) || (c >= 0x2060 && c <= 0x206F) ||
         c == 0x3164 || (c >= 0xD800 && c <= 0xF8FF) ||
         (c >= 0xFE00 && c <= 0xFE0F) || c == 0xFEFF || c == 0xFFA0 ||
         (c >= 0xFFF0 && c <= 0xFFFF) || c >= 0xE0000;
}

std::string Number(double v) {
  char buf[64];
  std::snprintf(buf, sizeof buf, "%.3f", v);
  std::string s = buf;
  s.erase(s.find_last_not_of('0') + 1);
  if (s.back() == '.')
    s.pop_back();
  return s == "-0" ? "0" : s;
}

std::string Triple(const glm::dvec3& v) {
  return Number(v.x) + ", " + Number(v.y) + ", " + Number(v.z);
}

// An element's stable name, quoted, or where to read it when it holds
// anything the naming grammar does not
// (docs/modeling/toponaming.md#naming-grammar).
std::string ElementWords(const ElementRef& ref) {
  std::string out = ", feature_id " + std::to_string(ref.featureId);
  const bool grammar =
      !ref.name.empty() &&
      ref.name.find_first_not_of("ABCDEFGHIJKLMNOPQRSTUVWXYZ"
                                 "abcdefghijklmnopqrstuvwxyz"
                                 "0123456789/.;@#|[],_-") == std::string::npos;
  return out + (grammar ? ", element '" + ref.name + "'"
                        : ", element as get_state selection_items gives it");
}

struct ElementLook {
  std::string what; // "top face", "8 mm diameter hole"
  std::string size; // ", 60 x 40 mm"; empty when `what` says it
};

// What the clicked element is, and a size a person would give it. The facing
// word is the one of the frame the line's point is in.
ElementLook LookOf(const Body& body, const ClickSpot& spot, bool edge) {
  const std::string& name = spot.element.name;
  if (edge) {
    const auto i = body.elementMap.ResolveEdge(name);
    const auto e = i ? Measure::DescribeEdgeAt(body, *i) : std::nullopt;
    if (!e)
      return {"edge", ""};
    if (e->hasRadius)
      return {Number(2.0 * e->radius) + " mm diameter " +
                  (e->kind == "arc" ? "arc edge" : "circular edge"),
              ""};
    return {Number(e->length) + " mm edge", ""};
  }
  const auto i = body.elementMap.Resolve(name);
  const auto f = i ? Measure::DescribeFaceAt(body, *i) : std::nullopt;
  if (!f)
    return {"face", ""};
  if (f->kind == "cylinder" && f->hasRadius) {
    // Hollow when its outward normal points at its axis.
    bool hole = false;
    if (const auto on = Measure::CentreOf({body}, spot.element);
        on && spot.normalInPart) {
      const glm::dvec3 axis = glm::normalize(f->axis);
      glm::dvec3 toAxis = *on - spot.atInPart;
      toAxis -= axis * glm::dot(toAxis, axis);
      hole = glm::dot(toAxis, *spot.normalInPart) > 0.0;
    }
    return {Number(2.0 * f->radius) + " mm diameter " +
                (hole ? "hole" : "round face"),
            ""};
  }
  if (f->kind == "plane") {
    const char* facing =
        spot.normal ? Measure::FacingWord(*spot.normal) : nullptr;
    ElementLook out{facing ? std::string(facing) + " face" : "flat face", ""};
    if (const auto s = Measure::PlanarFaceAxis(body, *i))
      out.size = ", " + Number(s->maxS - s->minS) + " x " +
                 Number(s->maxW - s->minW) + " mm";
    return out;
  }
  return {f->kind == "other" ? "curved face" : f->kind + " face",
          ", " + Number(f->area) + " mm2"};
}

std::string SlotName(const AppState& state, uint64_t id) {
  for (const auto& slot : state.parts)
    if (slot.id == id)
      return PlainName(slot.name);
  return "unnamed";
}

} // namespace

std::string PlainName(std::string_view name) {
  std::string out;
  int kept = 0;
  bool gap = false;
  const char* p = name.data();
  const char* const end = p + name.size();
  while (p < end) {
    unsigned int c = 0;
    const int n = ImTextCharFromUtf8(&c, p, end);
    const std::string_view bytes(p, static_cast<size_t>(std::max(n, 1)));
    p += bytes.size();
    if (Blank(c) || c < 0x20 || c == 0x7F) {
      gap = !out.empty();
      continue;
    }
    if (c < 0x80 ? !PlainAscii(c) : Invisible(c)) // invalid bytes: U+FFFD
      continue;
    if (kept == kNameMax)
      return out + "..";
    if (gap)
      out += ' ';
    gap = false;
    out += bytes;
    kept++;
  }
  return out.empty() ? "unnamed" : out;
}

std::string AskReference(AppState& state, const SelectionItem& item,
                         std::string* why) {
  const std::optional<ClickSpot> spot = ClickSpotOf(state, item);
  if (!spot) {
    if (why != nullptr)
      *why = item.click ? "The geometry changed since it was clicked"
                        : "It was not clicked in the viewport";
    return {};
  }
  const uint64_t tab = ActiveSlotId(state);
  const std::string doc = SlotName(state, tab);
  const bool edge = item.kind == SelectionItem::Kind::Edge;
  // What is under the pointer: nothing with a name on a section's cut.
  const ElementLook look = spot->element.name.empty()
                               ? ElementLook{}
                               : LookOf(*spot->body, *spot, edge);

  if (state.assembly) {
    std::string out =
        "About placed part '" +
        PlainName(OccurrenceLabel(state, *state.assembly, item.id)) +
        "' of assembly '" + doc + "': occurrence " + std::to_string(item.id);
    for (size_t i = 0; i < spot->path.size(); i++)
      out += (i == 0 ? ", path " : "/") + std::to_string(spot->path[i]);
    out += ", part " + std::to_string(spot->partId) + " '" +
           SlotName(state, spot->partId) + "'";
    if (spot->mirrored)
      out += " mirrored";
    out += look.what.empty() ? ", clicked"
                             : ", clicked on its " + look.what + look.size +
                                   ElementWords(spot->element);
    const std::string at = Triple(spot->at), inPart = Triple(spot->atInPart);
    out += ", at " + at + " mm in the assembly";
    out += at == inPart ? " and in the part" : ", " + inPart + " in the part";
    if (spot->normal) {
      const std::string n = Triple(*spot->normal);
      const std::string np = Triple(*spot->normalInPart);
      out += ", normal " + n;
      if (n != np)
        out += " in the assembly, " + np + " in the part";
    }
    return out + ". ";
  }

  std::string out;
  if (item.kind == SelectionItem::Kind::Body) {
    glm::dvec3 lo(0.0), hi(0.0);
    BodyBounds(*spot->body, lo, hi);
    out = "About body '" + PlainName(spot->body->name) + "' of part '" + doc +
          "', " + Number(hi.x - lo.x) + " x " + Number(hi.y - lo.y) + " x " +
          Number(hi.z - lo.z) + " mm: part " + std::to_string(tab) +
          ", body feature_id " + std::to_string(item.id);
    if (!look.what.empty())
      out += ", clicked on its " + look.what + ElementWords(spot->element);
    else
      out += ", clicked";
  } else {
    out = "About the " + look.what + " of part '" + doc + "'" + look.size +
          ": part " + std::to_string(tab) + ElementWords(spot->element) +
          ", clicked";
  }
  out += " at " + Triple(spot->at) + " mm";
  if (spot->normal)
    out += ", normal " + Triple(*spot->normal);
  return out + ". ";
}

#ifdef HAVE_TERMINAL

bool ElementMenuOffered() { return true; }

bool DrawAskMenuItem(AppState& state, const SelectionItem& item) {
  // Once as the menu opens, not every frame it is up: it walks the assembly
  // and measures the face.
  if (ImGui::IsWindowAppearing()) {
    state.askWhy.clear();
    (void)AskReference(state, item, &state.askWhy);
  }
  bool again = false;
  const TerminalAsk ask = TerminalAskOf(state);
  if (ImGui::MenuItem(("Ask about this" + ask.suffix + "###ask_about").c_str(),
                      nullptr, false, state.askWhy.empty())) {
    // As the model is now, which a script may have changed meanwhile.
    const std::string line = AskReference(state, item, nullptr);
    if (line.empty())
      again = true;
    else
      TypeIntoTerminal(state, line);
  }
  if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
    ImGui::SetTooltip("%s", state.askWhy.empty() ? ask.tip.c_str()
                                                 : state.askWhy.c_str());
  return again;
}

void DrawViewportElementMenu(AppState& state) {
  AppState::ElementMenuRequest& req = state.elementMenu;
  const char* id = "###viewport_element_ctx";
  if (req.open) {
    ImGui::OpenPopup(id);
    req.open = false;
  }
  if (!ImGui::BeginPopup(id))
    return;
  if (!state.document) { // the tab changed under it
    ImGui::CloseCurrentPopup();
    ImGui::EndPopup();
    return;
  }
  if (DrawAskMenuItem(state, req.item))
    req.open = true;
  ImGui::EndPopup();
}

#else

bool ElementMenuOffered() { return false; }
bool DrawAskMenuItem(AppState&, const SelectionItem&) { return false; }
void DrawViewportElementMenu(AppState&) {}

#endif

} // namespace ui
