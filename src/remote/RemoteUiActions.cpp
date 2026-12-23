// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "remote/InspectionContracts.h"
#include "remote/RemoteRouting.h"
#include "remote/RemoteServer.h"

#include "remote/InstanceRegistry.h"
#include "remote/results/DispatchResults.h"

#include <Standard_Failure.hxx>

#include "cad/CADKernel.h"
#include "cad/CADMaterials.h"
#include "cad/FaceSelector.h"
#include "cad/MeshExport.h"
#include "common/Logger.h"
#include "common/Watchdog.h"
#include "core/Conventions.h"
#include "core/Expression.h"
#include "core/HeavyBuild.h"
#include "core/MassProps.h"
#include "core/Measure.h"
#include "core/drawing/DrawingExport.h"
#include "core/features/DerivedFeature.h"
#include "core/features/SketchFeature.h"
#include "core/io/Autosaver.h"
#include "core/io/Checkpoints.h"
#include "core/io/GitVault.h"
#include "core/io/Keymap.h"
#include "core/io/Serialization.h"
#include "core/io/Settings.h"
#include "core/sketch/SketchSolver.h"
#include "remote/AnswerReadBack.h"
#include "remote/RemoteAssembly.h"
#include "remote/RemoteBeamSizing.h"
#include "remote/RemoteCam.h"
#include "remote/RemoteCheckModel.h"
#include "remote/RemoteConfigurations.h"
#include "remote/RemoteContact.h"
#include "remote/RemoteDrawings.h"
#include "remote/RemoteHelpers.h"
#include "remote/RemoteMeasure.h"
#include "remote/RemoteModeling.h"
#include "remote/RemoteMotion.h"
#include "remote/RemoteProject.h"
#include "remote/RemoteRequirements.h"
#include "remote/RemoteSimulation.h"
#include "remote/RpcErrors.h"
#include "remote/RpcParams.h"
#include "remote/ScriptedFocus.h"

#include "render/Camera.h"
#include "render/FrameTimer.h"
#include "render/MeshRenderer.h"
#include "render/RayTracingRenderer.h"
#include "render/RenderSheet.h"
#include "ui/AssemblyActions.h"
#include "ui/BackgroundJobs.h"
#include "ui/BodyMeasures.h"
#include "ui/CamJobs.h"
#include "ui/Commands.h" // ActiveContext (get_keymap)
#include "ui/DerivedActions.h"
#include "ui/DocumentSlots.h"
#include "ui/FeatureBuildJob.h"
#include "ui/OpenJob.h"
#include "ui/OpeningActions.h"
#include "ui/PreviewFeature.h"
#include "ui/ProjectActions.h"
#include "ui/RendererSync.h"
#include "ui/RouteActions.h"
#include "ui/SelectionPipeline.h" // ResolveFaceItem (U1b)
#include "ui/SettingsWindow.h"    // ApplySettings / the save debounce
#include "ui/SimulationActions.h"
#include "ui/SketchInteraction.h" // FaceElementRef
#include "ui/SpringActions.h"
#include "ui/TerminalPanel.h"
#include "ui/Toolbar.h" // RevealToolbarButton
#include "ui/VariableActions.h"
#include "ui/ViewActions.h"

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <map>

#include "imgui.h"
#ifdef HAVE_TEST_ENGINE
#include "imgui_te_context.h"
#include "imgui_te_engine.h"
#endif

#include <cstring>

using nlohmann::json;

#include "remote/RemoteServerInternal.h"

namespace {
// What a handler's own gate took (NoteLinksTaken), answered beside what the
// gate before the call took.
json g_linksTaken = json::array();
} // namespace

void NoteLinksTaken(const std::vector<ui::LinkUpdate>& updates) {
  for (json& u : LinksUpdatedAnswer(updates))
    g_linksTaken.push_back(std::move(u));
}

std::vector<remote::LinkUpdated>
LinksUpdatedRows(const std::vector<ui::LinkUpdate>& updates) {
  std::vector<remote::LinkUpdated> out;
  for (const ui::LinkUpdate& u : updates) {
    remote::LinkUpdated& row = out.emplace_back();
    row.part = u.partName;
    row.part_id = u.partId;
    row.features = u.features;
    for (const ui::LinkUpdate::Broken& b : u.broken)
      row.broken.push_back({b.featureId, b.name, b.error});
  }
  return out;
}

json LinksUpdatedAnswer(const std::vector<ui::LinkUpdate>& updates) {
  return remote::result::Encode(LinksUpdatedRows(updates));
}

// Driving the GUI from an RPC: item_click, viewport_drag, key_press and the
// rest. They cannot run where the other RPCs run -- ImGui state is only
// coherent inside the frame -- so they are queued here and drained by the
// frame loop through ProcessPending.
//
// Only in a build with Dear ImGui Test Engine; `ping` reports whether this
// build has it.
// Split out of RemoteServer.cpp (docs/architecture.md#the-remote-json-rpc).
// RemoteServer.h is unchanged: these are the same class's members,
// defined across three translation units instead of one.

// The test-engine hook lives with the actions it runs: SetTestEngine
// registers ONE reusable test, and ProcessPending queues it per action.
// It was in the transport half only because everything was one file.

#ifdef HAVE_TEST_ENGINE
static ImGuiTest* s_UiActionTest = nullptr;
// How long after a ui_action its input still counts as a script's: the engine
// lets go of the mouse and the keys over the frames that follow.
constexpr int kRemoteInputFrames = 4;
#endif
// TestFunc of the reusable "remote action" test: runs whatever UI action is
// currently queued. Runs inside the test engine's coroutine, so it can span
// frames (menu navigation, drags) exactly like a scripted human.
#ifdef HAVE_TEST_ENGINE
void RemoteServerRunUiAction(ImGuiTestContext* ctx) {
  if (g_RemoteServerInstance && g_RemoteServerInstance->m_uiAction) {
    ui::AppState* state = g_RemoteServerInstance->m_state;
    if (state != nullptr) {
      state->remoteInputFrames = kRemoteInputFrames;
      state->terminalRefusedRemote = false;
    }
    g_RemoteServerInstance->m_uiAction(ctx);
    if (state != nullptr && state->terminalRefusedRemote)
      IM_ERRORF_NOHDR("%s", "the terminal panel is the person's: no RPC types "
                            "into it or starts a session in it");
  }
}
#endif
void RemoteServer::SetTestEngine(ImGuiTestEngine* engine) {
#ifdef HAVE_TEST_ENGINE
  m_engine = engine;
  if (engine == nullptr)
    return;
  // Each RPC is a separate test-engine run. Restoring the pre-run focus
  // would undo focus_panel (and dock-tab clicks) before the next RPC could
  // inspect or use that panel. Remote actions must retain their UI effects.
  ImGuiTestEngine_GetIO(engine).ConfigRestoreFocusAfterTests = false;
  // One reusable test carries every queued UI action (ProcessPending queues
  // it; the engine runs it between frames, where clicks are legal).
  s_UiActionTest = IM_REGISTER_TEST(engine, "remote", "action");
  s_UiActionTest->TestFunc = [](ImGuiTestContext* ctx) {
    RemoteServerRunUiAction(ctx);
  };
#else
  // Built with -DENABLE_TEST_ENGINE=OFF: the UI-parity tier does not exist,
  // and every ui_action refuses with that reason rather than a silent no-op.
  (void)engine;
#endif
}

ImGuiKeyChord ParseChord(const std::string& text, std::string* error) {
  ImGuiKeyChord chord = 0;
  size_t start = 0;
  while (start <= text.size()) {
    size_t end = text.find('+', start);
    std::string token = text.substr(
        start, end == std::string::npos ? std::string::npos : end - start);
    if (token == "Ctrl")
      chord |= ImGuiMod_Ctrl;
    else if (token == "Shift")
      chord |= ImGuiMod_Shift;
    else if (token == "Alt")
      chord |= ImGuiMod_Alt;
    else if (token.size() == 1 && token[0] >= 'A' && token[0] <= 'Z')
      chord |= ImGuiKey_A + (token[0] - 'A');
    else if (token.size() == 1 && token[0] >= '0' && token[0] <= '9')
      chord |= ImGuiKey_0 + (token[0] - '0');
    else if (token == "Enter")
      chord |= ImGuiKey_Enter;
    else if (token == "Escape")
      chord |= ImGuiKey_Escape;
    else if (token == "Delete")
      chord |= ImGuiKey_Delete;
    else if (token == "Backspace")
      chord |= ImGuiKey_Backspace;
    else if (token == "Tab")
      chord |= ImGuiKey_Tab;
    else if (token == "Space")
      chord |= ImGuiKey_Space;
    else if (token == "Left")
      chord |= ImGuiKey_LeftArrow;
    else if (token == "Right")
      chord |= ImGuiKey_RightArrow;
    else if (token == "Up")
      chord |= ImGuiKey_UpArrow;
    else if (token == "Down")
      chord |= ImGuiKey_DownArrow;
    else if (token == "PageUp")
      chord |= ImGuiKey_PageUp;
    else if (token == "PageDown")
      chord |= ImGuiKey_PageDown;
    else if (token == "Home")
      chord |= ImGuiKey_Home;
    else if (token == "End")
      chord |= ImGuiKey_End;
    else {
      if (error)
        *error = "unknown key token: " + token;
      return 0;
    }
    if (end == std::string::npos)
      break;
    start = end + 1;
  }
  return chord;
}

// The 3D viewport's screen rect, snapshotted every tick in ProcessPending.
// Zero size = no window (--headless) or not drawn yet; callers fall back to
// the whole window.
ImVec2 s_ViewportPos(0.0f, 0.0f);
ImVec2 s_ViewportSize(0.0f, 0.0f);

// (x, y) in 0..1 of the 3D VIEWPORT, which is what `describe` and every
// caller means by "viewport_click" — mapping them over the whole OS window
// aimed every click at the wrong pixel whenever a panel was docked (0.5,0.5
// landed in the feature tree, not the middle of the model).
ImVec2 FractionToPos(const json& params, const char* xKey = "x",
                     const char* yKey = "y", float xDef = 0.5f,
                     float yDef = 0.5f) {
  ImVec2 pos = s_ViewportPos;
  ImVec2 size = s_ViewportSize;
  if (size.x <= 1.0f || size.y <= 1.0f) {
    pos = ImVec2(0.0f, 0.0f);
    size = ImGui::GetMainViewport()->Size;
  }
  return ImVec2(pos.x + params.value(xKey, xDef) * size.x,
                pos.y + params.value(yKey, yDef) * size.y);
}

// The keys a viewport_drag or scroll holds: {ctrl, shift, alt}, so a script
// can make every gesture Preferences > Navigation can bind. A scroll takes
// no `alt`: no wheel gesture holds it.
ImGuiKeyChord HeldMods(const json& params, bool alt = true) {
  ImGuiKeyChord mods = 0;
  if (params.value("ctrl", false))
    mods |= ImGuiMod_Ctrl;
  if (params.value("shift", false))
    mods |= ImGuiMod_Shift;
  if (alt && params.value("alt", false))
    mods |= ImGuiMod_Alt;
  return mods;
}

// Everything from here to BuildSheetFooter speaks the test engine's types
// (ImGuiTestRef, ImGuiTestItemInfo, ImGuiTestContext) or reaches into
// imgui_internal.h, which only the engine's headers pull in — so none of it
// compiles in the -DENABLE_TEST_ENGINE=OFF build, and all of it is used only
// from QueueUiAction's engine branch below. It was outside the guard, which
// broke that build; the job that compiles it never got that far, because the
// step before it was failing.
#ifdef HAVE_TEST_ENGINE

// A widget addressed either by test-engine path ({ref}) or by the numeric id
// {id} that `ui_items` reports. Ids are the only handle on widgets whose
// label is hidden ("##Type" — every LabeledCombo), which no path can reach.
struct ItemTarget {
  std::string path;
  ImGuiID id = 0;

  // A panel's DISPLAY title is not its address. Titles carry an icon and a
  // "###id" ("<glyph> Model###Model") so they can be reworded without
  // breaking anything, and ImGui hashes a window from the "###" onward — so
  // the addressable form is "//###Model/...". Callers should not have to
  // know that, and every script written before the icons landed says
  // "//Model/...", so accept the friendly form and rewrite it.
  static std::string ResolveWindowAlias(const std::string& ref) {
    if (!ref.starts_with("//") || ref.starts_with("//$") ||
        ref.starts_with("//###") || ref.starts_with("//**"))
      return ref;
    const size_t slash = ref.find('/', 2);
    const std::string window = ref.substr(2, slash - 2);
    if (window.empty() || window.find('#') != std::string::npos)
      return ref;
    // Only when the plain name names no window but the "###" form does —
    // never override a window that really is called that.
    if (ImGui::FindWindowByName(window.c_str()) != nullptr)
      return ref;
    const std::string hashed = "###" + window;
    if (ImGui::FindWindowByID(ImHashStr(hashed.c_str())) == nullptr)
      return ref;
    return "//" + hashed +
           (slash == std::string::npos ? "" : ref.substr(slash));
  }

  ItemTarget(const json& params, const std::string& method) {
    path = ResolveWindowAlias(params.value("ref", std::string()));
    id = params.value("id", ImGuiID(0));
    if (path.empty() && id == 0) {
      throw std::runtime_error(method + " needs {ref} or {id} (ids come from "
                                        "ui_items)");
    }
  }
  // A part-bar tool named by its "###tb_*" id may sit behind its group's
  // caret; the bar puts it on the face, so the id is a button whichever tool
  // of the group was used last (ui/Toolbar.h).
  void RevealToolbarButton(ImGuiTestContext* ctx) const {
    const size_t at = path.rfind("###tb_");
    if (at != std::string::npos && ui::RevealToolbarButton(path.substr(at)))
      ctx->Yield(2);
  }
  // Valid while this object lives — the actions hold it by value.
  ImGuiTestRef Ref() const {
    return path.empty() ? ImGuiTestRef(id) : ImGuiTestRef(path.c_str());
  }

  // A disabled widget swallows clicks silently, so a script "pressing
  // Accept" on a tool that is not ready got a success and no feature. Say so
  // instead — LogError fails the action, which becomes the RPC error.
  bool RefuseIfDisabled(ImGuiTestContext* ctx) const {
    const ImGuiTestItemInfo info = ctx->ItemInfo(Ref());
    if (info.ID != 0 && (info.ItemFlags & ImGuiItemFlags_Disabled) != 0) {
      // IM_ERRORF (not LogError) — only an engine error marks the action
      // failed, which is what turns into the client's error response.
      IM_ERRORF_NOHDR("item is disabled: %s",
                      path.empty() ? info.DebugLabel : path.c_str());
      return true;
    }
    return false;
  }
};

// One widget list as JSON: what a scripted human can see of a window.
// scroll_panel's `to` when none is given.
const json kScrollToBottom = "bottom";

std::vector<remote::UiItem> ItemsOf(const ImGuiTestItemList& items) {
  std::vector<remote::UiItem> out;
  for (const ImGuiTestItemInfo& it : items) {
    // The test engine keeps a 32-byte DebugLabel, so a longer one arrives
    // CUT — including its "###id" suffix, if the suffix is what falls off.
    // A caller who pastes that back into item_click gets "unable to locate
    // item"; the numeric id below always works. Say which labels are cut
    // rather than let them look whole.
    const bool cut =
        std::strlen(it.DebugLabel) >= IM_ARRAYSIZE(it.DebugLabel) - 1;
    remote::UiItem& e = out.emplace_back();
    e.label = it.DebugLabel;
    e.label_truncated = cut;
    e.id = it.ID;
    e.depth = it.Depth;
    e.disabled = (it.ItemFlags & ImGuiItemFlags_Disabled) != 0;
    // Openable = a submenu header: clicking it only opens more items, so
    // callers must address the leaf as "Parent/Leaf".
    e.submenu = (it.StatusFlags & ImGuiItemStatusFlags_Openable) != 0;
    e.x = it.RectFull.GetCenter().x;
    e.y = it.RectFull.GetCenter().y;
    if (it.Window != nullptr)
      e.window = it.Window->Name;
  }
  return out;
}

// Clicks `target` and returns the popup it opened (a combo list, the tab
// bar's "+" menu, a right-click context menu). Fails the action when nothing
// opened, so callers can just check for null.
ImGuiWindow* OpenPopupOf(ImGuiTestContext* ctx, const ItemTarget& target,
                         int button) {
  ctx->ItemClick(target.Ref(), button);
  ImGuiWindow* popup = ctx->GetWindowByRef("//$FOCUSED");
  if (popup == nullptr)
    IM_ERRORF_NOHDR("%s", "that widget opened no popup");
  return popup;
}

// Refuses what no text field here takes: ImGui drops such a character without
// a word, and the rest would read as typed.
void CheckTypeable(const std::string& text) {
  const char* end = text.c_str() + text.size();
  for (const char* p = text.c_str(); p < end;) {
    unsigned int c = 0;
    const int n = ImTextCharFromUtf8(&c, p, end);
    if (c < 0x20 || c == 0x7F) {
      char name[16];
      std::snprintf(name, sizeof name, "U+%04X", c);
      throw std::runtime_error(
          std::string("key_chars cannot type the control character ") + name +
          ": press keys with key_press (Enter, Tab, Backspace, Delete)");
    }
    if (c > IM_UNICODE_CODEPOINT_MAX || c == IM_UNICODE_CODEPOINT_INVALID ||
        (c >= 0xE000 && c <= 0xF8FF))
      throw std::runtime_error(
          "key_chars cannot type '" + std::string(p, static_cast<size_t>(n)) +
          "': text fields take characters up to U+FFFF, without the private "
          "use area");
    p += n;
  }
}

// The terminal reads the keyboard while the pointer is over it, whatever has
// the focus, and nothing here types into a shell
// (docs/ui/terminal.md#security).
bool RefuseOverTerminal(const ui::AppState* state) {
  if (state == nullptr || !ui::TerminalCapturesKeys(*state))
    return false;
  IM_ERRORF_NOHDR("%s", "the pointer is over the terminal, which takes the "
                        "keyboard: move it off with item_hover or item_click");
  return true;
}

// Types into the field with the focus. Everything the field would not take is
// refused before the first character.
void TypeIntoFocusedField(ImGuiTestContext* ctx, const ui::AppState* state,
                          const std::string& text, nlohmann::json& answer) {
  const ImGuiInputTextState* field = remote::FocusedTextField();
  if (field == nullptr) {
    IM_ERRORF_NOHDR("%s", "no text field has the focus: item_click one first "
                          "(item_double_click a number field)");
    return;
  }
  if (RefuseOverTerminal(state))
    return;
  if ((field->Flags & ImGuiInputTextFlags_ReadOnly) != 0) {
    IM_ERRORF_NOHDR("%s", "the focused text field is read-only");
    return;
  }
  const ImGuiID id = field->ID;
  const std::string before(field->TextA.Data,
                           static_cast<size_t>(field->TextLen));
  const int a = field->HasSelection() ? field->GetSelectionStart()
                                      : field->GetCursorPos();
  const int b = field->HasSelection() ? field->GetSelectionEnd() : a;
  const size_t from =
      std::min(static_cast<size_t>(std::min(a, b)), before.size());
  const size_t to =
      std::min(static_cast<size_t>(std::max(a, b)), before.size());
  const std::string want = before.substr(0, from) + text + before.substr(to);
  if ((field->Flags & ImGuiInputTextFlags_CallbackResize) == 0 &&
      want.size() + 1 > static_cast<size_t>(field->BufCapacity)) {
    IM_ERRORF_NOHDR("the focused text field holds at most %d bytes, and this "
                    "would make %d",
                    field->BufCapacity - 1, static_cast<int>(want.size()));
    return;
  }
  ctx->KeyChars(text.c_str());
  ctx->Yield();
  field = remote::FocusedTextField();
  if (field == nullptr || field->ID != id) {
    IM_ERRORF_NOHDR("%s", "the text field lost the focus while it was typed "
                          "into");
    return;
  }
  const std::string now(field->TextA.Data, static_cast<size_t>(field->TextLen));
  // A field with a filter of its own: none drops characters today,
  // and one that uppercases changes their case only.
  if (now.size() != want.size()) {
    IM_ERRORF_NOHDR("the field took only part of the text and now holds '%s': "
                    "key_press \"Escape\" reverts it",
                    now.c_str());
    return;
  }
  answer = remote::Answer(remote::KeyCharsAnswer{now});
}

// Why the last UI action failed, from the test engine's own log ("Unable to
// locate item: '###tb_box'"). Without this the client got "see app log" and
// nothing was ever written there.
std::string UiActionFailureReason(ImGuiTest* test) {
  if (test == nullptr)
    return {};
  ImGuiTextBuffer buf;
  test->Output.Log.ExtractLinesForVerboseLevels(
      ImGuiTestVerboseLevel_Error, ImGuiTestVerboseLevel_Warning, &buf);
  // The raw log is the engine's own transcript ("[0007] Error 'Unable to
  // locate item: ...'"). Keep the reasons, drop the frame stamps and the
  // bookkeeping lines, and join them into one JSON-RPC error string.
  std::string out;
  std::string line;
  std::istringstream in(buf.c_str());
  while (std::getline(in, line)) {
    if (!line.empty() && line.back() == '\r')
      line.pop_back();
    const size_t close = line.find("] ");
    if (line.rfind("[", 0) == 0 && close != std::string::npos)
      line = line.substr(close + 2); // strip "[0007] "
    if (line.rfind("Test: ", 0) == 0 ||
        line.find("test failed.") != std::string::npos || line.empty())
      continue;
    if (line.rfind("Error ", 0) == 0)
      line = line.substr(6); // the level is already implied
    if (!out.empty())
      out += "; ";
    out += line;
  }
  return out;
}

#endif // HAVE_TEST_ENGINE

// V3 render_sheet footer: the kernel digest burned under the view grid, so
// the eyeball pass and the numbers live in the same image. Reuses the
// mass_properties and contact_report handlers rather than re-deriving.
std::vector<std::string> BuildSheetFooter(ui::AppState& state, Document* doc) {
  std::vector<std::string> out;
  char buf[192];
  const nlohmann::json empty = nlohmann::json::object();
  try {
    double volume = 0.0;
    bool massKnown = false;
    double massG = 0.0;
    {
      remote::RpcParams p{empty};
      if (auto r = remote::HandleMeasureRpc(state, doc, "mass_properties", p)) {
        const nlohmann::json& total = r->at("total");
        volume = total.value("volume_mm3", 0.0);
        if (total.contains("mass_g") && !total.at("mass_g").is_null()) {
          massKnown = true;
          massG = total.at("mass_g").get<double>();
        }
      }
    }
    glm::dvec3 mn(0.0), mx(0.0);
    bool haveBox = false;
    int count = 0;
    if (doc != nullptr) {
      for (const Body& b : doc->GetBodies()) {
        glm::dvec3 bmn(0.0), bmx(0.0);
        BodyBounds(b, bmn, bmx);
        mn = haveBox ? glm::min(mn, bmn) : bmn;
        mx = haveBox ? glm::max(mx, bmx) : bmx;
        haveBox = true;
        count++;
      }
      snprintf(buf, sizeof buf, "%d BODIES", count);
    } else if (state.assembly) {
      for (const Occurrence& o : state.assembly->GetOccurrences()) {
        if (!o.visible || state.assembly->OccurrenceSuppressed(o.id))
          continue;
        const Document* pd = ui::OccurrencePartDoc(state, o);
        glm::dvec3 bmn(0.0), bmx(0.0);
        if (pd == nullptr ||
            !Measure::WorldBounds(pd->GetBodies(), ui::OccurrenceMatrix(o), bmn,
                                  bmx))
          continue;
        mn = haveBox ? glm::min(mn, bmn) : bmn;
        mx = haveBox ? glm::max(mx, bmx) : bmx;
        haveBox = true;
        count++;
      }
      snprintf(buf, sizeof buf, "%d OCCURRENCES", count);
    } else {
      return out;
    }
    std::string head = buf;
    if (massKnown)
      snprintf(buf, sizeof buf, "%s   MASS %.2f KG", head.c_str(),
               massG / 1000.0);
    else
      snprintf(buf, sizeof buf, "%s   MASS UNKNOWN", head.c_str());
    out.push_back(buf);
    if (haveBox) {
      snprintf(buf, sizeof buf, "BBOX %.0f X %.0f X %.0f MM   VOL %.0f CM3",
               mx.x - mn.x, mx.y - mn.y, mx.z - mn.z, volume / 1000.0);
      out.push_back(buf);
    }
    if (doc == nullptr && state.assembly) {
      remote::RpcParams p{empty};
      if (auto r = remote::HandleContactRpc(state, doc, "contact_report", p)) {
        snprintf(buf, sizeof buf,
                 "CONTACT: %zu COMPONENTS, %zu CLASHES, %zu NEAR-MISSES",
                 r->at("components").size(), r->at("clashes").size(),
                 r->at("near_misses").size());
        out.push_back(buf);
      }
    }
  } catch (const std::exception& e) {
    out.push_back(std::string("DIGEST UNAVAILABLE: ") + e.what());
  }
  return out;
}

// Whether this method goes on the ImGui queue instead of running inline. It
// was a hand-written list of sixteen names; it is the UiAction column now, so
// a new ui_action cannot be added without the dispatcher learning about it.
bool RemoteServer::IsUiAction(const std::string& method) {
  return (remote::MethodFlagsOf(method) & remote::UiAction) != 0;
}

bool RemoteServer::QueueUiAction(const Request& request) {
#ifndef HAVE_TEST_ENGINE
  // No test engine in this build: nothing here can run, and the
  // caller has already refused every ui_action with that reason.
  (void)request;
  return false;
#else
  const std::string& m = request.method;
  const json p = request.params; // copy: captured by the action lambda

  // Required params are extracted HERE, on the RPC thread, where a missing
  // key throws into ProcessPending's catch and becomes an error response. A
  // p.at() inside an action lambda would throw in the test-engine coroutine
  // instead, escape it, and std::terminate the whole app.
  //
  // `need` because these come off a RAW json (the lambdas capture it by
  // value), which skips RpcParams' caller-grade message: a missing `chord`
  // used to answer "[json.exception.out_of_range.403] key 'chord' not
  // found". `alias` names the key someone plausibly reached for instead,
  // since "missing 'chord'" is not much help to whoever just typed `key`.
  const auto need = [&m](const json& obj, const char* key,
                         const char* alias = nullptr) -> const json& {
    if (obj.contains(key))
      return obj.at(key);
    std::string msg =
        "missing required parameter '" + std::string(key) + "' for " + m;
    if (alias != nullptr && obj.contains(alias))
      msg += " — you passed '" + std::string(alias) + "'";
    throw std::runtime_error(msg);
  };
  if (m == "menu_click") {
    const std::string path = need(p, "path", "menu").get<std::string>();
    m_uiAction = [path](ImGuiTestContext* ctx) {
      ctx->SetRef("//##MainMenuBar");
      ctx->MenuClick(path.c_str());
    };
  } else if (m == "item_click") {
    const ItemTarget target(p, m);           // rpc-params: ref, id
    const int button = p.value("button", 0); // 1 = right-click (context menus)
    m_uiAction = [target, button](ImGuiTestContext* ctx) {
      target.RevealToolbarButton(ctx);
      if (target.RefuseIfDisabled(ctx))
        return;
      ctx->ItemClick(target.Ref(), button);
    };
  } else if (m == "item_double_click") {
    const ItemTarget target(p, m); // rpc-params: ref, id
    m_uiAction = [target](ImGuiTestContext* ctx) {
      if (target.RefuseIfDisabled(ctx))
        return;
      ctx->ItemDoubleClick(target.Ref());
    };
  } else if (m == "item_input") {
    const ItemTarget target(p, m); // rpc-params: ref, id
    const auto value = need(p, "value", "text");
    if (!value.is_number() && !value.is_string())
      throw std::runtime_error("item_input value must be a number or string");
    m_uiAction = [target, value](ImGuiTestContext* ctx) {
      if (target.RefuseIfDisabled(ctx))
        return;
      if (value.is_number()) {
        // Typed as the JSON spells it, which is the shortest text that reads
        // back as the same double: the engine's float overload types "%f"
        // of a float, so 24.7 arrived as 24.700001.
        ctx->ItemInputValue(target.Ref(), value.dump().c_str());
      } else {
        ctx->ItemInputValue(target.Ref(), value.get<std::string>().c_str());
      }
    };
  } else if (m == "item_hover") {
    const ItemTarget target(p, m); // rpc-params: ref, id
    m_uiAction = [target](ImGuiTestContext* ctx) {
      target.RevealToolbarButton(ctx);
      ctx->MouseMove(target.Ref());
    };
  } else if (m == "item_combo" || m == "popup_click") {
    const ItemTarget target(p, m); // rpc-params: ref, id
    // item_combo names the entry `value`; popup_click (menus, context menus)
    // names it `item`. Same motion either way.
    std::string entry;
    if (m == "item_combo") {
      entry = need(p, "value").get<std::string>();
    } else if (m == "popup_click") {
      entry = need(p, "item", "value").get<std::string>();
    }
    const int button = p.value("button", 0); // 1 = a right-click menu
    // Open + choose in ONE action: a queued action ends with its own frames
    // and the popup closes in between, so two RPCs can never do this.
    m_uiAction = [target, entry, button](ImGuiTestContext* ctx) {
      ImGuiWindow* popup = OpenPopupOf(ctx, target, button);
      if (popup == nullptr)
        return;
      const std::string root = std::string("//") + popup->Name + "/";
      if (entry.find('/') != std::string::npos) {
        // A path walks submenus ("Part 1/Front"): MenuClick knows how to
        // hover a submenu open without cutting the corner and closing it.
        ctx->MenuClick((root + entry).c_str());
      } else {
        ctx->ItemClick((root + "**/" + entry).c_str());
      }
    };
  } else if (m == "menu_items") {
    // The menu bar is the one surface ui_items/popup_items cannot describe:
    // its entries only exist while the menu is open, and opening one needs a
    // path you were supposed to know already. {path} omitted lists the top
    // level; "File" lists that menu; "File/Recent" walks into a submenu.
    const std::string path = p.value("path", std::string());
    m_uiAction = [this, path](ImGuiTestContext* ctx) {
      if (path.empty()) {
        // GatherItems cannot see menu-bar buttons (they live in an internal
        // child it does not walk), so the bar reports its own names —
        // recorded by the code that draws them, in AppState::menuBarTop.
        if (m_state == nullptr) {
          IM_ERRORF_NOHDR("%s", "no app state yet");
          return;
        }
        remote::MenuItemsAnswer top;
        for (const std::string& name : m_state->menuBarTop) {
          remote::UiItem& e = top.items.emplace_back();
          e.label = name;
          e.submenu = true;
        }
        m_uiActionResult = remote::Answer(top);
        return;
      }
      ctx->MenuClick(("//##MainMenuBar/" + path).c_str()); // opens it
      ImGuiWindow* popup = ctx->GetWindowByRef("//$FOCUSED");
      if (popup == nullptr) {
        IM_ERRORF_NOHDR("%s", "that menu path opened nothing");
        return;
      }
      ImGuiTestItemList items;
      ctx->GatherItems(&items, (std::string("//") + popup->Name).c_str());
      m_uiActionResult =
          remote::Answer(remote::MenuItemsAnswer{path, ItemsOf(items)});
      ctx->KeyPress(ImGuiKey_Escape); // close it again
    };
  } else if (m == "popup_items") {
    const ItemTarget target(p, m); // rpc-params: ref, id
    const int button = p.value("button", 0);
    m_uiAction = [this, target, button](ImGuiTestContext* ctx) {
      ImGuiWindow* popup = OpenPopupOf(ctx, target, button);
      if (popup == nullptr)
        return;
      ImGuiTestItemList items;
      ctx->GatherItems(&items, (std::string("//") + popup->Name).c_str());
      m_uiActionResult =
          remote::Answer(remote::PopupItemsAnswer{popup->Name, ItemsOf(items)});
      // Close it directly. Neither input gesture works: Escape falls through
      // to the app and cancels the tool session the popup belongs to (listing
      // a Loft's sections closed the Loft), and clicking the opener again
      // cannot reach it — a combo popup is drawn OVER its own opener, so the
      // click lands on the popup.
      if (ctx->UiContext->OpenPopupStack.Size > 0)
        ImGui::ClosePopupToLevel(0, true);
    };
  } else if (m == "scroll_panel") {
    // For screenshots, not for reach. Round 2 of the CAM dogfooding reported
    // that a panel's lower half was unreachable; it was not — nothing here
    // uses ImGuiListClipper, so every item is submitted whether or not it is
    // on screen, and the test engine scrolls to an item before clicking it.
    // What a script genuinely cannot do without this is LOOK at the bottom of
    // a panel, because a capture shows the pixels that exist.
    const std::string window = p.at("window").get<std::string>();
    const auto to = p.contains("to") ? p.at("to") : kScrollToBottom;
    m_uiAction = [this, window, to](ImGuiTestContext* ctx) {
      const std::string ref =
          window.rfind("//", 0) == 0 ? window : "//" + window;
      if (to.is_number()) {
        ctx->ScrollToY(ref.c_str(), to.get<float>());
      } else {
        const std::string where = to.get<std::string>();
        // The row's contract admits top and bottom only.
        if (where == "top")
          ctx->ScrollToTop(ref.c_str());
        else if (where == "bottom")
          ctx->ScrollToBottom(ref.c_str());
      }
      ctx->Yield(2);
      ImGuiTestItemList items;
      ctx->GatherItems(&items, ref.c_str());
      m_uiActionResult =
          remote::Answer(remote::ScrollPanelAnswer{window, ItemsOf(items)});
    };
  } else if (m == "focus_panel") {
    // Focusing a docked window takes effect on the NEXT frame, and a tab
    // sharing its node with several others needs the request repeated before
    // it wins (the same thing the History panel needed). So this sets a
    // request the dock host re-applies, and waits for the tab to arrive.
    const std::string name = p.at("name").get<std::string>();
    m_uiAction = [this, name](ImGuiTestContext* ctx) {
      if (m_state != nullptr) {
        m_state->focusPanel = name;
        m_state->focusPanelFrames = 60;
      }
      ctx->Yield(8); // let the request take, so the next RPC can address it
      m_uiActionResult = remote::Answer(remote::FocusPanelAnswer{name});
    };
  } else if (m == "ui_items") {
    const std::string ref = p.value("ref", "//$FOCUSED");
    const int depth = p.value("depth", -1);
    m_uiAction = [this, ref, depth](ImGuiTestContext* ctx) {
      ImGuiTestItemList items;
      ctx->GatherItems(&items, ref.c_str(), depth);
      m_uiActionResult = remote::Answer(remote::UiItemsAnswer{ItemsOf(items)});
    };
  } else if (m == "viewport_click") {
    // rpc-params: x, y
    m_uiAction = [p](ImGuiTestContext* ctx) {
      const bool ctrl = p.value("ctrl", false);
      ctx->MouseMoveToPos(FractionToPos(p));
      if (ctrl)
        ctx->KeyDown(ImGuiMod_Ctrl);
      ctx->MouseClick(p.value("button", 0));
      if (ctrl)
        ctx->KeyUp(ImGuiMod_Ctrl);
    };
  } else if (m == "viewport_drag") {
    // FractionToPos reads these, and the scanner cannot follow it -- which is
    // how both of these methods came to advertise their MODIFIERS and not the
    // place to click. Every drag a script could ask for started at the centre
    // of the viewport and ended a tenth of the way out.
    // rpc-params: x0, y0, x1, y1, ctrl, shift, alt
    m_uiAction = [p](ImGuiTestContext* ctx) {
      const ImVec2 from = FractionToPos(p, "x0", "y0", 0.5f, 0.5f);
      const ImVec2 to = FractionToPos(p, "x1", "y1", 0.6f, 0.6f);
      const int button = p.value("button", ImGuiMouseButton_Middle);
      const ImGuiKeyChord mods = HeldMods(p);
      ctx->MouseMoveToPos(from);
      if (mods != 0)
        ctx->KeyDown(mods);
      ctx->MouseDown(button);
      ctx->MouseMoveToPos(to);
      ctx->MouseUp(button);
      if (mods != 0)
        ctx->KeyUp(mods);
    };
  } else if (m == "key_press") {
    std::string error;
    ImGuiKeyChord chord =
        ParseChord(need(p, "chord", "key").get<std::string>(), &error);
    if (chord == 0) {
      // Returning false here made the dispatcher answer "unknown method:
      // key_press" — the chord is what was unknown, and it said so.
      throw std::runtime_error(error.empty() ? "could not parse the key chord"
                                             : error);
    }
    m_uiAction = [this, chord](ImGuiTestContext* ctx) {
      if (!RefuseOverTerminal(m_state))
        ctx->KeyPress(chord);
    };
  } else if (m == "key_chars") {
    const std::string text = need(p, "text", "value").get<std::string>();
    if (text.empty())
      throw std::runtime_error("key_chars needs a non-empty text (key_press "
                               "\"Ctrl+A\" then \"Delete\" empties a field)");
    CheckTypeable(text);
    m_uiAction = [this, text](ImGuiTestContext* ctx) {
      TypeIntoFocusedField(ctx, m_state, text, m_uiActionResult);
    };
  } else if (m == "scroll") {
    // rpc-params: x, y, ctrl, shift
    m_uiAction = [p](ImGuiTestContext* ctx) {
      if (p.contains("window")) {
        // V5: scroll a PANEL by {window, dy} pixels (dy > 0 = down) — the
        // remote surface had no way to reach a panel's lower sections.
        ImGuiWindow* w =
            ImGui::FindWindowByName(p.at("window").get<std::string>().c_str());
        IM_CHECK_SILENT(w != nullptr);
        ImGui::SetScrollY(
            w, ImClamp(w->Scroll.y + static_cast<float>(p.value("dy", 0.0)),
                       0.0f, w->ScrollMax.y));
        return;
      }
      const ImGuiKeyChord mods = HeldMods(p, false);
      ctx->MouseMoveToPos(FractionToPos(p));
      if (mods != 0)
        ctx->KeyDown(mods);
      ctx->MouseWheelY(p.value("amount", 1.0f));
      if (mods != 0)
        ctx->KeyUp(mods);
    };
  } else {
    return false;
  }

  m_uiActionId = request.id;
  m_uiActionConnection = request.connection;
  m_uiActionMethod = request.method;
  // What every action answers unless it fills its own struct: no keys.
  m_uiActionResult = remote::Answer(remote::Done{});
  m_uiActionInFlight = true;
  if (m_state != nullptr)
    m_state->remoteInputFrames = kRemoteInputFrames;
#ifdef HAVE_TEST_ENGINE
  ImGuiTestEngine_QueueTest(m_engine, s_UiActionTest);
#endif
  return true;
#endif
}

// --- Parked requests (docs/architecture.md#requests-that-wait) -------------

struct RemoteServer::Parked {
  Request request;
  // Over `request.params`, kept for the whole wait: the keys the waiting
  // steps read are what the unknown-parameter check compares against when
  // the answer comes from them rather than from a handler.
  std::unique_ptr<remote::RpcParams> params;
  std::unique_ptr<remote::Parking> wait;
  // A gate in front of the request rather than a wait for its own work
  // (JobGate): dispatched, it goes through every check again, parking
  // included, rather than straight to its handler.
  bool gate = false;
  // When it was parked, and whether its wait has been reported: a wait
  // longer than the watchdog's threshold gets a log line, and its end
  // another (PollParked).
  std::chrono::steady_clock::time_point since =
      std::chrono::steady_clock::now();
  bool reported = false;
};

bool RemoteServer::ConnectionOpen(uint64_t connection) {
  std::lock_guard<std::mutex> lock(m_clientsMutex);
  return m_connections.contains(connection);
}

namespace {

// What a geometry read waits for: a project being opened off the frame,
// which replaces every part it could read when it lands
// (docs/ui/long-operations.md#opening-a-project); the parts building a heavy
// feature off the frame -- the active one alone (`activeOnly`), or every
// part of the project -- and, for the latter, the assembly solves left for
// when they land (ui::PendingAssemblySolves), which the poll runs after the
// landing.
std::vector<std::string> PartsBuilding(ui::AppState& state, bool activeOnly) {
  std::vector<std::string> names;
  if (const std::shared_ptr<ui::OpenJob> open = ui::RunningOpen(state))
    names.push_back("the open of " + open->name);
  if (activeOnly) {
    if (state.document && state.document->PendingBuild() != nullptr) {
      const uint64_t active = ui::ActiveSlotId(state);
      for (const auto& slot : state.parts)
        if (slot.id == active)
          names.push_back(slot.name);
      if (names.empty())
        names.emplace_back("the active part");
    }
    return names;
  }
  if (ui::AnyFeatureBuildPending(state))
    for (const auto& slot : state.parts)
      if (const Document* d = ui::FeatureBuildDoc(state, slot.id);
          d != nullptr && d->PendingBuild() != nullptr)
        names.push_back(slot.name);
  for (const std::string& a : ui::PendingAssemblySolves(state))
    names.push_back("the solve of " + a);
  return names;
}

// A request whose answer reads geometry, while a part it may read builds a
// heavy feature, waits for it
// (docs/ui/long-operations.md#calls-while-features-build): answered from the
// bodies before the feature -- a mate on a face that does not exist yet, a
// still without the wing -- it would
// describe a model the recipe does not make, and report as errors what is
// only not built yet. A part method (NeedsPart) reads the active part; any
// other may read every part (an assembly's, a drawing's, a still's), so it
// waits while any builds. Dispatched as soon as nothing it may read builds;
// a cancelled build leaves the feature not built, which the answer says.
class BuildGate : public remote::Parking {
public:
  explicit BuildGate(bool activeOnly) : m_activeOnly(activeOnly) {}
  Next Poll(ui::AppState& state, const remote::RpcParams&, json&) override {
    return PartsBuilding(state, m_activeOnly).empty() ? Next::Dispatch
                                                      : Next::Wait;
  }
  std::string Waiting(const ui::AppState& state) const override {
    std::string names;
    for (const std::string& n :
         PartsBuilding(const_cast<ui::AppState&>(state), m_activeOnly))
      names += (names.empty() ? "'" : ", '") + n + "'";
    return "heavy features still building, and what waits for them: " + names;
  }

private:
  bool m_activeOnly = false;
};

// Whether `method` waits for builds now, and for which parts (BuildGate).
std::optional<bool> BuildGateFor(ui::AppState& state,
                                 const std::string& method) {
  if (!remote::MethodWaitsForBuilds(method))
    return std::nullopt;
  const bool activeOnly =
      (remote::MethodFlagsOf(method) & remote::NeedsPart) != 0;
  if (PartsBuilding(state, activeOnly).empty())
    return std::nullopt;
  return activeOnly;
}

// A call that would wait on the main thread for a job's workers -- land a
// `route` job (its worker joined), or finish the tessellation jobs a big
// open starts -- waits PARKED until they are done
// (docs/architecture.md#requests-that-wait): on the FS car a call arriving
// after the open held the frame for the whole solve, and a background_jobs
// poll for the whole tessellation (10 s). Dispatched once nothing it would
// wait for works; the landing then only applies what was done.
// A call that reads or edits routes while they are pending -- their solve
// deferred, or a part they read building a heavy feature (ui::RoutesPending)
// -- waits for the builds and the solve after them (ui::ReadsRoutes):
// answered at once it would give the run from before the edit. Only the
// routes it reads hold it (docs/architecture.md#requests-that-wait): a build
// of a part no route reads holds nothing.

// The part get_state reads, without the resolver's side effects (the link
// audit, EnsureParts): null when it names none this way -- the handler then
// answers or refuses as it would.
const Document* StatePartRead(ui::AppState& state, const json& params) {
  if (!params.is_object() || !params.contains("part")) {
    if (state.assembly || state.drawing || state.job || state.sim)
      return nullptr;
    return state.document.get();
  }
  const json& part = params.at("part");
  uint64_t id = 0;
  std::optional<size_t> index;
  if (part.is_number_unsigned() || part.is_number_integer()) {
    if (part.is_number_integer() && part.get<int64_t>() < 0)
      return nullptr;
    id = part.get<uint64_t>();
    index = static_cast<size_t>(id);
  } else if (part.is_string()) {
    id = ui::PartIdByName(state, part.get<std::string>());
  }
  if (const Document* d = id != 0 ? ui::FeatureBuildDoc(state, id) : nullptr)
    return d;
  if (index && *index < state.parts.size())
    return ui::FeatureBuildDoc(state, state.parts[*index].id);
  return nullptr;
}

// Which routes a route-reading call reads, and whether they are pending.
bool RoutesItReadsPending(ui::AppState& state, const std::string& method,
                          const json& params) {
  // get_state has no route section: it reads a route only as the bodies of
  // the route part it describes. Any other part it answers at once.
  if (method == "get_state") {
    const Document* d = StatePartRead(state, params);
    if (d == nullptr)
      return false;
    if (d->RouteOwnerOf().IsSet() &&
        ui::RoutesPending(state, d->RouteOwnerOf().assembly))
      return true;
    // A panel's bodies carry the openings its assemblies cut
    // (docs/assemblies/routing.md#openings).
    for (const uint64_t a : ui::OpeningAssembliesOf(*d))
      if (ui::RoutesPending(state, a))
        return true;
    return false;
  }
  // The opening verbs name occurrences whose parts the gate cannot know
  // before the call is parsed: any build (as add_route).
  if (method == "add_opening" || method == "set_opening" ||
      method == "remove_opening")
    if (state.assembly && ui::AnyFeatureBuildPending(state))
      return true;
  if (method == "list_openings")
    return state.assembly && ui::RoutesPending(state, ui::ActiveSlotId(state));
  // The route verbs read and edit the assembly in front's. One that may
  // name new nodes -- on occurrences no route reads yet, whose parts the
  // gate cannot know before the call is parsed -- waits for any build
  // (conservative: these are edits, not the hot polls). The clip-site
  // search reads the bodies of the parts its `on` names, and clip_route
  // makes them route inputs (a clip joined or bolted to one): the same.
  if (method == "add_route" || method == "set_route" ||
      method == "insert_route_node" || method == "route_clip_sites" ||
      method == "clip_route")
    if (state.assembly && ui::AnyFeatureBuildPending(state))
      return true;
  if (method.find("route") != std::string::npos)
    return state.assembly && ui::RoutesPending(state, ui::ActiveSlotId(state));
  // The BOM, the requirements, a sheet: any assembly's (conservative).
  return ui::AnyRoutesPending(state);
}

bool WaitsForRouteBuilds(ui::AppState& state, const std::string& method,
                         const json& params) {
  return ui::ReadsRoutes(method) && RoutesItReadsPending(state, method, params);
}

bool HeldByJobs(ui::AppState& state, const std::string& method,
                const json& params) {
  return (ui::RouteSolvesRunning(state) && ui::LandsRouteSolves(method)) ||
         WaitsForRouteBuilds(state, method, params) ||
         (ui::WaitsForTessellation(method) &&
          ui::TessellationJobsWorking(state));
}

class JobGate : public remote::Parking {
public:
  JobGate(std::string method, json params)
      : m_method(std::move(method)), m_params(std::move(params)) {}
  Next Poll(ui::AppState& state, const remote::RpcParams&, json&) override {
    m_routes = WaitsForRouteBuilds(state, m_method, m_params);
    return HeldByJobs(state, m_method, m_params) ? Next::Wait : Next::Dispatch;
  }
  std::string Waiting(const ui::AppState& state) const override {
    if (ui::RouteSolvesRunning(state) && ui::LandsRouteSolves(m_method))
      return "routes still solving off the frame";
    if (m_routes)
      return "routes waiting for heavy features still building in the "
             "parts they read";
    return "the assembly's parts still meshing (the tessellation job)";
  }

private:
  std::string m_method;
  json m_params;
  bool m_routes = false; // the last poll found the routes it reads pending
};

// The digest the call in hand may defer (remote::DeferDigest): allowed only
// around one call's handler, never inside a batch (whose answer is built of
// its calls') nor in a parked answer's poll.
struct DigestDeferral {
  bool allowed = false;
  bool deferred = false;
  const Document* doc = nullptr;
  json before;
};
DigestDeferral g_digestDeferral; // the main thread's

// Scope: the pump allows a deferral for one handler.
struct AllowDigestDeferral {
  explicit AllowDigestDeferral(bool allow) {
    g_digestDeferral = {};
    g_digestDeferral.allowed = allow;
  }
  ~AllowDigestDeferral() { g_digestDeferral.allowed = false; }
};

// A call whose digest was deferred: its answer goes out when the
// `body-measures` job has filed the volumes and boxes, with the digest
// computed then from the memos (a body the job did not file -- one a later
// edit made -- is measured here, as it would have been).
class DigestWait : public remote::Parking {
public:
  DigestWait(ui::AppState& state, json result, const Document& doc, json before)
      : m_result(std::move(result)), m_before(std::move(before)),
        m_slot(ui::FeatureBuildSlotOf(state, &doc)) {
    m_landed = ui::StartBodyMeasures(state, doc,
                                     ui::kMeasureTightBox | ui::kMeasureVolume,
                                     /*minMissing=*/1);
  }
  Next Poll(ui::AppState& state, const remote::RpcParams&,
            json& answer) override {
    if (m_landed && !m_landed->load())
      return Next::Wait;
    answer = std::move(m_result);
    if (const Document* doc = ui::FeatureBuildDoc(state, m_slot);
        doc != nullptr && answer.is_object())
      answer["digest"] = remote::DigestJson(m_before, *doc);
    return Next::Answer;
  }
  std::string Waiting(const ui::AppState&) const override {
    return "the bodies' volumes and boxes, measured off the frame";
  }

private:
  json m_result;
  json m_before;
  uint64_t m_slot = 0;
  std::shared_ptr<const std::atomic<bool>> m_landed;
};

// A call that left its part with a heavy feature building answers when the
// build lands, with the regen and digest of the part as built -- the regen
// honesty rule, off the frame, as import_step waits on its job. A cancel of
// the build that rolled the call's edit back answers with the refusal; a
// heavy direct edit the call added or modified whose own build failed is
// refused and rolled back, as the synchronous trial refused it.
class BuildWait : public remote::Parking {
public:
  BuildWait(std::string method, json result, std::optional<EditMarks> marks,
            json preDigest, uint64_t slot, uint64_t stampAfter,
            uint64_t editedFeature, std::string building)
      : m_method(std::move(method)), m_result(std::move(result)),
        m_marks(std::move(marks)), m_pre(std::move(preDigest)), m_slot(slot),
        m_stampAfter(stampAfter), m_feature(editedFeature),
        m_building(std::move(building)) {}

  Next Poll(ui::AppState& state, const remote::RpcParams&,
            json& answer) override {
    Document* doc = ui::FeatureBuildDoc(state, m_slot);
    if (doc == nullptr)
      throw std::runtime_error(m_method +
                               ": the part it edited was closed before '" +
                               m_building + "' finished building");
    if (doc->PendingBuild() != nullptr)
      return Next::Wait;
    const auto track = state.featureBuilds.find(m_slot);
    if (m_stampAfter != 0 && track != state.featureBuilds.end() &&
        track->second.revertedStamp == m_stampAfter)
      throw std::runtime_error(
          m_method + ": the build of '" + m_building +
          "' was cancelled, and with it the call: it was rolled back, so the "
          "document is as it was");
    if (m_feature != 0)
      if (const Feature* f = doc->FindFeatureById(m_feature);
          f != nullptr && f->MayBuildOffFrame() && !f->GetError().empty() &&
          !f->ErrorAfterEarlierFailure() && m_marks &&
          state.document.get() == doc) {
        const std::string why = f->TypeName() + " refused: " + f->GetError();
        RollBackEdits(state, *m_marks);
        throw std::runtime_error(why + ". The document is unchanged");
      }
    answer = std::move(m_result);
    if (answer.is_object()) {
      if (answer.contains("regen")) {
        json regen = remote::RegenSummaryOf(*doc);
        for (const char* k : {"executed", "cached"})
          if (answer["regen"].is_object() && answer["regen"].contains(k))
            regen[k] = k == std::string("executed")
                           ? doc->LastRegenStats().executed
                           : doc->LastRegenStats().cached;
        answer["regen"] = std::move(regen);
      }
      if (answer.contains("digest") && m_pre.is_array())
        answer["digest"] = remote::DigestJson(m_pre, *doc);
      // What a heavy feature reports of its build (a Cradle's or a swept
      // volume's resolution and deviation) exists only now that it has
      // built: the same typed report the handler would have answered.
      if (const Feature* built =
              m_feature != 0 ? doc->FindFeatureById(m_feature) : nullptr)
        if (json rep = remote::readback::FeatureReport(*built); !rep.is_null())
          answer["report"] = std::move(rep);
    }
    return Next::Answer;
  }

private:
  std::string m_method;
  json m_result;
  std::optional<EditMarks> m_marks;
  json m_pre;
  uint64_t m_slot = 0;
  uint64_t m_stampAfter = 0;
  uint64_t m_feature = 0;
  std::string m_building;
};

// A heavy direct edit tried off the frame before the call commits it
// (remote::HeavyTrialNeeded): the call waits for the trial's job, then is
// dispatched again, and the trial answers from the heavy store. A trial
// cancelled from the GUI refuses the call, which has changed nothing.
class TrialWait : public remote::Parking {
public:
  TrialWait(std::string method, uint64_t jobId, std::string feature)
      : m_method(std::move(method)), m_job(jobId),
        m_feature(std::move(feature)) {}

  Next Poll(ui::AppState& state, const remote::RpcParams&, json&) override {
    if (ui::BackgroundJob* bg = ui::FindBackgroundJobById(state, m_job);
        bg != nullptr) {
      if (bg->cancel.load())
        m_cancelled = true;
      if (!bg->reaped)
        return Next::Wait;
    }
    // Reaped between two polls: its record says how it ended.
    if (const ui::FinishedJob* done = ui::FinishedJobById(state, m_job);
        done != nullptr && done->outcome == "cancelled")
      m_cancelled = true;
    if (m_cancelled)
      throw std::runtime_error(m_method + ": the trial build of '" + m_feature +
                               "' was cancelled before it was committed; the "
                               "document is unchanged");
    return Next::Dispatch;
  }

private:
  std::string m_method;
  uint64_t m_job = 0;
  std::string m_feature;
  bool m_cancelled = false;
};

// The assemblies a call left waiting for builds that were not waiting
// before it (ui::DeferredAssemblySolves).
std::vector<std::string> NewlyDeferred(ui::AppState& state,
                                       const std::vector<std::string>& before) {
  std::vector<std::string> out;
  for (std::string& n : ui::DeferredAssemblySolves(state))
    if (std::find(before.begin(), before.end(), n) == before.end())
      out.push_back(std::move(n));
  return out;
}

// A call whose edit moved a part an assembly places, while another part that
// assembly places builds a heavy feature off the frame: the follow-up solve
// waits for the build (ui::SolveAssembliesPlacing), and so does the answer,
// whose `regen` then says what that solve left broken
// (docs/assemblies/README.md#assemblies-follow-their-parts): the
// regen-honesty rule, as BuildWait keeps it for the call's own part.
class AssemblySolveWait : public remote::Parking {
public:
  AssemblySolveWait(json result, std::vector<std::string> assemblies)
      : m_result(std::move(result)), m_assemblies(std::move(assemblies)) {}

  Next Poll(ui::AppState& state, const remote::RpcParams&,
            json& answer) override {
    const std::vector<std::string> now = ui::DeferredAssemblySolves(state);
    for (const std::string& a : m_assemblies)
      if (std::find(now.begin(), now.end(), a) != now.end())
        return Next::Wait;
    answer = std::move(m_result);
    if (!answer.is_object())
      return Next::Answer;
    std::optional<remote::ProjectRegenSummary> problems;
    remote::AddProjectRegen(state, problems);
    const bool broke = problems && problems->assemblies;
    if (answer.contains("regen") && answer["regen"].is_object()) {
      json& regen = answer["regen"];
      regen.erase("assemblies");
      const bool partOk =
          (!regen.contains("failed") || regen["failed"].empty()) &&
          !regen.contains("unbuilt") && !regen.contains("owners") &&
          !regen.contains("jobs") && !regen.contains("drawings");
      if (broke)
        regen["assemblies"] = *problems->assemblies;
      regen["ok"] = partOk && !broke;
    } else if (broke) {
      answer["regen"] = {{"ok", false},
                         {"failed", json::array()},
                         {"warnings", json::array()},
                         {"assemblies", *problems->assemblies}};
    }
    return Next::Answer;
  }

  std::string Waiting(const ui::AppState&) const override {
    std::string names;
    for (const std::string& a : m_assemblies)
      names += (names.empty() ? "'" : ", '") + a + "'";
    return "the follow-up solve of " + names +
           ", waiting for heavy features still building in parts it places";
  }

private:
  json m_result;
  std::vector<std::string> m_assemblies;
};

// Whether a call on this part may leave a heavy feature building, so its
// `digest` must be recomputed against the bodies from before it.
bool MayBuildHeavy(const Document* doc, const std::string& method) {
  if (doc == nullptr)
    return false;
  if (method == "add_feature" || method == "batch")
    return true;
  for (const auto& f : doc->GetFeatures())
    if (f->MayBuildOffFrame())
      return true;
  return false;
}

} // namespace

void RemoteServer::PollParked(ui::AppState& state) {
  std::vector<Request> resume;
  for (auto it = m_parked.begin(); it != m_parked.end();) {
    Parked& parked = **it;
    // Nobody to answer: the passes keep cutting (they are cached, and paid
    // for), the answer is simply not sent. By the connection's number, which
    // is never reused, not its fd, which the kernel hands to the next client
    // as soon as it is closed. And said in the log: a parked answer dropped
    // in silence is a client that waits forever with nothing to read.
    if (!ConnectionOpen(parked.request.connection)) {
      LOG_INFO("Remote control: {} (id {}) parked for connection {}, which "
               "closed; its answer is not sent",
               parked.request.method, parked.request.id.dump(),
               parked.request.connection);
      it = m_parked.erase(it);
      continue;
    }
    json answer;
    remote::CamParking::Next next = remote::CamParking::Next::Wait;
    try {
      const watchdog::Label label("RPC " + parked.request.method + " (parked)");
      next = parked.wait->Poll(state, *parked.params, answer);
    } catch (...) {
      // The ladder's rule (below): a handler that fell over says `internal`.
      const remote::CaughtError caught =
          remote::DescribeCurrentException(parked.request.method);
      RespondError(parked.request.connection, parked.request.id,
                   parked.request.method, caught.message, caught.diagnostic);
      it = m_parked.erase(it);
      continue;
    }
    // The frames run on while a request waits here, so the frame watchdog
    // never sees it: a wait past its threshold is said in the log, and its
    // end too (docs/architecture.md#requests-that-wait). A set_active_part
    // once waited five minutes behind a tessellation job with no line at all.
    const double waited = std::chrono::duration<double>(
                              std::chrono::steady_clock::now() - parked.since)
                              .count();
    if (next == remote::CamParking::Next::Wait) {
      const double threshold = watchdog::Threshold();
      if (!parked.reported && threshold > 0.0 && waited >= threshold) {
        parked.reported = true;
        const std::string what = parked.wait->Waiting(state);
        LOG_WARN("rpc {} (id {}) has waited {:.1f} s, parked on {}",
                 parked.request.method, parked.request.id.dump(), waited,
                 what.empty() ? "its work" : what);
      }
      ++it;
      continue;
    }
    if (parked.reported)
      LOG_INFO("rpc {} (id {}) waited {:.1f} s, parked", parked.request.method,
               parked.request.id.dump(), waited);
    if (next == remote::CamParking::Next::Dispatch) {
      if (!parked.gate)
        parked.request.resumed = true;
      resume.push_back(std::move(parked.request));
    } else if (auto unknown = parked.params->UnknownKeys(); !unknown.empty()) {
      RespondError(parked.request.connection, parked.request.id,
                   parked.request.method,
                   UnknownParamError(parked.request.method, unknown,
                                     parked.params->SeenKeys()));
    } else {
      if (m_recording.is_open()) {
        m_recording << json{{"method", parked.request.method},
                            {"params", parked.request.params}}
                           .dump()
                    << "\n";
        m_recording.flush();
      }
      RespondAnswer(parked.request.method, parked.request.connection,
                    parked.request.id, answer);
    }
    it = m_parked.erase(it);
  }
  if (resume.empty())
    return;
  // At the HEAD of the queue, in the order they were parked: each is its
  // client's oldest request, and its client's later ones wait behind it.
  std::lock_guard<std::mutex> lock(m_queueMutex);
  for (auto r = resume.rbegin(); r != resume.rend(); ++r)
    m_requests.push_front(std::move(*r));
}

namespace {

// The RPC lines of the activity journal: one per call, by method name only —
// the params can be large, and they name the user's files
// (docs/architecture.md#crashes-and-stalls). A run of the same call that
// changed nothing is one line, not one per call: a client polling get_state
// would otherwise bury the edits it is there to show.
std::string g_lastRpcLogged;
bool g_lastRpcEdited = false;

bool SameEdits(const EditMarks& a, const EditMarks& b) {
  return a.document == b.document && a.commandDepth == b.commandDepth &&
         a.assembly == b.assembly && a.assemblyUndo == b.assemblyUndo &&
         a.drawing == b.drawing && a.drawingUndo == b.drawingUndo &&
         a.job == b.job && a.jobUndo == b.jobUndo &&
         a.projectVarUndo == b.projectVarUndo && a.activePart == b.activePart &&
         a.activeStamp == b.activeStamp;
}

void LogRpc(const std::string& method, const nlohmann::json& params) {
  if (method == g_lastRpcLogged && !g_lastRpcEdited)
    return;
  g_lastRpcLogged = method;
  if (method != "batch" || !params.is_object() || !params.contains("calls") ||
      !params["calls"].is_array()) {
    LOG_INFO("rpc: {}", method);
    return;
  }
  // A batch names its calls: it is the one method whose name says nothing.
  std::string calls;
  size_t shown = 0;
  for (const auto& call : params["calls"]) {
    if (shown == 12) {
      calls += ", …";
      break;
    }
    calls += (shown++ == 0 ? "" : ", ") +
             (call.is_object() && call.contains("method") &&
                      call["method"].is_string()
                  ? call["method"].get<std::string>()
                  : std::string("?"));
  }
  LOG_INFO("rpc: batch [{}]", calls);
}

// Whether the call it spans edited anything, for the next LogRpc.
struct RpcEditWatch {
  const ui::AppState& state;
  EditMarks before;
  explicit RpcEditWatch(const ui::AppState& s)
      : state(s), before(MarkEdits(s, false)) {}
  ~RpcEditWatch() {
    g_lastRpcEdited = !SameEdits(before, MarkEdits(state, false));
  }
};

} // namespace

size_t RemoteServer::ProcessPending(ui::AppState& state) {
  if (!m_running)
    return 0;
  // Remote activity this tick, for the idle pacer: requests executed, plus
  // one while an async job still spans frames (a ui action driven by the
  // test engine, a staged screenshot, a sheet render) — those need the loop
  // at full rate to make progress.
  size_t activity = 0;

  m_state = &state; // UI actions read it from the engine's coroutine

  // Fractional viewport coordinates are resolved against the 3D viewport's
  // rect, so snapshot it while we are on the main thread with `state` in hand.
#ifdef HAVE_TEST_ENGINE
  s_ViewportPos = ImVec2(state.viewportPos.x, state.viewportPos.y);
  s_ViewportSize = ImVec2(state.viewportSize.x, state.viewportSize.y);
#endif

  // Store a finished background job (a solve, a mesh, an adaptive pass…)
  // even if the client never polls for it — this is the RPC pump's own
  // main-thread join point, and it applies before it answers.
  ui::ReapBackgroundJobs(state);
  // Immediately start any queued next heavy feature build and trigger deferred
  // route solves so RPC callers polling `background_jobs` see no empty-tick
  // gap.
  ui::PollFeatureBuilds(state);
  // A study job dies with the connection that started it, unless it was
  // asked to outlive it (docs/simulation/README.md#studies-as-jobs).
  {
    std::vector<uint64_t> closed;
    {
      std::lock_guard<std::mutex> lock(m_clientsMutex);
      closed.swap(m_closedConnections);
    }
    for (uint64_t connection : closed)
      if (const size_t n = ui::CancelJobsOwnedBy(state, connection,
                                                 "its client disconnected"))
        LOG_INFO("Remote control: cancelled {} study job(s) of a client that "
                 "disconnected",
                 n);
  }
  // Parked requests next: one whose passes just landed is answered on the
  // same tick, ahead of anything that arrived since.
  PollParked(state);
  // While one waits, the loop stays at full rate so it is answered the tick
  // its work lands (docs/rendering/frame-pacing.md#idle-throttle).
  const auto parkedActivity = [this] { return m_parked.empty() ? 0u : 1u; };

  // Finish an in-flight UI action once the engine is done with it
#ifdef HAVE_TEST_ENGINE
  if (m_uiActionInFlight)
    state.remoteInputFrames = kRemoteInputFrames;
  else if (state.remoteInputFrames > 0)
    state.remoteInputFrames--;
  if (m_uiActionInFlight && ImGuiTestEngine_IsTestQueueEmpty(m_engine)) {
    m_uiActionInFlight = false;
    m_uiAction = nullptr;
    if (s_UiActionTest->Output.Status == ImGuiTestStatus_Success) {
      RespondAnswer(m_uiActionMethod, m_uiActionConnection, m_uiActionId,
                    m_uiActionResult);
    } else {
      const std::string why = UiActionFailureReason(s_UiActionTest);
      LOG_ERROR("Remote UI action failed: {}",
                why.empty() ? "no reason logged" : why);
      RespondError(m_uiActionConnection, m_uiActionId, m_uiActionMethod,
                   why.empty() ? "ui action failed"
                               : "ui action failed: " + why);
    }
  }
#endif

  // V3 sheet pump: one captured view per frame. Runs before the request
  // loop so the camera write for the next tile lands ahead of this frame's
  // scene update, and requests stay queued while a job is active.
  state.sheetCapture = m_sheet.active; // hide viewport chrome in the tiles
  if (m_sheet.active && !m_screenshotPending) {
    if (m_sheet.nextView < m_sheet.views.size()) {
      if (!ApplyStandardView(state, m_sheet.views[m_sheet.nextView], true,
                             m_sheet.hasFocus ? &m_sheet.focusMin : nullptr,
                             m_sheet.hasFocus ? &m_sheet.focusMax : nullptr)) {
        RespondError(m_sheet.connection, m_sheet.id, "render_sheet",
                     "unknown view: " + m_sheet.views[m_sheet.nextView] +
                         "; views: front, back, left, right, top, bottom, iso");
        for (const std::string& tile : m_sheet.tilePaths)
          std::filesystem::remove(tile);
        m_sheet = SheetJob{};
      } else {
        m_screenshotPath = m_sheet.tilePaths[m_sheet.nextView];
        m_screenshotPending = true;
        m_screenshotHeldFrames = 0;
        m_sheet.nextView++;
      }
    } else {
      rendersheet::Spec spec;
      spec.tilePaths = m_sheet.tilePaths;
      spec.labels = m_sheet.views;
      spec.footer = m_sheet.footer;
      spec.cropX = m_sheet.cropX;
      spec.cropY = m_sheet.cropY;
      spec.cropW = m_sheet.cropW;
      spec.cropH = m_sheet.cropH;
      std::string err;
      if (rendersheet::Composite(spec, m_sheet.outPath, &err)) {
        remote::RenderSheetAnswer resp;
        resp.path = m_sheet.outPath;
        resp.views = m_sheet.views;
        resp.footer = m_sheet.footer;
        if (!m_sheet.warnings.empty())
          resp.warnings = m_sheet.warnings;
        RespondAnswer("render_sheet", m_sheet.connection, m_sheet.id,
                      remote::Answer(resp));
      } else {
        RespondError(m_sheet.connection, m_sheet.id, "render_sheet", err);
      }
      for (const std::string& tile : m_sheet.tilePaths)
        std::filesystem::remove(tile);
      m_sheet = SheetJob{};
    }
  }

  // Serialize UI actions and screenshots: one at a time
  while (true) {
    // A lost device is rebuilt at the next frame boundary
    // (docs/rendering/README.md#rebuilding-the-device): requests wait for
    // it, as they wait for any frame, rather than meet a device that is
    // gone. Only the backstop refuses (below).
    if (state.renderer.lost && !state.renderer.backstop)
      return activity + 1;
    // A build the last call left waiting is a job before the next call is
    // read, as it is at the head of the tick: a call queued behind an
    // open_project that left a part other than the active one building
    // found no job, the build waiting for the next tick
    // (heavy_feature_smoke.py::placed_while_building).
    if (activity > 0)
      ui::PollFeatureBuilds(state);
    Request request;
    {
      std::lock_guard<std::mutex> lock(m_queueMutex);
      if ((m_uiActionInFlight || m_screenshotPending || m_sheet.active))
        return activity + 1; // in flight: full rate until it completes
      // The oldest request whose client has none parked: a parked request
      // holds only its OWN connection's later ones, so a second client's
      // ping or get_state is answered while a cam_verify waits.
      auto next = m_requests.begin();
      for (; next != m_requests.end(); ++next) {
        bool held = false;
        for (const std::shared_ptr<Parked>& parked : m_parked)
          held |= parked->request.connection == next->connection;
        if (!held)
          break;
      }
      if (next == m_requests.end())
        return activity + parkedActivity();
      request = std::move(*next);
      m_requests.erase(next);
    }
    activity++;

    // Every key against the method's describe row, BEFORE anything runs --
    // parking, a handler, a UI action, a screenshot. A key no path of the
    // handler reads is refused while refusing still means "nothing
    // happened": cam_post {_timeout} used to write its G-code and only then
    // say the call was wrong (docs/scripting/rpc.md#parameters).
    if (!request.resumed) {
      // A method with an inspection contract refuses through it first: its
      // refusals carry a machine-readable diagnostic the plain one has not.
      try {
        remote::ValidateInspectionRequest(request.method, request.params);
      } catch (const remote::ContractError& e) {
        RespondError(request.connection, request.id, request.method, e.what(),
                     e.diagnostic);
        continue;
      }
      std::optional<remote::ContractError> refusal =
          UndeclaredParamsError(request.method, request.params);
      if (!refusal)
        refusal = NulStringError(request.method, request.params);
      // Then the values, for a method whose row is typed
      // (docs/scripting/rpc.md#typed-contracts): a missing key, a wrong
      // type, an enum or a range is refused here, before anything runs.
      if (!refusal) {
        try {
          ValidateRequestContract(request.method, request.params);
        } catch (const remote::ContractError& e) {
          refusal = e;
        }
      }
      if (refusal) {
        RespondError(request.connection, request.id, request.method,
                     refusal->what(), refusal->diagnostic);
        continue;
      }
    }

    // At the backstop nothing draws again
    // (docs/rendering/README.md#a-lost-device): a capture, a still, a face
    // picked by mesh — and a UI action, whose ImGui frame no longer runs and
    // would never answer — is refused by its code before it is queued, and
    // everything else still answers.
    if (state.renderer.lost && (remote::MethodFlagsOf(request.method) &
                                (remote::NeedsRenderer | remote::UiAction))) {
      RespondError(
          request.connection, request.id, request.method,
          remote::DeviceLostMessage(request.method, state.renderer.lostReason),
          remote::DeviceLostDiagnostic(request.method,
                                       state.renderer.lostReason));
      continue;
    }
    // A --headless instance brings its renderer up the first time a method
    // that draws is asked for, before a request is queued or a capture
    // handshake staged; when none can be had the call is refused here
    // (docs/rendering/README.md#starting-the-renderer-when-first-asked).
    if (remote::MethodFlagsOf(request.method) & remote::NeedsRenderer) {
      std::string why;
      if (!remote::EnsureRenderer(state, &why)) {
        RespondError(request.connection, request.id, request.method,
                     remote::NoRendererMessage(request.method, why),
                     remote::NoRendererDiagnostic(request.method, why));
        continue;
      }
    }

    // Routes solving or parts meshing off the frame: a call that would wait
    // for them on the main thread waits parked, before anything of it runs
    // (JobGate, above). A tab switch away from a meshing assembly stops the
    // job instead: its parts have nowhere to go once the tab is left.
    (void)remote::LeaveAssemblyMeshing(state, request.method, request.params);
    if (HeldByJobs(state, request.method, request.params)) {
      auto parked = std::make_shared<Parked>();
      parked->request = std::move(request);
      parked->params =
          std::make_unique<remote::RpcParams>(parked->request.params);
      parked->wait = std::make_unique<JobGate>(parked->request.method,
                                               parked->request.params);
      parked->gate = true;
      m_parked.push_back(std::move(parked));
      continue;
    }
    // A look: the exact fit an open left for it is made first, once nothing
    // meshes off the frame, before the call sets anything of its own (a
    // view, a capture's size) (docs/rendering/README.md
    // #the-camera-fit-waits-for-a-look).
    if (remote::MethodFlagsOf(request.method) & remote::NeedsRenderer)
      ui::SettleCameraFit(state);

    // The gate (docs/modeling/derived.md#copies-that-keep-up): a call whose
    // answer reads geometry first brings every following cross-part link
    // up to date, in link order, and says so in its own response. An edit
    // that only queues (Deferrable) does not, so a run of them is not
    // interleaved with updates of the parts copying what they change.
    if (!(remote::MethodFlagsOf(request.method) & remote::Deferrable)) {
      const std::vector<ui::LinkUpdate> took = ui::RefreshLinks(state);
      if (!took.empty()) {
        if (!request.linksUpdated.is_array())
          request.linksUpdated = json::array();
        for (json& u : LinksUpdatedAnswer(took))
          request.linksUpdated.push_back(std::move(u));
      }
    }

    // A request that would compute on the frame waits instead
    // (remote/RemoteParking.h): a CAM one on its passes, a drawing one on its
    // projection, an exact interference of two named sides on its boolean, a
    // check_attachment on its job, a motion_clearance on its job, a
    // route_report or a route_clip_sites on its own, a clip_route on its
    // sites,
    // a synchronous requirements check on its job, an import_step on the
    // import job, an align_import best_fit on its align job. A
    // `batch` never parks -- its calls run inside HandleSemantic, one
    // transaction -- and neither does a request coming back from parking.
    if (!request.resumed) {
      auto parked = std::make_shared<Parked>();
      parked->request = std::move(request);
      parked->params =
          std::make_unique<remote::RpcParams>(parked->request.params);
      try {
        const watchdog::Label label("RPC " + parked->request.method +
                                    " (parking)");
        // Who is asking, for a job a parked request starts to belong to.
        struct Caller {
          ui::AppState& state;
          ~Caller() { state.rpcConnection = 0; }
        } caller{state};
        state.rpcConnection = parked->request.connection;
        // A geometry read waits while a part it may read builds a heavy
        // feature (BuildGate, above).
        if (const std::optional<bool> activeOnly =
                BuildGateFor(state, parked->request.method))
          parked->wait = std::make_unique<BuildGate>(*activeOnly);
        if (!parked->wait)
          parked->wait = remote::ParkCamRequest(state, parked->request.method,
                                                *parked->params);
        if (!parked->wait)
          parked->wait = remote::ParkDrawingRequest(
              state, parked->request.method, *parked->params);
        if (!parked->wait)
          parked->wait = remote::ParkAssemblyRequest(
              state, parked->request.method, *parked->params);
        if (!parked->wait)
          parked->wait = remote::ParkMotionRequest(
              state, parked->request.method, *parked->params);
        if (!parked->wait)
          parked->wait = remote::ParkRoutingRequest(
              state, parked->request.method, *parked->params);
        if (!parked->wait)
          parked->wait = remote::ParkInspectionRequest(
              state, parked->request.method, parked->request.params,
              *parked->params);
        if (!parked->wait)
          parked->wait = remote::ParkRequirementsRequest(
              state, parked->request.method, parked->request.params);
        if (!parked->wait)
          parked->wait = remote::ParkCheckModelRequest(
              state, parked->request.method, *parked->params);
        if (!parked->wait)
          parked->wait = remote::ParkBeamSizingRequest(
              state, parked->request.method, parked->request.params);
        if (!parked->wait)
          parked->wait = remote::ParkSettingsRequest(
              state, parked->request.method, *parked->params);
        if (!parked->wait)
          parked->wait = remote::ParkImportRequest(
              state, parked->request.method, *parked->params);
        if (!parked->wait)
          parked->wait = remote::ParkModelingRequest(
              state, parked->request.method, *parked->params);
      } catch (...) {
        parked->wait = nullptr; // the handler says what went wrong
      }
      if (parked->wait) {
        m_parked.push_back(std::move(parked));
        continue;
      }
      request = std::move(parked->request);
    }

    // Outside the try: the catch below reports which keys the handler read,
    // which is half of what makes a type error fixable from the message.
    remote::RpcParams params{request.params};
    // Where the active tab's histories stood while a semantic handler runs:
    // a call it refuses -- a type error on its fifth key, a range check after
    // the edit it guards -- is taken back whole, so an error means nothing
    // happened (docs/scripting/rpc.md#a-refused-call-changes-nothing). Not
    // for a method that reaches outside the document (NotInBatch: a file, a
    // tab, the git tree), which has nothing here to roll back and may have
    // moved the tab the marks were taken on; and not for `batch`, which
    // takes its own.
    std::optional<EditMarks> marks;
    const auto rolledBack = [&]() -> std::string {
      if (!marks)
        return {};
      const EditMarks taken = *marks;
      marks.reset();
      std::string undone;
      try {
        undone = RollBackEdits(state, taken);
      } catch (const std::exception& e) {
        return std::string(" Rolling the call back failed too: ") + e.what();
      } catch (const Standard_Failure&) {
        return " Rolling the call back failed too (OpenCASCADE).";
      }
      return undone.empty() ? std::string()
                            : " The call was rolled back (" + undone +
                                  "), so the document is as it was.";
    };
    try {
      bool handled = false;
      // Named on the watchdog's stall line if it takes that long.
      const watchdog::Label rpcLabel("RPC " + request.method);
      LogRpc(request.method, request.params);
      const RpcEditWatch editWatch(state);
      // Who is asking, for a study job to belong to and a synchronous run to
      // stop on; cleared however the handler leaves.
      struct Caller {
        ui::AppState& state;
        ~Caller() {
          state.rpcConnection = 0;
          state.rpcCallerGone = nullptr;
        }
      } caller{state};
      state.rpcConnection = request.connection;
      state.rpcCallerGone = [this, connection = request.connection] {
        return !ConnectionOpen(connection);
      };
      if (request.method != "batch" &&
          !(remote::MethodFlagsOf(request.method) &
            (remote::NotInBatch | remote::UiAction)))
        marks = MarkEdits(state);
      // What a heavy build the call may start needs to answer it
      // (BuildWait): the part as it was, and whether the call moved it.
      ui::OptPartsIntoOffFrameBuilds(state);
      const Document* docBefore = state.document.get();
      const uint64_t saveStampBefore =
          docBefore != nullptr ? docBefore->SaveStamp() : 0;
      const uint64_t openingsBefore =
          docBefore != nullptr ? ui::OpeningFeaturesDigest(*docBefore) : 0;
      const uint64_t serialBefore =
          docBefore != nullptr ? docBefore->PendingSerial() : 0;
      const std::vector<std::string> deferredBefore =
          ui::DeferredAssemblySolves(state);
      const json preDigestHeavy = MayBuildHeavy(docBefore, request.method)
                                      ? remote::BodyDigestJson(*docBefore)
                                      : json();
      const bool watchRequirements =
          !remote::IsRequirementsMethod(request.method) &&
          remote::MayAttachRequirements(request.method);
      const auto reportedBefore =
          watchRequirements ? remote::SnapshotReportedStates(state)
                            : std::vector<std::pair<uint64_t, std::string>>{};
      json result;
      try {
        // A resumed call may park on a further trial: fit "reduce" tries a
        // size the first trial named, which no store holds yet.
        const remote::HeavyTrialScope trial(
            request.trials < remote::kTrialBuilds &&
            (request.method == "add_feature" ||
             request.method == "modify_feature"));
        g_linksTaken = json::array();
        const AllowDigestDeferral deferral(request.method != "batch");
        result = HandleSemantic(request, state, handled, params);
        if (!g_linksTaken.empty()) {
          if (!request.linksUpdated.is_array())
            request.linksUpdated = json::array();
          for (json& u : g_linksTaken)
            request.linksUpdated.push_back(std::move(u));
          g_linksTaken = json::array();
        }
      } catch (const remote::HeavyTrialNeeded& need) {
        // Thrown before the handler's first edit; nothing to take back, but
        // the marks are dropped the way a refusal drops them.
        (void)rolledBack();
        const std::string name = need.request->featureName;
        const uint64_t job =
            ui::StartTrialBuild(state, need.request, request.connection);
        auto parked = std::make_shared<Parked>();
        request.trials++;
        parked->request = std::move(request);
        parked->params =
            std::make_unique<remote::RpcParams>(parked->request.params);
        (void)parked->params->raw(); // read again when it is dispatched
        parked->wait =
            std::make_unique<TrialWait>(parked->request.method, job, name);
        m_parked.push_back(std::move(parked));
        continue;
      }
      ui::OptPartsIntoOffFrameBuilds(state);
      if (!handled)
        marks.reset(); // nothing ran: what follows is a capture or the GUI
      if (handled) {
        // A key the row lists but THIS path never read: a key that means
        // nothing in the mode the call asked for (`target` on an op whose
        // depths were typed). A key outside the row never gets here -- it was
        // refused before the handler ran -- so this is the narrow remainder,
        // and the edit is rolled back with the refusal. A method that reaches
        // outside the document has nothing to roll back, so it says that it
        // ran rather than let the error read as "nothing happened".
        if (auto unknown = params.UnknownKeys(); !unknown.empty()) {
          const bool undoable = marks.has_value();
          std::string message =
              UnknownParamError(request.method, unknown, params.SeenKeys());
          message += undoable
                         ? rolledBack()
                         : " The call had already run: '" + request.method +
                               "' reaches outside the document, so it "
                               "cannot be rolled back.";
          RespondError(request.connection, request.id, request.method, message);
          continue;
        }
        // A route's part is its route's to write
        // (docs/assemblies/routing.md#the-route-part): an edit that changed
        // one is taken back whole and refused, naming the route.
        if (state.document.get() == docBefore) {
          std::string why =
              remote::RoutePartEditRefusal(state, docBefore, saveStampBefore);
          if (why.empty())
            why = ui::SpringPartEditRefusal(state, docBefore, saveStampBefore);
          // An assembly's openings are its own to write
          // (docs/assemblies/routing.md#the-opening-feature).
          if (why.empty())
            why = ui::OpeningEditRefusal(state, docBefore, openingsBefore);
          if (!why.empty()) {
            RespondError(request.connection, request.id, request.method,
                         why + (marks ? rolledBack()
                                      : std::string(" The call had already "
                                                    "run and reaches outside "
                                                    "the document, so it "
                                                    "could not be rolled "
                                                    "back.")));
            continue;
          }
        }
        // Beside every errored_mates (a move's is in its `solve`), the
        // routes the same solve left errored and those whose solve fails a
        // check; and a part edit that broke a route's stop says so in its
        // own regen (docs/assemblies/routing.md#errors).
        if (result.is_object()) {
          const auto routes = [&](json& at) {
            if (!at.is_object() || !at.contains("errored_mates"))
              return;
            // ...and what errored_mates counts, named: an inner mate or
            // relation of a flexible placement by its path
            // (docs/assemblies/README.md#errors-inside-a-flexible-placement).
            if (!at.contains("errors") && at["errored_mates"].is_number() &&
                at["errored_mates"] != 0)
              if (json er = remote::SolveErrorsJson(state); !er.is_null())
                at["errors"] = std::move(er);
            // Solved once the heavy features building land: what they
            // would say now is the run before this call
            // (docs/assemblies/routing.md#solving-off-the-frame).
            if (state.assembly &&
                ui::RouteSolveDeferred(state, ui::ActiveSlotId(state))) {
              at["routes_pending"] =
                  "the routes are solved once the heavy features still "
                  "building land: list_routes or route_report answers "
                  "then";
              return;
            }
            if (!at.contains("errored_routes"))
              if (json er = remote::ErroredRoutesJson(state); !er.is_null())
                at["errored_routes"] = std::move(er);
            if (!at.contains("failing_routes"))
              if (json fr = remote::FailingRoutesJson(state); !fr.empty())
                at["failing_routes"] = std::move(fr);
          };
          routes(result);
          if (result.contains("solve"))
            routes(result["solve"]);
          if (result.contains("regen") && state.document &&
              state.document.get() == docBefore &&
              state.document->SaveStamp() != saveStampBefore)
            remote::AttachBrokenRoutes(state, *state.document, result);
        }
        const std::optional<EditMarks> marksTaken = marks;
        marks.reset();
        // An expression requirement the call moved answers in the call's
        // own response, as `regen` reports a broken feature
        // (docs/requirements/README.md#expression). The requirement verbs
        // answer their rows themselves.
        if (result.is_object() && !result.contains("requirements") &&
            watchRequirements) {
          json moved =
              remote::RefreshRequirementsAfterCall(state, reportedBefore);
          if (!moved.empty())
            result["requirements"] = std::move(moved);
        }
        // Session recording (S4): successful semantic requests only — a
        // throwing call mutates nothing, so replay equivalence holds without
        // it (UI actions/screenshots are also skipped: not
        // headless-replayable).
        if (m_recording.is_open() && request.method != "ping") {
          m_recording << json{{"method", request.method},
                              {"params", request.params}}
                             .dump()
                      << "\n";
          m_recording.flush();
        }
        // A guarded write answers with the revision it left, so the next
        // write in a chain can guard against this one
        // (docs/scripting/rpc.md#the-revision-guard).
        if (request.params.is_object() &&
            request.params.contains("expect_revision") && result.is_object())
          result["revision"] = ActiveRevision(state);
        if (request.linksUpdated.is_array() && result.is_object()) {
          json& took = result["links_updated"];
          if (!took.is_array())
            took = json::array();
          for (const json& u : request.linksUpdated)
            took.push_back(u);
        }
        // The call left its part building a heavy feature: it answers when
        // the build lands (BuildWait, above).
        if (Document* doc = state.document.get();
            doc != nullptr && doc->PendingBuild() != nullptr &&
            (doc != docBefore || doc->SaveStamp() != saveStampBefore ||
             doc->PendingSerial() != serialBefore)) {
          const uint64_t slot = ui::FeatureBuildSlotOf(state, doc);
          const bool pushed =
              marksTaken && state.commands &&
              state.commands->UndoDepth() > marksTaken->commandDepth;
          const uint64_t stampAfter =
              pushed || request.method == "batch"
                  ? (state.commands ? state.commands->TopUndoStamp() : 0)
                  : 0;
          uint64_t edited = 0;
          if ((request.method == "add_feature" ||
               request.method == "modify_feature") &&
              result.is_object() && result.contains("id") &&
              result["id"].is_number_unsigned())
            edited = result["id"].get<uint64_t>();
          auto parked = std::make_shared<Parked>();
          parked->request = std::move(request);
          parked->params =
              std::make_unique<remote::RpcParams>(parked->request.params);
          (void)parked->params->raw(); // its keys were checked when it ran
          parked->wait = std::make_unique<BuildWait>(
              parked->request.method, std::move(result), marksTaken,
              docBefore == doc ? preDigestHeavy : json::array(), slot,
              stampAfter, edited, doc->PendingBuild()->featureName);
          // The edit's build starts now, not at the end of the tick, so the
          // job is listed the moment the call is parked.
          ui::PollFeatureBuilds(state);
          m_parked.push_back(std::move(parked));
          continue;
        }
        // The call left an assembly's follow-up solve waiting for a part's
        // heavy feature build: it answers once that solve has run, with
        // what the solve left broken (AssemblySolveWait, above).
        if (std::vector<std::string> waiting =
                NewlyDeferred(state, deferredBefore);
            !waiting.empty()) {
          auto parked = std::make_shared<Parked>();
          parked->request = std::move(request);
          parked->params =
              std::make_unique<remote::RpcParams>(parked->request.params);
          (void)parked->params->raw(); // its keys were checked when it ran
          parked->wait = std::make_unique<AssemblySolveWait>(
              std::move(result), std::move(waiting));
          m_parked.push_back(std::move(parked));
          continue;
        }
        // A digest of many bodies not yet measured: answered once a job
        // has measured them off the frame (remote::DeferDigest).
        if (g_digestDeferral.deferred &&
            ui::FeatureBuildDoc(
                state, ui::FeatureBuildSlotOf(state, g_digestDeferral.doc)) ==
                g_digestDeferral.doc) {
          auto parked = std::make_shared<Parked>();
          parked->request = std::move(request);
          parked->params =
              std::make_unique<remote::RpcParams>(parked->request.params);
          (void)parked->params->raw(); // its keys were checked when it ran
          parked->wait = std::make_unique<DigestWait>(
              state, std::move(result), *g_digestDeferral.doc,
              std::move(g_digestDeferral.before));
          g_digestDeferral = {};
          m_parked.push_back(std::move(parked));
          continue;
        }
        g_digestDeferral = {};
        RespondAnswer(request.method, request.connection, request.id, result);
        continue;
      }
      if (request.method == "screenshot") {
        // Drawing sheets are drawn by the GUI layer, which the headless
        // capture deliberately excludes — returning the empty frame here
        // cost a real session an eyeball round on five blank PNGs.
        if (m_mode == RemoteMode::Headless && state.drawing) {
          RespondError(request.connection, request.id, request.method,
                       "a drawing sheet renders in the GUI layer, which "
                       "--headless does not draw — export_drawing writes "
                       "the sheet as SVG/PDF, or screenshot from a windowed "
                       "instance");
          continue;
        }
        // Optional `view` reorients + fits before the capture, matching the
        // MCP wrapper so raw callers get the oriented shot too.
        if (request.params.contains("view")) {
          const std::string view = request.params.at("view").get<std::string>();
          if (!ApplyStandardView(state, view,
                                 request.params.value("fit", true))) {
            RespondError(
                request.connection, request.id, request.method,
                "unknown view: " + view +
                    "; views: front, back, left, right, top, bottom, iso");
            continue;
          }
        }
        m_screenshotId = request.id;
        m_screenshotConnection = request.connection;
        m_screenshotPath = request.params.at("path").get<std::string>();
        m_screenshotPending = true;
        m_screenshotHeldFrames = 0;
        return activity + parkedActivity(); // main loop captures after
      }
      if (request.method == "render_sheet") {
        // V3: stage a multi-view sheet job; the ProcessPending pump captures
        // one view per frame and composites when all tiles are in.
        const std::string outPath =
            request.params.at("path").get<std::string>();
        std::vector<std::string> views = {"iso", "front", "right", "top"};
        if (request.params.contains("views")) {
          views.clear();
          for (const auto& v : request.params.at("views"))
            views.push_back(v.get<std::string>());
        }
        if (views.empty() || views.size() > 6) {
          RespondError(request.connection, request.id, request.method,
                       "render_sheet takes 1..6 views");
          continue;
        }
        m_sheet = SheetJob{};
        m_sheet.views = views;
        m_sheet.outPath = outPath;
        m_sheet.footer = BuildSheetFooter(state, state.document.get());
        for (size_t i = 0; i < views.size(); i++)
          m_sheet.tilePaths.push_back(
              (std::filesystem::temp_directory_path() /
               ("designer-sheet-" + std::to_string(m_port) + "-" +
                std::to_string(i) + ".png"))
                  .string());
        // Crop each tile to the 3D viewport (panel chrome stays out of the
        // sheet). Framebuffer scale is 1 on this platform; Composite clamps
        // a stale rect instead of failing.
        m_sheet.cropX = static_cast<int>(state.viewportPos.x);
        m_sheet.cropY = static_cast<int>(state.viewportPos.y);
        m_sheet.cropW = static_cast<int>(state.viewportSize.x);
        m_sheet.cropH = static_cast<int>(state.viewportSize.y);
        if (request.params.contains("focus")) {
          // Round-8 retro: frame ONE occurrence large in every view — the
          // bend-direction misread happened because the interesting part
          // was 40 pixels tall in a whole-dock tile.
          if (state.assembly == nullptr) {
            RespondError(request.connection, request.id, request.method,
                         "focus frames an occurrence, so it needs an "
                         "assembly tab (see list_parts)");
            continue;
          }
          const nlohmann::json& f = request.params.at("focus");
          const Occurrence* found = nullptr;
          if (f.is_string()) {
            try {
              found = remote::UniqueNamed(
                  state.assembly->GetOccurrences(), f.get<std::string>(),
                  "focus",
                  [](const Occurrence& x) -> const std::string& {
                    return x.name;
                  },
                  [](const Occurrence& x) { return x.id; });
            } catch (const std::exception& e) {
              RespondError(request.connection, request.id, request.method,
                           e.what());
              continue;
            }
          } else {
            found = state.assembly->FindById(f.get<uint64_t>());
          }
          if (found == nullptr) {
            RespondError(request.connection, request.id, request.method,
                         "no occurrence " + f.dump() +
                             " to focus (see list_occurrences)");
            continue;
          }
          const Document* pd = ui::OccurrencePartDoc(state, *found);
          glm::dvec3 lo(0.0), hi(0.0);
          if (pd == nullptr ||
              !Measure::WorldBounds(pd->GetBodies(),
                                    ui::OccurrenceMatrix(*found), lo, hi)) {
            RespondError(request.connection, request.id, request.method,
                         "occurrence '" + found->name +
                             "' has no geometry to frame");
            continue;
          }
          // The camera frames in float; the box narrows here.
          m_sheet.focusMin = glm::vec3(lo);
          m_sheet.focusMax = glm::vec3(hi);
          m_sheet.hasFocus = true;
          m_sheet.footer.insert(m_sheet.footer.begin(),
                                "FOCUS: " + found->name);
        }
        m_sheet.id = request.id;
        m_sheet.connection = request.connection;
        m_sheet.active = true;
        // the pump kicks tile 0 next frame; requests queue behind
        return activity + parkedActivity();
      }
      if (!UiActionsAvailable() && IsUiAction(request.method)) {
        // Two different reasons, two different remedies: no GUI at all
        // (--headless renders but draws no interface), or nothing to click
        // WITH (this build has no test engine). Saying which is the
        // difference between "run it differently" and "build it
        // differently".
        RespondError(
            request.connection, request.id, request.method,
            m_mode == RemoteMode::Headless
                ? "UI actions are unavailable in --headless — there is no "
                  "GUI to drive. The semantic RPCs and renders all work; "
                  "ui_action needs a window (tools/headless-preview.sh "
                  "--gui)."
                : "UI actions need the ImGui Test Engine, and this build was "
                  "configured with -DENABLE_TEST_ENGINE=OFF. The semantic "
                  "RPCs (add_feature, measure, screenshot, …) all work.");
        continue;
      }
      if (QueueUiAction(request)) {
        // response sent when the engine finishes the action
        return activity + parkedActivity();
      }
      // Named close matches, as describe and help do: "unknown method:
      // import_stl" left a caller nowhere, and the rpc tool's description
      // promised the close matches it did not give.
      RespondError(request.connection, request.id, request.method,
                   UnknownMethodError(request.method));
    } catch (const remote::ContractError& e) {
      json diagnostic = e.diagnostic;
      // RpcParams' missing-key refusal does not know its method.
      if (diagnostic.value("operation", "").empty())
        diagnostic["operation"] = request.method;
      RespondError(request.connection, request.id, request.method,
                   e.what() + rolledBack(), diagnostic);
    } catch (const json::type_error& e) {
      // A parameter of the wrong TYPE used to come back as nlohmann's own
      // words — "[json.exception.type_error.302] type must be string, but is
      // boolean" — which name neither the method, nor the parameter, nor
      // what would have been accepted. The refusal convention ("name what IS
      // accepted") was honoured for enums and skipped for types. Say the
      // same thing a caller needs: which call, what it was handed, and where
      // the vocabulary is.
      RespondError(request.connection, request.id, request.method,
                   TypeErrorMessage(request.method, request.params,
                                    params.SeenKeys(), e.what()) +
                       rolledBack());
    } catch (...) {
      // Everything else. A deliberate refusal (std::runtime_error) is sent
      // as it was said. A handler that fell over -- std::logic_error and
      // its out_of_range, nlohmann's out_of_range (an `at` on a key nobody
      // checked), bad_optional_access, bad_alloc -- is labelled `internal`
      // in its diagnostic, so a caller can tell a handler that checked its
      // input from one that did not (remote/RpcErrors.h). So is the last
      // line of defence: OCC reports failure by throwing Standard_Failure,
      // which does NOT derive from std::exception, so a kernel throw from
      // any handler that forgot its own guard would escape every catch and
      // terminate the process. The call is rolled back either way.
      const remote::CaughtError caught =
          remote::DescribeCurrentException(request.method);
      const std::string message = caught.message + rolledBack();
      if (caught.diagnostic.is_null())
        RespondError(request.connection, request.id, request.method, message);
      else
        RespondError(request.connection, request.id, request.method, message,
                     caught.diagnostic);
    }
  }
}

namespace remote {
bool DeferDigest(const Document& doc, const nlohmann::json& before) {
  DigestDeferral& d = g_digestDeferral;
  if (!d.allowed)
    return false;
  if (d.deferred)
    return d.doc == &doc; // the same part asked twice: one wait answers both
  if (doc.GetBodies().size() < ui::kBodyMeasuresMinBodies ||
      ui::BodiesMissingMeasures(doc, ui::kMeasureTightBox | ui::kMeasureVolume)
              .size() < ui::kBodyMeasuresMinBodies)
    return false;
  d.deferred = true;
  d.doc = &doc;
  d.before = before;
  return true;
}
} // namespace remote
