// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// Whose the keyboard is after a ui_action left a text field focused
// (docs/ui/README.md#typing-from-a-script), against a real ImGui context and
// the events a backend would queue. The RPC side is tests/ui_typing_smoke.py.

#include "remote/ScriptedFocus.h"

#include <catch2/catch_test_macros.hpp>

#include <cstring>
#include <string>

namespace {

// A window with two text fields, a frame at a time.
struct Ui {
  ImGuiContext* ctx = ImGui::CreateContext();
  remote::ScriptedFocus focus;
  char a[32] = "30";
  char b[32] = "x";
  ImVec2 aPos, bPos;
  ImVec2 pointer{390.0f, 290.0f};
  bool zSeen = false;     // Z pressed with no text field taking the keys
  bool wantsText = false; // io.WantTextInput of the last frame

  Ui() {
    ImGuiIO& io = ImGui::GetIO();
    io.IniFilename = nullptr;
    io.DisplaySize = ImVec2(400.0f, 300.0f);
    unsigned char* pixels = nullptr; // NewFrame wants a built font atlas
    int w = 0, h = 0;
    io.Fonts->GetTexDataAsAlpha8(&pixels, &w, &h);
    Frame();
    Frame();
  }
  ~Ui() { ImGui::DestroyContext(ctx); }
  Ui(const Ui&) = delete;
  Ui& operator=(const Ui&) = delete;

  void Frame(bool action = false) {
    ImGuiIO& io = ImGui::GetIO();
    io.DeltaTime = 1.0f / 60.0f;
    focus.BeforeNewFrame(action, pointer);
    ImGui::NewFrame();
    wantsText = io.WantTextInput;
    if (!io.WantTextInput && ImGui::IsKeyPressed(ImGuiKey_Z))
      zSeen = true;
    ImGui::SetNextWindowPos(ImVec2(0.0f, 0.0f));
    ImGui::SetNextWindowSize(ImVec2(300.0f, 200.0f));
    ImGui::Begin("w");
    ImGui::InputText("a", a, sizeof a);
    aPos = Centre();
    ImGui::InputText("b", b, sizeof b);
    bPos = Centre();
    ImGui::End();
    ImGui::Render();
  }
  static ImVec2 Centre() {
    const ImVec2 lo = ImGui::GetItemRectMin(), hi = ImGui::GetItemRectMax();
    return {(lo.x + hi.x) * 0.5f, (lo.y + hi.y) * 0.5f};
  }
  // A script's action, as the test engine makes one: the events are marked,
  // and the frames are run while an action is in flight.
  void Script(void (*events)(ImGuiIO&, ImVec2), ImVec2 at = {}) {
    ImVector<ImGuiInputEvent>& queue = ctx->InputEventsQueue;
    const int before = queue.Size;
    events(ImGui::GetIO(), at);
    for (int i = before; i < queue.Size; i++)
      queue[i].AddedByTestEngine = true;
    for (int i = 0; i < 4; i++)
      Frame(true);
  }
  void ScriptClick(ImVec2 at) {
    Script(
        [](ImGuiIO& io, ImVec2 p) {
          io.AddMousePosEvent(p.x, p.y);
          io.AddMouseButtonEvent(0, true);
          io.AddMouseButtonEvent(0, false);
        },
        at);
  }
  void ScriptType() {
    Script([](ImGuiIO& io, ImVec2) { io.AddInputCharactersUTF8("77"); });
  }
  void Frames(int n) {
    for (int i = 0; i < n; i++)
      Frame();
  }
  // The person's, unmarked, as GLFW queues them.
  void Click() {
    ImGui::GetIO().AddMouseButtonEvent(0, true);
    ImGui::GetIO().AddMouseButtonEvent(0, false);
    Frames(4);
  }
  void CtrlZ() {
    ImGuiIO& io = ImGui::GetIO();
    io.AddKeyEvent(ImGuiMod_Ctrl, true);
    io.AddKeyEvent(ImGuiKey_Z, true);
    Frames(4);
    io.AddKeyEvent(ImGuiKey_Z, false);
    io.AddKeyEvent(ImGuiMod_Ctrl, false);
    Frames(2);
  }
  bool Focused() const { return remote::FocusedTextField() != nullptr; }
};

} // namespace

TEST_CASE("A script's text field keeps the focus between its calls",
          "[scripted_focus]") {
  Ui ui;
  ui.ScriptClick(ui.aPos);
  ui.Frames(30);
  CHECK(ui.Focused());
  CHECK(ui.focus.Holds());
  ui.ScriptType();
  ui.Frames(30);
  CHECK(ui.focus.Holds());
  CHECK(std::string(ui.a).find("77") != std::string::npos);
}

TEST_CASE("A person's key ends a script's edit and does what it always did",
          "[scripted_focus]") {
  Ui ui;
  ui.ScriptClick(ui.aPos);
  ui.ScriptType();
  ui.Frames(2);
  ui.CtrlZ();
  CHECK(ui.zSeen); // the shortcut, not the field's own undo
  CHECK_FALSE(ui.Focused());
  CHECK_FALSE(ui.focus.Holds());
  CHECK(std::string(ui.a) == "30"); // reverted: nobody had committed it
  CHECK_FALSE(ImGui::IsKeyDown(ImGuiKey_Escape));
}

TEST_CASE("A person's Escape reverts a script's edit once",
          "[scripted_focus]") {
  Ui ui;
  ui.ScriptClick(ui.aPos);
  ui.ScriptType();
  ImGui::GetIO().AddKeyEvent(ImGuiKey_Escape, true);
  ui.Frame();
  ImGui::GetIO().AddKeyEvent(ImGuiKey_Escape, false);
  ui.Frames(3);
  CHECK_FALSE(ui.Focused());
  CHECK(std::string(ui.a) == "30");
}

TEST_CASE("A person's own field is never taken from them", "[scripted_focus]") {
  Ui ui;
  SECTION("with a script looking at the window meanwhile") {
    ImGui::GetIO().AddMousePosEvent(ui.aPos.x, ui.aPos.y);
    ui.pointer = ui.aPos;
    ui.Click();
    REQUIRE(ui.Focused());
    for (int i = 0; i < 4; i++)
      ui.Frame(true); // an action that clicks nothing (ui_items)
  }
  SECTION("nor one they clicked after the script did") {
    ui.ScriptClick(ui.aPos);
    ImGui::GetIO().AddMousePosEvent(ui.bPos.x, ui.bPos.y);
    ui.pointer = ui.bPos;
    ui.Click();
    REQUIRE(ui.Focused());
  }
  CHECK_FALSE(ui.focus.Holds());
  ui.CtrlZ();
  CHECK(ui.Focused());
  CHECK_FALSE(ui.zSeen);
}

TEST_CASE("A click after a script's lands where the pointer is",
          "[scripted_focus]") {
  Ui ui;
  ui.pointer = ui.bPos; // where it has been all along, so no move is reported
  ui.ScriptClick(ui.aPos);
  const ImGuiID scripts = ImGui::GetActiveID();
  ui.Click();
  REQUIRE(ui.Focused());
  CHECK(ImGui::GetActiveID() != scripts);
  CHECK_FALSE(ui.focus.Holds());
}
