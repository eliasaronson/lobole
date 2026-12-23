#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Typing into a text field over RPC, a call at a time
(docs/ui/README.md#typing-from-a-script).

item_click leaves a text field focused, key_chars types into it, what exists
only while it is focused (the expression completion) is there for the next
call to list and to screenshot, and key_press or a click takes it. In a
--hidden window and in a visible one, both on the display
tools/xvfb-exec.sh gives; a --headless instance refuses.

The person's side of a focus a script left behind -- their keys and their
click -- is tests/test_scripted_focus.cpp: the RPC can only make a script's
events.

Usage: ui_typing_smoke.py <path-to-designer-binary>
"""
import os
import sys
import tempfile
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from smoke_app import launch  # noqa: E402

WIDTH = "//###Variables/**/###var_expr_project_width"
HEIGHT = "//###Variables/**/###var_expr_project_height"
POPUP = "//##expr_complete"


def expect(condition, message):
    if not condition:
        raise AssertionError(message)
    print(f"  ok: {message}", flush=True)


def refused(d, method, fragment, **params):
    try:
        d.call(method, **params)
    except RuntimeError as e:
        expect(fragment in str(e),
               f"{method} {str(params)[:60]} is refused: {e}")
        return
    raise AssertionError(f"{method} {params} must be refused")


def variables(d):
    return {v["name"]: v for v in d.call("list_variables")["variables"]}


def completions(d):
    """The rows of the completion popup; none when it is not up."""
    try:
        items = d.call("ui_items", ref=POPUP)["items"]
    except RuntimeError:
        return []
    return [i["label"].split("##")[0] for i in items if "##" in i["label"]]


def idles(d):
    """Whether the frame loop is in its idle throttle, asked once its 1 s
    cooldown after the last call is over."""
    def count():
        return d.call("frame_stats")["idle_frames"]
    before = count()
    deadline = time.monotonic() + 20.0
    while time.monotonic() < deadline:
        time.sleep(2.0)
        # Only a frame nothing woke counts: asking does not add to it.
        if count() > before + 2:
            return True
    return False


def drive(app, where):
    d = app.client
    print(f"{where}:", flush=True)
    d.call("new_project")
    d.call("set_variable", name="width", expression="30")
    d.call("set_variable", name="height", expression="5")
    d.call("focus_panel", name="Variables")

    # Nothing focused, nothing typed.
    refused(d, "key_chars", "no text field has the focus", text="1")

    # Click, type part of an expression, look, accept, commit: five calls.
    d.call("item_click", ref=HEIGHT)
    d.call("key_press", chord="Ctrl+A")
    typed = d.call("key_chars", text="2 * wid")
    expect(typed == {"text": "2 * wid"}, f"the field holds {typed}")
    expect(completions(d) == ["width"], "the completion popup is open")
    shot = os.path.join(app.tmp, "popup.png")
    d.call("screenshot", path=shot)
    expect(os.path.getsize(shot) > 0, "and is there for a screenshot")
    if os.environ.get("UI_TYPING_SHOT"):  # to look at it
        os.replace(shot, f"{os.environ['UI_TYPING_SHOT']}-{where}.png")
    expect(completions(d) == ["width"], "which leaves it open")
    d.call("key_press", chord="Tab")
    expect(completions(d) == [], "Tab takes the completion")
    typed = d.call("key_chars", text=" + 1")
    expect(typed["text"] == "2 * width + 1",
           f"and typing goes on after it: {typed}")
    expect(variables(d)["height"]["value"] == 5, "nothing is committed yet")
    d.call("key_press", chord="Enter")
    expect(variables(d)["height"]["value"] == 61, "Enter commits it")
    refused(d, "key_chars", "no text field has the focus", text="1")

    # The mouse takes a completion too.
    d.call("item_click", ref=HEIGHT)
    d.call("key_press", chord="Ctrl+A")
    d.call("key_chars", text="wid")
    d.call("item_click", ref=POPUP + "/width##0")
    d.call("key_press", chord="Enter")
    expect(variables(d)["height"]["expression"] == "width",
           "a click on a completion takes it")

    # Escape reverts, and a shortcut afterwards is the application's.
    d.call("item_click", ref=HEIGHT)
    d.call("key_chars", text="99")
    d.call("key_press", chord="Escape")
    expect(variables(d)["height"]["expression"] == "width", "Escape reverts")
    d.call("key_press", chord="Ctrl+Z")
    expect(variables(d)["height"]["value"] == 61,
           "Ctrl+Z after it undoes in the document")

    # A field left focused: the loop still idles, and the next click lands.
    d.call("item_click", ref=HEIGHT)
    expect(idles(d), "a field left focused does not keep the app awake")
    expect(d.call("key_chars", text=" ")["text"].strip() != "",
           "and is still focused after that")
    d.call("item_click", ref=WIDTH)
    d.call("key_press", chord="Ctrl+A")
    d.call("key_chars", text="40")
    d.call("focus_panel", name="Model")
    d.call("item_click", ref="//##DockHost/**/###tb_box")
    d.call("item_click", ref="//##DockHost/**/Top Plane")
    expect(d.call("get_state")["pending_feature_id"] != 0,
           "a click on a tool does what it says")

    # A number field: a double click opens it as text.
    items = d.call("ui_items", ref="//###ToolWindow")["items"]
    field = next(i["id"] for i in items if i["label"] == "##Width")
    d.call("item_double_click", id=field)
    d.call("key_chars", text="wid")
    expect("width" in completions(d), "a number field completes as well")
    d.call("key_press", chord="Tab")
    d.call("key_press", chord="Enter")
    d.call("accept_pending")
    body = d.call("get_state")["bodies"][0]
    width = variables(d)["width"]["value"]
    size = [round(hi - lo, 6) for lo, hi in zip(body["bbox_min"],
                                                body["bbox_max"])]
    expect(width in size, f"the box is width = {width} wide: {size}")

    # What a field does not take is refused whole, naming why.
    d.call("focus_panel", name="Variables")
    d.call("item_click", ref=HEIGHT)
    held = d.call("key_chars", text="1")["text"]
    refused(d, "key_chars", "control character U+000A", text="a\nb")
    refused(d, "key_chars", "up to U+FFFF", text="a\U0001F600")
    refused(d, "key_chars", "non-empty", text="")
    refused(d, "key_chars", "holds at most", text="9" * 5000)
    expect(len(d.call("key_chars", text="2")["text"]) == len(held) + 1,
           "a refusal typed nothing and left the field focused")
    d.call("key_press", chord="Escape")


def terminal_is_out_of_reach(d):
    """A shell reads the keyboard while the pointer is over it, whatever has
    the focus (docs/ui/terminal.md#security)."""
    d.call("set_settings", terminal_panel=True)
    grid = None
    deadline = time.monotonic() + 20.0
    while grid is None and time.monotonic() < deadline:
        time.sleep(0.2)
        try:
            items = d.call("ui_items", ref="//###TerminalPanel")["items"]
        except RuntimeError:
            continue  # the panel is docked over a few frames
        if any("###term_stop" in i["label"] for i in items):  # it runs
            grid = next((i["id"] for i in items
                         if i["label"] == "###term_grid"), None)
    expect(grid is not None, "a shell runs in the terminal panel")
    d.call("focus_panel", name="Variables")
    d.call("item_click", ref=HEIGHT)
    d.call("item_hover", id=grid)
    refused(d, "key_chars", "over the terminal", text="1")
    refused(d, "key_press", "over the terminal", chord="Enter")
    d.call("item_click", ref=HEIGHT)
    d.call("key_chars", text="1")
    d.call("key_press", chord="Escape")
    ask_is_out_of_reach(d, grid)


ASK = "//$FOCUSED/###ask_about"


def ask_is_out_of_reach(d, grid):
    """Ask about this types what was clicked into the terminal: for a person,
    never for a script (docs/ui/terminal.md#security). Every way a script has
    to a menu entry or to the panel's own buttons is tried and refused."""
    why = "no RPC types into it"
    # From above, on the middle of the box: its top, clear of every edge.
    box = d.call("get_state")["bodies"][0]
    mid = [(lo + hi) / 2 for lo, hi in zip(box["bbox_min"], box["bbox_max"])]
    d.call("set_camera", target=mid, up=[0, 1, 0],
           eye=[mid[0], mid[1], mid[2] + 20])

    def menu():
        d.call("viewport_click", x=0.5, y=0.5, button=1)
        items = d.call("ui_items", ref="//$FOCUSED")["items"]
        entry = next((i for i in items if "###ask_about" in i["label"]), None)
        expect(entry is not None, f"the menu offers it: {items}")
        expect(not entry["disabled"], f"and it is not greyed: {entry}")
        return entry

    # The click itself is reported: that much is a script's to read.
    entry = menu()
    clicked = d.call("get_state")["selection_items"][0]["clicked"]
    expect(len(clicked["at_mm"]) == 3 and clicked["normal"] == [0, 0, 1],
           f"where it was clicked: {clicked}")
    refused(d, "item_click", why, ref=ASK)
    menu()
    refused(d, "item_click", why, id=entry["id"])
    menu()
    refused(d, "item_double_click", why, ref=ASK)
    # By keyboard: a scripted Enter does not choose an entry of this menu, so
    # the menu it would have closed is still up. Were it to choose one, the
    # write would refuse it as it does the clicks above.
    menu()
    for chord in ("Down", "Enter", "Space"):
        d.call("key_press", chord=chord)
    items = d.call("ui_items", ref="//$FOCUSED")["items"]
    expect(any("###ask_about" in i["label"] for i in items),
           "Enter and Space chose nothing: the menu is still up")
    # As one transaction.
    menu()
    refused(d, "batch", "item_click",
            calls=[{"method": "item_click", "params": {"ref": ASK}}])
    d.call("key_press", chord="Escape")
    # The panel's own ways to write to a session or start one.
    refused(d, "item_click", why, ref="//###TerminalPanel/###term_claude")
    refused(d, "item_click", why, ref="//###TerminalPanel/###term_newtab")
    refused(d, "item_click", why, id=grid, button=2)  # middle-click pastes
    # item_input moves the pointer there itself, types and presses Enter.
    with tempfile.TemporaryDirectory() as tmp:
        made = os.path.join(tmp, "made")
        refused(d, "item_input", why, id=grid, value=f"touch '{made}'")
        refused(d, "item_input", why, id=grid, value=7)
        time.sleep(1.0)  # a shell that had been given it would have run it
        expect(not os.path.exists(made), "and no shell ran what it said")


def main():
    binary = sys.argv[1]
    if not os.environ.get("DISPLAY"):
        print("ui_typing_smoke: no display (run it under "
              "tools/xvfb-exec.sh); skipped")
        sys.exit(77)
    env = dict(os.environ)
    env.pop("WAYLAND_DISPLAY", None)
    for where, args in (("hidden", ["--hidden"]), ("visible", [])):
        with launch(binary, extra_args=args, env=env, headless=False) as app:
            drive(app, where)
            if where == "hidden" and not sys.platform.startswith("win"):
                terminal_is_out_of_reach(app.client)
    with launch(binary) as app:
        for method, params in (("item_click", {"ref": WIDTH}),
                               ("key_chars", {"text": "1"})):
            refused(app.client, method, "unavailable in --headless", **params)
    print("ui_typing_smoke: OK")


if __name__ == "__main__":
    main()
