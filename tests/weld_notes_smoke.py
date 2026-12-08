#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Integration test: weld notes on a drawing, over JSON-RPC, headless
(docs/drawings/README.md#weld-notes).

Two uprights welded to a base plate, each by a weld joint mate that says
its weld (`add_mate {joint: {kind: weld, weld}}`,
docs/assemblies/README.md#a-welds-size), drawn from the front. Checks,
through the real RPCs: `layout_weld_notes` places one note per joint, each
leader resolved on the welded edge and its text the joint's, the joint named
by its path; `set_mate {joint}` changes what a note says with no new
layout;
`set_weld_note shown: false` removes one and a second layout leaves it off,
`shown: true` brings it back; a view that cannot see a weld's toe (from
the top, where the uprights hide it) places nothing and says why; a weld
note is refused by add_drawing_note; the SVG carries the numbers; the
frame placed in a machine is noted by the path through its placement.

Usage: weld_notes_smoke.py <path-to-designer-binary>
"""
import os
import sys
import tempfile

from lobole.client import Client  # noqa: E402
from lobole.errors import Refused  # noqa: E402
from smoke_app import launch_app  # noqa: E402
from smoke_shapes import box  # noqa: E402


def expect(condition, message):
    if not condition:
        raise AssertionError(message)


def refused(d, method, needle, **params):
    try:
        d.call(method, **params)
    except Refused as e:
        expect(needle in str(e), f"{method} refused, naming {needle}: {e}")
        return
    raise AssertionError(f"{method} accepted {params}")


def welds(d):
    return [n for n in d.call("list_drawing_notes")["notes"]
            if n["style"] == "weld"]


def main():
    binary = sys.argv[1]
    env = dict(os.environ)
    env.pop("DISPLAY", None)
    env.pop("WAYLAND_DISPLAY", None)
    tmp = tempfile.mkdtemp(prefix="lobole_weld_")
    env["XDG_STATE_HOME"] = tmp
    env["XDG_CONFIG_HOME"] = os.path.join(tmp, "config")
    app = launch_app(binary, env=env)
    try:
        d = Client.wait_for(app.port)
        d.call("new_project")
        d.call("add_part", name="base")
        box(d, (0, 0, 0), (120, 60, 10), "Plate")
        d.call("add_part", name="upright")
        box(d, (0, 0, 0), (10, 40, 50), "Upright")
        d.call("add_assembly", name="frame")
        base = d.call("add_occurrence", part="base", fixed=True)["id"]
        ups = [d.call("add_occurrence", part="upright", fixed=True,
                      transform={"position": [x, 10, 10],
                                 "orientation": [0, 0, 0, 1]})["id"]
               for x in (20, 90)]
        j1 = d.call("add_mate", name="left",
                    a={"occurrence": ups[0]}, b={"occurrence": base},
                    joint={"kind": "weld",
                           "weld": {"form": "fillet", "a_mm": 4,
                                    "both_sides": True}})
        j2 = d.call("add_mate", name="right",
                    a={"occurrence": ups[1]}, b={"occurrence": base},
                    joint={"kind": "weld",
                           "weld": {"form": "fillet", "a_mm": 3,
                                    "length_mm": 40}})
        rows = {m["id"]: m for m in d.call("list_mates")["mates"]}
        expect(rows[j1["id"]]["joint"]["weld"] ==
               {"form": "fillet", "a_mm": 4.0, "both_sides": True},
               f"list_mates reports the weld: {rows}")
        expect(rows[j1["id"]]["status"] == "holding", rows)
        refused(d, "add_mate", "only a weld carries", name="glued",
                a={"occurrence": ups[0]}, b={"occurrence": base},
                joint={"kind": "bond", "weld": {"a_mm": 2}})

        d.call("create_drawing", name="dwg",
               sheet={"size": "a3", "landscape": True})
        front = d.call("add_drawing_view", source="frame",
                       orientation="front", position=[200, 150])["id"]
        top = d.call("add_drawing_view", source="frame", orientation="top",
                     position=[200, 60], scale=0.5)["id"]
        refused(d, "add_drawing_note", "layout_weld_notes", text="",
                style="weld", position=[10, 10])

        # --- the layout: one note per weld, on its toe -------------------------
        out = d.call("layout_weld_notes", views=[front])
        expect(len(out["placed"]) == 2 and not out["unplaced"],
               f"both welds placed: {out}")
        notes = welds(d)
        expect(len(notes) == 2, f"two weld notes: {notes}")
        for n in notes:
            expect(n["resolved"] and n["leader_resolved"],
                   f"the note and its leader resolve: {n}")
        by_joint = {tuple(n["joint"]): n for n in notes}
        j1p, j2p = (j1["id"],), (j2["id"],)
        expect(by_joint[j1p]["resolved_text"] ==
               "a4 fillet, both sides", f"its text: {by_joint}")
        expect(by_joint[j2p]["resolved_text"] ==
               "a3 fillet, 40 long", f"its text: {by_joint}")

        # --- it follows the joint ----------------------------------------------
        d.call("set_active_part", part="frame")
        d.call("set_mate", id=j1["id"],
               joint={"kind": "weld", "weld": {"form": "fillet", "a_mm": 5}})
        d.call("set_active_part", part="dwg")
        by_joint = {tuple(n["joint"]): n for n in welds(d)}
        expect(by_joint[j1p]["resolved_text"] == "a5 fillet",
               f"the note reads the joint now: {by_joint}")

        # --- hide one, show it again -------------------------------------------
        hid = d.call("set_weld_note", view=front, joint=j2["id"], shown=False)
        expect(hid["hidden_welds"] == [[j2["id"]]], f"hidden: {hid}")
        expect([n["joint"] for n in welds(d)] == [[j1["id"]]],
               f"its note is gone: {welds(d)}")
        again = d.call("layout_weld_notes", views=[front])
        expect(len(again["placed"]) == 1 and len(welds(d)) == 1,
               f"a layout leaves the hidden one off: {again}")
        shown = d.call("set_weld_note", view=front, joint=j2["id"],
                       shown=True)
        expect(len(shown["placed"]) == 1 and shown["hidden_welds"] == [],
               f"shown again: {shown}")
        expect(len(welds(d)) == 2, f"both back: {welds(d)}")

        # --- a view that cannot see the toe ------------------------------------
        seen = d.call("layout_weld_notes", views=[top])
        expect(not seen["placed"] and len(seen["unplaced"]) == 2 and
               all("toe" in u for u in seen["unplaced"]),
               f"from the top the uprights hide the welds: {seen}")
        refused(d, "set_weld_note", "toe", view=top, joint=j1["id"],
                shown=True)

        # --- an exploded view: the toe where each part stands ----------------
        # The uprights lifted 80 mm off the plate: the note's arrow lands on
        # an upright's foot where it stands, or on the plate's top where the
        # foot was (docs/drawings/README.md#weld-notes).
        d.call("set_active_part", part="frame")
        ev = d.call("add_exploded_view", name="lifted")["id"]
        for u in ups:
            d.call("set_explode_step", view=ev, occurrence=u,
                   offset=[0, 0, 80])
        d.call("set_explode", view=0)
        d.call("set_active_part", part="dwg")
        apart = d.call("add_drawing_view", source="frame",
                       orientation="front", position=[200, 250], scale=0.5,
                       exploded_view="lifted")["id"]
        out = d.call("layout_weld_notes", views=[apart])
        expect(len(out["placed"]) == 2 and not out["unplaced"],
               f"both welds placed on the exploded view: {out}")
        on_apart = [n for n in welds(d) if n["view"] == apart]
        expect(len(on_apart) == 2 and
               all(n["resolved"] and n["leader_resolved"] for n in on_apart),
               f"its notes resolve: {on_apart}")

        # --- ISO 2553's other elementary welds ---------------------------------
        d.call("set_active_part", part="frame")
        refused(d, "set_mate", "fillet", id=j2["id"],
                joint={"kind": "weld", "weld": {"form": "v", "a_mm": 3}})
        refused(d, "set_mate", "spot", id=j2["id"],
                joint={"kind": "weld", "weld": {"form": "u"}})
        d.call("set_mate", id=j2["id"],
               joint={"kind": "weld", "weld": {"form": "v", "length_mm": 40}})
        d.call("set_active_part", part="dwg")
        texts = {n["resolved_text"] for n in welds(d)
                 if n["joint"] == [j2["id"]]}
        expect(texts == {"single-V butt, 40 long"}, f"a V's note: {texts}")

        # --- the sheet carries it ----------------------------------------------
        svg = os.path.join(tmp, "frame.svg")
        d.call("export_drawing", path=svg)
        text = open(svg).read()
        expect(">a5<" in text and ">40<" in text,
               "the SVG writes the weld's size and length")

        # --- the frame placed in a machine: its welds by path ----------------
        # A joint lives in the document that holds both its parts, and is
        # noted through every placement of it.
        d.call("add_assembly", name="machine")
        placed = d.call("add_occurrence", part="frame", fixed=True)["id"]
        d.call("create_drawing", name="machine dwg",
               sheet={"size": "a3", "landscape": True})
        mfront = d.call("add_drawing_view", source="machine",
                        orientation="front", position=[200, 150])["id"]
        out = d.call("layout_weld_notes", views=[mfront])
        # Each weld is accounted for by its path: placed, or unplaced
        # naming it (a leader on a leaf inside a placed sub-assembly is
        # read through the placement's own lines).
        paths = [[placed, j1["id"]], [placed, j2["id"]]]
        for path in paths:
            text = "/".join(str(i) for i in path)
            expect(path in [p["joint"] for p in out["placed"]] or
                   any(f"joint {text} " in u for u in out["unplaced"]),
                   f"weld {text} accounted for: {out}")
        hid = d.call("set_weld_note", view=mfront,
                     joint=[placed, j2["id"]], shown=False)
        expect(hid["hidden_welds"] == [[placed, j2["id"]]], hid)
        refused(d, "set_weld_note", "not a weld", view=mfront,
                joint=[placed, 9999], shown=True)
        print("weld_notes_smoke: OK")
    finally:
        app.terminate()


if __name__ == "__main__":
    main()
