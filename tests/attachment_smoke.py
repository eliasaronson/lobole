#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Joints and the attachment check over the wire
(docs/assemblies/README.md#joints-and-attachment).

A tab on a tube, placed where it belongs and held by nothing:

- check_attachment lists it floating, touching the tube, and the `attached`
  requirement fails naming it;
- add_joint refuses an unknown kind (naming the six), a side that names no
  face, and two faces a millimetre apart (naming the gap);
- a weld whose faces touch holds it: the check passes, the requirement
  passes, list_joints reads the gap, `bom` lists the weldment;
- remove_joint, and it floats again; a second fixed part held by nothing
  makes the default ground refuse, and `ground` names it.

Usage: attachment_smoke.py <path-to-designer-binary>
"""
import os
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from lobole.sdk import connect  # noqa: E402
from smoke_app import launch_app  # noqa: E402


def expect(condition, message):
    if not condition:
        raise AssertionError(message)


def refused(app_, method, needle, **params):
    try:
        app_.call(method, **params)
    except Exception as e:  # noqa: BLE001 -- any refusal, read for its words
        expect(needle in str(e), f"{method}: refused, but {e}")
        return str(e)
    raise AssertionError(f"{method} {params} was accepted")


def requirement_state(a, name):
    a.call("check_requirements")
    rows = {r["name"]: r for r in a.call("list_requirements")["requirements"]}
    return rows[name]


def main():
    binary = sys.argv[1]
    env = dict(os.environ)
    env.pop("DISPLAY", None)
    env.pop("WAYLAND_DISPLAY", None)
    tmp = tempfile.mkdtemp(prefix="lobole_attachment_")
    env["XDG_STATE_HOME"] = tmp
    env["XDG_CONFIG_HOME"] = os.path.join(tmp, "config")
    app = launch_app(binary, env=env)
    try:
        a = connect(app.port)
        a.new()
        tube = a.part("Tube")
        tube.box("Top", width=100, depth=20, height=20, at=(0, 0),
                 centered=False, name="Tube")
        top = tube.body().face(normal=(0, 0, 1)).ref
        tab = a.part("Tab")
        tab.box("Top", width=20, depth=20, height=5, at=(0, 0),
                centered=False, name="Tab")
        under = tab.body().face(normal=(0, 0, -1)).ref
        rig = a.assembly("Frame")
        t = rig.place(tube, fixed=True)
        b = rig.place(tab, at=(40, 0, 20))
        doc = next(p["id"] for p in a.call("list_parts")["parts"]
                   if p["name"] == "Frame")
        a.call("add_requirement", name="held",
               measure={"kind": "attached", "document": doc},
               bound={"kind": "pass"})

        # ---- Placed, touching, held by nothing ---------------------------
        r = a.call("check_attachment")
        expect(not r["ok"], f"the tab floats: {r}")
        part = r["floating"][0]["parts"][0]
        expect(part["path"] == "Tab", part)
        expect(part["touching"] == ["Tube"], part)
        expect("no joint, fastener or seat holds it" in part["line"], part)
        expect(r["ground"] == ["Tube"], r)
        row = requirement_state(a, "held")
        expect(row["state"] == "fail", row)
        expect(any("'Tab'" in f for f in row.get("findings", [])) or
               "'Tab'" in str(row), row)

        # ---- add_joint's refusals ----------------------------------------
        side_a = {"occurrence": t.id, "face": top}
        side_b = {"occurrence": b.id, "face": under}
        refused(a, "add_joint", "weld, braze, bond, press, clamp, clip",
                kind="glue", a=side_a, b=side_b)
        refused(a, "add_joint", "needs `face`", kind="weld", a=side_a,
                b={"occurrence": b.id})
        refused(a, "add_joint", "names nothing", kind="weld", a=side_a,
                b={"occurrence": 999, "face": under})
        a.call("set_occurrence_transform", id=b.id,
               transform={"position": [40, 0, 21]})
        why = refused(a, "add_joint", "1.000 mm apart", kind="weld",
                      a=side_a, b=side_b)
        expect("touch" in why, why)
        a.call("set_occurrence_transform", id=b.id,
               transform={"position": [40, 0, 20]})

        # ---- The weld holds it -------------------------------------------
        j = a.call("add_joint", kind="weld", a=side_a, b=side_b,
                   name="Tab weld")
        expect(j["gap_mm"] < 1e-6 and j["kind"] == "weld", j)
        r = a.call("check_attachment")
        expect(r["ok"] and r["credited"] == {"weld": 1}, r)
        row = requirement_state(a, "held")
        expect(row["state"] == "pass", f"now held: {row}")
        joints = a.call("list_joints")["joints"]
        expect(len(joints) == 1 and joints[0]["name"] == "Tab weld", joints)
        bom = a.call("bom")
        expect(bom.get("weldments") == [{"parts": ["Tube", "Tab"]}], bom)

        # A millimetre off the tube, the weld is refused with its gap.
        a.call("set_occurrence_transform", id=b.id,
               transform={"position": [40, 0, 21]})
        r = a.call("check_attachment")
        expect(not r["ok"], r)
        expect(r["refused"][0]["kind"] == "weld" and
               abs(r["refused"][0]["gap_mm"] - 1.0) < 1e-6, r["refused"])
        a.call("set_occurrence_transform", id=b.id,
               transform={"position": [40, 0, 20]})

        # ---- Removed, it floats again; two fixed pieces need a ground ------
        a.call("remove_joint", id=j["id"])
        refused(a, "remove_joint", "no joint", id=j["id"])
        expect(not a.call("check_attachment")["ok"], "floats again")
        a.call("set_occurrence_fixed", id=b.id, fixed=True)
        refused(a, "check_attachment", "Name the ground")
        r = a.call("check_attachment", ground=["Tube"])
        expect([p["path"] for p in r["floating"][0]["parts"]] == ["Tab"], r)
        r = a.call("check_attachment", ground=[t.id], occurrences=["Tube"])
        expect(r["ok"] and r["checked"] == 1, r)
        refused(a, "check_attachment", "names no part", ground=["Tub"])
    finally:
        app.terminate()
        app.wait(timeout=30)
    print("attachment_smoke: ok")
    return 0


if __name__ == "__main__":
    sys.exit(main())
