#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""A contact per body (docs/inspect/README.md#one-body-of-a-part).

A two-body part, Housing: its body Seat sits face to face under a Frame
while its body Lug, 2 mm taller, sinks into the Frame. Asked whole, the
pair is a clash of the Lug's 200 mm3, as it always was; asked body by body
(`a_body`), the Seat is touching and the Lug the clash, each answer naming
its body. A `contact` requirement on each body says the same, and every
misuse is refused with nothing measured.

Usage: contact_body_smoke.py <path-to-designer-binary>
"""
import os
import sys
import tempfile

from lobole.client import Client  # noqa: E402
from smoke_app import launch_app  # noqa: E402
from smoke_shapes import box  # noqa: E402


def expect(condition, message):
    if not condition:
        raise AssertionError(message)


def refused(d, method, needle, **kw):
    try:
        d.call(method, **kw)
    except RuntimeError as e:
        expect(needle in str(e),
               f"{method} refused, but not naming '{needle}': {e}")
        return
    raise AssertionError(f"{method} was accepted: {kw}")


def main():
    binary = sys.argv[1]
    env = dict(os.environ)
    env.pop("DISPLAY", None)
    env.pop("WAYLAND_DISPLAY", None)
    tmp = tempfile.mkdtemp(prefix="lobole_contact_body_")
    env["XDG_STATE_HOME"] = tmp
    env["XDG_CONFIG_HOME"] = os.path.join(tmp, "config")
    app = launch_app(binary, env=env)
    try:
        d = Client.wait_for(app.port)
        d.call("new_project")

        # Frame: a bar over z 10..15. Housing: Seat (top at z 10, seated
        # under the bar) and Lug (top at z 12, 2 mm into it).
        first = d.call("list_parts")["parts"][0]
        frame, frame_id = first["name"], first["id"]
        box(d, (0, 0, 10), (40, 10, 5), "Bar")
        d.call("add_part", name="Housing")
        d.call("set_active_part", name="Housing")
        seat = box(d, (0, 0, 0), (10, 10, 10), "Seat")["id"]
        lug = box(d, (25, 0, 0), (10, 10, 12), "Lug")["id"]
        # A ghost of the Frame drawn on: a reference body, not matter.
        d.call("add_feature", feature={
            "type": "Derived", "name": "Ghost", "source_part": frame_id,
            "reference": True})
        bodies = d.call("get_state")["bodies"]
        names = [b["name"] for b in bodies]
        expect("Seat" in names and "Lug" in names, f"bodies: {names}")
        ghost = [b["name"] for b in bodies
                 if b["name"] not in ("Seat", "Lug")]
        expect(len(ghost) == 1, f"one reference body: {names}")

        d.call("add_assembly", name="Rig")
        d.call("set_active_part", name="Rig")
        place = {"position": [0, 0, 0], "orientation": [0, 0, 0, 1]}
        housing = d.call("add_occurrence", part="Housing", name="Housing",
                         fixed=True, transform=place)["id"]
        bar = d.call("add_occurrence", part=frame, name="Frame", fixed=True,
                     transform=place)["id"]

        # Whole, the pair answers as it always has: the Lug's clash, and no
        # body named.
        whole = d.call("interference", a="Housing", b="Frame")
        expect(whole["state"] == "clash" and whole["clash"], f"whole: {whole}")
        expect(abs(whole["volume_mm3"] - 200.0) < 1e-3, f"whole: {whole}")
        expect("a_body" not in whole and "b_body" not in whole,
               f"a whole pair names no body: {whole}")

        # The sweep and contact_report pair whole occurrences, and say the
        # same: one clash, the Lug's volume.
        sweep = d.call("interference")
        expect(len(sweep["clashes"]) == 1 and abs(
            sweep["clashes"][0]["volume_mm3"] - 200.0) < 1e-3,
            f"sweep: {sweep['clashes']}")
        rep = d.call("contact_report")
        expect(len(rep["clashes"]) == 1 and abs(
            rep["clashes"][0]["volume_mm3"] - 200.0) < 1e-3,
            f"contact_report: {rep['clashes']}")

        # Body by body: by name, and by the feature that made it.
        r = d.call("interference", a="Housing", b="Frame", a_body="Seat")
        expect(r["state"] == "touching" and not r["clash"], f"Seat: {r}")
        expect(r["a_body"] == "Seat" and "b_body" not in r, f"Seat: {r}")
        r = d.call("interference", a=housing, b=bar, a_body=lug)
        expect(r["state"] == "clash", f"Lug: {r}")
        expect(abs(r["volume_mm3"] - 200.0) < 1e-3, f"Lug: {r}")
        expect(r["a_body"] == "Lug", f"Lug: {r}")
        # Either side, and the other way round: the Frame's one body named
        # on b, the Housing's on b too.
        r = d.call("interference", a="Frame", b="Housing", a_body="Bar",
                   b_body="Seat")
        expect(r["state"] == "touching" and r["a_body"] == "Bar"
               and r["b_body"] == "Seat", f"Bar/Seat: {r}")
        # Mesh mode says the same of each body.
        r = d.call("interference", a="Housing", b="Frame", a_body="Seat",
                   mode="mesh")
        expect(r["state"] == "touching" and r["a_body"] == "Seat",
               f"Seat, mesh: {r}")
        r = d.call("interference", a="Housing", b="Frame", a_body="Lug",
                   mode="mesh")
        expect(r["state"] == "clash" and r["a_body"] == "Lug",
               f"Lug, mesh: {r}")

        # The contact requirement, per body, says the same.
        asm = [p for p in d.call("list_parts")["parts"]
               if p["name"] == "Rig"][0]["id"]
        for name, body, want in (("seat touches", "Seat", "touching"),
                                 ("lug touches", "Lug", "touching"),
                                 ("whole clear of clash", None,
                                  "not_clashing")):
            measure = {"kind": "contact", "document": asm, "a": housing,
                       "b": bar, "expect": want}
            if body is not None:
                measure["a_body"] = body
            d.call("add_requirement", name=name, measure=measure,
                   bound={"kind": "pass"})
        rows = {x["name"]: x for x in
                d.call("check_requirements")["requirements"]}
        expect(rows["seat touches"]["state"] == "pass",
               f"seat touches: {rows['seat touches']}")
        expect(rows["lug touches"]["state"] == "fail",
               f"lug touches: {rows['lug touches']}")
        expect(rows["whole clear of clash"]["state"] == "fail",
               f"whole: {rows['whole clear of clash']}")

        # Refused, before anything is measured.
        refused(d, "interference", "no body \"Nope\"", a="Housing",
                b="Frame", a_body="Nope")
        refused(d, "interference", "'Seat' (", a="Housing", b="Frame",
                a_body=999999)
        refused(d, "interference", "reference body", a="Housing", b="Frame",
                a_body=ghost[0])
        refused(d, "interference", "body's name or the id", a="Housing",
                b="Frame", a_body=-3)
        refused(d, "interference", "the sweep (no pair)", a_body="Seat")
        refused(d, "interference", "leaves: true", a="Housing", b="Frame",
                a_body="Seat", leaves=True)
        refused(d, "add_requirement", "contact a_body", name="bad",
                measure={"kind": "contact", "document": asm, "a": housing,
                         "b": bar, "a_body": True, "expect": "touching"},
                bound={"kind": "pass"})
        # A sub-assembly side: a body belongs to a part.
        d.call("add_assembly", name="Unit")
        d.call("set_active_part", name="Unit")
        d.call("add_occurrence", part="Housing", name="Inner", fixed=True,
               transform=place)
        d.call("set_active_part", name="Rig")
        d.call("add_occurrence", part="Unit", name="Unit", fixed=True,
               transform={"position": [0, 50, 0],
                          "orientation": [0, 0, 0, 1]})
        refused(d, "interference", "is a sub-assembly", a="Unit",
                b="Frame", a_body="Seat")
        # ...and the part inside it by path is answered.
        r = d.call("interference", a="Unit/Inner", b="Frame", a_body="Seat")
        expect(r["state"] == "clear" and r["a_body"] == "Seat",
               f"Unit/Inner Seat: {r}")
        # On a part tab, a and b are bodies already.
        d.call("set_active_part", name="Housing")
        refused(d, "interference", "part tab", a=0, b=1, a_body="Seat")
        print("contact_body_smoke: ok")
    finally:
        app.terminate()
        app.wait(timeout=10)


if __name__ == "__main__":
    main()
