#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The contact relation over the RPC, headless
(docs/assemblies/relations.md#contact): an eccentric on a horizontal axle
under a foot that slides up and down. `toward` comes from gravity, the foot
stands on the eccentric at every angle, list_relations reports the table,
set_relation turns the sense round, and the refusals say what a contact
relation takes.
"""
import math
import os
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lobole.client import Client  # noqa: E402
from smoke_app import launch_app  # noqa: E402
from smoke_shapes import box, cylinder  # noqa: E402

R, E = 15.0, 4.0


def expect(condition, message):
    if not condition:
        raise AssertionError(message)


def refused(d, method, needle, **kw):
    try:
        d.call(method, **kw)
    except RuntimeError as e:
        expect(needle in str(e), f"{method} refused, but not naming "
               f"'{needle}': {e}")
        return
    raise AssertionError(f"{method} was accepted: {kw}")


def origin_mate(d, kind, a, b, **kw):
    return d.call("add_mate", type=kind,
                  a={"occurrence": a, "origin": True},
                  b={"occurrence": b, "origin": True},
                  flipped=False, **kw)["id"]


def offset_of(d, mid):
    return next(m for m in d.call("list_mates")["mates"]
                if m["id"] == mid)["offset"]


def mate_row(d, mid):
    return next(m for m in d.call("list_mates")["mates"] if m["id"] == mid)


def roller_on_its_pin(d, frame, cam, axle):
    """A roller turning on a pin on a second slide: it stands on the
    eccentric, adding it moves nothing, and a turn of the cam rolls the
    eccentric's perimeter over it
    (docs/assemblies/relations.md#a-roller-on-its-own-pin)."""
    rr = 4.0
    d.call("add_part", name="carrier")
    d.call("add_feature", feature={
        "type": "Frame", "name": "pin", "kind": "explicit",
        "origin": [0, 0, 0], "z_axis": [0, -1, 0], "x_axis": [1, 0, 0]})
    d.call("add_part", name="roller")
    cylinder(d, (0, 0, -1), "z", rr, 8, "Roller")
    d.call("set_active_part", name="rig")
    guide = d.call("add_occurrence", part="frame", fixed=True)["id"]
    carrier = d.call("add_occurrence", part="carrier")["id"]
    roller = d.call("add_occurrence", part="roller")["id"]
    slide = origin_mate(d, "slider", guide, carrier, name="roller slide")
    pin = d.call("add_mate", type="revolute",
                 a={"occurrence": carrier, "frame": "pin"},
                 b={"occurrence": roller, "origin": True},
                 flipped=False, name="pin")["id"]
    d.call("set_mate", id=axle, rotation_deg=0)
    d.call("set_mate", id=pin, rotation_deg=33)
    refused(d, "add_relation", "roller: " + str(pin), type="contact",
            a=axle, b=slide, follower=roller, cam=cam)
    rel = d.call("add_relation", type="contact", a=axle, b=slide,
                 roller=pin, cam=cam)
    expect("error" not in rel and rel["roller"] == pin,
           f"the roller's relation solved: {rel}")
    pin0 = mate_row(d, pin)["rotation_deg"]
    expect(abs(pin0 - 33) < 1e-6, f"adding it moved the pin to {pin0}")
    for deg in (0, 37, 200):
        d.call("set_mate", id=axle, rotation_deg=deg)
        ez, ex = E * math.sin(math.radians(deg)), E * math.cos(math.radians(deg))
        want = ez + math.sqrt((R + rr) ** 2 - ex ** 2)
        got = offset_of(d, slide)
        expect(abs(got - want) < 1e-3,
               f"at {deg} deg the roller stands at {got}, not {want}")
    listed = next(r for r in d.call("list_relations")["relations"]
                  if r["id"] == rel["id"])
    table = listed["contact"]
    expect(abs(table["roller_radius_mm"] - rr) < 1e-3, f"{table}")
    per_turn = table["roll_per_turn_deg"]
    expect(abs(abs(per_turn) - 360 * R / rr) < 1e-2,
           f"a turn rolls the perimeter over the roller: {per_turn}")
    d.call("set_mate", id=axle, rotation_deg=0)
    before = mate_row(d, pin)["rotation_deg"]
    d.call("set_mate", id=axle, rotation_deg=360)
    after = mate_row(d, pin)["rotation_deg"]
    expect(abs((after - before) - per_turn) < 1e-2,
           f"one turn of the cam turned the pin {after - before}, "
           f"not {per_turn}")


def main():
    binary = sys.argv[1]
    env = dict(os.environ)
    env.pop("DISPLAY", None)
    tmp = tempfile.mkdtemp(prefix="lobole_contact_")
    env["XDG_STATE_HOME"] = tmp
    env["XDG_CONFIG_HOME"] = os.path.join(tmp, "config")
    app = launch_app(binary, env=env)
    try:
        d = Client.wait_for(app.port)
        d.call("new_project")
        d.call("add_part", name="frame")
        box(d, (-60, -60, -60), (5, 5, 5), "Blk")
        d.call("add_part", name="cam")
        cylinder(d, (E, 0, 0), "z", R, 6, "Eccentric")
        d.call("add_part", name="foot")
        box(d, (-15, -15, 0), (30, 30, 10), "Foot")
        d.call("add_assembly", name="rig")
        # The axle horizontal (its Z along world -Y), the slide vertical.
        frame = d.call("add_occurrence", part="frame", fixed=True,
                       transform={"rotate": {"axis": [1, 0, 0],
                                             "angle_deg": 90}})["id"]
        guide = d.call("add_occurrence", part="frame", fixed=True)["id"]
        cam = d.call("add_occurrence", part="cam")["id"]
        foot = d.call("add_occurrence", part="foot")["id"]
        axle = origin_mate(d, "revolute", frame, cam, name="axle")
        slide = origin_mate(d, "slider", guide, foot, name="slide")

        refused(d, "add_relation", "not a contact relation's",
                type="contact", a=axle, b=slide, ratio=2)
        refused(d, "add_relation", "positive or negative", type="contact",
                a=axle, b=slide, toward="down")
        refused(d, "add_relation", "contact relation's (type contact)",
                type="gear", a=axle, b=slide, ratio=1, toward="negative")

        rel = d.call("add_relation", type="contact", a=axle, b=slide)
        expect("error" not in rel, f"the contact relation solved: {rel}")
        expect(rel["toward"] == "negative",
               f"gravity holds the foot down onto the cam: {rel}")
        # The eccentric's centre turns in the world XZ plane: its top is
        # R + E sin(theta) above the axle, and the foot stands on it.
        for deg in (0, 37, 90, 200, 300):
            d.call("set_mate", id=axle, rotation_deg=deg)
            want = R + E * math.sin(math.radians(deg))
            got = offset_of(d, slide)
            expect(abs(got - want) < 1e-3,
                   f"at {deg} deg the foot stands at {got}, not {want}")
        listed = next(r for r in d.call("list_relations")["relations"]
                      if r["id"] == rel["id"])
        table = listed["contact"]
        expect(table["points"] >= 72 and table["drops"] == [],
               f"a smooth table over a turn: {table}")
        expect(table["bound_mm"] <= table["tolerance_mm"],
               f"the table holds its tolerance: {table}")

        # Held the other way, the foot comes up from below and its TOP
        # touches the eccentric's bottom.
        d.call("set_relation", id=rel["id"], toward="positive")
        want = -R + E * math.sin(math.radians(300)) - 10.0
        got = offset_of(d, slide)
        expect(abs(got - want) < 1e-3, f"from below: {got}, not {want}")
        refused(d, "set_relation", "not a contact relation's", id=rel["id"],
                phase=1.0)

        roller_on_its_pin(d, frame, cam, axle)

        # A follower that never reaches the cam is refused, not added
        # broken.
        far = d.call("add_occurrence", part="frame", fixed=True,
                     transform={"position": [80, 0, 0]})["id"]
        foot2 = d.call("add_occurrence", part="foot")["id"]
        slide2 = origin_mate(d, "slider", far, foot2, name="far slide")
        refused(d, "add_relation", "never touches", type="contact", a=axle,
                b=slide2)
        d.close()
    finally:
        app.terminate()
        try:
            app.wait(timeout=10)
        except Exception:
            app.kill()
    print("contact_relation_smoke: a follower stands on its cam's shape")
    return 0


if __name__ == "__main__":
    sys.exit(main())
