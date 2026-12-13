#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Swept volumes over the RPC, headless (docs/assemblies/README.md#swept-volumes).

An arm 28 long on a revolute axle, turned 0..90 degrees by a study; a
SweptVolume in another part sweeps it. The envelope's box is the arm's
reach -- its far corner's radius, sqrt(30^2 + 2^2), along +X and +Y -- within
the deviation the feature states, through the real solver and mates. Then
the gate: the study's range changed to 180 degrees is taken at the next
call that reads geometry (`links_updated`, the box now reaching -X), and a
call with nothing changed takes nothing. Then the refusals: an occurrence
that is not there, a study the assembly does not have, a sweep of the part
it lives in, and a `snapshot` sent as an input -- each changing nothing.

Usage: swept_volume_smoke.py <path-to-designer-binary>
"""
import math
import os
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lobole.client import Client  # noqa: E402
from smoke_app import launch_app  # noqa: E402
import smoke_shapes as shapes  # noqa: E402


def expect(condition, message):
    if not condition:
        raise AssertionError(message)


def refused(d, method, needles, **kw):
    try:
        d.call(method, **kw)
    except RuntimeError as e:
        for n in needles:
            expect(n in str(e), f"{method} refused, but not naming '{n}': {e}")
        return str(e)
    raise AssertionError(f"{method} was accepted: {kw}")


def envelope(d):
    st = d.call("get_state")
    rows = [b for b in st["bodies"] if b["name"] == "Arm envelope"]
    expect(len(rows) == 1, f"one envelope body: {st['bodies']}")
    return st, rows[0]


def main():
    binary = sys.argv[1]
    env = dict(os.environ)
    env.pop("DISPLAY", None)
    env.pop("WAYLAND_DISPLAY", None)
    tmp = tempfile.mkdtemp(prefix="designer_swept_")
    env["XDG_STATE_HOME"] = tmp
    env["XDG_CONFIG_HOME"] = os.path.join(tmp, "config")
    app = launch_app(binary, env=env)
    try:
        d = Client.wait_for(app.port)
        d.call("new_project")
        d.call("add_part", name="arm")
        shapes.box(d, (2, -2, -2), (28, 4, 4), "Block")
        d.call("add_part", name="carrier")
        d.call("add_part", name="housing")
        rig = d.call("add_assembly", name="rig")["id"]
        carrier = d.call("add_occurrence", part="carrier", fixed=True)["id"]
        arm = d.call("add_occurrence", part="arm")["id"]
        axle = d.call("add_mate", type="revolute", name="axle",
                      a={"occurrence": carrier, "origin": True},
                      b={"occurrence": arm, "origin": True},
                      flipped=False)["id"]
        sid = d.call("add_motion_study", driver=axle, **{"from": 0}, to=90,
                     samples=7, name="quarter", check_clash=False)["id"]

        d.call("set_active_part", part="housing")
        spec = {"type": "SweptVolume", "name": "Arm envelope",
                "assembly": rig, "studies": [sid], "of": [arm]}
        added = d.call("add_feature", feature=spec)
        expect(added["regen"]["ok"], f"built: {added}")
        expect("report" in added, f"the report: {added}")
        rep = added["report"]
        dev = rep["deviation_mm"]
        expect(rep["clearance_mm"] == 0 and dev > 0 and rep["poses"] >= 7,
               f"the report: {rep}")
        reach = math.hypot(30, 2)
        st, body = envelope(d)
        lo, hi = body["bbox_min"], body["bbox_max"]
        for got, want, what in ((hi[0], reach, "+X"), (hi[1], reach, "+Y"),
                                (lo[2], -2, "-Z"), (hi[2], 2, "+Z"),
                                (lo[0], -2, "-X"), (lo[1], -2, "-Y")):
            expect(abs(got - want) <= dev,
                   f"the envelope reaches {want} along {what} within "
                   f"{dev}: {got}")
        expect(body.get("reference") is True, f"a reference body: {body}")

        # The gate: the study turned through 180 degrees is taken at the
        # next call that reads geometry, and the envelope reaches -X.
        d.call("set_active_part", part="rig")
        d.call("set_motion_study", study=sid, to=180)
        # The tab switch reads geometry, so it is the gate here.
        took = d.call("set_active_part", part="housing").get(
            "links_updated", [])
        took += d.call("get_state").get("links_updated", [])
        expect([u["part"] for u in took] == ["housing"],
               f"the gate took the sweep: {took}")
        _, body = envelope(d)
        expect(abs(body["bbox_min"][0] + reach) <= dev,
               f"the envelope reaches -X: {body['bbox_min']}")
        # Nothing moved: nothing is taken.
        again = d.call("get_state")
        expect(not again.get("links_updated"),
               f"unchanged inputs take nothing: {again.get('links_updated')}")

        # Refusals change nothing.
        count = len(d.call("get_state")["features"])
        refused(d, "add_feature", ["does not resolve"],
                feature=dict(spec, name="x", of=[arm + 99]))
        refused(d, "add_feature", ["no motion study", "quarter"],
                feature=dict(spec, name="x", studies=[sid + 99]))
        refused(d, "add_feature", ["not an input"],
                feature=dict(spec, name="x", snapshot={}))
        d.call("set_active_part", part="arm")
        refused(d, "add_feature", ["is this part"],
                feature=dict(spec, name="x"))
        d.call("set_active_part", part="housing")
        expect(len(d.call("get_state")["features"]) == count,
               "a refused call changed nothing")
        print("swept_volume_smoke: ok")
    finally:
        app.terminate()
        try:
            app.wait(timeout=10)
        except Exception:
            app.kill()
    return 0


if __name__ == "__main__":
    sys.exit(main())
