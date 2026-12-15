#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""attach_occurrence over the wire (docs/parts/README.md#attached-and-mated).

A pin standing in a plate's hole, attached by name:

- refused, naming what is accepted and changing nothing: an occurrence
  that is not there, the pin on itself, a fixed rider, a seat face that
  does not resolve, a seat with a key it does not take or with no `to`;
- attached where it stands, seated on the plate's top face and its bore:
  the answer names the parent and the seat, and the pin has not moved;
  moving the plate carries it; undo takes the attachment back, redo
  restores it;
- a chain is refused (one level), `seat: "hole"` finds the hole under a
  second pin, and `to: null` frees the first.

Usage: attach_occurrence_smoke.py <path-to-designer-binary>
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


def occ(a, oid):
    return next(o for o in a.call("list_occurrences")["occurrences"]
                if o["id"] == oid)


def close(p, q, tol=1e-6):
    return all(abs(x - y) <= tol for x, y in zip(p, q))


def main():
    binary = sys.argv[1]
    env = dict(os.environ)
    env.pop("DISPLAY", None)
    env.pop("WAYLAND_DISPLAY", None)
    tmp = tempfile.mkdtemp(prefix="lobole_attach_occ_")
    env["XDG_STATE_HOME"] = tmp
    env["XDG_CONFIG_HOME"] = os.path.join(tmp, "config")
    app = launch_app(binary, env=env)
    try:
        a = connect(app.port)
        a.new()
        plate = a.part("Plate")
        plate.box("Top", width=60, depth=40, height=10, at=(0, 0),
                  centered=False, name="Plate")
        plate.cylinder("Top", d=8, height=10, at=(30, 20), mode="cut",
                       name="Bore")
        body = plate.body()
        top = body.face(normal=(0, 0, 1)).ref
        bore = body.face(kind="cylinder").ref
        pin = a.part("Pin")
        pin.cylinder("Top", d=8, height=20, at=(0, 0), name="Pin")
        rig = a.assembly("Rig")
        p = rig.place(plate, fixed=True)
        q = rig.place(pin, at=(30, 20, 10))
        q2 = rig.place(pin, at=(30, 20, 10), name="Pin 2")
        start = occ(a, q.id)["transform"]["position"]

        # ---- Refusals: each names what it takes and changes nothing ------
        why = refused(a, "attach_occurrence", "no occurrence with id 999",
                      occurrence=999, to=p.id)
        expect("Occurrences:" in why, why)
        refused(a, "attach_occurrence", "no occurrence with id 998",
                occurrence=q.id, to=998)
        refused(a, "attach_occurrence", "cannot ride on itself",
                occurrence=q.id, to=q.id)
        refused(a, "attach_occurrence", "is fixed for the solver",
                occurrence=p.id, to=q.id)
        refused(a, "attach_occurrence", "the seat does not resolve",
                occurrence=q.id, to=p.id,
                seat={"face": {"feature_id": top["feature_id"],
                               "element": "no/such;face"}, "axis": bore})
        refused(a, "attach_occurrence", "seat takes face, axis and inner_path",
                occurrence=q.id, to=p.id,
                seat={"face": top, "axis": bore, "hole": True})
        refused(a, "attach_occurrence", "seat.axis is {feature_id, element}",
                occurrence=q.id, to=p.id, seat={"face": top})
        refused(a, "attach_occurrence", "give `to` with `seat`",
                occurrence=q.id, to=None, seat={"face": top, "axis": bore})
        refused(a, "attach_occurrence", "or null to detach",
                occurrence=q.id, to=0)
        expect("attached_to" not in occ(a, q.id),
               f"a refusal attached nothing: {occ(a, q.id)}")

        # ---- Attached where it stands, seated on the hole ----------------
        r = a.call("attach_occurrence", occurrence=q.id, to=p.id,
                   seat={"face": top, "axis": bore})
        expect(r["attached_to"] == p.id, r)
        expect(r["attach_seat"]["face"] == top and
               r["attach_seat"]["axis"] == bore, r)
        expect(close(r["transform"]["position"], start),
               f"attaching moves nothing: {r['transform']} vs {start}")
        a.call("set_occurrence_transform", id=p.id,
               transform={"position": [10, 0, 0]})
        moved = occ(a, q.id)["transform"]["position"]
        expect(close(moved, [start[0] + 10, start[1], start[2]], 1e-5),
               f"the pin follows its plate: {moved}")
        a.call("undo")  # the move
        a.call("undo")  # the attachment
        expect("attached_to" not in occ(a, q.id),
               f"undo takes the attachment back: {occ(a, q.id)}")
        a.call("redo")
        expect(occ(a, q.id).get("attached_to") == p.id, "redo restores it")

        # ---- One level; a hole found; freed ------------------------------
        refused(a, "attach_occurrence", "one level",
                occurrence=q2.id, to=q.id)
        r = a.call("attach_occurrence", occurrence=q2.id, to=p.id,
                   seat="hole")
        expect(r["attached_to"] == p.id and "attach_seat" in r,
               f"the hole under it seats it: {r}")
        refused(a, "attach_occurrence", "one level",
                occurrence=p.id, to=q.id)  # q rides on p already
        r = a.call("attach_occurrence", occurrence=q.id, to=None)
        expect("attached_to" not in r, f"freed: {r}")
    finally:
        app.terminate()
        app.wait(timeout=30)
    print("attach_occurrence_smoke: ok")
    return 0


if __name__ == "__main__":
    sys.exit(main())
