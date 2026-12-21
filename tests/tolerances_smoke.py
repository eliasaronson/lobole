#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Integration test: tolerances and fits over RPC, driven headless.

Covers what only the RPC layer can show: a tolerance surviving as design
intent (set/list/clear/undo), and check_fits pairing faces off the MATES
rather than off a pairing table — including the two things that make it
honest, which are that the mate type supplies the intent and that anything
unanswerable comes back unverified instead of passing.

The sub-assembly case is here rather than in a unit test because reaching
the part behind a mate anchor is a walk through three documents, and every
earlier version of that walk stopped at the first one.

Usage: tolerances_smoke.py <path-to-designer-binary>
"""
import math
import os
import sys
import tempfile

from lobole.client import Client  # noqa: E402
from smoke_app import launch_app  # noqa: E402
from smoke_shapes import box, cylinder  # noqa: E402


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


def bore_face(d):
    """The one cylindrical face of the active part, as (feature_id, name)."""
    found = [(b["created_by"], f["name"])
             for b in d.call("list_elements")["bodies"]
             for f in b.get("faces", []) if f.get("kind") == "cylinder"]
    expect(len(found) == 1, f"expected one cylindrical face, got {found}")
    return found[0]


def housing(d, name, diameter=20.0):
    """A block with one bore drilled through it."""
    d.call("add_part", name=name)
    box(d, (-20, -20, 0), (40, 40, 30), "Body")
    d.call("add_feature", feature={
        "type": "Sketch", "name": "Centre",
        "plane": {"origin": [0, 0, 30], "normal": [0, 0, 1],
                  "uAxis": [1, 0, 0]},
        "entities": [{"type": "circle", "center": [0, 0], "radius": 5}]})
    sk = {f["name"]: f["id"] for f in d.call("get_state")["features"]}["Centre"]
    d.call("add_feature", feature={
        "type": "Hole", "name": "Bore", "hole_kind": "simple",
        "sketch_id": sk, "diameter": diameter, "through": True})
    return bore_face(d)


def shaft(d, name, diameter=20.0):
    d.call("add_part", name=name)
    cylinder(d, (0, 0, 0), "z", diameter / 2.0, 60, "Journal")
    return bore_face(d)


def only_fit(d):
    r = d.call("check_fits")
    expect(len(r["fits"]) == 1, f"expected exactly one fit: {r}")
    return r, r["fits"][0]


def main():
    binary = sys.argv[1]
    env = dict(os.environ)
    env.pop("DISPLAY", None)
    env.pop("WAYLAND_DISPLAY", None)
    tmp = tempfile.mkdtemp(prefix="designer_tolerances_")
    env["XDG_STATE_HOME"] = tmp
    env["XDG_CONFIG_HOME"] = os.path.join(tmp, "config")
    app = launch_app(binary, env=env)
    try:
        d = Client.wait_for(app.port)
        d.call("new_project")

        # --- A tolerance is design intent about one face ------------------
        hf, hname = housing(d, "Housing")
        # `class` is a python keyword, hence the dict splat throughout.
        r = d.call("set_tolerance", feature_id=hf, element=hname,
                   **{"class": "H7"})
        expect(r["nominal"] == 20.0, f"measured nominal: {r}")
        expect(abs(r["max"] - 20.021) < 1e-9, f"H7 upper limit: {r}")
        expect(abs(r["min"] - 20.0) < 1e-9, f"H7 lower limit: {r}")

        listed = d.call("list_tolerances")["tolerances"]
        expect(len(listed) == 1, f"one tolerance: {listed}")
        expect(listed[0]["resolved"], f"resolves: {listed}")

        # One per element: a second set REPLACES rather than stacking a
        # contradiction the checker would have to choose between.
        d.call("set_tolerance", feature_id=hf, element=hname, **{"class": "H8"})
        listed = d.call("list_tolerances")["tolerances"]
        expect(len(listed) == 1, f"still one tolerance: {listed}")
        expect(listed[0]["class"] == "H8", f"replaced: {listed}")
        d.call("set_tolerance", feature_id=hf, element=hname, **{"class": "H7"})

        # Refused rather than stored wrong.
        refused(d, "set_tolerance", "not both", feature_id=hf, element=hname,
                lower=0.0, upper=0.1, **{"class": "H7"})
        refused(d, "set_tolerance", "come as a pair", feature_id=hf,
                element=hname, lower=0.05)
        refused(d, "set_tolerance", "must not exceed", feature_id=hf,
                element=hname, lower=0.1, upper=0.0)
        refused(d, "set_tolerance", "IT4 to IT13", feature_id=hf,
                element=hname, **{"class": "H99"})

        # --- check_fits pairs off the MATES -------------------------------
        sf, sname = shaft(d, "Shaft")
        d.call("set_tolerance", feature_id=sf, element=sname,
               **{"class": "g6"})

        d.call("add_assembly", name="Rig")
        oh = d.call("add_occurrence", part="Housing")["id"]
        os_ = d.call("add_occurrence", part="Shaft")["id"]
        d.call("add_mate", type="revolute", name="Journal",
               a={"occurrence": oh, "face": {"feature_id": hf,
                                             "element": hname}},
               b={"occurrence": os_, "face": {"feature_id": sf,
                                              "element": sname}})

        r, fit = only_fit(d)
        expect(fit["status"] == "pass", f"H7/g6 on a revolute: {fit}")
        expect(fit["kind"] == "clearance", f"H7/g6 kind: {fit}")
        expect(abs(fit["min_clearance"] - 0.007) < 1e-9, f"min: {fit}")
        expect(abs(fit["max_clearance"] - 0.041) < 1e-9, f"max: {fit}")
        expect(r["status"] == "pass" and r["passed"] == 1, f"summary: {r}")

        # The mate type IS the intent: a joint that turns cannot be pressed.
        def shaft_class(cls):
            d.call("set_active_part", name="Shaft")
            d.call("set_tolerance", feature_id=sf, element=sname,
                   **{"class": cls})
            d.call("set_active_part", name="Rig")
            return only_fit(d)[1]

        fit = shaft_class("p6")
        expect(fit["status"] == "fail", f"interference on a revolute: {fit}")
        expect(fit["kind"] == "interference", f"p6 kind: {fit}")
        expect("turns" in fit["reason"], f"names the contradiction: {fit}")

        fit = shaft_class("k6")
        expect(fit["status"] == "warn", f"transition on a revolute: {fit}")
        expect(fit["kind"] == "transition", f"k6 kind: {fit}")

        shaft_class("g6")

        # From the assembly tab, by `part`: no tab switch (the friction
        # round's generators switched tabs for every class). It lands in the
        # SHAFT's undo history, so it undoes on the shaft's tab.
        r = d.call("set_tolerance", part="Shaft", feature_id=sf,
                   element=sname, **{"class": "j6"})
        expect(r["class"] == "j6", f"set on another part: {r}")
        fit = only_fit(d)[1]
        expect(fit["kind"] == "transition", f"H7/j6 is a transition: {fit}")
        d.call("set_active_part", name="Shaft")
        d.call("undo")
        d.call("set_active_part", name="Rig")
        expect(only_fit(d)[1]["kind"] == "clearance", "undone on its tab")
        refused(d, "set_tolerance", "no part with id", part="Nope",
                feature_id=sf, element=sname, **{"class": "g6"})
        refused(d, "set_tolerance", "JS9", part="Shaft", feature_id=sf,
                element=sname, **{"class": "J9"})

        # A fastened joint says nothing about which fit it wants, so its fit
        # is reported and NOT judged — the verdict would be invented.
        d.call("set_active_part", name="Rig")
        mate = d.call("list_mates")["mates"][0]["id"]
        d.call("remove_mate", id=mate)
        d.call("add_mate", type="fastened", name="Pressed",
               a={"occurrence": oh, "face": {"feature_id": hf,
                                             "element": hname}},
               b={"occurrence": os_, "face": {"feature_id": sf,
                                              "element": sname}})
        r, fit = only_fit(d)
        expect(fit["status"] == "reported", f"fastened is not judged: {fit}")
        expect(r["failed"] == 0 and r["passed"] == 0, f"summary: {r}")
        expect(r["reported"] == 1, f"counted apart: {r}")

        # --- Unanswerable is never a pass ---------------------------------
        d.call("set_active_part", name="Shaft")
        tol = d.call("list_tolerances")["tolerances"][0]["id"]
        d.call("clear_tolerance", id=tol)
        d.call("set_active_part", name="Rig")
        r, fit = only_fit(d)
        expect(fit["status"] == "unverified", f"one side untoleranced: {fit}")
        expect("carries no tolerance" in fit["reason"], f"reason: {fit}")
        expect(r["status"] == "unverified", f"unverified outranks: {r}")

        # ...and undo brings the tolerance back, across tabs.
        d.call("set_active_part", name="Shaft")
        d.call("undo")
        d.call("set_active_part", name="Rig")
        expect(only_fit(d)[1]["status"] == "reported", "undo restored it")

        # --- A fit inside a sub-assembly ----------------------------------
        # The bore now lives one level down: an outer assembly places "Rig"
        # as a unit, and the mate anchors through it with an inner_path. The
        # part behind that anchor is three documents away, and a fit is
        # between two SIZES, so the walk has to reach it without caring where
        # the unit was placed.
        d.call("add_assembly", name="Machine")
        unit = d.call("add_occurrence", part="Rig")["id"]
        pin = d.call("add_occurrence", part="Shaft")["id"]
        d.call("add_mate", type="revolute", name="Through the unit",
               a={"occurrence": unit, "inner_path": [oh],
                  "face": {"feature_id": hf, "element": hname}},
               b={"occurrence": pin, "face": {"feature_id": sf,
                                              "element": sname}})
        r, fit = only_fit(d)
        expect(fit["status"] == "pass",
               f"a fit one level down still resolves: {fit}")
        expect("/" in fit["hole"]["occurrence"],
               f"and the side is named by its path: {fit}")
        expect(abs(fit["min_clearance"] - 0.007) < 1e-9,
               f"same numbers as at the top level: {fit}")

        # --- A tolerance on a LENGTH (T5a) --------------------------------
        # Diameters are the easy half. A distance tolerance names a second
        # face and the nominal is measured between them.
        d.call("add_part", name="Plate")
        pid = box(d, (0, 0, 0), (40, 40, 10), "Slab")["id"]
        planar = [f for b in d.call("list_elements")["bodies"]
                  for f in b.get("faces", []) if f.get("kind") == "plane"]
        expect(len(planar) == 6, f"a box has six planar faces: {planar}")
        # In a fixed order, by outward normal: -X, +X, -Y, +Y, -Z, +Z. So
        # faces[0] and faces[1] are the two walls the 40 mm width lies
        # between, whatever order the extrude happened to name them in.
        def by_normal(f):
            n = f["normal"]
            axis = max(range(3), key=lambda k: abs(n[k]))
            return 2 * axis + (1 if n[axis] > 0 else 0)
        faces = [f["name"] for f in sorted(planar, key=by_normal)]

        r = d.call("set_tolerance", feature_id=pid, element=faces[0],
                   b={"feature_id": pid, "element": faces[1]},
                   lower=-0.1, upper=0.1, comment="plate width")
        expect(r["kind"] == "distance", f"tagged as a distance: {r}")
        expect(abs(r["nominal"] - 40.0) < 1e-9, f"measured width: {r}")
        expect(abs(r["min"] - 39.9) < 1e-9, f"lower limit: {r}")
        expect(abs(r["max"] - 40.1) < 1e-9, f"upper limit: {r}")

        listed = d.call("list_tolerances")["tolerances"]
        expect(len(listed) == 1, f"one tolerance on Plate: {listed}")
        expect(listed[0]["kind"] == "distance", f"kind survives: {listed}")
        expect(listed[0]["b"]["element"] == faces[1], f"both refs: {listed}")

        # A face's own size and a distance measured from it are different
        # subjects, so they coexist rather than replacing one another.
        d.call("set_tolerance", feature_id=pid, element=faces[0],
               b={"feature_id": pid, "element": faces[2]},
               lower=-0.2, upper=0.2)
        expect(len(d.call("list_tolerances")["tolerances"]) == 2,
               "a second distance from the same face is its own subject")

        refused(d, "set_tolerance", "an ISO class is a SIZE", feature_id=pid,
                element=faces[0], b={"feature_id": pid, "element": faces[1]},
                **{"class": "H7"})
        refused(d, "set_tolerance", "no distance from itself", feature_id=pid,
                element=faces[0], b={"feature_id": pid, "element": faces[0]},
                lower=-0.1, upper=0.1)
        refused(d, "set_tolerance", "no size of its own", feature_id=pid,
                element=faces[0], lower=-0.1, upper=0.1)
        refused(d, "set_tolerance", "needs both", feature_id=pid,
                element=faces[0], b={"feature_id": pid}, lower=0.0, upper=0.1)

        # --- A stated stack (T5b) -----------------------------------------
        # Two bands on the Plate, summed. The chain is STATED: nothing infers
        # which of a part's distances lies along an axis.
        third = d.call("set_tolerance", feature_id=pid, element=faces[0],
                       b={"feature_id": pid, "element": faces[4]},
                       lower=-0.05, upper=0.05)
        first = [t for t in d.call("list_tolerances")["tolerances"]
                 if t["b"]["element"] == faces[1]][0]
        r = d.call("stack_up", terms=[{"tolerance": first["id"]},
                                      {"tolerance": third["id"]}])
        expect(len(r["terms"]) == 2, f"two terms: {r}")
        expect(abs(r["nominal"] - (40.0 + third["nominal"])) < 1e-9,
               f"nominals add: {r}")
        wc = r["worst_case"]
        expect(abs(wc["min"] - (r["nominal"] - 0.15)) < 1e-9,
               f"worst low: {r}")
        expect(abs(wc["max"] - (r["nominal"] + 0.15)) < 1e-9,
               f"worst high: {r}")
        expect("within" not in wc, f"no limits, nothing judged: {r}")
        expect("INDEPENDENT" in r["note"],
               f"and it says what it does not account for: {r}")

        # Subtracting flips which deviation lands on which end.
        sub = d.call("stack_up", terms=[{"tolerance": first["id"]},
                                        {"tolerance": third["id"],
                                         "subtract": True}])
        expect(abs(sub["nominal"] - (40.0 - third["nominal"])) < 1e-9,
               f"nominals subtract: {sub}")
        expect(abs(sub["worst_case"]["min"] - (sub["nominal"] - 0.15)) < 1e-9,
               f"a subtracted term gives its UPPER to the minimum: {sub}")

        # --- Statistical stacks: all three methods every time ------------
        # ±0.1 and ±0.05, normal: RSS is ±√(0.1² + 0.05²).
        half = math.sqrt(0.1 ** 2 + 0.05 ** 2)
        rss = r["rss"]
        expect(abs(rss["mean"] - r["nominal"]) < 1e-9, f"rss mean: {r}")
        expect(abs(rss["max"] - (r["nominal"] + half)) < 1e-9,
               f"rss high: {r}")
        expect(abs(rss["min"] - (r["nominal"] - half)) < 1e-9,
               f"rss low: {r}")
        mc = r["monte_carlo"]
        expect(mc["trials"] == 100000 and mc["seed"] == 1,
               f"the defaults are answered, so a run replays: {mc}")
        expect(wc["min"] <= mc["sampled_min"] < mc["p0_135"] < mc["mean"]
               < mc["p99_865"] < mc["sampled_max"] <= wc["max"],
               f"every sample within worst case: {r}")
        expect("outside_ppm" not in mc, f"no limits, no fraction: {mc}")
        expect(all(t["distribution"] == "normal" for t in r["terms"]),
               f"normal unless a term says: {r}")
        uni = d.call("stack_up", terms=[
            {"tolerance": first["id"], "distribution": "uniform"},
            {"tolerance": third["id"], "distribution": "uniform"}],
            trials=2000, seed=5)
        expect(abs(uni["rss"]["max"] - uni["nominal"]
                   - 3 * math.sqrt((0.1 ** 2 + 0.05 ** 2) / 3)) < 1e-9,
               f"uniform: σ = half band / √3: {uni}")
        expect(uni["monte_carlo"]["trials"] == 2000
               and uni["monte_carlo"]["seed"] == 5, uni)
        again = d.call("stack_up", terms=[
            {"tolerance": first["id"], "distribution": "uniform"},
            {"tolerance": third["id"], "distribution": "uniform"}],
            trials=2000, seed=5)
        expect(again["monte_carlo"] == uni["monte_carlo"],
               "the same seed replays the same run")

        # Limits: wide enough for worst case, then tighter than RSS.
        n = r["nominal"]
        terms = [{"tolerance": first["id"]}, {"tolerance": third["id"]}]
        ok = d.call("stack_up", terms=terms,
                    limits_mm={"min": n - 0.2, "max": n + 0.2})
        expect(ok["worst_case"]["within"] and ok["rss"]["within"]
               and ok["monte_carlo"]["within"], f"all within: {ok}")
        expect(ok["monte_carlo"]["outside_ppm"] == 0, ok)
        expect(ok["limits_mm"] == {"min": n - 0.2, "max": n + 0.2}, ok)
        tight = d.call("stack_up", terms=terms, limits_mm={"max": n + 0.1})
        expect(not tight["worst_case"]["within"]
               and not tight["rss"]["within"], f"0.1 is under both: {tight}")
        # The 99.865th percentile is past +0.1, so more than 1350 ppm are;
        # the truncated stack's σ (0.0369) puts it near 3500.
        ppm = tight["monte_carlo"]["outside_ppm"]
        expect(tight["monte_carlo"]["p99_865"] > n + 0.1
               and 1350 < ppm < 10000, f"the samples past +0.1: {tight}")
        expect(abs(tight["monte_carlo"]["outside_fraction"] * 1e6 - ppm)
               < 1e-6, tight)

        before = d.call("list_tolerances")
        refused(d, "stack_up", "normal, uniform", terms=[
            {"tolerance": first["id"], "distribution": "gaussian"},
            {"tolerance": third["id"]}])
        refused(d, "stack_up", "trials", terms=terms, trials=0)
        refused(d, "stack_up", "takes min and max", terms=terms,
                limits_mm={"low": 0})
        refused(d, "stack_up", "wrong way round", terms=terms,
                limits_mm={"min": 1, "max": 0})
        expect(d.call("list_tolerances") == before,
               "a refused stack changes nothing")

        # --- A requirement on a stack ------------------------------------
        plate = next(p["id"] for p in d.call("list_parts")["parts"]
                     if p["name"] == "Plate")
        rid = d.call("add_requirement", name="stack gap", measure={
            "kind": "stack_up", "document": plate, "terms": terms,
            "method": "rss", "quantity": "max"},
            bound={"kind": "at_most", "value": n + 0.12})["id"]
        ppm_id = d.call("add_requirement", name="stack ppm", measure={
            "kind": "stack_up", "document": plate, "terms": terms,
            "method": "monte_carlo", "quantity": "outside_ppm",
            "trials": 20000, "limits_mm": {"max": n + 0.2}},
            bound={"kind": "at_most", "value": 0})["id"]
        refused(d, "add_requirement", "needs limits_mm", name="x", measure={
            "kind": "stack_up", "document": plate, "terms": terms,
            "method": "monte_carlo", "quantity": "outside_ppm"},
            bound={"kind": "at_most", "value": 0})

        def req_rows(*ids):
            return {x["id"]: x for x in d.call(
                "check_requirements", ids=list(ids))["requirements"]}

        got = req_rows(rid, ppm_id)
        expect(got[rid]["state"] == "pass", got[rid])
        expect(abs(got[rid]["value"] - (n + half)) < 1e-9, got[rid])
        expect(got[rid]["detail"]["rss"]["max"] == got[rid]["value"],
               f"the detail is stack_up's answer: {got[rid]}")
        expect(got[ppm_id]["state"] == "pass" and got[ppm_id]["value"] == 0,
               got[ppm_id])
        expect(got[ppm_id]["unit"] == "ppm", got[ppm_id])

        # A band widened: both go stale, then fail.
        d.call("set_tolerance", feature_id=pid, element=faces[0],
               b={"feature_id": pid, "element": faces[1]},
               lower=-0.3, upper=0.3)
        listed = {x["id"]: x for x in
                  d.call("list_requirements")["requirements"]}
        expect(listed[rid]["state"] == "stale", listed[rid])
        expect(listed[ppm_id]["state"] == "stale", listed[ppm_id])
        got = req_rows(rid, ppm_id)
        expect(got[rid]["state"] == "fail", got[rid])
        expect(got[ppm_id]["state"] == "fail" and got[ppm_id]["value"] > 0,
               got[ppm_id])

        # One term is a tolerance, not a stack.
        refused(d, "stack_up", "at least two",
                terms=[{"tolerance": first["id"]}])
        refused(d, "stack_up", "list_tolerances",
                terms=[{"tolerance": first["id"]}, {"tolerance": 99999}])

        # --- Datum features and geometric tolerances ---------------------
        d.call("set_active_part", name="Plate")
        refused(d, "set_datum_feature", "I, O and Q", feature_id=pid,
                element=faces[4], letter="O")
        a = d.call("set_datum_feature", feature_id=pid, element=faces[4],
                   letter="A")
        expect(a["letter"] == "A" and a["element"] == faces[4], a)
        refused(d, "set_datum_feature", "already on face", feature_id=pid,
                element=faces[0], letter="A")
        d.call("set_datum_feature", feature_id=pid, element=faces[0],
               letter="B")
        flat = d.call("set_geometric_tolerance",
                      faces=[{"feature_id": pid, "element": faces[4]}],
                      symbol="flatness", tolerance_mm=0.05)
        before = d.call("list_tolerances")
        refused(d, "set_geometric_tolerance",
                "no datum C (its datum features: A, B",
                faces=[{"feature_id": pid, "element": faces[5]}],
                symbol="parallelism", tolerance_mm=0.1, datums=["C"])
        refused(d, "set_geometric_tolerance", "form tolerance",
                faces=[{"feature_id": pid, "element": faces[5]}],
                symbol="flatness", tolerance_mm=0.1, datums=["A"])
        refused(d, "set_geometric_tolerance", "unknown tolerance symbol",
                faces=[{"feature_id": pid, "element": faces[5]}],
                symbol="flatnes", tolerance_mm=0.1)
        refused(d, "set_geometric_tolerance", "not a face",
                faces=[{"feature_id": pid, "element": "nope"}],
                symbol="flatness", tolerance_mm=0.1)
        expect(d.call("list_tolerances") == before,
               "a refused frame changes nothing")
        par = d.call("set_geometric_tolerance",
                     faces=[{"feature_id": pid, "element": faces[5]}],
                     symbol="parallelism", tolerance_mm=0.1, datums=["A"])
        listed = d.call("list_tolerances")
        expect([x["letter"] for x in listed["datum_features"]] == ["A", "B"],
               listed)
        frames = {x["id"]: x for x in listed["geometric_tolerances"]}
        expect(frames[par["id"]]["datums"] == ["A"]
               and frames[flat["id"]]["symbol"] == "flatness"
               and all(x["resolved"] for x in frames.values()), frames)
        refused(d, "clear_tolerance", f"frame {par['id']}", id=a["id"])
        wider = d.call("set_geometric_tolerance", id=par["id"],
                       faces=[{"feature_id": pid, "element": faces[5]}],
                       symbol="parallelism", tolerance_mm=0.2, datums=["A"])
        expect(wider["id"] == par["id"] and wider["tolerance_mm"] == 0.2,
               f"replaced by its id: {wider}")
        d.call("clear_tolerance", id=par["id"])
        d.call("clear_tolerance", id=a["id"])
        listed = d.call("list_tolerances")
        expect([x["letter"] for x in listed["datum_features"]] == ["B"],
               listed)

        print("tolerances_smoke: all checks passed")
        return 0
    finally:
        app.terminate()
        app.wait(timeout=10)


if __name__ == "__main__":
    sys.exit(main())
