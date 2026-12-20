#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""`batch` — one transaction, one regeneration, one undo step
(docs/scripting/rpc.md#batch).

The gripper dogfood spent 86 calls on two parts and an assembly, each paying
a full regeneration. This pins what a batch promises instead: N features
regenerate ONCE, undo takes the whole thing back in one step, a failed call
rolls back so nothing is half-applied, and the things a rollback could not
take back are refused by name.

Usage: batch_smoke.py <path-to-designer-binary>
"""
import os
import sys
import tempfile
import time

from lobole.client import Client  # noqa: E402
from lobole.errors import (BatchFailed, BatchRolledBack,  # noqa: E402
                           ExpectationFailed, Refused)
from smoke_app import launch_app  # noqa: E402
from smoke_shapes import box  # noqa: E402


def expect(condition, message):
    if not condition:
        raise AssertionError(message)


def refused(d, method, needles, **kw):
    try:
        d.call(method, **kw)
    except RuntimeError as e:
        for needle in needles:
            expect(needle in str(e),
                   f"{method} refused, but not naming '{needle}': {e}")
        return str(e)
    raise AssertionError(f"{method} was accepted: {kw}")


def plane(z=0.0):
    return {"origin": [0, 0, z], "normal": [0, 0, 1], "uAxis": [1, 0, 0]}


def boss_calls(n, r=2.0):
    """2n calls: a circle sketch and an additive extrude, n times over."""
    out = []
    for i in range(n):
        out.append({"method": "add_feature", "params": {"feature": {
            "type": "Sketch", "name": f"S{i}", "plane": plane(),
            "entities": [{"type": "circle",
                          "center": [6.0 * i - 30.0, 0], "radius": r}]}}})
        out.append({"method": "add_feature", "params": {"feature": {
            "type": "Extrude", "name": f"Boss{i}", "sketch_id": None,
            "distance": 3.0, "mode": "add"}}})
    return out


def expectations(d):
    """A batch states what it should produce (docs/scripting/rpc.md#expect):
    a hit answers expect.ok; each kind of miss raises ExpectationFailed
    naming the measured and the expected number, with the bodies there and
    one undo taking them back; a malformed expect is refused before any
    call runs; and check_expect reads what a volume requirement reads."""
    d.call("add_part", name="expects")
    part = next(p for p in d.call("list_parts")["parts"]
                if p["name"] == "expects")["id"]

    def slab(name, height=5.0):
        return [{"method": "add_feature", "params": {"feature": {
            "type": "Box", "name": name, "on": "Top", "centered": False,
            "width": 20, "depth": 10, "height": height,
            "material": "steel"}}}]

    def features():
        return len(d.call("get_state")["features"])

    r = d.call("batch", calls=slab("Hit"), expect={
        "volume_mm3": 1000, "body_count": 1, "bbox_mm": [20, 10, 5],
        "mass_g": 7.85, "tolerance_pct": 0.5})
    expect(r["expect"]["ok"] and len(r["expect"]["checks"]) == 6
           and all(c["pass"] for c in r["expect"]["checks"]),
           f"a batch that builds what it says answers expect.ok: {r['expect']}")
    d.call("undo")

    misses = [
        ({"volume_mm3": 1100, "tolerance_pct": 1}, "volume_mm3",
         ["measured 1000", "expected 1100", "tolerance 1 %"]),
        ({"body_count": 2}, "body_count", ["measured 1", "expected 2"]),
        ({"bbox_mm": [20, 10, 6], "tolerance_pct": 1}, "bbox_mm.z",
         ["measured 5", "expected 6"]),
        ({"mass_g": 9, "tolerance_pct": 1}, "mass_g",
         ["measured 7.85", "expected 9"]),
    ]
    for spec, quantity, needles in misses:
        before = features()
        try:
            d.call("batch", calls=slab("Miss"), expect=spec)
            raise AssertionError(f"a miss of {quantity} answered quietly")
        except ExpectationFailed as e:
            for needle in needles:
                expect(needle in str(e) and quantity in str(e),
                       f"the miss names '{needle}': {e}")
            expect("undo takes it back" in str(e), str(e))
            expect([c["quantity"] for c in e.checks if not c["pass"]]
                   == [quantity], f"the checks say which: {e.checks}")
            expect(not isinstance(e, Refused), "a miss is not a refusal")
        expect(features() > before, "the missed batch stays applied")
        d.call("undo")
        expect(features() == before, "and one undo takes it back")

    before = features()
    for spec, needle in [
            ({"volume_mm3": 1000, "tolerance_pct": 1, "colour": "red"},
             "colour"),
            ({"volume_mm3": -1, "tolerance_pct": 1}, "volume_mm3"),
            ({"bbox_mm": [20, 10], "tolerance_pct": 1}, "bbox_mm"),
            ({"volume_mm3": 1000}, "tolerance_pct"),
            ({"body_count": 1.5}, "body_count")]:
        refused(d, "batch", [needle, "unchanged"], calls=slab("Never"),
                expect=spec)
        expect(features() == before,
               f"a malformed expect ran nothing: {spec}")

    # check_expect and a volume requirement read the same number.
    d.call("add_feature", feature={
        "type": "Box", "name": "Odd", "on": "Top", "centered": False,
        "width": 13.7, "depth": 9.1, "height": 4.3})
    rid = d.call("add_requirement", name="its volume", measure={
        "kind": "volume", "document": part},
        bound={"kind": "at_least", "value": 0})["id"]
    checked = d.call("check_requirements", ids=[rid])["requirements"][0]
    judged = d.call("check_expect", volume_mm3=checked["value"],
                    tolerance_pct=0)
    expect(judged["ok"] and judged["checks"][0]["measured"]
           == checked["value"],
           f"check_expect and the requirement agree: {judged}, {checked}")
    d.call("remove_requirement", id=rid)
    try:
        d.call("check_expect", body_count=3)
        raise AssertionError("check_expect missed quietly")
    except ExpectationFailed as e:
        expect("body_count: measured 1, expected 3" in str(e), str(e))


def rollback_on(d, tmp):
    """rollback_on undoes a batch whose RESULT is bad, as a throwing call
    does (docs/scripting/rpc.md#a-batch-that-undoes-itself): a feature the
    batch broke, or a missed expect. The document -- its features, bodies,
    undo AND redo history, project variables and saved flag -- is as it
    was (the first edit a batch makes clears redo, as any edit does, and
    the rollback puts it back); without
    the parameter the same batch stays applied; a failure the part already
    had does not count; and what it cannot honour is refused before any
    call runs."""
    d.call("add_part", name="rollbacks")
    d.call("set_variable", name="rb_h", expression="5")
    base = d.call("add_feature", feature={
        "type": "Box", "name": "Base", "on": "Top", "centered": False,
        "width": 20, "depth": 10, "height": 5, "height_expr": "rb_h"})["id"]
    q = d.call("query_geometry", element_type="edge", on_point=[10, 0, 5],
               expected_count=1)
    # A round of 4 on the top front edge: it fits a 5 mm slab, not a 2 mm
    # one.
    d.call("add_feature", feature={
        "type": "Fillet", "name": "Round", "radius": 4.0,
        "edges": [{"feature_id": base,
                   "element": q["matches"][0]["element"]}]})
    # A step waiting on redo, which every rollback below must leave there.
    spare = d.call("add_feature", feature={
        "type": "Box", "name": "Spare", "on": "Top", "centered": False,
        "offset": [0, 30], "width": 3, "depth": 3, "height": 3})
    with_spare = [f["name"] for f in d.call("get_state")["features"]]
    d.call("undo")
    d.call("save_project", path=os.path.join(tmp, "rollbacks.lob"))

    def world():
        st = d.call("get_state")
        return ([f["name"] for f in st["features"]],
                sorted(round(b["volume_mm3"], 3) for b in st["bodies"]),
                st["can_undo"], st["can_redo"],
                {v["name"]: v["expression"]
                 for v in d.call("list_variables")["variables"]
                 if v["scope"] == "project"})

    good = {"method": "add_feature", "params": {"feature": {
        "type": "Box", "name": "Good", "on": "Top", "centered": False,
        "offset": [40, 0], "width": 5, "depth": 5, "height": 5}}}
    # A feature that cannot build, and is not tried on a copy when added.
    nothing = {"method": "add_feature", "params": {"feature": {
        "type": "Extrude", "name": "Nothing", "sketch_id": 999999,
        "distance": 5.0, "mode": "new_body"}}}
    thinner = {"method": "set_variable", "params": {
        "name": "rb_h", "expression": "2"}}
    leak = {"method": "set_variable", "params": {
        "name": "rb_leak", "expression": "3"}}

    before = world()
    expect(before[3], "the undone Spare waits on redo")
    volume = sum(before[1])

    def redo_is_spare(after):
        """Redo still brings back exactly the Spare that was undone."""
        r = d.call("redo")
        expect(world()[0] == with_spare,
               f"redo after {after} brings the Spare back: {r} {world()}")
        expect(r["digest"]["bodies"] == spare["digest"]["bodies"],
               f"...as the same geometry: {r['digest']} vs "
               f"{spare['digest']}")
        d.call("undo")
        expect(world() == before, f"and undo takes it again: {world()}")
        # A redo and its undo move the version on: saved again, so the
        # saved flag the next rollback must keep is the project's own.
        d.call("save_project", path=os.path.join(tmp, "rollbacks.lob"))
    # The batch's second feature fails to build.
    try:
        d.call("batch", calls=[good, nothing, leak], rollback_on="regen")
        raise AssertionError("a batch that broke a feature stayed applied")
    except BatchRolledBack as e:
        print(f"  rollback_on regen says: {str(e)[:200]}...")
        expect(e.code == "batch_rolled_back", e.diagnostic)
        expect("'Nothing'" in str(e) and "rolled back" in str(e)
               and "as it was before the batch" in str(e), str(e))
        expect([f["name"] for f in e.failed] == ["Nothing"] and not e.checks,
               f"the diagnostic carries the row: {e.diagnostic}")
    expect(world() == before,
           f"the features, bodies, undo and redo history and project "
           f"variables are as they were: {world()} vs {before}")
    expect(not d.call("ping")["dirty"], "and the project still reads saved")
    redo_is_spare("rollback_on 'regen'")

    # The same for a batch refused because a call threw. A refusal with no
    # diagnostic of its own (an id that does not exist) still names the
    # call in fields, not only in the sentence (docs/scripting/rpc.md#batch).
    try:
        d.call("batch", calls=[good, leak, {
            "method": "delete_feature", "params": {"feature_id": 999999}}])
        raise AssertionError("a batch with a failing call was accepted")
    except BatchFailed as e:
        expect("rolled back" in str(e), str(e))
        expect(e.code == "batch_failed" and e.call == 3
               and e.method == "delete_feature",
               f"the failed call is named in fields: {e.diagnostic}")
        expect([f["call"] for f in e.failures] == [3]
               and "diagnostic" not in e.failures[0], e.failures)
    expect(world() == before, f"a thrown call: {world()} vs {before}")
    redo_is_spare("a thrown call")

    # A project variable that breaks a feature already there: the variable
    # is undone with the rest, and the row carries the size that fits.
    try:
        d.call("batch", calls=[good, thinner], rollback_on="regen")
        raise AssertionError("a batch that broke the round stayed applied")
    except BatchRolledBack as e:
        expect("'Round'" in str(e) and "fits up to" in str(e), str(e))
        expect([f["name"] for f in e.failed] == ["Round"]
               and e.failed[0].get("fits", {}).get("fits_mm") is not None,
               f"the row carries its fits: {e.diagnostic}")
    expect(world() == before, f"rb_h is 5 again: {world()} vs {before}")
    expect(not d.call("ping")["dirty"], "and the project still reads saved")
    redo_is_spare("a project variable rolled back")
    # The next undo is the Round's own: the rollback left no step behind.
    u = d.call("undo")
    expect(world()[0] == [n for n in before[0] if n != "Round"],
           f"undo took the Round back: {u} {world()}")
    d.call("redo")
    expect(world() == before, "and redo put it back")

    # Without rollback_on the same batch stays applied, as before.
    r = d.call("batch", calls=[good, nothing])
    expect(not r["regen"]["ok"] and "Nothing" in str(r["regen"]["failed"]),
           f"applied, the regen naming the failure: {r['regen']}")
    expect(len(world()[0]) == len(before[0]) + 3, "applied")

    # The part is now broken: a batch that adds a good feature is kept, the
    # failure it did not cause notwithstanding.
    moved = {"method": "add_feature", "params": {"feature": dict(
        good["params"]["feature"], name="Good too", offset=[60, 0])}}
    r = d.call("batch", calls=[moved], rollback_on="regen")
    expect(not r["regen"]["ok"] and len(r["regen"]["failed"]) == 1,
           f"the old failure stands, and did not undo the batch: {r['regen']}")
    expect(len(world()[0]) == len(before[0]) + 5, "the good one is in")
    d.call("undo")
    d.call("undo")
    expect(world() == before, f"back as it was: {world()} vs {before}")

    # rollback_on 'expect': a miss is undone, and says the numbers.
    try:
        d.call("batch", calls=[good, leak], rollback_on="expect",
               expect={"volume_mm3": volume * 2, "tolerance_pct": 1})
        raise AssertionError("a missed expect stayed applied")
    except BatchRolledBack as e:
        expect("volume_mm3: measured" in str(e) and "expected" in str(e),
               str(e))
        expect([c["quantity"] for c in e.checks] == ["volume_mm3"]
               and not e.checks[0]["pass"] and not e.failed,
               f"the diagnostic carries the checks: {e.diagnostic}")
    expect(world() == before, f"undone: {world()} vs {before}")
    # A hit stays applied, with its expect answered.
    r = d.call("batch", calls=[good], rollback_on="both",
               expect={"volume_mm3": volume + 125, "tolerance_pct": 1})
    expect(r["expect"]["ok"] and r["regen"]["ok"], f"a hit is kept: {r}")
    d.call("undo")
    expect(world() == before, f"one undo: {world()} vs {before}")

    # What a batch cannot honour is refused before any call runs.
    for kw, needles in (
            ({"rollback_on": "expect"}, ["expect", "ran nothing"]),
            ({"rollback_on": "both"}, ["expect", "ran nothing"]),
            ({"rollback_on": "always"}, ["regen", "always"]),
    ):
        try:
            d.call("batch", calls=[good, leak], **kw)
            raise AssertionError(f"accepted: {kw}")
        except Refused as e:
            for needle in needles:
                expect(needle in str(e), f"{kw}: names '{needle}': {e}")
        expect(world() == before, f"{kw} ran nothing: {world()}")

    # 'regen' judges a part, and an assembly tab has none.
    d.call("add_assembly", name="rollback rig")
    try:
        d.call("batch", calls=[leak], rollback_on="regen")
        raise AssertionError("rollback_on regen on an assembly accepted")
    except Refused as e:
        expect("not a part" in str(e), str(e))
    expect("rb_leak" not in {v["name"] for v in
                             d.call("list_variables")["variables"]},
           "and ran nothing")


def folded_warnings(d):
    """Fifty cuts that each miss the block warn the same sentence: a batch
    answers it once, with the count and the first ten features; a single
    call's regen still lists a row per feature
    (docs/scripting/rpc.md#batch)."""
    d.call("add_part", name="misses")
    box(d, (0, 0, 0), (10, 10, 10), "Block")
    calls = []
    for i in range(50):
        calls.append({"method": "add_feature", "params": {"feature": {
            "type": "Sketch", "name": f"Far{i}", "plane": plane(),
            "entities": [{"type": "circle", "center": [200.0 + 6 * i, 0],
                          "radius": 1.0}]}}})
        calls.append({"method": "add_feature", "params": {"feature": {
            "type": "Extrude", "name": f"Miss{i}",
            "sketch_id": {"$ref": len(calls)}, "distance": 5.0,
            "mode": "cut"}}})
    regen = d.call("batch", calls=calls)["regen"]
    rows = [w for w in regen["warnings"] if "removed no material"
            in w["warning"]]
    expect(len(rows) == 1 and rows[0]["count"] == 50
           and len(rows[0]["features"]) == 10 and rows[0]["more"] == 40
           and rows[0]["features"][0]["name"] == "Miss0"
           and "index" in rows[0]["features"][0],
           f"fifty identical warnings fold into one row: {rows}")
    # The same fifty features, answered by one call alone: a row each.
    single = d.call("set_variable", name="fold_probe", expression="1",
                    scope="part")["regen"]
    rows = [w for w in single["warnings"] if "removed no material"
            in w["warning"]]
    expect(len(rows) == 50 and all("count" not in w for w in rows),
           f"a single call's regen keeps a row per feature: {len(rows)}")


def project_edits_in_a_batch(d, tmp):
    """The project's settings, names and folders are undo steps, so a batch
    takes them and its rollback puts each back, the saved flag included
    (docs/ui/README.md#undo-of-tabs-and-folders)."""
    d.call("set_active_part", part="cube")
    d.call("create_folder", folder="Shelf")
    d.call("save_project", path=os.path.join(tmp, "project-edits.lob"))

    def world():
        st = d.call("get_state")
        return (d.call("get_units"), st["rollback"], d.call("list_parts"),
                d.call("get_tube_rules"), st["can_undo"], st["can_redo"])

    before = world()
    expect(not d.call("ping")["dirty"], "saved before the batch")
    calls = [
        {"method": "set_units", "params": {"length": "in"}},
        {"method": "set_rollback", "params": {"index": 0}},
        {"method": "rename_part", "params": {"part": "cube",
                                             "new_name": "block"}},
        {"method": "move_to_folder", "params": {"part": "block",
                                                "folder": "Shelf"}},
        {"method": "set_tube_rules", "params": {"material": "steel"}},
        {"method": "set_hand_names", "params": {"part": "block",
                                                "as_modelled": "LH"}},
        {"method": "delete_feature", "params": {"feature_id": 999999}}]
    err = refused(d, "batch", ["rolled back", "names and folders restored"],
                  calls=calls)
    expect(world() == before,
           f"a failed batch of project edits left the world as it was: {err}")
    expect(not d.call("ping")["dirty"],
           "and the project still reads saved after its rollback")

    # Without the failing call it is applied: the part's settings are one
    # step, the rename and the move one each on the project history.
    d.call("batch", calls=calls[:-1])
    st = d.call("get_state")
    tab = next(t for t in d.call("list_parts")["parts"]
               if t["name"] == "block")
    expect(d.call("get_units")["length"] == "in" and st["rollback"] == 0
           and tab.get("folder") == "Shelf",
           f"the batch applied its project edits: {st['rollback']} {tab}")
    for _ in range(3):
        d.call("undo")
    after = world()
    expect(after[:4] == before[:4],
           f"three undos took the batch back: {after[:4]} vs {before[:4]}")


def never_in_a_batch(d):
    """What a rollback cannot take back is refused before the batch runs.

    A batch rolls back the undo histories it marked. A call that creates or
    switches a tab leaves the marked tab's history stashed where the rollback
    does not reach it, and an edit no history records (a section cut, a
    motion pose, a git remote) has nothing to roll back: a batch that failed
    after one left it in place while saying the document was as it was. So
    each is refused before the first call runs, naming it
    (docs/scripting/rpc.md#batch).
    """
    cam = d.call("ping").get("features", {}).get("cam", True)
    d.call("set_active_part", part="rig")

    def world():
        # Every tab's revision (an assembly's occurrences included), and the
        # tabs themselves: which exist, which is active, their folders.
        return d.call("validation_revision"), d.call("list_parts")

    def refused_whole(calls, needles):
        before = world()
        err = refused(d, "batch", needles + ["unchanged"], calls=calls)
        expect(world() == before,
               f"a batch refused for {needles} changed nothing: {err}")
        return err

    never = ["add_part", "add_assembly", "create_drawing", "edit_in_context",
             "add_fastener", "add_bearing", "add_retaining_ring",
             "fit_fastener", "fit_bearing", "fit_retaining_ring",
             "remote_add", "remote_remove",
             "set_motion_pose", "set_section", "add_section",
             "update_section", "remove_section"]
    if cam:
        never.append("machine_part")
    for method in never:
        # A call that would have run first, so "unchanged" means the refusal
        # came before ANY call, not merely before this one.
        refused_whole([{"method": "add_occurrence",
                        "params": {"part": "cube"}},
                       {"method": method, "params": {}}],
                      ["batch call 2", f"'{method}'", "on its own"])

    # ---- A verb given ANOTHER tab switches to it: refused; the active one
    # stays batchable. By name and by id.
    d.call("create_drawing", name="D1")
    d1 = d.call("list_parts")["active_id"]
    d.call("create_drawing", name="D2")
    for other in ("D1", d1):
        refused_whole([{"method": "check_drawing",
                        "params": {"drawing": other, "update": False}}],
                      ["batch call 1", "'check_drawing'", "D1",
                       "not the active tab"])
    r = d.call("batch", calls=[{"method": "check_drawing",
                                "params": {"drawing": "D2",
                                           "update": False}}])
    expect("failed" not in r, f"the active drawing by name is fine: {r}")
    # A $ref is resolved when its call runs, and checked then.
    r = d.call("batch", calls=[
        {"method": "list_parts", "params": {}},
        {"method": "check_drawing", "params": {
            "drawing": {"$ref": 1, "key": "active_id"}, "update": False}}])
    expect("failed" not in r, f"a $ref to the active drawing is fine: {r}")
    if cam:
        d.call("set_active_part", part="cube")
        job = d.call("machine_part", part="cube", name="J")
        expect(d.call("list_parts")["active_id"] == job["id"],
               f"machine_part switched to its job: {job}")
        r = d.call("batch", calls=[{"method": "list_cam_setups",
                                    "params": {"job": "J"}}])
        expect("failed" not in r, f"the active job by name is fine: {r}")
        d.call("set_active_part", part="D2")
        refused_whole([{"method": "list_cam_setups",
                        "params": {"job": "J"}}],
                      ["'list_cam_setups'", "not the active tab"])

    # ---- A motion run told to leave the assembly at a pose: the pose is
    # written with no snapshot. Without one the run is made on a copy.
    for key, value in (("leave_at", "last"), ("leave_at_deg", 30.0),
                       ("leave_at_mm", 5.0)):
        refused_whole([{"method": "run_motion_study",
                        "params": {"study": 1, key: value}}],
                      ["'run_motion_study'", key])

    # ---- A component claimed or updated on another part's tab ------------
    d.call("set_active_part", part="rig")
    cube = next(t for t in d.call("list_parts")["parts"]
                if t["name"] == "cube")
    refused_whole([{"method": "claim_component", "params": {
        "part_id": cube["id"], "namespace": "n", "key": "k",
        "fingerprint": "f", "expected_revision": {}}}],
        ["'claim_component'", "not the active tab"])
    refused_whole([{"method": "update_component", "params": {
        "part_id": cube["id"], "source_part_id": 1, "fingerprint": "f",
        "expected_revision": {}, "source_revision": {}, "apply": True}}],
        ["'update_component'", "not the active tab"])
    # Without `apply` it is a preview, which switches nothing: whatever it
    # says, it is not the batch's refusal.
    try:
        d.call("batch", calls=[{"method": "update_component", "params": {
            "part_id": cube["id"], "source_part_id": 1, "fingerprint": "f",
            "expected_revision": {}, "source_revision": {}}}])
    except RuntimeError as e:
        expect("not the active tab" not in str(e),
               f"a preview is not refused for its tab: {e}")

    # ---- A part-scope rename_variable: the requirements it rewrites are
    # not on the part's stack. Refused when the scope is stated, and when it
    # is only known once an earlier call of the batch has run.
    d.call("set_active_part", part="cube")
    d.call("set_variable", name="w", expression="3", scope="part")
    refused_whole([{"method": "rename_variable",
                    "params": {"name": "w", "new_name": "w2",
                               "scope": "part"}}],
                  ["'rename_variable'", "part"])
    refused_whole([{"method": "rename_variable",
                    "params": {"name": "w", "new_name": "w2"}}],
                  ["'rename_variable'", "part"])
    names = {v["name"] for v in d.call("list_variables")["variables"]}
    err = refused(d, "batch", ["rename_variable", "rolled back"], calls=[
        {"method": "set_variable",
         "params": {"name": "late", "expression": "1", "scope": "part"}},
        {"method": "rename_variable",
         "params": {"name": "late", "new_name": "late2"}}])
    expect({v["name"] for v in d.call("list_variables")["variables"]}
           == names, f"and the batch is rolled back whole: {err}")
    # The project scope's rename is on the project history: batchable.
    d.call("set_variable", name="pv", expression="2")
    r = d.call("batch", calls=[{"method": "rename_variable",
                                "params": {"name": "pv", "new_name": "pv2",
                                           "scope": "project"}}])
    expect("failed" not in r, f"a project rename runs in a batch: {r}")


def main():
    binary = sys.argv[1]
    env = dict(os.environ)
    env.pop("DISPLAY", None)
    env.pop("WAYLAND_DISPLAY", None)
    tmp = tempfile.mkdtemp(prefix="designer_batch_")
    env["XDG_STATE_HOME"] = tmp
    env["XDG_CONFIG_HOME"] = os.path.join(tmp, "config")
    app = launch_app(binary, env=env)
    try:
        d = Client.wait_for(app.port)
        expect(d.call("ping")["ok"], "ping")
        d.call("new_project")
        first_part = d.call("list_parts")["parts"][0]["name"]

        # ---- 40 features, ONE regeneration ------------------------------
        # Sketches are self-contained (each carries its own entities) so the
        # extrudes can name them by the id the previous call returned — which
        # a batch cannot do. So this batch is 40 sketches: what it measures
        # is the regeneration count, not the dependency style.
        calls = [{"method": "add_feature", "params": {"feature": {
            "type": "Sketch", "name": f"S{i}", "plane": plane(),
            "entities": [{"type": "circle", "center": [3.0 * i, 0],
                          "radius": 1.0}]}}} for i in range(40)]
        t0 = time.time()
        r = d.call("batch", calls=calls)
        elapsed = time.time() - t0
        expect(r["calls"] == 40, f"40 calls: {r}")
        expect(len(r["results"]) == 40, f"40 results: {len(r['results'])}")
        expect(r["regenerations"] == 1,
               f"ONE regeneration for the batch, not {r['regenerations']}")
        expect("failed" not in r, f"nothing failed: {r.get('failed')}")
        expect(r["regen"]["ok"], f"the batch's own regen summary: {r['regen']}")
        # The per-call regen/digest are stripped: geometry is answered once.
        first = r["results"][0]["result"]
        expect("regen" not in first and "digest" not in first,
               f"per-call regen/digest stripped: {first}")
        expect("id" in first, f"but the identity it created survives: {first}")
        expect(all(e["id"] == e["result"]["id"] for e in r["results"]),
               "and each call's created id is at the top of its entry, as "
               "the call alone answers it")
        print(f"  40 features in one batch: {elapsed:.2f}s, "
              f"{r['regenerations']} regeneration")

        state = d.call("get_state")
        expect(len(state["features"]) == 40,
               f"40 features landed: {len(state['features'])}")

        # ---- ONE undo step takes the whole batch back -------------------
        d.call("undo")
        after = d.call("get_state")
        expect(len(after["features"]) == 0,
               f"one undo removed all 40, leaving {len(after['features'])}")
        d.call("redo")
        expect(len(d.call("get_state")["features"]) == 40,
               "redo puts all 40 back")
        # Clean slate for the rollback case.
        d.call("undo")
        expect(len(d.call("get_state")["features"]) == 0, "back to empty")

        # ---- A failed call rolls the WHOLE batch back -------------------
        box(d, (0, 0, 0), (10, 10, 10), "Anchor")
        before = d.call("get_state")["features"]
        err = refused(d, "batch",
                      ["call 3", "rolled back", "as it was before the batch",
                       "did not run"],
                      calls=[
                          {"method": "add_feature", "params": {"feature": {
                              "type": "Sketch", "name": "Keep1",
                              "plane": plane(),
                              "entities": [{"type": "circle",
                                            "center": [0, 0],
                                            "radius": 1.0}]}}},
                          {"method": "add_feature", "params": {"feature": {
                              "type": "Sketch", "name": "Keep2",
                              "plane": plane(),
                              "entities": [{"type": "circle",
                                            "center": [5, 0],
                                            "radius": 1.0}]}}},
                          {"method": "add_feature", "params": {"feature": {
                              "type": "Nonsense", "name": "Boom"}}},
                          {"method": "add_feature", "params": {"feature": {
                              "type": "Sketch", "name": "Never",
                              "plane": plane(), "entities": []}}}])
        print(f"  rollback says: {err[:120]}...")
        now = d.call("get_state")["features"]
        expect(len(now) == len(before),
               f"the two that succeeded were rolled back too: "
               f"{[f['name'] for f in now]}")
        expect(all(f["name"] != "Keep1" for f in now),
               "nothing from the failed batch survives")

        # A typo'd KEY is refused before ANY call runs: every call's keys are
        # checked against its row up front, so nothing is applied to roll
        # back (docs/scripting/rpc.md#a-refused-call-changes-nothing).
        refused(d, "batch", ["batch call 2", "unknown parameter 'wibble'",
                             "unchanged"], calls=[
            {"method": "add_feature", "params": {"feature": {
                "type": "Sketch", "name": "T1", "plane": plane(),
                "entities": []}}},
            {"method": "add_feature", "params": {
                "feature": {"type": "Box", "name": "T2", "on": "Top",
                            "width": 1, "depth": 1, "height": 1},
                "wibble": 3}}])
        expect(len(d.call("get_state")["features"]) == len(before),
               "a rejected key leaves the document as it was")

        # ---- stop_on_error false runs on and reports each error ---------
        r = d.call("batch", stop_on_error=False, calls=[
            {"method": "add_feature", "params": {"feature": {
                "type": "Sketch", "name": "Good1", "plane": plane(),
                "entities": [{"type": "circle", "center": [0, 0],
                              "radius": 1.0}]}}},
            {"method": "add_feature", "params": {"feature": {
                "type": "Nonsense", "name": "Bad"}}},
            {"method": "add_feature", "params": {"feature": {
                "type": "Sketch", "name": "Good2", "plane": plane(),
                "entities": [{"type": "circle", "center": [9, 0],
                              "radius": 1.0}]}}}])
        expect(len(r["failed"]) == 1 and r["failed"][0]["call"] == 2,
               f"the one failure is reported in place: {r.get('failed')}")
        names = [f["name"] for f in d.call("get_state")["features"]]
        expect("Good1" in names and "Good2" in names,
               f"the good ones stayed: {names}")
        d.call("undo")

        # ---- A feature that fails to BUILD is not a failed call ---------
        # It is reported in the final regen, exactly as it would be alone.
        r = d.call("batch", calls=[
            {"method": "add_feature", "params": {"feature": {
                "type": "Sketch", "name": "Empty", "plane": plane(),
                "entities": []}}},
            {"method": "add_feature", "params": {"feature": {
                "type": "Extrude", "name": "Nothing", "sketch_id": 999999,
                "distance": 5.0, "mode": "new_body"}}}])
        expect("failed" not in r, f"no CALL failed: {r.get('failed')}")
        expect(not r["regen"]["ok"] and r["regen"]["failed"],
               f"but the batch's own regen says the feature is broken: "
               f"{r['regen']}")
        expect("Nothing" in str(r["regen"]["failed"]),
               f"and names it: {r['regen']['failed']}")
        d.call("undo")

        # ---- Refusals: nesting, and what a rollback cannot take back ----
        refused(d, "batch", ["does not nest"], calls=[
            {"method": "batch", "params": {"calls": []}}])
        refused(d, "batch", ["save_project", "outside", "unchanged"], calls=[
            {"method": "save_project",
             "params": {"path": os.path.join(tmp, "x.lob")}}])
        refused(d, "batch", ["export_step", "reaches outside"], calls=[
            {"method": "export_step",
             "params": {"path": os.path.join(tmp, "x.step")}}])
        refused(d, "batch", ["screenshot"], calls=[
            {"method": "screenshot",
             "params": {"path": os.path.join(tmp, "x.png")}}])
        # Every call that writes a file, the BOM, a motion run's GLB, a
        # topology's STL, G-code and a geometry diff among them: refused
        # before anything runs, and no file is left.
        for method, params, needle in [
                ("export_bom", {"path": "x.csv"}, "reaches outside"),
                ("export_motion", {"study": 1, "path": "x.glb"},
                 "reaches outside"),
                ("export_topo_stl", {"study": 1, "path": "x.stl"},
                 "reaches outside"),
                ("compare_geometry", {"golden_path": "g.brep",
                                      "missing_path": "x.brep"},
                 "missing_path")] + ([
                ("cam_post", {"setup": 1, "path": "x.nc"},
                 "reaches outside")]
                if d.call("ping").get("features", {}).get("cam", True)
                else []):
            out = {k: (os.path.join(tmp, v) if k.endswith("path") else v)
                   for k, v in params.items()}
            refused(d, "batch", [method, needle], calls=[
                {"method": method, "params": out}])
            expect(not os.path.exists(out.get("path",
                                              out.get("missing_path"))),
                   f"a refused batch's {method} wrote no file")
        refused(d, "batch", ["no method", "describe"], calls=[
            {"method": "wibble", "params": {}}])
        refused(d, "batch", ["empty"], calls=[])
        refused(d, "batch", ["array"], calls={"method": "ping"})
        # Every refusal above happened BEFORE anything ran.
        expect(len(d.call("get_state")["features"]) == len(before),
               "a refused batch changed nothing")

        # ---- $ref: the sketch and the extrude that names it -------------
        # Without a backward reference a batch could not express the API's
        # commonest pair, which would have limited the whole verb to calls
        # that happen not to depend on each other.
        # In its own part, so the volume below is about these six holes and
        # nothing else the script has left lying around.
        d.call("add_part", name="drill")
        box(d, (-30, -15, 0), (60, 30, 8), "Slab")
        holes = []
        for i in range(6):
            holes.append({"method": "add_feature", "params": {"feature": {
                "type": "Sketch", "name": f"H{i}", "plane": plane(z=8.0),
                "entities": [{"type": "circle", "center": [8.0 * i - 20.0, 0],
                              "radius": 2.0}]}}})
            holes.append({"method": "add_feature", "params": {"feature": {
                "type": "Extrude", "name": f"Cut{i}",
                "sketch_id": {"$ref": len(holes)},
                "distance": 12.0, "mode": "cut", "reversed": True}}})
        r = d.call("batch", calls=holes)
        expect(r["regen"]["ok"], f"the referenced batch built: {r['regen']}")
        expect(r["regenerations"] == 1,
               f"still ONE regeneration: {r['regenerations']}")
        vol = d.call("mass_properties")["total"]["volume_mm3"]
        drilled = 60 * 30 * 8 - 6 * 3.14159265 * 4.0 * 8
        expect(abs(vol - drilled) < 1.0,
               f"six holes were actually drilled: {vol:.1f} vs {drilled:.1f}")
        d.call("undo")  # the whole drilling batch, one step
        expect(abs(d.call("mass_properties")["total"]["volume_mm3"] - 60 * 30 * 8)
               < 1e-6, "one undo took all twelve features back")

        # A $ref that points forward, at a failed call, or at a missing field
        # is refused naming what it could have had.
        refused(d, "batch", ["points BACKWARD", "call 2"], calls=[
            {"method": "add_feature", "params": {"feature": {
                "type": "Extrude", "name": "Early",
                "sketch_id": {"$ref": 2}, "distance": 1.0,
                "mode": "new_body"}}},
            {"method": "add_feature", "params": {"feature": {
                "type": "Sketch", "name": "Late", "plane": plane(),
                "entities": []}}}])
        refused(d, "batch", ["returned no 'wibble'", "it returned"], calls=[
            {"method": "add_feature", "params": {"feature": {
                "type": "Sketch", "name": "R1", "plane": plane(),
                "entities": []}}},
            {"method": "add_feature", "params": {"feature": {
                "type": "Extrude", "name": "R2",
                "sketch_id": {"$ref": 1, "key": "wibble"},
                "distance": 1.0, "mode": "new_body"}}}])
        # The slab alone: its Sketch and its Extrude.
        expect(len(d.call("get_state")["features"]) == 2,
               "and a refused $ref leaves nothing behind")
        d.call("set_active_part", part=first_part)

        # ---- A Fillet selecting its edges by query, in the batch -------
        # The query reads the bodies when the Fillet is ADDED, so it flushes
        # the pending regeneration first, as a query call does
        # (docs/modeling/README.md#selecting-by-query).
        def holed_plate(count):
            return [
                {"method": "add_feature", "params": {"feature": {
                    "type": "Sketch", "name": "Holed", "plane": plane(),
                    "entities": [{"type": "rect", "c1": [100, -15],
                                  "c2": [140, 15]}] + [
                        {"type": "circle", "center": [x, y], "radius": 2}
                        for x in (108, 132) for y in (-8, 8)]}}},
                {"method": "add_feature", "params": {"feature": {
                    "type": "Extrude", "name": "HoledPlate",
                    "sketch_id": {"$ref": 1}, "distance": 5,
                    "mode": "new_body"}}},
                {"method": "add_feature", "params": {"feature": {
                    "type": "Fillet", "name": "Rims", "radius": 0.5,
                    "edges": {"made_by": {"$ref": 2}, "circular": True,
                              "expected_count": count}}}}]

        r = d.call("batch", calls=holed_plate(8))
        expect("failed" not in r and r["regen"]["ok"],
               f"a sketch, an extrude and a Fillet by query build: {r}")
        resolved = r["results"][2]["result"]["resolved"]
        expect(resolved["count"] == 8 and len(resolved["elements"]) == 8,
               f"the Fillet says the eight rims it chose: {resolved}")
        # One: the flush the Fillet forced. Deferred behind the batch, its
        # query would have found no plate and been refused; the Fillet,
        # not deferrable once it reads geometry, builds at once.
        expect(r["regenerations"] == 1,
               f"the query flushed the extrude before it: "
               f"{r['regenerations']}")
        stored = next(f for f in d.call("get_state")["features"]
                      if f["name"] == "Rims")
        expect(isinstance(stored["edges"], list) and len(stored["edges"]) == 8,
               f"the stored Fillet names eight edges: {stored['edges']}")
        d.call("undo")
        expect(len(d.call("get_state")["features"]) == len(before),
               "and it undoes as one step")
        # A count the query does not meet fails its call: the batch rolls
        # back, the sketch and the extrude with it.
        err = refused(d, "batch", ["expected_count is 4", "rolled back"],
                      calls=holed_plate(4))
        print(f"  a query's count missed in a batch: {err[:120]}...")
        expect(len(d.call("get_state")["features"]) == len(before),
               "nothing of that batch is left")

        # ---- A query inside a batch sees CURRENT geometry ---------------
        # The deferral is not allowed to answer from stale bodies: a
        # non-deferrable call flushes the pending regeneration first.
        r = d.call("batch", calls=[
            {"method": "add_feature", "params": {"feature": {
                "type": "Box", "name": "Slab", "on": "Top",
                "centered": False, "offset": [50, 0],
                "width": 4, "depth": 4, "height": 4}}},
            {"method": "mass_properties", "params": {}},
            {"method": "add_feature", "params": {"feature": {
                "type": "Box", "name": "Slab2", "on": "Top",
                "centered": False, "offset": [70, 0],
                "width": 2, "depth": 2, "height": 2}}}])
        vol = r["results"][1]["result"]["total"]["volume_mm3"]
        expect(abs(vol - (1000.0 + 64.0)) < 1e-6,
               f"the query saw the box the same batch had just added, and "
               f"NOT the one added after it: {vol}")
        # Two: the flush the query forced, and the batch's own at the end.
        # The count is reported so an agent can see what its ordering cost.
        expect(r["regenerations"] == 2,
               f"a query mid-batch costs a regeneration, reported: "
               f"{r['regenerations']}")
        d.call("undo")
        expect(len(d.call("get_state")["features"]) == len(before),
               "and that batch undoes as one step too")

        # ---- A rollback takes back the PROJECT scope too ---------------
        # A project variable or table lives outside the part's command
        # stack, on the cross-tab project history. A refused batch used to
        # leave one it had set in place while its reply said nothing had
        # changed (docs/scripting/rpc.md#a-refused-call-changes-nothing).
        def project_scope():
            return ({v["name"]: v["expression"]
                     for v in d.call("list_variables")["variables"]
                     if v["scope"] == "project"},
                    [t["name"] for t in d.call("list_tables")["tables"]])

        d.call("set_variable", name="keep", expression="1")
        d.call("set_variable", name="later", expression="7")
        d.call("undo")  # `later` waits on redo
        d.call("save_project", path=os.path.join(tmp, "vars.lob"))
        scope_before = project_scope()
        # ...and an edit that names ANOTHER part lands on that tab's own
        # stashed stack, which the rollback has to reach as well.
        print_before = d.call("get_print_settings", part="drill")["part"]
        err = refused(d, "batch", ["rolled back", "project variables"],
                      calls=[
            {"method": "set_variable",
             "params": {"name": "leak", "expression": "5"}},
            {"method": "add_feature", "params": {"feature": {
                "type": "Sketch", "name": "Interleaved", "plane": plane(),
                "entities": [{"type": "circle", "center": [0, 0],
                              "radius": 1.0}]}}},
            {"method": "set_variable",
             "params": {"name": "keep", "expression": "2"}},
            {"method": "set_print_settings",
             "params": {"part": "drill", "walls": 9}},
            {"method": "set_table", "params": {
                "name": "sizes", "columns": ["d"],
                "rows": [{"key": 1, "values": [3]}]}},
            {"method": "delete_feature", "params": {"feature_id": 999999}}])
        print(f"  project rollback says: {err[:160]}...")
        expect(project_scope() == scope_before,
               f"the project's variables and tables are as they were: "
               f"{project_scope()} vs {scope_before}")
        expect(d.call("get_print_settings", part="drill")["part"]
               == print_before,
               f"the other part's slicer settings are as they were: "
               f"{d.call('get_print_settings', part='drill')['part']}")
        expect(all(f["name"] != "Interleaved"
                   for f in d.call("get_state")["features"]),
               "the part edit between them went too")
        expect(not d.call("ping")["dirty"],
               "a saved project reads saved after the rollback")
        # The history is as it was: the redo the batch's first edit cleared
        # is back -- the part's (the Slab batch undone above, which global
        # redo takes first, its stamp the older) and the project's -- and
        # the rollback left no undo step of its own behind.
        d.call("redo")
        names = [f["name"] for f in d.call("get_state")["features"]]
        expect("Slab" in names and "Slab2" in names
               and "later" not in project_scope()[0],
               f"redo still restores the Slab batch first: {names} "
               f"{project_scope()}")
        d.call("redo")
        expect(project_scope()[0].get("later") == "7",
               f"and then `later`: {project_scope()}")
        d.call("undo")
        d.call("undo")
        expect("keep" not in project_scope()[0],
               f"the next undo is `keep`'s own, not a stray step left by "
               f"the rollback: {project_scope()}")

        # ---- An assembly batch is one snapshot -------------------------
        d.call("add_part", name="cube")
        box(d, (0, 0, 0), (5, 5, 5), "C")
        d.call("add_assembly", name="rig")
        r = d.call("batch", calls=[
            {"method": "add_occurrence", "params": {"part": "cube",
                                                    "fixed": True}},
            {"method": "add_occurrence", "params": {
                "part": "cube", "transform": {"position": [20, 0, 0],
                                              "orientation": [0, 0, 0, 1]}}},
            {"method": "add_occurrence", "params": {
                "part": "cube", "transform": {"position": [40, 0, 0],
                                              "orientation": [0, 0, 0, 1]}}}])
        expect(len(r["results"]) == 3, f"three placed: {r}")
        expect(len(d.call("list_occurrences")["occurrences"]) == 3,
               "three occurrences")
        d.call("undo")
        expect(len(d.call("list_occurrences")["occurrences"]) == 0,
               "one undo took all three back")

        # A failed assembly batch restores the assembly.
        d.call("add_occurrence", part="cube", fixed=True)
        refused(d, "batch", ["rolled back", "assembly restored"], calls=[
            {"method": "add_occurrence", "params": {"part": "cube"}},
            {"method": "add_occurrence", "params": {"part": "no-such-part"}}])
        expect(len(d.call("list_occurrences")["occurrences"]) == 1,
               "the assembly is as it was before the batch")

        project_edits_in_a_batch(d, tmp)
        never_in_a_batch(d)
        folded_warnings(d)
        expectations(d)
        rollback_on(d, tmp)
        print("batch_smoke: ok")
    finally:
        app.terminate()
        try:
            app.wait(timeout=10)
        except Exception:
            app.kill()
    return 0


if __name__ == "__main__":
    sys.exit(main())
