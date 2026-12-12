#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""A part placed by its holes over the RPC, headless
(docs/assemblies/README.md#pattern-mates): a tab and a panel, the panel
carrying a copy of the tab's pattern. add_mate {patterns} refuses what it
lists (each refusal leaving list_mates as it was) and then places the panel
with every hole of it on its hole of the tab, measured in list_patterns; a
project variable moving a hole in the tab answers `links_updated` and leaves
the panel where it is; the tab's pattern origin moved (a get_state row sent
back unedited but for origin_mm) moves the panel; undo puts it back; a copy
that does not follow leaves the mate saying the holes do not line up, in the
moving call's own `regen` and the solve's answer, until update_derived; a
single hole, and two layouts 1.2 mm apart, are refused; fit_fastener
{pattern} refuses what it lists, then fills every hole with hardware only
(no Bolted mate, `located_by` the pattern mate), the screws following a
moved hole and riding with the panel when the tab's pattern origin moves,
check_fasteners clean throughout; the project round-trips through disk.
"""
import math
import os
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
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
        expect(needle in str(e), f"{method} refused, but not naming "
               f"'{needle}': {e}")
        return
    raise AssertionError(f"{method} was accepted: {kw}")


def part_id(d, name):
    return next(p["id"] for p in d.call("list_parts")["parts"]
                if p["name"] == name)


def face(d, part, normal):
    q = d.call("query_geometry", part=part, element_type="face",
               geometry_type="plane", normal=list(normal), angle_tol_deg=1.0)
    f = q["matches"][0]
    return {"feature_id": f["created_by"], "element": f["element"]}


def row(d, fid):
    return next(f for f in d.call("get_state")["features"] if f["id"] == fid)


def close(a, b, tol=1e-6):
    return all(abs(x - y) < tol for x, y in zip(a, b))


def placed_holes(d, occurrence, feature):
    """{hole id: position} of pattern `feature` placed on `occurrence`."""
    rows = [r for r in d.call("list_patterns",
                              occurrences=[occurrence])["patterns"]
            if r["feature"] == feature]
    expect(len(rows) == 1, rows)
    return {h["id"]: h["position"] for h in rows[0]["holes"]}


def holes_meet(d, tab_occ, panel_occ, pats, tol=1e-6):
    a = placed_holes(d, tab_occ, pats[0])
    b = placed_holes(d, panel_occ, pats[1])
    expect(a.keys() == b.keys(), (a, b))
    for k in a:
        expect(close(a[k], b[k], tol), f"hole {k}: {a[k]} vs {b[k]}")


def position(d, occ):
    o = next(o for o in d.call("list_occurrences")["occurrences"]
             if o["id"] == occ)
    return o["transform"]["position"]


def main():
    binary = sys.argv[1]
    env = dict(os.environ)
    env.pop("DISPLAY", None)
    tmp = tempfile.mkdtemp(prefix="designer_joint_pattern_")
    env["XDG_STATE_HOME"] = tmp
    env["XDG_CONFIG_HOME"] = os.path.join(tmp, "config")
    app = launch_app(binary, env=env)
    try:
        d = Client.wait_for(app.port)
        d.call("new_project")
        d.call("set_variable", name="hole_u", expression="12")
        d.call("add_part", name="tab")
        tab = part_id(d, "tab")
        box(d, (-30, -20, 0), (60, 40, 6), "Tab")
        pat = d.call("add_feature", feature={
            "type": "HolePattern", "name": "Tab holes",
            "anchor": {"face": face(d, "tab", (0, 0, 1))},
            "origin_mm": [5, -2], "rotation_deg": 30,
            "points_mm": [[-12, 4], [12, 4], [0, -9]],
            "points_mm_expr": [["", ""], ["hole_u", ""], ["", ""]],
            "thread": "M5"})["id"]
        d.call("add_feature", feature={
            "type": "Hole", "name": "Tab bores", "pattern": pat,
            "fit": {"kind": "normal"}, "through": True})
        one = d.call("add_feature", feature={
            "type": "HolePattern", "name": "One hole",
            "anchor": {"face": face(d, "tab", (0, 0, 1))},
            "points_mm": [[20, 10]]})["id"]

        # The read-modify-write of a pattern's row: holes and joint_frame
        # sent back unchanged are ignored, changed are refused.
        t = row(d, pat)
        r = d.call("modify_feature", feature_id=pat, feature=t)
        expect(r["regen"]["ok"], r)
        bad = dict(t)
        bad["holes"] = [dict(h) for h in t["holes"]]
        bad["holes"][0]["position"] = [0, 0, 0]
        refused(d, "modify_feature", "`holes` is what get_state reports",
                feature_id=pat, feature=bad)
        refused(d, "add_feature", "a new feature has nothing to report",
                feature={k: v for k, v in t.items() if k != "id"})

        d.call("add_part", name="panel")
        box(d, (-40, -30, 0), (80, 60, 2), "Panel")
        bottom = face(d, "panel", (0, 0, -1))
        copy = d.call("add_feature", feature={
            "type": "HolePattern", "name": "Panel holes",
            "anchor": {"face": bottom}, "origin_mm": [-7, 4],
            "rotation_deg": 70, "source": {"part": tab, "pattern": pat}})["id"]
        d.call("add_feature", feature={
            "type": "Hole", "name": "Panel bores", "pattern": copy,
            "fit": {"kind": "normal"}, "through": True})
        lone = d.call("add_feature", feature={
            "type": "HolePattern", "name": "Lone copy",
            "anchor": {"face": bottom}, "origin_mm": [20, 0],
            "rotation_deg": 0, "source": {"part": tab, "pattern": one}})["id"]
        # A pattern drawn to match, not linked, one hole 1.2 mm out.
        drawn = d.call("add_feature", feature={
            "type": "HolePattern", "name": "Drawn",
            "anchor": {"face": bottom},
            "points_mm": [[-12, -4], [13.2, -4], [0, 9]]})["id"]

        d.call("add_assembly", name="joint")
        q = [0.2, -0.1, 0.4, math.sqrt(1 - 0.04 - 0.01 - 0.16)]
        tab_occ = d.call("add_occurrence", part="tab", fixed=True, transform={
            "position": [10, -40, 30], "orientation": q})["id"]
        panel_occ = d.call("add_occurrence", part="panel", transform={
            "position": [300, 0, 0], "orientation": [0, 0, 0, 1]})["id"]
        pair = {"a": {"occurrence": tab_occ, "pattern": pat},
                "b": {"occurrence": "panel", "pattern": "Panel holes"}}

        # Refusals, each before anything is made.
        for kw, needle in [
                ({"rotation_deg": 90}, "`rotation_deg` is not taken"),
                ({"dx": 1}, "`dx` is not taken"),
                ({"derive": "pose"}, "`derive` is not taken"),
                ({"flipped": False}, "`flipped` is not taken"),
                ({"type": "revolute"}, "a pattern mate is fastened"),
                ({"a": {"occurrence": 1, "origin": True}},
                 "`a` is not taken"),
                ({"joint": {"kind": "weld"}}, "`joint` or `patterns`")]:
            refused(d, "add_mate", needle, patterns=[pair], **kw)
        refused(d, "add_mate", "there: ", patterns=[{
            "a": pair["a"], "b": {"occurrence": panel_occ, "pattern": 999}}])
        refused(d, "add_mate", "unknown key 'face'", patterns=[{
            "a": pair["a"], "b": {**pair["b"], "face": bottom}}])
        refused(d, "add_mate", "add_mate {patterns",
                a={"occurrence": tab_occ, "pattern": pat},
                b={"occurrence": panel_occ, "pattern": copy})
        refused(d, "add_mate", "one hole in all", patterns=[{
            "a": {"occurrence": tab_occ, "pattern": one},
            "b": {"occurrence": panel_occ, "pattern": lone}}])
        refused(d, "add_mate", "hole 1 is 1.20 mm off", patterns=[{
            "a": pair["a"], "b": {"occurrence": panel_occ,
                                  "pattern": drawn}}])
        expect(d.call("list_mates")["mates"] == [], "a refusal made a mate")

        r = d.call("add_mate", patterns=[pair])
        expect(r["patterns"] == [{"id": r["id"], "holes": 3}], r)
        expect(r["errored_mates"] == 0 and "error" not in r, r)
        mate = r["id"]
        m = d.call("list_mates")["mates"][0]
        expect(m["a"]["anchor"] == {"pattern": pat}
               and m["b"]["anchor"] == {"pattern": copy}, m)
        expect(m["holes"] == 3 and m["type"] == "fastened" and m["flipped"]
               and "misaligned_mm" not in m, m)
        holes_meet(d, tab_occ, panel_occ, (pat, copy))

        rows = d.call("list_patterns")["patterns"]
        tab_row = next(x for x in rows
                       if x["feature"] == pat and x["occurrence"] == tab_occ)
        panel_row = next(x for x in rows if x["feature"] == copy
                         and x["occurrence"] == panel_occ)
        expect(tab_row["mate"] == mate and panel_row["mate"] == mate, rows)
        expect(tab_row["thread"] == "M5" and len(tab_row["holes"]) == 3,
               tab_row)
        expect({"part": part_id(d, "panel"), "part_name": "panel",
                "pattern": copy, "name": "Panel holes"}
               in tab_row["copies"], tab_row)
        expect(panel_row["source"]["pattern"] == pat
               and panel_row["source"]["name"] == "Tab holes", panel_row)
        expect(not any(h["fastener"] for h in tab_row["holes"]), tab_row)
        expect(abs(sum(a * b for a, b in zip(tab_row["axis"],
                                             panel_row["axis"])) + 1) < 1e-9,
               "the two joint frames face each other")
        at = position(d, panel_occ)

        # A hole moved by a project variable: the set_variable answer takes
        # the copy, and the panel does not move -- its hole moved in it.
        r = d.call("set_variable", name="hole_u", expression="15")
        took = r.get("links_updated", [])
        expect([u["part"] for u in took] == ["panel"]
               and took[0]["features"] == [copy], r)
        expect(r.get("regen", {}).get("ok", True), r)
        expect(close(position(d, panel_occ), at), "the panel moved")
        holes_meet(d, tab_occ, panel_occ, (pat, copy))

        # The tab's pattern origin moved 4 mm, through a get_state row sent
        # back: the panel's occurrence moves by that much.
        d.call("set_active_part", part="tab")
        t = row(d, pat)
        t["origin_mm"] = [9, -2]
        d.call("modify_feature", feature_id=pat, feature=t)
        d.call("set_active_part", part="joint")
        moved = position(d, panel_occ)
        expect(abs(math.dist(moved, at) - 4) < 1e-6, (at, moved))
        holes_meet(d, tab_occ, panel_occ, (pat, copy))
        # Undo, on the tab, puts it back.
        d.call("set_active_part", part="tab")
        d.call("undo")
        d.call("set_active_part", part="joint")
        expect(close(position(d, panel_occ), at), "undo left the panel moved")

        # Follow off: the hole moves 1.2 mm and the copy stays behind. The
        # moving call names the mate, as does the solve; the panel stays.
        d.call("set_active_part", part="panel")
        d.call("set_derived_follow", feature_id=copy, follow=False)
        d.call("set_active_part", part="joint")
        r = d.call("set_variable", name="hole_u", expression="16.2")
        regen = r.get("regen", {})
        expect(regen.get("ok") is False, r)
        named = [f for a in regen.get("assemblies", [])
                 for f in a["failed"] if f["id"] == mate]
        expect(named and "holes do not line up: hole 1 is 1.20 mm off"
               in named[0]["error"], regen)
        s = d.call("solve_assembly")
        sm = next(x for x in s["mates"] if x["id"] == mate)
        expect(sm["status"] == "error" and "is behind" in sm["error"], sm)
        m = d.call("list_mates")["mates"][0]
        expect(abs(m["misaligned_mm"] - 1.2) < 1e-9, m)
        expect(close(position(d, panel_occ), at), "the placement moved")
        d.call("set_active_part", part="panel")
        d.call("update_derived", feature_id=copy)
        d.call("set_active_part", part="joint")
        s = d.call("solve_assembly")
        expect(s["errored_mates"] == 0, s)
        holes_meet(d, tab_occ, panel_occ, (pat, copy))

        # Fasteners in the pattern (fit_fastener {pattern}): refusals that
        # change nothing, then every hole filled, the hardware only.
        count = len(d.call("list_occurrences")["occurrences"])
        fill = {"occurrence": panel_occ, "feature_id": copy}
        refused(d, "fit_fastener", "exactly one", pattern=fill,
                rim={"feature_id": 1, "element": "x"})
        refused(d, "fit_fastener", "far end", pattern=fill,
                far_end={"feature_id": 1, "element": "x"})
        refused(d, "fit_fastener", "a joint for M5, not M6", pattern=fill,
                size="M6")
        refused(d, "fit_fastener", "has no key 'pattern'",
                pattern={**fill, "pattern": copy})
        refused(d, "fit_fastener", "'tab/One hole' has no Hole",
                pattern={"occurrence": tab_occ, "feature_id": one})
        refused(d, "fit_fastener", "its patterns: ",
                pattern={"occurrence": panel_occ, "feature_id": 9999})
        expect(len(d.call("list_occurrences")["occurrences"]) == count,
               "a refused fit placed something")
        dry = d.call("fit_fastener", pattern=fill, dry_run=True)
        expect(len(dry["fits"]) == 3 and dry["located_by"] == mate
               and dry["pattern"] == "panel/Panel holes", dry)
        expect(len(d.call("list_occurrences")["occurrences"]) == count,
               "a dry run placed something")
        r = d.call("fit_fastener", pattern=fill, nut="iso4032",
                   name="Panel screw")
        expect(r["located_by"] == mate and len(r["fits"]) == 3, r)
        for f in r["fits"]:
            expect(f["mates"] == [] and f["located_by"] == mate
                   and f["size"] == "M5" and "panel 2, tab 6, nut" in
                   f["summary"] and len(f["placed"]) == 2, f)
        names = {o["name"] for o in d.call("list_occurrences")["occurrences"]}
        expect({"Panel screw 0", "Panel screw 1", "Panel screw 2"} <= names,
               names)
        expect(len(d.call("list_mates")["mates"]) == 1,
               "a pattern-located joint got a Bolted mate")
        expect(all(h["fastener"] for h in
                   next(x for x in d.call("list_patterns")["patterns"]
                        if x["feature"] == copy)["holes"]), "a hole is empty")
        c = d.call("check_fasteners")
        expect(c["ok"] and c["examined"] == 3, c)
        refused(d, "fit_fastener", "already has a fastener", pattern=fill)

        # A hole moved by the variable (the copy following again): the
        # screw in it follows, and the check stays clean.
        d.call("set_active_part", part="panel")
        d.call("set_derived_follow", feature_id=copy, follow=True)
        d.call("set_active_part", part="joint")
        screw0 = next(o["id"] for o in d.call("list_occurrences")
                      ["occurrences"] if o["name"] == "Panel screw 1")
        before = position(d, screw0)
        d.call("set_variable", name="hole_u", expression="17")
        expect(abs(math.dist(position(d, screw0), before) - 0.8) < 1e-6,
               (before, position(d, screw0)))
        c = d.call("check_fasteners")
        expect(c["ok"] and c["examined"] == 3, c)
        # The tab's pattern origin moved: the panel and its screws ride.
        at = position(d, panel_occ)
        before = position(d, screw0)
        d.call("set_active_part", part="tab")
        t = row(d, pat)
        t["origin_mm"] = [9, -2]
        d.call("modify_feature", feature_id=pat, feature=t)
        d.call("set_active_part", part="joint")
        moved = [a - b for a, b in zip(position(d, panel_occ), at)]
        rode = [a - b for a, b in zip(position(d, screw0), before)]
        expect(abs(math.hypot(*moved) - 4) < 1e-6 and close(moved, rode),
               (moved, rode))
        c = d.call("check_fasteners")
        expect(c["ok"] and c["examined"] == 3, c)

        # Through disk.
        path = os.path.join(tmp, "joint.lob")
        d.call("save_project", path=path)
        d.call("new_project")
        d.call("open_project", path=path)
        d.call("set_active_part", part="joint")
        m = d.call("list_mates")["mates"][0]
        expect(m["a"]["anchor"] == {"pattern": pat} and m["holes"] == 3
               and m["status"] == "satisfied", m)
        holes_meet(d, tab_occ, panel_occ, (pat, copy))
        c = d.call("check_fasteners")
        expect(c["ok"] and c["examined"] == 3, c)
    finally:
        app.terminate()


if __name__ == "__main__":
    main()
