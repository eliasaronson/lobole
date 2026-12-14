#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Headless smoke for ray_cast and line_of_sight
(docs/inspect/README.md#line-of-sight).

Covers:
  - ray_cast: single (direction and to_mm), max_mm, all, ignore, rays[],
    origins_mm + directions {sphere}, sub-assembly path, mirrored occurrence,
    and reference parts omitted.
  - line_of_sight: expect clear / blocked with by, from.groups with per-group
    ignore, face selection, clip plane, spacing_mm, and every refusal.

Usage: sight_smoke.py <path-to-designer-binary>
"""
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import host_load  # noqa: E402
from lobole.client import Client  # noqa: E402
from smoke_app import launch  # noqa: E402
from smoke_shapes import box, cylinder  # noqa: E402


def expect(cond, msg):
    if not cond:
        raise AssertionError(msg)


def close(a, b, tol, what):
    expect(a is not None and abs(a - b) <= tol, f"{what}: {a} vs {b}")


def refused(d, method, needle, params=None, **kw):
    payload = dict(params or {}, **kw)
    try:
        r = d.request(method, payload)
    except Exception as e:  # noqa: BLE001
        expect(needle in str(e), f"{method}: expected {needle!r} in {e}")
        return
    raise AssertionError(f"{method} {payload} was not refused: {r}")


def main():
    binary = sys.argv[1]
    # Each line_of_sight evaluation held this long (tests only), so a
    # requirement over a motion study takes long enough to see whether it
    # runs off the frame.
    env = dict(os.environ, LOBOLE_TEST_SIGHT_EVAL_MS="400")
    with launch(binary, env=env) as app:
        d = Client(app.port, timeout=180)

        # Parts: Lamp, Post, HoledPlate, SubShield, RefEnv.
        d.call("add_part", name="Lamp")
        lamp_f = box(d, (-10, -5, -5), (10, 10, 10), "LampBody")["id"]

        d.call("add_part", name="Post")
        box(d, (95, -10, -40), (10, 20, 80), "PostBody")

        d.call("add_part", name="Plate")
        pbox = box(d, (145, -50, -50), (10, 100, 100), "PlateBody")["id"]
        phole = cylinder(d, (140, 0, 0), "x", 15.0, 20.0, "Hole")["id"]
        d.call("add_feature", feature={
            "type": "Boolean", "name": "Holed", "op": "subtract",
            "target_id": pbox, "tool_id": phole})

        d.call("add_part", name="AsymBlock")
        box(d, (-5, 20, -5), (10, 10, 10), "AsymBody")

        d.call("add_part", name="RefPart")
        box(d, (45, -5, -5), (10, 10, 10), "RefBody")
        d.call("set_part_reference", reference=True)

        # Sub-assembly holding AsymBlock at (0, 0, 0).
        d.call("add_assembly", name="Pod")
        d.call("set_active_part", name="Pod")
        d.call("add_occurrence", part="AsymBlock", name="Shield",
               fixed=True, transform={"position": [0, 0, 0]})

        # Top assembly.
        d.call("add_assembly", name="Scene")
        asm = next(p["id"] for p in d.call("list_parts")["parts"]
                   if p["name"] == "Scene")
        d.call("set_active_part", part=asm)
        lamp_occ = d.call("add_occurrence", part="Lamp", name="Lamp",
                          fixed=True)["id"]
        post_occ = d.call("add_occurrence", part="Post", name="Post",
                          fixed=True)["id"]
        d.call("add_occurrence", part="Plate", name="Plate", fixed=True)
        d.call("add_occurrence", part="Pod", name="Pod",
               transform={"position": [200, 0, 0]})
        # Mirrored AsymBlock -> stands at y in [-30, -20], x in [395, 405].
        asym_src = d.call("add_occurrence", part="AsymBlock", name="AsymOrig",
                          transform={"position": [400, 0, 0]})["id"]
        d.call("add_occurrence", name="Mirrored",
               mirror_of={"occurrence": asym_src, "plane": "XZ"})
        d.call("add_occurrence", part="RefPart", name="RefEnv",
               transform={"position": [0, 0, 0]})

        # --- Refusals on part tab ---
        d.call("set_active_part", name="Lamp")
        refused(d, "ray_cast", "assembly tab",
                origin_mm=[50, 0, 0], direction=[-1, 0, 0])
        refused(d, "line_of_sight", "assembly tab", {
            "from": {"points_mm": [[50, 0, 0]]},
            "to": {"points_mm": [[0, 0, 0]]}, "expect": "clear"})
        d.call("set_active_part", part=asm)

        # --- Refusals on assembly tab ---
        refused(d, "ray_cast", "not both",
                origin_mm=[50, 0, 0], direction=[-1, 0, 0], to_mm=[0, 0, 0])
        refused(d, "ray_cast", "requires 'direction' or 'to_mm'",
                origin_mm=[50, 0, 0])
        refused(d, "ray_cast", "not found",
                origin_mm=[50, 0, 0], direction=[-1, 0, 0], ignore=["NoSuch"])
        refused(d, "line_of_sight", "clear, blocked", {
            "from": {"points_mm": [[50, 0, 0]]},
            "to": {"points_mm": [[0, 0, 0]]}, "expect": "maybe"})
        refused(d, "line_of_sight", "only accepted when expect is 'blocked'", {
            "from": {"points_mm": [[50, 0, 0]]},
            "to": {"points_mm": [[0, 0, 0]]}, "expect": "clear", "by": ["Post"]})
        refused(d, "line_of_sight", "requires non-empty 'by'", {
            "from": {"points_mm": [[50, 0, 0]]},
            "to": {"points_mm": [[0, 0, 0]]}, "expect": "blocked"})
        refused(d, "line_of_sight", "not found", {
            "from": {"occurrence": "NoSuch"},
            "to": {"points_mm": [[0, 0, 0]]}, "expect": "clear"})
        refused(d, "line_of_sight", "after clipping", {
            "from": {"points_mm": [[50, 0, 0]]},
            "to": {"occurrence": "Lamp",
                   "clip": {"origin_mm": [100, 0, 0], "normal": [1, 0, 0]}},
            "expect": "clear"})

        # --- ray_cast ---
        # Hits Lamp front face at x = 0, passing straight through RefEnv at
        # x in [45, 55] because reference parts are omitted by default.
        r = d.call("ray_cast", origin_mm=[80, 0, 0], direction=[-1, 0, 0])
        expect(r["hit"], r)
        expect(r["occurrence"] == "Lamp" and r["body"] == "LampBody", r)
        close(r["distance_mm"], 80.0, 1e-4, "ray distance to Lamp")
        lens_elem = r["element"]

        # max_mm stops short.
        r_short = d.call("ray_cast", origin_mm=[80, 0, 0], direction=[-1, 0, 0],
                         max_mm=40.0)
        expect(not r_short["hit"], r_short)

        # to_mm hits Post from x = 130.
        r_post = d.call("ray_cast", origin_mm=[130, 0, 0], to_mm=[0, 0, 0])
        expect(r_post["hit"] and r_post["occurrence"] == "Post", r_post)
        close(r_post["distance_mm"], 25.0, 1e-4, "ray distance to Post")

        # ignore Post -> hits Lamp at x = 0 (distance 130).
        r_ign = d.call("ray_cast", origin_mm=[130, 0, 0], to_mm=[0, 0, 0],
                       ignore=["Post"])
        expect(r_ign["hit"] and r_ign["occurrence"] == "Lamp", r_ign)
        close(r_ign["distance_mm"], 130.0, 1e-4, "ray with Post ignored")

        # all: true returns crossings in order through Post and Lamp.
        r_all = d.call("ray_cast", origin_mm=[130, 0, 0], direction=[-1, 0, 0],
                       all=True)
        expect(r_all["hit"] and len(r_all["hits"]) >= 4, r_all)
        occs = [h["occurrence"] for h in r_all["hits"]]
        expect(occs[0] == "Post" and occs[-1] == "Lamp", occs)
        dists = [h["distance_mm"] for h in r_all["hits"]]
        expect(dists == sorted(dists), dists)

        # Sub-assembly path & mirrored occurrence.
        r_sub = d.call("ray_cast", origin_mm=[170, 25, 0], direction=[1, 0, 0])
        expect(r_sub["hit"] and r_sub["occurrence"] == "Pod/Shield", r_sub)
        close(r_sub["point_mm"][0], 195.0, 1e-4, "Pod/Shield hit x")

        r_mir = d.call("ray_cast", origin_mm=[380, -25, 0], direction=[1, 0, 0])
        expect(r_mir["hit"] and r_mir["occurrence"] == "Mirrored", r_mir)
        close(r_mir["point_mm"][0], 395.0, 1e-4, "Mirrored hit x")

        # Batch rays[] and sphere origins_mm + directions.
        r_batch = d.call("ray_cast", rays=[
            {"origin_mm": [80, 0, 0], "direction": [-1, 0, 0]},
            {"origin_mm": [-20, 25, 0], "direction": [1, 0, 0], "max_mm": 50.0},
        ])
        expect(len(r_batch["rays"]) == 2, r_batch)
        expect(r_batch["rays"][0]["hit"] and not r_batch["rays"][1]["hit"],
               r_batch)

        r_sph = d.call("ray_cast", origins_mm=[[0, 0, 0]],
                       directions={"sphere": 26})
        expect(len(r_sph["rays"]) == 26, r_sph)
        expect(all("origin_mm" in row and "direction" in row
                   for row in r_sph["rays"]), r_sph)

        # --- line_of_sight ---
        lens_region = {
            "occurrence": lamp_occ,
            "faces": [{"feature_id": lamp_f, "element": lens_elem}],
        }
        # Eye at [200, 0, 0] is blocked by Post (even through hole in Plate at
        # y=0, z=0); with Post ignored it is clear.
        los_blk = d.request("line_of_sight", {
            "from": {"points_mm": [[200, 0, 0]]},
            "to": lens_region, "expect": "clear", "spacing_mm": 2.0})
        expect(not los_blk["pass"] and los_blk["failing"] > 0, los_blk)
        expect(los_blk["sampled"] is True, los_blk)
        expect(los_blk["blocked_by"][0]["occurrence"] == "Post", los_blk)
        expect(len(los_blk["worst"]) > 0 and los_blk["worst"][0]["blocked"],
               los_blk)

        los_clr = d.request("line_of_sight", {
            "from": {"points_mm": [[200, 0, 0]]},
            "to": lens_region, "expect": "clear", "ignore": [post_occ],
            "spacing_mm": 2.0})
        expect(los_clr["pass"] and los_clr["failing"] == 0, los_clr)

        # expect: blocked by Plate (hole in Plate allows y=0, z=0 through when
        # Post is ignored? Actually Post is at x=100, Plate is at x=150, so
        # from [200, 0, 0] to Lamp, rays go through Plate's hole! So
        # expect: "blocked", by: ["Plate"] FAILS!).
        los_shield_fail = d.request("line_of_sight", {
            "from": {"points_mm": [[200, 0, 0]]},
            "to": lens_region, "expect": "blocked",
            "by": ["Plate"], "spacing_mm": 2.0})
        expect(not los_shield_fail["pass"] and los_shield_fail["failing"] > 0,
               los_shield_fail)

        # From [200, 40, 0] to Lamp, rays hit Plate at y ~ 20..30 (outside the
        # r=15 hole), so expect: "blocked", by: ["Plate"] PASSES!
        los_shield_ok = d.request("line_of_sight", {
            "from": {"points_mm": [[200, 40, 0]]},
            "to": lens_region, "expect": "blocked",
            "by": ["Plate"], "spacing_mm": 2.0})
        expect(los_shield_ok["pass"] and los_shield_ok["failing"] == 0,
               los_shield_ok)

        # A `by` target's clip counts only its matter on the kept side: the
        # Post (x 95..105) as a shield within x >= 90 blocks the lines through
        # the Plate's hole, and within x >= 120 (none of its matter) does not.
        post_in = d.request("line_of_sight", {
            "from": {"points_mm": [[200, 0, 0]]},
            "to": lens_region, "expect": "blocked",
            "by": ["Plate", {"occurrence": "Post", "clip": [
                {"origin_mm": [90, 0, 0], "normal": [1, 0, 0]}]}],
            "spacing_mm": 2.0})
        expect(post_in["pass"], post_in)
        post_out = d.request("line_of_sight", {
            "from": {"points_mm": [[200, 0, 0]]},
            "to": lens_region, "expect": "blocked",
            "by": ["Plate", {"occurrence": "Post", "clip": {
                "origin_mm": [120, 0, 0], "normal": [1, 0, 0]}}],
            "spacing_mm": 2.0})
        expect(not post_out["pass"]
               and post_out["failing"] == los_shield_fail["failing"], post_out)
        refused(d, "line_of_sight", "unknown key 'clip'", {
            "from": {"points_mm": [[200, 0, 0]]},
            "to": lens_region, "expect": "blocked", "by": ["Plate"],
            "ignore": [{"occurrence": "Post", "clip": {
                "origin_mm": [120, 0, 0], "normal": [1, 0, 0]}}]})
        refused(d, "line_of_sight", "name each clipped body once", {
            "from": {"points_mm": [[200, 0, 0]]},
            "to": lens_region, "expect": "blocked",
            "by": ["Post", {"occurrence": "Post", "clip": {
                "origin_mm": [120, 0, 0], "normal": [1, 0, 0]}}]})

        # Groups with per-group ignore + clip plane on `to`.
        los_grp = d.request("line_of_sight", {
            "from": {"groups": [
                {"name": "mixed", "points_mm": [[200, 0, 0], [130, 40, 0]]},
                {"name": "shadow", "points_mm": [[130, 0, 0]]},
                {"name": "excused", "points_mm": [[130, 0, 0]],
                 "ignore": ["Post"]},
            ]},
            "to": {
                "occurrence": "Lamp",
                "faces": [{"feature_id": lamp_f, "element": lens_elem}],
                "clip": {"origin_mm": [0, 0, 0], "normal": [0, 0, 1]},
            },
            "expect": "clear",
            "spacing_mm": 2.0,
        })
        expect(los_grp["failing"] == 1 and not los_grp["pass"], los_grp)
        expect(los_grp["groups"][0]["holds"] is True, los_grp)
        expect(los_grp["groups"][1]["holds"] is False, los_grp)
        expect(los_grp["groups"][2]["holds"] is True, los_grp)

        # --- line_of_sight requirement: canonicalization, rename survival,
        # staleness on move/edit, blocker moving into the line, unresolved ---
        # Move Post out of the way (y = 80), then register a clear sight
        # requirement by occurrence *name* — add_requirement canonicalizes
        # names to stable ids so renaming survives.
        d.call("set_occurrence_transform", id=post_occ,
               transform={"position": [0, 80, 0]})
        req_los = d.call(
            "add_requirement",
            name="eye clears post",
            source="smoke",
            measure={
                "kind": "line_of_sight",
                "document": asm,
                "from": {"points_mm": [[200, 0, 0]]},
                "to": {"occurrence": "Lamp",
                       "faces": [{"feature_id": lamp_f, "element": lens_elem}]},
                "expect": "clear",
                "spacing_mm": 2.0,
            },
        )
        req_id = req_los["id"]
        req_row = req_los["requirement"]
        # Bound defaults to at_most 0 and measure stores id chains, not names.
        expect(req_row["bound"]["kind"] == "at_most"
               and req_row["bound"]["value"] == 0, req_los)
        expect(req_row["measure"]["to"]["occurrence"] == lamp_occ,
               req_los)

        checked = d.call("check_requirements", ids=[req_id])["requirements"][0]
        expect(checked["state"] == "pass", checked)
        expect(checked["detail"]["failing"] == 0, checked)

        # Renaming Lamp keeps the stored id target intact so re-checking passes.
        d.call("rename_occurrence", occurrence=lamp_occ, name="LampRenamed")
        row = d.call("check_requirements", ids=[req_id])["requirements"][0]
        expect(row["state"] == "pass", row)

        # Moving Post back into the line of sight makes the requirement stale
        # immediately, and re-checking fails naming Post in detail.blocked_by.
        d.call("set_occurrence_transform", id=post_occ,
               transform={"position": [0, 0, 0]})
        stale_row = next(
            r for r in d.call("list_requirements")["requirements"]
            if r["id"] == req_id
        )
        expect(stale_row["state"] == "stale", stale_row)
        failed_row = d.call("check_requirements", ids=[req_id])["requirements"][0]
        expect(failed_row["state"] == "fail", failed_row)
        expect(failed_row["detail"]["failing"] > 0, failed_row)
        expect(failed_row["detail"]["blocked_by"][0]["occurrence"] == "Post",
               failed_row)

        # Deleting the target occurrence makes the requirement unresolved.
        d.call("remove_occurrence", id=lamp_occ)
        unres = d.call("check_requirements", ids=[req_id])["requirements"][0]
        expect(unres["state"] == "unresolved", unres)

        # --- line_of_sight requirement over a motion_study (worst sample) ---
        d.call("add_assembly", name="SweepScene")
        sasm = next(p["id"] for p in d.call("list_parts")["parts"]
                    if p["name"] == "SweepScene")
        d.call("set_active_part", part=sasm)
        slamp = d.call("add_occurrence", part="Lamp", name="SLamp",
                       fixed=True)["id"]
        spost = d.call("add_occurrence", part="Post", name="SPost",
                       transform={"position": [0, 0, 80]})["id"]
        smate = d.call("add_mate", type="slider", name="slide_z",
                       a={"occurrence": slamp, "origin": True},
                       b={"occurrence": spost, "origin": True})["id"]
        study = d.call("add_motion_study", driver=smate,
                       **{"from": 80.0}, to=0.0, samples=5)["id"]
        mreq = d.call(
            "add_requirement",
            name="clear over sweep",
            source="smoke",
            measure={
                "kind": "line_of_sight",
                "document": sasm,
                "from": {"points_mm": [[200, 0, 0]]},
                "to": {"occurrence": slamp,
                       "faces": [{"feature_id": lamp_f, "element": lens_elem}]},
                "expect": "clear",
                "spacing_mm": 2.0,
                "motion_study": study,
            },
        )["id"]
        mchk = d.call("check_requirements", ids=[mreq])["requirements"][0]
        expect(mchk["state"] == "fail", mchk)
        expect(mchk["detail"]["failing"] > 0, mchk)
        expect(mchk["detail"]["blocked_by"][0]["occurrence"] == "SPost",
               mchk)

        # The same check as a job: the poses are cast on the measure's
        # worker, so the instance answers while they are (each held
        # LOBOLE_TEST_SIGHT_EVAL_MS; five of them on the frame stalled it
        # for all five), and the worst sample lands as before.
        other = Client(app.port, timeout=30)
        job = d.call("check_requirements", ids=[mreq], recompute=True,
                     **{"async": True})
        expect(job.get("started") and isinstance(job.get("job"), int), job)
        slowest, st = 0.0, None
        deadline = time.time() + 120
        with host_load.Window(app.pid) as busy:
            while time.time() < deadline:
                t0 = time.monotonic()
                st = other.call("study_status", job=job["job"])
                slowest = max(slowest, time.monotonic() - t0)
                if not st["running"]:
                    break
                time.sleep(0.05)
        expect(st is not None and st["outcome"] == "done", st)
        host_load.judge(busy, slowest < 1.0,
                        f"the instance answers while the poses are cast "
                        f"({slowest:.2f} s)", expect, "sight_smoke")
        achk = next(r for r in d.call("list_requirements")["requirements"]
                    if r["id"] == mreq)
        expect(achk["state"] == "fail", achk)
        expect(achk["detail"]["failing"] == mchk["detail"]["failing"]
               and achk["detail"]["samples"] == 5
               and achk["detail"]["worst_at_driver_mm"]
               == mchk["detail"]["worst_at_driver_mm"], (achk, mchk))

        # --- ConvexHull + sketch_hull quick RPC check ---
        d.call("add_part", name="HullPart")
        d.call("set_active_part", name="HullPart")
        sk = d.call("add_feature", feature={
            "type": "Sketch", "name": "Sk",
            "plane": {"origin": [0, 0, 0], "normal": [0, 0, 1],
                      "uAxis": [1, 0, 0]},
        })
        sk_lines = d.call("sketch_hull", sketch=sk["id"], points=[
            [0, 0], [20, 0], [20, 10], [0, 10], [5, 5], [10, 4],
        ])
        expect(len(sk_lines["generated"]) == 4, sk_lines)
        b1 = box(d, (0, 0, 0), (10, 10, 10), "B1")["id"]
        b2 = box(d, (20, 0, 0), (10, 10, 10), "B2")["id"]
        ch = d.call("add_feature", feature={
            "type": "ConvexHull", "name": "Env",
            "sources": [b1, b2], "reference": True})
        expect(ch["report"]["faces"] == 6, ch)

    print("sight_smoke: ok")
    return 0


if __name__ == "__main__":
    sys.exit(main())
