#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""A print-in-place hinged box that snaps shut: the hinge box, with a latch.

    python3 generators/snap_box/build.py --port 8801 --fresh --profile "K5 PLA on P1S"
    python3 generators/snap_box/build.py --port 8801 --size 80

The box and its lid are the hinge box's (generators/hinge_box/), printed
flat side by side and joined by its cone-pin hinge. The latch is a SnapHook
feature on the lid and a post on the box:

- the hook lies on the bed beside the lid's front edge, its beam along the
  edge and as high as the lid is thick, its nose pointing back at the edge.
  It bends in the bed's plane, which is the layer plane: the way a printed
  hook lasts;
- the post stands on the box's front wall and rises past the closed lid,
  with a lug on its outer face: 45 degrees above and below, so it prints
  and so the lid opens again under a pull;
- closing, the hook's nose rides down the lug's upper slope, is pushed off
  it, passes its point and springs back under it.

Everything a lid printed flat carries ends up at the lid's own height when
it is closed, which is why the catch comes up to the hook and the hook does
not reach down to a catch (generators/snap_box/README.md).

Every size derives from `--size` and the print: the box's from the hinge
box, the lug from the wall, the hook's thickness from the strain its root
may take (the SnapHook's own derivation), the clearances from the print's
gap and from how far the lid's swing carries the hook sideways as it comes
down.

Output (generated, untracked): scratch/snap_box/ -- snap_box.stl,
snap_box.lob, snap_box_job.3mf (with a profile that states its bed),
snap_box.json (the receipt) and snap_box_card.md, the test card.
"""
import argparse
import json
import os
import sys
import time
from pathlib import Path

HERE = os.path.dirname(os.path.abspath(__file__))
GENERATORS = os.path.dirname(HERE)
sys.path.insert(0, GENERATORS)
sys.path.insert(0, os.path.join(GENERATORS, "hinge_box"))
import build as hinge  # noqa: E402  (generators/hinge_box/build.py)
from _lib import (PRINT_ITEMS, check, check_print, connect,  # noqa: E402
                  export_print_job, fresh_project, job_receipt,
                  print_item_line, print_receipt)

ROOT = Path(HERE).resolve().parent.parent
OUT = Path(os.environ["LOBOLE_SCRATCH"]) / "snap_box" if \
    os.environ.get("LOBOLE_SCRATCH") else ROOT / "scratch" / "snap_box"


def fmt(v):
    return f"{v:.3f}".rstrip("0").rstrip(".")


# ---- sizes ----------------------------------------------------------------

def latch_sizes(s, thickness):
    """The latch from the box (the hinge box's sizes, `s`) and the hook's
    beam thickness, which the SnapHook derives and a first pass reads.

    Closed, the lid's print frame maps to the box's by y -> -y and
    z -> 2 h - z (a half turn about the hinge axis), so the hook, printed
    on the bed beside the lid's far edge, lies outside the box's front
    wall at the lid's height, and everything here is in that closed frame
    unless it says print."""
    g, w, T, h = s["g"], s["wall"], s["lid"], s["axis_z"]
    front = s["standoff"] + s["depth"]  # the front wall's outer face, |y|
    L = {"lug": w / 3.0,       # how far the lug stands off the post
         "post": w,            # the post's depth off the wall
         # The hook, root to nose: long enough that the beam the strain
         # allows is thicker than its nose is deep.
         "length": 0.4 * s["width"],
         "tab": 2.0 * T,       # the tab the hook's root stands on, along x
         "thickness": thickness}
    # The lid swings on an arc, so while the hook is still above its seat it
    # is also nearer the box: by the slope of its path there, over the
    # height it comes down through from the lug's point to its seat. The
    # beam stays that much further off the post, and the nose is that much
    # deeper, so the beam clears the lug's point all the way down.
    travel = 2.0 * L["lug"] + T + g
    for _ in range(30):
        reach = front + L["post"] + L.get("clear", 0.0) + thickness / 2.0
        slope = (h - T / 2.0) / reach
        L["drift"] = slope * travel
        L["clear"] = L["lug"] + g + L["drift"]   # beam face to post face
    L["nose"] = L["clear"] - g                   # the nose, g short of it
    L["lip"] = 2.0 * L["nose"]
    total = L["tab"] + L["length"] + L["lip"]
    L["x_tab"] = (s["width"] - total) / 2.0
    L["x_root"] = L["x_tab"] + L["tab"]
    L["x_nose"] = L["x_root"] + L["length"]
    L["x_tip"] = L["x_nose"] + L["lip"]
    # In the lid's print frame: the beam's front face (the nose's side,
    # toward the lid's edge) and the tab out to past its back fillet.
    L["y_front"] = front + L["post"] + L["clear"]
    L["y_tab"] = L["y_front"] + 2.5 * thickness
    L["z_lug"] = 2.0 * h + g                 # where the lug's slope starts
    L["z_top"] = L["z_lug"] + 2.0 * L["lug"] + w / 2.0
    return L


# ---- the parts ------------------------------------------------------------

def build_box(b, s, L, lug=None):
    """The hinge box's box, and the post on its front wall. `lug` overrides
    how far the lug stands off (a control makes it deeper than the nose)."""
    hinge.build_box(b, s)
    lug = L["lug"] if lug is None else lug
    A = s["standoff"] + s["depth"]
    P, g, H = L["post"], s["g"], s["height"]
    # Its section in the YZ plane: up the wall's outer face, the lug's two
    # 45-degree slopes, and above the rim a gap's width off the lid's edge.
    pts = [(-A, 0.0), (-A - P, 0.0), (-A - P, L["z_lug"]),
           (-A - P - lug, L["z_lug"] + lug),
           (-A - P, L["z_lug"] + 2.0 * lug), (-A - P, L["z_top"] + lug - L["lug"]),
           (-A - g, L["z_top"] + lug - L["lug"]), (-A - g, H), (-A, H)]
    b.extrude("latch post", hinge.plane_yz(L["x_nose"]), hinge.polygon(pts),
              L["x_tip"] - L["x_nose"], mode="add")


def add_hook(d, s, L, body, thickness=None):
    """The SnapHook on the tab's end face, its beam along +X. With no
    `thickness` the hook derives it from the strain its root may take."""
    T = s["lid"]
    faces = d.call("list_elements")["bodies"][0]["faces"]
    end = [f for f in faces if f["kind"] == "plane" and f["normal"][0] > 0.99
           and abs(f["centroid"][0] - L["x_root"]) < 1e-6
           and f["centroid"][1] > s["standoff"] + s["depth"]]
    if len(end) != 1:
        raise SystemExit(f"snap_box: expected the tab's one end face; found "
                         f"{[f['name'] for f in end]}")
    spec = {"type": "SnapHook", "name": "Latch",
            "face": {"feature_id": body, "element": end[0]["name"]},
            "at_mm": [L["x_root"], L["y_front"] + L["thickness"] / 2.0,
                      T / 2.0],
            "toward": [0.0, -1.0, 0.0], "length_mm": L["length"],
            "undercut_mm": L["nose"], "lip_mm": L["lip"], "width_mm": T}
    if thickness is not None:
        spec["thickness_mm"] = thickness
    r = d.call("add_feature", feature=spec)
    if not r["regen"]["ok"]:
        raise SystemExit(f"snap_box: the hook did not build: {r['regen']}")
    return r["report"]


def build_lid(b, s, L):
    """The hinge box's lid, and the tab its hook stands on."""
    hinge.build_lid(b, s)
    A = s["standoff"] + s["depth"]
    b.extrude("latch tab", hinge.plane_z(0.0),
              hinge.rect(L["x_tab"], A - s["wall"], L["x_root"], L["y_tab"]),
              s["lid"], mode="add")


def sized_hook(d, s, proc, guess):
    """How thick the hook comes out: the SnapHook derives it from the
    strain its root may take, for the nose the latch needs; and the nose
    depends a little on the thickness (it moves the hook on the lid's arc).
    So the feature is asked on a block of its own, lying as it will on the
    lid, until the thickness it answers is the one it was asked with."""
    T = s["lid"]
    hinge.new_part(d, "hook, to size", proc)
    b = hinge.Builder(d)
    side = latch_sizes(s, guess)["length"]
    blk = b.extrude("block", hinge.plane_z(0.0),
                    hinge.rect(0.0, 0.0, T, side), T, mode="new_body")
    end = [f for f in d.call("list_elements")["bodies"][0]["faces"]
           if f["kind"] == "plane" and f["normal"][0] > 0.99][0]
    thickness, index = guess, None
    for _ in range(6):
        L = latch_sizes(s, thickness)
        spec = {"type": "SnapHook", "name": "Latch",
                "face": {"feature_id": blk, "element": end["name"]},
                "toward": [0.0, -1.0, 0.0], "length_mm": L["length"],
                "undercut_mm": L["nose"], "lip_mm": L["lip"],
                "width_mm": T}
        r = (d.call("add_feature", feature=spec) if index is None else
             d.call("modify_feature", index=index, feature=spec))
        if not r["regen"]["ok"]:
            raise SystemExit(f"snap_box: the hook does not size: "
                             f"{r['regen']}")
        if index is None:
            index = r["index"]
        if abs(r["report"]["thickness_mm"] - thickness) < 1e-9:
            return thickness
        thickness = r["report"]["thickness_mm"]
    raise SystemExit("snap_box: the hook's thickness and its nose do not "
                     "settle on one another")


def lid_with_hook(d, s, proc, mat, name, thickness):
    """The lid part with its hook where a hook that thick stands."""
    L = latch_sizes(s, thickness)
    hinge.new_part(d, name, proc)
    build_lid(hinge.Builder(d), s, L)
    body = hinge.one_body(d, name)
    d.call("set_material", feature_id=body, material=mat)
    rep = add_hook(d, s, L, body)
    return L, body, rep


# ---- the swing ------------------------------------------------------------

def build_assembly(d, name, box_part, lid_part):
    d.call("add_assembly", name=name)
    box = d.call("add_occurrence", part=box_part, name="box",
                 fixed=True)["id"]
    lid = d.call("add_occurrence", part=lid_part, name="lid")["id"]
    mate = d.call("add_mate", type="revolute", name="hinge",
                  a={"occurrence": box, "frame": "hinge"},
                  b={"occurrence": lid, "frame": "hinge"},
                  flipped=False, rotation_range_deg=[0.0, 180.0])["id"]
    d.call("solve_assembly")
    return box, lid, mate


def close(d, mate, start, samples, name):
    """The last of the lid's swing, exactly: an exact check is the one that
    tells a nose riding over its catch from a clash."""
    st = d.call("add_motion_study", driver=mate, dof="rotation",
                **{"from": start}, to=180.0, samples=samples,
                clash_mode="exact", name=name)
    if st.get("why_not"):
        raise SystemExit(f"snap_box: motion study: {st['why_not']}")
    r = d.call("run_motion_study", study=st.get("id", st.get("study")))
    return r.get("result", r)


# ---- the card ---------------------------------------------------------------

def card(s, L, rep, prof_name, swing):
    limit = (f"{rep['permissible_strain_pct']:.2f} % allowed "
             f"({'measured on this profile' if rep['limit_from'] == 'profile' else 'a data sheet figure at half, NOT measured on a print'})")
    pull = rep.get("deflection_force_n", 0.0)
    return f"""# Snap box: {prof_name}

A hinged box that snaps shut, printed in place as one plate.

## The latch, as designed

| | |
|---|---|
| hook | {fmt(rep['length_mm'])} mm long, {fmt(rep['thickness_mm'])} thick, {fmt(rep['width_mm'])} wide, lying in the layer plane |
| nose | {fmt(rep['undercut_mm'])} mm proud; the lug stands {fmt(L['lug'])} mm off its post |
| root strain | {rep['root_strain_pct']:.2f} %, of {limit} |
| force across the hook at full bend | {pull:.1f} N (an upper bound: the initial modulus) |
| the nose in the lug, closing | up to {swing['max_depth_mm']:.2f} mm of the nose's {fmt(rep['undercut_mm'])} |

## What to do

1. Free the hinge: fold the lid over once, firmly. It cracks loose.
2. Close the lid until the latch snaps. Open it by pulling the lid up at
   the latch. Do it ten times.
3. Look at the hook's root, where the beam meets its tab on the nose's
   side: a white line is the plastic starting to craze.

## To fill in

| | |
|---|---|
| the hinge came free | |
| closes by thumb | |
| stays shut when shaken | |
| opens by a pull at the latch | |
| snaps before a white line at the root | |
| snaps before the hook broke | |
| where it broke | |
"""


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--port", type=int)
    ap.add_argument("--size", type=float, default=60.0,
                    help="the box's inside width along the hinge, mm")
    ap.add_argument("--profile", default=None,
                    help="one of your print profiles (list_print_profiles), "
                         "which must state its line width and its layer")
    ap.add_argument("--samples", type=int, default=13,
                    help="samples of the exact check of the lid closing")
    ap.add_argument("--from-deg", type=float, default=150.0,
                    help="where that check starts, degrees of the swing")
    ap.add_argument("--fresh", action="store_true",
                    help="start a new project first (an untitled scratch "
                         "one is discarded; a saved one with unsaved work "
                         "refused)")
    ap.add_argument("--out", default=None)
    args = ap.parse_args()
    out = Path(args.out) if args.out else OUT
    out.mkdir(parents=True, exist_ok=True)

    d = connect(args.port)
    if args.fresh:
        fresh_project(d)
    prof = next((p for p in d.call("list_print_profiles")["profiles"]
                 if p["name"] == args.profile), None)
    if prof is None:
        raise SystemExit("snap_box: --profile names one of your print "
                         "profiles: the hook is a whole number of its wall "
                         "lines, and the built-in table states none "
                         "(generators/print_coupon.py --seed installs two)")
    for key in ("line_width_mm", "layer_height_mm"):
        if not prof.get(key):
            raise SystemExit(f"snap_box: the profile '{prof['name']}' states "
                             f"no {key}")
    proc = {"profile": prof["name"]}
    mat = prof["material"]
    layer = prof["layer_height_mm"]
    min_air = prof.get("z_gap_mm") or hinge.AIR_LAYERS * layer
    t0 = time.perf_counter()
    gap = d.call("print_allowance", kind="gap",
                 size_mm=2.0 * hinge.axis_height(args.size), **proc)
    s = hinge.solve(args.size, gap["allowance_mm"], layer, min_air)

    # The lid first: its hook says how thick it is, which says where it
    # stands, which is where the post goes.
    thickness = sized_hook(d, s, proc, 3.0 * prof["line_width_mm"])
    L, lid_body, rep = lid_with_hook(d, s, proc, mat, "lid", thickness)
    if abs(rep["thickness_mm"] - L["thickness"]) > 1e-9:
        raise SystemExit(f"snap_box: the hook's thickness did not settle: "
                         f"{rep['thickness_mm']} after {L['thickness']}")
    print(f"snap_box: box {s['width']:.1f} x {s['depth']:.1f} x "
          f"{s['height']:.1f} mm; hook {fmt(rep['length_mm'])} x "
          f"{fmt(rep['thickness_mm'])} x {fmt(rep['width_mm'])} mm, nose "
          f"{fmt(rep['undercut_mm'])} proud ({fmt(L['drift'])} of it for the "
          f"swing), root {rep['root_strain_pct']:.2f} % of "
          f"{rep['permissible_strain_pct']:.2f} ({rep['limit_from']}), "
          f"{rep['flex_plane']}")
    if rep["flex_plane"] != "in_layer" or not rep["within_limit"]:
        raise SystemExit(f"snap_box: the hook must bend in the layer plane, "
                         f"under its limit: {rep}")

    # Judged on its own part: a plate's copies carry no hook.
    pr_lid = check_print(d, "lid", quiet=True, need=("bed", "shells", "flex"))
    member = pr_lid["flex"]["members"][0]
    if member["member"] != "Latch" or member["over"]:
        raise SystemExit(f"snap_box: the latch fails flex: {pr_lid['flex']}")
    print(f"  flex: {print_item_line('flex', pr_lid['flex'])}")

    hinge.build_part(d, "box", proc, mat, build_box, s, L)
    centre = hinge.bed_centre(d, ("box", "lid"), prof.get("bed_mm"))
    hinge.plate(d, "snap box print", proc,
                [("box", "box", 0.0), ("lid", "lid", 0.0)], at=centre)
    geo = d.call("check_geometry")
    if geo["receipt"]["standing"] != "verified":
        raise SystemExit(f"snap_box: the print part is not verified: {geo}")
    pr = check_print(d, "snap box", need=PRINT_ITEMS)
    if pr["shells"]["pieces"] != 2:
        raise SystemExit(f"snap_box: {pr['shells']['pieces']} pieces, not "
                         f"the box and the lid")
    d.call("export_stl", path=str(out / "snap_box.stl"))
    job = ({"skipped": "the print profile states no bed"}
           if not prof.get("bed_mm") else
           job_receipt(export_print_job(
               d, [("snap box print", "snap box")],
               out / "snap_box_job.3mf", mat)))

    # The lid closing, exactly: clean, with the nose through the lug on
    # the way down and clear of it at the end.
    _, _, mate = build_assembly(d, "snap box", "box", "lid")
    res = close(d, mate, args.from_deg, args.samples, "lid closing")
    snaps = [e for e in res.get("snap_engagements", [])
             if e["hook"] == "Latch"]
    if res["collision_status"] != "passed":
        raise SystemExit(f"snap_box: the lid does not close clean: "
                         f"{res['collision_status']} {res.get('table')}")
    if len(snaps) != 1 or snaps[0]["engaged_at_end"]:
        raise SystemExit(f"snap_box: the latch should pass through its lug "
                         f"and be clear of it shut: {snaps}")
    swing = {"status": res["collision_status"],
             "samples": len(res["samples"]), "from_deg": args.from_deg,
             "max_depth_mm": snaps[0]["max_depth_mm"],
             "first_sample": snaps[0]["first_sample"],
             "last_sample": snaps[0]["last_sample"]}
    print(f"  motion, lid {args.from_deg:g} -> 180 deg exact "
          f"({swing['samples']} samples): passed; the nose "
          f"{swing['max_depth_mm']:.2f} mm into the lug at most, clear of "
          f"it shut")

    # Negative controls.
    controls = {}
    # A lug that stands off further than the nose is deep: the lid cannot
    # close over it by the hook bending, and the study must say so.
    deep = L["nose"] + 3.0 * s["g"] + L["drift"]
    hinge.build_part(d, "box, lug too deep", proc, mat, build_box, s, L,
                     lug=deep)
    _, _, mate2 = build_assembly(d, "control: lug too deep",
                                 "box, lug too deep", "lid")
    bad = close(d, mate2, args.from_deg, args.samples, "lid closing, deep")
    if bad["collision_status"] == "passed":
        raise SystemExit("snap_box: a lug deeper than the nose passed the "
                         "exact check; the relief takes more than the nose")
    controls["a lug deeper than the nose"] = {
        "lug_mm": deep, "nose_mm": L["nose"],
        "status": bad["collision_status"]}
    print(f"  negative control, a lug {fmt(deep)} mm deep for a "
          f"{fmt(L['nose'])} mm nose: the lid closing "
          f"{bad['collision_status']}")
    # The same hook standing up the print direction: flex must fail it.
    hinge.new_part(d, "control: hook standing", proc)
    b = hinge.Builder(d)
    b.extrude("block", hinge.plane_z(0.0),
              hinge.rect(0.0, 0.0, 4.0 * s["wall"], 4.0 * s["wall"]),
              s["wall"], mode="new_body")
    blk = hinge.one_body(d, "control: hook standing")
    d.call("set_material", feature_id=blk, material=mat)
    top = [f for f in d.call("list_elements")["bodies"][0]["faces"]
           if f["kind"] == "plane" and f["normal"][2] > 0.99][0]
    up = d.call("add_feature", feature={
        "type": "SnapHook", "name": "Standing",
        "face": {"feature_id": blk, "element": top["name"]},
        "toward": [1.0, 0.0, 0.0], "length_mm": rep["length_mm"],
        "thickness_mm": rep["thickness_mm"],
        "undercut_mm": rep["undercut_mm"], "lip_mm": rep["lip_mm"],
        "width_mm": rep["width_mm"]})
    if not up["regen"]["ok"]:
        raise SystemExit(f"snap_box: the standing control did not build: "
                         f"{up['regen']}")
    r = check_print(d, "control: hook standing", need=(), quiet=True)
    if r["flex"]["status"] != "fail":
        raise SystemExit(f"snap_box: a hook standing up the print direction "
                         f"passes flex ({print_item_line('flex', r['flex'])}"
                         f"); the check cannot see it")
    controls["the hook standing up"] = {
        "flex": r["flex"]["members"][0]}
    print(f"  negative control, the same hook standing up: "
          f"{print_item_line('flex', r['flex'])}")

    d.call("set_active_part", part="snap box print")
    d.call("save_project", path=str(out / "snap_box.lob"))
    receipt = {"profile": prof["name"], "material": mat, "sizes": s,
               "latch": L, "hook": rep, "flex": pr_lid["flex"],
               "print": print_receipt(pr), "job": job, "swing": swing,
               "controls": controls,
               "seconds": time.perf_counter() - t0}
    (out / "snap_box.json").write_text(json.dumps(receipt, indent=1))
    (out / "snap_box_card.md").write_text(
        card(s, L, rep, prof["name"], swing))
    print(f"snap_box: done -> {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
