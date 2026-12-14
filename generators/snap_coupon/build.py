#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""A coupon that measures the strain a printed snap hook survives.

    python3 generators/snap_coupon/build.py --port 8801 --fresh --profile "K5 PLA on P1S"
    python3 generators/snap_coupon/build.py --port 8801 --record --profile "K5 PLA on P1S" \\
        --in-layer-pct 2.2 --across-layers-pct 1.5

A snap hook is deflection controlled: the catch sets how far it bends, and
what breaks it is the strain at its root. The datasheets give an elongation
at yield for a tensile bar; nobody gives the strain a printed root takes
ten times over, and it differs with the way the layers lie. So this prints
the question (generators/snap_coupon/README.md):

- loose hooks, one length and one thickness, each with a nose that a tooth
  bends a different distance, so the root strain steps across the
  material's yield strain. Each is engraved with its row and its strain;
- three rows of the same hooks, printed three ways: A flexing in the layer
  plane, B flexing across the layers, C standing up the print direction
  (the one expected to break);
- a gauge: a channel the hook slides along, with a tooth that bends its
  nose by exactly the hook's distance on the way past.

The strain on each hook is not the beam formula's. A static study of the
hook, loaded where the tooth bears, gives the root fillet's strain per mm
at the nose (docs/simulation/README.md#strain), and each nose is sized
from that.

Output (generated, untracked): scratch/snap_coupon/ — snap_coupon.stl,
snap_coupon.lob, snap_coupon_job.3mf (with a profile that states its bed),
snap_coupon.json (the receipt) and snap_coupon_card.md, the test card.
"""
import argparse
import datetime
import json
import math
import os
import sys
import time
from pathlib import Path

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
from _lib import (PRINT_ITEMS, check, check_print, connect,  # noqa: E402
                  export_print_job, fresh_project, job_receipt, line,
                  print_receipt, profile_to_save, rounded, slender_ratio)

ROOT = Path(HERE).resolve().parent.parent
OUT = Path(os.environ["LOBOLE_SCRATCH"]) / "snap_coupon" if \
    os.environ.get("LOBOLE_SCRATCH") else ROOT / "scratch" / "snap_coupon"

# The coupon sits where it is modelled, not on a printer's bed; the plate
# its job is written from is what bed_fit judges.
COUPON_ITEMS = tuple(k for k in PRINT_ITEMS if k != "bed_fit")
# How far the root strain per mm may move between the two meshes before
# the run calls the answer unconverged.
CONVERGED = 0.10
# The rows: how each hook's own axes (x along the beam from its root, v the
# way its nose points, w across its width) lie on the bed, +Z up.
ROWS = {
    # The profile on the bed: the beam's thickness is across the bed, so
    # its walls run along it and it bends in the layer plane.
    "A": {"flex": "in_layer", "x": (1, 0, 0), "v": (0, 1, 0),
          "what": "flexing in the layer plane"},
    # The beam lying flat with its thickness up: it bends across the layers.
    "B": {"flex": "across_layers", "x": (1, 0, 0), "v": (0, 0, 1),
          "what": "flexing across the layers"},
    # Standing along the print direction: the bending stress at the root
    # pulls the layers apart. The control.
    "C": {"flex": "upright", "x": (0, 0, 1), "v": (1, 0, 0),
          "what": "standing up the print direction"},
}


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0])


def fmt(v):
    return f"{v:.3f}".rstrip("0").rstrip(".")


# --- sizes ----------------------------------------------------------------

def whole(value, step):
    """`value` as the nearest whole number of `step`s, at least one."""
    return max(1, round(value / step)) * step


def sizes(prof, gap_side, args, slender):
    """Every size that does not depend on the study: the beam, the base and
    the nose's angles, from the profile's line, layer and gap."""
    line_w, layer = prof["line_width_mm"], prof["layer_height_mm"]
    # A printed beam is a whole number of what its thickness is made of:
    # wall lines when it flexes in the layer plane (rows A and C), layers
    # when it flexes across them (row B). The two differ by under a layer.
    t_lines = args.lines * line_w
    t = {"A": t_lines, "C": t_lines, "B": whole(t_lines, layer)}
    t_max = max(t.values())
    length = args.length_over_thickness * t_lines  # the root to the nose
    return {"line_width": line_w, "layer": layer, "gap_side": gap_side,
            "t": t, "t_max": t_max, "length": length,
            # A fillet of half the thickness: the hook generator's, which
            # keeps the concentration near 1.4 and mesh-independent.
            "r_root": {k: 0.5 * v for k, v in t.items()},
            # The nose's flat top, where the tooth bears: two wall lines.
            "land": 2.0 * line_w,
            "insertion_deg": args.insertion_deg,
            "retention_deg": args.retention_deg,
            "engrave": 2.0 * layer, "slender": slender,
            "base_over_length": args.base_over_length}


def nose(s, row, p):
    """The x of the nose's four corners for a nose `p` proud of the beam:
    where the catch face starts, the land's two ends, the tip."""
    half = s["land"] / 2.0
    x_c, x_r = s["length"] - half, s["length"] + half
    return (x_c - p / math.tan(math.radians(s["retention_deg"])), x_c, x_r,
            x_r + p / math.tan(math.radians(s["insertion_deg"])))


def outline(s, row, p):
    """One hook as a closed polygon (x, v), counter-clockwise, with the
    radius each corner is rounded to. Its back is one flat face from the
    base's rear to the tip: what lies on the bed in row B, and what the
    gauge's wall bears on. The one re-entrant corner is the root, on the
    nose's side, which is the side the tooth stretches."""
    t, base, bh = s["t"][row], s["base"], s["base_h"]
    x_k, x_c, x_r, x_end = nose(s, row, p)
    return [((-base, 0.0), 0.0), ((x_end, 0.0), 0.0), ((x_end, t), 0.0),
            ((x_r, t + p), 0.0), ((x_c, t + p), 0.0), ((x_k, t), 0.0),
            ((0.0, t), s["r_root"][row]), ((0.0, bh), 0.0),
            ((-base, bh), 0.0)]


def lay_out(s, strain_per_mm, fractions, yield_pct):
    """The noses and the gauge, from the study's strain per mm: each hook's
    deflection for its strain, how proud its nose stands to be bent that
    far by the gauge's tooth, and the gauge's channel.

    The hook slides along the channel with its back on the far wall. The
    tooth stands on the near wall and leaves `D` to the far one, so a nose
    standing t + p off the hook's back is bent t + p - D, less what the
    hook's slack in the channel gives away: the tooth turns the hook until
    the base's rear meets the near wall, 2 gaps over the length of base
    still on the far wall, and that turn carries the nose off the tooth."""
    g = s["gap_side"]
    targets = [f * yield_pct for f in fractions]
    y = {row: [e / strain_per_mm[row] for e in targets] for row in ROWS}
    y_max = max(max(v) for v in y.values())
    clear = 2.0 * g  # a straight beam passes the tooth, wherever the base is
    reach = s["t_max"] + clear  # D, the far wall to the tooth's top
    tilt = 0.0
    for _ in range(50):  # the turn depends on the stroke, and it on the nose
        p_max = y_max + (reach - min(s["t"].values())) + tilt
        # The base's shoulder stands past the tallest nose, so the base and
        # not a nose rides the near wall.
        shoulder = max(s["t_max"], p_max + s["t_max"] / 2.0)
        tip = max(nose(s, row, p_max)[3] for row in ROWS)
        base = s["base_over_length"] * s["length"]
        # Stood on its end (row C), a hook is as deep and as wide as its
        # height over the slender ratio asks, with room to spare.
        stand = (base + tip) / (0.85 * s["slender"])
        base_h = max(s["t_max"] + shoulder, stand)
        tooth_h = base_h + 2.0 * g - reach
        # The tooth's top is centred at x_t, clear of the longest nose's tip
        # when the hook lies at the channel's end.
        x_t = base + tip + tooth_h + s["land"] / 2.0 + g
        stroke = x_t - s["length"] - base
        # The far wall steps back where the root is when the longest nose
        # first meets the tooth, and a beam's thickness sooner: the beam
        # has room to bend all the way to its root, and as much of the base
        # as can be is still on the wall to guide it.
        x_rec = x_t - tip - s["t_max"]
        on_wall = x_rec - stroke
        if on_wall <= s["length"]:
            raise SystemExit(
                "snap_coupon: the base is too short to guide the hook past "
                f"the tooth ({fmt(on_wall)} mm of it left on the wall); "
                "raise --base-over-length")
        new = 2.0 * g * (x_t - x_rec) / on_wall
        if abs(new - tilt) < 1e-9:
            break
        tilt = new
    proud = {row: [v + (reach - s["t"][row]) + tilt for v in y[row]]
             for row in ROWS}
    s.update({"base": base, "base_h": base_h,
              "shoulder": base_h - s["t_max"]})
    # Half the beam's length wide, or what standing asks.
    s["width"] = whole(max(s["length"] / 2.0, stand), s["layer"])
    gauge = {"reach": reach, "tooth_h": tooth_h, "x_t": x_t, "x_rec": x_rec,
             "recess": 2.0 * y_max + 2.0 * g,
             "channel_w": base_h + 2.0 * g,
             "x_end": x_t + s["land"] / 2.0 + tooth_h
             + (tip - s["length"]) + s["t_max"],
             "wall": 1.5 * s["t_max"], "floor": s["t_max"],
             "depth": s["width"] + s["layer"], "tilt": tilt,
             "stroke": stroke}
    return targets, y, proud, gauge


# --- geometry -------------------------------------------------------------

def plane(row, origin, at=(0.0, 0.0, 0.0)):
    """The profile plane of a hook of `row` whose root's back corner is at
    `origin`: u = the hook's x, v its v, the normal its width. `at` is a
    point in the hook's own axes the plane passes through instead."""
    f = ROWS[row]
    w = cross(f["x"], f["v"])
    o = [origin[k] + at[0] * f["x"][k] + at[1] * f["v"][k] + at[2] * w[k]
         for k in range(3)]
    return {"origin": o, "normal": list(w), "uAxis": list(f["x"])}, w


def hook(d, s, row, p, origin, name, label=None, lie=None):
    """One hook of `row`'s thickness: its profile extruded across its
    width, and its label cut into the face that prints facing up or out.
    It lies as its row prints unless `lie` names another row's way.
    Returns the body's id."""
    pl, w = plane(lie or row, origin)
    sk = check(d.call("add_feature", feature={
        "type": "Sketch", "name": f"{name} profile", "plane": pl,
        "entities": rounded(outline(s, row, p))}), f"{name} profile")
    body = check(d.call("add_feature", feature={
        "type": "Extrude", "name": name, "sketch_id": sk["id"],
        "distance": s["width"], "mode": "new_body"}), name)["id"]
    if label is None:
        return body
    # The label is cut into a face that prints facing UP: a letter cut into
    # a wall has a ceiling over every stroke.
    f = ROWS[row]
    if row == "A":
        # The profile's far face. u along the hook, v the hook's v.
        face = plane(row, origin, (0.0, 0.0, s["width"]))[0]
        room, centre = s["base_h"], (-s["base"] / 2.0, s["base_h"] / 2.0)
    elif row == "B":
        # The shoulder's top. u along the hook, v back across its width
        # (v cross x = -w).
        face = {"origin": [origin[k] + s["base_h"] * f["v"][k]
                           for k in range(3)],
                "normal": list(f["v"]), "uAxis": list(f["x"])}
        room, centre = s["width"], (-s["base"] / 2.0, -s["width"] / 2.0)
    else:
        # The shoulder's front, beside the beam: the only face of a hook on
        # its end that looks up. u across the width, v down the shoulder
        # toward the beam (x cross w = -v).
        clear = s["t"][row] + s["r_root"][row]
        room = min(s["base_h"] - clear, s["width"] / 2.0)
        face = {"origin": list(origin), "normal": list(f["x"]),
                "uAxis": list(w)}
        centre = (s["width"] / 2.0, -(clear + (s["base_h"] - clear) / 2.0))
    height = 0.5 * room
    anchor = [centre[0], centre[1] + height / 2.0]
    tk = check(d.call("add_feature", feature={
        "type": "Sketch", "name": f"{name} label", "plane": face,
        "entities": [{"type": "text", "text": label, "font": "sans",
                      "height": height,
                      "anchor": anchor,
                      "halign": "center", "valign": "top"}]}),
        f"{name} label")
    check(d.call("add_feature", feature={
        "type": "Extrude", "name": f"{name} engraved", "mode": "cut",
        "sketch_id": tk["id"], "distance": s["engrave"], "reversed": True}),
        f"{name} engraved")
    return body


def gauge(d, s, g, origin):
    """The gauge: a block with the channel cut down into it. In its own
    axes x runs along the channel and v across it, the far wall at v = 0."""
    wall, top = g["wall"], g["floor"] + g["depth"]
    x0, x1 = -wall, g["x_end"] + wall
    v0, v1 = -g["recess"] - wall, g["channel_w"] + wall

    def at(x, v):
        return [origin[0] + x, origin[1] + v]

    def loop(points):
        return [line(at(*points[i]), at(*points[(i + 1) % len(points)]))
                for i in range(len(points))]

    sk = check(d.call("add_feature", feature={
        "type": "Sketch", "name": "gauge outline",
        "plane": {"origin": [0.0, 0.0, 0.0], "normal": [0.0, 0.0, 1.0],
                  "uAxis": [1.0, 0.0, 0.0]},
        "entities": loop([(x0, v0), (x1, v0), (x1, v1), (x0, v1)])}),
        "gauge outline")
    body = check(d.call("add_feature", feature={
        "type": "Extrude", "name": "gauge", "sketch_id": sk["id"],
        "distance": top, "mode": "new_body"}), "gauge")["id"]
    half, th, cw = s["land"] / 2.0, g["tooth_h"], g["channel_w"]
    channel = [(0.0, 0.0), (g["x_rec"], 0.0), (g["x_rec"], -g["recess"]),
               (g["x_end"], -g["recess"]), (g["x_end"], cw),
               (g["x_t"] + half + th, cw), (g["x_t"] + half, g["reach"]),
               (g["x_t"] - half, g["reach"]), (g["x_t"] - half - th, cw),
               (0.0, cw)]
    ck = check(d.call("add_feature", feature={
        "type": "Sketch", "name": "gauge channel",
        "plane": {"origin": [0.0, 0.0, top], "normal": [0.0, 0.0, 1.0],
                  "uAxis": [1.0, 0.0, 0.0]},
        "entities": loop(channel)}), "gauge channel")
    check(d.call("add_feature", feature={
        "type": "Extrude", "name": "gauge channel cut", "mode": "cut",
        "sketch_id": ck["id"], "distance": g["depth"], "reversed": True}),
        "gauge channel cut")
    return body, (x1 - x0, v1 - v0, top)


# --- the study ------------------------------------------------------------

def pick(faces, s, row, p):
    """The study hook's faces, found by shape and place: the base's rear
    and shoulder (held), the nose's land (loaded) and the root fillet."""
    t, r = s["t"][row], s["r_root"][row]
    rear, shoulder, land, root = [], [], [], []
    for f in faces:
        x, v, _ = f["centroid"]
        if f["kind"] == "plane" and abs(x + s["base"]) < 1e-6:
            rear.append(f["name"])
        elif f["kind"] == "plane" and abs(v - s["base_h"]) < 1e-6:
            shoulder.append(f["name"])
        elif f["kind"] == "plane" and abs(v - (t + p)) < 1e-6 and \
                abs(x - s["length"]) < s["land"]:
            land.append(f["name"])
        elif f["kind"] == "cylinder" and abs(f.get("radius", 0) - r) < 1e-6:
            root.append(f["name"])
    if not (len(rear) == len(shoulder) == len(land) == len(root) == 1):
        raise SystemExit(f"snap_coupon: expected one rear face, one "
                         f"shoulder, one land and one root fillet; found "
                         f"{rear}, {shoulder}, {land}, {root}")
    return rear[0], shoulder[0], land[0], root[0]


def run_study(d, sid):
    run = d.call("run_study", study=sid, **{"async": True})
    while d.call("study_status", study=sid).get("running"):
        time.sleep(0.5)
    st = d.call("study_status", study=sid)
    if st.get("error") or not st.get("has_results"):
        raise SystemExit(f"snap_coupon: the study did not solve: {st}")
    st["reused"] = bool(run.get("reused"))
    return st


def study(d, s, row, p, material):
    """What one newton on the nose does to a hook of `row`'s thickness: how
    far the land moves and the root fillet's largest principal strain, at
    two meshes. Linear static, so the strain per mm of deflection is the
    one over the other, whatever the modulus."""
    name = f"snap study {ROWS[row]['flex']}"
    d.call("add_part", name=name)
    body = hook(d, s, row, p, (0.0, 0.0, 0.0), "hook", lie="A")
    d.call("set_material", feature_id=body, material=material)
    geo = d.call("check_geometry")
    if geo["receipt"]["standing"] != "verified":
        raise SystemExit(f"snap_coupon: the study hook is not verified: "
                         f"{geo}")
    faces = d.call("list_elements")["bodies"][0]["faces"]
    rear, shoulder, land, root = pick(faces, s, row, p)
    st = d.call("add_study", type="static", name="one newton on the nose")
    sid = st.get("id", st.get("study"))
    for face in (rear, shoulder):
        d.call("add_load", study=sid, type="fixed", face=face)
    d.call("add_load", study=sid, type="force", face=land, magnitude=1.0,
           direction=[0.0, -1.0, 0.0])
    t, r = s["t"][row], s["r_root"][row]
    # Two meshes: the beam's thickness over the stiff base with the root
    # fillet at a quarter of its radius, then both halved.
    coarse = (t, r / 4.0)
    solves = []
    for k, (size, fine) in enumerate([coarse,
                                      (coarse[0] / 2.0, coarse[1] / 2.0)]):
        d.call("set_study", study=sid, mesh_size=size)
        if k:
            d.call("remove_refinement", study=sid, face=root)
        d.call("add_refinement", study=sid, face=root, size=fine)
        t0 = time.perf_counter()
        ran = run_study(d, sid)
        nose_moved = d.call("probe_study", study=sid, face=land)
        at_root = d.call("probe_study", study=sid, face=root)
        if "principal_strain_max_pct" not in at_root:
            raise SystemExit("snap_coupon: the study gives no strain at the "
                             f"root: {at_root.get('strain_unavailable')}")
        moved = abs(nose_moved["translation_mm"][1])
        solves.append({
            "mesh_size_mm": size, "root_size_mm": fine,
            "seconds": time.perf_counter() - t0, "solver": ran.get("solver"),
            "nodes": d.call("study_results", study=sid)["nodes"],
            "deflection_mm_per_n": moved,
            "root_strain_pct_per_n": at_root["principal_strain_max_pct"],
            "strain_pct_per_mm": at_root["principal_strain_max_pct"] / moved})
        print(f"  {name}, mesh {size:.2f} mm (root {fine:.2f}): "
              f"{solves[-1]['nodes']} nodes, "
              f"{solves[-1]['strain_pct_per_mm']:.3f} % per mm")
    fine_k = solves[1]["strain_pct_per_mm"]
    moved = abs(fine_k - solves[0]["strain_pct_per_mm"]) / fine_k
    # Against the beam formula, eps = 1.5 t y / L^2: the fillet raises it by
    # its concentration, and a ratio far from a filleted root's means a
    # wrong load or support, not a sharper fillet.
    formula = 150.0 * t / s["length"] ** 2
    kt = fine_k / formula
    print(f"  {name}: {fine_k:.3f} % per mm at the nose, {kt:.2f} times the "
          f"beam formula's {formula:.3f}; moved {moved * 100:.1f} % coarse "
          f"to fine")
    if moved > CONVERGED:
        raise SystemExit(f"snap_coupon: the root strain moved "
                         f"{moved * 100:.0f} % between meshes; not converged")
    if not 0.8 <= kt <= 2.0:
        raise SystemExit(f"snap_coupon: the root strain is {kt:.2f} times "
                         f"the beam formula's; a filleted root on a short "
                         f"beam is 1.0-1.5")
    return {"strain_pct_per_mm": fine_k, "formula_pct_per_mm": formula,
            "concentration": kt, "convergence": moved,
            "n_per_mm": 1.0 / solves[1]["deflection_mm_per_n"],
            "solves": solves}


# --- the coupon -----------------------------------------------------------

def build_coupon(d, s, g, proud, targets, name, proc):
    """Every hook where it prints, and the gauge beside them. Returns the
    pieces as the receipt lists them."""
    d.call("add_part", name=name)
    d.call("set_print_process", **proc)
    apart = s["base_h"]  # between pieces: a base's depth
    base, w, bh = s["base"], s["width"], s["base_h"]
    pieces, x0, deep = [], 0.0, 0.0
    for row in ROWS:
        tip = max(nose(s, row, p)[3] for p in proud[row])
        for i, (p, eps) in enumerate(zip(proud[row], targets)):
            label = f"{row}{eps:.1f}"
            if row == "A":
                origin = (x0 + base, i * (bh + apart), 0.0)
            elif row == "B":
                origin = (x0 + base, i * (w + apart) + w, 0.0)
            else:
                origin = (x0 + i * (bh + apart), w, base)
            body = hook(d, s, row, p, origin, f"hook {label}", label)
            pieces.append({"row": row, "label": label, "strain_pct": eps,
                           "proud_mm": p, "origin": list(origin),
                           "body": body})
        if row == "C":
            x0 += len(targets) * (bh + apart)
            deep = max(deep, w)
        else:
            x0 += base + tip + apart
            deep = max(deep, len(targets) * ((bh if row == "A" else w)
                                             + apart))
    _, box = gauge(d, s, g, (g["wall"], deep + apart + g["recess"]
                             + g["wall"], 0.0))
    return pieces, box


def print_job(d, prof, proc, name, out):
    """The coupon's print job: a plate part with a Derived copy of it in
    the middle of the profile's bed, checked there, then the job. Only with
    a profile that states a bed: the built-in table is no printer."""
    if not prof.get("bed_mm"):
        return {"skipped": "the print profile states no bed"}
    box = d.call("mass_properties", part=name)["bbox_mm"]
    bed = prof["bed_mm"]
    at = [bed[k] / 2.0 - (box["min"][k] + box["max"][k]) / 2.0
          for k in range(2)] + [0.0]
    ids = {p["name"]: p["id"] for p in d.call("list_parts")["parts"]}
    plate = f"{name} plate"
    d.call("add_part", name=plate)
    d.call("set_print_process", **proc)
    check(d.call("add_feature", feature={
        "type": "Derived", "name": name, "source_part": ids[name],
        "reference": False,
        "placement": {"position": at, "orientation": [0, 0, 0, 1]}}),
        "the coupon on its plate")
    check_print(d, f"{name} on the bed", need=("bed", "shells", "bed_fit"),
                quiet=True)
    r = job_receipt(export_print_job(d, [(plate, name)],
                                     out / f"{name}_job.3mf",
                                     prof["material"]))
    d.call("set_active_part", part=name)
    return r


def along(force, deg, mu):
    """The push along the channel that carries a nose face at `deg` from
    the beam's axis over the tooth against `force` across it, with
    friction: W = P (mu + tan a) / (1 - mu tan a). None when the face
    locks (the denominator gone)."""
    ta = math.tan(math.radians(deg))
    return force * (mu + ta) / (1.0 - mu * ta) if mu * ta < 1.0 else None


def card(s, g, studies, pieces, targets, y, prof, mat, snaps, mu):
    """The test card: what to do with the print, and the table to fill."""
    def newtons(v):
        return "locks" if v is None else f"{v:.0f}"

    rows = []
    for pc in pieces:
        row, i = pc["row"], targets.index(pc["strain_pct"])
        bend = y[row][i]
        st = studies[row]
        slope = math.degrees(1.5 * bend / s["length"])
        force = bend * st["n_per_mm"]
        rows.append(f"| {pc['label']} | {ROWS[row]['what']} | "
                    f"{pc['strain_pct']:.2f} | {bend:.2f} | "
                    f"{newtons(along(force, s['insertion_deg'], mu))} | "
                    f"{newtons(along(force, s['retention_deg'], mu))} | "
                    f"{slope:.0f} | | | |")
    yield_pct = mat["yield_strain_pct"]
    table = "\n".join(rows)
    return f"""# Snap coupon: {prof['name']}

{len(pieces)} hooks and a gauge. Each hook is engraved with its row and the
strain at its root, in percent, when the gauge's tooth bends its nose. The
material's elongation at yield is {yield_pct:g} % ({mat['yield_strain_source']}).

## What to do

1. Lay a hook in the gauge's channel, its flat back against the wall with
   the step in it, its nose toward the tooth, its base at the channel's end.
2. Push it along the channel until the nose has passed the tooth, then pull
   it back until it has passed again. That is two snaps.
3. Do it {snaps} times for each hook, starting with the lowest strain of a
   row. Look at the root, where the beam meets the base on the nose's side,
   after each: a white line is the plastic starting to craze; a crack ends
   that hook.
4. Fill in the table.

The largest strain of a row whose hook came through {snaps} snaps with no
crack and no white line is that way of printing's permissible strain.
Record rows A and B (row C is the control: it is expected to break low,
which is why a hook is not printed standing up):

    python3 generators/snap_coupon/build.py --record --profile "{prof['name']}" \\
        --in-layer-pct <row A> --across-layers-pct <row B> --snaps {snaps}

## The hooks

Beam {fmt(s['length'])} mm from the root to the nose, {fmt(s['t']['A'])} mm
thick in rows A and C ({fmt(s['t']['B'])} in row B), {fmt(s['width'])} mm
wide, root fillet half the thickness. The push and the pull are along the
channel, from the linear force at the material's initial modulus (an upper
bound near yield) and a friction of {mu:g}, which nobody measured. The tip
slope says how far the hook is bent from where a linear study holds.

| hook | printed | root strain % | nose bent mm | push N | pull N | tip slope deg | snaps survived | white line at | cracked at |
|---|---|---|---|---|---|---|---|---|---|
{table}

## What the numbers rest on

- The strain per mm at the nose is a static study's, at the root fillet:
  {studies['A']['strain_pct_per_mm']:.3f} % per mm in rows A and C
  ({studies['A']['concentration']:.2f} times the beam formula) and
  {studies['B']['strain_pct_per_mm']:.3f} in row B. It moved
  {max(st['convergence'] for st in studies.values()) * 100:.1f} % between
  two meshes.
- How far the tooth bends a nose rests on the profile's gap,
  {fmt(s['gap_side'])} mm a side: the hook has that much slack in the
  channel, and {fmt(g['tilt'])} mm of every nose is there to take it up.
  If the gap is not this printer's, measure it first
  (generators/print_coupon.py). To check a hook, measure across its back
  and its nose with calipers, and the channel from the stepped wall to the
  tooth ({fmt(g['reach'])} mm as modelled): the nose is bent by the
  difference, less {fmt(g['tilt'])} mm.
- The strains are the elastic ones. Past yield the root is bent as far but
  the plastic takes it differently; that is what the print is for.
"""


def record(d, args):
    """Keep what the coupon measured on the profile."""
    mine = {p["name"]: p for p in d.call("list_print_profiles")["profiles"]}
    if not args.profile or args.profile not in mine:
        raise SystemExit("snap_coupon --record: --profile names one of your "
                         f"print profiles ({', '.join(sorted(mine)) or 'none'})")
    if args.in_layer_pct is None and args.across_layers_pct is None:
        raise SystemExit("snap_coupon --record: nothing to record — pass "
                         "--in-layer-pct (row A), --across-layers-pct "
                         "(row B), or both")
    for flag, v in (("--in-layer-pct", args.in_layer_pct),
                    ("--across-layers-pct", args.across_layers_pct)):
        if v is not None and not v > 0.0:
            raise SystemExit(f"snap_coupon --record: {flag} is a strain in "
                             f"percent, more than 0")
    if args.snaps < 1:
        raise SystemExit("snap_coupon --record: --snaps counts the snaps "
                         "each hook took, 1 or more")
    out = profile_to_save(mine[args.profile])
    said = []
    for key, v, what in (
            ("snap_strain_in_layer_pct", args.in_layer_pct,
             "in the layer plane"),
            ("snap_strain_across_layers_pct", args.across_layers_pct,
             "across the layers")):
        if v is not None:
            out[key] = v
            said.append(f"{what} {v:g} %")
        elif key in out:
            said.append(f"{what} {out[key]:g} % (kept)")
    when = datetime.date.today().isoformat()
    out["snap_strain_source"] = (
        f"snap_coupon {when}, {args.snaps} snaps each: "
        + ", ".join(said) + (f"; {args.note}" if args.note else ""))
    saved = d.call("save_print_profile", profile=out)
    print(f"snap_coupon: recorded in '{saved['name']}': "
          f"{saved['snap_strain_source']}")
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--port", type=int)
    ap.add_argument("--fresh", action="store_true",
                    help="start a new project first (an untitled scratch "
                         "one is discarded; a saved one with unsaved work "
                         "refused)")
    ap.add_argument("--profile", default=None,
                    help="one of your print profiles (list_print_profiles), "
                         "which must state its line width and its layer")
    ap.add_argument("--fractions", default="0.5,0.75,1,1.25,1.5,2",
                    help="the root strains to print, as fractions of the "
                         "material's yield strain")
    ap.add_argument("--lines", type=int, default=4,
                    help="the beam's thickness in wall lines: a thicker "
                         "beam's nose is bent further, which a print's "
                         "scatter matters less to, and takes more force "
                         "than a thumb has")
    ap.add_argument("--friction", type=float, default=0.3,
                    help="the coefficient of friction the card's push and "
                         "pull forces assume, hook on gauge; not measured")
    ap.add_argument("--length-over-thickness", type=float, default=5.0,
                    help="the beam's length, root to nose, over its "
                         "thickness")
    ap.add_argument("--base-over-length", type=float, default=3.0,
                    help="the base's length over the beam's: what guides "
                         "the hook along the gauge")
    ap.add_argument("--insertion-deg", type=float, default=30.0,
                    help="the nose's ramp, from the beam's axis")
    ap.add_argument("--retention-deg", type=float, default=40.0,
                    help="the nose's catch face, from the beam's axis: "
                         "under 45 so it prints standing up and the hook "
                         "pulls back out")
    ap.add_argument("--name", default="snap_coupon")
    ap.add_argument("--out", default=None)
    ap.add_argument("--record", action="store_true",
                    help="keep the strains the print survived on --profile")
    ap.add_argument("--in-layer-pct", type=float, default=None,
                    help="--record: the largest strain row A survived, %%")
    ap.add_argument("--across-layers-pct", type=float, default=None,
                    help="--record: the largest strain row B survived, %%")
    ap.add_argument("--snaps", type=int, default=10,
                    help="how many snaps each hook takes (the card), or "
                         "took (--record)")
    ap.add_argument("--note", default=None,
                    help="--record: anything else the source should say")
    args = ap.parse_args()
    out = Path(args.out) if args.out else OUT

    d = connect(args.port)
    if args.record:
        return record(d, args)
    if args.fresh:
        fresh_project(d)
    prof = next((p for p in d.call("list_print_profiles")["profiles"]
                 if p["name"] == args.profile), None)
    if prof is None:
        raise SystemExit("snap_coupon: --profile names one of your print "
                         "profiles; the built-in table states no line width "
                         "and no layer to make a beam of "
                         "(generators/print_coupon.py --seed installs two)")
    for key in ("line_width_mm", "layer_height_mm"):
        if not prof.get(key):
            raise SystemExit(f"snap_coupon: the profile '{prof['name']}' "
                             f"states no {key}: a printed beam is a whole "
                             f"number of lines one way and layers the other")
    try:
        fractions = sorted(float(f) for f in args.fractions.split(","))
    except ValueError:
        raise SystemExit("snap_coupon: --fractions is numbers with commas "
                         "between, e.g. 0.5,1,1.5")
    if not fractions or fractions[0] <= 0.0:
        raise SystemExit("snap_coupon: --fractions are more than 0")
    mats = d.call("describe", area="materials")["materials"]
    mat = mats.get(prof["material"], {})
    if not mat.get("yield_strain_pct"):
        known = sorted(k for k, v in mats.items()
                       if v.get("yield_strain_pct"))
        raise SystemExit(f"snap_coupon: {prof['material']} has no yield "
                         f"strain in the material library to step the "
                         f"hooks across; these do: {', '.join(known)}")
    proc = {"profile": prof["name"]}
    s = sizes(prof, None, args, slender_ratio(prof))
    # The gap at the size that slides: the base in the channel.
    s["gap_side"] = d.call("print_allowance", kind="gap",
                           size_mm=2.0 * s["t_max"],
                           **proc)["allowance_mm"] / 2.0
    print(f"snap_coupon: {prof['name']}, {prof['material']} (yield strain "
          f"{mat['yield_strain_pct']:g} %), beam {fmt(s['length'])} x "
          f"{fmt(s['t']['A'])} mm, gap {fmt(s['gap_side'])} mm a side")

    # The study wants a hook before the hooks can be sized: the strain per
    # mm at the nose does not depend on how proud the nose stands, so a
    # nose of the beam's own thickness stands in.
    first = {row: 150.0 * s["t"][row] / s["length"] ** 2 for row in ROWS}
    lay_out(s, first, fractions, mat["yield_strain_pct"])
    studies = {}
    for row in ("A", "B"):
        same = next((k for k in studies
                     if abs(s["t"][k] - s["t"][row]) < 1e-9), None)
        studies[row] = (studies[same] if same else
                        study(d, s, row, s["t"][row], prof["material"]))
    studies["C"] = studies["A"]
    per_mm = {row: studies[row]["strain_pct_per_mm"] for row in ROWS}
    base_h = s["base_h"]
    targets, y, proud, g = lay_out(s, per_mm, fractions,
                                   mat["yield_strain_pct"])
    if abs(s["base_h"] - base_h) > 1e-9:
        # The study's hook had the first guess's base; the root does not
        # see the shoulder's height, so only the receipt says so.
        print(f"  the base is {fmt(s['base_h'])} mm deep with the study's "
              f"strain (the study's hook: {fmt(base_h)})")

    pieces, box = build_coupon(d, s, g, proud, targets, args.name, proc)
    geo = d.call("check_geometry")
    if geo["receipt"]["standing"] != "verified":
        raise SystemExit(f"snap_coupon: the coupon is not verified: {geo}")
    # Every hook is declared to bend, at its own root strain, so the flex
    # item judges each by how its row lies: rows A and B have their beams
    # in the bed's plane and must pass; row C stands its beams up the
    # print direction and must FAIL, which is what it is printed to show.
    flex = [{"member": pc["label"], "body": pc["body"],
             "axis": list(ROWS[pc["row"]]["x"]),
             "bends": list(ROWS[pc["row"]]["v"]),
             "root_strain_pct": pc["strain_pct"]} for pc in pieces]
    pr = check_print(d, args.name, quiet=True, flex=flex,
                     need=tuple(k for k in COUPON_ITEMS if k != "flex"))
    if pr["shells"]["expected"] != len(pieces) + 1:
        raise SystemExit(f"snap_coupon: {len(pieces)} hooks and a gauge, "
                         f"but {pr['shells']['expected']} bodies")
    over = {m["member"] for m in pr["flex"]["members"] if m["over"]}
    control = {pc["label"] for pc in pieces if pc["row"] == "C"}
    if over != control or len(pr["flex"]["members"]) != len(pieces):
        raise SystemExit(
            "snap_coupon: the flex item must fail every upright hook and "
            f"no other; it failed {sorted(over)} of "
            f"{len(pr['flex']['members'])} judged")
    print(f"  flex: the {len(control)} hooks of row C fail it, as a hook "
          f"stood up the print direction must; rows A and B pass")
    out.mkdir(parents=True, exist_ok=True)
    d.call("export_stl", path=str(out / f"{args.name}.stl"))
    job = print_job(d, prof, proc, args.name, out)
    d.call("save_project", path=str(out / f"{args.name}.lob"))
    receipt = {"profile": prof["name"], "material": prof["material"],
               "yield_strain_pct": mat["yield_strain_pct"],
               "yield_strain_source": mat["yield_strain_source"],
               "sizes": s, "gauge": g, "friction_assumed": args.friction, "gauge_box_mm": list(box),
               "studies": {row: studies[row] for row in ("A", "B")},
               "hooks": [dict(pc, flex=ROWS[pc["row"]]["flex"],
                              deflection_mm=y[pc["row"]][
                                  targets.index(pc["strain_pct"])])
                         for pc in pieces],
               "print": print_receipt(pr), "job": job}
    (out / f"{args.name}.json").write_text(json.dumps(receipt, indent=1))
    (out / f"{args.name}_card.md").write_text(
        card(s, g, studies, pieces, targets, y, prof, mat, args.snaps,
             args.friction))
    for row in ROWS:
        print(f"  row {row}, {ROWS[row]['what']}: "
              + ", ".join(f"{e:.2f} % at {b:.2f} mm"
                          for e, b in zip(targets, y[row])))
    print(f"snap_coupon: {len(pieces)} hooks and a gauge, every print "
          f"check passed but row C's flex")
    print(f"snap_coupon: done -> {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
