# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The frame's bolted joints, the harness's anchors and the head
restraint's plate by hand (docs/plans/fs-coverage.md D2, D3): each one's
CAPACITY against the rule's load, where the beam study (fs_frame_beam)
gives the demand the frame's members see.

- T 3.16.1: "each attachment point between the two parts must be able to
  carry a load of 30 kN in any direction". Every bolted member end of the
  frame (fs_frame.is_bolted: the main hoop braces, the rear bay's bolted
  top, the harness plane's V, the harness struts) is a spigot joint: the
  member's end slides into a 4130 sleeve welded to the node and a bolt
  crosses both on the tube's centreline, in double shear. Along the tube
  the bolt's two shear planes, the bearing and the tear-out of both
  tubes' walls at the holes and the sleeve's weld carry the load; across
  it (any direction square to the tube) the member bears in the sleeve
  and the sleeve's weld carries it. T 3.16.4: one M10 8.8 on the
  centreline for hoop bracing and its supports; every other bolted
  primary-structure attachment two M8 8.8 (T 3.16.3) with ISO 7093-1
  washers (the rule's 2 mm steel backing plates are the sleeve's wall
  and the washers: no laminate).
- T 4.5.3: 13 kN at each shoulder and lap attachment (19.5 kN at the lap
  eye, where the anti-submarine strap is sewn to the lap belt: T 4.5.4);
  T 4.5.2: a harness fastened to the primary structure with brackets
  uses two M8 8.8 or stronger fasteners.
- T 5.7.3: 890 N rearward at any point of the head restraint, its plate
  and its mounting: the corners of the plate are the worst points.

No app: the generator's numbers, labelled so. Allowables: the rules'
steel baseline (T 3.2.4: 305 MPa, 180 at welds) for the 4130 parts, bolts
by ISO 898-1 (8.8: 800 MPa ultimate, shear 0.6 of it on the stress area).
"""
import math

import fs_spec as S

FY = S.STEEL["yield_mpa"]               # 305, T 3.2.4 (4130 is better)
FY_W = S.STEEL["yield_welded_mpa"]      # 180 at a weld
TAU = FY / math.sqrt(3.0)               # shear yield, von Mises
TAU_W = FY_W / math.sqrt(3.0)
BOLT_FU = {"8.8": 800.0, "10.9": 1000.0}
AS = {"M8": 36.6, "M10": 58.0, "M12": 84.3, "7/16 UNF": 76.3}  # mm^2
D = {"M8": 8.0, "M10": 10.0, "M12": 12.0, "7/16 UNF": 11.11}
D0 = {"M8": 8.4, "M10": 10.5, "M12": 13.0, "7/16 UNF": 11.5}

RULE_N = 30000.0

# the joints' strengths: T 3.2.4's for joint calculations (welded 180 /
# 300 MPa) where a weld is within reach, the continuous ones (305 / 365)
# away from it; a capacity is the ultimate's (the load it carries without
# failing), bearing 2.5 x Su x d x t (EN 1993-1-8's, its end and edge
# distances over 3 d0)
SU, SU_W = 365.0, 300.0

# the spigot joints: the member's end carries a 4130 insert (a solid bar
# turned to its bore, welded round the tube's end), the sleeve (a short
# 4130 tube over the member, welded round its foot to the node) takes it,
# and the bolts cross both on the centreline, MOUTH from the sleeve's
# mouth and clear of its foot's weld
SLEEVE = {"od_over": 6.4, "wall": 2.4, "length": 60.0, "mouth": 25.0,
          "weld_leg": 3.0}


def bolt_shear(size, planes, grade="8.8"):
    """A bolt's shear capacity over `planes` (the stress area: the thread
    in the plane, the worst case)."""
    return planes * 0.6 * BOLT_FU[grade] * AS[size]


def spigot(member, size, n_bolts):
    """The capacity of one spigot joint, along and across the member, by
    each mode; returns the rows and the least."""
    od, t = member["od"], member["wall"]
    so, st = od + SLEEVE["od_over"], SLEEVE["wall"]
    d, d0 = D[size], D0[size]
    em = SLEEVE["mouth"]
    weld = math.pi * so * 0.7 * SLEEVE["weld_leg"] * SU_W / math.sqrt(3.0)
    a_m = math.pi / 4.0 * (od ** 2 - (od - 2 * t) ** 2)
    along = {
        "bolts in double shear": n_bolts * bolt_shear(size, 2),
        "bolts bearing in the insert": n_bolts * 2.5 * SU * d * (od - 2 * t),
        "sleeve wall bearing (both walls)": n_bolts * 2 * 2.5 * SU * d * st,
        "sleeve tear-out to its mouth": n_bolts * 2 * 2 * (em - d0 / 2.0)
        * st * SU / math.sqrt(3.0),
        "member in tension at its insert's weld": a_m * SU_W,
        "sleeve's foot weld in shear": weld}
    # across: the member bears in the sleeve over its length (the
    # projected area), the sleeve's foot weld. (The member's own section
    # past the sleeve is the member's: the beam study's, not the
    # attachment's)
    across = {
        "member bearing in the sleeve": 2.5 * SU * od * SLEEVE["length"]
        / 4.0,
        "sleeve's foot weld in shear": weld}
    return {"along": {k: round(v) for k, v in along.items()},
            "across": {k: round(v) for k, v in across.items()},
            "least_n": round(min(list(along.values()) +
                                 list(across.values()))),
            "limited_by": min(list(along.items()) + list(across.items()),
                              key=lambda kv: kv[1])[0]}


def joint_kind(m):
    """T 3.16.4 for the main hoop's bracing (one M10 on the centreline),
    T 3.16.3 for every other bolted primary-structure attachment (two M8
    8.8)."""
    if m["name"].startswith("MH brace"):
        return "M10", 1, "T 3.16.4: main hoop bracing, one M10 8.8 on the " \
            "tube's centreline"
    return "M8", 2, "T 3.16.3: two M8 8.8, ISO 7093-1 washers (" \
        f"{m.get('desc') or m['role']})"


def bolted_joints(g, is_bolted):
    """Every bolted member's two ends: their kind and capacity."""
    rows = []
    for m in g.members:
        if not is_bolted(m):
            continue
        size, n, why = joint_kind(m)
        c = spigot(m, size, n)
        rows.append({"member": m["name"], "tube": f"{m['od']}x{m['wall']}",
                     "ends": 2, "bolts": f"{n} x {size} 8.8", "rule": why,
                     **c, "pass": c["least_n"] >= RULE_N})
    worst = min(rows, key=lambda r: r["least_n"])
    # the negative control: the same member end as a single lug, its M10
    # in single shear (what the plan's D2 found the old row did not ask)
    ctrl = bolt_shear("M10", 1)
    return {"joints": rows, "count_ends": 2 * len(rows),
            "least_n": worst["least_n"], "least_at": worst["member"],
            "limited_by": worst["limited_by"],
            "pass": all(r["pass"] for r in rows),
            "negative_control": {"what": "one M10 8.8 in single shear (a "
                                 "lug and a tang)", "n": round(ctrl),
                                 "pass": ctrl >= RULE_N},
            "sleeve": SLEEVE,
            "how": "spigot joints: the member's end on a welded 4130 "
            "insert in a 4130 sleeve welded to the node, the bolts across "
            "both on the centreline in double shear; along the tube the "
            "bolts' shear, the bearing in the insert and the sleeve, the "
            "sleeve's tear-out to its mouth, the member in tension at its "
            "insert's weld and the sleeve's foot weld; across it the "
            "member's bearing in the sleeve and the weld; T 3.2.4's "
            "ultimates (365, 300 at a weld), bearing 2.5 Su d t, bolts 0.6 "
            "x 800 MPa on the stress area"}


# --- the harness's anchors (fs_safety) ---------------------------------------
def harness_anchors():
    import fs_safety as FS
    t = FS.SH_TAB_T
    # the shoulder tab: the strap's fitting on one face, the M12 in single
    # shear; the hole SH_HOLE_UP over the bar's axis, its top edge 20 mm
    # over the hole (the tab's outline); the tab welded round the bar's
    # top over 100 deg of its 25.4 mm (both faces)
    r_bar = 25.4 / 2.0
    weld_len = 2 * r_bar * math.radians(100.0)
    e_top = 20.0
    sh = {"M12 8.8 in single shear": bolt_shear("M12", 1),
          "tab bearing": 1.5 * FY * D["M12"] * t,
          "tab tear-out (to its top edge)": 2 * (e_top - D0["M12"] / 2.0)
          * t * TAU,
          "tab's weld to the bar (both faces, 3 mm legs)": 2 * weld_len
          * 0.7 * 3.0 * TAU_W}
    # the lap eye: a 7/16-20 UNF eye bolt in a 4130 boss 22 x 22 x 25
    # welded round its foot on the seat cross: the thread's shear area in
    # the boss (pi d 0.75 L, the internal thread's), the bolt's tension,
    # the boss's weld (its 88 mm perimeter, 4 mm legs)
    Lb = FS.BOSS[2]
    eye = {"thread shear in the boss": math.pi * D["7/16 UNF"] * 0.75 * Lb
           * 0.5 * TAU,
           "eye bolt (grade 8) on its stress area": 0.9 * 1034.0
           * AS["7/16 UNF"],
           "boss weld (88 mm round, 4 mm legs)": 2 * (FS.BOSS[0]
                                                      + FS.BOSS[1])
           * 0.7 * 4.0 * TAU_W}
    out = {"shoulder_tab": {"load_n": 13000.0,
                            "modes": {k: round(v) for k, v in sh.items()},
                            "least_n": round(min(sh.values()))},
           "lap_eye": {"load_n": 19500.0,
                       "modes": {k: round(v) for k, v in eye.items()},
                       "least_n": round(min(eye.values()))}}
    for k in out:
        out[k]["pass"] = out[k]["least_n"] >= out[k]["load_n"]
    out["how"] = "by hand, the rules' steel (T 3.2.4: 305 / 180 MPa at a " \
        "weld), bolts 0.6 x 800 MPa in shear; the shoulder's 13 kN (T " \
        "4.5.3), the lap's 19.5 kN with the anti-submarine strap on it " \
        "(T 4.5.4)"
    # T 4.5.2: brackets on the primary structure take the harness with two
    # M8 8.8 or stronger fasteners. The shoulder tabs are brackets welded
    # to the shoulder harness bar, and each takes its strap's bolt-in
    # fitting with ONE M12 8.8: one fastener, not two (one M12's shear
    # area, 84.3 mm^2, is over two M8's 73.2, but the rule counts). The
    # lap eyes are eye bolts in welded bosses: one 7/16 UNF each.
    out["t_4_5_2"] = {
        "shoulder": {"fasteners": 1, "size": "M12 8.8", "pass": False},
        "lap": {"fasteners": 1, "size": "7/16-20 UNF eye bolt",
                "pass": False},
        "pass": False,
        "reading": "T 4.5.2 read as written: a harness fastened to the "
        "primary structure through brackets uses two M8 8.8 or stronger "
        "fasteners at each bracket. Both anchors use one (a bolt-in "
        "fitting's M12, an eye bolt). One M12 is stronger than two M8 "
        "in shear (40.5 kN against 35.1), but the rule counts two. The "
        "fix: two-bolt fittings (Schroth's bolt-in plate for two M8) on "
        "tabs with two holes, or the straps wrapped round a welded bar, "
        "which needs no bracket; the eye bolts as T 4.5.1's alternative "
        "is for a monocoque only"}
    return out


# --- the head restraint's plate under 890 N at a corner (T 5.7.3) ----------
def head_restraint_corner(hr, fy=240.0):
    """The plate (6061-T6, fy 240) under 890 N at each corner of its
    surface: a cantilever from the nearest stand-off's edge, its width
    the 45 deg spread from the load to that edge (at least 2 x the arm),
    and at the top edge's middle between the stand-offs as a beam on
    them."""
    import fs_controls as C
    P = 890.0
    t = C.HR_PLATE_T
    pl = hr["plate"]
    rows = {}
    for yc in pl["y"]:
        for zc in pl["z"]:
            best = None
            for b in hr["brackets"]:
                dy = max(0.0, b["y"][0] - yc, yc - b["y"][1])
                dz = max(0.0, b["z"][0] - zc, zc - b["z"][1])
                arm = math.hypot(dy, dz)
                best = arm if best is None or arm < best else best
            w = max(2.0 * best, 10.0)
            sig = P * best / (w * t * t / 6.0)
            rows[f"corner y {yc:.0f} z {zc:.0f}"] = {
                "arm_mm": round(best, 1), "stress_mpa": round(sig, 1)}
    ys = sorted(0.5 * (b["y"][0] + b["y"][1]) for b in hr["brackets"])
    span = ys[-1] - ys[0] - (hr["brackets"][0]["y"][1]
                             - hr["brackets"][0]["y"][0])
    h = pl["z"][1] - pl["z"][0]
    sig_mid = P * span / 4.0 / (h * t * t / 6.0)
    rows["middle between the stand-offs"] = {"span_mm": round(span, 1),
                                             "stress_mpa": round(sig_mid,
                                                                 1)}
    worst = max(v["stress_mpa"] for v in rows.values())
    return {"rows": rows, "worst_mpa": worst, "yield_mpa": fy,
            "fos": round(fy / worst, 2), "pass": worst < fy,
            "how": "890 N at each corner of the plate: a cantilever from "
            "the nearest stand-off's edge, its width the load's 45 deg "
            "spread (2 x the arm); and between the stand-offs, a beam on "
            "them as wide as the plate; 6061-T6 fy 240 (the plate is "
            "bolted to its stand-offs: no weld)"}
