# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The front-left corner on the suspension: the machined upright, the motor
in its sleeve, bearings, hub, disc and caliper, placed in the car frame
on the suspension's front-left upright stand-in (fastened to it), so the
suspension's own heave and steer studies carry them. Then:

- T 2.6.4: every non-rotating part >= 5 mm from the rim, a clearance
  requirement over the heave and steer studies;
- the motor clear of the pushrod, the tie rod and the wishbones;
- T 7.3.4: the motor's scatter shield is the upright's 7075 sleeve (>= 2 mm
  of 6061-T6 equivalent, an expression requirement); T 7.3.2: the planetary's
  housing (the upright's 7075 wall round it) >= 3 mm.

Opens scratch/fs_ev/suspension.lob and saves the result as
scratch/fs_ev/corner_on_suspension.lob (the suspension's own receipt stays
the suspension's).
"""
import math
import time
from pathlib import Path

import numpy as np
from lobole.sdk import App, Plane

import corner_upright as U
import fs_corner as C
import fs_suspension as FS

OUT = Path(__file__).resolve().parent.parent.parent / "scratch" / "fs_ev"


def quat_from_basis(X, Y, Z):
    """(x, y, z, w) of the rotation whose columns are X, Y, Z."""
    R = np.column_stack([X, Y, Z])
    t = np.trace(R)
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        w, x = 0.25 * s, (R[2, 1] - R[1, 2]) / s
        y, z = (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s
    else:
        i = int(np.argmax(np.diag(R)))
        if i == 0:
            s = math.sqrt(1 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
            w, x = (R[2, 1] - R[1, 2]) / s, 0.25 * s
            y, z = (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s
        elif i == 1:
            s = math.sqrt(1 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
            w, x = (R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s
            y, z = 0.25 * s, (R[1, 2] + R[2, 1]) / s
        else:
            s = math.sqrt(1 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
            w, x = (R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s
            y, z = (R[1, 2] + R[2, 1]) / s, 0.25 * s
    return [float(x), float(y), float(z), float(w)]


def _ann(part, name, z0, z1, ro, ri):
    """An annulus about local Z from z0 to z1."""
    return U._revolve(part, name, [(ri, z0), (ro, z0), (ro, z1), (ri, z1)],
                      Plane.xz().json())


def spin_frame(part):
    """The frame the stand-in's `spin` frame is, in UPRIGHT LOCAL: the
    fastened mate then holds the part exactly where it was placed."""
    g, X, Y, Z = U.frame_vectors()
    x_car = FS.any_perp(g["axis"])
    x_loc = np.array([x_car @ X, x_car @ Y, x_car @ Z])
    U._add(part, {"type": "Frame", "name": "spin", "kind": "explicit",
                  "origin": [0, 0, 0], "z_axis": [0, 0, 1],
                  "x_axis": [float(c) for c in x_loc]})


def build_parts(app, pts):
    L = C.LAYOUT
    made = {}
    # the machined upright
    p = U.machined(app, pts, name="upright_mach_FL")
    spin_frame(p)
    made["upright_mach_FL"] = p
    # motor (envelope: OD from the thesis, LENGTH ESTIMATED), in the
    # upright's sleeve, which is its scatter shield (T 7.3.4)
    p = U.fresh_part(app, "motor_FL")
    r_m = C.MOTOR["od_mm"] / 2
    _ann(p, "motor housing", L["motor"][0], L["motor"][1], r_m, 0.0)
    spin_frame(p)
    made["motor_FL"] = p
    # bearings: SKF 61814-2RS1 inboard, 71816 CDGB/P4 outboard (envelopes)
    p = U.fresh_part(app, "bearings_FL")
    for nm, b, zz in (("inboard", C.BEARING_IN, L["bearing_in"]),
                      ("outboard", C.BEARING, L["bearing_out"])):
        _ann(p, f"bearing {nm}", zz[0], zz[1], b["D"] / 2, b["d"] / 2)
    p.material("steel")
    spin_frame(p)
    made["bearings_FL"] = p
    # hub = the carrier's output (rotating): its inboard boss in the
    # inboard bearing, the tube through the outboard one, the disc's and
    # the wheel's flanges
    p = U.fresh_part(app, "hub_FL")
    b_in, b = C.BEARING_IN, C.BEARING
    _ann(p, "inboard boss", L["bearing_in"][0], L["web"][1],
         b_in["d"] / 2, b_in["d"] / 2 - 6.0)
    _ann(p, "hub tube", L["carrier_plate"][0], L["hub_flange"][1],
         b["d"] / 2, b["d"] / 2 - 6.0)
    _ann(p, "disc flange", L["disc"][0] - 6.0, L["disc"][0], 62.0,
         b["d"] / 2 - 1)
    _ann(p, "wheel flange", L["hub_flange"][0], L["hub_flange"][1], 56.0,
         b["d"] / 2 - 1)
    p.material("aluminum_6061_t6")
    spin_frame(p)
    made["hub_FL"] = p
    # disc
    p = U.fresh_part(app, "disc_FL")
    _ann(p, "disc", L["disc"][0], L["disc"][1], C.DISC_OD / 2, 58.0)
    p.material("steel")
    spin_frame(p)
    made["disc_FL"] = p
    # caliper (ISR 22-049 envelope; length and width estimated): a C round
    # the disc, its two halves and the bridge over the disc's edge
    p = U.fresh_part(app, "caliper_FL")
    r1 = C.DISC_OD / 2 - C.CALIPER["swept_h"] - 4.0
    r2 = C.DISC_OD / 2 + C.CALIPER["over_disc_est"]
    zc = sum(L["disc"]) / 2
    half_w = C.CALIPER["width_est"] / 2
    r_mid = (r1 + r2) / 2
    ang = math.degrees(C.CALIPER["len_est"] / r_mid)
    pl = U.sector_plane(C.CALIPER_ANGLE_DEG - ang / 2)
    gap = C.DISC_T / 2 + 1.5
    for nm, zz in (("inboard half", (zc - half_w, zc - gap)),
                   ("outboard half", (zc + gap, zc + half_w))):
        U._revolve(p, nm, [(r1, zz[0]), (r2, zz[0]), (r2, zz[1]),
                           (r1, zz[1])], pl, ang)
    U._revolve(p, "bridge", [(C.DISC_OD / 2 + 2.0, zc - gap),
                             (r2, zc - gap), (r2, zc + gap),
                             (C.DISC_OD / 2 + 2.0, zc + gap)], pl, ang)
    p.material("aluminum_6061_t6")
    spin_frame(p)
    made["caliper_FL"] = p
    return made


def run(d, g_gear, clock):
    app = App(d)
    t0 = time.time()
    d.call("open_project", path=str(OUT / "suspension.lob"))
    pts = U.points(g_gear)
    made = build_parts(app, pts)
    clock("corner: parts", t0)
    t0 = time.time()
    asm = app.assembly("susp_front", create=False)
    asm.activate()
    occs = {o["name"]: o["id"] for o in
            d.call("list_occurrences")["occurrences"]}
    g, X, Y, Z = U.frame_vectors()
    q = quat_from_basis(X, Y, Z)
    new = {}
    for name in made:
        r = d.call("add_occurrence", part=name, name=name,
                   transform={"position": [float(c) for c in g["WC"]],
                              "orientation": q})
        new[name] = r["id"]
        d.call("add_mate", type="fastened", name=f"{name} on upright",
               a={"occurrence": occs["upright_FL"], "frame": "spin"},
               b={"occurrence": r["id"], "frame": "spin"}, flipped=False)
    sol = d.call("solve_assembly")
    clock("corner: placed", t0)
    studies = {s["name"]: s["id"] for s in
               d.call("list_motion_studies")["studies"]}
    asm_id = asm.id
    reqs = []
    t0 = time.time()
    still = ("upright_mach_FL", "motor_FL", "caliper_FL", "bearings_FL")
    for sname in ("front heave", "front steer_static", "front steer_bump"):
        for part in still:
            reqs.append(app.require(
                f"rim clears {part} ({sname}) T 2.6.4",
                {"kind": "clearance", "document": asm_id,
                 "a": occs["wheel_FL"], "b": new[part], "mode": "exact",
                 "motion_study": studies[sname]},
                at_least=5.0, source="T 2.6.4"))
    for sname in ("front heave", "front steer_bump", "front steer_droop"):
        for a_ in ("pushrod_FL", "lca_FL", "uca_FL", "tierod_FL"):
            for part in ("motor_FL", "upright_mach_FL", "caliper_FL"):
                if a_ in ("lca_FL", "uca_FL") and part == "upright_mach_FL":
                    continue    # they meet it at the ball joints
                if a_ == "tierod_FL" and part == "upright_mach_FL":
                    continue
                reqs.append(app.require(
                    f"{a_} clears {part} ({sname})",
                    {"kind": "clearance", "document": asm_id,
                     "a": occs[a_], "b": new[part], "mode": "exact",
                     "motion_study": studies[sname]},
                    at_least=2.0, source="packaging"))
    # T 7.3.4: the motor's scatter shield is the upright's 7075 sleeve
    wall = U.MACH["sleeve_wall"]
    d.call("set_variable", name="corner_shield_wall_mm",
           expression=f"{wall:.4f}", scope="project",
           comment="the upright's 7075-T6 sleeve round the motor "
                   "(corner_upright.MACH); 7075 is stronger than the rule's "
                   "6061-T6")
    reqs.append(app.require("motor scatter shield >= 2 mm 6061-T6 equiv. "
                            "(T 7.3.4)",
                            {"kind": "expression",
                             "expression": "corner_shield_wall_mm"},
                            at_least=2.0, source="T 7.3.4"))
    gw = U.MACH["ring_wall"]
    d.call("set_variable", name="corner_gearbox_wall_mm",
           expression=f"{gw:.4f}", scope="project",
           comment="the upright's 7075 wall round the planetary")
    reqs.append(app.require("planetary housing >= 3 mm (T 7.3.2, 7075 >= "
                            "6061-T6)",
                            {"kind": "expression",
                             "expression": "corner_gearbox_wall_mm"},
                            at_least=3.0, source="T 7.3.2"))
    chk = d.request("check_requirements", {"ids": reqs}, timeout=3600)
    clock("corner: requirements", t0)
    rows = [{"name": r.get("name"), "state": r.get("state"),
             "value": r.get("value")} for r in chk.get("requirements", [])]
    masses = {}
    for name, p in made.items():
        try:
            mp = d.call("mass_properties", part=p.id)
            mg = mp["total"].get("mass_g")
            if mg is None:     # no material: 7075 for the upright
                mg = mp["total"]["volume_mm3"] * (
                    U.AL7075["density_kg_m3"] if "upright" in name
                    else 7850.0) * 1e-6
            masses[name] = mg / 1000.0
        except Exception as e:  # noqa: BLE001 - a receipt row, not a stop
            masses[name] = f"unread: {e}"
    d.call("save_project", path=str(OUT / "corner_on_suspension.lob"))
    return {"solve": {k: sol.get(k) for k in ("errored_mates", "dof",
                                              "loops_closed")},
            "requirements": rows, "summary": chk.get("summary"),
            "shield_wall_mm": wall, "masses_kg_as_modelled": masses}
