# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The team's equipment (fs-coverage A9), as fs_systems DATA built by
stage_equipment.py into its own project (scratch/fs_ev/equipment.lob):
never part of the car's project or its mass.

- the push bar (T 13.1, EV 4.8.3): red, pinned to the car's push bar eyes
  (fs_safety.jack_and_tow), its handle where two people push and pull
  standing erect, the university's name, the HV gloves in a case opened
  without tools, the multimeter with its leads and the HVD's dummy;
- the two jacks (T 13.2): lever jacks, the front one under the bulkhead's
  bottom tube, the rear one under the rear jacking bar (fs_safety.JACK),
  each held up by a prop; drawn LIFTED, as T 13.2.3 asks of them;
- the TSAC hand cart (EV 8.1): four air-tyred castors, a dead-man brake,
  the firewall, the TSAC (a stand-in from accumulator.json, not in the
  BOM) bolted down by its own four brackets, its label;
- the charger (EV 7.1): the bought charger and its control box on a stand:
  the 45 mm emergency stop, the IMD, AMS and TS OFF lights, the TSMPs, the
  labels, the orange charging lead.

Coordinates: the push bar and the jacks in the car's frame (x rearward
from the front axle, y left, z up; mm), the jacks' references (the car's
pickups and its tires) at the lifted height; the cart and the charger
beside the car. Every number says where it came from; `numbers()` holds
the hand checks the stage reports as rows.
"""
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, HERE)

import fs_shapes as SH               # noqa: E402
import fs_spec as S                  # noqa: E402
import fs_systems as FS              # noqa: E402
from fs_systems import (bought, made, plate, cyl, rect, unit,   # noqa: E402
                        HOLE)

# noqa: E402 - kept clean of hardcoded OUT
G = 9.81

# M10 (the saddles' pins) where fs_systems' tables stop at M8 and M12:
# ISO 273 medium, ISO 4032, ISO 7089 (in this process only)
for _t, _v in ((FS.HOLE, 11.0), (FS.NUT_H, 8.4), (FS.WASHER_T, 2.0),
               (FS.NUT_R, 9.2), (FS.WASHER_R, 10.0), (FS.PITCH, 1.5)):
    _t.setdefault("M10", _v)

GROUPS = ["Push bar", "Jacks", "TSAC hand cart", "Charger",
          "Car references (not equipment)"]
REF_GROUP = "Car references (not equipment)"

# T 13.1.3, T 13.2.5, EV 5.3.5: the university's name. A placeholder: the
# team writes its own (the letters are a decal, not geometry)
from fs_markings import CAR_NUMBER, UNIVERSITY  # noqa: E402

RED = SH.RED          # T 13.1.2: the push bar red (powder coat RAL 3020)


def side(name, poly_xz, y0, y1, holes=(), look=None):
    """A profile in the side view (x, z) between y0 and y1."""
    b = plate(name, (0.0, y1, 0.0), (1, 0, 0), (0, 0, 1), poly_xz, y1 - y0,
              holes)
    if look:
        b["look"] = look
    return b


def flat(name, poly_xy, z0, t, holes=(), look=None):
    """A plate in the plan view (x, y) from z0 up by t."""
    b = plate(name, (0.0, 0.0, z0), (1, 0, 0), (0, 1, 0), poly_xy, t, holes)
    if look:
        b["look"] = look
    return b


def front(name, poly_yz, x0, t, holes=(), look=None):
    """A plate in the front view (y, z) from x0 along +x by t."""
    b = plate(name, (x0, 0.0, 0.0), (0, 1, 0), (0, 0, 1), poly_yz, t, holes)
    if look:
        b["look"] = look
    return b


def looked(b, look):
    b["look"] = look
    return b


def long_bolt(D, head, axis, grip, size, why):
    """D.bolt past fs_systems' stock (to 70 mm): ISO 4017 lengths to 150."""
    need = grip + FS.WASHER_T[size] + FS.NUT_H[size] + 2 * FS.PITCH[size]
    L = next(v for v in list(FS.STOCK_LEN) + [75, 80, 90, 100, 110, 120,
                                              130, 140, 150]
             if v >= need - 1e-6)
    return D.bolt(head, axis, grip, size=size, why=why, length=L)


def rot_xz(p, c, phi):
    """p rotated by phi (rad, from +x toward +z) about the y axis through
    c."""
    x, z = p[0] - c[0], p[1] - c[1]
    return (c[0] + x * math.cos(phi) - z * math.sin(phi),
            c[1] + x * math.sin(phi) + z * math.cos(phi))


# --- what the car gives the equipment ------------------------------------------
def car_inputs(g=None):
    """The car's numbers the equipment is designed from: the push bar's
    eyes and the jacking points from fs_safety's code on the frame graph,
    the car's mass and CoG from car.json, the wings' plan from aero.json,
    the TSAC from accumulator.json."""
    import fs_safety as SF
    import fs_hardpoints as HP
    if g is None:
        import fs_frame as F
        g = F.design()
    # (the car's mass and CoG: car_mass's receipt, which the stage runs
    # after; car.json carries the same numbers once the car's stage merged)
    car = S.read_stage_data("car_mass") or S.read_stage_data("car")
    aero = S.read_stage_data("aero")
    acc = S.read_stage_data("accumulator")
    up = FS.member(g, "Rear upright L")
    xu, yu = up["points"][0][0], up["points"][0][1]
    ru = up["od"] / 2.0
    x0 = xu + ru + FS.WELD_GAP
    # fs_safety.jack_and_tow: the eye is a 6 mm plate (x0..x0+32, z
    # 175..225) from y = yu + 3 toward -y, its 12.5 mm hole at (20, 25)
    eye = {"hole": (x0 + 20.0, yu, 200.0), "hole_d": 12.5, "t": 6.0,
           "x": (x0, x0 + 32.0), "z": (175.0, 225.0),
           "y": (yu - 3.0, yu + 3.0), "upright_x": xu, "upright_r": ru}
    # the front jacking point: the floor cross at the lower rail's kink
    # (the bulkhead's bottom tube, raised over the front wing's continuous
    # main element, is out of reach of a jack slid in under the wing)
    bb = FS.member(g, "Footwell floor cross 1" if g.lay.get("x_rail_kink")
                   is not None else "Bulkhead bottom")
    rb = FS.member(g, "Rear bottom")
    front_tube = {"x": bb["points"][0][0], "z": bb["points"][0][2],
                  "r": bb["od"] / 2.0,
                  "y": (min(p[1] for p in bb["points"]),
                        max(p[1] for p in bb["points"]))}
    J = SF.JACK
    rear_bar = {"x": J["x"], "z": J["z"], "r": rb["od"] / 2.0,
                "y": (-J["half"], J["half"]), "stub_y": J["stub_y"],
                "rear_bottom": (rb["points"][0][0], rb["points"][0][2])}
    wd = car["mass"]["with_driver"]
    wo = car["mass"]["without_driver"]
    wings = {k: v["bbox_mm"] for k, v in aero["wings"].items()}
    bd = aero["bodywork_design"]
    pts = np.array([p for m in g.members for p in m["points"]], float)
    lay = acc["layout"]
    return {
        "eye": eye, "front_tube": front_tube, "rear_bar": rear_bar,
        "mass_with_driver_kg": wd["mass_kg"],
        "cog_with_driver": wd["cog_mm"],
        "mass_without_driver_kg": wo["mass_kg"],
        "cog_without_driver": wo["cog_mm"],
        "droop_mm": HP.DROOP_MM,
        "tire_r_loaded": S.TIRE_LOADED_R_MM,
        "tire_r_free": S.TIRE_OD_MM / 2.0,
        "tire_w": S.TIRE_WIDTH_MM,
        "wheelbase": S.WHEELBASE_MM, "track_f": S.TRACK_F_MM,
        "track_r": S.TRACK_R_MM,
        "wings": wings, "nose": bd["nose"],
        "undertray": {"x": (bd["floor_x_mm"][0], bd["tunnel_te"][0]),
                      "half": bd["floor_half_mm"],
                      "te_z": bd["tunnel_te"][1]},
        "frame_xy": pts[:, :2].tolist(),
        "tsac": {"container": lay["container_outer"],
                 "reserved": lay["box_reserved"],
                 "mass_kg": acc["mass"]["accumulator_kg"],
                 "bolts": [m["bolt_car_mm"] for m in acc["mounts"]]},
        "sources": {
            "eye": "fs_safety.jack_and_tow on fs_frame's Rear upright L",
            "jacking": "fs_frame Footwell floor cross 1 (at the lower "
                       "rail's kink); fs_safety.JACK",
            "mass": "car.json mass.with_driver / without_driver",
            "plan": "aero.json wings.*.bbox_mm, bodywork_design; the "
                    "frame graph's members",
            "droop": "fs_hardpoints.DROOP_MM",
            "tsac": "accumulator.json layout.container_outer, "
                    "mass.accumulator_kg, mounts[].bolt_car_mm"}}


# --- the push bar (T 13.1) --------------------------------------------------------
PB = {
    "tube": (30.0, 2.0),         # E355 (DIN 2391) tube: the arms and handle
    "fork_t": 5.0, "fork_gap": 7.0,   # cheeks either side of the 6 mm eye
    "pin_d": 12.0,               # ball lock pin in the eye's 12.5 hole
    "post_x": 2100.0,            # the arms rise behind the rear wing (TE
    #                              x 1989, aero.json) and the diffuser
    "arm_z": 200.0,              # the eyes' height: under the wing (352)
    "post_top": 760.0,
    "handle": (2350.0, 950.0),   # x, z: hands at 950 mm, standing erect
    "handle_half": 450.0,        # two people side by side
    "rb": 60.0,                  # the bender's former
    # the board: its sides 18 mm outboard of its tabs' holes, which are
    # 32 mm inboard of the eyes (it was +-255 for eyes at 240: on the
    # rear plane widened to 290 its tabs' bolts missed it)
    "board": {"t": 3.0, "edge": 18.0, "z": (250.0, 700.0)},
}
# the bought kit on the push bar (T 13.1.6, EV 4.8.3)
CASE = {"name": "HV glove case (Peli 1400)", "size": (152.0, 340.0, 295.0),
        "mass_g": 1800.0}       # x (depth) y z; exterior 340 x 295 x 152
GLOVES = {"pn": "E011R/10", "mass_g": 2 * 360.0}
METER = {"name": "Multimeter (Fluke 117, CAT III 600 V)",
         "size": (46.0, 84.0, 167.0), "mass_g": 550.0}
DUMMY = {"name": "HVD dummy (Amphenol C270006809 dust cap)",
         "size": (30.0, 91.0, 48.0), "mass_g": 40.0}


def push_bar(D, C):
    """T 13.1: the push bar, pinned through the car's eyes. Returns its
    geometry for the checks."""
    E = C["eye"]
    hx, yu, hz = E["hole"]
    od, wall = PB["tube"]
    r = od / 2.0
    gap = PB["fork_gap"]
    ft = PB["fork_t"]
    fork_x1 = hx + 42.0                  # the fork's base plate
    px, pz = PB["handle"]
    FR = "Push bar frame (red)"
    D.part(FR, "steel", made("weldment", "E355 30 x 2 tube, bent on a 60 mm "
           "former; the forks' 5 mm cheeks, the board's tabs; red powder "
           "coat (T 13.1.2); drawing"), drawing=True)
    # the forks: two cheeks either side of the eye, a base plate
    for s in (1.0, -1.0):
        yc = s * yu
        cheek = [(hx - 16.0, hz - 15.0), (fork_x1, hz - 15.0),
                 (fork_x1, hz + 15.0), (hx - 16.0, hz + 15.0)]
        for k, (ya, yb) in enumerate(((yc + gap / 2, yc + gap / 2 + ft),
                                      (yc - gap / 2 - ft, yc - gap / 2))):
            D.body(FR, side(f"fork {'L' if s > 0 else 'R'} cheek {k}",
                            cheek, ya, yb,
                            holes=[(hx, hz, HOLE["M12"] - 0.5)], look=RED))
        D.body(FR, front(f"fork {'L' if s > 0 else 'R'} base",
                         rect(yc - gap / 2 - ft, yc + gap / 2 + ft,
                              hz - 15.0, hz + 15.0), fork_x1, 5.0,
                         look=RED))
        # the arm: back under the rear wing, up behind it, to the handle
        pts = [(fork_x1 + 5.0, yc, hz), (PB["post_x"], yc, hz),
               (PB["post_x"], yc, PB["post_top"]), (px, yc, pz)]
        D.body(FR, {"k": "pipe", "name": f"arm {'L' if s > 0 else 'R'}",
                    "pts": [list(p) for p in pts], "od": od, "wall": wall,
                    "rb": PB["rb"], "look": RED})
    # the handle across, its ends capped
    hh = PB["handle_half"]
    D.body(FR, looked(cyl("handle", (px, -hh, pz), (px, hh, pz), r,
                          r - wall), RED))
    # a lower cross tube between the posts (the board's stiffener)
    D.body(FR, looked(cyl("cross", (PB["post_x"], -yu, 300.0),
                          (PB["post_x"], yu, 300.0), r, r - wall), RED))
    # the board's four tabs on the posts' rear faces
    bx = PB["post_x"] + r + FS.WELD_GAP
    tabs = []
    for s in (1.0, -1.0):
        for zt in (320.0, 418.0):
            # welded across the post's back, reaching inboard: the hole
            # clear of the tube
            ya, yb = sorted((s * (yu + 10.0), s * (yu - 48.0)))
            D.body(FR, front(f"board tab {s:+.0f} {zt:.0f}",
                             rect(ya, yb, zt - 20.0, zt + 20.0), bx,
                             4.0, holes=[(s * (yu - 32.0), zt, HOLE["M6"])],
                             look=RED))
            tabs.append((s * (yu - 32.0), zt))
    # the board: 3 mm aluminium on the tabs (the case, the meter, the
    # dummy and the placard on it)
    B = "Push bar board"
    bd = PB["board"]
    xb = bx + 4.0
    D.part(B, "aluminum_6061_t6", made("sheet", "3 mm 5052 laser-cut, "
           "powder-coated red"), sheet={"material": "aluminum_6061_t6",
                                       "gauge": "3mm"})
    holes = [(y, z, HOLE["M6"]) for y, z in tabs]
    # the case's two bolts, the cradle's, the holder's, the placard's
    case_y = (-215.0, 125.0)
    case_z = (455.0, 750.0)
    hc = [(-120.0, 600.0), (30.0, 600.0)]
    met_y, met_z = (135.0, 225.0), (540.0, 715.0)
    hm = [(155.0, 529.0), (210.0, 529.0)]
    dum_y, dum_z = (135.0, 235.0), (430.0, 512.0)
    hd = [(185.0, 441.0), (185.0, 506.0)]
    plc_y, plc_z = (-185.0, 185.0), (290.0, 410.0)
    hp = [(-165.0, 350.0), (165.0, 350.0)]
    for y, z in hc + hm + hd + hp:
        holes.append((y, z, HOLE["M5"] if (y, z) in hm + hd + hp
                      else HOLE["M6"]))
    by = yu - 32.0 + bd["edge"]
    D.body(B, front("board", rect(-by, by, bd["z"][0],
                                  bd["z"][1]), xb, bd["t"], holes,
                    look=RED))
    xbb = xb + bd["t"]
    for y, z in tabs:
        D.bolt((xb + bd["t"], y, z), (-1, 0, 0), 4.0 + bd["t"], size="M6",
               why="the push bar's board on its tab")
    # the glove case (T 13.1.6): Peli 1400, two pairs of Class 0 gloves
    # inside; its latches open without tools; two M6 with sealing washers
    # through its bottom into the board
    D.part(CASE["name"], "plastic_black", bought(
        "Peli", "1400 Protector Case (with foam), black",
        CASE["mass_g"], "https://www.peli.com", "exterior 340 x 295 x 152 "
        "mm; IP67; two press-and-pull latches (no tools, T 13.1.6); its "
        "mass and envelope from the catalogue as remembered, not checked "
        "this round", verified=False), mass_g=CASE["mass_g"])
    cx, cy, cz = CASE["size"]
    cw = 4.0                       # the case's wall (moulded PP: envelope)
    D.body(CASE["name"], SH.rplate("bottom", (xbb, case_y[0], case_z[0]),
                                   (0, 1, 0), (0, 0, 1),
                                   rect(0, cy, 0, cz), cw, 12.0,
                                   holes=[(y - case_y[0], z - case_z[0],
                                           HOLE["M6"]) for y, z in hc],
                                   look=SH.BLACK))
    # its four sides (a hollow box: the gloves lie inside)
    for k, (y0_, y1_, z0_, z1_) in enumerate((
            (case_y[0], case_y[1], case_z[0], case_z[0] + cw),
            (case_y[0], case_y[1], case_z[1] - cw, case_z[1]),
            (case_y[0], case_y[0] + cw, case_z[0] + cw, case_z[1] - cw),
            (case_y[1] - cw, case_y[1], case_z[0] + cw, case_z[1] - cw))):
        D.body(CASE["name"], front(f"side {k}", rect(y0_, y1_, z0_, z1_),
                                   xbb + cw, cx - 10.0 - cw,
                                   look=SH.BLACK))
    D.body(CASE["name"], SH.rplate("lid", (xbb + cx - 10.0, case_y[0],
                                           case_z[0]), (0, 1, 0),
                                   (0, 0, 1), rect(0, cy, 0, cz),
                                   10.0, 12.0, look=SH.BLACK))
    for k, zz in enumerate((case_z[0] + 70.0, case_z[1] - 70.0)):
        D.body(CASE["name"], looked(SH.rplate(
            f"latch {k}", (xbb + cx - 30.0, case_y[1] + 8.0, zz - 22.0),
            (1, 0, 0), (0, 0, 1), rect(0, 40.0, 0, 44.0), 8.0, 3.0),
            SH.SATIN_BLACK))
    for y, z in hc:
        D.bolt((xbb + cw, y, z), (-1, 0, 0), cw + bd["t"], size="M6",
               why="the glove case through its bottom (sealing washer)")
    GL = "HV gloves, 2 pairs (Salisbury E011R/10, in the case)"
    D.part(GL, "rubber", bought(
        "Salisbury by Honeywell", "E011R/10 (Class 0, 11 in, size 10; "
        "two pairs)", GLOVES["mass_g"], None, "Class 0: 1000 V AC / 1500 "
        "V DC, over the TS's 588 V (EV 4.1.1); in the case, folded "
        "(envelope); mass ESTIMATED"), mass_g=GLOVES["mass_g"])
    D.body(GL, flat("gloves", rect(xbb + 8.0, xbb + 80.0, case_y[0] + 30.0,
                                   case_y[1] - 30.0), case_z[0] + cw,
                    40.0, look=SH.RED))
    D.joint("clip", (GL, (xbb + 40.0, -45.0, case_z[0] + cw), "plane",
                     None, (0, 0, -1.0)),
            (CASE["name"], (xbb + 40.0, -45.0, case_z[0] + cw), "plane",
             None, (0, 0, 1.0)), "the gloves held in the case's foam")
    # the multimeter in a bent cradle, a strap over it
    CR = "Multimeter cradle"
    D.part(CR, "aluminum_6061_t6", made("sheet", "2 mm 5052, laser-cut "
           "and bent, a hook-and-loop strap over the meter"),
           sheet={"material": "aluminum_6061_t6", "gauge": "2mm"})
    mx, my, mz = METER["size"]
    D.body(CR, front("back", rect(met_y[0], met_y[1], met_z[0] - 22.0,
                                  met_z[1]),
                     xbb, 2.0, [(y, z, HOLE["M5"]) for y, z in hm],
                     look=SH.SATIN_BLACK))
    D.body(CR, flat("shelf", rect(xbb, xbb + mx + 4.0, met_y[0], met_y[1]),
                    met_z[0] - 2.0, 2.0, look=SH.SATIN_BLACK))
    for y, z in hm:
        D.bolt((xbb + 2.0, y, z), (-1, 0, 0), 2.0 + bd["t"], size="M5",
               why="the multimeter's cradle on the board")
    D.part(METER["name"], "plastic_black", bought(
        "Fluke", "117 (with holster) and TL175 TwistGuard leads, 4 mm "
        "shrouded", METER["mass_g"], "https://www.fluke.com", "CAT III "
        "600 V (the meter), the leads CAT III 1000 V / CAT IV 600 V with "
        "4 mm plugs (T 13.1.6); 167 x 84 x 46 in its holster; from the "
        "catalogue as remembered, not checked this round", verified=False),
        mass_g=METER["mass_g"])
    D.body(METER["name"], SH.rplate("meter", (xbb + 2.0, met_y[0] + 8.0,
                                              met_z[0]), (0, 1, 0),
                                    (0, 0, 1), rect(0, my, 0, mz), mx, 8.0,
                                    look=SH.YELLOW))
    D.body(METER["name"], looked(flat("leads (coiled)", rect(
        xbb + 10.0, xbb + 36.0, met_y[0] + 20.0, met_y[1] - 4.0),
        met_z[0] + mz, 14.0), SH.RED))
    D.joint("clip", (METER["name"], (xbb + 20.0, 185.0, met_z[0]),
                     "plane", None, (0, 0, -1.0)),
            (CR, (xbb + 20.0, 185.0, met_z[0]), "plane", None, None),
            "the meter strapped in its cradle")
    # the HVD dummy (EV 4.8.3) on a printed holder shaped as the receptacle
    HO = "HVD dummy holder (PETG)"
    D.part(HO, "petg", made("printed", "PETG, the Mini MSD receptacle's "
           "mouth so the dust cap latches on it as on the car"),
           print_process=("fdm", "petg"))
    D.body(HO, front("holder plate", rect(dum_y[0], dum_y[1], dum_z[0],
                                          dum_z[1]), xbb, 5.0,
                     [(y, z, HOLE["M5"]) for y, z in hd], look=SH.ORANGE))
    D.body(HO, looked(SH.rplate("holder mouth", (xbb + 5.0, 185.0 - 44.0,
                                                 477.5 - 22.0), (0, 1, 0),
                                (0, 0, 1), rect(0, 88.0, 0, 44.0), 15.0,
                                5.0), SH.ORANGE))
    for y, z in hd:
        D.bolt((xbb + 5.0, y, z), (-1, 0, 0), 5.0 + bd["t"], size="M5",
               why="the dummy's holder on the board")
    dx_, dy_, dz_ = DUMMY["size"]
    D.part(DUMMY["name"], "plastic_black", bought(
        "Amphenol PCD", "C270006809 (dust cap, MINI MSD receptacle)",
        DUMMY["mass_g"], "https://www.digikey.com", "DigiKey lists "
        "C270006809 as the MSD dust cap for the MINI MSD receptacle "
        "(checked 2026-12); envelope and mass ESTIMATED"),
        mass_g=DUMMY["mass_g"])
    D.body(DUMMY["name"], SH.rplate("cap", (xbb + 20.0, 185.0 - dy_ / 2.0,
                                            477.5 - dz_ / 2.0), (0, 1, 0),
                                    (0, 0, 1), rect(0, dy_, 0, dz_), dx_,
                                    6.0, look=SH.BLACK))
    D.joint("clip", (DUMMY["name"], (xbb + 20.0, 185.0, 477.5), "plane",
                     None, (-1.0, 0, 0)),
            (HO, (xbb + 20.0, 185.0, 477.5), "plane", None, (1.0, 0, 0)),
            "the dummy latched on its holder (EV 4.8.3)")
    # the placard (T 13.1.3): white, the name in black letters (a decal)
    PL = "Push bar placard (university name)"
    D.part(PL, "aluminum_6061_t6", made("sheet", f"1.5 mm aluminium, "
           f"white, '{UNIVERSITY}' in 40 mm black sans-serif letters "
           f"(T 13.1.3: high contrast)"),
           sheet={"material": "aluminum_6061_t6", "gauge": "1.5mm"})
    D.body(PL, front("placard", rect(plc_y[0], plc_y[1], plc_z[0],
                                     plc_z[1]), xbb, 1.5,
                     [(y, z, HOLE["M5"]) for y, z in hp], look=SH.WHITE))
    for y, z in hp:
        D.bolt((xbb + 1.5, y, z), (-1, 0, 0), 1.5 + bd["t"], size="M5",
               why="the placard on the board")
    # the pins: a ball lock pin through each fork and eye
    PN = "Push bar pin (ball lock, 12 mm)"
    D.part(PN, "stainless_steel", bought(
        "KIPP", "K0790 ball lock pin, d 12, grip length 22, T-handle",
        60.0, None, "a 12 mm pin in the eye's 12.5 mm hole; part number "
        "family not checked this round", verified=False), mirror=True,
        mass_g=60.0)
    grip_out = yu + gap / 2 + ft          # the outer cheek's outer face
    grip_in = yu - gap / 2 - ft
    D.body(PN, looked(cyl("pin", (hx, grip_in - 4.0, hz),
                          (hx, grip_out, hz), PB["pin_d"] / 2.0),
                      SH.STEEL))
    D.body(PN, SH.rev("handle", (hx, grip_out, hz), (0, 1, 0),
                      [(0.0, 0.0), (11.0, 0.0), (11.0, 12.0), (0.0, 12.0)],
                      look=SH.RED))
    D.joint("clip", (PN, (hx, grip_out + 0.0, hz), "plane", None,
                     (0, -1.0, 0)),
            (FR, (hx, grip_out, hz), "plane", None, (0, 1.0, 0)),
            "the pin's handle on the fork's cheek", mirror=True)
    return {"hole": E["hole"], "handle": PB["handle"],
            "handle_half": PB["handle_half"],
            "arm": [(fork_x1 + 5.0, hz), (PB["post_x"], hz),
                    (PB["post_x"], PB["post_top"]), (px, pz)],
            "tube": PB["tube"], "fork_gap": gap, "eye_t": E["t"],
            "pin_d": PB["pin_d"], "hole_d": E["hole_d"],
            "case": {"y": case_y, "z": case_z, "x": (xbb, xbb + cx)},
            "parts": [FR, B, CASE["name"], GL, CR, METER["name"], HO,
                      DUMMY["name"], PL, PN]}


def push_bar_eyes_ref(D, C):
    """The car's push bar eyes and a stub of each rear upright, where the
    push bar's pins go (references, not in the BOM)."""
    E = C["eye"]
    R = "Car: push bar eyes and rear uprights (reference)"
    D.part(R, "steel", {"source": "reference"}, group=REF_GROUP,
           mirror=True)
    D.parts[R]["ref"] = True
    xu, ru = E["upright_x"], E["upright_r"]
    yu = E["hole"][1]
    D.body(R, looked(cyl("rear upright", (xu, yu, 120.0), (xu, yu, 300.0),
                         ru, ru - 1.65), SH.STEEL))
    D.body(R, plate("push bar eye", (E["x"][0], E["y"][1], E["z"][0]),
                    (1, 0, 0), (0, 0, 1),
                    rect(0.0, 32.0, 0.0, 50.0), E["t"],
                    [(20.0, 25.0, E["hole_d"])]))
    return R


# --- the jacks (T 13.2) ------------------------------------------------------------
# Lever jacks. Every wheel is driven, so both ends come up: the lift at
# the pickup is the droop (the wheels hang) + the tire's growth to its
# free radius + 75 mm (T 13.2.1) + a margin.
LIFT_MARGIN = 11.0
SADDLE_W = 200.0          # across the car: the car rests on two saddles
LIP = 3.0                 # the saddle's lips either side of the tube
UNDER = 6.0               # the saddle slides in this far under the tube
SADDLE_T = 5.0            # the saddle's plate, on its pin over the arm


def saddle_e(h):
    """The saddle's top over its pin: its plate, over the arm's round end
    or the pin's M10 nut (9.2 across corners / 2), whichever is higher."""
    return SADDLE_T + max(h / 2.0 + 1.0, 10.0)
FOOT_HALF = 120.0         # the props' feet across: the jacked car's roll
SKID_Y = 120.0            # the rear base's skids, either side


def lift_needed(C):
    return 75.0 + C["droop_mm"] + (C["tire_r_free"] - C["tire_r_loaded"]) \
        + LIFT_MARGIN


def solve_lever(P, S0, z_target, sense):
    """The rotation (rad, sense +1: the saddle beyond +x of the pivot
    lifts counter-clockwise) that brings the saddle point S0 to z_target."""
    lo, hi = 0.0, math.radians(80.0)
    for _ in range(80):
        mid = (lo + hi) / 2.0
        z = rot_xz(S0, P, sense * mid)[1]
        if z < z_target:
            lo = mid
        else:
            hi = mid
    return sense * (lo + hi) / 2.0


def jack_geometry(C):
    """Both jacks: lowered (as slid in) and lifted, in the car's frame at
    rest. The car is not moved in x: the jack's whole body shifts by dx
    as the saddle swings (the jack's rollers, or the car on its other
    end, take it)."""
    L = lift_needed(C)
    ft, rbar = C["front_tube"], C["rear_bar"]
    out = {"lift_mm": L}
    # FRONT: the pivot ahead under the wing's leading edge, on two 50 mm
    # rollers (pivot z 25); the arm runs back under the wing (lowest 45.5
    # mm at x -800 on the centreline: measured in aero.lob, the stage
    # re-measures the lowered jack against it) and under the footwell's
    # rising floor to the floor cross at the lower rail's kink
    under_f = ft["z"] - ft["r"]                      # 42.3
    S0 = (ft["x"], under_f - UNDER)                  # the saddle's top
    # (13 mm behind the wing's leading edge: with the arm reaching back
    # to the floor cross it swings through a smaller angle, the lifted
    # jack shifts back less, and at -885 its hub stood 4 mm ahead of the
    # car's plan; the roller's top keeps 6 mm under the main element)
    P = (-872.0, 25.0)
    hf = 25.0
    e = saddle_e(hf)                     # the saddle's top over its pin
    pin0 = (S0[0], S0[1] - e)
    phi = solve_lever(P, pin0, under_f + L - e, +1.0)
    pin1 = rot_xz(pin0, P, phi)
    S1 = (pin1[0], pin1[1] + e)
    out["front"] = {"P": P, "S0": S0, "S1": S1, "phi": phi,
                    # (70 wide: the arm reaches back to x -100 now, 772
                    # mm, and at 30 it read 397 MPa at the pivot, FoS 0.9
                    # on S355; its height is the wing's: 8 mm under it)
                    "dx": ft["x"] - S1[0], "arm_h": 25.0, "arm_w": 70.0,
                    "hub_r": 20.0, "roller_r": 25.0, "under": under_f,
                    "tube": ft, "socket_deg": 35.0}
    # REAR: the pivot behind the diffuser's trailing edge, the arm along
    # the diffuser's 12 deg over it to the jacking bar
    under_r = rbar["z"] - rbar["r"]                  # 87.3
    S0r = (rbar["x"], under_r - UNDER)
    slope = math.tan(math.radians(12.0))
    # (its socket inside the rear wing's trailing edge, the plan's end: the
    # wing moved 8.4 mm forward for T 8.2.4, and the jack with it)
    xp = 1966.6
    arm_h = 14.0
    zp = S0r[1] + (xp - S0r[0]) * slope - (arm_h / 2.0) / math.cos(
        math.radians(12.0)) - (saddle_e(arm_h) - arm_h / 2.0)
    Pr = (xp, zp)
    er = saddle_e(arm_h)
    pin0r = (S0r[0], S0r[1] - er)
    phir = solve_lever(Pr, pin0r, under_r + L - er, -1.0)
    pin1r = rot_xz(pin0r, Pr, phir)
    S1r = (pin1r[0], pin1r[1] + er)
    out["rear"] = {"P": Pr, "S0": S0r, "S1": S1r, "phi": phir,
                   "dx": rbar["x"] - S1r[0], "arm_h": arm_h, "arm_w": 70.0,
                   "hub_r": 20.0, "under": under_r, "tube": rbar,
                   "socket_deg": 70.0}
    return out


def _arm_poly(P, S0, h, cradle_t=None):
    """The arm in the side view, lowered: from the hub to under the
    cradle (its top cradle_t under the saddle line)."""
    if cradle_t is None:
        cradle_t = saddle_e(h) - h / 2.0    # the arm's end on the pin
    sx, sz = S0
    top = sz - cradle_t                  # the arm's top under the cradle
    d = unit((sx - P[0], top - h / 2.0 - P[1]))
    n = np.array([-d[1], d[0]])
    if n[1] < 0:
        n = -n
    a = np.array(P) + d * 17.0          # from inside the hub's ring
    b = np.array((sx, top - h / 2.0))
    # its end rounded about the saddle's pin (b): the saddle clears it at
    # any angle
    pts = [tuple(a + n * h / 2), tuple(b + n * h / 2)]
    for k in range(1, 12):
        t = math.pi * k / 12.0
        pts.append(tuple(b + n * (h / 2) * math.cos(t) +
                         d * (h / 2) * math.sin(t)))
    pts += [tuple(b - n * h / 2), tuple(a - n * h / 2)]
    return pts


def _cradle_poly(S0, r):
    """The saddle in the side view: a 5 mm plate under the tube and a lip
    either side of it."""
    sx, sz = S0
    w = r + 2.0
    return [(sx - w - 6.0, sz - 5.0), (sx + w + 6.0, sz - 5.0),
            (sx + w + 6.0, sz + LIP), (sx + w, sz + LIP), (sx + w, sz),
            (sx - w, sz), (sx - w, sz + LIP), (sx - w - 6.0, sz + LIP)]


def _xf(poly, P, phi, dx):
    return [(x + dx, z) for x, z in (rot_xz(p, P, phi) for p in poly)]


def jacks(D, C, JG):
    """T 13.2: the two jacks, lifted. Each lever (a weldment: hub, arm,
    cradle, the handle's socket) turns on an M12 through its hub; a prop
    pinned to the arm stands on the ground and holds it up; the front one
    rolls on two PA6 rollers on its pivot, the rear one stands on a base
    behind the diffuser."""
    info = {}
    for end in ("front", "rear"):
        J = JG[end]
        P, S0, phi, dx = J["P"], J["S0"], J["phi"], J["dx"]
        h, w = J["arm_h"], J["arm_w"]
        tube = J["tube"]
        nm = "Front" if end == "front" else "Rear"
        LV = f"{nm} jack lever"
        D.part(LV, "steel", made("weldment", "S355 flat bar arm, 40 mm "
               "hub, 5 mm cradle with lips, the handle's socket; orange "
               "powder coat; drawing"), drawing=True)
        Pl = (P[0] + dx, P[1])                     # the lifted pivot
        arm = _xf(_arm_poly(P, S0, h), P, phi, dx)
        # the prop's pin: a third of the way to the saddle
        f = 0.38
        q0 = (P[0] + (S0[0] - P[0]) * f, P[1] + (S0[1] - 5.0 - h / 2.0 -
                                                  P[1]) * f)
        qx, qz = rot_xz(q0, P, phi)
        qx += dx
        e = saddle_e(h)
        pin_ = rot_xz((S0[0], S0[1] - e), P, phi)
        D.body(LV, side("arm", arm, -w / 2.0, w / 2.0,
                        holes=([(qx, qz, HOLE["M12"])] if end == "front"
                               else []) + [
                               (pin_[0] + dx, pin_[1], HOLE["M10"])],
                        look=SH.ORANGE))
        # the saddle: level on a pin at the arm's end (it stays level as
        # the arm swings), its two cheeks either side of the arm
        pin = rot_xz((S0[0], S0[1] - e), P, phi)
        pin = (pin[0] + dx, pin[1])
        Sw = (pin[0], pin[1] + e)                  # its top, level
        SD = f"{nm} jack saddle"
        D.part(SD, "steel", made("weldment", "5 mm S355 plate, 3 mm lips "
               "either side of the tube, two 5 mm cheeks to the pin; "
               "orange; drawing"), drawing=True)
        D.body(SD, side("cradle", _cradle_poly(Sw, tube["r"]),
                        -SADDLE_W / 2.0, SADDLE_W / 2.0, look=SH.ORANGE))
        for sg_ in (1.0, -1.0):
            ya, yb = sorted((sg_ * (w / 2.0 + 0.5), sg_ * (w / 2.0 + 5.5)))
            ck = [(pin[0] + 8.5 * math.cos(math.pi * (1 + k / 8.0)),
                   pin[1] + 8.5 * math.sin(math.pi * (1 + k / 8.0)))
                  for k in range(9)]
            ck += [(pin[0] + 8.5, Sw[1] - SADDLE_T),
                   (pin[0] - 8.5, Sw[1] - SADDLE_T)]
            D.body(SD, side(f"cheek {sg_:+.0f}", ck, ya, yb,
                            holes=[(pin[0], pin[1], HOLE["M10"])],
                            look=SH.ORANGE))
        D.bolt((pin[0], -(w / 2.0 + 5.5), pin[1]), (0, 1, 0), w + 11.0,
               size="M10", std="iso4017", washer=False,
               length=next(v for v in (40, 45, 50, 55, 60, 65, 70, 80, 90,
                                       100) if v >= w + 11.0 + 8.4 + 3.0),
               why=f"the {end} jack's saddle on its pin (nyloc, no washer)")
        D.body(LV, looked(cyl("hub", (Pl[0], -w / 2.0, Pl[1]),
                              (Pl[0], w / 2.0, Pl[1]), J["hub_r"],
                              HOLE["M12"] / 2.0), SH.ORANGE))
        # the handle's socket: a 30 mm stub on the hub, the removable
        # handle's end in it (T 13.2.3: the handle is out when lifted)
        sd = math.radians(J["socket_deg"]) + phi
        sgn = -1.0 if end == "front" else 1.0       # away from the car
        sdir = np.array([sgn * math.cos(sd), 0.0, math.sin(sd)])
        if end == "rear":
            sdir = np.array([math.cos(math.radians(J["socket_deg"]) + phi),
                             0.0, math.sin(math.radians(J["socket_deg"])
                                           + phi)])
        s0 = np.array([Pl[0], 0.0, Pl[1]]) + sdir * (J["hub_r"] - 3.0)
        # the stub: short at the rear, where the lifted socket points
        # behind (the rear wing's trailing edge is the plan's end)
        s1 = s0 + sdir * (12.0 if end == "front" else 6.0)
        D.body(LV, looked(cyl("socket", s0, s1, 13.0, 10.5), SH.ORANGE))
        # T 13.2.5: the name on the arm's side, white on the orange
        LB = f"{nm} jack label (university name)"
        D.part(LB, "aluminum_6061_t6", made("sheet", f"0.5 mm white "
               f"anodised aluminium, '{UNIVERSITY}' in 12 mm black "
               f"letters (T 13.2.5), bonded"),
               sheet={"material": "aluminum_6061_t6", "gauge": "0.5mm"})
        # on the arm's left face, centred along it
        mid = 0.62
        ap = _arm_poly(P, S0, h)
        a_ = np.array(ap[0]) * (1 - mid) + np.array(ap[1]) * mid
        b_ = np.array(ap[-1]) * (1 - mid) + np.array(ap[-2]) * mid
        cen = (a_ + b_) / 2.0
        d_ = unit(np.array(ap[1]) - np.array(ap[0]))
        n_ = np.array([-d_[1], d_[0]])
        L_ = 70.0
        hl = h - 8.0
        lab = [tuple(cen + d_ * s * L_ / 2 + n_ * t * hl / 2)
               for s, t in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
        D.body(LB, side("label", _xf(lab, P, phi, dx), w / 2.0,
                        w / 2.0 + 0.5, look=SH.WHITE))
        cl = rot_xz(tuple(cen), P, phi)
        D.joint("bond", (LB, (cl[0] + dx, w / 2.0, cl[1]), "plane", None,
                         (0, -1.0, 0)),
                (LV, (cl[0] + dx, w / 2.0, cl[1]), "plane", None,
                 (0, 1.0, 0)), f"the {end} jack's label bonded on its arm")
        # the prop: front, pinned to the arm a third of the way to the
        # saddle and standing on its foot; rear (the arm too thin for a
        # pin), hinged on the base and bearing on the arm's underside
        PR = f"{nm} jack prop"
        D.part(PR, "steel", made("weldment", "S355 25 x 2.5 tube, two 5 "
               "mm cheeks, a 6 mm foot or a pad; orange; drawing"),
               drawing=True)
        ch = 5.0
        fh = FOOT_HALF
        if end == "front":
            for sgn_ in (1.0, -1.0):
                y0 = sgn_ * (w / 2.0 + 0.5)
                y1 = sgn_ * (w / 2.0 + 0.5 + ch)
                D.body(PR, side(f"cheek {'L' if sgn_ > 0 else 'R'}",
                                [(qx - 14.0, qz - 50.0),
                                 (qx + 14.0, qz - 50.0),
                                 (qx + 14.0, qz + 14.0),
                                 (qx - 14.0, qz + 14.0)],
                                min(y0, y1), max(y0, y1),
                                holes=[(qx, qz, HOLE["M12"])],
                                look=SH.ORANGE))
            yb = w / 2.0 + 0.5 + ch
            D.body(PR, side("cheek bridge", [(qx - 14.0, qz - 56.0),
                                             (qx + 14.0, qz - 56.0),
                                             (qx + 14.0, qz - 50.0),
                                             (qx - 14.0, qz - 50.0)],
                            -yb, yb, look=SH.ORANGE))
            D.body(PR, looked(cyl("strut", (qx, 0.0, 6.0),
                                  (qx, 0.0, qz - 56.0), 12.5, 10.0),
                              SH.ORANGE))
            D.body(PR, flat("foot", rect(qx - 35.0, qx + 35.0, -fh, fh),
                            0.0, 6.0, look=SH.ORANGE))
            long_bolt(D, (qx, -(yb + 0.0), qz), (0, 1, 0), 2 * yb, "M12",
                      f"the {end} jack's prop pinned to its arm")
        else:
            ap_ = _xf(_arm_poly(P, S0, h), P, phi, dx)
            u0, u1 = np.array(ap_[-1]), np.array(ap_[-2])

            def zl(x):
                return float(u0[1] + (x - u0[0]) * (u1[1] - u0[1]) /
                             (u1[0] - u0[0]))
            zh_ = 27.0                                 # the hinge
            BS = "Rear jack base"
            D.part(BS, "steel", made("weldment", "6 mm S355 side plates, "
                   "40 x 15 flat bar skids, cross bars, the prop's lug; "
                   "orange; drawing"), drawing=True)
            D.body(BS, side("prop cross", [(qx - 12.0, 0.0),
                                           (qx + 12.0, 0.0),
                                           (qx + 12.0, 15.0),
                                           (qx - 12.0, 15.0)],
                            -SKID_Y, SKID_Y, look=SH.ORANGE))
            D.body(BS, side("prop lug", [(qx - 12.0, 15.0),
                                         (qx + 12.0, 15.0),
                                         (qx + 12.0, 39.0),
                                         (qx - 12.0, 39.0)], -6.0, 6.0,
                            holes=[(qx, zh_, HOLE["M12"])],
                            look=SH.ORANGE))
            for sgn_ in (1.0, -1.0):
                ya, yb2 = sorted((sgn_ * 6.5, sgn_ * 11.5))
                D.body(PR, side(f"cheek {'L' if sgn_ > 0 else 'R'}",
                                [(qx - 12.0, 17.0), (qx + 12.0, 17.0),
                                 (qx + 12.0, 45.0), (qx - 12.0, 45.0)],
                                ya, yb2, holes=[(qx, zh_, HOLE["M12"])],
                                look=SH.ORANGE))
            D.body(PR, side("cheek bridge", [(qx - 12.0, 45.0),
                                             (qx + 12.0, 45.0),
                                             (qx + 12.0, 51.0),
                                             (qx - 12.0, 51.0)],
                            -11.5, 11.5, look=SH.ORANGE))
            D.body(PR, looked(cyl("strut", (qx, 0.0, 51.0),
                                  (qx, 0.0, zl(qx) - 6.0), 12.5, 10.0),
                              SH.ORANGE))
            D.body(PR, side("pad", [(qx - 15.0, zl(qx - 15.0) - 6.0),
                                    (qx + 15.0, zl(qx + 15.0) - 6.0),
                                    (qx + 15.0, zl(qx + 15.0)),
                                    (qx - 15.0, zl(qx - 15.0))],
                            -20.0, 20.0, look=SH.ORANGE))
            D.bolt((qx, -11.5, zh_), (0, 1, 0), 23.0, size="M12",
                   why="the rear jack's prop hinged on its base")
            qz = zl(qx)
        info[end] = {"pivot_lifted": Pl, "prop_x": qx, "prop_top": qz,
                     "phi_deg": math.degrees(phi), "dx": dx,
                     "saddle_lifted": (S0[0], S0[1] + 0.0)}
        if end == "front":
            # two PA6 rollers on the pivot bolt, either side of the hub
            RO = "Front jack roller (PA6)"
            D.part(RO, "plastic_white", made("turned", "PA6 bar, 50 dia "
                   "x 20, bored 12.5; drawing"), drawing=True, mirror=True)
            rr = J["roller_r"]
            D.body(RO, SH.rev("roller", (Pl[0], w / 2.0 + 0.5, Pl[1]),
                              (0, 1, 0), [(6.5, 0.0), (rr, 0.0),
                                          (rr, 20.0), (6.5, 20.0)],
                              look=SH.WHITE))
            long_bolt(D, (Pl[0], -(w / 2.0 + 20.5), Pl[1]), (0, 1, 0),
                      w + 41.0, "M12",
                      "the front jack's pivot: rollers and hub")
            feet = [(Pl[0] - 10.0, -w / 2.0 - 20.5),
                    (Pl[0] + 10.0, -w / 2.0 - 20.5),
                    (Pl[0] + 10.0, w / 2.0 + 20.5),
                    (Pl[0] - 10.0, w / 2.0 + 20.5)]
        else:
            # the base: two side plates either side of the hub, down to
            # two skids that run forward under the diffuser
            BS = "Rear jack base"
            D.part(BS, "steel", made("weldment", "6 mm S355 side plates, "
                   "40 x 15 flat bar skids, a cross bar; orange; drawing"),
                   drawing=True)
            x0p = P[0] + dx
            plate_y = w / 2.0 + 0.5
            sk_x = (P[0] - 150.0 + dx, P[0] + 12.0 + dx)
            for s_ in (1.0, -1.0):
                ya, yb2 = sorted((s_ * plate_y, s_ * (plate_y + 6.0)))
                D.body(BS, side(f"side {'L' if s_ > 0 else 'R'}",
                                [(x0p - 12.0, 15.0), (x0p + 12.0, 15.0),
                                 (x0p + 12.0, P[1] + 22.0),
                                 (x0p - 12.0, P[1] + 22.0)], ya, yb2,
                                holes=[(x0p, P[1], HOLE["M12"])],
                                look=SH.ORANGE))
                yk = s_ * SKID_Y
                D.body(BS, side(f"skid {'L' if s_ > 0 else 'R'}",
                                [(sk_x[0], 0.0), (sk_x[1], 0.0),
                                 (sk_x[1], 15.0), (sk_x[0], 15.0)],
                                yk - 20.0, yk + 20.0, look=SH.ORANGE))
            for xc_ in (sk_x[0], x0p - 12.0):
                D.body(BS, side(f"cross {xc_:.0f}", [(xc_, 0.0),
                                                     (xc_ + 24.0, 0.0),
                                                     (xc_ + 24.0, 15.0),
                                                     (xc_, 15.0)],
                                -SKID_Y, SKID_Y, look=SH.ORANGE))
            long_bolt(D, (x0p, -(plate_y + 6.0), P[1]), (0, 1, 0),
                      2 * plate_y + 12.0, "M12",
                      "the rear jack's pivot through its base")
            ys = SKID_Y + 20.0
            feet = [(sk_x[0], -ys), (sk_x[1], -ys), (sk_x[1], ys),
                    (sk_x[0], ys)]
        info[end]["ground"] = feet + ([(qx - 35.0, -fh), (qx + 35.0, -fh),
                                       (qx + 35.0, fh), (qx - 35.0, fh)]
                                      if end == "front" else [])
        info[end]["saddle_y"] = (-SADDLE_W / 2.0, SADDLE_W / 2.0)
        info[end]["socket_end"] = [float(v) for v in s1]
        # the removable handle (a 900 mm 25 x 2 tube) lies beside the jack
        HD = f"{nm} jack handle (removable)"
        D.part(HD, "steel", made("tube", "25 x 2 E235 tube, 900 long, a "
               "rubber grip; slides into the lever's socket"))
        D.parts[HD]["loose"] = True
        yh = 160.0 if end == "front" else -160.0
        xh0 = Pl[0] - (450.0 if end == "front" else -450.0) * 0.0
        D.body(HD, looked(cyl("handle", (xh0 - 450.0, yh, 12.5),
                              (xh0 + 450.0, yh, 12.5), 12.5, 10.5),
                          SH.ORANGE))
    return info


def jack_refs(D, C, JG):
    """The car's jacking points and its tires at the lifted height
    (references, not in the BOM): the front floor cross, the rear
    jacking bar with its stubs, the four tires hanging in droop."""
    L = JG["lift_mm"]
    ft, rb = C["front_tube"], C["rear_bar"]
    R = "Car: jacking points, lifted (reference)"
    D.part(R, "steel", {"source": "reference"}, group=REF_GROUP)
    D.parts[R]["ref"] = True
    D.body(R, looked(cyl("front jacking tube", (ft["x"], ft["y"][0],
                                              ft["z"] + L),
                         (ft["x"], ft["y"][1], ft["z"] + L), ft["r"],
                         ft["r"] - 1.65), SH.STEEL))
    D.body(R, looked(cyl("rear jacking bar", (rb["x"], rb["y"][0], rb["z"] + L),
                         (rb["x"], rb["y"][1], rb["z"] + L), rb["r"],
                         rb["r"] - 1.65), SH.STEEL))
    TR = "Car: tires in droop, lifted (reference)"
    D.part(TR, "rubber", {"source": "reference"}, group=REF_GROUP)
    D.parts[TR]["ref"] = True
    zc = C["tire_r_loaded"] + L - C["droop_mm"]
    rf = C["tire_r_free"]
    tw = C["tire_w"]
    for x, tr in ((0.0, C["track_f"]), (C["wheelbase"], C["track_r"])):
        for s in (1.0, -1.0):
            yc = s * tr / 2.0
            D.body(TR, looked(cyl(f"tire {x:.0f} {s:+.0f}",
                                  (x, yc - tw / 2.0, zc),
                                  (x, yc + tw / 2.0, zc), rf, rf - 60.0),
                              SH.TYRE))
    return {"tire_bottom_z": zc - rf, "wheel_centre_z": zc}


# --- the TSAC hand cart (EV 8.1) -----------------------------------------------------
CART = {"o": (0.0, 1900.0),      # its centre in plan, beside the car
        "L": 820.0, "W": 560.0,  # the frame's tube centrelines
        "tube": (30.0, 2.0),
        "castor_h": 300.0,       # Blickle L-P 261R / B-P 261R: ESTIMATED
        "castor_plate": (110.0, 140.0, 4.0), "castor_holes": (80.0, 105.0),
        "wheel": (260.0, 85.0),
        "deck_t": 3.0, "handle_z": 1000.0, "handle_out": 45.0,
        "firewall_top": 1450.0, "transparent_from": 1300.0,
        "firewall_from": 345.0, "fw_t": 1.5, "pc_t": 4.0}


def _drill_tubes(bodies, screws):
    """Each tube body (`cyl`) drilled for every screw whose shank passes
    through it: (origin, axis, hole d, length) rows, cut by stage_systems
    after the tube's sweep. A screw crossing two tubes where they meet (a
    rail beside a side, a rail across a post) drills both."""
    for b in bodies:
        if b.get("k") != "cyl":
            continue
        a, c = np.asarray(b["a"], float), np.asarray(b["b"], float)
        ab = c - a
        L2 = float(ab @ ab)
        for o, ax, dd, dist in screws:
            o_, u = np.asarray(o, float), unit(np.asarray(ax, float))
            pts = o_ + np.linspace(0.0, dist, 41)[:, None] * u
            t = np.clip((pts - a) @ ab / L2, 0.0, 1.0)
            near = np.linalg.norm(pts - (a + t[:, None] * ab), axis=1)
            if float(near.min()) < b["r"] + dd / 2.0:
                b.setdefault("holes", []).append((o, ax, dd, dist))


def hand_cart(D, C):
    cx, cy = CART["o"]
    L, W = CART["L"], CART["W"]
    od, wall = CART["tube"]
    r = od / 2.0
    hc = CART["castor_h"]
    pl_x, pl_y, pl_t = CART["castor_plate"]
    zt = hc + 6.0 + r                    # the frame tubes' centres
    zdk = zt + r                         # the deck's underside
    X = lambda a: cx + a                 # noqa: E731
    Y = lambda b: cy + b                 # noqa: E731
    FR = "Hand cart frame"
    D.part(FR, "steel", made("weldment", "S235 30 x 2 tube, 6 mm castor "
           "plates, the TSAC's four tabs' tubes, the firewall's posts and "
           "rails, the handle, the brake's lugs; drawing"), drawing=True)
    t = CART
    xs = (-L / 2.0, L / 2.0)
    ys = (-W / 2.0, W / 2.0)
    # the perimeter and the inner rails under the TSAC's rear brackets
    tsac = C["tsac"]
    cont = tsac["container"]
    tcx = (cont["x"][0] + cont["x"][1]) / 2.0
    bolts = [(b[0] - tcx, b[1]) for b in tsac["bolts"]]
    x_front_bolts = min(b[0] for b in bolts)
    y_rear = max(abs(b[1]) for b in bolts)
    x_rear_bolts = max(b[0] for b in bolts)
    # the deck's M6s down through the sides (the deck below); every tube
    # a screw passes is drilled for it at the end (`_drill_tubes`)
    deck_x = (-180.0, 180.0)
    screws = [((X(x), Y(y), zt + r + 2.0), (0, 0, -1), HOLE["M6"],
               2 * r + 4.0) for x in deck_x for y in ys]
    screws += [((X(bx), Y(by), zt + r + 2.0), (0, 0, -1), HOLE["M8"],
                2 * r + 4.0) for bx, by in bolts]
    for k, y in enumerate(ys):
        D.body(FR, looked(cyl(f"side {k}", (X(xs[0] - r), Y(y), zt),
                              (X(xs[1] + r), Y(y), zt), r, r - wall),
                          SH.SATIN_BLACK))
    for k, x in enumerate(xs):
        D.body(FR, looked(cyl(f"end {k}", (X(x), Y(ys[0]), zt),
                              (X(x), Y(ys[1]), zt), r, r - wall),
                          SH.SATIN_BLACK))
    for s in (1.0, -1.0):
        D.body(FR, looked(cyl(f"inner rail {s:+.0f}",
                              (X(xs[0]), Y(s * y_rear), zt),
                              (X(xs[1]), Y(s * y_rear), zt), r, r - wall),
                          SH.SATIN_BLACK))
    D.body(FR, looked(cyl("front cross", (X(x_front_bolts), Y(ys[0]), zt),
                          (X(x_front_bolts), Y(ys[1]), zt), r, r - wall),
                      SH.SATIN_BLACK))
    # the castor plates under the corners, in from the ends so a 13 mm
    # socket (18 mm round) on each M8's nut clears the end tube by 4 mm
    CASTOR_IN = t["castor_holes"][0] / 2.0 + r + 18.0 / 2.0 + 4.0
    cpos = []
    for i, x in enumerate((xs[0] + CASTOR_IN, xs[1] - CASTOR_IN)):
        for j, y in enumerate((ys[0] + 25.0, ys[1] - 25.0)):
            cpos.append((x, y, i))
            D.body(FR, flat(f"castor plate {i}{j}",
                            rect(X(x - pl_x / 2), X(x + pl_x / 2),
                                 Y(y - pl_y / 2), Y(y + pl_y / 2)),
                            hc, 6.0,
                            [(X(x + sx * t["castor_holes"][0] / 2),
                              Y(y + sy * t["castor_holes"][1] / 2),
                              HOLE["M8"]) for sx in (-1, 1)
                             for sy in (-1, 1)], look=SH.SATIN_BLACK))
    # the firewall's posts at the handle end, rising past the handle
    xf = xs[1]
    zf_top = t["firewall_top"]
    # the firewall's M5s into the posts (below): the aluminium sheet's
    # three, the window's one
    fw_al_zs = (t["firewall_from"] + 40.0, 700.0,
                t["transparent_from"] - 40.0)
    fw_pc_zs = (zf_top - 40.0,)
    screws += [((X(xf) - r - 2.0, Y(y), z_), (1, 0, 0), HOLE["M5"],
                2 * r + 4.0) for y in ys for z_ in fw_al_zs + fw_pc_zs]
    for k, y in enumerate(ys):
        D.body(FR, looked(cyl(f"post {k}", (X(xf), Y(y), zt),
                              (X(xf), Y(y), zf_top), r, r - wall),
                          SH.SATIN_BLACK))
    for z in (t["firewall_from"] + 40.0, t["transparent_from"], zf_top):
        D.body(FR, looked(cyl(f"firewall rail {z:.0f}",
                              (X(xf), Y(ys[0]), z), (X(xf), Y(ys[1]), z),
                              r * 0.8, r * 0.8 - wall), SH.SATIN_BLACK))
    # the handle: a bar behind the firewall on two brackets
    xh = xf + r + t["handle_out"]
    zh = t["handle_z"]
    for k, y in enumerate((ys[0] + 40.0, ys[1] - 40.0)):
        D.body(FR, looked(cyl(f"handle bracket {k}", (X(xf), Y(y), zh),
                              (X(xh), Y(y), zh), 10.0, 8.0),
                          SH.SATIN_BLACK))
    D.body(FR, looked(cyl("handle", (X(xh), Y(ys[0] - 15.0), zh),
                          (X(xh), Y(ys[1] + 15.0), zh), 12.7, 10.7),
                      SH.SATIN_BLACK))
    # the deck: 3 mm aluminium over the tubes
    DK = "Hand cart deck"
    D.part(DK, "aluminum_6061_t6", made("sheet", "3 mm 5083 checker "
           "plate, laser-cut"), sheet={"material": "aluminum_6061_t6",
                                      "gauge": "3mm"})
    dhol = [(X(x), Y(y), HOLE["M6"]) for x in deck_x for y in ys]
    bh = [(X(bx), Y(by), HOLE["M8"]) for bx, by in bolts]
    dx0, dx1 = X(xs[0] - r), X(xf - r) - FS.WELD_GAP - 3.0
    D.body(DK, flat("deck", rect(dx0, dx1, Y(ys[0] - r), Y(ys[1] + r)),
                    zdk, t["deck_t"], dhol + bh, look=SH.ALU))
    for x_, y_, _ in dhol:
        D.bolt((x_, y_, zdk + t["deck_t"]), (0, 0, -1),
               t["deck_t"] + od, size="M6",
               why="the deck through the frame's tube")
    # the TSAC (a stand-in, not in the BOM): the container, its four
    # brackets where the car's bolts are (accumulator.json), on the deck
    TS = "TSAC (stand-in from accumulator.json)"
    D.part(TS, "aluminum_6061_t6", {"source": "reference"},
           mass_g=tsac["mass_kg"] * 1000.0)
    D.parts[TS]["ref"] = True
    D.parts[TS]["group"] = "TSAC hand cart"
    z0 = zdk + t["deck_t"]
    lx = cont["x"][1] - cont["x"][0]
    ly = cont["y"][1] - cont["y"][0]
    lz = cont["z"][1] - cont["z"][0]
    D.body(TS, SH.rplate("container", (X(-lx / 2), Y(-ly / 2), z0 + 4.0),
                         (1, 0, 0), (0, 1, 0), rect(0, lx, 0, ly),
                         lz - 4.0, 6.0, look=SH.ALU))
    D.body(TS, looked(flat("lid label (EV 5.3.5)", rect(
        X(-150.0), X(150.0), Y(-80.0), Y(80.0)), z0 + lz, 0.5),
        SH.WHITE))
    for k, (bx, by) in enumerate(bolts):
        D.body(TS, flat(f"bracket {k}", rect(X(bx - 16.0), X(bx + 16.0),
                                             Y(by - 14.0), Y(by + 14.0)),
                        z0, 4.0, [(X(bx), Y(by), HOLE["M8"])],
                        look=SH.ALU))
        D.bolt((X(bx), Y(by), z0 + 4.0), (0, 0, -1),
               4.0 + t["deck_t"] + od, size="M8",
               why="the TSAC's bracket through the deck and the frame "
               "(EV 8.1.8)")
    # the bracket plates span into the container: one stand-in solid
    # the castors: two swivel at the front, two fixed at the handle end
    for i, kind, pn in ((0, "swivel", "L-P 261R"),
                        (1, "fixed", "B-P 261R")):
        nm = f"Castor, {kind} (Blickle {pn}, pneumatic 260 mm)"
        D.part(nm, "steel", bought(
            "Blickle", f"{pn} (pneumatic tyre 260 x 85, pressed steel "
            "bracket, top plate)", 5200.0, "https://www.blickle.co.uk",
            "the L-P 261R is in Blickle's catalogue (checked 2026-12); "
            "the fixed B-P 261R by the series' naming, not checked; "
            "height, plate and mass ESTIMATED (EV 8.1.10: air tyres)",
            verified=(kind == "swivel")), mass_g=5200.0)
        for x, y, ii in cpos:
            if ii != i:
                continue
            ow = len([b for b in D.parts[nm]["bodies"]])
            tag = f"{ow}"
            px_, py_ = X(x), Y(y)
            off = 0.0
            D.body(nm, flat(f"plate {tag}", rect(px_ - pl_x / 2,
                                                 px_ + pl_x / 2,
                                                 py_ - pl_y / 2,
                                                 py_ + pl_y / 2),
                            hc - pl_t, pl_t,
                            [(px_ + sx * t["castor_holes"][0] / 2,
                              py_ + sy * t["castor_holes"][1] / 2,
                              HOLE["M8"]) for sx in (-1, 1)
                             for sy in (-1, 1)], look=SH.ZINC))
            wr, ww = t["wheel"][0] / 2.0, t["wheel"][1]
            wx = px_ + off
            for s_ in (1.0, -1.0):
                D.body(nm, front(f"fork {tag} {s_:+.0f}",
                                 [(py_ + s_ * (ww / 2 + 4.0) - 2.0,
                                   wr - 20.0),
                                  (py_ + s_ * (ww / 2 + 4.0) + 2.0,
                                   wr - 20.0),
                                  (py_ + s_ * (ww / 2 + 4.0) + 2.0,
                                   hc - pl_t),
                                  (py_ + s_ * (ww / 2 + 4.0) - 2.0,
                                   hc - pl_t)], wx - 25.0, 50.0,
                                 look=SH.ZINC))
            D.body(nm, SH.rev(f"tyre {tag}", (wx, py_ - ww / 2, wr),
                              (0, 1, 0), [(55.0, 0.0), (wr - 15.0, 0.0),
                                          (wr, 15.0, 6.0), (wr, ww - 15.0,
                                                            6.0),
                                          (wr - 15.0, ww), (55.0, ww)],
                              look=SH.TYRE))
            D.body(nm, SH.rev(f"hub {tag}", (wx, py_ - ww / 2 - 4.0, wr),
                              (0, 1, 0), [(0.0, 0.0), (55.0, 0.0),
                                          (55.0, ww + 8.0), (0.0, ww + 8.0)],
                              look=SH.ZINC))
            for sx, sy in ((-1, -1), (1, 1)):
                D.bolt((px_ + sx * t["castor_holes"][0] / 2,
                        py_ + sy * t["castor_holes"][1] / 2, hc - pl_t),
                       (0, 0, 1), pl_t + 6.0, size="M8",
                       why="the castor's top plate to the frame's plate")
    # the firewall (EV 8.1.7): 1.5 mm aluminium to 1.3 m, polycarbonate
    # (UL94 V-0) above, the cart's width, on the posts' TSAC side
    # the cart's width: its widest parts are the castor plates
    fy = (ys[0] + 25.0 - pl_y / 2.0, ys[1] - 25.0 + pl_y / 2.0)
    xfw = xf - r - FS.WELD_GAP
    FW = "Hand cart firewall (aluminium)"
    D.part(FW, "aluminum_6061_t6", made("sheet", "1.5 mm 5754, laser-cut: "
           "non-combustible (T 1.2.1), grounded to the frame"),
           sheet={"material": "aluminum_6061_t6", "gauge": "1.5mm"})
    fw_holes = [(Y(y), z, HOLE["M5"]) for y in ys for z in fw_al_zs]
    D.body(FW, plate("firewall", (xfw, Y(0.0), 0.0), (0, 1, 0), (0, 0, 1),
                     rect(fy[0], fy[1], t["firewall_from"],
                          t["transparent_from"]), t["fw_t"],
                     []))
    # (holes in a plate whose origin y is the cart's: rebuilt below)
    D.parts[FW]["bodies"][-1] = plate(
        "firewall", (xfw - t["fw_t"], 0.0, 0.0), (0, 1, 0), (0, 0, 1),
        rect(Y(fy[0]), Y(fy[1]), t["firewall_from"], t["transparent_from"]),
        t["fw_t"], fw_holes)
    D.parts[FW]["bodies"][-1]["look"] = SH.ALU
    PC = "Hand cart firewall window (polycarbonate)"
    D.part(PC, "polycarbonate", bought(
        "Covestro", "Makrolon UV FR (UL94 V-0) 4 mm sheet, cut to size",
        None, None, "a fire-retardant transparent sheet (T 1.2.1: UL94 "
        "V-0 at 4 mm); the grade not checked this round", verified=False))
    pc_holes = [(Y(y), z, HOLE["M5"]) for y in ys for z in fw_pc_zs]
    D.body(PC, plate("window", (xfw - t["pc_t"], 0.0, 0.0), (0, 1, 0),
                     (0, 0, 1), rect(Y(fy[0]), Y(fy[1]),
                                     t["transparent_from"], zf_top + 20.0),
                     t["pc_t"], pc_holes))
    D.parts[PC]["bodies"][-1]["look"] = SH.LENS_CLEAR
    for y_, z_, _ in fw_holes:
        D.bolt((xfw - t["fw_t"], y_, z_), (1, 0, 0),
               t["fw_t"] + od + FS.WELD_GAP,
               size="M5", why="the firewall to the posts")
    for y_, z_, _ in pc_holes:
        D.bolt((xfw - t["pc_t"], y_, z_), (1, 0, 0),
               t["pc_t"] + od + FS.WELD_GAP,
               size="M5", why="the window to the posts")
    # EV 8.1.11: the label (EV 5.3.5) on the firewall, under 1.3 m
    LB = "Hand cart label (EV 5.3.5)"
    D.part(LB, "aluminum_6061_t6", made("sheet", f"0.5 mm white "
           f"aluminium: '{CAR_NUMBER}', '{UNIVERSITY}', the ESO's phone "
           f"numbers in 25 mm black sans-serif (EV 5.3.5)"),
           sheet={"material": "aluminum_6061_t6", "gauge": "0.5mm"})
    lab_z = (1050.0, 1250.0)
    D.body(LB, plate("label", (xfw - t["fw_t"] - 0.5, 0.0, 0.0), (0, 1, 0),
                     (0, 0, 1), rect(Y(-180.0), Y(180.0), lab_z[0],
                                     lab_z[1]), 0.5, []))
    D.parts[LB]["bodies"][-1]["look"] = SH.WHITE
    D.joint("bond", (LB, (xfw - t["fw_t"] - 0.5, Y(0.0), 1150.0), "plane",
                     None, (1.0, 0, 0)),
            (FW, (xfw - t["fw_t"], Y(0.0), 1150.0), "plane", None,
             (-1.0, 0, 0)), "the label bonded to the firewall")
    # the dead-man brake (EV 8.1.3): a bar with rubber shoes pressed onto
    # the fixed wheels' tyres by a spring; a lever on the handle lifts it
    # through a cable when squeezed
    BB = "Hand cart brake bar"
    D.part(BB, "steel", made("weldment", "S235 15 x 15 bar, two 4 mm "
           "arms to the pivot, the shoes' backing plates; drawing"),
           drawing=True)
    wr = t["wheel"][0] / 2.0
    xw = X(xs[1] - CASTOR_IN)                    # the fixed wheels' axle
    # the shoe bears on the tread 70 mm ahead of the axle (clear of the
    # castor's fork), tangent there: n the tread's normal, tg along it
    off_ = 70.0
    zc_ = wr
    pc = np.array([xw - off_, zc_ + math.sqrt(wr ** 2 - off_ ** 2)])
    nn_ = (pc - np.array([xw, zc_])) / wr
    tg_ = np.array([nn_[1], -nn_[0]])
    xs_b = float(pc[0])
    zs = float(pc[1])

    def tilted(c0, c1, half):
        """A rectangle along the tread's tangent, from c0 to c1 along n."""
        return [tuple(pc + nn_ * c + tg_ * h) for c, h in
                ((c0, -half), (c0, half), (c1, half), (c1, -half))]
    ywh = [Y(y) for y in (ys[0] + 25.0, ys[1] - 25.0)]
    D.body(BB, side("bar", tilted(8.0, 23.0, 10.0), ywh[0] - 50.0,
                    ywh[1] + 50.0, look=SH.SATIN_BLACK))
    bar_top = pc + nn_ * 23.0                    # the bar's top, centre
    xpv = X(xs[0] + 300.0)                       # the pivot, ahead
    ya_ = y_rear - 22.0                          # the arms, inboard of
    for k, sg in enumerate((-1.0, 1.0)):         # the inner rails
        y_ = Y(sg * ya_)
        c1 = pc + nn_ * 8.0 - tg_ * 10.0
        c2 = pc + nn_ * 23.0 - tg_ * 10.0
        D.body(BB, side(f"arm {k}", [(xpv - 10.0, zt - r - 30.0),
                                     tuple(c1), tuple(c2),
                                     (xpv + 10.0, zt - r - 15.0),
                                     (xpv - 10.0, zt - r - 15.0)],
                        y_ - 2.0, y_ + 2.0,
                        holes=[(xpv, zt - r - 22.0, HOLE["M8"])],
                        look=SH.SATIN_BLACK))
        # its lug, hanging from the inner rail
        ly0 = y_ + 2.0 if sg > 0 else y_ - 8.0
        D.body(FR, side(f"brake lug {k}", [(xpv - 15.0, zt - r - 36.0),
                                           (xpv + 15.0, zt - r - 36.0),
                                           (xpv + 15.0, zt - 4.0),
                                           (xpv - 15.0, zt - 4.0)],
                        ly0, ly0 + 6.0,
                        holes=[(xpv, zt - r - 22.0, HOLE["M8"])],
                        look=SH.SATIN_BLACK))
        hy = ly0 + 6.0 if sg > 0 else ly0
        D.bolt((xpv, hy, zt - r - 22.0), (0, -sg, 0), 10.0,
               size="M8", why="the brake bar's pivot in its lug")
    # the spring's seat: a plate off the left arm under the inner rail
    seat_x = float(c2[0]) - 30.0
    seat_z = zt - r - 24.0
    D.body(BB, flat("spring seat", rect(seat_x - 15.0, seat_x + 15.0,
                                        Y(ya_ - 2.0), Y(y_rear + 15.0)),
                    seat_z - 4.0, 4.0, look=SH.SATIN_BLACK))
    SHO = "Hand cart brake shoes (rubber)"
    D.part(SHO, "rubber", made("cast", "NR 70 Shore A pads moulded to "
           "the drawing, bonded to the bar"), drawing=True)
    for k, y_ in enumerate(ywh):
        D.body(SHO, side(f"shoe {k}", tilted(0.0, 8.0, 30.0), y_ - 40.0,
                         y_ + 40.0, look=SH.BLACK))
    pb_ = pc + nn_ * 8.0
    D.joint("bond", (SHO, (float(pb_[0]), ywh[0], float(pb_[1])), "plane",
                     None, None),
            (BB, (float(pb_[0]), ywh[0], float(pb_[1])), "plane", None,
             None), "the shoes bonded to the brake bar")
    LVR = "Brake lever and cable (dead-man, on the handle)"
    D.part(LVR, "aluminum_6061_t6", bought(
        "Shimano", "BL-M4100 brake lever with a Jagwire cable (squeezed: "
        "released)", 160.0, None, "a bicycle brake lever: the cable lifts "
        "the bar while the lever is squeezed; let go, the spring brakes "
        "(EV 8.1.3); part numbers not checked this round",
        verified=False), mass_g=160.0)
    yl = Y(ys[1] - 90.0)
    D.body(LVR, SH.rev("clamp", (X(xh), yl - 10.0, zh), (0, 1, 0),
                       [(12.7, 0.0), (19.0, 0.0), (19.0, 20.0),
                        (12.7, 20.0)], look=SH.BLACK))
    D.body(LVR, side("blade", [(X(xh) + 19.5, zh - 20.0),
                               (X(xh) + 29.5, zh - 20.0),
                               (X(xh) + 29.5, zh + 90.0),
                               (X(xh) + 19.5, zh + 90.0)], yl - 4.0,
                     yl + 4.0, look=SH.BLACK))
    D.joint("clamp", (LVR, (X(xh), yl, zh + 12.7), "cylinder", 12.7,
                      None),
            (FR, (X(xh), yl, zh + 12.7), "cylinder", 12.7, None),
            "the lever clamped on the handle")
    SP = "Brake spring"
    D.part(SP, "steel", bought("Lesjöfors", "compression spring, 2.5 wire, "
           "25 OD, ~200 N at its fitted length (the shoes' preload)", 30.0,
           None, "sized here (numbers()); a catalogue part not picked",
           verified=False), mass_g=30.0)
    ysp = Y(y_rear)
    D.body(SP, looked(cyl("spring", (seat_x, ysp, seat_z),
                          (seat_x, ysp, zt - r), 12.5, 10.0), SH.STEEL))
    D.joint("clip", (SP, (seat_x, ysp, seat_z), "plane", None,
                     (0, 0, -1.0)),
            (BB, (seat_x, ysp, seat_z), "plane", None, (0, 0, 1.0)),
            "the spring on its seat on the brake bar")
    D.joint("clip", (SP, (seat_x, ysp, zt - r), "plane", None, (0, 0, 1.0)),
            (FR, (seat_x, ysp, zt - r), "cylinder", r, None),
            "the spring's top against the frame's inner rail")
    _drill_tubes(D.parts[FR]["bodies"], screws)
    return {"centre": (cx, cy), "deck_z": z0, "tsac_top": z0 + lz,
            "tsac_plan": {"x": (X(-lx / 2 - 0.0), X(lx / 2)),
                          "y": (Y(-ly / 2), Y(ly / 2)),
                          "brackets": [(X(bx), Y(by)) for bx, by in bolts]},
            "handle_z": zh, "firewall": {"x": xfw, "y": (Y(fy[0]),
                                                         Y(fy[1])),
                                         "z": (t["firewall_from"],
                                               zf_top + 20.0),
                                         "transparent_from":
                                         t["transparent_from"]},
            "label_top_z": lab_z[1], "tsac_len": lx,
            "brake": {"shoes": 2, "wheel_r": wr},
            "castors": cpos}


# --- the charger (EV 7.1) -------------------------------------------------------------
CH = {"o": (0.0, -1900.0),
      "charger": (380.0, 252.0, 112.0),    # HK-LF 6.6 kW: ESTIMATED
      "charger_kg": 9.0,
      "box": (400.0, 300.0, 155.0),         # w (y), h (z), d (x)
      "stand_h": 1350.0}


def charger(D, C):
    cx, cy = CH["o"]
    X = lambda a: cx + a                 # noqa: E731
    Y = lambda b: cy + b                 # noqa: E731
    ST = "Charger stand"
    D.part(ST, "steel", made("weldment", "S235 30 x 2 tube: two posts on "
           "feet, two rails for the charger, two for the control box; "
           "grounded to PE (EV 7.1.3); drawing"), drawing=True)
    r = 15.0
    ys = (-260.0, 260.0)
    for k, y in enumerate(ys):
        D.body(ST, looked(cyl(f"foot {k}", (X(-250.0), Y(y), r),
                              (X(250.0), Y(y), r), r, r - 2.0),
                          SH.SATIN_BLACK))
        D.body(ST, looked(cyl(f"post {k}", (X(0.0), Y(y), 2 * r),
                              (X(0.0), Y(y), CH["stand_h"]), r, r - 2.0),
                          SH.SATIN_BLACK))
    rails = {"charger": (300.0, 300.0 + 200.0), "box": (950.0, 1150.0)}
    lx, ly, lz = CH["charger"]
    # the M6s through the rails: the charger's ears' (EAR_OUT beyond its
    # sides) and the control box's (BOX_BOLT_Y each side of the middle);
    # the rails drilled where they are
    EAR_OUT, BOX_BOLT_Y = 12.0, 150.0
    rail_y = {"charger": (-(ly / 2 + EAR_OUT), ly / 2 + EAR_OUT),
              "box": (-BOX_BOLT_Y, BOX_BOLT_Y)}
    for nm_, zz in rails.items():
        for z in zz:
            b = looked(cyl(f"{nm_} rail {z:.0f}",
                           (X(0.0), Y(ys[0]), z),
                           (X(0.0), Y(ys[1]), z), r, r - 2.0),
                       SH.SATIN_BLACK)
            b["holes"] = [((X(r + 2.0), Y(yy), z), (-1, 0, 0), HOLE["M6"],
                           2 * r + 4.0) for yy in rail_y[nm_]]
            D.body(ST, b)
    D.body(ST, looked(cyl("top", (X(0.0), Y(ys[0]), CH["stand_h"]),
                          (X(0.0), Y(ys[1]), CH["stand_h"]), r, r - 2.0),
                      SH.SATIN_BLACK))
    # the charger: bought, on its four ears to the lower rails' front
    CG = "Charger (TC Charger HK-LF-540-12, 6.6 kW)"
    D.part(CG, "aluminum_6061_t6", bought(
        "TC Charger (Elcon)", "HK-LF-540-12 (6.6 kW, CAN bus)",
        CH["charger_kg"] * 1000.0, "https://www.evlithium.com", "the 540 V "
        "6.6 kW unit is listed with 0-720 V / 0-12 A out (Evlithium; the "
        "CANEV sheet names the model, its output table is an image): set "
        "by CAN to 588 V (140 x 4.2 V, accumulator.json) and 11 A (3.7 A "
        "a cell, under the P50B's 25 A charge limit); AC 90-264 V in, CE; "
        "envelope and mass ESTIMATED", verified=True),
        mass_g=CH["charger_kg"] * 1000.0)
    xc0 = X(r + FS.WELD_GAP)
    z_c = (rails["charger"][0] - 60.0, rails["charger"][0] - 60.0 + lx)
    D.body(CG, SH.rplate("body", (xc0, Y(-ly / 2), z_c[0]), (0, 1, 0),
                         (0, 0, 1), rect(0, ly, 0, lx), lz, 8.0,
                         look=SH.ALU))
    ears = [(Y(yy), z) for yy in rail_y["charger"]
            for z in rails["charger"]]
    for k, (y_, z_) in enumerate(ears):
        s = 1.0 if y_ > Y(0.0) else -1.0
        D.body(CG, front(f"ear {k}", rect(y_ - 12.0 if s > 0 else y_ - 12.0,
                                          y_ + 12.0, z_ - 15.0, z_ + 15.0),
                         xc0, 4.0, [(y_, z_, HOLE["M6"])], look=SH.ALU))
    for y_, z_ in ears:
        D.bolt((xc0 + 4.0, y_, z_), (-1, 0, 0), 4.0 + 2 * r + FS.WELD_GAP,
               size="M6", why="the charger's ear through the stand's rail")
    # the control box (EV 7.1.5): a steel enclosure on the upper rails
    bw, bh, bd = CH["box"]
    BX = "Charger control box (Rittal AX, 400 x 300 x 155)"
    D.part(BX, "steel", bought(
        "Rittal", "AX compact enclosure, sheet steel, 400 x 300 x 155 "
        "(W x H x D), with its mounting plate", 6500.0, "https://www."
        "rittal.com", "the AX range has this size; the order number not "
        "checked this round; drilled for the devices (EV 7.1.5); "
        "grounded to PE (EV 7.1.3)", verified=False), mass_g=6500.0)
    xb0 = X(r + FS.WELD_GAP)
    zb0 = rails["box"][0] - 50.0
    door_x = xb0 + bd
    bt = 1.5                                   # the enclosure's sheet
    D.body(BX, plate("back", (xb0, 0.0, 0.0), (0, 1, 0), (0, 0, 1),
                     rect(Y(-bw / 2), Y(bw / 2), zb0, zb0 + bh), bt,
                     [(Y(yy), z, HOLE["M6"]) for yy in rail_y["box"]
                      for z in rails["box"]]))
    D.parts[BX]["bodies"][-1]["look"] = SH.WHITE
    for k, (y0_, y1_, z0_, z1_) in enumerate((
            (-bw / 2, bw / 2, 0.0, bt), (-bw / 2, bw / 2, bh - bt, bh),
            (-bw / 2, -bw / 2 + bt, bt, bh - bt),
            (bw / 2 - bt, bw / 2, bt, bh - bt))):
        D.body(BX, front(f"wall {k}", rect(Y(y0_), Y(y1_), zb0 + z0_,
                                           zb0 + z1_), xb0 + bt,
                         bd - 2.0 - bt, look=SH.WHITE))
    # the door: devices in a row, each with its label under it
    devs = [("E-stop", -120.0, 220.0), ("IMD", -10.0, 240.0),
            ("AMS", 50.0, 240.0), ("TS OFF", 110.0, 240.0),
            ("TS+", 40.0, 120.0), ("TS-", 100.0, 120.0),
            ("LEAD", -120.0, 60.0)]
    door_holes = [(bw / 2 + dy, dz, 22.3) for nm_, dy, dz in devs
                  if nm_ in ("E-stop", "IMD", "AMS", "TS OFF")]
    door_holes += [(bw / 2 + dy, dz, 12.0) for nm_, dy, dz in devs
                   if nm_ in ("TS+", "TS-")]
    D.body(BX, plate("door", (door_x - 2.0, Y(-bw / 2), zb0), (0, 1, 0),
                     (0, 0, 1), rect(0, bw, 0, bh), 2.0, door_holes))
    D.parts[BX]["bodies"][-1]["look"] = SH.WHITE
    # a hole for the charging lead's gland in the box's floor
    for yy in rail_y["box"]:
        for z in rails["box"]:
            D.bolt((xb0 + bt, Y(yy), z), (-1, 0, 0),
                   bt + 2 * r + FS.WELD_GAP,
                   size="M6", why="the control box to the stand's rail")
    door_face = door_x
    n_out = (1.0, 0.0, 0.0)
    m22parts = {
        "E-stop": ("Charger emergency stop 45 mm (Eaton M22-PVT45P-MPI + "
                   "M22-A + M22-K01)", "M22-PVT45P-MPI with M22-A and "
                   "M22-K01", "mush45", SH.RED, 85.0, True,
                   "45 mm push-type head (EV 7.1.5: >= 40 mm), opens the "
                   "charging SDC (EV 7.2.1)"),
        "IMD": ("Charger IMD indicator (Eaton M22-L-R + M22-LED230-R)",
                "M22-L-R with an LED element (red); EV 6.3.8", "lamp",
                SH.LENS_RED, 40.0, False, "M22 family envelope"),
        "AMS": ("Charger AMS indicator (Eaton M22-L-R + M22-LED230-R)",
                "M22-L-R with an LED element (red); EV 5.8.12", "lamp",
                SH.LENS_RED, 40.0, False, "M22 family envelope"),
        "TS OFF": ("Charger TS OFF indicator (Eaton M22-L-G + "
                   "M22-LED230-G)", "M22-L-G with an LED element (green): "
                   "the TSAL's green (EV 4.10.3)", "lamp", SH.GREEN, 40.0,
                   False, "M22 family envelope")}
    dev_pos = {}
    for nm_, dy, dz in devs:
        p = (door_face, Y(dy), zb0 + dz)
        dev_pos[nm_] = p
        if nm_ not in m22parts:
            continue
        pn_name, pn, kind, look, mg, ver, note = m22parts[nm_]
        D.part(pn_name, "plastic_black", bought("Eaton", pn, mg, None, note,
                                                verified=ver), mass_g=mg)
        for b_ in SH.m22(nm_, p, n_out, kind=kind, cap=look, panel_t=2.0,
                         contacts=1, up=(0, 0, 1)):
            D.body(pn_name, b_)
        D.joint("clamp", (pn_name, (door_face - 1.0, p[1], p[2] + 11.15),
                          "cylinder", 11.15, None),
                (BX, (door_face - 1.0, p[1], p[2] + 11.15), "cylinder",
                 11.15, None), f"the {nm_} held in the door by its M22-A")
    # the TSMPs (EV 4.7 via EV 7.1.5) on an orange field
    OR = "Charger TSMP plate (orange)"
    D.part(OR, "plastic_white", made("sheet", "1.5 mm orange PVC-free "
           "laminate, engraved 'TS+' 'TS-' (EV 4.7.4)"),
           sheet={"material": "aluminum_6061_t6", "gauge": "1.5mm"})
    D.body(OR, plate("plate", (door_face, 0.0, 0.0), (0, 1, 0), (0, 0, 1),
                     rect(Y(10.0), Y(130.0), zb0 + 90.0, zb0 + 150.0), 1.5,
                     [(Y(dy), zb0 + dz, 12.0) for nm_, dy, dz in devs
                      if nm_ in ("TS+", "TS-")]))
    D.parts[OR]["bodies"][-1]["look"] = SH.ORANGE
    D.joint("bond", (OR, (door_face, Y(20.0), zb0 + 100.0), "plane", None,
                     (-1.0, 0, 0)),
            (BX, (door_face, Y(20.0), zb0 + 100.0), "plane", None,
             (1.0, 0, 0)), "the TSMP field bonded on the door")
    TJ = "Charger TSMP socket (4 mm, shrouded)"
    D.part(TJ, "plastic_white", bought(
        "Staubli", "SLB4-F/N (4 mm shrouded panel socket, CAT III 600 V)",
        36.0, None, "as the car's TSMPs (fs_systems); envelope ESTIMATED; "
        "behind a 15 kOhm resistor each (EV 4.7.6) inside the box",
        verified=False), mass_g=36.0)
    for nm_ in ("TS+", "TS-"):
        p = dev_pos[nm_]
        D.body(TJ, SH.rev(f"{nm_} collar", (p[0] + 1.5, p[1], p[2]),
                          (1, 0, 0), [(2.0, 0.0), (8.0, 0.0),
                                      (8.0, 6.0, 1.0), (2.0, 8.0)],
                          look=SH.RED))
        D.body(TJ, SH.rev(f"{nm_} body", (p[0] - 30.0, p[1], p[2]),
                          (1, 0, 0), [(2.0, 0.0), (6.0, 0.0), (6.0, 31.5),
                                      (2.0, 31.5)], look=SH.ZINC))
        D.joint("clamp", (TJ, (p[0] - 1.0, p[1], p[2] + 6.0), "cylinder",
                          6.0, None),
                (BX, (p[0] - 1.0, p[1], p[2] + 6.0), "cylinder", 6.0,
                 None), f"the {nm_} socket held in the door by its nut")
    # EV 7.1.8: a label under every device and at the lead's gland
    LBL = "Charger labels (engraved, EV 7.1.8)"
    D.part(LBL, "plastic_white", made("sheet", "1.5 mm engraved "
           "two-ply laminate, white on black: 'EMERGENCY STOP', 'IMD', "
           "'AMS', 'TS OFF', 'TS+', 'TS-', 'CHARGING LEAD 588 V DC'; "
           "bonded"), sheet={"material": "aluminum_6061_t6", "gauge": "1.5mm"})
    lab = []
    for nm_, dy, dz in devs:
        zz = dz - (36.0 if nm_ == "E-stop" else 24.0)
        if nm_ in ("TS+", "TS-"):
            zz = dz + 42.0           # over the orange field
        if nm_ == "LEAD":           # 'CHARGING LEAD': the output's label
            zz = dz
        w_ = 70.0 if nm_ in ("E-stop", "LEAD") else 46.0
        D.body(LBL, plate(f"label {nm_}", (door_face, 0.0, 0.0), (0, 1, 0),
                          (0, 0, 1), rect(Y(dy - w_ / 2), Y(dy + w_ / 2),
                                          zb0 + zz - 7.0, zb0 + zz + 7.0),
                          1.0, []))
        D.parts[LBL]["bodies"][-1]["look"] = SH.BLACK
        lab.append((nm_, Y(dy), zb0 + zz))
    D.joint("bond", (LBL, (door_face, lab[0][1], lab[0][2]), "plane", None,
                     (-1.0, 0, 0)),
            (BX, (door_face, lab[0][1], lab[0][2]), "plane", None,
             (1.0, 0, 0)), "the labels bonded on the door")
    # the charging lead (EV 7.1.4: orange) from the charger's output to
    # the TSAC's plug, hanging by the stand's post (stowed)
    LD = "Charging lead (orange, 2 x 2.5 mm2, with the TSAC's plug)"
    D.part(LD, "copper", bought(
        "LAPP", "OLFLEX HV EV T6 FHLR2GCB2G 1x2.5 (orange) x 2 in an "
        "orange sleeve, 2.5 m; Amphenol ePower-Lite plug with HVIL",
        900.0, None, "orange TS lead (EV 7.1.4), its interlock in the "
        "charging SDC (EV 7.2.1); mass ESTIMATED", verified=False),
        mass_g=900.0)
    out = (xc0 + lz, Y(0.0), z_c[0] + 30.0)
    hook = (X(r + 5.0), Y(-200.0), 700.0)
    pts = [out, (out[0] + 60.0, out[1], out[2]),
           (out[0] + 60.0, Y(-200.0), 640.0),
           (hook[0] + 25.0, hook[1], hook[2] - 20.0)]
    D.body(LD, {"k": "pipe", "name": "lead", "pts": [list(map(float, p))
                                                     for p in pts],
                "od": 14.0, "wall": 0.0, "rb": 40.0, "look": SH.ORANGE})
    D.body(LD, looked(SH.rplate("plug", (hook[0] + 10.0, hook[1] - 30.0,
                                         hook[2] - 120.0), (0, 1, 0),
                                (0, 0, 1), rect(0, 60.0, 0, 100.0), 45.0,
                                8.0), SH.ORANGE))
    D.joint("clip", (LD, out, "plane", None, None),
            (CG, out, "plane", None, (1.0, 0, 0)),
            "the lead plugged into the charger's output")
    return {"door_face_x": door_face, "devices": {k: list(v) for k, v in
                                                  dev_pos.items()},
            "labels": lab, "estop_d": 45.0}


# --- the numbers -------------------------------------------------------------------------
def numbers(C, JG, jinfo, pb, cart):
    """The hand checks the rows read."""
    out = {}
    # T 13.2.1: all four wheels >= 75 mm up: the pickup's lift less the
    # droop (the wheels hang) and the tire's growth to its free radius
    L = JG["lift_mm"]
    clear = L - C["droop_mm"] - (C["tire_r_free"] - C["tire_r_loaded"])
    out["lift"] = {"lift_at_pickups_mm": round(L, 1),
                   "droop_mm": C["droop_mm"],
                   "tire_growth_mm": round(C["tire_r_free"] -
                                           C["tire_r_loaded"], 2),
                   "wheel_clearance_mm": round(clear, 1), "min_mm": 75.0,
                   "how": "lift at both pickups (the levers' rotation, "
                   "solved) - droop travel (fs_hardpoints.DROOP_MM) - "
                   "(free - loaded tire radius, fs_spec): the wheels hang "
                   "at full droop, the tires unloaded",
                   "front_phi_deg": round(math.degrees(JG["front"]["phi"]),
                                          2),
                   "rear_phi_deg": round(math.degrees(JG["rear"]["phi"]),
                                         2)}
    # the support: the car on its two saddles, the jacks on the ground
    xs_f, xs_r = C["front_tube"]["x"], C["rear_bar"]["x"]
    out["support"] = {}
    for tag, m, cog in (("with driver", C["mass_with_driver_kg"],
                         C["cog_with_driver"]),
                        ("without driver", C["mass_without_driver_kg"],
                         C["cog_without_driver"])):
        W = m * G
        Fr = W * (cog[0] - xs_f) / (xs_r - xs_f)
        Ff = W - Fr
        out["support"][tag] = {"front_n": round(Ff, 0),
                               "rear_n": round(Fr, 0)}
    cog = C["cog_with_driver"]
    hcog = cog[2] + L
    # the saddles: the car's support polygon (two lines across)
    half = SADDLE_W / 2.0
    poly_s = [(xs_f, -half), (xs_r, -half), (xs_r, half), (xs_f, half)]
    ground = []
    for end in ("front", "rear"):
        ground += jinfo[end]["ground"]
    hull = SH.convex_hull(ground)
    out["cog_inside"] = {
        "cog_mm": cog, "cog_height_lifted_mm": round(hcog, 1),
        "saddles": {"polygon": poly_s,
                    "inside": _inside(poly_s, cog[:2]),
                    "margin_mm": round(_margin(poly_s, cog[:2]), 1)},
        "ground": {"hull": [[round(a, 1), round(b, 1)] for a, b in hull],
                   "inside": _inside(hull, cog[:2]),
                   "margin_mm": round(_margin(hull, cog[:2]), 1)}}
    m_ = min(out["cog_inside"]["saddles"]["margin_mm"],
             out["cog_inside"]["ground"]["margin_mm"])
    out["cog_inside"]["tip_angle_deg"] = round(math.degrees(math.atan2(
        m_, hcog)), 1)
    out["cog_inside"]["side_push_to_tip_n"] = round(
        C["mass_with_driver_kg"] * G * m_ / hcog, 0)
    # the levers' arms and props under the driver's car (S355 260 MPa
    # yield over 16 mm)
    out["levers"] = {}
    for end in ("front", "rear"):
        J = JG[end]
        F = out["support"]["with driver"]["front_n" if end == "front"
                                          else "rear_n"]
        arm = abs(J["S1"][0] - J["P"][0])
        M = F * arm                                 # N mm at the pivot
        w, h = J["arm_w"], J["arm_h"]
        Z = w * h ** 2 / 6.0
        sig = M / Z
        # the prop takes the arm's moment about the pivot
        lp = abs(jinfo[end]["prop_x"] - jinfo[end]["pivot_lifted"][0])
        Fp = M / lp
        tau = Fp / (2 * math.pi * 6.0 ** 2)          # the M12 in double shear
        out["levers"][end] = {
            "saddle_load_n": F, "lever_mm": round(arm, 1),
            "moment_nm": round(M / 1000.0, 1), "arm_mm": [w, h],
            "sigma_mpa": round(sig, 1), "fos_yield_s355": round(355.0 / sig,
                                                                2),
            "prop_n": round(Fp, 0), "pin_tau_mpa": round(tau, 1)}
    # T 13.1.4: the push bar stopping and pulling the car: two people's
    # 500 N each along the bar (a pinned two-force member: the arms bend
    # by their offset from the line pin-handle)
    hole = pb["hole"]
    a = np.array([hole[0], hole[2]])
    b = np.array(pb["handle"])
    d = unit(b - a)
    off = max(abs(float(d[0] * (p[1] - a[1]) - d[1] * (p[0] - a[0])))
              for p in pb["arm"])
    F = 1000.0
    od, wall = pb["tube"]
    di = od - 2 * wall
    Z = math.pi / 32.0 * (od ** 4 - di ** 4) / od
    sig = (F / 2.0) * off / Z
    out["push_bar"] = {"force_n": F, "offset_mm": round(off, 1),
                       "sigma_mpa": round(sig, 1),
                       "fos_yield_e355": round(355.0 / sig, 2),
                       "decel_g_car_with_driver": round(
                           F / (C["mass_with_driver_kg"] * G), 3),
                       "handle_z_mm": pb["handle"][1],
                       "handle_width_mm": 2 * pb["handle_half"],
                       "pin_mm": pb["pin_d"], "hole_mm": pb["hole_d"],
                       "fork_gap_mm": pb["fork_gap"], "eye_t_mm": pb["eye_t"]}
    # EV 8.1.4: the dead-man brake stops the loaded cart: two shoes on the
    # tyres' tread, the spring's force through the bar's lever
    m_cart = C["tsac"]["mass_kg"] + 32.0          # the cart ESTIMATED
    a_need = 1.5 ** 2 / (2 * 0.5)                  # walking pace in 0.5 m
    F_need = m_cart * a_need
    mu = 0.6                                       # rubber on rubber
    spring_n = 200.0
    per_shoe = spring_n                            # the bar's lever ~1
    F_brake = 2 * mu * per_shoe
    out["cart_brake"] = {"loaded_kg_estimate": round(m_cart, 1),
                         "decel_needed_ms2": round(a_need, 2),
                         "force_needed_n": round(F_need, 0),
                         "brake_force_n": round(F_brake, 0),
                         "how": "two shoes on the fixed wheels' tread, "
                         "mu 0.6, the spring's 200 N each; stopping from "
                         "1.5 m/s in 0.5 m",
                         "pass": F_brake >= F_need}
    return out


def _inside(poly, p):
    x, y = p
    n = len(poly)
    c = False
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        if (y1 > y) != (y2 > y):
            xi = x1 + (y - y1) * (x2 - x1) / (y2 - y1)
            if x < xi:
                c = not c
    return c


def _margin(poly, p):
    P = np.array(p, float)
    best = 1e9
    n = len(poly)
    for i in range(n):
        a = np.array(poly[i], float)
        b = np.array(poly[(i + 1) % n], float)
        ab = b - a
        t = max(0.0, min(1.0, float((P - a) @ ab / (ab @ ab))))
        best = min(best, float(np.linalg.norm(P - (a + t * ab))))
    return best if _inside(poly, p) else -best


def car_plan(C):
    """The car's plan view as a union of shapes: the frame graph's hull,
    the wings' boxes (aero.json), the nose, the undertray, the tires."""
    shapes = [SH.convex_hull([tuple(p) for p in C["frame_xy"]])]
    for k, bb in C["wings"].items():
        x0, y0 = bb["min"][0], bb["min"][1]
        x1, y1 = bb["max"][0], bb["max"][1]
        shapes.append([(x0, y0), (x1, y0), (x1, y1), (x0, y1)])
    n = C["nose"]
    shapes.append([(n["x"][0], -n["rear"]["half"]),
                   (n["x"][1] + 20.0, -n["rear"]["half"]),
                   (n["x"][1] + 20.0, n["rear"]["half"]),
                   (n["x"][0], n["rear"]["half"])])
    u = C["undertray"]
    shapes.append([(u["x"][0], -u["half"]), (u["x"][1], -u["half"]),
                   (u["x"][1], u["half"]), (u["x"][0], u["half"])])
    return shapes


def in_plan(shapes, pts):
    """Each point inside one of the shapes (with the worst point's
    margin: its distance inside the shape that holds it best)."""
    worst = None
    for p in pts:
        best = max(_margin(s, p) for s in shapes)
        if worst is None or best < worst[0]:
            worst = (best, p)
    return {"inside": worst[0] >= 0.0, "worst_margin_mm": round(worst[0], 1),
            "worst_point": [round(v, 1) for v in worst[1]]}


def design(g=None):
    C = car_inputs(g)
    D = FS.Design()
    D.group = "Push bar"
    pb = push_bar(D, C)
    D.group = REF_GROUP
    push_bar_eyes_ref(D, C)
    JG = jack_geometry(C)
    D.group = "Jacks"
    jinfo = jacks(D, C, JG)
    D.group = REF_GROUP
    refs = jack_refs(D, C, JG)
    D.group = "TSAC hand cart"
    cart = hand_cart(D, C)
    D.group = "Charger"
    chg = charger(D, C)
    D.group = None
    nums = numbers(C, JG, jinfo, pb, cart)
    return {"parts": D.parts, "fasteners": D.fasteners, "joints": D.joints,
            "C": C, "JG": JG, "jacks": jinfo, "refs": refs, "push_bar": pb,
            "cart": cart, "charger": chg, "numbers": nums}


if __name__ == "__main__":
    out = design()
    print(json.dumps({k: out[k] for k in ("numbers", "jacks")}, indent=1,
                     default=str)[:6000])
