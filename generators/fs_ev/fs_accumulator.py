# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Phase 6 of the Formula Student EV (docs/plans/formula-student-ev.md): the
accumulator -- cells, segments and sections to EV 5, the container in sheet
metal, its mounts to the frame, and the numbers its 40/40/20 g load cases
and the placement rules are judged with.

Nothing here decides the frame: the envelope is fs_spec.ACCUMULATOR_BOX (the
frame was built around it) and the mounting nodes are fs_frame.design()'s.
The electrical design (busbar layout, AMS, AIRs, fuse, precharge, IMD,
connectors, maintenance plugs) is OUT OF SCOPE: those are ENVELOPES, sized
as said on their lines, so they occupy space and mass and nothing more.

Coordinates are the car frame of fs_spec (x rearward from the front axle, y
to the driver's left, z up from the road), millimetres. Every container part
is modelled where it sits in the car; a segment is modelled at its own
origin (its holder footprint's minimum corner) and placed five times.

Vocabulary (FS Rules 2027 EV 5.1.3/5.1.4): a SEGMENT is the electrical unit
(28s3p here, one module that lifts out), a SECTION the walled compartment
that holds it. One segment per section.
"""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(ROOT, "generators"))
sys.path.insert(0, os.path.join(ROOT, "generators", "grill"))

import fs_spec as S          # noqa: E402

G = S.G

# --- the cell (datasheet, scratch/fs_ev/vendor/molicel_p45b/) ---------------
CELL = S.CELL_P45B
CELL_D = CELL["diameter_max_mm"]    # 21.55: 21.40 +- 0.15, the envelope
CELL_H = CELL["length_max_mm"]      # 70.15: 70.00 +- 0.15, the envelope

# --- pack ------------------------------------------------------------------
SERIES = S.SERIES_PER_SECTION       # 28: floor(120 V / 4.20 V), EV 5.3.4
SECTIONS = S.SECTIONS               # 5: 140s, 588 V max (EV 4.1.1 600 V)
PARALLEL = S.PARALLEL_DERIVED       # 3, derived in fs_spec (energy vs 6 MJ)
CELLS_PER_SEGMENT = SERIES * PARALLEL           # 84
CELLS = CELLS_PER_SEGMENT * SECTIONS            # 420

# --- the segment (module): cells upright, 3 across (one parallel group) x
# 14 along x, two layers = 28 groups in series. Rows alternate polarity, so
# a busbar joins two rows on one face, the next pair on the other face.
PITCH = 22.5           # holder pitch: 21.55 cell envelope + 0.95 web; the
#                        bore is 21.65 (0.10 clearance on the largest cell),
#                        leaving a 0.85 mm web (injection-moulded PC-V0 holds
#                        0.8 mm webs; commercial 21700 holders use 22-22.5)
BORE = CELL_D + 0.10   # 21.65
RIM = 1.5              # holder rim outside the outer bores
ACROSS = PARALLEL      # 3 cells across y: a parallel group per row
ALONG = 14             # 14 rows along x per layer
LAYERS = 2             # 2 layers: 28 rows in series
assert ACROSS * ALONG * LAYERS == CELLS_PER_SEGMENT
MOD_X = ALONG * PITCH + 2 * RIM        # 318.0
MOD_Y = ACROSS * PITCH + 2 * RIM       # 70.5
CHAMFER = 4.0          # the holder outline's corners: clears the container's
#                        3.75 mm inside bend radius (1.5 t, 2.5 mm Al) at the
#                        U's corners (a 45 deg chamfer of 4 lies inside it)
# One layer, from its outer face: 2.0 busbar recess, 1.0 lip, the cell held
# 11.0 deep in each cap, the other cap and recess mirrored.
CAP_H = 14.0           # holder cap: 2 recess + 1 lip + 11 sleeve
RECESS = 2.0           # busbar recess (a 3 mm rim stands proud of it, so the
#                        segment bears on its holders, never on a busbar:
#                        EV 5.5.13)
LIP = 1.0              # the lip that retains the cell axially (its end face
#                        bears on it: compression, EV 5.5.14)
WINDOW = 17.0          # busbar window through the lip (the cell's -ve can
#                        face and +ve cap stay reachable for welding/sensing)
SLEEVE = CAP_H - RECESS - LIP            # 11.0, the bore's depth
LAYER_H = CELL_H + 2 * (RECESS + LIP)    # 76.15
SEPARATOR = 2.0        # FR4 sheet between layers (insulating, EV 5.4.9 class)
TOP_COVER = 2.0        # EV 5.4.9: a rigid fire-retardant insulating cover
#                        on top of each segment (FR4)
MOD_Z = 2 * LAYER_H + SEPARATOR + TOP_COVER   # 156.3
BUSBAR_T = 0.3         # busbar plate, MASS-EQUIVALENT copper (strips over
#                        ~60 % of a face at 0.5 mm): electrical design out
#                        of scope, its mass and space are not
BUSBAR_INSET = 3.5     # inside the recess's rim
SENSE_BOARD = (100.0, 50.0, 8.0)   # segment AMS slave + sense harness,
#                                    envelope (x, y, z) on the top cover

# --- the container: 5052-H32 class aluminium, welded (TIG) ------------------
# EV 5.5.5 minimums for aluminium: bottom 3.2, walls/lid 2.3. Aluminium wins
# on mass: 3.264 x 2.68 = 8.75 kg/m^2 bottom and 2.5 x 2.68 = 6.70 walls,
# against steel's 1.25 x 7.85 = 9.81 and 0.9 x 7.85 = 7.07 (and steel
# stocked here is 1.519 and 0.912: 11.9 and 7.16): see MATERIAL_CHOICE.
FLOOR_GAUGE = "8ga"    # Brown & Sharpe 8ga = 3.264 mm, the app's stock
#                        (src/core/SheetMetal.cpp), >= 3.2 (EV 5.5.5); the
#                        metric stock has no 3.2/3.5 (3.0 is under, 4.0 heavy)
FLOOR_T = 3.264
WALL_GAUGE = "2.5mm"   # metric 2.5 >= 2.3 (EV 5.5.5); 10ga B&S is 2.588
WALL_T = 2.5
LID_T = 2.5            # EV 5.5.5 covers and lids >= 2.3
BRACKET_GAUGE = "5mm"  # EV 5.5.9: brackets >= 4 mm aluminium WITH gussets;
#                        5 (the brake's stock maximum): at 4 mm x 40 the
#                        legs reached 136-177 MPa away from the bolts at
#                        40/40/20 g, over the welded 89.6
BRACKET_T = 5.0
SHEET_MATERIAL = "aluminum_6061_t6"   # the app's aluminium sheet (its
#                        bend table is 5052-class: SheetMetal.cpp says so)
LINER = 0.5            # Nomex 410 class liner on every compartment wall
#                        (EV 5.5.7: the conductive container's insulation
#                        barrier); 0.5 mm is the common FS choice
FLOOR_LINER = 1.0      # FR4 1.0 under each segment (puncture-resistant)
GAP = 0.5              # lift-out play each side between liner and segment
COMP_X = MOD_X + 2 * (LINER + GAP)    # 320.0, a compartment's inside length
COMP_Y = MOD_Y + 2 * (LINER + GAP)    # 72.5, its inside width
HEADSPACE = 20.0       # over the top cover: the sense boards (8), the
#                        maintenance plugs (18 tall) and the inter-segment
#                        busbars' bends
WALL_H = FLOOR_LINER + MOD_Z + HEADSPACE   # 177.3, floor top to lid
#                        underside: the internal walls reach the lid
#                        (EV 5.5.11)
LID_FLANGE = 20.0      # the lid's down-turned edge, outside the walls:
#                        2.5 + 3.75 bend + 13.75 of wall, over the 12.5
#                        the 20 mm die needs (check_sheet_metal)

# Along x: the lid is the whole box length, so the walls stand one lid
# thickness in from each end of the box.
BOX = S.ACCUMULATOR_BOX
X0, X1 = BOX["x"]
Z0 = BOX["z"][0]       # 72.7: the frame's 5 mm over the floor tubes' tops
assert abs((X1 - X0) - S.ACCUMULATOR_SIZE_MM[0]) < 1e-6
LID_GAP = 1.5 * LID_T             # the lid flange's inside bend radius: the
#                                   flange stands this far off the walls so
#                                   its bend clears their top edges (flush,
#                                   it overlapped them by 3 370 mm^3); the
#                                   lid bolts down to clips inside the walls
XW0 = X0 + LID_T + LID_GAP        # walls' outer face, front
XW1 = X1 - LID_T - LID_GAP        # and rear: 407.5 mm of walls
BAY = (XW1 - XW0) - 3 * WALL_T - COMP_X   # 80.0: AIRs, fuse, precharge,
#                                   AMS master, IMD, HV/LV connectors
#                                   (EV 5.4.1, 5.8.2) ahead of the cells
X_PART = XW0 + WALL_T + BAY       # the partition's front face
X_COMP0 = X_PART + WALL_T         # the compartments' front (inside)
X_COMP1 = X_COMP0 + COMP_X        # and rear, = the rear wall's inside
assert abs(X_COMP1 - (XW1 - WALL_T)) < 1e-6
# Across y: 5 compartments, 4 internal walls, 2 outer walls.
W_IN = SECTIONS * COMP_Y + (SECTIONS - 1) * WALL_T   # 372.5
YO = W_IN / 2.0 + WALL_T          # 188.75: the walls' outer faces
YL = YO + LID_GAP + LID_T         # 195.0: the lid flange's outer face
assert YL <= BOX["y"][1], "the container is wider than the frame's envelope"
Z_FLOOR = Z0 + FLOOR_T            # floor's top face
Z_LID = Z_FLOOR + WALL_H          # lid's underside = the walls' tops
Z_TOP = Z_LID + LID_T             # 255.76, the container's top
assert Z_TOP <= BOX["z"][1], "the container is taller than its envelope"


def comp_y(k):
    """Compartment k's inside y span (k = 0 is the right-most, y < 0)."""
    y0 = -W_IN / 2.0 + k * (COMP_Y + WALL_T)
    return (y0, y0 + COMP_Y)


def internal_wall_y(k):
    """Internal wall k = 1..4, between compartments k-1 and k."""
    y1 = comp_y(k)[0]
    return (y1 - WALL_T, y1)


def segment_origin(k):
    """Where segment k's holder footprint min corner sits in the car."""
    y0 = comp_y(k)[0]
    return (X_COMP0 + LINER + GAP, y0 + LINER + GAP, Z_FLOOR + FLOOR_LINER)


# --- envelopes (electrical design out of scope) ----------------------------
# Each: (name, x, y, z ranges, mass_kg, why). Masses are estimates for the
# CoG and the load cases, stated as such.
ENVELOPES = [
    ("AIRs, fuse, precharge, AMS master, IMD (envelope)",
     (XW0 + WALL_T + 1.0, X_PART - 1.0), (-170.0, 170.0),
     (Z_FLOOR + FLOOR_LINER, Z_FLOOR + 130.0), 2.5,
     "2 AIRs (~0.45 kg each, EV200/GX14 class), main fuse, precharge relay "
     "and resistor, AMS master, IMD, harness: an estimate"),
    ("HV connector (envelope)", (XW0 + 15.0, XW0 + 75.0), (YO, YO + 25.0),
     (Z_FLOOR + 40.0, Z_FLOOR + 90.0), 0.25,
     "TS connector on the left wall at the bay, faces outboard (EV 5.5.19)"),
    ("LV connector (envelope)", (XW0 + 15.0, XW0 + 45.0), (YO, YO + 20.0),
     (Z_FLOOR + 110.0, Z_FLOOR + 140.0), 0.05, "LV/SDC connector"),
    ("Voltage indicator (envelope)", (XW0 + 55.0, XW0 + 75.0),
     (YO, YO + 10.0), (Z_FLOOR + 110.0, Z_FLOOR + 130.0), 0.02,
     "EV 5.4.2-5.4.4: beside the connectors, seen while disconnecting"),
    ("Vent / pressure relief valve (envelope)", (XW1 - 30.0, XW1 - 10.0),
     (YO, YO + 10.0), (Z_FLOOR + 130.0, Z_FLOOR + 150.0), 0.02,
     "EV 5.5.20/5.5.21: the rain-sealed box vents sideways, away from the "
     "driver (EV 5.5.19)"),
]
PLUG = (40.0, 25.0, 18.0)   # maintenance plug envelope (EV 5.4.7/5.4.8), one
#                             per compartment at its rear end in the
#                             headspace, one in the bay: 6 break both poles
#                             of every segment
PLUG_KG = 0.06


def plug_boxes():
    out = []
    z0 = Z_LID - 0.5 - PLUG[2]
    for k in range(SECTIONS):
        y0, y1 = comp_y(k)
        yc = (y0 + y1) / 2.0
        out.append((f"Maintenance plug {k + 1} (envelope)",
                    (X_COMP1 - LINER - 1.0 - PLUG[0], X_COMP1 - LINER - 1.0),
                    (yc - PLUG[1] / 2, yc + PLUG[1] / 2), (z0, z0 + PLUG[2])))
    out.append(("Maintenance plug 6, pack end (envelope)",
                (X_PART - 11.0 - PLUG[0], X_PART - 11.0),
                (175.0 - PLUG[1], 175.0), (z0, z0 + PLUG[2])))
    return out


# --- the mounts: brackets at the rear bay's lower-rail nodes ---------------
TAB_T = 5.0            # steel tab, the FRAME's to weld: on the tube's
#                        INBOARD side at its centreline height, below where
#                        the side panel's posts and diagonals land on the
#                        node (a tab on the tube's top clashed with them)
Z_NODE = S.FRAME_FLOOR_Z   # 55: the lower rails' and the MH base's
#                            centreline (fs_spec, the frame's choice)
Z_BR = Z_NODE + TAB_T      # 60: the bracket's underside, on the tab; it
#                            hangs 12.7 below the container's floor
BOLT = 8.0             # M8 8.8 (T 10 critical fastener class)
HOLE = 9.0             # ISO 273 medium clearance for M8
EDGE = 14.0            # hole centre to the leg's / tab's end: e/D = 14/9 =
#                        1.56 >= 1.5 (T 10.1.4, on the hole; 1.75 on the bolt)
BOLT_IN = 14.0         # bolt centre inboard of the tube's inner surface: an
#                        ISO 7093 M8 washer (24 OD) under the tab clears it
BRACKET_W = 60.0       # along x: e = 30 from the hole to each side
BRACKET_UP = 57.7      # the leg up the container's side wall, from its
#                        underside: 45 mm of it over the floor's underside
GUSSET = 40.0          # gusset height up the wall; along the leg it runs
#                        to 1 mm short of the leg's end, past the bolt, so
#                        no gusset toe sits between the bolt and the wall
#                        (two per bracket, at its x edges: the
#                        bolt head and washer sit between them)
GUSSET_T = BRACKET_T


def _q_z(deg):
    h = math.radians(deg) / 2.0
    return [0.0, 0.0, math.sin(h), math.cos(h)]


def mounts(g):
    """Where the container is bolted to the frame, from fs_frame's graph:

    - each side: the rear bay's lower-rail nodes where the side panel's
      posts land ('rear post N low'), the bracket centred on the node or,
      where the node is past the walls' end, as close to it as the wall
      allows (the tab reaches back to the node along the rail's top);
    - the front: the main hoop's base cross member where the firewall V's
      legs land on it ('MH plane low V'), the brackets on the front wall.

    Every bracket is ONE part shape in a local frame (the wall's outer face
    at y = YO, outward +y, centred on x = 0), placed by a rotation about z;
    `d_tube` is the wall face to the tube's centreline. EV 5.5.9 asks >= 2.
    T 3.15.3: the rear impact structure carries none."""
    out = []
    rail = g.find("Rear lower rail L")
    for name, p in sorted(g.nodes.items()):
        if not (name.startswith("rear post") and name.endswith("low L")):
            continue
        if not (XW0 <= p[0] <= XW1 + BRACKET_W):
            continue
        xb = min(max(p[0], XW0 + BRACKET_W / 2), XW1 - BRACKET_W / 2)
        # a floor cross member through the node takes the rail's inboard
        # side there: the bracket moves along the rail, toward the
        # container's middle, until it clears that member
        why = "at the node"
        for c in g.members:
            xs = [q[0] for q in c["points"]]
            if max(xs) - min(xs) < 1.0 and "floor" in c["kind"] \
                    and abs(xs[0] - xb) < BRACKET_W / 2 + c["od"] / 2 + 2.0:
                # the side with more room from the other posts' nodes
                others = [q[0] for n2, q in g.nodes.items()
                          if n2.startswith("rear post") and
                          n2.endswith("low L") and n2 != name]
                off = BRACKET_W / 2 + c["od"] / 2 + 2.0
                cands = [x for x in (xs[0] - off, xs[0] + off)
                         if XW0 + BRACKET_W / 2 <= x <= XW1 - BRACKET_W / 2]
                xb = max(cands, key=lambda x: min(
                    [abs(x - o) for o in others] or [1e9]))
                why = f"off the node: {c['name']} lands there"
        if xb != p[0] and why == "at the node":
            why = "off the node: past the walls' end"
        (ax, ay, _), (bx, by, _) = rail["points"][0], rail["points"][-1]
        slope = abs((by - ay) / (bx - ax))
        y_rail = ay + (by - ay) * (xb - ax) / (bx - ax)   # at the bolt's x
        # the rail runs diagonally in plan: its nearest point under the
        # bracket's 40 mm is this much further in than at the bolt
        y_rail -= slope * BRACKET_W / 2
        for side, sgn in (("L", 1.0), ("R", -1.0)):
            out.append({"name": f"{name[:-2]} {side}", "node": (p[0], sgn * p[1],
                                                                p[2]),
                        "member": f"Rear lower rail {side}",
                        "d_tube": y_rail - YO, "tube_r": rail["od"] / 2.0,
                        "bolt_offset_from_node_mm": round(abs(xb - p[0]), 1),
                        "placement": why,
                        "position": [xb, 0.0, 0.0],
                        "orientation": _q_z(0.0 if sgn > 0 else 180.0)})
    v = g.find("MH plane low V L")
    foot = min(v["points"], key=lambda q: q[2])
    base = g.find("MH base")
    # straight above the MH base: the main hoop (and the shoulder harness
    # bar): the front brackets' legs stop short of the largest of them, so
    # the container lifts out past them
    above = max(g.find("Main hoop")["od"], g.find("Shoulder harness bar")[
        "od"]) / 2.0
    for side, sgn in (("L", 1.0), ("R", -1.0)):
        out.append({"name": f"MH base at the firewall V {side}",
                    "node": (foot[0], sgn * foot[1], foot[2]),
                    "member": "MH base", "d_tube": XW0 - foot[0],
                    "tube_r": base["od"] / 2.0, "leg_r": above,
                    "bolt_offset_from_node_mm": 0.0,
                    "placement": "at the node",
                    # local +y (outward) -> car -x; local x -> car y
                    "position": [XW0 + YO, sgn * foot[1], 0.0],
                    "orientation": _q_z(90.0)})
    if len(out) < 2:
        raise SystemExit(f"fewer than 2 mounts (EV 5.5.9): {out}")
    side = sorted(m["position"][0] for m in out if m["name"].endswith(" L")
                  and m["member"].startswith("Rear"))
    for a_, b_ in zip(side, side[1:]):
        if b_ - a_ < BRACKET_W + 2.0:
            raise SystemExit(f"side brackets at x {a_:.1f} and {b_:.1f} "
                             f"overlap ({BRACKET_W} wide)")
    # one bracket shape per distinct reach
    for m in out:
        m.setdefault("leg_r", None)
        m["key"] = (round(m["d_tube"], 3), m["tube_r"], m["leg_r"])
    shapes = sorted({m["key"] for m in out}, key=str)
    tabs = shapes
    for m in out:
        m["shape"] = shapes.index(m["key"])
        m["tab"] = m["shape"]
    return out, shapes, tabs


def bracket_geometry(d_tube, tube_r=12.7, leg_r=None):
    """A bracket in its local frame: the tube's centreline d_tube outboard
    of the wall's face. The leg stops 1 mm short of the tube, or of a
    larger tube straight above it (leg_r: the leg must lift out past it),
    the bolt EDGE inboard of the leg's end, the tab up to the tube."""
    yn = YO + d_tube
    y_end = yn - max(tube_r, leg_r or 0.0) - 1.0
    yb = y_end - EDGE               # bolt centre: e/D 1.56 to the leg's end
    # the bolt head's ISO 7089 washer (16 OD) on the leg must clear the
    # bend's inside (radius 1.5 t from the wall leg's inner face); the tab
    # below may run in under the container (z 55-60, the floor is at 72.7)
    if yb - 8.0 < YO + BRACKET_T + 1.0:
        raise SystemExit(f"a bracket {d_tube:.1f} mm from its tube has no "
                         "room for its bolt")
    # the bolt to the tube's surface, where the washer under the tab is
    clear = (yn - tube_r) - yb
    return {"yn": yn, "y_bolt": yb, "y_end": y_end,
            "leg_out_mm": y_end - YO, "bolt_to_tube_mm": clear,
            "washer_clear_mm": clear - 12.0,   # ISO 7093 M8: 24 OD
            "tab_y": (yb - EDGE, yn - tube_r - 0.1), "leg_r": leg_r,
            "z_tab": (Z_NODE, Z_NODE + TAB_T)}


def place(m, local):
    """A local bracket-frame point in the car (for the receipt)."""
    q = m["orientation"]
    ang = 2.0 * math.atan2(q[2], q[3])
    c, s = math.cos(ang), math.sin(ang)
    x, y, z = local
    return (c * x - s * y + m["position"][0], s * x + c * y + m["position"][1],
            z + m["position"][2])


# --- material choice (by mass, the walls the rules force) ------------------
def material_choice():
    """Container sheet mass per m^2 of each face kind, aluminium vs steel,
    at the thinnest stocked sheet that meets EV 5.5.5."""
    al_rho, st_rho = 2680.0, 7850.0   # 5052-H32 (Aluminum Association,
    #                                   ASM Handbook vol 2), carbon steel
    rows = {
        "aluminium (5052)": {"bottom_mm": FLOOR_T, "wall_mm": WALL_T,
                             "rho": al_rho},
        # steel: the app's stock (Manufacturers' Standard Gauge): 16ga 1.519
        # is the first over 1.25; 20ga 0.912 the first over 0.9
        "steel": {"bottom_mm": 1.519, "wall_mm": 0.912, "rho": st_rho},
    }
    # face areas of this container (m^2): bottom; walls + internal + lid
    a_bot = (XW1 - XW0) * 2 * YO / 1e6
    a_wall = (2 * (XW1 - XW0) * WALL_H + 2 * W_IN * WALL_H
              + (SECTIONS - 1) * COMP_X * WALL_H + W_IN * WALL_H
              + (X1 - X0) * 2 * YL) / 1e6
    out = {}
    for k, r in rows.items():
        kg = (a_bot * r["bottom_mm"] + a_wall * r["wall_mm"]) * r["rho"] / 1e3
        out[k] = {"bottom_mm": r["bottom_mm"], "wall_mm": r["wall_mm"],
                  "sheet_kg": round(kg, 2)}
    out["areas_m2"] = {"bottom": round(a_bot, 4), "walls_and_lid":
                       round(a_wall, 4)}
    out["choice"] = min((k for k in out if k != "areas_m2"),
                        key=lambda k: out[k]["sheet_kg"])
    return out


# FEM material: 5052, welded. Values: Aluminum Association / ASM Handbook
# vol 2 (5052-H32: E 70.3 GPa, nu 0.33, rho 2680, yield 193 MPa; 5052-O, the
# as-welded heat-affected zone: yield 89.6 MPa). The study is judged on the
# WELDED yield: every joint of the container is a weld.
AL5052 = {"young_gpa": 70.3, "poisson": 0.33, "density_kg_m3": 2680.0,
          "yield_mpa": 89.6}
AL5052_H32_YIELD = 193.0

# Real densities for the parts the app's library cannot weigh exactly (the
# app has no PC, FR4 or cell material): app slug, real kg/m^3 and source.
REAL_DENSITY = {
    "cell": ("aluminum_6061_t6", None,
             "70.0 g max per cell (datasheet), over the 21.55 x 70.15 "
             "envelope's volume"),
    "holder": ("petg", 1200.0, "PC-V0 (UL94 V-0 polycarbonate), 1.20"),
    "fr4": ("epoxy", 1850.0, "FR4 laminate, 1.85"),
    "nomex": ("epoxy", 720.0, "Nomex 410 0.5 mm, 0.72 (DuPont data, "
              "0.05 mm = 0.036 kg/m^2 class)"),
    "copper": ("copper", 8960.0, "copper"),
    "envelope": ("plastic_black", None, "its stated mass"),
}


# --- the cells' stress (EV 5.5.14), by hand ---------------------------------
def cell_stress():
    """The mounting stress each cell sees at 40/40/20 g, against EV 5.5.14's
    0.05 MPa shear and 1.0 MPa compression (the datasheet states none lower).

    The holders carry each cell by BEARING: a lateral load on the bore walls
    of the two caps (projected area 2 x sleeve x d), an axial one on the
    lip's annulus (d/2 .. window/2). No friction mounting (EV 5.5.15), no
    load through busbars (EV 5.5.13). The shear line is the conservative
    reading: the whole lateral load as if it were carried in shear over the
    bore's full contact surface."""
    m = CELL["mass_max_g"] / 1000.0
    lat = m * 40.0 * G                       # N, 40 g long or lat
    vert = m * 20.0 * G                      # N, 20 g
    bear = 2 * SLEEVE * CELL_D               # mm^2, projected, two caps
    annulus = math.pi / 4.0 * (CELL_D ** 2 - WINDOW ** 2)
    surface = 2 * math.pi * CELL_D * SLEEVE  # mm^2, both caps' contact
    # both layers stacked? Each layer has its own caps, and the segment is
    # bolted to the floor through its bottom cap's rim; a top-layer cell's
    # axial load goes into ITS lip, so the worst lip carries one cell.
    return {
        "cell_mass_kg": m,
        "lateral_n": round(lat, 2), "vertical_n": round(vert, 2),
        "compression_lateral_mpa": round(lat / bear, 4),
        "compression_axial_mpa": round(vert / annulus, 4),
        "shear_if_all_lateral_were_shear_mpa": round(lat / surface, 4),
        "shear_if_axial_were_shear_mpa": round(vert / surface, 4),
        "limits_mpa": {"shear": 0.05, "compression": 1.0},
        "areas_mm2": {"bearing_projected": round(bear, 1),
                      "lip_annulus": round(annulus, 1),
                      "bore_contact": round(surface, 1)},
        "pass": (max(lat / bear, vert / annulus) <= 1.0
                 and max(lat, vert) / surface <= 0.05),
    }


# --- the endurance energy and the power the cells give -----------------------
def pack_numbers():
    n_s = SERIES * SECTIONS
    c = CELL
    e_cell_rule_j = c["v_max"] * c["capacity_ah"] * 3600.0   # EV 5.1.2
    return {
        "configuration": f"{n_s}s{PARALLEL}p, {SECTIONS} sections of "
                         f"{SERIES}s{PARALLEL}p",
        "cells": CELLS,
        "v_max": round(n_s * c["v_max"], 1),
        "v_nom": round(n_s * c["v_nom"], 1),
        "v_min": round(n_s * c["v_min"], 1),
        "energy_nominal_kwh": round(CELLS * c["capacity_ah"] * c["v_nom"]
                                    / 1000.0, 2),
        "section_v_max": round(SERIES * c["v_max"], 1),
        "section_energy_mj_ev512": round(CELLS_PER_SEGMENT * e_cell_rule_j
                                         / 1e6, 3),
        "section_cell_kg": round(CELLS_PER_SEGMENT * c["mass_max_g"]
                                 / 1000.0, 2),
        "continuous_a": PARALLEL * c["i_cont_a"],
        "continuous_kw_at_nominal": round(PARALLEL * c["i_cont_a"]
                                          * n_s * c["v_nom"] / 1000.0, 1),
        "derivation": S.parallel_derivation(),
    }


# =============================================================================
# Building it in the app. Each builder makes one part tab (named in PARTS)
# and leaves it active; the stage script places them.
# =============================================================================
import grill_lib as GL      # noqa: E402  sheet parts in world coordinates
from _lib import check, circle, rect  # noqa: E402,F401

PARTS = {
    "segment": "Segment 28s3p",
    "floor": "TSAC floor",
    "u": "TSAC wall U",
    "side": "TSAC wall left",
    "wall": "TSAC internal wall",
    "partition": "TSAC partition",
    "lid": "TSAC lid",
    "liners": "TSAC insulation liners",
    "envelopes": "TSAC electrical envelopes",
    "plugs": "TSAC maintenance plugs",
}


def bracket_part(i):
    return f"TSAC bracket {i + 1}"


def gusset_part(i):
    return f"TSAC bracket {i + 1} gusset"


def tab_part(i):
    return f"TSAC tab {i + 1} (frame weld-on)"


def _plane_z(z):
    return {"origin": [0.0, 0.0, float(z)], "normal": [0.0, 0.0, 1.0],
            "uAxis": [1.0, 0.0, 0.0]}


def _plane_x(x):
    """u = +y, v = +z (V = N x U), normal +x."""
    return {"origin": [float(x), 0.0, 0.0], "normal": [1.0, 0.0, 0.0],
            "uAxis": [0.0, 1.0, 0.0]}


def _poly(pts):
    n = len(pts)
    return [{"type": "line", "a": [float(pts[i][0]), float(pts[i][1])],
             "b": [float(pts[(i + 1) % n][0]), float(pts[(i + 1) % n][1])]}
            for i in range(n)]


def _extrude(d, name, plane, ents, dist, mode="new_body"):
    sk = d.call("add_feature", feature={"type": "Sketch", "name": name +
                                        " profile", "plane": plane,
                                        "entities": ents})["id"]
    r = d.call("add_feature", feature={"type": "Extrude", "name": name,
                                       "sketch_id": sk,
                                       "distance": float(dist),
                                       "mode": mode})
    failed = r.get("regen", {}).get("failed", [])
    if r.get("error") or failed:
        raise SystemExit(f"{name}: {failed or r}")
    return r["id"]


def _box(d, name, xs, ys, zs, material=None):
    fid = _extrude(d, name, _plane_z(zs[0]),
                   _poly([(xs[0], ys[0]), (xs[1], ys[0]), (xs[1], ys[1]),
                          (xs[0], ys[1])]), zs[1] - zs[0])
    if material:
        d.call("set_material", feature_id=fid, material=material)
    return fid


def _new_part(d, name, stock=None):
    d.call("add_part", name=name)
    d.call("set_active_part", part=name)
    if stock:
        d.call("set_sheet_metal_rules", material=SHEET_MATERIAL, gauge=stock)


def _edge(d, pred, key, what):
    hits = GL.edges_at(d, pred, what=what, detail=True)
    return max(hits, key=key)[0]


# --- the segment ---------------------------------------------------------------
def _chamfered(x0, y0, x1, y1, c):
    return _poly([(x0 + c, y0), (x1 - c, y0), (x1, y0 + c), (x1, y1 - c),
                  (x1 - c, y1), (x0 + c, y1), (x0, y1 - c), (x0, y0 + c)])


def cell_centres():
    return [(RIM + PITCH * (i + 0.5), RIM + PITCH * (j + 0.5))
            for i in range(ALONG) for j in range(ACROSS)]


def build_segment(d):
    """One 28s3p segment at its own origin: holder caps (PC-V0), busbar
    plates (mass-equivalent copper), FR4 separator and top cover, the sense
    board envelope, then the 84 cells (one extrude of a layer, patterned)."""
    _new_part(d, PARTS["segment"])
    cs = cell_centres()
    outline = _chamfered(0.0, 0.0, MOD_X, MOD_Y, CHAMFER)
    feats = {"caps": [], "busbars": [], "fr4": [], "sense": None,
             "cells": None}
    for layer in range(LAYERS):
        zb = layer * (LAYER_H + SEPARATOR)
        for side, z_cap, sgn in (("bottom", zb, +1),
                                 ("top", zb + LAYER_H - CAP_H, -1)):
            n = f"L{layer + 1} {side} cap"
            fid = _extrude(d, n, _plane_z(z_cap), outline, CAP_H)
            d.call("set_material", feature_id=fid, material="petg")
            feats["caps"].append(fid)
            outer = zb if sgn > 0 else zb + LAYER_H   # the cap's outer face
            # the cuts run from their sketch plane along +z
            z_rec = outer if sgn > 0 else outer - RECESS
            _extrude(d, n + " busbar recess", _plane_z(z_rec),
                     _poly([(3.0, 3.0), (MOD_X - 3.0, 3.0),
                            (MOD_X - 3.0, MOD_Y - 3.0), (3.0, MOD_Y - 3.0)]),
                     RECESS, mode="cut")
            z_win = outer + RECESS if sgn > 0 else outer - RECESS - LIP
            _extrude(d, n + " windows", _plane_z(z_win),
                     [circle(c, WINDOW / 2.0) for c in cs], LIP, mode="cut")
            z_bore = outer + RECESS + LIP if sgn > 0 else z_cap
            _extrude(d, n + " bores", _plane_z(z_bore),
                     [circle(c, BORE / 2.0) for c in cs], SLEEVE, mode="cut")
            z_bus = outer + RECESS - BUSBAR_T if sgn > 0 else outer - RECESS
            fid = _box(d, f"L{layer + 1} {side} busbar (mass-equivalent)",
                       (BUSBAR_INSET, MOD_X - BUSBAR_INSET),
                       (BUSBAR_INSET, MOD_Y - BUSBAR_INSET),
                       (z_bus, z_bus + BUSBAR_T), "copper")
            feats["busbars"].append(fid)
    feats["fr4"].append(_box(d, "Layer separator (FR4)", (1.0, MOD_X - 1.0),
                             (1.0, MOD_Y - 1.0),
                             (LAYER_H, LAYER_H + SEPARATOR), "epoxy"))
    feats["fr4"].append(_box(d, "Top cover (FR4, EV 5.4.9)",
                             (1.0, MOD_X - 1.0), (1.0, MOD_Y - 1.0),
                             (MOD_Z - TOP_COVER, MOD_Z), "epoxy"))
    sx, sy, sz = SENSE_BOARD
    feats["sense"] = _box(d, "AMS slave + sense harness (envelope)",
                          (MOD_X / 2 - sx / 2, MOD_X / 2 + sx / 2),
                          (MOD_Y / 2 - sy / 2, MOD_Y / 2 + sy / 2),
                          (MOD_Z, MOD_Z + sz), "plastic_black")
    z_cell = RECESS + LIP
    fid = _extrude(d, "Cells L1", _plane_z(z_cell),
                   [circle(c, CELL_D / 2.0) for c in cs], CELL_H)
    d.call("set_material", feature_id=fid, material="aluminum_6061_t6")
    r = d.call("add_feature", feature={
        "type": "Pattern", "name": "Cells", "kind": "linear",
        "source_id": fid, "axis": {"kind": "z"}, "count": LAYERS,
        "spacing": LAYER_H + SEPARATOR})
    check(r, "cell pattern")
    feats["cells"] = r["id"]
    return feats


def build_cell_part(d, name="Cell P45B"):
    """The other way to have 420 cells: one cell part, placed 420 times."""
    _new_part(d, name)
    fid = _extrude(d, "Cell", _plane_z(0.0), [circle((0.0, 0.0),
                                                     CELL_D / 2.0)], CELL_H)
    d.call("set_material", feature_id=fid, material="aluminum_6061_t6")
    return fid


# --- the container's sheet parts ---------------------------------------------
def build_floor(d):
    _new_part(d, PARTS["floor"], FLOOR_GAUGE)
    b = GL.sheet_panel(d, "z", Z0, +1, (XW0, -YO, 0), (XW1, YO, 0),
                       name="Floor")
    return {"base": b}


def build_u(d):
    """The right wall and both end walls from one blank: two bends."""
    _new_part(d, PARTS["u"], WALL_GAUGE)
    b = GL.sheet_panel(d, "y", -YO, +1, (XW0, 0, Z_FLOOR),
                       (XW1, 0, Z_LID), name="Right wall")
    zm = (Z_FLOOR + Z_LID) / 2.0
    es = []
    for xe in (XW0, XW1):
        es.append(_edge(d, lambda m, xe=xe: abs(m[2] - zm) < 1.0
                        and abs(m[0] - xe) < 0.01, key=lambda h: h[1][1],
                        what="the right wall's inside end edge"))
    GL.flange(d, b, es, YO + (W_IN / 2.0), name="End walls",
              position="material_inside", length_mode="outside")
    return {"base": b}


def build_side(d):
    _new_part(d, PARTS["side"], WALL_GAUGE)
    b = GL.sheet_panel(d, "y", W_IN / 2.0, +1, (XW0, 0, Z_FLOOR),
                       (XW1, 0, Z_LID), name="Left wall")
    return {"base": b}


def build_internal_wall(d):
    """Modelled as wall 1 (between compartments 0 and 1); placed 4 times."""
    _new_part(d, PARTS["wall"], WALL_GAUGE)
    y0, _ = internal_wall_y(1)
    b = GL.sheet_panel(d, "y", y0, +1, (X_COMP0, 0, Z_FLOOR),
                       (X_COMP1, 0, Z_LID), name="Internal wall")
    return {"base": b}


def build_partition(d):
    _new_part(d, PARTS["partition"], WALL_GAUGE)
    b = GL.sheet_panel(d, "x", X_PART, +1, (0, -W_IN / 2.0, Z_FLOOR),
                       (0, W_IN / 2.0, Z_LID), name="Partition")
    return {"base": b}


def build_lid(d):
    _new_part(d, PARTS["lid"], WALL_GAUGE)
    b = GL.sheet_panel(d, "z", Z_LID, +1, (X0, -YL, 0), (X1, YL, 0),
                       name="Lid")
    es = GL.edges_at(d, lambda m: abs(m[2] - Z_LID) < 0.01 and (
        abs(abs(m[1]) - YL) < 0.01 or abs(m[0] - X0) < 0.01
        or abs(m[0] - X1) < 0.01), what="the lid's lower outline")
    GL.flange(d, b, es, LID_FLANGE, name="Lid edge",
              position="material_inside", length_mode="outside")
    return {"base": b}


def build_bracket(d, i, key):
    """Bracket shape i in the local frame (see mounts): a horizontal leg on
    the frame's tab, bent up 90 deg into a leg welded to the container's
    wall, an M8 hole e/D 1.56 from its end."""
    gm = bracket_geometry(*key)
    _new_part(d, bracket_part(i), BRACKET_GAUGE)
    h = BRACKET_W / 2.0
    b = GL.sheet_panel(d, "z", Z_BR, +1, (-h, YO, 0), (h, gm["y_end"], 0),
                       name="Bracket leg")
    e = _edge(d, lambda m: abs(m[1] - YO) < 0.01
              and abs(m[2] - (Z_BR + BRACKET_T)) < 0.01, key=lambda h_: 0,
              what="the bracket leg's inner top edge")
    GL.flange(d, b, [e], BRACKET_UP, name="Wall leg",
              position="material_inside", length_mode="outside")
    GL.holes(d, "z", Z_BR - 1.0, +1, [(0.0, gm["y_bolt"], 0.0)], HOLE,
             name="M8 clearance")
    return {"base": b, **gm}


def gusset_profile(key):
    r = 1.5 * BRACKET_T          # the bracket's inside bend radius
    y0, z0 = YO + BRACKET_T, Z_BR + BRACKET_T
    y1 = bracket_geometry(*key)["y_end"] - 1.0
    return [(y0 + r, z0), (y1, z0), (y1, z0 + 3.0), (y0, z0 + GUSSET),
            (y0, z0 + r)]


def build_gusset(d, i, key):
    """Bracket shape i's gusset, centred on x = 0; two per bracket at its
    x edges, the length of its leg."""
    _new_part(d, gusset_part(i))
    fid = _extrude(d, "Gusset", _plane_x(-GUSSET_T / 2.0),
                   _poly(gusset_profile(key)), GUSSET_T)
    d.call("set_material", feature_id=fid, material="aluminum_6061_t6")
    return {"body": fid}


def build_tab(d, i, key, offset=0.0):
    """The frame's weld-on tab for bracket shape i, on the tube's top; it
    reaches `offset` further each way along the tube when the bracket sits
    off the node (the tab is then welded over the node)."""
    gm = bracket_geometry(*key)
    d.call("add_part", name=tab_part(i))
    d.call("set_active_part", part=tab_part(i))
    h = BRACKET_W / 2.0 + offset
    fid = _box(d, "Tab", (-h, h), gm["tab_y"], gm["z_tab"], "steel")
    sk = d.call("add_feature", feature={
        "type": "Sketch", "name": "M8 hole profile",
        "plane": _plane_z(Z_NODE),
        "entities": [circle((0.0, gm["y_bolt"]), HOLE / 2.0)]})["id"]
    check(d.call("add_feature", feature={
        "type": "Extrude", "name": "M8 hole", "sketch_id": sk,
        "distance": TAB_T, "mode": "cut"}), "tab hole")
    return {"body": fid}


def build_liners(d):
    """Insulation: an FR4 floor liner and Nomex wall liners in every
    compartment (EV 5.5.7), and the bay's barrier on the partition's front
    face (EV 5.5.17: the AIRs and fuse apart from the cells, not by air)."""
    _new_part(d, PARTS["liners"])
    out = []
    r_in = 1.5 * WALL_T + 0.5     # the U's inside bend radius, cleared
    for k in range(SECTIONS):
        y0, y1 = comp_y(k)
        zt = (Z_FLOOR + FLOOR_LINER, Z_LID)
        if k == 0:
            fid = _extrude(d, "Floor liner 1 (FR4)", _plane_z(Z_FLOOR), _poly(
                [(X_COMP0, y0), (X_COMP1 - r_in, y0), (X_COMP1, y0 + r_in),
                 (X_COMP1, y1), (X_COMP0, y1)]), FLOOR_LINER)
            d.call("set_material", feature_id=fid, material="epoxy")
            out.append(fid)
        else:
            out.append(_box(d, f"Floor liner {k + 1} (FR4)",
                            (X_COMP0, X_COMP1), (y0, y1),
                            (Z_FLOOR, Z_FLOOR + FLOOR_LINER), "epoxy"))
        cut = r_in if k == 0 else 0.0     # the rear right corner is a bend
        out.append(_box(d, f"Liner {k + 1} front", (X_COMP0, X_COMP0 + LINER),
                        (y0, y1), zt, "epoxy"))
        out.append(_box(d, f"Liner {k + 1} rear", (X_COMP1 - LINER, X_COMP1),
                        (y0 + cut, y1), zt, "epoxy"))
        out.append(_box(d, f"Liner {k + 1} right",
                        (X_COMP0 + LINER, X_COMP1 - LINER - cut),
                        (y0, y0 + LINER), zt, "epoxy"))
        out.append(_box(d, f"Liner {k + 1} left",
                        (X_COMP0 + LINER, X_COMP1 - LINER),
                        (y1 - LINER, y1), zt, "epoxy"))
    out.append(_box(d, "AIR/fuse barrier (FR4, EV 5.5.17)",
                    (X_PART - 1.0, X_PART), (-W_IN / 2.0 + 5.0,
                                             W_IN / 2.0 - 5.0),
                    (Z_FLOOR, Z_LID), "epoxy"))
    return out


def build_envelopes(d):
    _new_part(d, PARTS["envelopes"])
    rows = []
    for name, xs, ys, zs, kg, why in ENVELOPES:
        rows.append({"name": name, "feature": _box(d, name, xs, ys, zs,
                                                   "plastic_black"),
                     "mass_kg": kg, "why": why})
    return rows


def build_plugs(d):
    """The maintenance plugs: pulled (tool-less, EV 5.4.8) before a
    segment comes out, so their own part, outside 'TSAC open'."""
    _new_part(d, PARTS["plugs"])
    return [{"name": name, "feature": _box(d, name, xs, ys, zs,
                                           "plastic_black"),
             "mass_kg": PLUG_KG,
             "why": "maintenance plug (MSD class), EV 5.4.7/5.4.8"}
            for name, xs, ys, zs in plug_boxes()]


# --- the FEM loads (EV 5.5.8: T 3.3.1's 40 g long, 40 g lat, 20 g vert) ---
LOAD_CASES = [
    # name, inertial direction of the load on the contents (unit), g
    ("+x 40 g", (1, 0, 0), 40.0),
    ("-x 40 g", (-1, 0, 0), 40.0),
    ("+y 40 g", (0, 1, 0), 40.0),
    ("-y 40 g", (0, -1, 0), 40.0),
    ("-z 20 g", (0, 0, -1), 20.0),
    ("+z 20 g", (0, 0, 1), 20.0),
]


def content_faces(case_dir):
    """Which container face each content's inertial load bears on, per
    direction (the segment slides in its compartment and bears on the wall
    ahead of it; the floor carries both vertical senses, through the
    segment's bolts in the upward one). Returns [(content, part, which)],
    `which` a key the stage script resolves to a face by geometry."""
    dx, dy, dz = case_dir
    rows = []
    if dx > 0:
        rows += [("segments", PARTS["u"], "rear inner"),
                 ("bay", PARTS["partition"], "front")]
    elif dx < 0:
        rows += [("segments", PARTS["partition"], "rear"),
                 ("bay", PARTS["u"], "front inner")]
    elif dy > 0:
        rows += [(f"segment {k + 1}", PARTS["wall"] + f" {k + 1}", "-y")
                 for k in range(SECTIONS - 1)]
        rows += [(f"segment {SECTIONS}", PARTS["side"], "inner"),
                 ("bay", PARTS["side"], "inner")]
    elif dy < 0:
        rows += [(f"segment {k + 1}", PARTS["wall"] + f" {k}", "+y")
                 for k in range(1, SECTIONS)]
        rows += [("segment 1", PARTS["u"], "right inner"),
                 ("bay", PARTS["u"], "right inner")]
    else:
        rows += [("all", PARTS["floor"], "top")]
    return rows
