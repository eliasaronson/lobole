# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The Formula Student EV's accumulator (README "The accumulator"): the
Molicel P50B pack of fs_spec.ACCUMULATOR_PLAN -- 140s3p in six walled
sections -- in a welded aluminium container with forced-air lanes between
the cells, its mounts to the frame, and the numbers its 40/40/20 g load
cases and the placement rules are judged with.

Nothing here decides the frame: the envelope is fs_spec.ACCUMULATOR_BOX (the
frame was built around it) and the four mounting nodes are
fs_frame.tsac_mount_nodes'. The electrical design (busbar layout, AMS, AIRs,
fuse, precharge, IMD, connectors, maintenance plugs) is OUT OF SCOPE: those
are ENVELOPES, sized as said on their lines, so they occupy space and mass.
The cooling's numbers are fs_acc_thermal.py's.

Coordinates are the car frame of fs_spec (x rearward from the front axle, y
to the driver's left, z up from the road), millimetres. Every container part
is modelled where it sits in the car; a segment is modelled at its own
origin (its holder footprint's minimum corner) and placed six times.

Vocabulary (FS Rules 2027 EV 5.1.3/5.1.4): a SEGMENT is the electrical unit
(24s3p or 23s3p here, one module that lifts out), a SECTION the walled
compartment that holds it. One segment per section.

Layout (fs_spec ACCUMULATOR_SIZE_MM's reasoning, checked here): six
compartments, three along x and two abreast; in each the cells stand
upright in two layers, 8 columns across y by 5 rows along x. The air runs
fore and aft in the lanes between the columns (25.0 mm pitch across: a
3.45 mm lane between 21.55 mm cans; 22.5 along). Four fans under the lid of
the front bay push it down through the bay, through slots in the partition,
the two cross walls and the rear wall, and out of the back of the box.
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

# --- the cell (datasheet, scratch/fs_ev/vendor/molicel_p50b/) ---------------
CELL = S.CELL_P50B
CELL_NAME = "P50B"
CELL_D = CELL["diameter_max_mm"]    # 21.55: the can's envelope
CELL_H = CELL["length_max_mm"]      # 70.15

# --- pack (fs_spec.ACCUMULATOR_PLAN) ---------------------------------------
PLAN = S.ACCUMULATOR_PLAN
SECTION_SERIES = tuple(PLAN["sections"])   # (24, 24, 23, 23, 23, 23)
SECTIONS = len(SECTION_SERIES)             # 6
PARALLEL = PLAN["parallel"]                # 3
SERIES = sum(SECTION_SERIES)               # 140
CELLS = SERIES * PARALLEL                  # 420
assert SERIES == PLAN["series"]

# --- the segment: 8 columns (y) x 5 rows (x) x 2 layers = 80 places ---------
COLS, ROWS, LAYERS = 8, 5, 2
PLACES = COLS * ROWS * LAYERS              # 80, for 72 or 69 cells
PT = 25.0              # pitch ACROSS the air (y): 21.55 can + a 3.45 lane
PL = 22.5              # pitch ALONG the lane (x): 21.55 + the holder's
#                        0.95 mm web; a lane needs no gap this way
LANE = PT - CELL_D     # 3.45
BORE = CELL_D + 0.10   # 21.65 (0.10 clearance on the largest cell)
RIM_X = 1.0            # holder outline past the outer rows' half pitch
MOD_X = ROWS * PL + 2 * RIM_X          # 114.5
MOD_Y = COLS * PT                      # 200.0: the outer columns' cans
#                                        1.725 from the outline, a half lane
CHAMFER = 4.0          # the holder outline's corners (the U's bend radius)
# One layer, from its outer face: 2.0 busbar recess, 1.0 lip, the cell held
# 11.0 deep in each cap, the other cap and recess mirrored.
CAP_H = 14.0
RECESS = 2.0           # busbar recess (the rim stands proud: EV 5.5.13)
LIP = 1.0              # retains the cell axially (EV 5.5.14 compression)
WINDOW = 17.0          # busbar window through the lip
SLEEVE = CAP_H - RECESS - LIP            # 11.0, the bore's depth
LAYER_H = CELL_H + 2 * (RECESS + LIP)    # 76.15
BARE_H = LAYER_H - 2 * CAP_H             # 48.15: the can between the caps,
#                                          in the air
SEPARATOR = 2.0        # FR4 between layers
TOP_COVER = 2.0        # EV 5.4.9: rigid fire-retardant cover (FR4)
MOD_Z = 2 * LAYER_H + SEPARATOR + TOP_COVER   # 156.3
BUSBAR_T = 0.3         # mass-equivalent copper plate (see the envelopes)
BUSBAR_INSET = 3.5
SENSE_BOARD = (100.0, 50.0, 8.0)   # AMS slave + sense harness (envelope)


def cells_in_section(k):
    return SECTION_SERIES[k] * PARALLEL


def cell_places(n):
    """The places a segment of n cells fills, as (layer, row, col). Layer 1
    is full (40 places hold 36 cells: its last row keeps 4 empty); the spare
    places are the downstream end of the second layer. An empty place is
    an AIR DAM (a holder blank, no cell): the lanes stay as they are, so
    the air sees the same bank in every section (fs_acc_thermal)."""
    out = []
    for layer in range(LAYERS):
        for i in range(ROWS):
            for j in range(COLS):
                out.append((layer, i, j))
    per_layer = 36
    keep = out[:per_layer] + out[COLS * ROWS:COLS * ROWS + n - per_layer]
    assert len(keep) == n and n % PARALLEL == 0
    return keep


def cell_xy(i, j):
    return (RIM_X + PL * (i + 0.5), PT * (j + 0.5))


# --- the container: 5052-H32 class aluminium, welded (TIG) ------------------
# EV 5.5.5 minimums for aluminium: bottom 3.2, walls (internal too), covers
# and lids 2.3.
FLOOR_GAUGE = "8ga"    # Brown & Sharpe 8ga = 3.264 mm, the app's stock;
#                        the metric stock has no 3.2/3.5 (3.0 is under)
FLOOR_T = 3.264
WALL_GAUGE = "6ga"     # the outer walls (the U, the left wall) and the
WALL_T = 4.115         # partition: >= 2.3 (EV 5.5.5). At 2.5 mm the slotted
#                        end walls bent to 123-130 MPa structural stress at
#                        their slots' corners under the segments' 40 g
#                        fore-aft; at 8ga (3.264) to 78-82 MPa where the
#                        rear wall and the partition meet the central wall
#                        (FoS 1.09-1.14 on 89.6 welded). A plate's bending
#                        stress goes as 1/t^2: 6ga takes it to ~1.7 for
#                        0.7 kg (round 4: >= 1.5 everywhere)
INNER_GAUGE = "8ga"    # the central wall: it carries a compartment's push
INNER_T = 3.264        # on each face, the two nearly balancing
CROSS_GAUGE = "4mm"    # the four cross walls: at 8ga, with the outer walls
CROSS_T = 4.0          # at 6ga, the -x case moved to where cross wall 2
#                        meets the central wall (62.7 MPa structural, FoS
#                        1.43); 4 mm (1/t^2: ~42 MPa) for 0.29 kg
LID_GAUGE = "2.5mm"
LID_T = 2.5
BRACKET_T = 8.0        # EV 5.5.9: brackets >= 4 mm aluminium WITH gussets;
#                        8 mm: at 5 mm (and four bolts, not the first
#                        round's eight) the plates bent to 170-195 MPa
#                        beside the bolt at 40/40/20 g, over 89.6 welded
DOUBLER_T = 2.5        # a plate welded to the wall under each bracket: the
#                        gussets' tips punched the 2.5 mm wall to 186-206
#                        MPa; thin, so the front bolt's washer still clears
#                        its weld ahead of the firewall
SHEET_MATERIAL = "aluminum_5052_h32"
BEND_R_T = 1.5         # inside bend radius over thickness, on every blank:
#                        the loose end of 5052-H32's range at 3.2 mm and up
LINER = 0.5            # Nomex 410 on every compartment wall (EV 5.5.7)
FLOOR_LINER = 1.0      # FR4 under each segment
GAP = 0.5              # lift-out play each side between liner and segment
COMP_X = MOD_X + 2 * (LINER + GAP)    # 116.5
COMP_Y = MOD_Y + 2 * (LINER + GAP)    # 202.0
HEADSPACE = 20.0       # over the top cover: sense boards (8), maintenance
#                        plugs (18) and the inter-segment busbars' bends
WALL_H = FLOOR_LINER + MOD_Z + HEADSPACE   # 177.3: the internal walls
#                        reach the lid (EV 5.5.11)
LID_FLANGE = 20.0

BOX = S.ACCUMULATOR_BOX
X0, X1 = BOX["x"]
assert abs((X1 - X0) - S.ACCUMULATOR_SIZE_MM[0]) < 1e-6
X1 -= 0.5              # the frame reserves exactly T 3.15.3's 25 mm to the
#                        rear impact structure; on its faceted tubes the
#                        app's exact clearance read 24.985: 0.5 mm margin
Z0 = BOX["z"][0]       # 72.7: 5 mm over the floor tubes' tops
LID_GAP = 1.5 * LID_T             # the lid flange stands off the walls by
#                                   its inside bend radius
XW0 = X0 + LID_T + LID_GAP        # walls' outer face, front: 1204.35
XW1 = X1 - LID_T - LID_GAP        # and rear: 1671.85
X_REAR_IN = XW1 - WALL_T          # the rear wall's inside face
# Along x, from the rear: three compartments with two cross walls, then the
# partition, then the bay (AIRs, fuse, precharge, AMS master, IMD,
# connectors; EV 5.4.1, 5.8.2) with the fans under its lid.
ROW_X = [X_REAR_IN - (3 - r) * COMP_X - (2 - r) * CROSS_T for r in range(3)]
X_PART = ROW_X[0] - WALL_T        # the partition's front face
BAY = X_PART - (XW0 + WALL_T)     # 97.1
assert BAY >= 92.0 + 4.0, "the bay must hold a 92 mm fan under its lid"
#                                 (2 mm each side; 97.1 with the round-4
#                                 walls)
# Across y: two compartments either side of a central wall.
W_IN = 2 * COMP_Y + INNER_T       # 407.3
YO = W_IN / 2.0 + WALL_T          # 207.7: the walls' outer faces
YL = YO + LID_GAP + LID_T         # 214.0: the lid flange's outer face
assert YL <= BOX["y"][1], "the container is wider than the frame's envelope"
Z_FLOOR = Z0 + FLOOR_T            # floor's top face
Z_LID = Z_FLOOR + WALL_H          # lid's underside = the walls' tops
Z_TOP = Z_LID + LID_T             # 255.76
assert Z_TOP <= BOX["z"][1], "the container is taller than its envelope"
Z_SEG = Z_FLOOR + FLOOR_LINER     # a segment's underside


def comp_x(r):
    """Compartment row r's inside x span (r = 0 is the front)."""
    return (ROW_X[r], ROW_X[r] + COMP_X)


def comp_y(s):
    """Compartment column s's inside y span (s = 0 right, y < 0)."""
    y0 = -W_IN / 2.0 + s * (COMP_Y + INNER_T)
    return (y0, y0 + COMP_Y)


def section_rc(k):
    """Section k (0..5) is row k // 2 along x, column k % 2 across: the
    24s sections (k 0, 1) at the front, where the air is coolest."""
    return k // 2, k % 2


def segment_origin(k):
    r, s = section_rc(k)
    return (comp_x(r)[0] + LINER + GAP, comp_y(s)[0] + LINER + GAP, Z_SEG)


def cross_wall_x(r):
    """Cross wall r (0, 1): between compartment rows r and r + 1."""
    x = comp_x(r)[1]
    return (x, x + CROSS_T)


# --- the air path through the walls (EV 5.5.11/5.5.18) ---------------------
SLOT_W = 12.0          # a slot per interior lane per layer (no can reaches
#                        a wall: 3 mm off it). The two half lanes against
#                        the side walls take their air sideways through
#                        that gap: slots of their own left 1 mm webs at the
#                        walls' edges, which a mesh refines to 1 mm (12 M
#                        tets against the first round's 0.4 M)


def slot_rects(y0):
    """The air slots of one compartment's end wall, as (y0, y1, z0, z1),
    for a compartment whose inside starts at y0: one per interior lane and
    layer, over the cans' bare length."""
    out = []
    ym = y0 + LINER + GAP                 # the segment's outline
    ys = [(ym + PT * k - SLOT_W / 2, ym + PT * k + SLOT_W / 2)
          for k in range(1, COLS)]
    for layer in range(LAYERS):
        zb = Z_SEG + layer * (LAYER_H + SEPARATOR) + CAP_H
        for (a, b) in ys:
            out.append((a, b, zb + 0.5, zb + BARE_H - 0.5))
    return out


def slot_fraction(width, slots):
    a = sum((b - a_) * (z1 - z0) for a_, b, z0, z1 in slots)
    return a / (width * WALL_H)


# --- envelopes (electrical design out of scope) ----------------------------
# Each: (name, x, y, z ranges, mass_kg, why). Masses are estimates for the
# CoG and the load cases, stated as such.
FAN = {"name": "San Ace 92 9HV0924P1G001", "size_mm": (92.0, 92.0, 38.0),
       "mass_kg": 0.25, "count": 4, "positions": 2, "stacked": 2,
       "source": "Sanyo Denki catalogue C1126B002 p. 136 "
                 "(scratch/fs_ev/vendor/sanace_92hv38/): 92 x 92 x 38, "
                 "24 V, 60 W, 5.1 m^3/min, 1100 Pa, 250 g"}
# Two positions, two fans stacked in series at each (fs_acc_thermal: the
# bank's drop sets the flow, so pressure buys more air than a second pair
# side by side: 60 against 47 L/s for the same four fans).
FAN_Z = (Z_LID - 1.0 - FAN["stacked"] * FAN["size_mm"][2], Z_LID - 1.0)
FAN_X = (XW0 + WALL_T + (BAY - 92.0) / 2.0,
         XW0 + WALL_T + (BAY + 92.0) / 2.0)
FAN_Y = [-100.0, 100.0]                   # the stacks' centres across
FAN_HOLE = 88.0        # the lid's opening over each fan (a guard over it)
FAN_FLANGE = 4.5       # the frame's flange at each face, its corner holes
#                        through it and the corners open between the two
#                        (ESTIMATED, as fs_systems.FAN_FLANGE)
FAN_PITCH = 82.5       # the corner holes' pitch (the catalogue's drawing)
# --- the bay's bought (and one made) parts: one part per purchase --------
# Until round 4 these were two parts, "TSAC electrical envelopes" (fans,
# AIRs, fuse, precharge, AMS master, IMD, connectors) and "TSAC
# maintenance plugs", each several vendors' items and so no BOM row's one
# purchase. Each item below is its own part, placed as often as it is
# bought, and held on its own: the floor items on two or four screws
# through their feet into rivnuts in the floor, the fans through the lid,
# the connectors through the left wall, the plugs clipped.
#
# An item: part name, its source (fs_systems' bought()/made() form), its
# mass (g; the catalogue's where the vendor gives one, else an estimate,
# said so), its envelope boxes in the car frame for its FIRST placement
# (name, x, y, z ranges), the translations of every placement, and how it
# is held: ("floor", size, [(x, y) of each screw]) through its feet into
# the floor; ("wall", size, [(x, z)]) from inside the bay through the left
# wall into it; ("lid", size, [(x, y)]) the fans; ("clamp", what) its
# panel nut on the wall.
XA = XW0 + WALL_T        # the bay's inside, front (the U's front wall)
XB = X_PART              # and rear (the partition's front face)
FOOT_T = 3.0             # an item's mounting feet
# a board (the IMD, the AMS master) on four M4 spacers, the screw through
# the PCB and its spacer into the floor's rivnut
BOARD_SPACER = (8.0, 3.0)   # an M4 spacer's diameter and height
PCB_T = 1.6
# closed-end blind rivnuts (steel, countersunk head flush with the sheet):
# the barrel's diameter (the hole the sheet takes), how far it stands past
# the sheet's far face, and the thread's depth from the near face. In the
# floor (3.26 mm) and the walls (4.1 mm) a sheet alone is thinner than an
# M4/M5's 1 d of thread (fit_fastener refuses it); the barrel gives the
# rest. A wall's barrel stands 3 mm into the box, so the front pair of
# the lid's screws sits outboard of the fan stacks (2.45 mm off the front
# wall)
RIVNUT = {"M4": {"od": 6.0}, "M5": {"od": 7.0}}
RIVNUT_FLOOR = {"proud": 4.0, "thread": FLOOR_T + 3.0}
RIVNUT_WALL = {"proud": 3.0, "thread": WALL_T + 2.0}
AIR_BOX = ((XA + 3.0, XB - 3.0), (-170.0, 60.0),
           (Z_FLOOR, FAN_Z[0] - 6.0))   # the AIRs' FR4 enclosure, bonded
#                                         on the floor (it stood 2 mm off it)


def _src(source, vendor=None, pn=None, process=None, verified=True,
         catalogue=False, note=""):
    if source == "bought":
        return {"source": "bought", "vendor": vendor, "part_number": pn,
                "_verified": verified, "_catalogue_mass": catalogue,
                "_note": note}
    return {"source": "made", "process": process, "_note": note}


def _floor_item(name, src, mass_g, x, y, h, foot_axis, size="M5",
                at=((0.0, 0.0, 0.0),), why=""):
    """A floor item: its body on FOOT_T mm of feet, the feet 10 mm past
    the body at both ends along `foot_axis` ('x' or 'y'), a screw in each
    foot 5 mm from its end."""
    zf = Z_FLOOR
    if foot_axis == "x":
        fx, fy = (x[0] - 10.0, x[1] + 10.0), y
        screws = [(fx[0] + 5.0, (y[0] + y[1]) / 2.0),
                  (fx[1] - 5.0, (y[0] + y[1]) / 2.0)]
    else:
        fx, fy = x, (y[0] - 10.0, y[1] + 10.0)
        screws = [((x[0] + x[1]) / 2.0, fy[0] + 5.0),
                  ((x[0] + x[1]) / 2.0, fy[1] - 5.0)]
    return {"part": name, "source": src, "mass_g": mass_g, "why": why,
            "boxes": [("feet", fx, fy, (zf, zf + FOOT_T)),
                      ("body (envelope)", x, y, (zf + FOOT_T,
                                                 zf + FOOT_T + h))],
            "at": [tuple(map(float, a)) for a in at],
            "hold": ("floor", size, screws)}


HV_HEADER = "TSAC HV connector (Amphenol ePower-Lite header)"
A_FLOOR_Y = W_IN / 2.0   # the bay's inside half-width


def electrical_items():
    xm = (XA + 5.0 + XB - 5.0) / 2.0      # the AIR box's inside, mid x
    items = [
        _floor_item(
            "TSAC AIR (TE EV200HBANA)", _src(
                "bought", "TE Connectivity (Kilovac)", "EV200HBANA "
                "(EV200, 24 V coil, auxiliary contact)", verified=False,
                note="envelope ESTIMATED 62 x 62 x 72 on its feet; the "
                "mass an estimate of the class"), 430.0,
            (xm - 31.0, xm + 31.0), (-166.0, -104.0), 72.0, "x",
            at=((0, 0, 0), (0, 70.0, 0)),
            why="the two AIRs (EV 5.6.1), in the FR4 box (EV 5.5.17)"),
        _floor_item(
            "TSAC main fuse (Littelfuse L70QS100)", _src(
                "bought", "Littelfuse", "L70QS100.V (700 V AC/DC, 100 A, "
                "aR, 50 kA DC) in its bolted holder", verified=False,
                note="the TS's weakest part is the connector's 100 A (EV "
                "3.2.2: fs_hv.rating_walk); envelope ESTIMATED"),
            150.0, (xm - 33.0, xm + 33.0), (-26.0, -4.0), 22.0, "x",
            why="the TSAC's main fuse (EV 5.6.2), in the FR4 box"),
        _floor_item(
            "TSAC precharge relay (TE LEV100A4ANG)", _src(
                "bought", "TE Connectivity (Kilovac)", "LEV100A4ANG",
                verified=False, note="envelope ESTIMATED"), 140.0,
            (XA + 7.0, XA + 43.0), (12.0, 44.0), 46.0, "y",
            why="the precharge relay (EV 5.7), in the FR4 box"),
        _floor_item(
            "TSAC precharge resistor (Arcol HS50 1K J)", _src(
                "bought", "Arcol (Ohmite)", "HS50 1K J (50 W, 1 kOhm, "
                "aluminium housed)", verified=False,
                note="envelope from the HS50 class"), 30.0,
            (XB - 50.0, XB - 10.0), (16.0, 40.0), 16.0, "y",
            why="the precharge resistor (EV 5.7), in the FR4 box"),
    ]
    # the IMD and the AMS master: under the left fan stack, beside the box
    imd = {"part": "TSAC IMD (Bender IR155-3204)", "source": _src(
        "bought", "Bender", "IR155-3204 (ISOMETER, B91068139)",
        catalogue=True, note="140 x 60 x 15 mm board, 52 g (datasheet "
        "IR155-32xx, scratch/fs_ev/vendor/bender_ir155/)"),
        "mass_g": 52.0, "why": "the IMD (EV 6.3)",
        "boxes": [("board (envelope)", (XA + 4.0, XA + 64.0), (62.0, 198.0),
                   (Z_FLOOR, Z_FLOOR + 15.0))],
        "at": [(0.0, 0.0, 0.0)],
        # the screws' heads on the PCB (its spacers under it)
        "seat_z": Z_FLOOR + BOARD_SPACER[1] + PCB_T}
    imd["hold"] = ("floor", "M4", [(XA + 4.0 + 5.0, 62.0 + 5.0),
                                   (XA + 64.0 - 5.0, 62.0 + 5.0),
                                   (XA + 4.0 + 5.0, 198.0 - 5.0),
                                   (XA + 64.0 - 5.0, 198.0 - 5.0)])
    ams = {"part": "TSAC AMS master board", "source": _src(
        "made", process="machined", note="our board: FR4 routed to its "
        "outline and populated (the drawing is the outline and its "
        "holes); its TS area carries the TSAL green light's relay-state "
        "and voltage detection (EV 4.10.3, 4.10.4: inside the TSAC; "
        "independent of the red one in the TS junction box, EV 4.10.6)"),
        "mass_g": 150.0,
        "why": "the AMS master (EV 5.8), the segments' slaves on isoSPI",
        "boxes": [("board (envelope)", (XA + 68.0, XB - 4.0), (64.0, 194.0),
                   (Z_FLOOR, Z_FLOOR + 20.0))],
        "at": [(0.0, 0.0, 0.0)],
        "seat_z": Z_FLOOR + BOARD_SPACER[1] + PCB_T}
    # on its spacers, 5 mm in from the board's corners (they stood 1 mm
    # off the screws, at 4)
    ams["hold"] = ("floor", "M4", [(XA + 73.0, 69.0), (XB - 9.0, 69.0),
                                   (XA + 73.0, 189.0), (XB - 9.0, 189.0)])
    # the AMS's TS current sensor (EV 5.8.3, in the TSAC: EV 5.8.2):
    # Isabellenhuette's IVT-S on the DC- lead, standing on its edge on a
    # foot in the strip between the AIR box and the right wall
    yb0 = -A_FLOOR_Y + 4.0
    ivt = {"part": "TSAC current sensor (Isabellenhuette IVT-S-300-U3)",
           "source": _src("bought", "Isabellenhuette", "IVT-S-300-U3-I-"
                          "CAN2-12/24 (300 A, 3 voltage channels, CAN)",
                          verified=False, note="83.2 x 84 x 16.2 mm, 133 g "
                          "(Rhopoint's IVT-S listing); the AMS reads the TS "
                          "current on its CAN"), "mass_g": 133.0 + 20.0,
           "why": "the AMS's TS current (EV 5.8.3)",
           "boxes": [("foot", (XA + 3.0, XA + 94.0), (yb0, yb0 + 27.0),
                      (Z_FLOOR, Z_FLOOR + FOOT_T)),
                     ("sensor (envelope)", (XA + 7.0, XA + 90.2),
                      (yb0 + 9.0, yb0 + 25.2),
                      (Z_FLOOR + FOOT_T, Z_FLOOR + FOOT_T + 84.0))],
           "at": [(0.0, 0.0, 0.0)],
           "hold": ("floor", "M4", [(XA + 12.0, yb0 + 4.5),
                                    (XA + 85.0, yb0 + 4.5)])}
    items += [imd, ams, ivt]
    # the fans: four, two stacks of two, the top one under the lid
    fz0 = FAN_Z[0]
    fh = FAN["size_mm"][2]
    items.append({
        "part": "TSAC fan (San Ace 92 9HV0924P1G001)", "source": _src(
            "bought", "Sanyo Denki", "9HV0924P1G001", catalogue=True,
            note=FAN["source"]), "mass_g": 1000.0 * FAN["mass_kg"],
        "why": "the inlet fans, two stacked in series at each of two "
        "places (fs_acc_thermal)",
        "boxes": [("fan (envelope)", FAN_X, (FAN_Y[0] - 46.0,
                                             FAN_Y[0] + 46.0),
                   (fz0, fz0 + fh))],
        "at": [(0.0, dy, dz) for dy in (0.0, FAN_Y[1] - FAN_Y[0])
               for dz in (0.0, fh)],
        "hold": ("lid", "M4", [((FAN_X[0] + FAN_X[1]) / 2.0 +
                                sx * FAN_PITCH / 2.0,
                                FAN_Y[0] + sy * FAN_PITCH / 2.0)
                               for sx in (-1, 1) for sy in (-1, 1)])})
    # on the left wall's outside, facing outboard (EV 5.5.19)
    hz = (Z_FLOOR + 40.0, Z_FLOOR + 90.0)
    items.append({
        "part": HV_HEADER, "source": _src(
            "bought", "Amphenol", "ePower-Lite 2-pole header, 5.7 mm "
            "RADSOK, HVIL, for 16 mm2 (ELP2 series)", verified=False,
            note="16 mm2 max. 100 A (Amphenol's ePower-Lite sheet); it "
            "replaces TE's HVA280 (40 A at 85 C, under a 200 A fuse: EV "
            "3.2.2); the exact part number and the envelope (60 x 25 x 50 "
            "mm) ESTIMATED; the mass with its internal leads an estimate"),
        "mass_g": 250.0,
        "why": "the TS connector (EV 5.5.19)",
        "boxes": [("header (envelope)", (XW0 + 15.0, XW0 + 75.0),
                   (YO, YO + 25.0), hz)],
        "at": [(0.0, 0.0, 0.0)],
        "hold": ("wall", "M5", [(XW0 + 27.0, sum(hz) / 2.0),
                                (XW0 + 63.0, sum(hz) / 2.0)])})
    lz = (Z_FLOOR + 110.0, Z_FLOOR + 140.0)
    items.append({
        "part": "TSAC LV connector (Deutsch DT04-12PA)", "source": _src(
            "bought", "TE Connectivity (Deutsch)", "DT04-12PA-L012 "
            "(12-way receptacle, flange)", verified=False,
            note="envelope ESTIMATED"), "mass_g": 50.0,
        "why": "the LV supply, AMS and shutdown circuit's connector",
        "boxes": [("receptacle (envelope)", (XW0 + 15.0, XW0 + 45.0),
                   (YO, YO + 20.0), lz)],
        "at": [(0.0, 0.0, 0.0)],
        "hold": ("wall", "M4", [(XW0 + 21.0, sum(lz) / 2.0),
                                (XW0 + 39.0, sum(lz) / 2.0)])})
    items.append({
        "part": "TSAC voltage indicator (APEM Q14P1CXXR24E)", "source": _src(
            "bought", "APEM", "Q14P1CXXR24E (14 mm red LED indicator)",
            verified=False, note="lit by the TSAC's own HV detection "
            "board; envelope ESTIMATED"), "mass_g": 20.0,
        "why": "EV 5.4.2-5.4.4: beside the connectors, seen while "
        "disconnecting",
        "boxes": [("indicator (envelope)", (XW0 + 55.0, XW0 + 75.0),
                   (YO, YO + 10.0), (Z_FLOOR + 110.0, Z_FLOOR + 130.0))],
        "at": [(0.0, 0.0, 0.0)],
        "hold": ("clamp", "its panel nut on the left wall")})
    return items


def item_placements():
    """(part, occurrence name, translation) for every placement of every
    bay item."""
    out = []
    for it in electrical_items():
        for k, a in enumerate(it["at"]):
            nm = it["part"] if len(it["at"]) == 1 else \
                f"{it['part']} {k + 1}"
            out.append((it["part"], nm, a))
    return out


def items_mass():
    """The bay items' mass (g) and centre of mass over every placement
    (each body's share by volume, the way stage_accumulator.real_masses
    weighs them in the app); no app."""
    tot, mom = 0.0, [0.0, 0.0, 0.0]
    for it in electrical_items():
        vols = [(x[1] - x[0]) * (y[1] - y[0]) * (z[1] - z[0])
                for _, x, y, z in it["boxes"]]
        for a in it["at"]:
            for (_, x, y, z), v in zip(it["boxes"], vols):
                m = it["mass_g"] * v / sum(vols)
                c = ((x[0] + x[1]) / 2 + a[0], (y[0] + y[1]) / 2 + a[1],
                     (z[0] + z[1]) / 2 + a[2])
                tot += m
                for i in range(3):
                    mom[i] += m * c[i]
    return {"mass_g": round(tot, 1), "cog_mm": [round(v / tot, 1)
                                                for v in mom]}


PLUG = (40.0, 25.0, 18.0)   # maintenance plug envelope (EV 5.4.7/5.4.8)
PLUG_KG = 0.06


def plug_boxes():
    """One maintenance plug at each section's downstream end in the
    headspace, one in the bay: seven break both poles of every segment."""
    out = []
    # each plug's base on its segment's top cover, clipped to it (it hung
    # 1.5 mm over the cover, held by nothing)
    z0 = Z_SEG + MOD_Z
    assert z0 + PLUG[2] < Z_LID, "a plug under the lid"
    for k in range(SECTIONS):
        r, s = section_rc(k)
        y0, y1 = comp_y(s)
        # beside the segment's sense board, not on it (they met by 6.5 mm)
        yc = (y0 + y1) / 2.0 + SENSE_BOARD[1] / 2.0 + 2.0 + PLUG[1] / 2.0
        x1 = comp_x(r)[1] - LINER - 1.0
        out.append((f"Maintenance plug {k + 1} (envelope)",
                    (x1 - PLUG[0], x1), (yc - PLUG[1] / 2, yc + PLUG[1] / 2),
                    (z0, z0 + PLUG[2])))
    # the pack end's, in the bay on the partition's front face (clipped)
    out.append(("Maintenance plug 7, pack end (envelope)",
                (X_PART - PLUG[0], X_PART),
                (175.0 - PLUG[1], 175.0), (z0 - 50.0, z0 - 50.0 + PLUG[2])))
    return out


# --- the mounts: four bolts at fs_frame.tsac_mount_nodes ---------------------
# A steel tab (the FRAME's, welded) lies flat on the top of the tube at the
# node and reaches past it; the container's aluminium bracket (a leg on the
# tab, a leg up the container's wall, two gussets) sits on the tab and an
# M8 8.8 bolt goes down through both, its nut beside the tube. On the tube's
# top the tab and bracket are above every floor tube (their tops at 67.7),
# so neither meets the diagonals and posts that converge on these nodes in
# the floor's plane (the old eight tabs at the tubes' sides did).
TAB_T = 12.0           # steel, welded; 12 mm for the bolt's lever (hand
#                        check tab_stress: at 10 mm the tabs read FoS 1.29
#                        on T 3.2.4's welded 180 MPa; bending goes as 1/t^2)
TAB_GAP = 0.1          # weld gap over the tube's top
BOLT = 8.0             # M8 8.8 (T 10 critical fastener)
HOLE = 9.0             # ISO 273 medium clearance for M8
EDGE = 13.5            # hole centre to every free edge: e/D = 1.5 (T 10.1.4)
WASHER_HEAD_R = 8.0    # ISO 7089 M8 under the head, on the bracket
WASHER_NUT_R = 8.0     # ISO 7089 M8 under the tab (12 mm steel), beside the tube
BRACKET_W = 50.0       # the bracket's width along its wall
DOUBLER_W = BRACKET_W + 4.0   # the two front ones 2 mm apart at the centre
GUSSET = 60.0          # gusset height up the wall (two per bracket)
DOUBLER_UP = GUSSET + 15.0   # the doubler over the bracket's top face
WELD = 4.0             # the fillet weld's leg along the plate at the wall
#                        (a bent bracket's 7.5 mm inside radius left the
#                        front bolt's washer no flat ahead of the firewall)
GUSSET_T = 6.0
NOTCH_R = 4.0          # the front doubler's notch corners
FIREWALL_DX = 5.0 + 2.0   # fs_controls.firewall: FW_STANDOFF behind the
#                           main hoop's rear surface, 2 mm of FR4 + Al; the
#                           stage checks it against fs_controls
CLEAR = 1.0            # bracket to firewall, and the hard limits below

Z_NODE = S.FRAME_FLOOR_Z      # 55: the floor tubes' centreline
# (the brackets' underside is on the tabs, on top of each mount's own tube:
# bracket_geometry's z_br, 79.8 on a 25.4 mm tube; above the container's
# floor underside, 72.7, outside the walls, so they never meet)


def _q_z(deg):
    h = math.radians(deg) / 2.0
    return [0.0, 0.0, math.sin(h), math.cos(h)]


def _seg_dist(p, a, b):
    import numpy as np
    p, a, b = (np.asarray(v, float) for v in (p, a, b))
    ab = b - a
    t = np.clip(((p - a) @ ab) / max(ab @ ab, 1e-12), 0.0, 1.0)
    return float(np.linalg.norm(p - (a + t[..., None] * ab
                                      if t.ndim else a + t * ab)))


def mounts(g):
    """The four mounts, from fs_frame's graph (tsac_mount_nodes: the
    firewall V's feet on the MH base, the rear mount post's floor-cross
    nodes; the floor is triangulated for exactly these).

    Each mount's bracket is ONE part shape in a local frame (the wall's
    outer face at local y = `wall`, outward +y, the bolt at local x = 0),
    placed by a rotation about z; the tab is built in the same frame. A
    right-hand tab is the left one mirrored (its local x negated), so the
    four tabs are four shapes; the bracket is symmetric.

    - front: the bracket's leg stops CLEAR behind the firewall (fs_controls:
      the container lifts out past it); the bolt EDGE in from the leg's end;
      the tab from over the MH base to EDGE past the bolt, kept off the
      firewall V's foot over the tube.
    - rear: the bolt in front of the floor cross, its nut's washer clear of
      the cross, at fs_frame.REAR_MOUNT_Y: the leg's end inboard of the
      forks of the harness strut's and the rear top cross's joints
      (fs_lugs), which stand over it and stay on the car as it lifts out.
    T 3.15.3: the rear impact structure carries none."""
    import fs_frame as F
    nodes = F.tsac_mount_nodes(g)
    out = []
    base = g.find("MH base")
    x_mh = g.lay["x_mh"]
    fw_back = x_mh + g.find("Main hoop")["od"] / 2.0 + FIREWALL_DX
    r_base = base["od"] / 2.0
    # the firewall V's leg rises off the base at its foot: over the tube the
    # tab stays CLEAR - 0.5 inboard of the leg's surface at the tab's top
    v = g.find("MH plane low V L")
    (va, vb) = sorted(v["points"], key=lambda q: q[2])[:2]
    foot = va
    for side, sgn in (("L", 1.0), ("R", -1.0)):
        node = nodes[0] if sgn > 0 else nodes[1]
        # (on the base's axis: the V's foot is under it, the base raised
        # to keep its underside flush with the rails')
        node = (node[0], node[1], float(base["points"][0][2]))
        y_end = XW0 - (fw_back + CLEAR)          # local, from the wall
        y_b = y_end - EDGE
        # the leg's inboard edge at the tab's top, by bisection on y
        z_low = node[2] + r_base + TAB_GAP       # the tab's underside: the
        #                                          leg leans outboard, so
        #                                          its bottom edge is nearest
        lo, hi = 0.0, foot[1]
        for _ in range(60):
            mid = (lo + hi) / 2.0
            d = _seg_dist((foot[0], mid, z_low), va, vb) - v["od"] / 2.0
            lo, hi = (mid, hi) if d > CLEAR else (lo, mid)
        y_v = lo                                  # car |y| limit over tube
        # the bolt's |y|: the two front brackets 6 mm apart across the
        # centreline (the tab's outboard edge is cut to y_v over the tube)
        yc = BRACKET_W / 2.0 + 3.0
        out.append({
            "name": f"MH base at the firewall V {side}",
            "kind": "front", "side": sgn,
            "node": tuple(node), "member": "MH base",
            "wall": YO, "y_end": YO + y_end, "y_bolt": YO + y_b,
            "tube_x_local": YO + (XW0 - node[0]),   # the base's axis, local y
            "tube_r": r_base, "v_limit_abs_y": round(y_v, 2),
            "firewall_back_x": round(fw_back, 2),
            "bolt_offset_from_node_mm": None,
            "placement": "bolt behind the MH base at the firewall V's foot",
            # local +y (outward) -> car -x; local x -> car y
            "position": [XW0 + YO, sgn * yc, 0.0],
            "orientation": _q_z(90.0)})
    cross = [m for m in g.members if "floor cross" in m["name"]
             and abs(m["points"][0][0] - nodes[2][0]) < 1.0][0]
    r_x = cross["od"] / 2.0
    post = [m for m in g.members if m["name"].startswith("Rear bay post")
            and abs(m["points"][0][0] - nodes[2][0]) < 1.0
            and m["points"][0][1] > 0][0]
    y_post = post["points"][0][1] - post["od"] / 2.0       # the post's inboard face
    for side, sgn in (("L", 1.0), ("R", -1.0)):
        node = nodes[2] if sgn > 0 else nodes[3]
        y_end = min(y_post - CLEAR - 0.5, F.REAR_MOUNT_Y + EDGE)
        y_b = y_end - EDGE
        dx = r_x + WASHER_NUT_R + CLEAR           # bolt off the cross's axis
        # ahead of the cross on both sides: behind it the rear floor
        # diagonal leaves the left node, and the right one's nut met the
        # lower rail (the right tab is the left one mirrored)
        xb = node[0] - dx
        out.append({
            "name": f"rear post {side}",
            "kind": "rear", "side": sgn, "node": tuple(node),
            "member": cross["name"],
            "wall": YO, "y_end": y_end, "y_bolt": y_b,
            "tube_x_local": dx,      # the cross's axis, local x of the bolt
            "tube_r": r_x, "post_face_y": round(y_post, 2),
            "bolt_offset_from_node_mm": None,
            "placement": "bolt ahead of the floor cross, inboard of the "
            "mount post",
            "position": [xb, 0.0, 0.0],
            "orientation": _q_z(0.0 if sgn > 0 else 180.0)})
    for m in out:
        m["key"] = (m["kind"], m["side"], round(m["y_end"], 3),
                    round(m["tube_x_local"], 3), round(m["tube_r"], 3),
                    round(m.get("v_limit_abs_y") or 0.0, 3),
                    round(abs(m["position"][1]), 3),
                    round(m["node"][2], 3))
        b = bolt_car(m)
        m["bolt_car_mm"] = [round(v, 2) for v in b]
        m["bolt_offset_from_node_mm"] = [round(b[i] - m["node"][i], 2)
                                         for i in range(2)]
    shapes = [m["key"] for m in out]
    for i, m in enumerate(out):
        m["shape"] = i
        m["tab"] = i
    if len(out) < 2:
        raise SystemExit(f"fewer than 2 mounts (EV 5.5.9): {out}")
    return out, shapes, shapes


def bracket_geometry(kind, side, y_end, tube_x_local, tube_r, v_abs_y=0.0,
                     yc=0.0, tube_z=Z_NODE):
    """A mount in its local frame (wall face at local y = YO, outward +y,
    the bolt at local x = 0): the bracket's leg from the wall to y_end, the
    bolt EDGE inboard of it, and the tab's outline in plan (local x, y)."""
    yb = y_end - EDGE
    if yb - WASHER_HEAD_R < YO + DOUBLER_T + WELD - 1e-6:
        raise SystemExit(f"{kind} bracket: the bolt's washer ({yb:.2f}) "
                         "meets the plate's weld to the wall")
    h = BRACKET_W / 2.0
    z_tab = (tube_z + tube_r + TAB_GAP, tube_z + tube_r + TAB_GAP + TAB_T)
    z_br = z_tab[1]
    if kind == "front":
        # local y of the MH base's axis is tube_x_local; the tab from 9 mm
        # past the axis (its weld land on the tube's top) to EDGE beyond
        # the bolt toward the wall. local x = car y - yc (left side); the
        # firewall V's foot limits it over the tube (x_local <= v_lim).
        tab = {"y": (yb - EDGE, tube_x_local + 9.0)}
    else:
        # local x: the cross's axis at +tube_x_local (left); the tab from
        # EDGE ahead of the bolt to 4 mm past the cross's axis (weld land),
        # across from EDGE inboard of the bolt to the leg's end
        xa, xb = -EDGE, tube_x_local + 4.0
        tab = {"x": (xa, xb), "y": (yb - EDGE, y_end)}
    # the doubler: down onto the floor's edge (the lateral load into the
    # floor, not into the wall's middle). At the front the frame's tab runs
    # in under the plate to 1.3 mm off the wall, so there the doubler is
    # notched over the tab's width, its notch 1 mm over the plate's
    # underside; it stopped there across its whole width until round 4,
    # and the 2.8 mm of wall between it and the floor's weld was the
    # lateral cases' hot spot (76 MPa structural, FoS 1.18 welded)
    z_dbl = Z0
    # (its corners' radius outside the tab's width: inside it, their
    # fillets came down onto the tab's edge)
    notch = None if kind == "rear" else (EDGE + 1.0 + NOTCH_R, z_br + 1.0)
    return {"y_bolt": yb, "y_end": y_end, "leg_out_mm": y_end - YO,
            "z_tab": z_tab, "z_br": z_br, "half_w": h, "tab": tab,
            "z_doubler": z_dbl, "doubler_notch": notch}


def tab_outline(key):
    """The tab's plan outline in the mount's local frame, CCW."""
    kind, side, y_end, tube_x_local, tube_r, v_abs_y, yc, _ = key
    gm = bracket_geometry(*key)
    t = gm["tab"]
    if kind == "rear":
        (xa, xb), (ya, yb) = t["x"], t["y"]
        pts = [(xa, ya), (xb, ya), (xb, yb), (xa, yb)]
    else:
        # local x = car y - yc on the left (rotation 90: local x -> car y);
        # +-EDGE about the bolt, the outboard side cut to the firewall V's
        # limit where the tab lies over the tube (local y > the tube's rear)
        ya, yb_ = t["y"]
        y_tube_rear = tube_x_local - tube_r - 0.5
        out_lim = min(EDGE, v_abs_y - yc)
        pts = [(-EDGE, ya), (EDGE, ya), (EDGE, y_tube_rear),
               (out_lim, y_tube_rear), (out_lim, yb_), (-EDGE, yb_)]
    if side < 0:   # mirrored in local x
        pts = [(-x, y) for x, y in reversed(pts)]
    return pts


def place(m, local):
    """A local mount-frame point in the car."""
    q = m["orientation"]
    ang = 2.0 * math.atan2(q[2], q[3])
    c, s = math.cos(ang), math.sin(ang)
    x, y, z = local
    return (c * x - s * y + m["position"][0], s * x + c * y + m["position"][1],
            z + m["position"][2])


def bolt_car(m):
    gm = bracket_geometry(*m["key"])
    return place(m, (0.0, gm["y_bolt"], gm["z_br"]))


def mount_solids(m):
    """Each solid of a mount as (name, local outline (x, y) CCW, z0, z1),
    for the generator's clearance screen (the app's exact interference is
    the judge)."""
    gm = bracket_geometry(*m["key"])
    h = gm["half_w"]
    zb = gm["z_br"]
    y0 = YO + DOUBLER_T
    leg = [(-h, y0), (h, y0), (h, gm["y_end"]), (-h, gm["y_end"])]
    hd = DOUBLER_W / 2.0
    dbl = [(-hd, YO), (hd, YO), (hd, y0), (-hd, y0)]
    out = [("tab", tab_outline(m["key"]), gm["z_tab"][0], gm["z_tab"][1]),
           ("bracket plate", leg, zb, zb + BRACKET_T),
           ("doubler", dbl, gm["z_doubler"], zb + BRACKET_T + DOUBLER_UP)]
    for sgn in (-1, 1):
        x0 = sgn * (h - GUSSET_T / 2.0)
        g_ = [(x0 - GUSSET_T / 2, y0),
              (x0 + GUSSET_T / 2, y0),
              (x0 + GUSSET_T / 2, gm["y_end"] - 1.0),
              (x0 - GUSSET_T / 2, gm["y_end"] - 1.0)]
        out.append((f"gusset {sgn:+d}", g_, zb + BRACKET_T,
                    zb + BRACKET_T + GUSSET))
    out.append(("nut + washer under the tab",
                [(-WASHER_NUT_R, gm["y_bolt"] - WASHER_NUT_R),
                 (WASHER_NUT_R, gm["y_bolt"] - WASHER_NUT_R),
                 (WASHER_NUT_R, gm["y_bolt"] + WASHER_NUT_R),
                 (-WASHER_NUT_R, gm["y_bolt"] + WASHER_NUT_R)],
                gm["z_tab"][0] - 10.0, gm["z_tab"][0]))
    return out


def mount_clearance(g, ms, skip=None):
    """The generator's screen: each mount solid's nearest frame tube
    surface, sampled on a 1 mm grid over the solid's faces (capsules for
    the tubes). The tab's own tube is skipped where the tab is welded to it
    (the gap there is TAB_GAP by construction)."""
    import numpy as np
    rows = []
    for m in ms:
        for name, poly, z0, z1 in mount_solids(m):
            pts = []
            xs = [p[0] for p in poly]
            ys = [p[1] for p in poly]
            for x in np.arange(min(xs), max(xs) + 1e-9, 1.0):
                for y in np.arange(min(ys), max(ys) + 1e-9, 1.0):
                    if not _in_poly((x, y), poly):
                        continue
                    for z in (z0, (z0 + z1) / 2.0, z1):
                        pts.append(place(m, (x, y, z)))
            P = np.array(pts)
            best = (1e9, None)
            for mem in g.members:
                if name == "tab" and mem["name"] == m["member"]:
                    continue
                q = mem["points"]
                for a, b in zip(q, q[1:]):
                    a, b = np.asarray(a, float), np.asarray(b, float)
                    ab = b - a
                    t = np.clip(((P - a) @ ab) / (ab @ ab), 0, 1)
                    d = np.linalg.norm(P - (a + t[:, None] * ab), axis=1)
                    v = float(d.min()) - mem["od"] / 2.0
                    if v < best[0]:
                        best = (v, mem["name"])
            rows.append({"mount": m["name"], "solid": name,
                         "clearance_mm": round(best[0], 2),
                         "nearest": best[1]})
    return rows


def _in_poly(p, poly):
    x, y = p
    inside = False
    n = len(poly)
    for i in range(n):
        (x1, y1), (x2, y2) = poly[i], poly[(i + 1) % n]
        if (y1 > y) != (y2 > y):
            xi = x1 + (y - y1) * (x2 - x1) / (y2 - y1)
            if x <= xi + 1e-9:
                inside = not inside
    return inside or any(abs(x - a) < 1e-9 and abs(y - b) < 1e-9
                         for a, b in poly)


# --- the mounts' loads and the frame tabs, by hand ---------------------------
def mount_loads(mass_kg, cog, ms):
    """EV 5.5.8 / T 3.3.1 at the four bolts: the pack's mass at its centre,
    40 g along x and y and 20 g down, each with gravity, shared by the bolts
    as a rigid bolt group (least-norm, as fs_frame_beam's case)."""
    import numpy as np
    bolts = [np.array(bolt_car(m)) for m in ms]
    cases = {"40 g longitudinal": (40.0, 0.0, -1.0),
             "40 g lateral": (0.0, 40.0, -1.0),
             "20 g vertical": (0.0, 0.0, -21.0)}
    out = {}
    for name, acc in cases.items():
        f = mass_kg * G * np.array(acc)
        n = len(bolts)
        A = np.zeros((6, 3 * n))
        for i, p in enumerate(bolts):
            r = p - np.asarray(cog, float)
            A[0:3, 3 * i:3 * i + 3] = np.eye(3)
            A[3:6, 3 * i:3 * i + 3] = np.array([[0, -r[2], r[1]],
                                                [r[2], 0, -r[0]],
                                                [-r[1], r[0], 0]])
        b = np.r_[f, np.zeros(3)]
        x = np.linalg.lstsq(A, b, rcond=None)[0]
        out[name] = {m["name"]: [round(float(v), 1) for v in
                                 x[3 * i:3 * i + 3]]
                     for i, m in enumerate(ms)}
    return out


def tab_stress(ms, loads):
    """The frame tab as a cantilever plate off the tube's top: the bolt's
    vertical force at its lever from the weld toe (the tube's tangent 0.7 r
    from its axis), on the tab's width at that section; in-plane forces are
    the bolt's shear and the plate's bearing. Steel judged at T 3.2.4's
    welded 180 MPa."""
    out = {}
    for m in ms:
        gm = bracket_geometry(*m["key"])
        poly = tab_outline(m["key"])
        if m["kind"] == "rear":
            lever = abs(m["tube_x_local"]) - 0.7 * m["tube_r"]
            width = gm["tab"]["y"][1] - gm["tab"]["y"][0]
        else:
            toe = m["tube_x_local"] - 0.7 * m["tube_r"]
            lever = toe - gm["y_bolt"]
            xs = [p[0] for p in poly if p[1] >= toe - 1e-6]
            width = max(xs) - min(xs)
        worst = max(abs(c[m["name"]][2]) for c in loads.values())
        shear = max(math.hypot(c[m["name"]][0], c[m["name"]][1])
                    for c in loads.values())
        sig = 6.0 * worst * lever / (width * TAB_T ** 2)
        a_s = 36.6       # M8 stress area
        out[m["name"]] = {
            "vertical_n": round(worst, 0), "lever_mm": round(lever, 1),
            "width_mm": round(width, 1),
            "bending_mpa": round(sig, 1),
            "fos_welded_180": round(180.0 / sig, 2) if sig else None,
            "bolt_shear_n": round(shear, 0),
            "bolt_shear_mpa": round(shear / a_s, 0),
            "bolt_fos_8_8_shear_480": round(480.0 * a_s / shear, 2)
            if shear else None,
            "bearing_bracket_mpa": round(shear / (BOLT * BRACKET_T), 0),
            # bearing yield at e/D 1.5 ~ 1.5 x the tensile yield (MMPDS's
            # e/D 1.5 column), on the bracket's own 6061-T6 as welded
            # (Aluminum Design Manual: 15 ksi, 103 MPa; the hole is 12 mm
            # from the plate's weld, inside the 25 mm heat-affected zone).
            # Round 3 read it on 5052's 89.6 (FoS 1.36 at the rear)
            "bearing_fos_155": round(1.5 * AL6061_WELDED_YIELD
                                     / (shear / (BOLT * BRACKET_T)), 2)
            if shear else None}
    return out


# --- material choice (by mass, the walls the rules force) ------------------
def material_choice():
    """Container sheet mass, aluminium vs steel: each at EV 5.5.5's minimum
    or at the aluminium walls' bending strength (welded yields 89.6 and
    180 MPa: t_steel = t_al sqrt(89.6 / 180)), whichever is thicker."""
    al_rho, st_rho = 2680.0, 7850.0
    k = math.sqrt(AL5052["yield_mpa"] / 180.0)
    rows = {
        "aluminium (5052)": {"bottom_mm": FLOOR_T, "wall_mm": WALL_T,
                             "rho": al_rho},
        "steel": {"bottom_mm": round(max(1.519, FLOOR_T * k), 3),
                  "wall_mm": round(max(0.912, WALL_T * k), 3),
                  "rho": st_rho},
    }
    a_bot = (XW1 - XW0) * 2 * YO / 1e6
    a_wall = (2 * (XW1 - XW0) * WALL_H + 2 * W_IN * WALL_H
              + 3 * COMP_X * WALL_H + 2 * 2 * COMP_Y * WALL_H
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


# FEM material: 5052, welded (Aluminum Association / ASM Handbook vol 2:
# 5052-H32 E 70.3 GPa, nu 0.33, rho 2680, yield 193 MPa; 5052-O, the
# as-welded heat-affected zone: yield 89.6 MPa).
AL5052 = {"young_gpa": 70.3, "poisson": 0.33, "density_kg_m3": 2680.0,
          "yield_mpa": 89.6}
AL5052_H32_YIELD = 193.0
AL6061_WELDED_YIELD = 103.0   # 6061-T6 as welded (ADM, 15 ksi)

REAL_DENSITY = {
    "cell": ("aluminum_6061_t6", None,
             "71.0 g max per cell (P50B datasheet), over the 21.55 x 70.15 "
             "envelope's volume"),
    "holder": ("petg", 1200.0, "PC-V0 (UL94 V-0 polycarbonate), 1.20"),
    "fr4": ("epoxy", 1850.0, "FR4 laminate, 1.85"),
    "nomex": ("epoxy", 720.0, "Nomex 410 0.5 mm, 0.72"),
    "copper": ("copper", 8960.0, "copper"),
    "envelope": ("plastic_black", None, "its stated mass"),
}


# --- the cells' stress (EV 5.5.14), by hand ---------------------------------
def cell_stress():
    """The mounting stress each cell sees at 40/40/20 g, against EV 5.5.14's
    0.05 MPa shear and 1.0 MPa compression. The holders carry each cell by
    BEARING: lateral on the bore walls of the two caps, axial on the lip's
    annulus; no friction mounting (EV 5.5.15), no load through busbars
    (EV 5.5.13). The shear line is the conservative reading: the whole
    lateral load as if carried in shear over the bores' contact surface."""
    m = CELL["mass_max_g"] / 1000.0
    lat = m * 40.0 * G
    vert = m * 20.0 * G
    bear = 2 * SLEEVE * CELL_D
    annulus = math.pi / 4.0 * (CELL_D ** 2 - WINDOW ** 2)
    surface = 2 * math.pi * CELL_D * SLEEVE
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


def pack_numbers():
    c = CELL
    e_cell_rule_j = c["v_max"] * c["capacity_ah"] * 3600.0   # EV 5.1.2
    secs = []
    for k, n in enumerate(SECTION_SERIES):
        cells = n * PARALLEL
        secs.append({"section": k + 1, "series": n, "cells": cells,
                     "places": PLACES, "air_dams": PLACES - cells,
                     "v_max": round(n * c["v_max"], 1),
                     "energy_mj_ev512": round(cells * e_cell_rule_j / 1e6, 3),
                     "cell_kg": round(cells * c["mass_max_g"] / 1000.0, 3)})
    return {
        "configuration": f"{SERIES}s{PARALLEL}p, {SECTIONS} sections "
                         + " + ".join(f"{n}s" for n in SECTION_SERIES),
        "cell": c["name"], "cells": CELLS,
        "v_max": round(SERIES * c["v_max"], 1),
        "v_nom": round(SERIES * c["v_nom"], 1),
        "v_min": round(SERIES * c["v_min"], 1),
        "energy_nominal_kwh": round(CELLS * c["capacity_ah"] * c["v_nom"]
                                    / 1000.0, 2),
        "sections": secs,
        "section_v_max": max(s["v_max"] for s in secs),
        "section_energy_mj_ev512": max(s["energy_mj_ev512"] for s in secs),
        "cells_kg": round(CELLS * c["mass_max_g"] / 1000.0, 2),
        "continuous_a": PARALLEL * c["i_cont_a"],
        "continuous_kw_at_nominal": round(PARALLEL * c["i_cont_a"]
                                          * SERIES * c["v_nom"] / 1000.0, 1),
        "power_map": S.POWER_MAP,
    }


# =============================================================================
# Building it in the app. Each builder makes one part tab (named in PARTS)
# and leaves it active; the stage script places them.
# =============================================================================
import grill_lib as GL      # noqa: E402  sheet parts in world coordinates
from _lib import check, circle, rect, rounded  # noqa: E402,F401

PARTS = {
    "segment24": "Segment 24s3p",
    "segment23": "Segment 23s3p",
    "floor": "TSAC floor",
    "u": "TSAC wall U",
    "side": "TSAC wall left",
    "centre": "TSAC central wall",
    "cross": "TSAC cross wall",
    "partition": "TSAC partition",
    "lid": "TSAC lid",
    "liners": "TSAC insulation liners",
    "airbox": "TSAC AIR enclosure (FR4, EV 5.5.17)",
}
SEGMENT_PART = {24: PARTS["segment24"], 23: PARTS["segment23"]}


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
        t = d.call("set_sheet_metal_rules", material=SHEET_MATERIAL,
                   gauge=stock)["rules"]["thickness_mm"]
        d.call("set_sheet_metal_rules", material=SHEET_MATERIAL, gauge=stock,
               bend_radius_mm=BEND_R_T * t)


def _edge(d, pred, key, what):
    hits = GL.edges_at(d, pred, what=what, detail=True)
    return max(hits, key=key)[0]


SLOT_R = 5.0           # the slots' corners: square ones put a 123-130 MPa
#                        hot spot on a 2.5 mm wall at 40 g fore-aft


def slot_profile(uv, a, b, z0, z1):
    return rounded([(uv((0, a, z0)), SLOT_R), (uv((0, b, z0)), SLOT_R),
                    (uv((0, b, z1)), SLOT_R), (uv((0, a, z1)), SLOT_R)])


def _slot_cut_x(d, name, x_face, slots, toward=+1):
    """Air slots (y0, y1, z0, z1), their corners rounded, through an
    x-normal sheet whose face is at x_face, the sheet on the `toward`
    side of it."""
    plane, uv = GL.sheet_plane("x", x_face, toward)
    ents = [e for a, b, z0, z1 in slots
            for e in slot_profile(uv, a, b, z0, z1)]
    return GL.normal_cut(d, plane, ents, name=name)


# --- the segment ---------------------------------------------------------------
def _chamfered(x0, y0, x1, y1, c):
    return _poly([(x0 + c, y0), (x1 - c, y0), (x1, y0 + c), (x1, y1 - c),
                  (x1 - c, y1), (x0 + c, y1), (x0, y1 - c), (x0, y0 + c)])


def build_segment(d, series):
    """One segment of `series` groups at its own origin: holder caps
    (PC-V0) bored where a cell is (an air dam where none is), busbar plates
    (mass-equivalent copper), FR4 separator and top cover, the sense board
    envelope, then the cells, one extrude a layer."""
    n = series * PARALLEL
    _new_part(d, SEGMENT_PART[series])
    places = cell_places(n)
    outline = _chamfered(0.0, 0.0, MOD_X, MOD_Y, CHAMFER)
    feats = {"caps": [], "busbars": [], "fr4": [], "sense": None,
             "cells": []}
    for layer in range(LAYERS):
        cs = [cell_xy(i, j) for (L, i, j) in places if L == layer]
        zb = layer * (LAYER_H + SEPARATOR)
        for side, z_cap, sgn in (("bottom", zb, +1),
                                 ("top", zb + LAYER_H - CAP_H, -1)):
            nm = f"L{layer + 1} {side} cap"
            fid = _extrude(d, nm, _plane_z(z_cap), outline, CAP_H)
            d.call("set_material", feature_id=fid, material="petg")
            feats["caps"].append(fid)
            outer = zb if sgn > 0 else zb + LAYER_H
            z_rec = outer if sgn > 0 else outer - RECESS
            _extrude(d, nm + " busbar recess", _plane_z(z_rec),
                     _poly([(3.0, 3.0), (MOD_X - 3.0, 3.0),
                            (MOD_X - 3.0, MOD_Y - 3.0), (3.0, MOD_Y - 3.0)]),
                     RECESS, mode="cut")
            z_win = outer + RECESS if sgn > 0 else outer - RECESS - LIP
            _extrude(d, nm + " windows", _plane_z(z_win),
                     [circle(c, WINDOW / 2.0) for c in cs], LIP, mode="cut")
            z_bore = outer + RECESS + LIP if sgn > 0 else z_cap
            _extrude(d, nm + " bores", _plane_z(z_bore),
                     [circle(c, BORE / 2.0) for c in cs], SLEEVE, mode="cut")
            z_bus = outer + RECESS - BUSBAR_T if sgn > 0 else outer - RECESS
            fid = _box(d, f"L{layer + 1} {side} busbar (mass-equivalent)",
                       (BUSBAR_INSET, MOD_X - BUSBAR_INSET),
                       (BUSBAR_INSET, MOD_Y - BUSBAR_INSET),
                       (z_bus, z_bus + BUSBAR_T), "copper")
            feats["busbars"].append(fid)
        fid = _extrude(d, f"Cells L{layer + 1}",
                       _plane_z(zb + RECESS + LIP),
                       [circle(c, CELL_D / 2.0) for c in cs], CELL_H)
        d.call("set_material", feature_id=fid, material="aluminum_6061_t6")
        feats["cells"].append(fid)
    feats["fr4"].append(_box(d, "Layer separator (FR4)", (1.0, MOD_X - 1.0),
                             (1.0, MOD_Y - 1.0),
                             (LAYER_H, LAYER_H + SEPARATOR), "epoxy"))
    feats["fr4"].append(_box(d, "Top cover (FR4, EV 5.4.9)",
                             (1.0, MOD_X - 1.0), (1.0, MOD_Y - 1.0),
                             (MOD_Z - TOP_COVER, MOD_Z), "epoxy"))
    feats["sense"] = build_ams_slave(d)
    feats["n_cells"] = n
    return feats


# The AMS slave on each segment's top cover (inside SENSE_BOARD, which the
# plugs and the lid were placed round): a 100 x 50 x 1.6 FR4 board on four
# 4 mm nylon stand-offs, its cell-monitor IC (an LTC6811-class 48-SSOP, 13
# x 10), the isoSPI transformer and two Molex Micro-Fit 3.0 headers (2 x
# 12: 32 x 10 x 12); the sense harness: a loom (5 mm, its taps' wires in
# a sleeve) from each header along the cover's centre line to the
# segment's end, where the taps go down to the busbars through the
# cover's slot. Sizes ESTIMATED from the class of part.
AMS = {"board": (100.0, 50.0, 1.6), "standoff": (6.0, 4.0),
       "ic": (13.0, 10.0, 2.0), "xfmr": (10.0, 10.0, 6.0),
       "header": (32.0, 10.0, 12.0), "loom_d": 5.0, "mass_g": 95.0}


def build_ams_slave(d):
    bx, by, bt = AMS["board"]
    sd, sh = AMS["standoff"]
    x0, y0 = MOD_X / 2 - bx / 2, MOD_Y / 2 - by / 2
    z0 = MOD_Z + sh
    ids = []
    for cx in (x0 + 5.0, x0 + bx - 5.0):
        for cy in (y0 + 5.0, y0 + by - 5.0):
            ids.append(_extrude(d, "AMS stand-off", _plane_z(MOD_Z),
                                [circle((cx, cy), sd / 2.0)], sh))
            d.call("set_material", feature_id=ids[-1], material="plastic_white")
    ids.append(_box(d, "AMS slave board", (x0, x0 + bx), (y0, y0 + by),
                    (z0, z0 + bt), "fr4"))
    zt = z0 + bt
    cx, cy = MOD_X / 2, MOD_Y / 2
    ix, iy, ih = AMS["ic"]
    ids.append(_box(d, "AMS slave cell monitor IC", (cx - ix / 2, cx + ix / 2),
                    (cy - iy / 2 - 8.0, cy + iy / 2 - 8.0), (zt, zt + ih),
                    "plastic_black"))
    tx, ty, th = AMS["xfmr"]
    ids.append(_box(d, "AMS slave isoSPI transformer",
                    (cx + 20.0, cx + 20.0 + tx), (cy - ty / 2, cy + ty / 2),
                    (zt, zt + th), "plastic_black"))
    hx, hy, hh = AMS["header"]
    for k, yy in enumerate((y0 + 1.0, y0 + by - 1.0 - hy)):
        ids.append(_box(d, f"AMS sense header {k + 1}",
                        (cx - hx / 2, cx + hx / 2), (yy, yy + hy),
                        (zt, zt + hh), "plastic_black"))
    # the looms: from each header's outer face along the cover to its end
    r = AMS["loom_d"] / 2.0
    for k, (ya, yb) in enumerate(((y0 + 1.0, 6.0),
                                  (y0 + by - 1.0, MOD_Y - 6.0))):
        za = MOD_Z + r
        cv = d.call("add_feature", feature={
            "type": "Curve3D", "name": f"Sense loom {k + 1} path",
            "kind": "bent_path", "radius": 8.0,
            "points": [[cx, ya, zt + hh / 2], [cx, ya + (yb - ya) * 0.1,
                                               za], [cx, yb, za]]})["id"]
        fid = d.call("add_feature", feature={
            "type": "Pipe", "name": f"Sense loom {k + 1}", "path_id": cv,
            "outer_diameter": AMS["loom_d"], "mode": "new_body"})["id"]
        d.call("set_material", feature_id=fid, material="copper")
        ids.append(fid)
    return ids


def build_cell_part(d, name="Cell P50B"):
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
    """The right wall and both end walls from one blank (two bends); the
    rear end wall carries the outlet slots of both rear compartments."""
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
    _slot_cut_x(d, "Outlet slots", X_REAR_IN - 1.0, rear_slots(), +1)
    return {"base": b}


def rear_slots():
    return slot_rects(comp_y(0)[0]) + slot_rects(comp_y(1)[0])


def build_side(d):
    _new_part(d, PARTS["side"], WALL_GAUGE)
    b = GL.sheet_panel(d, "y", W_IN / 2.0, +1, (XW0, 0, Z_FLOOR),
                       (XW1, 0, Z_LID), name="Left wall")
    return {"base": b}


def build_central_wall(d):
    """The wall between the two columns of compartments, partition to rear
    wall (the cross walls butt against it)."""
    _new_part(d, PARTS["centre"], INNER_GAUGE)
    b = GL.sheet_panel(d, "y", -INNER_T / 2.0, +1, (ROW_X[0], 0, Z_FLOOR),
                       (X_REAR_IN, 0, Z_LID), name="Central wall")
    return {"base": b}


def build_cross_wall(d):
    """Cross wall 1 of the right column (between rows 0 and 1), with its
    slots; placed four times."""
    _new_part(d, PARTS["cross"], CROSS_GAUGE)
    x0, _ = cross_wall_x(0)
    y0, y1 = comp_y(0)
    b = GL.sheet_panel(d, "x", x0, +1, (0, y0, Z_FLOOR), (0, y1, Z_LID),
                       name="Cross wall")
    _slot_cut_x(d, "Air slots", x0 - 1.0, slot_rects(y0), +1)
    return {"base": b}


def build_partition(d):
    _new_part(d, PARTS["partition"], WALL_GAUGE)
    b = GL.sheet_panel(d, "x", X_PART, +1, (0, -W_IN / 2.0, Z_FLOOR),
                       (0, W_IN / 2.0, Z_LID), name="Partition")
    _slot_cut_x(d, "Inlet slots", X_PART - 1.0, rear_slots(), +1)
    return {"base": b}


def build_lid(d):
    _new_part(d, PARTS["lid"], LID_GAUGE)
    b = GL.sheet_panel(d, "z", Z_LID, +1, (X0, -YL, 0), (X1, YL, 0),
                       name="Lid")
    es = GL.edges_at(d, lambda m: abs(m[2] - Z_LID) < 0.01 and (
        abs(abs(m[1]) - YL) < 0.01 or abs(m[0] - X0) < 0.01
        or abs(m[0] - X1) < 0.01), what="the lid's lower outline")
    GL.flange(d, b, es, LID_FLANGE, name="Lid edge",
              position="material_inside", length_mode="outside")
    xc = (FAN_X[0] + FAN_X[1]) / 2.0
    GL.holes(d, "z", Z_LID - 1.0, +1, [(xc, y, 0.0) for y in FAN_Y],
             FAN_HOLE, name="Fan inlets")
    return {"base": b}


# --- the mounts' parts -------------------------------------------------------
def build_bracket(d, i, key):
    """Bracket shape i in its local frame (see mounts): an 8 mm plate on
    the frame's tab, welded edge-on to a 2.5 mm doubler that is welded to
    the container's wall (its two gussets, their own part, carry the
    bending into the doubler), an M8 hole EDGE from its end. One body."""
    gm = bracket_geometry(*key)
    _new_part(d, bracket_part(i))
    h = gm["half_w"]
    zb = gm["z_br"]
    y0 = YO + DOUBLER_T
    b = _box(d, "Bracket plate", (-h, h), (y0, gm["y_end"]),
             (zb, zb + BRACKET_T), "aluminum_6061_t6")
    hd = DOUBLER_W / 2.0
    zd = gm["z_doubler"]
    ztop = zb + BRACKET_T + DOUBLER_UP
    nt = gm["doubler_notch"]
    if nt is None:
        prof = [(-hd, zd), (hd, zd), (hd, ztop), (-hd, ztop)]
    else:
        nw, nz = nt
        # the notch's corners rounded (R 4): square, the -x case's peak
        # sat on one (59.8 MPa structural, FoS 1.50)
        R = NOTCH_R
        a1 = [(-nw + R + R * math.cos(math.radians(t)),
               nz - R + R * math.sin(math.radians(t)))
              for t in range(180, 89, -15)]
        a2 = [(nw - R + R * math.cos(math.radians(t)),
               nz - R + R * math.sin(math.radians(t)))
              for t in range(90, -1, -15)]
        prof = [(-hd, zd), (-nw, zd)] + a1 + a2 + [(nw, zd), (hd, zd),
                                                   (hd, ztop), (-hd, ztop)]
    # a sketch on the wall's face (normal -y, u = x: v = n x u = +z),
    # extruded through the doubler's thickness toward the wall
    _extrude(d, "Doubler", {"origin": [0.0, y0, 0.0],
                            "normal": [0.0, -1.0, 0.0],
                            "uAxis": [1.0, 0.0, 0.0]}, _poly(prof),
             DOUBLER_T, mode="add")
    _extrude(d, "M8 clearance", _plane_z(zb),
             [circle((0.0, gm["y_bolt"]), HOLE / 2.0)], BRACKET_T, mode="cut")
    return {"base": b, **gm}


def gusset_profile(key):
    gm = bracket_geometry(*key)
    r = 3.0                      # the corner cleared for the plate's weld
    y0, z0 = YO + DOUBLER_T, gm["z_br"] + BRACKET_T
    y1 = gm["y_end"] - 1.0
    return [(y0 + r, z0), (y1, z0), (y1, z0 + 3.0), (y0, z0 + GUSSET),
            (y0, z0 + r)]


def build_gusset(d, i, key):
    """Bracket shape i's gusset, centred on x = 0; two per bracket at its
    x edges."""
    _new_part(d, gusset_part(i))
    fid = _extrude(d, "Gusset", _plane_x(-GUSSET_T / 2.0),
                   _poly(gusset_profile(key)), GUSSET_T)
    d.call("set_material", feature_id=fid, material="aluminum_6061_t6")
    return {"body": fid}


def build_tab(d, i, key, offset=0.0):
    """The frame's weld-on tab for mount shape i: a 10 mm steel plate on
    the tube's top (its outline: tab_outline), the M8 hole."""
    gm = bracket_geometry(*key)
    d.call("add_part", name=tab_part(i))
    d.call("set_active_part", part=tab_part(i))
    z0, z1 = gm["z_tab"]
    fid = _extrude(d, "Tab", _plane_z(z0), _poly(tab_outline(key)), z1 - z0)
    d.call("set_material", feature_id=fid, material="steel")
    sk = d.call("add_feature", feature={
        "type": "Sketch", "name": "M8 hole profile", "plane": _plane_z(z0),
        "entities": [circle((0.0, gm["y_bolt"]), HOLE / 2.0)]})["id"]
    check(d.call("add_feature", feature={
        "type": "Extrude", "name": "M8 hole", "sketch_id": sk,
        "distance": TAB_T, "mode": "cut"}), "tab hole")
    return {"body": fid}


def build_liners(d):
    """Insulation: an FR4 floor liner and Nomex wall liners in every
    compartment (EV 5.5.7), the end liners slotted with their walls."""
    _new_part(d, PARTS["liners"])
    out = []
    r_in = 1.5 * WALL_T + 0.5     # the U's inside bend radius, cleared
    zt = (Z_FLOOR + FLOOR_LINER, Z_LID)
    for k in range(SECTIONS):
        r, s = section_rc(k)
        x0, x1 = comp_x(r)
        y0, y1 = comp_y(s)
        bend = (r == 2 and s == 0)     # the U's rear right corner
        cut = r_in if bend else 0.0
        if bend:
            fid = _extrude(d, f"Floor liner {k + 1} (FR4)", _plane_z(Z_FLOOR),
                           _poly([(x0, y0), (x1 - r_in, y0), (x1, y0 + r_in),
                                  (x1, y1), (x0, y1)]), FLOOR_LINER)
            d.call("set_material", feature_id=fid, material="epoxy")
            out.append(fid)
        else:
            out.append(_box(d, f"Floor liner {k + 1} (FR4)", (x0, x1),
                            (y0, y1), (Z_FLOOR, Z_FLOOR + FLOOR_LINER),
                            "epoxy"))
        out.append(_box(d, f"Liner {k + 1} front", (x0, x0 + LINER),
                        (y0, y1), zt, "epoxy"))
        out.append(_box(d, f"Liner {k + 1} rear", (x1 - LINER, x1),
                        (y0 + cut, y1), zt, "epoxy"))
        out.append(_box(d, f"Liner {k + 1} right",
                        (x0 + LINER, x1 - LINER - cut),
                        (y0, y0 + LINER), zt, "epoxy"))
        out.append(_box(d, f"Liner {k + 1} left",
                        (x0 + LINER, x1 - LINER), (y1 - LINER, y1), zt,
                        "epoxy"))
    # the end liners' slots: one cut along x through every end liner (the
    # slots lie inside the side liners' faces, so only end liners are cut)
    slots = rear_slots()
    sk = d.call("add_feature", feature={
        "type": "Sketch", "name": "Liner slots profile",
        "plane": _plane_x(ROW_X[0] - 1.0),
        "entities": [e for a, b, z0, z1 in slots for e in slot_profile(
            lambda p: (p[1], p[2]), a, b, z0, z1)]})["id"]
    r = d.call("add_feature", feature={
        "type": "Extrude", "name": "Liner slots", "sketch_id": sk,
        "distance": X_REAR_IN - ROW_X[0] + 2.0, "mode": "cut"})
    check(r, "liner slots")
    return out


def build_airbox(d):
    """EV 5.5.17: the AIRs and the main fuse in a 2 mm FR4 box (walls and
    lid), so the cooling air may pass round it and through the slotted
    partition (EV 5.5.18) while the AIRs stay apart from the cells by a
    solid insulator, not by air."""
    _new_part(d, PARTS["airbox"])
    (x0, x1), (y0, y1), (z0, z1) = AIR_BOX
    t = 2.0
    outer = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
    inner = [(x0 + t, y0 + t), (x1 - t, y0 + t), (x1 - t, y1 - t),
             (x0 + t, y1 - t)]
    sk = d.call("add_feature", feature={
        "type": "Sketch", "name": "AIR box walls profile",
        "plane": _plane_z(z0), "entities": _poly(outer) + _poly(inner)})["id"]
    r = d.call("add_feature", feature={
        "type": "Extrude", "name": "AIR box walls", "sketch_id": sk,
        "distance": z1 - z0 - t, "mode": "new_body"})
    check(r, "AIR box walls")
    d.call("set_material", feature_id=r["id"], material="epoxy")
    top = _box(d, "AIR box lid (FR4)", (x0, x1), (y0, y1), (z1 - t, z1),
               "epoxy")
    return [r["id"], top]


def _set_source(d, part, src):
    kw = {k: v for k, v in src.items() if not k.startswith("_")}
    check(d.call("set_part_source", part=part, **kw), f"{part} source")


def _weigh(d, part, mass_g, src):
    """The item's mass over its envelope's bodies by volume (set_part_mass):
    the catalogue's where its source gives one, read from the source."""
    cat = src.get("catalogue_mass_g")
    S.weigh_part(d, part, None if cat else mass_g,
                 basis="datasheet" if src.get("source") == "bought"
                 and src.get("_verified", True) else "estimate")


def _look(d, fid, rgb, rough=0.5, metal=0.0):
    d.call("set_appearance", feature_id=fid, color=list(rgb),
           roughness=rough, metallic=metal)


BLACK_ = (0.015, 0.015, 0.016)
GREEN_PCB = (0.02, 0.12, 0.05)
ZINC_ = (0.55, 0.56, 0.58)


def _rbox(d, name, xs, ys, zs, r):
    """A box whose vertical edges are rounded r (lines and tangent arcs)."""
    import _lib as L
    pts = [((xs[0], ys[0]), r), ((xs[1], ys[0]), r), ((xs[1], ys[1]), r),
           ((xs[0], ys[1]), r)]
    return _extrude(d, name, _plane_z(zs[0]), L.rounded(pts),
                    zs[1] - zs[0])


def _cyl(d, name, c, axis, a, b, r, ri=0.0):
    """A cylinder (a tube for ri > 0) along the world axis 'x', 'y' or
    'z' through c (the other two coordinates), from a to b along it."""
    if axis == "z":
        plane, cc = _plane_z(a), (c[0], c[1])
    elif axis == "x":
        plane, cc = _plane_x(a), (c[0], c[1])
    else:
        plane = {"origin": [0.0, float(a), 0.0], "normal": [0.0, 1.0, 0.0],
                 "uAxis": [0.0, 0.0, 1.0]}       # u = z, v = x
        cc = (c[1], c[0])
    ents = [{"type": "circle", "center": [float(cc[0]), float(cc[1])],
             "radius": float(r)}]
    if ri > 0:
        ents.append({"type": "circle", "center": [float(cc[0]),
                                                   float(cc[1])],
                     "radius": float(ri)})
    return _extrude(d, name, plane, ents, b - a)


def _item_shape(d, it):
    """The bay item as its datasheet draws it, inside its envelope (the
    boxes the holds and the clearances are sized on): an AIR's base,
    can and power studs; a fuse's barrel and tags on its holder; a
    resistor's finned case; a board's PCB, its parts and connectors; a
    fan's frame, venturi and hub; a connector's flange and body."""
    nm = it["part"]
    bx = {b[0]: b[1:] for b in it["boxes"]}
    if "feet" in bx:
        xs, ys, zs = bx["feet"]
        _box(d, "feet", xs, ys, zs)
    if nm.startswith("TSAC AIR"):
        xs, ys, zs = bx["body (envelope)"]
        cx, cy = sum(xs) / 2, sum(ys) / 2
        _rbox(d, "base", xs, ys, (zs[0], zs[0] + 22.0), 6.0)
        _cyl(d, "can", (cx, cy), "z", zs[0] + 22.0, zs[1] - 12.0, 27.0)
        _cyl(d, "cap", (cx, cy), "z", zs[1] - 12.0, zs[1] - 8.0, 22.0)
        for dx in (-13.0, 13.0):
            f = _cyl(d, f"stud {dx:+.0f}", (cx + dx, cy), "z", zs[1] - 8.0,
                     zs[1], 4.0)
            _look(d, f, ZINC_, 0.3, 1.0)
    elif nm.startswith("TSAC main fuse"):
        xs, ys, zs = bx["body (envelope)"]
        cy = sum(ys) / 2
        _rbox(d, "holder", xs, ys, (zs[0], zs[0] + 6.0), 3.0)
        f = _cyl(d, "barrel", (cy, zs[0] + 6.0 + 8.0), "x", xs[0] + 12.0,
                 xs[1] - 12.0, 8.0)
        _look(d, f, (0.7, 0.7, 0.68), 0.6)
        for x0 in (xs[0], xs[1] - 12.0):
            f = _box(d, f"tag {x0:.0f}", (x0, x0 + 12.0), (cy - 7.0,
                                                            cy + 7.0),
                     (zs[0] + 6.0, zs[0] + 9.0))
            _look(d, f, (0.7, 0.45, 0.25), 0.3, 1.0)
    elif nm.startswith("TSAC precharge relay"):
        xs, ys, zs = bx["body (envelope)"]
        cx, cy = sum(xs) / 2, sum(ys) / 2
        _rbox(d, "case", xs, ys, (zs[0], zs[1] - 8.0), 4.0)
        for dy in (-8.0, 8.0):
            f = _cyl(d, f"stud {dy:+.0f}", (cx, cy + dy), "z", zs[1] - 8.0,
                     zs[1], 3.0)
            _look(d, f, ZINC_, 0.3, 1.0)
    elif nm.startswith("TSAC precharge resistor"):
        xs, ys, zs = bx["body (envelope)"]
        _rbox(d, "case", xs, ys, (zs[0], zs[0] + 9.0), 2.0)
        for k in range(4):
            y0 = ys[0] + 2.0 + k * (ys[1] - ys[0] - 5.5) / 3.0
            _box(d, f"fin {k + 1}", (xs[0] + 3.0, xs[1] - 3.0),
                 (y0, y0 + 1.5), (zs[0] + 9.0, zs[1]))
    elif nm.startswith(("TSAC IMD", "TSAC AMS master")):
        xs, ys, zs = bx["board (envelope)"]
        sd, sh = BOARD_SPACER
        f = _box(d, "PCB", xs, ys, (zs[0] + sh, zs[0] + sh + PCB_T))
        _look(d, f, GREEN_PCB, 0.45)
        for k, (fx, fy) in enumerate(((0.25, 0.3), (0.7, 0.35),
                                      (0.45, 0.7))):
            x0 = xs[0] + fx * (xs[1] - xs[0])
            y0 = ys[0] + fy * (ys[1] - ys[0])
            _rbox(d, f"part {k + 1}", (x0 - 8.0, x0 + 8.0),
                  (y0 - 10.0, y0 + 10.0), (zs[0] + sh + PCB_T, zs[1] - 1.0),
                  1.5)
        # (inboard of the rear screws' heads: it stood over two of them)
        _rbox(d, "connector", (xs[0] + 4.0, xs[1] - 4.0),
              (ys[1] - 22.0, ys[1] - 10.0), (zs[0] + sh + PCB_T, zs[1]),
              1.0)
        for (px, py) in ((xs[0] + 5.0, ys[0] + 5.0), (xs[1] - 5.0,
                                                       ys[0] + 5.0),
                         (xs[0] + 5.0, ys[1] - 5.0), (xs[1] - 5.0,
                                                       ys[1] - 5.0)):
            f = _cyl(d, f"standoff {px:.0f} {py:.0f}", (px, py), "z",
                     zs[0], zs[0] + sh, sd / 2.0)
            _look(d, f, ZINC_, 0.3, 1.0)
    elif nm.startswith("TSAC fan"):
        xs, ys, zs = bx["fan (envelope)"]
        cx, cy = sum(xs) / 2, sum(ys) / 2
        import _lib as L
        pts = [((xs[0], ys[0]), 5.0), ((xs[1], ys[0]), 5.0),
               ((xs[1], ys[1]), 5.0), ((xs[0], ys[1]), 5.0)]
        # the frame as moulded: a flange at each face with the corner
        # holes, the venturi's wall between and the corners open (a screw
        # holds a flange each, its nut in the corner: a solid 38 mm block
        # took one M4 through two fans, 85 mm, longer than one is made)
        corners = [{"type": "circle", "center": [float(hx), float(hy)],
                    "radius": 2.25} for hx, hy in it["hold"][2]]
        ents = L.rounded(pts) + [{"type": "circle", "center": [cx, cy],
                                  "radius": 44.0}] + corners
        _extrude(d, "inlet flange", _plane_z(zs[0]), ents, FAN_FLANGE)
        _extrude(d, "outlet flange", _plane_z(zs[1] - FAN_FLANGE), ents,
                 FAN_FLANGE)
        _cyl(d, "venturi", (cx, cy), "z", zs[0] + FAN_FLANGE,
             zs[1] - FAN_FLANGE, 46.0, 44.0)
        _cyl(d, "hub", (cx, cy), "z", zs[0] + 2.0, zs[1] - 2.0, 19.0)
        for k, (ux, uy) in enumerate(((1, 0), (0, 1), (-1, 0), (0, -1))):
            x0, x1 = sorted((cx + ux * 19.0, cx + ux * 44.0)) if ux else \
                (cx - 2.0, cx + 2.0)
            y0, y1 = sorted((cy + uy * 19.0, cy + uy * 44.0)) if uy else \
                (cy - 2.0, cy + 2.0)
            _box(d, f"strut {k + 1}", (x0, x1), (y0, y1),
                 (zs[0], zs[0] + 4.0))
    elif nm.startswith(("TSAC HV connector", "TSAC LV connector")):
        key = "header (envelope)" if "HV" in nm else "receptacle (envelope)"
        xs, ys, zs = bx[key]
        # the flange on the wall's face, the body standing out
        f = _extrude(d, "flange", {"origin": [0.0, float(ys[0]), 0.0],
                                   "normal": [0.0, 1.0, 0.0],
                                   "uAxis": [0.0, 0.0, 1.0]},
                     __import__("_lib").rounded(
                         [((zs[0] - 4.0, xs[0] - 4.0), 3.0),
                          ((zs[1] + 4.0, xs[0] - 4.0), 3.0),
                          ((zs[1] + 4.0, xs[1] + 4.0), 3.0),
                          ((zs[0] - 4.0, xs[1] + 4.0), 3.0)]), 3.0)
        f = _extrude(d, "body", {"origin": [0.0, float(ys[0] + 3.0), 0.0],
                                 "normal": [0.0, 1.0, 0.0],
                                 "uAxis": [0.0, 0.0, 1.0]},
                     __import__("_lib").rounded(
                         [((zs[0], xs[0]), 5.0), ((zs[1], xs[0]), 5.0),
                          ((zs[1], xs[1]), 5.0), ((zs[0], xs[1]), 5.0)]),
                     ys[1] - ys[0] - 3.0)
        if "HV" in nm:
            _look(d, f, (0.8, 0.18, 0.0), 0.45)
    elif nm.startswith("TSAC voltage indicator"):
        xs, ys, zs = bx["indicator (envelope)"]
        cx, cz = sum(xs) / 2, sum(zs) / 2
        _cyl(d, "bezel", (cx, cz), "y", ys[0], ys[0] + 3.0, 9.5)
        f = _cyl(d, "lens", (cx, cz), "y", ys[0] + 3.0, ys[1], 7.0)
        _look(d, f, (0.6, 0.01, 0.01), 0.1)
    else:
        for name, xs, ys, zs in it["boxes"]:
            _box(d, name, xs, ys, zs)


def build_envelopes(d):
    """Every bay item (electrical_items) as its own part at its first
    placement, drawn as its datasheet shows it within its envelope
    (_item_shape), its mass on its bodies, its source declared (a bought
    item's catalogue mass where the vendor gives one)."""
    rows = []
    for it in electrical_items():
        _new_part(d, it["part"])
        _item_shape(d, it)
        for i in range(len(d.call("get_state")["bodies"])):
            d.call("set_material", body=i, material="plastic_black")
        src = dict(it["source"])
        if src.get("_catalogue_mass"):
            src["catalogue_mass_g"] = it["mass_g"]
        _set_source(d, it["part"], src)
        _weigh(d, it["part"], it["mass_g"], src)
        rows.append({"part": it["part"], "placed": len(it["at"]),
                     "mass_g": it["mass_g"], "why": it["why"]})
    return rows


PLUG_PART = "TSAC maintenance plug (Amphenol SurLok Plus)"
PLUG_SOURCE = _src("bought", "Amphenol Industrial", "SurLok Plus 8 mm "
                   "plug and receptacle pair (SLPPA08BSR + SLPRA08BSR)",
                   verified=False, note="drawn in its 40 x 25 x 18 place "
                   "(housing, plug, handle): proportions ESTIMATED from "
                   "the product view; the mass an estimate")


def plug_placements():
    """(occurrence name, translation from the first plug's box)."""
    bx = plug_boxes()
    o = [bx[0][1][0], bx[0][2][0], bx[0][3][0]]
    return [(f"Maintenance plug {k + 1}", (b[1][0] - o[0], b[2][0] - o[1],
                                           b[3][0] - o[2]))
            for k, b in enumerate(bx)]


def build_plugs(d):
    """One maintenance plug part (EV 5.4.7/5.4.8), at the first plug's
    place; stage_accumulator places it seven times."""
    _new_part(d, PLUG_PART)
    name, xs, ys, zs = plug_boxes()[0]
    # in its 40 x 25 x 18 place: the receptacle pair's housing (screwed to
    # the busbars' terminals under it), the bridging plug pushed onto it
    # (orange, touch-proof), its pull handle; drawn from Amphenol's
    # SurLok Plus product view (no fetched drawing: proportions ESTIMATED)
    import fs_shapes as SH
    x0, y0, z0 = xs[0], ys[0], zs[0]
    lx, ly = xs[1] - xs[0], ys[1] - ys[0]
    base = _box(d, "receptacle housing", (x0, x0 + lx), (y0, y0 + ly),
                (z0, z0 + 6.0), "plastic_black")
    plug = _extrude(d, "plug", _plane_z(z0 + 6.0),
                    _chamfered(x0 + 2.0, y0 + 1.5, x0 + lx - 2.0,
                               y0 + ly - 1.5, 3.0), 8.0)
    d.call("set_material", feature_id=plug, material="plastic_black")
    d.call("set_appearance", feature_id=plug, **SH.ORANGE)
    posts = [_box(d, f"handle post {k + 1}", (x0 + a, x0 + a + 4.0),
                  (y0 + 10.0, y0 + 15.0), (z0 + 14.0, z0 + 16.0),
                  "plastic_black") for k, a in enumerate((8.0, 28.0))]
    bar = _box(d, "handle", (x0 + 8.0, x0 + 32.0), (y0 + 10.0, y0 + 15.0),
               (z0 + 16.0, z0 + zs[1] - zs[0]), "plastic_black")
    for f_ in posts + [bar]:
        d.call("set_appearance", feature_id=f_, **SH.ORANGE)
    del base
    _set_source(d, PLUG_PART, PLUG_SOURCE)
    _weigh(d, PLUG_PART, 1000.0 * PLUG_KG, PLUG_SOURCE)
    return [{"part": PLUG_PART, "placed": len(plug_boxes()),
             "mass_g": 1000.0 * PLUG_KG}]


# --- the FEM loads (EV 5.5.8: T 3.3.1's 40 g long, 40 g lat, 20 g vert) ---
LOAD_CASES = [
    ("+x 40 g", (1, 0, 0), 40.0),
    ("-x 40 g", (-1, 0, 0), 40.0),
    ("+y 40 g", (0, 1, 0), 40.0),
    ("-y 40 g", (0, -1, 0), 40.0),
    ("-z 20 g", (0, 0, -1), 20.0),
    ("+z 20 g", (0, 0, 1), 20.0),
]


def cross_occ(r, s):
    return f"{PARTS['cross']} {r + 1}{'RL'[s]}"


def content_faces(case_dir):
    """Which container face each content's inertial load bears on: a
    segment slides in its compartment and bears on the wall ahead of it;
    the floor carries both vertical senses. Returns [(content, occurrence,
    part, which)]; `which` is resolved to a face by geometry."""
    dx, dy, dz = case_dir
    rows = []
    for k in range(SECTIONS):
        r, s = section_rc(k)
        c = f"segment {k + 1}"
        if dx > 0:
            rows.append((c, PARTS["u"], PARTS["u"], "rear inner") if r == 2
                        else (c, cross_occ(r, s), PARTS["cross"], "front"))
        elif dx < 0:
            rows.append((c, PARTS["partition"], PARTS["partition"], "rear")
                        if r == 0 else
                        (c, cross_occ(r - 1, s), PARTS["cross"], "rear"))
        elif dy > 0:
            rows.append((c, PARTS["centre"], PARTS["centre"], "-y") if s == 0
                        else (c, PARTS["side"], PARTS["side"], "inner"))
        elif dy < 0:
            rows.append((c, PARTS["centre"], PARTS["centre"], "+y") if s == 1
                        else (c, PARTS["u"], PARTS["u"], "right inner"))
        else:
            rows.append((c, PARTS["floor"], PARTS["floor"], "top"))
    if dx > 0:
        rows.append(("bay", PARTS["partition"], PARTS["partition"], "front"))
    elif dx < 0:
        rows.append(("bay", PARTS["u"], PARTS["u"], "front inner"))
    elif dy > 0:
        rows.append(("bay", PARTS["side"], PARTS["side"], "inner"))
    elif dy < 0:
        rows.append(("bay", PARTS["u"], PARTS["u"], "right inner"))
    else:
        rows.append(("bay", PARTS["floor"], PARTS["floor"], "top"))
    return rows
