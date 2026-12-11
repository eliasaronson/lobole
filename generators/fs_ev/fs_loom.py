# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later
"""The low-voltage loom as ONE route of the car: a tree of FLRY-B wires in
a DR-25 sleeve (docs/assemblies/routing.md#branching,
#wires-and-bundles), from the LV plate (the VCU's two connectors and the
fuse block) forward to the dash and the pedals and back through the
firewall to the TSAC, the master switches, the TSAL and the brake light,
P-clipped to the frame.

What the app does with it: each branch's diameter is the bundle of the
wires through it, its bend is the sleeve's 6 x that, its body weighs its
wires' and sleeve's kg/m, and every wire's cut length is its path through
the tree plus the length inside its connectors. The generator states only
where the loom runs (the via points and the clips, on the frame) and what
wires it carries; the lengths, the masses and the checks are the app's.

The wire list is the car's circuits (fs_systems_calc.LV_LOADS for the
currents): a gauge per circuit from its current, 0.35 mm2 for the sensors,
0.5 for CAN and status lines, 0.75 for the shutdown circuit and the lamps'
feeds, 2.5 for the LV master switch's run and the TSAC's fans and
electronics (~10 A at 24 V).

The cov2 round added the pedal box's branch (a junction over it: the APPS
down, the BOTS across over the master cylinders) and the TS junction
box's (its 12-way connector: the HVD's interlock, the discharge relay's
coil, the logger's supply and CAN, the red TSAL board).

Not modelled: the LV plate's own jumpers between its units, the inertia
switch's legs of the shutdown circuit, the cockpit's switch
panel (its wires end at the display's connector here, the dash's own
harness), the brake pressure sensors' leads (a branch across the pedal box
met the master cylinders and the reservoir), each end's pigtails past the
loom's end.
"""
import math

import numpy as np

import fs_systems as SY

SLEEVE = "dr25_tw_sleeve"
# the bundle's fill (the app's default; stated, so the generator's clip
# sizes and the app's diameters agree)
FILL = 0.75
SLEEVE_WALL = 1.09            # dr25_tw_sleeve's (src/core/Route.cpp)
OD = {"flry_b_0_35": 1.40, "flry_b_0_5": 1.60, "flry_b_0_75": 1.90,
      "flry_b_1_0": 2.10, "flry_b_1_5": 2.40, "flry_b_2_5": 3.00}
# a clip every 400 mm at most: SAE AS50881's support spacing for a loom is
# 24 in; 400 is the team's (a loom on a vibrating frame, a driver's hands
# near it)
MAX_UNSUPPORTED = 400.0
# a connector's contacts sit this far inside its shell: added to each
# wire's cut length at that end (the frame's route internal_mm)
INTERNAL = {"Deutsch DT": 15.0, "Deutsch DT 90": 55.0,
            "AEM VCU": 18.0, "fuse block": 25.0,
            "AiM": 12.0, "lamp": 30.0, "isolator": 40.0, "sensor": 10.0}
# (ESTIMATED: a connector's depth to its contacts, not off a drawing)
# the 90 deg backshell's exit off the receptacle's mating point: out along
# the plug (y) and up (z) (ESTIMATED from photographs of 1011-248-1205)
TSAC_BACKSHELL = (34.0, 16.0)
# where the loom passes up through the TS cover (its pass,
# body_passes: the bodywork cuts the cover round it)
PASS = (1265.0, -128.0, 380.0)
PASS_R = 14.0                 # its hole's radius (a grommet in the cover)
# the sleeve's bend, times the bundle (dr25_tw_sleeve's min_bend_ratio)
SLEEVE_BEND_RATIO = 6.0
# a polyline corner is a SOFT via (docs/assemblies/routing.md
# #soft-via-points): the run passes within this of it, where it bends
# least. Its radius is how far a bend on the bundle's own radius stands
# off the corner it rounds, R (1 / cos(a / 2) - 1) for a turn a, half as
# much again, and at most SOFT_MAX (the run stays near the frame it is
# clipped along) or twice the shorter leg. (Capped at 45 % of the shorter
# leg, so that no two balls met, the corners near the connectors -- where
# the legs are short and the turns sharp -- moved a millimetre or two:
# the app moves a soft via only where the run bends less, so balls that
# overlap do no harm.)
SOFT_MAX = 80.0
SOFT_K = 1.5
SOFT_LEG = 2.0
# and no nearer a frame tube than this, every point of the ball (a soft via
# at the TSAC branch's corner moved into the side panel's tube: the route
# knows nothing of what is around it, docs/assemblies/routing.md
# #known-limits)
SOFT_TUBE_GAP = 3.0
# the runs whose points are where the run must pass, not corners: the
# firewall's grommet line
HARD_RUNS = ("firewall",)
# and the runs no clip is put on (the grommet holds the first; the second
# is the short climb through the TS cover, held by the cover's grommet)
NO_CLIP_RUNS = ("firewall", "switches")
# and single points held: (run, point index along its polyline). The TSAC
# run's corner over the accumulator: soft, the run bent no tighter than
# its 54 mm (64 at 42 mm off the point) but swung into the side panel's
# tube by 3 mm (route_report's clearance against the frame: 42 mm soft
# -3.2, 20 -2.5, 10 -0.5, hard +1.3), so it stays where it was drawn and
# that branch bends on 39 mm
HARD_POINTS = set()

ROUTE = "LV harness"
# the firewall's top (fs_controls.firewall: loom() sets it): no fin
# through it under there
FW_Z_TOP = [627.0]


def wires():
    """(circuit, from end, to end, wire type, colour): every circuit the
    loom carries, from the plate's end it starts at."""
    W = []

    def add(names, a, b, t, colour):
        for n in names:
            W.append((n, a, b, t, colour))
    # dash: the AiM's CAN and its 12 V (through the DC-DC on the plate)
    add(["CAN1 H", "CAN1 L"], "VCU B", "Display", "flry_b_0_5", "ye/gn")
    add(["DASH 12V", "DASH GND"], "Fuse block", "Display", "flry_b_0_75",
        "rt/br")
    # pedals: two APPS (5 V, signal, ground each: T 11.8, two sensors)
    for k in (1, 2):
        add([f"APPS{k} 5V", f"APPS{k} SIG", f"APPS{k} GND"], "VCU B",
            "APPS", "flry_b_0_35", "ws")
    # TSAC: its electronics' and fans' 24 V (~10 A), the AMS CAN, the IMD
    # and AMS status, the shutdown circuit through it (to the AIRs)
    # (1.5 mm2 since cov2: the fans' 10 A; 2.5 left the fuse block's leg
    # no bend for the BSPD's and the BOTS's lines)
    add(["TSAC 24V", "TSAC GND"], "Fuse block", "TSAC", "flry_b_1_5",
        "rt/br")
    add(["CAN2 H", "CAN2 L", "IMD OK", "AMS OK"], "VCU A", "TSAC",
        "flry_b_0_5", "ye/gn")
    # (the shutdown circuit's loop and the lamps' lines 0.5 mm2 since cov2:
    # ~1 A in the loop, under 0.5 A a lamp; the fuse block's leg had no
    # bend left for the BOTS's two)
    add(["SDC TSAC IN", "SDC TSAC OUT"], "Fuse block", "TSAC",
        "flry_b_0_5", "or")
    # the master switches: the LVMS breaks the whole LV current (~19 A at
    # 26 V driving), the TSMS is in the shutdown circuit
    add(["LVMS IN", "LVMS OUT"], "Fuse block", "Master switches",
        "flry_b_2_5", "rt")
    add(["SDC TSMS IN", "SDC TSMS OUT"], "Fuse block", "Master switches",
        "flry_b_0_5", "or")
    # TSAL (EV 4.10.7) and the brake light (T 6.3): 24 V, ground, and the
    # VCU's switched line
    add(["TSAL 24V", "TSAL GND"], "Fuse block", "TSAL", "flry_b_0_5",
        "rt/br")
    # the lamp's red from the red detection board in the junction box
    # (EV 4.10.2, 4.10.4), its green from the AMS master in the TSAC (EV
    # 4.10.3): hard-wired, no software (EV 4.10.9). (It took a VCU output,
    # "TSAL HV ACTIVE", until the junction box's LV side was wired.)
    add(["TSAL RED"], "Junction box", "TSAL", "flry_b_0_5", "rt")
    add(["TSAL GREEN"], "TSAC", "TSAL", "flry_b_0_5", "gn")
    add(["BL 24V SW"], "VCU A", "Brake light", "flry_b_0_75", "rt/sw")
    add(["BL GND"], "Fuse block", "Brake light", "flry_b_0_5", "br")
    # the TS junction box's LV side (fs_hv.JB_LV), from the master switch
    # panel: the HVD's interlock in the shutdown circuit after the TSMS (EV
    # 4.8.5), the discharge relay's coil on the circuit there (EV 4.9.2: it
    # opens only while the SDC is closed), the officials' logger's 24 V
    # (FSG's DL spec: 9-30 V) and the red TSAL board's off the LVMS's
    # switched side and the panel's ground; the logger's CAN the TSAC
    # branch's (the AMS's bus; on the VCU's legs it pushed them into the
    # firewall);
    # the BSPD current sensor's 5 V, ground and its 75 A channel (T 11.6)
    # from the plate (the BSPD board's jumper across it is the plate's
    # own, not modelled)
    add(["SDC HVIL IN", "SDC HVIL OUT"], "Master switches", "Junction box",
        "flry_b_0_5", "or")
    add(["DISCH COIL"], "Master switches", "Junction box", "flry_b_0_5",
        "or/sw")              # (its return on DL GND: 12 ways)
    add(["DL 24V", "DL GND", "TSAL BOARD 24V"], "Master switches",
        "Junction box", "flry_b_0_75", "rt/br")
    add(["DL CAN H", "DL CAN L"], "TSAC", "Junction box", "flry_b_0_5",
        "ye/gn")              # (the AMS CAN, spliced at the breakout)
    add(["BSPD I 5V", "BSPD I GND", "BSPD I SIG"], "Fuse block",
        "Junction box", "flry_b_0_35", "ws")
    # the BOTS (T 6.2.1): its NC contact in the shutdown circuit
    add(["SDC BOTS IN", "SDC BOTS OUT"], "Fuse block", "BOTS",
        "flry_b_0_5", "or")
    return W


def bundle_mm(types):
    """The app's bundle (route::Section::BundleMm): sqrt(sum od^2 / fill)
    plus the sleeve's two walls."""
    s = sum(OD[t] ** 2 for t in types)
    return math.sqrt(s / FILL) + 2.0 * SLEEVE_WALL


# where the loom is held (the app's clip_spacing, MAX_UNSUPPORTED): a P-clip
# at most CLIP_EVERY apart along a run and within CLIP_NEAR of each
# breakout, so no path through a breakout runs MAX_UNSUPPORTED unheld. Each
# is on a fin welded along a tube that runs within FIN_ANGLE of the loom
# (fs_systems.fin_clip), or, nearer its tube, a tab and a spacer
# (fs_systems.clip); the firewall's grommet holds it where it passes.
CLIP_EVERY = 360.0
# the first clip off a breakout (and the last onto one) no further than
# this: what the breakout's other legs leave of MAX_UNSUPPORTED (their
# nearest stop: the VCU's plugs, the display, the grommet, the switches)
CLIP_NEAR = {"Plate junction": 200.0, "Dash junction": 130.0,
             "Pedal junction": 150.0,
             "Firewall junction": 150.0, "Switch junction": 120.0}
# (and the last onto a breakout, where it differs: the trunk's onto the
# dash's, which no tube near it holds: its first clip toward the pedals is
# within CLIP_NEAR of it, so the two sum under MAX_UNSUPPORTED)
CLIP_NEAR_END = {"Dash junction": 270.0, "Pedal junction": 200.0}
CLIP_MIN_GAP = 120.0          # two clips of a run no nearer than this
CLIP_VIA_GAP = 50.0           # a corner this near a clip is dropped
CORNER_GAP = 15.0             # no clip this near a corner that turns
JUNCTION_GAP = 80.0           # nor this near a breakout
END_GAP = 160.0               # nor this near the run's end (the run
#                               turns into its connector there)
FIN_ANGLE = 50.0              # deg between a tab's tube and the run
FIN_TILT = 25.0               # a fin's clip takes the run in its face:
#                               no more than this out of it
FIN_REACH = 95.0              # the furthest a fin reaches (axis to cable)
FLAT_REACH = 30.0             # nearer than this: a tab and a spacer
# LV kept off the TS wiring (the conduits, the phase and HV DC cables): no
# clip's fin or tab within this of their surface (EV 4.5: LV and TS
# wiring run apart; no shared support)
TS_GAP = 15.0
# tubes no clip goes on: the rear top cross carries the rear anti-roll
# bar's bearings beside it (a fin on it met the bar); a fin on the rear
# diagonal reached down into the TSAC's lid; the rear upper rails carry
# the TS cover's tabs
NO_CLIP_MEMBERS = ("Rear top cross (bolted)", "Rear diagonal outer R",
                   "Rear upper rail R", "Rear upper rail L")
TSAC_CLEAR = 40.0     # a clip's fin and screw stay this far over the lid
TS_ROUTES = ("TS duct", "phase cable", "Phase cables", "HV DC", "TSMP lead")


def _ts_dist(D, pts):
    """The least distance from any of `pts` to the surface of the TS
    wiring the design holds (its routes' polylines, both hands)."""
    best = 1e9
    for r in D.routes:
        if not r["name"].startswith(TS_ROUTES):
            continue
        P = np.asarray(r["points"], float)
        for hand in ((1.0, -1.0) if r.get("mirror") else (1.0,)):
            Q = P * np.array([1.0, hand, 1.0])
            for a, b in zip(Q, Q[1:]):
                ab = b - a
                L2 = float(ab @ ab) or 1e-9
                for p in pts:
                    t = float(np.clip((p - a) @ ab / L2, 0, 1))
                    best = min(best, float(np.linalg.norm(a + t * ab - p))
                               - r["od"] / 2.0)
    return best


def _over_tsac(P, d):
    """True where a clip round the loom at P would stand on the
    accumulator's lid (its footprint and less than TSAC_CLEAR over it):
    the loom passes over it, a clip's fin and screw reach down."""
    import fs_accumulator as A
    return (A.X0 - 20.0 <= float(P[0]) <= A.X1 + 20.0
            and abs(float(P[1])) <= A.YO + 20.0
            and float(P[2]) - d / 2.0 - TSAC_CLEAR < A.Z_TOP)


def _along(poly):
    """(arc length at each vertex, total)."""
    arc = [0.0]
    for p, q in zip(poly, poly[1:]):
        arc.append(arc[-1] + float(np.linalg.norm(q - p)))
    return arc


def _at(poly, arc, s):
    for i in range(len(poly) - 1):
        if s <= arc[i + 1] or i == len(poly) - 2:
            L = max(arc[i + 1] - arc[i], 1e-9)
            t = min(max((s - arc[i]) / L, 0.0), 1.0)
            return poly[i] + t * (poly[i + 1] - poly[i]), \
                SY.unit(poly[i + 1] - poly[i])


def _candidates(D, g, poly, arc, s0, s1, d, fw_face=None):
    """Where along [s0, s1] a clip can hold the run: (s, P, c, member,
    kind, side, reach), each kept off the TS wiring, best first (the
    furthest along, then the shortest reach)."""
    out = []
    # (not within CORNER_GAP of a corner that turns the run: the clip's
    # bore is straight)
    corners = [arc[i] for i in range(1, len(poly) - 1)
               if float(SY.unit(poly[i] - poly[i - 1]) @ SY.unit(
                   poly[i + 1] - poly[i])) < math.cos(math.radians(25.0))]
    for s in np.arange(s0, s1 + 1e-6, 10.0):
        if any(abs(s - c_) < CORNER_GAP for c_ in corners):
            continue
        P, c = _at(poly, arc, float(s))
        for m in g.members:
            if m["name"] in NO_CLIP_MEMBERS:
                continue
            if _over_tsac(P, d):
                continue          # a clip on the TSAC's lid
            Q, ax = SY.closest_on(m, P)
            if fw_face is not None and (float(Q[0]) - fw_face + 2.5) * (
                    float(P[0]) - fw_face + 2.5) < 0 and abs(P[1]) < 300 \
                    and min(float(P[2]), float(Q[2])) < FW_Z_TOP[0]:
                continue          # a fin through the firewall
            L = float(np.linalg.norm(P - Q))
            ang = math.degrees(math.acos(min(1.0, abs(float(ax @ c)))))
            if L > FIN_REACH or L < m["od"] / 2.0 + d / 2.0 + 8.0:
                continue
            kind = "fin" if L >= max(FLAT_REACH, SY.FIN_MIN_REACH) \
                else "tab"
            if kind == "tab" and ang > FIN_ANGLE:
                continue
            if kind == "fin":
                need = d / 2 + 0.6 + SY.CLIP_T
                sgap = m["od"] / 2.0 + SY.WELD_GAP + SY.TAB_T + need
                if L <= sgap + 1.0:
                    continue
            sides = []
            for side in (1.0, -1.0):
                if kind == "fin":
                    e1 = (P - Q) / L
                    e2 = SY.unit(np.cross(ax, e1))
                    th = math.acos(sgap / L)
                    nf = math.cos(th) * e1 + side * math.sin(th) * e2
                    if abs(float(c @ nf)) > math.sin(math.radians(
                            FIN_TILT)):
                        continue      # the clip's bore would cross the run
                    foot = Q + nf * (m["od"] / 2.0)
                    # (not on a side tube's outboard face between the
                    # hoops: the side panels lie on it; a fin there met
                    # the rear side panel, cov2)
                    if 160.0 < float(Q[0]) < 1153.0 and abs(float(
                            foot[1])) > abs(float(Q[1])) + 2.0 and \
                            abs(float(Q[1])) > 200.0:
                        continue
                    pts = [foot + (P - foot) * t for t in np.linspace(
                        0, 1, 6)]
                else:
                    pts = [Q + (P - Q) * t for t in np.linspace(0, 1, 6)]
                sides.append((_ts_dist(D, pts), side))
            if not sides:
                continue
            gap, side = max(sides)
            if gap < TS_GAP:
                continue
            out.append((float(s), P, c, m["name"], kind, side, L))
        # the firewall's TS face (x fw_face) where the run lies along it
        # within a spacer's reach: a P-clip screwed through it
        if fw_face is not None and abs(float(c[0])) < 0.3 and \
                abs(float(P[1])) < 270.0 and 120.0 < float(P[2]) < 610.0:
            off = float(P[0]) - fw_face
            need = d / 2 + 0.6 + SY.CLIP_T
            if need + 0.5 < off < need + 30.0:
                out.append((float(s), P, c, "firewall", "firewall", 1.0,
                            off))
    out.sort(key=lambda x: (-x[0], x[6]))
    return out


FIN_TUBE_GAP = 4.0


def _fin_meets_tube(g, mname, P):
    """A fin from member mname out to the cable at P passes within
    FIN_TUBE_GAP of another tube (the plate, TAB_W wide, round its middle
    line from the tube's axis to P): on the rear plane widened to 290 a
    fin on the rear upper rail stood in the harness strut over it."""
    m = SY.member(g, mname)
    Q, _ = SY.closest_on(m, P)
    Q, P = np.asarray(Q, float), np.asarray(P, float)
    for k in np.linspace(0.0, 1.0, 9):
        X = Q + k * (P - Q)
        for o in g.members:
            if o["name"] == m["name"]:
                continue
            q, _ = SY.closest_on(o, X)
            if float(np.linalg.norm(X - q)) - o["od"] / 2.0 < \
                    FIN_TUBE_GAP + SY.TAB_W / 2.0:
                # (a tube the fin's root shares a node with is its own
                # joint: only past the root's first quarter)
                if k > 0.25:
                    return True
    return False


def clip_part(D, d):
    """The harness's P-clip set for a d mm bundle (fs_systems.clip's)."""
    CP = f"P-clip {d:.0f} mm"
    if CP not in D.parts:
        D.part(CP, "aluminum_6061_t6", SY.bought(
            "HellermannTyton", f"ALU series P-clip for {d:.0f} mm "
            "(ALU13C 211-15130 is the 17.5 mm one), the set on the car",
            None, "https://www.hellermanntyton.co.uk/products/alu13c/"
            "211-15130", "aluminium with a chloroprene liner, 8.4 g each "
            "(ALU13C); one part holds the set (each clip is placed at its "
            "own pose), so its mass is n x 8.4 g by override",
            verified=d < 18))
        D.parts[CP]["per_unit_g"] = 8.4
    return CP


def loom(D, g, info):
    """Declares the loom (Design.app_route, a tree): its ends' frames, its
    clips (fins or tabs on the frame, P-clips, their frames), the
    firewall's grommet, the via points between, the segments and the wire
    list. Returns its record."""
    ce = np.asarray(info["dash"]["display"]["connector_end"], float)
    cn = np.asarray(info["dash"]["display"]["normal"], float)
    acc = info["accelerator"]
    import fs_accumulator as A
    import fs_controls as C
    lvc = np.array([A.XW0 + 30.0, A.YO + 20.0, A.Z_FLOOR + 125.0])
    tsal = info["safety"]["tsal"]
    bl = info["safety"]["brake_light"]
    fw = C.firewall(g.lay)
    FW_Z_TOP[0] = float(fw["z_top"])
    x_gr = fw["x"] + (C.FW_INSULATOR + C.FW_AL) / 2.0   # the grommet's
    fw_face = fw["x"] + C.FW_INSULATOR + C.FW_AL        # its TS face
    # --- the ends: a Frame on each connector, its Z out along the run ------
    ends = {
        # the VCU's two sealed connectors on its +x end (unit_bodies; the
        # VCU 14 mm further forward on the plate, x 936, so its legs turn
        # up off the plugs in the 66 mm to the firewall: at x 950 the 53
        # mm left bent them on 25 mm against 41-47)
        "VCU A": ("VCU (AEM VCU200)", (1086.5, -143.3, 241.8), (1, 0, 0),
                  "AEM VCU"),
        "VCU B": ("VCU (AEM VCU200)", (1086.5, -46.7, 241.8), (1, 0, 0),
                  "AEM VCU"),
        # the fuse block's feed and returns, up out of its top
        "Fuse block": ("LV fuse and relay box", (1100.0, 40.0, 269.2),
                       (0, 0, 1), "fuse block"),
        # the AiM's 37-pin plug, 1 mm short of its end
        "Display": ("Display (AiM MXS 1.3 Strada)",
                    tuple(ce - 1.0 * cn), tuple(-cn), "AiM"),
        "APPS": ("APPS sensor (Variohm Euro-XPD-2832-836-214-911-00)",
                 tuple(acc["apps_connector"]), (0, 0, 1), "sensor"),
        # the TS junction box's LV receptacle, the loom leaving its plug
        # along -y
        "Junction box": ("TS junction box LV connector (Deutsch DT04-12PA)",
                         tuple(info["jb_lv"]["end"]),
                         tuple(info["jb_lv"]["dir"]), "Deutsch DT 90"),
        # the BOTS's contact block, its terminals ahead of its flap
        "BOTS": (SY.BOTS_PART, tuple(acc["bots"]["connector"]),
                 (-1, 0, 0), "isolator"),
        # the TSAC's DT04-12PA takes a DT06-12SA plug with Deutsch's 90
        # deg backshell (1011-248-1205, the 12-way plug's, Del City's
        # listing): the loom leaves it upward over the plug's end, where
        # a straight plug sent it outboard into the rear bay's diagonal
        # (a 54 mm bend needs 54 mm past the plug; the tube is 50 off)
        "TSAC": ({"ext": ["Accumulator", "TSAC box", "TSAC open",
                          "TSAC LV connector (Deutsch DT04-12PA)"]},
                 tuple(lvc + np.array([0.0, TSAC_BACKSHELL[0],
                                       TSAC_BACKSHELL[1]])), (0, 0, 1),
                 "Deutsch DT 90"),
        # between the two isolators' bodies, at their backs (the loom
        # comes to them from inboard: from the hoop's side it had to turn
        # back on itself, 17 mm)
        "Master switches": ("Master switch panel", (1263.0, -240.0, 470.0),
                            (0, 1, 0), "isolator"),
        # into the lamp's foot from under it, through its arm's shelf
        "TSAL": ("TSAL", tuple(tsal["lead"]), (0, 0, -1), "lamp"),
        # the lamp's lead out of its body's right-hand end (HELLA's slim
        # lamp has its 2-core lead at an end of its body), so the loom
        # comes to it level from the front: entered from above, beside
        # the last corner, the branch bent on 10 mm against 32
        "Brake light": ("Brake light (Hella 2DA 980 887-411, 24 V)",
                        (bl["x"][0] + 8.5, bl["y"][0] - 1.0,
                         (bl["z"][0] + bl["z"][1]) / 2.0), (0, -1, 0),
                        "lamp"),
    }
    # --- the tree: junctions (breakouts) and the runs between, as the
    # points it passes on the frame (via points) in order. Each run
    # (name, from, [points], to); a breakout's first two runs are its
    # trunk (the run passes straight through it).
    J = {
        # over the VCU's plugs (its legs turn up off them on 51 mm), the
        # trunk through it along the car: forward and through the
        # firewall
        "Plate junction": (1086.5, -95.0, 330.0),
        # beside the front hoop's leg, over the bulkhead's upper support
        # that the pedals' run follows
        "Dash junction": (200.0, -150.0, 375.0),
        # behind the firewall's grommet, the trunk on aft to the brake
        # light
        "Firewall junction": (1265.0, -100.0, 322.0),
        # over the TS cover, under the master switches, the run up through
        # the cover's pass (the hole the bodywork cuts round the loom,
        # fs_systems.write_bodywork_snapshot) and on up to them
        "Switch junction": (1265.0, -150.0, 432.0),
        # over the pedal box's right side: the APPS down, the BOTS across
        # over the master cylinders
        "Pedal junction": (-400.0 + C.PEDAL_DX, -150.0,
                           350.0 + C.PEDAL_DZ)}
    runs = [
        # the trunk forward, along the right of the cockpit: under the
        # seat's back, outboard of the seat's side and of the TS conduit
        # where it drops to the TS bay's front plate (x 640-760, held 15
        # mm off it), clear of the radiator's inner face (y 290)
        ("trunk forward", "Plate junction",
         [(1040.0, -120.0, 335.0), (960.0, -230.0, 312.0),
          (900.0, -262.0, 302.0), (840.0, -270.0, 300.0),
          (780.0, -275.0, 300.0), (470.0, -268.0, 300.0),
          (330.0, -256.0, 303.0), (300.0, -240.0, 307.0),
          (272.0, -200.0, 316.0)], "Dash junction"),
        # back through the firewall's grommet
        ("firewall", "Plate junction", [(x_gr, -80.0, 327.0)],
         "Firewall junction"),
        # the plate's legs: off the VCU's plugs, up to the junction
        ("vcu a", "Plate junction", [], "VCU A"),
        ("vcu b", "Plate junction", [], "VCU B"),
        ("fuse", "Plate junction", [], "Fuse block"),
        # forward: the dash up (the trunk on through the breakout, as it
        # arrives: up and inboard), the pedals down the footwell
        ("display", "Dash junction",
         [(170.0, -110.0, 410.0), (130.0, -50.0, 435.0)], "Display"),
        # (along the bulkhead's upper support, 60 mm over it: its fins)
        ("apps", "Dash junction",
         [(100.0, -195.0, 390.0), (-100.0, -200.0, 400.0),
          (-300.0, -200.0, 415.0)], "Pedal junction"),
        ("apps leg", "Pedal junction", [(-398.0 + C.PEDAL_DX, -140.0,
                                         235.0 + C.PEDAL_DZ)], "APPS"),
        # (along under the footwell's top diagonal, over the master
        # cylinders, down the bulkhead to the switch's back)
        ("bots", "Pedal junction",
         [(-470.0 + C.PEDAL_DX, -70.0, 350.0 + C.PEDAL_DZ),
          (-545.0 + C.PEDAL_DX, 15.0, 320.0 + C.PEDAL_DZ)], "BOTS"),
        # rear: aft to the brake light (the trunk), up the hoop to the
        # switches and the TSAL, across to the TSAC
        # (inboard of the rear upper rail and under it; its clips on the
        # tubes near it, not on the rail, which the TS cover lies on)
        ("brake light", "Firewall junction",
         [(1460.0, -228.0, 320.0), (1600.0, -215.0, 282.0),
          (1675.0, -165.0, 270.0), (1738.0, -150.0, 265.0)],
         "Brake light"),
        # (up through the TS cover's pass)
        ("switches", "Firewall junction", [PASS],
         "Switch junction"),
        # (across the firewall's TS face, 24 mm off it: clipped to it)
        ("tsac", "Firewall junction",
         [(1205.0, -60.0, 320.0), (1205.0, 180.0, 318.0),
          (1225.0, 240.0, 300.0)], "TSAC"),
        # (on up and out to the switches' backs: the trunk)
        ("master", "Switch junction", [], "Master switches"),
        # (aft from the master switches' junction over the TS cover to the
        # junction box's right wall, into its plug's backshell: over the
        # harness plane's right V, which on the rear plane widened to 290
        # crosses the straight run at z 425)
        ("junction box", "Switch junction", [(1355.0, -147.0, 455.0)],
         "Junction box"),
        # (up behind the main hoop's right leg over the firewall's top,
        # forward through the hoop between its leg and the V's right leg,
        # and up under the lamp's arm, ahead of the hoop)
        ("tsal", "Switch junction",
         [(1195.0, -205.0, 500.0), (1195.0, -195.0, 615.0),
          (1186.0, -175.0, 800.0), (1153.0, -150.0, 905.0),
          (1095.0, -125.0, 985.0)], "TSAL"),
    ]
    names = [r[0] for r in runs]
    hard_runs = {names.index(n) for n in HARD_RUNS}
    hard_points = {(names.index(n), i) for n, i in HARD_POINTS}
    runs = [r[1:] for r in runs]
    W = wires()
    # each run's wires: those whose path through the tree crosses it
    # (for its clips' size; the app sizes the loom itself)
    adj = {}
    for k, (a, pts, b) in enumerate(runs):
        adj.setdefault(a, []).append((b, k))
        adj.setdefault(b, []).append((a, k))

    def path(a, b):
        stack, seen = [(a, [])], {a}
        while stack:
            u, p = stack.pop()
            if u == b:
                return p
            for v, k in adj[u]:
                if v not in seen:
                    seen.add(v)
                    stack.append((v, p + [k]))
        raise SystemExit(f"loom: no path {a} -> {b}")
    run_types = {k: [] for k in range(len(runs))}
    for n, a, b, t, _ in W:
        for k in path(a, b):
            run_types[k].append(t)
    # --- the frames on the end parts ---------------------------------------
    node_list = []           # the route's nodes, in order
    for nm, (part, o, z, conn) in ends.items():
        d = bundle_mm(run_types[[k for k, r in enumerate(runs)
                                 if nm in (r[0], r[2])][0]])
        if isinstance(part, dict):
            D.ext_frame(part["ext"], part["ext"], f"loom {nm}", o, z,
                        d + 2.0)
            D.ext_frames[-1]["internal_mm"] = INTERNAL[conn]
            node_list.append({"stop": (part, f"loom {nm}"), "name": nm})
        else:
            f = D.frame(part, f"loom {nm}", o, z, d + 2.0)
            f["internal_mm"] = INTERNAL[conn]
            node_list.append({"stop": (part, f"loom {nm}"), "name": nm})
    for nm, p in J.items():
        node_list.append({"via": [float(v) for v in p], "name": nm})
    # the firewall's grommet: a stop on the firewall's TS-side sheet where
    # the trunk passes (its hole, fs_systems.firewall_crossings, takes the
    # grommet), along the car
    k_fw = names.index("firewall")
    d_fw = bundle_mm(run_types[k_fw])
    fw_ext = {"ext": ["Cockpit (car)", "Firewall aluminium (TS side)"],
              "ext_r": ["Cockpit (car)", "Firewall aluminium (TS side)"]}
    grommet = np.asarray(runs[k_fw][1][0], float)
    # (its Z along the trunk through it, J1 to J2: the hole is cut for a
    # run at an angle, firewall_crossings)
    D.ext_frame(fw_ext["ext"], fw_ext["ext_r"], "loom grommet", grommet,
                SY.unit(np.subtract(J["Firewall junction"],
                                    J["Plate junction"])), d_fw + 1.0)
    # --- the runs: their via points and their clips, in order -------------
    segments = []
    polylines = []
    clips = []
    skipped = []
    for k, (a, pts, b) in enumerate(runs):
        pa = np.asarray(J[a] if a in J else ends[a][1], float)
        pb = np.asarray(J[b] if b in J else ends[b][1], float)
        poly = [pa] + [np.asarray(p, float) for p in pts] + [pb]
        polylines.append([[float(v) for v in p] for p in poly])
        # the points in order along it: (s, kind, payload)
        seq = []
        s0 = 0.0
        rb = SLEEVE_BEND_RATIO * bundle_mm(run_types[k])
        for i, (p, q) in enumerate(zip(poly, poly[1:])):
            if 0 < i:
                a_in, a_out = poly[i] - poly[i - 1], poly[i + 1] - poly[i]
                li, lo = float(np.linalg.norm(a_in)), float(np.linalg.norm(a_out))
                turn = math.acos(max(-1.0, min(1.0, float(
                    a_in @ a_out) / max(li * lo, 1e-9))))
                stand = rb * (1.0 / max(math.cos(turn / 2.0), 0.2) - 1.0)
                rad = min(SOFT_K * stand, SOFT_MAX, SOFT_LEG * min(li, lo))
                # the room to the nearest frame tube's surface, less the
                # bundle's radius and a gap
                room = min(float(np.linalg.norm(
                    poly[i] - SY.closest_on(m, poly[i])[0])) - m["od"] / 2.0
                    for m in g.members)
                rad = min(rad, room - bundle_mm(run_types[k]) / 2.0
                          - SOFT_TUBE_GAP)
                if k in hard_runs or (k, i) in hard_points or rad < 1.0:
                    rad = 0.0
                if tuple(poly[i]) == tuple(PASS):
                    rad = PASS_R - bundle_mm(run_types[k]) / 2.0 - 2.0
                if k == k_fw:
                    seq.append((s0, "grommet", None))

                else:
                    seq.append((s0, "via", (poly[i], round(rad, 1))))
            s0 += float(np.linalg.norm(q - p))
        # the clip's size: a millimetre over the bundle, so the run may
        # curve a little through its 13 mm loop
        d = math.ceil(bundle_mm(run_types[k])) + 1
        P_ = [np.asarray(q, float) for q in poly]
        arc = _along(P_)
        total = arc[-1]
        # the clips: from the run's start, each the furthest that a tube
        # takes within CLIP_EVERY of the last support (CLIP_NEAR of a
        # breakout), until the end is within reach (CLIP_NEAR of a
        # breakout, CLIP_EVERY of a connector or the grommet)
        first = a in J
        last = 0.0
        # (a run off a breakout to a connector: what is left of
        # MAX_UNSUPPORTED past the breakout's nearest clip, CLIP_NEAR back)
        reach_end = CLIP_NEAR_END.get(b, CLIP_NEAR.get(b)) if b in J \
            else MAX_UNSUPPORTED - 20.0
        reach_first = reach_end - (CLIP_NEAR.get(a, 0.0)
                                   if a in J and b not in J else 0.0)
        # (and none within JUNCTION_GAP of a breakout at the run's end)
        total_c = total - (JUNCTION_GAP if b in J else 0.0)
        while k not in hard_runs and names[k] not in NO_CLIP_RUNS and \
                total - last > (reach_first if last == 0.0 else reach_end):
            if first:
                lo, hi = JUNCTION_GAP, min(CLIP_NEAR[a], total - END_GAP)
            else:
                lo, hi = last + CLIP_MIN_GAP, min(
                    last + CLIP_EVERY,
                    total_c if b in J else total - END_GAP)
            first = False
            placed = None
            for s, P, c, mname, kind, side, L in _candidates(
                    D, g, P_, arc, lo, hi, d, fw_face):
                fname = f"loom clip {len(clips) + 1}"
                if kind in ("fin", "tab") and mname.startswith(
                        "Rear upper rail"):
                    # (the TS cover lies on the rear upper rails: a clip's
                    # screw there came up through it)
                    skipped.append({"at": [round(float(v), 1) for v in P],
                                    "member": mname,
                                    "why": "the TS cover lies on it"})
                    continue
                if kind == "fin" and _fin_meets_tube(g, mname, P):
                    skipped.append({"at": [round(float(v), 1) for v in P],
                                    "member": mname,
                                    "why": "its fin meets another tube"})
                    continue
                try:
                    if kind == "fin":
                        P2, c2 = SY.fin_clip(D, g, mname, P, d, c, side=side,
                                             name=f"{fname} fin")
                    elif kind == "firewall":
                        cp_ = clip_part(D, d)
                        n_ = np.array([1.0, 0.0, 0.0])
                        SP_ = "Spacer 10 (harness clips)"
                        rr = SY.plate_clip(D, P, d, c, (fw_face, P[1], P[2]),
                                           n_, None, fname, cp_, None,
                                           D.parts[cp_]["per_unit_g"], SP_)
                        between = ([(SP_, "normal", rr["gap"] + 0.5)]
                                   if rr["gap"] > 0.3 else []) + [
                            ("Firewall aluminium (TS side)", "normal",
                             rr["gap"] + C.FW_AL + 0.5)]
                        D.pattern("car", {
                            "name": fname, "owner": cp_,
                            "between": between,
                            "mate": "Firewall insulator (FR4, driver side)",
                            "origin": [float(v) for v in rr["ear"]],
                            "z": [float(v) for v in -n_],
                            "x": [float(v) for v in rr["u"]],
                            "points": [(0.0, 0.0)], "size": "M5",
                            "std": "iso4762", "nut_std": "iso4032",
                            "washer_under_nut": True,
                            "owner_depth": SY.CLIP_T + 0.5,
                            "mate_depth": rr["gap"] + C.FW_AL + C.FW_INSULATOR + 0.5,
                            "head": "owner"})
                        P2, c2 = P, c
                    else:
                        Q, ax = SY.closest_on(SY.member(g, mname), P)
                        n = SY.perp(P - Q, ax)
                        SY.clip(D, g, mname, P, d, n, c, side=side,
                                name=f"{fname} tab")
                        P2, c2 = P, c
                except SystemExit as e:
                    skipped.append({"at": [round(float(v), 1) for v in P],
                                    "member": mname, "why": str(e)[:160]})
                    continue
                placed = (s, P2, c2, mname, kind, L, fname)
                break
            if placed is None:
                skipped.append({"run": names[k], "window_mm": [round(lo),
                                                               round(hi)],
                                "why": "no tube within reach"})
                last = hi
                continue
            s, P2, c2, mname, kind, L, fname = placed
            cp = f"P-clip {d:.0f} mm"
            D.frame(cp, fname, P2, c2, d + 1.2)
            clips.append({"name": fname, "part": cp, "member": mname,
                          "run": names[k], "kind": kind,
                          "at": [round(float(v), 1) for v in P2],
                          "reach_mm": round(L, 1), "d_mm": d,
                          "ts_gap_mm": round(_ts_dist(D, [P2]), 1)})
            seq.append((s, "clip", (cp, fname)))
            last = s
        # a corner a clip stands near is the clip's: the run passes the
        # clip along its bore, and a via a few mm off it folded the run
        cs = [x for x in seq if x[1] == "clip"]
        seq = [x for x in seq if x[1] != "via" or x[2][1] == 0.0 and (
            k in hard_runs) or all(
            abs(x[0] - c_[0]) > CLIP_VIA_GAP for c_ in cs)]
        seq.sort(key=lambda x: x[0])
        prev = a
        for i, (s, kind, x) in enumerate(seq):
            nm = f"{a} to {b} {i + 1}"
            if kind == "via":
                p, rad = x
                node = {"via": [float(v) for v in p], "name": nm}
                if rad > 0.0:
                    node["radius_mm"] = rad
                node_list.append(node)
            elif kind == "grommet":
                node_list.append({"stop": (fw_ext, "loom grommet"),
                                  "name": "Firewall grommet"})
                nm = "Firewall grommet"
            else:
                node_list.append({"stop": x, "name": nm})
            segments.append([prev, nm])
            prev = nm
        segments.append([prev, b])
    # a breakout's first two segments are its trunk: the runs are declared
    # trunk first, so each junction's first two are already its two
    # trunk runs (forward and through the firewall at the plate; forward
    # and to the pedals at the dash; the grommet and the brake light
    # behind the firewall; the hoop's run up at the switches)
    wl = [{"name": n, "from": a, "to": b, "type": t, "colour": c}
          for n, a, b, t, c in W]
    pts_all = [p for pl in polylines for p in pl]
    r = D.app_route(ROUTE, "cable", None, node_list, pts_all,
                    bundle_mm([t for _, _, _, t, _ in W]),
                    SY.bought("TE Connectivity (Raychem) / FLRY-B",
                              "the team's LV loom: FLRY-B wires in "
                              "DR-25-TW sleeve, built on the nail board",
                              None, None, "the app's: each wire's cut "
                              "length and the branches' mass (route "
                              "wires)", verified=False),
                    max_unsupported_mm=MAX_UNSUPPORTED)
    r["segments"] = segments
    r["wires"] = wl
    r["sleeve"] = SLEEVE
    r["fill"] = FILL
    r["polylines"] = polylines
    # the TS cover's pass for the rear run as before (the bodywork keeps
    # clear of it): the rear trunk's points between 300 and 480 high
    r["body_passes"] = [{"name": "LV rear trunk",
                         "points": [list(J["Firewall junction"]),
                                    list(PASS), list(J["Switch junction"]),
                                    list(ends["Master switches"][1])],
                         "r": PASS_R, "mirror": False},
                        ]
    D._loom = {"clips": clips, "clips_left_out": skipped,
               "wires": len(wl), "nodes": len(node_list),
               "segments": len(segments)}
    r["loom"] = D._loom
    return r
