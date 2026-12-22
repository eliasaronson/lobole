# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later
"""The low-voltage loom as ONE route of the car: a tree of FLRY-B wires in
a DR-25 sleeve (docs/assemblies/routing.md#branching,
#wires-and-bundles), from the LV plate (the VCU's two connectors and the
fuse block) forward to the dash and the pedals and back through the
firewall to the TSAC, the master switches, the TSAL and the brake light,
P-clipped to the frame where the app finds the sites (fs_clips).

What the app does with it: each branch's diameter is the bundle of the
wires through it, its bend is the sleeve's 6 x that, its body weighs its
wires' and sleeve's kg/m, and every wire's cut length is its path through
the tree plus the length inside its connectors. The generator states only
where the loom runs (the via points on the frame) and what wires it
carries; the lengths, the masses, the checks and where its clips go are
the app's.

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
INTERNAL = {"Deutsch DT": 15.0, "Deutsch DT 90": 55.0, "Deutsch HD": 22.0,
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
# and no nearer a frame tube than this, every point of the ball: a soft via
# moves to where the run bends least, whatever stands there (one at the TSAC
# branch's corner moved into the side panel's tube). The route's own 5 mm
# (stage_systems.ROUTE_CLEAR_DEFAULT_MM) steers the run clear of the bodies
# round it after that, by as much as its steering reaches
SOFT_TUBE_GAP = 3.0
# the runs whose points are where the run must pass, not corners
HARD_RUNS = ()
# and single points held: (run, point index along its polyline). The TSAC
# run's corner over the accumulator: soft, the run bent no tighter than
# its 54 mm (64 at 42 mm off the point) but swung into the side panel's
# tube by 3 mm (route_report's clearance against the frame: 42 mm soft
# -3.2, 20 -2.5, 10 -0.5, hard +1.3), so it stays where it was drawn and
# that branch bends on 39 mm
HARD_POINTS = set()

ROUTE = "LV harness"                   # the driver's side of the firewall
ROUTE_TS = "LV harness (TS side)"      # behind it
ROUTES = (ROUTE, ROUTE_TS)
# T 4.8.2: the loom passes the firewall through a bulkhead connector, not
# a grommet (the sleeve's inside, open, was a line of sight from the TS
# side to the driver): a jam-nut receptacle in the firewall, its wire end
# behind it, its plug on the driver's side. Deutsch HD 24-shell, 31 size-16
# contacts (13 A each; the LVMS's ~19 A on two each, paralleled in the
# backshells)
BH_PART = "LV bulkhead connector (Deutsch HD34-24-31PE, HD36-24-31SE)"
# the connector's two halves as loom ends: a circuit that crosses is a
# wire to the plug and its continuation from the receptacle
BH_SIDES = ("Firewall plug", "Firewall receptacle")
BH_YZ = (-95.0, 330.0)        # in line with the plate junction (the
#                               trunk runs straight through it to the plug)
BH_R = 19.0                   # the receptacle's shell through the panel
BH_FLANGE = (44.0, 3.0)       # its square flange (driver side), jam nut
BH_REAR = 25.0                # its wire end behind the TS face
BH_SHELL = 12.0               # its mating shell ahead of the flange
BH_PLUG = (21.0, 48.0)        # the plug: radius, length to its backshell
BH_MASS_G = 160.0             # ESTIMATED: the pair with their seals
# the loom's ends on each side of it
A_ENDS = ("VCU A", "VCU B", "Fuse block", "Display", "APPS", "BOTS")


def bulkhead_connector(D, g):
    """The connector through the firewall: its bodies, its hole (in
    D._firewall's list, stage_controls cuts it), its clamp to the
    firewall. Returns its two wire ends (point, Z out)."""
    import fs_controls as C
    import fs_shapes as SH
    fw = C.firewall(g.lay)
    xd = fw["x"]
    x0 = xd + C.FW_INSULATOR + C.FW_AL
    y, z = BH_YZ
    D.part(BH_PART, "aluminum_6061_t6", SY.bought(
        "TE Connectivity (Deutsch)", "HD34-24-31PE jam-nut receptacle "
        "through the firewall, HD36-24-31SE plug on the driver's side, "
        "size-16 contacts", BH_MASS_G, None, "envelope ESTIMATED from the "
        "series' drawings; mass ESTIMATED", verified=False),
        mass_g=BH_MASS_G)
    fl, ft = BH_FLANGE
    pr, pl = BH_PLUG
    # the receptacle: its shell from the mating face through the panel to
    # its wire end; its flange on the driver face, its jam nut on the TS
    D.body(BH_PART, SH.rev("receptacle", (xd - ft - BH_SHELL, y, z),
                           (1.0, 0.0, 0.0),
                           [(0.0, 0.0), (BH_R, 0.0),
                            (BH_R, x0 - xd + ft + BH_SHELL + BH_REAR),
                            (0.0, x0 - xd + ft + BH_SHELL + BH_REAR)]))
    D.body(BH_PART, SY.plate("flange", (xd - ft, y - fl / 2.0, z - fl / 2.0),
                             (0, 1, 0), (0, 0, 1), SY.rect(0, fl, 0, fl), ft,
                             [(fl / 2.0, fl / 2.0, 2 * BH_R)]))
    D.body(BH_PART, {"k": "plate", "name": "jam nut", "o": [x0, y, z],
                     "u": [0.0, 1.0, 0.0], "n": [1.0, 0.0, 0.0],
                     "poly": SH.hexagon(fl), "t": 5.0,
                     "holes": [(0.0, 0.0, 2 * BH_R)], "loops": []})
    # the plug, mated: its coupling ring over the receptacle's shell up to
    # the flange, its backshell behind
    D.body(BH_PART, SH.rev("plug", (xd - ft - pl, y, z), (1.0, 0.0, 0.0),
                           [(0.0, 0.0), (pr, 0.0), (pr, pl - BH_SHELL),
                            (0.0, pl - BH_SHELL)]))
    D._firewall_extra = getattr(D, "_firewall_extra", []) + [
        (float(y), float(z), 2 * BH_R, BH_PART)]
    D.joint("clamp", (BH_PART, (xd, y, z + BH_R + 1.5), "plane", None,
                      (1, 0, 0)),
            ({"ext": ["Cockpit (car)",
                      "Firewall insulator (FR4, driver side)"]},
             (xd, y, z + BH_R + 1.5), "plane", None, (-1, 0, 0)),
            "the bulkhead receptacle's flange drawn to the firewall by its "
            "jam nut")
    return {"plug": ((xd - ft - pl, y, z), (-1.0, 0.0, 0.0)),
            "receptacle": ((x0 + BH_REAR, y, z), (1.0, 0.0, 0.0))}


# Each wire's colour, base/stripe in DIN 72551's letters (sw black, br brown,
# rt red, ge yellow, gn green, bl blue, vi violet, gr grey, ws white, rs
# pink). The base says what a wire is: red a battery supply (12 or 24 V),
# brown a ground (DIN 72551's use of both), pink a sensor's 5 V, white a
# sensor's signal, yellow CAN high and green CAN low (SAE J1939-11), violet
# the shutdown circuit, blue a status line, black a lamp's line. The stripe
# says which: a ground carries its supply's. No two wires share one, and none
# is orange (T 11.1.6: the LVS must not use orange wiring; the shutdown
# circuit's were until round 26).
COLOUR = {
    "LVMS IN": "rt", "LVMS OUT": "rt/ws",
    "DASH 12V": "rt/ge", "DASH GND": "br/ge",
    "TSAC 24V": "rt/bl", "TSAC GND": "br/bl",
    "TSAL 24V": "rt/gr", "TSAL GND": "br/gr",
    "BL 24V SW": "rt/sw", "BL GND": "br/sw",
    "DL 24V": "rt/gn", "DL GND": "br/gn", "TSAL BOARD 24V": "rt/vi",
    "APPS1 5V": "rs/ws", "APPS1 SIG": "ws", "APPS1 GND": "br/ws",
    "APPS2 5V": "rs/sw", "APPS2 SIG": "ws/sw", "APPS2 GND": "br/rs",
    "BSPD I 5V": "rs/vi", "BSPD I SIG": "ws/vi", "BSPD I GND": "br/vi",
    "CAN1 H": "ge", "CAN1 L": "gn",
    "CAN2 H": "ge/sw", "CAN2 L": "gn/sw",
    "DL CAN H": "ge/bl", "DL CAN L": "gn/bl",
    "SDC TSAC IN": "vi", "SDC TSAC OUT": "vi/ws",
    "SDC TSMS IN": "vi/sw", "SDC TSMS OUT": "vi/ge",
    "SDC HVIL IN": "vi/bl", "SDC HVIL OUT": "vi/gn",
    "SDC BOTS IN": "vi/rt", "SDC BOTS OUT": "vi/br",
    "DISCH COIL": "vi/gr",
    "IMD OK": "bl", "AMS OK": "bl/ws",
    "TSAL RED": "sw/rt", "TSAL GREEN": "sw/gn",
}


def wires():
    """(circuit, from end, to end, wire type, colour): every circuit the
    loom carries, from the plate's end it starts at, each its own colour
    (COLOUR). A circuit across the firewall is one colour either side of
    the connector."""
    W = []

    def add(names, a, b, t):
        for n in names:
            W.append((n, a, b, t, COLOUR[n]))
    # dash: the AiM's CAN and its 12 V (through the DC-DC on the plate)
    add(["CAN1 H", "CAN1 L"], "VCU B", "Display", "flry_b_0_5")
    add(["DASH 12V", "DASH GND"], "Fuse block", "Display", "flry_b_0_75")
    # pedals: two APPS (5 V, signal, ground each: T 11.8, two sensors)
    for k in (1, 2):
        add([f"APPS{k} 5V", f"APPS{k} SIG", f"APPS{k} GND"], "VCU B",
            "APPS", "flry_b_0_35")
    # TSAC: its electronics' and fans' 24 V (~10 A), the AMS CAN, the IMD
    # and AMS status, the shutdown circuit through it (to the AIRs)
    # (1.5 mm2 since cov2: the fans' 10 A; 2.5 left the fuse block's leg
    # no bend for the BSPD's and the BOTS's lines)
    add(["TSAC 24V", "TSAC GND"], "Fuse block", "TSAC", "flry_b_1_5")
    add(["CAN2 H", "CAN2 L", "IMD OK", "AMS OK"], "VCU A", "TSAC",
        "flry_b_0_5")
    # (the shutdown circuit's loop and the lamps' lines 0.5 mm2 since cov2:
    # ~1 A in the loop, under 0.5 A a lamp; the fuse block's leg had no
    # bend left for the BOTS's two)
    add(["SDC TSAC IN", "SDC TSAC OUT"], "Fuse block", "TSAC",
        "flry_b_0_5")
    # the master switches: the LVMS breaks the whole LV current (~19 A at
    # 26 V driving), the TSMS is in the shutdown circuit
    add(["LVMS IN", "LVMS OUT"], "Fuse block", "Master switches",
        "flry_b_2_5")
    add(["SDC TSMS IN", "SDC TSMS OUT"], "Fuse block", "Master switches",
        "flry_b_0_5")
    # TSAL (EV 4.10.7) and the brake light (T 6.3): 24 V, ground, and the
    # VCU's switched line
    add(["TSAL 24V", "TSAL GND"], "Fuse block", "TSAL", "flry_b_0_5")
    # the lamp's red from the red detection board in the junction box
    # (EV 4.10.2, 4.10.4), its green from the AMS master in the TSAC (EV
    # 4.10.3): hard-wired, no software (EV 4.10.9). (It took a VCU output,
    # "TSAL HV ACTIVE", until the junction box's LV side was wired.)
    add(["TSAL RED"], "Junction box", "TSAL", "flry_b_0_5")
    add(["TSAL GREEN"], "TSAC", "TSAL", "flry_b_0_5")
    add(["BL 24V SW"], "VCU A", "Brake light", "flry_b_0_75")
    add(["BL GND"], "Fuse block", "Brake light", "flry_b_0_5")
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
        "flry_b_0_5")
    add(["DISCH COIL"], "Master switches", "Junction box", "flry_b_0_5")
    # (its return on DL GND: 12 ways)
    add(["DL 24V", "DL GND", "TSAL BOARD 24V"], "Master switches",
        "Junction box", "flry_b_0_75")
    add(["DL CAN H", "DL CAN L"], "TSAC", "Junction box", "flry_b_0_5")
    # (the AMS CAN, spliced at the breakout)
    add(["BSPD I 5V", "BSPD I GND", "BSPD I SIG"], "Fuse block",
        "Junction box", "flry_b_0_35")
    # the BOTS (T 6.2.1): its NC contact in the shutdown circuit
    add(["SDC BOTS IN", "SDC BOTS OUT"], "Fuse block", "BOTS",
        "flry_b_0_5")
    if len({c for *_, c in W}) != len(W) or len(W) != len(COLOUR):
        raise ValueError("a loom wire without a colour of its own: "
                         f"{sorted(c for *_, c in W)}")
    return W


def bundle_mm(types):
    """The app's bundle (route::Section::BundleMm): sqrt(sum od^2 / fill)
    plus the sleeve's two walls."""
    s = sum(OD[t] ** 2 for t in types)
    return math.sqrt(s / FILL) + 2.0 * SLEEVE_WALL


def loom(D, g, info):
    """Declares the loom (Design.app_route, a tree): its ends' frames, the
    firewall's grommet, the via points between, the segments and the wire
    list (its clips are placed on the built car: fs_clips). Returns its
    record."""
    ce = np.asarray(info["dash"]["display"]["connector_end"], float)
    cn = np.asarray(info["dash"]["display"]["normal"], float)
    acc = info["accelerator"]
    import fs_accumulator as A
    import fs_controls as C
    lvc = np.array([A.XW0 + 30.0, A.YO + 20.0, A.Z_FLOOR + 125.0])
    tsal = info["safety"]["tsal"]
    bl = info["safety"]["brake_light"]
    bh = bulkhead_connector(D, g)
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
        "Fuse block": ("LV fuse and relay box",
                       (1100.0, 40.0, D._lv_tops["LV fuse and relay box"]),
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
        # into the lamp's foot from behind it, over the stays that leave
        # the post under it
        "TSAL": ("TSAL", tuple(tsal["lead"]), tuple(tsal["lead_dir"]),
                 "lamp"),
        # the lamp's lead out of its body's right-hand end (HELLA's slim
        # lamp has its 2-core lead at an end of its body), so the loom
        # comes to it level from the front: entered from above, beside
        # the last corner, the branch bent on 10 mm against 32
        # the bulkhead connector through the firewall: the plug's
        # backshell (driver side), the receptacle's wire end (TS side)
        "Firewall plug": (BH_PART, bh["plug"][0], bh["plug"][1],
                          "Deutsch HD"),
        "Firewall receptacle": (BH_PART, bh["receptacle"][0],
                                bh["receptacle"][1], "Deutsch HD"),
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
        # ahead of the VCU's plugs (its legs turn up off them, either
        # side of the firewall connector's plug, and come forward into
        # it), the trunk through it along the car: forward and back to
        # the firewall connector
        "Plate junction": (1040.0, -95.0, 330.0),
        # beside the front hoop's leg, over the bulkhead's upper support
        # that the pedals' run follows
        "Dash junction": (200.0, -150.0, 375.0),
        # behind the firewall's bulkhead connector, the trunk on aft to
        # the brake light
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
        # (out of the junction straight along the car, in line with the
        # firewall connector's plug behind it: the trunk passes straight
        # through the junction, which a turn there doubled back on)
        ("trunk forward", "Plate junction",
         [(990.0, -95.0, 330.0), (960.0, -230.0, 312.0),
          (900.0, -262.0, 302.0), (840.0, -270.0, 300.0),
          (780.0, -275.0, 300.0), (470.0, -268.0, 300.0),
          (330.0, -256.0, 303.0), (300.0, -240.0, 307.0),
          (272.0, -200.0, 316.0)], "Dash junction"),
        # back to the firewall's bulkhead connector's plug
        ("firewall plug", "Plate junction", [], "Firewall plug"),
        # the plate's legs: off the VCU's plugs, up either side of the
        # connector's plug (its body 1122-1158 at |y + 95| < 21: over the
        # plugs, the legs turned into it) and forward to the junction
        ("vcu a", "Plate junction", [(1112.0, -160.0, 295.0)], "VCU A"),
        ("vcu b", "Plate junction", [(1112.0, -30.0, 295.0)], "VCU B"),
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
        # behind the firewall (ROUTE_TS): from the connector's receptacle,
        # aft to the brake light (the trunk), up the hoop to the
        # switches and the TSAL, across to the TSAC
        ("firewall receptacle", "Firewall receptacle", [],
         "Firewall junction"),
        # (inboard of the rear upper rail and under it; its clips on the
        # tubes near it, not on the rail, which the TS cover lies on)
        ("brake light", "Firewall junction",
         [(1460.0, -228.0, 320.0), (1600.0, -215.0, 282.0),
          (1675.0, -165.0, 270.0),
          # (the lamp's end, its plug, at |y| 142.5 since it is HELLA's 283
          # mm: the run comes into it from outboard)
          (bl["x"][0] + 8.5, bl["y"][0] - 28.0, 262.0)],
         "Brake light"),
        # (up through the TS cover's pass)
        ("switches", "Firewall junction", [PASS],
         "Switch junction"),
        # (across the firewall's TS face, 24 mm off it: clipped to it)
        ("tsac", "Firewall junction",
         [(1205.0, -60.0, 320.0), (1205.0, 180.0, 318.0),
          (1225.0, 240.0, 300.0)], "TSAC"),
        # (on up and out to the switches' backs: the trunk, under the
        # right harness strut, which crosses over it 12 mm under the
        # switches' backs: straight up to them the run stood in the
        # strut once its node moved outboard of the belt's anchor)
        ("master", "Switch junction", [(1264.0, -190.0, 448.0)],
         "Master switches"),
        # (aft from the master switches' junction over the TS cover to the
        # junction box's right wall, into its plug's backshell: over the
        # harness plane's right V, which on the rear plane widened to 290
        # crosses the straight run at z 425)
        ("junction box", "Switch junction", [(1355.0, -147.0, 455.0)],
         "Junction box"),
        # (up behind the main hoop's right leg over the firewall's top,
        # on up along the leg, then inboard over the right top stay and
        # forward into the lamp's lead behind the top post)
        ("tsal", "Switch junction",
         [(1195.0, -205.0, 500.0), (1195.0, -195.0, 615.0),
          (1190.0, -185.0, 800.0), (1192.0, -160.0, 930.0),
          (1225.0, -75.0, 1035.0)], "TSAL"),
    ]
    W = wires()
    out = None
    D._loom = {}
    for rname in ROUTES:
        side_a = rname == ROUTE
        rr = [r for r in runs if (r[1] in A_ENDS or r[3] in A_ENDS or
                                  "Plate junction" in (r[1], r[3]) or
                                  "Dash junction" in (r[1], r[3]) or
                                  "Pedal junction" in (r[1], r[3]))
              == side_a]
        ww = []
        for n, a, b, t, c in W:
            ina, inb = a in A_ENDS, b in A_ENDS
            if ina and inb:
                if side_a:
                    ww.append((n, a, b, t, c))
            elif not ina and not inb:
                if not side_a:
                    ww.append((n, a, b, t, c))
            elif side_a:
                ww.append((n, a if ina else "Firewall plug",
                           b if inb else "Firewall plug", t, c))
            else:
                ww.append((n, "Firewall receptacle" if ina else a,
                           "Firewall receptacle" if inb else b, t, c))
        used = {x for r in rr for x in (r[1], r[3])}
        r = _one_route(D, g, rname, rr,
                       {k_: v for k_, v in ends.items() if k_ in used},
                       {k_: v for k_, v in J.items() if k_ in used}, ww)
        if not side_a:
            # the TS cover's pass for the rear run as before (the
            # bodywork keeps clear of it): the rear trunk's points between
            # 300 and 480 high
            r["body_passes"] = [{"name": "LV rear trunk",
                                 "points": [list(J["Firewall junction"]),
                                            list(PASS),
                                            list(J["Switch junction"]),
                                            list(ends["Master switches"][1])],
                                 "r": PASS_R, "mirror": False}]
        D._loom[rname] = r["loom"]
        out = out or r
    return out


def _one_route(D, g, route, runs, ends, J, W):
    """One of the loom's two trees (its runs, ends, junctions and wires):
    its ends' frames, the via points, the segments and the wire list, as
    Design.app_route. Returns the route."""
    names = [r[0] for r in runs]
    hard_runs = {names.index(n) for n in HARD_RUNS}
    hard_points = {(names.index(n), i) for n, i in HARD_POINTS}
    runs = [r[1:] for r in runs]
    # each run's wires: those whose path through the tree crosses it
    # (for its ends' bores and its bends' radius; the app sizes the loom
    # itself)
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
    # --- the runs: their via points, in order -------------------------------
    segments = []
    polylines = []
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
                seq.append((s0, "via", (poly[i], round(rad, 1))))
            s0 += float(np.linalg.norm(q - p))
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
            else:
                node_list.append({"stop": x, "name": nm})
            segments.append([prev, nm])
            prev = nm
        segments.append([prev, b])
    # a breakout's first two segments are its trunk: the runs are declared
    # trunk first, so each junction's first two are already its two
    # trunk runs (forward and through the firewall at the plate; forward
    # and to the pedals at the dash; the receptacle's run and the brake
    # light behind the firewall; the hoop's run up at the switches)
    wl = [{"name": n, "from": a, "to": b, "type": t, "colour": c}
          for n, a, b, t, c in W]
    pts_all = [p for pl in polylines for p in pl]
    r = D.app_route(route, "cable", None, node_list, pts_all,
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
    loom = {"wires": len(wl), "nodes": len(node_list),
            "segments": len(segments)}
    r["loom"] = loom
    return r
