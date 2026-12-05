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

Not modelled: the LV plate's own jumpers between its units, the BOTS and
the inertia switch's legs of the shutdown circuit, the cockpit's switch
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
INTERNAL = {"Deutsch DT": 15.0, "AEM VCU": 18.0, "fuse block": 25.0,
            "AiM": 12.0, "lamp": 30.0, "isolator": 40.0, "sensor": 10.0}
# (ESTIMATED: a connector's depth to its contacts, not off a drawing)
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
HARD_RUNS = (1,)
# and single points held: (run, point index along its polyline). The TSAC
# run's corner over the accumulator: soft, the run bent no tighter than
# its 54 mm (64 at 42 mm off the point) but swung into the side panel's
# tube by 3 mm (route_report's clearance against the frame: 42 mm soft
# -3.2, 20 -2.5, 10 -0.5, hard +1.3), so it stays where it was drawn and
# that branch bends on 39 mm
HARD_POINTS = {(9, 2)}

ROUTE = "LV harness"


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
    add(["TSAC 24V", "TSAC GND"], "Fuse block", "TSAC", "flry_b_2_5",
        "rt/br")
    add(["CAN2 H", "CAN2 L", "IMD OK", "AMS OK"], "VCU A", "TSAC",
        "flry_b_0_5", "ye/gn")
    add(["SDC TSAC IN", "SDC TSAC OUT"], "Fuse block", "TSAC",
        "flry_b_0_75", "or")
    # the master switches: the LVMS breaks the whole LV current (~19 A at
    # 26 V driving), the TSMS is in the shutdown circuit
    add(["LVMS IN", "LVMS OUT"], "Fuse block", "Master switches",
        "flry_b_2_5", "rt")
    add(["SDC TSMS IN", "SDC TSMS OUT"], "Fuse block", "Master switches",
        "flry_b_0_75", "or")
    # TSAL (EV 4.10.7) and the brake light (T 6.3): 24 V, ground, and the
    # VCU's switched line
    add(["TSAL 24V", "TSAL GND"], "Fuse block", "TSAL", "flry_b_0_75",
        "rt/br")
    add(["TSAL HV ACTIVE"], "VCU A", "TSAL", "flry_b_0_5", "vi")
    add(["BL 24V SW"], "VCU A", "Brake light", "flry_b_0_75", "rt/sw")
    add(["BL GND"], "Fuse block", "Brake light", "flry_b_0_75", "br")
    return W


def bundle_mm(types):
    """The app's bundle (route::Section::BundleMm): sqrt(sum od^2 / fill)
    plus the sleeve's two walls."""
    s = sum(OD[t] ** 2 for t in types)
    return math.sqrt(s / FILL) + 2.0 * SLEEVE_WALL


def loom(D, g, info):
    """Declares the loom (Design.app_route, a tree): its ends' frames, its
    clips (tabs, P-clips, their frames), the via points between, the
    segments and the wire list. Returns its record."""
    ce = np.asarray(info["dash"]["display"]["connector_end"], float)
    cn = np.asarray(info["dash"]["display"]["normal"], float)
    acc = info["accelerator"]
    import fs_accumulator as A
    lvc = np.array([A.XW0 + 30.0, A.YO + 20.0, A.Z_FLOOR + 125.0])
    tsal = info["safety"]["tsal"]
    # --- the ends: a Frame on each connector, its Z out along the run ------
    ends = {
        # the VCU's two sealed connectors on its +x end (unit_bodies)
        "VCU A": ("VCU (AEM VCU200)", (1121.5, -143.3, 241.8), (1, 0, 0),
                  "AEM VCU"),
        "VCU B": ("VCU (AEM VCU200)", (1121.5, -46.7, 241.8), (1, 0, 0),
                  "AEM VCU"),
        # the fuse block's feed and returns, up out of its top
        "Fuse block": ("LV fuse and relay box", (1100.0, 40.0, 269.2),
                       (0, 0, 1), "fuse block"),
        # the AiM's 37-pin plug, 1 mm short of its end
        "Display": ("Display (AiM MXS 1.3 Strada)",
                    tuple(ce - 1.0 * cn), tuple(-cn), "AiM"),
        "APPS": ("APPS sensor (Variohm Euro-XPD-2832-836-214-911-00)",
                 tuple(acc["apps_connector"]), (0, 0, 1), "sensor"),
        "TSAC": ({"ext": ["Accumulator", "TSAC box", "TSAC open",
                          "TSAC LV connector (Deutsch DT04-12PA)"]},
                 tuple(lvc), (0, 1, 0), "Deutsch DT"),
        # between the two isolators' bodies, at their backs
        "Master switches": ("Master switch panel", (1263.0, -240.0, 470.0),
                            (0, 1, 0), "isolator"),
        # into the lamp's foot from under it
        "TSAL": ("TSAL", (tsal["centre"][0] - 3.0, tsal["centre"][1],
                          tsal["z"][0] - 3.0), (0, 0, -1), "lamp"),
        "Brake light": ("Brake light (Hella 2DA 980 887-411, 24 V)",
                        (1739.0, -64.0, 284.0), (0, 0, 1), "lamp"),
    }
    # --- the tree: junctions (breakouts) and the runs between, as the
    # points it passes on the frame (via points) in order. Each run
    # [from, [points], to]; a breakout's first two runs are its trunk.
    # (the plate's junction ahead of the firewall, x 1174: its legs to the
    # VCU and the fuse block stay on the cockpit's side)
    J = {"Plate junction": (1150.0, -110.0, 300.0),
         "Dash junction": (205.0, -150.0, 380.0),
         "Firewall junction": (1195.0, -215.0, 300.0),
         "Switch junction": (1250.0, -265.0, 410.0)}
    runs = [
        # the trunk forward, along the right side of the cockpit
        ("Plate junction", [(1120.0, -125.0, 300.0), (1000.0, -215.0, 292.0),
                            (900.0, -238.0, 300.0), (760.0, -268.0, 300.0),
                            (640.0, -268.0, 300.0), (560.0, -240.0, 302.0),
                            (300.0, -240.0, 306.0), (272.0, -200.0, 316.0),
                            (240.0, -160.0, 360.0)], "Dash junction"),
        # back through the firewall: pinned on its line 2 mm short of x 1174,
        # on that line, so the run passes the grommet's hole the
        # snapshot cuts (fs_systems.firewall_crossings)
        ("Plate junction", [(1172.0, -110.0 - 105.0 * 22.0 / 45.0, 300.0)],
         "Firewall junction"),
        # the plate's legs
        # (the VCU's plugs face the firewall 53 mm away: each leg turns
        # back on itself in that gap, held off the firewall by a via)
        ("Plate junction", [(1152.0, -150.0, 262.0)], "VCU A"),
        ("Plate junction", [(1152.0, -60.0, 262.0)], "VCU B"),
        ("Plate junction", [], "Fuse block"),
        # forward: the dash up, the pedals down the footwell
        ("Dash junction", [(150.0, -150.0, 400.0), (-300.0, -195.0, 420.0),
                           (-420.0, -158.0, 300.0), (-424.0, -150.0, 200.0)],
         "APPS"),
        ("Dash junction", [(175.0, -90.0, 440.0),
                           (155.7, -20.0, 473.1)], "Display"),
        # rear: up the hoop to the switches and the TSAL, aft to the
        # brake light, across to the TSAC
        ("Firewall junction", [(1240.0, -265.0, 330.0)], "Switch junction"),
        ("Firewall junction", [(1300.0, -230.0, 300.0),
                               (1600.0, -190.0, 300.0),
                               (1700.0, -64.0, 290.0)], "Brake light"),
        ("Firewall junction", [(1215.0, 0.0, 310.0),
                               (lvc[0], 245.0, 300.0)], "TSAC"),
        ("Switch junction", [(1200.0, -200.0, 600.0),
                             (1180.0, -150.0, 1000.0),
                             (1180.0, 0.0, 1020.0)], "TSAL"),
        ("Switch junction", [(1288.0, -225.0, 450.0)], "Master switches"),
    ]
    # the clips: (run index, a point on that run's polyline, the tube its
    # tab is welded to[, the ear's side]), where the loom passes within
    # ~60 mm of a tube running along it that a tab can take. Tried and
    # left out: the SIS upper (it carries the TS conduit, and LV stays off
    # TS wiring), the SIS diagonals, the rear bay's diagonals and posts and
    # the rear top's cross (each crosses the run: the tab's nut lands in
    # the tube), the SIS front diagonal (its tab met the side panel
    # outboard, the seat inboard). So the loom fails clip_spacing: it wants
    # brackets of its own.
    clip_at = [
        (5, (-250.0, -190.0, 417.0), "Bulkhead support upper R"),
        (8, (1450.0, -210.0, 300.0), "Rear upper rail R"),
        (10, (1197.0, -192.0, 667.0), "MH plane V R"),
        (10, (1183.0, -158.0, 933.0), "Main hoop"),
    ]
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
                if k in HARD_RUNS or (k, i) in HARD_POINTS or rad < 1.0:
                    rad = 0.0
                seq.append((s0, "via", (poly[i], round(rad, 1))))
            s0 += float(np.linalg.norm(q - p))
        # the clip's size: a millimetre over the bundle, so the run may
        # curve a little through its 13 mm loop
        d = math.ceil(bundle_mm(run_types[k])) + 1
        for _, P, mname, *side_ in [c for c in clip_at if c[0] == k]:
            P = np.asarray(P, float)
            # where it falls along the polyline, and the run's direction
            best = None
            s0 = 0.0
            for p, q in zip(poly, poly[1:]):
                L = float(np.linalg.norm(q - p))
                t = float(np.clip((P - p) @ (q - p) / (L * L), 0, 1))
                dd = float(np.linalg.norm(p + t * (q - p) - P))
                if best is None or dd < best[0]:
                    best = (dd, s0 + t * L, SY.unit(q - p), p + t * (q - p))
                s0 += L
            _, s, cdir, P = best
            Q, ax = SY.closest_on(SY.member(g, mname), P)
            gap = float(np.linalg.norm(P - Q)) - SY.member(g, mname)["od"] / 2
            n = SY.perp(P - Q, ax)
            fname = f"loom clip {len(clips) + 1}"
            # the ear to whichever side its tab finds the tube; a clip no
            # tab can take is left out, and said so (the app's
            # clip_spacing then reads the longer run)
            placed, why = False, ""
            for side in (side_ or (1.0, -1.0)):
                try:
                    SY.clip(D, g, mname, P, d, n, cdir, side=side,
                            name=f"{fname} tab")
                    placed = True
                    break
                except SystemExit as e:
                    why = str(e)
            if not placed:
                skipped.append({"at": [round(float(v), 1) for v in P],
                                "member": mname, "why": why})
                continue
            cp = f"P-clip {d:.0f} mm"
            D.frame(cp, fname, P, cdir, d + 1.2)
            clips.append({"name": fname, "part": cp, "member": mname,
                          "at": [round(float(v), 1) for v in P],
                          "gap_mm": round(gap, 1), "d_mm": d})
            seq.append((s, "clip", (cp, fname)))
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
    # trunk runs (the forward and the rear trunk at the plate; the run
    # forward and to the pedals at the dash; ...)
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
                         "points": [[1195.0, -215.0, 300.0],
                                    [1240.0, -265.0, 330.0],
                                    [1250.0, -265.0, 410.0],
                                    [1288.0, -238.0, 460.0],
                                    [1288.0, -246.0, 475.0]],
                         "r": 7.0, "mirror": False}]
    D._loom = {"clips": clips, "clips_left_out": skipped, "wires": len(wl), "nodes": len(node_list),
               "segments": len(segments)}
    r["loom"] = D._loom
    return r
