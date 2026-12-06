# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Phase 7 of the Formula Student EV (docs/plans/formula-student-ev.md):
controls and cockpit, designed here and built by stage_controls.py.

  - steering: the wheel (where fs_spec / fs_templates.steering_wheel put
    it), a quick release, an upper column on a bearing hung from the front
    hoop, two U-joints in a W (equal angles in one plane: the second
    cancels the first's speed fluctuation) and the pinion into the
    suspension's rack (its centre from fs_hardpoints' tie rod inner
    points); the pinion sized for the rack travel at lock;
  - the pedal box: brake and accelerator on one pivot line, a balance bar,
    two master cylinders as datasheet envelopes; the pedal ratio sized
    from the line pressure the corner phase reports (scratch/fs_ev/
    corner.json) and the master cylinder's bore;
  - the seat (a shell round Percy), the firewall (two layers between the
    driver and the accumulator, T 4.8.7), the head restraint (T 5.7.2).

Coordinates are fs_spec's: x rearward from the front axle, y to the
driver's left, z up from the road; mm, N, MPa.
"""
import json
import math
import os

import fs_spec as S
import fs_templates as T

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
CORNER_JSON = os.path.join(ROOT, "scratch", "fs_ev", "corner.json")
HARDPOINTS_JSON = os.path.join(HERE, "fs_hardpoints.json")

# --- materials -------------------------------------------------------------
AL7075 = {"young_gpa": 71.7, "poisson": 0.33, "density_kg_m3": 2810.0,
          "yield_mpa": 503.0}     # 7075-T6 plate (ASM Handbook / MatWeb)
AL6061 = {"young_gpa": 68.9, "poisson": 0.33, "density_kg_m3": 2700.0,
          "yield_mpa": 276.0}     # 6061-T6
STEEL_4130 = {"young_gpa": 205.0, "poisson": 0.29, "density_kg_m3": 7850.0,
              "yield_mpa": 435.0}  # 4130 normalised (ASM)

# --- rule numbers checked here --------------------------------------------
NONCRUSH_MIN = 25.0          # T 3.20.1: behind the AIP
BRAKE_PEDAL_N = 2000.0       # T 6.1.10
HEAD_RESTRAINT_N = 890.0     # T 5.7.3
HR_PAD_MIN = 40.0            # T 5.7.2: padding thickness
HR_AREA_MIN = 150.0          # T 5.7.2: a 150 x 150 rectangle
HR_GAP_MAX = 25.0            # T 5.7.2 / T 4.3.4: helmet to the restraint
HR_EDGE_MIN = 50.0           # T 5.7.2: the helmet's contact point from
#                              any edge of the pad
FIREWALL_ABOVE_HELMET = 100.0   # T 4.8.2: up to 100 mm above the helmet's
#                                 bottom
FIREWALL_AL_MIN = 0.5        # T 4.8.7: TS side, aluminium
WHEEL_BEHIND_FH_MAX = 250.0  # T 2.8.6


def percy():
    return T.percy()


def rack_centre():
    """The rack's centre (x, z) and its ends' half-length, from the
    suspension's tie rod inner points (fs_hardpoints.json, read as data;
    the suspension phase owns them)."""
    with open(HARDPOINTS_JSON) as fh:
        hp = json.load(fh)
    tri = hp["PICKUPS"]["front"]["left"]["tie_rod_inner"]
    lock = hp["ACHIEVED"]["front"]["detail"]["rack_travel_lock_mm"]
    import fs_hardpoints as H
    det = hp["ACHIEVED"]["front"]["detail"]
    return {"x": tri[0], "z": tri[2], "half": tri[1],
            "travel_lock_mm": lock, "inner_lock_deg": H.STEER_LOCK_DEG,
            "outer_lock_deg": det.get("outer_at_lock_deg")}


def brake_line_bar():
    """The line pressure the corner phase sized its caliper for, at 1.5 g
    (scratch/fs_ev/corner.json brake.line_bar)."""
    with open(CORNER_JSON) as fh:
        c = json.load(fh)
    return float(c["brake"]["line_bar"]), c["brake"]


# --- steering ------------------------------------------------------------------
PINION_MODULE = 1.5          # a design choice: a common FS rack module
PINION_TEETH = 24            # -> 36 mm pitch diameter, 113.1 mm of rack a
#                              turn. The rack's lock travel grew 29.2 ->
#                              34.8 mm when it moved to x 85 (the corner
#                              round): the 20-tooth pinion took the wheel
#                              to 133 deg at lock (ratio 5.7:1 to the mean
#                              road wheel), past the ~120 deg a driver
#                              turns without moving a hand on the grips at
#                              the hairpin; 24 teeth hold the 111 deg (4.8:1)
#                              of the first round, for 20 % more wheel
#                              torque per rack force (radius 18 vs 15 mm)
STEER_HANDS_MAX_DEG = 120.0  # the wheel angle at lock a driver turns
#                              with both hands on the grips (a design
#                              limit, stated)
UPPER_LEN = 120.0            # wheel centre to the upper U-joint: quick
#                              release (35), hub (25), the column bearing
#                              (40), half the U-joint (20)
PINION_STUB = 75.0           # rack axis to the lower U-joint: the rack
#                              housing's radius (20), the pinion's bearing
#                              housing (35), half the joint (20)
UJ_D, UJ_LEN = 40.0, 64.0    # 3/4-in needle-bearing U-joint envelope (an
#                              estimate of the class, not a fetched
#                              datasheet)
UJ_MAX_DEG = 35.0            # a needle-bearing U-joint's operating limit
#                              (design limit; vendors list 30-40 deg)
COLUMN = (22.0, 2.0)         # upper column tube, 4130 (OD, wall)
SHAFT = (19.05, 1.65)        # intermediate shaft, 4130 (3/4 x 0.065)
PINION_SHAFT_D = 17.0
COLUMN_SUPPORT_T = 4.0       # the column's bearing carrier and hanger,
#                              steel plate
COLUMN_HANGER_Y = -98.0      # the hanger's face (it reaches to y - T):
#                              outboard of the display (|y| <= 85), inboard
#                              of the cowl's TS-off lamp (y -113 and out)
BEARING_D, BEARING_LEN = 42.0, 22.0   # the column's support bearing
#                                       housing (a 6003-2RS, 17 x 35 x 10,
#                                       in a 3.5 mm wall)
PINION_HOUSING_D = 48.0      # inside T 4.2's 50 mm steering band (the
#                              36 mm pinion's 39 mm tip circle in it)
QR_D, QR_LEN = 64.0, 57.7    # quick release: XAP ME0001 (3-point, 7075,
#                              dia 64 x 57.7, 115 g; store.xap.fr), T 2.8.5
QR_PCD, QR_BOLT_HOLE = 50.8, 6.6          # its 3 x M6 into the wheel's plate
QR_BOLT_ANGLES = [math.radians(a) for a in (90.0, 210.0, 330.0)]
WHEEL_PLATE_D, WHEEL_PLATE_T = 236.0, 5.0   # the centre plate (CFRP)
STEER_BAND = 25.0            # T 4.2.1 (Fig. 11): the hatched band, 50 mm
#                              wide on the centreline, where steering
#                              parts may cross the cross-section template


def unit_xz(deg_below):
    a = math.radians(deg_below)
    return (-math.cos(a), -math.sin(a))     # forward and down


def steering(p=None):
    """The column's geometry in the centre plane: the wheel, the two
    U-joints in a W (the intermediate shaft alpha steeper than the upper
    column, the pinion shaft alpha steeper again), solved so the upper
    length and the pinion stub are as set and the pinion meets the
    rack's centre."""
    p = p or percy()
    w = T.steering_wheel(p)
    W = w["centre"]
    rc = rack_centre()
    Rk = (rc["x"], rc["z"])
    th1 = S.WHEEL_TILT_DEG        # the wheel's axis is as far below the
    #                               horizontal as its plane is from vertical

    def miss(alpha):
        u1, u2, u3 = (unit_xz(th1), unit_xz(th1 + alpha),
                      unit_xz(th1 + 2 * alpha))
        # W + a u1 + b u2 + c u3 = Rk  ->  b from the x row, residual in z
        rx = Rk[0] - W[0] - UPPER_LEN * u1[0] - PINION_STUB * u3[0]
        b = rx / u2[0]
        rz = Rk[1] - W[1] - UPPER_LEN * u1[1] - PINION_STUB * u3[1] \
            - b * u2[1]
        return rz, b
    lo, hi = 1.0, 60.0
    for _ in range(80):
        mid = (lo + hi) / 2.0
        if miss(lo)[0] * miss(mid)[0] <= 0:
            hi = mid
        else:
            lo = mid
    alpha = (lo + hi) / 2.0
    _, b = miss(alpha)
    u1, u2, u3 = (unit_xz(th1), unit_xz(th1 + alpha),
                  unit_xz(th1 + 2 * alpha))
    J1 = (W[0] + UPPER_LEN * u1[0], W[1] + UPPER_LEN * u1[1])
    J2 = (J1[0] + b * u2[0], J1[1] + b * u2[1])
    end = (J2[0] + PINION_STUB * u3[0], J2[1] + PINION_STUB * u3[1])
    pitch_d = PINION_MODULE * PINION_TEETH
    per_rev = math.pi * pitch_d
    lock_deg = rc["travel_lock_mm"] / per_rev * 360.0
    return {"wheel": w, "W": W, "J1": J1, "J2": J2, "rack": Rk,
            "pinion_end": end, "alpha_deg": alpha, "inter_len": b,
            "u1": u1, "u2": u2, "u3": u3, "theta_deg": (th1, th1 + alpha,
                                                       th1 + 2 * alpha),
            "pinion": {"module": PINION_MODULE, "teeth": PINION_TEETH,
                       "pitch_d_mm": pitch_d, "rack_mm_per_rev": per_rev},
            "rack_travel_lock_mm": rc["travel_lock_mm"],
            "wheel_lock_deg": lock_deg,
            "lock_to_lock_deg": 2.0 * lock_deg,
            "road_wheel_lock_deg": {"inner": rc["inner_lock_deg"],
                                    "outer": rc["outer_lock_deg"]},
            "ratio": lock_deg / ((rc["inner_lock_deg"] + (
                rc["outer_lock_deg"] or rc["inner_lock_deg"])) / 2.0),
            "bearing_at": (W[0] + 85.0 * u1[0], W[1] + 85.0 * u1[1])}


# bodies whose material is not their part's (applied after the part's)
BODY_MATERIALS = {
    "Steering column": {"Column bearing housing": "aluminum_6061_t6",
                        "Pinion housing": "aluminum_6061_t6"},
}


def body_materials(d, part):
    """Apply BODY_MATERIALS to the active part's bodies by name."""
    over = BODY_MATERIALS.get(part)
    if not over:
        return 0
    n = 0
    for i, b in enumerate(d.call("list_elements")["bodies"]):
        m = over.get(b.get("name"))
        if m:
            d.call("set_material", body=i, material=m)
            n += 1
    return n


# --- pedals ----------------------------------------------------------------
# The pedal box as braced to the bulkhead (README "Mass round 2"): studied
# at FoS 2.0 under T 6.1.10 and 0.34 kg lighter than the unbraced box,
# which reads FoS 0.67. The front right brake line runs across the tray
# behind the braces' feet (fs_brakes.FR_X), not along its front edge
# where they stand. False builds the unbraced box.
PEDAL_BOX_BRACED = True
TRAY_T = 4.0 if PEDAL_BOX_BRACED else 6.0   # pedal tray, 6061-T6 plate on
#                              its tabs inboard of the lower rails
TRAY_TOP = 6.0               # its top this far over the rails' tops (the
#                              6 mm plate's): the pivot, the pedals and
#                              what the systems bolt to it stay put
# T 6.1.10's 2 kN on the pad, 146 mm over the tray, tips the pedal box
# forward with 290 N m, and the tray's four bolts (on the rails, 160-190 mm
# beside the box) took it through a plate: the tray study read FoS 0.28 on
# the 6 mm tray as built until the mass round 2 (23 mm at the bracket's
# top). The bracket's top is now braced to the bulkhead's bottom tube: a
# 6061-T6 tube from each of its top corners down to the tray's front edge,
# welded there over a bolt into a tab on the bulkhead tube, near its
# corner nodes. The forward push then goes down the braces, not through
# the tray, and the tray can be 4 mm.
MC_BRACE = {"od": 16.0, "wall": 1.5}     # 6061-T6 tube
MC_BRACE_TOP_Z = 180.0       # where the braces meet the bracket: lower than
#                              its top, so they lean further forward (46
#                              deg off level, not 58): more of their force
#                              holds the push, less lifts the box
MC_BRACKET_T = 6.0           # the MC bracket (6061-T6; 6 until the mass
#                              round 2): it spans between the braces and
#                              the clevises under the cylinders' 8.4 kN
# the braces' feet and the tray's front bolts: straight ahead of the
# braces' tops (each brace in a plane along the car: none of its force goes
# sideways), on the bulkhead's bottom tube; the bulkhead diagonal rises off
# it at y -145, 150 mm over it at y -9
# (mc_brace_ys, below the pedal's constants)
FRONT_BOLT_IN = 9.6          # the front bolts behind the tray's front edge
#                              (1.6 d of an M6 to the edge)
BRACE_FOOT_IN = 13.0         # the brace's axis meets the pad's middle this
#                              far behind the tray's front edge: its
#                              plugged end's tilted face then stays inside
#                              the pad and the tray (at 9.6 it reached the
#                              bulkhead tube's rear face)
BRACE_PLUG = 12.0            # the brace's foot: a solid 6061 plug this long
# each front bolt beside its brace's foot, outboard of it (under the foot
# its head stood in the brace's plugged end), the pad round both
FRONT_BOLT_DY = 16.0
BRACE_PAD = (32.0, 56.0, 5.0)   # each brace's foot: a 6061 pad welded on
#                                 the tray over its front bolt (x, y, z;
#                                 the bolt through both): the brace's
#                                 1.5 kN into a 5 mm plate at a tube's end
#                                 read 270 MPa there without it
MC_GUSSET_T = 6.0            # (unused unless MC_GUSSET_L: the bracket's
MC_GUSSET_L = 0.0            # gussets ahead of it, tried before the braces)
MC_GUSSET_H = 70.0
TRAY_HALF = 190.0            # on the rails (y 186-199 there)
TRAY_FRONT_HALF = 160.0      # its first 40 mm: inside the diagonals that
#                              leave the bulkhead's bottom corners
PIVOT_ABOVE_TRAY = 22.0      # the pivot's axis over the tray (its clevis)
PIVOT_BEHIND_FACE = -30.0    # pivot 30 mm AHEAD of the pad face in x: the
#                              arm leans back toward the driver
BAR_ABOVE_PIVOT = 30.0       # the balance bar over the pivot: the least
#                              that leaves a 6 mm web between the pivot's
#                              12 mm bore (r 6 + 7 boss wall) and the bar's
#                              boss (r 7 + 4): 6 + 7 + 7 + 4 + 6 = 30
PEDAL_W = 16.0               # the brake pedal's width (y), 7075-T6
ARM_HALF = 13.0              # the arm's half-depth in side view
PAD = (70.0, 100.0, 8.0)     # pad width (y), height (z), thickness
PIVOT_BORE, BAR_BORE = 12.0, 14.0
BRAKE_Y, THROTTLE_Y = 45.0, -85.0    # right foot on the throttle (-y is
#                                       the driver's right)
MC_SPACING = 2.50 * 25.4     # the two master cylinders' axes, across the
#                              balance bar: the Tilton 72-250 bar's clevises
#                              are 2.50 in apart, and the cylinders must sit
#                              within 0.1 in of that (Tilton's 600-series
#                              balance bar sheet); 70 mm until round 4
BALANCE_BAR = {"name": "Tilton 72-250 balance bar assembly (3/8-24 bar, "
               "5/16-24 clevises, 2.50 in centres)", "shaft_d_mm": 9.525,
               "sleeve_od_mm": 14.0, "clevis_mm": (26.0, 12.0, 16.0),
               "source": "Tilton balance bar chart (Merlin Motorsport's "
               "copy, tilton600seriesbalancebars.pdf); the sleeve's OD is "
               "the pedal's 14 mm bar bore (an ESTIMATE of the bearing "
               "tube's)"}
MC_PART = "Master cylinder"          # each placed twice (one per circuit)
RES_PART = "Brake reservoir"
RES_HOSE_PART = "Brake reservoir hose"
BAR_PART = "Balance bar"
TWICE = (MC_PART, RES_PART, RES_HOSE_PART)   # built at the first MC, the
#                                              second placed MC_SPACING over
MC_PN = {0.625: "76-625", 0.7: "76-700", 0.75: "76-750", 0.8125: "76-812",
         0.875: "76-875", 0.9375: "76-937", 1.0: "76-1000"}
def second_placement(pn):
    """The second circuit's placement of a TWICE part (built at the first
    cylinder, y = BRAKE_Y - MC_SPACING / 2): the reservoir and its hose
    moved MC_SPACING across; the cylinder the first one's mirror image
    about its own vertical plane (its flange's bolt pair, turned 30 deg
    off upright, puts the lower bolt outboard on both sides: on the
    inboard side the second one's met the brake pedal's pivot bolt)."""
    y1 = BRAKE_Y - MC_SPACING / 2.0
    if pn == MC_PART:
        return {"position": [0.0, 2.0 * y1 + MC_SPACING, 0.0],
                "mirror": True}
    return {"position": [0.0, MC_SPACING, 0.0]}


SHELF_Z = (172.0, 175.0)     # the reservoirs' shelf on the MC bracket's
#                              front face (its top: the reservoirs' feet)
PEDAL_FORCE_TARGET = 450.0   # N, the most a driver should push for the
#                              1.5 g stop (a design choice; the 2 kN rule
#                              case is the abuse load)
# Tilton 76-series master cylinder (installation sheet 98-1236, Tilton
# Engineering, scratch/fs_ev/vendor/tilton76/): flange mount, 2 bolts on a
# 2.25 in pattern, -4AN inlet, -3AN outlets at the rear and on top. The
# sheet gives no body dimensions: the envelope below is an ESTIMATE of
# the series (body ~32 mm across, ~100 mm ahead of the flange).
MC = {"name": "Tilton 76-series (flange mount, remote reservoir)",
      "bolt_spacing_mm": 2.25 * 25.4, "body_d_mm": 32.0,
      "body_ahead_of_flange_mm": 100.0, "plug_mm": 8.0,
      "flange_mm": (75.0, 40.0, 6.0),
      "bores_in": (0.625, 0.700, 0.750, 0.8125, 0.875, 0.9375, 1.0),
      "source": "Tilton 98-1236 installation sheet (mounting); body "
                "envelope estimated"}
NONCRUSH_DESIGN = 8.0        # the MC's front 8 mm more than 25 behind the
#                              AIP: a master cylinder 10 mm forward FAILS
#                              T 3.20.1 (the negative control)
RESERVOIR = (36.0, 60.0)     # remote reservoir, Tilton 72-577 class
#                              envelope (diameter, height; estimate)
RES_HOSE_OD = 9.0            # -4AN feed hose, reservoir to the MC's inlet
MC_INLET_BEHIND_FRONT = 85.0  # the MC's -4AN inlet on its top, this far
#                               behind its front (ESTIMATE: the 98-1236
#                               sheet draws it near the flange)
MC_OUTLET_BEHIND_FRONT = 20.0  # its -3AN top outlet (the end port is
#                               plugged: a fitting there would stand
#                               ahead of the bulkhead's rear plane, T 3.20.1)


def pedals(L):
    """The pedal box from the frame's layout L (fs_frame.layout()): the
    pivot, the pad, the bar, the master cylinders and the pedal ratio."""
    r = T.TUBE_R
    aip_x = L["x_bulkhead"] - r                  # the AIP: on the bulkhead
    #                                              tubes' front face
    bulk_rear = L["x_bulkhead"] + r              # T 3.20.1: rearward of it
    tray_top = L["lowest_inside"] + TRAY_TOP     # over the lower rails' tops
    tray = {"x": (bulk_rear + 2.0, S.PEDAL_FACE_X + 20.0),
            "z": (tray_top - TRAY_T, tray_top)}
    # in plan: narrow at the front, where the footwell's first diagonals
    # rise off the bulkhead's bottom corners (they cross the rails' tops
    # there), full width on the rails behind
    x0, x1 = tray["x"]
    tray["plan"] = [(x0, -TRAY_FRONT_HALF), (x0 + 40.0, -TRAY_FRONT_HALF),
                    (x0 + 60.0, -TRAY_HALF), (x1, -TRAY_HALF),
                    (x1, TRAY_HALF), (x0 + 60.0, TRAY_HALF),
                    (x0 + 40.0, TRAY_FRONT_HALF), (x0, TRAY_FRONT_HALF)]
    piv = (S.PEDAL_FACE_X + PIVOT_BEHIND_FACE,
           tray["z"][1] + PIVOT_ABOVE_TRAY)
    face = (S.PEDAL_FACE_X, S.PEDAL_FACE_Z)
    p = percy()
    hip = p["hip"]
    fd = (face[0] - hip[0], face[1] - hip[1])
    n = math.hypot(*fd)
    fdir = (fd[0] / n, fd[1] / n)                # the foot's push
    arm_drv = abs((face[0] - piv[0]) * fdir[1] - (face[1] - piv[1])
                  * fdir[0])
    bar_z = piv[1] + BAR_ABOVE_PIVOT
    # the bar sits mid-way across the arm at its height (the arm tapers
    # and leans: its centre there is not on the pivot-pad line)
    xs = []
    poly = pedal_outline(piv, face)
    for i in range(len(poly)):
        (x1, z1), (x2, z2) = poly[i], poly[(i + 1) % len(poly)]
        if (z1 - bar_z) * (z2 - bar_z) < 0:
            xs.append(x1 + (x2 - x1) * (bar_z - z1) / (z2 - z1))
    bar = ((min(xs) + max(xs)) / 2.0, bar_z)
    bar_wall = (max(xs) - min(xs) - BAR_BORE) / 2.0
    ratio = arm_drv / BAR_ABOVE_PIVOT            # the MC axes are
    #                                              horizontal at bar height
    bar_p, brake = brake_line_bar()
    rows = []
    for b_in in MC["bores_in"]:
        a = math.pi / 4.0 * (b_in * 25.4) ** 2
        f = 2.0 * bar_p * 0.1 * a / ratio        # two MCs, one each circuit
        rows.append({"bore_in": b_in, "area_mm2": round(a, 1),
                     "pedal_n_at_1_5g": round(f, 1)})
    # the largest bore (shortest pedal travel for the calipers' fluid)
    # whose pedal force at 1.5 g is within the target
    pick = max((rw for rw in rows if rw["pedal_n_at_1_5g"]
                <= PEDAL_FORCE_TARGET), key=lambda rw: rw["bore_in"])
    a = pick["area_mm2"]
    mc_front = aip_x + NONCRUSH_MIN + NONCRUSH_DESIGN
    flange = mc_front + MC["plug_mm"] + MC["body_ahead_of_flange_mm"]
    p2k = BRAKE_PEDAL_N * ratio / 2.0 / a        # MPa in each circuit
    return {"aip_x": aip_x, "bulkhead_rear_x": bulk_rear, "tray": tray,
            "pivot": piv, "face": face, "foot_dir": fdir, "bar": bar,
            "arm_driver_mm": arm_drv, "arm_mc_mm": BAR_ABOVE_PIVOT,
            "ratio": ratio, "line_bar_1_5g": bar_p, "bar_wall_mm": bar_wall, "bore_rows": rows,
            "bore_in": pick["bore_in"], "bore_area_mm2": a,
            "pedal_n_1_5g": pick["pedal_n_at_1_5g"],
            "line_bar_at_2kn": round(p2k * 10.0, 1),
            "mc_front_x": mc_front, "mc_flange_x": flange,
            "mc_bracket_x": (flange - MC_BRACKET_T, flange),
            # the bracket's gussets, ahead of it: at its two edges and
            # between the cylinders (y0, y1 each), clear of the cylinders'
            # bodies and the reservoirs' hoses
            "mc_gussets": [(yy - MC_GUSSET_T / 2.0, yy + MC_GUSSET_T / 2.0)
                           for yy in (BRAKE_Y - MC_SPACING / 2.0 - 30.0
                                      + MC_GUSSET_T / 2.0, BRAKE_Y,
                                      BRAKE_Y + MC_SPACING / 2.0 + 30.0
                                      - MC_GUSSET_T / 2.0)]
            if MC_GUSSET_L > 0 else [],
            # the bracket's braces: from its top corners (inside by the
            # tube's radius, run into the plate from its middle) to the
            # tray's front edge over each front bolt
            # (each tube through the bracket, its end 7 mm behind the
            # rear face and welded both sides: an inclined end inside the
            # plate left slivers the mesher refused)
            "mc_braces": [] if not PEDAL_BOX_BRACED else [
                ((flange + 7.0, yb, MC_BRACE_TOP_Z),
                           (tray["x"][0] + BRACE_FOOT_IN, yf,
                            tray["z"][1] + BRACE_PAD[2] / 2.0))
                          for yb, yf in zip(mc_brace_ys(), mc_brace_ys())],
            "tray_front_bolts": [(tray["x"][0] + FRONT_BOLT_IN,
                                  yf + (FRONT_BOLT_DY if yf > BRAKE_Y
                                        else -FRONT_BOLT_DY))
                                 for yf in mc_brace_ys()]
            if PEDAL_BOX_BRACED else [],
            "tray_pockets": tray_pockets(tray, flange, piv)
            if PEDAL_BOX_BRACED else [],
            "mc_ys": (BRAKE_Y - MC_SPACING / 2.0, BRAKE_Y + MC_SPACING / 2.0),
            "noncrush_gap_mm": mc_front - aip_x,
            "corner_brake": brake}


POCKET_MARGIN = 10.0   # a pocket's edge from anything standing on the tray
POCKET_R = 6.0         # its corners (a 12 mm cutter)
HEEL_BAND = 25.0       # the tray's rear edge left whole: the heels
FRONT_BAND = 40.0      # and its front: the brake lines' clip, the braces'
#                        feet and the front bolts


def tray_pockets(tray, flange, piv):
    """The tray's lightening pockets, through, where its study reads it
    lightly loaded and nothing stands on it (x0, x1, y0, y1 each): behind
    the MC bracket on either side of the brake pedal's clevises, and ahead
    of the bracket between its edges. Clear of the clevises (theirs and
    the throttle's) and the bracket's welds by POCKET_MARGIN, of the
    systems' parts (fs_systems.accelerator: the APPS bracket right of the
    throttle, the stop ahead of it, the BSE manifold left of the box), of
    the bolts, and of the bands front and rear."""
    m, w = POCKET_MARGIN, 5.0                  # stage_controls.WELD_LEG
    x0, x1 = tray["x"]
    behind = (flange + w + m, x1 - HEEL_BAND)
    clev = PEDAL_W / 2 + 2.0 + 3.0 + 3.0       # a clevis's outer face
    edge = MC_SPACING / 2.0 + 30.0             # the bracket's half width
    return [
        # behind the bracket, left of the brake clevises, to the left
        # rail's bolts' margin
        (behind[0], behind[1], BRAKE_Y + clev + w + m, TRAY_HALF - 30.0),
        # behind it, between the throttle's clevises and the brake's
        (behind[0], behind[1], THROTTLE_Y + clev + w + m,
         BRAKE_Y - clev - w - m),
        # ahead of it, between its edges
        (x0 + FRONT_BAND, flange - MC_BRACKET_T - w - m,
         BRAKE_Y - edge + m, BRAKE_Y + edge - m)]


def mc_brace_ys():
    """The braces' y: inside the MC bracket's edges by the tube's radius."""
    return (BRAKE_Y - MC_SPACING / 2.0 - 30.0 + MC_BRACE["od"] / 2.0,
            BRAKE_Y + MC_SPACING / 2.0 + 30.0 - MC_BRACE["od"] / 2.0)


def clevis_x(pd, which):
    """A pivot clevis's x span: 15 mm either side of the pivot; the brake
    pedal's run forward to the MC bracket's rear face and are welded to
    it, so the cylinders' push on the bracket and the pivot's reaction on
    the clevises (8.4 and 6.4 kN in T 6.1.10's case, 30 mm apart in
    height) close through the plates and not through the tray (the tray
    study read 1300 MPa with the clevises standing free of the bracket)."""
    px = pd["pivot"][0]
    if which == "brake" and PEDAL_BOX_BRACED:
        return (pd["mc_bracket_x"][1], px + 15.0)
    return (px - 15.0, px + 15.0)


def pedal_outline(pv, face, bar=None):
    """A pedal's side profile: a tapered arm from a round boss at the
    pivot (13 mm half-depth) to the pad's back face (24 mm deep there), as
    a polygon."""
    px, pz = pv
    fx, fz = face[0] - PAD[2] + 2.0, face[1]   # the arm's line ends here
    dx, dz = fx - px, fz - pz
    L = math.hypot(dx, dz)
    ux, uz = dx / L, dz / L
    nx, nz = -uz, ux
    # the boss: a half circle behind the pivot, then the two sides
    pts = [(px + ARM_HALF * (math.cos(a) * nx - math.sin(a) * ux),
            pz + ARM_HALF * (math.cos(a) * nz - math.sin(a) * uz))
           for a in [math.pi * k / 8.0 for k in range(0, 9)]]
    # the top: into the pad's back face (2 mm, so the union has volume),
    # 24 mm deep in front of it, over most of the pad's height
    bx = face[0] - PAD[2]
    pts += [(bx + 2.0, face[1] - 40.0), (bx + 2.0, face[1] + 35.0),
            (bx - 22.0, face[1] + 35.0)]
    return pts


# --- seat ------------------------------------------------------------------
SEAT_W_OUT = 245.0           # half-width, outer, at most: inside the lower
#                              rails (y ~266 at the seat) less their radius
#                              and 8; seat_half_width narrows it to the
#                              frame round the seat (the SIS diagonals come
#                              in to y 248 at the pan's front edge)
SEAT_FRAME_GAP = 8.0         # the seat's side walls clear every frame tube
#                              by this much (a hand between for the fitting)
SEAT_FRONT_X_BACK = 250.0    # the seat pan's front edge, ahead of the hip
#                              (mid-thigh)
SEAT_TOP_Z = 650.0           # the back's top: past Percy's shoulder top,
#                              unless the firewall comes first (seat())
SEAT_FW_GAP = 5.0            # the back's top this far ahead of the
#                              firewall's driver-side face
SEAT_SIDE_Z = 300.0          # the side walls' top (hip and lower ribs)
SEAT_SKIN, SEAT_FOAM = 2.0, 8.0   # S.SEAT_SHELL_MM = 10: composite + foam
SEAT_FOAM_KG_M3 = 40.0       # a seat foam (EPP / PU), density assumed


def seat(p=None, g=None, x_firewall=None):
    """The seat's side profile: its inner surface tangent to Percy's hip
    circle at the bottom and to both circles along the back (the T 4.3.4
    placement), the shell 10 mm (fs_spec.SEAT_SHELL_MM) outside it."""
    p = p or percy()
    a = math.radians(S.SEAT_BACK_DEG)
    up = (math.sin(a), math.cos(a))           # hip -> shoulder
    back_n = (math.cos(a), -math.sin(a))      # rearward normal of the back
    r = p["r_small"]
    hip = p["hip"]
    t = S.SEAT_SHELL_MM
    z_in = p["seat_bottom_z"]

    def back_point(off, z):
        """On the back line offset `off` from the hip-shoulder line, at
        height z."""
        bx = hip[0] + off * back_n[0]
        bz = hip[1] + off * back_n[1]
        s = (z - bz) / up[1]
        return (bx + s * up[0], z)
    x0 = hip[0] - SEAT_FRONT_X_BACK
    # at 50 deg the back reaches the firewall before Percy's shoulder top:
    # its top is where the outer face is SEAT_FW_GAP ahead of it
    z_top = SEAT_TOP_Z
    if x_firewall is not None:
        bx = hip[0] + (r + t) * back_n[0]
        bz = hip[1] + (r + t) * back_n[1]
        z_fw = bz + (x_firewall - SEAT_FW_GAP - bx) / up[0] * up[1]
        z_top = min(z_top, z_fw)
    inner = [(x0, z_in), back_point(r, z_in), back_point(r, z_top)]
    outer = [(x0, z_in - t), back_point(r + t, z_in - t),
             back_point(r + t, z_top)]
    profile = [inner[0], inner[1], inner[2], outer[2], outer[1], outer[0]]
    side = [outer[0], outer[1], back_point(r + t, SEAT_SIDE_Z),
            (x0, SEAT_SIDE_Z)]
    out = {"profile": profile, "side": side, "inner": inner,
           "outer": outer, "lowest_z": z_in - t, "half_width": SEAT_W_OUT,
           "top_z": z_top, "shoulder_top_z": p["shoulder"][1] + r}
    if g is not None:
        out["half_width"] = seat_half_width(g, out)
    return out


def seat_half_width(g, se, step=10.0):
    """The widest the seat can be (<= SEAT_W_OUT) with every point of its
    side view, at its outer half-width, SEAT_FRAME_GAP clear of every frame
    tube. The shell is one extrusion across the car, so the narrowest
    place along it sets the width."""
    pts = []
    for poly in (se["profile"], se["side"]):
        xs = [q[0] for q in poly]
        zs = [q[1] for q in poly]
        x = min(xs)
        while x <= max(xs):
            z = min(zs)
            while z <= max(zs):
                if _inside((x, z), poly):
                    pts.append((x, z))
                z += step
            x += step
        pts.extend(poly)

    lo_x = min(q[0] for q in pts) - 60.0
    hi_x = max(q[0] for q in pts) + 60.0
    segs = [(m["points"][i], m["points"][i + 1], m["od"] / 2.0)
            for m in g.members
            if max(q[0] for q in m["points"]) > lo_x
            and min(q[0] for q in m["points"]) < hi_x
            for i in range(len(m["points"]) - 1)]

    z_pan = se["lowest_z"]

    def clear(w):
        for a, b, r in segs:
            ab = [b[k] - a[k] for k in range(3)]
            ll = sum(c * c for c in ab) or 1e-12
            for x, z in pts:
                for y in (w, -w):
                    p = (x, y, z)
                    t = max(0.0, min(1.0, sum((p[k] - a[k]) * ab[k]
                                              for k in range(3)) / ll))
                    q = [a[k] + t * ab[k] for k in range(3)]
                    # the pan's underside sits ON the seat cross and the
                    # floor (touching); everything above it keeps the gap
                    gap = SEAT_FRAME_GAP if z > z_pan + 1.0 else -0.5
                    if math.dist(p, q) < r + gap:
                        return False
        return True
    w = SEAT_W_OUT
    while w > 150.0 and not clear(w):
        w -= 1.0
    return w


# --- firewall ----------------------------------------------------------------
FW_STANDOFF = 5.0            # behind the main hoop's rear surface
FW_INSULATOR = 1.5           # driver side: 1.5 mm FR4 (UL94 V-0, not CFRP,
#                              T 4.8.7; a 4 mm screwdriver at 250 N is the
#                              test, not modelled)
FW_AL = 0.5                  # TS side: 0.5 mm aluminium (T 4.8.7 minimum)
FW_GROMMET = 3.0             # radial gap round a tube through it (sealed
#                              by a grommet, T 4.8.6 spirit)
DRIVER_HALF_W = 250.0        # half the driver's breadth for the line of
#                              sight check (a 95th percentile male's
#                              shoulder breadth is ~0.5 m: an assumption
#                              stated, the template is 2D)


def firewall_rays(L, outline, x_fw, n=9):
    """T 4.8.2: every straight line from the accumulator to the driver
    (below 100 mm over the helmet's bottom) must hit the firewall. Rays
    from a grid on the TSAC box's front and top faces to Percy's circles
    (spread across DRIVER_HALF_W) are crossed with the firewall's plane;
    returns how many there were, the highest crossing and whether every
    one landed inside the outline."""
    p = L["percy"]
    acc = L["accumulator"]
    z_cut = p["head"][1] - p["r_head"] + FIREWALL_ABOVE_HELMET
    drv = []
    for k, rr in (("hip", p["r_small"]), ("shoulder", p["r_small"]),
                  ("head", p["r_head"])):
        cx, cz = p[k]
        for j in range(24):
            a = 2 * math.pi * j / 24
            q = (cx + rr * math.cos(a), cz + rr * math.sin(a))
            if q[1] <= z_cut:
                for y in (-DRIVER_HALF_W, 0.0, DRIVER_HALF_W):
                    drv.append((q[0], y, q[1]))
    src = []
    (x0, x1), (y0, y1), (z0, z1) = acc["x"], acc["y"], acc["z"]
    for i in range(n):
        for j in range(n):
            fy = y0 + (y1 - y0) * i / (n - 1)
            fz = z0 + (z1 - z0) * j / (n - 1)
            fx = x0 + (x1 - x0) * j / (n - 1)
            src.append((x0, fy, fz))          # front face
            src.append((fx, fy, z1))          # top face
    # the TS parts over the TSAC: the junction box and the HVD's plug on
    # it (fs_hv; every TS part's lines are stage_systems' check, this is
    # what sets the firewall's height)
    for (bx0, bx1), (by0, by1), (bz0, bz1) in ts_boxes_over_tsac():
        for i in range(n):
            for j in range(n):
                fy = by0 + (by1 - by0) * i / (n - 1)
                fx = bx0 + (bx1 - bx0) * j / (n - 1)
                src.append((fx, fy, bz1))     # its top
                src.append((bx0, fy, bz0 + (bz1 - bz0) * j / (n - 1)))
    worst_z, miss = -1e9, 0
    for s in src:
        for q in drv:
            if q[0] >= x_fw:
                continue
            t = (x_fw - s[0]) / (q[0] - s[0])
            yc = s[1] + t * (q[1] - s[1])
            zc = s[2] + t * (q[2] - s[2])
            worst_z = max(worst_z, zc)
            if not _inside((yc, zc), outline):
                miss += 1
    return {"rays": len(src) * len(drv), "highest_crossing_z": worst_z,
            "missed": miss, "driver_cut_z": z_cut}


def ts_boxes_over_tsac():
    """The boxes (x, y, z ranges) of the TS parts that stand over the
    TSAC behind the main hoop: the TS junction box with its lid and the
    HVD's plug on it (fs_hv.firewall_sources)."""
    import fs_hv
    return fs_hv.firewall_sources()


def _inside(pt, poly):
    x, y = pt
    c = False
    for i in range(len(poly)):
        (x1, y1), (x2, y2) = poly[i], poly[(i + 1) % len(poly)]
        if (y1 > y) != (y2 > y) and \
                x < (x2 - x1) * (y - y1) / (y2 - y1) + x1:
            c = not c
    return c


def firewall_outline(L, z_top, hoop_half_foot=300.0, knee_z=430.0,
                     half_top=160.0, z_hoop_top=None):
    """The firewall in front view (y, z): from the lower rails up the main
    hoop's legs (its centreline, so in front view it overlaps the hoop
    tube and seals against it) to z_top."""
    z_ht = z_hoop_top or L["z_mh_top"]
    zb = L["z_floor"]

    def half_at(z):
        if z <= knee_z:
            return hoop_half_foot
        return hoop_half_foot - (hoop_half_foot - half_top) * \
            (z - knee_z) / (z_ht - knee_z)
    h = half_at(z_top)
    return [(-hoop_half_foot, zb), (hoop_half_foot, zb),
            (hoop_half_foot, knee_z), (h, z_top), (-h, z_top),
            (-hoop_half_foot, knee_z)]


def firewall(L):
    """The firewall's place and height: as low as T 4.8.2's line of sight
    allows, plus 20 mm."""
    x_fw = L["x_mh"] + S.TUBE["main_hoop"][0] / 2.0 + FW_STANDOFF
    probe = firewall_outline(L, 1100.0)
    r0 = firewall_rays(L, probe, x_fw)
    z_top = math.ceil(r0["highest_crossing_z"] + 20.0)
    out = firewall_outline(L, z_top)
    r1 = firewall_rays(L, out, x_fw)
    return {"x": x_fw, "z_top": z_top, "outline": out, "rays": r1,
            "layers": {"insulator_mm": FW_INSULATOR, "al_mm": FW_AL}}


# --- head restraint ------------------------------------------------------
HR_PAD = (200.0, 180.0)      # pad width (y) x height (z): over T 5.7.2's
#                              150 x 150, the helmet's point 90/100 mm from
#                              the edges (>= 50)
HR_PLATE_T = 4.0             # backing plate, 6061-T6 (3 mm yielded under
#                              T 5.7.3's 890 N at the pad's top: FoS 0.66)
HR_PLATE_GROW = 10.0         # the plate 10 mm past the pad on every side
HR_BRACKET = (40.0, 140.0)   # two stand-off blocks (y, z) on the main
#                              hoop's V legs, 15 mm deep (fs_spec stack),
#                              clamped along 140 mm of each leg (25 mm tall
#                              ones left the plate a 90 mm lever: FoS 0.66)


def head_restraint(L, v_legs, leg_od=None):
    """The pad, its plate and two brackets onto the main hoop's V legs.
    `v_legs`: [(y, z) of each leg's centre at the restraint's height];
    the brackets reach the legs' front face (leg_od: their tube)."""
    p = L["percy"]
    hr = L["head_restraint"]
    zc = hr["z"]
    pad = {"x": (hr["pad_face_x"], hr["pad_face_x"] + HR_PAD_MIN),
           "y": (-HR_PAD[0] / 2.0, HR_PAD[0] / 2.0),
           "z": (zc - HR_PAD[1] / 2.0, zc + HR_PAD[1] / 2.0)}
    px = pad["x"][1]
    # the plate reaches over both stand-offs: the main hoop's V legs are
    # at |y| ~160 at the helmet's height now, outside the pad's 100 (a
    # plate the pad's size left the stand-offs beside it, unjoined: the
    # 890 N study had nothing holding the plate and never converged)
    yl = max(abs(y) for y, _ in v_legs) + HR_BRACKET[0] / 2.0
    plate = {"x": (px, px + HR_PLATE_T),
             "y": (min(pad["y"][0] - HR_PLATE_GROW, -yl),
                   max(pad["y"][1] + HR_PLATE_GROW, yl)),
             "z": (pad["z"][0] - HR_PLATE_GROW, pad["z"][1] + HR_PLATE_GROW)}
    hoop_front = L["x_mh"] - (leg_od or S.TUBE["main_hoop"][0]) / 2.0
    brackets = []
    for (y, z) in v_legs:
        brackets.append({"x": (plate["x"][1], hoop_front),
                         "y": (y - HR_BRACKET[0] / 2.0,
                               y + HR_BRACKET[0] / 2.0),
                         "z": (zc - HR_BRACKET[1] / 2.0,
                               zc + HR_BRACKET[1] / 2.0)})
    helmet_back = p["head"][0] + p["r_head"]
    contact = (p["head"][0] + p["r_head"], 0.0, p["head"][1])
    edge = min(contact[1] - pad["y"][0], pad["y"][1] - contact[1],
               contact[2] - pad["z"][0], pad["z"][1] - contact[2])
    return {"pad": pad, "plate": plate, "brackets": brackets,
            "gap_mm": pad["x"][0] - helmet_back,
            "contact_edge_mm": edge, "hoop_front_x": hoop_front}


# --- the rack's mount ---------------------------------------------------------
RACK_HOUSING_OD = 40.0       # fs_suspension.RACK_HOUSING (the suspension's
#                              envelope of the bought rack's housing)
RACK_CLAMP_W = 24.0          # each clamp along the rack (y)
RACK_CLAMP_L = 50.0          # its base along x
RACK_STRAP_T = 2.0           # the strap over the housing (6061 cap)
RACK_FROM_END = 25.0         # each clamp's centre inboard of the housing's
#                              end
RACK_STRIP_T = 4.0           # the base strip, 6061-T6, rail to rail on
#                              the lower rails' tops (the footwell has no
#                              cross tube under the rack: x 85 lies between
#                              the floor cross at -100 and the front hoop's
#                              base at 161)


def rack_mount(L, g=None):
    """Two clamps on the rack's housing, standing on a strip laid across
    the lower rails' tops under it. The housing is the suspension's
    (fs_suspension: RACK_HOUSING round the rack, its half-length the tie
    rod inner point less 45)."""
    rc = rack_centre()
    x, z = rc["x"], rc["z"]
    half = rc["half"] - 45.0
    R = RACK_HOUSING_OD / 2.0
    z0 = L["lowest_inside"]                      # the rails' tops
    rail_half = None
    if g is not None:
        by = {m["name"]: m for m in g.members}
        a, b = by["Lower rail L"]["points"][0], by["Lower rail L"]["points"][-1]
        t = (x - a[0]) / (b[0] - a[0])
        rail_half = a[1] + t * (b[1] - a[1])
    strip = {"x": (x - RACK_CLAMP_L / 2.0, x + RACK_CLAMP_L / 2.0),
             "y": (-(rail_half or 220.0), rail_half or 220.0),
             "z": (z0, z0 + RACK_STRIP_T)}
    clamps = []
    for s in (1.0, -1.0):
        yc = s * (half - RACK_FROM_END)
        clamps.append({"y": (yc - RACK_CLAMP_W / 2.0, yc + RACK_CLAMP_W / 2.0),
                       "base_z": (z0 + RACK_STRIP_T, z),
                       "x": strip["x"], "bore_r": R,
                       "strap_r": (R, R + RACK_STRAP_T)})
    return {"centre_xz": (x, z), "housing_half": half, "housing_r": R,
            "strip": strip, "clamps": clamps,
            "top_z": z + R + RACK_STRAP_T}


def cockpit(g):
    """Every controls design from the frame g (fs_frame.design(), templates
    placed): (steering, pedals, seat, firewall, head restraint, rack
    mount) -- what stage_controls and the car build."""
    L = g.lay
    st = steering(L["percy"])
    st["fh_x"] = L["x_fh"]
    st["fh_top_cl"] = L["z_fh_top"]
    st["xs_top"] = L["xs_z_bottom"] + T.XS_SIZE   # T 4.2.1's template top
    pd = pedals(L)
    fw = firewall(L)
    se = seat(L["percy"], g, x_firewall=fw["x"])
    by = {m["name"]: m for m in g.members}
    legs = []
    for nm in ("MH plane V L", "MH plane V R"):
        a, b = by[nm]["points"][0], by[nm]["points"][-1]
        t = (L["head_restraint"]["z"] - a[2]) / (b[2] - a[2])
        legs.append((a[1] + t * (b[1] - a[1]), L["head_restraint"]["z"]))
    hr = head_restraint(L, legs, leg_od=by["MH plane V L"]["od"])
    rm = rack_mount(L, g)
    return st, pd, se, fw, hr, rm
