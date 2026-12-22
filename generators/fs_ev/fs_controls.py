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
import numpy as np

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
    hp = S.load_json(HARDPOINTS_JSON)
    tri = hp["PICKUPS"]["front"]["left"]["tie_rod_inner"]
    lock = hp["ACHIEVED"]["front"]["detail"]["rack_travel_lock_mm"]
    import fs_hardpoints as H
    det = hp["ACHIEVED"]["front"]["detail"]
    return {"x": tri[0], "z": tri[2], "half": tri[1],
            "travel_lock_mm": lock, "inner_lock_deg": H.STEER_LOCK_DEG,
            "outer_lock_deg": det.get("outer_at_lock_deg")}


def brake_line_bar():
    """The line pressure the corner phase sized its caliper for, at 1.5 g
    (scratch/fs_ev/corner.json brake.line_bar, or fs_corner fallback when
    corner.json has not been built yet)."""
    c = S.read_stage_data("corner")
    if not c or "brake" not in c:
        import fs_corner as C
        br = {"disc_od": C.DISC_OD, "caliper": C.CALIPER_FRONT,
              "calipers": C.CALIPERS, "layout": C.BRAKE, **C.brake_check()}
        return float(br["line_bar"]), br
    return float(c["brake"]["line_bar"]), c["brake"]


# --- steering ------------------------------------------------------------------
PINION_MODULE = 1.5          # a design choice: a common FS rack module
PINION_TEETH = 25            # -> 37.5 mm pitch diameter, 117.8 mm of rack
#                              a turn (24 until the hairpin round: its
#                              lock travel 37.7 mm took the wheel to 120.1
#                              deg, past the hands' 120; 25 take it to
#                              115, 4.4:1 to the mean road wheel, its 40.5
#                              mm tip circle still in the 48 mm housing).
#                              The rack's lock travel grew 29.2 ->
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
#                              37.5 mm pinion's 40.5 mm tip circle in it)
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
# the whole pedal box stands this much higher than on a level footwell
# floor: the lower front rails rise to the raised bulkhead (fs_frame), and
# the tray sits on their tops where it is wide (pedals() checks it); every
# absolute height of the box below is a level floor's plus this
# (and 1.5 mm more: the 6 mm tray's underside clears the rails where they
# rise under its front, fs_frame.lower_rail_z; the whole box with it, so
# the shelf, the BOTS and the cylinders keep their places to each other)
TRAY_RISE = 1.5
PEDAL_DZ = S.PEDAL_FLOOR_RISE_MM + TRAY_RISE
# ...and this much further back than the level floor's (fs_spec keeps
# Percy's hip where it was): the points the systems lay by hand round the
# box (the loom's vias, fs_loom) follow it by both
PEDAL_DX = S.PEDAL_FACE_X + 394.3
TRAY_T = 6.0                 # pedal tray, 6061-T6 plate on its tabs
#                              inboard of the lower rails (4 mm read 180
#                              MPa by the right brace's pad, in its weld's
#                              HAZ, 4.5 mm 116: FoS 0.95 on the welded
#                              yield, stage_controls.tray_scan)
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
MC_BRACE_TOP_Z = 157.0 + PEDAL_DZ       # where the braces meet the bracket: lower than
#                              its top, so they lean further forward (46
#                              deg off level, not 58): more of their force
#                              holds the push, less lifts the box
MC_BRACKET_TOP = 165.0 + PEDAL_DZ       # the MC bracket's top: over the cylinders'
#                              flanges (to z 162), under the brake pad's
#                              sweep (its lowest edge, z 170, rises as it
#                              turns): at z 245 the pad met it at ~15 deg,
#                              the full travel at 2 kN, and the pedal had
#                              no over-travel for the BOTS or one circuit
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
TRAY_TAB_X = (50.0, -25.0)   # the tray's bolts on tabs inboard of the lower
#                              front rails: this far behind its front edge
#                              and ahead of its rear edge. The rails rise
#                              forward: the front tab is a 4 mm plate just
#                              behind where the tray first reaches over the
#                              rails; under the rear one the rail is ~30 mm
#                              lower, so its tab is a block from the rail's
#                              axis up to the tray (tray_tabs)
TRAY_FRONT_HALF = 160.0      # its first 40 mm: inside the diagonals that
#                              leave the bulkhead's bottom corners
PIVOT_ABOVE_TRAY = 22.0      # the pivot's axis over the tray (its clevis)
PIVOT_BEHIND_FACE = 0.0      # the pivot under the pad's face: the arm
#                              stands upright. 30 mm ahead of it (as
#                              until the BOTS round) the bar's sleeve met
#                              the MC bracket after 9 mm of travel (17.5
#                              deg) and the arm's lower part at ~21 deg:
#                              no room for a failed circuit's over-travel
#                              (pedal_stop, bots)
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
    # (the reservoirs stand outboard of their cylinders, RES_DY: the
    # second one is the first's mirror image too)
    return {"position": [0.0, 2.0 * y1 + MC_SPACING, 0.0], "mirror": True}


# each reservoir this far outboard of its cylinder's axis, out of the brake
# pad's sweep (the pad is 70 wide on the pedal's line; over the cylinders
# they stood in its way past ~20 deg)
RES_DY = 26.0


def reservoir_dy():
    """Each reservoir's y offset from the brake pedal's line."""
    return (-MC_SPACING / 2.0 - RES_DY, MC_SPACING / 2.0 + RES_DY)


SHELF_Z = (162.0 + PEDAL_DZ, 165.0 + PEDAL_DZ)    # the reservoirs' shelf on the MC bracket's
#                              front face, flush with its top (its top:
#                              the reservoirs' feet)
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


# --- the brakes' balance and the master cylinders' bores --------------------
# The tire's peak the balance must reach either way: fs_laptime.MU's 1.6
# a slick's warm peak, 1.4 a cold or worn one, 1.8 one on a grippy surface
# (a design spread, stated: the ideal front share moves 0.035 a 0.2 of mu)
BALANCE_MU = (1.4, 1.6, 1.8)


def circuit_gains(brake):
    """Each circuit's brake force at the tires (N) per MPa of its line
    pressure: its two corners' calipers (fs_corner.CALIPERS: the front's
    22-048, the rear's 22-049), each clamping both faces with half its
    pistons at the pads' MU_PAD on the disc's effective radius, through the
    loaded radius. One circuit an axle (T 6.1.2): cylinder 1 the front."""
    import fs_corner as C
    cals = brake.get("calipers") or {"front": brake["caliper"],
                                     "rear": brake["caliper"]}
    out = {}
    for ax in ("front", "rear"):
        c = cals[ax]
        a_side = c["pistons"] / 2 * math.pi * c["piston_d"] ** 2 / 4
        out[ax] = 2 * 2 * C.MU_PAD * a_side * brake["r_eff_mm"] \
            / S.TIRE_LOADED_R_MM
    return out, {ax: 2 * cals[ax]["pistons"] for ax in ("front", "rear")}


def ideal_front_share(front_frac, h_mm, mu):
    """The front's share of the braking force at which both axles reach mu
    together: its static share plus mu h / L of the weight moved forward."""
    return front_frac + mu * h_mm / S.WHEELBASE_MM


def brake_share(s, gains, areas):
    """The front's share of the braking force when the balance bar gives
    the front cylinder `s` of the push."""
    f = gains["front"] * s / areas["front"]
    r = gains["rear"] * (1.0 - s) / areas["rear"]
    return f / (f + r)


def bar_for_share(x, gains, areas):
    """The bar's front share that gives the front `x` of the braking."""
    k = gains["front"] / areas["front"] * areas["rear"] / gains["rear"]
    return x / (x + k * (1.0 - x))


def brake_bores(ratio, brake, mass_kg=None, cog_mm=None, front_frac=None):
    """The two master cylinders' bores (Tilton 76-series, MC["bores_in"]):
    of every pair, those whose balance bar range (0.5 +- BIAS_RANGE of the
    push to the front) brackets the ideal front share over BALANCE_MU, and
    of those the least pedal force for 1.5 g with the bar at the ideal (a
    smaller bore is less force and more travel: the travel is checked by
    bots()). The car is the spec's (fs_hardpoints: the mass with driver,
    the CoG, the front share): the built car's balance and force are
    car_dynamics' (fs_brakes.lock_forces). Refuses when no pair brackets."""
    import fs_hardpoints as H
    m = H.CAR_KG if mass_kg is None else mass_kg
    h = H.COG_H if cog_mm is None else cog_mm
    ff = H.FRONT_FRAC if front_frac is None else front_frac
    W = m * S.G
    gains, pistons = circuit_gains(brake)
    lo_mu, mu, hi_mu = BALANCE_MU
    span = (ideal_front_share(ff, h, lo_mu), ideal_front_share(ff, h, hi_mu))
    ideal = ideal_front_share(ff, h, mu)
    rows = []
    bores = MC["bores_in"]
    for bf in bores:
        for br in bores:
            A = {"front": math.pi / 4.0 * (bf * 25.4) ** 2,
                 "rear": math.pi / 4.0 * (br * 25.4) ** 2}
            ends = (brake_share(0.5 - BIAS_RANGE, gains, A),
                    brake_share(0.5 + BIAS_RANGE, gains, A))
            # the line pressures for 1.5 g at the ideal balance (MPa)
            pf = ideal * 1.5 * W / gains["front"]
            pr = (1.0 - ideal) * 1.5 * W / gains["rear"]
            rows.append({
                "bore_in": {"front": bf, "rear": br},
                "area_mm2": {k: round(v, 1) for k, v in A.items()},
                "bar_brake_share": [round(e, 3) for e in ends],
                "brackets": ends[0] <= span[0] and ends[1] >= span[1],
                "bar_at_ideal": round(bar_for_share(ideal, gains, A), 3),
                "ideal_front_share": round(ideal, 3),
                "ideal_span": [round(v, 3) for v in span],
                "line_bar_1_5g": {"front": round(pf * 10.0, 1),
                                  "rear": round(pr * 10.0, 1)},
                "pedal_n_at_1_5g": round((pf * A["front"] + pr * A["rear"])
                                         / ratio, 1)})
    ok = [r for r in rows if r["brackets"]]
    if not ok:
        raise SystemExit(
            "fs_controls.brake_bores: no pair of Tilton 76-series bores "
            f"brackets the ideal front share {span[0]:.3f}-{span[1]:.3f} "
            f"within the balance bar's 0.5 +- {BIAS_RANGE}")
    pick = min(ok, key=lambda r: (r["pedal_n_at_1_5g"],
                                  -r["bore_in"]["front"]))
    return {"pick": pick, "rows": rows, "pistons": pistons,
            "design": {"mass_kg": m, "cog_mm": h, "front_frac": ff,
                       "mu": list(BALANCE_MU),
                       "gain_n_per_mpa": {k: round(v, 1)
                                          for k, v in gains.items()}}}


def pedals(L):
    """The pedal box from the frame's layout L (fs_frame.layout()): the
    pivot, the pad, the bar, the master cylinders and the pedal ratio."""
    r = T.TUBE_R
    aip_x = L["x_bulkhead"] - r                  # the AIP: on the bulkhead
    #                                              tubes' front face
    bulk_rear = L["x_bulkhead"] + r              # T 3.20.1: rearward of it
    tray_top = L["lowest_inside"] + PEDAL_DZ + TRAY_TOP   # over the lower
    #                                              front rails' tops
    tray = {"x": (bulk_rear + 2.0, S.PEDAL_FACE_X + 20.0),
            "z": (tray_top - TRAY_T, tray_top)}
    # it rests on the rails where it is wide (it reaches over them from
    # ~x0 + 49, its taper crossing their inner faces), the rails
    # falling away behind (its rear tabs reach up to it)
    import fs_frame as F
    rail_top = F.lower_rail_z(tray["x"][0] + 45.0) + r
    if rail_top > tray["z"][0] + 0.5:
        raise SystemExit(f"fs_controls: the pedal tray (its underside "
                         f"{tray['z'][0]:.1f}) is below the lower front "
                         f"rails' tops ({rail_top:.1f}): raise fs_spec."
                         f"PEDAL_FLOOR_RISE_MM")
    tray["rail_gap_mm"] = round(tray["z"][0] - rail_top, 1)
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
    bb = brake_bores(ratio, brake)
    pick = bb["pick"]
    mc_front = aip_x + NONCRUSH_MIN + NONCRUSH_DESIGN
    flange = mc_front + MC["plug_mm"] + MC["body_ahead_of_flange_mm"]
    # each circuit's pressure at T 6.1.10's 2 kN, at the end of the bar
    # that loads it most
    F2k = BRAKE_PEDAL_N * ratio
    p2k = {"front": F2k * (0.5 + BIAS_RANGE) / pick["area_mm2"]["front"],
           "rear": F2k * (0.5 + BIAS_RANGE) / pick["area_mm2"]["rear"]}
    pd = {"aip_x": aip_x, "bulkhead_rear_x": bulk_rear, "tray": tray,
            "pivot": piv, "face": face, "foot_dir": fdir, "bar": bar,
            "arm_driver_mm": arm_drv, "arm_mc_mm": BAR_ABOVE_PIVOT,
            "ratio": ratio, "bar_wall_mm": bar_wall,
            "line_bar_1_5g": pick["line_bar_1_5g"],
            "bore_rows": bb["rows"], "bores_in": pick["bore_in"],
            "bore_areas_mm2": pick["area_mm2"],
            "circuit_pistons": bb["pistons"],
            "pedal_n_1_5g": pick["pedal_n_at_1_5g"],
            "pedal_force_target_met": pick["pedal_n_at_1_5g"]
            <= PEDAL_FORCE_TARGET,
            "balance": {k: pick[k] for k in (
                "bar_brake_share", "ideal_front_share", "ideal_span",
                "bar_at_ideal")} | {"design": bb["design"]},
            "line_bar_at_2kn": {k: round(v * 10.0, 1)
                                for k, v in p2k.items()},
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
    # brake_bores ranks the pairs by pedal force; a smaller bore is more
    # travel, and the BOTS must latch before a failed circuit's least
    # travel (T 6.2.1) with each good circuit still reaching its 1.5 g
    # pressure (T 6.1.2): the pair is the least force whose travel passes
    ranked = sorted((r for r in bb["rows"] if r["brackets"]),
                    key=lambda r: (r["pedal_n_at_1_5g"],
                                   -r["bore_in"]["front"]))
    for row in ranked:
        _apply_bores(pd, row, ratio)
        bt = bots(pd)
        if bt["pass"] and bt["one_circuit"]["pass"]:
            pd["bores_passed_over"] = [
                r["bore_in"] for r in ranked[:ranked.index(row)]]
            return pd
    raise SystemExit("fs_controls.pedals: no bracketing pair of Tilton "
                     "76-series bores passes the BOTS travel (T 6.2.1)")


def _apply_bores(pd, pick, ratio):
    """Set the master cylinders' pair `pick` (a brake_bores row) on the
    pedal box pd: its areas, line pressures, pedal force and balance."""
    F2k = BRAKE_PEDAL_N * ratio
    pd.update({
        "line_bar_1_5g": pick["line_bar_1_5g"], "bores_in": pick["bore_in"],
        "bore_areas_mm2": pick["area_mm2"],
        "pedal_n_1_5g": pick["pedal_n_at_1_5g"],
        "pedal_force_target_met": pick["pedal_n_at_1_5g"]
        <= PEDAL_FORCE_TARGET,
        "line_bar_at_2kn": {
            k: round(F2k * (0.5 + BIAS_RANGE) / pick["area_mm2"][k] * 10.0, 1)
            for k in ("front", "rear")}})
    pd["balance"] = {k: pick[k] for k in (
        "bar_brake_share", "ideal_front_share", "ideal_span",
        "bar_at_ideal")} | {"design": pd["balance"]["design"]}


# --- the brake pedal's travel and its over-travel switch (T 6.2, T 6.1.2) --
# The pedal's travel from the fluid each circuit takes: the master
# cylinder's dead stroke, the calipers' take-up (running clearance and the
# pads' compression) and the circuit's compliance per bar (lines, hoses,
# calipers' bodies, the fluid). ESTIMATED: Tilton states no dead stroke on
# 98-1236; the take-up and the compliance are a small FS circuit's (two
# ISR 2-piston calipers, ~1.2 m of 3/16 line, two short braided hoses).
MC_STROKE = 1.10 * 25.4      # Tilton 76-series: 1.10 in of stroke (Tilton's
#                              76-series catalogue page)
MC_DEAD = 1.5                # mm before the port closes (ESTIMATED)
CAL_TAKEUP = 0.30            # mm a piston (ESTIMATED)
CIRCUIT_MM3_BAR = 3.0        # mm^3 per bar a circuit (ESTIMATED)
# the balance bar's adjustment: the pedal's sleeve this far either side of
# the clevises' middle, as a fraction of their 2.50 in (40/60 to 60/40)
BIAS_RANGE = 0.10
# how far the bar cocks before it binds (its sleeve's spherical bearing and
# the clevises' cheeks): ESTIMATED, Tilton states no figure
BAR_COCK_MAX_DEG = 10.0
# the BOTS: Eaton's M22-PV (38 mm mushroom, latching, pull to release: a
# push-pull switch, T 6.2.3) with an M22-K01 NC contact, in the shutdown
# circuit. It stands on a flap over the reservoirs' shelf, its mushroom
# facing the brake pad's back: the pad meets it just past the full travel
# and pushes it to its latch; the flap is on a spring hinge whose closing
# torque holds it upright against the latch's force, so past the latch the
# pad folds the flap forward over the shelf instead of crushing the switch
# (a failed circuit's pedal travels ~15 deg further). Out of the driver's
# reach, ahead of the pedal: the driver cannot reset it (T 6.2.2).
BOTS_Z = 232.0 + PEDAL_DZ               # the mushroom's centre (over the hinge's leaf)
BOTS_LATCH = 4.5             # the M22-PV's travel to latch (ESTIMATED from
#                              Eaton's M22 data: ~5.5 mm full travel)
BOTS_LATCH_N = 30.0          # the force to latch it (ESTIMATED)
BOTS_MARGIN_DEG = 0.2        # contact this far past the full travel
BOTS_FLAP = {"t": 3.0, "y": (25.0, 65.0), "z_top": 257.0 + PEDAL_DZ}
BOTS_HINGE = {"leaf": 25.0, "w": 40.0, "t": 2.0, "knuckle_r": 4.0,
              "torque_nm": 3.0,
              "vendor": "Ganter", "pn": "GN 337-40-B (stainless spring "
              "hinge, closing torque ~3 N m)"}


def _rot(piv, p, a):
    """p turned forward (the pedal pressed) by a radians about the pivot."""
    dx, dz = p[0] - piv[0], p[1] - piv[1]
    c, s_ = math.cos(a), math.sin(a)
    return (piv[0] + dx * c - dz * s_, piv[1] + dx * s_ + dz * c)


def circuit_stroke(p_bar, bore_area, pistons=4):
    """One master cylinder's stroke (mm) at p_bar in its circuit, whose
    calipers have `pistons` 25 mm pistons in all (the ISRs': the front's
    two 22-048 eight, the rear's two 22-049 four)."""
    caliper = math.pi / 4.0 * 25.0 ** 2
    v = pistons * caliper * CAL_TAKEUP + CIRCUIT_MM3_BAR * max(p_bar, 0.0)
    return MC_DEAD + v / bore_area


def pedal_angle(pd, d_bar):
    """The pedal's angle (deg) when its balance bar has moved d_bar."""
    return math.degrees(math.asin(min(d_bar / pd["arm_mc_mm"], 1.0)))


def pedal_stop(pd):
    """The angle (deg) at which the pressed pedal first meets something:
    the bar's sleeve (its boss, r 11) on the MC bracket's rear face, the
    arm or the pad on the bracket (to its top, MC_BRACKET_TOP), the pad on
    a reservoir (each a cylinder on the shelf). Returns (deg, what)."""
    piv = pd["pivot"]
    xb = pd["mc_bracket_x"][1]
    poly = pedal_outline(piv, pd["face"])
    pf = pd["face"]
    pad = [(pf[0] - PAD[2] + dx, pf[1] + dz) for dz in
           np.linspace(-PAD[1] / 2.0, PAD[1] / 2.0, 21)
           for dx in (0.0, PAD[2])]
    rd, rh = RESERVOIR
    res = [(x, SHELF_Z[1], SHELF_Z[1] + rh) for x in
           (pd["mc_bracket_x"][0] - rd / 2.0 - 2.0,)]
    for k in range(0, 1200):
        a = math.radians(k * 0.05)
        bar = _rot(piv, pd["bar"], a)
        if bar[0] - 11.0 <= xb:
            return k * 0.05, "the balance bar's sleeve on the MC bracket"
        for p in poly:
            q = _rot(piv, p, a)
            if q[1] <= MC_BRACKET_TOP and q[0] <= xb:
                return k * 0.05, "the pedal's arm on the MC bracket"
        for p in pad:
            q = _rot(piv, p, a)
            if q[1] <= MC_BRACKET_TOP and q[0] <= xb:
                return k * 0.05, "the pad on the MC bracket"
            # (the reservoirs stand outboard of the pad's width:
            # reservoir_ys; checked here only if they do not)
            for xr, z0, z1 in res:
                if min(abs(y) for y in reservoir_dy()) < \
                        PAD[0] / 2.0 + rd / 2.0 and \
                        abs(q[0] - xr) < rd / 2.0 and z0 <= q[1] <= z1:
                    return k * 0.05, "the pad on a reservoir"
    return 60.0, "none within 60 deg"


def bots(pd):
    """T 6.2.1 and T 6.1.2 from the pedal's travel: the bar's travel at
    T 6.1.10's 2 kN with both circuits at each end of the balance range
    (the full travel), and with either circuit failed (its cylinder free,
    the bar cocked to its stop) at a touch of the pedal and at 2 kN; the
    BOTS placed where the pad meets it just past the full travel, latched
    before the least failure travel; its flap's hinge against the latch;
    the pedal's stop, and what one circuit brakes with on it."""
    A1, A2 = pd["bore_areas_mm2"]["front"], pd["bore_areas_mm2"]["rear"]
    n1, n2 = (pd["circuit_pistons"]["front"],
              pd["circuit_pistons"]["rear"])
    S_ = MC_SPACING
    F2k = BRAKE_PEDAL_N * pd["ratio"]          # the bar's push at 2 kN
    rows = []
    full = 0.0
    for f in (0.5 - BIAS_RANGE, 0.5, 0.5 + BIAS_RANGE):
        # f: the sleeve's place from cylinder 1 as a fraction of S;
        # cylinder 2 takes f of the push, cylinder 1 the rest
        p1 = F2k * (1.0 - f) / A1 * 10.0
        p2 = F2k * f / A2 * 10.0
        s1, s2 = circuit_stroke(p1, A1, n1), circuit_stroke(p2, A2, n2)
        d = s1 * (1.0 - f) + s2 * f
        full = max(full, d)
        rows.append({"share_cyl_1": round(1.0 - f, 2),
                     "p_bar": [round(p1), round(p2)], "bar_mm": round(d, 2),
                     "deg": round(pedal_angle(pd, d), 2)})
    cock = S_ * math.tan(math.radians(BAR_COCK_MAX_DEG))
    fail = []
    for f in (0.5 - BIAS_RANGE, 0.5 + BIAS_RANGE):
        for failed, w, Ag, ng in (("cylinder 1", 1.0 - f, A2, n2),
                                  ("cylinder 2", f, A1, n1)):
            # the good cylinder strokes; the failed one runs on until the
            # bar cocks to its stop
            d0 = circuit_stroke(0.0, Ag, ng) + w * cock
            d2 = circuit_stroke(F2k / Ag * 10.0, Ag, ng) + w * cock
            fail.append({"share_cyl_1": round(1.0 - f, 2), "failed": failed,
                         "bar_mm_touch": round(d0, 2),
                         "deg_touch": round(pedal_angle(pd, d0), 2),
                         "bar_mm_2kn": round(d2, 2),
                         "deg_2kn": round(pedal_angle(pd, d2), 2),
                         "weight": w})
    deg_full = pedal_angle(pd, full)
    deg_fail = min(r["deg_touch"] for r in fail)
    stop, stop_by = pedal_stop(pd)
    # the mushroom's tip: the pad's back face at BOTS_Z when the pedal is
    # BOTS_MARGIN_DEG past its full travel
    piv = pd["pivot"]
    xpb = pd["face"][0] - PAD[2]
    a_c = math.radians(deg_full + BOTS_MARGIN_DEG)
    lo, hi = pd["face"][1] - PAD[1] / 2.0, pd["face"][1] + PAD[1] / 2.0
    for _ in range(60):
        mid = (lo + hi) / 2.0
        if _rot(piv, (xpb, mid), a_c)[1] < BOTS_Z:
            lo = mid
        else:
            hi = mid
    x_tip = _rot(piv, (xpb, lo), a_c)[0]
    h = math.hypot(xpb - piv[0], lo - piv[1])      # its radius
    deg_latch = deg_full + BOTS_MARGIN_DEG + math.degrees(BOTS_LATCH / h)
    # the flap: its rear face 24 mm (the mushroom) ahead of the tip, the
    # hinge at its foot on the shelf
    x_flap = x_tip - 24.0
    z_hinge = SHELF_Z[1] + BOTS_HINGE["knuckle_r"]
    lever = BOTS_Z - z_hinge
    hinge_ok = BOTS_HINGE["torque_nm"] * 1000.0 >= 1.5 * BOTS_LATCH_N * lever
    # how far the flap folds at the stop: the pad's point past the latch
    a_s = math.radians(stop)
    x_at_stop = _rot(piv, (xpb, lo), a_s)[0]
    push = (x_tip - BOTS_LATCH) - x_at_stop
    fold = math.degrees(math.asin(min(1.0, max(0.0, push) / lever)))
    # the contact block ahead of the flap meets the shelf when the flap
    # has folded this far (its far end 43 mm ahead, 20 under the centre)
    fold_max = math.degrees(math.atan2(lever - 20.0, 3.0 + 9.0 + 34.0))
    # T 6.1.2: what the good circuit reaches with the pedal on its stop
    d_stop = pd["arm_mc_mm"] * math.sin(math.radians(stop))
    good = {}
    for failed, good_c, Ag, ng in (("cylinder 1", "rear", A2, n2),
                                   ("cylinder 2", "front", A1, n1)):
        worst_w = max(r["weight"] for r in fail if r["failed"] == failed)
        s_good = d_stop - worst_w * cock
        p_g = max(0.0, (s_good - MC_DEAD) * Ag
                  - ng * math.pi / 4.0 * 25.0 ** 2 * CAL_TAKEUP) \
            / CIRCUIT_MM3_BAR
        need_g = pd["line_bar_1_5g"][good_c]
        good[good_c] = {"failed": failed, "bar_at_stop": round(p_g, 1),
                        "needed_bar": round(need_g, 1),
                        "pass": p_g >= need_g}
    worst_2kn = max(r["deg_2kn"] for r in fail)
    return {
        "full_travel": rows, "full_travel_deg": round(deg_full, 2),
        "failed": fail, "failure_least_deg": round(deg_fail, 2),
        "failure_2kn_most_deg": round(worst_2kn, 2),
        "stop_deg": round(stop, 2), "stop_by": stop_by,
        "contact_deg": round(deg_full + BOTS_MARGIN_DEG, 2),
        "latched_deg": round(deg_latch, 2),
        "contact_radius_mm": round(h, 1), "mushroom_tip_x": x_tip,
        "flap_x": x_flap, "hinge_z": z_hinge,
        "hinge_torque_nm": BOTS_HINGE["torque_nm"],
        "latch_torque_nm": round(BOTS_LATCH_N * lever / 1000.0, 2),
        "flap_fold_at_stop_deg": round(fold, 1),
        "flap_fold_room_deg": round(fold_max, 1),
        "pass": (deg_latch <= deg_fail and deg_latch <= stop and hinge_ok
                 and fold <= fold_max),
        "one_circuit": {"bar_at_stop_mm": round(d_stop, 2),
                        "good_circuit": good,
                        "pass": all(v["pass"] for v in good.values()),
                        "how": "the pedal on its stop, the failed "
                        "circuit's cylinder stroked until the bar binds "
                        f"({BAR_COCK_MAX_DEG:.0f} deg), the worst end of "
                        "the balance range: each good circuit's pressure "
                        "against its own line pressure for 1.5 g at the "
                        "ideal balance (brake_bores)"},
        "how": "the bar's travel from each circuit's fluid (dead stroke "
        f"{MC_DEAD} mm, {CAL_TAKEUP} mm a piston, {CIRCUIT_MM3_BAR} mm^3/bar:"
        " ESTIMATED) at T 6.1.10's 2 kN over the balance range (40/60 to "
        "60/40), and with a circuit failed (the bar cocked to its stop, "
        f"{BAR_COCK_MAX_DEG:.0f} deg ESTIMATED) at a touch of the pedal; the "
        "pedal's angle asin(bar / 30); the mushroom where the pad meets it "
        f"{BOTS_MARGIN_DEG} deg past the full travel, latched {BOTS_LATCH} "
        "mm later, before the least failure travel and the pedal's stop; "
        "its flap's spring hinge 1.5 x the latch's torque, folding within "
        "its room to the stop"}


BOTS_HINGE_DY = 9.0          # the fixed leaf's screws either side of it


def bots_hinge_holes(bt, pd):
    """The spring hinge's fixed leaf on the shelf: its two M4 (x, y),
    across the leaf's width."""
    # (on the shelf ahead of the MC bracket's face, their nuts 1.2 mm off
    # it: further back they were in the bracket; across the pedal's line
    # by BOTS_HINGE_DY, between the cylinders' flange nuts under the shelf,
    # their button heads under the flap's foot)
    x = pd["mc_bracket_x"][0] - 4.0 - 1.2
    return [(x, BRAKE_Y - BOTS_HINGE_DY), (x, BRAKE_Y + BOTS_HINGE_DY)]


# --- the accelerator's return springs (T 11.8.4) -----------------------------
# Two compression springs side by side between a cup on the accelerator's
# arm (its front face, SPRING_H over the pivot) and the stop post ahead of
# it; each alone returns the pedal to 0 % against its pivot's friction.
# Associated Spring Raymond's stock stainless compression spring
# C0300-035-2000-S (OD 0.300 in, wire 0.035 in, free 2.000 in): the rate
# from its size (G 69 GPa, 302 stainless), the active coils ESTIMATED.
SPRING = {"pn": "C0300-035-2000-S", "od": 0.300 * 25.4, "wire": 0.035 * 25.4,
          "free": 2.000 * 25.4, "active": 13, "g_mpa": 69000.0,
          "vendor": "Associated Spring Raymond"}
SPRING_H = 40.0              # the springs' line over the pivot
SPRING_DY = 10.0             # either side of the arm's middle
THROTTLE_TRAVEL_DEG = 20.0   # the stop's bolt: full throttle (the APPS'
#                              range used, Variohm Euro-XPD +-?: ESTIMATED)
PIVOT_FRICTION_NM = 0.15     # the pivot bolt in its bushes and the APPS'
#                              shafts (ESTIMATED)
CUP_T = 8.0                  # the cup on the arm's front face
STOP_POST_DX = -68.0         # the throttle's stop post's rear face from the
#                              pivot (its full-throttle bolt and the springs'
#                              seats)
POST_FACE_X = None           # set by return_springs: the post's rear face


def return_springs(pd):
    """T 11.8.4: two springs, each returning the pedal alone. The rate
    from the spring's size, the preload from where its ends sit, the
    torque each gives at 0 % against the pivot's friction, and the length
    left at full throttle against the solid length."""
    piv, face = pd["pivot"], pd["face"]
    sp = SPRING
    d, D = sp["wire"], sp["od"] - sp["wire"]
    k = sp["g_mpa"] * d ** 4 / (8.0 * D ** 3 * sp["active"])
    solid = (sp["active"] + 2) * d
    # the arm's front edge at SPRING_H over the pivot (its outline)
    z = piv[1] + SPRING_H
    poly = pedal_outline(piv, face)
    xs = []
    for i in range(len(poly)):
        (x1, z1), (x2, z2) = poly[i], poly[(i + 1) % len(poly)]
        if (z1 - z) * (z2 - z) < 0:
            xs.append(x1 + (x2 - x1) * (z - z1) / (z2 - z1))
    x_arm = min(xs)
    x_cup = x_arm - CUP_T
    x_post = piv[0] + STOP_POST_DX        # the stop post's rear face
    #                                       (fs_systems.accelerator)
    rest = x_cup - x_post
    a = math.radians(THROTTLE_TRAVEL_DEG)
    travel = SPRING_H * math.sin(a)
    pre = sp["free"] - rest
    f0, f1 = k * pre, k * (pre + travel)
    t0 = f0 * SPRING_H / 1000.0
    left = rest - travel
    return {"rate_n_mm": round(k, 2), "solid_mm": round(solid, 1),
            "free_mm": round(sp["free"], 1), "rest_mm": round(rest, 1),
            "preload_n": round(f0, 1), "full_n": round(f1, 1),
            "torque_each_at_0_nm": round(t0, 3),
            "friction_nm": PIVOT_FRICTION_NM,
            "length_at_full_mm": round(left, 1),
            "pad_force_full_n": round(2 * f1 * SPRING_H /
                                      math.hypot(face[0] - piv[0],
                                                 face[1] - piv[1]), 1),
            "x_cup": x_cup, "x_post": x_post, "z": z,
            "pass": t0 >= PIVOT_FRICTION_NM and left > solid + 1.0 and
            pre > 0.0,
            "how": "k = G d^4 / (8 D^3 n) (302 stainless, n ESTIMATED); "
            "each spring alone at 0 %: its preload x its line's lever "
            "against the pivot's friction (ESTIMATED); at full throttle "
            "(the stop) its length over its solid length"}


POCKET_MARGIN = 10.0   # a pocket's edge from anything standing on the tray
POCKET_R = 6.0         # its corners (a 12 mm cutter)
HEEL_BAND = 25.0       # the tray's rear edge left whole: the heels
FRONT_BAND = 60.0      # and its front: the brake lines' clip, the braces'
#                        feet and the front bolts, and past the HAZ of the
#                        pads' welds (32 + 25): at 40 the pocket's corner
#                        stood 8 mm behind the right pad and read 79 MPa
#                        on the welded 110, at 52 74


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


def firewall_sizing(L, outline, x_fw, n=9):
    """The firewall's height from T 4.8.2's lines: from a grid on the
    TSAC box's front and top faces (and the TS boxes over it) to Percy's
    circles below 100 mm over the helmet's bottom (spread across
    DRIVER_HALF_W), crossed with the firewall's plane; returns how many
    there were, the highest crossing and how many fell outside the
    outline. Design arithmetic: the rule itself is the app's check on the
    built car (fs_sight, the systems stage)."""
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
    # it (fs_hv; every TS part's lines are the app's check on the built
    # car, fs_sight: this is what sets the firewall's height)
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
    r0 = firewall_sizing(L, probe, x_fw)
    z_top = math.ceil(r0["highest_crossing_z"] + 20.0)
    out = firewall_outline(L, z_top)
    r1 = firewall_sizing(L, out, x_fw)
    return {"x": x_fw, "z_top": z_top, "outline": out, "sizing": r1,
            "layers": {"insulator_mm": FW_INSULATOR, "al_mm": FW_AL}}


# --- head restraint ------------------------------------------------------
HR_PAD = (200.0, 180.0)      # pad width (y) x height (z): over T 5.7.2's
#                              150 x 150, the helmet's point 90/100 mm from
#                              the edges (>= 50)
HR_PLATE_T = 5.0             # backing plate, 6061-T6 (3 mm yielded under
#                              T 5.7.3's 890 N at the pad's top: FoS 0.66;
#                              4 mm read 334 MPa at a corner by hand, the
#                              load spread to one side: fs_joints.
#                              head_restraint_corner)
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


def tray_tabs(pd, g):
    """The tray's four bolts' tabs (fs_car_mount builds them,
    stage_controls' tray study holds the tray there): per side and
    station, the rail member, the axis point, the tab's thickness (from
    its top, the tray's underside, down) and its bolt's (x, y)."""
    import fs_frame as F
    x0, x1 = pd["tray"]["x"]
    z_face = pd["tray"]["z"][0]
    out = []
    for side, sg in (("L", 1.0), ("R", -1.0)):
        for x in (x0 + TRAY_TAB_X[0], x1 + TRAY_TAB_X[1]):
            nm = F.lower_rail_name(g, x, side)
            m = [mm for mm in g.members if mm["name"] == nm][0]
            a, b = m["points"][0], m["points"][-1]
            r = m["od"] / 2.0
            t_ = (x - a[0]) / (b[0] - a[0])
            y, zc = a[1] + t_ * (b[1] - a[1]), a[2] + t_ * (b[2] - a[2])
            # a 4 mm plate where it reaches the tube from the tray's
            # underside, else a block down to the axis
            t = TRAY_T if z_face - TRAY_T - zc < r - 2.0 else z_face - zc
            dz = max(z_face - t - zc, 0.0)
            e = math.sqrt(max(r * r - dz * dz, 0.0)) + 0.25
            out.append({"side": side, "x": x, "member": nm,
                        "axis": (x, y, zc), "t": round(t, 2),
                        "bolt": (x, y - sg * (e + 11.0))})
    return out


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
    (fs_suspension: RACK_HOUSING round the rack, its half-length
    fs_hardpoints.rack_housing_half)."""
    import fs_hardpoints as H
    rc = rack_centre()
    x, z = rc["x"], rc["z"]
    half = H.rack_housing_half(rc["half"], rc["travel_lock_mm"])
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
