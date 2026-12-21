# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Suspension hardpoints of the Formula Student EV, chosen by a search.

Pure python (numpy), no app. Double wishbone at both ends, a PUSHROD from
the lower wishbone to a rocker with an inboard damper at both ends, a
U-bar anti-roll bar off each pair of rockers, a steering rack and tie rod at
the front, a toe link at the rear.

Why pushrod at both ends (not pullrod): the low space between the front
wheels holds the driver's feet, the pedal box and (here) the steering rack,
and the low space between the rear wheels is where the accumulator wants to
sit (fs_accumulator.py, its CoG is the car's biggest lever). A pullrod puts
the rocker and damper in exactly that low space. Pushrod rockers sit on the
upper side rails, where a steel space frame has nodes anyway.

Why the rack is low and BEHIND the front axle (rear steer): the feet sit
ahead of the axle, the shins above it; under the calves, just above the
floor, is the one clear lane across the car. The tie rod then runs a few
cm above the lower wishbone's rear leg (checked in the app's bump/steer
studies, fs_suspension.py).

Coordinates: fs_spec's CAR frame. X rearward from the front axle, Y across
(+Y the driver's left), Z up from the road. mm, degrees.

The search is staged, each stage a Levenberg-Marquardt least squares over
the residuals (achieved - target) / tolerance, from several starts:

  A  wishbones: inboard pivot heights/widths, their side-view slopes, the
     ball joints' lateral and fore-aft offsets -> camber gain, roll centre
     and its migration, KPI, scrub, caster, trail, anti-dive/-squat.
  B  tie rod / toe link: its inner point (and at the front the outer point's
     lateral offset) -> bump steer over the travel, Ackermann.
  C  rocker: the damper arm -> motion ratio.

`python3 fs_hardpoints.py --search` runs it and rewrites fs_hardpoints.json;
importing the module reads that file (the search is deterministic, ~1 min,
and nothing should re-run it to read a point). `python3 fs_hardpoints.py`
prints targets vs achieved.
"""
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import fs_spec as S  # noqa: E402

JSON = os.path.join(HERE, "fs_hardpoints.json")

# --- inputs from the spec and the rules -----------------------------------
WHEEL_R = S.TIRE_LOADED_R_MM          # loaded radius, fs_spec (~197.2)
STATIC_CAMBER_DEG = {"front": -1.0,   # FS slicks run -0.5..-1.5 static; the
                     "rear": -1.0}    # roll compensation below is partial
STATIC_TOE_DEG = {"front": 0.0, "rear": 0.0}
JOUNCE_MM = 30.0     # T 2.5.1: jounce >= 25, total >= 50 -> 30 + 30 = 60
DROOP_MM = 30.0
CAR_KG = S.TARGET["car_mass_kg"] + S.DRIVER_KG       # 280, with driver
COG_H = S.TARGET["cog_height_mm"]                     # 270
FRONT_FRAC = sum(S.TARGET["front_weight_pct"]) / 2 / 100.0   # 0.47
BRAKE_G = 1.5                          # the braking load case (brief)
# Ideal front brake share at 1.5 g: static front share + h/L * a/g.
BRAKE_BIAS_F = FRONT_FRAC + COG_H / S.WHEELBASE_MM * BRAKE_G   # ~0.733
ACCEL_G = 1.0                          # a 4WD FS car's launch, roughly
# 4WD torque split ~ the normal-load split under that acceleration.
DRIVE_FRAC_R = (1 - FRONT_FRAC) + COG_H / S.WHEELBASE_MM * ACCEL_G  # ~0.705

# Rim envelope. A 10" FS rim: bead seat 254 mm (fs_spec); the barrel's
# inner radius is the bead seat less shell and well, ~10 mm on the FS rims
# whose drawings are public (Braid/OZ 10x7) -> 117. T 2.6.4 wants 5 mm from
# the rim to anything non-rotating, and the spherical bearing's housing
# around a ball joint centre is ~17 mm in radius (a 12 mm-bore GE..E/COM
# bearing is ~22-26 mm OD, plus the upright's wall): ball joint centres
# stay inside r = 117 - 5 - 17 = 95 from the wheel axis. fs_corner.py
# checks the real thing with a clearance requirement.
# (The bought Keizer shells' barrel is r 122.25: fs_spec RIM_BOUGHT. The
# search's bound stays the generic rim's, which the hardpoints were found
# inside; corner_assembly checks the real rim with T 2.6.4's requirement.)
RIM_INNER_R = 254.0 / 2 - 10.0                    # 117, see above
BJ_R_MAX = RIM_INNER_R - 5.0 - 17.0               # 95
HALF_RIM_W = S.RIM_WIDTH_MM / 2                   # 88.9

# Damper: Öhlins TTX25 MkII (the common FS damper): 200 mm eye-to-eye
# extended, 57 mm stroke (Öhlins TTX25 MkII product sheet).
DAMPER_EXT = 200.0
DAMPER_STROKE = 57.0
# Its length at ride height. 171.5 was the droop's 30 mm at the wheel and
# 3 mm before full extension; but a Hyperco FS spring (4.4 in free, the
# 36 mm ID line the TTX25 FSAE takes) carrying a corner (~690-800 N at
# the damper) is ~97-99 mm long, and the body's thread puts the collar
# no higher than 34 mm from the frame eye: the spring then needs
# e2e >= 26 (seat) + 98.6 + 20 (collar) + 34 = 178.6 (fs_dynamics.
# spring_fit). At 182 the wheel droops 21 mm to the damper's full
# extension and rises 46 to its bump rubber (143): T 2.5.1's 25 / 50
# held. The kinematic sweeps stay +-30 (DROOP_MM, JOUNCE_MM).
DAMPER_STATIC_MM = 182.0
# ...and its stroke ended past JOUNCE_MM of wheel travel by a packer on
# the shaft under the bump rubber: at 182 the damper would let the wheel
# rise 46 mm to its own 143, through the motor's rear end and the links.
# The packer ends it at BUMP_STOP_MM (at 30 x 0.85 it met the body at
# 29.6 mm, the motion ratio there 0.86: mate_range on the LCA, inside the
# +-30 mm the corner is checked over; at 32.5 the wheel rose 31.9 mm and
# the upper wishbone's front leg came 1.6 mm off the motor at lock, at
# 31 1.95). Droop
# is what is left to the
# damper's full extension (~21 mm): 53 mm of travel, T 2.5.1's 50 with 25
# of it jounce.
BUMP_STOP_MM = 30.75
DAMPER_CLOSED_MM = DAMPER_STATIC_MM - BUMP_STOP_MM * 0.85
DROOP_REAL_MM = (DAMPER_EXT - DAMPER_STATIC_MM) / 0.85

# --- targets ----------------------------------------------------------------
# (value, tolerance): the search's residual is (achieved - value) / tol.
# Each says why.
TARGETS = {
    "front": {
        # -1.2 deg per 25 mm bump: in roll this recovers ~50 % of the body's
        # roll at the outer wheel (track/2 ~ 10.7 mm per degree of roll).
        "camber_gain_deg_per_mm": (-0.048, 0.004),
        # Low roll centres, rising rearward (the rear carries 53 %).
        "rc_height_mm": (35.0, 4.0),
        # The RC's lateral migration in roll, and its height's slope in
        # heave (above the road), are one number to first order: rolling
        # puts one wheel up and the other down by h = half-track x tan 1
        # deg, each wheel's line to its instant centre turns as it would in
        # heave, and the lines meet off the centreline by
        #     lat = (1 + heave slope) x h x half-track / RC height
        # (kin_metrics reproduces it to 0.1 mm). So a RC that holds its
        # height over the road in heave (slope 0) runs across the car by
        # h x half-track / RC height, 185 mm per degree at 35 mm; one that
        # moves with the body (slope -1) does not move across at all. The
        # first round's heave target (0 +- 0.6) and this one could not
        # both pass at any RC under ~170 mm. The heave target is now the
        # body's (-1), its tolerance the migration's, through the line
        # above (HEAVE_TOL).
        "rc_heave_mm_per_mm": (-1.0, None),
        "rc_lat_mm_per_deg": (0.0, 15.0),
        # KPI and scrub trade against each other inside a 10" rim with the
        # motor on the axis and the disc outboard of the ball joints.
        "kpi_deg": (7.0, 1.0),
        "scrub_mm": (30.0, 6.0),
        "caster_deg": (5.0, 0.7),
        "trail_mm": (18.0, 4.0),              # light steering, some feel
        "anti_pct": (20.0, 5.0),              # anti-dive at 1.5 g braking
        "bump_steer_deg": (0.0, 0.03),        # toe change over the travel
        # at 20 deg inner wheel. 70: the lock is what the corner clears,
        # the inner held by the lower wishbone's rear leg against the rim,
        # the outer by the tie rod against the motor's rear cover; more
        # Ackermann turns the inner (the leg's pivot slid forward gave it
        # the room) further for the same outer, for D 6.1.3's hairpin
        # (STEER_LOCK_DEG)
        "ackermann_pct": (70.0, 8.0),
        "motion_ratio": (0.85, 0.02),         # damper / wheel, static
    },
    "rear": {
        "camber_gain_deg_per_mm": (-0.050, 0.004),
        "rc_height_mm": (50.0, 4.0),
        "rc_heave_mm_per_mm": (-1.0, None),   # HEAVE_TOL, as at the front
        "rc_lat_mm_per_deg": (0.0, 15.0),
        "kpi_deg": (5.0, 1.5),
        "scrub_mm": (35.0, 10.0),
        "caster_deg": (1.0, 1.0),
        "trail_mm": (3.0, 5.0),
        "anti_pct": (15.0, 5.0),              # anti-squat, outboard drive
        "bump_steer_deg": (0.0, 0.03),
        "motion_ratio": (0.85, 0.02),
    },
}



def _heave_tol(axle):
    """The RC heave slope's tolerance that is the lateral migration's:
    lat = (1 + slope) x h x half-track / RC height, h = half-track x tan 1
    deg (TARGETS' note), solved for the slope at the migration's limit."""
    T = TARGETS[axle]
    half = (S.TRACK_F_MM if axle == "front" else S.TRACK_R_MM) / 2
    h = half * math.tan(math.radians(1.0))
    return T["rc_lat_mm_per_deg"][1] * T["rc_height_mm"][0] / (h * half)


for _ax in TARGETS:
    TARGETS[_ax]["rc_heave_mm_per_mm"] = (-1.0, round(_heave_tol(_ax), 3))


# --- fixed layout choices (not searched) -------------------------------
# The pushrod's mount on the LCA, mm inboard of the LBJ. 135, not 95: the
# bought rim moved the gear stack and the motor 29 mm inboard
# (fs_corner.brake_layout), and the motor's inboard end then swung through
# the pushrod's lower rod end at lock (-16 mm by a python sweep; the app's
# clearance requirement read a clash). At 135 it passes ~7 mm clear.
PRL_IN = 135.0
AXLE = {
    "front": {"x": 0.0, "track": S.TRACK_F_MM,
              # wishbone pivot x positions relative to the axle: as wide a
              # base as the wheel allows. At full lock (25 deg inner) and
              # +-30 mm travel the rim and tire sweep inboard over the legs;
              # a 300-340 base put the rear legs 2-3 mm INTO the rim there
              # (stage_suspension's clearance requirements found it). 220-
              # 250 leaves >= 3.5 mm. The upper pivots 60 mm behind the
              # lower's front: the footwell's panel widens rearward (185 at
              # the bulkhead, 244 at the front hoop), and the roll centre
              # stays put in roll only with the upper pivots ~280 out (TARGETS'
              # note): at -100 the front pivot's tab could not reach there
              # (lateral migration -17 to -31 mm/deg), and the rear pivot,
              # past the posts' zone, hangs on the front hoop's leg (6 mm
              # ahead of it it reaches 295 out). A 195 mm base carries the
              # upper wishbone's 2 kN braking load at 9 MPa in its bolts.
              # (Further forward its tab no longer reaches the hoop at
              # that y; at 130, on a post, the pushrod ran through the
              # leg. The leg passes the rim in droop on a 1/2 in tube:
              # fs_suspension.UCA_TUBE.)
              # (-40, 155) since the roll centre's round: the front pivot
              # 40 ahead of the axle, the rear on a tab on the front hoop's
              # leg (README "The roll centres")
              "uca_dx": (-40.0, 155.0), "lca_dx": (-110.0, 140.0),
              # tie rod outer at lower-wishbone level, behind the axle.
              # 85, not 70: the bought rim's shells put the brake 29 mm
              # further inboard and the motor with it (fs_corner.LAYOUT),
              # and at 70 its inboard end swung into the tie rod at lock
              # (-0.4 mm by a python sweep with the sleeve); at 85 the rod
              # passes ~6 mm behind it, for bump steer 0.034 -> 0.048 deg
              "tro_dx": 85.0, "tro_dz": -52.0,
              # pushrod lower end on the LCA, this far inboard of the LBJ:
              # clear of the inboard end of the upright's motor sleeve
              # (fs_corner.LAYOUT; at 55 the app's clearance over the heave
              # study read -3.5 mm). 95 leaves >= 15 mm over +-32 mm
              "prl_in": PRL_IN,
              # rocker pushrod point (packaging choice: on the upper side
              # rail just behind the axle) and the damper's direction
              "rkp": (25.0, 225.0, 405.0), "damper_dir": (1.0, 0.0, 0.0),
              "arb_dir": -1.0},
    "rear": {"x": S.WHEELBASE_MM, "track": S.TRACK_R_MM,
             # the rear pivot at 95: at 120 it stood 56 mm ahead of the
             # rear plane, past the posts' zone, where no tab reaches out
             # past the panel, and the roll centre's migration could not
             # pass (-31 mm/deg); inside the zone, on a post, with the
             # plane widened to 290 it reaches y ~317 and the migration is
             # -13 (README "The roll centres"). (On the rear plane's
             # upright, at 175, the same axis held it too, but its post
             # went and the harness struts' and the TSAC's rear mount post
             # with it.)
             "uca_dx": (-170.0, 95.0), "lca_dx": (-200.0, 140.0),
             # toe link at upper-wishbone level, behind the axle: clear of
             # the accumulator below
             "tro_dx": 75.0, "tro_dz": 60.0,
             # 10 mm further in than the front's: at 135 the pushrod's
             # lower end swung within 0.1 mm of the motor's adapter plate
             # at full droop (motor_clearance)
             "prl_in": PRL_IN + 10.0,
             "rkp": (-30.0, 215.0, 395.0), "damper_dir": (-1.0, 0.0, 0.0),
             "arb_dir": 1.0,
             # the drop link runs 155 mm aft, so the bar crosses the car
             # BEHIND the rear plane (x 1744, 28 mm off the rear top's
             # surface), not ahead of it: at 90 it ran under the first 80
             # mm of the rear top V's rear member, its top 19 mm under the
             # V's axis, and the V's bolted fork, tongue and washers
             # (their plates 25 mm under the axis, fs_lugs.KINDS) stood in
             # it (587, 696 and 48 mm3 a side). Lower, it met the rear
             # bay's diagonal 5 rising to the node (2 mm at 12 lower, the
             # fork still in reach at 8); further forward, over the
             # accumulator's footprint (to x 1677.6), it would stand in its
             # way out (EV 5.3.1). The link stays level and the arm square
             # to it, so the bar's twist per degree of roll is the same
             # (7.18): the bars' tuning (fs_dynamics.SETUP) stands
             "arb_drop": 155.0,
             # the pushrod and the damper stand 74 deg apart, so the
             # rocker's damper arm turns over the pushrod into bump: the
             # arm is a plate outside the rocker's two, beside the pushrod
             # (damper_plate_side; README "Mate ranges")
             "damper_arm": "outside"},
}
# Steering lock at the inner wheel: 29.5 deg (the rack's stops, T 2.8.3),
# 23.0 at the outer: a mean of 26.25, which D 6.1.3's 9 m hairpin read at
# the car's outermost point (the front wing's endplate's front corner)
# needs 26.13 of (stage_car_dynamics.turning_circle). It is what the
# corner clears, and each wheel is held by other parts. The outer
# (toe-in) by the tie rod at the motor's rear cover, in droop: 3.15 mm at
# 25 / 21.6 with Ackermann at 50 %. The inner (toe-out) by the lower
# wishbone's rear leg against the rim, in bump: 4.8 at 25, 0.7 at 28.
# Three moves, together:
# - the lower wishbone's rear pivot slid 31 mm forward along its own axis
#   (`slides` LIR, no kinematic number changes): the leg less swept where
#   it passes the rim, 2.6 at 29.5 (LEG_RIM_GAP). It stays on the front
#   hoop, 53 mm off it, on a box bracket reaching back along its bolt
#   (fs_frame.REACH, BOX_BRACKETS). A post of its own beside the pivot
#   stood in the tie rod's sweep or the leg's path, and a post more in the
#   bay put its diagonal through the front lead's duct;
# - Ackermann 70 % (TARGETS, was 50): the inner, which has the room now,
#   turns further for the same outer, and the arm's end sits further in
#   from the kingpin, where the tie rod passes the cover further off it
#   at the outer's lock;
# - the rack 10 mm ahead of the steering arm's end (B's sixth): the bump
#   steer and the Ackermann held with the tie rod clear of the cover and
#   the rack's end clear of the slid pivot (20 mm behind the arm's end,
#   the rack's end bolt's nut met the pivot's bearing at 1.9 mm of the
#   rack's travel: rack_end_tab_clear holds the end off the pivot's
#   bracket, the suspension stage's mate_range the rest).
# Front steer (the arm ahead of the axle) was not taken: the motor's
# inboard end swings forward toward a tie rod ahead of the axle on the
# toe-out wheel, which with Ackermann is the one turned furthest, and the
# front lead's gland leaves forward there.
STEER_LOCK_DEG = 29.5
# The rack's housing ends short of the rack's ends by the travel to its
# stop and a margin: the rack end's clevis (its inboard face 20 mm inside
# the tie rod's inner point, fs_suspension) must not reach the housing's
# end before the rack's own stop at the lock + 1 mm (T 2.8.3). At the
# tie rod point less 45 the clevis met the housing at 25.75 mm of a
# 36.07 mm stop (mate_range on the suspension's `rack`).
RACK_END_INBOARD_MM = 20.0
RACK_STOP_CLEAR_MM = 2.0


def rack_housing_half(tri_y, lock_mm):
    """The rack housing's half-length: the tie rod's inner point (y) less
    the rack end's clevis and the travel to the rack's stop and a margin."""
    return float(tri_y) - RACK_END_INBOARD_MM - (float(lock_mm) + 1.0
                                                 + RACK_STOP_CLEAR_MM)
BJ_H = 92.0   # ball joints this far above/below the wheel centre (inside
#               BJ_R_MAX with room for +/-25 mm of caster offset)
ROCKER_PUSH_ARM = 50.0
ARB_ARM = 60.0
ARB_DROP = 90.0
ROCKER_ARB_ARM = 40.0
ARB_TWIST_MIN = 6.0   # deg of bar twist per deg of roll: a bar that twists
#                       less needs an impractically stiff section


# --- geometry ----------------------------------------------------------------

def rodrigues(w):
    th = np.linalg.norm(w)
    if th < 1e-14:
        K = skew(w)
        return np.eye(3) + K
    k = w / th
    K = skew(k)
    return np.eye(3) + math.sin(th) * K + (1 - math.cos(th)) * K @ K


def skew(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0.0]])


def unit(v):
    return v / np.linalg.norm(v)


def rot_axis(p, a, u, ang):
    """Rotate point p about the line through a with unit direction u."""
    return a + rodrigues(u * ang) @ (p - a)


def build_corner(axle, p):
    """The left corner's static points from the search parameters `p`."""
    L = AXLE[axle]
    x0, half = L["x"], L["track"] / 2
    cam = math.radians(STATIC_CAMBER_DEG[axle])
    toe = math.radians(STATIC_TOE_DEG[axle])
    # spin axis (outboard): camber negative = top inboard -> a_z > 0
    a = np.array([-math.sin(toe) * math.cos(cam), math.cos(toe) * math.cos(cam),
                  -math.sin(cam)])
    # contact patch at half track, wheel centre above it along the plane
    d_down = unit(np.array([0, 0, -1.0]) + a[2] * a)
    P = np.array([x0, half, 0.0])
    WC = P - WHEEL_R * d_down
    g = {"axis": a, "WC": WC, "P": P, "AXLE": axle}
    yU, zU, yL, zL, sU, sL, dyU, dyL, dxU, dxL = p[:10]
    # the pivot axes' plan-view slopes (dy per dx): an axis yawed to follow
    # a side panel that tapers (the frame is wider at the front hoop than
    # at the bulkhead) reaches further out at one end
    tU, tL = (list(p[10:12]) + [0.0, 0.0])[:2]
    for name, y, z, s, t, dx in (("U", yU, zU, sU, tU, L["uca_dx"]),
                                 ("L", yL, zL, sL, tL, L["lca_dx"])):
        g[name + "IF"] = np.array([x0 + dx[0], y + t * dx[0],
                                   z + s * dx[0]])
        g[name + "IR"] = np.array([x0 + dx[1], y + t * dx[1],
                                   z + s * dx[1]])
    g["UBJ"] = np.array([WC[0] + dxU, WC[1] - dyU, WC[2] + BJ_H])
    g["LBJ"] = np.array([WC[0] + dxL, WC[1] - dyL, WC[2] - BJ_H])
    return g


def add_steer(axle, g, q):
    """Tie rod / toe link: q = (yTRI, zTRI, dyTRO[, dzTRO[, dxTRO[,
    dxTRI]]]): the inner point's width and height, the outer point's
    offset in from the kingpin, its height off the wheel centre and its
    distance behind it, and the inner point's distance behind the outer
    (the rack behind the steering arm's end, the tie rod swept back)."""
    L = AXLE[axle]
    yI, zI, dyO = q[:3]
    dz = q[3] if len(q) > 3 else L["tro_dz"]
    dx = q[4] if len(q) > 4 else L["tro_dx"]
    dxi = q[5] if len(q) > 5 else 0.0
    # outer point on the upright, behind the axle, offset from the kingpin
    # line's lateral position at that height
    zO = g["WC"][2] + dz
    t = (zO - g["LBJ"][2]) / (g["UBJ"][2] - g["LBJ"][2])
    ykp = g["LBJ"][1] + t * (g["UBJ"][1] - g["LBJ"][1])
    g["TRO"] = np.array([g["WC"][0] + dx, ykp - dyO, zO])
    g["TRI"] = np.array([g["TRO"][0] + dxi, yI, zI])
    return g


def add_rocker(axle, g, r2):
    """Pushrod, rocker, damper and ARB link from the packaging choices.
    `r2` is the damper arm (mm), or stage C's dict {r2, rkp, yaw, arb}:
    the rocker's pushrod point, the damper's yaw off the car's X axis
    (deg) and which way the ARB link leaves the rocker."""
    L = dict(AXLE[axle])
    arb_side = "opposite"
    c = r2 if isinstance(r2, dict) else {}
    if isinstance(r2, dict):
        c = r2
        r2 = c["r2"]
        L["rkp"] = tuple(c["rkp"])
        yaw = math.radians(c.get("yaw", 0.0))
        pit = math.radians(c.get("pitch", 0.0))
        sx = L["damper_dir"][0]
        L["damper_dir"] = (sx * math.cos(yaw) * math.cos(pit),
                           math.sin(yaw) * math.cos(pit), math.sin(pit))
        arb_side = c.get("arb", "opposite")
    # pushrod lower end on the LCA, `prl_in` inboard of the LBJ along the
    # wishbone's centreline toward the pivots' midpoint, 12 mm above it
    mid = (g["LIF"] + g["LIR"]) / 2
    e = unit(mid - g["LBJ"])
    g["PRL"] = g["LBJ"] + L["prl_in"] * e + np.array([0, 0, 12.0])
    Q = np.array([L["x"] + L["rkp"][0], L["rkp"][1], L["rkp"][2]])
    ep = unit(Q - g["PRL"])
    ed = unit(np.array(L["damper_dir"]))
    u = unit(np.cross(ep, ed))
    n1 = np.cross(u, ep)
    n2 = np.cross(u, ed)
    g["RKP"] = Q
    g["RKA"] = Q - ROCKER_PUSH_ARM * n1
    g["RKU"] = u
    g["RKD"] = g["RKA"] + r2 * n2
    # static damper length (DAMPER_STATIC_MM: what leaves the spring room
    # to carry the corner with its collar on the body's thread)
    L0 = DAMPER_STATIC_MM
    g["DMF"] = g["RKD"] + ed * L0
    g["DAMPER_L0"] = L0
    # The damper beside the rocker, not in its plane: with both arms square
    # to their links the pushrod and the damper's line cross below the
    # rocker (they lie in one plane), so the damper's eye and its frame eye
    # stand `doff` mm along the rocker's axis, in a clevis of the rocker's
    # side plate and an outrigger plate. Moving along the axis it turns
    # about changes no kinematic number.
    doff = c.get("doff", 0.0) if isinstance(c, dict) else 0.0
    g["RKD0"] = g["RKD"].copy()
    g["RKD"] = g["RKD"] + u * doff
    g["DMF"] = g["DMF"] + u * doff
    g["DOFF"] = doff
    # where the damper's arm stands (damper_plate_side): in the rocker's
    # two plates, or on the outside of the one beside the damper
    g["DARM"] = L.get("damper_arm", "plates")
    # the reservoir's angle about the damper's axis (deg from the rocker's
    # axis made square to the damper, toward ed x that): the frame eye's
    # bolt is square to it (Öhlins' frame: x the eye, z the reservoir)
    g["RES_DEG"] = float(c.get("res", 90.0)) if isinstance(c, dict) \
        else 90.0
    # ARB drop link: from the rocker, opposite the damper arm, along the
    # damper's line to an arm hanging down from a bar across the car
    g["RKB"] = g["RKA"] + ROCKER_ARB_ARM * {
        "opposite": -n2, "pushrod": n1, "back": -n1}[arb_side]
    g["ARBE"] = g["RKB"] + np.array([L["arb_dir"] * L.get("arb_drop",
                                                           ARB_DROP), 0,
                                     L.get("arb_dz", 0.0)])
    # the arm stands UP from the bar (the bar under the rockers, inside the
    # frame's top, not above it)
    g["ARBC"] = g["ARBE"] - np.array([0, 0, ARB_ARM])  # bar axis, along Y
    return g


# --- the kinematic solve ---------------------------------------------------

LINKS = (("LBJ", "LIF"), ("LBJ", "LIR"), ("UBJ", "UIF"), ("UBJ", "UIR"))


def pose_points(g, x):
    R = rodrigues(x[:3])
    t = x[3:]

    def f(p):
        return R @ (p - g["WC"]) + g["WC"] + t
    return R, f


def solve_pose(g, travel=0.0, rack=0.0, x0=None):
    """Upright pose (rotation vector about WC, WC displacement) at a wheel
    centre travel (z, body frame) and a rack displacement (+Y).

    With g["HOLD_TOE"] set (stage A, before the tie rod exists) the steering
    constraint is the toe held at its static value instead -- the tie rod
    stage B then finds is the one that holds it, so stage A's metrics are
    the final ones (a placeholder tie rod's bump steer moves the contact
    patch fore and aft by toe x scrub and corrupts the anti numbers)."""
    lens = [np.linalg.norm(g[a] - g[b]) for a, b in LINKS]
    hold = g.get("HOLD_TOE", False)
    if not hold:
        ltr = np.linalg.norm(g["TRO"] - g["TRI"])
        tri = g["TRI"] + np.array([0, rack, 0.0])
    a0 = g["axis"]

    def res(x):
        R, f = pose_points(g, x)
        r = [np.linalg.norm(f(g[a]) - g[b]) - l
             for (a, b), l in zip(LINKS, lens)]
        if hold:
            a = R @ a0
            r.append(100.0 * (math.atan2(-a[0], a[1])
                              - math.atan2(-a0[0], a0[1])
                              - g.get("TOE_OFF", 0.0)))
        else:
            r.append(np.linalg.norm(f(g["TRO"]) - tri) - ltr)
        r.append(x[5] - travel)
        return np.array(r)

    x = np.zeros(6) if x0 is None else np.array(x0, float)
    for _ in range(40):
        r = res(x)
        if np.max(np.abs(r)) < 1e-9:
            return x
        J = np.empty((6, 6))
        for i in range(6):
            h = 1e-6 if i < 3 else 1e-4
            dx = np.zeros(6)
            dx[i] = h
            J[:, i] = (res(x + dx) - r) / h
        x = x - np.linalg.solve(J, r)
    raise RuntimeError("pose did not converge at travel %.1f rack %.1f"
                       % (travel, rack))


def wheel_state(g, x):
    R, f = pose_points(g, x)
    a = R @ g["axis"]
    camber = math.degrees(math.atan2(-a[2], a[1]))   # + = top outboard
    toe = math.degrees(math.atan2(-a[0], a[1]))      # + = toe-in (left)
    wc = f(g["WC"])
    d = unit(np.array([0, 0, -1.0]) + a[2] * a)
    return {"camber": camber, "toe": toe, "WC": wc, "P": wc + WHEEL_R * d,
            "a": a, "f": f, "R": R}


def contact_velocity(g, travel, rack=0.0, h=0.5, x0=None):
    """Contact-patch point (fixed to the upright) and its velocity per mm of
    wheel-centre travel."""
    xm = solve_pose(g, travel - h, rack, x0)
    xp = solve_pose(g, travel + h, rack, xm)
    x = solve_pose(g, travel, rack, xm)
    s = wheel_state(g, x)
    P_local = g["P"]  # the static contact point, carried by the upright
    pm = pose_points(g, xm)[1](P_local)
    pp = pose_points(g, xp)[1](P_local)
    return s["P"], (pp - pm) / (2 * h), x


def rc_line(P, v):
    """The front-view line through the contact patch perpendicular to its
    velocity (the line to the instant centre)."""
    return np.array([P[1], P[2]]), np.array([v[2], -v[1]])


def intersect(p1, d1, p2, d2):
    A = np.array([d1, -d2]).T
    s = np.linalg.solve(A, p2 - p1)
    return p1 + s[0] * d1


def roll_centre(g, phi_deg):
    """Kinematic roll centre (y, z, body frame) at a body roll angle: the
    left wheel in bump (T/2 tan phi), the right in droop (the mirror of the
    left at the opposite travel)."""
    h = g["P"][1] * math.tan(math.radians(phi_deg))
    PL, vL, _ = contact_velocity(g, h)
    PR, vR, _ = contact_velocity(g, -h)
    PR = PR * np.array([1, -1, 1])
    vR = vR * np.array([1, -1, 1])
    p1, d1 = rc_line(PL, vL)
    p2, d2 = rc_line(PR, vR)
    if abs(phi_deg) < 1e-9:
        # symmetric: the line meets the centreline
        s = -p1[0] / d1[0]
        return np.array([0.0, p1[1] + s * d1[1]])
    return intersect(p1, d1, p2, d2)


# --- metrics -----------------------------------------------------------------

def static_metrics(axle, g):
    m = {}
    U, Lb, P = g["UBJ"], g["LBJ"], g["P"]
    dz = U[2] - Lb[2]
    m["kpi_deg"] = math.degrees(math.atan2(Lb[1] - U[1], dz))
    m["caster_deg"] = math.degrees(math.atan2(U[0] - Lb[0], dz))
    s = -Lb[2] / dz
    G = Lb + s * (U - Lb)
    m["scrub_mm"] = P[1] - G[1]          # + = kingpin meets the road inboard
    m["trail_mm"] = P[0] - G[0]          # + = kingpin meets it ahead
    wc = g["WC"]
    # spindle length: wheel centre to the kingpin axis, horizontal
    t = (wc[2] - Lb[2]) / dz
    m["kingpin_offset_at_wc_mm"] = wc[1] - (Lb[1] + t * (U[1] - Lb[1]))
    m["bj_radius_mm"] = max(
        math.hypot(p[0] - wc[0], p[2] - wc[2]) for p in (U, Lb))
    return m


def kin_metrics(axle, g):
    m = static_metrics(axle, g)
    xs = solve_pose(g, 0.0)
    c0 = wheel_state(g, xs)["camber"]
    h = 5.0
    cp = wheel_state(g, solve_pose(g, h, 0, xs))["camber"]
    cm = wheel_state(g, solve_pose(g, -h, 0, xs))["camber"]
    m["camber_static_deg"] = c0
    m["camber_gain_deg_per_mm"] = (cp - cm) / (2 * h)
    m["camber_bump_deg"] = wheel_state(g, solve_pose(g, JOUNCE_MM, 0, xs))["camber"]
    m["camber_droop_deg"] = wheel_state(g, solve_pose(g, -DROOP_MM, 0, xs))["camber"]
    half = g["P"][1]
    mm_per_deg = half * math.pi / 180
    m["roll_camber_deg_per_deg"] = 1 + m["camber_gain_deg_per_mm"] * mm_per_deg
    # roll centre: static, and its heave migration (both wheels at +-10)
    rc0 = roll_centre(g, 0.0)
    m["rc_height_mm"] = rc0[1]
    rcs = []
    for tz in (-10.0, 10.0):
        P, v, _ = contact_velocity(g, tz)
        p1, d1 = rc_line(P, v)
        s = -p1[0] / d1[0]
        # height relative to the road, which is now `tz` lower in the body
        rcs.append(p1[1] + s * d1[1] - tz)
    m["rc_heave_mm_per_mm"] = (rcs[1] - rcs[0]) / 20.0
    rc1 = roll_centre(g, 1.0)
    m["rc_lat_mm_per_deg"] = rc1[0]
    m["rc_roll1_height_mm"] = rc1[1]
    # anti features: side-view path of the contact patch
    P, v, _ = contact_velocity(g, 0.0)
    tan_sv = (-v[0] / v[2]) if axle == "front" else (v[0] / v[2])
    frac = BRAKE_BIAS_F if axle == "front" else DRIVE_FRAC_R
    m["anti_pct"] = tan_sv * S.WHEELBASE_MM / COG_H * frac * 100
    m["sv_angle_deg"] = math.degrees(math.atan(tan_sv))
    if axle == "front":
        m["anti_lift_accel_pct"] = tan_sv * S.WHEELBASE_MM / COG_H \
            * (1 - DRIVE_FRAC_R) * 100
    else:
        m["anti_lift_brake_pct"] = tan_sv * S.WHEELBASE_MM / COG_H \
            * (1 - BRAKE_BIAS_F) * 100
    m["scrub_lateral_mm_per_mm"] = v[1]
    return m


def bump_steer(g, n=13):
    xs = solve_pose(g, 0.0)
    t0 = wheel_state(g, xs)["toe"]
    curve = []
    x = xs
    for tz in np.linspace(-DROOP_MM, JOUNCE_MM, n):
        x = solve_pose(g, tz, 0, xs)
        curve.append((float(tz), wheel_state(g, x)["toe"] - t0))
    return curve


def steer_angle(g, rack, travel=0.0, x0=None):
    x = solve_pose(g, travel, rack, x0)
    return wheel_state(g, x)["toe"], x


def rack_for_inner(g, inner_deg):
    """Rack travel (signed) that turns the left wheel, as the INNER wheel of
    a left turn, by `inner_deg` (a left turn is negative toe-in on it)."""
    # find the sign: which way of the rack gives toe-out of the left wheel
    t1, _ = steer_angle(g, 1.0)
    sgn = -1.0 if t1 > 0 else 1.0
    lo, hi = 0.0, 80.0
    for _ in range(50):
        mid = (lo + hi) / 2
        if -steer_angle(g, sgn * mid)[0] < inner_deg:
            lo = mid
        else:
            hi = mid
    return sgn * (lo + hi) / 2


def ackermann(g, inner_deg=20.0):
    s = rack_for_inner(g, inner_deg)
    di = -steer_angle(g, s)[0]
    do = steer_angle(g, -s)[0]
    T = 2 * g["P"][1]
    Lw = S.WHEELBASE_MM
    do_ideal = math.degrees(math.atan(1 / (1 / math.tan(math.radians(di)) + T / Lw)))
    return {"rack_mm": abs(s), "inner_deg": di, "outer_deg": do,
            "outer_ideal_deg": do_ideal,
            "ackermann_pct": (di - do) / (di - do_ideal) * 100}


def lca_angle(g, lbj_now):
    a, u = g["LIF"], unit(g["LIR"] - g["LIF"])
    r0 = g["LBJ"] - a
    r0 -= u * (r0 @ u)
    r1 = lbj_now - a
    r1 -= u * (r1 @ u)
    return math.atan2(np.cross(r0, r1) @ u, r0 @ r1)


def rocker_angle(g, prl_now, b0=0.0):
    lp = np.linalg.norm(g["RKP"] - g["PRL"])
    b = b0
    for _ in range(30):
        def fr(bb):
            return np.linalg.norm(rot_axis(g["RKP"], g["RKA"], g["RKU"], bb)
                                  - prl_now) - lp
        r = fr(b)
        if abs(r) < 1e-10:
            break
        d = (fr(b + 1e-6) - r) / 1e-6
        b -= r / d
    return b


def rocker_state(g, travel, x0=None):
    x = solve_pose(g, travel, 0, x0)
    _, f = pose_points(g, x)
    th = lca_angle(g, f(g["LBJ"]))
    u = unit(g["LIR"] - g["LIF"])
    prl = rot_axis(g["PRL"], g["LIF"], u, th)
    b = rocker_angle(g, prl)
    rkd = rot_axis(g["RKD"], g["RKA"], g["RKU"], b)
    rkb = rot_axis(g["RKB"], g["RKA"], g["RKU"], b)
    return {"damper_L": np.linalg.norm(rkd - g["DMF"]), "rocker": b,
            "lca": th, "PRL": prl, "RKD": rkd, "RKB": rkb, "x": x}


def motion_ratio_curve(g, n=13):
    out = []
    for tz in np.linspace(-DROOP_MM, JOUNCE_MM, n):
        a = rocker_state(g, tz - 0.5)["damper_L"]
        b = rocker_state(g, tz + 0.5)["damper_L"]
        out.append((float(tz), a - b))   # compression per mm of bump
    return out


def arb_twist(g, phi_deg=1.0):
    """ARB twist (deg) per degree of body roll: the arm angle about the bar
    axis (along Y) of the left drop link in bump minus the right's (mirror,
    in droop)."""
    h = g["P"][1] * math.tan(math.radians(phi_deg))

    def arm(tz):
        rkb = rocker_state(g, tz)["RKB"]
        c = g["ARBC"]
        ld = np.linalg.norm(g["RKB"] - g["ARBE"])
        # the arm end turns about the bar's axis (along Y)
        def fr(gm):
            e = rot_axis(g["ARBE"], c, np.array([0, 1.0, 0]), gm)
            return np.linalg.norm(e - rkb) - ld
        gm = 0.0
        for _ in range(30):
            r = fr(gm)
            if abs(r) < 1e-10:
                break
            gm -= r / ((fr(gm + 1e-6) - r) / 1e-6)
        return gm
    return math.degrees(arm(h) - arm(-h)) / phi_deg


# --- the motor's rear end, an obstacle that moves with the upright ---------
# AMK's DD5 in the upright's sleeve (fs_corner.MOTOR, LAYOUT; the end cap
# and what stands on it, corner_mounting): the sleeve and the cap's plate
# (r SLEEVE_OUT), the rear cover (89.9 x 20) and its adapter plate (56
# square, 4.8) standing out of the housing on the axis, the coolant ports'
# lobes and bosses with their fittings (r 54 at 70 / 110 deg from the
# corner's x, which is the car's -x), the brake union's ear (r 85 at -17.5
# deg) with the union through it, and the motor's M16 gland in the cover's
# face (r 31.5 at 180 deg) with the lead leaving it. Each is a point cloud
# on its surface (2 mm apart round its rims), so a link's clearance is the
# least distance from its axis to a point, less its radius: convex parts,
# read from outside, to ~0.3 mm.
MOTOR_GAP = 3.0       # held off it, so the app's 2 mm (corner_motion) passes
_MOTOR_LOCAL = None


def _motor_local():
    """The obstacles in the corner's frame: [(name, (N, 3) points as (u,
    x, y): u along the spin axis outboard of the wheel-centre plane, x the
    car's -x, y up)]."""
    global _MOTOR_LOCAL
    if _MOTOR_LOCAL is not None:
        return _MOTOR_LOCAL
    import corner_mounting as CMT
    import fs_corner as FC
    lay = FC.LAYOUT
    u_h = lay["motor"][0]                     # the housing's inboard end
    rc = FC.MOTOR["rear_cover"]
    pl = FC.MOTOR["rear_plate"]
    r_sl = CMT.SLEEVE_OUT
    u_cap = CMT.SLEEVE_END - CMT.CAP_T
    import corner_upright as CU
    _SL_CH = CU.MACH_BASE["sleeve_end_chamfer"]

    def cyl(r, u0, u1, ang=None, rr=None, r0=None):
        """A cylinder about the axis (or about an axis parallel to it at
        (rr, ang)), its two rims and its side, points 2 mm apart; a cone
        from r0 at u0 to r at u1 when r0 is given."""
        r0 = r if r0 is None else r0
        n = max(12, int(2 * math.pi * r / 2.0))
        th = np.linspace(0.0, 2 * math.pi, n, endpoint=False)
        us = np.linspace(u0, u1, max(2, int(abs(u1 - u0) / 2.0) + 1))
        cx, cy = (0.0, 0.0) if ang is None else (
            rr * math.cos(math.radians(ang)), rr * math.sin(math.radians(ang)))
        P = [(u, cx + ru * math.cos(t), cy + ru * math.sin(t))
             for u in us
             for ru in (r0 + (r - r0) * (u - u0) / ((u1 - u0) or 1.0),)
             for t in th]
        # the end faces' discs (a link can meet a face square on)
        for u, re in ((u0, r0), (u1, r)):
            for rk in np.arange(2.0, re, 2.0):
                m = max(6, int(2 * math.pi * rk / 2.0))
                for t in np.linspace(0, 2 * math.pi, m, endpoint=False):
                    P.append((u, cx + rk * math.cos(t), cy + rk * math.sin(t)))
        return np.array(P, float)

    def slab(ang, r0, r1, hw, u0, u1):
        """A lobe of the plate: from r0 out to r1 at `ang`, hw either side,
        its end round."""
        a = math.radians(ang)
        e = np.array([math.cos(a), math.sin(a)])
        p = np.array([-e[1], e[0]])
        P = []
        for u in np.linspace(u0, u1, max(2, int((u1 - u0) / 2.0) + 1)):
            for r in np.arange(r0, r1 + 0.1, 2.0):
                for w in np.arange(-hw, hw + 0.1, 2.0):
                    q = r * e + w * p
                    P.append((u, q[0], q[1]))
            for t in np.linspace(-math.pi / 2, math.pi / 2, 16):
                q = r1 * e + hw * (math.cos(t) * e + math.sin(t) * p)
                P.append((u, q[0], q[1]))
        return np.array(P, float)

    out = [
        # the cap's plate, its rim bevelled CAP_BEVEL on the inboard face
        ("cap", cyl(CMT.CAP_RO, u_cap, CMT.SLEEVE_END,
                    r0=CMT.CAP_RO - CMT.CAP_BEVEL)),
        # the sleeve, its end's outer edge chamfered down to the cap's rim
        ("sleeve", np.vstack([
            cyl(r_sl, CMT.SLEEVE_END, CMT.SLEEVE_END + _SL_CH[1],
                r0=CMT.CAP_RO),
            cyl(r_sl, CMT.SLEEVE_END + _SL_CH[1], u_h + 25.0)])),
        ("rear cover", cyl(rc["od_mm"] / 2.0, u_h - rc["len_mm"], u_cap)),
        ("adapter plate", cyl(pl["w_mm"] / 2.0 * math.sqrt(2.0),
                              u_h - rc["len_mm"] - pl["len_mm"],
                              u_h - rc["len_mm"])),
    ]
    for k, ang in enumerate(CMT.PORT_ANG):
        out.append((f"port lobe {k + 1}",
                    slab(ang, r_sl - 6.0, CMT.PORT_R,
                         CMT.PORT_BOSS[0] + 1.0, u_cap, CMT.SLEEVE_END)))
        # the boss and the fitting with its hose tail (G 1/8 x 8 mm barb:
        # a 14 mm hex, ~25 mm proud of the boss)
        out.append((f"coolant port {k + 1}",
                    cyl(CMT.PORT_BOSS[0], u_cap - CMT.PORT_BOSS[1] - 25.0,
                        u_cap, ang=ang, rr=CMT.PORT_R)))
    out.append(("brake union's ear",
                slab(CMT.EAR_ANG, r_sl - 6.0, CMT.EAR_R, CMT.EAR_W / 2.0,
                     CMT.SLEEVE_END - CMT.EAR_T, CMT.SLEEVE_END)))
    # the -3AN bulkhead's nut and the hose's end fitting inboard of the ear
    out.append(("brake union", cyl(8.0, CMT.SLEEVE_END - CMT.EAR_T - 22.0,
                                   CMT.SLEEVE_END - CMT.EAR_T,
                                   ang=CMT.EAR_ANG, rr=CMT.EAR_R)))
    # the M16 gland and the lead's first 20 mm, straight out of the face
    u_f = u_h - rc["len_mm"] - pl["len_mm"]
    out.append(("motor gland", cyl(10.0, u_f - 25.0, u_f,
                                   ang=CMT.GLAND["ang"],
                                   rr=CMT.GLAND["r"])))
    _MOTOR_LOCAL = out
    return out


WHEEL_GAP = 6.0      # T 2.6.4's 5 mm from the rim, and 1 for the facets
# The damper's spring against the motor's rear end reads this much over
# the app's packaging row (corner_motion, the rear: the search held 3.1 mm
# where the app read -0.5 over the travel and the roll, the spring's coils
# and the rear cover's rim as built): the search holds the spring that
# much further off. 6.8 since the app's coil stays between its seats
# (it ran half a wire past each end): the rear right then read 0.35 where
# this held 3.54, the coil's last turn ending at its nearest to the motor's
# rear cover (the left, the turn's other phase, 2.0).
SPRING_MODEL_OVER = 6.8
# This model of the wheel reads ~6 mm under the app's clearance to the
# rim (the corner stage's rows on the front: the upper wishbone 3.2 by the
# app against -2.6 here, the tie rod 8.3 / 2.4, the lower wishbone 7.3 /
# 1.8): the rim's lip is a flat ring here, its section curls. Its reading
# is credited that much.
RIM_MODEL_UNDER = 6.0
_WHEEL_LOCAL = None


def _wheel_local():
    """The wheel and the upright, in the corner's frame as _motor_local:
    the rim's inboard lip (Keizer's inner half: r 122-139 at u -102, its
    barrel r 122 outboard of it), the tire's inboard sidewall (r 139-205
    at u -106), and a proxy of the upright where its clevises and arms
    stand inboard of the rim (r <= 100 from u -70 to -40)."""
    global _WHEEL_LOCAL
    if _WHEEL_LOCAL is not None:
        return _WHEEL_LOCAL
    import corner_wheel as W

    def ring(r0, r1, u, step=3.0):
        P = []
        for r in np.arange(r0, r1 + 0.1, step):
            n = max(24, int(2 * math.pi * r / step))
            th = np.linspace(0, 2 * math.pi, n, endpoint=False)
            P += [(u, r * math.cos(t), r * math.sin(t)) for t in th]
        return np.array(P, float)

    def drum(r, u0, u1, step=3.0):
        n = max(24, int(2 * math.pi * r / step))
        th = np.linspace(0, 2 * math.pi, n, endpoint=False)
        return np.array([(u, r * math.cos(t), r * math.sin(t))
                         for u in np.arange(u0, u1 + 0.1, step)
                         for t in th], float)
    u_lip = min(W.JOINT_U[0] + z for _, z in W.INNER_RZ)
    r_lip = max(r for r, _ in W.INNER_RZ)
    _WHEEL_LOCAL = {
        "rim": np.vstack([ring(122.0, r_lip, u_lip),
                          drum(122.0, u_lip, u_lip + 40.0)]),
        "tire": ring(r_lip, S.TIRE_OD_MM / 2.0, u_lip - 4.0, 4.0),
        "upright": np.vstack([drum(100.0, -70.0, -40.0),
                              ring(51.0, 100.0, -70.0)])}
    return _WHEEL_LOCAL


def _to_car(g, P):
    ea = unit(np.asarray(g["axis"], float))
    ex = np.array([-1.0, 0.0, 0.0])
    ex = unit(ex - (ex @ ea) * ea)
    ey = np.cross(ea, ex)
    wc = np.asarray(g["WC"], float)
    return wc + P[:, :1] * ea + P[:, 1:2] * ex + P[:, 2:3] * ey


def wheel_points(g, which=("rim", "tire")):
    W_ = _wheel_local()
    return [(n, _to_car(g, W_[n])) for n in which]


def motor_points(g):
    """The obstacles at the static pose, in the car's frame: [(name, (N, 3))]."""
    ea = unit(np.asarray(g["axis"], float))
    ex = np.array([-1.0, 0.0, 0.0])
    ex = unit(ex - (ex @ ea) * ea)
    ey = np.cross(ea, ex)
    wc = np.asarray(g["WC"], float)
    return [(n, wc + P[:, :1] * ea + P[:, 1:2] * ex + P[:, 2:3] * ey)
            for n, P in _motor_local()]


def _seg_cloud(a, b, P):
    """Least distance from the points P to segment a-b."""
    ab = b - a
    t = np.clip((P - a) @ ab / max(float(ab @ ab), 1e-12), 0.0, 1.0)
    return float(np.min(np.linalg.norm(P - (a + t[:, None] * ab), axis=1)))


# the links that pass the motor's rear end: (name, inner, outer, radius,
# mm of the outer end left out: the joint's housing / rod end is the
# upright's own)
MOTOR_LINKS = (("tie rod", "TRI", "TRO", 6.35 + 0.0, 18.0),
               ("uca f", "UIF", "UBJ", 6.35, 14.0),
               ("uca r", "UIR", "UBJ", 6.35, 14.0),
               ("lca f", "LIF", "LBJ", 7.94, 14.0),
               ("lca r", "LIR", "LBJ", 7.94, 14.0),
               ("pushrod", "RKP", "PRL", 7.94, 14.0))


def motor_poses(axle, g, n_travel=5, n_rack=5):
    """The poses the corner is held over: (label, upright pose x, rack mm or
    a toe offset). Front: the lock from stop to stop (the rack's, or with
    no tie rod yet a toe offset of the lock's angle either way) at full
    rebound to full bump; rear: the travel."""
    out = []
    travels = np.linspace(-DROOP_REAL_MM, JOUNCE_MM, n_travel)
    xs0 = None
    if axle != "front":
        for tz in travels:
            xs0 = solve_pose(g, tz, 0.0, xs0)
            out.append((f"travel {tz:+.0f}", xs0, 0.0))
        return out
    if "TRO" in g and not g.get("HOLD_TOE"):
        lock = g.get("RACK_LOCK") or abs(rack_for_inner(g, STEER_LOCK_DEG))
        racks = np.linspace(-(lock + 1.0), lock + 1.0, n_rack)
        for tz in travels:
            for rk in racks:
                x = solve_pose(g, tz, rk)
                out.append((f"travel {tz:+.0f} rack {rk:+.1f}", x, rk))
        return out
    hold = dict(g)
    for tz in travels:
        for off in np.linspace(-STEER_LOCK_DEG, STEER_LOCK_DEG, n_rack):
            hold["TOE_OFF"] = math.radians(off)
            x = solve_pose(hold, tz, 0.0)
            out.append((f"travel {tz:+.0f} steer {off:+.0f}", x, 0.0))
    return out


def motor_clearance(axle, g, links=None, poses=None, wheel=False):
    """{link: (least mm to the motor's rear end over the poses, the pose,
    the obstacle)}: each link's axis against the obstacles' points, less
    its radius. The links that turn with nothing (the wishbones' legs from
    their pivots to the posed ball joints, the pushrod from the rocker to
    its posed mount, the tie rod from the rack's end to its posed outer
    point) are posed with the upright."""
    links = links or [l_ for l_ in MOTOR_LINKS if l_[1] in g and
                      l_[2] in g]
    clouds = motor_points(g)
    if wheel:
        # the rim and tire, held WHEEL_GAP - MOTOR_GAP further: read as
        # the motor's gap less that much
        clouds += [(n, P) for n, P in wheel_points(g)]
    poses = poses if poses is not None else motor_poses(axle, g)
    best = {n: (1e9, None, None) for n, *_ in links}
    u_lca = unit(g["LIR"] - g["LIF"])
    for label, x, rk in poses:
        R, f = pose_points(g, x)
        wc = np.asarray(g["WC"], float)
        tt = np.asarray(x[3:], float)
        moved = [(n, (P - wc) @ R.T + wc + tt) for n, P in clouds]
        for name, ki, ko, rad, skip in links:
            if ki == "RKP":
                th = lca_angle(g, f(g["LBJ"]))
                b = rot_axis(g["PRL"], g["LIF"], u_lca, th)
                a = np.asarray(g["RKP"], float)
            elif ki == "TRI":
                a = np.asarray(g["TRI"], float) + np.array([0.0, rk, 0.0])
                b = f(g["TRO"])
            else:
                a = np.asarray(g[ki], float)
                b = f(g[ko])
            e = b - a
            L = float(np.linalg.norm(e))
            b = a + e * (L - skip) / L
            for n, P in moved:
                c = _seg_cloud(a, b, P) - rad
                if n in ("rim", "tire"):
                    c -= WHEEL_GAP - MOTOR_GAP - RIM_MODEL_UNDER
                if c < best[name][0]:
                    best[name] = (round(c, 2), label, n)
    return best


def tierod_lca_clear(g, poses):
    """Least mm between the tie rod (its tube, 12.7) and the lower
    wishbone's legs (15.88) over the poses, the joints' own ends (the rod
    end on the upright, the leg's outer housing) left out."""
    best = 1e9
    for _, x, rk in poses:
        _, f = pose_points(g, x)
        a = np.asarray(g["TRI"], float) + np.array([0.0, rk, 0.0])
        b = f(g["TRO"])
        e = b - a
        b = a + e * (1.0 - 18.0 / float(np.linalg.norm(e)))
        lbj = f(g["LBJ"])
        for k in ("LIF", "LIR"):
            q0 = np.asarray(g[k], float)
            ee = lbj - q0
            q1 = q0 + ee * (1.0 - 14.0 / float(np.linalg.norm(ee)))
            best = min(best, _pair_clear(a, b, 6.35, q0, q1, 7.94))
    return best


def rocker_corner_clearance(axle, g):
    """{part: least mm} of the rocker group (moving_parts but the pushrod,
    which motor_clearance holds) off the corner -- the motor's rear end,
    the upright's proxy, the rim and the tire (less their extra gap) --
    over full droop, ride height and full bump, the upright posed with
    the heave."""
    out = {}
    W_ = _wheel_local()
    base = motor_points(g) + [(n, _to_car(g, W_[n]))
                              for n in ("upright", "rim", "tire")]
    wc = np.asarray(g["WC"], float)
    for tz in TRAVEL_POSES:
        rs = rocker_state(g, tz)
        R, _ = pose_points(g, rs["x"])
        tt = np.asarray(rs["x"][3:], float)
        clouds = [(n, (P - wc) @ R.T + wc + tt) for n, P in base]
        gp = g if tz == 0.0 else posed(g, tz)
        for nm, a, b, r in moving_parts(gp, g.get("AXLE")):
            if nm == "pushrod":
                continue
            a, b = np.asarray(a, float), np.asarray(b, float)
            for n, P in clouds:
                c = _seg_cloud(a, b, P) - r
                if n in ("rim", "tire"):
                    c -= WHEEL_GAP - MOTOR_GAP - RIM_MODEL_UNDER
                elif nm == "damper spring" and n not in ("upright",):
                    c -= SPRING_MODEL_OVER
                out[nm] = min(out.get(nm, 1e9), round(c, 2))
    return out


def motor_violation(axle, g, poses=None):
    return sum(max(0.0, MOTOR_GAP - c) for c, _, _ in
               motor_clearance(axle, g, poses=poses).values())


# --- the search --------------------------------------------------------------

def lm(fun, p0, lo, hi, iters=60, verbose=False):
    """Levenberg-Marquardt with box bounds (clipped), forward differences."""
    p = np.clip(np.array(p0, float), lo, hi)
    r = fun(p)
    cost = r @ r
    lam = 1e-2
    for it in range(iters):
        J = np.empty((len(r), len(p)))
        for i in range(len(p)):
            h = 1e-4 * max(1.0, abs(p[i]))
            dp = np.zeros(len(p))
            dp[i] = h
            J[:, i] = (fun(np.clip(p + dp, lo, hi)) - r) / h
        A = J.T @ J
        gr = J.T @ r
        improved = False
        for _ in range(12):
            step = np.linalg.solve(A + lam * np.diag(np.diag(A) + 1e-9), -gr)
            pn = np.clip(p + step, lo, hi)
            try:
                rn = fun(pn)
            except (RuntimeError, np.linalg.LinAlgError):
                lam *= 10
                continue
            cn = rn @ rn
            if cn < cost:
                p, r, cost = pn, rn, cn
                lam = max(lam / 3, 1e-7)
                improved = True
                break
            lam *= 10
        if verbose:
            print("  it %d cost %.4f" % (it, cost))
        if not improved or cost < 1e-8:
            break
    return p, cost


# Stage A parameters: yU, zU, yL, zL, sU, sL, dyU, dyL, dxU, dxL
def _a_bounds(axle):
    """Stage A's box: the inboard pivots' widths inside the frame's
    envelope (ENVELOPE), lower at 80-140 (a bottom rail with a tab), upper
    at 200-340; the slopes; the ball joints' offsets."""
    y0, y1 = ENVELOPE[axle]["y"]
    # The rear UCA's rear pivot (x 1660) is behind the side panel, on the
    # rear plane's uprights (y 240): fs_frame's own tab check (40 mm reach)
    # takes it at y <= 280, not the envelope's 300.
    # With the frame's side panels in the snapshot, a pivot's outward
    # bound is the panel's own reach (reach_violation, per pivot, the axis
    # free to yaw in plan), not the envelope's one number: the footwell's
    # panel runs 185 -> 244 and a tab reaches STANDOFF_MM[1] past its
    # tube wherever the pivot is.
    if FRAME_PANELS:
        y1 = yu1 = 360.0
    else:
        yu1 = min(y1, UCA_Y_MAX.get(axle, y1))
    return (np.array([y0, 200, y0, 80, -0.35, -0.35, 30, 35, -25, -25.,
                      -PLAN_SLOPE_MAX, -PLAN_SLOPE_MAX]),
            np.array([yu1, 340, y1, 140, 0.35, 0.35, 75, 75, 25, 25.,
                      PLAN_SLOPE_MAX, PLAN_SLOPE_MAX]))


# a pivot axis's plan-view slope (dy/dx): 0.25 is 14 deg of yaw, inside a
# GE..E bearing's tilt with the leg's swing and inside the tab's ears
PLAN_SLOPE_MAX = 0.25


def panel_y(axle, x, z):
    """The frame's side panel's centre plane, y at (x, z), from the
    snapshot's panel lines (fs_frame's g.panels: its lower and upper rail)."""
    pn = FRAME_PANELS["footwell" if axle == "front" else "rear"]

    def at(a, b):
        t = (x - a[0]) / (b[0] - a[0])
        return a[1] + t * (b[1] - a[1]), a[2] + t * (b[2] - a[2])
    yl, zl = at(*pn["low"])
    yu, zu = at(*pn["up"])
    t = min(1.0, max(0.0, (z - zl) / max(zu - zl, 1e-9)))
    return yl + t * (yu - yl)


POST_END_GAP = 60.0   # fs_frame.route_pickups: a post stands this far
#                       inside the panel's ends at least


def _panel_end_reach(axle, p):
    """mm from p to the surface of the member that closes the side panel
    at the end nearer p (the front hoop's leg, the bulkhead's side, the
    main hoop's, the rear plane's upright): a pivot past the posts' zone
    hangs on it."""
    pn = FRAME_PANELS["footwell" if axle == "front" else "rear"]
    (l0, l1), (u0, u1) = pn["low"], pn["up"]
    a, b = (np.asarray(l1, float), np.asarray(u1, float)) \
        if p[0] > (l0[0] + l1[0]) / 2 else \
        (np.asarray(l0, float), np.asarray(u0, float))
    mid = (a + b) / 2
    od = 2 * PANEL_TUBE_R
    best = 1e9
    for m in FRAME_MEMBERS:
        pts = np.asarray(m["points"], float)
        dm = min(_seg_dist(mid, pts[i], pts[i + 1])
                 for i in range(len(pts) - 1))
        if dm < best:
            best, od = dm, m["od"]
    return _seg_dist(np.asarray(p, float), a, b) - od / 2


def reach_violation(axle, g):
    """mm the wishbones' frame pivots stand past what a tab reaches
    (STANDOFF_MM[1] past a tube's surface): on the side panel between its
    ends (a post goes where the pivot needs one), or past the posts' zone
    on the member closing the panel; or inboard of the envelope's inner
    bound (the feet, the accumulator); summed."""
    if not FRAME_PANELS:
        return 0.0
    y_in = ENVELOPE[axle]["y"][0]
    pn = FRAME_PANELS["footwell" if axle == "front" else "rear"]
    x_lo, x_hi = pn["low"][0][0] + POST_END_GAP, \
        pn["low"][1][0] - POST_END_GAP
    v = 0.0
    for k in ("UIF", "UIR", "LIF", "LIR"):
        x, y, z = (float(c) for c in g[k])
        if x_lo < x < x_hi:
            v += max(0.0, y - (panel_y(axle, x, z) + PANEL_TUBE_R
                               + STANDOFF_MM[1]))
        elif y > panel_y(axle, x, z):
            v += max(0.0, _panel_end_reach(axle, (x, y, z))
                     - STANDOFF_MM[1])
        v += max(0.0, y_in - y)
    return v



PIVOT_Z_MIN = 75.0   # ground clearance 30 (T 2.2.1) + a 25.4 tube's radius
#                      + a tab's edge distance
PIVOT_Z_MAX = 360.0  # the upper side rails at the axles
# Where the FRAME can carry a pickup (fs_spec.PICKUP_ENVELOPE, the frame
# agent's: front y 185-250 -- the footwell's side panels; rear y 235-300 --
# the side panels outside the accumulator). Every frame pickup -- wishbone
# pivots, toe link, rocker pivot, damper eye, ARB bearing -- is held to it.
ENVELOPE = getattr(S, "PICKUP_ENVELOPE", {
    "front": {"x": (-200.0, 200.0), "y": (185.0, 250.0), "z": (70.0, 420.0)},
    "rear": {"x": (1250.0, 1700.0), "y": (235.0, 300.0), "z": (70.0, 400.0)}})


def envelope_violation(axle, pts):
    """mm outside the frame's envelope, summed over points."""
    E = ENVELOPE[axle]
    v = 0.0
    for p in pts:
        for k, i in (("x", 0), ("y", 1), ("z", 2)):
            lo, hi = E[k]
            v += max(0.0, lo - p[i]) + max(0.0, p[i] - hi)
    return v


# --- stand-off from the frame's tubes ----------------------------------------
# A pickup's clevis bolt must sit OUTSIDE the tube it tabs to (the frame
# agent's tab check measured six pickups 2-12 mm INSIDE theirs). Every frame
# pickup keeps STANDOFF_MM from the nearest welded tube's surface: at least
# 15 (the rod end's head round the bolt clears the tube), at most 38 (the
# frame's 40 mm tab reach). Measured against a snapshot of the frame's
# welded members (fs_hardpoints_frame.json, from fs_frame.design();
# `--frame-snapshot` refreshes it); the frame then re-routes to the new
# points and stage_frame.py confirms.
STANDOFF_MM = (15.0, 38.0)
_FRAME_JSON = os.path.join(HERE, "fs_hardpoints_frame.json")
_FRAME = S.load_json(_FRAME_JSON) if os.path.exists(_FRAME_JSON) else {}
FRAME_MEMBERS = _FRAME.get("members", [])
FRAME_PANELS = _FRAME.get("panels", {})
PANEL_TUBE_R = _FRAME.get("panel_tube_r", 12.7)


def _seg_dist(p, a, b):
    ab = b - a
    t = np.clip((p - a) @ ab / max(ab @ ab, 1e-12), 0.0, 1.0)
    return np.linalg.norm(p - (a + t * ab))


def standoff(p):
    """mm from p to the nearest welded tube's surface (negative: inside)."""
    p = np.asarray(p, float)
    best = 1e9
    for m in FRAME_MEMBERS:
        if m.get("bolted"):
            continue
        pts = np.asarray(m["points"], float)
        d = min(_seg_dist(p, pts[i], pts[i + 1]) for i in range(len(pts) - 1))
        best = min(best, d - m["od"] / 2)
    return best


# The moving parts the rocker search places (pushrod, rocker arms, damper
# body and shaft, ARB drop link, arm and bar) keep PART_GAP from every frame
# tube, welded or bolted: the whole car's clash sweep found the front damper
# lying IN the footwell's side panel and the rocker and pushrod through its
# upper member. Radii as fs_suspension builds them.
PART_GAP = 3.0
_SEGS = None


def _frame_segs():
    global _SEGS
    if _SEGS is None:
        a, b, r = [], [], []
        for m in FRAME_MEMBERS:
            pts = np.asarray(m["points"], float)
            for i in range(len(pts) - 1):
                a.append(pts[i]); b.append(pts[i + 1]); r.append(m["od"] / 2)
        _SEGS = (np.array(a).reshape(-1, 3), np.array(b).reshape(-1, 3),
                 np.array(r))
    return _SEGS


def _seg_clear(p0, p1, rad, n=16):
    """Least (distance to a frame tube's axis - both radii) along p0-p1."""
    A, B, R = _frame_segs()
    if not len(R):
        return 1e9
    t = np.linspace(0.0, 1.0, n + 1)[:, None]
    P = p0[None, :] + t * (p1 - p0)[None, :]            # samples
    AB = B - A
    L2 = np.maximum((AB * AB).sum(1), 1e-12)
    s = ((P[:, None, :] - A[None]) * AB[None]).sum(2) / L2[None]
    s = np.clip(s, 0.0, 1.0)
    Q = A[None] + s[..., None] * AB[None]
    d = np.linalg.norm(P[:, None, :] - Q, axis=2) - R[None] - rad
    return float(d.min())


# The damper as Öhlins draws it (vendor_step.OHLINS, their STEP's shells
# measured): s mm from the frame eye toward the shaft eye. The head with
# its adjusters (r 25, to s 48), the body tube (r 19.6, to s 126), the
# preload collar and the spring (r the larger of the collar's 27.7 and the
# chosen spring's outside radius) from the thread's start (s 34, the
# collar's highest) to the spring seat, 26 mm from the shaft eye (a plate
# dia 46, 4 thick), the shaft's 8 mm and its eye's lug (r 12) the last 22
# mm; the reservoir (r 15, its axis 45 off the damper's toward RES_DEG,
# from s 15 to 108 with its neck). The spring and the seat ride on the
# shaft: over the travel they move with the rocker's eye.
DAMPER_ENV = {"head": (8.0, 48.0, 25.0), "body": (48.0, 126.0, 19.6),
              "collar_from": 34.0, "collar_r": 27.7,
              "seat_from_shaft_eye": 26.0, "seat_r": 23.0, "seat_t": 4.0,
              "shaft_r": 12.0, "res_off": 45.0, "res_r": 15.0,
              "res_s": (15.0, 108.0)}
SPRING_OD_MM = None    # the chosen spring's (fs_dynamics.SETUP); None: 52


def spring_od(axle=None):
    """The spring's outside diameter the layout clears (fs_dynamics.SETUP's
    spring), 52 where it has none."""
    if SPRING_OD_MM is not None:
        return float(SPRING_OD_MM)
    try:
        import fs_dynamics as DY
        return float(DY.spring_envelope(axle)["od_mm"])
    except Exception:
        return 52.0


def damper_frame(g):
    """(ed: frame eye toward the shaft eye... inverted: the unit from the
    shaft eye to the frame eye, n_res: toward the reservoir, the frame
    eye's bolt axis)."""
    ed = unit(np.asarray(g["DMF"], float) - np.asarray(g["RKD"], float))
    ru = np.asarray(g["RKU"], float)
    e1 = ru - (ru @ ed) * ed
    if np.linalg.norm(e1) < 1e-6:
        e1 = np.array([0.0, 0.0, 1.0]) - ed[2] * ed
    e1 = unit(e1)
    e2 = np.cross(ed, e1)
    a = math.radians(g.get("RES_DEG", 90.0))
    n_res = math.cos(a) * e1 + math.sin(a) * e2
    return ed, n_res, unit(np.cross(ed, n_res))


def damper_parts(g, axle=None):
    """The damper's pieces as rods (name, a, b, radius)."""
    E = DAMPER_ENV
    ed, n_res, _ = damper_frame(g)
    F = np.asarray(g["DMF"], float)
    K = np.asarray(g["RKD"], float)
    down = -ed                          # from the frame eye toward the shaft
    r_sp = max(E["collar_r"], spring_od(axle) / 2.0)
    seat = K + ed * E["seat_from_shaft_eye"]
    out = [("damper head", F + down * E["head"][0], F + down * E["head"][1],
            E["head"][2]),
           ("damper body", F + down * E["body"][0], F + down * E["body"][1],
            E["body"][2]),
           ("damper spring", F + down * E["collar_from"], seat, r_sp),
           ("damper seat", seat, seat - ed * E["seat_t"], E["seat_r"]),
           ("damper shaft", seat - ed * E["seat_t"], K + ed * 8.0,
            E["shaft_r"]),
           ("damper reservoir", F + down * E["res_s"][0] + n_res
            * E["res_off"], F + down * E["res_s"][1] + n_res * E["res_off"],
            E["res_r"])]
    return out


DAMPER_PIECES = ("damper head", "damper body", "damper spring",
                 "damper seat", "damper shaft", "damper reservoir")


def moving_parts(g, axle=None):
    """(name, a, b, radius) of the parts the rocker search places, left
    side, at the pose g holds: fs_suspension's rods, the damper as
    Öhlins draws it."""
    ep = unit(g["RKP"] - g["PRL"])
    cbar = g["ARBC"].copy()
    cbar[1] = 2.0
    # the rocker is two 5 mm plates 16 apart (fs_suspension): 26 mm thick
    # along its axis, 18 wide at its arms' ends; the pushrod arm on past
    # its eye by the plate's rim round the countersunk screw (its end met
    # the rear upper rail at 18 mm of bump, where the arm cut square at
    # the eye read clear: mate_range on the built car)
    return [("pushrod", g["PRL"] + ep * 15, g["RKP"] - ep * 15, 15.88 / 2),
            ("rocker arm p", g["RKA"], g["RKP"] + ROCKER_P_RIM * unit(
                g["RKP"] - g["RKA"]), 13.0),
            ("rocker arm d",) + damper_arm(g),
            ("rocker arm b", g["RKA"], g["RKB"], 13.0),
            # the outrigger plate that makes the damper eye's clevis
            # (fs_suspension: ROCKER_PLATE_T beyond the eye's gap)
            ("rocker outrigger", g["RKA"] + 0.58 * (g.get("RKD0", g["RKD"])
                                                    - g["RKA"])
             + unit(g["RKU"]) * _outrigger_u(g),
             g.get("RKD0", g["RKD"]) + unit(g["RKU"]) * _outrigger_u(g),
             9.0)] + damper_parts(g, axle) + [
            ("drop link", g["RKB"], g["ARBE"], 4.0),
            ("arb arm", g["ARBC"], g["ARBE"], 6.0),
            ("arb bar", g["ARBC"], cbar, 15.88 / 2)]


def posed(g, travel, x0=None):
    """A copy of g with what moves in heave at `travel` (both wheels):
    the ball joints, the pushrod's lower end, the rocker's points. The
    ARB's arm does not turn in heave; the drop link follows the rocker."""
    rs = rocker_state(g, travel, x0)
    _, f = pose_points(g, rs["x"])
    out = dict(g)
    b = rs["rocker"]
    for k in ("RKP", "RKD", "RKD0", "RKB"):
        if k in g:
            out[k] = rot_axis(g[k], g["RKA"], g["RKU"], b)
    out["PRL"] = rs["PRL"]
    for k in ("UBJ", "LBJ", "TRO", "WC"):
        if k in g:
            out[k] = f(g[k])
    return out


ROCKER_P_RIM = 11.6    # fs_suspension.rocker_plates: susp_hardware.
#                        ROCKER_CSK_D / 2 and 2.5 mm
ROCKER_T = 5.0         # susp_hardware.ROCKER_PLATE_T
ROCKER_SIDE = 13.0     # a rocker plate's outside from its middle plane
#                        (susp_hardware: half the 16 mm gap and the plate)


def damper_plate_side(g):
    """mm from the rocker's middle plane to the outside of the damper
    clevis' inner ear. `DARM` "plates" (the front): the rocker's own side
    plate, the damper's arm cut in both plates. "outside" (the rear): a
    plate of its own on that side plate's outside, no arm in the plates
    themselves, so the pushrod swings past the damper's arm instead of
    into it (the arms are 74 deg apart there: README "Mate ranges")."""
    return ROCKER_SIDE + (ROCKER_T if g.get("DARM") == "outside" else 0.0)


def damper_arm(g):
    """The rocker's damper arm as a rod (a, b, radius): both plates', or
    the one plate outside them (its 18 mm width round its middle)."""
    a = np.asarray(g["RKA"], float)
    b = np.asarray(g.get("RKD0", g["RKD"]), float)
    if g.get("DARM") != "outside":
        return a, b, 13.0
    o = unit(g["RKU"]) * math.copysign(
        damper_plate_side(g) - ROCKER_T / 2, g["DOFF"])
    return a + o, b + o, 9.0


def _plate_clear(p0, p1, rad, g, n=96):
    """mm between a rod and the damper's arm as the plate it is (DARM
    "outside"): 18 wide with round ends, ROCKER_T thick, square to the
    rocker's axis. The rod's axis sampled."""
    a, b, hw = damper_arm(g)
    u = unit(g["RKU"])
    t = np.linspace(0.0, 1.0, n + 1)[:, None]
    P = p0[None, :] + t * (p1 - p0)[None, :]
    off = (P - a) @ u
    Q = P - off[:, None] * u[None, :]
    ab = b - a
    s = np.clip((Q - a) @ ab / (ab @ ab), 0.0, 1.0)
    flat = np.linalg.norm(Q - a - s[:, None] * ab[None, :], axis=1) - hw
    return float(np.hypot(np.maximum(flat, 0.0),
                          np.maximum(np.abs(off) - ROCKER_T / 2,
                                     0.0)).min()) - rad


def _outrigger_u(g):
    """Where along the rocker's axis its outrigger plate's middle is: the
    damper's eye at DOFF, its inner ear damper_plate_side out, the outer
    ear as far out again, ROCKER_T thick."""
    d = g.get("DOFF", 0.0)
    if abs(d) < 1e-6:
        return 0.0
    return math.copysign(2 * abs(d) - damper_plate_side(g)
                         + ROCKER_T / 2, d)


def _keep_out():
    """Boxes the moving parts stay out of besides the frame: the wings'
    pylons (fs_aero), which stand on the rear top and beside the bulkhead.
    ((lo xyz), (hi xyz)) per box, both sides."""
    import fs_aero as A
    out = []
    rw = A.rear_wing()
    y0, y1 = rw["pylon_y"]
    for sg in (1.0, -1.0):
        ys = sorted((sg * y0, sg * y1))
        out.append(((1575.0, ys[0], rw["pylon_foot_z"]),
                    (1700.0, ys[1], 1100.0)))
    return out


_BOXES = None


def _box_clear(p0, p1, rad, n=16):
    global _BOXES
    if _BOXES is None:
        _BOXES = [(np.array(a, float), np.array(b, float))
                  for a, b in _keep_out()]
    best = 1e9
    t = np.linspace(0.0, 1.0, n + 1)[:, None]
    P = p0[None, :] + t * (p1 - p0)[None, :]
    for lo, hi in _BOXES:
        q = np.clip(P, lo, hi)
        best = min(best, float(np.linalg.norm(P - q, axis=1).min()) - rad)
    return best


def _cyl_dist(P, b0, b1, rb):
    """Signed distance from points P to a flat-ended cylinder b0-b1."""
    ab = b1 - b0
    L = max(float(np.linalg.norm(ab)), 1e-9)
    u = ab / L
    t = (P - b0) @ u
    rho = np.linalg.norm((P - b0) - t[:, None] * u[None, :], axis=1)
    ax = np.maximum(np.maximum(-t, t - L), 0.0)     # past an end
    rad = rho - rb
    out = np.where(ax > 0.0, np.where(rad > 0.0, np.hypot(rad, ax), ax),
                   rad)
    return out


def _pair_clear(a0, a1, ra, b0, b1, rb, n=48):
    """mm between two rods (flat-ended cylinders, as fs_suspension builds
    them): each one's axis sampled against the other's cylinder, less its
    own radius, the larger of the two readings (each over-reads only at
    its own ends' rounded corners)."""
    t = np.linspace(0.0, 1.0, n + 1)[:, None]
    PA = a0[None, :] + t * (a1 - a0)[None, :]
    PB = b0[None, :] + t * (b1 - b0)[None, :]
    return max(float(_cyl_dist(PA, b0, b1, rb).min()) - ra,
               float(_cyl_dist(PB, a0, a1, ra).min()) - rb)


# pairs of moving parts that share no joint and must clear each other (the
# pushrod's and the damper shaft's eyes share the rocker's pin envelope: the
# car stage classes that pair as a joint)
# The pushrod and the damper's shaft lie in the rocker's plane when the
# damper is in it, and cross there (both arms square to their links): the
# damper stands beside the rocker (DOFF) so this pair can be held.
_PARTNERS = ("pushrod", "rocker arm p", "rocker arm b", "drop link",
             "arb arm", "arb bar")
PART_PAIRS = tuple(
    [(x, y) for x in _PARTNERS for y in DAMPER_PIECES
     if not (x == "rocker arm p" and y == "damper shaft")] +
    [("rocker arm d", "damper reservoir"), ("rocker arm d", "damper body"),
     ("rocker arm d", "damper head"), ("rocker outrigger", "damper body"),
     ("rocker outrigger", "damper head"),
     ("rocker outrigger", "damper reservoir"),
     ("pushrod", "rocker outrigger"), ("drop link", "rocker outrigger"),
     ("pushrod", "drop link"), ("pushrod", "arb arm"),
     ("pushrod", "arb bar"), ("pushrod", "rocker arm d"),
     ("pushrod", "rocker arm b"),
     ("drop link", "rocker arm p"), ("drop link", "rocker arm d"),
     ("arb bar", "rocker arm p"), ("arb bar", "rocker arm d"),
     ("arb bar", "rocker arm b")])


# The wishbones' legs are obstacles too (the whole car's clash sweep found
# the front damper's body through the upper wishbone's rear leg once the
# pushrods' mounts moved inboard): every moving part but the pushrod (which
# lands on the LCA) keeps PART_GAP from each leg.
WISHBONE_LEGS = (("lca f", "LIF", "LBJ"), ("lca r", "LIR", "LBJ"),
                 ("uca f", "UIF", "UBJ"), ("uca r", "UIR", "UBJ"),
                 # the tie rod / toe link (read at the legs' radius): the
                 # front's swept back under the damper put the reservoir
                 # on it at full bump (mate_range on the suspension)
                 ("tie rod", "TRI", "TRO"))
LEG_R = 15.88 / 2
PIVOT_R = 22.0
LEG_SWING = 8.0


def part_clearance(g, skip=(), only=None):
    """{part: mm clear of the nearest frame tube, pylon or wishbone leg,
    and pair: mm between two moving parts} (negative: into it). `skip`:
    parts left out; `only`: just these parts and the pairs they are in."""
    mp = {n: (np.asarray(a, float), np.asarray(b, float), r)
          for n, a, b, r in moving_parts(g, g.get("AXLE"))
          if n not in skip}
    if only is not None:
        keep = set(only)
        for x, y in PART_PAIRS:
            if x in keep or y in keep:
                keep |= {x, y}
        mp = {n: v for n, v in mp.items() if n in keep}
    out = {n: round(min(_seg_clear(a, b, r), _box_clear(a, b, r)), 1)
           for n, (a, b, r) in mp.items()}
    # the wishbones' pivots carry a tab and a housing: ~22 mm round each
    for n, (a, b, r) in mp.items():
        for pv in ("LIF", "LIR", "UIF", "UIR"):
            q = np.asarray(g[pv], float)
            out[n] = min(out[n], round(float(_cyl_dist(
                q[None, :], a, b, r)[0]) - PIVOT_R, 1))
    # and the rocker's own tabs (pivot, damper eye, ARB bearing) stand
    # clear of the wishbones' tabs
    for k in ("RKA", "DMF", "ARBC"):
        p = np.asarray(g[k], float)
        out[f"tab {k}"] = round(min(float(np.linalg.norm(
            p - np.asarray(g[pv], float))) for pv in
            ("LIF", "LIR", "UIF", "UIR")) - 2 * PIVOT_R, 1)
    for n, (a, b, r) in mp.items():
        for leg, p0, p1 in WISHBONE_LEGS:
            if n == "pushrod" and leg.startswith("lca"):
                continue
            q0, q1 = np.asarray(g[p0], float), np.asarray(g[p1], float)
            # the pushrod swings past the upper wishbone's legs as the
            # wheel steers and rises (the static gap is not the least):
            # it keeps LEG_SWING more there
            extra = LEG_SWING if n == "pushrod" else 0.0
            out[n] = min(out[n], round(_pair_clear(a, b, r, q0, q1, LEG_R)
                                       - extra, 1))
    for x, y in PART_PAIRS:
        if x in mp and y in mp and (only is None or x in only
                                    or y in only):
            if (x, y) == ("pushrod", "rocker arm d") and \
                    g.get("DARM") == "outside":
                # (side by side, 5 mm between: the rod round the plate
                # reads them crossed)
                out[f"{x} / {y}"] = round(_plate_clear(*mp[x], g), 1)
                continue
            out[f"{x} / {y}"] = round(_pair_clear(*mp[x], *mp[y]), 1)
    if only is not None:
        out = {k: v for k, v in out.items()
               if k in only or " / " in k or k.startswith("tab")}
    return out


def clearance_violation(g, skip=(), only=None):
    return sum(max(0.0, PART_GAP - c)
               for c in part_clearance(g, skip, only).values())


RES_GRID = tuple(range(0, 360, 20))


def choose_res(g):
    """The reservoir's angle about the damper's axis (RES_GRID) that leaves
    it farthest from everything: (deg, violation)."""
    best = None
    for a in RES_GRID:
        gg = dict(g, RES_DEG=float(a))
        # over the travel, not at rest alone: the front tie rod, swept
        # back under the damper, rises to the reservoir at full bump
        cl = {}
        for tz in TRAVEL_POSES:
            gp = gg if tz == 0.0 else posed(gg, tz)
            for k, v in part_clearance(gp, only=("damper reservoir",)
                                       ).items():
                cl[k] = min(cl.get(k, 1e9), v)
        v = sum(max(0.0, PART_GAP - c) for c in cl.values())
        lo = min(cl.values())
        if best is None or (round(v, 1), -lo) < (round(best[1], 1),
                                                   -best[2]):
            best = (a, v, lo)
    return best[0], best[1]


TRAVEL_POSES = (-DROOP_REAL_MM, 0.0, JOUNCE_MM)


def travel_violation(g, skip=()):
    """clearance_violation at full droop, ride height and full bump (the
    pushrod against the spring, the reservoir against the legs over the
    travel)."""
    v = 0.0
    for tz in TRAVEL_POSES:
        gp = g if tz == 0.0 else posed(g, tz)
        v += clearance_violation(gp, skip)
    return v


def standoff_violation(pts):
    if not FRAME_MEMBERS:
        return 0.0
    lo, hi = STANDOFF_MM
    v = 0.0
    for p in pts:
        d = standoff(p)
        v += max(0.0, lo - d) + max(0.0, d - hi)
    return v


UCA_Y_MAX = {"rear": 280.0}
RACK_END_Y_MIN = 150.0
# the tie rod's / toe link's outer point, mm from the wheel centre's height:
# inside the upright's reach (its ears <= R_OUT - 6 from the axis)
TRO_DZ_RANGE = {"front": (-45.0, -35.0), "rear": (35.0, 60.0)}
# and its fore-aft offset behind the wheel centre (AXLE's tro_dx was a
# fixed choice: a stage B variable since the motor's rear end is an
# obstacle it must pass)
TRO_DX_RANGE = {"front": (70.0, 110.0), "rear": (60.0, 80.0)}
# the tie rod's inner point behind its outer (mm; ahead where negative):
# the front's rack's fore-aft place against its steering arm's end, which
# moves the tie rod's line past the motor's rear cover and the rack's end
# past the lower wishbone's rear pivot; the rear's toe link stays square
TRI_DX_RANGE = {"front": (-20.0, 40.0), "rear": (0.0, 0.0)}
TRO_R_MAX = 95.0      # the outer point's radius from the wheel's axis (the old
#                       front sat at 92; at 100 and more the machined
#                       upright's tie rod clevis did not build)
# (the rear's toe link inner point's post stays inside the accumulator's
# length, where the harness struts and the TSAC's rear mounts land on it:
# fs_frame.tsac_mount_post)
# The rear toe link at +70 came within 1 mm of the rim over the heave study
# (the suspension stage's clearance requirement). The front tie rod at -15
# (bump steer 0.011 deg) went through the motor at full lock in bump and
# droop (the corner's clearance requirements; -2.6 mm by the python sweep):
# at -35 it clears it by 3.9 mm and the bump steer is 0.034 deg, a 0.004
# deg miss of the 0.03 target, left in the receipt.
A_BOUNDS = {a: _a_bounds(a) for a in ("front", "rear")}
A_KEYS = ("camber_gain_deg_per_mm", "rc_height_mm", "rc_heave_mm_per_mm",
          "rc_lat_mm_per_deg", "kpi_deg", "scrub_mm", "caster_deg",
          "trail_mm", "anti_pct")


MOTOR_IN_A = True


def _a_fun(axle, p, T):
    g = build_corner(axle, p)
    g["HOLD_TOE"] = True
    m = kin_metrics(axle, g)
    r = [(m[k] - T[k][0]) / T[k][1] for k in A_KEYS]
    # ball joints inside the rim envelope
    r.append(max(0.0, m["bj_radius_mm"] - BJ_R_MAX) / 0.5)
    # every inboard pivot reachable: no lower than PIVOT_Z_MIN (T 2.2.1's
    # 30 mm ground clearance plus a frame tab), no higher than the
    # upper side rail
    zs = [g[k][2] for k in ("LIF", "LIR", "UIF", "UIR")]
    r.append(max(0.0, PIVOT_Z_MIN - min(zs)) / 1.0)
    r.append(max(0.0, max(zs) - PIVOT_Z_MAX) / 1.0)
    r.append(reach_violation(axle, g) / 0.5)
    # the legs off the motor's rear end over the travel and the lock
    # (the upright turned by the lock's angle: no tie rod yet)
    if MOTOR_IN_A:
        mc = motor_clearance(axle, g, links=[
            l_ for l_ in MOTOR_LINKS if l_[0][:3] in ("uca", "lca")],
            poses=motor_poses(axle, g, 3, 7), wheel=True)
        r.append(sum(max(0.0, MOTOR_GAP - c) for c, _, _ in
                     mc.values()) / 0.5)
    return np.array(r)


def _a_worker(args):
    axle, p0, lo, hi, T = args
    try:
        return lm(lambda p: _a_fun(axle, p, T), p0, lo, hi)
    except (RuntimeError, np.linalg.LinAlgError):
        return None


def stage_a(axle, starts=10, seed=7):
    T = TARGETS[axle]
    lo, hi = A_BOUNDS[axle]
    if "--pin-outboard" in sys.argv and os.path.exists(JSON):
        # the ball joints stay where the uprights (and their cached
        # topology) were designed around: only the inboard pivots move
        prev = load()["solution"][axle]["A"]
        lo, hi = lo.copy(), hi.copy()
        lo[6:10] = hi[6:10] = prev[6:10]
    rng = np.random.default_rng(seed)
    # the stored solution first (the design as it stands: a re-search
    # starts from it), then the box's middle and random starts; the LM is
    # local, and the front's search at uca_dx -40 / 130 found -20 mm per
    # degree from the middle and -11 from the previous design
    starts0 = []
    if os.path.exists(JSON):
        prev = np.asarray(load()["solution"][axle]["A"], float)
        if len(prev) < len(lo):
            prev = np.concatenate([prev, np.zeros(len(lo) - len(prev))])
        starts0.append(np.clip(prev, lo, hi))
    p0s = [starts0[k] if k < len(starts0) else lo + (hi - lo) * (
        0.5 if k == len(starts0) else rng.random(len(lo)))
        for k in range(len(starts0) + starts)]
    _motor_local()
    _wheel_local()
    import multiprocessing as mp_
    with mp_.get_context("fork").Pool(min(len(p0s), C_WORKERS)) as pool:
        got = pool.map(_a_worker, [(axle, p0, lo, hi, T) for p0 in p0s])
    best = None
    for res in got:
        if res is not None and (best is None or res[1] < best[1]):
            best = res
    return best


def stage_b(axle, pa, starts=4, seed=11):
    T = TARGETS[axle]
    front = axle == "front"
    # inner point: anywhere the frame can carry it; outer: its lateral
    # offset from the kingpin (Ackermann at the front, free at the rear)
    # the outer point's height (below the wheel centre at the front, above
    # at the rear) is the fourth: with the rack's ends held to the frame's
    # envelope it is what can still zero the bump steer
    dz = TRO_DZ_RANGE[axle]
    dxr = TRO_DX_RANGE[axle]
    # (sixth: the inner point behind the outer, the front's rack behind
    # its steering arm's end; the rear's toe link square to the car)
    dxi = TRI_DX_RANGE[axle]
    lo = np.array([150.0, 60.0, -10.0, dz[0], dxr[0], dxi[0]])
    hi = np.array([340.0, 360.0, 60.0, dz[1], dxr[1], dxi[1]])
    # the rack's ends (front) and the toe link's inner end (rear) are
    # frame pickups too (fs_frame mounts the rack there): inside the
    # envelope
    lo[0], hi[0] = ENVELOPE[axle]["y"]
    if front:
        # The rack's ends are on the rack, not on the frame: its housing is
        # clamped to the footwell's floor. Held to the side panels'
        # envelope (y >= 185) the best bump steer was 0.048 deg once the
        # steering arm moved back for the motor; at y 164 it is 0.002 with
        # Ackermann on its 50 %. The tie rod still passes the panel's tubes
        # (fs_frame's link check).
        lo[0] = RACK_END_Y_MIN
    if not front:
        lo[1], hi[1] = max(lo[1], ENVELOPE[axle]["z"][0] + 5), \
            min(hi[1], ENVELOPE[axle]["z"][1] - 5)

    def fun(q):
        g = add_steer(axle, build_corner(axle, pa), q)
        curve = bump_steer(g, 9)
        r = [toe / T["bump_steer_deg"][1] for _, toe in curve]
        if front:
            ak = ackermann(g)
            r.append((ak["ackermann_pct"] - T["ackermann_pct"][0])
                     / T["ackermann_pct"][1])
        # the tie rod / toe link off the motor's rear end (the rack from
        # stop to stop at full rebound, ride height and full bump)
        mc = motor_clearance(axle, g, links=[MOTOR_LINKS[0]],
                             poses=motor_poses(axle, g, 3, 7), wheel=True)
        r.append(sum(max(0.0, MOTOR_GAP - c) for c, _, _ in mc.values())
                 / 0.5)
        # the tie rod over the lower wishbone's legs (the suspension
        # stage's "tierod clears lca" over the steering at droop and bump)
        ps = motor_poses(axle, g, 3, 5)
        r.append(max(0.0, 3.0 - tierod_lca_clear(g, ps)) / 0.5)
        if front:
            # the lower wishbone's rear leg off the rim at the inner lock
            # in bump (the rim's reading credited, as the tie rod's), and
            # the rack's end, at its stop, off that leg's pivot tab
            lc = motor_clearance(axle, g, links=[MOTOR_LINKS[4]],
                                 poses=motor_poses(axle, g, 3, 7),
                                 wheel=True)
            r.append(max(0.0, LEG_RIM_GAP - lc["lca r"][0]) / 0.5)
            r.append(max(0.0, 3.0 - rack_end_tab_clear(g)) / 0.5)
        # the outer point inside the upright's reach and the rim's room:
        # at r 115 the machined upright's arm met its own rim clearance
        r.append(max(0.0, math.hypot(q[3], q[4]) - TRO_R_MAX) / 0.5)
        return np.array(r)
    rng = np.random.default_rng(seed)
    best = None
    q_prev = None
    if os.path.exists(JSON):
        q_prev = list(load()["solution"][axle]["B"])
        q_prev = (q_prev + [AXLE[axle]["tro_dz"], AXLE[axle]["tro_dx"],
                            0.0][len(q_prev) - 3:])[:6]
        q_prev = np.clip(np.asarray(q_prev, float), lo, hi)
    for k in range(starts + (q_prev is not None)):
        if q_prev is not None and k == 0:
            q0 = q_prev
        else:
            q0 = lo + (hi - lo) * (0.5 if k == 0 or (q_prev is not None
                                                    and k == 1)
                                   else rng.random(len(lo)))
        try:
            q, c = lm(fun, q0, lo, hi)
        except (RuntimeError, np.linalg.LinAlgError):
            continue
        if best is None or c < best[1]:
            best = (q, c)
    return best


# the lower wishbone's rear leg off the rim's model at the inner lock in
# bump: the app's corner check reads ~2.6 more (7.4 where this read 4.8)
# and holds a wheel 5 mm off everything (T 2.6.4)
LEG_RIM_GAP = 2.5
RACK_END_R = 12.0    # the rack end's rod end and clevis round its point


def rack_end_tab_clear(g):
    """mm between the rack's end (its last 20 mm, RACK_END_R round the tie
    rod's inner point) over the rack's travel to the stop and the lower
    wishbone's rear pivot's frame tab (pivot_tab_rods)."""
    hp_lock = abs(rack_for_inner(g, STEER_LOCK_DEG)) + 1.0
    tab = pivot_tab_rods(g, "LIR")
    tri0 = np.asarray(g["TRI"], float)
    best = 1e9
    for rk in np.linspace(-hp_lock, hp_lock, 21):
        b = tri0 + np.array([0.0, rk, 0.0])
        a = b - np.array([0.0, 20.0, 0.0])
        for _, p, q, rr in tab:
            best = min(best, _pair_clear(a, b, RACK_END_R, np.asarray(p),
                                         np.asarray(q), rr))
    return best


def _solve_r2(axle, pa, qb, c):
    T = TARGETS[axle]
    c = dict(c, r2=50.0)
    for _ in range(20):
        g = add_rocker(axle, add_steer(axle, build_corner(axle, pa), qb), c)
        mr = dict(motion_ratio_curve(g, 3))[0.0]
        r2n = c["r2"] * T["motion_ratio"][0] / mr
        if abs(r2n - c["r2"]) < 1e-6:
            break
        c["r2"] = r2n
    return c, g


# Where the rocker group (rocker pivot, damper eye, ARB bearing) may sit:
# the frame carries each on a tab (STANDOFF_MM off a welded tube, which is
# the real bound), so its envelope is wider than the wishbones' -- out to
# beside the side panels and up to the hoop's height. Inside ENVELOPE the
# front damper could only lie IN the footwell's side panel (the whole car's
# clash sweep: 7000 mm^3 of damper in a tube); outboard of it, it is clear.
ROCKER_ENVELOPE = {a: {"x": ENVELOPE[a]["x"], "y": (150.0, 330.0),
                       "z": (70.0, 480.0)} for a in ENVELOPE}
# the rear bay's panel is 50 mm wider since the roll centres' round
# (fs_frame.REAR_HALF 290): its rocker group may stand 50 mm further out
ROCKER_ENVELOPE["rear"]["y"] = (150.0, 380.0)
ROCKER_DX = (-60.0, -30.0, 0.0, 30.0, 60.0)


def _nearest_welded(p):
    """(point on the nearest welded tube's axis, its radius) from p."""
    best = (1e9, None, 0.0)
    for m in FRAME_MEMBERS:
        if m.get("bolted"):
            continue
        pts = np.asarray(m["points"], float)
        for i in range(len(pts) - 1):
            a, b = pts[i], pts[i + 1]
            ab = b - a
            t = np.clip((p - a) @ ab / max(ab @ ab, 1e-12), 0.0, 1.0)
            q = a + t * ab
            dd = float(np.linalg.norm(p - q))
            if dd < best[0]:
                best = (dd, q, m["od"] / 2)
    return best[1], best[2]


ARM_CLEAR_DEG = 40.0


def rocker_tab_violation(g):
    """The rocker's pivot mount reaches from beside the rocker to its tube
    (fs_suspension.rocker_mount): its neck toward the tube must leave every
    arm of the rocker a sector of ARM_CLEAR_DEG (the arms turn ~20 deg each
    way about the pivot, and the drop link's bolt and the damper's
    outrigger stand beside the plates). The ARB
    bearing's plate housing reaches its tube along the bar: from the arm's
    side it ran through the arm. mm-equivalent violation."""
    v = 0.0
    u = unit(g["RKU"])
    c0 = np.asarray(g["RKA"], float)
    q, rt = _nearest_welded(c0)
    if q is None:
        return 0.0
    a_q = float((q - c0) @ u)
    w = (q - c0) - a_q * u
    nw = float(np.linalg.norm(w))
    if nw > 1e-6:
        for k in ("RKP", "RKD0", "RKB"):
            if k not in g:
                continue
            p = np.asarray(g[k], float) - c0
            p = p - (p @ u) * u
            ang = math.degrees(math.acos(max(-1.0, min(1.0, float(
                p @ w) / (np.linalg.norm(p) * nw)))))
            v += max(0.0, ARM_CLEAR_DEG - ang) / 4.0
    # the ARB bearing's tube inboard of the arm (or across the plate)
    ca = np.asarray(g["ARBC"], float)
    q2, _ = _nearest_welded(ca)
    if q2 is not None:
        yout = 1.0 if ca[1] > 0 else -1.0
        v += max(0.0, (q2[1] - ca[1]) * yout + 2.5)   # mm outboard of it
    return v


def _c_cost(axle, pa, qb, c, full=True):
    """(violation mm, the rocker solved, its geometry) for one choice.
    `full`: the reservoir turned to its best angle (choose_res), every
    pair held over the travel (travel_violation) and the pushrod off the
    motor's rear end (motor_clearance); else (the grid's screen) the
    static pose without the reservoir."""
    L = AXLE[axle]
    c, g = _solve_r2(axle, pa, qb, c)
    E = ROCKER_ENVELOPE[axle]
    pts = [g["RKA"], g["DMF"], g["ARBC"]]
    v = 0.0
    for p in pts:
        for k, i in (("x", 0), ("y", 1), ("z", 2)):
            lo, hi = E[k]
            v += max(0.0, lo - p[i]) + max(0.0, p[i] - hi)
    v += standoff_violation(pts)
    if full:
        res, _ = choose_res(g)
        c["res"] = float(res)
        g["RES_DEG"] = float(res)
        v += travel_violation(g)
        mc = motor_clearance(axle, g, links=[l_ for l_ in MOTOR_LINKS
                                             if l_[0] == "pushrod"],
                             wheel=True)
        v += sum(max(0.0, MOTOR_GAP - cc) for cc, _, _ in mc.values())
        v += sum(max(0.0, MOTOR_GAP - cc) for cc in
                 rocker_corner_clearance(axle, g).values())
    else:
        v += clearance_violation(g, skip=("damper reservoir",))
    v += rocker_tab_violation(g)
    # the wishbones' pivot tabs as built, at the slides the frame has
    # (C_SLIDES): their ears and bolts off every moving part over the
    # travel (the 22 mm round each unslid pivot that part_clearance holds
    # let the front rocker's damper eye, its bolt and the outrigger into
    # the upper front pivot's tab)
    if full:
        gs = apply_slides(dict(g), C_SLIDES.get(axle))
        for k in ("UIF", "UIR", "LIF", "LIR"):
            v += max(0.0, PART_GAP - pivot_tab_clearance(gs, k))
    if not 25.0 < c["r2"] < 90.0:
        v += 100.0
    # an ARB the rocker barely turns is no ARB: at least ARB_TWIST_MIN of
    # bar twist per degree of roll
    tw = abs(arb_twist(g))
    if tw < ARB_TWIST_MIN:
        v += 10.0 * (ARB_TWIST_MIN - tw)
    return v, c, g


_GRID_ARGS = None
# the pivots' slides stage C holds the tabs at (an axle's sol["slides"],
# set before stage_c runs)
C_SLIDES = {}


def _grid_init(args):
    global _GRID_ARGS
    _GRID_ARGS = args


def _grid_eval(c):
    axle, pa, qb = _GRID_ARGS
    try:
        v, c, _ = _c_cost(axle, pa, qb, c, full=False)
    except (RuntimeError, np.linalg.LinAlgError):
        return None
    return (round(v, 1), c)


PITCH_GRID = (0.0, 15.0, -15.0)
DOFF_GRID = (20.0, -20.0, 30.0, -30.0, 40.0, -40.0, 50.0, -50.0)
C_WORKERS = int(os.environ.get("FS_EV_SEARCH_JOBS", "12"))


def stage_c(axle, pa, qb, prev=None):
    """The rocker: a grid over its pushrod point (x, y, z), the damper's
    yaw and pitch, the ARB link's side and the damper's offset beside the
    rocker (DOFF_GRID), the damper arm solved for the motion ratio at
    each and screened at ride height without the reservoir; then from the
    best few a pattern search on the full cost (_c_cost: the reservoir
    turned to its best angle, every pair over the travel, the pushrod off
    the motor). The choice puts the rocker pivot, the damper's frame eye
    and the ARB bearing on tabs (STANDOFF_MM) inside ROCKER_ENVELOPE with
    every moving part PART_GAP clear, nearest the packaging choice in
    AXLE (or the rocker it had)."""
    L = AXLE[axle]
    E = ROCKER_ENVELOPE[axle]
    x0 = L["rkp"][0]
    home = tuple(prev["rkp"]) if prev else (x0, L["rkp"][1], L["rkp"][2])
    home_yaw = prev["yaw"] if prev else 0.0
    home_arb = prev["arb"] if prev else "opposite"

    def dist(c):
        return math.dist(c["rkp"], home) + abs(c["yaw"] - home_yaw) \
            + abs(c.get("pitch", 0.0)) + (0 if c["arb"] == home_arb else 5)

    grid = []
    for dx in ROCKER_DX:
        for y in np.linspace(E["y"][0], E["y"][1], 10):
            for z in np.linspace(280.0, 500.0, 9):
                for yaw in (0.0, 15.0, -15.0, 30.0, -30.0):
                    for pit in PITCH_GRID:
                        for arb in ("opposite", "pushrod"):
                            for doff in DOFF_GRID:
                                grid.append({"rkp": (x0 + dx, float(y),
                                                     float(z)),
                                             "yaw": yaw, "pitch": pit,
                                             "arb": arb, "doff": doff})
    if prev:
        grid.append({k: (tuple(v) if k == "rkp" else v)
                     for k, v in prev.items()
                     if k in ("rkp", "yaw", "pitch", "arb", "doff")})
    import multiprocessing as mp_
    with mp_.get_context("fork").Pool(C_WORKERS, _grid_init,
                                      ((axle, pa, qb),)) as pool:
        got = pool.map(_grid_eval, grid, chunksize=200)
    print(f"  {axle} C: {len(grid)} screened", flush=True)
    cands = sorted((((v, dist(c)), c) for v, c in
                    (x for x in got if x is not None)),
                   key=lambda kc: kc[0])
    # the full cost on the best screened, then a pattern search from the
    # best few (the pushrod point, the yaw, the pitch, the offset)
    head = []
    for key, c in cands[:24]:
        try:
            v, c, _ = _c_cost(axle, pa, qb, dict(c))
        except (RuntimeError, np.linalg.LinAlgError):
            continue
        head.append(((round(v, 1), dist(c)), c))
    head.sort(key=lambda kc: kc[0])
    best = None
    for key, c in head[:5]:
        cur, vk = dict(c), key
        for h in (10.0, 5.0, 2.0):
            moved = True
            while moved:
                moved = False
                steps = [("rkp", i, sg * h) for i in range(3)
                         for sg in (1.0, -1.0)] + \
                    [(k, None, sg * h) for k in ("yaw", "pitch", "doff")
                     for sg in (1.0, -1.0)]
                for k, i, dv in steps:
                    t = dict(cur)
                    if k == "rkp":
                        q = list(cur["rkp"])
                        q[i] += dv
                        t["rkp"] = tuple(q)
                    else:
                        t[k] = cur.get(k, 0.0) + dv
                        if k == "doff" and abs(t[k]) < 15.0:
                            continue
                    try:
                        v, t, _ = _c_cost(axle, pa, qb, t)
                    except (RuntimeError, np.linalg.LinAlgError):
                        continue
                    k2 = (round(v, 1), dist(t))
                    if k2 < vk:
                        cur, vk, moved = t, k2, True
        print(f"  {axle} C: start {key[0]} -> {vk[0]}", flush=True)
        if best is None or vk < best[0]:
            best = (vk, cur)
    c = dict(best[1])
    c["rkp"] = [float(v) for v in c["rkp"]]
    c["envelope_violation_mm"] = best[0][0]
    return c


def apply_slides(g, slides):
    """Slide pivots along their own axes (the wishbone's axis is unchanged,
    so is every kinematic number) and the tie rod's / toe link's inner end
    along the link (its line is unchanged; its length moves with it)."""
    for k, sv in (slides or {}).items():
        if k in ("UIF", "UIR"):
            u = unit(g["UIR"] - g["UIF"])
        elif k in ("LIF", "LIR"):
            u = unit(g["LIR"] - g["LIF"])
        elif k == "TRI":
            u = unit(g["TRI"] - g["TRO"])
        else:
            continue
        g[k] = g[k] + sv * u
    return g


def _bolt_line_clear(g, k):
    """The pivot's bolt, its head and its nut (11 mm round it, to 40 mm
    either side of the pivot: the ears stand up to 24 mm off it for the
    legs) pass the tube its tab goes to, or the tube lies beyond them along
    the bolt (a box bracket). A post 25 mm along the bolt and 9 mm off its
    line took the bolt and the nut through it."""
    other = {"UIF": "UIR", "UIR": "UIF", "LIF": "LIR", "LIR": "LIF"}[k]
    p = np.asarray(g[k], float)
    u = unit(np.asarray(g[other], float) - p)
    q, r = _nearest_welded(p)
    if q is None:
        return True
    a_q = float((q - p) @ u)
    return (_bolt_seg_clear(p, u) >= 11.0) or abs(a_q) - r >= 30.0


def _bolt_seg_clear(p, u):
    """Clearance from the bolt line (40 mm either side of p) to the
    surface of the nearest welded tube."""
    b0, b1 = p - 40.0 * u, p + 40.0 * u
    best = 1e9
    for m in FRAME_MEMBERS:
        if m.get("bolted"):
            continue
        pts = np.asarray(m["points"], float)
        for i in range(len(pts) - 1):
            for t in np.linspace(0.0, 1.0, 25):
                x = b0 + t * (b1 - b0)
                a, b = pts[i], pts[i + 1]
                ab = b - a
                s_ = np.clip((x - a) @ ab / max(ab @ ab, 1e-12), 0.0, 1.0)
                best = min(best, float(np.linalg.norm(x - (a + s_ * ab)))
                           - m["od"] / 2)
    return best


def _ear_meets(g, k):
    """One of the pivot's tab ears meets the tube its tab goes to (as
    fs_frame._ear_plane_miss and fs_suspension._to_tube read it: the
    tube's axis within 0.8 of its radius of an ear's plane, within 150 mm
    of the bolt), the ears standing the leg's room apart."""
    other = {"UIF": "UIR", "UIR": "UIF", "LIF": "LIR", "LIR": "LIF"}[k]
    p = np.asarray(g[k], float)
    u = unit(np.asarray(g[other], float) - p)
    bj = np.asarray(g["UBJ" if k[0] == "U" else "LBJ"], float)
    dl = unit(bj - p)
    cs = min(abs(float(dl @ u)), 0.999)
    sn = math.sqrt(1.0 - cs * cs)
    gap = max(12.0, 2.0 * (16.5 * cs / sn + (15.88 / 2 + 2.0) / sn + 1.0))
    best, mbest = 1e9, None
    for m in FRAME_MEMBERS:
        if m.get("bolted"):
            continue
        pts = np.asarray(m["points"], float)
        dd = min(_seg_dist(p, pts[i], pts[i + 1])
                 for i in range(len(pts) - 1)) - m["od"] / 2
        if dd < best:
            best, mbest = dd, m
    if mbest is None:
        return True
    pts = np.asarray(mbest["points"], float)
    samp = np.concatenate([pts[i] + (pts[i + 1] - pts[i]) * np.linspace(
        0, 1, max(2, int(np.linalg.norm(pts[i + 1] - pts[i]) / 2) + 1))[
        :, None] for i in range(len(pts) - 1)])
    w = samp - p
    rad = np.linalg.norm(w - np.outer(w @ u, u), axis=1)
    near = rad < 150.0
    for sg in (1.0, -1.0):
        f = np.abs((samp - (p + u * sg * (gap / 2 + 2.0))) @ u)
        if np.any(near & (f <= 0.8 * mbest["od"] / 2)):
            return True
    return False


def pivot_tab_rods(g, k):
    """The pivot's frame tab as built (fs_suspension.clevis): its two ears
    (R_EYE 12.5 round an M12 bolt, 4 mm plate, the leg's room apart, the
    gap _ear_meets reads) and the bolt with its head and nut (r 10.5, 12
    mm past each ear), as rods (name, a, b, radius) along the pivot axis."""
    other = {"UIF": "UIR", "UIR": "UIF", "LIF": "LIR", "LIR": "LIF"}[k]
    p = np.asarray(g[k], float)
    u = unit(np.asarray(g[other], float) - p)
    bj = np.asarray(g["UBJ" if k[0] == "U" else "LBJ"], float)
    cs = min(abs(float(unit(bj - p) @ u)), 0.999)
    sn = math.sqrt(1.0 - cs * cs)
    gap = max(12.0, 2.0 * (16.5 * cs / sn + (15.88 / 2 + 2.0) / sn + 1.0))
    e = gap / 2 + 4.0
    out = [("ears", p - u * e, p + u * e, 12.5),
           ("bolt", p - u * (e + 12.0), p + u * (e + 12.0), 10.5)]
    # each ear's plate from the eye to its tube, as wide as the eye (the
    # front upper pivot's rear ear took the damper eye's bolt where the
    # plate runs in to its post, outside the eye's round)
    q, _ = _nearest_welded(p)
    if q is not None:
        qa = q + u * float((p - q) @ u)
        for sg in (1.0, -1.0):
            o = u * sg * (gap / 2 + 2.0)
            out.append((f"ear {'+' if sg > 0 else '-'}", p + o, qa + o,
                        12.5))
    return out


def damper_eye_bolt(g):
    """The damper's rocker-eye screw as a rod (an M8 with its head and
    washer, r 8), across the clevis the damper stands in beside the rocker
    (DOFF)."""
    d = g.get("DOFF", 0.0)
    if abs(d) < 1e-6:
        return None
    u = unit(g["RKU"])
    s = math.copysign(1.0, d)
    a = g["RKD0"] - u * s * (13.0 + 8.0)
    # (tapped into one side, nothing proud of it, susp_hardware.joints:
    # at the front into the outrigger, its head on the side plate's inner
    # face; at the rear into the side plate, its head outside the
    # outrigger)
    if g.get("AXLE") == "front":
        b = g["RKD0"] + u * (_outrigger_u(g) + s * 2.5)
    else:
        a = g["RKD0"] + u * s * (damper_plate_side(g) - ROCKER_T + 1.0)
        b = g["RKD0"] + u * (_outrigger_u(g) + s * (2.5 + 9.0))
    return ("damper eye bolt", a, b, 8.0)


TAB_SWEEP_MM = 3.0          # the pivot tabs' check along the travel
# fs_suspension.outrigger: its round end round the damper eye's tapped
# M8, 8.5 (a 4.5 mm ligament, e/d 1.06: its tear-out in the 5 mm 7075,
# 2 x 4.5 x 5 x 330 MPa, is 15 kN against the damper's few; T 10.1.4's
# e/D 1.5 does not reach suspension tabs). At 9 it met the upper front
# pivot's bolt head at +1.3 deg with that pivot slid 4.5 mm. At 11 it took the front upper front pivot's
# bolt head unless that pivot slid 21 mm forward, which put the upper
# wishbone's leg 0.4 mm off the motor at lock and bump.
OUTRIGGER_END_R = 8.5


def pivot_tab_clearance(g, k):
    """mm (least, over the travel's poses) between the pivot's tab as
    built (pivot_tab_rods) and every moving part of the rocker group
    (moving_parts, with the damper eye's bolt). A slide along the pivot's
    axis changes no kinematic number but moves the tab's ears and bolt:
    the front upper wishbone's front tab, slid 5.5 mm back, took the
    rocker's damper eye, its bolt and the outrigger through its ear.
    Checked every TAB_SWEEP_MM of the travel, not at its ends alone: the
    outrigger's round end (r 11 round the eye as built, the search's rod
    9) passed the front upper pivot's bolt head 2.2 mm deep between ride
    height and full bump, clear at both (mate_range on the built car)."""
    best = 1e9
    tab = pivot_tab_rods(g, k)
    steps = int(math.ceil((JOUNCE_MM + DROOP_REAL_MM) / TAB_SWEEP_MM))
    for i in range(steps + 1):
        tz = -DROOP_REAL_MM + (JOUNCE_MM + DROOP_REAL_MM) * i / steps
        gp = g if abs(tz) < 1e-9 else posed(g, tz)
        mp = list(moving_parts(gp, gp.get("AXLE")))
        eb = damper_eye_bolt(gp)
        if eb is not None:
            mp.append(eb)
        if abs(_outrigger_u(gp)) > 0.0:
            eye = gp.get("RKD0", gp["RKD"]) + unit(gp["RKU"]) * \
                _outrigger_u(gp)
            mp.append(("outrigger end", eye, eye, OUTRIGGER_END_R))
        for _, a, b, r in tab:
            for n, ma, mb, mr in mp:
                if n == "pushrod" and k[0] == "L":
                    continue      # the pushrod lands on the LCA
                best = min(best, _pair_clear(
                    a, b, r, np.asarray(ma, float), np.asarray(mb, float),
                    mr))
    return best


# GE 12 E's outer ring (ISO 12240-1: d 12, D 22): the wishbones' inboard
# housings are this plus susp_hardware.HOUSING_WALL a side, as
# fs_suspension builds them (it refuses a catalogue row that disagrees)
GE12E_D_MM = 22.0


def housing_gap():
    """mm a wishbone's inboard housing keeps from a frame tube: what the
    tab's ears keep from it either side (susp_hardware.INBOARD_GAP). It
    turns on its own axis only, so not a moving part's PART_GAP."""
    import susp_hardware as HW
    return (HW.INBOARD_GAP - HW.INBOARD_HOUSING_W) / 2.0


def housing_clearance(g, k):
    """mm between a wishbone's inboard housing as built (the GE 12 E's ring
    plus its wall, INBOARD_HOUSING_W long on the pivot axis) and the
    nearest frame tube. `standoff` reads the pivot's point only: at 15.2 mm
    a searched front upper rear housing, 14 in radius and 9 either side of
    its point, stood 0.4 mm into the front hoop."""
    import susp_hardware as HW
    other = {"UIF": "UIR", "UIR": "UIF", "LIF": "LIR", "LIR": "LIF"}[k]
    p = np.asarray(g[k], float)
    u = unit(np.asarray(g[other], float) - p)
    r = GE12E_D_MM / 2 + HW.HOUSING_WALL
    h = HW.INBOARD_HOUSING_W / 2
    v = unit(np.cross(u, [0.0, 0.0, 1.0] if abs(u[2]) < 0.9
                      else [1.0, 0.0, 0.0]))
    w = np.cross(u, v)
    ang = np.linspace(0.0, 2 * math.pi, 48, endpoint=False)
    ring = r * (np.cos(ang)[:, None] * v + np.sin(ang)[:, None] * w)
    P = np.concatenate([p + s * h * u + ring
                        for s in np.linspace(-1.0, 1.0, 5)])
    A, B, R = _frame_segs()
    best = 1e9
    for a, b, rb in zip(A, B, R):
        best = min(best, float(_cyl_dist(P, a, b, rb).min()),
                   _pair_clear(p - u * h, p + u * h, r, a, b, rb))
    return best


def stage_slide(axle, sol):
    """Stand each frame pickup the wishbones and the steering own off the
    tube it tabs to (STANDOFF_MM), by the smallest slide along its own line
    (outward -- the front pivot forward, the rear rearward -- before
    inward). The tie rod's / toe link's inner end is not slid: along the
    link it moved the rear bump steer to 0.12 deg, and held off its tube
    inside stage B it cost 0.14 deg; where it sits inside a tube it needs an
    offset bracket (coordination.md), as the damper eyes do."""
    g = add_rocker(axle, add_steer(axle, build_corner(axle, sol["A"]),
                                   sol["B"]), sol["C"])
    out = {}
    lo, hi = STANDOFF_MM
    had = sol.get("slides") or {}
    for k, sign in (("UIF", -1), ("UIR", 1), ("LIF", -1), ("LIR", 1)):
        best = None
        bj = "UBJ" if k[0] == "U" else "LBJ"
        # the slide it has first (the frame was routed to it), then outward
        # (a wider base), inward only if outward cannot; the leg from the
        # pivot to its ball joint passes every tube by PART_GAP
        order = [had.get(k, 0.0)] + [x for v in np.arange(0.0, 60.5, 0.5)
                                     for x in (sign * v, -sign * v)]
        for sv in order:
            gg = apply_slides(dict(g), {k: sv})
            d = standoff(gg[k])
            leg = _seg_clear(np.asarray(gg[k], float),
                             np.asarray(gg[bj], float), 15.88 / 2)
            if lo <= d <= hi and leg >= PART_GAP and _bolt_line_clear(
                    gg, k) and _ear_meets(gg, k) and \
                    pivot_tab_clearance(gg, k) >= PART_GAP and \
                    housing_clearance(gg, k) >= housing_gap():
                best = sv
                break
        if best is None:      # no slide in reach: keep, report
            gg = apply_slides(dict(g), {k: 0.0})
            print(f"{axle} {k}: no slide in reach holds its tab; kept at "
                  f"0 (standoff {standoff(gg[k]):.1f} mm, tab "
                  f"{pivot_tab_clearance(gg, k):.1f} against "
                  f"{PART_GAP}, housing {housing_clearance(gg, k):.1f} "
                  f"against {housing_gap()})",
                  file=sys.stderr)
            best = 0.0
        if best:
            out[k] = float(best)
    return out


def corner(axle, sol):
    g = build_corner(axle, sol["A"])
    g = add_steer(axle, g, sol["B"])
    g = add_rocker(axle, g, sol["C"])
    return apply_slides(g, sol.get("slides"))


def report(axle, g):
    T = TARGETS[axle]
    m = kin_metrics(axle, g)
    bs = bump_steer(g)
    m["bump_steer_deg"] = max(abs(t) for _, t in bs)
    m["bump_steer_curve"] = bs
    mr = motion_ratio_curve(g)
    m["motion_ratio"] = dict(mr)[0.0]
    m["motion_ratio_curve"] = mr
    m["damper_stroke_used_mm"] = (rocker_state(g, -DROOP_MM)["damper_L"]
                                  - rocker_state(g, JOUNCE_MM)["damper_L"])
    m["arb_twist_deg_per_deg_roll"] = arb_twist(g)
    # what the search holds, re-read: the motor's rear end against each
    # link over the travel and the lock, every moving part over the travel
    m["motor_clearance_mm"] = {k: list(v) for k, v in
                               motor_clearance(axle, g, wheel=True).items()}
    m["rocker_corner_clearance_mm"] = rocker_corner_clearance(axle, g)
    pc = {}
    for tz in TRAVEL_POSES:
        gp = g if tz == 0.0 else posed(g, tz)
        for k, v in part_clearance(gp).items():
            if k not in pc or v < pc[k][0]:
                pc[k] = (v, tz)
    m["part_clearance_mm"] = {k: v for k, v in sorted(pc.items())}
    m["part_clearance_least_mm"] = min(v[0] for v in pc.values())
    m["damper_reservoir_deg"] = g.get("RES_DEG")
    m["spring_od_mm"] = spring_od(axle)
    if axle == "front":
        ak = ackermann(g)
        m.update({"ackermann_pct": ak["ackermann_pct"],
                  "ackermann_at": ak})
        # lock: rack travel for STEER_LOCK_DEG at the inner wheel
        s = rack_for_inner(g, STEER_LOCK_DEG)
        m["rack_travel_lock_mm"] = abs(s)
        m["outer_at_lock_deg"] = steer_angle(g, -s)[0]
    out = {}
    for k, v in m.items():
        out[k] = v
    return out, {k: (T[k][0], T[k][1], m.get(k)) for k in T}


def search(verbose=True, axles=("front", "rear"), sols=None):
    sols = dict(sols or {})
    for axle in axles:
        if "--keep-a" in sys.argv:          # the wishbones as stored
            pa = np.asarray(sols[axle]["A"], float)
            ca = float(sols[axle].get("cost_A", 0.0))
        else:
            pa, ca = stage_a(axle)
        if verbose:
            print(axle, "A cost", round(ca, 4), np.round(pa, 2))
        qb, cb = stage_b(axle, pa)
        if verbose:
            print(axle, "B cost", round(cb, 4), np.round(qb, 2))
        r2 = stage_c(axle, pa, qb)
        sols[axle] = {"A": [float(v) for v in pa], "B": [float(v) for v in qb],
                      "C": r2, "cost_A": float(ca), "cost_B": float(cb)}
    return sols


# --- the exported dicts --------------------------------------------------

PICKUP_NAMES = {
    # inboard, on the frame (car frame, both sides)
    "uca_front": "UIF", "uca_rear": "UIR", "lca_front": "LIF",
    "lca_rear": "LIR", "rocker_pivot": "RKA", "damper_frame": "DMF",
    "arb_bearing": "ARBC",
}
OUTBOARD_NAMES = {"ubj": "UBJ", "lbj": "LBJ", "tie_rod_outer": "TRO",
                  "wheel_centre": "WC", "contact_patch": "P",
                  "pushrod_lower": "PRL"}


def mirror(p):
    return [p[0], -p[1], p[2]]


def _r(p):
    return [round(float(v), 2) for v in p]


def export(sols):
    pick, outb, extra = {}, {}, {}
    for axle, sol in sols.items():
        g = corner(axle, sol)
        sides = {}
        for side, fn in (("left", lambda p: p), ("right", mirror)):
            d = {k: _r(fn(list(g[v]))) for k, v in PICKUP_NAMES.items()}
            d["tie_rod_inner" if axle == "front" else "toe_link_inner"] = \
                _r(fn(list(g["TRI"])))
            sides[side] = d
        pick[axle] = sides
        osides = {}
        for side, fn in (("left", lambda p: p), ("right", mirror)):
            d = {k: _r(fn(list(g[v]))) for k, v in OUTBOARD_NAMES.items()}
            d["rocker_pushrod"] = _r(fn(list(g["RKP"])))
            d["rocker_damper"] = _r(fn(list(g["RKD"])))
            d["rocker_arb"] = _r(fn(list(g["RKB"])))
            d["arb_arm_end"] = _r(fn(list(g["ARBE"])))
            osides[side] = d
        outb[axle] = osides
        u = g["RKU"]
        extra.setdefault("standoff_mm", {})[axle] = {
            k: round(standoff(g[v]), 1) for k, v in PICKUP_NAMES.items()}
        extra["standoff_mm"][axle]["tri"] = round(standoff(g["TRI"]), 1)
        extra[axle] = {"rocker_axis_left": _r(u),
                       "rocker_axis_right": _r(mirror(list(u))),
                       "damper_static_len_mm": round(g["DAMPER_L0"], 2),
                       "spin_axis_left": [round(float(v), 6) for v in g["axis"]]}
    return pick, outb, extra


def load():
    return S.load_json(JSON)


_DATA = load() if os.path.exists(JSON) else None
if _DATA:
    PICKUPS = _DATA["PICKUPS"]
    OUTBOARD = _DATA["OUTBOARD"]
    AXES = _DATA["AXES"]
    WHEEL_CENTRES = {a: {s: OUTBOARD[a][s]["wheel_centre"]
                         for s in ("left", "right")} for a in OUTBOARD}
    RIDE_HEIGHT_MM = _DATA["RIDE_HEIGHT_MM"]
    ACHIEVED = _DATA["ACHIEVED"]


def frame_snapshot():
    """Refresh fs_hardpoints_frame.json from the frame agent's design (it
    routes to the pickups in fs_hardpoints.json as they stand)."""
    import contextlib
    import io
    import fs_frame as F
    with contextlib.redirect_stdout(io.StringIO()):
        g = F.design()
    panels = {k: {"low": [[float(c) for c in p] for p in v["low"]],
                  "up": [[float(c) for c in p] for p in v["up"]]}
              for k, v in g.panels.items()}
    mem = [{"name": m["name"], "od": m["od"],
            "points": [[float(c) for c in p] for p in m["points"]]}
           for m in g.members + getattr(g, "_pending", [])]
    for m, row in zip(g.members + getattr(g, "_pending", []), mem):
        if F.is_bolted(m):
            row["bolted"] = True
    with open(_FRAME_JSON, "w") as fh:
        json.dump({"_doc": "the frame's members (fs_frame.design(); "
                           "bolted ones flagged), the snapshot fs_hardpoints "
                           "keeps its pickups' stand-off (welded) and its "
                           "moving parts' clearance (all) against; "
                           "--frame-snapshot refreshes",
                   "members": mem, "panels": panels,
                   "panel_tube_r": F.R_TUBE}, fh, indent=0)
    return g


def main():
    if "--frame-snapshot" in sys.argv:
        frame_snapshot()
        return
    if "--search" in sys.argv or "--export" in sys.argv:
        # --export re-derives every point and metric from the stored
        # solution (a change to the packaging code, not to the search)
        import time
        t0 = time.time()
        axles = tuple(sys.argv[sys.argv.index("--axle") + 1].split(",")) \
            if "--axle" in sys.argv else ("front", "rear")
        sols = search(axles=axles, sols=load()["solution"]) \
            if "--search" in sys.argv else load()["solution"]
        if "--stage-bc" in sys.argv:
            # the steering re-searched (its bounds moved), wishbones kept
            for axle, sol in sols.items():
                qb, cb = stage_b(axle, sol["A"])
                sol["B"] = [float(v) for v in qb]
                sol["cost_B"] = float(cb)
                sol["C"] = stage_c(axle, sol["A"], sol["B"])
                print(axle, "B", round(cb, 4), np.round(qb, 2))
        if "--stage-b-front" in sys.argv:
            # the front steering re-searched alone (its arm moved), the
            # wishbones and the rockers kept
            sol = sols["front"]
            qb, cb = stage_b("front", sol["A"])
            sol["B"], sol["cost_B"] = [float(v) for v in qb], float(cb)
            print("front B", round(cb, 4), np.round(qb, 2))
        if "--c-from" in sys.argv:
            # rockers searched elsewhere (one process an axle): their
            # stage C solutions, merged
            src = json.load(open(sys.argv[sys.argv.index("--c-from") + 1]))
            for axle, cc in src.items():
                sols[axle]["C"] = cc
        if "--stage-c" in sys.argv:
            # the rocker re-derived (a pushrod mount moved), the wishbones
            # and the steering kept
            for axle in axles:
                sol = sols[axle]
                C_SLIDES[axle] = sol.get("slides") or {}
                sol["C"] = stage_c(axle, sol["A"], sol["B"],
                                   None if "--fresh-c" in sys.argv
                                   else sol.get("C"))
        if "--stage-slide" in sys.argv or "--search" in sys.argv:
            for axle, sol in sols.items():
                sol["slides"] = stage_slide(axle, sol)
                print(axle, "slides", sol["slides"])
        pick, outb, extra = export(sols)
        ach = {}
        for axle in sols:
            full, tv = report(axle, corner(axle, sols[axle]))
            ach[axle] = {"targets": {k: {"target": v[0], "tol": v[1],
                                          "achieved": v[2]}
                                     for k, v in tv.items()},
                         "detail": full}
        data = {"_doc": "generated by fs_hardpoints.py --search; car frame "
                        "(fs_spec): X rearward from the front axle, Y left, "
                        "Z up from the road, mm",
                "solution": sols, "PICKUPS": pick, "OUTBOARD": outb,
                "AXES": extra,
                "RIDE_HEIGHT_MM": S.TARGET["ride_height_mm"],
                "WHEEL_R_MM": WHEEL_R,
                "JOUNCE_MM": JOUNCE_MM, "DROOP_MM": DROOP_MM,
                "ACHIEVED": ach,
                "search_s": round(time.time() - t0, 1) if "--search" in
                sys.argv else load().get("search_s")}
        with open(JSON, "w") as fh:
            json.dump(data, fh, indent=1, default=float)
        print("search took %.1f s" % (time.time() - t0))
    d = load()
    for axle, a in d["ACHIEVED"].items():
        print("==", axle)
        for k, v in a["targets"].items():
            print("  %-26s target %8.3f +- %-6.3g achieved %8.3f"
                  % (k, v["target"], v["tol"], v["achieved"]))
        det = a["detail"]
        for k in ("camber_static_deg", "camber_bump_deg", "camber_droop_deg",
                  "roll_camber_deg_per_deg", "rc_roll1_height_mm",
                  "sv_angle_deg", "anti_lift_accel_pct",
                  "anti_lift_brake_pct", "kingpin_offset_at_wc_mm",
                  "bj_radius_mm", "damper_stroke_used_mm",
                  "arb_twist_deg_per_deg_roll", "rack_travel_lock_mm",
                  "outer_at_lock_deg"):
            if k in det:
                print("  %-26s %8.3f" % (k, det[k]))


if __name__ == "__main__":
    main()
