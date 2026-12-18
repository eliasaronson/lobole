# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The suspension's joints as what they are: bought spherical bearings and
rod ends (the app's ISO 12240 standard parts), bolts and nuts (ISO 4017 /
4032), double-shear tabs welded to the frame's tubes, clevises on the
moving parts, bearing housings welded to the wishbones' ends, threaded
inserts in the links.

JOINTS(axle, g) lists every joint of the LEFT corner (the right is its
mirror in y; a bought part keeps its hand, so the right's are placed, not
mirrored). Each joint names:

- `a`: the part that holds the pin (a frame tab, the upright's clevis, the
  rocker's plates, the LCA's pushrod clevis, the rack's end, the ARB arm's
  end): the bearing's ball (or a deep-groove bearing) is fastened to it,
  and so is the bolt through it;
- `b`: the part that carries the bearing's outer ring or the rod end (a
  wishbone's welded housing, a link's threaded insert, a damper's eye, the
  rocker's hub, the ARB's journal);
- the bought part, its centre `c`, the bolt's axis `axis` and, for a rod
  end, `shank` (the direction from its eye into its link);
- `gap`: the clevis's inside width. A ball is clamped between bosses
  (integral misalignment spacers, narrower than the ball's land) so the
  housing round it tilts inside the gap to the bearing's own angle.

The joint is a ball (Swivel) mate between the bought part's two pieces --
the kinematic joint itself: what was a bare ball mate between the parts is
now the bearing. Where the parts turn about one axis (a wishbone's pivots,
the rocker, the ARB) the revolute stays the study's driver and the bearings
ride on it (their swivels are consistent with it). A contact requirement
holds each joint together: the ball on its bolt, the bolt in its clevis,
the outer ring in its housing (the rod end on its link), each tab on its
tube -- a gap anywhere fails a check.

Sizing (corner_loads, the frame's beam study resolves the same forces):
see `joint_loads`. The rod ends' and spherical bearings' load ratings are
not in the app's tables (SKF's catalogue has them); the bolts are checked in
double shear and the tabs in bearing, at the corner's worst case.
"""
import math

import numpy as np
import fs_hardpoints as H  # noqa: E402


# --- what each joint is ----------------------------------------------------
# GE 12 E at the wishbones' six ends: the bore the uprights' clevises were
# drilled for (BJ_BOLT_D 12), 10 deg of tilt. GE 8 E in the damper's eyes
# (an Öhlins TTX25's 8 mm eye bolts). Male rod ends, K series: M8 on the
# tie rods, toe links and pushrods, M6 on the ARB drop links; right hand at
# one end, left at the other, so turning the link sets its length (toe, ride
# height, the ARB's preload). Deep-groove 6001 pair in the rocker's hub,
# 61802 under the ARB's journal.
GE_WISHBONE = "GE 12 E"
# At a wishbone's inboard end the housing is as wide as the legs welded to
# it (a 15.88 tube's end must sit on it), 18 mm, the bearing staked in its
# middle; the tab's ears 1 mm clear of it each side, their bosses (the
# spacers) out to the ball's faces
INBOARD_HOUSING_W = 18.0
INBOARD_GAP = INBOARD_HOUSING_W + 2.0
GE_DAMPER = "GE 8 E"
ROD_M8 = ("SAKAC 8 M", "SALKAC 8 M")
ROD_M6 = ("SAKAC 6 M", "SALKAC 6 M")
ROCKER_BEARING = "6001"
ARB_BEARING = "61802"
TAB_T = 4.0            # 4130 plate, each ear of a frame tab (README "Mass
#                        round 2": not thinned until a tab's study models
#                        its clamped stack)
CLEVIS_T = 4.0         # each ear of a clevis welded to a moving part
ROCKER_PLATE_T = 5.0   # 7075 plate, each side of the rocker
ROCKER_GAP = 16.0      # between the plates: the hub's two 6001s (2 x 8)
# the countersink for the pushrod's screw (ISO 10642 M8: csh_diam 17.92,
# 90 deg) in the inboard plate, 0.3 over the head's diameter
ROCKER_CSK_D = 18.2
MOUNT_FACE = ROCKER_GAP / 2 + ROCKER_PLATE_T + 2.0   # the pivot mount's face
# Housings round an outer ring: 3 mm of wall, as wide as the ring (C)
HOUSING_WALL = 3.0
# ISO 4017 lengths (the table's series; a length nobody makes is refused)
ISO4017_L = (8, 10, 12, 16, 20, 25, 30, 35, 40, 45, 50, 55, 60, 65, 70, 80)
# ISO 4014 (partly threaded) past ISO 4017's 80: the damper eye's bolt
# through the rocker's plate, the gap the damper stands beside it in and
# the outrigger (fs_hardpoints DOFF) is longer than that; its thread b = 2 d
# + 6 for l <= 125 (ISO 4014's table), so the nut is held on the thread
ISO4014_L = (90, 100, 110, 120)


def long_bolt_stack(grip, size):
    """(length, washers under the nut, thread past the nut) of an ISO 4014
    through `grip`: the nut on the thread (its plain shank ends inside
    the grip and its washers), 2-6 threads past it."""
    P, m, h = PITCH[size], NUT_M[size], WASHER_T[size]
    d = float(size[1:])
    for L in ISO4014_L:
        b = 2 * d + 6
        for nw in (1, 2, 3, 4):
            pro = L - grip - nw * h - m
            if L - b <= grip + nw * h and 2 * P - 1e-6 <= pro <= 6 * P \
                    + 1e-6:
                return L, nw, pro
    raise SystemExit(f"no ISO 4014 {size} for a {grip:.1f} mm grip")
# the nuts are lock nuts (T 10.2.1/10.2.2: positive locking): ISO 7042
# (all-metal prevailing torque: good past 80 C, in the corners where the
# brakes and the motors run hot, and no taller than a plain nut's style 2)
# from M5 up, ISO 7040 (nylon insert) at M4, which 7042 does not make. Their
# heights (7042: m max; 7040: h max, insert included) set the screws'
# lengths: two full threads past the nut (T 10.2.4).
NUT_7040 = {"M4": 6.0, "M5": 6.8, "M6": 8.0, "M8": 9.5, "M10": 11.9,
            "M12": 14.9}
NUT_7042 = {"M5": 5.1, "M6": 6.0, "M8": 8.0, "M10": 10.0, "M12": 12.0}
NUT_18_16_6 = {"1/4-20": 0.328 * 25.4}
NUT_M = {**NUT_7040, **NUT_7042, **NUT_18_16_6}
HOT_Y = 450.0


def lock_nut(size, at=None):
    """(standard, height) of the lock nut for a bolt (`at`, where its nut
    sits, kept for a rule that would place them by temperature): ISO
    7042 where it is made (M5 up), ISO 7040 at M4, ASME B18.16.6 for
    inch sizes."""
    if size in NUT_18_16_6:
        return "asme_b18_16_6", NUT_18_16_6[size]
    if size in NUT_7042:
        return "iso7042", NUT_7042[size]
    return "iso7040", NUT_7040[size]
PITCH = {"M6": 1.0, "M8": 1.25, "M10": 1.5, "M12": 1.75}


def unit(v):
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


def perp(v, to):
    """v with its component along `to` removed, unit."""
    v, to = np.asarray(v, float), unit(to)
    return unit(v - (v @ to) * to)


def mir(p, side):
    p = np.asarray(p, float)
    return p if side == "L" else p * np.array([1, -1, 1.0])


WASHER_T = {"M6": 1.6, "M8": 1.6, "M10": 2.0, "M12": 2.5}   # ISO 7089 h


def bolt_stack(grip, size):
    """A bolt through `grip` mm with its nut: (length, washers under the
    nut, the thread standing past the nut). The table's lengths step 5 mm,
    so the stack is chosen for 2-4 threads past the nut (T 10.2.4: two
    full threads past a lock nut) (a nut needs its
    full engagement and the end its chamfer; more is a bolt that reads as
    too long): one ISO 7089 washer under the nut where it fits, two (or
    none) where one does not."""
    P, m, h = PITCH[size], NUT_M[size], WASHER_T[size]
    for nw in (1, 2, 0, 3):
        for L in ISO4017_L:
            pro = L - grip - nw * h - m
            if 2 * P - 1e-6 <= pro <= 4 * P + 1e-6:
                return L, nw, pro
    L = bolt_length(grip, size)
    return L, 1, L - grip - h - m


def snug_grip(grip, size):
    """`grip`, widened where it must be so the bolt bolt_stack picks for it
    is the shortest stocked length that spans its stack (the plates, the
    washers, the nut): 2-4 threads past the nut (T 10.2.4) can be a length
    step or more past it on an M10 and up, and a shorter stocked bolt then
    spans the stack too (check_fasteners: too long). A clevis's gap can
    take the difference, a bolt's thread cannot."""
    L, _, pro = bolt_stack(grip, size)
    shorter = [l_ for l_ in ISO4017_L if l_ < L]
    if not shorter or pro < L - shorter[-1]:
        return grip
    step = L - shorter[-1]
    out = grip + pro - step + 0.25
    L2, _, pro2 = bolt_stack(out, size)
    if L2 != L or pro2 >= step:
        raise SystemExit(f"snug_grip: no {size} grip near {grip:.2f} mm "
                         f"leaves its thread past the nut under {step} mm")
    return out


def bolt_length(grip, size, nut=True):
    need = grip + (NUT_M[size] + 2 * PITCH[size] if nut else 0.0)
    for L in ISO4017_L:
        if L >= need:
            return L
    raise SystemExit(f"no ISO 4017 {size} long enough for {need:.1f} mm")


def upright_tro_axis(axle):
    """The upright's tie-rod / toe-link clevis bolt, in the car frame
    (corner_upright.tro_bolt_axis, which is in UPRIGHT LOCAL)."""
    import corner_upright as U
    import fs_corner as C
    _, X, Y, Z = U.frame_vectors(axle)
    pts = U.points(C.choose_gears(), axle)
    b = U.tro_bolt_axis(pts)
    return unit(b[0] * X + b[1] * Y + b[2] * Z)


def joints(axle, g):
    """Every joint of the LEFT corner (see the module's doc)."""
    kp = unit(g["UBJ"] - g["LBJ"])
    u_l = unit(g["LIR"] - g["LIF"])
    u_u = unit(g["UIR"] - g["UIF"])
    ru = unit(g["RKU"])
    ed = unit(g["DMF"] - g["RKD"])
    front = axle == "front"
    out = []

    def j(key, c, axis, a, b, part, **kw):
        out.append(dict(key=key, c=np.asarray(c, float), axis=unit(axis),
                        a=a, b=b, part=part, **kw))
    # the wishbones' inboard pivots: a GE 12 E in a housing welded to the
    # wishbone, on a bolt along the pivot axis through a double-shear tab
    for key, p, ax_, wb in (("lca_f", "LIF", u_l, "lca"),
                            ("lca_r", "LIR", u_l, "lca"),
                            ("uca_f", "UIF", u_u, "uca"),
                            ("uca_r", "UIR", u_u, "uca")):
        j(key, g[p], ax_, "tab", wb, GE_WISHBONE, gap=INBOARD_GAP)
    # the ball joints: the same bearing, in the upright's clevis along the
    # kingpin (the machined upright's slot, 12 wide, its bosses 1 mm), the
    # bolt in from outside and tapped into the inner ear
    j("lbj", g["LBJ"], kp, "upright", "lca", GE_WISHBONE, gap=12.0,
      out_dir=-kp, tapped=True)
    j("ubj", g["UBJ"], kp, "upright", "uca", GE_WISHBONE, gap=12.0,
      out_dir=kp, tapped=False)
    # tie rod / toe link: RH rod end at the upright, LH at the rack / frame
    e = unit(g["TRI"] - g["TRO"])
    j("tro", g["TRO"], upright_tro_axis(axle), "upright", "tierod",
      ROD_M8[0], shank=e, gap=16.0, ear_t=10.0)
    tri_axis = perp([0, 0, 1.0], e)
    j("tri", g["TRI"], tri_axis, "rack" if front else "tab", "tierod",
      ROD_M8[1], shank=-e)
    # pushrod: RH at the LCA's clevis, LH at the rocker (ride height)
    ep = unit(g["RKP"] - g["PRL"])
    # the clevis on the LCA is drilled square to the pushrod (its bolt the
    # LCA's axis made square to the rod): no tilt at ride height
    j("prl", g["PRL"], perp(u_l, ep), "lca", "pushrod", ROD_M8[0], shank=ep)
    # (a countersunk screw, its head sunk flush in the rocker's inboard
    # plate, its nut outboard: the frame's tube stands inboard of both
    # rockers. The front's passes 1.75 mm off that plate at full bump, and
    # mate_range on the LCA found the nut and the bolt's tail on it from
    # +0.12 deg of bump, a hex head there from +1.28; the rear's met a hex
    # head from +3.47. The rocker's axis points outboard at the front,
    # inboard at the rear)
    j("rkp", g["RKP"], ru, "rocker", "pushrod", ROD_M8[1], shank=-ep,
      gap=ROCKER_GAP, head_toward=1.0 if ru[1] < 0.0 else -1.0,
      std="iso10642")
    # the rocker on two 6001s on an M12 through its tab
    # The rocker turns on a pin from ONE side: its mount reaches from
    # beside the rocker to the tube (a second ear's path to the frame
    # crossed the rocker's sweep wherever the tube lay beyond it). A 12.9
    # M12 socket-head bolt as the pin, its head on the far bearing's inner
    # ring: 3.9 kN at 14 mm is 323 MPa of bending, 3.3 on its yield.
    j("rka", g["RKA"], ru, "tab", "rocker", ROCKER_BEARING, bearing=2,
      gap=ROCKER_GAP, single=True)
    # the damper's eyes: GE 8 E, frame end on a tab, shaft end in the rocker
    # its bolt square to the reservoir's direction (Öhlins' frame: x the
    # eye, z the reservoir), which fs_hardpoints' rocker search turned
    # about the damper's axis (RES_DEG) to its clearest
    j("dmf", g["DMF"], H.damper_frame(g)[2] if "RES_DEG" in g
      else perp(ru, ed), "tab", "damper_body", GE_DAMPER, gap=10.0,
      eye_from_search="RES_DEG" in g)
    # beside the rocker (fs_hardpoints DOFF): the rocker's side plate (at
    # the rear a plate on its outside: H.damper_plate_side) is the inner
    # ear, an outrigger plate the outer, the eye between them
    doff = float(g.get("DOFF", 0.0))
    if abs(doff) > 1e-6:
        # (a screw tapped into one side of the clevis, nothing proud of
        # that side. At the front it threads into the outrigger, its head
        # on the side plate's inner face: a nut or a head outside the
        # outrigger met the upper wishbone's front pivot bolt at +1.8 deg
        # of the upper wishbone unless that pivot slid 21 mm forward,
        # which put the wishbone's leg 0.4 mm off the motor at lock and
        # bump. At the rear it threads into the side plate, its head
        # outside the outrigger: a head on the plate's inner face, between
        # the plates, met the pushrod at 15 mm of bump)
        j("rkd", g["RKD"], ru, "rocker", "damper_shaft", GE_DAMPER,
          gap=2.0 * (abs(doff) - H.damper_plate_side(g)),
          outrigger=doff,
          damper_outside=g.get("DARM") == "outside",
          tap_into="outrigger" if front else "plate")
    else:
        j("rkd", g["RKD"], ru, "rocker", "damper_shaft", GE_DAMPER,
          gap=ROCKER_GAP)
    # ARB drop link: RH at the rocker, LH at the ARB arm's clevis
    el = unit(g["ARBE"] - g["RKB"])
    # The drop link leaves the rocker 10-15 deg off its plane (it runs
    # along x to the ARB's arm; the rocker turns about RKU): on a bolt
    # along RKU its rod end sat at 11-15 deg of its 13 at ride height and
    # the rear's roll study stopped at the cone. Its bolt is square to the
    # link instead, through bosses that stand proud of both plates.
    j("rkb", g["RKB"], perp(ru, el), "rocker", "droplink", ROD_M6[0],
      shank=el, gap=ROCKER_GAP, oblique=ru)
    j("arbe", g["ARBE"], perp([0, 1.0, 0], el), "arb", "droplink",
      ROD_M6[1], shank=-el)
    # the ARB's journal in a 61802, in a housing on its tab: inboard of the
    # arm, which stands on the bar at ARBC
    j("arbc", g["ARBC"] - np.array([0, ARB_BEARING_IN[axle], 0]),
      [0, 1.0, 0],
      "tab", "arb", ARB_BEARING, bearing=1)
    return out


# the bearing's centre inboard of the arm. The front's 40: its housing
# plate hangs from the upper bulkhead support's front tube above it since
# the bulkhead rose, and at 12 the plate's top met the arm's upper end; at
# 20 the bearing itself stood under that tube (4 mm into it) once the
# followers round's rocker moved the arm forward
ARB_BEARING_IN = {"front": 40.0, "rear": 12.0}


def mirror_joint(jt):
    """The right corner's joint: points and axes mirrored in y. The bought
    part is the SAME designation (a hand is a thread, not a side)."""
    m = dict(jt)
    for k in ("c", "axis", "shank", "out_dir", "oblique"):
        if k in m and m[k] is not None:
            m[k] = mir(m[k], "R")
    return m


# --- the loads the joints carry ----------------------------------------------
def joint_loads(axle):
    """The largest force (N) each frame-side joint carries over the
    corner's load cases (fs_corner.load_cases: braking or traction,
    cornering, bump), from fs_frame_beam.corner_loads' equilibrium of the
    upright, the links, the LCA and the rocker. A link is a two-force
    member, so its outer joint carries the same: the tie rod's TRO, the
    damper's shaft eye."""
    import fs_corner as C
    import fs_frame_beam as FB
    keys = ("uca_f", "uca_r", "tri", "lca_f", "lca_r", "dmf", "rka")
    worst = {}
    for case, lc in C.load_cases(axle).items():
        for k, (p, f, mom) in zip(keys, FB.corner_loads(axle, lc["F"])):
            n = float(np.linalg.norm(f))
            if n > worst.get(k, (0.0, ""))[0]:
                worst[k] = (n, case, [round(float(x), 1) for x in f])
    worst["tro"] = worst["tri"]
    worst["rkd"] = worst["dmf"]
    return {k: {"force_n": round(v[0], 1), "case": v[1], "vector_n": v[2]}
            for k, v in worst.items()}


def bolt_shear_check(force_n, d):
    """Double shear on an 8.8 bolt's shank: tau = F / (2 A); the
    allowable 0.6 x 640 MPa (ISO 898-1 yield, von Mises shear) over 1.5."""
    tau = force_n / (2 * math.pi * d * d / 4)
    allow = 0.6 * 640.0 / 1.5
    return {"tau_mpa": round(tau, 1), "allow_mpa": round(allow, 1),
            "factor": round(allow / tau, 2) if tau else None}


def tab_bearing_check(force_n, d, t):
    """Bearing on a tab's two ears (4130, 435 MPa yield; bearing allowable
    1.5 x yield over 1.5): sigma = F / (2 d t)."""
    s = force_n / (2 * d * t)
    allow = 1.5 * 435.0 / 1.5
    return {"sigma_mpa": round(s, 1), "allow_mpa": allow,
            "factor": round(allow / s, 2) if s else None}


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


def any_x(z):
    z = unit(z)
    a = np.array([0, 0, 1.0]) if abs(z[2]) < 0.9 else np.array([1.0, 0, 0])
    return unit(a - z * (a @ z))


def quat_z(z, x=None):
    """A rotation taking local +Z to `z` (and +X to `x`, made square)."""
    z = unit(z)
    x = any_x(z) if x is None else perp(x, z)
    return quat_from_basis(x, np.cross(z, x), z)


def qmul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return [aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz]


def qinv(q):
    return [-q[0], -q[1], -q[2], q[3]]
