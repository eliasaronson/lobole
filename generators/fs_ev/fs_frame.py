# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The frame: a steel space frame DESIGNED to FS Rules 2027 T 3, its node
graph computed from the driver template, the pedals, the steering wheel, the
accumulator and the suspension pickups, then built with the tube system
(generators/chassis/chassis_frame.Frame: Curve3D bent paths, Pipes, Copes).

    layout()        stations: hoops, bulkhead, side impact band, rear bay
    design()        the node graph: members with their role and tube
    route_pickups() nodes and tabs for the suspension's inboard pickups
    check_rules()   every geometric T 3 / T 4 / EV 5 rule, against the graph
    build(d, g)     the members in the app, coped

Nothing here is a hand-typed coordinate where a rule or a template sets it:
each station says which rule or which template it comes from. Coordinates
are fs_spec's (x rearward from the front axle, y to the driver's left, z up
from the road; mm). The frame is mirrored about y = 0; members are listed
left side first and built as separate members per side (each is its own
length of tube in the shop).
"""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "chassis"))

import fs_spec as S          # noqa: E402
import fs_templates as T     # noqa: E402
import fs_rules as R         # noqa: E402

# The shop: the bender's dies (centreline radii). T 3.8.2 asks a hoop bend
# of at least 3 x OD = 76.2 mm on a 25.4 tube; the hoops are bent round the
# 101.6 die (4 x OD) for margin on the rule and on wall thinning.
FORMERS = [76.2, 101.6, 152.4]
HOOP_FORMER = 101.6
BRACE_FORMER = 101.6          # a straight member never bends; Frame wants one
WELD_GAP = 0.25               # root gap of a cope (chassis_spec.WELD_GAP)
STOCK_LENGTH = 6000.0         # tube is sold in 6 m sticks
KERF = 2.0
MATERIAL = "steel_4130_normalized"   # T 3.2.2: an alloyed steel (T 3.4.3
#                               tests in the SES); the rule studies state the
#                               rules' welded values (fs_frame_beam.WELDED)
# the rocker's pivot mount is a boxed block (fs_suspension.rocker_mount,
# its pin tapped into a 12 mm face, the box closed on the tube), not a
# sheet tab: it reaches further
REACH = {"rocker_pivot": 45.0,
         # the front lower wishbone's rear pivot slid forward along its
         # axis for the steering's lock (fs_hardpoints.STEER_LOCK_DEG)
         # stands 53 mm off the front hoop: a post of its own there stood
         # between the leg and the tie rod's sweep, and the bay's extra post
         # put its diagonal through the front lead's duct and cover
         "lca_rear": 55.0,
         # the front ARB's journal housing hangs 49 mm under the upper
         # bulkhead support's front tube: its bar crosses the footwell's
         # first bay between that tube and the bay's diagonal, which no
         # tube may cross nearer (fs_frame._design, "first_bay_down")
         "arb_bearing": 50.0}
# the pickups carried by a box bracket from a tube beyond their ears
# along the bolt (fs_suspension.u_bracket: its base reaches along the bolt
# to the tube), not by ears reaching the tube in their own planes
BOX_BRACKETS = {("front", "lca_rear")}
TAB_REACH = 40.0              # a pickup on a tab: its bolt no further than
#                               this from the tube's surface (a double-shear
#                               clevis tab of 4 mm plate; FS tabs run 25-45)

# The members' tubes where the beam study's sizing stepped them up from
# their role's T 3.2.1 minimum (the app's size_members; stage_car_loads.py
# --size writes it): {member name: [od, wall]}.
SIZES_JSON = os.path.join(HERE, "fs_frame_sizes.json")


def _load_sizes():
    if not os.path.exists(SIZES_JSON):
        return {}
    return {k: tuple(v) for k, v in S.load_json(SIZES_JSON)["sizes"].items()}


SIZES = _load_sizes()

R_TUBE = S.TUBE["impact"][0] / 2.0   # every primary member but the hoops
RH = S.TUBE["hoop"][0] / 2.0         # the front hoop's radius
RM = S.TUBE["main_hoop"][0] / 2.0    # the main hoop's


def size_name(od, wall):
    return f"{od:g}x{wall:g}"


# ---------------------------------------------------------------------------
# vector helpers
def sub(a, b):
    return tuple(a[i] - b[i] for i in range(3))


def add(a, b):
    return tuple(a[i] + b[i] for i in range(3))


def mul(a, k):
    return tuple(c * k for c in a)


def dot(a, b):
    return sum(a[i] * b[i] for i in range(3))


def norm(a):
    return math.sqrt(dot(a, a))


def unit(a):
    n = norm(a)
    return mul(a, 1.0 / n)


def lerp(a, b, t):
    return tuple(a[i] + (b[i] - a[i]) * t for i in range(3))


def at_x(a, b, x):
    """The point on line a-b at this x."""
    return lerp(a, b, (x - a[0]) / (b[0] - a[0]))


def at_x_path(path, x):
    """The point on a polyline (corners in x order, either way) at this x."""
    for a, b in zip(path, path[1:]):
        if min(a[0], b[0]) - 1e-9 <= x <= max(a[0], b[0]) + 1e-9:
            return at_x(a, b, x)
    a, b = (path[0], path[1]) if x < min(path[0][0], path[-1][0]) else \
        (path[-2], path[-1])
    return at_x(a, b, x)


def at_z(a, b, z):
    return lerp(a, b, (z - a[2]) / (b[2] - a[2]))


def mirror(p):
    return (p[0], -p[1], p[2])


def seg_point_dist(p, a, b):
    ab = sub(b, a)
    ll = dot(ab, ab)
    t = 0.0 if ll < 1e-12 else max(0.0, min(1.0, dot(sub(p, a), ab) / ll))
    return norm(sub(p, add(a, mul(ab, t)))), t


def poly_dist(p, pts):
    """Distance from p to a polyline, and the arc length where it is closest."""
    best, at, run = None, 0.0, 0.0
    for i in range(len(pts) - 1):
        d, t = seg_point_dist(p, pts[i], pts[i + 1])
        L = norm(sub(pts[i + 1], pts[i]))
        if best is None or d < best:
            best, at = d, run + t * L
        run += L
    return best, at, run


def bend_tangent(prev, corner, nxt, radius):
    """How far from a corner the bend's arc reaches along each straight."""
    u, v = unit(sub(prev, corner)), unit(sub(nxt, corner))
    turn = math.pi - math.acos(max(-1.0, min(1.0, dot(u, v))))
    return radius * math.tan(turn / 2.0), math.degrees(turn)


# ---------------------------------------------------------------------------
# the layout: every station, with where it comes from
def layout():
    p = T.percy()
    w = T.steering_wheel(p)
    hr = T.head_restraint(p)
    r = R_TUBE
    L = {"percy": p, "wheel": w, "head_restraint": hr}
    # Floor: the lower rails' centreline (fs_spec); the lowest inside chassis
    # point between the hoops is their top (T 3.15.1) [AMBIG: the rules do
    # not say "top of the floor tube"; it is the usual reading and the
    # stricter one for the SIS band's upper limit].
    L["z_floor"] = S.FRAME_FLOOR_Z
    L["lowest_inside"] = S.FRAME_FLOOR_Z + r
    # T 3.15.1: the upper SIS member COMPLETELY within 240-320 mm above it:
    # centreline in [240 + r, 320 - r]; centred in that band.
    lo = L["lowest_inside"] + 240.0 + r
    hi = L["lowest_inside"] + 320.0 - r
    L["z_sis"] = hi - 3.0
    L["sis_band_cl"] = (lo, hi)
    # Main hoop: behind the helmet by the head restraint stack (T 4.3.4's
    # 25 mm, T 5.7.2's 40 mm pad, plate, bracket), vertical in side view
    # (T 3.9.2 < 10 deg, T 3.9.4).
    L["x_mh"] = p["head"][0] + p["r_head"] + S.HEAD_RESTRAINT_STACK_MM + RM
    # Front hoop: the wheel's forward-most surface 150 mm behind its rear
    # surface (T 2.8.6: <= 250); its top the spec's margin over the wheel's
    # top (T 2.8.8). Vertical in side view (T 3.10.3 <= 20 deg).
    L["x_fh"] = w["front_x"] - S.WHEEL_BEHIND_FRONT_HOOP_MM - RH
    L["z_fh_top"] = w["top_z"] + S.FRONT_HOOP_OVER_WHEEL_MM - RH
    # Bulkhead: ahead of the pedal face by the pedal box (fs_spec); its
    # bottom member over the front wing's main element in front view
    # (fs_spec.BULKHEAD_LOW_Z, T 3.19.4), the lower front rails rising to it.
    L["x_bulkhead"] = S.PEDAL_FACE_X - S.PEDAL_TO_BULKHEAD_MM
    L["z_bulk_low"] = S.BULKHEAD_LOW_Z
    # Accumulator: behind the main hoop's rear surface by the firewall and
    # its stand-off (30 mm), on the rear bay floor (5 mm of mounts over the
    # floor tubes' tops), centred across; sized in fs_spec from the cells.
    ax, ay, az = S.ACCUMULATOR_SIZE_MM
    x0 = L["x_mh"] + RM + 30.0
    z0 = L["lowest_inside"] + 5.0
    L["accumulator"] = {"x": (x0, x0 + ax), "y": (-ay / 2.0, ay / 2.0),
                        "z": (z0, z0 + az)}
    for k in "xyz":
        for got, have in zip(L["accumulator"][k], S.ACCUMULATOR_BOX[k]):
            if abs(got - have) > 0.5:
                raise SystemExit(
                    f"fs_spec.ACCUMULATOR_BOX[{k!r}] is {S.ACCUMULATOR_BOX[k]}"
                    f" but the frame puts the accumulator at "
                    f"{L['accumulator'][k]}: update fs_spec (the accumulator "
                    f"phase reads it)")
    # Rear impact structure: 25 mm behind the TSAC (T 3.15.3) to its tubes'
    # front surface. From the box the accumulator is BUILT to (fs_spec's,
    # asserted within 0.5 mm of x0 + ax above), not the unrounded x0 + ax:
    # the two differed by 0.015 mm and the clearance read 24.985.
    L["x_rear_tsac"] = S.ACCUMULATOR_BOX["x"][1] + 25.0 + r
    L["x_rear"] = L["x_rear_tsac"]
    # The main hoop's top: as low as T 4.3.1 allows with the spec's design
    # clearance (55 mm against the rule's 50), solved.
    fh_top = (L["x_fh"], L["z_fh_top"] + RH)

    def clear(z_cl):
        return T.helmet_clearance(p, (L["x_mh"], z_cl + RM), fh_top,
                                  (L["x_rear"], 0.0))["front"]
    a, b = 600.0, 2000.0
    for _ in range(80):
        m = (a + b) / 2.0
        if clear(m) < S.HELMET_LINE_DESIGN_MM:
            a = m
        else:
            b = m
    L["z_mh_top"] = b
    # The main hoop braces land on the hoop's TOP cross bar (where the
    # hoop is loaded) and run straight to the rear plane's top corners:
    # T 3.11.3 asks >= 30 deg between hoop and brace, which in side view
    # needs the rear plane at least tan(30.5 deg) x the drop behind the
    # hoop. It moves the rear plane back past the TSAC's 25 mm.
    L["x_rear"] = max(L["x_rear_tsac"], L["x_mh"] + math.tan(
        math.radians(30.5)) * (L["z_mh_top"] - REAR_TOP_Z))
    return L


# Hoop and bay shapes. Each number says what it is for.
MH_HALF_FOOT = 300.0   # the cockpit opening template's 550 mm apexes sit
#                        100 mm ahead of the main hoop (T 4.1.1): 275 + the
#                        upper SIS member's radius + 12 mm
MH_KNEE_Z = 430.0      # where the legs start leaning in: above the upper SIS
#                        node (z_sis) by more than the bend's arc
MH_HALF_TOP = 230.0    # a 460 mm top: the TSAL stands on the centreline
#                        under it and is seen past the hoop's legs only with
#                        them 190 or more out (EV 4.10.8, 10 deg off the
#                        hoop's plane; at 160 the corners hide it 11-13 deg
#                        off), and the braces, which leave the legs, stand
#                        out of the accumulator's way up (EV 5.3.1: its lid's
#                        edge passed 0.3 mm from them at 200)
FH_HALF_KNEE = 250.0   # the cross-section template (350 wide, T 4.2) passes
#                        inside with 62 mm a side for the knees' padding
FU_BELOW_SIS = 45.0    # the bulkhead support's node under the SIS node (T 3.14.1
#                        allows 50)
FH_KNEE_DROP = 121.0   # the knee this far below the top straight: the knee-
#                        top straight keeps 60 mm between its bends for the
#                        clamp die (check_tube), as it had at 520 under a
#                        641 top
FH_HALF_TOP = 150.0    # leaves the 30 mm hoop 70 mm of straight between its
#                        knee and top bends (the clamp die needs 2 x OD = 60)
FH_BRACE_HALF = 60.0   # T 3.12.1: braces >= 100 mm apart at the hoop: 120
BULK_HALF = 185.0      # T 3.17.7: outside width 2 x 185 + 25.4 = 395.4 < 400
BULK_TOP_Z = S.BULKHEAD_LOW_Z + 315.0   # outside height 315 + 25.4 = 340.4
#                        < 350; the AIP (to the centrelines) 315 tall for
#                        the standard IA's 304.8
REAR_HALF = 290.0      # the rear upper wishbones' pivots reach y ~340 on
#                        tabs off the rear bay's panel only with its rear
#                        plane this wide (fs_hardpoints: the rear roll
#                        centre's migration); 240 was the TSAC's 200 + 12.5
#                        (T 3.15.3) + r + 15
REAR_TOP_Z = 330.0     # the TSAC protection's upper member: <= 320 mm above
#                        the lowest inside point (T 3.15.2) to its top
REAR_PLANE = "N"       # the rear plane's pattern (rear_plane): "N", a post
#                        either side and three diagonals, or "M" (four legs
#                        to REAR_M_APEX), which passed T 3.15.5 at 240 only
REAR_M_APEX = 100.0    # the M's heads on the top member, from the centre
REAR_POST_FRAC = 1 / 3  # the N's posts this fraction of the half-width
#                        out: equal bays, 1558 mm of post and diagonal and
#                        7.75 mm a side to spare under T 3.15.5 (0.25-0.36
#                        hold it too, 0.45 does not; the M: 1.25 m)
REAR_RUNG_BELOW = 25.0  # the outer bays' rung this far under the rear lower
#                        wishbone's rear pivot (its tab's tube: rear_plane)
MH_BASE_OD = 30.0      # the MH base's tube (fs_frame_beam.LADDERS_OF: the
#                        accumulator's 40 g), its underside flush with the
#                        lower rails': the floor closeout and the undertray
#                        pass under both
MH_V_HALF = 45.0       # the firewall V's feet on the MH base, off the centre
MH_BRACE_BELOW = 118.0  # the main hoop braces' heads on its legs, this far
#                        under the top's axis: 133 under its top surface
#                        (T 3.11.3: 160), below the bend, and under every
#                        line from the TSAL's lens to an eye 1.6 m up
MH_POST_BELOW = 70.0    # the post under the top's centre, where the SES load
#                        is put: its foot, where the plane's V, the
#                        crosspieces and the two stays meet, under the TSAL,
#                        which stands round the post (fs_systems.TSAL_*)
REAR_MOUNT_Y = 232.0   # the accumulator's rear bolts off the centreline
#                        (tsac_mount_nodes): its brackets' ends, EDGE past
#                        the bolts, pass inboard of the rear top cross's
#                        forks on the way out (EV 5.3.1: at 236 they rose
#                        2.3 mm into the cheeks)
REAR_V_Y = 150.0       # the rear top's rear V on its cross (see there)
HARNESS_V_IN = 75.0    # the harness plane's V lands on the rear top cross this
#                        far inboard of its end: clear of the end's joint
HARNESS_DX = 300.0     # the harness struts land this far behind the main hoop
HARNESS_STRUT_Y = 130.0  # the harness struts' nodes on the shoulder bar, off
#                        the centreline: 30 mm outboard of the shoulder
#                        belts' anchors (y 100, T 5.5.4), where the struts'
#                        forks clear the anchors' tabs and the belts' end
#                        fittings on them by 9 mm (on the anchors they
#                        stood in both)
BELT_DEG = 15.0        # the belt's slope from the shoulder to the bar's top
#                        (T 5.5.5: -20 at most; the centreline reads -17.6)
TSAC_POST_BACK = 160.0  # the accumulator's rear mount post at least this
#                        far into the container's length from its back
TSAC_POST_AT = 90.0     # where one is added for it, from the back
KINK_AHEAD = 35.0      # the rail kink's post this far ahead of the
#                        foremost front pickup
FLOOR_DIAGONALS = {"footwell": True, "cockpit": False, "rear": False}
#                        the beam model: the footwell's floor diagonals are
#                        worth 350 N.m/deg; the cockpit's and the rear bay's
#                        ~150 each, which the bonded floor panel gives back
#                        (the rear bay's floor has its own two for the
#                        accumulator's mounts: rear_floor)


# ---------------------------------------------------------------------------
# provisional suspension pickups (left side, y > 0), used until
# fs_hardpoints.py lands. Typical 10-inch FS geometry; they only have to put
# the frame's pickup nodes in the right bays.
PROVISIONAL_PICKUPS = {
    "front": {
        "lca_front": (-130.0, 215.0, 100.0), "lca_rear": (130.0, 230.0, 100.0),
        "uca_front": (-130.0, 235.0, 300.0), "uca_rear": (130.0, 250.0, 300.0),
        "rocker_pivot": (60.0, 240.0, 390.0),
    },
    "rear": {
        "lca_front": (1400.0, 250.0, 100.0), "lca_rear": (1640.0, 240.0, 100.0),
        "uca_front": (1400.0, 265.0, 300.0), "uca_rear": (1640.0, 245.0, 300.0),
        "toe_link": (1640.0, 240.0, 190.0), "rocker_pivot": (1500.0, 255.0, 350.0),
    },
}


def load_pickups():
    """The suspension's inboard pickups, left side, car coordinates.

    fs_hardpoints.py (the suspension phase's) when it is there; else the
    provisional set above. Returns ({corner: {name: (x,y,z)}}, source)."""
    path = os.path.join(HERE, "fs_hardpoints.py")
    if os.path.exists(path):
        try:
            import fs_hardpoints as H
            got = getattr(H, "PICKUPS", None) or getattr(H, "INBOARD", None)
            if callable(got):
                got = got()
            if got:
                return _normalise_pickups(got), "fs_hardpoints.py"
        except Exception as e:  # noqa: BLE001 - report, fall back
            print(f"  fs_hardpoints.py did not load ({e}); provisional set")
    return PROVISIONAL_PICKUPS, "provisional (fs_frame.PROVISIONAL_PICKUPS)"


def _normalise_pickups(got):
    """Accept {corner: {name: xyz}}, keeping the LEFT side (y > 0)."""
    out = {}
    for corner, pts in got.items():
        c = "front" if str(corner).lower().startswith("f") else "rear"
        if "left" in pts:
            pts = pts["left"]
        for name, p in pts.items():
            if not (isinstance(p, (list, tuple)) and len(p) == 3):
                continue
            p = tuple(float(v) for v in p)
            if p[1] < 0:
                p = mirror(p)
            out.setdefault(c, {})[name] = p
    return out


def lower_rail_name(g, x, side="L"):
    """The lower rail's member at x: the lower front rail ahead of the
    kink, the lower rail behind it (their plan line is one)."""
    xk = g.lay.get("x_rail_kink")
    front = xk is not None and x < xk
    return f"Lower {'front ' if front else ''}rail {side}"


def lower_rail_z(x):
    """The lower rail's centreline z at x (left or right): level on the
    floor behind the kink, rising to the bulkhead's bottom ahead of it
    (_design). From the layout and the pickups alone, without designing
    the frame (the wings' pylon tabs read it)."""
    L = layout()
    pk, _ = load_pickups()
    xk = min(q[0] for nm, q in pk.get("front", {}).items()
             if nm in POST_PICKUPS)
    if x >= xk:
        return S.FRAME_FLOOR_Z
    xb = L["x_bulkhead"]
    return S.FRAME_FLOOR_Z + (S.BULKHEAD_LOW_Z - S.FRAME_FLOOR_Z) * \
        (xk - x) / (xk - xb)


# ---------------------------------------------------------------------------
class Graph:
    """Members as centreline corner lists with a role; nodes by name."""

    def __init__(self, lay):
        self.lay = lay
        self.nodes = {}
        self.members = []
        self.tabs = []
        self.conflicts = []

    def node(self, name, p, mirror_too=True):
        self.nodes[name + (" L" if mirror_too else "")] = tuple(p)
        if mirror_too:
            self.nodes[name + " R"] = mirror(p)
        return p

    def add(self, name, pts, role, kind, former=None, side=None,
            through=(False, False)):
        """`through` (first end, last end): this member runs THROUGH the
        node there and the others ending at it are coped to it
        (chassis_frame.Frame: a node where three or more ends meet needs
        one)."""
        od, wall = SIZES.get(name, S.TUBE[role])
        m = {"name": name, "points": [tuple(map(float, q)) for q in pts],
             "role": role, "kind": kind, "od": od, "wall": wall,
             "size": size_name(od, wall),
             "former": former or BRACE_FORMER, "through": tuple(through)}
        self.members.append(m)
        return m

    def pair(self, name, pts, role, kind, former=None,
             through=(False, False)):
        """The left member and its mirror image, each its own tube."""
        a = self.add(name + " L", pts, role, kind, former, through=through)
        b = self.add(name + " R", [mirror(q) for q in pts], role, kind,
                     former, through=through)
        return a, b

    def find(self, name):
        for m in self.members:
            if m["name"] == name:
                return m
        raise KeyError(name)


def hoop_points(foot, knee, top, mirror_whole=True):
    """A hoop's corners, right foot to left foot."""
    left = [foot, knee, top]
    right = [mirror(q) for q in left]
    return right + list(reversed(left))


_DESIGNED = {}


def design(pickups=None):
    """The node graph. Returns a Graph with every member, its role (T 3.2.1
    row) and kind (what the rules call it). Designed once a process (its
    post settling is ~20 s, and a car stage asked for it six times): a
    copy of the first, until the JSON it reads changes; and once for every
    stage of build.py's pipeline (S.code_memo: reused while the code and
    the files the design read are unchanged)."""
    if pickups is not None:
        return _design(pickups)
    import copy
    here = os.path.dirname(os.path.abspath(__file__))
    stamp = tuple(os.stat(os.path.join(here, f)).st_mtime_ns for f in
                  ("fs_frame_sizes.json", "fs_hardpoints.json",
                   "fs_hardpoints_frame.json")
                  if os.path.exists(os.path.join(here, f)))
    if _DESIGNED.get("stamp") != stamp:
        _DESIGNED.update(stamp=stamp,
                         g=S.code_memo("fs_frame.design", designed))
    return copy.deepcopy(_DESIGNED["g"])


def designed():
    """The node graph from the stored pickups (design()'s memo)."""
    return _design(None)


def redesign():
    """The node graph at the sizes SIZES holds now, past design()'s memo:
    the sizing's, which changes them."""
    return _design(None)


def _design(pickups=None):
    L = layout()
    g = Graph(L)
    p = L["percy"]
    zf, zs = L["z_floor"], L["z_sis"]
    xb, xf, xm, xr = L["x_bulkhead"], L["x_fh"], L["x_mh"], L["x_rear"]
    zb = L["z_bulk_low"]
    pickups, source = (pickups, "given") if pickups else load_pickups()

    # --- the lower rail: in plan one straight line from the bulkhead's
    # bottom corner to the main hoop's foot; in side view level on the
    # floor from the main hoop's foot to the footwell's first post (the
    # front upper wishbone's front pivot's station, where the first floor
    # cross is), then rising to the bulkhead's bottom (fs_spec.
    # BULKHEAD_LOW_Z: the AIP over the front wing's main element in front
    # view, T 3.19.4) as the lower front rail. The front hoop's foot lands
    # on the level part. Kinked at a post's node and a floor cross, so the
    # kink is a truss node: every pickup and floor cross behind it stays
    # where it was. Both are the front bulkhead support's lower member (T
    # 3.14.1); the level part the SIS lower member too (T 3.15.1); both at
    # the stronger (impact) row.
    BL = g.node("bulkhead low", (xb, BULK_HALF, zb))
    BU = g.node("bulkhead top", (xb, BULK_HALF, BULK_TOP_Z))
    M0 = g.node("MH foot", (xm, MH_HALF_FOOT, zf))
    BLf = (xb, BULK_HALF, zf)               # the plan line's front end
    F0 = g.node("FH foot", at_x(BLf, M0, xf))
    # (the kink's post BESIDE the foremost pickup, ahead of it: at the
    # pickup's own x the lower wishbone's front leg, leaving it rearward
    # and out, ran through the post)
    x_k = min(q[0] for nm, q in pickups.get("front", {}).items()
              if nm in POST_PICKUPS) - KINK_AHEAD if pickups.get("front") \
        else xb + 470.0
    K = g.node("lower rail kink", at_x(BLf, M0, x_k))
    L["x_rail_kink"] = x_k

    # --- front hoop: foot on the rail -> knee -> top corner; vertical in
    # side view. The SIS upper node on its lower straight.
    Fk = (xf, FH_HALF_KNEE, L["z_fh_top"] - FH_KNEE_DROP)
    Ft = (xf, FH_HALF_TOP, L["z_fh_top"])
    FS = g.node("FH SIS", at_z(F0, Fk, zs))
    FB = g.node("FH brace", (xf, FH_BRACE_HALF, L["z_fh_top"]))
    g.add("Front hoop", hoop_points(F0, Fk, Ft), "hoop", "front hoop",
          HOOP_FORMER)

    # --- main hoop: foot -> knee -> top corner, vertical in side view.
    Mk = (xm, MH_HALF_FOOT, MH_KNEE_Z)
    Mt = (xm, MH_HALF_TOP, L["z_mh_top"])
    MS = g.node("MH SIS", (xm, MH_HALF_FOOT, zs))
    # shoulder harness bar: the belt from the top of Percy's shoulder to
    # the bar's top runs BELT_DEG down to the rear (T 5.5.5: +10 to -20).
    # As low as that allows with 3 deg to spare: the belts' 2 x 13 kN
    # (T 4.5.3) pull the bar forward, and the lower it is the more of that
    # its struts take along their length and the less it bends the hoop's
    # legs above the SIS node (the beam study: at 5 deg down the hoop's top
    # read 287 MPa against the welded 180 in the shoulder belt case).
    sh = (p["shoulder"][0], p["shoulder"][1] + p["r_small"])
    z_bar = sh[1] - math.tan(math.radians(BELT_DEG)) * (xm - sh[0]) - R_TUBE
    MHb = g.node("MH harness", at_z(Mk, Mt, z_bar))
    MB = g.node("MH brace", at_z(Mk, Mt, L["z_mh_top"] - MH_BRACE_BELOW))
    MC = g.node("MH top post", (xm, 0.0, L["z_mh_top"] - MH_POST_BELOW),
                mirror_too=False)
    # The hoop runs through its feet: five ends meet there (the hoop, the
    # lower rail, the rear lower rail, the rear bay's first diagonal, the
    # MH base) and the rest are coped to it.
    g.add("Main hoop", hoop_points(M0, Mk, Mt), "main_hoop", "main hoop",
          HOOP_FORMER, through=(True, True))
    g.add("Shoulder harness bar", [mirror(MHb), MHb], "harness_bar",
          "shoulder harness bar")

    # --- front bulkhead: four straight members (the AIP plate closes it;
    # T 3.17.7 needs no diagonal under 400 x 350 outside).
    g.add("Bulkhead bottom", [mirror(BL), BL], "impact", "front bulkhead")
    g.add("Bulkhead top", [mirror(BU), BU], "impact", "front bulkhead")
    # The sides run through the bulkhead's corners (four or five ends meet
    # at the bottom ones, three at the top), capped flush.
    g.pair("Bulkhead side", [BL, BU], "impact", "front bulkhead",
           through=(True, True))

    # --- lower rail, SIS, bulkhead support upper member
    g.pair("Lower front rail", [BL, K], "impact", "bulkhead support lower")
    # the level rail runs THROUGH the kink (the front rail, the post, the
    # floor cross and the footwell's diagonals end on it)
    g.pair("Lower rail", [K, M0], "impact", "SIS lower / bulkhead support "
           "lower", through=(True, False))
    g.pair("SIS upper", [FS, MS], "impact", "SIS upper")
    # The lap belt node (T 5.4.5, reclined seat: 60-80 deg): the belt from
    # the hip centre down to the lower rail at 70 deg. The anti-submarine
    # belts anchor there too (T 5.6.1, second setup: at the lap anchorages,
    # the driver sitting on them), so the node carries 19.5 kN a side
    # (T 4.5.4) up toward the hip. The side impact structure's diagonal is
    # a V from it up to both hoops' SIS nodes (T 3.15.1's diagonal,
    # node to node, twice): the side is three triangles, and the belts' pull
    # puts both legs in tension. It replaced a post at the lap node with a
    # diagonal either side of it (one member a side fewer).
    lap_z = L["lowest_inside"]
    x_lap = p["hip"][0] + (p["hip"][1] - lap_z) / math.tan(math.radians(70.0))
    LP = g.node("lap", at_x(K, M0, x_lap))
    g.pair("SIS diagonal front", [FS, LP], "impact", "SIS diagonal / "
           "harness attachment")
    g.pair("SIS diagonal rear", [LP, MS], "impact", "SIS diagonal / "
           "harness attachment")
    # The bulkhead support's upper member lands on the front hoop
    # FU_BELOW_SIS below the upper SIS member's node (T 3.14.1 asks no lower
    # than 50 mm below it): the two would otherwise run in line through the
    # hoop, and two tubes landing in line from either side of a hoop are two
    # copes on the hoop, not a mitre between them (a gap K-joint). Below,
    # not above: with the seat reclined the hoop's knee came down 55 mm, and
    # 28 mm above the node the footwell's last diagonal landed on the knee's
    # bend; 28 mm below, its end and the SIS diagonal's met tangent at the
    # hoop (a cope that removes nothing).
    FU = g.node("FH bulkhead support", at_z(F0, Fk, zs - FU_BELOW_SIS))
    # ...kinked at the footwell's first post: behind it the member lies
    # where it ran to a bulkhead on the floor (the front rocker group, the
    # damper and the ARB were packaged round it, fs_hardpoints' rocker
    # search: the raised bulkhead's straight member ran through the rocker
    # and the ARB), ahead of it it rises to the raised bulkhead's top
    # corner (T 3.14.1: within 50 mm of its top). Two straight tubes
    # meeting at the post's top node, the bay ahead triangulated.
    U1 = g.node("bulkhead support kink", at_x(
        (xb, BULK_HALF, S.FRAME_FLOOR_Z + BULK_TOP_Z - S.BULKHEAD_LOW_Z),
        FU, x_k))
    g.pair("Bulkhead support upper front", [BU, U1], "support",
           "bulkhead support upper")
    g.pair("Bulkhead support upper", [U1, FU], "support",
           "bulkhead support upper", through=(True, False))
    # FH bracing: from the hoop's top straight to the bulkhead's top member
    # (forward of the feet), straight. Lands on the top member's straight,
    # clear of its corners.
    FBb = g.node("bulkhead brace", (xb, BULK_HALF - 60.0, BULK_TOP_Z))
    g.pair("FH brace", [FB, FBb], "impact", "front hoop bracing")

    # Diagonals in the two planes that close the cockpit's ends: a V in the
    # main hoop's plane below the SIS (the firewall's plane: the seat back is
    # ahead of it, the accumulator behind; its legs 30 mm apart on the hoop's
    # base) and a diagonal in the front bulkhead (the AIP
    # covers it; T 3.17.7 asks one only over 400 x 350, it is here for
    # torsion: the beam model gives +250 and +190 N.m/deg). Each lands 40 mm
    # clear of the crowded corner nodes, on one member's side, so it is a
    # cope against one tube and not a mitre among five.
    zb_mh = zf + (MH_BASE_OD - S.TUBE["impact"][0]) / 2.0
    # (the V's feet at the floor's level, under the raised base's axis: the
    # floor diagonal that leaves them stays as low as the floor's tubes,
    # under the accumulator; the beam model joins an end to the path
    # within one OD of it)
    for side, tag in ((1.0, "L"), (-1.0, "R")):
        g.add(f"MH plane low V {tag}",
              [(xm, side * MH_V_HALF, zf),
               at_z(mirror(M0) if side < 0 else M0,
                    mirror(MS) if side < 0 else MS, zs - 45.0)],
              "structural", "main hoop plane (firewall) V: the "
              "accumulator's front mounts at its feet (EV 5.5.8)")
    g.add("Bulkhead diagonal",
          [(xb, -BULK_HALF + 40.0, zb), at_z(BL, BU, BULK_TOP_Z - 40.0)],
          "free", "front bulkhead diagonal (torsion; T 3.17.7 asks none)")
    # --- floors: the hoops' bases and the seat cross member at the lap
    # node (the harness's floor member)
    g.add("FH base", [mirror(F0), F0], "free", "floor")
    base_end = at_z(M0, MS, zb_mh)
    g.add("MH base", [mirror(base_end), base_end], "structural",
          "floor: the accumulator's front mounts (EV 5.5.8)")
    g.add("Seat cross", [mirror(LP), LP], "impact", "harness attachment")
    g.lap = LP
    g.anti_sub = LP
    # belt anchors 200 apart; the belts WRAP the bar (T 4.5.2 brackets are
    # not needed on a wrap-around bar), so they pull through its centre
    g.shoulder = (xm, 100.0, z_bar)
    # The shoulder belts pull 2 x 13 kN forward on the bar (T 4.5.3); a bar
    # spanning the hoop's legs cannot take that in bending, so a strut runs
    # from beside each anchor rearward to the rear upper rail, which gets a
    # post below it (T 5.5.1: a harness load into the main hoop bracing's
    # supporting structure needs additional bracing). Harness-attachment
    # row of T 3.2.1.
    # (off the anchors: the struts' forks stand on the bar beside them,
    # HARNESS_STRUT_Y; the belts' pull reaches the struts along the bar)
    HS = g.node("harness strut", (xm, HARNESS_STRUT_Y, z_bar))
    # ...and the strut's node is made a 3D truss node by a diagonal in the
    # main hoop's plane down to the hoop's SIS node (the bar, this diagonal
    # and the strut are not coplanar), which also triangulates the hoop's
    # lower half (the firewall's plane).
    g.pair("MH plane diagonal", [HS, MS], "harness", "harness attachment / "
           "main hoop plane")
    # The diagonals push the hoop's SIS nodes apart (the belts' pull goes
    # down them: 13 kN, two thirds of it outward), which bent the hoop's
    # legs above the nodes at 336 MPa against the welded 300 (the beam
    # study, T 4.5.3 at +10 deg); a cross member ties the two nodes, in the
    # hoop's plane in front of the firewall (13 mm of the accumulator's
    # 45 mm stand-off behind the hoop).
    g.add("MH plane cross", [mirror(MS), MS], "structural",
          "main hoop plane: ties the SIS nodes against the harness")
    # The main hoop's top is LOADED at its centre (rollover; the SES main
    # hoop case puts 9 kN down, 6 kN across, 5 kN back there), and the TSAL
    # must be seen round there (EV 4.10.7, 4.10.8): whatever runs down from
    # the top's centre crosses the lines from a lamp beside it. So one short
    # solid-walled post does, INSIDE the lamp (a ring lens round it), and
    # what carries the load meets it under the lamp, below every line from
    # the lens to an eye 1.6 m up: an inverted V in the hoop's plane down to
    # the legs where the harness bar lands (it carries the head restraint),
    # a crosspiece to each brace's head, and two stays back to the rear
    # top's corners. The beam model on the SES case: 169-175 MPa in the
    # post against the welded 180; without the stays the 5 kN back bends
    # the top at 190-220 even in 30 x 4.
    g.add("MH top post", [(xm, 0.0, L["z_mh_top"]), MC], "mh_post",
          "main hoop top (SES top load), inside the TSAL",
          # (its foot runs through: six tubes are coped to it there)
          through=(False, True))
    g.pair("MH plane V", [MC, MHb],
           "structural", "main hoop plane (SES top load / head restraint)")
    g.pair("MH crosspiece", [MC, MB], "structural",
           "main hoop plane (SES top load)")
    g.harness_x = None      # harness_rear() sets it, once the posts stand

    # --- rear bay: the accumulator's impact structure (T 3.15.2) and the
    # main hoop's bracing supports (T 3.11.5).
    RL = g.node("rear low", (xr, REAR_HALF, zf))
    RU = g.node("rear top", (xr, REAR_HALF, REAR_TOP_Z))
    g.pair("Rear lower rail", [M0, RL], "impact", "TSAC impact lower / MH "
           "bracing support")
    g.pair("Rear upper rail", [MS, RU], "impact", "TSAC impact upper / MH "
           "bracing support")
    # the stays (the main hoop's bracing is the pair off its legs, welded:
    # harness_rear): they cross over the accumulator, so they unbolt
    for m in g.pair("MH top stay", [MC, RU], "impact",
                    "main hoop top (SES top load), removable"):
        m["bolted"] = True
    # rear impact structure: the uprights, the bottom and top members, an X
    # The uprights run through the rear plane's corners: six ends meet at
    # the top one (the upper rail, the MH brace, the rear top, the bay's
    # last diagonal, the rear top V, the upright) and three at the bottom.
    # Mitred, a plane per pair left a fin standing 9 mm past the top node.
    g.pair("Rear upright", [RL, RU], "impact", "rear impact",
           through=(True, True))
    g.add("Rear bottom", [mirror(RL), RL], "impact", "rear impact")
    g.add("Rear top", [mirror(RU), RU], "impact", "rear impact")
    # T 3.15.5 with diagonals, not rungs. At the rear plane's 240 half
    # width an M of four straight legs (from each lower corner up to the
    # top member REAR_M_APEX off the centre, and down to the bottom
    # member's middle) held every IA position with 3.1 mm a side; widened
    # to 290 for the rear roll centre (the upper pivots out to ~340) the
    # M holds them at no apex (its legs lie too flat across the wide outer
    # windows). A three-bay N-truss does: a post either side REAR_POST_FRAC
    # of the half-width out, a diagonal from each lower corner up to its
    # post's top, and one diagonal across the centre bay (rear_plane_n;
    # REAR_PLANE chooses, check_rear_ia proves it).
    rear_plane(g, RL, RU, pickups)
    g.rungs = [zf, REAR_TOP_Z]
    # The footwell's top: the front hoop braces and the two cross members
    # they land on make a flat four-bar bay; one diagonal over the legs
    # (above the cross-section template's top, T 4.2).
    g.add("Footwell top diagonal", [FB, mirror(FBb)], "support",
          "front hoop bracing triangulation")
    g.panels = {
        "footwell": {"low": (BL, F0), "up": (BU, FU), "role": "support",
                     "kind": "bulkhead support", "low_path": [BL, K, F0],
                     "up_path": [BU, U1, FU],
                     # the bay ahead of the kinks: its diagonal from the
                     # bulkhead's top corner down to the rail's kink (the
                     # front ARB's bar crosses the bay at z ~313: from
                     # the raised bottom corner up it ran through it)
                     "first_bay_down": True},
        "rear": {"low": (M0, RL), "up": (MS, RU), "role": "impact",
                 "kind": "TSAC impact / MH bracing support"},
    }
    g.floors = {
        "footwell": [xb, xf],
        "rear": [xm, xr],
    }
    g.pickup_source = source
    route_pickups(g, pickups)
    settle_posts(g)
    harness_rear(g)
    finish_panels(g)
    return g



def rear_plane(g, RL, RU, pickups=None):
    """The rear plane's members inside its uprights, bottom and top (T
    3.15.5): REAR_PLANE's pattern."""
    xr, zf = RL[0], RL[2]
    if REAR_PLANE == "M":
        apex = (xr, REAR_M_APEX, REAR_TOP_Z)
        g.pair("Rear diagonal outer", [RL, apex], "impact", "rear impact")
        g.pair("Rear diagonal inner", [apex, (xr, 0.0, zf)], "impact",
               "rear impact")
        return
    yp = REAR_POST_FRAC * REAR_HALF
    g.pair("Rear post", [(xr, yp, zf), (xr, yp, REAR_TOP_Z)], "impact",
           "rear impact")
    # the outer bays' diagonals from the post's foot up to the plane's top
    # corner (from the lower corner up to the post's top it crossed the
    # rear lower wishbone's rear pivot's bolt line at y 235)
    g.pair("Rear diagonal outer", [(xr, yp, zf), RU], "impact",
           "rear impact")
    g.add("Rear diagonal centre", [(xr, -yp, zf), (xr, yp, REAR_TOP_Z)],
          "impact", "rear impact")
    # A rung across each outer bay, from the post to the upright, under
    # the rear lower wishbone's rear pivot: its tab's tube (the M's leg
    # passed under that pivot at the plane's old 240; nothing of the N is
    # within a tab's reach of it).
    lr = (pickups or {}).get("rear", {}).get("lca_rear")
    if lr is not None:
        zr = lr[2] - REAR_RUNG_BELOW
        # from the outer diagonal (a node on it) out to the upright: from
        # the post, its end met the centre diagonal, which leaves the
        # post's foot on the other side, tangent
        yd = yp + (zr - zf) / (REAR_TOP_Z - zf) * (REAR_HALF - yp)
        g.pair("Rear rung", [(xr, yd, zr), (xr, REAR_HALF, zr)], "impact",
               "rear impact")

def _panel_lines(g, which):
    pn = g.panels[which]
    return pn["low"], pn["up"]


# A post routed for a pickup stands BESIDE it, not through it: the pickup's
# clevis needs its bolt STANDOFF_MIN off the tube's surface (a rod end's
# head round the bolt), and the link leaving it (wishbone leg, tie rod, toe
# link, pushrod) has to pass the post by LINK_GAP. A post at the pickup's
# own x put the rear UCA front pivot and the toe link's inner end 11-12 mm
# INSIDE their posts and the front tie rod through its post.
STANDOFF_MIN = 15.0
# the pickups the posts are placed for (the rocker group fits the frame)
# (the front rack's ends are on the rack, its housing clamped to the
# footwell floor: they need no post or tab, but the tie rods leaving them
# must pass the tubes like every link: load_links)
POST_PICKUPS = ("uca_front", "uca_rear", "lca_front", "lca_rear",
                "toe_link_inner")
NOT_FRAME_PICKUPS = ("tie_rod_inner",)
LINK_GAP = 3.0
POST_SHIFT_MAX = 60.0


def load_links():
    """The links leaving each inboard pickup (left side), from
    fs_hardpoints' outboard points: {corner: [(pickup name, a, b,
    radius)]}: the wishbones' legs and the tie rod / toe link. The rocker,
    damper, pushrod and ARB are placed by fs_hardpoints' rocker search to
    fit the frame (its own clearance check), so they do not move posts:
    with both following each other, the two chased each other."""
    try:
        import fs_hardpoints as H
        ob = H.OUTBOARD
    except Exception:  # noqa: BLE001 - no suspension yet: no links
        return {}
    import fs_suspension as SU
    out = {}
    for axle, sides in ob.items():
        o = sides["left"]
        pk = H.PICKUPS[axle]["left"]
        rows = []
        for name, q in pk.items():
            if name.startswith("uca"):
                rows.append((name, q, o["ubj"], SU.WISHBONE_TUBE[0] / 2))
            elif name.startswith("lca"):
                rows.append((name, q, o["lbj"], SU.WISHBONE_TUBE[0] / 2))
            elif name in ("tie_rod_inner", "toe_link_inner"):
                rows.append((name, q, o["tie_rod_outer"],
                             SU.TIE_ROD_TUBE[0] / 2))
                # the front tie rod over the steering: at either lock (the
                # rack's stop) and either end of the travel it sweeps the
                # side panel's plane far from where it stands at rest (the
                # rack behind the steering arm's end: ~30 mm along x), and
                # a post put beside a pickup there took it at the lock
                if name == "tie_rod_inner":
                    rows += [(name, a, b, SU.TIE_ROD_TUBE[0] / 2)
                             for a, b in _tie_rod_sweep(H)]
        out["front" if axle.startswith("f") else "rear"] = [
            (n, tuple(map(float, a)), tuple(map(float, b)), r)
            for n, a, b, r in rows]
    return out


def _tie_rod_sweep(H):
    """The left front tie rod at the rack's stops (the lock + 1 mm) and
    the travel's ends, as (inner, outer) points: fs_hardpoints'
    kinematics."""
    import numpy as np
    hp = H.load()
    g = H.corner("front", hp["solution"]["front"])
    lock = hp["ACHIEVED"]["front"]["detail"]["rack_travel_lock_mm"] + 1.0
    out = []
    for rk in (-lock, lock):
        for tz in (-H.DROOP_MM, 0.0, H.JOUNCE_MM):
            x = H.solve_pose(g, tz, rk)
            f = H.pose_points(g, x)[1]
            a = tuple(float(v) for v in np.asarray(g["TRI"], float)
                      + np.array([0.0, rk, 0.0]))
            out.append((a, tuple(float(v) for v in f(g["TRO"]))))
    return out


def _seg_seg(a0, a1, b0, b1, n=24):
    """Distance between two segments (sampled along the first, exact onto
    the second): enough to say whether a link passes a post."""
    best = 1e9
    for i in range(n + 1):
        p = lerp(a0, a1, i / n)
        d, _ = seg_point_dist(p, b0, b1)
        best = min(best, d)
    return best


# A wishbone's pivot bolt, its head and its nut (11 mm round it, out to
# 40 mm either side: the tab's ears stand up to 24 mm off the pivot to
# clear the legs) pass the post its tab is welded to, or the post lies
# beyond them along the bolt (a box bracket reaches it). A post moved to 25
# mm along the bolt and 9 mm off its line took the bolt and the nut
# through it.
PIVOT_PAIR = {"uca_front": "uca_rear", "uca_rear": "uca_front",
              "lca_front": "lca_rear", "lca_rear": "lca_front"}
BOLT_LINE_R = 11.0
BOLT_LINE_REACH = 30.0


def _bolt_line_violation(q, other, m):
    """mm by which tube m sits on the pivot's bolt line (q toward other)."""
    u = unit(sub(other, q))
    pts = m["points"]
    best = (1e9, None)
    for i in range(len(pts) - 1):
        dd, t = seg_point_dist(q, pts[i], pts[i + 1])
        if dd < best[0]:
            best = (dd, add(pts[i], mul(sub(pts[i + 1], pts[i]), t)))
    w = sub(best[1], q)
    a_q = dot(w, u)
    r = m["od"] / 2.0
    # the bolt's hardware: its line out to 40 mm either side
    b0, b1 = add(q, mul(u, -40.0)), add(q, mul(u, 40.0))
    clear = min(_seg_seg(pts[i], pts[i + 1], b0, b1)
                for i in range(len(pts) - 1))
    return max(0.0, min(r + BOLT_LINE_R - clear,
                        BOLT_LINE_REACH - (abs(a_q) - r)))


def _ear_plane_miss(q, other, m, links, name):
    """mm by which BOTH ears of the pivot's tab miss member m: an ear's
    neck runs to where the tube's axis passes its plane within 0.8 of the
    tube's radius (fs_suspension._to_tube), and one ear that reaches is
    enough (the other is joined to it by a web). The tab's gap is the
    leg's (fs_suspension.resolve_joints: the ears clear the leg where it
    leaves the housing): a tube parallel to the planes and between them
    (a post or a floor cross beside the rear lower wishbone's front pivot)
    takes neither ear."""
    u = unit(sub(other, q))
    leg = [b for n_, a, b, r in links if n_ == name]
    gap = 12.0
    if leg:
        dl = unit(sub(leg[0], q))
        cs = min(abs(dot(dl, u)), 0.999)
        sn = math.sqrt(1.0 - cs * cs)
        a_ = 16.5 * cs / sn + (15.88 / 2 + 2.0) / sn
        gap = max(gap, 2.0 * (a_ + 1.0))
    r_t = m["od"] / 2.0
    best = 1e9
    pts = m["points"]
    for sg in (1.0, -1.0):
        o = add(q, mul(u, sg * (gap / 2.0 + 2.0)))
        for i in range(len(pts) - 1):
            n = max(2, int(norm(sub(pts[i + 1], pts[i])) / 2.0) + 1)
            for k in range(n + 1):
                p = lerp(pts[i], pts[i + 1], k / n)
                w = sub(p, q)
                rad = norm(sub(w, mul(u, dot(w, u))))
                if rad >= 150.0:
                    continue
                f = abs(dot(sub(p, o), u))
                best = min(best, max(0.0, f - 0.8 * r_t))
    return 0.0 if best >= 1e9 else best


def _fit_violation(g, links):
    """mm by which the pickups miss their tab window (STANDOFF_MIN ..
    TAB_REACH off the nearest welded tube) plus mm by which the links
    leaving them cut into a welded tube (LINK_GAP included)."""
    welded = [m for m in g.members if not is_bolted(m)]
    v = 0.0
    for corner, pts in g.pickups.items():
        for name, q in pts.items():
            if name not in POST_PICKUPS:
                continue
            d, mem = _reach(g, q)
            v += max(0.0, STANDOFF_MIN - d) + max(0.0, d - REACH.get(
                name, TAB_REACH))
            if name in PIVOT_PAIR and PIVOT_PAIR[name] in pts and mem:
                v += _bolt_line_violation(q, pts[PIVOT_PAIR[name]], mem)
                if (corner, name) not in BOX_BRACKETS:
                    v += _ear_plane_miss(q, pts[PIVOT_PAIR[name]], mem,
                                         links.get(corner, []), name)
        for _, a, b, r in links.get(corner, []):
            lo = [min(a[i], b[i]) - 60.0 for i in range(3)]
            hi = [max(a[i], b[i]) + 60.0 for i in range(3)]
            for m in welded:
                pts_m = m["points"]
                if any(max(p[i] for p in pts_m) < lo[i] or
                       min(p[i] for p in pts_m) > hi[i] for i in range(3)):
                    continue
                for k in range(len(pts_m) - 1):
                    dd = _seg_seg(a, b, pts_m[k], pts_m[k + 1])
                    v += max(0.0, r + m["od"] / 2.0 + LINK_GAP - dd)
    return v


def settle_posts(g):
    """Slide each pickup post along its panel (up to POST_SHIFT_MAX) to the
    place where every pickup sits in its tab window and every link passes:
    the panels are rebuilt for each trial, since a post takes its
    diagonals and floor cross with it. Records each post's shift."""
    links = load_links()
    base = list(g.members)

    box = S.ACCUMULATOR_BOX

    def trial(posts):
        g.posts = {k: sorted(v) for k, v in posts.items()}
        g.members = list(base)
        finish_panels(g)
        v = _fit_violation(g, links)
        # a post over the container's rear stays there (tsac_mount_post:
        # the accumulator's rear mounts and the harness struts on it)
        if not any(box["x"][1] - TSAC_POST_BACK <= x <= box["x"][1] - 20.0
                   for x in g.posts.get("rear", [])):
            v += 10.0
        g.members = list(base)
        return v

    posts = {k: list(v) for k, v in g.posts.items()}
    home = {k: list(v) for k, v in g.posts.items()}
    movable = [(pn, i) for (pn, i) in g.post_for]
    best = trial(posts)
    for _ in range(2):
        for pn, i in movable:
            x0 = home[pn][i]
            for k in range(-int(POST_SHIFT_MAX), int(POST_SHIFT_MAX) + 1, 4):
                cand = {kk: list(vv) for kk, vv in posts.items()}
                cand[pn][i] = x0 + k
                others = [x for j, x in enumerate(cand[pn]) if j != i]
                if any(abs(cand[pn][i] - o) < 40.0 for o in others):
                    continue
                v = trial(cand) + 0.01 * abs(k)
                if v < best - 1e-6:
                    best, posts = v, cand
    g.post_shift = {f"{pn} post for {g.post_for[(pn, i)][0]} "
                    f"{g.post_for[(pn, i)][1]}":
                    round(posts[pn][i] - home[pn][i], 1)
                    for pn, i in movable}
    # A panel whose zig-zag still crosses a link (a post moved off for
    # its pickup leaves the bay behind it one long diagonal, down onto
    # the links that leave the hoop's foot: the front tie rod and the
    # lower wishbone's rear leg once the upper rear pivot hung on the front
    # hoop) gets one post more, for its triangulation alone, where it lets
    # every link pass.
    # Each candidate is tried with the pickups' posts re-settled a little
    # (+-12 mm: the new bay's diagonals move what their tabs reach); the
    # least violation wins, then the widest spacing (two posts 43 mm apart
    # put the diagonal between them through the upper pivot's tab).
    g.extra_posts = {}
    # (one more post a panel at most: the footwell's, once the front lower
    # wishbone's rear pivot slid forward onto its diagonal, and the rear
    # bay's want one each)
    while best > 0.5 and len(g.extra_posts) < len(posts):
        settled = {k: list(v) for k, v in posts.items()}
        found = (best - 0.5, 0.0, None)
        for pn in settled:
            if pn in g.extra_posts:
                continue
            (lo_a, lo_b), _ = _panel_lines(g, pn)
            for x in range(int(lo_a[0] + 60.0), int(lo_b[0] - 60.0), 10):
                if any(abs(x - o) < 40.0 for o in settled[pn]):
                    continue
                for dk in (0, -4, 4, -8, 8, -12, 12):
                    cand = {kk: list(vv) for kk, vv in settled.items()}
                    cand[pn] = [o + dk if (pn, i) in g.post_for else o
                                for i, o in enumerate(cand[pn])]
                    cand[pn] = sorted(cand[pn] + [float(x)])
                    v = trial(cand)
                    gap = min(abs(x - o) for o in cand[pn] if o != x)
                    if (round(v, 1), -gap) < (round(found[0], 1),
                                               -found[1]):
                        found = (v, gap, cand, pn, float(x))
                    if v < 0.05:
                        break
        if found[2] is None:
            break
        best, posts = found[0], found[2]
        g.extra_posts[found[3]] = found[4]
    g.fit_violation_mm = round(best, 1)
    g.posts = {k: sorted(v) for k, v in posts.items()}
    g.members = base


def route_pickups(g, pickups):
    """Give every inboard pickup a place on the frame: a tab on a member
    within TAB_REACH of the tube's surface, else a post across the side
    panel BESIDE the pickup's station -- the nearest x that carries it on a
    tab and lets every link of the corner pass (posts within 40 mm of each
    other are one; settle_posts moves them) -- and what still cannot be
    reached is a CONFLICT for scratch/fs_ev/coordination.md."""
    g.pickups = pickups
    # the lower rail's kink stands on a post of its own, fixed (a kink in
    # the panel's lower chord is a truss node only with a post on it); a
    # pickup within 40 mm of it uses it
    xk = g.lay.get("x_rail_kink")
    g.posts = {"footwell": [] if xk is None else [xk], "rear": []}
    g.post_for = {}
    for corner, pts in pickups.items():
        panel = "footwell" if corner == "front" else "rear"
        (lo_a, lo_b), (up_a, up_b) = _panel_lines(g, panel)
        for name, q in sorted(pts.items(), key=lambda kv: kv[1][0]):
            if name not in POST_PICKUPS or _reach(g, q)[0] <= REACH.get(
                    name, TAB_REACH):
                continue
            if not (lo_a[0] + 60.0 < q[0] < lo_b[0] - 60.0):
                continue      # outside the panel: a conflict, below
            if any(abs(q[0] - s) < 40.0 for s in g.posts[panel]):
                continue
            g.posts[panel].append(q[0])
            g.post_for[(panel, len(g.posts[panel]) - 1)] = (corner, name)
    ensure_tsac_post(g)



def ensure_tsac_post(g):
    """A post over the container's rear for the accumulator's rear mounts
    and the harness struts (tsac_mount_post), where no pickup's post is."""
    k = tsac_mount_post(g)
    box = S.ACCUMULATOR_BOX
    if k is None or g.posts["rear"][k] < box["x"][1] - TSAC_POST_BACK:
        # no pickup post over the container's rear: the accumulator's rear
        # mounts and the harness struts get one there (EV 5.5.8: on a post
        # mid-bay, as when the rear upper pivot moved off its own post,
        # the 40 g lateral case bent the rear lower rail at 262 MPa)
        owner = {g.posts["rear"][i]: v for (pn, i), v in g.post_for.items()
                 if pn == "rear"}
        g.posts["rear"].append(box["x"][1] - TSAC_POST_AT)
        g.posts["rear"].sort()
        g.post_for = {k: v for k, v in g.post_for.items() if k[0] != "rear"}
        for i, x in enumerate(g.posts["rear"]):
            if x in owner:
                g.post_for[("rear", i)] = owner[x]
        return True
    return False


def is_bolted(m):
    """A member that unbolts (the accumulator's lift-out path): the rear
    bay's top, the main hoop's top stays and the harness struts."""
    return bool(m.get("bolted")) or "(bolted)" in m["name"]


def joint_ends(g):
    """The ends that unbolt: [(member, 0 | -1)]. The rear bay's top is ONE
    weldment (its cross and the two V's in its plane): the V's ends on the
    cross are welded, the rest of what comes off is bolted at both."""
    cross = [m for m in g.members
             if m["name"].startswith("Rear top cross")]
    out = []
    for m in g.members:
        if not is_bolted(m):
            continue
        for idx in (0, -1):
            if not (m["name"].startswith("Rear top V") and any(
                    poly_dist(m["points"][idx], c["points"])[0] < 1.0
                    for c in cross)):
                out.append((m, idx))
    return out


def _reach(g, q):
    """The nearest WELDED member to q, as (distance from its SURFACE,
    member): a pickup does not hang on a member that comes off for the
    accumulator, nor on a floor diagonal (a light tube in the bonded floor:
    the front LCA's front pivot sat on one, 17 mm off it, and bent it at
    2.3 times its allowable under braking)."""
    best = (1e9, None)
    for m in g.members + getattr(g, "_pending", []):
        if is_bolted(m) or m["role"] == "floor":
            continue
        d, _, _ = poly_dist(q, m["points"])
        d -= m["od"] / 2.0
        if d < best[0]:
            best = (d, m)
    return best


def harness_rear(g):
    """The shoulder harness bar's struts and the bolted rear top they pull
    on. The struts run from under the belt anchors back to the rear upper
    rail at the accumulator's rear mount post (tsac_mount_post), the
    rearmost post over the container: there they lie closest to the belts'
    pull (0.88 of a strut's force along x, against 0.72 at a post of their
    own 300 mm behind the hoop), and one post carries the strut's node and
    the container's rear mount, where two did."""
    L = g.lay
    xm = L["x_mh"]
    MS, RU = g.nodes["MH SIS L"], g.nodes["rear top L"]
    HS = g.nodes["harness strut L"]
    k = tsac_mount_post(g)
    g.harness_x = g.posts["rear"][k] if k is not None else xm + HARNESS_DX
    HR = g.node("harness strut rear", at_x(MS, RU, g.harness_x))
    # The main hoop's braces (T 3.11): from its legs under the top's bend to
    # that node of the rear upper rail, which the bay's post, diagonals and
    # the rail tie back to both SIS nodes (T 3.11.5). Outside the
    # accumulator's way out, so they are welded.
    g.pair("MH brace", [g.nodes["MH brace L"], HR], "impact",
           "main hoop bracing")
    # BOLTED at both ends (T 3.16.1/3.16.3: two M8 8.8 and 2 mm backing
    # plates an attachment, 30 kN each): welded, they cross over the
    # accumulator's footprint and it could not lift out (EV 5.3.1). The name
    # stays (other modules use it); is_bolted() says so.
    for m in g.pair("Harness strut", [HS, HR], "harness",
                    "harness attachment, removable"):
        m["bolted"] = True
    # The rear bay's top, BOLTED (T 3.16.4 / T 3.16.1) so the accumulator
    # lifts out upward (EV 5.3.1): a cross member at the harness struts'
    # node (it takes their inward pull) and a V in each of the two bays it
    # makes.
    g.add("Rear top cross (bolted)", [mirror(HR), HR], "impact",
          "harness attachment / TSAC impact top, removable")
    # Two V's, not one diagonal a bay: one diagonal sends the harness
    # struts' pull to one side (the beam model: 340 MPa in the right rail,
    # 270 in the left); the front V's legs land 30 mm apart on the cross
    # member, the rear V's REAR_V_Y off the centreline: steep enough that
    # their rear joints' forks, which stay on the car, stand outside the
    # accumulator's lid (y 214) as it lifts out.
    g.pair("Rear top V front (bolted)", [(HR[0], 15.0, HR[2]), MS],
           "impact", "TSAC impact top, removable")
    g.pair("Rear top V rear (bolted)", [(HR[0], REAR_V_Y, HR[2]), RU],
           "impact", "TSAC impact top, removable")
    # The harness struts' plane (the bar, the two struts and the rear top
    # cross) is a flat four-bar bay: a V across it, from the bar's middle
    # (legs 30 mm apart) to the cross HARNESS_V_IN inboard of each strut's
    # node (gap joints: copes, no mitres), bolted at both: it slopes, so it
    # cannot lift straight up with the rear top. A V, not one diagonal: one
    # diagonal loads one side.
    g.pair("Harness plane V (bolted)",
           [(xm, 15.0, HS[2]), (HR[0], HR[1] - HARNESS_V_IN, HR[2])], "harness",
           "harness attachment triangulation, removable")



def tsac_mount_post(g):
    """The accumulator's rear mounts' post: the rearmost rear-bay post
    whose node lies inside the container's length (its index), or None."""
    box = S.ACCUMULATOR_BOX
    ins = [i for i, x in enumerate(g.posts["rear"])
           if box["x"][0] + 40.0 <= x <= box["x"][1] - 20.0]
    return ins[-1] if ins else None


def tsac_mount_nodes(g):
    """Where the accumulator is bolted to the frame (EV 5.5.8 / 5.5.9):
    the firewall V's feet on the MH base, and on the rear mount post's floor
    cross REAR_MOUNT_Y off the centreline: 56 mm inboard of the post, where
    the brackets lift out past the forks over them (fs_lugs). The frame's
    floor is triangulated for these four (rear_floor): a mount elsewhere is
    a load in the middle of a tube."""
    v = g.find("MH plane low V L")
    foot = min(v["points"], key=lambda q: q[2])
    out = [tuple(foot), mirror(tuple(foot))]
    k = tsac_mount_post(g)
    if k is not None:
        q = g.nodes[f"rear post {k + 1} low L"]
        q = (q[0], REAR_MOUNT_Y, q[2])
        out += [q, mirror(q)]
    return out


def rear_floor(g, fl, mount):
    """The rear bay's floor, for the accumulator's mounts at 40 / 40 / 20 g
    (EV 5.5.8): its front mounts sit on the MH base at the firewall V's
    feet, where a fore-aft load would bend the base across its 600 mm, so
    a diagonal runs from each back to the first floor cross's node (the
    base and the diagonal make the node a truss node in the floor's
    plane); its rear mounts sit on the rear mount post's floor cross, and
    from each a knee runs back to its rear corner and, from the left one, a
    diagonal to the right corner (the fore-aft and the lateral load: the
    floor is a truss there too). The beam study's EV 5.5.8
    cases are what asked for them."""
    v = g.find("MH plane low V L")
    foot = min(v["points"], key=lambda q: q[2])
    first = fl[1]
    g.pair("Rear floor diagonal front", [foot, first], "structural",
           "floor: the accumulator's front mounts (EV 5.5.8)")
    if mount is None:
        return
    xm = g.posts["rear"][mount]
    k = [i for i, q in enumerate(fl) if abs(q[0] - xm) < 1.0][0]
    a, b = (fl[k][0], REAR_MOUNT_Y, fl[k][2]), fl[k + 1]
    g.add("Rear floor diagonal rear", [a, mirror(b)], "structural",
          "floor: the accumulator's rear mounts (EV 5.5.8)")
    g.pair("Rear floor knee", [a, b], "structural",
           "floor: the accumulator's rear mounts (EV 5.5.8)")


def finish_panels(g):
    """The side panels with their posts, zig-zag diagonals (each bay a
    triangle, T 1.1.11), and the floor under them with a cross member at
    every post (the lower pickups' lateral load) and a diagonal per bay."""
    L = g.lay
    for panel, pn in g.panels.items():
        (lo_a, lo_b), (up_a, up_b) = pn["low"], pn["up"]
        xs = [lo_a[0]] + g.posts[panel] + [lo_b[0]]
        lp = pn.get("low_path", [lo_a, lo_b])
        low = [lo_a] + [at_x_path(lp, x) for x in g.posts[panel]] + [lo_b]
        upp = pn.get("up_path", [up_a, up_b])
        up = [up_a] + [at_x_path(upp, x) for x in g.posts[panel]] + [up_b]
        tag = "Footwell" if panel == "footwell" else "Rear bay"
        mount = tsac_mount_post(g) if panel == "rear" else None
        for i, x in enumerate(g.posts[panel]):
            g.node(f"{panel} post {i + 1} low", low[i + 1])
            g.node(f"{panel} post {i + 1} top", up[i + 1])
            # A post is not primary structure (the panel is triangulated by
            # its rails and diagonals alone, a Warren truss): a pickup's
            # tube, sized by its loads. Two carry a rule's load: the one
            # under the harness struts' rear node (T 5.5.1's bracing of
            # the MH bracing support) and the accumulator's rear mount's.
            role, kind = "free", pn["kind"] + " (pickup post)"
            if panel == "rear" and g.harness_x is not None and \
                    abs(x - g.harness_x) < 1.0:
                role, kind = "harness", "harness strut support (T 5.5.1)"
            elif i == mount:
                role, kind = "structural", "accumulator rear mount " \
                    "(EV 5.5.8)"
            g.pair(f"{tag} post {i + 1}", [low[i + 1], up[i + 1]], role, kind)
        flip = getattr(g, "panel_phase", {}).get(panel, 0)
        for i in range(len(xs) - 1):
            a, b = (low[i], up[i + 1]) if (i + flip) % 2 == 0 else \
                (up[i], low[i + 1])
            if i == 0 and pn.get("first_bay_down"):
                a, b = up[0], low[1]
            g.pair(f"{tag} diagonal {i + 1}", [a, b], pn["role"],
                   pn["kind"] + " diagonal")
        # floor: a cross member where a LOWER wishbone's pivot is (its
        # lateral load needs a tube across); the rest is closed out by the
        # bonded floor panel, and diagonals only where FLOOR_DIAGONALS says
        # the torsional stiffness needs them (the beam study leaves the
        # panel out, so it is conservative there)
        # (each lower pivot's nearest post: a post put in for the panel's
        # triangulation beside one needs no second cross under it; a pivot
        # with no post within 60 mm gets its cross at its own station, a
        # T on the lower rails: the front lower wishbone's front pivot on
        # the rail once the upper pivots' post moved back)
        keep = []
        lo_x = (lo_a[0] + 60.0, lo_b[0] - 60.0)
        corner = "front" if panel == "footwell" else "rear"
        for nm, q in g.pickups.get(corner, {}).items():
            if "lca" not in nm or not lo_x[0] < q[0] < lo_x[1]:
                continue
            x = min(g.posts[panel], key=lambda p_: abs(q[0] - p_)) \
                if g.posts[panel] else None
            if x is None or abs(q[0] - x) >= 60.0:
                x = float(q[0])
            if x not in keep:
                keep.append(x)
        if mount is not None and g.posts[panel][mount] not in keep:
            keep.append(g.posts[panel][mount])
        # the lower rail's kink: a floor cross ties it across
        xk = L.get("x_rail_kink")
        if panel == "footwell" and xk is not None and \
                all(abs(xk - k_) > 1.0 for k_ in keep):
            keep.append(xk)
        keep.sort()
        fl = [lo_a] + [at_x_path(lp, x) for x in keep] + [lo_b]
        for i in range(1, len(fl) - 1):
            x = fl[i][0]
            if mount is not None and abs(x - g.posts[panel][mount]) < 1.0:
                role, kind = "mount_cross", "floor: the accumulator's rear " \
                    "mounts (EV 5.5.8)"
            elif panel == "rear" and i == 1:
                role, kind = "structural", "floor: the node the front " \
                    "mounts' diagonals land on (EV 5.5.8), and the lower " \
                    "wishbone's lateral load"
            else:
                role, kind = "free", "floor (lower wishbone's lateral load)"
            g.add(f"{tag} floor cross {i}", [mirror(fl[i]), fl[i]], role,
                  kind)
        if FLOOR_DIAGONALS[panel]:
            for i in range(len(fl) - 1):
                a, b = fl[i], fl[i + 1]
                if i % 2 == 0:
                    g.add(f"{tag} floor diagonal {i + 1}", [mirror(a), b],
                          "floor", "floor")
                else:
                    g.add(f"{tag} floor diagonal {i + 1}", [a, mirror(b)],
                          "floor", "floor")
        if panel == "rear":
            rear_floor(g, fl, mount)
    # the cockpit floor: FH base, seat cross, MH base; a diagonal per bay
    AS = g.lap
    F0, M0 = g.nodes["FH foot L"], g.nodes["MH foot L"]
    for i, (a, b) in enumerate(((F0, AS), (AS, M0))
                               if FLOOR_DIAGONALS["cockpit"] else ()):
        if i % 2 == 0:
            g.add(f"Cockpit floor diagonal {i + 1}", [mirror(a), b],
                  "floor", "floor")
        else:
            g.add(f"Cockpit floor diagonal {i + 1}", [a, mirror(b)],
                  "floor", "floor")
    # every pickup: on a tab, or a conflict
    g.tabs, g.conflicts = [], []
    for corner, pts in g.pickups.items():
        for name, q in pts.items():
            if name in NOT_FRAME_PICKUPS:
                continue
            d, m = _reach(g, q)
            row = {"corner": corner, "pickup": name, "point": q,
                   "member": m["name"] if m else None,
                   "from_surface_mm": round(d, 1)}
            (g.tabs if d <= REACH.get(name, TAB_REACH) else
             g.conflicts).append(row)


# ---------------------------------------------------------------------------
# topology: which member runs THROUGH a node, which ENDS there; ranks
def topology(g):
    """For each member, the nodes it ends at and the member points that lie
    strictly inside it; and a rank per member (the order the frame is tacked
    up in: a member something lands on before the thing that lands)."""
    ms = g.members
    n = len(ms)
    ends = [(m["points"][0], m["points"][-1]) for m in ms]
    before = [set() for _ in range(n)]
    for i in range(n):
        for j in range(n):
            if i == j:
                continue
            pts = ms[j]["points"]
            for e in ends[i]:
                d, at, total = poly_dist(e, pts)
                if d < 1.0 and 5.0 < at < total - 5.0:
                    before[i].add(j)      # i ends ON j's side: j first
    order_key = {"hoop": 0, "main_hoop": 0, "mh_post": 1, "harness_bar": 1, "harness": 1,
                 "impact": 1, "support": 2, "structural": 2, "mount_cross": 2,
                 "free": 3,
                 "floor": 3}

    def weight(k):
        m = ms[k]
        length = sum(norm(sub(m["points"][i + 1], m["points"][i]))
                     for i in range(len(m["points"]) - 1))
        return (order_key[m["role"]], -length, m["name"])
    done, order = set(), []
    while len(order) < n:
        ready = [k for k in range(n) if k not in done and before[k] <= done]
        if not ready:
            ready = [k for k in range(n) if k not in done]
        k = min(ready, key=weight)
        done.add(k)
        order.append(k)
    for r, k in enumerate(order):
        ms[k]["rank"] = r
    return order


# ---------------------------------------------------------------------------
# the checks the rules ask, on the graph (the app checks the same frame with
# check_tube, check_frame and the template requirements in stage_frame.py)
def _segments_of(m, step=5.0):
    pts = m["points"]
    out = []
    for i in range(len(pts) - 1):
        a, b = pts[i], pts[i + 1]
        k = max(1, int(norm(sub(b, a)) / step))
        out += [lerp(a, b, j / k) for j in range(k + 1)]
    return out


def _pip(pt, poly):
    x, y = pt
    inside = False
    n = len(poly)
    for i in range(n):
        (x1, y1), (x2, y2) = poly[i], poly[(i + 1) % n]
        if (y1 > y) != (y2 > y):
            xi = x1 + (y - y1) * (x2 - x1) / (y2 - y1)
            if x < xi:
                inside = not inside
    return inside


def _poly_edge_dist(pt, poly):
    best = 1e9
    n = len(poly)
    for i in range(n):
        a = (poly[i][0], poly[i][1], 0.0)
        b = (poly[(i + 1) % n][0], poly[(i + 1) % n][1], 0.0)
        d, _ = seg_point_dist((pt[0], pt[1], 0.0), a, b)
        best = min(best, d)
    return best


def template_gap_opening(g, x_front, z_bottom):
    """Smallest gap between any member and the opening template swept from
    z_bottom up (negative = interference), by sampling the centrelines."""
    poly = T.opening_template(x_front)
    worst = (1e9, None)
    for m in g.members:
        r = m["od"] / 2.0
        for q in _segments_of(m):
            if q[2] + r < z_bottom:
                continue
            d = _poly_edge_dist((q[0], q[1]), poly)
            if _pip((q[0], q[1]), poly):
                d = -d
            # below the plate's bottom only the vertical gap counts
            if q[2] < z_bottom:
                d = max(d, z_bottom - q[2]) if d > 0 else d
            gap = d - r if d > 0 else d - r
            if gap < worst[0]:
                worst = (gap, m["name"])
    return worst


def template_gap_cross_section(g, x_end, x_start, z_bottom):
    poly = T.cross_section_outline(z_bottom)
    worst = (1e9, None)
    for m in g.members:
        r = m["od"] / 2.0
        for q in _segments_of(m):
            if q[0] + r < x_end or q[0] - r > x_start:
                continue
            d = _poly_edge_dist((q[1], q[2]), poly)
            if _pip((q[1], q[2]), poly):
                d = -d
            gap = d - r
            if gap < worst[0]:
                worst = (gap, m["name"])
    return worst


def rack_box(g):
    """The steering rack as the frame sees it before fs_controls.py builds
    it: a 40 mm housing between the tie rods' inner points (from the
    suspension's pickups), or None when there is none."""
    tri = g.pickups.get("front", {}).get("tie_rod_inner")
    if not tri:
        return None
    x, y, z = tri
    return {"x": (x - 20.0, x + 20.0), "y": (-y, y), "z": (z - 20.0, z + 20.0)}


def cross_section_path(g, extra=(), step=10.0, dz=4.0):
    """T 4.2.1 lets the template move up and down as it travels: at each
    station x (10 mm) from the opening forward, which bottom heights (4 mm
    apart) are free of every member and of `extra` boxes (the rack); a path
    exists when each station shares a height with the next. Returns (ok,
    rows (x, lowest free, highest free)), the last row None where blocked."""
    L = g.lay
    zs = [L["lowest_inside"] + 1.0 + dz * k for k in range(int(240 / dz))]
    x_end = T.cross_section_x_end()
    pts = []
    for m in g.members:
        r = m["od"] / 2.0
        pts += [(q, r) for q in _segments_of(m, 4.0)]
    x = L["xs_x_start"]
    prev, rows = None, []
    while x >= x_end - 1e-9:
        here = [(q[1], q[2], r) for q, r in pts if abs(q[0] - x) <= r + 4.0
                and abs(q[1]) < T.XS_SIZE / 2.0 + r]
        boxes = [bx for bx in extra
                 if bx["x"][0] - 4.0 <= x <= bx["x"][1] + 4.0]
        free = []
        for zb in zs:
            if any(not (zb > bx["z"][1] or zb + T.XS_SIZE < bx["z"][0])
                   for bx in boxes):
                continue
            if any(zb - r < qz < zb + T.XS_SIZE + r for _, qz, r in here):
                poly = T.cross_section_outline(zb, 4)
                if any(_pip((qy, qz), poly) or
                       _poly_edge_dist((qy, qz), poly) < r
                       for qy, qz, r in here):
                    continue
            free.append(zb)
        if not free or (prev is not None and not set(free) & set(prev)):
            return False, rows + [(round(x, 1), None, None)]
        rows.append((round(x, 1), free[0], free[-1]))
        prev = free
        x -= step
    return True, rows


def place_templates(g):
    """Where the cockpit templates are tried: the opening with its rear edge
    5 mm ahead of the main hoop (the cockpit is widest there), just below
    the upper SIS member; the cross section from the same station forward,
    as low as the floor allows, raised until it passes."""
    L = g.lay
    r = R_TUBE
    L["opening_x"] = L["x_mh"] - RM - 5.0 - 600.0
    L["opening_z_bottom"] = L["z_sis"] - r - 1.0
    L["xs_x_start"] = L["x_mh"] - RM - 5.0
    # over the level floor one straight sweep; ahead of the lower rail's
    # kink the floor rises with the lower front rails, and the template
    # rises with it (T 4.2.1 lets it move up and down: the path below
    # checks it can) as a second straight sweep to 100 mm behind the
    # pedals
    x_end = T.cross_section_x_end()
    xk = L.get("x_rail_kink")
    x_split = xk if xk is not None and xk > x_end else x_end

    def lowest(x0, x1, z):
        best = None
        while z < L["lowest_inside"] + 160.0:
            gap = template_gap_cross_section(g, x0, x1, z)
            if best is None or gap[0] > best[1][0]:
                best = (z, gap)
            if gap[0] > 1.0:
                break
            z += 5.0
        return best
    best = lowest(x_split, L["xs_x_start"], L["lowest_inside"] + 1.0)
    L["xs_z_bottom"] = best[0]
    L["xs_split_x"] = x_split
    if x_split > x_end:
        fr = lowest(x_end, x_split, best[0])
        L["xs_z_bottom_front"], L["xs_gap_front"] = fr
    else:
        L["xs_z_bottom_front"], L["xs_gap_front"] = None, None
    L["opening_gap"] = template_gap_opening(g, L["opening_x"],
                                            L["opening_z_bottom"])
    L["xs_gap"] = best[1]
    L["mh_top"] = (L["x_mh"], L["z_mh_top"] + RM)
    L["fh_top"] = (L["x_fh"], L["z_fh_top"] + RH)
    ru = g.nodes["rear top L"]
    L["brace_low"] = (ru[0], ru[2])
    L["head_support_x"] = L["head_restraint"]["support_face_x"]


def check_rules(g):
    """Every geometric rule the frame phase owns, against the graph."""
    L = g.lay
    p = L["percy"]
    r = R_TUBE
    out = []
    rep = out.append
    # T 3.2.1 per Table 2 row: each member against its role's row, the
    # least-section member of each row reported
    rows = {}
    for m in g.members:
        ok, a, i = R.table2_check(m["role"], m["od"], m["wall"])
        if ok is None:
            continue
        rid = R.table2_row(m["role"])
        r_ = rows.setdefault(rid, {"ok": True, "members": 0, "least": None})
        r_["ok"] = r_["ok"] and ok
        r_["members"] += 1
        if r_["least"] is None or a < r_["least"][0]:
            r_["least"] = (a, i, m["size"], m["name"])
    for rid in ("T 3.2.1 hoop", "T 3.2.1 impact", "T 3.2.1 support"):
        r_ = rows[rid]
        a, i, size, nm = r_["least"]
        rep(R.report(rid, r_["ok"], {"members": r_["members"],
                                     "least": nm, "size": size,
                                     "area_mm2": round(a, 1),
                                     "i_mm4": round(i)}))
    # T 3.2.5: the members a rule case relies on are structural by it
    light = [m["name"] for m in g.members
             if m["role"] not in ("free", "floor") and
             (m["wall"] < 1.2 - 1e-9 or
              R.section_props(m["od"], m["wall"])[1] < 6695.0 - 1e-6)]
    free = [m for m in g.members if m["role"] in ("free", "floor")]
    rep(R.report("T 3.2.5", not light,
                 {"primary_or_rule_loaded_below_it": light,
                  "free_members": len(free)},
                 "the free members (pickup posts, floor crosses and "
                 "diagonals, ...) carry no rule's load; those under 1.2 mm "
                 "or 6695 mm^4 are left out of the rule cases' model "
                 "(fs_frame_beam)"))
    # T 3.8.2: hoop bends
    bends = []
    for nm in ("Front hoop", "Main hoop"):
        m = g.find(nm)
        bends.append(m["former"] / m["od"])
    rep(R.report("T 3.8.2", min(bends) >= 3.0,
                 {"radius_over_od": round(min(bends), 2),
                  "former_mm": HOOP_FORMER}))
    # T 3.8.3: in the plane of the hoops' feet, no PS lower than 30 mm below
    low = min(min(q[2] for q in m["points"]) for m in g.members)
    rep(R.report("T 3.8.3", low >= L["z_floor"] - 30.0,
                 {"lowest_cl_mm": low, "feet_cl_mm": L["z_floor"]}))
    rep(R.report("T 3.9.1", True, "one member, 'Main hoop', a single bent "
                 "tube"))
    # side-view inclination of both hoops: they lie in x = const planes
    for nm, rid, lim in (("Main hoop", "T 3.9.2", 10.0),
                         ("Front hoop", "T 3.10.3", 20.0)):
        m = g.find(nm)
        xs = [q[0] for q in m["points"]]
        ang = 0.0
        for i in range(len(m["points"]) - 1):
            a, b = m["points"][i], m["points"][i + 1]
            if abs(b[2] - a[2]) > 1e-6:
                ang = max(ang, math.degrees(math.atan2(abs(b[0] - a[0]),
                                                       abs(b[2] - a[2]))))
        rep(R.report(rid, ang < lim, {"side_view_deg": round(ang, 2)}))
        if rid == "T 3.9.2":
            rep(R.report("T 3.9.4", ang <= 10.0,
                         {"side_view_deg": round(ang, 2)}))
    rep(R.report("T 3.12.4", True, {"front_hoop_rearward_deg": 0.0},
                 "vertical front hoop: no rearward braces needed"))
    # T 3.11: main hoop bracing
    mb = g.nodes["MH brace L"]
    ru = g.nodes["harness strut rear L"]
    top_surface = L["z_mh_top"] + RM
    below = top_surface - mb[2]
    mh = g.find("Main hoop")
    # the hoop's local direction at the brace node (its upper straight)
    seg = min(range(len(mh["points"]) - 1), key=lambda i: seg_point_dist(
        mb, mh["points"][i], mh["points"][i + 1])[0])
    hoop_dir = unit(sub(mh["points"][seg + 1], mh["points"][seg]))
    brace_dir = unit(sub(ru, mb))
    incl = math.degrees(math.acos(abs(dot(hoop_dir, brace_dir))))
    side = math.degrees(math.atan2(ru[0] - mb[0], mb[2] - ru[2]))
    rep(R.report("T 3.11.3", below <= 160.0 and min(incl, side) >= 30.0,
                 {"below_top_mm": round(below, 1),
                  "included_deg": round(incl, 1),
                  "side_view_deg": round(side, 1)}))
    rep(R.report("T 3.11.2", ru[0] > L["x_mh"],
                 {"braces": "rearward", "hoop_top_x": round(L["x_mh"], 1)}))
    rep(R.report("T 3.11.4", True, "each brace is one straight member"))
    rep(R.report("T 3.11.5", True, "brace foot 'harness strut rear' on the "
                 "'Rear upper rail' to 'MH SIS', at a post of the "
                 "triangulated rear side panel to 'MH foot'"))
    # T 3.12: front hoop bracing
    fb = g.nodes["FH brace L"]
    apart = 2.0 * fb[1]
    below = (L["z_fh_top"] + RH) - fb[2]
    rep(R.report("T 3.12.1", apart >= 100.0, {"apart_mm": apart}))
    rep(R.report("T 3.12.2", below <= 50.0, {"below_top_mm": below}))
    # T 3.14.1: bulkhead support
    bu = g.nodes["bulkhead top L"]
    fs = g.nodes["FH bulkhead support L"]
    below_bulk = (BULK_TOP_Z + r) - bu[2]
    below_sis = L["z_sis"] - fs[2]
    rep(R.report("T 3.14.1", below_bulk <= 50.0 and below_sis <= 50.0,
                 {"below_bulkhead_top_mm": below_bulk,
                  "below_upper_sis_mm": below_sis,
                  "above_upper_sis_mm": max(0.0, -below_sis)}))
    # T 3.15.1: the upper SIS member completely in its band
    lo = L["lowest_inside"] + 240.0
    hi = L["lowest_inside"] + 320.0
    m = g.find("SIS upper L")
    zmin = min(q[2] for q in m["points"]) - r
    zmax = max(q[2] for q in m["points"]) + r
    rep(R.report("T 3.15.1", lo <= zmin and zmax <= hi,
                 {"member_z_mm": (zmin, zmax), "band_mm": (lo, hi),
                  "lowest_inside_mm": L["lowest_inside"]}))
    # T 3.15.2 / EV 5.5.1-2: the TSAC's structure
    acc = L["accumulator"]
    up = g.find("Rear upper rail L")
    top_rail = max(q[2] for q in up["points"]) + r
    rep(R.report("T 3.15.2", top_rail - L["lowest_inside"] <= 320.0,
                 {"upper_member_above_lowest_mm":
                  round(top_rail - L["lowest_inside"], 1),
                  "sides": "lower rail, upper rail, diagonals",
                  "rear": "rear impact plane"}))
    # T 3.15.3: TSAC box against the impact structures
    imp = [m for m in g.members if m["role"] == "impact"
           and ("Rear" in m["name"] or "SIS" in m["name"]
                or "Lower rail" in m["name"])]
    rear_imp = [m for m in imp if m["kind"] == "rear impact"]
    other = [m for m in imp if m["kind"] != "rear impact"]

    def box_gap(members):
        best = (1e9, None)
        for m in members:
            for q in _segments_of(m, 3.0):
                dx = max(acc["x"][0] - q[0], 0.0, q[0] - acc["x"][1])
                dy = max(acc["y"][0] - q[1], 0.0, q[1] - acc["y"][1])
                dz = max(acc["z"][0] - q[2], 0.0, q[2] - acc["z"][1])
                gap = math.sqrt(dx * dx + dy * dy + dz * dz) - m["od"] / 2.0
                if gap < best[0]:
                    best = (gap, m["name"])
        return best
    gr, go = box_gap(rear_imp), box_gap(other)
    rep(R.report("T 3.15.3", gr[0] >= 25.0 and go[0] >= 12.5,
                 {"rear_mm": round(gr[0], 1), "rear_member": gr[1],
                  "other_mm": round(go[0], 1), "other_member": go[1]},
                 "the envelope box; fs_accumulator.py checks the container"))
    rep(R.report("EV 5.5.1", acc["z"][1] <= top_rail - 2 * r
                 and acc["z"][0] >= L["lowest_inside"],
                 {"tsac_top_mm": acc["z"][1],
                  "upper_member_bottom_mm": top_rail - 2 * r}))
    rep(R.report("EV 5.5.2", True, "3 tubes a side (lower, upper rail, "
                 "diagonals) and the rear plane; the TSAC is not a member"))
    rep(R.report("EV 4.4.2", True, "the TSAC (below 350 mm) sits inside the "
                 "T 3.15.2 structure; hub motors are EV 4.4.3 items"))
    # T 3.15.5: rear view sweep of the IA section
    ok, slack = check_rear_ia(g)
    rep(R.report("T 3.15.5", ok, {"rear_plane": "uprights, bottom, top, an "
                                  + (f"M (heads {REAR_M_APEX:g} mm off centre)"
                                  if REAR_PLANE == "M" else
                                  f"N (posts {REAR_POST_FRAC * REAR_HALF:.0f}"
                                  " mm off centre, three diagonals)"),
                                  "members_could_be_fatter_mm": slack},
                 "[AMBIG] read as: every 100 x 200 IA position, centre "
                 "within the rear structure's width, extent 30-350 mm, holds "
                 "one member's full section (the chord square to the "
                 "member), at 1 mm steps"))
    # T 3.17.2 / 3.17.7: bulkhead size and IA height
    width = 2 * BULK_HALF + 2 * r
    height = BULK_TOP_Z - L["z_bulk_low"] + 2 * r
    rep(R.report("T 3.17.7", width <= 400.0 and height <= 350.0,
                 {"outside_w_mm": width, "outside_h_mm": height},
                 "no diagonal needed with a standard IA"))
    ia_vol_top = (L["z_bulk_low"] + BULK_TOP_Z) / 2.0 + 50.0
    rep(R.report("T 3.17.2", ia_vol_top <= 350.0,
                 {"aip_bottom_mm": L["z_bulk_low"], "aip_top_mm": BULK_TOP_Z,
                  "ia_volume_top_mm": ia_vol_top},
                 "the AIP covers the bulkhead (to the tubes' centrelines); "
                 "the 100 x 200 x 200 volume of the IA centred on it has its "
                 "top at %.1f mm (<= 350)" % ia_vol_top))
    # T 2.8.6 / 2.8.8: the steering wheel against the front hoop
    w = L["wheel"]
    behind = w["front_x"] - (L["x_fh"] + RH)
    rep(R.report("T 2.8.6", behind <= 250.0, {"behind_mm": round(behind, 1)}))
    rep(R.report("T 2.8.8", w["top_z"] <= L["z_fh_top"] + RH,
                 {"wheel_top_mm": round(w["top_z"], 1),
                  "hoop_top_mm": round(L["z_fh_top"] + RH, 1)}))
    # T 2.2.1: the frame's lowest surface
    rep(R.report("T 2.2.1", low - r >= 30.0, {"frame_lowest_mm": low - r},
                 "the frame only; the undertray and the car are build.py's"))
    # T 3.20.1: pedal face to the AIP (the bulkhead's front face)
    gap = S.PEDAL_FACE_X - (L["x_bulkhead"] - r)
    rep(R.report("T 3.20.1", True, {"pedal_face_to_aip_mm": gap},
                 "the pedal box (fs_controls.py) keeps its non-crushables "
                 ">= 25 mm behind the AIP"))
    # Percy and the helmet lines, T 4.3 / T 5
    h = T.helmet_clearance(p, L["mh_top"], L["fh_top"], L["brace_low"])
    rep(R.report("T 4.3.1a", h["front"] >= 50.0,
                 {"clearance_mm": round(h["front"], 1)}, by="fs_templates"))
    rep(R.report("T 4.3.1b", h["brace"] >= 50.0,
                 {"clearance_mm": round(h["brace"], 1)}, by="fs_templates"))
    rep(R.report("T 4.3.4", p["hip_to_pedal_mm"] >= 915.0,
                 {"hip_to_pedal_mm": round(p["hip_to_pedal_mm"], 1)},
                 by="fs_templates"))
    rep(R.report("T 5.1.3", True, {"seat_back_deg": p["seat_back_deg"],
                                   "class": "reclined"
                                   if p["seat_back_deg"] > 30 else "upright"},
                 by="fs_templates"))
    rep(R.report("T 4.6.1", p["seat_bottom_z"] >= L["lowest_inside"],
                 {"seat_bottom_mm": p["seat_bottom_z"],
                  "lowest_sis_top_mm": L["lowest_inside"]},
                 by="fs_templates"))
    lap_ang = math.degrees(math.atan2(p["hip"][1] - g.lap[2],
                                      g.lap[0] - p["hip"][0]))
    rep(R.report("T 5.4.5", 60.0 <= lap_ang <= 80.0,
                 {"lap_belt_deg": round(lap_ang, 1),
                  "anchor": [round(c, 1) for c in g.lap]}))
    rep(R.report("T 5.5.4", 180.0 <= 2 * g.shoulder[1] <= 230.0,
                 {"apart_mm": 2 * g.shoulder[1]}))
    sh = (p["shoulder"][0], p["shoulder"][1] + p["r_small"])
    belt = math.degrees(math.atan2(g.shoulder[2] - sh[1],
                                   g.shoulder[0] - sh[0]))
    rep(R.report("T 5.5.5", -20.0 <= belt <= 10.0,
                 {"shoulder_belt_deg": round(belt, 1)}))
    rep(R.report("T 5.6.1", True, {"setup": "at the lap anchorages",
                                   "anchor": [round(c, 1) for c in g.lap]},
                 "second setup of T 5.6.1: the driver sits on the "
                 "anti-submarine belts, anchored at the lap anchorages; "
                 "T 4.5.4's 19.5 kN applies"))
    # the cockpit templates (the app checks the same with requirements)
    og, xg = L["opening_gap"], L["xs_gap"]
    rep(R.report("T 4.1.1", og[0] > 0.0, {"gap_mm": round(og[0], 1),
                                         "nearest": og[1],
                                         "x_front": round(L["opening_x"], 1)},
                 by="fs_templates"))
    rb = rack_box(g)
    ok_path, path = cross_section_path(g, [rb] if rb else [])
    over = [r for r in path if rb and r[1] is not None
            and rb["x"][0] - 4 <= r[0] <= rb["x"][1] + 4]
    xf = L.get("xs_gap_front")
    rep(R.report("T 4.2.1", xg[0] > 0.0 and ok_path and
                 (xf is None or xf[0] > 0.0),
                 {"straight_sweep_gap_mm": round(xg[0], 1),
                  "nearest": xg[1], "z_bottom": L["xs_z_bottom"],
                  "footwell_sweep": None if xf is None else {
                      "x_mm": [round(T.cross_section_x_end(), 1),
                               round(L["xs_split_x"], 1)],
                      "z_bottom": L["xs_z_bottom_front"],
                      "gap_mm": round(xf[0], 1), "nearest": xf[1]},
                  "path_with_rack": ok_path,
                  "over_the_rack_z_bottom": over[0][1] if over else None},
                 "the straight sweep is the frame alone (the app checks it);"
                 " with the steering rack as a 40 mm housing between the "
                 "tie rods' inner points the template passes by rising over "
                 "it (T 4.2.1 lets it move up and down)", by="fs_templates"))
    rep(R.report("T 3.10.5", None, None, "welded steel front hoop: the SES "
                 "baseline [AMBIG]"))
    out += frame_rule_rows(g)
    return out


PRIMARY_ROLES = ("hoop", "main_hoop", "impact", "structural", "support",
                 "harness", "harness_bar", "mh_post", "mount_cross")


def multi_piece(g):
    """T 3.2.6's members: the primary members (not the roll hoops) that are
    bent, and the runs of primary members that continue one another (two
    collinear members of one size meeting at a node nothing else joins:
    one member made of two tubes)."""
    out = []
    prim = [m for m in g.members if m["role"] in PRIMARY_ROLES]
    for m in prim:
        if m["role"] not in ("hoop", "main_hoop") and len(m["points"]) > 2:
            out.append({"members": [m["name"]], "why": "bent"})
    ends = {}
    for m in g.members:
        for k in (0, -1):
            q = tuple(round(c, 1) for c in m["points"][k])
            ends.setdefault(q, []).append((m, k))
    for q, ms in ends.items():
        if len(ms) != 2:
            continue
        (a, ka), (b, kb) = ms
        if a["role"] not in PRIMARY_ROLES or b["role"] not in PRIMARY_ROLES \
                or a["size"] != b["size"] \
                or a["role"] in ("hoop", "main_hoop"):
            continue
        da = unit(sub(a["points"][1 if ka == 0 else -2], a["points"][ka]))
        db = unit(sub(b["points"][1 if kb == 0 else -2], b["points"][kb]))
        if dot(da, db) < -math.cos(math.radians(5.0)):
            out.append({"members": [a["name"], b["name"]],
                        "why": "collinear at a node nothing else joins",
                        "node": list(q)})
    return out


def _x_envelope(members, x):
    """The side view's top and bottom (z, the tubes' surfaces) of members
    at station x; None where no member spans it."""
    zs = []
    for m in members:
        r_ = m["od"] / 2.0
        P = m["points"]
        for a, b in zip(P, P[1:]):
            if min(a[0], b[0]) - r_ <= x <= max(a[0], b[0]) + r_:
                if abs(b[0] - a[0]) < 1e-9:
                    zs += [min(a[2], b[2]) - r_, max(a[2], b[2]) + r_]
                else:
                    t = min(1.0, max(0.0, (x - a[0]) / (b[0] - a[0])))
                    z = a[2] + t * (b[2] - a[2])
                    zs += [z - r_, z + r_]
    return (min(zs), max(zs)) if zs else None


def _yz_hull(members, x0, x1):
    """The front view's outline of the members that lie (in part) between
    x0 and x1: the convex hull of their sections' extremes in (|y|, z)."""
    pts = []
    for m in members:
        r_ = m["od"] / 2.0
        P = m["points"]
        for a, b in zip(P, P[1:]):
            if max(a[0], b[0]) < x0 or min(a[0], b[0]) > x1:
                continue
            for q in (a, b):
                for dy, dz in ((r_, 0), (-r_, 0), (0, r_), (0, -r_)):
                    pts.append((abs(q[1]) + dy, q[2] + dz))
                    pts.append((-abs(q[1]) - dy, q[2] + dz))
    return _hull2(pts)


def _hull2(pts):
    pts = sorted(set(pts))
    if len(pts) < 3:
        return pts

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lo, hi = [], []
    for p in pts:
        while len(lo) >= 2 and cross(lo[-2], lo[-1], p) <= 0:
            lo.pop()
        lo.append(p)
    for p in reversed(pts):
        while len(hi) >= 2 and cross(hi[-2], hi[-1], p) <= 0:
            hi.pop()
        hi.append(p)
    return lo[:-1] + hi[:-1]


def _in_hull(h, p):
    """How far p lies inside the convex polygon h (counter-clockwise): the
    least distance to its edges, negative outside."""
    best = 1e9
    for i in range(len(h)):
        a, b = h[i], h[(i + 1) % len(h)]
        ex, ey = b[0] - a[0], b[1] - a[1]
        L_ = math.hypot(ex, ey)
        best = min(best, (ex * (p[1] - a[1]) - ey * (p[0] - a[0])) / L_)
    return best


def legs_in_views(g, legs=None):
    """T 4.2.3: the driver's legs and feet (fs_templates.driver_legs)
    inside the primary structure in side and front view. Side: at each
    station along a leg, its silhouette (the capsule's axis +- its radius
    in z) between the structure's bottom and top there (between the
    hoops, the top is the line joining their tops); front: the
    capsule's section (|y| +- r, z +- r) inside the outline of the
    members between the feet and the hips. Returns each view's worst
    margin (mm, negative outside) and where."""
    L = g.lay
    legs = legs or T.driver_legs(L)
    prim = [m for m in g.members if m["role"] in PRIMARY_ROLES]
    side = (1e9, None)
    xs = [c[0] for _, a, b, _r in legs for c in (a, b)]
    hull = _yz_hull(prim, min(xs) - 100.0, max(xs))
    front = (1e9, None)
    fh, mh = L["fh_top"], L["mh_top"]
    for nm, a, b, r_ in legs:
        for k in range(21):
            t = k / 20.0
            q = [a[i] + t * (b[i] - a[i]) for i in range(3)]
            env = _x_envelope(prim, q[0])
            if env is not None and fh[0] < q[0] < mh[0]:
                # (between the hoops the side view's top is the line from
                # the front hoop's top to the main hoop's: the cockpit's
                # opening lies under both, it is not outside the
                # structure; ahead of the front hoop it is the members)
                t_ = (q[0] - fh[0]) / (mh[0] - fh[0])
                env = (env[0], max(env[1], fh[1] + t_ * (mh[1] - fh[1])))
            if env is None:
                side = min(side, (-1e3, f"{nm}: no structure at x "
                                         f"{q[0]:.0f}"))
            else:
                m_ = min(q[2] - r_ - env[0], env[1] - (q[2] + r_))
                side = min(side, (round(m_, 1),
                                  f"{nm} at x {q[0]:.0f} z {q[2]:.0f}"))
            for dy, dz in ((r_, 0), (-r_, 0), (0, r_), (0, -r_)):
                p_ = (abs(q[1]) + dy, q[2] + dz)
                front = min(front, (round(_in_hull(hull, p_), 1),
                                    f"{nm} at y {q[1]:.0f} z {q[2]:.0f}"))
    return {"side": side, "front": front}


INSPECTION_HOLE = 4.5      # T 3.8.6
# each hoop's hole: its left leg's lower straight (foot to the first node
# up it, the bulkhead support's at z 327 / the low V's), at this height, on
# its forward face (the main hoop's outboard face is behind the coolant
# shield's last wall, its rear face behind the firewall)
INSPECTION_Z = 190.0


def inspection_holes(g):
    """T 3.8.6: a 4.5 mm hole in a non-critical straight of each hoop,
    where its tube is free over 180 deg: (hoop, point on the tube's
    surface, outward normal, tube direction, the nearest member end along
    the tube, mm)."""
    out = []
    for nm in ("Front hoop", "Main hoop"):
        m = g.find(nm)
        P = m["points"]
        a, b = P[-1], P[-2]              # the left leg, foot up
        w = unit(sub(b, a))
        t = (INSPECTION_Z - a[2]) / w[2]
        c = [a[i] + w[i] * t for i in range(3)]
        n = (-1.0, 0.0, 0.0)
        q = [c[i] + n[i] * m["od"] / 2.0 for i in range(3)]
        near = 1e9
        for o in g.members:
            if o is m:
                continue
            for e in (o["points"][0], o["points"][-1]):
                if seg_point_dist(e, a, b)[0] < m["od"]:
                    near = min(near, norm(sub(e, c)))
        out.append({"hoop": nm, "at_mm": [round(v, 2) for v in q],
                    "normal": list(n), "axis": [round(v, 6) for v in w],
                    "centre": c, "r": m["od"] / 2.0, "wall": m["wall"],
                    "nearest_node_mm": round(near, 1)})
    return out


def frame_rule_rows(g):
    """T 3.2.6, T 3.8.6, T 4.2.3 and T 4.4.1 from the graph."""
    L = g.lay
    p = L["percy"]
    out = []
    holes = inspection_holes(g)
    # (free over 180 deg: no member ends on the tube within 100 mm of it,
    # on either side; what later stages fit to a hoop is the car's sweep)
    out.append(R.report("T 3.8.6", all(h["nearest_node_mm"] >= 100.0
                                       for h in holes), {
        "d_mm": INSPECTION_HOLE,
        "holes": {h["hoop"]: {"at_mm": h["at_mm"], "facing": h["normal"],
                              "nearest_node_mm": h["nearest_node_mm"]}
                  for h in holes}},
        "a Hole feature on each hoop's left leg (stage_frame.build_frame), "
        "on its forward face between its foot and its first node"))
    mp = multi_piece(g)
    out.append(R.report("T 3.2.6", not mp, {
        "bent_or_multi_piece": mp,
        "primary_members": sum(m["role"] in PRIMARY_ROLES
                               for m in g.members)},
        "every primary member but the roll hoops is one straight tube "
        "between two nodes: none needs T 3.2.6's support tube"))
    v = legs_in_views(g)
    out.append(R.report("T 4.2.3", v["side"][0] >= 0.0 and v["front"][0] >= 0.0,
                        {"side_view_margin_mm": v["side"][0],
                         "side_worst": v["side"][1],
                         "front_view_margin_mm": v["front"][0],
                         "front_worst": v["front"][1]},
                        "the Driver's legs and feet (fs_templates."
                        "driver_legs) inside the primary members' side "
                        "outline at each station and their front outline"))
    # T 4.4.1: a chassis member alongside the driver at the neck (between
    # the shoulder's top and the helmet's bottom, within the shoulders'
    # reach fore and aft of the neck)
    z0 = p["shoulder"][1] + p["r_small"]
    z1 = p["head"][1] - p["r_head"]
    xn = p["shoulder"][0]
    beside = []
    for m in g.members:
        if m["role"] in ("free", "floor"):
            continue
        P = m["points"]
        for a, b in zip(P, P[1:]):
            for k in range(41):
                t = k / 40.0
                q = [a[i] + t * (b[i] - a[i]) for i in range(3)]
                if z0 <= q[2] <= z1 and abs(q[0] - xn) <= p["r_small"] \
                        and abs(q[1]) > 150.0:
                    beside.append(m["name"])
                    break
    beside = sorted(set(beside))
    out.append(R.report("T 4.4.1", not beside, {
        "members_alongside_the_neck": beside,
        "neck_band_z_mm": [round(z0), round(z1)],
        "neck_x_mm": round(xn)},
        "no chassis member alongside the driver between the shoulders' "
        "top and the helmet's bottom (within the shoulder's 100 mm of the "
        "neck fore and aft, outboard of the 300 mm neck band): nothing "
        "for the shoulders to pass under"))
    return out


def leg_control(g, dz_over_top=20.0):
    """T 4.2.3's negative control: a foot raised until it stands
    dz_over_top over the structure's top at its station; the side view
    must fail it."""
    L = g.lay
    legs = T.driver_legs(L)
    prim = [m for m in g.members if m["role"] in PRIMARY_ROLES]
    out = []
    for nm, a, b, r_ in legs:
        if nm != "foot L":
            out.append((nm, a, b, r_))
            continue
        top = max(a, b, key=lambda q: q[2])
        env = _x_envelope(prim, top[0])
        dz = env[1] - (top[2] + r_) + dz_over_top
        out.append((nm, (a[0], a[1], a[2] + dz), (b[0], b[1], b[2] + dz),
                    r_))
    return legs_in_views(g, out)


def untriangulated_bays(g):
    """check_frame's question on the DESIGN graph, with exact nodes: nodes
    are member ends (1 mm), edges the members cut at every node on them, a
    bay a flat (5 %) four-cycle with neither diagonal. Hoops are one member
    through their bends (their corners are not nodes). Returns the bays'
    corner node lists."""
    pts = []

    def nid(p):
        for i, q in enumerate(pts):
            if norm(sub(p, q)) < 1.0:
                return i
        pts.append(tuple(p))
        return len(pts) - 1
    for m in g.members:
        nid(m["points"][0])
        nid(m["points"][-1])
    edges = set()
    for m in g.members:
        on = []
        for i, q in enumerate(list(pts)):
            d, at, _ = poly_dist(q, m["points"])
            if d < 1.0:
                on.append((at, i))
        on.sort()
        for (a1, i), (a2, j) in zip(on, on[1:]):
            if i != j:
                edges.add((min(i, j), max(i, j)))
    adj = {}
    for i, j in edges:
        adj.setdefault(i, set()).add(j)
        adj.setdefault(j, set()).add(i)

    # two nodes on one STRAIGHT run of one member are braced by it, however
    # many nodes lie between
    straight = set()
    for m in g.members:
        P = m["points"]
        for k in range(len(P) - 1):
            on = [i for i, q in enumerate(pts)
                  if seg_point_dist(q, P[k], P[k + 1])[0] < 1.0]
            for i in on:
                for j in on:
                    if i < j:
                        straight.add((i, j))

    def joined(i, j):
        key = (min(i, j), max(i, j))
        return key in edges or key in straight
    seen, out = set(), []
    for u in adj:
        for w in adj:
            if w <= u or joined(u, w):
                continue
            sh = sorted(adj[u] & adj[w])
            for a_ in range(len(sh)):
                for b_ in range(a_ + 1, len(sh)):
                    v, x = sh[a_], sh[b_]
                    if joined(v, x):
                        continue
                    A, B, C, E = pts[u], pts[v], pts[w], pts[x]
                    n = (
                        (C[1] - A[1]) * (B[2] - A[2]) - (C[2] - A[2]) * (B[1] - A[1]),
                        (C[2] - A[2]) * (B[0] - A[0]) - (C[0] - A[0]) * (B[2] - A[2]),
                        (C[0] - A[0]) * (B[1] - A[1]) - (C[1] - A[1]) * (B[0] - A[0]))
                    area = norm(n)
                    span = max(norm(sub(C, A)), norm(sub(E, B)))
                    if area < 1e-9:
                        continue
                    if abs(dot(unit(n), sub(E, A))) > 0.05 * span:
                        continue
                    # a "bay" with three corners on one straight is a
                    # triangle with a node on its side: not a bay
                    quad = [A, B, C, E]
                    flat3 = False
                    for k in range(4):
                        p0, p1, p2 = quad[k - 1], quad[k], quad[(k + 1) % 4]
                        e1, e2 = unit(sub(p0, p1)), unit(sub(p2, p1))
                        if abs(dot(e1, e2)) > 0.995:
                            flat3 = True
                    if flat3:
                        continue
                    key = tuple(sorted((u, v, w, x)))
                    if key in seen:
                        continue
                    seen.add(key)
                    out.append([tuple(round(c, 1) for c in pts[k])
                                for k in (u, v, w, x)])
    return out


def _seg_hits_box(a, b, lo, hi):
    """Whether 2D segment a-b meets the box [lo, hi] (Liang-Barsky)."""
    t0, t1 = 0.0, 1.0
    for i in range(2):
        d = b[i] - a[i]
        if abs(d) < 1e-12:
            if a[i] < lo[i] or a[i] > hi[i]:
                return False
            continue
        ta, tb = (lo[i] - a[i]) / d, (hi[i] - a[i]) / d
        if ta > tb:
            ta, tb = tb, ta
        t0, t1 = max(t0, ta), min(t1, tb)
        if t0 > t1:
            return False
    return True


IA_W, IA_H = 200.0, 100.0      # T 3.17.2's minimum IA section


def rear_ia_misses(g, grow=0.0, step=2.0):
    """T 3.15.5 in rear view: the 100 x 200 IA section at every position
    with its centre within the rear impact structure's width and its
    extent between 30 and 350 mm above the ground; a position is held when
    one rear-plane member's FULL cross section (the 2 r chord square to the
    member, `grow` mm fatter a side) lies inside it somewhere along the
    member. Returns the positions (y centre, z bottom) none holds."""
    xr = g.lay["x_rear"]
    segs = []
    for m in g.members:
        pts = m["points"]
        if m["kind"] != "rear impact" or any(abs(q[0] - xr) > 1.0
                                              for q in pts):
            continue
        for a, b in zip(pts, pts[1:]):
            segs.append(((a[1], a[2]), (b[1], b[2]), m["od"] / 2.0 + grow))
    half = max(abs(q[1]) for m in g.members if m["kind"] == "rear impact"
               for q in m["points"])
    out = []
    yc = -half
    while yc <= half + 1e-9:
        zb = 30.0
        while zb <= 350.0 - IA_H + 1e-9:
            zc = zb + IA_H / 2.0
            held = False
            for a, b, r in segs:
                L = math.dist(a, b)
                ny, nz = -(b[1] - a[1]) / L, (b[0] - a[0]) / L
                hy = IA_W / 2.0 - r * abs(ny)
                hz = IA_H / 2.0 - r * abs(nz)
                if hy >= 0 and hz >= 0 and _seg_hits_box(
                        a, b, (yc - hy, zc - hz), (yc + hy, zc + hz)):
                    held = True
                    break
            if not held:
                out.append((round(yc, 1), round(zb, 1)))
            zb += step
        yc += step
    return out


def check_rear_ia(g):
    """T 3.15.5: (ok, margin): every IA position held (rear_ia_misses), and
    how much fatter a side every member could be drawn and still hold them
    all (bisection, 0.25 mm): the reading's slack."""
    ok = not rear_ia_misses(g, 0.0, 1.0)
    lo, hi = 0.0, 0.0
    if ok:
        hi = 8.0
        while hi - lo > 0.25:
            mid = (lo + hi) / 2.0
            if rear_ia_misses(g, mid, 2.0):
                hi = mid
            else:
                lo = mid
    return ok, lo


def nodes_clear_of_bends(g):
    """Every member END landing on a hoop must sit on a straight, clear of
    the bend arcs by its fishmouth's footprint along the hoop (r / sin of
    the angle it meets at) plus the hoop's wall: the app refuses a cope on
    a bend. Returns rows (member, hoop, margin_mm); a negative margin is a
    joint on a bend."""
    rows = []
    for nm in ("Front hoop", "Main hoop"):
        h = g.find(nm)
        pts = h["points"]
        arcs = []
        for i in range(1, len(pts) - 1):
            t, _ = bend_tangent(pts[i - 1], pts[i], pts[i + 1], h["former"])
            arcs.append((i, pts[i], t))
        for m in g.members:
            if m is h:
                continue
            for e, nxt in ((m["points"][0], m["points"][1]),
                           (m["points"][-1], m["points"][-2])):
                d, _, _ = poly_dist(e, pts)
                if d > 1.0:
                    continue
                # the hoop's local direction: the segment the end is on
                best = None
                for i in range(len(pts) - 1):
                    dd, _ = seg_point_dist(e, pts[i], pts[i + 1])
                    if best is None or dd < best[0]:
                        best = (dd, unit(sub(pts[i + 1], pts[i])))
                cosang = abs(dot(best[1], unit(sub(nxt, e))))
                sin = max(1e-3, math.sqrt(max(0.0, 1.0 - cosang ** 2)))
                foot = m["od"] / 2.0 / sin + h["wall"]
                margin = min(norm(sub(e, c)) - t - foot for _, c, t in arcs)
                rows.append((m["name"], nm, round(margin, 1)))
    return rows


# ---------------------------------------------------------------------------
def build(d, g, log=print):
    """Build every member in the active part with chassis_frame.Frame."""
    import chassis_frame
    from chassis_frame import Frame
    # Frame reads its sizes from chassis_spec (as S): register ours there.
    for m in g.members:
        chassis_frame.S.OD[m["size"]] = m["od"]
        chassis_frame.S.WALL[m["size"]] = m["wall"]
    chassis_frame.S.WELD_GAP = WELD_GAP
    topology(g)
    f = Frame(d)
    for m in sorted(g.members, key=lambda m: m["rank"]):
        f.add(m["name"], m["points"], m["size"], m["rank"], m["former"],
              through=m.get("through", (False, False)))
    copes = f.build(log=None)
    return f, copes


def summary(g):
    mass = 0.0
    rows = {}
    for m in g.members:
        a, _ = R.section_props(m["od"], m["wall"])
        length = sum(norm(sub(m["points"][i + 1], m["points"][i]))
                     for i in range(len(m["points"]) - 1))
        kg = a * length * S.STEEL["density_kg_m3"] * 1e-9
        mass += kg
        rows.setdefault(m["size"], [0, 0.0])
        rows[m["size"]][0] += 1
        rows[m["size"]][1] += length
    return mass, rows


if __name__ == "__main__":
    g = design()
    place_templates(g)
    L = g.lay
    print(f"pickups: {g.pickup_source}")
    for k in ("x_bulkhead", "x_fh", "x_mh", "x_rear", "z_sis", "z_fh_top",
              "z_mh_top"):
        print(f"  {k:12s} {L[k]:8.1f}")
    print(f"  accumulator {L['accumulator']}")
    print(f"  rear rungs {[round(z, 1) for z in g.rungs]}")
    mass, rows = summary(g)
    print(f"{len(g.members)} members, ~{mass:.1f} kg (centreline lengths)")
    for s, (n, l) in rows.items():
        print(f"  {s:12s} {n:3d} members {l / 1000:6.2f} m")
    for row in check_rules(g):
        print(f"  {row['result']:12s} {row['id']:16s} {row['value']}")
    print("tabs:", [(t["pickup"], t["from_surface_mm"]) for t in g.tabs])
    print("conflicts:", g.conflicts)
    print("bends:", nodes_clear_of_bends(g))
