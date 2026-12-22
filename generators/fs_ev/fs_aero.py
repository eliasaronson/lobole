# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Phase 8 of the Formula Student EV (docs/plans/formula-student-ev.md):
the aero devices, DRAWN and rule-checked, not evaluated.

The app has no CFD, so nothing here claims a downforce: `hand_estimate()`
is a labelled 2D hand number from the section's published lift data and
the planform, nothing more (an OpenFOAM hand-off would be the way to an
answer, docs/plans/formula-student-ev.md "What the app cannot do yet").

The section is the Selig S1223 (high lift at low Reynolds number), read
from the UIUC Airfoil Coordinates Database,
https://m-selig.ae.illinois.edu/ads/coord/s1223.dat (downloaded to
scratch/fs_ev/vendor/airfoils/s1223.dat; parsed as data, never executed).
Its design and test: M. S. Selig and J. J. Guglielmo, "High-Lift
Low Reynolds Number Airfoil Design", Journal of Aircraft 34(1), 1997.

No surfacing: each element is the section as ONE sketch spline (a
least-squares cubic through the coordinates, fit_open) closed by a blunt
trailing-edge line, extruded across the span (a loft of two identical
sections is the same solid), its TE edges rounded (T 2.4.1's 1 mm) and
hollowed to its skin.

Coordinates are fs_spec's: x rearward from the front axle, y to the
driver's left, z up from the road; mm.
"""
import math
import os

import numpy as np

import fs_shapes as SH
import fs_spec as S
import fs_templates as T
from fs_shapes import plane_face  # noqa: F401  (fs_bodywork's A.plane_face)

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
S1223_DAT = os.path.join(S.vendor_dir(), "airfoils", "s1223.dat")
S1223_URL = "https://m-selig.ae.illinois.edu/ads/coord/s1223.dat"

# --- the rules' numbers this module checks against ---------------------------
EDGE_R_FORWARD = 3.0     # T 2.4.1: forward-facing edges
EDGE_R_OTHER = 1.0       # T 2.4.1: all other edges
T831_N, T831_AREA_CM2, T831_MAX_MM = 200.0, 225.0, 10.0   # T 8.3.1
T832_N, T832_MAX_MM = 50.0, 25.0                          # T 8.3.2
VAR_KOZ_W, VAR_KOZ_H = 75.0, 250.0   # T 2.1.4 cuboids (either orientation)
IA_N = 95000.0            # T 3.19.4: the standard IA's peak
IA_MOUNT_LIMIT_N = 120000.0   # T 3.19.4: IA + non-crushables (wing mounts)

# --- materials -------------------------------------------------------------
# The app has no laminate FEM: a wing skin is a quasi-isotropic CFRP
# laminate smeared to one isotropic material (E of a [0/+-45/90]s
# T700/epoxy laminate, ~45-55 GPa; strength a conservative first-ply
# number). The receipt says so beside every number it produces.
CFRP_QI = {"young_gpa": 50.0, "poisson": 0.30, "density_kg_m3": 1550.0,
           "yield_mpa": 300.0}
AL6061 = {"young_gpa": 68.9, "poisson": 0.33, "density_kg_m3": 2700.0,
          "yield_mpa": 276.0}   # 6061-T6 (ASM / MatWeb typical)


# --- the section ---------------------------------------------------------------
def load_s1223(path=S1223_DAT):
    """The S1223 coordinates, Selig order (TE, upper surface, LE, lower
    surface, TE), x/c in [0, 1]. Refuses a file that is not that."""
    pts = []
    with open(path) as fh:
        lines = fh.read().splitlines()
    if not lines or "S1223" not in lines[0].upper():
        raise SystemExit(f"{path}: not the S1223 file (header {lines[:1]})")
    for ln in lines[1:]:
        p = ln.split()
        if not p:
            continue
        if len(p) != 2:
            raise SystemExit(f"{path}: unexpected line {ln!r}")
        x, z = float(p[0]), float(p[1])
        if not (-0.01 <= x <= 1.01 and -0.2 <= z <= 0.3):
            raise SystemExit(f"{path}: coordinate out of range {ln!r}")
        pts.append((x, z))
    if len(pts) < 40:
        raise SystemExit(f"{path}: only {len(pts)} points")
    return pts


def place(contour, le, alpha_deg, inverted=True):
    """The section in the car's side plane (x, z): flipped for downforce
    (`inverted`: the suction side down), turned `alpha_deg` with its
    trailing edge UP (the angle of attack of an inverted wing), its leading
    edge at `le`."""
    a = math.radians(alpha_deg)
    out = []
    for x, z in contour:
        z = -z if inverted else z
        out.append((le[0] + x * math.cos(a) - z * math.sin(a),
                    le[1] + x * math.sin(a) + z * math.cos(a)))
    return out


# --- B-splines ---------------------------------------------
def _basis(knots, p, u):
    """All B-spline basis values N_{i,p}(u) (Cox-de Boor)."""
    n = len(knots) - p - 1
    N = np.zeros(len(knots) - 1)
    for i in range(len(knots) - 1):
        if knots[i] <= u < knots[i + 1] or (
                u == knots[-1] and knots[i] < knots[i + 1] == knots[-1]):
            N[i] = 1.0
    for k in range(1, p + 1):
        M = np.zeros(len(knots) - 1 - k)
        for i in range(len(M)):
            a = 0.0
            if knots[i + k] != knots[i]:
                a = (u - knots[i]) / (knots[i + k] - knots[i]) * N[i]
            b = 0.0
            if knots[i + k + 1] != knots[i + 1]:
                b = (knots[i + k + 1] - u) / (knots[i + k + 1]
                                              - knots[i + 1]) * N[i + 1]
            M[i] = a + b
        N = M
    return N[:n]


def _basis_all(knots, p, us):
    """_basis for every u in `us` at once: rows are u, columns the basis
    functions (the same Cox-de Boor recursion, vectorised over u)."""
    kn = np.asarray(knots, float)
    us = np.asarray(us, float)
    n = len(kn) - p - 1
    lo, hi = kn[:-1][None, :], kn[1:][None, :]
    N = ((lo <= us[:, None]) & (us[:, None] < hi)).astype(float)
    last = (us == kn[-1])
    if last.any():
        j = np.where((kn[:-1] < kn[1:]) & (kn[1:] == kn[-1]))[0]
        N[np.ix_(last, j)] = 1.0
    for k in range(1, p + 1):
        m = len(kn) - 1 - k
        d1 = kn[k:k + m] - kn[:m]
        d2 = kn[k + 1:k + 1 + m] - kn[1:1 + m]
        with np.errstate(divide="ignore", invalid="ignore"):
            a = np.where(d1 > 0, (us[:, None] - kn[:m]) / np.where(
                d1 > 0, d1, 1.0), 0.0) * N[:, :m]
            b = np.where(d2 > 0, (kn[k + 1:k + 1 + m] - us[:, None]) /
                         np.where(d2 > 0, d2, 1.0), 0.0) * N[:, 1:1 + m]
        N = a + b
    return N[:, :n]


def evaluate(poles, knots, n=4000):
    us = np.linspace(0.0, 1.0, n)
    pts = _basis_all(knots, 3, us) @ np.asarray(poles, float)
    return us, pts


def curvature_radii(pts):
    """Radius of curvature along a densely sampled curve (finite
    differences on the samples)."""
    d1 = np.gradient(pts, axis=0)
    d2 = np.gradient(d1, axis=0)
    num = np.abs(d1[:, 0] * d2[:, 1] - d1[:, 1] * d2[:, 0])
    den = (d1 ** 2).sum(1) ** 1.5
    with np.errstate(divide="ignore", invalid="ignore"):
        k = num / den
    return np.where(k > 1e-12, 1.0 / k, np.inf)





def open_section(pts, chord, te_thick):
    """The section scaled to `chord` with a blunt trailing edge `te_thick`
    thick (half added to each surface, growing linearly from the LE, the
    usual thickening for manufacture), as ONE open run of points from the
    lower surface's TE round the LE to the upper surface's TE. The app
    closes it with a straight TE line and rounds its two edges with a
    fillet (T 2.4.1's 1 mm)."""
    i_le = min(range(len(pts)), key=lambda k: pts[k][0])
    upper = pts[:i_le + 1]            # TE -> LE
    lower = pts[i_le:]                # LE -> TE
    h = te_thick / chord / 2.0
    up = [(x, z + h * x) for x, z in upper]
    lo = [(x, z - h * x) for x, z in lower]
    run = list(reversed(lo)) + list(reversed(up))[1:]
    # lower TE -> LE -> upper TE
    run = list(reversed(lo))[:-1] + list(reversed(up))
    run = lo[::-1][:-1] + up[::-1]
    return [(x * chord, z * chord) for x, z in run]


def fit_open(points, n_poles=40):
    """A least-squares clamped cubic through an open run of points, ends
    pinned: chord-length parameters and knots placed by averaging them
    (Piegl & Tiller, The NURBS Book, eq. 9.68-9.69), so they crowd where
    the data does (the LE). Fewer poles than points smooths the file's
    own unevenness, which an interpolating spline turns into 1-2 mm
    wiggles at the LE. Returns poles, knots, the largest distance from a
    data point (mm)."""
    P = np.array(points, dtype=float)
    d = np.sqrt(((P[1:] - P[:-1]) ** 2).sum(1))
    u = np.concatenate([[0.0], np.cumsum(d)]) / d.sum()
    n, m = len(P), n_poles
    dd = n / (m - 3.0)
    inner = []
    for j in range(1, m - 3):
        i = int(j * dd)
        a = j * dd - i
        inner.append((1 - a) * u[i - 1] + a * u[i])
    knots = [0.0] * 4 + inner + [1.0] * 4
    A = np.array([_basis(knots, 3, x) for x in u])
    C = np.zeros((2, m))
    C[0, 0], C[1, m - 1] = 1.0, 1.0
    D = np.vstack([P[0], P[-1]])
    K = np.block([[2 * A.T @ A, C.T], [C, np.zeros((2, 2))]])
    X = np.linalg.solve(K, np.vstack([2 * A.T @ P, D]))[:m]
    _, ev = evaluate(X, knots, 6000)
    dev = max(float(np.min(np.hypot(*(ev - q).T))) for q in P)
    return X, knots, dev


def le_radius(poles, knots, n=20000):
    """The smallest convex radius of curvature within 10 % of the chord of
    the leading edge, on the spline the app builds (T 2.4.1: >= 3 mm for
    a forward-facing edge)."""
    _, pts = evaluate(np.asarray(poles), knots, n)
    d1 = np.gradient(pts, axis=0)
    d2 = np.gradient(d1, axis=0)
    cr = d1[:, 0] * d2[:, 1] - d1[:, 1] * d2[:, 0]
    i_le = int(np.argmin(pts[:, 0]))
    convex = np.sign(cr) == np.sign(cr[i_le])
    r = curvature_radii(pts)
    chord = pts[:, 0].max() - pts[i_le, 0]
    near = np.hypot(*(pts - pts[i_le]).T) < 0.1 * chord
    return float(r[near & convex].min()), float(r[i_le])


# --- the design ---------------------------------------------------------------
TIRE_R = S.TIRE_OD_MM / 2.0
FRONT_TIRE_LE_X = -TIRE_R                               # T 8.2.1a plane
REAR_TIRE_TE_X = S.WHEELBASE_MM + TIRE_R
FRONT_OUTER_Y = S.TRACK_F_MM / 2.0 + S.TIRE_WIDTH_MM / 2.0   # 710.25
REAR_OUTER_Y = S.TRACK_R_MM / 2.0 + S.TIRE_WIDTH_MM / 2.0    # 690.25
REAR_INNER_Y = S.TRACK_R_MM / 2.0 - S.TIRE_WIDTH_MM / 2.0    # 499.75
TIRE_TOP_Z = S.TIRE_LOADED_R_MM + TIRE_R                # 400.4

SKIN = 0.9          # mm, CFRP skin of every element (four 0.22 mm
#                     200 gsm prepreg plies, [0/45/-45/0]; it was 1.2,
#                     four 0.3 mm plies: the mass round took 0.3 off
#                     because T 8.3 deflected the wings 5.0 / 1.2 mm of
#                     10 and the skins' aero bending stress is ~10 MPa,
#                     README "Mass round"); the element is a hollow skin, its
#                     trailing 15 % filled solid where the skin's two
#                     sides would meet)
TE_THICK = 3.0      # blunt TE: two 1.2 mm rounds (T 2.4.1 >= 1 mm) and a
#                     0.6 mm flat between them
TE_ROUND = 1.2      # the TE edges' fillet, >= T 2.4.1's 1 mm
PLATE = 2.5         # endplates, CFRP, edges rounded (3.0 until the mass
#                     round; PLATE_ROUND must stay under half of it)
PLATE_ROUND = 1.2   # their perimeter fillet (>= 1 mm, < half the plate)
BEAD_D = 6.4        # a forward-facing endplate edge's bead: R 3.2 >= 3 mm
STAY = 6.0          # the flap bracket at each pylon: a CFRP plate round
#                     every element (their hull), each element's section
#                     cut out of it and the element bonded through it, the
#                     plate against the pylon's outer face, so no element
#                     hangs off the 2.5 mm endplates alone (a front flap
#                     cantilevered from its endplate moved 106 mm under T
#                     8.3.1's 200 N; 206 mm as a laminate shell). It stood
#                     inside the pylon's thickness, overlapping the pylon
#                     and the elements: no part could be made so
FREE_CAP = 3.0      # a free element end's closing wall (thicker than
#                     the skin so its 1.2 mm round stays clear of the
#                     hollow)
PYLON_ROUND = 3.5   # their edges: R >= 3 mm (forward-facing, T 2.4.1)
PYLON = 8.0         # the wings' pylons, CFRP plate (32 plies): the front
#                     wing's carry it unbraced sideways (its lateral mode
#                     35.5 Hz at 8 mm, against 25; a sway mode goes as
#                     t^1.5)
REAR_PYLON = 4.0    # the rear wing's pylons thinned (16 plies) with a bead
#                     on the forward edge (T 2.4.1's R 3 does not fit a
#                     4 mm plate): TRIED in the mass round 2, not built.
#                     Braced across by the crossed stays a pylon holds
#                     (Euler 3.6 kN between the stays' pins against 1.0
#                     kN, fs_wing_brace.pylon_hand_check), but the shell
#                     study refused the wing: a skin face the thinner
#                     pylon's top merged with read a 17.4 mm wall.
REAR_STAY = 3.0     # the rear wing's flap brackets (12 plies; 6 until the
#                     mass round 2): each element's ends bonded through
#                     them, the elements' loads in the plate's plane
N_POLES = 30        # the section spline (fit_open: 0.3-0.7 mm from the
#                     coordinate file at these chords, and a smooth LE)
MARGIN = 5.0        # every T 8.2 limit is met with this to spare (build
#                     tolerance, T 8.2.4's setups)
# T 8.2.4, "any suspension setup with or without a driver": [reading] each
# axle's ride height set within SETUP_TRIM_MM of the drawn one (the spring
# perches' trim: 25 of the 30 mm of jounce T 2.6.1 asks stay), and without
# the driver the car stands up by his weight over the ride rates (75 kg
# on about 4 x 32 N/mm: 5.8 mm): each axle between the two, apart from the
# other. The box stands on the road and the tires, so the car's devices
# move in it (stage_aero's rows "T 8.2.4").
SETUP_TRIM_MM = 5.0
DRIVER_RISE_MM = 6.0
SETUP_MM = (-SETUP_TRIM_MM, SETUP_TRIM_MM + DRIVER_RISE_MM)


def setup_poses():
    """[(name, the front axle's rise, the rear's)]: the four extremes."""
    return [(f"front {f:+g}, rear {r:+g} mm", f, r)
            for f in SETUP_MM for r in SETUP_MM]


def setup_transform(front, rear):
    """The car's placement with its axles raised by front and rear mm, on
    wheels that stay where they stand (the pitch about the wheels' height):
    (position, orientation xyzw)."""
    a = math.atan2(front - rear, S.WHEELBASE_MM)  # + lifts the nose
    c, s = math.cos(a), math.sin(a)
    z0 = S.TIRE_LOADED_R_MM
    # R = about +y by a: (x, z) -> (c x + s z, -s x + c z); the front wheel's
    # centre to (0, z0 + front)
    return ([-s * z0, 0.0, z0 + front - c * z0],
            [0.0, math.sin(a / 2.0), 0.0, math.cos(a / 2.0)])


def setup_shift(x, z):
    """The most a point of the car falls and goes back over the poses, each
    rounded up to 0.1 mm (at the sums' own digits the kernel refused the
    rear wing's pylon: the union lost it)."""
    fall, back = 0.0, 0.0
    for _, f, r in setup_poses():
        (px, _, pz), q = setup_transform(f, r)
        a = 2.0 * math.atan2(q[1], q[3])
        fall = max(fall, z - (pz - math.sin(a) * x + math.cos(a) * z))
        back = max(back, px + math.cos(a) * x + math.sin(a) * z - x)
    return math.ceil(fall * 10.0) / 10.0, math.ceil(back * 10.0) / 10.0


FW_PYLON_X = -500.0     # the front pylons' bolts: on a tab beside each
#                     lower front rail, behind the AIP (T 3.20.2); the
#                     pylon's foot ends 25 mm behind it, ahead of where
#                     the front brake hose leaves the footwell (x -430)
# the front wing's main element at static ride height (52.0 left 9.87 mm
# under it braking from top speed once the coolant covers were closed, 1.4
# kg more on the car; 52.3 left 8.95 once the rear springs came down to
# 300 lbf/in for the rear dampers' low-speed ratios, the car pitching
# more; 53.5 left 9.99 with AMK's inverter kit from its STEP, 0.4 kg more;
# fs_dynamics asks 10). Raised, the main element comes closer under the
# AIP (T 3.19.4's 10 mm: 10.2 at 53.5, 9.7 at 54.0): 53.6 held both, until
# round 26's main hoop stays (1.8 kg, high up: 9.61 mm under braking):
# the AIP went up 1 mm (fs_spec.BULKHEAD_LOW_Z) and the wing 0.7
GROUND_MIN = 54.3
#                     (its endplates' bottoms 3 mm lower). 45 left the
#                     wing's lowest point 3.5 mm over the road in
#                     fs_dynamics' 1.5 g braking case at top speed (the
#                     axle's sink and the pitch: 32 mm at the wing) against
#                     its 10; 7 mm higher holds it on the springs the ride
#                     targets choose (no catalogue spring is stiff enough
#                     to hold it instead: README "Dynamics")


def _rail_z(x):
    import fs_frame as F
    return round(F.lower_rail_z(x), 1)


def front_wing(elements=None):
    """The front wing: a full-span main element and two flaps split at
    the centre (the nose and the impact attenuator sit between them).

    Length: T 8.2.3b, no more than 700 mm ahead of the front tires (the
    main element's LE is MARGIN + 8 mm behind that line). The whole stack
    ends ahead of T 2.1.3b's 75 mm keep-out in front of the tire. Height:
    T 8.2.1a, under 350. Width: the endplates' outer faces 80 mm inside
    the front tires' outer planes, which leaves T 2.1.4's 75 mm wide
    vertical cuboid free on each side (one reading of the rule: the team
    places it, and here it sits outboard of the endplates)."""
    le_x = FRONT_TIRE_LE_X - 700.0 + MARGIN + 8.0          # -890.2
    half = FRONT_OUTER_Y - VAR_KOZ_W - MARGIN              # 630.25
    if elements is None:
        elements = [
            # main: chord sized to the 700 mm zone less the flap; one
            # piece across the car, under the nose and under the AIP in
            # front view (its top below the bulkhead's bottom member,
            # fs_spec.BULKHEAD_LOW_Z: T 3.19.4), tying the two pylons
            # (5 deg; the flap 225 mm at 28: the CFD round 3's balance,
            # README "Aero (CFD)": at 34 the continuous wing under the
            # raised bulkhead put 70 % of the car's downforce on the front
            # axle)
            {"name": "FW main", "chord": 300.0, "alpha": 5.0,
             "le": (le_x, None),
             # (its ends 1.5 mm into the endplates: at 1.0 the right
             # end left a sliver of its cap on the endplate's face,
             # which cut the endplate's shell off the wing's)
             "span": [(-half + PLATE - 1.5, half - PLATE + 1.5)],
             "open_ends": []},
            # flap: its LE 10 mm under the main's TE in x and a
            # 12 mm slot gap above it (inverted wing: the flap sits above
            # and behind the main TE); split at |y| 226: its trailing part
            # reaches behind the AIP's plane, so it stays outboard of the
            # footwell's side panels (fs_bodywork: their outer face at
            # |y| <= 221 there), 6 mm inboard of the pylon
            {"name": "FW flap", "chord": 225.0, "alpha": 28.0,
             "after": ("FW main", 10.0, 12.0),
             "span": [(226.0, half - PLATE + 1.0),
                      (-half + PLATE - 1.0, -226.0)],
             "open_ends": []},
        ]
    return {
        "name": "Front wing",
        "elements": elements,
        "ground_min": GROUND_MIN,
        "endplate_y": half,            # outer face
        # each flap's inner end closed and rounded, 6 mm inboard of the
        # stay that carries it at the pylon
        "endplate_margin": 15.0,
        # the endplate's bottom 3 mm under the main element's lowest point
        # (level with it, the union leaves a sliver face the mesher cannot
        # take)
        "endplate_z_min": GROUND_MIN - 3.0,
        # T 8.2.3b: the bead's front no further than 700 mm ahead of the
        # tires, MARGIN to spare
        "endplate_x": (FRONT_TIRE_LE_X - 700.0 + MARGIN + BEAD_D / 2.0,
                       FRONT_TIRE_LE_X - 75.0 - MARGIN - 100.0),
        # pylons: CFRP plates outboard of the footwell's side panels
        # (fs_bodywork) to a tab on each lower rail's outer side, behind
        # the AIP (T 3.20.2); one M6 each, the fuse T 3.19.4 asks for
        "pylon_y": (232.0, 232.0 + PYLON),
        "pylon_t": PYLON, "pylon_round": PYLON_ROUND, "pylon_bead": False,
        "stay_t": STAY,
        # the bolt on the lower front rail's axis height there
        "pylon_fix": (FW_PYLON_X, _rail_z(FW_PYLON_X)),
    }


def rear_wing(elements=None):
    """The rear wing: three elements behind the head restraint support.

    Length: T 8.2.3a, the last flap's TE MARGIN short of 250 mm behind the
    rear tires. Height: T 8.2.1b, under 1100 (the stack tops out well
    below). Width: T 8.2.2c, above 700 mm the rear tires' outer planes
    (endplates MARGIN inside); every element sits above 700 + MARGIN so
    T 8.2.2b's 150 mm-inboard band (400-700 mm) holds only the pylons.
    The main element's LE is set where the main hoop braces have dropped
    well below it (they run from the hoop top down to the rear plane)."""
    half = REAR_OUTER_Y - MARGIN                            # 685.25
    # T 8.2.4: up and forward by what a setup takes of the two limits
    x_lim = REAR_TIRE_TE_X + 250.0 - MARGIN
    up, _ = setup_shift(x_lim, 700.0)
    _, fwd = setup_shift(x_lim, 1010.0)
    if elements is None:
        elements = [
            {"name": "RW main", "chord": 240.0, "alpha": 5.0,
             "le": (1475.0 - fwd, None),
             "span": [(-half + PLATE - 1.0, half - PLATE + 1.0)],
             "open_ends": []},
            # the flaps at 25 / 45 deg (README "Aero (CFD)", round 3: the
            # balance; round 2 had trimmed them to 22 / 42 while the split
            # front wing made too little). Flap 2 at 165 mm (its LE radius
            # 3.1 mm, T 2.4.1's 3; 140 read 2.7) reaches past T 8.2.3a's
            # 250 mm below 41 deg, and with a shorter main the flap
            # brackets' fuse turned the wing inside out
            {"name": "RW flap 1", "chord": 175.0, "alpha": 25.0,
             "after": ("RW main", 8.0, 10.0),
             "span": [(-half + PLATE - 1.0, half - PLATE + 1.0)],
             "open_ends": []},
            {"name": "RW flap 2", "chord": 165.0, "alpha": 45.0,
             "after": ("RW flap 1", 8.0, 9.0),
             "span": [(-half + PLATE - 1.0, half - PLATE + 1.0)],
             "open_ends": []},
        ]
    return {
        "name": "Rear wing",
        "elements": elements,
        "ground_min": 700.0 + MARGIN + 15.0 + up,   # the main's lowest
        "endplate_y": half,
        "endplate_margin": 15.0,
        "endplate_z_min": 700.0 + MARGIN + up,
        "endplate_x": (-1e9, x_lim - fwd),
        # pylons: CFRP plates standing on the bolted rear top cross (x
        # 1587, its top z 352.3) and tabbed to the rear top (x 1715.8)
        # 13 mm behind the foot; inside T 8.2.2b's band (|y| <= 339.5).
        # At |y| 170 the main hoop brace (hoop top to the rear plane's
        # corner) ran through the pylon's front edge: at 130 it passes
        # outboard of it, 24 mm clear
        # (the pylons stay 8 mm: at REAR_PYLON the shell study refused the
        # wing, README "Mass round 2")
        "pylon_y": (130.0, 130.0 + PYLON),
        "pylon_t": PYLON, "pylon_round": PYLON_ROUND,
        "pylon_bead": False, "stay_t": REAR_STAY,
        "pylon_foot_z": 352.5,     # 0.2 over the rear top cross's top
        "pylon_fix": [(1592.0, 352.5), (1690.0, 352.5)],
        # the pylon's top edge, a rib inside the main element between its
        # skins, from x 1560 to 79 % of the chord; its rear edge up to 16
        # mm under the element's underside at x 1700 and on to there, so
        # it meets the skins ahead of the filled trailing 15 %, where the
        # shell study's skins end open, and under the flap brackets
        # (which the flaps hang on) all the way back. Straight up at x
        # 1700, 6 mm off the trailing edge once T 8.2.4 moved the wing
        # forward, its corner met their open edges, and the laminate's
        # factor read 1.97 sideways at that corner (6 mm flap brackets:
        # 5.1, and 0.75 under T 8.3.1 there; the rear edge up only to z
        # 700, the brackets lost the pylon under the flaps, and flap 2
        # moved 7.9 mm under T 8.3.1 at a factor of 0.67)
        "pylon_top": (1560.0, 1475.0 - fwd + 0.79 * 240.0),
        "pylon_knee_z": 752.0,
    }


def _min_dist(a, b):
    a, b = np.asarray(a), np.asarray(b)
    return float(np.min(np.sqrt(((a[:, None, :] - b[None, :, :]) ** 2
                                 ).sum(-1))))


def sections(wing, pts=None):
    """Place every element of `wing` in the side plane: the spline (poles,
    knots), its sampled outline, its TE corners, the inner (hollow)
    contour, and the checks on the section (fit error, LE and TE radii,
    slot gaps)."""
    pts = pts or load_s1223()
    out = {}
    for e in wing["elements"]:
        raw = open_section(pts, e["chord"], TE_THICK)
        if "after" in e:
            prev = out[e["after"][0]]
            te = prev["te"]
            top = max(te, key=lambda q: q[1])
            le = (top[0] - e["after"][1], top[1] + e["after"][2])
        else:
            le = (e["le"][0], 0.0)
        c = place(raw, le, e["alpha"])
        poles, knots, dev = fit_open(c, N_POLES)
        if "after" not in e:
            # drop the main element so its lowest point is ground_min
            _, ev = evaluate(poles, knots, 3000)
            dz = wing["ground_min"] - float(ev[:, 1].min())
            c = [(x, z + dz) for x, z in c]
            poles = poles + np.array([0.0, dz])
        _, ev = evaluate(poles, knots, 3000)
        r_min, r_apex = le_radius(poles, knots)
        te_pts = [tuple(poles[0]), tuple(poles[-1])]
        out[e["name"]] = {
            "element": e, "poles": poles, "knots": knots, "outline": ev,
            "te": te_pts, "fit_dev_mm": dev,
            "le_r_min_mm": r_min, "le_r_apex_mm": r_apex,
            "inner": inner_contour(ev, te_pts, e["chord"]),
            "bbox": [float(ev[:, 0].min()), float(ev[:, 0].max()),
                     float(ev[:, 1].min()), float(ev[:, 1].max())]}
        if "after" in e:
            out[e["name"]]["slot_gap_mm"] = _min_dist(
                ev[::4], out[e["after"][0]]["outline"][::4])
    return out


def inner_contour(outline, te, chord, keep=0.85):
    """The skin's inside: the outline offset inward by SKIN, kept over the
    front `keep` of the chord and closed by a straight web there (the
    trailing part stays solid: the two skins would meet). Returns points
    (x, z), closed implicitly."""
    P = np.asarray(outline)
    # the shoelace over the CLOSED outline (the TE's 3 mm closes it): left
    # open, the missing closing term is x_TE * 3 / 2, the size of a small
    # flap's whole area far from the origin, and flipped the rear flaps'
    # sign: their "inside" was offset outward and the hollow cut took
    # their skins away (they rendered as strips, weighed as strips)
    Q0 = np.roll(P, -1, axis=0)
    area = 0.5 * np.sum(P[:, 0] * Q0[:, 1] - Q0[:, 0] * P[:, 1])
    t = np.gradient(P, axis=0)
    t /= np.linalg.norm(t, axis=1)[:, None]
    nrm = np.stack([-t[:, 1], t[:, 0]], axis=1)   # left normal
    if area < 0:
        nrm = -nrm                                 # point inside
    Q = P + SKIN * nrm
    le = P[int(np.argmin(P[:, 0]))]
    tec = (np.array(te[0]) + np.array(te[1])) / 2.0
    ax = (tec - le) / np.linalg.norm(tec - le)
    s = (Q - le) @ ax
    k = s <= keep * np.linalg.norm(tec - le)
    idx = np.where(k)[0]
    # the kept stretch is contiguous (the open run passes the LE once)
    return [tuple(q) for q in Q[idx[0]:idx[-1] + 1:6]]


def endplate_outline(secs, margin, z_min, x_min=-1e9, x_max=1e9):
    """An endplate round every element: the hull of their outlines grown
    by `margin`, the bottom no lower than z_min, as a polygon with a
    vertical forward edge (where the bead goes)."""
    allp = np.vstack([s["outline"][::10] for s in secs.values()])
    x0 = max(allp[:, 0].min() - margin, x_min)
    x1 = min(allp[:, 0].max() + margin, x_max)
    z0 = max(allp[:, 1].min() - margin, z_min)
    z1 = allp[:, 1].max() + margin
    # front edge vertical; the top runs back up the flap stack; a chamfer
    # at the lower rear and the upper front follows the stack's slope
    hull = SH.convex_hull([tuple(q) for q in allp])
    zt_front = max(z for x, z in hull if x < x0 + margin + 60.0) + margin
    zb_rear = min(z for x, z in hull if x > x1 - margin - 60.0) - margin
    poly = [(x0, z0), (x1 - 40.0, z0), (x1, max(zb_rear, z0)), (x1, z1),
            (x0 + 60.0, z1), (x0, zt_front)]
    return poly


def simplify(poly, min_turn_deg=12.0, min_len=4.0):
    """Drop the vertices of a convex outline where it turns less than
    min_turn_deg or that sit closer than min_len to the last one kept: a
    hull of sampled curves has hundreds of nearly-collinear sides, whose
    edges a fillet cannot blend. Dropping a vertex of a convex polygon
    only shrinks it, so the plate is taken from a hull grown first."""
    pts = list(poly)
    changed = True
    while changed and len(pts) > 3:
        changed = False
        for i in range(len(pts)):
            a, b, c = pts[i - 1], pts[i], pts[(i + 1) % len(pts)]
            u = (b[0] - a[0], b[1] - a[1])
            v = (c[0] - b[0], c[1] - b[1])
            lu, lv = math.hypot(*u), math.hypot(*v)
            if lu < min_len or lv < 1e-9:
                pts.pop(i)
                changed = True
                break
            cosang = (u[0] * v[0] + u[1] * v[1]) / (lu * lv)
            if math.degrees(math.acos(max(-1.0, min(1.0, cosang)))) \
                    < min_turn_deg:
                pts.pop(i)
                changed = True
                break
    return pts


def _mid_z(sec, x):
    """The element's mid-thickness height at x (between its outline's
    upper and lower crossings)."""
    P = sec["outline"]
    zs = []
    for i in range(len(P) - 1):
        (x0, z0), (x1, z1) = P[i], P[i + 1]
        if (x0 - x) * (x1 - x) <= 0 and x0 != x1:
            zs.append(z0 + (z1 - z0) * (x - x0) / (x1 - x0))
    if len(zs) < 2:
        raise SystemExit(f"{sec['element']['name']}: x {x} is off the "
                         f"section")
    return (min(zs) + max(zs)) / 2.0


def _lower_z(sec, x):
    """The element's underside at x: the lowest outline point within 4 mm
    of x (the outline is sampled densely along the chord)."""
    zs = [z for xx, z in sec["outline"] if abs(xx - x) <= 4.0]
    return min(zs) if zs else _mid_z(sec, x)


def pylon_outline(wing, secs):
    """The pylon's side profile (x, z). Its upper edge runs inside the
    main element (fused to both skins, a rib), so no forward edge of it is
    exposed there; every exposed edge is rounded PYLON_ROUND."""
    m = secs[wing["elements"][0]["name"]]
    if wing["name"] == "Front wing":
        x_a, x_b = -790.0, -650.0
        fx, fz = wing["pylon_fix"]
        # from the main element back and up to the lower front rail's tab:
        # its top edge 5 mm under the flap at 28 deg (at fz + 33 the flap's
        # skin crossed it, and the shell study found no pylon under its
        # bolted patch), its foot round the bolt
        return [(x_a, _mid_z(m, x_a)), (x_b, _mid_z(m, x_b)),
                (-600.0, 88.0), (fx + 25.0, fz + 24.0),
                (fx + 25.0, fz - 15.0), (-620.0, 50.0)]
    zf = wing["pylon_foot_z"]
    x_a, x_b = wing["pylon_top"]
    return [(1575.0, zf), (1700.0, zf), (1700.0, wing["pylon_knee_z"]),
            (x_b, _mid_z(m, x_b)), (x_a, _mid_z(m, x_a))]


def design(pts=None, wings=None):
    """Both wings: their sections, endplates and pylons, with
    the numbers every check reads. `wings`: other wing dicts than the
    built ones (front_wing(elements), rear_wing(elements): cfd/wings.py's
    variants)."""
    pts = pts or load_s1223()
    out = {}
    for w in (wings or (front_wing(), rear_wing())):
        secs = sections(w, pts)
        ep = endplate_outline(secs, w["endplate_margin"],
                              w["endplate_z_min"], *w["endplate_x"])
        allp = []
        for sv in secs.values():
            for x, z in sv["outline"][::6]:
                for dx, dz in ((4, 0), (-4, 0), (0, 4), (0, -4)):
                    allp.append((x + dx, z + dz))
        out[w["name"]] = {"wing": w, "sections": secs, "endplate": ep,
                          "pylon": pylon_outline(w, secs),
                          "stay": simplify(SH.convex_hull(allp))}
    return out


def front_view_clear(aip_yz):
    """T 3.19.4: is any of the front wing in front view of the AIP? Each
    element's spans and its section's height (fs_aero.design) against the
    AIP's rectangle; the endplates and pylons stand outboard of the
    elements' outer ends."""
    fw = design()["Front wing"]
    (y0, y1), (z0, z1) = aip_yz
    worst = None
    for nm, sec in fw["sections"].items():
        zlo, zhi = sec["bbox"][2], sec["bbox"][3]
        for a, b in sec["element"]["span"]:
            lo, hi = min(a, b), max(a, b)
            dy = max(lo - y1, y0 - hi, 0.0)
            dz = max(zlo - z1, z0 - zhi, 0.0)
            gap = max(dy, dz)
            if worst is None or gap < worst["gap_mm"]:
                worst = {"element": nm, "span": [round(lo, 1), round(hi, 1)],
                         "gap_mm": round(gap, 1)}
    py = fw["wing"]["pylon_y"][0]
    yi = fw["wing"].get("inner_endplate_y")
    ok = worst["gap_mm"] > 0.0 and py > y1 and (yi is None or yi > y1)
    return {"clear": ok, "nearest": worst, "pylon_inner_y_mm": py,
            "inner_endplate_y_mm": yi}


# --- building it in the app ---------------------------------------------------
def plane_face_on(faces, normal, near):
    """fs_shapes.plane_face among the faces whose plane passes within
    0.5 mm of `near` (by the nearest centroid alone a small face nearby,
    the flap's inner end cap, was picked over the pylon's own face)."""
    c = [f for f in faces if f.get("kind") == "plane" and f.get("normal")
         and sum(a * b for a, b in zip(f["normal"], normal)) > 0.999
         and abs(sum(a * (b - q) for a, b, q in zip(
             f["normal"], f["centroid"], near))) < 0.5]
    return plane_face(c, normal, near)


def _ok(r, what):
    failed = r.get("regen", {}).get("failed", []) if isinstance(r, dict) \
        else []
    if (isinstance(r, dict) and r.get("error")) or failed:
        raise SystemExit(f"{what}: {failed or r}")
    return r


def _add(d, feat, what):
    return _ok(d.call("add_feature", feature=feat), what)["id"]


def _spline_sketch(d, name, y, poles, knots):
    ents = [{"type": "spline", "degree": 3,
             "poles": [[float(a), float(b)] for a, b in poles],
             "knots": [float(k) for k in knots]},
            {"type": "line", "a": [float(poles[-1][0]), float(poles[-1][1])],
             "b": [float(poles[0][0]), float(poles[0][1])]}]
    return _add(d, {"type": "Sketch", "name": name, "plane": T._plane_xz(y),
                    "entities": ents}, name)


def _edges(d, fid):
    bodies = d.call("list_elements")["bodies"]
    out = []
    for b in bodies:
        for e in b.get("edges", []):
            if e.get("made_by") == fid:
                out.append(e)
    return out


def _fillet(d, name, fid, edges, r):
    if not edges:
        raise SystemExit(f"{name}: no edges to round")
    return _add(d, {"type": "Fillet", "name": name, "radius": float(r),
                     "edges": [{"feature_id": fid, "element": e["name"]}
                               for e in edges]}, name)


def build_element(d, sec, y_lo, y_hi, tag, fem=False):
    """One element over y_lo..y_hi: extruded section, TE rounded, hollowed
    to its skin (the cut stops SKIN short of a free end so it is closed)."""
    e = sec["element"]
    nm = f"{e['name']} {tag}"
    sk = _spline_sketch(d, nm + " section", y_hi, sec["poles"], sec["knots"])
    ex = _add(d, {"type": "Extrude", "name": nm, "sketch_id": sk,
                  "distance": float(y_hi - y_lo), "mode": "new_body",
                  "end_mode": "blind"}, nm)
    if fem:
        return ex
    span = y_hi - y_lo
    te = [ed for ed in _edges(d, ex) if ed.get("entity") == 1
          and ed.get("kind") == "line" and abs(ed["length_mm"] - span) < 0.5]
    if len(te) != 2:
        raise SystemExit(f"{nm}: expected the 2 TE edges, got {te}")
    _fillet(d, nm + " TE round", ex, te, TE_ROUND)
    free_lo = y_lo in sec.get("free_ends", ())
    free_hi = y_hi in sec.get("free_ends", ())
    for free, cap in ((free_lo, "cap1"), (free_hi, "cap0")):
        if free:
            # a free end's perimeter rounded (T 2.4.1, 1 mm)
            eds = [e2 for b in d.call("list_elements")["bodies"]
                   for e2 in b.get("edges", [])
                   if any(f.startswith(f"{ex}/{cap}") for f in
                          e2.get("faces", [])) and not e2.get("smooth")]
            if not eds:
                raise SystemExit(f"{nm}: no edges round its free end")
            rr = TE_ROUND
            for _ in range(2):
                try:
                    _add(d, {"type": "Fillet", "name": nm + " end round",
                             "radius": rr,
                             "edges": [{"feature_id": e2["made_by"],
                                        "element": e2["name"]}
                                       for e2 in eds]}, nm + " end round")
                    break
                except Exception as ex_:  # noqa: BLE001 - its largest
                    # (a thick element's free end beside its 1.2 mm TE
                    # rounds takes 1.17: still over T 2.4.1's 1 mm)
                    import re
                    m = re.search(r"largest radius that fits is "
                                  r"([\d.]+) mm", str(ex_))
                    if not m or float(m.group(1)) - 0.01 < EDGE_R_OTHER:
                        raise
                    rr = float(m.group(1)) - 0.01
    inner = sec["inner"]
    ip, ik, _ = fit_open(inner, 24)
    # at a fused end the cut runs 1 mm past the end face (the plate it is
    # fused to closes it): a cut ending ON the end face left an invalid
    # face at the 0.9 mm skin's thin aft web
    c_hi = y_hi - FREE_CAP if free_hi else y_hi + 1.0
    c_lo = y_lo + FREE_CAP if free_lo else y_lo - 1.0
    sk2 = _spline_sketch(d, nm + " inside", c_hi, ip, ik)
    _add(d, {"type": "Extrude", "name": nm + " hollow", "sketch_id": sk2,
             "distance": float(c_hi - c_lo), "mode": "cut",
             "end_mode": "blind"}, nm + " hollow")
    return ex


def build_plate(d, name, poly, y_face, thick, toward, rnd, fem=False):
    """A flat plate of outline `poly` (x, z) from y_face `thick` toward -y
    (toward = -1) or +y (+1), every perimeter edge rounded `rnd`."""
    y0 = y_face if toward < 0 else y_face + thick
    poly = simplify(poly)
    sk = _add(d, {"type": "Sketch", "name": name + " outline",
                  "plane": T._plane_xz(y0), "entities": T._poly(poly)},
              name)
    ex = _add(d, {"type": "Extrude", "name": name, "sketch_id": sk,
                  "distance": float(thick), "mode": "new_body",
                  "end_mode": "blind"}, name)
    if fem:
        return ex
    eds = [ed for ed in _edges(d, ex) if not ed.get("smooth")]
    _fillet(d, name + " edges", ex, eds, rnd)
    return ex


def _dist_to_outline(p, P):
    """The distance from p (x, z) to the polyline P."""
    P = np.asarray(P, float)
    a, b = P[:-1], P[1:]
    ab = b - a
    t = np.clip(((p - a) * ab).sum(1) / np.maximum((ab * ab).sum(1),
                                                     1e-12), 0.0, 1.0)
    q = a + ab * t[:, None]
    return float(np.min(np.linalg.norm(q - p, axis=1)))


BRACKET_EDGE = 10.0   # the bracket's material round each element's hole


def bracket_outline(dw):
    """The bracket's outline: over x, from the lowest to the highest point
    of the elements' outlines grown BRACKET_EDGE (an x-monotone envelope:
    the elements and the slots between them, not the convex hull's
    corners -- 21 000 / 23 000 mm^2 against the hull's 36 000 / 48 000),
    its near-straight runs merged (10 deg, 8 mm)."""
    pts = []
    for sec in dw["sections"].values():
        for x, z in np.asarray(sec["outline"])[::2]:
            for k in range(16):
                a = 2.0 * math.pi * k / 16.0
                pts.append((x + BRACKET_EDGE * math.cos(a),
                            z + BRACKET_EDGE * math.sin(a)))
    pts = np.asarray(pts)
    n = 60
    xs = np.linspace(pts[:, 0].min() - 0.01, pts[:, 0].max() + 0.01, n + 1)
    up, lo = [], []
    for i in range(n):
        m = (pts[:, 0] >= xs[i]) & (pts[:, 0] <= xs[i + 1])
        if m.any():
            xm = float(xs[i:i + 2].mean())
            up.append((xm, float(pts[m, 1].max())))
            lo.append((xm, float(pts[m, 1].min())))
    return simplify(up + lo[::-1], min_turn_deg=10.0, min_len=8.0)


def build_bracket(d, name, dw, y_face, side, fem=False):
    """A flap bracket: the elements' hull (dw['stay']) as a STAY-thick
    plate from the pylon's outer face (y_face) outward (+side), every
    element's section a hole in it (one sketch: the hull and each
    section's spline and TE line as inner loops), its outer edges
    rounded PLATE_ROUND; the holes' edges stay sharp, so the element's
    skin bears on the whole plate thickness."""
    if fem:
        ents = T._poly(simplify(dw["stay"]))
    else:
        # the hull's corners rounded in the sketch (tangent arcs, R 20 or
        # what fits): a smooth perimeter whose two edges a 1.2 mm round
        # builds on (the hull's 30 facets left none that would)
        import fs_shapes as SH
        hull = bracket_outline(dw)
        ents = SH.rounded_entities(hull, [6.0] * len(hull))
    if not fem:
        for sec in dw["sections"].values():
            poles, knots = sec["poles"], sec["knots"]
            ents += [{"type": "spline", "degree": 3,
                      "poles": [[float(a), float(b)] for a, b in poles],
                      "knots": [float(k) for k in knots]},
                     {"type": "line",
                      "a": [float(poles[-1][0]), float(poles[-1][1])],
                      "b": [float(poles[0][0]), float(poles[0][1])]}]
    t_ = dw["wing"]["stay_t"]
    y0 = y_face + t_ if side > 0 else y_face
    sk = _add(d, {"type": "Sketch", "name": name + " outline",
                  "plane": T._plane_xz(y0), "entities": ents}, name)
    ex = _add(d, {"type": "Extrude", "name": name, "sketch_id": sk,
                  "distance": float(t_), "mode": "new_body",
                  "end_mode": "blind"}, name)
    if fem:
        return ex
    outl = [np.asarray(sec["outline"], float)
            for sec in dw["sections"].values()]
    eds = [ed for ed in _edges(d, ex) if not ed.get("smooth") and
           min(_dist_to_outline(np.array([ed["midpoint"][0],
                                          ed["midpoint"][2]]), P)
               for P in outl) > 3.0]
    # the hull's near-straight runs meet tangentially: such an edge
    # starts no blend, and the app names it; it is left out
    import re
    for _ in range(len(eds)):
        try:
            _fillet(d, name + " edges", ex, eds, PLATE_ROUND)
            break
        except Exception as e:   # noqa: BLE001 - the refusal names it
            m = re.search(r"edge '([^']+)' starts no blend", str(e))
            if not m:
                raise
            eds = [ed for ed in eds if ed["name"] != m.group(1)]
    return ex


def build_sphere(d, name, c, r):
    sk = _add(d, {"type": "Sketch", "name": name + " half disc",
                  "plane": T._plane_xz(c[1]),
                  "entities": [{"type": "arc", "center": [c[0], c[2]],
                                "radius": float(r), "start_angle_deg": -90.0,
                                "end_angle_deg": 90.0},
                               {"type": "line", "a": [c[0], c[2] + r],
                                "b": [c[0], c[2] - r]}]}, name)
    return _add(d, {"type": "Revolve", "name": name, "sketch_id": sk,
                    "axis": {"kind": "custom", "origin": list(map(float, c)),
                             "direction": [0.0, 0.0, 1.0]},
                    "angle_deg": 360.0, "mode": "new_body"}, name)


def build_bead(d, name, a, b):
    """A round bead along a forward-facing plate edge, R = BEAD_D / 2,
    spherical ends: T 2.4.1's 3 mm on an edge a 3 mm plate cannot round."""
    cv = _add(d, {"type": "Curve3D", "name": name + " line",
                  "kind": "bent_path", "radius": 10.0,
                  "points": [list(map(float, a)), list(map(float, b))]}, name)
    p = _add(d, {"type": "Pipe", "name": name, "path_id": cv,
                 "outer_diameter": BEAD_D, "wall_thickness": 0.0,
                 "mode": "new_body"}, name)
    s1 = build_sphere(d, name + " end 1", a, BEAD_D / 2.0)
    s2 = build_sphere(d, name + " end 2", b, BEAD_D / 2.0)
    return [p, s1, s2]


def build_wing(d, dw, log=print, fem=False):
    """The wing as ONE CFRP body in the active part: every element,
    endplate, bead and pylon fused (a part study meshes one body as
    one structure). Returns the feature ids and where things are."""
    w, secs = dw["wing"], dw["sections"]
    half = w["endplate_y"]
    ids = {"elements": [], "plates": [], "beads": [], "pylons": []}
    for e in w["elements"]:
        sec = secs[e["name"]]
        for k, (a, b) in enumerate(e["span"]):
            # a split flap's inner end is free (cantilevered from the
            # endplate): closed by a FREE_CAP end wall, its edge rounded
            sec["free_ends"] = (min((a, b), key=abs),) \
                if len(e["span"]) > 1 and not w.get("inner_endplate_y") \
                else ()
            ids["elements"].append(build_element(d, sec, a, b, f"{k}",
                                                 fem))
    ep = dw["endplate"]
    x0 = min(x for x, _ in ep)
    front = sorted([q for q in ep if abs(q[0] - x0) < 1e-6],
                   key=lambda q: q[1])
    for side in (1.0, -1.0):
        tag = "L" if side > 0 else "R"
        yf = side * half
        ids["plates"].append(build_plate(d, f"{w['name']} endplate {tag}",
                                         ep, yf, PLATE, -side, PLATE_ROUND,
                                         fem))
        ym = yf - side * PLATE / 2.0
        if not fem:
            ids["beads"] += build_bead(d, f"{w['name']} endplate bead "
                                       f"{tag}", (x0, ym, front[0][1]),
                                       (x0, ym, front[-1][1]))
        yi = w.get("inner_endplate_y")
        if yi:
            # the inner endplate: the elements' inner ends closed by a
            # plate of the same outline (a split wing's free ends shed the
            # pressure round them: the CFD's)
            ids["plates"].append(build_plate(
                d, f"{w['name']} inner endplate {tag}", ep, side * yi,
                PLATE, side, PLATE_ROUND, fem))
            if not fem:
                ymi = side * (yi + PLATE / 2.0)
                ids["beads"] += build_bead(
                    d, f"{w['name']} inner endplate bead {tag}",
                    (x0, ymi, front[0][1]), (x0, ymi, front[-1][1]))
        y0, y1 = w["pylon_y"]
        yface = side * y1             # the outer face; toward the centre
        ids["pylons"].append(build_plate(d, f"{w['name']} pylon {tag}",
                                         dw["pylon"], yface, w["pylon_t"],
                                         -side, w["pylon_round"], fem))
        if w["pylon_bead"] and not fem:
            # the forward edge (the outline's last point to its first:
            # from the main element's underside down to the foot), its
            # lower end a bead's radius over the foot (the rear top
            # cross is under it), its upper end in the element's skin
            (xa, za0), (xf, zf0) = dw["pylon"][-1], dw["pylon"][0]

            # (its axis 1.5 mm inside the edge: the bead then meets the
            # plate's faces 4 mm in, past the edge's rounds, which on the
            # edge line itself left the fuse an invalid solid)
            ex, ez = xa - xf, za0 - zf0
            el = math.hypot(ex, ez)
            nx, nz = ez / el, -ex / el
            if nx < 0:
                nx, nz = -nx, -nz

            def x_at(z):
                return xf + (xa - xf) * (z - zf0) / (za0 - zf0) + 1.5 * nx
            # (its top end 1 mm under the main element's skin: a sphere
            # through the 0.9 mm skin into the hollow made the fuse an
            # unorientable solid; the 4 mm of edge left over is under the
            # wing, its 1.2 mm rounds)
            zt = _lower_z(secs[w["elements"][0]["name"]], xa) \
                - BEAD_D / 2.0 - 1.0
            zb = zf0 + BEAD_D / 2.0 + 0.2
            ymp = yface - side * w["pylon_t"] / 2.0
            pb = build_bead(d, f"{w['name']} pylon bead {tag}",
                            (x_at(zb), ymp, zb + 1.5 * nz),
                            (x_at(zt), ymp, zt + 1.5 * nz))
            # one body first (its pipe and its two ends), then onto the
            # pylon: an end alone fused into the plate lost material
            bead = pb[0]
            for k_, end in enumerate(pb[1:]):
                bead = _add(d, {"type": "Boolean", "name": f"{w['name']} "
                                f"pylon bead {tag} end {k_ + 1} on",
                                "target_id": bead, "tool_id": end,
                                "op": "union"}, f"{w['name']}: pylon bead")
            ids.setdefault("pylon_beads", []).append(bead)
        if fem:
            # the FEM model's bracket: a plain plate fused through the
            # solid elements
            ids.setdefault("stays", []).append(build_bracket(
                d, f"{w['name']} stay {tag}", dw, side * y1, side, fem))
    elems = list(ids["elements"])
    target = elems[0]
    if fem:
        # everything one body: the main, the pylons and stays through it,
        # then the flaps the stays carry, then the endplates
        order = ids["pylons"] + ids["stays"] + elems[1:] + ids["plates"]
    else:
        # the stays stay separate bodies (bonded in the real part): fused,
        # a plate across the hollow elements' solid trailing parts leaves
        # the kernel's union invalid (friction file)
        # (a pylon's bead after its pylon: alone it touched the wing only
        # inside the main element's skin, and that union lost material)
        order = elems[1:] + ids["plates"] + ids["beads"] + ids["pylons"] \
            + ids.get("pylon_beads", [])
    for tool in order:
        # the fused body is the Boolean's from then on
        target = _add(d, {"type": "Boolean", "name": f"fuse {tool}",
                          "target_id": target, "tool_id": tool,
                          "op": "union"}, f"{w['name']}: fuse {tool}")
    ids["body"] = target
    if not fem:
        # the flap brackets against the pylons' outer faces, the elements'
        # sections cut out of them (they pass through, bonded), fused to
        # the wing last: one laid-up structure, as the shell study models
        # it (a solid tied to the shell needs a support of its own)
        y1 = w["pylon_y"][1]
        for side in (1.0, -1.0):
            tag = "L" if side > 0 else "R"
            b_ = build_bracket(d, f"{w['name']} stay {tag}", dw, side * y1,
                               side, fem)
            ids.setdefault("stays", []).append(b_)
            target = _add(d, {"type": "Boolean", "name": f"fuse {b_}",
                              "target_id": target, "tool_id": b_,
                              "op": "union"}, f"{w['name']}: fuse {b_}")
        ids["body"] = target
    return ids


# --- the T 8.3 load cases --------------------------------------------------
T831_R = math.sqrt(T831_AREA_CM2 * 100.0 / math.pi) + 1.5   # 86.1 mm: a
#                     patch of >= 225 cm^2 on a near-flat skin (the region
#                     takes the facets whose centroids lie within it)
POINT_R = 6.0         # T 8.3.2's "point": the facets within 6 mm


def upper_point(sec, frac=0.5):
    """A point on the element's upper (pressure) surface at `frac` of its
    chord, in the side plane."""
    P = sec["outline"]
    x0, x1 = sec["bbox"][0], sec["bbox"][1]
    x = x0 + frac * (x1 - x0)
    zs = []
    for i in range(len(P) - 1):
        (a, za), (b, zb) = P[i], P[i + 1]
        if (a - x) * (b - x) <= 0 and a != b:
            zs.append(za + (zb - za) * (x - a) / (b - a))
    return (x, max(zs))


def find_faces(d):
    b = d.call("list_elements")["bodies"]
    if len(b) != 1:
        raise SystemExit(f"expected one fused body, got {len(b)}")
    return b[0]["faces"]


def skin_face(faces, eid, up=True, near_y=None):
    """The outer skin of the element extruded by feature `eid` (the face
    swept from its spline, possibly split into upper and lower by the
    fillets, and along the span where the pylons and brackets are fused
    through it): the biggest such face, the upward-facing one if split;
    with `near_y`, the piece whose centroid is nearest that span
    station."""
    pre = f"{eid}/cap0;U0,{eid}/cap1;U0,{eid}/g1;U0"
    c = [f for f in faces if f["name"].startswith(pre)
         and f["area_mm2"] > 5000.0]
    if not c:
        raise SystemExit(f"no skin face for element {eid}")
    if len(c) > 1:
        c = [f for f in c if (f.get("normal", [0, 0, 1])[2] > 0) == up] or c
    if near_y is not None:
        return min(c, key=lambda f: abs(f["centroid"][1] - near_y))["name"]
    return max(c, key=lambda f: f["area_mm2"])["name"]


def load_cases(dw, ids, faces, te_frac=0.97, point_r=None):
    """Every T 8.3 case for one wing: (case name, rule, load dict, the
    deflection limit). 200 N downward (the load-carrying direction) over
    a 225 cm^2 patch at mid-span of each element that can be loaded so
    (T 8.3.1), and 50 N at the points that move most, laterally and
    downward (T 8.3.2)."""
    w, secs = dw["wing"], dw["sections"]
    out = []
    eid = {}
    k = 0
    for e in w["elements"]:
        for j, _ in enumerate(e["span"]):
            eid[(e["name"], j)] = ids["elements"][k]
            k += 1
    # T 8.3.1 on the first element (the one the pylons carry) and the last
    # (the one furthest from them); a middle element sits between the two
    for e in [w["elements"][0], w["elements"][-1]]:
        sec = secs[e["name"]]
        a, b = e["span"][0]
        ym = (a + b) / 2.0
        x, z = upper_point(sec, 0.5)
        out.append((f"T 8.3.1 200 N on {e['name']} mid-span", "T 8.3.1", {
            "type": "force", "face": skin_face(faces, eid[(e["name"], 0)],
                                               near_y=ym),
            "magnitude": T831_N, "direction": [0.0, 0.0, -1.0],
            "region": {"center_mm": [x, ym, z], "radius_mm": T831_R}},
            T831_MAX_MM))
    last = w["elements"][-1]
    sec = secs[last["name"]]
    a, b = last["span"][0]
    yt = (a + b) / 2.0                     # mid-span: the most compliant
    x, z = upper_point(sec, te_frac)
    pr = point_r or POINT_R
    out.append((f"T 8.3.2 50 N down at {last['name']} TE", "T 8.3.2", {
        "type": "force", "face": skin_face(faces, eid[(last["name"], 0)],
                                           near_y=yt),
        "magnitude": T832_N, "direction": [0.0, 0.0, -1.0],
        "region": {"center_mm": [x, yt, z], "radius_mm": pr}},
        T832_MAX_MM))
    ep = dw["endplate"]
    xr = max(q[0] for q in ep)
    zt = max(q[1] for q in ep)
    half = w["endplate_y"]
    # (6 mm under the top edge, 30 ahead of the rear: 20 under it the
    # patch reached the last flap's end, which is fused into the plate,
    # and the shell study found no plate there)
    corner = [xr - 30.0, half, zt - 6.0]
    out.append(("T 8.3.2 50 N inboard at the endplate's top rear corner",
                "T 8.3.2", {"type": "force",
                            "face": plane_face_on(faces, [0.0, 1.0, 0.0],
                                                  corner),
                            "magnitude": T832_N,
                            "direction": [0.0, -1.0, 0.0],
                            "region": {"center_mm": corner,
                                       "radius_mm": pr}},
                T832_MAX_MM))
    return out


def supports(dw, faces):
    """Where the wing is held: the pylon feet's bolted patches (fixed:
    the GPU solver declines Pin supports)."""
    w = dw["wing"]
    out = []
    for side in (1.0, -1.0):
        y0, y1 = w["pylon_y"]
        if w["name"] == "Front wing":
            fx, fz = w["pylon_fix"]
            yi = side * y0               # the inner face, on the rail's tab
            p = [fx, yi, fz]
            out.append({"type": "fixed",
                        "face": plane_face_on(faces, [0.0, -side, 0.0], p),
                        "region": {"center_mm": p, "radius_mm": 12.0}})
        else:
            for fx, fz in w["pylon_fix"]:
                p = [fx, side * (y0 + y1) / 2.0, fz]
                out.append({"type": "fixed",
                            "face": plane_face(faces, [0.0, 0.0, -1.0], p),
                            "region": {"center_mm": p, "radius_mm": 12.0}})
    return out


# --- the FEM model -------------------------------------------------------------
def _second_moment(poly):
    """Area, centroid z and the second moment about the centroidal axis
    along the span (the axis a downward load bends the element about), of
    a closed polygon in (x, z)."""
    a = cz = izz = 0.0
    n = len(poly)
    for i in range(n):
        x0, z0 = poly[i]
        x1, z1 = poly[(i + 1) % n]
        c = x0 * z1 - x1 * z0
        a += c
        cz += (z0 + z1) * c
        izz += (z0 * z0 + z0 * z1 + z1 * z1) * c
    a /= 2.0
    cz /= 6.0 * a
    izz /= 12.0
    return abs(a), cz, abs(izz) - abs(a) * cz * cz


def equivalent_modulus(D, e_skin_gpa=None, wing=None):
    """The FEM model's material: the elements solid, their modulus scaled
    so each solid section has the bending stiffness (E I about the span
    axis) of its 1.2 mm skin. One part study takes one material, so the
    SMALLEST ratio over every element is used: the stiffer elements, the
    endplates and the pylons are then softer than built, and the
    deflections it reports are upper bounds. Stresses from it mean
    nothing (it is not the skin's stress): only deflection is read.

    Why: a 1.2 mm skin meshed with tets needs elements of its thickness
    over ~1.3 m^2: millions of tets (a 10 mm study of the hollow front
    wing passed 8 GB before it finished meshing and was stopped). The app
    has no shell elements (friction file)."""
    e = e_skin_gpa or CFRP_QI["young_gpa"]
    rows = []
    for wn, dw in D.items():
        if wing and wn != wing:
            continue
        for sn, s in dw["sections"].items():
            outer = [tuple(q) for q in s["outline"][::3]]
            _, _, i_o = _second_moment(outer)
            _, _, i_i = _second_moment(s["inner"])
            # the inner contour's centroid differs slightly from the
            # outer's; the parallel-axis term is small for a thin skin and
            # ignored (it would raise the hollow I a little: conservative)
            rows.append({"wing": wn, "element": sn,
                         "i_solid_mm4": round(i_o),
                         "i_skin_mm4": round(i_o - i_i),
                         "ratio": (i_o - i_i) / i_o})
    rmin = min(r["ratio"] for r in rows)
    mat = dict(CFRP_QI, young_gpa=round(float(e * rmin), 3))
    for r in rows:
        r["ratio"] = round(float(r["ratio"]), 4)
    return mat, rows
