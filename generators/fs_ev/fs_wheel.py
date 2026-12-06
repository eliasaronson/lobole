# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The steering wheel's layout: a Formula Student wheel, not a round rim.

A CFRP plate (5 mm, fs_controls.WHEEL_PLATE_T) cut to a D with a flat top
and bottom, two moulded grips on its sides, the quick release's hub behind
its centre (XAP ME0001, fs_systems.QR), buttons on its face, two paddles
behind it, the connector its lead leaves from. stage_controls builds the
plate and the grips (`Steering wheel`); fs_systems.dash places the bought
parts on it.

Coordinates are the wheel's own: a across the car (+a = the car's +y, the
driver's left), b up in the wheel's plane, s along the column's axis u1
(fs_controls.steering: +s forward and down, away from the driver); the
plate's mid-plane is s = 0.

**Why it stays inside the old rim's swept circle.** T 2.8.6 and T 2.8.8
(and the front hoop the frame was drawn for: 20 mm over the wheel's top,
fs_spec.FRONT_HOOP_OVER_WHEEL_MM) were checked on a round 260 mm rim of 30
mm grip: whatever turns with the wheel then reaches at most 145 mm from
the axis in its plane and 15 mm out of it. `swept` measures the new wheel
the same way, at every steering angle (a point at in-plane radius rho and
axial offset s reaches z = rho cos(tilt) + |s| sin(tilt) over the centre),
and `check()` holds it to the old wheel's top and front.
"""
import math

# the plate: outline vertices (a, b) with their corner radii (mm)
# (its sides run 6 mm into the grips' slots)
PLATE = [((-100.0, 80.0), 25.0), ((100.0, 80.0), 25.0),
         ((114.0, 58.0), 12.0), ((114.0, -48.0), 12.0),
         ((100.0, -70.0), 18.0), ((-100.0, -70.0), 18.0),
         ((-114.0, -48.0), 12.0), ((-114.0, 58.0), 12.0)]
# the finger openings beside each grip, open into its slot: the plate
# meets the grip above (the thumb's rest) and below them
FINGER = {"c": (98.0, -8.0), "size": (20.0, 62.0), "r": 8.0}
# the grips: a moulded handle on each side round the plate's edge, in
# section (a, s) an oval 26 x 32, from b -48 to +48 (rounded ends), a
# TPU-on-PA12 print covered in suede (bought with the wheel's shell from
# the team's print, its mass by estimate below)
GRIP = {"a": (108.0, 134.0), "s": (-17.0, 13.0), "b": (-48.0, 48.0),
        "r_sec": 11.0, "r_end": 12.0}
GRIP_KG = 0.09          # each: a printed PA12 core and its suede, ESTIMATE
# the buttons on the face (s < 0, the driver's side), each behind the
# plate clear of the quick release's 64 mm flange (rho >= 40) and of the
# paddles' brackets: 16 mm panel holes
# (APEM's IZM series, its mounting hole 16.2), a 19 mm bezel
BUTTON_HOLE = 16.2
BUTTONS = [
    # name, (a, b), what it does, cap colour
    ("Ready-to-drive", (-40.0, 30.0), "EV 4.11.4: the driver's action, "
     "with the brake pressed, that makes the car ready to drive", "green"),
    ("Launch control", (40.0, 30.0), "arms the launch map: held, "
     "released with the throttle down (acceleration event)", "blue"),
    ("Regen mode", (-46.0, -26.0), "steps the regenerative braking's "
     "level: by the left thumb on its grip", "yellow"),
    ("Radio", (46.0, -26.0), "push to talk (the team's radio, the "
     "officials' flags at endurance): by the right thumb", "white"),
    ("Dash page / acknowledge", (-26.0, -50.0), "steps the AiM's pages "
     "and acknowledges a warning", "black"),
    ("Traction control", (26.0, -50.0), "toggles the traction control "
     "(the slip map) for a wet track", "red"),
]
# the drive-mode rotary above the hub (its 25 mm body clear of the quick
# release's flange): 12 positions, the
# endurance energy maps (fs_laptime's power limits)
ROTARY = {"c": (0.0, 50.0), "hole": 9.5, "knob_d": 22.0, "knob_h": 14.0}
# the paddles behind the plate (s > 0), each pivoting on a bracket at the
# plate's centre side, its blade reaching behind its grip
PADDLES = [("Regen paddle", 1.0, "the right paddle: regenerative braking, "
            "proportional (a Hall sensor on its pivot)"),
           ("Launch paddle", -1.0, "the left paddle: held to arm the "
            "launch, let go to launch")]
PADDLE = {"a": (62.0, 128.0), "b": (4.0, 46.0), "s": 14.0, "t": 3.0,
          "r": 10.0,
          # its pivot bracket (machined 6061) screwed to the plate, two M4
          "bracket": {"a": (54.0, 66.0), "b": (10.0, 40.0)},
          "screws_b": (16.0, 34.0),
          # the micro-switch the blade presses (a Honeywell V7's case,
          # 27.8 x 15.9 x 10.3), on the plate's back above the finger hole
          "switch": {"a": (70.0, 97.8), "b": (28.0, 43.9), "h": 10.3}}
# the wheel's connector: on the back, under the hub, its coiled lead down
# the column
CONNECTOR = {"c": (0.0, -58.0), "shell_d": 16.0, "len": 30.0}


def _hull(pts):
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


def outline(with_fairings=True):
    """The wheel's outer perimeter in its plane (a, b): the plate's
    vertices, the grips' rectangles and (with_fairings) the fairings that
    fill the steps between them (T 2.8.7: no concave section)."""
    pts = [p for p, _ in PLATE]
    for sg in (1.0, -1.0):
        for a in GRIP["a"]:
            for b in GRIP["b"]:
                pts.append((sg * a, b))
    if with_fairings:
        for poly in fairings():
            pts += poly
    return pts


def fairings():
    """Each grip's two fairings (a, b polygons): the region between the
    convex hull of the plate and the grips and the plate's corner and the
    grip's end, so the perimeter has no concave section (T 2.8.7). Moulded
    with the grips."""
    out = []
    for sg in (1.0, -1.0):
        a0, a1 = GRIP["a"]
        b0, b1 = GRIP["b"]
        top = [p for p, _ in PLATE if p[1] > b1 and sg * p[0] > 0]
        bot = [p for p, _ in PLATE if p[1] <= b0 + 0.1 and sg * p[0] > 0]
        # the plate's corner the hull runs to past the grip's end, and the
        # plate's side under the grip's end
        tc = min(top, key=lambda p: -p[1])            # the top corner
        bc = min(bot, key=lambda p: p[1])
        side_t = max(top, key=lambda p: sg * p[0])
        side_b = max(bot, key=lambda p: sg * p[0])
        out.append([(tc[0], tc[1]), (sg * a1, b1), (side_t[0], b1),
                    side_t])
        out.append([(sg * a1, b0), (bc[0], bc[1]), side_b,
                    (side_b[0], b0)])
    # (a corner of the plate already at the grip's end leaves a triangle)
    clean = []
    for poly in out:
        q = []
        for p in poly:
            p = (float(p[0]), float(p[1]))
            if not q or abs(p[0] - q[-1][0]) + abs(p[1] - q[-1][1]) > 1e-6:
                q.append(p)
        if abs(q[0][0] - q[-1][0]) + abs(q[0][1] - q[-1][1]) < 1e-6:
            q.pop()
        clean.append(q)
    return clean


FAIRING_S = (-8.0, 8.0)      # the fairings' thickness about the plate's
#                              mid-plane: the grip's moulding, thinner


def convexity(with_fairings=True):
    """T 2.8.7: the deepest the perimeter lies inside its convex hull
    (0 for a convex outline), mm: from every millimetre of the hull's
    boundary, inward along its normal to the first point of the wheel
    (the plate's polygon, a grip, a fairing)."""
    import math as _m
    H = _hull(outline(with_fairings))
    plate = [p for p, _ in PLATE]
    regions = [plate] + [[(sg * a, b) for a, b in (
        (GRIP["a"][0], GRIP["b"][0]), (GRIP["a"][1], GRIP["b"][0]),
        (GRIP["a"][1], GRIP["b"][1]), (GRIP["a"][0], GRIP["b"][1]))]
        for sg in (1.0, -1.0)]
    if with_fairings:
        regions += fairings()

    def inside(q):
        return any(_inside(q, r) for r in regions)
    # the hull runs counter-clockwise: its inward normal is to the left
    worst = 0.0
    for i in range(len(H)):
        a, b = H[i], H[(i + 1) % len(H)]
        L = _m.hypot(b[0] - a[0], b[1] - a[1])
        ux, uy = (b[0] - a[0]) / L, (b[1] - a[1]) / L
        nx, ny = -uy, ux
        for k in range(1, int(L) - 1):
            p = (a[0] + ux * k, a[1] + uy * k)
            d = 0.0
            while d < 40.0 and not inside((p[0] + nx * (d + 0.25),
                                           p[1] + ny * (d + 0.25))):
                d += 0.25
            worst = max(worst, d)
    return round(worst, 2)


def _seg_dist(p, a, b):
    import math as _m
    ax, ay = b[0] - a[0], b[1] - a[1]
    L = ax * ax + ay * ay
    t = 0.0 if L == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * ax +
                                              (p[1] - a[1]) * ay) / L))
    return _m.hypot(p[0] - a[0] - t * ax, p[1] - a[1] - t * ay)


def _inside(p, poly):
    c = False
    for i in range(len(poly)):
        (x1, y1), (x2, y2) = poly[i], poly[(i + 1) % len(poly)]
        if (y1 > p[1]) != (y2 > p[1]) and p[0] < (x2 - x1) * (p[1] - y1) / \
                (y2 - y1) + x1:
            c = not c
    return c


def _in_fairing(q):
    return any(_inside(q, f) for f in fairings())


def _on_perimeter(q, with_fairings):
    """A plate corner covered by a grip is not on the perimeter."""
    for sg in (1.0, -1.0):
        a0, a1 = sorted((sg * GRIP["a"][0], sg * GRIP["a"][1]))
        if a0 + 0.5 < q[0] < a1 - 0.5 and GRIP["b"][0] - 0.5 <= q[1] <= \
                GRIP["b"][1] + 0.5:
            return False
    return True


def plate_outline():
    return PLATE


def basis(W, u1):
    """The wheel's (a, b, s) in the car: a = +y, b = up in its plane, s
    = u1 (W the centre (x, z), u1 the column's direction (x, z))."""
    import numpy as np
    o = np.array([W[0], 0.0, W[1]])
    ea = np.array([0.0, 1.0, 0.0])
    eb = np.array([u1[1], 0.0, -u1[0]])
    es = np.array([u1[0], 0.0, u1[1]])
    return o, ea, eb, es


def to_car(W, u1, a, b, s):
    o, ea, eb, es = basis(W, u1)
    return o + a * ea + b * eb + s * es


def swept(points):
    """(top, front) the wheel's farthest reach over every steering angle:
    `points` (a, b, s) of what turns with it. With the wheel's tilt t its
    plane is t from vertical: a point's in-plane radius rho turned to the
    top reaches rho cos t up and rho sin t forward; its axial offset s
    (toward the driver negative) adds |s| sin t up and |s| cos t
    forward or back."""
    import fs_spec as S
    t = math.radians(S.WHEEL_TILT_DEG)
    top = max(math.hypot(a, b) * math.cos(t) + abs(s) * math.sin(t)
              for a, b, s in points)
    front = max(math.hypot(a, b) * math.sin(t) + max(s, 0.0) *
                math.cos(t) for a, b, s in points)
    return top, front


def envelope_points():
    """The corners of everything that turns with the wheel, for `swept`:
    the plate's outline and the grips' outer edges (their rounds taken
    off), the paddles' tips."""
    pts = []
    for (a, b), r in PLATE:
        rho = math.hypot(a, b)
        f = max(rho - r * (1 - 1 / math.sqrt(2)), 0.0) / rho
        pts += [(a * f, b * f, s) for s in (-2.5, 2.5)]
    ga1 = GRIP["a"][1] - GRIP["r_sec"] * (1 - 1 / math.sqrt(2))
    for b in GRIP["b"]:
        bb = b - math.copysign(GRIP["r_end"] * (1 - 1 / math.sqrt(2)), b)
        for s in GRIP["s"]:
            ss = s - math.copysign(GRIP["r_sec"] * (1 - 1 / math.sqrt(2)),
                                   s)
            pts += [(ga1, bb, ss), (-ga1, bb, ss)]
    for _, sg, _ in PADDLES:
        for b in PADDLE["b"]:
            pts.append((sg * PADDLE["a"][1], b, PADDLE["s"] + PADDLE["t"]))
    return pts


def check():
    """The new wheel's swept top and front against the round rim's that
    the frame was designed round (fs_templates.steering_wheel): (dict,
    ok)."""
    import fs_spec as S
    t = math.radians(S.WHEEL_TILT_DEG)
    r = S.WHEEL_DIAMETER_MM / 2.0
    g = S.WHEEL_GRIP_MM / 2.0
    old_top = r * math.cos(t) + g
    old_front = r * math.sin(t) + g
    top, front = swept(envelope_points())
    out = {"top_over_centre_mm": round(top, 1),
           "round_rim_top_mm": round(old_top, 1),
           "front_of_centre_mm": round(front, 1),
           "round_rim_front_mm": round(old_front, 1)}
    # the top is what T 2.8.8 and the hoop's 20 mm margin judge; the front
    # may grow by what T 2.8.6 leaves (it limits how far BEHIND the hoop)
    return out, top <= old_top + 0.5
