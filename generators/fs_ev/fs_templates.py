# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The rulebook's templates, placed in the car: Percy (T 4.3), the cockpit
opening template (T 4.1), the internal cross-section template (T 4.2), the
tire keep-out zones (T 2.1.3) and the aero box (T 8.2).

The functions here are geometry and nothing else: they take the spec (and,
where a template's place depends on the frame, the frame's layout) and say
where each template IS. `build(d, layout)` makes them parts in the app, so
the clearance and contact requirements in stage_frame.py measure the real
frame against them.

Coordinates are fs_spec's: x rearward from the front axle, y to the
driver's left, z up from the road; mm.
"""
import math

import fs_spec as S

# --- Percy, T 4.3 ---------------------------------------------------------
PERCY_SMALL_D = 200.0   # T 4.3.2: hip and shoulder circles
PERCY_HEAD_D = 300.0    # T 4.3.2: head with helmet
PERCY_BACK = 490.0      # T 4.3.3: hip centre to shoulder centre
PERCY_NECK = 280.0      # T 4.3.3: shoulder centre to head centre (drawn
#                         vertical in Fig. 13, which is how it is placed)
HIP_TO_PEDAL_MIN = 915.0  # T 4.3.4
HELMET_LINE_MIN = 50.0    # T 4.3.1

# The floor tubes' top: the lowest inside chassis point (T 3.15.1); the seat
# shell sits on it.
TUBE_R = S.TUBE["impact"][0] / 2.0
LOWEST_INSIDE_Z = S.FRAME_FLOOR_Z + TUBE_R


def percy():
    """Percy placed per T 4.3.4: the hip circle on the seat bottom, the
    shoulder circle on the seat back, the pedals frontmost, the hip centre
    915 mm (+ the spec's margin) from the rearmost pedal face.

    Returns the circle centres (x, z) in the car's centre plane and the
    numbers they came from."""
    pedal = (S.PEDAL_FACE_X, S.PEDAL_FACE_Z)
    # Seat bottom: on the floor tubes' top plus the shell (T 4.6.1 holds by
    # construction: the seat is not below the lowest SIS member's top face).
    seat_z = LOWEST_INSIDE_Z + S.SEAT_SHELL_MM
    hip_z = seat_z + PERCY_SMALL_D / 2.0
    reach = HIP_TO_PEDAL_MIN + S.HIP_TO_PEDAL_MARGIN_MM
    dz = hip_z - pedal[1]
    hip_x = pedal[0] + math.sqrt(reach ** 2 - dz ** 2)
    a = math.radians(S.SEAT_BACK_DEG)
    shoulder = (hip_x + PERCY_BACK * math.sin(a),
                hip_z + PERCY_BACK * math.cos(a))
    head = (shoulder[0], shoulder[1] + PERCY_NECK)
    return {"hip": (hip_x, hip_z), "shoulder": shoulder, "head": head,
            "pedal_face": pedal, "seat_bottom_z": seat_z,
            "hip_to_pedal_mm": math.dist((hip_x, hip_z), pedal),
            "seat_back_deg": S.SEAT_BACK_DEG,
            "r_small": PERCY_SMALL_D / 2.0, "r_head": PERCY_HEAD_D / 2.0}


def head_restraint(p):
    """The head restraint's padding face, 25 mm behind the helmet (T 4.3.4),
    and the front face of its SUPPORT (the plate behind the 40 mm pad), which
    is where T 8.2.1's rear aero zone starts."""
    pad_face = p["head"][0] + p["r_head"] + 25.0
    return {"pad_face_x": pad_face, "support_face_x": pad_face + 40.0,
            "z": p["head"][1]}


def steering_wheel(p):
    """Where the wheel sits (fs_controls.py designs it): its centre, its top
    and its forward-most surface (the tilt puts the rim's bottom forward)."""
    cx = p["shoulder"][0] - S.WHEEL_REACH_MM[0]
    cz = p["shoulder"][1] + S.WHEEL_REACH_MM[1]
    r = S.WHEEL_DIAMETER_MM / 2.0
    t = math.radians(S.WHEEL_TILT_DEG)
    g = S.WHEEL_GRIP_MM / 2.0
    return {"centre": (cx, cz), "top_z": cz + r * math.cos(t) + g,
            "front_x": cx - r * math.sin(t) - g}


def line_distance(c, a, b, infinite=False):
    """Distance from point c to the line (segment unless `infinite`) a-b, 2D."""
    ax, az = a
    bx, bz = b
    dx, dz = bx - ax, bz - az
    ll = dx * dx + dz * dz
    t = ((c[0] - ax) * dx + (c[1] - az) * dz) / ll
    if not infinite:
        t = max(0.0, min(1.0, t))
    return math.dist(c, (ax + t * dx, az + t * dz))


def helmet_clearance(p, mh_top, fh_top, brace_low):
    """T 4.3.1: the helmet's clearance to the main hoop top - front hoop top
    line, and to the main hoop top - brace lower end line (rearward bracing,
    the line extended forward over the helmet as Fig. 12 draws it). Points
    are (x, z) of the hoops' TOP SURFACES and the brace's lower end."""
    r = p["r_head"]
    return {"front": line_distance(p["head"], mh_top, fh_top) - r,
            "brace": line_distance(p["head"], mh_top, brace_low,
                                   infinite=True) - r}


# --- the cockpit templates, T 4.1 and T 4.2 (Fig. 11) -----------------------
# Opening (plan view, front to the left in Fig. 11): 600 long, the front edge
# 400 wide, widening to 550 at 500 mm (apexes 75 mm out from the front
# corners), then 100 x 100 chamfers to a 350 wide rear edge.
def opening_template(x_front):
    """The opening template's outline in plan, (x, y), its front edge at
    x_front. It moves fore and aft; the frame says where it fits."""
    half = [(x_front, 200.0), (x_front + 500.0, 275.0),
            (x_front + 600.0, 175.0)]
    return half + [(x, -y) for (x, y) in reversed(half)]


# Cross section (Fig. 11 right): 350 x 350, corners chamfered 50 x 50,
# semicircular notches R50 at the top and bottom centre; max 7 mm thick.
XS_SIZE = 350.0
XS_CHAMFER = 50.0
XS_NOTCH_R = 50.0


def cross_section_outline(z_bottom, segments=8):
    """The cross-section template's outline in (y, z), its bottom at
    z_bottom; the notches approximated by `segments` chords each (the app
    gets true arcs, this is for the 2D checks)."""
    h, c, rn = XS_SIZE / 2.0, XS_CHAMFER, XS_NOTCH_R
    zb, zt = z_bottom, z_bottom + XS_SIZE
    pts = [(-h + c, zb), (-rn, zb)]
    for k in range(1, segments):
        a = math.pi - math.pi * k / segments
        pts.append((rn * math.cos(a), zb + rn * math.sin(a)))
    pts += [(rn, zb), (h - c, zb), (h, zb + c), (h, zt - c), (h - c, zt),
            (rn, zt)]
    for k in range(1, segments):
        a = -math.pi * k / segments
        pts.append((rn * math.cos(a), zt + rn * math.sin(a)))
    pts += [(-rn, zt), (-h + c, zt), (-h, zt - c), (-h, zb + c)]
    return pts


def cross_section_x_end():
    """T 4.2.1: the template travels to 100 mm behind the rearmost pedal's
    face (pedals frontmost); its front face stops there."""
    return S.PEDAL_FACE_X + 100.0


# --- tires: T 2.1.3 keep-out, T 8.2 aero box ---------------------------------
def wheels():
    """The four wheels: centre (x, y, z) at static ride height, nominal OD."""
    r = S.TIRE_LOADED_R_MM
    out = []
    for name, x, track in (("FL", 0.0, S.TRACK_F_MM),
                           ("RL", S.WHEELBASE_MM, S.TRACK_R_MM)):
        for side in (1.0, -1.0):
            nm = name if side > 0 else name[0] + "R"
            out.append({"name": nm, "centre": (x, side * track / 2.0, r),
                        "front": name[0] == "F", "side": side})
    return out


def tire_koz():
    """T 2.1.3 b/c as boxes ((x0, x1), (y0, y1), (z0, z1)), one set per wheel.

    b: 75 mm ahead of and behind the tire's outer diameter, outboard of its
    inboard plane; the rear one to 700 mm, the front one unbounded in the
    text [AMBIG], drawn to 1500. c (rear only): from the tire's top to
    700 mm, 150 mm inboard of the inboard plane. Outward the zones are
    unbounded; drawn 400 mm past the tire."""
    R = S.TIRE_OD_MM / 2.0
    boxes = []
    for w in wheels():
        x, y, _ = w["centre"]
        s = w["side"]
        inboard = abs(y) - S.TIRE_WIDTH_MM / 2.0
        outer = abs(y) + S.TIRE_WIDTH_MM / 2.0 + 400.0
        xs = (x - R - 75.0, x + R + 75.0)
        top = 1500.0 if w["front"] else 700.0

        def yr(a, b):
            return (min(s * a, s * b), max(s * a, s * b))
        boxes.append({"wheel": w["name"], "rule": "T 2.1.3b", "x": xs,
                      "y": yr(inboard, outer), "z": (0.0, top)})
        if not w["front"]:
            boxes.append({"wheel": w["name"], "rule": "T 2.1.3c", "x": xs,
                          "y": yr(inboard - 150.0, inboard),
                          "z": (S.TIRE_OD_MM, 700.0)})
    return boxes


def aero_box(head_support_x):
    """T 8.2's ALLOWED volume for aero devices, as boxes (one side, y >= 0;
    mirrored when built). Heights T 8.2.1, widths T 8.2.2, length T 8.2.3.
    The tires sit at their nominal OD at static ride height (T 8.2.4 asks
    every setup; the aero phase checks the extremes)."""
    R = S.TIRE_OD_MM / 2.0
    tire_top = S.TIRE_LOADED_R_MM + R
    front_le = -R
    rear_te = S.WHEELBASE_MM + R
    outer = max(S.TRACK_F_MM, S.TRACK_R_MM) / 2.0 + S.TIRE_WIDTH_MM / 2.0
    rear_out = S.TRACK_R_MM / 2.0 + S.TIRE_WIDTH_MM / 2.0
    rear_in = S.TRACK_R_MM / 2.0 - S.TIRE_WIDTH_MM / 2.0
    return [
        # a: ahead of the front tires' leading edge, under 350 mm. Width:
        # not limited in the text [AMBIG]; the front tires' outer plane,
        # the conservative reading.
        {"rule": "T 8.2.1a", "x": (front_le - 700.0, front_le),
         "y": (0.0, S.TRACK_F_MM / 2.0 + S.TIRE_WIDTH_MM / 2.0),
         "z": (0.0, 350.0)},
        # c: between, below the tire tops; inside the outer tire planes
        {"rule": "T 8.2.1c", "x": (front_le, head_support_x),
         "y": (0.0, outer), "z": (0.0, tire_top)},
        # b: behind the head restraint support, under 1100 mm: below the
        # tire tops to the outer plane, tire top to 700 mm 150 mm inboard
        # of the rear tires, 700-1100 to the rear tires' outer plane; and
        # no further than 250 mm behind the rear tires.
        {"rule": "T 8.2.1b", "x": (head_support_x, rear_te + 250.0),
         "y": (0.0, outer), "z": (0.0, tire_top)},
        {"rule": "T 8.2.2b", "x": (head_support_x, rear_te + 250.0),
         "y": (0.0, rear_in - 150.0), "z": (tire_top, 700.0)},
        {"rule": "T 8.2.2c", "x": (head_support_x, rear_te + 250.0),
         "y": (0.0, rear_out), "z": (700.0, 1100.0)},
    ]


# --- building them ----------------------------------------------------------
def _sketch(d, plane, entities, name):
    r = d.call("add_feature", feature={"type": "Sketch", "name": name,
                                       "plane": plane, "entities": entities})
    return r["id"]


def _extrude(d, name, plane, entities, distance, end_mode="blind"):
    sk = _sketch(d, plane, entities, name + " profile")
    r = d.call("add_feature", feature={
        "type": "Extrude", "name": name, "sketch_id": sk,
        "distance": float(distance), "mode": "new_body",
        "end_mode": end_mode})
    failed = r.get("regen", {}).get("failed", [])
    if r.get("error") or failed:
        raise SystemExit(f"{name}: {failed or r}")
    return r["id"]


def _poly(pts):
    n = len(pts)
    return [{"type": "line", "a": [float(pts[i][0]), float(pts[i][1])],
             "b": [float(pts[(i + 1) % n][0]), float(pts[(i + 1) % n][1])]}
            for i in range(n)]


def _circle(c, r):
    return {"type": "circle", "center": [float(c[0]), float(c[1])],
            "radius": float(r)}


# Planes as the app takes them (lobole.sdk.Plane conventions: V = N x U).
def _plane_xz(y=0.0):
    """Side view: u = +x, v = +z, normal -y."""
    return {"origin": [0.0, float(y), 0.0], "normal": [0.0, -1.0, 0.0],
            "uAxis": [1.0, 0.0, 0.0]}


def _plane_xy(z=0.0):
    """Plan view: u = +x, v = +y, normal +z."""
    return {"origin": [0.0, 0.0, float(z)], "normal": [0.0, 0.0, 1.0],
            "uAxis": [1.0, 0.0, 0.0]}


def _plane_yz(x=0.0):
    """Front view: u = +y, v = +z, normal +x."""
    return {"origin": [float(x), 0.0, 0.0], "normal": [1.0, 0.0, 0.0],
            "uAxis": [0.0, 1.0, 0.0]}


def box(d, name, b):
    """An axis-aligned box ((x0,x1),(y0,y1),(z0,z1)) as a body."""
    (x0, x1), (y0, y1), (z0, z1) = b["x"], b["y"], b["z"]
    return _extrude(d, name, _plane_xy(z0),
                    _poly([(x0, y0), (x1, y0), (x1, y1), (x0, y1)]), z1 - z0)


def rod(d, name, a, b, r=0.5):
    """A thin rod from a to b (3D), standing for a rule's LINE: a Pipe on a
    straight Curve3D, so a clearance to it is the distance to the line less
    its radius."""
    c = d.call("add_feature", feature={
        "type": "Curve3D", "name": name + " line", "kind": "bent_path",
        "radius": 10.0, "points": [list(map(float, a)), list(map(float, b))]})
    p = d.call("add_feature", feature={
        "type": "Pipe", "name": name, "path_id": c["id"],
        "outer_diameter": 2.0 * r, "wall_thickness": 0.0})
    failed = p.get("regen", {}).get("failed", [])
    if p.get("error") or failed:
        raise SystemExit(f"{name}: {failed or p}")
    return p["id"]


ROD_R = 0.5   # a rule line's stand-in radius; its clearances read r less


def knee(a, b, l1, l2, up):
    """The joint between 3D points a and b for segments l1, l2, bent
    toward `up`."""
    v = [b[k] - a[k] for k in range(3)]
    dd = math.sqrt(sum(c * c for c in v))
    u = [c / dd for c in v]
    x = (l1 ** 2 - l2 ** 2 + dd ** 2) / (2 * dd)
    h = math.sqrt(max(l1 ** 2 - x ** 2, 0.0))
    uu = sum(up[k] * u[k] for k in range(3))
    w = [up[k] - uu * u[k] for k in range(3)]
    wn = math.sqrt(sum(c * c for c in w))
    return tuple(a[k] + u[k] * x + w[k] / wn * h for k in range(3))


def driver_legs(layout):
    """The seated driver's legs and feet as capsules (name, a, b, radius):
    the Driver's thighs, shanks and feet (fs_car.build_driver) on Percy's
    hip and the pedal face, each leg 95 mm off the centre plane."""
    p = layout["percy"]
    hip = (p["hip"][0], 0.0, p["hip"][1])
    pedal = (S.PEDAL_FACE_X, 0.0, S.PEDAL_FACE_Z)
    reach = math.dist(hip, pedal)
    out = []
    for sgn, side in ((1.0, "L"), (-1.0, "R")):
        h = (hip[0], sgn * 95.0, hip[2])
        ball = (pedal[0] + 30.0, sgn * 95.0, pedal[2])
        lt = ls = reach / 2.0 + 12.0          # a slight knee bend
        kn = knee(h, ball, lt, ls, (0.0, 0.0, 1.0))
        out += [(f"thigh {side}", h, kn, 72.0),
                (f"shank {side}", kn, (ball[0] + 20.0, ball[1],
                                       ball[2] - 40.0), 48.0),
                (f"foot {side}", (ball[0] + 45.0, ball[1], ball[2] - 95.0),
                 (ball[0] - 20.0, ball[1], ball[2] + 70.0), 38.0)]
    return out


def build(d, layout, part_prefix=""):
    """Every template as its own part (a clearance requirement measures
    between occurrences). Returns {part name: what it stands for}."""
    p = layout["percy"]
    made = {}

    def part(name, why):
        nm = part_prefix + name
        d.call("add_part", name=nm)
        d.call("set_active_part", part=nm)
        made[nm] = why
        return nm

    # Percy: three discs in the centre plane, 20 mm thick (a 2D template;
    # the thickness only makes it a body).
    part("Percy", "T 4.3 95th percentile template: hip and shoulder")
    for k in ("hip", "shoulder"):
        _extrude(d, f"Percy {k}", _plane_xz(0.0),
                 [_circle(p[k], p["r_small"])], 20.0, "symmetric")
    part("Percy helmet", "T 4.3 helmet circle, 300 mm")
    _extrude(d, "Helmet", _plane_xz(0.0), [_circle(p["head"], p["r_head"])],
             20.0, "symmetric")
    # The two lines T 4.3.1 measures the helmet against.
    part("Helmet line front", "T 4.3.1a main hoop top - front hoop top")
    rod(d, "MH-FH line", (layout["mh_top"][0], 0.0, layout["mh_top"][1]),
        (layout["fh_top"][0], 0.0, layout["fh_top"][1]), ROD_R)
    part("Helmet line brace", "T 4.3.1b main hoop top - brace lower end, "
         "extended forward over the helmet")
    a, b = layout["mh_top"], layout["brace_low"]
    # extended forward past the helmet, as Fig. 12 draws it
    ext = 600.0 / math.dist(a, b)
    fwd = (a[0] - (b[0] - a[0]) * ext, a[1] - (b[1] - a[1]) * ext)
    rod(d, "MH-brace line", (fwd[0], 0.0, fwd[1]), (b[0], 0.0, b[1]), ROD_R)

    # T 4.1: the opening template, swept from above the car down to just
    # below the upper SIS member, at the fore-aft place the frame chose.
    part("Opening template", "T 4.1.1 cockpit opening template, swept down")
    z0 = layout["opening_z_bottom"]
    _extrude(d, "Opening sweep", _plane_xy(z0),
             _poly(opening_template(layout["opening_x"])), 1500.0 - z0)

    # T 4.2: the cross-section template swept from the opening to 100 mm
    # behind the pedal face, at the height the frame chose.
    part("Cross-section template", "T 4.2.1 internal cross section, swept "
         "to 100 mm behind the pedals")
    # (ahead of the lower rail's kink a second sweep, as high as the
    # rising floor asks: fs_frame.place_templates)
    x_end = cross_section_x_end()
    xs = layout.get("xs_split_x", x_end)
    runs = [("Cross-section sweep", xs, layout["xs_x_start"],
             layout["xs_z_bottom"])]
    if layout.get("xs_z_bottom_front") is not None:
        runs.append(("Cross-section sweep (footwell)", x_end, xs,
                     layout["xs_z_bottom_front"]))
    h, c, rn = XS_SIZE / 2.0, XS_CHAMFER, XS_NOTCH_R
    for nm, x0, x1, zb in runs:
        zt = zb + XS_SIZE
        ents = _poly([(rn, zb), (h - c, zb), (h, zb + c), (h, zt - c),
                      (h - c, zt), (rn, zt)])[:-1]
        ents += _poly([(-rn, zt), (-h + c, zt), (-h, zt - c), (-h, zb + c),
                       (-h + c, zb), (-rn, zb)])[:-1]
        ents.append({"type": "arc", "center": [0.0, zt], "radius": rn,
                     "start_angle": math.pi, "end_angle": 2.0 * math.pi})
        ents.append({"type": "arc", "center": [0.0, zb], "radius": rn,
                     "start_angle": 0.0, "end_angle": math.pi})
        _extrude(d, nm, _plane_yz(x0), ents, x1 - x0)

    part("Tire keep-out", "T 2.1.3 b/c tire keep-out zones")
    for i, bx in enumerate(tire_koz()):
        box(d, f"KOZ {bx['wheel']} {bx['rule']}", bx)

    part("Aero box", "T 8.2 allowed volume for aero devices (reference, "
         "checked by the aero phase)")
    for bx in aero_box(layout["head_support_x"]):
        for s in (1.0, -1.0):
            y0, y1 = bx["y"]
            yy = (y0, y1) if s > 0 else (-y1, -y0)
            if yy[0] == yy[1]:
                continue
            box(d, f"Aero {bx['rule']} {'L' if s > 0 else 'R'}",
                dict(bx, y=yy))
    return made


if __name__ == "__main__":
    p = percy()
    for k in ("hip", "shoulder", "head"):
        print(f"{k:9s} x {p[k][0]:7.1f}  z {p[k][1]:7.1f}")
    print(f"hip to pedal {p['hip_to_pedal_mm']:.1f} mm (>= 915)")
    w = steering_wheel(p)
    print(f"wheel centre {w['centre']}, top {w['top_z']:.1f}, "
          f"front {w['front_x']:.1f}")
    print(head_restraint(p))
