# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The car's systems (docs/plans/formula-student-ev.md, the systems round):
what holds the inverters, the cooling, the low-voltage system, the shutdown
circuit's parts, the dash and the accelerator, and the harness, designed
here as DATA from the frame's graph; stage_systems.py builds it through the
app and fs_car.py places it in the car. The numbers that chose the parts
are fs_systems_calc.py's.

Everything is in the car frame (x rearward from the front axle, y to the
driver's left, z up; mm). A part on the left is mirrored for the right by
its occurrence (transform.mirror about the car's centre plane), except the
standard fasteners, which keep their hand and are placed on both sides.

Every part is HELD: each bracket, plate or bought unit is bolted (a
standard screw through clearance holes in both, a washer and a nut) to a
steel tab that lies tangent on a frame tube (0.05 mm off it: the weld), or
to a part that is. A part set further off a tab than the tab's face stands
on a turned spacer. `PARTS`, `FASTENERS` and `ROUTES` are what design()
returns.
"""
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import fs_shapes as SH              # noqa: E402
import fs_spec as S                  # noqa: E402
import fs_systems_calc as SC         # noqa: E402

WELD_GAP = 0.08       # a tab's face off its tube: the weld bridges it
#                       (a joint holds a weld to 0.1)
TAB_T = 3.0           # weld-on tab, steel, unless stated
TAB_W = 24.0          # its width along the tube
SHIELD_T = 1.0        # the coolant shield's sheet (T 7.2.3: coolant_shield)
# ISO 273 medium, but M12 from its fine series (13.0; its medium is 13.5,
# which the app's clearance table refused until it was ISO 273's)
HOLE = {"M4": 4.5, "M5": 5.5, "M6": 6.6, "M8": 9.0, "M12": 13.0}
# The service temperature a part is permanently rated for, by its
# material, with its basis: recorded on the part as its `service_max_c`
# variable (set_service), which T 7.2.3's covers are read by (fs_sight:
# "permanently rated for at least 100 C"). A material not here has no
# rating recorded and covers nothing for that rule.
SERVICE_C = {
    # ASM / Alcoa typical tensile properties at temperature, the lowest
    # after 10 000 h held there: 6061-T6 yield 262 MPa at 100 C against
    # 276 at 24 C (the 5052-H32 the sheets are cut from keeps more)
    "aluminum_6061_t6": (100.0, "6061-T6 after 10 000 h at 100 C: yield "
                         "262 of 276 MPa (ASM typical properties at "
                         "temperature)"),
    # FR-4 (NEMA LI 1) laminate: its UL 746B relative thermal index
    "fr4": (130.0, "FR-4 laminate, UL 746B relative thermal index 130 C "
            "(NEMA LI 1 grade FR-4)"),
}
SILICONE_SERVICE = (200.0, "silicone rubber's continuous service limit, "
                    "200 C (VMQ, ISO 1629 / ASTM D2000 class FC)")


def set_service(d, part, material=None, rating=None):
    """Record `part`'s service rating as its variable `service_max_c`
    (SERVICE_C by `material`, or `rating` (C, basis)); nothing when there
    is none."""
    r = rating or SERVICE_C.get(material)
    if r is None:
        return None
    d.call("set_active_part", part=part)
    d.call("set_variable", name="service_max_c", expression=f"{r[0]:g}",
           comment=f"C, permanently rated: {r[1]}", scope="part")
    return r
# the lock nuts' heights (susp_hardware.lock_nut: ISO 7042 from M5, ISO
# 7040 at M4; T 10.2.2), and the plain nut's where a fastener is not
# critical (NUT_H_PLAIN: the LV units on their plate)
NUT_H = {"M4": 6.0, "M5": 5.1, "M6": 6.0, "M8": 8.0, "M10": 10.0,
         "M12": 12.0}
NUT_H_PLAIN = {"M4": 3.2, "M5": 4.7, "M6": 5.2, "M8": 6.8, "M12": 10.8}
WASHER_T = {"M4": 0.8, "M5": 1.0, "M6": 1.6, "M8": 1.6, "M12": 2.5}  # ISO 7089
NUT_R = {"M4": 4.0, "M5": 4.6, "M6": 5.8, "M8": 7.5, "M12": 10.0}  # across corners / 2
WASHER_R = {"M4": 4.5, "M5": 5.0, "M6": 6.0, "M8": 8.0, "M12": 12.0}
PITCH = {"M4": 0.7, "M5": 0.8, "M6": 1.0, "M8": 1.25, "M12": 1.75}
STOCK_LEN = [8, 10, 12, 16, 20, 25, 30, 35, 40, 45, 50, 55, 60, 65, 70]


def unit(v):
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


def perp(v, to):
    v, to = np.asarray(v, float), unit(to)
    return unit(v - (v @ to) * to)


def mir(p):
    p = np.asarray(p, float)
    return p * np.array([1.0, -1.0, 1.0])


# --- the frame -----------------------------------------------------------------
def member(g, name):
    """The frame's member by its name, or by its place: "Footwell post @16
    L" is the footwell post (of the left side) nearest x 16, a diagonal the
    one whose span holds x (then the nearest middle), so a post that
    fs_frame.settle_posts adds or moves does not hand a part the wrong
    tube by its index."""
    import re
    mt = re.match(r"^(.*?) @(-?[0-9.]+)(?: ([LR]))?$", name)
    if mt:
        base, x, side = mt.group(1), float(mt.group(2)), mt.group(3)
        pat = re.compile(re.escape(base) + r" \d+" + (
            f" {side}" if side else "") + "$")
        best = None
        for m in g.members:
            if not pat.match(m["name"]):
                continue
            xs = [q[0] for q in m["points"]]
            lo, hi = min(xs), max(xs)
            key = (0.0 if lo - 1.0 <= x <= hi + 1.0 else 1.0,
                   abs((lo + hi) / 2.0 - x))
            if best is None or key < best[0]:
                best = (key, m)
        if best is None:
            raise KeyError(name)
        return best[1]
    for m in g.members:
        if m["name"] == name:
            return m
    raise KeyError(name)


def closest_on(m, p):
    """The point of member m's axis nearest p, and the axis direction."""
    p = np.asarray(p, float)
    best = None
    for a, b in zip(m["points"], m["points"][1:]):
        a, b = np.asarray(a, float), np.asarray(b, float)
        ab = b - a
        t = max(0.0, min(1.0, float((p - a) @ ab / (ab @ ab))))
        q = a + t * ab
        d = float(np.linalg.norm(p - q))
        if best is None or d < best[0]:
            best = (d, q, unit(ab))
    return best[1], best[2]


def bent_axis(m, n=12):
    """Member m's axis as the bender makes it: each corner replaced by its
    arc on the member's former (centreline radius), sampled; a member
    with no former keeps its corners. The inside of a bend lies off the
    straight segments' cylinders, toward whatever sits there."""
    R = m.get("former")
    P = [np.asarray(p, float) for p in m["points"]]
    if not R or len(P) < 3:
        return {**m, "points": P}
    out = [P[0]]
    for a, v, b in zip(P, P[1:], P[2:]):
        d1, d2 = unit(v - a), unit(b - v)
        th = math.acos(max(-1.0, min(1.0, float(d1 @ d2))))
        if th < 1e-3:
            out.append(v)
            continue
        r_ = min(R, 0.49 * min(np.linalg.norm(v - a),
                                np.linalg.norm(b - v)) / math.tan(th / 2))
        s0 = v - d1 * r_ * math.tan(th / 2)
        n1 = unit(d2 - (d2 @ d1) * d1)       # toward the bend's centre
        c = s0 + n1 * r_
        for k in range(n + 1):
            ph = th * k / n
            out.append(c + r_ * (-math.cos(ph) * n1 + math.sin(ph) * d1))
    out.append(P[-1])
    return {**m, "points": out}


def y_on(m, x):
    a, b = np.asarray(m["points"][0], float), np.asarray(m["points"][-1],
                                                           float)
    t = (x - a[0]) / (b[0] - a[0])
    return a + t * (b - a)


# --- bookkeeping ------------------------------------------------------------------
class Design:
    """Collects parts, fasteners and routes as design() lays them out."""

    def __init__(self):
        self.parts = {}
        self.fasteners = []
        self.pattern_specs = []
        self._shield_bolts = []
        self.routes = []
        self.notes = []
        self._firewall = []     # (x, y, z, d) where the harness passes it
        self._vents = []        # the vented fluid volumes (fs_tilt.vents)
        self.joints = []
        # the system each part and fastener is filed under (design() sets
        # it before each system): `Systems (car)` holds one sub-assembly
        # per system (GROUPS)
        self.group = None
        # each hose barb's frame by its root (fitting), the frames on parts
        # outside the systems (a caliper's inlet), the project's route types
        self._barbs = {}
        self.ext_frames = []
        self.route_types = []

    def pattern(self, scope, spec, clearance=None):
        """Record a joint pattern spec (`scope`: 'group' for the active
        system sub-assembly, 'systems' for Systems (car), 'car' for Car).
        Optional `clearance` = (head, axis, span_mm, why) keeps a stub for
        coolant_shield's clearance cut-outs."""
        sc = self.group if scope == "group" else scope
        if scope == "group":
            names = [spec["owner"], spec["mate"]]
            for b in spec.get("between") or ():
                names.append(b["part"] if isinstance(b, dict) else
                             (b[0] if isinstance(b, (tuple, list)) else b))
            if all(n in self.parts for n in names):
                gs = {self.parts[n]["group"] for n in names}
                sc = next(iter(gs)) if len(gs) == 1 else "systems"
        self.pattern_specs.append({"scope": sc, "spec": spec})
        if clearance is not None:
            h, ax, span, why = clearance
            self._shield_bolts.append({
                "head": [float(v) for v in h],
                "axis": [float(v) for v in unit(ax)],
                "length": float(span), "why": why})

    def part(self, name, material, source, mirror=False, mass_g=None,
             sheet=None, drawing=False, print_process=None, group=None,
             occurrences=None, on_motor=None, on_hand=None):
        """on_motor: the axle ('front', 'rear') whose motors carry the
        part: it is placed in that suspension's assembly, fastened to the
        motor's end cap (the right one mirrored), not in `Systems (car)`,
        so it moves with its corner (stage_systems.place_on_motors).
        on_hand: "L" or "R", the one motor of the axle that carries a part
        that is not mirrored (a sticker reads one way)."""
        p = self.parts.setdefault(name, {
            "name": name, "material": material, "source": source,
            "mirror": mirror, "mass_g": mass_g, "sheet": sheet,
            "drawing": drawing, "print": print_process, "bodies": [],
            "group": group or self.group, "occurrences": occurrences,
            "on_motor": on_motor, "on_hand": on_hand})
        return p

    def body(self, part, b):
        self.parts[part]["bodies"].append(b)
        return b

    def joint(self, kind, a, b, why, mirror=False, only_face=None):
        """A joint between two parts where no fastener holds, made where
        they touch (stage_systems.join_declared: the app finds the faces);
        each side (part, point, face kind, radius?, normal?) says where
        the design means it; a side's part may be outside the systems
        ('ext': its occurrence path from the car). only_face: the one face
        (its element) a mate may hold, the others it touches dropped."""
        self.joints.append({"kind": kind, "a": a, "b": b, "why": why,
                            "mirror": mirror, "only_face": only_face})

    def bolt(self, head, axis, grip, size="M5", std="iso4762", nut=True,
             washer=True, both=False, why="", length=None, washer_head=False,
             nut_std=None):
        """A screw whose head bears at `head`, its shank along `axis` through
        `grip` mm of parts, a washer and a nut behind. both: also the
        mirror image (a left part's bolt for its mirrored right twin)."""
        # (a P-clip's screw holds a line, not a load; the junction box's
        # inside items an enclosure's: neither a critical fastener, T
        # 10.1.1: their nuts are plain)
        if nut_std is None and ("P-clip" in why or "junction box's floor"
                                in why or "LV receptacle" in why):
            nut_std = "iso4032"
        nh = (NUT_H_PLAIN if nut_std == "iso4032" else NUT_H)[size]
        stack = grip + (WASHER_T[size] if washer else 0.0) + \
            (nh if nut else 0.0)
        need = stack + (2 * PITCH[size] if nut else 0.0)
        if length is None:
            length = next(L for L in STOCK_LEN if L >= need - 1e-6)
        f = {"std": std, "size": size, "length": float(length),
             "head": [float(v) for v in head],
             "axis": [float(v) for v in unit(axis)], "grip": float(grip),
             "nut": nut, "washer": washer, "why": why, "group": self.group,
             "nut_std": nut_std}
        self.fasteners.append(f)
        if both:
            m = dict(f, head=[float(v) for v in mir(head)],
                     axis=[float(v) for v in mir(axis)], why=why + " (R)")
            self.fasteners.append(m)
        return f

    def frame(self, part, name, o, z, bore_mm, stub_mm=None):
        """A Frame on a part where a route passes (a port, a clip's bore):
        its origin o, its Z out of the port (docs/assemblies/routing.md#
        route-points), its route block's bore."""
        z = unit(z)
        x = perp((1.0, 0.0, 0.0) if abs(z[0]) < 0.9 else (0.0, 1.0, 0.0), z)
        f = {"name": name, "o": [float(v) for v in o],
             "z": [float(v) for v in z], "x": [float(v) for v in x],
             "bore_mm": float(bore_mm)}
        if stub_mm is not None:
            f["stub_mm"] = float(stub_mm)
        self.parts[part].setdefault("frames", []).append(f)
        return f

    def ext_frame(self, ext, ext_r, name, o, z, bore_mm, stub_mm=None):
        """A route's frame on a part outside the systems (its occurrence
        path from the car, and the right hand's): o and z in the car's
        frame, the right hand's their mirror image. stage_systems adds it
        to the part in that part's own coordinates."""
        self.ext_frames.append({"ext": ext, "ext_r": ext_r, "name": name,
                                "o": [float(v) for v in o],
                                "z": [float(v) for v in unit(z)],
                                "bore_mm": float(bore_mm),
                                "stub_mm": stub_mm})

    def route_type(self, **t):
        """A project route type (add_route_type), once."""
        if all(x["name"] != t["name"] for x in self.route_types):
            self.route_types.append(t)

    def app_route(self, name, kind, rtype, nodes, pts, od, source,
                  max_unsupported_mm=None, mirror=False, **length):
        """A route of the car's assembly (the app's: add_route), its nodes
        {'stop': (part | {'ext': path}, frame), 'name'?} or {'via': point
        on the frame}; `pts` the generator's copy of its corners, for what
        reads a run's path before the app builds it (firewall_crossings).
        Its part is the route's own: no body here."""
        r = {"name": name, "kind": kind, "type": rtype, "nodes": nodes,
             "points": [list(map(float, p)) for p in pts], "od": float(od),
             "mirror": mirror, "app": True, "source": source,
             "max_unsupported_mm": max_unsupported_mm, "length": length,
             "length_mm": round(route_length(pts), 1), "kg_m": None}
        self.routes.append(r)
        return r

    def route(self, name, kind, pts, od, wall=0.0, part=None, mirror=True,
              source=None, material="rubber", kg_m=None, bend_r=None,
              look=None):
        r = {"name": name, "kind": kind, "points": [list(map(float, p))
                                                    for p in pts],
             "od": float(od), "wall": float(wall), "mirror": mirror,
             "kg_m": kg_m, "bend_r": bend_r or max(2.0 * od, 20.0)}
        self.routes.append(r)
        nm = part or name
        r["part"] = nm
        if nm not in self.parts:
            self.part(nm, material, source, mirror=mirror)
        L = route_length(r["points"])
        r["length_mm"] = round(L, 1)
        b = self.body(nm, {"k": "pipe", "name": name, "pts": r["points"],
                           "od": od, "wall": wall, "rb": r["bend_r"]})
        if look or kind in ROUTE_LOOK:
            b["look"] = look or ROUTE_LOOK[kind]
        if kg_m:
            pp = self.parts[nm]
            pp["mass_g"] = (pp.get("mass_g") or 0.0) + kg_m * L
            pp.setdefault("mass_rows", []).append(
                {"route": name, "length_mm": round(L, 1), "kg_m": kg_m})
        return r


# how each kind of route looks (set_appearance; the mass is by the metre)
ROUTE_LOOK = {"hv": SH.ORANGE, "lv": SH.BLACK, "conduit": SH.BLACK,
              "hose": SH.SILICONE_BLUE}


def route_length(pts):
    pts = np.asarray(pts, float)
    return float(np.sum(np.linalg.norm(pts[1:] - pts[:-1], axis=1)))


# --- primitives --------------------------------------------------------------------
def box(name, x, y, z):
    return {"k": "box", "name": name, "x": tuple(map(float, x)),
            "y": tuple(map(float, y)), "z": tuple(map(float, z))}


def plate(name, o, u, v, poly, t, holes=(), taps=()):
    """A plate: `poly` (a, b) = o + a u + b v, extruded t along n = u x v;
    holes (a, b, d); taps (a, b, size[, depth[, "near"]]): a hole tapped
    from its far face (o + n t; "near": from o) `depth` deep, through when
    None (a Hole feature with a tapped fit: its tap drill and its thread,
    which a screw engages and fit_fastener ends its joint at)."""
    u, v = unit(u), unit(v)
    n = unit(np.cross(u, v))
    b = {"k": "plate", "name": name, "o": [float(c) for c in o],
         "u": [float(c) for c in u], "n": [float(c) for c in n],
         "poly": [(float(a), float(b)) for a, b in poly], "t": float(t),
         "holes": [(float(h[0]), float(h[1]), float(h[2])) for h in holes
                   if len(h) == 3],
         "loops": [[(float(a), float(b)) for a, b in h[3]] for h in holes
                   if len(h) == 4]}
    if taps:
        b["taps"] = [(float(h[0]), float(h[1]), str(h[2]),
                      None if len(h) < 4 or h[3] is None else float(h[3]),
                      len(h) > 4 and h[4] == "near") for h in taps]
    return b


def slot(cu, cv, lu, lv, n=24):
    """An obround hole lu x lv about (cu, cv), as a polygon loop (a plate
    hole entry)."""
    r = min(lu, lv) / 2.0
    du, dv = (lu / 2.0 - r, 0.0) if lu >= lv else (0.0, lv / 2.0 - r)
    pts = []
    for k in range(n):
        a = 2 * math.pi * k / n
        c = (math.cos(a), math.sin(a))
        sx = du if c[0] >= 0 else -du
        sy = dv if c[1] >= 0 else -dv
        pts.append((cu + sx + r * c[0], cv + sy + r * c[1]))
    return (cu, cv, 0.0, pts)


def cyl(name, a, b, r, ri=0.0):
    return {"k": "cyl", "name": name, "a": [float(v) for v in a],
            "b": [float(v) for v in b], "r": float(r), "ri": float(ri)}


def rect(u0, u1, v0, v1):
    return [(u0, v0), (u1, v0), (u1, v1), (u0, v1)]




# --- a weld-on tab -------------------------------------------------------------------
def tab(D, g, part, mname, near, n, holes_b, hole_a=(0.0,), t=TAB_T,
        w=TAB_W, size="M5", name=None, back=6.0, b_hint=None, drilled=True):
    """A steel tab on member `mname` at the axis point nearest `near`, its
    face normal exactly `n` (a world direction, so what bolts to it can be
    square to the car); its plane set where the tube's surface just meets
    it over the tab's length (the weld fills the rest of the line). It
    reaches along b = n x u (u: the tube's direction in the tab's plane)
    from `back` mm behind the tube's line to past the holes, which sit at
    (a, b) mm. Returns the mount's frame: o (on the top face over the axis
    point), u, b, n and each hole's centre on the top face."""
    m = member(g, mname)
    Q, ax = closest_on(m, near)
    n = unit(n)
    if abs(ax @ n) > 0.9:
        raise SystemExit(f"tab on {mname}: n along the tube")
    u = perp(ax, n)
    b = unit(np.cross(n, u))
    if b_hint is not None and float(b @ np.asarray(b_hint, float)) < 0:
        u, b = -u, -b          # the tube's direction in the graph is not
        #                        the side the tab should reach to
    r = m["od"] / 2.0
    a0, a1 = min(hole_a) - w / 2.0, max(hole_a) + w / 2.0
    lat = r * math.sqrt(max(0.0, 1.0 - (ax @ n) ** 2))
    # (the tube's point under the tab's a = s; with b_hint flipping u,
    # ax @ u is negative: its sign is kept, it was clamped to 1e-6 and
    # threw the tab millions of mm off)
    au = float(ax @ u)
    au = au if abs(au) > 1e-6 else 1e-6
    sup = max(float((Q + s / au * ax) @ n) + lat
              for s in np.linspace(a0, a1, 7))
    base = Q + n * (sup + WELD_GAP - float(Q @ n))
    hb = list(holes_b)
    for hbb in hb:
        if abs(hbb) < r + NUT_R[size] + 0.5:
            raise SystemExit(f"tab on {mname}: a hole {hbb} mm off the tube's "
                             f"line puts its nut in the tube (r {r})")
    if min(hb) < 0 < max(hb):
        b0, b1 = min(hb) - 8.0, max(hb) + 8.0     # holes either side
    elif max(hb) > 0:
        b0, b1 = -back, max(hb) + 8.0
    else:
        b0, b1 = min(hb) - 8.0, back
    holes = [(ha, hbb, HOLE[size]) for ha in hole_a for hbb in hb]
    # the whole tube (a bend near the tab, the other segment) must stay
    # under the tab's face: push the plane out by any shortfall
    # (against the tube as bent, sampled finely, repeated until nothing
    # is short: a push along n moves a point off a tube it meets at an
    # angle by less than the push)
    mb = bent_axis(m)
    for _ in range(8):
        short = 0.0
        for aa in np.linspace(a0, a1, 25):
            for bb in np.linspace(b0, b1, 25):
                q = base + aa * u + bb * b
                Qq, _ = closest_on(mb, q)
                dd = float(np.linalg.norm(q - Qq))
                # only where the tube is on the tab's underside
                if float((q - Qq) @ n) > 0:
                    short = max(short, r + WELD_GAP - dd)
        if short <= 1e-4:
            break
        base = base + n * (short + 1e-3)
    D.body(part, plate(name or f"tab {mname} {len(D.parts[part]['bodies'])}",
                       base, u, b, rect(a0, a1, b0, b1), t,
                       holes if drilled else ()))
    top = base + n * t
    # the plate's v is n x u = b
    return {"o": top, "u": u, "b": b, "n": n, "member": mname, "t": t,
            "holes": [top + ha * u + hbb * b for ha, hbb, _ in holes],
            "base": base, "rect": (a0, a1, b0, b1)}


class _NoDoc:
    """A stand-in for the document a tab is drawn into, where only its
    place is wanted (stage_controls' firewall)."""

    def body(self, *a, **k):
        pass


SIDE_BUTTON_EDGE = 9.0      # a panel hole's centre to the panel's edge
SIDE_BUTTON_GAP = 2.0       # the panel's front edge behind the firewall


def side_button_panel_x0(g):
    """The side shutdown button panel's front edge: behind the firewall's
    two layers (they reach the hoop's centreline beside the V)."""
    import fs_bodywork as BW
    import fs_controls as C
    return BW.fw_x(g) + C.FW_INSULATOR + C.FW_AL + SIDE_BUTTON_GAP


def side_button_tab(D, g, part="Side shutdown button tabs (frame weld-on)"):
    """The left side shutdown button's tab, welded on the V in the main
    hoop's plane: its face square to y, its two M5 holes behind the
    firewall, so it crosses the firewall's plane (a notch round it there:
    stage_controls.firewall_notches)."""
    nm, near = "MH plane V L", (1153.0, 196.0, 700.0)
    Q, _ = closest_on(member(g, nm), near)
    x_hole = side_button_panel_x0(g) + SIDE_BUTTON_EDGE
    tb = tab(D, g, part, nm, near, (0, 1, 0), [-(x_hole - float(Q[0]))],
             hole_a=(-12.0, 12.0), name="side button tab")
    if abs(float(tb["holes"][0][0]) - x_hole) > 0.5:
        raise SystemExit(f"side button tab: its holes at x "
                         f"{tb['holes'][0][0]:.1f}, not {x_hole:.1f} (the "
                         "tab reaches the other way)")
    return tb


def side_button_tab_place(g):
    """The tab's corners (its place, nothing drawn)."""
    tb = side_button_tab(_NoDoc(), g)
    a0, a1, b0, b1 = tb["rect"]
    return [tb["base"] + a * tb["u"] + bb * tb["b"] + k * tb["n"]
            for a in (a0, a1) for bb in (b0, b1) for k in (0.0, tb["t"])]


# ============================================================================
# the layout
# ============================================================================
INV = {"name": "AMKmotion RACING KIT 2WD inverter (KW26-S5-FSE, 2 channels "
       "on a liquid-cooled plate)", "l": 339.0, "w": 183.0, "h": 131.0,
       "plate": (339.0, 180.0, 20.0), "mass_g": 6300.0,
       "source": "PDK_205481_KW26-S5-FSE-4Q 2022/15 (scratch/fs_ev/vendor/"
       "amk_kw26/): 339 x 183 x 131 mm, approx. 6.3 kg with its cold plate "
       "(the RACING KIT 4WD is two of these, E1291)"}
# floor 2, walls 1.5, lid 1 mm (3 / 2 / 2 until the mass round). The
# units' cold plates are screwed through the floor 34-37 mm from the
# front and rear walls, and the ears sit under those walls: the walls are
# 140 mm deep beams from ear to ear (3 g bump: ~2 MPa) and the floor
# carries each screw's 46 N only over that 35 mm (an 80 mm strip: ~30
# MPa against 5052's welded 89.6; README "Mass round"). The lid is the TS
# bay's TS-side layer (T 4.8.7: >= 0.5 mm aluminium) and carries the LV
# plate's spacers on the rib and within 6 mm of the rear wall
ENC = {"x": (758.0, 1138.0), "y": 198.0, "z0": 71.75, "floor": 2.0,
       "wall": 1.5, "lid_z": 211.7, "lid": 1.0, "fr4": 1.5,
       "flange": (3.0, 12.0)}
INV_X = (780.0, 1119.0)        # the units: 20 mm at the front for the cold
#                                plates' coolant elbows (G 1/4)
# AMK's STEP of the 2WD kit (vendor_step.AMK_INV: product 47540, its own
# frame: the cold plate 180 x 339 x 20 centred on x, from y 0 to 339,
# z -10 to 10, the two inverters on its +z face) placed turned 90 deg
# about z: car = (INV_X[1] - y, yc + x, zf + 10 + z), so its G 1/4
# coolant ports (the file's y 339 end) face forward. What the file
# fixes, in its frame:
INV_STEP = {
    # the cold plate's coolant ports (G 1/4, the file's y 339 end face)
    "ports": ((60.0, 339.0, 0.0), (-60.0, 339.0, 0.0)),
    "port_r": 5.72,                     # the ports' bores (G 1/4's root)
    # the M5 holes tapped 15 deep from the plate's free (-z) face, the
    # 4WD kit's second plate's screws: the floor's screws go in them
    "floor_taps": ((80.5, 308.0), (80.5, 258.0), (-35.5, 258.0),
                   (-35.5, 308.0), (-80.5, 81.0), (-80.5, 31.0),
                   (35.5, 31.0), (35.5, 81.0)),
    # each inverter's U, V, W studs (the nuts' tops at z 43.5), at the
    # plate's end its unit stands at: I1 (front, y 320.7-330.7), I2 (rear,
    # y 8.3-18.3); the middle stud's centre (each lead rests on its end,
    # running on over it 4 mm)
    "phase_studs": {"I1": (-22.5, 325.7, 43.52), "I2": (22.5, 13.3, 43.52)},
    "top_mm": 122.2,                    # the units' top frames' tops
    # what the car's copy leaves out of the file (vendor_step.AMK_INV
    # "boxed"), drawn as the boxes the file gives them: each inverter's
    # power module (47534) on the plate, the block over it (47501), its
    # controller board (47982) under the top frame, its side connector
    # block (47500); the DC link (46275-V30) and its busbar (47535)
    "boxes": (("I1 power module", (-91.5, 199.5, 10.0), (91.5, 337.5, 40.1),
               "module"),
              ("I2 power module", (-91.5, 1.5, 10.0), (91.5, 139.5, 40.1),
               "module"),
              ("I1 controller board", (-80.1, 200.7, 89.0),
               (80.1, 334.8, 107.1), "board"),
              ("I2 controller board", (-80.1, 4.2, 89.0), (80.1, 138.3, 107.1),
               "board"),
              ("I1 side connector block", (66.9, 230.5, 33.7),
               (92.0, 325.5, 55.4), "block"),
              ("I2 side connector block", (-92.0, 13.5, 33.7),
               (-66.9, 108.5, 55.4), "block"),
              # (each inverter's block over its module, 47501, short of its
              # U/V/W studs: its box in the file reaches over them, where
              # the leads land)
              ("I1 block", (-91.5, 227.5, 33.7), (65.5, 318.7, 76.5),
               "block"),
              ("I2 block", (-65.5, 20.3, 33.7), (91.5, 111.5, 76.5),
               "block"),
              ("DC link", (-46.6, 154.1, 11.8), (83.0, 185.6, 119.3),
               "module"),
              ("DC busbar", (-55.6, 139.9, 18.0), (-40.2, 224.8, 112.9),
               "busbar")),
}


def _cross_x(pts, x):
    """Where the polyline `pts` first crosses the plane at x."""
    for a, b in zip(pts, pts[1:]):
        a, b = np.asarray(a, float), np.asarray(b, float)
        if (a[0] - x) * (b[0] - x) <= 0 and abs(b[0] - a[0]) > 1e-9:
            return a + (b - a) * (x - a[0]) / (b[0] - a[0])
    raise ValueError(f"the run does not cross x {x}")


def _cross_y(pts, y):
    """Where the polyline `pts` first crosses the plane at y."""
    for a, b in zip(pts, pts[1:]):
        a, b = np.asarray(a, float), np.asarray(b, float)
        if (a[1] - y) * (b[1] - y) <= 0 and abs(b[1] - a[1]) > 1e-9:
            return a + (b - a) * (y - a[1]) / (b[1] - a[1])
    raise ValueError(f"the run does not cross y {y}")


def inv_step_available():
    """Whether AMK's kit file is in scratch (the build needs no network:
    without it the kit is drawn from its datasheet)."""
    import vendor_step as VS
    return os.path.exists(VS.AMK_INV["src"])


def inv_car(p, yc=99.5):
    """A point of AMK's kit file (INV_STEP) where the left kit puts it."""
    x, y, z = p
    zf = ENC["z0"] + ENC["floor"]
    return (INV_X[1] - y, yc + x, zf + 10.0 + z)
LV_FRONT_SPACER = (910.0, 0.0)   # the LV plate's front spacer, on the rib
LV_PLATE_Z = 220.2             # the LV electronics plate (cockpit side)


def seat_outer_z(x):
    """The seat shell's outer (lowest) face under its back at x
    (fs_controls.seat: (569.76, 67.7) -> (1168.08, 569.75))."""
    return 67.7 + (569.75 - 67.7) / (1168.08 - 569.76) * (x - 569.76)


def motor_part(name, axle):
    """The name of the part of `name` that one axle's motors carry (each
    motor's own, so it can move with its corner): 'name, front'."""
    return f"{name}, {axle}"


def bought(vendor, pn, mass_g=None, url=None, note=None, verified=True):
    s = {"source": "bought", "vendor": vendor, "part_number": pn}
    if mass_g:
        s["catalogue_mass_g"] = float(mass_g)
    if url:
        s["url"] = url
    s["_note"] = note or ""
    s["_verified"] = verified
    return s


def made(process, note=""):
    return {"source": "made", "process": process, "_note": note}


# ---------------------------------------------------------------------------
def ts_bay(D, g):
    """The TS bay under the seat's back: the inverter enclosure with the two
    units, its lid and front plate (two layers each: aluminium on the TS
    side, FR4 on the driver's: T 4.8.7), the LV battery beside it."""
    x0, x1 = ENC["x"]
    yo = ENC["y"]
    z0, ft, wt = ENC["z0"], ENC["floor"], ENC["wall"]
    zf = z0 + ft                       # floor's top
    zl = ENC["lid_z"]                  # lid's underside = walls' top
    rail = member(g, "Lower rail L")
    # --- the enclosure: a welded 5052 box (aluminium 6061 stands in) ----
    E = "Inverter enclosure"
    D.part(E, "aluminum_6061_t6", made("weldment", "laser-cut 5052 sheet "
           "TIG-welded; drawing"), drawing=True)
    ears = []
    tz = z0 - (55.0 + 12.7 + WELD_GAP)
    TB = "Inverter enclosure tabs (frame weld-on)"
    D.part(TB, "steel", made("sheet", "4 mm steel, laser-cut, welded to "
           "the lower rails"), mirror=True,
           sheet={"material": "steel", "gauge": "4mm"})
    ear_tabs = []
    for xe in (790.0, 1118.0):
        yr = y_on(rail, xe)[1]
        m = tab(D, g, TB, "Lower rail L", (xe, yr, 80.0), (0, 0, 1),
                [-20.0], t=tz, size="M6", name=f"tab x {xe:.0f}")
        hp = m["holes"][0]
        ears.append((float(hp[0]), float(hp[1]), yr))
        ear_tabs.append(m)
    # floor with its ears and the units' screw holes
    holes = []
    if inv_step_available():
        # the kit's own tapped holes in its plate's free face (AMK's STEP)
        for sg in (1.0, -1.0):
            for xs_, ys_ in INV_STEP["floor_taps"]:
                q = inv_car((xs_, ys_, 0.0))
                holes.append((q[0], sg * q[1], HOLE["M5"]))
    else:
        for yc in (99.5, -99.5):
            for xs in (INV_X[0] + 15.0, INV_X[1] - 15.0):
                for dy in (-80.0, 80.0):
                    holes.append((xs, yc + dy, HOLE["M5"]))
    poly = [(x0, -yo)]
    for xe, yh, _ in sorted(ears, key=lambda e: e[0]):
        poly += [(xe - 12.0, -yo), (xe - 12.0, -yh - 8.0),
                 (xe + 12.0, -yh - 8.0), (xe + 12.0, -yo)]
    poly += [(x1, -yo), (x1, yo)]
    for xe, yh, _ in sorted(ears, key=lambda e: -e[0]):
        poly += [(xe + 12.0, yo), (xe + 12.0, yh + 8.0),
                 (xe - 12.0, yh + 8.0), (xe - 12.0, yo)]
    poly += [(x0, yo)]
    for xe, yh, _ in ears:
        holes += [(xe, yh, HOLE["M6"]), (xe, -yh, HOLE["M6"])]
    D.body(E, plate("floor", (0, 0, z0), (1, 0, 0), (0, 1, 0), poly, ft,
                    holes))
    # walls; the rear one carries the cable glands' holes (filled below)
    D._enc_wall_holes = {"front": [], "rear": [], "left": [], "right": []}
    D._enc = {"E": E, "x0": x0, "x1": x1, "yo": yo, "zf": zf, "zl": zl}
    # the top flange: front strip and a centre rib between the units
    fl_t, fl_w = ENC["flange"]
    D.body(E, box("flange front", (x0 + wt, x0 + wt + fl_w),
                  (-yo + wt, yo - wt), (zl - fl_t, zl)))
    D.body(E, box("centre rib", (INV_X[0], INV_X[1]), (-6.0, 6.0),
                  (zl - fl_t, zl)))
    # enclosure ears on tabs on the lower rails' tops
    for (xe, yh, yr), m in zip(ears, ear_tabs):
        D.bolt((xe, yh, zf), (0, 0, -1), ft + m["t"], size="M6",
               both=True, why="enclosure ear to its rail tab")
    # the units' screws: from below through the floor into the cold plate
    for xs, ys, d_ in holes:
        if d_ == HOLE["M5"]:
            D.bolt((xs, ys, z0), (0, 0, 1), ft, nut=False, washer=True,
                   length=12, why="inverter cold plate to the floor "
                   "(threaded into the plate)")
    # --- the inverter units --------------------------------------------------
    I = "AMK 2WD inverter"
    D.part(I, "aluminum_6061_t6", bought(
        "AMKmotion", "RACING KIT 4WD (E1291): 2WD inverter KW26-S5-FSE "
        "(PDK 205481)", INV["mass_g"],
        "https://www.amk-motion.com/amk-dokucd/dokucd/en/content/resources/"
        "pdf-dateien/pdk_205481_kw26-s5-fse-4q_en_.pdf",
        ("AMK's STEP of the R25 kit (amk-motion.com FSE R25 "
         "documentation, step-file_inverter_47541_4q_r25.zip, "
         "vendor/amk_fse_r25/): the 4WD file's 2WD kit, product 47540 "
         "(vendor_step.AMK_INV), placed: its plate, frames, posts, studs "
         "and screws as AMK drew them, its electronics (modules, blocks, "
         "boards, DC link, busbar) as their boxes in the file; the "
         "catalogue mass by override"
         if inv_step_available() else
         "envelope from the data sheet's dimensional drawing (AMK's STEP "
         "not in scratch: vendor_step.AMK_INV); the catalogue mass by "
         "override")),
        mirror=True,
        mass_g=INV["mass_g"])
    zf_ = ENC["z0"] + ENC["floor"]
    if inv_step_available():
        # AMK's own kit (vendor_step.amk_2wd_step: its solids, each a body,
        # less the boxed products), turned and placed as inv_car says
        lo = inv_car((-92.0, 340.0, -10.0))
        hi = inv_car((93.0, -1.0, INV_STEP["top_mm"]))
        D.body(I, {"k": "step", "name": "AMK KW26 2WD kit (AMK's STEP)",
                   "vendor": "amk_2wd", "rotate_deg": [0.0, 0.0, 90.0],
                   "translate_mm": [INV_X[1], 99.5, zf_ + 10.0],
                   "box": [(lo[0], hi[0]), (lo[1], hi[1]),
                           (lo[2], hi[2])], "look": SH.ALU})
        looks = {"module": SH.BLACK, "board": {"color": [0.05, 0.12, 0.3],
                                               "roughness": 0.45,
                                               "metallic": 0.0},
                 "block": SH.BLACK, "busbar": SH.ZINC}
        for nm_, a_, b_, kind_ in INV_STEP["boxes"]:
            qa, qb = inv_car(a_), inv_car(b_)
            D.body(I, dict(box(nm_, tuple(sorted((qa[0], qb[0]))),
                               tuple(sorted((qa[1], qb[1]))),
                               tuple(sorted((qa[2], qb[2])))),
                           look=looks[kind_]))
        # the kit's HV+ / HV- come out of it as 10 mm2 pigtails (~30 cm,
        # PDK 205481 7.1.2): our 16 mm2 cables meet them on a splice block
        # on the cold plate's rear end, in the 17.5 mm before the rear wall
        # (the DC runs end on its back: fs_hv.dc_runs)
        SB = "HV splice block (the kit's pigtails onto the DC cables)"
        D.part(SB, "plastic_black", made(
            "machined", "PA66-GF30 block with two M6 brass studs, the "
            "kit's HV+ / HV- pigtails and the 16 mm2 cables crimped and "
            "bolted on them under a cover; ESTIMATED; drawing"),
            mirror=True, mass_g=60.0, drawing=True)
        x_sb = (INV_X[1], INV_X[1] + 12.0)
        D.body(SB, dict(box("block", x_sb, (168.0, 192.0),
                            (zf_ + 0.5, zf_ + 92.0)), look=SH.BLACK))
        D.joint("clamp", (SB, (x_sb[0], 180.0, zf_ + 10.0), "plane", None,
                          (-1, 0, 0)),
                (I, (x_sb[0], 180.0, zf_ + 10.0), "plane", None,
                 (1, 0, 0)), "the HV splice block screwed to the cold "
                "plate's rear end", mirror=True)
        D._dc_term = (SB, x_sb[1])
    else:
        D._dc_term = (I, INV_X[1] - 1.5)
        pl, pw, ph = INV["plate"]
        yc = 99.5
        # the plate's M5 threads, tapped 12 deep from its underside (the
        # screws come up through the floor into them)
        th = [(xs, ys) for xs, ys, d_ in holes if d_ == HOLE["M5"] and ys > 0]
        D.body(I, plate("cold plate", (INV_X[0], yc - pw / 2, zf), (1, 0, 0),
                        (0, 1, 0), rect(0, pl, 0, pw), ph,
                        taps=[(xs - INV_X[0], ys - (yc - pw / 2), "M5", 12.0,
                               "near") for xs, ys in th]))
        D.parts[I]["bodies"][-1]["mass_g"] = 2000.0
        D.parts[I]["bodies"][-1]["look"] = SH.ALU
        # the two inverters on the plate, as AMK's drawing and product view
        # show them (PDK 205481 5.1, 3.3): each a power stage (its module and
        # board) and, on four posts, the controller card under an X-braced
        # top frame; between them the connection board and the DC link. The
        # 4.3 kg over the plate is shared by estimate (the stages 1.3 kg each,
        # the cards and frames 0.45, the centre 0.8)
        y0, y1 = yc - INV["w"] / 2 + 1.5, yc + INV["w"] / 2 - 1.5
        zt = zf + INV["h"]
        GREEN_PCB = {"color": [0.02, 0.12, 0.05], "roughness": 0.45,
                     "metallic": 0.0}
        BLUE_PCB = {"color": [0.05, 0.12, 0.3], "roughness": 0.45,
                    "metallic": 0.0}
        for k, (xa, xb) in enumerate(((INV_X[0] + 3.0, INV_X[0] + 153.0),
                                      (INV_X[1] - 153.0, INV_X[1] - 3.0))):
            tag = "I1" if k == 0 else "I2"
            D.body(I, dict(SH.rplate(f"{tag} power module", (xa + 20.0, y0 + 30.0,
                                                              zf + ph),
                                     (1, 0, 0), (0, 1, 0),
                                     rect(0, xb - xa - 40.0, 0, y1 - y0 - 60.0),
                                     22.0, 4.0, look=SH.BLACK), mass_g=900.0))
            D.body(I, dict(SH.rplate(f"{tag} power board", (xa, y0, zf + ph + 22.0),
                                     (1, 0, 0), (0, 1, 0),
                                     rect(0, xb - xa, 0, y1 - y0), 2.0, 3.0,
                                     look=GREEN_PCB), mass_g=250.0))
            D.body(I, dict(SH.rplate(f"{tag} gate board", (xa + 10.0, y0 + 10.0,
                                                            zf + ph + 62.0),
                                     (1, 0, 0), (0, 1, 0),
                                     rect(0, xb - xa - 20.0, 0, y1 - y0 - 20.0),
                                     2.0, 3.0, look=GREEN_PCB), mass_g=150.0))
            for (px, py) in ((xa + 5.0, y0 + 5.0), (xb - 5.0, y0 + 5.0),
                             (xa + 5.0, y1 - 5.0), (xb - 5.0, y1 - 5.0)):
                D.body(I, dict(SH.rev(f"{tag} post {px:.0f} {py:.0f}",
                                      (px, py, zf + ph), (0, 0, 1),
                                      [(0.0, 0.0), (3.5, 0.0),
                                       (3.5, zt - 4.0 - zf - ph),
                                       (0.0, zt - 4.0 - zf - ph)],
                                      look=SH.STEEL), mass_g=10.0))
            D.body(I, dict(SH.rplate(f"{tag} controller card", (xa, y0,
                                                                 zt - 6.0),
                                     (1, 0, 0), (0, 1, 0),
                                     rect(0, xb - xa, 0, y1 - y0), 1.6, 3.0,
                                     look=BLUE_PCB), mass_g=120.0))
            # the top frame: a 2 mm plate, an X left between four windows
            w, h_ = xb - xa, y1 - y0
            cx_, cy_ = w / 2, h_ / 2
            win = []
            for (ax_, ay_), (bx_, by_) in (((10.0, 10.0), (w - 10.0, 10.0)),
                                           ((w - 10.0, 10.0), (w - 10.0,
                                                               h_ - 10.0)),
                                           ((w - 10.0, h_ - 10.0),
                                            (10.0, h_ - 10.0)),
                                           ((10.0, h_ - 10.0), (10.0, 10.0))):
                # a triangle between the edge and the X's centre, inset 8
                m = ((ax_ + bx_) / 2, (ay_ + by_) / 2)
                tri = [(ax_ + (cx_ - ax_) * 0.12, ay_ + (cy_ - ay_) * 0.12),
                       (bx_ + (cx_ - bx_) * 0.12, by_ + (cy_ - by_) * 0.12),
                       (cx_ + (m[0] - cx_) * 0.25, cy_ + (m[1] - cy_) * 0.25)]
                # each window shrunk about its centre: the frame's diagonals
                # stand between them
                tc = (sum(q[0] for q in tri) / 3, sum(q[1] for q in tri) / 3)
                tri = [(tc[0] + 0.75 * (q[0] - tc[0]), tc[1] + 0.75 * (q[1]
                                                                     - tc[1]))
                       for q in tri]
                win.append((tc[0], tc[1], 0.0, tri))
            D.body(I, dict(SH.rplate(f"{tag} top frame", (xa, y0, zt - 4.0),
                                     (1, 0, 0), (0, 1, 0),
                                     rect(0, w, 0, h_), 2.0, 4.0, holes=win,
                                     look=SH.ALU), mass_g=330.0))
        xc0, xc1 = INV_X[0] + 153.0, INV_X[1] - 153.0
        D.body(I, dict(SH.rplate("connection board", (xc0 + 14.0, y0 + 10.0,
                                                       zf + ph),
                                 (1, 0, 0), (0, 1, 0),
                                 rect(0, 2.0, 0, y1 - y0 - 20.0), 95.0, 1.0,
                                 look=GREEN_PCB), mass_g=150.0))
        for k, yy in enumerate((y0 + 40.0, y0 + 90.0, y0 + 140.0)):
            D.body(I, dict(SH.rev(f"DC link capacitor {k + 1}",
                                  ((xc0 + xc1) / 2.0 + 6.0, yy, zf + ph),
                                  (0, 0, 1), [(0.0, 0.0), (11.0, 0.0),
                                              (11.0, 58.0, 1.5), (0.0, 58.0)],
                                  look=SH.BLUE), mass_g=150.0))
        # the power terminals the cables land on: the DC link's (rear end,
        # outboard), each channel's motor phases (I2's at the rear end, I1's
        # on its outboard side)
        for nm_, xs_, ys_, zs_ in (
                ("DC terminal block", (INV_X[1] - 19.5, INV_X[1] - 1.5),
                 (yc + 56.0, yc + 88.0), (zf + ph + 24.0, zf + ph + 70.0)),
                ("I2 phase terminals", (INV_X[1] - 19.5, INV_X[1] - 1.5),
                 (yc + 22.0, yc + 50.0), (zf + ph + 2.0, zf + ph + 22.0)),
                ("I1 phase terminals", (INV_X[0] + 35.0, INV_X[0] + 65.0),
                 (yc + INV["w"] / 2 - 15.0, yc + INV["w"] / 2),
                 (zf + ph + 72.0, zf + ph + 100.0))):
            D.body(I, dict(SH.rplate(nm_, (xs_[0], ys_[0], zs_[0]), (1, 0, 0),
                                     (0, 1, 0), rect(0, xs_[1] - xs_[0], 0,
                                                     ys_[1] - ys_[0]),
                                     zs_[1] - zs_[0], 2.0, look=SH.BLACK),
                           mass_g=20.0))
        for b_ in SH.rect_connector("X08 logic connector",
                                    ((xc0 + xc1) / 2.0, y0 + 20.0, zt - 20.0),
                                    (0, 0, 1), 22.0, 12.0, 20.0, up=(1, 0, 0)):
            D.body(I, dict(b_, mass_g=20.0))
    # --- lid (Al, TS side) and its insulator (FR4, driver side) -------------
    yl = 262.0
    lid_poly = rect(x0 - 3.0, 1171.0, -yl, yl)   # 0.5 over the front
    #                                               plate's top (T 4.8.6)
    # the MH plane's low V legs cross the lid's plane obliquely: an
    # obround round each (tube 25.4 across x, 34.7 along y there)
    v_hole = [slot(1153.0, s * 193.5, 30.0, 48.0) for s in (1, -1)]
    lid_screws = [(x0 + wt + fl_w / 2, s * yy) for s in (1, -1)
                  for yy in (60.0, 160.0)]
    lid_screws += [(xx, 0.0) for xx in (870.0, 990.0, 1100.0)]
    hl = [(a, b, HOLE["M5"]) for a, b in lid_screws]
    L1 = "TS bay lid (aluminium)"
    L2 = "TS bay lid insulator (FR4)"
    D.part(L1, "aluminum_6061_t6", made("sheet", "1 mm 5052, laser-cut"),
           sheet={"material": "aluminum_6061_t6", "gauge": "1mm"})
    D.part(L2, "fr4", made("machined", "1.5 mm FR4 (UL94 V-0), routed; "
           "drawing"), drawing=True)
    D.body(L1, plate("lid", (0, 0, zl), (1, 0, 0), (0, 1, 0), lid_poly,
                     ENC["lid"], hl + v_hole))
    D.body(L2, plate("lid insulator", (0, 0, zl + ENC["lid"]), (1, 0, 0),
                     (0, 1, 0), lid_poly, ENC["fr4"], hl + v_hole))
    ztop = zl + ENC["lid"] + ENC["fr4"]
    lid_grommets(D, g, zl, ztop)
    # holes through the flange / rib under the lid's screws
    D._lid_screws = lid_screws
    D._lid_top = ztop
    for a, b in lid_screws:
        grip = ENC["fr4"] + ENC["lid"] + fl_t
        D.bolt((a, b, ztop), (0, 0, -1), grip, why="TS bay lid to the "
               "enclosure's flange")
    # cut the flange/rib holes: rebuild them as plates
    E_b = D.parts[E]["bodies"]
    E_b[:] = [b_ for b_ in E_b if b_["name"] not in ("flange front",
                                                     "centre rib")]
    fh = [(a - (x0 + wt), b + (yo - wt), HOLE["M5"]) for a, b in lid_screws
          if a < x0 + wt + fl_w]
    D.body(E, plate("flange front", (x0 + wt, -yo + wt, zl - fl_t),
                    (1, 0, 0), (0, 1, 0), rect(0, fl_w, 0, 2 * (yo - wt)),
                    fl_t, fh))
    rh = [(a - INV_X[0], b + 6.0, HOLE["M5"]) for a, b in lid_screws
          if b == 0.0]
    D.body(E, plate("centre rib", (INV_X[0], -6.0, zl - fl_t), (1, 0, 0),
                    (0, 1, 0), rect(0, INV_X[1] - INV_X[0], 0, 12.0), fl_t,
                    rh))
    # --- the front plate (FR4 ahead, Al behind), on the enclosure's front
    F1 = "TS bay front plate (aluminium)"
    F2 = "TS bay front plate insulator (FR4)"
    D.part(F1, "aluminum_6061_t6", made("sheet", "0.5 mm 5052"),
           sheet={"material": "aluminum_6061_t6", "gauge": "0.5mm"})
    D.part(F2, "fr4", made("machined", "1.5 mm FR4; drawing"),
           drawing=True)
    yf = 259.0
    fz0, fz1 = 42.5, zl
    fscrews = [(s * yy, zz) for s in (1, -1)
               for yy, zz in ((40.0, 110.0), (40.0, 180.0), (180.0, 190.0))]
    D._front = {"x": x0 - 0.5, "screws": fscrews, "pass": []}
    D._front_poly = rect(-yf, yf, fz0, fz1)
    return {"ztop": ztop, "ears": ears}


def front_plate(D, g):
    """Built after the routes that pass it, so their holes are cut."""
    F1 = "TS bay front plate (aluminium)"
    F2 = "TS bay front plate insulator (FR4)"
    x0 = ENC["x"][0]
    xa = x0 - 0.5                     # Al's TS face, 0.5 off the wall
    holes = [(y, z, HOLE["M5"]) for y, z in D._front["screws"]]
    holes += [(y, z, d) for y, z, d in D._front["pass"]]
    # plane x: u = +y, n = -x for the Al (extruded forward 0.5), the FR4
    # ahead of it
    D.body(F1, plate("front plate Al", (xa, 0, 0), (0, -1, 0), (0, 0, 1),
                     [(-a, b) for a, b in D._front_poly],
                     0.5, [(-a, b, d) for a, b, d in holes]))
    D.body(F2, plate("front plate FR4", (xa - 0.5, 0, 0), (0, -1, 0),
                     (0, 0, 1), [(-a, b) for a, b in D._front_poly],
                     1.5, [(-a, b, d) for a, b, d in holes]))
    for y, z in D._front["screws"]:
        D.bolt((xa - 2.0, y, z), (1, 0, 0), 2.0 + 0.5 + ENC["wall"],
               why="front plate to the enclosure's front wall")


def enclosure_walls(D):
    """The walls, last: the routes put their glands' holes in them."""
    e = D._enc
    E, x0, x1, yo, zf, zl = e["E"], e["x0"], e["x1"], e["yo"], e["zf"], \
        e["zl"]
    wt = ENC["wall"]
    H = D._enc_wall_holes
    h = zl - zf
    fs = [(y, z, HOLE["M5"]) for y, z in D._front["screws"]]
    D.body(E, plate("wall front", (x0, 0, zf), (0, 1, 0), (0, 0, 1),
                    rect(-yo, yo, 0, h), wt,
                    [(y, z - zf, d) for y, z, d in fs + H["front"]]))
    D.body(E, plate("wall rear", (x1 - wt, 0, zf), (0, 1, 0), (0, 0, 1),
                    rect(-yo, yo, 0, h), wt,
                    [(y, z - zf, d) for y, z, d in H["rear"]]))
    for side, s in (("left", 1.0), ("right", -1.0)):
        o = (x0 + wt, yo if s > 0 else -yo + wt, zf)
        D.body(E, plate(f"wall {side}", o, (1, 0, 0), (0, 0, 1),
                        rect(0, x1 - x0 - 2 * wt, 0, h), wt,
                        [(x - x0 - wt, z - zf, d) for x, z, d in H[side]]))


LID_GROMMET = "Firewall grommet (TS bay lid, main hoop V legs)"
# the measuring points' sockets (EV 4.7): one part per order code
TSMP_SOCKET = "TS measuring point socket (Staubli SLB4-F/N-X, red)"
GND_SOCKET = "GND measuring point socket (Staubli SLB4-F/N-X, black)"


def lid_grommets(D, g, z0, z1):
    """The TS bay lid's obround holes round the main hoop plane's low V
    legs (T 4.8.5: a firewall's pass-through sealed), each filled by a
    moulded silicone grommet: the lid's hole outside, the tube itself
    inside (its bore cut by the tube's own section, so it seals on it: a
    bore 0.15 mm off the tube, a polygon round its ellipses, left a sliver
    one line from the HV DC cables passed, T 4.8.2). Lines from the TS
    bay's cables passed the 2-7 mm round the tube. Records the legs as
    members the firewall is cut round (fs_sight: D["firewall_members"])."""
    D.part(LID_GROMMET, "rubber", bought(
        "generic", "silicone (VMQ) grommet, cut to the lid's 30 x 48 "
        "obround outside and the tube's oblique section inside", None, None,
        "moulded to the drawing's two outlines (a silicone moulder's "
        "one-off); 2.5 mm, the lid's thickness", verified=False))
    for s_, mn in ((1, "MH plane low V L"), (-1, "MH plane low V R")):
        m = member(g, mn)
        a_, b_ = (np.asarray(m["points"][i], float) for i in (0, -1))
        outer = slot(1153.0, s_ * 193.5, 30.0, 48.0)[3]
        gb = plate(f"grommet {mn}", (0.0, 0.0, z0), (1, 0, 0), (0, 1, 0),
                   outer, z1 - z0, [])
        # the tube's straight through the lid, past both faces
        ext = [a_ + (b_ - a_) * (z - a_[2]) / (b_[2] - a_[2])
               for z in (z0 - 20.0, z1 + 20.0)]
        gb["cut_pipes"] = [([[float(v) for v in q] for q in ext],
                            float(m["od"]))]
        D.body(LID_GROMMET, gb)
        D.joint("clamp", (LID_GROMMET, (1168.0, s_ * 193.5,
                                        (z0 + z1) / 2.0), "plane", None,
                          (1, 0, 0)),
                ("TS bay lid (aluminium)", (1168.0, s_ * 193.5,
                                            (z0 + z1) / 2.0), "plane",
                 None, (-1, 0, 0)),
                f"the lid's grommet round {mn} (pressed into its hole)")
    D._firewall_members_extra = ["MH plane low V L", "MH plane low V R"]


def _hull2(pts):
    """The convex hull of 2D points, counter-clockwise."""
    P = sorted(set(pts))

    def half(seq):
        h = []
        for p in seq:
            while len(h) >= 2 and ((h[-1][0] - h[-2][0]) * (p[1] - h[-2][1])
                                   - (h[-1][1] - h[-2][1])
                                   * (p[0] - h[-2][0])) <= 0:
                h.pop()
            h.append(p)
        return h
    lo, hi = half(P), half(P[::-1])
    return lo[:-1] + hi[:-1]


def unit_bodies(nm, o, size):
    """The LV plate's units as their datasheets draw them, on their base
    at o (the min corner), size (x, y, z)."""
    x, y, z = map(float, o)
    lx, ly, lz = size
    out = []
    if nm.startswith("VCU"):
        # AEM VCU200: a black anodised die-cast case, ribbed lid, its two
        # sealed connectors on the +x end (the harness side)
        out.append(SH.rplate("case", (x, y, z), (1, 0, 0), (0, 1, 0),
                             rect(0, lx, 0, ly), lz - 6.0, 8.0,
                             look=SH.ANOD_BLACK))
        out.append(SH.rplate("lid", (x + 3.0, y + 3.0, z + lz - 6.0),
                             (1, 0, 0), (0, 1, 0),
                             rect(0, lx - 6.0, 0, ly - 6.0), 4.0, 6.0,
                             look=SH.ANOD_BLACK))
        for k in range(5):
            out.append(SH.rplate(f"rib {k + 1}", (x + 18.0 + k * 22.0,
                                                  y + 15.0, z + lz - 2.0),
                                 (1, 0, 0), (0, 1, 0),
                                 rect(0, 4.0, 0, ly - 30.0), 2.0, 1.5,
                                 look=SH.ANOD_BLACK))
        for k, yc in enumerate((y + ly * 0.27, y + ly * 0.73)):
            out += SH.rect_connector(f"connector {k + 1}",
                                     (x + lx, yc, z + lz / 2.0), (1, 0, 0),
                                     62.0, 22.0, 34.0, up=(0, 0, 1))
    elif nm.startswith("DC-DC"):
        # MEAN WELL SD-25: the perforated steel case, its terminal block
        # on the +x end
        out.append(SH.rplate("case", (x, y, z), (1, 0, 0), (0, 1, 0),
                             rect(0, lx - 12.0, 0, ly), lz, 1.5,
                             look=SH.ZINC))
        for k in range(6):
            out.append(SH.rplate(f"vent {k + 1}", (x + 10.0 + 9.0 * k,
                                                   y + 8.0, z + lz),
                                 (1, 0, 0), (0, 1, 0),
                                 rect(0, 4.0, 0, ly - 16.0), 0.4, 1.8,
                                 look=SH.BLACK))
        out.append(SH.rplate("terminal block", (x + lx - 12.0, y + 3.0, z),
                             (1, 0, 0), (0, 1, 0), rect(0, 12.0, 0, ly - 6.0),
                             lz * 0.6, 1.0, look=SH.BLACK))
        for k in range(5):
            out.append(SH.rev(f"terminal screw {k + 1}",
                              (x + lx - 6.0, y + 7.0 + k * (ly - 14.0) / 4,
                               z + lz * 0.6), (0, 0, 1),
                              [(0.0, 0.0), (2.6, 0.0), (2.6, 1.6),
                               (0.0, 1.6)], look=SH.ZINC))
    elif nm.startswith("LV fuse"):
        # Blue Sea 5045: the black base, its four blade fuses in a row,
        # its clear cover
        out.append(SH.rplate("base", (x, y, z), (1, 0, 0), (0, 1, 0),
                             rect(0, lx, 0, ly), 12.0, 4.0, look=SH.BLACK))
        cols = [SH.RED, SH.BLUE, SH.YELLOW, SH.GREEN]
        for k in range(4):
            out.append(SH.rplate(f"fuse {k + 1}", (x + 10.0 + k * 19.0,
                                                   y + ly / 2.0 - 2.5,
                                                   z + 12.0),
                                 (1, 0, 0), (0, 1, 0), rect(0, 15.0, 0, 5.0),
                                 min(18.0, lz - 15.0), 1.0, look=cols[k]))
        out.append(SH.rplate("cover", (x + 2.0, y + 2.0, z + lz - 3.0),
                             (1, 0, 0), (0, 1, 0),
                             rect(0, lx - 4.0, 0, ly - 4.0), 3.0, 4.0,
                             look={"color": [0.55, 0.6, 0.62],
                                   "roughness": 0.08, "metallic": 0.0}))
    elif nm.startswith(("BSPD", "Shutdown circuit")):
        # a printed PETG box round the team's board: rounded, its lid
        # inset, the board's sealed connector on the +x end
        out.append(SH.rplate("box", (x, y, z), (1, 0, 0), (0, 1, 0),
                             rect(0, lx, 0, ly), lz - 2.0, 5.0,
                             look=SH.SATIN_BLACK))
        out.append(SH.rplate("lid", (x + 2.0, y + 2.0, z + lz - 2.0),
                             (1, 0, 0), (0, 1, 0),
                             rect(0, lx - 4.0, 0, ly - 4.0), 2.0, 3.5,
                             look=SH.BLACK))
        out += SH.rect_connector("connector", (x + lx, y + ly / 2,
                                               z + lz / 2 - 2.0),
                                 (1, 0, 0), 30.0, 13.0, 22.0, up=(0, 0, 1))
    elif nm.startswith("Inertia"):
        # Sensata's crash sensor: a round housing on a square flange, the
        # red reset button on top, its connector on the side
        out.append(SH.rplate("flange", (x, y, z), (1, 0, 0), (0, 1, 0),
                             rect(0, lx, 0, ly), 4.0, 6.0, look=SH.BLACK))
        out.append(SH.rev("housing", (x + lx / 2, y + ly / 2, z + 4.0),
                          (0, 0, 1), [(0.0, 0.0), (24.0, 0.0),
                                      (24.0, lz - 16.0, 3.0),
                                      (16.0, lz - 12.0), (0.0, lz - 12.0)],
                          look=SH.BLACK))
        out.append(SH.rev("reset button", (x + lx / 2, y + ly / 2,
                                           z + lz - 8.0), (0, 0, 1),
                          [(0.0, -0.5), (9.0, -0.5), (9.0, 8.0, 2.0),
                           (0.0, 8.0)], look=SH.RED))
        out += SH.rect_connector("connector", (x + lx / 2 + 24.0,
                                               y + ly / 2, z + 20.0),
                                 (1, 0, 0), 16.0, 12.0, 20.0, up=(0, 0, 1))
    else:
        raise SystemExit(f"unit_bodies: no shape for {nm}")
    return out


# ---------------------------------------------------------------------------
LVB = {"x": (842.0, 1110.0), "y": (199.5, 255.5), "wall": 2.0,
       "cells": "8s5p, 40 x A123 ANR26650M1B, axes along x: 4 slices of "
                "2 x 5"}


def lv_battery(D, g):
    """The LV battery in the TS bay's left side (T 4.8.1: behind a
    firewall; T 11.7.2: inside the RPE), on two feet bolted to tabs on the
    left lower rail."""
    rail = member(g, "Lower rail L")
    zb = ENC["z0"] + ENC["floor"]          # on the feet
    (x0, x1), (y0, y1) = LVB["x"], LVB["y"]
    zt = zb + 134.0
    assert zt < ENC["lid_z"] - 1.0, zt
    C = "LV battery case"
    D.part(C, "aluminum_6061_t6", made("weldment", "2 mm 5052 box, "
           "welded, a bolted lid; main fuse and the cell monitor inside; "
           "drawing"), drawing=True)
    w = LVB["wall"]
    for nm, xs, ys, zs in (
            ("case bottom", (x0, x1), (y0, y1), (zb, zb + w)),
            ("case top", (x0, x1), (y0, y1), (zt - w, zt)),
            ("case front", (x0, x0 + w), (y0, y1), (zb + w, zt - w)),
            ("case rear", (x1 - w, x1), (y0, y1), (zb + w, zt - w)),
            ("case inner", (x0 + w, x1 - w), (y0, y0 + w), (zb + w, zt - w)),
            ("case outer", (x0 + w, x1 - w), (y1 - w, y1),
             (zb + w, zt - w))):
        D.body(C, box(nm, xs, ys, zs))
    cells = "LV battery cells (A123 ANR26650M1B, 8s5p)"
    cm = SC.LFP_CELL["mass_g"] * 40
    D.part(cells, "aluminum_6061_t6", bought(
        "A123 Systems / Lithium Werks", "ANR26650M1B (300832-001), 40 "
        "cells", cm, "https://www.lithiumwerks.com/wp-content/uploads/2022/"
        "08/26650-Power-Cell-080322.pdf", "the 40 cells, 26 x 65 each "
        "(76.0 g each, catalogue)"), mass_g=cm)
    # the 40 cells as they lie: four slices along x, each 2 x 5 (axes
    # along x), A123's 26 x 65 can
    rc = 12.95
    for sl in range(4):
        xa = x0 + w + 1.0 + sl * 66.0
        for iy in range(2):
            for iz in range(5):
                c = (y0 + w + rc + iy * 2 * rc, zb + w + rc + iz * 2 * rc)
                D.body(cells, dict(SH.rev(
                    f"cell {sl + 1}.{iy + 1}.{iz + 1}", (xa, c[0], c[1]),
                    (1, 0, 0), [(0.0, 0.0), (rc, 0.0, 0.8), (rc, 65.0, 0.8),
                                (0.0, 65.0)], look=SH.GREEN),
                    mass_g=SC.LFP_CELL["mass_g"]))
    # feet on tabs on the rail
    FT = "LV battery feet"
    D.part(FT, "aluminum_6061_t6", made("sheet", "3 mm 6061, laser-cut"),
           sheet={"material": "aluminum_6061_t6", "gauge": "3mm"})
    TB = "LV battery tabs (frame weld-on)"
    D.part(TB, "steel", made("sheet", "4 mm steel"),
           sheet={"material": "steel", "gauge": "4mm"})
    for xf0 in (x0 + 12.0, 1060.0):     # the rear one clear of the
        #                                    enclosure's rear ear (1118)
        yr = y_on(rail, xf0)[1]
        m = tab(D, g, TB, "Lower rail L", (xf0, yr, 80.0), (0, 0, 1),
                [-19.0], t=zb - 3.0 - (55.0 + 12.7 + WELD_GAP),
                size="M5", name=f"tab x {xf0:.0f}")
        hp = m["holes"][0]
        xf, yh = float(hp[0]), float(hp[1])
        D.body(FT, plate(f"foot x {xf:.0f}", (xf - 12.0, y0, zb - 3.0),
                         (1, 0, 0), (0, 1, 0),
                         rect(0, 24.0, 0, yh + 7.0 - y0), 3.0,
                         [(12.0, yh - y0, HOLE["M5"])]))
        D.bolt((xf, yh, zb), (0, 0, -1), 3.0 + m["t"],
               why="LV battery foot to its rail tab")
        # foot to the case bottom: two M4 into the bottom (rivnuts)
    # the feet are welded to the case: say so by touching (a weld joint
    # once the app has one)
        D.joint("weld", ("LV battery feet", (xf, (y0 + y1) / 2, zb), "plane",
                         None, (0, 0, 1)),
                ("LV battery case", (xf, (y0 + y1) / 2, zb), "plane", None,
                 (0, 0, -1)), "the feet welded to the case's bottom")
    cb = (x0 + w + 31.0, y0 + w + 12.95, zb + w)
    D.joint("bond", (cells, cb, "cylinder", 12.95, None),
            (C, cb, "plane", None, (0, 0, 1)),
            "the cells bonded in their holders (and strapped) into the "
            "case")
    return {"x": (x0, x1), "y": (y0, y1), "z": (zb, zt)}


# ---------------------------------------------------------------------------
def lv_plate(D, g):
    """The LV electronics on a plate over the TS bay's lid, under the seat's
    back (cockpit side: LV parts need no firewall; the battery does)."""
    P = "LV electronics plate"
    D.part(P, "aluminum_6061_t6", made("sheet", "2 mm 6061, laser-cut"),
           sheet={"material": "aluminum_6061_t6", "gauge": "2mm"})
    SP = "Spacer 10 x 5 (LV plate)"
    D.part(SP, "aluminum_6061_t6", made("turned", "6061 bar, drilled 5.5; "
           "drawing"), drawing=True)
    # (its front edge 4 mm further forward than the round before, the front
    # spacer with it, so the VCU's flange at x 936 clears the spacer's
    # screw head)
    # (21 mm further forward than the round before, the VCU and the front
    # spacer with it: the VCU's plug faced the firewall 64 mm short of it,
    # and the loom's leg off it ran 0.05 mm off the firewall's FR4)
    x0, x1, yy = 903.0, 1135.0, 200.0
    z0 = D._lid_top + 5.0
    pts = [LV_FRONT_SPACER, (1131.0, 150.0), (1131.0, -150.0)]
    comps = []
    # (name, part, source, x, y, size x,y,z, mass g, mount holes along)
    VCU = ("VCU (AEM VCU200)", bought(
        "AEM Performance Electronics", "30-8000 (VCU200)", 540.0,
        "https://documents.aemelectronics.com/techlibrary_aemev_vcu200_"
        "product_description_revg.pdf", "envelope 210 x 137.5 x 37.2 mm "
        "(product description); mass from a retailer's 1.2 lb"),
        (915.0, -200.0), (137.5, 210.0, 37.2), 540.0)
    DCDC = ("DC-DC 24-12 V (for the VCU and the dash)", bought(
        "MEAN WELL", "SD-25B-12", None, "https://www.meanwell.com/Upload/"
        "PDF/SD-25/SD-25-SPEC.PDF", "MEAN WELL's spec: 99 x 97 x 36 "
        "(case 905), holes 89 x 55.5; 0.38 kg packed; the VCU200 and the "
        "AiM dash take 9-16 V",
        verified=True), (919.0, 20.0), (99.0, 97.0, 36.0),
        200.0)
    FUSE = ("LV fuse and relay box", bought(
        "Blue Sea Systems", "5045 (ST blade fuse block, 4 circuits; the "
        "6-circuit blocks are 5025/5028/5033)", None,
        "https://www.bluesea.com/ (dimensioned drawing 5045.pdf, "
        "vendor/bluesea_5045/)", "Blue Sea's drawing: 92.5 x 43.8 x 32.5, "
        "#8 screws on 65.1, a 10-32 stud", verified=True),
        (1034.0, 20.0), (92.5, 43.8, 32.5), 200.0)
    BSPD = ("BSPD (standalone board)", made(
        "printed", "PETG housing for the team's BSPD board (T 11.6: "
        "standalone, non-programmable); the PCB assembly bought to the "
        "team's drawing"), (919.0, 125.0), (70.0, 55.0, 25.0), 90.0)
    SDCB = ("Shutdown circuit board", made(
        "printed", "PETG housing; SDC relays, the IMD/AMS latches, the "
        "TSAL driver"), (1015.0, 145.0), (70.0, 55.0, 25.0), 90.0)
    INERT = ("Inertia switch (Sensata resettable crash sensor)", bought(
        "Sensata Technologies", "360 deg Resettable Crash Sensor (FS "
        "inertia switch)", None, "https://www.jsae.or.jp/files_publish/page/"
        "527/STJ_resettable-crash-sensor.pdf", "envelope ESTIMATED (60 x "
        "60 x 50 mm); 10 A, trips 8-30 g, manual reset", verified=False),
        (1045.0, 75.0), (60.0, 60.0, 50.0), 150.0)
    items = [VCU, DCDC, FUSE, BSPD, SDCB, INERT]
    zc = z0 + 2.0
    holes = []
    for nm, src, (cx, cy), (lx, ly, lz), mg in items:
        assert cx >= x0 and cx + lx + 0.0 <= x1, nm
        assert abs(cy) <= yy and abs(cy + ly) <= yy, nm
        # a printed housing is PETG round the team's board: the stated
        # mass (housing and PCB assembly) over its envelope, as a bought
        # part's catalogue mass (it weighed as solid aluminium until the
        # mass round, 0.29 kg each)
        printed = src.get("process") == "printed"
        D.part(nm, "plastic_black" if (src["source"] == "bought" and
                                       "VCU" not in nm) or printed
               else "aluminum_6061_t6", src,
               mass_g=mg if src["source"] == "bought" or printed else None,
               print_process=("fdm", "petg") if src.get("process") ==
               "printed" else None)
        # a 2 mm flange under the body, 8 mm proud at the x ends, a hole
        # each end
        hx = [(cx - 4.0, cy + ly / 2), (cx + lx + 4.0, cy + ly / 2)]
        # its base: the housing's mounting flange, an ear at each x end
        ew = min(ly, 22.0)
        fl = [(0.0, (ly - ew) / 2), (8.0, (ly - ew) / 2), (8.0, 0.0),
              (lx + 8.0, 0.0), (lx + 8.0, (ly - ew) / 2),
              (lx + 16.0, (ly - ew) / 2), (lx + 16.0, (ly + ew) / 2),
              (lx + 8.0, (ly + ew) / 2), (lx + 8.0, ly), (8.0, ly),
              (8.0, (ly + ew) / 2), (0.0, (ly + ew) / 2)]
        D.body(nm, SH.rplate("flange", (cx - 8.0, cy, zc), (1, 0, 0),
                             (0, 1, 0), fl, 2.0,
                             [5.0, 0, 0, 2.0, 0, 5.0, 5.0, 0, 2.0, 2.0, 0,
                              5.0],
                             holes=[(a - (cx - 8.0), b - cy, HOLE["M4"])
                                    for a, b in hx]))
        for b_ in unit_bodies(nm, (cx, cy, zc + 2.0), (lx, ly, lz)):
            D.body(nm, b_)
        for a, b in hx:
            holes.append((a, b, HOLE["M4"]))
            D.bolt((a, b, zc + 2.0), (0, 0, -1), 4.0, size="M4", length=8,
                   nut_std="iso4032",
                   why=f"{nm} to the LV plate (a thin nut under it: an LV "
                   "unit's, not a critical fastener, T 10.1.1)")
        top = zc + 2.0 + lz
        assert top < seat_outer_z(cx) - 5.0, (nm, top, seat_outer_z(cx))
        D._lv_tops = dict(getattr(D, "_lv_tops", {}), **{nm: top})
    D.body(P, plate("plate", (0, 0, z0), (1, 0, 0), (0, 1, 0),
                    rect(x0, x1, -yy, yy), 2.0, holes))
    for a, b in pts:
        D.body(SP, cyl(f"spacer {a:.0f} {b:.0f}", (a, b, D._lid_top),
                       (a, b, z0), 5.0))
    D.pattern("systems", {
        "name": "LV plate outer", "owner": P,
        "between": [(SP, "normal", 6.0),
                    ("TS bay lid insulator (FR4)", "normal",
                     5.0 + ENC["fr4"] + 0.5)],
        "mate": "TS bay lid (aluminium)",
        "origin": (1131.0, 0.0, z0), "z": (0.0, 0.0, -1.0),
        "x": (1.0, 0.0, 0.0), "points": [(0.0, -150.0), (0.0, 150.0)],
        "size": "M5", "std": "iso4762", "nut_std": "iso7042",
        "washer_under_nut": True, "owner_depth": 2.5,
        "mate_depth": 5.0 + ENC["fr4"] + ENC["lid"] + 0.5, "head": "owner"})
    D.pattern("systems", {
        "name": "LV plate front spacer", "owner": P,
        "between": [(SP, "normal", 6.0),
                    ("TS bay lid insulator (FR4)", "normal",
                     5.0 + ENC["fr4"] + 0.5),
                    ("TS bay lid (aluminium)", "normal",
                     5.0 + ENC["fr4"] + ENC["lid"] + 0.5)],
        "mate": "Inverter enclosure",
        "origin": (LV_FRONT_SPACER[0], LV_FRONT_SPACER[1], z0),
        "z": (0.0, 0.0, -1.0), "x": (1.0, 0.0, 0.0), "points": [(0.0, 0.0)],
        "size": "M5", "std": "iso4762", "nut_std": "iso7042",
        "washer_under_nut": True, "owner_depth": 2.5,
        "mate_depth": 5.0 + ENC["fr4"] + ENC["lid"] + ENC["flange"][0] + 0.5,
        "head": "owner"})
    return {"z": z0}


# ---------------------------------------------------------------------------
# cooling: two identical circuits, the left one modelled, the right mirrored
RAD = {"x": (410.0, 464.0), "core_x": (412.0, 462.0), "y": (290.0, 444.0),
       "z": (60.0, 352.0), "tank": 26.0}
# a Setrab ProLine STD core 240 long x 154 high x 50 deep (fs_systems_calc
# CORE scales to it: cooling() re-runs it), the end tanks ESTIMATED 26 mm
# (20 until the realism round: too low for the 3/4 in outlet's tail)
FAN = {"x": (512.0, 550.0), "y": (297.0, 437.0), "z": (136.0, 276.0)}
FAN_FLANGE = 4.5     # a 140 x 38 frame's corner flanges (ESTIMATED)
# the header tank's cold fill line, a fraction of its inside (the tilt's
# vents: fs_tilt.vents)
HEADER_FILL = 0.5
# water's density at 20 C and at 100 C (kg/m3, IAPWS): how much the
# circuit's coolant grows from cold to the cap's opening temperature
RHO_20, RHO_100 = 998.2, 958.4
CATCH_CAN_L = 0.5


def catch_can_fill():
    """The catch can's most, as a fraction of it: every litre the circuit's
    coolant grows from 20 to 100 C pushed over the header's cap
    (fs_systems_calc.WATER_L a circuit, one can each)."""
    import fs_systems_calc as SC_
    return SC_.WATER_L * (RHO_20 / RHO_100 - 1.0) / CATCH_CAN_L


# the hoses: silicone (Samco-class, 4 mm wall; the 1/4 in vent line 3 mm),
# their bore and outside, kg/m of hose (1.2 g/cm3) and of water inside
HOSE = {
    "3/4": {"id": 19.0, "od": 27.0, "kg_m": 0.347 + 0.284},
    "1/2": {"id": 12.7, "od": 20.7, "kg_m": 0.252 + 0.127},
    "3/8": {"id": 9.5, "od": 16.5, "kg_m": 0.172 + 0.071},
    "1/4": {"id": 6.35, "od": 12.35, "kg_m": 0.106 + 0.032},
}
HOSE_MAIN = HOSE["1/2"]["od"]
HOSE_BR = HOSE["3/8"]["od"]
CLAMP_G = 12.0          # a worm-drive clamp, 9 mm band (ESTIMATE)


def hose_source(size):
    h = HOSE[size]
    return bought("Samco Sport", f"silicone coolant hose {size} in "
                  f"({h['id']} mm) bore, by the metre", None, None,
                  f"bore {h['id']}, outside {h['od']} (4 mm wall; 3 for "
                  "1/4 in); kg/m of hose and water ESTIMATED",
                  verified=False)


def hose_part(size):
    return f"Coolant hose {size} in"


def fitting(D, part, name, p, d, size, joint_to=None, why=None, look=None,
            length=None, spigot=False):
    """A hose barb for a `size` hose standing out of a port at p along d,
    its bodies into `part`. Returns (root, tip): the hose is drawn on from
    its root (the hex's face) past its tip."""
    h = HOSE[size]
    bodies, root, tip = SH.barb(name, p, d, h["id"], length=length,
                                look=look or SH.ALU, spigot=spigot)
    for b in bodies:
        D.body(part, b)
    # the hose's route starts here
    # (docs/assemblies/routing.md#route-points): at the root, Z out along
    # the barb, straight over the barb and 5 mm past its tip before it may
    # bend; its bore the clamp's band closed on the hose
    fname = f"barb {name}"
    D.frame(part, fname, root, d, h["od"] + 0.5,
            stub_mm=round(float(np.linalg.norm(np.subtract(tip, root))) +
                          5.0, 3))
    D._barbs[_barb_key(root)] = (part, fname)
    return root, tip


def _barb_key(p):
    return tuple(round(float(v), 3) for v in p)


def clamp(D, root, tip, size, d, up=None, part=None, hose_name=None):
    """A worm-drive clamp on a hose's end over its barb (between the root
    and the tip: over the ridges), into the set's part. The bodies of the
    clamps on a wheel motor's hose are listed in D._motor_clamp_bodies:
    T 7.2.3 excepts those hoses, and their clamps with them (fs_sight)."""
    CP = part or "Hose clamps (worm drive)"
    if CP not in D.parts:
        D.part(CP, "stainless_steel", bought(
            "Norma / Mikalor class", "worm-drive hose clamps, 9 mm W4 band, "
            "sized per hose (one part holds the set)", None, None,
            f"~{CLAMP_G:.0f} g each ESTIMATED; each placed at its pose, the "
            "set's mass n x that by override", verified=False), mirror=True)
        D.parts[CP]["n"] = 0
    D.parts[CP]["n"] += 1
    D.parts[CP]["mass_g"] = CLAMP_G * D.parts[CP]["n"]
    c = (np.asarray(root, float) + np.asarray(tip, float)) / 2.0
    for b in SH.hose_clamp_bodies(f"clamp {D.parts[CP]['n']}", c, d,
                                  HOSE[size]["od"], up=up):
        D.body(CP, b)
        if hose_name and "motor" in hose_name:
            if not hasattr(D, "_motor_clamp_bodies"):
                D._motor_clamp_bodies = []
            D._motor_clamp_bodies.append(b["name"])
    return c


def hose(D, name, size, a, da, b, db, via, joint_a=None, joint_b=None,
         bend_r=None, part=None, look=None, lead=None, clamp_up=None,
         stub_a=None, rtype=None, clips_at=()):
    """A hose from barb a (root, tip, out direction) through `via` to
    barb b: drawn on each barb from its root past its tip, clamped there,
    and clamp-jointed to what each barb is on (joint_a / joint_b: the
    part, and its face's point). `rtype`: its route type (the size's
    straight Samco hose by default); `clips_at`: the points where a clip
    will hold it (in order with `via`, as (index into via, point)): on
    the polyline only, the clip is the app's (fs_clips)."""
    (ra, ta), (rb, tb) = a, b
    da, db = unit(da), unit(db)
    # straight off each barb for a bend's length before it turns (else the
    # bend starts on the barb and the bore leaves its axis)
    br_ = bend_r or max(1.5 * HOSE[size]["od"], 16.0)
    la, lb = (lead if isinstance(lead, tuple) else (lead, lead)) \
        if lead is not None else (br_, br_)
    pts = [tuple(ra), tuple(np.asarray(ta) + da * 5.0),
           tuple(np.asarray(ta) + da * (5.0 + la))] + \
        [tuple(map(float, v)) for v in _with_clips(via, clips_at)] + \
        [tuple(np.asarray(tb) + db * (5.0 + lb)),
         tuple(np.asarray(tb) + db * 5.0), tuple(rb)]
    # a point on the straight between its neighbours is no bend (the
    # path's arc through it has no centre): drop it
    keep = [pts[0]]
    for i in range(1, len(pts) - 1):
        u_ = unit(np.subtract(pts[i], keep[-1]))
        w_ = unit(np.subtract(pts[i + 1], pts[i]))
        if float(u_ @ w_) < math.cos(math.radians(4.0)):
            keep.append(pts[i])
    pts = keep + [pts[-1]]
    # the hose itself is the car's route (docs/assemblies/routing.md): from
    # barb a's frame through the via points to barb b's, its shape the
    # app's flexible solve; `pts` above is the generator's polyline of it,
    # for what reads a run before the app builds it (the clips' places,
    # the firewall's holes, the checks over travel)
    t = rtype or coolant_type(D, size)
    if stub_a is not None:      # a longer straight off barb a
        pa, fa = D._barbs[_barb_key(ra)]
        for f in D.parts[pa]["frames"]:
            if f["name"] == fa:
                f["stub_mm"] = float(stub_a)
    nodes = [{"stop": D._barbs[_barb_key(ra)], "name": "from"}] + \
        [{"via": tuple(map(float, v))} for v in via] + \
        [{"stop": D._barbs[_barb_key(rb)], "name": "to"}]
    D.app_route(name, "hose", t, nodes, pts, HOSE[size]["od"],
                source=hose_source(size), mirror=True, slack_pct=0.0)
    for (r_, t_, d_), jt in (((ra, ta, da), joint_a), ((rb, tb, db),
                                                       joint_b)):
        clamp(D, r_, t_, size, d_, up=clamp_up, hose_name=name)
    return pts


def _with_clips(via, clips_at):
    """`via` with each clip's point put in at its index."""
    out = [tuple(map(float, v)) for v in via]
    order = sorted(((k, i, P) for i, (k, P) in enumerate(clips_at)),
                   key=lambda c: (-c[0], -c[1]))
    for k, _, P in order:
        out.insert(k, tuple(map(float, P)))
    return out


def moulded_type(D, size):
    """A moulded silicone hose of `size`: made to the route's shape on a
    mandrel, so its bends are the moulder's, no tighter than Viper
    Performance's moulded 90 deg elbows' centreline radius for the bore
    (their CLR table: 19 mm bore 18 mm). For the short runs between two
    parts fixed to the car (radiator, pump, enclosure, tee), where a
    straight hose's 77 mm radius has no room: a moulded hose does not
    move once fitted, so its shape is the one it was made to."""
    h = HOSE[size]
    clr = VIPER_CLR[size]
    name = "fs_moulded_silicone_" + size.replace("/", "_") + "in"
    D.route_type(name=name, kind="hose", od_mm=h["od"],
                 wall_mm=round((h["od"] - h["id"]) / 2.0, 3),
                 kg_per_m=h["kg_m"], material="rubber", colour="#2a4f9e",
                 min_bend_radius_mm=clr,
                 source=f"Viper Performance moulded silicone hose, "
                 f"{h['id']} mm bore, made to shape: the centreline radius "
                 f"no tighter than their moulded 90 deg elbows' ({clr} mm, "
                 "their CLR table, viperperformance.co.uk E90 elbows); the "
                 "wall and the kg/m (with coolant) the generator's "
                 "ESTIMATE; the CLR read off the sheet")
    return name


# Viper Performance's moulded elbows' centreline radius by bore (their CLR
# table, read off the E90 product page: 19 mm bore 18, 13 mm 16)
VIPER_CLR = {"3/4": 18.0, "1/2": 16.0}


# the coolant hoses' route types: Samco SHL silicone, the generator's
# sizes (HOSE: a 3.5 mm wall on the 3/8 in, 3 on the 1/4 in, where the
# app's built-in Samco entries carry the class's 4 mm), each one's
# minimum bend the Samco sheet's inside radius plus half the outside
# diameter (docs/assemblies/routing.md#route-types); kg/m with coolant
SAMCO_INSIDE_R = {"3/4": 63.5, "1/2": 35.0, "3/8": 25.0}


def coolant_type(D, size):
    h = HOSE[size]
    name = "fs_silicone_" + size.replace("/", "_") + "in"
    t = {"name": name, "kind": "hose", "od_mm": h["od"],
         "wall_mm": round((h["od"] - h["id"]) / 2.0, 3),
         "kg_per_m": h["kg_m"], "material": "rubber", "colour": "#2a4f9e"}
    if size in SAMCO_INSIDE_R:
        t["min_bend_radius_mm"] = SAMCO_INSIDE_R[size] + h["od"] / 2.0
        t["source"] = (f"Samco Sport SHL silicone, {h['id']} mm bore: the "
                       f"sheet's {SAMCO_INSIDE_R[size]} mm inside radius "
                       "plus half the outside diameter; the wall and the "
                       "kg/m (with coolant) the generator's ESTIMATE")
    else:
        t["min_bend_ratio"] = 2.5
        t["source"] = ("Samco Sport SHL silicone, 6.35 mm bore: not on the "
                       "bend sheet the app's library reads; 2.5 x the "
                       "diameter ESTIMATED")
    D.route_type(**t)
    return name


def corner_frame(axle):
    """The left corner's frame in the car at static (the end cap's and
    the motor's: x the car's -x, z the spin axis outboard, y = z x x)."""
    import fs_hardpoints as H
    g = H.corner(axle, H.load()["solution"][axle])
    wc = np.asarray(g["WC"], float)
    lz = unit(g["axis"])
    lx = np.array([-1.0, 0.0, 0.0])
    ly = np.cross(lz, lx)
    return g, wc, lx, ly, lz


def motor_ports(axle):
    """The left motor's end cap's coolant ports and lead gland (car frame,
    static): each its face's point and out direction (inboard)."""
    import corner_mounting as CM
    g, wc, lx, ly, lz = corner_frame(axle)
    u_f = CM.SLEEVE_END - CM.CAP_T
    out = {"g": g, "frame": (wc, lx, ly, lz)}
    (x1, y1), (x2, y2) = CM.port_pts()
    out["front"] = (wc + lx * x1 + ly * y1 + lz * (u_f - CM.PORT_BOSS[1]),
                    -lz)
    out["rear"] = (wc + lx * x2 + ly * y2 + lz * (u_f - CM.PORT_BOSS[1]),
                   -lz)
    # (the lead out of the motor's own gland, in its rear cover's face)
    import fs_corner as FC
    gx, gy = CM.gland_pt()
    # (past the rear cover's adapter plate: the gland's nut stands on it)
    u_g = FC.LAYOUT["motor"][0] - FC.MOTOR["rear_cover"]["len_mm"] - \
        FC.MOTOR["rear_plate"]["len_mm"]
    out["gland"] = (wc + lx * gx + ly * gy + lz * u_g, -lz)
    return out


def cooling(D, g):
    """One circuit: radiator (inlet in the sidepod's front) with its fan
    on a shroud, the pump, the header tank, the catch can; their ports
    (the hoses are plumbing()'s)."""
    (rx0, rx1), (ry0, ry1), (rz0, rz1) = RAD["x"], RAD["y"], RAD["z"]
    tk = RAD["tank"]
    R = "Radiator"
    D.part(R, "aluminum_6061_t6", bought(
        "Setrab", "ProLine STD, core 240 x 154 x 50 (custom length within "
        "the STD range 210-280 x 154-294), welded hose tails 3/4 in "
        "(outlet) and 1/2 in (inlet)", 1450.0,
        "https://www.setrab.com/products-overview/proline-std-cooler/",
        "the core block, the two end tanks (rounded ends), the hose tails "
        "and the lugs; the end tanks' size and the mass (1.1 kg dry + "
        "0.35 L water) ESTIMATED. Setrab's catalogue (vendor/"
        "setrab_proline/): series 6, 50 deep, the end tanks ~32.5 wide "
        "(drawn 20), M22 ports; no 154 mm core height in the series (122: "
        "50-616, 1.04 kg; 146: 50-619, 1.20 kg)", verified=False),
        mirror=True, mass_g=1450.0)
    D.body(R, box("core", RAD["core_x"], (ry0 + 3.0, ry1 - 3.0),
                  (rz0 + tk, rz1 - tk)))
    D.parts[R]["bodies"][-1]["look"] = {"color": [0.25, 0.25, 0.26],
                                        "roughness": 0.7, "metallic": 0.8}
    for side, y0 in (("in", ry0), ("out", ry1 - 3.0)):
        D.body(R, box(f"core side plate {side}", RAD["core_x"],
                      (y0, y0 + 3.0), (rz0 + tk, rz1 - tk)))
    sh = []              # the shroud's screws into the tanks
    for zz in (rz0 + tk / 2, rz1 - tk / 2):
        for yy in (ry0 + 50.0, ry1 - 50.0):
            sh.append((yy, zz))
    # each tank's rear face tapped M5 10 deep for the shroud's screws
    # (bosses welded inside the tank: the envelope is solid)
    for nm, z0 in (("bottom tank", rz0), ("top tank", rz1 - tk)):
        hs = [(yy - ry0, zz - z0, "M5", 10.0) for yy, zz in sh
              if z0 <= zz <= z0 + tk]
        D.body(R, SH.rplate(nm, (rx0, ry0, z0), (0, 1, 0), (0, 0, 1),
                            rect(0, ry1 - ry0, 0, tk), rx1 - rx0, 7.0,
                            taps=hs, look=SH.ALU))
    # the hose tails welded on the tanks' rear faces
    p_in = np.array([rx1, ry1 - 14.0, rz1 - tk / 2])
    p_out = np.array([rx1, ry0 + 30.0, rz0 + 11.0])  # low: its hose
    #                                    under the shroud's bottom
    D._cool = {}
    # (each tail through its hole in the shroud's flange, its collar on
    # the flange's face)
    sf = np.array([3.0, 0.0, 0.0])
    D._cool["rad_in"] = fitting(D, R, "inlet tail", p_in + sf, (1, 0, 0),
                                "1/2",
                                spigot=True)
    D._cool["rad_out"] = fitting(D, R, "outlet tail", p_out + sf, (1, 0, 0),
                                 "3/4", spigot=True)
    # the header tank's line into the outlet tank (it feeds the pump's
    # suction through the tank)
    p_hd = np.array([rx1, ry1 - 10.0, rz0 + tk / 2])
    D._cool["rad_header"] = fitting(D, R, "header tail", p_hd + sf,
                                    (1, 0, 0),
                                    "1/4", spigot=True)
    # lugs: 3 mm plates in the radiator's inboard face plane, past the
    # tanks fore and aft, bolted through a spacer to tabs on the frame
    TB = "Radiator tabs (frame weld-on)"
    D.part(TB, "steel", made("sheet", "3 mm steel"), mirror=True,
           sheet={"material": "steel", "gauge": "3mm"})
    SPC = "Spacer 10 (radiator)"
    D.part(SPC, "aluminum_6061_t6", made("turned", "6061 bar, drilled 6.6; "
           "drawing"), drawing=True, mirror=True)
    yl = ry0 - 3.0                         # lug's inboard face
    for (mn, zz) in (("Lower rail L", 74.0), ("SIS upper L", rz1 - 6.0)):
        for xx in (rx0 - 10.0, rx1 + 10.0):
            m = member(g, mn)
            Q, _ = closest_on(m, (xx, 260.0, zz))
            hbv = (zz - Q[2])
            tb = tab(D, g, TB, mn, (xx, Q[1], Q[2]), (0, 1, 0), [-hbv],
                     size="M6", name=f"tab {mn} x {xx:.0f}")
            hp = tb["holes"][0]
            gap = yl - float(hp[1])
            D.body(R, SH.rplate(f"lug x {xx:.0f} z {zz:.0f}",
                                (xx - 9.0, yl, zz - 10.0), (0, 0, 1),
                                (1, 0, 0), rect(0, 20.0, 0, 18.0), 3.0,
                                radii=[0.0, 0.0, 0.0, 0.0],
                                holes=[(10.0, 9.0, HOLE["M6"])]))
            if gap > 0.3:
                D.body(SPC, cyl(f"spacer {mn} {xx:.0f}", (hp[0], hp[1],
                                                         hp[2]),
                                (hp[0], yl, hp[2]), 5.0, HOLE["M6"] / 2))
            D.bolt((hp[0], yl + 3.0, hp[2]), (0, -1, 0),
                   3.0 + max(gap, 0.0) + tb["t"], size="M6", both=True,
                   why=f"radiator lug to its tab on {mn}")
    # the fan's shroud (CFRP layup) on the tanks, the fan on its rear plate
    SH_ = "Radiator fan shroud"
    D.part(SH_, "carbon_fibre", made("layup", "2 mm CFRP, wet layup on a "
           "printed tool (T 7.2.7: rated > 100 C); drawing"), drawing=True,
           mirror=True)
    fx0, fx1 = FAN["x"]
    for nm, z0 in (("bottom flange", rz0), ("top flange", rz1 - tk)):
        hs = [(yy - ry0, zz - z0, HOLE["M5"]) for yy, zz in sh
              if z0 <= zz <= z0 + tk]
        for port, dh in (((p_out, 21.5), (p_hd, 10.0)) if z0 == rz0
                         else ((p_in, 17.0),)):
            hs.append((port[1] - ry0, port[2] - z0, dh))
        D.body(SH_, plate(nm, (rx1, ry0, z0), (0, 1, 0), (0, 0, 1),
                          rect(0, ry1 - ry0, 0, tk), 3.0, hs))
    zc0, zc1 = rz0 + tk, rz1 - tk
    D.body(SH_, box("side in", (rx1, fx0), (ry0, ry0 + 2.0), (zc0, zc1)))
    # the outboard side carries the hoses' P-clips (holes cut by them)
    D._shroud_out = {"x": (rx1, fx0), "y": ry1, "z": (zc0, zc1),
                     "holes": []}
    D.body(SH_, box("bottom", (rx1 + 3.0, fx0), (ry0 + 2.0, ry1 - 2.0),
                    (zc0, zc0 + 2.0)))
    D.body(SH_, box("top", (rx1 + 3.0, fx0), (ry0 + 2.0, ry1 - 2.0),
                    (zc1 - 2.0, zc1)))
    fc = ((FAN["y"][0] + FAN["y"][1]) / 2, (FAN["z"][0] + FAN["z"][1]) / 2)
    fh = [(fc[0] + dy, fc[1] + dz) for dy in (-62.25, 62.25)
          for dz in (-62.25, 62.25)]
    D.body(SH_, plate("rear plate", (fx0 - 3.0, ry0, zc0), (0, 1, 0),
                      (0, 0, 1), rect(0, ry1 - ry0, 0, zc1 - zc0), 3.0,
                      [(fc[0] - ry0, fc[1] - zc0, 136.0)]
                      + [(a - ry0, b - zc0, HOLE["M4"]) for a, b in fh]))
    for yy, zz in sh:
        D.bolt((rx1 + 3.0, yy, zz), (-1, 0, 0), 3.0, nut=False, length=12,
               both=True, why="shroud flange into the radiator tank")
    FN = "Radiator fan (San Ace 140, 24 V)"
    D.part(FN, "plastic_black", bought(
        "Sanyo Denki", "9GV1424P1G001", 630.0,
        "https://products.sanyodenki.com/en/sanace/dc/dc-fan/"
        "9GV1424P1G001/", "140 x 140 x 38 mm, 24 V, 55.2 W, 8.8 m3/min, "
        "640 Pa (catalogue): the frame with its venturi and corner "
        "flanges, the hub on its four struts, seven blades"), mirror=True,
        mass_g=630.0)
    fyc, fzc = fc
    # the frame as moulded: a flange at each face with the corner holes
    # and the venturi's wall between, the corners open (a screw holds a
    # flange each, its nut in the corner: a solid 38 mm block took one
    # screw through the lot, longer than an M4 is made)
    for nm_, x_ in (("inlet flange", fx0), ("outlet flange",
                                            fx1 - FAN_FLANGE)):
        D.body(FN, SH.rplate(nm_, (x_, FAN["y"][0], FAN["z"][0]),
                             (0, 1, 0), (0, 0, 1), rect(0, 140.0, 0, 140.0),
                             FAN_FLANGE, 6.0,
                             holes=[(a - FAN["y"][0], b - FAN["z"][0],
                                     HOLE["M4"]) for a, b in fh]
                             + [(70.0, 70.0, 134.0)], look=SH.BLACK))
    D.body(FN, SH.rev("venturi", (fx0 + FAN_FLANGE, fyc, fzc), (1, 0, 0),
                      [(67.0, 0.0), (70.0, 0.0),
                       (70.0, fx1 - fx0 - 2 * FAN_FLANGE),
                       (67.0, fx1 - fx0 - 2 * FAN_FLANGE)], look=SH.BLACK))
    D.body(FN, SH.rev("hub", (fx0 + 2.0, fyc, fzc), (1, 0, 0),
                      [(0.0, 0.0), (29.0, 0.0, 2.0), (29.0, 34.0, 2.0),
                       (0.0, 34.0)], look=SH.BLACK))
    for k in range(4):                 # the struts on the outlet side
        a = math.radians(45.0 + 90.0 * k)
        u = np.array([0.0, math.cos(a), math.sin(a)])
        v = np.array([1.0, 0.0, 0.0])
        D.body(FN, plate(f"strut {k + 1}",
                         np.array([fx1 - 6.0, fyc, fzc]) + u * 27.0
                         - np.cross(v, u) * 2.0, u, v,
                         rect(0, 41.0, 0, 6.0), 4.0))
    for k in range(7):                 # the blades, 20 deg to the plane
        a = 2 * math.pi * k / 7
        u = np.array([0.0, math.cos(a), math.sin(a)])
        w = np.array([0.0, -math.sin(a), math.cos(a)])
        tw = math.radians(20.0)
        vv = math.cos(tw) * w + math.sin(tw) * np.array([1.0, 0.0, 0.0])
        D.body(FN, SH.rplate(f"blade {k + 1}",
                             np.array([fx0 + 18.0, fyc, fzc]) + u * 28.0
                             - vv * 16.0, u, vv,
                             [(0, 0), (38.0, -4.0), (38.0, 34.0),
                              (0, 32.0)], 1.5, radii=[0, 8.0, 8.0, 0],
                             look=SH.BLACK))
    # its finger guard (T 7.3.5: the fan spins with the car standing; no
    # 12 mm object through it): perforated stainless over the outlet,
    # clamped under the fan's four screws
    gt = GUARD["t"]
    GD = "Radiator fan guard (perforated stainless)"
    D.part(GD, "steel", made("sheet", f"{gt} mm 304 stainless, perforated "
           f"R{GUARD['radiator_hole']:.0f} T{GUARD['radiator_pitch']:.0f} "
           "(round holes on a staggered pitch), laser-cut to its outline"),
           mirror=True, sheet={"material": "steel", "gauge": "1mm"})
    D.body(GD, plate("guard", (fx1, FAN["y"][0], FAN["z"][0]), (0, 1, 0),
                     (0, 0, 1), rect(0, 140.0, 0, 140.0), gt,
                     [(a - FAN["y"][0], b - FAN["z"][0], HOLE["M4"])
                      for a, b in fh] + perforation(
                          (70.0, 70.0), 64.0, GUARD["radiator_hole"],
                          GUARD["radiator_pitch"])))
    for yy, zz in fh:
        D.bolt((fx1 + gt, yy, zz), (-1, 0, 0), gt + FAN_FLANGE,
               size="M4", both=True, why="the guard to the fan's outlet "
               "flange (its nut in the frame's open corner)")
        D.bolt((fx0 - 3.0, yy, zz), (1, 0, 0), 3.0 + FAN_FLANGE,
               size="M4", both=True, why="the fan's inlet flange to the "
               "shroud's rear plate (in from inside the shroud)")
    # --- the pump: Davies Craig EBP40 24 V on a clamp bracket ------------
    P = "Coolant pump (Davies Craig EBP40 24 V)"
    D.part(P, "aluminum_6061_t6", bought(
        "Davies Craig", "9041 (EBP40 24 V)", 570.0,
        "https://daviescraig.com.au/electric-booster-pumps",
        "12-28 V, 2.5 A, 37 L/min free, 0.85 bar shut-off: the motor's "
        "can, the pump's head with its axial inlet and radial outlet "
        "spigots (20 mm: Davies Craig's listing, not a drawing), its "
        "2-pin plug; the sizes are from photographs, ESTIMATED (Davies "
        "Craig publishes no dimensions; 570 g and barbs for 19 mm ID hose "
        "confirmed by its spec table)", verified=True), mirror=True,
        mass_g=570.0)
    TP = "Pump tabs (frame weld-on)"
    D.part(TP, "steel", made("sheet", "3 mm steel"), mirror=True,
           sheet={"material": "steel", "gauge": "3mm"})
    # (30 mm further back and its axis 15 lower than the first layout: the
    # hose from the radiator's low outlet had 80 mm to rise 39 into the
    # pump's inlet, an 15 mm bend; now 110 mm to rise 24)
    tb = tab(D, g, TP, "SIS diagonal rear L", (705.0, 270.0, 100.0),
             (0, 1, 0), [-26.0], hole_a=(-14.0, 14.0), name="pump tab")
    yf = float(tb["o"][1])
    hz = [float(h[2]) for h in tb["holes"]]
    hx = [float(h[0]) for h in tb["holes"]]
    PB = "Pump bracket"
    D.part(PB, "aluminum_6061_t6", made("weldment", "an 18 mm 6061 foot "
           "(tapped M5; it passes through the coolant shield's cut-out, "
           "which closes round it) and a 2 mm band round the pump's can, "
           "welded, a rubber liner; drawing"), drawing=True, mirror=True)
    # (18 mm: the pump stands outboard of the coolant shield, T 7.2.3;
    # the 6 mm foot put its can 5 mm through the shield's plane)
    FT_T = 18.0
    zf0, zf1 = min(hz) - 10.0, max(hz) + 10.0
    za = 95.0                         # its axis low: the outlet tank's
    #                                   line passes under the fan (z 136),
    #                                   the can 8 mm over the undertray
    zf1 = max(za + 10.0, max(hz) + 10.0)   # past its holes and up to
    #                                         the band at the can's side
    D.body(PB, SH.rplate("foot", (min(hx) - 12.0, yf, zf0), (0, 0, 1),
                         (1, 0, 0), rect(0, zf1 - zf0, 0, max(hx) - min(hx)
                                         + 24.0), FT_T, 4.0,
                         taps=[(z - zf0, x - min(hx) + 12.0, "M5", 10.0,
                                "near") for x, z in zip(hx, hz)]))
    rc, Lc = 32.0, 100.0              # the can
    rh, Lh = 41.0, 30.0               # the head
    ya = yf + FT_T + 4.0 + rc         # the pump's axis (its head, dia
    #                                   82, clear of the tab)
    xc0 = min(hx) - 12.0              # the can over the foot, the head
    #                                   (dia 82) ahead of it
    D.body(PB, SH.rev("band", (min(hx) - 4.0, ya, za), (1, 0, 0),
                      [(rc + 0.05, 0.0), (rc + 4.05, 0.0), (rc + 4.05, 30.0),
                       (rc + 0.05, 30.0)]))
    D.body(P, SH.rev("can", (xc0, ya, za), (1, 0, 0),
                     [(0.0, 0.0), (rc, 0.0), (rc, Lc - 6.0, 6.0),
                      (rc - 10.0, Lc), (0.0, Lc)], look=SH.BLACK))
    D.body(P, SH.rev("head", (xc0, ya, za), (-1, 0, 0),
                     [(0.0, 0.0), (rh, 0.0, 2.0), (rh, Lh - 4.0, 4.0),
                      (16.0, Lh), (0.0, Lh)], look=SH.ALU))
    pin_face = np.array([xc0 - Lh, ya, za])
    D._cool["pump_in"] = fitting(D, P, "inlet spigot", pin_face, (-1, 0, 0),
                                 "3/4", spigot=True)
    pout_face = np.array([xc0 - Lh / 2.0, ya, za + rh - 2.0])
    D._cool["pump_out"] = fitting(D, P, "outlet spigot", pout_face,
                                  (0, 0, 1), "3/4", spigot=True)
    for b_ in SH.rect_connector("plug", (xc0 + Lc, ya, za), (1, 0, 0), 14.0,
                                10.0, 24.0, up=(0, 0, 1)):
        D.body(P, b_)
    D.joint("clamp", (P, (xc0 + 15.0, ya, za + rc), "cylinder", rc, None),
            (PB, (xc0 + 15.0, ya, za + rc), "cylinder", rc + 0.05, None),
            "the pump's can in its bracket's band")
    for h in tb["holes"]:
        D.bolt((h[0], yf - tb["t"], h[2]), (0, 1, 0), tb["t"], nut=False,
               length=8, both=True, why="pump bracket's foot to its tab "
               "(tapped foot)")
    D._cool["pump_axis"] = (ya, za)
    # --- header tank (0.2 L) on the SIS upper, the circuit's high point --
    HT = "Header tank (0.2 L)"
    D.part(HT, "aluminum_6061_t6", made("weldment", "6061: a 60 x 1.5 tube "
           "with 2 mm ends, a filler neck for a 0.9 bar cap, an overflow "
           "and an outlet tail, its mounting plate, TIG-welded; drawing"),
           drawing=True, mirror=True)
    _, wu, wn_in, _ = (*shield_wall_profile(g)[3](1000.0), None)
    wn_out = -wn_in
    tb = tab(D, g, TP, "SIS upper L", (1000.0, 296.0, 372.0), wn_out,
             [28.0], hole_a=(-14.0, 14.0), name="header tank tab",
             b_hint=(0, 0, -1), drilled=False)
    h0 = np.asarray(tb["holes"][0], float)
    h1 = np.asarray(tb["holes"][1], float)
    p_in_h0, _, _ = shield_wall_profile(g)[3](float(h0[0]))
    gap = float((p_in_h0 - h0) @ wn_out)
    hm = (h0 + h1) / 2.0
    pf_mid = hm + wn_out * (gap + SHIELD_T)
    HT_PLATE_T = 8.0
    D.body(HT, SH.rplate("plate",
                         pf_mid - np.array([0.0, 0.0, 35.0]) - wu * 24.0,
                         (0, 0, 1), wu, rect(0, 45.0, 0, 48.0),
                         HT_PLATE_T, 4.0))
    R_, T_ = 30.0, 1.5
    tz0, tz1 = float(hm[2]) - 70.0, float(hm[2]) + 8.0
    tc = pf_mid + wn_out * (HT_PLATE_T + R_)
    tcx, ty = float(tc[0]), float(tc[1])
    rb = 3.0                         # the outlet's bore, through the floor
    rn_o, rn_i, nh = 12.0, 10.5, 20.0   # the filler neck
    D.body(HT, SH.rev("tank", (tcx, ty, tz0), (0, 0, 1),
                      [(rb, 0.0), (R_, 0.0, 3.0), (R_, tz1 - tz0, 3.0),
                       (rn_o, tz1 - tz0), (rn_o, tz1 - tz0 + nh),
                       (rn_i, tz1 - tz0 + nh), (rn_i, tz1 - tz0 - 2.0),
                       (R_ - T_, tz1 - tz0 - 2.0, 1.5), (R_ - T_, 2.0, 1.5),
                       (rb, 2.0)], look=SH.ALU))
    D.body(HT, SH.rev("pressure cap", (tcx, ty, tz1 + nh - 4.0), (0, 0, 1),
                      [(rn_o + 0.5, 0.0), (17.0, 0.0), (17.0, 12.0, 2.0),
                       (0.0, 14.0), (0.0, 4.0), (rn_o + 0.5, 4.0)],
                      look=SH.ANOD_BLACK))
    D._cool["header_out"] = fitting(D, HT, "outlet tail", (tcx, ty, tz0),
                                    (0, 0, -1), "1/4", spigot=True)
    # (its overflow tail out of the neck's rear: the line runs straight
    # back and down to the catch can in one S; out of its outboard side
    # it turned 90 deg in 30 mm)
    D._cool["header_vent"] = fitting(D, HT, "overflow tail",
                                     (tcx + rn_o - 0.5, ty, tz1 + 8.0),
                                     (1, 0, 0), "1/4", spigot=True)
    D._header = (tcx, ty, tz0)
    D._header_top = tz1 + nh
    # the tilt's vents (fs_tilt.vents): the tank's inside, its neck's, the
    # overflow's port in the neck; filled to its cold line (HEADER_FILL)
    D._vents.append({
        "name": HT, "origin": [tcx, ty, tz0 + 2.0], "axis": [0.0, 0.0, 1.0],
        "sections": [(R_ - T_, 0.0, tz1 - tz0 - 4.0),
                     (rn_i, tz1 - tz0 - 4.0, tz1 - tz0 + nh - 2.0)],
        "vent": [tcx + rn_i, ty, tz1 + 8.0],
        "vent_what": "the overflow's port in the neck (the 0.9 bar cap "
        "vents through it to the catch can)",
        "fill": HEADER_FILL, "fill_why": "its cold fill line, half the "
        "tank's body: the air over it takes the circuit's expansion",
        "mirror": True})
    # (its two bolts through the shield's holes, for the lines of sight)
    e_u = unit(h1 - h0)
    e_u = e_u if np.cross(e_u, (0, 0, 1.0)) @ wn_out < 0 else -e_u
    D._trim_seals = getattr(D, "_trim_seals", []) + [
        {"name": f"header tank bolt {k + 1}", "t": SHIELD_T,
         "o": [float(x) for x in h_ + wn_out * (gap + SHIELD_T)],
         "u": [float(x) for x in e_u], "v": [0.0, 0.0, 1.0],
         "rect": [-4.0, 4.0, -4.0, 4.0], "bodies": []}
        for k, h_ in enumerate((h0, h1))]
    D._header_bolts = [(h_ + wn_out * gap, h_ + wn_out * (gap + SHIELD_T))
                       for h_ in (h0, h1)]
    D.pattern("group", {
        "name": "header tank", "owner": TP,
        "between": [("Coolant shield", "normal", gap + SHIELD_T + 0.5)],
        "mate": HT, "origin": h0, "z": wn_out, "x": unit(h1 - h0),
        "points": [(0.0, 0.0), (float(np.linalg.norm(h1 - h0)), 0.0)],
        "size": "M5", "std": "iso4762", "owner_depth": tb["t"] + 0.5,
        "mate_fit": "tapped", "mate_depth": gap + SHIELD_T + HT_PLATE_T - 0.6,
        "mate_thread_depth": gap + SHIELD_T + HT_PLATE_T - 1.3,
        "head": "owner", "mirror": True})
    # catch can (T 7.2.6/7.2.8): behind the firewall, under the shoulder
    CC = "Coolant catch can (OBP 0.5 L)"
    D.part(CC, "aluminum_6061_t6", bought(
        "OBP Motorsport", "0.5 L round bulkhead-mount alloy catch tank "
        "(GT2i ref. 56062)", None, "https://www.vividracing.com/obp-"
        "motorsport-05l-round-bulkhead-mount-oil-catch-tank-p-154753734.html",
        "dia 90 x 90 mm, 13 mm push-on (retailer): the spun can (1.5 mm), "
        "its lid with the inlet and the breather, the bracket; 0.3 kg "
        "(retailers' figure; OBP publishes none)", verified=False),
        mirror=True, mass_g=300.0)
    # (40 mm higher than the first layout: the rear motor's return comes
    # down to its clip on the rear bay's diagonal under it)
    CZ = 40.0
    # (13 mm further back than the first layout: the guard in the hoop's
    # plane ahead of it, T 7.2.3, and the inlet barb's tip, the can's
    # foremost point, behind the firewall's rear face, T 7.2.8)
    CX = 13.0
    tb = tab(D, g, TP, "Main hoop", (1153.0, 300.0, 300.0 + CZ), (0, 1, 0),
             [25.0 + CX], hole_a=(-15.0, 15.0), name="catch can tab",
             b_hint=(1, 0, 0))
    yf = float(tb["o"][1])
    hz = [float(h[2]) for h in tb["holes"]]
    hx = [float(h[0]) for h in tb["holes"]]
    D.body(CC, SH.rplate("bracket", (1170.0 + CX, yf, min(hz) - 15.0),
                         (0, 0, 1), (1, 0, 0),
                         rect(0, max(hz) - min(hz) + 30.0, 0, 105.0), 3.0,
                         4.0, holes=[(z - min(hz) + 15.0, x - 1170.0 - CX,
                                      HOLE["M5"]) for x, z in zip(hx, hz)]))
    cy = yf + 3.0 + 45.0
    D.body(CC, SH.rev("can", (1230.0 + CX, cy, 255.0 + CZ), (0, 0, 1),
                      [(0.0, 0.0), (45.0, 0.0, 4.0), (45.0, 86.0),
                       (43.5, 86.0), (43.5, 1.5, 3.0), (0.0, 1.5)],
                      look=SH.ALU))
    D.body(CC, SH.rev("lid", (1230.0 + CX, cy, 341.0 + CZ), (0, 0, 1),
                      [(0.0, 0.0), (46.5, 0.0), (46.5, 6.0, 1.5),
                       (0.0, 6.0)], look=SH.ANOD_BLACK))
    D._cool["can_in"] = fitting(D, CC, "inlet", (1185.0 + CX, cy, 268.0 + CZ),
                                (-1, 0, 0), "1/4", spigot=True)
    for b_ in SH.barb("breather", (1230.0 + CX, cy, 347.0 + CZ), (0, 0, 1), 6.35,
                      look=SH.ALU, spigot=True)[0]:
        D.body(CC, b_)
    for h in tb["holes"]:
        D.bolt((h[0], yf + 3.0, h[2]), (0, -1, 0), 3.0 + tb["t"],
               both=True, why="catch can bracket to its tab")
    D._cool["can"] = (1185.0 + CX, cy, 268.0 + CZ)
    D._cool["breather"] = (1230.0 + CX, cy, 347.0 + CZ)
    catch_can_vent(D, g, CC, (1230.0 + CX, cy, 347.0 + CZ))
    # its inside for the tilt's vents (fs_tilt.vents): the spun can to
    # the lid's underside, the breather's bore through the lid's middle;
    # at its maximum fill, every litre the circuit can push out
    D._vents.append({
        "name": CC, "origin": [1230.0 + CX, cy, 256.5 + CZ],
        "axis": [0.0, 0.0, 1.0], "sections": [(43.5, 0.0, 84.5)],
        "vent": [1230.0 + CX, cy, 341.0 + CZ],
        "vent_what": "the breather's bore in the lid (its vent hose, T "
        "7.2.9, down to under the chassis)",
        "fill": catch_can_fill(), "fill_why": "the most the circuit can "
        "push into it: its coolant's expansion from 20 to 100 C, all of "
        "it overflowing (fs_systems.catch_can_fill)", "mirror": True})


# T 7.2.9: each catch can vents through a hose (>= 3 mm bore) down to the
# chassis' bottom and out of the bodywork: from the breather's barb up
# over it, back behind the can to the rear bay's second diagonal, tied to
# it, down outboard of it to over the hose to the rear motor, back over
# that hose to where it has climbed away, and straight down outboard of
# the rear lower rail through a hole in the undertray (stage_systems:
# vent_openings) to the undertray's underside. Its end, and the bore (the
# 1/4 in hose of HOSE), are what stage_systems.catch_can_rows checks
VENT_PART = "Catch can vent hose (1/4 in silicone)"
VENT_X = 1300.0               # the tie, behind the can (x <= 1288.5, the lid)
VENT_X2 = 1365.0              # the drop: the hose to the rear motor holds
#                               y 318-336 at z 85-105 from x 1283 to 1345
VENT_JOG_Z = 130.0            # the run back, over that hose (its top 105)
VENT_Y2 = 328.0               # the drop's y: the undertray's floor steps
#                               from 5 to 10 mm thick at y 317.5 there, and
#                               its hole is cut through two flat faces (the
#                               thick span is flat from y 320 out)
VENT_PROUD = 0.5              # its end this far under the undertray
VENT_TOP = 432.0              # its run over the barb's tip (411)


def catch_can_vent(D, g, can, breather):
    import fs_bodywork as B
    h = HOSE["1/4"]
    r = h["od"] / 2.0
    bx, by, bz = map(float, breather)
    root = bz + 6.0                      # the barb's hex (SH.barb)
    m = member(g, "Rear bay diagonal 2 L")
    a_, b_ = (np.asarray(m["points"][i], float) for i in (0, -1))
    t = (VENT_X - a_[0]) / (b_[0] - a_[0])
    q = a_ + (b_ - a_) * t               # the diagonal's axis at the tie
    # (its outboard side touching the diagonal there: tied to it; the
    # rails' outboard faces are 0.3-0.4 mm further in)
    yv = float(q[1] + m["od"] / 2.0 + r + 0.05)
    bottom = min(min(float(p_[2]) for p_ in mm["points"]) - mm["od"] / 2.0
                 for mm in g.members)
    # (flush under the undertray's underside, the car's lowest point:
    # T 2.2.1's clearance less half a millimetre)
    z_end = B.RIDE_Z - VENT_PROUD
    # (inboard first, then back: aft of x 1259 T 2.1.3c's zone starts at
    # |y| 339)
    pts = [(bx, by, root), (bx, by, VENT_TOP), (bx, yv, VENT_TOP),
           (VENT_X, yv, VENT_TOP),
           (VENT_X, yv, VENT_JOG_Z), (VENT_X2, VENT_Y2, VENT_JOG_Z),
           (VENT_X2, VENT_Y2, z_end)]
    D.route("catch can vent", "hose", pts, h["od"],
            wall=(h["od"] - h["id"]) / 2.0, part=VENT_PART, mirror=True,
            source=bought("Samco Sport class", "1/4 in (6.35 mm) bore "
                          "silicone hose, cut to length", None, None,
                          "6.35 bore x 12.35 OD (HOSE['1/4']); push-on to "
                          "the breather's 1/4 in barb", verified=False),
            material="rubber", kg_m=h["kg_m"] - 0.032)
    ridge = root + 1.75                  # the barb's first ridge's top
    D.joint("clamp", (VENT_PART, (bx + h["id"] / 2.0, by, ridge),
                      "cylinder", h["id"] / 2.0, None),
            (can, (bx + h["id"] / 2.0 - 0.1, by, ridge), "cylinder",
             h["id"] / 2.0 - 0.1, None),
            "the vent hose pushed on the breather's barb", mirror=True)
    tie = np.array([VENT_X, yv - r, float(q[2])])
    D.joint("clamp", (VENT_PART, tuple(tie), "cylinder", r, None),
            ({"ext": ["Frame (car)", "Frame"]}, tuple(tie - [0, 0.05, 0]),
             "cylinder", m["od"] / 2.0, None),
            "the vent hose tied to the rear bay's diagonal", mirror=True)
    D._catch_can_vent = {"points": [list(map(float, p_)) for p_ in pts],
                         "id_mm": h["id"], "od_mm": h["od"],
                         "end_z": z_end,
                         "chassis_bottom_z": bottom, "part": VENT_PART}


# ---------------------------------------------------------------------------
def frame_of(g, mname, near, n, span=(-12.0, 12.0)):
    """A tab's frame on a member (as tab() computes it), without a body."""
    m = member(g, mname)
    Q, ax = closest_on(m, near)
    n = unit(n)
    u = perp(ax, n)
    b = unit(np.cross(n, u))
    r = m["od"] / 2.0
    lat = r * math.sqrt(max(0.0, 1.0 - (ax @ n) ** 2))
    sup = max(float((Q + s / max(ax @ u, 1e-6) * ax) @ n) + lat
              for s in np.linspace(span[0], span[1], 7))
    base = Q + n * (sup + WELD_GAP - float(Q @ n))
    return base, u, b, n, r


CLIP_T = 1.2


def clip(D, g, mname, P, d, n, cdir, side=1.0, name=None, part_tab=None,
         clip_part=None, clip_source=None, per_unit_g=None,
         spacer_part=None):
    """A P-clip (aluminium, lined) round a cable or hose of diameter d whose
    centre is P running along cdir, its ear bolted (M5) on a weld-on tab on
    member mname whose face normal is n, standing on a spacer when the cable
    is further off the tab than the clip reaches. clip_part / clip_source /
    per_unit_g / spacer_part: another set's parts (the brake lines')
    instead of the harness's HellermannTyton clips."""
    P, n, c = np.asarray(P, float), unit(n), unit(cdir)
    bd = side * unit(np.cross(n, c))
    off = max(d / 2 + CLIP_T + 9.0,
              member(g, mname)["od"] / 2.0 + NUT_R["M5"] + 1.5)
    hole = P - n * (d / 2 + 0.6 + CLIP_T) + bd * off
    base, u, b, n_, r = frame_of(g, mname, hole, n)
    top_tab = base + n * TAB_T
    gap = float((hole - top_tab) @ n)
    if gap < -0.01:
        raise SystemExit(f"clip on {mname} at {P.round(1)}: the cable is "
                         f"{-gap:.1f} mm too close to its tube")
    ha = float((hole - base) @ u)
    hb = float((hole - base) @ b)
    TB = part_tab or "Harness clip tabs (frame weld-on)"
    if TB not in D.parts:
        D.part(TB, "steel", made("sheet", "3 mm steel, welded on"),
               sheet={"material": "steel", "gauge": "3mm"})
    tab(D, g, TB, mname, hole, n, [hb], hole_a=(ha,), name=name,
        drilled=False)
    CP = clip_part or f"P-clip {d:.0f} mm"
    if CP not in D.parts:
        D.part(CP, "aluminum_6061_t6", clip_source or bought(
            "HellermannTyton", f"ALU series P-clip for {d:.0f} mm "
            "(ALU13C 211-15130 is the 17.5 mm one), the set on the car",
            None, "https://www.hellermanntyton.co.uk/products/alu13c/"
            "211-15130", "aluminium with a chloroprene liner, 8.4 g each "
            "(ALU13C); one part holds the set (each clip is placed at its "
            "own pose), so its mass is n x 8.4 g by override",
            verified=d < 18))
        D.parts[CP]["per_unit_g"] = per_unit_g or (8.4 if d < 18 else 12.0)
    D.parts[CP]["mass_g"] = D.parts[CP]["per_unit_g"] * (
        1 + sum(1 for b in D.parts[CP]["bodies"] if b["name"].startswith(
            "loop")))
    # the loop round the cable; the ear a strip on the spacer's top from
    # the loop to past the hole, 13 wide along the cable
    D.body(CP, cyl(f"loop {len(D.parts[CP]['bodies'])}", P - c * 6.5,
                   P + c * 6.5, d / 2 + 0.6 + CLIP_T, d / 2 + 0.6))
    cu = perp(c, n)
    v = unit(np.cross(n, cu))
    sg = 1.0 if float(bd @ v) > 0 else -1.0
    b_loop = -sg * (off - 1.0)
    b0, b1 = sorted((b_loop, sg * 7.0))
    D.body(CP, plate(f"ear {len(D.parts[CP]['bodies'])}", hole, cu, v,
                     rect(-6.5, 6.5, b0, b1), CLIP_T, ()))
    grip = CLIP_T + gap + TAB_T
    between = ()
    if gap > 0.3:
        SP = spacer_part or "Spacer 10 (harness clips)"
        if SP not in D.parts:
            D.part(SP, "aluminum_6061_t6", made("turned", "6061 bar, "
                   "drilled 5.5, cut to length; drawing"), drawing=True)
        D.body(SP, cyl(f"spacer {len(D.parts[SP]['bodies'])}", hole,
                       hole - n * gap, 5.0))
        between = ((SP, "normal", gap + 0.5),)
    D.pattern("group", {
        "name": f"{name or mname} {len(D.pattern_specs)}", "owner": CP,
        "between": between, "mate": TB, "origin": hole, "z": -n, "x": cu,
        "points": [(0.0, 0.0)], "size": "M5", "std": "iso4762",
        "nut_std": "iso7042", "washer_under_nut": True,
        "owner_depth": CLIP_T + 0.5, "mate_depth": gap + TAB_T + 0.5,
        "head": "owner"},
        clearance=(hole + n * CLIP_T, -n, grip + 8.0, f"P-clip on {mname}"))
    return hole


# ---------------------------------------------------------------------------
# the TSAL's place (EV 4.10.7: lower than the main hoop's highest point and
# no lower than 75 mm under it, in the RPE, clear of the helmet): its lens's
# axis TSAL_DX behind the hoop's plane (2 mm off the top bar's rear face)
# and at TSAL_Y, its foot TSAL_BELOW_TOP under the hoop's highest point.
# Found by EV 4.10.8's lines per direction over the places EV 4.10.7
# allows (ahead of the bar 2-100 mm, behind it 2-25, y -20..-160, the lens
# 8-22 tall and 14-32 across): behind the bar with a 20 mm lens the fewest
# hidden directions (README, "The TSAL and EV 4.10.8's reading")
TSAL_DX = 27.0     # the bar's radius 15, 2 mm, the lens's radius 10
TSAL_Y = -90.0
TSAL_BELOW_TOP = 75.0

# the fans' finger guards (T 7.3.5: no 12 mm object through; the TSAC's
# also keep EV 4.5.1's 6 mm probe off what is live under them): round
# holes on a staggered pitch, the opening each hole is
GUARD = {"t": 1.0, "radiator_hole": 10.0, "radiator_pitch": 13.0,
         "tsac_hole": 5.0, "tsac_pitch": 7.0}


def perforation(c, r, hole, pitch):
    """A staggered round-hole pattern inside a circle of radius r about
    c (a plate's own coordinates): (u, v, d) holes."""
    out = []
    dv = pitch * math.sqrt(3.0) / 2.0
    n = int(r / dv) + 1
    for j in range(-n, n + 1):
        off = pitch / 2.0 if j % 2 else 0.0
        for i in range(-n - 1, n + 2):
            u, v = i * pitch + off, j * dv
            if math.hypot(u, v) + hole / 2.0 <= r:
                out.append((c[0] + u, c[1] + v, hole))
    return out


# ---------------------------------------------------------------------------
# T 7.2.3: the plain water's cover. The radiators, pumps, header tanks and
# their hoses lie in the sidepods outboard of the side impact structure, the
# inverters' hoses run in under the seat, the catch cans stand behind the
# main hoop outboard of the firewall: a straight line from each to the
# tallest driver must meet a cover rated for 100 C, rigid and securely
# mounted (fs_cov2.water_rays). The cover: a 1 mm aluminium shield along
# each side of the cockpit (its wall on the faces of the side impact
# tubes' tabs, from under the sidepod's front to the main hoop, its lid
# under the sidepod's top, a recess at the elbow where the driver's arm
# reaches over the SIS upper, a closing plate ahead of the sidepod's inner
# edge), a shroud round the inverter hoses between the shield and the TS
# bay, and a guard plate in the main hoop's plane ahead of each catch can.
# The cockpit's CFRP side panels ahead of it (fs_bodywork:
# COOLANT_COVER_PANELS, their layup rated past 100 C) close the footwell.
# the left inverter hose shroud's front: its inner edge (|y|), past the
# TS bay front plate's edge (|y| 259), and its return back to the plate
SHROUD_RETURN_Y = 245.0
SHIELD = {"x0": 375.0, "x_front": 186.0, "z0": 48.0, "z_top": 382.4,
          # the elbow's recess: x from, x to, its ledge's z, its wall's y
          "recess": (560.0, 830.0, 335.0, 305.0),
          "lid_x1": 1166.0, "lid_out": 419.0, "front_out": 335.0,
          "strip_z0": 362.0, "front_y_out": 305.0,
          # the closing plate's wing, out to |y| over z from, to: the
          # radiator's lines to the driver's legs ran past the plate's
          # edge, ahead of the sidepod and in through the suspension's
          # opening of the side panel (its arms pass it, so it cannot
          # close): at the plate's x they cross y 261-344, z 107-306
          "wing": (350.0, 90.0, 370.0),
          # the wall's inner face this far off a tab's face (a tab on a
          # tube that runs out across it stands proud by up to 0.7 mm)
          "tab_gap": 1.5,
          # the inverter hoses' shroud: x from, x to, its top's z, its
          # inner face's |y|, its bottom
          "shroud": (748.0, 826.0, 165.0, 264.0, 60.0),
          # the catch can's guard (y, z) outline
          "guard": [(290.0, 270.0), (425.0, 270.0), (425.0, 520.0),
                    (268.0, 520.0)]}


def _by_outline(poly, a, c, margin):
    """Which of the points (a, c) lie in the outline or within `margin` of
    it."""
    P = np.asarray(poly, float)
    Q = np.roll(P, -1, axis=0)
    ins = np.zeros(len(a), bool)
    near = np.zeros(len(a), bool)
    for (x0, y0), (x1, y1) in zip(P, Q):
        if y0 != y1:
            ins ^= ((y0 > c) != (y1 > c)) & (
                a < (x1 - x0) * (c - y0) / (y1 - y0) + x0)
        L2 = max((x1 - x0) ** 2 + (y1 - y0) ** 2, 1e-12)
        t = np.clip(((a - x0) * (x1 - x0) + (c - y0) * (y1 - y0)) / L2, 0, 1)
        near |= np.hypot(a - x0 - t * (x1 - x0),
                         c - y0 - t * (y1 - y0)) <= margin
    return ins | near


def joint_bodies():
    """The frame's bolted joints (fs_lugs) as layout bodies: each plate a
    plate, each bolt with its washers and nut a cylinder of the washer's
    radius."""
    import fs_lugs as LG
    out = []
    for j, s_b in LG.laid():
        for nm, (lo, hi) in LG.boxes(j, s_b).items():
            o = LG._world(j, np.array([lo], float))[0]
            out.append(plate(f"{j['name']}, {nm}", o, j["u"], j["o"],
                             rect(0.0, hi[0] - lo[0], 0.0, hi[1] - lo[1]),
                             hi[2] - lo[2]))
        k = LG.KINDS[j["kind"]]
        half = LG.grip(j["kind"]) / 2.0 + k["nut_h"]
        for i, oo in enumerate(k["bolts"]):
            out.append(cyl(f"{j['name']}, bolt {i + 1}",
                           LG._axis(j, oo, s_b, -half),
                           LG._axis(j, oo, s_b, half), k["washer"][0] / 2.0))
    return out


def _sheet_cutouts(D, o, u, v, n, t, poly, skip, margin=3.0, g=None,
                   extra=(), found=None, by_outline=False):
    """Rectangular cut-outs (loops) in a sheet (o + a u + b v, thickness t
    along n) wherever another part's body (or, with g, a frame tube)
    passes through it: the tabs, brackets, feet and tubes the sheet closes
    round. `skip`: part names that stand off it (its own, what bolts to
    its face). `by_outline`: only what of a body lies in the outline, or
    within `margin` of it, counts (a long sheet beside a tube that runs out
    slantwise along it lay in the tube's box). `found`, a list: each cut-out's rectangle (a0, a1, c0, c1),
    the body it closes round and its part's name appended (edge_trims)."""
    import fs_hv as HV
    o, u, v, n = (np.asarray(x_, float) for x_ in (o, u, v, n))
    A0, A1 = min(p[0] for p in poly), max(p[0] for p in poly)
    B0, B1 = min(p[1] for p in poly), max(p[1] for p in poly)
    out, who = [], []
    parts = [p for p in D.parts.values() if p["name"] not in skip]
    if extra:
        parts.append({"name": "beside it", "bodies": list(extra)})
    if g is not None:
        parts.append({"name": "Frame", "bodies": [
            {"k": "pipe", "name": m["name"], "od": m["od"],
             "pts": m["points"][i:i + 2]}
            for m in g.members for i in range(len(m["points"]) - 1)]
            + joint_bodies()})
    for p in parts:
        for b in p["bodies"]:
            try:
                P = _dense_samples(b)
            except Exception:                  # noqa: BLE001
                continue
            if not len(P):
                continue
            h = (P - o) @ n
            # (through it, or any of it inside its thickness)
            if h.max() <= 0.05 or h.min() >= t - 0.05:
                continue
            # (what of it lies in the sheet's slab: its section there; a
            # body sampled through it in steps wider than the slab, a
            # plate lying across it, by all of it)
            Ps = P[(h > -1.5) & (h < t + 1.5)]
            P = Ps if len(Ps) else P
            a, c = (P - o) @ u, (P - o) @ v
            if by_outline:
                w_ = _by_outline(poly, a, c, margin)
                if not w_.any():
                    continue
                a, c = a[w_], c[w_]
            if a.max() < A0 or a.min() > A1 or c.max() < B0 or c.min() > B1:
                continue
            # (one that reaches the sheet's edge is a notch:
            # _split_openings)
            a0, a1 = a.min() - margin, a.max() + margin
            c0, c1 = c.min() - margin, c.max() + margin
            # (a neighbour sheet's edge trim needs no opening of its own: cut
            # for it, the two sheets stood 3 mm off the trim all round)
            if p["name"] != EDGE_TRIM:
                out.append((0.0, 0.0, 0.0, rect(a0, a1, c0, c1)))
                who.append(f"{p['name']} ({b.get('name', '')})")
            if found is not None:
                found.append(((a0, a1, c0, c1), b, p["name"]))
    return out, who


# T 7.2.3: the coolant covers' cut-outs (_sheet_cutouts: each the section
# of what passes and 3 mm round it) closed by a silicone edge trim, bonded
# in, its inside the passing body itself (cut by the body's solid, so it
# seals on it, no polygon beside it): lines from the radiator, the pump
# and their hoses passed the margins to the driver
EDGE_TRIM = "Coolant cover edge trims (silicone)"
EDGE_BEAD_R = 3.5
GUARD_HOLE_D, GUARD_BORE_D = 26.0, 16.0
SURROUND_NUT_H = 4.8        # ISO 4032 M5's height (4.7 at most)
SLEEVE_T = 1.5              # the silicone sleeve on a tube in a shroud


def _solid(b):
    """A body of the layout as the solid it fills: its bores, holes,
    notches and taps left out (an edge trim cut by it never enters a
    bore a bolt runs in)."""
    b = dict(b)
    for k in ("holes", "loops", "cuts", "taps", "look", "mat"):
        b.pop(k, None)
    if b.get("k") == "cyl":
        b.pop("ri", None)
    if b.get("k") == "pipe":
        b["wall"] = 0.0
    if b.get("k") == "plate":
        b["holes"], b["loops"] = [], []
    return b


def _stack(b):
    """A screw of coolant_shield's `beside` as what stands on its axis: its
    washers, its nut, its end."""
    return [{"k": "pipe", "name": "fastener", "od": od, "wall": 0.0,
             "pts": [[float(c) for c in p] for p in pts]}
            for od, pts in b["stack"]]


def edge_trims(D, sheet, o, u, v, t, poly, keep, cuts, found):
    """One silicone edge trim body per opening of a cover sheet (its
    holes' loops `keep` and its notches `cuts`, _split_openings), in the
    sheet's slab and clipped to its outline's box, cut by every body whose
    section the opening closes round (`found`, _sheet_cutouts). An opening
    round nothing (a hose's way) is left open."""
    edge_trim_part(D)
    A0, A1 = min(p[0] for p in poly), max(p[0] for p in poly)
    B0, B1 = min(p[1] for p in poly), max(p[1] for p in poly)
    openings = [h[3] for h in keep if len(h) == 4] + list(cuts)
    n = 0
    for pts in openings:
        a0 = max(A0, min(p[0] for p in pts))
        a1 = min(A1, max(p[0] for p in pts))
        c0 = max(B0, min(p[1] for p in pts))
        c1 = min(B1, max(p[1] for p in pts))
        if a1 - a0 < 0.5 or c1 - c0 < 0.5:
            continue
        hit = [((r0, r1, q0, q1), b, pn)
               for (r0, r1, q0, q1), b, pn in found
               if r0 < a1 and r1 > a0 and q0 < c1 and q1 > c0]
        if not hit:
            continue
        # (a bolt that runs in one of them leaves the trim cast on that: cut
        # by the bolt's washer too, it stood 1 mm off the spacer all round)
        solid = [r for r, _, pn in hit if pn not in ("beside it", EDGE_TRIM)]

        def runs_in(r):
            x_, y_ = (r[0] + r[1]) / 2.0, (r[2] + r[3]) / 2.0
            return any(q[0] < x_ < q[1] and q[2] < y_ < q[3] for q in solid)
        nrm = np.cross(np.asarray(u, float), np.asarray(v, float))
        inside = []
        for r, b, pn in hit:
            if pn == "beside it" and b.get("name") == "fastener":
                ax = unit(np.subtract(b["pts"][-1], b["pts"][0]))
                if abs(float(ax @ nrm)) < 0.9:
                    # (it lies along or aslant in the sheet's slab: the trim
                    # is cast on it, the M5 they all are: its washers 10
                    # mm round, its nut 9.2 over the corners, its end)
                    inside += _stack(b)
                    continue
                if runs_in(r):
                    continue
            inside.append(_solid(b))
        # (over the cut-outs of what passes alone, not the whole opening:
        # an opening that took in a bolt's hole, or a notch the bodywork's
        # sidepod and its screws pass over, filled corner to corner, took
        # them in too)
        a0 = max(a0, min(r[0] for r, _, _ in hit))
        a1 = min(a1, max(r[1] for r, _, _ in hit))
        c0 = max(c0, min(r[2] for r, _, _ in hit))
        c1 = min(c1, max(r[3] for r, _, _ in hit))
        n += 1
        D.body(EDGE_TRIM, dict(plate(f"{sheet} trim {n}", o, u, v,
                                     rect(a0, a1, c0, c1), t),
                               cut_bodies=inside))
        # (no clip by it: the brake line's P-clip on the frame's tube
        # where the line crosses the wall, its stand-off and screw, stood
        # in the trim, which is cast before the clips are found)
        mid = np.asarray(o, float) + np.asarray(u, float) * (a0 + a1) / 2 \
            + np.asarray(v, float) * (c0 + c1) / 2
        D._trim_sites = getattr(D, "_trim_sites", []) + [
            {"name": f"{sheet} trim {n}", "point": [float(x) for x in mid],
             "r": math.hypot(a1 - a0, c1 - c0) / 2 + 12.0}]
        # (what it seals round, for the lines of sight: fs_sight.trim_seals)
        D._trim_seals = getattr(D, "_trim_seals", []) + [
            {"name": f"{sheet} trim {n}", "t": float(t),
             "o": [float(x) for x in o], "u": [float(x) for x in u],
             "v": [float(x) for x in v],
             "rect": [float(x) for x in (a0, a1, c0, c1)],
             "bodies": [[pn, b.get("name", "")] for _, b, pn in hit]}]
    return n


def edge_trim_part(D):
    """The edge trims' part, made with its first body."""
    if EDGE_TRIM not in D.parts:
        D.part(EDGE_TRIM, "rubber", made(
            "cast", "silicone (VMQ) edge trim, the sheet's 1 mm thick, "
            "cast in place in each cut-out round the part that passes it "
            "(Dow DOWSIL 736 heat-resistant RTV: -65 to 260 C continuous, "
            "315 C intermittent) and bonded to the cut-out's edge, and a "
            "bead on the closing plate's outer edge; one part, a body per "
            "cut-out; drawing"),
            mirror=True, drawing=True)


_DENSE = {}


def _dense_samples(b, step=2.0):
    """Points through one body of the layout (a plate's faces and middle
    on a grid, a pipe's or cylinder's rings of 16, a revolve's by
    fs_hv._samples): enough to take its section where a sheet cuts it.
    Memoized on the body's whole content (every sheet samples every body:
    17000 calls for some hundreds of bodies), and read only."""
    import pickle
    try:
        key = pickle.dumps((b, step))
    except Exception:                  # noqa: BLE001 - not data: not kept
        return _dense_samples_of(b, step)
    P = _DENSE.get(key)
    if P is None:
        P = np.array(_dense_samples_of(b, step))
        P.setflags(write=False)
        _DENSE[key] = P
    return P


def _dense_samples_of(b, step):
    import fs_hv as HV
    k = b["k"]
    if k == "plate":
        o, u, n = (np.asarray(b[x], float) for x in ("o", "u", "n"))
        v = np.cross(n, u)
        poly = np.asarray(b["poly"], float)
        a0, c0 = poly.min(axis=0)
        a1, c1 = poly.max(axis=0)
        A, C = np.meshgrid(np.arange(a0, a1 + step, step),
                           np.arange(c0, c1 + step, step))
        A, C = A.ravel(), C.ravel()
        inside = np.zeros(len(A), bool)
        for i in range(len(poly)):
            (xa, ya), (xb, yb) = poly[i], poly[(i + 1) % len(poly)]
            cr = ((ya > C) != (yb > C)) & (
                A < (xb - xa) * (C - ya) / np.where(yb != ya, yb - ya,
                                                    1e-12) + xa)
            inside ^= cr
        A, C = np.r_[A[inside], poly[:, 0]], np.r_[C[inside], poly[:, 1]]
        return np.vstack([o + A[:, None] * u + C[:, None] * v + n * s_
                          for s_ in (0.0, b["t"] / 2.0, b["t"])])
    if k in ("pipe", "cyl"):
        pts = b["pts"] if k == "pipe" else [b["a"], b["b"]]
        r = (b["od"] / 2.0) if k == "pipe" else b["r"]
        out = []
        for a_, c_ in zip(pts, pts[1:]):
            a_, c_ = np.asarray(a_, float), np.asarray(c_, float)
            L = float(np.linalg.norm(c_ - a_))
            if L < 1e-9:
                continue
            w = (c_ - a_) / L
            e1 = SH.any_perp(w)
            e2 = np.cross(w, e1)
            for t_ in np.linspace(0.0, 1.0, max(2, int(L / step) + 1)):
                q = a_ + t_ * (c_ - a_)
                for ang in np.linspace(0.0, 2 * math.pi, 17)[:-1]:
                    out.append(q + r * (math.cos(ang) * e1
                                        + math.sin(ang) * e2))
        return np.asarray(out)
    return np.asarray(HV._samples(b, step=step))


def _split_openings(poly, holes):
    """A sheet's disjoint openings (_merge_openings) parted into those
    inside its outline (holes and loops) and those that cross it (cuts:
    notches, cut through after the sheet is made)."""
    P = np.asarray(poly, float)

    def inside(a, c):
        x, y = P[:, 0], P[:, 1]
        x1, y1 = np.roll(x, -1), np.roll(y, -1)
        cr = ((y > c) != (y1 > c)) & (
            a < (x1 - x) * (c - y) / np.where(y1 != y, y1 - y, 1e-12) + x)
        return bool(cr.sum() % 2)
    keep, cuts = [], []
    for h in _merge_openings(holes):
        if len(h) == 4:
            pts = h[3]
        else:
            r_ = h[2] / 2.0
            pts = rect(h[0] - r_, h[0] + r_, h[1] - r_, h[1] + r_)
        # (its corners and its edges' midpoints, 1 mm out from the outline)
        tests = list(pts) + [((pts[i][0] + pts[(i + 1) % 4][0]) / 2,
                              (pts[i][1] + pts[(i + 1) % 4][1]) / 2)
                             for i in range(4)]
        if all(inside(a, c) for a, c in tests):
            keep.append(h)
        else:
            cuts.append([tuple(p) for p in pts])
    return keep, cuts


def _merge_openings(holes):
    """A sheet's openings made disjoint: overlapping rectangular cut-outs
    (loops) merged into their bounding rectangle, a circular hole that
    meets a cut-out taken into it."""
    rects = [[min(p[0] for p in h[3]), max(p[0] for p in h[3]),
              min(p[1] for p in h[3]), max(p[1] for p in h[3])]
             for h in holes if len(h) == 4]
    circs = [h for h in holes if len(h) == 3]

    def meet(a, b, gap=1.0):
        return not (a[1] + gap < b[0] or b[1] + gap < a[0] or
                    a[3] + gap < b[2] or b[3] + gap < a[2])
    keep = []
    # (circles that meet each other: one cut-out round them)
    cb_ = [[c[0] - c[2] / 2, c[0] + c[2] / 2, c[1] - c[2] / 2,
            c[1] + c[2] / 2] for c in circs]
    for i in range(len(circs)):
        for j in range(i + 1, len(circs)):
            if meet(cb_[i], cb_[j], gap=0.5):
                rects += [cb_[i], cb_[j]]
    met = {i for i in range(len(circs)) for j in range(len(circs))
           if i != j and meet(cb_[i], cb_[j], gap=0.5)}
    circs = [c for i, c in enumerate(circs) if i not in met]
    for c in circs:
        cb = [c[0] - c[2] / 2, c[0] + c[2] / 2, c[1] - c[2] / 2,
              c[1] + c[2] / 2]
        hit = [r for r in rects if meet(r, cb)]
        if hit:
            r = hit[0]
            r[:] = [min(r[0], cb[0]), max(r[1], cb[1]), min(r[2], cb[2]),
                    max(r[3], cb[3])]
        else:
            keep.append(c)
    merged = True
    while merged:
        merged = False
        for i in range(len(rects)):
            for j in range(i + 1, len(rects)):
                if meet(rects[i], rects[j]):
                    a, b = rects[i], rects[j]
                    rects[i] = [min(a[0], b[0]), max(a[1], b[1]),
                                min(a[2], b[2]), max(a[3], b[3])]
                    del rects[j]
                    merged = True
                    break
            if merged:
                break
    return keep + [(0.0, 0.0, 0.0, rect(*r)) for r in rects]


def shield_wall_profile(g):
    """Coolant shield wall polyline (left side, car frame): returns
    (xs, ys, ywl(x), wall_frame(x), y_panel(x, z)) where wall_frame(x) gives
    (p_in, u, n_in) on the wall's inner face."""
    import fs_bodywork as B
    S = SHIELD
    OFF = WELD_GAP + TAB_T + S["tab_gap"]
    rx0, rx1, _, _ = S["recess"]
    pr = B.panels(g)["Side panel rear"]["plane"]

    def yw(x):
        return B.side_y(g, min(x, 1153.0)) + OFF

    def y_panel(x, z):
        # the side panel's outer face at (x, z), and 1 mm off it
        return float(B._at_xz(pr, x, z)[1]) + B.PANEL_T + 1.0

    xs = [S["x0"], 450.0, rx0, 700.0, rx1, 950.0, 1050.0, 1135.0, 1166.0]
    ys = [yw(x) for x in xs]
    ys[0] = y_panel(S["x0"], S["z_top"])
    hoop = member(g, "Main hoop")
    ys[-1] = ys[-2] = abs(hoop["points"][0][1]) + hoop["od"] / 2.0 + 2.0

    def ywl(x):
        return float(np.interp(x, xs, ys))

    def wall_frame(x):
        i = max(0, min(len(xs) - 2,
                       int(np.searchsorted(xs, x, side="right")) - 1))
        xa, ya = xs[i], ys[i]
        xb, yb = xs[i + 1], ys[i + 1]
        u = unit(np.array([xb - xa, yb - ya, 0.0]))
        n_in = np.cross(u, np.array([0.0, 0.0, 1.0]))
        return np.array([float(x), ywl(x), 0.0]), u, n_in

    return xs, ys, ywl, wall_frame, y_panel


def coolant_shield(D, g):
    """The cover T 7.2.3 asks for (SHIELD above): the shield, its tabs and
    spacers, the inverter hoses' shrouds and the catch cans' guards. Sets
    D._coolant_covers: every cover's sheet as (name, o, u, v, outline) in
    the car's frame, both sides, for the rays."""
    import fs_bodywork as B

    S = SHIELD
    T = SHIELD_T
    zb, zt = S["z0"], S["z_top"]
    rx0, rx1, rz, ry = S["recess"]
    covers = []

    def cover(name, o, u, v, poly, mirror=True):
        o, u, v = (np.asarray(x_, float) for x_ in (o, u, v))
        covers.append((name, o, u, v, [tuple(p) for p in poly]))
        if mirror:
            covers.append((name + " (R)", mir(o), mir(u), mir(v),
                           [tuple(p) for p in poly]))

    xs, ys, ywl, wall_frame, y_panel = shield_wall_profile(g)
    SH_ = "Coolant shield"
    D.part(SH_, "aluminum_6061_t6", made("sheet", "1 mm 5052-H32 "
           "(6061 stands in), laser-cut, bent and riveted: the wall, the "
           "lid, the elbow's recess and the closing plate; its cut-outs "
           "close round the tabs and brackets that pass through it; "
           "drawing"), mirror=True, drawing=True,
           sheet={"material": "aluminum_6061_t6", "gauge": "1mm"})
    skip = {SH_, "Coolant shield tabs (frame weld-on)",
            "Coolant shield spacers", "Header tank (0.2 L)",
            "Inverter hose shroud L", "Inverter hose shroud R",
            "Catch can guard"}
    sh_x0, sh_x1, sh_z, sh_y, sh_zb = S["shroud"]
    cut_log = []
    # the cockpit surround's tabs and their screws' stacks (screw, panel,
    # tab, weld nut), which come down beside the SIS upper (fs_bodywork)
    beside = []
    # every other fastener's stack near it (a harness clip's nut, ...)
    for f in D.fasteners + D._shield_bolts:
        w_ = f["why"]
        if w_.endswith(" (R)") or any(k_ in w_ for k_ in (
                "coolant shield", "header tank", "shroud", "guard")):
            continue
        h_ = np.asarray(f["head"], float)
        # (where its nut's washer stands: a clip's screw has only its
        # length, its stack and two threads past it)
        g_ = f.get("grip", f["length"] - WASHER_T["M5"] - NUT_H_PLAIN["M5"]
                   - 2 * PITCH["M5"])
        beside.append({"k": "pipe", "name": "fastener", "od": 12.0,
                       "pts": [list(h_ - np.asarray(f["axis"]) * 6.0),
                               list(h_ + np.asarray(f["axis"]) *
                                    (f["length"] + 2.0))],
                       "stack": [(od_, [h_ + np.asarray(f["axis"]) * s_
                                        for s_ in ss]) for od_, ss in (
                           (10.2, (-6.0, g_ + 1.1)),
                           (9.4, (g_ + 1.0, g_ + 6.4)),
                           (5.2, (g_ + 6.3, f["length"] + 0.2)))
                           if ss[1] > ss[0]]})
    PS = B.panel_set(g)[0]["Cockpit surround L"]
    pl_s = PS["plane"]
    for f in PS["fasteners"]:
        tt = float(f["tab_t"])
        beside.append({"k": "plate", "name": "surround tab",
                       "o": [float(c) for c in pl_s.at(0.0, 0.0, -tt)],
                       "u": [float(c) for c in pl_s.u],
                       "n": [float(c) for c in pl_s.n],
                       "poly": [tuple(p) for p in f["tab"]], "t": tt})
        sc = pl_s.at(*f["screw_st"])
        # (its head on the panel's outer face, its stack to under the weld
        # nut on the tab, then its shank to its tip: cut by the nut's width
        # to the tip, the wall's edge trim left a ring open round it)
        under = tt + SURROUND_NUT_H
        beside.append({"k": "pipe", "name": "surround screw", "od": 11.0,
                       "pts": [list(sc + pl_s.n * B.PANEL_T),
                               list(sc - pl_s.n * under)]})
        tip = f["length"] - B.PANEL_T + 0.2
        if tip > under:
            beside.append({"k": "pipe", "name": "surround screw's tip",
                           "od": 5.2, "pts": [list(sc - pl_s.n * under),
                                              list(sc - pl_s.n * tip)]})
    # --- the elbow's recess: ledge, its wall, the ends --------------------
    ledge = [(rx0, ywl(rx0)), (rx1, ywl(rx1)), (rx1, ry + T), (rx0, ry + T)]
    # (its inner edge notched to what reaches over the wall there: a duct
    # clip's ear, on the left)
    over = []
    _sheet_cutouts(D, (0.0, 0.0, rz - T), (1, 0, 0), (0, 1, 0), (0, 0, 1), T,
                   ledge, skip, margin=0.0, extra=beside, found=over,
                   by_outline=True)
    D.body(SH_, dict(plate("recess ledge", (0.0, 0.0, rz - T), (1, 0, 0),
                           (0, 1, 0), ledge, T),
                     cut_bodies=[c for _, b, _ in over for c in (
                         _stack(b) if "stack" in b else [_solid(b)])]))
    cover("shield recess ledge", (0.0, 0.0, rz), (1, 0, 0), (0, 1, 0), ledge)
    # (its wall at y ry .. ry + T; the ends at the recess's x0 and x1)
    D.body(SH_, plate("recess wall", (rx0, ry + T, rz), (1, 0, 0),
                      (0, 0, 1), rect(0.0, rx1 - rx0, 0.0, zt - rz), T))
    cover("shield recess wall", (0.0, ry, 0.0), (1, 0, 0), (0, 0, 1),
          rect(rx0, rx1, rz, zt + T))
    for k, (xe, ox) in enumerate(((rx0, rx0 - T), (rx1, rx1))):
        D.body(SH_, plate(f"recess end {k + 1}", (ox, 0.0, 0.0), (0, 1, 0),
                          (0, 0, 1), rect(ywl(xe), ry + T, rz, zt), T))
        cover("shield recess end", (xe, 0.0, 0.0), (0, 1, 0), (0, 0, 1),
              rect(ywl(xe), ry + T, rz, zt + T))
    # --- the strip over the side panel's top, ahead of the wall -----------
    xf = S["x_front"]
    sx = [xf + T, 280.0, S["x0"]]
    sy = [y_panel(x, zt) for x in sx]
    for i, ((xa, ya), (xb, yb)) in enumerate(zip(zip(sx, sy),
                                                  zip(sx[1:], sy[1:]))):
        d_ = np.array([xb - xa, yb - ya, 0.0])
        Ln = float(np.linalg.norm(d_))
        u = d_ / Ln
        v = np.array([0.0, 0.0, 1.0])
        n = np.cross(u, v)
        o = np.array([xa, ya, 0.0]) - n * T
        D.body(SH_, plate(f"strip {i + 1}", o, u, v,
                          rect(0.0, Ln, S["strip_z0"], zt), T))
        cover("shield strip", np.array([xa, ya, 0.0]), u, v,
              rect(0.0, Ln, S["strip_z0"], zt + T))
    # --- the lid under the sidepod's top ---------------------------------
    inner = [(sx[0], sy[0]), (sx[1], sy[1]), (xs[0], ys[0])] + \
        [(x, y) for x, y in zip(xs[1:], ys[1:]) if x <= rx0] + \
        [(rx0, ry), (rx1, ry)] + \
        [(x, y) for x, y in zip(xs, ys) if rx1 <= x <= S["lid_x1"]]
    if inner[-1][0] < S["lid_x1"]:
        inner.append((S["lid_x1"], ywl(S["lid_x1"])))
    # (the lid widens behind the sidepod's front cap and its 20 mm round)
    x_pod = B.POD_X0 + B.POD_FRONT_R + 5.0
    # (behind the sidepod's rear cap, x 1120 on, only over the wall's
    # line: the cap's skin comes down there)
    outer = [(S["lid_x1"], ywl(S["lid_x1"]) + 20.0),
             (1120.0, ywl(1120.0) + 20.0), (1120.0, S["lid_out"]),
             (x_pod, S["lid_out"]), (x_pod, S["front_out"]),
             (sx[0], S["front_out"])]
    # (the physical plate keeps inboard of Sidepod's front/rear rounded caps
    # while the water-ray cover uses the full perimeter up to the surround)
    outer_plate = [(S["lid_x1"], ywl(S["lid_x1"]) + 4.0),
                   (1120.0, ywl(1120.0) + 4.0), (1120.0, S["lid_out"]),
                   (x_pod, S["lid_out"]),
                   (x_pod, y_panel(x_pod, zt) + 1.0),
                   (sx[0], sy[0] + 1.0)]
    lid = inner + outer_plate
    # (round the cockpit surround's tabs, screws and weld nuts, which come
    # down to the SIS upper's side through it, and the sidepods' top
    # screws into the surround: fs_bodywork.fasteners, fs_car_mount.
    # sidepod_screws)
    trims = 0
    found = []
    lid_h, _ = _sheet_cutouts(D, (0.0, 0.0, zt), (1, 0, 0), (0, 1, 0),
                              (0, 0, 1), T, lid, skip, g=g, extra=beside,
                              found=found, by_outline=True)
    for xq in (450.0, 850.0, 1050.0):
        lid_h.append((xq, B.side_y(g, xq) + B.POD_GAP + 4.0, 18.0))
    lh, lc = _split_openings(lid, lid_h)
    D.body(SH_, dict(plate("lid", (0.0, 0.0, zt), (1, 0, 0), (0, 1, 0), lid,
                           T, lh), cuts=lc))
    # (no edge trims in the lid: its cut-outs are round the cockpit
    # surround's tabs and screws and the sidepods' top screws, parts of
    # other stages a trim made here cannot be cut round -- filled, it took
    # the screws, their nuts and the sidepod's flange in)
    cover("shield lid", (0.0, 0.0, zt), (1, 0, 0), (0, 1, 0),
          [(x, y - 2.0) for x, y in inner] + outer)
    # --- the closing plate ahead of the sidepod's inner edge -------------
    # (with a wing past the sidepod's inner edge, in the open ahead of it:
    # 130 mm before the inlet, |y| 305-440, whose first 45 mm it shades)
    yo, (yw, zw0, zw1) = S["front_y_out"], S["wing"]
    edge = [(yo, zb), (yo, zw0), (yw, zw0), (yw, zw1), (yo, zw1), (yo, zt)]
    front = [(y_panel(xf, zb), zb)] + edge + [(y_panel(xf, zt), zt)]
    # (at x xf .. xf + T, behind the front hoop)
    D.body(SH_, plate("front", (xf + T, 0.0, 0.0), (0, 0, 1), (0, 1, 0),
                      [(z, y) for y, z in front], T))
    cover("shield front", (xf + T, 0.0, 0.0), (0, 1, 0), (0, 0, 1), front)
    # the header tank's two bolts, sealed in their holes
    edge_trim_part(D)
    for k, (a_, b_) in enumerate(D._header_bolts):
        D.body(EDGE_TRIM, cyl(f"header tank bolt seal {k + 1}", a_, b_,
                              HOLE["M5"] / 2.0, 2.5))
    # its outer edge faces forward in the open: a silicone bead pushed on
    # it, 3.5 mm round (T 2.4.1 asks 3)
    edge_trim_part(D)
    sheet_ = _solid(D.parts[SH_]["bodies"][-1])
    # (and its inner edge, 1 mm off the side panel's face, sealed to it: a
    # strip along the panel 5 mm deep, 0.12 off the panel, which waves by
    # as much; 1 mm deep, a line came through between the two)
    q0, qx, qz = (np.array([x_, y_panel(x_, z_), z_]) for x_, z_ in
                  ((xf, zb), (xf + 5.0, zb), (xf, zt)))
    e1 = unit(qx - q0)
    nin = unit(np.cross(e1, qz - q0))
    if nin[1] > 0:
        nin = -nin
    e2 = np.cross(nin, e1)
    if e2 @ (qz - q0) < 0:
        e1, q0, qx = -e1, qx, q0
        qz = np.array([xf + 5.0, y_panel(xf + 5.0, zt), zt])
        e2 = np.cross(nin, e1)
    L_ = float(np.linalg.norm(qx - q0))
    top_ = qz - q0
    D.body(EDGE_TRIM, dict(plate(
        "front seal", q0, e1, e2,
        [(0.0, 0.0), (L_, 0.0), (L_ + float(top_ @ e1), float(top_ @ e2)),
         (float(top_ @ e1), float(top_ @ e2))], 0.88),
        cut_bodies=[sheet_]))
    for k, (a_, b_) in enumerate(zip(edge, edge[1:])):
        a_, b_ = (np.array([xf + T / 2.0, *q]) for q in (a_, b_))
        w_ = unit(b_ - a_) * (EDGE_BEAD_R + 0.5)
        D.body(EDGE_TRIM, dict(cyl(f"front bead {k + 1}", a_ + w_, b_ - w_,
                                   EDGE_BEAD_R), cut_bodies=[sheet_]))
    # --- its tabs: on the SIS upper (the wall's top), on the SIS diagonal
    # (its bottom, on spacers) -------------------------------------------
    TB = "Coolant shield tabs (frame weld-on)"
    D.part(TB, "steel", made("sheet", "3 mm steel"), mirror=True,
           sheet={"material": "steel", "gauge": "3mm"})
    SP = "Coolant shield spacers"
    D.part(SP, "aluminum_6061_t6", made("turned", "6061 bushes, 10 OD "
           "x 5.5 bore, cut to the gap between each lower tab and the "
           "shield"), mirror=True)
    # (x 437 between the radiator's tabs; x 1060: at 1090 the nut met the
    # SIS diagonal under the upper)
    mounts = [("SIS upper L", 437.0, -26.0), ("SIS upper L", 900.0, -26.0),
              ("SIS upper L", 1060.0, -26.0),
              ("SIS diagonal rear L", 640.0, 0.0),
              ("SIS diagonal rear L", 905.0, 0.0)]
    for k, (mn, xm_, hb) in enumerate(mounts):
        m = member(g, mn)
        Q, _ = closest_on(m, (xm_, 300.0, 200.0 if "diag" in mn else 372.0))
        Q, _ = closest_on(m, (xm_, Q[1], Q[2]))
        _, _, wn_in = wall_frame(xm_)
        n_out = -wn_in
        if "diag" in mn:
            # holes beside the tube along it: the tab reaches up
            tb = tab(D, g, TB, mn, Q, n_out, [24.0], hole_a=(0.0,),
                     name=f"shield tab {k + 1}", b_hint=(0, 0, 1),
                     drilled=False)
        else:
            tb = tab(D, g, TB, mn, Q, n_out, [26.0], hole_a=(0.0,),
                     name=f"shield tab {k + 1}", b_hint=(0, 0, -1),
                     drilled=False)
        for h in tb["holes"]:
            h = np.asarray(h, float)
            p_in, _, _ = wall_frame(float(h[0]))
            gap = float((p_in - h) @ n_out)
            between = ()
            if gap > 1.5:
                D.body(SP, cyl(f"spacer {k + 1}", h, h + n_out * gap, 5.0))
                between = ((SP, "normal", gap + 0.5),)
            D.pattern("group", {
                "name": f"coolant shield mount {k + 1}", "owner": SH_,
                "between": between, "mate": TB, "origin": h + n_out * gap,
                "z": -n_out, "x": tb["u"], "points": [(0.0, 0.0)],
                "size": "M5", "std": "iso4762", "nut_std": "iso7042",
                "washer_under_nut": True, "owner_depth": T + 0.5,
                "mate_depth": gap + tb["t"] + 0.5, "head": "owner",
                "mirror": True})
    # --- the inverter hoses' shrouds: L to the TS bay's skirt, R to its
    # own inner face (the right side has no skirt) -----------------------
    for side, sgn in (("L", 1.0), ("R", -1.0)):
        P_ = f"Inverter hose shroud {side}"
        D.part(P_, "aluminum_6061_t6", made("sheet", "1 mm 5052-H32, "
               "bent: front, rear and top round the inverter hoses from the "
               "coolant shield's opening to the TS bay, its flanges riveted "
               "to the shield; drawing"), drawing=True,
               sheet={"material": "aluminum_6061_t6", "gauge": "1mm"})
        y_in = sh_y
        # (0.1 short of the wall's inner face at each one's near corner: the
        # wall runs out across them. 0.5 short, lines from the hoses to the
        # driver ran between the wall and the front's and the top's edges)
        yo = ywl(sh_x0 - T) - 0.1
        y_o1 = ywl(sh_x1 - T) - 0.1

        def Y(y):
            return sgn * y
        # front and rear faces (y, z), to the wall's inner face: the front
        # at x x0 - T .. x0, the rear at x1 - T .. x1 (a plate in (z, y)
        # stands along -x from its origin)
        for nm, x_, yo_ in (("front", sh_x0, yo), ("rear", sh_x1, y_o1)):
            # (the front reaches inboard past the TS bay front plate's
            # edge, |y| 259, and turns back to it: SHROUD_RETURN)
            y0 = SHROUD_RETURN_Y if nm == "front" else y_in
            pts = [(Y(y0), sh_zb), (Y(yo_), sh_zb), (Y(yo_), sh_z + T),
                   (Y(y0), sh_z + T)]
            if nm == "front":       # (under the top, where that runs)
                pts = pts[:2] + [(Y(yo_), sh_z), (Y(y_in), sh_z),
                                 (Y(y_in), sh_z + T)] + pts[3:]
            fpoly = [(z, y) for y, z in pts]
            found = []
            fh, who = _sheet_cutouts(D, (x_, 0.0, 0.0), (0, 0, 1),
                                     (0, 1, 0), (-1, 0, 0), T, fpoly, skip,
                                     g=g, found=found)
            cut_log += who
            fh, fc = _split_openings(fpoly, fh)
            if side == "L":     # (the trims' part is mirrored)
                trims += edge_trims(D, f"shroud {nm}", (x_, 0.0, 0.0),
                                    (0, 0, 1), (0, 1, 0), T, fpoly, fh, fc,
                                    found)
            D.body(P_, dict(plate(nm, (x_, 0.0, 0.0), (0, 0, 1), (0, 1, 0),
                                  fpoly, T, fh), cuts=fc))
            cover(f"shroud {nm} {side}", (x_, 0.0, 0.0), (0, 1, 0),
                  (0, 0, 1), pts, mirror=False)
        # the front's return to the TS bay front plate: a line from the
        # hoses ran forward between the front's inner edge and the plate's
        # outer edge, 8 mm apart in x (T 7.2.3); on each side, its sheet
        # at |y| SHROUD_RETURN_Y - T .. SHROUD_RETURN_Y
        xr1 = ENC["x"][0] - 2.5     # the front plate FR4's face
        rpts = [(sh_x0 - T, sh_zb), (xr1, sh_zb), (xr1, sh_z + T),
                (sh_x0 - T, sh_z + T)]
        y_r = SHROUD_RETURN_Y if side == "L" else -(SHROUD_RETURN_Y - T)
        D.body(P_, plate("front return", (0.0, y_r, 0.0),
                         (1, 0, 0), (0, 0, 1), rpts, T))
        cover(f"shroud front return {side}",
              (0.0, Y(SHROUD_RETURN_Y), 0.0), (1, 0, 0), (0, 0, 1), rpts,
              mirror=False)
        top = [(sh_x0 - T, Y(y_in)), (sh_x1, Y(y_in)), (sh_x1, Y(y_o1)),
               (sh_x0 - T, Y(yo))]
        found = []
        th, who = _sheet_cutouts(D, (0.0, 0.0, sh_z), (1, 0, 0), (0, 1, 0),
                                 (0, 0, 1), T, top, skip, g=g, found=found)
        cut_log += who
        th, tc = _split_openings(top, th)
        if side == "L":
            trims += edge_trims(D, "shroud top", (0.0, 0.0, sh_z),
                                (1, 0, 0), (0, 1, 0), T, top, th, tc, found)
            # the SIS diagonal crosses the shroud's corner, in through its
            # front and out through its top: sleeved between the two (a
            # frame tube is no cover, and every line that came in through
            # the tube's section there reached the driver), off the TS
            # bay's skirt
            m_ = member(g, "SIS diagonal rear L")
            a_, b_ = (np.asarray(q, float) for q in
                      (m_["points"][0], m_["points"][-1]))
            w_ = unit(b_ - a_)
            ro = m_["od"] / 2.0 + SLEEVE_T
            big = 2.0 * ro
            p0 = a_ + w_ * ((sh_x0 - a_[0]) / w_[0] - big)
            p1 = a_ + w_ * ((sh_z - a_[2]) / w_[2] + 2.0 * big)
            lo, hi = np.minimum(p0, p1) - 40.0, np.maximum(p0, p1) + 40.0
            D.body(EDGE_TRIM, dict(
                cyl("shroud tube sleeve", p0, p1, ro), cut_bodies=[
                    {"k": "pipe", "name": "tube", "od": m_["od"],
                     "wall": 0.0, "pts": [list(a_), list(b_)]},
                    box("ahead", (lo[0], sh_x0), (lo[1], hi[1]),
                        (lo[2], hi[2])),
                    box("over", (lo[0], hi[0]), (lo[1], hi[1]),
                        (sh_z, hi[2])),
                    box("skirt", (lo[0], hi[0]), (lo[1], y_in),
                        (lo[2], hi[2]))]))
        D.body(P_, dict(plate("top", (0.0, 0.0, sh_z), (1, 0, 0), (0, 1, 0),
                              top, T, th), cuts=tc))
        cover(f"shroud top {side}", (0.0, 0.0, sh_z), (1, 0, 0), (0, 1, 0),
              top, mirror=False)
        if side == "R":
            # its inner face (y_in .. y_in + T out from the car's centre),
            # on the right only (the left has the TS bay's skirt), from the
            # top up past the TS bay lid's top (under the lid's edge the
            # hoses were in sight), 15 mm ahead of the front: lines from the
            # hoses, inboard of it, ran up past the top's inner edge to the
            # driver's arm. Under the top it stands open: the lower rail,
            # the enclosure's floor and the hoses take that space. Fitted to
            # the SIS diagonal, which runs along it (as one rectangular
            # cut-out round the tube it was open to z 205)
            zi1 = ENC["lid_z"] + ENC["lid"] + 30.0
            inn = rect(sh_x0 - 15.0, sh_x1 - T, sh_z + T, zi1)
            m_ = member(g, "SIS diagonal rear R")
            ic, who = _sheet_cutouts(D, (0.0, -y_in, 0.0), (1, 0, 0),
                                     (0, 0, 1), (0, -1, 0), T, inn, skip)
            cut_log += who
            ihh, ihc = _split_openings(inn, ic)
            D.body(P_, dict(plate("inner", (0.0, -y_in, 0.0), (1, 0, 0),
                                  (0, 0, 1), inn, T, ihh), cuts=ihc,
                            cut_bodies=[
                                {"k": "pipe", "name": "tube",
                                 "od": m_["od"], "wall": 0.0,
                                 "pts": [[float(v) for v in q]
                                         for q in m_["points"]]}]))
            cover(f"shroud inner {side}", (0.0, Y(y_in), 0.0), (1, 0, 0),
                  (0, 0, 1), inn, mirror=False)
        # its flanges on the shield's wall (inboard of it, 0.6 off its
        # inner face), each parallel to the wall it lies on and an M4
        # through it and the wall square to both: the wall runs a few
        # degrees off x, and a bolt along y met its hole as an ellipse, so
        # the fit found no rim on the far face to end at before the pump
        for k, (xa_, xb_) in enumerate(((sh_x0 - T - 14.0, sh_x0 - T),
                                        (sh_x1, sh_x1 + 14.0))):
            xc = (xa_ + xb_) / 2.0
            s_ = (ywl(xb_) - ywl(xa_)) / (xb_ - xa_)
            # inboard normal of this side's wall, and the flange's u with
            # u x z = n (so the plate stands from its origin inboard)
            n_ = np.array([s_, -sgn, 0.0]) / math.hypot(s_, 1.0)
            u_ = np.array([-n_[1], n_[0], 0.0])
            wc = np.array([xc, Y(ywl(xc)), 0.0])     # the wall's inner face
            fo = wc + n_ * 0.6 - u_ * 7.0
            D.body(P_, plate(f"flange {k + 1}", (fo[0], fo[1], 70.0), u_,
                             (0, 0, 1), rect(0.0, 14.0, 0.0, 70.0), T, ()))
            sp_shr = {
                "name": f"shroud {side} flange {k + 1}", "owner": SH_,
                "mate": P_, "origin": np.array([xc, Y(ywl(xc)), 105.0]),
                "z": n_, "x": u_, "points": [(0.0, 0.0)],
                "size": "M4", "std": "iso4762", "nut_std": "iso7040",
                "washer_under_nut": True, "owner_depth": T + 0.5,
                "mate_depth": 0.6 + T + 0.5, "head": "mate"}
            if side == "R":
                sp_shr["owner_mirrored"] = True
                sp_shr["owner_pattern"] = f"shroud L flange {k + 1}"
            D.pattern("group", sp_shr)
    # --- the wall, a sheet per stretch between the xs -------------------
    for i, ((xa, ya), (xb, yb)) in enumerate(zip(zip(xs, ys),
                                                  zip(xs[1:], ys[1:]))):
        d_ = np.array([xb - xa, yb - ya, 0.0])
        Ln = float(np.linalg.norm(d_))
        u = d_ / Ln
        v = np.array([0.0, 0.0, 1.0])
        n = np.cross(u, v)                    # inboard
        top = rz if (xa >= rx0 - 1e-6 and xb <= rx1 + 1e-6) else zt
        poly = rect(0.0, Ln, zb, top)
        o = np.array([xa, ya, 0.0]) - n * T   # its outer face
        found = []
        holes, who = _sheet_cutouts(D, o, u, v, n, T, poly, skip, g=g,
                                    extra=beside, found=found)
        cut_log += who
        if xa <= sh_x0 < xb or xa < sh_x1 <= xb or (sh_x0 <= xa and
                                                    xb <= sh_x1):
            # the inverter hoses' way into the shroud
            # (from 6 mm behind its front: no line comes round its edge)
            a0 = max(1.0, (sh_x0 + 6.0 - xa) / u[0])
            a1 = min(Ln - 1.0, (sh_x1 - T - 1.0 - xa) / u[0])
            holes.append((0.0, 0.0, 0.0, rect(a0, a1, sh_zb + 10.0,
                                              sh_z - 5.0)))
        wh, wc = _split_openings(poly, holes)
        D.body(SH_, dict(plate(f"wall {i + 1}", o, u, v, poly, T, wh),
                         cuts=wc))
        # (under the recess the ledge lies over the wall's top: the trim
        # ends under it)
        trims += edge_trims(D, f"wall {i + 1}", o, u, v, T,
                            rect(0.0, Ln, zb, rz - T) if top == rz else poly,
                            wh, wc, found)
        if trims and not getattr(D, "_trims_bonded", False):
            # the trims cast in the wall's cut-outs, bonded to their edges
            # (one joint holds the part: the app joins every face pair
            # that touches)
            q = tuple(D._trim_sites[0]["point"])
            D.joint("bond", (EDGE_TRIM, q, "plane", None, None),
                    (SH_, q, "plane", None, None),
                    "the edge trims cast in the shield wall's cut-outs, "
                    "bonded to their edges", mirror=True)
            D._trims_bonded = True
        cover("shield wall", np.array([xa, ya, 0.0]), u, v,
              rect(0.0, Ln, zb, top + T))
    # on the right the wall is the left's mirror, and what stands on one
    # side only (the left duct's harness clips) leaves its opening there
    # round nothing: a plate bonded over it, on the wall's outer face
    BP = "Coolant shield blanking plates (right)"
    for sl in list(D._trim_seals):
        if not sl["name"].startswith("wall ") or not any(
                pn in D.parts and not D.parts[pn]["mirror"]
                for pn, _ in sl["bodies"]):
            continue
        if BP not in D.parts:
            D.part(BP, "aluminum_6061_t6", made("sheet", "1 mm 5052-H32 "
                   "(6061 stands in), bonded over the wall's openings that "
                   "only the left side's harness clips pass"),
                   sheet={"material": "aluminum_6061_t6", "gauge": "1mm"})
        a0, a1, c0, c1 = sl["rect"]
        o, u = mir(np.asarray(sl["o"], float)), mir(np.asarray(sl["u"],
                                                               float))
        out_ = -mir(np.cross(sl["u"], sl["v"]))      # away from the car
        # (under the recess's ledge, where the wall ends under it)
        c1_ = min(c1 + 5.0, rz - T - 0.1) if c1 > rz - 2.0 and c1 <= rz \
            else c1 + 5.0
        pts = rect(a0 - 5.0, a1 + 5.0, c0 - 5.0, c1_)
        n_ = np.cross(u, sl["v"])
        D.body(BP, plate(f"{sl['name']} blank",
                         o if n_ @ out_ > 0 else o + out_ * T, u, sl["v"],
                         pts, T))
        q = o + u * (a0 - 2.5) + np.array([0.0, 0.0, c0 - 2.5])
        D.joint("bond", (BP, tuple(q), "plane", None, tuple(-out_)),
                (f"{SH_} (R)", tuple(q), "plane", None, tuple(out_)),
                f"the blanking plate over {sl['name']}'s opening, right")
    # --- the catch cans' guards, in the hoop's plane ahead of them -------
    GD = "Catch can guard"
    D.part(GD, "aluminum_6061_t6", made("sheet", "1 mm 5052-H32 on a tab "
           "on the main hoop's leg, behind it: the catch can's cover (T "
           "7.2.3), a grommeted hole for the overflow hose"), mirror=True,
           sheet={"material": "aluminum_6061_t6", "gauge": "1mm"})
    tb = tab(D, g, "Coolant shield tabs (frame weld-on)", "Main hoop",
             (1153.0, 300.0, 470.0), (1, 0, 0), [24.0, 44.0], hole_a=(0.0,),
             name="catch can guard tab", b_hint=(0, 1, 0), drilled=False)
    gx = float(tb["o"][0])
    gpoly = [(z, y) for y, z in S["guard"]]
    found = []
    holes, who = _sheet_cutouts(D, (gx + T, 0.0, 0.0), (0, 0, 1),
                                (0, 1, 0), (-1, 0, 0), T, gpoly,
                                {GD, SH_, "Coolant shield tabs (frame "
                                 "weld-on)"}, g=g, found=found)
    cut_log += who
    can_in = np.asarray(D._cool["can_in"][0], float)
    holes.append((float(can_in[2]), float(can_in[1]), GUARD_HOLE_D))
    h0, h1 = (np.asarray(tb["holes"][i], float) for i in (0, 1))
    D.pattern("group", {
        "name": "catch can guard", "owner": TB, "mate": GD,
        "origin": h0, "z": (1.0, 0.0, 0.0), "x": unit(h1 - h0),
        "points": [(0.0, 0.0), (float(np.linalg.norm(h1 - h0)), 0.0)],
        "size": "M5", "std": "iso4762", "nut_std": "iso7042",
        "washer_under_nut": True, "owner_depth": tb["t"] + 0.5,
        "mate_depth": T + 0.5, "head": "mate", "mirror": True})
    gh, gc = _split_openings(gpoly, holes)
    # (0.1 short of its rear face: the firewall's grommets' lips end there)
    trims += edge_trims(D, "guard", (gx + T - 0.1, 0.0, 0.0), (0, 0, 1),
                        (0, 1, 0), T - 0.1, gpoly, gh, gc, found)
    # the overflow hose's grommet: the hose bends through it, so its bore
    # is wider than the hose by what it wanders there
    D.body(EDGE_TRIM, cyl("guard grommet", (gx, can_in[1], can_in[2]),
                          (gx + T, can_in[1], can_in[2]),
                          GUARD_HOLE_D / 2.0, GUARD_BORE_D / 2.0))
    D.body(GD, dict(plate("guard", (gx + T, 0.0, 0.0), (0, 0, 1), (0, 1, 0),
                          gpoly, T, gh), cuts=gc))
    cover("catch can guard", (gx, 0.0, 0.0), (0, 1, 0), (0, 0, 1),
          S["guard"])
    D._coolant_covers = covers
    D._shield_cutouts = cut_log
    return {"cutouts": cut_log, "covers": len(covers), "edge_trims": trims}


def tsac_fan_guards(D):
    """The TSAC's fan openings in its lid (fs_accumulator.FAN_HOLE) behind
    perforated stainless (T 7.3.5, EV 4.5.1), bonded to the lid's top
    round each opening, clear of the fans' screw heads."""
    import fs_accumulator as A
    GT = "TSAC fan guard (perforated stainless)"
    gt = GUARD["t"]
    xc = (A.FAN_X[0] + A.FAN_X[1]) / 2.0
    D.part(GT, "steel", made("sheet", f"{gt} mm 304 stainless, perforated "
           f"R{GUARD['tsac_hole']:.0f} T{GUARD['tsac_pitch']:.0f}, "
           "laser-cut, bonded (3M VHB 4950) round the lid's opening"),
           sheet={"material": "steel", "gauge": "1mm"}, mirror=True)
    assert abs(A.FAN_Y[0] + A.FAN_Y[1]) < 1e-6      # (the right one the
    #                                                  left's mirror image)
    w = 110.0
    yc = A.FAN_Y[0]
    heads = [(xc + sx * 41.25 - (xc - w / 2.0),
              yc + sy * 41.25 - (yc - w / 2.0), 9.0)
             for sx in (-1, 1) for sy in (-1, 1)]
    D.body(GT, plate("guard", (xc - w / 2.0, yc - w / 2.0, A.Z_TOP),
                     (1, 0, 0), (0, 1, 0), rect(0, w, 0, w), gt,
                     heads + perforation((w / 2.0, w / 2.0),
                                         A.FAN_HOLE / 2.0,
                                         GUARD["tsac_hole"],
                                         GUARD["tsac_pitch"])))
    D.joint("bond", (GT, (xc + 50.0, yc, A.Z_TOP), "plane", None,
                     (0, 0, -1)),
            ({"ext": ["Accumulator", "TSAC box", A.PARTS["lid"]]},
             (xc + 50.0, yc, A.Z_TOP), "plane", None, (0, 0, 1)),
            "the TSAC fan guard bonded on the lid round its opening",
            mirror=True)
    return {"holes_mm": GUARD["tsac_hole"], "pitch_mm": GUARD["tsac_pitch"]}


def leg_cover(D, g, st, rm):
    """T 5.9.1 / 5.9.2: the steering's moving parts in the footwell (the
    tie rods leaving the rack's housing, the pinion's stub, the lower
    U-joint and the intermediate shaft up to the front hoop) behind
    removable covers of 1 mm 5052: a tunnel over the rack on its strip and
    a channel along the shaft, each on quarter-turn fasteners (Dzus) so
    they come off for the mounts' inspection."""
    sx0, sx1 = rm["strip"]["x"]
    top = rm["top_z"]                  # the rack clamps' tops: the lid on
    #                                    them (the rack's housing, under
    #                                    them, is fixed; what moves is the
    #                                    bar in it and the tie rods' inner
    #                                    ends past its ends)
    yh = 175.0                         # inside the front lower wishbones'
    #                                    pivot bolts (|y| 185)
    w = 32.0                           # the shaft's channel: |y| < w + t
    t = 1.0
    RC = "Steering cover, rack (5052 1 mm)"
    D.part(RC, "aluminum_6061_t6", made("sheet", "1 mm 5052: a lid over "
           "the rack on its clamps, either side of the shaft's channel, "
           "on Dzus quarter-turn fasteners (T 5.9.2: removable)"),
           sheet={"material": "aluminum_6061_t6", "gauge": "1mm"})
    for nm, ys in (("left", (w + t, yh)), ("right", (-yh, -w - t))):
        D.body(RC, box(f"lid {nm}", (sx0 - 5.0, sx1 + 5.0), ys,
                       (top, top + t)))
    cl = rm["clamps"][0]
    yc_ = 0.5 * (cl["y"][0] + cl["y"][1])
    for hand in (1.0, -1.0):
        # (on the clamp's strap: its top, a cylinder about the rack)
        D.joint("clip", (RC, (0.5 * (sx0 + sx1), hand * yc_, top), "plane",
                         None, (0, 0, -1)),
                ({"ext": ["Cockpit (car)", "Rack mount"]},
                 (rm["centre_xz"][0], hand * yc_, top), "cylinder",
                 top - rm["centre_xz"][1], None),
                f"the rack's lid on its clamp ({'LR'[hand < 0]}, Dzus)")
    # the shaft's channel: from the tunnel's top over the pinion's stub
    # and the lower U-joint, along the shaft to the front hoop
    J2, J1 = np.array([st["J2"][0], st["J2"][1]]), \
        np.array([st["J1"][0], st["J1"][1]])
    xf = g.lay["x_fh"]
    d_ = unit(np.append(J1 - J2, 0.0))[[0, 1]]
    tf = (xf - J2[0]) / d_[0]
    P1 = J2 + d_ * tf                         # the shaft at the hoop
    nrm = np.array([-d_[1], d_[0]])           # up-and-back, off the shaft
    if nrm[1] < 0:
        nrm = -nrm
    r = 28.0                                  # the U-joint's 40 mm and room
    zb = top + t                              # on the lid's level
    poly = [(J2[0] - 22.0, zb), (J2[0] + 22.0, zb),
            tuple(P1 - nrm * r * 0.4), tuple(P1 + nrm * r),
            tuple(J2 + nrm * r - d_ * 25.0)]
    SC_ = "Steering cover, shaft (5052 1 mm)"
    D.part(SC_, "aluminum_6061_t6", made("sheet", "1 mm 5052, folded: a "
           "channel over the lower U-joint and the intermediate shaft to "
           "the front hoop, on Dzus fasteners to the rack's tunnel"),
           sheet={"material": "aluminum_6061_t6", "gauge": "1mm"})
    for nm, y0 in (("left", w), ("right", -w - t)):
        D.body(SC_, {"k": "prism_xz", "name": nm,
                     "poly": [(float(a), float(b)) for a, b in poly],
                     "y": (y0, y0 + t), "holes": []})
    # its top along the shaft (the outline's upper edge), and its back
    q0 = J2 + nrm * r - d_ * 25.0
    q1 = P1 + nrm * r
    D.body(SC_, {"k": "prism_xz", "name": "top", "poly": [
        (float(q0[0]), float(q0[1])), (float(q1[0]), float(q1[1])),
        (float(q1[0] - nrm[0] * t), float(q1[1] - nrm[1] * t)),
        (float(q0[0] - nrm[0] * t), float(q0[1] - nrm[1] * t))],
        "y": (-w, w), "holes": []})
    # its sides' feet on the lid's inner edges (a flange each, Dzus)
    for hand in (1.0, -1.0):
        D.body(SC_, box(f"foot {'LR'[hand < 0]}", (J2[0] - 22.0,
                                                    J2[0] + 22.0),
                        (w + t, w + t + 8.0) if hand > 0 else
                        (-w - t - 8.0, -w - t), (zb, zb + t)))
        D.joint("clip", (SC_, (J2[0], hand * (w + t + 4.0), zb), "plane",
                         None, (0, 0, -1)),
                (RC, (J2[0], hand * (w + t + 4.0), zb), "plane", None,
                 (0, 0, 1)), "the shaft's channel on the rack's lid (Dzus)")
    return {"rack_cover": {"x": [sx0 - 5.0, sx1 + 5.0], "y": [-yh, yh],
                           "z": [top, top + t]},
            "shaft_cover": {"poly": [list(map(float, p)) for p in poly],
                            "y": [-w - t, w + t]},
            "zone_x": [C_pedal_x(st) + 100.0, xf]}


# The footwell's sides (T 5.9.1): the front rockers, dampers and the anti-roll
# bar's journals work in and against the side truss between the footwell's
# second post and the front hoop, open to the driver's shins; and EV 4.4.3: a
# front motor lead broken at its duct's end swings through the side panel's
# opening round them into the footwell (round 24: 18 of 18 000 rays from its
# gland met the driver's knees, at 290-313 mm, through the side at z 254-302;
# past a sheet to z 250-338 one of the right gland's still got by its edge, so
# it reaches 5-10 mm further each way). A 1 mm 5052 sheet a side closes it,
# inboard of everything the truss carries (the anti-roll bar's journal sleeve
# reaches in to |y| 202.5, its tab to 206, the rocker's tab to 209.5): its
# outer face at |y| LEG_SHIELD["y"], from ahead of the knees' rays to the
# front hoop's diagonal, from over the footwell cover to under the bulkhead's
# upper support. Held on two M5 a side through spacers to tabs welded to the
# footwell's second post and under that support (T 5.9.2: it comes off with
# two nuts). The anti-roll bar crosses it in a hole, and between the two a
# tube covers the bar.
LEG_SHIELD = {"y": 200.0, "x": (-100.0, 118.0), "z": (240.0, 343.0),
              "t": 1.0, "bar_gap": 4.0,
              # the tabs (member, x, z of the hole; None: hole_below_mm
              # under the member's axis): on the footwell's second post
              # under the anti-roll bar's and the rocker's tabs, and under
              # the bulkhead's upper support aft of the rocker's
              "tabs": (("Footwell post 2", -24.0, 270.0),
                       ("Bulkhead support upper", 70.0, None)),
              "hole_below_mm": 20.0}
LEG_SHIELD_PART = "Leg shield, footwell side (5052 1 mm)"


def leg_shields(D, g):
    """The footwell sides' shields (LEG_SHIELD): a flat sheet a side, its
    outer face at |y| LEG_SHIELD["y"]; on each, two M5 through an
    aluminium spacer into a steel tab welded to the frame (LEG_SHIELD
    ["tabs"]; the pattern a P-clip's ear uses); the anti-roll bar's
    crossing holed and covered by a tube between the sheets."""
    import fs_dynamics as DY
    import fs_hardpoints as H
    L = LEG_SHIELD
    y0, t = L["y"], L["t"]
    (x0, x1), (z0, z1) = L["x"], L["z"]
    hp = H.load()
    gc = H.corner("front", hp["solution"]["front"])
    C = np.asarray(gc["ARBC"], float)
    bar_r = DY.SETUP["front"]["bar_mm"] / 2.0 + L["bar_gap"]
    D.part(LEG_SHIELD_PART, "aluminum_6061_t6", made(
        "sheet", "1 mm 5052, cut and its edges folded; two M5 a side "
        "(T 5.9.2: removable)"),
        sheet={"material": "aluminum_6061_t6", "gauge": "1mm"})
    TB = "Leg shield tabs (frame weld-on)"
    D.part(TB, "steel", made("sheet", "3 mm steel, welded on"),
           sheet={"material": "steel", "gauge": "3mm"})
    SP = "Leg shield spacers"
    D.part(SP, "aluminum_6061_t6", made("turned", "6061 bar, drilled 5.5, "
           "cut to length; drawing"), drawing=True)
    holes = []
    for mn, x, z in L["tabs"]:
        if z is None:
            Q, _ = closest_on(member(g, mn + " L"), (x, y0, 330.0))
            z = float(Q[2]) - L["hole_below_mm"]
        holes.append((mn, x, z))
    spacers = []
    for hand in (1.0, -1.0):
        nm = "L" if hand > 0 else "R"
        ys = hand * y0
        # the sheet: its outer face at y0, 1 mm inboard of it, holed
        # for the anti-roll bar's cover
        if hand > 0:
            o_, v_ = (x0, y0, z0), (0.0, 0.0, 1.0)
            hb_ = float(C[2]) - z0
        else:
            o_, v_ = (x0, -y0, z1), (0.0, 0.0, -1.0)
            hb_ = z1 - float(C[2])
        D.body(LEG_SHIELD_PART, plate(f"sheet {nm}", o_, (1.0, 0.0, 0.0),
                                      v_, rect(0.0, x1 - x0, 0.0, z1 - z0),
                                      t, [(float(C[0]) - x0, hb_,
                                           2.0 * bar_r)]))
        nn = np.array([0.0, -hand, 0.0])          # off the tube, inboard
        for k, (mn, x, zh) in enumerate(holes):
            mname = f"{mn} {nm}"
            near = np.array([x, ys, zh])
            base, u, b, _, _ = frame_of(g, mname, near, nn)
            ha, hb = float((near - base) @ u), float((near - base) @ b)
            tb = tab(D, g, TB, mname, near, nn, [hb], hole_a=(ha,),
                     name=f"leg shield tab {nm} {k + 1}", drilled=False)
            hc = np.asarray(tb["holes"][0], float)   # on its inboard face
            gap = float(abs(hc[1]) - y0)              # its face to the sheet
            spacers.append(round(gap, 1))
            P_sheet = np.array([float(hc[0]), ys, float(hc[2])])
            D.body(SP, cyl(f"spacer {nm} {k + 1}", P_sheet, hc, 5.0))
            # (the bolt from inside the cockpit: its head on the sheet, its
            # nut on the tab's far face; the joint's frame on the sheet's
            # face against the spacer, Z into the stack, as clip()'s ear)
            D.pattern("group", {
                "name": f"leg shield {nm} {k + 1}", "owner": LEG_SHIELD_PART,
                "between": ((SP, "normal", gap + 0.5),), "mate": TB,
                "origin": P_sheet, "z": -nn, "x": [1.0, 0.0, 0.0],
                "points": [(0.0, 0.0)], "size": "M5", "std": "iso4762",
                "nut_std": "iso7042", "washer_under_nut": True,
                "owner_depth": t + 0.5, "mate_depth": gap + TAB_T + 0.5,
                "head": "owner"})
    SL = "ARB bar cover, front (6061 tube)"
    D.part(SL, "aluminum_6061_t6", made(
        "tube", f"6061 tube {2.0 * bar_r:.0f} x {L['bar_gap'] / 2.0:g} cut "
        "to length, its ends in the footwell shields' holes"))
    D.body(SL, cyl("tube", (C[0], -y0, C[2]), (C[0], y0, C[2]),
                   bar_r, bar_r - L["bar_gap"] / 2.0))
    # (its ends through the sheets' holes, which hold it)
    q = (float(C[0]), y0 - t / 2.0, float(C[2]) + bar_r)
    D.joint("clip", (SL, q, "cylinder", bar_r, None),
            (LEG_SHIELD_PART, q, "cylinder", bar_r, None),
            "the anti-roll bar's cover in the footwell shields' holes")
    return {"y": y0, "x": [x0, x1], "z": [z0, z1],
            "tabs": [list(h) for h in holes],
            "spacers_mm": spacers,
            "bar_cover_od_mm": round(2.0 * bar_r, 1),
            "bar_at": [round(float(C[0]), 1), round(float(C[2]), 1)],
            "bar_cover": SL}


def C_pedal_x(st):
    import fs_spec as S
    return S.PEDAL_FACE_X


PAD = {"wall": 19.0, "reach_mm": 300.0, "min_mm": 12.0,
       "vendor": "Longacre Racing", "pn": "SFI 45.1 roll bar padding, "
       "3 ft (52-49910)"}


def roll_bar_padding(D, g, hr):
    """T 5.8.1: every stretch of the roll bar, its bracing and the chassis
    the helmet might touch, padded with SFI 45.1 foam (>= 12 mm): the
    members within PAD reach of the helmet's centre (its 150 mm radius
    and 150 mm of the head's movement in the belts, the neck's stretch), but where the head
    restraint's plate stands between them and the helmet."""
    import fs_controls as C
    p = C.percy()
    hc = np.array([p["head"][0], 0.0, p["head"][1]])
    PD = "Roll bar padding (SFI 45.1)"
    rows = []
    nearest = (1e9, None)
    for m in g.members:
        pts = [np.asarray(q, float) for q in m["points"]]
        for a, b in zip(pts, pts[1:]):
            L = float(np.linalg.norm(b - a))
            n = max(2, int(L / 10.0))
            ts = np.linspace(0.0, 1.0, n)
            near = []
            for t_ in ts:
                q = a + t_ * (b - a)
                dd = float(np.linalg.norm(q - hc)) - m["od"] / 2.0
                # behind the head restraint's plate (its outline, seen
                # from the helmet): covered
                # (and the pad's own radius past the plate's edges: its
                # stand-offs and its top are there)
                rp = m["od"] / 2.0 + PAD["wall"] + 3.0
                behind = (q[0] > hr["plate"]["x"][0] - rp and
                          hr["plate"]["y"][0] - rp <= q[1] <=
                          hr["plate"]["y"][1] + rp and
                          hr["plate"]["z"][0] - rp <= q[2] <=
                          hr["plate"]["z"][1] + rp)
                if not behind and dd < nearest[0]:
                    nearest = (dd, m["name"])
                near.append(dd <= PAD["reach_mm"] and not behind)
            # each unbroken stretch in reach (the head restraint's plate
            # breaks one, its stand-offs clamp the tube there)
            runs_, cur = [], []
            for i, k in enumerate(near):
                if k:
                    cur.append(i)
                elif cur:
                    runs_.append(cur)
                    cur = []
            if cur:
                runs_.append(cur)
            for idx in runs_:
                q0 = a + ts[idx[0]] * (b - a)
                q1 = a + ts[idx[-1]] * (b - a)
                if float(np.linalg.norm(q1 - q0)) < 20.0:
                    continue
                rows.append({"member": m["name"],
                             "from": [round(float(v), 1) for v in q0],
                             "to": [round(float(v), 1) for v in q1],
                             "od": m["od"]})
    if rows:
        D.part(PD, "plastic_black", bought(
            PAD["vendor"], PAD["pn"], None, None, "SFI 45.1 high-density "
            "foam, 3/4 in wall, split and taped round the tube (the "
            "rule's >= 12 mm); the designation to confirm",
            verified=False))
        for k, r_ in enumerate(rows):
            od = r_["od"] + 2.0 * PAD["wall"] + 0.1
            D.body(PD, {"k": "pipe", "name": f"pad {k + 1} ({r_['member']})",
                        "pts": [r_["from"], r_["to"]], "od": od,
                        "wall": PAD["wall"], "rb": od,
                        "look": SH.BLACK})
            fa, ta = np.asarray(r_["from"]), np.asarray(r_["to"])
            mid = (fa + ta) / 2.0
            e = SH.any_perp(unit(ta - fa))       # square to the tube
            D.joint("clamp", (PD, tuple(mid + e * (r_["od"] / 2.0 + 0.05)),
                              "cylinder", r_["od"] / 2.0 + 0.05, None),
                    ({"ext": ["Frame (car)", "Frame"]},
                     tuple(mid + e * r_["od"] / 2.0),
                     "cylinder", r_["od"] / 2.0, None),
                    f"the padding taped round {r_['member']}")
    return {"pads": rows, "wall_mm": PAD["wall"], "min_mm": PAD["min_mm"],
            "nearest_unpadded_mm": round(nearest[0], 1),
            "nearest_member": nearest[1], "reach_mm": PAD["reach_mm"],
            "pass": PAD["wall"] >= PAD["min_mm"],
            "how": "frame members within 300 mm of the helmet's centre "
            "(its 150 mm and 150 mm of movement in the belts), but behind "
            "the head restraint's plate"}


# the ready-to-drive sound (EV 4.12): its rating and what the car takes off
# it at 2 m (ESTIMATED: the cowl's cheek it sits in, the cockpit's sides)
RTDS = {"part": "Ready-to-drive sound (Moflash AE20M, 24 V)", "mass_g": 45.0,
        "db_at_1m": 95.0, "loss_db": (0.0, 6.0),
        "old": {"part": "Mallory PK-20A35EW-24VQ", "db": 95.0, "at_m": 0.3}}


def rtds_level():
    """EV 4.12.2: the level at 2 m round the car, by the inverse square
    law from the sounder's rating, less the car's loss; and the old
    Mallory's (the negative control)."""
    import math as _m
    l2 = RTDS["db_at_1m"] - 20.0 * _m.log10(2.0)
    lo, hi = l2 - RTDS["loss_db"][1], l2 - RTDS["loss_db"][0]
    o = RTDS["old"]
    old = o["db"] - 20.0 * _m.log10(2.0 / o["at_m"])
    return {"free_field_db_2m": round(l2, 1), "range_db": [round(lo, 1),
                                                          round(hi, 1)],
            "limits_db": [80.0, 90.0], "pass": lo >= 80.0 and hi <= 90.0,
            "negative_control_mallory_db_2m": round(old, 1),
            "how": "L(2 m) = L(1 m) - 20 log10 2, less 0-6 dB the cowl and "
            "the cockpit's sides take (ESTIMATED); the rule's test is a "
            "measurement, fast weighting, at 2 m"}


# HELLA 2DA 980 887-411 (vendor/hella_2da980887411: outline_5111,
# holes_5110): 283 long, 25 high, 11 deep; two dia 2.8 holes on 265; the
# lens between its end caps scaled off the outline (~203), its height
# ASSUMED 19 (lit area not on HELLA's sheet)
BRAKE_LAMP = {"l": 283.0, "h": 25.0, "d": 11.0, "pitch": 265.0,
              "lens": (203.0, 19.0)}


# HELLA 6EK 002 843-052's outline (vendor/hella_6ek002843052): the given
# dimensions 57, 22, 66, 40, 24, 38, 8.5, M10; the rest scaled off it at
# 2.386 px/mm: the flange and the body behind the panel, the barrel and the
# key's neck and head before it, the studs' pitch
# (its panel holes are 8.5, for M8: bolted M6, whose washer clears the
# barrel's cut-out; the housing's own holes it does not give: M6's here)
ISOLATOR = {"flange_d": 57.0, "flange": 5.4, "body_d": 52.0, "body": 12.0,
            "behind": 40.0, "barrel_d": 22.0, "barrel": 33.5, "neck": 11.5,
            "proud": 66.0, "key_w": 53.0, "cutout": 24.0, "pitch": 38.0,
            "hole": 6.6, "stud_pitch": 32.0}
# EV 6.2.2: Master Lock's S2151 round the TSMS's barrel. Its sell sheet
# (7000-0265, p. 1-2): for buttons up to 50 mm (2 in) across and 45 mm
# tall, a clear base (the retrofit one on double-faced tape) and a clear
# cover a padlock closes on it
KEY_OFF_ZONE = 2.0           # the key's face inboard of T 2.1.3c's zone
LOCKOUT = {"part": "TSMS lockout base (Master Lock S2151)",
           "fits_d": 50.8, "fits_tall": 45.0, "base": (53.3, 61.2),
           "base_t": 8.0, "opening": 50.8, "film": 0.1,
           "url": "https://cdn.masterlock.com/masterlock/resources/documents"
           "/pdf/sell-sheets/7000-0265_S2151_AND_S2153_SELL_SHEET.pdf",
           "note": "sell sheet 7000-0265: polycarbonate, buttons up to 50 mm "
           "(2 in) across and 45 mm tall; 53.3 x 61.2 over all (Zoro's "
           "listing G4936687); the base's height 8 and its mass ESTIMATED; taped on the "
           "TSMS's field; the cover and its padlock go on with the key out "
           "and are kept by the ESO"}


def safety(D, g):
    """The master switches, the side shutdown buttons, the TSAL and the
    brake light, each on its weld-on tabs."""
    import fs_templates as TT
    out = {}
    # --- master switches (T 11.2): right side, next to the main hoop ------
    MS = "Master switch panel"
    D.part(MS, "aluminum_6061_t6", made("sheet", "3 mm 6061, laser-cut, "
           "the red/orange fields and the markings on it"),
           sheet={"material": "aluminum_6061_t6", "gauge": "3mm"})
    TB = "Master switch panel tabs (frame weld-on)"
    D.part(TB, "steel", made("sheet", "3 mm steel"),
           sheet={"material": "steel", "gauge": "3mm"})
    # the tabs on the tubes' inboard sides, the panel inboard of them: the
    # TSMPs (TS parts) inside the RPE (EV 4.4.1: the hull of the hoop's
    # leg and the rear upper rail, fs_hv.rpe_planes), the keys and the
    # sockets facing outboard past the tubes. (Outboard of the tubes the
    # sockets' collars stood 15-25 mm outside it.)
    # (both on the rear upper rail, behind the firewall: a tab on the
    # hoop's inboard side would pass through it)
    n = (0.0, 1.0, 0.0)
    # (the panel's foot over the TS cover, which ends at the rails'
    # centrelines: the tabs pass it in notches, fs_bodywork)
    t1 = tab(D, g, TB, "Rear upper rail R", (1245.0, -290.0, 368.0), n,
             [38.0], hole_a=(-12.0, 12.0), name="tab rear upper rail 1",
             b_hint=(0, 0, 1))
    t2 = tab(D, g, TB, "Rear upper rail R", (1310.0, -285.0, 368.0), n,
             [38.0], hole_a=(-12.0, 12.0), name="tab rear upper rail 2",
             b_hint=(0, 0, 1))
    # the panel's outer face: on the tabs' faces, or further in where the
    # LVMS's key (over T 2.1.3c's zone in x) would stand in it, on spacers
    zone_y = min(abs(b["y"][1]) for b in TT.tire_koz()
                 if b["rule"] == "T 2.1.3c" and b["y"][1] < 0)
    yo = max(float(t1["o"][1]), float(t2["o"][1]),
             ISOLATOR["proud"] + KEY_OFF_ZONE - zone_y)
    yp = yo + 3.0                                # and its inner face
    # (over the switches' fields a strip for what marks them: fs_markings)
    x0, x1, z0, z1 = 1182.0, 1340.0, 390.0, 560.0
    for k_, t_ in enumerate((t1, t2)):
        c_ = np.mean(t_["holes"], axis=0)
        D._hv_passes.append({"name": f"master switch panel tab {k_ + 1}",
                             "points": [[float(c_[0]), float(c_[1]) - 4.0,
                                         350.0],
                                        [float(c_[0]), float(c_[1]) - 4.0,
                                         400.0]],
                             "r": 22.0, "mirror": False})
    sw = [("TSMS", 1228.0, 485.0), ("LVMS", 1298.0, 485.0)]
    jacks = [("TSMP +", 1220.0, 436.0), ("TSMP -", 1260.0, 436.0),
             ("GND", 1300.0, 436.0)]
    holes = [(float(h[2]) - z0, float(h[0]) - x0, HOLE["M5"])
             for h in t1["holes"] + t2["holes"]]
    for nm, x, z in sw:
        holes.append((z - z0, x - x0, ISOLATOR["cutout"]))
        holes += [(z - z0, x + dx - x0, HOLE["M6"])
                  for dx in (-ISOLATOR["pitch"] / 2.0,
                             ISOLATOR["pitch"] / 2.0)]
    for nm, x, z in jacks:
        holes.append((z - z0, x - x0, 12.0))
    # plane y = yp, extruded -y (outboard): u = x, v = z, n = x cross z
    # = -y. Its front lower corner notched round the rear top's front
    # joint on the rear upper rail (fs_lugs), 3 mm clear
    P = np.concatenate([_dense_samples(b) for b in joint_bodies()])
    P = P[(P[:, 1] > yp - 3.0 - 3.0) & (P[:, 1] < yp + 3.0) &
          (P[:, 0] > x0 - 3.0) & (P[:, 0] < x1 + 3.0) &
          (P[:, 2] > z0 - 3.0) & (P[:, 2] < z1 + 3.0)]
    outline = rect(0, x1 - x0, 0, z1 - z0)
    if len(P):
        nx, nz = float(P[:, 0].max()) + 3.0 - x0, \
            float(P[:, 2].max()) + 3.0 - z0
        if P[:, 0].min() - 3.0 > x0 or P[:, 2].min() - 3.0 > z0 or \
                any(nx >= a - HOLE["M5"] and nz >= c - HOLE["M5"]
                    for c, a, _ in holes):
            raise SystemExit("master switch panel: a frame joint stands "
                             "in it away from its front lower corner")
        outline = [(nx, 0.0), (x1 - x0, 0.0), (x1 - x0, z1 - z0),
                   (0.0, z1 - z0), (0.0, nz), (nx, nz)]
    D.body(MS, plate("panel", (x0, yp, z0), (1, 0, 0), (0, 0, 1),
                     outline, 3.0, [(b, a, d) for a, b, d in holes]))
    SP = "Spacer 10 (master switch panel)"
    for i, t_ in enumerate((t1, t2)):
        gap = yo - float(t_["o"][1])
        if gap > 0.3:
            if SP not in D.parts:
                D.part(SP, "aluminum_6061_t6", made("turned", "6061 bar, "
                       "drilled 5.5; drawing"), drawing=True)
            for h in t_["holes"]:
                D.body(SP, cyl(f"spacer {i} {h[0]:.0f}",
                               (h[0], float(t_["o"][1]), h[2]),
                               (h[0], yo, h[2]), 5.0, HOLE["M5"] / 2))
        for h in t_["holes"]:
            D.bolt((h[0], yp, h[2]), (0, -1, 0), 3.0 + max(gap, 0.0)
                   + t_["t"], why=f"master switch panel to its tab on "
                   f"{t_['member']}")
    SWP = "Battery isolator (Hella 6EK 002 843-052)"
    D.part(SWP, "plastic_white", bought(
        "HELLA", "6EK 002 843-052 (battery master switch, removable red "
        "key)", None, "https://www.hella.co.nz/ (outline drawing, vendor/"
        "hella_6ek002843052/)", "12/24 V, 150 A continuous; HELLA's "
        "outline: a housing dia 57 behind the panel, its dia 22 barrel "
        "through a dia 24 cut-out, two holes on 38, the key 66 proud, M10 "
        "studs to 40 behind (the lengths between scaled off that outline)",
        verified=True), mass_g=160.0)
    D.parts[SWP]["occurrences"] = [(0.0, 0.0, 0.0),
                                   (sw[1][1] - sw[0][1], 0.0, 0.0)]
    I_ = ISOLATOR
    hp = I_["pitch"] / 2.0
    for nm, x, z in sw[:1]:
        pn = SWP
        # HELLA's isolator: its housing's flange and body behind the panel,
        # bolted through, the barrel out through the cut-out, the red
        # removable key in the barrel, two terminal studs behind
        y_ = yp
        for nm_, r_, t_ in (("flange", I_["flange_d"] / 2.0, I_["flange"]),
                            ("body", I_["body_d"] / 2.0, I_["body"])):
            # (u = z, v = x: u x v = +y, inboard)
            D.body(pn, SH.rplate(
                f"{nm} {nm_}", (x - r_, y_, z - r_), (0, 0, 1), (1, 0, 0),
                rect(0, 2 * r_, 0, 2 * r_), t_, r_ - 0.1,
                holes=[(r_, r_ - hp, I_["hole"]), (r_, r_ + hp, I_["hole"])],
                look=SH.BLACK))
            y_ += t_
        D.body(pn, SH.rev(f"{nm} barrel", (x, yp, z), (0, -1, 0),
                          [(0.0, 0.0), (I_["barrel_d"] / 2.0, 0.0),
                           (I_["barrel_d"] / 2.0, 3.0 + I_["barrel"], 1.0),
                           (0.0, 3.0 + I_["barrel"])], look=SH.BLACK))
        D.body(pn, SH.rev(f"{nm} key neck", (x, yo - I_["barrel"], z),
                          (0, -1, 0), [(0.0, 0.0), (5.5, 0.0),
                                       (5.5, I_["neck"]),
                                       (0.0, I_["neck"])], look=SH.RED))
        kw = I_["key_w"]
        D.body(pn, SH.rplate(
            f"{nm} key", (x - kw / 2.0, yo - I_["barrel"] - I_["neck"],
                          z - 5.0), (1, 0, 0), (0, 0, 1),
            rect(0, kw, 0, 10.0), I_["proud"] - I_["barrel"] - I_["neck"],
            4.0, look=SH.RED))
        for dz in (-I_["stud_pitch"] / 2.0, I_["stud_pitch"] / 2.0):
            D.body(pn, SH.rev(f"{nm} terminal {dz:+.0f}", (x, y_, z + dz),
                              (0, 1, 0), [(0.0, 0.0), (5.0, 0.0),
                                          (5.0, yp + I_["behind"] - y_),
                                          (0.0, yp + I_["behind"] - y_)],
                              look=SH.ZINC))
    for nm, x, z in sw:
        for dx in (-hp, hp):
            D.bolt((x + dx, yo, z), (0, 1, 0), 3.0 + I_["flange"]
                   + I_["body"], size="M6", why=f"{nm} to the panel")
    # EV 6.2.2: the TSMS's lockout, a push-button cover's base round its
    # barrel; with the key out the cover and a padlock close over it
    D.part(LOCKOUT["part"], "polycarbonate",
           bought("Master Lock", "S2151 (removable push button and rotary "
                  "switch cover, polycarbonate)", None, LOCKOUT["url"],
                  LOCKOUT["note"], verified=True), mass_g=15.0)
    lw, lh = LOCKOUT["base"]
    D.body(LOCKOUT["part"], SH.rplate(
        "base", (sw[0][1] - lh / 2.0, yo - 2.0 * LOCKOUT["film"],
                 sw[0][2] - lw / 2.0), (1, 0, 0), (0, 0, 1),
        rect(0, lh, 0, lw), LOCKOUT["base_t"], 4.0,
        holes=[(lh / 2.0, lw / 2.0, LOCKOUT["opening"])],
        look=SH.LENS_CLEAR))
    out["lockout"] = {
        "part": LOCKOUT["part"], "switch": "TSMS",
        "barrel_d": I_["barrel_d"], "barrel_proud": I_["barrel"],
        "heads_over": I_["pitch"] + 10.0, "key_proud": I_["proud"]}
    # Stäubli's SLB4-F/N-X in two colours, two order codes (the colour is
    # the code's suffix: -22 red, -21 black): the two TSMPs one part placed
    # twice, the GND socket its own (one purchase a BOM row, S 3.4.1)
    TJ, GJ = TSMP_SOCKET, GND_SOCKET
    for pn, code, colour, what in (
            (TJ, "49.7044-22", "red", "the two TSMPs (EV 4.7)"),
            (GJ, "49.7044-21", "black", "the GND socket (EV 4.7.8)")):
        D.part(pn, "plastic_white", bought(
            "Staubli", f"SLB4-F/N-X {colour}, {code}: 4 mm shrouded panel "
            "socket", None, "https://www.staubli.com/content/dam/ecs/"
            "technical-documentation/datasheets/TM/49.7044_en.pdf",
            "Stäubli's datasheet: flange dia 14.5 x 2, 31 behind it, "
            "M12x0.75, the panel's hole dia 12.1 with an 11 flat (drawn dia "
            "12 x 30: confirmed within 1 mm); the colour is the code's "
            f"suffix (Bürklin's listings of -21 black, -22 red); {what} "
            "next to the master switches", verified=True), mass_g=12.0)
    # the second TSMP is the first's part moved along the panel
    D.parts[TJ]["occurrences"] = [(0.0, 0.0, 0.0),
                                  (jacks[1][1] - jacks[0][1], 0.0,
                                   jacks[1][2] - jacks[0][2])]
    # each jack's socket as its occurrence (stage_systems: "<part> (2)")
    socket_of = {"TSMP +": TJ, "TSMP -": f"{TJ} (2)", "GND": GJ}
    # EV 4.7.8: the GND socket black; the TSMPs red, marked "TS+" and
    # "TS-" on the panel's orange field (EV 4.7.4)
    jl = {"TSMP +": SH.RED, "TSMP -": SH.RED, "GND": SH.BLACK}
    for nm, x, z in jacks:
        # the TSMP's second occurrence is the first's bodies, moved
        if nm != "TSMP -":
            pn = TJ if nm == "TSMP +" else GJ
            # Staubli's shrouded socket: the collar on the panel's face,
            # the body through it, the nut behind
            D.body(pn, SH.rev(f"{nm} collar", (x, yo, z), (0, -1, 0),
                              [(2.0, 0.0), (8.0, 0.0), (8.0, 6.0, 1.0),
                               (2.0, 8.0)], look=jl[nm]))
            # (its back a solder cup, 2.4 mm across: the lead's end lands
            # on its rim -- open at the plug's 4 mm, a 3 mm GND lead ended
            # inside it touching nothing, and its joint held nothing; at
            # the lead's own 3 mm the two met along a circle, which the
            # sweep calls a clash)
            lb = yp + 22.0 - yo
            D.body(pn, SH.rev(f"{nm} body", (x, yo, z), (0, 1, 0),
                              [(2.0, 0.0), (6.0, 0.0), (6.0, lb), (1.2, lb),
                               (1.2, lb - 5.0), (2.0, lb - 5.0)],
                              look=SH.ZINC))
            D.body(pn, {"k": "plate", "name": f"{nm} nut", "o": [x, yp, z],
                        "u": [1.0, 0.0, 0.0], "n": [0.0, 1.0, 0.0],
                        "poly": SH.hexagon(14.0), "t": 3.0,
                        "holes": [(0.0, 0.0, 12.0)], "loops": [],
                        "look": SH.ZINC})
        D.joint("clamp", (socket_of[nm], (x, yp - 1.5, z), "cylinder", 6.0,
                          None),
                (MS, (x, yp - 1.5, z), "cylinder", 6.0, None),
                f"{nm} socket held in the panel by its nut")
    out["switch_panel"] = {"x": [x0, x1], "z": [z0, z1]}
    out["master_switches"] = {nm: [x, float(yo), z] for nm, x, z in sw}
    # the sockets' backs, where the TSMP leads end (fs_hv.tsmp_leads)
    out["tsmp_backs"] = {nm: [x, float(yp + 22.0), z] for nm, x, z in
                         jacks}
    # EV 4.7.5: a non-conductive cover over the three sockets, opened
    # without tools and always held to the car: a printed PETG hood on a
    # hinge pin along its top edge (its knuckles printed on the hood and
    # on a strip screwed to the panel by the sockets' own nuts' studs)
    CV = "TSMP cover (PETG, hinged)"
    D.part(CV, "petg", made("printed", "PETG hood, its hinge knuckles "
           "printed on; a 3 mm stainless pin; marked 'TS+ TS- GND' on an "
           "orange field (EV 4.7.4)"), print_process=("fdm", "petg"))
    xs = [x for _, x, _ in jacks]
    cx0, cx1 = min(xs) - 22.0, max(xs) + 22.0
    cz0, cz1 = min(z for *_, z in jacks) - 20.0, \
        max(z for *_, z in jacks) + 16.0
    depth = 16.0                       # past the collars' 8 mm
    D.body(CV, SH.rplate("hood face", (cx0, yo - depth + 2.0, cz0), (1, 0, 0),
                         (0, 0, 1), rect(0, cx1 - cx0, 0, cz1 - cz0), 2.0,
                         3.0, look=SH.ORANGE))
    for nm_, zz in (("hood bottom", cz0), ("hood top", cz1 - 2.0)):
        D.body(CV, plate(nm_, (cx0, yo - depth + 2.0, zz), (1, 0, 0),
                         (0, 1, 0), rect(0, cx1 - cx0, 0, depth - 2.0), 2.0))
    for nm_, xx in (("hood side 1", cx0), ("hood side 2", cx1 - 2.0)):
        D.body(CV, plate(nm_, (xx, yo - depth + 2.0, cz0 + 2.0), (0, 1, 0),
                         (0, 0, 1), rect(0, depth - 2.0, 0,
                                         cz1 - cz0 - 4.0), 2.0))
    # (0.3 off the panel: the switches' film lies behind it)
    D.body(CV, cyl("hinge knuckle", (cx0 + 10.0, yo - 3.3, cz1 + 3.0),
                   (cx1 - 10.0, yo - 3.3, cz1 + 3.0), 3.0))
    D.joint("clip", (CV, ((cx0 + cx1) / 2.0, yo, cz0 + 1.0), "plane", None,
                     (0, 1, 0)),
            (MS, ((cx0 + cx1) / 2.0, yo, cz0 + 1.0), "plane", None,
             (0, -1, 0)), "the TSMP cover on its hinge on the panel "
            "(mechanically linked, EV 4.7.5)")
    # the GND socket's lead to the panel (aluminium, on welded tabs): its
    # lug under the panel's lower screw (EV 4.7.8: connected to LVS ground)
    gx, gz = jacks[2][1], jacks[2][2]
    D.route("GND measuring point lead", "lv",
            [(gx, yp + 22.0, gz), (gx, yp + 32.0, gz - 4.0),
             (gx - 16.0, yp + 18.0, gz - 22.0),
             (gx - 16.0, yp + 6.0, gz - 24.0), (gx - 16.0, yp, gz - 24.0)],
            3.0, part="GND measuring point lead (FLRY-B 1.5 mm2, black)",
            mirror=False, source=bought("Coroplast", "FLRY-B 1.5 mm2 black "
                                        "with a ring lug", None, None,
                                        "OD 2.4 (drawn 3.0 for the lug's "
                                        "sleeve)", verified=False),
            material="copper", kg_m=0.02)
    D.joint("clamp", ("GND measuring point lead (FLRY-B 1.5 mm2, black)",
                      (gx - 16.0, yp, gz - 24.0), "plane", None, None),
            (MS, (gx - 16.0, yp, gz - 24.0), "plane", None, (0, 1, 0)),
            "the GND lead's lug on the panel's inner face (its screw)")
    D.joint("clamp", ("GND measuring point lead (FLRY-B 1.5 mm2, black)",
                      (gx, yp + 22.0, gz), "plane", None, None),
            (GJ, (gx, yp + 22.0, gz), "plane", None, None),
            "the GND lead on its socket's terminal")
    # --- side shutdown buttons (T 11.4.3): behind the main hoop's legs, at
    # about head height; left built, right mirrored. On the V in the hoop's
    # plane, not on the leg: there the button stood 40 mm outside the RPE
    # with the hoop alone to carry it (T 3.8.7), 50 mm further in it is
    # inside and the leg ahead of it guards it ---------------------------
    SB = "Side shutdown button panel"
    D.part(SB, "aluminum_6061_t6", made("sheet", "3 mm 6061"), mirror=True,
           sheet={"material": "aluminum_6061_t6", "gauge": "3mm"})
    TS_ = "Side shutdown button tabs (frame weld-on)"
    D.part(TS_, "steel", made("sheet", "3 mm steel"), mirror=True,
           sheet={"material": "steel", "gauge": "3mm"})
    tb = side_button_tab(D, g, TS_)
    yp = float(tb["o"][1])
    bx, bz = 1212.0, 700.0
    hs = [(float(h[0]), float(h[2])) for h in tb["holes"]]
    px0, px1, pz0, pz1 = side_button_panel_x0(g), 1245.0, 660.0, 740.0
    D.body(SB, plate("panel", (px0, yp + 3.0, pz0), (1, 0, 0), (0, 0, 1),
                     rect(0, px1 - px0, 0, pz1 - pz0), 3.0,
                     [(x - px0, z - pz0, HOLE["M5"]) for x, z in hs]
                     + [(bx - px0, bz - pz0, 22.3)]))
    for x, z in hs:
        D.bolt((x, yp + 3.0, z), (0, -1, 0), 3.0 + tb["t"], both=True,
               why="side shutdown button panel to its tab")
    EB = "Shutdown button 45 mm (Eaton M22-PVT45P-MPI + M22-A + M22-K01)"
    D.part(EB, "plastic_white", bought(
        "Eaton", "M22-PVT45P-MPI with M22-A and M22-K01", 45.0 + 40.0,
        "https://uk.farnell.com/", "45 mm turn-to-release head (43-45 g) "
        "and its contact block; envelope from the M22 family"),
        mirror=True, mass_g=85.0)
    for b_ in SH.m22("button", (bx, yp + 3.0, bz), (0, 1, 0),
                     kind="mush45", panel_t=3.0, contacts=1,
                     up=(0, 0, 1)):
        D.body(EB, b_)
    D.joint("clamp", (EB, (bx, yp + 1.5, bz), "cylinder", 11.15, None),
            (SB, (bx, yp + 1.5, bz), "cylinder", 11.15, None),
            "the button held in the panel by its M22-A adapter", mirror=True)
    out["side_buttons"] = [[bx, float(yp + 28.0), bz],
                           [bx, -float(yp + 28.0), bz]]
    # --- TSAL (EV 4.10.1, 4.10.7, 4.10.8): ONE lamp, just BEHIND the main
    # hoop's top bar on the right, at EV 4.10.7's lowest (its foot 75 mm
    # under the hoop's highest point), carried from BELOW on an arm off the
    # hoop's right leg. EV 4.10.8 read per direction (stage_systems,
    # TSAL_*): no place EV 4.10.7 allows sees every direction. Ahead of the
    # bar a line from the lens to an eye behind the car climbs no steeper
    # than the RPE's top ahead of the hoop, so the bar (and the V and the
    # braces under it) hide the rear diagonals; behind it the bar hides the
    # forward diagonals on the far side and the V the near side's rear
    # quarter (README, "The TSAL and EV 4.10.8's reading"). Nothing over
    # the lens is wider than it (the cap is the lens's diameter): a line
    # from the lens to an eye 1.6 m up only rises, so what holds it stays
    # under it.
    TL = "TSAL"
    D.part(TL, "petg", made("printed", "PETG cap and a 5 mm foot (two M4 "
           "heat-set inserts from below, outside the lens), a 20 mm "
           "polycarbonate tube lens; the LED board (red and green LEDs, EV "
           "4.10.2/4.10.3) bought to the team's drawing"),
           print_process=("fdm", "petg"))
    TT = "TSAL tab (frame weld-on)"
    D.part(TT, "steel", made("sheet", "3 mm steel"),
           sheet={"material": "steel", "gauge": "3mm"})
    TA = "TSAL arm"
    D.part(TA, "aluminum_6061_t6", made("machined", "6061-T6: an angle, a "
           "flange on the hoop leg's tab and a 5 mm shelf under the lamp "
           "(a hole for its lead); drawing"), drawing=True)
    xm, ztop = g.lay["x_mh"], g.lay["z_mh_top"]
    hoop_hi = ztop + member(g, "Main hoop")["od"] / 2.0
    cap_h, lens_h, foot_h, lens_r = 3.0, 12.0, 5.0, 10.0
    z0 = hoop_hi - TSAL_BELOW_TOP              # the foot's underside
    lc = (xm + TSAL_DX, TSAL_Y)
    # the tab on the hoop's right leg, facing aft, reaching inboard
    tb = tab(D, g, TT, "Main hoop", (xm, -180.0, z0 - 44.0), (1, 0, 0),
             [24.0, 44.0], hole_a=(0.0,), size="M5", name="TSAL tab",
             b_hint=(0, 1, 0))
    face = float(tb["o"][0])
    hy = [float(h[1]) for h in tb["holes"]]
    hz = [float(h[2]) for h in tb["holes"]]
    ARM_T = 5.0
    # the flange: on the tab's aft face, up to the shelf's underside
    fy0, fy1 = min(hy) - 11.0, max(hy) + 11.0
    fz0 = min(hz) - 11.0
    D.body(TA, SH.rplate("flange", (face, fy0, fz0), (0, 1, 0), (0, 0, 1),
                         rect(0, fy1 - fy0, 0, z0 - ARM_T - fz0), ARM_T,
                         radii=[3.0, 3.0, 0.0, 0.0],
                         holes=[(y_ - fy0, z_ - fz0, HOLE["M5"])
                                for y_, z_ in zip(hy, hz)]))
    # the shelf: from the flange's top aft under the lamp
    sx0, sx1 = face, lc[0] + 18.0
    sy0, sy1 = min(fy0, lc[1] - 18.0), max(fy1, lc[1] + 18.0)
    scr = [(lc[0], lc[1] - 13.5), (lc[0], lc[1] + 13.5)]
    # (its aft outboard corner cut on a diagonal from behind the flange to
    # the lamp's outboard side: square, the corner stood 2.1 mm out of the
    # RPE, where its hull narrows over the hoop's bend)
    cut0 = ARM_T + 1.0
    D.body(TA, SH.rplate("shelf", (sx0, sy0, z0 - ARM_T), (1, 0, 0),
                         (0, 1, 0), [(0.0, 0.0), (cut0, 0.0),
                                     (sx1 - sx0, lc[1] - 18.0 - sy0),
                                     (sx1 - sx0, sy1 - sy0),
                                     (0.0, sy1 - sy0)], ARM_T,
                         radii=[0.0, 3.0, 6.0, 10.0, 0.0],
                         holes=[(x_ - sx0, y_ - sy0, HOLE["M4"])
                                for x_, y_ in scr]
                         + [(lc[0] - sx0, lc[1] - sy0, 9.0)]))
    for y_, z_ in zip(hy, hz):
        D.bolt((face + ARM_T, y_, z_), (-1, 0, 0), ARM_T + tb["t"],
               why="TSAL arm's flange to its tab on the main hoop's leg")
    # the lamp: foot, lens, cap, each the lens's diameter or less above it
    # (the foot a disc, 34 dia, under the lens: its two inserts and the
    # lead's hole)
    D.body(TL, SH.rplate("foot", (lc[0] - 17.0, lc[1] - 17.0, z0), (1, 0, 0),
                         (0, 1, 0), rect(0.0, 34.0, 0.0, 34.0), foot_h,
                         17.0 - 0.01, holes=[(17.0, 17.0, 6.0)],
                         taps=[(x_ - lc[0] + 17.0, y_ - lc[1] + 17.0, "M4",
                                4.0, "near") for x_, y_ in scr],
                         look=SH.BLACK))
    zl = z0 + foot_h
    # the lens a tube (1.5 mm wall), the LED board inside it
    D.body(TL, SH.rev("lens", (lc[0], lc[1], zl), (0, 0, 1),
                      [(lens_r - 1.5, 0.0), (lens_r, 0.0), (lens_r, lens_h),
                       (lens_r - 1.5, lens_h)], look=SH.LENS_CLEAR))
    D.body(TL, SH.rev("cap", (lc[0], lc[1], zl + lens_h), (0, 0, 1),
                      [(0.0, 0.0), (lens_r, 0.0), (lens_r, cap_h - 1.0, 1.0),
                       (0.0, cap_h)], look=SH.BLACK))
    for x_, y_ in scr:
        D.bolt((x_, y_, z0 - ARM_T), (0, 0, 1), ARM_T, nut=False, size="M4",
               length=8, why="TSAL's foot on its arm (heat-set inserts "
               "in the foot, outside the lens)")
    zc = zl + lens_h / 2.0
    out["tsal"] = {"centre": [lc[0], lc[1], zc], "r": lens_r, "axis": "z",
                   "half_h": lens_h / 2.0,
                   "z": [z0, zl + lens_h + cap_h],
                   "lens_z": [zl, zl + lens_h],
                   # the lead leaves down through the shelf's hole
                   "lead": [lc[0], lc[1], z0 - ARM_T - 1.0],
                   "hoop_top": hoop_hi,
                   "arm": {"x": [face, sx1], "y": [sy0, sy1],
                           "z": [fz0, z0]}}
    # --- brake light (T 6.3): rear, on the centre line --------------------
    BL = "Brake light (Hella 2DA 980 887-411, 24 V)"
    D.part(BL, "plastic_white", bought(
        "HELLA", "2DA 980 887-411", None, "https://www.hella.co.nz/ "
        "(drawings, vendor/hella_2da980887411/)", "24 V slimline LED "
        "stop lamp, ECE R7 S3. HELLA's drawing: 283 x 25 x 11, two dia 2.8 "
        "holes on 265, 2 mm off the centre line, 10 from the cable's end; "
        "the lens between the end caps ~203 long (scaled off the outline); "
        "its lit area not published (the lens's 203 x 19 assumed)",
        verified=False), mass_g=120.0)
    # (its own part: it is the brake light's mounting, not the TSAL's,
    # which EV 4.10.7 keeps inside the RPE)
    BT = "Brake light tab (frame weld-on)"
    D.part(BT, "steel", made("sheet", "3 mm steel"),
           sheet={"material": "steel", "gauge": "3mm"})
    # (its bolts 38 mm under the rear top: at 26 their heads stood in the
    # rear ARB's bar, which crosses behind the rear plane at z 308)
    tb = tab(D, g, BT, "Rear top", (1716.0, 0.0, 330.0), (1, 0, 0), [-38.0],
             hole_a=(-40.0, 40.0), name="brake light tab")
    xp = float(tb["o"][0])
    hs = [(float(h[1]), float(h[2])) for h in tb["holes"]]
    zb = hs[0][1]
    # HELLA's slim lamp (283 x 25 x 11) on a 3 mm aluminium bracket: a
    # T, its top on the tab's two M5, its foot a strip behind the lamp's
    # two screws (dia 2.8 on 265, self-tapping into it); the lamp's back
    # flat on the strip, its lens to the rear
    LW, LH, LD = BRAKE_LAMP["l"], BRAKE_LAMP["h"], BRAKE_LAMP["d"]
    zl0 = zb - 20.0 - LH                       # the lamp's bottom
    bpoly = [(-55.0, 10.0), (55.0, 10.0), (55.0, -10.0), (20.0, -10.0),
             (20.0, zl0 + LH - 2.0 - zb), (LW / 2.0 - 4.0, zl0 + LH - 2.0
                                            - zb),
             (LW / 2.0 - 4.0, zl0 + 2.0 - zb), (-LW / 2.0 + 4.0,
                                                zl0 + 2.0 - zb),
             (-LW / 2.0 + 4.0, zl0 + LH - 2.0 - zb), (-20.0, zl0 + LH
                                                     - 2.0 - zb),
             (-20.0, -10.0), (-55.0, -10.0)]
    zs_ = zl0 + LH / 2.0 - 2.0                 # the screws' line
    D.body(BL, SH.rplate("bracket", (xp, 0.0, zb), (0, 1, 0), (0, 0, 1),
                         bpoly, 3.0, [3.0, 3.0, 3.0, 2.0, 2.0, 3.0, 3.0,
                                      3.0, 3.0, 2.0, 2.0, 3.0],
                         holes=[(y, z - zb, HOLE["M5"]) for y, z in hs]
                         + [(s_ * BRAKE_LAMP["pitch"] / 2.0, zs_ - zb, 2.8)
                            for s_ in (-1.0, 1.0)], look=SH.BLACK))
    D.body(BL, SH.rplate("lamp body", (xp + 3.0, -LW / 2.0, zl0),
                         (0, 1, 0), (0, 0, 1), rect(0, LW, 0, LH), LD - 1.0,
                         [8.0, 8.0, 8.0, 8.0],
                         holes=[(LW / 2.0 + s_ * BRAKE_LAMP["pitch"] / 2.0,
                                 zs_ - zl0, 2.8) for s_ in (-1.0, 1.0)],
                         look=SH.BLACK))
    lw_, lh_ = BRAKE_LAMP["lens"]
    D.body(BL, SH.rplate("lens", (xp + 3.0 + LD - 1.0, -lw_ / 2.0,
                                  zl0 + (LH - lh_) / 2.0), (0, 1, 0),
                         (0, 0, 1), rect(0, lw_, 0, lh_), 1.0, 3.0,
                         look=SH.LENS_RED))
    for y, z in hs:
        D.bolt((xp + 3.0, y, z), (-1, 0, 0), 3.0 + tb["t"],
               why="brake light to its tab")
    out["brake_light"] = {"x": [xp + 3.0, xp + 3.0 + LD],
                          "y": [-LW / 2.0, LW / 2.0],
                          "z": [zl0, zl0 + LH],
                          "lit_cm2": lw_ * lh_ / 100.0}
    return out


# ---------------------------------------------------------------------------
QR = {"vendor": "XAP", "pn": "ME0001 (quick release, 3 points)",
      "d": 64.0, "l": 57.7, "mass_g": 115.0, "pcd": 50.8, "bolt_d": 6.0,
      "url": "https://store.xap.fr/en/1267-quick-release-xap-3-points.html"}
M22 = {"head_d": 30.0, "head_l": 12.0, "block_d": 26.0, "block_l": 45.0}


def dash(D, g, st):
    """The dash, packaged as an FS car's (fs_cockpit: the geometry and its
    checks): a CFRP cowl behind the front hoop's top bar, no higher than
    the hoop; under it the AiM display on a machined angle bracket hung
    from two tabs on the bar, tilted to the driver's eye and seen over
    the wheel's flat top; the AMS, IMD and TS-off lamps on the cowl's
    top; the cockpit shutdown button and TS on on a switch panel on the
    hoop's right leg beside the wheel's right grip, facing the driver;
    the ready-to-drive sounder in the cowl's cheek. Then the quick
    release and what is bought for the steering wheel (fs_wheel)."""
    import fs_cockpit as K
    out = {}
    Lk = K.layout(g, st)
    # --- two tabs on the front hoop's top bar, under it, facing rearward -
    TB = "Dash tabs (frame weld-on)"
    D.part(TB, "steel", made("sheet", "3 mm steel"),
           sheet={"material": "steel", "gauge": "3mm"})
    hs = []
    for y in (K.TAB_Y, -K.TAB_Y):
        hs.append(tab(D, g, TB, "Front hoop", (161.0, y, 605.0), (1, 0, 0),
                      [K.TAB_HOLE_BELOW], name=f"dash tab y {y:.0f}",
                      b_hint=(0, 0, -1)))
    xt = float(hs[0]["o"][0])               # the tabs' rear faces
    zh = float(hs[0]["holes"][0][2])
    Lk = K.layout(g, st, x_tab=xt, z_hole=zh)
    n, v = Lk["n"], Lk["v"]
    ey = np.array([0.0, 1.0, 0.0])
    cw = Lk["cowl"]
    t = cw["t"]
    # --- the cowl: a CFRP moulding, its front flange on the tabs ---------
    CW = "Dash cowl"
    D.part(CW, "carbon_fibre", made("layup", "1.2 mm CFRP (four 0.3 mm "
           "twill plies) on a male tool: the top, the cheeks, the rear lip "
           "and the front flange one moulding; drawing"), drawing=True)
    x0, x1 = cw["x0"], cw["x1"]
    z0, z1 = cw["z_top0"], cw["z_top1"]
    half = cw["half"]
    fz0 = cw["flange_z"][0]
    # the front flange, against the tabs (x0 .. x0 + t)
    # the flange notched where the steering column's hanger passes up to
    # the bar (fs_controls.COLUMN_HANGER_Y, its 4 mm and a 3 mm gap each
    # side)
    import fs_controls as C_
    ya = C_.COLUMN_HANGER_Y - C_.COLUMN_SUPPORT_T - 3.0 + half
    yb = C_.COLUMN_HANGER_Y + 3.0 + half
    hn = min(z0 - t - fz0 - 6.0, 600.0 - fz0)
    D.body(CW, SH.rplate("flange", (x0, -half, fz0), ey, (0, 0, 1),
                         [(0, 0), (ya, 0), (ya, hn), (yb, hn), (yb, 0),
                          (2 * half, 0), (2 * half, z0 - t - fz0),
                          (0, z0 - t - fz0)], t,
                         radii=[0.0, 0.0, 2.0, 2.0, 0.0, 4.0, 4.0, 0.0],
                         holes=[(y + half, zh - fz0, HOLE["M5"])
                                for y in (K.TAB_Y, -K.TAB_Y)]))
    # the top: a plate on the slope from the flange's top to the lip
    ut = unit(np.array([x1 - x0, 0.0, z1 - z0]))
    Lt = float(np.linalg.norm([x1 - x0, z1 - z0]))
    lamp_holes = []
    for lp in Lk["lamps"]:
        a_ = float((lp["p"] - np.array([x0, 0.0, z0])) @ ut)
        lamp_holes.append((a_, lp["p"][1] + half, 22.3))
    top_o = np.array([x0, -half, z0]) - np.array([-ut[2], 0.0, ut[0]]) * t
    D.body(CW, SH.rplate("top", top_o, ut, ey,
                         [(0, 0), (Lt, 0), (Lt, 2 * half), (0, 2 * half)],
                         t, radii=[0.0, 6.0, 6.0, 0.0], holes=lamp_holes))
    # the rear lip, turned down
    D.body(CW, SH.rplate("lip", (x1 - t, -half, z1 - t - cw["lip"]), ey,
                         (0, 0, 1), [(0, 0), (2 * half, 0),
                                     (2 * half, cw["lip"]), (0, cw["lip"])],
                         t, radii=[3.0, 3.0, 0.0, 0.0]))
    # the cheeks: from the flange to the lip, down to the cheeks' edge
    cheek = [(x0 + t, cw["bottom"]), (x0 + t, z0 - t), (x1 - t, z1 - t),
             (x1 - t, z1 - t - cw["lip"]), (x1 - 40.0, cw["bottom"])]
    for sd in (1.0, -1.0):
        yo = sd * half if sd > 0 else -half + t
        D.body(CW, SH.rplate(f"cheek {'LR'[sd < 0]}", (0.0, yo, 0.0),
                             (1, 0, 0), (0, 0, 1), cheek, t,
                             radii=[10.0, 0.0, 0.0, 0.0, 10.0],
                             holes=[(214.0, 520.0, 28.0)] if sd > 0 else []))
    # --- the display mount: a machined 6061 angle --------------------------
    DM = "Display mount"
    D.part(DM, "aluminum_6061_t6", made("machined", "6061-T6: a flange on "
           "the hoop's two tabs and a web at the display's angle; drawing"),
           drawing=True)
    xf = Lk["mount_flange_x"]
    foot = Lk["foot"]
    D.body(DM, SH.rplate("flange", (xf, -90.0, foot[2]), ey, (0, 0, 1),
                         [(0, 0), (180.0, 0), (180.0, zh + 14.0 - foot[2]),
                          (0, zh + 14.0 - foot[2])], K.MOUNT_T,
                         radii=[0.0, 0.0, 6.0, 6.0],
                         holes=[(90.0 + y, zh - foot[2], HOLE["M5"])
                                for y in (K.TAB_Y, -K.TAB_Y)]))
    dw, dh, dd = K.DISPLAY["w"], K.DISPLAY["h"], K.DISPLAY["d"]
    web_len = 6.0 + dh + 8.0
    ins = [(-66.0, -6.0 - 30.0), (66.0, -6.0 - 30.0)]   # (y, along v)
    # the web: from the foot down along -v, its front face at the foot,
    # extruded back (along -n) its thickness
    D.body(DM, SH.rplate("web", foot - ey * 90.0, ey, -v,
                         [(0, 0), (180.0, 0), (180.0, web_len),
                          (0, web_len)], K.MOUNT_T,
                         radii=[0.0, 0.0, 8.0, 8.0],
                         holes=[(90.0 + y, -a_, HOLE["M4"]) for y, a_ in ins]
                         + [(90.0, 6.0 + dh / 2.0 + 20.0, 26.0)]))
    for y in (K.TAB_Y, -K.TAB_Y):
        D.bolt((xt - 3.0, y, zh), (1, 0, 0), 3.0 + t + K.MOUNT_T,
               why="the dash cowl's flange and the display mount on their "
               "tab on the front hoop's top bar")
    # --- the display: AiM MXS 1.3 Strada, its back on 4 mm spacers -------
    DSP = "Display (AiM MXS 1.3 Strada)"
    D.part(DSP, "plastic_black", bought(
        "AiM Tech", "MXS 1.3 Strada (CAN kit XA3MXSST12A010)", 480.0,
        "https://www.aim-sportline.com/en/products/mxs-strada/",
        "169.4 x 97 x 23 mm, 480 g (catalogue): the case with its rounded "
        "corners, the 5 in screen in its bezel, the shift lights over it, "
        "the four buttons under it, the 37-pin connector behind (AiM's "
        "drawing); the two M4 inserts on its back are assumed"),
        mass_g=480.0)
    # the display's frame: o its back face's lower left (y -dw/2), u = y,
    # v = up its face, n toward the eye
    back_top = foot + n * K.SPACER - v * 6.0
    o = back_top - v * dh - ey * (dw / 2.0)

    def at(a_, b_, c_):
        return o + ey * a_ + v * b_ + n * c_
    D.body(DSP, SH.rplate("case", at(0, 0, 0), ey, v,
                          [(0, 0), (dw, 0), (dw, dh), (0, dh)], dd - 3.0,
                          radii=9.0, taps=[(dw / 2 + y, dh + a_ + 6.0, "M4",
                                            8.0, "near") for y, a_ in ins],
                          look=SH.SATIN_BLACK))
    sw, sh_ = K.DISPLAY["screen"]
    D.body(DSP, SH.rplate("bezel", at(0, 0, dd - 3.0), ey, v,
                          [(0, 0), (dw, 0), (dw, dh), (0, dh)], 1.5,
                          radii=9.0, look=SH.BLACK))
    D.body(DSP, SH.rplate("bezel frame", at(0, 0, dd - 1.5), ey, v,
                          [(0, 0), (dw, 0), (dw, dh), (0, dh)], 1.5,
                          radii=9.0,
                          holes=[(dw / 2, dh / 2 - 2.0, 0.0,
                                  [(dw / 2 + a_, dh / 2 - 2.0 + b_)
                                   for a_, b_ in ((-sw / 2, -sh_ / 2),
                                                  (sw / 2, -sh_ / 2),
                                                  (sw / 2, sh_ / 2),
                                                  (-sw / 2, sh_ / 2))])]
                          + [(dw / 2 + k * 11.0 - 49.5, dh - 8.0, 4.0)
                             for k in range(10)], look=SH.BLACK))
    D.body(DSP, SH.rplate("screen", at(dw / 2 - sw / 2,
                                       dh / 2 - 2.0 - sh_ / 2, dd - 1.6),
                          ey, v, [(0, 0), (sw, 0), (sw, sh_), (0, sh_)],
                          0.1, radii=1.0, look=SH.SCREEN))
    for k in range(10):
        y = k * 11.0 - 49.5
        D.body(DSP, SH.rev(f"shift light {k + 1}",
                           at(dw / 2 + y, dh - 8.0, dd - 1.6), n,
                           [(0.0, 0.0), (1.9, 0.0), (1.9, 1.0), (0.0, 1.0)],
                           look=SH.LENS_RED if k > 6 else (
                               SH.YELLOW if k > 3 else SH.GREEN)))
    for k in range(4):
        y = -36.0 + 24.0 * k
        D.body(DSP, SH.rplate(f"button {k + 1}",
                              at(dw / 2 + y - 7.0, 4.0, dd), ey, v,
                              [(0, 0), (14.0, 0), (14.0, 7.0), (0, 7.0)],
                              1.2, radii=2.5, look=SH.SATIN_BLACK))
    # its 37-pin connector out of its back, through the web's grommet
    cp = back_top - v * (6.0 + dh / 2.0 + 20.0 - 6.0)
    for b_ in SH.circ_connector("connector", cp, -n, 22.0, 34.0,
                                boot_d=11.0):
        D.body(DSP, b_)
    conn_end = cp - n * 34.0
    for y, a_ in ins:
        hp = foot + ey * y + v * a_ - n * K.MOUNT_T
        D.bolt(hp, n, K.MOUNT_T + K.SPACER, size="M4", nut=False,
               length=12, why="the display to its mount through a 4 mm "
               "spacer (its inserts)")
        D.body(DM, cyl(f"spacer y {y:.0f}", foot + ey * y + v * a_,
                       foot + ey * y + v * a_ + n * K.SPACER, 4.5,
                       HOLE["M4"] / 2))
    lo = min(float((o + v * dh * k_ + n * c_)[2]) for k_ in (0, 1)
             for c_ in (0, dd))
    out["display"] = {"face_centre": [round(float(c), 1) for c in
                                      at(dw / 2, dh / 2, dd)],
                      "normal": [round(float(c), 3) for c in n],
                      "low_z": round(lo, 1),
                      "connector_end": [round(float(c), 1) for c in conn_end]}
    # --- the lamps on the cowl's top --------------------------------------
    lamp_pn = {"AMS": ("AMS indicator (Eaton M22-L-R + M22-LED230-R)",
                       "M22-L-R with an LED element (red); EV 5.8.12",
                       SH.LENS_RED),
               "IMD": ("IMD indicator (Eaton M22-L-R + M22-LED230-R)",
                       "M22-L-R with an LED element (red); EV 6.3.8",
                       SH.LENS_RED),
               "TS off": ("TS off indicator (Eaton M22-L-G + "
                          "M22-LED230-G)", "M22-L-G with an LED element "
                          "(green); EV 4.10.10", SH.GREEN)}
    nt = np.array([-ut[2], 0.0, ut[0]])        # the top's outward normal
    out["lamps"] = {}
    D._lamps = []
    for lp in Lk["lamps"]:
        nm, pn, look = lamp_pn[lp["name"]]
        D.part(nm, "plastic_black", bought(
            "Eaton", pn, 40.0, None, "M22 family: front ring 29.7, "
            "22.3 mm hole, fixing adapter and LED element behind (Eaton's "
            "M22 drawing)", verified=False), mass_g=40.0)
        a_ = float((lp["p"] - np.array([x0, 0.0, z0])) @ ut)
        pt = np.array([x0, lp["p"][1], z0]) + ut * a_
        for b_ in SH.m22(nm.split(" (")[0], pt, nt, kind="lamp", cap=look,
                         panel_t=t, up=(1, 0, 0)):
            D.body(nm, b_)
        D.joint("clamp", (nm, tuple(pt - nt * t / 2), "cylinder", 11.15,
                          None),
                (CW, tuple(pt - nt * t / 2), "cylinder", 11.15, None),
                "held in the cowl by its fixing adapter")
        D._lamps.append((lp["name"], pt, nt))
        out["lamps"][nm.split(" (")[0]] = [round(float(c), 1) for c in pt]
    # --- the sounder in the cowl's left cheek ----------------------------
    # (EV 4.12.2: 80-90 dB(A) at 2 m round the car. Mallory's PK-20A35EW
    # gave 95 dB at 30 cm: 78.5 at 2 m in free field. Moflash's AE20M gives
    # 95 dB at 1 m: 89 at 2 m in free field, the cowl and the cockpit's
    # sides taking 0-6 dB of it: RTDS)
    SND = RTDS["part"]
    D.part(SND, "plastic_black", bought(
        "Moflash Signalling", "AE20M series panel buzzer, 24 V DC, 95 dB at "
        "1 m, IP55 (RS 721-6536)", RTDS["mass_g"],
        "https://uk.rs-online.com/web/p/electronic-sounders/7216536",
        "the rating from RS's listing; the envelope (30 mm panel hole, "
        "a 40 mm bezel, 35 mm behind the panel) and the mass ESTIMATED",
        verified=False), mass_g=RTDS["mass_g"])
    ps = np.array([214.0, half, 520.0])
    D.body(SND, SH.rev("body", ps - ey * (t + 35.0), ey,
                       [(0.0, 0.0), (14.0, 0.0), (14.0, 35.0), (0.0, 35.0)],
                       look=SH.BLACK))
    D.body(SND, SH.rev("face", ps, ey, [(1.5, 0.0), (20.0, 0.0),
                                        (20.0, 4.0, 1.5), (1.5, 4.5)],
                       look=SH.BLACK))
    D.joint("clamp", (SND, tuple(ps - ey * t / 2), "cylinder", 14.0, None),
            (CW, tuple(ps - ey * t / 2), "cylinder", 14.0, None),
            "held in the cowl's cheek by its panel nut")
    # --- the switch panel on the hoop's right leg, facing the driver -----
    SPN = "Dash switch panel"
    D.part(SPN, "aluminum_6061_t6", made("sheet", "3 mm 6061"),
           sheet={"material": "aluminum_6061_t6", "gauge": "3mm"})
    ns = Lk["switch_n"]
    tb = tab(D, g, TB, "Front hoop", (161.0, K.SWITCH["y"],
                                      K.SWITCH["near_z"]), ns,
             [K.SWITCH["hole_b"]], hole_a=(-16.0, 16.0),
             name="switch panel tab", b_hint=(0, 1, 0))
    pu, pb = tb["u"], tb["b"]        # u down the leg, b inboard
    po = tb["o"]
    (ua0, ua1), (pb0, pb1) = K.SWITCH["u"], K.SWITCH["b"]
    items = [("Cockpit shutdown button (Eaton M22-PV + M22-A + M22-K01)",
              "mush38", "M22-PV (38 mm, pull to release; cat. 216876)",
              39.0 + 40.0, None, K.SWITCH["items"]["shutdown"]),
             ("TS on button (Eaton M22-DG-G + M22-A + M22-K10)", "flush",
              "M22-DG-G + M22-A + M22-K10", 50.0, SH.GREEN,
              K.SWITCH["items"]["TS on"])]
    holes = [(a_, K.SWITCH["hole_b"], HOLE["M5"]) for a_ in (-16.0, 16.0)]
    holes += [(ua, bb, 22.3) for *_, (ua, bb) in items]
    D.body(SPN, SH.rplate("panel", po + pu * ua0 + pb * pb0, pu, pb,
                          [(0, 0), (ua1 - ua0, 0), (ua1 - ua0, pb1 - pb0),
                           (0, pb1 - pb0)], 3.0, radii=8.0,
                          holes=[(a_ - ua0, bb - pb0, dd_)
                                 for a_, bb, dd_ in holes]))
    for hpt in tb["holes"]:
        D.bolt(hpt + ns * 3.0, -ns, 3.0 + tb["t"],
               why="the switch panel to its tab on the front hoop's leg")
    out["switch_panel"] = {}
    for nm, kind, pn, m, cap, (ua, bb) in items:
        D.part(nm, "plastic_black", bought(
            "Eaton", pn, m, None, "M22 family (Eaton's drawing: front ring "
            "29.7, 22.3 mm hole, fixing adapter, contact elements)",
            verified="PV" in pn), mass_g=m)
        p_ = po + pu * ua + pb * bb + ns * 3.0
        for b_ in SH.m22(nm.split(" (")[0], p_, ns, kind=kind, cap=cap,
                         panel_t=3.0, up=-pu):
            D.body(nm, b_)
        D.joint("clamp", (nm, tuple(p_ - ns * 1.5), "cylinder", 11.15,
                          None),
                (SPN, tuple(p_ - ns * 1.5), "cylinder", 11.15, None),
                "held in the panel by its fixing adapter")
        if kind == "mush38":
            out["switch_panel"]["cockpit_button"] = [
                round(float(c), 1) for c in p_ + ns * 24.0]
            out["switch_panel"]["cockpit_button_d"] = 38.0
    out["cockpit"] = K.check(g, {
        "cockpit_button": out["switch_panel"]["cockpit_button"],
        "display_low_z": out["display"]["low_z"]})
    # --- quick release ---------------------------------------------------------
    import fs_controls as C
    import fs_wheel as FW
    W, u1 = st["W"], st["u1"]
    t = C.WHEEL_PLATE_T
    a0 = t / 2.0
    QRP = "Steering quick release (XAP ME0001)"
    D.part(QRP, "aluminum_7075_t6", bought(
        QR["vendor"], QR["pn"], QR["mass_g"], QR["url"],
        "7075-T6, dia 64 x 57.7, 3 x 6 mm on 50.8 PCD (XAP): its wheel "
        "flange, the body, the release collar and the splined boss"),
        mass_g=QR["mass_g"])
    es = np.array([u1[0], 0.0, u1[1]])
    o = np.array([W[0], 0.0, W[1]])
    L = QR["l"]
    # its wheel flange (the three M6 tapped through it), then the body, the
    # release collar and the splined boss
    vv_ = np.array([-u1[1], 0.0, u1[0]])
    ey_ = np.array([0.0, 1.0, 0.0])
    D.body(QRP, SH.rplate("flange", o + es * a0, ey_, vv_,
                          SH.circle_poly(32.0, 48), 7.0,
                          0.0, holes=[(0.0, 0.0, 24.0)],
                          look=SH.ANOD_RED))
    D.body(QRP, SH.rev("quick release", o + es * (a0 + 7.0), es,
                       [(10.0, 0.0), (21.0, 0.0), (21.0, 17.0),
                        (28.0, 18.0, 1.5), (28.0, 33.0, 1.5), (19.0, 34.0),
                        (19.0, L - 7.0), (10.0, L - 7.0)],
                       look=SH.ANOD_RED))
    D.pattern("car", {
        "name": "steering wheel to quick release", "owner": QRP,
        "mate": "Steering wheel", "origin": o + es * a0, "z": -es, "x": ey_,
        "points": [(C.QR_PCD / 2 * math.cos(a), -C.QR_PCD / 2 * math.sin(a))
                   for a in C.QR_BOLT_ANGLES],
        "size": "M6", "std": "iso4762", "owner_fit": "tapped",
        "owner_depth": 8.0, "owner_thread_depth": 7.0,
        "mate_depth": t + 1.0, "head": "mate"})
    c1 = o + es * (a0 + L)
    D.joint("clip", (QRP, tuple(c1), "plane", None, None),
            ({"ext": ["Cockpit (car)", "Steering column"]}, tuple(c1),
             "plane", None, None), "the quick release's hub on the column's "
            "spline")
    out["quick_release"] = {"from": tuple(o + es * a0), "to": tuple(c1)}
    # --- the steering wheel's bought parts (fs_wheel) ---------------------
    out["wheel"] = wheel_parts(D, W, u1, t, st["bearing_at"])
    return out


def wheel_parts(D, W, u1, t, bearing_at):
    """The buttons, the drive-mode rotary, the paddles with their brackets
    and switches, the connector and its coiled lead, on the steering
    wheel's plate (fs_wheel's layout; the plate is the controls stage's)."""
    import fs_wheel as FW
    o, ea, eb, es = FW.basis(W, u1)
    WH = {"ext": ["Cockpit (car)", "Steering wheel"]}
    face = -t / 2.0                     # the driver's face, s
    back = t / 2.0

    def P(a, b, s):
        return FW.to_car(W, u1, a, b, s)
    caps = {"green": SH.GREEN, "blue": SH.BLUE, "yellow": SH.YELLOW,
            "white": SH.WHITE, "black": SH.BLACK, "red": SH.RED}
    out = {"buttons": {}}
    for nm, (a, b), why, cap in FW.BUTTONS:
        pn = f"Wheel button: {nm} (APEM IZM 16 mm)"
        D.part(pn, "stainless_steel", bought(
            "APEM", "IZM series 16 mm momentary pushbutton, IP67 (its cap "
            f"colour {cap})", 12.0, None, "APEM's IZM drawing: a 19 mm "
            "bezel 2 mm proud, the cap, the M16 body and its nut behind a "
            "1-6 mm panel, the switch's tail; " + why, verified=False),
            mass_g=12.0)
        p = P(a, b, face)
        D.body(pn, SH.rev("bezel", p, -es, [(8.1, 0.0), (9.5, 0.0),
                                            (9.5, 1.4, 0.6), (8.6, 2.0),
                                            (8.1, 2.0)], look=SH.STEEL))
        D.body(pn, SH.rev("cap", p, -es, [(0.0, 0.0), (7.6, 0.0),
                                          (7.6, 1.8, 0.5), (0.0, 1.8)],
                          look=caps[cap]))
        D.body(pn, SH.rev("body", p, es, [(5.0, 0.0), (8.0, 0.0),
                                          (8.0, t + 12.0), (5.0, t + 12.0)],
                          look=SH.STEEL))
        D.body(pn, SH.rev("nut", P(a, b, back), es,
                          [(8.05, 0.0), (11.0, 0.0), (11.0, 3.0),
                           (8.05, 3.0)], look=SH.STEEL))
        D.body(pn, SH.rev("tail", P(a, b, back + 12.0), es,
                          [(0.0, 0.0), (6.0, 0.0), (6.0, 9.0, 1.0),
                           (0.0, 9.0)], look=SH.BLACK))
        D.joint("clamp", (pn, tuple(P(a, b, 0.0)), "cylinder", 8.0, None),
                (WH, tuple(P(a, b, 0.0)), "cylinder", 8.1, None),
                f"the {nm} button nutted in the wheel's plate")
        out["buttons"][nm] = [round(float(v), 1) for v in P(a, b, face)]
    # the drive-mode rotary (Grayhill 56 series, 12 positions) and its knob
    R = FW.ROTARY
    RP = "Wheel rotary switch: drive mode (Grayhill 56 series)"
    D.part(RP, "plastic_black", bought(
        "Grayhill", "56 series sealed rotary switch, 12 positions, 30 deg "
        "throw, with a knurled knob", 25.0, None, "Grayhill's 56 series "
        "drawing: dia 25.4 body behind the panel, 3/8-32 bushing, the 6.35 "
        "shaft; its knob dia 22", verified=False), mass_g=25.0)
    a, b = R["c"]
    D.body(RP, SH.rev("body", P(a, b, back), es,
                      [(0.0, 0.0), (12.7, 0.0), (12.7, 15.0, 1.0),
                       (0.0, 15.0)], look=SH.BLACK))
    D.body(RP, SH.rev("bushing and nut", P(a, b, back), -es,
                      [(0.0, 0.0), (4.7, 0.0), (4.7, t + 1.0),
                       (0.0, t + 1.0)], look=SH.STEEL))
    D.body(RP, SH.rev("knob", P(a, b, face - 1.0), -es,
                      [(0.0, 0.0), (R["knob_d"] / 2, 0.0),
                       (R["knob_d"] / 2, R["knob_h"] - 3.0, 1.5),
                       (R["knob_d"] / 2 - 3.0, R["knob_h"], 2.0),
                       (0.0, R["knob_h"])], look=SH.ANOD_BLACK))
    D.joint("clamp", (RP, tuple(P(a, b, 0.0)), "cylinder", 4.7, None),
            (WH, tuple(P(a, b, 0.0)), "cylinder", R["hole"] / 2, None),
            "the rotary's bushing nutted in the wheel's plate")
    # the paddles: a CFRP blade on a machined bracket, a micro-switch under
    # each blade
    PD = FW.PADDLE
    PB = "Paddle brackets"
    D.part(PB, "aluminum_6061_t6", made("machined", "6061, two brackets "
           "with the paddles' pivot bores; drawing"), drawing=True)
    PBL = "Paddles (CFRP)"
    D.part(PBL, "carbon_fibre", made("machined", "3 mm CFRP plate, "
           "routed; drawing"), drawing=True)
    MS = "Paddle micro-switch (Honeywell V7)"
    D.part(MS, "plastic_black", bought(
        "Honeywell", "V7 series miniature basic switch (V7-1C17D8)", 8.0,
        None, "the V7's case 27.8 x 15.9 x 10.3 (Honeywell's drawing): a "
        "box is its shape", verified=False), mass_g=8.0)
    br = PD["bracket"]
    sw = PD["switch"]
    def back_rect(name, s, a_rng, b_rng, h, r, holes=(), taps=()):
        """A rounded rectangle on the plane s, a_rng x b_rng, standing h
        toward +s (away from the driver): u = a, v = -b (n = +s); taps
        (a, b, size) tapped blind from the plane s."""
        a0_, a1_ = sorted(a_rng)
        b0_, b1_ = b_rng
        return SH.rplate(name, P(a0_, b1_, s), ea, -eb,
                         [(0, 0), (a1_ - a0_, 0), (a1_ - a0_, b1_ - b0_),
                          (0, b1_ - b0_)], h, radii=r,
                         holes=[(ha - a0_, b1_ - hb, dd)
                                for ha, hb, dd in holes],
                         taps=[(ha - a0_, b1_ - hb, sz, min(8.0, h - 1.0),
                                "near") for ha, hb, sz in taps])
    for nm, sg, why in FW.PADDLES:
        ac = sg * sum(br["a"]) / 2.0
        D.body(PB, back_rect(f"bracket {nm}", back,
                             (sg * br["a"][0], sg * br["a"][1]), br["b"],
                             PD["s"] - back, 3.0))
        D.body(PBL, back_rect(nm, PD["s"], (sg * PD["a"][0],
                                             sg * PD["a"][1]), PD["b"],
                              PD["t"], PD["r"]))
        D.body(MS, back_rect(f"switch {nm}", back,
                             (sg * sw["a"][0], sg * sw["a"][1]), sw["b"],
                             sw["h"], 0.8))
        D.pattern("car", {
            "name": f"{nm} bracket to wheel", "owner": PB,
            "mate": "Steering wheel", "origin": P(ac, 0.0, back), "z": -es,
            "x": eb, "points": [(bb, 0.0) for bb in PD["screws_b"]],
            # (through the steering wheel: critical, T 10.1.3's types)
            "size": "M4", "std": "iso4762", "owner_fit": "tapped",
            "owner_depth": 10.0, "owner_thread_depth": 9.0,
            "mate_depth": t + 1.0, "head": "mate"})
        cb = P(sg * sum(br["a"]) / 2.0, sum(br["b"]) / 2.0, back)
        D.joint("bond", (PB, tuple(cb), "plane", None, tuple(-es)),
                (WH, tuple(cb), "plane", None, tuple(es)),
                f"{nm}'s bracket on the plate (and its two M4)")
        cp_ = P(sg * (br["a"][1] - 3.0), sum(br["b"]) / 2.0, PD["s"])
        D.joint("clamp", (PBL, tuple(cp_), "plane", None, tuple(-es)),
                (PB, tuple(cp_), "plane", None, tuple(es)),
                f"{nm} on its pivot in the bracket")
        cs = P(sg * sum(sw["a"]) / 2.0, sum(sw["b"]) / 2.0, back)
        D.joint("bond", (MS, tuple(cs), "plane", None, tuple(-es)),
                (WH, tuple(cs), "plane", None, tuple(es)),
                f"{nm}'s switch screwed to the plate")
    # the connector (Deutsch Autosport, 6-way) and its coiled lead
    CN = "Wheel connector (Deutsch AS 6-way)"
    D.part(CN, "aluminum_6061_t6", bought(
        "Deutsch (TE)", "AS series 6-way jam-nut receptacle and plug "
        "(AS0-08-35PN / AS6-08-35SN class)", 30.0, None, "shell 16, the "
        "jam nut behind the plate, the plug and its backshell", verified=
        False), mass_g=30.0)
    a, b = FW.CONNECTOR["c"]
    D.body(CN, SH.rev("jam nut", P(a, b, face), -es,
                      [(8.5, 0.0), (11.0, 0.0), (11.0, 2.5), (8.5, 2.5)],
                      look=SH.ANOD_BLACK))
    for b_ in SH.circ_connector("plug", P(a, b, back), es,
                                FW.CONNECTOR["shell_d"],
                                FW.CONNECTOR["len"], look=SH.ANOD_BLACK,
                                boot_d=7.0):
        D.body(CN, b_)
    D.joint("clamp", (CN, tuple(P(a, b + 10.0, face)), "plane", None,
                      tuple(es)),
            (WH, tuple(P(a, b + 10.0, face)), "plane", None, tuple(-es)),
            "the connector's receptacle jam-nutted in the plate")
    # the coiled lead: from the plug's boot round the column (two turns
    # of a 7 mm cable at r 34) to the column bearing's housing, where its
    # far plug meets the LV harness's branch
    import fs_controls as C
    tail = P(a, b, back + FW.CONNECTOR["len"])
    bear = np.array([bearing_at[0], 0.0, bearing_at[1]])
    s0 = float((tail - o) @ es) + 6.0
    s1 = float((bear - o) @ es) - C.BEARING_LEN / 2.0 - 8.0
    pts = [tuple(tail), tuple(tail + es * 6.0)]
    nturn = 2.0
    N = 36
    for i in range(1, N + 1):
        f = i / N
        ang = -math.pi / 2 + 2 * math.pi * nturn * f
        s_ = s0 + (s1 - s0) * f
        pts.append(tuple(o + es * s_ + 34.0 * (math.cos(ang) * ea +
                                                math.sin(ang) * eb)))
    D.route("wheel coiled lead", "lv", pts, 7.0, part="Wheel coiled lead "
            "(6-core, PU)", mirror=False, source=bought(
                "Lapp", "coiled cable, 6 x 0.25 mm2, PU sheath", None,
                None, "kg/m ESTIMATED", verified=False),
            material="copper", kg_m=0.05, bend_r=6.0)
    D.joint("clamp", ("Wheel coiled lead (6-core, PU)", pts[0], None, None,
                      None), (CN, pts[0], None, None, None),
            "the lead in the plug's boot")
    out["lead_end"] = [float(v) for v in pts[-1]]
    return out


def accelerator(D, g, pd):
    """The accelerator pedal (out of the pedal box as its own part), its two
    APPS on a bracket on the tray, its stop; the brake pressure sensors
    (BSE) on a manifold block on the tray."""
    import fs_controls as C
    piv, face = pd["pivot"], pd["face"]
    tz = pd["tray"]["z"][1]
    AP = "Accelerator pedal"
    D.part(AP, "aluminum_7075_t6", made("machined", "7075-T6 plate, "
           "CNC-milled; drawing"), drawing=True)
    y0, y1 = C.THROTTLE_Y - 6.0, C.THROTTLE_Y + 6.0
    outline = C.pedal_outline(piv, face)
    # the arm in the side plane (x, z), extruded across y
    D.body(AP, {"k": "prism_xz", "name": "arm", "poly": outline,
                "y": (y0, y1), "holes": [(piv[0], piv[1], 12.5)]})
    # its pivot: an M12 8.8 bolt through the pedal box's throttle clevises
    # and the pedal (the brake pedal's is the same: fs_car_mount), the
    # clevises drilled at the car stage (accelerator_pivot)
    half = C.PEDAL_W / 2 + 2.0 + 3.0 + 3.0
    D._accel_pivot = {"x": piv[0], "z": piv[1], "y": C.THROTTLE_Y,
                      "half": half}
    pw, ph, pt = C.PAD
    D.body(AP, box("pad", (face[0] - pt, face[0]),
                   (C.THROTTLE_Y - 30.0, C.THROTTLE_Y + 30.0),
                   (face[1] - 40.0, face[1] + 40.0)))
    # APPS: two Variohm Euro-XPD on a bracket standing on the tray
    APB = "APPS bracket"
    D.part(APB, "aluminum_6061_t6", made("weldment", "two 3 mm 6061 "
           "plates welded at 90 deg; drawing"), drawing=True)
    yb = C.THROTTLE_Y - 6.0 - 2.0 - 3.0 - 6.0 - 12.0    # past the clevis
    #                                                   and the pivot bolt's
    #                                                   head
    bx0, bx1 = piv[0] - 70.0, piv[0] + 25.0
    s1 = (piv[0], piv[1])
    s2 = (piv[0] - 45.0, piv[1] + 10.0)
    sh = []
    for sx, sz in (s1, s2):
        sh += [(sx - 16.0, sz), (sx + 16.0, sz)]
    fh = [(piv[0] - 62.0, yb - 24.0), (piv[0] - 34.0, yb - 18.0)]
    D.body(APB, plate("upright", (bx0, yb, tz + 3.0), (1, 0, 0),
                      (0, 0, 1), rect(0, bx1 - bx0, 0, s2[1] + 25.0 - tz),
                      3.0, [(sx - bx0, sz - tz - 3.0, 10.0)
                            for sx, sz in (s1, s2)]))
    D.body(APB, plate("foot", (bx0, yb - 30.0, tz), (1, 0, 0), (0, 1, 0),
                      rect(0, piv[0] - 26.0 - bx0, 0, 30.0), 3.0))
    D.pattern("car", {
        "name": "APPS bracket to pedal tray", "owner": APB,
        "mate": "Pedal box", "origin": (0.0, 0.0, tz),
        "z": (0.0, 0.0, -1.0), "x": (1.0, 0.0, 0.0),
        "points": [(x, -y) for x, y in fh], "size": "M5", "std": "iso4762",
        "nut_std": "iso7042", "washer_under_nut": True,
        "owner_depth": 3.5, "mate_depth": C.TRAY_T + 1.0, "head": "owner"})
    VS = "APPS sensor (Variohm Euro-XPD-2832-836-214-911-00)"
    D.part(VS, "plastic_white", bought(
        "Variohm EuroSensor", "Euro-XPD-2832-836-214-911-00", 40.0,
        "https://media.distrelec.com/", "Hall, redundant outputs (one "
        "rising, one falling: T 11.8.6), dia 28 body, 42 flange, 8 mm "
        "D-shaft; mass ESTIMATED", verified=True), mass_g=40.0,
        occurrences=[(0.0, 0.0, 0.0), (s2[0] - s1[0], 0.0, s2[1] - s1[1])])
    for k, (sx, sz) in enumerate((s1,)):
        yb0 = yb - 3.0
        # Variohm's Euro-XPD: 5 mm flange (clear of the R14 body at +-16.5),
        # round body, connector out the side, D-shaft through bracket
        D.body(VS, SH.rplate(f"APPS {k + 1} flange", (sx, yb0, sz),
                             (1, 0, 0), (0, 0, 1),
                             [(-22.0, -8.0), (22.0, -8.0), (22.0, 8.0),
                              (-22.0, 8.0)], 5.0, 7.9, look=SH.BLACK))
        D.body(VS, SH.rev(f"APPS {k + 1} body", (sx, yb0 - 5.0, sz),
                          (0, -1, 0), [(0.0, 0.0), (14.0, 0.0),
                                       (14.0, 19.0, 2.0), (0.0, 22.0)],
                          look=SH.BLACK))
        for b_ in SH.rect_connector(f"APPS {k + 1} connector",
                                    (sx, yb0 - 16.0, sz + 13.5), (0, 0, 1),
                                    16.0, 9.0, 16.0, up=(1, 0, 0)):
            D.body(VS, b_)
    yb0 = yb - 3.0
    for k, (sx, sz) in enumerate((s1, s2)):
        sp_apps = {
            "name": f"APPS {k + 1}", "owner": VS,
            "owner_occ": VS if k == 0 else f"{VS} (2)", "mate": APB,
            "origin": (sx, yb0, sz), "z": (0.0, 1.0, 0.0),
            "x": (1.0, 0.0, 0.0), "points": [(-16.5, 0.0), (16.5, 0.0)],
            "size": "M4", "std": "iso4762", "owner_fit": "tapped",
            "owner_depth": 5.5, "owner_thread_depth": 5.0,
            "mate_depth": 3.5, "head": "mate"}
        if k > 0:
            sp_apps["owner_pattern"] = "APPS 1"
        D.pattern("group", sp_apps)
    # the stop post ahead of the arm: the full-throttle stop (an M6 bolt in
    # its rear face, set to the APPS' range) and the two return springs'
    # seats (T 11.8.4), on a foot screwed to the tray
    sp = C.return_springs(pd)
    ST = "Accelerator stop post"
    D.part(ST, "aluminum_6061_t6", made("machined", "6061 block; drawing"),
           drawing=True)
    xs1 = float(sp["x_post"])            # its rear face
    zs_top = float(sp["z"]) + 12.0
    D.body(ST, plate("post", (xs1 - 14.0, C.THROTTLE_Y - 17.0, tz),
                     (1, 0, 0), (0, 1, 0), rect(0, 14.0, 0, 34.0),
                     zs_top - tz, []))
    D.body(ST, plate("foot", (xs1 - 34.0, C.THROTTLE_Y - 17.0, tz),
                     (1, 0, 0), (0, 1, 0), rect(0, 20.0, 0, 34.0), 3.0))
    D.pattern("car", {
        "name": "stop post to tray", "owner": ST, "mate": "Pedal box",
        "origin": (xs1 - 24.0, C.THROTTLE_Y, tz), "z": (0.0, 0.0, -1.0),
        "x": (1.0, 0.0, 0.0), "points": [(0.0, 0.0)], "size": "M5",
        "std": "iso4762", "nut_std": "iso7042", "washer_under_nut": True,
        "owner_depth": 3.5, "mate_depth": C.TRAY_T + 1.0, "head": "owner"})
    # the springs' cup on the arm's front face: a 6061 block screwed to
    # the arm (one M5 into it), a spigot for each spring
    CU = "Accelerator spring cup"
    D.part(CU, "aluminum_6061_t6", made("machined", "6061 block; drawing"),
           drawing=True)
    xc = float(sp["x_cup"])
    zc = float(sp["z"])
    # (bonded to the arm's front face: Loctite EA 9466, the springs only
    # ever push it onto the arm)
    D.body(CU, plate("cup", (xc, C.THROTTLE_Y - 17.0, zc - 8.0), (1, 0, 0),
                     (0, 1, 0), rect(0, C.CUP_T - 0.9, 0, 34.0), 16.0, []))
    D.joint("bond", (CU, (xc + C.CUP_T - 0.9, C.THROTTLE_Y, zc), "plane",
                     None, (1, 0, 0)),
            (AP, (xc + C.CUP_T - 0.9, C.THROTTLE_Y, zc), None, None, None),
            "the springs' cup bonded on the accelerator's arm")
    SPR = f"Accelerator return spring ({C.SPRING['vendor']} " \
        f"{C.SPRING['pn']})"
    D.part(SPR, "steel", bought(
        C.SPRING["vendor"], C.SPRING["pn"] + " (stainless compression "
        "spring, OD 0.300 in, wire 0.035 in, free 2.000 in)", 2 * 2.0,
        "https://www.asraymond.com/", "two, side by side (T 11.8.4: each "
        "returns the pedal alone, fs_controls.return_springs); the "
        "designation is ASR's size code: a stock size to confirm in the "
        "catalogue", verified=False), mass_g=4.0)
    od, wd = C.SPRING["od"], C.SPRING["wire"]
    for k, dy in enumerate((-C.SPRING_DY, C.SPRING_DY)):
        yk = C.THROTTLE_Y + dy
        D.body(SPR, SH.rev(f"spring {k + 1}", (xs1, yk, zc), (1, 0, 0),
                           [(od / 2.0 - wd, 0.0), (od / 2.0, 0.0),
                            (od / 2.0, xc - xs1), (od / 2.0 - wd, xc - xs1)],
                           look=SH.STEEL))
        D.joint("clip", (SPR, (xs1, yk, zc), "plane", None, (-1, 0, 0)),
                (ST, (xs1, yk, zc), "plane", None, (1, 0, 0)),
                f"return spring {k + 1} on its seat in the stop post")
    D.joint("clamp", (CU, (xc, C.THROTTLE_Y, zc), "plane", None,
                      (-1, 0, 0)),
            (SPR, (xc, C.THROTTLE_Y + C.SPRING_DY, zc), "plane", None,
             (1, 0, 0)), "the springs' far ends on the cup's spigots")
    out_bots = bots_switch(D, pd)
    # BSE: two pressure sensors in a manifold block on the tray (each
    # circuit's line tees through it)
    MB = "BSE manifold block"
    D.part(MB, "aluminum_6061_t6", made("machined", "6061, ported for "
           "-3AN and M10x1; drawing"), drawing=True)
    import fs_brakes as FB
    mx0, mx1, my0, my1 = FB.MANIFOLD
    mz1 = tz + 30.0
    D.body(MB, plate("block", (mx0, my0, tz), (1, 0, 0), (0, 1, 0),
                     rect(0, mx1 - mx0, 0, my1 - my0), 30.0,
                     [(10.0, 17.5, 10.0), (30.0, 17.5, 10.0)]))
    # (its front foot 14 long: at 18 it reached the braced pedal box's
    # left pad)
    D.body(MB, plate("foot", (mx0 - 14.0, my0, tz), (1, 0, 0), (0, 1, 0),
                     rect(0, 14.0, 0, my1 - my0), 3.0))
    D.body(MB, plate("foot 2", (mx1, my0, tz), (1, 0, 0), (0, 1, 0),
                     rect(0, 18.0, 0, my1 - my0), 3.0))
    D.pattern("car", {
        "name": "BSE manifold to tray", "owner": MB, "mate": "Pedal box",
        "origin": (0.0, my0 + 17.5, tz), "z": (0.0, 0.0, -1.0),
        "x": (1.0, 0.0, 0.0), "points": [(mx0 - 7.0, 0.0), (mx1 + 9.0, 0.0)],
        "size": "M5", "std": "iso4762", "nut_std": "iso7042",
        "washer_under_nut": True, "owner_depth": 3.5,
        "mate_depth": C.TRAY_T + 1.0, "head": "owner"})
    BS = "Brake pressure sensor (TE XPM10)"
    D.part(BS, "steel", bought(
        "TE Connectivity", "XPM10 (M10x1, 0-200 bar)", 20.0,
        "https://www.mouser.com/datasheet/2/418/7/ENG_DS_XPM10_A5-2075561."
        "pdf", "flush-diaphragm M10x1; an inline amplifier in the harness; "
        "TE's datasheet (03/2020, vendor/te_xpm10/): hex 15 AF (drawn so: "
        "at 19 the two 20 mm apart met), the M10x1 "
        "thread 14.5, 7-28 above the hex by version, < 20 g without "
        "cable: the drawn dia 19 x 45 holds the larger versions; one per "
        "brake circuit, the second the first's part moved 20 mm along the "
        "manifold"), mass_g=20.0,
        occurrences=[(0.0, 0.0, 0.0), (20.0, 0.0, 0.0)])
    for k, x in enumerate((mx0 + 10.0, mx0 + 30.0)):
        D.joint("clamp", (BS if k == 0 else f"{BS} (2)",
                          (x, my0 + 17.5, mz1 - 5.0), "cylinder", 5.0, None),
                (MB, (x, my0 + 17.5, mz1 - 5.0), "cylinder", 5.0, None),
                f"BSE {k + 1} screwed into the manifold (M10x1)")
        if k:
            continue        # (the second is the first's bodies, moved)
        # TE's XPM10: the M10 thread in the manifold, its hex, the body
        # and the sealed connector on top
        D.body(BS, cyl("BSE thread", (x, my0 + 17.5, mz1 - 10.0),
                       (x, my0 + 17.5, mz1), 5.0))
        D.body(BS, {"k": "plate", "name": "BSE hex",
                    "o": [x, my0 + 17.5, mz1], "u": [1.0, 0.0, 0.0],
                    "n": [0.0, 0.0, 1.0], "poly": SH.hexagon(15.0),
                    "t": 8.0, "holes": [], "loops": [], "look": SH.STEEL})
        D.body(BS, SH.rev("BSE body", (x, my0 + 17.5, mz1 + 8.0),
                          (0, 0, 1), [(0.0, 0.0), (8.0, 0.0),
                                      (8.0, 22.0, 1.0), (6.5, 24.0),
                                      (6.5, 37.0, 1.0), (0.0, 37.0)],
                          look=SH.STEEL))
    # where the LV loom plugs in (fs_loom): APPS 1's connector, BSE 1's,
    # the BOTS's contact block
    return {"bots": out_bots, "return_springs": sp,
            "apps_bracket_y": yb,
            "apps_connector": [float(s1[0]), yb - 3.0 - 14.0,
                               float(s1[1]) + 13.5 + 16.0],
            "bse_connector": [mx0 + 10.0, my0 + 17.5, mz1 + 8.0 + 37.0]}


BOTS_PART = "BOTS (Eaton M22-PV + M22-A + M22-K01)"


def bots_switch(D, pd):
    """The brake over-travel switch (T 6.2): Eaton's latching mushroom on a
    flap over the reservoirs' shelf, the flap on a spring hinge screwed to
    the shelf; where fs_controls.bots puts it. Returns where its contact
    block's terminals are (the loom's end)."""
    import fs_controls as C
    bt = C.bots(pd)
    hz = bt["hinge_z"]
    xf = bt["flap_x"]                    # the flap's rear face
    ft = C.BOTS_FLAP["t"]
    y0, y1 = C.BOTS_FLAP["y"]
    zt = C.BOTS_FLAP["z_top"]
    zs1 = C.SHELF_Z[1]
    FL = "BOTS flap"
    D.part(FL, "aluminum_6061_t6", made("sheet", "3 mm 6061, laser-cut: "
           "the M22's 22.3 mm hole, the hinge leaf's two M4"),
           sheet={"material": "aluminum_6061_t6", "gauge": "3mm"})
    # (its foot 3 mm over the knuckle's axis: the hinge's socket heads on
    # the shelf stand 4 mm over the fixed leaf, the button heads they
    # replaced 2.2: at 1 mm over it the foot sat in them)
    fb = 3.0
    D.body(FL, plate("flap", (xf - ft, y0, hz + fb), (0, 1, 0), (0, 0, 1),
                     rect(0, y1 - y0, 0, zt - hz - fb), ft,
                     [(C.BRAKE_Y - y0, C.BOTS_Z - hz - fb, 22.3)]
                     + [(C.BRAKE_Y + s_ * 12.0 - y0, 10.0 - fb, HOLE["M4"])
                        for s_ in (-1, 1)]))
    HG = f"BOTS spring hinge ({C.BOTS_HINGE['vendor']} " \
        f"{C.BOTS_HINGE['pn'].split(' (')[0]})"
    hg = C.BOTS_HINGE
    D.part(HG, "steel", bought(
        hg["vendor"], hg["pn"], 60.0, None, "a stainless hinge with a "
        "torsion spring in its knuckle that holds the flap upright "
        f"against the switch's latch ({bt['latch_torque_nm']} N m, "
        "ESTIMATED force); designation and torque ESTIMATED from the "
        "class, to confirm", verified=False), mass_g=60.0)
    kr = hg["knuckle_r"]
    xk = xf - ft - kr
    w = hg["w"]
    D.body(HG, cyl("knuckle", (xk, C.BRAKE_Y - w / 2.0, hz),
                   (xk, C.BRAKE_Y + w / 2.0, hz), kr, 1.5))
    D.body(HG, plate("fixed leaf", (xk + kr - 0.5, C.BRAKE_Y - w / 2.0, zs1),
                     (1, 0, 0), (0, 1, 0), rect(0, hg["leaf"], 0, w),
                     hg["t"]))
    D.body(HG, plate("moving leaf", (xf - ft - hg["t"], C.BRAKE_Y - w / 2.0,
                                     hz + kr - 1.0), (0, 1, 0), (0, 0, 1),
                     rect(0, w, 0, 20.0), hg["t"],
                     [(w / 2.0 + s_ * 12.0, 9.0 - (kr - 2.0), HOLE["M4"])
                      for s_ in (-1, 1)]))
    D.pattern("car", {
        "name": "BOTS hinge to shelf", "owner": HG, "mate": "Pedal box",
        "origin": (0.0, 0.0, zs1), "z": (0.0, 0.0, -1.0),
        "x": (1.0, 0.0, 0.0),
        "points": [(hx, -hy) for hx, hy in C.bots_hinge_holes(bt, pd)],
        # (in the pedal box: the brakes', so critical: a socket head on a
        # lock nut, T 10.1.3 and T 10.2.1)
        "size": "M4", "std": "iso4762", "nut_std": "iso7040",
        "washer_under_nut": False, "owner_depth": hg["t"] + 0.5,
        "mate_depth": (C.SHELF_Z[1] - C.SHELF_Z[0]) + 0.5, "head": "owner"})
    for s_ in (-1, 1):
        D.bolt((xf, C.BRAKE_Y + s_ * 12.0, hz + 10.0), (-1, 0, 0),
               ft + hg["t"], size="M4",
               why="BOTS flap to the hinge's moving leaf")
    D.part(BOTS_PART, "plastic_black", bought(
        "Eaton", "M22-PV (38 mm, pull to release; cat. 216876) + M22-A + "
        "M22-K01", 80.0, None, "M22 family (Eaton's drawing: front ring "
        "29.7, 22.3 mm hole, fixing adapter, an NC contact element); the "
        "BOTS (T 6.2.3: a push-pull switch), latching, in the shutdown "
        "circuit"), mass_g=80.0)
    p_ = np.array([xf, C.BRAKE_Y, C.BOTS_Z])
    for b_ in SH.m22("BOTS", p_, (1, 0, 0), kind="mush38", panel_t=ft):
        D.body(BOTS_PART, b_)
    D.joint("clamp", (BOTS_PART, tuple(p_ - np.array([ft / 2, 0, 0])),
                      "cylinder", 11.15, None),
            (FL, tuple(p_ - np.array([ft / 2, 0, 0])), "cylinder", 11.15,
             None), "the BOTS held in its flap by its fixing adapter")
    # its contact block's back: 3 + 9 + 34 ahead of the flap
    return {"connector": [float(xf - ft - 9.0 - 34.0), C.BRAKE_Y,
                          C.BOTS_Z], "analysis": bt}


# ---------------------------------------------------------------------------
def harness(D, g, info):
    """The HV and LV harness as swept paths with their real sections,
    clipped to the frame; the orange HV cables (EV 4.5.8) in glands where
    they pass a wall; the coolant hoses."""
    C = SC.CABLE
    e = D._enc
    # --- HV DC: the TSAC's connector (left wall) up to the junction box
    # (the HVD in DC+, the officials' logger in DC-) and down to the
    # enclosure (fs_hv) -------------------------------------------------------
    plug = "HV connector plug (Amphenol ePower-Lite, 2-pole, HVIL)"
    D.part(plug, "plastic_white", bought(
        "Amphenol", "ePower-Lite 2-pole plug, 5.7 mm RADSOK, HVIL, for "
        "16 mm2 (ELP2 series)", None, None, "rated 100 A with 16 mm2 "
        "(Amphenol's ePower-Lite sheet: 16 mm2 max. 100 A); the exact "
        "part number and the envelope (50 x 35 x 40 mm) ESTIMATED",
        verified=False), mass_g=90.0)
    import fs_accumulator as A
    import fs_hv as HV
    # the TSAC's HV connector: fs_accumulator.electrical_items' (its outer
    # face at the left wall's YO + 25)
    hx0, hx1 = A.XW0 + 15.0, A.XW0 + 75.0
    hy = A.YO + 25.0
    hz = A.Z_FLOOR + 65.0
    # the plug: the moulded body on the header, its latch lever over it,
    # the two cables' seals leaving its back (outboard: +y)
    D.body(plug, SH.rplate("plug body", (hx0 + 1.0, hy + 22.0, hz - 24.0),
                           (1, 0, 0), (0, 0, 1),
                           rect(0, hx1 - hx0 - 2.0, 0, 48.0), 22.0, 6.0,
                           look=SH.ORANGE))
    D.body(plug, SH.rplate("latch", (hx0 + 12.0, hy + 4.0, hz + 24.0),
                           (1, 0, 0), (0, 1, 0), rect(0, 34.0, 0, 16.0),
                           4.0, 2.0, look=SH.ORANGE))
    # (each cable seal's mouth flared: the runs bend from the plug's back
    # on, and in the seal's 6 mm the axis leaves the straight by
    # 6^2 / (2 DC_BEND_R) = 0.5)
    sag = 6.0 ** 2 / (2.0 * HV.DC_BEND_R)
    rc = C["hv_dc_16"]["od_mm"] / 2.0
    for k, dz in enumerate((-14.0, 14.0)):
        D.body(plug, SH.rev(f"cable seal {k + 1}", (hx0 + 20.0 + 20.0 * k,
                                                     hy + 22.0, hz + dz),
                            (0, 1, 0), [(rc, 0.0), (8.0, 0.0),
                                        (8.0, 4.0, 1.0), (7.0, 6.0),
                                        (rc + sag + 0.2, 6.0), (rc, 0.2)],
                            look=SH.ORANGE))
    D.joint("clip", (plug, ((hx0 + hx1) / 2, hy, hz), "plane", None,
                     (0, -1, 0)),
            ({"ext": ["Accumulator", "TSAC box", "TSAC open",
                      A.HV_HEADER]},
             ((hx0 + hx1) / 2, hy, hz), "plane", None, (0, 1, 0)),
            "the plug latched on the TSAC's HV connector (HVIL)")
    D._dc_runs = HV.dc_runs(D, hx0, hy, hz, D._jb_ends, D._dc_term[1],
                            e["x1"], term_part=D._dc_term[0])
    # the BSPD's current sensor (T 11.6.6, 11.6.9: outside the TSAC):
    # clamped round DC+ out where it leaves the junction box
    HV.bspd_sensor(D, D._dc_runs)
    # the TSMPs' leads, from the box's DC link side to the sockets
    HV.tsmp_leads(D, D._jb_ends, info["safety"]["tsmp_backs"])
    # --- phase cables to the rear motor (left; the right mirrored) -------------
    ph = C["hv_phase"]
    # each phase cable ends in an EMC gland in its motor's M16 power port
    # (the rear cover's face: corner_mounting.GLAND, AMK's STEP; the lead's
    # strain relief, EV 4.5.8)
    # (one part per motor, on its motor: each moves with its corner)
    gl_part = {ax: motor_part("Motor lead gland (M16 x 1.5)", ax)
               for ax in ("front", "rear")}
    gl_end = {}
    for ax in ("front", "rear"):
        GL = gl_part[ax]
        D.part(GL, "plastic_black", bought(
            "Lapp", "SKINTOP MS-M BRUSH 16x1.5 (EMC, nickel-plated brass) "
            "with its lock nut, one a motor: the screens contacted all "
            "round, the motor's housing grounded through them (EV 4.5.9, "
            "EV 3.1)", 18.0, None, "AF 24 nut, a 20 mm dome (Lapp's "
            "drawing); ESTIMATED", verified=False), mirror=True,
            mass_g=18.0, on_motor=ax)
        G, dg = D._motor_ports[ax]["gland"]
        # (its seal closed on the cable: the bore the cable's)
        rc = ph["od_mm"] / 2.0
        D.body(GL, {"k": "plate", "name": f"{ax} gland nut",
                    "o": [float(v) for v in G], "u": [1.0, 0.0, 0.0],
                    "n": [float(v) for v in dg], "poly": SH.hexagon(24.0),
                    "t": 5.0, "holes": [(0.0, 0.0, 2.0 * rc)], "loops": [],
                    "look": SH.ZINC})
        if ax == "front":
            # the front lead leaves forward: the gland on a 90 deg M16 x 1.5
            # elbow in the port. Straight out of the rear cover (inboard)
            # it pointed along its chord to the duct's end, and the 55 mm
            # the steering moves the gland along it could only be taken by
            # folding (30.8 mm against 43.2); leaving forward it hangs in a
            # loop ahead of the motor that the lock and the travel open and
            # close (the app's route over the motion: README "The harness").
            # (GL_CLOCK_DEG would turn it down in the port: see there)
            G2 = G + dg * GL_ELBOW[0] + GL_OUT * GL_ELBOW[1]
            D.body(GL, {"k": "pipe", "name": f"{ax} gland elbow",
                        "pts": [[float(v) for v in q] for q in (
                            G + dg * 5.0, G + dg * GL_ELBOW[0], G2)],
                        "od": 20.0, "wall": 20.0 / 2.0 - rc, "rb": 10.0,
                        "look": SH.ZINC})
            G_, dg_ = G2, GL_OUT
        else:
            G_, dg_ = G + dg * 5.0, dg
        D.body(GL, SH.rev(f"{ax} gland dome", G_, dg_,
                          [(rc, 0.0), (13.0, 0.0, 1.0), (12.0, 9.0, 3.0),
                           (8.0, 17.0, 2.0), (rc, 17.0)], look=SH.ZINC))
        gl_end[ax] = G_ + dg_ * 17.0
        mot = {"ext": [f"susp_{ax}", f"motor_{ax[0].upper()}L"],
               "ext_r": [f"susp_{ax}", f"motor_{ax[0].upper()}R"]}
        D.joint("clamp", (GL, tuple(G), "plane", None, None),
                (mot, tuple(G), "plane", None, tuple(dg)),
                f"the {ax} motor's lead gland in its power port", mirror=True)
    if inv_step_available():
        # from I2's middle U/V/W stud (AMK's STEP: the kit's rear end),
        # resting on it, down aft through the rear wall
        st_ = inv_car(INV_STEP["phase_studs"]["I2"])
        r_c = ph["od_mm"] / 2.0
        lead_r = [(st_[0] - 4.0, st_[1], st_[2] + r_c),
                  (INV_X[1] + 2.0, st_[1], st_[2] + r_c),
                  (1130.0, st_[1] + 8.0, 118.0)]
        land_r = (st_, (0, 0, 1), ("cylinder", r_c))
    else:
        lead_r = [(INV_X[1] - 1.5, 140.0, 105.0), (1128.0, 140.0, 105.0)]
        land_r = (lead_r[0], (1, 0, 0), ("plane", None))
    # inside the frame, a body out through the rear bay's side ahead of
    # its third post and aft along the post's outboard face to the P-clip
    # there (REAR_LEAD_CLIP: a tab on the post's outboard face, the clip's
    # ear on it under the lead, its nut clear of the tube); from that clip
    # to the motor's gland, where it moves with the corner, the car's cable
    # route (PHASE_REAR)
    P_, c_ = (np.asarray(REAR_LEAD_CLIP[0], float),
              unit(REAR_LEAD_CLIP[1]))
    pts = lead_r + [
           (1190.0, 140.0, 103.0), (1192.0, 225.0, 101.0),
           (1225.0, 258.0, 100.0), (1300.0, 262.0, 104.0),
           # (out between the bay's third diagonal, x 1365 at this height,
           # and its third post, x 1430)
           (1390.0, 262.0, 110.0), (1395.0, float(P_[1]), float(P_[2])),
           tuple(P_ - c_ * 1.0)]
    D.route("phase cable rear L", "hv", pts, ph["od_mm"],
            part=PHASE_PART, mirror=True, source=PHASE_SOURCE,
            material="copper", kg_m=ph["kg_m"])
    D._rear_lead_clip = (P_, c_)
    qw = _cross_x(pts, ENC["x"][1] - ENC["wall"] / 2.0)
    D._enc_wall_holes["rear"].append((qw[1], qw[2], ph["od_mm"] + 4.0))
    D._enc_wall_holes["rear"].append((-qw[1], qw[2], ph["od_mm"] + 4.0))
    PC = PHASE_PART
    if not inv_step_available():
        # (on AMK's kit: no joint on its studs, below at the front lead's)
        D.joint("clamp", (PC, land_r[0]) + land_r[2] + (None,),
                ("AMK 2WD inverter", land_r[0]) + land_r[2] + (land_r[1],),
                "the rear phase cable on its inverter's terminals",
                mirror=True)
    # --- front phase cables: out of the enclosure's side, through the
    # front plate into a conduit along the cockpit's side (left; mirrored)
    xf = D._front["x"]
    if inv_step_available():
        # from I1's middle U/V/W stud (AMK's STEP: the kit's front end),
        # resting on it, forward into the 20 mm between the plate's end and
        # the front wall, along it over the coolant pipes and out through
        # the left wall behind the front plate
        st_ = inv_car(INV_STEP["phase_studs"]["I1"])
        r_c = ph["od_mm"] / 2.0
        xg_ = ENC["x"][0] + ENC["wall"] + r_c + 0.5
        lead_f = [(st_[0] + 4.0, st_[1], st_[2] + r_c),
                  (xg_, st_[1], st_[2] + r_c + 7.0),
                  (xg_, 170.0, 150.0), (xf + 30.0, 246.0, 180.0)]
        land_f = (st_, (0, 0, 1), ("cylinder", r_c))
    else:
        lead_f = [(830.0, 191.0, 180.0), (830.0, e["yo"] + 14.0, 180.0),
                  (800.0, 240.0, 180.0), (xf + 10.0, 246.0, 180.0)]
        land_f = (lead_f[0], (0, 1, 0), ("plane", None))
    pts = lead_f + [
           (xf - 30.0, 246.0, 180.0), (690.0, 251.0, 240.0),
           (640.0, 246.0, 337.0), (300.0, 237.0, 338.0),
           # (4 mm up and out at x 250: the LV loom's trunk passes under
           # the right duct there, 2 mm off it)
           (252.0, 223.0, 331.0), (195.0, 210.0, 298.0),
           (190.0, 208.0, 200.0), (130.0, 199.0, 182.0),
           DUCT_TURN, DUCT_END,
           (0.0, 250.0, 183.0),
           (28.0, 320.0, 188.0),
           (gl_end["front"][0] - 25.0, gl_end["front"][1],
            gl_end["front"][2]),
           tuple(gl_end["front"])]
    # inside the frame, through the conduit to its end in the footwell, a
    # body; from the conduit's end to the motor's gland, where it moves
    # with the corner, the car's cable route (its section the trefoil's,
    # its bend the moving one, its cut length checked over the travel and
    # the lock by stage_systems.routes_over_motion)
    k_end = pts.index(DUCT_TURN) + 1
    # (its corners on the duct's 30 mm former: the trefoil on the duct's
    # axis)
    D.route("phase cable front L", "hv",
            pts[:k_end] + [tuple(np.subtract(PHASE_FRONT_OUT,
                                             DUCT_OUT_DIR))],
            ph["od_mm"], part=PHASE_PART, mirror=True,
            material="copper", kg_m=ph["kg_m"], bend_r=30.0)
    qw = _cross_y(pts, ENC["y"] - ENC["wall"] / 2.0)
    # (a grommeted hole 6 over the lead: it crosses the wall 27 deg off
    # square, on its bend)
    D._enc_wall_holes["left"].append((qw[0], qw[2], ph["od_mm"] + 6.0))
    D._enc_wall_holes["right"].append((qw[0], qw[2], ph["od_mm"] + 6.0))
    if not inv_step_available():
        D.joint("clamp", (PC, land_f[0]) + land_f[2] + (None,),
                ("AMK 2WD inverter", land_f[0]) + land_f[2] + (land_f[1],),
                "the front phase cable on its inverter's terminals",
                mirror=True)
    # (on AMK's kit the leads' ring lugs sit on its studs, but no joint
    # holds them there: a fastened joint between the lugs and AMK's
    # solids is refused, "a side's face does not resolve to a connector
    # frame", for the studs' tops and their shanks alike (README
    # "Inverters"); each lead is held by its glands and clips)
    qf, _ = on_route(pts, ENC["x"][0] - 1.75)
    D._front["pass"] += [(float(qf[1]), float(qf[2]), 20.0),
                         (-float(qf[1]), float(qf[2]), 20.0)]
    # the duct in the cockpit (T 4.8.1, 4.8.7: TS wiring behind two
    # layers, 0.5 mm aluminium toward it, an insulator toward the driver):
    # from the front plate's FR4 face along the cables to the footwell
    # (fs_hv.front_duct)
    xg = ENC["x"][0] - 2.5            # the front plate's FR4 face
    q, _ = on_route(pts, xg + 1e-6)
    k4 = len(lead_f)
    cpts = [tuple(q)] + [p for p in pts[k4:k4 + 9]] + [DUCT_END]
    info["duct"] = HV.front_duct(D, cpts)
    info["footwell_cover"] = HV.footwell_cover(D, g)
    # the front phase cables' motor leads: the car's route (from the
    # conduit's end to the gland)
    tail = [PHASE_FRONT_OUT] + PHASE_FRONT_LAY + [pts[-1]]
    CO = HV.DUCT_AL
    zo = DUCT_OUT_DIR                   # out of the duct, along it
    for tag, o, z in (("", tail[0], zo), (" (R)", mir(tail[0]), mir(zo))):
        D.frame(CO, f"phase cable out{tag}", o, z, ph["od_mm"] + 1.0,
                stub_mm=0.01)
    ge = np.asarray(gl_end["front"], float)
    dgf = GL_OUT                        # out of the gland's elbow
    # (on the gland, which moves with its motor: the right run ends on the
    # right gland's mirrored frame)
    GL = gl_part["front"]
    D.frame(GL, "front lead", ge, dgf, ph["od_mm"] + 1.0, stub_mm=0.01)
    D.route_type(name=PHASE_TYPE, kind="cable", od_mm=ph["od_mm"],
                 kg_per_m=ph["kg_m"], material="copper", colour="#e8761b",
                 min_bend_radius_mm=ph["bend_moving_mm"],
                 source="LAPP OLFLEX HV EV T6 FHLR2GCB2G 1x4 "
                 "(550000000806), three in a trefoil: OD 5.4 mm and 85 "
                 "kg/km a core (LAPP's data sheet); its bend 8 x the "
                 "core's OD where it moves (Coroplast's FHLR2GCB2G "
                 "sheets' unfixed laying; LAPP gives 4 x fixed only)")
    motor_lead_types(D, ph)
    r_ = D.app_route(PHASE_FRONT, "cable", None,
                     [{"stop": (CO, "phase cable out"),
                       "r": (CO, "phase cable out (R)"), "name": "duct end"}]
                     + [{"via": tuple(map(float, v))}
                        for v in PHASE_FRONT_VIAS]
                     + [{"stop": (GL, "front lead"), "name": "gland"}],
                     tail, ph["od_mm"], PHASE_SOURCE, mirror=True,
                     fixed_length_mm=PHASE_FRONT_LEN)
    motor_lead_wires(r_, "duct end", "gland")
    # --- the LV loom: two routes, trees with their wire lists, through a
    # bulkhead connector in the firewall (fs_loom) ------------------------
    import fs_loom
    fs_loom.loom(D, g, info)
    clips(D, g)
    # the rear motor leads: the car's route from the P-clip on the rear
    # bay's third post (clips) to the gland, as the front ones
    P_, c_ = D._rear_lead_clip
    CP = f"P-clip {REAR_LEAD_CLIP_D:.0f} mm"
    # (the lead's body ends inside the clip's loop, whose liner grips it)
    rc = ph["od_mm"] / 2.0
    D.joint("clamp", (PHASE_PART, tuple(P_ - c_ * 3.0), "cylinder", rc,
                      None),
            (CP, tuple(P_ - c_ * 3.0), "cylinder", rc, None),
            "the rear phase cables in their P-clip on the rear bay's "
            "third post", mirror=True)
    # (the route from the loop's far end: the body is in the loop)
    Pe = P_ + c_ * 6.6
    for tag, o, z in (("", Pe, c_), (" (R)", mir(Pe), mir(c_))):
        D.frame(CP, f"rear lead out{tag}", o, z, ph["od_mm"] + 1.0,
                stub_mm=0.01)
    GR = gl_part["rear"]
    ger = np.asarray(gl_end["rear"], float)
    dgr = unit(D._motor_ports["rear"]["gland"][1])
    D.frame(GR, "rear lead", ger, dgr, ph["od_mm"] + 1.0, stub_mm=0.01)
    r_ = D.app_route(PHASE_REAR, "cable", None,
                     [{"stop": (CP, "rear lead out"),
                       "r": (CP, "rear lead out (R)"), "name": "clip"},
                      {"stop": (GR, "rear lead"), "name": "gland"}],
                     [tuple(Pe), tuple(ger)], ph["od_mm"], PHASE_SOURCE,
                     mirror=True, fixed_length_mm=PHASE_REAR_LEN)
    motor_lead_wires(r_, "clip", "gland")
    return {}


# the phase cables (fs_systems_calc.CABLE['hv_phase'])
PHASE_PART = "Phase cables (LAPP OLFLEX HV EV T6, orange)"
PHASE_SOURCE = bought("LAPP", "OLFLEX HV EV T6 FHLR2GCB2G 1x4 mm2 "
                      "(550000000806), screened, orange: three a motor, "
                      "laid as a trefoil", None,
                      "https://lappmobility.lappgroup.com/",
                      "OD 5.4 +-0.4, 85 kg/km, 4 x OD fixed (LAPP's data "
                      "sheet)")
PHASE_TYPE = "fs_hv_phase_trefoil_3x4"
# the front ones from the conduit's end to the gland: the car's route
PHASE_FRONT = "Phase cables front (motor lead)"
PHASE_FRONT_OUT = (8.0, 215.0, 180.0)       # where the lead leaves
#                                              the duct's fixed run (the
#                                              duct goes on 10 mm into its
#                                              footwell cover)
# (the duct's end ahead of the footwell's third diagonal, inboard of it
# and low under the upper wishbone's front pivot tab: on the frame the
# dynamics round settled, that diagonal ran through the cover's rear end
# and touched the duct)
# (its last leg forward and outboard, the lead leaving it along
# DUCT_OUT_DIR)
DUCT_OUT_DIR = unit((-0.83, 0.55, 0.0))
DUCT_END = (12.0, 212.0, 180.0)
DUCT_TURN = (30.0, 199.0, 180.0)
# The points it is laid through (vias): out of the duct forward and
# outboard through the cover's open side behind the footwell's second post,
# aft, and down behind the pushrod to the gland (laid free, its slack
# crossed the pushrod, which runs down across its line to the lower
# wishbone)
# (with the gland's elbow forward, PHASE_FRONT_VIAS is one point: out of
# the footwell cover's open side, outboard of its wall, the lead's loop
# forward of the upper wishbone's front tab, round to the gland. Laid
# through the old two points it bent on 12-22 mm)
PHASE_FRONT_VIAS = [(-36.5, 260.0, 181.0)]
# the front gland's elbow (along the port, then out) and where its outlet
# points: forward, GL_CLOCK_DEG (0) down from it in its port. Turned 40
# deg down the lead passed over the lock (its shortest run 229.5-298 mm,
# its tightest bend 46.4 mm, 15 mm off the brake hose), but its dome stood
# in the pushrod at static (97.8 mm3; forward it is 4.5 mm off it); turned
# up, the upper wishbone was in the way (README "The harness")
GL_ELBOW = (18.0, 13.0)
GL_CLOCK_DEG = 0.0
GL_OUT = np.array([-math.cos(math.radians(GL_CLOCK_DEG)), 0.0,
                   -math.sin(math.radians(GL_CLOCK_DEG))])
# (the generator's copy of its path, for the side panel's opening and EV
# 4.4.3's length: both read it from `points`)
PHASE_FRONT_LAY = list(PHASE_FRONT_VIAS)
# the rear ones from the P-clip where they leave the rear bay's side to
# the gland: the car's route
PHASE_REAR = "Phase cables rear (motor lead)"
# the clip: on the bay's third post's outboard face (x 1430.1, |y| 295.1,
# 16 mm), the loop's centre 18.2 mm out from the post's axis (its radius,
# the weld's 0.08, the 3 mm tab and the clip's own 7.0) and 20 mm aft of it
# (a hole nearer its line than 13.1 mm puts the nut in the tube), the lead
# through it aft. Over the travel the shortest run from its centre to the
# gland is 167-182 mm and the free run keeps its bend cut to 186-195; held
# outboard through a clip on the post's aft face it ran straight at the
# gland and folded at any length from 205 (its shortest 189-201)
REAR_LEAD_CLIP = ((1450.0, 313.3, 118.0), (1.0, 0.0, 0.0))
# the clip's size: its liner's bore on the trefoil's 11.6 (the clip() loop
# is 0.6 over its size), so the clip grips the lead it holds
REAR_LEAD_CLIP_D = 10.4
# its cut length, from the clip's far end: over the shortest run keeping
# its bend over the travel (routes_over_motion: 181.7 mm from the clip's
# centre, ~175 from its end) by 2 % and more
PHASE_REAR_LEN = 184.0
# its cut length: over the travel and the lock (routes_over_motion) the
# shortest run keeping its 43 mm bend was 299-307.6 mm with the gland's
# elbow forward: cut to 2 % over that. (Straight out of the rear cover it
# folded on 30.8 at any length from 250.) At the round-24 lock (29.5 /
# 23.0 deg) the shortest run is 315.3-326 mm, 12 mm past it at the lock;
# cut to 334 it folds on 37 mm straight ahead (its slack), and cut to 333
# its static loop ran through the footwell cover's wall: it wants a new
# path, not a length (README "The harness")
PHASE_FRONT_LEN = 314.0


# A motor lead outside the frame is one bundle: its three cores and the
# pair of EV 4.4.3's interlock along the TS wiring (FLRY-B 0.5, the SDC
# through a DT 2-way bridged at the gland end), in an expandable braid.
# Laid as a route of its own beside the lead, the pair crossed it and left
# its path (round 23); as wires of the lead's route it lies in the lead
# and is cut to its length. (The pair opening first when the lead is torn
# off is its connector's: not modelled.)
LEAD_CORE = "lapp_hv_ev_t6_1x4"
LEAD_SLEEVE = "hv_lead_braid"
LEAD_INTERLOCK = "flry_b_0_5"


def motor_lead_types(D, ph):
    """The motor leads' wire and sleeve types (add_route_type)."""
    D.route_type(name=LEAD_CORE, kind="wire", od_mm=5.4, gauge_mm2=4.0,
                 kg_per_m=0.085, min_bend_radius_mm=ph["bend_moving_mm"],
                 colour="#e8761b",
                 source="LAPP OLFLEX HV EV T6 FHLR2GCB2G 1x4 (550000000806): "
                 "OD 5.4 mm, 85 kg/km (LAPP's data sheet); its bend 8 x its "
                 "OD where it moves (Coroplast's FHLR2GCB2G sheets' unfixed "
                 "laying)")
    D.route_type(name=LEAD_SLEEVE, kind="sleeve", wall_mm=0.5,
                 min_bend_ratio=3.0, od_mm=12.0, kg_per_m=0.012,
                 colour="#e8761b",      # (TS wiring is orange: EV 4.5.8)
                 source="expandable PET braid over the lead (ESTIMATED: "
                 "a 0.5 mm wall and 12 g/m at 12 mm; a braid does not "
                 "stiffen the bundle, its 3 x is under the cores' own "
                 "43.2 mm)")


def motor_lead_wires(r, a, b):
    """A motor lead's wires: U, V, W and the interlock pair, end to end."""
    r["wires"] = [{"name": f"phase {p}", "from": a, "to": b,
                   "type": LEAD_CORE, "colour": "or"} for p in "UVW"] + [
        # (the shutdown circuit's violet, as the loom's: fs_loom.COLOUR)
        {"name": f"interlock {k}", "from": a, "to": b,
         "type": LEAD_INTERLOCK, "colour": c}
        for k, c in ((1, "vi/rs"), (2, "vi/ge"))]
    r["sleeve"] = LEAD_SLEEVE
    r["fill"] = 0.75
    r["type"] = None


def on_route(pts, x):
    """The point of a polyline at x (its first crossing)."""
    pts = np.asarray(pts, float)
    for a, b in zip(pts, pts[1:]):
        if (a[0] - x) * (b[0] - x) <= 0 and a[0] != b[0]:
            return a + (x - a[0]) / (b[0] - a[0]) * (b - a), unit(b - a)
    raise SystemExit(f"no point at x {x}")


def clips(D, g):
    """P-clips along the long runs, about 200-250 mm apart where a tube is
    near (EV 4.5.8: the HV ones also hold at their ends, in glands)."""
    R = {r["name"]: r for r in D.routes}
    rows = []
    # (route, member, at x, mirrored, diameter, the tab's normal (None:
    # from the tube toward the cable), the ear's side); the hoses' clips
    # are the app's, placed on the built car (fs_clips.place_routes)
    for rn, mname, xs, mirror, d, nz, side in (
            ("TS duct front L", "SIS upper L", (600.0, 520.0), True,
             40.0, None, 1.0),
            # (at 1262 its screw met an undertray tab under the rail, at
            # 1300 its tab the rear floor's front diagonal; at 1275 its
            # nut's corner was 0.3 mm3 into the hose clip's tab at 1290)
            ("phase cable rear L", "Rear lower rail L", (1272.0,), True,
             12.0, None, 1.0)):
        r = R[rn]
        for x in xs:
            P, cdir = on_route(r["points"], x)
            m = member(g, mname)
            Q, ax = closest_on(m, P)
            n = perp(P - Q, ax) if nz is None else np.asarray(nz, float)
            hands = [(P, n, cdir, mname, side)]
            if mirror:
                hands.append((mir(P), mir(n), mir(cdir),
                              mname[:-1] + ("R" if mname.endswith("L")
                                            else "L"),
                              side if nz is None else -side))
            for PP, nn, cc, mm, sd in hands:
                h = clip(D, g, mm, PP, d, nn, cc, side=sd,
                         name=f"clip tab {rn} x {x:.0f} {mm[-1]}")
                rows.append({"route": rn, "member": mm,
                             "at": [round(float(v), 1) for v in PP]})
    # the rear motor lead where it leaves the rear bay's side: a tab on the
    # third post's outboard face, the clip's ear on it, its hole under the
    # loop, the lead through the loop aft (REAR_LEAD_CLIP)
    P, c = D._rear_lead_clip
    mname = "Rear bay post 3 L"
    n = np.array([0.0, 1.0, 0.0])
    for PP, nn, cc, mm, sd in ((P, n, c, mname, 1.0),
                               (mir(P), mir(n), mir(c), mname[:-1] + "R",
                                -1.0)):
        clip(D, g, mm, PP, REAR_LEAD_CLIP_D, nn, cc, side=sd,
             name=f"clip tab rear motor lead {mm[-1]}")
        rows.append({"route": PHASE_REAR, "member": mm,
                     "at": [round(float(v), 1) for v in PP]})
    D._clips = rows


def on_former(pts, R, step_deg=5.0):
    """A run's axis as it is bent: its polyline with an arc of radius R at
    each corner (as a Pipe's bent path lays it), the arc in chords."""
    pts = np.asarray(pts, float)
    out = [pts[0]]
    for a, b, c in zip(pts, pts[1:], pts[2:]):
        u, v = unit(b - a), unit(c - b)
        th = math.acos(max(-1.0, min(1.0, float(u @ v))))
        if th < 1e-3 or not R:
            out.append(b)
            continue
        n = unit(v - u * float(u @ v))
        s = b - u * R * math.tan(th / 2.0)
        for q in np.linspace(0.0, th, 2 + int(math.degrees(th) / step_deg)):
            out.append(s + R * (math.sin(q) * u + (1.0 - math.cos(q)) * n))
    out.append(pts[-1])
    return np.array(out)


FW_WEB = 5.0     # mm: the firewall left between two of the routes' holes


def firewall_crossings(D, x_fw=1174.0):
    """Where each route crosses the main firewall's plane: a grommeted hole
    6 mm over its diameter (T 4.8.5), both hands for a mirrored route. An
    HV run crosses on its bend where a corner is near: read on its former,
    not on its polyline's corners. Two holes nearer than FW_WEB each give
    up half of what is missing of their room for the grommet."""
    out = []
    for r in D.routes:
        for pts in r.get("polylines") or [r["points"]]:  # a tree's runs
            pts = on_former(pts, r["bend_r"]) if r["kind"] == "hv" \
                else np.asarray(pts, float)
            for a, b in zip(pts, pts[1:]):
                if (a[0] - x_fw) * (b[0] - x_fw) < 0:
                    t = (x_fw - a[0]) / (b[0] - a[0])
                    q = a + t * (b - a)
                    for s in ((1.0, -1.0) if r["mirror"] else (1.0,)):
                        if abs(q[1]) < 290.0:     # inside the firewall's sides
                            # a route crossing at an angle cuts an ellipse:
                            # the hole takes its long axis
                            c_ = abs(float(unit(b - a)[0]))
                            out.append((x_fw, float(q[1] * s), float(q[2]),
                                        round(r["od"] / max(c_, 0.3) + 16.0,
                                              1), r["name"]))
    for i, a in enumerate(out):
        for j in range(i):
            b = out[j]
            short = FW_WEB + (a[3] + b[3]) / 2.0 - \
                math.hypot(a[1] - b[1], a[2] - b[2])
            if short > 0.0:
                a, out[j] = (h[:3] + (round(h[3] - short, 1),) + h[4:]
                             for h in (a, b))
                out[i] = a
    return out


def _approach(f, d):
    """The point 5 mm past a barb's tip (root, tip), out along d."""
    return tuple(np.asarray(f[1], float) + unit(d) * 5.0)


def plumbing(D, g):
    """The coolant hoses of one circuit (left; the right mirrored), each
    from a barb to a barb, clamped at both ends: radiator -> pump ->
    inverter -> tee -> each motor's jacket -> the return Y -> radiator;
    the header tank into the radiator's outlet tank, its overflow to the
    catch can."""
    c = D._cool
    e = D._enc
    yo = e["yo"]
    R = "Radiator"
    P = "Coolant pump (Davies Craig EBP40 24 V)"
    BU = "Coolant bulkhead union (3/4 in)"
    TE = "Coolant tee (3/4 in to 2 x 3/8 in)"
    YR = "Coolant return Y (2 x 3/8 in to 1/2 in)"
    # (one part per motor, on its motor: each moves with its corner)
    MFX = {ax: motor_part("Motor coolant fittings (3/8 in x G 1/8)", ax)
           for ax in ("front", "rear")}
    ZU = (90.0, 130.0)                 # the bulkhead unions: out, in
    XU = 772.0                         # its tail's hex (25 AF) clear of
    #                                    the TS bay's front plate, its
    #                                    inner end of the cold plate
    # --- the unions through the enclosure's left wall ---------------------
    D.part(BU, "aluminum_6061_t6", bought(
        "Goodridge", "3/4 in hose to G 1/4 bulkhead union with its jam "
        "nuts", 60.0, None, "the body through a 16 mm hole, a jam nut "
        "inside, the hose tail's hex outside; ESTIMATED", verified=False),
        mirror=True, mass_g=60.0)
    wt = ENC["wall"]
    un = {}
    for z in ZU:
        D.body(BU, SH.rev(f"body z {z:.0f}", (XU, yo - wt - 4.0 - 10.0, z),
                          (0, 1, 0), [(0.0, 0.0), (6.5, 0.0), (6.5, 10.0),
                                      (8.0, 10.0), (8.0, wt + 14.0),
                                      (0.0, wt + 14.0)], look=SH.ANOD_BLUE))
        D.body(BU, {"k": "plate", "name": f"jam nut z {z:.0f}",
                    "o": [XU, yo - wt - 4.0, z], "u": [1.0, 0.0, 0.0],
                    "n": [0.0, 1.0, 0.0], "poly": SH.hexagon(19.0),
                    "t": 4.0, "holes": [(0.0, 0.0, 16.0)], "loops": [],
                    "look": SH.ANOD_BLUE})
        un[z] = fitting(D, BU, f"tail z {z:.0f}", (XU, yo, z), (0, 1, 0),
                        "3/4", look=SH.ANOD_BLUE)
        D._enc_wall_holes["left"].append((XU, z, 16.0))
        D._enc_wall_holes["right"].append((XU, z, 16.0))
        D.joint("clamp", (BU, (XU, yo - wt / 2, z), "cylinder", 8.0, None),
                ("Inverter enclosure", (XU, yo - wt / 2, z), "cylinder", 8.0,
                 None), "the union's jam nut on the enclosure's wall",
                mirror=True)
    # inside: rigid pipes from the unions to the cold plate's ports (G1/4
    # on the plate's front face, ASSUMED at y 120 and 159.5, z 85-90)
    PP = "Cold plate pipes (inside the enclosure)"
    D.part(PP, "aluminum_6061_t6", made("tube", "6061 tube 10 x 1, bent "
           "and brazed to G1/4 fittings"), mirror=True)
    y_in = yo - wt - 4.0 - 10.0
    if inv_step_available():
        # to the kit's own G 1/4 ports (AMK's STEP: its plate's front end,
        # y 159.5 and 39.5, at the plate's mid-height): the lower union's
        # to the near one, down 6 mm into it; the upper union's down
        # under the front phase cable's run (fs_systems.cooling's front
        # leads leave the kit's I1 studs into this gap) and across to the
        # far one
        (p_n, p_f) = sorted((inv_car(q) for q in INV_STEP["ports"]),
                            key=lambda q: -q[1])
        # (its run 1.5 mm aft of the unions' line: the front plate's
        # screws' tips stand 4.5 into the gap at z 110)
        xa_ = XU + 1.5
        pipes = ([(XU, y_in, ZU[1]), (XU, y_in - 8.5, ZU[1]),
                  (xa_, y_in - 18.5, 110.0), (xa_, p_f[1], 110.0),
                  (xa_, p_f[1], p_f[2]), (INV_X[0], p_f[1], p_f[2])],
                 [(XU, y_in, ZU[0]), (XU, p_n[1] + 6.5, ZU[0]),
                  (XU, p_n[1], p_n[2]), (INV_X[0], p_n[1], p_n[2])])
    else:
        pipes = ([(XU, y_in, ZU[1]), (XU, 120.0, ZU[1]), (XU, 120.0, 85.0),
                  (INV_X[0], 120.0, 85.0)],
                 [(XU, y_in, ZU[0]), (XU, 159.5, ZU[0]),
                  (INV_X[0], 159.5, ZU[0])])
    for k, pts in enumerate(pipes):
        D.body(PP, {"k": "pipe", "name": f"pipe {k}", "pts": pts,
                    "od": 10.0, "wall": 1.0, "rb": 6.0})  # >= its 5 mm radius (the app refuses tighter)
        if inv_step_available():
            # its brazed G 1/4 male end in the plate's port (AMK's bore,
            # dia 11.44 at the thread's root, 18 deep): 8 mm of it in
            pe = np.asarray(pts[-1], float)
            D.body(PP, cyl(f"pipe {k} G1/4 end", pe, pe + np.array(
                [8.0, 0.0, 0.0]), INV_STEP["port_r"], INV_STEP["port_r"]
                - 1.5))
            q = tuple(pe + np.array([4.0, 0.0, 0.0]))
            D.joint("clamp", (PP, q, "cylinder", INV_STEP["port_r"], None),
                    ("AMK 2WD inverter", q, "cylinder", INV_STEP["port_r"],
                     None), "a cold plate pipe in its G1/4 port",
                    mirror=True)
        else:
            D.joint("clamp", (PP, pts[-1], "plane", None, None),
                    ("AMK 2WD inverter", pts[-1], "plane", None,
                     (-1, 0, 0)), "a cold plate pipe in its G1/4 port",
                    mirror=True)
        D.joint("clamp", (PP, pts[0], "plane", None, None),
                (BU, pts[0], "plane", None, None),
                "a cold plate pipe in its union's compression end",
                mirror=True)
    # --- the tee and the return Y ------------------------------------------
    D.part(TE, "aluminum_6061_t6", bought(
        "Goodridge", "3/4 in to 2 x 3/8 in barbed tee (6061, anodised)",
        45.0, None, "a 28 mm body with its three tails; ESTIMATED",
        verified=False), mirror=True, mass_g=45.0)
    tee = np.array([880.0, 330.0, 90.0])
    D.body(TE, SH.rev("body", tee - np.array([16.0, 0, 0]), (1, 0, 0),
                      [(0.0, 0.0), (14.0, 0.0, 2.0), (14.0, 32.0, 2.0),
                       (0.0, 32.0)], look=SH.ANOD_BLUE))
    t_in = fitting(D, TE, "inlet", tee - np.array([16.0, 0, 0]),
                   (-1, 0, 0), "3/4", look=SH.ANOD_BLUE, spigot=True)
    t_r = fitting(D, TE, "to the rear", tee + np.array([16.0, 0, 0]),
                  (1, 0, 0), "3/8", look=SH.ANOD_BLUE, spigot=True)
    t_f = fitting(D, TE, "to the front", tee + np.array([0, 14.0, 0]),
                  (0, 1, 0), "3/8", look=SH.ANOD_BLUE, spigot=True)
    D.part(YR, "aluminum_6061_t6", bought(
        "Goodridge", "2 x 3/8 in to 1/2 in barbed Y (6061, anodised)", 35.0,
        None, "a 24 mm body with its three tails; ESTIMATED",
        verified=False), mirror=True, mass_g=35.0)
    # (level with the radiator's inlet tail and in line with it: the
    # return is one straight hose)
    yr = np.array([605.0, 430.0, 339.0])
    D.body(YR, SH.rev("body", yr - np.array([15.0, 0, 0]), (1, 0, 0),
                      [(0.0, 0.0), (12.0, 0.0, 2.0), (12.0, 30.0, 2.0),
                       (0.0, 30.0)], look=SH.ANOD_BLUE))
    y_out = fitting(D, YR, "to the radiator", yr - np.array([15.0, 0, 0]),
                    (-1, 0, 0), "1/2", look=SH.ANOD_BLUE, spigot=True)
    y_r = fitting(D, YR, "from the rear", yr + np.array([15.0, 0, 0]),
                  (1, 0, 0), "3/8", look=SH.ANOD_BLUE, spigot=True)
    y_f = fitting(D, YR, "from the front", yr - np.array([0, 0, 12.0]),
                  (0, 0, -1), "3/8", look=SH.ANOD_BLUE, spigot=True)
    # --- the motors' fittings in their end caps (corner_mounting) ----------
    # (the front motor's straight; the rear motor's 90 deg elbows: out of
    # the cap inboard the rear corner's pushrod, rocker and damper leave
    # no room to turn a hose on its 33 mm radius, so the supply's elbow
    # turns it forward and down under the upper wishbone, the return's
    # straight up through the wishbone's triangle)
    for ax in ("front", "rear"):
        D.part(MFX[ax], "aluminum_6061_t6", bought(
            "Goodridge", "3/8 in hose tail, G 1/8 male (6061, anodised): "
            "90 deg elbows, two a motor",
            2 * 15.0, None, "15 g each ESTIMATED", verified=False),
            mirror=True, mass_g=2 * 15.0, on_motor=ax)
    ELBOW = {"stem": 10.0, "r": 7.0, "od": 12.0}
    # (the supply's turned forward and a little down: forward and down at
    # 45 deg it ran onto the brake union's hose end in the cap's ear)
    # (the supply's turned down further, out from under the upper wishbone's
    # front leg, which comes down on the hose at full bump; the rear
    # return's turned aft, so its hose loops behind the upper wishbone's
    # rear leg and the tie rod and over the rocker, where turned up it ran
    # into both over the travel; the front motor's turned aft, the
    # supply's in the rear port low and the return's out of the front
    # port high over it and under the upper wishbone's front leg: straight
    # fittings pointing inboard made each hose turn back on itself, and
    # their slack lay in the damper)
    ELBOW_TO = {("rear", "front"): (-1.0, 0.0, -0.51),
                ("rear", "rear"): (0.956, 0.0, -0.292),
                ("front", "front"): (0.067, 0.0, 0.998),
                ("front", "rear"): (0.598, 0.0, 0.802)}
    mp = {ax: motor_ports(ax) for ax in ("front", "rear")}
    mfit = {}
    tails = {}
    for ax in ("front", "rear"):
        MF = MFX[ax]
        for k in ("front", "rear"):
            p, d_ = mp[ax][k]
            p, d_ = np.asarray(p, float), unit(d_)
            if (ax, k) in ELBOW_TO:
                e = np.asarray(ELBOW_TO[(ax, k)], float)
                e = unit(e - (e @ d_) * d_)
                cnr = p + d_ * (ELBOW["stem"] + ELBOW["r"])
                root = cnr + e * (ELBOW["r"] + 3.0)
                D.body(MF, SH.rev(f"{ax} motor {k} elbow hex", p, d_,
                                  [(0.0, 0.0), (7.0, 0.0), (7.0, 6.0),
                                   (0.0, 6.0)], look=SH.ANOD_BLUE))
                D.body(MF, {"k": "pipe", "name": f"{ax} motor {k} elbow",
                            "pts": [[float(v) for v in p + d_ * 5.0],
                                    [float(v) for v in cnr],
                                    [float(v) for v in root]],
                            "od": ELBOW["od"], "wall": 2.5, "rb": ELBOW["r"],
                            "look": SH.ANOD_BLUE})
                mfit[(ax, k)] = fitting(D, MF, f"{ax} motor {k} port", root,
                                        e, "3/8", look=SH.ANOD_BLUE)
                tails[(ax, k)] = (np.asarray(mfit[(ax, k)][0], float), e)
            else:
                mfit[(ax, k)] = fitting(D, MF, f"{ax} motor {k} port", p,
                                        d_, "3/8", look=SH.ANOD_BLUE)
                tails[(ax, k)] = (np.asarray(mfit[(ax, k)][0], float), d_)
            cap = {"ext": [f"susp_{ax}", f"motor end cap {ax[0].upper()}L"],
                   "ext_r": [f"susp_{ax}",
                             f"motor end cap {ax[0].upper()}R"]}
            D.joint("clamp", (MF, tuple(p), "plane", None, tuple(-d_)),
                    (cap, tuple(p), "plane", None, tuple(d_)),
                    f"the {ax} motor's {k} coolant fitting in its end cap",
                    mirror=True)
    D._motor_ports = mp
    D._motor_tails = tails
    dm = {key: v[1] for key, v in tails.items()}
    H34, H12, H38, H14 = "3/4", "1/2", "3/8", "1/4"
    J = {}
    # the short runs between parts fixed to the car are moulded hoses
    # (moulded_type): a straight 3/4 in hose bends no tighter than 77 mm,
    # and none of these has the room
    M34 = moulded_type(D, H34)
    # radiator -> pump -> the enclosure's upper union
    # (straight out of the radiator past the fan shroud's edge first: the
    # radiator end's stub 45 mm, then one S into the pump)
    hose(D, "hose radiator to pump", H34, c["rad_out"], (1, 0, 0),
         c["pump_in"], (-1, 0, 0), [], lead=(48.0, 8.0), stub_a=45.0,
         clamp_up=(0, -1, 0), rtype=M34,
         joint_a=(R, c["rad_out"][0]),
         joint_b=(P, c["pump_in"][0]))
    po = c["pump_out"]
    # (up out of the pump, back, and down under the SIS rear diagonal
    # into the enclosure's upper union)
    hose(D, "hose pump to inverter", H34, po, (0, 0, 1), un[ZU[1]],
         # (its second via up and outboard of the lower hose's: at (790,
         # 312, 135) the two ran 3.6 mm apart past where they share a stop,
         # and the lower one has the enclosure's tab under it; here 7.2)
         (0, 1, 0), [(705.0, 326.7, 200.0), (790.0, 320.0, 145.0)],
         rtype=M34,
         joint_a=(P, po[0]), joint_b=(BU, un[ZU[1]][0]))
    # the lower union -> the tee (its via 9 mm aft of the union: at 7 the
    # moulded bend passed the TS bay front plate's edge 2.33 mm off, under
    # the 2.5 it keeps; at 9 2.76, bending on 30 mm)
    hose(D, "hose inverter to tee", H34, un[ZU[0]], (0, 1, 0), t_in,
         (-1, 0, 0), [(XU + 9.0, 290.0, ZU[0])], rtype=M34,
         joint_a=(BU, un[ZU[0]][0]),
         joint_b=(TE, t_in[0]))
    # the tee -> each motor: at the rear the supply into the end cap's
    # front port, the return out of its rear one; at the front the other
    # way round. Both front hoses come from behind, the supply low and the
    # return high: with the ports either side of the axis (20 / 160 deg,
    # corner_mounting.PORT_ANG) the low hose takes the rear port and the
    # high one passes over it to the front port (the supply into the front
    # port crossed the return out of the rear one).
    FS_PORT = {"supply": "rear", "return": "front"}
    pf_s = mfit[("front", FS_PORT["supply"])]
    pf_r = mfit[("front", FS_PORT["return"])]
    pr_s = mfit[("rear", "front")]
    pr_r = mfit[("rear", "rear")]
    ys = 454.05                     # along the shroud's outboard wall
    # the rear hoses' last clips: on the rear bay's lower rail (the supply,
    # low, out of the sidepod's rear port) and its upper rail (the return,
    # high, into the sidepod toward the Y): each where its hose runs along
    # the tube, behind the first post (on the bay widened to 290 the clips
    # on its first diagonal, at fixed points, stood in that post)
    p1 = member(g, "Rear bay post @1213 L")
    x_p1 = p1["points"][0][0] + p1["od"] / 2.0
    rl = member(g, "Rear lower rail L")

    def beside(tube, near, out, off, aim):
        """A clip's site beside a tube: its post from the tube's axis at the
        point nearest `near`, square to it toward `out`, `off` mm to the
        hose's centre; the hose along `aim` as far as it lies square to the
        post. Returns the place and the hose's direction."""
        q, ax_ = closest_on(tube, near)
        n_, ax_ = np.asarray(out, float), unit(ax_)
        n_ = unit(n_ - (n_ @ ax_) * ax_)
        z_ = np.asarray(aim, float)
        z_ = unit(z_ - (z_ @ n_) * n_)
        return (tuple(float(v) for v in np.asarray(q, float) + off * n_),
                tuple(float(v) for v in z_))
    # (the supply's hose turned outboard at its clip, toward the cap and
    # below the brake hose: found with the app's route_report over the
    # travel, 13 mm off the upper wishbone at the nearest)
    P_TO, D_TO = beside(rl, (x_p1 + 59.0, 300.0, 55.0), (0.0, 0.73, 0.68),
                        68.7, (0.962, 0.177, -0.209))
    # the return's one, on the harness strut ahead of its rear joint
    # (fs_lugs), up and outboard of it: from there the run goes over the
    # rocker to the tail's clip on the rear upper rail (RETURN_TAIL_CLIP).
    # (Not on the brace: there the clip stood 16 mm outside the RPE,
    # T 3.8.7)
    P_FROM2, D_FROM2 = beside(member(g, RETURN_CLIP[0]), *RETURN_CLIP[1:])
    # and a second on its tail, on the rear upper rail under the drop
    # link: the tail's lay is the clip's, not the run's (RETURN_TAIL_CLIP)
    P_FROM3, D_FROM3 = beside(member(g, RETURN_TAIL_CLIP[0]),
                              *RETURN_TAIL_CLIP[1:])
    # the front return's on the front hoop's leg, high: with its elbow up,
    # the tail hangs from there over the upper wishbone to the cap, and the
    # steering swings the fitting under it rather than along it (clipped to
    # the shroud 400 mm behind, the fitting moved 60 mm along the tail, whose
    # slack folded on 11 mm and lay in the wishbone at one lock). Its post
    # stands on the leg's straight, under the hoop's bend
    P_FH, D_FH = beside(member(g, "Front hoop"), (161.0, 248.0, 441.0),
                        (0.464, 0.886, 0.0), 109.7, (-0.464, 0.276, 0.842))
    # and the front supply's on the same leg under it, outboard and behind:
    # its elbow up and aft, the tail over the upper wishbone's rear leg,
    # and clear of the return's post
    # (low round the pushrod's foot, at one lock it lay 2.7 mm in it)
    P_FS, D_FS = beside(member(g, "Front hoop"), (161.0, 247.5, 407.7),
                        (0.492, 0.870, 0.0), 72.0, (-0.704, 0.421, 0.573))
    # (each clip's ear aft and up, off the other's hose)
    EAR_TO = {P_FH: (0.8, -0.4, 0.5), P_FS: (0.5, -0.3, 0.8),
              P_FROM2: (0.0, -0.8, 0.6), P_FROM3: RETURN_TAIL_EAR}
    # both posts leave the hoop behind the footwell's side panel: an
    # opening round each (write_bodywork_snapshot)
    D._clip_post_passes = [
        {"name": f"front coolant hose clip post ({w_})",
         "points": [list(closest_on(member(g, "Front hoop"), P_)[0]), P_],
         "r": CLIP_POST_R, "mirror": True}
        for w_, P_ in (("supply", P_FS), ("return", P_FH))]
    # Each motor's hoses: few points, each a place the hose must pass
    # (a point on a straight between two of them is no bend), and its
    # P-clips: two on the fan shroud's outboard wall and one on the front
    # hoop's leg at the front (the supply low, the return high), on the
    # rear bay's rails at the rear. The one nearest the motor is the last
    # fixed point, from which the hose follows the upright (stage_systems'
    # checks over the travel and the lock); its direction is the way the
    # hose leaves it toward the motor.
    # (the second clip 15 mm clear of the shroud's rear plate: at 505 its
    # screw's nut sat in the plate)
    SC = {"hose to the front motor": [(1, (495.0, ys, 190.0), (-1, 0, 0)),
                                      (1, (472.0, ys, 190.0), (-1, 0, 0)),
                                      (2, P_FS, D_FS)],
          "hose from the front motor": [(0, P_FH, D_FH),
                                        (1, (472.0, ys, 245.0), (1, 0, 0)),
                                        (1, (495.0, ys, 245.0), (1, 0, 0))],
          # (the rear ones along the diagonal they are clipped to: a
          # clip's ear stands out square to its hose, so a hose across the
          # tube put the ear's screw in it)
          "hose to the rear motor": [(1, P_TO, D_TO)],
          "hose from the rear motor": [
              (0, P_FROM3, D_FROM3), (0, P_FROM2, D_FROM2)]}
    D._hose_clips = SC

    def ca(rn):
        return [(k, P) for k, P, _ in SC[rn]]
    hose(D, "hose to the front motor", H38, t_f, (0, 1, 0), pf_s,
         dm[("front", FS_PORT["supply"])],
         # (and straight on past the shroud's front edge, under the return)
         [(800.0, 435.0, 125.0), (376.0, 457.0, 213.0)],
         joint_a=(TE, t_f[0]), joint_b=(MFX["front"], pf_s[0]),
         clips_at=ca("hose to the front motor"))
    # (out through the sidepod's rear port, low: its port is y 328-380)
    hose(D, "hose to the rear motor", H38, t_r, (1, 0, 0), pr_s,
         dm[("rear", "front")], [(1137.0, 350.0, 105.0)],
         joint_a=(TE, t_r[0]), joint_b=(MFX["rear"], pr_s[0]),
         clips_at=ca("hose to the rear motor"))
    # each motor -> the return Y
    hose(D, "hose from the front motor", H38, pf_r,
         dm[("front", FS_PORT["return"])],
         y_f, (0, 0, -1), [(376.0, 452.0, 280.0)],
         joint_a=(MFX["front"], pf_r[0]), joint_b=(YR, y_f[0]),
         clips_at=ca("hose from the front motor"))
    hose(D, "hose from the rear motor", H38, pr_r, dm[("rear", "rear")],
         y_r, (1, 0, 0), RETURN_DOWN + [
             (1210.0, 412.0, 265.0), (1137.0, 362.0, 240.0),
             (1060.0, 330.0, 200.0), (900.0, 328.0, 190.0)],
         joint_a=(MFX["rear"], pr_r[0]), joint_b=(YR, y_r[0]),
         clips_at=ca("hose from the rear motor"))
    # the Y -> the radiator's top tank: in line, straight
    ri = c["rad_in"]
    hose(D, "hose return to radiator", H12, y_out, (-1, 0, 0), ri,
         (1, 0, 0), [], joint_a=(YR, y_out[0]), joint_b=(R, ri[0]))
    # the header tank -> the radiator's outlet tank; its overflow -> the
    # catch can
    ho, hv = c["header_out"], c["header_vent"]
    rh = c["rad_header"]
    hose(D, "header to radiator", H14, ho, (0, 0, -1), rh, (1, 0, 0),
         # (its first via under the hose to the front motor, which passes
         # over it at z 143 there: at (700, 430, 140) the two ran 3 mm
         # apart)
         [(700.0, 418.0, 112.0), (560.0, 438.0, 100.0)],
         joint_a=("Header tank (0.2 L)", ho[0]), joint_b=(R, rh[0]))
    cin = c["can_in"]
    hose(D, "header overflow to catch can", H14, hv, (1, 0, 0), cin,
         (-1, 0, 0), [], lead=8.0,
         joint_a=("Header tank (0.2 L)", hv[0]),
         joint_b=("Coolant catch can (OBP 0.5 L)", cin[0]))
    # each motor hose's clips where SC puts them, the app's (fs_clips:
    # clip_route at these sites on the shroud's outboard wall, the rear
    # bay's rails); the one nearest the motor is the hose's last fixed
    # point, its tail cut to a length from there (motor_hose_tails)
    so = D._shroud_out
    D._hose_anchor = {}
    for rn, cl in SC.items():
        Pc, cd = min(((np.asarray(P, float), unit(c_)) for _, P, c_ in cl),
                     key=lambda q: abs(q[0][0] - (
                         0.0 if "front" in rn else 1600.0)))
        D._hose_anchor[rn] = (Pc, cd)
        r = [x for x in D.routes if x["name"] == rn][0]
        # (on the shroud's wall, or beside a tube of the frame)
        r["clip_sites"] = [{"at": [float(v) for v in P],
                            "dir": [float(v) for v in unit(c_)],
                            "on": "shroud" if P[1] == ys else "tube",
                            **({"ear": EAR_TO[P]} if P in EAR_TO else {})}
                           for _, P, c_ in cl]
    D.body("Radiator fan shroud", plate(
        "side out", (so["x"][0], so["y"], so["z"][0]), (1, 0, 0), (0, 0, 1),
        rect(0, so["x"][1] - so["x"][0], 0, so["z"][1] - so["z"][0]), 2.0,
        [(x - so["x"][0], z - so["z"][0], HOLE["M5"])
         for x, z in so["holes"]]))
    # the set of clamps, held on a hose they close (the hose is the car's
    # route: its part, placed in the car itself). The set stands still in
    # the car, so it is held where the hose does too: the clamp on the
    # tee's tail, on the run, not the motor's end of the tail, which moves
    # with the upright and is solved again at every pose
    cc = (np.asarray(t_f[0]) + np.asarray(t_f[1])) / 2.0
    q = cc + SH.any_perp((0.0, 1.0, 0.0)) * (HOSE[H38]["od"] / 2.0 + 0.02)
    D.joint("clamp", ("Hose clamps (worm drive)", tuple(q), "cylinder",
                      HOSE[H38]["od"] / 2.0 + 0.05, None),
            ({"ext": ["hose to the front motor"],
              "ext_r": ["hose to the front motor (R)"]}, tuple(q),
             "cylinder", HOSE[H38]["od"] / 2.0, None),
            "the clamps tight on their hoses", mirror=True,
            # (the set's clamp at the motor touches the hose's tail too,
            # which moves with the upright: the hose is solved again at
            # every pose, its faces numbered again past its start, and a
            # mate there finds no face; the hose's first face is the tee's)
            only_face="2/face0")
    # the sidepod's rear cap is crossed by the rear hoses: a port in it
    # (up to z 330: the header's overflow crosses it on its way down to
    # the catch can)
    D._sidepod_rear_port = {"y": (328.0, 380.0), "z": (86.0, 330.0),
                            "r": 12.0}


# the rear return's clip: the tube, the point on it it is nearest, which way
# its post stands, how far off the axis, the hose's way there
# the rear return's first point ahead of its clip, low enough that the run
# from the clip, over the rear upper rail and outboard, keeps under
# T 2.1.3c's zone over the rear tyre (y 339.5 at z 411.5): at (1300, 415,
# 360) 2.5 cm3 of it was in the zone, and at (1320, 398, 340) 14.5 mm3 once
# the harness strut's node moved 30 mm outboard (the clip on it with it, 9
# mm at x 1466); at y 394 the run touches the zone, at 393 it clears it.
# The tail from the clip lies free, and its lay flips with the run: from y
# 390 and lower, or the point lowered to z 325-334, it lay 10 mm into the
# rear ARB's drop link at full bump (8.5 mm off it at 393-398, z 340).
# Thin both ways: a second clip on the tail would hold it
RETURN_DOWN = [(1320.0, 393.0, 340.0)]
RETURN_CLIP = ("Harness strut L", (1466.0, 237.0, 390.0), (0.0, 0.6, 0.8),
               72.0, (0.96, 0.09, -0.08))
# The tail's own clip, on the rear upper rail's upper outboard flank 65
# mm ahead of its joint with the main hoop brace, a short post under the
# rear ARB's drop link (y 333, z 368): the tail comes up to it from the
# cap's rear port outboard of the rail and under the link, and the run
# leaves it forward, up and inboard over the rail, square to its post,
# and over the rocker to the strut's clip. The tail lies free from here,
# not from the strut's clip 180 mm ahead, so its lay no longer turns with
# the run's point ahead of that clip (one clip left the tail's start free
# to follow the run: RETURN_DOWN's note). Not on the brace, where the clip
# stood 46 mm outside the RPE (T 3.8.7) and the tail hung over the drop
# link into T 2.1.3c's zone over the rear tire (216 mm3) and 4.7 mm into
# the link at full droop. Not under the rocker's and the upper
# wishbone's tabs: the run along the rear bay at z 285-310 had 2-3.6 mm
# to the rocker's tab or the wishbone's rear tab, which leave no way
# between them. Nor beside the rail under the link, where a clip's post
# square to the rail turns the run up outboard toward the link (3 mm off
# it) or found no place for a clip, and the tail rising from it folded
# at full bump: the app's route_report over the rear heave, against the
# whole rear suspension
RETURN_TAIL_CLIP = ("Rear upper rail L", (1650.0, 314.0, 356.0),
                    (0.0, 0.735, 0.677), 31.0, (0.75, 0.42, -0.51))
# its ear up and inboard, toward the open bay over the rail
RETURN_TAIL_EAR = (0.66, -0.51, 0.55)
# each motor hose's tail, from its last clip on the car to its fitting
# on the end cap: the points it is laid through at static (from the clip
# toward the fitting), taut through them, so that its cut length (its run
# as built) reaches the fitting at every pose of the travel and the lock
# with 2 % to spare and keeps its 33 mm radius (stage_systems.
# routes_over_motion checks it, with the app's route_report over a motion
# study; the points found by a search with the app's solve). They go once
# the clip holds the run: each tail lies free from its clip to its fitting
# at its cut length
TAIL_VIAS = {"hose to the front motor": [],
             "hose from the front motor": [],
             "hose to the rear motor": [],
             # (from the tail's clip on the rail, RETURN_TAIL_CLIP, it lies
             # free: no point to lay it through)
             "hose from the rear motor": []}


# each motor tail cut to a length (fixed_length_mm): over its longest reach
# from the clip to the fitting over the travel and the lock by 3-6 %, the
# slack that keeps its 33 mm radius at the poses where the two are nearest
TAIL_LEN = {"hose to the front motor": 338.5,
            "hose from the front motor": 514.0,
            "hose to the rear motor": 245.0,
            # (from the tail's clip on the rail: its shortest run 261.5 at
            # full droop; cut 268 or 274 it kept 10.1 / 9.9 mm off the
            # rear suspension over the travel (the drop link); with the
            # clip turned further up the tail folded at full bump: the
            # app's route_report over the rear heave, against the whole
            # rear suspension)
            "hose from the rear motor": 274.0}
# what the app's solve keeps each off its neighbours at static (the P-clips
# on the shroud's outboard wall hold the front ones 1.8 mm off the
# radiator's side plate)
TAIL_CLEAR_MM = {"hose to the front motor": 2.5,
                 "hose from the front motor": 3.5,
                 "hose to the rear motor": 3.0,
                 "hose from the rear motor": 3.0}


CLIP_SITE = "clip site"
CLIP_POST_R = 5.0       # fs_clips.POST_R: a stand-off's post
SITE_VIA_MM = 15.0
SHROUD_GRADED = (45.0, 95.0)
SITE_GRADED = (30.0, 75.0, 140.0)


def hermite_stops(p0, d0, p1, d1, offs, upto=0.7):
    """Points on the smooth curve from p0 along d0 to p1 along d1 (a
    cubic, its tangents the chord's length), each of `offs` mm along it
    from p0; none past `upto` of it."""
    c = float(np.linalg.norm(p1 - p0))
    out = []
    for t in (o_ / c for o_ in offs if o_ < upto * c):
        out.append((2 * t ** 3 - 3 * t ** 2 + 1) * p0
                   + (t ** 3 - 2 * t ** 2 + t) * c * d0
                   + (3 * t ** 2 - 2 * t ** 3) * p1
                   + (t ** 3 - t ** 2) * c * d1)
    return out


def motor_hose_tails(D):
    """Each motor hose is one route: its run from the tee (or to the Y),
    its clips (the app's, at the sites plumbing() names: fs_clips), and
    its tail from the clip nearest the motor (its anchor) to the end cap's
    fitting, laid at static through TAIL_VIAS and cut to TAIL_LEN: a span
    stating its length (docs/assemblies/routing.md#flexible-routes), set
    once the clip is a stop of the run (fs_clips.place_routes). The run
    keeps its own via points on its side of the anchor."""
    for rn, tv in TAIL_VIAS.items():
        r = [x for x in D.routes if x["name"] == rn][0]
        A, adir = D._hose_anchor[rn]
        A = np.asarray(A, float)
        to_motor = rn.startswith("hose to")
        pts = [np.asarray(q, float) for q in r["points"]]

        def along(q):
            q = np.asarray(q, float)
            bb = None
            for i, (a, b) in enumerate(zip(pts, pts[1:])):
                t = float(np.clip((q - a) @ (b - a) / max((b - a) @ (b - a),
                                                           1e-9), 0, 1))
                dd = float(np.linalg.norm(a + t * (b - a) - q))
                if bb is None or dd < bb[0]:
                    bb = (dd, i + t)
            return bb[1]
        k_a = along(A)
        if tv:
            # (laid through them from the clip on)
            i_ = 1 + (int(round(k_a)) if to_motor else 0)
            pts[i_:i_] = [np.asarray(v, float)
                          for v in (tv if to_motor else tv[::-1])]
            k_a = along(A)
        vias = [n for n in r["nodes"] if "via" in n]
        # the run passes each clip's site straight along it: by vias on the
        # smooth curve through the sites, named so (fs_clips.place_routes
        # drops them once the clips hold the run)
        cs = sorted(r["clip_sites"], key=lambda c_: along(c_["at"]))
        ats = [np.asarray(c_["at"], float) for c_ in cs]
        dirs = []
        for c_, P_ in zip(cs, ats):
            e_ = unit(c_["dir"])
            if np.linalg.norm(P_ - A) < 1.0:
                # (the tail's: its direction is stated, toward the motor)
                dirs.append(e_ if to_motor else -e_)
                continue
            dirs.append(-e_ if along(P_ + e_) < along(P_) else e_)

        # the run's own ends, with the way it goes there
        ends = ((pts[0], unit(pts[1] - pts[0])),
                (pts[-1], unit(pts[-1] - pts[-2])))
        laid = sorted((along(q), np.asarray(q, float))
                      for q in [n["via"] for n in vias] + list(tv))

        def beside_it(k_, way):
            """What the run meets next to site k_ going `way` (-1, +1): a
            point it is laid through, else the next site, else its end;
            with its direction there."""
            at_, to = along(ats[k_]), k_ + way
            lim = along(ats[to]) if 0 <= to < len(cs) else \
                (float(len(pts)) if way > 0 else -1.0)
            mid = [v for t_, v in laid if (t_ - at_) * way > 0 and
                   (lim - t_) * way > 0]
            if mid:
                v = mid[0] if way > 0 else mid[-1]
                return v, unit(v - ats[k_]) * way
            if 0 <= to < len(cs):
                return ats[to], dirs[to]
            return ends[way > 0]

        def beside_site(k_, way, offs):
            """Stops on the smooth curve from site k_ to what it meets
            going `way`, graded: further each time, or the nearest would
            take the long span's direction."""
            v, w = beside_it(k_, way)
            return hermite_stops(ats[k_], way * dirs[k_], v, way * w, offs,
                                 0.45 if 0 <= k_ + way < len(cs) or
                                 cs[k_]["on"] == "shroud" else 0.7)
        sv = []
        for k_ in range(len(cs)):
            P_, d_ = ats[k_], dirs[k_]
            if cs[k_]["on"] == "shroud":
                # (straight along the wall by the clip)
                if k_ and cs[k_ - 1]["on"] == "shroud":
                    sv.append((ats[k_ - 1] + P_) / 2.0)
                else:
                    sv += beside_site(k_, -1, SHROUD_GRADED)[::-1]
                    sv.append(P_ - d_ * SITE_VIA_MM)
                if k_ + 1 == len(cs) or cs[k_ + 1]["on"] != "shroud":
                    sv.append(P_ + d_ * SITE_VIA_MM)
                    sv += beside_site(k_, 1, SHROUD_GRADED)
                continue
            # beside a tube: the nearest either side moved off the site's
            # straight by the same, so the run, which takes at a via the
            # direction of the two beside it, lies straight along the site
            # (square to its post); none at it, the clip joins it there
            before = beside_site(k_, -1, SITE_GRADED)
            after = beside_site(k_, 1, SITE_GRADED)
            e_ = sum((q - P_) - ((q - P_) @ d_) * d_
                     for q in (before[0], after[0])) / 2.0
            before[0] = P_ - SITE_GRADED[0] * d_ + e_
            after[0] = P_ + SITE_GRADED[0] * d_ + e_
            sv += before[::-1] + after
        # (in their own order: the ones either side of a site can fall on
        # the same place of the polyline through it)
        order, last = [(along(n["via"]), n) for n in vias], -1.0
        for k_, q in enumerate(sv):
            last = max(last + 1e-6, along(q))
            order.append((last, {"via": tuple(map(float, q)),
                                 "name": f"{CLIP_SITE} {k_ + 1}"}))
        vias = [n for _, n in sorted(order, key=lambda o: o[0])]
        run_vias = [n for n in vias if str(n.get("name", "")).startswith(
            CLIP_SITE) or
                    (along(n["via"]) < k_a) == to_motor]
        # (dropped with the sites' once the clip holds the run: the tail
        # lies free)
        tvn = [{"via": tuple(map(float, v)), "name": f"{CLIP_SITE} tail"}
               for v in tv]
        i0 = int(k_a)
        if to_motor:
            r["nodes"] = [r["nodes"][0]] + run_vias + tvn + [r["nodes"][-1]]
            r["points"] = [list(map(float, q)) for q in pts[:i0 + 1]] + \
                [list(map(float, A))] + [list(map(float, v)) for v in tv] + \
                [list(map(float, pts[-1]))]
        else:
            r["nodes"] = [r["nodes"][0]] + tvn[::-1] + run_vias + \
                [r["nodes"][-1]]
            r["points"] = [list(map(float, pts[0]))] + \
                [list(map(float, v)) for v in tv[::-1]] + \
                [list(map(float, A))] + \
                [list(map(float, q)) for q in pts[i0 + 1:]]
        # (laid taut first, its clearance asked once its clips hold it: the
        # solve turned the run at a site's vias to clear what the clips
        # hold it off, and no clip stood square to it there)
        r["length"] = {"slack_pct": 0.0}
        r["tail"] = {"length_mm": TAIL_LEN[rn], "to_motor": to_motor,
                     "clearance_mm": TAIL_CLEAR_MM[rn],
                     "anchor": [float(v) for v in A]}
        D._motor_tail_routes = getattr(D, "_motor_tail_routes", {})
        D._motor_tail_routes[rn] = (rn, TAIL_LEN[rn], A, unit(adir))


def motion_hoses(D):
    """The hoses that move with an upright, for stage_systems' check over
    the travel and the lock (the app's hose solve at each pose): each its
    route, its axle, its last fixed point on the car (a clip's or the
    frame union's centre and the direction the hose leaves it toward the
    upright), and its end on the upright (the barb's or the hose end's
    frame at static: o, z out of the port, stub)."""
    out = []
    for rn, ax, k in (("hose to the front motor", "front", "front"),
                      ("hose from the front motor", "front", "rear"),
                      ("hose to the rear motor", "rear", "front"),
                      ("hose from the rear motor", "rear", "rear")):
        tname, L, A, adir = D["motor_tail_routes"][rn]
        root, e = D["motor_tails"][(ax, k)]
        r = [x for x in D["routes"] if x["name"] == rn][0]
        stub = next(f.get("stub_mm") for p_ in D["parts"].values()
                    for f in p_.get("frames", [])
                    if np.linalg.norm(np.subtract(f["o"], root)) < 1e-3)
        out.append({"route": tname, "axle": ax, "type": r["type"],
                    "od": r["od"], "kind": "coolant",
                    "fixed": {"o": [float(v) for v in A],
                              "z": [float(v) for v in adir]},
                    "toward_end": True,
                    "end": {"o": [float(v) for v in root],
                            "z": [float(v) for v in e],
                            "stub": stub}})
    # the front phase cables from the conduit's end to the gland
    import fs_systems_calc as SC
    # (out of the gland on its elbow, forward)
    ge = np.asarray(D["motor_ports"]["front"]["gland"][0], float) + unit(
        D["motor_ports"]["front"]["gland"][1]) * GL_ELBOW[0] + GL_OUT * (
        GL_ELBOW[1] + 17.0)
    out.append({"route": PHASE_FRONT, "axle": "front", "type": PHASE_TYPE,
                "od": SC.CABLE["hv_phase"]["od_mm"], "kind": "phase",
                "fixed": {"o": list(PHASE_FRONT_OUT),
                          "z": [float(v) for v in DUCT_OUT_DIR]},
                "toward_end": True,
                "end": {"o": [float(v) for v in ge],
                        "z": [float(v) for v in GL_OUT],
                        "stub": 0.01}})
    # the rear ones from their clip on the bay's third post to the gland
    gr = D["motor_ports"]["rear"]["gland"]
    out.append({"route": PHASE_REAR, "axle": "rear", "type": PHASE_TYPE,
                "od": SC.CABLE["hv_phase"]["od_mm"], "kind": "phase",
                "fixed": {"o": list(REAR_LEAD_CLIP[0]),
                          "z": list(REAR_LEAD_CLIP[1])},
                "toward_end": True,
                "end": {"o": [float(v) for v in np.asarray(gr[0], float)
                              + unit(gr[1]) * 22.0],
                        "z": [float(v) for v in unit(gr[1])],
                        "stub": 0.01}})
    for axle, h in D["info"]["brakes"]["hoses"].items():
        import fs_brakes
        out.append({"route": f"Brake hose {axle}", "axle": axle,
                    "type": fs_brakes.HOSE_TYPE, "od": fs_brakes.HOSE["od"],
                    "kind": "brake", "length_mm": h["length_mm"],
                    "fixed": {"o": h["union"], "z": h["union_dir"]},
                    "toward_end": True,
                    "end": {"o": h["end"], "z": h["end_dir"],
                            "stub": fs_brakes.HOSE_END["stub"]}})
    return out


# tubes no clip's stand-off is welded to: the rear top cross carries the
# rear anti-roll bar's bearings beside it and is bolted in; a stand-off on
# the rear diagonal reached down into the TSAC's lid; the rear upper rails
# carry the TS cover's tabs
NO_CLIP_MEMBERS = ("Rear top cross (bolted)", "Rear diagonal outer R",
                   "Rear upper rail R", "Rear upper rail L")


# ---------------------------------------------------------------------------
def design(g=None):
    """Everything above for the frame g (fs_frame.design() with its
    templates placed)."""
    import fs_frame as F
    import fs_controls as C
    if g is None:
        g = F.design()
        F.place_templates(g)
    D = Design()
    st, pd, se, fw, hr, rm = C.cockpit(g)
    info = {"firewall": fw, "st": st}
    D.group = "TS bay and inverters"
    info["ts_bay"] = ts_bay(D, g)
    # the TS junction box over the TSAC: the HVD, the officials' logger,
    # the discharge circuit, the TSMPs' resistors (fs_hv)
    import fs_hv
    D._jb_ends = fs_hv.junction_box(D, g, info)
    D.group = "LV system"
    info["lv_battery"] = lv_battery(D, g)
    info["lv_plate"] = lv_plate(D, g)
    D.group = "Cooling"
    cooling(D, g)
    info["tsac_fan_guards"] = tsac_fan_guards(D)
    plumbing(D, g)
    D.group = "Shutdown circuit and lights"
    info["safety"] = safety(D, g)
    # the autonomous system's hardware (T 14, T 15: fs_dv); the rear ASSI
    # reads the brake light's place
    import fs_dv
    D.group = "Driverless system"
    info["dv"] = fs_dv.design(D, g, info)
    D.group = "Dash and driver controls"
    info["dash"] = dash(D, g, st)
    info["accelerator"] = accelerator(D, g, pd)
    # the footwell's steering covers (T 5.9) and the roll bar padding
    # (T 5.8): the cov2 round
    info["leg_cover"] = leg_cover(D, g, st, rm)
    info["leg_shields"] = leg_shields(D, g)
    info["padding"] = roll_bar_padding(D, g, hr)
    D.group = "Harness"
    harness(D, g, info)
    D.group = "Cooling"
    motor_hose_tails(D)
    D.group = "TS bay and inverters"
    front_plate(D, g)
    enclosure_walls(D)
    info["bay_skirt"] = fs_hv.bay_skirt(D, g)
    # grounding and bonding (EV 3.1, EV 6.3.6, T 11.1.7)
    D.group = "Harness"
    fs_hv.grounding(D, g, info)
    # round 4: the IA and AIP, the driver's harness, the jacks' and the
    # push bar's points (fs_safety); the brake lines (fs_brakes)
    import fs_brakes
    import fs_safety
    D.group = "Driver safety, IA and jacking"
    fs_safety.design(D, g, info)
    D.group = "Brake lines"
    info["brakes"] = fs_brakes.design(D, g, info, pd)
    # the plain water's cover (T 7.2.3): last, its cut-outs close round
    # every other part's tabs and brackets
    D.group = "Cooling"
    info["coolant_shield"] = coolant_shield(D, g)
    # the markings (fs_markings), on faces that all stand by now
    import fs_markings
    info["markings"] = fs_markings.design(D, g, info)
    D.group = None
    D._firewall = firewall_crossings(D)
    # the bulkhead fittings through it: the rear brake tee's leg
    # (fs_brakes.rear_tee), the LV loom's connector (fs_loom)
    for yt, zt_, dt, nt in getattr(D, "_firewall_extra", []):
        D._firewall.append((1174.0, yt, zt_, dt, nt))
    out = {"parts": D.parts, "fasteners": D.fasteners,
            "pattern_specs": D.pattern_specs, "routes": D.routes,
            "info": info, "notes": D.notes, "firewall": D._firewall,
            "vents": D._vents,
            "firewall_members": getattr(D, "_firewall_members_extra", []),
            "catch_can_vent": getattr(D, "_catch_can_vent", None),
            "sidepod_rear_port": getattr(D, "_sidepod_rear_port", None),
            "joints": D.joints,
            "joints_driver": getattr(D, "joints_driver", []),
            "brake_passes": getattr(D, "_brake_passes", []),
            "brake_tab_passes": getattr(D, "_brake_tab_passes", []),
            "clip_post_passes": getattr(D, "_clip_post_passes", []),
            "accel_pivot": getattr(D, "_accel_pivot", None),
            "motor_ports": D._motor_ports,
            "motor_tails": D._motor_tails,
            "hose_anchor": D._hose_anchor,
            "motor_tail_routes": D._motor_tail_routes,
            "route_types": D.route_types, "ext_frames": D.ext_frames,
            "duct_boxes": getattr(D, "_duct_boxes", []),
            "front_poly": D._front_poly, "front_x": D._front["x"],
            "enc": D._enc, "skirt": getattr(D, "_skirt", None),
            "hv_passes": getattr(D, "_hv_passes", []),
            "dv_passes": getattr(D, "_dv_passes", []),
            "coolant_covers": getattr(D, "_coolant_covers", []),
            "trim_seals": getattr(D, "_trim_seals", []),
            "motor_clamp_bodies": getattr(D, "_motor_clamp_bodies", [])}
    out["motion_hoses"] = motion_hoses(out)
    # the tubes no clip's stand-off is welded to (fs_clips: the app's
    # sites on them are passed over)
    out["no_clip_points"] = getattr(D, "_trim_sites", [])
    out["no_clip_members"] = [
        {"name": m["name"], "points": [[float(v) for v in q]
                                       for q in m["points"]],
         "od": float(m["od"])} for m in g.members
        if m["name"] in NO_CLIP_MEMBERS]
    return out


# the systems' sub-assemblies, in the order they are built, and the mass
# group each is weighed in (`FOLDER_GROUP`; fs_car.mass_groups)
GROUPS = ["TS bay and inverters", "LV system", "Cooling",
          "Shutdown circuit and lights", "Dash and driver controls",
          "Harness", "Driver safety, IA and jacking", "Brake lines",
          "Markings", "Driverless system"]
FOLDER_GROUP = {
    "TS bay and inverters": "inverters",
    "LV system": "LV and shutdown",
    "Shutdown circuit and lights": "LV and shutdown",
    "Cooling": "cooling",
    "Dash and driver controls": "dash and controls",
    "Harness": "harness",
    "Driver safety, IA and jacking": "safety (IA, AIP, harness, jacking)",
    "Brake lines": "brake lines",
    "Markings": "LV and shutdown",
    "Driverless system": "driverless (AS)",
}

# the systems' parts by name, for those placed outside their folder (a
# route's own part in the car, what a motor carries in its suspension):
# which mass group
PART_GROUPS = [
    ("inverters", ("AMK 2WD inverter", "Inverter enclosure", "TS bay",
                   "Cold plate pipes", "TS junction box", "HVD", "Data logger",
                   "Discharge", "TSMP resistor", "Cable gland", "TSAL red",
                   "Spacer 12 (TS junction box)")),
    ("cooling", ("Radiator", "Coolant", "Header tank", "Pump tabs", "hose ",
                 "Spacer 10 (radiator)", "Motor coolant fittings")),
    ("LV and shutdown", ("LV ", "VCU", "DC-DC", "BSPD", "Shutdown circuit",
                         "Inertia switch", "Spacer 10 x 5", "Master switch",
                         "Spacer 10 (master switch",
                         "Battery isolator", "TS measuring", "Side shutdown",
                         "Shutdown button", "TSAL", "Brake light",
                         "TSMS lockout", "Car number", "University name",
                         "Label (TSAC lid)", "Warning sticker",
                         "Lamp lettering")),
    ("dash and controls", ("Dash", "Display", "Cockpit shutdown", "TS on",
                           "Ready-to-drive", "AMS indicator",
                           "IMD indicator", "TS off", "Steering quick",
                           "Accelerator", "APPS", "BSE", "Brake pressure")),
    ("harness", ("HV ", "Phase cables", "TS duct", "TSMP lead",
                 "LV harness", "Ground strap", "Ground stud", "LVS ground",
                 "IMD chassis", "GND measuring", "BSPD current sensor",
                 "P-clip", "Harness clip", "Harness P-clip",
                 "Spacer 10 (harness",
                 "Motor lead gland")),
    ("brake lines", ("Brake line", "Brake hose", "Brake union", "Brake tee",
                     "Spacer 10 (brake")),
    ("driverless (AS)", ("AS camera", "AS status indicator", "RES ")),
    ("safety (IA, AIP, harness, jacking)", ("AIP", "Impact attenuator",
                                            "Driver harness", "Harness ",
                                            "Rear jacking bar",
                                            "Push bar eyes")),
]


def group_of(part):
    """The mass group a systems part is weighed in, by its name: one of
    PART_GROUPS', `fasteners` (a standard part), else `other`."""
    for g_, pre in PART_GROUPS:
        if part.startswith(pre):
            return g_
    return "fasteners" if part.startswith(("ISO ", "ASME ")) else "other"


SIDEPOD_INLET = {"y": (305.0, 440.0), "z": (80.0, 330.0), "r": 20.0}


def write_bodywork_snapshot(D):
    """What the bodywork must open for the systems: the radiator's inlet in
    each sidepod's front cap, and where the harness leaves the frame
    through a body panel (the front phase cables out of the footwell)."""
    import json
    passes = []
    for r in D["routes"]:
        if r["name"] in ("phase cable front L", PHASE_FRONT):
            pts = [p for p in r["points"] if p[0] < 140.0]
            # (the motor lead's opening grommeted, 20 mm round its line:
            # the cable is free through it)
            passes.append({"name": r["name"], "points": pts,
                           "r": r["od"] / 2.0 if r["name"] != PHASE_FRONT
                           else 20.0, "mirror": True})
        passes += r.get("body_passes", [])     # the LV loom's (fs_loom)
    # the TS junction box's glands and spacers through the TS cover (fs_hv)
    passes += D.get("hv_passes", [])
    # the rear ASSI's bracket up through the TS cover (fs_dv)
    passes += D.get("dv_passes", [])
    # the front brake hoses through the footwell's sides, at every pose
    # of fs_brakes.hose_poses (the suspension's travel by the rack's lock)
    import fs_brakes
    for k, pts in enumerate(D.get("brake_passes", [])):
        passes.append({"name": f"brake hose front L (pose {k + 1})",
                       "points": [[round(v, 1) for v in q] for q in pts],
                       # (2 mm over the hose: the app's solve lies up to
                       # ~1.5 mm off fs_brakes' own poses, and its route
                       # keeps 5 mm off the panel, the opening OPEN_GAP)
                       "r": fs_brakes.HOSE["od"] / 2.0 + 2.0,
                       "mirror": True})
    # and round the front unions' tabs, which stand closer to the
    # footwell's side panel than their own thickness
    for k, pts in enumerate(D.get("brake_tab_passes", [])):
        passes.append({"name": f"brake union tab front L ({k + 1})",
                       "points": [[round(v, 1) for v in q] for q in pts],
                       "r": TAB_W / 2.0 + 2.0, "mirror": True})
    # and round the front coolant hoses' clip posts on the front hoop
    for p_ in D.get("clip_post_passes", []):
        passes.append(dict(p_, points=[[round(float(v), 1) for v in q]
                                       for q in p_["points"]]))
    tray = []
    out = {"what": "fs_systems.write_bodywork_snapshot: read by "
           "fs_bodywork (sidepod inlet, panel openings)",
           "sidepod_rear_port": D.get("sidepod_rear_port"),
           "sidepod_inlet": {"y": list(SIDEPOD_INLET["y"]),
                             "z": list(SIDEPOD_INLET["z"]),
                             "r": SIDEPOD_INLET["r"]},
           "passes": passes,
           "tray_holes": tray,
           "firewall_holes": [[round(y, 1), round(z, 1), dd, nm]
                              for _, y, z, dd, nm in D.get("firewall", [])]}
    path = os.path.join(HERE, "snapshots", "bodywork_systems.json")
    old = open(path).read() if os.path.exists(path) else ""
    new = json.dumps(out, indent=1)
    if new != old:
        open(path, "w").write(new)
    return path


if __name__ == "__main__":
    import json
    import fs_frame as F
    g = F.design()
    F.place_templates(g)
    d = design(g)
    if "--snapshot" in sys.argv:
        print(write_bodywork_snapshot(d))
    print(len(d["parts"]), "parts", len(d["fasteners"]), "fasteners",
          len(d["routes"]), "routes")
    for p in d["parts"].values():
        print(f"  {p['name']}: {len(p['bodies'])} bodies, {p['source']['source']}"
              f"{' (mirrored)' if p['mirror'] else ''}")
