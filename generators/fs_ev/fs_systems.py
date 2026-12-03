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

import fs_spec as S                  # noqa: E402
import fs_systems_calc as SC         # noqa: E402

WELD_GAP = 0.08       # a tab's face off its tube: the weld bridges it
#                       (add_joint holds a weld to 0.1)
TAB_T = 3.0           # weld-on tab, steel, unless stated
TAB_W = 24.0          # its width along the tube
HOLE = {"M4": 4.5, "M5": 5.5, "M6": 6.6, "M8": 9.0, "M12": 13.5}   # ISO 273 medium
NUT_H = {"M4": 3.2, "M5": 4.7, "M6": 5.2, "M8": 6.8, "M12": 10.8}  # ISO 4032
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
        self.routes = []
        self.notes = []
        self._firewall = []     # (x, y, z, d) where the harness passes it
        self.joints = []

    def part(self, name, material, source, mirror=False, mass_g=None,
             sheet=None, drawing=False, print_process=None, group=None,
             occurrences=None):
        p = self.parts.setdefault(name, {
            "name": name, "material": material, "source": source,
            "mirror": mirror, "mass_g": mass_g, "sheet": sheet,
            "drawing": drawing, "print": print_process, "bodies": [],
            "group": group, "occurrences": occurrences})
        return p

    def body(self, part, b):
        self.parts[part]["bodies"].append(b)
        return b

    def joint(self, kind, a, b, why, mirror=False):
        """A joint (add_joint) between two parts' faces where no fastener
        holds: each side (part, point, face kind, radius?, normal?) picks
        the part's face passing nearest the point; a side's part may be
        outside the systems ('ext': its occurrence path from the car)."""
        self.joints.append({"kind": kind, "a": a, "b": b, "why": why,
                            "mirror": mirror})

    def bolt(self, head, axis, grip, size="M5", std="iso4762", nut=True,
             washer=True, both=False, why="", length=None, washer_head=False):
        """A screw whose head bears at `head`, its shank along `axis` through
        `grip` mm of parts, a washer and a nut behind. both: also the
        mirror image (a left part's bolt for its mirrored right twin)."""
        stack = grip + (WASHER_T[size] if washer else 0.0) + \
            (NUT_H[size] if nut else 0.0)
        need = stack + (2 * PITCH[size] if nut else 0.0)
        if length is None:
            length = next(L for L in STOCK_LEN if L >= need - 1e-6)
        f = {"std": std, "size": size, "length": float(length),
             "head": [float(v) for v in head],
             "axis": [float(v) for v in unit(axis)], "grip": float(grip),
             "nut": nut, "washer": washer, "why": why}
        self.fasteners.append(f)
        if both:
            m = dict(f, head=[float(v) for v in mir(head)],
                     axis=[float(v) for v in mir(axis)], why=why + " (R)")
            self.fasteners.append(m)
        return f

    def route(self, name, kind, pts, od, wall=0.0, part=None, mirror=True,
              source=None, material="rubber", kg_m=None, bend_r=None):
        r = {"name": name, "kind": kind, "points": [list(map(float, p))
                                                    for p in pts],
             "od": float(od), "wall": float(wall), "mirror": mirror,
             "kg_m": kg_m, "bend_r": bend_r or max(2.0 * od, 20.0)}
        self.routes.append(r)
        nm = part or name
        if nm not in self.parts:
            self.part(nm, material, source, mirror=mirror)
        L = route_length(r["points"])
        r["length_mm"] = round(L, 1)
        self.body(nm, {"k": "pipe", "name": name, "pts": r["points"],
                       "od": od, "wall": wall, "rb": r["bend_r"]})
        if kg_m:
            pp = self.parts[nm]
            pp["mass_g"] = (pp.get("mass_g") or 0.0) + kg_m * L
            pp.setdefault("mass_rows", []).append(
                {"route": name, "length_mm": round(L, 1), "kg_m": kg_m})
        return r


def route_length(pts):
    pts = np.asarray(pts, float)
    return float(np.sum(np.linalg.norm(pts[1:] - pts[:-1], axis=1)))


# --- primitives --------------------------------------------------------------------
def box(name, x, y, z):
    return {"k": "box", "name": name, "x": tuple(map(float, x)),
            "y": tuple(map(float, y)), "z": tuple(map(float, z))}


def plate(name, o, u, v, poly, t, holes=()):
    """A plate: `poly` (a, b) = o + a u + b v, extruded t along n = u x v;
    holes (a, b, d)."""
    u, v = unit(u), unit(v)
    n = unit(np.cross(u, v))
    return {"k": "plate", "name": name, "o": [float(c) for c in o],
            "u": [float(c) for c in u], "n": [float(c) for c in n],
            "poly": [(float(a), float(b)) for a, b in poly], "t": float(t),
            "holes": [(float(h[0]), float(h[1]), float(h[2])) for h in holes
                      if len(h) == 3],
            "loops": [[(float(a), float(b)) for a, b in h[3]] for h in holes
                      if len(h) == 4]}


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
        w=TAB_W, size="M5", name=None, back=6.0, b_hint=None):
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
    sup = max(float((Q + s / max(ax @ u, 1e-6) * ax) @ n) + lat
              for s in np.linspace(a0, a1, 7))
    base = Q + n * (sup + WELD_GAP - float(Q @ n))
    hb = list(holes_b)
    for hbb in hb:
        if abs(hbb) < r + NUT_R[size] + 0.5:
            raise SystemExit(f"tab on {mname}: a hole {hbb} mm off the tube's "
                             f"line puts its nut in the tube (r {r})")
    if max(hb) > 0:
        b0, b1 = -back, max(hb) + 8.0
    else:
        b0, b1 = min(hb) - 8.0, back
    holes = [(ha, hbb, HOLE[size]) for ha in hole_a for hbb in hb]
    # the whole tube (a bend near the tab, the other segment) must stay
    # under the tab's face: push the plane out by any shortfall
    short = 0.0
    for aa in np.linspace(a0, a1, 7):
        for bb in np.linspace(b0, b1, 9):
            q = base + aa * u + bb * b
            Qq, _ = closest_on(m, q)
            dd = float(np.linalg.norm(q - Qq))
            # only where the tube is on the tab's underside
            if float((q - Qq) @ n) > 0:
                short = max(short, r + WELD_GAP - dd)
    if short > 0:
        base = base + n * short
    D.body(part, plate(name or f"tab {mname} {len(D.parts[part]['bodies'])}",
                       base, u, b, rect(a0, a1, b0, b1), t, holes))
    top = base + n * t
    # the plate's v is n x u = b
    return {"o": top, "u": u, "b": b, "n": n, "member": mname, "t": t,
            "holes": [top + ha * u + hbb * b for ha, hbb, _ in holes],
            "base": base}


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
LV_PLATE_Z = 220.2             # the LV electronics plate (cockpit side)


def seat_outer_z(x):
    """The seat shell's outer (lowest) face under its back at x
    (fs_controls.seat: (569.76, 67.7) -> (1168.08, 569.75))."""
    return 67.7 + (569.75 - 67.7) / (1168.08 - 569.76) * (x - 569.76)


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
        "envelope from the data sheet's dimensional drawing (no STEP "
        "published); the catalogue mass by override"), mirror=True,
        mass_g=INV["mass_g"])
    pl, pw, ph = INV["plate"]
    yc = 99.5
    th = [(xs, ys, 5.0) for xs, ys, d_ in holes if d_ == HOLE["M5"]
          and ys > 0]
    D.body(I, plate("cold plate", (INV_X[0], yc - pw / 2, zf), (1, 0, 0),
                    (0, 1, 0), rect(0, pl, 0, pw), ph,
                    [(xs - INV_X[0], ys - (yc - pw / 2), d) for xs, ys, d
                     in th]))
    D.body(I, box("power stage and controller (envelope)",
                  (INV_X[0] + 1.5, INV_X[1] - 1.5),
                  (yc - INV["w"] / 2, yc + INV["w"] / 2),
                  (zf + ph, zf + INV["h"])))
    D.parts[I]["mass_split"] = {"cold plate": 2000.0,
                                "power stage and controller (envelope)":
                                    4300.0}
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
    # the LV plate's screws: through the rib at 938, and behind the units
    # (under the lid, between the enclosure's rear wall and the units)
    lv_pts = [(935.0, 0.0), (1131.0, 150.0), (1131.0, -150.0)]
    hl += [(a, b, HOLE["M5"]) for a, b in lv_pts]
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
          + [(935.0, 0.0)] if b == 0.0]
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
        "08/26650-Power-Cell-080322.pdf", "the cell block as one envelope "
        "of the 40 cells (76.0 g each, catalogue)"), mass_g=cm)
    D.body(cells, box("cell block", (x0 + w, x1 - w), (y0 + w, y1 - w),
                      (zb + w, zt - w)))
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
    D.joint("bond", (cells, ((x0 + x1) / 2, (y0 + y1) / 2, zb + w), "plane",
                     None, (0, 0, -1)),
            (C, ((x0 + x1) / 2, (y0 + y1) / 2, zb + w), "plane", None,
             (0, 0, 1)), "the cell block bonded (and strapped) into the "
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
    x0, x1, yy = 928.0, 1135.0, 200.0
    z0 = D._lid_top + 5.0
    pts = [(935.0, 0.0), (1131.0, 150.0), (1131.0, -150.0)]
    comps = []
    # (name, part, source, x, y, size x,y,z, mass g, mount holes along)
    VCU = ("VCU (AEM VCU200)", bought(
        "AEM Performance Electronics", "30-8000 (VCU200)", 540.0,
        "https://documents.aemelectronics.com/techlibrary_aemev_vcu200_"
        "product_description_revg.pdf", "envelope 210 x 137.5 x 37.2 mm "
        "(product description); mass from a retailer's 1.2 lb"),
        (950.0, -200.0), (137.5, 210.0, 37.2), 540.0)
    DCDC = ("DC-DC 24-12 V (for the VCU and the dash)", bought(
        "MEAN WELL", "SD-25B-12", None, None, "envelope ESTIMATED (78 x 51 "
        "x 28 mm, not from the data sheet); the VCU200 and the AiM dash "
        "take 9-16 V", verified=False), (948.0, 20.0), (78.0, 51.0, 28.0),
        200.0)
    FUSE = ("LV fuse and relay box", bought(
        "Blue Sea Systems", "5045 (ST blade fuse block, 6 circuits)", None,
        None, "envelope ESTIMATED (89 x 100 x 41 mm)", verified=False),
        (1043.0, 20.0), (80.0, 100.0, 41.0), 200.0)
    BSPD = ("BSPD (standalone board)", made(
        "printed", "PETG housing for the team's BSPD board (T 11.6: "
        "standalone, non-programmable); the PCB assembly bought to the "
        "team's drawing"), (948.0, 80.0), (70.0, 55.0, 25.0), 90.0)
    SDCB = ("Shutdown circuit board", made(
        "printed", "PETG housing; SDC relays, the IMD/AMS latches, the "
        "TSAL driver"), (948.0, 140.0), (70.0, 55.0, 25.0), 90.0)
    INERT = ("Inertia switch (Sensata resettable crash sensor)", bought(
        "Sensata Technologies", "360 deg Resettable Crash Sensor (FS "
        "inertia switch)", None, "https://www.jsae.or.jp/files_publish/page/"
        "527/STJ_resettable-crash-sensor.pdf", "envelope ESTIMATED (60 x "
        "60 x 50 mm); 10 A, trips 8-30 g, manual reset", verified=False),
        (1045.0, 128.0), (60.0, 60.0, 50.0), 150.0)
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
        D.part(nm, "plastic_white" if (src["source"] == "bought" and
                                       "VCU" not in nm) or printed
               else "aluminum_6061_t6", src,
               mass_g=mg if src["source"] == "bought" or printed else None,
               print_process=("fdm", "petg") if src.get("process") ==
               "printed" else None)
        # a 2 mm flange under the body, 8 mm proud at the x ends, a hole
        # each end
        hx = [(cx - 4.0, cy + ly / 2), (cx + lx + 4.0, cy + ly / 2)]
        D.body(nm, plate("flange", (cx - 8.0, cy, zc), (1, 0, 0), (0, 1, 0),
                         rect(0, lx + 16.0, 0, ly), 2.0,
                         [(a - (cx - 8.0), b - cy, HOLE["M4"])
                          for a, b in hx]))
        D.body(nm, box("body (envelope)", (cx, cx + lx), (cy, cy + ly),
                       (zc + 2.0, zc + 2.0 + lz)))
        for a, b in hx:
            holes.append((a, b, HOLE["M4"]))
            D.bolt((a, b, zc + 2.0), (0, 0, -1), 4.0, size="M4", length=8,
                   why=f"{nm} to the LV plate (a thin locknut under it)")
        top = zc + 2.0 + lz
        assert top < seat_outer_z(cx) - 5.0, (nm, top, seat_outer_z(cx))
    holes += [(a, b, HOLE["M5"]) for a, b in pts]
    D.body(P, plate("plate", (0, 0, z0), (1, 0, 0), (0, 1, 0),
                    rect(x0, x1, -yy, yy), 2.0, holes))
    for a, b in pts:
        D.body(SP, cyl(f"spacer {a:.0f} {b:.0f}", (a, b, D._lid_top),
                       (a, b, z0), 5.0, HOLE["M5"] / 2))
        if b == 0.0:   # through the rib under the lid
            grip = 2.0 + 5.0 + ENC["fr4"] + ENC["lid"] + ENC["flange"][0]
        else:
            grip = 2.0 + 5.0 + ENC["fr4"] + ENC["lid"]
        D.bolt((a, b, z0 + 2.0), (0, 0, -1), grip,
               why="LV plate through its spacer to the TS bay lid")
    return {"z": z0}


# ---------------------------------------------------------------------------
# cooling: two identical circuits, the left one modelled, the right mirrored
RAD = {"x": (410.0, 464.0), "core_x": (412.0, 462.0), "y": (290.0, 444.0),
       "z": (66.0, 346.0), "tank": 20.0}
# a Setrab ProLine STD core 240 long x 154 high x 50 deep (fs_systems_calc
# CORE scales to it: cooling() re-runs it), the end tanks ESTIMATED 20 mm
PUMP = {"x": (600.0, 750.0), "y": (285.0, 345.0), "z": (95.0, 165.0)}
FAN = {"x": (512.0, 550.0), "y": (297.0, 437.0), "z": (136.0, 276.0)}
HOSE_MAIN = 20.0      # 1/2 in silicone, OD
HOSE_BR = 16.5        # 3/8 in silicone, OD


def cooling(D, g):
    """One circuit: radiator (inlet in the sidepod's front) with its fan
    on a shroud, the pump, the header tank, the catch can, the hoses to
    the inverter unit and the two motors of the side."""
    (rx0, rx1), (ry0, ry1), (rz0, rz1) = RAD["x"], RAD["y"], RAD["z"]
    tk = RAD["tank"]
    R = "Radiator"
    D.part(R, "aluminum_6061_t6", bought(
        "Setrab", "ProLine STD, core 240 x 154 x 50 (custom length within "
        "the STD range 210-280 x 154-294)", 1450.0,
        "https://www.setrab.com/products-overview/proline-std-cooler/",
        "envelope from the STD range's core; the end tanks and the mass "
        "(1.1 kg dry + 0.35 L water) ESTIMATED", verified=False),
        mirror=True, mass_g=1450.0)
    D.body(R, box("core", RAD["core_x"], (ry0, ry1), (rz0 + tk, rz1 - tk)))
    sh = []              # the shroud's screws into the tanks
    for zz in (rz0 + tk / 2, rz1 - tk / 2):
        for yy in (ry0 + 30.0, ry1 - 30.0):
            sh.append((yy, zz))
    for nm, z0 in (("bottom tank", rz0), ("top tank", rz1 - tk)):
        hs = [(yy - ry0, zz - z0, 5.0) for yy, zz in sh
              if z0 <= zz <= z0 + tk]
        D.body(R, plate(nm, (rx0, ry0, z0), (0, 1, 0), (0, 0, 1),
                        rect(0, ry1 - ry0, 0, tk), rx1 - rx0, hs))
    # ports (barbs, 1/2 in) on the tanks' rear faces
    p_in = (rx1, ry1 - 14.0, rz1 - tk / 2)
    p_out = (rx1, ry0 + 14.0, rz0 + tk / 2)
    for nm, p in (("inlet barb", p_in), ("outlet barb", p_out)):
        D.body(R, cyl(nm, p, (p[0] + 20.0, p[1], p[2]), 7.0))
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
            D.body(R, plate(f"lug x {xx:.0f} z {zz:.0f}", (xx - 9.0, yl,
                                                           zz - 10.0),
                            (0, 0, 1), (1, 0, 0), rect(0, 20.0, 0, 18.0),
                            3.0, [(10.0, 9.0, HOLE["M6"])]))
            if gap > 0.3:
                D.body(SPC, cyl(f"spacer {mn} {xx:.0f}", (hp[0], hp[1],
                                                         hp[2]),
                                (hp[0], yl, hp[2]), 5.0, HOLE["M6"] / 2))
            D.bolt((hp[0], yl + 3.0, hp[2]), (0, -1, 0),
                   3.0 + max(gap, 0.0) + tb["t"], size="M6", both=True,
                   why=f"radiator lug to its tab on {mn}")
    # the fan's shroud (CFRP layup) on the tanks, the fan on its rear plate
    SH = "Radiator fan shroud"
    D.part(SH, "carbon_fibre", made("layup", "2 mm CFRP, wet layup on a "
           "printed tool (T 7.2.7: rated > 100 C); drawing"), drawing=True,
           mirror=True)
    fx0, fx1 = FAN["x"]
    for nm, z0 in (("bottom flange", rz0), ("top flange", rz1 - tk)):
        hs = [(yy - ry0, zz - z0, HOLE["M5"]) for yy, zz in sh
              if z0 <= zz <= z0 + tk]
        port = p_out if z0 == rz0 else p_in
        hs.append((port[1] - ry0, port[2] - z0, 16.0))
        D.body(SH, plate(nm, (rx1, ry0, z0), (0, 1, 0), (0, 0, 1),
                         rect(0, ry1 - ry0, 0, tk), 3.0, hs))
    zc0, zc1 = rz0 + tk, rz1 - tk
    D.body(SH, box("side in", (rx1, fx0), (ry0, ry0 + 2.0), (zc0, zc1)))
    D.body(SH, box("side out", (rx1, fx0), (ry1 - 2.0, ry1), (zc0, zc1)))
    D.body(SH, box("bottom", (rx1 + 3.0, fx0), (ry0 + 2.0, ry1 - 2.0),
                   (zc0, zc0 + 2.0)))
    D.body(SH, box("top", (rx1 + 3.0, fx0), (ry0 + 2.0, ry1 - 2.0),
                   (zc1 - 2.0, zc1)))
    fc = ((FAN["y"][0] + FAN["y"][1]) / 2, (FAN["z"][0] + FAN["z"][1]) / 2)
    fh = [(fc[0] + dy, fc[1] + dz) for dy in (-62.25, 62.25)
          for dz in (-62.25, 62.25)]
    D.body(SH, plate("rear plate", (fx0 - 3.0, ry0, zc0), (0, 1, 0),
                     (0, 0, 1), rect(0, ry1 - ry0, 0, zc1 - zc0), 3.0,
                     [(fc[0] - ry0, fc[1] - zc0, 136.0)]
                     + [(a - ry0, b - zc0, HOLE["M4"]) for a, b in fh]))
    for yy, zz in sh:
        D.bolt((rx1 + 3.0, yy, zz), (-1, 0, 0), 3.0, nut=False, length=12,
               both=True, why="shroud flange into the radiator tank")
    FN = "Radiator fan (San Ace 140, 24 V)"
    D.part(FN, "plastic_white", bought(
        "Sanyo Denki", "9GV1424P1G001", 630.0,
        "https://products.sanyodenki.com/en/sanace/dc/dc-fan/"
        "9GV1424P1G001/", "140 x 140 x 38 mm, 24 V, 55.2 W, 8.8 m3/min, "
        "640 Pa (catalogue); envelope"), mirror=True, mass_g=630.0)
    D.body(FN, plate("fan frame (envelope)", (fx0, FAN["y"][0], FAN["z"][0]),
                     (0, 1, 0), (0, 0, 1), rect(0, 140.0, 0, 140.0),
                     fx1 - fx0, [(a - FAN["y"][0], b - FAN["z"][0],
                                  HOLE["M4"]) for a, b in fh]))
    for yy, zz in fh:
        D.bolt((fx1, yy, zz), (-1, 0, 0), (fx1 - fx0) + 3.0, size="M4",
               both=True, why="fan to its shroud")
    # the pump on a tab on the SIS rear diagonal (its own bracket's foot)
    P = "Coolant pump (Davies Craig EBP40 24 V)"
    D.part(P, "aluminum_6061_t6", bought(
        "Davies Craig", "9041 (EBP40 24 V)", 570.0,
        "https://daviescraig.com.au/electric-booster-pumps",
        "12-28 V, 2.5 A, 37 L/min free, 0.85 bar shut-off; envelope and "
        "foot ESTIMATED (no drawing found)", verified=False), mirror=True,
        mass_g=570.0)
    TP = "Pump tabs (frame weld-on)"
    D.part(TP, "steel", made("sheet", "3 mm steel"), mirror=True,
           sheet={"material": "steel", "gauge": "3mm"})
    tb = tab(D, g, TP, "SIS diagonal rear L", (665.0, 270.0, 105.0),
             (0, 1, 0), [-26.0], hole_a=(-14.0, 14.0), name="pump tab")
    yf = float(tb["o"][1])
    hz = [float(h[2]) for h in tb["holes"]]
    hx = [float(h[0]) for h in tb["holes"]]
    zf0, zf1 = min(hz) - 10.0, max(hz) + 10.0
    FT_T = 6.0       # the foot: tapped M5 (the body sits on it, no room
    #                  for a nut), the screws from the tab's side
    D.body(P, plate("foot", (min(hx) - 10.0, yf, zf0), (0, 0, 1), (1, 0, 0),
                    rect(0, zf1 - zf0, 0, max(hx) - min(hx) + 20.0), FT_T,
                    [(z - zf0, x - min(hx) + 10.0, 5.0)
                     for x, z in zip(hx, hz)]))
    pz = (PUMP["z"][0] + PUMP["z"][1]) / 2.0
    D.body(P, box("body (envelope)", PUMP["x"], (yf + FT_T, yf + FT_T + 60.0),
                  PUMP["z"]))
    py = yf + FT_T + 30.0
    pin = (PUMP["x"][0] - 20.0, py, pz)
    pout = (PUMP["x"][1] + 20.0, py, pz)
    D.body(P, cyl("inlet barb", pin, (PUMP["x"][0], py, pz), 8.0))
    D.body(P, cyl("outlet barb", (PUMP["x"][1], py, pz), pout, 8.0))
    for h in tb["holes"]:
        D.bolt((h[0], yf - tb["t"], h[2]), (0, 1, 0), tb["t"], nut=False,
               length=8, both=True, why="pump foot to its tab (tapped "
               "foot)")
    # header tank (0.2 L) on the SIS upper, the circuit's high point
    HT = "Header tank (0.2 L)"
    D.part(HT, "aluminum_6061_t6", made("weldment", "6061 tube and plate, "
           "TIG-welded, pressure cap; drawing"), drawing=True, mirror=True)
    tb = tab(D, g, TP, "SIS upper L", (1000.0, 296.0, 372.0), (0, 1, 0),
             [28.0], hole_a=(-14.0, 14.0), name="header tank tab",
             b_hint=(0, 0, -1))
    yf = float(tb["o"][1])
    hz = [float(h[2]) for h in tb["holes"]]
    hx = [float(h[0]) for h in tb["holes"]]
    D.body(HT, plate("plate", (min(hx) - 10.0, yf, min(hz) - 35.0),
                     (0, 0, 1), (1, 0, 0), rect(0, 45.0, 0, max(hx) - min(hx)
                                                + 20.0), 6.0,
                     [(z - min(hz) + 35.0, x - min(hx) + 10.0, 5.0)
                      for x, z in zip(hx, hz)]))
    tcx = (min(hx) + max(hx)) / 2.0
    # a 60 x 1.5 tube with 2 mm end caps (it was one solid cylinder, 0.6
    # kg of aluminium for a 0.2 L tank): 0.20 L inside
    tz0, tz1 = min(hz) - 70.0, min(hz) + 8.0
    ty = yf + 6.0 + 30.0
    D.body(HT, cyl("tank", (tcx, ty, tz0 + 2.0), (tcx, ty, tz1 - 2.0),
                   30.0, 28.5))
    D.body(HT, cyl("tank bottom cap", (tcx, ty, tz0), (tcx, ty, tz0 + 2.0),
                   30.0))
    D.body(HT, cyl("tank top cap", (tcx, ty, tz1 - 2.0), (tcx, ty, tz1),
                   30.0))
    D._header = (tcx, yf + 36.0, min(hz) - 70.0)
    D._header_top = min(hz) + 8.0
    for h in tb["holes"]:
        D.bolt((h[0], yf - tb["t"], h[2]), (0, 1, 0), tb["t"], nut=False,
               length=8, both=True, why="header tank to its tab (tapped "
               "plate)")
    # catch can (T 7.2.6/7.2.8): behind the firewall, under the shoulder
    CC = "Coolant catch can (OBP 0.5 L)"
    D.part(CC, "aluminum_6061_t6", bought(
        "OBP Motorsport", "0.5 L round bulkhead-mount alloy catch tank "
        "(GT2i ref. 56062)", None, "https://www.vividracing.com/obp-"
        "motorsport-05l-round-bulkhead-mount-oil-catch-tank-p-154753734.html",
        "dia 90 x 90 mm, 13 mm push-on (retailer); mass not found",
        verified=False), mirror=True, mass_g=350.0)
    tb = tab(D, g, TP, "Main hoop", (1153.0, 300.0, 300.0), (0, 1, 0),
             [25.0], hole_a=(-15.0, 15.0), name="catch can tab",
             b_hint=(1, 0, 0))
    yf = float(tb["o"][1])
    hz = [float(h[2]) for h in tb["holes"]]
    hx = [float(h[0]) for h in tb["holes"]]
    D.body(CC, plate("bracket", (1170.0, yf, min(hz) - 15.0), (0, 0, 1),
                     (1, 0, 0), rect(0, max(hz) - min(hz) + 30.0, 0, 105.0),
                     3.0, [(z - min(hz) + 15.0, x - 1170.0, HOLE["M5"])
                           for x, z in zip(hx, hz)]))
    D.body(CC, cyl("can", (1230.0, yf + 3.0 + 45.0, 255.0),
                   (1230.0, yf + 3.0 + 45.0, 345.0), 45.0))
    for h in tb["holes"]:
        D.bolt((h[0], yf + 3.0, h[2]), (0, -1, 0), 3.0 + tb["t"],
               both=True, why="catch can bracket to its tab")
    D._cool = {"p_in": p_in, "p_out": p_out, "pump_in": pin,
               "pump_out": pout, "can": (1230.0, yf + 48.0, 345.0)}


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


def clip(D, g, mname, P, d, n, cdir, side=1.0, name=None, part_tab=None):
    """A P-clip (aluminium, lined) round a cable or hose of diameter d whose
    centre is P running along cdir, its ear bolted (M5) on a weld-on tab on
    member mname whose face normal is n, standing on a spacer when the cable
    is further off the tab than the clip reaches."""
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
    tab(D, g, TB, mname, hole, n, [hb], hole_a=(ha,), name=name)
    CP = f"P-clip {d:.0f} mm"
    if CP not in D.parts:
        D.part(CP, "aluminum_6061_t6", bought(
            "HellermannTyton", f"ALU series P-clip for {d:.0f} mm "
            "(ALU13C 211-15130 is the 17.5 mm one), the set on the car",
            None, "https://www.hellermanntyton.co.uk/products/alu13c/"
            "211-15130", "aluminium with a chloroprene liner, 8.4 g each "
            "(ALU13C); one part holds the set (each clip is placed at its "
            "own pose), so its mass is n x 8.4 g by override",
            verified=d < 18))
        D.parts[CP]["per_unit_g"] = 8.4 if d < 18 else 12.0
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
                     rect(-6.5, 6.5, b0, b1), CLIP_T,
                     [(0.0, 0.0, HOLE["M5"])]))
    grip = CLIP_T + gap + TAB_T
    if gap > 0.3:
        SP = "Spacer 10 (harness clips)"
        if SP not in D.parts:
            D.part(SP, "aluminum_6061_t6", made("turned", "6061 bar, "
                   "drilled 5.5, cut to length; drawing"), drawing=True)
        D.body(SP, cyl(f"spacer {len(D.parts[SP]['bodies'])}", hole,
                       hole - n * gap, 5.0, HOLE["M5"] / 2))
    D.bolt(hole + n * CLIP_T, -n, grip, why=f"P-clip on {mname}")
    return hole


# ---------------------------------------------------------------------------
def safety(D, g):
    """The master switches, the side shutdown buttons, the TSAL and the
    brake light, each on its weld-on tabs."""
    out = {}
    # --- master switches (T 11.2): right side, next to the main hoop ------
    MS = "Master switch panel"
    D.part(MS, "aluminum_6061_t6", made("sheet", "3 mm 6061, laser-cut, "
           "the red/orange fields and the markings on it"),
           sheet={"material": "aluminum_6061_t6", "gauge": "3mm"})
    TB = "Master switch panel tabs (frame weld-on)"
    D.part(TB, "steel", made("sheet", "3 mm steel"),
           sheet={"material": "steel", "gauge": "3mm"})
    n = (0.0, -1.0, 0.0)
    t1 = tab(D, g, TB, "Main hoop", (1153.0, -295.0, 470.0), n, [-24.0],
             hole_a=(-12.0, 12.0), name="tab main hoop")
    t2 = tab(D, g, TB, "Rear upper rail R", (1265.0, -290.0, 368.0), n,
             [24.0], hole_a=(0.0,), name="tab rear upper rail")
    yp = float(min(t1["o"][1], t2["o"][1]))      # the panel's inner face
    x0, x1, z0, z1 = 1170.0, 1340.0, 382.0, 522.0
    sw = [("TSMS", 1228.0, 475.0), ("LVMS", 1298.0, 475.0)]
    jacks = [("TSMP +", 1220.0, 412.0), ("TSMP -", 1260.0, 412.0),
             ("GND", 1300.0, 412.0)]
    holes = [(float(h[2]) - z0, float(h[0]) - x0, HOLE["M5"])
             for h in t1["holes"] + t2["holes"]]
    for nm, x, z in sw:
        holes.append((z - z0, x - x0, 24.0))
        holes += [(z - z0, x - 30.0 - x0, HOLE["M4"]),
                  (z - z0, x + 30.0 - x0, HOLE["M4"])]
    for nm, x, z in jacks:
        holes.append((z - z0, x - x0, 12.0))
    # plane y = yp, extruded -y (outboard): u = z, v = -x... use u=x, v=z:
    # n = x cross z = -y
    D.body(MS, plate("panel", (x0, yp, z0), (1, 0, 0), (0, 0, 1),
                     rect(0, x1 - x0, 0, z1 - z0), 3.0,
                     [(b, a, d) for a, b, d in holes]))
    yo = yp - 3.0
    SP = "Spacer 10 (master switch panel)"
    for i, t_ in enumerate((t1, t2)):
        gap = float(t_["o"][1]) - yp
        if gap > 0.3:
            if SP not in D.parts:
                D.part(SP, "aluminum_6061_t6", made("turned", "6061 bar, "
                       "drilled 5.5; drawing"), drawing=True)
            for h in t_["holes"]:
                D.body(SP, cyl(f"spacer {i} {h[0]:.0f}",
                               (h[0], float(t_["o"][1]), h[2]),
                               (h[0], yp, h[2]), 5.0, HOLE["M5"] / 2))
        for h in t_["holes"]:
            D.bolt((h[0], yo, h[2]), (0, 1, 0), 3.0 + max(gap, 0.0)
                   + t_["t"], why=f"master switch panel to its tab on "
                   f"{t_['member']}")
    SWP = "Battery isolator (Hella 6EK 002 843-052)"
    D.part(SWP, "plastic_white", bought(
        "HELLA", "6EK 002 843-052 (battery master switch, removable red "
        "key)", None, "https://www.hella.co.nz/", "12/24 V, 150 A "
        "continuous, 24 mm mounting hole; envelope ESTIMATED (no drawing): "
        "front plate 64 x 50 x 4, the key 50 wide, the body dia 50 x 55",
        verified=False), mass_g=160.0)
    D.parts[SWP]["occurrences"] = [(0.0, 0.0, 0.0),
                                   (sw[1][1] - sw[0][1], 0.0, 0.0)]
    for nm, x, z in sw[:1]:
        pn = SWP
        D.body(pn, plate(f"{nm} front plate", (x - 34.0, yo, z - 25.0),
                         (1, 0, 0), (0, 0, 1), rect(0, 68.0, 0, 50.0), 4.0,
                         [(4.0, 25.0, HOLE["M4"]), (64.0, 25.0, HOLE["M4"])]))
        D.body(pn, box(f"{nm} key (50 wide)", (x - 25.0, x + 25.0),
                       (yo - 34.0, yo - 4.0), (z - 6.0, z + 6.0)))
        D.body(pn, cyl(f"{nm} body", (x, yp, z), (x, yp + 55.0, z), 25.0))
    for nm, x, z in sw:
        for dx in (-30.0, 30.0):
            D.bolt((x + dx, yo - 4.0, z), (0, 1, 0), 4.0 + 3.0, size="M4",
                   why=f"{nm} to the panel")
    TJ = "TS measuring point socket (4 mm, shrouded)"
    D.part(TJ, "plastic_white", bought(
        "Staubli", "SLB4-F/N (4 mm shrouded panel socket)", None, None,
        "envelope ESTIMATED: dia 12 through the panel, 30 long; EV 4.7: "
        "two TSMPs and a GND socket next to the master switches",
        verified=False), mass_g=36.0)
    for nm, x, z in jacks:
        D.body(TJ, cyl(nm, (x, yo - 8.0, z), (x, yp + 22.0, z), 6.0))
        D.joint("clamp", (TJ, (x, yp - 1.5, z), "cylinder", 6.0, None),
                (MS, (x, yp - 1.5, z), "cylinder", 6.0, None),
                f"{nm} socket held in the panel by its nut")
    out["master_switches"] = {nm: [x, float(yo), z] for nm, x, z in sw}
    # --- side shutdown buttons (T 11.4.3): on the main hoop's legs behind
    # the driver, at about head height; left built, right mirrored --------
    SB = "Side shutdown button panel"
    D.part(SB, "aluminum_6061_t6", made("sheet", "3 mm 6061"), mirror=True,
           sheet={"material": "aluminum_6061_t6", "gauge": "3mm"})
    TS_ = "Side shutdown button tabs (frame weld-on)"
    D.part(TS_, "steel", made("sheet", "3 mm steel"), mirror=True,
           sheet={"material": "steel", "gauge": "3mm"})
    tb = tab(D, g, TS_, "Main hoop", (1153.0, 245.0, 700.0), (0, 1, 0),
             [-24.0], hole_a=(-12.0, 12.0), name="side button tab")
    yp = float(tb["o"][1])
    bx, bz = 1212.0, 700.0
    hs = [(float(h[0]), float(h[2])) for h in tb["holes"]]
    px0, px1, pz0, pz1 = 1168.0, 1245.0, 660.0, 740.0
    D.body(SB, plate("panel", (px0, yp + 3.0, pz0), (1, 0, 0), (0, 0, 1),
                     rect(0, px1 - px0, 0, pz1 - pz0), 3.0,
                     [(x - px0, z - pz0, HOLE["M5"]) for x, z in hs]
                     + [(bx - px0, bz - pz0, 22.5)]))
    for x, z in hs:
        D.bolt((x, yp + 3.0, z), (0, -1, 0), 3.0 + tb["t"], both=True,
               why="side shutdown button panel to its tab")
    EB = "Shutdown button 45 mm (Eaton M22-PVT45P-MPI + M22-A + M22-K01)"
    D.part(EB, "plastic_white", bought(
        "Eaton", "M22-PVT45P-MPI with M22-A and M22-K01", 45.0 + 40.0,
        "https://uk.farnell.com/", "45 mm turn-to-release head (43-45 g) "
        "and its contact block; envelope from the M22 family"),
        mirror=True, mass_g=85.0)
    D.body(EB, cyl("head", (bx, yp + 3.0, bz), (bx, yp + 28.0, bz), 22.5))
    D.body(EB, cyl("contact block", (bx, yp + 3.0 - 3.0, bz),
                   (bx, yp - 42.0, bz), 15.0))
    D.body(EB, cyl("bezel through the panel", (bx, yp, bz),
                   (bx, yp + 3.0, bz), 11.25))
    D.joint("clamp", (EB, (bx, yp + 1.5, bz), "cylinder", 11.25, None),
            (SB, (bx, yp + 1.5, bz), "cylinder", 11.25, None),
            "the button held in the panel by its M22-A adapter", mirror=True)
    out["side_buttons"] = [[bx, float(yp + 28.0), bz],
                           [bx, -float(yp + 28.0), bz]]
    # --- TSAL (EV 4.10.7): behind the main hoop's top, inside the RPE ----
    TL = "TSAL"
    D.part(TL, "petg", made("printed", "PETG housing, a polycarbonate "
           "lens; the LED board bought to the team's drawing"),
           print_process=("fdm", "petg"))
    TT = "TSAL tab (frame weld-on)"
    D.part(TT, "steel", made("sheet", "3 mm steel"),
           sheet={"material": "steel", "gauge": "3mm"})
    # on a tab behind the top bar where it is straight and clear of the
    # node its V and braces leave from (at y 0 they hid it from every side;
    # under the bar at y 100 the tab sat in the bar's bend): a vertical
    # lamp, its top 22 mm under the hoop's top (EV 4.10.7)
    tb = tab(D, g, TT, "Main hoop", (1153.0, 80.0, 1116.0), (1, 0, 0),
             [-26.0], hole_a=(-15.0, 15.0), name="TSAL tab")
    xp = float(tb["o"][0])
    hs = [(float(h[1]), float(h[2])) for h in tb["holes"]]
    zc = 1094.0
    D.body(TL, plate("base", (xp, 50.0, zc - 26.0), (0, 1, 0), (0, 0, 1),
                     rect(0, 60.0, 0, 36.0), 6.0,
                     [(y - 50.0, z - (zc - 26.0), 5.0)
                      for y, z in hs]))
    lc = (xp + 6.0 + 22.0, 80.0)
    D.body(TL, cyl("lamp", (lc[0], lc[1], zc - 17.0),
                   (lc[0], lc[1], zc + 17.0), 22.0))
    for y, z in hs:
        D.bolt((xp - tb["t"], y, z), (1, 0, 0), tb["t"], nut=False,
               length=8, why="TSAL to its tab (tapped base)")
    out["tsal"] = {"centre": [lc[0], lc[1], zc], "r": 22.0, "axis": "z",
                   "half_h": 17.0, "z": [zc - 17.0, zc + 17.0]}
    # --- brake light (T 6.3): rear, on the centre line --------------------
    BL = "Brake light (Hella 2DA 980 887-411, 24 V)"
    D.part(BL, "plastic_white", bought(
        "HELLA", "2DA 980 887-411", None, None, "24 V slimline LED stop "
        "lamp; envelope ESTIMATED 150 x 30 x 25 mm, lit area 140 x 18 "
        "assumed (not confirmed >= 15 cm2)", verified=False), mass_g=120.0)
    tb = tab(D, g, TT, "Rear top", (1716.0, 0.0, 330.0), (1, 0, 0), [-26.0],
             hole_a=(-40.0, 40.0), name="brake light tab")
    xp = float(tb["o"][0])
    hs = [(float(h[1]), float(h[2])) for h in tb["holes"]]
    zb = hs[0][1]
    D.body(BL, plate("bracket", (xp, -55.0, zb - 10.0), (0, 1, 0),
                     (0, 0, 1), rect(0, 110.0, 0, 20.0), 3.0,
                     [(y + 55.0, z - (zb - 10.0), HOLE["M5"])
                      for y, z in hs]))
    D.body(BL, box("lamp", (xp + 3.0, xp + 28.0), (-75.0, 75.0),
                   (zb - 50.0, zb - 20.0)))
    D.body(BL, box("lamp neck", (xp + 3.0, xp + 8.0), (-20.0, 20.0),
                   (zb - 20.0, zb - 10.0)))
    for y, z in hs:
        D.bolt((xp + 3.0, y, z), (-1, 0, 0), 3.0 + tb["t"],
               why="brake light to its tab")
    out["brake_light"] = {"x": [xp + 3.0, xp + 28.0], "y": [-75.0, 75.0],
                          "z": [zb - 50.0, zb - 20.0]}
    return out


# ---------------------------------------------------------------------------
QR = {"vendor": "XAP", "pn": "ME0001 (quick release, 3 points)",
      "d": 64.0, "l": 57.7, "mass_g": 115.0, "pcd": 50.8, "bolt_d": 6.0,
      "url": "https://store.xap.fr/en/1267-quick-release-xap-3-points.html"}
M22 = {"head_d": 30.0, "head_l": 12.0, "block_d": 26.0, "block_l": 45.0}


def dash(D, g, st):
    """The display over the front hoop's top bar, the switch panel right
    of the wheel (the cockpit shutdown button and the TS buttons and
    lights), the quick release."""
    out = {}
    # --- display: AiM MXS 1.3 Strada on a bracket on two tabs ---------------
    TB = "Dash tabs (frame weld-on)"
    D.part(TB, "steel", made("sheet", "3 mm steel"),
           sheet={"material": "steel", "gauge": "3mm"})
    hs = []
    for y in (45.0, -45.0):
        tb = tab(D, g, TB, "Front hoop", (161.0, y, 605.0), (1, 0, 0),
                 [26.0], name=f"display tab y {y:.0f}")
        hs.append(tb)
    xp = float(hs[0]["o"][0])
    DB = "Display bracket"
    D.part(DB, "aluminum_6061_t6", made("sheet", "3 mm 6061"),
           sheet={"material": "aluminum_6061_t6", "gauge": "3mm"})
    zh = float(hs[0]["holes"][0][2])
    dz0, dz1 = zh - 12.0, zh + 52.0
    DSP = "Display (AiM MXS 1.3 Strada)"
    dw, dh, dd = 169.4, 97.0, 23.0
    dzc = zh + 30.0
    ins = [(y, dzc) for y in (-60.0, 60.0)]
    D.body(DB, plate("bracket", (xp, -75.0, dz0), (0, 1, 0), (0, 0, 1),
                     rect(0, 150.0, 0, dz1 - dz0), 3.0,
                     [(float(t_["holes"][0][1]) + 75.0, zh - dz0,
                       5.0) for t_ in hs]
                     + [(y + 75.0, z - dz0, HOLE["M4"]) for y, z in ins]))
    for t_ in hs:
        h = t_["holes"][0]
        D.bolt((xp - t_["t"], h[1], h[2]), (1, 0, 0), t_["t"] + 3.0,
               nut=False, length=8, why="display bracket to its tab on the "
               "front hoop (the bracket tapped M5 at its bosses)")
    D.part(DSP, "plastic_white", bought(
        "AiM Tech", "MXS 1.3 Strada (CAN kit XA3MXSST12A010)", 480.0,
        "https://www.aim-sportline.com/en/products/mxs-strada/",
        "169.4 x 97 x 23 mm, 480 g (catalogue); envelope, two M4 inserts "
        "on its back assumed"), mass_g=480.0)
    D.body(DSP, plate("display", (xp + 7.0, -dw / 2, dzc - dh / 2),
                      (0, 1, 0), (0, 0, 1), rect(0, dw, 0, dh), dd,
                      [(y + dw / 2, z - (dzc - dh / 2), 4.0)
                       for y, z in ins]))
    for y, z in ins:
        D.bolt((xp, y, z), (1, 0, 0), 3.0 + 4.0, size="M4", nut=False,
               length=12, why="display to its bracket through a 4 mm "
               "spacer (its inserts)")
        D.body(DB, cyl(f"spacer y {y:.0f}", (xp + 3.0, y, z),
                       (xp + 7.0, y, z), 4.5, HOLE["M4"] / 2))
    out["display"] = {"x": [xp + 7.0, xp + 7.0 + dd], "y": [-dw / 2, dw / 2],
                      "z": [dzc - dh / 2, dzc + dh / 2]}
    # --- switch panel right of the wheel --------------------------------------
    SPN = "Dash switch panel"
    D.part(SPN, "aluminum_6061_t6", made("sheet", "3 mm 6061"),
           sheet={"material": "aluminum_6061_t6", "gauge": "3mm"})
    tb = tab(D, g, TB, "Front hoop", (161.0, -245.0, 435.0), (0, 1, 0),
             [26.0], hole_a=(-15.0, 15.0), name="switch panel tab",
             b_hint=(1, 0, 0))
    yp = float(tb["o"][1])
    hz = [(float(h[0]), float(h[2])) for h in tb["holes"]]
    px0, px1, pz0, pz1 = 180.0, 308.0, 408.0, 530.0
    items = [("Cockpit shutdown button (Eaton M22-PV + M22-A + M22-K01)",
              200.0, 505.0, 38.0, "M22-PV (38 mm, pull to release; cat. "
              "216876)", 39.0 + 40.0),
             ("TS on button (Eaton M22-DG-G + M22-A + M22-K10)", 240.0,
              505.0, 30.0, "M22-DG-G + M22-A + M22-K10", 50.0),
             ("Ready-to-drive button (Eaton M22-DG-W + M22-A + M22-K10)",
              240.0, 465.0, 30.0, "M22-DG-W + M22-A + M22-K10", 50.0),
             ("AMS indicator (Eaton M22-L-R + M22-LED230-R)", 200.0, 465.0,
              30.0, "M22-L-R with an LED element", 40.0),
             ("IMD indicator (Eaton M22-L-R + M22-LED230-R)", 200.0, 445.0,
              30.0, "M22-L-R with an LED element", 40.0),
             ("TS off indicator (Eaton M22-L-G + M22-LED230-G)", 240.0,
              445.0, 30.0, "M22-L-G with an LED element", 40.0),
             ("Ready-to-drive sound (Mallory PK-20A35EW-24VQ)", 268.0,
              490.0, 28.0, "PK-20A35EW-24VQ", 8.4)]
    pos = {0: (225.0, 505.0), 1: (262.0, 505.0), 2: (262.0, 470.0),
           3: (225.0, 470.0), 4: (225.0, 435.0), 5: (262.0, 435.0),
           6: (292.0, 470.0)}
    items = [(nm, pos[i][0], pos[i][1], d, pn, m)
             for i, (nm, x, z, d, pn, m) in enumerate(items)]
    holes = [(x - px0, z - pz0, HOLE["M5"]) for x, z in hz]
    for nm, x, z, d, pn, m in items:
        holes.append((x - px0, z - pz0, 22.5 if d >= 30 else 21.0))
    D.body(SPN, plate("panel", (px0, yp, pz0), (0, 0, 1), (1, 0, 0),
                      rect(0, pz1 - pz0, 0, px1 - px0), 3.0,
                      [(b, a, d) for a, b, d in holes]))
    for x, z in hz:
        D.bolt((x, yp + 3.0, z), (0, -1, 0), 3.0 + tb["t"],
               why="dash switch panel to its tab on the front hoop")
    for nm, x, z, d, pn, m in items:
        vend = "Mallory Sonalert" if "Mallory" in nm else "Eaton"
        D.part(nm, "plastic_white", bought(vend, pn, m, None,
               "envelope from the M22 family (30 mm bezel, 22.5 mm hole)"
               if vend == "Eaton" else "dia 28 x 25.2, 95 dB at 30 cm",
               verified=vend != "Eaton" or "PV" in pn), mass_g=m)
        hd = d / 2.0
        D.body(nm, cyl("head", (x, yp + 3.0, z), (x, yp + 3.0 + 12.0, z),
                       hd))
        D.body(nm, cyl("body", (x, yp, z), (x, yp - (45.0 if vend ==
                                                    "Eaton" else 22.0), z),
                       13.0 if vend == "Eaton" else 10.0))
        rr = 11.25 if d >= 30 else 10.5
        D.body(nm, cyl("through the panel", (x, yp, z), (x, yp + 3.0, z),
                       rr))
        D.joint("clamp", (nm, (x, yp + 1.5, z), "cylinder", rr, None),
                (SPN, (x, yp + 1.5, z), "cylinder", rr, None),
                "held in the panel by its fixing adapter / nut")
    out["switch_panel"] = {"cockpit_button": [200.0, yp + 15.0, 505.0],
                           "cockpit_button_d": 38.0}
    # --- quick release ---------------------------------------------------------
    W, u1 = st["W"], st["u1"]
    import fs_controls as C
    t = C.WHEEL_PLATE_T
    a0 = t / 2.0
    QRP = "Steering quick release (XAP ME0001)"
    D.part(QRP, "aluminum_7075_t6", bought(
        QR["vendor"], QR["pn"], QR["mass_g"], QR["url"],
        "7075-T6, dia 64 x 57.7, 3 x 6 mm on 50.8 PCD; envelope"),
        mass_g=QR["mass_g"])
    c0 = (W[0] + a0 * u1[0], 0.0, W[1] + a0 * u1[1])
    c1 = (W[0] + (a0 + QR["l"]) * u1[0], 0.0, W[1] + (a0 + QR["l"]) * u1[1])
    D.body(QRP, plate("hub", c0, (0, 1, 0), (-u1[1], 0, u1[0]),
                      [(32.0 * math.cos(k * math.pi / 18),
                        32.0 * math.sin(k * math.pi / 18))
                       for k in range(36)], QR["l"],
                      [(C.QR_PCD / 2 * math.cos(a), C.QR_PCD / 2
                        * math.sin(a), 6.0) for a in C.QR_BOLT_ANGLES]))
    # three M6 from the wheel's face through its centre plate into the
    # quick release's threads
    vv = np.array([-u1[1], 0.0, u1[0]])
    for a in C.QR_BOLT_ANGLES:
        hp = (np.array([W[0], 0.0, W[1]]) - np.array([u1[0], 0.0, u1[1]])
              * (t / 2.0) + C.QR_PCD / 2 * (math.cos(a) * np.array(
                  [0.0, 1.0, 0.0]) + math.sin(a) * vv))
        D.bolt(hp, (u1[0], 0.0, u1[1]), t, size="M6", nut=False,
               length=16, why="steering wheel to its quick release")
    D.joint("clip", (QRP, c1, "plane", None, None),
            ({"ext": ["Cockpit (car)", "Steering column"]}, c1, "plane",
             None, None), "the quick release's hub on the column's spline")
    out["quick_release"] = {"from": c0, "to": c1}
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
                      3.0, [(x - bx0, z - tz - 3.0, HOLE["M4"])
                            for x, z in sh]
                      + [(sx - bx0, sz - tz - 3.0, 10.0) for sx, sz in
                         (s1, s2)]))
    D.body(APB, plate("foot", (bx0, yb - 30.0, tz), (1, 0, 0), (0, 1, 0),
                      rect(0, piv[0] - 26.0 - bx0, 0, 30.0), 3.0,
                      [(x - bx0, y - (yb - 30.0), HOLE["M5"])
                       for x, y in fh]))
    for x, y in fh:
        D.bolt((x, y, tz + 3.0), (0, 0, -1), 3.0 + C.TRAY_T,
               why="APPS bracket to the pedal tray")
    VS = "APPS sensor (Variohm Euro-XPD-2832-836-214-911-00)"
    D.part(VS, "plastic_white", bought(
        "Variohm EuroSensor", "Euro-XPD-2832-836-214-911-00", 40.0,
        "https://media.distrelec.com/", "Hall, redundant outputs (one "
        "rising, one falling: T 11.8.6), dia 28 body, 42 flange, 8 mm "
        "D-shaft; mass ESTIMATED", verified=True), mass_g=40.0,
        occurrences=[(0.0, 0.0, 0.0), (s2[0] - s1[0], 0.0, s2[1] - s1[1])])
    for k, (sx, sz) in enumerate((s1,)):
        yb0 = yb - 3.0
        D.body(VS, plate(f"APPS {k + 1} flange", (sx, yb0, sz), (1, 0, 0),
                         (0, 0, 1), [(21.0 * math.cos(a), 21.0 * math.sin(a))
                                     for a in np.linspace(0, 2 * math.pi, 37)
                                     [:-1]], 3.0, [(-16.0, 0.0, 4.0),
                                                   (16.0, 0.0, 4.0)]))
        D.body(VS, cyl(f"APPS {k + 1} body", (sx, yb0 - 3.0, sz),
                       (sx, yb0 - 25.0, sz), 14.0))
    for k, (sx, sz) in enumerate((s1, s2)):
        for dx in (-16.0, 16.0):
            D.bolt((sx + dx, yb, sz), (0, -1, 0), 3.0, size="M4", nut=False,
                   length=6, why=f"APPS {k + 1} to its bracket (into the "
                   "flange's threads)")
    # the stop: an M6 bolt in a block ahead of the arm
    ST = "Accelerator stop block"
    D.part(ST, "aluminum_6061_t6", made("machined", "6061 block; drawing"),
           drawing=True)
    sx0 = piv[0] - 48.0
    D.body(ST, plate("block", (sx0 - 20.0, C.THROTTLE_Y - 15.0, tz),
                     (1, 0, 0), (0, 1, 0), rect(0, 20.0, 0, 30.0), 22.0,
                     []))
    D.body(ST, plate("foot", (sx0 - 40.0, C.THROTTLE_Y - 15.0, tz),
                     (1, 0, 0), (0, 1, 0), rect(0, 20.0, 0, 30.0), 3.0,
                     [(10.0, 15.0, HOLE["M5"])]))
    D.bolt((sx0 - 30.0, C.THROTTLE_Y, tz + 3.0), (0, 0, -1),
           3.0 + C.TRAY_T, why="stop block to the tray")
    # BSE: two pressure sensors in a manifold block on the tray (each
    # circuit's line tees through it)
    MB = "BSE manifold block"
    D.part(MB, "aluminum_6061_t6", made("machined", "6061, ported for "
           "-3AN and M10x1; drawing"), drawing=True)
    mx0, mx1, my0, my1 = -505.0, -465.0, 125.0, 160.0
    mz1 = tz + 30.0
    D.body(MB, plate("block", (mx0, my0, tz), (1, 0, 0), (0, 1, 0),
                     rect(0, mx1 - mx0, 0, my1 - my0), 30.0,
                     [(10.0, 17.5, 10.0), (30.0, 17.5, 10.0)]))
    D.body(MB, plate("foot", (mx0 - 18.0, my0, tz), (1, 0, 0), (0, 1, 0),
                     rect(0, 18.0, 0, my1 - my0), 3.0,
                     [(9.0, 17.5, HOLE["M5"])]))
    D.body(MB, plate("foot 2", (mx1, my0, tz), (1, 0, 0), (0, 1, 0),
                     rect(0, 18.0, 0, my1 - my0), 3.0,
                     [(9.0, 17.5, HOLE["M5"])]))
    for x in (mx0 - 9.0, mx1 + 9.0):
        D.bolt((x, my0 + 17.5, tz + 3.0), (0, 0, -1), 3.0 + C.TRAY_T,
               why="BSE manifold to the tray")
    BS = "Brake pressure sensor (TE XPM10)"
    D.part(BS, "steel", bought(
        "TE Connectivity", "XPM10 (M10x1, 0-200 bar)", 20.0,
        "https://www.mouser.com/datasheet/2/418/7/ENG_DS_XPM10_A5-2075561."
        "pdf", "flush-diaphragm M10x1; an inline amplifier in the harness; "
        "envelope dia 19 x 45 (hex and connector) ESTIMATED; the part is "
        "the pair"), mass_g=40.0)
    D.parts[BS]["source"].pop("catalogue_mass_g", None)
    for k, x in enumerate((mx0 + 10.0, mx0 + 30.0)):
        D.joint("clamp", (BS, (x, my0 + 17.5, mz1 - 5.0), "cylinder", 5.0,
                          None),
                (MB, (x, my0 + 17.5, mz1 - 5.0), "cylinder", 5.0, None),
                f"BSE {k + 1} screwed into the manifold (M10x1)")
        D.body(BS, cyl(f"BSE {k + 1} thread", (x, my0 + 17.5, mz1 - 10.0),
                       (x, my0 + 17.5, mz1), 5.0))
        D.body(BS, cyl(f"BSE {k + 1} body", (x, my0 + 17.5, mz1),
                       (x, my0 + 17.5, mz1 + 45.0), 9.5))
    return {"apps_bracket_y": yb}


# ---------------------------------------------------------------------------
def harness(D, g, info):
    """The HV and LV harness as swept paths with their real sections,
    clipped to the frame; the orange HV cables (EV 4.5.8) in glands where
    they pass a wall; the coolant hoses."""
    C = SC.CABLE
    e = D._enc
    # --- HV DC: the TSAC's connector (left wall) to the enclosure --------------
    plug = "HV connector plug (TE HVA280, 2-pole, HVIL)"
    D.part(plug, "plastic_white", bought(
        "TE Connectivity", "4-2103177-1 (HVA280 2-position plug, shunted "
        "HVIL)", None, None, "envelope ESTIMATED 50 x 35 x 40 mm",
        verified=False), mass_g=90.0)
    import fs_accumulator as A
    # the TSAC's HV connector: fs_accumulator.electrical_items' (its outer
    # face at the left wall's YO + 25)
    hx0, hx1 = A.XW0 + 15.0, A.XW0 + 75.0
    hy = A.YO + 25.0
    hz = A.Z_FLOOR + 65.0
    D.body(plug, box("plug", (hx0 + 1.0, hx1 - 1.0), (hy, hy + 31.0),
                     (hz - 20.0, hz + 20.0)))
    D.joint("clip", (plug, ((hx0 + hx1) / 2, hy, hz), "plane", None,
                     (0, -1, 0)),
            ({"ext": ["Accumulator", "TSAC box", "TSAC open",
                      "TSAC HV connector (TE HVA280 header)"]},
             ((hx0 + hx1) / 2, hy, hz), "plane", None, (0, 1, 0)),
            "the plug latched on the TSAC's HV connector (HVIL)")
    for k, dz in enumerate((-15.0, 15.0)):
        z = hz + dz
        y0 = hy + 15.5 + 8.0 * (k * 2 - 1)
        yw = 178.0 - 12.0 * k           # through the enclosure's rear wall
        pts = [(hx0 + 1.0, y0, z), (1196.0, y0, z), (1162.0, yw + 26.0, z),
               (e["x1"] + 8.0, yw, z), (INV_X[1] - 1.5, yw, z)]
        D.route(f"HV DC {'+-'[k]}", "hv", pts, C["hv_dc_16"]["od_mm"],
                part="HV DC cables (Coroplast 9-2611 16 mm2)", mirror=False,
                source=bought("Coroplast", "9-2611 (FHLR2GCB2G 16 mm2, "
                              "orange, shielded)", None, None,
                              "OD 10.2; kg/m ESTIMATED (Coroplast gives "
                              "none)"), material="copper",
                kg_m=C["hv_dc_16"]["kg_m"])
        D._enc_wall_holes["rear"].append((yw, z,
                                          C["hv_dc_16"]["od_mm"] + 2.0))
        cp = "HV DC cables (Coroplast 9-2611 16 mm2)"
        D.joint("clamp", (cp, pts[-1], "plane", None, None),
                ("AMK 2WD inverter", pts[-1], "plane", None, (1, 0, 0)),
                f"HV DC {'+-'[k]} on the inverter's DC terminal (lug)")
    # --- phase cables to the rear motor (left; the right mirrored) -------------
    ph = C["hv_phase"]
    pts = [(INV_X[1] - 1.5, 140.0, 105.0), (1128.0, 140.0, 105.0),
           (1190.0, 140.0, 103.0), (1192.0, 225.0, 101.0),
           (1225.0, 258.0, 100.0), (1300.0, 262.0, 104.0),
           (1420.0, 262.0, 118.0), (1462.0, 320.0, 135.0),
           (1478.0, 380.0, 160.0), (1505.0, 420.0, 190.0),
           (1512.0, 432.0, 196.0)]
    D.route("phase cable rear L", "hv", pts, ph["od_mm"],
            part="Phase cables (AMK motor cable, orange)", mirror=True,
            source=bought("AMKmotion", "motor cable 3 x 4 mm2 + PE, "
                          "shielded, orange (with the RACING KIT motor)",
                          None, None, "OD and kg/m ESTIMATED"),
            material="copper", kg_m=ph["kg_m"])
    D._enc_wall_holes["rear"].append((140.0, 104.5, ph["od_mm"] + 4.0))
    D._enc_wall_holes["rear"].append((-140.0, 104.5, ph["od_mm"] + 4.0))
    PC = "Phase cables (AMK motor cable, orange)"
    D.joint("clamp", (PC, pts[0], "plane", None, None),
            ("AMK 2WD inverter", pts[0], "plane", None, (1, 0, 0)),
            "the rear phase cable on its inverter's terminals", mirror=True)
    # --- front phase cables: out of the enclosure's side, through the
    # front plate into a conduit along the cockpit's side (left; mirrored)
    xf = D._front["x"]
    pts = [(830.0, 191.0, 180.0), (830.0, e["yo"] + 14.0, 180.0),
           (800.0, 238.0, 180.0), (xf + 10.0, 242.0, 180.0),
           (xf - 30.0, 242.0, 180.0), (690.0, 248.0, 240.0),
           (640.0, 244.0, 342.0), (300.0, 236.0, 345.0),
           (250.0, 222.0, 332.0), (195.0, 212.0, 300.0),
           (190.0, 208.0, 200.0), (130.0, 205.0, 188.0),
           (45.0, 205.0, 186.0), (36.0, 250.0, 186.0),
           (28.0, 320.0, 188.0), (24.0, 400.0, 192.0), (22.0, 446.0, 196.0)]
    D.route("phase cable front L", "hv", pts, ph["od_mm"],
            part="Phase cables (AMK motor cable, orange)", mirror=True,
            material="copper", kg_m=ph["kg_m"])
    D._enc_wall_holes["left"].append((830.0, 180.0, ph["od_mm"] + 2.0))
    D._enc_wall_holes["right"].append((830.0, 180.0, ph["od_mm"] + 2.0))
    D.joint("clamp", (PC, pts[0], "plane", None, None),
            ("AMK 2WD inverter", pts[0], "plane", None, (0, 1, 0)),
            "the front phase cable on its inverter's terminals", mirror=True)
    qf, _ = on_route(pts, ENC["x"][0] - 1.75)
    D._front["pass"] += [(float(qf[1]), float(qf[2]), 20.0),
                         (-float(qf[1]), float(qf[2]), 20.0)]
    # the conduit in the cockpit (T 4.8.1: TS wiring behind two layers):
    # PVC-sheathed steel flexible conduit, metal toward the cable, the
    # insulator toward the driver
    xg = ENC["x"][0] - 1.0            # into the front plate, past its FR4
    q, _ = on_route(pts, xg + 1e-6)
    cpts = [tuple(q)] + [p for p in pts[4:12]] + [(65.0, 205.0, 186.5)]
    qm = q - np.array([1.0, 0.0, 0.0]) * 0.75     # mid-FR4
    D.joint("clamp", ("TS conduit (Flexicon FPAS16)", tuple(qm),
                      "cylinder", 10.0, None),
            ("TS bay front plate insulator (FR4)", tuple(qm), "cylinder",
             10.0, None), "the conduit in its gland on the front plate",
            mirror=True)
    D.route("TS conduit front L", "conduit", cpts, 20.0, wall=2.6,
            bend_r=2.0 * ph["od_mm"],
            part="TS conduit (Flexicon FPAS16)", mirror=True,
            source=bought("Flexicon", "FPAS16 (PVC-covered galvanised steel "
                          "flexible conduit, 16 mm)", None, None,
                          "OD 20.5 ESTIMATED; 0.25 kg/m ESTIMATED",
                          verified=False), material="steel", kg_m=0.25)
    # --- LV trunk: LV plate -> forward along the right side -> dash, pedals
    lv = C["lv_trunk"]
    zt = D._lid_top + 30.0
    pts = [(1000.0, -200.0, 245.0), (1000.0, -224.0, 245.0),
           (900.0, -238.0, 300.0), (760.0, -268.0, 300.0),
           (640.0, -268.0, 300.0), (560.0, -240.0, 302.0),
           (300.0, -240.0, 306.0), (272.0, -215.0, 320.0),
           (230.0, -210.0, 380.0), (205.0, -212.0, 398.0)]
    # (the harness is one part: its rear trunk's clamp in the VCU holds it)
    D.route("LV trunk front", "lv", pts, lv["od_mm"],
            part="LV harness", mirror=False,
            source=bought("TE Connectivity (Raychem)", "DR-25 sleeve over "
                          "FLRY-B 0.5-1.5 mm2 cores (the team's harness)",
                          None, None, "OD and kg/m ESTIMATED"),
            material="copper", kg_m=lv["kg_m"])
    br = C["lv_branch"]
    for nm, p2 in (("LV to the display", [(205.0, -212.0, 398.0),
                                          (200.0, -150.0, 560.0),
                                          (200.0, -60.0, 600.0)]),
                   ("LV to the pedals", [(205.0, -212.0, 398.0),
                                         (150.0, -200.0, 420.0),
                                         (-300.0, -195.0, 420.0),
                                         (-420.0, -158.0, 300.0),
                                         (-424.0, -158.0, 130.0),
                                         (-424.0, -158.0, 96.0),
                                         (-424.0, -142.0, 96.0)])):
        D.route(nm, "lv", p2, br["od_mm"], part="LV harness", mirror=False,
                material="copper", kg_m=br["kg_m"])
    # LV rear: LV plate -> through the firewall -> master switches,
    # TSAC LV connector, TSAL, side buttons, brake light
    pts = [(1087.5, -100.0, 245.0), (1105.0, -100.0, 245.0),
           (1125.0, -150.0, zt + 20.0),
           (1160.0, -165.0, 275.0), (1195.0, -215.0, 300.0),
           (1240.0, -265.0, 330.0), (1250.0, -265.0, 410.0),
           (1288.0, -238.0, 460.0), (1288.0, -246.0, 475.0)]
    D.joint("clamp", ("LV harness", pts[0], "plane", None, None),
            ("VCU (AEM VCU200)", pts[0], "plane", None, (1, 0, 0)),
            "the LV rear trunk in the VCU's connectors")
    D.route("LV rear trunk", "lv", pts, lv["od_mm"], part="LV harness",
            mirror=False, material="copper", kg_m=lv["kg_m"])
    import fs_accumulator as A
    lvc = (A.XW0 + 30.0, A.YO + 20.0, A.Z_FLOOR + 125.0)   # its face
    for nm, p2 in (("LV to the TSAC", [(1195.0, -215.0, 300.0),
                                       (1215.0, 0.0, 292.0),
                                       (lvc[0], 238.0, 285.0),
                                       (lvc[0], 240.0, lvc[2] + 30.0),
                                       (lvc[0], lvc[1] + 12.0, lvc[2]),
                                       lvc]),
                   ("LV to the TSAL", [(1250.0, -265.0, 410.0),
                                       (1200.0, -200.0, 600.0),
                                       (1180.0, -150.0, 1000.0),
                                       (1180.0, 0.0, 1020.0),
                                       (1188.0, 60.0, 1050.0),
                                       (1196.0, 80.0, 1062.0),
                                       (1196.0, 80.0, 1072.0)]),
                   ("LV to the brake light", [(1195.0, -215.0, 300.0),
                                              (1300.0, -230.0, 300.0),
                                              (1600.0, -190.0, 300.0),
                                              (1690.0, -35.0, 289.0),
                                              (1755.0, -35.0, 289.0),
                                              (1755.0, -35.0, 284.0)])):
        D.route(nm, "lv", p2, br["od_mm"], part="LV harness", mirror=False,
                material="copper", kg_m=br["kg_m"])
    clips(D, g)
    return {}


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
    for rn, mname, xs, mirror, d in (
            ("TS conduit front L", "SIS upper L", (600.0, 520.0), True,
             20.0),
            ("phase cable rear L", "Rear lower rail L", (1262.0,), True,
             13.0),
            ("hose to the rear motor", "Rear lower rail L", (1250.0,), True,
             16.5)):
        r = R[rn]
        for x in xs:
            P, cdir = on_route(r["points"], x)
            m = member(g, mname)
            Q, ax = closest_on(m, P)
            n = perp(P - Q, ax)
            hands = [(P, n, cdir, mname)]
            if mirror:
                hands.append((mir(P), mir(n), mir(cdir),
                              mname[:-1] + ("R" if mname.endswith("L")
                                            else "L")))
            for PP, nn, cc, mm in hands:
                h = clip(D, g, mm, PP, d, nn, cc,
                         name=f"clip tab {rn} x {x:.0f} {mm[-1]}")
                rows.append({"route": rn, "member": mm,
                             "at": [round(float(v), 1) for v in PP]})
    D._clips = rows


def firewall_crossings(D, x_fw=1174.0):
    """Where each route crosses the main firewall's plane: a grommeted hole
    6 mm over its diameter (T 4.8.5), both hands for a mirrored route."""
    out = []
    for r in D.routes:
        pts = np.asarray(r["points"], float)
        for a, b in zip(pts, pts[1:]):
            if (a[0] - x_fw) * (b[0] - x_fw) < 0:
                t = (x_fw - a[0]) / (b[0] - a[0])
                q = a + t * (b - a)
                for s in ((1.0, -1.0) if r["mirror"] else (1.0,)):
                    if abs(q[1]) < 290.0:     # inside the firewall's sides
                        out.append((x_fw, float(q[1] * s), float(q[2]),
                                    r["od"] + 16.0, r["name"]))
    return out


def plumbing(D, g):
    """The coolant hoses of one circuit (left; the right mirrored)."""
    C = SC.CABLE
    c = D._cool
    hs = bought("Samco Sport", "silicone hose 1/2 in (12.7 mm) bore, by the "
                "metre", None, None, "OD 20; kg/m with water ESTIMATED",
                verified=False)
    hb = bought("Samco Sport", "silicone hose 3/8 in (9.5 mm) bore, by the "
                "metre", None, None, "OD 16.5; kg/m with water ESTIMATED",
                verified=False)
    main_kg = 0.30
    br_kg = C["hose"]["kg_m"]
    e = D._enc
    pi, po = c["p_in"], c["p_out"]
    pin, pout = c["pump_in"], c["pump_out"]
    ZU = (90.0, 130.0)                 # the bulkhead unions: out, in
    # radiator -> pump: under the shroud, then up to the pump's inlet
    D.route("hose radiator to pump", "hose",
            [(po[0] + 20.0, po[1], po[2]), (500.0, po[1], po[2]),
             (530.0, po[1], 68.0),
             (pin[0] - 24.0, pin[1], pin[2] - 10.0),
             (pin[0] - 12.0, pin[1], pin[2]), pin], HOSE_MAIN,
            part="Coolant hose 1/2 in", source=hs, kg_m=main_kg)
    # pump -> inverter (the enclosure's left wall, front zone)
    D.route("hose pump to inverter", "hose",
            [pout, (pout[0] + 14.0, pout[1], pout[2]),
             (805.0, 300.0, ZU[1]), (770.0, 262.0, ZU[1]),
             (770.0, e["yo"] + 16.0, ZU[1])],
            HOSE_MAIN, part="Coolant hose 1/2 in", source=hs, kg_m=main_kg,
            bend_r=20.0)
    # inverter -> the Y
    tee = (812.0, 330.0, 90.0)
    D.route("hose inverter to tee", "hose",
            [(770.0, e["yo"] + 16.0, ZU[0]), (770.0, 262.0, ZU[0]),
             (782.0, tee[1], tee[2]), (tee[0] - 16.0, tee[1], tee[2])],
            HOSE_MAIN, part="Coolant hose 1/2 in", source=hs, kg_m=main_kg,
            bend_r=20.0)
    BU = "Coolant bulkhead union (1/2 in)"
    D.part(BU, "aluminum_6061_t6", bought(
        "Goodridge", "1/2 in push-on bulkhead union (G1/4 inside)", None,
        None, "envelope ESTIMATED", verified=False), mirror=True,
        mass_g=60.0)
    for z in ZU:
        D.body(BU, cyl(f"union z {z:.0f}", (770.0, e["yo"] - 10.0, z),
                       (770.0, e["yo"] + 16.0, z), 8.0))
        D._enc_wall_holes["left"].append((770.0, z, 16.0))
        D._enc_wall_holes["right"].append((770.0, z, 16.0))
    # inside: rigid pipes from the unions to the cold plate's ports (G1/4
    # on the plate's front face, ASSUMED at y 120 and 159.5, z 85-90)
    PP = "Cold plate pipes (inside the enclosure)"
    D.part(PP, "aluminum_6061_t6", made("tube", "6061 tube 10 x 1, bent "
           "and brazed to G1/4 fittings"), mirror=True)
    for k, pts in enumerate((
            [(770.0, e["yo"] - 10.0, ZU[1]), (770.0, 120.0, ZU[1]),
             (770.0, 120.0, 85.0), (INV_X[0], 120.0, 85.0)],
            [(770.0, e["yo"] - 10.0, ZU[0]), (770.0, 159.5, ZU[0]),
             (INV_X[0], 159.5, ZU[0])])):
        D.body(PP, {"k": "pipe", "name": f"pipe {k}", "pts": pts,
                    "od": 10.0, "wall": 1.0, "rb": 4.0})
        D.joint("clamp", (PP, pts[-1], "plane", None, None),
                ("AMK 2WD inverter", pts[-1], "plane", None, (-1, 0, 0)),
                "a cold plate pipe in its G1/4 port", mirror=True)
        D.joint("clamp", (PP, pts[0], "plane", None, None),
                (BU, pts[0], "plane", None, None),
                "a cold plate pipe on its union's inner end", mirror=True)
    TE = "Coolant tee (1/2 in, 3/8 in branches)"
    D.part(TE, "aluminum_6061_t6", bought(
        "Goodridge", "1/2 in to 2 x 3/8 in barbed Y", None, None,
        "envelope ESTIMATED", verified=False), mirror=True, mass_g=40.0)
    D.body(TE, cyl("tee body", (tee[0] - 16.0, tee[1], tee[2]),
                   (tee[0] + 16.0, tee[1], tee[2]), 9.0))
    D.body(TE, cyl("tee branch", (tee[0], tee[1] + 8.0, tee[2]),
                   (tee[0], tee[1] + 24.0, tee[2]), 6.5))
    # the Y -> the front motor: outboard of the radiator, out through the
    # sidepod's inlet; -> the rear motor: out of the sidepod's rear port.
    # The returns into the radiator's top tank over the shroud.
    fm = [(tee[0], tee[1] + 24.0, tee[2]), (tee[0], tee[1] + 40.0, tee[2]),
          (tee[0], 400.0, 100.0),
          (700.0, 455.0, 118.0), (400.0, 455.0, 118.0),
          (330.0, 428.0, 112.0), (300.0, 428.0, 112.0),
          (150.0, 425.0, 160.0), (70.0, 438.0, 205.0),
          (56.0, 452.0, 208.0)]
    D.route("hose to the front motor", "hose", fm, HOSE_BR,
            part="Coolant hose 3/8 in", source=hb, kg_m=br_kg)
    rm = [(tee[0] + 16.0, tee[1], tee[2]), (tee[0] + 36.0, tee[1], tee[2]),
          (900.0, 340.0, 105.0),
          (1100.0, 340.0, 112.0), (1160.0, 340.0, 118.0),
          (1300.0, 330.0, 130.0), (1425.0, 335.0, 140.0),
          (1445.0, 380.0, 150.0), (1478.0, 425.0, 172.0),
          (1485.0, 432.0, 175.0)]
    D.route("hose to the rear motor", "hose", rm, HOSE_BR,
            part="Coolant hose 3/8 in", source=hb, kg_m=br_kg)
    fr = [(76.0, 452.0, 225.0), (95.0, 436.0, 225.0), (160.0, 420.0, 190.0),
          (300.0, 428.0, 148.0), (330.0, 428.0, 148.0),
          (400.0, 455.0, 150.0), (560.0, 455.0, 160.0),
          (580.0, 455.0, 300.0), (560.0, 448.0, 336.0),
          (pi[0] + 45.0, pi[1], pi[2]), (pi[0] + 20.0, pi[1], pi[2])]
    D.route("hose from the front motor", "hose", fr, HOSE_BR,
            part="Coolant hose 3/8 in", source=hb, kg_m=br_kg)
    rr = [(1490.0, 432.0, 215.0), (1470.0, 415.0, 205.0),
          (1440.0, 370.0, 180.0), (1430.0, 355.0, 170.0),
          (1300.0, 350.0, 160.0), (1160.0, 345.0, 158.0),
          (1100.0, 345.0, 158.0), (800.0, 420.0, 200.0),
          (610.0, 455.0, 230.0), (600.0, 455.0, 290.0)]
    D.route("hose from the rear motor", "hose", rr, HOSE_BR,
            part="Coolant hose 3/8 in", source=hb, kg_m=br_kg)
    # each hose clamped on what it ends on (worm-drive clips, the T 7.2.4
    # seal): a clamp joint between the hose's end and the barb's
    H1, H3 = "Coolant hose 1/2 in", "Coolant hose 3/8 in"
    for hp, pt, other in (
            (H1, (po[0] + 20.0, po[1], po[2]), "Radiator"),
            (H1, pin, "Coolant pump (Davies Craig EBP40 24 V)"),
            (H1, pout, "Coolant pump (Davies Craig EBP40 24 V)"),
            (H1, (770.0, e["yo"] + 16.0, ZU[1]), BU),
            (H1, (770.0, e["yo"] + 16.0, ZU[0]), BU),
            (H1, (tee[0] - 16.0, tee[1], tee[2]), TE),
            (H3, (tee[0] + 16.0, tee[1], tee[2]), TE),
            (H3, (pi[0] + 20.0, pi[1], pi[2]), "Radiator")):
        D.joint("clamp", (hp, pt, "plane", None, None),
                (other, pt, "plane", None, None), f"{hp} clamped on "
                f"{other}'s barb", mirror=True)
    for z in ZU:
        D.joint("clamp", (BU, (770.0, e["yo"] - 1.0, z), "cylinder", 8.0,
                          None),
                ("Inverter enclosure", (770.0, e["yo"] - 1.0, z),
                 "cylinder", 8.0, None),
                "the union's lock nut on the enclosure's wall", mirror=True)
    # header tank -> pump inlet line; header vent -> catch can
    h = D._header
    D.route("header to pump", "hose", [h, (h[0], h[1], 150.0),
                                       (700.0, 420.0, 150.0),
                                       (pin[0] - 10.0, 390.0, pin[2])],
            8.0, part="Coolant hose 3/8 in", source=hb, kg_m=0.06)
    ht = D._header_top
    D.route("header vent to catch can", "hose",
            [(h[0], h[1], ht), (h[0], h[1], ht + 20.0),
             (h[0] + 50.0, h[1] + 20.0, ht + 20.0),
             (h[0] + 70.0, 360.0, 172.0), (1170.0, 362.0, 172.0),
             (1170.0, 366.0, 365.0), (c["can"][0], c["can"][1], 365.0),
             (c["can"][0], c["can"][1], c["can"][2])],
            8.0, part="Coolant hose 3/8 in", source=hb, kg_m=0.06,
            bend_r=10.0)
    # the sidepod's rear cap is crossed by the rear hoses: a port in it
    D._sidepod_rear_port = {"y": (330.0, 372.0), "z": (90.0, 180.0),
                            "r": 12.0}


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
    info = {}
    info["ts_bay"] = ts_bay(D, g)
    info["lv_battery"] = lv_battery(D, g)
    info["lv_plate"] = lv_plate(D, g)
    cooling(D, g)
    plumbing(D, g)
    info["safety"] = safety(D, g)
    info["dash"] = dash(D, g, st)
    info["accelerator"] = accelerator(D, g, pd)
    harness(D, g, info)
    front_plate(D, g)
    enclosure_walls(D)
    # round 4: the IA and AIP, the driver's harness, the jacks' and the
    # push bar's points (fs_safety); the brake lines (fs_brakes)
    import fs_brakes
    import fs_safety
    fs_safety.design(D, g, info)
    info["brakes"] = fs_brakes.design(D, g, info, pd)
    D._firewall = firewall_crossings(D)
    if getattr(D, "_fw_screw", None):
        x, y, z = D._fw_screw
        D._firewall.append((x, y, z, HOLE["M5"], "brake tee screw"))
    return {"parts": D.parts, "fasteners": D.fasteners, "routes": D.routes,
            "info": info, "notes": D.notes, "firewall": D._firewall,
            "sidepod_rear_port": getattr(D, "_sidepod_rear_port", None),
            "joints": D.joints,
            "joints_driver": getattr(D, "joints_driver", []),
            "brake_passes": getattr(D, "_brake_passes", []),
            "accel_pivot": getattr(D, "_accel_pivot", None)}


def group_of(part):
    """The mass budget's row (fs_car_mass keeps the table)."""
    import fs_car_mass as KM
    return KM.systems_group(part)


SIDEPOD_INLET = {"y": (305.0, 440.0), "z": (80.0, 330.0), "r": 20.0}


def write_bodywork_snapshot(D):
    """What the bodywork must open for the systems: the radiator's inlet in
    each sidepod's front cap, and where the harness leaves the frame
    through a body panel (the front phase cables out of the footwell)."""
    import json
    passes = []
    for r in D["routes"]:
        if r["name"] == "phase cable front L":
            pts = [p for p in r["points"] if p[0] < 140.0]
            passes.append({"name": r["name"], "points": pts,
                           "r": r["od"] / 2.0, "mirror": True})
        if r["name"] == "LV rear trunk":     # through the TS cover
            pts = [p for p in r["points"] if 300.0 <= p[2] <= 480.0]
            passes.append({"name": r["name"], "points": pts,
                           "r": r["od"] / 2.0, "mirror": False})
    # the front brake hoses through the footwell's sides, at every pose
    # of fs_brakes.hose_check (the suspension's travel by the rack's lock)
    import fs_brakes
    for k, pts in enumerate(D.get("brake_passes", [])):
        passes.append({"name": f"brake hose front L (pose {k + 1})",
                       "points": [[round(v, 1) for v in q] for q in pts],
                       "r": fs_brakes.HOSE["od"] / 2.0, "mirror": True})
    tray = [[round(f["head"][0], 2), round(f["head"][1], 2), 5.5]
            for f in D["fasteners"] if "tray" in f["why"]]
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
