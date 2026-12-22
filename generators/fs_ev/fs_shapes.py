# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Shapes for the car's parts as their datasheets draw them, as the data
bodies stage_systems.build_body makes (fs_systems' `plate`, `cyl`, `pipe`
and two kinds this module adds):

- `rev`: a closed profile (r, z) -- each vertex optionally with a corner
  radius -- revolved about an axis through `a` along `w` (r measured along
  `e`, square to `w`). A hose barb, a cap, a fan hub, a connector's shell.
- `plate` with `radii`: the outline's corners rounded (lines and tangent
  arcs), so a housing reads as a die-cast or moulded body, not a box.

and the parts built of them: hose barbs and worm-drive clamps, AN
fittings, Eaton M22 pilot devices, circular and rectangular connectors,
housings with mounting ears. A body may carry `look` (set_appearance's
colour, roughness, metallic: a visual override, never the mass).

Every dimension a function takes is the part's; where one is the
family's typical value rather than the part number's own drawing, the
caller says so in the part's source note.
"""
import math

import numpy as np


def unit(v):
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


def any_perp(w, hint=(0.0, 0.0, 1.0)):
    """A unit vector square to w, as near `hint` as it can be."""
    w = unit(w)
    h = np.asarray(hint, float)
    if abs(float(h @ w)) > 0.95:
        h = np.array([1.0, 0.0, 0.0]) if abs(w[0]) < 0.9 else \
            np.array([0.0, 1.0, 0.0])
    return unit(h - (h @ w) * w)


def _f3(v):
    return [float(c) for c in v]


# --- colours (LINEAR 0..1, set_appearance) --------------------------------
BLACK = {"color": [0.012, 0.012, 0.013], "roughness": 0.55, "metallic": 0.0}
SATIN_BLACK = {"color": [0.02, 0.02, 0.022], "roughness": 0.4,
               "metallic": 0.0}
TYRE = {"color": [0.018, 0.018, 0.018], "roughness": 0.85, "metallic": 0.0}
ALU = {"color": [0.62, 0.62, 0.63], "roughness": 0.35, "metallic": 1.0}
ANOD_BLACK = {"color": [0.03, 0.03, 0.035], "roughness": 0.35,
              "metallic": 0.6}
ANOD_BLUE = {"color": [0.02, 0.06, 0.25], "roughness": 0.3, "metallic": 0.6}
ANOD_RED = {"color": [0.35, 0.02, 0.02], "roughness": 0.3, "metallic": 0.6}
ZINC = {"color": [0.55, 0.56, 0.58], "roughness": 0.3, "metallic": 1.0}
STEEL = {"color": [0.45, 0.45, 0.46], "roughness": 0.3, "metallic": 1.0}
RED = {"color": [0.45, 0.02, 0.02], "roughness": 0.35, "metallic": 0.0}
YELLOW = {"color": [0.8, 0.55, 0.0], "roughness": 0.4, "metallic": 0.0}
GREEN = {"color": [0.02, 0.35, 0.05], "roughness": 0.35, "metallic": 0.0}
WHITE = {"color": [0.7, 0.7, 0.7], "roughness": 0.4, "metallic": 0.0}
BLUE = {"color": [0.02, 0.08, 0.5], "roughness": 0.35, "metallic": 0.0}
ORANGE = {"color": [0.8, 0.18, 0.0], "roughness": 0.45, "metallic": 0.0}
SILICONE_BLUE = {"color": [0.03, 0.09, 0.4], "roughness": 0.6,
                 "metallic": 0.0}
LENS_RED = {"color": [0.6, 0.01, 0.01], "roughness": 0.1, "metallic": 0.0}
LENS_CLEAR = {"color": [0.8, 0.8, 0.8], "roughness": 0.05, "metallic": 0.0}
SCREEN = {"color": [0.004, 0.006, 0.01], "roughness": 0.05,
          "metallic": 0.0}
# a covering, over a carbon part: `painted` hides the weave under it
SUEDE = {"color": [0.02, 0.02, 0.02], "roughness": 0.95, "metallic": 0.0,
         "painted": True}
COPPER = {"color": [0.7, 0.35, 0.18], "roughness": 0.3, "metallic": 1.0}


# --- the two body kinds -----------------------------------------------------
def rev(name, a, w, prof, e=None, look=None):
    """A solid of revolution: `prof` a closed polygon of (r, z) or
    (r, z, corner radius) about the axis through a along w; r runs along e
    (square to w; any if not given -- a full turn does not care)."""
    w = unit(w)
    e = any_perp(w) if e is None else unit(np.asarray(e, float) -
                                           (np.asarray(e, float) @ w) * w)
    pts = [(float(p[0]), float(p[1]), float(p[2]) if len(p) > 2 else 0.0)
           for p in prof]
    if min(p[0] for p in pts) < -1e-9:
        raise ValueError(f"{name}: a profile point under the axis")
    b = {"k": "rev", "name": name, "a": _f3(a), "w": _f3(w), "e": _f3(e),
         "prof": pts}
    if look:
        b["look"] = look
    return b


def rplate(name, o, u, v, poly, t, radii=0.0, holes=(), look=None,
           taps=()):
    """fs_systems.plate with its outline's corners rounded: `radii` one
    radius for every corner or one per vertex; `taps` as plate's."""
    u, v = unit(u), unit(v)
    n = unit(np.cross(u, v))
    rr = [float(radii)] * len(poly) if np.isscalar(radii) else \
        [float(r) for r in radii]
    b = {"k": "plate", "name": name, "o": _f3(o), "u": _f3(u), "n": _f3(n),
         "poly": [(float(a), float(c)) for a, c in poly], "t": float(t),
         "radii": rr,
         "holes": [(float(h[0]), float(h[1]), float(h[2])) for h in holes
                   if len(h) == 3],
         "loops": [[(float(a), float(c)) for a, c in h[3]] for h in holes
                   if len(h) == 4]}
    if taps:
        b["taps"] = [(float(h[0]), float(h[1]), str(h[2]),
                      None if len(h) < 4 or h[3] is None else float(h[3]),
                      len(h) > 4 and h[4] == "near") for h in taps]
    if look:
        b["look"] = look
    return b


def rounded_entities(poly, radii):
    """Sketch entities (lines and tangent arcs) for a closed polygon whose
    corners carry radii (0: a sharp corner). A radius too big for its two
    edges is cut to what fits."""
    n = len(poly)
    P = [np.asarray(p, float) for p in poly]
    cuts = []
    for i in range(n):
        r = radii[i]
        if r <= 1e-9:
            cuts.append(None)
            continue
        a, p, b = P[i - 1], P[i], P[(i + 1) % n]
        ua, ub = unit(a - p), unit(b - p)
        cosang = max(-1.0, min(1.0, float(ua @ ub)))
        half = math.acos(cosang) / 2.0
        if half < 1e-6 or abs(half - math.pi / 2) < 1e-6:
            cuts.append(None)
            continue
        dmax = 0.49 * min(np.linalg.norm(a - p), np.linalg.norm(b - p))
        d = r / math.tan(half)
        if d > dmax:
            d = dmax
            r = d * math.tan(half)
        bis = unit(ua + ub)
        c = p + bis * (r / math.sin(half))
        p1, p2 = p + ua * d, p + ub * d
        cuts.append((p1, p2, c, r))
    ents = []

    def line(s, e):
        if np.linalg.norm(e - s) > 1e-6:
            ents.append({"type": "line", "a": _f2(s), "b": _f2(e)})
    for i in range(n):
        j = (i + 1) % n
        s = cuts[i][1] if cuts[i] else P[i]
        e = cuts[j][0] if cuts[j] else P[j]
        line(s, e)
        if cuts[j]:
            p1, p2, c, r = cuts[j]
            a1 = math.atan2(p1[1] - c[1], p1[0] - c[0])
            a2 = math.atan2(p2[1] - c[1], p2[0] - c[0])
            # the arc runs the short way from p1 to p2; the entity is CCW
            d = (a2 - a1) % (2 * math.pi)
            if d <= math.pi:
                st, en = a1, a2
            else:
                st, en = a2, a1
            ents.append({"type": "arc", "center": _f2(c), "radius": float(r),
                         "start_angle": float(st), "end_angle": float(en)})
    return ents


def _f2(p):
    return [float(p[0]), float(p[1])]


def hexagon(af):
    """A hexagon of `af` across flats about the origin, flats top and
    bottom."""
    rc = af / math.sqrt(3.0)
    return [(rc * math.cos(math.radians(60 * k)),
             rc * math.sin(math.radians(60 * k))) for k in range(6)]


def circle_poly(r, n=40, c=(0.0, 0.0)):
    return [(c[0] + r * math.cos(2 * math.pi * k / n),
             c[1] + r * math.sin(2 * math.pi * k / n)) for k in range(n)]


def frame_at(p, d, up=None):
    """A frame (u, v, n=d) at p: v as near `up` as d allows."""
    n = unit(d)
    v = any_perp(n, up if up is not None else (0.0, 0.0, 1.0))
    u = unit(np.cross(v, n))
    return np.asarray(p, float), u, v, n


# --- fittings ---------------------------------------------------------------
def barb(name, p, d, hose_id, length=None, hex_af=None, hex_t=None,
         bore=None, ridges=3, look=ALU, hex_look=None, spigot=False):
    """A hose barb standing out of a port face at p along d: a hex (the
    wrench's flats, on the port face) and the barb (`ridges` sawtooth
    ridges, their tops 0.1 mm under the hose's bore: the hose is drawn on
    unstretched), bored through; a `spigot` is welded on (a tank's tail):
    a weld bead at its root, no hex. Returns (bodies, the barb's root --
    where the hose's end sits -- and its tip)."""
    p, d = np.asarray(p, float), unit(d)
    rh = hose_id / 2.0
    L = length or max(18.0, 1.6 * hose_id)
    af = hex_af or (hose_id + 6.0)
    ht = hex_t or 6.0
    rb = (bore or (hose_id - 4.0)) / 2.0
    _, u, v, n = frame_at(p, d)
    r0 = rh - 1.3                       # the shank under the ridges
    if spigot:
        # welded on (a tank's tail): no hex, the weld's bead at its root
        # (a 3 mm collar out past the hose's wall: the hose's end seats
        # on its face)
        ht = 3.0
        bodies = [rev(f"{name} weld", p, d, [(rb, 0.0), (rh + 4.5, 0.0, 0.0),
                                             (rh + 4.5, ht), (rb, ht)],
                      look=look)]
    else:
        bodies = [{"k": "plate", "name": f"{name} hex", "o": _f3(p),
                   "u": _f3(u), "n": _f3(n), "poly": hexagon(af), "t": ht,
                   "holes": [(0.0, 0.0, 2 * rb)], "loops": [],
                   "look": hex_look or look}]
    z0 = ht
    prof = [(rb, z0), (r0, z0)]
    pitch = (L - 3.0) / ridges
    z = z0
    for k in range(ridges):
        prof += [(r0, z + 0.6), (rh - 0.1, z + pitch * 0.35),
                 (r0 + 0.2, z + pitch)]
        z += pitch
    prof += [(r0 - 0.4, z0 + L), (rb, z0 + L)]
    bodies.append(rev(f"{name} barb", p, d, prof, look=look))
    return bodies, p + d * ht, p + d * (ht + L)


def hose_clamp_bodies(name, p, d, hose_od, band=9.0, up=None, look=STEEL):
    """A worm-drive hose clamp round a hose at p (its band's centre on
    the hose's axis along d): the band (0.6 mm stainless, `band` wide) and
    the screw's housing standing off it."""
    p, d = np.asarray(p, float), unit(d)
    ri = hose_od / 2.0 + 0.05
    ro = ri + 0.6
    bodies = [rev(f"{name} band", p - d * band / 2.0, d,
                  [(ri, 0.0), (ro, 0.0), (ro, band), (ri, band)],
                  look=look)]
    _, u, v, n = frame_at(p, d, up)
    # the housing: 11 x 9 x 7 over the band's top, the screw across
    o = p + v * ro - d * 5.5 - u * 4.5
    bodies.append(rplate(f"{name} housing", o, d, u, [(0, 0), (11.0, 0),
                                                     (11.0, 9.0), (0, 9.0)],
                         5.5, radii=1.5, look=look))
    return bodies


def an_fitting(name, p, d, dash=6, length=26.0, look=ANOD_BLUE):
    """An AN (37 deg flare) male adapter out of a port at p along d: its
    hex, the thread and the cone; bored."""
    p, d = np.asarray(p, float), unit(d)
    thread_d = {3: 9.5, 4: 11.1, 6: 14.3, 8: 19.1, 10: 22.2}[dash]
    af = {3: 11.1, 4: 14.3, 6: 17.5, 8: 22.2, 10: 25.4}[dash]
    rb = thread_d / 2.0 - 2.2
    _, u, v, n = frame_at(p, d)
    bodies = [{"k": "plate", "name": f"{name} hex", "o": _f3(p),
               "u": _f3(u), "n": _f3(n), "poly": hexagon(af), "t": 7.0,
               "holes": [(0.0, 0.0, 2 * rb)], "loops": [], "look": look}]
    r = thread_d / 2.0
    bodies.append(rev(f"{name} thread", p, d,
                      [(rb, 7.0), (r, 7.0), (r, length - 3.0),
                       (r - 2.0, length), (rb, length)], look=look))
    return bodies, p + d * length


# --- pilot devices and connectors ---------------------------------------------
def m22(name, p, n, kind="flush", cap=None, panel_t=3.0, contacts=1,
        up=(0.0, 0.0, 1.0)):
    """An Eaton M22 pilot device in a 22.3 mm hole at p, its front along n
    (out of the panel's face), the panel `panel_t` behind: the front ring
    (dia 29.7, 3.5 proud: Eaton's M22 drawing), the actuator by `kind`
    ('flush' a pushbutton cap, 'lamp' a domed lens, 'mush38' / 'mush45' an
    emergency-stop mushroom, 'key' a key switch), the M22-A fixing adapter
    behind the panel (the 30 x 40 holder) and `contacts` contact elements
    (12 x 30 x 34 each) clipped on it; the hole's sleeve through the
    panel. `cap`: the actuator's look."""
    p, n = np.asarray(p, float), unit(n)
    _, u, v, _n = frame_at(p, n, up)
    cap = cap or BLACK
    # the front ring and its sleeve through the hole as one body; no body
    # overlaps another (two overlapping bodies of one part, the ring and a
    # stem through it, made the app's contained_in read the ring as wholly
    # outside its zone, 73 mm: the friction list)
    out = [rev(f"{name} ring", p - n * panel_t, n,
               [(9.0, 0.0), (11.1, 0.0), (11.1, panel_t),
                (14.85, panel_t), (14.85, panel_t + 2.5),
                (13.5, panel_t + 3.5), (11.5, panel_t + 3.5),
                (11.5, panel_t + 1.0), (9.0, panel_t + 1.0)], look=ALU)]
    if kind == "flush":
        out.append(rev(f"{name} button", p, n,
                       [(0.0, 1.0), (11.0, 1.0), (11.0, 3.3, 0.6),
                        (0.0, 3.3)], look=cap))
    elif kind == "lamp":
        out.append(rev(f"{name} lens", p, n,
                       [(0.0, 1.0), (11.0, 1.0), (11.0, 3.5, 1.0),
                        (8.0, 6.5, 2.0), (0.0, 7.2)], look=cap))
    elif kind in ("mush38", "mush45"):
        R = 19.0 if kind == "mush38" else 22.5
        out.append(rev(f"{name} stem", p, n,
                       [(0.0, 1.0), (8.9, 1.0), (8.9, 12.0), (0.0, 12.0)],
                       look=YELLOW))
        out.append(rev(f"{name} mushroom", p, n,
                       [(0.0, 12.0), (R - 2.0, 12.0), (R, 14.0, 1.5),
                        (R, 19.0, 1.5), (R - 6.0, 23.0, 3.0),
                        (0.0, 24.0)], look=RED))
    elif kind == "key":
        out.append(rev(f"{name} barrel", p, n,
                       [(0.0, 1.0), (11.0, 1.0), (11.0, 6.0, 1.0),
                        (0.0, 6.0)], look=ALU))
        out.append(rplate(f"{name} key", p + n * 6.0 - u * 9.0 - v * 2.0,
                          u, v, [(0, 0), (18.0, 0), (18.0, 4.0), (0, 4.0)],
                          14.0, radii=1.5, look=cap))
    # behind the panel: the fixing adapter, then the contact elements
    # (each built from its far face, extruded toward the panel)
    zb = -panel_t
    out.append(rplate(f"{name} adapter", p + n * (zb - 9.0) - u * 15.0
                      - v * 20.0, u, v, [(0, 0), (30.0, 0), (30.0, 40.0),
                                         (0, 40.0)], 9.0, radii=2.0,
                      look=BLACK))
    # each element (a contact block, or a lamp's LED element) as Eaton
    # draws it: a 12 mm wide black housing clipped on the adapter, its
    # stepped back carrying the two screw-clamp terminals, a colour band
    # saying what it is (green NO, red NC, the LED's colour)
    band = {"lamp": cap, "mush38": RED, "mush45": RED}.get(kind, GREEN)
    for k in range(contacts):
        x0 = -13.0 + 14.0 * k if contacts > 1 else -6.0
        c0 = p + n * (zb - 9.0) + u * (x0 + 6.0)
        out += contact_block(f"{name} contact {k + 1}", c0, u, v, n,
                             band=band or GREEN)
    return out


def contact_block(name, c0, u, v, n, band=None):
    """An Eaton M22 element behind its adapter, from c0 (the adapter's
    back face, the element's centre line) along -n: the housing 12 x 30 x
    28, the terminal step 12 x 24 x 6 behind it, two terminal screws on
    the step's back face and the colour band round the housing (Eaton's
    M22-K10 / M22-LED drawing: 12 x 30 x 34 overall; the step and the
    screws' places read off the product view, not a fetched drawing)."""
    out = [rplate(f"{name} housing", c0 - n * 28.0 - u * 6.0 - v * 15.0,
                  u, v, [(0, 0), (12.0, 0), (12.0, 30.0), (0, 30.0)], 28.0,
                  radii=1.0, look=SATIN_BLACK),
           rplate(f"{name} terminals", c0 - n * 34.0 - u * 6.0 - v * 12.0,
                  u, v, [(0, 0), (12.0, 0), (12.0, 24.0), (0, 24.0)], 6.0,
                  radii=1.0, look=BLACK)]
    for s_ in (-7.0, 7.0):
        out.append(rev(f"{name} screw {'ab'[s_ > 0]}",
                       c0 - n * 34.0 + v * s_, -n,
                       [(0.0, 0.0), (2.6, 0.0), (2.6, 1.6, 0.5),
                        (0.0, 1.6)], look=ZINC))
    if band:
        # a printed band on the housing's side (no body overlaps another)
        out.append(rplate(f"{name} band", c0 + u * 6.0 - v * 15.0
                          - n * 22.0, v, n, [(0, 0), (30.0, 0), (30.0, 8.0),
                                             (0, 8.0)], 0.4, look=band))
    return out


def circ_connector(name, p, d, shell_d, length, look=SATIN_BLACK,
                   boot_d=None):
    """A circular connector (Deutsch AS / Autosport, Lemo, a sealed
    automotive plug) leaving a face at p along d: the receptacle's
    flange, the coupling ring, the backshell narrowing to the cable's
    boot."""
    R = shell_d / 2.0
    rb = (boot_d or shell_d * 0.45) / 2.0
    L = length
    prof = [(0.0, 0.0), (R + 2.5, 0.0), (R + 2.5, 2.0, 0.4), (R, 2.0),
            (R + 0.8, 3.0), (R + 0.8, 0.45 * L, 0.6), (R * 0.85, 0.55 * L),
            (rb + 1.5, 0.85 * L, 1.0), (rb, 0.9 * L), (rb, L), (0.0, L)]
    return [rev(f"{name}", p, d, prof, look=look)]


def rect_connector(name, p, d, w, h, length, up=None, look=BLACK,
                   latch=True):
    """A rectangular sealed plug (Deutsch DT / DTM, a TE header's mate)
    standing off a face at p along d: its body w x h with rounded
    corners, a latch hump on top, the cable seal's grommet behind."""
    p, d = np.asarray(p, float), unit(d)
    _, u, v, n = frame_at(p, d, up)
    out = [rplate(name, p - u * w / 2 - v * h / 2, u, v,
                  [(0, 0), (w, 0), (w, h), (0, h)], length * 0.7,
                  radii=min(w, h) * 0.2, look=look)]
    if latch:
        out.append(rplate(f"{name} latch", p + v * h / 2 - u * w * 0.2,
                          u, n, [(0, 0), (w * 0.4, 0), (w * 0.4,
                                                       length * 0.6),
                                 (0, length * 0.6)], 2.0, radii=0.8,
                          look=look))
    out.append(rplate(f"{name} grommet", p + n * length * 0.7
                      - u * w * 0.4 - v * h * 0.35, u, v,
                      [(0, 0), (w * 0.8, 0), (w * 0.8, h * 0.7),
                       (0, h * 0.7)], length * 0.3, radii=min(w, h) * 0.15,
                      look=look))
    return out


def housing(name, o, u, v, lu, lv, h, r=4.0, ears=(), ear_hole=4.5,
            ear_t=3.0, ear_w=14.0, base_t=None, look=SATIN_BLACK,
            ear_look=None, lid=None, lid_look=None):
    """A die-cast or moulded box on its base: o the base's corner, u v
    its plan axes (lu x lv), standing h along n = u x v, corners rounded
    r; `ears` the mounting ears as (side, at) -- side one of '-u', '+u',
    '-v', '+v', at the distance along that side -- each a tab ear_w wide
    reaching past the side with a hole; `lid`: (inset, thickness) a lid
    proud of the box's top. Returns the bodies and each ear hole's centre
    on the base plane (a, b)."""
    o, u, v = np.asarray(o, float), unit(u), unit(v)
    n = unit(np.cross(u, v))
    bt = base_t or ear_t
    out = []
    holes = []
    flange = [(0.0, 0.0), (lu, 0.0), (lu, lv), (0.0, lv)]
    for side, at in ears:
        reach = ear_hole * 1.1 + 4.0
        if side == "-u":
            c = (-reach / 2.0 - 1.0, at)
            pts = [(-reach - 2.0, at - ear_w / 2), (0.5, at - ear_w / 2),
                   (0.5, at + ear_w / 2), (-reach - 2.0, at + ear_w / 2)]
        elif side == "+u":
            c = (lu + reach / 2.0 + 1.0, at)
            pts = [(lu - 0.5, at - ear_w / 2), (lu + reach + 2.0,
                                                 at - ear_w / 2),
                   (lu + reach + 2.0, at + ear_w / 2),
                   (lu - 0.5, at + ear_w / 2)]
        elif side == "-v":
            c = (at, -reach / 2.0 - 1.0)
            pts = [(at - ear_w / 2, -reach - 2.0), (at + ear_w / 2,
                                                     -reach - 2.0),
                   (at + ear_w / 2, 0.5), (at - ear_w / 2, 0.5)]
        else:
            c = (at, lv + reach / 2.0 + 1.0)
            pts = [(at - ear_w / 2, lv - 0.5), (at + ear_w / 2, lv - 0.5),
                   (at + ear_w / 2, lv + reach + 2.0),
                   (at - ear_w / 2, lv + reach + 2.0)]
        holes.append(c)
        out.append(rplate(f"{name} ear {len(holes)}", o, u, v, pts, ear_t,
                          radii=[0.0, 0.0, 3.0, 3.0] if side in ("-u",
                                                                 "-v")
                          else [0.0, 3.0, 3.0, 0.0],
                          holes=[(c[0], c[1], ear_hole)],
                          look=ear_look or look))
    out.insert(0, rplate(f"{name} body", o, u, v, flange, h, radii=r,
                         look=look))
    if lid:
        inset, lt = lid
        out.append(rplate(f"{name} lid", o + n * h + u * inset + v * inset,
                          u, v, [(0, 0), (lu - 2 * inset, 0),
                                 (lu - 2 * inset, lv - 2 * inset),
                                 (0, lv - 2 * inset)], lt,
                          radii=max(r - inset, 0.5),
                          look=lid_look or look))
    return out, holes


def plane_face(faces, normal, near):
    """Of a built body's `faces` (list_elements), the planar face with this
    normal whose centroid is nearest `near`."""
    c = [f for f in faces if f.get("kind") == "plane" and f.get("normal")
         and sum(a * b for a, b in zip(f["normal"], normal)) > 0.999]
    if not c:
        raise SystemExit(f"no plane face with normal {normal}")
    return min(c, key=lambda f: math.dist(f["centroid"], near))["name"]


def convex_hull(points):
    """The convex hull of 2D points (Andrew's monotone chain), CCW."""
    p = sorted(set((round(x, 3), round(z, 3)) for x, z in points))
    if len(p) < 3:
        return p

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lo, up = [], []
    for q in p:
        while len(lo) >= 2 and cross(lo[-2], lo[-1], q) <= 0:
            lo.pop()
        lo.append(q)
    for q in reversed(p):
        while len(up) >= 2 and cross(up[-2], up[-1], q) <= 0:
            up.pop()
        up.append(q)
    return lo[:-1] + up[:-1]
