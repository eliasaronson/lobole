# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The bodywork of the Formula Student EV (docs/plans/formula-student-ev.md):
the undertray with its diffuser, the nose over the impact attenuator, and
the sidepods round the side impact structure. DRAWN and rule-checked, not
evaluated: the app has no CFD, so nothing here claims a downforce.

Its own module, not fs_aero.py: fs_hardpoints.py imports fs_aero (the
wing pylons are obstacles to its rocker search), so a change to fs_aero
re-keys every stage from the frame on. The bodywork is read by the aero
stage and the car only.

- **Undertray**: a flat floor from behind the front tires' keep-out to the
  frame's rear plane, its underside the car's lowest point at static ride
  height (RIDE_Z, above T 2.2.1's 30 mm and the 35 mm target). Under the
  frame it is a 5 mm CFRP/Nomex sandwich (the lower rails' underside is
  42.3 mm up, so 5 mm is what fits); outboard of the frame, where nothing
  sits over it but the sidepods, a 10 mm one. Behind the frame a diffuser
  ramp (10 mm sandwich) rises at DIFFUSER_DEG to T 8.2.3a's limit, with a
  fence along each outer edge. Mounted at the lower rails and the floor
  crosses (FEM supports; the tabs are not modelled, as the wings' are not).
- **Nose**: a 1.2 mm CFRP shell over the impact attenuator, from a blunt
  tip to the AIP's plane, open at the back. Its front edges are rounded to
  NOSE_EDGE_R (T 2.3.4: >= 38 mm where the surface faces more than 45 deg
  forward); every other surface of it slopes less than 45 deg.
- **Sidepods**: 1.2 mm CFRP shells outboard of the side impact structure
  from behind the front tires' keep-out to the main hoop, open toward the
  frame and at the bottom (they sit on the undertray).

Coordinates are fs_spec's: x rearward from the front axle, y to the
driver's left, z up from the road; mm.
"""
import math

import numpy as np

import fs_spec as S
import fs_templates as T

# --- the rules' numbers -------------------------------------------------------
NOSE_EDGE_MIN = 38.0      # T 2.3.4
NOSE_SLOPE_MAX = 45.0     # T 2.3.4: "tangent of surface above 45 deg"
EDGE_FWD, EDGE_OTHER = 3.0, 1.0   # T 2.4.1
VENT_D_MIN = 25.0         # T 2.3.3

# --- materials ------------------------------------------------------------------
# A sandwich is two CFRP skins on a Nomex core. The app has no laminate
# and no shells: the build model is the panel's solid volume (its mass
# corrected by the layup, fs_car_mass), the FEM model a solid of the same
# outline whose modulus gives it the sandwich's bending stiffness.
SKIN_E_GPA = 50.0         # quasi-isotropic T700/epoxy, as fs_aero.CFRP_QI
SKIN_KG_M3 = 1550.0
FACE = 0.6                # mm, each sandwich face (two 0.3 mm plies)
CORE_KG_M3 = 48.0         # Nomex honeycomb 3.2 mm cell, 48 kg/m^3
SHELL = 1.2               # mm, nose and sidepod skins (solid CFRP: the
#                           app weighs them as built)

# --- the design -----------------------------------------------------------------
RIDE_Z = 36.0             # the undertray's underside at static ride height
#                           with driver: T 2.2.1's 30 + 6 (1 mm over the
#                           35 mm target)
THIN = 5.0                # the sandwich under the frame (RIDE_Z + THIN =
#                           41, 1.3 mm under the rails' 42.3)
THICK = 10.0              # outboard of the frame, and the diffuser
STEP_GAP = 8.0            # the thick zone's inner edge, outboard of the
#                           lower rails' outer face
FLOOR_HALF = 490.0        # |y| of the floor's outer edge: 9.75 mm inside
#                           the rear tires' inboard plane (T 2.1.3b)
X_FLOOR0 = 290.0          # behind the front tires' 75 mm keep-out (278)
#                           and their sweep at full lock
X_DIFF0 = 1700.0          # the ramp starts behind the frame's rear plane
#                           (its tubes end at x 1696.2)
DIFFUSER_DEG = 12.0
FENCE = 3.0               # mm, CFRP plate (solid)
FENCE_X0 = 1620.0         # behind the rear lower wishbone's rear leg
#                           (it crosses |y| 487 at x ~1574)
FENCE_TOP = (120.0, 170.0)   # z at FENCE_X0 and at the trailing edge
EDGE_R = 1.2              # every undertray edge (T 2.4.1 "other")
VENTS = [(700.0, 120.0), (700.0, -120.0), (725.0, 390.0), (725.0, -390.0)]
VENT_D = 30.0

NOSE_TIP_X = -730.0       # 42 mm ahead of the IA envelope's front
NOSE_REAR_X = -492.0      # 2.8 mm ahead of a 1.5 mm AIP on the bulkhead
NOSE_TIP = {"half": 125.0, "z": (145.0, 290.0)}
NOSE_REAR = {"half": 201.0, "z": (110.0, 388.0)}
NOSE_CORNER_R = 45.0      # the sections' corners
NOSE_EDGE_R = 40.0        # the tip's perimeter fillet (T 2.3.4: >= 38)

POD_X = (320.0, 1130.0)   # behind the front tire keep-out; 8 mm ahead of
#                           the main hoop's front face (x 1138.1)
POD_GAP = 8.0             # inner edge outboard of the side panel's tubes
POD_OUT = (465.0, 480.0)  # outer face |y|, front and rear
POD_TOP = (330.0, 352.0)  # top z, front and rear (under the SIS upper
#                           rail's underside, 359.3)
POD_R = 70.0              # the outer-top corner's radius (the outer
#                           face meets the floor square: it sits on it)
POD_FRONT_R = 20.0        # the front's perimeter fillet (T 2.4.1 >= 3)
POD_REAR_R = 10.0


def _member(g, name):
    for m in g.members:
        if m["name"] == name:
            return m
    raise SystemExit(f"fs_bodywork: the frame has no member {name!r}")


def _y_on(m, x):
    (x0, y0, _), (x1, y1, _) = m["points"][0], m["points"][-1]
    t = (x - x0) / (x1 - x0)
    return y0 + t * (y1 - y0)


def rail_y(g, x):
    """The left lower rail's centreline y at x (front rail to the main
    hoop, the rear lower rail behind it)."""
    fr, rr = _member(g, "Lower rail L"), _member(g, "Rear lower rail L")
    return _y_on(fr if x <= rr["points"][0][0] else rr, x)


def step_y(g, x):
    """The thick zone's inner edge: the lower rail's outer face (the main
    hoop's foot where it is wider) plus STEP_GAP."""
    r = F_R(g, "Lower rail L")
    y = rail_y(g, x) + r
    mh = _member(g, "Main hoop")
    if abs(x - mh["points"][0][0]) < mh["od"] / 2.0 + STEP_GAP:
        y = max(y, abs(mh["points"][0][1]) + mh["od"] / 2.0)
    return y + STEP_GAP


def F_R(g, name):
    return _member(g, name)["od"] / 2.0


def side_y(g, x):
    """The side impact structure's outermost tube face at x (the SIS upper
    rail runs wider than the lower one ahead of the main hoop)."""
    up = _member(g, "SIS upper L")
    lo = _member(g, "Lower rail L")
    return max(_y_on(up, x) + up["od"] / 2.0, _y_on(lo, x) + lo["od"] / 2.0)


def undertray(g):
    """The floor's zones in plan (x, y), the diffuser's side profile and the
    fences, with the numbers the checks read."""
    xs = [X_FLOOR0]
    mh_x = _member(g, "Main hoop")["points"][0][0]
    rr = _member(g, "Rear lower rail L")
    for x in (mh_x - 30.0, mh_x, mh_x + 30.0, rr["points"][-1][0]):
        xs.append(x)
    x_end = X_DIFF0                # the ramp starts where it ends
    xs.append(x_end)
    xs = sorted(set(xs))
    inner = [(x, step_y(g, min(x, rr["points"][-1][0]))) for x in xs]
    centre = inner + [(x, -y) for x, y in reversed(inner)]
    outer_l = [(X_FLOOR0, FLOOR_HALF), (x_end, FLOOR_HALF)] + \
        list(reversed(inner))
    outer_r = [(x, -y) for x, y in outer_l]
    t = math.tan(math.radians(DIFFUSER_DEG))
    import fs_aero as A
    x_te = A.REAR_TIRE_TE_X + 250.0 - A.MARGIN - 38.0   # behind the tires,
    #                 short of T 8.2.3a with the fences' rounds to spare
    z_te = RIDE_Z + (x_te - X_DIFF0) * t
    ramp = [(X_DIFF0, RIDE_Z), (x_te, z_te), (x_te, z_te + THICK),
            (X_DIFF0, RIDE_Z + THICK)]
    fence = [(FENCE_X0, RIDE_Z), (X_DIFF0, RIDE_Z), (x_te, z_te),
             (x_te, FENCE_TOP[1]), (FENCE_X0, FENCE_TOP[0])]
    area_thin = poly_area(centre)
    area_thick = 2 * poly_area(outer_l)
    ramp_len = (x_te - X_DIFF0) / math.cos(math.radians(DIFFUSER_DEG))
    area_ramp = ramp_len * 2 * FLOOR_HALF
    area_fence = 2 * poly_area(fence)
    vents = sum(math.pi * VENT_D ** 2 / 4.0 for _ in VENTS)
    return {"centre": centre, "outer_l": outer_l, "outer_r": outer_r,
            "ramp": ramp, "fence": fence, "x_te": x_te, "z_te": z_te,
            "areas_m2": {"thin_5mm": area_thin * 1e-6,
                         "thick_10mm": area_thick * 1e-6,
                         "diffuser_10mm": area_ramp * 1e-6,
                         "fences_3mm": area_fence * 1e-6,
                         "vents": vents * 1e-6}}


def poly_area(p):
    a = 0.0
    for i in range(len(p)):
        x0, y0 = p[i]
        x1, y1 = p[(i + 1) % len(p)]
        a += x0 * y1 - x1 * y0
    return abs(a) / 2.0


def sandwich_kg_m2(t):
    return (2 * FACE * SKIN_KG_M3 + (t - 2 * FACE) * CORE_KG_M3) * 1e-3


def sandwich_e_gpa(t):
    """The modulus a SOLID plate t thick needs for the sandwich's bending
    stiffness: D = E_f t_f d^2 / 2 (thin faces, d between their centres)
    over t^3 / 12. Core shear is ignored (it softens a sandwich under a
    point load): the FEM's deflections are low by that much."""
    d = t - FACE
    return SKIN_E_GPA * FACE * d * d / 2.0 / (t ** 3 / 12.0)


def undertray_layup_kg(u):
    a = u["areas_m2"]
    m = (a["thin_5mm"] * sandwich_kg_m2(THIN)
         + (a["thick_10mm"] + a["diffuser_10mm"]) * sandwich_kg_m2(THICK)
         + a["fences_3mm"] * FENCE * SKIN_KG_M3 * 1e-3
         - a["vents"] * sandwich_kg_m2(THICK))
    return m


def fem_material():
    """One material per study: the SMALLER equivalent modulus (the 10 mm
    zones'), so the 5 mm centre and the 3 mm solid fences are softer than
    built and the deflections are upper bounds (but for core shear)."""
    e = min(sandwich_e_gpa(THIN), sandwich_e_gpa(THICK))
    return {"young_gpa": round(e, 3), "poisson": 0.30,
            "density_kg_m3": 1550.0, "yield_mpa": 300.0}


def mount_points(g):
    """Where the undertray is held: on each lower rail's line, and under
    each floor cross on the centre line (x, y) on the 5 mm zone's top."""
    pts = []
    rr = _member(g, "Rear lower rail L")
    for x in (330.0, 620.0, 900.0, 1140.0, 1330.0, 1520.0,
              rr["points"][-1][0] - 5.0):
        y = rail_y(g, x)
        pts += [(x, y), (x, -y)]
    for nm in ("Seat cross", "MH base", "Rear bay floor cross 1",
               "Rear bay floor cross 2", "Rear bottom"):
        try:
            m = _member(g, nm)
        except SystemExit:
            continue
        pts.append((m["points"][0][0], 0.0))
    return pts


def nose():
    """The nose's two stations (front view rounded rectangles) and the
    numbers T 2.3.4 reads."""
    a, b = NOSE_TIP, NOSE_REAR
    L = NOSE_REAR_X - NOSE_TIP_X
    slopes = {
        "sides_deg": math.degrees(math.atan((b["half"] - a["half"]) / L)),
        "top_deg": math.degrees(math.atan((b["z"][1] - a["z"][1]) / L)),
        "bottom_deg": math.degrees(math.atan((a["z"][0] - b["z"][0]) / L))}
    return {"tip": a, "rear": b, "x": (NOSE_TIP_X, NOSE_REAR_X),
            "corner_r": NOSE_CORNER_R, "edge_r": NOSE_EDGE_R,
            "slopes": slopes}


def sidepod(g):
    """Each sidepod's front and rear section (left side; the right is the
    mirror): inner edge outboard of the side impact structure."""
    st = []
    for i, x in enumerate(POD_X):
        y_in = side_y(g, x) + POD_GAP
        st.append({"x": x, "y_in": y_in, "y_out": POD_OUT[i],
                   "zb": RIDE_Z + THICK + 1.0, "zt": POD_TOP[i]})
    return st


def design(g):
    return {"undertray": undertray(g), "nose": nose(),
            "sidepod": sidepod(g), "mounts": mount_points(g)}


# --- building -------------------------------------------------------------------
def _ok(r, what):
    failed = r.get("regen", {}).get("failed", []) if isinstance(r, dict) \
        else []
    if (isinstance(r, dict) and r.get("error")) or failed:
        raise SystemExit(f"{what}: {failed or r}")
    return r


def _add(d, feat, what=None):
    return _ok(d.call("add_feature", feature=feat), what or feat["name"])["id"]


def _sketch(d, name, plane, ents):
    return _add(d, {"type": "Sketch", "name": name, "plane": plane,
                    "entities": ents})


def _extrude(d, name, sk, dist, mode="new_body"):
    return _add(d, {"type": "Extrude", "name": name, "sketch_id": sk,
                    "distance": float(dist), "mode": mode,
                    "end_mode": "blind"})


def _arc(c, r, a0, a1):
    return {"type": "arc", "center": [float(c[0]), float(c[1])],
            "radius": float(r), "start_angle_deg": float(a0),
            "end_angle_deg": float(a1)}


def _line(a, b):
    return {"type": "line", "a": [float(a[0]), float(a[1])],
            "b": [float(b[0]), float(b[1])]}


def rounded_rect(u0, u1, v0, v1, r):
    return [_line((u0 + r, v0), (u1 - r, v0)), _arc((u1 - r, v0 + r), r, -90, 0),
            _line((u1, v0 + r), (u1, v1 - r)), _arc((u1 - r, v1 - r), r, 0, 90),
            _line((u1 - r, v1), (u0 + r, v1)), _arc((u0 + r, v1 - r), r, 90, 180),
            _line((u0, v1 - r), (u0, v0 + r)), _arc((u0 + r, v0 + r), r, 180, 270)]


def pod_section(s, side, inner=False):
    """A sidepod's section in its YZ plane (u = y), left side mirrored by
    `side`: square at the inner and bottom edges (open: the frame and the
    floor close them), the outer-top corner rounded POD_R. `inner`: the
    skin's inside, moved in SHELL from the outer face and the top and
    carried 5 mm through the open sides so the cut opens them."""
    rt = POD_R
    yi, yo, zb, zt = s["y_in"], s["y_out"], s["zb"], s["zt"]
    if inner:
        yi, yo, zb, zt, rt = yi - 5.0, yo - SHELL, zb - 5.0, zt - SHELL, \
            rt - SHELL
    pts = [((yi, zb), (yo, zb)), ((yo, zb), (yo, zt - rt)),
           ((yo - rt, zt), (yi, zt)), ((yi, zt), (yi, zb))]
    arc = ((yo - rt, zt - rt), rt, 0.0, 90.0)
    if side < 0:
        pts = [((-a[0], a[1]), (-b[0], b[1])) for a, b in pts]
        arc = ((-arc[0][0], arc[0][1]), rt, 90.0, 180.0)
    return [_line(a, b) for a, b in pts] + [_arc(*arc)]


def pod_station(st, x):
    """The section at x, linear between the front and rear stations."""
    a, b = st
    t = (x - a["x"]) / (b["x"] - a["x"])
    return {k: a[k] + t * (b[k] - a[k]) for k in a}


def faces_of(d):
    return [f for b in d.call("list_elements")["bodies"]
            for f in b.get("faces", [])]


def edges_of(d):
    return [e for b in d.call("list_elements")["bodies"]
            for e in b.get("edges", [])]


def _ref(e, owner=None):
    """An element reference: by the feature that CREATED its body (what
    a Fillet or Shell resolves the body by), else the one that made it."""
    return {"feature_id": owner or e["made_by"], "element": e["name"]}


def plane_faces(faces, normal, on=None, tol=0.5):
    """Planar faces with this normal (and, with `on`, through that point)."""
    out = []
    for f in faces:
        n = f.get("normal")
        if f.get("kind") != "plane" or not n:
            continue
        if sum(a * b for a, b in zip(n, normal)) < 0.999:
            continue
        if on is not None and abs(sum((c - p) * a for c, p, a in zip(
                f["centroid"], on, normal))) > tol:
            continue
        out.append(f)
    return out


def _nose_solid(d, name, x0, x1, tip, rear, r, edge_r):
    """A loft between two rounded rectangles (front view), its tip face's
    perimeter filleted edge_r. Returns (loft id, fillet id)."""
    s0 = _sketch(d, name + " tip section", T._plane_yz(x0),
                 rounded_rect(-tip["half"], tip["half"], tip["z"][0],
                              tip["z"][1], r))
    s1 = _sketch(d, name + " rear section", T._plane_yz(x1),
                 rounded_rect(-rear["half"], rear["half"], rear["z"][0],
                              rear["z"][1], r))
    lo = _add(d, {"type": "Loft", "name": name, "sketch_ids": [s0, s1],
                  "mode": "new_body"})
    body = [b for b in d.call("list_elements")["bodies"]
            if any(f.get("made_by") == lo for f in b.get("faces", []))]
    if len(body) != 1:
        raise SystemExit(f"{name}: the loft made {len(body)} bodies")
    tipf = plane_faces(body[0]["faces"], [-1.0, 0.0, 0.0], (x0, 0.0, 0.0))
    if len(tipf) != 1:
        raise SystemExit(f"{name}: expected one tip face, got {tipf}")
    eds = [e for e in body[0].get("edges", [])
           if tipf[0]["name"] in e.get("faces", [])]
    if not eds:
        raise SystemExit(f"{name}: no edges round the tip face")
    fl = _add(d, {"type": "Fillet", "name": name + " tip round",
                  "radius": float(edge_r), "edges": [_ref(e, lo) for e in eds]})
    return lo, fl


def nose_inner(N, ext=5.0):
    """The skin's inside: each station moved in by SHELL, carried linearly
    ext mm past the rear station so the cut opens the back."""
    (x0, x1), a, b = N["x"], N["tip"], N["rear"]
    L = x1 - x0
    t = (L + ext) / L

    def lerp(p, q):
        return p + (q - p) * t
    tip = {"half": a["half"] - SHELL, "z": (a["z"][0] + SHELL,
                                           a["z"][1] - SHELL)}
    rear = {"half": lerp(a["half"], b["half"]) - SHELL,
            "z": (lerp(a["z"][0], b["z"][0]) + SHELL,
                  lerp(a["z"][1], b["z"][1]) - SHELL)}
    return x0 + SHELL, x1 + ext, tip, rear


def build_nose(d, N):
    """The nose's 1.2 mm skin: the outer loft (its tip rounded NOSE_EDGE_R)
    less the same loft moved in by the skin. (A Shell of the filleted loft
    does not build: the kernel finds no wall down to 0.03 mm.)"""
    x0, x1 = N["x"]
    lo, fl = _nose_solid(d, "Nose", x0, x1, N["tip"], N["rear"],
                         N["corner_r"], N["edge_r"])
    xi0, xi1, ti, ri = nose_inner(N)
    li, fi = _nose_solid(d, "Nose inside", xi0, xi1, ti, ri,
                         N["corner_r"] - SHELL, N["edge_r"] - SHELL)
    cut = _add(d, {"type": "Boolean", "name": "Nose skin", "target_id": lo,
                   "tool_id": li, "op": "subtract"})
    return {"loft": lo, "fillet": fl, "skin": cut}


def _pod_solid(d, name, secs, side, rounds, inner=False):
    """A loft through the sidepod's sections, its front and rear caps'
    edges filleted `rounds` (front, rear) except where they meet the open
    (inner and bottom) faces. Returns the loft's id (its body's)."""
    sk = [_sketch(d, f"{name} section {i}", T._plane_yz(s["x"]),
                  pod_section(s, side, inner)) for i, s in enumerate(secs)]
    lo = _add(d, {"type": "Loft", "name": name, "sketch_ids": sk,
                  "mode": "new_body"})
    y_mid = (secs[0]["y_in"] + secs[0]["y_out"]) / 2.0
    for (x, nrm), r in zip(((secs[0]["x"], -1.0), (secs[-1]["x"], 1.0)),
                           rounds):
        body = [b for b in d.call("list_elements")["bodies"]
                if b.get("created_by") == lo]
        if len(body) != 1:
            raise SystemExit(f"{name}: {len(body)} bodies")
        fs = body[0]["faces"]
        cap = plane_faces(fs, [nrm, 0.0, 0.0], (x, 0.0, 0.0))
        if len(cap) != 1:
            raise SystemExit(f"{name}: cap at x {x}: {cap}")
        opens = {f["name"] for f in fs if f.get("normal") and (
            (abs(f["normal"][1]) > 0.95 and abs(f["centroid"][1]) < y_mid)
            or f["normal"][2] < -0.999)}
        eds = [e for e in body[0]["edges"]
               if cap[0]["name"] in e.get("faces", [])
               and not opens.intersection(e.get("faces", []))]
        if not eds:
            raise SystemExit(f"{name}: no edges at x {x}")
        _add(d, {"type": "Fillet", "name": f"{name} round x {x:.0f}",
                 "radius": float(r), "edges": [_ref(e, lo) for e in eds]})
    return lo


def build_sidepod(d, st, side):
    """One sidepod's 1.2 mm skin: the outer loft (front rounded
    POD_FRONT_R, rear POD_REAR_R) less its inside (the same, moved in by
    the skin, through the open sides). A Shell of the rounded loft does
    not build (the kernel hands it back unchanged)."""
    tag = "L" if side > 0 else "R"
    lo = _pod_solid(d, f"Sidepod {tag}", st, side,
                    (POD_FRONT_R, POD_REAR_R))
    ins = [pod_station(st, st[0]["x"] + SHELL),
           pod_station(st, st[1]["x"] - SHELL)]
    li = _pod_solid(d, f"Sidepod {tag} inside", ins, side,
                    (POD_FRONT_R - SHELL, POD_REAR_R - SHELL), inner=True)
    cut = _add(d, {"type": "Boolean", "name": f"Sidepod {tag} skin",
                   "target_id": lo, "tool_id": li, "op": "subtract"})
    return {"loft": lo, "skin": cut}


def build_undertray(d, U, fem=False):
    """The undertray as ONE body: the 5 mm centre, the 10 mm outboard
    zones, the ramp and the fences fused; its edges rounded and its vents
    cut (not in the FEM model: cosmetic there)."""
    z0 = RIDE_Z
    ids = {}
    sk = _sketch(d, "Floor centre outline", T._plane_xy(z0), T._poly(U["centre"]))
    ids["centre"] = _extrude(d, "Floor centre (5 mm sandwich)", sk, THIN)
    parts = []
    for tag, p in (("L", U["outer_l"]), ("R", U["outer_r"])):
        sk = _sketch(d, f"Floor outboard {tag} outline", T._plane_xy(z0),
                     T._poly(p))
        parts.append(_extrude(d, f"Floor outboard {tag} (10 mm sandwich)", sk,
                              THICK))
    sk = _sketch(d, "Diffuser profile", T._plane_xz(FLOOR_HALF),
                 T._poly(U["ramp"]))
    parts.append(_extrude(d, "Diffuser (10 mm sandwich)", sk,
                          2 * FLOOR_HALF))
    for tag, yf in (("L", FLOOR_HALF), ("R", -FLOOR_HALF + FENCE)):
        sk = _sketch(d, f"Fence {tag} profile", T._plane_xz(yf),
                     T._poly(U["fence"]))
        parts.append(_extrude(d, f"Diffuser fence {tag}", sk, FENCE))
    target = ids["centre"]
    for tool in parts:
        target = _add(d, {"type": "Boolean", "name": f"fuse {tool}",
                          "target_id": target, "tool_id": tool, "op": "union"})
    ids["body"] = target
    if fem:
        return ids
    body = [b for b in d.call("list_elements")["bodies"]]
    if len(body) != 1:
        raise SystemExit(f"undertray: {len(body)} bodies after the fuse")
    eds = [e for e in body[0]["edges"] if not e.get("smooth")]
    # An edge the app says starts no blend (its faces meet tangentially:
    # a floor outline that lands on a frame member's line does that) is
    # left out, named, and the fillet tried again
    import re
    r = None
    for _ in range(12):
        try:
            r = d.call("add_feature", feature={
                "type": "Fillet", "name": "Undertray edges",
                "radius": EDGE_R,
                "edges": [_ref(e, body[0]["created_by"]) for e in eds]})
        except Exception as ex:  # noqa: BLE001 - the refusal names the edge
            m = re.search(r"edge '([^']+)' starts no blend", str(ex))
            if m:
                eds = [e for e in eds if e["name"] != m.group(1)]
                continue
            # a sliver the radius does not fit in (the frame's rear plane
            # left one at the floor's corner): the edges there are left out
            m = re.search(r"near \(([-\d.]+), ([-\d.]+), ([-\d.]+)\)",
                          str(ex))
            if not m:
                raise
            p = [float(v) for v in m.groups()]
            keep = [e for e in eds if sum((a - b) ** 2 for a, b in
                                          zip(e["midpoint"], p)) ** 0.5
                    > max(5.0, e.get("length_mm", 0.0) / 2 + 1.0)]
            if len(keep) == len(eds):
                r = None
                break
            eds = keep
            continue
        break
    if r is None:
        # On the frame round's rear plane the floor's end and the
        # diffuser's start leave a 1.7 mm step whose edges no radius
        # builds on: the floor goes unrounded (the aero stage's to fix:
        # scratch/fs_ev/coordination.md), the rest of it as designed
        print("undertray: no edge fillet builds (a 1.7 mm step at the "
              "rear plane); left sharp", flush=True)
        ids["round"] = None
    else:
        ids["round"] = _ok(r, "Undertray edges")["id"]
    sk = _sketch(d, "Vents (T 2.3.3)", T._plane_xy(z0 - 5.0),
                 [T._circle(c, VENT_D / 2.0) for c in VENTS])
    ids["vents"] = _extrude(d, "Vents", sk, THICK + 10.0, mode="cut")
    return ids


# --- the T 8.3 cases on the undertray (an aero device: T 8.1.1) ---------------
T831_N, T831_MAX_MM = 200.0, 10.0
T832_N, T832_MAX_MM = 50.0, 25.0
T831_R = math.sqrt(225.0 * 100.0 / math.pi) + 1.5   # as fs_aero.T831_R
POINT_R = 10.0        # a "point" (T 8.3.2): the facets within 10 mm (a
#                     10 mm mesh leaves none within the wings' 6 mm on a flat face)


def face_on(faces, normal, p, what, largest=False):
    """The planar face with this normal through p, nearest p (`largest`:
    the biggest of them, where a small face's centroid sits nearer)."""
    n = np.asarray(normal, float)
    n = n / np.linalg.norm(n)
    c = []
    for f in faces:
        fn = f.get("normal")
        if not fn or float(np.dot(fn, n)) < 0.999:
            continue
        if abs(float(np.dot(np.asarray(f["centroid"]) - p, n))) > 0.5:
            continue
        c.append(f)
    if not c:
        raise SystemExit(f"undertray: no face for {what} at {p}")
    if largest:
        return max(c, key=lambda f: f["area_mm2"])["name"]
    return min(c, key=lambda f: math.dist(f["centroid"], p))["name"]


def ramp_z(U, x, top=True):
    t = math.tan(math.radians(DIFFUSER_DEG))
    return RIDE_Z + (x - X_DIFF0) * t + (THICK / math.cos(
        math.radians(DIFFUSER_DEG)) if top else 0.0)


def undertray_supports(D, faces):
    """Fixed patches (r 12 mm) on the 5 mm zone's top at each mount: the
    GPU solver declines Pin supports, and a bolted insert on a tab holds
    the panel about as rigidly as a fixed patch says."""
    z = RIDE_Z + THIN
    return [{"type": "fixed",
             "face": face_on(faces, [0, 0, 1], np.array([x, y, z]),
                             "a mount"),
             "region": {"center_mm": [x, y, z], "radius_mm": 12.0}}
            for x, y in D["mounts"]]


def undertray_cases(D, faces):
    """(case, rule, load, limit): 200 N down over 225 cm^2 where the panel
    is least supported (the outboard zone's middle, the centre between
    the floor crosses, the diffuser's trailing half), 50 N at the points
    that move most (the diffuser's trailing corner down, a fence's top
    rear corner inboard, the floor's front outer corner down)."""
    U = D["undertray"]
    s = math.sin(math.radians(DIFFUSER_DEG))
    c = math.cos(math.radians(DIFFUSER_DEG))
    ramp_n = [-s, 0.0, c]
    zt = RIDE_Z + THICK
    xt = U["x_te"]
    out = []

    def case(name, rule, normal, p, n, direction, r, lim, largest=False):
        out.append((name, rule, {
            "type": "force", "face": face_on(faces, normal, np.array(p),
                                             name, largest),
            "magnitude": n, "direction": direction,
            "region": {"center_mm": [float(v) for v in p],
                       "radius_mm": r}}, lim))
    case("T 8.3.1 200 N on the outboard floor between mounts", "T 8.3.1",
         [0, 0, 1], (900.0, FLOOR_HALF - T831_R - 4.0, zt), T831_N,
         [0.0, 0.0, -1.0], T831_R, T831_MAX_MM)
    case("T 8.3.1 200 N on the centre floor between the crosses", "T 8.3.1",
         [0, 0, 1], (910.0, 0.0, RIDE_Z + THIN), T831_N, [0.0, 0.0, -1.0],
         T831_R, T831_MAX_MM)
    xr = xt - T831_R - 6.0
    case("T 8.3.1 200 N on the diffuser's trailing half", "T 8.3.1", ramp_n,
         (xr, 0.0, ramp_z(U, xr)), T831_N, [0.0, 0.0, -1.0], T831_R,
         T831_MAX_MM)
    xc = xt - 8.0
    case("T 8.3.2 50 N down at the diffuser's trailing corner", "T 8.3.2",
         ramp_n, (xc, FLOOR_HALF - FENCE - 8.0, ramp_z(U, xc)), T832_N,
         [0.0, 0.0, -1.0], POINT_R, T832_MAX_MM)
    case("T 8.3.2 50 N inboard at a fence's top rear corner", "T 8.3.2",
         [0, 1, 0], (xt - 10.0, FLOOR_HALF, FENCE_TOP[1] - 10.0), T832_N,
         [0.0, -1.0, 0.0], POINT_R, T832_MAX_MM, largest=True)
    case("T 8.3.2 50 N down at the floor's front outer corner", "T 8.3.2",
         [0, 0, 1], (X_FLOOR0 + 8.0, FLOOR_HALF - 8.0, zt), T832_N,
         [0.0, 0.0, -1.0], POINT_R, T832_MAX_MM)
    return out


def geometry_key(D):
    import hashlib
    import json as _j
    blob = {"u": {k: v for k, v in D["undertray"].items()
                  if k != "areas_m2"}, "mounts": D["mounts"],
            "consts": [RIDE_Z, THIN, THICK, FLOOR_HALF, X_FLOOR0, X_DIFF0,
                       DIFFUSER_DEG, FENCE, FENCE_X0, FENCE_TOP]}
    return hashlib.sha1(_j.dumps(blob, sort_keys=True,
                                 default=str).encode()).hexdigest()
