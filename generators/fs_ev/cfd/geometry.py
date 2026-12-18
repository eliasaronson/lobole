# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The car's external aero surface for OpenFOAM, from the app's exports.

1. The assembled car (`scratch/fs_ev/car.lob`) is exported whole as OBJ
   (`export_visual`, every placed body a named mesh, mm, Z up).
2. Each body is sorted into a PATCH by its occurrence name (the forces
   are read per patch): the front wing, the rear wing, the floor, the
   diffuser (the undertray behind the rear plane, and its fences), the
   body (nose, sidepods, panels), the front and rear wheels (rotating
   walls), the suspension, the chassis (frame, cockpit, accumulator,
   systems: what shows through the open rear bay) and the driver.
   Fasteners, tabs, hoses, cables and brake lines are left out, and so is
   any body under MIN_DIAG_MM across: they are smaller than the mesh's
   cells there and inside the bodywork besides; what is dropped is
   listed in the manifest.
3. The undertray variants (no diffuser, another ramp angle) are built in
   the app by `fs_bodywork.build_undertray` from the same frame design,
   exported as STL and put in place of the car's undertray. The
   variant at the car's own angle is built too and checked against the
   car's undertray (its bounding box to 0.5 mm), so every variant is the
   generator's part.
4. The export is of the assembly `car.lob` opens on, `Car`, which has no
   driver (the seated one is in `Car with driver`), so a helmet (Percy's
   300 mm head circle, T 4.3.2, as a sphere: the car's driver's head is
   the same sphere) and a torso (an ellipsoid on the hip-shoulder line,
   shoulders 440 mm wide) are added here, labelled as the CFD's own. The
   car's driver adds arms and legs inside the cockpit, which this
   leaves out.

Only the left half (y >= 0) is kept: a body is kept when any of it lies
at y >= 0, and snappyHexMesh cuts what crosses the symmetry plane.

Run: tools/nix-run "python3 generators/fs_ev/cfd/geometry.py --port P"
Writes scratch/fs_ev/cfd/geom/<variant>/<patch>.stl (metres) and
manifest.json.
"""
import argparse
import hashlib
import json
import math
import os
import re
import struct
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
GEN = os.path.dirname(HERE)
ROOT = os.path.abspath(os.path.join(GEN, "..", ".."))
sys.path.insert(0, HERE)
sys.path.insert(0, GEN)
sys.path.insert(0, os.path.join(ROOT, "python"))

import objmesh as M                   # noqa: E402
import fs_spec as S                   # noqa: E402
import fs_bodywork as B               # noqa: E402
import fs_templates as T              # noqa: E402

OUT = os.path.join(ROOT, "scratch", "fs_ev", "cfd")
CAR = os.path.join(ROOT, "scratch", "fs_ev", "car.lob")

DEFLECTION_MM = 0.3     # the export's chord tolerance: under a tenth of
#                         the finest cell (2.5 mm)
MIN_DIAG_MM = 50.0      # a body smaller across than this is left out
DROP = re.compile(r"ISO \d|DIN \d|ASME B\d|\bnut\b|washer|\bbolt\b|screw|rivet|"
                  r"\btab\b|\btab \d|tabs-| web$|hose|Brake line|harness|"
                  r"cable|conduit|clamp|bead|insert$|rod end|clevis|"
                  r"overflow|header", re.I)

# The variants: name -> {"undertray": fs_bodywork.undertray's cfg (None:
# as built), "wings": fs_aero element lists {"front": [...], "rear":
# [...]} (absent: the car's own wings)}. "built" is the car as built; the
# rest are the rounds' alternatives (the CFD round 1's diff12 / flat /
# diff8 were the short 12 deg ramp's, no longer buildable: their numbers
# stay in their runs and in the manifest).
VARIANTS = {
    "built": {},
    # the underbody round (README "Aero (CFD)"): the tunnels' walls and
    # strakes, and a bigger expansion
    "t2": {"undertray": {"tunnels": True, "centre_deg": 15.0,
                         "strakes_centre": 2, "wall_top_te": 175.0}},
    "t0": {"undertray": {"tunnels": True, "centre_deg": 15.0,
                         "strakes_side": 0, "strakes_centre": 0,
                         "wall_top_te": 175.0}},
    "t4": {"undertray": {"tunnels": True, "centre_deg": 15.0,
                         "strakes_side": 4, "strakes_centre": 3,
                         "wall_top_te": 175.0}},
    "tnw": {"undertray": {"tunnels": True, "centre_deg": 15.0,
                          "strakes_centre": 2, "walls": False}},
    # the kick early and steep, from the sidepod's tail to the wishbone,
    # then flat under it (its front leg at droop is the roof's ceiling)
    "t6": {"undertray": {"tunnels": True, "tunnel_x0": 1140.0,
                         "a1_deg": 6.0, "x_a1_end": 1290.0,
                         "centre_deg": 15.0, "strakes_centre": 2,
                         "wall_top_te": 175.0}},
    "tbig": {"undertray": {"tunnels": True, "a2_deg": 20.0,
                           "centre_deg": 18.0, "strakes_centre": 2,
                           "wall_top_te": 200.0}},
}


def _wing_variants():
    """The balance round's wings (README "Aero (CFD)"): the front wing's
    main element split clear of the AIP in front view (T 3.19.4), its flaps
    raised or a third element added; the rear wing's flaps trimmed. Each
    variant is a whole wing in fs_aero's terms."""
    import copy
    import fs_aero as A
    half = A.FRONT_OUTER_Y - A.VAR_KOZ_W - A.MARGIN
    le_x = A.FRONT_TIRE_LE_X - 700.0 + A.MARGIN + 8.0
    yc = 225.0      # round 2: the main element split there
    out_ = (half - A.PLATE + 1.0)

    def main(ch, al):
        return {"name": "FW main", "chord": ch, "alpha": al,
                "le": (le_x, None), "span": [(yc, out_), (-out_, -yc)],
                "open_ends": []}

    def flap(nm, after, ch, al, dx=10.0, dz=12.0, yi=226.0):
        return {"name": nm, "chord": ch, "alpha": al,
                "after": (after, dx, dz),
                "span": [(yi, out_), (-out_, -yi)], "open_ends": []}
    # with an inner endplate (223.5-226, outboard of the nose's 217 + 5
    # and the footwell's panels' 221): every element from |y| 225
    ie = yc - A.PLATE + 1.0

    def rear(a1, a2, c2):
        els = copy.deepcopy(A.rear_wing()["elements"])
        els[1]["alpha"], els[2]["alpha"], els[2]["chord"] = a1, a2, c2
        return els
    return {
        "FA": [main(300.0, 3.0), flap("FW flap", "FW main", 200.0, 28.0)],
        "FB": [main(300.0, 5.0), flap("FW flap", "FW main", 225.0, 34.0)],
        "FC": [main(270.0, 4.0), flap("FW flap", "FW main", 170.0, 24.0),
               flap("FW flap 2", "FW flap", 115.0, 42.0, 8.0, 9.0)],
        "FBi": {"elements": [main(300.0, 5.0),
                             flap("FW flap", "FW main", 225.0, 34.0,
                                  yi=yc)], "inner_endplate_y": ie},
        "FCi": {"elements": [main(270.0, 4.0),
                             flap("FW flap", "FW main", 170.0, 24.0, yi=yc),
                             flap("FW flap 2", "FW flap", 115.0, 42.0, 8.0,
                                  9.0, yi=yc)], "inner_endplate_y": ie},
        "RA": rear(22.0, 38.0, 155.0),
        "RB": rear(20.0, 32.0, 140.0)}


UNDER_FOR_WINGS = {}       # the underbody the wing variants sit on


def _add_wing_variants():
    W = _wing_variants()
    for name, f, r in (("w1", "FA", None), ("w2", "FB", "RA"),
                       ("w3", "FC", "RB"), ("w4", "FCi", None),
                       ("w5", "FBi", None)):
        wings = {"front": W[f]}
        if r:
            wings["rear"] = W[r]
        VARIANTS[name] = {"undertray": UNDER_FOR_WINGS, "wings": wings,
                          "wing_names": [f, r or "R0"]}


_add_wing_variants()


def _balance_variants():
    """The balance round on the raised bulkhead (README "Aero (CFD)",
    round 3): the front wing's main element continuous again (under the
    AIP in front view), its flap steeper; the rear wing's main flatter or
    its second flap gone. Each a whole wing in fs_aero's terms."""
    import copy
    import fs_aero as A
    fw, rw = A.front_wing()["elements"], A.rear_wing()["elements"]

    def front(flap_deg, main_deg=None, flap_chord=None):
        e = copy.deepcopy(fw)
        e[1]["alpha"] = flap_deg
        if main_deg is not None:
            e[0]["alpha"] = main_deg
        if flap_chord is not None:
            e[1]["chord"] = flap_chord
        return e

    def rear(main_deg=None, two=False, flaps=None):
        e = copy.deepcopy(rw)
        if main_deg is not None:
            e[0]["alpha"] = main_deg
        if flaps is not None:
            e[1]["alpha"], e[2]["alpha"] = flaps
        return e[:2] if two else e
    # (k1-k4 asked for more front, as the split wing had too little: the
    # continuous wing under the raised bulkhead made far more, 70 % front
    # on COARSE, so the m's take the front down and the rear back up to
    # round 1's flaps)
    return {"k1": {"front": front(40.0), "rear": rear(main_deg=3.0)},
            "k2": {"front": front(40.0), "rear": rear(two=True)},
            "k3": {"rear": rear(two=True)},
            "k4": {"front": front(40.0)},
            # (the main element stays at 5 deg: at 3 its pylon's top edge
            # left it at the trailing edge and the wing's fuse was refused)
            "m1": {"front": front(22.0), "rear": rear(flaps=(25.0, 45.0))},
            "m2": {"front": front(28.0), "rear": rear(flaps=(25.0, 45.0))},
            "m4": {"front": front(25.0), "rear": rear(flaps=(25.0, 45.0))}}


for _n, _w in _balance_variants().items():
    VARIANTS[_n] = {"wings": _w}
# the car as built in round 3 (the raised bulkhead, the continuous front
# wing): its own name, so the cases of the round before stay apart
VARIANTS["b3"] = {}
# the car after the followers round: the front wing 7 mm higher
# (fs_aero.GROUND_MIN 52) for fs_dynamics' braking case
VARIANTS["fol"] = {}
# the same car with the front wing at round 3's height (GROUND_MIN 45,
# its endplates' bottoms 3 mm under): which of the drop from round 3 is
# the wing's 7 mm and which the car's (README "Aero (CFD)")
# (the car's own front wing patch moved down, pylons and stays with it:
# the same tessellation as "fol", only the height differs)
VARIANTS["fol45"] = {"move": {"front_wing": [0.0, 0.0, -7.0]}}
# the car after round 19-20: the front wing 1.2 mm higher (GROUND_MIN
# 53.5), the rear wing's pylon tops inside the main element, the rear ARB
# behind the rear plane
VARIANTS["r20"] = {}

HELMET_D = T.PERCY_HEAD_D          # T 4.3.2: the head WITH helmet
SHOULDER_W = 440.0                 # a 95th-percentile male's shoulder
#                                    breadth (~465 bideltoid; inside a
#                                    seat 458 wide): the CFD's estimate
TORSO_DEPTH = 240.0                # chest depth, the same kind of number


def patch_of(name):
    """The patch a body's occurrence name goes to, or None (dropped)."""
    if name.startswith("Aero (car)/Front wing"):
        return "front_wing"
    if name.startswith("Aero (car)/Rear wing"):
        return "rear_wing"
    if DROP.search(name):
        return None
    if name.startswith("Bodywork (car)/Undertray, nose and sidepods/Undertray"):
        return "undertray"
    if name.startswith("Bodywork (car)/"):
        return "body"
    # (a one-body tire's name ends at its corner, "tire_FL [2/30]": the
    # round after the dynamics round's sent it to the suspension's patch,
    # a fixed wall)
    if re.match(r"susp_(front|rear)/(tire|rim)_..([- ]|$)|"
                r"susp_(front|rear)/wheelcentre|susp_(front|rear)/hub_..-wheel", name):
        return "wheel_f" if name.startswith("susp_front") else "wheel_r"
    if name.startswith("susp_"):
        return "suspension"
    if name.split("/")[0] in ("Frame (car)", "Cockpit (car)", "Accumulator",
                              "Systems (car)"):
        return "chassis"
    return None


def ellipsoid(c, ax, n=24):
    """A closed triangulated ellipsoid: centre c, semi-axes as the columns
    of ax (3x3), mm."""
    th = np.linspace(0, math.pi, n + 1)
    ph = np.linspace(0, 2 * math.pi, 2 * n, endpoint=False)
    V = [[0, 0, 1]]
    for t in th[1:-1]:
        for p in ph:
            V.append([math.sin(t) * math.cos(p), math.sin(t) * math.sin(p),
                      math.cos(t)])
    V.append([0, 0, -1])
    V = np.asarray(V)
    m = 2 * n
    F = []
    for j in range(m):
        F.append([0, 1 + j, 1 + (j + 1) % m])
    for i in range(n - 2):
        a, b = 1 + i * m, 1 + (i + 1) * m
        for j in range(m):
            j1 = (j + 1) % m
            F.append([a + j, b + j, b + j1])
            F.append([a + j, b + j1, a + j1])
    last = len(V) - 1
    a = 1 + (n - 2) * m
    for j in range(m):
        F.append([a + j, last, a + (j + 1) % m])
    return np.asarray(c) + V @ np.asarray(ax).T, np.asarray(F)


def driver():
    """The helmet and the torso, from Percy's circles (fs_templates)."""
    p = T.percy()
    hx, hz = p["head"]
    r = HELMET_D / 2.0
    helmet = ellipsoid((hx, 0.0, hz), np.diag([r, r, r]))
    (x0, z0), (x1, z1) = p["hip"], p["shoulder"]
    ln = math.hypot(x1 - x0, z1 - z0)
    u = np.array([(x1 - x0) / ln, 0.0, (z1 - z0) / ln])    # along the back
    w = np.array([-u[2], 0.0, u[0]])                       # chest normal
    c = ((x0 + x1) / 2.0, 0.0, (z0 + z1) / 2.0)
    ax = np.column_stack([w * TORSO_DEPTH / 2.0, [0, SHOULDER_W / 2.0, 0],
                          u * (ln / 2.0 + 90.0)])
    torso = ellipsoid(c, ax)
    return [("helmet", *helmet), ("torso", *torso)], {
        "helmet_centre_mm": [round(hx, 1), 0.0, round(hz, 1)],
        "helmet_d_mm": HELMET_D, "torso_centre_mm": [round(v, 1) for v in c],
        "shoulder_w_mm": SHOULDER_W, "torso_depth_mm": TORSO_DEPTH,
        "source": "fs_templates.percy() (T 4.3); widths the CFD's estimate"}


def read_stl(path):
    """Binary STL -> (V, F), vertices merged."""
    with open(path, "rb") as f:
        data = f.read()
    n = struct.unpack("<I", data[80:84])[0]
    rec = np.frombuffer(data[84:84 + 50 * n], dtype=np.dtype(
        [("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
    P = rec["v"].reshape(-1, 3).astype(np.float64)
    V, inv = np.unique(np.round(P, 4), axis=0, return_inverse=True)
    return V, inv.reshape(-1, 3)


def build_undertrays(c, g, cfgs, tmp):
    """Each undertray configuration built in the app (a scratch project)
    and exported as STL; {key: (V, F)}, key the cfg's JSON."""
    out = {}
    c.call("new_project")
    for i, (key, cfg) in enumerate(cfgs.items()):
        name = f"Undertray {i}"
        c.call("add_part", name=name)
        c.call("set_active_part", part=name)
        U = B.undertray(g, cfg)
        # unrounded, no vents (its FEM model's form): 1.2 mm rounds and
        # 30 mm holes are under the mesh's cells
        B.build_undertray(c, U, fem=True)
        cg = c.call("check_geometry")
        if not cg.get("valid", True):
            raise SystemExit(f"{name} {key}: check_geometry {cg}")
        path = os.path.join(tmp, f"undertray_{i}.stl")
        r = c.call("export_stl", path=path, stl_deflection_mm=DEFLECTION_MM)
        if not r.get("watertight"):
            print(f"   {name}: export not watertight: {r}", flush=True)
        out[key] = read_stl(path)
    return out


def build_wings(c, wings, tmp, tag):
    """A wing variant's wings built in the app by fs_aero.build_wing (as
    the aero stage builds them) and exported as STL: {"front_wing": (V, F),
    "rear_wing": ...} for the wings the variant names."""
    import fs_aero as A
    W = {"front": A.front_wing, "rear": A.rear_wing}
    out = {}
    for side, spec in wings.items():
        # an element list, or {"elements": [...], other wing keys}
        if isinstance(spec, dict):
            w = dict(W[side](spec["elements"]),
                     **{k: v for k, v in spec.items() if k != "elements"})
        else:
            w = W[side](spec)
        dw = A.design(wings=[w])[w["name"]]
        c.call("new_project")
        c.call("add_part", name=w["name"])
        c.call("set_active_part", part=w["name"])
        A.build_wing(c, dw, log=lambda *a: None)
        path = os.path.join(tmp, f"{tag}_{side}.stl")
        r = c.call("export_stl", path=path, stl_deflection_mm=DEFLECTION_MM)
        if not r.get("watertight"):
            print(f"   {tag} {side}: export not watertight: {r}", flush=True)
        out[f"{side}_wing"] = read_stl(path)
    return out


def split_undertray(V, F, U):
    """The floor ahead of the diffuser, and the diffuser (the tunnels
    from their kick, the centre ramp behind the rear plane, the walls and
    the strakes) behind it: a triangle by its centroid."""
    cen = V[F].mean(axis=1)
    diff = cen[:, 0] > U["x_diff0"] + 0.5
    if U.get("tunnel_x0") is not None:
        diff |= (cen[:, 0] > U["tunnel_x0"] + 0.5) & \
            (np.abs(cen[:, 1]) > U["tunnel_y_in"] - 0.5)
    return F[~diff], F[diff]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, required=True)
    ap.add_argument("--car", default=CAR)
    ap.add_argument("--reuse-obj", action="store_true",
                    help="parse the OBJ already exported")
    ap.add_argument("--variants", default=None,
                    help="comma-separated VARIANTS to write (default all)")
    ap.add_argument("--no-car-check", action="store_true",
                    help="the export's undertray is not the generator's "
                    "as built (variants against an older export)")
    args = ap.parse_args()
    from lobole.client import Client
    import fs_frame as F
    c = Client(port=args.port, timeout=900.0)
    os.makedirs(OUT, exist_ok=True)
    tmp = os.path.join(OUT, "geom", "export")
    os.makedirs(tmp, exist_ok=True)
    obj = os.path.join(tmp, "car.obj")
    if not args.reuse_obj:
        c.request("open_project", {"path": args.car}, timeout=900)
        r = c.call("export_visual", path=obj, deflection_mm=DEFLECTION_MM)
        print(f"   exported {r.get('items')} bodies to {obj}", flush=True)
    with open(obj, "rb") as f:
        obj_hash = hashlib.sha256(f.read()).hexdigest()[:16]
    bodies = M.read_obj(obj)

    g = F.design()
    F.place_templates(g)
    names = list(VARIANTS) if not args.variants else \
        args.variants.split(",")
    bad = [n for n in names if n not in VARIANTS]
    if bad:
        raise SystemExit(f"unknown variants {bad}; known: {list(VARIANTS)}")
    cfgs = {}
    for n in names + ["built"]:
        cfg = VARIANTS[n].get("undertray") or {}
        cfgs[json.dumps(cfg, sort_keys=True)] = cfg
    built = build_undertrays(c, g, cfgs, tmp)
    wing_sets = {n: build_wings(c, VARIANTS[n]["wings"], tmp, n)
                 for n in names if VARIANTS[n].get("wings")}

    patches = {}
    dropped = {}
    car_under = None
    for name, (V, Fc) in bodies.items():
        if V[:, 1].max() < 0.0:
            continue                       # the right half
        p = patch_of(name)
        diag = float(np.linalg.norm(V.max(0) - V.min(0)))
        if p is None or (diag < MIN_DIAG_MM and p not in
                         ("front_wing", "rear_wing")):
            key = name.split("/")[0]
            dropped[key] = dropped.get(key, 0) + 1
            continue
        if p == "undertray":
            car_under = (V, Fc)
            continue
        patches.setdefault(p, []).append((name, V, Fc))

    # the car's own undertray against the generator's as built
    if car_under is None:
        raise SystemExit("no undertray in the car's export")
    Vb, _ = built[json.dumps({}, sort_keys=True)]
    lo_c, hi_c = car_under[0].min(0), car_under[0].max(0)
    lo_b, hi_b = Vb.min(0), Vb.max(0)
    dev = float(max(np.abs(lo_c - lo_b).max(), np.abs(hi_c - hi_b).max()))
    if dev > 0.5 and not args.no_car_check:
        raise SystemExit(f"the rebuilt undertray is {dev:.2f} mm off the "
                         f"car's: {lo_c} {hi_c} vs {lo_b} {hi_b}")

    drv, drv_info = driver()
    mpath = os.path.join(OUT, "geom", "manifest.json")
    old = {}
    if os.path.exists(mpath):
        with open(mpath) as f:
            old = json.load(f).get("variants", {})
    manifest = {"source": os.path.relpath(args.car, ROOT),
                "obj_sha256_16": obj_hash, "deflection_mm": DEFLECTION_MM,
                "min_diag_mm": MIN_DIAG_MM, "dropped_by_group": dropped,
                "undertray_rebuilt_dev_mm": dev,
                "driver": drv_info, "variants": old,
                "wheels": {"front": [0.0, S.TRACK_F_MM / 2.0,
                                     S.TIRE_LOADED_R_MM],
                           "rear": [S.WHEELBASE_MM, S.TRACK_R_MM / 2.0,
                                    S.TIRE_LOADED_R_MM],
                           "rolling_r_mm": S.TIRE_LOADED_R_MM},
                "wheelbase_mm": S.WHEELBASE_MM}
    for vn in names:
        d = os.path.join(OUT, "geom", vn)
        os.makedirs(d, exist_ok=True)
        cfg = VARIANTS[vn].get("undertray") or {}
        V, Fu = built[json.dumps(cfg, sort_keys=True)]
        U = B.undertray(g, cfg)
        Ff, Fd = split_undertray(V, Fu, U)
        sets = dict(patches)
        sets["floor"] = [("floor", V, Ff)]
        if len(Fd):
            sets["diffuser"] = [("diffuser", V, Fd)]
        for wp, (Vw, Fw) in wing_sets.get(vn, {}).items():
            sets[wp] = [(wp, Vw, Fw)]
        sets["driver"] = drv
        # a patch moved as a whole (mm): the same surfaces at another place
        for wp, dv in VARIANTS[vn].get("move", {}).items():
            sets[wp] = [(n_, Vi + np.asarray(dv, float), Fi)
                        for n_, Vi, Fi in sets[wp]]
        for stale in os.listdir(d):
            if stale.endswith(".stl"):
                os.remove(os.path.join(d, stale))
        info = {}
        for p, items in sorted(sets.items()):
            # one solid per patch: snappyHexMesh names the patch after it
            Vs, Fs, off = [], [], 0
            for _, Vi, Fi in items:
                Vs.append(Vi)
                Fs.append(Fi + off)
                off += len(Vi)
            Va, Fa = np.vstack(Vs), np.vstack(Fs)
            M.write_stl(os.path.join(d, f"{p}.stl"), [(p, Va, Fa)])
            info[p] = {"bodies": len(items), "triangles": int(len(Fa)),
                       "bbox_mm": [np.round(Va[np.unique(Fa)].min(0), 1)
                                   .tolist(),
                                   np.round(Va[np.unique(Fa)].max(0), 1)
                                   .tolist()]}
        # each wheel patch holds its tires (a tire sorted elsewhere is a
        # fixed wall, not a rolling one: the patch's top is then the
        # rim's, 140 mm off the axle, not the tire's)
        for p in ("wheel_f", "wheel_r"):
            top = info.get(p, {}).get("bbox_mm", [[0, 0, 0], [0, 0, 0]])[1][2]
            if top < S.TIRE_OD_MM * 0.95:
                raise SystemExit(f"{vn}: the {p} patch reaches z {top}, "
                                 "short of the tire's top: a tire's name "
                                 "missed the wheel patch (patch())")
        manifest["variants"][vn] = {
            "undertray": U["cfg"], "x_diff0_mm": round(U["x_diff0"], 1),
            "x_te_mm": round(U["x_te"], 1), "z_te_mm": round(U["z_te"], 1),
            "expansion": U["expansion"],
            "wings": VARIANTS[vn].get("wings"),
            "move": VARIANTS[vn].get("move"), "patches": info,
            "undertray_layup_kg": round(B.undertray_layup_kg(U), 3)}
        print(f"   {vn}: " + ", ".join(f"{p} {v['triangles']}"
                                       for p, v in info.items()), flush=True)
    with open(mpath, "w") as f:
        json.dump(manifest, f, indent=1)
    print(json.dumps({k: v for k, v in manifest.items()
                      if k != "variants"}, indent=1))


if __name__ == "__main__":
    main()
