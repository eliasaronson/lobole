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
DROP = re.compile(r"ISO \d|DIN \d|\bnut\b|washer|\bbolt\b|screw|rivet|"
                  r"\btab\b|\btab \d|tabs-| web$|hose|Brake line|harness|"
                  r"cable|conduit|clamp|bead|insert$|rod end|clevis|"
                  r"overflow|header", re.I)

# The diffuser variants: name -> ramp angle (deg); 0 = no diffuser
VARIANTS = {"diff12": B.DIFFUSER_DEG, "flat": 0.0, "diff8": 8.0}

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
    if re.match(r"susp_(front|rear)/wheel_..-(tire|rim)|"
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


def build_undertrays(c, g, angles, tmp):
    """Each angle's undertray built in the app (a scratch project) and
    exported as STL; {angle: (V, F)}."""
    out = {}
    c.call("new_project")
    for i, deg in enumerate(angles):
        name = f"Undertray {deg:g} deg"
        c.call("add_part", name=name)
        c.call("set_active_part", part=name)
        U = B.undertray(g, diffuser_deg=deg)
        B.build_undertray(c, U)
        cg = c.call("check_geometry")
        if not cg.get("valid", True):
            raise SystemExit(f"{name}: check_geometry {cg}")
        path = os.path.join(tmp, f"undertray_{deg:g}.stl")
        r = c.call("export_stl", path=path, stl_deflection_mm=DEFLECTION_MM)
        if not r.get("watertight"):
            print(f"   {name}: export not watertight: {r}", flush=True)
        out[deg] = read_stl(path)
    return out


def split_undertray(V, F, x_diff0):
    """The floor ahead of the rear plane, and the diffuser (the ramp and
    the fences) behind it: a triangle by its centroid."""
    cen = V[F].mean(axis=1)
    fence = (np.abs(cen[:, 1]) > B.FLOOR_HALF - B.FENCE - 0.6) & \
        (cen[:, 0] > B.FENCE_X0 - 1.0) & (cen[:, 2] > B.RIDE_Z + B.THICK + 0.5)
    diff = (cen[:, 0] > x_diff0 + 0.5) | fence
    return F[~diff], F[diff]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, required=True)
    ap.add_argument("--car", default=CAR)
    ap.add_argument("--reuse-obj", action="store_true",
                    help="parse the OBJ already exported")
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
        r = c.call("export_visual", path=obj, deflection=DEFLECTION_MM)
        print(f"   exported {r.get('items')} bodies to {obj}", flush=True)
    with open(obj, "rb") as f:
        obj_hash = hashlib.sha256(f.read()).hexdigest()[:16]
    bodies = M.read_obj(obj)

    g = F.design()
    F.place_templates(g)
    U0 = B.undertray(g)
    x_diff0 = U0["x_diff0"]
    built = build_undertrays(c, g, sorted(set(VARIANTS.values())), tmp)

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

    # the car's own undertray against the generator's at the same angle
    if car_under is None:
        raise SystemExit("no undertray in the car's export")
    Vb, _ = built[B.DIFFUSER_DEG]
    lo_c, hi_c = car_under[0].min(0), car_under[0].max(0)
    lo_b, hi_b = Vb.min(0), Vb.max(0)
    dev = float(max(np.abs(lo_c - lo_b).max(), np.abs(hi_c - hi_b).max()))
    if dev > 0.5:
        raise SystemExit(f"the rebuilt undertray is {dev:.2f} mm off the "
                         f"car's: {lo_c} {hi_c} vs {lo_b} {hi_b}")

    drv, drv_info = driver()
    manifest = {"source": os.path.relpath(args.car, ROOT),
                "obj_sha256_16": obj_hash, "deflection_mm": DEFLECTION_MM,
                "min_diag_mm": MIN_DIAG_MM, "dropped_by_group": dropped,
                "x_diff0_mm": x_diff0, "undertray_rebuilt_dev_mm": dev,
                "driver": drv_info, "variants": {},
                "wheels": {"front": [0.0, S.TRACK_F_MM / 2.0,
                                     S.TIRE_LOADED_R_MM],
                           "rear": [S.WHEELBASE_MM, S.TRACK_R_MM / 2.0,
                                    S.TIRE_LOADED_R_MM],
                           "rolling_r_mm": S.TIRE_LOADED_R_MM},
                "wheelbase_mm": S.WHEELBASE_MM}
    for vn, deg in VARIANTS.items():
        d = os.path.join(OUT, "geom", vn)
        os.makedirs(d, exist_ok=True)
        V, Fu = built[deg]
        Ff, Fd = split_undertray(V, Fu, x_diff0)
        sets = dict(patches)
        sets["floor"] = [("floor", V, Ff)]
        if len(Fd):
            sets["diffuser"] = [("diffuser", V, Fd)]
        sets["driver"] = drv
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
        U = B.undertray(g, diffuser_deg=deg)
        manifest["variants"][vn] = {
            "diffuser_deg": deg, "x_te_mm": round(U["x_te"], 1),
            "z_te_mm": round(U["z_te"], 1), "patches": info,
            "undertray_layup_kg": round(B.undertray_layup_kg(U), 3)}
        print(f"   {vn}: " + ", ".join(f"{p} {v['triangles']}"
                                       for p, v in info.items()), flush=True)
    with open(os.path.join(OUT, "geom", "manifest.json"), "w") as f:
        json.dump(manifest, f, indent=1)
    print(json.dumps({k: v for k, v in manifest.items()
                      if k != "variants"}, indent=1))


if __name__ == "__main__":
    main()
