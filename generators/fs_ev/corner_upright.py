# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The front upright: its design domain, topology-optimised on the GPU
under braking, cornering and bump at once, and the machined upright
modelled over the result and checked by a static study per case.

The upright is modelled in its own frame, UPRIGHT LOCAL: origin at the
wheel centre, Z along the spin axis outboard (u in fs_corner.LAYOUT), X
forward (car -X), Y up (to = Z x X). `to_local` maps a car-frame point of
the left front corner into it.
"""
import math
import sys
import time

import numpy as np

import fs_corner as C
import fs_hardpoints as H
import fs_spec as S
from pathlib import Path

_OUT = Path(S.out_dir())

# 7075-T6 plate (ASM / MatWeb: E 71.7 GPa, nu 0.33, 2810 kg/m3, Rp0.2 503
# MPa). The app's `aluminum_7075_t6` slug (v239) is used for the machined
# parts' static studies; the topology studies (run before it existed, and
# cached) carry these numbers as a study material.
MATERIAL_SLUG = "aluminum_7075_t6"
AL7075 = {"young_gpa": 71.7, "poisson": 0.33, "density_kg_m3": 2810.0,
          "yield_mpa": 503.0}
# The upright's outer radius, as its topology domain was drawn (5 mm inside
# the generic rim's 117 and 1 mm for facets). The bought rim's barrel
# allows 117.25 (fs_spec RIM_NONROT_R_MAX_MM): the upright keeps 6 mm more.
R_OUT = S.RIM_NONROT_R_MAX_MM - 6.0
GEARBOX_R = None                   # set from the gears
WALL = C.GEARBOX_WALL_MIN          # 3 mm round the gearbox (T 7.3.2: the
#                                    planetary's shield is the upright, 7075
#                                    >= 3 mm, stronger than 6061-T6)
BEARING_SEAT_R = C.BEARING["D"] / 2          # 50
SNOUT_R = BEARING_SEAT_R + 12.0              # 62: a 12 mm wall
HUB_PASS_R = C.BEARING["d"] / 2 + 1.0        # 41: the hub passes the web
BJ_BOLT_D = 12.0     # the GE 12 C's bore (SKF): the clevis bolt
TRO_BOLT_D = 8.0     # the SIKAC 8 M rod end's bore (SKF)
TOPO_ITERATIONS = 40   # SIMP settles in tens; each costs a GPU solve a case
TOPO_VF = 0.12         # of what the keep-outs leave: ~1.7 kg of 7075 of
#                        the 14 kg domain (an FS hub-motor upright with its
#                        gearbox housing is 1.5-2.5 kg)
MESH_H = 5.0           # mm: ~3 tets through the 12 mm snout wall at tet10


def frame_vectors(axle="front"):
    g = H.corner(axle, H.load()["solution"][axle])
    a = g["axis"]
    X = np.array([-1.0, 0, 0])
    Z = a / np.linalg.norm(a)
    Y = np.cross(Z, X)
    return g, X, Y, Z


def to_local(p, axle="front"):
    g, X, Y, Z = frame_vectors(axle)
    v = np.asarray(p, float) - g["WC"]
    return np.array([v @ X, v @ Y, v @ Z])


def vec_local(v, axle="front"):
    _, X, Y, Z = frame_vectors(axle)
    v = np.asarray(v, float)
    return np.array([v @ X, v @ Y, v @ Z])


SUFFIX = {"front": "FL", "rear": "RL"}


def points(g_gear, axle="front"):
    """Every point the upright is built around, in UPRIGHT LOCAL. At the
    rear "TRO" is the toe link's outer end."""
    g, X, Y, Z = frame_vectors(axle)
    kp = g["UBJ"] - g["LBJ"]
    th = math.radians(C.caliper_angle(axle))
    r_cal = C.DISC_OD / 2 - C.CALIPER["swept_h"] / 2
    return {
        "axle": axle,
        "UBJ": to_local(g["UBJ"], axle), "LBJ": to_local(g["LBJ"], axle),
        "TRO": to_local(g["TRO"], axle), "P": to_local(g["P"], axle),
        "kingpin": vec_local(kp, axle) / np.linalg.norm(kp),
        # the pads' centre and the caliper's mounting face (bolts 15 mm
        # inboard of the disc's mid-plane, ISR)
        "pad": np.array([r_cal * math.cos(th), r_cal * math.sin(th),
                         sum(C.LAYOUT["disc"]) / 2]),
        "cal_dir": np.array([math.cos(th), math.sin(th), 0.0]),
        # the caliper's inboard face, half its (estimated) width inboard
        # of the disc's mid-plane. The ISR is radial-mounted (bolts 15 mm
        # inboard of the disc's centre line); the lug carries it here on
        # that face, which takes the same forces
        "cal_face_z": sum(C.LAYOUT["disc"]) / 2 - C.CALIPER["width_est"] / 2,
        "gear_r": g_gear["envelope_r"],
        "ring_r": g_gear["ring_od"] / 2,
    }


SLEEVE_IN = C.MOTOR["od_mm"] / 2 + 1.0      # 49: round the motor
BEARING_IN_R = C.BEARING_IN["D"] / 2          # 45: the inboard seat


def profile(pts):
    """The design domain's half-section (r, z), revolved about Z: every
    place the non-rotating upright may be, inside the rim less T 2.6.4's
    5 mm, outside the motor, the carrier's bearings and boss, the gearbox
    and the hub."""
    L = C.LAYOUT
    z0 = L["motor"][0] - 4.0
    gr = pts["gear_r"] + WALL
    rr = pts["ring_r"]
    e0, e1 = L["end_wall"]
    return [(SLEEVE_IN, z0), (R_OUT, z0), (R_OUT, e1),
            (BEARING_SEAT_R, e1), (BEARING_SEAT_R, e0), (rr, e0),
            (rr, L["stage1"][1] + 1.0), (gr, L["stage1"][1] + 1.0),
            (gr, L["web"][1]), (BEARING_IN_R, L["web"][1]),
            (BEARING_IN_R, L["web"][0]), (SLEEVE_IN, L["web"][0])]


def caliper_recess(part, pts, r_in):
    """The room the caliper's inboard half takes out of the upright: a
    sector from its mounting face (the end wall's inboard plane) outboard,
    from just outside the snout to the rim limit."""
    half = math.degrees(C.caliper(pts["axle"])["len_est"] / 2 / 90.0) + 6.0
    z0 = pts["cal_face_z"]
    return _revolve(part, "caliper room",
                    [(r_in, z0), (R_OUT + 2.0, z0), (R_OUT + 2.0, z0 + 60),
                     (r_in, z0 + 60)],
                    sector_plane(C.caliper_angle(pts["axle"]) - half), 2 * half)


def loads_local(pts):
    """Per case: remote loads (force N, point mm, which face carries it) in
    UPRIGHT LOCAL. The patch force is carried by the bearing seats. The
    torque about the spin axis never goes through the bearings: in braking
    the caliper's mount takes it (F = T / r_eff at the pads); in traction
    (and regen) the fixed ring gear's seat does, as a couple on that face
    (the motor's own ~8 % through its flange is put on the ring too, the
    conservative side for the seat). The longitudinal force then acts at
    the wheel centre."""
    axle = pts["axle"]
    out = {}
    R = C.WHEEL_R_M * 1000
    for k, c in C.load_cases(axle).items():
        F = vec_local(c["F"], axle)
        rows = []
        fx_car = c["F"][0]
        Mz = -R * fx_car             # about local Z (= the spin axis)
        if k == "braking":
            rows.append({"force": F, "point": np.zeros(3), "face": "bearing"})
            r_eff = np.linalg.norm(pts["pad"][:2])
            th = math.atan2(pts["pad"][1], pts["pad"][0])
            t = np.array([-math.sin(th), math.cos(th), 0.0])
            rows.append({"force": Mz / r_eff * t, "point": pts["pad"],
                         "face": "caliper"})
        elif k == "traction":
            rows.append({"force": F, "point": np.zeros(3), "face": "bearing"})
            r = pts["ring_r"]
            zc = sum(C.LAYOUT["stage2"]) / 2
            f = Mz / (2 * r)
            rows.append({"force": np.array([0, f, 0.0]),
                         "point": np.array([r, 0, zc]), "face": "ring"})
            rows.append({"force": np.array([0, -f, 0.0]),
                         "point": np.array([-r, 0, zc]), "face": "ring"})
        else:
            rows.append({"force": F, "point": pts["P"], "face": "bearing"})
        out[k] = rows
    return out


# --- the app ---------------------------------------------------------------
from lobole.sdk import App, Plane  # noqa: E402


def _line(a, b):
    return {"type": "line", "a": [float(a[0]), float(a[1])],
            "b": [float(b[0]), float(b[1])]}


def _poly(pts):
    return [_line(pts[i], pts[(i + 1) % len(pts)]) for i in range(len(pts))]


def fresh_part(app, name):
    """The part `name`, empty: a rebuild must not stack on the last one
    (`reuse=True` APPENDS features to a part that exists)."""
    if any(p["name"] == name for p in app.parts()):
        app.call("delete_part", part=name)
    return app.part(name)


def _add(part, f):
    r = part.app.add_feature(feature=f)
    failed = (r.get("regen") or {}).get("failed")
    if failed:
        raise SystemExit(f"{f.get('name')}: {failed}")
    return r["id"]


def _revolve(part, name, pts, plane, angle=360.0):
    sk = _add(part, {"type": "Sketch", "name": name + " profile",
                     "plane": plane, "entities": _poly(pts)})
    return _add(part, {"type": "Revolve", "name": name, "sketch_id": sk,
                       "axis": {"kind": "z"}, "angle_deg": angle,
                       "mode": "new_body"})


def _rod(part, name, a, b, d):
    p = _add(part, {"type": "Curve3D", "name": name + " CL",
                    "kind": "bent_path", "radius": 2 * d,
                    "points": [[float(c) for c in a], [float(c) for c in b]]})
    return _add(part, {"type": "Pipe", "name": name, "path_id": p,
                       "outer_diameter": float(d), "wall_thickness": 0.0})


def _bool(part, name, target, tool, op):
    return _add(part, {"type": "Boolean", "name": name, "target_id": target,
                       "tool_id": tool, "op": op})


def sector_plane(angle_deg):
    """A plane through the Z axis whose U points at `angle_deg` (from +X
    toward +Y) and whose V is +Z: n = u x z."""
    a = math.radians(angle_deg)
    u = [math.cos(a), math.sin(a), 0.0]
    n = [math.sin(a), -math.cos(a), 0.0]
    return {"origin": [0, 0, 0], "normal": n, "uAxis": u}


def tro_bolt_axis(pts):
    """The tie rod's / toe link's clevis bolt. Front: vertical (local Y).
    Rear: the toe link's end sits up and behind at r 96, where vertical
    ears put one ear 13 mm further out, into T 2.6.4's 5 mm from the rim:
    there the bolt runs along the tangent, so both ears stay at r 96."""
    if pts["axle"] == "front":
        return np.array([0, 1.0, 0])
    c = pts["TRO"]
    th = math.atan2(c[1], c[0])
    return np.array([-math.sin(th), math.cos(th), 0.0])


# The bought joints the clevises carry (fs_suspension.JOINTS): the ball of a
# GE 12 E (B 10) at the ball joints, of a SAKAC 8 M rod end (B 12) at the
# tie rod / toe link. Each ear has a boss (an integral misalignment spacer)
# that the ball's faces bear on, narrower than the ball's land, so the
# housing round the ball tilts inside the slot to the bearing's own angle.
BJ_BALL_W, BJ_BOSS_D = 10.0, 14.4
BJ_TAP_END = 30.0     # the ball joints' tapped bore ends this far inboard
TRO_BALL_W, TRO_BOSS_D = 12.0, 12.0


def bosses(part, k, body, c, axis, half_slot, half_ball, d):
    """A boss on each ear's inner face, from the slot's face to the ball's."""
    if half_slot - half_ball < 0.05:
        return body
    for sg in (1.0, -1.0):
        b = _rod(part, f"{k} boss {sg:+.0f}", c + sg * axis * half_ball,
                 c + sg * axis * (half_slot + 0.5), d)
        body = _bool(part, f"+{k} boss {sg:+.0f}", body, b, "union")
    return body


def bolt_holes(part, body, pts):
    """The clevis bolts: through the ball joints along the kingpin, through
    the tie-rod end vertically (local Y); returns the body."""
    kp = pts["kingpin"]
    for k in ("UBJ", "LBJ"):
        c = pts[k]
        # from the gearbox's wall outward (a blind bore at the inner ear)
        sgn = 1.0 if c[1] > 0 else -1.0
        # the slot between the clevis ears for the wishbone's bearing
        # housing (OD 28, C 7: it tilts 10 deg inside the 12 mm slot)
        # (42 across: the wishbone's flattened leg end leaves the housing
        # inside the slot's plane; at 32 the rear LCA's front leg met the
        # arm's material beyond it)
        slot = _rod(part, f"{k} slot", c - kp * 6.0, c + kp * 6.0, 42.0)
        body = _bool(part, f"{k} clevis", body, slot, "subtract")
        body = bosses(part, k, body, c, kp, 6.0, BJ_BALL_W / 2, BJ_BOSS_D)
        # The bolt goes in from outside: under the inner ear is the arm and
        # the web (solid to the inboard bearing's seat), no room for a nut.
        # It is tapped 24 mm deep through the inner ear into the arm for a
        # steel wire thread insert (HeliCoil-type) of 21 mm, 1.75 d: the
        # bolt's full strength in 7075 (it was 6 mm of thread in the ear)
        tool = _rod(part, f"{k} bolt", c - sgn * kp * BJ_TAP_END,
                    c + sgn * kp * 40.0, BJ_BOLT_D)
        body = _bool(part, f"{k} bore", body, tool, "subtract")
        # a spot face for the head (an M12 hex's 20.9 across corners) on
        # the outer ear: the arm's end is oblique to the bolt
        spot = _rod(part, f"{k} spot face", c + sgn * kp * (6.0 + MACH["ear_t"]),
                    c + sgn * kp * 45.0, 24.0)
        body = _bool(part, f"{k} spot", body, spot, "subtract")
    c = pts["TRO"]
    b = tro_bolt_axis(pts)
    slot = _rod(part, "TRO slot", c - b * 8.0, c + b * 8.0, 29.0)
    body = _bool(part, "TRO clevis", body, slot, "subtract")
    # (the bosses run 1 mm into the ears: ending on the slot's face + 0.5
    # they ended where the thinned ears' (tro_ear_d 9, 13 off the bolt's
    # middle) cylinders touch that plane, and the union was an invalid
    # solid once the tie rod's end moved down 9 mm)
    body = bosses(part, "TRO", body, c, b, 8.5, TRO_BALL_W / 2, TRO_BOSS_D)
    tool = _rod(part, "TRO bolt", c - b * 25.0, c + b * 25.0, TRO_BOLT_D)
    body = _bool(part, "TRO bore", body, tool, "subtract")
    # spot faces for the head and the nut (M8: 14.4 across corners): the
    # ears are rods across the bolt, round where they bear
    for sg in (1.0, -1.0):
        spot = _rod(part, f"TRO spot face {sg:+.0f}", c + sg * b * 18.0,
                    c + sg * b * 40.0, 16.0)
        body = _bool(part, f"TRO spot {sg:+.0f}", body, spot, "subtract")
    return body


def caliper_lug(part, pts):
    """The caliper's bracket: a sector of the annulus from the web to the
    caliper's inboard face, round the caliper's angle."""
    web1 = C.LAYOUT["stage1"][1] + 16.0
    z1 = pts["cal_face_z"]
    half = 26.0
    plane = sector_plane(C.caliper_angle(pts["axle"]) - half)
    return _revolve(part, "caliper lug",
                    [(R_OUT - 34.0, web1 - 0.5), (R_OUT, web1 - 0.5),
                     (R_OUT, z1), (R_OUT - 34.0, z1)], plane, 2 * half)


def domain(app, pts):
    part = fresh_part(app, "upright_domain" + (
        "" if pts["axle"] == "front" else "_rear"))
    body = _revolve(part, "domain", profile(pts), Plane.xz().json())
    body = _bool(part, "domain - caliper", body,
                 caliper_recess(part, pts, C.BRAKE["cal_r"][0] - 1.0),
                 "subtract")
    body = bolt_holes(part, body, pts)
    return part


def keep_out_boxes(pts):
    """Room the wishbones' bearing housings, their legs and the rod end
    need, as boxes in UPRIGHT LOCAL: no material there."""
    z0 = C.LAYOUT["motor"][0] - 5.0
    out = []
    for k in ("UBJ", "LBJ"):
        c = pts[k]
        # the legs, from the joint inboard out of the domain
        out.append((f"{k} legs", [c[0] - 30, c[1] - 11, z0],
                    [c[0] + 30, c[1] + 11, c[2] - 10]))
    c = pts["TRO"]
    out.append(("tie rod", [c[0] - 14, c[1] - 10, z0],
                [c[0] + 14, c[1] + 10, c[2] - 12]))
    return [(n, [float(v) for v in lo], [float(v) for v in hi])
            for n, lo, hi in out]


def faces(part, pts):
    """The faces the studies need: the bearing seat, the caliper's mount,
    the bolt bores."""
    F = {}
    F["bearing"] = [f for f in part.faces(kind="cylinder")
                    if (abs(f.radius - BEARING_SEAT_R) < 0.05
                        and f.centroid.z > C.LAYOUT["end_wall"][0] - 0.5)
                    or (abs(f.radius - BEARING_IN_R) < 0.05
                        and f.centroid.z < C.LAYOUT["stage1"][0])]
    zc = pts["cal_face_z"]
    F["caliper"] = [f for f in part.faces(kind="plane")
                    if f.normal and f.normal.z > 0.99
                    and abs(f.centroid.z - zc) < 0.05
                    and math.hypot(f.centroid.x, f.centroid.y) > SNOUT_R]
    F["ring"] = [f for f in part.faces(kind="cylinder")
                 if abs(f.radius - pts["ring_r"]) < 0.05]
    F["bolts"] = [f for f in part.faces(kind="cylinder")
                  if abs(f.radius - BJ_BOLT_D / 2) < 0.05
                  or abs(f.radius - TRO_BOLT_D / 2) < 0.05]
    for k, v in F.items():
        if not v and (k != "ring" or pts["axle"] == "rear"):
            raise SystemExit(f"upright: no {k} face found")
    return F


def add_loads(app, sid, F, pts, supports=True):
    cases = loads_local(pts)
    if supports:
        for f in F["bolts"]:
            app.add_load(study=sid, type="fixed", face=f.ref)
    for name, rows in cases.items():
        for row in rows:
            v = row["force"]
            mag = float(np.linalg.norm(v))
            for f in F[row["face"]]:
                # the force spread over the faces by area would need their
                # areas; one face each here (asserted)
                app.add_load(study=sid, type="remote", face=f.ref,
                             force_n=mag / len(F[row["face"]]),
                             direction=[float(c) for c in v / mag],
                             point_mm=[float(c) for c in row["point"]],
                             case=name)
    return list(cases)


def wait(app, sid, deadline_s, label):
    t0 = time.time()
    last = None
    solver = None
    while True:
        st = app.study_status(id=sid)
        solver = st.get("solver") or solver
        if not st.get("running"):
            return st, solver, time.time() - t0
        it = st.get("iteration")
        if it != last:
            last = it
            print(f"    {label}: it {it} compliance {st.get('compliance')} "
                  f"solver {st.get('solver')} {st.get('elapsed_seconds')}",
                  flush=True)
        if time.time() - t0 > deadline_s:
            app.call("cancel_study", job=st.get("job"))
            raise SystemExit(f"{label}: over {deadline_s} s, cancelled")
        time.sleep(5)


def topology(app, part, pts, clock, prev):
    F = faces(part, pts)
    part.activate()
    sid = app.add_study(type="topology",
                        name=f"upright topology {pts['axle']}")["id"]
    cases = list(loads_local(pts))
    app.set_study(id=sid, mesh_size=MESH_H, filter_radius=2.5 * MESH_H,
                  max_iterations=TOPO_ITERATIONS, volume_fraction=TOPO_VF,
                  material=AL7075,
                  load_cases=[{"name": c, "weight": 1.0} for c in cases])
    add_loads(app, sid, F, pts)
    for n, lo, hi in keep_out_boxes(pts):
        app.call("add_keep_out", study=sid, box_min=lo, box_max=hi)
    for k in ("bearing", "caliper", "bolts"):
        for f in F[k]:
            app.add_keep_face(study=sid, face=f.ref)
    t0 = time.time()
    app.run_study(id=sid)
    st, solver, secs = wait(app, sid, 1800, "topology")
    clock(f"upright topology {pts['axle']} ({solver})", t0)
    if st.get("error"):
        raise SystemExit(f"topology: {st['error']}")
    r = app.study_results(id=sid)
    r.pop("receipt", None)
    return sid, {k: r.get(k) for k in ("iterations", "converged",
                                       "volume_fraction", "compliance",
                                       "solver", "elements", "islands",
                                       "cases", "keep_outs")} | {
        "solver_seen": solver, "seconds": round(secs, 1),
        "mesh_size_mm": MESH_H, "volume_fraction_target": TOPO_VF,
        "max_iterations": TOPO_ITERATIONS}


def run(d, g_gear, clock, prev, axle="front", st=None, corner_lob=None):
    app = App(d)
    pts = points(g_gear, axle)
    out_dir = Path(st.out) if st is not None else Path(S.out_dir())
    retopo = "--retopo" in sys.argv
    if prev and prev.get("topology") and not retopo and (
            isinstance(prev.get("topology"), dict)
            and "iterations" in prev["topology"]):
        # The topology result is saved in corner.lob with its study: it is
        # never re-run when its inputs did not change (--retopo to force).
        out = {k: prev[k] for k in prev if k != "machined"}
        # the first machined upright stays in the receipt beside the thinned
        if "machined_first" not in out and "machined" in prev:
            out["machined_first"] = prev["machined"]
        out["topology_reused_from_receipt"] = True
        out.update(machined_and_statics(app, pts, clock, st=st,
                                        corner_lob=corner_lob))
        return out
    if not retopo:
        out = {"points_local": {k: [float(c) for c in v]
                                if hasattr(v, "__len__")
                                and not isinstance(v, str)
                                else v for k, v in pts.items()},
               "topology": {"state": "unchecked (--retopo not passed)"}}
        out.update(machined_and_statics(app, pts, clock, st=st,
                                        corner_lob=corner_lob))
        return out
    t0 = time.time()
    part = domain(app, pts)
    vol = part.volume()
    clock("upright domain", t0)
    out = {"points_local": {k: [float(c) for c in v]
                            if hasattr(v, "__len__") and not isinstance(v, str)
                            else v for k, v in pts.items()},
           "domain_volume_mm3": vol,
           "domain_mass_kg_7075": vol * AL7075["density_kg_m3"] * 1e-9,
           "loads_local": {k: [{"force": [float(c) for c in r["force"]],
                                "point": [float(c) for c in r["point"]],
                                "face": r["face"]} for r in rows]
                           for k, rows in loads_local(pts).items()}}
    sid, topo = topology(app, part, pts, clock, prev)
    out["topology"] = topo
    out["topology_study"] = sid
    t0 = time.time()
    with S.probe_muted(d):
        for v in ("iso", "front", "top"):
            try:
                app.call("screenshot",
                         path=str(out_dir / f"upright_{axle}_topo_{v}.png"),
                         view=v, fit=True)
            except Exception as e:  # noqa: BLE001 - a picture, not a check
                print("  screenshot:", e)
    clock("topology pictures", t0)
    out.update(machined_and_statics(app, pts, clock, st=st,
                                    corner_lob=corner_lob))
    return out


def machined_and_statics(app, pts, clock, st=None, corner_lob=None):
    out_dir = Path(st.out) if st is not None else Path(S.out_dir())
    t0 = time.time()
    part = machined(app, pts, name="upright_" + SUFFIX[pts["axle"]])
    vol = part.volume()
    clock(f"machined upright {pts['axle']}", t0)
    with S.probe_muted(app._remote):
        for v in ("iso", "front"):
            try:
                app.call("screenshot", path=str(
                    out_dir / f"upright_{pts['axle']}_machined_{v}.png"),
                         view=v, fit=True)
            except Exception as e:  # noqa: BLE001
                print("  screenshot:", e)
    stat = statics(app, part, pts, clock, f"machined upright {pts['axle']}",
                   st=st, corner_lob=corner_lob)
    mp = app.call("mass_properties", part=part.id)["total"]
    return {"machined": {"volume_mm3": vol,
                         "mass_kg_7075": vol * AL7075["density_kg_m3"] * 1e-9,
                         "mass_kg_app": (mp.get("mass_g") or 0) / 1000.0,
                         "mach": dict(MACH),
                         "static": stat}}


# --- the machined upright -------------------------------------------------
# Modelled over the topology result: what the optimiser kept is a closed
# ring round the gearbox that carries the bearing snout through the web,
# and three load paths out of it -- up to the upper ball joint, down to the
# lower one with the tie-rod arm beside it, and forward-up to the caliper.
# Machined from 7075-T6 plate on a 5-axis mill: a turned ring, the arms as
# prismatic bosses, every internal corner a cutter radius.
MACH = {
    # Thinned over the topology result to a minimum factor of safety of
    # about 2 against 7075-T6's yield in the worst case (the first machined
    # uprights, 2.3 kg, sat at 5.4 front / 6.5 rear: corner.json keeps both)
    "sleeve_wall": 2.5,     # round the motor: the T 7.3.4 scatter shield
    #                         (7075-T6 2.5 mm >= 6061-T6 2 mm)
    # the sleeve's inboard end's outer edge chamfered (radial, axial), the
    # motor's end cap seated on the millimetre of end face left
    # (corner_mounting.CAP_RO): the front upper wishbone's front leg at
    # full bump and lock and the tie rod at full rebound and lock pass
    # over that edge (corner_motion's packaging rows)
    "sleeve_end_chamfer": (1.5, 6.0),
    "ring_wall": 3.0,       # round the stage-1 planets (T 7.3.2: 3 mm Al)
    "flange_over_ring": C.SEAT_OVER_RING,  # the ring gear's seat
    "end_over": C.END_OVER_SEAT,   # the end wall over the ring seat: 1 mm,
    #                         so the disc's bell passes over it (it was 3)
    "snout_wall": 7.0,      # (unused since the bearing moved into the wall)
    "arm_w": 18.0,          # an arm's width at its root
    "spine_d": 12.0,        # the clevis's back
    "ear_t": 7.0,           # each clevis ear along the bolt
    "tro_arm_d": 18.0,      # the steering / toe-link arm
    "tro_ear_d": 10.0,
    "front_wall": 3.0,      # the C round the front (topology)
    "wall_z0": -60.0,       # the C from the arms' plane...
    "web_z": -50.0,         # ...and a web at the arms' plane
    "plate_t": 4.0,
    "web_chamfer": 10.0,
}
# per axle: the front's arms carry less than the rear's toe-link ears (its
# minimum sat at 3.3 with MACH), so they thin further. The rear sat at 7.5
# once its lower ear joined its spine; on the bought rim's layout (the
# stack 29 mm inboard, the caliper's lug over the stage-1 wall) its
# toe-link arm and ears thin to the front's, for 1.88 kg (was 2.05) and a
# minimum of 3.35 (cornering), beside the front's 3.11. Thinner tried and
# refused by the study: arms 16 / spines 11 put 308 MPa at the upper ball
# joint's outer ear in traction (1.49); arms 14 with a 3 mm web, 257 MPa at
# the web's top edge in cornering (1.79). The target is >= 2 against 7075's
# yield in the worst case; the arms' sizes stay the base's.
MACH_AXLE = {"front": {"front_wall": 2.0,
                       "plate_t": 3.0, "tro_ear_d": 9.0},
             "rear": {"tro_ear_d": 9.0, "tro_arm_d": 16.0}}
MACH_BASE = dict(MACH)
MACH_FIRST = {"sleeve_wall": 3.0, "ring_wall": 5.0, "flange_over_ring": 6.0,
              "end_over": 5.0, "arm_w": 26.0, "spine_d": 16.0, "ear_t": 9.0,
              "tro_arm_d": 24.0, "tro_ear_d": 12.0, "front_wall": 4.0,
              "plate_t": 6.0}   # the first machined uprights


def _box_between(part, name, a, b, w):
    """A square bar of side w from a to b (a solid rod with a square
    section is not a primitive; a round bar of the same width stands in,
    as a turned/milled boss would)."""
    return _rod(part, name, a, b, w)


def machined(app, pts, name="upright_FL"):
    """The machined upright, in UPRIGHT LOCAL, one body: a turned body (the
    motor's sleeve, the web with the inboard bearing's seat, the gearbox's
    wall, the ring gear's seat, the end wall and the outboard bearing's
    snout), the arms to the ball joints and the tie rod, the caliper lug and
    the front wall the optimiser kept."""
    L = C.LAYOUT
    part = fresh_part(app, name)
    MACH.update(MACH_BASE)
    MACH.update(MACH_AXLE.get(pts["axle"], {}))
    z0 = L["motor"][0] - 4.0
    gr = pts["gear_r"] + WALL
    rr = pts["ring_r"]
    sleeve_o = SLEEVE_IN + MACH["sleeve_wall"]
    # the stage-1 bore is gr (the planets' tips + their running room +
    # WALL); the wall round it is ring_wall. (The first machined uprights
    # subtracted WALL here: their wall was 2 mm, not the 5 the receipt said.)
    gear_o = gr + MACH["ring_wall"]
    seat_o = rr + MACH["flange_over_ring"]
    end_o = seat_o + MACH["end_over"]
    s1e = L["stage1"][1] + 1.0
    if seat_o >= gr:
        raise SystemExit("upright: the ring seat's wall reaches the stage-1 "
                         "bore; the profile would not be one solid")
    ch = MACH["web_chamfer"]
    cr, cu = MACH["sleeve_end_chamfer"]
    prof = [(SLEEVE_IN, z0), (sleeve_o - cr, z0), (sleeve_o, z0 + cu),
            (sleeve_o, L["web"][0] - ch),
            # a 45-degree chamfer where the sleeve meets the web: the
            # braking case's peak sat in that re-entrant corner (272 MPa)
            (sleeve_o + ch, L["web"][0]),
            (gear_o, L["web"][0]), (gear_o, s1e + 4.0), (seat_o, s1e + 4.0),
            (seat_o, L["end_wall"][0]), (end_o, L["end_wall"][0]),
            (end_o, L["end_wall"][1]), (BEARING_SEAT_R, L["end_wall"][1]),
            (BEARING_SEAT_R, L["end_wall"][0]),
            (rr, L["end_wall"][0]), (rr, s1e), (gr, s1e),
            (gr, L["web"][1]), (BEARING_IN_R, L["web"][1]),
            (BEARING_IN_R, L["web"][0]), (SLEEVE_IN, L["web"][0])]
    body = _revolve(part, "turned body", prof, Plane.xz().json())
    kp = pts["kingpin"]
    root_r = (SLEEVE_IN + sleeve_o) / 2   # an arm starts inside the wall
    for k in ("UBJ", "LBJ"):
        c = pts[k]
        sgn = 1.0 if c[1] > 0 else -1.0
        root = np.array([c[0], sgn * root_r, c[2]])
        tip = c + sgn * kp * (6.0 + MACH["ear_t"])
        arm = _rod(part, f"{k} arm", root, tip, MACH["arm_w"])
        body = _bool(part, f"+{k} arm", body, arm, "union")
        # the clevis's back, outboard of the slot (the legs come from
        # inboard)
        off = np.array([0, 0, 21.0])
        spine = _rod(part, f"{k} spine", root + off, tip + off,
                     MACH["spine_d"])
        body = _bool(part, f"+{k} spine", body, spine, "union")
        # the clevis's end: the outer ear joined to the spine. The slot
        # (below) cuts the arm through between the ears; without this the
        # front lower ear was a 2 cm^3 solid of its own, held by nothing
        ear_c = c + sgn * kp * (6.0 + MACH["ear_t"] / 2.0)
        # (1 mm under the ear's thickness: at full thickness its side ran
        # tangent to the spine's end face, a zero-area face the mesher
        # refused)
        end = _rod(part, f"{k} clevis end", ear_c, ear_c + off,
                   MACH["ear_t"] - 1.0)
        body = _bool(part, f"+{k} clevis end", body, end, "union")
    c = pts["TRO"]
    rd = np.array([c[0], c[1], 0.0])
    rd /= np.linalg.norm(rd)
    root = np.array([rd[0] * root_r, rd[1] * root_r, c[2]])
    arm = _rod(part, "steering arm", root, c - rd * 12.0, MACH["tro_arm_d"])
    body = _bool(part, "+steering arm", body, arm, "union")
    # the ears reach 12 mm past the bolt, but never past R_OUT - 6: the
    # rear's toe-link end sits at r 96 and the ears ran into the rim's
    # 5 mm (T 2.6.4; the rear corner's clearance requirement found it)
    reach = min(12.0, R_OUT - 6.0 - float(np.hypot(c[0], c[1])))
    b = tro_bolt_axis(pts)
    for sy in (1.0, -1.0):
        dy = b * sy * 13.0
        # the ear starts 16 mm back along the arm from the bolt whichever
        # way the bolt axis leans along it (at the front it leans: the
        # lower ear started 10 mm back and stood clear of the arm, a solid
        # of its own)
        back = 16.0 + max(0.0, float(dy @ rd))
        ear = _rod(part, f"TRO ear {'up' if sy > 0 else 'down'}",
                   c - rd * back + dy, c + rd * reach + dy, MACH["tro_ear_d"])
        body = _bool(part, f"+TRO ear {sy:+.0f}", body, ear, "union")
    # the caliper lug: a sector off the gearbox wall out to the caliper's
    # mounting face, the caliper's room left
    zc = pts["cal_face_z"]
    half = math.degrees(C.caliper(pts["axle"])["len_est"] / 2 / 90.0) \
        + 4.0
    # (it starts over the stage-1 wall: the caliper sits just outboard of
    # that wall since the bought rim moved the brake inboard, and a lug as
    # thin as the gap between them would bend under the caliper's torque)
    lz0 = min(s1e + 2.0, L["stage1"][0])
    lug = _revolve(part, "caliper lug",
                   [(seat_o - 3.0, lz0), (R_OUT - 2.0, lz0),
                    (R_OUT - 2.0, zc), (seat_o - 3.0, zc)],
                   sector_plane(C.caliper_angle(pts["axle"]) - half), 2 * half)
    body = _bool(part, "+caliper lug", body, lug, "union")
    # the caliper's room, out of the end wall's outside in its sector
    body = _bool(part, "-caliper room", body,
                 caliper_recess(part, pts, C.BRAKE["cal_r"][0] - 1.0),
                 "subtract")
    # the front wall the optimiser kept: a C round the front half from the
    # upper ball joint past the caliper lug to the lower one
    a0 = math.degrees(math.atan2(pts["LBJ"][1], pts["LBJ"][0])) - 4.0
    a1 = math.degrees(math.atan2(pts["UBJ"][1], pts["UBJ"][0])) + 4.0
    wall = _revolve(part, "front wall",
                    [(R_OUT - MACH["front_wall"] - 2.0, MACH["wall_z0"]),
                     (R_OUT - 2.0, MACH["wall_z0"]), (R_OUT - 2.0, s1e + 3.0),
                     (R_OUT - MACH["front_wall"] - 2.0, s1e + 3.0)],
                    sector_plane(a0), a1 - a0)
    body = _bool(part, "+front wall", body, wall, "union")
    # a web from the sleeve out to the wall at the arms' plane
    web = _revolve(part, "front web",
                   [(sleeve_o - 1.0, MACH["web_z"] - MACH["plate_t"] / 2),
                    (R_OUT - 4.0, MACH["web_z"] - MACH["plate_t"] / 2),
                    (R_OUT - 4.0, MACH["web_z"] + MACH["plate_t"] / 2),
                    (sleeve_o - 1.0, MACH["web_z"] + MACH["plate_t"] / 2)],
                   sector_plane(a0), a1 - a0)
    body = _bool(part, "+front web", body, web, "union")
    body = bolt_holes(part, body, pts)
    _add(part, {"type": "Refine", "name": "refine", "body_id": body})
    return part


def statics(app, part, pts, clock, label, st=None, corner_lob=None):
    """One static study, every case (load cases share K), on the GPU when
    the mesh is big enough: per case the maximum von Mises and the factor
    of safety against 7075's yield. With the studies off (st.mode ==
    'default') its adopted answer when fresh, or unchecked."""
    if st is None:
        return _statics(app, part, pts, clock, label)
    F = faces(part, pts)
    part.activate()
    sid = app.add_study(type="static", name=f"{label} static")["id"]
    cases = list(loads_local(pts))
    # 7075-T6 as the part's material (the slug arrived in v239); the
    # study reads it from the part
    part.material(MATERIAL_SLUG)
    app.set_study(id=sid, mesh_size=3.0,
                  load_cases=[{"name": c} for c in cases])
    add_loads(app, sid, F, pts)
    sim_id = next(sm["id"] for sm in
                  app._remote.call("list_simulations")["simulations"]
                  if sm["subject"]["id"] == part.id)
    if (corner_lob is not None and Path(corner_lob).exists()
            and st.mode not in ("recompute", "check")):
        st.adopt(corner_lob)
    row = st.study(sid, simulation=sim_id, timeout_s=1200.0)
    if row["how"] == "unchecked":
        return {"study": sid, "how": row["how"],
                "cases": {c: {"state": "unchecked (studies not run)"}
                          for c in cases}}
    r = row.result or {}
    rows = {}
    for c, rc in zip(cases, r.get("cases", [])):
        vm = rc["max_von_mises_mpa"]["value"]
        rows[c] = {"max_von_mises_mpa": vm,
                   "fos": AL7075["yield_mpa"] / vm,
                   "fos_app": rc.get("factor_of_safety"),
                   "max_displacement_mm":
                       rc.get("max_displacement_mm", {}).get("value")}
    return {"study": sid, "solver": r.get("solver"),
            "dof": r.get("dof") or r.get("free_dof"),
            "seconds": row.get("solve_s"), "cases": rows,
            "nodes": r.get("nodes"), "elements": r.get("elements")}


def _statics(app, part, pts, clock, label):
    F = faces(part, pts)
    part.activate()
    sid = app.add_study(type="static", name=f"{label} static")["id"]
    cases = list(loads_local(pts))
    # 7075-T6 as the part's material (the slug arrived in v239); the
    # study reads it from the part
    part.material(MATERIAL_SLUG)
    app.set_study(id=sid, mesh_size=3.0,
                  load_cases=[{"name": c} for c in cases])
    add_loads(app, sid, F, pts)
    t0 = time.time()
    app.run_study(id=sid, **{"async": True})
    st, solver, secs = wait(app, sid, 1200, f"{label} static")
    clock(f"{label} static ({solver})", t0)
    if st.get("error") or st.get("outcome") == "failed":
        raise SystemExit(f"{label} static: {st}")
    r = app.study_results(id=sid)
    rows = {}
    for c, rc in zip(cases, r.get("cases", [])):
        vm = rc["max_von_mises_mpa"]["value"]
        rows[c] = {"max_von_mises_mpa": vm,
                   "fos": AL7075["yield_mpa"] / vm,
                   "fos_app": rc.get("factor_of_safety"),
                   "max_displacement_mm": rc.get("max_displacement_mm", {}).get("value")}
    return {"study": sid, "solver": r.get("solver") or solver,
            "dof": r.get("dof") or r.get("free_dof"),
            "seconds": round(secs, 1), "cases": rows,
            "nodes": r.get("nodes"), "elements": r.get("elements")}
