# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Phase 9 of the Formula Student EV (docs/plans/formula-student-ev.md): the
whole car, assembled in one project from every stage's own build functions.

Nothing here designs a system. Each stage's module designs it and each
stage's build functions model it; this module calls them into ONE document
and places the results:

- the suspension and the left corners: the corner stage's project
  (scratch/fs_ev/corner_on_suspension.lob, which is the suspension's project
  with the corners fastened to its left uprights) is the starting document,
  so its mates and motion studies come along;
- the right corners: each left corner part MIRRORED in the car's centre
  plane (the app places an occurrence by a rotation, never a reflection: a
  Derived copy of the left part, a mirror Pattern about the centre plane in
  the part's own frame, and a second Derived that keeps only the copy);
- the frame (stage_frame.build_frame), the accumulator (stage_accumulator's
  part builders and assemblies), the cockpit (stage_controls' builders), the
  wings (fs_aero.build_wing), the bodywork (fs_bodywork: undertray and
  diffuser, nose, sidepods) and a driver body (built here: Percy's points
  with a segmented 75 kg body).

The measurements (mass, CoG, inertia, splits) are in this module too, since
they read the app's per-part rows and combine them; stage_car.py runs it all
and writes the receipt.
"""
import copy
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(ROOT, "python"))

import fs_spec as S              # noqa: E402
import fs_frame as F             # noqa: E402
import fs_templates as T         # noqa: E402

OUT = os.path.join(ROOT, "scratch", "fs_ev")

# Suspension parts carry no material in the suspension's project (the
# kinematics did not need one): the car's materials, by part-name prefix.
SUSP_MATERIALS = [
    ("rack_", "steel"), ("lca_", "steel"), ("uca_", "steel"),
    ("tierod_", "steel"), ("pushrod_", "steel"), ("droplink_", "steel"),
    ("arb_", "steel"), ("rocker_", "aluminum_7075_t6"),
    ("damper_body_", "aluminum_6061_t6"), ("damper_shaft_", "steel"),
    ("wheelcentre_", "aluminum_6061_t6"),
    ("upright_mach_", "aluminum_7075_t6"), ("motor_", "aluminum_6061_t6"),
]
# stand-ins the car hides: the suspension's frame stand-in (its pickups'
# brackets on a box frame) and its upright stand-ins, which the machined
# uprights replace
HIDDEN_PREFIX = ("chassis_front", "chassis_rear", "upright_FL", "upright_FR",
                 "upright_RL", "upright_RR")

CONTROLS_MATERIALS = {   # stage_controls.main's table (its parts' materials)
    "Steering wheel": "carbon_fibre", "Steering column": "steel",
    "Brake pedal": "aluminum_6082_t6", "Pedal box": "aluminum_6061_t6",
    "Master cylinders": "aluminum_6061_t6", "Seat": "carbon_fibre",
    "Firewall insulator (FR4, driver side)": "fr4",
    "Firewall aluminium (TS side)": "aluminum_6061_t6",
    "Head restraint pad": "rubber",
    "Head restraint support": "aluminum_6061_t6"}

CORNER_PARTS = ("upright_mach", "motor", "bearings", "hub", "disc", "caliper")


def ok(r, what):
    failed = r.get("regen", {}).get("failed", []) if isinstance(r, dict) \
        else []
    if (isinstance(r, dict) and r.get("error")) or failed:
        raise SystemExit(f"{what}: {failed or r}")
    return r


class Rec:
    """The stages' build functions write receipt rows into `rec.r`; the car
    keeps them under the stage's name."""
    def __init__(self):
        self.r = {}


def part_ids(d):
    return {p["name"]: p["id"] for p in d.call("list_parts")["parts"]}


def set_part_material(d, part, material):
    d.call("set_active_part", part=part)
    n = len(d.call("get_state")["bodies"])
    for i in range(n):
        ok(d.call("set_material", body=i, material=material),
           f"{part} material")
    return n


# ---------------------------------------------------------------------------
# the design inputs, exactly as each stage computes them
def frame_graph():
    """stage_frame's graph: designed, right-sized, templates placed."""
    import fs_frame_fem as M
    g = F.design()
    M.size_members(g)
    F.place_templates(g)
    return g


def stage_graph():
    """The graph the accumulator, controls and aero stages read (designed,
    templates placed, not right-sized: their parts were checked on it)."""
    g = F.design()
    F.place_templates(g)
    return g


# ---------------------------------------------------------------------------
def gearbox_masses(d):
    """The planetary (scratch/fs_ev/corner.lob, not placed in the car: the
    corner stage models it in its own project) weighed per corner."""
    d.call("open_project", path=os.path.join(OUT, "corner.lob"))
    rows = {}
    occ = d.call("list_parts")["parts"]
    names = [p["name"] for p in occ]
    for nm in ("sun", "planet", "ring", "carrier"):
        if nm not in names:
            continue
        try:
            mp = d.call("mass_properties", part=nm)
        except Exception as e:     # noqa: BLE001 - a receipt row
            rows[nm] = {"mass_g": 0.0, "volume_mm3": 0.0,
                        "note": f"not weighed: {e}"}
            continue
        t = mp["total"]
        rows[nm] = {"mass_g": t.get("mass_g"), "volume_mm3": t["volume_mm3"],
                    "material": sorted({b.get("material") for b in
                                        mp["bodies"]})}
    d.call("set_active_part", part="gearbox")
    lo = d.call("list_occurrences")["occurrences"]
    count = {}
    for o in lo:
        pn = [p["name"] for p in occ if p["id"] == o["part_id"]]
        if pn:
            count[pn[0]] = count.get(pn[0], 0) + 1
    kg = 0.0
    for nm, r in rows.items():
        m = r["mass_g"] if r["mass_g"] is not None else r["volume_mm3"] \
            * 7850e-6
        r["count"] = count.get(nm, 1)
        r["mass_kg_each"] = round(m / 1000.0, 3)
        kg += r["count"] * m / 1000.0
    return {"parts": rows, "kg_per_corner": round(kg, 3),
            "source": "scratch/fs_ev/corner.lob 'gearbox' (app mass, "
                      "steel where the part has no material)"}


# ---------------------------------------------------------------------------
# right corners: mirrored copies of the left ones
def centre_plane_local(axle):
    """Three points of the car's centre plane y = 0 in the left upright's
    local frame (corner_upright.to_local), where the corner parts live."""
    import corner_upright as U
    return [[float(c) for c in U.to_local(p, axle)]
            for p in ((0.0, 0.0, 0.0), (1000.0, 0.0, 0.0),
                      (0.0, 0.0, 1000.0))]


def mirrored_part(d, src, dst, plane_pts, ids):
    """`dst`: `src`'s bodies mirrored in the plane through `plane_pts`, in
    `src`'s own coordinates, so the copy placed with `src`'s transform lands
    where the mirror image of `src`'s occurrence is."""
    tmp = dst + " (mirror source)"
    d.call("add_part", name=tmp)
    d.call("set_active_part", part=tmp)
    r = ok(d.call("add_feature", feature={
        "type": "Derived", "name": "left", "source_part": ids[src],
        "reference": False, "follow": False}), tmp)
    fid = r["id"]
    seed = r["digest"]["bodies"]
    pid = ok(d.call("add_feature", feature={
        "type": "DatumPlane", "name": "car centre plane",
        "kind": "through_points", "points": plane_pts}), tmp)["id"]
    r = ok(d.call("add_feature", feature={
        "type": "Pattern", "name": "mirror", "kind": "mirror",
        "source_id": fid, "parent_id": pid}), tmp)
    p = np.array(plane_pts)
    n = np.cross(p[1] - p[0], p[2] - p[0])
    n /= np.linalg.norm(n)

    def side(b):
        c = (np.array(b["bbox_min"]) + np.array(b["bbox_max"])) / 2
        return float((c - p[0]) @ n)
    s0 = side(seed[0])
    copies = [b["name"] for b in r["digest"]["bodies"]
              if side(b) * s0 < 0]
    if not copies:
        raise SystemExit(f"{dst}: the mirror made no copy across the plane")
    ids2 = part_ids(d)
    d.call("add_part", name=dst)
    d.call("set_active_part", part=dst)
    ok(d.call("add_feature", feature={
        "type": "Derived", "name": f"{src} mirrored", "source_part":
        ids2[tmp], "body_names": copies, "reference": False,
        "follow": False}), dst)
    d.call("delete_part", part=tmp)
    return copies, p[0], n


def mirrored_spin_frame(d, part, axle, p0, n):
    """The mirrored part's 'spin' frame: the left part's (corner_assembly.
    spin_frame: origin at the wheel centre, z along the axle) mirrored in the
    same plane, so the right part fastens to the right upright's own 'spin'
    frame where it stands."""
    import corner_upright as U
    import fs_suspension as FS
    g, X, Y, Z = U.frame_vectors(axle)
    x_car = FS.any_perp(g["axis"])
    x_loc = np.array([x_car @ X, x_car @ Y, x_car @ Z])

    def mp(v):
        return v - 2.0 * ((v - p0) @ n) * n

    def md(v):
        return v - 2.0 * (v @ n) * n
    d.call("set_active_part", part=part)
    ok(d.call("add_feature", feature={
        "type": "Frame", "name": "spin", "kind": "explicit",
        "origin": [float(c) for c in mp(np.zeros(3))],
        "z_axis": [float(c) for c in md(np.array([0.0, 0.0, 1.0]))],
        "x_axis": [float(c) for c in md(x_loc)]}), part + " spin")


def build_right_corners(d, out):
    """Mirror every left corner part, then place it in the suspension's
    assembly where the left one stands (its transform): the copy is already
    the mirror image in that frame."""
    import corner_upright as U
    ids = part_ids(d)
    made = {}
    for axle in ("front", "rear"):
        sl = U.SUFFIX[axle]
        sr = sl[0] + "R"
        plane = centre_plane_local(axle)
        for base in CORNER_PARTS:
            src, dst = f"{base}_{sl}", f"{base}_{sr}"
            bodies, p0, n = mirrored_part(d, src, dst, plane, ids)
            mirrored_spin_frame(d, dst, axle, p0, n)
            made[dst] = {"from": src, "bodies": bodies}
            # the material follows the source's (a Derived copy keeps it)
    for axle in ("front", "rear"):
        asm = f"susp_{axle}"
        d.call("set_active_part", part=asm)
        lo = {o["name"]: o for o in
              d.call("list_occurrences")["occurrences"]}
        sl = U.SUFFIX[axle]
        stand_in = lo[f"upright_{sl[0]}R"]["id"]
        for base in CORNER_PARTS:
            o = lo[f"{base}_{sl}"]
            dst = f"{base}_{sl[0]}R"
            r = ok(d.call("add_occurrence", part=dst, name=dst,
                          transform=o["transform"]), dst)
            # held to the right upright stand-in where it was placed (the
            # left ones are fastened to theirs the same way), so the
            # suspension's studies carry it
            ok(d.call("add_mate", type="fastened", name=f"{dst} on upright",
                      a={"occurrence": stand_in, "frame": "spin"},
                      b={"occurrence": r["id"], "frame": "spin"},
                      derive="twist"), f"{dst} mate")
        ok(d.call("solve_assembly"), f"{asm} solve")
        # the mate must hold each part where it was placed
        now = {o["name"]: o for o in
               d.call("list_occurrences")["occurrences"]}
        for base in CORNER_PARTS:
            a = np.array(lo[f"{base}_{sl}"]["transform"]["position"])
            b = np.array(now[f"{base}_{sl[0]}R"]["transform"]["position"])
            qa = np.array(lo[f"{base}_{sl}"]["transform"]["orientation"])
            qb = np.array(now[f"{base}_{sl[0]}R"]["transform"]["orientation"])
            moved = float(np.linalg.norm(a - b))
            turned = float(np.degrees(2 * np.arccos(min(1.0, abs(qa @ qb)))))
            out.setdefault("right_corner_hold", {})[f"{base}_{sl[0]}R"] = {
                "moved_mm": round(moved, 4), "turned_deg": round(turned, 4)}
            if moved > 0.01 or turned > 0.01:
                raise SystemExit(f"{base}_{sl[0]}R: the fastened mate moved "
                                 f"it {moved:.3f} mm / {turned:.3f} deg")
    out["right_corners"] = {
        "how": "each left corner part mirrored in the car's centre plane "
        "(Derived copy, mirror Pattern about the plane y = 0 expressed in the "
        "part's frame, Derived of the copy only), placed with the left "
        "part's transform and fastened to the right upright stand-in where "
        "it stands (a mirrored 'spin' frame, add_mate derive: twist)",
        "parts": made}
    return made


# ---------------------------------------------------------------------------
def build_frame(d, g, out):
    import stage_frame as SF
    rec = Rec()
    SF.build_frame(d, g, rec)     # renames the document's first (empty) part
    out["frame_build"] = rec.r.get("frame_build")


def build_accumulator(d, g, out):
    """stage_accumulator's parts and its 'Accumulator' assembly (the TSAC
    box with its five segments, and the mounts)."""
    import stage_accumulator as SA
    rec = Rec()
    made, ms = SA.build_accumulator_parts(d, g, rec)
    SA.place_open(d)
    SA.place_box(d)
    SA.place_mounts(d, ms)
    d.call("add_assembly", name="Accumulator")
    d.call("set_active_part", part="Accumulator")
    SA.occ(d, "TSAC box", "TSAC box")
    SA.occ(d, "TSAC mounts", "TSAC mounts")
    out["accumulator_build"] = rec.r.get("parts_build")
    return ms


def frame_assembly(d, g_frame, out):
    """The frame and the accumulator's weld-on tabs (frame parts; built by
    fs_accumulator.build_tab inside build_accumulator, placed from the
    frame's graph as stage_frame does)."""
    import fs_accumulator as A
    ms, _, _ = A.mounts(g_frame)
    d.call("add_assembly", name="Frame (car)")
    d.call("set_active_part", part="Frame (car)")
    ok(d.call("add_occurrence", part="Frame", name="Frame", fixed=True),
       "frame")
    for m in ms:
        ok(d.call("add_occurrence", part=A.tab_part(m["tab"]),
                  name="Tab " + m["name"], fixed=True, transform={
                      "position": [float(v) for v in m["position"]],
                      "orientation": [float(v) for v in m["orientation"]]}),
           "tab")
    out["frame_tabs"] = len(ms)


def controls_design(g):
    """stage_controls.main's design glue: the inputs its builders take."""
    import fs_controls as C
    L = g.lay
    st = C.steering(L["percy"])
    st["fh_x"] = L["x_fh"]
    st["fh_top_cl"] = L["z_fh_top"]
    pd = C.pedals(L)
    se = C.seat(L["percy"], g)
    fw = C.firewall(L)
    by = {m["name"]: m for m in g.members}
    legs = []
    for nm in ("MH plane V L", "MH plane V R"):
        a, b = by[nm]["points"][0], by[nm]["points"][-1]
        t = (L["head_restraint"]["z"] - a[2]) / (b[2] - a[2])
        legs.append((a[1] + t * (b[1] - a[1]), L["head_restraint"]["z"]))
    hr = C.head_restraint(L, legs)
    return st, pd, se, fw, hr


def build_controls(d, g, out):
    import stage_controls as SC
    st, pd, se, fw, hr = controls_design(g)
    SC.build_steering(d, st)
    SC.build_pedals(d, pd, g.lay)
    SC.build_seat(d, se)
    SC.build_firewall(d, fw, g)
    SC.build_head_restraint(d, hr)
    for pn, mat in CONTROLS_MATERIALS.items():
        set_part_material(d, pn, mat)
    d.call("add_assembly", name="Cockpit (car)")
    d.call("set_active_part", part="Cockpit (car)")
    for pn in CONTROLS_MATERIALS:
        ok(d.call("add_occurrence", part=pn, name=pn, fixed=True), pn)
    out["controls"] = {"steering_wheel_centre_xz": st["W"],
                       "parts": list(CONTROLS_MATERIALS)}
    return st


def build_aero(d, out):
    import fs_aero as AE
    D = AE.design()
    for wn, dw in D.items():
        d.call("add_part", name=wn)
        d.call("set_active_part", part=wn)
        AE.build_wing(d, dw, log=lambda *a: None)
        set_part_material(d, wn, "carbon_fibre")
    d.call("add_assembly", name="Aero (car)")
    d.call("set_active_part", part="Aero (car)")
    for wn in D:
        ok(d.call("add_occurrence", part=wn, name=wn, fixed=True), wn)
    out["aero"] = {"wings": list(D)}
    return list(D)


def build_bodywork(d, g, out):
    """fs_bodywork's undertray, nose and sidepods (CFRP), in 'Bodywork
    (car)'. The undertray is weighed by its layup (fs_car_mass)."""
    import fs_bodywork as B
    DB = B.design(g)
    d.call("add_part", name="Undertray")
    d.call("set_active_part", part="Undertray")
    B.build_undertray(d, DB["undertray"])
    d.call("add_part", name="Nose")
    d.call("set_active_part", part="Nose")
    B.build_nose(d, DB["nose"])
    d.call("add_part", name="Sidepods")
    d.call("set_active_part", part="Sidepods")
    for sd in (1.0, -1.0):
        B.build_sidepod(d, DB["sidepod"], sd)
    parts = ("Undertray", "Nose", "Sidepods")
    for pn in parts:
        set_part_material(d, pn, "carbon_fibre")
    d.call("add_assembly", name="Bodywork (car)")
    d.call("set_active_part", part="Bodywork (car)")
    for pn in parts:
        ok(d.call("add_occurrence", part=pn, name=pn, fixed=True), pn)
    out["bodywork"] = {"parts": list(parts), "ride_z_mm": B.RIDE_Z}
    return list(parts)


# ---------------------------------------------------------------------------
# the driver
def _sphere(d, name, c, r):
    import fs_aero as AE
    AE.build_sphere(d, name, [float(v) for v in c], float(r))


def driver_points(L, st):
    """Percy's hip, shoulder and head (T 4.3), the pedal face, the steering
    wheel's grips: the joints of a seated 95th-percentile driver."""
    p = L["percy"]
    hip = np.array([p["hip"][0], 0.0, p["hip"][1]])
    sh = np.array([p["shoulder"][0], 0.0, p["shoulder"][1]])
    head = np.array([p["head"][0], 0.0, p["head"][1]])
    pedal = np.array([S.PEDAL_FACE_X, 0.0, S.PEDAL_FACE_Z])
    W = np.array([st["W"][0], 0.0, st["W"][1]])
    return hip, sh, head, pedal, W


def _knee(a, b, l1, l2, up):
    """The joint between a and b for segments l1, l2, bent toward `up`."""
    v = b - a
    dd = np.linalg.norm(v)
    u = v / dd
    x = (l1 ** 2 - l2 ** 2 + dd ** 2) / (2 * dd)
    h = math.sqrt(max(l1 ** 2 - x ** 2, 0.0))
    w = up - (up @ u) * u
    w /= np.linalg.norm(w)
    return a + u * x + w * h


def build_driver(d, L, st, out):
    """'Driver': a body per segment, sized on Percy (hip/shoulder discs
    200 mm, helmet 300 mm) so it sits where the template does. Its mass is
    set per segment (fs_car_mass.DRIVER_SEGMENTS x 75 kg); the app's
    own material on it is only for its look."""
    hip, sh, head, pedal, W = driver_points(L, st)
    d.call("add_part", name="Driver")
    d.call("set_active_part", part="Driver")
    bodies = {}
    rod = T.rod
    rod(d, "trunk", hip, sh, 100.0)
    bodies["trunk"] = "trunk"
    _sphere(d, "head", head, 150.0)
    rod(d, "neck", sh, head + np.array([0, 0, -140.0]), 55.0)
    reach = np.linalg.norm(pedal - hip)
    for sgn, side in ((1.0, "L"), (-1.0, "R")):
        dy = np.array([0.0, sgn * 95.0, 0.0])
        h = hip + dy
        ball = pedal + dy + np.array([30.0, 0.0, 0.0])
        lt = ls = reach / 2.0 + 12.0          # a slight knee bend
        knee = _knee(h, ball, lt, ls, np.array([0, 0, 1.0]))
        rod(d, f"thigh {side}", h, knee, 72.0)
        rod(d, f"shank {side}", knee, ball + np.array([20.0, 0, -40.0]),
            48.0)
        rod(d, f"foot {side}", ball + np.array([45.0, 0, -95.0]),
            ball + np.array([-20.0, 0, 70.0]), 38.0)
        s = sh + np.array([0.0, sgn * 175.0, 0.0])
        grip = W + np.array([0.0, sgn * (S.WHEEL_DIAMETER_MM / 2 - 5.0),
                             0.0]) + np.array([40.0, 0, 0])
        elbow = _knee(s, grip, 290.0, 280.0, np.array([0, sgn, -1.0]))
        rod(d, f"upper arm {side}", s, elbow, 45.0)
        rod(d, f"forearm {side}", elbow, grip, 37.0)
        _sphere(d, f"hand {side}", grip + np.array([25.0, 0, 0]), 45.0)
    set_part_material(d, "Driver", "plastic_white")
    out["driver"] = {"hip": hip.tolist(), "shoulder": sh.tolist(),
                     "head": head.tolist(), "pedal_face": pedal.tolist(),
                     "mass_kg": S.DRIVER_KG,
                     "segments": "Winter's fractions (DRIVER_SEGMENTS), one "
                     "body per segment; the neck carries none (its mass is "
                     "the head's row)"}
