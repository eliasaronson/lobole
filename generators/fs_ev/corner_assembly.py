# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The front-left corner on the suspension: the machined upright, the motor
in its sleeve, bearings, hub, disc and caliper, placed in the car frame
on the suspension's front-left upright stand-in (fastened to it), so the
suspension's own heave and steer studies carry them. Then:

- T 2.6.4: every non-rotating part >= 5 mm from the rim, a clearance
  requirement over the heave and steer studies;
- the motor clear of the pushrod, the tie rod and the wishbones;
- T 7.3.4: the motor's scatter shield is the upright's 7075 sleeve (>= 2 mm
  of 6061-T6 equivalent, an expression requirement); T 7.3.2: the planetary's
  housing (the upright's 7075 wall round it) >= 3 mm.

Opens scratch/fs_ev/suspension.lob and saves the result as
scratch/fs_ev/corner_on_suspension.lob (the suspension's own receipt stays
the suspension's).
"""
import math
import time
from pathlib import Path

import numpy as np
from lobole.sdk import App, Plane

import corner_upright as U
import fs_corner as C
import fs_spec as S
import fs_suspension as FS

OUT = Path(S.out_dir())


def quat_from_basis(X, Y, Z):
    """(x, y, z, w) of the rotation whose columns are X, Y, Z."""
    R = np.column_stack([X, Y, Z])
    t = np.trace(R)
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        w, x = 0.25 * s, (R[2, 1] - R[1, 2]) / s
        y, z = (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s
    else:
        i = int(np.argmax(np.diag(R)))
        if i == 0:
            s = math.sqrt(1 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
            w, x = (R[2, 1] - R[1, 2]) / s, 0.25 * s
            y, z = (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s
        elif i == 1:
            s = math.sqrt(1 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
            w, x = (R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s
            y, z = 0.25 * s, (R[1, 2] + R[2, 1]) / s
        else:
            s = math.sqrt(1 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
            w, x = (R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s
            y, z = (R[1, 2] + R[2, 1]) / s, 0.25 * s
    return [float(x), float(y), float(z), float(w)]


def _ann(part, name, z0, z1, ro, ri):
    """An annulus about local Z from z0 to z1."""
    return U._revolve(part, name, [(ri, z0), (ro, z0), (ro, z1), (ri, z1)],
                      Plane.xz().json())


def spin_frame(part, axle):
    """The frame the stand-in's `spin` frame is, in UPRIGHT LOCAL: the
    fastened mate then holds the part exactly where it was placed."""
    g, X, Y, Z = U.frame_vectors(axle)
    x_car = FS.any_perp(g["axis"])
    x_loc = np.array([x_car @ X, x_car @ Y, x_car @ Z])
    U._add(part, {"type": "Frame", "name": "spin", "kind": "explicit",
                  "origin": [0, 0, 0], "z_axis": [0, 0, 1],
                  "x_axis": [float(c) for c in x_loc]})


def build_parts(app, pts, sx):
    L = C.LAYOUT
    made = {}
    # the machined upright
    p = U.machined(app, pts, name=f"upright_mach_{sx}")
    spin_frame(p, pts["axle"])
    made[f"upright_mach_{sx}"] = p
    # motor (its envelope from AMK's STEP: the housing in the upright's
    # sleeve, which is its scatter shield (T 7.3.4), the rear cover and
    # its adapter plate standing out of the sleeve's end)
    p = U.fresh_part(app, f"motor_{sx}")
    r_m = C.MOTOR["od_mm"] / 2
    _ann(p, "motor housing", L["motor"][0], L["motor"][1], r_m, 0.0)
    rc = C.MOTOR["rear_cover"]
    z_rc = L["motor"][0] - rc["len_mm"]
    _ann(p, "rear cover", z_rc, L["motor"][0], rc["od_mm"] / 2, 0.0)
    rp = C.MOTOR["rear_plate"]
    _ann(p, "rear plate and screw heads", z_rc - rp["len_mm"], z_rc,
         rp["w_mm"] / 2, 0.0)
    spin_frame(p, pts["axle"])
    made[f"motor_{sx}"] = p
    # bearings: SKF 61814-2RS1 inboard, 71816 CDGB/P4 outboard (envelopes)
    p = U.fresh_part(app, f"bearings_{sx}")
    for nm, b, zz in (("inboard", C.BEARING_IN, L["bearing_in"]),
                      ("outboard", C.BEARING, L["bearing_out"])):
        _ann(p, f"bearing {nm}", zz[0], zz[1], b["D"] / 2, b["d"] / 2)
    p.material("steel")
    spin_frame(p, pts["axle"])
    made[f"bearings_{sx}"] = p
    # hub = the carrier's output (rotating): its inboard boss in the
    # inboard bearing, the tube through the outboard one, the disc's and
    # the wheel's flanges
    p = U.fresh_part(app, f"hub_{sx}")
    b_in, b = C.BEARING_IN, C.BEARING
    _ann(p, "inboard boss", L["bearing_in"][0], L["web"][1],
         b_in["d"] / 2, b_in["d"] / 2 - 6.0)
    _ann(p, "hub tube", L["carrier_plate"][0], L["hub_flange"][1],
         b["d"] / 2, b["d"] / 2 - 6.0)
    # the disc's flange, just outboard of the end wall: the bell bolts on
    _ann(p, "disc flange", L["disc_flange"][0], L["disc_flange"][1],
         C.BRAKE["bell_r"][0] - 4.0, b["d"] / 2 - 1)
    _ann(p, "wheel flange", L["hub_flange"][0], L["hub_flange"][1], 56.0,
         b["d"] / 2 - 1)
    p.material("aluminum_6061_t6")
    spin_frame(p, pts["axle"])
    made[f"hub_{sx}"] = p
    # disc on its bell: the friction ring (inside the rim's brake clearance
    # since the bought wheel, fs_corner.brake_layout), the bell back over
    # the upright's end wall to the hub's disc flange
    p = U.fresh_part(app, f"disc_{sx}")
    b0, b1 = C.BRAKE["bell_r"]
    _ann(p, "disc", L["disc"][0], L["disc"][1], C.DISC_OD / 2, b0)
    _ann(p, "bell", L["disc"][1], C.BELL_U[1], b1, b0)
    _ann(p, "bell flange", L["disc_flange"][1], C.BELL_U[1],
         b0, C.BRAKE["bell_r"][0] - 4.0)
    p.material("steel")
    # the bell is Ti-6Al-4V (the friction ring steel, riveted to it): the
    # same 2.5 mm section at 4430 against 7850 kg/m^3, ~0.2 kg a corner,
    # with the steel's strength (880 MPa yield) and a tenth of its heat
    # path into the hub (the mass round). The app's `titanium_6al4v`
    # (its generic `titanium` is CP Grade 2, 275 MPa)
    p.material("titanium_6al4v", body=1)
    p.material("titanium_6al4v", body=2)
    spin_frame(p, pts["axle"])
    made[f"disc_{sx}"] = p
    # caliper (ISR 22-048 front, 22-049 rear: fs_corner.CALIPERS; length
    # and width estimated): a C round the disc, its two halves and the
    # bridge over the disc's edge
    p = U.fresh_part(app, f"caliper_{sx}")
    r1, r2 = C.BRAKE["cal_r"]
    zc = sum(L["disc"]) / 2
    half_w = C.CALIPER["width_est"] / 2
    r_mid = (r1 + r2) / 2
    ang = math.degrees(C.caliper(pts["axle"])["len_est"] / r_mid)
    pl = U.sector_plane(C.caliper_angle(pts["axle"]) - ang / 2)
    gap = C.DISC_T / 2 + 1.5
    for nm, zz in (("inboard half", (zc - half_w, zc - gap)),
                   ("outboard half", (zc + gap, zc + half_w))):
        U._revolve(p, nm, [(r1, zz[0]), (r2, zz[0]), (r2, zz[1]),
                           (r1, zz[1])], pl, ang)
    U._revolve(p, "bridge", [(C.DISC_OD / 2 + 2.0, zc - gap),
                             (r2, zc - gap), (r2, zc + gap),
                             (C.DISC_OD / 2 + 2.0, zc + gap)], pl, ang)
    p.material("aluminum_6061_t6")
    spin_frame(p, pts["axle"])
    made[f"caliper_{sx}"] = p
    return made


def run(d, g_gear, clock, axles=("front", "rear"), st=None,
        before_save=None, planetary_g=None):
    """The corners on the suspension's project, saved as
    corner_on_suspension.lob; `before_save(out)` runs on the open project
    first (the stage's rules as requirements: stage_corner). The planetary
    (`planetary_g`, modelled in corner.lob) rides in each corner as a mass
    item on its upright at the wheel centre."""
    app = App(d)
    susp_lob = (st.saved("suspension") if st is not None
                else Path(S.out_dir()) / "suspension.lob")
    d.call("open_project", path=str(susp_lob))
    import fs_rules as R
    # what this project inherits: the rules report counts a requirement
    # in the project that stated it (suspension.lob's are the suspension's)
    inherited = R.requirement_ids(app)
    out = {}
    for axle in axles:
        out[axle] = run_axle(app, d, g_gear, clock, axle)
        t0 = time.time()
        out[axle]["right"] = right_corner(d, axle)
        clock(f"corner {axle}: right corner (mirrored occurrences)", t0)
        if planetary_g:
            out[axle]["planetary"] = planetary_items(d, axle, planetary_g)
        t0 = time.time()
        out[axle]["upright_joints"] = upright_contacts(app, d, axle)
        clock(f"corner {axle}: the joints on the uprights", t0)
    # what holds each corner together (corner_mounting: the fasteners,
    # their holes and flanges, the end caps, the bearings pressed in), in
    # this project, so the corner stage's own corners are fastened and the
    # car, which starts from it, need not
    import corner_mounting as CMT
    for axle in axles:
        t0 = time.time()
        out[axle]["fastening"] = CMT.mount_axle(d, axle)
        clock(f"corner {axle}: fastened (corner_mounting)", t0)
    # the bolted joints through fit_fastener, and why the rest are not
    import fs_fit as FIT
    out["fit_fastener"] = FIT.summary()
    # T 2.8.3 / T 2.6.4: the whole corner, both sides, against everything
    # that moves relative to it, the rack stop to stop at the travel's ends
    # (corner_motion; requirements only, nothing placed or moved)
    import corner_motion as CM
    recompute_motion = (st is not None and st.mode in ("recompute", "check"))
    out["motion"] = CM.run(d, axles, clock, recompute=recompute_motion)
    import fs_folders as FF
    out["tab_folders"] = FF.file_tabs(d)
    if before_save is not None:
        before_save(out)
    # the corner's own rule rows were checked as each axle was placed; the
    # right corners and the fastening after them moved the assemblies, so
    # what reads stale is checked again on the corner as saved
    stale = [r["id"] for r in d.call("list_requirements")["requirements"]
             if r.get("rule") and r["id"] not in inherited
             and r.get("state") == "stale"
             and (r.get("measure") or {}).get("kind") != "reported"]
    if stale:
        d.request("check_requirements", {"ids": stale}, timeout=1800)
    out["rule_requirements"] = R.record(app, inherited)
    # (saved under the pipeline as well: the car stage opens it, and a
    # corner stage that left it unsaved built the car on a stale
    # suspension)
    S.save_built(d, Path(S.out_dir()) / "corner_on_suspension.lob")
    return out


def planetary_items(d, axle, mass_g):
    """The planetary in each corner of `axle`: a mass item riding on the
    machined upright at its `spin` Frame (the wheel centre), so each
    corner's placement carries its own and the mirrored one its mirror
    image (docs/assemblies/README.md#mass-items). The gears are modelled in
    corner.lob, not placed here: the upright's bore is drawn round them."""
    sx = U.SUFFIX[axle]
    d.call("set_active_part", part=f"susp_{axle}")
    occs = {o["name"]: o["id"]
            for o in d.call("list_occurrences")["occurrences"]}
    ids = []
    for side in (sx, sx[0] + "R"):
        r = d.call("add_mass_item", name=f"planetary {side}",
                   mass_g=float(mass_g), basis="datasheet",
                   note="the stepped planetary (sun, three planets, ring, "
                   "carrier) as modelled in corner.lob, weighed by the app; "
                   "at the wheel centre",
                   at={"occurrence": occs[f"upright_mach_{side}"],
                       "frame": "spin"})
        if r.get("error"):
            raise SystemExit(f"planetary {side}: {r}")
        ids.append(r["item"]["id"])
    return ids


def right_corner(d, axle):
    """The right corner: every left corner part placed again as its
    mirror image (add_occurrence mirror_of, about the car's centre plane:
    the right upright IS the left one, reflected, not a second part), then
    fastened where it stands to the right stand-in upright's `spin` frame
    (add_mate derive: pose), so the suspension's studies carry it. A
    standard part keeps its hand and cannot be mirrored: the corner has
    none (its bearings are envelopes)."""
    sx = U.SUFFIX[axle]
    rx = sx[0] + "R"
    d.call("set_active_part", part=f"susp_{axle}")
    occs = {o["name"]: o for o in d.call("list_occurrences")["occurrences"]}
    stand_in = occs[f"upright_{rx}"]["id"]
    made = {}
    for base in ("upright_mach", "motor", "bearings", "hub", "disc",
                 "caliper"):
        src = occs[f"{base}_{sx}"]
        r = d.call("add_occurrence", name=f"{base}_{rx}",
                   mirror_of={"occurrence": src["id"], "plane": "XZ"})
        if r.get("error"):
            raise SystemExit(f"{base}_{rx}: {r}")
        m = d.call("add_mate", type="fastened", name=f"{base}_{rx} on upright",
                   a={"occurrence": stand_in, "frame": "spin"},
                   b={"occurrence": r["id"], "frame": "spin"}, derive="pose")
        if m.get("error"):
            raise SystemExit(f"{base}_{rx} mate: {m}")
        made[base] = r["id"]
    before = {o["name"]: o["transform"] for o in
              d.call("list_occurrences")["occurrences"]}
    sol = d.call("solve_assembly")
    now = {o["name"]: o for o in d.call("list_occurrences")["occurrences"]}
    hold = {}
    for base in made:
        a = np.array(before[f"{base}_{rx}"]["position"])
        b = np.array(now[f"{base}_{rx}"]["transform"]["position"])
        qa = np.array(before[f"{base}_{rx}"]["orientation"])
        qb = np.array(now[f"{base}_{rx}"]["transform"]["orientation"])
        hold[f"{base}_{rx}"] = {
            "moved_mm": round(float(np.linalg.norm(a - b)), 4),
            "turned_deg": round(float(np.degrees(
                2 * np.arccos(min(1.0, abs(qa @ qb))))), 4),
            "mirrored": bool(now[f"{base}_{rx}"]["transform"].get(
                "mirror", now[f"{base}_{rx}"].get("mirrored")))}
        if hold[f"{base}_{rx}"]["moved_mm"] > 0.01 or \
                hold[f"{base}_{rx}"]["turned_deg"] > 0.01:
            raise SystemExit(f"{base}_{rx}: the fastened mate moved it "
                             f"{hold[f'{base}_{rx}']}")
    return {"how": "add_occurrence mirror_of {occurrence: left, plane: XZ}, "
            "fastened to the right stand-in upright with derive: pose",
            "solve": {k: sol.get(k) for k in ("errored_mates", "dof",
                                              "loops_closed")},
            "hold": hold}


STUDIES = {"front": {"rim": ("heave", "steer_static", "steer_bump"),
                     "members": ("heave", "steer_bump", "steer_droop")},
           "rear": {"rim": ("heave", "roll"), "members": ("heave", "roll")}}


def run_axle(app, d, g_gear, clock, axle):
    sx = U.SUFFIX[axle]
    t0 = time.time()
    pts = U.points(g_gear, axle)
    made = build_parts(app, pts, sx)
    clock(f"corner {axle}: parts", t0)
    t0 = time.time()
    asm = app.assembly(f"susp_{axle}", create=False)
    asm.activate()
    occs = {o["name"]: o["id"] for o in
            d.call("list_occurrences")["occurrences"]}
    g, X, Y, Z = U.frame_vectors(axle)
    q = quat_from_basis(X, Y, Z)
    new = {}
    for name in made:
        r = d.call("add_occurrence", part=name, name=name,
                   transform={"position": [float(c) for c in g["WC"]],
                              "orientation": q})
        new[name] = r["id"]
        d.call("add_mate", type="fastened", name=f"{name} on upright",
               a={"occurrence": occs[f"upright_{sx}"], "frame": "spin"},
               b={"occurrence": r["id"], "frame": "spin"}, flipped=False)
    sol = d.call("solve_assembly")
    clock(f"corner {axle}: placed", t0)
    studies = {s["name"]: s["id"] for s in
               d.call("list_motion_studies")["studies"]}
    asm_id = asm.id
    reqs = []
    t0 = time.time()
    still = (f"upright_mach_{sx}", f"motor_{sx}", f"caliper_{sx}", f"bearings_{sx}")
    # The wheel turns on the upright and everything below is fastened to
    # it: the rim's distance to each still part is the same at every pose
    # of the suspension, so each is one exact check (it was one per study)
    for part in still:
        reqs.append(app.require(
            f"rim clears {part} T 2.6.4",
            {"kind": "clearance", "document": asm_id,
             "a": occs[f"rim_{sx}"], "b": new[part], "mode": "exact"},
            at_least=5.0, source="T 2.6.4", rule="T 2.6.4"))
    # the caliper ends inside the wheel: >= 3 mm to the wheel's centre
    reqs.append(app.require(
        f"{sx} caliper clears the wheel centre",
        {"kind": "clearance", "document": asm_id,
         "a": occs[f"wheelcentre_{sx}"], "b": new[f"caliper_{sx}"],
         "mode": "exact"},
        at_least=C.CALIPER_TO_WHEEL_MIN, source="packaging (wheel)"))
    for sname in (f"{axle} {k}" for k in STUDIES[axle]["members"]):
        for a_ in (f"pushrod_{sx}", f"lca_{sx}", f"uca_{sx}", f"tierod_{sx}"):
            for part in (f"motor_{sx}", f"upright_mach_{sx}", f"caliper_{sx}"):
                if a_ in (f"lca_{sx}", f"uca_{sx}") and part == f"upright_mach_{sx}":
                    continue    # they meet it at the ball joints
                if a_ == f"tierod_{sx}" and part == f"upright_mach_{sx}":
                    continue
                reqs.append(app.require(
                    f"{a_} clears {part} ({sname})",
                    {"kind": "clearance", "document": asm_id,
                     "a": occs[a_], "b": new[part], "mode": "exact",
                     "motion_study": studies[sname]},
                    at_least=2.0, source="packaging"))
    # the disc runs clear of the upright and through the caliper's slot
    reqs.append(app.require(
        f"{sx} disc clears the upright", {
            "kind": "clearance", "document": asm_id,
            "a": new[f"disc_{sx}"], "b": new[f"upright_mach_{sx}"],
            "mode": "exact"}, at_least=1.5, source="packaging (brake)"))
    reqs.append(app.require(
        f"{sx} disc clears the caliper", {
            "kind": "clearance", "document": asm_id,
            "a": new[f"disc_{sx}"], "b": new[f"caliper_{sx}"],
            "mode": "exact"}, at_least=1.0, source="packaging (brake)"))
    # T 7.3.4: the motor's scatter shield is the upright's 7075 sleeve
    wall = U.MACH["sleeve_wall"]
    d.call("set_variable", name=f"corner_{sx.lower()}_shield_wall_mm",
           expression=f"{wall:.4f}", scope="project",
           comment="the upright's 7075-T6 sleeve round the motor "
                   "(corner_upright.MACH); 7075 is stronger than the rule's "
                   "6061-T6")
    reqs.append(app.require(f"{sx} motor scatter shield >= 2 mm 6061-T6 equiv. "
                            "(T 7.3.4)",
                            {"kind": "expression",
                             "expression": f"corner_{sx.lower()}_shield_wall_mm"},
                            at_least=2.0, source="T 7.3.4", rule="T 7.3.4"))
    gw = U.MACH["ring_wall"]
    d.call("set_variable", name=f"corner_{sx.lower()}_gearbox_wall_mm",
           expression=f"{gw:.4f}", scope="project",
           comment="the upright's 7075 wall round the planetary")
    reqs.append(app.require(f"{sx} planetary housing >= 3 mm (T 7.3.2, 7075 >= "
                            "6061-T6)",
                            {"kind": "expression",
                             "expression": f"corner_{sx.lower()}_gearbox_wall_mm"},
                            at_least=3.0, source="T 7.3.2", rule="T 7.3.2"))
    chk = d.request("check_requirements", {"ids": reqs}, timeout=3600)
    clock(f"corner {axle}: requirements", t0)
    rows = [{"name": r.get("name"), "state": r.get("state"),
             "value": r.get("value")} for r in chk.get("requirements", [])]
    masses = {}
    for name, p in made.items():
        try:
            mp = d.call("mass_properties", part=p.id)
            mg = mp["total"].get("mass_g")
            if mg is None:     # no material: 7075 for the upright
                mg = mp["total"]["volume_mm3"] * (
                    U.AL7075["density_kg_m3"] if "upright" in name
                    else 7850.0) * 1e-6
            masses[name] = mg / 1000.0
        except Exception as e:  # noqa: BLE001 - a receipt row, not a stop
            masses[name] = f"unread: {e}"
    return {"solve": {k: sol.get(k) for k in ("errored_mates", "dof",
                                              "loops_closed")},
            "requirements": rows, "summary": chk.get("summary"),
            "shield_wall_mm": wall, "masses_kg_as_modelled": masses}


def upright_contacts(app, d, axle):
    """The joints on the machined uprights, both sides: each bolt in its
    clevis, each ball on its bosses (the suspension stage holds the rest of
    each joint: suspension.json `joints`)."""
    sx = U.SUFFIX[axle]
    sj = S.read_stage_data("suspension")["axles"][axle]
    asm = app.assembly(f"susp_{axle}", create=False)
    asm.activate()
    occs = {o["name"]: o["id"] for o in
            d.call("list_occurrences")["occurrences"]}
    ids = []
    for side in ("L", "R"):
        up = occs[f"upright_mach_{sx[0]}{side}"]
        for k in ("lbj", "ubj", "tro"):
            jr = sj["joints"][f"{k} {sx[0]}{side}"]
            for nm, o in ((f"{k} {sx[0]}{side}: bolt in the upright's clevis",
                           jr["bolt"][0]),
                          (f"{k} {sx[0]}{side}: ball on the upright's "
                           "bosses", jr["ball"])):
                ids.append(app.require(
                    f"contact {nm}", {"kind": "contact", "document": asm.id,
                                      "a": o, "b": up, "expect": "touching"},
                    source="joint"))
    chk = d.request("check_requirements", {"ids": ids}, timeout=1800)
    rows = [{"name": r.get("name"), "state": r.get("state"),
             "detail": r.get("detail") if r.get("state") != "pass" else None}
            for r in chk.get("requirements", [])]
    return {"requirements": rows, "summary": chk.get("summary")}
