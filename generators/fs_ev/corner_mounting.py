# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""How a corner is held together (the mounting round): what bolts the
wheel to the hub, the disc to the hub, the caliper and the motor to the
upright, and the holes and flanges that takes. Everything here is in a
corner part's own frame (fs_corner: origin at the wheel centre, +Z the
spin axis outboard, u along it), the frame every corner part is modelled
in; the right corner is the left one mirrored, so drilling a left part
drills both.

The choices (numbers from fs_corner, corner_wheel and corner_upright):

- wheel to centre: Keizer's 12 holes (0.281 in on a 6.750 in PCD) through
  the two shells' flanges and our centre's clamp ring, 12.7 mm: 12 ISO
  4762 M6x20 (10.9) with ISO 4032 nuts, heads outboard.
- centre to hub: the centre was drilled for six M8 on a 96 mm PCD. Studs
  and nuts, not a centre lock: a centre lock's nut, drive pegs and the
  larger hub it needs weigh ~0.4 kg a corner more, and nothing in FS
  scores a wheel change (no pit stops; the endurance driver change does
  not touch the wheels). Six M8 8.8 at ~17 kN preload hold 6 x 17 x 0.2
  x 0.048 = 0.98 kN m by friction alone, 3.8x the motor's 21 N m through
  12.4:1 (260 N m) and over the front brake's ~0.7 kN m. The stud is an
  ISO 4017 M8x25 pressed in from inboard (its head behind the hub's
  flange, in the free ring between the hub's tube and the centre's), the
  nut outboard.
- disc to hub: the disc's bell ended in a flange that met the hub's disc
  flange only at an edge. The hub's flange is thickened outboard to 12 mm
  (u 28-40) and the bell is carried on to a 3 mm flange lying on it:
  six ISO 4762 M6x10 into the hub's thickened flange, tapped 7 mm blind
  (1.2 d).
- caliper to upright: the ISR 22-049 takes two M8 on a 56 mm pitch; they
  go in from inboard through the upright's caliper lug (u -30 to -7,
  23 mm) into the caliper's threads, 12 mm: ISO 4762 M8x35.
- motor to upright: the motor's outboard face sits on the web; a 7075
  end cap closes the sleeve's inboard end, its rim on the sleeve's end
  face and its boss on the motor's inboard face, four ISO 4762 M5x16
  into the motor's face: the cap clamps the motor against the web
  (a clamp joint: the cap on the sleeve). The sleeve is the motor's
  scatter shield (T 7.3.4: not perforated), so nothing is drilled in it.
- bearings: pressed into the upright and onto the hub (press joints).
"""
import math

import numpy as np

import corner_upright as U
import corner_wheel as W
import fs_corner as C
import fs_mount as M

L = C.LAYOUT
RIM = W.RIM

# wheel to centre
SHELL_FLANGE_T = 3.175          # each Keizer half's flange (0.125 in, their STEP)
RIM_STACK = (W.JOINT_U[0] - SHELL_FLANGE_T, W.JOINT_U[1] + SHELL_FLANGE_T)
# M6, placed where stated (fs_fit's fallback): Keizer's drawings call the
# holes 0.281 in, ASME B18.2.8's 1/4 in normal clearance, which
# fit_fastener now fits with an ASME B18.3 1/4-20 and an ASME B18.2.2 nut;
# but their STEP, which is what the shells are modelled from, drills them
# 0.3125 in (7.937 mm), no clearance for anything, so the fit refuses it.
# And T 10.2.1 wants a lock nut, which the app has no inch one of (ASME
# B18.16.6). Both before the rim bolt can be its 1/4 in one.
RIM_BOLT = ("iso4762", "M6", 20.0)
# centre to hub
HUB_BOLT = ("iso4017", "M8", 25.0)
HUB_PCD = W.CENTRE["hub_pcd"]
HUB_PHASE = math.pi / W.CENTRE["hub_bolts"]
HUB_FLANGE = L["hub_flange"]                   # (84, 90)
CENTRE_FACE = W.CENTRE["face_u"]               # (90, 95)
# disc to hub
BELL_IN, BELL_OUT = C.BRAKE["bell_r"]
HUB_DISC_R = (C.BEARING["d"] / 2.0, BELL_IN - 4.0)   # 40 .. 63.875
DISC_FLANGE_U = (L["disc_flange"][1], L["disc_flange"][1] + 8.0)   # 32-40
BELL_FLANGE_U = (DISC_FLANGE_U[1], DISC_FLANGE_U[1] + 3.0)        # 40-43
BELL_FLANGE_R = (HUB_DISC_R[0] + 1.0, BELL_IN)
DISC_BOLT = ("iso4762", "M6", 10.0)
DISC_PCD = 2 * 53.0
DISC_BOLTS = 6
# caliper to upright
CAL_R = C.DISC_OD / 2 - C.CALIPER["swept_h"] / 2          # 88.5, the pads
CAL_PITCH = C.CALIPER["pitch"]                             # 56
LUG_U = (-30.0, -7.0)            # corner_upright.machined: lz0 .. cal face
CAL_TAP = 12.0
CAL_BOLT = ("iso4762", "M8", 35.0)
# motor
SLEEVE_IN = U.SLEEVE_IN
SLEEVE_OUT = U.SLEEVE_IN + U.MACH["sleeve_wall"]
SLEEVE_END = L["motor"][0] - 4.0                           # -151
CAP_T = 4.0
# the plate's rim: on the millimetre of the sleeve's end face its chamfer
# leaves (corner_upright.MACH "sleeve_end_chamfer"), not out to the sleeve's
# outside (51.5): the tie rod at full rebound and lock and the front upper
# wishbone's front leg at full bump and lock pass over it
CAP_RO = SLEEVE_OUT - U.MACH_BASE["sleeve_end_chamfer"][0]     # 50.0
CAP_BEVEL = 2.0          # the plate's rim bevel, radial, over its thickness
# the rim's two flats (deg from the corner's x, as PORT_ANG): where the tie
# rod passes it at full rebound and lock (-149) and the upper wishbone at
# full bump and lock (94), corner_motion's packaging rows; CAP_FLAT_R from
# the axis (the rim is SLEEVE_OUT)
CAP_FLATS = ()
CAP_FLAT_R = 46.0
CAP_BOSS_R = C.MOTOR["od_mm"] / 2.0                        # on the face
# the cap is a ring round the motor's rear cover (fs_corner.MOTOR: 89.9 mm,
# standing 20 mm out of the housing on its axis), its boss on the housing's
# rear shoulder (r 45-48), the cooling jacket's closure: the motor itself is
# held by its front face (AMK's 4 x M4 on dia 80 into the web, not
# modelled). OPEN: what holds the ring (a sleeve lug's screws met the
# lower wishbone and the tie rod's end at full rebound and lock)
CAP_RI = C.MOTOR["rear_cover"]["od_mm"] / 2.0 + 1.0
CAP_PART = "Motor end cap"
# The cooling jacket (AMK: "the liquid cooling jacket must be designed and
# constructed by the user"): the 1.5 mm annulus between the motor's housing
# and the sleeve (fs_corner.SHIELD_GAP), sealed by an O-ring at each end,
# fed and drained through the end cap. Two bosses on the cap's inboard
# face take the coolant fittings (G 1/8, tapped 8.8), at r 37 either side
# of the top (70 / 110 deg from the corner's x, which is the car's -x: the
# front port forward of the top, the rear one behind it), each drilled
# through to a groove in the cap's boss that meets the annulus; the motor's
# lead leaves through an M20 x 1.5 gland behind the centre (180 deg, r 24).
PORT_R = 54.0           # on lobes of the ring, outside the sleeve (the
#                         motor's rear cover fills the ring)
# At 70 / 110 deg (either side of the top) the front upper wishbone's
# front leg ran through the rear port's boss and fitting at full bump and
# lock (6 mm, fs_hardpoints.motor_clearance; the app's packaging row read
# the cap 1 mm into it): the ports go where no link sweeps, ahead (20 deg:
# forward and a little up, the supply) and behind (160: the return), at
# both axles (fs_hardpoints' sweep of a port round the ring).
PORT_ANG = (20.0, 160.0)
# The brake line's bulkhead (fs_brakes): the caliper sits deep in the rim,
# its inlet ~25 mm under the rim, where a flexible hose cannot turn on its
# 2 in radius. So a hard line runs from the caliper through the channel
# between the upright and the rim and inboard along the sleeve to a -3AN
# bulkhead union in an ear of this cap, and the flex hose starts there,
# outside the wheel. The ear: in the cap's plate, out of its rim at
# EAR_ANG (deg from the corner's x, the car's -x: forward and a little
# down, where the line leaves the channel) to past the union's hole at
# EAR_R; EAR_T thick (the plate's 4 and 2 more on its inboard face).
EAR_ANG = -17.5
EAR_R = 85.0
EAR_W = 22.0
EAR_T = 6.0
EAR_HOLE = 9.8                  # -3AN bulkhead: 3/8-24 UNF
PORT_BOSS = (7.0, 8.0)          # its radius, its height off the cap's face
PORT_TAP = 8.8                  # G 1/8 tapping
# the motor's own M16 power gland in its rear cover's face (AMK's STEP: at
# r 31.5), where the lead leaves
GLAND = {"r": 31.5, "ang": 180.0}


def ang_pts(n, r, phase=0.0):
    return [(r * math.cos(phase + 2 * math.pi * i / n),
             r * math.sin(phase + 2 * math.pi * i / n)) for i in range(n)]


def caliper_pts():
    th = math.radians(C.CALIPER_ANGLE_DEG)
    dth = (CAL_PITCH / 2.0) / CAL_R
    return [(CAL_R * math.cos(th + s * dth), CAL_R * math.sin(th + s * dth))
            for s in (-1.0, 1.0)]


def _revolve_ring(d, part, name, r0, r1, u0, u1, material=None):
    """An annulus about the part's Z (a new body, of `material`)."""
    d.call("set_active_part", part=part)
    sk = M.ok(d.call("add_feature", feature={
        "type": "Sketch", "name": name, "plane": {
            "origin": [0.0, 0.0, float(u0)], "normal": [0.0, 0.0, 1.0],
            "uAxis": [1.0, 0.0, 0.0]},
        "entities": [{"type": "circle", "center": [0.0, 0.0],
                      "radius": float(r1)}] + (
            [{"type": "circle", "center": [0.0, 0.0], "radius": float(r0)}]
            if r0 > 0 else [])}), name)
    fid = M.ok(d.call("add_feature", feature={
        "type": "Extrude", "name": name, "sketch_id": sk["id"],
        "distance": float(u1 - u0), "mode": "new_body"}), name)["id"]
    if material:
        d.call("set_material", feature_id=fid, material=material)
    return fid


def axial_holes(pts, u0, u1, dia):
    return [((x, y, 0.0), (0.0, 0.0, 1.0), dia, u0, u1) for x, y in pts]


def build_geometry(d, sx, hub_holes_local):
    """The left corner `sx`'s parts drilled and completed (the right
    ones are their mirror images). `hub_holes_local`: the studs' (x, y)
    in the hub's frame (read off the wheel centre's placement)."""
    hub, disc = f"hub_{sx}", f"disc_{sx}"
    # the hub's disc flange thickened outboard, and the disc's bell carried
    # on to a flange lying on it
    _revolve_ring(d, hub, "disc bolting flange", HUB_DISC_R[0],
                  HUB_DISC_R[1], *DISC_FLANGE_U, material="aluminum_6061_t6")
    _revolve_ring(d, disc, "bell extension", BELL_IN, BELL_OUT,
                  L["disc_flange"][1] + 3.0, BELL_FLANGE_U[1],
                  material="titanium_6al4v")
    _revolve_ring(d, disc, "bell bolting flange", BELL_FLANGE_R[0],
                  BELL_FLANGE_R[1], *BELL_FLANGE_U,
                  material="titanium_6al4v")
    dp = ang_pts(DISC_BOLTS, DISC_PCD / 2.0)
    M.drill(d, disc, axial_holes(dp, BELL_FLANGE_U[0] - 0.5,
                                 BELL_FLANGE_U[1] + 0.5,
                                 M.clearance_d("M6")), "bell bolt hole")
    # the disc bolts' threads, blind in the thickened flange from its
    # outboard face (a Hole cuts the one body it starts in: the flange
    # ring, not the hub's own flange under it), 7 of its 8 mm
    M.tap(d, hub, [((x, y, 0.0), (0.0, 0.0, -1.0),
                    -(DISC_FLANGE_U[1] + 0.5), -(DISC_FLANGE_U[0] + 1.0))
                   for x, y in dp], "M6", "disc bolt thread (M6)")
    # the studs through the hub's wheel flange
    M.drill(d, hub, axial_holes(hub_holes_local, HUB_FLANGE[0] - 0.5,
                                HUB_FLANGE[1] + 0.5, 8.4), "stud hole")
    # the caliper's two M8: clearance through the upright's lug, threads in
    # the caliper
    cp = caliper_pts()
    M.drill(d, f"upright_mach_{sx}", axial_holes(cp, LUG_U[0] - 0.5,
                                                 LUG_U[1] + 0.5, 9.0),
            "caliper bolt hole")
    M.tap(d, f"caliper_{sx}", [((x, y, 0.0), (0.0, 0.0, 1.0), LUG_U[1] - 0.5,
                                LUG_U[1] + CAL_TAP) for x, y in cp], "M8",
          "caliper thread (M8)")


def build_cap(d):
    """The motor's end cap (one part for all four corners): a plate on
    the sleeve's end face and a boss on the motor's face."""
    d.call("add_part", name=CAP_PART)
    # the plate: its rim bevelled on the inboard face (CAP_BEVEL in from
    # the rim there, the full radius on the sleeve's end face): the tie
    # rod at full rebound and lock passed over its square edge
    d.call("set_active_part", part=CAP_PART)
    u0, u1 = SLEEVE_END - CAP_T, SLEEVE_END
    prof = [(CAP_RI, u0), (CAP_RO - CAP_BEVEL, u0), (CAP_RO, u1),
            (CAP_RI, u1)]
    sk = M.ok(d.call("add_feature", feature={
        "type": "Sketch", "name": "plate profile", "plane": {
            "origin": [0.0, 0.0, 0.0], "normal": [0.0, -1.0, 0.0],
            "uAxis": [1.0, 0.0, 0.0]},
        "entities": [{"type": "line", "a": [float(a[0]), float(a[1])],
                      "b": [float(b[0]), float(b[1])]}
                     for a, b in zip(prof, prof[1:] + prof[:1])]}),
        "plate profile")
    plate = M.ok(d.call("add_feature", feature={
        "type": "Revolve", "name": "plate", "sketch_id": sk["id"],
        "axis": {"kind": "z"}, "angle_deg": 360.0, "mode": "new_body"}),
        "plate")["id"]
    # its rim relieved (a flat at CAP_FLAT_R) where the tie rod passes at
    # full rebound and lock and the upper wishbone at full bump and lock
    # (the rest of the rim still seats on the sleeve's end)
    for k, ang in enumerate(CAP_FLATS):
        a_ = math.radians(ang)
        e, p = np.array([math.cos(a_), math.sin(a_)]), \
            np.array([-math.sin(a_), math.cos(a_)])
        q = [CAP_FLAT_R * e + 30.0 * p, 60.0 * e + 30.0 * p,
             60.0 * e - 30.0 * p, CAP_FLAT_R * e - 30.0 * p]
        sk = M.ok(d.call("add_feature", feature={
            "type": "Sketch", "name": f"rim flat {k + 1}", "plane": {
                "origin": [0.0, 0.0, float(u0 - 1.0)],
                "normal": [0.0, 0.0, 1.0], "uAxis": [1.0, 0.0, 0.0]},
            "entities": [{"type": "line", "a": [float(a[0]), float(a[1])],
                          "b": [float(b[0]), float(b[1])]}
                         for a, b in zip(q, q[1:] + q[:1])]}),
            f"rim flat {k + 1}")
        M.ok(d.call("add_feature", feature={
            "type": "Extrude", "name": f"rim flat {k + 1}",
            "sketch_id": sk["id"], "distance": float(CAP_T + 2.0),
            "mode": "cut"}), f"rim flat {k + 1}")
    boss = _revolve_ring(d, CAP_PART, "boss", CAP_RI, SLEEVE_IN - 1.0,
                         SLEEVE_END, L["motor"][0])
    plate = M.ok(d.call("add_feature", feature={
        "type": "Boolean", "name": "boss on the plate", "target_id": plate,
        "tool_id": boss, "op": "union"}), "boss")["id"]
    # a lobe under each coolant port (the ring is too narrow for them)
    for k, ang in enumerate(PORT_ANG):
        plate = _lobe(d, f"port lobe {k + 1}", plate, ang, SLEEVE_OUT - 6.0,
                      PORT_R, PORT_BOSS[0] + 1.0, SLEEVE_END - CAP_T, CAP_T)
    # the coolant ports' bosses and their tapped holes, the lead's gland
    u_f = SLEEVE_END - CAP_T
    br, bh = PORT_BOSS
    pp = port_pts()
    for k, (x, y) in enumerate(pp):
        d.call("set_active_part", part=CAP_PART)
        sk = M.ok(d.call("add_feature", feature={
            "type": "Sketch", "name": f"port boss {k + 1}", "plane": {
                "origin": [0.0, 0.0, float(u_f - bh)],
                "normal": [0.0, 0.0, 1.0], "uAxis": [1.0, 0.0, 0.0]},
            "entities": [{"type": "circle", "center": [float(x), float(y)],
                          "radius": float(br)}]}), "port boss")
        bf = M.ok(d.call("add_feature", feature={
            "type": "Extrude", "name": f"port boss {k + 1}",
            "sketch_id": sk["id"], "distance": float(bh),
            "mode": "new_body"}), "port boss")["id"]
        # one machined plate: the boss fused to it
        plate = M.ok(d.call("add_feature", feature={
            "type": "Boolean", "name": f"port boss {k + 1} on the plate",
            "target_id": plate, "tool_id": bf, "op": "union"}),
            "port boss")["id"]
    M.drill(d, CAP_PART, axial_holes(pp, u_f - bh - 0.5, SLEEVE_END + 0.5,
                                     PORT_TAP), "coolant port (G 1/8)")
    # the brake bulkhead's ear: a lobe of the plate from inside its rim
    # out past the union's hole, its end round, fused to the plate
    d.call("set_active_part", part=CAP_PART)
    a = math.radians(EAR_ANG)
    ex, ey = math.cos(a), math.sin(a)
    nx, ny = -ey, ex
    r0, r1, hw = SLEEVE_OUT - 6.0, EAR_R, EAR_W / 2.0
    p = [(r0 * ex + hw * nx, r0 * ey + hw * ny),
         (r1 * ex + hw * nx, r1 * ey + hw * ny),
         (r1 * ex - hw * nx, r1 * ey - hw * ny),
         (r0 * ex - hw * nx, r0 * ey - hw * ny)]
    def ln(q0, q1):
        return {"type": "line", "a": [float(v) for v in q0],
                "b": [float(v) for v in q1]}
    ents = [ln(p[0], p[1]),
            {"type": "arc", "center": [r1 * ex, r1 * ey], "radius": hw,
             "start_angle_deg": EAR_ANG - 90.0,
             "end_angle_deg": EAR_ANG + 90.0},
            ln(p[2], p[3]), ln(p[3], p[0])]
    u_e = SLEEVE_END - EAR_T
    sk = M.ok(d.call("add_feature", feature={
        "type": "Sketch", "name": "brake bulkhead ear", "plane": {
            "origin": [0.0, 0.0, float(u_e)], "normal": [0.0, 0.0, 1.0],
            "uAxis": [1.0, 0.0, 0.0]}, "entities": ents}), "ear")
    ef = M.ok(d.call("add_feature", feature={
        "type": "Extrude", "name": "brake bulkhead ear",
        "sketch_id": sk["id"], "distance": float(EAR_T),
        "mode": "new_body"}), "ear")["id"]
    M.ok(d.call("add_feature", feature={
        "type": "Boolean", "name": "brake bulkhead ear on the plate",
        "target_id": plate, "tool_id": ef, "op": "union"}), "ear")
    M.drill(d, CAP_PART, axial_holes([ear_pt()], u_e - 0.5,
                                     SLEEVE_END + 0.5, EAR_HOLE),
            "brake bulkhead hole (3/8-24)")
    d.call("set_active_part", part=CAP_PART)
    for b in range(len(d.call("get_state")["bodies"])):
        d.call("set_material", body=b, material="aluminum_7075_t6")


def _lobe(d, name, plate, ang, r0, r1, hw, u, t):
    """A lobe of the cap's plate at `ang` (deg) from r0 out to r1, its end
    round (hw), t thick from u outboard, fused to the plate."""
    d.call("set_active_part", part=CAP_PART)
    a = math.radians(ang)
    ex, ey = math.cos(a), math.sin(a)
    nx, ny = -ey, ex
    p = [(r0 * ex + hw * nx, r0 * ey + hw * ny),
         (r1 * ex + hw * nx, r1 * ey + hw * ny),
         (r1 * ex - hw * nx, r1 * ey - hw * ny),
         (r0 * ex - hw * nx, r0 * ey - hw * ny)]

    def ln(q0, q1):
        return {"type": "line", "a": [float(v) for v in q0],
                "b": [float(v) for v in q1]}
    ents = [ln(p[0], p[1]),
            {"type": "arc", "center": [r1 * ex, r1 * ey], "radius": hw,
             "start_angle_deg": ang - 90.0, "end_angle_deg": ang + 90.0},
            ln(p[2], p[3]), ln(p[3], p[0])]
    sk = M.ok(d.call("add_feature", feature={
        "type": "Sketch", "name": name, "plane": {
            "origin": [0.0, 0.0, float(u)], "normal": [0.0, 0.0, 1.0],
            "uAxis": [1.0, 0.0, 0.0]}, "entities": ents}), name)
    f = M.ok(d.call("add_feature", feature={
        "type": "Extrude", "name": name, "sketch_id": sk["id"],
        "distance": float(t), "mode": "new_body"}), name)["id"]
    return M.ok(d.call("add_feature", feature={
        "type": "Boolean", "name": f"{name} on the plate", "target_id": plate,
        "tool_id": f, "op": "union"}), name)["id"]


def port_pts():
    """The coolant ports' centres in the cap's frame (x, y)."""
    return [(PORT_R * math.cos(math.radians(a)),
             PORT_R * math.sin(math.radians(a))) for a in PORT_ANG]


def gland_pt():
    a = math.radians(GLAND["ang"])
    return (GLAND["r"] * math.cos(a), GLAND["r"] * math.sin(a))


def ear_pt():
    """The brake bulkhead's hole in the cap's frame (x, y)."""
    a = math.radians(EAR_ANG)
    return (EAR_R * math.cos(a), EAR_R * math.sin(a))


def fasteners_local():
    """Every fastener of a corner in the corner's frame: (name, standard,
    size, length, head (x, y, u), out, nut at u or None, the part it
    rides on, which frame it is in: 'wheel' (the wheel centre's) or
    'upright' (the upright's, hub's, disc's, motor's))."""
    out = []
    for x, y in ang_pts(RIM["bolts"], RIM["bolt_pcd_mm"] / 2.0):
        # (the nut 0.3 mm off the inner shell's flange: its face is not
        # quite flat under a nut's corners)
        out.append(("rim bolt", *RIM_BOLT, (x, y, RIM_STACK[1]),
                    (0, 0, 1.0), RIM_STACK[0] - 0.3, "wheelcentre", "wheel"))
    for x, y in ang_pts(W.CENTRE["hub_bolts"], HUB_PCD / 2.0, HUB_PHASE):
        out.append(("wheel stud", *HUB_BOLT, (x, y, HUB_FLANGE[0]),
                    (0, 0, -1.0), CENTRE_FACE[1], "wheelcentre", "wheel"))
    for x, y in ang_pts(DISC_BOLTS, DISC_PCD / 2.0):
        out.append(("bell bolt", *DISC_BOLT, (x, y, BELL_FLANGE_U[1]),
                    (0, 0, 1.0), None, "hub", "upright"))
    for x, y in caliper_pts():
        out.append(("caliper bolt", *CAL_BOLT, (x, y, LUG_U[0]),
                    (0, 0, -1.0), None, "upright_mach", "upright"))
    return out


MIR = np.diag([1.0, -1.0, 1.0])


def _fasten(d, name, a_occ, b_occ):
    """A fastened mate (derive: pose) so the suspension's studies carry a
    fastener with the part it is in: it places, the fastener holds."""
    return M.ok(d.call("add_mate", type="fastened", name=name,
                       a={"occurrence": a_occ, "origin": True},
                       b={"occurrence": b_occ, "origin": True},
                       derive="pose"), name)["id"]


def _occ(d, asm, name):
    d.call("set_active_part", part=asm)
    for o in d.call("list_occurrences")["occurrences"]:
        if o["name"] == name:
            return o
    raise SystemExit(f"{asm}: no occurrence '{name}'")


def mount_axle(d, axle):
    """One axle's corners held together, in its suspension assembly
    (susp_front / susp_rear: the corner stage's own project, which the car
    starts from): the left parts drilled and completed (build_geometry),
    the motor's end caps placed, every fastener placed on both sides and
    fastened to the part it rides on, the bearings pressed in and the end
    caps clamped. The right corner is the left one mirrored."""
    asm = f"susp_{axle}"
    sx = {"front": "FL", "rear": "RL"}[axle]
    rx = sx[0] + "R"
    have = {p["name"] for p in d.call("list_parts")["parts"]}
    if CAP_PART not in have:
        build_cap(d)
    T = M.Tree(d, asm)
    hub = {s: T[f"hub_{s}"] for s in (sx, rx)}
    wc = {s: T[f"wheelcentre_{s}"] for s in (sx, rx)}
    # the studs' places in the hub's frame, from each side's centre
    need = []
    for s in (sx, rx):
        for x, y in ang_pts(6, HUB_PCD / 2.0, HUB_PHASE):
            w = M.Tree.world(wc[s], (x, y, HUB_FLANGE[0]))
            q = M.Tree.local(hub[s], w)
            if not any(np.hypot(q[0] - a, q[1] - b) < 0.05
                       for a, b in need):
                need.append((float(q[0]), float(q[1])))
    build_geometry(d, sx, need)
    # the end caps: the left on the left motor's placement, the right its
    # mirror (as the right corner's parts are)
    mo = _occ(d, asm, f"motor_{sx}")
    cap = M.ok(d.call("add_occurrence", part=CAP_PART,
                      name=f"motor end cap {sx}",
                      transform=mo["transform"]), "cap")["id"]
    _fasten(d, f"motor end cap {sx} on motor", mo["id"], cap)
    capr = M.ok(d.call("add_occurrence", name=f"motor end cap {rx}",
                       mirror_of={"occurrence": cap, "plane": "XZ"}),
                "cap R")["id"]
    mor = _occ(d, asm, f"motor_{rx}")
    _fasten(d, f"motor end cap {rx} on motor", mor["id"], capr)
    occ = {o["name"]: o["id"] for o in
           d.call("list_occurrences")["occurrences"]}
    n = 0
    for (what, std, size, length, head, out, nut_u, rides,
         frame) in fasteners_local():
        for s in (sx, rx):
            ref = wc[s] if frame == "wheel" else hub[s]
            if frame == "upright" and s == rx:
                # the right corner is the left mirrored: its fastener is
                # the left one's mirror image (a screw keeps its hand:
                # placed, not mirrored)
                hl = M.Tree.world(hub[sx], head)
                ol = M.Tree.world_dir(hub[sx], out)
                h, o = MIR @ hl, MIR @ ol
                nu = None if nut_u is None else MIR @ M.Tree.world(
                    hub[sx], (head[0], head[1], nut_u))
            else:
                h = M.Tree.world(ref, head)
                o = M.Tree.world_dir(ref, out)
                nu = None if nut_u is None else M.Tree.world(
                    ref, (head[0], head[1], nut_u))
            grip = 0.0 if nu is None else float(np.linalg.norm(h - nu))
            d.call("set_active_part", part=asm)
            sc, nt, fitted = M.bolt(d, h, o, size, grip, std=std,
                                    nut=nu is not None, length=length,
                                    name=f"{what} {s}")
            part_occ = occ[f"{rides}_{s}"]
            # a fitted joint's pieces ride their holes, and the parts it
            # clamps are mated: only one placed by hand needs its mates
            if not fitted:
                _fasten(d, f"{what} {s} {n}", part_occ, sc)
                if nt:
                    _fasten(d, f"{what} nut {s} {n}", part_occ, nt)
            n += 1
    rows = [{"axle": axle, "fasteners": n}]
    # the bearings pressed in, the end caps clamped on the sleeves' ends
    T2 = M.Tree(d, asm)
    for s in (sx, rx):
        for other in ("upright_mach", "hub"):
            M.join_touching(d, "press", f"bearings {s} in {other}",
                            T2[f"bearings_{s}"], T2[f"{other}_{s}"])
        M.join_touching(d, "clamp", f"motor end cap {s} on the sleeve",
                        T2[f"motor end cap {s}"], T2[f"upright_mach_{s}"])
        # the tire's beads seated on the shells' seats by its pressure
        M.join_touching(d, "press", f"tire {s} on the rim's bead seats",
                        T2[f"tire_{s}"], T2[f"rim_{s}"])
        rows.append({"corner": s, "press": 3, "clamp": 1})
    return rows
