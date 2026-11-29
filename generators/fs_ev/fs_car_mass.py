# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The whole car's mass model (phase 9): the app's per-part body rows,
corrected where a modelled solid is an envelope, placed by each occurrence
and combined into the mass, the centre of mass and the inertia about it.

Kept apart from fs_car.py (which builds the car) so that changing how the
car is weighed does not invalidate the built project's cache.
"""
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import fs_spec as S              # noqa: E402

# --- what the app's geometry does not weigh right, and what replaces it ----
# Each row is a part (or a body of it) whose modelled solid is an ENVELOPE:
# its app mass (volume x the library density) is not the part's mass. The
# receipt prints the app's number and the corrected one side by side.
TIRE_KG = 3.8     # a 16.0 x 7.5-10 FS slick: a generator ESTIMATE for the
#                   class (3.5-4.2 kg), not a datasheet value; the app's
#                   tire is a solid rubber torus (air included)
WHEEL_KG = 2.4    # a 10 x 7 in one-piece aluminium FS wheel (rim + centre):
#                   an ESTIMATE for the class; the app's rim is a thick
#                   barrel envelope
DRIVER_SEGMENTS = {   # fractions of the body mass (Winter, "Biomechanics and
    #                   Motor Control of Human Movement", 4th ed., table 4.1)
    "head": 0.081, "trunk": 0.497, "upper arm": 0.028, "forearm": 0.016,
    "hand": 0.006, "thigh": 0.100, "shank": 0.0465, "foot": 0.0145}


_G = []


def _graph():
    """The frame graph the bodywork is designed on (as fs_car builds it)."""
    if not _G:
        import fs_frame as F
        g = F.design()
        F.place_templates(g)
        _G.append(g)
    return _G[0]


def driver_body_kg(name):
    """A Driver body's mass from its name (DRIVER_SEGMENTS x 75 kg)."""
    for seg, f in DRIVER_SEGMENTS.items():
        if name.startswith(seg):
            return f * S.DRIVER_KG
    return 0.0


# ---------------------------------------------------------------------------
# the mass model
def quat_R(q):
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def leaves(d, asm, ids_by_id, kinds, T0=None, path=()):
    """Every visible leaf occurrence under `asm`, its world rotation and
    position (sub-assemblies composed)."""
    R0, p0 = T0 if T0 else (np.eye(3), np.zeros(3))
    d.call("set_active_part", part=asm)
    out = []
    for o in d.call("list_occurrences")["occurrences"]:
        if not o.get("visible", True):
            continue
        name = ids_by_id[o["part_id"]]
        tr = o["transform"]
        R = R0 @ quat_R(tr["orientation"])
        p = R0 @ np.array(tr["position"], float) + p0
        if kinds.get(name) == "assembly":
            out += leaves(d, name, ids_by_id, kinds, (R, p),
                          path + (o["name"],))
        else:
            out.append({"occurrence": o["name"], "part": name,
                        "path": path, "R": R, "p": p})
    return out


def body_rows(d, part, cache):
    if part not in cache:
        mp = d.call("mass_properties", part=part)
        cache[part] = mp
    return cache[part]


def corrected_bodies(part, mp, acc_corr):
    """Per body (mass_kg, centre, unit inertia about it in mm^2, why): the
    app's own mass where the body is what it models; the correction where
    it is an envelope (see the tables at the top)."""
    rows = []
    bodies = mp["bodies"]
    for b in bodies:
        v = b["volume_mm3"]
        # the app's body `inertia` is the VOLUME's second moment (mm^5),
        # with or without a material: per unit volume it is mm^2, the
        # radius-of-gyration tensor any mass scales
        unit = np.array(b["inertia"], float) / v
        m = (b.get("mass_g") or 0.0) / 1000.0
        why = "app" if b.get("mass_g") else "no material"
        nm = b.get("name", "")
        if part.startswith("wheel_") and nm == "tire":
            m, why = TIRE_KG, "estimate (TIRE_KG)"
        elif part.startswith("wheel_") and nm == "rim":
            m, why = WHEEL_KG * 0.8, "estimate (WHEEL_KG, 80 % rim)"
        elif part.startswith("wheelcentre_"):
            m, why = WHEEL_KG * 0.2, "estimate (WHEEL_KG, 20 % centre)"
        elif part.startswith("motor_"):
            import fs_corner as C
            m, why = C.MOTOR["mass_kg"], "datasheet (fs_corner.MOTOR)"
        elif part == "Driver":
            m, why = driver_body_kg(nm), "driver segment (DRIVER_SEGMENTS)"
        elif part == "Seat":
            import fs_controls as CC
            area = v / S.SEAT_SHELL_MM
            m = area * (CC.SEAT_SKIN * 1550.0 + CC.SEAT_FOAM *
                        CC.SEAT_FOAM_KG_M3) * 1e-9
            why = "layup (2 mm CFRP + 8 mm foam), as stage_controls"
        elif part == "Undertray":
            # one fused body: its layup mass (fs_bodywork's zone areas x
            # areal mass), at the solid's centre (the 10 mm zones weigh a
            # little less than their share of the volume: a small error)
            import fs_bodywork as B
            m = B.undertray_layup_kg(B.undertray(_graph()))
            why = "layup (5/10 mm CFRP-Nomex sandwich), fs_bodywork"
        elif part == "Head restraint pad":
            m, why = v * 80e-9, "foam 80 kg/m^3, as stage_controls"
        rows.append([m, np.array(b["center_of_mass_mm"], float), unit, why])
    if part in acc_corr:
        # stage_accumulator.mass_corrected: the part's corrected mass and
        # CoG; its bodies scaled to that mass for the inertia
        c = acc_corr[part]
        app = sum(r[0] for r in rows) or 1.0
        k = c["mass_g"] / 1000.0 / app
        for r in rows:
            r[0] *= k
            r[3] = "stage_accumulator.mass_corrected"
        # move the centres so the part's centre is the corrected one
        cm = sum(r[0] * r[1] for r in rows) / max(sum(r[0] for r in rows),
                                                  1e-12)
        shift = np.array(c["cog_mm"]) - cm
        for r in rows:
            r[1] = r[1] + shift
    return rows


def mass_model(rows_by_leaf):
    """Total mass, CoG and inertia about the CoG (kg mm^2) of the leaves."""
    M, mom = 0.0, np.zeros(3)
    for lf in rows_by_leaf:
        for m, c, unit, why in lf["bodies"]:
            M += m
            mom += m * c
    cg = mom / M
    I = np.zeros((3, 3))
    for lf in rows_by_leaf:
        for m, c, unit, why in lf["bodies"]:
            r = c - cg
            I += m * unit + m * ((r @ r) * np.eye(3) - np.outer(r, r))
    return M, cg, I


def world_bodies(lf, rows):
    """A leaf's body rows in world space (centre and inertia rotated)."""
    R, p = lf["R"], lf["p"]
    return [[m, R @ c + p, R @ unit @ R.T, why] for m, c, unit, why in rows]


def system_of(lf):
    """Which system a leaf belongs to (the mass budget's rows)."""
    top = lf["path"][0] if lf["path"] else lf["occurrence"]
    part = lf["part"]
    if top.startswith("Frame"):
        return "frame"
    if top.startswith("susp_"):
        if part.startswith(("upright_mach", "motor", "bearings", "hub",
                            "disc", "caliper", "wheel")):
            return "corners"
        return "suspension"
    if top.startswith("Accumulator"):
        return "accumulator"
    if top.startswith("Cockpit"):
        return "controls"
    if top.startswith("Aero"):
        return "aero"
    if top.startswith("Bodywork"):
        return "bodywork"
    if top == "Driver":
        return "driver"
    return "other"


BOUGHT = ("motor_", "bearings_", "caliper_", "wheel_", "wheelcentre_",
          "damper_", "Master cylinders", "Segment 28s3p",
          "TSAC electrical envelopes", "TSAC maintenance plugs",
          "Steering wheel")


def is_bought(part):
    return part.startswith(BOUGHT)


# what the model does not have, as an allowance (generator ESTIMATES, not
# measured and not from datasheets): the receipt reports the measured car
# and, separately, the car with these
NOT_MODELLED_KG = {
    "inverters (4 channels)": 7.0,
    "cooling (radiators, pumps, hoses, coolant)": 6.0,
    "HV and LV wiring, connectors": 6.0,
    "LV battery, VCU, dash, sensors": 3.0,
    # was "bodywork, undertray, floor panel": 8.0; the undertray, nose and
    # sidepods are modelled now (fs_bodywork), the footwell's floor
    # closeout ahead of the undertray (x -475..290) and the bodywork's
    # fixings are not
    "footwell floor closeout, bodywork fixings": 1.0,
    "brake lines and fluid, fasteners, pickup tabs": 3.0,
    "harness (belts) and impact attenuator": 3.0,
}
