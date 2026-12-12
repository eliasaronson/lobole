# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The whole car's mass budget: the app's per-part body rows placed by
each occurrence, sorted into the budget's rows (system_of), and combined
as the cross-check of the app's own total. What a body weighs where its
material is not it is a mass override set where the part is built
(fs_spec.set_part_density, share_part_mass), so the rows are the app's.

Kept apart from fs_car.py (which builds the car) so that changing how the
car is weighed does not invalidate the built project's cache.
"""
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)


# ---------------------------------------------------------------------------
# the mass model
def quat_R(q):
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def leaves(d, asm, ids_by_id, kinds, T0=None, path=(), idpath=()):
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
        if tr.get("mirror") or o.get("mirrored"):
            # a mirrored occurrence: its bodies are the part's reflected in
            # its own XZ plane (S = diag(1, -1, 1)), then placed rigidly
            R = R @ np.diag([1.0, -1.0, 1.0])
        p = R0 @ np.array(tr["position"], float) + p0
        if kinds.get(name) == "assembly":
            out += leaves(d, name, ids_by_id, kinds, (R, p),
                          path + (o["name"],), idpath + (o["id"],))
        else:
            # `ids`: the id chain ("2/17") that names it where names
            # repeat (a bolt's occurrences all share its part's name)
            out.append({"occurrence": o["name"], "part": name,
                        "path": path, "R": R, "p": p,
                        "ids": idpath + (o["id"],)})
    return out


def body_rows(d, part, cache):
    if part not in cache:
        mp = d.call("mass_properties", part=part)
        cache[part] = mp
    return cache[part]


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
        if systems_group(part) not in ("other", "fasteners"):
            # a systems part its motor carries (fs_systems on_motor):
            # its system's row, where it is placed notwithstanding
            return "systems: " + systems_group(part)
        if part.startswith(("upright_mach", "motor", "bearings", "hub",
                            "disc", "caliper", "rim", "tire", "wheelcentre",
                            "Motor end cap")):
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
    if not lf["path"] and systems_group(part) not in ("other",
                                                       "fasteners"):
        # a route's own part (docs/assemblies/routing.md#the-route-part),
        # placed in the car itself: its system's row by its name
        return "systems: " + systems_group(part)
    if top.startswith("Systems"):
        # the system's sub-assembly (fs_systems.GROUPS) names its row
        if len(lf["path"]) > 1 and lf["path"][1] in SYSTEM_FOLDERS:
            return "systems: " + SYSTEM_FOLDERS[lf["path"][1]]
        return "systems: " + systems_group(part)
    return "other"


# the systems round's parts (fs_systems) by name: which budget row, and
# which are made (the rest of the systems' parts are bought); kept here so
# that weighing the car imports nothing of the systems' layout
SYSTEMS_GROUPS = [
    ("inverters", ("AMK 2WD inverter", "Inverter enclosure", "TS bay",
                   "Cold plate pipes", "TS junction box", "HVD", "Data logger",
                   "Discharge", "TSMP resistor", "Cable gland", "TSAL red",
                   "Spacer 12 (TS junction box)")),
    ("cooling", ("Radiator", "Coolant", "Header tank", "Pump tabs", "hose ",
                 "Spacer 10 (radiator)", "Motor coolant fittings")),
    ("LV and shutdown", ("LV ", "VCU", "DC-DC", "BSPD", "Shutdown circuit",
                         "Inertia switch", "Spacer 10 x 5", "Master switch",
                         "Spacer 10 (master switch",
                         "Battery isolator", "TS measuring", "Side shutdown",
                         "Shutdown button", "TSAL", "Brake light")),
    ("dash and controls", ("Dash", "Display", "Cockpit shutdown", "TS on",
                           "Ready-to-drive", "AMS indicator",
                           "IMD indicator", "TS off", "Steering quick",
                           "Accelerator", "APPS", "BSE", "Brake pressure")),
    ("harness", ("HV ", "Phase cables", "TS duct", "TSMP lead",
                 "LV harness", "Ground strap", "Ground stud", "LVS ground",
                 "IMD chassis", "GND measuring", "BSPD current sensor",
                 "P-clip", "Harness clip", "Spacer 10 (harness",
                 "Motor lead gland")),
    ("brake lines", ("Brake line", "Brake hose", "Brake union", "Brake tee",
                     "Spacer 10 (brake")),
    ("safety (IA, AIP, harness, jacking)", ("AIP", "Impact attenuator",
                                            "Driver harness", "Harness ",
                                            "Rear jacking bar",
                                            "Push bar eyes")),
]
SYSTEMS_MADE = ("Inverter enclosure", "TS bay", "LV battery case",
                "LV battery feet", "LV electronics plate", "Spacer",
                "BSPD", "Shutdown circuit board", "Radiator fan shroud",
                "Header tank", "Cold plate pipes", "Master switch panel",
                "Side shutdown button panel", "TSAL", "Display bracket",
                "Dash switch panel", "Accelerator pedal", "APPS bracket",
                "Accelerator stop post", "BSE manifold block",
                "Accelerator spring cup", "BOTS flap",
                # round 4 (fs_safety, fs_brakes)
                "AIP", "Impact attenuator front plate", "Harness shoulder tabs",
                "Harness lap pads", "Harness lap eye brackets",
                "Rear jacking bar", "Push bar eyes",
                "Brake union tabs", "Brake tee tab",
                # the realism round
                "Dash cowl", "Display mount", "Pump bracket",
                "Paddles (CFRP)",
                "Paddle brackets",
                # the HV round (fs_hv)
                "TS junction box", "TSAL red detection board", "TS duct",
                "Ground stud tabs", "TSMP cover")


# `Systems (car)`'s sub-assemblies (fs_systems.GROUPS) and the mass
# budget's row each is weighed in; their fasteners are their system's
SYSTEM_FOLDERS = {
    "TS bay and inverters": "inverters",
    "LV system": "LV and shutdown",
    "Shutdown circuit and lights": "LV and shutdown",
    "Cooling": "cooling",
    "Dash and driver controls": "dash and controls",
    "Harness": "harness",
    "Driver safety, IA and jacking": "safety (IA, AIP, harness, jacking)",
    "Brake lines": "brake lines",
}


def systems_group(part):
    for g_, pre in SYSTEMS_GROUPS:
        if part.startswith(pre):
            return g_
    return "fasteners" if part.startswith(("ISO ", "ASME ")) else "other"


BOUGHT = ("motor_", "bearings_", "caliper_", "rim", "tire", "ISO ", "ASME ",
          "damper_", "Master cylinder", "Brake reservoir", "Balance bar",
          "Segment 2",
          "TSAC AIR (TE", "TSAC main fuse", "TSAC precharge", "TSAC IMD",
          "TSAC fan", "TSAC HV connector", "TSAC LV connector",
          "TSAC voltage indicator", "TSAC maintenance plug",
          "Steering wheel")


def is_bought(part, system=None):
    if part.startswith(BOUGHT):
        return True
    if system and system.startswith("systems"):
        return not (part.startswith(SYSTEMS_MADE) or "weld-on" in part)
    return False


# what the model does not have, as an allowance (generator ESTIMATES, not
# measured and not from datasheets): the receipt reports the measured car
# and, separately, the car with these
NOT_MODELLED_KG = {
    # the systems round modelled what was here as allowances: inverters 7,
    # cooling 6, HV and LV wiring 6, LV battery, VCU, dash, sensors 3 kg
    # (fs_systems: the `Systems (car)` assembly, the systems rows of the
    # mass budget)
    # was "bodywork, undertray, floor panel": 8.0; the undertray, nose,
    # sidepods, the body panels, the floor closeout and the panels' tabs
    # and fasteners are all modelled now (fs_bodywork)
    # the suspension's tabs, bolts, nuts, rod ends and bearings are
    # modelled, and since the mounting round every other fastener and tab
    # (fs_car_mount); round 4 modelled the brake lines with their fluid
    # (fs_brakes), the belts, the IA and its AIP (fs_safety). What is left:
    # the TSAC's internal HV leads and busbars and the AMS's harness, which
    # round 3's two envelopes carried as 1.1 kg of estimate and the split
    # parts (one per purchase, fs_accumulator.electrical_items) do not
    "TSAC internal HV leads, busbars and AMS harness": 0.7,
}
