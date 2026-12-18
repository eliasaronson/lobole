# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The bottom tab bar's folders: every tab a stage made, filed by the
subsystem a person looks for it under (`create_folder`, `move_to_folder`),
so a project of three hundred tabs opens on a dozen folders and its main
assemblies.

Each stage calls `file_tabs(d)` before it saves. The rules are by name,
first match wins; a tab no rule names goes in UNFILED and is returned, so
a new part shows up in the stage's receipt rather than in a wrong
folder. The app's own `Standard parts` folder (the fasteners and
bearings it makes) is left as it is.
"""
import re

# the main entry points: left at the top level in whichever project has them
TOP = ("Car", "Car with driver", "Frame", "susp_front", "susp_rear",
       "Frame (car)", "Accumulator", "Cockpit (car)", "Aero (car)",
       "Bodywork (car)", "Systems (car)", "Cockpit", "Aero")
UNFILED = "Unfiled"
KEEP = ("Standard parts",)      # the app's folders: never re-filed

# (folder, pattern on the tab's name), first match wins
RULES = [
    ("Skeleton", r"^Skeleton"),
    ("Frame", r"^chassis_|^Frame tabs|^Frame joint"),
    ("Suspension tabs", r"^tab_"),
    ("Wishbones and links", r"^(lca|uca|tierod|pushrod|droplink)_"),
    ("Rockers, dampers, ARB", r"^(rocker|damper_body|damper_shaft|"
     r"damper_spring|arb)_"),
    ("Wheels", r"^(wheelcentre|rim|tire)$"),
    ("Uprights, hubs, motors", r"^(upright|upright_mach|hub|bearings|"
     r"motor)_|^Motor end cap|^Planetary|^planet|^sun_|^ring_"),
    ("Brakes", r"^(disc|caliper)_|^Brake pedal|^Master cylinder|"
     r"^Brake reservoir|^Balance bar|^Pedal box|^Brake (union|tee|line|"
     r"hose)|^Brake pressure"),
    ("Steering", r"^rack_|^Steering|^Rack mount"),
    ("Accumulator cells", r"^Segment"),
    ("Accumulator", r"^TSAC"),
    ("Cockpit, safety, jacking", r"^Seat$|^Firewall|^Head restraint|"
     r"^Driver|^Harness (eye|shoulder)|^Impact attenuator|^AIP|^Push bar|"
     r"^Rear jacking bar$"),
    ("Aero", r"^(Front|Rear) wing|^Wing mounts"),
    ("Bodywork", r"^Undertray|^Nose|^Sidepods|^Side panel|^Slant panel|"
     r"^Top panel|^Cockpit surround|^TS cover|^Floor closeout|"
     r"^Bodywork"),
    ("TS bay and inverters", r"^Inverter|^AMK|^TS bay"),
    ("TS junction box (HVD, logger)", r"^TS junction box|^HVD|^Data logger|"
     r"^Discharge|^TSMP resistor|^Cable gland|^TSAL red|"
     r"\(TS junction box\)"),
    ("Cooling", r"^Radiator|^Coolant|^Pump|^Header tank|^Hose clamps|"
     r"^Cold plate|^Motor coolant|^P-clip 16|\(radiator\)"),
    ("LV system", r"^LV (battery|electronics|fuse)|^VCU|^DC-DC|^BSPD|"
     r"^Shutdown circuit board|^Inertia switch|\(LV plate\)"),
    ("Shutdown and lights", r"^Master switch|^Battery isolator|"
     r"^TS measuring|^TSMP cover|^Side shutdown|^Shutdown button|^TSAL|"
     r"^Brake light|"
     r"\(master switch panel\)|^TSMS lockout"),
    ("Markings", r"^Car number|^University name|^Label \(TSAC lid\)|"
     r"^Warning sticker|^Lamp lettering"),
    ("Dash and driver controls", r"^Dash|^Display|indicator \(|"
     r"^Ready-to-drive|^TS on button|^Cockpit shutdown|^Wheel |^Paddle|"
     r"^Accelerator|^APPS|^BSE"),
    ("Harness and cables", r"^HV |^Phase cables|^TS duct|^TSMP lead|"
     r"^LV harness|^Motor lead gland|^P-clip|\(harness clips\)|"
     r"^Harness (P-)?clip|^Ground strap|^LVS ground|^IMD chassis|"
     r"^GND measuring"),
    ("Frame weld-on tabs", r"\(frame weld-on\)|^Firewall stand-offs|"
     r"^Nose brackets|^Undertray tabs"),
]


def folder_of(name, kind):
    """The folder a tab goes in ("" for the top level)."""
    if name in TOP:
        return ""
    if kind == "drawing" or name.endswith("(drawing)") or \
            name.startswith("DWG "):
        return "Drawings"
    for folder, pat in RULES:
        if re.search(pat, name):
            return folder
    if kind == "assembly":
        return "Sub-assemblies"
    return UNFILED


def file_tabs(d):
    """File every tab of the open project (the app's own folders aside):
    {folder: count} and the names no rule filed."""
    parts = d.call("list_parts")["parts"]
    by = {}
    for p in parts:
        if p.get("folder") in KEEP:
            continue
        by.setdefault(folder_of(p["name"], p.get("type")), []).append(
            p["id"])
    for folder, ids in sorted(by.items()):
        if folder:
            d.call("create_folder", folder=folder)
        d.call("move_to_folder", part=ids, folder=folder)
    unfiled = [p["name"] for p in parts
               if p.get("folder") not in KEEP
               and folder_of(p["name"], p.get("type")) == UNFILED]
    return {"folders": {k or "(top level)": len(v) for k, v in by.items()},
            "unfiled": unfiled}
