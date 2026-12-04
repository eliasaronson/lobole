# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Close-up renders of the suspension's pickups on the frame, one view per
frame tab at each corner, to LOOK at how each tab sits on its tube and
how its bolt and bearing sit in it.

    tools/nix-run 'python3 generators/fs_ev/mount_views.py --port <port>
        [--project scratch/fs_ev/car.lob] [--prefix mounts_after]
        [--only FL_lca_r,RL_dmf]'

Writes scratch/fs_ev/<prefix>_<corner>_<joint>.png. The bodywork, the aero
and the systems are hidden; nothing is saved.
"""
import argparse
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "python"))

OUT = os.path.join(ROOT, "scratch", "fs_ev")
HIDE = ("Bodywork (car)", "Aero (car)", "Systems (car)", "Cockpit (car)",
        "Accumulator")

# where the camera stands from a pickup, per kind of tab (outboard, up,
# along x): the wishbones' and the toe link's from outboard and above, the
# rocker's and the damper's from above
EYE = {"lca_f": (260.0, 200.0, -120.0), "lca_r": (260.0, 200.0, 120.0),
       "uca_f": (260.0, 220.0, -150.0), "uca_r": (260.0, 220.0, 150.0),
       "tri": (260.0, 200.0, 150.0), "dmf": (220.0, 280.0, 120.0),
       "rka": (160.0, 300.0, -150.0), "arbc": (200.0, 260.0, -150.0)}
# where the frame stands between that eye and the tab: from inboard
EYE_AT = {("front", "lca_r"): (-70.0, 90.0, -90.0),
          ("rear", "lca_f"): (-90.0, 110.0, 90.0)}


def views(d):
    """One view per frame tab: (eye, target), from the joints themselves
    (fs_suspension.resolve_joints), so a moved pickup keeps its view."""
    sys.path.insert(0, HERE)
    import fs_suspension as FS
    out = {}
    for axle in ("front", "rear"):
        J = FS.resolve_joints(d, axle, FS.corner_geometry(axle))
        for (key, s), j in sorted(J.items()):
            if j["a"] != "tab" or key not in EYE:
                continue
            c = [float(v) for v in j["c"]]
            o, up, dx = EYE_AT.get((axle, key), EYE[key])
            sy = 1.0 if s == "L" else -1.0
            eye = (c[0] + dx, c[1] + sy * o, c[2] + up)
            out[f"{axle[0].upper()}{s}_{key}"] = (eye, tuple(c))
    return out


def sheet(d, prefix):
    """Each left tab alone (its axle's assembly in the car, everything
    else hidden), from along its bolt both ways: the ears' outlines on one
    sheet, to look for a hook, a bite or a fleck."""
    import numpy as np
    from PIL import Image, ImageDraw
    sys.path.insert(0, HERE)
    import fs_suspension as FS
    tiles = []
    d.call("set_active_part", part="Car")
    top = {o["name"]: o["id"] for o in
           d.call("list_occurrences")["occurrences"]}
    for axle in ("front", "rear"):
        J = FS.resolve_joints(d, axle, FS.corner_geometry(axle))
        d.call("set_active_part", part="Car")
        for nm, oid in top.items():
            d.call("set_occurrence_visible", id=oid,
                   visible=nm == f"susp_{axle}")
        d.call("set_active_part", part=f"susp_{axle}")
        occ = d.call("list_occurrences")["occurrences"]
        for (key, s), j in sorted(J.items()):
            if j["a"] != "tab" or s != "L":
                continue
            pn = f"tab_{key}_{axle[0].upper()}L"
            d.call("set_active_part", part=f"susp_{axle}")
            for o in occ:
                d.call("set_occurrence_visible", id=o["id"],
                       visible=o["name"] == pn)
            c, ax = np.asarray(j["c"]), np.asarray(j["axis"])
            for k, dv in enumerate((ax, -ax)):
                d.call("set_active_part", part="Car")
                d.call("set_camera", eye=[float(v) for v in c + dv * 150],
                       target=[float(v) for v in c],
                       up=[0, 0, 1.0] if abs(ax[2]) < 0.9 else [1.0, 0, 0])
                p = os.path.join(OUT, f"{prefix}_ear_{pn}_{k}.png")
                d.request("render_still", {"path": p, "width": 500,
                                           "height": 400, "fit": False,
                                           "mode": "quick"}, timeout=300)
                tiles.append((f"{pn} {'+-'[k]}", p))
        d.call("set_active_part", part=f"susp_{axle}")
        for o in occ:
            d.call("set_occurrence_visible", id=o["id"], visible=True)
    d.call("set_active_part", part="Car")
    for oid in top.values():
        d.call("set_occurrence_visible", id=oid, visible=True)
    W, Hh, n = 500, 400, 4
    out = Image.new("RGB", (W * n, Hh * ((len(tiles) + n - 1) // n)))
    for i, (lab, p) in enumerate(tiles):
        im = Image.open(p).convert("RGB")
        ImageDraw.Draw(im).text((8, 8), lab, fill=(255, 255, 0))
        out.paste(im, ((i % n) * W, (i // n) * Hh))
        os.remove(p)
    path = os.path.join(OUT, f"{prefix}_ears_sheet.png")
    out.save(path)
    print(path)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, required=True)
    ap.add_argument("--project", default="scratch/fs_ev/car.lob")
    ap.add_argument("--prefix", default="mounts")
    ap.add_argument("--only", default="")
    ap.add_argument("--no-open", action="store_true")
    ap.add_argument("--sheet", action="store_true",
                    help="instead: every left tab alone, from along its "
                         "bolt both ways, on one contact sheet "
                         "(<prefix>_ears_sheet.png): every ear's outline")
    ap.add_argument("--asm", default="Car",
                    help="the assembly to look at (susp_front in the "
                         "suspension's own project)")
    a = ap.parse_args()
    from lobole import Client
    d = Client(a.port, timeout=900)
    if not a.no_open:
        d.request("open_project", {"path": a.project}, timeout=900)
    if a.sheet:
        return sheet(d, a.prefix)
    d.call("set_active_part", part=a.asm)
    occ = {o["name"]: o["id"] for o in
           d.call("list_occurrences")["occurrences"]}
    only = [v for v in a.only.split(",") if v]
    for nm, oid in occ.items():
        d.call("set_occurrence_visible", id=oid, visible=nm not in HIDE)
    for name, (eye, tgt) in views(d).items():
        if only and name not in only:
            continue
        d.call("set_camera", eye=list(eye), target=list(tgt),
               up=[0.0, 0.0, 1.0])
        path = os.path.join(OUT, f"{a.prefix}_{name}.png")
        d.request("render_still", {"path": path, "width": 1200,
                                   "height": 900, "fit": False,
                                   "mode": "quick", "supersample": 2},
                  timeout=900)
        print(name, path)
    for oid in occ.values():
        d.call("set_occurrence_visible", id=oid, visible=True)


if __name__ == "__main__":
    main()
