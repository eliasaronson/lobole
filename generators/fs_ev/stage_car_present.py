# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The car's renders and its film.

    tools/nix-run 'python3 generators/fs_ev/build.py --port <port> --only car_present'

Opens car_joints' project (cache/car_joints.lob) and renders the car with
its driver from three sides and in section through the cockpit (path traced, quick where the
build has no ray tracing), and films the front suspension steering lock to
lock. Each is memoized on the documents' input hashes and on the views it
asks for, so an unchanged car with unchanged views renders nothing;
`build.py --recompute --only car_present` renders again. Saves nothing.
"""
import json
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import car_stage as CS            # noqa: E402
import fs_spec as S               # noqa: E402

ROOT = CS.ROOT
WITH_DRIVER = CS.WITH_DRIVER

TARGET = [770.0, 0.0, 350.0]
VIEWS = {
    "car_34_front": {"eye": [-2600.0, 2300.0, 1500.0]},
    "car_side": {"eye": [770.0, 4800.0, 450.0]},
    "car_top": {"eye": [770.0, 0.0, 5200.0], "up": [-1.0, 0.0, 0.0]},
}
# a section through the cockpit: the centre plane, the right half kept; the
# kept half is y <= 0 (the plane's normal is +y): look at the cut face
# from +y
SECTION = {"eye": [600.0, 4200.0, 600.0], "target": [600.0, 0.0, 450.0]}
STILL = {"width": 1600, "height": 1000, "fit": True, "samples": 128}
FILM = {"eye": [-1500.0, 1250.0, 1000.0], "target": [0.0, 0.0, 200.0],
        "width": 1280, "height": 720, "samples": 97}


def _rel(path):
    return (os.path.relpath(path, ROOT)
            if os.path.abspath(path).startswith(ROOT + os.sep) else path)


def renders(d, data, out_dir, st, cg):
    renders_dir = os.path.join(out_dir, "renders")
    os.makedirs(renders_dir, exist_ok=True)

    def still(path, mode):
        rargs = {"path": path, "width": STILL["width"],
                 "height": STILL["height"], "fit": STILL["fit"],
                 "mode": mode}
        if mode == "path":
            rargs["samples"] = STILL["samples"]
        return rargs

    def compute():
        d.call("set_active_part", part=WITH_DRIVER)
        out = {"files": {}}
        mode = "path"
        for name, v in VIEWS.items():
            d.call("set_camera", eye=v["eye"], target=TARGET,
                   up=v.get("up", [0.0, 0.0, 1.0]))
            path = os.path.join(renders_dir, name + ".png")
            t = time.time()
            rargs = still(path, mode)
            with S.probe_muted(d):
                try:
                    r = d.request("render_still", rargs, timeout=900)
                except Exception as exc:  # noqa: BLE001
                    r = {"ok": False, "error": str(exc)}
            if not r.get("ok", True) and mode == "path":
                out["path_refused"] = r
                mode = "quick"
                rargs = still(path, "quick")
                r = d.request("render_still", rargs, timeout=900)
            out["files"][name] = {"png": _rel(path), "mode": rargs["mode"],
                                  "s": round(time.time() - t, 1)}
        d.call("set_section", base_plane="xz", offset=0.0, enabled=True)
        d.call("set_camera", eye=SECTION["eye"], target=SECTION["target"],
               up=[0.0, 0.0, 1.0])
        path = os.path.join(renders_dir, "car_section_cockpit.png")
        t = time.time()
        d.request("render_still", still(path, mode), timeout=900)
        out["files"]["car_section_cockpit"] = {
            "png": _rel(path), "mode": mode, "s": round(time.time() - t, 1),
            "section": "xz plane, y = 0"}
        d.call("set_section", enabled=False)
        out["cog_mm"] = cg
        with open(os.path.join(renders_dir, "renders.json"), "w") as fh:
            json.dump(out, fh, indent=1)
        return out

    docs = [CS.doc_id(d, WITH_DRIVER)]
    data["renders"] = st.memo("renders", {
        "docs": st.hashes(documents=docs), "views": VIEWS, "target": TARGET,
        "section": SECTION, "still": STILL, "cog_mm": cg}, compute)


def film(d, data, out_dir, st):
    """The front suspension steering at static ride height, its corners
    fastened to it (the suspension's own study, in its own assembly)."""
    renders_dir = os.path.join(out_dir, "renders")
    os.makedirs(renders_dir, exist_ok=True)
    d.call("set_active_part", part="susp_front")
    studies = {s["name"]: s for s in
               d.call("list_motion_studies")["studies"]}
    src = studies["front steer_static"]
    # the suspension's own study has 25 samples (one second of film); the
    # film's copy has four times as many, the same mate, range and pose
    name = "car film: steer lock to lock"
    if name in studies:
        sid = studies[name]["id"]
    else:
        sid = CS.ok(d.call("add_motion_study", name=name,
                           driver=src["driver_mate"], dof=src["driver_dof"],
                           **{"from": src["from"], "to": src["to"]},
                           samples=FILM["samples"],
                           configuration=src["configuration"]),
                    "film study")["id"]

    def compute():
        path = os.path.join(renders_dir, "front_steer.mp4")
        d.call("set_camera", eye=FILM["eye"], target=FILM["target"],
               up=[0.0, 0.0, 1.0])
        t = time.time()
        fmt = "mp4" if d.call("ping").get("features", {}).get("ffmpeg") \
            else "png"
        if fmt == "png":
            path = os.path.join(renders_dir, "front_steer_frames")
        r = d.request("export_motion_video", {
            "study": sid, "path": path, "format": fmt,
            "width": FILM["width"], "height": FILM["height"]}, timeout=900)
        return {"file": _rel(path),
                "format": fmt,
                "study": "front steer_static's range, 97 samples (susp_front)",
                "answer": {k: v for k, v in r.items() if k != "frames"},
                "s": round(time.time() - t, 1),
                "why_not_the_car": "a motion study drives a mate of its "
                "own assembly; the steering lives in susp_front"}

    sf_id = CS.doc_id(d, "susp_front")
    h = st.hashes(motion_studies=[{"document": sf_id, "study": sid}])
    data["film"] = st.memo("film", {"study": h, "film": FILM}, compute)


def main():
    st = CS.context("car_present")
    d = CS.client(st)
    cg = CS.data_of("car_mass")["mass"]["with_driver"]["cog_mm"]
    data = {}
    with st.step("open the car"):
        CS.open_saved(st, "car_joints")
    with st.step("renders"):
        renders(d, data, str(st.out), st, cg)
    with st.step("film"):
        film(d, data, str(st.out), st)
    CS.finish(st, data)


if __name__ == "__main__":
    main()
