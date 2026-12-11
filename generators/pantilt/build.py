#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Staged pipeline for the pan/tilt head (lobole.stages).

    python3 generators/pantilt/build.py [--port N] [options]

Stages, in order: base, worms, tilt, yoke, assembly, yoke_topo, cam,
drawings, renders. Each stage runs its standalone build script, reuses
earlier stages whose inputs and watched Python modules have not moved,
adopts study results by input hash, and writes a receipt under
scratch/pantilt/ (<out>/<stage>.json, summary in pantilt.json, log in
pantilt.log ending in `done` or `failed`).
"""
import os
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from lobole.stages import Pipeline  # noqa: E402


def _base_params() -> dict[str, object]:
    return {"pan_bearing": os.environ.get("PANTILT_PAN_BEARING", "")}


def _study_params() -> dict[str, object]:
    return {"samples": int(os.environ.get("PANTILT_SAMPLES", 48))}


p = Pipeline("pantilt", out="scratch/pantilt")
p.stage("base", script="build_base.py", params=_base_params,
        saves="stages/base.lob")
p.stage("worms", script="build_worms.py", after=("base",),
        saves="stages/worms.lob")
p.stage("tilt", script="build_tilt.py", after=("worms",),
        saves="stages/tilt.lob")
p.stage("yoke", script="build_yoke.py", after=("tilt",),
        saves="stages/yoke.lob")
p.stage("assembly", script="build_assembly.py", after=("yoke",),
        params=_study_params, saves="stages/assembly.lob")
p.stage("yoke_topo", script="build_yoke_topo.py", after=("assembly",),
        params=_study_params, saves="stages/yoke_topo.lob")
p.stage("cam", script="cam.py", after=("assembly",),
        saves="stages/cam.lob")
p.stage("drawings", script="build_drawings.py", after=("cam",),
        saves="pantilt.lob")
p.stage("renders", script="build_renders.py", after=("drawings",))


if __name__ == "__main__":
    p.main()
