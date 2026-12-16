# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""What the car's sub-stages share (stage_car_*.py, build.py's car chain).

Each sub-stage is a script stage of build.py's pipeline: it opens the
project the one before it saved, adds its part of the car or reads it, and
its receipt carries what the next one needs. Kept small on purpose: every
module a sub-stage imports is one whose edit reruns it.
"""
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
for _p in (HERE, os.path.join(ROOT, "python")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import fs_spec as S               # noqa: E402
from lobole import stages          # noqa: E402

WITH_DRIVER = "Car with driver"


def context(name):
    """The running stage, or a refusal naming how to run it."""
    st = stages.current()
    if st is None:
        raise SystemExit(
            f"{name} is a stage of generators/fs_ev/build.py; run it with "
            f"`build.py --port <port> --only {name}`")
    return st


def client(st):
    return st.app._remote


def ok(r, what):
    failed = r.get("regen", {}).get("failed", []) if isinstance(r, dict) \
        else []
    if (isinstance(r, dict) and r.get("error")) or failed:
        raise SystemExit(f"{what}: {failed or r}")
    return r


def open_saved(st, stage):
    """Open the project `stage` saved (its `after` edge covers it)."""
    path = st.saved(stage)
    if not os.path.exists(path):
        raise SystemExit(f"{stage} has not saved {path}: run it first")
    ok(client(st).call("open_project", path=str(path)), f"open {path}")


def check_corner(d):
    """What the car's stages take from the corner stage's project, checked
    as car_parts opens it, before ~5 min of building on it: both
    suspensions, and on each the four motor end caps the systems' parts
    are fastened to (car_assemble's place_on_motors). A project missing
    one (an old corner, or one damaged) is refused here, naming what is
    missing, not after car_parts by a KeyError in car_assemble."""
    lp = d.call("list_parts")
    parts = {p["name"] for p in lp["parts"]}
    active = next((p["name"] for p in lp["parts"]
                   if p.get("id") == lp.get("active_id")), None)
    missing = [a for a in ("susp_front", "susp_rear") if a not in parts]
    for ax in ("front", "rear"):
        asm = f"susp_{ax}"
        if asm not in parts:
            continue
        d.call("set_active_part", part=asm)
        have = {o["name"] for o in d.call("list_occurrences")["occurrences"]}
        missing += [f"{asm}/{n}" for n in
                    (f"motor end cap {ax[0].upper()}{h}" for h in "LR")
                    if n not in have]
    if active is not None:
        d.call("set_active_part", part=active)
    if missing:
        raise SystemExit(
            "the corner stage's project lacks what the car's stages take "
            f"from it: {', '.join(missing)}; rerun the corner stage "
            "(build.py --port P --from corner)")


def project_hash(d):
    """The open project's input hash (every document and variable): what a
    sub-stage computed its numbers from, which `car_rules` holds car.lob
    to before it reports them there."""
    return d.call("input_hashes")["project"]


def data_of(stage):
    """A sub-stage's receipt data; only for a stage this one runs after,
    so the pipeline reruns it when that stage's output moves."""
    rec = S.read_stage_data(stage)
    if not rec:
        raise SystemExit(f"{stage}.json has no data: run {stage} first")
    return rec


def finish(st, data):
    """The receipt's data as plain JSON (numpy scalars and tuples out)."""
    st.data.update(S.plain_json(data))
    json.dumps(st.data)


def doc_id(d, name):
    return next(p["id"] for p in d.call("list_parts")["parts"]
                if p["name"] == name)


def occurrence_ids(d, asm):
    """{name: id} of an assembly's top occurrences."""
    d.call("set_active_part", part=asm)
    return {o["name"]: o["id"]
            for o in d.call("list_occurrences")["occurrences"]}
