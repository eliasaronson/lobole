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
