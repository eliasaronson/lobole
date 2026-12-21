#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The CI-sized random-design run (docs/modeling/README.md#random-designs).

A fixed list of seeds that must stay clean, each in an instance of its own:
every step built (or failed as a
fillet, chamfer, shell, draft or hole may, with a message, and was undone),
every check held -- volume the right way, valid bodies, the incremental part
equal to a rebuild from nothing, undo and redo, a save and reopen -- and three
Boolean identities each. Any failure class fails, and so does `generator`
(the generator asked for something the RPC refused).

The list is only meaningful against one generator version: a change to the
generator changes what each seed builds, so the list is chosen again with it
(tools/fuzz.py run, from the clean seeds of its report). The checks
themselves are shown to catch what they claim first, by
tools/fuzz_design.py's self-test.

An older OpenCASCADE gets some of them wrong itself, and KERNEL names those
seeds by the version `ping` reports: each must still fail, and as the class
written there, so the other seeds stay a full check on that kernel and a
kernel that starts getting one right says so.

Usage: fuzz_seeds_smoke.py <path-to-designer-binary>
"""
import json
import os
import re
import sys
import time
from concurrent.futures import ProcessPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "tools"))
sys.path.insert(0, HERE)
import fuzz_design as fd  # noqa: E402
from smoke_app import launch  # noqa: E402

GENERATOR = 1
# Chosen from a clean run of seeds 0-399 on generator 1, sized to ~30 s.
# Kept as 0..39 because tools/action_matrix.py keys its fuzz/0..fuzz/39
# baseline rows on SEEDS.
SEEDS = list(range(40))

# Seeds that fail a metamorphic check, by the first class each fails, for a
# bug in docs/known-bugs.md (self: a body united with, cut by or intersected
# with itself). They still run the base checks and boolean identities here,
# and skip the seven metamorphic end checks until that bug is fixed. A seed
# answers the same way on every run (DETERMINISM_SEED below holds one to it): a
# seed that seems to pass in one run and fail in the next is a run that did
# not reach it (tools/fuzz.py's report names those as not run).
OPEN_METAMORPHIC = {
}

# Seeds whose metamorphic checks finish in time only on a kernel carrying a
# patch (nix/patches/): elsewhere -- CI's stock Ubuntu jobs, apt's OCC --
# they run as OPEN_METAMORPHIC's do. 3 united with itself moved 1e-6 mm
# spends a minute walking a hyperbola in BRepLib::FindValidRange unpatched.
NEEDS_PATCH = {
    3: "occt-findvalidrange-branch-step",
}

# OpenCASCADE version prefix -> {seed: the class that kernel fails it as}.
# 7.6.3 (Ubuntu 24.04's apt): a cylinder and a sphere both standing on the
# XY plane, the sphere touching the cylinder's floor at one point, intersect
# to nothing or to the whole sphere -- so the identity fails. 7.9 answers
# every one of them.
KERNEL = {
    # 34 left the list when edge names took geometric numbers: a fillet or
    # chamfer in it now stops at a limit before the design reaches the
    # sphere, so 7.6 answers it clean, as 7.9 does. With format v216-v217's
    # edge naming 14 and 15, which had left with it, fail again, and 9 (a
    # sphere cut leaving a face BRepCheck rejected) and 33 answer clean.
    "7.6.": {13: "identity", 14: "identity", 15: "identity", 20: "identity",
             29: "identity"},
}


# One seed run twice with every metamorphic check, each in a fresh instance:
# every answer the app gave must be the same, bit for bit, less what names
# the instance (its session, its scratch paths, the temp files the checks
# export to, a document's instance number). A seed builds what its seed
# says and nothing else; 39 united with itself moved 1e-6 mm takes the
# boolean's fuzzy retry (src/core/BodyMode.cpp).
DETERMINISM_SEED = 39
JOBS = 4  # seeds at once, each in an instance of its own; PROCESSORS in ctest
_INSTANCE_KEYS = {"session", "instance", "autosave_path"}
_INSTANCE_TEXT = [(re.compile(r"lobole-fuzz-[A-Za-z0-9_-]+"), "<temp>"),
                  (re.compile(r"import-[0-9a-f]{16}"), "<stored>")]


class Recorder:
    """The client, keeping every answer (an exception's text) in order."""

    def __init__(self, d, tmp):
        self.d = d
        self.tmp = tmp
        self.scratch_path = d.scratch_path
        self.answers = []

    def request(self, method, params=None):
        try:
            answer = self.d.request(method, params or {})
        except Exception as e:  # noqa: BLE001 -- recorded, then re-raised
            self.answers.append((method, params, f"raised: {e}"))
            raise
        self.answers.append((method, params, answer))
        return answer

    def normalised(self):
        def strip(x):
            if isinstance(x, dict):
                return {k: strip(v) for k, v in x.items()
                        if k not in _INSTANCE_KEYS}
            if isinstance(x, list):
                return [strip(v) for v in x]
            return x
        text = json.dumps(self.answers, default=str).replace(self.tmp, "<tmp>")
        for pattern, with_ in _INSTANCE_TEXT:
            text = pattern.sub(with_, text)
        return [strip(a) for a in json.loads(text)]


def first_difference(x, y, path=""):
    """The JSON path of the first place `x` and `y` differ, and both values
    there."""
    if isinstance(x, dict) and isinstance(y, dict):
        for k in sorted(set(x) | set(y)):
            if x.get(k, "<absent>") != y.get(k, "<absent>"):
                return first_difference(x.get(k, "<absent>"),
                                        y.get(k, "<absent>"), f"{path}/{k}")
    if isinstance(x, list) and isinstance(y, list) and len(x) == len(y):
        for i, (a, b) in enumerate(zip(x, y)):
            if a != b:
                return first_difference(a, b, f"{path}/{i}")
    return f"{path or '/'}: {json.dumps(x)[:200]} vs {json.dumps(y)[:200]}"


def same_answers_twice(binary, seed):
    """'' if two fresh runs of `seed` answered alike, else what differed."""
    runs = []
    for _ in range(2):
        with launch(binary) as app:
            d = app.client
            d.scratch_path = os.path.join(app.tmp, "fuzz.lob")
            rec = Recorder(d, app.tmp)
            outcome, _design = fd.generate_and_run(rec, seed, metamorphic=True)
            runs.append((outcome["class"], rec.normalised()))
    (cls_a, a), (cls_b, b) = runs
    for i, (x, y) in enumerate(zip(a, b)):
        if x != y:
            return (f"seed {seed} answered call {i} ({x[0]} "
                    f"{json.dumps(x[1])[:200]}) differently in two fresh "
                    f"instances, first at {first_difference(x[2], y[2])}")
    if len(a) != len(b) or cls_a != cls_b:
        return (f"seed {seed}: {len(a)} calls ending {cls_a}, then {len(b)} "
                f"ending {cls_b}")
    return ""


def kernel_expects(occ):
    for prefix, seeds in KERNEL.items():
        if occ.startswith(prefix):
            return seeds
    return {}


def run_seed(binary, seed):
    """(outcome, design, the class expected, whether the metamorphic checks
    ran, the kernel's version) of one seed. An instance of its own per seed:
    what a seed builds is meant to depend on the seed alone, and a known bug
    (docs/known-bugs.md, a blend face's edge names) lets one seed's run move
    the next one's names."""
    with launch(binary) as app:
        d = app.client
        ping = d.request("ping", {})
        occ = ping.get("occ", "")
        patches = [p.removesuffix(".patch")
                   for p in (ping.get("occ_patches") or "").split(",")]
        d.scratch_path = os.path.join(app.tmp, "fuzz.lob")
        expected = kernel_expects(occ).get(seed, "clean")
        run_meta = (seed not in OPEN_METAMORPHIC) and (expected == "clean") \
            and NEEDS_PATCH.get(seed, "") in patches + [""]
        outcome, design = fd.generate_and_run(d, seed, metamorphic=run_meta)
    return outcome, design, expected, run_meta, occ


def main():
    if fd.GENERATOR_VERSION != GENERATOR:
        print(f"fuzz_seeds_smoke: the seed list was chosen for generator "
              f"{GENERATOR}, and fuzz_design.py is version "
              f"{fd.GENERATOR_VERSION}: choose the list again from a "
              f"tools/fuzz.py run")
        return 1
    if fd.self_test() != 0:
        return 1
    t0 = time.time()
    bad = []
    limits = 0
    meta_ran = 0
    occ = ""
    binary = os.path.abspath(sys.argv[1])
    # Processes: smoke_app launches only from a main thread.
    with ProcessPoolExecutor(JOBS) as pool:
        runs = list(pool.map(run_seed, [binary] * len(SEEDS), SEEDS))
    for seed, (outcome, design, expected, run_meta, occ) in zip(SEEDS, runs):
        meta_ran += run_meta
        limits += len(outcome["limits"])
        if outcome["class"] != expected:
            said = (f"{outcome['class']} at step {outcome['step']}: "
                    f"{outcome['message']}" if outcome["class"] != "clean"
                    else "clean")
            if expected != "clean":
                said += (f" (OpenCASCADE {occ} was expected to fail it as "
                         f"{expected}: if it now answers, drop the seed "
                         f"from KERNEL)")
            flag = " --metamorphic" if run_meta else ""
            bad.append(f"seed {seed}: {said}\n"
                       f"    replay: tools/fuzz.py one {seed} --design{flag}")
    if bad:
        print("fuzz_seeds_smoke: FAILED")
        for b in bad:
            print("  - " + b)
        return 1
    known = len(kernel_expects(occ))
    differed = same_answers_twice(os.path.abspath(sys.argv[1]),
                                  DETERMINISM_SEED)
    if differed:
        print(f"fuzz_seeds_smoke: {differed}")
        return 1
    open_meta = len(OPEN_METAMORPHIC)
    print(f"fuzz_seeds_smoke: {len(SEEDS)} seeds of generator {GENERATOR} "
          f"clean ({meta_ran} with metamorphic, {open_meta} with a known bug, "
          f"{limits} limits undone; seed {DETERMINISM_SEED} answered alike "
          f"in two instances) in {time.time() - t0:.1f} s"
          + (f"; {known} failed as OpenCASCADE {occ} is known to"
             if known else ""))
    return 0


if __name__ == "__main__":
    sys.exit(main())
