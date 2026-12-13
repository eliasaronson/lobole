#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The geometry record in each tool that keeps one
(docs/inspect/README.md#the-record-of-real-parts): two planted bodies go
through the kernel case runner, the fuzzer's end checks, the STEP bake-off
and the action matrix, and each tool's own result row must carry what
`check_geometry {deep: true}` finds on them.

- `loose`: a 10 x 10 x 1 box whose corner vertex was given a tolerance of
  1.5 mm in its BREP, past the face 1 mm above it, which it does not bound:
  a `loose` entry, `max_tolerance_mm` 1.5.
- `coil`: a 5 mm circle swept along a spline through the points of a helix
  of pitch 3, its turns running through each other (a `Pipe` refuses that
  path, and a `Sweep` along the helix itself; along a spline the sweep does
  not ask). Every face and edge is well formed, so the plain check passes
  it; the deep check must not.

The kernel cases and the matrix take the deep check only with `--deep`:
the loose plate goes through them without it (its record read off the
plain check they make anyway), the coil with it.

    geometry_record_smoke.py <designer-binary>
"""
import json
import math
import os
import shutil
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
TOOLS = os.path.join(ROOT, "tools")
for p in (HERE, TOOLS, os.path.join(ROOT, "python")):
    if p not in sys.path:
        sys.path.insert(0, p)

from smoke_app import launch  # noqa: E402

PROBLEMS = []


def expect(ok, what):
    if not ok:
        PROBLEMS.append(what)
        print("FAIL: " + what)


def plant(binary, out):
    """loose.brep and coil.brep in `out`, made by an instance."""
    with launch(binary) as app:
        d = app.client
        d.call("new_project")
        d.call("add_feature", feature={
            "type": "Box", "name": "Plate", "width": 10, "depth": 10,
            "height": 1, "on": "Top"})
        clean = os.path.join(out, "plate.brep")
        d.call("export_brep", body=0, path=clean)
        with open(clean) as f:
            text = f.read()
        # The first vertex's tolerance, as BRepTools writes it: "Ve", then
        # the tolerance, then the point.
        mark = "Ve\n1e-07\n"
        if mark not in text:
            raise SystemExit("the BREP writer's vertex block is not "
                             f"{mark!r}; the plant needs another edit")
        with open(os.path.join(out, "loose.brep"), "w") as f:
            f.write(text.replace(mark, "Ve\n1.5\n", 1))
        os.remove(clean)
        d.call("new_project")
        # A Pipe refuses a helix tighter than the tube, and so does a Sweep
        # along the helix; along a spline through its points the Sweep does
        # not ask. The path starts at (11, 0, 0), heading (0, 2 pi 11, 3):
        # the ring stands square to it there.
        points = [[11 * math.cos(a), 11 * math.sin(a), 3 * a / (2 * math.pi)]
                  for a in (2 * math.pi * k / 24 for k in range(37))]
        helix = d.call("add_feature", feature={
            "type": "Curve3D", "name": "Helix", "kind": "fit_spline",
            "points": points})
        t = (0.0, 2 * math.pi * 11, 3.0)
        n = math.sqrt(sum(x * x for x in t))
        ring = d.call("add_feature", feature={
            "type": "Sketch", "name": "Ring",
            "plane": {"origin": [11, 0, 0], "normal": [x / n for x in t],
                      "uAxis": [1, 0, 0]},
            "entities": [{"type": "circle", "id": 1, "center": [0, 0],
                          "radius": 2.5}]})
        d.call("add_feature", feature={
            "type": "Sweep", "name": "Coil", "profile_id": ring["id"],
            "path_id": helix["id"]})
        g = d.call("check_geometry")
        expect(g["valid"], f"the coil passes the plain check: {g['bodies']}")
        d.call("export_brep", body=0, path=os.path.join(out, "coil.brep"))


def body_of(rec):
    bodies = [b for b in (rec or {}).get("bodies", []) if not b.get("mesh")]
    return bodies[0] if bodies else {}


def check(tool, which, rec, deep=True):
    """`rec` is the record `tool` kept of planted body `which`; `deep`
    whether it took the deep check (the coil needs it)."""
    if not rec or "bodies" not in rec:
        expect(False, f"{tool}: no geometry record for {which}: {rec}")
        return
    b = body_of(rec)
    if not deep:
        expect("deep" not in b and not rec.get("deep"),
               f"{tool}: without --deep the record takes no deep check: "
               f"{rec}")
    deep = b.get("deep") or {}
    if which == "loose":
        loose = b.get("loose") or []
        expect(abs(b.get("max_tolerance_mm", 0.0) - 1.5) < 1e-9,
               f"{tool}: the loose plate's max tolerance is 1.5 mm: {b}")
        expect(any(e.get("kind") == "vertex" and
                   abs(e.get("tolerance_mm", 0) - 1.5) < 1e-9 and
                   "which it does not bound" in e.get("reason", "")
                   for e in loose),
               f"{tool}: the loose plate's vertex is a loose entry: {b}")
    else:
        expect(deep.get("checked") and
               "self-intersecting shape" in (deep.get("reasons") or []),
               f"{tool}: the coil fails the deep check: {b}")
        expect(not b.get("loose"), f"{tool}: the coil has no loose entry: "
               f"{b}")


def bakeoff(binary, plants, work):
    out = os.path.join(work, "bakeoff.json")
    subprocess.run([sys.executable, os.path.join(TOOLS, "step-bakeoff.py"),
                    "run", binary, "--dir", plants, "--json", out],
                   check=True)
    with open(out) as f:
        rows = json.load(f)
    for which in ("loose", "coil"):
        row = next((r for r in rows
                    if os.path.basename(r["file"]) == which + ".brep"), None)
        check("step-bakeoff", which, (row or {}).get("geometry"))


def kernel_cases(binary, plants, work):
    import kernel_cases as kc
    corpus = os.path.join(work, "corpus")
    for which in ("loose", "coil"):
        case = os.path.join(corpus, "planted", which)
        os.makedirs(case)
        shutil.copy(os.path.join(plants, which + ".brep"), case)
        with open(os.path.join(case, "recipe.json"), "w") as f:
            json.dump({"commands": [{"command": "file.insert_step", "params": {
                "path": f"$CASE/{which}.brep"}}]}, f)
        with open(os.path.join(case, "expected.json"), "w") as f:
            json.dump({"what": f"the planted {which} body",
                       "source": "invariants", "method": "planted",
                       "body_count": 1}, f)
    kc.CORPUS = corpus
    inst = kc.Instance(binary)
    try:
        # The loose plate without --deep (the watch comes with the plain
        # check), the self-crossing coil with it.
        for which in ("loose", "coil"):
            kc.DEEP = which == "coil"
            inst.deadline = kc.time.time() + 120
            got = kc.run_case(inst.d, f"planted/{which}", inst.scratch)
            row = got.to_json()
            expect(row["status"] == "pass",
                   f"kernel_cases: the planted {which} case passes (the "
                   f"record moves no outcome): {row['status']} "
                   f"{row['detail']}")
            check("kernel_cases", which, row.get("geometry"), kc.DEEP)
    finally:
        inst.stop()


def fuzz(binary, plants):
    import fuzz_design as fd
    with launch(binary) as app:
        d = app.client
        for which in ("loose", "coil"):
            design = [{"k": 0, "op": "planted", "expect": "new_body",
                       "deps": [], "calls": [{
                           "method": "add_feature", "params": {"feature": {
                               "type": "Import", "name": "Planted",
                               "id": fd.fid(0),
                               "path": os.path.join(plants, which + ".brep"),
                               "keep_origin": True}}}]}]
            outcome = fd.run_design(d, design)
            expect(outcome["class"] == "clean",
                   f"fuzz: the planted {which} design is clean: {outcome}")
            check("fuzz", which, outcome.get("geometry"))


def action_matrix(binary, plants, work):
    import action_matrix as am
    out = os.path.join(work, "matrix")
    os.makedirs(out)
    w = am.Worker(binary, out, 1, {"body.split"})
    try:
        w.inst = am.Instance(binary)
        for which in ("loose", "coil"):
            am.DEEP = which == "coil"
            w.inst.call("new_project")
            w.inst.call("import_step", path=os.path.join(
                plants, which + ".brep"), keep_origin=True)
            meta = {"units": {}}
            rows = w.run_unit(None, None, f"planted/{which}", meta)
            check("action_matrix (the unit as built)", which,
                  meta["units"][f"planted/{which}"].get("geometry"),
                  am.DEEP)
            split = [r for r in rows if r["action"] == "body.split"]
            expect(split and all("geometry" in r for r in split
                                 if r["outcome"] in ("pass", "fail")),
                   f"action_matrix: the split of the {which} body carries "
                   f"a record: {[(r['outcome'], r['class']) for r in rows]}")
            if which == "loose":
                built = [r for r in split if r["outcome"] == "pass"]
                expect(built and len(built[0]["geometry"]["bodies"]) == 2,
                       "action_matrix: the split's record holds its two "
                       f"pieces: {split}")
                if built:
                    check("action_matrix (the split, read off its check)",
                          which, {"bodies": [
                              b for b in built[0]["geometry"]["bodies"]
                              if b.get("loose")][:1] or [{}]}, False)
    finally:
        w.close()


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    binary = os.path.abspath(sys.argv[1])
    work = tempfile.mkdtemp(prefix="geometry_record_smoke_")
    try:
        plants = os.path.join(work, "plants")
        os.makedirs(plants)
        plant(binary, plants)
        bakeoff(binary, plants, work)
        kernel_cases(binary, plants, work)
        fuzz(binary, plants)
        action_matrix(binary, plants, work)
    finally:
        shutil.rmtree(work, ignore_errors=True)
    if PROBLEMS:
        print(f"geometry_record_smoke: {len(PROBLEMS)} problem(s)")
        return 1
    print("geometry_record_smoke: the planted loose vertex and the "
          "self-crossing coil show in the record of the kernel cases, the "
          "fuzzer, the bake-off and the action matrix")
    return 0


if __name__ == "__main__":
    sys.exit(main())
