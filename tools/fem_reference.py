#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The FEM reference cases (docs/simulation/reference-cases.md).

  fem_reference.py check [--self-test]
      no app: every tests/fem_reference/<case>/expected.json is well
      formed (a source, a value, a unit, a tolerance or a minimum and a
      written reason for each quantity), its accepted.json holds a value
      inside the tolerance (or a known failure's) for each solver the case
      runs on, the procedure table in src/core/fem/FemReferenceCases.h
      names exactly the cases that say they verify it, and the committed
      page names every case. Seconds; the headless suite runs it
      (fem_reference_table). --self-test judges accepted runs with one
      quantity moved by twice its drift band, another solver, another ccx
      and a miss, and fails unless each is reported (fem_reference_selftest).

  fem_reference.py run [--binary B] [--case ID ...] [--no-ccx]
                       [--write-page] [--check-page] [--results OUT]
      runs every case (or those named) on one headless instance: in-house,
      and on CalculiX where the case asks for it and the app finds ccx.
      Exits non-zero when a quantity misses its tolerance, when a
      known_failure passes (remove it), when a value moved from its
      accepted one by more than the solver's own noise (DRIFT), or with
      --check-page when the committed page differs from this run's.
      --write-page writes it.

  fem_reference.py bless [--binary B] [--case ID ...]
      runs the cases, prints every quantity that moved, old -> new, and
      writes their accepted.json; with every case, the page too. Refuses
      while a quantity misses its tolerance, a known failure passes, or ccx
      is not found. The commit says why the numbers moved.

  fem_reference.py run --planted ...
      the same with LOBOLE_TEST_PLANT_GAUSS_WEIGHT=1 in the app (one of the
      tet10's four Gauss weights wrong): passes only when the cases that
      say `"planted": "fails"` in their expected.json all FAIL -- the
      check that the rate and the near-incompressible case can see an
      element bug a single answer hides.

A reference is a published value or a closed form, never another solver's
number: CalculiX is reported beside the reference and held to the same
tolerance, a cross-check, not the target.
"""

import argparse
import difflib
import importlib.util
import json
import math
import os
import re
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CASES = os.path.join(ROOT, "tests", "fem_reference")
PAGE = os.path.join(ROOT, "docs", "simulation", "reference-cases.md")
TABLE = os.path.join(ROOT, "src", "core", "fem", "FemReferenceCases.h")

KINDS = ("theory", "benchmark")

# How far a value may stand from its accepted one, relatively, before it is
# drift: what the solver that made it resolves, never what the physics
# allows. A direct factor differs by the order its sums are taken in, 5e-14
# between two runs, but a result keeps its fields in single precision, and a
# value that sits at a rounding boundary moves by a whole unit there (1.2e-7);
# an iterative one by its stopping residual, carried into a stress; ccx
# prints its answer to six or seven digits. A quantity that measures wider states
# its own `drift` (`calculix_drift`) with its reason.
DRIFT_DIRECT, DRIFT_ITERATIVE, DRIFT_CALCULIX = 2.5e-7, 1e-5, 2e-5
# What a run whose answer names no solver used: the modal eigensolver, on a
# direct factor of K - sigma M.
UNNAMED_SOLVER = "modal (direct factor)"


def case_ids():
    return sorted(d for d in os.listdir(CASES)
                  if os.path.isfile(os.path.join(CASES, d, "expected.json")))


def expected(cid):
    with open(os.path.join(CASES, cid, "expected.json")) as f:
        return json.load(f)


def accepted_path(cid):
    return os.path.join(CASES, cid, "accepted.json")


def accepted(cid):
    """The last accepted run of each solver, {} when none was blessed."""
    try:
        with open(accepted_path(cid)) as f:
            return json.load(f)
    except FileNotFoundError:
        return {}


def solvers_of(e):
    """The solvers a case runs on, ccx found."""
    return ([] if e["calculix"] == "only" else ["in_house"]) + (
        ["calculix"] if e["calculix"] else [])


def table():
    """procedure -> [case ids], read from FemReferenceCases.h."""
    src = open(TABLE).read()
    out = {}
    for proc, cases in re.findall(r'\{"([^"]+)",\s*"([^"]*)"\}', src):
        out[proc] = [c.strip() for c in cases.split(",") if c.strip()]
    return out


def check_static():
    errors = []
    tab = table()
    named = {c: p for p, cs in tab.items() for c in cs}
    ids = case_ids()
    for cid in ids:
        e = expected(cid)
        where = "tests/fem_reference/%s/expected.json" % cid
        for key in ("title", "procedure", "model", "quantities"):
            if not e.get(key):
                errors.append("%s: no `%s`" % (where, key))
        if e.get("calculix") not in (True, False, "only"):
            errors.append("%s: `calculix` is true, false or \"only\"" % where)
        if not os.path.isfile(os.path.join(CASES, cid, "case.py")):
            errors.append("%s: no case.py beside it" % where)
        if named.get(cid) != e.get("procedure"):
            errors.append("%s: says it verifies `%s`, and %s lists it under "
                          "`%s`" % (where, e.get("procedure"),
                                    os.path.relpath(TABLE, ROOT),
                                    named.get(cid)))
        for q, spec in e.get("quantities", {}).items():
            w = "%s: %s" % (where, q)
            if spec.get("kind") not in KINDS:
                errors.append("%s: kind is theory or benchmark" % w)
            for key in ("source", "reason", "unit"):
                if key not in spec or (key != "unit" and not spec[key]):
                    errors.append("%s: no `%s`" % (w, key))
            if not isinstance(spec.get("value"), (int, float)):
                errors.append("%s: no numeric `value`" % w)
            if ("tolerance" in spec) == ("minimum" in spec):
                errors.append("%s: exactly one of `tolerance` (relative) "
                              "and `minimum`" % w)
            if "scale" in spec and not spec.get("scale_reason"):
                errors.append("%s: a `scale` needs its `scale_reason`" % w)
            for key in ("known_failure", "calculix_known_failure"):
                if key in spec and not spec[key]:
                    errors.append("%s: a %s names its cause" % (w, key))
            # A quantity held to its own tolerance on CalculiX, or not read
            # there, says why (a beam study's B32R is not the closed form).
            if ("calculix_tolerance" in spec or spec.get("calculix") is False) \
                    and not spec.get("calculix_reason"):
                errors.append("%s: a calculix_tolerance or calculix: false "
                              "needs its calculix_reason" % w)
            for key in ("drift", "calculix_drift"):
                if key in spec and not spec.get(key + "_reason"):
                    errors.append("%s: a `%s` needs its `%s_reason`" % (
                        w, key, key))
        errors += check_accepted(cid, e, accepted(cid))
    for cid, proc in named.items():
        if cid not in ids:
            errors.append("%s lists `%s` under `%s`, and tests/fem_reference "
                          "has no such case" % (os.path.relpath(TABLE, ROOT),
                                                cid, proc))
    page = open(PAGE).read() if os.path.exists(PAGE) else ""
    for cid in ids:
        if "(`%s`)" % cid not in page:
            errors.append("%s does not show case `%s`: run "
                          "tools/fem_reference.py run --write-page" % (
                              os.path.relpath(PAGE, ROOT), cid))
    return errors


# ---- accepted results ------------------------------------------------------

def check_accepted(cid, e, acc):
    """What is wrong with a case's accepted.json: a solver or a quantity it
    does not hold, or a value nobody could have blessed (a miss)."""
    where = "tests/fem_reference/%s/accepted.json" % cid
    if not acc:
        return ["%s: missing: tools/fem_reference.py bless --case %s" % (
            where, cid)]
    errors = []
    if sorted(acc) != sorted(solvers_of(e)):
        errors.append("%s: holds %s, and the case runs on %s" % (
            where, sorted(acc), sorted(solvers_of(e))))
        return errors
    for solver, a in acc.items():
        want = {q for q, spec in e["quantities"].items()
                if on_solver(spec, solver)}
        if set(a["values"]) != want:
            errors.append("%s: %s holds %s, and the case measures %s" % (
                where, solver, sorted(a["values"]), sorted(want)))
            continue
        for q in sorted(want):
            spec = e["quantities"][q]
            ok, _ = judge(spec, a["values"][q], solver)
            if ok == bool(known_on(spec, solver)):
                errors.append("%s: %s %s = %r is not acceptable against %s%s"
                              % (where, solver, q, a["values"][q],
                                 describe_target(spec),
                                 " as a known failure" if ok else ""))
    return errors


def solver_paths(runs):
    """The solvers a case's studies named, each once, in order. Not why the
    GPU was passed over, which follows the name: the answer is the same
    solver's on a machine that has none."""
    return list(dict.fromkeys(r["solver"].split(";")[0] for r in runs))


def drift_band(spec, solver, paths):
    if solver == "calculix":
        return spec.get("calculix_drift", DRIFT_CALCULIX)
    direct = all("SimplicialLDLT" in p or p == UNNAMED_SOLVER for p in paths)
    return spec.get("drift", DRIFT_DIRECT if direct else DRIFT_ITERATIVE)


def moved_by(was, now):
    if was == now:
        return 0.0
    return abs(now - was) / abs(was) if was else math.inf


def record(run, e, solver, ccx):
    """What accepted.json keeps of one solver's run."""
    out = {"solver": solver_paths(run["runs"]),
           "meshes": [[r["nodes"], r["elements"]] for r in run["runs"]],
           "values": {q: run["values"][q]
                      for q, spec in e["quantities"].items()
                      if on_solver(spec, solver)}}
    if solver == "calculix":
        del out["solver"]
        out = {"ccx": ccx, **out}
    return out


def drifts(cid, e, solver, run, acc, ccx):
    """How one solver's run differs from its accepted one, a sentence each:
    only the same solver is compared with itself."""
    head = "DRIFT %s %s: " % (cid, solver)
    a = acc.get(solver)
    if a is None:
        return [head + "no accepted run: tools/fem_reference.py bless --case "
                + cid]
    now = record(run, e, solver, ccx)
    for key, what in (("solver", "solver"), ("ccx", "ccx version")):
        if a.get(key) != now.get(key):
            return [head + "accepted on %s %s and this run's is %s; bless "
                    "after this change" % (what, a.get(key), now.get(key))]
    remeshed = a["meshes"] != now["meshes"]
    out = []
    for q, was in a["values"].items():
        got = now["values"].get(q)
        if not isinstance(got, (int, float)) or not math.isfinite(got):
            continue  # a miss, which the verdict names
        band = drift_band(e["quantities"][q], solver,
                          now.get("solver", []))
        by = moved_by(was, got)
        if by > band:
            out.append(head + "%s moved %.2e (band %.0e): accepted %r, now "
                       "%r%s" % (q, by, band, was, got,
                                 "; the mesh moved with it, so the mesher is "
                                 "the cause" if remeshed else
                                 " on the same mesh"))
    if remeshed:
        out.append(head + "another mesh, [nodes, elements] %s accepted and "
                   "now %s" % (a["meshes"], now["meshes"]))
    return out


def drift_failures(results):
    out = []
    for cid, entry in results["cases"].items():
        e, acc = expected(cid), accepted(cid)
        for solver, r in entry["runs"].items():
            if not r["error"]:
                out += drifts(cid, e, solver, r, acc, results["ccx"])
    return out


def write_accepted(cid, acc):
    text = json.dumps(acc, indent=1, sort_keys=True)
    # One mesh a line: [nodes, elements].
    text = re.sub(r"\[\s*(\d+),\s*(\d+)\s*\]", r"[\1, \2]", text)
    with open(accepted_path(cid), "w") as f:
        f.write(text + "\n")


def bless(args):
    results = run_cases(args.binary, args.case or case_ids())
    if not results["ccx"]:
        print("fem-reference: bless: ccx is not found, and CalculiX's values "
              "would be left behind; nothing was written")
        return 1
    failures = verdicts(results)
    for f in failures:
        print("fem-reference: " + f)
    if failures:
        print("fem-reference: bless: a miss is never accepted; nothing was "
              "written")
        return 1
    moved = 0
    for cid, entry in results["cases"].items():
        e, acc, new = expected(cid), accepted(cid), {}
        for solver, r in entry["runs"].items():
            old = acc.get(solver, {})
            if old and not drifts(cid, e, solver, r, acc, results["ccx"]):
                new[solver] = old  # noise: the line stays as it was
                continue
            new[solver] = record(r, e, solver, results["ccx"])
            for key in sorted((set(old) | set(new[solver])) - {"values"}):
                if old and old.get(key) != new[solver].get(key):
                    print("  %s %s %s: %s -> %s" % (
                        cid, solver, key, old.get(key), new[solver].get(key)))
            for q, now in new[solver]["values"].items():
                was = old.get("values", {}).get(q)
                if was != now:
                    moved += 1
                    print("  %s %s %s: %r -> %r%s" % (
                        cid, solver, q, was, now, "" if was is None else
                        " (%.2e)" % moved_by(was, now)))
        write_accepted(cid, new)
    print("fem-reference: blessed %d case(s), %d value(s) moved, %.0f s; say "
          "in the commit why they did" % (len(results["cases"]), moved,
                                          results["seconds"]))
    if not args.case:
        with open(PAGE, "w") as f:
            f.write(render(results))
        print("fem-reference: wrote " + os.path.relpath(PAGE, ROOT))
    return 0


def self_test():
    """The accepted runs themselves, judged with something planted in each."""
    bad = []

    def expect(ok, what):
        if not ok:
            bad.append(what)
            print("fem-reference: self-test: " + what)

    inside = 0
    for cid in case_ids():
        e, acc = expected(cid), accepted(cid)
        for solver, a in acc.items():
            paths = a.get("solver", ["calculix " + a.get("ccx", "")])

            def run_of(values, solver_names=paths, meshes=a["meshes"]):
                runs = [{"nodes": n, "elements": t,
                         "solver": solver_names[min(i, len(solver_names) - 1)]}
                        for i, (n, t) in enumerate(meshes)]
                return {"values": values, "runs": runs, "error": None}

            ccx = a.get("ccx")
            # The solvers a case names may repeat in any order over its
            # studies; the record keeps each once, so a run with as many
            # studies as names says the same.
            if len(a["meshes"]) < len(paths):
                expect(False, "%s %s: more solvers than studies" % (
                    cid, solver))
                continue
            same = drifts(cid, e, solver, run_of(a["values"]), acc, ccx)
            expect(not same, "%s %s: the accepted run itself drifts: %s" % (
                cid, solver, same))
            for q, was in a["values"].items():
                spec = e["quantities"][q]
                by = 2 * drift_band(spec, solver, paths)
                for sign in (1, -1):
                    now = was * (1 + sign * by)
                    said = drifts(cid, e, solver,
                                  run_of({**a["values"], q: now}), acc, ccx)
                    expect(len(said) == 1 and " %s moved " % q in said[0] and
                           said[0].endswith("on the same mesh"),
                           "%s %s: %s moved by %.0e is not reported: %s" % (
                               cid, solver, q, by, said))
                    inside += judge(spec, now, solver)[0]
            n, t = a["meshes"][0]
            said = drifts(cid, e, solver, run_of(
                a["values"], meshes=[[n + 1, t]] + a["meshes"][1:]), acc, ccx)
            expect(any("another mesh" in x for x in said),
                   "%s %s: another mesh is not reported" % (cid, solver))
            said = drifts(cid, e, solver, run_of(
                a["values"], solver_names=["another"]), acc,
                "0.0" if ccx else None)
            expect(any("bless after this change" in x for x in said),
                   "%s %s: another solver is not reported" % (cid, solver))
        # A value outside its tolerance cannot stand in accepted.json.
        for solver, a in acc.items():
            for q in a["values"]:
                miss = {**acc, solver: {**a, "values": {
                    **a["values"], q: math.nan}}}
                known = known_on(e["quantities"][q], solver)
                expect(known or check_accepted(cid, e, miss),
                       "%s %s: a miss of %s would be accepted" % (
                           cid, solver, q))
    # Drift is what the tolerances cannot see: most plants pass them.
    expect(inside > 0, "no planted move is inside its physics tolerance")
    print("fem-reference: self-test: %d planted move(s) inside their "
          "tolerance, %d problem(s)" % (inside, len(bad)))
    return 1 if bad else 0


# ---- running ---------------------------------------------------------------

def load_case(cid):
    sys.path.insert(0, CASES)
    spec = importlib.util.spec_from_file_location(
        "fem_case_" + cid, os.path.join(CASES, cid, "case.py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def judge(spec, got, solver="in_house"):
    """(passes, error) of one measured value against its spec: on CalculiX
    its own `calculix_tolerance` where it states one."""
    if got is None or not isinstance(got, (int, float)) or not math.isfinite(
            got):
        return False, None
    want = spec["value"] * spec.get("scale", 1.0)
    if "minimum" in spec:
        return got >= spec["minimum"], None
    err = (got - want) / abs(want) if want != 0 else got
    tol = spec["tolerance"]
    if solver == "calculix":
        tol = spec.get("calculix_tolerance", tol)
    return abs(err) <= tol, err


def known_on(spec, solver):
    """A miss with a known cause on `solver`: `known_failure` is the
    in-house solver's, `calculix_known_failure` CalculiX's."""
    return spec.get("known_failure" if solver == "in_house"
                    else "calculix_known_failure")


def on_solver(spec, solver):
    """Whether a quantity is read on `solver`: one CalculiX does not answer
    (`calculix: false`, with its reason) is shown n/a there."""
    return not (solver == "calculix" and spec.get("calculix") is False)


class Recorder:
    """The client a case drives, keeping what each run_study answered of its
    mesh and its solver."""

    def __init__(self, d):
        self._d = d
        self.runs = []

    def call(self, method, **params):
        r = self._d.call(method, **params)
        if method == "run_study":
            self.runs.append({"nodes": r["nodes"], "elements": r["elements"],
                              "solver": r.get("solver", UNNAMED_SOLVER)})
        return r

    def __getattr__(self, name):
        return getattr(self._d, name)


def run_case(client, cid, solver):
    mod = load_case(cid)
    client.call("new_project")
    d = Recorder(client)
    t0 = time.monotonic()
    try:
        got = mod.run(d, solver)
        why = None
    except Exception as ex:  # a case that cannot run is a failure, named
        got, why = {}, "%s: %s" % (type(ex).__name__, ex)
    return {"values": got, "error": why, "runs": d.runs,
            "seconds": round(time.monotonic() - t0, 1)}


def run_cases(binary, ids, no_ccx=False, planted=False):
    """{"cases": {id: {"runs": {solver: run}}}, "ccx", "seconds"}."""
    sys.path.insert(0, os.path.join(ROOT, "tests"))
    sys.path.insert(0, os.path.join(ROOT, "python"))
    from smoke_app import launch
    binary = binary or os.path.join(ROOT, "build", "lobole")
    env = dict(os.environ)
    if planted:
        env["LOBOLE_TEST_PLANT_GAUSS_WEIGHT"] = "1"
    results = {"cases": {}, "ccx": None}
    t_all = time.monotonic()
    with launch(binary, env=env, timeout=60.0) as app:
        d = app.client
        ccx = d.call("ping").get("features", {}).get("calculix")
        results["ccx"] = ccx.get("version") if isinstance(ccx, dict) else None
        for cid in ids:
            e = expected(cid)
            entry = {"runs": {}}
            for solver in solvers_of(e):
                if solver == "calculix" and (no_ccx or not results["ccx"]):
                    continue
                r = entry["runs"][solver] = run_case(d, cid, solver)
                print("fem-reference: %-14s %-9s %6.1f s %s" % (
                    cid, solver, r["seconds"], r["error"] or ""), flush=True)
            results["cases"][cid] = entry
    results["seconds"] = round(time.monotonic() - t_all, 1)
    return results


def run(args):
    ids = args.case or case_ids()
    if args.planted:
        ids = [c for c in ids if expected(c).get("planted") == "fails"]
    results = run_cases(args.binary, ids, args.no_ccx, args.planted)
    failures = verdicts(results)
    if args.results:
        with open(args.results, "w") as f:
            json.dump(results, f, indent=2)
    if args.planted:
        caught = [f for f in failures if f.startswith("FAIL")]
        missed = [c for c in ids
                  if not any(f.split()[1] == c for f in caught)]
        for c in missed:
            print("fem-reference: planted bug NOT caught by %s" % c)
        print("fem-reference: planted bug caught by %d of %d case(s)" % (
            len(ids) - len(missed), len(ids)))
        return 1 if missed or not ids else 0
    failures += drift_failures(results)
    if args.no_ccx or not results["ccx"]:
        print("fem-reference: no ccx: CalculiX's accepted values are not "
              "compared")
    page = render(results)
    rc = 0
    for f in failures:
        print("fem-reference: " + f)
        rc = 1
    if args.write_page:
        with open(PAGE, "w") as f:
            f.write(page)
        print("fem-reference: wrote " + os.path.relpath(PAGE, ROOT))
    if args.check_page:
        committed = open(PAGE).read() if os.path.exists(PAGE) else ""
        if strip_ccx(committed, results) != strip_ccx(page, results):
            sys.stdout.writelines(difflib.unified_diff(
                committed.splitlines(True), page.splitlines(True),
                "committed", "this run"))
            print("fem-reference: the committed page is not this run's: "
                  "tools/fem_reference.py run --write-page")
            rc = 1
    print("fem-reference: %d case(s), %.0f s" % (len(ids),
                                                  results["seconds"]))
    return rc


def strip_ccx(page, results):
    """Without ccx here, the page's CalculiX column cannot be compared."""
    if results["ccx"]:
        return page
    return re.sub(r"<!-- ccx -->.*?<!-- /ccx -->", "", page, flags=re.S)


def verdicts(results):
    out = []
    for cid, entry in results["cases"].items():
        e = expected(cid)
        for solver, r in entry["runs"].items():
            if r["error"]:
                out.append("FAIL %s %s: %s" % (cid, solver, r["error"]))
                continue
            for q, spec in e["quantities"].items():
                if not on_solver(spec, solver):
                    continue
                ok, _ = judge(spec, r["values"].get(q), solver)
                known = known_on(spec, solver)
                if known and ok:
                    out.append("PASSING-KNOWN-FAILURE %s %s: %s now passes; "
                               "remove its known_failure" % (cid, solver, q))
                elif not ok and not known:
                    out.append("FAIL %s %s: %s = %r against %s" % (
                        cid, solver, q, r["values"].get(q),
                        describe_target(spec)))
    return out


def describe_target(spec):
    want = spec["value"] * spec.get("scale", 1.0)
    if "minimum" in spec:
        return "at least %g" % spec["minimum"]
    return "%s %s within %g %%" % (fmt(want), spec["unit"],
                                   100 * spec["tolerance"])


def fmt(v):
    if v is None:
        return "-"
    if isinstance(v, (int, float)):
        if v == 0:
            return "0"
        return "%.5g" % v
    return str(v)


def pct(err):
    """An error as a signed percentage, to two places. One that rounds to
    zero has no sign: -1e-7 and +1e-7 are both "0.00 %", where the sign of a
    rounding residue would flip the page between two runs that agree."""
    if err is None:
        return "-"
    text = "%+.2f" % (100 * err)
    if float(text) == 0.0:
        text = "0.00"
    return text + " %"


def render(results):
    lines = [
        "# FEM reference cases",
        "",
        "<!-- Generated by tools/fem_reference.py run --write-page; do not "
        "edit by hand. -->",
        "",
        "Published benchmarks and closed forms the solvers are run against, "
        "each through the RPC a user drives (the mesher, the supports and "
        "the solver a study uses), with its source and a tolerance whose "
        "reason is written beside it. A reference is a published value, "
        "never another solver's number: CalculiX "
        "([CalculiX](README.md#calculix)) runs the same study as a "
        "cross-check, held to the same tolerance or to one it states with its "
        "reason. A miss with a known cause "
        "stays on this page as a known failure; one that starts passing "
        "fails the run until its entry is removed. How the suite runs and "
        "what it is for: [the reference cases](README.md#reference-cases).",
        "",
        "<!-- ccx -->CalculiX: %s.<!-- /ccx -->" % (
            ("ccx " + results["ccx"]) if results["ccx"] else "not found"),
        "",
        "| case | quantity | source | target | in-house | error | "
        "<!-- ccx -->CalculiX | error<!-- /ccx --> | tolerance |",
        "|---|---|---|---|---|---|<!-- ccx -->---|---<!-- /ccx -->|---|",
    ]
    details = []
    for cid in case_ids():
        if cid not in results["cases"]:
            continue
        e = expected(cid)
        entry = results["cases"][cid]
        for q, spec in e["quantities"].items():
            want = spec["value"] * spec.get("scale", 1.0)
            cells = []
            for solver in ("in_house", "calculix"):
                r = entry["runs"].get(solver)
                if not r:
                    cells += ["n/a", ""]
                    continue
                if r["error"]:
                    cells += ["refused", ""]
                    continue
                if not on_solver(spec, solver):
                    cells += ["n/a", ""]
                    continue
                got = r["values"].get(q)
                ok, err = judge(spec, got, solver)
                mark = "" if ok else (" (known failure)" if known_on(
                    spec, solver) else " (FAIL)")
                cells += [fmt(got) + mark, pct(err)]
            tol = ("at least %g" % spec["minimum"] if "minimum" in spec
                   else "%g %%" % (100 * spec["tolerance"]))
            if "calculix_tolerance" in spec:
                tol += " (CalculiX %g %%)" % (100 * spec["calculix_tolerance"])
            target = ("%s %s" % (fmt(want), spec["unit"])).strip()
            lines.append(
                "| %s (`%s`) | %s | %s | %s | %s | %s | <!-- ccx -->%s | "
                "%s<!-- /ccx --> | %s |" % (
                    e["title"], cid, q, spec["source"], target, cells[0],
                    cells[1], cells[2], cells[3], tol))
        details.append("### %s (`%s`)" % (e["title"], cid))
        details.append("")
        details.append("Verifies %s. %s." % (e["procedure"], e["model"]))
        details.append("")
        for q, spec in e["quantities"].items():
            text = "- **%s**, %s: %s" % (q, spec["kind"], spec["reason"])
            if "scale" in spec:
                text += ". Scaled by %.6g: %s" % (spec["scale"],
                                                  spec["scale_reason"])
            if spec.get("known_failure"):
                text += ". **Known failure:** " + spec["known_failure"]
            if spec.get("calculix_reason"):
                text += ". On CalculiX: " + spec["calculix_reason"]
            if spec.get("calculix_known_failure"):
                text += ". **Known failure on CalculiX:** " + \
                    spec["calculix_known_failure"]
            details.append(text + ".")
        details.append("")
    lines += ["", "## The cases", ""] + details
    lines += ["## Left out", "",
              "Cases the plan asked for that the suite does not run, and why:",
              ""] + ["- " + s for s in LEFT_OUT] + [""]
    return "\n".join(lines)


# What the suite does not run, and why: printed on the page.
LEFT_OUT = [
    "NAFEMS LE2's bending load case (a moment of 1 kNm/m along the free "
    "edge, 60 MPa again): no load states a moment along a shell's edge. Its "
    "membrane case runs (`le2`)",
    "MacNeal and Harder's curved beam (Finite Elements in Analysis and "
    "Design 1 (1985) 3-20, Table 3): a tet10 mesh converges to 0.08851 "
    "in-plane (1.3 % over the published 0.08734, at 0.05 and 0.025 "
    "elements alike, and on the bending-only closed form pi P R^3 / 4EI) "
    "and towards 0.4978 out-of-plane (0.9 % under 0.5022); the paper does "
    "not say how its targets were derived, so no tolerance with a reason "
    "holds them. Its twisted beam needs a part twisted 90 degrees along "
    "its length, and its plates and shells are one tet10 layer through a "
    "thickness of 1/100 to 1/1000 of the part. Its straight beam and "
    "thick-walled cylinder run (`mh_beam`, `mh_cylinder`)",
]


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawTextHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    k = sub.add_parser("check")
    k.add_argument("--self-test", action="store_true")
    b = sub.add_parser("bless")
    b.add_argument("--binary")
    b.add_argument("--case", action="append")
    r = sub.add_parser("run")
    r.add_argument("--binary")
    r.add_argument("--case", action="append")
    r.add_argument("--no-ccx", action="store_true")
    r.add_argument("--write-page", action="store_true")
    r.add_argument("--check-page", action="store_true")
    r.add_argument("--planted", action="store_true")
    r.add_argument("--results")
    a = ap.parse_args()
    if a.cmd == "check" and a.self_test:
        return self_test()
    if a.cmd == "bless":
        return bless(a)
    if a.cmd == "check":
        errors = check_static()
        for e in errors:
            print("fem-reference: " + e)
        print("fem-reference: %d case(s), %d problem(s)" % (
            len(case_ids()), len(errors)))
        return 1 if errors else 0
    if a.write_page and a.case:
        sys.exit("fem-reference: --write-page writes the whole page; run "
                 "every case")
    return run(a)


if __name__ == "__main__":
    sys.exit(main())
