#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Random designs against headless instances (docs/modeling/README.md#random-designs).

    tools/fuzz.py run [--from 0] [--count 1000] [--jobs N] [--timeout 90]
                      [--out scratch/fuzz/<stamp>/] [--binary build/lobole]
                      [--mesh-body] [--metamorphic]
    tools/fuzz.py one <seed> [--design] [--minimise] [--metamorphic] [--asan]
                      [--keep] [--out CASE.jsonl]
    tools/fuzz.py replay <case.jsonl> [--metamorphic]
    tools/fuzz.py case RUN/<seed>.json [--out CASE.jsonl]
    tools/fuzz.py self-test

`run` writes one JSON file per seed and a report.md (the outcome table, the
gists by count, the slowest seeds). Each worker owns one headless instance
and runs its seeds one after another, `new_project` between them; the
instance is replaced every 50 seeds and after any failure, and a seed that
fails is run again in a fresh instance before it is reported -- clean there,
it is `leak`, and the seed before it is named. `--jobs` defaults from free
memory (tools/build-jobs), never from the core count. A run of 1000 seeds is
longer than an agent's 600 s tool cap: start it in the background. The
workers are waited on by pid, and an instance is killed only by its pid.

`one --minimise` cuts a failing design down to the steps its failure needs
and writes the case as a --record session with a header line, which
tests/fuzz_corpus_smoke.py replays and python/lobole/replay.py plays by
hand. `replay` runs a case with the checks applied. `case` writes a run's
seed file as a case, cut at its failing step: for a failure already fixed,
which a minimiser has nothing left to reproduce.
"""
import argparse
import json
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(ROOT, "tests"))
sys.path.insert(0, os.path.join(ROOT, "python"))  # the lobole package

import fuzz_design as fd  # noqa: E402

REPLACE_EVERY = 50


def default_binary():
    return os.path.join(ROOT, "build", "lobole")


def build_lock_shared(binary):
    """The binary's build directory's lock, held SHARED (as tools/ctest holds
    it; tools/build-lock.sh is the other side) until the fd is closed: a
    build or a merge waits for the run rather than relinking the binary
    under it, which failed every instance a worker started after it. The
    fd, or -1 where there is no build directory."""
    import fcntl
    path = os.path.join(os.path.dirname(os.path.abspath(binary)),
                        ".build.lock")
    if not os.path.isdir(os.path.dirname(path)):
        return -1
    fd_ = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_APPEND, 0o644)
    try:
        fcntl.flock(fd_, fcntl.LOCK_SH | fcntl.LOCK_NB)
    except BlockingIOError:
        print(f"fuzz: waiting for the lock on {os.path.dirname(path)} "
              f"(a build or a merge holds it)", file=sys.stderr, flush=True)
        fcntl.flock(fd_, fcntl.LOCK_SH)
    return fd_


def default_jobs():
    try:
        out = subprocess.run([os.path.join(ROOT, "tools", "build-jobs"),
                              "1200"], capture_output=True, text=True,
                             check=True).stdout.strip()
        return max(1, int(out))
    except (OSError, ValueError, subprocess.CalledProcessError):
        return 1


class Instance:
    """One headless app for a worker: smoke_app's isolation (scratch XDG
    dirs, LOBOLE_EXIT_WITH_PARENT), plus a scratch path to save into and
    a per-call deadline."""

    def __init__(self, binary, timeout, record=None, env=None):
        from smoke_app import launch_app
        from lobole.client import Client
        args = ["--record", record] if record else []
        self.app = launch_app(binary, extra_args=args, env=env)
        self.d = Client.wait_for(self.app.port, strict=True)
        self.d.scratch_path = os.path.join(self.app.tmp, "fuzz.lob")
        self.timeout = timeout
        self.deadline = None
        outer = self

        class Timed:
            """d.request with the seed's remaining time as its timeout."""
            scratch_path = self.d.scratch_path

            def request(self, method, params=None):
                left = outer.timeout if outer.deadline is None else \
                    max(1.0, outer.deadline - time.time())
                return outer.d.request(method, params or {}, timeout=left)

            def record_request(self, method, params=None):
                return fd.geometry_record.off_the_clock(
                    outer, lambda m, p, t: outer.d.request(m, p, timeout=t),
                    method, params)

        self.timed = Timed()

    def stop(self):
        try:
            self.d.close()
        except Exception:  # noqa: BLE001
            pass
        self.app.terminate()
        try:
            self.app.wait(timeout=10)
        except subprocess.TimeoutExpired:
            self.app.kill()  # by its pid, which is the Popen's
            self.app.wait(timeout=10)

    def log_tail(self, n=30):
        return "\n".join(self.app.log().splitlines()[-n:])

    def crash_file(self):
        """The crash handler's own report of this instance, if it crashed:
        <state>/lobole/sessions/<started>-<pid>.crash, written as it died
        (docs/architecture.md#crashes-and-stalls). Its text, or ''."""
        import glob
        for path in glob.glob(os.path.join(self.app.tmp, "state", "lobole",
                                           "sessions", "*.crash")):
            try:
                with open(path) as f:
                    return f.read()
            except OSError:
                pass
        return ""


def run_one(inst, seed):
    """One seed on `inst`; (outcome, design, seconds)."""
    t0 = time.time()
    inst.deadline = t0 + inst.timeout
    try:
        outcome, design = fd.generate_and_run(inst.timed, seed)
    except (ConnectionError, OSError) as e:
        cls = "hang" if "timed out" in str(e) else "crash"
        outcome = {"class": cls, "message": f"{e}\n{inst.log_tail()}",
                   "gist": fd.gist(cls, str(e)), "step": None, "limits": []}
        design = []
    finally:
        inst.deadline = None
    if outcome["class"] in ("crash", "hang"):
        outcome["log"] = inst.log_tail(60)
        # Give a dying instance a moment to finish writing its report.
        try:  # the Popen's own wait: AppProcess.wait removes the scratch
            inst.app._proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            pass
        outcome["crash_report"] = inst.crash_file()
    return outcome, design, time.time() - t0


def harness_failure(cls, exc):
    """A seed's record when the run itself failed it -- `launch`: no
    instance could be started (a build relinking the binary, out of memory);
    `harness`: this script raised. The run says so by seed, where a dying
    worker used to leave every seed it had left without a file (`missing`),
    which a reader took for passing."""
    msg = f"{type(exc).__name__}: {exc}"
    return {"class": cls, "message": msg, "gist": fd.gist(cls, msg),
            "step": None, "limits": []}


def attempt(start, inst, seed, run):
    """`run` (run_one) on `inst`, or on a new instance from `start` when
    `inst` is None. (outcome, design, seconds, the instance or None)."""
    try:
        inst = inst or start()
    except Exception as e:  # noqa: BLE001 -- recorded for the seed
        return harness_failure("launch", e), [], 0.0, None
    try:
        outcome, design, secs = run(inst, seed)
    except Exception as e:  # noqa: BLE001 -- recorded for the seed
        inst.stop()
        return harness_failure("harness", e), [], 0.0, None
    return outcome, design, secs, inst


def worker(binary, seeds, out, timeout, instance=None, run=None):
    """Run `seeds` on one instance, replacing it every REPLACE_EVERY seeds
    and after any failure; a failing seed is rerun fresh. A seed the run
    itself cannot run is `launch` or `harness` (harness_failure), and the
    next one starts a new instance. `instance` and `run` (the self-test's)
    stand in for Instance and run_one."""
    run = run or run_one

    def start():
        return (instance or Instance)(binary, timeout)
    inst = None
    used = 0
    previous = None
    try:
        for seed in seeds:
            if inst is not None and used >= REPLACE_EVERY:
                inst.stop()
                inst = None
            if inst is None:
                used = 0
            outcome, design, secs, inst = attempt(start, inst, seed, run)
            used += 1
            if outcome["class"] not in ("clean", "launch", "harness"):
                # Fresh, and once more: clean there is state the previous
                # seed left behind.
                if inst:
                    inst.stop()
                again, design2, secs2, inst = attempt(start, None, seed, run)
                if inst:
                    inst.stop()
                inst = None
                if again["class"] == "clean" and used > 1:
                    outcome = {"class": "leak", "step": outcome["step"],
                               "message": f"failed after seed {previous} "
                                          f"({outcome['class']}: "
                                          f"{outcome['message']}), clean in "
                                          f"a fresh instance",
                               "gist": fd.gist("leak", outcome["gist"]),
                               "limits": outcome["limits"],
                               "after_seed": previous}
                elif again["class"] in ("launch", "harness"):
                    outcome["message"] += (f" (not run again fresh: "
                                           f"{again['message']})")
                else:
                    outcome, design, secs = again, design2, secs2
            report = outcome.pop("crash_report", "")
            if report:
                crash = os.path.join(out, f"{seed}.crash")
                with open(crash, "w") as f:
                    f.write(report)
                outcome["crash_report"] = crash
            record = {"seed": seed, "generator": fd.GENERATOR_VERSION,
                      "seconds": round(secs, 3), **outcome,
                      "design": design}
            with open(os.path.join(out, f"{seed}.json"), "w") as f:
                json.dump(record, f, indent=1)
            previous = seed
    finally:
        if inst:
            inst.stop()


# Outcomes that say nothing about the app: the seed did not run to an answer.
NOT_RUN = ("missing", "launch", "harness")


def report(out, seeds, started):
    rows = []
    for s in seeds:
        try:
            with open(os.path.join(out, f"{s}.json")) as f:
                rows.append(json.load(f))
        except (OSError, ValueError):
            rows.append({"seed": s, "class": "missing", "gist": "",
                         "seconds": 0, "limits": []})
    by_class = {}
    for r in rows:
        by_class.setdefault(r["class"], []).append(r)
    gists = {}
    for r in rows:
        if r["class"] not in ("clean",):
            gists.setdefault(r["gist"] or r["class"], []).append(r["seed"])
        for g in r.get("limits", []):
            gists.setdefault(g, []).append(r["seed"])
    lines = [f"# Fuzz run: {len(rows)} seeds",
             "", f"Generator version {fd.GENERATOR_VERSION}; "
             f"{time.time() - started:.0f} s wall.", "",
             "| outcome | seeds | a finding? |", "|---|---|---|"]
    for cls in sorted(by_class, key=lambda c: -len(by_class[c])):
        finding = ("yes" if cls in fd.FINDINGS else
                   "the generator's" if cls == "generator" else
                   "NOT RUN: the run's own failure" if cls in NOT_RUN
                   else "no")
        lines.append(f"| `{cls}` | {len(by_class[cls])} | {finding} |")
    not_run = [r for r in rows if r["class"] in NOT_RUN]
    if not_run:
        lines += ["", f"**{len(not_run)} seeds did not run, so they did not "
                  f"pass**: {', '.join(str(r['seed']) for r in not_run)}. "
                  f"First: {not_run[0]['class']} "
                  f"{not_run[0].get('message') or '(no file written)'}"]
    lines += ["", "## By gist", "", "| count | gist | seeds |",
              "|---|---|---|"]
    for g, ss in sorted(gists.items(), key=lambda kv: -len(kv[1])):
        lines.append(f"| {len(ss)} | {g.replace('|', '/')} | "
                     f"{', '.join(map(str, ss[:8]))}"
                     f"{' ...' if len(ss) > 8 else ''} |")
    lines += ["", "## Slowest", "", "| seed | s | outcome |", "|---|---|---|"]
    for r in sorted(rows, key=lambda r: -r.get("seconds", 0))[:10]:
        lines.append(f"| {r['seed']} | {r.get('seconds', 0)} | "
                     f"{r['class']} |")
    text = "\n".join(lines) + "\n"
    with open(os.path.join(out, "report.md"), "w") as f:
        f.write(text)
    return text, by_class


def harness_self_test():
    """A seed the run cannot run is reported as not run, and the worker goes
    on. A worker used to die on an instance that would not start (a build
    relinking the binary under the run): its remaining seeds had no file,
    the report counted them `missing`, and three of them were read as
    seeds that had stopped failing."""
    class Fake:
        def stop(self):
            pass

    starts = []

    def instance(binary, timeout):
        starts.append(binary)
        if len(starts) in (2, 3):
            raise OSError(26, "Text file busy", binary)
        return Fake()

    def run(inst, seed):
        cls = "self" if seed == 1 else "clean"
        return ({"class": cls, "message": "planted" if seed == 1 else "",
                 "gist": cls, "step": None, "limits": []}, [], 0.0)

    problems = []
    with tempfile.TemporaryDirectory() as out:
        worker("lobole", [1, 2, 3], out, 1.0, instance=instance, run=run)
        got = {}
        for seed in (1, 2, 3):
            try:
                with open(os.path.join(out, f"{seed}.json")) as f:
                    got[seed] = json.load(f)
            except OSError:
                problems.append(f"seed {seed} has no file: the worker died")
        want = {1: "self", 2: "launch", 3: "clean"}
        for seed, cls in want.items():
            if seed in got and got[seed]["class"] != cls:
                problems.append(f"seed {seed} came out {got[seed]['class']}, "
                                f"not {cls}")
        if 1 in got and "not run again fresh" not in got[1]["message"]:
            problems.append(f"seed 1 does not say its fresh rerun could not "
                            f"start: {got[1]['message']}")
        text, by_class = report(out, [1, 2, 3, 4], time.time())
        if "4 seeds did not run" in text or "did not run" not in text or \
                "2, 4" not in text:
            problems.append("the report does not name seeds 2 (launch) and 4 "
                            "(no file) as not run:\n" + text)
    for p in problems:
        print(f"fuzz harness self-test: {p}")
    if not problems:
        print("fuzz harness self-test: a seed that cannot run is reported "
              "as not run")
    return 1 if problems else 0


def cmd_run(args):
    seeds = list(range(args.start, args.start + args.count))
    out = args.out or os.path.join(ROOT, "scratch", "fuzz",
                                   time.strftime("%Y%m%d-%H%M%S"))
    os.makedirs(out, exist_ok=True)
    jobs = max(1, min(args.jobs or default_jobs(), len(seeds)))
    lock = build_lock_shared(args.binary)
    started = time.time()
    procs = []
    for j in range(jobs):
        mine = seeds[j::jobs]
        if not mine:
            continue
        procs.append(subprocess.Popen(
            [sys.executable, os.path.abspath(__file__), "_worker",
             "--binary", args.binary, "--out", out, "--timeout",
             str(args.timeout), "--seeds", ",".join(map(str, mine))] +
            (["--mesh-body"] if args.mesh_body else []) +
            (["--metamorphic"] if args.metamorphic else [])))
    print(f"fuzz: {len(seeds)} seeds on {len(procs)} workers "
          f"(pids {' '.join(str(p.pid) for p in procs)}) into {out}",
          flush=True)
    try:
        for p in procs:
            p.wait()  # by pid
    except KeyboardInterrupt:
        for p in procs:
            p.send_signal(signal.SIGTERM)
        raise
    finally:
        if lock >= 0:
            os.close(lock)
    text, by_class = report(out, seeds, started)
    print(text)
    for p in procs:
        if p.returncode != 0:
            print(f"fuzz: worker {p.pid} exited {p.returncode}; its traceback "
                  f"is above", file=sys.stderr)
    bad = sum(len(v) for k, v in by_class.items()
              if k in fd.FINDINGS or k in ("generator",) + NOT_RUN)
    return 1 if bad or any(p.returncode for p in procs) else 0


def _collect_picks(obj, out):
    """Collect every $edge / $face selector inside a step's calls."""
    if isinstance(obj, dict):
        if "$edge" in obj or "$face" in obj:
            out.append(obj)
            return
        for v in obj.values():
            _collect_picks(v, out)
    elif isinstance(obj, list):
        for v in obj:
            _collect_picks(v, out)


def _step_sizes(step):
    """The failing step's own numeric size parameters."""
    keys = ("radius", "thickness", "angle_deg", "distance", "diameter",
            "depth", "width", "height", "spacing", "count",
            "drill_point_deg", "start_angle_deg", "end_angle_deg")
    sizes = {}
    for call in step.get("calls", []):
        feat = (call.get("params") or {}).get("feature") or {}
        for k in keys:
            if k in feat and isinstance(feat[k], (int, float)) \
                    and not isinstance(feat[k], bool):
                sizes[k] = feat[k]
    return sizes


def extract_conditions(d, design, outcome):
    """Replay `design` up to its failing step, then ask query_geometry for
    each pick's dihedral_deg, tolerance_mm and min_curvature_radius_mm,
    beside the step's own sizes."""
    if not design:
        return None
    fail_k = outcome.get("step")
    fail_step = None
    if fail_k is not None:
        fail_step = next((s for s in design if s["k"] == fail_k), None)
    if fail_step is None:
        non_limit = [s for s in design if not s.get("limit")]
        fail_step = non_limit[-1] if non_limit else design[-1]

    run = fd.Runner(d)
    d.request("new_project", {})
    before = []
    for step in design:
        if step["k"] == fail_step["k"]:
            break
        _, after, limit = run.run_step(step["k"], step, before)
        if limit is None:
            before = after

    selectors = []
    _collect_picks(fail_step.get("calls", []), selectors)
    elements = run.elements() if selectors else {"bodies": []}
    faces_by_body = {}
    all_edges = None
    all_faces = None

    def face_map(body_idx):
        if body_idx not in faces_by_body:
            res = d.request("query_geometry", {
                "element_type": "face", "body": body_idx,
                "max_results": 10000})
            faces_by_body[body_idx] = {
                m["index"]: m for m in res.get("matches", [])}
        return faces_by_body[body_idx]

    picks = []
    for sel in selectors:
        try:
            resolved = fd.resolve(sel, elements)
            target_name = resolved.get("element") if isinstance(resolved, dict) else None
        except fd.Failure:
            target_name = None
        if "$edge" in sel:
            near = sel["$edge"]["near"]
            match = None
            if target_name:
                if all_edges is None:
                    all_edges = d.request("query_geometry", {
                        "element_type": "edge", "max_results": 10000
                    }).get("matches", [])
                match = next((m for m in all_edges
                              if m.get("element") == target_name), None)
            if match is None:
                res = d.request("query_geometry", {
                    "element_type": "edge", "on_point": near,
                    "max_distance": 1e-1})
                matches = res.get("matches", [])
                match = matches[0] if matches else None
            if match is None:
                continue
            if "faces" not in match:
                # Re-query with blend_measures so we get adjacent faces.
                pts = match.get("midpoint") or near
                bm = d.request("query_geometry", {
                    "element_type": "edge", "body": match["body"],
                    "near_point": pts, "max_distance": 1e-3,
                    "blend_measures": True}).get("matches", [])
                match = next((m for m in bm if m["index"] == match["index"]),
                             match)
            entry = {"kind": "edge"}
            if match.get("element"):
                entry["element"] = match["element"]
            if "dihedral_deg" in match:
                entry["dihedral_deg"] = match["dihedral_deg"]
            if "tolerance_mm" in match:
                entry["tolerance_mm"] = match["tolerance_mm"]
            if "radius" in match:
                entry["radius"] = match["radius"]
            if "length_mm" in match:
                entry["length_mm"] = match["length_mm"]
            adj_rows = []
            fmap = face_map(match["body"])
            for af in match.get("faces", []):
                arow = {"index": af["index"]}
                if af.get("element"):
                    arow["element"] = af["element"]
                # What a round on the edge meets in this face: how far it
                # runs before its boundary, and its radius toward a round
                # (blend_measures).
                for key in ("width_mm", "concave_radius_mm"):
                    if key in af:
                        arow[key] = af[key]
                fm = fmap.get(af["index"])
                for key in ("min_curvature_radius_mm",
                            "min_curvature_radius_signed_mm"):
                    if fm and key in fm:
                        arow[key] = fm[key]
                adj_rows.append(arow)
            if adj_rows:
                entry["adjacent_faces"] = adj_rows
            picks.append(entry)
        elif "$face" in sel:
            fsel = sel["$face"]
            match = None
            if target_name:
                if all_faces is None:
                    all_faces = d.request("query_geometry", {
                        "element_type": "face", "max_results": 10000
                    }).get("matches", [])
                match = next((m for m in all_faces
                              if m.get("element") == target_name), None)
            if match is None:
                res = d.request("query_geometry", {
                    "element_type": "face", "near_point": fsel["near"],
                    "normal": fsel["normal"], "angle_tol_deg": 5.0,
                    "max_distance": 100.0})
                matches = res.get("matches", [])
                match = matches[0] if matches else None
            if match is None:
                continue
            entry = {"kind": "face"}
            if match.get("element"):
                entry["element"] = match["element"]
            if match.get("kind"):
                entry["geometry_type"] = match["kind"]
            for key in ("min_curvature_radius_mm",
                        "min_curvature_radius_signed_mm"):
                if key in match:
                    entry[key] = match[key]
            picks.append(entry)

    return {"step": fail_step["k"], "op": fail_step.get("op"),
            "sizes": _step_sizes(fail_step), "picks": picks}


def record_case(binary, design, outcome, seed, path, timeout, conditions=None):
    """The minimised design replayed into a fresh instance with --record:
    a header line, then the literal session."""
    tmp = tempfile.mkdtemp(prefix="fuzz_record_")
    rec = os.path.join(tmp, "session.jsonl")
    inst = Instance(binary, timeout, record=rec)
    try:
        fd.run_design(inst.timed, design)
    finally:
        inst.stop()
    fuzz_meta = {"seed": seed, "class": outcome["class"],
                 "gist": outcome["gist"],
                 "generator": fd.GENERATOR_VERSION,
                 "design": design}
    if conditions is not None:
        fuzz_meta["conditions"] = conditions
    header = {"fuzz": fuzz_meta}
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, "w") as f:
        f.write(json.dumps(header) + "\n")
        try:
            with open(rec) as r:
                f.write(r.read())
        except OSError:
            pass
    shutil.rmtree(tmp, ignore_errors=True)


def cmd_one(args):
    binary = args.binary
    env = None
    if args.asan:
        binary = os.path.join(ROOT, "build-asan", "lobole")
        if not os.access(binary, os.X_OK):
            print(f"fuzz: no sanitized app at {binary}; build it with "
                  f"cmake -B build-asan -G Ninja -DENABLE_SANITIZERS=ON && "
                  f"ninja -C build-asan designer", file=sys.stderr)
            return 2
        env = dict(os.environ, ASAN_OPTIONS="halt_on_error=0",
                   UBSAN_OPTIONS="halt_on_error=0")
    inst = Instance(binary, args.timeout, env=env)
    try:
        outcome, design, secs = run_one(inst, args.seed)
        print(json.dumps({"seed": args.seed, "seconds": round(secs, 2),
                          **{k: v for k, v in outcome.items()
                             if k not in ("log", "crash_report")}}, indent=1))
        if outcome.get("log"):
            print(outcome["log"])
        if outcome.get("crash_report"):
            print("--- the crash handler's report ---\n" +
                  outcome["crash_report"])
        if args.design:
            for step in design:
                print(f"step {step['k']}: {step['op']}"
                      f"{' (limit)' if step.get('limit') else ''}")
                for c in step["calls"]:
                    print("   ", json.dumps(c["params"]))
        if args.keep:
            print(f"fuzz: the instance is still up: port {inst.app.port}, "
                  f"pid {inst.app.pid}; it exits with this process "
                  f"(press Enter to stop it)")
            try:
                input()
            except EOFError:
                pass
    finally:
        inst.stop()
    if not args.minimise or outcome["class"] == "clean":
        return 0 if outcome["class"] in ("clean", "limit") else 1
    want = (outcome["class"], outcome["gist"])
    fresh_each = outcome["class"] in ("crash", "hang")
    holder = {"inst": None}

    def reproduces(cand):
        if fresh_each or holder["inst"] is None:
            if holder["inst"]:
                holder["inst"].stop()
            holder["inst"] = Instance(binary, args.timeout, env=env)
        inst = holder["inst"]
        inst.deadline = time.time() + args.timeout
        try:
            got = fd.run_design(inst.timed, cand, seed=args.seed)
        except (ConnectionError, OSError) as e:
            cls = "hang" if "timed out" in str(e) else "crash"
            got = {"class": cls, "gist": fd.gist(cls, str(e))}
            inst.stop()
            holder["inst"] = None
        finally:
            inst.deadline = None
        return (got["class"], got["gist"]) == want

    small = fd.minimise(design, outcome, reproduces)
    conditions = None
    try:
        if holder["inst"] is None:
            holder["inst"] = Instance(binary, args.timeout, env=env)
        holder["inst"].deadline = time.time() + args.timeout
        conditions = extract_conditions(holder["inst"].timed, small, outcome)
    except (fd.Failure, ConnectionError, OSError, TimeoutError) as e:
        # The case is still recorded, and says why it has no conditions
        # rather than leaving them out: replaying the minimised design can
        # crash or hang the instance as the design did.
        print(f"fuzz: no conditions for the case: {type(e).__name__}: {e}",
              file=sys.stderr)
        conditions = {"error": f"{type(e).__name__}: {e}"}
    finally:
        if holder["inst"]:
            holder["inst"].deadline = None
            holder["inst"].stop()
    path = args.out or os.path.join(
        ROOT, "scratch", "fuzz", "cases",
        f"{outcome['class']}-{args.seed}.jsonl")
    record_case(binary, small, outcome, args.seed, path, args.timeout,
                conditions=conditions)
    print(f"fuzz: minimised to {len(small)} of {len(design)} steps "
          f"({', '.join(s['op'] for s in small)}): {path}")
    return 1


def cmd_case(args):
    """A run's seed file as a case: its design up to the step that failed
    (all of it for an end-of-design failure), recorded like a minimised one.
    For a failure already fixed, where `one --minimise` has nothing left to
    reproduce."""
    with open(args.seed_json) as f:
        rec = json.load(f)
    design = rec["design"]
    if rec.get("step") is not None:
        design = [s for s in design if s["k"] <= rec["step"]]
    path = args.out or os.path.join(
        ROOT, "tests", "fuzz", "cases", f"{rec['class']}-{rec['seed']}.jsonl")
    record_case(args.binary, design, rec, rec["seed"], path, args.timeout)
    print(f"fuzz: {len(design)} steps of seed {rec['seed']} "
          f"({rec['class']}: {rec['gist']}): {path}")
    return 0


def replay_case(d, path):
    """A case file's design, run with the checks. Returns the outcome."""
    with open(path) as f:
        header = json.loads(f.readline())["fuzz"]
    return fd.run_design(d, header["design"], seed=header.get("seed", 0)), header


def cmd_replay(args):
    inst = Instance(args.binary, args.timeout)
    try:
        inst.deadline = time.time() + args.timeout
        outcome, header = replay_case(inst.timed, args.case)
    finally:
        inst.stop()
    print(f"{args.case}: recorded {header['class']} ({header['gist']}); "
          f"now {outcome['class']} {outcome['message']}")
    return 0 if outcome["class"] == "clean" else 1


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawTextHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    common = argparse.ArgumentParser(add_help=False)
    common.add_argument("--binary", default=default_binary())
    common.add_argument("--timeout", type=float, default=90.0,
                        help="seconds a seed may take before it is a hang")
    r = sub.add_parser("run", parents=[common])
    r.add_argument("--from", dest="start", type=int, default=0)
    r.add_argument("--count", type=int, default=1000)
    r.add_argument("--jobs", type=int, default=0)
    r.add_argument("--out", default="")
    r.add_argument("--mesh-body", action="store_true",
                   help="every design gets a mesh body as its second step")
    r.add_argument("--metamorphic", action="store_true",
                   help="run the seven metamorphic end checks on every seed")
    o = sub.add_parser("one", parents=[common])
    o.add_argument("seed", type=int)
    o.add_argument("--minimise", action="store_true")
    o.add_argument("--metamorphic", action="store_true")
    o.add_argument("--asan", action="store_true")
    o.add_argument("--keep", action="store_true")
    o.add_argument("--design", action="store_true",
                   help="print the design's steps and their calls")
    o.add_argument("--out", default="")
    p = sub.add_parser("replay", parents=[common])
    p.add_argument("case")
    p.add_argument("--metamorphic", action="store_true")
    c = sub.add_parser("case", parents=[common])
    c.add_argument("seed_json", help="a run's <seed>.json")
    c.add_argument("--out", default="")
    sub.add_parser("self-test")
    w = sub.add_parser("_worker", parents=[common])
    w.add_argument("--seeds", required=True)
    w.add_argument("--out", required=True)
    w.add_argument("--mesh-body", action="store_true")
    w.add_argument("--metamorphic", action="store_true")
    args = ap.parse_args()
    fd.MESH_BODY = getattr(args, "mesh_body", False)
    fd.METAMORPHIC = getattr(args, "metamorphic", False)
    args.binary = os.path.abspath(getattr(args, "binary", default_binary()))
    if args.cmd == "run":
        return cmd_run(args)
    if args.cmd == "one":
        return cmd_one(args)
    if args.cmd == "replay":
        return cmd_replay(args)
    if args.cmd == "case":
        return cmd_case(args)
    if args.cmd == "self-test":
        return fd.self_test() or harness_self_test()
    worker(args.binary, [int(s) for s in args.seeds.split(",")], args.out,
           args.timeout)
    return 0


if __name__ == "__main__":
    sys.exit(main())
