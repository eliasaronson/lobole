# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The Formula Student EV, every stage in order, and the rules report.

    tools/nix-run 'python3 generators/fs_ev/build.py --port <port>'
    tools/nix-run 'python3 generators/fs_ev/build.py --port <port> --only car'
    tools/nix-run 'python3 generators/fs_ev/build.py --only report'

Runs frame, suspension, corner, accumulator, controls, aero and car, each
its own script (stage_*.py) against one app instance. A stage runs only
when something it is built from changed since its last run: its key is a
hash of the generator files its last run actually loaded or read (the
modules it imported, the JSON and snapshots it opened: recorded by running
the stage under `--trace-stage`) and the projects of the stages before it.
A stage never run under build.py is keyed on its static import closure
instead. An unchanged stage keeps its receipt; each stage also caches its
own studies, so a stage that does run re-solves only what moved.
`--force STAGE` runs one anyway.

Writes scratch/fs_ev/fs_ev.json (per stage: ran or reused, its wall time,
its receipt's headline) and the rules report, scratch/fs_ev/rules_report.md
and rules_report.json: every rule in fs_rules.py with its status across all
receipts, and the rules other stages checked that fs_rules does not carry.
"""
import argparse
import ast
import glob
import hashlib
import json
import os
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
OUT = os.path.join(ROOT, "scratch", "fs_ev")
KEYS = os.path.join(OUT, "cache", "build_keys.json")
sys.path.insert(0, HERE)

# stage, script, extra args, receipt, the stage projects it reads, seconds a
# run may take (a stage past it is stopped: a hang guard, not a budget)
STAGES = [
    ("frame", "stage_frame.py", ["--save", "scratch/fs_ev/frame.lob"],
     "frame.json", [], 1800),
    ("suspension", "stage_suspension.py", [], "suspension.json", [], 1800),
    ("corner", "stage_corner.py", [], "corner.json", ["suspension.lob"],
     3600),
    ("accumulator", "stage_accumulator.py", [], "accumulator.json", [],
     2400),
    ("controls", "stage_controls.py", [], "controls.json", [], 1800),
    ("aero", "stage_aero.py", [], "aero.json", [], 3600),
    ("car", "stage_car.py", [], "car.json",
     ["corner_on_suspension.lob", "corner.lob"], 3600),
    # the team's equipment (push bar, jacks, TSAC hand cart, charger) in its
    # own project, from the car's numbers; aero.lob opened read only
    ("equipment", "stage_equipment.py", [], "equipment.json", ["aero.lob"],
     900),
    # the systems are built in the car (fs_car.build_systems); this stage
    # checks them there: sources, attachment, the rules' zones, the TSAL
    ("systems", "stage_systems.py", [], "systems.json", ["car.lob"], 1800),
]
NAMES = [s[0] for s in STAGES]
# the stages that hold studies (FEM, beam, topology): off unless --studies
# (fs_studies); `--check` reruns these on their saved projects
STUDY_STAGES = ("frame", "corner", "accumulator", "controls", "aero")
UNCHECKED = "unchecked (studies not run)"


def local_imports(path, seen=None):
    """The generator modules `path` imports, followed recursively (modules
    in this directory and generators/chassis)."""
    seen = set() if seen is None else seen
    if path in seen:
        return seen
    seen.add(path)
    tree = ast.parse(open(path).read(), path)
    for node in ast.walk(tree):
        names = []
        if isinstance(node, ast.Import):
            names = [a.name for a in node.names]
        elif isinstance(node, ast.ImportFrom) and node.module:
            names = [node.module]
        for n in names:
            for base in (HERE, os.path.join(ROOT, "generators", "chassis"),
                         os.path.join(ROOT, "generators")):
                f = os.path.join(base, n.split(".")[0] + ".py")
                if os.path.exists(f):
                    local_imports(f, seen)
                    break
    return seen


def static_inputs(script):
    """What a stage may read, by its source alone: every module its import
    statements reach (function-level ones too), the JSON beside them and
    the snapshots. An over-estimate: fs_hardpoints imports fs_aero inside
    a function, so every stage lands on fs_aero. Used only for a stage no
    traced run has recorded."""
    files = sorted(local_imports(os.path.join(HERE, script)))
    files += sorted(glob.glob(os.path.join(HERE, "*.json")))
    files += sorted(glob.glob(os.path.join(HERE, "snapshots", "*.json")))
    return [os.path.relpath(f, ROOT) for f in files]


def _sha(rel):
    p = os.path.join(ROOT, rel)
    if not os.path.exists(p):
        return "missing"
    return hashlib.sha256(open(p, "rb").read()).hexdigest()


def projects_digest(projects):
    """The stage projects a stage opens, by each file's size and mtime."""
    h = hashlib.sha256()
    for p in projects:
        for f in sorted(glob.glob(os.path.join(OUT, p, "**"),
                                  recursive=True)):
            if os.path.isfile(f) and "/.git/" not in f:
                # by its path inside scratch/fs_ev, so a checkout copied
                # whole (a worktree, cp -a) keeps its keys
                st = os.stat(f)
                h.update(f"{os.path.relpath(f, OUT)}{st.st_size}"
                         f"{st.st_mtime_ns}".encode())
    return h.hexdigest()


def stage_key(script, projects, inputs=None, hashes=None, proj=None):
    """(key, input files). `inputs` are the files a traced run recorded
    (None: the static closure); `hashes` their contents as that run read
    them (None: as they are now); `proj` the projects' digest (None: as
    they are now)."""
    h = hashlib.sha256()
    files = list(inputs) if inputs is not None else static_inputs(script)
    for f in files:
        h.update(f.encode())
        if inputs is None:
            # the static key, as build.py has always hashed it
            h.update(open(os.path.join(ROOT, f), "rb").read())
        else:
            h.update((hashes or {}).get(f, _sha(f)).encode())
    if inputs is None:
        # the static key's own form (keys written before the trace)
        for p in projects:
            for f in sorted(glob.glob(os.path.join(OUT, p, "**"),
                                      recursive=True)):
                if os.path.isfile(f) and "/.git/" not in f:
                    st = os.stat(f)
                    h.update(f"{os.path.relpath(f, OUT)}{st.st_size}"
                             f"{st.st_mtime_ns}".encode())
    else:
        h.update((proj if proj is not None else
                  projects_digest(projects)).encode())
    return h.hexdigest()[:16], files


def current_key(entry, script, projects):
    """The key the stage's inputs have now, in the form its stored entry
    was made: a traced run's inputs, or the static closure."""
    if isinstance(entry, dict) and entry.get("inputs") is not None:
        return stage_key(script, projects, entry["inputs"])
    return stage_key(script, projects)


def stored_key(entry):
    return entry.get("key") if isinstance(entry, dict) else entry


# ---------------------------------------------------------------------------
# a stage run under a trace: what it loaded and read of generators/
GEN = os.path.join(ROOT, "generators")


def _gen_rel(path):
    """`path` as a generators/ file relative to ROOT, or None. A compiled
    module (__pycache__/x.cpython-NN.pyc) counts as its source."""
    try:
        p = os.path.realpath(os.fspath(path))
    except TypeError:
        return None
    if os.path.dirname(p) == OUT and p.endswith(".json"):
        # another stage's receipt read as data (fs_car_mass reads
        # aero.json's laid-up masses): an input like a module
        return os.path.relpath(p, ROOT) if os.path.isfile(p) else None
    if not p.startswith(GEN + os.sep):
        return None
    d, b = os.path.split(p)
    if os.path.basename(d) == "__pycache__" and b.endswith(".pyc"):
        p = os.path.join(os.path.dirname(d), b.split(".")[0] + ".py")
    if not os.path.isfile(p):
        return None
    return os.path.relpath(p, ROOT)


def trace_stage(record, script, argv):
    """Run `script` as __main__ with `argv` and write to `record` every
    generators/ file it imported or opened for reading (not what it
    wrote), each with its content's hash as the run read it. A file
    edited while the stage ran is recorded as such, so the next build
    finds the stage stale rather than built from the new text."""
    import runpy
    t_start = time.time()
    read, written = set(), set()

    def hook(event, args):
        if event != "open" or not args or args[0] is None or \
                isinstance(args[0], int):
            return
        mode = args[1] if len(args) > 1 else "r"
        rel = _gen_rel(args[0])
        if rel is None:
            return
        flags = args[2] if len(args) > 2 else 0
        if (isinstance(mode, str) and any(c in mode for c in "wax+")) or \
                (mode is None and flags & (os.O_WRONLY | os.O_RDWR)):
            written.add(rel)
        else:
            read.add(rel)

    def dump():
        used = set(read)
        for m in list(sys.modules.values()):
            rel = _gen_rel(getattr(m, "__file__", None) or "")
            if rel:
                used.add(rel)
        used.add(os.path.relpath(os.path.join(HERE, script), ROOT))
        used -= written
        # a receipt is an input only when an EARLIER stage writes it: its
        # own (read for the previous run's numbers) and a later stage's
        # (fs_laptime reads car.json) would make the stage stale after
        # every build
        k = [i for i, s_ in enumerate(STAGES) if s_[1] == script]
        later = [s_[3] for s_ in STAGES[k[0]:]] if k else []
        for r_ in later:
            used.discard(os.path.relpath(os.path.join(OUT, r_), ROOT))
        used = {u for u in used if not (u.startswith("scratch/") and
                                        os.path.basename(u) not in
                                        [s_[3] for s_ in STAGES])}
        # the runner is no input of what it runs
        used.discard(os.path.relpath(os.path.abspath(__file__), ROOT))
        hashes = {}
        for rel in sorted(used):
            p = os.path.join(ROOT, rel)
            hashes[rel] = "edited during the run" if \
                os.path.getmtime(p) > t_start else _sha(rel)
        json.dump({"script": script, "inputs": sorted(used),
                   "hashes": hashes, "written": sorted(written)},
                  open(record, "w"), indent=1)

    sys.addaudithook(hook)
    sys.argv = [os.path.join(HERE, script)] + argv
    sys.path.insert(0, HERE)
    try:
        runpy.run_path(os.path.join(HERE, script), run_name="__main__")
    finally:
        # here, not at exit: a stage that hangs joining a thread after its
        # receipt (stage_aero, once) is stopped before atexit runs
        dump()


def trace_record(name):
    return os.path.join(OUT, "cache", f"trace_{name}.json")


def run_stage(name, script, extra, port, cap, receipt):
    """Run one stage; (rc, wall s, log, note). A stage that has written its
    receipt and printed its `receipt:` line but does not exit within a
    minute is stopped and counted as done (stage_aero has hung at exit
    once, after its receipt, with one thread left), and says so."""
    log = os.path.join(OUT, f"stage_{name}.log")
    record = trace_record(name)
    if os.path.exists(record):
        os.remove(record)
    cmd = [sys.executable, os.path.abspath(__file__), "--trace-stage",
           record, script, "--port", str(port)] + extra
    t = time.time()
    note = None
    with open(log, "w") as fh:
        p = subprocess.Popen(cmd, cwd=ROOT, stdout=fh,
                             stderr=subprocess.STDOUT)
        done_at = None
        while True:
            try:
                rc = p.wait(timeout=5)
                break
            except subprocess.TimeoutExpired:
                pass
            if time.time() - t > cap:
                p.kill()
                p.wait()
                rc = "timeout"
                break
            if done_at is None and os.path.exists(receipt) and \
                    os.path.getmtime(receipt) > t and \
                    "receipt:" in open(log).read():
                done_at = time.time()
            if done_at is not None and time.time() - done_at > 60:
                p.kill()
                p.wait()
                rc = 0
                note = "wrote its receipt, then did not exit: stopped"
                break
    return rc, round(time.time() - t, 1), os.path.relpath(log, ROOT), note


# ---------------------------------------------------------------------------
# the rules report
def _load(name):
    p = os.path.join(OUT, name)
    return json.load(open(p)) if os.path.exists(p) else {}


def _req_rows(rec, stage):
    """Requirement rows that name a rule id: (rule id, row)."""
    import re
    out = []
    pat = re.compile(r"\b((?:T|EV|IN|D|A) \d+(?:\.\d+)+[a-z]?)\b")
    rows = list(rec.get("requirements") or [])
    for ax in (rec.get("corner") or {}).values():
        rows += ax.get("requirements") or []
    for r in rows:
        nm = r.get("name") or ""
        for m in pat.findall(nm):
            out.append((m, {"stage": stage, "name": nm,
                            "state": r.get("state"),
                            "value": r.get("value")}))
    return out


# who owns what is not checked by any receipt (the plan's phases)
OWNER_IF_UNCHECKED = {
    "T 3.10.5": "documentation (SES): not checkable in CAD",
    "SES": "documentation (SES): not checkable in CAD",
}


def rules_report():
    import fs_rules as R
    recs = {s: _load(f"{s}.json") for s in NAMES}
    rows = {r.id: {"id": r.id, "summary": r.summary, "kind": r.kind,
                   "module": r.module, "evidence": []} for r in R.RULES}
    extra = {}
    for stage, rec in recs.items():
        for r in rec.get("rules") or []:
            e = {"stage": stage, "result": r.get("result"),
                 "value": r.get("value"), "note": r.get("note"),
                 "by": r.get("module")}
            if r["id"] in rows:
                rows[r["id"]]["evidence"].append(e)
            else:
                extra.setdefault(r["id"], {"id": r["id"], "summary":
                                           r.get("summary"), "evidence": []}
                                 )["evidence"].append(e)
        for r in rec.get("extra_rules") or []:
            res = r.get("result", "")
            e = {"stage": stage, "result": res if isinstance(res, str) and
                 res in ("pass", "FAIL", UNCHECKED) else
                 ("FAIL" if str(res).lower() == "fail" else
                  "not checked" if "not" in str(res) else str(res)),
                 "value": r.get("value"), "note": r.get("how") or str(res)}
            tgt = rows if r["id"] in rows else extra
            tgt.setdefault(r["id"], {"id": r["id"], "summary":
                                     r.get("summary"), "evidence": []})
            tgt[r["id"]]["evidence"].append(e)
        for k, v in (rec.get("extra_checks") or {}).items():
            e = {"stage": stage, "result": "pass" if v.get("pass") else
                 "FAIL", "value": {kk: vv for kk, vv in v.items()
                                   if kk not in ("rows",)}, "note": ""}
            tgt = rows if k in rows else extra
            tgt.setdefault(k, {"id": k, "summary": None, "evidence": []})
            tgt[k]["evidence"].append(e)
        for rid, row in _req_rows(rec, stage):
            e = {"stage": stage, "result": "pass" if row["state"] == "pass"
                 else ("FAIL" if row["state"] == "fail" else
                       UNCHECKED if row["state"] == UNCHECKED else
                       str(row["state"])), "value": row["value"],
                 "note": "app requirement: " + row["name"]}
            if "negative control" in row["name"] or "(control" in \
                    row["name"]:
                continue
            # a requirement naming a rule's parent (T 2.1.3, T 8.2) is
            # evidence for each fs_rules row under it
            under = [k for k in rows if k.startswith(rid) and
                     k[len(rid):len(rid) + 1] in ("", ".", "a", "b", "c")]
            if rid not in rows and under and rid not in ("T 4.3",):
                for k in under:
                    rows[k]["evidence"].append(e)
                continue
            tgt = rows if rid in rows else extra
            tgt.setdefault(rid, {"id": rid, "summary": None,
                                 "evidence": []})
            tgt[rid]["evidence"].append(e)
    # the car's own
    car = recs.get("car") or {}
    if car.get("ground_clearance"):
        gc = car["ground_clearance"]
        # the car's own first: the rule reads "any portion of the vehicle"
        # (the frame's row is one portion of it)
        rows["T 2.2.1"]["evidence"].insert(0, {
            "stage": "car", "result": "pass" if gc["pass"] else "FAIL",
            "value": {"lowest_non_tire_mm": gc["lowest_non_tire_mm"],
                      "part": gc["part"]},
            "note": "the whole car, static with driver (app world bounds)"})
    # decide each row
    for r in list(rows.values()) + list(extra.values()):
        res = [e["result"] for e in r["evidence"]]
        if any(x == "FAIL" for x in res):
            r["status"] = "fail"
        elif any(x == UNCHECKED for x in res):
            # a study-backed row whose study was not run: never pass
            r["status"] = UNCHECKED
            r["why"] = "its study was not run and has no matching cache"
        elif any(x == "pass" for x in res):
            r["status"] = "pass"
        elif r.get("kind") == "doc" or r["id"] in OWNER_IF_UNCHECKED:
            r["status"] = "not checkable by the app"
            r["why"] = OWNER_IF_UNCHECKED.get(r["id"], "documentation only")
        else:
            r["status"] = "not checked"
            notes = [e.get("note") for e in r["evidence"] if e.get("note")]
            r["why"] = "; ".join(n for n in notes if n) or \
                "no receipt reports it"
        r["proved_by"] = sorted({e["stage"] for e in r["evidence"]
                                 if e["result"] == "pass"})
    tot = {}
    for r in rows.values():
        tot[r["status"]] = tot.get(r["status"], 0) + 1
    rep = {"rules_edition": R.RULES and "FS Rules 2027 v1.1",
           "fs_rules_rows": len(rows), "totals": tot,
           "extra_rules_totals": {s: sum(1 for r in extra.values()
                                         if r["status"] == s)
                                  for s in {r["status"] for r in
                                            extra.values()}},
           "rules": list(rows.values()), "extra_rules": list(extra.values())}
    json.dump(rep, open(os.path.join(OUT, "rules_report.json"), "w"),
              indent=1, default=str)
    write_md(rep)
    return rep


def _short(v, n=110):
    s = json.dumps(v, default=str) if not isinstance(v, str) else v
    return s if len(s) <= n else s[:n - 1] + "…"


def write_md(rep):
    L = ["# Formula Student EV: the rules report", "",
         f"FS Rules 2027 v1.1. Generated by generators/fs_ev/build.py from "
         f"every stage's receipt in scratch/fs_ev/. {rep['fs_rules_rows']} "
         f"rules carried by fs_rules.py: " + ", ".join(
             f"{v} {k}" for k, v in sorted(rep["totals"].items())) + ".", "",
         "A rule passes when a receipt proves it and none fails it; the "
         "proof is the stage and the value. Several rows of one rule (a "
         "load case per direction, a clearance per part) are summarised by "
         "the first passing one.", "",
         "| rule | status | proved by | value | note |",
         "|---|---|---|---|---|"]
    for r in rep["rules"]:
        ev = [e for e in r["evidence"] if e["result"] in ("pass", "FAIL")]
        e0 = next((e for e in ev if e["result"] == "FAIL"), ev[0] if ev
                  else None)
        L.append("| {} | {} | {} | {} | {} |".format(
            r["id"], r["status"], ", ".join(r["proved_by"]) or "-",
            _short(e0["value"]) if e0 else "-",
            _short(r.get("why") or (e0 or {}).get("note") or "", 90)
            .replace("|", "/")))
    L += ["", "## Rules checked by a stage that fs_rules.py does not carry",
          "", "| rule | status | stage | value | note |", "|---|---|---|---|"
          "---|"]
    for r in sorted(rep["extra_rules"], key=lambda r: r["id"]):
        ev = r["evidence"]
        e0 = next((e for e in ev if e["result"] == "FAIL"), ev[0] if ev
                  else None)
        L.append("| {} | {} | {} | {} | {} |".format(
            r["id"], r["status"], ", ".join(sorted({e["stage"] for e in ev})),
            _short(e0["value"]) if e0 else "-",
            _short((r.get("summary") or "") + " " + ((e0 or {}).get("note")
                                                     or ""), 90)
            .replace("|", "/")))
    open(os.path.join(OUT, "rules_report.md"), "w").write("\n".join(L) +
                                                          "\n")


# ---------------------------------------------------------------------------
def headline(name, rec):
    if name == "frame":
        return {"frame_kg": rec.get("mass", {}).get("frame_with_tabs_kg"),
                "torsion_nm_per_deg": rec.get("torsion", {}).get(
                    "stiffness_nm_per_deg")}
    if name == "suspension":
        return rec.get("requirements_summary")
    if name == "accumulator":
        return {"kg": rec.get("mass", {}).get("accumulator_kg")}
    if name == "equipment":
        return {"kg": {k: v.get("mass_kg") for k, v in
                       (rec.get("mass") or {}).items()},
                "rules_failing": [r["id"] for r in rec.get("rules") or []
                                  if r.get("result") == "FAIL"]}
    if name == "systems":
        return {"sources": rec.get("sources", {}).get("by_source"),
                "attachment_held": rec.get("attachment", {}).get("held"),
                "attachment_checked": rec.get("attachment", {}).get(
                    "checked"),
                "zones_pass": rec.get("zones", {}).get("all_pass")}
    if name == "car":
        m = rec.get("mass", {})
        return {"mass_kg": m.get("without_driver", {}).get("mass_kg"),
                "with_driver_kg": m.get("with_driver", {}).get("mass_kg"),
                "cog_mm": m.get("with_driver", {}).get("cog_mm"),
                "front_pct": rec.get("splits", {}).get("front_pct")}
    return {"total_wall_s": rec.get("total_wall_s")}


def main():
    if len(sys.argv) > 1 and sys.argv[1] == "--trace-stage":
        # build.py --trace-stage RECORD SCRIPT ARGS...: how run_stage
        # starts a stage, so its key follows what it really read
        trace_stage(sys.argv[2], sys.argv[3], sys.argv[4:])
        return
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int)
    ap.add_argument("--only", help="comma list of stages (or 'report')")
    ap.add_argument("--force", default="", help="comma list: run anyway")
    ap.add_argument("--studies", action="store_true",
                    help="solve the stages' studies (off by default: a "
                    "study whose cache still matches is reported cached, "
                    "the rest unchecked); a stage last run without them "
                    "runs again with them")
    ap.add_argument("--check", action="store_true",
                    help="each stage that holds studies solves every "
                    "study again (no cached result) and runs its checks "
                    "against its project")
    ap.add_argument("--recompute", action="store_true",
                    help="with --studies: every study stage runs and solves "
                    "each study again, no cached result reused")
    ap.add_argument("--dry-run", action="store_true",
                    help="run nothing: say which stages are fresh and which "
                    "would run, and write the report from the receipts")
    args = ap.parse_args()
    only = args.only.split(",") if args.only else NAMES + ["report"]
    for s in only:
        if s not in NAMES + ["report"]:
            raise SystemExit(f"no stage {s!r}; the stages: "
                             + ", ".join(NAMES) + ", report")
    force = [s for s in args.force.split(",") if s]
    if force == ["all"]:
        force = list(NAMES)
    if args.recompute and not args.studies:
        raise SystemExit("--recompute solves the studies again: with "
                         "--studies")
    if args.recompute:
        force += [s for s in STUDY_STAGES if s not in force]
    keys = json.load(open(KEYS)) if os.path.exists(KEYS) else {}
    summary = {"stages": [], "rules_edition": "FS Rules 2027 v1.1"}
    t0 = time.time()
    for name, script, extra, receipt, projects, cap in STAGES:
        if name not in only:
            continue
        key, files = current_key(keys.get(name), script, projects)
        rp = os.path.join(OUT, receipt)
        row = {"stage": name, "key": key, "receipt":
               os.path.relpath(rp, ROOT), "inputs": len(files),
               "inputs_from": "its last traced run" if isinstance(
                   keys.get(name), dict) else "its static import closure"}
        entry = keys.get(name)
        had_studies = isinstance(entry, dict) and entry.get("studies")
        want_studies = args.studies or args.check
        stage_extra = list(extra)
        if want_studies and name in STUDY_STAGES:
            stage_extra.append("--studies")
            if args.recompute:
                stage_extra.append("--recompute")
        if args.check:
            if name not in STUDY_STAGES:
                row["ran"] = False
                row["why"] = "--check: no studies"
                summary["stages"].append(row)
                continue
            stage_extra.append("--check")
        if not args.check and stored_key(entry) == key and \
                os.path.exists(rp) and name not in force and not (
                    want_studies and name in STUDY_STAGES and
                    not had_studies):
            row["ran"] = False
            row["why"] = "inputs unchanged since its last run" + (
                "" if name not in STUDY_STAGES else
                (" (its studies solved then)" if had_studies else
                 " (its studies not run: build.py --studies or --check)"))
        elif name not in keys and os.path.exists(rp) and \
                name not in force and os.path.getmtime(rp) >= max(
                    os.path.getmtime(os.path.join(ROOT, f)) for f in files):
            # first build.py run over a stage someone ran by hand: its
            # receipt is newer than everything it is built from
            row["ran"] = False
            row["why"] = "receipt newer than every input (adopted)"
            keys[name] = key
        elif args.dry_run:
            rmt = os.path.getmtime(rp) if os.path.exists(rp) else 0.0
            row["ran"] = False
            row["why"] = "STALE: built from inputs that changed since its " \
                "receipt; not run (--dry-run)"
            row["newer_than_receipt"] = [
                f for f in files if not os.path.exists(
                    os.path.join(ROOT, f)) or os.path.getmtime(
                        os.path.join(ROOT, f)) > rmt]
        else:
            if args.port is None:
                raise SystemExit(f"{name} must run (its inputs changed): "
                                 "pass --port")
            print(f"== {name}: running {script}", flush=True)
            # the projects as the stage STARTS; its generator inputs are
            # hashed by the trace as it read them: an edit made while it
            # runs leaves it stale, not recorded as built
            proj_at_start = projects_digest(projects)
            static_at_start = stage_key(script, projects)[0]
            rc, wall, log, note = run_stage(name, script, stage_extra,
                                            args.port, cap, rp)
            row.update({"ran": True, "rc": rc, "wall_s": wall, "log": log})
            if note:
                row["note"] = note
            if rc != 0:
                summary["stages"].append(row)
                summary["failed"] = name
                json.dump(summary, open(os.path.join(OUT, "fs_ev.json"),
                                        "w"), indent=1, default=str)
                raise SystemExit(f"{name} failed ({rc}); log: {log}")
            tr = trace_record(name)
            if os.path.exists(tr):
                t = json.load(open(tr))
                k, _ = stage_key(script, projects, t["inputs"], t["hashes"],
                                 proj_at_start)
                keys[name] = {"key": k, "inputs": t["inputs"],
                              "studies": bool(want_studies and
                                              name in STUDY_STAGES)}
                row["inputs"] = len(t["inputs"])
                row["inputs_from"] = "this run's trace"
            else:
                # stopped before the trace was written: the static key
                keys[name] = static_at_start
            os.makedirs(os.path.dirname(KEYS), exist_ok=True)
            json.dump(keys, open(KEYS, "w"), indent=1)
        rec = _load(receipt)
        row["receipt_wall_s"] = rec.get("total_wall_s") or rec.get(
            "total_s")
        row["headline"] = headline(name, rec)
        print(f"   {name}: {'ran' if row['ran'] else 'reused'} "
              f"({row.get('why', row.get('wall_s'))})", flush=True)
        summary["stages"].append(row)
    os.makedirs(os.path.dirname(KEYS), exist_ok=True)
    json.dump(keys, open(KEYS, "w"), indent=1)
    if "report" in only:
        rep = rules_report()
        summary["rules_report"] = {"md": "scratch/fs_ev/rules_report.md",
                                   "json": "scratch/fs_ev/rules_report.json",
                                   "totals": rep["totals"],
                                   "extra_rules": rep["extra_rules_totals"]}
        print("rules:", rep["totals"], "extra:", rep["extra_rules_totals"])
    car = _load("car.json")
    if car:
        summary["targets"] = car.get("targets")
    summary["wall_s"] = round(time.time() - t0, 1)
    old = _load("fs_ev.json")
    if args.only and old.get("stages"):
        # a partial run keeps the other stages' rows
        mine = {r["stage"] for r in summary["stages"]}
        summary["stages"] = [r for r in old["stages"] if r["stage"] not in
                             mine] + summary["stages"]
        summary["stages"].sort(key=lambda r: NAMES.index(r["stage"]))
    json.dump(summary, open(os.path.join(OUT, "fs_ev.json"), "w"),
              indent=1, default=str)
    print("receipt: scratch/fs_ev/fs_ev.json")


if __name__ == "__main__":
    main()
