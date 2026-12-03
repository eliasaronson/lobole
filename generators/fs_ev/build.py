# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""The Formula Student EV, every stage in order, and the rules report.

    tools/nix-run 'python3 generators/fs_ev/build.py --port <port>'
    tools/nix-run 'python3 generators/fs_ev/build.py --port <port> --only car'
    tools/nix-run 'python3 generators/fs_ev/build.py --only report'

Runs frame, suspension, corner, accumulator, controls, aero and car, each
its own script (stage_*.py) against one app instance. A stage runs only
when something it is built from changed since its last run: its key is a
hash of the generator modules it imports (followed through the imports), the
JSON beside them and the projects of the stages before it. An unchanged
stage keeps its receipt; each stage also caches its own studies, so a stage
that does run re-solves only what moved. `--force STAGE` runs one anyway.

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
    # the systems are built in the car (fs_car.build_systems); this stage
    # checks them there: sources, attachment, the rules' zones, the TSAL
    ("systems", "stage_systems.py", [], "systems.json", ["car.lob"], 1800),
]
NAMES = [s[0] for s in STAGES]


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


def stage_key(script, projects):
    h = hashlib.sha256()
    files = sorted(local_imports(os.path.join(HERE, script)))
    files += sorted(glob.glob(os.path.join(HERE, "*.json")))
    # the snapshots one stage writes for another (fs_snapshots)
    files += sorted(glob.glob(os.path.join(HERE, "snapshots", "*.json")))
    for f in files:
        h.update(os.path.relpath(f, ROOT).encode())
        h.update(open(f, "rb").read())
    for p in projects:
        for f in sorted(glob.glob(os.path.join(OUT, p, "**"),
                                  recursive=True)):
            if os.path.isfile(f) and "/.git/" not in f:
                # by its path inside scratch/fs_ev, so a checkout copied
                # whole (a worktree, cp -a) keeps its keys
                st = os.stat(f)
                h.update(f"{os.path.relpath(f, OUT)}{st.st_size}"
                         f"{st.st_mtime_ns}".encode())
    return h.hexdigest()[:16], [os.path.relpath(f, ROOT) for f in files]


def run_stage(name, script, extra, port, cap, receipt):
    """Run one stage; (rc, wall s, log, note). A stage that has written its
    receipt and printed its `receipt:` line but does not exit within a
    minute is stopped and counted as done (stage_aero has hung at exit
    once, after its receipt, with one thread left), and says so."""
    log = os.path.join(OUT, f"stage_{name}.log")
    cmd = [sys.executable, os.path.join(HERE, script), "--port", str(port)] \
        + extra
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
                 res in ("pass", "FAIL") else ("not checked" if "not" in
                                               str(res) else str(res)),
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
        rows["T 2.2.1"]["evidence"].append({
            "stage": "car", "result": "pass" if gc["pass"] else "FAIL",
            "value": {"lowest_non_tire_mm": gc["lowest_non_tire_mm"],
                      "part": gc["part"]},
            "note": "the whole car, static with driver (app world bounds)"})
    if car.get("tilt"):
        t = car["tilt"]
        extra["T 2.9.3"] = {"id": "T 2.9.3", "summary": "60 deg tilt: no "
                            "wheel lifts (not in fs_rules)", "evidence": [{
                                "stage": "car", "result": "pass" if
                                t["pass"] else "FAIL",
                                "value": {"h_cog_mm": t["h_cog_mm"],
                                          "limit_mm": t["limit_mm"]},
                                "note": t["criterion"]}]}
    # decide each row
    for r in list(rows.values()) + list(extra.values()):
        res = [e["result"] for e in r["evidence"]]
        if any(x == "FAIL" for x in res):
            r["status"] = "fail"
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
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int)
    ap.add_argument("--only", help="comma list of stages (or 'report')")
    ap.add_argument("--force", default="", help="comma list: run anyway")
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
    keys = json.load(open(KEYS)) if os.path.exists(KEYS) else {}
    summary = {"stages": [], "rules_edition": "FS Rules 2027 v1.1"}
    t0 = time.time()
    for name, script, extra, receipt, projects, cap in STAGES:
        if name not in only:
            continue
        key, files = stage_key(script, projects)
        rp = os.path.join(OUT, receipt)
        row = {"stage": name, "key": key, "receipt":
               os.path.relpath(rp, ROOT)}
        if keys.get(name) == key and os.path.exists(rp) and \
                name not in force:
            row["ran"] = False
            row["why"] = "inputs unchanged since its last run"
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
                f for f in files if os.path.getmtime(os.path.join(ROOT, f))
                > rmt]
        else:
            if args.port is None:
                raise SystemExit(f"{name} must run (its inputs changed): "
                                 "pass --port")
            print(f"== {name}: running {script}", flush=True)
            # the key of the inputs as the stage STARTS: an edit made while
            # it runs leaves it stale, not recorded as built
            key_at_start = key
            rc, wall, log, note = run_stage(name, script, extra, args.port,
                                            cap, rp)
            row.update({"ran": True, "rc": rc, "wall_s": wall, "log": log})
            if note:
                row["note"] = note
            if rc != 0:
                summary["stages"].append(row)
                summary["failed"] = name
                json.dump(summary, open(os.path.join(OUT, "fs_ev.json"),
                                        "w"), indent=1, default=str)
                raise SystemExit(f"{name} failed ({rc}); log: {log}")
            keys[name] = key_at_start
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
