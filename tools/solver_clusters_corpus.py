#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Solve every assembly of a corpus of projects in one headless instance,
optionally running their motion studies, with the solver's shadow comparison
and trace on (tools/solver_clusters_diff.py reads what they write).

    tools/solver_clusters_corpus.py --out DIR [--motion REGEX] [--clusters]
        [--no-shadow] [--binary build/lobole] PROJECT...

PROJECT is a .lob directory, a .json project or a directory searched for
both. Writes DIR/shadow.jsonl, DIR/trace.jsonl and DIR/runs.json (each
assembly's solve and each study's wall time). The instance runs in its own
systemd scope capped at 8 GB, with a scratch state and config directory, and
is stopped by its pid on exit.
"""
import argparse
import json
import os
import pathlib
import re
import sys
import time

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "python"))
sys.path.insert(0, str(ROOT / "tests"))
from smoke_app import Scope, launch  # noqa: E402


def projects(paths):
    """Each PATH is a project, or a directory whose entries are."""
    for p in paths:
        p = pathlib.Path(p)
        if p.suffix in (".lob", ".json", ".dsgn"):
            yield p
        elif p.is_dir():
            for q in sorted(p.iterdir()):
                if q.suffix in (".lob", ".dsgn") or (
                        q.suffix == ".json" and q.is_file()
                        and not q.name.endswith(".expect.json")):
                    yield q


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("projects", nargs="+")
    ap.add_argument("--out", required=True)
    ap.add_argument("--binary", default=str(ROOT / "build" / "lobole"))
    ap.add_argument("--motion", help="run motion studies whose name matches")
    ap.add_argument("--assembly", help="only assemblies whose name matches")
    ap.add_argument("--clusters", action="store_true",
                    help="the instance's own solves use rigid clusters")
    ap.add_argument("--no-shadow", action="store_true")
    ap.add_argument("--no-trace", action="store_true")
    ap.add_argument("--timeout", type=float, default=1800)
    a = ap.parse_args()
    out = pathlib.Path(a.out).resolve()
    out.mkdir(parents=True, exist_ok=True)
    env = dict(os.environ)
    env.pop("XDG_CONFIG_HOME", None)
    env.pop("XDG_STATE_HOME", None)
    if not a.no_shadow:
        env["LOBOLE_SOLVER_SHADOW"] = str(out / "shadow.jsonl")
    if not a.no_trace:
        env["LOBOLE_SOLVER_TRACE"] = str(out / "trace.jsonl")
    env["LOBOLE_SOLVER_CLUSTERS"] = "1" if a.clusters else "0"
    env["LOBOLE_WATCHDOG_S"] = "0"
    runs = []
    unit = f"lobole-clusters-{os.getpid()}"
    with launch(a.binary, env=env, timeout=60,
                scope=Scope(unit, "8G")) as app:
        d = app.client
        # Not strict: solve_assembly can answer `failing_routes`, which its
        # row does not declare (a separate bug), and a corpus must not stop.
        d.strict = False
        for proj in projects(a.projects):
            rec = {"project": str(proj), "assemblies": []}
            runs.append(rec)
            t = time.time()
            try:
                d.request("open_project", {"path": str(proj)},
                          timeout=a.timeout)
            except Exception as e:  # a corpus file the app refuses
                rec["error"] = str(e)[:300]
                print(f"{proj}: open failed: {rec['error']}", flush=True)
                continue
            rec["open_s"] = round(time.time() - t, 2)
            tabs = [p for p in d.call("list_parts")["parts"]
                    if p.get("type") == "assembly"]
            for tab in tabs:
                if a.assembly and not re.search(a.assembly, tab["name"]):
                    continue
                arec = {"name": tab["name"]}
                rec["assemblies"].append(arec)
                try:
                    d.call("set_active_part", part=tab["name"])
                    t = time.time()
                    r = d.request("solve_assembly", {}, timeout=a.timeout)
                    arec["solve_s"] = round(time.time() - t, 3)
                    arec["mates"] = len(r.get("mates", []))
                    arec["errored"] = r.get("errored_mates")
                    arec["loop_mates"] = r.get("loop_mates", 0)
                    arec["dof"] = r.get("dof")
                except Exception as e:
                    arec["error"] = str(e)[:300]
                    continue
                if not a.motion:
                    continue
                studies = d.request("list_motion_studies", {},
                                    timeout=a.timeout).get("studies", [])
                for st in studies:
                    if not re.search(a.motion, st["name"]):
                        continue
                    t = time.time()
                    try:
                        rs = d.request("run_motion_study",
                                       {"study": st["id"]},
                                       timeout=a.timeout)
                        n = len(rs.get("samples", []))
                        unsolved = sum(1 for s in rs.get("samples", [])
                                       if not s.get("solved", True))
                        arec.setdefault("studies", []).append(
                            {"name": st["name"], "samples": n,
                             "unsolved": unsolved,
                             "run_s": round(time.time() - t, 3)})
                    except Exception as e:
                        arec.setdefault("studies", []).append(
                            {"name": st["name"], "error": str(e)[:300]})
                print(f"{proj.name}/{tab['name']}: "
                      f"{json.dumps(arec.get('studies', []))}", flush=True)
            print(f"{proj}: {len(rec['assemblies'])} assemblies", flush=True)
            # Leave nothing dirty for the next open to ask about.
            try:
                d.call("new_project")
            except Exception:
                pass
    (out / "runs.json").write_text(json.dumps(runs, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
