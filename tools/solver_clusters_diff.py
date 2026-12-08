#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Summarise the rigid-cluster solve's shadow log and the solver trace.

The app writes one JSON line per solve when LOBOLE_SOLVER_SHADOW names a
file: the solve run twice on copies, rigid clusters off and on
(src/core/AssemblySolve.cpp, ShadowCompare), with the largest occurrence
translation and rotation between the two, every mate whose status differs,
and both timings. With LOBOLE_SOLVER_TRACE naming a file it writes one line
per solve that had a loop: its components, their unknowns and rows, cuts,
iterations and time.

    tools/solver_clusters_diff.py SHADOW.jsonl [--trace TRACE.jsonl]
        [--tol-mm 1e-6] [--tol-rad 1e-9] [--json]

Exits 1 when any solve differs past the tolerances or in a mate's status,
so a corpus run can gate on it.
"""
import argparse
import collections
import json
import sys


def read(path):
    out = []
    with open(path) as fh:
        for line in fh:
            line = line.strip()
            if not line.startswith("{"):
                continue
            try:
                out.append(json.loads(line))
            except json.JSONDecodeError:
                pass  # a line cut off by a crash: counted as nothing
    return out


def summarise_shadow(rows, tol_mm, tol_rad):
    s = {"solves": len(rows), "differing": 0, "status_differing": 0,
         "max_dt_mm": 0.0, "max_dr_rad": 0.0, "max_dvalue": 0.0,
         "ms_off": 0.0, "ms_on": 0.0, "report_only": collections.Counter(),
         "diffs": collections.Counter(), "worst": []}
    for r in rows:
        s["ms_off"] += r["ms"][0]
        s["ms_on"] += r["ms"][1]
        s["max_dt_mm"] = max(s["max_dt_mm"], r["max_dt_mm"])
        s["max_dr_rad"] = max(s["max_dr_rad"], r["max_dr_rad"])
        s["max_dvalue"] = max(s["max_dvalue"], r["max_dvalue"])
        moved = r["max_dt_mm"] > tol_mm or r["max_dr_rad"] > tol_rad
        if moved or r["status_diffs"]:
            s["differing"] += 1
            s["worst"].append(r)
        if r["status_diffs"]:
            s["status_differing"] += 1
            for d in r["diffs"]:
                key = (d.get("mate") or d.get("inner"), d["off"][:90],
                       d["on"][:90])
                s["diffs"][key] += 1
        for k in ("dof", "loops_closed", "errored", "redundant", "loop_mates"):
            if r[k][0] != r[k][1]:
                s["report_only"][k] += 1
    s["worst"].sort(key=lambda r: (-len(r["diffs"]), -r["max_dt_mm"]))
    s["worst"] = s["worst"][:10]
    return s


def summarise_trace(rows):
    by = {0: [], 1: []}
    for r in rows:
        by[r["clusters"]].append(r)
    out = {}
    for k, rs in by.items():
        if not rs:
            continue
        comps = [c for r in rs for c in r["components"]]
        biggest = max(comps, key=lambda c: c["cols"] + c["rows"],
                      default=None)
        out["on" if k else "off"] = {
            "solves": len(rs),
            "components_per_solve_max": max(len(r["components"]) for r in rs),
            "cut_max": max(r["cut"] for r in rs),
            "in_cluster_max": max(r["in_cluster"] for r in rs),
            "loop_ms_total": round(sum(r["loop_ms"] for r in rs), 1),
            "total_ms_total": round(sum(r["total_ms"] for r in rs), 1),
            "iters_max": max((c["iters"] for c in comps), default=0),
            "biggest_component": biggest,
        }
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("shadow", nargs="?")
    ap.add_argument("--trace")
    ap.add_argument("--tol-mm", type=float, default=1e-6)
    ap.add_argument("--tol-rad", type=float, default=1e-9)
    ap.add_argument("--json", action="store_true")
    a = ap.parse_args()
    report = {}
    bad = False
    if a.shadow:
        s = summarise_shadow(read(a.shadow), a.tol_mm, a.tol_rad)
        bad = s["differing"] > 0
        report["shadow"] = s
    if a.trace:
        report["trace"] = summarise_trace(read(a.trace))
    if a.json:
        def enc(o):
            if isinstance(o, collections.Counter):
                return {" | ".join(map(str, k)) if isinstance(k, tuple)
                        else k: v for k, v in o.items()}
            raise TypeError(type(o))
        print(json.dumps(report, indent=1, default=enc))
        return 1 if bad else 0
    if "shadow" in report:
        s = report["shadow"]
        print(f"solves compared: {s['solves']}  differing: {s['differing']} "
              f"(status: {s['status_differing']})")
        print(f"max translation {s['max_dt_mm']:.3g} mm, rotation "
              f"{s['max_dr_rad']:.3g} rad, mate value {s['max_dvalue']:.3g}")
        print(f"time: off {s['ms_off']:.1f} ms, on {s['ms_on']:.1f} ms")
        if s["report_only"]:
            print("report fields differing (solves):",
                  dict(s["report_only"]))
        for (mate, off, on), n in s["diffs"].most_common(25):
            print(f"  x{n} {mate}\n      off: {off}\n      on:  {on}")
        for r in s["worst"]:
            print(f"  solve occ={r['occurrences']} mates={r['mates']} "
                  f"dt={r['max_dt_mm']:.3g} ({r['worst_dt']}) "
                  f"dr={r['max_dr_rad']:.3g} ({r['worst_dr']}) "
                  f"diffs={r['status_diffs']}")
    if "trace" in report:
        for k, t in report["trace"].items():
            print(f"trace[{k}]: {json.dumps(t)}")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
