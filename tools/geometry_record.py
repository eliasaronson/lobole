#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""What `check_geometry` says of the bodies a tool finishes
(docs/inspect/README.md#the-record-of-real-parts): each body's
`max_tolerance_mm`, every `loose` entry and, where the tool takes it, the
deep verdict, written into the tool's own result row beside its outcome.
The kernel case runner, the fuzzer's end checks, the STEP bake-off and the
action matrix keep one; the record changes no outcome. The tolerance watch
comes with every check_geometry, so the plain answer a tool already asks
for is the cheap record; `deep` costs as much as the rest of the tool on
the matrix, and the matrix and the kernel cases take it only with `--deep`.

    tools/geometry_record.py summary PATH...   the record in any of their
                                              outputs (files or directories)

`summary` walks every JSON or JSONL file it is given (or finds under a
directory) for the records the four tools write, and prints the
distribution of max tolerance, the loose entries, the deep failures and
what the record's own calls cost per body.
"""
import argparse
import json
import math
import os
import sys
import time

# The record's own timeout. The deep check's budget is 10 s a body, but
# BOPAlgo_ArgumentAnalyzer polls it only between its stages, and one stage
# on a large part ran 55 s past it: under a tool's per-call deadline that
# was a hang the record had made, in a row whose outcome it must not move.
RECORD_TIMEOUT_S = 600.0

# A body's fields the record keeps: what the thresholds would be set from.
KEPT = ("body", "name", "valid", "max_tolerance_mm", "loose", "deep")


def record(request, body=None, deep=True):
    """`check_geometry {deep: true}` (or plain, `deep=False`) of every body
    (or of body index `body`) through `request(method, params)`. Returns
    {seconds, deep, bodies[]}; a refusal is recorded as {error} rather than
    raised, so it never changes the caller's outcome. A dead or hung
    instance (ConnectionError, OSError, TimeoutError) is the caller's to
    classify, as for any call."""
    params = {"deep": True} if deep else {}
    if body is not None:
        params["body"] = body
    t0 = time.time()
    try:
        g = request("check_geometry", params)
    except (ConnectionError, OSError, TimeoutError):
        raise
    except Exception as e:  # noqa: BLE001 -- a refusal, recorded
        return {"error": f"{type(e).__name__}: {e}"[:400],
                "seconds": round(time.time() - t0, 4)}
    out = from_answer(g, only=None)
    out["seconds"] = round(time.time() - t0, 4)
    return out


def from_answer(g, only=None):
    """The record out of a check_geometry answer the tool already has (no
    call, no cost): of every body, or of the body indices in `only`."""
    bodies = []
    for i, b in enumerate((g or {}).get("bodies", [])):
        if only is not None and b.get("body", i) not in only:
            continue
        if "mesh" in b:
            bodies.append({"body": b.get("body"), "name": b.get("name"),
                           "mesh": True})
            continue
        row = {k: b[k] for k in KEPT if k in b}
        if b.get("deep", {}).get("reasons") or not b.get("valid", True):
            row["reasons"] = b.get("reasons", [])
        bodies.append(row)
    return {"seconds": 0.0, "deep": "deep" in (g or {}), "bodies": bodies}


def off_the_clock(owner, send, method, params=None):
    """`send(method, params, timeout)` with RECORD_TIMEOUT_S, the time it
    took added to `owner.deadline` (when it has one), so the record spends
    none of the time a case or a seed is given."""
    t0 = time.time()
    try:
        return send(method, params or {}, RECORD_TIMEOUT_S)
    finally:
        if getattr(owner, "deadline", None) is not None:
            owner.deadline += time.time() - t0


def merge(records):
    """Several records (one call per body) as one."""
    out = {"seconds": 0.0, "deep": True, "bodies": []}
    for r in records:
        out["deep"] = out["deep"] and r.get("deep", False)
        out["seconds"] = round(out["seconds"] + r.get("seconds", 0.0), 4)
        if "error" in r:
            out.setdefault("errors", []).append(r["error"])
        out["bodies"] += r.get("bodies", [])
    return out


# --- the summary -----------------------------------------------------------
def _records(obj, where, out):
    """Every {"geometry": record} under `obj`, with where it was found."""
    if isinstance(obj, dict):
        g = obj.get("geometry")
        if isinstance(g, dict) and ("bodies" in g or "error" in g):
            out.append((where, g))
        for k, v in obj.items():
            if k != "geometry":
                _records(v, f"{where}/{k}" if where else str(k), out)
    elif isinstance(obj, list):
        for i, v in enumerate(obj):
            _records(v, f"{where}[{i}]", out)


def _load(path, out):
    tag = os.path.basename(path)
    with open(path) as f:
        text = f.read()
    try:
        _records(json.loads(text), tag, out)
        return
    except ValueError:
        pass
    for n, line in enumerate(text.splitlines()):
        line = line.strip()
        if not line:
            continue
        try:
            row = json.loads(line)
        except ValueError:
            continue
        where = tag + ":" + str(row.get("entity") or row.get("seed") or n)
        if isinstance(row, dict) and "action" in row:
            where += " " + row["action"]
        _records(row, where, out)


def collect(paths):
    out = []
    for p in paths:
        if os.path.isdir(p):
            for root, _, files in os.walk(p):
                for name in sorted(files):
                    if name.endswith((".json", ".jsonl")):
                        _load(os.path.join(root, name), out)
        else:
            _load(p, out)
    return out


def _quantiles(xs, qs=(0.5, 0.9, 0.99, 0.999, 1.0)):
    if not xs:
        return {}
    s = sorted(xs)
    return {q: s[min(len(s) - 1, int(math.ceil(q * len(s))) - 1)]
            for q in qs}


def _short(where, n=110):
    return where if len(where) <= n else where[:n - 3] + "..."


def summary(records):
    lines = []
    records = [(_short(w), r) for w, r in records]
    bodies = [(w, b, r) for w, r in records for b in r.get("bodies", [])
              if not b.get("mesh")]
    calls = len(records)
    errors = [(w, r["error"]) for w, r in records if "error" in r]
    tol = [b["max_tolerance_mm"] for _, b, _ in bodies
           if isinstance(b.get("max_tolerance_mm"), (int, float))]
    lines.append(f"{calls} record(s), {len(bodies)} B-Rep bodies, "
                 f"{len(errors)} refused")
    lines.append("")
    lines.append("max_tolerance_mm, by decade:")
    decades = {}
    for t in tol:
        d = math.floor(math.log10(t)) if t > 0 else -99
        decades[d] = decades.get(d, 0) + 1
    for d in sorted(decades):
        lab = "0" if d == -99 else f"1e{d}..1e{d + 1}"
        lines.append(f"  {lab:>14s}: {decades[d]}")
    for q, v in _quantiles(tol).items():
        lines.append(f"  q{q:g}: {v:.3g}")
    loose = [(w, b, e) for w, b, _ in bodies for e in b.get("loose") or []]
    lines.append("")
    lines.append(f"loose entries: {len(loose)} on "
                 f"{len({(w, b.get('body')) for w, b, _ in loose})} bodies")
    lt = [e.get("tolerance_mm", 0.0) for _, _, e in loose]
    for q, v in _quantiles(lt).items():
        lines.append(f"  tolerance q{q:g}: {v:.3g}")
    for w, b, e in sorted(loose, key=lambda x: -x[2].get(
            "tolerance_mm", 0.0))[:25]:
        lines.append(f"  {w} body {b.get('body')} ({b.get('name')}): "
                     f"{e.get('kind')} {e.get('reason')}")
    deep_bad = [(w, b) for w, b, _ in bodies
                if (b.get("deep") or {}).get("reasons")
                and (b.get("deep") or {}).get("checked")]
    unchecked = [(w, b) for w, b, _ in bodies
                 if b.get("deep") and not b["deep"].get("checked")]
    lines.append("")
    asked = sum(1 for _, b, _ in bodies if "deep" in b)
    lines.append(f"deep: asked of {asked} bodies; {len(deep_bad)} fail, "
                 f"{len(unchecked)} "
                 "not checked (over budget)")
    for w, b in (deep_bad + unchecked)[:40]:
        lines.append(f"  {w} body {b.get('body')} ({b.get('name')}): "
                     f"{'; '.join(b['deep'].get('reasons') or [])} "
                     f"(max tolerance {b.get('max_tolerance_mm', 0):.3g})")
    per_body = [r["seconds"] / max(1, len(r.get("bodies", [])))
                for _, r in records if r.get("bodies")]
    secs = [r.get("seconds", 0.0) for _, r in records]
    lines.append("")
    lines.append(f"record calls: {sum(secs):.1f} s over {calls} (a record "
                 "read off a check the tool made anyway costs 0)")
    for q, v in _quantiles(per_body).items():
        lines.append(f"  per body q{q:g}: {v:.3g} s")
    for w, r in sorted(records, key=lambda x: -x[1].get("seconds", 0.0))[:8]:
        lines.append(f"  {r.get('seconds', 0.0):.2f} s: {w} "
                     f"({len(r.get('bodies', []))} bodies)")
    for w, e in errors[:10]:
        lines.append(f"  refused at {w}: {e}")
    return "\n".join(lines)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("summary")
    s.add_argument("paths", nargs="+")
    args = ap.parse_args()
    print(summary(collect(args.paths)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
