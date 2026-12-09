#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""How much of the RPC surface a run answered, and what its answers broke.

An app started with LOBOLE_RETURNS_LOG=<dir> writes <dir>/returns-<pid>.json
(src/remote/ReturnsCheck.h): per method, how many answers it sent and
checked, every key path those answers carried with its JSON types, and the
answers that broke the row's typed `returns` column
(docs/scripting/rpc.md#the-server-checks-its-answers). A suite's apps
inherit the variable, so

    LOBOLE_RETURNS_LOG=/tmp/rl tools/ctest -L pygui -j1
    tools/rpc-returns-coverage.py /tmp/rl

merges every file under the directories given and says:

- how many of the rows (read from src/remote/Remote*.cpp, no app needed)
  any answer reached, typed and untyped;
- every drift: an answer that broke its row, by method and path;
- typed rows no call answered, and the optional fields no answer carried
  (the branches nothing exercised);
- with --drafts, a draft `returns` column for each untyped row that was
  answered, from the shapes observed: where a typed row starts.

    --check   exit 1 when any answer drifted from its row
    --json    the report as JSON instead of text
"""
import argparse
import glob
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)

from method_doc_scan import method_docs  # noqa: E402
from rpc_contract import parse_result_column  # noqa: E402


def merge(dirs):
    """{method: merged log row} over every returns-*.json under `dirs`."""
    out = {}
    files = 0
    for d in dirs:
        for path in glob.glob(os.path.join(d, "**", "returns-*.json"),
                              recursive=True):
            try:
                with open(path) as f:
                    methods = json.load(f)["methods"]
            except (OSError, ValueError, KeyError):
                continue  # a file being written, or not ours
            files += 1
            for name, row in methods.items():
                m = out.setdefault(name, {"answers": 0, "checked": 0,
                                          "in_batch": 0, "typed": False,
                                          "objects": {}, "paths": {},
                                          "drifts": {}})
                for k in ("answers", "checked", "in_batch"):
                    m[k] += row.get(k, 0)
                m["typed"] |= row.get("typed", False)
                for p, n in row.get("objects", {}).items():
                    m["objects"][p] = m["objects"].get(p, 0) + n
                for p, pl in row.get("paths", {}).items():
                    q = m["paths"].setdefault(p, {"seen": 0, "types": set()})
                    q["seen"] += pl.get("seen", 0)
                    q["types"] |= set(pl.get("types", []))
                for d in row.get("drifts", []):
                    q = m["drifts"].setdefault(
                        d["path"], {"message": d["message"], "count": 0})
                    q["count"] += d.get("count", 0)
    return out, files


def optional_paths(entries, prefix=""):
    """[(path, parent_path)] of every optional field of a parsed row, in the
    log's spelling (`a`, `a[].b`, `a.b`), outermost first."""
    out = []
    for e in entries:
        path = f"{prefix}.{e['name']}" if prefix else e["name"]
        if not e["required"]:
            out.append((path, prefix))
        for alt in e["alts"]:
            if alt["kind"] != "object_lit":
                continue
            inner = path
            if alt.get("array"):
                inner += "[]" * (1 + len(alt.get("outer") or []))
            out.extend(optional_paths(alt["entries"], inner))
    return out


def unexercised(parsed, row):
    """The optional fields of a typed row no logged answer carried, skipping
    those under a field that was itself never carried."""
    missing = []
    for path, _ in optional_paths(parsed["entries"]):
        if any(path.startswith(m + ".") or path.startswith(m + "[")
               for m in missing):
            continue
        if path not in row["paths"]:
            missing.append(path)
    return missing


def _children(paths, parent):
    pre = parent + "." if parent else ""
    keys = []
    for p in paths:
        if not p.startswith(pre):
            continue
        rest = p[len(pre):]
        if rest and "." not in rest and "[" not in rest:
            keys.append(rest)
    return sorted(keys)


def _type(row, path, depth):
    types = set(row["paths"].get(path, {}).get("types", set()))
    nullable = "null" in types
    types.discard("null")
    if {"int", "number"} <= types:
        types.discard("int")
    alts = []
    for t in sorted(types):
        if t == "object":
            alts.append(_object(row, path, depth + 1) if depth < 4
                        else "object")
        elif t == "array":
            elem = path + "[]"
            if elem not in row["paths"]:
                alts.append("any[]")
                continue
            inner = _type(row, elem, depth + 1)
            alts.append(inner + "[]" if "|" not in inner else "any[]")
        else:
            alts.append(t)
    if not alts:
        alts = ["null"] if nullable else ["any"]
    elif nullable:
        alts.append("null")
    return "|".join(alts)


def _object(row, path, depth):
    keys = _children(row["paths"], path)
    if not keys:
        return "object"
    total = row["objects"].get(path, 0)
    parts = []
    for k in keys:
        child = f"{path}.{k}" if path else k
        opt = "?" if row["paths"][child]["seen"] < total else ""
        parts.append(f"{k}{opt}:{_type(row, child, depth)}")
    return "{" + ", ".join(parts) + "}"


def draft(row):
    """A draft `returns` column from what the answers carried."""
    body = _object(row, "", 0)
    return "" if body == "object" else body[1:-1]


def report(dirs, drafts=False):
    rows = method_docs(sorted(glob.glob(os.path.join(ROOT, "src", "remote",
                                                     "Remote*.cpp"))))
    logged, files = merge(dirs)
    typed = {n: parse_result_column(r["returns"]) for n, r in rows.items()}
    typed = {n: p for n, p in typed.items() if p is not None}
    answered = {n for n in rows if logged.get(n, {}).get("answers")}
    out = {
        "files": files,
        "rows": len(rows),
        "answered": len(answered),
        "typed_rows": len(typed),
        "typed_answered": len(answered & set(typed)),
        "untyped_answered": len(answered - set(typed)),
        "answers": sum(m["answers"] for m in logged.values()),
        "drifts": [{"method": n, "path": p, "count": d["count"],
                    "message": d["message"]}
                   for n, m in sorted(logged.items())
                   for p, d in sorted(m["drifts"].items())],
        "typed_unanswered": sorted(set(typed) - answered),
        "unexercised": {n: miss for n in sorted(answered & set(typed))
                        if (miss := unexercised(typed[n], logged[n]))},
        "unknown": sorted(set(logged) - set(rows)),
    }
    if drafts:
        out["drafts"] = {n: draft(logged[n])
                         for n in sorted(answered - set(typed))}
    return out


def print_text(r):
    print(f"{r['files']} log file(s), {r['answers']} answers")
    print(f"rows answered: {r['answered']} of {r['rows']} "
          f"({r['typed_answered']} of {r['typed_rows']} typed, "
          f"{r['untyped_answered']} of {r['rows'] - r['typed_rows']} untyped)")
    print(f"\ndrifts: {len(r['drifts'])}")
    for d in r["drifts"]:
        print(f"  {d['method']} {d['path']} (x{d['count']}): {d['message']}")
    print(f"\ntyped rows no call answered: {len(r['typed_unanswered'])}")
    for n in r["typed_unanswered"]:
        print(f"  {n}")
    n_fields = sum(len(v) for v in r["unexercised"].values())
    print(f"\noptional fields no answer carried: {n_fields} in "
          f"{len(r['unexercised'])} answered typed rows")
    for n, miss in r["unexercised"].items():
        print(f"  {n}: {', '.join(miss)}")
    if r["unknown"]:
        print(f"\nanswered but in no table: {', '.join(r['unknown'])}")
    if "drafts" in r:
        print(f"\ndraft columns for {len(r['drafts'])} untyped rows:")
        for n, col in r["drafts"].items():
            print(f"  {n}: {col!r}")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("dirs", nargs="+", help="LOBOLE_RETURNS_LOG directories")
    ap.add_argument("--drafts", action="store_true",
                    help="draft a returns column for each untyped row")
    ap.add_argument("--json", action="store_true")
    ap.add_argument("--check", action="store_true",
                    help="exit 1 when any answer drifted from its row")
    args = ap.parse_args()
    r = report(args.dirs, args.drafts)
    if args.json:
        print(json.dumps(r, indent=1))
    else:
        print_text(r)
    if r["files"] == 0:
        print("no returns-*.json under " + ", ".join(args.dirs),
              file=sys.stderr)
        return 1
    return 1 if args.check and r["drifts"] else 0


if __name__ == "__main__":
    sys.exit(main())
