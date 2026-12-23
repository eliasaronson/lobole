#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Which remote calls get refused, and why: the app's own tally, ranked
(docs/scripting/rpc.md#what-gets-refused).

    tools/refusals.py                 every refusal kept, most frequent first
    tools/refusals.py --days 7        the last week's
    tools/refusals.py --by method     one row a method, its kinds beside it
    tools/refusals.py --method add_mate
    tools/refusals.py --json          the rows, for another script

The tally is `refusals.tsv` in the app's state directory
($XDG_STATE_HOME/lobole, else ~/.local/state/lobole): a day, a method, a
kind and a count a line, a pair on several lines being their sum. Reading it
changes nothing.
"""
import argparse
import collections
import datetime
import json
import os
import sys


def default_file():
    if sys.platform == "win32":
        root = os.path.join(os.environ.get("LOCALAPPDATA", ""), "Lobole",
                            "state")
    else:
        root = os.path.join(
            os.environ.get("XDG_STATE_HOME")
            or os.path.expanduser("~/.local/state"), "lobole")
    return os.path.join(root, "refusals.tsv")


def read(path):
    """[(day, method, kind, count)]; a line that is not one is left out."""
    rows = []
    with open(path, encoding="utf-8", errors="replace") as f:
        for line in f:
            cells = line.rstrip("\n").split("\t")
            if len(cells) == 4 and len(cells[0]) == 10 and cells[3].isdigit():
                rows.append((*cells[:3], int(cells[3])))
    return rows


def rank(rows, by):
    """[{method, kind | kinds, count}], most first."""
    counts = collections.Counter()
    for _, method, kind, n in rows:
        counts[method, kind] += n
    if by == "pair":
        return [{"method": m, "kind": k, "count": n}
                for (m, k), n in sorted(counts.items(),
                                        key=lambda e: (-e[1], e[0]))]
    grouped = collections.defaultdict(collections.Counter)
    for (m, k), n in counts.items():
        key, other = (m, k) if by == "method" else (k, m)
        grouped[key][other] += n
    others = "kinds" if by == "method" else "methods"
    return [{by: key, others: dict(c.most_common()), "count": c.total()}
            for key, c in sorted(grouped.items(),
                                 key=lambda e: (-e[1].total(), e[0]))]


def positive(text):
    n = int(text)
    if n < 1:
        raise argparse.ArgumentTypeError(f"{n} is not at least 1")
    return n


def main():
    ap = argparse.ArgumentParser(
        description=__doc__.split("\n\n")[0],
        formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--file", default=default_file())
    ap.add_argument("--days", type=positive,
                    help="only the last N days, today included")
    ap.add_argument("--method", help="only this method")
    ap.add_argument("--by", choices=("pair", "method", "kind"),
                    default="pair")
    ap.add_argument("--top", type=positive, default=30,
                    help="how many rows to print (default 30)")
    ap.add_argument("--json", action="store_true",
                    help="every row, as JSON")
    args = ap.parse_args()
    try:
        rows = read(args.file)
    except FileNotFoundError:
        sys.exit(f"no tally at {args.file}: no instance has refused a call "
                 "there yet")
    if args.days:
        first = (datetime.datetime.now(datetime.timezone.utc).date()
                 - datetime.timedelta(days=args.days - 1)).isoformat()
        rows = [r for r in rows if r[0] >= first]
    if args.method:
        rows = [r for r in rows if r[1] == args.method]
    ranked = rank(rows, args.by)
    if args.json:
        print(json.dumps(ranked, indent=1))
        return
    if not ranked:
        print("no refusals match")
        return
    total = sum(r["count"] for r in ranked)
    print(f"{total} refusals, {min(r[0] for r in rows)} to "
          f"{max(r[0] for r in rows)}")
    for r in ranked[:args.top]:
        if args.by == "pair":
            what = f"{r['method']:<28} {r['kind']}"
        else:
            other = r["kinds" if args.by == "method" else "methods"]
            what = f"{r[args.by]:<28} " + ", ".join(
                f"{k} {n}" for k, n in list(other.items())[:6])
        print(f"{r['count']:>7}  {what}")
    if len(ranked) > args.top:
        print(f"         +{len(ranked) - args.top} more (--top)")


if __name__ == "__main__":
    main()
