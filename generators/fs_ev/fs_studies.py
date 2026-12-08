# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""When a stage solves its studies, and what it says when it does not.

Studies (FEM, beam, topology) are OFF by default: a stage run while the
geometry is iterated builds and checks the geometry and skips them.

    --studies     solve every study whose cached result does not match
    --recompute   (with --studies) solve them all again
    --check       open the stage's saved project instead of building it
                  (frame, aero; the others rebuild theirs) and SOLVE every
                  study again against it, no cached result reused (build.py
                  --check runs each stage so)

A cached result a stage reports is printed with its numbers and marked
`cached`, so a run that solved nothing says so and what it reused.

With studies off, a study whose cache key still matches the geometry and
set-up is reported as its cached result, marked `cached`; one that does
not match is reported `unchecked (studies not run)`, and so is every rule
or requirement it backs: never pass.
"""
import argparse
import json
import os

UNCHECKED = "unchecked (studies not run)"


def add_args(ap):
    ap.add_argument("--studies", action="store_true",
                    help="solve the studies (off by default: cached "
                    "results that match are reported, the rest unchecked)")
    ap.add_argument("--recompute", action="store_true",
                    help="with --studies: solve every study again")
    ap.add_argument("--check", action="store_true",
                    help="the saved project, its studies solved again (no "
                    "cached result) and its checks run against it "
                    "(implies --studies --recompute)")
    # kept so an old command line still reads; studies are off anyway
    ap.add_argument("--no-studies", action="store_true",
                    help=argparse.SUPPRESS)


class Studies:
    """A stage's study cache and mode. `get(key)` answers a cached row (or
    None); `want()` says whether to solve one that is not cached."""

    def __init__(self, path, args):
        self.path = path
        self.run = bool(getattr(args, "studies", False) or
                        getattr(args, "check", False))
        # --check proves the saved project: every study solved again
        self.recompute = bool(getattr(args, "recompute", False) or
                              getattr(args, "check", False)) and self.run
        self.cache = {}
        if os.path.exists(path):
            try:
                self.cache = json.load(open(path))
            except ValueError:
                self.cache = {}
        self.ran, self.reused, self.unchecked = [], [], []

    def get(self, key, section="studies"):
        if self.recompute:
            return None
        r = self.cache.get(section, {}).get(key)
        if r is not None:
            self.reused.append(key)
            print(f"   {section} study: cached (not solved in this run; "
                  f"--recompute or --check solves it): "
                  + (", ".join(_numbers(r)) or "no numbers"), flush=True)
            return dict(r, cached=True)
        return None

    def put(self, key, row, section="studies"):
        self.cache.setdefault(section, {})[key] = row
        self.ran.append(key)
        self.save()

    def save(self):
        os.makedirs(os.path.dirname(self.path), exist_ok=True)
        with open(self.path, "w") as fh:
            json.dump(self.cache, fh, indent=1, default=_jsonable)

    def skip(self, what):
        """The row for a study that is neither cached nor run."""
        self.unchecked.append(what)
        return {"state": UNCHECKED, "study": what, "cached": False}

    def summary(self):
        return {"mode": "solved" if self.run else "off (cached results "
                "that match are reported; the rest unchecked)",
                "solved": len(self.ran), "cached": len(self.reused),
                "unchecked": self.unchecked}


def result_of(rows, ok):
    """pass / FAIL / unchecked over study rows: FAIL if any solved row
    fails `ok`, unchecked if any is unchecked (never pass), else pass."""
    if any(r.get("state") != UNCHECKED and not ok(r) for r in rows):
        return "FAIL"
    if any(r.get("state") == UNCHECKED for r in rows) or not rows:
        return UNCHECKED
    return "pass"


_READS = ("fos", "factor_of_safety", "von_mises", "displacement",
          "stress", "deflection")


def _numbers(row, path="", out=None, limit=16):
    """The strength numbers a cached row holds (its FoS, stresses and
    displacements, by their path in the row), for the line that says it
    was reused."""
    out = [] if out is None else out
    if isinstance(row, dict):
        for k, v in row.items():
            if len(out) >= limit:
                break
            p = f"{path}.{k}" if path else str(k)
            if isinstance(v, (int, float)) and not isinstance(v, bool) and \
                    any(r in str(k).lower() for r in _READS):
                out.append(f"{p} {round(v, 3)}")
            elif isinstance(v, dict) and set(v) >= {"value"} and any(
                    r in str(k).lower() for r in _READS) and isinstance(
                        v["value"], (int, float)):
                out.append(f"{p} {round(v['value'], 3)}")
            elif isinstance(v, (dict, list)):
                _numbers(v, p, out, limit)
    elif isinstance(row, list):
        for i, v in enumerate(row[:8]):
            _numbers(v, f"{path}[{i}]", out, limit)
    return out


def _jsonable(o):
    try:
        import numpy as np
        if isinstance(o, np.ndarray):
            return o.tolist()
        if isinstance(o, np.generic):
            return o.item()
    except ImportError:
        pass
    if isinstance(o, (set, tuple)):
        return list(o)
    return str(o)
