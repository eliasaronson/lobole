#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later
"""The smokes' verdict on a run refused on memory
(docs/ui/testing.md#a-run-refused-on-memory), without an app: a refusal
within the smoke's ceiling skips, one past it -- a model that grew -- or in
a smoke that states none fails, and one the guard was given its own figure
for is not the machine's. fem_smoke_refused_on_memory runs the skip through
a real app; this holds the other verdicts.
"""
import contextlib
import io
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import host_load  # noqa: E402

CEILING = {"gb": 0.24, "dofs": 31000, "elements": 5500}
RECORD = {"stage": "mesh", "need_bytes": 6_000_000, "available_bytes": 1 << 20,
          "elements": 625, "machine": True}


def log_line(record):
    return "[06:00:00] [info] " + host_load.MEMORY_REFUSAL_LOG + json.dumps(
        record)


def raises(fn):
    try:
        fn()
    except AssertionError as e:
        return str(e)
    return None


def main():
    problems = []

    def expect(cond, msg):
        if not cond:
            problems.append(msg)

    found = host_load.memory_refusals(None, "a line\n" + log_line(RECORD))
    expect(found == [RECORD], f"the log's record is read: {found}")
    mine = dict(RECORD, machine=False)
    expect(host_load.memory_refusals(None, log_line(mine)) == [],
           "a refusal against the caller's own figure is not the machine's")
    expect(host_load.memory_refusals(None, "refused on memory: 6 MB") == [],
           "the refusal's words alone are no record")

    said = io.StringIO()
    with contextlib.redirect_stdout(said):
        skip = host_load.refused_on_memory([RECORD], CEILING, "x_smoke")
    expect(skip is True, "within the ceiling: skipped")
    expect("x_smoke: skipped, refused on memory" in said.getvalue(),
           f"the skip says so: {said.getvalue()!r}")
    expect(host_load.refused_on_memory([], CEILING, "x_smoke") is False,
           "no refusal: the failure stands")

    for key, value in (("need_bytes", 300_000_000), ("dofs", 40000),
                       ("elements", 9000)):
        why = raises(lambda: host_load.refused_on_memory(
            [dict(RECORD, **{key: value})], CEILING, "x_smoke"))
        expect(why is not None and "the model grew" in why,
               f"{key} past the ceiling fails as a model that grew: {why}")
    why = raises(lambda: host_load.refused_on_memory([RECORD], None,
                                                     "x_smoke"))
    expect(why is not None and "states no memory_ceiling" in why,
           f"a smoke with no ceiling fails: {why}")

    if problems:
        print("memory_refusal_judge_test: FAILED")
        for p in problems:
            print("  - " + p)
        return 1
    print("memory_refusal_judge_test: ok")
    return 0


if __name__ == "__main__":
    sys.exit(main())
