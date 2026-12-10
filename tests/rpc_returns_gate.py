#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Gate: every read-only RPC states a non-empty response struct.

`rpc_params_gate` keeps the PARAMETER contract honest, and it is why a wrong
key is always refused by name. The RESULT contract lives on the C++ struct
named by `remote::Returns<T>()` (`src/remote/results/*.h`,
docs/scripting/rpc.md#an-answer-is-a-struct), which `rpc_results_gate` holds
every handler to answering and the server checks against its schema.

This gate catches the remaining loophole: a read-only method (`list_*`,
`get_*`, `check_*`, or one of the noun readers) must not declare
`remote::Returns<Done>()` (`{}`).

Needs no app, no GPU and no display — it reads the source.
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "tools"))

from method_doc_scan import method_docs  # noqa: E402

REMOTE = os.path.join(ROOT, "src", "remote")

# The read family. `checkpoint_*` starts with "check" and is not one of them:
# it is a verb that moves the project's history about.
PREFIXES = ("list_", "get_", "check_")

# The readers named for their NOUN rather than a verb, which no prefix rule
# can catch. `mass_properties` is the one that started this: its row reads
# "per body and total", which makes the total look like r["mass_g"] when it
# is r["total"]["mass_g"].
NOUN_READERS = ("mass_properties", "contact_report", "tube_schedule")


def required(name):
    if name in NOUN_READERS:
        return True
    return name.startswith(PREFIXES) and not name.startswith("checkpoint_")


def main():
    paths = sorted(os.path.join(REMOTE, f) for f in os.listdir(REMOTE)
                   if f.startswith("Remote") and f.endswith(".cpp"))
    docs = method_docs(paths)

    problems = []
    checked = 0
    for name in sorted(docs):
        if not required(name):
            continue
        checked += 1
        spec = docs[name].get("returns") or ""
        if not spec.strip() or spec.strip() == "{}" or \
                docs[name].get("struct") == "Done":
            problems.append(
                f"{name}: read-only method declares empty returns (`Done`) "
                "-- name the struct its answer carries")

    print(f"rpc returns gate: {checked} read-only methods "
          f"({len(docs)} rows in all)")
    if problems:
        print(f"\n{len(problems)} problem(s):")
        for pr in problems:
            print("  " + pr)
        return 1
    print("every read-only method states its response shape")
    return 0


if __name__ == "__main__":
    sys.exit(main())
