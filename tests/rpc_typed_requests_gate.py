#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Gate: every RPC row carries a typed request, or a reason it cannot.

A MethodDoc row's `params` column is the method's request contract when it
is typed (`key?:type`, docs/scripting/rpc.md#typed-contracts): the
dispatcher checks a call against it before the handler runs, and `describe`
publishes it as `request_schema`. A row of bare names checks only that no
unknown key came, and says nothing of what a key holds -- so a new method
written that way would quietly widen the untyped surface again.

So a new row must be typed. The few that cannot be are listed in EXCEPTIONS
with the reason, and the list is kept minimal in both directions: a listed
method that is typed now, or that no longer exists, fails too, so the list
cannot outlive its reasons.

Needs no app -- it reads the source.
"""
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "tools"))

from method_doc_scan import method_docs  # noqa: E402
from rpc_contract import ContractSyntaxError, parse_column  # noqa: E402

REMOTE = os.path.join(ROOT, "src", "remote")
INSPECTION = os.path.join(ROOT, "api", "inspection-contracts.json")


def inspection_methods():
    """The methods whose request schema api/inspection-contracts.json
    declares (docs/scripting/rpc.md#inspection-contracts): typed there, so
    their rows name the keys only."""
    with open(INSPECTION) as f:
        return set(json.load(f)["methods"])

# Rows whose request is free-form (`*`), each with why no contract can say
# what it takes. Add one only with a reason of the same kind.
EXCEPTIONS = {
    "set_settings":
        "its keys are the preference table's (kFields in "
        "src/core/io/Settings.cpp, which the Preferences window draws), each "
        "with its own type and range; settings::ApplyJson checks every key "
        "against that table and refuses an unknown one naming the table's, "
        "so a second copy of the table here would only drift from it",
}


def problems_for(docs, exceptions, contracted=frozenset()):
    out = []
    for name, row in sorted(docs.items()):
        if name in contracted:
            continue
        column = row.get("column")
        if column is None:
            out.append(f"{name}: the row has no params column")
            continue
        try:
            typed = parse_column(column) is not None
        except ContractSyntaxError as e:
            out.append(f"{name}: the params column does not parse: {e}")
            continue
        if typed and name in exceptions:
            out.append(f"{name}: typed now -- take it off EXCEPTIONS")
        elif not typed and name not in exceptions:
            out.append(
                f"{name}: the row's params `{column}` are untyped. Write "
                f"each key as `key?:type` (docs/scripting/rpc.md"
                f"#typed-contracts), or list it in EXCEPTIONS with why it "
                f"cannot be typed")
    for name in sorted(set(exceptions) - set(docs)):
        out.append(f"{name}: on EXCEPTIONS, and there is no such method")
    return out


def self_test():
    """A planted untyped row fails, a planted stale exception fails, and a
    typed row and a listed free-form one pass."""
    planted = {
        "planted_typed": {"column": "a:int, b?:string"},
        "planted_none": {"column": ""},
        "planted_untyped": {"column": "a, b"},
        "planted_free": {"column": "*"},
        "planted_stale": {"column": "x:number"},
    }
    got = problems_for(planted, {"planted_free": "free",
                                 "planted_stale": "was free",
                                 "planted_gone": "removed"})
    want = {"planted_untyped", "planted_stale", "planted_gone"}
    seen = {p.split(":", 1)[0] for p in got}
    if seen != want:
        print("rpc typed requests gate: self-test flagged "
              f"{sorted(seen)}, expected {sorted(want)}")
        return False
    return True


def main():
    if not self_test():
        return 1
    paths = sorted(os.path.join(REMOTE, f) for f in os.listdir(REMOTE)
                   if f.startswith("Remote") and f.endswith(".cpp"))
    docs = method_docs(paths)
    contracted = inspection_methods()
    problems = problems_for(docs, EXCEPTIONS, contracted)
    typed = len(contracted & set(docs))
    for name, row in docs.items():
        if name in contracted:
            continue
        try:
            column = row.get("column")
            typed += column is not None and parse_column(column) is not None
        except ContractSyntaxError:
            pass
    print(f"rpc typed requests gate: {len(docs)} rows, {typed} typed "
          f"({len(contracted)} by the inspection contracts), "
          f"{len(EXCEPTIONS)} free-form by exception")
    for p in problems:
        print("  " + p)
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
