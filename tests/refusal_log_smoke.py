#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""What callers get refused (docs/scripting/rpc.md#what-gets-refused).

- Every way a call is refused is one `rpc refused:` log line and one count:
  a bad key, a wrong type, a missing thing, an unknown method, a line that is
  not JSON, a call inside a batch (its own method's, not the batch's).
- Nothing the caller wrote is in the tally.
- Two instances on one state directory count into the same file, and
  tools/refusals.py ranks it.
- With LOBOLE_NO_REFUSAL_TALLY=1, as every other smoke runs, the lines are
  logged and nothing is counted.

Usage: refusal_log_smoke.py <path-to-designer-binary>
"""
import json
import os
import socket
import subprocess
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from smoke_app import launch  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SECRET = "private_bracket_name"


def expect(condition, message):
    if not condition:
        raise AssertionError(message)
    print(f"  ok: {message}", flush=True)


def refuse_all(app):
    d = app.client

    def refused(method, params):
        try:
            d.request(method, params)
        except RuntimeError:
            return
        raise AssertionError(f"{method} {params} was not refused")

    refused("set_variable", {SECRET: 1})
    refused("set_camera", {"distance": SECRET})
    refused("delete_feature", {"feature_id": 987654})
    refused(SECRET, {})
    refused("batch", {"calls": [
        {"method": "delete_feature", "params": {"feature_id": 987654}}]})
    with socket.create_connection(("127.0.0.1", app.port), timeout=30) as s:
        s.sendall(b"{" + SECRET.encode() + b"\n")
        expect(b"parse:" in s.makefile("rb").readline(),
               "a line that is not JSON is refused")


def main():
    state = tempfile.mkdtemp(prefix="lobole_refusals_")
    tally = os.path.join(state, "lobole", "refusals.tsv")
    env = dict(os.environ, XDG_STATE_HOME=state)

    with launch(sys.argv[1], env=env) as app:
        refuse_all(app)
        said = app.log().count("rpc refused: ")
        expect(said == 6, f"each refusal is one log line ({said})")
        expect(not os.path.exists(tally), "a test run counts nothing")

    env["LOBOLE_NO_REFUSAL_TALLY"] = "0"
    with launch(sys.argv[1], env=env) as a, launch(sys.argv[1], env=env) as b:
        refuse_all(a)
        refuse_all(b)
    with open(tally, encoding="utf-8") as f:
        text = f.read()
    expect(SECRET not in text and "987654" not in text,
           "nothing a caller wrote is in the tally")

    def ranked(*args):
        out = subprocess.run(
            [sys.executable, os.path.join(ROOT, "tools", "refusals.py"),
             "--file", tally, "--json", *args],
            capture_output=True, text=True, check=True)
        return json.loads(out.stdout)

    rows = {(r["method"], r["kind"]): r["count"] for r in ranked()}
    print("  " + ", ".join(f"{m} {k} {n}" for (m, k), n in rows.items()))
    methods = {r["method"]: r["count"] for r in ranked("--by", "method")}
    expect(methods == {"delete_feature": 4, "set_variable": 2,
                       "set_camera": 2, "(unknown)": 2, "(unparsed)": 2},
           "two instances' refusals are ranked by method, a batch's under "
           "the call that failed")
    expect(rows[("(unknown)", "unknown_method")] == 2
           and rows[("(unparsed)", "parse_error")] == 2
           and rows[("set_variable", "unknown_argument")] == 2,
           "each by its kind")
    print("refusal_log_smoke: OK")


if __name__ == "__main__":
    main()
