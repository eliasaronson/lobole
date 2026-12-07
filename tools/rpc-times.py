#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Run a generator script with every RPC it sends timed, by method.

    tools/nix-run 'python3 tools/rpc-times.py OUT.json \\
        generators/fs_ev/stage_systems.py --port PORT'

A generator's step names a phase ("check_sources on Systems (car)"); what
the app is slow AT is a method, called from many phases. This wraps the
SDK's Client.request in the script's own process, runs the script as
`__main__` with the arguments after it, and on exit prints the methods by
their total wall time (count, total, slowest) and writes OUT.json: the
same table and the sixty slowest calls with their parameters. Time is
measured in the client, around each call, so it is what the generator
waited -- the app's work and the socket's.

`tools/profile.sh --app` takes a driver script; one that runs this with
the port it is given (LOBOLE_PORT) gives the call graph of the same run
(docs/performance/README.md#generator-rpcs).
"""
import atexit
import collections
import json
import os
import runpy
import sys
import time

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(ROOT, "python"))

from lobole.client import Client  # noqa: E402


def main():
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    out, script = sys.argv[1], sys.argv[2]
    sys.argv = [script] + sys.argv[3:]
    stats = collections.defaultdict(lambda: [0, 0.0, 0.0])
    calls = []
    request = Client.request

    def timed(self, method, params=None, timeout=None):
        t0 = time.perf_counter()
        try:
            return request(self, method, params, timeout)
        finally:
            dt = time.perf_counter() - t0
            s = stats[method]
            s[0] += 1
            s[1] += dt
            s[2] = max(s[2], dt)
            calls.append((round(dt, 4), method,
                          json.dumps(params, default=str)[:300]))

    Client.request = timed

    def report():
        rows = sorted(stats.items(), key=lambda kv: -kv[1][1])
        total = sum(v[1] for v in stats.values())
        with open(out, "w") as f:
            json.dump({"total_s": round(total, 3),
                       "methods": [{"method": k, "n": v[0],
                                    "total_s": round(v[1], 3),
                                    "max_s": round(v[2], 3)}
                                   for k, v in rows],
                       "slowest": sorted(calls, reverse=True)[:60]},
                      f, indent=1)
        print(f"rpc total {total:.1f} s")
        for k, v in rows[:25]:
            print(f"  {v[1]:8.2f} s  {v[0]:6d}x  max {v[2]:6.2f}  {k}")

    atexit.register(report)
    sys.path.insert(0, os.path.dirname(os.path.abspath(script)))
    runpy.run_path(script, run_name="__main__")


if __name__ == "__main__":
    main()
