#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""A parked request is answered whoever else connects and disconnects.

A synchronous check_requirements is PARKED on its job and answered when the
job is reaped, but only while its client is still connected. That was asked
by fd, and a closing connection closed its fd before it took the fd off the
list of connected ones: a client accepted in between got the same number,
and the erase took its entry too. Its next parked request was dropped as
"nobody to answer", and the client blocked on its socket for good, while a
ping on another connection answered at once (a generator's stage, 10
minutes). Several clients each connecting, checking and hanging up hit it in
seconds.

Usage: parked_reply_smoke.py <path-to-designer-binary> [seconds]
"""
import json
import socket
import sys
import threading
import time

from smoke_app import launch  # noqa: E402

CHECKERS = 3
CHURNERS = 2
# Connections each churner opens at most. Every one it closes holds its port
# in TIME_WAIT (30 s on macOS, whose ephemeral range is 16 384 ports), so an
# unbounded loop for 10 s took every port on the CI Mac and the smokes beside
# it could neither bind nor connect. A few hundred still interleave with the
# checkers' requests throughout.
CHURN_EACH = 400
# The checkers likewise: a request each this often at most, and a connect
# that fails waits as long rather than spinning. Unpaced, three checkers
# answered in a millisecond each made thousands of connections a second,
# and with the churners still took the Mac's ports.
CHECK_PAUSE_S = 0.01


def main():
    seconds = float(sys.argv[2]) if len(sys.argv) > 2 else 10.0
    with launch(sys.argv[1]) as app:
        app.client.call("add_requirement", name="one",
                        measure={"kind": "expression", "expression": "1"},
                        bound={"kind": "at_least", "value": 0})
        deadline = time.time() + seconds
        lost = []
        answered = [0] * CHECKERS

        def checker(k):
            n = 0
            while time.time() < deadline and not lost:
                n += 1
                time.sleep(CHECK_PAUSE_S)
                try:
                    s = socket.create_connection(("127.0.0.1", app.port), 5)
                except OSError:
                    continue
                try:
                    s.settimeout(15)
                    s.sendall((json.dumps({
                        "id": n, "method": "check_requirements",
                        "params": {"recompute": True}}) + "\n").encode())
                    line = s.makefile("r").readline()
                    reply = json.loads(line)
                    if reply.get("id") != n:
                        lost.append(f"checker {k}: answered {line[:200]!r} "
                                    f"to request {n}")
                    answered[k] += 1
                except socket.timeout:
                    lost.append(f"checker {k}: request {n} never answered")
                except (ConnectionError, json.JSONDecodeError):
                    # Hung up on by the server's backstop (eight
                    # connections at most, the churners' among them):
                    # refused, not lost.
                    pass
                finally:
                    s.close()

        def churner():
            # Spread over the run, so a closing connection still lands
            # between the checkers' requests to the end.
            pause = seconds / CHURN_EACH
            for _ in range(CHURN_EACH):
                if time.time() >= deadline or lost:
                    break
                try:
                    socket.create_connection(("127.0.0.1", app.port),
                                             5).close()
                except OSError:
                    pass
                time.sleep(pause)

        threads = ([threading.Thread(target=checker, args=(k,))
                    for k in range(CHECKERS)] +
                   [threading.Thread(target=churner)
                    for _ in range(CHURNERS)])
        for t in threads:
            t.start()
        for t in threads:
            t.join()
        if lost:
            raise AssertionError("; ".join(lost))
        if min(answered) == 0:
            raise AssertionError(f"a checker got no answer at all: {answered}")
        # And the app still answers its first client.
        app.client.call("ping")
    print(f"parked_reply_smoke: OK ({sum(answered)} checks answered)")


if __name__ == "__main__":
    main()
