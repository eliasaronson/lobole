#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""A client that dies while its answer is being written does not end the app.

A stage script killed at its `cap_s` (stages_smoke) died while the app was
answering it. The connection was reset under the write, the next write()
raised SIGPIPE, and its default action ended the app on the spot: no crash
report, no log line, and the next client found nothing on the port
("not reachable"). Here a client asks for answers it never reads, so the
app is blocked writing to it, then resets the connection. The app must
survive, answer the next client, and say in its log that an answer was
dropped.

Usage: client_vanishes_smoke.py <path-to-designer-binary>
"""
import fcntl
import signal
import socket
import struct
import subprocess
import sys
import termios
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from lobole.client import Client  # noqa: E402
from smoke_app import launch  # noqa: E402

ROUNDS = 3
# describe answers ~13 KB; this many, never read, fill both sockets' buffers
# so the app is blocked in write() when the reset comes.
PIPELINED = 600


def expect(cond, msg):
    if not cond:
        raise AssertionError(msg)


def queued(s):
    return struct.unpack("i", fcntl.ioctl(s, termios.FIONREAD,
                                          b"\0\0\0\0"))[0]


def stalled(s, deadline_s=30.0):
    """Wait until the app's answers stop arriving: our receive queue holds
    some and has not grown for a while, so the app is blocked writing."""
    end = time.time() + deadline_s
    last, since = -1, time.time()
    while time.time() < end:
        n = queued(s)
        if n != last:
            last, since = n, time.time()
        elif n > 0 and time.time() - since > 0.3:
            return
        time.sleep(0.05)
    raise AssertionError(f"the app's answers never stalled ({last} queued)")


def main():
    with launch(sys.argv[1]) as app:
        for k in range(ROUNDS):
            s = socket.socket()
            s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4096)
            s.connect(("127.0.0.1", app.port))
            s.sendall(b'{"id":1,"method":"describe","params":{}}\n' * PIPELINED)
            stalled(s)
            # SO_LINGER 0: close() resets the connection, as a reader killed
            # with unread data does.
            s.setsockopt(socket.SOL_SOCKET, socket.SO_LINGER,
                         struct.pack("ii", 1, 0))
            s.close()
            # The next client is answered: the app is still there.
            try:
                c = Client(app.port, timeout=30)
                answered = c.call("ping") is not None
                c.sock.close()
            except OSError:
                answered = False
            try:
                code = app.proc.wait(timeout=0.01 if answered else 5)
            except subprocess.TimeoutExpired:  # still running
                code = None
            expect(code is None and answered,
                   f"round {k + 1}: the app died ({code}"
                   f"{', SIGPIPE' if code == -signal.SIGPIPE else ''})")
        log = app.log()
        expect("an answer was dropped, its client hung up" in log,
               "the log says an answer was dropped")
    print("client_vanishes_smoke: OK")


if __name__ == "__main__":
    main()
