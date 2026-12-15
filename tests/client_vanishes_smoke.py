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
import os
import platform
import signal
import socket
import struct
import subprocess
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from lobole.client import Client  # noqa: E402
from smoke_app import launch  # noqa: E402

ROUNDS = 3
# describe answers ~13 KB; this many, never read, fill both sockets' buffers
# so the app ends up blocked in write().
PIPELINED = 600
# send() is the sendto syscall on Linux; its number by machine.
SENDTO = {"x86_64": 44, "aarch64": 206, "arm64": 206}
HUNG_UP = "was dropped, its client hung up"


def expect(cond, msg):
    if not cond:
        raise AssertionError(msg)


def app_socket_inode(app_port, client_port):
    """The inode of the app's end of our connection: the row whose local
    port is the app's and remote port ours, in /proc/net/tcp or tcp6."""
    for table in ("/proc/net/tcp", "/proc/net/tcp6"):
        with open(table) as f:
            next(f)
            for row in f:
                cols = row.split()
                local, remote = cols[1], cols[2]
                if (int(local.rsplit(":", 1)[1], 16) == app_port
                        and int(remote.rsplit(":", 1)[1], 16) == client_port):
                    return cols[9]
    return None


def blocked_writing(pid, app_port, client_port):
    """Whether a thread of the app is asleep in send() on its end of our
    connection. /proc/<pid>/task/<tid>/syscall names the call a blocked
    thread is in, with its arguments (the fd first); a running one reads
    "running". Waiting for our receive queue to stop growing was not this:
    it also stops while the app computes its next answer, and a reset then
    lands between writes, where no write sees it."""
    inode = app_socket_inode(app_port, client_port)
    if inode is None:
        return False
    fd = None
    for name in os.listdir(f"/proc/{pid}/fd"):
        try:
            if os.readlink(f"/proc/{pid}/fd/{name}") == f"socket:[{inode}]":
                fd = int(name)
        except OSError:
            pass  # closed while we looked
    if fd is None:
        return False
    for tid in os.listdir(f"/proc/{pid}/task"):
        try:
            with open(f"/proc/{pid}/task/{tid}/syscall") as f:
                call = f.read().split()
        except FileNotFoundError:
            continue  # the thread ended
        if (len(call) > 1 and call[0] == str(SENDTO[platform.machine()])
                and int(call[1], 16) == fd):
            return True
    return False


def wait_blocked(app, s, deadline_s=60.0):
    """Wait until the app is blocked writing to `s`; the deadline is only a
    hang guard."""
    client_port = s.getsockname()[1]
    end = time.time() + deadline_s
    while time.time() < end:
        if blocked_writing(app.pid, app.port, client_port):
            return
        time.sleep(0.02)
    raise AssertionError("the app never blocked writing to the client "
                         "that does not read")


def wait_hung_up(app, count, deadline_s=30.0):
    """Wait until the log holds `count` "hung up" lines; the deadline is only
    a hang guard (the line is written when the blocked write fails)."""
    end = time.time() + deadline_s
    while time.time() < end:
        if app.log().count(HUNG_UP) >= count:
            return True
        time.sleep(0.05)
    return False


def main():
    if sys.platform != "linux" or platform.machine() not in SENDTO:
        print("SKIP: sees the app blocked in send() through Linux's /proc, "
              f"which this machine ({sys.platform} {platform.machine()}) "
              "does not have")
        sys.exit(77)
    with launch(sys.argv[1]) as app:
        for k in range(ROUNDS):
            s = socket.socket()
            s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4096)
            s.connect(("127.0.0.1", app.port))
            s.sendall(b'{"id":1,"method":"describe","params":{}}\n' * PIPELINED)
            wait_blocked(app, s)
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
            # Every round's reset reached a write: a round whose reset landed
            # between writes would otherwise pass without testing anything.
            expect(wait_hung_up(app, k + 1),
                   f"round {k + 1}: the log does not say the answer being "
                   f"written was dropped ({HUNG_UP!r})")
    print("client_vanishes_smoke: OK")


if __name__ == "__main__":
    main()
