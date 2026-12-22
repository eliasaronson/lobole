#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""An answer queued for a client that left never reaches the next client.

The server sent each answer to the socket fd its request came in on. A
client's thread closes that fd when the client leaves, and the kernel hands
the lowest free number to the next connection, so an answer still queued for
the client that left went to whoever connected next: a stranger's `ping`
could read another script's `get_state`. Answers are addressed by connection
number, which is never reused, and one for a connection that has gone is
dropped and logged.

Made deterministic without a hook in the app: client C asks for answers it
never reads, so the main thread is blocked writing to it and nothing else is
dispatched. Client A queues requests behind that and leaves; client B
connects, and clients are added until one is seen (through /proc) to hold
A's old fd number. Then C
resets, the queue drains, and B must read only its own answer.

Usage: answer_to_wrong_client_smoke.py <path-to-designer-binary>
"""
import json
import os
import socket
import struct
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from client_vanishes_smoke import PIPELINED, wait_blocked  # noqa: E402
from smoke_app import launch  # noqa: E402

ATTEMPTS = 3  # for the kernel to hand B the fd A had


def expect(cond, msg):
    if not cond:
        raise AssertionError(msg)


def server_fd(pid, app_port, sock):
    """The app's fd number for its end of `sock`, read from /proc."""
    peer = sock.getsockname()[1]
    want = (f"0100007F:{app_port:04X}", f"0100007F:{peer:04X}")
    inode = None
    with open("/proc/net/tcp") as f:
        for line in f.readlines()[1:]:
            cols = line.split()
            if (cols[1], cols[2]) == want:
                inode = cols[9]
    if inode is None:
        return None
    for name in os.listdir(f"/proc/{pid}/fd"):
        try:
            if os.readlink(f"/proc/{pid}/fd/{name}") == f"socket:[{inode}]":
                return int(name)
        except OSError:
            continue
    return None


def wait_fd(pid, port, sock, deadline_s=10.0):
    end = time.time() + deadline_s
    while time.time() < end:
        fd = server_fd(pid, port, sock)
        if fd is not None:
            return fd
        time.sleep(0.02)
    raise AssertionError("the app never accepted the connection")


def wait_fd_gone(pid, fd, deadline_s=10.0):
    end = time.time() + deadline_s
    while time.time() < end:
        try:
            os.readlink(f"/proc/{pid}/fd/{fd}")
        except OSError:
            return
        time.sleep(0.02)
    raise AssertionError(f"the app never closed fd {fd} of the client that left")


def read_until(sock, want_id, deadline_s=60.0):
    """Every message `sock` receives up to and including the one with id
    `want_id`."""
    sock.settimeout(deadline_s)
    got, buf = [], b""
    while True:
        chunk = sock.recv(65536)
        if not chunk:
            raise AssertionError(f"connection closed; read {got}")
        buf += chunk
        while b"\n" in buf:
            line, buf = buf.split(b"\n", 1)
            msg = json.loads(line)
            got.append(msg)
            if msg.get("id") == want_id:
                return got


def attempt(app):
    """One round; True when a later client was given A's fd, so the round
    was decisive."""
    pid, port = app.pid, app.port
    a = socket.create_connection(("127.0.0.1", port))
    a_fd = wait_fd(pid, port, a)

    # C: answers it never reads hold the main thread in write().
    c = socket.socket()
    c.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4096)
    c.connect(("127.0.0.1", port))
    c.sendall(b'{"id":"C","method":"describe","params":{}}\n' * PIPELINED)
    wait_blocked(app, c)

    # A queues behind it and leaves. Its requests are read by A's thread
    # while the main thread is stuck, so they are in the queue when A goes.
    a.sendall(b"".join(
        b'{"id":"A-%d","method":"ping","params":{}}\n' % k for k in range(8)))
    time.sleep(0.3)
    a.close()
    wait_fd_gone(pid, a_fd)

    # Linux's accept() takes its fd number BEFORE it waits, so the reader
    # thread already holds the next one: the client after next is the one
    # given A's number. Connect until one is.
    bs = []
    while len(bs) < 3:
        b = socket.create_connection(("127.0.0.1", port))
        bs.append((b, wait_fd(pid, port, b)))
        if bs[-1][1] == a_fd:
            break
    reused = bs[-1][1] == a_fd

    # C resets: the write fails, and the queue drains -- C's answers, then
    # A's, then each B's.
    c.setsockopt(socket.SOL_SOCKET, socket.SO_LINGER, struct.pack("ii", 1, 0))
    c.close()
    for k, (b, b_fd) in enumerate(bs):
        b.sendall(b'{"id":"B-%d","method":"ping","params":{}}\n' % k)
        got = read_until(b, f"B-{k}")
        b.close()
        strangers = [m.get("id") for m in got if m.get("id") != f"B-{k}"]
        expect(not strangers,
               f"B-{k} (fd {b_fd}; A's was {a_fd}) received answers meant "
               f"for other clients: {strangers}")
    return reused


def main():
    if sys.platform != "linux":
        print("answer_to_wrong_client_smoke: which fd the app holds for a "
              f"client is read from /proc, which {sys.platform} lacks; "
              "skipped")
        sys.exit(77)
    with launch(sys.argv[1]) as app:
        for k in range(ATTEMPTS):
            if attempt(app):
                break
            print(f"attempt {k + 1}: B was not given A's fd; again", flush=True)
        else:
            raise AssertionError(
                f"the kernel never handed B the fd A had in {ATTEMPTS} "
                "attempts, so nothing was tested")
        log = app.log()
        expect("its client had disconnected" in log,
               "the log says an answer for a connection that closed was "
               "dropped")
    print("answer_to_wrong_client_smoke: OK")


if __name__ == "__main__":
    main()
