#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Pick a scratch --remote port that is free AND unclaimed.

Parallel work in worktrees needs one instance per worktree, and the convention
has been prose: "pass a distinct one per worktree" (tools/worktree-build.sh).
That is a value a human has to hold, in a repo that everywhere else refuses to
let one — free_port() races were fixed by having the app bind its own port,
and every running instance announces itself in its state dir's
lobole/instances/<port>.json and claims its port machine-wide.

Four sources, because none alone is enough:

  - the kernel, for "is anything bound here right now";
  - the announced instances, for "does an app own this even though it is
    momentarily unbound" — one restarting is exactly that;
  - the port claims every instance writes, /tmp/lobole-ports-<uid>/<port>
    holding its pid, which do not follow XDG_STATE_HOME: an agent's
    instance run with a scratch state dir announces itself there, where the
    registry read above never looks. A claim whose pid is gone is removed.

The fourth covers the gap between a worktree being built and its instance
announcing itself: a worktree claim. `--claim PATH` (tools/worktree-build.sh
passes the worktree) records the port it picks in
~/.local/state/lobole/port-claims/<port>.json, and every later pick skips it
for as long as PATH exists, so two worktrees built minutes apart are not both
told 8801. Asked again for the same PATH, it answers the same port. A
worktree claim whose PATH is gone (a merged worktree is deleted) is stale and removed. Run
from inside a claimed worktree without `--claim`, it answers that worktree's
port, so "which port is mine" has one answer -- unless `--range` is given:
asking for a range is asking for ANOTHER port (a second instance beside the
worktree's own), and the claim is skipped like any other.

An instance belongs to whoever started it: tools/headless-preview.sh
--start records the starter's worktree (or directory) in the instance's
environment as LOBOLE_INSTANCE_OWNER, read back from /proc (or, on macOS,
from the registry entry). A
worktree's own port held by an instance another tree started is refused
here rather than answered, so an agent is not told to drive or stop it.
`--claimed-by PORT` prints the worktree a port is claimed for (nothing when
none), for headless-preview.sh to refuse a port of another tree's.

An instance nobody's tree started (no owner: one a human launched) is
announced like any other, so its port is skipped too.

Usage:
    tools/scratch_port.py           # prints one port, or nothing if none free
    tools/scratch_port.py --range 9000 9100
    tools/scratch_port.py --claim /path/to/worktree
    tools/scratch_port.py --claimed-by 8801
Exit status is 1 when nothing is free, so a caller can branch on it.
"""

import argparse
import glob
import json
import os
import socket
import sys


def announced_ports():
    """Ports claimed by instances that have announced themselves."""
    claimed = set()
    pattern = os.path.expanduser("~/.local/state/lobole/instances/*.json")
    for path in glob.glob(pattern):
        # The filename is the port, and the file also carries it. Read the
        # file first (it is the source `ping` uses) and fall back to the name,
        # so a truncated or half-written file still reserves its port rather
        # than being handed to a second instance.
        try:
            with open(path) as f:
                claimed.add(int(json.load(f)["port"]))
                continue
        except (OSError, ValueError, KeyError, json.JSONDecodeError):
            pass
        try:
            claimed.add(int(os.path.basename(path).removesuffix(".json")))
        except ValueError:
            pass
    return claimed


def port_claims_dir():
    """Where every instance claims its port, whatever its XDG_STATE_HOME
    (src/remote/InstanceRegistry.cpp); LOBOLE_PORT_CLAIMS_DIR moves it for a
    test."""
    return (os.environ.get("LOBOLE_PORT_CLAIMS_DIR")
            or f"/tmp/lobole-ports-{os.getuid()}")


def _alive(pid):
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    except PermissionError:
        return True  # another user's: alive, and not ours to drop
    return True


def instance_claims():
    """{port: pid} for every running instance's claim. A claim whose
    process is gone is removed as it is found; one that cannot be read
    keeps its port, as a half-written announcement does."""
    held = {}
    for path in glob.glob(os.path.join(port_claims_dir(), "*")):
        name = os.path.basename(path)
        if not name.isdigit():
            continue
        try:
            with open(path) as f:
                pid = int(f.read().split()[0])
        except (OSError, ValueError, IndexError):
            held[int(name)] = None
            continue
        if _alive(pid):
            held[int(name)] = pid
        else:
            try:
                os.remove(path)
            except OSError:
                pass
    return held


CLAIMS = os.path.expanduser("~/.local/state/lobole/port-claims")


def live_claims():
    """{port: path} for every claim whose worktree still exists. A stale one
    (its path deleted) is removed as it is found."""
    claims = {}
    for path in glob.glob(os.path.join(CLAIMS, "*.json")):
        try:
            with open(path) as f:
                c = json.load(f)
            port, owner = int(c["port"]), c["path"]
        except (OSError, ValueError, KeyError, TypeError,
                json.JSONDecodeError):
            continue  # unreadable: leave it, and do not hand its port out
        if os.path.isdir(owner):
            claims[port] = owner
        else:
            try:
                os.remove(path)
            except OSError:
                pass
    return claims


def claim_for(claims, path):
    """The port claimed for the worktree PATH is in, if any."""
    path = os.path.realpath(path)
    for port, owner in claims.items():
        owner = os.path.realpath(owner)
        if path == owner or path.startswith(owner + os.sep):
            return port
    return None


def registered_owner(pid, port):
    """The `owner` instance `pid` announced for `port`, or None: the app
    writes it from the same variable. Looked for where this process's
    registry is, and in the default one."""
    dirs = [os.environ.get("XDG_STATE_HOME"),
            os.path.expanduser("~/.local/state")]
    for state in filter(None, dirs):
        try:
            with open(os.path.join(state, "lobole", "instances",
                                   f"{port}.json")) as f:
                entry = json.load(f)
        except (OSError, ValueError):
            continue
        if isinstance(entry, dict) and entry.get("pid") == pid:
            return entry.get("owner") or None
    return None


def instance_owner(pid, port):
    """The directory whose agent started instance `pid` on `port`
    (LOBOLE_INSTANCE_OWNER in its environment, or its registry entry where
    there is no /proc to read that from: macOS), or None."""
    if not os.path.exists("/proc/self/environ"):
        return registered_owner(pid, port)
    try:
        with open(f"/proc/{pid}/environ", "rb") as f:
            env = f.read().split(b"\0")
    except OSError:
        return None
    for item in env:
        if item.startswith(b"LOBOLE_INSTANCE_OWNER="):
            return item.split(b"=", 1)[1].decode(errors="replace") or None
    return None


def inside(path, owner):
    path, owner = os.path.realpath(path), os.path.realpath(owner)
    return path == owner or path.startswith(owner + os.sep)


def bindable(port):
    """Whether the kernel will give us this port right now."""
    with socket.socket() as s:
        try:
            s.bind(("127.0.0.1", port))
        except OSError:
            return False
    return True


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--range", nargs=2, type=int, metavar=("LO", "HI"),
                    default=None,
                    help="inclusive port range to search (default 8800 "
                         "8899); given, a claimed worktree's own port is "
                         "not the answer: a second port is")
    ap.add_argument("--claimed-by", type=int, metavar="PORT",
                    help="print the worktree PORT is claimed for, if any")
    ap.add_argument("--claim", metavar="PATH",
                    help="record the port for the worktree at PATH, so no "
                         "later pick hands it out while PATH exists")
    args = ap.parse_args()

    claims = live_claims()
    if args.claimed_by is not None:
        if args.claimed_by in claims:
            print(claims[args.claimed_by])
        return 0
    if args.claim is not None:
        if not os.path.isdir(args.claim):
            print(f"--claim: {args.claim} is not a directory", file=sys.stderr)
            return 2
        mine = claim_for(claims, args.claim)
    elif args.range is None:
        mine = claim_for(claims, os.getcwd())
    else:
        mine = None
    if mine is not None:
        # Held by an instance another tree started: not this tree's to use.
        pid = instance_claims().get(mine)
        owner = instance_owner(pid, mine) if pid else None
        here = args.claim if args.claim is not None else os.getcwd()
        if owner and not inside(here, owner):
            print(f"port {mine} is this worktree's, but pid {pid} started "
                  f"from {owner} holds it: stop it from there, or ask for "
                  f"another with --range", file=sys.stderr)
            return 1
        print(mine)
        return 0
    if args.range is None:
        args.range = [8800, 8899]

    claimed = announced_ports() | set(claims) | set(instance_claims())
    for port in range(args.range[0], args.range[1] + 1):
        if port not in claimed and bindable(port):
            if args.claim is not None:
                os.makedirs(CLAIMS, exist_ok=True)
                with open(os.path.join(CLAIMS, f"{port}.json"), "w") as f:
                    json.dump({"port": port,
                               "path": os.path.realpath(args.claim)}, f)
            print(port)
            return 0
    print(f"no free port in {args.range[0]}-{args.range[1]}", file=sys.stderr)
    return 1


if __name__ == "__main__":
    sys.exit(main())
