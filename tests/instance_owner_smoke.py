#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""An instance belongs to whoever started it
(docs/scripting/README.md#the-instance-registry).

An agent once opened its project in another agent's running instance
mid-render and then stopped it: the port was its worktree's, but the other
had started an instance there. tools/headless-preview.sh now records the
starter's tree in the instance's environment (LOBOLE_INSTANCE_OWNER), which
the app writes into its registry entry as `owner`, and:

- `--start` refuses a port scratch_port.py claimed for another worktree;
- `--stop` refuses an instance another tree started, and stops it from the
  tree that started it (or, the plain form here, with --force);
- `--stop` refuses an instance with no owner -- one a human launched; a
  `--stop` by port once killed the human's own instance -- even with --force;
- scratch_port.py in a worktree whose port another tree's instance holds
  refuses instead of answering that port.
- a client (lobole.client, the MCP server through it) in another tree
  reads such an instance but is refused (ForeignInstance) any call that
  changes it -- open_project, new_project, an edit -- before it is sent,
  unless it says LOBOLE_DRIVE_ANY_INSTANCE=1; its own tree drives it; an
  instance a human launched is read-only to every tree. An installed
  package (no checkout around it) drives a human's instance, its user's,
  and still not another tree's. A session in the
  main checkout once opened its project in a worktree agent's instance,
  whose later timings and stills were of the wrong car.

Everything is this test's own: HOME (the worktree claims), the port claims,
the state, config and run dirs.
"""
import json
import os
import shutil
import socket
import subprocess
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
PREVIEW = os.path.join(ROOT, "tools", "headless-preview.sh")
PICKER = os.path.join(ROOT, "tools", "scratch_port.py")


def expect(cond, msg):
    if not cond:
        raise AssertionError(msg)


def free_port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def run(cmd, cwd, env):
    return subprocess.run(cmd, cwd=cwd, env=env, capture_output=True,
                          text=True, timeout=120)


def alive(pid):
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    # A zombie answers too, and stays one where nobody reaps it: a CI
    # container's first process is `tail`, not an init.
    try:
        with open(f"/proc/{pid}/stat") as f:
            return f.read().rpartition(") ")[2][:1] != "Z"
    except OSError:
        return sys.platform != "linux"  # no /proc there; gone since on Linux


# A client in `cwd`: reads get_state, then tries `method`. Prints what each
# did as JSON.
DRIVER = r"""
import json, sys
from lobole.client import Client
from lobole.errors import ForeignInstance
c = Client(int(sys.argv[1]))
out = {"read": "features" in c.call("get_state")}
try:
    c.request(sys.argv[2], json.loads(sys.argv[3]))
    out["write"] = "sent"
except ForeignInstance as e:
    out["write"] = "refused"
    out["owner"] = e.diagnostic.get("owner")
    out["message"] = str(e)
print(json.dumps(out))
"""


def drive(port, cwd, env, method="new_project", params="{}", anyway=False,
          package=os.path.join(ROOT, "python")):
    e = dict(env, PYTHONPATH=package)
    e.pop("LOBOLE_INSTANCE_OWNER", None)
    e.pop("LOBOLE_DRIVE_ANY_INSTANCE", None)
    if anyway:
        e["LOBOLE_DRIVE_ANY_INSTANCE"] = "1"
    r = run([sys.executable, "-c", DRIVER, str(port), method, params], cwd, e)
    expect(r.returncode == 0, f"the driver failed: {r.stdout}{r.stderr}")
    return json.loads(r.stdout.strip().splitlines()[-1])


def main():
    binary = sys.argv[1]
    if os.path.realpath(binary) != os.path.realpath(
            os.path.join(ROOT, "build", "lobole")):
        print("instance_owner_smoke: headless-preview.sh runs build/lobole; "
              "skipped for another binary")
        return 77
    tmp = tempfile.mkdtemp(prefix="lobole_owner_")
    mine, theirs = (os.path.join(tmp, n) for n in ("mine", "theirs"))
    for d in (mine, theirs, os.path.join(tmp, "home"), os.path.join(tmp, "run")):
        os.makedirs(d)
    env = dict(os.environ, HOME=os.path.join(tmp, "home"),
               XDG_RUNTIME_DIR=os.path.join(tmp, "run"),
               XDG_STATE_HOME=os.path.join(tmp, "state"),
               LOBOLE_PREVIEW_CONFIG=os.path.join(tmp, "config"),
               LOBOLE_PORT_CLAIMS_DIR=os.path.join(tmp, "claims"),
               LOBOLE_RENDERER="none", LOBOLE_AUTOSAVE_S="0")
    env.pop("LOBOLE_INSTANCE_OWNER", None)
    # The package as pip leaves it: no checkout around it.
    installed = os.path.join(tmp, "venv", "lib", "site-packages")
    shutil.copytree(os.path.join(ROOT, "python", "lobole"),
                    os.path.join(installed, "lobole"),
                    ignore=shutil.ignore_patterns("__pycache__"))
    port = free_port()
    env["LOBOLE_PREVIEW_LOG"] = os.path.join(tmp, f"app-{port}.log")
    started = run([PREVIEW, "--start", str(port)], mine, env)
    expect(started.returncode == 0,
           f"--start from its own tree failed: {started.stderr}")
    pid = int(open(os.path.join(tmp, "run", "designer-preview",
                                f"{port}.pid")).read())
    try:
        # Another tree's --stop is refused, naming who started it.
        other = run([PREVIEW, "--stop", str(port)], theirs, env)
        expect(other.returncode != 0 and alive(pid),
               f"another tree stopped the instance: {other.stdout}"
               f"{other.stderr}")
        expect(os.path.realpath(mine) in other.stderr,
               f"the refusal does not name the starter: {other.stderr}")

        # The port claimed for one worktree is refused to another, and the
        # worktree's own picker will not hand out a port another tree's
        # instance holds.
        claims = os.path.join(tmp, "home", ".local", "state", "lobole",
                              "port-claims")
        os.makedirs(claims)
        with open(os.path.join(claims, f"{port}.json"), "w") as f:
            json.dump({"port": port, "path": os.path.realpath(theirs)}, f)
        picked = run([sys.executable, PICKER], theirs, env)
        expect(picked.returncode != 0 and str(port) not in picked.stdout,
               f"the picker handed {theirs} its port {port}, which "
               f"{mine}'s instance holds: {picked.stdout}{picked.stderr}")
        claimed = free_port()
        with open(os.path.join(claims, f"{claimed}.json"), "w") as f:
            json.dump({"port": claimed, "path": os.path.realpath(theirs)}, f)
        taken = run([PREVIEW, "--start", str(claimed)], mine, env)
        expect(taken.returncode != 0,
               f"--start took {claimed}, claimed for {theirs}: "
               f"{taken.stdout}")
        expect("claimed" in taken.stderr, f"refusal: {taken.stderr}")

        # Another tree reads it, and is refused what would change it --
        # what is open, or the document -- before anything is sent.
        for method, params in (("new_project", "{}"),
                               ("open_project", '{"path": "/nonexistent.lob"}'),
                               ("add_part", '{"name": "Theirs"}')):
            got = drive(port, theirs, env, method, params)
            expect(got["read"] and got["write"] == "refused" and
                   got["owner"] == os.path.realpath(mine),
                   f"{method} from another tree: {got}")
        got = drive(port, theirs, env, "add_part", '{"name": "Theirs"}',
                    package=installed)
        expect(got["read"] and got["write"] == "refused" and
               got["owner"] == os.path.realpath(mine),
               f"an installed package on another tree's instance: {got}")
        expect("drive_any_instance" in got["message"],
               f"the refusal does not say how to drive it anyway: {got}")
        parts = lambda: [p["name"] for p in json.loads(run(
            [sys.executable, "-m", "lobole.client", str(port), "list_parts"],
            mine, dict(env, PYTHONPATH=os.path.join(ROOT, "python"))
        ).stdout)["parts"]]
        expect("Theirs" not in parts(), "a refused add_part reached the app")
        # Told to, it drives it; and the tree that started it does.
        got = drive(port, theirs, env, "add_part", '{"name": "Theirs"}',
                    anyway=True)
        expect(got["write"] == "sent" and "Theirs" in parts(),
               f"LOBOLE_DRIVE_ANY_INSTANCE=1: {got}")
        got = drive(port, mine, env, "add_part", '{"name": "Mine"}')
        expect(got["write"] == "sent" and "Mine" in parts(),
               f"its own tree: {got}")

        # The starter stops it.
        own = run([PREVIEW, "--stop", str(port)], mine, env)
        expect(own.returncode == 0, f"its own --stop failed: {own.stderr}")
        for _ in range(50):
            if not alive(pid):
                break
            time.sleep(0.1)
        expect(not alive(pid), "the instance outlived its own --stop")
    finally:
        if alive(pid):
            os.kill(pid, 15)

    reg_of = lambda p: os.path.join(tmp, "state", "lobole", "instances",
                                    f"{p}.json")

    def launch(cmd, cwd, port):
        log = open(os.path.join(tmp, f"plain-{port}.log"), "w")
        app = subprocess.Popen(cmd, cwd=cwd, env=env, stdout=log,
                               stderr=subprocess.STDOUT)
        for _ in range(200):
            if os.path.exists(reg_of(port)):
                break
            time.sleep(0.05)
        expect(os.path.exists(reg_of(port)),
               f"no registry entry at {reg_of(port)}")
        expect(json.load(open(reg_of(port))).get("pid") == app.pid,
               "the launch does not run the app as its own pid")
        return app, log

    def finish(app, log):
        if app.poll() is None:
            app.terminate()
            app.wait(timeout=30)
        log.close()

    # The plain form from another tree: owned, so refused here without
    # --force, and taken with it. The registry says who started it.
    port = free_port()
    app, log = launch([PREVIEW, str(port)], theirs, port)
    try:
        expect(json.load(open(reg_of(port))).get("owner")
               == os.path.realpath(theirs),
               f"the registry does not name the starter: "
               f"{open(reg_of(port)).read()}")
        plain = run([PREVIEW, "--stop", str(port)], mine, env)
        expect(plain.returncode != 0 and app.poll() is None,
               f"--stop stopped another tree's instance: {plain.stderr}")
        forced = run([PREVIEW, "--stop", str(port), "--force"], mine, env)
        expect(forced.returncode == 0,
               f"--force did not stop it: {forced.stderr}")
        app.wait(timeout=30)
    finally:
        finish(app, log)

    # An instance no tree started -- the app launched by hand, as a human
    # does -- is never stopped from here, --force or not, and its registry
    # entry carries no owner.
    port = free_port()
    app, log = launch([binary, "--headless", "--remote", str(port)], mine,
                      port)
    try:
        expect("owner" not in json.load(open(reg_of(port))),
               "an instance nobody's tree started names an owner")
        # Read-only to every tree, the one it was launched from included.
        for cwd in (mine, theirs):
            got = drive(port, cwd, env)
            expect(got["read"] and got["write"] == "refused" and
                   got["owner"] is None and "human" in got["message"],
                   f"a human's instance from {cwd}: {got}")
        # But an installed package's user opened it to script it.
        for n, cwd in enumerate((mine, theirs, ROOT)):
            got = drive(port, cwd, env, "add_part",
                        json.dumps({"name": f"Scripted {n}"}),
                        package=installed)
            expect(got["read"] and got["write"] == "sent",
                   f"an installed package on its user's app from {cwd}: "
                   f"{got}")
        for extra in ([], ["--force"]):
            refused = run([PREVIEW, "--stop", str(port)] + extra, mine, env)
            expect(refused.returncode != 0 and app.poll() is None,
                   f"--stop {' '.join(extra)} stopped an instance no tree "
                   f"started: {refused.stdout}{refused.stderr}")
            expect("no worktree started" in refused.stderr,
                   f"refusal: {refused.stderr}")
    finally:
        finish(app, log)
    print("instance_owner_smoke: ok")
    return 0


if __name__ == "__main__":
    sys.exit(main())
