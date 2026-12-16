# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""A headless sway of a test's own, for what only a real Wayland compositor
does: it stops sending frame callbacks to a window it is not showing
(tests/hidden_window_smoke.py, tools/present-bench.py;
docs/rendering/frame-pacing.md#a-window-that-is-not-shown).

It can never reach the developer's session: it gets an XDG_RUNTIME_DIR of its
own, which is where Wayland and sway sockets live, its environment drops
WAYLAND_DISPLAY, DISPLAY and SWAYSOCK, and every command names its socket.

    with NestedSway() as sway:            # raises NoSway when there is none
        with launch(binary, env=sway.env, headless=False) as app:
            sway.hide(app.pid)
            sway.show(app.pid)
"""

import contextlib
import ctypes
import json
import os
import shutil
import signal
import subprocess
import tempfile
import time


class NoSway(RuntimeError):
    """No sway here, or one that cannot start: a skip, not a failure."""


def _die_with_parent():
    """In the child: SIGTERM when the test dies, however it dies, or a killed
    test leaves a compositor running."""
    PR_SET_PDEATHSIG = 1
    ctypes.CDLL(None).prctl(PR_SET_PDEATHSIG, signal.SIGTERM)


class NestedSway:
    def __init__(self, width=1600, height=1000, refresh_hz=60):
        if not shutil.which("sway") or not shutil.which("swaymsg"):
            raise NoSway("sway is not installed")
        self._dir = tempfile.mkdtemp(prefix="lobole-sway-")
        os.chmod(self._dir, 0o700)
        config = os.path.join(self._dir, "config")
        with open(config, "w") as f:
            f.write("xwayland disable\n"
                    "output * mode --custom "
                    f"{width}x{height}@{refresh_hz}Hz\n"
                    "output * bg #202020 solid_color\n"
                    "default_border none\n")
        base = {k: v for k, v in os.environ.items()
                if k not in ("WAYLAND_DISPLAY", "DISPLAY", "SWAYSOCK",
                             "I3SOCK", "WAYLAND_SOCKET", "XDG_CONFIG_HOME",
                             "XDG_STATE_HOME")}
        base["XDG_RUNTIME_DIR"] = self._dir
        self._sock = os.path.join(self._dir, "sway.sock")
        self._log = open(os.path.join(self._dir, "sway.log"), "w")
        self._proc = subprocess.Popen(
            ["sway", "--unsupported-gpu", "-c", config],
            env=dict(base, WLR_BACKENDS="headless", WLR_LIBINPUT_NO_DEVICES="1",
                     SWAYSOCK=self._sock),
            stdout=self._log, stderr=subprocess.STDOUT,
            preexec_fn=_die_with_parent)
        self._base = base
        display = None
        deadline = time.monotonic() + 15
        while time.monotonic() < deadline and self._proc.poll() is None:
            display = next((n for n in sorted(os.listdir(self._dir))
                            if n.startswith("wayland-") and
                            not n.endswith(".lock")), None)
            if display and os.path.exists(self._sock):
                break
            time.sleep(0.05)
        else:
            said = self.log()
            self.close()
            raise NoSway("a headless sway did not start:\n" + said[-2000:])
        # What an app to be shown in it runs with.
        self.env = dict(base, WAYLAND_DISPLAY=display, XDG_SESSION_TYPE="wayland")

    def log(self):
        with contextlib.suppress(OSError):
            with open(os.path.join(self._dir, "sway.log")) as f:
                return f.read()
        return ""

    def command(self, text):
        r = subprocess.run(["swaymsg", "-s", self._sock, "-r", text],
                           env=self._base, capture_output=True, text=True,
                           timeout=10)
        answers = json.loads(r.stdout or "[]")
        if r.returncode != 0 or not all(a.get("success") for a in answers):
            raise RuntimeError(f"swaymsg {text!r}: {r.stdout} {r.stderr}")

    def windows(self):
        """pid -> {"visible", "rect"} of every window, the scratchpad's
        included."""
        r = subprocess.run(["swaymsg", "-s", self._sock, "-r", "-t",
                            "get_tree"], env=self._base, capture_output=True,
                           text=True, timeout=10, check=True)
        found = {}

        def walk(node):
            if node.get("pid") and node.get("type") in ("con", "floating_con"):
                found[node["pid"]] = {"visible": node.get("visible", False),
                                      "rect": node["rect"]}
            for child in node.get("nodes", []) + node.get("floating_nodes", []):
                walk(child)

        walk(json.loads(r.stdout))
        return found

    def wait_visible(self, pid, visible, timeout=15.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            w = self.windows().get(pid)
            if w is not None and w["visible"] == visible:
                return
            time.sleep(0.02)
        raise RuntimeError(f"the window of pid {pid} did not become "
                           f"{'visible' if visible else 'hidden'}")

    def hide(self, pid, to_workspace=None):
        """Into the scratchpad, or to a workspace that is not on screen."""
        where = (f"workspace {to_workspace}" if to_workspace else "scratchpad")
        self.command(f"[pid={pid}] move {where}")
        self.wait_visible(pid, False)

    def resize(self, pid, width, height):
        """A floating window, which a hidden scratchpad one is."""
        self.command(f"[pid={pid}] resize set {width} px {height} px")

    def show(self, pid):
        """Back on screen, from either."""
        self.command(f"[pid={pid}] move workspace current, floating disable")
        self.wait_visible(pid, True)

    def picture(self):
        """What the compositor shows now, as PPM bytes; None without grim."""
        if not shutil.which("grim"):
            return None
        return subprocess.run(["grim", "-t", "ppm", "-"], env=self.env,
                              check=True, capture_output=True,
                              timeout=20).stdout

    def close(self):
        if self._proc.poll() is None:
            self._proc.terminate()
            try:
                self._proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self._proc.kill()
                self._proc.wait()
        self._log.close()
        shutil.rmtree(self._dir, ignore_errors=True)

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()
