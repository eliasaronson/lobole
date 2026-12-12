#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""A renderer that cannot start says why, and what comes after it copes
(app/StartupReport.h, docs/architecture.md#when-the-renderer-cannot-start,
docs/rendering/README.md#starting-the-renderer-when-first-asked).

All in one scratch XDG_STATE_HOME / XDG_CONFIG_HOME, shared by the launches
below and by nothing else, with LOBOLE_NO_DIALOG=1 (smoke_app's default) so
no box waits for a click. Every --headless case runs with no LOBOLE_RENDERER
and asks renderer_start itself:

  1. no Vulkan driver at all (VK_ICD_FILENAMES=/nonexistent) and no
     software retry (LOBOLE_SOFTWARE_DRIVER=none): renderer_start is refused
     as no_renderer naming the step and VK_ERROR_INCOMPATIBLE_DRIVER, ping
     says unavailable and why, the session serves on (modelling answers),
     no crash report; a second pixel call is refused without trying again.
     LOBOLE_RENDERER=hardware: refused too. LOBOLE_SOFTWARE_DRIVER=lvp is
     refused at start naming both accepted forms;
  1b. the same with the host's lavapipe manifest in LOBOLE_SOFTWARE_DRIVER:
     the bring-up retries on software in the same process (one process
     start), and ping says restarted, fallback and the instance failure.
     LOBOLE_FAULT=software_restart fails the retry too: refused, naming
     both. LOBOLE_FAULT=instance: the retry lands on software, the pid is
     unchanged and the document made before it is intact. instance_crash:
     the process dies in the bring-up, and the next start recovers the
     document from its unsaved slot. A stale graphics-attempt.json naming
     `instance` sends the next bring-up straight to software; one naming the
     first device, on a machine with two, leaves that device out until
     set_settings {gpu_retry}; a bring-up removes the attempt file;
  2. LOBOLE_RENDERER=gpu is refused naming software, hardware and none
     (exit 2);
  3. LOBOLE_FAULT=device_create: with two devices the bring-up lands on the
     second and ping says fallback and why; with one it retries on
     software. Without LOBOLE_ALLOW_DEBUG_CRASH=1 it is refused;
  4. LOBOLE_FAULT=renderer_init:outline: the bring-up goes on, ping names
     the renderer missing; renderer_init:mesh retries on software naming the
     mesh renderer, and with no software retry is refused naming it;
  5. LOBOLE_RENDERER=software: ping says software (no fallback), and the
     path-traced still is refused by name while the quick one renders;
  6. needs a display (tools/xvfb-exec.sh): the WINDOW with no driver ends at
     exit 3, the step and the result in last-startup-failure.txt, which the
     next start's crash_reports names; LOBOLE_FAULT=swapchain lands on the
     next device or ends at exit 3 naming the swapchain; then two windowed
     starts that crash before their first frame (--crash-test) make the
     third start safe mode, which leaves settings.json and imgui.ini byte
     for byte as they were, and says the startup failure once.

Usage: startup_failure_smoke.py <path-to-designer-binary>
"""
import glob
import json
import os
import resource
import shutil
import subprocess
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from smoke_app import NoRendererError, launch  # noqa: E402


def expect(condition, message):
    if not condition:
        raise AssertionError(message)
    print(f"  ok: {message}", flush=True)


def read(path):
    with open(path, encoding="utf-8", errors="replace") as f:
        return f.read()


def run(binary, args, env, timeout=60):
    """A start expected to END: (exit code, what it said)."""
    p = subprocess.run([binary, *args], env=env, capture_output=True,
                       text=True, timeout=timeout)
    return p.returncode, p.stdout + p.stderr


def software_manifest():
    """The host's lavapipe manifest, searched where the loader looks
    (startup::DriverSearchDirs), or None."""
    home = os.path.expanduser("~")
    dirs = [os.environ.get("XDG_CONFIG_HOME") or os.path.join(home, ".config"),
            "/etc",
            os.environ.get("XDG_DATA_HOME") or
            os.path.join(home, ".local", "share")]
    dirs += (os.environ.get("XDG_DATA_DIRS") or
             "/usr/local/share:/usr/share").split(":")
    dirs = [os.path.join(d, "vulkan", "icd.d") for d in dirs if d]
    dirs.append("/run/opengl-driver/share/vulkan/icd.d")
    for d in dirs:
        for f in sorted(glob.glob(os.path.join(d, "*.json"))):
            try:
                with open(f) as fh:
                    lib = json.load(fh)["ICD"]["library_path"]
            except (OSError, ValueError, KeyError, TypeError):
                continue
            if "libvulkan_lvp" in os.path.basename(lib):
                return f
    return None


def process_starts(state_dir):
    """How many processes logged a start under this state dir."""
    n = 0
    for f in glob.glob(os.path.join(state_dir, "lobole", "logs", "*.log")):
        n += read(f).count("Logger initialized")
    return n


def refused(app, method="renderer_start", **params):
    """The refusal of a pixel call, or None when it was accepted."""
    try:
        app.client.call(method, **params)
        return None
    except Exception as e:  # noqa: BLE001 - a refusal, or the app died
        return str(e)


def lazy(base, **extra):
    """An environment for a --headless instance that starts its renderer
    when asked: LOBOLE_RENDERER named (empty), so smoke_app leaves it."""
    return dict(base, LOBOLE_RENDERER="", **extra)


def box(app, name="B"):
    app.client.call("add_feature", feature={
        "type": "Box", "name": name, "on": "Top",
        "width": 10, "depth": 10, "height": 10})


def software_retry_cases(binary, scratch, base):
    lvp = software_manifest()
    if not lvp:
        print("  skip: no lavapipe manifest on this machine: the software "
              "retry has nothing to retry on")
        return
    n = [0]

    def fresh():
        """Its own state dir: what one case leaves must not decide the next."""
        n[0] += 1
        state = os.path.join(scratch, f"sw-state-{n[0]}")
        return state, dict(base, XDG_STATE_HOME=state)

    no_driver = dict(VK_ICD_FILENAMES="/nonexistent",
                     VK_DRIVER_FILES="/nonexistent",
                     LOBOLE_SOFTWARE_DRIVER=lvp)
    state, env = fresh()
    with launch(binary, extra_args=["--autosave", "0"],
                env=lazy(env, **no_driver)) as app:
        r = app.client.call("renderer_start")
        expect(r["state"] == "ready" and r["software"] and r["fallback"] and
               r["restarted"] and r["forced"] == "" and
               "create the Vulkan instance" in r["reason"],
               f"no driver, lavapipe named: retried on {r['device']} in "
               f"process ({r['reason']})")
        expect(app.client.call("ping")["pid"] == app.proc.pid,
               "the same process: a bring-up never re-executes")
        cr = app.client.call("crash_reports")
        expect(cr["reports"] == [], "no crash report")
    expect(process_starts(state) == 1,
           f"one process start in the logs ({process_starts(state)})")

    # The retry fails too: refused, naming both.
    state, env = fresh()
    with launch(binary, extra_args=["--autosave", "0"],
                env=lazy(env, **no_driver, LOBOLE_ALLOW_DEBUG_CRASH="1",
                         LOBOLE_FAULT="software_restart")) as app:
        said = refused(app) or ""
        expect("no_renderer" in said and
               "could not create the Vulkan instance" in said and
               "Software rendering failed too: could not create the "
               "graphics device" in said,
               f"software_restart: refused, naming both ({said[:300]})")
        expect(app.client.call("ping")["renderer"]["state"] == "unavailable",
               "and remembered")
    expect(process_starts(state) == 1,
           f"exactly one process start, no loop ({process_starts(state)})")

    # A bring-up whose instance fails retries in software, in place, with
    # the document as it was.
    state, env = fresh()
    with launch(binary, extra_args=["--autosave", "0"],
                env=lazy(env, LOBOLE_ALLOW_DEBUG_CRASH="1",
                         LOBOLE_FAULT="instance",
                         LOBOLE_SOFTWARE_DRIVER=lvp)) as app:
        box(app, "Kept")
        r = app.client.call("renderer_start")
        expect(r["software"] and r["fallback"] and
               "create the Vulkan instance" in r["reason"],
               f"instance fault: the retry landed on software ({r['device']})")
        ping = app.client.call("ping")
        names = [f["name"] for f in app.client.call("get_state")["features"]]
        expect(ping["pid"] == app.proc.pid and "Kept" in names,
               "same pid, the document intact")

    # A driver that crashes in the bring-up: the document was saved first,
    # and the next start finds it in its unsaved slot.
    state, env = fresh()
    crash_env = lazy(env, LOBOLE_ALLOW_DEBUG_CRASH="1",
                     LOBOLE_FAULT="instance_crash")
    with launch(binary, extra_args=["--autosave", "3600"],
                env=crash_env) as app:
        box(app, "Survivor")
        refused(app)  # the process dies answering it
        app.proc.wait(timeout=30)
        expect(app.proc.returncode != 0,
               f"instance_crash: the bring-up died ({app.proc.returncode})")
    with launch(binary, extra_args=["--autosave", "0"],
                env=dict(env, XDG_STATE_HOME=state)) as app:
        slots = app.client.call("autosave_status")["unsaved_slots"]
        expect(slots, f"the crashed session left its work ({slots})")
        app.client.call("open_project", path=slots[0]["path"])
        names = [f["name"] for f in app.client.call("get_state")["features"]]
        expect("Survivor" in names,
               f"and the document is recovered from it ({names})")
        reports = app.client.call("crash_reports")["reports"]
        expect(reports, "the crash left a report")

    # A start that died creating the instance: the next bring-up goes
    # straight to software.
    state, env = fresh()
    os.makedirs(os.path.join(state, "lobole"))
    attempt = os.path.join(state, "lobole", "graphics-attempt.json")
    with open(attempt, "w") as f:
        json.dump({"stage": "instance", "pid": 0}, f)
    with launch(binary, extra_args=["--autosave", "0"],
                env=lazy(env, LOBOLE_SOFTWARE_DRIVER=lvp)) as app:
        r = app.client.call("renderer_start")
        expect(r["restarted"] and r["software"] and
               "create the Vulkan instance" in r["reason"],
               f"a stale attempt at `instance` goes to software "
               f"({r['reason']})")

    # A start that died on a device: left out, until tried again.
    state, env = fresh()
    with launch(binary, extra_args=["--autosave", "0"], env=dict(env),
                renders=True) as app:
        first = app.client.call("ping")["renderer"]
        devices = app.client.call("get_settings")["devices"]
    if len(devices) < 2 or first["software"]:
        print(f"  skip: one device here ({devices}): leaving it out leaves "
              "nothing to draw on")
    else:
        attempt = os.path.join(state, "lobole", "graphics-attempt.json")
        with open(attempt, "w") as f:
            json.dump({"stage": "device", "device": first["device"],
                       "driver": first["driver"], "pid": 0}, f)
        with launch(binary, extra_args=["--autosave", "0"], env=dict(env),
                    renders=True) as app:
            r = app.client.call("ping")["renderer"]
            expect([d["device"] for d in r["skipped"]] == [first["device"]]
                   and r["device"] != first["device"] and r["fallback"],
                   f"{first['device']} crashed a start: skipped, drawing on "
                   f"{r['device']}")
            again = app.client.call("set_settings",
                                    gpu_retry=first["device"])["renderer"]
            expect(again["device"] == first["device"] and
                   again["skipped"] == [] and not again["fallback"],
                   "after gpu_retry it is used again")
            try:
                app.client.call("set_settings", gpu_retry="No Such GPU")
                expect(False, "gpu_retry of a device not skipped is refused")
            except Exception as e:  # noqa: BLE001 - the refusal's text
                expect("no device is skipped" in str(e),
                       f"gpu_retry of a device not skipped is refused ({e})")
        graphics = os.path.join(state, "lobole", "graphics.json")
        expect(json.load(open(graphics))["skipped"] == [],
               "and graphics.json no longer lists it")

    # A bring-up removes a dead start's attempt file.
    state, env = fresh()
    os.makedirs(os.path.join(state, "lobole"), exist_ok=True)
    attempt = os.path.join(state, "lobole", "graphics-attempt.json")
    with open(attempt, "w") as f:
        json.dump({"stage": "device", "device": "No Such GPU",
                   "driver": "1", "pid": 0}, f)
    with launch(binary, extra_args=["--autosave", "0"], env=dict(env)) as app:
        app.client.call("ping")
        expect(os.path.exists(attempt),
               "an instance that has not started its renderer leaves it")
    with launch(binary, extra_args=["--autosave", "0"], env=dict(env),
                renders=True) as app:
        expect(not os.path.exists(attempt),
               "a bring-up that held removes it")


def main():
    binary = sys.argv[1]
    resource.setrlimit(resource.RLIMIT_CORE, (0, 0))  # crashes on purpose
    scratch = tempfile.mkdtemp(prefix="lobole_startup_smoke_")
    state = os.path.join(scratch, "state")
    config = os.path.join(scratch, "config")
    lobole_state = os.path.join(state, "lobole")
    base = dict(os.environ, XDG_STATE_HOME=state, XDG_CONFIG_HOME=config,
                LOBOLE_NO_DIALOG="1")
    for k in ("LOBOLE_RENDERER", "LOBOLE_FAULT", "LOBOLE_SAFE_MODE",
              "LOBOLE_ALLOW_DEBUG_CRASH"):
        base.pop(k, None)
    headless_env = dict(base)
    headless_env.pop("DISPLAY", None)
    headless_env.pop("WAYLAND_DISPLAY", None)
    failure_file = os.path.join(lobole_state, "last-startup-failure.txt")
    try:
        # 1 -------------------------------------------------------------
        no_driver = dict(VK_ICD_FILENAMES="/nonexistent",
                         VK_DRIVER_FILES="/nonexistent",
                         LOBOLE_SOFTWARE_DRIVER="none")
        with launch(binary, extra_args=["--autosave", "0"],
                    env=lazy(base, **no_driver)) as app:
            said = refused(app) or ""
            expect("no_renderer" in said and
                   "could not create the Vulkan instance" in said and
                   "VK_ERROR_INCOMPATIBLE_DRIVER" in said,
                   "no driver: refused as no_renderer, naming the step and "
                   "the result")
            r = app.client.call("ping")["renderer"]
            expect(r["state"] == "unavailable" and
                   r["unavailable"]["result"] == "VK_ERROR_INCOMPATIBLE_DRIVER",
                   f"ping says unavailable and why ({r['unavailable']})")
            box(app)
            expect(len(app.client.call("get_state")["bodies"]) == 1,
                   "and the session serves on: modelling answers")
            log_before = app.log().count("Rendering: starting the renderer")
            again = refused(app, "screenshot",
                            path=os.path.join(scratch, "x.png")) or ""
            expect("no_renderer" in again and
                   app.log().count("Rendering: starting the renderer")
                   == log_before,
                   "a second pixel call is refused without trying again")
            cr = app.client.call("crash_reports")
            expect(cr["reports"] == [], "no crash report")
        expect(not os.path.exists(failure_file),
               "no last-startup-failure.txt: the instance did not end")
        hard = dict(no_driver, LOBOLE_RENDERER="hardware")
        hard.pop("LOBOLE_SOFTWARE_DRIVER")
        with launch(binary, extra_args=["--autosave", "0"],
                    env=dict(base, **hard)) as app:
            said = refused(app) or ""
            expect("no_renderer" in said and
                   "create the Vulkan instance" in said,
                   "LOBOLE_RENDERER=hardware: no software retry, refused")
        code, said = run(binary, ["--headless", "--remote", "0"],
                         dict(headless_env, LOBOLE_SOFTWARE_DRIVER="lvp"))
        expect(code == 2 and "none" in said and "manifest" in said,
               f"LOBOLE_SOFTWARE_DRIVER=lvp refused naming both ({code})")

        # 1b ------------------------------------------------------------
        software_retry_cases(binary, scratch, base)

        # 2 -------------------------------------------------------------
        code, said = run(binary, ["--headless", "--remote", "0"],
                         dict(headless_env, LOBOLE_RENDERER="gpu"))
        expect(code == 2 and "software" in said and "hardware" in said and
               "none" in said,
               f"LOBOLE_RENDERER=gpu refused naming all three ({code})")

        # 3 -------------------------------------------------------------
        code, said = run(binary, ["--headless", "--remote", "0"],
                         dict(headless_env, LOBOLE_FAULT="device_create"))
        expect(code == 2 and "LOBOLE_ALLOW_DEBUG_CRASH=1" in said,
               "LOBOLE_FAULT without LOBOLE_ALLOW_DEBUG_CRASH is refused")
        faulty = dict(base, LOBOLE_ALLOW_DEBUG_CRASH="1")
        with launch(binary, extra_args=["--autosave", "0"],
                    env=dict(faulty, LOBOLE_FAULT="device_create"),
                    renders=True) as app:
            renderer = app.client.call("ping")["renderer"]
            # Two devices: the next rung. One (CI's lavapipe): the software
            # retry, which the fault does not follow.
            expect(renderer["fallback"] and
                   "VK_ERROR_INITIALIZATION_FAILED at device creation"
                   in renderer["reason"],
                   f"device_create: landed on {renderer['device']}"
                   f"{' (retried)' if renderer['restarted'] else ''}, "
                   f"fallback because {renderer['reason']}")

        # 4 -------------------------------------------------------------
        with launch(binary, extra_args=["--autosave", "0"],
                    env=dict(faulty, LOBOLE_FAULT="renderer_init:outline"),
                    renders=True) as app:
            renderer = app.client.call("ping")["renderer"]
            expect(renderer["missing"] == ["outline"],
                   f"a renderer that failed is named ({renderer['missing']})")
            shot = os.path.join(scratch, "no-outline.png")
            box(app)
            app.client.call("screenshot", path=shot, view="iso")
            expect(os.path.getsize(shot) > 0, "and the rest still draws")
        if software_manifest():
            with launch(binary, extra_args=["--autosave", "0"],
                        env=dict(faulty, LOBOLE_FAULT="renderer_init:mesh"),
                        renders=True) as app:
                renderer = app.client.call("ping")["renderer"]
                expect(renderer["restarted"] and renderer["software"] and
                       "initialise the mesh renderer" in renderer["reason"],
                       "no mesh renderer: retried on software, naming it "
                       f"({renderer['reason']})")
        with launch(binary, extra_args=["--autosave", "0"],
                    env=lazy(faulty, LOBOLE_SOFTWARE_DRIVER="none",
                             LOBOLE_FAULT="renderer_init:mesh")) as app:
            said = refused(app) or ""
            expect("no_renderer" in said and
                   "initialise the mesh renderer" in said,
                   "no mesh renderer and no retry: refused, naming it")

        # The launcher's renders=True skips only a machine with no
        # renderer to give; a bring-up that broke fails the smoke. Each in a
        # state dir of its own: the launcher kills an instance it gives up
        # on, and what that leaves is not the later cases' to read.
        own = os.path.join(scratch, "renders-state")
        try:
            with launch(binary, extra_args=["--autosave", "0"],
                        env=dict(faulty, LOBOLE_SOFTWARE_DRIVER="none",
                                 LOBOLE_FAULT="renderer_init:mesh",
                                 XDG_STATE_HOME=own + "-broke"),
                        renders=True):
                pass
            outcome = "started"
        except NoRendererError as e:
            outcome = f"skipped ({e})"
        except RuntimeError as e:
            outcome = "failed" if "initialise the mesh renderer" in str(e) \
                else f"failed without naming the step ({e})"
        expect(outcome == "failed",
               f"renders=True: a renderer that broke fails, not skips "
               f"({outcome[:300]})")
        try:
            with launch(binary, extra_args=["--autosave", "0"],
                        env=dict(base, **no_driver,
                                 XDG_STATE_HOME=own + "-none"),
                        renders=True):
                pass
            outcome = "started"
        except NoRendererError:
            outcome = "skipped"
        except RuntimeError as e:
            outcome = f"failed ({e})"
        expect(outcome == "skipped",
               f"renders=True: no driver at all skips ({outcome[:300]})")

        # 5 -------------------------------------------------------------
        with launch(binary, extra_args=["--autosave", "0"],
                    env=dict(base, LOBOLE_RENDERER="software"),
                    renders=True) as app:
            renderer = app.client.call("ping")["renderer"]
            expect(renderer["software"] and renderer["type"] == "software"
                   and not renderer["fallback"] and
                   renderer["forced"] == "software",
                   f"LOBOLE_RENDERER=software draws on {renderer['device']}"
                   ", not called a fallback")
            expect(not renderer["ray_tracing"], "with no path tracer")
            box(app)
            r = app.client.call("render_still", width=32, height=24,
                                samples=1, fit=True,
                                path=os.path.join(scratch, "rt.png"))
            expect(not r["ok"] and "software device" in r["error"],
                   f"the path-traced still says why ({r['error']})")
            quick = os.path.join(scratch, "quick.png")
            r = app.client.call("render_still", mode="quick", width=32,
                                height=24, fit=True, path=quick)
            expect(r["ok"] and os.path.getsize(quick) > 0,
                   "the quick still renders")

        # 6 -------------------------------------------------------------
        if not os.environ.get("DISPLAY"):
            print("  skip: the windowed half needs a display "
                  "(tools/xvfb-exec.sh)")
            return
        windowed = ["--hidden", "--remote", "0", "--autosave", "0"]
        env = dict(base, VK_ICD_FILENAMES="/nonexistent",
                   VK_DRIVER_FILES="/nonexistent",
                   LOBOLE_SOFTWARE_DRIVER="none")
        code, said = run(binary, windowed, env)
        expect(code == 3, f"windowed, no driver: exit 3 ({code})")
        expect("could not create the Vulkan instance" in said and
               "VK_ERROR_INCOMPATIBLE_DRIVER" in said,
               "stderr names the step and the result")
        expect(os.path.exists(failure_file), "last-startup-failure.txt written")
        text = read(failure_file)
        expect("could not create the Vulkan instance" in text and
               "--safe-mode" in text and "The log of this start:" in text,
               "the file says the same, with the way out and the log")
        crashes = os.path.join(lobole_state, "crashes")
        expect(not os.path.isdir(crashes) or not os.listdir(crashes),
               "no crash report: a start that said why has not crashed")
        with launch(binary, extra_args=["--autosave", "0"],
                    env=dict(base)) as app:
            lsf = app.client.call("crash_reports")["last_startup_failure"]
            expect(lsf and "could not create the Vulkan instance" in lsf["text"],
                   "the next start's crash_reports names the startup failure")
        # The box itself, through a stand-in `zenity` that records what it
        # was asked and "clicks" OK; then with no box tool at all and no
        # session bus, where the chain must end at the text file, not hang.
        # (A real desktop notification would reach the developer's session:
        # the bus address is pointed nowhere.)
        fake = os.path.join(scratch, "bin")
        os.makedirs(fake)
        asked = os.path.join(scratch, "zenity-asked.txt")
        with open(os.path.join(fake, "zenity"), "w") as f:
            f.write(f"#!/bin/sh\nprintf '%s\\n' \"$@\" > '{asked}'\nexit 0\n")
        os.chmod(os.path.join(fake, "zenity"), 0o755)
        boxed = dict(base, LOBOLE_NO_DIALOG="0", VK_ICD_FILENAMES="/nonexistent",
                     VK_DRIVER_FILES="/nonexistent",
                     LOBOLE_SOFTWARE_DRIVER="none",
                     DBUS_SESSION_BUS_ADDRESS="unix:path=/nonexistent")
        # PATH is the stand-in alone: a real zenity on this machine would put
        # a box on the virtual display that nobody clicks.
        p = subprocess.Popen([binary, *windowed], env=dict(boxed, PATH=fake),
            stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        p.communicate(timeout=60)
        expect(p.returncode == 3, f"windowed, no driver: exit 3 "
               f"({p.returncode})")
        expect(os.path.exists(asked) and "--error" in read(asked) and
               "could not" in read(asked) and "--safe-mode" in read(asked),
               "the box was shown, with the message and the way out")
        empty = os.path.join(scratch, "nobin")
        os.makedirs(empty)
        os.remove(failure_file)
        p = subprocess.Popen(
            [binary, *windowed],
            env=dict(boxed, PATH=empty),
            stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        p.communicate(timeout=60)
        expect(p.returncode == 3 and os.path.exists(failure_file),
               "no box tool, no bus: exit 3, the text file, no hang")
        try:
            with launch(binary, extra_args=["--autosave", "0", "--hidden"],
                        env=dict(faulty, LOBOLE_FAULT="swapchain"),
                        headless=False) as app:
                renderer = app.client.call("ping")["renderer"]
                expect(renderer["fallback"] and
                       "at swapchain setup" in renderer["reason"],
                       f"swapchain: landed on {renderer['device']}")
        except RuntimeError as e:
            expect("exit=3" in str(e) and "at swapchain setup" in str(e),
                   "swapchain on a one-device display: exit 3, naming it")
        # The fault above may have written a failure of its own; (1)'s is the
        # one the safe-mode start below should say.
        with open(failure_file, "w") as f:
            f.write(text)

        os.makedirs(os.path.join(config, "lobole"), exist_ok=True)
        settings_path = os.path.join(config, "lobole", "settings.json")
        ini_path = os.path.join(config, "lobole", "imgui.ini")
        with open(settings_path, "w") as f:
            f.write('{\n  "ui_font_scale": 1.2,\n  "shadows": false\n}\n')
        with open(ini_path, "w") as f:
            f.write("[Window][Debug##Default]\nPos=60,60\nSize=400,400\n")
        before = (open(settings_path, "rb").read(), open(ini_path, "rb").read())
        for n in (1, 2):
            code, said = run(binary, windowed + ["--crash-test"], base)
            expect(code < 0 or code > 128,
                   f"windowed start {n} crashed before its first frame "
                   f"({code})")
        with launch(binary, extra_args=["--autosave", "0", "--hidden"],
                    env=dict(base), headless=False) as app:
            ping = app.client.call("ping")
            expect(ping["safe_mode"], "the third start is safe mode")
            log = app.log()
            expect("the last 2 starts crashed before the window drew" in log,
                   "and says why")
            expect("The last start found no renderer" in log,
                   "and says the startup failure once")
            # A setting changed in safe mode lasts the session only; and
            # ImGui writes its layout every 5 s, which must land elsewhere.
            app.client.call("set_settings", ui_font_scale=1.4)
            time.sleep(6)
        after = (open(settings_path, "rb").read(), open(ini_path, "rb").read())
        expect(after[0] == before[0], "settings.json is byte-identical")
        expect(after[1] == before[1], "imgui.ini is byte-identical")
        good = os.path.join(lobole_state, "last-good-start")
        expect(os.path.exists(good), "the safe-mode window drew: a good start")
        with launch(binary, extra_args=["--autosave", "0", "--hidden"],
                    env=dict(base), headless=False) as app:
            expect(not app.client.call("ping")["safe_mode"],
                   "the next start is normal again")
    finally:
        shutil.rmtree(scratch, ignore_errors=True)


if __name__ == "__main__":
    main()
