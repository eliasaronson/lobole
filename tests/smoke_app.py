#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Launch a Designer instance for a smoke test, and keep what it said.

WHY THIS EXISTS
---------------
Thirty smoke scripts each carried their own copy of this:

    def free_port():
        with socket.socket() as s:
            s.bind(("127.0.0.1", 0))
            return s.getsockname()[1]      # ...and the socket closes HERE

    app = subprocess.Popen([binary, "--headless", "--remote", str(port)],
                           stdout=subprocess.DEVNULL,
                           stderr=subprocess.DEVNULL)

Two problems, and both of them cost real time.

**The port is a race.** The socket is closed before the child binds, so
between those two moments the kernel is free to hand the same port to
somebody else — another one of these scripts, running in parallel under
`ctest -j`. It is a narrow window and a rare failure, which is the worst
combination: rare enough to be dismissed as a flake, common enough to keep
costing a rerun. The app now takes `--remote 0`, which binds a
kernel-chosen port IN THE PROCESS THAT KEEPS IT and reports which. There is
no window left to lose.

**The output went to DEVNULL.** So when one of these tests failed, all
anyone ever saw was an assertion or a socket timeout, with no idea what the
app itself had said — and `fem_smoke` has been failing intermittently for
long enough to earn a line in CLAUDE.md without anyone once seeing its
cause. The log is kept now and printed on failure.

USAGE
-----
    from smoke_app import launch

    with launch(sys.argv[1]) as app:          # exits non-zero and prints the
        d = app.client                      # app's log if anything raises
        d.call("ping")

`launch` yields an object with `.client` (connected), `.port`, `.log()`
and `.proc`. Extra CLI arguments and environment go in as keyword
arguments; a temporary XDG_CONFIG_HOME is set up by default so a suite run
cannot rewrite the developer's own preferences (tests/fem_smoke.py learned
that one the hard way).

A SCOPE AND A CPU SET
---------------------
`scope=Scope(...)` runs the app in its own transient systemd scope
(`systemd-run --user --scope`), with a memory cap, so one app cannot take
the machine and the scope's `memory.peak` is that app's peak; `cpus=` pins
it to a set of CPUs. tools/bench.py launches every measured instance this
way (docs/performance/README.md#the-instance). The scope EXECS the app, so
the pid launched is the app's and its parent is still this process, which
keeps the death signal below working.

THE APP DIES WITH ITS LAUNCHER
------------------------------
Every launch sets LOBOLE_EXIT_WITH_PARENT to this process's pid, so the
kernel sends the app SIGTERM when this process dies — however it dies. The
`finally:` and `with` cleanup here never runs on SIGKILL (a ctest timeout, an
agent stopping a test), and two `--headless --remote 0` instances orphaned
that way were found still serving nothing 16 hours later
(src/app/ParentWatch.h). The death signal follows the THREAD that forked, so
a launch from anything but the main thread is refused rather than left to
kill its app when that thread ends. A launcher that is PID 1 (a container's
entry point) sets nothing: the app refuses 1, and a pid namespace's other
processes die with its init anyway. The app's pid is printed to stderr — kill
it by that, never by a pattern.

A RUN REFUSED ON MEMORY IS A SKIP
---------------------------------
A smoke that solves states `memory_ceiling={"gb", "dofs", "elements"}` --
the most any guard estimates for its largest model, with room. When it
fails and the app refused a run on memory on the way (a refused call's
`insufficient_memory`, or the app's `fem memory refusal:` log record), the
smoke exits 77, its ctest's SKIP_RETURN_CODE, printing why; past the ceiling,
or with none stated, it fails as before
(docs/ui/testing.md#a-run-refused-on-memory, host_load.refused_on_memory).
"""
import contextlib
import dataclasses
import os
import re
import shutil
import subprocess
import sys
import traceback
import tempfile
import threading
import time

from lobole.client import Client  # noqa: E402
import host_load  # noqa: E402

# Every client a smoke makes is strict: an answer holding NaN or infinity
# (sent as null, listed under `nonfinite`) fails the smoke instead of reading
# as a missing value (docs/scripting/rpc.md#what-a-response-carries).
os.environ.setdefault("LOBOLE_REMOTE_STRICT", "1")
# ...and every app a smoke launches checks its own answers against their
# rows before it sends them, so a drift is found on every path, a batch's
# calls and a parked answer included, whatever client asked
# (docs/scripting/rpc.md#the-server-checks-its-answers).
os.environ.setdefault("LOBOLE_STRICT_RETURNS", "1")
# ...and counts none of the calls it refuses: a test refuses on purpose, and
# the tally is of what callers stumble on
# (docs/scripting/rpc.md#what-gets-refused).
os.environ.setdefault("LOBOLE_NO_REFUSAL_TALLY", "1")
# Every app a smoke launches audits the link gates: a part handed to another
# document with a stale following link it never brought up to date aborts
# the app, naming it (docs/modeling/derived.md#nothing-may-miss-a-gate).
os.environ.setdefault("LOBOLE_LINK_AUDIT", "1")

# Both the windowed and the headless path log this; matching either means the
# helper does not care which one it launched.
PORT_RE = re.compile(r"(?:listening on 127\.0\.0\.1:|remote port )(\d+)")


@dataclasses.dataclass
class Scope:
    """A transient systemd scope for one app: `unit` is its name (".scope"
    is added), `memory_max` its MemoryMax. The unit name must be unused."""
    unit: str
    memory_max: str = "8G"

    def argv(self):
        return ["systemd-run", "--user", "--scope", "--quiet", "--collect",
                f"--unit={self.unit}", "-p", f"MemoryMax={self.memory_max}",
                "--"]



# kExitNoRenderer (src/app/StartupReport.h): a WINDOWED app could not
# create a renderer and said why. A smoke that needs a device skips on it
# (77). Matching the message instead broke when the message was rewritten.
EXIT_NO_RENDERER = 3


class NoRendererError(RuntimeError):
    """No renderer can be had: a windowed app exited with kExitNoRenderer
    before it listened, or a --headless one launched with renders=True
    refused renderer_start as no_renderer. A smoke that needs a device skips
    on it (77)."""


def _skip_without_renderer(previous):
    """A NoRendererError nobody caught ends the smoke as a skip (77): no
    device here is an environment, not a defect."""
    def hook(exc_type, exc, tb):
        if issubclass(exc_type, NoRendererError):
            print(f"SKIP: {exc}", file=sys.stderr, flush=True)
            sys.stderr.flush()
            os._exit(77)
        previous(exc_type, exc, tb)
    return hook


sys.excepthook = _skip_without_renderer(sys.excepthook)

def cgroup_dir(pid):
    """The cgroup v2 directory a process lives in, or None."""
    try:
        with open(f"/proc/{pid}/cgroup") as f:
            for line in f:
                if line.startswith("0::"):
                    return "/sys/fs/cgroup" + line[3:].strip()
    except OSError:
        pass
    return None


class LaunchedApp:
    def __init__(self, proc, port, log_path, tmp):
        self.proc = proc
        self.port = port
        self._log_path = log_path
        self._tmp = tmp
        self.client = Client.wait_for(port)

    def log(self):
        try:
            with open(self._log_path) as f:
                return f.read()
        except OSError:
            return ""

    @property
    def tmp(self):
        """This run's own directory: its XDG_STATE_HOME and XDG_CONFIG_HOME
        are under here unless the caller passed its own."""
        return self._tmp

    @property
    def pid(self):
        return self.proc.pid

    def close(self):
        with contextlib.suppress(Exception):
            self.client.close()
        self.proc.terminate()
        try:
            self.proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            self.proc.kill()
        shutil.rmtree(self._tmp, ignore_errors=True)


class AppProcess:
    """What `launch_app` hands back: Popen's cleanup surface, plus a port.

    `terminate`/`wait`/`kill` are mirrored deliberately so the existing
    `finally: app.terminate() ...` block in every smoke script keeps working
    untouched. Migrating those scripts is then a three-line change instead of
    a rewrite, which matters when there are twenty-nine of them.
    """

    def __init__(self, proc, port, log_path, tmp):
        self._proc = proc
        self.port = port
        self._log_path = log_path
        self._tmp = tmp

    def log(self):
        try:
            with open(self._log_path) as f:
                self._last_log = f.read()
        except OSError:
            pass
        return getattr(self, "_last_log", "")

    @property
    def tmp(self):
        """This run's own directory, as LaunchedApp.tmp."""
        return self._tmp

    def terminate(self):
        self._proc.terminate()

    def kill(self):
        self._proc.kill()

    def wait(self, timeout=None):
        try:
            return self._proc.wait(timeout=timeout)
        finally:
            # Read before the directory goes: the excepthook judges a
            # failure on it after a smoke's `finally:` waited.
            self.log()
            shutil.rmtree(self._tmp, ignore_errors=True)

    def poll(self):
        return self._proc.poll()

    def send_signal(self, sig):
        self._proc.send_signal(sig)

    @property
    def pid(self):
        return self._proc.pid


def launch_app(binary, extra_args=(), env=None, timeout=30.0, headless=True,
               scope=None, cpus=None, renders=False, memory_ceiling=None):
    """Start the app on a kernel-chosen port; returns an AppProcess.

    Also installs an excepthook that prints the app's log before an uncaught
    traceback — so a migrated script gains failure diagnosis without a single
    line of its own changing. That is the half nobody had: every one of these
    scripts sent the app's output to DEVNULL, so an intermittent failure
    (fem_smoke, for months) showed an assertion and nothing about why.
    """
    proc, port, log_path, tmp = _spawn(binary, extra_args, env, timeout,
                                       headless, scope, cpus, renders)
    app = AppProcess(proc, port, log_path, tmp)
    if renders:
        _start_renderer(binary, proc, port, log_path, tmp)

    previous = sys.excepthook

    def hook(exc_type, exc, tb):
        said = app.log().strip()
        if issubclass(exc_type, Exception):
            try:
                skip = _skip_on_memory(exc, said, memory_ceiling)
            except AssertionError as grew:
                print(grew, file=sys.stderr)
                skip = False
            if skip:
                sys.stdout.flush()
                os._exit(SKIP)
        if said:
            print("--- lobole log ---\n" + said + "\n--- end ---",
                  file=sys.stderr)
        previous(exc_type, exc, tb)

    sys.excepthook = hook
    return app


SKIP = 77  # ctest SKIP_RETURN_CODE


def _label():
    return os.path.splitext(os.path.basename(sys.argv[0]))[0] or "smoke"


def _skip_on_memory(error, app_log, ceiling):
    """True when the failure `error` met a refusal on memory within
    `ceiling` (said, for the caller to exit SKIP); raises past it."""
    return host_load.refused_on_memory(
        host_load.memory_refusals(error, app_log), ceiling, _label())


@contextlib.contextmanager
def launch(binary, extra_args=(), env=None, timeout=30.0, headless=True,
           scope=None, cpus=None, archive=True, renders=False,
           memory_ceiling=None):
    """Start `binary`, wait for it to name its port, yield a LaunchedApp.

    Raises RuntimeError with the app's own log attached if it never reports a
    port — which is the case that used to present as a bare socket timeout.
    `archive=False` neither prints the log nor keeps the evidence of an
    exception raised inside: for a caller that records its own failures
    (tools/bench.py) and must write nothing under the user's state.
    """
    proc, port, log_path, tmp = _spawn(binary, extra_args, env, timeout,
                                       headless, scope, cpus, renders)
    if renders:
        _start_renderer(binary, proc, port, log_path, tmp)
    app = LaunchedApp(proc, port, log_path, tmp)
    try:
        yield app
    except BaseException as e:
        if not archive:
            raise
        # The whole point: say what the app said, before the traceback.
        said = app.log().strip()
        if isinstance(e, Exception) and _skip_on_memory(e, said,
                                                        memory_ceiling):
            raise SystemExit(SKIP) from e
        if said:
            print("--- lobole log ---\n" + said + "\n--- end ---",
                  file=sys.stderr)
        _archive_failure(said)
        raise
    finally:
        app.close()


def failures_root():
    """Where a failing smoke's evidence is kept.

    `$LOBOLE_SMOKE_FAILURES`, when set. In a linked git worktree (its `.git`
    is a file), the worktree's own `build/smoke-failures`: a worktree is an
    agent's scratch checkout, and its failures do not belong among the
    developer's, in a folder that is theirs. Otherwise the state directory,
    which CI uploads.
    """
    given = os.environ.get("LOBOLE_SMOKE_FAILURES")
    if given:
        return given
    repo = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    if os.path.isfile(os.path.join(repo, ".git")):
        return os.path.join(repo, "build", "smoke-failures")
    return os.path.join(
        os.environ.get("XDG_STATE_HOME",
                       os.path.expanduser("~/.local/state")),
        "lobole", "smoke-failures")


def _archive_failure(app_log):
    """Keep a failing run's evidence somewhere the next run cannot destroy.

    ctest writes a test's output to Testing/Temporary/LastTest.log and the
    NEXT run overwrites it. So the natural response to an intermittent failure
    — run it again — deletes the only record of what happened, and the answer
    is another round of guessing. `fem_async_smoke` has failed three times
    across a month and has never once been diagnosed, for exactly this reason.

    The GUI suite hit the same wall and solved it the same way
    (tools/gui-tests-xvfb.sh archives a failing shard with its filter and
    seed). This is that, for the python smokes: the app's own log plus the
    traceback, under a per-run stamp, capped so old ones cannot accumulate.

    Never raises: a test that fails must report ITS failure, not a filesystem
    error from the code trying to write the failure down.
    """
    try:
        name = os.path.basename(sys.argv[0]).removesuffix(".py") or "smoke"
        root = failures_root()
        os.makedirs(root, exist_ok=True)
        # Keep the last 20; past that the oldest are noise, same rule the GUI
        # archive follows.
        entries = sorted(
            (os.path.join(root, d) for d in os.listdir(root)),
            key=lambda p: os.path.getmtime(p), reverse=True)
        for old in entries[19:]:
            shutil.rmtree(old, ignore_errors=True)
        stamp = time.strftime("%Y%m%d-%H%M%S")
        out = os.path.join(root, f"{stamp}-{name}")
        os.makedirs(out, exist_ok=True)
        if app_log:
            with open(os.path.join(out, "lobole.log"), "w") as f:
                f.write(app_log)
        with open(os.path.join(out, "traceback.txt"), "w") as f:
            traceback.print_exc(file=f)
        with open(os.path.join(out, "reproduce.sh"), "w") as f:
            f.write("#!/bin/sh\n# The command that produced this failure.\n"
                    f"# Intermittent? Run it in a loop, and under load:\n"
                    f"#   tools/with-cpu-load.sh -n $(nproc) -- <this>\n"
                    + " ".join(sys.argv) + "\n")
        os.chmod(os.path.join(out, "reproduce.sh"), 0o755)
        print(f"--- evidence kept in {out} ---", file=sys.stderr)
    except Exception:
        pass


OWNER_FILE = "smoke_app.owner"
SWEEP_MIN_AGE_S = 600


def _alive(pid):
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    except PermissionError:
        return True
    return True


def _sweep_orphaned_scratch():
    """Remove scratch dirs whose launcher AND app are both gone.

    A launcher that was SIGKILLed never ran its rmtree; its app now exits with
    it, but the directory stays. Only a directory that names its owners is
    touched — one without the owner file is not provably ours to delete — and
    a pid that has been reused merely keeps a directory one sweep longer.
    """
    root = tempfile.gettempdir()
    try:
        names = os.listdir(root)
    except OSError:
        return
    for name in names:
        if not name.startswith("designer_smoke_"):
            continue
        path = os.path.join(root, name)
        try:
            with open(os.path.join(path, OWNER_FILE)) as f:
                pids = [int(p) for p in f.read().split()]
        except (OSError, ValueError):
            continue
        # Dead owners alone are not enough: a launcher killed a moment ago
        # (exit_with_parent_smoke does it on purpose) still has a watcher
        # about to read its app.log, and a parallel launch's sweep removed it
        # under the test. Ten minutes is past any reader of a fresh orphan.
        try:
            age = time.time() - os.path.getmtime(os.path.join(path, OWNER_FILE))
        except OSError:
            continue
        if age > SWEEP_MIN_AGE_S and pids and not any(_alive(p) for p in pids):
            shutil.rmtree(path, ignore_errors=True)


# How many times longer than a normal build's a sanitized one takes to bring
# its renderer up: a renderer's start under ASan is 15 s alone against 0.6 s
# (a Vulkan driver's initialiser grows a buffer by realloc, which ASan always
# copies), and past the 30 s guard in a loaded sanitized suite. A launch
# pays it where the renderer starts: the first rendering call
# (_start_renderer), or the launch itself for the window. The build tree
# beside the binary says which it is.
SANITIZED_LAUNCH_SLOWDOWN = 4.0


def sanitized(binary):
    """Whether `binary` is an ASan/UBSan or TSan build."""
    d = os.path.dirname(os.path.abspath(binary))
    for _ in range(3):
        cache = os.path.join(d, "CMakeCache.txt")
        if os.path.exists(cache):
            try:
                with open(cache) as f:
                    text = f.read()
            except OSError:
                return False
            return ("ENABLE_SANITIZERS:BOOL=ON" in text or
                    "ENABLE_TSAN:BOOL=ON" in text)
        d = os.path.dirname(d)
    return False


def check_cost(binary, cond, msg, expect):
    """A COST check's budget: `expect(cond, msg)` on a normal build. Under
    a sanitizer, where the work runs many times its shipped cost, the work
    still runs and only the budget is dropped, printing that it was --
    tests/CostCheck.h's CHECK_COST for a smoke."""
    if sanitized(binary):
        print(f"cost check not made under the sanitizers: {msg}", flush=True)
        return
    expect(cond, msg)

# How long the first rendering call may take on a normal build: a cold
# driver, lavapipe compiling its pipelines, a loaded machine.
RENDERER_START_TIMEOUT = 60.0


# The start-up steps (src/app/StartupReport.h, startup::step) at which a
# machine simply HAS no renderer: no Vulkan loader, no driver (an instance
# with no ICD answers VK_ERROR_INCOMPATIBLE_DRIVER) or no device. Only these
# skip a smoke; a failure past them -- a device that will not be created, a
# renderer that will not initialise -- is the app's own regression, and
# fails it.
_NO_RENDERER_STEPS = ("load Vulkan", "find a graphics device")
_NO_DRIVER_AT = ("create the Vulkan instance", "VK_ERROR_INCOMPATIBLE_DRIVER")


def machine_has_no_renderer(unavailable):
    """True when ping's `renderer.unavailable` {step, result, ...} says the
    machine has no renderer to give, rather than that bringing one up broke."""
    if not unavailable:
        return False
    step = unavailable.get("step", "")
    return (step in _NO_RENDERER_STEPS or
            (step, unavailable.get("result", "")) == _NO_DRIVER_AT)


def _start_renderer(binary, proc, port, log_path, tmp):
    """renders=True: ask renderer_start. Where the machine has no renderer
    (no loader, no driver, no device: machine_has_no_renderer) raise
    NoRendererError, which skips the smoke (77); any other no_renderer is a
    start-up that broke, raised as a failure naming its step."""
    from lobole.client import Client
    timeout = RENDERER_START_TIMEOUT
    if sanitized(binary):
        timeout *= SANITIZED_LAUNCH_SLOWDOWN
    c = Client.wait_for(port)
    try:
        c.request("renderer_start", {}, timeout=timeout)
    except RuntimeError as e:
        if "no_renderer" not in str(e):
            raise
        unavailable = None
        with contextlib.suppress(Exception):
            unavailable = c.request("ping", {})["renderer"]["unavailable"]
        with contextlib.suppress(Exception):
            proc.kill()
        said = ""
        with contextlib.suppress(OSError), open(log_path) as f:
            said = f.read().strip()
        shutil.rmtree(tmp, ignore_errors=True)
        if not machine_has_no_renderer(unavailable):
            raise RuntimeError(
                "the renderer failed to start on a machine that has one "
                f"(renderer.unavailable: {unavailable}): {e}\nIt said:\n"
                + (said or "  (nothing)")) from None
        raise NoRendererError(f"no usable Vulkan device: {e}") from None
    finally:
        with contextlib.suppress(Exception):
            c.close()


def _spawn(binary, extra_args, env, timeout, headless, scope=None,
           cpus=None, renders=False):
    """Launch, wait for the app to name its port, return (proc, port, log, tmp).

    `headless` True runs --headless, False the windowed app. A --headless
    launch with `renders` False sets LOBOLE_RENDERER=none unless the
    caller's env names it, so it cannot pay for a device; `renders` True
    leaves it unset, and the launcher asks renderer_start once the app
    listens. `scope` (a Scope) runs it in a systemd scope of its own, `cpus`
    (a set of CPU numbers) pins it there.
    """
    # The pid named below must be the parent the kernel watches, and that is
    # the forking THREAD: a worker thread that returns would take the app
    # with it, mid-test, for no visible reason.
    if threading.current_thread() is not threading.main_thread():
        raise RuntimeError("smoke_app launches only from the main thread: "
                           "the app exits when the thread that started it "
                           "does (LOBOLE_EXIT_WITH_PARENT)")
    _sweep_orphaned_scratch()
    tmp = tempfile.mkdtemp(prefix="designer_smoke_")
    e = dict(os.environ if env is None else env)
    # Dies with THIS process, even one killed by SIGKILL (see the docstring).
    # Except as PID 1 -- a container's entry point, as in ci-local's pixel
    # gate: the app refuses 1, since an orphan's parent reads 1 too, and it
    # needs no asking, since when a pid namespace's init exits the kernel
    # kills every process left in it.
    if os.getpid() != 1:
        e["LOBOLE_EXIT_WITH_PARENT"] = str(os.getpid())
    else:
        e.pop("LOBOLE_EXIT_WITH_PARENT", None)
    if headless and not renders and "LOBOLE_RENDERER" not in (
            env if env is not None else {}):
        e["LOBOLE_RENDERER"] = "none"
    elif renders and env is None:
        e.pop("LOBOLE_RENDERER", None)
    if headless:
        # No display: these paths run under ctest with no X, and a stray
        # DISPLAY makes it look like the windowed path is wanted. ONLY for
        # them — a smoke that launches the windowed app with --hidden under
        # Xvfb, and stripping DISPLAY there gets it "GLFW Error 65550:
        # Failed to detect any supported platform".
        e.pop("DISPLAY", None)
        e.pop("WAYLAND_DISPLAY", None)
    # set_settings persists immediately headless (no GUI loop to debounce it),
    # so without this a suite run rewrites the developer's real preferences.
    # A caller's own env may name them; the shell's never does -- an agent
    # that exports a scratch XDG_STATE_HOME for its instances would
    # otherwise hand every smoke the same state dir.
    if env is None:
        e.pop("XDG_CONFIG_HOME", None)
        e.pop("XDG_STATE_HOME", None)
    e.setdefault("XDG_CONFIG_HOME", os.path.join(tmp, "config"))
    # ...and its STATE dir, where the recently-opened list, the autosaves and
    # the instance registry live. Without it a suite run pushed temp projects
    # (rig.lob, p.lob, single.lob) into the developer's "recently opened"
    # menu, and an unsaved document's recovery copy sits in that same
    # directory. A test that wants the real one — the MCP pair, which reads
    # the registry from the client side — sets it itself, and setdefault
    # leaves that alone.
    e.setdefault("XDG_STATE_HOME", os.path.join(tmp, "state"))
    # No native message box from a launch nobody is watching: a startup
    # failure or a lost device would otherwise wait for a click that never
    # comes (app/StartupReport.h). A test of the box itself sets "0".
    e.setdefault("LOBOLE_NO_DIALOG", "1")
    # This tree's instance, as headless-preview.sh records it: a client
    # refuses to change an instance another tree or a human started
    # (docs/scripting/README.md#the-instance-registry). A test of an
    # unowned one passes LOBOLE_INSTANCE_OWNER="" in its env.
    e.setdefault("LOBOLE_INSTANCE_OWNER", os.path.dirname(
        os.path.dirname(os.path.abspath(__file__))))

    log_path = os.path.join(tmp, "app.log")
    cmd = [binary]
    if headless:
        cmd.append("--headless")
    cmd += ["--remote", "0", *extra_args]
    if scope is not None:
        cmd = scope.argv() + cmd
    # The affinity is set in the child before it execs, so systemd-run and the
    # app it becomes both inherit it.
    pin = None if cpus is None else (lambda: os.sched_setaffinity(0, cpus))
    with open(log_path, "w") as log:
        proc = subprocess.Popen(cmd, env=e, stdout=log,
                                stderr=subprocess.STDOUT, preexec_fn=pin)
    # Who owns this directory, for the sweep in the next launch.
    with open(os.path.join(tmp, OWNER_FILE), "w") as f:
        f.write(f"{os.getpid()} {proc.pid}\n")
    print(f"smoke_app: lobole pid {proc.pid}, scratch {tmp}",
          file=sys.stderr)

    port = None
    if sanitized(binary) and not headless:
        timeout *= SANITIZED_LAUNCH_SLOWDOWN
    deadline = time.time() + timeout
    while time.time() < deadline:
        if proc.poll() is not None:
            break                      # died; fall through to the report
        try:
            with open(log_path) as f:
                m = PORT_RE.search(f.read())
            if m:
                port = int(m.group(1))
                break
        except OSError:
            pass
        time.sleep(0.05)

    if port is None:
        with contextlib.suppress(Exception):
            proc.kill()
        try:
            with open(log_path) as f:
                said = f.read().strip()
        except OSError:
            said = ""
        shutil.rmtree(tmp, ignore_errors=True)
        code = proc.poll()
        if code == EXIT_NO_RENDERER:
            # The app's own "could not start a renderer" exit. Its message
            # names the cause in words that change; the smokes that skip
            # without a device match this phrase, which stays.
            raise NoRendererError(
                f"no usable Vulkan device: lobole exited {code}, its "
                "no-renderer exit. It said:\n" + (said or "  (nothing)"))
        raise RuntimeError(
            f"lobole never reported a port within {timeout:g}s "
            f"(exit={code}). It said:\n"
            + (said or "  (nothing)"))

    return proc, port, log_path, tmp

