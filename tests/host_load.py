#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Is the machine busy with OTHER work? -- the one probe tools/bench.py and
the smokes share (docs/performance/README.md#is-the-machine-busy).

A test that times something is one of two kinds
(docs/ui/testing.md#tests-that-time-things):

- a COST check ("not quadratic", "the cached path is cheaper") reads CPU
  time, which other work does not inflate, and never asks this module;
- a RESPONSIVENESS check ("a ping answers within 1 s while a job runs")
  needs the wall clock, which other work does inflate. It measures inside a
  `Window` (or `Timed`, which also times its body), and `judge` decides:

      with host_load.Window(app.pid) as busy:
          ... time the pings ...
      host_load.judge(busy, slowest < 1.0, f"slowest ping {slowest:.2f} s",
                      expect, "contact_smoke")

A check that holds passes, busy machine or not. One that fails is a failure
on a quiet machine, and SKIPPED, printing why ("18.3 of 22 CPUs busy with
other work"), on a busy one: when the CPU the REST of the machine used --
the machine's total less this process's and the named processes' (the app
under test) -- averaged over a quarter of the CPUs, or a compiler ran. The
1-minute load average cannot answer that: the app's own job threads raise
it. The rest of the test runs either way.
"""
import ctypes
import glob
import json
import os
import subprocess
import sys
import time

HZ = os.sysconf("SC_CLK_TCK")

COMPILERS = {"cc1", "cc1plus", "cc1obj", "lto1", "clang", "clang++", "ld",
             "ld.lld", "ld.gold", "ld.bfd", "mold", "rustc", "ninja"}


def _read(path, default=None):
    try:
        with open(path) as f:
            return f.read()
    except OSError:
        return default


# macOS has no /proc: the machine's total comes from Mach, a process's from
# `ps`. Without them every machine read as idle, and a check that lost its
# CPU to the tests beside it failed instead of being skipped.
MAC = sys.platform == "darwin"


def _ps(*args):
    try:
        return subprocess.run(["ps", *args], capture_output=True, text=True,
                              timeout=10).stdout
    except (OSError, subprocess.SubprocessError):
        return ""


def mac_ticks():
    """host_statistics(HOST_CPU_LOAD_INFO): user, system, idle and nice
    ticks since boot, over every CPU."""
    lib = ctypes.CDLL(None)
    lib.mach_host_self.restype = ctypes.c_uint
    lib.host_statistics.argtypes = [
        ctypes.c_uint, ctypes.c_int, ctypes.POINTER(ctypes.c_uint),
        ctypes.POINTER(ctypes.c_uint)]
    ticks = (ctypes.c_uint * 4)()
    count = ctypes.c_uint(4)
    if lib.host_statistics(lib.mach_host_self(), 3, ticks,
                           ctypes.byref(count)) != 0:
        raise OSError("host_statistics(HOST_CPU_LOAD_INFO) failed")
    return list(ticks)


def ps_time_s(text):
    """Seconds in ps's TIME column: [[DD-]HH:]MM:SS[.cc]."""
    text = text.strip()
    if not text:
        return 0.0
    days, _, rest = text.rpartition("-")
    total = 0.0
    for part in rest.split(":"):
        total = total * 60 + float(part)
    return total + (int(days) * 86400 if days else 0)


def load1():
    return os.getloadavg()[0]


def cpu_count():
    try:
        return len(os.sched_getaffinity(0))
    except (AttributeError, OSError):
        return os.cpu_count() or 1


def busy_limit(cpus=None):
    """How many CPUs of other work make the machine busy: a quarter."""
    return max(1.0, (cpus if cpus is not None else cpu_count()) / 4.0)


def cpu_busy_s():
    """Seconds of CPU every process on the machine has used since boot
    (/proc/stat: user, nice, system, irq, softirq, steal)."""
    if MAC:
        user, system, _idle, nice = mac_ticks()
        return (user + system + nice) / HZ
    f = (_read("/proc/stat") or "cpu 0").splitlines()[0].split()[1:]
    t = [int(x) for x in f] + [0] * 8
    return (t[0] + t[1] + t[2] + t[5] + t[6] + t[7]) / HZ


def proc_cpu_s(pid, children=False):
    """Seconds of CPU one process has used, every thread of it; with
    `children`, also what its waited-for children used (not on macOS,
    whose ps does not say)."""
    if MAC:
        return ps_time_s(_ps("-o", "time=", "-p", str(pid)))
    st = _read(f"/proc/{pid}/stat")
    if not st:
        return 0.0
    f = st[st.rindex(")") + 2:].split()
    used = int(f[11]) + int(f[12])
    if children:
        used += int(f[13]) + int(f[14])
    return used / HZ


def self_cpu_s():
    """This process's CPU, not its children's: an instance it runs is
    counted by name (Foreign.instance, Window's pids), and counting it again
    once reaped would take it off twice."""
    t = os.times()
    return t.user + t.system


def _procs():
    for d in glob.glob("/proc/[0-9]*"):
        pid = int(os.path.basename(d))
        if pid == os.getpid():
            continue
        yield pid, d


def compilers():
    found = []
    if MAC:
        for line in _ps("-A", "-o", "pid=,ucomm=").splitlines():
            pid, _, comm = line.strip().partition(" ")
            if comm.strip() in COMPILERS:
                found.append(f"{comm.strip()}[{pid}]")
        return sorted(found)
    for pid, d in _procs():
        comm = (_read(os.path.join(d, "comm")) or "").strip()
        if comm in COMPILERS:
            found.append(f"{comm}[{pid}]")
    return sorted(found)


class Foreign:
    """The CPU the REST of the machine used while a workload ran, as a load
    (CPUs busy on average): the machine's total less this process's and the
    instances'. The 1-minute load average cannot answer that, since the
    workload's own threads raise it; this can, so a workload is marked busy
    for what others did, never for itself."""

    def __init__(self):
        self.t0 = time.monotonic()
        self.busy0 = cpu_busy_s()
        self.self0 = self_cpu_s()
        self.instances = 0.0

    def instance(self, pid):
        """Count an instance's CPU; call just before it stops."""
        self.instances += proc_cpu_s(pid)

    def load(self):
        wall = time.monotonic() - self.t0
        if wall <= 0:
            return 0.0
        other = (cpu_busy_s() - self.busy0 - (self_cpu_s() - self.self0)
                 - self.instances)
        return max(0.0, other / wall)


class Window:
    """What the rest of the machine did while a responsiveness check ran.
    `pids` are processes under test (the app), alive across the window: what
    they use is theirs, not other work."""

    # /proc/stat counts in clock ticks (10 ms), so a window of a few
    # milliseconds reads a whole tick of anything as several CPUs. A shorter
    # window is judged on a fresh sample of this length instead.
    MIN_SAMPLE_S = 1.0

    def __init__(self, *pids):
        self.pids = [p for p in pids if p]

    def __enter__(self):
        self._start()
        return self

    def __exit__(self, *exc):
        self._stop()
        return False

    def _start(self):
        self.foreign = Foreign()
        self.pid0 = {p: proc_cpu_s(p, children=True) for p in self.pids}
        self.compilers0 = compilers()

    def _stop(self):
        for p in self.pids:
            self.foreign.instances += (proc_cpu_s(p, children=True)
                                       - self.pid0[p])
        self.wall = time.monotonic() - self.foreign.t0
        self.other_cpus = self.foreign.load()
        self.compilers = sorted(set(self.compilers0) | set(compilers()))

    def busy(self):
        """Why this window cannot judge wall time, or None."""
        if self.wall < self.MIN_SAMPLE_S:
            again = Window(*self.pids)
            again._start()
            time.sleep(self.MIN_SAMPLE_S)
            again._stop()
            self.other_cpus = again.other_cpus
            self.compilers = sorted(set(self.compilers) | set(again.compilers))
            self.wall = again.wall
        cpus = cpu_count()
        reasons = []
        if self.other_cpus > busy_limit(cpus):
            reasons.append(f"{self.other_cpus:.1f} of {cpus} CPUs busy with "
                           f"other work")
        if self.compilers:
            reasons.append("a compiler ran: " + ", ".join(self.compilers[:4])
                           + (f" and {len(self.compilers) - 4} more"
                              if len(self.compilers) > 4 else ""))
        return "; ".join(reasons) or None


class Timed(Window):
    """A Window that also times its body: `.seconds`, wall clock."""

    def __enter__(self):
        super().__enter__()
        self.t0 = time.monotonic()
        return self

    def __exit__(self, *exc):
        self.seconds = time.monotonic() - self.t0
        return super().__exit__(*exc)


def judge(window, cond, msg, expect, label):
    """A responsiveness check: passes when `cond` holds; when it does not,
    `expect(False, msg)` on a quiet machine, and on a busy one a printed
    skip naming what kept it busy. Returns whether the check was judged."""
    if cond:
        return True
    reason = window.busy()
    if reason:
        print(f"{label}: skipped a wall-clock check ({msg}): {reason}",
              flush=True)
        return False
    expect(False, msg)
    return True



MEMORY_REFUSAL_LOG = "fem memory refusal: "


def memory_refusals(error=None, app_log=""):
    """The app's refusals on memory a smoke met: the `memory` record of a
    refused call's diagnostic (code `insufficient_memory`), and every
    `fem memory refusal: {json}` line of the app's log -- a refusal that
    reached the smoke some other way (a job's status, a requirement's
    result). Records, never the refusal's words; held against the machine
    only (`machine`): one a test provoked with its own figure is the guard
    under test."""
    found = []
    if getattr(error, "code", None) == "insufficient_memory":
        found.append((getattr(error, "diagnostic", None) or {}).get("memory")
                     or {})
    for line in (app_log or "").splitlines():
        at = line.find(MEMORY_REFUSAL_LOG)
        if at >= 0:
            try:
                found.append(json.loads(line[at + len(MEMORY_REFUSAL_LOG):]))
            except ValueError:
                pass
    return [m for m in found if m.get("machine", True)]


def refused_on_memory(refusals, ceiling, label):
    """Whether a smoke that failed was refused on memory
    (docs/ui/testing.md#a-run-refused-on-memory), for it to SKIP rather
    than fail. `refusals` are memory_refusals(); `ceiling` is what the
    smoke's largest model needs, with room: {"gb", "dofs", "elements"}. An
    estimate past it is a model that grew, and so is a refusal in a smoke
    that states none (None): both raise AssertionError on any machine.
    Within it, prints the skip and its reason and returns True; with no
    refusal, returns False, for the failure to stand."""
    if not refusals:
        return False
    for m in refusals:
        need = m.get("need_bytes", 0)
        dofs = m.get("dofs", 0)
        elements = m.get("elements", 0)
        estimate = (f"{need / 1e9:.3f} GB, {dofs} DOF, {elements} elements "
                    f"({m.get('stage')})")
        if ceiling is None:
            raise AssertionError(
                f"{label}: refused on memory ({estimate}), and the smoke "
                f"states no memory_ceiling: state what its model needs "
                f"(tests/smoke_app.py launch)")
        if (need > ceiling["gb"] * 1e9 or dofs > ceiling.get("dofs", 0)
                or elements > ceiling.get("elements", 0)):
            raise AssertionError(
                f"{label}: refused on memory, and its estimate {estimate} is "
                f"past what the smoke's model needs ({ceiling}): the model "
                f"grew")
    m = refusals[0]
    print(f"{label}: skipped, refused on memory "
          f"({m.get('need_bytes', 0) / 1e9:.3f} GB needed, "
          f"{m.get('available_bytes', 0) / 1e9:.3f} GB free, "
          f"{m.get('stage')})", flush=True)
    return True
