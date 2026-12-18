#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""A build waits for memory another build has claimed, and stops waiting
when that build ends (docs/architecture.md#the-development-loop).

tools/build-jobs sizes -j from a memory budget: the smaller of what is free
now and what the claims of other builds and suites (tools/cpu-claims.sh)
leave of the total, each less the person's reserve. Below two jobs' worth
it waits, naming who holds the memory, rather than starting at -j1. Driven
here against a claims directory of its own, so it never sees, or disturbs,
the real builds on the machine. Headless, no app.
"""
import os
import pathlib
import subprocess
import sys
import tempfile
import time

ROOT = pathlib.Path(__file__).resolve().parent.parent
BUILD_JOBS = ROOT / "tools" / "build-jobs"


def fail(msg):
    print(f"FAIL: {msg}")
    sys.exit(1)


# The machine the test sees: a meminfo file of its own (LOBOLE_MEMINFO), not
# /proc/meminfo. Read from the real one, "nothing claimed: no wait" waited
# whenever other builds left under two compilers' worth free.
TOTAL_MB = 65536
AVAIL_MB = 65536


def total_mb():
    return TOTAL_MB


def build_jobs(claims, **env):
    e = dict(os.environ, LOBOLE_CLAIMS_DIR=str(claims),
             LOBOLE_MEMINFO=str(claims / ".meminfo"),
             LOBOLE_MEM_RESERVE_MB="0", LOBOLE_MEM_WAIT_STEP_S="1")
    e.pop("LOBOLE_MEM_WAIT", None)
    e.update({k: str(v) for k, v in env.items()})
    t0 = time.monotonic()
    r = subprocess.run(["bash", str(BUILD_JOBS)], env=e, text=True,
                       capture_output=True, timeout=120)
    return r, time.monotonic() - t0


def claim(claims, pid, mem_mb, what):
    (claims / str(pid)).write_text(f"8 {mem_mb} {what}\n")


def main():
    with tempfile.TemporaryDirectory() as tmp:
        claims = pathlib.Path(tmp)
        (claims / ".meminfo").write_text(
            f"MemTotal: {TOTAL_MB * 1024} kB\n"
            f"MemAvailable: {AVAIL_MB * 1024} kB\n")

        # Nothing claimed: no wait, at least one job.
        r, took = build_jobs(claims)
        if r.returncode != 0 or not r.stdout.strip().isdigit():
            fail(f"build-jobs failed with no claims: {r.stderr}")
        if "waiting for memory" in r.stderr:
            fail(f"waited with nothing claimed: {r.stderr}")

        # A live build that claimed the whole machine: build-jobs waits,
        # says what for and who holds it, and after its limit goes ahead.
        holder = subprocess.Popen(["sleep", "60"])
        try:
            claim(claims, holder.pid, total_mb(), "build of a test")
            r, took = build_jobs(claims, LOBOLE_MEM_WAIT_S=3)
            if "waiting for memory" not in r.stderr:
                fail(f"did not wait for a claimed machine: {r.stderr!r}")
            if "build of a test" not in r.stderr:
                fail(f"the wait does not name who holds it: {r.stderr!r}")
            if "starting with" not in r.stderr or took < 3:
                fail(f"did not give up after its limit ({took:.1f} s): "
                     f"{r.stderr!r}")
            if r.returncode != 0 or not r.stdout.strip().isdigit():
                fail(f"no job count after giving up: {r.stdout!r}")
        finally:
            holder.kill()
            holder.wait()

        # The holder ends mid-wait: the wait ends then, well before its
        # limit, without giving up.
        holder = subprocess.Popen(["sleep", "3"])
        claim(claims, holder.pid, total_mb(), "a build that ends")
        r, took = build_jobs(claims, LOBOLE_MEM_WAIT_S=60)
        holder.wait()
        if "waiting for memory" not in r.stderr:
            fail(f"did not wait while the build ran: {r.stderr!r}")
        if "starting with" in r.stderr or took > 30:
            fail(f"kept waiting after the build ended ({took:.1f} s): "
                 f"{r.stderr!r}")

        # A claim whose pid is gone counts for nothing, and is removed.
        claim(claims, holder.pid, total_mb(), "a dead build")
        r, _ = build_jobs(claims)
        if "waiting for memory" in r.stderr:
            fail(f"waited for a dead claim: {r.stderr!r}")
        if (claims / str(holder.pid)).exists():
            fail("a dead claim was left behind")

        # LOBOLE_MEM_WAIT=0 never waits.
        holder = subprocess.Popen(["sleep", "60"])
        try:
            claim(claims, holder.pid, total_mb(), "build of a test")
            r, took = build_jobs(claims, LOBOLE_MEM_WAIT=0)
            if "waiting for memory" in r.stderr or took > 10:
                fail(f"LOBOLE_MEM_WAIT=0 waited: {r.stderr!r}")
        finally:
            holder.kill()
            holder.wait()

        # Two processes running claim_jobs at the same instant serialize under
        # .claim.lock: a holder leaves `cap` MB of RAM budget, and each child
        # needs `slice_mb > cap / 2`, so the second must wait for the first.
        cap = 4096
        slice_mb = cap * 2 // 3
        holder = subprocess.Popen(["sleep", "60"])
        try:
            claim(claims, holder.pid, total_mb() - cap, "background cap")
            e = dict(os.environ, LOBOLE_CLAIMS_DIR=str(claims),
                     LOBOLE_MEMINFO=str(claims / ".meminfo"),
                     LOBOLE_MEM_RESERVE_MB="0", LOBOLE_MEM_WAIT_STEP_S="1",
                     LOBOLE_MIN_JOBS="1", LOBOLE_MEM_WAIT_S="60")
            e.pop("LOBOLE_MEM_WAIT", None)
            cmd = (f". '{ROOT}/tools/cpu-claims.sh' && "
                   f"claim_jobs {slice_mb} concurrent && sleep 3")
            t0 = time.monotonic()
            p1 = subprocess.Popen(["bash", "-c", cmd], env=e, text=True,
                                  stdout=subprocess.PIPE, stderr=subprocess.PIPE)
            p2 = subprocess.Popen(["bash", "-c", cmd], env=e, text=True,
                                  stdout=subprocess.PIPE, stderr=subprocess.PIPE)
            _, err1 = p1.communicate(timeout=60)
            _, err2 = p2.communicate(timeout=60)
            took = time.monotonic() - t0
            if p1.returncode != 0 or p2.returncode != 0:
                fail(f"concurrent claim_jobs failed: {err1!r} {err2!r}")
            if "waiting for memory" not in err1 + err2 or took < 5.0:
                fail(f"concurrent claim_jobs did not serialize ({took:.1f} s): "
                     f"err1={err1!r} err2={err2!r}")
        finally:
            holder.kill()
            holder.wait()

        # A claim waiting for memory does not hold .claim.lock while it
        # waits: it did, for up to LOBOLE_MEM_WAIT_S (1800 s), and every
        # other build and suite on the machine queued behind it in silence
        # -- even one that would not have waited at all.
        holder = subprocess.Popen(["sleep", "60"])
        waiter = None
        try:
            claim(claims, holder.pid, total_mb(), "build of a test")
            e = dict(os.environ, LOBOLE_CLAIMS_DIR=str(claims),
                     LOBOLE_MEMINFO=str(claims / ".meminfo"),
                     LOBOLE_MEM_RESERVE_MB="0", LOBOLE_MEM_WAIT_STEP_S="1",
                     LOBOLE_MIN_JOBS="1", LOBOLE_MEM_WAIT_S="30")
            e.pop("LOBOLE_MEM_WAIT", None)
            waiter = subprocess.Popen(
                ["bash", "-c", f". '{ROOT}/tools/cpu-claims.sh' && "
                 f"claim_jobs 1600 waiter"], env=e, text=True,
                stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
            time.sleep(2)  # into its wait
            t0 = time.monotonic()
            r = subprocess.run(
                ["bash", "-c", f". '{ROOT}/tools/cpu-claims.sh' && "
                 f"claim_jobs 1600 passer"], env=dict(e, LOBOLE_MEM_WAIT="0"),
                text=True, capture_output=True, timeout=60)
            took = time.monotonic() - t0
            if r.returncode != 0 or took > 10:
                fail(f"a claim that waits for nothing queued behind one "
                     f"waiting for memory ({took:.1f} s): {r.stderr!r}")
        finally:
            holder.kill()
            holder.wait()
            if waiter is not None:
                waiter.kill()
                waiter.wait()
    print("memory_claims_smoke: ok (a claimed machine waits, an ended "
          "build releases it, a dead claim counts for nothing, concurrent "
          "claims serialize, a wait holds no lock)")


if __name__ == "__main__":
    main()
