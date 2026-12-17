#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""A `script=` stage dies with the pipeline that runs it
(docs/scripting/sdk.md#staged-pipelines).

A script stage runs in a session of its own (so a cap_s can stop all of
it), which a kill of its build.py does not reach: the stage went on driving
the app. Here a pipeline's only stage (app=False, no app needed) starts a
child of its own and sleeps; the pipeline is killed by its pid, and the
stage and its child must be gone within seconds.
"""
import os
import signal
import subprocess
import sys
import tempfile
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent

PIPE_PY = """\
from pathlib import Path
from lobole.stages import Pipeline

pipe = Pipeline("orphan", out=str(Path(__file__).resolve().parent / "out"))
pipe.stage("sleepy", script="sleepy.py", app=False, cap_s=120)

if __name__ == "__main__":
    pipe.main()
"""

SLEEPY_PY = """\
import os
import subprocess
import sys
import time
from pathlib import Path

here = Path(__file__).resolve().parent
child = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(120)"])
(here / "pids.tmp").write_text(f"{os.getpid()} {child.pid}")
os.replace(here / "pids.tmp", here / "pids")
time.sleep(120)
"""


def alive(pid: int) -> bool:
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    # a zombie is gone for every purpose here; its parent has not reaped it
    try:
        with open(f"/proc/{pid}/stat", encoding="utf-8") as f:
            return f.read().rsplit(")", 1)[1].split()[0] != "Z"
    except OSError:
        return True


def main() -> int:
    with tempfile.TemporaryDirectory(prefix="stages_parent_") as tmp:
        work = Path(tmp)
        (work / "build.py").write_text(PIPE_PY)
        (work / "sleepy.py").write_text(SLEEPY_PY)
        env = dict(os.environ, PYTHONUNBUFFERED="1")
        old = env.get("PYTHONPATH", "")
        env["PYTHONPATH"] = str(ROOT / "python") + (os.pathsep + old
                                                    if old else "")
        parent = subprocess.Popen(
            [sys.executable, "-u", str(work / "build.py"), "--port", "1"],
            cwd=str(work), env=env, stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL)
        pids = work / "pids"
        stage = child = 0
        try:
            deadline = time.monotonic() + 60.0
            while not pids.exists():
                if parent.poll() is not None:
                    raise AssertionError(
                        f"the pipeline exited ({parent.returncode}) before "
                        "its stage started")
                if time.monotonic() > deadline:
                    raise AssertionError("the stage never started")
                time.sleep(0.05)
            stage, child = (int(x) for x in pids.read_text().split())
            if not (alive(stage) and alive(child)):
                raise AssertionError("the stage and its child run")
            os.kill(parent.pid, signal.SIGKILL)
            parent.wait()
            deadline = time.monotonic() + 5.0
            while (alive(stage) or alive(child)) and \
                    time.monotonic() < deadline:
                time.sleep(0.05)
            left = [f"{what} {pid}" for what, pid in
                    (("stage", stage), ("its child", child)) if alive(pid)]
            if left:
                raise AssertionError(
                    "killed its pipeline, left running: " + ", ".join(left))
        finally:
            for pid in (stage, child):
                if pid and alive(pid):
                    os.kill(pid, signal.SIGKILL)
            if parent.poll() is None:
                parent.kill()
                parent.wait()
    print("stages_parent: a killed pipeline takes its stage and the "
          "stage's child with it")
    return 0


if __name__ == "__main__":
    sys.exit(main())
