#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Headless end-to-end test of lobole.stages (docs/scripting/sdk.md#staged-pipelines).

Exercises a two-stage pipeline (steel bar under load -> assembly with a motion
study opening stage 1's project), covering:
- skip-if-unchanged (`reused`);
- module import trace: a comment edit reruns nothing; a code edit that
  builds the same -> `rebuilt, unchanged` skipping downstream;
- a stage's saved project damaged after the run: it reruns, and so does the
  stage that opened it (its content, not its stamp alone, is the key);
- changed `params` -> downstream runs and output hash moves;
- `--studies`: rebuild from nothing adopts stored FEM & motion results by input
  hash (`reused` + `from`), `study_status` agrees; changing load solves (`solved`);
- studies off (`default` mode) without current result -> `unchecked`, receipt
  `unverified`, `st.reading(...) == "unchecked"`;
- `--check`: re-solves saved studies (`solve_seconds > 0`), and
  `LOBOLE_STAGES_FORCE_REUSE=1` fails the receipt naming the study;
- `st.memo`: `computed`, `reused`, recomputed under `--recompute`;
- caught broken feature (`regen.ok == False`) and caught `Refused`: fail the
  receipt, exit non-zero, and mark next run stale;
- `cap_s` hang guard (both function stage and `script=` subprocess stage);
- unknown stage name refused naming available stages, `--dry-run`, `LOBOLE_SCRATCH`;
- a stage that saves no project hands on its data's digest: the same data
  is `rebuilt, unchanged` and stops the chain, new data runs the next one,
  and `--dry-run` names the stage that waits on it; an `app=False` stage
  runs without the app; a failed stage's dependents get a failed receipt
  naming it; `st.code_memo` reuses a value across stages while the files
  its code read are unchanged, and puts them in each stage's trace.

Usage: stages_smoke.py <path-to-designer-binary>
"""
import json
import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(HERE))
from lobole.client import Client  # noqa: E402
from smoke_app import launch  # noqa: E402

# What the largest model here needs, with room: a run refused on memory
# within it skips, past it fails (docs/ui/testing.md#a-run-refused-on-memory).
MEMORY_CEILING = {"gb": 0.16, "dofs": 10000, "elements": 2100}


def expect(cond: bool, msg: str) -> None:
    if not cond:
        raise AssertionError(msg)


PIPE_PY = """\
import json
import os
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import mod_s1
import mod_s2
from lobole.stages import Pipeline

cfg = json.loads(Path(os.environ["STAGES_SMOKE_CFG"]).read_text())
out_arg = os.environ.get("STAGES_SMOKE_OUT") or str(Path(__file__).resolve().parent / "out")

def p1():
    return {
        "width": cfg["width"],
        "load_n": cfg["load_n"],
        "run_study": cfg.get("run_study", False),
        "add_req": cfg.get("add_req", False),
        "with_memo": cfg.get("with_memo", False),
        "break_feature_silent": cfg.get("break_feature_silent", False),
        "sleep_s": cfg.get("sleep_s", 0.0),
    }

def p2():
    return {
        "run_motion": cfg.get("run_motion", False),
    }

def check_s1(st):
    if os.environ.get("LOBOLE_STAGES_FORCE_REUSE"):
        return
    sims = st.app.list_simulations()["simulations"]
    for sm in sims:
        for sr in st.app.list_studies(simulation=sm["id"])["studies"]:
            ss = st.app.study_status(id=sr["id"], simulation=sm["id"])
            if not ss.get("solve_seconds") or ss["solve_seconds"] <= 0:
                raise AssertionError(f"expected solve_seconds > 0 in --check, got {ss}")

pipe = Pipeline("pipe", out=out_arg)
pipe.stage("s1", mod_s1.build_s1, params=p1, saves="stages/s1.lob",
           cap_s=cfg.get("cap_s"), check=check_s1)
pipe.stage("s2", mod_s2.build_s2, after=("s1",), params=p2,
           saves="stages/s2.lob")

if __name__ == "__main__":
    pipe.main()
"""

MOD_HELPER_PY = """\
LOAD_SCALE = 1.0
"""

MOD_S1_PY = """\
import time
import mod_helper
from lobole.errors import Refused
from lobole.stages import StageContext

def build_s1(st: StageContext) -> None:
    app = st.app
    width = float(st.params["width"])
    mag = float(st.params["load_n"]) * mod_helper.LOAD_SCALE
    with st.step("model"):
        part = app.part("Bar")
        part.activate()
        part.box("Top", width=width, depth=10.0, height=10.0, name="Bar")
        part.material("steel")
        faces = part.bodies()[0].faces()
        left = [f for f in faces if f.normal and f.normal[0] < -0.9][0]
        right = [f for f in faces if f.normal and f.normal[0] > 0.9][0]
        st.check(app.check_geometry, name="bar geometry")

    with st.step("study"):
        sid = app.add_study(type="static", name="Bend")["id"]
        sim_id = app.list_simulations(subject=part.id)["simulations"][0]["id"]
        app.set_study(id=sid, simulation=sim_id, mesh_size=5.0, converge="never")
        app.add_load(study=sid, simulation=sim_id, type="fixed", face=left.ref)
        app.add_load(study=sid, simulation=sim_id, type="force", face=right.ref,
                     magnitude=mag, direction=[0.0, 0.0, -1.0])
        if st.params.get("add_req"):
            app.require("tip disp", {
                "kind": "study_probe", "document": part.id, "study": sid,
                "face": right.ref, "quantity": "translation",
            }, at_most=50.0)
        if st.params.get("run_study"):
            row = st.study("Bend", simulation=sim_id)
            st.data["disp_mm"] = st.reading(row, "max_displacement_mm.value")

    if st.params.get("with_memo"):
        memo_calls = [0]
        def _calc():
            memo_calls[0] += 1
            return {"v": width * 100.0, "calls": memo_calls[0]}
        st.data["memo_val"] = st.memo(
            "vol", {"h": st.hashes(documents=[part])}, _calc)

    if st.params.get("add_req"):
        st.verify()

    if st.params.get("break_feature_silent"):
        part.activate()
        # Triggers broken regen.ok == False; script ignores return value.
        app.add_feature(feature={
            "type": "Extrude", "name": "BadExt", "sketch_id": 9999,
            "distance": 1.0, "mode": "new_body",
        })
        # Also catch a Refused call and continue.
        try:
            app.delete_part(part="NoSuchTab")
        except Refused:
            pass

    if st.params.get("sleep_s", 0.0) > 0:
        time.sleep(float(st.params["sleep_s"]))
"""

MOD_S2_PY = """\
from lobole.stages import StageContext

def build_s2(st: StageContext) -> None:
    app = st.app
    with st.step("open"):
        app.open_project(path=str(st.saved("s1")))
    with st.step("asm"):
        bar = app.part("Bar", create=False)
        asm = app.assembly("Rig")
        asm.activate()
        o1 = asm.place("Bar", fixed=True, name="base")
        o2 = asm.place("Bar", name="arm")
        mate = asm.revolute(o1, o2, offset=20.0, name="hinge")
        ms = app.add_motion_study(name="Swing", driver=mate["id"],
                                  **{"from": 0.0}, to=45.0, samples=4,
                                  clash_mode="exact")
        if st.params.get("run_motion"):
            row = st.motion(ms["id"], assembly=asm)
            st.data["clean"] = st.reading(row, "clean")
        st.check(asm.check_clashes, name="rig clash")
        bar.activate()
        st.check(app.check_geometry, name="bar in s2")
"""

SCRIPT_PIPE_PY = """\
import sys
from pathlib import Path
from lobole.stages import Pipeline

out_arg = str(Path(__file__).resolve().parent / "out_script")
pipe = Pipeline("spipe", out=out_arg)
pipe.stage("good", script="good_script.py", saves="stages/good.lob")
pipe.stage("slow", script="slow_script.py", cap_s=0.35, saves="stages/slow.lob")
pipe.stage("raises", script="raises_script.py", app=False)

if __name__ == "__main__":
    pipe.main()
"""

GOOD_SCRIPT_PY = """\
from lobole import stages

st = stages.current()
assert st is not None, "stages.current() missing inside script= stage"
p = st.app.part("Chip")
p.activate()
p.box("Top", width=12, depth=12, height=4, name="Chip")
st.check(st.app.check_geometry, name="chip geometry")
st.data["chip_id"] = p.id
"""

SLOW_SCRIPT_PY = """\
import time
from lobole import stages

st = stages.current()
assert st is not None
st.app.part("Temp").box("Top", width=10, depth=10, height=10)
time.sleep(5.0)
"""

# Raises with data a stage would flatten only at its end: the receipt must
# still be written, carrying the error (it once died in json.dump instead,
# and the stage's own failure was lost).
RAISES_SCRIPT_PY = """\
from lobole import stages

st = stages.current()
st.data["harness"] = {"bolts": [complex(1.0, 2.0)]}
raise RuntimeError("the harness did not fit")
"""


CHAIN_PIPE_PY = """\
import json
import os
import sys
from pathlib import Path
from lobole.stages import Pipeline

cfg = json.loads(Path(os.environ["STAGES_SMOKE_CFG"]).read_text())
pipe = Pipeline("chain", out=str(Path(__file__).resolve().parent / "out_chain"))
pipe.stage("base", script="chain_base.py", saves="stages/base.lob")
pipe.stage("calc", script="chain_calc.py", after=("base",))
pipe.stage("report", script="chain_report.py", after=("calc",), app=False)
pipe.stage("broken", script="chain_broken.py", after=("base",),
           params=lambda: {"brk": cfg.get("chain_break", False)})
pipe.stage("downstream", script="chain_report.py", after=("broken",),
           app=False)

if __name__ == "__main__":
    pipe.main()
"""

CHAIN_BASE_PY = """\
from lobole import stages
import chain_memo

st = stages.current()
st.data["design"] = st.code_memo("chain design", chain_memo.design)
st.app.part("Plate").box("Top", width=20, depth=20, height=2)
"""

CHAIN_CALC_PY = """\
import json, os
from pathlib import Path
from lobole import stages
import chain_memo

st = stages.current()
cfg = json.loads(Path(os.environ["STAGES_SMOKE_CFG"]).read_text())
st.data["design"] = st.code_memo("chain design", chain_memo.design)
st.app.open_project(path=str(st.saved("base")))
st.data["value"] = cfg.get("chain_value", 1)
"""

CHAIN_REPORT_PY = """\
import json
from lobole import stages
from lobole.errors import SdkError

st = stages.current()
try:
    st.app.ping()
    st.data["app_refused"] = False
except SdkError:
    st.data["app_refused"] = True
calc = json.loads((st.out / "calc.json").read_text())["data"]
st.data["twice"] = 2 * calc["value"]
"""

CHAIN_BROKEN_PY = """\
import json, os
from pathlib import Path
from lobole import stages

st = stages.current()
if st.params.get("brk"):
    raise SystemExit("the part did not build")
"""

CHAIN_MEMO_PY = """\
import json
from pathlib import Path

def design():
    src = Path(__file__).resolve().parent / "chain_input.json"
    return {"ribs": json.loads(src.read_text())["ribs"] * 2}
"""


def run_cli(workdir: Path, script: Path, port: int, cfg_path: Path,
            *args: str, extra_env: dict[str, str] | None = None
            ) -> subprocess.CompletedProcess[str]:
    env = dict(os.environ, PYTHONUNBUFFERED="1", STAGES_SMOKE_CFG=str(cfg_path))
    pp = str(ROOT / "python")
    old_pp = env.get("PYTHONPATH", "")
    env["PYTHONPATH"] = pp + (os.pathsep + old_pp if old_pp else "")
    if extra_env:
        env.update(extra_env)
    return subprocess.run(
        [sys.executable, "-u", str(script), "--port", str(port), *args],
        cwd=str(workdir), env=env, text=True, capture_output=True,
    )


def read_json(path: Path) -> dict:
    return json.loads(path.read_text(encoding="utf-8"))


def main() -> int:
    binary = os.path.abspath(sys.argv[1])
    work = Path(tempfile.mkdtemp(prefix="lobole_stages_smoke_"))
    try:
        pkg = work / "pkg"
        pkg.mkdir()
        (pkg / "pipe.py").write_text(PIPE_PY, encoding="utf-8")
        (pkg / "mod_helper.py").write_text(MOD_HELPER_PY, encoding="utf-8")
        (pkg / "mod_s1.py").write_text(MOD_S1_PY, encoding="utf-8")
        (pkg / "mod_s2.py").write_text(MOD_S2_PY, encoding="utf-8")
        (pkg / "script_pipe.py").write_text(SCRIPT_PIPE_PY, encoding="utf-8")
        (pkg / "good_script.py").write_text(GOOD_SCRIPT_PY, encoding="utf-8")
        (pkg / "slow_script.py").write_text(SLOW_SCRIPT_PY, encoding="utf-8")
        (pkg / "raises_script.py").write_text(RAISES_SCRIPT_PY,
                                              encoding="utf-8")
        for fname, text in (("chain_pipe.py", CHAIN_PIPE_PY),
                            ("chain_base.py", CHAIN_BASE_PY),
                            ("chain_calc.py", CHAIN_CALC_PY),
                            ("chain_report.py", CHAIN_REPORT_PY),
                            ("chain_broken.py", CHAIN_BROKEN_PY),
                            ("chain_memo.py", CHAIN_MEMO_PY),
                            ("chain_input.json", '{"ribs": 3}')):
            (pkg / fname).write_text(text, encoding="utf-8")
        cfg_path = work / "cfg.json"
        out_dir = pkg / "out"
        pipe_py = pkg / "pipe.py"

        def set_cfg(**kw):
            data = {
                "width": 80.0,
                "load_n": 500.0,
                "run_study": False,
                "run_motion": False,
                "add_req": False,
                "with_memo": False,
                "break_feature_silent": False,
                "sleep_s": 0.0,
                "cap_s": None,
            }
            data.update(kw)
            cfg_path.write_text(json.dumps(data), encoding="utf-8")

        with launch(binary, memory_ceiling=MEMORY_CEILING) as app:
            port = app.port
            d = Client(port, timeout=120)

            # 1. Unknown stage name refused naming valid stages.
            set_cfg()
            res = run_cli(work, pipe_py, port, cfg_path, "--only", "bogus")
            expect(res.returncode != 0, "unknown --only must fail")
            expect("s1" in res.stderr and "s2" in res.stderr,
                   f"refusal should name stages: {res.stderr}")

            # 2. First run builds both; second run reuses both without running.
            res = run_cli(work, pipe_py, port, cfg_path)
            expect(res.returncode == 0, res.stdout + res.stderr)
            r1 = read_json(out_dir / "s1.json")
            r2 = read_json(out_dir / "s2.json")
            summary = read_json(out_dir / "pipe.json")
            expect(r1["schema"] == "lobole.stage-receipt/1", r1)
            expect(r1["ran"] == "built" and r2["ran"] == "built", (r1, r2))
            expect(r1["standing"] == "verified" and r2["standing"] == "verified",
                   (r1, r2))
            expect(summary["standing"] == "verified" and summary["ok"], summary)
            log_lines = (out_dir / "pipe.log").read_text().strip().splitlines()
            expect(log_lines[-1] == "done", log_lines)
            # s1's module trace covers mod_s1 + mod_helper, NOT mod_s2.
            expect(any(k.endswith("mod_s1.py") for k in r1["inputs"]["modules"]),
                   r1["inputs"]["modules"])
            expect(any(k.endswith("mod_helper.py") for k in r1["inputs"]["modules"]),
                   r1["inputs"]["modules"])
            expect(not any(k.endswith("mod_s2.py") for k in r1["inputs"]["modules"]),
                   f"s1 leaked sibling module: {r1['inputs']['modules']}")

            res = run_cli(work, pipe_py, port, cfg_path)
            expect(res.returncode == 0, res.stdout + res.stderr)
            expect(read_json(out_dir / "s1.json")["ran"] == "reused", "s1 reused")
            expect(read_json(out_dir / "s2.json")["ran"] == "reused", "s2 reused")

            # 2b. The receipts name their saved projects relative to the
            # output directory, so a copy of it (another worktree's scratch)
            # reuses every stage; a receipt from before, whose stamp names an
            # absolute path elsewhere, is judged by its files, reused, and
            # rewritten with the relative path.
            r1 = read_json(out_dir / "s1.json")
            expect(r1["output_file"]["path"] == "stages/s1.lob" and
                   r1["outputs"]["saves"] == "stages/s1.lob", r1)
            out_copy = pkg / "out_copied"
            shutil.copytree(out_dir, out_copy)
            legacy = read_json(out_copy / "s2.json")
            legacy["output_file"]["path"] = "/elsewhere/scratch/stages/s2.lob"
            legacy["outputs"]["saves"] = "/elsewhere/scratch/stages/s2.lob"
            (out_copy / "s2.json").write_text(json.dumps(legacy),
                                              encoding="utf-8")
            res = run_cli(work, pipe_py, port, cfg_path,
                          extra_env={"STAGES_SMOKE_OUT": str(out_copy)})
            expect(res.returncode == 0, res.stdout + res.stderr)
            for name in ("s1", "s2"):
                rc_ = read_json(out_copy / f"{name}.json")
                expect(rc_["ran"] == "reused",
                       f"{name} in a copied scratch dir: {rc_['ran']}\n"
                       + res.stdout)
                expect(rc_["output_file"]["path"] == f"stages/{name}.lob",
                       rc_["output_file"])
            # a saved project that changed is still caught in the copy
            lob = out_copy / "stages" / "s1.lob"
            victim = (lob / "project.json") if lob.is_dir() else lob
            if victim.is_dir() or not victim.exists():
                victim = next(p for p in lob.rglob("*") if p.is_file())
            os.utime(victim, ns=(victim.stat().st_atime_ns,
                                 victim.stat().st_mtime_ns + 10**9))
            dry = run_cli(work, pipe_py, port, cfg_path, "--dry-run",
                          extra_env={"STAGES_SMOKE_OUT": str(out_copy)})
            expect("s1: stale (" in dry.stdout and "saved:" in dry.stdout,
                   dry.stdout)
            shutil.rmtree(out_copy)

            # 3. A comment in s1's module reruns nothing; a code edit that
            # builds the same -> --dry-run names module -> s1 rebuilds
            # with `rebuilt, unchanged`, s2 does not run (`reused`).
            (pkg / "mod_s1.py").write_text(
                MOD_S1_PY + "\n# harmless comment\n", encoding="utf-8")
            dry = run_cli(work, pipe_py, port, cfg_path, "--dry-run")
            expect("s1: fresh" in dry.stdout and "s2: fresh" in dry.stdout,
                   f"a comment reran a stage: {dry.stdout}")
            (pkg / "mod_s1.py").write_text(MOD_S1_PY.replace(
                "    app = st.app\n", "    app = st.app\n    _same = 0\n", 1),
                encoding="utf-8")
            dry = run_cli(work, pipe_py, port, cfg_path, "--dry-run")
            expect(dry.returncode == 0, dry.stdout + dry.stderr)
            expect("s1: stale (" in dry.stdout and "mod_s1.py" in dry.stdout,
                   dry.stdout)
            expect("s2: fresh" in dry.stdout, dry.stdout)

            res = run_cli(work, pipe_py, port, cfg_path)
            expect(res.returncode == 0, res.stdout + res.stderr)
            expect(read_json(out_dir / "s1.json")["ran"] == "rebuilt, unchanged",
                   read_json(out_dir / "s1.json"))
            expect(read_json(out_dir / "s2.json")["ran"] == "reused",
                   read_json(out_dir / "s2.json"))

            # A helper's value written another way invalidates only s1.
            (pkg / "mod_helper.py").write_text(
                MOD_HELPER_PY.replace("1.0", "1.0 * 1"), encoding="utf-8")
            res = run_cli(work, pipe_py, port, cfg_path)
            expect(res.returncode == 0, res.stdout + res.stderr)
            expect(read_json(out_dir / "s1.json")["ran"] == "rebuilt, unchanged",
                   read_json(out_dir / "s1.json"))
            expect(read_json(out_dir / "s2.json")["ran"] == "reused",
                   read_json(out_dir / "s2.json"))

            # 3b. s1's saved project damaged after the run: s1 reruns (its
            # output is not what it wrote) and s2 reruns (what it opened
            # is not what it read), rather than either being reused.
            s1_lob = Path(r1["outputs"]["saves"])
            s1_lob = s1_lob if s1_lob.is_absolute() else out_dir / s1_lob
            (s1_lob / "damage.json").write_text("{}", encoding="utf-8")
            dry = run_cli(work, pipe_py, port, cfg_path, "--dry-run")
            expect("s1: stale (" in dry.stdout and "output:" in dry.stdout
                   and "s2: stale (" in dry.stdout and "file:" in dry.stdout,
                   dry.stdout)
            res = run_cli(work, pipe_py, port, cfg_path)
            expect(res.returncode == 0, res.stdout + res.stderr)
            expect(read_json(out_dir / "s1.json")["ran"] != "reused" and
                   read_json(out_dir / "s2.json")["ran"] != "reused",
                   "a damaged output was reused: " + res.stdout)
            dry = run_cli(work, pipe_py, port, cfg_path, "--dry-run")
            expect("s1: fresh" in dry.stdout and "s2: fresh" in dry.stdout,
                   dry.stdout)

            # 4. Changed params value rebuilds s1, moves output hash, runs s2.
            prev_s1_proj = read_json(out_dir / "s1.json")["outputs"]["project"]
            set_cfg(width=92.0)
            dry = run_cli(work, pipe_py, port, cfg_path, "--dry-run")
            expect("s1: stale (" in dry.stdout and "params" in dry.stdout,
                   dry.stdout)
            res = run_cli(work, pipe_py, port, cfg_path)
            expect(res.returncode == 0, res.stdout + res.stderr)
            r1 = read_json(out_dir / "s1.json")
            r2 = read_json(out_dir / "s2.json")
            expect(r1["ran"] == "built" and r1["outputs"]["project"] != prev_s1_proj,
                   r1)
            expect(r2["ran"] == "built", r2)

            # 5. Studies off (`default`) with no current result -> `unchecked`,
            # receipt `unverified`, reading returns "unchecked".
            out_off = work / "out_off"
            env_off = {"STAGES_SMOKE_OUT": str(out_off)}
            set_cfg(run_study=True, run_motion=True, add_req=True)
            res = run_cli(work, pipe_py, port, cfg_path, extra_env=env_off)
            expect(res.returncode == 0, res.stdout + res.stderr)
            r1 = read_json(out_off / "s1.json")
            r2 = read_json(out_off / "s2.json")
            expect(r1["studies"][0]["how"] == "unchecked", r1)
            expect(r1["standing"] == "unverified", r1)
            expect(r1["data"]["disp_mm"] == "unchecked", r1)
            expect(r1["requirements"]["not_pass"][0]["state"] == "unchecked", r1)
            expect(r2["studies"][0]["how"] == "unchecked", r2)
            expect(r2["standing"] == "unverified", r2)
            expect(r2["data"]["clean"] == "unchecked", r2)

            feats = d.call("ping").get("features", {})
            if not (feats.get("fem") and feats.get("mesher")):
                print("stages_smoke: ok as far as it goes without FEM: from "
                      "here every stage stands on a solved study")
                return 0

            # 6. `--studies` solves FEM & motion; rebuild from nothing answers
            # `reused` with `from` naming previous saved project, and `study_status`
            # agrees; changing load solves (`solved`).
            out_st = work / "out_studies"
            env_st = {"STAGES_SMOKE_OUT": str(out_st)}
            set_cfg(run_study=True, run_motion=True, add_req=True, with_memo=True)
            res = run_cli(work, pipe_py, port, cfg_path, "--studies",
                          extra_env=env_st)
            expect(res.returncode == 0, res.stdout + res.stderr)
            r1 = read_json(out_st / "s1.json")
            r2 = read_json(out_st / "s2.json")
            expect(r1["studies"][0]["how"] == "solved", r1)
            expect(r1["standing"] == "verified", r1)
            expect(isinstance(r1["data"]["disp_mm"], float), r1)
            expect(r1["memos"][0]["how"] == "computed", r1)
            expect(r2["studies"][0]["how"] == "solved", r2)
            expect(r2["data"]["clean"] is True, r2)

            # Rebuild from nothing (--force --studies): adopts from previous save!
            res = run_cli(work, pipe_py, port, cfg_path, "--studies", "--force",
                          extra_env=env_st)
            expect(res.returncode == 0, res.stdout + res.stderr)
            r1 = read_json(out_st / "s1.json")
            r2 = read_json(out_st / "s2.json")
            expect(r1["studies"][0]["how"] == "reused", r1)
            expect(r1["studies"][0].get("from") == str((out_st / "stages/s1.lob").resolve()),
                   r1)
            expect(r1["memos"][0]["how"] == "reused", r1)
            expect(r2["studies"][0]["how"] == "reused", r2)
            expect(r2["studies"][0].get("from") == str((out_st / "stages/s2.lob").resolve()),
                   r2)
            # Reopened s1.lob study_status agrees (has_results=True, stale=False).
            d.call("open_project", path=str(out_st / "stages/s1.lob"))
            ss = d.call("study_status", study=r1["studies"][0]["study"])
            expect(ss["has_results"] and not ss["stale"], ss)

            # Change load -> FEM study must solve (`solved`).
            set_cfg(run_study=True, run_motion=True, load_n=850.0,
                    add_req=True, with_memo=True)
            res = run_cli(work, pipe_py, port, cfg_path, "--studies",
                          extra_env=env_st)
            expect(res.returncode == 0, res.stdout + res.stderr)
            r1 = read_json(out_st / "s1.json")
            expect(r1["studies"][0]["how"] == "solved", r1)

            # 7. `--recompute` recomputes study and memo alike.
            res = run_cli(work, pipe_py, port, cfg_path, "--recompute",
                          "--only", "s1", extra_env=env_st)
            expect(res.returncode == 0, res.stdout + res.stderr)
            r1 = read_json(out_st / "s1.json")
            expect(r1["studies"][0]["how"] == "solved", r1)
            expect(r1["memos"][0]["how"] == "computed", r1)

            # 8. `--check` solves every study (`solved`, `solve_seconds` > 0
            # checked inside check_s1) and `LOBOLE_STAGES_FORCE_REUSE=1` fails
            # the receipt naming the study.
            res = run_cli(work, pipe_py, port, cfg_path, "--check",
                          "--only", "s1", extra_env=env_st)
            expect(res.returncode == 0, res.stdout + res.stderr)
            r1 = read_json(out_st / "s1.json")
            expect(r1["ran"] == "checked" and r1["mode"] == "check", r1)
            expect(r1["studies"][0]["how"] == "solved", r1)
            expect(r1["standing"] == "verified", r1)

            res = run_cli(work, pipe_py, port, cfg_path, "--check",
                          "--only", "s1",
                          extra_env={**env_st, "LOBOLE_STAGES_FORCE_REUSE": "1"})
            expect(res.returncode != 0, "forced reuse under --check must fail")
            r1 = read_json(out_st / "s1.json")
            expect(r1["standing"] == "failed", r1)
            expect(any("Bend" in str(f) for f in r1["failures"]), r1["failures"])

            # 9. Feature failing to regenerate + caught Refused, ignored by
            # script -> fails receipt, exit code, and next run's freshness.
            out_fail = work / "out_fail"
            env_fail = {"STAGES_SMOKE_OUT": str(out_fail)}
            set_cfg(break_feature_silent=True)
            res = run_cli(work, pipe_py, port, cfg_path, extra_env=env_fail)
            expect(res.returncode != 0, "silent broken feature / Refused must fail")
            rf = read_json(out_fail / "s1.json")
            expect(rf["standing"] == "failed", rf)
            expect(any("BadExt" in str(f) for f in rf["failures"]),
                   rf["failures"])
            expect(any("delete_part" in str(f) for f in rf["failures"]),
                   rf["failures"])
            expect((out_fail / "pipe.log").read_text().strip().splitlines()[-1]
                   == "failed", "log ends failed")
            dry = run_cli(work, pipe_py, port, cfg_path, "--dry-run",
                          extra_env=env_fail)
            expect("s1: stale (" in dry.stdout and "previous run failed" in dry.stdout,
                   dry.stdout)

            # 10. `cap_s` exceeded stops & fails both function and script stages.
            out_cap = work / "out_cap"
            env_cap = {"STAGES_SMOKE_OUT": str(out_cap)}
            set_cfg(sleep_s=5.0, cap_s=0.35)
            res = run_cli(work, pipe_py, port, cfg_path, "--only", "s1",
                          extra_env=env_cap)
            expect(res.returncode != 0, "function cap_s must fail")
            rcap = read_json(out_cap / "s1.json")
            expect(rcap["standing"] == "failed" and rcap["wall_s"] < 4.0, rcap)
            expect(any("cap_s" in str(f) for f in rcap["failures"]), rcap)

            res = run_cli(work, pkg / "script_pipe.py", port, cfg_path,
                          "--only", "good")
            expect(res.returncode == 0, res.stdout + res.stderr)
            rgood = read_json(pkg / "out_script" / "good.json")
            expect(rgood["standing"] == "verified" and rgood["ran"] == "built",
                   rgood)
            expect(len(rgood["claims"]) == 1 and rgood["data"].get("chip_id"),
                   rgood)
            # An empty `.git` above the pipeline is not a repository: a
            # sandbox mounts one in /tmp for each command it runs, and the
            # runner took it for the repo root, which moved every module
            # key between the two runs.
            (work / ".git").mkdir()
            res = run_cli(work, pkg / "script_pipe.py", port, cfg_path,
                          "--only", "good")
            (work / ".git").rmdir()
            expect(res.returncode == 0, res.stdout + res.stderr)
            expect(read_json(pkg / "out_script" / "good.json")["ran"]
                   == "reused", "good script reused:\n" + res.stdout)

            res = run_cli(work, pkg / "script_pipe.py", port, cfg_path,
                          "--only", "slow")
            expect(res.returncode != 0, "script cap_s must fail")
            rsc = read_json(pkg / "out_script" / "slow.json")
            expect(rsc["standing"] == "failed" and rsc["wall_s"] < 4.0, rsc)
            expect(any("cap_s" in str(f) for f in rsc["failures"]), rsc)

            res = run_cli(work, pkg / "script_pipe.py", port, cfg_path,
                          "--only", "raises")
            expect(res.returncode != 0, "a raising script must fail")
            rr = read_json(pkg / "out_script" / "raises.json")
            expect(rr["standing"] == "failed", rr)
            expect(any("the harness did not fit" in str(f)
                       for f in rr["failures"]), rr["failures"])
            expect(rr["data"]["harness"]["bolts"] == ["(1+2j)"], rr["data"])

            # 11. `LOBOLE_SCRATCH` redirects relative `scratch/...` output.
            scratch_custom = work / "my_scratch"
            set_cfg()
            pipe_rel = pkg / "pipe_rel.py"
            pipe_rel.write_text(PIPE_PY.replace(
                'out_arg = os.environ.get("STAGES_SMOKE_OUT") or str(Path(__file__).resolve().parent / "out")',
                'out_arg = "scratch/relpipe"',
            ), encoding="utf-8")
            res = run_cli(work, pipe_rel, port, cfg_path, "--only", "s1",
                          extra_env={"LOBOLE_SCRATCH": str(scratch_custom)})
            expect(res.returncode == 0, res.stdout + res.stderr)
            expect((scratch_custom / "relpipe" / "s1.json").is_file(),
                   "LOBOLE_SCRATCH redirected out")

            # 12. A stage that saves nothing hands on its data; app=False;
            # a failed stage's dependents; code_memo across stages.
            chain = pkg / "chain_pipe.py"
            out_ch = pkg / "out_chain"
            set_cfg(chain_value=1)
            res = run_cli(work, chain, port, cfg_path, "--keep-going")
            expect(res.returncode == 0, res.stdout + res.stderr)
            rb = read_json(out_ch / "base.json")
            rc = read_json(out_ch / "calc.json")
            rr = read_json(out_ch / "report.json")
            expect(rr["data"] == {"app_refused": True, "twice": 2}, rr)
            expect(rc["outputs"].get("data") and
                   rr["inputs"]["after"]["calc"] ==
                   "data:" + rc["outputs"]["data"], (rc, rr))
            # the design was computed once (base) and reused by calc, whose
            # trace names the memo's module and the file its code read
            expect([m["how"] for m in rb["memos"]] == ["computed"], rb)
            expect([m["how"] for m in rc["memos"]] == ["reused"], rc)
            expect(rc["data"]["design"] == {"ribs": 6}, rc)
            mods = rc["inputs"]["modules"]
            expect(any(k.endswith("chain_memo.py") for k in mods) and
                   any(k.endswith("chain_input.json") for k in mods), mods)

            # calc rebuilt to the same data: `rebuilt, unchanged`, report
            # stays reused
            (pkg / "chain_calc.py").write_text(
                CHAIN_CALC_PY + "_same = cfg.get('unused')\n",
                encoding="utf-8")
            res = run_cli(work, chain, port, cfg_path)
            expect(res.returncode == 0, res.stdout + res.stderr)
            expect(read_json(out_ch / "calc.json")["ran"] ==
                   "rebuilt, unchanged", read_json(out_ch / "calc.json"))
            expect(read_json(out_ch / "report.json")["ran"] == "reused",
                   read_json(out_ch / "report.json"))

            # new data: --dry-run names report as waiting on calc, and the
            # run reruns it
            set_cfg(chain_value=5)
            (pkg / "chain_calc.py").write_text(CHAIN_CALC_PY, encoding="utf-8")
            dry = run_cli(work, chain, port, cfg_path, "--dry-run")
            expect("calc: stale (" in dry.stdout and
                   "report: fresh, unless calc" in dry.stdout, dry.stdout)
            res = run_cli(work, chain, port, cfg_path)
            expect(res.returncode == 0, res.stdout + res.stderr)
            expect(read_json(out_ch / "calc.json")["ran"] == "built",
                   read_json(out_ch / "calc.json"))
            expect(read_json(out_ch / "report.json")["data"]["twice"] == 10,
                   read_json(out_ch / "report.json"))

            # the memo's input moved: computed again, by the first stage
            # that asks
            (pkg / "chain_input.json").write_text('{"ribs": 4}',
                                                  encoding="utf-8")
            res = run_cli(work, chain, port, cfg_path)
            expect(res.returncode == 0, res.stdout + res.stderr)
            rb = read_json(out_ch / "base.json")
            rc = read_json(out_ch / "calc.json")
            expect([m["how"] for m in rb["memos"]] == ["computed"], rb)
            expect(rc["data"]["design"] == {"ribs": 8} and
                   [m["how"] for m in rc["memos"]] == ["reused"], rc)

            # a failed stage: its dependent is not run, and its receipt
            # says why
            set_cfg(chain_value=5, chain_break=True)
            res = run_cli(work, chain, port, cfg_path)
            expect(res.returncode != 0, "a failed stage fails the run")
            rd = read_json(out_ch / "downstream.json")
            expect(rd["standing"] == "failed" and rd["ran"] == "skipped", rd)
            expect("not run: broken failed" in rd["failures"][0]["error"] and
                   "the part did not build" in rd["failures"][0]["error"], rd)
            expect("downstream (not run: broken failed" in res.stdout,
                   res.stdout)

        print("stages_smoke: ok")
        return 0
    finally:
        shutil.rmtree(work, ignore_errors=True)


if __name__ == "__main__":
    sys.exit(main())
