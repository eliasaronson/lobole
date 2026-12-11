#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Headless end-to-end test of lobole.stages (docs/scripting/sdk.md#staged-pipelines).

Exercises a two-stage pipeline (steel bar under load -> assembly with a motion
study opening stage 1's project), covering:
- skip-if-unchanged (`reused`);
- module import trace + comment edit -> `rebuilt, unchanged` skipping downstream;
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
- unknown stage name refused naming available stages, `--dry-run`, `LOBOLE_SCRATCH`.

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

        with launch(binary) as app:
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

            # 3. Comment in s1's module -> --dry-run names module -> s1 rebuilds
            # with `rebuilt, unchanged`, s2 does not run (`reused`).
            (pkg / "mod_s1.py").write_text(
                MOD_S1_PY + "\n# harmless comment\n", encoding="utf-8")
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

            # Comment in static helper module also invalidates only s1.
            (pkg / "mod_helper.py").write_text(
                MOD_HELPER_PY + "\n# helper comment\n", encoding="utf-8")
            res = run_cli(work, pipe_py, port, cfg_path)
            expect(res.returncode == 0, res.stdout + res.stderr)
            expect(read_json(out_dir / "s1.json")["ran"] == "rebuilt, unchanged",
                   read_json(out_dir / "s1.json"))
            expect(read_json(out_dir / "s2.json")["ran"] == "reused",
                   read_json(out_dir / "s2.json"))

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
            res = run_cli(work, pkg / "script_pipe.py", port, cfg_path,
                          "--only", "good")
            expect(res.returncode == 0, res.stdout + res.stderr)
            expect(read_json(pkg / "out_script" / "good.json")["ran"]
                   == "reused", "good script reused")

            res = run_cli(work, pkg / "script_pipe.py", port, cfg_path,
                          "--only", "slow")
            expect(res.returncode != 0, "script cap_s must fail")
            rsc = read_json(pkg / "out_script" / "slow.json")
            expect(rsc["standing"] == "failed" and rsc["wall_s"] < 4.0, rsc)
            expect(any("cap_s" in str(f) for f in rsc["failures"]), rsc)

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

        print("stages_smoke: ok")
        return 0
    finally:
        shutil.rmtree(work, ignore_errors=True)


if __name__ == "__main__":
    sys.exit(main())
