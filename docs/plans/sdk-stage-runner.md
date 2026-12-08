# A stage runner in the SDK

## The problem

A generator of any size is a pipeline: stages that each build or open a
project, check it, save it and write a receipt. Every generator has written
that pipeline itself, and the largest wrote all of it:

- `generators/fs_ev/build.py` keys each stage on a hash of the generator
  FILES it read (an audit-hook trace of every import and `open`, with a
  static import closure as its fallback) and on the size and mtime of the
  stage projects it opens. A comment edit re-runs an hour of studies; a
  project copied or re-saved unchanged is "changed"; and nothing in the key
  says what the stage built.
- `generators/fs_ev/fs_studies.py` is a second study cache beside the app's:
  result rows in JSON, keyed on hashes the script makes of its own design
  dictionaries (`fs_aero.geometry_key`, `fs_bodywork.geometry_key`,
  `stage_frame.beam_key`, a `VERSION` constant to bump by hand). It exists
  because a stage rebuilds its project from nothing, and the app's stored
  results (keyed on `fem::StudyInputKey`) are lost with the old project.
  `--check` once reported cached rows and solved nothing.
- `Receipt` is copied in `stage_car.py` and `stage_frame.py`, and each other
  stage keeps a dict. A body the app refused is printed as `!!` and the
  stage goes on (`fs_car.build_systems`, `stage_systems.py`): the receipt is
  written, the stage is recorded as built, and a part is empty.
- `stage_car.py` has its own `input_key` (every `*.py` in the directory),
  its own clash cache and its own render cache, each keyed on it.
- `generators/pantilt/run_all.sh` and `generators/chess/run_all.sh` are the
  same idea in bash (`--from`, `--skip`, `stages/<stage>.lob`); `om615.py`
  and `watch.py` take `--stage`; the single-script generators (`clock`,
  `engine`, `planetary`, `woodcutter`, …) each time their own steps and
  write their own `<name>.json`.

The app already holds the hashes that answer "is this still the model that
result was for": a study's and a motion study's input hash, the part and
assembly keys requirements go stale by (`PartKey`, `AssemblyKey` in
`src/remote/RemoteRequirements.cpp`), `reused` on every run. The SDK has
`components.py` (a declared fingerprint per generated part) and
`validation.py` (preview / local / full). fs_ev uses none of it.

## The shape of the fix

One module, `python/lobole/stages.py`, and two small RPCs it needs.

**The rule the design rests on: a result is valid for the model the app
hashed, never for the script that asked.** The generator's files decide one
thing only, whether the BUILD has to run again to find out what it makes.
Everything that costs time after the build (studies, sweeps, renders, the
stages downstream) is keyed on what the build produced, by the app's own
hashes.

### In the app

**`input_hashes`** (`src/remote/RemoteProject.cpp`; read-only). Takes
`documents?` [slot ids], `studies?` [{`document`, `study`}],
`motion_studies?` [{`document`, `study`}], `variables?` [names], and answers
each one's current hash as `inputhash::Hex`, with `project`, the hash over
every document and the project's variables. No argument: every document.
The hashes are the ones that exist: a part's is `PartKey`, an assembly's
`AssemblyKey`, a study's `fem::StudyInputKey` as a run would compute it
(nothing is meshed or solved), a motion study's `motion::InputKey`. They
are stable across a save and reopen, which `validation_revision` (instance
pointers and session versions) is not. `PartKey`, `AssemblyKey` and the
variable hash move out of `RemoteRequirements.cpp` into
`src/remote/InputKeys.{h,cpp}` so both callers share one definition; the
[script evidence](script-evidence-requirements.md) plan reads the same
function for a reported requirement's inputs.

**`adopt_results {path}`** (`src/remote/RemoteSimulation.cpp`,
`RemoteMotion.cpp`; `NotInBatch`, it reads outside the document). Reads the
FEM and motion results saved in the project at `path` and installs each one
whose stored input hash equals the current input hash of a study in the
open project, matched by hash, not by id or name. It answers a row per
study of the open project: `{document, study, name, input_hash, adopted:
true | false, from?}`. A result with no match is left where it is; a study
with no match keeps what it has. Nothing is solved. `path` missing or not a
project is refused before anything is installed. This is what makes the
previous saved project the study cache for a stage that rebuilds from
nothing, with the app deciding the match.

### `lobole.stages`

```python
from lobole.stages import Pipeline

p = Pipeline("fs_ev", out="scratch/fs_ev")

@p.stage("frame", saves="frame.lob", params=F.params, cap_s=1800)
def frame(st):                      # st.app is the stage's App
    with st.step("build"):
        build_frame(st.app, ...)
    for s in studies:
        st.study(s)                 # solved, reused or unchecked: said
    st.data["mass_kg"] = ...        # the script's own numbers

p.stage("corner", script="stage_corner.py", after=["suspension"],
        saves="corner.lob")         # a stage that is its own script
p.main()
```

**A stage** is a function, or a script run as a subprocess under a hang
guard (`cap_s`; the script reaches its stage with `stages.current()`). It
declares:

- `after`: the stages whose saved projects it opens;
- `params`: the values it is built from (a dict, or a callable returning
  one), hashed as canonical JSON. This is where a design dictionary goes
  instead of a `geometry_key`;
- `saves`: the project it leaves.

**Its inputs** are the `project` hash each `after` stage recorded as its
output, the hash of `params`, the run's mode, and the digest of the
generator modules the stage loaded on its last run (the import trace
`build.py` has, moved into the SDK; modules under the pipeline's own
directory and any `roots=` it names). **Its output** is `input_hashes` of
the project it saved, per document and whole, written in its receipt.

**Skip-if-unchanged.** A stage whose inputs equal its receipt's, whose
receipt did not fail, and whose saved project is the file the receipt
describes, is not run, and says which. A stage that does run and saves a
project with the same output hash as before says `rebuilt, unchanged`, and
the stages after it see no change: an edit to a comment, a refactor, or a
changed helper another stage happens to import costs one build and nothing
downstream. `--dry-run` prints, per stage, fresh or stale and which input
moved.

**Studies** go through `st.study(study, timeout_s=)`, `st.motion(study)`,
and the row each returns is in the receipt: `{study, name, input_hash, how:
"solved" | "reused" | "unchecked", solve_s?, from?}`.

| mode | what `st.study` does |
|---|---|
| default (studies off) | reads the stored result if `study_status` says it is current: `reused`; else `unchecked`, with no numbers |
| `--studies` | `run_study`; the app answers by input hash, and `how` is its `reused` |
| `--recompute` | `run_study {recompute: true}`; a reply that says `reused` is a failure |
| `--check` | opens the stage's saved project instead of building, then as `--recompute` |

After the build and before the first study the runner calls `adopt_results`
on the stage's previous saved project, so a rebuild that produced the same
part answers its studies from the last run's results, and `from` names the
file. The receipt totals `studies {solved, reused, unchecked}` and the last
line the stage prints is those three numbers. **Under `--recompute` and
`--check` the receipt fails unless `reused` is 0**, naming each study that
was not solved: the mode's promise is checked where it is made. An
`unchecked` study is never a pass, and neither is anything read from it
(`st.reading(row, ...)` returns `unchecked` for one).

**Other costly steps** take the same form: `st.memo(name, inputs, fn)`,
where `inputs` is app hashes (from `st.hashes(...)`, a wrapper over
`input_hashes`) and plain values. It stores `fn`'s JSON answer beside the
receipt, answers from it while the inputs match, and its row says `computed`
or `reused` with the hash. The car's clash sweep is a memo on the
assembly's hash, a render one on the assembly's hash and the camera, a
solve the script does itself (the CFD runs, the python beam sizing) one on
the hashes of what it read. `--recompute` computes every memo again.

**The receipt** (`<out>/<stage>.json`, schema `lobole.stage-receipt/1`):

- `inputs` and `outputs` as above, `mode`, `ran` (`built` | `rebuilt,
  unchanged` | `reused` | `checked`), wall time;
- `steps` [{step, wall_s, ok}] from `with st.step(name)`;
- `studies` and `memos`, each row with its `how`;
- `requirements`: `App.verify_requirements`' counts and every row not
  `pass`, when the stage calls `st.verify()`;
- `claims`: the receipts the app attached to the verdict RPCs the stage
  called through `st.check(...)`, kept whole;
- `failures` [{what, error}];
- `data`: the script's own numbers, untouched;
- `standing`, rolled up in `core/Receipt.h`'s words: `failed` (a failure, a
  step that raised, a failed claim or requirement, a broken mode promise),
  else `unverified` (anything unchecked or unverifiable), else
  `provisional` or `verified` as the claims' bases say.

**A failure fails the receipt.** `st.fail(what, error)` records one, and
the stage's client records one by itself for every response whose `regen`
names a failed feature and every refused call the script caught and went on
from (`Client` takes an observer for this). A stage whose receipt is
`failed` exits non-zero, is not fresh on the next run, and stops the
pipeline unless `--keep-going`; `!!` lines are gone because there is
nothing left to print them for.

**The pipeline** writes `<out>/<name>.json` (per stage: `ran`, `standing`,
wall time, the three study counts) and ends its log with `done` or
`failed`, the marker `tests/generator_runs.py` and `tools/wait-for.sh` wait
on. Its command line is one for every generator: `--port`, `--only`,
`--from`, `--skip`, `--force`, `--studies`, `--recompute`, `--check`,
`--dry-run`, `--keep-going`; an unknown stage name is refused naming the
stages. `LOBOLE_SCRATCH` moves `out`. A single-script generator is a
pipeline of one stage and gets the steps, the receipt and the study
reporting without the rest.

It does not replace `components.py` (one part updated in place inside a
project) or `validation.py` (which checks a stage calls); a stage may use
both, and `st.check` keeps a validation report as a claim.

## What it touches

| file | change |
|---|---|
| `python/lobole/stages.py` | new: `Pipeline`, `Stage`, the receipt, the import trace, the CLI |
| `python/lobole/client.py` | a response observer (failed regens, refusals) |
| `src/remote/InputKeys.{h,cpp}` | new: `PartKey`, `AssemblyKey`, the variables' hash, moved from `RemoteRequirements.cpp` |
| `src/remote/RemoteProject.cpp` | `input_hashes` and its `MethodDoc` row |
| `src/remote/RemoteSimulation.cpp`, `RemoteMotion.cpp`, `src/ui/ProjectActions.cpp` (beside `AdoptStoredSimResults`) | `adopt_results` and its row |
| `python/lobole/rpc.py`, `rpc-surface.json` | regenerated |
| `generators/fs_ev/build.py` | the stage table on `Pipeline`; the trace, the keys and `run_stage` go (the rules report stays until [script evidence](script-evidence-requirements.md)) |
| `generators/fs_ev/fs_studies.py` | deleted; its callers use `st.study` |
| `generators/fs_ev/stage_*.py`, `aero_studies.py`, `corner_upright.py`, `fs_aero.py`, `fs_bodywork.py`, `fs_car.py` | `Receipt` classes, `geometry_key`, `beam_key`, `input_key`, the clash and render caches and the `!!` prints replaced by the stage's |
| `generators/pantilt/` | `run_all.sh` becomes `build.py` on `Pipeline`; `common.stage`/`save` use the stage's; `test.json` runs it |
| `docs/scripting/sdk.md`, `docs/scripting/README.md` | the module, beside validation and components |
| `docs/simulation/README.md` | `adopt_results` under studies as jobs |
| `docs/scripting/rpc.md` | the two RPCs |
| `generators/README.md`, `generators/fs_ev/README.md`, `generators/pantilt/README.md` | how a generator is run |

No format change: a stage receipt is the script's output, and both RPCs
read.

## Build order

1. `InputKeys` and `input_hashes`.
2. `adopt_results`.
3. `lobole.stages`: stages, inputs and outputs, skip, receipts, failures,
   the CLI; then studies and memos.
4. The pan/tilt head moved onto it (stages that add to one project, a CAM
   job, drawings, a ctest generator run).
5. fs_ev moved onto it, a stage at a time in pipeline order, each stage's
   receipt compared with the one it wrote before.

## How it is verified

- `tests/test_requirements.cpp`: unchanged and passing after the keys move
  (the staleness cases are the keys' tests).
- `tests/stages_smoke.py` (headless, a bar under load in two stages, the
  second opening the first's project):
  - a second run runs nothing and says each stage is reused;
  - a comment added to the first stage's module rebuilds it, reports
    `rebuilt, unchanged`, and the second stage is not run;
  - a changed `params` value rebuilds the first, changes its output hash
    and runs the second;
  - `--studies` after a rebuild from nothing answers the study `reused`
    with `from` naming the previous project, and `study_status` agrees;
    after a load is changed it is `solved`;
  - studies off with no current result: the row is `unchecked`, the
    receipt `unverified`, and no reading of it passes;
  - `--check` solves every study (`solved` on each, the app's
    `solve_seconds` non-zero) and, with the run held to a reuse through a
    test hook, fails the receipt naming the study;
  - a feature that fails to regenerate, caught and passed over by the
    script, fails the receipt, the exit code and the next run's freshness;
  - a stage past `cap_s` is stopped and failed; an unknown `--only` name is
    refused naming the stages; `--dry-run` runs nothing and names the input
    that moved.
- `tests/refused_calls_smoke.py`: `adopt_results` on a missing path and on
  a file that is not a project changes nothing.
- A case in `tests/test_sim_storage.cpp`: a part saved with a
  result, rebuilt from nothing in a new project, adopts it and reads it
  current; with one dimension changed it adopts nothing.
- `generator_pantilt` passes on the new `build.py` inside its budget, and a
  second run in the same directory runs no stage.
- fs_ev: `build.py --dry-run` after a full build says every stage fresh;
  each stage built twice from nothing records the same output hash (one
  that does not is a non-deterministic build, reported by the stage as
  such and fixed there, not papered over by the runner); `--check` on the
  frame reports every study `solved`; a body the app refuses in
  `build_systems` (forced by a control) fails `car.json`.
