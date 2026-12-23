# Performance

How fast Loböle is, measured the same way every time, so a change that makes
a known case slow again is found by a command rather than by a user waiting.
The suites cannot find it: they assert outcomes, and a regeneration-cache
miss still produces the right bodies, only tens of seconds later.

`tools/bench.py` is the harness; `tools/bench_workloads.py` is its table of
workloads and fixtures. `tools/profile.sh` answers the next question, where
the time goes, once a workload is known to be slow
([handing a slow case to the profiler](#handing-a-slow-case-to-the-profiler)).

`benchmarks/` is a different thing — it grades an LLM agent on the MCP
surface ([scripting/benchmark.md](../scripting/benchmark.md)) — and nothing
here reads or writes it.

## Running it

```
tools/bench.py list                          # the workloads, their inputs and fixtures
tools/bench.py run --dry-run                 # the plan, the fixtures to build, the expected time
tools/bench.py run                           # the default set, recorded
tools/bench.py run 'open/*' history/om615-head
tools/bench.py compare                       # the latest record against the previous one
tools/bench.py compare --against main        # ... against the last record of a revision
tools/bench.py compare --ab A/lobole B/lobole history/om615-head
tools/bench.py run --profile history/om615-head
tools/bench.py fixtures                      # build the fixtures, time nothing
```

`run` takes workload names or globs; an unknown one is refused, naming
`list`. `--set big` adds the workloads on the clock, planetary and fs_ev
fixtures, which take ten minutes or more to build (the car, hours). `--set mesh` is the organic-mesh
rows alone ([mesh workloads](#mesh-workloads)). `--binary` measures another build,
`--repeats N` overrides a row's repeats, `--history PATH` writes and reads
another history file. `--scale small` is the cut-down form the harness's own
test runs ([its own test](#its-own-test)); a small record is never compared
with a full one.

It is not a CI gate. A shared runner is too noisy, and a gate that fails on
noise gets ignored.

## The instance

Every workload runs in an instance of its own, launched by
`tests/smoke_app.py` — the launcher every smoke uses — as
`build/lobole --headless --remote 0 --autosave 0` (with
`LOBOLE_RENDERER=none` for a workload that draws nothing, the renderer
started at launch through `renderer_start` for one that does, and neither
for the startup rows, which launch as an instance nobody configured does),
wrapped in `systemd-run --user --scope -p MemoryMax=8G`:

- **A scope per instance.** The cap keeps one workload from taking the
  machine, and the scope's `memory.peak` is that workload's peak, recorded
  as `memory_peak_bytes`. Where no systemd user manager runs (a container)
  `run` refuses, and `--no-scope` runs without the cap or the peak and says
  so in the record (`scope: null`). The startup workloads launch without
  one, since creating the scope is a round trip to the user manager that
  would be timed as the app's startup; their `memory_peak_bytes` is the
  process's own peak resident set (`VmHWM`) instead.
- **Pinned to the P-cores.** On a hybrid CPU a run that wanders onto
  E-cores is a different measurement, so the instance's affinity is set to
  `/sys/devices/cpu_core/cpus` (every CPU on a machine that is not hybrid;
  `--cpus LIST` overrides). It is set with `sched_setaffinity` before the
  exec, and the record keeps the set each instance actually ran on. A
  scope's `AllowedCPUs=` is not used: the user manager is not delegated
  the cpuset controller here, and the property is accepted and ignored.
- **A private config and state directory**, as every smoke's. The user's
  preferences (tessellation quality, render options) change no number; and
  an instance on the user's state directory would put the fixtures in their
  recently-opened list and leave its own recovery copies there. The port is still claimed
  machine-wide in `/tmp/lobole-ports-<uid>`, which `tools/scratch_port.py`
  reads whatever an instance's state directory, so no other agent is handed
  it; and an instance missing from the registry is one no agent finds and
  drives in the middle of a measurement.
- **Without the smokes' self-checks.** smoke_app turns on
  `LOBOLE_STRICT_RETURNS` and `LOBOLE_LINK_AUDIT` for every app a smoke
  launches; a benchmarked instance runs with both off, as a user's does.
  They are not free: with them on, `startup/headless` took twice as long to
  its first `ping` and peaked 20 MiB higher.
- **The kernel picks the port** (`--remote 0`, bound in the process that
  keeps it), for the reason smoke_app's docstring gives: a port picked first
  and bound later is a race.
- **It dies with the harness**, SIGKILL included (`LOBOLE_EXIT_WITH_PARENT`):
  the scope execs the app in place, so its parent is the harness. The app
  takes the signal between requests, so one killed in the middle of a long
  call (an `open/rebuild` of om615) exits when that call returns. Its
  working directory, `/tmp/lobole-bench-<pid>-…`, is removed by the next
  run once that pid is gone. A failed workload's evidence is kept in the
  record, never archived under the user's state.

The harness holds `build/`'s lock shared for the run, as `tools/ctest` does,
so a build or a merge cannot relink the binary under it.

## The workloads

Each is a row in `tools/bench_workloads.py`: its instance kind, fixture,
untimed setup, timed body, the reset between repeats, its repeats, and the
assertions that prove it measured what its name says. They are chosen from
what has regressed before or what a user waits on.

| workload | timed body | asserts |
|---|---|---|
| `startup/headless` | launch to the first `ping`, no `LOBOLE_RENDERER` | the instance is headless with its renderer `not_started` |
| `first-render/gpu`, `first-render/software` | launch with `LOBOLE_RENDERER=hardware` / `software` to the first `screenshot` answered: the renderer's bring-up plus one capture | the PNG was written |
| `open/baked/<fixture>` | `open_project` of a copy baked by this build | `rebuilt_parts` is 0 |
| `open/baked-lazy/om615` | the same open on the instance an agent gets when it configures nothing (no `LOBOLE_RENDERER`): it can render, so a camera fit done during the open costs here and not in the row above ([the camera fit waits for a look](../rendering/README.md#the-camera-fit-waits-for-a-look)) | `rebuilt_parts` is 0 |
| `open/rebuild/<fixture>` | `open_project` of a copy with every part's `geometry/` removed | every part that had geometry rebuilt, reason "no saved geometry" |
| `open/settled/<fixture>` | the same open, timed on until no `feature` job remains; phases `feature_jobs` and `longest_hold_ms`, the longest gap between a second connection's pings every 20 ms ([heavy features](../ui/long-operations.md#heavy-features): `open/rebuild` answers before any build lands, so it cannot see a landing's hold) | no part is left with `regen.unbuilt` |
| `history/om615-head` | on the cylinder head, evaluated once untimed: rollback to the start and back, the second Extrude's distance edited (a value no repeat used), undo, redo | the edit executes; `regen.executed == 0` after the return, the undo and the redo |
| `boolean/plate-holes` | one `batch`: a plate with a 20 × 20 Hole pattern (one point sketch) beside a plate of 400 separate Cylinder cuts | the hole count of each plate, from `list_elements` |
| `boolean/pegs` | separate pegs joined to a plate in one `Extrude` (`add`), at `n` and `2n` | closed-form volume and body count `1` |
| `pattern/fins` | circular `Pattern` of an `add` fin on a hub, at `n` and `2n` | closed-form volume and body count `1` |
| `pattern/pins` | rectangular `Pattern` of a pin body (`4 × (n/4)`), at `n` and `2n` | closed-form volume and body count `n` |
| `boolean/ring` | overlapping cylinder segments joined (`add`) round a ring, at `n` and `2n` | closed-form volume and body count `1` |
| `boolean/grooves` | axial grooves cut in a bore whose outer corners carry an unrelated fillet, at `n` and `2n` | closed-form volume and body count `1` |
| `blend/outline` | `Chamfer` of every top edge of a regular `n`-gon polyline outline, at `n` and `2n` | closed-form volume and body count `1` |
| `step/import/<file>`, `step/export/<file>` | `import_step`; `export_step` of what came in | a body count, the same every repeat; the export reads back to as many bodies |
| `render/first-capture/<fixture>` | in a fresh `--headless` instance with its renderer up, each repeat: open, then the first `screenshot`, which projects the scene lazily | a "… synced" line was logged |
| `render/passes/<fixture>` | `frame_stats {renders: N}`, after an untimed `{reset}` | GPU pass times present |
| `render/still/<fixture>` | `render_still` at 1280x720, 64 samples, `bounces` 0 and then the default, the scene's meshes already kept | the still's log line was found, which gives the trace apart from the rest |
| `assembly/engine` | `solve_assembly`, then the no-pair `interference` sweep with no deadline | no errored mate, no clash, the sweep not truncated |
| `motion/hinge-swing` | `run_motion_study {recompute}` of the hinge box's 0-180° swing | clean, as the saved result is |
| `cam/chess-board` | `cam_toolpath` of every setup of the board's job | per-operation move counts equal to the fixture's |
| `fem/hook` | `run_study {recompute}` at the saved mesh | the factor of safety within 1 % of the saved result's |
| `route/pegs` | `solve_route_problem` of `tests/fixtures/route_problems/pegs`: eight hoses steered past pegs and a ninth that crosses one ([a problem as a file](../assemblies/routing.md#a-problem-as-a-file)) | every run holds its clearance; the same digests every repeat |
| `route/propose-wall` | `propose_route` through the one hole of a wall, on the scene of `tests/fixtures/route_problems/wall` ([a proposed path](../assemblies/routing.md#a-proposed-path)) | `clear`, at most two vias, the same points every repeat |
| `mesh/import/figurine-<n>` | `import_step` of the metaball figure STL | one body |
| `mesh/render-sync/figurine-<n>` | the first `screenshot` after the import, which projects it | a "… synced" line was logged |
| `mesh/mass/sphere-<n>` | `mass_properties` of the noisy sphere | its volume within the fixture's analytic bound |
| `mesh/section/figurine-<n>` | `set_section` through the body, the `screenshot` with its cap, then `section` | the cut has an area |

The open, render and history workloads take their fixture by name:
`open/*` runs on every fixture of the set, `render/*` on om615 and the
chassis. The STEP files are named by path — the OCCT sample
`linkrods.step` and the KiCad mirror's `USB3stacked.STEP`, both outside the
repository — and recorded with their content hash, so a compare refuses
across a changed file. A workload whose input is missing (a STEP file not on
this machine, no renderer to be had for a workload that draws) is reported
as skipped,
with the reason; it is never swapped for another input.

A workload whose assertion fails still records its times, and `compare`
prints the failure beside them: a regeneration-cache miss is both slower and
a failed `executed == 0`, and the second says why.

Three rows are shaped by what the app does:

- **A baked open is not free of execution.** Datums execute on a baked open
  ([baked geometry](../versioning/README.md#baked-geometry)); the OM615
  cylinder head alone carries dozens of Frames. So `open/baked/om615` moves with the
  cost of a feature's execution, and `LOBOLE_TEST_REGEN_DELAY_MS` slows it.
- **The history workload evaluates the head before it times anything.** A
  baked open seeds the regeneration cache with the tip only, so the first
  return to the opened state rebuilds from the start by design; timed, that
  would measure the load, not the cache. The edit is a feature's distance,
  not a variable: no feature of the generated head reads one.
- **The interference sweep stops at a deadline** (20 s by default) and says
  what it left unchecked, so a slower build would check fewer pairs in about
  the same time. `assembly/engine` passes no deadline and fails a truncated
  sweep.

### Mesh workloads

The `mesh/*` rows (`--set mesh`, in no other set but `all`) run at 10k,
300k and 2M triangles: a sculpt download and a phone scan, the sizes a
[mesh body](../interchange/README.md#mesh-bodies) is for. Their inputs are the
organic fixtures of `tests/mesh_organic.h`, written once as binary STL by
`build/mesh_fixture_writer` (built by name on first use) into
`~/.cache/lobole/bench/meshes/`, keyed by the generator's source, with the
fixture's known answers beside each as `<file>.json`. An import passes
`keep_origin` (the answers are in the file's coordinates) and
`allow_large_mesh` (what a big mesh costs is the row), and names no
`representation`: the instance's private config leaves the preference at
`auto`, which keeps the organic fixtures mesh bodies at every size
([what auto chooses](../interchange/README.md#mesh-bodies)). A hover pick has no row: no RPC picks at a screen
point, so it is measured in-process (`[mesh-cost-render]` in
`tests/test_mesh_costs.cpp`).

## Fixtures

A fixture is a project its generator builds, once, into
`~/.cache/lobole/bench/fixtures/<generator>-<hash>/` (`LOBOLE_SCRATCH`
pointed there), against an instance of its own. The hash covers the
generator's own files, every generators module they import, the scripts its
steps name, `generators/_lib.py` and the recipe, so editing any of them
builds the fixture again. A build that fails or is killed leaves no
`meta.json` and is built again rather than used.

Most recipes are the generator's own `test.json`
([generators/README.md](../../generators/README.md#the-big-generators-as-tests)):
om615 (`--stage preview`), engine, hook, hinge_box and chess (`--only
board`). The chassis has no test and is declared in the table
(`chassis.py --save`), and so is fs_ev, the Formula Student car
(`fs_ev/build.py`, every stage, saving `fs_ev/car.lob`). Clock, planetary
and fs_ev are in `--set big`. A fixture
can carry probes taken when it is built: the chess board's per-operation
move counts are the ones `cam/chess-board` holds a run to.

Before timing anything, each workload copies its fixture to a working
directory and opens and saves it there, untimed. That bakes it for the
binary under test, so `open/baked` measures a load, not a "from an older
build" rebuild.

## Timing

Wall time is measured in the client, around each timed call; a workload's
sample is the sum of its timed calls, and each call is also kept as a phase.
Every workload runs one warm-up that is thrown away, then its repeats (five,
three for `boolean/plate-holes`), with the row's reset (`new_project` or a
re-open) between them. The figure is the median; the spread is 1.4826 × the
median absolute deviation, which one outlier cannot move.

The phases are what the app already reports, beside the times:
`regen.executed`, `rebuilt_parts`, a study's own counts, the "Document /
Job / Assembly synced … [tessellate, instance, picking]" log lines and
`frame_stats`' pass split. The harness adds no timer to the app. A phase the
app stopped reporting is recorded as missing (`null`), never as zero.

## The machine is part of the result

Each record stores a host key — CPU model, P- and E-CPU counts, RAM, and
the GPU a `--headless` instance names in `ping` once `renderer_start` has
brought its renderer up (probed once a boot and cached) — with the commit and whether the tree is dirty, `CMAKE_BUILD_TYPE`
from the binary's build directory, the binary's mtime, the CPU governors, AC
power, the CPUs it was pinned to, the other lobole instances running, the
load average and a one-second sample of busy CPUs before the run, and per
workload the load average before and after and its `foreign_load` (below).

**A busy machine is refused.** Agents and builds run in parallel here, and
a number taken beside a compiler measures the compiler. `run` refuses to
start, naming the cause, when the 1-minute load average or the CPUs busy
over a one-second sample are above a quarter of the pinned CPUs, or a
compiler is running (`cc1plus`, `ld`, `ninja`, …). `--busy-ok` runs anyway
and marks the record `busy` with the reasons. A busy record is printed and
kept, and never used as a baseline.

During each workload the harness also measures what the REST of the
machine did: the CPU time `/proc/stat` counts, less its own and its
instances' (`/proc/<pid>/stat`), over the wall time, recorded as
`foreign_load`. The load average cannot answer that, since the workload's
own threads raise it. A workload whose `foreign_load` passes the limit
marks itself and the record busy.

### Is the machine busy

The probe is `tests/host_load.py`, shared with the smokes' wall-clock
checks: `Foreign` is the measure above, `compilers()` the compiler scan,
`load1()` the load average. A smoke measures a responsiveness check inside
a `host_load.Window(app_pid)` (or `Timed`, which also times its body), and
`host_load.judge` lets a check that holds pass; one that fails is a failure
when the rest of the machine held under a quarter of the CPUs and no
compiler ran, and otherwise a printed skip naming the cause ("18.3 of 22
CPUs busy with other work"). A window under a second is judged on a fresh
one-second sample, because `/proc/stat` counts in 10 ms ticks and a
millisecond window reads one tick of anything as several CPUs. On macOS
the same figures come from Mach and `ps`. Which
checks are which: [testing.md](../ui/testing.md#tests-that-time-things).

## The history

Records are appended to `~/.local/state/lobole/bench/<host-key>.jsonl`, one
JSON object per run (`--history PATH` overrides). They stay out of the
repository: a number is only comparable on the machine and load that
produced it, a committed one reads as a fact and goes stale, and a shared
file would collide in every merge of parallel worktrees. Each record carries
its commit, so "what did main measure before this" is a lookup, and every
worktree on the machine shares the one history.

A record: `schema`, `host_key`, `host`, `build`, `machine`, `pinned_cpus`,
`scope`, `injected`, `options` (`scale`, `set`, `repeats`), `busy`,
`busy_reasons`, `started`, `finished`, and `workloads`, each with its
`status` (`ok`, `failed` — an assertion — `error` or `skipped`), `reason`,
`failures`, `fixture` {name, hash}, `inputs` {path: sha256}, `samples_s`,
`median_s`, `spread_s`, `phases` (medians), `phase_samples`,
`memory_peak_bytes`, `cpus`, `load_before`, `load_after`, `foreign_load`
and `busy`.

## Reading a compare

`compare` checks the latest record against a baseline: `--against last`
(the record before it), a git revision (the last record of that commit) or
a file (its last record). It refuses, rather than compares, a baseline that
is busy, or from another host, build type or scale; a workload whose fixture
hash or input file differs is refused on its own line.

A workload regresses when its new median exceeds the baseline's by more
than max(3 × √(s_new² + s_base²), 5 % of the baseline, 5 ms), with s the
spreads: the noise floor comes from the repeats, not from a constant. An
improvement is reported by the same rule. The exit status is 1 on a
regression, 2 when something was refused, 0 otherwise.

```
compare: 3f2a91c0e4 against the previous record, 8b1d07a2f3
  history/om615-head   <base> ->  <new>   +x%  (threshold t)  SLOWER  ASSERTIONS FAILED: undo executed N feature(s), not 0: the regen cache missed
```

`compare --ab BIN_A BIN_B [WORKLOAD…]` is the form for judging one change,
and the one that holds on a busy machine. Each round launches a fresh
instance of each binary, on its own working copy of the same fixture, runs
its setup and a warm-up, and times one body; the order alternates ABBA ABBA…,
so drift in load or clock speed, and whatever falls on the first or the
second of a pair, lands on both sides. A fresh instance per round matters:
on a loaded machine one instance can run a workload steadily slower than
another instance of the same binary, so a single instance per side judges
two processes, not two binaries. The verdict is read from the paired
differences b_i − a_i: their median must pass the threshold above, computed
with their own spread, and every pair must agree in sign, so a load spike
that moves one pair moves no verdict. It prints each workload's two medians
with their ranges, the verdict and each side's `memory_peak_bytes` (the
largest launch's or scoped instance's, as `run` records it), exits 1 when B
is slower, and records nothing in the history (`--json PATH` keeps the
result). A wrapper script that sets an environment variable and execs the
binary is a binary here, which is how a planted slowdown is A/B'd against
the plain build.

**Against a release.** The release's headless AppImage, extracted
(`--appimage-extract`), is a binary here: its `AppRun` execs the app in
place, so the pid and its peak are the app's. Two things differ from A/B-ing
two builds of main. A release from before the typed results answers `ping`
without fields the strict client now requires, so run it with
`LOBOLE_REMOTE_STRICT=0`. And a release from before one launch mode renders
only under `--offscreen`, so its side of `first-render/*` is a wrapper that
turns `--headless` into `--offscreen`; 0.4.0's headless AppImage cannot
render on NixOS at all (its loader, inside the AppImage's own `/nix`, sees no
driver), so on NixOS that side needs v0.4.0 built from its tag.

## Injected slowdowns

Two environment variables plant a slowdown, for verifying the harness and
nothing else; both are read in `src/core/Document.cpp`, and the app logs a
warning when either is on:

- `LOBOLE_TEST_REGEN_DELAY_MS=N` sleeps N ms per executed feature.
- `LOBOLE_TEST_NO_REGEN_CACHE=1` caps the regeneration cache at zero, so
  only the current chain survives an eviction: an undo or a redo
  re-executes.

A run that sees either records it under `injected`, and `compare` says so
beside the numbers.

## Handing a slow case to the profiler

`run --profile WORKLOAD` writes the workload's setup and one timed body as
a driver script that reads `LOBOLE_PORT`, then runs `tools/profile.sh --app
<driver>`, so a regression `compare` found is one command from a call graph.
`profile.sh --app` launches `--headless`, which renders when the driver asks
for pixels; `--gui` profiles the windowed app, hidden, under an Xvfb
of its own (perf inside it, so the X server stays out of the profile) --
the only one with a frame loop, so the only one that shows what a frame
waits on. `--stack N` sets how many bytes of stack perf copies per sample
(8192 unless told): OpenCASCADE's extrema and booleans under a worker pool
run deeper, their callers read `[unknown]`, and a third of a clash sweep's
samples lost the RPC that asked until it was profiled at 32768. For a startup workload `run --profile` prints the
`tools/profile.sh -- …` command for an instance instead. The profiled instance, like the harness's, has a private
config and state directory and `--autosave 0`.

## Generator RPCs

The big generators (`generators/fs_ev`'s stages above all) are the app's
heaviest users, and a stage names its phases, not what the app is slow at:
one method is called from many phases. `tools/rpc-times.py OUT.json
SCRIPT [args]` runs a generator script with every RPC it sends timed in
the client, by method, and prints the methods by their total wall time
(count, total, slowest) -- OUT.json keeps the table and the sixty slowest
calls with their parameters. A driver that runs it with `LOBOLE_PORT`
handed to `tools/profile.sh --app` gives the same run's call graph; fold
its stacks by the handler (`remote::HandleRequirementsRpc`,
`route::OverMotion`) to split a method's cost.

What `stage_systems` (the car's systems checked in a copy of the car, its
hoses and cables keeping their clearances; studies not run) waited for,
by method, 2026-12, before and after the round that made them cheaper:
one run each, back to back on a machine shared with other agents' builds
and meshing (load about 20, so the seconds are long; the ratios are the
point), `systems.json` the same in both but for its timings. 215 s of
RPCs before, 148 s after:

| method | calls | before (s) | after (s) |
|---|---|---|---|
| `route_report` (over a motion) | 33 | 62.6 | 35.5 |
| `mass_properties` | 431 | 26.4 | 25.8 |
| `set_route` | 14 | 22.4 | 15.6 |
| `check_requirements` | 2 | 20.9 | 8.3 |
| `set_occurrence_configuration` | 6 | 16.9 | 11.4 |
| `add_requirement` | 13 | 6.7 | 2.6 |
| `check_sources` | 2 | 1.3 | 0.5 |

(`set_occurrence_configuration`'s and the smaller rows' differences are
the load's; nothing of theirs changed.)

- **A route's solve** (`route_report` over a motion, `set_route`): the
  clearance's field and searches
  ([routing.md#clearance](../assemblies/routing.md#clearance)).
- **A BOM's first weighing** (`check_sources`, a `sourced` requirement):
  every part's bodies integrated one after another on the main thread.
  `ui::ComputeBomOf` now integrates each distinct body first, on every
  core (`Measure`'s volume cache is keyed by TShape and the integral is
  the same bits on any thread), and the rows read the cache.
- **An assembly key's first digests** (`add_requirement`,
  `check_requirements`, a motion study's key): each body's digest is a
  few BinTools round trips (`inputhash::ShapeDigest`), taken body by body
  on the first key of a car. `motion::AssemblyInputKey` now takes the
  digests not yet known on every core, each TShape on one worker, when
  they fit the memo (`inputhash::kShapeMemoCapacity`), and the walk reads
  the memo.

Left as it was: `mass_properties` asked of 431 distinct parts, each once,
pays its own-axes box (`Measure::OwnAxesBoxOf`: a detached tessellation
for a round body's outline and the tight boxes in the box's frame) --
first-time work per part, already on every core within a call.

A binary copied out of `build/` for an A/B finds no standard-parts tables
beside it, and `check_attachment` then reads no fastener: copy it beside
`build/lobole` (`build/lobole-base`).

## The kernel's error-handler lock

The strandbeest generator's exact clash studies ran their pair checks on
every core and spent more time in the kernel than computing; `perf` put it
in OpenCASCADE's `Standard_ErrorHandler`.

Every `OCC_CATCH_SIGNALS` scope constructs a `Standard_ErrorHandler` and
links it into a stack; OCCT defines `OCC_CONVERT_SIGNALS` on every
non-MSVC build, so the scopes are live on Linux and on our mingw Windows
build. OCCT 7.6 to 7.9 keep ONE stack for all threads behind ONE mutex,
taken in the constructor and again in `Unlink`. A boolean opens thousands
of scopes: `GeomLib_CheckCurveOnSurface_TargetFunc::Value` opens one per
function evaluation, and every face/face intersection runs it
(`IntTools_FaceFace::ComputeTolReached3d`). Past a dozen threads the
workers queue on that mutex in futex calls, and the queue is bistable: the
same run on 22 threads took 94 s or 139 s.

The leg-pair study (stage 1, `recompute`, 6516 exact pair checks), wall
and system seconds:

| threads | shared stack (stock 7.9.3) | per-thread stack (patched) |
|---|---|---|
| 22 | 94-139 s, 457-1537 s sys; capped to 11, 64 s | 60-62 s, 8-9 s sys |
| 16 | 109 s, 589 s sys | |
| 11 | 68 s, 21 s sys | 62 s, 2 s sys |
| 8 | 73-75 s, 9 s sys | 72-76 s, 2 s sys |
| 4 | 113 s, 3 s sys | |

Ubuntu 24.04's OCCT 7.6.3 (in `tools/ci-local.sh`'s container) queues the
same way: 150-155 s and 1184-1464 s of system time on 22 threads, 93 s and
16 s capped to 11.

Two halves to the fix:

- **Every kernel we build keeps the stack per thread**
  (`nix/patches/occt-error-handler-thread-local.patch`, in the overlay, the
  Flatpak, the AppImage and the Windows cross build). It is the `.cxx` half
  of upstream's OCCT#980 (in 8.0): a `thread_local` top of stack and no
  mutex, the header and the ABI unchanged. A handler belongs to the thread
  that made it, and a converted signal is delivered to the faulting
  thread, so no other thread ever had business with it. Its test measures
  a scope's CPU on every thread against one: 13 us against 37 ns on the
  shared stack, 17 ns against 11 ns patched (`test_occ_patches`).
- **A kernel that still shares it runs booleans on half the machine**
  (`cad::BooleanWorkers`, `src/cad/KernelThreads.h`), since CI's stock
  Ubuntu builds, the Debian package and anyone building against a
  distribution's OCCT older than 8.0 do not get the patch. The loops whose
  items are booleans -- the motion study's exact checks, the contact and
  interference sweeps' exact pairs (`RunSweep`), the design sweep's
  regenerations -- pass it to `parallel::For` as a cap. Where the queue
  starts depends on the geometry: two crossed cylinders (a pin in a hole)
  queue from two threads, 10 booleans a second on 22 threads against 42 on
  2, where a per-thread stack gives 262; the leg pair from about sixteen.
  So no count suits every loop, and half the hardware threads is what the
  measurements chose: on 22 it took the leg pair from 94-139 s to 64 s and
  the walker study (39,100 pairs) from 478 s to 344 s; on a machine of 8
  (four cores, emulated by affinity), where nothing queued, it cost the leg
  pair 112 s against 99 s, the second thread of a core buying little.
  (The walker does not scale past 11 threads on either stack: 349 s
  patched on 11, 343 s on 22.) Whether the stack is per thread is asked of
  the running
  library (`cad::PerThreadErrorHandlers`: a handler made on one thread is
  unlinked from another, which only a shared stack lets it find), so a
  build run against another kernel than it was configured with still
  answers right; a pinned `LOBOLE_SWEEP_THREADS` is left alone. Only the
  thread count moves: every item is done once, and every result is what a
  one-thread run gives.

## Sections

Every section in `src/` is built by `cad::BuildSection`
(`src/cad/NonDestructiveBoolean.h`; a convention test holds it), which asks
OpenCASCADE for the curves' p-curves and for a smooth approximation of each
walked curve. A Cut or a Common always has both; a `BRepAlgoAPI_Section`
has neither unless asked, and the section of Öhlins' damper by a plane
through its thread (a B-spline flank of 2 x 607 knots, 326 walked curves) cost minutes for the lack of them, twice over:

- **No p-curves.** The curve's tolerance is found by projecting points of
  it onto each face (`IntTools_FaceFace::ComputeTolReached3d`), about 240
  searches of the whole surface a curve, 9 to 11 ms each on the flank:
  365 s.
- **No approximation.** The curve is a polyline of every step of the walk,
  10,001 points on each of the 326, and each later stage walks it again:
  205 s, most of it every vertex of the face pair projected onto every
  curve (`BOPAlgo_PaveFiller::PutPavesOnCurve`).

CPU seconds of `BRepAlgoAPI_Section::Build` on the repaired damper
(200 mm, extended), at mid length, stock kernel, a loaded machine:

| p-curves | approximation | CPU | edges, vertices | length, mm |
|---|---|---|---|---|
| no | no | 609 | 643, 664 | 1226.10679608 |
| yes | no | 244 | 643, 664 | 1226.10679608 |
| yes | yes | 39 | 643, 664 | 1226.10679612 |

What is left is the walk itself (`IntPatch_TheIWalking`, 10,000 steps a
curve, each tested against every start point of the face), which a Cut of
the damper by a box pays too: 51 s, the same before and after.

**The answer is the same curve, usually nearer the faces.** Built both ways
on 456 planes through 76 files (chassis members, a drone, robot arms, a
motor, a loudspeaker, the import fixtures, the kernel cases), 60 s of CPU
became 20. 347 planes gave the same curves. On the other 109 the median
distance off the cut faces went from 1.6e-6 to 3.2e-8 mm: the walked points
are kept, and a smooth curve between them replaces a chord. It went up on
six, most on a robot arm's trigger, 2.3e-4 to 4.9e-4 mm. Lengths agree to
8e-6 of themselves. Four planes have one or two edges more, the same
outline in more pieces. On the damper's plane above the two agree to
6e-10 mm, sampled along its edges.

**A lost approximation is not taken.** On a surface with a spiked pole the
walk's parameters jump, and the approximation was 111 m of edge for 69 mm.
The kernel reports it in the edge's tolerance (68 mm), so a section with an
edge looser than what was cut and 1e-4 mm together is built again the plain
way, for the cost of both. The two add up because a curve on two surfaces is
as loose as they are and the approximation besides: held to the looser of them
alone, a face cam's groove (1.44e-4 mm, its section 1.76e-4) got the polyline,
which has no curvature, and its follower stood 3.7e-4 mm off where 0.7e-4 was
right. `tests/test_section_build.cpp` holds the cost and the lost case,
counting the searches and knots rather than timing them, and the slow cam test
in `tests/test_contact_relation.cpp` the groove.

A kernel patch was measured and is not carried: the search's grid in plain
arrays, and a polyline's points kept between projections, gave the same
bits, but only 1.0 to 1.6 times faster a search, and 289 s for the plain
section.

## Contact sections

A motion study over cams and followers in mesh clash mode judges each
contact pair by the follower check's cuts across the shared width
(`follower::Levels`, 9 levels, the cam and the follower each): 18
`BRepAlgoAPI_Section`s a relation, again on every `run_motion_study` and
`check_followers`. They were asked for without p-curves, and OCCT then
checks each section curve's tolerance by projecting points of it onto the
faces (`IntTools_FaceFace::ComputeTolReached3d` -> `Extrema_GenExtPS`, a
grid search a point): on a cam's swept flank about 0.2 s a cut, over half
the woodcutter's study. With the p-curves it checks against them
(`contact::SectionOutline`, `UnrolledOutline`, built as every
[section](#sections) is). The outlines move by the
approximation's own tolerance (contact points by under 3e-5 mm, a 66 mm
concave radius by 0.008 mm).

What was left was the mesh checks' own walk: `collide::Mesh::Descend`
transformed each of a leaf's triangles once per triangle PAIR, and
`TransformBox` each of a node box's eight corners; a leaf's triangles are now
placed once per leaf pair, and a box is moved by its centre and half extents
(Arvo). The answers are the same bits.

`contact_loop_smoke`'s study (the woodcutter, 49 samples, 2 contact
relations), the instance's CPU seconds at load about 27, A/B against the
same tree's binary before:

| | `run_motion_study` CPU (wall) | `check_followers` CPU |
|---|---|---|
| before | 13.6-13.8 s (11.1-11.3 s) | 10.7-10.9 s |
| p-curves | 5.9-7.0 s (2.6-4.4 s) | 2.4-2.8 s |
| and the leaf walk | 5.5-7.0 s, mean 6.03 against 6.54 over six runs each | |

The whole smoke went from close to its client's 60 s timeout on a loaded
machine to 10 s.

## Booleans on a growing body

The scaling rows (`pattern/pins`, `pattern/fins`, `boolean/ring`,
`boolean/grooves`) more than tripled when `n` doubled. Two causes, both
ours:

- **Every face of every result was BRepChecked.** `BooleanRefusal` skips
  the faces a boolean kept whole from its target, by identity, and
  `topo::BooleanNamed` runs on copies of both operands (so that a boolean
  cannot write p-curves onto a cached body), so no face of a result was
  ever the target's: each boolean checked the whole body it grew. The
  boolean now hands back the copies it ran on (`topo::BooleanOperands`),
  and the check compares against those.
- **A pattern of new bodies fused its copies one by one**
  (`FuseInstancesReplacingSource`): each union copied, integrated and
  checked the whole compound so far. Copies whose boxes meet no other's are
  now bodies as they stand (`AsFusedApart`), in the order and with the
  names that fuse gave them: each union put the copy it added first (the
  first two in their own order), and made names unique across the whole
  shape, so a pattern of a pattern renamed the row's second copy `#1.1`
  beside the grid's own `#1`. The naming passes are run on a compound in
  that order only where a copy's names meet earlier ones. Copies that
  touch still fuse. `[pattern]` `A pattern of copies apart keeps the
  fuse's body order and names` and `... costs n, not n^2` (CPU, 40 against
  160 copies) hold both.

The instance's CPU seconds for the row at n = 32 and 64, two alternating
runs each against main's binary at load 15 to 25:

| row | before, 32 / 64 | after, 32 / 64 |
|---|---|---|
| `pattern/pins` (a grid of separate pins) | 0.79-0.85 / 2.8-3.2 s | 0.01-0.02 / 0.02 s (128: 14.9 s to 0.05 s) |
| `pattern/fins` (copies added to a hub) | 2.0-2.3 / 10.2-10.6 s | 1.0-1.3 / 4.7-4.8 s |
| `boolean/ring` (n `add` features) | 2.3-2.8 / 12.0-12.8 s | 1.2 / 4.9-6.0 s |
| `boolean/grooves` (n cut features) | 2.1-2.9 / 8.5-9.4 s | 1.3-2.1 / 6.4-7.6 s |

What stays super-linear is a body that grows by one boolean per feature or
per copy (`fins`, `ring`, `grooves`): each boolean costs what the body is,
in OpenCASCADE's builder (half the profile: the operand copy, the solid
rebuild) and in the result's volume integral (a quarter: every face is a
new copy, so no face's integral is reused). Doubling `n` there still about
quadruples the time; the cure would be fewer booleans (a tool pattern's
copies fused into one tool) or a volume reused per face, and neither is
cheap. `blend/outline` was never super-linear above 16 corners (0.26 s at
32 and 64), and holds its closed form at 64 corners as at 32
([a chamfer across a shallow corner](../modeling/README.md#a-chamfer-across-a-shallow-corner)).

## Speed at size

The roadmap's list from the FS car, each taken to a measurement (instance
CPU seconds on a loaded machine):

- **A Boolean's geometry check on a hollow wing**: the cavity check
  classified points exactly before asking the skin's mesh (15 s to 1.5 s,
  1ded91bba, docs/inspect/README.md).
- **An exact clearance over 420 cells**: the accumulator's TSAC box with
  its 420 cells against the rear impact structure costs 28 s of CPU (12 s
  wall), the TSAC shell alone 10.6 s (2.9 s), same 25.5 mm answer. The
  exact path already skips a body pair the meshes put past the best
  (1d08bac47); what is left is one exact distance per candidate pair, and
  the generator measures placement on the shell, which holds every cell.
- **`open_project`'s variance** is baked against rebuilt geometry, not
  noise: the 480-part car opens in 4.6 to 6.4 s (10 to 12 s CPU) when its
  parts are baked and 23 to 42 s (172 to 188 s CPU) with every
  `geometry/` removed; the frame 0.2 to 0.4 s baked. `rebuilt_parts` and
  `rebuild_reason` in the answer say which an open was, and the bench's
  `open/baked` and `open/rebuild` rows time them apart.
- **`new_project` keeping memory**: the memos holding a closed project's
  shapes (docs/architecture.md#a-closed-project-is-let-go), the digest
  memo the last of them. The RSS left after a large open is glibc's freed
  arena rather than live heap (the car: 20 MB in use, 298 MB RSS).
- **Two hangs not reproduced**: an `export_step` that never answered, its
  log gone, and a stage of the aero generator, which waited on its own
  side. A parked RPC wait is logged since 76d35dbd4 ("has waited ...
  parked on"), so the next one names what it waited for.

## Its own test

`bench_harness_smoke` (headless suite, label `bench`) runs
`startup/headless` and `boolean/plate-holes` at `--scale small` twice with
`--repeats 2 --busy-ok` into a private history, checks each record against
the schema, compares the second with the first, and has `compare` refuse a
busy baseline and one of another build type (whichever this binary is not:
a fixed "Debug" was build-asan's own type), `run` refuse an unknown
workload, and a missing input skip naming its path. It never asserts a
duration, and it writes nothing of the user's: its history, and the GPU
cache it seeds so that it starts no renderer, are in a
private directory. Where there is no systemd user manager it passes
`--no-scope`.

## Selective caching and incremental sync

- **Selective tube and datum dependency keys.** `Document::Regenerate()` keeps
  `TipChainHash()` on the full feature chain while also caching
  `Feature::RegenDependency::DatumFree` datums (`Curve3D` and body-free
  `Frame`, `DatumAxis`, and `DatumPlane` features), `PipeNewBody` pipes, and
  `CopeTarget` copes by their declared inputs (`VisitFeatureRefs` and target/tool
  body keys). Editing one member's path re-executes only that member and copes
  touching it instead of rebuilding every downstream tube and datum in the
  part.
- **Incremental `SyncProjectScope` and render sync.** `ui::SyncProjectScopeFor`
  regenerates parts via `Document::RegeneratePreservingUnchanged()`, keeping
  `Version()` and `SaveStamp()` unchanged when no chain hash, body, datum, or
  diagnostic moved, and no longer resets `state.gpu.syncedDocumentVersion` to
  `UINT64_MAX`. Untouched parts remain clean for autosave and stay cached in
  `AppState::partRenderCache` while `RendererSync` re-syncs only moved
  versions (and `inContext` ghost assemblies when active).

## What it does not do yet

- The fixture's hash does not cover the Python SDK (`python/lobole`) a
  generator uses; a change there that alters what a generator builds needs
  the fixture removed by hand (`rm -r ~/.cache/lobole/bench/fixtures/<name>-*`).
