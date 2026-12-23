# Testing the GUI

The GUI is tested by driving the real application with the Dear ImGui Test
Engine: real windows, real frames, real OpenCASCADE geometry, a real Vulkan
renderer on a virtual display. Aesthetics are checked by eye on screenshots;
behaviour is asserted.

## Where the tests are

`src/app/guitests/GuiTests{Assembly,Cam,Drawing,Modeling,Project,Shell,Simulation,Sketch,Terminal,Viewport}.cpp`,
registered with `IM_REGISTER_TEST(engine, "<category>", "<name>")` and
compiled into the app. Shared helpers are in `GuiTestsCommon.{h,cpp}`:
`ToolbarClick` (a grouped tool is put on its group's face first,
`ui::RevealToolbarButton`, so a test names the tool and not its flyout), `ToolbarCreateAccept`, `WorldToWindow` (a world point to window
coordinates through the viewport rect, matching the picking math),
`LensScale()` (pick tolerances are in pixels, so a test that pins a camera
distance to land on a pixel scales it by the lens), and `kToolCases`, the
table behind the `defaults/*` gate ([tool-sessions.md](tool-sessions.md#defaults-and-refusals)).

The binary's flags: `--gui-tests`, `--gui-test-filter`, `--gui-test-list`,
`--gui-test-shuffle [seed]`.

## Running them

`./tools/gui-tests-xvfb.sh` is the runner. It runs the suite on Xvfb, where
there is no compositor, occlusion or screen lock to throttle presentation.

| flag | effect |
|---|---|
| (none) | whole suite, **shuffled**, with the seed printed; one shard per free CPU, 4 to 8, as memory allows |
| `-j N` | exactly N shards |
| `--fast` | skip tests recorded above a time threshold (a test with no recorded time always runs) |
| `-f <pattern>` | matching cases only, one process |
| `--categories a,b` | only these categories' tests, sharded as the suite is: a plain merge's GUI run ([what a merge runs](#what-a-merge-runs)) |
| `--serial` | one process: the worst case for leaked state, and the way to find it |
| `--shuffle <seed>` | replay a recorded order exactly |
| `--in-order` | declared order, no shuffle |
| `--record-times` | rewrite `tools/gui-test-times.txt`, the committed seed of the balance, from one serial run |
| `-L <label>` | all ctest tests with that label |
| `--slow-frames MS`, `--slow-jobs MS` | a loaded machine, simulated ([below](#wait-on-the-condition-not-a-frame-count)) |

- Each shard gets its own `XDG_STATE_HOME` and `XDG_CONFIG_HOME`, so shards
  never share the recent-projects list or `settings.json`, and no run writes
  the developer's real preferences.
- The run takes a machine-wide `flock`, so concurrent runs (parallel agents)
  serialise rather than collide, and then `build/`'s lock shared, so a build
  or a merge does not relink `designer` under the shards
  ([the development loop](../architecture.md#the-development-loop)).
- A shard, or a `-f` run, whose log carries the crash handler's banner
  (`=== fatal signal`) fails even when every test passed: a crash at exit,
  as the app's statics are torn down, is a crash a user meets on quitting.
- It compares the number of tests that ran with `--gui-test-list`, so a bad
  partition fails loudly instead of skipping tests. Before that,
  `tools/gui_shard.py` runs every shard's filter through its copy of the
  engine's matcher over the whole inventory and stops naming any test two
  shards would run, or none. The engine matches a term against the name OR
  the category, ignoring case, and `^a$` means "starts with a and ends with
  a" (so `a_takes_a` is selected too): tests whose terms reach each other go
  to one shard, and `--fast` keeps a slow test whose exclusion would take
  another with it. A test named like a category (`demo/cam`, whose `^cam$`
  selects the whole `cam` category) is the exception when everything else
  its term reaches can be named on its own: it goes alone, its term
  followed by an exclusion of each test it reaches, at the head of its
  shard's filter, so the last matching term still decides for the tests that
  shard runs by name. Merged, the 74 CAM tests were one 230-second unit, the
  floor of every run. `gui_shard_selftest` plants each case.
- It reaps Xvfb servers orphaned by an earlier run.
- Every sharded run times each test as its shard prints it and folds the
  times into `~/.cache/lobole-dev/gui-test-times.txt` (the mean of the old
  and the new), which balances the next run over the committed seed. Only
  `--record-times` wrote them once, and nobody ran it: the balancer knew 190
  of 517 tests, guessed 1.7 s for the 328 that carried 76% of the time, and
  four shards finished 517 to 779 s into one run. A test with no time weighs
  the median of the ones that have one. Slowed runs (`--slow-frames`,
  `--slow-jobs`) record nothing.
- A full run that passes on a committed tree is stamped
  ([what a merge runs](#what-a-merge-runs)).

ctest's `gui_smoke` is the same suite, serial and unsharded; it and the other
Xvfb-needing ctest entries run under `tools/xvfb-exec.sh`. CI runs the suite
serial and shuffled on software Vulkan.

## Independence: any partition is valid

The shards are balanced by recorded times, so adding a test reshuffles which
tests share a process. A suite whose tests depend on each other therefore
turns an unrelated test red whenever someone adds one. Three mechanisms make
order irrelevant:

**1. Reset at the start, enforced.** After registration every test's
`TestFunc` is wrapped (`ImGuiTestEngine_GetTestList`, `RunTestWithReset`) so
`ResetAppForTest()` runs **before** the body. At the start, because a test
that fails partway never reaches its own cleanup; enforced, because there is
no registration path that skips it. It resets, in order: tool sessions and
armed picks (pending preview, editor, measure, section, mate, dimension,
in-context, the CAM verb and editors, exploded view, motion), the CAM
transients and background jobs, handle and pick state, the selection and
sketch session, `keyCaptureId`, the shortcuts window, `settings` to defaults,
the camera; then it rebuilds the **default dock layout** unconditionally and
replaces the project with a fresh one holding a single part tab.

- The layout rebuild is unconditional because the dock state is **ImGui's**,
  not the app's: a panel that appears without `NoFocusOnAppearing` takes the
  selected tab in the shared left node, and no app field records that.
  Tracking whether a test "touched the layout" would read clean in exactly
  that case.
- The fresh project is required, not tidiness: a test ending on an assembly
  tab leaves `document` null, and the next test to touch `Doc()` crashes the
  whole shard.
- Settings are reset so the developer's own config never decides whether a
  test passes.
- The test engine's item-locate cache is emptied (`RunTestWithReset`). A
  lookup leaves a task the engine keeps refreshing for 20 frames, and while
  it lives the next lookup of that id answers at once with the last frame's
  rect instead of gathering it over the next frame. So a test's first click
  on an item its predecessor clicked happened a frame earlier than alone:
  a CAM tab clicked the frame after the job appeared was still where ImGui
  first lays out a new leading tab, at the end of the bar, and the click
  landed on History.

Deliberately **not** reset: the renderers and the ImGui context (expensive,
and rebuilt from the document anyway). A process per test would isolate more
and catch less (see 3).

`isolation/a_messy_test_leaks_nothing` opens every tool session, turns on the
terminal, selects a non-Model dock tab and dirties the document, then ends
without cleaning up, immediately before a test that reads the model tree.

**2. Shuffled by default.** `--gui-test-shuffle` randomises the order within
each shard and prints a seed derived from one base; `--shuffle <seed>`
replays a failure exactly — while the registered tests are the same (see
below). That is the difference between a randomised suite and a flaky one.
`--serial` puts every test in one process when hunting a leak; a green
sharded run is not evidence of independence.

`designer_tests` run as one binary shares a process the same way ctest does
not. Each of its cases starts with the route run store empty
(`tests/CaseStart.cpp`): the store keeps runs by everything their solve
read, across documents, so a case that builds a route an earlier case built
was handed that run, and its count of builds read 0.

### Replaying a failed shard

A failed shard is archived under `~/.local/state/lobole/gui-failures/`
(`$XDG_STATE_HOME/lobole/gui-failures/`) from the main checkout, and under
`<worktree>/build/gui-failures/` from a linked git worktree, so a worktree's
failures are deleted with it rather than left in the user's state dir; the
runner prints the path either way. Each archive holds
its log, its filter, `sequence` (the tests in the order they ran, read from
the log) and `reproduce.sh`, which runs that sequence with
`--gui-test-sequence cat/name,...` — exactly those tests, in that order, an
unknown name refused. It starts the app as a shard is started: a state and a
config directory of its own, without which a replay would read and discard
the developer's real unsaved work and recent list; no `WAYLAND_DISPLAY`,
which `--hidden` refuses; the nix environment. The seed is kept as a comment only: it shuffles the
whole registered list, so after one test is added the same seed deals a
different order and the replay passes for no reason. To find the test that
leaks, delete lines from `sequence` (keep the failing one last) and rerun.

**3. A failed lookup poisons the rest of the test.** `ImGuiTestContext`'s
`WindowInfo` and `ItemInfo` log an error when they do not find their target,
and once the context is in error every later lookup in that test returns
null. So

```cpp
IM_CHECK(ctx->WindowInfo("//Terminal###TerminalPanel").Window == nullptr);
```

passes — and silently disables every later assertion that looks something
up. Whether it logs depends on whether the window ever existed, i.e. on which
test ran before, so it appears and disappears with the partition. **Ask with
`ImGuiTestOpFlags_NoError` whenever "absent" is a legitimate answer.**
`ItemExists` already does. Isolation cannot fix this one: it is inside one
test, and running each test in a fresh process would hide it.

## Wait on the condition, not a frame count

A test that gives something asynchronous a fixed number of frames —
`ctx->Yield(3)` after starting a job, `for (i < 600 && …)` — is a guess at how
long a worker takes measured in frames, and both halves move under load: the
worker is starved, and a frame can take 250 ms. Such a test passes alone and
on a quiet machine and fails, a different one each run, while another agent
is building.

- **Waiting** is `WaitFor(ctx, "what", [] { return condition; })` from
  `GuiTestsCommon.h`: a frame at a time until the condition holds, bounded
  by WALL time (`kWaitSeconds`, under the engine's 300 s watchdog), logging
  what it waited for when it gives up. `WaitForJobs(ctx, kind)`,
  `WaitForOpen` and `WaitForStudyResult` are the common ones. A short
  `Yield(n)` is still right for UI that settles synchronously (a window
  appearing the frame after a click); never for a worker, a child process
  or anything off the frame.
- **Wait for the thing that lands**, not for "some result": a motion study's
  previous verdict stays up while a new run is in flight, so a test that
  waits for `MotionResultFor != nullptr` reads the old one.
- **ImGui's clock counts frames** in a suite run (`ConfigFixedDeltaTime` =
  1/60 s, `main.cpp`). The engine injects input a frame at a time, but ImGui
  judges it by the clock: its double-click is two presses within 0.3 s, and
  the engine's are two frames apart, so with 150 ms frames every
  `ItemDoubleClick` in the suite was two single clicks and the editor it
  opens never appeared. Wall time is for what really is wall time (a
  worker's deadline, the idle pacer's cooldown): `std::chrono::steady_clock`,
  not `ImGui::GetTime()`.
- **A bound on what a frame costs** reads a CPU clock, not a stopwatch
  round `Yield()`: under load a frame that computed nothing still takes
  250 ms of wall time waiting for a core. A fixed bound on the app's own
  work ("no frame ran the pass") reads `LastFrameWorkCpuMs()` after the
  `Yield()`: `frameTimer.Snapshot(1).workCpuMs`, the main thread's CPU over
  the `update` and `ui` phases only (docs/rendering/frame-pacing.md#phases).
  `MainThreadCpuMs()` round a `Yield()` also counts the present, which under
  Xvfb is a 3.7 MB copy to the X server: 20 ms of kernel CPU a frame on a
  fast core, 70 on a low-power one, and several hundred once the machine
  bills memory reclaim to it. The CAM adaptive and slow-requirements checks
  read it and failed at 681 and 764 ms on frames whose own work was a few
  ms. It is for a bound relative to another cost measured the same way
  (the drawing tab's click against its projection). The frame timer's
  phases themselves are wall time.

Load reproduces this badly: the burners `tools/with-cpu-load.sh` starts are
niced (`--contend` unnices them), and the app outruns them. The runner
reproduces it on a quiet machine instead, deterministically:

| flag | what it simulates |
|---|---|
| `--slow-frames MS` | every frame takes at least MS (`--gui-test-min-frame-ms`) |
| `--slow-jobs MS` | no background job is done sooner than MS after it started (`--gui-test-job-latency-ms`, `ui::SetTestJobLatency`) |

Both come before `-f`, and a failed shard's `reproduce.sh` carries them.
`--slow-frames 160` and `--slow-jobs 3000` are levels the whole suite
passes at. `--headless` honours `--gui-test-job-latency-ms` too, so a smoke
can hold its instance's jobs open the same way (`hostile_params_smoke
--self-test`, [the hostile sweep](../scripting/rpc.md#the-hostile-sweep)).

## Tests that time things

A check that compares a time with a fixed number is one of three kinds,
and a loaded machine treats each differently (one with load 24 to 61 failed
three suites that passed alone):

- **Cost** -- "this must not go quadratic", "a refusal costs a parse", "a
  frame does not run the pass". Read CPU time, which other work does not
  inflate: `std::clock()` for the process in a Catch2 case (Delete Face's
  100 holes, under 120 s of CPU; the feature-limit refusal, under 5 s;
  `FaceSnapPoints`), `MainThreadCpuMs()` in a GUI test (above), the
  reader-fuzz budget (docs/versioning/README.md#reader-fuzzing). CPU time
  still depends on the core the work lands on: a hybrid CPU's low-power
  E-core spends 3.3 times a P-core's CPU seconds on the same heal, so a
  bound is set against the slowest core, measured pinned there (`taskset
  -c`). A ratio of two times taken in the same run stays wall-clock, since
  load cancels out of it (`test_meshcollide`'s mesh against exact).
  A ratio of two CPU times holds only on one core: `SameCore`
  (`tests/SameCore.h`) keeps the thread where it is for both, since a move
  from a performance core to a low-power one between them multiplies the
  ratio by five (the blend refusal on the plate of 100 holes read 31 builds
  for its 6).
  A Catch2 cost check is written `CHECK_COST` (`tests/CostCheck.h`): `CHECK`
  in a normal build, not judged under ASan, UBSan or TSan, where the work
  and every other check in the case still run. The sanitized build is
  Debug (`-Og`) with only our code instrumented, so it costs 2 to 170 times
  as much while OpenCASCADE costs the same: neither a budget nor a ratio
  against the kernel means anything there, and ten times a best fit's
  budget did not hold it. A case that reads CPU time uses it, or says with
  `NOT_A_COST_CHECK("why")` that what it reads is none (a hang guard's
  deadline, a figure it prints); `test_conventions.cpp` holds every case to
  one or the other. A cost case that takes minutes under ASan carries
  `asan_slow` as well (tools/sanitizer-env.sh). A smoke states its budgets
  with `smoke_app.check_cost(binary, cond, msg, expect)`, the same rule
  for the app it launches; a heap or peak-memory budget is a cost check
  too, since ASan's allocator replaces glibc's counters and pads every
  block (and one read from the resident set is measured
  [unfilled](#freed-memory-is-overwritten)). A hang guard's deadline is not one: it is lengthened by
  `smoke_app.SANITIZED_LAUNCH_SLOWDOWN` where `smoke_app.sanitized(binary)`
  says so. The sanitized app renders on whichever GPU still loads under
  ASan (here not the NVIDIA one), so a count a driver decides -- how many
  builds fit a batch's scratch -- is checked against what the fix was for
  (one per body), not against one device's number.
- **Responsiveness** -- "a ping answers within 1 s while a job runs", "a
  reuse answers within 1 s", "a cancel lands inside the hold", "a budget
  bounds the call". Wall time is the point, so a smoke keeps it, measures
  inside a `host_load` window, and calls `host_load.judge`: a check that
  holds passes; one that fails fails on a quiet machine, and on a machine
  busy with other work is skipped, printing why, while the rest of the
  test runs ([the probe](../performance/README.md#is-the-machine-busy)).
  These are the latency checks in `contact_smoke`, `insertion_smoke`,
  `drawing_parked_smoke`, `cam_parked_smoke`, `remote_smoke`,
  `requirements_smoke`, the reuse checks in `fem_async_smoke`,
  `topo_smoke`, `motion_smoke`, `study_jobs_smoke` and
  `study_reopen_smoke`, `drawing_quality_smoke`'s budget, and
  `open_big_assembly_smoke`'s `open_project`.
- **Hang guard** -- `PumpUntil`, `WaitFor`, a `< 30` s wait loop, a ctest
  `TIMEOUT`, `test_occ_patches`' deadline check (ten times the longest
  silence). It ends a hang rather than judging speed, so it stays as it is,
  with room for a loaded machine.

A new timing check names its kind, and is shown to fail on a quiet machine
against a planted slowdown in the path it times: a CPU spin inside the
measured interval for a cost check (a sleep would not count, which is the
point), a delay in the method for a responsiveness one.

### A suite on a busy machine

A hang guard has room for a loaded machine, not for a suite that loads it
past full. `tools/ctest -j22` beside another worktree's build gave every test
a third of a CPU, and five that pass alone in seconds ran past their
`TIMEOUT` in one week (`refused_calls_smoke`, `fuzz_seeds_smoke`, the reader
fuzz's `part directories 4/4`, `packaging_smoke`, the adaptive pocket). So
`tools/ctest` takes the job count down to the CPUs other work leaves free,
measured over one second of `/proc/stat` before the first test starts and
against what other builds and suites have CLAIMED, never below a quarter of
what was asked, and prints `-j22 -> -j6: 16 of 22 CPUs are busy or claimed
by other builds and suites` when it does. `LOBOLE_CTEST_JOBS=asked` keeps
the count as given. A claim (`tools/cpu-claims.sh`) is a file named for the
pid of a running `tools/ctest`, `tools/build.sh` or GUI runner, holding its
job count; it is written before the jobs start, so agents starting suites in
the same minute no longer each see an idle machine and each run `-j22`, and
it stops counting when its pid is gone. `tools/build-jobs` reads the claims
too (no sample: it is a file read), and keeps a memory reserve free, 4 GB
or `$LOBOLE_MEM_RESERVE_MB` or `~/.config/lobole-dev/memory-reserve-mb`. It
is still one decision at the start, not a jobserver: a build that begins
halfway through the suite is not seen, and on a machine whose other work
alone fills it, fewer jobs of ours help only as far as the quarter.

Not `ctest --test-load`: it starts nothing while the load average is past
its threshold, including when nothing of the suite is running, so a suite
behind a long build of someone else's waits for it, and the load average
lags a minute behind a build that has already ended.

A load-only timeout is still looked at for a mechanism first. Two of the
five had one: `refused_calls_smoke` walked every project it had saved so far
on each of its 3 000 snapshots (quadratic; 19 s of CPU, now 4), and the
reader fuzz read one 50 KB blob 25 000 times for a damaged index (7 s of CPU
against a 9 s budget, now 0.4).

Waiting for the GPU is not the test's time either. Every test that runs on
a virtual display goes through `tools/xvfb-exec.sh`, which takes the
machine-wide GPU lock, and a test queued behind another worktree's GUI suite
used to wait for it inside ctest's clock: `remote_smoke` waited 9.5 of its
600 s, and the timeout killed its display 24 s into the real run. So when
the selection holds such a test, `tools/ctest` takes the GPU lock once for
the whole run, before ctest starts, and says it is waiting.

## A run refused on memory

A mesh or a solve whose estimate is past the memory the machine has free
is refused before it starts
([the guard](../simulation/README.md#a-memory-refusal)). That is right, and
it is not what a test of a roller, a buckling factor or a study's receipt
checks: two FEM tests failed a merge while four agents were building, the
guard reading 0.08 GB free, and passed on the rerun. So a run refused on
memory is a SKIP with the guard's sentence as its reason, never a
failure -- within a ceiling the test states, so that a model that grew
still fails:

- **Catch2**: a case that solves states its ceiling first,
  `MEMORY_CEILING(gb, dofs, elements)` (`tests/MemoryRefusal.h`): the most
  bytes, free DOF and elements any guard estimates for its model, about
  twice what was measured. The test binary hooks every guard
  (`fem::SetMemoryRefusalHook`, `tests/MemoryRefusal.cpp`): a refusal held
  against the machine's memory on the case's thread `SKIP`s the case where
  the guard refuses it -- within the ceiling; past it, or in a case that
  states none, it `FAIL`s, naming the estimate. A refusal the case provoked
  by giving the guard its own `availableBytes` is the guard under test and
  passes through untouched (`MemoryRefusal::machine`), and a case whose
  model no machine holds, provoking the guard against the machine on
  purpose, says so with `MemoryRefusalExpected` for its scope.

  Catch2 reports a `SKIP` thrown inside an assertion's expression as a
  failure ("nested SKIP() called"), so a solve asserted on is run as a
  statement first: `REQUIRE_RUN(fem::RunStudy(...))`, and `CHECK_RUN`,
  `REQUIRE_FALSE_RUN`, `CHECK_FALSE_RUN`, assert its answer after. A
  refusal on another thread (a parallel solve's worker, a job's) is kept:
  a `_RUN` assertion whose run answered false judges the ones made under
  it, and a case that waited out a background job calls
  `ActOnOffThreadMemoryRefusals()` after it, or `SkipIfRefusedOnMemory(err)`
  on the error it reads -- the same verdicts.
- **python smokes**: a smoke that solves passes
  `memory_ceiling={"gb", "dofs", "elements"}` to `smoke_app.launch` (or
  `launch_app`). When it fails and the app refused a run on memory on the
  way -- a refused call's diagnostic `insufficient_memory`, or the app's
  `fem memory refusal: {json}` log record, for a refusal that came back
  some other way (a job's status, a requirement's result) --
  `host_load.refused_on_memory` holds the record to the ceiling, prints
  `<smoke>: skipped, refused on memory (...)` and the smoke exits 77, its
  ctest's `SKIP_RETURN_CODE`. Past the ceiling, or with none, it fails.

Both recognise a refusal by the guard's record, never by its words. The
GUI suite does not yet: the ImGui test engine has no skip status, so a
GUI test whose solve is refused on memory (`GuiTestsSimulation.cpp`,
`GuiTestsDemo.cpp`) still fails.

**Measuring a ceiling.** `LOBOLE_MEMORY_ESTIMATES=1` prints every guard's
estimate, refused or not (`fem memory estimate: <stage> N DOF M elements X
GB`), from the test binary or the app; run the case with memory free and
take the largest of each. **Forcing the guards.**
`LOBOLE_AVAILABLE_MEMORY_MB=1` makes every guard read 1 MB free, so every
case that solves meets a refusal at its first guard: run the suites that
way and nothing may fail -- a case that does states no ceiling, or reads a
job's error without judging it. `tests/test_fem_memory_refusal.cpp` holds
the record, the verdicts and the RPC's diagnostic; ctest's
`fem_case_refused_on_memory`, `fem_case_grew_on_memory` and
`fem_smoke_refused_on_memory` run a case, a case whose ceiling is below its
estimate, and `fem_smoke` under 1 MB, and pass only on the skip, "the model
grew", and the smoke's skip. `memory_refusal_judge` holds the smokes'
verdicts without an app: a record within the ceiling skips, one past it in
bytes, DOF or elements fails, and so does a smoke with no ceiling.

## Freed memory is overwritten

A case that reads memory after freeing it passes while the freed block
still holds the old bytes, and fails only when another allocation has
reused it -- under load, now and then. The hull-of-a-fillet case kept a
pointer into a body list `Regenerate` had replaced and crashed that way.
glibc can fill every block it frees with a set byte (and every block it
hands out with its complement); that case then failed every run.

`LOBOLE_MALLOC_PERTURB=1` turns that on for `designer_tests`
(`tests/MallocPerturb.cpp`, which holds the byte, 0xa5, in one place and
calls `mallopt` before any case runs). `tools/merge-branch.sh` sets it, so
every suite a merge runs, `--release` included, fills; the inner loop does
not. Measured on the fast lane, alternating runs on the same build on a
machine with 2 to 16 CPUs of other work, CPU time fitted against that
load: the C++ cases cost 7.6 % more (± 1.4 %, ten runs), the whole lane
5.0 % (± 2.1 %, sixteen runs, with the python and the app filled too). By hand:
`LOBOLE_MALLOC_PERTURB=1 tools/test-fast.sh`. A value other than 1 or 0 is
refused. `MALLOC_PERTURB_` given by hand wins over the variable (glibc reads
it at startup; it also reaches the python and the app) -- another byte, or
0 for none. A case that fails filled says so on stderr, with the byte to
replay it:

    designer_tests: freed memory was filled with 0xa5 (replay: MALLOC_PERTURB_=165; ...)
    MALLOC_PERTURB_=165 build/tests/designer_tests 'the case'

What it does not catch: glibc hands a small block (up to about 1 KB) freed
into its per-thread cache back unfilled, so a read after free of one of
those still reads the old bytes. ASan sees those; it is not a pre-merge
check here. Under ASan and TSan the fill is off: their allocator tracks
freed memory itself. The convention case "a test process fills freed
memory when asked" checks that the variable reaches glibc.

A pass stamped without the fill does not stand for a merge's run of a
suite that holds `designer_tests` (the headless suite, the areas, every
reader-fuzz case); the merge says so and runs it. So the run before
reporting a branch is `LOBOLE_MALLOC_PERTURB=1 tools/test-fast.sh`.

A memory budget read from the resident set measures something else when
filled: filling writes every page of every block, so the set counts what
was allocated rather than what was touched (the feature-limit refusal's
parse read 102 MB against its 94). Such a check measures inside
`UnperturbedMalloc` (`tests/MallocPerturb.h`) and runs the same work once
more filled, after reading its peak.

## What a merge runs

`tools/merge-branch.sh` decides what to run from the paths the branch
changes (`tools/merge_plan.py`), prints the decision before it runs anything
and lists at the end what it skipped and why; `--dry-run` prints the plan,
and the stamps' verdicts against a three-way merge of the branch onto main,
and changes nothing. The map is conservative: a path it does not know is
code, and code runs everything the mode runs.

One merge runs at a time on a checkout (`build/.merge.lock`): a second one
started while the first is in its suite waits, because two suites in one
build tree overwrite each other's temp files. The arguments are read
before the lock is taken, so a bad one is refused at once, and `--dry-run`
takes none. The lock is not handed down to the suite's processes
(`flock -o`): an orphan a suite left behind once held it, and every later
merge waited forever.

| the branch changes | runs |
|---|---|
| only `docs/**` and `*.md` | the convention cases (`[docs]` among them), the format gates, the tests that read a page as input; the build only if the binaries are behind |
| tests, `tools/**`, `python/lobole/**`, and docs | the cases a changed test file declares (from Catch2's own listing), a smoke script's entries, every python test for a helper or `python/lobole`, the tests that name a changed tool, the GUI suite for the GUI runner's files, and the conventions |
| anything else | everything the mode runs |

The modes: plain (`tools/test-fast.sh`, the [area
suites](#the-area-suites) the branch reaches, the [GUI
categories](#the-gui-categories-of-a-plain-merge) its code reaches, and
the action matrix's [body
actions](#the-action-matrixs-body-actions-of-a-plain-merge) on the matrix's
ground),
`--full` (the headless suite and the GUI suite), `--release` (every suite,
whatever changed), and `--no-skip` to run a mode's every suite unnarrowed. The heavy suites run on `--full`
only when the branch reaches what they cover, and always on `--release`:

| suite | its ground |
|---|---|
| the big generators (`-C generators`) | code, `python/lobole/**`, `generators/**`: a generator drives CAM, drawings and studies too |
| the full action matrix (`-C action_matrix`) | code outside CAM, FEM, drawings, the renderers and the GUI tests; `python/lobole/**`; its corpus (`tests/action_matrix/`, `tests/golden/`, `generators/`) |
| every reader-fuzz case (`-C reader_fuzz`) | `src/core/io/**`, the goldens and reader cases, `tests/mutate/`, the fuzz's own files, the kernel (`shell.nix`, `nix/**`) |
| the FEM reference cases (`-C fem_reference`, [reference cases](../simulation/README.md#reference-cases)) | `src/core/fem/**`, `src/femgpu/**`, the material library, the simulation RPC, the cases and their tool, the page they write, the kernel |

The STEP corpus (`-C step_corpus`,
[NIST's files](../interchange/README.md#the-step-corpus-as-a-test)) takes
under a minute at four workers, so a merge of any mode runs it when it
touches its ground: the STEP reader and writer (`src/cad/CADKernel*`,
`src/ui/StepExport*`, the Import feature, the integrator), the kernel
(`shell.nix`, `nix/**`), and the tool, its manifests and its rows. Where
nobody has fetched the files it skips, and the merge says so.

They ran on every `--full` merge before: an hour of six to twelve busy cores,
the main source of the load every other agent's suites ran under.

**A suite is not run twice on the same files.** `tools/ctest` and the GUI
runner stamp a run that passes on a committed tree (`build/suite-stamps/`,
`tools/suite_stamp.py`): the tree hash, read before and after the run with
no tracked file modified and nothing untracked under the source
directories, the toolchain (every store path the build was configured
against and the suites' environment holds, the build type and options), and
which tests ran (the ctest arguments; `-LE gui` stands for the fast lane
and the area suites too, not the reverse). The merge builds, then reads the worktree's stamps
against main's tree after the pick (`tools/merge_plan.py reuse`) and says,
suite by suite, what it reused and why:

| main's tree against the stamped one | the suite |
|---|---|
| the same files | reused |
| differs only in docs, tests, `tools/**` or `python/lobole/**` | headless: only the tests those paths reach (the subset rule above); the GUI and heavy suites: reused when the plan would not run them for those paths |
| differs where a plain merge's GUI categories do not reach | its GUI run: reused |
| differs in code | headless and GUI: run whole; a heavy suite: run when the difference touches its ground |
| another toolchain, a tree the repository lacks, or `--release` with any difference | run |

Why this is sound: the stamp says every test passed on the stamped tree's
bytes, and a test whose inputs are the same bytes gives the same verdict.
The map that decides what a branch's changes can reach decides it for the
difference between the stamped tree and main's, and every test that
difference can reach runs on main's tree, beside the branch's change: the
interaction between the branch and what landed since is exactly what that
difference holds. The branch's own changes need no second run: they are in
the stamped tree and passed there. The difference is taken between trees,
so it holds whatever main gained since the branch's base and the branch's
own commits after the run. It is taken against the tree as PICKED, before the
landing numbers the branch's format placeholder: the worktree ran on it, and the
numbering is a mechanical rename, so when it changed the tree the merge runs
the tests that check a numbering (the format gates, the goldens and
`action_matrix_selftest`) on main's tree instead of the whole lane.

Code is not narrowed further. A change under `src/` is linked into every
test, so no map of paths to labels says which of them can observe it; a
merge whose window holds code runs the whole lane, as it did. The area
suites below are the one exception, and a chosen one. The reuse
pays when the worktree's last run is on main's current code: the agent
rebases onto main and runs `LOBOLE_MALLOC_PERTURB=1 tools/test-fast.sh`
before reporting ([filled](#freed-memory-is-overwritten), as the merge's
run is), and main
moves only in docs, tools or tests before the landing. That saves the fast
lane (minutes of every free core) for a test subset of seconds.

### The GUI categories of a plain merge

A plain merge ran no GUI test, and two GUI failures landed that way. It
runs the GUI categories the branch's code reaches: `GUI_AREAS` in
`tools/merge_plan.py` maps each area of `src/` to the categories whose tests
drive it, and the runner cuts its shards to them (`--categories`). The plan
prints the categories, the recorded serial seconds of their tests, and which
area and path brought each in.

| the branch changes | GUI categories |
|---|---|
| features (`src/core/features/**`, `SweepCrossing`, the kernel layer `src/cad/**`, `CreateActions`, `FeatureEditor`, the preview) | `defaults`, `defaults_scale`, `curves`, `document`, `properties`, `pattern`, `direct` and each feature's own (`fillet`, `hole`, `thread`, ...) |
| the FEM (`src/core/fem/**`, `src/femgpu/**`, `Study*`, `Sim*`) | `sim`, `defaults` |
| CAM (`src/core/cam/**`, `Cam*`) | `cam` |
| routes, drawings | their own categories and `defaults` |
| sketches, assemblies, motion, measure, tolerances, imports and scans, the project and its files, the viewport and renderers, the app's shell, ... | their own categories |
| a GUI test file | the categories it registers |
| the harness (`src/app/GuiTests.*`, `GuiTestsCommon`), the runner's files, `--no-skip` | the whole suite |
| code no row covers (`src/remote/**`, `AppState.h`) | none |

`merge_reuse_selftest` requires every file under `src/ui` and `src/core` to
match a row or `NO_GUI`, so a new area cannot land unmapped, and every
category a row names to be one a GUI test registers. An area with a
creation tool runs `defaults` as well, its tool's
[defaults test](tool-sessions.md#defaults-and-refusals): for every GUI test
file registering a `defaults` test, the row covering most of its other
tests must name `defaults` (`merge_plan.defaults_gaps`). A row is a judgement
of which tests can see a change, as the area suites are: a change that
breaks a category its area does not list is caught by the next `--full`
merge. Measured in five shards on a busy machine, `cam` (74 tests) took
54 s, `sim` (45) 112 s and the features' categories (198) 113 s; the
plan's own estimate is the recorded serial time, which the shards divide.

A worktree's GUI pass is reused as the other suites' are: a pass of the
whole suite, or of `--categories` that hold the merge's (stamped under its
categories), stands for the merge's run when main's tree after the pick
differs from the stamped one only where those categories do not reach.

### The action matrix's body actions of a plain merge

A mirror that turned a ghost body inside out landed through a plain merge,
which ran no part of the [action
matrix](../modeling/README.md#action-matrix). A plain merge whose branch
touches the full matrix's ground (the table above: code outside CAM, FEM,
drawings, the renderers and the GUI tests, `python/lobole/**`, the corpus,
the tool) now runs four of its actions -- `body.mirror`,
`body.pattern_linear`, `body.pattern_circular` and `body.split` -- on every
design: `action_matrix_body` (`tools/ctest -C action_matrix -L
body_actions`; `tests/action_matrix_smoke.py --body`, four instances, fewer
when free memory holds fewer). It is judged against the baseline's rows
for those four actions alone (`run --actions`), so a pass that became a
fail or a refusal fails the merge with the design, the entity and the
action (`- <design> body:<n> body.mirror: pass -> fail`).
It took 69 s on four instances (205 s of CPU) and caught the mirror
regression. The plan prints it as `matrix_body` with the path that brought
it in. `--full` and `--release` run the whole matrix on that ground, which
holds these actions, so they do not run it again; its label is not
`action_matrix`, so `-L action_matrix` does not either.

Its pass is reused as a heavy suite's is: a stamp of `-L body_actions`, or
of the whole sweep (`-L action_matrix`), stands for the merge's run when
main's tree after the pick differs from the stamped one only off the
matrix's ground.

## Every suite runs nightly

No merge and no `test-fast.sh` runs a test labelled `slow`, and a merge
runs only the suites its paths reach, so between releases nothing ran the
whole of it: two slow tests went red unseen, one for a day after the
change that broke it (a smoke comparing a revision across two instances)
and one for longer (a fuzz seed falling into a known kernel bug). Running
the slow tests a merge's paths reach would cost a FEM-touching merge the
eleven-minute buckling case on its own, and a night of merges an hour or
more; the whole of it once a night blocks no merge.

So the last item of every night's work queue, after its last merge, is
`tools/nightly-suites.sh`: it builds main's checkout as it stands and runs
the headless suite (`-LE gui`, the slow tests included), the GUI suite, the
python GUI smokes (`-L pygui`) and the STEP corpus (`-C step_corpus`) --
those four, not the other configured suites (the big generators, the action matrix, every reader-fuzz case, the
kernel cases, the FEM reference cases), which a merge runs when its paths
reach them and a release always, and not the [blend
scoreboard](../modeling/README.md#the-blend-scoreboard), which is run by hand
after a change to blends. It runs only on main's own checkout, and
holds `build/.merge.lock` for the whole run, so no merge lands between its
build and its suites and the commit it records is the one it tested. It
keeps the whole log under
`<state>/lobole/nightly/`, appends one line (date, commit, verdict,
passed/total over all four, wall time, uncommitted file count, skipped
tests, the failing tests' names, GUI ones marked `gui:`) to `history.tsv`
there and rewrites `latest.txt`; a run that is not green raises a desktop
notification. A run that passed without running what it is for -- the
MuJoCo checks skipped for want of mujoco, the STEP corpus for want of its
files, or main moved under it -- is
`incomplete`, not green. `tools/nightly-suites.sh --status` prints the last
line; any other argument but `--help` is refused. A red line is read
first thing and bisected across that night's merges the same morning, so a
break is never more than a day old.

The nightly run is also where the MuJoCo checks run
([MJCF and URDF](../interchange/README.md#exporting-mjcf-and-urdf)). The app
links no MuJoCo and shell.nix carries no `mujoco` package, so merges, other
worktrees and CI never build it; `tests/mjcf_export_smoke.py` skips (77)
where `import mujoco` fails. The script builds the package from the shell's
own nixpkgs (`python3.withPackages (ps: [ps.mujoco])`, the shell's python
version, so its extension loads) and hands its `site-packages` to the
headless suite as `LOBOLE_MUJOCO_SITE`, which the smoke appends to its path:
`mjcf_export_smoke` and the slow `mjcf_export_woodcutter_smoke` run there.
A build that fails leaves the variable unset and the two skip, saying so in
the log. To run them by hand, set it the same way:
`LOBOLE_MUJOCO_SITE=$(tools/mujoco-site.sh) tools/ctest -L mjcf`.

## The area suites

A few tests take half a minute or more each, and in a lane that is
otherwise done in under a minute they set its floor: `nonlinear_smoke`,
the two CalculiX cases that solve a bimetal strip and a lug on a pin
(`tests/test_fem_calculix.cpp`), and `photo_carve_smoke`. They carry a
label `heavy_<area>` where they are written, as `[slow]` is: the Catch2
tag `[heavy_fem]`, `LABELS heavy_photo` in `tests/CMakeLists.txt`.
`tools/test-fast.sh` leaves them out (`-LE 'gui|slow|heavy_'`), and
`tools/ctest -L heavy_fem` runs one area.

They still run: in the whole headless suite (`tools/ctest -LE gui`, so in
CI and in a `--full` or `--release` merge that runs it whole), and in any
other merge -- a plain one, or a headless suite narrowed to a subset --
when the branch touches the area's ground (`tools/merge_plan.py`, `AREAS`):

| label | its ground |
|---|---|
| `heavy_fem` | `src/core/fem/**` (the studies, the mesher, CalculiX's deck), `src/femgpu/**`, the material library, the mesher's integrator, the child process ccx runs in, the simulation RPC, the kernel and Netgen (`shell.nix`, `nix/**`), the tests' helpers and the python client they drive the app through |
| `heavy_photo` | `lobole.photo` and the package's `__init__`, the kernel (OpenCV and numpy come from `shell.nix`); it never drives the app |

and in each, the area's own tests: a file under `tests/` naming the tag, a
script registered with the label, read from the tree, so a test labelled
where it is written joins its area's ground with no list to edit. A
headless subset leaves the area's tests to the area's own run. Docs do not
reach them; code elsewhere does not either. That is the trade: a change to,
say, the routing RPCs that breaks the bimetal through the assembly solver
is caught by the next whole headless suite, not by its own plain merge --
against about 145 s off every plain merge and every inner loop. The area's
stamp (`-L heavy_fem`) is reused as the other suites' are, and a pass of
`-LE gui`, or of `-LE 'gui|slow'` from before the areas left the lane,
covers it too.

Add a test to an area only when it is in the same class -- half a minute
or more, and only its area's code can change its verdict. A new area is a
row in `AREAS` and a label; `test-fast.sh`'s `heavy_` pattern already
leaves it out.

## Recording a scene

The test engine records video: `ctx->CaptureBeginVideo()` and
`CaptureEndVideo()` around a test's steps write an mp4 through ffmpeg (found
on `PATH`, as `export_motion_video` finds it). The frames come from the app,
not the display: the engine asks for each frame's pixels from inside
`ImGuiTestEngine_PostSwap`, and `CaptureForTestEngine` (`app/main.cpp`)
re-renders that frame, scene and interface from the same draw data, through
`CaptureScreenshot`, the remote screenshot's path. The swapchain is never
read, and under Xvfb nothing outside the app could read it: the driver
presents without passing through the X framebuffer, so `x11grab` and
`xwd -root` both see black. The engine calls the hook only while it
captures, so an ordinary frame costs nothing.

- **The clock.** A recording is one video frame per frame of the suite's
  fixed 1/60 s clock, at 60 fps, however long each frame took to render.
  Ending a video sets the engine's `ConfigFixedDeltaTime` to 0 (wall clock),
  so `EndRecording` (`guitests/GuiTestsDemo.cpp`) puts the suite's back --
  every test after it would otherwise judge double-clicks by machine load.
  Motion and assembly-sequence playback tick on that clock
  (`ImGui::GetTime()`), so Play in a scene runs at its own pace in the
  clip; CAM playback still ticks on the wall clock.
- **The speed.** While it records, the engine switches a Fast run to
  Cinematic: a mouse move glides and then pauses. Step a timed sequence with
  `ctx->Yield()`, one frame each, not with mouse moves --
  `capture/records_a_clip` once recorded two minutes where it meant two
  seconds. `--gui-test-speed fast|normal|cinematic` sets the speed for a
  whole run.
- **The size.** The engine rounds a video's size to even sides and then,
  on a window already even, rounds it down by two (1280x720 became
  1278x718); `BeginRecording` asks an even window for no rounding.
- `capture/records_a_clip` records two seconds of a turning camera, decodes
  them and checks the clip: every frame, the window's size, not black,
  moving. CI's GUI job installs ffmpeg for it.

`--capture-dir <dir>` is where a scene writes its clip
(`GuiTestCaptureDir()`); a scene given none runs the same steps and records
nothing, which is how it stays in the suite. The `demo` category is the
release video's scenes, recorded by `tools/demo/record.sh`
([tools/demo/README.md](../../tools/demo/README.md)) at Cinematic speed in a
window `--window-size` makes 3840x2160, with `--ui-scale 2` drawing a
1920x1080 layout at HiDPI density -- a size and scale only a run that asks
gets, since the suite's layout tests assert what fits at 1280x720 and 1.0.
Mouse and scroll speeds scale with `--ui-scale`, and the recording keeps
every window where it is (`ImGuiCaptureFlags_IncludeOtherWindows`): without
it the capture tool hides and moves windows while it records, and a tool
window's button had nothing under the mouse.

## Making a widget addressable

Tests, `ui_items` and remote UI driving all address widgets by path. What
makes a widget unreachable by name:

- **`##label`** hides the label *and* leaves the widget with no name, so only
  the numeric id `ui_items` reports reaches it. Use `"Visible###stable_id"`:
  same appearance, addressable. `LabeledCombo` uses `"###" + label`.
- **A bare `ImGui::Combo("Label", …)`** gathers with an empty label; give it
  `"Label###id"`.
- **`PushID(int)`** makes a scope that cannot be a path segment;
  `PushID(const char*)` can (`//###ToolWindow/Distance/##expr` works). For a
  repeated widget, put the unique part in the id
  (`"###material_<id>"`) rather than wrapping it in a scope.
- **An unnamed table** (`BeginTable("##…")`) is an unaddressable scope, and a
  `**` wildcard crawl over one can outrun the engine's 300 s watchdog. Name
  tables: `BeginTable("###vars_table", …)` makes
  `//Variables/###vars_table/###var_expr_project_len` resolve.
- **A widget scrolled out of its panel** reports an empty label, though
  `ui_items` still lists it. A `###id` fixes that too: `ItemInfo` resolves a
  path by hash and never consults the label.
- `ui_items`' `label_truncated` says the test engine's 32-byte debug label
  buffer cut the label, not that anything was clipped on screen. What a
  layout test asserts instead is the user-visible contract: a row too long
  for its panel is still addressable by id and readable on hover
  (`tabs/panel_tabs_fit_and_name_on_hover`,
  `assembly/a_long_row_elides_and_names_itself`).
- A combo popup does not take window focus: address it by the popup's own
  window name, not `//$FOCUSED`.
- `ComboClick` wants a ref relative to the window:
  `SetRef("//###ToolWindow")` then `ComboClick("###dwg_orientation/front")`.
  The window-qualified form fails with an assertion about the popup that does
  not read as an addressing problem.
- The tool window is `###ToolWindow` for every tool, so
  `//Hole###ToolWindow` drives whichever session is open.
- A face centre guessed from a primitive's sizes can land on an edge, which
  correctly outranks the face in the pick. Derive click points from
  `GetBoundingBox`.
- A test that types through `ItemInputValue` clears the field with Ctrl+A
  first, so it tests the commit, not how the field opens. If what changed is
  how a field opens, open it and type.
- A test for a background behaviour must prove the thing is really in the
  background (the terminal's tab test checks which tab is visible).

## What the GUI tests cover

"Driven through the GUI" means a test clicks the toolbar button, fills the
tool window and accepts, and then checks the **geometry**, not only that a
feature appeared.

| Feature | Toolbar | GUI test |
|---|---|---|
| Box / Cylinder / Sphere | `###tb_box` … | `primitive/*` (face pick, drag snap, Accept, one undo), `document/create_sphere_and_cylinder`. Most tests that just need a body add a stored box as a fixture (`AddFixtureBox`), not through the tool |
| Sketch | `###tb_new_sketch` | `sketch/*`; plane picks from the tree and the datum row |
| Extrude | `###tb_extrude`, `###tb_sk_extrude` | `sketch/model_toolbar_extrudes_finished`, `handles/extrude_arrow_drag_sets_distance` |
| Revolve | `###tb_revolve`, `###tb_sk_revolve` | `revolve/profile_beside_the_axis_rings` (volume against Pappus) |
| Sweep | `###tb_sweep` | `sweep/profile_along_a_path_makes_a_bar` |
| Loft | `###tb_loft` | `loft/two_profiles_via_the_section_combo` |
| Pipe / 3D curve | `###tb_pipe`, `###tb_curve3d` | `curves/pipe_along_helix_makes_body`, `curves/create_helix_from_menu` |
| Fillet / Chamfer | `###tb_fillet`, `###tb_chamfer` | `fillet/fillet_body_edge_via_click`, `chamfer/edge_via_click_makes_a_chamfer` |
| Hole | `###tb_hole`, `###tb_sk_hole` | `hole/*` |
| Hole pattern | `###tb_hole_pattern` | `pattern/tool_makes_a_pattern_and_its_holes`, `pattern/copy_from_a_neighbour_lands_under_it`, `defaults/hole_pattern` |
| Shell | `###tb_shell` | `shell/open_face_pick_hollows_the_box` |
| Draft | `###tb_draft` | `draft/face_pick_names_the_body` |
| Delete Face | `###tb_delete_face` | `direct/delete_preselected_bore`, `direct/add_the_feature_takes_the_floor`, `direct/refused_delete_names_the_face`, `direct/pick_faces_repairs_a_dangling_ref` |
| Offset Face | `###tb_offset_face` | `direct/offset_handle_drags_the_distance` |
| Move Face | `###tb_move_face` | `direct/move_preselected_bore` |
| Replace Face | `###tb_replace_face` | `direct/replace_top_onto_a_datum_row` (the target from the tree) |
| Split / Refine | `###tb_split`, `###tb_refine` | `split/*`, `refine/merges_the_seam_left_by_a_union` |
| Rib | `###tb_rib` | `rib/menu_rib_previews_and_adds_volume` |
| Thread | `###tb_thread` | `thread/face_pick_fills_the_slot` |
| Snap hook | `###tb_snap_hook` | `snap_hook/tool_grows_a_hook_and_its_ring_turns_the_nose` (seeded from the selected face; refuses until its length and undercut are typed; whole wall lines from the print; the ring turns the nose a quarter turn), `defaults/snap_hook` |
| Cam profile | `###tb_cam_profile` | `cam_profile/tool_cuts_the_default_lobe_on_a_picked_hub` (the hub's radius and length, the lobe's top) |
| Boolean | `###tb_boolean` | tests in `GuiTestsProject.cpp` and `refine/merges_the_seam_left_by_a_union` |
| Cradle | `###tb_cradle` | `cradle/a_block_cut_to_a_ball_off_the_frame`, `defaults/cradle` (refused without a print process) |
| Align (an import's placement) | `###tb_align` | `align/a_floor_picked_on_a_scan_is_one_undo_step` (waits for a pick, Accept disabled; a floor clicked previews; one undo step; Cancel puts it back). It edits an Import, so it is not a `defaults/*` creation case |
| Pattern / Mirror | `###tb_pattern`, `###tb_mirror` | `pattern/*` (including `pattern/cut_row_is_the_pattern_source`: a hole patterns as a hole, its source the cut's tree row) |
| Sheet metal | `###tb_base_flange`, `###tb_edge_flange`, `###tb_flat_pattern`, `###tb_hem`, `###tb_jog`, `###tb_fold`, `###tb_corner_relief`, `###tb_normal_cut`, `###tb_unfold`, `###tb_refold` (one flyout, `**/sheet/###more`) | `sheetmetal/edge_pick_bends_a_wall`, `sheetmetal/panel_declares_the_stock`, `sheetmetal/flat_view_on_a_sheet`, `sheetmetal/fold_turns_a_tab` |
| Datum plane / axis | `###tb_datum_plane`, `###tb_datum_axis` | `datum/plane_offset_then_sketch_on_its_row` |

Every creation tool is also opened with nothing selected by the `defaults/*`
gate. Assembly mates, drawing dimensions, simulation and CAM have their own
click-through suites (`assembly/*`, `routes/*`, `drawing/*`, `sim/*`, `cam/*`), which reach
tools through the tool window rather than every toolbar id.

Not driven by a click: **Import** (File > Import, Ctrl+I), because its first
step is the desktop's file dialog — an xdg portal process outside ImGui and
outside the test engine, which also means a stray click on a file-dialog
button during a test opens a real picker on the developer's desktop. The
`import/*` tests call the action behind it (`ui::StartImport`) with a
fixture and click everything after; the readers are covered headlessly. Also the sketch toolbar's reference
image button and its display toggles (`###tb_sk_image`, and
`###tb_sk_autocon` and `###tb_sk_glyphs` in the modes flyout).

`parity/clicking_and_scripting_agree` builds the same part and drawing sheet by
clicking and over the script surface and compares them.

## The tab-kind coverage matrix

`python3 tools/coverage_matrix.py` prints it (`--out FILE` writes it); it is
not committed, because a copy in the tree goes stale with the next GUI test.
It takes the test list from the binary (`lobole --gui-test-list`) and
credits tests by scanning their bodies. For each interactive tool (measure, section,
mate, gizmo, preview handles, sketch dimensions and drawing, the CAM tool,
simulation loads, the feature tree, the tab bar) it counts the tests that
exercise it on each tab kind it claims to support (part, assembly, drawing),
and flags `GAP` and thin cells. The defect shape it exists for is "tested on a
part tab and nowhere else": the tests that exist all pass while a whole tab
kind is broken.

## Other checks on the UI

- `tests/test_conventions.cpp` holds the UI's source-level rules: no raw
  numeric field outside `ui::ExprInput`; background jobs polled only by the
  loop; one icon table; every tool-session sentinel registered; every scene
  renderer registered.
- `tests/render_pixel_smoke.py` re-renders a fixed scene and diffs it byte
  for byte against a per-GPU baseline; run it after touching the renderers or
  `RendererSync.cpp`.
- A smoke launches its app through `tests/smoke_app.py`, `--headless` by
  default, with `LOBOLE_RENDERER=none` unless its env names the variable: it
  cannot pay for a device, and a pixel call is refused as `no_renderer`. A
  smoke that draws passes `renders=True`, which leaves the variable unset
  and asks `renderer_start` once the app listens. Where the machine has no
  renderer to give -- `ping`'s `renderer.unavailable` names no Vulkan
  loader, an instance with no driver (`VK_ERROR_INCOMPATIBLE_DRIVER`) or no
  device -- that raises `NoRendererError`, which an uncaught one turns into
  exit 77, a skip; a refusal at any later step (a device that will not be
  created, a renderer that will not initialise) is a bring-up that broke,
  and fails the smoke (`tests/startup_failure_smoke.py` holds both). Its ctest carries `SKIP_RETURN_CODE 77` and `RESOURCE_LOCK
  gpu` (`test_conventions.cpp` holds every `renders=True` smoke to both).
  The first rendering call's timeout, not the launch's, takes
  `SANITIZED_LAUNCH_SLOWDOWN`: that is where the renderer starts.
- Every app a smoke launches (`tests/smoke_app.py`) and every generator test
  checks its own answers against their rows' typed `returns`
  (`LOBOLE_STRICT_RETURNS=1`), a batch's calls and parked answers included,
  so a drift fails the test that reached it. `LOBOLE_RETURNS_LOG=<dir>` on
  any suite, then `tools/rpc-returns-coverage.py <dir>`, says how much of
  the surface the suite answered and which optional fields nothing carried
  ([rpc.md](../scripting/rpc.md#the-server-checks-its-answers)).
- `--headless` instances have no panels and build no overlays, so anything
  drawn over the viewport by the UI (handles, glyphs, sketch annotations)
  needs a windowed instance (`tools/headless-preview.sh --gui`) or a GUI
  test.

## Known gap

`ResetAppForTest` does not close the floating windows opened by flags it does
not know: `simulationToolOpen`, `bomWindowOpen`, `camGenerateOpen`,
`drawingAddViewOpen` and the assembly editor fields. The BOM test closes its
own window; the others rely on the tests that open them. A stray floating
window eats the viewport clicks of every test after it.
