# Long operations off the frame

Anything that takes seconds runs on a worker thread as an entry in one
registry, and the frame keeps drawing. The rule every job follows:

> The worker touches only pure data, and every Document mutation stays on the
> main thread.

## The registry

`ui::BackgroundJob` (`src/ui/BackgroundJob.h`) is one running operation:

| field | meaning |
|---|---|
| `id` | handed out by `StartBackgroundJob` from a session counter, never reused: the handle a study job is asked about and cancelled by |
| `kind` | `"cam"`, `"cam-verify"`, `"cam-simulate"`, `"sync"`, `"topo"`, `"study"`, `"check"`, `"mesh"`, `"requirements"`, `"import"`, `"import_project"`, `"motion"`, `"motion-video"`, `"open"`, `"job-warm"`, `"fit-warm"`, `"body-measures"`, `"requirements-digests"`, `"route"`, `"drawing"`, `"contact"`, `"interference"`, `"insertion"`, `"assembly_sequence"`, `"design_sweep"`, `"optimize"`, `"size_members"`, `"feature"`, `"align"`, `"deviation"`, `"attachment"`, `"check_model"`, `"join"`, `"motion_clearance"`, `"mate_range"`, `"route_report"`, `"route_clip_sites"`, `"clip_route"`, `"route_edit"`, `"route_problem"`, `"route_propose"` |
| `label` | shown as-is ("Clearing 'Pocket', pass 2 of 4") |
| `fraction` | atomic; `< 0` is indeterminate (no bar) |
| `cancel` | atomic request set by the main thread; a job may ignore it |
| `cancellable` | whether cancel does anything; the UI and `background_jobs` read it |
| `owner` | the RPC connection a STUDY job dies with (0: none -- the GUI started it, or `outlive_client`); CAM passes have none |
| `studyId`, `cancelReason` | which study a study job runs; why `cancel` was set, for the record kept once it is reaped |
| `done` | set by the worker last |
| `error`, `thread`, `started`, `reaped` | |
| `finish` | runs on the **main** thread after the join; returns `false` to be called again next frame, which is how a sliced main-thread step (the import's materialize, the motion video's pose-and-capture) fits without a second mechanism |

The destructor sets `cancel` and joins. The verbs are in
`src/ui/BackgroundJobs.h`: `StartBackgroundJob`, `BackgroundJobRunning`,
`FindBackgroundJob`, `CancelBackgroundJobs`, `JoinBackgroundJobs`,
`ListBackgroundJobs`, `ReapBackgroundJobs`, and by id
`FindBackgroundJobById`, `CancelBackgroundJobById`, `CancelJobsOwnedBy`
and `FinishedJobById` (the reap records how each job ended -- done,
cancelled or failed -- and keeps the last 64 in `AppState::finishedJobs`).

**One poll site.** `ui::PollBackgroundJobs` (`PumpRenderJob`, then
`ReapBackgroundJobs`, then `ui::RefreshRequirementsInPlace`, which measures
the [expression requirements](../requirements/README.md#expression) whose
values moved -- not a job, and here for the same reason) is called once per
iteration by each of the app's two loops in `src/app/main.cpp`: the windowed
frame loop and the `--headless` loop.
Where a job is reaped is therefore not a property of which panel is open: a
push completes with the History panel closed, and a solve lands after leaving
Simulation mode. A `finish` may start a successor (that is how a queue of
passes advances), so the reap walks only the entries that existed when it
began. The RPC handlers may also call `ReapBackgroundJobs`, because a handler
must apply a finished result before it answers a question about it. One
that a `finish` calls (`check_model` starting a study) reaps the other jobs
and leaves the one whose `finish` is running alone.

`tests/test_conventions.cpp`, "a background job is polled by the loop, never
by a panel", fails if any file under `src/ui` other than `BackgroundJobs.cpp`
calls `PumpRenderJob` or `ReapBackgroundJobs`. It is checked rather than
remembered because a poll call looks equally at home in a draw function.

**Deliberately not unified:** the progress vocabulary (a job's domain keeps
its own counters — the import's parts done, the topology run's compliance —
and writes `label` and `fraction` for everyone else), cancellability (a job
that cannot be interrupted says so), and the result type (it lives in the
domain's own struct and is consumed by that domain's `finish`).

**Progress UI.** One widget, `DrawJobProgress` (`src/ui/Widgets.h`), used by
the open and import modals, the render-still progress, the Generate window,
the Study panel, the motion window, the requirements panel, the Routes
section (a solve, a search for clip sites) and the drawing panel's view list. `test_conventions.cpp` ("every long operation draws the
one progress bar") fails on an `ImGui::ProgressBar` anywhere but
`Widgets.cpp`, so a new long operation cannot grow a bar of its own. A modal is used only where nothing else is safe while
the job runs (an import or an open is building the document); elsewhere the
bar sits where the work was asked for and the rest of the UI stays live.

**RPC.** `background_jobs` lists what is running (id, kind, label, fraction,
cancellable), its row naming every kind a job is given (`test_conventions.cpp`,
"every background job kind is in background_jobs' row"), and
`cancel_background_job {kind}` requests a cancel; a study
job is also asked about and cancelled by its id, `study_status {job}` and
`cancel_study {job}`
([studies as jobs](../simulation/README.md#studies-as-jobs)); for `cam`
it first empties the CAM queues (`CancelCamPasses`). Both work without a part
tab. They are not called `jobs`, because on this API a job is the CAM job
document.

## The cancel rule

Every cancellable kind follows one rule:

> **A cancel never applies a half-finished change to the model; results
> already paid for are kept as results.**

"Paid for" means whole: a pass, a view, a sample, an iterate, a measured
point is kept; a part of one answer is not, because a partial report reads
as a complete one (a contact report missing pairs reads as fewer contacts).
A kind with nothing to interrupt says `cancellable: false`, and a cancel
asked of it changes nothing it does; such a job is recorded as `done`, not
`cancelled`, when it runs to its end. `tests/test_conventions.cpp`, "every
job kind states its cancel and names a test of it", fails on a kind with no
row here, a row with no outcome, or a test named below that does not exist.

| kind | what a cancel keeps | the test of it |
|---|---|---|
| `cam` | not cancellable mid-pass: the pass in flight finishes and is cached; the queues are emptied, the pending toolpaths say so, a waiting post or verify is refused | `an adaptive pocket is cleared off the frame and lands complete`, `cam_parked_smoke.py::main` |
| `cam-verify` | not cancellable: the carve runs to its end; a waiting `cam_verify` is refused, and its verdict is not cached (the next call carves again) | `cam_parked_smoke.py::cancel_cam_verify` |
| `cam-simulate` | not cancellable: the read runs to its end and the playback opens | `cam_parked_smoke.py::cancel_cam_simulate` |
| `sync` | the transfer, which git cannot interrupt, finishes and what it fetched or cloned is kept; the step that would change the open project after it -- a pull's merge, a clone's open -- does not run | `a cancelled clone keeps what it cloned and does not open it` |
| `topo` | its best iterate, stored as the study's result marked `cancelled` (it replaces the earlier result, and is never reused as a cached answer) | `topo_smoke.py::main` |
| `study` | nothing: a solve cancelled is an answer nobody wants, even one a direct factorization finished after the cancel | `fem_async_smoke.py::main` |
| `check` | the studies solved whole before the cancel; the one in flight is dropped | `topo_build_smoke.py::main` |
| `mesh` | nothing: the report is a question about the mesh, dropped with it | `a study solved on the registry lands in its own simulation, not the active tab` |
| `requirements` | the evidence each requirement already measured; the measure in flight is not landed | `requirements/a_slow_check_keeps_the_frame`, `requirements_smoke.py::off_frame` |
| `design_sweep` | the points it measured, the answer marked cancelled; the model is never touched (it sweeps copies) | `requirements/a_sweep_by_clicking`, `design_sweep_smoke.py::main` |
| `optimize` | best point evaluated so far, marked cancelled with `applied: false`; the model is never touched unless `apply: true` finished | `requirements/a_search_finds_the_design`, `design_sweep_smoke.py::test_optimize_cancel` |
| `size_members` | the sizes reached so far, marked cancelled, `feasible: false`, `applied: false`; no Pipe is touched unless `apply: true` finished | `size_members_smoke.py::main` |
| `import` | nothing: the part is unchanged and the read dropped; once it materializes it is not cancellable and lands whole | `import/a_mesh_import_runs_in_background`, `import_job_smoke.py::main` |
| `import_project` | nothing: the open project, untouched; nothing moves in until the whole read is done and checked | `import_assembly_smoke.py::cancel_import`, `file/an_assembly_imported_from_a_project` |
| `motion` | the leading samples whose every check landed, the result marked cancelled | `study_jobs_smoke.py::main` |
| `motion-video` | the pose restored, no video file; the frames written stay in their folder | `motion_video_smoke.py::main` |
| `open` | the open project, untouched: nothing in `AppState` changes until the adopt | `file/a_slow_open_shows_progress_and_cancels` |
| `job-warm` | not cancellable: it is a warm cache, nothing a person asked for, and the open it follows is whole either way | `cam_parked_smoke.py::cancel_job_warm` |
| `fit-warm` | not cancellable: the exact boxes of a big assembly's or part's bodies, a warm cache like `job-warm`; the next open, or first visit to a big tab, cancels it, and its second framing is dropped when the camera moved or another tab is in front | `assembly/a_big_assembly_is_framed_off_the_open` |
| `body-measures` | not cancellable: the volumes, exact boxes and digests of a part's many bodies, a warm cache like `fit-warm`; what it did not file is measured where it is next asked ([body measures](#body-measures)) | `a part's body measures are taken off the frame, the same bits`, `body_measures_smoke.py::main` |
| `requirements-digests` | not cancellable: the bodies' digests the Requirements panel's rows read, a warm cache like `fit-warm`; its rows read `checking` until it lands ([requirements](../requirements/README.md#the-panel)) | `The requirements panel takes the bodies' digests off the frame` |
| `route` | nothing: the routes keep the runs they had (their saved ones), and the next solve of the assembly builds those still stale in place; the meshes it made are kept in the collision cache | `A route solve off the frame that is cancelled keeps the runs the routes had` |
| `drawing` | the views that landed, with their saved projections; the rest say "projection cancelled" and resume on the next update | `a cancelled drawing projection says so and resumes`, `drawing/a_cancelled_projection_resumes` |
| `contact` | nothing: a report of some pairs would read as the report of all of them | `contact_smoke.py::main` |
| `interference` | not cancellable (one boolean): the waiting call answers | `contact_smoke.py::cancel_interference` |
| `insertion` | nothing: the waiting `check_insertion` is refused | `insertion_smoke.py::cancel_insertion` |
| `assembly_sequence` | nothing: the waiting `check_assembly_sequence` is refused | `assembly_sequence_smoke.py::cancel_assembly_sequence` |
| `containment` | nothing: a reach over some of the points would read as the reach; the waiting `check_containment` is refused saying so | `geometry_requirements_smoke.py::containment_off_frame` |
| `feature` | an edit's build: the edit, rolled back with no undo step; an RPC's trial of a direct edit: the call, refused, the document as it was; an existing feature's: the feature, marked not built (cancelled), until it is asked for ([heavy features](#heavy-features)) | `direct/cancelling_a_heavy_delete_undoes_it`, `direct/cancelling_a_rebuild_leaves_it_not_built`, `heavy_feature_smoke.py::main`, `A build stops on its cancel and keeps nothing` |
| `align` | nothing: the import stays where it stood; the waiting `align_import` is refused, and the Align tool keeps the import unmoved with Accept disabled | `scan_align_smoke.py::cancel_align`, `align/a_best_fit_runs_off_the_frame` |
| `deviation` | nothing: a comparison changes nothing; the waiting `compare_scan` or `set_scan_deviation` is refused saying so and no map is shown, and the Compare to scan tool says it was cancelled | `scan_align_smoke.py::cancel_compare` |
| `attachment` | nothing: a report on some of the parts would read as the report on all of them; the waiting `check_attachment` is refused saying so, and the marks the last check left stay. Answers already measured stay in the check's cache | `attachment_smoke.py::main` |
| `check_model` | nothing: a list with some checks missing would read as the whole list; the waiting `check_model` is refused saying so. A study `run` finished before the cancel keeps its result | `check_model_smoke.py::cancel_check` |
| `join` | nothing: no mates are added and the waiting `add_mate {joint}` is refused saying so; answers already measured stay in the attachment cache | `attachment_smoke.py::main` |
| `motion_clearance` | nothing: a nearest approach over some of the pairs would read as the nearest over all of them; the waiting `motion_clearance` is refused saying so, and a study run it started is cancelled (keeping what a cancelled run keeps) | `motion_clearance_flexible_smoke.py::main` |
| `mate_range` | nothing: an end found one way says nothing of the other, and a range is not written from half a search; the waiting `mate_range` is refused saying so, and its `apply` writes nothing | `mate_range_smoke.py::cancel_mate_range` |
| `route_report` | nothing: a report on some of the samples would read as the report on all of them; the waiting `route_report` is refused saying so | `route_report and route_clip_sites off the frame answer what they answer in place, and a cancelled one answers nothing` |
| `route_clip_sites` | nothing: the supports found would read as all the run wants; the waiting `route_clip_sites` is refused saying so, and Find clip sites shows none | `route_report and route_clip_sites off the frame answer what they answer in place, and a cancelled one answers nothing` |
| `clip_route` | nothing: the clips are placed only once every site is found; the waiting `clip_route` is refused saying so, and Place clips leaves the sites as they were | `clip_route finds its sites off the frame and places them as its handler does` |
| `route_edit` | nothing: the edit is made only when its routes and openings are solved; the waiting call is refused saying so, and a Routes panel or Opening tool edit is not made | `a route edit is solved off the frame and lands as it is made in place` |
| `route_problem` | nothing: no folder is written, no run answered; the waiting `export_route_problem` or `solve_route_problem` is refused saying so | `route_problem_smoke.py::main` |
| `route_propose` | nothing: a path judged on some of its tries is not the best of them; the waiting `propose_route` is refused saying so | `route_propose_smoke.py::main` |

## A landing that was overtaken

A job that writes when it lands worked on the documents as they stood when
it started, and nothing holds them still while it runs: another client,
the GUI or an undo may edit them, and another tab may come to the front.
So such a job takes a stamp when it starts (`ui::ProjectStamp`: the tab in
front, and every part's and assembly's identity and version) and again
when it lands; a stamp that moved refuses the write, changing nothing,
with an answer that says so -- the rule route edits follow
([route edits off the frame](../assemblies/routing.md#route-edits-off-the-frame)).
An identity, never an address: an assembly closed and another opened can
land at the same address.

| kind | when overtaken |
|---|---|
| `mate_range` | `apply` is refused, writing nothing; without it the answer carries `overtaken` (the range is for the assembly as it was asked). In the Edit Mate window the range found -- and its Set as limits -- is shown only while the stamp holds and only for its own assembly (by identity: a mate id is the assembly's own), and dropped once it moves (`ui::ShownMateRange`) |
| `motion_clearance` | the Motion window's list is shown only for its own assembly and while each study's run is the one it measured over (`ui::ShownMotionClearance`), and dropped once a study is re-run or goes stale; the RPC answers what it measured |
| `join` | `add_mate {joint}` with sets is refused, joining nothing: its plan names leaves by their place in the flattening it was planned on, and lands on whichever assembly is in front |
| `align` | `align_import` best fit is refused, changing nothing, when its part was edited at all (the import, the body it lays onto) or its tab left: it fits the triangles gathered when it was asked |
| `optimize` | with `apply`, the best point is kept unapplied, `not_applied` saying the project changed |
| `deviation` | `set_scan_deviation`'s map is not shown on a part edited meanwhile, or another part (by identity) |
| `import` | not refused: it reads only its file, and lands. Its reply counts what it added from the part as it stood just before it landed (`ImportJob::beforeLanding`), and an assembly's from the tabs it made, so an edit meanwhile is not reported as the import's |
| `route_clip_sites` (the panel's) | the sites found are dropped, not drawn or placed, once `ui::RouteWorldStamp` moves -- a part's edit too, not only the assembly's |

## Cancel, quit and close

Cancel is a request. A job whose inner work has no interruption points
(libarea's adaptive clearing, the drop cutter, OCC sectioning, the linear
solver) cannot stop mid-pass: cancelling abandons whatever is queued and lets
the pass in flight finish, and a finished pass's result is kept because it was
paid for. The registry entry joins its thread on destruction, so closing the
app or a tab mid-pass blocks for the remainder of one pass, not the whole
operation. Closing the window, File > New and the opens ask first when there
is unsaved work, whatever is running
([the prompt](../versioning/README.md#the-unsaved-changes-prompt)); the import
and open modals give way to it and come back after a Cancel. A `SIGTERM` to
`--headless` does not wait on a job
past a few seconds ([stopping](../architecture.md#stopping)).

## CAM: toolpath passes

Three kinds of expensive CAM computation run on the registry, each a keyed
computation whose result a later regenerate reads out of a cache:

| queue | unit | key |
|---|---|---|
| outline (`camOutlineQueue`) | one `ProjectedOutlines` projection (a profile's OCC sections of every body at each pass depth) | `OutlineKey` (`core/cam/CamPicks.h`): `bodiesKey`, how the setup frames the part (`FramingKey`), the top, the pass heights and the deflection |
| adaptive | one Z level of one adaptive-clearing operation (libarea) | `AdaptiveKey` (`core/cam/CamAdaptive.h`) over the seven setup/op/tool scalars `AdaptiveClear` reads, plus the loops |
| surface | one whole 3-axis or rotary surfacing operation | `SurfaceKey` (`core/cam/CamSurface.h`): `bodiesKey` and `FramingKey` plus the fields the surfacing strategies read, the stock its entries come down to, and whether a rest pass's finish is cut before it (`FinishedBefore`) |

**Content keys, not versions.** A result is keyed by a hash of exactly its
inputs, so it has no tab, no operation index and no document version:

- a result for parameters the user has since changed is a cache entry nobody
  reads, and the regenerate after it lands sees the new parameters, misses and
  queues them — a drag costs one pass per distinct value that survived to a
  frame;
- a pass that lands after a tab switch regenerates whichever job tab is
  active from its own document;
- undo and re-open are cache hits.

The core cannot fingerprint geometry cheaply, so the caller supplies
`GenerateContext::bodiesKey`, which the UI fills from `JobPassesKey` (the
job, its sources, the fixturing and every placement). That
fingerprint is one per job, while an operation cut at several indices, or a
second setup, frames the same bodies differently, so the outline and surface
keys also hash `FramingKey` (the fixture frame, the index and every
placement of the setup the pass is cut in,
[rotary.md](../cam/rotary.md#one-operation-at-several-indices)).

**Which setup the tab shows is not an input.** `JobRenderVersion`, which the
renderer resyncs on, is `JobPassesKey` plus the shown setup; the pass keys
leave it out. With it in, a parked `cam_toolpath` queued its passes the
moment it selected the job, while the tab showed no setup, and the tab then
showed one: every pass was owed again under a second key and cut twice. The
chess knights' `cam_toolpath` took 286 s for 131 s of passes (`a pass is
keyed on the job, not on which setup the tab shows`).

**The keys must cover every field the pass reads.** A field read but not
hashed is a stale result nobody can see, so `test_conventions.cpp` has "the
adaptive key covers every field the pass reads" and "the surface key covers
every field the pass reads", each scanning the generator's reads against its
key function. `OutlineKey` needs no such gate: `ProjectedOutlines` is a pure
function of exactly what it hashes.

**Shape in code.**

- `cam::GenerateContext` (`core/cam/CamToolpath.h`) tells a generate how to
  treat the expensive steps: look them up in the caches, and with `defer`
  set, append misses to `pending` / `pendingSurface` / `pendingOutline` and
  return the toolpath marked `Toolpath::pending`. Every depth pass of an
  operation is queued at once, top first, and nothing after the queueing runs
  on a partial result.
- `cam::AdaptiveCache` is bounded (256 entries, two million moves, oldest
  out).
- `src/ui/CamJobs.{h,cpp}` is the worker glue: `QueueAdaptivePasses`,
  `QueueSurfacePasses`, `QueueOutlinePasses` (each deduplicates against the
  cache, the queue and the pass in flight), `CamToolpathsPendingWhy`,
  `SettleCamToolpaths`, `GenerateCamToolpathsNow`, `CancelCamPasses`,
  `CamPassProgressOf`. Each queue has its own in-flight slot and starts its
  own `cam` job, drained outline first (every profile waits on its own
  outline), then adaptive, then surfacing (seconds before minutes, so the
  backplot grows steadily). A `finish` caches the result and regenerates
  whichever job tab is active.
- The worker's inputs are its own: a deferred outline request deep-copies the
  bodies (`BRepBuilderAPI_Copy`) on the main thread when it is made, and
  surfacing samples the model through `GenerateMeshDetached`, because a
  triangulation is written onto a shared `TShape` and the frame may mesh the
  same shapes while a worker reads them.

**A pending toolpath is not the job yet.** The unit of "pending" is the
toolpath: an edit to one operation can regenerate every toolpath (tool order
sorts across them), and a posted file is right only once all of them have
landed. The backplot keeps showing the
previous moves of a pending toolpath rather than blanking (an empty backplot
reads as "this operation produces nothing"). Post, verify, simulate and Save
G-code all ask `CamToolpathsPendingWhy` first and refuse in words.
`RunCamVerification` on a pending list records "Not verified yet" and sets
`camVerifyWhenSettled`, and the last pass's `finish` runs it. Verification
itself is a `cam-verify` job. It reads the job's other setups from the same
caches (`CamToolpathsQueued`) and never cuts them on the frame: a setup whose
passes are still queued is named as not yet compared, and the verification
runs again when they land
([simulation.md](../cam/simulation.md#leftover-another-setup-removes)).

**RPC semantics: synchronous, off the frame.** `cam_toolpath`, `cam_post`,
`cam_verify`, `cam_simulate` and `export_setup_sheet` answer with complete toolpaths, but the
server parks them while the passes they read cut on the worker (and
`cam_verify`'s simulation on a `cam-verify` job), answering when those land
([cam/README.md](../cam/README.md#requests-that-wait)). The handlers
themselves still generate through `GenerateCamToolpathsNow` (join the pass in
flight, then the cache, then compute the rest inline), which is what a
`batch` and the parked request's fallback run. `cam_toolpath
{async: true}` answers at once with `{pending, queued_passes, job}`,
where `queued_passes` counts all three queues, for a client that would rather
poll `background_jobs`. Mutating RPCs (`set_cam_op`, `set_job_placement`, …)
defer as the panel does, so an agent editing a job on a windowed instance does
not freeze it.

**The GUI suite generates inline.** `ResetAppForTest` sets
`camDeferPasses = false`, because many tests read `camToolpaths` right after a
pick; `cam/adaptive_clears_off_the_frame`, `cam/surfacing_runs_off_the_frame`
and `cam/a_profile_is_cut_off_the_frame` turn it back on and assert the
generate returns at once and no frame is held while the passes run. Headless
twins in `tests/test_actions.cpp` and `tests/test_cam.cpp` pump the registry
as the `--headless` loop does and check landing, cache hits, keep-previous, settle
and cancel against a synchronous generate.

Not deferred: Pocket's and Face's per-pass `SectionLoops` and the section
loops adaptive takes before queueing — one section per pass each; the outline
cache is the natural home if one ever holds a frame.

### Passes kept on disk

A surfacing pass is also kept on DISK, under `$XDG_CACHE_HOME/designer/cam/`
(`cam::SurfaceStore`, `core/cam/CamSurfaceStore.h`), so a restart or a
rerun of an unchanged job reads it instead of cutting it again: the knights
blank's three turning passes, a minute cold, come back in half a second.
The in-memory cache stays in front; whoever would cut a pass it misses --
the worker, or the inline path -- reads the store first
(`SurfacePassStored`), and writes what it cuts.

- **Keyed on the geometry itself.** The store's key is `SurfaceKey` with
  `BodiesContentKey` for the geometry: the bodies' exact B-rep (no
  triangulation) and the names a pick resolves through. The session's
  `bodiesKey` is made of version counters, which say "unchanged since" inside
  one run and nothing across two.
- **Salted by the build.** The key covers a pass's inputs, not the code that
  cut it, so every file also carries a hash of the executable that wrote it,
  and another build's file is a miss. The hash is taken on first use, not
  at startup.
- **Bounded, least recently read out.** 2 GiB (a turning is ~50 MB); a read
  touches its file, and after a write the oldest untouched ones go. Writes
  land whole (a temporary, then a rename); a torn or foreign file is a miss
  and is removed.
- **Opened by the app, not by the core.** `ui::OpenCamSurfaceStore` at
  startup, windowed and headless alike -- not under the GUI suite,
  which runs on defaults. A headless instance does not isolate
  `XDG_CACHE_HOME`, so a test that reaches the store builds its own on a
  scratch directory (`tests/test_cam_surface_store.cpp`).

## FEM: meshing and solving

A solve's payload records the **part slot id** it was started from, and its
`finish` resolves that slot (`PartDocById`), so a solve started on one part
lands in that part whichever tab is active — or is dropped with a warning if
the tab was closed. `state.topoJob` / `studyJob` are `shared_ptr` payloads the
panel reads while the job runs; the registry owns the thread
(`src/ui/TopoJob.h`, `src/ui/SimulationActions.cpp`).

Meshing runs on the worker too. `PlanStudy` (expressions, refs, materials and
a **deep copy** of each shape) runs on the main thread, and `MeshPlannedStudy`
(mesh, fixed nodes, tractions — plain data) on the worker; `MeshStudy` splits
the same way into `PlanStudyMesh` + `MeshPlanned`. The copy is required:
Netgen attaches triangulation to the faces it meshes, which on the document's
own shape would be a write under the renderer's reads. `tests/test_fem.cpp`
holds both pairs to their inline originals (same nodes, tets, supports and
tractions, and a shape that is not the document's).

- `study` (static/modal) is cancellable at its boundaries: after the
  meshing, and within a few iterations of an iterative solve; a direct
  factorization has no interruption points, so a cancel during one lands
  when it ends. The answer is dropped either way.
- `topo` is cancellable and keeps its best iterate; `cancel_study` cancels
  it.
- `check` (`check_topology`) solves the shape's and the solid's static
  studies one after the other, each planned on the main thread; a cancel
  lands between them, inside an iterative solve or when a factorization
  ends, and keeps what was
  solved whole ([the topopt page](../topopt/README.md#a-static-study-of-the-optimised-shape)).
- `mesh_study {async: true}` is a `mesh` job (a cancel drops its report); `study_status` answers
  `{running, meshing: true}` until it lands and then carries
  `mesh: {bodies, findings, seconds, stale, error?}`. Its worker makes each
  mesh's report beside it, and the finish keeps mesh and report for the
  viewport ([the mesh you look at](../simulation/README.md#the-mesh-you-look-at));
  the simulation toolbar's **Mesh** (`###tb_sim_mesh`) starts the same job. The
  synchronous form remains, and is the one an assembly study takes.

`PrepareTopology` still meshes on the main thread.

## Import

Every import that is not a sketch's is one `import` job
(`ui::StartImport(state, ImportRequest)`, `src/ui/ImportJob.{h,cpp}`):
File › Import of any STEP, IGES, STL, OBJ, PLY, glTF or BREP, the `import_step` RPC,
and `--file` at startup in all three modes. An `ImportRequest` carries the
path, the unit, `keep_origin`, the up axis and turn, the mode (`Auto`: a STEP
that places parts more than once is an assembly, a part of several bodies
placed once is not (`ImportedModel::Placements`); `Feature`; `Assembly`, which is
`as_assembly`), `allowLargeMesh` and an owner (0 for every import: the import is the
document's, so a client that disconnects -- a timeout, an exit -- does not
cancel it; it lands whole, and only the reply is dropped, which is what
the client's timeout told it: "do not send it again"). Everything that can refuse is checked before the job
exists: another import running, no part, the feature limit, a mesh past the
[triangle limit](../interchange/README.md#what-a-mesh-costs).

The worker reads (`ImportFeature::ReadModel`, the read the feature's own
regeneration does) and, for a feature, measures each product's volume; for an
assembly it plans and writes the sidecars. Its `finish` is first called once
after the join to read the verdict (a feature import, a failure, a cancel, or
"materialize"), then once per poll, materializing a slice of parts per frame
and returning `false` until the last. A feature lands in the part tab the
import was started from, seeded with what the worker read (an edit there
meanwhile is not the import's: the reply reads the part as it stood just
before it landed), so the main
thread's share is the placement, the box and the names: 1.2 s of a
61 s import of 100k triangles. When the materialize starts it turns
`cancellable` off, which the modal and `background_jobs` both show. The
finish records how it ended (`ImportJob::outcome`: landed, failed, cancelled)
for whoever waits on it. The modal ("Importing", `###import_modal`) stays up
across the part → assembly tab switch
(`assembly/a_step_import_runs_in_background`); a cancelled import takes it
down at once, because the step a mesh read spends most of its time in (the
sewing's quilt) cannot be interrupted, and its result is dropped whenever it
ends. A mesh says its triangles and what it may take in the label and the
status line; past the limit, File › Import asks first (`AppState::importAsk`,
`###import_ask`).

`import_step` waits off the frame, as the other long RPCs do
(`remote::ParkImportRequest`, [requests that
wait](../architecture.md#requests-that-wait)): the handler runs once with a
slot set, checks every parameter, starts the job and leaves it in the slot;
the call answers when the finish has run, with the reply it always gave, and
answers a cancel the moment one is asked. `--file` starts the job before the
loop, so a client that connects meanwhile sees it in `background_jobs` and
can cancel it; a `--file` project still opens as before. GUI
`import/a_mesh_import_runs_in_background`, `import/a_large_mesh_asks_first`;
`tests/import_job_smoke.py`.

## Body measures

Three numbers are asked of every body of a part, each memoized on its shape:
its exact box and its volume (the [digest](../scripting/rpc.md#what-a-response-carries)
every mutating call answers with, get_state's boxes) and its input digest
(what a save writes beside it, [baked
geometry](../versioning/README.md)). Each costs a fraction of a second at
most, so they are taken where they are asked. A part imported from a whole
car has 4096 bodies, and asking for all of them at once held the frame:
`open_project`'s digest 41 s, the import's camera fit 4 s, the first save
12 s.

So a caller about to ask for many at once (`ui::kBodyMeasuresMinBodies`, 64,
missing) starts a `body-measures` job (`ui::StartBodyMeasures`,
`src/ui/BodyMeasures.{h,cpp}`): each body missing a measure is deep-copied
(`CADShape::DetachedUnlocated`, so the frame may mesh the document's shape
meanwhile) and measured on half the cores; the landing files each answer in
its memo under the document's shape (`RememberTightBox`,
`RememberOwnIntegral`, `inputhash::RememberShapeDigest`), on the main
thread. A deep copy is the same geometry, so the numbers are the same bits
the frame computes (`[measure]` in `tests/test_actions.cpp`). Its callers:

- a call whose digest would measure many (`remote::DeferDigest`): it answers
  parked when the job lands, the digest read from the memos;
- an import that lands a big part: framed as an open frames
  (`ui::FitCameraOnOpen`), and its volumes, boxes and digests measured, so
  the answer, the first look and the first save read them;
- `save_project`, which waits for the job, or starts one for the digests a
  part lacks, then saves as before: on the car part 3.1 s and no frame held,
  where it held it 12 s.

A windowed open of a big part frames it off the frame too, as a big
assembly's does (`fit-warm`, below). `tests/body_measures_smoke.py`.

## Opening a project

`OpenProject` (`src/ui/ProjectActions.{h,cpp}`) is two steps:

- `ReadProject(path, progress) -> LoadedProject` is pure: it parses
  `project.json` and loads every document, the catalogs, sections and
  parameters into a plain struct, touching no `AppState`. Parts are
  independent documents and load in parallel (`parallel::For`), except
  their blends, which the kernel cannot build two at a time
  ([one blend at a time](../modeling/README.md#one-blend-at-a-time)). The project
  variables are evaluated first and handed to every part's load
  (`DocumentIO::ProjectScope`), so a part that uses one regenerates right the
  first time and keeps its baked geometry; loaded without them it failed,
  refused its bake, and rebuilt on every open. The read then clears that
  pointer: the scope is its own, and the adopt points the part at the
  project's.
- `AdoptProject(state, LoadedProject&&)` swaps the slots in, activates,
  syncs the project scope, solves an assembly and frames — on the main
  thread. Framing bounds every visible body by its tight box, warmed on
  every core first ([opening a big
  assembly](../assemblies/README.md#opening-a-big-assembly)): a fraction of
  a second for the 2009 placements of the Formula Student car, where one
  body at a time it was 3-7 s. Framing a job tab also builds the bodies it
  cuts (a configured part is a regeneration), which its first frame would
  otherwise do: 2 s for the chess set's undersides job, sixteen
  configurations of one piece.

`OpenProject` is their composition and stays synchronous for restore,
merge, branch switch and sync. The opens a person starts — File > Open
Project, File > Open File, Open Recent, recovering unsaved work, and the
recovery prompt's "Open saved file" — call `StartOpenProject`
(`src/ui/OpenJob.{h,cpp}`), which runs `ReadProject` as an `open` job under
a modal: parts done over parts to load, the names of the parts being built,
and why they are being rebuilt. Cancel discards the half-read project and
leaves the open one untouched, since nothing in `AppState` changes until the
adopt. `StartOpenProject` waits up to 300 ms
(`OpenJobOptions::quietWaitMs`) before showing the modal, so a baked open
never flashes it. The modal blocks input while it is up.

**The RPC opens the same way.** `open_project` parks (`OpenWait`,
`src/remote/RemoteProject.cpp`) and starts the `open` job itself, after any
open or import already running, with no quiet wait and its failure kept for
the caller rather than the modal (`OpenJobOptions::forCaller`); it answers
once the job's finish has adopted the project and the part in front has
built any heavy feature its read stopped at, with what the synchronous
open answered (that wait was `BuildWait`'s; the other parts' builds go on
after the answer, listed in `building_features`). Cancelled (`cancel_background_job {kind: "open"}`, or the
modal), it is refused and the open project is as it was. While an open
runs, a call from another connection that waits for builds waits for it too
(`BuildGate`, [below](#calls-while-features-build)): queued behind the
synchronous open, it answered the opened project, and it still does. On
the FS car (`scratch/fs_ev/car.lob`, 534 parts) the RPC's open held the main
thread for the whole read: 4.5 s with its baked geometry, 34 s with every
part's `geometry/` removed.

**The adopt is made cheap by the read.** What the adopt and the open's first
solve asked of every part, the read now takes on its worker, which owns the
documents until the adopt: each body's conservative box (`route::Leaves`
bounds every body near a route), a panel's bodies before its Opening feature
(rebuilt from the history of a part opened baked: 3.9 s of the car's adopt),
every mate's and rider's connector frame and each mirrored part's opposite
hand (`WarmMateFrames`: memos kept by the face's shape and on the part), the
folder's disk stamp (`LoadedProject::diskStamp`, walked twice on the frame
before), and each document's content hash for the saved stamp
(`LoadedProject::readContent`, kept while the document's stamp has not
moved). The adopt syncs the project scope without regenerating the parts
again (`ui::SyncProjectScopeAfterRead`): only a part that reads a variable
that evaluates differently from what the read used regenerates, where every
part regenerated once more (all hits, 0.1-0.18 s on the car). An opening whose solve writes nothing leaves
its gaps to be measured when asked
([openings](../assemblies/routing.md#the-opening-feature)). On the car the
open's longest hold is now the adopt and its stamps, 0.16-0.25 s on a busy
machine with its baked geometry and 0.16-0.2 s without (a second connection
pinging every 20 ms; the landings of its heavy features after it, below).
`heavy_feature_smoke.py::open_off_the_frame` holds a 2.4 s read under a
frame's budget, and checks the cancel and the waiting read.

When parts were rebuilt because their saved geometry was refused (an older
geometry format, a stale hash, none on disk), a menu-bar item
`Geometry rebuilt` says how many and why (`DocumentIO::InspectGeometry` reads
only the blob's index), and saving re-bakes. `open_project` answers
`rebuilt_parts` and `rebuild_reason`. A blob that is there but damaged
(unreadable, a link out of the project, not matching its `content_hash`)
also rebuilds, and is reported as a derived drop
([a lossy load](../versioning/README.md#a-lossy-load)).

**The parallel read is safe because three process-wide states were made so:**
OpenCASCADE's STEP/XCAF exchange shares one unlocked application and lazily
filled tables, so every STEP read or write and every XCAF document holds
`DataExchangeMutex()` (`cad/XcafDocument.h`); the sketch-id generator is
`thread_local`; and PlaneGCS's `Eigen::setNbThreads(1)` runs once per process
rather than from every solver's constructor. `tests/test_open_project.cpp`
reads every golden document that loads on its own plus eight STEP-import parts
on one thread and on all of them, and requires the same bodies bit for bit,
the same element names and the same feature errors (the chain hash only where
it is reproducible: a sketch that projects external geometry mints fresh
entity ids on every rebuild). GUI: `file/a_slow_open_shows_progress_and_cancels`
(slowed by `OpenJobOptions::delayEachMs`, tests only).

Once adopted, a project with job tabs starts a `job-warm` job
(`ui::StartJobBoundsWarm`): the exact boxes of every other job tab's framed
parts, on deep copies (`CADShape::DetachedUnlocated`) the frame never meshes,
handed to the shape memo in its `finish`, so the first visit to a job tab
reads them instead of stalling (docs/cam/gui.md#job-tab-frame-cost). On the
chess set: 10 bodies, 17 ms on the frame to prepare, 4 s on the worker, and a
first visit to a turning job down from 0.6-0.9 s to under a millisecond.
An open a person starts leaves the routes whose saved runs are stale to a
`route` job ([solving off the frame](../assemblies/routing.md#solving-off-the-frame)),
the saved runs drawn until it lands.
A windowed open of a big assembly, or of a part of many bodies, starts a
`fit-warm` job the same way (`ui::FitCameraOnOpen`): the exact boxes of its
bodies, framed again on them when it lands
([assemblies](../assemblies/README.md#opening-a-big-assembly)).

## Importing from a project

`import_assembly`, `import_parts` and File > Import Assembly from Project...
read another project as an `import_project` job (`src/ui/ProjectImportJob.{h,cpp}`),
the two steps an open has:

- `ReadProjectImport(request, target, progress)` is pure. `target`
  (`TakeImportTarget`, taken on the main thread) is what the open project
  holds: its tabs, folders, variables, tables, route types and the next id.
  The read loads the documents side by side, wave by wave as the references
  of one name the next, chooses names and ids, renames, evaluates and checks,
  and warms what the first solve and the first frame would ask
  (`src/ui/ProjectRead.h`, shared with the open).
- `LandProjectImport(state, read)` moves the documents in, on the main thread.
  It takes the target again and refuses when it has changed, since a name or
  id chosen may no longer be free.

The RPCs park on it (`ProjectImportWait`); a person's import shows the bar in
the window it was started from. Cancel drops the read.

A windowed app autosaves hundreds of new documents after a big import. Its
loop writes them 30 ms a frame (`AutosaveProject`'s `slice`).

## Drawings: projection off the frame

A drawing view's hidden-line removal is a `drawing` job, one job per view,
the next started from the last one's `finish` so views land one at a time
([drawings](../drawings/README.md#projection-off-the-frame)). The main
thread gathers each view's bodies and hands the worker deep copies
(`CADShape::DetachedUnlocated`, memoized per shape so the projection cache
keeps hitting); the worker hashes the inputs, installs a projection saved
with the drawing when the hash matches, else cuts and projects; the
`finish` assembles the view on its tab (by slot id, so a run that lands
after a tab switch writes the stashed tab). The run takes the projection
and cut caches for its life and gives them back when it ends. Cancel keeps
the views that landed. On the pan/tilt head's sheet, switching to the tab
held the frame for 43.7 s (23 s headless, the reopen another 23 s); on a
headless instance the switch now answers in 40 ms, the main thread is
never held more than 37 ms while the three views project for 23 s on the
worker, and a reopen installs the saved projections with no HLR, landed
0.5 s after the open. `UpdateDrawingRendersNow` is the waiting form,
for an RPC in a `batch` or on `--headless`; elsewhere the drawing RPCs are
parked until the job lands
([requests that wait](../drawings/README.md#requests-that-wait)).

## Motion studies

A motion study's sampled solve and exact clash sweep is a cancellable `motion`
job: the solves come first and report the first tenth of the fraction, the
checks of every sample in one batch the rest; cancelling keeps the leading
samples whose every check landed, and the result says so. Its bar is in the Motion tool window rather than a
modal, because you keep looking at the model while it runs.

A job makes the work asynchronous; the setup that hands the worker pure data
is main-thread by construction. `StartMotionRun` snapshots every document
under the assembly before the worker exists, so the cost of copying a
Document is paid on the frame. Its bodies' shapes are deep copies, kept for
the next run
([assemblies](../assemblies/README.md#background-motion-copies-share-no-shape)):
a document copy alone would hand the worker the tab's own TShapes, which
the frame goes on meshing and cutting.

## Contact reports

`contact_report {async: true}` is a cancellable `contact` job, one at a
time ([inspect](../inspect/README.md#clashes-contact-and-floating-parts)).
The handler gathers on the main thread (the bodies placed in world space,
their boxes, the mates) and hands the worker DEEP COPIES
(`CADShape::DetachedUnlocated`), since the frame may mesh the document's
shapes while the worker reads them. The worker runs the same sweep the
synchronous call does, writes the share of pairs checked to `fraction`, and
stops dispatching pairs on a cancel; its `finish` keeps the report in
`AppState::contactReports` (the last eight) for `contact_status {job}`, and
a cancelled run keeps none. It is owned by the RPC connection that started it
unless `outlive_client: true`.

## Interference of a named pair

An exact `interference {a, b}` is a REQUEST THAT WAITS
([architecture](../architecture.md#requests-that-wait)), not a job the
caller polls: `remote::ParkInspectionRequest` runs the handler on the main
thread with a slot set, the handler resolves the two sides and deep-copies
their bodies (`ContactBody`, as a contact report does), and the boolean and
the distance run on an `interference` job; the call answers when it lands.
One boolean has nothing to stop between, so it is not cancellable. Not
parked: the sweep (no pair; bounded by `deadline_s`), a list of `pairs`
(answered on the frame, its pairs on the sweep's workers: ask many exact
ones only after mesh mode), mesh mode, a call
inside `batch` or carrying `expect_revision`, and a call whose keys the
handler did not all read, which the server refuses before any job starts
([inspect](../inspect/README.md#threads)).

## Containment

`check_containment` is a REQUEST THAT WAITS on a cancellable `containment`
job, parked as `check_insertion` is (`ParkInsertionRequest`): the handler
resolves both sides and deep-copies their bodies on the main thread, and
`Measure::Containment` runs on the copies, the cuts the first tenth of
`fraction` and the distance samples the rest
([inspect](../inspect/README.md#containment)). A `batch` runs it in place.

## The attachment check

`check_attachment` and the BOM window's Check attachment are an
`attachment` job, one per ask
([joints and attachment](../assemblies/README.md#joints-and-attachment)).
The main thread resolves the references (a refused check starts no job),
flattens the assembly and hands the worker `attach::Prepare`'s input:
each body's deep copy (`CADShape::DetachedUnlocated`), its collision mesh
built from the document's own triangulation, its faces and boxes, the
joints' faces resolved through the element maps. The worker runs
`attach::Run` on that alone, its pieces of work (a screw, a seat against a
leaf, a joint, a mate) on `parallel::For`, and writes the share done to
`fraction`; the `finish` records the panel's marks for the version that
was prepared. A synchronous call parks on it
([requests that wait](../architecture.md#requests-that-wait)); a `batch`
runs it in place. The copies and every answer are kept in one cache
between checks, keyed on the body and its placement, so a check after an
edit copies and measures only what the edit moved. An `attached`
requirement runs the same graph on its measure's worker.

## Checking a model

[`check_model`](../inspect/README.md#checking-a-whole-model) is a
`check_model` job (`src/remote/RemoteCheckModel.cpp`). It has no thread of
its own: `finish` steps it once a frame, as the requirements check is
stepped.

1. The studies `run` names are run first, each by its own job, owned by the
   caller; cancelling the check cancels the one that is running.
2. An assembly of the tree the session has not solved as it stands is solved
   on a copy, one a task. The documents are then read in tasks, one part or
   one requirement each, until the frame's 15 ms are spent. No pointer into a
   document is kept from one frame to the next: a task looks its document up
   again, and a `ProjectStamp` that moved starts the reading over.
3. The geometry checks run on one worker over deep copies
   (`CADShape::DetachedUnlocated`, one per distinct shape however often it
   is placed), each check catching its own failure. The copies' collision
   meshes are dropped at the end (`collide::Forget`).

A model edited while the worker runs is answered with `changed`: the findings
are of the model as it was read. One task can hold a frame longer than its
slice, because it is not divided: the solve of one assembly, the literal
check or the mass of one very large part, and preparing the attachment check
of a very large assembly. One over 0.25 s is in the log
(`check_model: '...' held the frame`).

## Nearest approach over a motion

`motion_clearance` and the Motion window's Nearest approach are a
`motion_clearance` job, one per ask
([nearest approach](../assemblies/README.md#nearest-approach-over-a-motion)).
The call's studies and chains are checked on the frame (a refused call
starts no job). The job has no registry thread at first: its `finish` is
called every tick and brings each study up to date in turn -- one current
is skipped, one already running elsewhere is waited for, the rest started
as a `motion` job each (the label says which, and half the bar is theirs)
-- then gathers the leaves on the main thread (`motion::PrepareNearest`,
its bodies copied) and starts a worker of its own on `motion::Nearest`,
whose fraction is the other half. A synchronous call parks on it; a
`batch` runs it in place.

## A design sweep

`design_sweep` ([requirements](../requirements/README.md#design-sweep)) is
a cancellable `design_sweep` job, one at a time. The main thread checks the
request and writes each part the sweep rebuilds to its saved form in a
temporary directory, with a copy of the project variables and tables; the
sweep runs on a thread of the run's own (`SweepRun`), which reads them back
on up to `parallel::Workers()` workers (`cad::BooleanWorkers` of them:
half the machine on a kernel that queues booleans on one lock,
[performance](../performance/README.md#the-kernels-error-handler-lock)),
as an open reads a project, so it
shares no shape with the document. Like the requirements check, the job has
no registry thread: its `finish` is called every frame, carries the run's
progress (`label` "cam_d = 27.5 (7 of 15)", `fraction`) to the registry,
hands a cancel on to the workers (read between points, and by a study
solve under way: [studies at every
point](../requirements/README.md#studies-at-every-point), whose label adds
"solving '<study>'"), and once the run
has ended joins it and keeps its answer (the last eight, for
`design_sweep_result`). A cancelled sweep keeps the points it measured. It
is owned by the RPC connection that started it unless `outlive_client`; a
synchronous call parks on it.

## Heavy features

Regeneration runs on the main thread on every path, and stays there (below).
Only a feature that may cost seconds builds as a `feature` job -- and,
in that job, everything after it in its part: Delete Face
of many faces today (`BRepAlgoAPI_Defeaturing` on one thread: the Voron fan
grill's 916 faces, 14 s), a [Cradle](../modeling/README.md#cradle) (a
distance field and a level set over millions of cells, seconds to a minute),
and a Fillet or Chamfer whose edges meet free-form faces (a wrench outline
drawn with splines: eleven edges, 2 s a build, and a size that does not fit
is searched with several).

**Which.** A feature declares that it may (`Feature::MayBuildOffFrame`) and
estimates its own cost on the bodies it would act on (`BuildCostS`); it
goes to a job when the estimate reaches `heavy::kOffFrameS`, 0.25 s.
Delete Face estimates 15 ms a face, the grill's measured rate, so a hole's
bore and floor build inline and the grill's four holes do not; a Cradle
estimates from its grid's cells and the triangles it handles
([what a cradle costs](../modeling/README.md#what-a-cradle-costs)), and
reports its progress through `heavy::ReportFraction`; a blend estimates
0.2 s an edge that has a free-form face along it or at either end (where
the builder intersects numerically) and 0.01 s any other, so a box's edges
build inline (`[fillet][heavy]`). No list of
feature types exists.

**How.** Only a part the app holds builds off the frame
(`Document::SetBuildsOffFrame`, set on every part by the poll and before
each RPC; `Document::BuildOffFrameScope` for the parts an open or a restore
loads). Its regeneration, reaching a heavy feature that misses its regen
cache, first asks the process-wide store of finished builds
(`heavy::Find`, `core/HeavyBuild.h`), keyed by the feature's chain hash --
everything up to and including it, so a content key across documents. A
hit is installed like a regen-cache hit. A miss STOPS the regeneration:
the feature is `building`, everything after it `waiting`, the bodies are
those before it, the tip hash is withheld (nothing bakes it or hands it to
a copy), and `Document::PendingBuild` holds a request: where it stopped and
the bodies the feature reads. Any other document -- a copy, a trial, a
test, a sweep's worker -- builds it inline as before, and files what it
built in the store.

`ui::PollFeatureBuilds` (`src/ui/FeatureBuildJob.h`, part of
`PollBackgroundJobs`) starts one `feature` job per part with a request. The
RPC pump also runs it between any two calls it answers in one tick, so a
build a call left waiting -- an open's, on a part other than the active
one -- is listed by `background_jobs` however soon the next call comes.

**The job builds the rest of the part.** On the main thread
(`Document::SnapshotRest`) the job gets the part from the requested
feature to its end as a document of its own, `rest`, not evaluated: the
features cloned, the project's variables copied, its regen cache seeded as
a baked open seeds one -- every feature before the requested one a
placeholder its clone already holds, the one before it carrying the
bodies the feature reads. Those bodies are deep copies, and so is every
B-rep the tail's features and the features they name hold
(`Feature::DetachDerivedShapes`: a cut's tool, a curve's edge, a decode
cache; `[convention]` fails a feature header that declares a `CADShape`
member without it), since OpenCASCADE writes to a builder's arguments and
the frame meshes the part's shapes ([threading](../architecture.md#threading)).
The worker (`heavy::Run`) regenerates `rest` with the real regeneration:
hits up to the requested feature, then every feature from it executes,
element naming, body keys, errors after an earlier failure and all. A
second heavy feature downstream builds in the same job (`rest` does not
build off the frame). The regeneration checks the cancel before each
feature it executes (`heavy::AtFeature`), and the direct-edit builders at
every progress point (`heavy::Cancelled`); the job's fraction moves
feature by feature, a heavy feature's own progress inside its share. A
heavy evaluation it builds is filed for the store (`heavy::Put` inside a
job collects into `Request::filed`).

**A landing only installs.** The `finish` hands the job's heavy
evaluations to the store and, when the part still asks for that build,
lands it (`Document::LandBuild`): every cached body of `rest` that is an
input it left untouched gets the part's own shape back (the renderers do
not tessellate copies), the part adopts `rest`'s evaluations
(`AdoptEvaluations`) and regenerates under a `Document::LandingScope`,
which is all hits: `executed` is 0. A feature that misses there and that
the job did not build -- an edit made while it built changed it -- is not
executed but asked for, as a heavy feature is: it is `building`, what
follows it `waiting`, and the poll starts the next job from it, a
continuation that answers the edit the first build answered (for the
cancel, below). Whenever the part's kept request asks for that feature
again (another edit after it, the RPC pump's regeneration), the
regeneration stops there too rather than executing it on the frame, and
so does one that reaches a feature `build_feature` asked for
(`Document::RequestBuild`) or whose build was cancelled.

An edit's own regeneration of features no build precedes stays on the
main thread: an edit downstream of a built heavy feature executes what it
changed there, as before. A heavy direct edit's trial builds the feature
alone (`SnapshotRest(featureOnly)`), and the commit's regeneration
executes what follows it.

**An edit made while one builds** restarts it if it changes what the
feature builds from, and otherwise waits. The request is a content key: an
edit upstream of the feature, or to it, or an undo past it, moves its chain
hash, and the running build could only land as an entry nobody reads, so it
is cancelled as superseded (not a user cancel) and the new key builds. An
edit downstream leaves the key; the job runs on with the tail it took, and
its landing stops at the first feature the edit changed, which the next job
builds. What a superseded job finished of a heavy feature is kept in the
store, so a redo back to it is instant.

**Undo.** The edit is on the undo stack from the moment it is made; undo
order is the order of edits, whatever is building.

**The RPC.** A call that leaves its part with a feature building is parked
(`BuildWait`, `RemoteUiActions.cpp`) and answers when the build lands, its
`regen` and `digest` recomputed against the part as built: the regen-honesty
rule, off the frame, as `import_step` waits on its job. A heavy direct edit
is tried on a copy before it is committed, as a light one is, but off the
frame: `add_feature` or `modify_feature` of one whose build no store holds
parks on a `feature` job ("Trying ...", `ui::StartTrialBuild`, owned by the
caller's connection) that builds it on the copy and files the result in the
store, and the call is dispatched again when it lands. Its own error then
refuses it with nothing moved, the revision included; otherwise it commits
and the commit's regeneration takes the build from the store. Until then
the part does not have it. A dispatched-again call may park on another
trial, up to `remote::kTrialBuilds` (3): `fit: "reduce"` on a heavy Fillet
or Shell tries the size asked, and then the size its refusal named, a build
no store holds until it has run (`sdk_smoke`'s braced panel). A
batch commits and builds it as any heavy
feature, and a call whose own build fails is refused then, the batch
rolled back. A call that reads geometry while a part it may read
builds waits for it ([below](#calls-while-features-build)), so no answer
describes the bodies before the feature;
`get_state` answers at once, with each feature's `build` (`building`,
`waiting`, `cancelled`) and `regen.unbuilt`, which also makes `regen.ok`
false. `build_feature {feature_id}` asks for a cancelled one. An
assembly placing a part that builds is solved when the build lands, and a
call whose edit asked for that solve answers then
([assemblies follow their parts](../assemblies/README.md#assemblies-follow-their-parts)).

**Cancel** ([the rule](#the-cancel-rule)). A job is one build to the user
wherever it is in the part's tail, and a cancel keeps nothing of it: no
store entry, no adopted evaluation. The build belongs to an edit
when that edit's execution asked for it (`Command::CausedBuild`, the
request's serial; a batch's one step, a preview accepted while it builds,
a continuation of that edit's build).
Cancelling it while that edit is still the top of its part's undo stack
rolls the edit back and discards it (`CommandStack::RollbackSince`): the
features and the saved bytes as before, no undo step, and the call that
made it, parked, is refused saying so. The part reads unsaved afterwards,
as after any undo. Otherwise -- an open that rebuilt it, an undo, a build
asked for, an edit no longer last, a project variable's edit (which is on
no part's stack) -- the feature is left not built
(cancelled) and everything after it waiting, in the tree (dimmed, saying
why; right-click **Build**) and in `regen`. The mark is on the evaluation,
so an edit that changes its inputs builds it again. The doc side of a
cancel is applied by the poll, however the cancel was asked (the Model
panel's bar, the tree's **Cancel build**, `cancel_background_job {kind:
"feature"}`), so every path has the same outcome. A build outlives the RPC
client that made it: it is the document's.

**Saving** while one builds saves the recipe and no baked geometry for that
part (it has no tip yet, and `SaveGeometry` removes a stale blob). The save
notes the debt (`FeatureBuildTrack::bakeDir`, the part's `Version()` at the
save); the landing that leaves the part with nothing unbuilt writes the
blob the save would have (`SaveGeometry`, on the main thread as a save's
is), when nothing edited the part since -- an edit leaves it to the next
save. The project stamp skips `geometry/`
([changes made outside the app](../versioning/README.md#changes-made-outside-the-app)),
so the write trips no external-change guard, and the next open of that save
rebuilds nothing.

On the fan grill (`scratch/imported-edits`' steps on the Voron exhaust
grill STL, a 2937-face refined body), the `add_feature` of the 916-face
Delete Face answers in 15 s with the part as built, and the longest the main
thread was held meanwhile -- a second connection pinging every 20 ms -- was
26 ms. On the Formula Student car (`scratch/fs_ev/car.lob`, 534 parts,
every part's geometry removed), the open's rounds and fillets on aero parts
each stopped their part, and each landing executed the Booleans of large
aero bodies after it, with their geometry checks, on the frame: the
watchdog logged holds of 3.5, 3.8, 16.5, 28.5 and 13.8 s after the open
answered, and it settled 99 s after the call. With the tail in the job,
each of the eleven landings regenerated its part in 0-4 ms with nothing
executed (`Landed '...'` in the log), the longest hold from the open's
answer until the last build landed was 0.27 s -- the solve of the
assembly placing those parts, after the last landing -- and it settled in
69 s (`open/settled/fs_ev`,
[the workloads](../performance/README.md#the-workloads)). The open's own
read of the parts is off the frame too
([opening a project](#opening-a-project)). GUI:
`direct/a_heavy_delete_face_builds_off_the_frame` (frames keep
coming, none held), `direct/cancelling_a_heavy_delete_undoes_it`,
`direct/cancelling_a_rebuild_leaves_it_not_built`; core:
`tests/test_heavy_build.cpp`; RPC: `tests/heavy_feature_smoke.py` (with
`LOBOLE_TEST_REGEN_DELAY_MS`, a heavy feature before five others holds
the instance under `heavy::kOffFrameS` from `build_feature` to its landing,
and a save while it builds bakes when it lands). The test knob
`LOBOLE_TEST_HEAVY_FORCE` / `LOBOLE_TEST_HEAVY_DELAY_MS`
(`heavy::SetTestOptions`) sends every heavy-capable feature to a job and
holds its worker first; `tailDelayMs` holds it before each feature after
the requested one.

### Calls while features build

An open answers before its heavy features have built: the FS car's
bodywork and wing build for about a minute after `open_project`
returns. Answered from the bodies before them, `solve_assembly` reported
36 errored mates ("holes have no partner", faces that "no longer exist")
and a residual of 3917.8 mm, `set_occurrence_flexible` and
`set_display_pose` 18-32 bodywork errors, and `render_still` drew the car
without its wing and sidepods -- a minute later, 0 errors and 2.3e-13.
Each answered as if the model were final.

So the dispatcher holds a call, before anything of it runs, while a part
it may read builds (`BuildGate`, `src/remote/RemoteUiActions.cpp`), and
dispatches it once they have landed; the answer is the model as built, a
cancelled build leaving the feature not built, which `regen` says. Which
parts: the active one for a part method (`NeedsPart`); every part of the
project for any other, since an assembly, a drawing, a still or a BOM may
read any. Which calls, by kind (`remote::WaitsForBuilds`, the MethodDoc
row's flags):

| kind | while a part it may read builds | e.g. |
|---|---|---|
| a read of geometry, a solve, a still, an export | **waits**, then answers the model as built | `solve_assembly`, `list_mates`, `measure`, `mass_properties`, `bom`, `render_still`, `screenshot`, `export_step` |
| an edit that is not `Deferrable` | **waits**, then runs: its answer (a solve's mates, a digest) reads the model | `set_occurrence_flexible`, `set_display_pose`, `set_occurrence_transform`, `add_mate` |
| an edit that queues behind the build (`Deferrable`, not `ReadOnly`) | runs at once, and **answers when the build lands** (`BuildWait`, `AssemblySolveWait`) | `add_feature`, `modify_feature`, `set_variable` |
| `BuildAware`: reads no part geometry, reports the build, or waits only for the builds it reads | **answers at once** | `ping`, `background_jobs`, `cancel_background_job`, `get_state` (its `build` and `regen.unbuilt`), tab switches, open/save/undo, the history and git, settings, job status polls; the route reads, which `RoutesItReadsPending` holds for the builds of the routes they read |
| a UI action | goes to the GUI at once: its Cancel must stay clickable | `menu_click`, `item_click` |

What the calls would read is kept honest too. The solve an open runs on
the assembly in front (and a tab switch on one whose parts moved) is left,
while a part it places builds, to `ui::PollDeferredAssemblySolves`, which
runs it once they have landed (`ui::SolveActiveAssemblyUnlessBuilding`):
solved at the open, the mates held the errors above until something solved
them again. A held call waits for that solve as well as for the builds.

Waiting is the default: a new method waits until its row says
`BuildAware`, so no new reader arrives answering from half-built geometry.
The flag is earned: `tests/rpc_flags_gate.py` fails a `BuildAware` row
whose branch reads bodies, an assembly's flattening, a measurement or a
capture, unless it names why its answer is honest (`get_state` reports the
build; an undo that leaves its part building answers when it lands).
`describe` publishes the column as `answers_while_building`. The wait is
as long as the build, which `cancel_background_job {kind: "feature"}`
(or the GUI's Cancel) ends; a long one gets the parked request's log line
naming the parts ("heavy features still building in 'Bodywork'"). A parked
call holds only its own connection's later calls, so another connection's
`ping` or `get_state` answers meanwhile. Once nothing builds, the check is
one walk of the parts' pending builds per call: on the FS car opened built
(24 assemblies), two A/B rounds against the build before it put the medians
of `ping`, `list_occurrences`, `list_mates` and `solve_assembly` within the
noise of a shared machine (9.1 against 9.2 ms for `list_occurrences`, the
others lower on the new build). `heavy_feature_smoke.py::reads_while_building`
holds it over the RPC.

## What is not on the registry

- **`RenderJob`**, the offline path tracer, is not a thread: it slices on the
  main thread (`PumpRenderJob`). It is the one place a background render
  thread would earn itself.
- **Regeneration.** `Document::Regenerate` is synchronous on the calling
  thread. Making it asynchronous is a question about the document model's
  single-threaded mutation assumption, which checkpoints, undo and every RPC
  handler rest on. A heavy feature's build is the exception, and only the
  build: the regeneration around it stays where it is
  ([heavy features](#heavy-features)).
- **Parallelism inside one operation** (parallel tessellation in
  `TessellationCache.cpp`, IBL prefiltering, `parallel::For` elsewhere) is a
  separate mechanism. A job is a user-visible operation; how it uses the
  cores is not the registry's business, and widening `BackgroundJob` into a
  scheduler is the wrong fix for it.
- A render thread would fix none of this: the stalls are task work, not
  presentation, and with an immediate-mode UI a separate render thread would
  keep presenting the last frame of a window that ignores every click.
- The perf HUD does not list the registry.
- **The disk poll** (`ui/DiskPoller.h`) has its own worker: it is nothing
  the user started or can cancel, and as a job it would flash a progress bar
  every few seconds and keep the idle throttle awake while it ran
  (docs/versioning/README.md#the-poll-runs-off-the-frame).

If coarse cancel ever proves unacceptable for uninterruptible third-party
code, the remedy is a separate process that can be killed, at the cost of
serialising the input and output.
