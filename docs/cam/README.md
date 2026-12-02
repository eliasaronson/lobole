# CAM

Milling toolpaths and G-code, inside the CAD. A **job** is a project document
that references parts, lays them out in stock and says how they are cut. It
owns no geometry: its operations name faces of the parts by stable element
reference (toponaming), so a model edit reaches the toolpath instead of
orphaning it. That is the reason to have CAM in the CAD rather than downstream
of a STEP export.

Scope: 2.5D milling (profile, pocket, adaptive clearing, face, drill, edge
break, engraving along sketch curves and text, thread milling), 3-axis
surface finishing and
roughing, an indexed 4th axis (one operation at several indices), and
continuous 4-axis finishing on a rotary axis. Three post dialects: `mach3`,
`linuxcnc`, `grbl`. The posted file is verified by simulating it through a
height map (or, for a turning part, a radius map), and the same simulation is
what the viewport plays back.

Topic pages:

| page | what |
|---|---|
| [setup.md](setup.md) | machine profiles, setups, parts and placements, the fixturing frame, stock, work origin, safe Z, the work area, fixtures, cutting order, the setup sheet, undo |
| [operations.md](operations.md) | operation types, how the verbs derive them, the 2.5D strategies, rough-then-finish, 3-axis surfacing, the capability and field tables |
| [rotary.md](rotary.md) | the indexed and the continuous 4th axis: patterns, feed compensation, A winding, the rotary verifier and picture |
| [post.md](post.md) | dialects, what the file says, work origin in the file, arcs, cutter compensation, tool changes, clipping to the machine, file names, what to check at the machine |
| [simulation.md](simulation.md) | the verifier, the verdict, holder/fixture/travel checks, cutter findings, and the cutting simulation |
| [gui.md](gui.md) | the job tab: toolbar verbs, verb windows, the CAM panel, what the viewport draws, Generate, Simulate, gizmos, Preferences › Machines |

## The model

```
JobDocument                        core/cam/JobDocument.h
  parts[]    JobPart{id, sourceDocId, name, configuration}   a reference, never a copy
  setups[]   cam::Setup                          core/cam/CamJob.h
    machine          embedded copy of a Machine profile (post, arcs, rotary, travel, library)
    stock, originAt, origin (derived), reachOffset
    frame            how the part is clamped (setup -> model rotation)
    rotationA        the machine's rotary index (needs machine.hasRotaryAxis;
                     an operation's indexA lists its own)
    topFace          the face Z zero was picked from (a Target)
    safeZ, rapidFeed
    placements[]     where each part sits in the stock: pos, rotZdeg, enabled, optional frame
    fixtures[]       clamps / vises / keep-out boxes in BED space, optional seat
    order, splitOutput
    tools[]          copied from the machine's library
    operations[]     cam::Operation{type, toolNumber, targets[], depths, per-type fields}
```

- A **job part** names a project part document by its stable id, and the
  configuration of it the job cuts (v135; 0 = whatever it has active), so a
  blank of pawns and one of rooks are one part in two configurations. A job
  part whose source is deleted, or does not build in that configuration, is
  reported (`list_job_parts`: `missing` and `why`, beside `configuration`
  and `configuration_name`), never substituted. The configuration is set
  when the part is added (`add_job_part`, the CAM panel's Parts `+`) and
  changed in place by `set_job_part` or the part row's Configuration menu,
  both through `ui::SetJobPartConfiguration`.
- A **target** is `cam::Target{jobPartId, ElementRef}`. Two parts in one job
  can own the same feature id and element name, so a bare `ElementRef` is not
  an answer; an operation names the PART, and is cut wherever that part is
  placed. A target that does not say which part, when the name is ambiguous, is
  refused rather than resolved against the first match.
- A **setup** is one clamping: one stock, one touch-off, one machine. A second
  side of a part (a flip) is a second setup.
- The job holds one id counter for parts, setups, operations, placements and
  fixtures.

A job that holds a part and has an operation is that part's output when the
part is declared made by `machined` or `turned`
([part sources](../assemblies/README.md#part-sources)); `check_sources`
lists whether its toolpaths cut it right as `cam_verify`'s question, not
checked there.

## Numbers that are expressions

A job's numbers take expressions of the project's variables, and keep them
([variables](../variables/README.md#numbers-that-are-expressions)): a tool
diameter can be the variable a bore is drilled to. They are `ExprValue`s
(an `ExprInt` for a count) in `core/cam/CamJob.h`, and
`cam::VisitSetupExprs` (`JobDocument::VisitExprs` over every setup) hands
each out with its owner and its path in the job's JSON:

| owner | numbers |
|---|---|
| `setup 'Top'` | `safe_z`, `rapid_feed`, `rotation_a` (degrees), `grip_mm`, `reach_offset` [x, y], the stock's `margin` [x, y, z] and `bottom_margin`, and a fixed stock's `size` and `place` [x, y, z] |
| `tool T3 in setup 'Top'` | `diameter`, `flutes` (a count), `flute_length`, `feed_cut`, `feed_plunge`, `spindle_rpm`, `chipload_min` / `_max`, `overall_length`, `collar_diameter`, `shank_diameter`; `tip_angle` on a tool with a point; `tip_flat`, `neck_diameter`, `neck_length` on a thread mill |
| `operation 'Pocket 1' in setup 'Top'` | `top_z`, `bottom_z`, every number of the [field table](operations.md#the-capability-table-and-the-field-table) its type has (`stepdown`, `stepover`, `cut_angle_deg`, `passes` -- a count -- ...), `tabs` {`count`, `width`, `height`}, `finish_stock` beside a finish tool, and each `index_a_deg` stop |
| `placement 12 in setup 'Top'` | `pos` [x, y], `rot_z` |
| `fixture 'Clamp 1' in setup 'Top'` | a box's `box` [x, y, z]; unseated, `pos` [x, y, z] and `rot_z`; seated, the seat's `along_mm`, `over_mm`, `spin_deg` |

What stays a number, each with its reason, is listed in
`tests/test_job_exprs.cpp`'s probe, which fails on a number the file holds
that is neither a slot nor listed: ids and T-words, the derived work origin,
the clamping quaternions, a seated fixture's solved pose, and the embedded
**machine** -- a copy of a profile from the machine library, which lives
outside every project and reads no variables.

- **Scope.** A job reads the project's variables, never one part's: a job
  can cut several parts, and a lone job outside a project resolves against
  an empty table, so an expression there is its owner's error naming the
  variable it could not find.
- **Recompute.** `ui::SyncProjectScope` evaluates every open job
  (`cam::EvaluateJobExprs`). A job whose values moved is edited
  (`ui::MarkJobEdited` on the job in front, its own save stamp otherwise):
  it is unsaved, its kept verdict no longer matches
  ([CamVerdictKey](gui.md#whose-results-are-on-screen)), and the open job's
  toolpaths are made again from the new numbers. An owner whose new values
  do not evaluate, or that cannot stand (a tool diameter not above 0, a
  count that comes out fractional), keeps its last good values and is the
  job's `ExprProblems()`, which the variable edit's own `regen` answers as
  `jobs: [{job, failed: [{owner, error}]}]` (and `ok: false`).
- **RPC.** Every method that sets one takes `<key>_expr` beside it
  (`remote/ExprArgs.h`): `add_cam_setup` / `set_cam_setup` `safe_z_expr`,
  `rotation_a_expr`, `grip_mm_expr`, `reach_offset_expr`, `stock:
  {margin_expr, size_expr, place_expr, bottom_margin_expr}` and `tool:
  {diameter_expr, ...}`; `add_cam_op` / `set_cam_op` / `cam_derive_op` each
  number's `_expr` (`tabs: {count_expr, ...}`, `index_a_deg_expr` a text per
  stop); `set_job_placement` `pos_expr`, `rot_z_expr`; `add_job_fixture` /
  `set_job_fixture` `box_expr`, `pos_expr`, `rot_z_expr` and `seat:
  {along_mm_expr, ...}`. A text that does not parse or names a variable the
  project does not have is refused naming the key, before anything changes;
  a number alone unbinds. `list_cam_setups`, `list_job_parts` and the
  fixture answers carry each text beside its number.
- **GUI.** Every field of the CAM panel and the tool window that edits one
  is an `ExprBoundDrag`: an expression typed with Ctrl+click binds it, a
  plain number unbinds it. Moving a placement or a fixture by its handles,
  or putting a fixture against a side, writes its pose whole and unbinds it.

## The pipeline

```
JobBodies (model space, every part)                    ui/JobActions
  -> BodiesInSetupFrame (per part: FixtureFrame, the index, placement) core/cam/CamSetup
  -> Generate / GenerateAll  (section -> Clipper2 offset -> link)      core/cam/CamStrategies,
                              drop cutter + patterns for surfacing       CamSurfaceStrategies
  -> ClipToMachine (when the machine states a work area)               core/cam/CamTravel
  -> PostProcess (dialect, origin subtracted, arcs fitted)             core/cam/CamPost
  -> ParseGcode -> Inspect / InspectRotary (the verdict)                core/cam/CamGcode, CamVerify, CamRotary
                -> StockSim / RotaryStockSim (the picture)              core/cam/CamSim
```

Toolpaths are generated **in setup space**: the bodies are transformed so the
setup's "up" is +Z, and the whole 2.5D pipeline works unchanged on a part that
is not modelled face-up. Element names survive because only the shape is
transformed. A job tab draws its parts laid out in setup space too, so the
backplot, the tool glyph, the stock and the simulation are drawn in setup
space with no transform back.

## Invariants

- **A setup never changes the model.** It is a document-level object outside
  the regeneration chain; describing how to cut a part does not rebuild it.
- **One transform seam.** `JobBodies` assembles the job's bodies, and
  `BodyToSetup` composes each part's placement and fixturing frame with the
  rotary index (`BodiesInSetupFrame` applies it, and the verifier maps
  another setup's cut through it) — `SetupToModel` is the one place
  `frame · R_x(-A)` is composed and `FixtureFrame` the one place "how is this
  part clamped" is answered. A consumer that builds its own copy of the transform is a bug.
- **One A, one way round.** A positive A turns the part right-handed about
  setup X, its top toward −Y (setup = R_x(A) · part): the mount, the post, the
  rotary carve, playback, the continuous strategies and the indexed framing
  all mean that. The framing once composed R_x(+A) and cut an index with the
  part turned the other way from the one the machine turns it
  ([rotary.md](rotary.md#indexed)).
- **The picture and the file cannot disagree.** The backplot is drawn from the
  same `std::vector<Toolpath>` the post consumes; the verifier and the
  simulation both read the posted G-code; the simulation's last frame is
  bit-identical to the map the verdict is computed from (`CarveSweep` is the
  one carve).
- **Verification runs on the posted file**, not on the in-memory moves, so a
  bug in the post, in modal state or in linking is caught, and so is a rapid
  through material that leaves the part perfect.
- **Every default carrying a unit is derived** from the tool, the face or the
  stock: stepdown half the cutter, stepover 45 % (or from the cusp for a
  ball), safe Z above the stock and fixtures, origin at a stock corner, finish
  stock a tenth of the roughing cutter, peck one diameter. None is a literal.
- **Refuse, don't substitute.** Unknown enum strings (op type, side, tool
  type, corner relief, rotary pattern, origin corner, order, fixture side,
  stock edge, post) are refused naming what is accepted. A tool object with no
  `number` is refused rather than editing tool 1. A tool the setup does not
  have is refused rather than falling back. A field an operation type does not
  read is refused at the RPC. An inside profile with nothing to follow
  refuses rather than offsetting the part's own outline. A depth a tool
  cannot reach, deeper than its flutes on a shank wider than the cutter, is
  refused by the edit that asks for it ([setup.md](setup.md#reach)).
- **Feeds and speeds are the user's.** The app computes none it cannot
  justify; it checks chip load and reach and says what it found
  ([simulation.md](simulation.md#findings-about-the-cutter)). Reach is also
  said, or refused, when the op or its tool is edited
  ([setup.md](setup.md#reach)).
- **Nothing silently changes strategy.** When adaptive clearing declines a
  region and concentric clearing cuts it, the toolpath's `strategy` says so.
  An operation that produces nothing carries `error`; a target of a
  multi-target operation that could not be followed is named in `skipped`
  (and posted as a `SKIPPED` comment) without costing the others.
- **Stock is the tight bound.** Stock and placement bounds use OCC's tight
  bounding box (surfaces evaluated), not the conservative one that bounds a
  B-spline by its control points; stock is material a person buys and
  clamps. Shapes cache the tight bound, and `JobBodies`/`JobPlacedBodies` warm
  it once on the bodies that survive (the source documents' bodies, and the
  framed list), because `BodiesInSetupFrame` returns copies and a bound
  warmed on a temporary is lost. A copy moved by quarter turns carries the
  tight box, permuted; any other angle starts cold
  ([modeling](../modeling/README.md#bounding-boxes-are-memoized-on-the-shape)).
- **Physical tolerances, not nanometres.** Comparisons against float-derived
  geometry use a micron (`top_z` against the stock top, reach against flute
  length) and `kStockFit = 1e-3` mm for "does the part fit this sheet"; OCC's
  bounding boxes carry a gap of that order.

## Rapids, profile outlines and through cuts

A rapid never goes below the stock top (`RapidFloor`, `CamGeometry.cpp`):
above the stock there can be no material; below it the pass feeds in along its
ramp, because a pocket's entry sits mid-spiral where the previous pass was
still ramping. A profile never plunges: a non-centre-cutting end mill rubs.

Depth cut past the stock floor (a through cut into the spoilboard) is reported
as `belowStock` / `below_stock_mm`, not as a gouge.

## Where the code is

| area | files |
|---|---|
| data model | `src/core/cam/CamJob.h` (Tool, Machine, Operation, Setup, Placement, Fixture, Move, Toolpath), `JobDocument.{h,cpp}` |
| names and capability | `CamNames.{h,cpp}` (one row per enum value; `OpField` capability mask), `CamOpFields.{h,cpp}` (one row per operation field) |
| machine | `CamMachine.{h,cpp}` (`MatchMachine`, the store's file names) |
| framing, stock, origin, fixtures, seats | `CamSetup.cpp` |
| picks | `CamPicks.{h,cpp}`, `CamGeometry.cpp` (`PickedFaceRegion`, `PickedWallContour`, `PickedSurfaceRegion`, `ProjectedOutlines`), `CamSurfacePick.cpp` |
| derivation | `CamDerive.cpp` (`DeriveOperation`, `DeriveSafeZ`, `DeriveSurfaceRough`, `DeriveRest`, `DeriveRotaryRough`, `AddOperationType`, `CuttingMinutes`) |
| generation | `CamToolpath.h` (the engine's API), `CamToolpathInternal.h`, `CamStrategies.cpp` (2.5D), `CamAdaptive.{h,cpp}` (libarea bridge), `CamSurfaceStrategies.cpp` (3-axis and rotary surfacing), `CamSurface.{h,cpp}` (patterns), `CamSurfaceStore.{h,cpp}` (surfacing passes kept on disk), `CamDropCutter.{h,cpp}` (cutter-location surface), `CamEngrave.{h,cpp}` (engraving), `CamThreadMill.{h,cpp}` (thread milling, and judging a thread) |
| sketch curves | `CamSketchCurves.cpp` (`SketchEntityCurves`, the one resolver from a sketch entity to curves in model space, and the engraving's groove, frame, surface probe and stroke order; built with CAM off too), `ui::JobSketchCurves` in `JobActions.cpp` |
| layout, order, travel | `CamTravel.cpp` (`CheckPlacements`, `PlacementRefusal`, `CuttingOrder`, `MachineWarning`, `ClipToMachine`, `GenerateAll`) |
| post | `CamPost.{h,cpp}`, `CamRotaryFeed.{h,cpp}`, `CamComp.{h,cpp}` (cutter compensation's leads and checks) |
| setup sheet | `CamSetupSheet.{h,cpp}` (the page, every configuration), `src/ui/CamSetupSheet.{h,cpp}` (what it says, the picture) |
| parse and verify | `CamGcode.{h,cpp}` (parser), `CamVerify.{h,cpp}` (height map, verdict, `Explain`, `MachineLines`), `CamFindings.cpp` (bands judged, holes and threads uncut), `CamRotary.{h,cpp}` (radius map), `CamFeeds.{h,cpp}` (chip load, reach) |
| simulation | `CamSim.{h,cpp}` (`Timeline`, `StockSim`, `RotaryStockSim`), `CamStockMesh.{h,cpp}` (stock and tool meshes), `src/render/StockRenderer.{h,cpp}` |
| serialization | `src/core/io/SerializeCam.cpp`, the job section of `Serialization.cpp` |
| RPC | `src/remote/RemoteCam.cpp` |
| UI | `src/ui/JobActions.{h,cpp}` (the job tab's bodies, fixtures, safe Z), `CamPanel.{h,cpp}`, `CamTool.{h,cpp}` (verbs and their windows, verification), `CamGenerate.{h,cpp}`, `CamPlayback.{h,cpp}`, `CamJobs.{h,cpp}` (background passes), `MachineActions.{h,cpp}`, `SettingsWindow.cpp` (Preferences › Machines), `GizmoInput.cpp` (placement and fixture gizmos), `Toolbar.cpp` (`DrawJobToolbar`), `Commands.cpp` / `core/io/Keymap.cpp` (`job.*`) |

## RPCs

All in `RemoteCam.cpp`, each with a `describe` row that is the reference for
its parameters. Every job verb takes `job` (name or id); without it the verb
acts on whichever job tab is in front, which is a trap in a script that
switches tabs — `cam_post` writes a file, and the wrong job's program under
the right name is scrap.

| group | methods |
|---|---|
| machines | `list_machines`, `save_machine`, `delete_machine` |
| the job | `machine_part` (new job holding a part), `add_job_part`, `remove_job_part`, `list_job_parts`, `check_layout`, `set_job_placement` |
| fixtures | `add_job_fixture`, `set_job_fixture`, `remove_job_fixture` |
| setups | `add_cam_setup`, `list_cam_setups`, `set_cam_setup` (also edits a tool: `{id, tool: {number, …}}`), `remove_cam_setup` |
| operations | `add_cam_op`, `set_cam_op`, `move_cam_op`, `remove_cam_op`, `cam_derive_op` (the dry run) |
| output | `cam_toolpath` (`async` hands slow passes to a `cam` background job), `cam_verify`, `cam_simulate`, `cam_post`, `export_setup_sheet` ([setup.md](setup.md#the-setup-sheet)) -- each waits off the frame ([requests that wait](#requests-that-wait)) |

`add_cam_op` without `top_z`/`bottom_z` derives them through the same
`cam::DeriveOperation` the GUI verbs use, so a script and a person get the
same operation from the same pick. No CAM method carries the `NeedsPart`
flag in its `MethodDoc` row: a job tab has no part document, and a gated
method would die there.

## GUI entry points

A job is made from the tab bar's `+` (New Job), set up in the CAM panel
(machine, stock, parts, Create setup), and machined from the job tab's own
toolbar of verbs (`job.*` commands, keymap context `job`). The CAM panel
exists only on job tabs. See [gui.md](gui.md).

## Background work

Editing one operation regenerates only that operation
(`RefreshCamToolpath`); `RefreshCamToolpaths` regenerates the whole setup and
is for setup-wide edits (the stock, a tool, the frame), since one adaptive
pocket can take seconds. A document edit ends playback rather than
re-cutting inside the frame.

Within one generate, a section of the framed bodies at a height is taken once
(`SectionMemoScope` around `GenerateAll`, `GenerateOp` and `Generate`): a
profile with many wall targets and a pocket with many floors section the same
heights again and again, and the chess board's top setup went from 92 s to 8.

The expensive steps of a generate run on a `cam` background job
(`src/ui/CamJobs.cpp`), keyed by content so a result that lands after its
inputs moved on is simply never read. The content includes how the part is
framed (`FramingKey`), because the caller's geometry fingerprint is one per
job ([4th axis](rotary.md#one-operation-at-several-indices)):

- a profile's projected outlines (`QueueOutlinePasses`, started first: every
  profile waits on its own);
- adaptive clearing passes;
- surfacing operations (one entry per operation), which are also kept on
  disk between runs, keyed on the geometry itself and the build that cut
  them ([long-operations.md](../ui/long-operations.md#passes-kept-on-disk)):
  a restart, or a rerun of an unchanged job, reads a turning's passes back
  in half a second instead of cutting them for a minute.

The geometry fingerprint these keys take from the UI (`JobPassesKey`) leaves
out which setup the job tab shows: a pass is framed by the setup it is cut
in, which `FramingKey` already keys, and with the shown setup in it a parked
request cut every pass twice.

A toolpath waiting on a pass is `pending`; post, verify and simulate refuse
while any is pending, saying why. `cam_toolpath {async: true}` returns at once
with `pending` and `queued_passes`; otherwise the RPC waits for the passes,
off the frame ([below](#requests-that-wait)). The
panel's verification of the posted file runs on its own `cam-verify`
background job (inline in the GUI suite, which turns deferral off). The worker is thread-safe
because the sectioning booleans are non-destructive (`BuildQuery`) and it
works on copies of the framed bodies.

## Why CAM stays on the CPU

Most of CAM's heavy work is a cutter shape (`TipHeight`) swept over a grid:
the planar and rotary carves of verification and playback, and the
cutter-location surfaces of surfacing. Each was prototyped as a float32
compute shader on the compute library the topology solver uses, and measured
against the CPU on the chess set. None earned a second implementation. The
prototypes are on branches `gpu-rotary-carve-prototype`,
`gpu-planar-carve-prototype` and `gpu-cl-surface-prototype`, each with a
hidden `[.bench]` case in `femgpu_tests`.

| | CPU, 22 threads | RTX 4060 laptop | where it is used |
|---|---|---|---|
| rotary check's walk, knights Turn | 0.98 s at 0.5 mm, 6 s at 0.25 mm | 0.1 s, 0.3 s | a check of 1.45 s at the panel's 0.5 mm |
| planar check's carve, board Top / Face | 27 / 33 ms at 0.4 mm | 7 / 7 ms | a check of 0.2 to 0.35 s |
| `RotaryCL`, knights Finish / Rest | 5.6 / 24 to 30 s | 0.68 / 2.75 s idle, 2 to 30 s while another process renders | a cold Turn generate of 63 to 86 s, read back from disk on every later run |

- **The gain is modest where each is used.** A check is mostly parse,
  sampling and compare. A surfacing pass is cut once per geometry change on
  a background job, and is then read back from disk
  ([Background work](#background-work)).
- **The GPU is the viewport's.** With another process rendering, the CL
  kernel ran 1 to 10 times slower, once slower than the CPU, and a rest
  pass's kernel is seconds in one dispatch.
- **CI gains nothing.** llvmpipe is 1 to 3 times slower than the CPU on every
  candidate.
- **Float32 agrees** with a tolerance, not to the bit: maps to 1.6e-5 mm or
  better. Ties are decided by the cutter's wall
  ([simulation.md](simulation.md#the-cutters-wall)). Without it, a cell on
  the wall falls by the last bit of rounding, which miscounted rapids through
  stock. The CL kernel's one tie was the same: the footprint's rim when the
  radius is a whole number of cells.
- **A kernel's shape, should one be needed:** per-tile move lists in file
  order and one dispatch for a carve (rapids need the order); one invocation
  per cell with `RotaryCL`'s pruning for a CL surface; readback through a
  host-cached copy (reading a storage buffer's own mapping cost 170 ms for
  8 MB).

Where the CPU's time goes instead. The carves run in bands on every core
([simulation.md](simulation.md#on-every-core),
[rotary.md](rotary.md#on-every-core)). `RotaryCL` is on every core (8.6
times one thread) and is about 55% of a cold turning generate. A rest pass's
two tool envelopes are most of the rest. A third of `RotaryCL`'s time in the
table above was the 3 to 4% of cells off the part, whose footprint is the
whole turn because their arc is measured at a radius of 0.01 mm; such a
kernel now walks each column highest first, which took the knights' cold
Turn generate from 78 to 101 s to 53 to 72
([rotary.md](rotary.md#continuous-surface_rotary)).

## Requests that wait

`cam_toolpath`, `cam_post`, `cam_verify`, `cam_simulate` and
`export_setup_sheet` answer with complete toolpaths, but do not compute on the frame, where a real job would
hold the app for minutes. The server PARKS such a request (`ParkCamRequest`, `src/remote/RemoteCam.cpp`):

- it queues every pass the request reads on the `cam` worker
  (`QueueCamPassesFor`, deferred whatever `camDeferPasses` says) -- the
  setup, for `cam_verify` every other setup of the job, and for
  `cam_simulate` the setups before it;
- when the worker is idle and nothing is owed, it dispatches the ordinary
  handler, which now finds everything in the caches. `cam_verify` instead runs
  the handler's own three steps (`PrepareVerify`, `ComputeVerify`,
  `VerifyAnswer`) with the middle one -- the other setups' stock and the
  simulation of the posted file -- on a `cam-verify` background job.
  `cam_simulate` of a setup with earlier setups first reads what they left
  (`CamPlaybackStartReading`, a `cam-simulate` background job: a turning's
  whole file carved), and the handler arms the playback from that read
  ([simulation.md](simulation.md#leftover-another-setup-removes));
- a request whose passes are all cached and whose worker is idle is not
  parked at all, except `cam_verify`, whose simulation always goes to the
  worker, and a `cam_simulate` with an earlier setup's stock to read.

Meanwhile the frame keeps drawing and every other connection is answered; a
request on the SAME connection waits behind the parked one, so each
connection gets its answers in the order it asked
([architecture.md](../architecture.md#requests-that-wait)). The answer
describes the job as it stands when it is given: an edit from another
connection while one waits queues that edit's passes, and the request waits
for those too. After four rounds of "idle, and still owed" (a cache too small
for the whole job) it stops waiting and runs synchronously, on the frame.

What refuses a waiting request: `cancel_background_job cam` (the passes it
waited for will not land; re-queueing them behind the caller's back would
undo the cancel) and `cancel_background_job cam-verify`, each saying so. A
request the handler would refuse -- no job, no such setup, a setup that does
not post, a wrong type -- is not parked, so the refusal is the handler's word
for word. A `batch` never parks: its calls run inline, one transaction.
Headless the pump is the same loop, so the behaviour is the same.

## Building without CAM

`-DENABLE_CAM=OFF` removes toolpath generation: no Clipper2, no
`CamGeometry`/`CamDerive`/`CamStrategies`/`CamAdaptive`, no CAM RPCs in
`describe`, no CAM tests. The job document, its names and file format, the
fixtures and seats, placements, cutting order and travel arithmetic, and the
post (`CamPost`, `CamRotaryFeed`) are built either way, so a job tab still
opens and saves. `ping` reports which optional subsystems a build has.
`-DENABLE_CAM_ADAPTIVE=OFF` drops only libarea's adaptive clearing (linked as
the LGPL shared library `designer_adaptive`); pockets then clear
concentrically. `src/core/cam/` compiles with `-Werror=switch`, so an
`OpType` added without a case in every switch breaks the build.

## Tests

- Headless, `tests/test_cam*.cpp` (`tools/ctest -L cam`), fixtures in
  `tests/cam_fixtures.h`: toolpath geometry against known shapes
  (`test_cam.cpp`), setups/frames/stock/origin (`test_cam_setup.cpp`),
  machine profiles, dialects and the frozen G-code goldens
  (`test_cam_machine.cpp`, `tests/golden/cam-{block,curved}-{mach3,linuxcnc,grbl}.nc`,
  regenerated with `LOBOLE_REFRESH_CAM_GOLDEN=1` and the diff read before
  committing), the verifier (`test_cam_verify.cpp`), the simulation
  (`test_cam_sim.cpp`), surfacing (`test_cam_surface.cpp`), rough and rest
  (`test_cam_rough_rest.cpp`), surfacing passes on disk
  (`test_cam_surface_store.cpp`), rotary (`test_cam_rotary.cpp`,
  `test_cam_spiral.cpp`, `test_cam_helical.cpp`), clipping to the machine
  (`test_cam_travel.cpp`), tools (`test_cam_tools.cpp`), workholding
  (`test_cam_workholding.cpp`), engraving and its grooves in the verifier
  (`test_cam_engrave.cpp`), thread milling -- FreeCAD's numbers, the posted
  helix, the refusals and the verifier's thread report
  (`test_cam_thread.cpp`), cutter compensation -- the G41/G40 shape, the
  verdict equal to the uncompensated program's, the refusals
  (`test_cam_comp.cpp`), the setup sheet's PDF (`test_cam_setup_sheet.cpp`), tolerance bands, offcuts, drill points and what
  a job does not cut (`test_cam_honest.cpp`), and the capability table enforced
  (`test_cam_capability.cpp`: every field a type does not declare is poked,
  and the moves must not change; every field round-trips through save and
  load).
- The job format: goldens in `tests/golden/job/` gated by `test_golden.cpp`.
- RPC: `tests/headless_smoke.py` (machines, fixtures, seats, the op-field
  round trip through `set_cam_op`/`list_cam_setups`), `rpc_gate_smoke`,
  `rpc_units_gate.py`, the params gate; `tests/cam_parked_smoke.py`, the
  requests that wait off the frame ([above](#requests-that-wait)).
- GUI: `src/app/guitests/GuiTestsCam.cpp` (the `cam/*` cases), which run
  windowed — `--offscreen` has no panels, so something drawn at the wrong
  scale or offset looks right there.
- `-DENABLE_CAM=OFF` is built and tested by CI.

## What it does not do yet

- **Repeats.** Several placements of one part are held in the model, but the
  generator resolves a region to the first body that answers, so a part
  placed twice is refused (`PlacementRefusal`) rather than cut once.
- **Nesting / auto-arrange.** Placement is by hand (with snapping). A nest
  that spins parts needs a grain direction on `Stock` first, which does not
  exist.
- **Work offsets.** The file is single-offset (`G54`); repeating a program at
  several work offsets, or tiling a part longer than the travel across
  setups, is not built.
- **Stock kinds.** `StockMode` is `Relative` or `Fixed`, both boxes. No stock
  from a solid (an off-cut), no round stock (a rotary blank is derived from
  the part), no picked-vertex origin (`ElementMap` has no vertex kind).
- **Several setups in one file.** `PostProcess` posts one setup; a flip job is
  two files.
- **Helical arcs fitted.** The post writes a helix only where the toolpath
  declares one (a thread mill, [post.md](post.md#helical-arcs)); arcs fitted
  back onto a polyline are flat `G2`/`G3`, so a bore's or a pocket's helical
  entry posts as lines.
- **Tapping.** No G84: the 6090 has no spindle encoder to rigid-tap with,
  and a thread is milled instead ([thread mill](operations.md#thread-mill)).
  Multi-tooth thread mills are not modelled.
- **Planning around fixtures.** Operations are told they hit a fixture, not
  steered away; nothing holds a part down on 3D operations (tabs are
  profile-only); fixtures are not checked on a rotary setup (the chuck and
  tailstock are); no spindle nose.
- **Stock carried FORWARD from a later setup.** A setup's check, rotary
  check and playback start from what the EARLIER setups left, leftover a
  later setup removes is said as that setup's
  ([simulation.md](simulation.md#leftover-another-setup-removes)), and a
  derived top follows a turning before it
  ([operations.md](operations.md#derivation--what-a-click-means)); toolpath
  generation itself still plans against the setup's own stock (a clearing
  pass does not know the corners are gone).
- **Waterline roughing** (clearing each level between the part's section and
  the stock); rotary roughing is layers, not constant engagement.
- **Paths that follow a feature** other than a twist (wrapped text, engraving
  round a cylinder).
- **Simulation extras**: colour by operation, a deviation map, a dirty-rect
  stock remesh.
- **Distance tolerances between walls.** A round face's size band and a
  distance band between two level faces (a floor or a shoulder) are cut to
  ([tolerance bands](operations.md#tolerance-bands)); a slot's width
  between two walls is cut as modelled.
