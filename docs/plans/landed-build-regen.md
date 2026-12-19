# What follows a heavy build builds off the frame too

## Problem

A heavy feature builds off the frame
([heavy features](../ui/long-operations.md#heavy-features)), and the fan
grill held the main thread for at most 26 ms while it built. The Formula
Student car (`scratch/fs_ev/car.lob`, 524 parts) does not: opened headless
on main's build, its fillets and rounds on aero parts ("FW flap 1 end
round", "Rear wing stay L edges", "Sidepod L inside round x 1136") stop
their parts as designed ("Feature 'X' builds off the frame; 19 feature(s)
after it wait"), but each LANDING then held the main thread. The frame
watchdog ([crashes and stalls](../architecture.md#crashes-and-stalls))
logged stalls of 20.5, 30.0, 16.8, 23.3 and 4.3 s, and an `open_project`
that came next waited about 22 s behind one. The stalled stack:

```
BRep_Builder::UpdateVertex <- BRepTools_Modifier::Rebuild (x7)
  <- BRepBuilderAPI_Copy <- topo::BooleanNamed <- CheckedBooleanNamed
  <- BooleanFeature::Execute <- ExecuteNoting <- Document::RegenerateImpl
  <- ui::(anonymous)::Start(...)::lambda  (the job's finish)
  <- ui::ReapBackgroundJobs <- ui::PollBackgroundJobs <- RunHeadless
```

and another in `Measure::CheckGeometry` (`BRepClass3d::OuterShell`) under
the same `BooleanFeature::Execute`, reached through
`RemoteServer::ProcessPending`'s reap.

**Why.** Only the heavy feature is the job's. The worker runs that one
feature's Execute (`heavy::Run`, `src/core/HeavyBuild.cpp:78`, building
`request.feature` alone); the job's `finish` (`Finish`,
`src/ui/FeatureBuildJob.cpp:158-159`, called from `ReapBackgroundJobs` on
the main thread, `src/ui/BackgroundJobs.cpp:84-97`) adopts that result and
calls `doc.Regenerate()`. That regeneration hits the heavy feature and then
executes every feature after it inline: whether a feature stops a
regeneration is decided per feature (`heavyHere`,
`src/core/Document.cpp:1473-1475`), only a feature that declares
`MayBuildOffFrame` can be heavy (`heavy::BuildsOffFrame`,
`src/core/HeavyBuild.cpp:56-63`; the default is false, `src/core/Feature.h:766`,
and Boolean does not override it), and the stop branch exists only inside
`if (heavyHere)` (`Document.cpp:1476-1563`). On the car the features after
a round are Booleans of large aero bodies with their geometry checks —
seconds each, nineteen of them — so the landing does on the frame exactly
what the build was moved off it to avoid. The doc's line "builds what
follows" is the defect, stated.

**Saving while one builds** loses more than the doc says. A building part
has no tip hash, and `SaveGeometry` then REMOVES the blob
(`src/core/io/GeometryCache.cpp:385-388`), so a save right after the car's
open leaves every part that was building to rebuild at the next open.

## Shape of the fix

### The job builds the rest of the part

A `feature` job builds everything from the feature it was asked for to the
end of the part, not that feature alone, and it does it with the real
regeneration: on a document of its own, not a second implementation of
the walk. `RegenerateImpl` already runs off the main thread on every
copy (an open reads parts on pool threads, a sweep's worker builds its
copy), so element naming, body keys, the selective cache, errors after an
earlier failure and the heavy store's `Put` of a heavy feature built inline
(`Document.cpp:1732-1737`) all come with it.

- **`Document::RestOf(const Document&, size_t from)`** (new, private ctor
  form beside the copy constructor, `src/core/Document.cpp`): the copy
  constructor's member list and feature clones, `m_buildsOffFrame` false,
  and NO `Regenerate()` in it — the copy constructor's final regeneration
  (`Document.cpp:435`) would build the whole part on whichever thread made
  it. Its regen cache is seeded the way a baked open seeds it
  (`Document.cpp:1163-1181`): a placeholder entry (`bodiesValid` false) per
  feature before `from - 1`, each clone's `DerivedFor` its chain hash, and
  the entry for `from - 1` holding the bodies `from` reads. Its first
  regeneration is hits to `from`, then executes `from` onward.
- **`heavy::Request` carries that document** (`rest`) instead of the
  feature, its refs, its input bodies and the copied context, which the
  document holds. The request stays as cheap as it is now: `rest` is made
  on the main thread by `Start` from the live part
  (`Document::SnapshotRest(heavy::Request&)`), and for a trial by
  `trial::TryOnACopy` from its copy before the copy goes, since
  `StartTrialBuild` has only the request.
- **`heavy::Detach` owns every shape the worker can hand a builder**
  ([threading](../architecture.md#threading): a boolean writes to its
  arguments, and the frame meshes the live shapes). It deep-copies the
  seeded input bodies, as now, and the derived shapes of every feature
  that a feature from `from` onward references (`VisitFeatureRefs`) —
  sketch profiles, tool solids, curves — through a new
  `Feature::DetachDerivedShapes()`. The features whose derived state holds
  a `CADShape` override it; `tests/test_conventions.cpp` fails a feature
  header that declares a `CADShape` member without the override, as it
  does for `Clone`.
- **`heavy::Run` regenerates `rest`** under the interrupt scope it sets now,
  so the direct-edit builders still see `heavy::Cancelled`, and
  `RegenerateImpl` checks `heavy::Cancelled()` before each executed
  feature (a thread-local, null on the main thread). `heavy::ReportFraction`
  goes per feature, the heavy feature's own progress inside its step. A
  second heavy feature downstream builds in the same job.
- **The landing only installs.** `Finish` checks the request is still the
  part's, then `Document::AdoptEvaluations(rest)` (the trial path already
  uses it, `src/core/FeatureTrial.cpp:98`) and regenerates. Before
  adopting, every body in every adopted entry whose shape is the same
  geometry as a detached input gets the document's own shape back, as
  `heavy::Run` does for the one result now, so the renderers do not
  tessellate copies. `Document::AdoptBuilt` and `heavy::Result` go:
  the store holds what `RegenerateImpl` files.

### A landing never executes

The edit made while a build runs ([an edit made while one
builds](../ui/long-operations.md#heavy-features)) may change a feature
after the one building; the job runs on with the tail it took, and that
feature's evaluation misses. So the regeneration a landing makes
(`Document::LandingScope`, held by `Finish`) stops at the first feature
after the landed one that misses the cache, and leaves a request for it as
for a heavy feature: that feature `building`, the rest `waiting`, the poll
starts the next job. The same stop applies whenever the part's kept
request asks for that feature's evaluation again (the `pendingKept` match,
`Document.cpp:1514-1518`), so a regeneration between the landing and the
next job (another edit, the RPC pump) stops there rather than executing it
on the frame. In `RegenerateImpl` the stop branch moves out of
`if (heavyHere)`: a part that builds off the frame stops at a feature that
is heavy and not in the store, or uncached under a landing, or the kept
request's, or cancelled.

### What stays true

- **The cancel rule** ([the cancel rule](../ui/long-operations.md#the-cancel-rule)):
  a job is one build to the user wherever it is in the tail. A cancel
  keeps nothing — no store entry, no adopted evaluation — so the
  cancelled feature is not found built behind its mark
  (`A build stops on its cancel and keeps nothing`). A continuation
  carries the serial of the build it continues (`Finish` hands it to the
  next `Start`), so cancelling it still rolls back the edit that made the
  first build while that edit is the top of the stack. `m_cancelledBuilds`
  is consulted for every feature, not only heavy ones.
- **Undo** is the order of edits; nothing here changes the stack.
- **`BuildGate` and `BuildWait`** read `PendingBuild()`, which stays set
  until the whole part is built: a geometry read waits for the tail as it
  waits for the heavy feature, and a parked call answers with the part
  whole, its `regen` the landing's
  ([requests that wait](../architecture.md#requests-that-wait)).
- **The regen cache and the store** stay content-keyed by chain hash: what
  a superseded job finished is filed and found by a redo; a copy still
  builds inline (`m_buildsOffFrame` false).
- **Scope.** An edit's own regeneration of features no build precedes stays
  on the main thread, as the heavy-features section says; this moves what
  follows a build.

### Saving while one builds bakes when it lands

`ui::SaveProject` records, per part slot it saved while that part had
unbuilt features, that the bake is owed: the part directory and the
document's `Version()` at the save. The landing that leaves the part with
no unbuilt feature checks the debt: the version unchanged since that save
(nothing edited the recipe), `CommitGeometry()` on, then
`SaveGeometry(doc, dir)` writes the blob the save would have written. The
blob's absence until then is unchanged; the project stamp skips
`geometry/` ([changes made outside the app](../versioning/README.md#changes-made-outside-the-app)),
so the write trips no external-change guard. An edit after the save drops
the debt: the next save bakes. The write is on the main thread as a save's
is, and the hold the verification measures includes it.

## Files

- `src/core/HeavyBuild.{h,cpp}` — `Request::rest`, `Detach` of the tail's
  referenced derived shapes, `Run` regenerating `rest`; `Result` removed.
- `src/core/Document.{h,cpp}` — `RestOf`, `SnapshotRest`, `LandingScope`,
  the stop branch outside `heavyHere`, the cancel poll per executed
  feature, `AdoptBuilt` removed.
- `src/core/Feature.h` and the features holding a `CADShape`
  (`src/core/features/*Feature.h`) — `DetachDerivedShapes`.
- `src/core/FeatureTrial.cpp` — the trial's `SnapshotRest`.
- `src/ui/FeatureBuildJob.cpp` — `Start`, `Finish` (adopt, map originals,
  landing scope, continuation serial, the owed bake),
  `StartTrialBuild`.
- `src/ui/ProjectActions.cpp`, `src/ui/AppState.h` — the owed bake.
- `tests/test_conventions.cpp`, `tests/test_heavy_build.cpp`,
  `tests/heavy_feature_smoke.py`, `tools/bench_workloads.py`.
- `docs/ui/long-operations.md#heavy-features` — "builds what follows"
  becomes the job's tail, the landing stop, saving; the car's measurement
  beside the fan grill's. `docs/performance/README.md#the-workloads` — the
  new row.

## Verification

- **Core** (`tests/test_heavy_build.cpp`, `[heavy]`, the test knob forcing
  heavy): a block, the forced Fill, then three features after it (a cut, a
  Boolean, a Fillet on an edge the cut made):
  - the job run on a thread and landed leaves `LastStats().executed == 0`
    in the landing's regeneration, and every body's volume equals a copy
    built inline;
  - a feature after it edited while the job runs: the landing stops at it,
    `PendingBuild` names it, a second job lands it, `executed == 0` again,
    and a `Regenerate()` between the two executes nothing;
  - a cancel during the tail keeps nothing (store size and the part's cache
    as before the job) and leaves the Fill cancelled;
  - `rest`'s shapes after `Detach` share no TShape with the live part's
    bodies or the referenced features' derived shapes, and after the
    landing the untouched bodies are the live shapes again.
- **The hold, through the RPC** (`tests/heavy_feature_smoke.py`, a new
  case): `LOBOLE_TEST_HEAVY_FORCE=1`, `LOBOLE_TEST_HEAVY_DELAY_MS=1000` and
  `LOBOLE_TEST_REGEN_DELAY_MS=400` (every executed feature sleeps), a heavy
  feature inserted before five existing ones. A second connection pings
  every 20 ms from the call to the landing; the longest gap stays under
  `heavy::kOffFrameS` (on main today it is over 2 s: five features × 400 ms
  in the reap). A responsiveness check, skipped with its reason on a busy
  host ([tests that time things](../ui/testing.md#tests-that-time-things)).
  The parked call answers with the part whole (`regen.ok`, no `unbuilt`).
- **Saving while building** (same smoke): `save_project` while the forced
  build runs; after the landing the part's `geometry/index.json` carries
  the landed tip's hash, and a fresh instance's `open_project` answers
  `rebuilt_parts: 0`. With an edit between the save and the landing, no
  blob is written.
- **The bench** ([the workloads](../performance/README.md#the-workloads)):
  `open/rebuild/<fixture>` times only until `open_project` answers, which
  is before any build lands, so it cannot see this. A new row,
  `open/settled/<fixture>`, has the same setup and times the open until no
  `feature` job remains, with `feature_jobs` and `longest_hold_ms` (the
  longest gap between a second connection's 20 ms pings) as phases; it
  asserts every part ends with no `regen.unbuilt`. The car becomes the
  `fs_ev` fixture in `--set big` (`generators/fs_ev/build.py`, saving
  `car.lob`), the measured case: its longest hold goes from the 30 s stall
  to the figure recorded in long-operations.md beside the fan grill's.
- The existing `[heavy]` cases, `heavy_feature_smoke.py`, and the GUI's
  `direct/a_heavy_delete_face_builds_off_the_frame`,
  `direct/cancelling_a_heavy_delete_undoes_it` and
  `direct/cancelling_a_rebuild_leaves_it_not_built` pass unchanged;
  `tools/ci-local.sh --tsan` names any shape the worker still
  shares with the frame.
