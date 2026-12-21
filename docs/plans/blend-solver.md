# A rolling-ball blend solver where OpenCASCADE's fails

## Problem

Fillets are the kernel area where OpenCASCADE fails us most, and the
numbers say so:

- **The action matrix** ([action matrix](../modeling/README.md#action-matrix))
  tries `edge.fillet` on every sharp edge of its corpus, at 10 % of the least
  of the edge's length and its faces' sizes. The baseline holds 6 331 passes
  and 1 112 refusals (85 %). Of the 1 138 refusals in the last full run, 303
  are tangent edges with nothing to round, which is a correct answer. Most of
  the rest are the builder: 714 "does not fit" where a smaller radius builds,
  64 where no radius builds, 27 where the builder threw while collecting the
  edges, and 26 where the search found a size that builds below one that
  does not. That last group means the failure is not even monotone in the
  radius. The gear, the gear train's wheels, the modelled threads and fuzz/34
  refuse 40 to 60 % of their fillets.
- **The kernel cases** ([kernel cases](../modeling/README.md#kernel-cases))
  carry SolidCraft's and solidcore's answers. That means a blend exists at
  the asked size and another kernel built it. Of the 159 translated
  fillet-only cases, 108 pass. Another 37 are `known: refused`: our builder
  found no blend at the size the case built, and in 29 of them it found a
  smaller one. Another 11 are `volume`, which covers the
  [rolling-ball volume](../known-bugs.md#a-blend-along-a-curved-edge-is-off-its-rolling-ball-volume)
  entry and rows [that are not kernel defects](../modeling/README.md#known-rows-that-are-not-kernel-defects),
  and 3 are `topology`. The refusals are listed under
  [Not built](../modeling/README.md#not-built): a round at its face's width,
  ending against a boss or another blend, a mixed-convexity corner, a
  tube's tee.
- **Five of our OpenCASCADE patches** are in the blend builder or behind
  it (`nix/patches/occt-fillet-*.patch`, the p-curve and error-handler
  patches). Its statics forced
  [one blend at a time](../modeling/README.md#one-blend-at-a-time),
  process-wide.

Everything around the builder already exists: bounds, a size search, a
volume reach, a gap check and a merge beside a split
([the size that fits](../modeling/README.md#the-size-that-fits),
[a blend moves the volume it can](../modeling/README.md#a-blend-moves-the-volume-it-can),
[a blend that leaves a gap is refused](../modeling/README.md#a-blend-that-leaves-a-gap-is-refused)).
All of it makes a failure honest. None of it builds the blend.

There are two further gaps.

- **We do not know which failures are the builder's.** "Does not fit" covers
  two cases: no rolling-ball blend exists at that size, which is a correct
  refusal, or one exists and ChFi3d did not find it. Nothing tells them
  apart.
- **We do not know how exact a success is.** A built round is held to
  validity, a gap check and a volume band 2x wide. Nothing checks that its
  surface is where a ball of radius r rolling on both faces puts it.

The approach here is an outside one: lay out the blend surfaces ourselves,
and use the kernel only to make surfaces, trim and sew faces, and check the
result. It has been shown to beat a commercial kernel on whole parts and to
lose to it on pairs of blends. So this plan measures before it builds. Any
solver lands behind OpenCASCADE, as a fallback on its failures only. Its
result is held to a rolling-ball check and is reported as its own.

## Shape of the fix

### Stage 0: the scoreboard, and the cheap fixes first

**The rolling-ball check** (`blend::Check`, `src/core/blend/BlendCheck.{h,cpp}`).
It judges a built Fillet of radius r on the edges it was asked for, and
answers `exact`, `off` (with the worst deviation and where it is) or
`not_checked` (with why). The check is applied in three ways:

- **Analytic blend faces** are checked by their parameters. Between two
  planes the face is a cylinder of radius r on the line where the two
  planes, offset by r, meet. At a circular rim on a plane it is a torus of
  tube radius r. At three planes it is a sphere of radius r at their offset
  point. The tolerance is 1e-9 relative.
- **Any other blend face** is sampled on a 9 x 9 grid inside the face and
  along its boundary. At each sample p with inward normal n (toward the air
  for a convex round, toward the material for a concave one), the centre
  c = p + r n must lie r from each support surface. The surface is the
  support face's underlying surface, extended, by
  `GeomAPI_ProjectPointOnSurf`. The blend's normal curvature across the
  spine must be 1/r. The tolerance comes from the analytic cases' measured
  floor. It starts at max(1e-6 mm, 1e-6 r) and is never set from a spline
  case.
- **Each contact edge** must be G1 to its support: the normals of blend and
  support agree within 1e-4 rad at the 9 stations the volume reach already
  uses.

A corner patch has no unique rolling-ball shape unless its corner is one of
the analytic ones. Elsewhere it is checked for G1 to every neighbour and
for containment, meaning no sample lies inside the ball of any spine point.
It is reported as `corner: g1_only`.

**The scoreboard** (`tools/blend_scoreboard.py`, driving a hidden C++ test
`[.blend_score]` built from `tests/test_blend_fit_sweep.cpp`). The sweep
already loads directories of BREP bodies and builds edge sets at multiples
of their bounds. The scoreboard reads three sources:

1. **The kernel cases' fillet bodies** before their first blend
   (`tools/kernel_cases.py export-breps`), at the case's own radius and
   edges. Each case's answer says a blend exists.
2. **The action matrix corpus** (`tools/action_matrix.py export-breps`),
   with these edge sets:
   - every sharp edge alone, at 0.1, 0.25, 0.5 and 0.9 times its least
     bound (`fit::BlendBounds`);
   - each pair of edges that share a vertex, the first filleted at r and the
     second as a second Fillet at 2r, then the other way round. These are
     two features, as a user builds them.
3. **The [NIST STEP corpus](../interchange/README.md#the-step-corpus-as-a-test)**,
   exported to BREP by a new `tools/step-bakeoff.py export-breps` and read
   from its cache. It never downloads. Each solid is swept in two ways:
   - every sharp edge alone, as above;
   - every sharp edge at once, at nine sizes from 0.1 % to 2 % of the
     solid's bounding-box diagonal.

For every build the scoreboard records:

- the edge set and its **geometric class**: support surface types,
  convexity, chain or corner kind, and whether a contact curve would leave
  its face;
- whether a rolling-ball blend **exists** at that size. This is known from
  the case's answer, and for the classes stage 1 covers it is decided in
  closed form: each contact curve stays inside its support face, no two
  blends cross other than at a corner the class defines, and no spine
  passes a circle's axis. Otherwise it is `unknown`;
- OpenCASCADE's outcome: built, refused at collect, failed at build,
  invalid, gap, volume or crash. These are the failure kinds `unkept` and
  `EdgeBlendFailure` already tell apart;
- the check's verdict on a success;
- the CPU seconds.

The summary prints these numbers per source and per class:

- **success rate**;
- **exact rate**;
- **the target pool**: builds that failed where a blend exists, by class.
  This is what "better" means.

Its rows are committed as `tests/blend_scoreboard/accepted.json`, one
sorted line per (source, edge set, size). They follow the accepted-results
form of the [kernel cases](../modeling/README.md#kernel-cases): a row that
moves fails, `bless` rewrites them and refuses an unexplained regression.
Each row is assigned to `tune` or `held_out` by a stable hash of its key,
one in three held out. The assignment is fixed in the file and never
re-drawn.

**The cheap fixes, scored before anything is written.**

- **Build in a different order.** Convex edges first and then concave, and
  the reverse. This is built
  ([a mixed Fillet is tried in two passes](../modeling/README.md#a-mixed-fillet-is-tried-in-two-passes));
  here it is only a scoreboard column.
- **Per-contour builds** (`FilletFeature::Execute`). Where the whole set
  fails, each contour that `EdgeBlendContours` reports is built in turn on
  the previous one's result, in contour order. A later stage's edges are
  found by place, as `ChamferStages` finds a chamfer's. This is only tried
  when the contours share no vertex. Where they meet, building in sequence
  makes a different corner from one rolling ball, and that is not what was
  asked. A result is kept only when it passes `unkept` and the
  rolling-ball check.

Each fix ships if, on the held-out rows, it gains and regresses nothing.
Each is a scoreboard row before and after.

**Stage 0's gate.** Stage 1 starts only if both of these hold:

- the target pool's v1 classes (below) are at least a quarter of the pool
  left after the cheap fixes;
- that share is at least 150 edge sets over the three sources.

If the pool is mostly blends overflowing a face or blends meeting across
one, v1 would gain nothing. Then the scoreboard is the deliverable and
this plan stops there.

### Stage 1: a constant-radius rolling-ball solver, v1

A module of its own, `src/core/blend/`, with no ChFi3d in it. It owns:

- **The spine** (`Spine.{h,cpp}`): the curve of ball centres. That is where
  the two supports, offset by r toward the blend, meet. It is closed form
  for plane/plane (a line) and for a plane against a cylinder along its rim
  (a circle). Otherwise it is marched as the intersection of the two
  offset surfaces (`Geom_OffsetSurface`, `GeomAPI_IntSS`). Spines along a
  G1 chain of picked edges are joined.
- **The surface** (`Surface.{h,cpp}`): it is analytic where the spine is a
  line or a circle on analytic supports (`Geom_CylindricalSurface`,
  `Geom_ToroidalSurface`, `Geom_SphericalSurface`). Otherwise the sections
  are circular arcs from the spine point to its two foot points, sampled
  along the spine and approximated by `GeomAPI_PointsToBSplineSurface` to
  a tolerance of a tenth of the check's. The contact curves are the foot
  points' paths. They are given as p-curves on their supports, computed
  ourselves rather than left to the builder.
- **The corners** (`Corner.{h,cpp}`).
- **The assembly** (`Assemble.{h,cpp}`). This works on a topology copy, as
  every blend does
  ([kernel calls build on a copy](../modeling/README.md#kernel-calls-build-on-a-copy-of-the-cached-body)).
  Each support face is split along its contact curves
  (`BRepAlgoAPI_Splitter`), the strip between a contact curve and the
  picked edge is dropped, and the blend faces and corner patches are added.
  The faces are sewn (`BRepBuilderAPI_Sewing`) into a shell and a solid.
  The result goes through `BRepCheck`, then `unkept` (invalid, loose gap,
  tolerance growth, volume reach), then `blend::Check`. Nothing is healed
  past sewing: a result that needs `ShapeFix` to pass is refused.

**What v1 builds.** The supports are planes and cylinders. The radius is
one radius, as the feature has.

- A single edge, or a G1 chain, that is convex or concave throughout. Each
  end runs out on an end face that is a plane or a cylinder, trimmed by
  intersecting the blend surface with it.
- A circular rim between a plane and a coaxial cylinder (a torus), and the
  joint of two cylinders whose axes cross (a spline), as closed contours.
- **Two blended edges meeting at a vertex whose third edge is not
  blended**, with both blends of one convexity: the two blend surfaces are
  trimmed by each other.
- **Three blended edges at a vertex of three planes**, all convex or all
  concave: a spherical patch of radius r at the planes' offset point.

**What v1 refuses**, naming the class (`blend::Covers` answers why):

- a support that is a cone, a sphere, a torus or a spline;
- a contact curve that leaves its support face (a blend overflowing onto a
  neighbour);
- two blends that meet across a face they consume (the transition surface);
- a corner of mixed convexity (the setback patch);
- a corner of four or more edges;
- an edge that is tangent at either end to an edge that is not picked;
- a chamfer.

Each of these is a later stage. The scoreboard's pool decides which comes
first.

### Where it plugs in

The solver is only a fallback, at one place in `FilletFeature::Execute`.
It runs after OpenCASCADE's build has failed or not been kept, as the body
is and as merged beside a split. It runs before the size search, only when
`blend::Covers` accepts the edge set, and never past a
[bound that refuses](../modeling/README.md#bounds-that-refuse). If it builds
and passes every check, its result is kept. If it does not, the refusal is
what it is today, and the failure row says the fallback was tried and why
it gave up. The size search tries the fallback at a candidate where
OpenCASCADE failed and the set is covered. That counts against the
search's budget (`fit::Budget`,
[what a search costs](../modeling/README.md#what-a-search-costs)), so the size the hint names is still the largest that built.

OpenCASCADE stays first. A blend it builds today is built exactly as
before, so a document that opens today opens to the same bodies. Nothing
is saved, so this is not a format change.

**Reported in the response that built it.** The Fillet's row in
`get_state` and in the `add_feature` and `modify_feature` answer carries
`blend_solver: "occ" | "rolling_ball"` and the check's verdict, typed
([typed results](../scripting/rpc.md#typed-results)). `rpc.py` and
`rpc-surface.json` are remade. This is a note, not a warning: the shape is
the one asked for
([refuse, don't substitute](../conventions.md#refuse-dont-substitute)),
and the verdict says how it knows
([a verdict says how it knows](../conventions.md#a-verdict-says-how-it-knows)).

**Names.** Blend faces are `<spine edge>;G<tag>` and support faces keep
their names through `Modified`, exactly as `EdgeBlendNamed` names
OpenCASCADE's
([toponaming](../modeling/toponaming.md#how-each-operation-names-its-output)).
The assembly records its own history: which face came from which spine,
which support each piece was split from. A reference made on a fallback
body therefore resolves on an OpenCASCADE body of the same blend, and the
other way round. Corner patches fall to the fallback passes, as theirs do.

A blend whose radius is not circular is not in v1 or in this plan. That
covers a "smooth overflow" or a radius treated as a target. If it ever
comes, it is a separate stage behind a field the caller sets, and its
result reports its actual shape.

### Determinism, threads, cost

- **Determinism.** Every traversal is in explorer order over
  `TopTools_IndexedMapOfShape`. A `TopTools_MapOfShape` or `DataMap` is
  iterated nowhere, because they hash by `TShape` address. Sampling is
  fixed by count, not by adaptive refinement seeded from a tolerance a
  previous build wrote. The module has no threads of its own.
- **Threads.** The module holds no mutable statics. `test_conventions.cpp`
  fails a non-const `static` in `src/core/blend/`. It does not call
  `BlendFunc_*`, `BRepBlend_*` or `ChFi3d_*`, whose statics are why
  [one blend at a time](../modeling/README.md#one-blend-at-a-time) exists.
  So it builds without the blend lock. Its input is a copy, and every
  boolean-like call (the splitter) is non-destructive.
- **Cost.** The fallback spends at most three times the CPU the failed
  OpenCASCADE build spent, at least 0.5 s, through the same stop the size
  search uses. A covered set of under 20 edges is expected well inside
  that. A run that hits the stop refuses as a failure does, saying it ran
  out of time.

### How agents build it

- **The fitness function is the scoreboard's `tune` rows.** An agent sees
  those numbers. The `held_out` rows are run only by the lead, at each
  merge, and their numbers go in the merge's message.
- **General rules only.** `src/core/blend/` contains no case id, no body
  name and no constant without its derivation in a comment. A rule added
  to pass one row has to say what geometric fact it is. Review rejects the
  rest.
- **Worktrees.** One worktree for stage 0. Stage 1 uses at most two,
  file-disjoint: the spine and surface in one, the corners and assembly in
  the other, behind an interface fixed first in `src/core/blend/Blend.h`.
  They merge serially with `tools/merge-branch.sh`
  ([the development loop](../architecture.md#the-development-loop)).
- **During stage 1** the fallback is reached only with
  `LOBOLE_BLEND_FALLBACK=1`, which the scoreboard, the kernel cases and
  the matrix runs set. It is not a user setting, and it is removed when
  stage 1 lands. After that the fallback always runs, so the same document
  builds the same body on every machine.

### The stop rule

Stage 1 lands, and the next class is planned, if all of the following hold
on the `held_out` rows:

- the fallback builds at least half of the target pool's v1-class rows;
- every fallback build is `exact`;
- no row OpenCASCADE builds changes;
- the held-out gain is at least two-thirds of the tuned gain. If it is
  less, the rules fit the data, not the geometry;
- the action matrix's `edge.fillet` refusals fall by at least 100;
- the costs below hold.

If the gain is under a quarter of the v1 pool, or any regression on a row
OpenCASCADE builds cannot be removed, stage 1 is shelved. The scoreboard,
the check and the cheap fixes stay, and the module is not merged. Between
those two results, the scoreboard's remaining pool is written up and the
user decides.

## Files

- `src/core/blend/` (new): `Blend.h` (the interface, `Covers`,
  `RollingBall`), `BlendCheck.{h,cpp}`, `Spine.{h,cpp}`,
  `Surface.{h,cpp}`, `Corner.{h,cpp}`, `Assemble.{h,cpp}`, and its
  `CMakeLists.txt` entry.
- `src/core/features/FilletFeature.{h,cpp}`: the per-contour build, the
  fallback, `blend_solver`.
- `src/core/ElementHistory.cpp`: names for a fallback result, through the
  same `EdgeNamer` and fallback passes.
- `src/remote/RemoteModeling.cpp` and its results header (the
  `blend_solver` and verdict fields), `rpc.py`, `rpc-surface.json`.
- `tests/test_blend_fit_sweep.cpp` (the `[.blend_score]` sweep),
  `tests/test_blend_check.cpp` (new), `tests/test_blend_solver.cpp` (new),
  `tests/test_blend_threads.cpp`, `tests/test_conventions.cpp`,
  `tests/blend_scoreboard/accepted.json` (new), `tests/CMakeLists.txt`.
- `tools/blend_scoreboard.py` (new), `tools/step-bakeoff.py`
  (`export-breps`), `tools/action_matrix.py` and `tools/kernel_cases.py`
  (each row records `blend_solver`).
- On landing: a section of docs/modeling/README.md beside
  [the size that fits](../modeling/README.md#the-size-that-fits),
  the toponaming page's blend row, docs/known-bugs.md (entries the
  fallback closes), `kernel-cases.md` (regenerated) and `status.json` rows
  that now pass, and the action matrix baseline (re-blessed).

## Verification

- **Closed form first** (`test_blend_check.cpp`, `test_blend_solver.cpp`):
  - a box edge, a box's three edges at a corner and all twelve
    (reference/14's Steiner volume and area);
  - a plate's hole rim, a concave step;
  - two crossing cylinders' joint, checked against an independent section
    integration.

  Each is built by the fallback with OpenCASCADE's path skipped. It must
  be `exact`, valid, and of the closed-form volume to 1e-9 relative (the
  spline joint to its approximation tolerance). The check itself fails
  each planted error: a cylinder of radius 1.001 r, an axis moved by 1e-4
  mm, a contact edge kinked by 1e-3 rad.
- **OpenCASCADE's successes are scored, not changed.** The scoreboard's
  exact rate for OpenCASCADE is recorded once. A success that is `off` is
  a row under the rolling-ball known-bugs entry, not a refusal.
- **Before and after, on held-out rows**: success rate, exact rate and
  target pool by class, for the three sources, in the merge message.
- **No regression where OpenCASCADE builds**:
  - every `pass` kernel case and every matrix `edge.fillet` pass stays one
    with `blend_solver: "occ"`;
  - every reference part's and golden's bodies are byte-identical in
    serialised BREP before and after;
  - a fallback that builds a `known: refused` kernel case turns its row to
    `pass` by hand, with the entry closed.
- **The action matrix** `-C action_matrix` with the fallback, and its
  `--determinism` run: the refusals that became passes are listed and
  re-blessed. A pass whose body fails `check_geometry`'s deep check is a
  finding.
- **Determinism**: every scoreboard success of the fallback is built in two
  fresh processes, the second over the rows in reverse order. The
  serialised BREPs must be byte-identical.
- **Threads**: `test_blend_threads.cpp` gains a fallback case, six threads
  released together at 48 sizes, each equal to its size built alone,
  without the blend lock.
- **Cost** ([tests that time things](../ui/testing.md#tests-that-time-things)):
  a COST check that the fallback spends within its budget on the scoreboard's
  slowest covered row. The scoreboard prints CPU per build by solver, and a
  matrix `--profile` before and after says what the fallback adds to a sweep.
  A target missed is investigated, not raised.
- **Through the RPC**: `regen_honesty_smoke` and `refused_calls_smoke` gain
  a fallback Fillet: the response names `rolling_ball`, a save and reopen
  gives the same body, and a refused one changes nothing.
