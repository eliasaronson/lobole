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

Two measurements say where a solver would help. The [rolling-ball
check](../modeling/README.md#the-rolling-ball-check) judges how exact a
success is, and the [blend scoreboard](../modeling/README.md#the-blend-scoreboard)
counts the failures where a blend exists. What they found is below, under
[the gate](#the-gate-and-what-it-measured).

The approach here is an outside one: lay out the blend surfaces ourselves,
and use the kernel only to make surfaces, trim and sew faces, and check the
result. It has been shown to beat a commercial kernel on whole parts and to
lose to it on pairs of blends. So the scoreboard came before any solver. A
solver lands behind OpenCASCADE, as a fallback on its failures only. Its
result is held to a rolling-ball check and is reported as its own.

## Shape of the fix

### The gate, and what it measured

Stage 1 starts only if both of these hold, on the scoreboard's full sweep of
its three sources (`run --full`):

- the target pool's v1 classes (below) are at least a quarter of the pool;
- that share is at least 150 edge sets.

**The second fails, by a factor of five, so stage 1 is not started.** A set
is one set of edges on one body, at all its sizes.

| source | tried | built | exact, of the built | pool, sets | v1, sets |
| --- | --- | --- | --- | --- | --- |
| kernel cases | 204 | 82.4 % | 85.7 % | 31 | 0 |
| action matrix | 44503 | 73.5 % | 63.8 % | 45 | 29 |
| NIST | 13350 | 91.4 % | 75.4 % | 3 | 0 |
| all | 58057 | 77.7 % | 67.0 % | 79 | 29 |

- **29 v1 sets, 37 % of the pool.** Single edges between a cylinder and a
  plane, convex and concave, and one hole's rim. Among them is no edge
  between two planes: OpenCASCADE builds every one that v1 would.
- **The first condition says little.** On the matrix and NIST a blend is
  known to exist only where the closed form decides it, so their pool can
  hold little but v1's own classes. The kernel cases, whose answers come from
  elsewhere, hold none: their 31 are blends that overflow a face, meet across
  one, end in a crowd or lie on freeform supports.
- **The second does not hang on what is unknown.** 8258 failing sets are of
  unknown existence. 7450 of them lie on a surface v1 refuses or run on into
  an edge nobody picked, and 808 are left: 600 overflow a face, 230 have no
  ball at the size on the walk's side, and most of the others end where
  faces crowd or run on tangentially, all of which v1 refuses. 43 stop on
  an end v1 might be taken to cover. With every one of those counted the
  share is 72.
- **Building each contour in turn gains nothing.** Where a whole set fails,
  the set's separate contours built one on another were kept in no row of
  the kernel cases or of NIST's all-edges sets: in each one looked at, a
  contour fails alone too.

What the unknown failures are says where a blend builder would earn its
place: chains that run on past the picked edge (a gear tooth's flank and
tip), then rounds wider than a face they roll on. A plan for those starts
from a different v1. What follows stands for the case that the scoreboard's
pool grows to the gate.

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
- **Worktrees.** At most two, file-disjoint: the spine and surface in one, the corners and assembly in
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
OpenCASCADE builds cannot be removed, stage 1 is shelved. The scoreboard
and the check stay, and the module is not merged. Between
those two results, the scoreboard's remaining pool is written up and the
user decides.

## Files

- `src/core/blend/`, beside `BlendCheck.{h,cpp}`: `Blend.h` (the interface,
  `Covers`, `RollingBall`), `Spine.{h,cpp}`,
  `Surface.{h,cpp}`, `Corner.{h,cpp}`, `Assemble.{h,cpp}`, and its
  `CMakeLists.txt` entry.
- `src/core/features/FilletFeature.{h,cpp}`: the fallback,
  `blend_solver`.
- `src/core/ElementHistory.cpp`: names for a fallback result, through the
  same `EdgeNamer` and fallback passes.
- `src/remote/RemoteModeling.cpp` and its results header (the
  `blend_solver` and verdict fields), `rpc.py`, `rpc-surface.json`.
- `tests/test_blend_solver.cpp` (new), `tests/test_blend_threads.cpp`,
  `tests/test_conventions.cpp`, `tests/CMakeLists.txt`,
  `tests/test_blend_fit_sweep.cpp` and `tools/blend_scoreboard.py` (a row
  says which solver built it), `tests/blend_scoreboard/accepted.json`
  (re-blessed).
- `tools/action_matrix.py` and `tools/kernel_cases.py`
  (each row records `blend_solver`).
- On landing: a section of docs/modeling/README.md beside
  [the size that fits](../modeling/README.md#the-size-that-fits),
  the toponaming page's blend row, docs/known-bugs.md (entries the
  fallback closes), `kernel-cases.md` (regenerated) and `status.json` rows
  that now pass, and the action matrix baseline (re-blessed).

## Verification

- **Closed form first** (`test_blend_solver.cpp`), on the shapes
  `test_blend_check.cpp` holds OpenCASCADE's results to:
  - a box edge, a box's three edges at a corner and all twelve
    (reference/14's Steiner volume and area);
  - a plate's hole rim, a concave step;
  - two crossing cylinders' joint, checked against an independent section
    integration.

  Each is built by the fallback with OpenCASCADE's path skipped. It must
  be `exact`, valid, and of the closed-form volume to 1e-9 relative (the
  spline joint to its approximation tolerance).
- **OpenCASCADE's successes are scored, not changed.** The scoreboard's
  rows hold OpenCASCADE's exact rate. A success that is `off` is a row under
  [the known bug](../known-bugs.md#a-round-along-a-slanted-or-curved-edge-is-not-the-balls),
  not a refusal.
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
