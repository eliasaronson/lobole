# Routing: hoses, cables, harnesses and hard lines in an assembly

## The problem

Nothing in the app knows that a hose runs between two parts. A generator
that needs one computes its points in Python, from where it has placed the
parts, and builds a `Curve3D bent_path` plus a `Pipe` in a part of its own
(`generators/fs_ev/fs_systems.py` `Design.route` and `hose`,
`stage_systems.py` `build_body`). The car has about 30 such runs: 7 brake
lines, 4 brake hoses, 10 coolant hoses, about 11 cables. That has three
costs:

- **A run does not follow its ends.** Its points are numbers written at
  build time. Move a clip, re-pose the suspension or change a hardpoint and
  the hose stays where it was. design-realism.md asks for a hose "routed from
  the port's own face, so it follows the port when the part moves". Today
  only a generator re-run can do that.
- **The checks are re-implemented per run, in Python.** `fs_brakes.hose_check`
  and `fs_systems.coolant_hose_checks` each pose the corner by hand
  (`H.solve_pose`), measure the span between the ends, and fit an arc to get
  a bend radius. Neither check sees the hose's real shape. The phase cables
  and the LV loom are not checked over travel and lock at all
  (docs/plans/formula-student-ev.md item 9).
- **Nothing reads a length off a run.** The BOM has no length column. A
  cable's diameter does not depend on the wires inside it. A hose's cut
  length is whatever the generator rounded up to.

A route makes the run an object of the assembly, like a mate. Its ends and
clips are frames on parts, reached through occurrences. It is solved after
the mates, so it follows them. Its output is an ordinary solid in an
ordinary part, so the BOM, mass, clash, drawings, renders and STEP read it
with no changes.

## What a route is

### The object

A `Route` is an assembly-level object in `AssemblyDocument`
(`src/core/Occurrence.h`). It sits beside `Joint` and `Mate`, in the same
id space, with `GetRoutes/AddRoute/RemoveRoute/FindRouteById`, and it is
snapshotted by assembly undo like everything else there. It holds:

- **`kind`**: `hose`, `cable` or `rigid`.
  - `rigid` (a hard brake line, a fuel line, a bent tube) is built
    line-arc-line.
  - `hose` and `cable` are built as a smooth curve ([The path](#the-path)).
  - `hose` is hollow (an OD and a wall).
  - `cable` is a solid rod whose diameter comes from its wires once it has
    any.
- **`nodes`**: each node has a stable id within the route and an optional
  name, and is one of three things:
  - **a stop**: a `Connector` (`occurrenceId`, `innerPath`,
    `anchor.frameId`), the same struct a mate uses, so it reaches into
    sub-assemblies and resolves through `assembly::ConnectorLocalFrame`
    with no new code. The route passes through the frame's origin along
    its Z.
  - **a via point**: `{occurrenceId, innerPath, point}`, a point in that
    occurrence's part coordinates with no direction. It rides on the
    occurrence the way `motionvalue::Point` does. A hard line's corners are
    via points on the frame; a hose's waypoint around a damper is one on
    the damper's body.
  - **a breakout**: a via point where the route branches
    ([Branching](#branching-one-route-is-one-tree)).
- **`segments`**: pairs of node ids. When there are none, the route is the
  chain of nodes in order, which is the common case: a hose or a brake line.
  R1 saves no `segments` (every route is a chain); R3 adds the key with
  the tree.
- **The section**: a **route type** from the library
  ([Route types](#route-types-a-library-like-materials)), or a custom
  section stated in full:
  - `od` and `wall` (mm, expressions like a mate's `offset`); a cable's
    `od` is computed from its wires once it has some.
  - `material`.
  - `min_bend_radius`: mm, or a multiple of the diameter. A custom section
    without one is refused, whatever its kind; nothing assumes a radius.
  - `former_radius`: rigid only, the bender's former.
- **`length`**: `slack_pct` (the run is that much longer than its taut
  shape) or `fixed_mm` (a cut length that does not change when the ends
  move). Fixed length is what makes a motion check mean anything: a hose
  is cut once, and only its shape changes from pose to pose.
- **`wires`** (from R3; see [Wires](#wires-bundles-and-the-bom)).
- **`partId`**: the slot of the part it writes ([The solid](#the-solid)).
- **Transient** (cleared and re-stamped on every solve, never saved, the
  way a mate's error is): `error`, and the solved curve per segment.

`kind` is refused when it is not one of the three, naming the three. A
`rigid` route with a breakout, a hose with no wall, and a segment list that
is not a tree are all refused at the call, naming what is wrong.

### Route types: a library like materials

Every commercial router takes a run's section from a catalogue entry
chosen before routing, not from numbers typed on each route: Creo's spool
(diameter, minimum bend radius, mass per length; no cable routes without
one), SolidWorks' cable and wire library, NX's and CATIA's stock. We do
the same, beside the material library (`src/cad/CADMaterials.h`):

- A **route type** is a named entry: `kind`, `od_mm`, `wall_mm` (hose and
  rigid), `min_bend_radius_mm` or `min_bend_ratio`, `kg_per_m`, `material`,
  `colour`, and for rigid `former_radius_mm`. A wire type (R3) adds its
  gauge and insulation. A sleeve type (R3) carries the ratio a bundle's bend
  radius takes: a bundle bends no tighter than the larger of its wires' own
  minimum and the sleeve's ratio × the bundle diameter.
- The built-in entries are the common ones with a datasheet behind each
  (brake hose, AN-6/8/10 hose, silicone coolant hose sizes, 3/16" and
  4.75 mm brake tube, FLRY/TXL wire gauges, a split loom sleeve). Each
  says whether its numbers were read off that sheet (`verified`). R1
  carries the brake tube, the brake hose and four Samco silicone sizes
  (docs/assemblies/routing.md#route-types); the AN-6/8/10 hoses wait for a
  datasheet that was not found, and the wire and sleeve entries for R3. A project
  adds its own in `project.json`, as it does materials; a project entry must
  state a bend radius or ratio and is refused without.
- A route names a type (`type:'brake_hose_3mm'`), or states a custom section
  in full. A type name not in the library is refused, naming the near ones.
- `list_route_types {kind?, fits_bore_mm?}` lists them; `fits_bore_mm` is
  what the GUI's drag uses.

### Route points live on parts as Frames

A route point is the frame mates already anchor to: a `Frame` feature
(`src/core/features/FrameFeature.h`), named, derived from the geometry
(`FromElement` on a barb's cylinder or a clip's bore), and moving with the
part when the part changes. No new feature is needed. What a route also
wants to know about the frame goes in one optional block on `Frame`:

```
route: { bore_mm, stub_mm?, internal_mm? }
```

| field | meaning |
|---|---|
| `bore_mm` | the hole the run passes through: a clip's bore, a gland's seal, a barb's OD for a hose |
| `stub_mm` | the straight the run keeps out of the frame before it may bend (SolidWorks' connection-point stub, Creo's entry port). Unset, it is 1.5 × the run's diameter: a default derived from what it acts on, as CLAUDE.md requires |
| `internal_mm` | length inside a connector, added to a wire's cut length (Creo's `INTERNAL_LEN`) |

- **Any Frame can be a stop.** One without the block has no fit check, and
  the route's report says that its fit is unchecked rather than passing it.
- **Where a stop sits decides what it does.** At an end of the tree it is a
  port: the run leaves along +Z. In the middle it is a clip: the run passes
  through with the frame's Z as its tangent, in either sense, taking the
  sense that turns least.
- **A bought or standard clip carries its frame like any part does.**
  - A P-clamp from the standard library gets a `Frame` on its bore with the
    block, in the same feature list that builds it.
  - A bought clip's STEP gets one Frame added on its imported bore
    (`FromElement` on a cylindrical face), as a mate on an imported face
    already does (docs/assemblies/README.md#a-mate-on-an-imported-face).

This is SolidWorks' route point (a clip's pass-through axis) and connection
point (a port's direction plus stub) as one thing. The difference between
the two is position in the tree, not a type to choose.

### The path

Each segment is solved on its own between two node frames: a position, plus
a tangent wherever the node has one.

- **The ends and their tangents.**
  - A stop's end of a segment starts at the end of its stub. The stub's
    straight is part of the run.
  - A via point or breakout gets the tangent that its neighbours give it in
    the same tree: the Catmull-Rom direction (next - previous) for a node
    with two neighbours. That makes a hose through a via point smooth, not
    kinked.
  - A free end (a branch leaving a breakout) is chosen by the solve below.

- **`rigid`: line-arc-line.** The corners are the stubs' ends and the via
  points. A stub's corner stands out by the stub PLUS the bend's tangent
  length, so the straight out of the frame is the stub itself; a via point
  at an end is the end. The path is built by the bent-path builder that tube members
  already use (`BendPathWire`, `src/core/features/CurveFeature.cpp`), on
  `former_radius`. So a hard line has a bend table (angle, former, straight
  before, roll) for free, and it is refused by the same checks:
  - a straight too short for its bends;
  - a path that doubles back;
  - collinear points read by `atan2` as one straight.

  A clip on a rigid line does not drive the path: it is checked to sit on a
  straight, with its axis along it (`clip_off_straight`).

- **`hose`/`cable`: one cubic Hermite span per segment.**
  - The end positions and tangent directions are fixed. The two tangent
    magnitudes `(ma, mb)` are the only unknowns.
  - The span is the member of that two-parameter family that bends least:
    it minimises `∫κ² ds` (bending energy, the elastica's measure) subject
    to its length.
  - **Taut** (`slack_pct` = 0) is the unconstrained minimum.
  - **Slack or fixed length** is the minimum on the curve
    `L(ma, mb) = target`. That is a one-dimensional search along the
    constraint, bracketed and solved by golden section, each step
    integrating κ² and L by 32-point Gauss quadrature.
  - With a slack percentage, the whole route's taut length times
    `1 + slack` is shared between segments in proportion to their taut
    lengths.
  - When the energy minimum bends tighter than `min_bend_radius`, the
    search takes the point on the same constraint whose smallest radius is
    largest. When even that is too tight, the route is BUILT and its
    `bend_radius` check fails with the place and the radius. It is not an
    error: a hose that is too short is a design finding, not a broken
    feature. This is how all four commercial systems treat a minimum
    radius: they check it and report it.
  - A **fixed length shorter than the run can reach** (the taut length at
    this pose) is reported as `does_not_reach` with the shortfall. At the
    route's own build pose that is an error. At a motion pose it is a
    check row.

  Why this family and not a rod model:
  - It is closed-form to evaluate, so it costs microseconds per segment.
  - It is exact at the ends.
  - It converts to an exact B-spline, a cubic Bezier per span, which OCC
    sweeps.
  - It answers every check, and it is the shape a vendor's geometric mode
    draws.
  - A Cosserat or elastica-with-gravity solve (CATIA FLEX, IPS) would be a
    different solver behind the same interface, if a real hose ever proves
    the Hermite shape wrong.

- **Tests that pin the algorithm** (`tests/test_route_path.cpp`, `[route]`):
  - Two coaxial facing ports give a straight line, with κ = 0 and length =
    distance.
  - Two antiparallel ports a distance d apart make a U whose smallest
    radius is within 5 % of d/2.
  - Mirror-symmetric inputs give a mirror-symmetric curve.
  - Slack 0 equals taut.
  - `fixed_mm` is met to 0.01 mm.
  - Moving one end 1 mm moves the curve continuously (no branch jump in the
    search).
  - The rigid cases are `test_curve3d.cpp`'s bent-path cases, driven
    through a route.

### Branching: one route is one tree

A harness is one route whose segments form a tree. A single hose is the
degenerate tree, a chain.

- **A breakout** is a node with three or more segments. Its position is a
  via point on an occurrence (the loom's tie-down on the frame), and its
  trunk tangent is Catmull-Rom between its first two segments. Every
  further segment leaves it with a free tangent chosen by the energy
  minimum.
- **Cycles are refused**, and so is a route split into disconnected
  pieces.

Why a tree and not one object per harness branch:

- A wire's path from its `from` to its `to` must be unique, or its length
  and every segment's bundle are not defined. A tree gives exactly that,
  and a graph with a loop does not (Creo warns against closed networks for
  this reason, and its flattening cannot lay one out).
- The thing that is built, priced, labelled and laid on a nail-board is
  the whole loom.
- A tree is also what the flattened drawing walks (R6).

Separate routes stay separate objects: a coolant hose and the cable beside
it are two routes, and a tee in a coolant line is a fitting part with three
ports and three routes.

### The solid

The assembly document has no features of its own, and an assembly-level
feature that writes geometry into it is listed as not built for that reason
(docs/assemblies/README.md#not-built). So a route writes a PART, the way
`add_fastener` does (`src/ui/FastenerActions.cpp` `AddFastener`).

1. **The part.** At `add_route` the app creates a part slot named after the
   route, in a `Routes` folder (`ui::kRoutesFolder`,
   `src/ui/RouteActions.h`). It places one occurrence of it, `fixed`, at
   identity in the assembly's frame, and the route records the slot as
   `partId`. Each segment is a `Curve3D` plus a `Pipe` body:
   - a rigid route: one `bent_path` through all its corners, end to end
     (its via points are corners, not segment ends, and a hard line has no
     breakout), so one body;
   - a flexible one: a new kind, **`hermite`**, which stores the span's
     points and scaled tangents and builds the exact piecewise-cubic
     B-spline (`src/core/features/CurveFeature.{h,cpp}`).

   The part is therefore complete on its own: it opens, exports, draws and
   weighs with no assembly present.
2. **Ownership.** The part carries a route stamp `{assembly slot, route id}`
   next to `Document::Generator()` (`src/core/Document.h`).
   - A direct edit of a route part is refused, naming the route to edit
     instead. Its content is output, as a generated component's is.
   - `remove_route` removes the part and its occurrence too.
   - **A mate to a route part is refused**: the route is placed by its
     stops, as loop mates are outputs (docs/assemblies/solver.md).
3. **Writing it.** After a solve, a route whose input key changed has its
   part's Curve3D parameters rewritten, and the part regenerates.
   - The route part's version is excluded from the stamps that
     `AssemblyPartsStale` compares (`src/ui/AssemblyActions.cpp`). The
     route's own write therefore does not start another solve.
   - A write that would put exactly what the part holds writes nothing, so
     a project opened and solved reads clean; an undo makes a missing
     route part again and deletes an orphaned one.
   - `assembly::SolveCount()` asserts one solve per edit.

### Where the solve runs

- **When.** Routes solve after `assembly::Solve` returns, in
  `ui::SolveActiveAssemblyReport` (`src/ui/AssemblyActions.cpp`), so they
  see the placements after the flexible sub-assemblies collapse and the
  riders seat. The core of it is `route::Solve(const AssemblyDocument&,
  resolvers) -> RouteResult` in a new `src/core/Route.{h,cpp}`. It is pure:
  it reads the occurrences' world transforms, resolves each node, and
  returns the curves and the checks. Nothing in `SolveCore` changes, and an
  assembly with no routes pays one empty loop.
- **Errors.**
  - A route whose stop does not resolve (frame deleted, occurrence
    suppressed) is errored, naming the node. Its part keeps the last good
    geometry and says it is stale. A stop on an occurrence that the active
    configuration suppresses errors the route the same way; a suppressed
    route sits out.
  - Errors are reported where mate errors already are: every assembly RPC
    that answers `errored_mates`/`errored` also answers `errored_routes`
    `[{id, name, error}]`.
  - A part edit or variable edit reaches it through `AttachProjectRegen`
    (`src/remote/RemoteProject.cpp`) as a `regen.assemblies[].failed` row
    with the route as its owner. A mutating call that breaks a route says
    so in its own response (CLAUDE.md "Refuse, don't substitute";
    `tests/regen_honesty_smoke.py` gains a case).

### Wires, bundles and the BOM

From R3 a route carries a wire list, a plain table:

```
wires: [{name, from, to, od_mm, gauge_mm2?, color?, kg_per_m?, part_number?}]
```

- `from` and `to` are end nodes. `od_mm` is the insulated diameter.
- **Each wire's path** is the unique tree path between its ends. Its
  **cut length** is the sum of that path's segment lengths, plus both ends'
  `internal_mm`, plus nothing else. Slack is already in the geometry.
- **A segment's bundle diameter** is `sqrt(Σ od²/fill)`, with `fill` 0.75
  (a route field), and a sleeve's wall when one is declared.
  - The cable's `od` per segment is that bundle diameter, so a loom is
    thick at the trunk and thin at its branches.
  - Its minimum bend radius defaults to `min_bend_ratio × bundle diameter`,
    and `describe` and the report name the ratio. A hose's or rigid line's
    minimum radius has no default: it is the bought hose's datasheet value,
    and a route without one is refused.
- **Mass.** Each segment body takes a `MassOverride{massG}`
  (`src/core/Feature.h`) of Σ (wire kg/m × segment length). It then weighs
  what the copper does, not what a solid rod of PVC would. A wire with no
  `kg_per_m` leaves the body on its material and the report says so.
- **BOM.** `BomRow` gains `lengthMm` (`src/ui/AssemblyActions.h`,
  `src/ui/Bom.cpp`, `bom`/`export_bom`):
  - a hose or rigid route's row carries its cut length;
  - a harness adds one row per (gauge, colour, part number) with the total
    length, which is the spool usage.

  The per-wire cut list is `route_report`'s `wires` table and
  `export_route_cut_list` (CSV: `wire,from,to,gauge_mm2,color,cut_length_mm`),
  the way tube cut lists sit beside the BOM (`src/remote/RemoteTube.cpp`).

### Checks

`route_report {route, study?}` answers each of these, per route and per
segment. Each is a row with `pass`, the worst place (a world point and a
node pair), and the number. Each is also a requirement kind, so a generator
declares them like `clearance` (`src/remote/RemoteRequirements.cpp`):

| check | what |
|---|---|
| `bend_radius` | smallest radius on the solved curve (sampled κ for a span; the former for rigid) vs `min_bend_radius` |
| `fit` | each stop's `bore_mm` against the run's diameter there: larger than the bore fails; unchecked without a bore |
| `clip_spacing` | longest unsupported length between stops along the curve vs `max_unsupported_mm`, when the route declares one |
| `clearance` | nearest distance from the tube to every other body, except the stops' own occurrences within their stub |
| `does_not_reach` | fixed length shorter than taut at a pose |
| `length_change` | over a motion: the taut length's range against the route's length |

**Over a motion** (R4): the check follows `follower::Check`
(`src/core/FollowerCheck.h`).

- It reads a study's stored samples (`motion::Sample::worlds`, `leaves`),
  re-solves the centrelines at each sample at the route's fixed length (or
  its static length under slack), and reports the extreme of each check
  with the pose (t, driver value) where it occurs.
- Clearance per pose uses `collide::Nearest` (`src/core/MeshCollide.h`)
  between a tube mesh swept from the centreline polyline (built directly,
  no OCC) and the other occurrences' meshes from the study's `MeshCache`.
- The route parts are left out of the study's own clash sweep: there they
  would be a fixed solid while their clips move. Their clearance is this
  check's.

This replaces `fs_brakes.hose_check` and `coolant_hose_checks`. Each posed
the corner itself and fitted an arc to a chord. This check measures the
shape that is built, at the poses the study holds.

## RPC, SDK, MCP

The rows go in a new `src/remote/RemoteRouting.cpp`, dispatched like the
other domain modules. Parameters are typed contracts, so unknown keys are
refused before the handler runs, and every unit is in the name
(`tests/rpc_units_gate.py`).

| method | params | flags |
|---|---|---|
| `add_route` | `kind:'hose'\|'cable'\|'rigid', nodes:object[], segments?:int[2][], name?, type?, od_mm?, wall_mm?, od_mm_expr?, min_bend_radius_mm?, min_bend_ratio?, former_radius_mm?, slack_pct?, fixed_length_mm?, material?, max_unsupported_mm?` (R1 takes the rigid subset: no `segments`, `slack_pct`, `fixed_length_mm`, `max_unsupported_mm` or `_expr` keys; they arrive with the step that reads them) | |
| `set_route` | `route, ...` the same fields; `nodes`/`segments` replace whole | |
| `insert_route_node` | `route, node, after?` (a clip dropped on a run: placed by arc length when `after` is absent) | |
| `remove_route` | `route` | |
| `list_routes` | — | |
| `list_route_types` | `kind?, fits_bore_mm?` | |
| `add_route_type` | a project entry: `name, kind, od_mm, wall_mm?, min_bend_radius_mm \| min_bend_ratio, kg_per_m?, material?, colour?, former_radius_mm?` | |
| `set_route_wires` | `route, wires:object[]` | |
| `route_report` | `route?, study?` | Deferrable (with `study`) |
| `export_route_cut_list` | `route, path` | NotInBatch |

- **Node forms.**
  - `{stop: {occurrence, frame, inner_path?}}`: `frame` is a name or id,
    resolved by `datumframe::Find`, as `add_mate` does.
  - `{via: {occurrence, point_mm:[3], inner_path?}}`.
  - Either form takes `name`.
  - A frame that is a DatumPlane or DatumAxis is refused for a stop: the
    run needs a Z it means.
- **A refused call changes nothing.** Every node is resolved and the route
  is solved at the current pose on a copy before the part slot is created
  or the snapshot taken. A route that cannot build at the pose it is made
  in is refused with the reason, as `add_feature` refuses a bent path that
  cannot bend.
- **Answers.** Every route mutation answers the route
  (`RouteJson`: nodes with world positions, segments with `length_mm`,
  `diameter_mm`, `min_radius_mm`, the checks), plus `errored_routes`.
  - `get_state` has no assembly summary (it describes a part), so
    `errored_routes` rides on `solve_assembly` and, beside `errored_mates`,
    on every answer that carries that.
  - `describe` carries the rows.
- **SDK** (`python/lobole/sdk.py`):
  - `Asm.route(kind, *nodes, **section)`, where a node is
    `occ.stop("barb")` or `occ.at(x, y, z)` (`occ.frame` already READS a
    frame where it stands).
  - `Route.wires([...])`, `Route.report(study=...)`.
  - `Part.frame(..., route_bore_mm=..)`.
- **MCP**: no new tool. `help('add_route')` serves the row and
  the new routing page in docs/assemblies.

## GUI

Direct manipulation, not a pick sequence: two-click pick sequences were the
part of the mate tool users could not use.

- **Drag from a port to a port.** With the Route command active
  (`###tb_route`, `src/ui/Commands.cpp`, `src/ui/Toolbar.cpp`), every Frame
  with a route block shows a small glyph at its origin, pointing along Z.
  - Press on one and drag: a taut preview run follows the cursor out of
    that port.
  - Release on another port's glyph: a hose is created between them.
  - The defaults derive from the ports: the type is the library entry of
    that kind whose OD fits the first port's `bore_mm` (the last one used
    when several do), slack 5 %. A port with no bore refuses visibly ("this
    frame has no route bore: set one on the frame"), and so does a bore no
    type fits ("no hose type fits a 9.5 mm bore: add one"), which is what
    the `defaults/*` suite requires. The panel swaps the type afterwards.
  - Releasing anywhere else drops a via point on the body under the
    cursor, and the drag continues from it.
- **A clip joins a run by being dropped on it.** Dragging a clip
  occurrence with the gizmo so that its frame comes within the run's
  diameter of the curve inserts it as a stop at that arc length
  (`insert_route_node`).
- **Moving re-routes, live.** While any occurrence is dragged (`PushOccurrenceLive`, `src/ui/GizmoInput.cpp`),
  the routes that touch it re-solve their centrelines every frame (µs) and
  draw them as an overlay line. The sweep and part rewrite happen at
  release, as the gizmo already solves mates at release.
  - A via point is a handle (`HandleOwner::Route`,
    `src/ui/ViewportHandle.h`) and moves on the surface it lies on.
- **The panel.** A Routes section in `src/ui/OccurrencePanel.cpp`, beside
  Joints, shows:
  - kind, section, length mode;
  - the checks with their status (click one to frame its worst place);
  - the wire table (editable cells, R3).

## Format

Each landing step that moves the format raises `kVersionPending`
(`src/core/io/SerializationInternal.h`), writes `vNEXT`, and adds its row to
docs/versioning/format.md's *Pending changes*.

- **The assembly side.**
  - The assembly envelope gains `routes` (added to `kAssemblyEnvelopeKeys`,
    `src/core/io/Serialization.cpp`).
  - The directory form gains `routes/`, one file per route.
  - `RouteToJson`/`RouteFromJson` go in `src/core/io/SerializeAssembly.cpp`,
    with nodes reusing `ConnectorToJson`, and a field written only when it
    is set.
  - An unknown `kind` throws, naming the three.
- **The part side.**
  - `Frame`'s `route` block (`src/core/io/SerializeFeatures.cpp`).
  - The route stamp on a part document.
  - `Curve3D` kind `hermite`.
- **Goldens.**
  - `tests/golden/assembly/vNEXT-route.json` (R1: a rigid route through a
    via point).
  - `tests/golden/vNEXT-route-port-frame.json` (R1: a part with a port
    frame).
  - `tests/golden/vNEXT-hermite-curve.json` (R2).
  - `tests/golden/assembly/vNEXT-route-wires.json` (R3: a branching loom
    with wires).

## Performance

- **What a solve costs a route.** One key per route: a hash of the route's
  content and each node's resolved world frame (the hash
  `motion::AssemblyInputKey` uses for placements).
  - When the key is unchanged, nothing is solved and nothing is written. A
    mate edit far from every route costs a hash per route.
  - When it has changed, the curve solve is microseconds, and the cost is
    the part regenerating its changed Pipes.
  - Only changed segments are rewritten: a clip moving at one end of a loom
    does not re-sweep the other branches.
- **What is cached.**
  - The solved curves, on the route (transient).
  - The swept bodies, in the route part, as any part's bodies are.
  - The resolved frames, through the existing connector print cache.
- **What invalidates them.**
  - A placement change of a stop's or via point's occurrence.
  - A part edit that moves a frame (its part version, through
    `SubtreeVersions`).
  - A route edit.
  - Undo, through the snapshot and the re-solve that follows.
- **Drags and motion never sweep.** A drag re-solves centrelines only, and
  the sweep comes once at release. A motion check works on centrelines and
  meshes only. `bench.py` gains a workload: the fs_ev car with its routes,
  timed for one suspension mate edit, against the same car without them.

## Steps

Each step lands on its own, with its docs folded into a new
routing page in docs/assemblies (linked from its README), and its tests tagged `[route]`.

1. **R1: route points, the route object, rigid routes.** Landed; what it
   built is docs/assemblies/routing.md, which carries the Known limits.
   - What lands:
     - `Frame`'s route block;
     - the route type library (built-in rigid and hose entries, project
       entries, `list_route_types`, `add_route_type`);
     - `Route` in `AssemblyDocument`, and its serialization;
     - `route::Solve` with the rigid kind on the bent-path builder;
     - the route part, its stamp, its occurrence and the refusals;
     - `add_route`, `set_route`, `remove_route`, `list_routes`;
     - `errored_routes` in assembly answers;
     - the `bend_radius`, `fit` and `clip_off_straight` checks.
   - Verified by:
     - `test_route.cpp`: a route through a moved occurrence follows it; an
       unresolved stop errors and names the node; a mate to a route part is
       refused; one solve per edit.
     - The golden.
     - A `refused_calls_smoke` case.
     - A `regen_honesty_smoke` case: deleting a clip's frame errors the
       route in the delete's own answer.
     - fs_ev's seven brake lines rebuilt as rigid routes on via points on
       the frame, with their cut lengths within 1 mm of today's.
2. **R2: flexible routes.**
   - What lands: the Hermite solve, `slack_pct` and `fixed_length_mm`, the
     `hermite` curve kind, `insert_route_node`, and the `does_not_reach`
     and `clip_spacing` checks.
   - Verified by:
     - `test_route_path.cpp` (the cases above).
     - fs_ev's brake hoses and coolant hoses as routes from their barbs'
       frames (the `hose()` primitive keeps its barbs and clamps but no
       longer computes points). The `T 6.1.8`/`T 7.2` rules read
       `route_report`.
3. **R3: wires, bundles, BOM.**
   - What lands: `set_route_wires`, the tree topology with breakouts, the
     bundle diameter per segment, the wire cut lengths, the mass override,
     `BomRow::lengthMm`, and `export_route_cut_list`.
   - Verified by:
     - A loom fixture in `test_route.cpp`: three branches, wires whose
       lengths are the hand sums.
     - A bundle diameter per segment.
     - A cycle refused.
     - fs_ev's LV trunk and its five branches as one route with a wire
       list, replacing `harness_lengths`' arithmetic.
4. **R4: over a motion.**
   - What lands: `route_report {study}`, clearance per pose,
     `length_change`, and the requirement kinds.
   - Verified by:
     - A test on a slider-crank whose hose must reach at both ends of
       stroke and fails at a shorter fixed length.
     - fs_ev's phase cables, motor hoses and brake hoses run over the
       corner's travel × lock study. This replaces `fs_brakes.hose_check`
       and `coolant_hose_checks`, and closes the systems-in-motion item of
       docs/plans/formula-student-ev.md.
5. **R5: GUI.**
   - What lands: the Route command, port glyphs, the port-to-port drag,
     clip drop, live re-route during a gizmo drag, via handles, and the
     panel section.
   - Verified by GUI tests:
     - `routes/drag_port_to_port_makes_a_hose`;
     - `routes/dropping_a_clip_on_a_hose_inserts_it`;
     - `routes/dragging_a_clip_reroutes_live`;
     - the `defaults/route` case (the defaults from the bore, the visible
       refusal without one).
   - `render_pixel_smoke.py` passes, since the overlay touches
     `RendererSync.cpp`.
6. **R6: the flattened harness drawing.**
   - What lands: a drawing view that lays the tree out at true length from
     a picked root (segments straight, breakout angles fanned), with labels
     on segment lengths and branch names, and the wire table.
   - It waits for a real loom to be built.

## Known limits

These are written into the routing page when R1 lands, so a reader of the
docs meets them, not only a reader of this plan.

- **One geometry, the active configuration's.** A route part holds the
  active configuration's run, so a BOM of another configuration reads the
  active one's lengths. `route_report` and the BOM say which configuration
  a length was taken in. Per-configuration route geometry (a part
  configuration per assembly configuration) waits for a model that needs it.
- **No sag.** The Hermite shape has no gravity, so the clearance below a long
  slack hose is optimistic. The clearance check says so in its own row
  ("without sag") rather than reading as a plain pass.
- **A route inside a placed-many sub-assembly** writes one part shared by
  every placement, which is right while every stop lies inside it. A route
  reaching outside belongs to the parent and is refused in the child,
  naming the parent.
