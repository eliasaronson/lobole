# The Python SDK

`lobole.sdk` (`python/lobole/sdk.py`) is what generators and agent scripts
build parts with. It has two layers, and the split is the design.

```python
from lobole.sdk import connect

app = connect()                         # the one announced instance, or port=
part = app.part("piston")               # create a part tab (create=False opens one)
bore = part.param("bore", 86)           # a variable, and a Param that knows it
body = part.cylinder("Top", d="bore", height=40)  # a Body: a sketch + extrude
part.fillet(body.edges(circular=True), r=2)
seat = part.frame("wrist_pin", body.faces(kind="cylinder")[0])
part.check()                            # raises on any broken feature
# pi * 43^2 * 40, less the two 2 mm rims: raises ExpectationFailed on a miss
app.check_expect(volume_mm3=231893.2, tolerance_pct=0.05, part=part.id)
```

`connect()` with no port attaches to the one instance in the registry and
refuses, listing them, when there are several or none. It warns when the
instance's binary has been rebuilt since it started (`ping`'s
`binary_replaced`).

## The generated layer

The RPC surface is not written by hand. At connect time `App` reads
`describe {all: true}` (the whole surface, [rpc.md](rpc.md#describe)) and
every documented method becomes an attribute:
`app.add_feature(...)`, `app.contact_report(...)`, `app.frame(...)`. Keyword
arguments are checked against the row's parameter list before the round
trip, and a wrong one is refused naming the keys the method does take
(`set_settings`, the one free-form method, checks its own). Methods with a
[typed contract](rpc.md#typed-contracts) are validated against the
`request_schema` `describe` publishes, so a wrong type or enum is refused
client-side with the same diagnostic the server would give, without the
round trip. Enums are on `app.enums`, read from the app. A new RPC is
callable the day it lands, a renamed one fails by name, and the client
cannot drift from the server.

- `_timeout=` (seconds) on any generated call, for the ones that run for
  minutes (a large STEP import, a study).
- A trailing underscore reaches a parameter that is a Python keyword:
  `add_motion_study(from_=0, to=360)`.
- `app.call(method, **params)` is the raw escape hatch; `app.methods()` and
  `app.help(method)` list and describe. `help` is the same lookup as the
  plain client's and the MCP server's for a method
  (`lobole.client.method_help`); the documents and worked examples the MCP
  server's `help` also serves are `lobole.mcp`'s ([mcp.md](mcp.md#served-documents)).
- `app.transaction()` / `part.batch()` is a context manager over the `batch`
  RPC ([rpc.md](rpc.md#batch)); handles returned inside it are `$ref`s. On
  `App` it is `transaction` because `app.batch` is the generated RPC. Both
  take `expect=` and `rollback_on=` ('regen', 'expect' or 'both': the batch
  undoes itself on a feature it broke or a missed `expect`, raising
  `BatchRolledBack`; [rpc.md](rpc.md#a-batch-that-undoes-itself)).

`sdk_smoke` gates the split: every documented method is reachable, nothing
hand-written on `App` shadows a generated one, the enums are read rather than
copied, and no constraint-kind string is hard-coded in the module.

### Typed stubs

For a type checker, the contracted RPCs are typed: `python/lobole/rpc.py`
is generated from the result structs and typed `MethodDoc` rows by
`tools/generate_rpc_contracts.py` (checked in; `rpc_contracts_generated` fails
when it is stale) and holds a `TypedDict` of each method's parameters, a shared
`TypedDict` per C++ result struct (`Receipt`, `Digest`, `RegenSummary`,
`PartEdit`, `RouteRow`, `StateFeature`, `Done`, …, plus `<MethodTitle>Result`
aliases where names differ; [typed results](rpc.md#typed-results)), and an
`RpcSurface` class with one method per RPC, returning its result struct's type. `App` inherits it under `TYPE_CHECKING` only, so
mypy sees `app.add_mate(a=..., b=..., derive="sideways")`, a string
`rotation_deg` or a missing `a` as an error while the runtime surface stays
the generated one. A key that is a Python keyword is typed with its
trailing underscore (`async_`), as it is passed. A vocabulary
(`@mate_types`) is typed `str`: its values are the running app's, which the
runtime check enforces. A feature spec can be annotated as its type's
`TypedDict` (`ExtrudeSpec`, …, [typed feature specs](rpc.md#typed-feature-specs))
and is then checked field by field; a plain dict still passes.

The package ships `py.typed`, so its signatures are part of its API: the
hand-written layer annotates what each public function returns (a `Body`, a
`list[Face]`, a typed answer such as `MassPropertiesResult`).
`inspection_typing_gate` type-checks a valid script and one seeded with
errors against the stubs, and the whole `lobole` package with mypy, from
outside the checkout as an installed copy is read.

## Errors

Everything the package raises is a `lobole.LoboleError`, in one hierarchy
(`python/lobole/errors.py`):

```
LoboleError
├── ConnectionLost      the connection went (also a ConnectionError); .sent
├── CallTimedOut        no answer in time; the app is still on it (a TimeoutError)
├── Refused             the call was not done, and nothing changed
│   ├── MissingArgument, UnknownArgument, InvalidArgument
│   ├── StaleRevision, StaleSnapshot, BudgetExceeded
│   ├── DeviceLost      the device was lost and a rebuild could not save it
│   ├── DoesNotFit      a feature's size does not build; .fits_mm/.fits_deg does
│   ├── BatchFailed     a batch's call failed, so it rolled back; .call, .method, .failures
│   ├── BatchRolledBack a batch with rollback_on undid itself; .failed, .checks
│   └── InternalError   the handler fell over; rolled back all the same
├── NonFiniteError      the call ran, and its answer held NaN/inf
├── ExpectationFailed   the call ran, and missed what its `expect` stated
├── RegenFailed         the call ran, and left a feature failed (raise_for_regen)
└── SdkError            misuse the SDK caught without asking the app
```

A `Refused` carries the server's [structured diagnostic](rpc.md#structured-errors)
as `.diagnostic` and its fields as attributes (`.code`, `.path`, `.param`,
`.expected`, `.observed`, `.accepted`, `.call`). The class is chosen by
`code`; a code with no class here — a newer app's, or a method's own such as
`unknown_part` — is a plain `Refused`, so catching the base still catches
it. A typed contract's client-side refusal raises the same class with the
same diagnostic the app would have sent, so a caller cannot tell which side
refused (`rpc_contracts_smoke` holds the two equal). `SdkError` is never the
app's: a keyword renamed to carry its unit, a handle used against another
document.

The two transport errors say what is known, because the one thing a caller
must not do with either is guess:

- **`CallTimedOut`**: no answer within the call's `timeout`
  (`Client.request(..., timeout=s)`, or the connection's). The app is still
  running the call and will finish it, so sending it again applies it
  twice; the message says so, and points at `background_jobs`, a longer
  `timeout`, or `async` where the method takes it. The connection stays
  open, because closing it is what the app reads as the caller leaving (a
  check or a solve without `outlive_client` is cancelled then); the late
  answer is skipped by the next call, whose id it does not carry. The
  client reads through its own buffer rather than `socket.makefile`, whose
  file refuses every read after one timed out.
- **`ConnectionLost`**: `.sent` is false when the connection was found
  closed before the call was written (the app restarted, or dropped an idle
  connection): nothing reached the app, and the next call opens a new
  connection. True when it went while the app had the call: whether it was
  applied is not known, and the message says to compare `get_state`'s
  revision before sending it again.

`ExpectationFailed` is a batch's or `check_expect`'s [`expect`](rpc.md#expect)
missing: `.checks` the judged numbers, `.misses` the sentences, `.result`
the answer. A batch is applied when it raises, as one undo step -- unless
it was sent with `rollback_on='expect'` (or `'both'`), when the miss undoes
it and raises `BatchRolledBack` instead: a `Refused`, the document as it
was, `.checks` the same numbers and `.failed` the regen rows of any feature
the batch broke ([rpc.md](rpc.md#a-batch-that-undoes-itself)).

`RegenFailed` is a mutating call that ran and left a feature unable to
stand: its `regen` says `ok: false`. Nothing raises it by itself --
a failed feature is an answer, not a refusal -- but
`lobole.raise_for_regen(result, what)` does, naming each failed feature
and why, with `.failed` the regen's rows and `.result` the answer. It is
what a generator's check is (`generators/_lib.py check`), so a broken
feature arrives as an error a caller can catch rather than as
`SystemExit`. The change is in the document; `undo` takes it back.

A `Refused` keeps its meaning: nothing changed. `client_transport_smoke`
holds the three cases against a stand-in server that counts what it is
sent; `requirements_smoke` holds the timeout against the app, with a check
held longer than its caller waits.

## The hand-written layer

Only what `describe` cannot express:

- **References, not numbers.** `Face`, `Edge`, `Frame`, `Plane`, `Body`
  carry `.center`, `.axis`, `.normal`, `.radius`, `.plane()`, `.ref` (and a
  planar face its `.inside_point` and `.inset`, an edge `.smooth`). A
  position stays an object; it is never a float the caller reads off
  `list_elements` and types back in. `body.faces(kind=, normal=, radius=,
  where=)` and `body.edges(kind=, circular=, radius=, tol=)` filter;
  `face(...)` / `edge(...)` demand exactly one match and refuse otherwise.
  `circular=True` means circle or arc, because the kernel may split a hole's
  rim into arcs; `tol` is a real tolerance in millimetres (0.05 by default).
- **Faces by what made them.** A feature call hands back the feature: a new
  body's `.feature`, and a `Feature` from a cut, a join, `hole`, `fillet`,
  `chamfer` and `pattern` (it still reads like the response dict, `h["id"]`).
  Its faces are asked of the app by name, not guessed from geometry:
  `pocket.floor()`, `pocket.walls(entity=)`, `extrude.end_cap()`,
  `hole.bores()`, `fillet.faces()`, `feature.faces(role=)`. `body.faces()`
  and `part.faces()` take `made_by=` (a Feature, id or name), `role=`,
  `entity=` and `via=` (a Derived feature; `made_by` then names a feature of
  the source part, `source.feature("Crenel")`); `part.faces()` also takes
  `configuration=`, asking of the part as it is in that configuration (what
  a placement or a job part in it is made of). A question with no answer
  raises with the app's why ("made side x4 -- none end_cap"). Every `Face`
  and `Edge` carries `made_by` and `role`, an `Edge` the names of the
  `faces` it joins, and `edges(between=(a, b))` keeps the ones joining a
  face of `a` to one of `b` -- a slab's top edge is
  `edges(between=(slab.end_cap(), slab.walls()))`
  ([toponaming](../modeling/toponaming.md)).
- **Plane arithmetic.** `Plane.xy(z)`, `.xz(y)`, `.yz(x)`, a face's
  `.plane()`, `plane.uv(world_point)` and `plane.world(u, v)`. Sketch UV is
  measured from the plane origin: `world = origin + u*U + v*V`. The sketch
  plane's V axis is normal x U, which is why `Plane.xz` has a normal of −Y.
  See [the principal planes](#the-principal-planes) for each helper's axes
  and `flip=True`.
  `plane.json()` is the `{origin, normal, uAxis}` a raw feature dict takes,
  so a script on the plain client uses the same planes.
- **Handles to ids.** `ref_of(x)` is the id an RPC takes for a handle (a
  `Body` gives the feature that made it), a response dict or a batch `$ref`,
  for building a raw feature dict around SDK handles. `app.parts()` and
  `app.assemblies()` list the tabs of that kind (`list_parts` lists every
  tab, drawings included); `app.part(name, create=False)` opens one.
- **Compositions** of several RPCs: `revolve_profile`, `bolt_circle`,
  `polyline`, `slot`, `polygon`, `arc_through`, `project`, `pattern`,
  `fillet(edges=...)`, `hole`, `thread` (whose `Thread.mill(setup)` adds a
  CAM thread mill driven by it,
  [operations](../cam/operations.md#thread-mill)), and a sketch builder that
  constrains (`concentric=`, driven by a variable) rather than placing by
  number, and places text labels (`text(s, at, height, font=)`,
  [sketching](../sketching/README.md#text)).
- **Assembly verbs that mate by frame name, point, or contact**: `asm.place`,
  `fasten`, `revolute`, `slider`, `cylindrical`, `planar`, `ball`, `gear`,
  `chain`, `rack`, `screw`, `cam`, `contact`, `motion`, `bolt`,
  `occ.at(x, y, z, *, toward=...)` as a mate connector resolving the
  nearest named face within 0.1 mm in assembly coordinates (while `route`
  still accepts `occ.at(x, y, z, name=, radius_mm=)` for points),
  `asm.join(a, b=None, *, kind="weld", weld=None, all=False, per_body=False,
  dry_run=False, ...)` joining touching parts or sets (or fastened mates
  with `derive="twist"`), and `asm.check()`, which raises on a floating
  occurrence, a clash or a near miss.
- **`part.check(solids=)`** — raises on any errored feature, prints
  warnings, and optionally requires a solid count.
- **Feature templates** ([templates](../modeling/templates.md)):
  `part.save_template(name, features, literals=[{feature, path, param}],
  rename={variable: param}, replace=)` saves features of the part to the
  project's library, and `part.template(name, on, {param: value})` places
  an instance -- a `Param` value keeps its formula -- returning a `Feature`
  whose `.features` are the features it expanded into, each asked for its
  faces like any.
- **Requirements** ([requirements](../requirements/README.md)):
  `app.require(name, measure, at_most= | at_least= | within=(lo, hi),
  source=, rule=)` states one, or edits the one of that name (so a generator
  re-run states the same set); `app.report(name, value= | passed= | error=,
  by=, inputs=, values=, detail=, unit=, version=, rule=, source=, at_most= |
  at_least= | within=)` states and records a `reported` requirement in one
  call (`inputs` accepts SDK handles such as `Part`, `Asm`, `Param`, and
  study dicts/pairs); `with app.reporting(by=, version=):` reads every
  row's `current_input_hash` in one `list_requirements` on entry -- before
  the values are computed, so inputs that move meanwhile make the report
  `stale_revision` -- and sends collected `app.report(...)` calls as one
  `report_evidence` batch on exit. Outside such a block `report` needs
  `input_hash=`, read first with `app.input_hash_of(name)`. A requirement of
  that name the app measures (any kind but `reported`) is refused, never
  turned into a script's pass.
  `app.verify_requirements()` checks them as a job, waits, and raises naming
  every one that is not `pass` (stale, unresolved and unchecked included), or
  returns the rows with `raise_on_failure=False`. `app.sweep({name: (min, max)},
  from_requirements=, **options)` runs a
  [design sweep](../requirements/README.md#design-sweep) as a job (each end
  a number or an expression; `options` are `design_sweep`'s), waits, and
  returns `design_sweep_result`'s answer, raising when it failed or was
  cancelled. `app.search({name: (min, max) | [values...]}, max_evaluations=,
  budget_s=, **options)` runs
  [optimize](../requirements/README.md#optimize) as a job and returns
  `optimize_result`'s answer (named `search` so `app.optimize(...)` keeps
  direct access to the RPC).

Rules the hand-written layer follows: every method is a composition of
documented RPCs and never sends a field the RPC does not have; every method
returns what it made (a Body, or a `Feature` that reads like the response
dict); a default with a unit is derived from what it acts
on (CLAUDE.md, "Defaults"). A coordinate, a radius (a circle's or an
arc's) or a spline pole given as a string or a `Param` rides on the entity as
its `*_expr` field and the document evaluates it, so there is no second
expression language in the client.

### The principal planes

A positive extrude distance runs along the sketch plane's normal. Each
helper takes `flip=True` for the same plane facing the other way, so a
feature on the far side of a part extrudes a positive distance instead of a
negative one. Because V is normal x U, reversing the normal must reverse U or
V as well; the vertical planes keep V pointing up (world +Z), so a flipped
one is the sketch seen from behind, mirrored left to right:

| helper | normal | U | V |
|---|---|---|---|
| `Plane.xy(z)` | +Z | +X | +Y |
| `Plane.xy(z, flip=True)` | −Z | +X | −Y |
| `Plane.xz(y)` | −Y | +X | +Z |
| `Plane.xz(y, flip=True)` | +Y | −X | +Z |
| `Plane.yz(x)` | +X | +Y | +Z |
| `Plane.yz(x, flip=True)` | −X | −Y | +Z |

Place sketch geometry with `plane.uv(world_point)` rather than by reading the
table, and the mirroring never reaches the caller. `sdk_smoke` extrudes on
each flipped plane and checks the solid lands on the far side.

A `Plane` is numbers: a sketch drawn on `Plane.xy(28.7)` stays at 28.7 when
the part's top moves. `part.sketch(on=...)` attaches it instead, and the
document re-resolves it at every regeneration: `on=<Face>` (`face_ref`, the
face's own frame: origin its centroid, U its X, asked with `face.frame()`),
`on=<Frame>` that this part made (`plane_ref`, the frame's XY plane, X as U
-- an explicit frame whose origin is a `Param` is a plane placed by a
variable) and `on=<DatumPlane>`. `check_literals` reports a world-placed
sketch over a face ([literals](../variables/README.md#literals-that-should-be-expressions));
the pan/tilt head's `common.plane` is the Frame form of the table above
(generators/pantilt/common.py).

### Opening a part is a choice

`app.part(name)` creates the part. When a tab of that name already exists it
opens it only if this `App` object created it (a script switching back to a
part it built earlier); any other is refused, naming the two ways to say what
is meant:

- `app.part(name, create=False)` opens an existing part, and refuses when
  there is none — for a script that reads or edits a part it did not build.
- `app.part(name, reuse=True)` opens the part if it exists and creates it if
  not. It opens the part AS IT STANDS: features the script adds go after the
  ones already there, so a builder run twice leaves two builds in the part.
  Rebuilding a part in place is
  [generator-owned components](#generator-owned-components)' job (the new
  build is staged and swapped in), or delete the part first.

`app.assembly(name, ...)` follows the same rule. A slot id (`app.part(7)`)
and `app.part()` with no name always open. The rule exists because a pump
generator building into an engine project wrote its camshaft into the
engine's `camshaft` tab: the name matched, and the SDK opened it without
saying so. `new_project` and `open_project` forget which tabs the client
created, since ids are per project.

### Parameters carry their expression

`part.param(name, value)` and `app.param(...)` (project scope) declare a
document variable and return a `Param`: a `float` that also carries `.expr`,
so arithmetic between Params composes the expression. `L - 18` is
`Param(92.0, "(arm_len - 18)")`, and passed to a feature it lands as the
number plus its `*_expr`, so the document receives the formula rather than
the answer and the dimension stays adjustable after the run.
`part.params(table)` / `app.params(table)` declare a whole dimension table at
once and return `{name: Param}`; an entry may name any declared before it.
Where the document cannot hold an expression a Param behaves as its number.
A sketch's `rect()` and `centered_rect()` given a Param corner are drawn as
four lines whose endpoints carry it, since the app's rectangle has no
expression fields: as a rectangle, the pan/tilt yoke's base kept a 1.5 kg
camera's size while its screw holes, drawn as points, followed a heavier
one out through its end. A `slot()` along u or v keeps Param centres and
width the same way (an oblique one is refused: its sides would need the
Params' trigonometry), and a pattern's `count` given as a Param goes as
its `count_expr`, the circular step as 360 over it (`sdk_smoke` checks
the shapes). `param_smoke` builds a part from Param arithmetic, nudges a variable, and
asserts exactly the expected fields of the saved document move.

### Reads do not switch tabs

`Part.state()`, `bodies()`, a body's faces and edges, `Element.frame()` and
`volume()` pass `part=` to the read RPCs and never activate the tab
([rpc.md](rpc.md#reads-name-their-part)). Writes activate their part first.
`App` caches which tab is active to skip a round trip; any call that can move
the tab (`add_part`, `create_drawing`, `set_active_part`, …) drops the cache,
and `app.active()` asks the app.

### Angles name their unit

Every hand-written angle keyword ends `_deg`: `revolve(angle_deg=)`,
`revolve_profile(angle_deg=)`, `pattern(step_deg=)`,
`bolt_circle(start_deg=)`, `polygon(rotate_deg=)`, `frame(rotate_deg=)`. The
unit-less spellings (`angle=`, `rotate=`, `start_angle=`) are refused, naming
the replacement (the `_renamed` decorator), never guessed at: the app's own
guard only catches a radians value over a full turn, so a 5-degree value read
as radians would pass as 286 degrees.

- `pattern(step_deg=None)` defaults to `360 / count`, spreading the copies
  evenly round a full turn (the step is per copy, so 360 would stack every
  copy on the original).
- `Sketch.constrain(value=Param)` sends the number and the Param's
  expression, so the constraint follows the variable. An `angle`
  constraint's `value` is radians while an expression evaluates in degrees,
  so a Param there is refused, naming `value_deg=`.

`sdk_smoke` enforces it with a signature scan — every public SDK function
whose parameter names an angle (`angle`, `rotate`, `tilt`, `phase`, …) must
end `_deg` or `_rad` — the SDK-side twin of `rpc_units_gate`.

### Frame-to-frame mates default to `flipped=False`

`add_mate`'s own `flipped` defaults to true: two connectors meet with their
normals opposed, which is right for two touching faces and wrong for two
designed frames. Left at the RPC default, frame-to-frame mates all solve and
turn parts end for end about their own axes. So the SDK's mate verbs pass
`flipped=False` when both connectors are frames, keep the RPC default for
face anchors, and leave alone any call that says `flipped` or `derive`
itself.

### One part, placed as several

`asm.place(piece, configuration="rook", material="wood_walnut")` places a
part in one of its configurations and a material other than its own
([per placement](../assemblies/README.md#configurations-per-placement)):
one piece part is every rank of a chess set, in both woods, and the BOM has
a line per configuration and material.

### Reaching into a sub-assembly

`asm.place(sub, flexible=True, configuration="Full load")` places a
[flexible sub-assembly](../assemblies/README.md#flexible-sub-assemblies).
`occ.inner(id)` is an occurrence inside it (its id in the sub-assembly): a
mate side `(occ.inner(k), "flange")` carries the `inner_path`, `.frame()`
reads it where it stands, and `asm.bolt(rim, occ.inner(k))` fits a fastener
to a rim on that leaf. `occ.mate(m)` is one of its mates, `{path, mate}`:
`gear`, `chain`, `rack`, `cam` and `motion` take it wherever they take a mate.

### Joints by their holes

A joint's holes are drawn once and copied
([hole patterns](../modeling/holes-and-threads.md#hole-patterns)):
`part.hole_pattern(face, points=[(u, v), ...], thread="M5",
drill="normal")` draws the layout on a flat face or a Frame and drills it
through (the Hole is `.hole`); `panel.copy_pattern(tab_pattern, face,
origin=(u, v), rotation_deg=a, drill="normal")` is the mating part's copy,
kept up like a Derived. In the assembly `asm.fasten_by_pattern([((tab,
tab_pattern), (panel, panel_pattern))])` places the panel by its holes
([pattern mates](../assemblies/README.md#pattern-mates)) and
`asm.fill_pattern(panel, panel_pattern, nut="iso4032")` puts a fastener in
every hole ([fasteners in a pattern](../assemblies/README.md#fasteners-in-a-pattern)).
A Param or an expression string is refused where these take plain numbers.

## Measurement snapshots

`body.snapshot(circular=, fields=, max_elements=)` (or the typed
`app.inspection.geometry_snapshot(part_id=, body=, ...)`) captures a frozen
record of a body's edges in one RPC. Reading `edge.center`, `edge.radius`,
`edge.length_mm`, `edge.midpoint` or `edge.ref` then costs no RPC.

- Coordinates are **part space**, lengths mm. A circle's or arc's `center` is
  its centre, not a point on the rim. Unrequested fields and inapplicable
  radii are `None` in the SDK and absent on the wire. `ref` returns a fresh
  dict.
- A snapshot needs a stable `part_id` and an explicit body index; it never
  switches tabs and does not take a slot index. Its revision (`session`,
  `part_id`, `instance`, `version`) is invalidated by reopening, replacing or
  regenerating the part — conservatively, even a regeneration that reused
  cached geometry. Moving an occurrence does not change part-space
  coordinates.
- `snapshot.validate()` is one RPC that raises `stale_snapshot`; it is a
  point-in-time check, not a lock, and references taken from a snapshot are
  resolved against the then-current document when passed to a modelling
  call. `snapshot.refresh()` returns a new snapshot of the same body index.
- `max_elements` (default 2000, at most 10000) bounds the edges scanned,
  including those the `circular` filter excludes; a larger body is refused
  with `budget_exceeded`, never answered partially.
- The existing `Edge.center` stays a live query.

- A write can be guarded by the snapshot it was built from:
  `expect_revision=snapshot.revision.as_dict()` on `add_feature`,
  `modify_feature`, `delete_feature`, `set_material` or a `batch` refuses it
  with `stale_revision` if the part has moved since, and the answer carries
  the new `revision` to guard the next write with
  ([rpc.md](rpc.md#the-revision-guard)). `get_state()["revision"]` is the
  same revision without a snapshot.

Faces, world space and pagination are not covered
([../roadmap.md](../roadmap.md#6-the-agent-interface)).

## Validation stages

`python/lobole/validation.py`:

```python
from lobole.validation import validate
report = validate(app, stage="preview")
report = validate(app, stage="local", assembly=rig)
report = validate(app, stage="full", assembly=rig)
report.current(app)          # re-checks the session revision
```

- **preview** — every part has valid B-Reps, no feature errors, at least one
  body, no stale derived parts, and no unresolved occurrence references.
- **local** — preview plus the exact standing clash sweep over the whole
  visible assembly (`interference mode=exact`). It does not narrow to the
  changed part's neighbours.
- **full** — local plus every motion study defined on the assembly. Each must
  be set to exact collision checks; a study that is not is refused rather
  than run weaker. No study at all is `not_checked`, not accepted. A study
  covers its samples, not the continuous trajectory.

A report separates `geometry`, `standing` and `motion`, each `passed`,
`failed`, `incomplete`, `not_checked` or `stale`; only a passing full stage
sets `accepted`. The report is bound to `validation_revision` (every model
tab's revision plus unresolved references); `report.current(app)` marks it
`stale` if anything changed since. The stages activate each part in turn, so
run them on your own instance. Hidden or suppressed occurrences are outside
the sweep. A project with a construction-only part (no bodies) fails the
preview stage.

`validate` is a gate a script passes or does not; to be told what is wrong
with a model, and what matters most, ask
[`check_model`](../inspect/README.md#checking-a-whole-model). `validate` keeps
its own calls, because it promises what `check_model` does not: every part of
the project whether placed or not, a complete sweep or a refusal (never a
`partial` answer at a deadline), results reused by revision, and the raw
evidence handed back.

The motion tool window's Preview and Validate runs are the GUI side of the
motion stage; they are described with motion studies in docs/assemblies/.

## Generator-owned components

`python/lobole/components.py` rebuilds one generator-made part in place,
keeping its part id, feature ids and occurrences:

```python
from lobole.components import claim, plan

part = build_housing(app)
claim(part, namespace="my-generator", key="housing", fingerprint=inputs_hash)

with plan(app, namespace="my-generator", key="housing",
          fingerprint=new_inputs_hash, builder=build_housing) as change:
    print(change.report)       # the target is still unchanged
    housing = change.apply()   # one undoable change
```

- The fingerprint must cover every input and dependency of the builder; when
  it matches the stored one, the builder is skipped entirely.
- Ownership (`namespace`, `key`, `fingerprint`, a recipe hash) is saved in the
  part document. An existing part is owned only by an explicit `claim`,
  never by a matching name; a part a human has edited since it was generated
  is `modified` and is refused.
- A changed component is built into a disposable staging part. Feature ids
  are matched by (type, name, ordinal among duplicates), so a builder must
  keep those stable. `update_component` validates the staging geometry,
  solves copies of every dependent assembly, and checks both revisions again
  on apply. Apply and undo reuse the staged geometry (`geometry_reused`).
- Refused: retiring an existing feature, parts carrying assets,
  configurations, studies or a rollback, and mismatched document units.
  Leaving the `with` block deletes the staging part, including after a
  failure.
- The builder proxy is an adapter for trusted generator code, not a sandbox.

`component_update_smoke` gates it.

## Staged pipelines

`python/lobole/stages.py` turns a multi-stage generator (or a single-script
generator as a one-stage pipeline) into a deterministic build graph that caches
per stage, tracks watched Python modules, adopts saved study results by input
hash, and records structured receipts:

```python
from lobole.stages import Pipeline

p = Pipeline("my_part", out="scratch/my_part")

@p.stage("body", saves="stages/body.lob", params=lambda: {"w": 80})
def build_body(st):
    part = st.app.part("Bar")
    part.activate()
    ...
    st.check(st.app.check_geometry, name="body geometry")

@p.stage("study", after=("body",), saves="my_part.lob")
def run(st):
    st.app.open_project(path=str(st.saved("body")))
    row = st.study("Bend")
    st.data["max_disp"] = st.reading(row, "max_displacement_mm.value")

if __name__ == "__main__":
    p.main()
```

Stages can be Python functions (`@p.stage(...)`) or standalone scripts
(`p.stage("name", script="build_x.py", ...)` running in a child process and
reading `stages.current()`), both bounded optionally by `cap_s` seconds.
A script stage runs in a session of its own, so that `cap_s` stops all of
it, and dies with the pipeline that started it: killing a build.py takes
its stage and the stage's own children with it (the kernel's parent-death
signal on Linux, a watch of the parent's pid everywhere;
`tests/stages_parent_test.py`).

- **Freshness and skipping.** Each stage hashes its `after` dependencies, its
  canonical JSON `params`, every Python module it imported and file it read
  under the pipeline directory or `roots=` (excluding `out`), the projects
  under `out` it opened and wrote, and a disk stamp of its saved project:
  [what a stage is keyed on](#what-a-stage-is-keyed-on). Unchanged stages
  are skipped (`ran: "reused"`); if a stage rebuilds because a module
  changed and yields the exact same `input_hashes()["project"]`, it records
  `ran: "rebuilt, unchanged"` and unchanged downstream stages stay skipped.
- **Where module names start.** A module is named relative to the git
  checkout holding the pipeline, else to the pipeline directory. A `.git`
  counts only when git would take it for a repository (a directory with a
  `HEAD`, or a worktree's `.git` file): a sandbox mounts an empty one at
  `/tmp/.git` for each command it runs, and taken for a checkout it renamed
  every module of a pipeline under `/tmp` between two runs, so a fresh
  stage read as stale with its modules `missing`.
- **What a stage hands on.** A stage that saves a project hands the stages
  after it that project's input hash (`outputs.project`). One that saves
  none (`saves=None`: numbers read off a project another stage saved) hands
  on the SHA-256 of its receipt's `data` (`outputs.data`): what it computed
  is its output, so a rerun that computed the same data is `rebuilt,
  unchanged` and the stages after it stay skipped, and one that computed
  different data reruns them. Keep timings out of such a stage's `data`
  (they are in `steps`), or every rerun moves it.
- **Stages without the app.** `app=False` on a `script=` stage that saves
  nothing runs it without connecting to the app (a stage that only reads
  other stages' receipts); any use of `st.app` there is refused by name.
- **A failure stops what follows it.** When a stage fails, every selected
  stage after it (directly or not) is not run, and each gets a failed
  receipt (`ran: "skipped"`) whose failure names the stage that failed and
  its first failure, so a reader of that receipt sees why, and the next run
  runs it. `--keep-going` still runs the stages that do not depend on it.
- **What failed last runs first.** A stage whose last run failed runs as
  early as its `after` allows (it, and what it waits for, before the
  stages that need not precede it): what failed last time is what most
  likely fails again, and found first it costs the time of what it waits
  for, not of every stage declared before it.
- **Pure-Python work shared across stages.** `st.code_memo(name, fn)` runs
  a module-level function of no arguments (a layout, a search: Python that
  asks no app) once for the whole pipeline. On a miss it runs in a clean
  child process under the module trace and its value is pickled to
  `<out>/memos/code/<name>.pickle` beside its keys: every module it
  imported, every data file it read through `load_json`, every other file
  it opened there (other stages' receipts), each keyed as a stage keys it
  ([what a stage is keyed on](#what-a-stage-is-keyed-on)). Any stage
  answers from it while each key is unchanged, and takes the memo's keys
  as its own, exactly as if it had computed the value itself. `--recompute`
  and `--check` compute it again.
- **Modes.** By default, studies do not solve (`st.study()` / `st.motion()`
  return `how: "reused"` if an input-hash match exists, else `"unchecked"`, and
  `st.reading()` returns `"unchecked"`). `--studies` solves missing or moved
  studies (after calling `adopt_results` on the previous saved project once the
  geometry is built); `--recompute` forces every study and `st.memo()` to run
  again; `--check` opens each saved project and recomputes every study in place,
  failing if any study is reused.
- **Receipts and failures.** Every stage writes `<out>/<stage>.json`
  (`lobole.stage-receipt/1`) and rolls its `standing` in `core/Receipt.h` words
  (`failed`, `unverified`, `provisional`, `verified`) across `claims`,
  `requirements`, `studies`, `steps`, and `failures`. An RPC `ResponseObserver`
  in `lobole.client` records any broken `regen` or caught `Refused` directly
  into the active stage's `failures`, failing its receipt, exit code, and next
  run's freshness. The pipeline writes `<out>/<name>.json` and ends
  `<out>/<name>.log` with `done` or `failed`.
- **What a step cost.** `with st.step(name):` records the step's
  `wall_s`, the CPU the app spent in it (`app_cpu_s`, every thread, read
  from `/proc` for the pid `ping` names), this script's own (`py_cpu_s`)
  and the host's one-minute `load` as it began. A step that took longer
  on a loaded machine with the same CPU did the same work; one whose CPU
  grew does more.
- **Saved once built.** A stage's project is saved once no heavy feature
  builds off the frame (`background_jobs` holds no `feature` job): saved
  while one builds, the part holds no baked geometry for it, and the next
  stage to open or import it builds it again
  ([heavy features](../ui/long-operations.md#heavy-features)).
- **A copied output directory is still fresh.** A receipt names its saved
  project relative to `<out>` (`output_file.path`, `outputs.saves`), and the
  project's stamp is its files' names, sizes and modification times, which
  `rsync -a` and `cp -a` keep. So `<out>` copied to another checkout (a
  worktree's scratch) reuses every stage whose inputs there are the same. A
  receipt written before the paths were relative is judged by its files and
  rewritten with the relative path when it is reused.
- **CLI.** `--port`, `--only`, `--from`, `--skip`, `--force`, `--studies`,
  `--recompute`, `--check`, `--dry-run`, `--keep-going`; `LOBOLE_SCRATCH` moves
  relative `scratch/` outputs. Unknown stage names are refused naming what
  exists. `--dry-run` prints each stage `fresh` or `stale (why)`, and a
  fresh stage after a stale one `fresh, unless <stage> hand(s) on a new
  output`: it runs only if that stage's rerun moves its output, so the
  lines name an edit's whole possible scope.

`stages_smoke` gates it, and `stages_keys` (no app) the keys below.

### What a stage is keyed on

A stage reruns when something its result could depend on moved, and only
then; a key finer than a file is what keeps an edit from rerunning every
stage that imports the file it is in.

- **A Python module: its syntax tree, by the functions that ran.** The
  key is the module's AST without docstrings (comments are not in it),
  with the body of every function that did not run in the stage left out
  (`py:`; the qualified names that ran are the receipt's `inputs.ran`).
  What ran is recorded with `sys.monitoring`, one `PY_START` per code
  object, disabled after its first call, so it costs nothing measurable.
  Module-level code, a class body, a decorator or a default argument runs
  where the def does and always counts; so does a docstring the stage reads
  as data (`f.__doc__` in any of its modules keys every `f`'s docstring).
- **A module-level constant: where something keyed reads it.** A
  module-level `NAME = value` whose value only computes (no call but a
  builtin constructor or `math`/`numpy`/`os.path`) and that nothing else
  binds (no second assignment, no `global` rebinding it) is its own unit:
  it is in the key only when code in the key reads it -- the module's own
  module-level code, a body that ran, another constant that is in, or
  another of the stage's modules through `alias.NAME` or `from m import
  NAME` (or `getattr(alias, "NAME")`). The modules' keys are taken together
  for that; a function's own local of an alias's name is not the alias. A
  module used as a value (passed, `getattr` by a name not written out, its
  `__dict__`) has every constant read, as does one whose code calls
  `globals()`, and every module does once any of them uses `eval` or
  `exec`. So `SPRING_MODEL_OVER` edited reruns the stages whose code reads
  it, not every stage that imports the module. Why that is enough: what a stage
  does is decided by the code that ran, the data it read and its
  upstream inputs; a body that did not run can start running only after
  one of those changed, which reruns the stage anyway. A stage that forks
  or starts a Python child process (a pool) cannot see what ran there, so
  its modules are keyed whole (`pyall:`), as is a module the stage only
  read as text.
- **A data file read through `stages.load_json`: the values read.** Inside
  a stage, `load_json(path)` hands out a dict that records what is read of
  it, by key path (`inputs.reads`): a value (`d[k]` of a number, a string
  or a list), a dict's key set (iteration, `len`, `in`, a missing key), or
  a whole subtree when it is compared, printed, copied, pickled or
  changed. An edit to a value nothing read leaves the stage fresh, and
  `--dry-run` names the first key path that moved
  (`module:fs_hardpoints.json [PICKUPS.front.left.uca_front]`). A raw
  `open()` of the same file keys the whole file. Outside a stage it is
  `json.load`.
- **Any other file: its bytes**, as is a receipt's key from before these
  kinds.
- **The projects it opened and wrote: their content.** `lobole.client`'s
  request hook shows the stage every path under `out` it hands the app.
  What it saves, exports or renders is an output (`outputs.files`), what it
  opens or imports an input (`inputs.files`), each with a digest of its
  files' bytes (`content_digest`: `.git` left out, and in a JSON file the
  keys a save writes about when and how long, `checked_at` and `seconds`,
  so the same model saved twice has one digest). Freshness re-checks both:
  a project changed since its stage wrote it reruns that stage
  (`output:<path> (changed since it was written)`), and one that differs
  from what a stage read reruns the reader (`file:<path> (changed since
  read)`), even when the stage upstream handed on the same input hash. A
  file a stage reads and then rewrites is its output. The digests are
  cached in `<out>/.content-digests.json` by the files' stat (size, times,
  inode).
