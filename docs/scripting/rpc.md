# The remote RPC server

`lobole --remote <port>` serves newline-delimited JSON-RPC over TCP:

```
request:   {"id": 1, "method": "add_feature", "params": {...}}\n
response:  {"id": 1, "result": {...}}\n
refusal:   {"id": 1, "error": "...", "diagnostic"?: {...}}\n
```

Instances, modes and clients are in [README.md](README.md). This page is the
server's contract: how a method is found, what its response carries, and what
a refusal must say.

## Dispatch

`RemoteSession.cpp` owns the socket: one listening socket bound in `Start`,
one reader thread per connection (up to eight), all feeding one queue.
`ProcessPending` (`RemoteUiActions.cpp`) drains the queue on the main thread,
once per frame in the GUI and once per tick headless, so a handler always
runs against a coherent document. Screenshots, `render_sheet` and UI actions
span frames; while one is in flight every later request waits behind it.
A CAM request whose passes are not cut yet, a drawing request whose
views are projecting (either mode), and an exact
`interference` of two named sides (any mode) are PARKED instead: only
its own connection's later requests wait behind it
([architecture.md](../architecture.md#requests-that-wait)).

`RemoteServer::HandleSemantic` (`RemoteDispatch.cpp`) handles the methods the
server owns (`batch`, `describe`, `ping`, `get_state`, camera, tabs, …) and
then offers the request to each domain module in turn —
`Remote{Modeling,Project,Assembly,Motion,Measure,Contact,PrintFit,Drawings,Configurations,SheetMetal,Tube,Simulation,Cam,Catalog,Requirements,Templates}.cpp`,
each a `HandleXxxRpc(state, [doc], method, params, out) -> bool`. What no
module handles is a UI action (queued on the ImGui Test Engine, one at a
time), a capture, or `unknown method`.

A new RPC goes in its domain module, with a row in that module's `MethodDoc`
table beside the branch.

A line that is not JSON — or that holds a number past a double, `1e400`,
which the parser refuses rather than reading as infinity, or nests deeper
than 256 levels (`kMaxRequestDepth`: a parsed value is copied recursively,
and one line nested 100 000 deep overflowed the reader thread's stack) — is
answered
`{id: null, error: "parse: …"}`: the server cannot know the id. With one
request in flight it is that request's answer, and `lobole/client.py`
raises it as such rather than waiting for its own id. Every message goes out
as one line of valid UTF-8: a string holding bytes that are not (a parse
error quoting what it choked on) is written with U+FFFD in their place, never
left to throw on a reader thread.

## The `MethodDoc` table

One row per method (`src/remote/RemoteHelpers.h`):

| column | meaning |
|---|---|
| `name` | the method literal |
| `doc` | prose: what it does, the units, the traps |
| `params` | accepted top-level keys, comma-separated; `""` for none; `"*"` for a free-form spec the handler reads opaquely. The dispatcher refuses any other key before the handler runs; under `"*"` the handler checks its own. A row may type its keys, and is then a [contract](#typed-contracts) |
| `flags` | what the dispatcher needs to know (below) |
| `returns` | the response's shape in the [result grammar](#typed-results), required for every `list_*`, `get_*` and `check_*` method: the text, or the answer's struct, `remote::Returns<T>()` ([below](#an-answer-is-a-struct)) |
| `since` | the `kApiVersion` it arrived in ([below](#the-api-version)); 1 when left out |
| `area` | its area of [`describe`'s index](#describe), only where it is not its table's; left out otherwise |

The flags are stated only where they differ from the default:

| flag | meaning |
|---|---|
| `NeedsPart` | refuses unless the active tab is a part ("the active document is an assembly, not a part; switch to a part tab") |
| `NotInBatch` | reaches outside the document (a file, the git tree, the window, a tab), or makes an edit no undo history holds, so a batch rollback could not take it back; refused inside `batch` ([what that covers](#batch)) |
| `Deferrable` | its result does not depend on freshly built geometry, so `batch` may defer the regeneration past it |
| `UiAction` | goes on the ImGui queue instead of running here |

The tables are the registry: `describe`, the part gate, the batch rules and
the "is this a known method" check all read them, so there is no second list
to fall out of step. An unknown method has no flags, which is why a typo
falls through to `unknown method` rather than being told to switch tabs.
That refusal (`UnknownMethodError`, the same sentence a call, `describe
{method}` and `help` give) names the close matches, and for a name that
looks like an import (`import_stl`, `import_mesh`, `load_obj`) says which
method reads which file: every 3D format is `import_step`'s, a DXF or SVG
`import_sketch`'s ([interchange](../interchange/README.md#rpcs)).

The rows are kept true by source-scanning gates: `rpc_params_gate` (params vs
the keys the handler reads, both directions), `rpc_returns_gate` (read-only
rows name a non-empty response struct), `rpc_results_gate` (every row
answers its struct), `rpc_units_gate` (a parameter naming a physical quantity
carries a unit suffix such as `_mm` or `_deg`, or its row names the unit),
`rpc_names_gate` (below), and `rpc_gate_smoke` (a `NeedsPart` method touches
the part document, or the test records why it is gated anyway).
`rpc_params_gate` also holds a typed row to its handler
([below](#typed-contracts)).

## `describe`

The whole surface is most of a megabyte, and every new verb grows it, so
`describe` answers it in parts, the way a large CLI's `help` does: a small
index that is always affordable, and the details by area or by name.

- **`describe` with no argument is the index**: `areas`, each with its
  `name`, a one-line `summary`, a `count`, and its `methods` (their names)
  or, for a vocabulary, its `entries`; beside them `app`, `api_version`,
  `document_format_version`, the `inspection_contract` version and hash
  (below), and `next`, which says how to go on.
- **`{area}`** answers that area: its rows, each with its `doc`, `params`
  (or `params_free_form: true`), `requires_part_doc`, `read_only` (it
  changes nothing the instance holds, so a client sends it to an instance
  another tree started: [the registry](README.md#the-instance-registry)),
  `answers_while_building` (it answers while heavy features build instead
  of waiting for them:
  [long operations](../ui/long-operations.md#calls-while-features-build)),
  `returns`, `since`,
  `area`, and a `request_schema` for a method with a
  [contract](#typed-contracts); or, for a vocabulary area, its tables. An
  unknown area is refused naming the areas.
- **`{query}`** ranks the methods and the feature types by how well they
  match its words, and answers the best `limit` of them (default 8, at
  most 25), best first, with `total`, how many matched at all. A method
  row is the `{area}` row plus `signature` and `rank`; a feature type
  comes in `feature_types` with `via: "add_feature"`, its own `fields` and
  `rank`, so `{query: "chamfer"}` finds the type, which no method is named
  after. `rank` is the place in the one ranking the two lists share. When
  nothing matches, `next` says so and points at the index. The ranking is
  [below](#how-a-query-ranks).
- **`{method}`** narrows the answer to that one row, with its `signature`
  and only `app`, `api_version` and `document_format_version` beside it,
  and refuses an unknown name naming the close matches.
- **`{all: true}`** is everything at once: the index, every row and every
  vocabulary. It is for a program that types itself from the surface (the
  SDK at connect time, the gates), not for reading.

One of the four at most; two are refused, and so is `limit` without
`query`.

A row's **`signature`** is its params column as the table writes it
([typed contracts](#typed-contracts)), for example `name:string,
expression:string|number, scope?:'project'|'part', comment?:string`: every
key, whether it is optional, its type and its unit suffix, in one line, so
the next call can be written without asking again. A `@vocabulary` in it
stays a name; its values are in `describe {area: "enums"}`. A free-form row
(`params_free_form`) has none. Only `{query}` and `{method}` rows carry it;
`{all}` has the `request_schema` instead.

### How a query ranks

`src/remote/MethodFind.cpp` ranks, a pure function over the rows
(`AllMethodTables()` and `DocumentIO::FeatureTypes()`), so the SDK, the CLI
and the MCP tool get the same answer and `tests/test_method_find.cpp` tests
it without a dispatcher.

- **Words, not substrings.** Both sides are split on anything that is not
  a letter or a digit (a feature type's CamelCase too) and lower-cased, a
  trailing plural `s` is dropped, and a few stop words ("of", "the", "a",
  "to", ...) are left out. `mate` finds the mates and not `estimate`.
- **Any word scores, more words score more.** Per query word, the best of:
  a word of the name 4 (a prefix of one, four letters or more, 3), a word
  of the first sentence 2, a parameter key (a type's field) or the area 1,
  a word of the rest of the doc 0.5. The exact name adds 100.
- **Best first, and the same every time.** Ties go to the shorter name,
  then the alphabet.
- **Plain words.** A short table (`Spellings()`) lets a query word stand
  for the word the docs use: `center` for `centre`, `color` for `colour`,
  `weight` for `mass`, `bolt`/`screw`/`nut` for `fastener`,
  `picture`/`image` for `screenshot`. The test holds every target to a
  word some row uses.

`test_method_find.cpp` holds a table of questions to the row each must
find in its top three (`center of mass` finds `mass_properties`, `bolt`
`add_fastener`, `chamfer` the `Chamfer` type), and plants a row named after
a query, which must rank first.

The **method areas** come from the [tables](#the-methoddoc-table):
`AllMethodTables` (`src/remote/RemoteDispatch.cpp`) names the area of each
module's table, and a row of another area in it says so in its own last
column (`MethodDoc::area`: the modeling table's sketch rows). So a new
method is in its table's area without a line anywhere else, and a row or
table naming an area `DescribeAreas()` does not have throws `logic_error`
naming it; `tests/test_rpc_contract.cpp` ("every method is in an area")
fails first, and on an area nothing is filed under. The areas, in the
index's order, are `session`, `project`, `io`, `modeling`, `sketch`,
`measure`, `assembly`, `standard_parts`, `bom`, `motion`, `routing`,
`catalog`, `configurations`, `drawings`, `print`, `sheet_metal`, `tubes`,
`studies`, `requirements`, `cam`, `view` and `gui`. An area that outgrows
`mcp_smoke`'s cap is split by what its methods do rather than the cap
raised: `assembly` keeps placements, mates, relations and solving, and its
bought parts (`standard_parts`: fasteners, bearings, rod ends, retaining
rings, hose clamps) and its bill of materials (`bom`: the BOM, part
sources and mass, mass items) are areas of their own, filed by each row's
`area` column.

The **vocabulary areas** publish what an agent otherwise has to guess:
`feature_types` (each feature type with its field list and its typed
`contract`, [below](#typed-feature-specs), and `sketch_entity_types`, each
with its field list), `materials` (`material_slugs`, and `materials`: each
slug's density, modulus, Poisson's ratio, yield and interlayer strength, a
field the library does not know left out) and `enums` (`constraint_kinds`,
`constraint_value_units`, `mate_types`, `relation_kinds`, `joint_kinds`,
`route_kinds`, `route_type_kinds`, `opening_shapes`, `extrude_modes`,
`extrude_end_modes`, `axis_kinds`, `drawing_dim_kinds`, `views`). The
vocabularies come from the same tables the parsers refuse against, so
`describe` cannot list a value the parser rejects. A feature type the
parser accepts but `describe` does not list fails `FeatureFromJson` itself
(`test_serialization.cpp`).

To look something up by what it does, `describe {query}` with the words
of the question; `describe` for the index, then `describe {area}`, to
browse.

### The API version

`describe` publishes `api_version` (`src/remote/ApiVersion.h`), the version
of the RPC surface, independent of the document format's. It is raised when
a public method or one of its parameters is removed or renamed — the changes
that break a caller — and not when one is added: each row carries `since`,
the version it arrived in. `api/rpc-surface.json` is the surface as last
published, and `api_surface_gate` holds the rows to it: a method or a key
that disappears needs `kApiVersion` raised once the surface is released
(`released: true`), and the snapshot refreshed either way
(`tests/api_surface_gate.py --update`), so the next removal has something to
be caught against. Before the first release the version is 1 and is still
being written. The Python package is generated against one version
(`lobole.rpc.API_VERSION`), and `App` warns when the app reports another.

`describe` is the source of truth for the SDK's generated surface and for the
MCP server's `help`. A row that promises something the handler does not do is
worse than a missing row, because an agent trusts it instead of guessing.

## Parameters

- **Strict keys, before anything runs.** `ProcessPending` checks every
  request's top-level keys against the method's row — before parking, before
  the part gate, before the handler, before a UI action or a capture — and
  refuses a key the row does not list with a "did you mean" from an edit
  distance over the row (`UndeclaredParamsError`). A parameter that was
  renamed is refused the same way, the refusal naming what it is called now
  (`RenamedParams`: `export_stl`'s `deflection` is `stl_deflection_mm`) --
  never taken as an alias. `params` that are not an
  object are refused there too. `batch` checks every call's keys the same
  way before the first call runs. The row can carry this because
  `rpc_params_gate` holds it equal to the keys the handler reads; a `"*"`
  row (a free-form spec) is the handler's to check, and `set_settings`
  checks all of its keys before applying any. A method with an inspection
  contract refuses through that first. The refusal is
  [structured](#structured-errors) either way.
- **Typed values, before anything runs.** A method with a
  [contract](#typed-contracts) has its values checked in the same place:
  a missing key, a wrong type, an enum or a range is refused before the
  handler.
  What remains for the handler is a key the row lists that THIS call's path
  did not read (`target` on an op whose depths were typed): `RpcParams`
  still records the keys read, and such a call is refused after the handler
  — and rolled back, below.
- **Strict feature JSON.** `add_feature` / `modify_feature` build the
  feature, serialize it back, and refuse any request key not in the round
  trip or the type's documented fields ("unknown field 'mode' for Fillet"). A
  documented key whose value is the default, and so does not serialize back
  (`units: "mm"`), is accepted.
- **Wrong types.** On a method without a contract, a `json::exception` from
  a handler is reported as a refusal naming the method, what each key it
  was handed actually is, which keys the handler read, and where the
  vocabulary is — never nlohmann's own "type must be string, but is
  boolean".
- **Integers are not narrowed.** A handler reads an integer parameter
  through `remote::IntParam` (`src/remote/RemoteHelpers.h`), which refuses
  what is not a whole number in range and names the value sent: `.get<int>()`
  read 2^64 as INT_MIN ("body index -2147483648 out of range") and wrapped
  2^32 + 1 to body 1. `test_conventions` fails on a bare `.get<int>()` under
  `src/remote/`.
- **Units.** A parameter carrying a physical quantity names its unit
  (`angle_deg`, `tolerance_mm`, `deflection_mm`) or has it stated in its row.
- **Expressions.** A number that can be an expression of the variables
  takes it as `<field>_expr` beside `<field>` (see
  [Numbers that take an expression](#numbers-that-take-an-expression)).
- **Names.** `id` is the id of the thing the method is named after
  (`remove_mate(id)`, `set_occurrence_visible(id)`). `<noun>_id` refers to
  something the method is not about (`set_material(feature_id)`).
  `body_name` names one body as `get_state` lists it (`set_material`,
  `set_appearance`); a name two bodies share is refused naming both.
  `sketch_id` is deliberately narrower than `feature_id`: it says the feature
  must be a Sketch, so passing an extrude fails at the call. A method that
  resolves a feature takes `feature_id` (`delete_feature` and `set_rollback`
  also keep their older `id` / `index`). `rpc_names_gate` holds this.

### Numbers that take an expression

One convention on every method that sets such a number: `<field>` is the
number and `<field>_expr` the expression text beside it
([variables](../variables/README.md#numbers-that-are-expressions)). On a
feature they are keys of the feature JSON (`distance`, `distance_expr`); on
a study they are the method's own parameters (`set_study` `mesh_size_expr`,
`filter_radius_expr`, `volume_fraction_expr`, a participant's or a load
case's `mesh_size_expr` / `weight_expr`, `add_load` `magnitude_expr` /
`force_n_expr` / `torque_nmm_expr`, `add_refinement` `size_expr`).
`ReadExprParam` (`src/core/ExprValue.h`; `remote::ExprParam` marks both
keys read) reads them, so no handler parses its own: a number alone is a
literal and clears an expression the field had; a text that does not parse
is refused, naming the key (a feature spec's too: `add_feature`,
`modify_feature`); whether its names resolve is decided where it is
evaluated. A FILE may hold one that does not parse: it opens, and what
holds it is broken with the parse error. `tools/rpc_params_scan.py` reads an `ExprParam(p, "<field>")`
as both keys, and the method's row lists both.

An **assembly's** methods take theirs the same way, as their own
parameters in the units their keys name (`src/remote/ExprArgs.h`):
`add_mate` / `set_mate` `rotation_deg_expr`, `offset_expr`, `dx_expr`,
`dy_expr`, `rotation_range_deg_expr` (and the other ranges: `[min, max]`
texts, `""` where the range's own number stands) and `cone_deg_expr`;
`add_occurrence` / `set_occurrence_transform` `transform.position_expr`;
`add_relation` / `set_relation` `ratio_expr`, `phase_expr`,
`constant_expr`, `start_deg_expr` (and on add `step_deg_expr` /
`step_mm_expr`, `duration_deg_expr`, `period_deg_expr`, `lift_expr`, a
term's `coefficient_expr`); `add_motion_study` / `set_motion_study`
`from_expr`, `to_expr`, `samples_expr`, `clash_deflection_mm_expr`;
`set_explode_step` `offset_expr`; `set_assembly_sequence`
`allowance_mm_expr` and inside its steps `distance_mm_expr`,
`turn_deg_expr` and a pose value's `rotation_deg_expr` / `offset_mm_expr`;
`set_configuration`'s `mate_overrides` entries `rotation_deg_expr`,
`rotation_expr` (degrees too) and `offset_expr`. Each text is evaluated
over the project's variables when the call arrives, and refused naming
the key when it does not parse or names a variable the project does not
have. An angle's text is in degrees even where the number beside it is
radians (`phase`, `constant`, a held `rotation`). The getters answer
`<field>_expr` beside `<field>` (`list_mates` `rotation_deg_expr`, a
limit's `rotation_range_deg_expr`, `list_relations`, the motion studies,
`get_assembly_sequence`, `list_occurrences`, `list_exploded_views`).

A **part's** methods outside its features take theirs the same way, as
their own parameters, evaluated over the part's variables (then the
project's) when the call arrives: `set_sheet_metal_rules`
`bend_radius_mm_expr`, `k_factor_expr`, `relief_width_mm_expr`,
`relief_depth_mm_expr`; `set_tube_rules` `min_straight_mm_expr`,
`tail_length_mm_expr`, `max_thinning_expr`, `former_radii_mm_expr` (a text
per radius); `set_tolerance` `lower_expr`, `upper_expr`; the sketch
`pattern` `count_expr`, `step_expr`, `center_expr`, `angle_deg_expr`. Their
getters answer the texts (`get_sheet_metal_rules`, `get_tube_rules`,
`list_tolerances`, a sketch's `derived_ops` in `get_state`). When a variable
change leaves one of them unable to stand, the `regen` of that call lists
it under `owners: [{owner, error}]` (and `ok` is false); the owner keeps its
last good values
([variables](../variables/README.md#numbers-that-are-expressions)).

A **CAM job's** and a **drawing's** methods take theirs the same way,
evaluated over the project's variables (`src/remote/ExprArgs.h`): on a
job `add_cam_setup` / `set_cam_setup` `safe_z_expr`, `rotation_a_expr`,
`grip_mm_expr`, `reach_offset_expr`, inside `stock` and `tool` each
number's `_expr`; `add_cam_op` / `set_cam_op` / `cam_derive_op` each
number's (`stepdown_expr`, `index_a_deg_expr` a text per stop, `tabs:
{count_expr, ...}`); `set_job_placement` `pos_expr`, `rot_z_expr`;
`add_job_fixture` / `set_job_fixture` `box_expr`, `pos_expr`, `rot_z_expr`
and the seat's ([CAM](../cam/README.md#numbers-that-are-expressions)). On
a drawing `add_drawing_view` / `set_drawing_view` `scale_expr`,
`position_expr`, `rotation_deg_expr`, the section's `point_expr` and the
detail's `center_expr` / `radius_mm_expr`, and `add_drawing_note`'s
`fcf: {tolerance_mm_expr}`
([drawings](../drawings/README.md#numbers-that-are-expressions)). Their
getters answer the texts (`list_cam_setups`, `list_job_parts`, the fixture
answers, `list_drawing_views`, `list_drawing_notes`), and a variable
change that leaves one unable to stand is in that call's `regen` under
`jobs` or `drawings`.

Two older spellings are kept as aliases, since scripts and the SDK use
them: a STRING where a study's number goes (`mesh_size: "wall / 2"`), and a
sketch dimension's `expr` (`add_constraint`, and the stored key). Giving a
study number both ways at once is refused.

### Reads name their part

The app holds exactly one live part document: a tab's document is moved into
`AppState` when the tab activates and stashed when it leaves. Switching tabs
clears the selection, the hidden-body set, the measure session, simulation
mode and the explode state (`ui::ResetActiveTabUiState`) — on somebody's
running instance, that is their work.

So a read-only RPC takes `part` (a slot name, a stable part id, or a slot
index) and answers about that part without switching: `ResolvePartParam` and
`SubjectPart` in `RemoteHelpers.h`. `get_state`, `list_elements`, `frame`,
`mass_properties`, `measure`, `section`, `query_geometry`, `curve_points`,
`tube_schedule`, `check_fit`, `list_tolerances`, `get_print_process`,
`get_print_settings`, `print_allowance` and the sheet-metal reads
(`get_sheet_metal_rules`, `check_sheet_metal`, `list_bends`, `export_dxf`)
all do; the SDK's read paths pass `part=` and never activate. With `part`,
`get_state`'s tab-wide fields (selection, camera, undo/redo) still describe
the active tab.

Writes act on the active tab. A part's undo stack is stashed with it, and
mutating a part that is not on screen raises what Ctrl+Z would then mean;
`batch` is the answer to a burst of edits. `tabless_read_smoke` builds two
parts, reads every path on the first while the second is active, and asserts
the active tab never changed.

### Simulations

A study lives in a simulation, a document of its own and a tab
(docs/simulation/README.md#the-simulation-tab), whose subject is a part or an
assembly. Every study verb (`add_study` through `topo_to_body`, the
`SimulationMethods` table) takes an optional `simulation`, a simulation tab's
name or id (`list_parts` lists them with type `simulation`), and without it
acts on (`ResolveSimulationSlot` in RemoteSimulation.cpp):

1. the simulation tab in front, else
2. the one simulation of the part or assembly in front. Several are
   REFUSED, naming each with its id, as [a name](#a-name-names-one-thing)
   two objects share is.

A part or an assembly with none has nothing to list (`list_studies` answers
`[]`) and anything else is refused, saying `add_study` makes one:
`add_study` makes its simulation ("<subject> simulation") BEHIND the tab in
front, once what it is given is checked, so a refused one leaves no tab.
`add_study {subject}` (a part's or an assembly's tab, name or id) names
whose simulation outright, whatever is in front, and a `simulation` that
analyses something else is refused; its answer says the study's `subject`
{id, name}. "In front" is whatever the last WRITE left there: a read with
`part` switches nothing, but an SDK write on another part's handle
(`Part.material()`, any edit) activates that part, so a script that weighs
or edits one part and then adds a study names its subject.

The simulations themselves have five verbs. `list_simulations {subject?}`
lists them (the names and ids `simulation` takes), with each one's
subject, configuration, shared mesh size, participants and geometry step.
`add_simulation {subject?, name?, configuration?, mesh_size_mm?,
participants?}` makes another, behind the tab in front and with no study:
every study of a simulation shares its participant table, so a second
table on one assembly is a second simulation, and from then on a study
verb on that assembly's tab names which one. `set_simulation` edits what
the studies share -- the configuration analysed, `mesh_size_mm` (the mesh
every study without a size of its own solves on), the participants -- as
one undo step, `set_sim_geometry` edits the geometry they all see -- the
features suppressed for the analysis, the symmetry plane
(docs/simulation/README.md#the-geometry-step) -- refused, changing nothing,
where a study would then refuse (`check_sim_geometry` says what in that
geometry is smaller than its elements), and `clear_sim_storage` drops the
stored meshes and results, not undoably. `add_simulation` and `clear_sim_storage` are refused in a
batch: one makes a tab, the other is no undo step.

Nothing switches tabs but the display calls, `enter_simulation`,
`set_result_display` and `set_mesh_display`, which bring their simulation
forward in simulation mode (as the Simulation button does: on a part with
none, `enter_simulation` makes it, with a study), and `exit_simulation`,
which goes back from a simulation tab to its subject. Every other edit lands
on its simulation where it is, as one undo step on that tab's own history
(`ui::SimSlotUndoGuard`), undone when the tab is in front; a mesh, a check,
an export and a status read it there (`ui::StudyHostOverride`). A run, a
mesh and their status are keyed by the simulation and the study
(`study_status`), so the same study id in two simulations never reads as
the other's. Study ids are kept from before a simulation held them, so a
requirement's `{document, study}` still names its study, found in the
document's simulation that holds it (`fem::SimulationHoldingStudy`).

### Input hashes

`input_hashes {documents?, studies?, motion_studies?, variables?}` answers
the input hash of each thing named, as `inputhash::Hex`, and `project`, the
hash over every document and every project variable; with no argument, every
document. It is read-only, and it is what a script keys a result it keeps on
("is this still the model that answer was for"): the hashes read the model
and never the session, so a project saved and reopened answers every one
unchanged, where `validation_revision`
(instance numbers and version counters) does not.

```
input_hashes {documents: [3], studies: [{document: 3, study: "Pull"}],
              motion_studies: [{document: 7, study: 2}], variables: ["load_n"]}
-> {documents: [{id, name, type, input_hash}],
    studies: [{document, simulation, study, name, input_hash, error?}],
    motion_studies: [{document, study, name, input_hash}],
    variables: [{name, input_hash}], project}
```

The hashes are the ones the app already keeps results and requirements by,
one definition in `src/remote/InputKeys.{h,cpp}` that the
[requirements](../requirements/README.md#evidence) read too:

| what | its hash |
|---|---|
| a part | `PartKey`: its bodies' exact B-Rep, names and materials, its tolerances and print process |
| an assembly | `AssemblyKey`: every occurrence and placement, mate, relation and configuration through every sub-assembly (`motion::AssemblyInputKey`), and each placed part's bodies, tolerances and print process |
| a CAM job | `JobKey`: each part it machines (its `PartKey`) and its setups as saved |
| a drawing | its sheet, views, dimensions and notes as saved, and the hash of each document a view shows |
| a simulation | its studies' hashes |
| a FEM study | its input hash as `run_study` computes and stores it (`ui::SimStudyInputHash`: `fem::StudyInputKey` with the run's convergence), nothing meshed or solved; `null` with `error` for a study a run would refuse. `study_status`'s `input_hash` after a run is the same string |
| a motion study | `motion::InputKey`, as `run_motion_study` takes it |
| a variable | its name and value |

A study's `document` is its simulation tab or the part or assembly it
analyses (found in whichever of that subject's simulations holds it, as a
requirement's is), and `study` its id or its name; a motion study's
`document` is its assembly. A document, study or variable that does not
exist is refused naming those that do, and so is a name two studies answer
to; nothing is hashed until every name has resolved.
`tests/input_hashes_smoke.py` holds it to all of this.

`adopt_results {path}` (`src/ui/ProjectActions.cpp`,
`src/remote/RemoteSimulation.cpp`, `NotInBatch`) reads the FEM and motion
study results saved in the project at `path` (`.lob` folder or `.json` file)
and installs each one whose stored `input_hash` equals a current study's input
hash in the open project — matched strictly by hash, never by study id or name
and solving nothing. It returns `studies: [{document, simulation?, study,
name, input_hash, adopted, from?}]`; stored results with no match are ignored,
unmatched open studies keep what they already have, and a missing or invalid
`path` is refused before anything is installed. `tests/refused_calls_smoke.py`
and `tests/test_sim_storage.cpp` gate it.

`import_parts {path, parts}` copies parts from a saved project the same
way, read from their baked geometry rather than built, so each part's
input hash here is the one it had there and a requirement checked on it
reads current ([importing parts](../modeling/README.md#importing-parts)).
`import_assembly {path, assembly}` copies an assembly with all it needs
([importing an assembly](../assemblies/README.md#importing-an-assembly)).

### A name names one thing

A parameter that names an occurrence, a mate, a configuration, an exploded
view, a frame or datum, or a body by NAME resolves to the one object called
that, compared exactly. A JSON number is an id and a string is a name, so a
feature named "3" is reached as `"3"` and feature 3 as `3`; a tab is the
exception, tried as a name, then an id, then an index (above). An
occurrence is another: a string no occurrence is called, all digits, is its
id, as each step of a path (`"2/28"`) is.

Names are not unique: placing a part twice gives two occurrences with its
name, every mate starts as "Mate", and nothing stops two configurations
sharing one. So a name two objects share is REFUSED, naming each one's id
(`UniqueNamed` in `RemoteHelpers.h`, `datumframe::Find` for frames), rather
than resolved to whichever a loop stopped at: the first and the last were
both in use, and either is plausible and wrong. `name_ambiguity_smoke`
places a part twice and asks each by-name reader for it. A body list
(`bodies`) is the exception: it names a set, and a name there takes every
body called it.

Inside a feature spec, a key that takes a Frame or a datum plane by id
takes its name too, stored as the id
([modeling](../modeling/README.md#frames-and-datums-by-name)).

### Modify keeps what it does not name

`modify_feature` REPLACES a feature's spec, so a field it omits takes its
default -- except what is the feature's own and was set by another call. It
keeps its `id` and its `name`, and, for a spec of the same type, what
`set_material`, `set_mass_override` and `set_appearance` put on its body
(`material`, `mass_override`, `appearance`, `face_appearance`). Those are
not the geometry's: a frame's Pipe resized by a spec that never mentioned
its material came back on the Default, and the beam study that followed was
refused for want of the steel's stiffness. Naming the key still changes it;
the call that set it (`set_material` with `""`) puts it back to the default. `test_body_material.cpp` holds it.

A picked element's count is not a field it keeps, nor one it takes on
trust ([pick counts](../modeling/toponaming.md#pick-counts)). A Fillet's,
Chamfer's, Edge Flange's or Hem's edge, a Draft's, Shell's, Delete,
Move or Offset Face's face and a Thread's face sent without `pieces` is
recorded as what it covers on the feature's input now -- a re-pick, which
is consent. One sent WITH `pieces` (a spec read from `get_state` before an
upstream change and sent back) is refused when that is not what the pick
covers now, in the regeneration's own sentence naming both counts, and so
are two refs on one element, on `add_feature` too; the document is
unchanged (`tests/refused_calls_smoke.py`). Inside a batch, or while a
feature builds off the frame, the input is not known when the call is
checked: `add_feature` leaves the count for the feature's first
regeneration, `modify_feature` takes a ref without one as whole.

### A row sent back

A feature read with `get_state`, changed and sent back to `modify_feature`
is the ordinary way to edit one, so what `get_state` adds around and beside
a feature's spec must not refuse it. Its envelope (`index`, `error`, ...;
`kFeatureEnvelopeKeys`) is dropped. What it REPORTS of a feature
(`kFeatureReportedKeys`: a hole pattern's `holes` and `joint_frame`, a
link's `stale` and `stale_reason`) is computed and never taken, so it is
compared instead (`remote::TakeReportedEcho`, src/remote/RemoteDispatch.cpp):
sent back equal to what the feature reports now (numbers within 1e-6), it is
dropped; changed, the call is refused naming the field that moves it --
dropping a changed `holes` would answer an edit that did nothing as if it
had worked. On `add_feature` a reported key is refused: a new feature has
nothing to report yet. `tests/joint_pattern_smoke.py` sends a pattern's row
back unchanged, changed, and to `add_feature`.

## What a response carries

- **`regen`** on every mutating response: `{ok, failed[], warnings[]}`
  (`get_state` adds `executed` / `cached`), and `unbuilt[]` while a heavy
  feature is building or its build was cancelled, each `{index, name,
  state}` (`building`, `waiting`, `cancelled`), which makes `ok` false; a
  call that started such a build answers when it lands
  ([heavy features](../ui/long-operations.md#heavy-features)). Otherwise
  `ok` reflects errors only; a
  warning means the feature built but likely did not do what was meant (a cut
  that removed no material). A mutating RPC that leaves a feature broken says
  so in its own response, never only in a later `get_state` —
  `regen_honesty_smoke`. That includes `undo` and `set_active_configuration`.
  A failed row is `{index, name, error, after_earlier_failure?,
  kernel_fault?, fits?}`; `fits` is on a feature whose size does not build
  (a Fillet's or Chamfer's `radius`, a Shell's or Rib's `thickness`, a
  Draft's `angle_deg`, an Offset Face's `distance_mm`, an Extrude's
  `taper_deg`, an Edge Flange's `radius` or `length`, a Jog's `height`),
  `{param, asked_mm, fits_mm, fails_mm}` for a length or `{param, asked_deg,
  fits_deg, fails_deg}` for an angle, with `side, basis, element?,
  stopped?}`: the size that built (`null` when none did; the field's sign
  kept), the nearest known to fail, `side` `"at_most"` (the sizes that build
  lie below it) or `"at_least"` (above: a rule's least), `basis` `"built"`
  (the size asked was built and failed) or `"bound"` (it was past a bound
  that holds -- a circle's axis, two blends meeting across a face, the
  thickness under an inward offset, the angle a taper closes its profile
  at -- and was not built), and the face or edge whose bound decided it
  ([modeling](../modeling/README.md#the-size-that-fits)). A
  `set_variable` that grows a radius past its limit answers the size in its
  own response.
- **`requirements`** on any response whose call changed the state of an
  [expression requirement](../requirements/README.md#expression) (a
  `set_variable` that thins a wall below its stated minimum answers the row
  `fail`): `[{id, name, state, value?, unit?, bound?, limit?, note?,
  finding?}]`, one per requirement whose state moved: the bound beside a
  value, a finding where it says more than the note, no note on a
  `reported` row gone stale (`list_requirements` has it). The server attaches it
  after the handler (`remote::RefreshExpressionRequirements`, in
  `ProcessPending`), to every call whose answer is untyped or whose
  `returns` row names it; the requirement verbs answer their own rows.
- **`links_updated`** on any response whose call passed a
  [gate](../modeling/derived.md#copies-that-keep-up) that brought a
  following cross-part copy up to date: `[{part, part_id, features,
  broken: [{feature_id, name, error}]}]`, one per part updated, with every
  feature the update broke there. The gate runs before every call not flagged
  `Deferrable` (in `ProcessPending`, before the request could park) and
  before each such call in a `batch`, whose answer collects them. Any answer
  may carry it, typed or not: `tools/rpc_contract.py` adds it to every
  result schema.
- **`digest`** on every response that carries `regen` (`AttachRegen`;
  `rpc_digest_gate` holds every handler to it): per body `{name,
  created_by, volume_mm3, bbox_min, bbox_max, solids}`, and a `delta` against the
  state before the call: `{volume_mm3, added[], removed[]}`. Bodies key on
  `created_by`, so a zero-volume add, a body removed, or a body that split
  into two lumps is visible in the call that caused it.
  A digest that
  would measure many bodies at once (`ui::kBodyMeasuresMinBodies`, 64, with
  no volume or exact box yet) is not taken on the frame: the call answers
  parked once a `body-measures` job has measured them on copies
  (`remote::DeferDigest`, [body
  measures](../ui/long-operations.md#body-measures)), with the numbers the
  frame would have given. `open_project` of a part imported from a whole
  car (4096 bodies) held the frame 41 s for it after the part had loaded;
  it holds it under 0.4 s, and the call answers in 8.5 s where it took 44 s.
  Never inside a `batch`, whose calls answer in place.
- **`nonfinite`** on any message holding NaN or infinity: JSON has no
  spelling for them, so each is written `null`, and the message gains a
  top-level `nonfinite: ["/result/bodies/0/volume_mm3", …]` of JSON pointers to
  where they were; the app logs a warning naming the RPC. The call is not
  turned into an error after the fact — a mutating one has happened.
  `lobole/client.py` raises `NonFiniteError` on it in strict mode
  (`Client(strict=True)`, or `LOBOLE_REMOTE_STRICT=1`, which
  `tests/smoke_app.py` sets, so every smoke is strict) and warns otherwise.
- **`expect_failed`** on the message of a `batch` or a `check_expect` whose
  [`expect`](#expect) missed: one sentence per miss, top-level beside
  `result` as `nonfinite` is (`RemoteServer::Send` lifts it out of the
  answer). The call has happened; `lobole/client.py` raises
  `ExpectationFailed` on it.
- **`receipt`** on every RPC that returns a verdict — the clash sweeps of
  `interference` and `contact_report`, `check_geometry`, `check_fits`,
  `compare_geometry`, `run_motion_study`, `check_fasteners`,
  `verify_assertions`, `check_requirements`, `check_drawing`, `cam_verify`,
  `check_layout`, `check_print`, a FEM
  `run_study`: `{schema: "designer.receipt/1", standing, summary, claims[]}`
  (`src/core/Receipt.h`). A claim's verdict is `pass | fail | unverifiable`
  and its basis `predicted | verified`; the roll-up is `verified |
  provisional | failed | unverified`. An oracle that could not run (a
  truncated sweep, a pair over budget) is `unverifiable`, never a pass, so
  "could not check" cannot read as "clean".

## Long calls run as jobs

A call that can take minutes takes `{async: true}` and answers at once with
the id of a background job
([the registry](../ui/long-operations.md#the-registry)):
`run_study`, `mesh_study`, `run_motion_study`, `export_motion_video`,
`export_assembly_video`,
`cam_toolpath`, `update_drawing`, `check_requirements`, `design_sweep` and
`contact_report`.
`background_jobs` lists every running job with its kind and `fraction`. Each
domain has a status call that reports a running job and, once it has ended,
how (`done | cancelled | failed`) and its result: `study_status {job}` for
the study jobs, `motion_status`, `contact_status {job}` for a contact
report. A job started over RPC that belongs to a study or a contact report is
cancelled when its connection closes, unless the call said `outlive_client:
true`; `cancel_study {job}` or `cancel_background_job {kind}` cancels one by
hand. The instance answers other calls while a job runs. Some calls run as
jobs even without `async` and wait PARKED for theirs, answering as they
always did while the frame and other connections carry on
([requests that wait](../architecture.md#requests-that-wait)): a
synchronous `check_requirements` and a synchronous `design_sweep` are two,
and `align_import {mode: best_fit}`, whose `align` job is cancelled by
`cancel_background_job {kind: align}`, is another.

## Refusals

An error is read once and must be actionable without another round trip.
A failed call carries, one plain sentence each:

1. **The measured condition** that failed — "index 99 out of range — there
   are 3 features (0..2)", not "out of range"; "no sketch with id 9999", not
   "no such sketch".
2. **The vocabulary to correct it** — the candidates that do exist
   ("Sketches here: 5 (Outline), 12 (Profile)") or the accepted values
   ("views: front, back, left, right, top, bottom, iso"), capped at about ten
   with "+N more". The first rejection carries the whole correct template;
   never one constraint per round trip.
3. **The remedy or discovery call** when the candidates do not fit inline —
   "switch tabs with set_active_part (see list_parts)".
4. **What state survived**, when it matters — "the document is unchanged".

Not allowed: "(see log)" — the caller cannot read the log; name the usual
cause and the check to run instead ("an OpenCASCADE boolean threw, usually on
an invalid or empty body; run check_geometry"). A bare "no such X" or "X
failed" with no value given and no candidates. A collapsed multi-cause error
("unknown, invalid, or taken") that does not echo the input.

An input the server does not recognise — an enum string, a feature type, a
mate type — is refused naming what is accepted, never replaced by a default
(CLAUDE.md, "Refuse, don't substitute").

Helpers: `remote::KnownList` (capped candidate list), `remote::IndexError`
(ranged index), `UnknownParamError`, `TypeErrorMessage`, and for reading
one: `remote::Vec3Param` / `Vec2Param` / `QuatParam` / `NumbersParam` (a
point, a direction, a quaternion: "'position' must be [x, y, z] (3 numbers);
got []") and `remote::ElementParam` (a `{feature_id, element}`). A deliberate
refusal throws `std::runtime_error`; anything else that reaches the
dispatcher is the handler falling over and is labelled `internal`
([structured errors](#structured-errors)). A kernel `Standard_Failure` that
escapes a handler becomes "OpenCASCADE error: …", also `internal`, instead of
terminating the process. `papercuts_smoke` pins the shape of
representative refusals; when you improve one, pin it there.

### What gets refused

Every refusal leaves by `RemoteServer::RespondError`, which logs one line,
`rpc refused: <method> <kind>`, and counts it (`src/remote/RefusalLog.h`). The
kind is the diagnostic's `code` ([structured errors](#structured-errors)), or
one of a fixed list of words the sentence is sorted into (`not_found`,
`bad_value`, `wrong_tab`, …; `refused` when none fits). A batch stopped by a
call counts under that call's method, not under `batch`.

The count goes to `refusals.tsv` in the state directory, which outlives the
session logs, and **`tools/refusals.py`** ranks it: what callers stumble on in
ordinary work, by method, by kind, over the last days. It does not see a call
that was accepted and did the wrong thing.

- It holds a day, a method's name, a kind and a count, and nothing a caller
  wrote: no parameter, path, name or sentence. A method the app does not have
  is `(unknown)`, a line that is not JSON `(unparsed)`.
- A test refuses on purpose: `--gui-tests` counts nothing, and neither does an
  instance started with `LOBOLE_NO_REFUSAL_TALLY=1`, which
  `tests/smoke_app.py` sets. The log line is written either way.
- Several instances share the file. Each count is appended under a lock that is
  tried, never waited for; one that finds it held, or cannot write, is kept in
  memory for the next refusal or the server's stop. Past 256 KB the file is
  summed and its oldest days dropped.

`test_refusal_log.cpp` and `refusal_log_smoke` hold this.

### A refused call changes nothing

An error means nothing happened. A caller told "refused" fixes the call and
sends it again; if the first one wrote its file, switched the tab or edited
the job, the second does it twice — `cam_post {setup, path, _timeout}` wrote
its G-code and then answered "unknown parameter '_timeout'". So:

- **Keys are refused by the dispatcher**, against the row, before the
  handler runs (above), and so are a contracted method's values.
- **A handler reads and checks every parameter before its first side
  effect.** Values are read into locals, ranges and enums checked, the
  files a call will write planned whole — and only then is anything
  written, created, started or switched. `export_members` plans every
  member's file (two members with one name, a file already there) before
  making the directory; `compare_geometry` reads both diff paths before
  writing either; `set_reference_image` edits a copy of the image.
- **An edit that refuses is rolled back.** While a semantic handler runs,
  `ProcessPending` holds marks on the histories (`EditMarks`: the active
  part's command stack, the assembly's, drawing's, job's and simulation's
  snapshot stacks, every other part tab's stashed command stack and
  simulation — an edit that names its `part` lands there — and the project
  scope's cross-tab history of variables, tables, templates and the tabs'
  names and folders). The part's
  commands and the project's edits unwind together, newest first by the
  action clock both are stamped from. If the handler throws — a type error
  on its fifth key, a check after the edit it guards — or a key it was sent
  went unread, everything pushed since the marks is undone and each
  history's redo is put back as it stood: the call's first edit cleared
  redo, as any new edit does, so the marks keep it (a command stack holds
  the entries it clears while a `CommandStack::RedoMark` is alive; a
  snapshot history's redo is copied). The project's saved state is put
  back too — every tab saved before the call, since a
  project edit regenerates them all, and project.json's, which a rename
  or a folder verb marks edited — and so is each part's revision: the
  edit's regeneration and its undo's moved `Version()`, but the part is as
  it stood, so it reads the revision it had (`Document::Revision`, which
  `get_state`, the [revision guard](#the-revision-guard) and a snapshot
  read; `Version()` itself moves on, so no cache serves the state the
  rollback replaced). The refusal says so ("The call was
  rolled back (1 edit(s) undone and the project variables restored), so the
  document is as it was."). `batch` uses the same marks. It covers what goes
  through those histories: an edit made outside them (a field set directly
  on a feature) is the handler's to make only after its checks. A call that
  moves the active tab (`add_part`, a CAM or drawing verb given another
  `job` or `drawing`) leaves the marked tab's stack stashed where the
  rollback does not unwind it, which is why a batch refuses such calls
  ([batch](#batch)).
- **An edit that would not build is tried on a copy first.** `add_feature`
  and `modify_feature` of a direct edit, a Fillet, Chamfer, Shell, Draft or
  Pattern (a mirror too), and a HolePattern or a Hole on one regenerate a
  copy of the part
  (`trial::TryOnACopy`, `Document::CopyWithGeometry`) and refuse with
  the edit's own error: nothing has moved, the revision included
  ([modeling](../modeling/README.md#direct-edit)). A heavy one is tried
  off the frame, the call parked on the trial's job
  ([heavy features](../ui/long-operations.md#heavy-features)).
- **`NotInBatch` methods are not rolled back** — they reach outside the
  document (a file, a tab, the settings, the machine store, the print
  profile store, git), which no undo stack holds. They are the ones that must
  check first, and the flag is how a method says it is one of them:
  `export_brep`, `delete_part`, `set_keybinding`, `save_machine`,
  `delete_machine`, `save_print_profile` and `delete_print_profile` carry it
  too. A key
  such a method left unread is still refused, with "The call had already
  run" in place of a rollback, because that is the truth. A failure after
  the effect undoes it where it can: `split_for_printing` and
  `topo_to_body` delete the tabs they made.

- **A string holding a NUL byte is refused by the dispatcher**, anywhere in
  the params, before any handler runs (`code: invalid_argument`, the pointer
  in `path`): every file name, label and lookup below a handler reads a C
  string up to its first NUL, so `"nul\0byte"` named something else.
- **A file a call writes is checked before it is written.** Both atomic
  writers (`DocumentIO::WriteTextAtomic` and the binary one) refuse first,
  through `DocumentIO::AtomicTargetOk`, a path that names no file, a
  directory, a file name past 255 bytes or a directory that does not exist,
  and remove their temporary file when the rename fails; the exports and
  `compare_geometry` ask the same question of every path before they mesh
  or write anything.

`refused_calls_smoke` holds the rule from outside: every method with an
unknown key (the refusal must name it, on an assembly tab — so not
"missing required parameter" or "switch to a part tab", which would mean
something ran first); every method with every key of the wrong type on a
part, assembly, drawing and job tab; and the calls that write files or move
tabs from a valid baseline with each key made wrong in turn. After every
refusal the world must be as it was: the saved project, the tabs, undo and
redo, the files under the app's dirs and its cwd, the settings, the machine
store, the background jobs. `save_print_profile` validates the whole profile
(`printfit::ValidateProfile`) before its file is written, so a refused one
leaves the print profile store as it was
([print profiles](../tolerances/README.md#print-profiles)).

### The hostile sweep

`refused_calls_smoke` sends the wrong TYPE. `tests/hostile_params_smoke.py`
sends values of the right type that are still wrong — the ones that reach a
handler and the kernel — to every method of `describe`, every key of its row,
one value at a time: `1e400`, `1e308`, `-1`, `0`, `-0.0`, `2^64`, `""`, a
64 KB string, `[]`, `{}`, `null` and nesting 64 deep (`--full` adds ±1e308,
1e-308, 2^53+1, -2^63, 1.5, "NaN", an emoji, a lone surrogate, a 1 MB string,
`[0, 0, 0]`, nesting 10 000 deep, index 999999 and more). A typed row's keys
also get the extremes their own contract accepts (an `int>=0` gets 0, 2^31
and 2^63-1; an enum each literal with one character changed), and a path key
gets "", ".", "/", a directory, a file under a directory that does not exist,
a 5000-character name and a NUL byte, all inside the scratch dir. Each value
goes alone and inside a valid baseline where the method has one — the
outside-the-document calls `refused_calls_smoke` holds, then one built from a
typed row's `request_schema` with its ids from the fixture, kept only if it is
accepted as written. It also sets every field of every fixture feature through
`modify_feature`, sends degenerate sketch entities, the value as the whole
params, hostile `batch` calls and `$ref`s, and raw lines on a bare socket.

The fixture is `refused_calls_smoke`'s (`tests/smoke_world.py`, which holds
`World`, `tree`, `changed`, `build_fixture` and the outside baselines for
both) with a representative feature set on the part. A failure is: the
instance died (the case, the app's log and its crash report are printed, and
the sweep goes on on a fresh instance) or did not answer in 30 s (killed by
its pid); an answer that is not one object with the request's id and exactly
one of result or error; `code: internal`; a `nonfinite` field; a refusal that
changed the world (dirty against the fixture saved clean, the tabs, the parts'
identities, a job started, the files under the cwd and the scratch dir, and
for a `NotInBatch` method the whole `World`); a refusal with no measured
condition. An accepted hostile call is not a failure — `1e308` is a legal
depth — and the fixture is put back. Every open of the fixture waits out the
jobs the open itself starts (the job tabs' box warm,
[cam/gui.md](../cam/gui.md#job-tab-frame-cost)) before the world is read
again: a warm still running at one read and gone at the next — across a
refused outside-the-document call, or across the end-of-shard comparison of
two opens — read as the world moving, about once a suite run on a loaded
machine. A finding not fixed yet is listed in the
sweep's `KNOWN` table with its [known-bugs](../known-bugs.md) entry and
reported, not failed.

The methods are sharded by a stable hash of their name (the feature types'
fields, the sketch entities, `batch` and the raw lines are units of their
own), one ctest each: `hostile_params_<k>` (headless suite, so CI) and
`hostile_params_full_<k>` (`slow`; `tools/ci-local.sh --asan` runs it, which
is where UBSan reports a value narrowed past its type). Each prints its calls,
how many were accepted and refused by the dispatcher or the handler, its
resets and time, and its coverage: how many handlers a hostile value reached
through a valid baseline, and how many feature types the fixture covers.
`hostile_params_selftest` shows the sweep sees what it claims: `debug_fault`
(refused unless `LOBOLE_ALLOW_DEBUG_CRASH=1`) plants an internal error, a NaN
answer, a write before a refusal, an edit then a fall, a null write inside
an OpenCASCADE signal scope on the handler's thread and on a worker (which
must answer, not crash), and a kernel throw inside a `batch`, and `debug_crash` a SIGSEGV whose crash report must name
it; each must come out as its class, and the deliberate refusals as nothing.
It then opens the fixture twice on an instance whose jobs are held 3 s
(`--gui-test-job-latency-ms`) and requires the two worlds to agree.

## `batch`

`batch {calls: [{method, params}, ...], stop_on_error: true}` runs the calls
as one transaction:

- **One regeneration.** Consecutive `Deferrable` calls run under one
  `Document::BulkEdit`; any other call flushes the pending regeneration
  first, so a `measure` or `list_elements` inside a batch never answers from
  the geometry as it was before the batch. So does an `add_feature` of a
  primitive placed `on` a face or a datum, which reads that geometry when
  it is added: a Box and a Cylinder on its face build in one batch as they
  do one call at a time. So does an `add_feature` or `modify_feature` whose
  Fillet, Chamfer, Shell or Draft selects its elements by query
  ([selecting by query](../modeling/README.md#selecting-by-query)): a
  sketch, its extrude and a Fillet of the extrude's rims go in one batch,
  and a count the query misses fails its call and rolls the batch back.
  `regenerations` in the response counts the flushes.
- **One undo step.** The calls' commands are coalesced into one ("Batch of N
  calls"); on an assembly tab, one snapshot. A project-scope edit
  (`set_variable` at project scope, `set_table`, `rename_part`, a folder
  verb) stays its own step on the cross-tab history.
- **Rollback.** With `stop_on_error` (default), a call that throws rolls the
  whole batch back — the part's commands, the assembly's, drawing's and
  job's snapshots, another part's edits and the project's variables and
  tables, through the same `EditMarks` a single call uses
  ([above](#a-refused-call-changes-nothing)) — and the refusal names the
  call, the reason, what was undone and how many later calls did not run.
  Its diagnostic is always `code: batch_failed`, with `call` (the failed
  call's 1-based number), `method` and `failures` as fields, whether or not
  the call's own refusal had a diagnostic (`delete_feature` of a missing
  id has none): `failures[].diagnostic` is the call's own when it had one.
  The python client raises `lobole.BatchFailed`, with `.call`, `.method`
  and `.failures`.
  Every exception counts, a kernel `Standard_Failure` included; a call that
  fell over carries `code: internal` in its `failures[].diagnostic`. A batch
  refused with nothing undone leaves the project saved if it was: its
  deferred regeneration moves no history. With `false`, errors are
  reported in place and the rest run. A feature that fails to *build* is not
  a failed call; it is reported in the final `regen`, as on its own — except
  a direct edit (Delete, Offset, Move or Replace Face), which `add_feature`
  and `modify_feature` refuse when it would not build
  ([modeling](../modeling/README.md#direct-edit)).
- **A burst of poses.** Several `set_occurrence_transform`s and a
  `set_camera` go in one batch as one round trip and one snapshot: a
  frame of a video placing a car, 20 cones and the camera took 48 ms as a
  batch against 154 ms as 22 calls, so there is no separate many-poses
  call for the document. A pose only to be LOOKED at -- a film's frame,
  mate values and placements nobody means to keep -- is
  `set_display_pose`, which edits nothing: no undo step, no dirty flag, no
  route written -- the routes it moves are drawn carried by their nodes, or
  solved off the frame ([display poses](../assemblies/README.md#display-poses),
  [routes at a display pose](../assemblies/README.md#routes-at-a-display-pose)). A
  frame of the Formula Student car (rack, four corner travels, the body's
  place, twenty wheel parts spun) took 0.18 s posed so, against 4.5 s
  through `set_mate` and `set_occurrence_transform`.
- **`$ref`.** `{"$ref": n}` anywhere in a call's params is the result of the
  n-th call (1-based) — its `id` by default, `{"$ref": n, "key": "..."}` for
  another field — so a sketch and the extrude that names it go in one batch.
  References point backward only; one to a call that failed, or to a key it
  did not return, is refused naming what it did return.
- **Results.** `{calls, results[{call, method, id?, result}],
  regenerations, failed?, regen, digest, expect?}` (`expect` when the batch
  stated one, [below](#expect)), `id` the one the call created, at the top
  of its entry as the call alone answers it. Each call's own `regen` and `digest` are stripped: under a
  deferred regeneration they would describe a document that has not been
  rebuilt. Geometry is answered once, by the batch's `regen` and `digest`
  (against the bodies before its first call). In the batch's
  `regen.warnings`, the rows whose `warning` text is the same are folded
  into one, `{warning, count, features: [{index, name}], more?}` (the list
  capped at ten, `more` the rest): fifty cuts that each missed every body
  are one sentence with `count: 50`, not fifty. A warning only one feature
  has keeps its row as a single call answers it, and a single call's
  `regen` and `get_state` list a row per feature as before.
- **Refused inside a batch:** another `batch`, any `NotInBatch` method,
  UI actions, unknown methods, a key outside a call's row, and — under
  `stop_on_error` — a value a call's [contract](#typed-contracts) refuses,
  unless a `$ref` stands in it (that call is checked when it runs). Each is
  checked before anything runs, so the document is unchanged, and the
  refusal names the call by its number and says to make it on its own,
  before or after the batch.
- **What the rollback cannot undo stays out.** The rollback unwinds the
  histories it marked; two kinds of call are beyond them, and a batch that
  failed after one would leave it in place while answering that nothing
  changed. So both are `NotInBatch`:
  - *a call that creates, deletes or switches a tab*, which leaves the marked
    tab's history stashed where the rollback does not reach it and the new
    tab behind: `add_part`, `add_assembly`, `create_drawing`, `machine_part`,
    `edit_in_context`, `set_active_part`, `delete_part`, and `add_fastener`,
    `add_bearing`, `add_retaining_ring` with their `fit_*` forms (which make
    the standard part's tab and folder the first time a spec is placed, and
    place without an assembly snapshot every time);
  - *an edit no undo history holds*: the section cuts (`set_section`,
    `add_section`, `update_section`, `remove_section`, saved in
    project.json with no undo), `set_motion_pose` (a scrub writes the
    driver's mate value and the poses with no snapshot), the requirement
    verbs, and the git verbs `remote_add` and `remote_remove` besides the
    file and project verbs (screenshots, exports, `undo`/`redo`).
  - *a call that writes a file*: every export (`export_bom`,
    `export_motion` and `export_topo_stl` among them) and `cam_post`. A row
    declaring a string `path`, `dir`, `*_path` or `*_dir` is `NotInBatch`,
    refuses the keys that write in `BatchRefusalFor`, or is named in the
    gate as one that only reads its file (`add_reference_image`).

  The project's settings, names and folders are undo steps and so
  batchable: `set_units`, `set_tube_rules`, `set_rollback` and
  `set_hand_names` are commands on their part's history (`set_units` a
  snapshot on an assembly's), and `rename_part` and the folder verbs
  (`create_folder`, `move_to_folder`, `rename_folder`, `dissolve_folder`)
  entries on the project history, which a rollback unwinds with the saved
  flag ([undo of tabs and folders](../ui/README.md#undo-of-tabs-and-folders)).

  Some calls do either only with some parameters, and are refused only
  then (`BatchRefusalFor` in RemoteDispatch.cpp): a CAM verb given a `job`,
  or a drawing verb given a `drawing`, other than the active tab (by name or
  id; on the active one it stays batchable); `claim_component`, and
  `update_component` with `apply`, on a part other than the active one;
  `compare_geometry` given `missing_path` or `extra_path`; a
  `rename_variable` whose scope is the part (its rewrite of the
  requirements is outside the part's command — a project rename is a
  project-history entry and stays batchable); and `run_motion_study` given
  `leave_at`, `leave_at_deg` or `leave_at_mm` (the run is on a copy; the
  pose it leaves is written like a scrub); a display call on a simulation
  that is not in front, `exit_simulation` from a simulation tab, and an
  `add_study` that would make a part's or an assembly's first simulation
  ([simulations](#simulations)). An edit on a simulation behind the active
  tab rolls back with the rest: its document as it stood and its history's
  steps taken off. A `$ref` in such a parameter is
  judged when its call runs, as is a scope an earlier call of the batch
  decides (a part variable it added): refused then, the batch rolls back.
  A script that builds a part calls `add_part` and then batches the edits.
  `batch_rollback_gate` reads the handlers for what they call — the tab
  switches, the project.json writes, the document setters outside a
  command, the motion poses, the git writes — and fails a method that
  reaches one without the flag or the per-call check; it plants one each
  run to show it would. It also fails a history `EditMarks` marks by its
  undo depth without keeping its redo, or a redo `RollBackEdits` never puts
  back.
- **Guarded.** `expect_revision` on the batch is checked once, before the
  first call ([the revision guard](#the-revision-guard)).
- **Undone on a bad result**, when asked: `rollback_on`
  ([below](#a-batch-that-undoes-itself)).

The gain is largest for edits early in a long history, where each separate
call would rebuild everything after it; appends are already incremental.
`batch_smoke` gates the regeneration count, the single undo step, rollback on
a failed call (the project scope and another part's stack included), a rejected key refused before any call runs, `stop_on_error: false`, `$ref` and its
refusals, a mid-batch query seeing current geometry, an assembly batch, and
each call above refused before anything runs (the per-call ones on another
tab, and accepted on the active one), and fifty identical warnings folded
into one row where the same features answered by a single call keep fifty.

### `expect`

A batch can state what it should produce, and be told in its own answer
when it did not: `batch {calls, expect: {volume_mm3?, mass_g?, body_count?,
bbox_mm?, tolerance_pct?, part?}}`. `expect_revision` guards what a batch
starts from; `expect` guards what it produced, so the caller does not
compare the digest's numbers in a second step it can skip.

- `bbox_mm` is `[x, y, z]`, the size of the part's measured box (the tight
  box the digest reports per body, over every body that is not a
  reference); `body_count` is exact and does not count reference bodies.
  `tolerance_pct` applies to every number of the three others and is
  required whenever one is given: how close the caller's own arithmetic is
  is the caller's to state. `part` names another part than the active one,
  as the reads do ([reads name their part](#reads-name-their-part)); an
  assembly tab is judged on `volume_mm3` and `mass_g`, and refuses the
  other two.
- It is read and checked before the first call, with the rest of the
  batch's parameters: an unknown key (naming the accepted ones), a negative
  number, a `bbox_mm` that is not three numbers, a count that is not whole,
  a missing `tolerance_pct`, a part key on an assembly tab, any of it on a
  drawing or a job are refused with the document unchanged
  (`remote::ReadExpectations`).
- It is judged after the batch's last regeneration by the requirement code
  and nothing else (`remote::JudgeExpectations`): one transient requirement
  per number (`volume`, `mass`, [`body_count` and
  `bbox`](../requirements/README.md#measures) per axis) with a `within`
  bound from the tolerance, measured by the kind's own function and judged
  by `Judge`, as a stored requirement is. Nothing is stored and no evidence
  is written, and a requirement stating the same number agrees by
  construction. The measure reads the part where it is: it never switches
  the tab.
- The answer gains `expect: {ok, checks: [{quantity, expected, measured,
  unit, deviation_pct, pass, error?}]}` (`quantity` `volume_mm3`, `mass_g`,
  `body_count` or `bbox_mm.x|y|z`). A miss leaves the batch applied, as one
  undo step, because the model is the evidence the caller needs to see why
  (unless the batch asked to be [undone on a miss](#a-batch-that-undoes-itself));
  the message carries `expect_failed` ([what a response
  carries](#what-a-response-carries)), one sentence per miss: "volume_mm3:
  measured 59680, expected 59824.9 (-0.24 %, tolerance 0.1 %)". A number
  that could not be measured (no material, so no mass) is a miss with its
  reason.

`check_expect {…the same keys}` judges the active part (or assembly) as it
stands, without a batch. The python client raises `ExpectationFailed` (a
`LoboleError` that is not a `Refused`, carrying `.result`, `.checks` and
`.misses`) on either, so the MCP server's tool error is those sentences and
"the batch was applied; undo takes it back". `execute_script` takes
`expect` and judges it with `check_expect` after a script that exits 0;
the SDK's `Batch` (`App.transaction(expect=)`, `Part.batch(expect=)`, which
names its part) takes it too. `batch_smoke` holds a hit, a miss of each
kind with the bodies kept and one undo removing them, the malformed ones
refused before any call runs, and `check_expect` reading the number a
`volume` requirement reads.

### A batch that undoes itself

A feature that fails to build and a missed `expect` are answers, not failed
calls, so by default they leave the batch applied and the caller spends a
turn on `undo`. `batch {calls, rollback_on: 'regen' | 'expect' | 'both'}`
(off by default) makes either undo the batch as a throwing call does:

- **`regen`**: after the last regeneration, a feature failing that was not
  failing before the first call. The failing set is taken by feature id with
  the rollback's marks and compared after, so a batch on a part that was
  already broken, or that repairs part of it, is not undone for what it did
  not break. A heavy feature still building off the frame is not a failure.
- **`expect`**: a miss of the batch's [`expect`](#expect). **`both`**:
  either.
- **Read with the rest, before the first call.** `'expect'` or `'both'`
  without `expect` is refused (`missing_argument`, `/params/expect`), and so
  is `'regen'` or `'both'` on a tab that is not a part (`invalid_argument`);
  any other value is refused naming the three.
- **The mechanism is the existing rollback.** The decision sits after the
  last flush and before the calls are coalesced into one undo step: the
  handler takes the regeneration summary and judges the `expect`, then
  either calls `RollBackEdits(state, marks)` with the `EditMarks` taken
  before the first call -- the part's commands, the project's variables and
  tables, every snapshot history, the saved flag -- or coalesces. Putting
  the document back costs a second regeneration, which is why it is opt-in.
- **The answer is a refusal**, since the document is as it was: code
  `batch_rolled_back`, path `/params/rollback_on`, `observed` the sentences,
  and the evidence the answer would have carried: `regen: {failed}`, the
  rows of the features the batch broke with their `fits`, and/or `expect:
  {ok, checks}`. The sentence names each feature or number and what was
  undone:

  ```
  batch rolled back (rollback_on 'regen'): feature 'Round' (index 2) failed
  to build: fillet radius 4 mm does not fit ... (radius fits up to 1.99 mm).
  The batch was rolled back: 1 edit(s) undone and the project variables
  restored, so the document is as it was before the batch.
  ```

The python client raises it as `lobole.BatchRolledBack`, a `Refused`
(`.failed`, `.checks`), and the SDK's `Batch` takes it
([sdk.md](sdk.md#errors)). `batch_smoke` holds a batch whose second feature
fails to build and one whose project variable breaks a feature already there
rolled back (feature list, bodies, `can_undo` and `can_redo`, project
variables and the saved flag as before, the next undo the step before the
batch, and redo still bringing back the step undone before the batch with
the same digest — after a thrown call too), the same
batch kept without the parameter, a good batch on a broken part kept, an
`expect` miss undone with its checks, and the refusals before any call runs.

## Typed contracts

A row whose `params` column types its keys is a contract. It is declared in
the row and nowhere else — the column every gate and the dispatcher already
read — so there is no second table to drift from it:

```
"feature_id?:int>=0, feature:object, expect_revision?:revision"
"name:string, expression:string|number, scope?:'project'|'part', comment?:string"
"type?:@mate_types, a:object, b:object, ball_rotation?:number[4], derive?:'twist'|'pose'"
```

- `name` is required, `name?` optional. A typed row types every key.
- Types: `int`, `number`, `bool`, `string`, `object` (opaque: its own
  parser checks inside it, e.g. a feature spec), `null`, `any`, `revision`;
  an array is `T[]` or `T[N]`.
- `|` is a union and `'x'` a literal, so an enum is a union of literals.
- `@name` is one of `describe`'s published vocabularies (`mate_types`,
  `relation_kinds`, `material_slugs`, `views`), resolved from the table the
  parser refuses against; a vocabulary can carry the remedy for its usual
  mistake (a coupling is a relation, not a mate), which ends the refusal.
- A range follows a numeric type: `int>=0`, `number>0`, `number>=0<=1`.
- `key^group` puts the key in a choice: exactly one key of the group is
  given, each optional alone. CamProfile is placed by
  `face^place:object, frame^place:int`. The schema says it as `oneOf`
  [{required: [face]}, {required: [frame]}] beside `required`, and a spec
  with neither is refused `missing_argument`, with both `invalid_argument`,
  naming the keys. A contract has one group, of two keys or more.

A row with no parameters (`""`) is a complete contract already. Every row
is typed but `set_settings`, whose keys are the preference table's, each of
its own type, which `settings::ApplyJson` checks against that table (an
unknown one is refused naming the table's). `geometry_snapshot` and
`validate_snapshot` keep names in their column because the
[inspection contracts](#inspection-contracts) type them. A new row cannot
arrive untyped: `rpc_typed_requests_gate` fails it, and keeps its list of
exceptions to the rows that still need one, each with its reason.

A key whose meaning another key decides is typed as loosely as the
contract can say and checked inside: `object` for a spec its own parser
reads (a requirement's `measure`, a fastener's `through`), `any[]` for a
list of mixed or nested entries (a cam's `lift` table, a constraint's
`refs`). Where one branch serves several methods (`fillet`, `mirror`,
`offset` and `pattern`; `add_section` and `update_section`), each reads its
own keys under `m == "..."`, so each row lists only its own, and a key that
belongs to another method is refused as unknown before the handler runs.

`src/remote/RpcContract.{h,cpp}` parses a column and renders it as the JSON
Schema subset [below](#inspection-contracts) (plus `anyOf`, `null`,
`exclusiveMinimum`/`exclusiveMaximum` and `description`). The dispatcher
validates a contracted request in `ProcessPending`, right after the
unknown-key check and before anything else; `HandleSemantic` validates again
for a batch's calls once their `$ref`s are resolved. `describe` publishes the
schema as the method's `request_schema`, and its `params` stays a list of
names. One validator (`ValidateInspectionValue`) serves both families, in a
fixed order — unknown keys, then missing ones, then each value in key order —
which `python/lobole/contracts.py` repeats client-side.

Kept true by:

- `rpc_params_gate` — a typed row parses, its `?` is exactly where the
  handler reads the key with `value()`/`contains()` (a key only ever read
  with `at()` is required), and every literal of an enum is one the branch
  compares against (a vocabulary the parser owns is `@name` instead). Two
  keys read with `at()` may still be optional: one key of a choice
  (`key^group`), and a number beside its expression twin (`scale` and
  `scale_expr`, [below](#numbers-that-take-an-expression)), which the twin
  alone puts in place.
- `rpc_contracts_smoke` — every contracted row's server schema equals the
  Python reading of it (`tools/rpc_contract.py`) and every `@name` is a
  published vocabulary; each typed method refuses a missing key, a wrong
  type, an enum miss and a range miss with its diagnostic and changes
  nothing; the SDK's preflight refusal equals the server's; and the
  revision guard below.
- `test_rpc_contract.cpp` — the grammar, its schema and its messages.
- `rpc_typed_requests_gate` — every row is typed, or on its exception
  list with a reason; a listed row that is typed now, or gone, fails too.

### Typed results

Every `MethodDoc` row declares its answer's C++ struct (`remote::Returns<T>()`),
which renders to a `returns` column in the same grammar plus what an answer
nests and a request does not: object literals, `{key:type, …}`, nested arrays,
`string[][]`, `{…, *}` for open objects, and `{*:T}` for maps keyed by
caller-chosen names (`std::map<std::string, T>`).

```
"parts:{id:int, index:int, name:string, type:string, folder?:string}[], active:int, active_id:int, folders?:string[]"
"total:{volume_mm3:number, center_of_mass_mm:number[], mass_g:number|null}, bodies?:{…}[]"
"features:object[], selection:{mesh:int, face:int, normal:number[], center:number[]}|null"
```

- `key?` is a key the answer may leave out; `number|null` one it may send
  as null.
- `{}` is an answer with no keys at all (`remote::Done`): a call whose effect
  is read elsewhere (`fit_view`, a UI action).
- An object closes over its keys: one the row does not list fails. `{…, *}`
  is an object that carries more than it lists (a user's machine file), and
  `{*:T}` is a map whose values all satisfy `T`.
- A struct-backed row types every level ([below](#an-answer-is-a-struct)): a
  route's nodes and segments, a receipt's claims are structs of their own,
  written once.
- An empty or prose `returns` column is refused: C++ fails to compile a
  `MethodDoc` row without `remote::Returns<T>()`, `remote::contract::ParseResultColumn`
  throws on an empty or untyped column, and `tools/method_doc_scan.py` refuses
  rows without `remote::Returns<...>()`.
- The [`requirements`](#what-a-response-carries) the server attaches after
  a handler goes on a typed answer only when its struct declares it
  (`PartEdit` / `ProjectEdit`, or explicit `requirements` on methods like
  `set_table`; `remote::MayAttachRequirements`), so a closed answer stays closed.

`tools/rpc_contract.py` reads the column (`parse_result_column`,
`result_schema`), and `remote::contract::ParseResultColumn` and
`ResultSchema` (`src/remote/RpcContract.cpp`) read it in the server; the
server publishes it as written, in `returns`, and `describe {method}` adds
the schema it holds answers to as `returns_schema`. From the C++ result
structs (`tools/rpc_results_scan.py`) and row contracts
`tools/generate_rpc_contracts.py` writes one shared `TypedDict` per C++
struct (`Receipt`, `Digest`, `RegenSummary`, `PartEdit`, `RouteRow`,
`StateFeature`, `Done`, …) in topological dependency order, annotates every
method on `RpcSurface` with its struct's `TypedDict`, emits
`<MethodTitle>Result` aliases where the method's struct carries a shared name,
and writes each method's JSON Schema (`lobole.rpc.RESULT_SCHEMAS`). A **strict**
`lobole.client.Client` — every smoke test's, through `smoke_app` — holds
every answer to its schema. `rpc_contracts_smoke` holds the two readings equal
row by row. `rpc_returns_gate` verifies no read-only method declares `Done`
(`{}`), and `rpc_units_gate` holds every dimensional result key to its unit.

### An answer is a struct

A text row was the answer written a second time, by hand, beside the handler
that builds it; nothing compiled the two against each other, and `list_routes`
lacked sixteen of the fields `add_route` answered until a strict call on a
flexible route broke on it. So an answer is a C++ struct, declared once in
`src/remote/results/<Area>Results.h` with a field list beside it
(`src/remote/RpcResult.h`):

```cpp
struct RouteSegment {
  uint64_t from;
  uint64_t to;
  double length_mm;
  std::optional<double> taut_mm;
};
LOBOLE_RESULT(RouteSegment, from, to, length_mm, taut_mm)
```

The macro makes the JSON (`to_json`) and the row's text
(`from:int, to:int, length_mm:number, taut_mm?:number`) from the member
types: `int`/`int64_t`/`uint64_t`/`size_t` are `int`, `double` `number`,
`bool` and `std::string` themselves, `std::optional<T>` a key that may be
absent, `remote::Nullable<T>` `T|null` (always present), `std::vector<T>`
and `std::array<T, N>` `T[]` and `T[N]`, `std::map<std::string, T>` `{*:T}`,
a struct with the macro `{...}`, `std::variant<A, B>` `A|B`, and
`remote::FreeObject` / `AnyValue` `object` / `any`. A member is named as its
key; a C++ keyword is spelt with a trailing underscore (`for_`), which the
macro drops. The field list's order is the text's.
`LOBOLE_RESULT_EXTENDS(RouteAnswer, RouteRow, errored_routes)` puts a base's
fields first; `LOBOLE_RESULT_OPEN` is the `{..., *}` shape, its other keys in
a `FreeObject more` member. A macro and not reflection because the macOS build
is Apple clang. `remote::ReadBackStrict<T>` and `remote::ReadBackPartial`
(`src/remote/RpcResult.h`) convert legacy internal `json` builders into
result structs and throw `std::logic_error` on any key or type drift.

The row names the struct (`returns` is `remote::Returns<RouteAnswer>()`),
and the handler fills it and returns `remote::Answer(row)`. A misspelt field
does not build, a required one is always on the wire, and the `describe`
text, the server's check and the SDK's types are all made from the same
declaration. Shapes several methods share are one struct: a route
(`RouteRow`) for `add_route`, `set_route`, `set_route_wires`,
`insert_route_node` and `list_routes`; a mate (`MateRow`), a relation
(`RelationRow`) and a requirement (`RequirementRow`) wherever they are
listed; `Receipt`, `RegenSummary`, `Digest` and `Envelope` in
`results/CommonResults.h` (a mutating answer holds its `regen` and
`digest` as members, from `RegenSummaryOf` and `DigestOf`). `Envelope` is
what the dispatcher puts on any answer -- `links_updated` -- and every
result schema carries its fields. A mutating verb's struct derives from
`PartEdit` (or `ProjectEdit`, where the call may run on a tab with no part),
so it keeps the `requirements` the dispatcher attaches after the handler,
which a closed answer would otherwise drop; an answer with no keys is
`remote::Done`. Every row is struct-backed.

A field whose data is open is a `FreeObject`/`AnyValue`, listed with why in
`tests/rpc_results_baseline.json`. What is listed there is open by nature:
what a caller supplied and gets back as given, or another method's own
answer (a batch call's `result`). Data the app builds with one shape per
kind is a `std::variant` over a struct per kind (`A|B` in the row), and the
kind picks the struct when the source's JSON is read back, never a guess
from its keys:

- a feature's `report` (`add_feature`, `modify_feature`, and `get_state`'s
  row of a worm, worm wheel, cam profile or snap hook): a struct per
  reporting feature type, read from the feature's `ReportJson` through one
  table (`remote::FeatureReportOf`, src/remote/FeatureReports.h);
- `align_import`'s `fit`: a struct per alignment mode;
- a requirement's `detail`: a struct per measure kind
  ([below](#a-requirements-detail));
- `get_state`'s feature row: its other keys are its type's spec, the
  `*feature` tail below, not a struct written a second time.

`{…, *feature}` is the open tail of an object whose other keys are a feature
spec of its `type`: `StateFeature`'s `more` is a `remote::FeatureParams`, so
its row ends in `*feature`, and the schema made of it is `allOf` the listed
keys (an open object, checked once) and `anyOf` one closed object per row of
`kFeatureTypes`, that type's contract taking the listed keys beside its own
(`RpcContract.cpp`, and `tools/rpc_contract.py` alike; both validators, the
server's and `lobole.contracts`, read `allOf` as every part holding). A Box,
Sphere or Cylinder answers the world-coordinate dialect an older document
stored (`kStoredPrimitiveContracts`, src/remote/RemoteDispatch.cpp): one
asked for now is stored as a Sketch and an Extrude or Revolve. The SDK's
`StateFeature` is the union of a `TypedDict` per type
(`StateFeatureExtrude`, …). The server holds every row `get_state` answers
to its type's contract (`readback::StateFeatureParams`), so a key
`FeatureToJson` writes that the type's contract lacks throws.

### A requirement's detail

What a measure said beside its number or verdict -- where the worst is, what
failed, how it was measured -- is the evidence's `detail`, saved with it in
the project. Each measure kind writes one shape (or two, told apart by a key
of their own: a probe of one face or a formula's `readings`, a seal or
`why` none, a line of sight on its own or over a motion study's `samples`),
declared as a struct in `results/RequirementRowResults.h`; a kind that is
another method's answer reuses its struct (`insertion`, `contained_in`,
`assembly_sequence`, `min_radius`, a `follower`'s `check_followers` row
without its per-sample table). `kDetailKinds`
(src/remote/RemoteRequirementDetail.cpp) gives each kind its reader; `mass`,
`centre_of_mass`, `moment_of_inertia`, `volume`, `body_count` and `bbox`
write none. The detail is read strictly when a measure is judged and again when a
row is answered, so a key a measure writes that its struct lacks throws
`std::logic_error` rather than reaching a caller untyped: drift in our own
code. A detail a FILE holds is data, not drift, and is read the same way as
the file loads (`req::FromJson`, through the check
RemoteRequirementDetail.cpp installs with `req::InstallDetailCheck`). Evidence
whose detail an older build wrote in a shape no measure writes now -- a key
none writes any more, or one every measure of the kind now writes missing --
is DROPPED there and reported (`readctx::Dropped`, in `open_project`'s
`dropped`), naming the requirement and the key, and the row reads as never
checked until `check_requirements` measures it again
(`tests/reader_cases/requirement-detail-key-no-measure-writes`). Not the
detail alone: it is the record of the check the evidence's verdict rests
on (a failed row's findings), so a verdict kept without it would be a
verdict nothing can show. And not a refusal of the file: the evidence is a
measurement this build takes again, like a saved study result that does not
read, so its drop is derived and does not block a save -- except a
`reported` row's, which only the caller's script can report again. A `reported`
requirement's detail is the caller's (`report_evidence`): its `findings`
(strings) and `values` (numbers or strings) are typed and checked when it is
reported, the rest is answered as given.

Everything made from the rows is made without a build, so
`tools/rpc_results_scan.py` reads the headers as the macro does (they hold
result structs and their macros only, one `Type name;` member per statement;
the scanner refuses anything else, naming the line, and `test_conventions` holds
the rule), and `tools/method_doc_scan.py` resolves `Returns<T>()` through it:
every reader sees `returns` as the text the binary produces. Kept true by:

- `rpc_contracts_smoke` -- `describe`'s `returns` for every row equals the
  scanner's, and the scanner refuses planted headers outside its subset;
- `rpc_results_gate` -- every `return` in a handler branch is
  `remote::Answer` of the row's struct (a variable of it, `T{...}` or
  `remote::T{...}`, or a function declared to return it) and the branch
  builds no JSON by hand; a capture the session pump stages
  (`request.method == "screenshot"`) is answered by the frame loop, which
  builds its struct there; every row names a struct (zero string or empty
  rows allowed); every `FreeObject`/`AnyValue` field is listed in
  `tests/rpc_results_baseline.json` with why its data is open. It catches a
  planted ad-hoc handler, unmarked `Answer()`, unbacked row and unlisted field
  every run;
- `rpc_results_compile_gate` -- a misspelt field, or a required one left out
  of an aggregate initialisation, does not build;
- `test_rpc_results.cpp` -- the macro's text and JSON, and that the route
  rows are `RouteRow` by construction;
- `test_answer_readback.cpp` -- the answers filled from something built
  outside their struct (`src/remote/AnswerReadBack.h`): `check_seat` and
  `fit_bearing`'s other ring read back from `ui::CheckSeat`'s JSON,
  `get_settings` from the settings table, `get_state`'s recognition and
  revision, the tube and sheet-metal stocks, `check_attachment`'s counts by
  kind, `check_study`'s fix parameter shapes, a feature's report (every
  reporting type over each branch of its report), `align_import`'s fit
  (every mode), `get_state`'s feature rows (every type, from the part
  goldens) and a requirement's detail (every measure kind of
  `req::kMeasureKinds`). Each throws
  `std::logic_error` when its source writes what the struct lacks -- drift
  from our own code, which fails loudly rather than going missing -- so each
  is driven over every branch of its source, iterating the source's own table
  (every settings row at every value, every material, every mate type and
  hold kind, every study fix kind, every reporting feature type, every
  alignment mode, every feature type), and the test fails a struct field no
  scenario reaches. A requirement's detail is the one driven otherwise: its
  sources are the measures, which need studies, motion runs and assemblies,
  so the test drives each measure kind's reader with every struct it may
  answer, and the measures themselves run in the requirement smokes, whose
  every answer reads its details back.

A struct-backed row's handler is held to the row by construction;
`rpc_returns_gate` checks only that read-only methods do not declare
`remote::Returns<Done>()` (`{}`).

### The server checks its answers

A client sees only the calls it makes, so a row that drifted from its
handler used to be found only on a path a strict smoke happened to call: not
inside a `batch` (the client checks the batch's answer, not its calls'), not
in a generator run, not on an optional key written under a condition no
smoke reached. So the app checks too, where every answer passes
(`src/remote/ReturnsCheck.h`): with **`LOBOLE_STRICT_RETURNS=1`** each answer
is held to its row's struct schema (`remote::returns::ReturnsSchemaOf`)
before it is sent — a call's (after `requirements`, `revision` and
`links_updated` are attached), a batch's call (without the `regen` and
`digest` the batch strips and answers once), a parked call's when it lands,
a UI action's, a capture's. An answer that breaks its row is answered instead with

```
{operation, code: "returns_contract", path: "/result/…", expected, observed,
 violation: "unknown_argument" | "missing_argument" | "invalid_argument"}
```

and a sentence naming the key: `debug_returns: the answer breaks its row's
returns: it carries '/result/undeclared', which the row does not declare`.
The call ran (a batch's call fails the batch, which rolls back), so this is
not a refusal of the caller: `lobole.errors.ReturnsContract` is not a
`Refused`. It is a bug in the row or in the handler, and the fix is one of
the two, decided case by case under [refuse, don't
substitute](#refusals): a handler that answers what it did not do is the
one to change. `tests/smoke_app.py` sets the switch for every app a smoke
launches and `tests/CMakeLists.txt` for the generator tests; it is read once,
so an app without it pays one load of a static per answer. `debug_returns`
(behind `LOBOLE_ALLOW_DEBUG_CRASH=1`, as `debug_fault` is) answers a key its
`DebugReturnsAnswer` row lacks, which is how `rpc_contracts_smoke` shows the
check catches one.

With **`LOBOLE_RETURNS_LOG=<dir>`** the app also writes
`<dir>/returns-<pid>.json`: per method, the answers it sent and checked,
every key path they carried (`segments[].slack_pct`) with its JSON types and
how often, and every drift by path, whether or not the check is strict. A
suite's apps inherit the variable, and `tools/rpc-returns-coverage.py
<dir>…` merges a run's files into how many rows any answer reached, the
drifts, the typed rows nothing answered, the optional fields no answer
carried (the branches nothing exercised) and, with `--drafts`, a draft
column for each untyped row answered, from the shapes observed:

```
LOBOLE_STRICT_RETURNS=0 LOBOLE_RETURNS_LOG=/tmp/rl tools/ctest -L pygui -j1
tools/rpc-returns-coverage.py /tmp/rl --drafts
```

`--check` exits 1 on any drift.

### Typed feature specs

`add_feature` and `modify_feature` take `feature:object`; what is inside it
has a contract of its own, by its `type`. Each row of `kFeatureTypes`
(`src/core/io/SerializeFeatures.cpp`) carries its fields twice: `params`,
the prose an agent reads (defaults, axis conventions, what refuses), and
`contract`, the same fields typed in the request grammar:

```
"sketch_id:int>=0, distance?:number, distance_expr?:string, mode?:'new_body'|'add'|'cut', end_mode?:'blind'|'symmetric'|…"
```

The whole contract is the row's beside `type` and the keys every spec may
carry (`kFeatureCommonContract`: `name`, `id`, `material`, `appearance`,
`face_appearance`, `suppressed`); `describe` publishes it as each feature
type's `contract`. The dispatcher holds `params.feature` to it in
`ValidateRequestContract`, by path (`/params/feature/end_mode`), before
anything is built, after dropping what `get_state` stamps around a spec
(`kFeatureEnvelopeKeys`, so a read-modify-write of a `get_state` entry stays
valid) and what it reports of the feature, which the handler compares
([a row sent back](#a-row-sent-back)). A primitive carrying its old world-coordinate keys
(`kPrimitiveRetiredKeys`) is left to the primitive parser, which refuses
each by name pointing at `on`. `RejectUnknownFeatureFields` stays behind it
for a spec that arrives another way, reading its keys from the same column.

Generated from the rows: a `TypedDict` per type (`ExtrudeSpec`, …) and their
union `FeatureSpec` in `lobole.rpc`, which `feature` accepts beside any
mapping, so a spec annotated as one is checked field by field and a plain
dict still passes. A type with a choice is one `TypedDict` per key it can
be (`CamProfileFaceSpec`, `CamProfileFrameSpec`, that key required and the
others absent) and their union (`CamProfileSpec`): when CamProfile's only
required key was `type`, mypy before 2.1, which picks a `TypedDict` from a
union by keys alone, held `{"type": "Box"}` to it and refused the plain
dict; and `FEATURE_SCHEMAS`, which the SDK holds a spec to
before it is sent, with the server's diagnostic. `rpc_contracts_smoke`
refuses an unknown field, a wrong type, an enum miss and a missing field of
every type, alike from the server and the SDK, and holds `describe`'s
column equal to the generator's.

Four fields are a union: a Fillet's or Chamfer's `edges`, a Shell's
`open_faces` and a Draft's `faces` are `object[]|object`, the element list
or one query that `add_feature` and `modify_feature` resolve to it before
the spec is parsed, answering `resolved` {field, count, elements}
([selecting by query](../modeling/README.md#selecting-by-query)). The
file reader refuses the object form: a stored feature names its elements.

### Structured errors

A refusal carries the sentence in `error` and, where the dispatcher can say
it in fields, a `diagnostic`:

```
{operation, code, path, param?, expected, observed, accepted?, call?}
```

`code` is `missing_argument`, `unknown_argument`, `invalid_argument` (a
type, an enum, a range or a shape), `stale_revision`, `batch_failed` (a
batch's call threw; `call` and `method` name it, `failures` lists them), **`batch_rolled_back`** (a batch
sent with `rollback_on` undid itself on a bad result, carrying `regen.failed`
or `expect.checks`: [above](#a-batch-that-undoes-itself)), **`does_not_fit`** or
`returns_contract` (not a refusal: an app checking its own answers found
one breaking its row, [above](#the-server-checks-its-answers)),
plus the inspection
methods' own (`stale_snapshot`, `budget_exceeded`, …), `insufficient_memory` (a
mesh or solve refused before it started, its estimate past the free memory:
`memory` {stage, need_bytes, available_bytes, machine, dofs?, elements?},
raised as
`lobole.InsufficientMemory`;
[simulation](../simulation/README.md#a-memory-refusal)), `device_lost` (a
method that draws, once the graphics device is lost and a rebuild in place
could not save it -- while one is being rebuilt requests wait instead:
[rendering](../rendering/README.md#a-lost-device)), `no_renderer` (a method
that draws, on a `--headless` instance whose renderer could not be started
or under `LOBOLE_RENDERER=none`; `observed` says what failed, and a `batch`
holding one is refused before it runs anything:
[rendering](../rendering/README.md#starting-the-renderer-when-first-asked)),
and **`internal`**:
the handler fell over rather than refused. That is any exception that is not
a `std::runtime_error` (which every deliberate refusal throws) or nlohmann's
`type_error` and `parse_error`: `std::logic_error` and its `out_of_range` and
`invalid_argument`, nlohmann's `out_of_range` (an `at` on a key nobody
checked), `bad_optional_access`, `bad_alloc`, a kernel `Standard_Failure`
that reached the last line of defence, an exception of no known type.
`observed` is the exception's type name (`std::out_of_range`,
`Standard_ConstructionError`). The sentence is what the exception said, and
the call is rolled back like any other refusal (`remote/RpcErrors.h`;
`test_conventions.cpp` holds the source to throwing `runtime_error` for a
refusal). `path` is a JSON
pointer under `/params`; `param` is its top-level key; `expected` is the
schema (or, for an unknown key, the keys the method takes); `observed` is
the value sent; `accepted` lists the values an enum or vocabulary takes, or
the keys a method takes; `call` is the 1-based call a batch refused before
running. Every method's unknown key carries one, and so does a missing key a
handler reads with `RpcParams::at`; a contracted method's every refusal of
its params does. The sentence names the method, the key, what it must be and
what it got:

```
add_mate: 'type' must be one of: fastened, revolute, slider, cylindrical,
planar, ball; got "revolut". To COUPLE two mates' degrees of freedom --
gears, a rack and pinion, a screw -- the thing to add is a RELATION, not a
mate: see add_relation
```

`does_not_fit` is `add_feature`'s or `modify_feature`'s refusal of a
feature that does not build at the size asked -- a Fillet, Chamfer, Shell,
Draft, Offset Face, tapered Extrude or Rib, each built on a copy first, as
a direct edit is: `path` the feature's field (`/params/feature/radius`,
`/params/feature/angle_deg`), `param` its name, `observed` the size asked,
`expected` `{max_mm}`, `{max_deg}`, `{min_mm}` or `{min_deg}` by the
hint's unit and side (`null` where nothing builds), and `fits`, the object a
`regen.failed[]` row carries. A sketch `fillet` whose radius the corner is
too small for is refused the same way, `path` `/params/radius`. The SDK
raises it as `lobole.DoesNotFit`, whose `fits_mm` (or `fits_deg`) is the
size to send instead:

```
Fillet refused: fillet radius 10 mm does not fit: the largest radius that
fits is 7.49 mm (face '1/face0' is 15 mm wide between the two picked
edges, so the rounds meet at 7.5 mm). The document is unchanged
```

Or ask for it on the call: `fit: "reduce"` beside `feature` builds that
size instead, stores it, and answers it beside `regen`
([modeling](../modeling/README.md#reducing-on-the-call)):

```
{"index": 2, "id": 3, "regen": {"ok": true, ...},
 "reduced": {"param": "radius", "asked_mm": 10.0, "built_mm": 7.49,
             "basis": "built"}}
```

refused for an unknown `fit` (`invalid_argument`, `accepted: [exact,
reduce]`), on a feature that is not a Fillet, Chamfer or Shell, for a size
given as an expression, inside a `batch`, and where nothing fits.

### The revision guard

A write built from a reading of a part can say which reading:
`expect_revision` is the part's revision `{session, part_id, instance,
version}` — the one `geometry_snapshot` binds its references to and
`get_state` reports as `revision`. The dispatcher compares it with the
active part's before the handler runs, and refuses `stale_revision` (naming
the current revision, and why: another part, another server session, the
part reopened or replaced, or regenerated since) when they differ. `version`
moves on every regeneration, so an edit that rebuilds nothing — a tolerance,
a comment — does not invalidate a reading; a refused call's rollback leaves
it where it was ([above](#a-refused-call-changes-nothing)). A guarded call answers with the
`revision` it left, so a chain of writes guards each against the last.

Guarded: `add_feature`, `modify_feature`, `delete_feature`, `set_material`,
`set_mass_override`, and `batch`, which checks once before its first call
and answers with the revision after its last. The key is the dispatcher's,
not the handler's: a
row lists it as `expect_revision?:revision` and `rpc_params_gate` knows no
branch reads it.

An assembly's writes and a CAM job's are guarded the same way, against the
tab's own revision: `part_id` is the tab's id (as `list_parts` numbers
it), `instance` a counter the document draws when it is made — never its
address, which a later document can reuse — and `version` its save stamp,
which every edit moves. Assembly writes:
`add_occurrence`, `remove_occurrence`, `set_occurrence_transform`, the
other `set_occurrence_*` edits, `add_mate`, `set_mate`, `remove_mate`,
`add_relation`, `set_relation`, `remove_relation`, the assembly cuts, the
exploded views, the motion studies and the placed and fitted standard parts.
CAM job writes: the job's parts, placement and fixtures, its setups and its
operations. A CAM call that names its `job` is checked against that job,
whichever tab is in front, so a guard read from `list_cam_setups` still
holds after the call switches tabs. `list_occurrences`, `list_cam_setups`
and `list_job_parts` report the `revision` to guard with, and a refused
batch's rollback puts the version back where it was.

Similarly, `report_evidence` checks each row's `input_hash` against the
requirement's current input hash (`list_requirements`'s
`current_input_hash`, [reported](../requirements/README.md#reported)) and
refuses any mismatch as `stale_revision` before storing any row in the
batch.

### Inspection contracts

Two methods — `geometry_snapshot` and `validate_snapshot` — carry
machine-readable request AND result schemas. `api/inspection-contracts.json`
is the source; `python3 tools/generate_inspection_contracts.py` regenerates
the embedded server schemas (`src/remote/InspectionContracts.generated.h`)
and the Python records and facade (`python/lobole/inspection.py`). The
generated files are checked in and `inspection_contracts_generated` fails
when they are stale.

`describe` publishes each such method's `request_schema` / `result_schema`,
and `inspection_contract {version, hash, dialect}` independently of the
document format version. The server validates raw requests against the
schema (`ValidateInspectionRequest`); the SDK validates them before sending
and refuses to talk to a server whose contract hash differs
(`unsupported_contract`). The schema dialect is a subset of JSON Schema
2020-12 — `type`, `properties`, `required`, `additionalProperties: false`,
`enum`, `minimum`, `maximum`, `minLength`, `items`, `minItems`, `maxItems`,
`uniqueItems`, `default` — and the generator refuses any other keyword rather
than publishing a constraint nothing enforces.

A contract refusal is a `lobole.Refused` (the subclass for its code,
[lobole.errors](sdk.md#errors)) with the
[structured diagnostic](#structured-errors); batch failures keep the nested
diagnostics, including when the batch rolls back.

Snapshot semantics are in [sdk.md](sdk.md#measurement-snapshots). Typing the
rest of the surface, and result schemas beyond these two, is on the
[roadmap](../roadmap.md#6-the-agent-interface).
