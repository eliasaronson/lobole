# What an agent turn costs

Builds on [the MCP server](../scripting/mcp.md), [the RPC server](../scripting/rpc.md)
(`batch`, `expect`, typed results) and [interchange](../interchange/README.md).
Two stages wait for other plans: [one launch mode](one-launch-mode.md) and
[joint patterns](joint-patterns.md) stage 1.

Nothing here is gated or justified by `benchmarks/`, which is unfinished
(CLAUDE.md, "Benchmark"). Every claim below is a size, a count or a
behaviour checked by a test on the real path.

## Problem

An agent pays for the surface before it asks anything, and again every turn.

- **The tool list is mostly one description.** `tools/list` is 27 tools and
  about 67,000 characters. The descriptions are 52,819 of them, and
  `add_feature`'s is 39,243: it embeds `FEATURE_FORMATS`
  (`python/lobole/mcp.py`), 38,454 characters in 49 rows, every feature
  type's format whether or not the session uses it. Nothing limits its
  growth: `mcp_formats_gate` requires a row for each new type and field, so
  the text only gets longer.
- **The first call the surface recommends may be larger still.** The
  `describe` tool's description says "call this FIRST". Without a `method`
  it answers every method's row with its request and result schemas (the
  generated copy of the result schemas alone is about 1 MB in
  `python/lobole/rpc.py`).
- **Answers are longer than their content.**
  - A dict a tool returns is written by the MCP SDK with `indent=2`
    (`_convert_to_content`, mcp 2.3), so `[x, y, z]` is three lines.
  - Floats arrive at full precision: one `mass_properties` is about 2.5 KB
    with values like `4.306876728862143e-16`.
- **Building and looking are separate turns, and looking returns no
  picture.** `render_sheet` spans frames (`NotInBatch | NeedsRenderer`), so
  it follows a batch as its own call. Through `rpc('render_sheet')` it
  answers `{path, views, footer}`: an agent with only this surface gets a
  path it cannot open, although `WORKFLOW` step 4 tells it to look.
- **A fillet needs a lookup turn first.** `Fillet`, `Chamfer`, `Shell` and
  `Draft` take element names, so the agent calls `list_elements` or
  `query_geometry`, reads the answer, and copies names into the next call.
  The SDK already selects (`body.edges(circular=True, between=...)`,
  `faces(made_by=, role=)`, `python/lobole/sdk.py`), but only client-side.
- **A batch that built the wrong thing stays applied.** `batch` rolls back
  when a call throws. A feature that fails to build, or a missed `expect`,
  leaves the batch in place; the agent spends a turn on `undo`.
- **Organic shapes are not what a B-Rep history is for**, and nothing tells
  an agent that a mesh modeller beside the app is the cheaper route. Sculta
  (a separate GPL-3.0 project) exports STEP, STL and GLB that the importer
  already reads: a mechanical part as exact B-Rep (a fillet on a hole rim
  builds), an organic one as a closed mesh body.

## Shape of the fix

Six changes. The first three touch only `python/lobole/mcp.py`, docs and
tests. The RPC changes go through the typed rows and their gates
(`rpc_results_gate`, `rpc_units_gate`, `rpc_contracts_smoke`).

### 1. A tool list that says what exists, with formats on request

Nothing is deleted; each text moves to where it is fetched when needed.

- **`FEATURE_FORMATS` is split into its parts and kept as their join.**
  - `FEATURE_HEAD` is the `_expr` rule; `FEATURE_TAIL` is `AXIS_REF` and
    the expression paragraph.
  - `FEATURE_ROWS` is an ordered list of `(types, text)`. A row shared by
    several types keeps them together (`Box`/`Cylinder`/`Sphere`,
    `Fillet`/`Chamfer`, the four direct edits, `RodEnd`/
    `SphericalBearing`/`SphericalInnerRing`). The EdgeFlange mitre note
    joins EdgeFlange's row.
  - `FEATURE_FORMATS` stays as `HEAD + rows + TAIL`, so `agent_prose` and
    the gate's field checks read the same text. The commit that splits it
    shows the evaluated constant unchanged, byte for byte.
- **`add_feature`'s description carries an index.** Its own paragraph
  stays (what it returns, `regen`, `fit`). After it comes one line per
  family with the type names and a few words each, ending "the format of a
  type: `help('feature/<Type>')`".
- **`help('feature/<Type>')`** returns `{type, format, shared, params,
  contract}`:
  - `format` is the row, `shared` is head plus tail;
  - `params` and `contract` are the type's own from `describe`, which the
    server reads once per attached instance and keeps.
  - Several types go in one call: `help('feature/Sketch,Extrude,Fillet')`.
  - `help('features')` returns the index.
  - An unknown type is refused naming the close ones.
- **A refusal points at the format.** When `add_feature` or
  `modify_feature` is refused, the tool error ends "`help('feature/<the
  type sent>')` has its format".
- **Every other description gets the same treatment.** A tool's
  description says what it is for, what comes back and the one trap. The
  rest moves to `_TOOL_HELP[name]`, which `help('<tool>')` returns with the
  app's row in place of today's "see its tool description".
  - Candidates by size: `list_elements`, `mass_properties`,
    `execute_script`, `render_still`, `describe`.
  - `INSTRUCTIONS` is read with the same eye: it is loaded with the list.
  - `WORKFLOW` is fetched on request and is left alone, except that step 3
    and step 5 name `help('feature/<Type>')`.
- **`describe()` with no argument is measured through the tool.** If it is
  what it looks like, the tool answers the index form: method names with
  their one-line doc and parameter keys, the type and enum tables, and no
  `request_schema` or `result_schema`. `describe(method)` keeps both. Its
  description stops saying "FIRST".
- **A budget.** `mcp_formats_gate` measures the server's instructions plus
  the serialized tool list, and each tool, and fails past the limits.
  - The limits are set at what stage 1 measures plus 5%. The expected total
    is under half of today's.
  - With the SDK (the nix shell has it) the gate measures the real list,
    schemas included. Without it, descriptions only.
  - It plants an oversized description each run and fails unless the plant
    is caught.

### 2. Shorter answers

Both parts are in the MCP layer, so the RPC, the SDK, `execute_script`'s
own client and every smoke keep full precision and nothing typed changes.

- **Compact text.** Tools return their answer as compact JSON text
  (`separators=(",", ":")`), registered unstructured, so the SDK neither
  indents it nor publishes an output schema per tool.
- **Rounded floats.** `_short(value)` is applied where a tool hands its
  answer back.
  - It touches Python `float` only. Ints (ids, counts, revisions), bools
    and strings (expressions, hashes, names) pass through.
  - A float keeps 6 significant figures and never fewer than 4 decimals:
    `59824.93712` becomes `59824.9371`, `0.70710678118` becomes `0.707107`.
    The floor exists because a coordinate past a metre, cut to 6 figures,
    is off by more than `on_point`'s 1e-3 mm default.
  - `|x| < 1e-12` becomes `0.0`. Inside an array of numbers (a vector, a
    matrix), so does an entry below `1e-9` of the largest.
  - **What is stored is not rounded.** A value handed back so it can be
    edited and sent again is exact: `get_state`'s `features[]`, an
    occurrence's `transform`, a frame's `matrix`. Otherwise a
    read-modify-write through the tools would move the model. The set of
    exempt keys is fixed by reading `src/remote/results/` for every struct
    a write method takes back.
  - `rpc(method, params, precise=True)` returns everything in full.
  - `INSTRUCTIONS` says in one sentence that numbers are rounded and how to
    get them whole.

### 3. Sculta for organic shapes

Side by side only: files cross, no code does.

- **A recipe page**, a new page in `docs/interchange/` (`sculta.md`), served by `help()` like
  every area document, with the short name `help('organic-shapes')`
  (`DOC_TOPICS`). It says:
  - what belongs on which side (the organic body in Sculta; every hole,
    seat, thread and mating face in Loböle);
  - declare `units("mm")` there and export STEP where the shape allows
    (exact faces, carries its unit);
  - `import_step {path, keep_origin: true}`, because an import is centred
    on its box otherwise;
  - an STL carries no unit (`units`), a GLB is metres by its format;
  - a mesh body is measured, sectioned, checked and exported, and refuses a
    B-Rep fillet by name;
  - cut the interfaces with features after the Import.
  - It links to Sculta's own documentation for its language and copies none
    of it.
- **One sentence** in `INSTRUCTIONS` and one in `WORKFLOW`'s import
  paragraph point at the page.

### 4. Build and see in one turn

After [one launch mode](one-launch-mode.md): the renderer then starts on
first use, and an instance that cannot render refuses with `no_renderer`.

- **`sheet: bool = False`** on the `rpc` tool and on `execute_script`.
  There is no `batch` tool; a batch is `rpc('batch', {...}, sheet=True)`,
  and the flag works after any method.
- After the call returns, or the script exits 0, the server calls
  `render_sheet` once, with the default four views, into a temporary file.
  The answer is the call's JSON with `sheet: {views, footer, warnings?}`,
  followed by the image as a second content block: one image, of the result
  after the whole batch.
- **A sheet that cannot be made is not an error**, because the edit has
  happened and an error reads as "nothing changed". The answer carries
  `sheet: {skipped: "<why>"}`: no renderer (the `no_renderer` refusal's
  text), a tab with nothing to render, a lost device.
- **A call that failed has no sheet, and says so.** A refusal or a
  rolled-back batch ends "no sheet: nothing was changed". A missed `expect`
  without rollback ends "no sheet with an error; the batch is applied:
  `rpc('render_sheet')` shows it".
- **`rpc('render_sheet')` returns the image** by the same helper, so the
  line in `WORKFLOW` is true for an agent with no file access.
- `WORKFLOW` step 4 names `sheet=True` as the way to build and look.
- No RPC changes: `render_sheet` stays `NotInBatch`.

### 5. Selectors inside a feature

After [joint patterns](joint-patterns.md) stage 1, which is rewriting the
same feature-input code (`RemoteModeling.cpp`, `SerializeFeatures.cpp`).

- **The field takes a query in place of the list.** `Fillet.edges`,
  `Chamfer.edges`, `Shell.open_faces` and `Draft.faces` accept either
  `[{feature_id, element}]` as today or one query object:

  ```
  {"type": "Fillet", "radius": 1,
   "edges": {"made_by": 7, "circular": true, "expected_count": 4}}
  ```

- **Keys**, in the vocabulary `list_elements` and `query_geometry` already
  use:
  - `body`, `made_by`, `role`, `entity`, `via`;
  - `geometry_type`, `circular` (circle or arc, as the SDK's);
  - `radius` with `radius_tol`, `normal` or `axis` with `angle_tol_deg`,
    `min_length`/`max_length`, `min_area`/`max_area`;
  - `between: [a, b]` for edges, each side an element name, a list of them
    or a face query;
  - `expected_count`.
- **`expected_count` is required.** A query that matches twelve edges
  where four were meant builds, looks right and is wrong. The refusal names
  the count found and the names (capped), so the corrected call needs no
  lookup. A match with no stable name is refused naming it. An unknown key
  is refused naming the accepted ones.
- **Resolved when the feature is added.** `add_feature` and
  `modify_feature` replace the query with the names it matched before the
  feature is parsed, as a Derived's named configuration is replaced by its
  id today. The stored feature, `get_state` and the file hold names: the
  format does not move, and a later regeneration follows those names like
  any other.
- **The answer says what it chose**: `resolved: {field, count, elements:
  [{feature_id, element}]}`, an optional field on the add and modify answer
  structs.
- **One resolver**, `src/remote/ElementQuery.{h,cpp}`: `list_elements`'
  maker filter and `query_geometry`'s matcher moved out of
  `RemoteMeasure.cpp`, plus `between` and `circular`. `query_geometry`
  takes the same object, so a query can be tried before it is used, and the
  two cannot disagree.
- **The contract column** of the four types becomes `object[]|object` for
  that field, so `describe`, the SDK's `FEATURE_SCHEMAS` and the request
  check agree. The file reader refuses an object there ("a query is
  resolved by add_feature; a stored feature names its elements").
- **In a batch**, a feature carrying a query reads geometry when it is
  added, so it flushes the pending regeneration first, exactly as a
  primitive placed `on` a face does (`readsGeometryNow`,
  `RemoteDispatch.cpp`). A count mismatch is a failed call: the batch rolls
  back.
- The Fillet/Chamfer, Shell and Draft rows and `WORKFLOW` step 5 show the
  query form first.

### 6. A batch that undoes itself on a bad result

- **`rollback_on?: 'regen' | 'expect' | 'both'`** on `batch`, off by
  default.
- **`regen`**: after the last regeneration, a feature failing that was not
  failing before the first call rolls the batch back. The failing set is
  compared by feature id against the one taken with the marks, so a batch
  that repairs part of a broken document is not undone for what it did not
  break.
- **`expect`**: a miss rolls the batch back.
- It is read with the rest before the first call. `'expect'` or `'both'`
  without `expect` is refused, and so is `'regen'` on a tab that is not a
  part.
- **The existing rollback is the mechanism.** `RollBackEdits(state, marks)`
  with the `EditMarks` the batch took before its first call; a throwing
  call already uses the same path. The decision sits after `flush()` and
  before `CoalesceSince`, so the handler computes the regen summary first,
  then either rolls back or coalesces.
- **The answer is a refusal**, since the document is as it was:
  - code `batch_rolled_back`;
  - the diagnostic carries the evidence that would have been in the answer:
    `regen.failed` rows with their `fits`, or `expect.checks`;
  - the sentence names the feature or the numbers and what was undone.
- **Python.** `errors.py` gains the class, a `Refused`. `sdk.Batch` and
  `App.transaction` take `rollback_on`. The MCP's "nothing was changed"
  suffix then applies unaltered, and the stage-4 "no sheet" line follows
  it.
- `batch`'s row is text (its results are open by nature): the parameter
  goes in its column, and `rpc.py` and `api/rpc-surface.json` are
  regenerated.

## Stages

Each lands on its own and leaves the app whole.

1. **The tool list** (item 1). No dependency.
2. **Shorter answers** (item 2). No dependency. It touches the same file
   as stage 1, so it lands after it rather than beside it.
3. **Sculta** (item 3). After stage 1, whose budget counts the sentence
   added to `INSTRUCTIONS`.
4. **Build and see** (item 4). After one-launch-mode lands. Stage 2's
   compact text return is what lets a tool return text and an image
   together.
5. **Selectors** (item 5). After joint-patterns stage 1 lands. The index
   line and `help('feature/Fillet')` from stage 1 are where the query form
   is documented.
6. **`rollback_on`** (item 6). After stage 4, for the "no sheet" wording.
   Otherwise independent.

## Files

- **Stage 1.**
  - `python/lobole/mcp.py`: the split, the index, `help('feature/...')`,
    `help('features')`, `_TOOL_HELP`, the trimmed descriptions, the
    `describe` index form, the refusal pointer.
  - `tests/mcp_formats_gate.py`: the budget and its plant, every `describe`
    feature type resolving to exactly one row, every announced tool having
    help.
  - `tests/agent_prose.py`: the new topics count as `help()` topics;
    `_TOOL_HELP` is scanned.
  - `tests/mcp_smoke.py`.
- **Stage 2.**
  - `python/lobole/mcp.py`: `_short`, the compact return, `precise`.
  - `tests/mcp_short_gate.py` (new, headless) and `tests/CMakeLists.txt`.
  - `tests/mcp_smoke.py`.
- **Stage 3.**
  - the new page in `docs/interchange/` (`sculta.md`); `docs/interchange/README.md` (a
    link).
  - `python/lobole/mcp.py`: `DOC_TOPICS`, `AGENT_DOCS`, the two sentences.
  - `tests/agent_prose.py`: the page's vocabulary.
  - `tests/fixtures/import/sculta/` (new): two small files Sculta wrote,
    with the script that made them beside them as text.
  - An import smoke (below).
- **Stage 4.**
  - `python/lobole/mcp.py`: `_sheet`, `rpc(sheet=)`,
    `execute_script(sheet=)`, `render_sheet` through `rpc`.
  - `tests/mcp_smoke.py`.
- **Stage 5.**
  - `src/remote/ElementQuery.{h,cpp}` (new), `CMakeLists.txt`.
  - `src/remote/RemoteMeasure.cpp`: the two handlers call the resolver.
  - `src/remote/RemoteModeling.cpp`: resolve in add and modify.
  - `src/remote/RemoteDispatch.cpp`: `readsGeometryNow`.
  - `src/remote/results/ModelingResults.h`: `resolved`.
  - `src/core/io/SerializeFeatures.cpp`: the four contract columns, the
    reader's refusal.
  - `python/lobole/rpc.py` and `api/rpc-surface.json`, regenerated by
    `tools/generate_rpc_contracts.py`.
  - `python/lobole/mcp.py`: the rows.
  - `tests/test_element_query.cpp` (new), `tests/batch_smoke.py`,
    `tests/refused_calls_smoke.py`, `tests/rpc_results_baseline.json` only
    if a field is open.
- **Stage 6.**
  - `src/remote/RemoteDispatch.cpp`: the row, the read, the decision.
  - `python/lobole/errors.py`, `python/lobole/sdk.py`.
  - `python/lobole/rpc.py` and `api/rpc-surface.json`, regenerated.
  - `python/lobole/mcp.py`: `INSTRUCTIONS`, the examples' hint.
  - `tests/batch_smoke.py`, `tests/mcp_smoke.py`.
- **Docs, as each stage lands.**
  - `docs/scripting/mcp.md`: the tool surface, format documentation,
    `execute_script`, testing.
  - `docs/scripting/rpc.md`: `batch`, `expect`, structured errors, typed
    feature specs.
  - `docs/modeling/README.md`: the blend features' query.
  - `docs/inspect/README.md`: `query_geometry`'s keys.
  - `docs/scripting/sdk.md`: `Batch(rollback_on=)`.
  - `.claude/skills/lobole-design/SKILL.md`, where it describes the loop.
  - This plan is deleted when stage 6 lands.

## Verification

Each through the path an agent uses.

- **The budget** (`mcp_formats_gate`, headless, default path).
  - The instructions plus the tool list are under the limit, and so is
    each tool.
  - The planted oversized description fails it.
- **Nothing was lost** (`mcp_formats_gate`, `mcp_smoke`).
  - The join of head, rows and tail equals `FEATURE_FORMATS`.
  - For every feature type `describe` lists, `help('feature/<Type>')`
    returns the row holding it, and that row is a substring of the join.
  - Through the transport, `help('feature/Fillet')`'s `format` equals the
    Fillet/Chamfer row exactly, and `add_feature`'s description does not
    contain it.
  - `help('feature/Filet')` is refused naming `Fillet`.
  - `help('<tool>')` returns prose for every announced tool.
  - A refused `add_feature` names `help('feature/<Type>')`.
- **`describe`** (`mcp_smoke`).
  - The size of `describe()` through the tool is under its limit.
  - `describe('add_mate')` still carries its schemas.
- **Rounding** (`mcp_short_gate`).
  - `_short` on fixed cases: an int, an id above 2^53, a bool and a string
    are unchanged; `4.3e-16` beside `50.0` is `0.0`; `1500.123456` keeps
    four decimals; a unit vector keeps six.
  - Through the transport, a `mass_properties` answer parses to numbers
    within 1e-4 or six figures of `rpc(..., precise=True)`'s, and is
    shorter.
  - The round trip that must not move anything: a feature whose distance
    is `100/3`, read with `get_state` through the tool and sent back
    unedited to `modify_feature`, leaves the stored value and the digest
    identical. The same holds for an occurrence transform read and set
    back.
- **Sculta** (a headless import smoke on the committed fixtures).
  - The STEP imports with `keep_origin: true` at the coordinates its
    script states, and a Fillet on its hole rim builds.
  - Without `keep_origin` the answer carries `recentred_by`.
  - The organic STL arrives as a closed mesh body with the stated box, and
    a Fillet on it is refused naming the mesh body.
  - A glTF fixture has the size the page claims.
  - `help('organic-shapes')` returns the page, and every name on it exists
    (`agent_prose`).
- **Sheet** (`mcp_smoke`, which has a renderer; `renders=True` once
  one-launch-mode has landed).
  - `rpc('batch', {two features}, sheet=True)` returns exactly one image
    block and a `sheet.footer` whose volume is the batch's final digest's,
    not the first call's.
  - `execute_script(sheet=True)` likewise.
  - A batch whose second call throws returns an error naming the rollback
    and "no sheet", with no image.
  - On an instance started with `LOBOLE_RENDERER=none`, the call succeeds,
    the edit is applied, and `sheet.skipped` carries the `no_renderer`
    text.
  - `rpc('render_sheet')` returns an image.
- **Selectors** (`test_element_query.cpp`, `batch_smoke`,
  `refused_calls_smoke`).
  - On a plate with four holes, `edges: {made_by, circular: true,
    expected_count: 8}` builds, and `get_state` shows eight names and no
    query.
  - With `expected_count: 4` it is refused naming the eight; the feature
    count, the undo depth and the revision are unchanged.
  - The same query through `query_geometry` and through the SDK's
    `body.edges(...)` gives the same set.
  - `between` picks the top rim of a slab.
  - A match without a stable name is refused.
  - In one batch, a sketch, an extrude and a Fillet by query build, with
    the regeneration count showing the flush.
  - A file whose Fillet holds a query object is refused on open.
  - `rpc_contracts_smoke` holds the four columns.
- **`rollback_on`** (`batch_smoke`).
  - With `'regen'`, a batch whose second feature fails to build (a fillet
    past its size) leaves the feature count, the digest, the undo depth
    and the saved flag as before. The refusal names the feature and carries
    its `fits`.
  - The same batch without the parameter stays applied, as today.
  - A batch on a part with one failure already, which adds a good feature,
    is not rolled back.
  - With `'expect'`, a volume miss is undone and the message carries the
    miss.
  - `'expect'` without `expect` is refused before any call runs.
  - Project-scope variables set in the batch are undone with it.
  - `batch_rollback_gate` still passes.
- **Suites.** `tools/test-fast.sh` on each stage. `tools/ctest -L pygui
  -j1` for stages 1, 2, 4 and 6 (`mcp_smoke`). The GUI suite is not
  affected.

## Risks

- **An agent that read formats inline now has to ask.** A first
  `add_feature` sent without reading the format fails more often. The
  index, the refusal that names the topic, the several-types form of
  `help` and the worked examples are the mitigation. The cost moves from
  every session to the sessions that use a type.
- **A client that reads only `structuredContent`** loses it when tools
  return compact text. None is known; `mcp_smoke`'s reader already takes
  either. Check Claude Code and Claude Desktop by hand once.
- **Rounding hides a real difference.** Two faces 2e-5 mm apart read as
  coincident. The floor is four decimals, a tenth of a micron; `precise`
  and `execute_script` give the rest. Verdict RPCs (`interference`,
  `check_geometry`, `expect`) judge in the app on unrounded numbers.
- **Rounding moves the model through a read-modify-write** if a stored
  value is missed by the exempt set. The round-trip tests cover the known
  pairs; a new write method that takes back what a read answered needs its
  key added, and the test for it.
- **The relative snap in arrays** zeroes a true value nine orders below
  its largest sibling (a rigid-body frequency beside elastic ones). That is
  accepted, and `precise` shows it.
- **Image tokens.** A sheet is one to two thousand tokens and half a
  second or more. It is off by default, one image per call, and never sent
  with an error. Its pixel size is the headless framebuffer's: record it in
  mcp.md when stage 4 lands.
- **A query resolved once is a snapshot.** The fillet then follows names,
  not the predicate: holes added later are not filleted. The answer's
  `resolved` and the stored names say so, and that is the same contract as
  picking in the GUI.
- **Extracting the matcher** from `RemoteMeasure.cpp` can change
  `list_elements` or `query_geometry` by accident. Their existing smokes
  run unchanged before the new keys are added.
- **`rollback_on: 'regen'` costs a second regeneration** to put the
  document back, on a long history as much as the batch itself. It is
  opt-in.
- **The budget becomes a number people raise.** The limit is in the gate
  with the reason beside it, and the gate's failure text says where a long
  text belongs: `help()`.
- **Sculta moves.** The page describes files and import parameters, which
  are ours. The fixtures are committed outputs, so no test needs Sculta
  installed.
