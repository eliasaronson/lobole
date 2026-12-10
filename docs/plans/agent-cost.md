# What an agent turn costs

Builds on [the MCP server](../scripting/mcp.md) (its feature index and
`help('feature/<Type>')`, its compact answers and size budget) and [the RPC
server](../scripting/rpc.md) (`batch`, `expect`, typed results).
One stage waits for another plan: [joint patterns](joint-patterns.md)
stage 1.

Nothing here is gated or justified by `benchmarks/`, which is unfinished
(CLAUDE.md, "Benchmark"). Every claim below is a size, a count or a
behaviour checked by a test on the real path.

## Problem

An agent pays for the surface before it asks anything, and again every turn.

- **A fillet needs a lookup turn first.** `Fillet`, `Chamfer`, `Shell` and
  `Draft` take element names, so the agent calls `list_elements` or
  `query_geometry`, reads the answer, and copies names into the next call.
  The SDK already selects (`body.edges(circular=True, between=...)`,
  `faces(made_by=, role=)`, `python/lobole/sdk.py`), but only client-side.
- **A batch that built the wrong thing stays applied.** `batch` rolls back
  when a call throws. A feature that fails to build, or a missed `expect`,
  leaves the batch in place; the agent spends a turn on `undo`.

## Shape of the fix

Two changes, both in the RPC, through the typed rows and their gates
(`rpc_results_gate`, `rpc_units_gate`, `rpc_contracts_smoke`).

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
  suffix then applies unaltered, and so does the "No sheet: nothing was
  changed." line of [build and see](../scripting/mcp.md#build-and-see).
- `batch`'s row is text (its results are open by nature): the parameter
  goes in its column, and `rpc.py` and `api/rpc-surface.json` are
  regenerated.

## Stages

Each lands on its own and leaves the app whole.

5. **Selectors** (item 5). After joint-patterns stage 1 lands. The
   feature index line and `help('feature/Fillet')` are where the query form
   is documented.
6. **`rollback_on`** (item 6). Independent.

## Files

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
  -j1` for stage 6 (`mcp_smoke`). The GUI suite is not
  affected.

## Risks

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
