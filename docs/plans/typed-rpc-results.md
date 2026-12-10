# Typed RPC results: the remaining rows

## The problem

An answer declared as a struct cannot drift from its handler
([an answer is a struct](../scripting/rpc.md#an-answer-is-a-struct)): the
row's text, the server's check and the SDK's types are made from the one
declaration, and `rpc_results_gate` holds the handler to answering it. The
routing and inspection modules are converted (38 rows). The other 349 rows
are still text, written a second time beside a handler that builds ad-hoc
`nlohmann::json`, and are held to their handlers only on the paths a strict
test reaches:

- 92 typed text rows, whose nested `object`/`any` fields are shapes nobody
  wrote down (a mate's `limits`, a requirement's `bound`, a component's
  generator stamp, `get_settings`' keys, a study's samples);
- 5 prose rows (`add_retaining_ring`, `check_layout`, `check_sources`,
  `check_frame`, `check_tube`) and 252 empty ones, held to nothing.

Converting the inspection rows found a drift in most files: a key the
handler writes under a condition the row lacked (`contact_report`'s
`skipped`, `mass_properties`' `skipped`), a key the row called required
that the handler leaves out (`list_tolerances`' `nominal`, `tube_schedule`'s
`outer_diameter_mm`), a value that can be null (`set_print_process`'
`print`, `check_insertion`'s `confirm`), a key nobody writes
(`set_print_process`' `confirm`). The remaining typed rows will hold as many.

## The shape of the fix

Each remaining row is converted as the routing and inspection rows were: a
struct per answer in `src/remote/results/<Area>Results.h`, its nested parts
structs too (a `std::variant` of structs where the shape differs by kind,
one struct of optional fields where the kinds mostly share them), the row
`remote::Returns<T>()`, the handler `return remote::Answer(row)`. Field
order follows the row, so `python/lobole/rpc.py` changes only where an
`object` became a type or a drift was found, and the commit names each
drift. The wire answer does not change: where the handler and its row
disagree the handler is followed, unless it answers what it did not do.
`FreeObject`/`AnyValue` stay for data a caller supplied and gets back as
given, each listed with why in `tests/rpc_results_baseline.json`, which
each converting commit lowers (`tests/rpc_results_gate.py --update`).

Also to build on the way:

- **Shared shapes become one struct when their second user converts.**
  `Receipt` and `RegenSummary` are in `CommonResults.h` already; the
  mate, relation, requirement (`RequirementRow`, four rows), study and
  print-profile rows join them. `get_state` adds `executed`/`cached` to
  `regen`, which become `RegenSummary` fields when `RemoteDispatch.cpp`
  converts.
- **Copies to fold.** Four inspection answers are built from a core
  function's JSON copied key for key into a struct builder, because the
  core function has other callers: `PrintedBodyMassOf`
  (`RemoteMeasure.cpp`) beside `remote::PrintedMassJson`
  (`RemotePrint.cpp`, which `RemoteMotion.cpp` calls), `FitPrimitiveOf`
  beside `meshfit::ResultJson`, `ScanComparisonOf` beside
  `scancompare::ReplyJson`, `MinRadiusOf` reading
  `partmeasure::RadiusReading::detail`. When `RemotePrint.cpp` converts,
  `MassPrintedBody` moves to a shared header and `PrintedMassJson` answers
  it; the core JSON builders go when nothing else calls them.
- **Reading a struct back.** `contact_status` hands back a report
  `AppState::contactReports` keeps as JSON, read into `ContactReport` by a
  local decoder (`ReadBack` in `RemoteContact.cpp`). That decoder belongs
  in `RpcResult.h` beside `Answer`, with `std::variant`, once a second
  module needs one -- or the map holds the struct.
- **`Nullable<T> x = value`** is ambiguous under GCC (the converting
  constructor against the inherited `optional::operator=`), so converted
  code writes `.emplace(v)`. `Nullable` gains an `operator=(const T&)`
  with the next edit to `RpcResult.h`.
- **The coverage report fails a typed row no test answers.**
  `tools/rpc-returns-coverage.py --check` does so once stage 3 lands, and
  `tools/merge-branch.sh --full` runs it.
- **Nested types reach the SDK.** Every converted row's TypedDict tree nests
  as its structs do; a test runs a type checker on a script reading a
  misspelt nested key (`route["segments"][0]["lenght_mm"]`) and expects it
  flagged.

## Files

- Every `src/remote/Remote*.cpp` with a table, in stage order, and its
  `src/remote/results/<Area>Results.h`.
- `src/remote/RpcResult.h` (`Nullable`, the read-back),
  `src/remote/results/CommonResults.h`, `src/remote/RemoteHelpers.h`.
- `tools/rpc-returns-coverage.py`, `tools/generate_rpc_contracts.py`
  (stage 4), `tools/rpc_contract.py`, `src/remote/RpcContract.cpp`,
  `tests/rpc_returns_gate.py` (stage 4), `tests/rpc_results_baseline.json`.

## Stages

| # | what | agent-days |
|---|---|---|
| 2b | `RemoteAssembly.cpp` (21) and `RemoteRequirements.cpp` (11): mates, relations, `RequirementRow` | 1.5 |
| 2c | `RemoteSimulation.cpp` (8), `RemoteMotion.cpp` (3), `RemoteCam.cpp` (6); a study's samples as a variant by study kind | 1.5 |
| 2d | `RemoteModeling.cpp` (10), `RemoteDrawings.cpp` (10), `RemoteDispatch.cpp` (7, with `get_state` and `get_settings`), `RemoteProject.cpp` (6), the seven small modules (10: SheetMetal 3, Templates 2, Catalog, Configurations, Print, Sources, Tube) | 1.5 |
| 3 | The 5 prose rows and the 252 empty ones, module by module, each struct drafted from `rpc-returns-coverage.py --drafts`: mostly `RegenSummary` plus an id or a path (45 `set_*`, 26 `add_*`, 20 `remove_*`, 18 `export_*`), and the UI-action answers | 4.5 |
| 4 | Every row struct-backed: the string form of `returns`, `ParseResultColumn` and `rpc_returns_gate`'s truthfulness half go; shared TypedDicts in `rpc.py`, named after their struct | 1 |

Stages 2b to 2d touch one module's `.cpp` and one results header each, so
two can run in worktrees at once; only the regenerated `rpc.py` and the
baseline count conflict, and both are remade, not merged.

## Verification

- Per conversion: `rpc.py` changes only where an `object` became a type or
  a named drift; the module's strict smokes pass (the server checks every
  answer against its struct's text), and a new smoke drives each row a
  suite did not reach.
- `rpc_results_gate`, `rpc_contracts_smoke` and `rpc_results_compile_gate`
  pass; after stage 3 `rpc-returns-coverage.py --check` passes on the pygui
  suite's log; after stage 4 the baseline's free-field list holds only
  open data, each with its reason.
- The headless suite, the strict smokes, `tools/ctest -L pygui -j1` and
  `tools/ctest -C generators -L generators -j2` pass.
