# Typed RPC results: the remaining rows

## The problem

An answer declared as a struct cannot drift from its handler
([an answer is a struct](../scripting/rpc.md#an-answer-is-a-struct)): the
row's text, the server's check and the SDK's types are made from the one
declaration, and `rpc_results_gate` holds the handler to answering it. Every
row that carried a typed `returns` column is now struct-backed (129), except
`debug_returns`, whose job is to answer a key its row lacks. The other 257
rows are held to nothing:

- 5 prose rows (`add_retaining_ring`, `check_layout`, `check_sources`,
  `check_frame`, `check_tube`);
- 252 empty ones, mostly mutating verbs (45 `set_*`, 26 `add_*`, 20
  `remove_*`, 18 `export_*`, 9 `delete_*`) whose answer is a
  `RegenSummary` and a `Digest` plus an id or a path, and the UI actions.

Converting the typed rows found a drift in nearly every module -- a key the
handler writes that the row lacked, a required key it leaves out, a value
that can be null -- each named in its commit. The untyped rows have never
been checked at all.

Converting them also left a few shapes open or copied that a later pass
should close:

- **No map type.** The row grammar and `RpcResult.h` have no `{string: T}`,
  so objects keyed by names the caller chose are `FreeObject`:
  `SweepPoint.values` and the sweeps' `first_failure` (whose values are a
  regular `{below?, above?}`), `SimLayup.materials`,
  `GetSettingsAnswer.keys`, `SketchImportAnswer.not_imported`. Two fixed
  material maps (`TubeStocked`, `SheetStock`) are spelt one member per
  material and refuse a material they lack.
- **Open data that is not the caller's.** `RequirementRow.detail` (per
  measure kind, about 30), `StudyFixRow.params` (the fix method's request)
  and `StateFeature.more` (a feature's per-type keys, a gear's or cam's
  report) are listed in `tests/rpc_results_baseline.json` as open, each
  with what typing it needs: a variant by kind.
- **Three read-back decoders.** Answers built as JSON elsewhere are read
  into their structs by local decoders: `ReadBack` in `RemoteContact.cpp`
  (contact_status' stored report), `ReadAnswer` in `RemoteAssembly.cpp`
  (strict: refuses an unknown key; `ui::CheckSeat`'s answer) and
  `ReadBack`/`ReadBackExact` in `RemoteDispatch.cpp` (get_settings from the
  settings table, get_state's revision and recognition). One belongs in
  `RpcResult.h` beside `Answer`, with `std::variant`.
- **Copies to fold.** Struct builders that copy a JSON builder because the
  JSON one has other callers: `FitPrimitiveOf` (`meshfit::ResultJson`),
  `ScanComparisonOf` (`scancompare::ReplyJson`), `MinRadiusOf`
  (`partmeasure::RadiusReading::detail`), `ShellPlanOf`
  (`remote::ShellPlanJson`), and `ui::CheckSeat` / fit_bearing's other ring
  (`ui/BearingActions.cpp`), read back as above. The JSON builders become
  the structs' callers or go.

## The shape of the fix

Each remaining row is converted as the typed ones were: a struct per answer
in its module's `src/remote/results/<Area>Results.h`, the row
`remote::Returns<T>()`, the handler `return remote::Answer(row)`, the wire
answer unchanged. A mutating verb's struct holds `RegenSummary regen` and
`Digest digest` (`RegenSummaryOf`, `DigestOf`, `CommonResults.h`); most
are that plus an id, so the struct is drafted from
`tools/rpc-returns-coverage.py --drafts` on a suite's log. The baseline
(`tests/rpc_results_gate.py --update`) falls with each commit.

Then the string form of `returns` goes: `MethodDoc::returns` holds only a
`ResultShape`, `ParseResultColumn` reads only the struct's text,
`rpc_returns_gate`'s check that a row's keys appear in the handler goes,
and `rpc.py` names shared TypedDicts after their struct (a deliberate SDK
change, made once). `debug_returns` keeps its undeclared key through an
open struct of its own, kept out of `rpc_contracts_smoke`'s schema
comparison.

## Files

- Every `src/remote/Remote*.cpp` with an untyped row, and its results
  header.
- `src/remote/RpcResult.h` (the read-back, a map type if one is added),
  `src/remote/RemoteHelpers.h` (`ReturnsColumn`), `src/remote/RpcContract.cpp`,
  `src/remote/ReturnsCheck.cpp`.
- `tools/rpc-returns-coverage.py` (`--check` failing a typed row no test
  answers), `tools/generate_rpc_contracts.py`, `tools/rpc_contract.py`,
  `tools/rpc_results_scan.py`, `tests/rpc_returns_gate.py`,
  `tests/rpc_results_baseline.json`, `tests/rpc_contracts_smoke.py`.

## Stages

| # | what | agent-days |
|---|---|---|
| 3 | The 5 prose rows and the 252 empty ones, module by module, each struct drafted from `rpc-returns-coverage.py --drafts`, and the UI-action answers | 4.5 |
| 3b | The read-back decoder into `RpcResult.h`; the copies above folded; a map type, if the grammar takes one, for the name-keyed objects | 1 |
| 4 | Every row struct-backed: the string form of `returns`, `ParseResultColumn`'s text path and `rpc_returns_gate`'s truthfulness half go; shared TypedDicts in `rpc.py`, named after their struct | 1 |

Stage 3 touches one module's `.cpp` and one results header per commit, so
modules convert in parallel; only `rpc.py` and the baseline conflict, and
both are remade, not merged.

## Verification

- Per conversion: `rpc.py` changes only where a type appeared or a named
  drift was corrected; the module's strict smokes pass (the server checks
  every answer against its struct's text).
- After stage 3 a typed row no test answers is a failing line in
  `rpc-returns-coverage.py --check` on the pygui suite's log, run by
  `tools/merge-branch.sh --full`; a type checker run on a script reading a
  misspelt nested key (`route["segments"][0]["lenght_mm"]`) flags it.
- `rpc_results_gate`, `rpc_contracts_smoke`, `rpc_results_compile_gate`
  and `inspection_typing_gate` pass; after stage 4 the baseline's
  free-field list holds only data the caller supplied, each with its reason.
- The headless suite, the strict smokes, `tools/ctest -L pygui -j1` and
  `tools/ctest -C generators -L generators -j2` pass.
