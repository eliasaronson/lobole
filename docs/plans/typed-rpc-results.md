# Typed RPC results: the remaining rows

## The problem

An answer declared as a struct cannot drift from its handler
([an answer is a struct](../scripting/rpc.md#an-answer-is-a-struct)): the
row's text, the server's check and the SDK's types are made from the one
declaration, and `rpc_results_gate` holds the handler to answering it.
Stage 3 converted the untyped rows module by module (374 of 387 rows answer
a struct); what is left is held to nothing:

- `measure`, `query_geometry`, `compare_geometry` (RemoteMeasure.cpp) and
  `interference` (RemoteContact.cpp): one shape per mode or kind, `measure`
  alone about 40 optional keys, built across helpers and job lambdas; a
  variant by mode each;
- `run_study` and `study_results` (RemoteSimulation.cpp): about 150 keys
  over topology, modal, thermal, static, shell, beam and frame results,
  built across RemoteSimulation.cpp, `BeamResultsJson` (RemoteBeam.cpp) and
  `ShellBodyJson` (RemoteShell.cpp);
- `import_step` (RemoteProject.cpp): a part import or an assembly import,
  the part's carrying `recognition` with its lists, `placement` and
  `up_axis` from their JSON builders, which want structs of their own
  rather than more read-backs;
- `component_status`, `claim_component`, `update_component`: the
  generator record and its revision are JSON (`Document::Generator`,
  `generated::Revision`);
- `batch` (RemoteDispatch.cpp): each call's `result` is that call's own
  answer (open by nature), and its `regen.warnings` fold repeats
  (`count`, `features`, `more`), a shape RegenWarning does not have;
- `debug_fault` and `debug_returns`, whose job is to fault or to answer a
  key the row lacks: an open struct of their own each, kept out of
  `rpc_contracts_smoke`'s schema comparison.

Two gaps found on the way, in converted rows: `add_spherical_bearing` and
`add_rod_end` (`SwivelPlaced`) are closed and lack `requirements`, so the
dispatcher's attached rows are dropped there, as `add_bearing`'s were until
it became a ProjectEdit; and `tools/rpc_params_scan.py`'s `_scopes` does not
blank string literals, so an `if (` in a message can run a branch to the end
of its handler (set_cam_setup's prose was reworded around it).

Converting them also left a few shapes open or copied that a later pass
should close:

- **No map type.** The row grammar and `RpcResult.h` have no `{string: T}`,
  so objects keyed by names the caller chose are `FreeObject`:
  `SweepPoint.values` and the sweeps' `first_failure` (whose values are a
  regular `{below?, above?}`), `SimLayup.materials`, `SettingsValues.keys`,
  `SketchImportAnswer.not_imported`. Two fixed material maps
  (`TubeStocked`, `SheetStock`) are spelt one member per material and
  refuse a material they lack (driven over every material by
  `test_answer_readback.cpp`).
- **Open data that is not the caller's.** `RequirementRow.detail` (per
  measure kind, about 30), `StudyFixRow.params` (the fix method's request)
  and `StateFeature.more` (a feature's per-type keys, a gear's or cam's
  report) are listed in `tests/rpc_results_baseline.json` as open, each
  with what typing it needs: a variant by kind.
- **Three read-back decoders.** Answers built as JSON elsewhere are read
  into their structs by local decoders: `ReadBack` in `RemoteContact.cpp`
  (contact_status' stored report), `ReadAnswer` in `RemoteAssembly.cpp`
  (strict: refuses an unknown key; `ui::CheckSeat`'s answer) and
  `ReadBack`/`ReadBackExact` in `RemoteDispatch.cpp` (the settings,
  get_state's revision and recognition). One belongs in `RpcResult.h`
  beside `Answer`, with `std::variant`. Every path of theirs that throws is
  driven by `tests/test_answer_readback.cpp` (`remote/AnswerReadBack.h`).
- **Copies to fold.** Struct builders that copy a JSON builder because the
  JSON one has other callers: `FitPrimitiveOf` (`meshfit::ResultJson`),
  `ScanComparisonOf` (`scancompare::ReplyJson`), `MinRadiusOf`
  (`partmeasure::RadiusReading::detail`), `ShellPlanOf`
  (`remote::ShellPlanJson`), and `ui::CheckSeat` / fit_bearing's other ring
  (`ui/BearingActions.cpp`), read back as above.

## The shape of the fix

Each remaining row is converted as the others were: a struct per answer in
its module's `src/remote/results/<Area>Results.h`, the row
`remote::Returns<T>()`, the handler `return remote::Answer(row)`, the wire
answer unchanged. A mutating verb's struct derives from `PartEdit` or
`ProjectEdit` (`CommonResults.h`: `regen`, `digest`, and the
`requirements` the dispatcher attaches), filled by `remote::SetRegen`; an
answer with no keys is `remote::Done` (`{}`). Drafts come from
`tools/rpc-returns-coverage.py --drafts` on a suite's log. The baseline
(`tests/rpc_results_gate.py --update`) falls with each commit.

Then the string form of `returns` goes: `MethodDoc::returns` holds only a
`ResultShape`, `ParseResultColumn` reads only the struct's text,
`rpc_returns_gate`'s check that a row's keys appear in the handler goes,
and `rpc.py` names shared TypedDicts after their struct (a deliberate SDK
change, made once). `debug_returns` keeps its undeclared key through an
open struct of its own, kept out of `rpc_contracts_smoke`'s schema
comparison; `debug_fault`, which answers by faulting, likewise.

## Files

- The modules with a row left (above), and their results headers.
- `src/remote/RpcResult.h` (the read-back, a map type if one is added),
  `src/remote/RemoteHelpers.h` (`ReturnsColumn`), `src/remote/RpcContract.cpp`,
  `src/remote/ReturnsCheck.cpp`.
- `tools/rpc-returns-coverage.py` (`--check` failing a typed row no test
  answers), `tools/generate_rpc_contracts.py`, `tools/rpc_contract.py`,
  `tools/rpc_results_scan.py`, `tests/rpc_returns_gate.py`,
  `tests/rpc_results_baseline.json`, `tests/rpc_contracts_smoke.py`,
  `tests/rpc_params_gate.py`.

## Stages

| # | what | agent-days |
|---|---|---|
| 3c | The rows above | 2 |
| 3b | The read-back decoder into `RpcResult.h`; the copies above folded; a map type, if the grammar takes one, for the name-keyed objects | 1 |
| 4 | Every row struct-backed: the string form of `returns`, `ParseResultColumn`'s text path and `rpc_returns_gate`'s truthfulness half go; shared TypedDicts in `rpc.py`, named after their struct | 1 |

`return remote::Answer(Helper(p))` still hides the helper's parameter
reads from `rpc_params_gate` (a `// rpc-params:` line stands in); a row
converted in 3c that moves its reads into a helper keeps that line.

## Verification

- Per conversion: `rpc.py` changes only where a type appeared or a named
  drift was corrected; the module's strict smokes pass (the server checks
  every answer against its struct's text).
- After stage 3c a typed row no test answers is a failing line in
  `rpc-returns-coverage.py --check` on the pygui suite's log, run by
  `tools/merge-branch.sh --full`; a type checker run on a script reading a
  misspelt nested key (`route["segments"][0]["lenght_mm"]`) flags it.
- `rpc_results_gate`, `rpc_contracts_smoke`, `rpc_results_compile_gate`,
  `inspection_typing_gate` and `test_answer_readback` pass; after stage 4
  the baseline's free-field list holds only data the caller supplied, each
  with its reason.
- The headless suite, the strict smokes, `tools/ctest -L pygui -j1` and
  `tools/ctest -C generators -L generators -j2` pass.
