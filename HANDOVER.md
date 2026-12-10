# Handover: typed RPC results (docs/plans/typed-rpc-results.md), branch wttyped4

This branch was stopped partway because usage ran out. Delete this file once
the work it describes has landed.

## Done (one commit per topic, all on wttyped4)

- **Gap: SwivelPlaced** now derives from ProjectEdit, so
  add_spherical_bearing and add_rod_end keep `requirements`.
- **Blind spot and gap in tools/rpc_params_scan.py.** It now reads every
  call, nested ones included (`_calls`), so `remote::Answer(Helper(p))` is a
  hand-off it follows. `_scopes` matches braces on code with string and
  character literals blanked (`_blank_literals`). rpc_params_gate plants both
  cases every run. Seeing the hand-off exposed run_study passing its params to
  BeamResultsJson, which now takes `const RpcParams* probes` (null for
  run_study). Helpers' string literals now count toward a branch's
  literals.
- **3b: one read-back decoder.** `remote::ReadBackStrict<T>` and
  `ReadBackPartial` live in src/remote/RpcResult.h. Strict means no unknown
  key, no missing required key, matching JSON types, and the value writes
  back the same (`SameJson`, which treats NaN as equal to NaN). Variants take
  the first alternative that reads. This replaces RemoteContact ReadBack,
  RemoteAssembly ReadAnswer, RemoteDispatch ReadBack/ReadBackExact, and the
  hand-written decoders in Catalog RecordOf, Print PrintJobExportOf,
  Modeling RecognitionOf and Measure RevisionOf. AddTemplateFeature returns
  FeatureAdded directly.
- **3b: copies folded.** FitPrimitiveOf, ScanComparisonOf and MinRadiusOf
  now strictly read the output of their JSON builder. ShellPlanJson became
  ShellPlanOf, which builds SimShellPlan. LayupOf strictly reads
  LayupToJson.
- **Read-back tests.** tests/test_answer_readback.cpp covers the generic
  decoder (every refusal path), the four uncovered strict read-backs
  (recognition lists, catalog record, the print job summary in both forms),
  fit_primitive (every kind), min_radius and the layup.
  test_mesh_deviation.cpp drives compare_scan's read-back. New
  `readback::*` hooks are in src/remote/AnswerReadBack.h.
- **3b: map type `{*:T}`.** A `std::map<std::string,T>` member maps to
  `{*:T}`. It is implemented in RpcResult.h, RpcContract.cpp (map schema
  uses additionalProperties), InspectionContracts.h,
  tools/rpc_contract.py, tools/rpc_results_scan.py,
  tools/generate_rpc_contracts.py (`dict[str, T]`) and
  python/lobole/contracts.py. Fields retyped with it: SweepPoint.values,
  first_failure (SweepFailure/SweepBound), SettingsValues.keys,
  DescribeAnswer.constraint_value_units and .materials (DescribeMaterial),
  SimLayup.materials (SimPlyMaterial), SketchImportAnswer.not_imported and
  PrintJobObject.slicer.
- **3c rows converted:** component_status, claim_component and
  update_component (ComponentGenerator, ComponentRevision, ComponentStatus,
  ComponentClaimed, ComponentUpdate); import_step (ImportStepAnswer);
  query_geometry (GeometryQueryAnswer); compare_geometry
  (CompareGeometryAnswer); batch (BatchAnswer, with its body moved to
  `RemoteServer::RunBatch`); interference (InterferenceAnswer and friends in
  ContactResults.h); measure (MeasureAnswer). That leaves 386 of 390 rows
  typed.

## Wire answers changed

None intended. One edge case: component_status on a hand-edited generator
stamp that lacks a key now reads that key as "" instead of omitting it.

## Left

- **3c:** run_study and study_results (~150 keys; drafts are in
  `tools/rpc-returns-coverage.py --drafts` output from a suite run with
  `LOBOLE_RETURNS_LOG`). BeamResultsJson (RemoteBeam.cpp) and ShellBodyJson
  (RemoteShell.cpp) need to become struct builders first.
- **3c:** debug_fault and debug_returns stay text by design. Each needs an
  open struct of its own, kept out of rpc_contracts_smoke's schema
  comparison.
- **4:** remove the string form of `MethodDoc::returns`, the text path of
  ParseResultColumn, and the truthfulness half of rpc_returns_gate. Name
  shared TypedDicts in rpc.py after their structs. Retype
  RequirementRow.detail, StudyFixRow.params and StateFeature.more with
  variants by kind.
- **Docs:** fold into docs/scripting/rpc.md "An answer is a struct" the map
  type, ReadBackStrict and the new rows, and update docs/architecture.md.
  Keep the plan until run_study, study_results and stage 4 land; trim what
  this branch did out of the plan.
- **Not run on this branch:** the rebase onto main, `tools/test-fast.sh` and
  `tools/ctest -L pygui -j1` on the final head.

## Test state at the last run

- Before the 3c commits: all 156 `-R smoke -LE gui` smokes and all 17 pygui
  tests passed.
- After each 3c commit: the rpc gates (params, results, returns, contracts
  generated and smoke, api_surface) and the area smokes for that commit
  passed. The last commit's batch, fuzz, replay, template, pattern and
  hostile-params smokes passed too.
- `test_answer_readback` passed.

## Surprises

- Compiles were killed with "Terminated signal" three times, apparently from
  memory pressure. Rerunning tools/build.sh fixed it each time.
- `rpc_results_gate` flags any `json x =` / `json{` / `json(` inside a typed
  branch. Internal JSON in a branch therefore uses `auto` or moves into a
  helper, which is why batch moved into RunBatch.
- A typed row whose `remote::Returns<>` was forgotten (batch) passes every
  gate silently. The baseline count of text rows is the only signal.

## Exact next step

1. Rebase onto main.
2. Run tools/build.sh, then tools/test-fast.sh, then
   `tools/ctest -L pygui -j1`.
3. Convert run_study and study_results.
