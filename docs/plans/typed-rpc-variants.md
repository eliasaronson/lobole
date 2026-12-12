# Typed RPC results: the open fields the app builds

## The problem

Every RPC row answers a struct
([an answer is a struct](../scripting/rpc.md#an-answer-is-a-struct)), and a
field left open (`FreeObject`/`AnyValue`) is listed with its reason in
`tests/rpc_results_baseline.json`. Most of those are open by nature: what the
caller supplied, answered as given, or another method's own answer. Five are
not. The app builds them, one shape per kind, yet nothing holds their keys:
not the server's check, not `rpc.py`'s TypedDicts, not a type checker on a
script that reads them. A key renamed in one of their builders reaches a
caller as a silent `None`.

| field | built by | one shape per |
|---|---|---|
| `RequirementRow.detail` | each measure kind's evidence (`src/core/Requirements.cpp`, `src/remote/RemoteRequirements.cpp`; `Evidence::detail`) | measure kind (about 30) |
| `StateFeature.more` | `DocumentIO::FeatureToJson`, plus a gear's, cam's or snap hook's report and a fitted datum's fit | feature type |
| `FeatureAdded.report` | the feature's `ReportJson` (Worm, worm wheel, CamProfile, Cradle, Boolean, SnapHook, ConvexHull) | feature type |
| `FeatureModified.report` | `SnapHookFeature::ReportJson` | feature type (with `FeatureAdded`'s) |
| `AlignImportAnswer.fit` | `importalign::Result::report` (`src/core/ImportAlign.{h,cpp}`) | alignment mode (floor, three points, principal, scale, best fit) |

Each is marked "to type" in the baseline with what typing it needs.

## The shape of the fix

Per field, a struct per kind in the module's `src/remote/results/<Area>Results.h`
and the field a `std::variant` over them (`A|B` in the row grammar), filled
from the same source the JSON comes from today:

- **Reports** (`FeatureAdded.report`, `FeatureModified.report`, the report
  part of `StateFeature.more`): one struct per `ReportJson`, filled by the
  feature itself or read back strictly (`ReadBackStrict`, as
  `StudyFixParams` is) from its JSON, so a key the builder adds that the
  struct lacks throws.
- **`StateFeature.more`**: a variant by feature type over the serialized
  parameters. The feature-type table that `describe`'s `feature_types`
  contracts come from ([typed feature specs](../scripting/rpc.md#typed-feature-specs))
  already names each type's fields; the struct per type is made from the
  same table rather than written twice.
- **`RequirementRow.detail`**: a struct per measure kind whose evidence
  carries a detail, keyed by the kind table (`Specs()` in
  `Requirements.cpp`). A detail read from an older file is read back through
  the same struct, so a key no kind writes any more is refused on read
  rather than passed through.
- **`AlignImportAnswer.fit`**: a struct per mode's report.

A variant member that a caller cannot tell apart by its keys carries the
discriminator it already has (`kind`, `type`, `mode`) beside it.

Every decoder path that throws is covered by a test that drives the real
producers, or iterates a table shared with them
(`tests/test_answer_readback.cpp`), never hand-copied JSON.

## Files

- `src/remote/results/{Requirements,Dispatch,Modeling}Results.h`, and the
  handlers filling them (`RemoteRequirements.cpp`, `RemoteDispatch.cpp`,
  `RemoteModeling.cpp`).
- The builders above, where a struct replaces their JSON.
- `tests/rpc_results_baseline.json` (the five rows go),
  `tests/test_answer_readback.cpp`, `python/lobole/rpc.py` (regenerated:
  `tools/generate_rpc_contracts.py`).

## Verification

- `rpc_results_gate` passes with the five rows gone from the baseline's
  free fields; what is left there is only data the caller supplied or
  another method's answer.
- `rpc_contracts_smoke`, `rpc_results_compile_gate`, `test_answer_readback`
  and every strict smoke pass (the server checks each answer against its
  struct).
- A type checker run on a script that misreads a nested key of one of them
  (`row["detail"]["sampels"]`) flags it.
