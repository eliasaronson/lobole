# Typed RPC results

## The problem

An RPC's answer is written twice, by hand, in two languages that nothing
compiles against each other. The handler builds it as ad-hoc
`nlohmann::json` (`RouteJson` in `src/remote/RemoteRouting.cpp` writes
`j["length_mode"]`), and the method's `MethodDoc` row declares it again as
the `returns` string
([typed results](../scripting/rpc.md#typed-results)). The string is read
only in Python: `tools/method_doc_scan.py` takes the row's fifth field,
`tools/rpc_contract.py` parses it, `tools/generate_rpc_contracts.py` writes
it into `python/lobole/rpc.py` as `RESULT_SCHEMAS`, and a client checks an
answer against that only when it is strict (`LOBOLE_REMOTE_STRICT=1`, which
`tests/smoke_app.py` sets). The server publishes the column as written and
never reads it.

So a row that has drifted from its handler is found only on a path a strict
smoke happens to call:

- `list_routes` is documented "each as add_route answers it" and its row
  lacked `length_mode` and some fifteen other fields `add_route`'s row
  has. Every strict call on a flexible route broke; the row was corrected by
  hand, and nothing stops the next field added to `RouteJson` doing it
  again.
- A branch no smoke reaches (an optional key written under a condition) is
  checked by nothing. Neither is a call inside a `batch` (the client checks
  the batch's own answer, not its calls'), a call from the SDK or the MCP
  server outside a smoke, or a generator run.
- `rpc_returns_gate` reads the source, and only one way: a key the row names
  must appear in the handler. A key the handler adds is not flagged, because
  a scanner cannot tell a top-level key from a nested one.
- Of the 385 rows, 128 carry a typed `returns`, 5 carry prose
  (`add_retaining_ring`, `check_layout`, `check_sources`, `check_frame`,
  `check_tube`) and 252 carry nothing. The 257 are held to nothing at all.
- The typed ones are loose where it matters. Their 2221 declared fields
  include 241 `object` and 19 `any`: `segments?:object[]`,
  `checks?:object[]`, `nodes:object[]` in the very rows that drifted.
- "As X answers it" is prose. The same shape is spelt out in each row that
  carries it (the route in `add_route`, `set_route`, `insert_route_node`;
  the receipt in eleven rows; a requirement's row in four), and each copy
  drifts alone.

## The shape of the fix

### An answer is a struct

Each answer is a C++ struct declared once, with a field-list macro beside it
in the manner of `NLOHMANN_DEFINE_TYPE` and Boost.Describe
(`src/remote/RpcResult.h`):

```cpp
struct RouteSegment {
  int from;
  int to;
  double length_mm;
  std::optional<double> slack_pct;
};
LOBOLE_RESULT(RouteSegment, from, to, length_mm, slack_pct)
```

The macro generates `to_json` and the struct's shape in the row grammar
(`from:int, to:int, length_mm:number, slack_pct?:number`), from the member
types:

| C++ | grammar |
|---|---|
| `int`, `int64_t`, `uint64_t`, `size_t` | `int` |
| `double` | `number` |
| `bool`, `std::string` | `bool`, `string` |
| `std::optional<T>` | `key?:T`, the key absent when empty |
| `remote::Nullable<T>` | `T|null`, the key always present |
| `std::vector<T>`, `std::array<T, N>` | `T[]`, `T[N]`, nesting as they nest |
| a struct with `LOBOLE_RESULT` | `{...}` |
| `std::variant<A, B>` | `A|B` (three fields use one today) |
| `remote::FreeObject`, `remote::AnyValue` | `object`, `any` |

A member is named as its JSON key; a key that is a C++ keyword (`class`,
`default`, `template` occur) is spelt with a trailing underscore, which the
macro drops. `LOBOLE_RESULT_EXTENDS(RouteAnswer, RouteRow, errored_routes,
regen)` flattens a base's fields in front of its own, which is how
`insert_route_node` is "the route with `node`" without a copy.
`LOBOLE_RESULT_OPEN` marks the one `{..., *}` shape.

The result grammar uses no vocabulary, literal or range today, so the table
is the whole mapping. The macro exists because the macOS build is Apple
clang, which has no C++26 reflection; when it does, the macro's body
becomes a reflection and no struct changes.

### The row names the struct

`MethodDoc::returns` stops being `const char*` and becomes a small type
built from either a string (a row not yet converted) or
`remote::Returns<RouteAnswer>()`, which holds a function returning the
struct's column text. `describe` publishes that text in `returns` exactly as
it publishes the string today, so nothing downstream of `describe` changes.
`MayAttachRequirements` (`RemoteDispatch.cpp`), which searches the returns
string for "requirements", asks the struct instead.

The handler fills the struct and returns `remote::Answer(row)`, which is
`to_json`. A field the struct does not have does not compile, and a
required field cannot be left out under a condition, because it is a member
and not a key written inside an `if`. The handlers keep their signatures
(`std::optional<json>`, or `bool` with `json& out`).

What the dispatcher adds to any answer after the handler (`links_updated`,
`requirements`, the `regen` rows the pump merges in
`RemoteUiActions.cpp`, `receipt`) is one `Envelope` struct, applied in the
dispatcher, instead of `LINKS_UPDATED` in `rpc_contract.py` and a string
search.

### Shared shapes are one struct

`RouteRow` (with `RouteSegment`, `RouteNodeRow`, `RouteCheck`) for
`add_route`, `set_route`, `insert_route_node` and the solved fields of
`list_routes` and `route_report`; `Receipt` for the eleven rows that carry
`{schema, standing, summary, claims}`; `RequirementRow` for the four that
list one; `RegenSummary` for every mutating verb; the mate, relation,
study, print-profile and clearance rows likewise. `RouteJson`,
`CheckJson`, `ReceiptJson` and `RegenSummaryJson` become functions
returning those structs.

A row is converted with its nested parts: a route's nodes and segments, a
check's findings, a study's samples become structs in the same stage, so
the 241 `object` and 19 `any` fields of today's typed rows become types.
Where the shape differs by kind (a clearance finding, a bend-radius one
and a clip-spacing one; a sample of a motion study and of a static one),
it is a `std::variant` of structs, each with its `kind`, or one struct of
optional fields where the kinds mostly share them. No field of today's typed rows is open
by nature: each `object` is a fixed shape nobody wrote down (a mate's
`limits`, a requirement's `bound`, a fit's `hole`, a component's
generator stamp, `get_settings`' keys, which follow the settings table).
A `batch` call's answer is typed by the method it called. So the gate's
list of `remote::FreeObject` and `remote::AnyValue` fields starts empty,
and a field joins it only for data a caller supplied and gets back as
given, named with why.

### The generator reads the structs from the source

Everything made from the rows is made without a binary
(`rpc_contracts_generated`, `api_surface_gate.py --update`), and
`tools/merge-branch.sh` remakes `python/lobole/rpc.py` and
`api/rpc-surface.json` in the middle of a pick, before anything is built.
So the structs are scanned, as the rows are. Result structs live in
`src/remote/results/<Area>Results.h`, which hold nothing else and are
written in the subset a line scanner reads (one `Type name;` a line, the
types of the table above); `tools/rpc_results_scan.py` turns a struct into
its column text and refuses, naming the line, anything outside the subset.
`method_doc_scan.method_docs` resolves `Returns<T>()` through it, so
`returns` reaches `generate_rpc_contracts.py`, `rpc_returns_gate.py` and
every other reader as the string it always was.

The two readings (the macro's, in the binary; the scanner's) are held equal
by `rpc_contracts_smoke`, which already does this for request schemas:
`describe`'s `returns` for every struct-backed row equals the scanner's.

`rpc.py` keeps one TypedDict tree per method, named from the method. A
converted row's tree nests as its structs do, so the lines that change are
the `object` fields that became types; nothing else in the tree moves. Naming shared TypedDicts after
their struct is a deliberate SDK change, made once at the end.

### The server checks its own answers

Before any struct exists, and afterwards for the rows not yet converted:
with `LOBOLE_STRICT_RETURNS=1` the app validates every answer against its
row before it is sent, and a violation answers the call with a
`returns_contract` error naming the path, as a refused request is named.
This is the client's check moved to where every answer passes: a batch's
calls (`HandleSemantic` in the batch loop, `RemoteDispatch.cpp`), the pump
(`RemoteUiActions.cpp`, after `regen`, `requirements` and `links_updated`
are attached), a parked call's answer, and so every SDK, MCP and generator
call whatever the client's own setting. `tests/smoke_app.py` sets it beside
`LOBOLE_REMOTE_STRICT`, and the generator tests set it in
`tests/CMakeLists.txt`.

It needs the result grammar in C++, which today has one reader, in Python:
`remote::contract::ParseResultColumn` and `ResultSchema` in
`RpcContract.{h,cpp}` (object literals, nested arrays, `*`), validated by
the existing `ValidateInspectionValue`. For a struct-backed row the schema
comes from the struct and the check stays on: it then guards the envelope
and the `FreeObject` parts.

With `LOBOLE_RETURNS_LOG=<dir>` the app also records, per method, how many
answers were validated and which optional fields were ever present, and for
a row with no typed `returns` the keys and JSON types it saw.
`tools/rpc-returns-coverage.py` merges a run's files and names: typed rows
no call answered, optional fields no answer carried (the branches nothing
exercised), and a draft column for each untyped row from what was observed,
which is where stage 3's structs start.

### A handler cannot go back to ad-hoc JSON

`tests/rpc_results_gate.py`, beside the other row gates and on the same
branch scanner (`tools/rpc_params_scan.py`), with a planted handler it must
catch every run, as `batch_rollback_gate` has:

- in the branch of a struct-backed method every `return` is
  `remote::Answer(...)` of the row's struct, and the branch writes no
  `json{...}` or `x["key"] =` into what it returns;
- a row may not go from `Returns<T>()` back to a string, and the count of
  string and empty rows may only fall (the number is in the gate's own
  baseline file, lowered by the commit that converts);
- every `FreeObject` or `AnyValue` field is listed with its struct and the
  reason its data is open; a field not in the list fails, and the list
  only shrinks.

`tests/test_conventions.cpp` holds the header rule: a file under
`src/remote/results/` contains only result structs and their macros.

## Files

- `src/remote/RpcResult.h` (the macro, `Returns<T>`, `Answer`, `Nullable`,
  `FreeObject`, `AnyValue`), `src/remote/results/*.h` (one per module, and
  `CommonResults.h` for `RegenSummary`, `Receipt`, `Envelope`).
- `src/remote/RemoteHelpers.h` (`MethodDoc::returns`, the shared `*Json`
  helpers), `src/remote/RpcContract.{h,cpp}` (the result grammar),
  `src/remote/RemoteDispatch.cpp` (`describe`, `MayAttachRequirements`, the
  batch loop), `src/remote/RemoteUiActions.cpp` (the pump and parked
  answers), `src/remote/RemoteSession.cpp` (`Respond`).
- Every `src/remote/Remote*.cpp` with a table, in stage order.
- `tools/rpc_results_scan.py` (new), `tools/method_doc_scan.py`,
  `tools/rpc_contract.py`, `tools/generate_rpc_contracts.py`,
  `tools/rpc-returns-coverage.py` (new), `tools/merge-branch.sh` (nothing
  but a check that its remake still needs no build).
- `tests/rpc_results_gate.py`, `tests/route_results_smoke.py` and
  `tests/test_rpc_results.cpp` (new), `tests/rpc_returns_gate.py`,
  `tests/rpc_contracts_smoke.py`, `tests/test_rpc_contract.cpp`,
  `tests/test_conventions.cpp`, `tests/smoke_app.py`,
  `tests/CMakeLists.txt`.
- Docs: `docs/scripting/rpc.md` (the `MethodDoc` table, typed results),
  `docs/ui/testing.md` (the strict switch and the coverage report),
  `docs/architecture.md` (the remote layer).

## Stages

| # | what | agent-days |
|---|---|---|
| 0 | The server checks its answers: the result grammar in C++, the check at each place an answer leaves, the log and `rpc-returns-coverage.py`, on in the smokes and the generator tests; the drifts it finds corrected in the rows | 2 |
| 1 | The macro, `Returns<T>`, the scanner and its smoke, the gate; `RemoteRouting.cpp` converted whole (10 rows, all typed, nodes, segments and checks as structs) with `CommonResults.h` | 2.5 |
| 2a | `RemoteInspection.cpp`: 28 typed rows holding a third of all typed fields (`check_print`, `contact_report`, `mass_properties`, the print profiles; the check findings as a variant by kind) | 3 |
| 2b | `RemoteAssembly.cpp` (21) and `RemoteRequirements.cpp` (11): mates, relations, `Receipt`, `RequirementRow` | 1.5 |
| 2c | `RemoteSimulation.cpp` (8), `RemoteMotion.cpp` (3), `RemoteCam.cpp` (6); a study's samples as a variant by study kind | 1.5 |
| 2d | `RemoteModeling.cpp` (10), `RemoteDrawings.cpp` (10), `RemoteDispatch.cpp` (6, with `get_state` and `get_settings`), `RemoteProject.cpp` (5), the seven small modules (12) | 1.5 |
| 3 | The 5 prose rows and the 252 empty ones, module by module, each struct drafted from the stage 0 log: mostly `RegenSummary` plus an id or a path (45 `set_*`, 26 `add_*`, 20 `remove_*`, 18 `export_*`), and the UI-action answers | 4.5 |
| 4 | Every row struct-backed: the string form of `returns`, `ParseResultColumn` and `rpc_returns_gate`'s truthfulness half go; shared TypedDicts in `rpc.py` | 1 |

Stage 0 stands alone and pays first: it covers batches and generator runs
today and says how much of the surface any test answers. Stages 2a to 2d
touch one module's `.cpp` and one results header each, so two can run in
worktrees at once after stage 1; the shared helpers in `RemoteHelpers.h`
are converted in stage 1 for that reason. A header under
`src/remote/results/` is included by its module alone, so a field edit
rebuilds one `.cpp`.

Converting the typed rows, nested parts included, is 8 agent-days, the
rest 4.5, and 5 more are the check, the foundation and the removal of the
string form: about 17.5 in all.

## Verification

- **It does not compile.** `tests/CMakeLists.txt` gains a
  `try_compile`-style negative case: a handler assigning
  `row.length_modee` fails to build, and so does returning a struct with a
  required member unset by aggregate initialisation.
- **The generated file says what changed.** After each conversion
  `python/lobole/rpc.py` is byte-identical for the converted methods, or
  its diff is a drift found: the commit message names each field the row
  had wrong. Field order in a struct follows the row for that reason.
- **The regression.** `tests/test_rpc_results.cpp`: `RouteRow`'s shape
  contains every field of `add_route`'s, `set_route`'s and `list_routes`'
  route, by construction and asserted; adding a member to `RouteRow`
  changes all three rows' `describe` text. `tests/route_results_smoke.py` (new) calls
  `list_routes`, `add_route` and `route_report` on a flexible route (the
  case that broke) and inside a `batch`.
- **The check catches what it is for.** A debug-only RPC (as `debug_crash`
  is gated) answers a key its row lacks: with `LOBOLE_STRICT_RETURNS=1` the
  call answers `returns_contract` naming `/result/<key>`, directly and as a
  batch's call; without it the answer passes. `test_rpc_contract.cpp`
  parses every typed column in the tables and holds its schema equal to the
  one `rpc_contract.py` makes.
- **The two readings agree.** `rpc_contracts_smoke`: `describe`'s `returns`
  equals the scanner's text for every struct-backed row;
  `rpc_results_scan.py` refuses a planted header outside the subset.
- **The gate.** `rpc_results_gate.py` fails its planted ad-hoc handler, a
  row turned back into a string, and a new `FreeObject` field not in its
  list. After stage 4 the list holds only open data, each with its reason.
- **Nested types reach the SDK.** For a converted row, `rpc.py`'s tree has
  no `object` left where the struct has a type, and a type checker flags a
  misspelt nested key (`route["segments"][0]["lenght_mm"]`) in a test
  script.
- **Coverage.** `rpc-returns-coverage.py` over the headless suite, the
  `pygui` smokes and one generator run names the rows and optional fields
  nothing answered; after stage 3 a typed row no test answers is a failing
  line in that report's `--check`, run by `tools/merge-branch.sh --full`.
- The headless suite, the strict smokes, `tools/ctest -L pygui -j1` and
  `tools/ctest -C generators -L generators -j2` pass with
  `LOBOLE_STRICT_RETURNS=1`; `tools/bench.py compare` shows no RPC slower
  with the switch off.
