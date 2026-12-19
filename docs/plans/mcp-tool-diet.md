# Finding an RPC by what it does

An agent on the MCP surface reaches about 440 RPCs through `rpc` and
`help`, and finds one it cannot name with `describe(query=...)`
([../scripting/mcp.md#the-tool-surface](../scripting/mcp.md#the-tool-surface)).
The listing it loads up front is already small. The search it uses to find
the rest is poor, and two refusals give a model less than they could.

## What it costs today

These figures come from `tools/list` as the mcp SDK serializes it (the
measure `mcp_formats_gate` uses), and from `describe` on a scratch headless
instance. Tokens are estimated at characters / 4.

| what | characters | ~tokens |
|---|---|---|
| `INSTRUCTIONS` | 1,623 | 400 |
| 27 announced tools | 22,767 | 5,700 |
| **loaded before the first question** | **24,390** | **6,100** |
| largest tools: `add_feature`, `list_elements`, `render_still` | 2,629 / 1,607 / 1,558 | |
| `describe()` index (25 areas, 446 methods) | 13,820 | 3,500 |
| `describe(area=...)` through the tool | 1,145 – 8,547 | 300 – 2,100 |
| `describe(all=true)` | 1,124,626 | |
| `help('add_mate')` | 12,164 | 3,000 |

`BUDGET_TOTAL` is 24,400 ([the size
budget](../scripting/mcp.md#the-size-budget)), which leaves 10 characters
of headroom.

**The listing is not worth trimming.** At about 6k tokens it is already the
size SolidCraft reached by cutting its own listing to nine tools. Dropping
the ten smallest tools (`undo`, `view`, `new_project`, `instances`,
`list_variables`, ...) would save about 5k characters, roughly 1.2k tokens,
and every one of those tools is something a person asks for in
conversation. A client that defers tool schemas until they are used
(Claude Code does) pays only for the names and `INSTRUCTIONS` up front.
This plan keeps the 27 tools and keeps the budget where it is.

**The search is where the cost is.** `describe {query}` answers every row
whose name or first sentence contains *every* word as a substring
(`RemoteDispatch.cpp`, the `matches` lambda), with no ranking and no limit:

| query | answered | what was wanted |
|---|---|---|
| `mate` | 56 rows, 13.7k chars (`estimate`, `material`, `automate`) | `add_mate` and its family |
| `section` | 16 rows; `section` is ninth | `section` |
| `thread` | 12 rows, led by `debug_crash` | the `Thread` type, `read_thread` |
| `center of mass` | 0 (the docs say "centre") | `mass_properties` |
| `bolt` | 0 (the word is past the first sentence) | `add_fastener` |
| `move occurrence` | 6 rows, none of them a placement | `set_occurrence_transform` |

The rows that do come back give parameter names but not their types. So
the next step is `describe(method=...)` or `help(...)`, at several thousand
characters for a large row.

Two refusals give a model less than they could:

- **A refused argument** names the key and the accepted keys, but not the
  types the method expects. The app already validates every contracted row
  before anything runs, with a structured diagnostic
  ([../scripting/rpc.md#structured-errors](../scripting/rpc.md#structured-errors)).
  An `rpc('set_variable', {name, expresion})` refusal reads "Accepted:
  comment, expression, name, scope". The model then has to ask `help` for
  which of those is required and what each takes.
- **A failed batch call** is named in a structured field only when some
  failure carried a diagnostic (code `batch_failed`, `failures[].call`). A
  plain refusal inside a batch, such as `delete_feature` of an id that does
  not exist, arrives with `diagnostic: null`. The call's number is then only
  in the sentence ("batch call 2 (delete_feature) failed: ..."), and
  `lobole.errors`' `.call` is empty.

## The shape of the fix

### 1. `describe {query}` ranks, and answers signatures

The ranking moves into the app, so the SDK's `App.describe(query=)`, the
CLI and the MCP tool all get the same answer. It goes in
`src/remote/MethodFind.{h,cpp}`: a pure function over `AllMethodTables()`
and `DocumentIO::FeatureTypes()`, so it can be tested without a dispatcher.

- **Words, not substrings.** Both sides are split on non-alphanumerics and
  lower-cased. A trailing plural `s` is dropped from both, and a short list
  of stop words ("of", "the", "a", "to") is ignored. `mate` then no longer
  matches `estimate`.
- **Any word scores; more words score more.** Points per query word:
  - a word of the method's name: 4 (a prefix of one: 3);
  - a word of the first sentence: 2;
  - a parameter key or the area's name: 1;
  - a word in the rest of the doc: 0.5.

  The exact method name adds 100. A feature type scores against its type
  name and field names the same way, and appears in the same list as
  `{feature_type, via: "add_feature", fields}`.
- **Best first, and deterministic.** Ties go to the shorter name, then to
  alphabetical order. The answer is `limit` rows (default 8, at most 25)
  and `total`, the number that matched at all. When nothing matches, it
  says so and points at `describe()`.
- **Spellings and plain words.** A small table maps a query word to the
  word the docs use: `center`→`centre`, `color`→`colour`, `weight`→`mass`,
  `bolt`/`screw`/`nut`→`fastener`, `picture`/`image`→`screenshot`. Each
  target must appear in some row (tested), so the table cannot point at
  nothing.
- **Each row carries `signature`.** This is the row's typed params column
  as written ([../scripting/rpc.md#typed-contracts](../scripting/rpc.md#typed-contracts)),
  for example `name:string, expression:string|number, scope?:'project'|'part', comment?:string`.
  It is exact, it already carries each unit-suffixed key
  ([../scripting/rpc.md#parameters](../scripting/rpc.md#parameters)), and
  it costs nothing to derive. A `@vocabulary` stays as its name; that
  vocabulary is in `describe(area='enums')`. `signature` is added to the
  `{query}` and `{method}` rows only, not to `{all}`.
- `describe`'s row gains `limit?:int>=1<=25`, typed like the rest. The row's
  `doc` and the index's `next` text describe the ranking.

An eight-row answer is about 2k characters. The same question asked as
`mate` today returns 13.7k.

The MCP `describe` tool keeps passing `{query}` through `describe_rows`,
which now keeps `signature` and `area`. It also adds `tools`: the announced
tools whose name matches a query word. This covers `execute_script` and
`instances`, which are not RPCs. Its description and `INSTRUCTIONS` say
"query ranks" in place of "search". They are rewritten so that the listing
stays under `BUDGET_TOTAL`, which is not raised.

### 2. A refused argument answers the method's signature

The validation stays the app's own. Its order and its diagnostics are
unchanged, and so is the SDK preflight that mirrors them
(`python/lobole/contracts.py`). In `lobole/mcp.py`, `_Server.call_tool`
adds one sentence to a refusal coded `unknown_argument`, `missing_argument`
or `invalid_argument`: "`<method>` takes {<signature>}". The signature is
read from `describe {method}` on the error path only, and cached per
attached instance the way `_app_feature_types` caches feature types. For a
batch, the method is the one the failing call names. A `params_free_form`
row adds "help('<method>') has its format" instead.

### 3. Every failed batch call is named in fields

In `RemoteServer::RunBatch` (`RemoteDispatch.cpp`), a stopped batch always throws a
`ContractError` with code `batch_failed`, not only when one of its failures
had a diagnostic. The diagnostic carries `call` (the 1-based number),
`method` and `failures` beside the sentence, which does not change.
`lobole.errors` gains `BatchFailed(Refused)` for that code, with `.call`,
`.method` and `.failures`. The MCP tool error is unchanged except for the
signature from item 2 when the failure was an argument refusal.

## Files

- `src/remote/MethodFind.{h,cpp}` (new; `CMakeLists.txt` next to
  `RemoteDispatch.cpp`): the ranker and the spelling table.
- `src/remote/RemoteDispatch.cpp`: `describe`'s `{query}` branch, its row
  (`limit`, the doc, `next`), `signature` on `{query}`/`{method}` rows, and
  the batch's thrown error.
- `src/remote/results/DispatchResults.h`: `DescribeMethod.signature`,
  `DescribeAnswer.total`, the feature-type match row.
- `python/lobole/mcp.py`: `describe_rows`, the `describe` description,
  `INSTRUCTIONS`, `_Server.call_tool`'s signature sentence.
- `python/lobole/errors.py`: `BatchFailed`.
- Generated, not edited by hand: `python/lobole/rpc.py`
  (`tools/generate_rpc_contracts.py`; `rpc_contracts_generated` fails it
  stale) and `api/rpc-surface.json` (`tests/api_surface_gate.py --update`;
  the change only adds keys, so `kApiVersion` does not move:
  [../scripting/rpc.md#the-api-version](../scripting/rpc.md#the-api-version)).
  `tools/merge-branch.sh` regenerates both when they are the only conflict.
- On landing: [../scripting/rpc.md#describe](../scripting/rpc.md#describe)
  and [#batch](../scripting/rpc.md#batch),
  [../scripting/mcp.md#the-tool-surface](../scripting/mcp.md#the-tool-surface)
  and [#a-failed-call](../scripting/mcp.md#a-failed-call), and
  [../scripting/sdk.md#errors](../scripting/sdk.md#errors) for the new
  class.

## Verification

- **Ranking, headless** (`tests/test_method_find.cpp`, `[rpc]`). A table of
  queries, each with the method or type that must come back in the top 3,
  first where it says so:

  | query | expected |
  |---|---|
  | `section` | `section`, first |
  | `mate` | `add_mate`; no `estimate`/`material` row ranks above a `*_mate` row |
  | `center of mass` | `mass_properties` |
  | `bolt` | `add_fastener` |
  | `cross section area` | `section` |
  | `rename variable` | `rename_variable`, first |
  | `chamfer` | the `Chamfer` type |
  | `gear` | `add_relation` |
  | `export pdf` | `export_drawing` |
  | `explode` | `auto_explode` |

  The same test checks that the order is the same on every run, that
  `limit` and `total` hold, and that every target in the spelling table
  occurs in some row. A planted row named after a query must rank first, or
  the test fails.
- **The listing stays in budget.** `mcp_formats_gate` keeps
  `BUDGET_TOTAL`/`BUDGET_TOOL` in characters, which is deterministic and
  needs no tokenizer, and also prints the estimate in tokens
  (characters / 4). The stated budget is the one in the table above:
  24,400 characters, about 6.1k tokens. Its planted oversized description
  still has to be caught. The new texts go through its prose scan
  ([../scripting/mcp.md#every-text-names-only-what-exists](../scripting/mcp.md#every-text-names-only-what-exists)).
- **Contracts.** `rpc_contracts_smoke` covers `describe`'s `limit` (a range
  miss is refused, and changes nothing). `rpc_params_gate` and
  `api_surface_gate` cover the row. `rpc_contracts_generated` checks that
  `rpc.py` has been regenerated.
- **Batch.** `batch_smoke`: a batch whose second call is refused with no
  diagnostic of its own (`delete_feature` of a missing id) answers
  `batch_failed` with `call: 2` and `method`, and is rolled back as before.
  The SDK raises `BatchFailed`. `rpc_contracts_smoke`'s existing
  `batch_failed` case still passes.
- **Through the transport.** `mcp_smoke` checks three things:
  - `describe(query='center of mass')` answers `mass_properties` with its
    `signature`;
  - `rpc('set_variable', {name: 'w', expresion: '1'})` returns a tool error
    that carries `set_variable`'s signature and ends "nothing was changed";
  - a failed batch's tool error names its call.
- The benchmark is not used to justify or gate any of this
  ([../scripting/benchmark.md](../scripting/benchmark.md)).
