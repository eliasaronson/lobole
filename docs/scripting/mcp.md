# The MCP server

`lobole.mcp` (`python/lobole/mcp.py`) exposes a running Loböle instance to
any MCP client (Claude Code, Claude Desktop, a custom agent). It is a stdio
server built on the official MCP Python SDK's `MCPServer` (mcp 2.x), a thin
layer over `lobole.client`: every tool ends in an RPC ([rpc.md](rpc.md)).

## Setup

Claude Code sessions started in this repo pick the server up from the
checked-in `.mcp.json`, which runs it through `tools/nix-run` (the `mcp` package
comes from `shell.nix`, or on macOS from the venv `packaging/macos/deps.sh`
makes). For other clients:

```
claude mcp add lobole -- env PYTHONPATH=/path/to/checkout/python python3 -m lobole.mcp
```

No port is needed; see "Finding the app" below. `--port` or `$LOBOLE_PORT`
(the flag wins) pins one instance.

### Installing without the checkout

The repo root `pyproject.toml` builds the `lobole` package (`python/lobole/`)
with three console scripts: `lobole-mcp` (the server), `lobole-remote` (the
CLI client) and `lobole-photo`
([photos to a reference mesh](../interchange/photos.md), which needs the
`photo` extra: `uv tool install '/path/to/checkout[photo]'`):

```
uv tool install /path/to/checkout       # or: uvx --from git+<url> lobole-mcp
claude mcp add lobole -- lobole-mcp
```

A release publishes it to PyPI (`uv tool install lobole`); between releases,
install from a path or a git URL. `mcp` is pinned to the 2.x line
(`>=2,<3`), the SDK `shell.nix` gives and so the one every test here runs:
1.x has no `MCPServer`, and the next major is a migration of the server, not
a loosened pin. `packaging_smoke` builds the wheel and imports every module
from it alone, and checks it carries the documents `help()` serves.

## Finding the app

The server resolves which instance to talk to, in this order:

1. **`--port` / `$LOBOLE_PORT`** — a pin. It never falls back to
   discovery, so a client told to drive one app cannot drift onto another.
2. **Exactly one running instance** in the registry
   ([README.md](README.md#the-instance-registry)) — attach to it.
3. **Several** — refuse, listing them with their modes. Guessing would answer
   questions about a document the user is not looking at.
4. **None** — autostart (below), or, with autostart off, refuse naming the
   exact start command for a Loböle that is actually installed here.

Attaching is not owning. An instance another tree started answers the
tools that only read; one that would change it (an open, an edit, a
screenshot) is refused before it is sent (`ForeignInstance`, naming whose
it is), unless the server runs with `LOBOLE_DRIVE_ANY_INSTANCE=1`
([README.md](README.md#the-instance-registry)). A server run from a source
checkout treats an app a human opened the same way; an installed one
drives it.
The instance it autostarts is its own tree's.

It connects lazily on the first tool call and reconnects across a
connection found dropped before a call is sent ([a failed
call](#a-failed-call)), so registering it before the app is running is
fine.
`describe` and `execute_script` report what they attached to (`attached`:
"Loböle on port 9090: bracket.lob (unsaved changes), gui"), and the
`instances` tool lists what is running. That line comes from `ping`, live.

### Autostart

With nothing running, the server spawns `lobole --headless --remote 0`,
waits for the child to announce its kernel-chosen port under its pid, or a
pid it started (an AppImage's runtime and `flatpak run` run the app as their
own child), attaches to it, and kills it when the server exits. The binary is
probed, not assumed:
`build/lobole` beside the server, then `lobole` on `PATH`, then the
flatpak `org.lobole.Lobole`. The conditions are what make it
safe:

- It triggers only when discovery finds nothing — a pinned port or any live
  instance always wins.
- The child is headless: there is no window to stand beside the user's own,
  and it still renders, starting its renderer the first time a tool asks
  for pixels (so a session that only models never loads a driver).
- The child gets a scratch `XDG_CONFIG_HOME` seeded with the real
  `settings.json` and `machines/` directory by name — never the whole
  directory, which may hold other credentials — so `set_settings` cannot
  rewrite the human's preferences and a CAM setup still finds its machine.
- It dies with the server. A spawn that exits or never announces raises with
  the tail of the child's own log.

`--no-autostart` or `LOBOLE_AUTOSTART=0` turns it off.
`mcp_autostart_smoke` pins that no process or registry entry outlives the
server.

## The tool surface

The announced tools are what a person asks an assistant for in a
conversation, plus two doors to everything else. The `@mcp.tool`
functions in `lobole/mcp.py` are the authority; grouped:

| group | tools |
|---|---|
| meta | `describe`, `help`, `rpc`, `execute_script`, `instances` |
| inspect | `get_state`, `check_geometry`, `measure`, `mass_properties`, `list_elements` |
| variables | `list_variables`, `set_variable` |
| look at it | `screenshot`, `render_still`, `view`, `set_camera`, `set_section`, `set_render_options` |
| project | `new_project`, `open_project`, `save_project`, `export_stl`, `export_step` |
| author | `add_feature`, `modify_feature`, `delete_feature`, `undo` |

Everything else — assemblies and mates, relations, motion studies, drawings,
FEM and topology studies, configurations, sketch constraints and ops,
checkpoints and history, tolerances, sections, CAM, the raw GUI actions — is
reached with **`rpc(method, params)`** and documented by **`help(method)`**.

- `rpc` sends the call straight to the app: its `describe` row is the
  contract and its defaults the only ones, so an RPC newer than this file
  works the day it lands. An unknown name comes back with close matches.
  `ui_action` is the one name that is this server's own, a door to the
  GUI-action RPCs.
- `help(method)` returns the app's own `describe` row — its parameters,
  `param_types` (each key's type in words, for a method with a typed
  contract, [rpc.md](rpc.md#typed-contracts)) and what comes back — with
  this server's longer prose in place of the row's one-liner where it keeps
  some (`_reference` in `lobole/mcp.py`: prose, never a wrapper). The lookup
  is `lobole.client.method_help`, which the python client's `help` also is.
  `help` also serves the documents the texts cite and the worked examples
  ([served documents](#served-documents), [worked examples](#worked-examples)).
- An announced tool in front of an RPC takes exactly that RPC's keys and
  passes only the ones given, so every default is the app's;
  `mcp_formats_gate` holds each tool's signature to its row.
- A tool's description says what it is for, what comes back and the one
  trap. The rest of its prose is `_TOOL_HELP[name]` (the `_tool`
  decorator's `more`), which `help('<tool>')` returns after the
  description, beside the app's row for a tool in front of an RPC.
  `add_feature`'s description carries `FEATURE_INDEX`, every feature type
  in a few words, not the formats ([format documentation](#format-documentation)).
- `describe()` through the tool is the app's index
  ([rpc.md](rpc.md#describe)): the areas, each with one line and its
  method names. `describe(area=...)` answers rows cut down by
  `describe_rows`: each method's name, its doc to the first sentence, its
  parameter keys, and a feature type's field names; the whole row,
  `returns` and schemas included, is `describe(method=...)`'s, and a
  feature type's `contract` is in `help('feature/<Type>')`.
- An agent that needs a method it cannot name asks
  `describe(query='<what it does>')`. The app ranks
  ([how a query ranks](rpc.md#how-a-query-ranks)), and `query_rows` answers
  ONE list, `matches`, best first: a method as `{name, area, doc,
  signature}` (the doc to its first sentence, the signature its typed
  params column), a feature type as `{feature_type, via: "add_feature",
  fields}`; with `total`, how many matched, and `tools`, the announced
  tools a word of the query names that are not RPCs (`execute_script`,
  `instances`). `limit` (default 8, at most 25) asks for more. Eight rows
  are about 2k characters, where `mate` once answered 56 rows and 13.7k by
  substring.
- `screenshot` and `render_still` return the image inline, and so does
  `rpc('render_sheet')`; `sheet=True` on `rpc` and `execute_script` adds
  one after the call ([build and see](#build-and-see)).
- A refusal reaches the model with its text (`Error executing tool <name>:
  <the app's message>`), naming what is accepted. mcp 2 passes a tool's own
  message on only for its `ToolError` and reduces anything else to the bare
  prefix, so `_Server.call_tool` turns the `RuntimeError` (every
  `lobole.errors` refusal is one), `ValueError` and `OSError` the tools raise
  into one; any other exception is a bug here and stays a logged crash.
- A call is never sent twice ([below](#a-failed-call)).
- An error from an RPC this file does not list keeps its class (a
  refusal, a missed `expect`), so its tool error says whether anything
  changed; the close matches are added only to the app's "unknown method".
- Tool calls run one at a time, in the order they arrive. mcp 2 runs each
  request as its own task and a sync tool on a worker thread, and two calls
  sharing the one app connection from two threads would interleave their
  JSON-RPC.

Keeping most RPCs behind `rpc`/`help` keeps the schema bulk every client loads
up front small; the `rpc-only` benchmark arm measures that trade
([benchmark.md](benchmark.md)).

`ui_action` (through `rpc`) needs the ImGui Test Engine. `ping` reports
`ui_actions` separately from `mode`, because they are two
questions: `mode` says whether a rendered frame exists, `ui_actions` whether
this build can drive its GUI.

### Tool hints

A tool carries the protocol's hints (`_hints` in `lobole/mcp.py`), and only
those that are certain: a client may skip its confirmation on one, so a wrong
one is worse than none. What is not said keeps the protocol's default, the
cautious end: not read-only, destructive, not idempotent, open world.

| hint | tools |
|---|---|
| read-only | `describe`, `help`, `instances`, `get_state`, `list_variables`, `mass_properties`, `check_geometry`, `measure`, `list_elements` |
| not destructive, idempotent | `view`, `set_camera`, `set_section`, `set_render_options`: how the model is looked at, set to what the call says |
| not destructive | `add_feature`, which only appends |
| not open world | every tool but `rpc` and `execute_script` |
| none | `rpc` and `execute_script`, which can reach any RPC (and a script anything at all) |

- **Read-only is never written by hand.** `_tool` records the RPCs a tool
  sends (its own name, or `reaches=`), and the hint is given when every one
  is `ReadOnly` in the app's method table (`lobole.rpc.READ_ONLY`, generated
  from it).
- **`mcp_formats_gate` holds it to the code**: the RPCs each tool's function
  can send, read from the source through the functions it calls, are among
  the ones declared; a read-only tool's are `read_only` in the running app's
  `describe`; a door to any RPC claims nothing. It plants one of each.
- **Left unmarked in doubt**: `screenshot`, `render_still` and the exports
  write a file, over one that is there; `set_variable` and `modify_feature`
  replace what was; `delete_feature`, `undo`, `new_project`, `open_project`
  and `save_project` plainly do more than add.
- The first call of a session, a read-only one too, may start a private
  `--headless` instance ([autostart](#autostart)). It touches no document of
  the user's.

### Shorter answers

A tool answers compact JSON text (`_answer`: `separators=(",", ":")`),
registered unstructured, so the SDK neither indents it (mcp 2 writes a
dict with `indent=2`, a vector as three lines) nor publishes an output
schema per tool. Its floats go through `_short` first:

- a Python `float` keeps 6 significant figures and never fewer than 4
  decimals (`59824.93712` is `59824.9371`, `0.70710678118` is
  `0.707107`): a coordinate past a metre cut to 6 figures would be off by
  more than `on_point`'s 1e-3 mm default;
- `|x| < 1e-12` is `0.0`, and inside an array of numbers (a vector, a
  matrix) so is an entry below 1e-9 of the largest: the `4.3e-16` beside a
  `50` is noise. That also zeroes a true value nine orders below its
  largest sibling, which `precise` shows;
- ints (ids, counts, revisions), bools and strings (expressions, hashes,
  names) pass through;
- what is handed back to be edited and sent again is exact: the values of
  `_EXACT_KEYS`, every compound value a read answers that a write method
  takes whole (`get_state`'s `features`, an occurrence's `transform`, a
  frame's `matrix`, a route's `nodes`, a configuration's
  `mate_overrides`, ...; the list in `lobole/mcp.py` says which write each
  feeds). Otherwise a read-modify-write through the tools would move the
  model. A new write method that takes back what a read answered needs its
  key there, and a round trip in `mcp_short_gate`.

`rpc(method, params, precise=True)` answers every digit. Only this layer
rounds: the RPC, the SDK, `execute_script`'s own client and the verdict
RPCs (`interference`, `check_geometry`, a batch's `expect`), which judge in
the app on unrounded numbers, are unchanged. `INSTRUCTIONS` says so in one
sentence. A `mass_properties` answer on one body went from 3262 characters
(indented, every digit) to about 1100. A client that read only
`structuredContent` would now see nothing; none is known, `mcp_smoke`'s
reader takes either, and Claude Code reads the text (checked by hand with
`claude -p` against a scratch instance).

### The size budget

The instructions and the tool list load into every session before the
agent asks anything, so `mcp_formats_gate` measures them: the server's
`INSTRUCTIONS` plus every announced tool as `tools/list` serializes it
(name, description, input schema, hints), and each tool alone, against
`BUDGET_TOTAL` and `BUDGET_TOOL`. With the SDK it measures the real list;
without it, the descriptions. The limits sit at what the slimmed list
measured plus 5% (the schemas' `title`s, each its key's name again, are not
sent: `_untitled`), and the failure says where a long text belongs:
`_TOOL_HELP` for a tool, `FEATURE_ROWS` for a feature type. Each run plants
an oversized description and fails unless the budget catches it. The
budget is in characters, which needs no tokenizer and measures the same
everywhere; the gate prints the estimate in tokens beside it (characters /
4: 24,400 characters is about 6.1k tokens). It is trimmed, never raised: a
new text pays for itself by cutting another.

### A failed call

`_call` sends each call once. It reconnects and sends again only when the
connection was found closed before the call was written
(`ConnectionLost.sent` false: the app restarted, or dropped an idle
connection), which the client checks before every write. A connection lost
after that, or a timeout, reaches the model with its message, which says
what is known ([the SDK's errors](sdk.md#errors)): a timeout, that the app
is still running the call and it must not be sent again; a loss mid-call,
that whether it was applied is unknown and `get_state`'s revision tells. It
used to catch every `OSError`, which a timeout and a loss both are, and send
the same call again on a new connection, so a slow `add_feature` landed
twice. A refusal's tool error ends "nothing was changed, so it is safe to
send again corrected" (and, asked with `sheet=True`, says there is no
sheet: [build and see](#build-and-see)). A refused `add_feature` or `modify_feature` then
says where the format of the type it sent is: "`help('feature/<Type>')`
has its format" (`help('features')` for a type that does not exist).
`client_transport_smoke` counts the sends.

A refused argument (`unknown_argument`, `missing_argument`,
`invalid_argument`) names the key and the keys accepted, but not their
types, so `_Server.call_tool` adds the method's signature before that
ending: "set_variable takes {name:string, expression:string|number, ...}."
For a failed batch, the method of the call that failed; for a free-form
row, "help('<method>') has its format". The signature is read from
`describe {method}` on the error path only, cached per attached instance;
the validation, its order and its diagnostics stay the app's (and the
SDK's preflight, which mirrors them). A failed batch call is named in the
error's fields as well as its text: [rpc.md](rpc.md#batch).

### `execute_script`

Runs a Python snippet in a subprocess with `d` pre-bound to a connected
`lobole.client.Client` on the attached instance. `LOBOLE_PORT` is set,
the `lobole` package is on `sys.path` (so `lobole.sdk` imports), stdout and stderr come
back capped at 20000 characters each, relative paths land in a returned
scratch `cwd`, and `timeout` (default 120 s) bounds long solves. This is the
path for building a part with loops or computed arguments — one round trip
instead of a tool call per step — for an agent that has no shell of its own.
It is the same trust domain as `rpc`: the same instance, the same powers,
gated by the MCP host's tool approval. The script's client is the app's
own, so its numbers are never rounded ([shorter answers](#shorter-answers)).
A script that exits 0 is not thereby one that built what it was
for: `expect` (the keys of a batch's [`expect`](rpc.md#expect)) is judged
by `check_expect` after it, and a miss is a tool error naming each number,
with the script's output attached.

### Build and see

`sheet: bool = False` on `rpc` (any method; a batch is `rpc('batch',
{...}, sheet=True)`) and on `execute_script` builds and looks in one turn.
After the call returns, or the script exits 0, the server calls
`render_sheet` once, with its default four views (iso, front, right, top),
into a temporary file (`_sheet` in `lobole/mcp.py`). The answer is the
call's JSON with `sheet: {views, footer, warnings?}`, followed by the image
as a second content block: one image, of the document after the whole
call, so a batch's footer is its final digest's, not its first call's.

- **A sheet that cannot be made is not an error**, because the edit has
  happened and an error reads as "nothing changed". The answer carries
  `sheet: {skipped: "<why>"}`: the `no_renderer` refusal's text on an
  instance that cannot render, "nothing to render" when every view came
  back blank (an empty tab), a lost device's message.
- **A call that failed has no sheet, and says so.** A refusal, a
  rolled-back batch among them (one undone by `rollback_on` too:
  [rpc.md](rpc.md#a-batch-that-undoes-itself)), ends "No sheet: nothing was
  changed." A missed `expect` (the batch stays applied) ends "No sheet with
  an error; the batch is applied: `rpc('render_sheet')` shows it. Send it
  with rollback_on: 'expect' and a miss undoes it." A script that
  exits non-zero answers `sheet: {skipped}` naming its exit status.
- **`rpc('render_sheet')` returns the image** by the same helper, the
  answer without the temporary `path` (a `path` the caller gives is kept,
  and named).
- `render_sheet` stays `NotInBatch`: the sheet is this server's second
  call, never part of the batch.

**Its size.** Each tile is the viewport: on a `--headless` instance the
fixed 1280 x 720 framebuffer, so the sheet is 2572 x 1502 px with a
two-line footer (a part; an assembly's adds a line), about 200 KB of PNG;
on a windowed instance the tiles are its viewport's size. A client scales
it down (Claude's API to 1568 px on the long side, about 1,900 tokens), so
it is off by default and one image per call.

### The workflow prompt

One MCP prompt, `modeling-workflow`, teaches the loop. Most clients let
only the user invoke a prompt (in Claude Code it is the slash command
`/mcp__lobole__modeling-workflow`), so the model could not fetch it itself:
`help('modeling-workflow')` answers the same text (`WORKFLOW`), and the
server's `INSTRUCTIONS` send the agent there before it models. The loop:
variables first,
constrain fully, read each mutating response's `regen` and `digest`, verify
with `mass_properties` and then look, building and looking in one call with
`sheet=True` ([build and see](#build-and-see)), gate assemblies on
`contact_report`, run `check_literals` on a part built from literals (and
`extract_variables` to name them,
[../variables/README.md](../variables/README.md#literals-that-should-be-expressions)),
read `get_state`'s selection before acting on "this" or "the selected" and
ask rather than guess when it is empty, select a blend's edges (a Shell's
or a Draft's faces) by one query inside the feature, with its
`expected_count`, rather than a lookup turn first
([selecting by query](../modeling/README.md#selecting-by-query)), state what the design is for as
[requirements](../requirements/README.md) and check them before delivering
(only `pass` is met), give a part that carries a load a static study of each
way it is loaded and a [buckling](../simulation/README.md#buckling) study of
each load that compresses something, with requirements on
`factor_of_safety` and `buckling_factor`, judge a study before quoting it
(`check_sim_geometry` before meshing, suppressing with `set_sim_geometry`
what is smaller than its elements, `check_study`, the mesh report, whether the peak settled or sits on a
support's edge, `stale`, and what the model leaves out), and before
delivery run [`check_model`](../inspect/README.md#checking-a-whole-model),
report what it did not check, and go through
[the review checklist](../inspect/review-checklist.md) for what needs eyes.
A primitive is only for a solid a sketch would make identically. Its
manufacturing rules are scoped to the process: the FDM defaults to a
printed part, and the delivery close names what each kind of part is made
from (a printed part's STL or 3MF and recipe, a machined part's STEP and
drawing, a sheet part's flat-pattern DXF, a tube frame's cut list, an
assembled product's project, BOM and renders). A model of a real product
is sent to [designing a real thing](../modeling/design-realism.md)
(`help('design-guide')`): real shapes, hollow fluid parts with hoses on
their fittings, nothing floating (`check_attachment`), systems as
sub-assemblies, honest mass, every load direction, and a critical look at
renders. An organic body is sent to
[a mesh modeller beside the app](../interchange/sculta.md)
(`help('organic-shapes')`); the instructions say so too.
Changing it changes what the benchmark measures.

What it tells an agent it can rely on is held by a test. A claim with no
test is taken out of the prompt rather than left in untested.

| claim | pinned by |
|---|---|
| every call that rebuilds the part answers `regen` and a `digest`; a batch one for the whole | `rpc_digest_gate` (every handler, from the source), `workflow_claims_smoke` (`set_variable`, `batch`), `strict_inputs_smoke` |
| a broken feature is named in the call's own `regen` | `regen_honesty_smoke` |
| unknown fields are refused, naming the accepted vocabulary | `strict_inputs_smoke`, `refused_calls_smoke` |
| `describe` lists every feature type's params | `mcp_formats_gate`, `mcp_smoke` |
| `set_rollback` shows an intermediate state, its digest the bodies as of the bar | `workflow_claims_smoke` |
| `check_literals` names a literal equal to a variable, and a sketch or frame on a world plane where a face lies | `literals_smoke` |
| `get_state` carries `selection` and `selection_items` | `workflow_claims_smoke` |
| a buckling study's `buckling_factor` (and `factor_of_safety`) is its governing factor; a study requirement never checked is `unchecked` | `buckling_smoke` |
| `sheet=True` on `rpc` or `execute_script` answers one four-view image of the result; `rpc('render_sheet')` the image | `mcp_smoke` |
| the GUI-driving RPCs need a window; headless renders, starting its renderer when first asked | `remote_smoke`, `offscreen_smoke`, `lazy_renderer_smoke` |
| a batch given `expect` answers `expect.ok`, or an error naming each number missed with the batch applied | `batch_smoke` |
| a batch with `rollback_on` undoes itself on a feature it broke or a missed `expect`, and the tool error says nothing was changed | `batch_smoke`, `mcp_smoke` |
| a Fillet's edges (a Shell's, a Draft's faces) take one query with `expected_count`, resolved to the names stored; another count is refused naming what matched, nothing changed; a query in a batch sees the geometry before it | `test_element_query`, `batch_smoke`, `refused_calls_smoke` |
| `help('examples')` lists builds that run to their stated numbers | `agent_examples_smoke`, `mcp_smoke` |
| `help('review-checklist')` serves the checklist | `mcp_smoke`, `packaging_smoke` |
| `help('modeling-workflow')` serves `WORKFLOW`, and the instructions send the agent there | `mcp_smoke`, `mcp_formats_gate` |
| `help('design-guide')` serves the design guide | `mcp_smoke`, `mcp_formats_gate` |
| an organic body comes from a mesh modeller, `help('organic-shapes')` says how | `sculta_import_smoke`, `mcp_formats_gate` |
| `check_model` finds each kind of fault, worst first, and names what it did not check | `check_model_smoke` |
| `check_attachment` lists every part nothing holds to the ground | `attachment_smoke` |
| every name it uses is an announced tool or a registered RPC | `mcp_formats_gate`, `mcp_smoke` |

The last row is the drift gate, and it covers every text, not only this
one ([below](#every-text-names-only-what-exists)). The prompt names no
port: the human's instance is the registry's `gui` one the agent did not
start.

### Every text names only what exists

An agent on this surface reads prose, and copies the names in it. Every
text it reads is held to the method tables by `tests/agent_prose.py`, run
over all of them by `mcp_formats_gate` (headless, the default path):
`WORKFLOW`, the server's `INSTRUCTIONS`, `FEATURE_FORMATS`,
`FEATURE_INDEX`, `CONSTRAINT_FORMATS`, every announced tool's description
and its `_TOOL_HELP`, every `_reference` text `help()` serves, every `describe` row's prose, and the
served documents an agent is sent to follow ([below](#served-documents)).

`unknown_names(text, describe, tools, vocabulary)` returns what nothing
registers:

- a `snake_case` word that is not a method, a tool, a key or a value
  `describe` publishes (parameters, `returns`, every key and enum value of
  the request and result schemas, the feature types' contract keys and
  `params` text, and its name lists: mate types, material slugs, ...), nor a
  word of that text's entry in `VOCABULARY`, which says where each comes
  from; an `x_expr` counts as the twin of `x`;
- whatever `rpc('x')` or `help('x')` names that is not a method, a tool or
  a `help()` topic (a document's short name, `examples`, `features`);
- a type in `help('feature/A,B')` that `describe` does not list;
- a key in `rpc('m', {a, b})`'s braces that `m`'s row does not take.

The prompt texts (`WORKFLOW`, `INSTRUCTIONS`, the format texts and the
feature index) are
held to that alone. The rest describe what a call answers, which `describe`
publishes only where a row states `returns`, so for them a word the app's or
the package's source writes as a quoted literal (`"peak_at"`) counts as
existing too: a renamed key, whose old literal is gone, is still caught. The
gate plants a call, a word and a key in one text of each kind and fails
unless all three come back. `mcp_smoke` keeps what only the transport
shows: the prompt it is served is `WORKFLOW`, and names nothing the
announced tools and the app lack.

### Served documents

The prompt and the `describe` rows cite `docs/...` pages: the review
checklist, a section of the simulation README. An agent on this surface
alone (`uv tool install`, no checkout) could not open one, so `help()`
serves them: `help('docs/simulation/README.md#buckling')` returns that
section (from its heading to the next of the same level), the path alone
the whole page, `help('review-checklist')` the checklist and
`help('design-guide')` [designing a real thing](../modeling/design-realism.md)
and `help('organic-shapes')` [organic shapes from a mesh
modeller](../interchange/sculta.md) by their short names (`DOC_TOPICS`). `help()` with no argument lists every served document.
They are every area document under `docs/`, the plans left out, shipped in
the wheel as package data (`pyproject.toml` maps `lobole._docs` to `docs/`;
in the checkout they are read where they are), and `packaging_smoke` holds
the wheel to carrying each one and `help` to reading the wheel's.

`mcp_formats_gate` fails on a `docs/` path in any agent-facing text that
`help()` does not serve, or whose `#anchor` names no heading there (the
anchor rule is the `[docs]` convention test's); a served document's own
relative links count as its citations. The served documents an agent is
sent to follow (`AGENT_DOCS`: the checklist, the design guide and the organic-shapes page) are scanned for names with the
other texts; the rest are reference pages written for this repo's
developers, full of test and GUI ids, and are held to their citations only.

### Worked examples

The prompt teaches by fragments; `EXAMPLES` in `lobole/mcp.py` are complete
builds, one per recipe it teaches: a plate with holes, a revolved bushing, a
boss sketched on a face, two parts mated in an assembly, a sheet-metal
bracket. Each is `{name, about, setup?, calls, expect, then}`: `calls` a
`batch`, `expect` its stated result (judged by the batch,
[rpc.md](rpc.md#expect)), `setup` the calls a batch cannot hold (making a
tab) sent one at a time before it, and `then` a variable changed with the
result stated after it. `help('examples')` lists them (its hint adds that
`rollback_on: 'expect'` makes a miss undo the batch) and
`help(example=name)` returns one, ready to send; `WORKFLOW` points at them
where it describes the loop. Each starts from a new project, so an element
name may carry its feature's id (`2/cap1`); the `about` says so.

`agent_examples_smoke` (headless) sends every example as written, fails on
an `expect_failed` before or after its `then`, and fails if an example with
one number changed passes. The numbers are the examples' own, so there is no
second copy of them to drift. The first fenced block of
[sdk.md](sdk.md) is run the same way, against the test's own instance, and
states its own volume with `check_expect`.

### Portable schemas

Some model vendors refuse a whole tool list over one `"type": [..]`. Every
alternative is written `anyOf`: `RpcContract.cpp` does so for a typed row's
column, and the MCP SDK for the tools' signatures. `test_rpc_contract.cpp`
walks every request and result schema `describe` publishes and fails on a
`type` that is an array (and on an `enum` beside one); `mcp_formats_gate`
does the same over those schemas as `describe` serves them and over every
announced tool's input schema, where the SDK is installed. Both check
themselves on a planted array.

## Format documentation

An agent can only use `add_feature` if the feature, entity and constraint
dialects are in front of it when it needs them. The source of truth is
`SerializeFeatures.cpp` (`FeatureFromJson`, `EntityFromJson`), served at
runtime by `describe`; `lobole/mcp.py` carries the prose:

- `FEATURE_ROWS`, one `(types, text)` row per feature type or family of
  types sharing a format (`Box`/`Cylinder`/`Sphere`, `Fillet`/`Chamfer`,
  the four direct edits, `RodEnd`/`SphericalBearing`/`SphericalInnerRing`),
  between `FEATURE_HEAD` (the `_expr` rule) and `FEATURE_TAIL` (axis
  references, expressions). `FEATURE_FORMATS` is their join, the one text
  the gates read.
- `FEATURE_INDEX`, in `add_feature`'s description and answered by
  `help('features')`: every type by family, a few words each. The formats
  themselves are not in the tool list, which every session loads.
- `help('feature/<Type>')` answers `{type, format, shared, params,
  contract}`: the row, the head and tail, and the type's `params` and typed
  `contract` from `describe`, read once per attached instance. The
  Fillet/Chamfer row carries `ELEMENT_QUERY`, the keys of the query a
  blend's edges take in place of their list; the Shell and Draft rows show
  a face query and point there
  ([selecting by query](../modeling/README.md#selecting-by-query)). Several
  types go in one call, `help('feature/Sketch,Extrude,Fillet')`, answering
  `{types: [...], shared}`. An unknown type is refused naming the close
  ones.
- `MATERIAL_SLUGS`, the slugs `set_material`'s prose lists.

The cost of a format moves from every session to the sessions that use the
type: an agent that sends a first `add_feature` without reading the format
fails more often. The index, a refusal that names `help('feature/<Type>')`
([a failed call](#a-failed-call)), the several-types form and the worked
examples are what meet it.

`mcp_formats_gate` (headless, on the default path) fails when a feature
type, sketch entity type or material slug in `describe` is missing from the
prose, when a field in a type's typed contract
([rpc.md](rpc.md#typed-feature-specs)) is not named in it (an `x_expr` twin
by its `x`, which the prose states once; the keys a spec only carries back
from `get_state` are exempt), when a type is in no row, in two, or missing
from the index, when a row documents a type the app does not have, and when
the join of head, rows and tail is not `FEATURE_FORMATS`. A new feature
type or field needs its row and its prose. `mcp_smoke` asks for every type
through the transport and holds each answer to its own row.

## Testing

- `mcp_formats_gate` — the prose against `describe`, the format rows
  ([above](#format-documentation)), the size budget
  ([the size budget](#the-size-budget)), each announced tool having
  `help()` prose, each announced tool's signature against its RPC's row, every agent-facing text's names
  ([above](#every-text-names-only-what-exists)), every cited `docs/` path
  and `#anchor` being one `help()` serves, each tool's
  hints ([tool hints](#tool-hints)), no `help()` topic named as a
  method or a tool, and the schemas' portability, headless (each with a
  planted case).
- `mcp_short_gate` (headless) — `_short` on fixed cases, and through a
  stdio session: a `mass_properties` answer shorter and within six figures
  of `precise=True`'s, and a feature read with `get_state` and an
  occurrence transform read with `list_occurrences`, each sent back
  unedited, leaving the document as it was
  ([shorter answers](#shorter-answers)).
- `client_transport_smoke` — a timeout, a loss mid-call and a stale socket
  against a stand-in server that counts what it is sent
  ([a failed call](#a-failed-call)).
- `agent_examples_smoke` (headless) — every worked example, and the first
  block of sdk.md, build what they state ([worked examples](#worked-examples)).
- `python_package_compiles` — compiles every module of the package on the
  default path, with no display and no SDK. `mcp_smoke` is GUI-labelled, so
  without it a syntax error in the server would pass every default run.
- `mcp_autostart_smoke` — the autostart lifecycle (skips without the `mcp`
  SDK or a Vulkan device).
- `mcp_smoke` (`pygui`) — models a dimensioned bracket end to end through the
  SDK's stdio client, so the MCP layer itself is exercised, and fails when
  the prompt it is served, or `help('modeling-workflow')`, is not
  `WORKFLOW`, or the prompt names something that is
  neither a tool nor an RPC. Through the transport it also holds
  `help('feature/<Type>')` to its row for every type, a typo to a refusal
  naming the type, a refused `add_feature` to naming the format,
  `help('<tool>')` to the tool's whole prose, `describe()` to the index
  under `DESCRIBE_INDEX_LIMIT` and each `describe(area=...)` under
  `DESCRIBE_AREA_LIMIT`; skips without the `mcp` SDK. It runs
  `--headless` with a renderer (`renders=True`) and checks
  [build and see](#build-and-see): a batch and a script with
  `sheet=True` answer one image whose footer volume is the final one, a
  rolled-back batch none and says so (a throwing call and a `rollback_on`
  miss alike), `rpc('render_sheet')` an image, and on
  a second instance started `LOBOLE_RENDERER=none` the batch lands with
  `sheet.skipped` carrying the `no_renderer` text.
- `workflow_claims_smoke` (headless) and `rpc_digest_gate` (source, no
  app) — the prompt's claims in the table above.
- `packaging_smoke` — the wheel `pyproject.toml` builds, imported alone,
  carrying the served documents.

`--only-tools a,b,c` serves only the named tools and refuses loudly if it
cannot (an unknown name, or a tool still listed after `remove_tool`), because a
restriction that silently served the full surface would make a benchmark arm
a duplicate of another.
