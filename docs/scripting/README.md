# Scripting and the agent interface

Everything the GUI can do to a document is reachable from outside the
process, through one JSON-RPC server inside the app. A person in a Python
REPL, a generator script, a test and an LLM agent all drive the same command
layer the GUI drives. The standing rule: a new capability lands in the
command layer (an RPC with a `describe` row) first and in the GUI second.
A feature an agent cannot drive is half-built.

```
  lobole --remote <port>          the app: one JSON-RPC server (src/remote/)
     ^            ^           ^
     |            |           |
  lobole.client      lobole.sdk         lobole.mcp
  (raw client)       (generated SDK)    (MCP server for agents)
```

All three are modules of one Python package, `lobole`, in `python/lobole/`.
In the repo nothing is installed: `shell.nix` and ctest put `python/` on
`PYTHONPATH`, so every script, test and generator says `import lobole`
without touching `sys.path`; a script in `tools/` that runs outside the
shell puts `python/` on its own path. Elsewhere it installs as a wheel
(`uv tool install <repo>`; [packaging](../packaging/README.md#the-agent-surface)),
and `packaging_smoke` builds that wheel, imports every module from it and
checks it carries the documents `help()` serves.

Pages:

- [rpc.md](rpc.md) — the protocol, dispatch and the `MethodDoc` table, what
  a response and a refusal must carry, `batch` and `$ref`, typed inspection
  contracts.
- [mcp.md](mcp.md) — the MCP server: setup, finding the instance, autostart,
  the tool surface, a failed call, `execute_script`, the prompt and the
  checks on every text, the documents and worked examples `help()` serves.
- [sdk.md](sdk.md) — the Python SDK: the generated RPC surface, geometry
  references, validation stages, generator-owned components, staged pipelines.
- [benchmark.md](benchmark.md) — the agent benchmark in `benchmarks/`.
- [../inspect/README.md](../inspect/README.md) — the inspection RPCs an agent
  verifies its work with.

## Instances: GUI and headless

`--remote <port>` serves the RPC on 127.0.0.1 (`0` lets the OS choose; the
port is logged and announced). `--remote-bind-all` serves on 0.0.0.0 instead;
the interface is unauthenticated and reads and writes files, so that is for a
container with a namespaced network only.

| mode | flags | renderer | `ui_action` | use |
|---|---|---|---|---|
| gui | `--remote <port>` | yes | yes, when built with the ImGui Test Engine | the human's instance; GUI tests |
| headless | `--headless --remote <port>` | started the first time something asks for pixels (Vulkan, no window, no display server) | no | agents, CI and containers |

A `--headless` instance costs nothing for a renderer until a call needs
pixels (`screenshot`, `render_sheet`, `render_still`, `select_face`,
`orient_to_face`, `frame_stats`, `set_render_options`, `rt_build`, a motion
video, a setup sheet's picture), which brings it up on the best device the
[ladder](../rendering/README.md#the-device-ladder) finds, a GPU or else
Mesa's lavapipe. `ping`'s `renderer.state` says which: `not_started`,
`ready`, `unavailable` (with `renderer.unavailable` saying why) or `lost`.
`renderer_start` asks for it without drawing — how a launcher learns "will
this instance render". Where no renderer can be had, or under
`LOBOLE_RENDERER=none`, a pixel call is refused with diagnostic code
`no_renderer`, saying what failed and what to install, and every other call
answers ([rendering](../rendering/README.md#starting-the-renderer-when-first-asked)).

What a mode cannot do is refused naming the reason and the remedy: a UI
action under `--headless` says there is no GUI to drive; a GUI build
configured with `-DENABLE_TEST_ENGINE=OFF` says the UI tier needs the test
engine. `--headless` conflicts with `--hidden` and `--gui-tests` and
requires `--remote`; each conflict is refused at argument parsing rather
than resolved by precedence. `--offscreen`, which built the renderer at
start and ended at exit 3 without one, is refused (exit 2): `--headless`
renders. `--hidden` is refused on Wayland,
where a window never shown is never given a frame and its first present
would wait forever ([crashes and stalls](../architecture.md#crashes-and-stalls)).

An instance a program starts for its own use should die with that program:
`--exit-with-parent`, or `LOBOLE_EXIT_WITH_PARENT=<launcher pid>`, has the
kernel send it SIGTERM when its parent exits — SIGKILL included, where no
cleanup code runs — and the headless loop stops cleanly on it.
The variable names the launcher, so an instance whose launcher died before
it started exits at once too; a value that is not a pid is refused, and so
is 1 (an orphan's parent reads 1, so it would arm nothing a launcher could
own -- a launcher that IS PID 1 leaves the variable unset). Linux
(`prctl(PR_SET_PDEATHSIG)`) and macOS (a `kqueue` watch on the parent) only;
`tests/smoke_app.py` and the MCP server's autostart set it.

A headless instance has no panels, so the viewport is the whole
framebuffer, and it projects the document into the renderers only when
something looks (see CLAUDE.md, "Driving / screenshotting the running app").
`tools/headless-preview.sh --start <port>` starts one in the background with
a scratch config directory and prints its pid; `--stop <port>` stops it
whatever `XDG_STATE_HOME` it was started under: it takes the pid from a
file `--start` writes in a state-independent run directory
(`$XDG_RUNTIME_DIR/designer-preview/<port>.pid`), else from the instance's
own `ping`, else from the registry under this shell's state dir and the
default one, and kills a candidate only when `/proc` shows a lobole
serving that port. It clears the registry entry in the state dir the
instance itself was started with.

### The instance registry

Every instance that opens a remote port writes
`$XDG_STATE_HOME/lobole/instances/<port>.json` —
`{app, pid, port, mode: gui|headless, started}` (an older build's
`offscreen` reads as `headless`), plus `owner` -- the worktree that started
it, from `LOBOLE_INSTANCE_OWNER` -- when a tree did, and removes it
when the port closes (`src/remote/InstanceRegistry.h`). A crash leaves the
file behind, so the pid is the truth: readers skip entries whose process is
gone and delete them. The app's own reader (`remote::LiveInstances`) also
deletes an entry that does not parse or whose `pid`, `port` or `started` is
not a whole number in its range (a pid of 0 or -1 asks `kill()` about a
process group and reads as alive). The file holds only what does not change while the app
runs; the open project and whether it is dirty come from `ping`, live.

**The port claim.** The registry follows `XDG_STATE_HOME`, and an agent's
instance (a smoke's, a generator test's, a `headless-preview.sh` run with a
scratch state dir) announces itself where nothing else looks: a port it held
could be handed out again, and one from a deleted worktree ran for 33 hours
unnoticed. So every instance also claims its port machine-wide,
`/tmp/lobole-ports-<uid>/<port>`, one line holding its pid -- never under
`XDG_STATE_HOME` or `TMPDIR` (which a nix-shell moves per shell);
`LOBOLE_PORT_CLAIMS_DIR` moves it for a test. It is written when the port
opens and removed when it closes, while it is still this process's
(`remote::PortClaimFile`); a crash leaves it, and readers drop a claim whose
pid is gone. Not on Windows.

`Client.instances()` in `python/lobole/client.py` reads the registry; the
MCP server and `lobole.sdk.connect()` attach through it, so no client has
to guess a port. `tools/scratch_port.py` picks a port that is free per the
kernel and unclaimed per the registry and the port claims. `tools/stray-instances.sh` lists every running lobole of this
user from `/proc` -- pid, port (its claim, else the sockets it listens on),
age, and working directory, marked `[DELETED]` when the worktree it ran
from is gone -- and kills nothing.

**An instance belongs to whoever started it.** An agent once opened its
project in another agent's instance mid-render and then stopped it: the
port was its worktree's claim, but the other had started an instance there
in between. Every instance `tools/headless-preview.sh` starts carries the
starter's tree (its git top level, else its directory) in its environment as
`LOBOLE_INSTANCE_OWNER`, which the app copies into its registry entry as
`owner`. `--start` refuses a port `scratch_port.py` claimed for another
worktree; `--stop` reads the owner back from `/proc` (the registry where
there is none) and refuses an instance another tree started unless given
`--force`; and `scratch_port.py` in a worktree whose port another tree's
instance holds refuses rather than answering it.

**An instance with no owner is a human's.** One launched by hand -- the
app from a menu or a terminal -- carries no `LOBOLE_INSTANCE_OWNER`, so its
registry entry has no `owner`. Agents read from it (`ping`, `get_state`)
and never mutate its document or stop it, and `--stop`
refuses it even with `--force`: a `--stop` by port once killed the human's
own instance. A test's instance is its tree's: `tests/smoke_app.py` starts
it with `LOBOLE_INSTANCE_OWNER` set, and stops it by its own pid.

**A client changes only its own tree's instance.** Stopping was guarded;
driving was not: a session in the main checkout opened its project in a
worktree agent's instance, and the agent's later timings and stills were of
the wrong car. So `lobole.client.Client` (and the MCP server, which calls
through it) asks the instance whose it is before the first call that would
change anything -- `ping` answers `owner`, the same `LOBOLE_INSTANCE_OWNER`;
an older build's registry entry where `ping` has none -- and compares it
with the trees the caller speaks for: the checkout whose `lobole` package
it imported, the git top level of its working directory, and
`LOBOLE_INSTANCE_OWNER` when it was itself started on a tree's behalf. An
instance that is not one of them, or has no owner (the next paragraph
says when), gets only the methods
flagged `ReadOnly` in their MethodDoc row (`describe`'s `read_only`,
`lobole.rpc.READ_ONLY`, held to their names by `tests/rpc_flags_gate.py`)
(not `check_model` with `run`, which keeps the results of what it runs);
anything else -- `open_project`, `new_project`, an edit, a camera move, a
screenshot, an export -- raises `lobole.ForeignInstance` before it is
sent, naming the owner and saying how to go on. An instance the caller
launched itself (a child process, on Linux) is its own whatever its
environment says. `Client(..., drive_any_instance=True)` or
`LOBOLE_DRIVE_ANY_INSTANCE=1` drives it anyway: the human's own scripts
against their own instance, or an agent the human told to. The MCP
server's autostarted instance carries its tree (`lobole.client.mark_owned`,
which a launcher of its own can use too). `tests/instance_owner_smoke.py`
holds all of this.

**An installed package drives its user's app.** The rule about instances
with no owner protects a human's window from agents working in a checkout,
so it holds only for a client whose `lobole` package was imported from one
(`lobole.client.package_checkout`, a `.git` beside `python/`). An installed
package, and the MCP server run from it, changes an instance with no owner
like any other script would: the app its user opened is what it is for. It
is still refused on an instance some other tree owns.
`tools/release-smoke.py` runs from a checkout against a package under test,
so it sets `LOBOLE_DRIVE_ANY_INSTANCE=1` for itself: point `--attach` only
at an app that may be edited.

`ping` reports `port`, `mode`, `ui_actions`, `project`, `dirty`, `gpu`,
`renderer` (how start-up got to that device — software, a fallback and
why, renderers missing, a device lost for good, and `rebuilds` /
`last_rebuild` for rebuilds in place:
[rendering](../rendering/README.md#the-device-ladder),
[rebuilding](../rendering/README.md#rebuilding-the-device)), `safe_mode`,
`occ` (the OpenCASCADE version it was built against), `occ_patches` (our
kernel patches it carries), `kernel_faults` (faults inside OpenCASCADE caught
this session: [modeling](../modeling/README.md#a-caught-kernel-fault)),
`features` (optional subsystems compiled in, e.g. `cam`),
`binary_replaced` — true when the executable on disk was rebuilt after this
process started, so the instance is serving old code — and `owner`, the
tree that started it (absent for a human's).

## Clients

- **`lobole.client`** — the stdlib client every script and smoke
  test imports. `Client(port).call(method, **params)`; `request(method,
  params, timeout=)` for a dict and a per-call timeout; `wait_for(port)`;
  `instances()`. A refusal raises `lobole.Refused` — the subclass for its
  code ([errors](sdk.md#errors)) — carrying the server's structured
  `.diagnostic` when there is one. `method` is
  positional-only, so `call("describe", method="add_mate")` works, and
  returns that method's row alone; an unknown name is refused with close
  matches. `help(method)` (also `call("help", method=...)`, answered in the
  client) is `method_help`, the lookup the SDK and the MCP server's `help`
  share for a method (the server's also serves documents and worked
  examples, [mcp.md](mcp.md#served-documents)): the method's doc, params (and `param_types` for a typed one) and
  returns from its `describe` row. Also
  a CLI, `python3 -m lobole.client <port> <method> ['<params-json>']`
  (`lobole-remote` once installed).
- **`lobole.sdk`** — the SDK ([sdk.md](sdk.md)). Its RPC surface
  is generated from `describe` at connect time; the hand-written part is
  geometry references and compositions.
- **`lobole.mcp`** — the MCP server ([mcp.md](mcp.md)).

The server accepts up to eight connections at once. Connections are
concurrent; execution is not: every request goes through one main-thread
queue, and responses route back per connection. A screenshot, a sheet render
or a UI action holds the queue until it completes. A CAM request that waits
for toolpath passes (`cam_toolpath`, `cam_post`, `cam_verify`,
`cam_simulate`, `export_setup_sheet`) holds only its own connection: the others are answered
while it waits ([cam/README.md](../cam/README.md#requests-that-wait)); so
does a drawing request waiting for its views' projection (`update_drawing`,
`check_drawing`, `export_drawing`, `add_drawing_view`, `set_drawing_view`,
`add_drawing_sheet`, `list_drawing_sheets`, `layout_balloons`, `layout_weld_notes`, `set_weld_note`;
`update_drawing {async: true}` answers at once)
([drawings](../drawings/README.md#requests-that-wait)).

## Recording and replay

`--record <file>` tees every successful semantic request to a JSONL file
(UI actions and screenshots are not recorded; they cannot replay headless).
`python3 -m lobole.replay <port> <session.jsonl>` sends them to another
instance in order and stops at the first failure — a reported bug becomes a
replayable case. `replay_smoke` records a session and replays it into a
fresh headless instance. A random-design case (`tools/fuzz.py`) is such a
session with a first line `{"fuzz": {...}}` naming its seed and failure,
which the replayer skips ([random designs](../modeling/README.md#random-designs)).
Replays are deterministic because nothing a call creates is named at
random: feature ids are sequential or pinned, and a sketch entity's id is a
hash of its geometry ([sketching](../sketching/README.md#entity-ids)).

## Fan-out: several agents, several parts, one project

Several agents can build the parts of one project at once when the work is
file-disjoint, which parts are: the `.lob` directory format is one file per
part, per mate, per occurrence, so git merges two agents' parts without
reading either.

```sh
git worktree add ../lobole-wt1 -b wt1 && (cd ../lobole-wt1 && tools/worktree-build.sh)
# worktree-build.sh clones the submodules from the main checkout (no
# network unless main lacks a pinned commit) and prints a scratch port
../lobole-wt1/build/lobole --headless --remote <port1> &
LOBOLE_PORT=<port1> claude -p "build the bracket in parts/bracket" ...
```

One worktree, one instance and one part per agent; the MCP server pins an
instance with `LOBOLE_PORT`. Integrate serially: merge one branch, run the
suites, then the next (CLAUDE.md, "Parallel work in git worktrees").
`branch_merge` refuses a merge that would produce duplicate ids;
`conflict_list` / `conflict_resolve` / `merge_finish` handle the rest.

Two instances on ONE project directory is the case to avoid, and it is loud:
the second `save_project` is refused because the project changed on disk
since it was opened (`project_changed_on_disk` asks; `force: true`
overwrites). That refusal is why a fan-out uses a worktree per agent.
Overlapping edits — two agents on one part, or on one assembly's mates — buy
nothing but a merge.

`fanout_smoke` (headless) gates it: three instances build three parts that
merge into one project, and a fourth instance opening a directory another is
editing has its save refused rather than clobbering the first.

## Iterating on generated models

A generator is a Python program that builds parts through the SDK
(`generators/`). Three SDK modules support re-running one without starting over:
[staged pipelines](sdk.md#staged-pipelines) (`lobole.stages.Pipeline`) for
dependency-ordered caching, study adoption via `adopt_results`, and stage
receipts; [validation stages](sdk.md#validation-stages)
(`lobole.validation.validate(app, stage=preview|local|full)`) for staged
checks; and [generator-owned components](sdk.md#generator-owned-components)
(`lobole.components.claim` / `plan`) for rebuilding one generator-owned part in
place.

## Inspection snapshots

`tools/benchmark_inspection.py --project P --parts ... --output J` times live
circular-edge inspection against `geometry_snapshot` on a saved project, in its
own headless process with isolated config and state directories. It requires
both paths to agree on every edge name and centre before it accepts a timing.

## Where the code is

| what | where |
|---|---|
| socket, reader threads, recording | `src/remote/RemoteSession.cpp` |
| dispatch, `batch`, `describe`, `ping`, `get_state` | `src/remote/RemoteDispatch.cpp` |
| main-thread pump, strict-param check, error mapping, UI-action queue | `src/remote/RemoteUiActions.cpp` |
| domain handlers + their `MethodDoc` tables | `src/remote/Remote{Modeling,Project,Assembly,Motion,Inspection,Drawings,Configurations,SheetMetal,Tube,Simulation,Cam,Catalog,Requirements,Templates}.cpp` |
| shared helpers (`MethodDoc`, flags, regen/digest, `KnownList`, `IndexError`, `ResolvePartParam`) | `src/remote/RemoteHelpers.h` |
| instance registry | `src/remote/InstanceRegistry.{h,cpp}` |
| typed inspection contracts | `api/inspection-contracts.json`, `src/remote/InspectionContracts.h`, `tools/generate_inspection_contracts.py` |
| clients (the `lobole` package) | `python/lobole/`: `client.py`, `sdk.py`, `mcp.py`, `replay.py` |
| SDK support modules | `python/lobole/`: `stages.py`, `validation.py`, `components.py`, `snapshots.py`, `inspection.py` and `rpc.py` (both generated), `contracts.py` |
| packaging | `pyproject.toml`, `.mcp.json` |

## How it is tested

Headless, on the default `ctest -LE gui` path:

- `headless_smoke` — the document surface over `--headless`, including each
  mode refusal.
- `rpc_params_gate` — every `MethodDoc` row's parameter list matches the keys
  its handler reads, in both directions (source scan, `tools/rpc_params_scan.py`).
- `rpc_returns_gate` — no `list_*`, `get_*`, `check_*` or noun-reader row
  declares an empty `Done` (`{}`) response.
- `rpc_results_gate` — every `MethodDoc` row names its C++ struct
  (`remote::Returns<T>()`) and every handler answers only that struct.
- `rpc_names_gate` — a method that resolves a feature takes `feature_id`.
- `rpc_units_gate` — a parameter naming a physical quantity carries its unit.
- `rpc_gate_smoke` — every method flagged `NeedsPart` touches the part
  document in its handler, or says why it is gated anyway.
- `rpc_digest_gate` — a handler branch that answers `regen` answers
  `digest` beside it (source scan).
- `batch_smoke`, `regen_honesty_smoke`, `strict_inputs_smoke`,
  `papercuts_smoke`, `tabless_read_smoke`, `refused_calls_smoke` — the
  contracts in [rpc.md](rpc.md).
- `sdk_smoke`, `stages_smoke`, `replay_smoke`, `fanout_smoke`,
  `component_update_smoke`, `inspection_contracts_smoke`,
  `inspection_contracts_generated`, `inspection_typing_gate`.
- `mcp_formats_gate`, `mcp_autostart_smoke`, `workflow_claims_smoke`,
  `agent_examples_smoke` — the MCP server, the claims its workflow prompt
  makes and the worked examples it hands out ([mcp.md](mcp.md)).
- `refusal_log_smoke` — a refused call is one log line and one count, holding
  nothing the caller wrote ([rpc.md](rpc.md#what-gets-refused)).
- `client_transport_smoke` — a timeout, a loss mid-call and a stale socket
  say what is safe, and nothing is sent twice ([sdk.md](sdk.md#errors)).
- `python_package_compiles` — every module of the package compiles;
  `packaging_smoke` — the wheel builds, carries every module, `py.typed`
  and every document `help()` serves (no plan), and each module imports
  from it alone.
- `offscreen_smoke` — a `--headless` instance's renderer over RPC (skips
  without a Vulkan device); `lazy_renderer_smoke` — that it is started only
  when something asks for pixels, and costs nothing before.
- `port_claims_smoke` — an instance with its own `XDG_STATE_HOME` claims
  its port with its pid, `scratch_port.py` will not hand out a port a live
  claim holds (bound or not) and drops a dead pid's, and the claim goes with
  the instance; `test_instance_registry.cpp` ("An instance claims its port
  outside its state dir") the same in process, and that a claim another
  process holds is not withdrawn.

GUI-labelled: `remote_smoke` (the RPC surface including screenshots and UI
actions, and the measure parity gate) and `mcp_smoke` (a bracket modelled
through the MCP stdio layer).

## What it does not do yet

- A write to a part that is not the active tab. Reads name their part; writes
  act on the active tab, because a part's undo history is per tab
  ([rpc.md](rpc.md#reads-name-their-part)).
- Typed *request* contracts beyond the most-used methods (every RPC answer
  already carries a struct-backed `returns` contract;
  [../roadmap.md](../roadmap.md#6-the-agent-interface)).
- A channel for an unattended agent to ask the human a question mid-task;
  `background_jobs` covers the asynchronous half only.
