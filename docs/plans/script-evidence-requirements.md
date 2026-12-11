# A script's check as a requirement's evidence

## The problem

A requirement is measured through an RPC the app owns
([measures](../requirements/README.md#measures)), so a check the app cannot
compute cannot be a requirement. A generator of a real machine is full of
them. The Formula Student car carries its rulebook as data
(`generators/fs_ev/fs_rules.py`) and reports against it from python
(`fs_rules.report`, called across the modules; `rule_rows` in
`corner_motion.py` and `fs_dynamics.py`; `report` in `fs_hv.py`,
`fs_cov2.py`, `fs_hardpoints.py`; `extra_rules` and `extra_checks` in the
stages): the tilt table from the mass rows, brake balance and pedal
over-travel from datasheet values, hoop angles and tube sections from the
node graph, ride and roll from the dynamics model.

Those rows live in each stage's receipt JSON. `build.rules_report` then
joins them with the app's requirements by a regular expression over
requirement NAMES (`_req_rows`), decides pass or fail itself, and writes a
Markdown table. So:

- the requirements panel shows the app-measured half of the design's
  checks and nothing of the rest;
- a script row never goes stale. It was true of the model the script saw;
  an edit in the app afterwards leaves it reading `pass` in a file;
- the join is by name, so a renamed requirement silently leaves its rule
  `not checked`, and one rule's several rows are summarised by string
  rules in `build.py`;
- `check_requirements`' receipt, the thing a reader is told to trust,
  cannot mention them.

The `expression` kind covers a formula over variables. It does not cover a
value that takes a program to compute.

## The shape of the fix

A measure kind whose value is REPORTED: the script computes it, the app
keeps it as evidence against the hash of the inputs the requirement
declares, and from there it is a requirement like any other. It is bounded
by the app, goes stale by the app's hashes, is saved with the project, and
is drawn in the panel and counted in the receipt.

### The measure

```
measure {kind: "reported",
         by: "fs_ev/fs_tilt",          # who computes it; shown, not run
         inputs: {documents?: [slot ids],
                  studies?: [{document, study}],
                  motion_studies?: [{document, study}],
                  variables?: [names]},
         unit?: "deg"}
```

`inputs` is the vocabulary `input_hashes` takes
([staged pipelines](../scripting/sdk.md#staged-pipelines)) and is hashed by the
same function (`src/remote/InputKeys.{h,cpp}`; this plan adds it if it
lands first). A number is bounded `at_most`, `at_least` or `within`, with
`unit` required; a verdict is bounded `pass`, with no unit. Stated, its
references are checked as every kind's are: a document, study or variable
that does not exist is refused naming what does. `by` is required and not
empty.

### Reporting

`report_evidence {rows: [{id, input_hash, value? | pass?, values?, detail?,
version?}]}` (`src/remote/RemoteRequirements.cpp`).

- `input_hash` is the hash the script read BEFORE it computed
  (`list_requirements` answers `current_input_hash` on a reported row). The
  app compares it with the hash now and refuses a row whose inputs moved
  meanwhile, as `stale_revision`: evidence is never recorded for a model
  nobody computed against.
- `value` for a number, `pass` for a verdict; the other is refused. The
  APP judges a number against the bound, evaluated as every bound is, and
  the evidence keeps the limit it evaluated to. A script does not report
  its own pass on a number.
- `values {name: number | string}` are what the script read that the app
  does not hold: a datasheet rating, a rule's limit, a hardpoint. They are
  kept in the evidence's `detail.values` and shown the way an expression's
  `inputs` are, so a failure reads "tilt 57.2 deg (track 1210, cog_z 291),
  must be >= 60 deg".
- `detail` is small JSON, a failed verdict's findings as `detail.findings`
  [strings], which `req::FindingLines` already prints one a line.
- `version` is the script's own (a string), kept as the claim's oracle
  version.
- The call is all or nothing: every row is read and checked before the
  first is written ([a refused call changes
  nothing](../scripting/rpc.md#a-refused-call-changes-nothing)). A row
  naming a requirement of another kind is refused. It answers each row as
  `list_requirements` would, and a receipt.

A requirement with no declared input and no reported `values` would never
go stale; `report_evidence` refuses that row, saying it must name what it
was computed from.

### Staleness and states

`CurrentHash` for the kind is the declared inputs' hash, the bound's
variables (as for every kind) and `by`. The five states apply unchanged:

| state | when |
|---|---|
| `unchecked` | stated, never reported; or edited since |
| `pass`, `fail` | reported for the model as it is |
| `stale` | a declared input changed since the report |
| `unresolved` | a declared input no longer exists, or the script reported that it could not compute (`error` in the row, with why) |

`check_requirements` cannot measure a reported requirement. One that is
current is answered from its evidence like any other. One that is not is
left as it is, with the note "computed by fs_ev/fs_tilt: run it and report
again", listed again in the answer under `needs_script` [{id, name, by,
state}], and never started as work, so a check of a project with stale
reported rows ends, says so, and `all_pass` is false.
`App.verify_requirements` raises naming them as it does every row that is
not `pass`.

A change to something only the script holds (a spec number in its own
source) is seen when the script runs again and reports different `values`;
nothing in the app can see it sooner, and the panel's tooltip says which
inputs the app is watching. A script that wants the app to watch a number
makes it a project variable and declares it.

### The receipt

A current reported row is a claim with oracle `{id: "script/<by>", version}`
and a new basis, **`Reported`**: computed outside the app, which vouches
for the inputs' hashes and the bound, not for the arithmetic
(`src/core/Receipt.h`, docs/conventions.md#a-verdict-says-how-it-knows). A
receipt whose passes include a `Reported` one rolls up `Provisional`, as
one resting on a prediction does. A row that is not current is
`Unverifiable` with the note above.

### A rule's rows

A requirement gains one optional field, `rule`: the clause it checks, as
text ("T 2.9.3"). `add_requirement` and `set_requirement` take it, for
every kind. `list_requirements` and `check_requirements` answer `rules`
[{rule, state, requirements [ids]}], one row a clause: `fail` if any of its
requirements fails, else the worst of `unresolved`, `stale`, `unchecked`,
else `pass`. This is the roll-up `build.rules_report` computes by name
today, made by the app over ids, for app-measured and reported rows alike.

### The panel

`src/ui/RequirementsPanel.cpp`:

- a reported row is a row: state, name, value and unit (or "clean" /
  "findings"), bound. Its tooltip adds who computes it, its declared
  inputs by name, the reported values, and the script's version;
- a stale or unchecked one shows its finding line as a failing row does:
  the note, in the state's colour;
- Check leaves them, and the summary line counts them: "3 wait for their
  script";
- rows that carry a `rule` are grouped under it, the group's header
  showing the clause and its rolled-up state, collapsed when it passes.
  Rows without one are listed as now.

### The SDK

`python/lobole/sdk.py`:

- `App.require(...)` takes `rule=`.
- `App.report(name, value= | passed=, by=, inputs=, values=, detail=,
  rule=, source=, at_most= | at_least= | within=)`: states the requirement
  or edits the one of that name (as `require` does), then reports, in one
  call for the caller. `inputs` accepts SDK handles (a `Part`, an `Asm`, a
  study) as well as ids.
- `App.reporting(by=, version=)`: a context that collects `report` calls
  and sends them as one `report_evidence`, reading every row's
  `current_input_hash` in one `list_requirements` on entry.
- A [stage](../scripting/sdk.md#staged-pipelines)'s receipt lists the reported rows with
  the rest of `requirements`.

### Not in it

- The app does not run the script. A stale reported row waits for whoever
  runs the generator.
- A design sweep does not measure a reported requirement at its points; it
  is listed under the sweep's not-swept rows with that reason.
- A rule that only documentation can show (`kind "doc"` in `fs_rules.py`)
  is not a requirement; the generator's report lists those from its own
  table.

## Format

The measure kind `reported`, a requirement's `rule`, and the evidence's
`reported` {`by`, `version`?} with `detail.values`: **vNEXT**. Raise
`kVersionPending`; goldens `tests/golden/vNEXT-reported-requirement.json`
and `.expect.json` (a part with one reported number current, one reported
verdict, and a `rule` on an app-measured row); a row in format.md's
*Pending changes*. A build that does not know the kind refuses the file,
as for every kind.

## What it touches

| file | change |
|---|---|
| `src/core/Requirements.{h,cpp}` | the kind's keys and validation, `rule`, the evidence's `reported`, `FindingLines` for its note and values, the saved form |
| `src/remote/InputKeys.{h,cpp}` | the inputs' hash (shared with `input_hashes`) |
| `src/remote/RemoteRequirements.cpp` | `CurrentHash` for the kind, `report_evidence`, `current_input_hash`, `needs_script`, `rules`, the check job passing it over, `rename_variable` rewriting `inputs.variables` and `delete_variable` refused while one reads it; the `MethodDoc` rows |
| `src/core/Receipt.h` and its JSON | basis `Reported`, the roll-up |
| `src/core/DesignSweep.cpp` | not swept, with why |
| `src/ui/RequirementsPanel.cpp` | the tooltip, the note line, the count, the groups |
| `src/core/io/SerializationInternal.h`, `docs/versioning/format.md` | vNEXT |
| `python/lobole/sdk.py`, `rpc.py`, `rpc-surface.json` | `report`, `reporting`, `rule=`; regenerated surface |
| `python/lobole/mcp.py` | the workflow prompt: a check computed outside the app is reported, not left in a file |
| `generators/fs_ev/fs_rules.py` | `report` states and reports a requirement with `rule`, `by` and the rule's `values` |
| `generators/fs_ev/` modules that call it, `rule_rows`, `extra_rules`, `extra_checks` | declare their inputs; rows through `App.reporting` |
| `generators/fs_ev/build.py` | `rules_report` reads each stage project's `rules` and `requirements`; `_req_rows` and the string rules go |
| `docs/requirements/README.md`, `docs/conventions.md`, `docs/scripting/sdk.md`, `docs/scripting/rpc.md` | the kind, the basis, the SDK calls |

## Build order

1. The kind, its hash, `report_evidence`, the states, the saved form and
   the receipt basis.
2. The panel's tooltip, note and count; `App.report` and `App.reporting`.
3. `rule`, the `rules` roll-up and the panel's groups.
4. fs_ev: the calc and node-graph rules reported as requirements, a stage
   at a time, then `rules_report` over the app's rows.

## How it is verified

- `tests/test_requirements.cpp` (`[requirements]`):
  - stated and never reported reads `unchecked`; reported under its bound
    `pass`, over it `fail`, the limit an expression bound evaluated to
    kept;
  - an edit to a declared part, a variable, and a study's load each make
    it `stale`, and an edit to an undeclared part leaves it current;
  - a declared document deleted reads `unresolved`;
  - refused, naming what is accepted: no `by`, an input that does not
    exist, a number without `unit`, `pass` on a number and `value` on a
    verdict, a row with neither an input nor a value, a row for another
    kind, and an `input_hash` that is not the current one (and the
    evidence before it is untouched);
  - two rows, the second refused: the first is not written;
  - the receipt's claim has the script as its oracle, basis `Reported`,
    and a receipt of one passing reported row is `Provisional`;
  - `rules` rolls two requirements of one clause to the worst state;
  - a renamed variable is rewritten in `inputs.variables`, and a delete is
    refused naming the requirement;
  - the vNEXT golden round-trips with its evidence current.
- `tests/requirements_smoke.py`: on the bar under load, a script computes
  the bar's deflection by hand formula from the part's mass properties and
  a variable, reports it through `App.report`, and it reads `pass`; the
  load variable raised reads `stale` in the response's own `requirements`
  row; `check_requirements` ends, measures nothing for it, and lists it
  under `needs_script`; reported again it reads `fail`; saved and reopened
  it is still current.
- `tests/refused_calls_smoke.py`: every `report_evidence` refusal leaves
  the project as it was.
- GUI `requirements/a_reported_row_goes_stale`: a reported row beside an
  app-measured one under one rule; the group shows `pass`; an edit to the
  declared part turns the row and the group stale with the note drawn
  under it; Check leaves it and the summary counts one waiting for its
  script.
- `tests/rpc_units_gate.py` and the `[docs]` convention test pass.
- fs_ev: after a build, `car.lob` and `frame.lob` opened in the app show
  the tilt, dynamics and frame-geometry rules in the panel beside the
  clearances; the rules report's totals equal those of the report made the
  old way from the same build; moving a hardpoint variable in `car.lob`
  turns the rows that declared it stale and no others.
