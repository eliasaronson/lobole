# `check_model`: the review checklist as one call

## The problem

[The review checklist](../inspect/review-checklist.md) is run by hand: each
box is its own call, on its own tab, so a caller forgets some, and nothing
says which. What the calls return is not ranked either: a mesh clash that is
two seated faces, a gap a bearing runs in and a feature that failed to build
all arrive as rows of different answers.

## The shape

One read-only RPC, `check_model`, named like the other calls that answer a
verdict (`check_geometry`, `check_print`, `check_attachment`). It runs on the
tab in front or on the part or assembly `part` names, without going there,
and answers one list, worst first.

- `findings`: `severity`, `code`, the `check` that found it, a sentence
  naming the part and the problem, `fix` (the next call), `count`, and the
  worst `items`, each with the ids a call or a click needs.
- `checks`: every check with its `status` (`passed`, `found`, `partial`,
  `not_checked`, `not_applicable`, `could_not_run`), why, and its seconds.
  A check is never missing from the list.
- `to_look_at`: the checklist's rows that need eyes.
- `receipt`, `ok` (no error) and `complete` (nothing left unchecked).

**Severity** says what the finding costs: an `error` is a model that is
wrong as it stands (not built, not valid, two parts in one place, a joint
apart, a requirement failed); a `warning` is something built that probably
is not what was meant; a `note` is worth one look. The order inside a
severity is the order of the table of codes. More than a few findings of one
code become one with a count, so a big model answers a page and not a book.

**Assemblies** are checked over the whole tree: the parts at its ends
against each other, each distinct part once, each placed assembly's mates.
Clashes are weighed exactly, because a mesh hit alone is nearly always two
seated faces. A pair the meshes prove apart gets its gap from the meshes:
the exact distance is most of what a contact report costs and changes no
finding.

**Off the frame.** The request parks. What reads the documents runs in
slices of a few milliseconds a frame; what reads geometry runs on one
cancellable job over deep copies. A model edited while it is read starts
again; one edited during the job is answered with `changed`.

**Slow checks** (`check_fasteners`, motion studies, simulation studies) run
only when `run` names them, through the calls that exist. Not run, they are
`not_checked`, with the call that runs them. Stored results are read either
way. Running studies stores their results, so the client counts a call with
`run` as one that changes something.

**Print checks** apply to what is printed: a part with a print process
that no print plate carries, and the plates. A part not laid on the bed is
checked for what does not depend on how it lies, and says so once.

## The SDK's `validate`

`lobole.validation.validate` stays on its own calls. It is a gate over every
part of the project, placed or not: it refuses on anything truncated, reuses
an answer by revision, and hands back the raw answers as evidence.
`check_model` judges one tab, stops at a deadline and says so. Sharing the
call would weaken the gate or make the review as slow as it is.

## Files

- `src/remote/RemoteCheckModel.{h,cpp}`, `results/CheckModelResults.h`: the
  call, the codes, the grouping, the parking.
- `RemoteContact`: a sweep of leaves, its pairs weighed exactly.
- `RemoteMeasure`, `RemoteRequirements`, `RemoteSimulation`,
  `PrintCheckActions`, `JointTool`: the checks' existing code, exposed for a
  named document or split into the half that reads the document and the
  half that computes.
- `Literals`: what every part's fields teach a variable, gathered once for
  the project instead of once a part.
- `python/lobole`: the generated call, the MCP workflow text.

## Verified by

`tests/check_model_smoke.py`: one planted fault of each kind, found, named
and in order; a clean part and a clean assembly with no finding; the
document, undo depth, dirty flag, tab and selection unchanged; a named tab
answered as the same tab in front; every code in the documentation. Then
runs over real generator models, each finding judged true or false.
