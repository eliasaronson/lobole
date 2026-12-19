# Review markups

A person looks at a design, points at a face and writes "this wall is too
thin for the insert". Today there is nowhere to put that sentence. It can
go in a chat or a commit message, but nothing ties it to the face, nothing
says whether it was dealt with, and an agent asked to "work through the
review" has nothing to list. A review markup is that sentence held by the
project. It is pinned to the geometry by stable reference, it carries a
thread of replies and a state (open or resolved), it names its author
(a person or an agent) and the version of the design it was written
against, and a resolution says what addressed it.

The markup lives in the project, so it is versioned and merged with the
design: a review travels with its branch, and a merge brings both sides'
reviews together.

## What exists, and what is reused

Nothing in the app is a review thread. Three things come close, and this
plan builds on them instead of adding a fourth kind of note:

- **Requirements** (docs/requirements/README.md#the-model) are the model
  to copy. They are project-level objects, not part of any document's
  undo history. Each is saved as one file (docs/requirements/README.md#saved-form).
  They refer to geometry by stable ids, and an edit marks the project
  dirty (`projectMetaDirty`). Markups follow the same pattern and are
  saved next to requirements.
- **Face appearances** (docs/rendering/materials.md#a-face-of-its-own) show
  how a reference that is not a feature input should behave when its face
  goes. It resolves against the FINAL body and follows `;M<tag>`
  modifications. When the name stops resolving, the app REPORTS it and
  keeps the reference: it is neither a feature error nor a silent re-pin.
  Markups resolve the same way.
- **Drawing notes** (`DrawingNote`, `src/core/drawing/DrawingDocument.h`)
  are text on a sheet. They are printed annotations, not reviews, and they
  stay as they are.

## The model

`review::Markup` is new, in `src/core/Markups.{h,cpp}`. It belongs to the
project, alongside `req::Requirement` (`AppState::markups`).

| field | what |
|---|---|
| `id` | minted, not counted: 12 hex digits hashed from the author, the time and the note, so two branches never mint the same one (see [merging](#how-markups-merge)) |
| `anchor` | what it is pinned to (below) |
| `status` | `open` \| `resolved`; any other value is refused |
| `by` | `{kind: person\|agent, name}`. The GUI writes `person` with the name from the git identity chain (docs/versioning/history.md#the-engine-gitvault); the RPC writes `by` if given, else `{agent, "agent"}`. An unknown `kind` is refused |
| `created_at` | ISO 8601, UTC |
| `written_against` | `{input_hash, commit, unsaved}`: the anchored document's input hash, as `input_hashes` answers it (docs/scripting/rpc.md#input-hashes); the project's HEAD commit (empty without history); and whether the document had unsaved changes at the time |
| `view` | the camera it was written from, in `set_camera`'s keys (`target`, `eye`, `up`), so **Go there** can put the camera back |
| `thread` | the messages, oldest first. The first message is the note. Each message is `{id, by, at, text, event?}`, where `event` is `resolved`, `reopened` or `repinned` when the app wrote the message as a record of that change |
| `resolution` | while resolved: `{outcome: done\|declined, by, at, text, input_hash, commit?}` |

A message is never edited. A correction is another reply, so a thread
merges by adding files and never by changing one. A text is between 1
and 4,000 characters. An empty or longer text is refused whole and never
cut, and the error says the limit and the length.

### The anchor

Every anchor names a document by its slot id. The kinds are the
references the app already stores:

| kind | keys | pin |
|---|---|---|
| `face` | `face: {feature_id, element}`, `at_mm?` | the point marked, on the face |
| `edge` | `edge: {feature_id, element}`, `at_mm?` | the point marked, on the edge |
| `point` | `at_mm` | the point, in the document's frame |
| `feature` | `feature: id` | none (a panel row) |
| `occurrence` | `occurrence: id or path`, then `face`/`edge`/`at_mm` optional | on the placed part, moving with the occurrence |
| `document` | none | none (a panel row) |

`at_mm` is stored in the frame of the part, or in the frame of the
occurrence for an occurrence anchor. When it is omitted, the app uses the
element's centre. A face or edge on an occurrence takes the same
`{occurrence, face: {feature_id, element}}` that the assembly RPCs already
take. A `feature_id` that names the cutting feature, not the body,
is refused with `FindOwningBody`'s sentence
(docs/modeling/toponaming.md#data-model).

## Where it stands now

Every regeneration of the anchored document re-resolves the anchor. The
result is derived and never saved. It is reported as `where: {state, why?,
at_mm, moved_mm?, followed_to?}`:

- `on`: the name resolves, and the marked point lies on the element within
  the modelling tolerance. `at_mm` is in world coordinates.
- `moved`: the name resolves, but the point no longer lies on the element.
  The pin stands at the nearest point of the element now (`BRepExtrema`, on
  the B-rep and not the mesh). `moved_mm` says how far it moved. A face
  that grew keeps its markup.
- `on` or `moved` with `followed_to`: the name became one successor
  through whole, unsplit `;M<tag>` steps, for example a chamfer on a rim.
  `assembly::FollowedFace` is the rule a fastener's seat already follows
  (docs/modeling/toponaming.md#resolving-a-name). The stored name does not
  change. It changes only on an explicit re-pin.
- `not_built`: the feature that makes the element exists but is not built
  now, because it is past the rollback bar, suppressed, or in another
  configuration. `why` says which.
- `lost`: the element is gone. `why` comes from `topo::UnresolvedReason`,
  the one sentence every reference uses. A split names its pieces ("split
  by Slot (4) into … pick the one you meant"). A deleted feature,
  occurrence or document is named in words.

**A lost markup is never re-pinned by the app.** Its pin stays at the last
world point it resolved to, in the lost style, and the card says why. Only
`repin_markup` or **Re-pin** in the card moves it, and a re-pin adds a
`repinned` message to the thread that names the old and the new anchor. A
markup is a statement about one face. Moving it to a neighbouring face
would make the reviewer appear to say something they did not.

`list_markups` also reports `changed_since: bool`, which compares the
document's input hash now with `written_against.input_hash`. For a
resolved markup it compares with `resolution.input_hash`. A reader can see
whether the design moved since the note, and since the fix.

## Saved form

A directory project stores one folder per markup, so writing a reply and
resolving touch different files:

```
markups/<id>/markup.json        anchor, status, by, created_at, written_against, view, resolution
markups/<id>/<at>-<msgid>.json  one per message; the file name sorts as the thread reads
```

The ids are minted, so there is no `markups_next_id` in `project.json`.
A lone part's single file carries the list as `markups` in its envelope,
the way it carries `requirements`. A markup that names another document
keeps the project in the directory form.

The format changes, so this is a **vNEXT** bump: raise `kVersionPending`
(`src/core/io/SerializationInternal.h`), add a row to *Pending changes*
(docs/versioning/format.md#pending-changes), and add the golden
`tests/golden/vNEXT-markups.json` with its `.expect.json`
(docs/versioning/format.md#a-bump-takes-its-number-when-it-lands). The
loader refuses the following, naming the file:

- an unknown key, status, outcome, `by.kind` or anchor kind;
- a message with an empty or overlong text;
- two messages with one id;
- a `markups/<id>/` folder that has messages but no `markup.json`.

Markups are not on any undo stack, like requirements. Ctrl+Z never takes
back a reply. An edit marks the project dirty, and the next save commits
it.

## How markups merge

The layout is chosen so that git merges the common cases cleanly
(docs/versioning/history.md#branches-and-merging):

| both sides… | result |
|---|---|
| added markups | different folders, clean |
| replied to one markup | different message files, clean; the thread reads in time order |
| changed `markup.json` disjointly (one resolved it, the other re-pinned it) | git merges disjoint lines, clean |
| changed the same field (both resolved it, or one resolved and one reopened) | an **Item** conflict on `markup.json`, labelled "Markup" in the Conflicts panel, settled by `TakeField`; both sides' `resolved`/`reopened` messages stay in the thread whichever one is kept |
| one deleted it, the other replied | git leaves the reply in a folder with no `markup.json`: **a new class, found by `Scan`'s walk** like a duplicate id. "Markup *note* deleted on one side and answered on the other": **Mine** removes the folder; **Theirs** brings `markup.json` back from the side that kept it |

`ProjectMerge::Locate` learns the `markups/<id>/…` path shape, so a
conflict reads as a markup with its note's first line, never as a path.
`SummarizePaths` names markup commits in the History panel ("Resolved
markup 'wall too thin' in part Bracket").

`merge_finish` does not refuse on a lost markup, because a markup is not
geometry and `Verify` stays the bar. Its answer lists `markups_lost`, the
markups the merged model no longer resolves, so the merge reports in its
own response that the other branch deleted what a review was about.

## RPCs

These live in a new domain module, `src/remote/RemoteMarkups.cpp`, with
its own `MethodDoc` table (docs/scripting/rpc.md#the-methoddoc-table).
Every write is `NotInBatch`, because no undo history holds it (as for
`add_requirement`). Every write reads and checks all its parameters before
it changes anything (docs/scripting/rpc.md#a-refused-call-changes-nothing).

| RPC | does |
|---|---|
| `list_markups {status?: open\|resolved\|all, document?}` | each markup with its anchor, `where`, `changed_since`, thread and resolution; `open` is the default |
| `add_markup {text, anchor, by?, view?}` | a new open markup; `view` defaults to the current camera when the anchored document is in front; answers the markup with its `where` |
| `reply_markup {id, text, by?}` | appends a message |
| `resolve_markup {id, outcome: done\|declined, text, by?, commit?}` | closes it. `text` is required and says what addressed it. The app records the input hash now. `commit`, when given, must be in the history (`GitVault`), else the call is refused. A markup that is already resolved is refused |
| `reopen_markup {id, text, by?}` | opens it again, with a reason |
| `repin_markup {id, anchor, by?}` | the only way an anchor changes |
| `remove_markup {id}` | deletes it and its thread |

`open_project` and `get_state` report `open_markups: n`. An agent told to
"open the design and work through the review" then sees from its first
call that there is a review. The RPCs reach the MCP server through
`rpc()` and `describe` like any row, so the 25-tool surface does not grow
(docs/scripting/mcp.md#the-size-budget). `rpc.py` and `rpc-surface.json`
are regenerated.

The intended agent loop is: `list_markups`, then `set_camera` with the
markup's `view` and a screenshot to see what was meant, then the edit,
then `resolve_markup {outcome: done, text: "wall 2 → 3.2 mm (Shell 5)"}`,
then `save_project`. The commit that holds the resolved `markup.json` is
the version that addressed it.

## GUI

- **Review panel** (`src/ui/ReviewPanel.{h,cpp}`), docked with Model
  beside Requirements, and present while the project has a markup or
  Review is turned on (docs/ui/panels.md#other-dock-panels). Each row shows
  the state colour, the first line of the note, the author, the document,
  the reply count and, when the anchor is lost or not built, why. A filter
  chooses open, resolved or all. Clicking a row opens its card.
- **The card** is a floating window (docs/ui/panels.md#floating-windows).
  It shows the thread, a reply box, **Resolve** (Done or Declined, with the
  text), **Reopen**, **Go there** (switches to the document's tab and puts
  back the `view`), **Select** (selects the anchor), **Re-pin** (to the one
  selected face, edge, occurrence or feature), and **Delete**.
- **Adding a markup**: the command *Add review note* (in the command
  table, docs/ui/keybindings.md) pins to the one selected item. The
  viewport's context menu on a face or an edge adds the point clicked,
  which is direct manipulation and needs no second pick. The card opens
  empty. Esc or Cancel leaves nothing behind.
- **Pins** are drawn by `SceneOverlays.cpp` as numbered screen-space
  markers at the world point of each markup on the active tab's document,
  coloured by state: open, resolved, lost or not built. A click on a pin
  opens its card and is consumed, so it never selects the face beneath it
  (docs/ui/selection.md#the-pick-pipeline). A View-menu toggle hides all
  pins. The headless mode has no panels, so it draws no pins.
- `markups/` joins the files the disk stamp covers
  (docs/versioning/README.md#changes-made-outside-the-app), so markups
  written by another instance show after the reload the poll already
  offers.

## Files

- New: `src/core/Markups.{h,cpp}` (the model, its JSON, anchor resolution),
  `src/remote/RemoteMarkups.{h,cpp}`, `src/ui/ReviewPanel.{h,cpp}`,
  `tests/test_markups.cpp`, `tests/markups_smoke.py`,
  `tests/golden/vNEXT-markups{,.expect}.json`.
- Changed: `src/ui/AppState.h` (`markups`), `src/ui/ProjectActions.cpp`
  (write and read `markups/`, beside `WriteRequirements`/`ReadRequirements`),
  `src/core/io/Serialization.cpp` (the single-file `markups` key),
  `src/core/io/SerializationInternal.h` (`kVersionPending`),
  `src/core/io/ProjectMerge.{h,cpp}` (path shape, the orphaned-thread walk
  and its two resolutions, `SummarizePaths`), `src/remote/RemoteProject.cpp`
  (`markups_lost` on `merge_finish`, `open_markups` on `open_project`),
  `src/remote/RemoteDispatch.cpp` (`open_markups` on `get_state`, the table
  registered), `src/ui/SceneOverlays.cpp` (pins),
  `src/ui/Commands.cpp` (the command), `src/ui/DockLayout.cpp`,
  `src/app/guitests/GuiTestsProject.cpp`, `tests/test_projectmerge.cpp`,
  `tests/two_collaborators.py`, `tests/CMakeLists.txt`.

## Verification

- `tests/test_markups.cpp` `[markups]` covers:
  - the JSON round trip and every refusal in the loader list;
  - anchor states on a real part: a dimension change that leaves a face
    `on`, a face that grew giving `moved` with the right `moved_mm`, a
    chamfer on the rim giving `followed_to`, a slot that splits the face
    giving `lost` with the split sentence naming both pieces, a deleted
    feature giving `lost`, the rollback bar and a suppression giving
    `not_built`, and a removed occurrence giving `lost`;
  - the case that matters most: a lost markup is still lost, and still on
    its old name, after another regeneration, even though a neighbouring
    face sits where it was.
- Golden `vNEXT-markups`: a lone part holding one markup of each anchor
  kind, a thread and a resolved markup, read back and compared.
- `tests/test_projectmerge.cpp` `[merge]` covers: markups added on both
  branches and replies on both merging clean with the thread in order;
  both sides resolving giving an Item conflict that `TakeField` settles,
  with both sides' messages kept; a delete against a reply found by `Scan`,
  with Mine and Theirs each leaving a project that loads; and
  `merge_finish` listing a markup whose face the other branch deleted.
- `tests/markups_smoke.py`, on a headless instance:
  - add a markup on a face through the RPC, edit the part, and see
    `changed_since` and `moved`;
  - reply and resolve as an agent, save, reopen, and get the same list;
  - `open_markups` on `open_project`;
  - each write refused with a bad parameter leaving the list unchanged.
  The hostile sweep and `rpc_params_gate`/`rpc_units_gate` pick up the
  rows by themselves.
- `tests/two_collaborators.py` adds the review loop: one instance writes a
  markup and pushes, the other replies and resolves, and a pull brings the
  thread back whole.
- The GUI tests `review/*` cover:
  - the context menu on a face, a note typed, and a pin standing on the
    face;
  - Esc leaving nothing;
  - a pin click opening the card without selecting the face beneath;
  - reply, resolve and reopen from the card, with an RPC write showing
    without a reopen;
  - Go there restoring the camera;
  - a lost pin drawn in its style with the reason on the card;
  - the panel absent when there are no markups.

## Docs when it lands

- A new area page, a `review/README.md` under docs, with its row in the docs
  README's table.
- docs/versioning/format.md: the version row and `markups/` under the
  directory form.
- docs/versioning/history.md: the merge table above, and the new
  conflict class in the five-class table.
- docs/versioning/README.md: the project on disk.
- docs/modeling/toponaming.md: markups in the list of things that store a
  name, and in "Resolution and failure" as reported rather than an error.
- docs/ui/panels.md: the Review panel.
- docs/ui/keybindings.md: the command.
- docs/scripting/mcp.md: `open_markups` in what an agent sees first.
