# Versioning: projects on disk

How a project is stored, how the app keeps memory and disk honest with each
other, and how work survives a crash. The git-backed history, merging and
sharing are in [history.md](history.md); the document format's contract and
version history are in [format.md](format.md).

## A project on disk

A project has one of three shapes, chosen by `ui::SaveProject`
(`src/ui/ProjectActions.cpp`):

| shape | when | layout |
|---|---|---|
| single file `.json` | one part saved to a `.json` path (`save_project`, scripts); the GUI's Save As always writes `.lob` | one JSON document, assets base64 inside it |
| flat `.lob` directory | one part, no part-local variables, no tab folders, no section cuts | `index.json` + `features/` + … (see [format.md](format.md#the-directory-form)) |
| project container `.lob` | anything else: several documents, or an assembly, drawing, job or simulation | `project.json` + `parts/<name>/`, `assemblies/<name>/`, `drawings/<name>/`, `jobs/<name>/`, `simulations/<name>/`, each a document directory |

The GUI's Save As turns any other name into `<name>.lob`
(`DocumentIO::ProjectSaveTarget`: `.json` and `.dsgn` are replaced, anything
else appended). `.json` is the
single-document interchange form only: saving a multi-document project to a
`.json` path is refused, naming the `.lob` path to use instead, because the
container would otherwise be a directory named `.json` without the git
history, which keys on `.lob`. Open dispatches on the path: a `.lob` (or
`.dsgn`) or any directory opens as a project (`project.json` present means
the container form), a file as a single document. Picking an `index.json`
inside a `.lob` opens the project -- File > Open File... is the chooser that
can pick one ([opening a file](#opening-a-file)). Every place that asks "is this a
project?" goes through `ui::IsProjectPath` / `ui::NormalizeProjectPick`, and
"is this the folder form?" through `DocumentIO::IsProjectFolderName`.

### The .dsgn extension

`.dsgn` is the project extension from before the app was renamed. A `.dsgn`
OPENS exactly as a `.lob` does, and the app never writes one:

- Saving the project that was opened from `<name>.dsgn` (Ctrl+S, naming a
  version, `save_project` to that path) writes `<name>.lob` beside it. The
  `.dsgn` folder is first **copied** to the `.lob` — git history, adopted
  imports, assets, baked geometry — and the save lands over the copy and
  commits there, so the history carries on. Copied, not moved: the `.dsgn`
  is left exactly as it was, and an older build can still open it.
- From then on the app tracks the `.lob`: title, recents, autosave, history.
  The menu bar says "Saved as .lob", and `save_project` returns `path` (where
  it went) and `migrated_from` (the `.dsgn`).
- A `.lob` already beside it refuses the save (it is another project, or an
  earlier migration); Ctrl+S then opens Save As. A save to any other `.dsgn`
  is refused, naming the `.lob` to use.
- A `.dsgn` shows no history in the History panel: a restore or a named
  version would write into it. The first save makes the `.lob` that has it.

**`.lob` is the folder form only; the single-file form stays `.json`.** One
extension for both would leave a path that does not exist yet unable to say
which it wants, and the two differ in capability (git history, import
sidecars, baked geometry) — the bug class the `.json` refusal above exists
for. Nor would a single file buy a double-click: no MIME glob reaches a
folder, since file managers type every directory `inode/directory` whatever
its name (`gio info -a standard::content-type x.lob`). The desktop entry
passes a path (`Exec=lobole %f`), which the command line opens as `--file`
does ([packaging](../packaging/README.md#the-install-layout)).

In the flat form the one part's file carries the project-scope variables; in
the container they live in `project.json` and each part's `index.json`
`parameters` are that part's local scope.

### Serialization modules

| file | holds |
|---|---|
| `src/core/io/SerializationInternal.h` | `kFormat`, `kVersion` (`kVersionLanded` + `kVersionPending`), shared JSON helpers |
| `src/core/io/Serialization.cpp` | envelopes, `Save`/`Load`, `SaveDir`/`LoadDir`, assemblies, drawings, jobs, a lone part's project tables, requirements and templates, the study results' and drawing projections' files, load refusals |
| `src/core/io/SerializeFeatures.cpp` | `FeatureToJson` / `FeatureFromJson`, sketch entities and constraints |
| `src/core/io/SerializeAssembly.cpp` | occurrences, mates, relations, exploded views, motion studies and their saved results, the clearance assertions an old file carries |
| `src/core/io/SerializeStudies.cpp` | FEM and topology studies and their saved results (the `.result.bin` arrays) |
| `src/core/io/SerializeSimulation.cpp` | the simulation document, its stored results and meshes (the `.mesh.bin` arrays) ([how a simulation is saved](../simulation/README.md#how-a-simulation-is-saved)) |
| `src/core/io/SerializeDrawingProjections.cpp` | a drawing view's saved projection (the `.projection.bin` arrays) |
| `src/core/io/SerializeConfigurations.cpp` | part and assembly configurations |
| `src/core/io/SerializeCam.cpp` | CAM setups, tools, operations |
| `src/core/io/AtomicWrite.cpp` | `WriteTextAtomic`: temp + rename, skips identical content |
| `src/ui/ProjectActions.cpp` | the project container, open/save/recover, staged-import adoption |

A format change bumps `kVersion`, adds a golden at the new version and a row
in [format.md](format.md#version-history). On a branch the number is the
placeholder `vNEXT`, and `tools/merge-branch.sh` numbers it as the branch
lands ([how](format.md#a-bump-takes-its-number-when-it-lands)). All of it is
gated by `tests/test_golden.cpp` and `format_version_gate`.

### What a load refuses

A reader given a damaged file does one of two things: refuses it, naming the
file and what is wrong, or loads it correctly. It never loads a document
that is silently missing content, because the next save would write over
the original without it. Every reader opens a `readctx::FileContext`
(`src/core/io/ReadContext.h`) around each file it reads, so any refusal
from inside it arrives as `features/7-fillet.json: features[...]: ...` (a
project container's documents add their directory: `parts/stand/…`), never
as nlohmann's bare `type_error.302`.

The loader refuses, naming it:

- a file that does not parse, holds git conflict markers (`<<<<<<<`), or
  writes one key twice in an object (`readctx::ParseStrict`; nlohmann keeps
  the last and drops the first), or nests a value deeper than 256 levels
  (`kMaxJsonDepth`: nlohmann copies and prints a value recursively, and ten
  thousand nested brackets ran a copy off the stack);
- a part listing more than 50 000 features (`kMaxPartFeatures`, beside
  `kMaxJsonDepth` in `src/core/io/ReadContext.h`): "a part holds at most
  50 000 features; this one lists 104 857". Both part loaders check the
  `features` list (the single file's, the directory's index) before one
  feature is built, so the refusal costs the parse and nothing more: a v1
  box grown to 104 857 copies of its feature had rebuilt past 8 GB. It is
  a sanity bound, not a default: the largest real part here holds a few
  hundred, and one near the limit would take far too long to rebuild to
  be used. An assembly's occurrences are not limited. So that the app
  never writes a part it cannot open, every path that adds a feature asks
  `readctx::CheckFeatureRoom(doc, n)` before its first change and refuses,
  naming the limit: `add_feature` (a `batch` too), `derive_occurrence`,
  `import_sketch` and `import_step`, a template placed or unlinked,
  `split_for_printing`, and in the GUI a sketch begun (the plane pick stays
  armed and says why) and the tool window (Accept disabled).
  `tests/test_conventions.cpp` fails an `AddFeatureCommand` built in a
  function that does not call it. If real work ever reaches the limit, it
  is raised in that one place;
- a key no reader of that object knows, naming it and every key that is
  accepted (`readctx::RefuseUnknownKeys`, in every `…FromJson`, in the
  envelopes and in `project.json`). A newer build's keys come with a newer
  version, which is refused too. A key a reader accepts and does not use (a
  written type tag, `next_entity_id`, a CAM op's `tool_number`) must still be
  what it says (`readctx::RequireTag` / `RequireCount`);
- a version newer than `kVersion`, one that is not a whole number, one older
  than its kind of document (assemblies arrived at 23, drawings at 30, jobs
  at 73), and a part whose features include a type that arrived after the
  version it claims: the migrations for that older version would rewrite
  content that never needed them;
- two files claiming one id (`15-box.json` and `15-hole.json`), an index
  listing an id twice, an index listing an id whose file is not there, an
  item file whose `id` is not the one its name starts with or that has none
  — per collection: features, studies, study results, configurations,
  occurrences, mates, relations, assertions, motion studies, drawing views
  and dimensions — and in a single file, two items of one list sharing an
  id, an id that is not a whole number above 0, or an item other than a v1
  feature with no id;
- a sketch with two entities sharing an id; a parameter defined twice; a
  Cope's or a Derived feature's id list naming one id twice (a damaged file
  listed one a million times), and a CAM operation listing one target
  twice;
- an asset an image or a Derived snapshot names and `assets/` (or the
  single file's `assets` map) does not hold, naming the feature file that
  names it too (the damage may be in that name);
- a document of another kind; in `project.json`, a document entry with no
  `type` or one this build does not know, a `dir` that is not there, an id
  listed twice, no documents at all (it crashed the open), more section
  cuts than the renderer carries
  (`kMaxClipPlanes`, 4, which is all `AddSection` allows);
- a name, a path or a symlink that would reach outside the project
  ([format.md](format.md#paths-in-a-project));
- a value of the right type that a writer would not write back: a
  fixed-size array of another size (`[x, y, z]` with a fourth number, an
  explode step's offset of four), half an element reference, an element of
  no feature where the writer writes only a set one (a sketch's `face_ref`
  or a distance tolerance's `ref2` with feature 0), a constraint point ref out of its range, a leader that
  points at nothing, an `fcf` frame on a note that is not one, a flat mill
  with a `tip_angle`, tabs without a count, an `active_configuration` the
  document does not have, a sketch plane whose axis lies along its normal,
  a `rollback` past the last feature, a Hole's `thread_depth` or
  `drill_point_deg` below 0 (written only above it), an `angle_deg` or
  `value_deg` past a full turn (written as radians, which the next read
  would refuse), a print row's `to_mm` at or past the and-up sentinel, a
  template instance's value naming no parameter of its definition;
- an id that is not one: not a whole number (2^64 parses as a float and
  read as 0, "none": an `active_configuration`, a CAM target's `part`, a
  drawing view's `base_view`), 0 where the writer writes only a real one (a
  relation ride's `mate` of -0), a sketch entity id past the 32 bits it is
  stored in (2^53 + 1 narrowed to entity 1), an instance or generation id in
  a Derived copy;
- a key the writer writes only beside another, without it: a relation's
  `ride` without its `teeth`, one of `teeth_a` / `teeth_b`, an occurrence's
  `attach_offset`, `attach_rotation` or `attach_seat` without
  `attached_to`, a CAM stock's `size` or `place` without mode `"fixed"`, a
  `finish_stock` without its `finish_tool`, a clearance assertion's
  `measured_mm`, `checked_key` or `note` without its `verdict`, an assembly
  sequence without steps, a `name` beside a print envelope's `profile`
  (which would write over it), and a key of another kind or analysis (a
  spline Curve3D's `axis`, a static study's `num_modes` or topology keys);
- a pre-v4 sketch listing one constraint twice: the migration drops a
  constraint on a rigid rect, and a list grown to 155 344 copies of one
  lost every copy.

A save refuses an item with id 0 (see [format.md](format.md#stability-guarantees)).

### A lossy load

A load that keeps going past damage reports it: one `readctx::Drop` per
file it could not keep — `{path, pointer, reason, derived}` — collected by
`readctx::CollectDrops` into the `LoadReport` that travels with the read
(`ui::LoadedProject::drops`, then `AppState::openDrops`). What loads around
damage, rather than refusing:

- a file in a collection directory that the index does not list, or whose
  name starts with no id: not loaded, and a save would delete it (a save
  prunes every collection directory, an emptied one too, so the app does
  not leave one behind itself: [a save writes exactly the
  project](#a-save-writes-exactly-the-project));
- an asset nothing names (the single file's `assets` map);
- derived data, marked `derived`: a study or motion result that does not
  read (or whose `.bin` is not the size its json says), a drawing view's
  saved projection that does not read, and baked geometry that cannot be
  used for damage rather than age (unreadable, a link out of the project,
  one `.brep` named for two bodies, or not matching its `content_hash`). It
  is rebuilt.

A document that loaded with a drop that is not derived is not saved back
over the path it came from by default, because that save would lose the
content for good (`ui::SaveProject`, `SaveWouldLoseDrops`):

- GUI: the menu bar shows "Opened incomplete" (or "Results dropped" when
  every drop is derived) with the list. Save raises "Save over an
  incomplete open?" listing each drop, with three ways out: **Save a
  copy…** (the default: the save dialog, leaving the original as it is),
  **Overwrite anyway** (saves, and logs the drops once more) and
  **Cancel**.
- RPC: `open_project` returns `dropped`; `save_project` to the same path is
  refused, naming each drop, unless the call passes `overwrite_lossy: true`,
  when it saves and its reply's `warning` repeats what was lost.
- A save to any other path (Save As) is never blocked. A save over the
  source clears the drops.

### A save writes exactly the project

What a save leaves in the folder is the project and nothing else, so the
next commit records what went:

- inside a document, each collection directory is pruned to what the save
  wrote (features, configurations, assets, studies, an assembly's
  occurrences, mates, ...; a drawing's views and dimensions), and the
  project's `requirements/` to its requirements;
- in the container, a document folder `project.json` no longer lists --
  a document closed, renamed (its folder is its name), or deleted -- is
  removed (`RemoveUnlistedDocuments`, `src/ui/ProjectActions.cpp`), after
  `project.json` is written, so a torn save leaves a folder the index does
  not list, never an index naming a folder that is gone. Before, every
  closed or renamed document's folder stayed, and every commit carried it;
- a save that changes the form removes the other one: a project down to
  one part saves in the one-part form and removes `project.json`, the
  document folders and `requirements/` (before, `project.json` stayed, and
  the open, which reads it first, opened the project as it was saved
  before); a container saved over a one-part folder removes its
  `index.json`, `features/`, `configurations/`, `studies/`, `assets/` and
  `geometry/`.

Only what the format owns is removed: a folder under `parts/` (or
`assemblies/`, `drawings/`, `jobs/`, `simulations/`) that holds a
document's `index.json`, or one that holds no file at all however deep (a
document's folders whose files were moved out by hand: git tracks no
directory, so no checkout or clean removes them), never a symlink, never
anything else a person put there. `project.json` is written temp + rename like every other file.
Tests: `tests/test_project_save_exact.cpp`.

### A file no save wrote

Every save commits everything in the folder (`GitVault::CommitAll` is
`git add -A`), so a file the project's history does not have -- untracked
-- was put there by something other than the app. The usual one is a copy
of an older checkout of the project over a newer one, file by file (`rsync`
without `--delete`, `cp -n`): it brings back exactly the files the newer
saves removed. A copy of a project folder is made whole, or not at all;
`tools/merge-branch.sh` carries a worktree's `scratch/` projects that way:
one main does not have is copied, one whose history holds main's last save
(and main's has nothing uncommitted) replaces main's, and any other goes
beside main's as `<name>.lob.<branch>`; only the other files are carried
one by one, never over main's.

What the open does with such a file is what it does with any file it finds
([a lossy load](#a-lossy-load), [what a load refuses](#what-a-load-refuses)):
one whose id no index lists is left out and reported; one claiming an id
another file of the collection has is refused, because which of the two is
the project cannot be read from the files. When a refusal names a file the
history does not have, it says so (`ExplainUntracked` around
`ui::ReadProject`): `parts/upright/: two feature files claim id 60
(features/60-curve3-d.json and features/60-refine.json) ... --
parts/upright/features/60-refine.json is not in the project's history (no
save wrote it), and neither are 554 other files in the folder: left by a
copy over the project, not by the app. `git clean -fd` inside it removes
every such file and restores the last save`.

## Baked geometry

A `.lob` part is a recipe: a feature list re-executed on open. To make
opening a load rather than a rebuild, a save also writes the built bodies
beside it (`src/core/io/GeometryCache.{h,cpp}`):

```
<part>.lob/geometry/
  index.json    geometry_format, chain_hash, occ_version,
                shape_digest_scheme, and per body its name, material,
                producing feature, element map, its input digest as built
                (shape_digest), and what the features stamped on it (bends,
                thread regions, ring grips, thread and hole marks, a Derived
                copy's source body)
  0.brep …      one binary B-Rep per body (BinTools)
  1.mesh …      a mesh body's own triangles: a header, the counts, double
                positions, uint32 triangles; named by `mesh` in the index
                (format 7, docs/interchange/README.md#mesh-bodies)
```

The element map travels because face and edge names are transient in memory,
and a drawing dimension or a mate referencing a face must still resolve after
a load that executed nothing.

**The blob is only an accelerator.** On load the recipe is read first and
the blob is offered to the document (`Document::AdoptBakedGeometry`). The one
regeneration that follows compares the chain hash it computes
(`Document::TipChainHash`, the same hash the regeneration cache keys
on, over every feature's JSON plus the active configuration's suppression)
with the blob's:

- match: the bodies are installed and nothing executes;
- anything else (absent, truncated, a different `geometry_format`, a hash
  from another recipe, a feature file edited by hand or by a merge): the
  blob is ignored and the document rebuilds.

The index also carries a `content_hash`: FNV-1a over the index itself
(without that key) and every `.brep` it names. The chain hash says which
recipe the blob was built from; the content hash says the blob is still what
was written. A blob whose index or bodies were edited or damaged while the
chain hash survived (a body list grown, an element map changed) would
otherwise be adopted whole; it is ignored, the part rebuilds, and the load
reports a derived drop ([a lossy load](#a-lossy-load)). A blob without one
(an older build's) is read on the chain hash alone, and an older build
ignores the key, so it moved no `geometry_format`. Before any `.brep` is
read, an index that names one file for two bodies is ignored the same way:
the writer gives every body its own, and a body list grown by copies of one
entry would otherwise read and hash that file once per copy (25 000 copies
of a 50 KB body, 1.25 GB) only to find the hash wrong, and, without a hash,
load the copies as bodies. A blob that cannot be used because of damage — not
because it is old or from another recipe — is reported the same way.

A blob that no longer matches the recipe makes an open slower, never wrong.
Consequences:

- **A model with a failed feature is not baked**, and neither is one with no
  bodies. A blob is a claim that this is what the recipe produces.
- **An unchanged save rewrites nothing**: when the blob already carries the
  current hash AND the bodies in memory were installed from that very blob
  with nothing executed since (`Document::BodiesAreBlob`), it is left alone,
  so repeated saves add nothing to git. The hash names the recipe, not the
  code that ran it: a part this build regenerated, or one opened from another
  project and saved here, is written even under a matching hash (a body whose
  bytes did not change keeps its file), or a kernel fix would never reach a
  project saved before it.
- **Datums still execute on a baked open.** A datum plane, axis, frame or
  curve (`Feature::IsDatum`) produces state rather than a body, and the blob
  carries only bodies; skipping them would leave a mate anchored to a Frame
  at the identity. They run against the installed bodies, in list order.
  Feature warnings recorded at bake time are restored.
- **What features stamp on a body travels with it**: its element map, its
  bends, its threads (`ThreadRegion`, what a screw may engage, and
  `ThreadMark`, what a thread mill reads; geometry format 3), its hole marks
  (4), its ring grips (5), a Derived copy's source body (`derived_from`,
  6: how a reopened copy finds the size bands its snapshot carries and its
  source body's print settings), and its snap hooks' noses (`snap_noses`, 9:
  what a contact check [relieves](../inspect/README.md#a-snap-hooks-nose)), and
  its own `reference` flag (11: a reference part's bodies were written with
  the part's flag over their own, so turning the flag off after a reopen
  made a hull envelope, a swept volume or a mirrored ghost matter). A baked open re-derives none of them, and
  without the threads every screw in a reopened tapped hole read as an exact
  clash.
- **A body's input digest travels with it** (`shape_digest`): the digest
  studies and requirements key on, taken from the body as built. Reading the
  bytes back can move a frame a last place on every read, so the body read
  back cannot give that digest again; it carries the saved one
  ([studies as jobs](../simulation/README.md#studies-as-jobs)). Digests of
  another `shape_digest_scheme` are ignored. An older build ignores the
  keys, so they moved no `geometry_format`.
- **A different OCC version loads the blob anyway**, with a log line.
  Rebuilding could reorder faces and move the element names that dimensions
  and mates reference; the geometry the author saw is the geometry loaded.
- **The hash is of what the save writes.** A feature whose evaluation writes
  into its own recipe is hashed after it: a sketch with a dimension on a
  variable holds the solved positions, and hashed on the ones its solve
  started from, a part saved after `set_variable`, or after that and an
  undo, opened by rebuilding ("the recipe changed").
  `tests/test_baked_geometry.cpp` ("A variable set and set back opens on
  its baked geometry").
- **Only the tip is stored.** The regeneration cache is seeded with
  hash-only placeholder entries (`RegenCacheEntry::bodiesValid == false`)
  plus the tip, none holding a clone of its feature, so a later regeneration
  with no edit is free, but the first edit rebuilds from the start, and so
  does the first return to the opened state (nothing evaluated it in this
  session to return to). An edit that leaves a feature the same evaluation
  -- a material, a mass, an appearance or a name, set through
  `ModifyFeatureCommand`, its undo and redo -- is not one:
  `Document::ReplaceFeature` hands the new object the old one's derived
  state when the two are keyed alike (the chain hash's input,
  `KeyOf`), as a cache hit restores a clone, so the regeneration is the
  hit it is. A material set on a machined upright straight after an open
  rebuilt every feature of it (5.2 s) before.

`Document::CopyWithGeometry` uses the same mechanism for an in-memory copy
(a motion study's snapshot of an assembly): the copy is offered the source's
bodies and keeps them only if the hash agrees, otherwise it rebuilds. It
returns a pointer on purpose: `make_unique<Document>(CopyWithGeometry(d))`
on a by-value return would bind the copy constructor and regenerate anyway.

When a project's parts cannot use their blobs, the open rebuilds them side by
side, the menu bar shows "Geometry rebuilt" until a save re-bakes, and
`open_project` reports `rebuilt_parts` and `rebuild_reason`
("no saved geometry", "from an older build", "from a newer build", or "the
recipe changed since the geometry was saved"; `DocumentIO::InspectGeometry`
reads the first three without loading the bodies).

**In git.** Geometry is committed by default, so a clone or an old checkout
opens fast and the geometry is pinned against kernel drift. Every save writes
`.gitattributes` marking `geometry/*.brep` and `geometry/*.mesh` `binary
-merge -diff`: a conflict
on derived data is resolved by taking either side, and the hash decides
whether it survives. `commit_geometry: false` in a part's `index.json` turns
it off: `geometry/` is deleted and a `.gitignore` keeps it out. Adding a git
remote sets this on every part (see [history.md](history.md#sharing-through-a-remote)).

## Unsaved changes

Whether the project is dirty is one question — the close prompt, the
window title's `*`, `ping.dirty` and autosave all ask `ui::ProjectDirty` —
and it is answered by each document's **save stamp**, not its version.

`Document::Version()` moves only when the model regenerates, and a part
carries saved state that regenerates nothing: its tolerances, units, tube
rules and print process, a configuration that is not the
active one, its image assets. Compared by version, an edit to any of those
read clean and was dropped on close without a prompt. So
`Document::SaveStamp()` is the version plus a count of those edits
(`MarkEdited`), and the rule has three backstops:

- **Every mutator of saved state regenerates or calls `MarkEdited`.**
  `test_conventions.cpp` scans `Document.h` and fails on a new `Set*`/
  `Add*`/`Remove*`/... that does neither, or on a new non-const accessor
  into saved state — the way round every mutator. Studies and
  configurations are read-only from outside (`ReplaceStudy`,
  `ReplaceConfiguration` edit them); `StudyForRun` is the one write door,
  for a solve's transient fields.
- **Every command, undo and redo stamps** (`CommandStack`), whatever it
  touched. An undo back to exactly the saved content still reads dirty: the
  stamp only grows, which errs towards one prompt too many.
- **The other document kinds have their own**: `AssemblyDocument::SaveStamp`
  (its units), `cam::JobDocument::
  SaveStamp` (a job's `Version()` is only a cache key; `MarkJobEdited` and
  every `JobUndoGuard` that records a step count the edit, which is how the
  CAM RPCs reach it), and a drawing's `Version()`, which every drawing edit
  bumps. An assembly, drawing or job undo restores a snapshot, so the
  restore moves its version and stamp PAST the current ones — the snapshot's
  own could equal the stamp the last save took.

Each slot remembers the stamp it was saved at (`AppState::lastSavedVersion`
for the active tab, `PartSlot::lastSavedVersion` for the rest), and
`ProjectDirty` is true when any slot's stamp differs or `projectMetaDirty`
is set — which is now only for what belongs to no document: adding,
deleting or renaming a document, folders, project variables and tables,
catalogs, requirements and their evidence. `MarkProjectSaved` /
`MarkProjectOpened` re-stamp every slot. Opening a sketch moves the view
rollback and regenerates without being an edit, so it re-stamps a clean
document (`SetViewRollbackKeepingDirt`).

A project read again from disk -- a reload, a branch switch, a finished or
abandoned merge -- goes through `ui::ReopenProject`, which marks it opened:
without that the stamps of the documents it replaced stayed, and a project
just read was unsaved.

A version number is not an identity: versions restart at 0 whenever a
document is replaced, so anything that tracks "this document at this
version" also keys on `Document::InstanceId()`.

### The unsaved-changes prompt

An action of the person's that would drop unsaved work is held, and
**Save / Discard / Cancel** asks first, naming the project and how many
documents have unsaved changes (`src/ui/UnsavedPrompt.{h,cpp}`).
`ui::AfterUnsaved` is the one way in: it runs the action at once when
`ProjectDirty` is false, after stamping saved any document whose content is
[as it was saved](#autosave-and-recovery).

What goes through it: the window's close button and File > Exit
(`ui::RequestQuit`), File > New, Open Project, Open File, Open Recent and its
Unsaved work, recovering from the stop offer or the crash notice, Reload in
the History panel, the merge half of Pull (for edits made while it fetched),
Finish and Throw the merge away in the Conflicts panel, and safe mode's two
restart buttons. A new button that replaces or ends the document belongs
there too. Restore, Checkout, Merge and Pull in the History panel are
disabled while there are unsaved changes, so they have nothing to ask.

- **Save** is File > Save. A never-saved project asks where, and cancelling
  that dialog drops the held action. A project
  [changed on disk](#changes-made-outside-the-app), or one whose
  [open lost content](#a-lossy-load), gets its own question; the held action
  goes on if that ends in a save and is dropped otherwise. A save that fails
  leaves the prompt up with the reason.
  Without the prompt (File > Save, Ctrl+S, Save As, the History panel's Save)
  a failed save says why in a **Not saved** message (`AppState::saveError`).
- **Discard** deletes the project's autosaves, or this instance's unsaved
  slot (`ui::DiscardWork`), so discarded work is not offered back. They are
  deleted again when the replacement is marked opened, since an open runs off
  the frame and autosave may write in between. An open that fails or is
  cancelled leaves the old project open, and its work is autosaved again
  (`ui::KeepDiscardedWork`).
- **Cancel**, and Escape, drop the action and leave everything, the autosave
  included. Escape reaches nothing behind the prompt.

Finishing or throwing away a merge offers no Save: it would write the open
documents over the merge. The prompt says so, and that Save Project As keeps
them elsewhere.

Only the person's visible window asks (`AppState::unsaved.asks`, set by
`main()`). `--headless`, `--hidden` and `--gui-tests` runs have nobody to
answer and go straight on, and so does every RPC (`open_project`,
`new_project`), which calls the open itself; `menu_click` on the person's
window is the menu, and asks. SIGTERM, SIGINT and SIGHUP end the windowed
app where it is, prompt or no prompt, and what was autosaved is
[offered back](#a-stop-offers-unsaved-work-back). A window whose graphics
device is [lost for good](../rendering/README.md#a-lost-device) draws
nothing, so it closes unasked; its work was autosaved when the device went.

## Autosave and recovery

`Autosaver` (`src/core/io/Autosaver.{h,cpp}`) is pumped from both the GUI
frame loop and the headless loop; `--autosave <seconds>` sets the interval
(default 60, 0 = off). A document is written when the interval has elapsed,
it is dirty, and it changed since its last autosave — all three measured by
the save stamp ([above](#unsaved-changes)), so a tolerance-only edit is
autosaved like any other. A clean exit (the stamp at the last save, every
slot) removes the sidecar; a dirty one keeps it.

**A copy of the saved file is not unsaved work.** The stamp only grows, so a
document can read dirty with its content as saved — a solve that put every
placement back on its saved bits, an edit undone by hand. Offered back, such
a sidecar was the saved file under another name, and "Recover autosave?" came
up on projects the person had only looked at. So each slot keeps a hash of
its content as opened or saved (`PartSlot::savedContent`, the hash of its
`DocumentIO::*Fingerprint`: what a save would write, nothing a session moves),
and before writing a dirty document `ui::AutosaveProject` compares: one whose
content is as saved is not written, any copy an earlier autosave left of it
is deleted, and it is stamped saved again — the title, `ping.dirty` and a
clean exit then agree. The hashes cost one serialization of every document
at open and at save.

**Who autosaves.** `--headless` and `--hidden` instances autosave only when
`--autosave` says so: they are an agent's, a generator's or a test's, no
person's work lives in them, and they share the person's projects. A
generator's build instance, autosaving on the person's interval, left
sidecars beside the saved projects it had read and moved on from, or was
stopped in the middle of, and the person's next open of one offered them
back. The person's windowed app autosaves on the preference, as before.

**Saved under another name.** A save under a new path (Save As, or a script
that opened one project and saved what it made as another) clears the
autosave of the project it was, as a save there would: its work is saved,
in the new one. It used to stay and be offered on the next open of the old
project.

Where it goes:

| project | sidecar |
|---|---|
| one document | `<project>.autosave`, a single file |
| several documents | `<project>.autosave.d/<dir>.json`, one file per DIRTY document, mirroring `project.json`'s `dir` (`parts/Stand.json`) |
| never saved | `unsaved-<instance>.autosave.json` / `unsaved-<instance>.autosave.d/` in the user state dir |

The user state dir is `RuntimePaths::UserStateDir()`: `$XDG_STATE_HOME/lobole`
or `~/.local/state/lobole`, and `%LOCALAPPDATA%\Lobole\state` on Windows.

Every sidecar file is written temp + rename, so each is complete or absent:
a tool whose job is surviving a crash must never offer a half-written
recovery. That is why a multi-document project gets a directory of
per-document files rather than one sidecar written like a project tree.
Unchanged documents are not rewritten. `ui::AutosaveProject` owns the loop
over documents, because only the UI layer knows what documents a project has;
assemblies, drawings, jobs and simulations autosave as well as parts.

### Every instance has its own unsaved slot

Every instance on a machine shares the state dir — the user's app, and each
agent instance `headless-preview.sh` starts — so the never-saved slot is
named per instance: `<instance>` is the session's stem
(`20261024-031500-4242`, the name of its crash-report marker,
`crash::BeginSession` → `Autosaver::SetInstanceTag`), or `pid<pid>` in a
process without a session. It was one shared `unsaved.autosave.json`: one
instance's autosave wrote over another's recovery copy, and any instance's
save, or clean exit with nothing open, deleted it. Naming it by the session
is what keeps crash recovery working: the session marker lists the slot by
its full name, so the next start copies exactly the dead session's slot
into its report.

A slot outlives its session after a dirty exit. A stopped session's is
offered back at the next start ([below](#a-stop-offers-unsaved-work-back)),
and every one no running instance owns that the person's own app wrote is
listed under File > Open Recent > Unsaved work.

**Each slot records the kind of instance that wrote it**, so an agent's
never-saved work is not offered to the person: before, every headless
session an agent ran left a "1 document" row in that menu. The record is a
one-word sidecar beside the slot, `unsaved-<instance>.autosave.kind`
(`windowed`, `hidden`, `headless` or `gui-tests`, and an older build's
`offscreen`;
`Autosaver::SetInstanceKind`, set by `main()` from the same flags that pick
the session mode), written temp + rename after every write into the slot
(`Autosaver::NoteSlotKind`). A sidecar rather than a field in the slot,
because the slot IS a document in the document format (or a directory of
them): who wrote it is not a property of the document, and a field there
would be a format change for every reader of it to carry. The record goes
with its slot -- `Clear`, `DiscardUnsavedSlot` and `PruneUnsavedSlots`
delete it, and the prune also deletes a record whose slot is gone -- and a
slot this instance takes over is recorded as this instance's. The menu lists
a slot a `windowed` instance wrote, and one with no record
(`Autosaver::OfferedToPerson`): a slot written before the record was may be
the person's. `autosave_status`'s `unsaved_slots` still lists every one,
with its `kind` and whether it is `offered`. The stop offer is unchanged:
only the visible windowed app leaves a stop note, so only its work is
offered back at a start. `crash::CollectDeadSessions`, after copying the dead sessions'
slots into their reports, prunes the slots no live session owns beyond the
newest ten (`kKeepUnsavedSlots`; the shared slot older builds left counts as
one of them) — never a live session's, never its own, and never one a stop
note still names.

A clean save clears every sidecar of the project it saved, and this
instance's unsaved slot — never another instance's. Recovery:

- GUI: on open, a "Recover autosave?" modal names how many documents have
  newer work and when it was autosaved. It does not say what ended the
  session that wrote it, because that is not known here: a crash, a stop
  ([below](#a-stop-offers-unsaved-work-back)) and an RPC that opened another project
  over it all leave one; closing the window or opening another project by
  hand [asks first](#the-unsaved-changes-prompt) and leaves none.
  "Open saved file" deletes it. Accepting lays every recovered document over the project
  (`ui::RecoverProject`). All or nothing — half from one session and half
  from another is a state nobody can reason about: every sidecar is read
  before any is laid over the project, and one that does not load refuses
  the recovery with the loader's own reason, naming the sidecar
  (`the autosave of parts/Stand does not load: …`). The project stays dirty.
  A one-document project's single sidecar is opened as the document it is,
  the whole project, so no tab of the project open before stays; one that
  does not load leaves the project as it was and says why.
- After a crash: the next start's "Loböle closed unexpectedly" notice offers
  the same recovery for the project the crashed session had open, or the
  report's copy of the unsaved slot for one never saved
  ([crash reports](../architecture.md#crashes-and-stalls)).
- RPC: `open_project` returns `autosave_available` and `autosave_path`;
  `autosave_status` lists the documents with recoverable work;
  `autosave_now` writes every dirty document immediately.

The sidecars sit beside the project, outside its directory, so they are
outside its git repository and outside the disk stamp below. A sidecar is
the single-file form, which carries no study result and no drawing
projection -- a simulation's is written without the results and meshes its
single file would carry inline (`DocumentIO::SaveSimulationBody`): an
autosave never writes one, and a recovered document's studies run again
([what a saved result keeps](../simulation/README.md#what-a-saved-result-keeps))
and its drawing views project again.

### A stop offers unsaved work back

A stop is not a crash: SIGTERM, SIGINT or SIGHUP (a kill, a logout, a
launcher restarting the app on a rebuild) gets no crash report. It used to get
nothing at all -- the marker was deleted and the never-saved work sat in its
slot unseen. Now the **visible windowed app**'s stop handler renames its
marker to a stop note, `sessions/<stem>.stopped`, instead of deleting it
(`rename` is safe in a signal handler; the lock goes with the file, so the
note reads as a live session until the process is gone).

When an offer appears: the next start that is itself a visible window takes
every note whose process is gone (`crash::TakeStoppedOffer`, deleting them:
it is said once) and, if any of those sessions left a slot holding a
document, offers the newest: **"Unsaved work from <when it was last
written>"**, how many documents, and **Recover / Discard... / Later**. No
crash wording, no report. Recover opens it as [unsaved
work](#opening-unsaved-work); Discard asks once more ("Delete this unsaved
work? It cannot be undone.") and deletes the slot
(`Autosaver::DiscardUnsavedSlot`, which refuses this instance's own); Later
leaves the slot, which File > Open Recent > Unsaved work still lists. A
crash notice goes first; the start-up notices wait for both.

When it does not:

- a stop with nothing unsaved, or whose work was saved as a project: the
  note names no slot with a document, and goes;
- a crash: the crash notice offers the report's copy instead;
- closing the window: the person chose to leave, and was
  [asked about unsaved changes](#the-unsaved-changes-prompt), so there is no
  note;
- `--headless`, `--hidden` and `--gui-tests` runs: they leave
  no note when stopped and take none when started. A hidden window is an
  agent's or a test's, and every instance on the machine shares the state
  dir -- its work is no one's to be offered to the person at their app. Nor
  are their slots listed by Open Recent, which lists only a windowed
  instance's ([above](#every-instance-has-its-own-unsaved-slot)); their notes
  are still kept from pruning, for the visible start they are for;
- a live session's slot, ever: notes and markers are checked by their lock
  (`crash::LiveSessionStems`).

`autosave_status` reports the pending offer (`unsaved_offer`) and every
slot no live instance owns (`unsaved_slots`), each `{path, tag,
modified_unix, documents, kind, offered}` -- `offered` is whether Open
Recent lists it.

A stopped session that had a SAVED project leaves its sidecar beside the
project, newer than the project file: opening that project by File > Open
Project, File > Open Recent or File > Open File offers "Recover autosave?"
(Open Recent did not, before; it opened the saved file and left the newer
autosave unmentioned). Opening it by `open_project` or a path on the command
line answers `autosave_available` / opens the saved file, as before.

### Opening unsaved work

An unsaved slot opened by its path -- from the offer, from Open Recent's
Unsaved work, by File > Open File, by `open_project` or on the command line
-- is the never-saved document it holds: **untitled** (no project path, so
Save asks where), **dirty**, **not** added to the recent list, and
autosaving into THIS instance's own slot. It used to open as a project at
that path: titled after the slot, remembered among recent projects, and
autosaved to `…autosave.json.autosave` in the state dir. A path inside a
slot's directory is unsaved work the same way (`Autosaver::IsUnsavedSlotPath`,
honoured in `ui::MarkProjectOpened`). A dead session's slot in the state dir
is renamed to this instance's slot when this instance has none, so it is not
offered twice; a live instance's, a crash report's copy, or one elsewhere is
left where it is. `open_project` says `unsaved_work: true` and the slot it
now autosaves to.

A never-saved project of **several** documents autosaves only the documents
it changed, one file each and no project list, so it is not a project to
open: opening the folder is refused, saying so, and Open Recent shows it as
a submenu of its documents, each of which opens on its own. Its offer has no
Recover button for the same reason.

### Opening a file

File > Open Project (Ctrl+O) is a folder chooser, because a project is a
`.lob` folder. **File > Open File...** (`file.open_file`, unbound) is the
file chooser for what that cannot pick: a single-file `.json` document,
a project's `index.json` or `project.json` (which opens that project), or
unsaved work. Anything else is refused, naming what it accepts (a CAD file
comes in through File > Import). Without native dialogs it is the built-in
browser, listing `.json` files.

## A shared project's history

A project folder that arrives with its own `.git` (in a zip, say) brings
that repository's config, and config can make git run commands:
`core.fsmonitor` on any diff or status, filter and diff drivers on add and
diff, credential helpers and `uploadpack` on fetch, includes that pull in
more. The app runs git on open (the conflicts scan) and on every save, so
`GitVault` never trusts it:

- every git call passes `-c core.fsmonitor=false -c core.hooksPath=/dev/null`,
  and `-c protocol.ext.allow=never`: an `ext::` URL is a command, and a
  person's own config could otherwise allow it for a shared repository's
  remote;
- a remote's name, a URL, a branch or a revision follows `--` or
  `--end-of-options`, so one that starts with `-`
  (`--upload-pack=<command>`) is a name and never an option;
- before git runs in a project, `UntrustedReason` reads `.git/config` as a
  plain file (`git config --file … --list`, which runs nothing) and accepts
  only keys that run nothing (`HarmlessConfigKey`: core layout, user,
  remotes' urls and refspecs, branch upstreams, a few more). Anything else,
  or a `.git` that is a file, and git does not run there at all: `IsRepo` is
  false, `Init` refuses to reinitialize, and the History panel says which
  key and how to remove it;
- git runs only in the project folder's own repository, never in a parent
  folder's.

A repository fetched with `git clone` carries no config or hooks, so a
cloned project's history is used as it is.

## Saved results stay out of the history

A study or motion result is saved beside its study
([studies as jobs](../simulation/README.md#studies-as-jobs)), and a drawing
view's projection beside the view
([saved projections](../drawings/README.md#saved-projections)), and a
route's run beside the route
([a saved solution](../assemblies/routing.md#a-saved-solution)), and the
project's repository keeps none of them: `GitVault::CommitAll` (and
`CommitMerge`) writes `*.result.json`, `*.result.bin`, `*.projection.json`,
`*.projection.bin`, a simulation's stored meshes' `*.mesh.json` and
`*.mesh.bin`, and `*.solution.json` and `*.solution.bin`, into the repository's own exclude file
(`.git/info/exclude`, found with `git rev-parse --git-path`), each pattern
added when its line is missing (so a repository an earlier build set up
gains the projections' lines), and takes any such file an earlier build
committed out of the index (`git rm --cached`), leaving it on disk; `Init`
writes the rule from the first commit.

None, rather than the newest: a result is reproducible from its inputs and
named by their hash, so a version needs none to be what it was, and git
keeps every blob it was ever given -- "only the newest" in a history is a
history rewrite on every run. A few re-runs of the yoke's 52 MB static
result held more than the rest of the project together. The newest result
of each study is the one in the working tree, which git leaves alone:
restoring a version keeps it, and the reopen reads it current when the
restored inputs hash the same and stale when they do not; a clone, or a
teammate's pull, carries no results, and their studies run again there.
Because a result is untracked, a new one is not a change to commit and does
not make the project dirty (`GitVault::Dirty`). History written before v154
keeps the results it holds; nothing rewrites it.

## Changes made outside the app

The app holds documents in memory and the project is a directory, so
something else can write it: a `git` command in the app's own terminal panel,
another editor, a second instance. `DocumentIO::StampProject`
(`src/core/io/ProjectStamp.{h,cpp}`) records `{fileCount, maxMtime,
totalSize}` over the project directory — rsync's quick check, not a content
hash. Git writes files with the current mtime on checkout, merge, restore and
pull, so even putting an older tree on disk moves it. It skips two
directories: `.git/` (not the document, and it churns on its own) and
`geometry/` (derived data; the chain hash decides at load). The stamp covers
the recipe. An invalid stamp never matches anything, including itself.

What it cannot catch: a write in the same mtime tick that preserves the exact
byte count. Coarse mtimes or clock skew on a network filesystem widen that
window; the check degrades to "usually notices", never to "wrong".

The stamp is taken by the open itself (both of its success paths: a
single-part `.lob` returns early), in `SaveProject` after the write, and
in `MarkProjectSaved` after the git commit so the app's own commit is not
mistaken for an external write. A project of several documents is stamped
by its read, off the frame, once its documents are read, and the adopt
installs that stamp (`LoadedProject::diskStamp`): walking the FS car's
3400 files twice on the frame was a tenth of a second of its open
([opening a project](../ui/long-operations.md#opening-a-project)).

- **The guard.** Every save goes through `ui::SaveProject` — Ctrl+S, Save As,
  naming a version, `save_project`. When the target is the opened path and
  the disk moved, it refuses. The GUI offers **Reload from disk**, **Save
  anyway** and Cancel; `save_project {force: true}` saves over it.
- **The poll.** `ui::PumpDiskPoll` (`src/ui/DiskPoller.{h,cpp}`) runs once
  a frame from the top of the UI, not inside a panel (a panel behind another
  tab does not run). It asks when the window regains focus and every 3 s,
  since a headless agent can write while the window keeps focus. The
  question is answered on a worker ([below](#the-poll-runs-off-the-frame));
  with git, HEAD is compared first, then the directory is walked.
- **The notice.** A "Changed on disk" label in the main menu bar — text, not
  a button, since both actions discard something — and a banner with Reload
  at the top of the History panel, above its git checks so projects without
  history are warned too. When the change left merge conflicts, the Conflicts
  panel speaks instead.
- `project_changed_on_disk` lets a script ask before it saves.

Merging in-memory edits against a moved disk is not done: "reload or
overwrite" is the choice.

### The poll runs off the frame

On Windows the OM615 engine (3 760 recipe files, a git project) drew at
200+ fps and dropped to a few fps every three seconds: the poll walked the
project and started `git` on the frame. Nothing about the question needs the
frame — the banner must be right before the next save, and the save checks
for itself — so the frame only asks and applies:

- The frame builds a `DiskPollRequest` out of COPIES (the path, the stamp to
  compare against, the HEAD it last saw, the History panel's cached log) and
  hands it to `DiskPoller`, one worker thread, one poll in flight. A later
  frame takes the answer and applies it (`ApplyDiskPollAnswer`), setting
  `diskChanged`/`conflictsStale` as the synchronous poll did.
- An answer to a question that went stale is DISCARDED, part by part: another
  project open (path), the project saved, opened or reloaded since
  (`diskGeneration`, moved by every `StampDiskState`), or the panel's cache
  refreshed by an action meanwhile (`historyStamp`/`remotesStamp`). A
  "changed" answer to a poll started before a save would be our own write.
- HEAD is read from `.git/HEAD` and the ref it names (loose, else
  `packed-refs`) by `GitVault::HeadHash` — no process. `StampDiskState`
  records it the same way, so the two cannot disagree.
- The History panel's log and "saved, not yet a version", and the Sharing
  section's remotes and ahead/behind counts, ride the same worker on a 1 s
  clock while they are drawn. The log is asked AT ONCE when it is owed --
  never read, another project's, or invalidated by an action (a save that
  committed, naming, restoring, a push) -- and the panel draws the list it
  holds until the answer lands ("Reading the history…" when it holds none).
  It used to read an owed log itself, on the frame: after a save had added
  a commit, one `git log` with its changes held the FS car's frame 9.1 s.
  `GitVault::LogsReadOnThisThread` counts the logs a thread read, and the
  GUI test `history/an_owed_list_is_read_off_the_frame` asserts the main
  thread reads none while the list is owed and that the previous list stays
  drawn meanwhile.
- The conflicts scan (F7) rides it too, whenever something could have
  changed its answer: after an open, every save, a merge, a resolution, a
  change from outside. Every save owes one, so on the frame it was a hitch
  the size of the old poll after the most frequent action there is. Its
  answer is discarded when the conflicts were invalidated again or scanned
  synchronously since (`conflictsGeneration`). Who reads the result, and how
  ([history](history.md#branches-and-merging)):
  - showing it tolerates "not scanned yet": the Conflicts panel (the last
    answer, row actions disabled while `ConflictScanPending`), the History
    banner (which defers to the panel while it lists conflicts),
    `ProjectHasConflicts` (no caller today);
  - deciding on it scans for itself: `FinishMerge` (refuses while anything
    needs a decision) and the RPCs `branch_merge`, `pull`, `conflict_list`
    and `conflict_resolve`. A save and a branch merge do not read conflicts.
- What stays synchronous guards a write, which already blocks: the save and
  share paths' `ProjectChangedOnDisk` and the `project_changed_on_disk` RPC.
- It is not a `BackgroundJob`: a poll is nothing the user started or can
  cancel, and on the registry it would show a bar every few seconds and keep
  the idle throttle awake ([long operations](../ui/long-operations.md#what-is-not-on-the-registry)).

Everything the frame reached on a clock rather than from a user action, with
its cost on the OM615 project on Linux (a 389-feature part for autosave;
each figure an average over repeated calls, the range across a quiet and a
loaded machine; Windows pays more for each process start and each stat):

| what | when | cost | where it runs |
|---|---|---|---|
| HEAD, `git log -1` | every 3 s | 18-45 ms | gone: `HeadHash`, 0.01-0.03 ms, on the worker |
| the stamp walk | every 3 s | 41 ms quiet, 190-400 ms loaded (3 760 files) | the worker |
| History log (`git log -60`) and `git status` | every 1 s while the panel is drawn | 16-65 ms plus 34-74 ms | the worker |
| the log's descriptions (`LogWithChanges`) | when the log moved | 74-174 ms | the worker |
| remotes and ahead/behind | every 1 s while Sharing is open | 12-50 ms plus 12-42 ms | the worker |
| History panel trust checks (`UntrustedReason`, `IsRepo`) | every frame while drawn | 0.01-0.03 ms (stats; the `git config` read is cached on the config's mtime) | the frame |
| autosave (`ui::AutosaveProject`) | every 60 s, only with unsaved edits | 19 ms per changed document | the frame: once a minute, only while editing, and a worker would need a copy of each document |
| settings flush | 1 s after a preference or window change | one small file | the frame |
| conflict scan | after an open, a save, a merge, a resolution or a detected change — an event, not a clock | `git diff` plus a walk, about the stamp's | the worker |
| Open Recent menu, recover-autosave modal | each frame while open | one small file, `exists` per entry; one folder listing | the frame |

The instance registry is written only when the port opens and closes, and
the crash-session marker only when the project path changes.

Measured in the windowed app on that project (Xvfb, shadows and SSAO off),
over 30 s with the model tab in front: the longest frame went from 651 ms
to 113 ms, and the slowest UI phase in each second
from 13-170 ms (a spike every three seconds) to 11-25 ms; with the History
tab in front, 658 ms to 115 ms and 13-49 ms to 11-22 ms.

## Imported geometry inside a project

An assembly import extracts one `.brep` per body of each unique product. Before the
project has a folder these land in `<user state dir>/import-staging/`; the
first save into a directory copies them to `<project>/imported/` and
repoints the Import features (`AdoptStagedImports` in `ProjectActions.cpp`),
so a saved project is self-contained. See
[../interchange/README.md](../interchange/README.md#importing-an-assembly).

## RPCs

| RPC | does |
|---|---|
| `new_project` | reset to one empty part, discarding what is open |
| `open_project {path}` | open; returns `autosave_available`, `autosave_path`, `rebuilt_parts`, `rebuild_reason`, `dropped` ([a lossy load](#a-lossy-load)), regen, and a digest against no bodies (every body `added`) |
| `save_project {path, message?, force?, overwrite_lossy?}` | save; `message` is the git commit message; refuses when the disk moved unless `force`, and over a lossy open unless `overwrite_lossy` (then its reply carries `warning`) |
| `autosave_now`, `autosave_status` | force an autosave; list recoverable documents, the start-up's unsaved-work offer and every never-saved session's work |
| `project_changed_on_disk` | the stamp check |

History, merge and remote RPCs are listed in [history.md](history.md#rpcs).

## Reader fuzzing

No hand-picked case damages a file the way a disk, a sync client or a merge
does, so a sweep does: `tests/test_reader_fuzz.cpp` hands every reader
damaged versions of a valid input and holds each case to the rules above.

**The damage** (`tests/mutate/Mutate.{h,cpp}`) is seeded and reproducible.
Each case has a stable id, `<corpus>/<file>:<operator>:<n>`, and is a pure
function of the input, the id and the base seed (xorshift64 seeded by a hash
of the id), so one case replays without the others. Five levels:

- bytes: truncation (every length of a file under 1 KB; else the first and
  last 64 and 1024 spread between), bytes flipped, zeroed and set to 0xff,
  runs dropped, repeated and swapped, garbage appended, the file doubled,
  reversed, emptied;
- text: lines dropped, repeated, swapped and replaced, a word replaced by
  another of the file's, each number in turn and then all of them replaced
  by a liar (the values the hostile sweep sends,
  [rpc.md](../scripting/rpc.md#the-hostile-sweep));
- JSON: a key deleted or written twice, keys reordered (which must load
  identically), a value's type swapped, a number lied about, an enum string
  with one character changed, `version` set to 0, 1, `kVersion`,
  `kVersion + 1`, -1, a string or removed, a value wrapped 10 000 arrays
  deep, an array grown to 10⁶ copies of its first element (at most 8 MB of
  text);
- model: an id reference pointed at no item, at its own or at a later one;
  two items given one id; id 0; items reordered;
- directory: a file deleted, emptied, duplicated under another id or
  unlisted; a document's index swapped for another kind's; a `dir`, asset
  or blob name that leaves the project; a symlink out of it; a result's
  `offset`, `count` or `bin_bytes` lying.

**The corpus** is every golden in its single-file form and, saved by this
build, in its directory form (with a saved study result on
`v153-saved-study-results`, a motion result on `v87-motion-study`, and the
committed `v162-stored-projection` drawing), one project container of every
document kind with variables, a folder, a section and a requirement; and,
for the readers outside documents, fixtures written by the test: a settings
file with every key, a keymap and a window; a machine and a print profile
store; a dead session's marker, crash file and log beside an earlier
report; the instance registry; a project's autosave sidecars; a git vault
with two commits (a damaged version committed, logged, extracted, loaded,
and scanned by `ProjectMerge`); a PNG and a JPEG for `stbi_info_from_memory`
and the underlay's decode. A tree's own file damage runs on every file that
is no collection's item and on one item of each kind per directory; the
single-file families damage every item's content.

A single-file input must be laid out as the writer saves it (`dump(2)`),
so one dropped line breaks the JSON or takes a key. A golden written by
hand with a whole feature, occurrence or view on one line loses it to
`drop_line` and stays valid: a smaller document, which no reader can tell
from damage. The sweep refuses such an input before its cases, naming the
line and the list.

**The rules** for every case:

- crash: the process dies, or ASan / UBSan reports. Before each case its id
  goes to stderr and to `build/reader-fuzz-last-case.<family>` (one file per
  family: ctest runs them side by side), so a crash or a hang names it;
- refused without a name: the message must hold the damaged file's path
  relative to what was read (or, for a file a directory operator removed or
  added, its directory and id) and something beyond it. Damage to derived
  files only must not refuse the document at all;
- silently missing content: a loaded case is saved, and every value of the
  input that is not in the save — past what the unmutated input's own round
  trip loses, counted by shape so a re-keyed item still matches — must be
  covered by a drop. A value the writer leaves out as its default is not
  lost: changed, it changes the save (or is refused), which is how the
  harness tells it from a value the reader ignores. The saved copy must load
  and save again to the same bytes (geometry aside: a rebuilt body and one
  read back write different B-Rep bytes). A sketch's projected entities
  (an external reference's `gen_ids`) are derived, like bodies: every
  regeneration projects them again, so damage to the sketch the face came
  from changes them as an edit would, and they are not counted. A project
  document renamed in `project.json` is saved under the folder its new name
  gives it, and its content is compared there. Item
  counts (features,
  occurrences, views, setups, …) must be the original's unless a lossy drop
  was reported; bodies only where the damage cannot change the model;
- budget: 2 s of CPU time a case (60 s under `ENABLE_SANITIZERS`: twice
  what the settings file's grown array costs under ASan on the slowest core,
  28.8 s pinned there against 7.6 s on a P-core), or four
  times the unmutated input's read when that is longer (a part that rebuilds
  its blob takes its rebuild's time), plus half that for every megabyte the
  damage wrote (a grown array is 8 MB of honest parsing; a quadratic reader
  takes minutes on it). CPU time, not wall: a read on a machine at load 60
  waits for a core (2.42 s of wall time against 2 s, three times in a
  night), and a reader that hangs spinning or goes quadratic spends CPU
  either way. It is the PROCESS's CPU, because a regeneration can run
  `parallel::For` workers, plus the children it waited for (the vault's git
  processes). A wall-time backstop of fifteen times the budget catches a
  reader that waits instead -- on I/O or a lock -- and the failure names
  which clock tripped, with both times. A reader that never returns is
  stopped by ctest's `TIMEOUT` (1200 s), and the last-case file names it.

The non-document families have rules of their own: settings never throw
and a file that does not parse leaves a note naming it; a profile store
loads every file or names it as unreadable; collecting crash reports never
throws and copies nothing from outside the state dir; the registry never
reports an instance with pid or port 0; a recovery refuses naming the
sidecar; an image decodes to the size its header states, or not at all;
a mesh (`meshes`, an STL binary and ASCII, an OBJ, a PLY in each
encoding and a GLB) is refused naming
the file, or reads into a mesh whose every corner is a vertex, which
segments with every triangle in a region, and which a mesh body slices,
caps and weighs without walking off it.

**Registration.** One `TEST_CASE` per family, so ctest runs them in
parallel. `[reader_fuzz]` is the fixed sample: every operator at least once
per family, about 1/50 of the rest, over a sixth of the corpus (each input
costs a load and a save before its first case) plus the inputs with side
files; it is in `tools/test-fast.sh` and is what `tools/ci-local.sh --asan`
runs. Every case of the whole corpus is `[.reader_fuzz_all][asan_slow]`,
hidden from discovery and registered by `tests/CMakeLists.txt` under a ctest
configuration of its own, as the big generators are:
`tools/ctest -C reader_fuzz -L reader_fuzz_all` runs it, and
`tools/merge-branch.sh` does when a merge touches the readers, the goldens or
the mutators, and on `--release`. In the headless suite it re-proved a fixed
seed over a fixed corpus on every run, a third of the suite's time; the
sample stays in it. The ctest names are `reader_fuzz_all_<family>`, read
from the `READER_FUZZ_*` lines of `tests/test_reader_fuzz.cpp` at configure
time (under ASan one family alone ran past ctest's 20 minutes); the part
files and the part directories run as four shards each (`… 1/4` to `4/4`,
split by a hash of the input's name). Two exceptions keep
it to minutes: a heavy golden -- a modeled thread, a worm, a swept volume,
whose damaged cases mostly rebuild it -- runs every operator once and an
eighth of the rest, and the git vault runs a handful of operators, each
case costing six git processes. The heavy goldens are a list, by name
without their version (`HeavyGoldens`, `tests/mutate/ReaderFuzz.cpp`),
not a clock: a read timed once a run fell on either side of a quarter
second on this hybrid machine, and one seed ran 13 603 cases on a quiet
machine and 13 238 under load. Now a seed and its options name one case
set on any machine, and the sweep's cost is set by that list and the case
counts. An input not on it whose read takes a second of CPU or more is
named in a note, and the sweep runs all of its cases; an external corpus
(`LOBOLE_READER_CORPUS`, below) has no heavy inputs. Each prints its
count and time.
`Reader fuzz: the harness catches what it claims to` plants a reader that
drops an unknown key, one that refuses without naming the file, one that
spins past its CPU budget and one that sleeps past a (shortened) wall
backstop, and each must fail its rule; a part with its feature on one line
must be refused as an input, and the golden it was taken from must not. `reader_fuzz_budget_under_load`
pins a reader spending half its budget in CPU to one core beside four
contending `tools/with-cpu-load.sh` burners: its read takes about five times
that in wall time, past the budget, and must pass.

**By hand.** `tools/reader-fuzz.py run --seed S [--family F] [--only TEXT]`
reruns the full sweep with another base seed (ctest's is fixed: a seed that
moved would make the suite's result depend on the day) and prints the
failures; `LOBOLE_READER_FUZZ_OPS=a,b` narrows a run to operators. Run it
under `systemd-run --user --scope -p MemoryMax=8G`: nothing but ctest's
`TIMEOUT` stops a case, and before `kMaxPartFeatures` one reached 23 GB.
Every family takes about 25 minutes a seed. Seeds 1 to 3 over every family
run clean; what they found is the refusals above and the cases in
`tests/reader_cases/`, by kind: a number past an integer's range (2^64,
2^53 + 1, -0) read into an id; a key the writer writes only beside
another; a list longer than the app ever writes; a feature built on a
sketch that failed, which spun a boolean for minutes. The fixed seed's
every-case run found three more: a list item a study names by its name
or its occurrence, a held direction or a refined face, listed twice (a
grown array, which the save did not keep, or kept as that many), and an
Opening feature's cut or outline (each of 49 000 copies was a boolean of
17 ms, so the open took a quarter of an hour); a feature whose id was lost, given the document's
next, which a later feature in the file held; and a pad on a spline whose
pole the damage threw aside, rounded past where its edge bends (the [bend
bound](../modeling/README.md#bounds-that-refuse)). It also found the
harness's own: a simulation's stored mesh is derived, and the walk over a
mesh wrapped 10 000 arrays deep that loaded (as a derived file's damage
should) ran off its stack. On Ubuntu 24.04 the sweep also found OpenCASCADE's own: its B-Rep readers take each section
keyword with an unbounded `IS >> char[255]` when OCC is built as C++17, so a
derived part's snapshot with a run of bytes dropped overran the stack
("stack smashing detected" in `BinTools_ShapeSet::ReadGeometry`). Every
B-Rep read from bytes that may be damaged -- a derived snapshot, the
geometry cache, a `.brep` import -- goes through `cad/BoundedRead.h`, a
stream that caps each word a formatted read takes.
`tools/reader-fuzz.py case <id>` writes one case — the damaged file or tree,
as bytes, not the id — to `tests/reader_cases/<name>/input/` with an
`expect.json` (`refused` and the substrings its message holds, `loads` with
its counts and drops, or `passes` for a family outside documents), which
`tests/test_reader_cases.cpp` loads; every bug the sweep found is one of
these, and each failed before its fix. `LOBOLE_READER_CORPUS=<dir>` runs the
hidden `[.reader_corpus]` case over generator output under `scratch/`
(untracked, so it never decides whether the suite passes).

## Tests

| where | covers |
|---|---|
| `tests/test_golden.cpp` `[golden]` | the corpus loads, regenerates and round-trips; newest golden and this history reach `kVersion` |
| `format_version_gate` (`tools/format-version.py check`) | `kVersion` is `kVersionLanded` + `kVersionPending`; the pending rows, golden names and `vNEXT` placeholders agree with it |
| `tests/test_serialization.cpp` `[io]` | round trips, directory form; duplicate id files, duplicate index ids and conflict markers refused; unknown feature, entity and mate types refused by name |
| `tests/test_baked_geometry.cpp` `[baked]` | a baked open executes nothing; a recipe edited behind the app's back and a broken blob rebuild; a failed model is not baked; datums, warnings and bends survive a baked open; `commit_geometry` off |
| `tests/test_autosaver.cpp` `[autosave]` | sidecar paths, fires only when dirty + changed + due, a replaced document at the same version still autosaves; `Clear("")` takes this instance's unsaved slot and no other's; orphaned slots pruned beyond the count, never a live one; each slot's kind recorded, only a windowed instance's (or an unrecorded one) offered, the record going with its slot |
| `tests/autosave_instances_smoke.py` | two instances on one state dir: each autosaves its own unsaved slot, and one's save leaves the other's alone |
| `tests/test_save_stamp.cpp` `[savestamp]` | each kind of saved edit that regenerates nothing (tolerance, units, tube, print process, configuration, study, asset; assembly units and undo; drawing undo; a job's GUI and RPC edits and undo) reads dirty and clean after a save; a study run is not an edit; autosave writes them |
| `tests/test_save_stamp.cpp` `[autosave]` | a solve that re-derives an unseated rider and puts it back on its saved bits is not an edit; a document (one or one of several) whose stamp moved with its content as saved gets no autosave, loses the one it had and reads saved; a save under another name clears the old project's autosave |
| `tests/autosave_headless_smoke.py` | a `--headless` instance writes no autosave on the person's interval, and does with `--autosave` |
| `tests/test_conventions.cpp` | every `Document` mutator regenerates or marks the edit; no new mutable accessor |
| `tests/unsaved_edits_smoke.py` | the same edits over the RPC read `ping.dirty` until saved; reading the model does not |
| `tests/test_projectstamp.cpp` `[stamp]` | stability, external edits, `.git/` and `geometry/` ignored at every depth, invalid never matching |
| `tests/test_command_modify.cpp` | a modified feature keeps its id; no id-0 item is written |
| `tests/headless_smoke.py` | autosave across a SIGKILL, the disk guard end to end with `force` and Save As |
| `tests/test_reader_fuzz.cpp` `[reader_fuzz]` | the mutation library's own test, the harness's planted readers, and the sweep ([reader fuzzing](#reader-fuzzing)) |
| `tests/test_reader_cases.cpp` | every regression in `tests/reader_cases/` reads as its `expect.json` says; a part past `kMaxPartFeatures` is refused before it is built, in seconds and under 100 MB, in either form |
| `tests/feature_limit_smoke.py` | `add_feature` (and a batch), `import_sketch` and `import_step` past `kMaxPartFeatures` are refused naming the limit, changing nothing; a part at the limit saves and opens |
| GUI `document/accept_refused_past_the_feature_limit` | the tool window's Accept is disabled past the limit, and the keyboard's accept does nothing |
| `tests/lossy_open_smoke.py` | `open_project` reports an unlisted feature file in `dropped`; `save_project` over it is refused until `overwrite_lossy`, and a save elsewhere is not |
| GUI `disk/a_lossy_open_asks_before_saving_over` | Save raises the choice; Cancel keeps the file, Overwrite anyway saves over it (Save a copy… is not clicked: it opens the system dialog) |
| GUI `autosave/recovers_every_document` | a multi-document project autosaves each dirty document and recovers all of them |
| GUI `autosave/recovering_one_document_is_alone` | a one-document autosave recovered over an open project of several replaces all of it |
| GUI `unsaved/*` | [the prompt](#the-unsaved-changes-prompt): close, New and Open Recent each answered Save, Discard and Cancel, with the autosave gone or kept; never saved with the dialog cancelled and with a save that fails; a save the disk guard blocks; Discard then reopening the same project, and then an open that fails; Escape with a preview behind it; the History panel's Reload; a failed Save, Ctrl+S and Save As each saying why; nothing asked of a clean or a reloaded project |
| `tests/unsaved_work_smoke.py` | a visible window asks before File > New, a SIGTERM with the prompt up ends it at once and the next start offers the work; a hidden window does not ask |
| GUI `disk/*` | the moved-project modal and the History banner (the menu-bar notice itself is not asserted: a disabled main-menu `MenuItem` does not resolve through the test engine; the flag behind it is); `disk/the_poll_does_not_hold_the_frame` holds the walk 500 ms (`LOBOLE_TEST_STAMP_MS`) and asserts frames are drawn while it is held, then that an outside write still raises the banner |
| `tests/test_disk_poller.cpp` `[disk]` | a held poll answer is applied while it still describes the project, and discarded after another project opened, after a save, or (its log part) after the panel refreshed; a held conflicts scan lands, and is discarded after an invalidation, a synchronous scan or another project |
| GUI `disk/a_save_does_not_hold_the_frame_for_the_scan` | with the conflicts scan held 500 ms (`LOBOLE_TEST_SCAN_MS`), frames are drawn while the scan a save owes is running, and its answer lands |
| `tests/test_gitvault.cpp` `HeadHash` | the file read agrees with `git rev-parse HEAD` on a loose ref, a packed ref, a detached HEAD and an unborn branch |

## Not done

- A real file watcher (inotify and friends): focus plus a slow timer plus the
  save-time guard covers the workflow.
- Baking a regeneration history (per-feature snapshots), so the first edit
  after opening is fast too.
- Git LFS for the baked blobs; `commit_geometry: false` is the size opt-out.
