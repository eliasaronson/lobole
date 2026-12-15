# Undo for project-level edits

## The problem

Some edits change saved state with no undo step, so Ctrl+Z and the `undo`
RPC cannot take them back, and `batch` refuses them because its rollback
unwinds undo histories and these leave nothing to unwind
(docs/scripting/rpc.md#batch):

| edit | where it lives | how it is made today |
|---|---|---|
| units (`set_units`, the Variables panel's Units combos) | the part `Document`, or the `AssemblyDocument` | `SetUnits` outside a command |
| tube rules (`set_tube_rules`) | the part `Document` | `SetTube` outside a command |
| the rollback bar (`set_rollback`, the feature tree's drag and its Rollback to here / Roll to end) | the part `Document` | `SetRollback` outside a command |
| hand names (`set_hand_names`) | the named part's `Document` | `SetHandNames` outside a command |
| tab renames (`rename_part`, the tab menu's Rename) | `PartSlot::name`, project.json | `ui::RenameDocument`, `projectMetaDirty` |
| folders (`create_folder`, `move_to_folder`, `rename_folder`, `dissolve_folder`, the tab bar's drag, Move to folder, New folder, Rename, Dissolve) | `PartSlot::folder`, `AppState::tabFolders`, project.json | `ui::CreateFolder` and siblings, `projectMetaDirty` |

The section cuts, a motion pose, the requirement verbs and the git remotes
stay as they are: they are view state, a solve's output, or project data
with verbs of their own, not settings, tabs or names.

## The fix

Every edit goes onto a history that already exists, so global undo, the
`undo` RPC and a batch's `EditMarks`/`RollBackEdits` take it back without a
new stack:

- **Part settings are commands** on the part's `CommandStack`
  (`src/core/Command.h`): `SetUnitsCommand`, `SetTubeRulesCommand`,
  `SetRollbackCommand`, `SetHandNamesCommand`, each holding the value before
  and after, like `SetSheetMetalRulesCommand`. One that changes nothing
  executes false and is not pushed. `SetRollbackCommand` shifts its marker
  indices with `ShiftFeatureIndices` as the feature commands do.
  `set_hand_names` executes on the named part's stack (`CommandsOf`), which
  `EditMarks::stashedStacks` already rolls back.
- **Assembly units** take a snapshot (`SnapshotAssembly`) before
  `SetUnits`, the assembly's ordinary undo; `ui::SetAssemblyUnits` does both.
- **Tab names and folders are project-history entries.**
  `ProjectVarSnapshot` gains an optional `TabLayout` (the folder registry and
  each tab's id, name and folder). An entry carrying one is a tab edit:
  applying it restores the names and folders by tab id and nothing else (no
  `SyncProjectScope`), and sets `projectMetaDirty`. `ui::TabLayoutUndo`, a
  guard, captures the layout when made and pushes one entry when it goes out
  of scope if the layout changed: a refused rename or an idempotent
  `create_folder` pushes none, and `move_to_folder` of twenty tabs pushes
  one. The RPC handlers and the tab bar's GUI sites hold one; internal
  callers (a standard part filed into its folder) do not, since the tab they
  create is not undoable either. A restored name that another tab has taken
  since is kept as it is, and a folder a tab still uses stays registered.
- **Dirty state** follows the rule the documents already keep
  (docs/versioning/README.md#unsaved-changes): an undo or redo is an edit and
  reads dirty. A refused call or a rolled-back batch restores the saved flag:
  `EditMarks` records `projectMetaDirty` and `RollBackEdits` puts it back
  when the project history was unwound to its mark.
- **The batch takes them.** Their rows lose `NotInBatch`.
  `batch_rollback_gate` learns that a branch or function holding a
  `TabLayoutUndo` records the tab names and folders it writes, and that
  `SetAssemblyUnits` snapshots first; `SetUnits`/`SetTube`/`SetRollback`
  outside a command stay sinks.

## Files

- `src/core/Command.{h,cpp}`: the four commands.
- `src/ui/AppState.h`: `TabLayout`, `ProjectVarSnapshot::layout`.
- `src/ui/DocumentSlots.{h,cpp}` (or `VariableActions`): `TabLayoutUndo`,
  capture/apply; `ApplyProjectVarSnapshot`/`InvertProjectSnapshot` handle a
  layout entry; `SetAssemblyUnits`.
- `src/remote/RemoteProject.cpp`, `RemoteDispatch.cpp`, `RemoteTube.cpp`,
  `RemoteModeling.cpp`, `RemoteAssembly.cpp`: handlers through the commands
  and the guard; rows lose `NotInBatch`; describe text trimmed where it said
  "not undoable".
- `RemoteServerInternal.h` / `RemoteDispatch.cpp`: `EditMarks` keeps
  `projectMetaDirty`.
- `src/ui/UI.cpp`, `FeatureTreePanel.cpp`, `VariablesPanel.cpp`: the GUI
  sites through the same commands and guard.
- `tests/batch_rollback_gate.py`, `tests/batch_smoke.py`.

## Verification

- C++ (`tests/test_project_undo.cpp`, `[undo]`): for each verb, edit, undo,
  redo, comparing the state each time with the state before and after; the
  dirty flags read dirty after each step; a refused or no-op edit pushes
  nothing; `MarkEdits`/`RollBackEdits` around a units change, a rename and a
  folder move restores all three and the saved flag.
- `batch_smoke`: a batch of `set_units`, `rename_part`, `move_to_folder` and
  `set_rollback` that fails on its last call rolls back to the world before
  it; one that succeeds is one undo step for the part's settings and undoes
  the tab edits; the never-in-a-batch list loses these verbs.
- GUI (`project/undo_units_and_rename`): change the length unit in the
  Variables panel and rename a tab from its menu, Ctrl+Z twice, both back;
  Ctrl+Y twice, both again.
- `batch_rollback_gate`, `refused_calls_smoke`, the headless suite, the GUI
  suite and the `pygui` label.
