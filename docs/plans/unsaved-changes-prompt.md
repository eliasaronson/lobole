# Ask before unsaved work is dropped

## Problem

Closing the window, File > New and opening another project replace or end
the document without a word. With unsaved edits the autosave sidecar is then
the only copy, and only if one had been written. The same holds for every
other button that puts another document in place of the open one.

## Shape

One function, one modal (`src/ui/UnsavedPrompt.{h,cpp}`):

- `AfterUnsaved(state, request)` runs the request's action at once when
  `ui::ProjectDirty` is false or this instance does not ask; otherwise it
  holds the action and the modal comes up: the project's name, how many
  documents have unsaved changes, and Save / Discard / Cancel (Esc).
- **Save** runs the save File > Save runs. A never-saved project asks where;
  cancelling that drops the held action. A project changed on disk, or one
  whose open lost content, gets its existing question, and the held action
  waits for the answer. A save that fails leaves the prompt up with the
  reason.
- **Discard** deletes the project's autosaves (or this instance's unsaved
  slot), and again when the replacement lands, since an open runs off the
  frame and autosave may fire in between. An open that fails or is cancelled
  leaves the old project open, so autosave is told to write it again.
- **Cancel** drops the action and touches nothing.

`AppState::unsaved.asks` is off by default and set by `main()` only for the
person's visible window: `--headless`, `--hidden` and `--gui-tests` runs never
hold anything, and neither does an RPC, which calls the open directly. A
signal does not reach the prompt: in the windowed app it ends the process.

GUI paths that go through it: the window's close button, File > Exit,
File > New, Open Project / Open Recent / Open File, recovering unsaved work
(Open Recent, the stop offer, the crash notice), Reload in the History panel,
the merge half of Pull, finishing or abandoning a merge, and safe mode's two
restart buttons. Restore, checkout and merge in the History panel already
refuse while there are unsaved changes.

A reload (from disk, a branch switch, a merge) opens the project without
stamping it saved, so it reads as dirty straight after and would prompt: those
go through one `ReopenProject`, which stamps it.

## Files

`ui/UnsavedPrompt.{h,cpp}` (new), `ui/AppState.h`, `ui/FileDialogs.{h,cpp}`
(saves report how they ended), `ui/OpenJob.cpp`, `ui/ProjectActions.{h,cpp}`,
`ui/Commands.cpp`, `ui/MainMenuBar.cpp`, `ui/DockLayout.cpp`,
`ui/HistoryPanel.cpp`, `ui/ConflictsPanel.cpp`, `ui/SyncJob.cpp`,
`core/io/Autosaver.h`, `app/main.cpp` (the close callback).

## Verification

GUI tests in `GuiTestsProject.cpp`: close, New and Open each with Save,
Discard and Cancel; never saved with Save As cancelled; a failed save; no
prompt when clean; sidecars gone after Discard and kept after Cancel; a
reload reads clean. `tests/unsaved_work_smoke.py`: SIGTERM with the prompt up
exits at once and leaves the autosave. A screenshot of the modal.
