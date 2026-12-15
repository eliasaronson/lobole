# Attach one occurrence to another in the GUI

## Problem

`attach_occurrence` and `ui::AttachOccurrence` (src/ui/FlexibleActions.h)
attach a rider to a parent where it stands, optionally seated on two faces
of the parent or on the hole under it
([attached, and mated](../parts/README.md#attached-and-mated)). The GUI has
only **Detach** in the occurrence context menu: a person cannot attach
anything, and the Model panel says a row is "attached" without saying to
what.

## Shape of the fix

**The command.** `assembly.attach` ("Attach to a part"), in the command table
(`src/core/io/Keymap.cpp`, unbound by default: a few times an assembly), on
the assembly toolbar as `###tb_asm_attach` beside Cut, and **Attach to…**
(`###occ_attach`) in the occurrence context menu (the Model panel's rows and
the viewport's right click). The occurrence editor shows what a placement
rides on, with Detach, or an Attach to… button when it rides on nothing.

**The session** (`src/ui/AttachTool.{h,cpp}`, `AttachSession` behind a
pointer in `AppState`, sentinel `kAttachToolSlot` with one row in
`kToolSessions`):

- The **rider** comes from the menu's row, else the selection (the first
  selected occurrence); with nothing selected the session asks for it first.
  With two occurrences selected the second is the parent, so select-first
  needs no click at all.
- The **seat** is a choice in the tool window: *Where it stands* (offset in
  the parent's frame), *On two faces* (the flat face it bears on and the
  round face that centres it), *On the hole under it* (`findHole`, as a
  placed fastener is seated).
- **Picks**: in *Where it stands* and *On the hole*, one click on the parent
  — an `Occurrence` pick, so the whole candidate lights on hover — in the
  viewport, or on its row in the Model panel (an armed attach session takes
  the row click). In *On two faces*, two face clicks on the parent, in either
  order: the face's own geometry says which is the flat one and which the
  round one (`Measure::Describe`); the first names the parent. A click on the
  rider, or a face that is neither flat nor round, is a miss shown under the
  picks, still armed.
- **Refusals**: every time the inputs change the window asks
  `ui::AttachRefusal` — the checks `AttachOccurrence` makes, on a copy,
  without committing (AttachOccurrence is split so both share one code
  path). A fixed rider, a parent that rides, a ridden rider, a route's or
  spring's part, a seat that does not resolve: the reason, in
  AttachOccurrence's own words, in the window, and **Attach** disabled.
  Missing picks say what to pick.
- **Attach** (`###attach_apply`, or Enter) calls `AttachOccurrence`: one
  undo step, nothing moves. The session closes and the rider stays
  selected. **Esc** (or Cancel, `###attach_cancel`) closes it with nothing
  changed; a tab switch ends it.

**Showing it.** A rider's row in the Model panel reads `on <parent>` (or
`hole lost`), its tooltip naming the parent and whether it is seated.

## Files

- new `src/ui/AttachTool.{h,cpp}`; `CMakeLists.txt` source list.
- `src/ui/AppState.h` (the session pointer), `src/ui/FeatureEditor.{h,cpp}`
  (PickSlot `AttachRider`, `AttachParent`, `AttachSeatFace`,
  `AttachSeatAxis`; the sentinel and its `kToolSessions` row).
- `src/ui/FlexibleActions.{h,cpp}`: `AttachRefusal`, sharing the plan with
  `AttachOccurrence`.
- `src/ui/Commands.cpp`, `src/core/io/Keymap.cpp`, `src/ui/Icons.cpp`,
  `src/ui/Toolbar.cpp`, `tests/test_keymap.cpp` (unbound list).
- `src/ui/OccurrencePanel.cpp`: the menu item, the row click while armed,
  the tail and tooltip, the editor's line.
- `src/ui/PreviewFeature.cpp` (`DrawToolWindow`), `src/ui/ViewportInput.cpp`
  (Esc closes the session).

## Verification

- GUI suite, `assembly/attach_*`: a plate with two bores and two pins.
  Menu + viewport click, *Where it stands*: parent and offset as expected,
  nothing moved, one Ctrl+Z undoes. Toolbar with the rider preselected,
  *On the hole*, parent picked on its tree row: seated in the bore, offset
  zero. *On two faces* by two viewport clicks: seated with the offset in the
  seat's frame. Refused cases — a fixed rider, a chain, two faces that are no
  seat — show the reason with Attach disabled and change nothing. Esc
  cancels.
- `defaults/attach`: the toolbar command with nothing selected opens asking
  for the rider, Attach disabled, nothing changed.
- `tests/test_keymap.cpp`, `test_conventions` (icon, sentinel row).
- A screenshot of the session from a GUI test capture, looked at.
