# The user interface

Dear ImGui (docking branch) over a Vulkan viewport, immediate-mode: the whole
interface is rebuilt every frame from `AppState` on the main thread. This page
is the map; the topic pages hold the detail.

| page | what it covers |
|---|---|
| [selection.md](selection.md) | the selection set, the pick pipeline, picking through a section, list gestures and Delete |
| [tool-sessions.md](tool-sessions.md) | the preview flow, pick slots, the tool window, defaults and refusals, the Hole tool, sketch sessions |
| [panels.md](panels.md) | the dock panels (part, assembly, CAM, simulation, drawing), floating windows, shared row/header widgets |
| [keybindings.md](keybindings.md) | the one command table, contexts, dispatch, rebinding |
| [numeric-input.md](numeric-input.md) | expression entry in every numeric field, completion, units on screen |
| [viewport-handles.md](viewport-handles.md) | drag handles, the gizmo, snapping, mate rotate |
| [settings.md](settings.md) | user preferences: the three buckets, storage, the Preferences window |
| [long-operations.md](long-operations.md) | the background job registry: CAM passes, FEM, import, opening a project, motion |
| [terminal.md](terminal.md) | the embedded terminal panel |
| [testing.md](testing.md) | the GUI test suite, isolation, addressing widgets, coverage |

## Layout

From top to bottom: the menu bar; the **toolbar row** (`##ToolbarRow`), which
shows the toolbar of the active context — part, sketch, assembly, drawing,
CAM job, simulation — and wraps onto a second row rather than hiding buttons;
the dockspace; and the **document tab bar** at the bottom.

- **Document tabs** — one per part, assembly, drawing or CAM job in the
  project, with a glyph per kind and stable ids. The strip scrolls
  horizontally with a visible scrollbar when it overflows, and its `+`
  (the add menu) sits outside the scrolling strip, so it is always reachable.
  Tabs can be grouped into folders (flyouts). Right-clicking a tab (on the
  bar or in a flyout) renames, files, duplicates or deletes it, the same for
  every kind; Rename goes through `ui::RenameDocument`, as `rename_part`
  does, so a taken name is refused in the popup rather than accepted. A
  rename and every folder edit is an undo step
  ([below](#undo-of-tabs-and-folders)).
  Switching tabs stashes the active document and cancels a pending preview.
- **The left dock node** holds the panels as tabs: Model, Variables,
  Configurations, History, Conflicts, Requirements (while the project states
  any), and the CAM panel on a job tab
  (`src/ui/PanelTitles.h`). Panel tabs are **icons**; the name is in the
  tooltip and each panel draws its own heading, because at the default split
  the words were truncated to `Mo…`. The `###id` part of each title is what
  refs, `focus_panel` and dock lookups address, so the label is free to
  change.
- **The viewport** is the central node. There is no right-hand Properties
  panel: editing happens in the floating tool window, anchored top-right of
  the viewport ([tool-sessions.md](tool-sessions.md#the-tool-window)).
- **The terminal**, when enabled, docks in a right-hand node
  ([terminal.md](terminal.md)).

`DockLayout.cpp` builds the default layout. Once per launch, after the panel
windows exist, **dock-home enforcement** re-docks any panel a stale
`imgui.ini` left floating (a floating Model panel triggers a full rebuild):
`DockBuilder` entries only apply on a rebuild, so a panel added after a
user's ini was saved would otherwise float forever. The dockspace id is
versioned (`MainDockSpaceV2`), so an ini from an older layout rebuilds once
rather than resurrecting dead nodes. View > Reset Layout rebuilds on demand.
The **Model** tab is pinned leftmost in its node (`BeginModelPanel`, which
every view that draws the panel opens it through, gives it
`ImGuiTabItemFlags_Leading`), whatever order a saved layout kept, and the
same launch pass brings it to the front: a session starts from the feature
tree, not from whichever panel was in front when the last one closed
(`app/the_model_tab_is_leftmost`). A simulation's studies and an
assembly's or drawing's lists are drawn in the Model panel, so they share
it. A CAM job's tree is a panel of its own, standing where the Model panel
does on a job tab, so it is pinned the same way (`BeginLeadingPanel`) and
comes to the front each time a job tab is opened
(`cam/the_job_tree_is_in_front_and_leftmost`).
`style.WindowMinSize` (180 × 60) keeps a dock node from being dragged to a
sliver; ImGui applies it after any size constraint, so a window cannot ask
to be smaller.

The main window remembers its size and position in `settings.json`; a first
run takes 80 % of the monitor's work area, and a saved rect no current
monitor can show is dropped (`FitToMonitors`). `--hidden`, `--headless` and
GUI-test runs always use 1280 × 720, because layout tests assert what fits at
that size. The window title is the project name, `*` when dirty.

## Viewport

- Navigation: the arrows orbit (Ctrl pans, Alt rolls), `F` fits, `Shift+F`
  zooms to the selection, `Shift+1`..`7` are the named views (also View >
  Standard Views), and the **view cube** at the bottom right snaps to a
  clicked face, edge or corner, with a home button. View > Viewport Controls
  shows the mouse and trackpad cheat sheet, written from the bindings.
- **The mouse drags are preferences.** By default the middle and right
  buttons and Alt+left rotate (Alt+right too), Ctrl makes any of them pan, Shift zoom, and
  Alt+middle rolls; Preferences > Navigation rebinds them, offers the
  SolidWorks, Fusion, Onshape and Blender presets, and sets the three speeds
  and the wheel's direction ([mouse navigation](keybindings.md#mouse-navigation)).
- **Zoom heads for the cursor.** The wheel, and a zoom drag from where the
  button went down, zoom toward what the pointer is over,
  and that point stays on its pixel. It is the surface under the cursor
  (`FaceSelector::PickFace`, so a section cut is honoured) or, over empty
  space, where the cursor's ray meets the plane through the pivot facing the
  camera. `Camera::ZoomAbout` scales the whole rig (position and pivot) about
  that point, so it holds at any depth; at a distance limit nothing moves
  rather than the view sliding. When the point is a surface,
  `Camera::ReseatPivot` then slides the pivot along the line of sight onto
  its depth, which leaves the eye and the view as they were: scaled alone,
  the pivot kept its old proportional depth, every zoom off-centre pushed it
  further sideways, and on a car it ended up 120 m from the model with the
  distance (and so the pan rate) pinned at its limit.
  Preferences > Navigation > Zoom to cursor (off) zooms at the centre
  instead (`ZoomAnchor` in `ViewportInput.cpp`).
- **Rotate turns about what the cursor is on.** A rotate drag picks its
  centre once, where it starts (`OrbitCentreAt` in `ViewportInput.cpp`), and
  `Camera::OrbitAbout` turns the eye, the orientation and the pivot about it
  together: the point keeps its pixel and the distance is unchanged.
  Preferences > Navigation > Rotation centre (`nav_orbit_centre`) chooses
  it: `cursor` (default) is the surface under the pointer, picked as zoom
  picks it (section cuts honoured, any tab), or the centre of the visible
  model (`VisibleSceneBounds`) over empty space; `model` is always that
  centre; `screen` is the camera's own pivot, the point at the centre of the
  view. The arrow keys use the same rule at the viewport's centre. While the
  drag is held a ring marks the centre (`DrawOrbitCentreMarker`, sized from
  the font); it exists only for the drag (`AppState::orbitCentre`), so no
  capture or still shows it.
- **N and Shift+click face the point you are on.** Both look along the
  face's normal at the hit point under the cursor (`AlignToSurfacePoint`:
  the face's own normal when the hit triangle agrees, so a flat face is
  faced exactly), and that point becomes the pivot. N with a selected face
  the cursor is not over uses its centroid; on a section cap it looks
  straight at the cut.
- The right button navigates when dragged (when anything is bound to it)
  and is a click when it is not: on an
  assembly tab a right click on a part opens its menu, and on a part tab one
  on a face, an edge or a body offers
  [Ask about this](terminal.md#ask-about-this) ([selection](selection.md)).
- **A named view is an orientation, not a place.** The menu, the view cube,
  `Shift+1`..`7` and the palette all turn the camera about its own pivot
  (`StandardView` in `Commands.cpp`), so a part modelled away from the origin
  stays in front of you.
- **Fit fills the frame.** The camera's aim and standoff are solved together
  for the box's projected extent (in perspective the projected centre of a
  box is not its 3D centre), and fitting slides the view (`Camera::SetPivot`)
  rather than re-aiming.
- **Fit uses the free part of the viewport.** Things draw over the central
  dock node, and a fit into the whole of it parked the model behind them.
  The fit frames the model in `LargestFreeRect` (`ViewActions.cpp`): the
  largest rectangle that overlaps none of the obstacles, chosen from every
  pair of x and y edges the viewport and the obstacles give. The obstacles
  are the **view cube**, every **floating window** (`BeginFloatingWindow`:
  CAM generate, the playback transport, Save as template, the BOM),
  the **in-context banner** and the **controls cheat sheet**, each recording
  its rect (`RecordViewportObstacle`) as it draws into
  `viewportObstaclesNext`; `DrawUI` publishes that as `viewportObstacles` at
  the start of the next frame, so a fit taken mid-frame or from a remote call
  sees one complete, one-frame-old set. The **tool window** counts only
  while the session state says a session is open (a pending feature, a
  feature edit, measure, dimension, mate or the CAM verbs): a remote call
  opens and closes it before the UI draws, and a stale rect pushed the model
  aside for a window already gone. The prompt pills do not count — one line
  high, they already dodge the tool window (`PromptPillRect`), and avoiding
  them would give up the top strip in every sketch. All rects are in the
  main viewport's space, as `viewportPos` is.
- The free rect is solved as an **off-axis frustum**: its NDC centre and
  half-extents scale the half-angles and shear the camera's right and up
  axes, so the same exact standoff and re-centring loop as a whole-frame fit
  holds for it and no corner can leave it. Only the aim and distance change;
  the projection, picking and the overlays' anchors are the viewport's as
  before. A rect narrower or shorter than **half the viewport** is refused
  for the whole viewport — a model fitted into a sliver is worse than one a
  movable window partly covers. A fit for a picture (`forAspect`, a
  `render_still` or the CAM setup sheet) and a `render_sheet` capture get
  the whole frame: they draw no overlays. A named view with `fit` (the
  `view` RPC) orients first and fits after, because the fitted aim is off
  the model's centre whenever the free rect is. Pinned by
  `viewport/fit_lands_in_the_free_rect`,
  `viewport/fit_uses_the_band_under_a_short_window`,
  `cam/fit_keeps_the_model_clear_of_the_tool` (every corner, not the
  centre) and the `[camera]` unit tests in `test_actions.cpp`.
- The lens is 30° vertical (`Camera::kDefaultFovDegrees`). Only a script
  sets another (`set_camera {fov_deg}`,
  [the lens](../rendering/README.md#the-lens)); while one is on, View shows
  "Reset Lens (N°)", which goes back without changing how large the target
  looks, and a named view, the view cube and Reset Camera go back by
  themselves (`viewport/an_odd_lens_can_be_put_back`).
- **Reference geometry is sized by the part**: the base planes, datum quads,
  frame triads and the sketch grid derive from the document's reach
  (`ScenePlaneHalfExtent`), with the old small sizes as the empty-workspace
  floor; the grid's step follows a 1-2-5 decade so the cell count, not the
  cell size, stays fixed. What is DRAWN of the grid follows the zoom
  (`SketchGridLevels`): the cell, five cells and twenty-five are each as
  strong as their lines are far apart on screen, gone under 6 px, so a
  zoomed-out sketch is never under a grey sheet. Every line is translucent,
  a faint tint of what is behind it, which keeps it weak over a body's
  light face; View > Show Sketch Grid turns it off
  (`sketch/the_grid_thins_as_it_crowds`). Datums are drawn at 3/8 of that extent
  (`DatumHalfExtent`): an axis that far either side of its origin, a datum
  plane's quad centred where the centre of the bodies BEFORE it in the
  history falls on the plane (`DatumQuadCentre`; the plane's origin with
  none), so a plane offset clear of a part built away from the origin is
  drawn over that part, and does not move when a later feature is
  suppressed or edited;
  the labels sit at the axis's end and the quad's corner. The drawn plane
  quad and the pickable one read the same numbers. The reach rides the renderer resync rather than the frame
  loop, because a live edit bumps the document version every frame.
- The prompt pill at the top of the viewport says what the armed tool wants
  ([tool-sessions.md](tool-sessions.md)). While a sketch is edited it shows
  the sketch's DOF status — and nothing at all for an empty sketch, since
  "Fully defined" would be the arithmetic truth about nothing.
- **Viewport annotations** (sketch dimensions, constraint glyphs, the sketch
  axis compass, snap glyphs, measure readouts) draw into
  `ui::ViewportDrawList()` — the dockspace host's draw list — not ImGui's
  foreground list, so any window in front of the viewport (Preferences, a
  floating tool) covers them. The active sketch's dimensions stay on top of
  the model while it is edited, as in other CAD tools; only the sketch being
  edited is annotated.
- Measure works on part and assembly tabs; on an assembly a measured element
  carries its occurrence, so the same face on two occurrences is two
  measurables.

## Chrome

- Text that might not fit is elided with a tooltip carrying the full string
  (`TextFit.h`), never clipped silently ([panels.md](panels.md#shared-widgets)).
- Floating windows share one placement helper with a border and a drawn
  shadow ([panels.md](panels.md#floating-windows)).
- The toolbar row is a borderless child, and ImGui ignores `WindowPadding` on
  a borderless child unless `ImGuiChildFlags_AlwaysUseWindowPadding` is set;
  it is, and the padding is scaled with the UI.
- Every widget a test or a script reaches has a stable `###id`, and repeated
  widgets put their unique part in that id rather than inside an integer
  `PushID` scope, which no path can address
  ([testing.md](testing.md#making-a-widget-addressable)).
- One dark theme (`Theme.cpp`): one value ramp and one accent. Scrollbar grabs
  sit one step above the surface colour so they stay visible beside buttons.

## Display scaling

`ApplyTheme(uiScale, framebufferScale)` (`src/ui/Theme.cpp`). The UI scale
is `max(1, content scale) × ui_font_scale`. Style metrics scale by
`uiScale / framebufferScale` (ImGui's logical coordinates), and fonts are
rasterized at `uiScale` physical pixels with `io.FontGlobalScale =
1 / framebufferScale`. On X11 the framebuffer scale is 1 and this is plain
content scaling; on Wayland GLFW scales the framebuffer itself, so scaling
the metrics by the content scale as well would apply it twice. The
content-scale callback rebuilds the theme and font atlas (between frames)
only when the value differs from the one applied, because Wayland re-sends it
on every configure. On Wayland the scale arrives shortly after the window is
created (the first value is 1.0), so the theme rebuilds once at startup.

`OnWayland()` (`src/app/main.cpp`) guards the three X11 assumptions: window
positions are neither set nor read (Wayland provides none, and a failed read
would zero the saved position), and the X11 show path is skipped.

## Icons

One table, `CommandIcon(id)` in `src/ui/Icons.{h,cpp}`, maps each command id
to its glyph. Toolbar buttons take their icon from it, and the feature tree
(`FeatureIcon`), the mate list and the CAM operation list ask it for the
glyph of the command that creates the thing, so a row cannot differ from the
button that made it. Panel titles, status glyphs and playback controls are not
commands and stay where they are.

Glyphs come from two fonts merged into the text font (Roboto Medium, 16 px ×
scale): Font Awesome 6 Free Solid, and **Loböle's own CAD icon font** for
what Font Awesome cannot draw (fillet, chamfer, shell, loft, draft, section,
mate types, dimensions, arcs, CAM operations, sheet-metal tools).
`tools/icons/build_icon_font.py` defines each glyph as geometry on a 14-unit
grid and writes `deps/fonts/designer-icons.ttf` and `deps/fonts/IconsDesigner.h`
(`ICON_DS_*`, from U+E900, append-only so codepoints never move); both are
committed and byte-reproducible, and the script's `--check` compares them.
Both icon fonts load at one fixed 14 px × scale advance, so no button changes
width with its glyph; `PixelSnapH` is off for Font Awesome (on, ImGui
truncates its centring offset) and on for Loböle's grid-drawn glyphs.

Gates: `toolbar/no_duplicate_glyph` opens every toolbar and flyout and fails
if two commands show one glyph or a button fell through to the unknown-command
glyph; `test_conventions.cpp` "a toolbar glyph means one thing and a feature
has one glyph" reads the table (a shared glyph must be on an explicit
same-idea list) and fails if a toolbar or glyph table names an icon literal
for something the table covers; ctest `icon_font_gate`
(`tests/icon_font_gate.py`) checks that the committed font and header still
match the SHA-256s the header records, with the standard library only,
because ctest and CI have neither fontTools nor shapely.

## The GUI and the script API are one interface

The project's goal is that an agent uses the same interface as a person. The
RPC layer drives the same actions the GUI does, and the GUI itself is
drivable remotely, like a human would:

- `ui_items` lists the widgets (label, id, window, disabled, screen centre);
  `item_click`, `item_double_click`, `item_input`, `item_hover`,
  `item_combo` (opens and picks in one action, because a popup does not
  survive between RPCs) act on a widget by `ref` or numeric `id`;
  `popup_items` / `popup_click` reach popups and context menus;
  `menu_items` / `menu_click` the menu bar; `key_press` a chord;
  `key_chars` types into the focused text field
  ([below](#typing-from-a-script));
  `viewport_click` / `viewport_drag` take fractions of the **3D viewport**
  rect; `scroll_panel`, `focus_panel`.
- Item actions **fail** on a disabled widget ("item is disabled: <ref>")
  instead of reporting success, and failures carry the test engine's own
  reason.
- **The part bar groups its tools**: the ones reached for on most parts are
  buttons, and the rest sit in flyout groups (`insert`, `sweep`, `datum`,
  `detail`, `elements`, `scan`, `direct`, `sheet`), each showing the tool
  last used with a caret (`**/<group>/###more`) that opens the others. A
  grouped tool keeps its `###tb_*` id: `item_click` and `item_hover` on that
  id put it on its group's face first (`RevealToolbarButton`), so a script
  names the tool wherever it sits. `ui_items` lists what is drawn, which for
  a group is its face. `ToolbarGroups()` is the list the gates walk
  (`toolbar/no_duplicate_glyph`, `toolbar/every_tool_is_reachable`, which
  also holds the bar to 30 buttons).
- Every toolbar button has a `###tb_*` id (sketch buttons
  `###tb_sk_<command>`, apart from a few named by hand such as
  `###tb_sk_finish`); every panel control the tests reach has a stable
  `###id` ([testing.md](testing.md#making-a-widget-addressable)).
- A creation tool refused in the GUI is refused over RPC with the same
  reason (`Feature::WhyIncomplete`, [tool-sessions.md](tool-sessions.md)),
  and a direct edit that would not build — its Accept disabled in the GUI —
  is refused over RPC with its error
  ([modeling](../modeling/README.md#direct-edit)); a feature the bodies
  cannot take (`Feature::WhyRefusedOn`) is refused by Accept and by
  `add_feature` alike ([modeling](../modeling/README.md#refused-on-the-bodies)).
- A mutating RPC that leaves a feature broken says so in its own response.
- Export and other file-dialog commands are disabled, with the reason, where
  no system dialog exists; scripts use the export RPCs directly.

The empty-state hints and Help > Keyboard Shortcuts name only affordances
that exist.

### Typing from a script

`item_input` replaces a field's text and commits it in one call. To stop in
between, and look at what exists only while a field is focused (the
expression completion, a half-typed value), it takes a call each:
`item_click` the field (`item_double_click` a number field, which is a drag
field until then), `key_press` `Ctrl+A` to replace what it holds, `key_chars`
`{text}`, `screenshot`, then `key_press` `Tab` or an `item_click` on
`//##expr_complete/<name>##<row>` to take a completion, and `Enter` to commit
or `Escape` to revert. `key_chars` answers the field's whole `text`, and
refuses before typing anything when no text field has the focus, the field is
read-only or too short for the text, a character is one no field takes, or
the pointer is over the terminal, which would read it too.

The field stays focused until a script or the person leaves it, for as long
as that takes: an agent may think for a minute between two calls.
`ScriptedFocus` (`src/remote/ScriptedFocus.{h,cpp}`) keeps a focus a script
left from getting in the person's way. It sees the backend's events before
ImGui does, and knows whose the focus is by whose input came last:

- a **key** of theirs first reverts the script's uncommitted edit, as
  `Escape` would, and then does what it does without the script, a shortcut
  included. Their own `Escape` only reverts the edit;
- a **click** of theirs is ImGui's as ever (in the field, it becomes theirs;
  elsewhere, it commits the edit and lands), and is put where the real
  pointer is, which ImGui last saw where the script clicked;
- a field the person is in stays theirs while scripts call;
- it does not count as a blinking caret
  ([the idle throttle](../rendering/frame-pacing.md#idle-throttle)), nor as
  a widget being dragged (`AppState::anyWidgetActive`).

`tests/test_scripted_focus.cpp` is the person's side, `ui_typing_smoke` the
script's.

## How far undo goes

As far as its memory lets it. The undo and redo steps of every tab and of
the project may together hold `undo_memory_mb`
([settings](settings.md)), by default a sixteenth of the memory the app may
use: the machine's, or the lowest cgroup limit it runs under
(`fem::MemoryCeilingBytes`), so 2 GB on a 32 GB machine and 500 MB for an
instance held to 8 GB. A small project keeps every step of a long session; a
car's assembly keeps some thousands.

- **The oldest action goes first**, whichever tab it was made in
  (`ui::TrimUndoHistory`, by the action clock). A step made in two tabs at
  once -- a fastener and the holes it drilled -- goes whole. **The newest
  never goes**, whatever it holds. A tenth more than the limit asks is
  dropped, so a history at its limit is not cut at every edit, and the log
  says how many went.
- **Nothing claims what is gone**: Undo in the menu, `can_undo` and
  `get_state` read the histories themselves.
- It runs once a tick, between requests, and not while a request answered
  later holds marks into the histories (`RemoteServer::HoldsUndoMarks`): a
  rollback counts steps from the front.
- **What a step holds is estimated**, not measured: a command by the JSON of
  the features it keeps (`Command::HeldBytes`), a snapshot by its objects.
- **An assembly's steps share what an edit left alone**
  (`AssemblySnapshot`): each occurrence and mate equal to the one in the step
  before is held once between them. The rest of the document is copied; a
  route's run is shared until it solves again.

`tests/test_undo_memory.cpp`; `placement_undo_smoke` holds a running app to
a limit.

## Undo of tabs and folders

Every edit of saved state is an undo step, the project's own settings
included, each on a history that already holds its kind of edit:

- **A part's settings are commands** on its `CommandStack`
  (`src/core/Command.h`): its units (`SetUnitsCommand`, the Variables
  panel's Units and `set_units`), its tube rules (`SetTubeRulesCommand`),
  its rollback bar (`SetRollbackCommand`: the bar's drag, Rollback to here,
  Roll to end, `set_rollback`) and its hand names (`SetHandNamesCommand`,
  on the named part's own history). One that changes nothing is no step.
  An assembly's units are a snapshot on its history (`ui::SetAssemblyUnits`).
- **An import from another project is one entry on the project history**: its
  tabs, variables, tables, route types and folders go and come back together
  ([undoing an import](../assemblies/README.md#undoing-an-import)). Undo and
  redo can refuse it, and say why (`AppState::undoRefusal`).
- **A tab's name and folder are entries on the project history**, the
  cross-tab one the project variables use (`ProjectVarHistory`). An entry
  with a `TabLayout` (the folder registry, and each tab's name and folder by
  id) restores that and nothing else. `ui::TabLayoutUndo` is the guard: made
  before the edit, it pushes one entry when it goes out of scope if the
  layout moved, so a refused rename or an idempotent `create_folder` is no
  step and moving twenty tabs is one. The tab bar and the RPCs
  (`rename_part`, `create_folder`, `move_to_folder`, `rename_folder`,
  `dissolve_folder`) hold one. An action that files a tab it makes (a
  standard part into its folder) does not: making the tab is no undo step
  either. Undoing leaves a tab made since as it is, keeps a name another
  tab has taken since, and keeps registered every folder a tab still uses.

Global undo picks the newest step across the active tab's history and the
project's (`ui::GlobalUndo`, by the action clock). An undo or a redo is an
edit and reads unsaved, as a document's does
([versioning](../versioning/README.md#unsaved-changes)); a refused call or a
rolled-back `batch` puts the saved flag back as it was
([rpc.md](../scripting/rpc.md#batch)). `tests/test_project_undo.cpp`
(`[undo]`) holds each verb to edit, undo, redo; `tabs/undo_units_and_rename`
does it with Ctrl+Z.

## Defaults and refusals

A default carrying a unit is derived from what it acts on, never a literal,
and a tool that cannot act says so visibly. The `defaults/*` GUI suite holds
every creation tool to it. The rule, its examples and the gate are in
[tool-sessions.md](tool-sessions.md#defaults-and-refusals).

## Where the code is

`src/ui/` is one file per subject:

- **Frame and layout:** `UI.cpp` (`DrawUI`), `DockLayout.cpp`,
  `MainMenuBar.cpp`, `Toolbar.cpp`, `SketchToolbar.cpp`, `Theme.cpp`,
  `PanelTitles.h`, `Widgets.h`, `TextFit.h`, `PanelLayout.h`,
  `FloatingWindow.h`, `Overlays.cpp`.
- **State:** `AppState.h` — the one application state, including the
  selection, the tool sessions and `settings`.
- **Commands:** `Commands.cpp`, `CommandPalette.cpp`, `Icons.cpp`.
- **Input:** `ViewportInput.cpp` (the viewport's input chain), `SelectionPipeline.cpp`,
  `ListSelection.cpp`, `GizmoInput.cpp`, `PreviewHandles.cpp`,
  `ViewportHandle.h`, `ViewportHandleDraw.cpp`, `DragMath.h`, `RayMath.h`.
- **Sessions:** `PreviewFeature.cpp` (preview flow, tool window),
  `FeatureEditor.cpp` (feature parameters, pick slots), `CreateActions.cpp`,
  `SketchInteraction.cpp` / `SketchTools.cpp` / `SketchPick.cpp` /
  `SketchDimensions.cpp` / `SketchOps.cpp` (the sketch session),
  `MeasureActions.cpp`, `MateActions.cpp`, `FastenerTool.cpp`, `CamTool.cpp`.
- **Panels:** `FeatureTreePanel.cpp`, `OccurrencePanel.cpp`, `CamPanel.cpp`,
  `CamGenerate.cpp`, `StudyPanel.cpp`, `DrawingPanel.cpp`,
  `VariablesPanel.cpp`, `ConfigurationsPanel.cpp`, `HistoryPanel.cpp`,
  `ConflictsPanel.cpp`, `RequirementsPanel.cpp`, `DesignSweepPanel.cpp`,
  `TemplatePanel.cpp`, `SettingsWindow.cpp`,
  `TerminalPanel.cpp`.
- **Numbers:** `ExprInput.cpp`, `ExprComplete.cpp`.
- **Jobs:** `BackgroundJob(s).h`, `CamJobs.cpp`, `DrawingJob.cpp`,
  `ImportJob.cpp`, `OpenJob.cpp`, `SyncJob.cpp`, `TopoJob.h`.
- **Projection into the renderers:** `RendererSync.cpp`, `SceneOverlays.cpp`,
  `SketchOverlay.cpp`, `TessellationCache.cpp`.
- **Actions by subject:** `ProjectActions`, `DocumentSlots`, `ViewActions`,
  `DrawingActions`, `AssemblyActions`, `MotionActions`, `SimulationActions`,
  `VariableActions`, `ImportActions`, …; helpers shared between them live in
  `AppActionsInternal.h`.

Settings and the keymap's metadata are in `src/core/io/` so they can be unit
tested without a renderer. The GUI tests are in `src/app/guitests/`.

## Not built

- Depth cycling to a face hidden behind another; box or lasso selection in
  3D; a selection model on drawing sheets.
- A quick toolbar at the cursor; chord sequences; keymap presets.
- A light theme; toolbar grouping with captions.
- A separate scale for icons: toolbar icons are 14 px against 16 px text, so
  raising the font size scales both and the ratio stays; icons read as small.
- Handles on committed features, and the others listed on each topic page.
