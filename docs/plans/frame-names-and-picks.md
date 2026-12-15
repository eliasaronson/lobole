# Frame references by name, and viewport picks in the Frame editor

## The problem

1. An offset Frame's `parent_id` takes only a number over the RPC, where a
   datum point's `{frame}`, a HolePattern's `anchor.frame`, a mate's and a
   route's `frame` already take the name the user sees (and `{instance,
   name}` for a Frame a Template instance publishes). A script that built
   `Base` by name has to read its id back first.
2. The Frame editor takes no viewport pick. Its Parent and point rows are
   combos; its Explicit origin and axes are numbers. Clicking a face, an
   edge or a Frame's triad while it is open only changes the selection.

## The shape of the fix

**Names.** `ResolveDatumPointFrames` (RemoteModeling.cpp), which already
turns a point's `{frame: <name>}` into the id before the reader sees it,
grows into `ResolveFrameNames`: the same lookup (`datumframe::Find`,
published Frames included) for every key that names a Frame or a datum by
id:

| feature | key | accepts |
|---|---|---|
| Frame (offset) | `parent_id` | a Frame |
| Sketch | `plane_ref` | a Frame or a DatumPlane |
| CamProfile | `frame` | a Frame |
| DatumPlane | `parent_id` | a DatumPlane |
| Pattern (mirror) | `parent_id` | a DatumPlane |
| Split | `datum_id` | a DatumPlane |
| ReplaceFace | `target.datum_id` | a DatumPlane |

A string (or `{instance, name}` where a Frame is wanted) is resolved to the
stable id in the request, so the document stores the id and a rename
cannot break the reference. A name nothing has, two anchors share, or that
names the wrong kind is refused listing what IS accepted. A number is left
to the feature as today. The `feature_types` rows say `int|string`.
The mass item's `at.frame` (RemoteAssembly.cpp) loops by hand and keeps the
last of two same-named Frames; it goes through `datumframe::Find` too.

**Picks.** New `PickSlot`s, through `SlotSpecsFor` / `ApplySlotItem` /
`SlotFilled` and drawn with `PickSlotRow`, so arming, seeding from the
preselection, the tree's rows and auto-advance are the shared mechanism
(docs/ui/tool-sessions.md#pick-slots):

- Explicit: **Origin** (face, edge or Frame) and **Z axis** (face, edge or
  Frame). The origin takes the element's point (a planar face's centroid,
  a round face's or circular edge's centre on its axis, the end of a
  straight edge nearest the click -- a vertex --, a Frame's origin); the
  axis its direction (normal, axis, edge direction, a Frame's Z). Explicit
  is numbers, so the pick writes numbers and clears the expressions.
- From element: **Elements** (face/edge, multi), the list the kind builds on.
- Offset: **Parent** (a Frame: its triad or its tree row).
- Through: **Origin** and **Toward**; a Frame pick puts the point on it,
  a face or edge pick writes the point's coordinates.

A new Frame opens with Origin armed, so the first click places it.

## Files

`src/remote/RemoteModeling.cpp`, `src/remote/RemoteAssembly.cpp`,
`src/core/io/SerializeFeatures.cpp` (rows), `src/ui/FeatureEditor.{h,cpp}`,
`src/ui/CreateActions.cpp`, `python/lobole/rpc.py` (regenerated),
`docs/modeling/README.md`.

## Verified by

- `tests/frame_smoke.py`: `parent_id: "Base"` stores Base's id and follows
  a rename; an unknown and an ambiguous name refused naming the Frames; the
  same for a sketch's `plane_ref` and a mirror's `parent_id`.
- GUI `frames/a_click_fills_the_frame_editor`: a new Frame, a click on a
  box's top face fills Origin (the face centroid), a click on its side face
  fills Z axis; an offset Frame's Parent filled by a click on the first
  Frame's triad; the resulting Frames' matrices checked.
