# Frictions from the FS car: what is left

The Formula Student car (a 2009-placement assembly) found frictions in the
app; most have landed and are described in the area docs. Two are not
built.

## Weld notes on a placed sub-assembly's joints

A weld note names its `joint` by id in the view's own assembly
(docs/drawings/README.md#weld-notes). A joint of a placed sub-assembly
lives in that sub-assembly's document, whose ids are its own, so a note on
it needs the placement too.

- `DrawingNote` gains `joint_path`: the occurrence ids from the view's
  assembly down to the sub-assembly holding the joint (a format change).
  `DrawingView::hiddenWelds` is keyed the same way, `{path, joint}`.
- `ui::LayoutDrawingWeldNotes` walks the joints of every placed
  sub-assembly as well as the top's, each connector's path prefixed with
  the placement's, so `attach::LeafOf` finds its leaves in the top's
  flatten and `attach::WeldToes` reads them where they are placed.
- The note resolves its joint through `assembly::ResolvePath` on the id
  chain, then the sub-assembly's `FindJointById`; a placement removed or
  re-placed leaves it unresolved, saying which.
- `set_weld_note` and `list_drawing_notes` take and give `joint_path`.

Verified in `tests/weld_notes_smoke.py`: the welded frame placed twice in
a top assembly, a view of the top places one note per weld per placement,
each leader on its own placement's toe.

## The first frame after opening a big assembly

The first projection tessellates every part body in parallel
(`PrewarmTessellations`) but on the frame: windowed, the first frame of
the FS car holds the main thread 1.8 s (docs/assemblies/README.md
#opening-a-big-assembly). The fix is the open's tessellation as a job:
the prewarm started when the open lands, the frame drawing what is ready
(each body's mesh appears when its group finishes) and the upload of each
finished group on the frame, so no frame waits on the mesher. Measure it
first with `tools/profile.sh --app` on the car, windowed under Xvfb, to
confirm the prewarm (and not the upload or the outline adjacency) is the
1.8 s.
