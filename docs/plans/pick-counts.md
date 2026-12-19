# A reference that covers more or less than was picked is refused

## Problem

A feature that takes picked edges or faces stores one name per pick
(`ElementRef`, `src/core/ElementMap.h`), and a name resolves to exactly one
element or to none ([resolving a name](../modeling/toponaming.md#resolving-a-name)).
Two of the ways an upstream edit changes how many elements a pick covers are
already refused in the feature's own regen: a picked edge or face that a
later cut splits ("edge '2/cap1;U1' was split by Slot (4) into … ; pick the
one you meant", `topo::UnresolvedReason`, `src/core/ElementHistory.cpp`),
and one that is gone ("edge '4/cap1;U0' no longer exists"). Three are not:

1. **Two picked pieces that become one edge.** A Fillet on both pieces of a
   top edge a slot split (`2/cap1;U1;M4[2/g3|4/g3;M4]` and
   `…[2/g5|4/g5;M4]`); the slot moved to the edge's end, so the edge is one
   modified edge again (`2/cap1;U1;M4`). Both names take the lookup's
   "whole again" step (`LookUp`, `src/core/ElementOrigin.cpp`, `return
   whole`), the Fillet blends the one edge once ("two refs can land on one
   edge; blend it once", `src/core/features/FilletFeature.cpp`), and the
   regen is `ok` with no warning.
2. **One picked piece of two that becomes the whole edge.** The same slot
   move with only the right piece picked: the same step resolves it to the
   whole edge, and the round now runs the full 38 mm, over the half that
   was never picked, silently. The volume is the same as case 1's to the
   last digit.
3. **A face a sketch split made two.** `SplitEntity` keeps the id on the
   first piece (docs/sketching/README.md#split), so a Shell opening
   `2/g2` opens only half the wall after line 2 is split, and fails with a
   wall-size sentence ("shell had no effect … a thinner wall … usually
   builds; no wall builds, down to 0.0256 mm") that sends the reader after
   the wrong number. Draft and Offset Face happen to catch it with their
   own coplanar checks; a blend's edge is covered because the builder
   walks the tangent chain onto the other piece.

And one is refused with the wrong sentence: with the slot moved off the
part, the picked piece's whole edge is `2/cap1;U1` (no slot step), and the
Fillet says the piece "no longer exists" while the edge is there whole.

Each of these changes how many elements the pick stands for. The
substitute is plausible every time, which is why it must be
[refused](../conventions.md#refuse-dont-substitute).

## Shape of the fix

### A reference records how many pieces it was one of

`ElementRef` gains `pieces`: how many elements the picked element's stem
was when it was picked, 1 for a whole element. The stem's pieces are the
current elements that are pieces of it:

- **named pieces**: the elements whose `ParsePiece(...).of` is the ref's
  (`topo::NameSteps`, `src/core/ElementOrigin.h`), as `UnresolvedReason`
  already gathers them;
- **sketch pieces**: `SplitEntity` (`src/core/features/SketchFeature.cpp`)
  writes `from: <id>` on each piece it adds, so an element whose name
  differs from the ref's only by a `g<id>` step of an entity split from the
  ref's entity is a piece of it. Trim, which cuts through Split's
  transfer, writes it too.

`topo::PiecesOf(map, name, sketches)` (new, `src/core/ElementHistory.cpp`)
counts both. It is recorded by the app, never trusted from a caller: on
`add_feature` and `modify_feature` from the input body the feature sees,
and by every GUI pick (`SketchOverlay.cpp`'s edge and face picks, Pick
edges… and Pick faces… in `FeatureTreePanel.cpp`).

### A change in the count is a regen error

Every feature whose result depends on the extent of what it picked checks
each ref after resolving it, before building: Fillet and Chamfer, Edge
Flange, Hem, Draft, Delete Face, Move Face, Offset Face, Shell's open
faces, and Thread's face. References that take only a surface's
plane, axis or point from an element (a sketch's `face_ref`, Frame, a
datum) are not checked: a larger face gives the same plane. Nor are
markups or face appearances, which follow a face by design
([a face of its own](../rendering/materials.md#a-face-of-its-own)).

The one sentence, built by `topo::PickCountChanged` beside
`UnresolvedReason` and checked by `tests/test_conventions.cpp` the same
way:

- **fewer**: "edges '…[2/g3|4/g3;M4]' and '…[2/g5|4/g5;M4]' (2 picked)
  are one edge '2/cap1;U1;M4' now: Slot (4) no longer splits it; re-pick
  it to blend the whole edge";
- **grown**: "edge '…[2/g3|4/g3;M4]' was 1 of 2 pieces when picked and is
  the whole edge '2/cap1;U1;M4' now (Slot (4) no longer splits it), 38 mm
  where 18 mm was picked; re-pick it";
- **more**: "open face '2/g2' was one face when picked and is 2 now ('2/g2'
  and '2/g12', split in Sketch S); re-pick the ones you mean";
- a piece whose whole carries no step of the splitting feature at all
  takes the grown sentence with "Slot (4) no longer touches it", in place
  of "no longer exists".

Both cases 1 and 2 fall out of one rule: a piece name that resolves by the
"whole again" step, with `pieces` above 1, is a count change. Two refs of
one feature landing on one element is the same error even without a
recorded count, since nothing picks one element twice; `add_feature`
refuses such a pick outright.

**A blend absorbs what its builder walks.** For Fillet and Chamfer the
unit is the builder's contour (`topo::EdgeBlendContours`): a count that
grew only by pieces in the same tangent chain as the resolved edge leaves
the round where it was, and is not an error. So the sketch split under a
blended edge, which builds the same solid today, still does.

### Accepting the new count

Re-picking records the new name and count: Pick edges… / Pick faces… as
now, and on the feature's error row one button with what it does in its
label ("Use the whole edge", "Use both faces"), which re-picks to exactly
the elements the sentence named, as one undo step. Over the RPC, the
caller sends the refs it means: `modify_feature` records the count for a
ref without `pieces`, and refuses one whose `pieces` is not the current
count, naming both, so a spec read from `get_state` before the change and
sent back unchanged is refused rather than taken as consent.

### Format

`pieces` is written in a ref's JSON (`ElementRefJson`,
`src/core/io/SerializationInternal.h`) only when above 1, and a sketch
entity's `from` only when set; a `pieces` below 1, or a `from` naming no
entity of the sketch, is refused naming the feature. A **vNEXT** bump
([a bump takes its number when it lands](../versioning/format.md#a-bump-takes-its-number-when-it-lands)):
`kVersionPending`, the *Pending changes* row, and the golden
`tests/golden/vNEXT-pick-counts.json` with its `.expect.json`. A ref read
from an older file has no count: its first regeneration records what it
resolves to, the state that file was built in, and the next save writes
it.

## Files

- `src/core/ElementMap.h` (`ElementRef::pieces`) and the sketch entity
  header (`from`): one header batch.
- `src/core/ElementHistory.{h,cpp}` (`PiecesOf`, `PickCountChanged`),
  `src/core/ElementOrigin.cpp` (the "whole again" step tells its caller it
  was taken).
- `src/core/features/`: FilletFeature (the dedup becomes the error;
  contours), EdgeFlangeFeature, HemFeature, DraftFeature,
  DeleteFaceFeature, MoveFaceFeature, OffsetFaceFeature, ShellFeature,
  ThreadFeature, SketchFeature (`from` on Split and Trim).
- `src/core/io/SerializationInternal.h`, `src/core/io/SerializeFeatures.cpp`
  (refs, sketch entities), `kVersionPending`.
- `src/remote/RemoteModeling.cpp` (record on add/modify, the duplicate and
  stale-count refusals, describe rows), `rpc.py`, `rpc-surface.json`.
- `src/ui/SketchOverlay.cpp`, `src/ui/FeatureTreePanel.cpp` (record on
  pick; the button on the error row).
- `tests/test_toponaming.cpp`, `tests/test_conventions.cpp`,
  `tests/regen_honesty_smoke.py`, `tests/refused_calls_smoke.py`, the
  golden, a GUI test.
- On landing: docs/modeling/toponaming.md#resolving-a-name (the "whole
  again" step is no longer silent for a feature), docs/sketching/README.md#split
  (`from`), docs/scripting/rpc.md#modify-keeps-what-it-does-not-name,
  docs/versioning/format.md.

## Verification

- **Through the real pipeline** (`tests/test_toponaming.cpp`, beside the
  slotted-block mutation tests), on a 40 × 20 × 10 block with a 4 mm slot
  across its top front edge and a 2 mm Fillet:
  - both pieces picked, the slot moved to the edge's end: the Fillet fails
    with the fewer sentence naming both refs and the edge; re-picked, it
    builds the volume the closed form gives (block − slot − 38 × (4 − π)).
  - one piece picked, the same move: the grown sentence with 1 of 2 and
    both lengths; the body passed on is the one before the Fillet.
  - the slot moved off the part: the "no longer touches it" sentence
    naming `2/cap1;U1`, not "no longer exists".
  - a pick made with the slot in place, then a dimension edit that keeps
    the split: no error (the count is still 2), so a count recorded at pick
    is what is compared, not 1.
  - the sliced and gone cases keep today's sentences, unchanged.
  - Line 2 of the block's sketch split: a Shell opening `2/g2` fails with
    the more sentence naming `2/g2` and the new face, not a wall size; a
    Fillet on `2/cap1;U1` builds the same volume as before the split, with
    no error (one contour).
- **In the mutating call's own response** (`tests/regen_honesty_smoke.py`):
  the `modify_feature` that moves the slot answers the Fillet's error in
  its `regen.failed`.
- **A refused call changes nothing** (`tests/refused_calls_smoke.py`):
  `add_feature` with two refs to one edge, and `modify_feature` sending a
  stale `pieces`, each refused naming the counts, the document's digest
  unchanged.
- **Format**: the golden through `test_golden.cpp`; an older golden whose
  refs are pieces opens with a clean regeneration and saves their counts.
- **GUI**: `fillet/merged_pieces_offer_the_whole_edge`: the error row's
  button re-picks, the Fillet builds, and one undo puts the error back.
