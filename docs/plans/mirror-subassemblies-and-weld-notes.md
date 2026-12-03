# Mirrored sub-assemblies, and weld notes on drawings

Two pieces, file-disjoint, on one branch. The first replaces what was left
of the mirrored-occurrences round; the second puts an assembly's weld joints
on its drawings.

## 1. Mirrored sub-assemblies

### The problem

`mirror` places a part's opposite hand
([mirrored occurrences](../assemblies/README.md#mirrored-occurrences)), but
not a sub-assembly's: a car's right corner is six mirror copies of the left
corner's parts, each fastened again, and its bearings and screws have to be
envelopes because a standard part cannot be mirrored. `fs_ev`'s
`corner_assembly.right_corner` is that workaround.

### The shape of the fix

The reflection S stays in the geometry. A placed sub-assembly with
`mirror` reflects everything in it; pushed down the tree, each level's
placement L under a mirrored parent becomes S L S (a rotation: the
determinant of a conjugate is the matrix's own), and each leaf's hand is
the PARITY of the mirrors on its path. So `Flatten` carries a parity:

- a level under an odd parity composes S L S, never L;
- a part leaf is the part's opposite hand when the parity, its own flag
  included, is odd (two mirrors cancel: a mirrored part in a mirrored corner
  is the part as modelled);
- a standard part (fastener, bearing, spherical bearing, rod end, inner
  ring, retaining ring) keeps its hand: under an odd parity it is placed at
  S L S Rz(180) -- S L diag(-1, 1, 1), its frame reflected and made proper
  exactly as `hand::MirroredFrame` makes a connector's, the rule a rider on
  a mirrored plate already follows.

One function says it, `assembly::HandedStep(local, parentMirrored, occ,
partById)` -> {the placement to compose, the child's parity}, and every
walk down the tree takes it: `Flatten` (and `FlatInstance::Level` gains its
level's parity, so STEP export writes a mirrored corner as a product of its
own), `ResolvePath` (`PathHit::mirrored`), `ConnectorLocalFrame`'s inner
path (a frame on a leaf under an odd parity comes back made proper), and
the flexible expansion: `ExpandFlexible` places a mirrored unit's moving
parts at their handed placements with their parity as `mirror`, and
`CollapseFlexible` writes the poses back un-conjugated, so a unit's inner
poses are always in its own document's frame. The UI's inner display
matrices (`FlexibleActions`, playback's inner leaf) go through the same
helper.

The refusal goes: the file, `add_occurrence`, `set_occurrence_transform`,
`mirror_of` and the panel (Mirror copy, the Mirrored checkbox) take a
sub-assembly. The drawing's "opposite hand" note reads the parity from
`Flatten`, not the top-level flag. A file with a mirrored sub-assembly is
refused by an older build, so it is a format change (`vNEXT`, golden
`assembly/vNEXT-mirrored-subassembly`).

`generators/fs_ev` is the user: `corner_assembly.right_corner` places six
mirror copies one by one and fastens each to the right upright, and its
bearings are envelopes because a bought bearing could not be mirrored. With
this it builds the corner once as a sub-assembly, with real bearings and
screws, and places it twice -- as modelled and mirrored -- with one mate
each. (The generator is another branch's; this one does not change it.)

### Files

`src/core/Handedness.h`, `src/core/AssemblySolve.{h,cpp}`,
`src/core/AssemblyFlexible.cpp`, `src/core/io/SerializeAssembly.cpp`,
`src/ui/FlexibleActions.cpp`, `src/ui/MotionActions.cpp`,
`src/ui/OccurrencePanel.cpp`, `src/ui/StepExport.cpp`,
`src/ui/DrawingActions.cpp`, `src/remote/RemoteAssembly.cpp` (rows),
`src/remote/RemoteInspection.cpp` (paths into a mirrored unit).

### Verified by

- **A mirrored corner** (`tests/test_assembly_mirror.cpp`): a corner
  sub-assembly of an asymmetric upright, a hub, a bearing and a screw,
  placed as modelled and placed mirrored. Every non-standard leaf of the
  right corner is vertex for vertex the mirror image of the left's; the
  bearing and the screw are the parts as modelled (`mirrored` false), their
  axes and origins the mirror image of the left's. A mirrored part inside
  the mirrored corner is the part as modelled. A mate to a face inside the
  mirrored corner solves to the mirror image; a flexible mirrored corner's
  inner pose round-trips through expand and collapse unchanged.
- **The study parity**: an assembly study of the mirrored bracket gives the
  displacement of the same study on a baked mirrored copy (a Derived plus a
  mirror Pattern) placed at the same pose.
- **The render parity** (`tests/render_pixel_smoke.py`): a mirrored
  occurrence, a baked mirrored copy and a mirrored sub-assembly holding the
  part, each at the same world pose, render byte-identically.
- **A loop closed through a mirrored part's mates**
  (`tests/test_assembly_loops.cpp`): a four-bar whose coupler is a mirrored
  occurrence closes, and its links stand at the mirror image of the
  as-modelled four-bar's.
- The serialization round trip and the golden.

## 2. Weld notes on drawings

### The problem

An assembly's joints (`add_joint`: weld, braze, bond, press, clamp, clip,
[joints and attachment](../assemblies/README.md#joints-and-attachment)) are
in the model, but a drawing cannot show one: the drawings have balloons,
datums, feature control frames and tables, and "weld symbols" is in their
*Not done*. A joint also carries no size: it is two faces and a kind.

### The shape of the fix

**The joint learns its weld** (format `vNEXT2`). `Joint::weld`, optional
and only on a weld: `form` (`fillet` | `butt`), `a_mm` (a fillet's throat,
ISO 2553's `a`), `length_mm` (absent: all along), `both_sides`. In the file
`weld: {form?, a_mm?, length_mm?, both_sides?}`, written only when set; on
another kind, a non-positive number or an unknown key it is refused.
`add_joint` takes `weld`, a new `set_joint_weld {joint, weld|null}` changes
it, `list_joints` reports it.

**A weld note** is a drawing note of style `weld` that names its joint
(`joint`, an id of the view's assembly's own joints). Like a balloon's
number, everything it says is read from the model when it is resolved: the
form, the size and the length, so an edit of the joint redraws the note.
Its leader is an ordinary note leader (`ProjRef`) on a visible edge of one
side's part that lies on the other side's face -- the weld's toe line -- so
it follows the model as every leader does. Drawn ISO 2553 style (system
A): an arrow line to the toe, a reference line, the fillet's triangle or
the butt's two bars on it with `a4` before and the length after; one side
is the symbol under the line and a dashed identification line above, both
sides the symbol on both and no dashed line. A joint with no `weld` draws
the plain reference line: welded, size not stated.

**Placing them.** `layout_weld_notes {views}` places one note per weld
joint whose toe line the view draws visibly, replacing the ones it placed
before (as `layout_balloons` does), on the same rings round the view
(`drawing::LayoutBalloons`), and reports what it could not place and why.
A view keeps `hidden_welds`, joint ids it leaves off; `set_weld_note {view,
joint, shown}` hides one (removes its note, lists it) or shows one again
(places it). In the GUI, the view row's menu gains **Lay out weld notes**.
`list_drawing_notes` lists them with `joint` and their text ("a4 fillet,
60, both sides"), so a reader gets the welds as a list. Format `vNEXT2`
too: the note's `style: "weld"` and `joint`, the view's `hidden_welds`;
goldens `assembly/vNEXT2-joint-weld` and `drawing/vNEXT2-weld-notes`.

Left, with the reason: joints inside a placed sub-assembly (a view draws a
sub-assembly as one unit, and a leader cannot yet name a leaf inside it --
the drawings' own rule), a weld table, and the other ISO 2553 forms (V, U,
J, plug and spot welds): no joint can say one yet.

### Files

`src/core/Occurrence.h` (Joint), `src/core/io/SerializeAssembly.cpp`,
`src/remote/RemoteAssembly.cpp` (`add_joint`, `set_joint_weld`,
`list_joints`), `src/core/drawing/DrawingDocument.{h,cpp}` (style, `joint`,
`hidden_welds`), `src/core/drawing/DrawingDimension.{h,cpp}` (the symbol's
graphics and box), `src/core/io/Serialization.cpp` (the note and view
keys), `src/ui/DrawingActions.{h,cpp}` (resolving, the toe line, the
layout), `src/remote/RemoteDrawings.cpp` (rows and handlers),
`src/ui/DrawingPanel.cpp` (the menu), `src/core/io/SerializationInternal.h`.

### Verified by

- Unit: the joint's weld round-trips and its refusals; a weld note's
  graphics for a fillet one side, both sides and no size
  (`tests/test_drawing_sheet.cpp`); the drawing golden loads, round-trips
  and refuses a bad style or key.
- `tests/weld_notes_smoke.py`: a bracket welded to a base plate by two
  joints, drawn; `layout_weld_notes` places two notes whose leaders end on
  the welded edges and whose text says `a4`; `set_joint_weld` to `a5`
  changes the note's text with no re-layout; `set_weld_note shown:false`
  removes it and a second layout does not bring it back; a view that
  cannot see a joint reports it unplaced.
- A GUI test: the view row's menu places the notes.
