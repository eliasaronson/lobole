# Joints as mates

## Problem

An assembly says how two parts are connected twice. A mate
(`Mate`, src/core/Occurrence.h) places; a joint (`Joint`: weld, braze, bond,
press, clamp, clip) says what holds, and places nothing. The two are
authored separately, can disagree, and every reader has to know which list
to ask. `fit_fastener` already shows the other shape: hardware plus
pose-derived fastened mates.

## Shape of the fix

A joint is a mate carrying a joint: `Mate::joint`, an optional
`{kind, weld?}`. `AssemblyDocument::m_joints`, `Joint`, the `joints/`
directory and `add_joint`, `list_joints`, `remove_joint`, `set_joint_weld`
go. An unknown kind is refused, naming the six. A weld across three parts
is pairwise mates. Fasteners stay as they are (`fit_fastener` makes plain
fastened mates) and sit beside joint mates on the same parts.

### A joint mate holds; it does not drive

The solver (`SolveCore`) treats a mate with a joint as a HOLDING mate:

- It never places a part another mate already places. Holding mates are
  taken after every other mate has propagated, so a weld never anchors a
  mechanism or decides which way a loop closes.
- It places a side only when nothing else does: the held part follows the
  part it is held on (a bracket welded to a frame goes where the frame
  goes), and the two join one rigid cluster.
- With both sides placed by something else it is a CHECK, never a cut: it
  enters neither the loop problem nor `redundant_mates`/`loop_mates`. It is
  judged by the joint rule, the two faces within `attach::kJointTouchMm`
  (0.1 mm) placed, not by connector closure: a hole drilled through a welded
  face moves the face's centroid and leaves the weld holding. A closure
  under the solver's 1e-3 mm needs no face distance; anything else is
  measured. The verdict is `holding`, or `held_apart` with an error naming
  both sides down to the part inside a sub-assembly. `held_apart` is not in
  `errored_mates` (a mechanism a joint cannot follow still moves) but is
  reported: `solve_assembly`'s `mates[].status` and `held_apart_mates`, the
  mutating RPC's own answer, and a motion study's per-sample count of
  joints held apart, beside its clashes.

A joint mate's connector frame is its face's frame with the origin on the
face's SURFACE rather than at its centroid: for a plane the part origin
projected onto it, for a cylinder onto its axis. Trimming the face (a hole,
a cope, a chamfer) then leaves the frame where it was, and the held part
with it. Faces are followed through later modifications as a seat's are.

Rigid clusters and the face-frame memo, prototyped behind
`LOBOLE_SOLVER_CLUSTERS` and `LOBOLE_FACE_FRAME_MEMO`, become the only
behaviour after a shadow pass over the corpus
(`tools/solver_clusters_corpus.py`) on the final code shows every
difference explained; the switches and the shadow machinery go.

### Where a joint lives

A mate whose two sides lie in the same top-level placement (one occurrence,
two inner paths) can place nothing there; `add_mate` refuses it, saying to
author it in the lowest common sub-assembly's document. Joints live in that
document and are read through every placement of it. So a drawing's weld
note and a view's hidden welds name a joint by its PATH: the placement ids
down to the document that holds it, then the mate id.

### What a joint mate stores and takes

`add_mate {joint: {kind, weld?}}` requires a face on each side (or none, to
join where the parts touch: `ui::PlanJointWhereTouching`; `all: true` makes
one mate per pair), defaults to `type: fastened` and `derive: pose`, and
refuses faces more than 0.1 mm apart. A joint on a moving mate type is
allowed for press and clip, refused for weld, braze and bond. `set_mate
{joint}` changes the joint (its weld included) or clears it (`null`);
`list_mates` reports it. `weld` is refused on any kind but a weld.

### Format

vNEXT: a mate may carry `joint: {kind, weld?}`; `joints` is no longer
written and is refused in a vNEXT file. An older file's joints load as
joint mates with their ids (so a weld note's id still names them) and a
transient mark to derive their pose at the first solve, the way a new
connector takes its prints. A drawing's weld note `joint` and a view's
`hidden_welds` become id paths; an older file's bare id is the path of a
top-level joint.

### Readers

The attachment check, BOM weldments, the FEM assembly study's bonded
neighbours (through inner paths now), the requirements hash and weld notes
read joint mates in every document of the tree. The GUI Joint tool makes
joint mates; the Model panel shows them among the mates with their kind and
a holding / held-apart glyph, and the separate Joints section goes.

## Files

1. Solver: src/core/AssemblySolve.{h,cpp} (holding mates keyed on
   `mate.joint`, the face-gap check, the joint frame, the first-solve pose,
   switches removed), src/core/AssemblyLoopSolve.{h,cpp},
   src/core/AssemblyFlexible.cpp, src/cad/CADKernel.{h,cpp} (memo always
   on), src/core/MotionStudy.{h,cpp} (held-apart count).
2. Model and format: src/core/Occurrence.{h,cpp},
   src/core/io/SerializeAssembly.cpp, src/core/io/Serialization.{h,cpp},
   src/core/io/SerializationInternal.h, the drawing note and view
   serialization, docs/versioning/format.md, vNEXT goldens.
3. RPC: src/remote/RemoteAssembly.cpp, RemoteDrawings.cpp,
   RemoteRequirements.cpp, RemoteMotion; api/rpc-surface.json and
   python/lobole/rpc.py regenerated.
4. Readers: src/core/Attachment.{h,cpp}, src/core/fem/AssemblyStudy.cpp,
   src/ui/DrawingActions.{h,cpp}, src/core/drawing/DrawingDocument.h.
5. GUI: src/ui/JointTool.{h,cpp}, src/ui/OccurrencePanel.cpp,
   src/ui/AppState.h, the GUI tests.
6. Tests and docs: the solver, loop, attachment, actions, relations and
   cluster tests; the attachment, weld-note, loops and friction smokes;
   docs/assemblies/README.md and solver.md, docs/drawings.

## Verification

- `test_solver_clusters.cpp`: a joint mate never moves a part another mate
  places; it places a free side; with both placed it is `holding` or
  `held_apart` naming both sides and the inner part; a hole drilled through
  a welded face leaves it holding and the held part where it was; faces
  pulled 0.2 mm apart are held apart; welds are not loop or redundant mates.
- `add_mate` refuses a self-placement mate and an unknown kind (naming the
  six); old goldens with `joints` load as joint mates at the same placements
  and the attachment check, weldments and weld notes answer as before; the
  vNEXT goldens round-trip; a vNEXT file with `joints` is refused.
- The shadow pass over the corpus, every difference explained.
- `tools/test-fast.sh`, `tools/ctest -L 'solver|assembly|motion|attachment'`,
  the GUI suite, `tools/ctest -L pygui -j1`, the action matrix, and the big
  generators (fs_ev adopts the new calls separately).
