# Joints as mates

## Problem

An assembly says how two parts are connected twice. A mate
(`Mate`, src/core/Occurrence.h:309) places; a joint (`Joint`,
src/core/Occurrence.h:385: weld, braze, bond, press, clamp, clip) says what
holds, and places nothing. The two are authored separately, can disagree,
and every reader has to know which list to ask. `fit_fastener` already shows
the other shape: hardware plus pose-derived fastened mates
(src/ui/FastenerActions.cpp:371-419, 1076-1131).

## Shape of the fix

A joint is a mate carrying a joint: `Mate::joint`, an optional
`{kind, weld?}`. `AssemblyDocument::m_joints`, `Joint`, and the `joints/`
directory go. An unknown kind is refused, naming the six. A weld across
three parts is pairwise mates. Route clamps that place nothing stay with
routes.

### The solver first: rigid clusters

As it stands the solver accepts redundant consistent rigid loops: a mate
whose sides are both placed is a cut (src/core/AssemblySolve.cpp:2262-2268),
and a component with no unknowns marks each closing cut redundant
(src/core/AssemblyLoopSolve.cpp:893-899, 946-952). Three things make that
unfit for hundreds of welds:

- `SplitIntoComponents` unites across every mate, anchors included
  (AssemblyLoopSolve.cpp:984-985), so welds merge independent mechanisms
  into one problem: a dense J with six rows per cut, each column a full tree
  walk plus every cut residual (:766-775), and on any failure two re-solves
  per axis-carrying mate of the whole component (:1075-1082).
- A cut closes at 1e-3 mm on connector frames, and a face frame's origin is
  the face centroid: a hole through a welded face breaks the weld's closure
  though the faces still touch. A joint today is held to 0.1 mm of face gap.
- Every weld beyond the spanning tree is listed in `redundant_mates`.

So before the loop problem is built, `SolveCore` forms rigid clusters by
union-find: all fixed occurrences are one ground cluster, and a usable
0-DOF mate (fastened) joins its two sides' clusters once both are placed.
The first mate to join two clusters is the tree edge and places as now.
Every later mate inside one cluster is in-cluster and never enters
`LoopProblem`:

- with a joint: judged by the joint rule (its two faces within
  `attach::kJointTouchMm`), status `holding`; apart, an error naming the
  gap;
- without: judged by its own closure, once, in closed form; `redundant` or
  "loop does not close", as now.

`SplitIntoComponents` then splits on clusters and does not unite through
ground, so mechanisms hung on one frame stay separate problems. The
`dependentRows` table (AssemblyLoopSolve.cpp:893-919) is unchanged and sees
fewer rows.

A mate with both sides in one top-level occurrence (both `inner_path`s into
the same rigid placement) can place nothing. With a joint it is holding
only; without one `add_mate` refuses it, saying to mate inside the
sub-assembly's own document. Across two rigid placements a mate places the
top-level occurrences, as today (AssemblySolve.cpp:777-811).

### What a joint mate stores

`add_mate {joint: {kind, weld?}}` requires face anchors on both sides,
defaults to `type: fastened, derive: pose`, and refuses faces more than
0.1 mm apart, as `add_joint` does. With no `face` on a side it finds the
touching faces (`ui::PlanJointWhereTouching`); `all: true` makes one mate
per pair. `set_mate {joint}` changes or clears it. A joint on a moving mate
type is allowed for press and clip, refused for weld, braze and bond.

### Format

vNEXT: a mate may carry `joint: {kind, weld?}`; `joints` is no longer
written and is refused in a vNEXT file. An older file's joints are read as
mates with a transient "derive pose at first solve" mark, the way a new
connector takes its prints at first solve (AssemblySolve.cpp:2075-2083). A
drawing weld note's `joint` id keeps its value: the mate takes the joint's
id.

## Files

1. Solver. src/core/AssemblySolve.cpp (`SolveCore`: clusters, in-cluster
   verdicts, `SolveReport::holdingMates`), src/core/AssemblyLoopSolve.{h,cpp}
   (`SplitIntoComponents` on clusters), src/core/AssemblyFlexible.cpp
   (report collapse, :436-441), src/core/Attachment.{h,cpp} (expose the face
   gap for the solve).
2. Model and format. src/core/Occurrence.{h,cpp} (`Mate::joint`; remove
   `Joint`, `AddJoint`, `RemoveJoint`, `GetJoints`),
   src/core/io/SerializeAssembly.cpp (:1104 kinds; mate reader and writer),
   src/core/io/Serialization.cpp (:1569-1789, :2151-2251),
   src/core/io/Serialization.h, src/core/io/SerializationInternal.h,
   docs/versioning/format.md.
3. RPC. src/remote/RemoteAssembly.cpp (`add_mate` :3515, `set_mate`,
   `list_mates`, `solve_assembly`; remove `add_joint`, `list_joints`,
   `remove_joint`, `set_joint_weld` :734-777, :2257-2340, :5457-5472; `bom`
   weldments :5629), api/rpc-surface.json, python/lobole/rpc.py
   (regenerated), python/lobole/mcp.py if it names them.
4. Readers. src/core/Attachment.cpp (:815 `Check`, :2144 `Weldments`),
   src/core/fem/AssemblyStudy.cpp (:391, also through `inner_path`),
   src/remote/RemoteRequirements.cpp (:728-745, the hash),
   src/ui/DrawingActions.cpp (:3267 weld notes),
   src/core/drawing/DrawingDocument.h (:201, :303),
   src/remote/RemoteDrawings.cpp (:333-350).
5. GUI. src/ui/JointTool.{h,cpp}, src/ui/AppState.h (:2470),
   src/ui/OccurrencePanel.cpp (:391-403: joints shown as mates with their
   kind), src/ui/Commands.cpp (:770), src/ui/Toolbar.cpp (:1318).
6. Tests and docs. tests/test_assembly_loops.cpp, tests/test_assembly_solve.cpp,
   tests/test_attachment.cpp, tests/attachment_smoke.py,
   tests/weld_notes_smoke.py, tests/test_drawing_sheet.cpp,
   tests/assembly_mates_smoke.py, src/app/guitests/GuiTestsAssembly.cpp
   (:3575-3750), GuiTestsDrawing.cpp, a vNEXT golden beside
   tests/golden/assembly/v250-joints.json, v254-joint-weld.json,
   v257-weld-forms.json and drawing/v254-weld-notes.json (which keep
   loading); docs/assemblies/README.md (#joints-and-attachment, the document
   table, RPCs), docs/assemblies/solver.md (clusters, `holding`),
   docs/drawings/README.md, docs/drawings/guide.md,
   docs/inspect/review-checklist.md, docs/modeling/design-realism.md,
   docs/requirements/README.md.
7. fs_ev. generators/fs_ev/fs_mount.py (:144 `joint`), fs_systems.py (:187),
   stage_systems.py (:535-603, :829-888), stage_equipment.py (:290-301),
   fs_car_mount.py (:87, :189, :842), README.md; regenerate the car.

## Verification

- Solver, through `assembly::Solve`: a frame of N fastened mates with many
  closed loops and one revolute mechanism hung on it. The mechanism's
  component has the columns and rows it has alone; CPU time of the solve
  with 300 welds stays within a small factor of the solve with none; a weld
  moved 1 mm apart errors on that weld only and runs no diagnosis over the
  mechanism.
- A hole cut through a welded face leaves the weld `holding`; faces pulled
  0.2 mm apart error naming the gap.
- Two mechanisms on one fixed frame solve as two components.
- A self-mate without a joint is refused by `add_mate`; with one it is
  `holding` and moves nothing.
- `add_mate {joint: {kind: "wled"}}` is refused naming the kinds; a
  convention-test row keeps the refusal.
- Old goldens with `joints` load as joint mates at the same placements and
  `check_attachment`, `bom` weldments and weld notes answer as before; the
  vNEXT golden round-trips; a vNEXT file with `joints` is refused.
- `tools/ctest -L solver`, `-L assembly`, the attachment and weld-note
  smokes, `tools/test-fast.sh`, the GUI suite's Joint tool cases,
  `tools/ctest -C generators -L generators`.
- The regenerated car: the same `check_attachment` result, weldments, weld
  notes and study results as before, `solve_assembly` with no errored mate,
  and the motion studies' per-sample time not above the present one.
