# Mirrored occurrences

An occurrence placed as the mirror image of its part: the right-hand
upright as the left-hand part placed again, reflected about the car's
centre plane. Handedness is carried correctly through mates, motion,
studies, mass properties, the BOM (left and right as a pair), STEP export
and drawings.

## The problem

- **A placement cannot hold a reflection.** An occurrence is `position` + a
  quaternion `orientation` (`src/core/Occurrence.h:82-85`), and the file is
  `transform {position, orientation}` (`src/core/io/SerializeAssembly.cpp:34`).
  So a right-hand part that is not symmetric (an upright, a caliper) is a
  second part: in the FS EV car each one is a Derived copy of the left part,
  a mirror Pattern about the car's centre plane written in the part's own
  frame, and a second Derived that keeps only the copy (a mirror Pattern
  always keeps its seed): 12 parts, 4 features each, plus a mirrored Frame
  so the copy can be fastened (scratch friction-car item 1). Every edit to
  the left part regenerates three documents, and the BOM lists twelve
  unrelated parts.
- **And a reflected matrix, if one got in, would be wrong silently.** Every
  write-back goes through `Decompose` → `quat_cast` (`AssemblySolve.cpp:394`,
  `AssemblyFlexible.cpp:27`, `ApplyAttachments`, `ContactFollower`), the loop
  solver's `LogSo3` (`AssemblyLoopSolve.cpp:99`), the motion and sequence
  `Blend` (slerp), and the measures that rebuild a rigid `gp_Trsf` from a
  world matrix (`Measure.cpp` `ToTrsf` used by `ContactImpl` and
  `InterferenceVolume`, `MeasureSeal`, `MeasureInsertion`, `MeasureExtents`,
  `PrintCheck`): each turns a det −1 matrix into some rotation. The mesh
  renderer culls back faces with a fixed counter-clockwise front
  (`MeshRenderer.cpp:821`, the SSAO prepass the same), so a reflected
  instance would draw inside out. STEP export refuses it outright
  (`RigidTrsf`, `CADKernel.cpp:2551`).

## The shape of the fix

### One flag, and the rigid part kept rigid

- An occurrence gains `mirror` (file: `transform.mirror: true`, absent when
  false). Its placement is `P · S`, where `P` is the existing
  position/orientation (always proper) and `S` is a FIXED reflection in the
  part's own frame, `diag(1, −1, 1)` (about the part's XZ plane). Any
  reflection about any plane is some proper `P` times that `S`, so one
  constant is enough and nothing new needs storing.
- **Everything that moves an occurrence moves `P`**: the solver, the loop
  solver, the gizmo, attachments, flexible poses, explode, playback blends.
  None of them ever sees `S`, so no `quat_cast` is ever handed a reflection.
  `Decompose` refuses a det −1 matrix (an assertion in tests, an error in
  the build), which turns the silent class into a loud one, and
  `tests/test_conventions.cpp` checks that no matrix builder outside the one
  place below composes `S` itself.
- **One matrix builder.** The eight copies of `translate(position) *
  mat4_cast(orientation)` (`ui::OccurrenceMatrix`, `PlacementOf`, the two
  `OccMatrix`, `OccurrenceWorld`, `ContactFollower`, `RemoteMotion`,
  `DisplayMatrix`) become two functions on `Occurrence`: `Rigid()` (`P`) and
  `World()` (`P · S`). `assembly::Flatten`'s `FlatInstance` carries both its
  `world` (the full product, det ±1) and `mirrored` (the parity of its
  levels), so a consumer chooses.

### Mates and motion: connector frames made proper

A connector is a right-handed frame `F` in the part. On a mirrored
occurrence its image `S · F` is left-handed, so it is made proper by
negating its X axis: the connector the solver sees is `F̃ = S · F · diag(−1,
1, 1)`, in the occurrence's proper frame `P` (`ConnectorLocalFrame`,
`AssemblySolve.cpp:629`). The origin and the Z axis (every mate's axis) are
the reflected ones exactly; the solver, the loop solver and
`add_mate {derive}` are unchanged and only ever compose proper frames. A
consequence that is the physics, not a quirk: a revolute angle or a twist on
a mirrored part reads opposite in sense, as the right-hand corner steers the
mirror image of the left. Mate limits are stated in the mate's own frame
and need no change.

**Riders are not mirrored.** A fastener on a mirrored plate sits in the
reflected hole but stays a right-hand screw: its pose is the hole's frame
made proper the same way, its geometry is its own. A standard part
(fastener, bearing) cannot itself be mirrored; `mirror` on one is refused
naming why (a right-hand thread is never left-hand by placement).

### Geometry: the mirrored bodies, cached once per part

Consumers of shape (clash, contact, interference, the measures, FEM, STEP,
drawings) take a mirrored occurrence as **the part's opposite-hand bodies at
`P`**: each body reflected by `S` once, through `BRepBuilderAPI_Transform`
with a copy (as `CADShape::Mirror` does), in a cache keyed by part,
configuration and regeneration stamp beside the occurrence part lookup
(`ui::OccurrencePartDoc`). A copy keeps every sub-shape's order, so element
names (and every face a mate, a load or a drawing dimension names) are the
same names. Then every consumer that today rebuilds a rigid `gp_Trsf` from
the world matrix is handed `P` and the right bodies, and is correct without
learning about reflections. The ones that use `CADShape::Transformed` /
`PlacedBody` on the full world (`contact_report`, assembly studies via
`SimRunActions`) are already mirror-safe and stay as they are.

- **Mass properties**: volume and mass unchanged, centre of mass `World() ·
  c`, inertia `R I Rᵀ` with R = the 3×3 of `World()` — already what
  `assembly::MassProperties` does (`AssemblySolve.cpp:2563`), correct for an
  orthogonal det −1 matrix.
- **FEM**: an assembly study's mirrored participant meshes its mirrored
  bodies; loads on it name its faces by the same names. Part studies are of
  the part as modelled; a simulation of the opposite hand is the assembly
  study.
- **Rendering**: instances are batched by parity, and the mirrored batch
  draws with the front face clockwise (`VK_DYNAMIC_STATE_FRONT_FACE`, core
  in Vulkan 1.3, set per batch in `MeshRenderer` and the SSAO prepass).
  Normals already go through `transpose(inverse(mat3(model)))`;
  `FaceSelector` and `mesh::Transformed` already flip with det < 0; the ray
  tracer's CPU bake (`RendererSync.cpp:770`) transforms normals with the
  inverse transpose and swaps winding on a mirrored instance.
- **STEP export**: a mirrored occurrence is a second PRODUCT, `<part>
  (mirrored)`, holding the reflected bodies, placed by `P` (rigid, which
  `RigidTrsf` accepts): `BuildAssemblyStepModel` keys products by part,
  configuration, material and hand (`StepExport.cpp:135`). A receiving CAD
  system sees two real parts, which is what the shop makes. Mesh export
  (`MeshExport.cpp`) bakes the same way.
- **Drawings**: an assembly view projects the mirrored bodies at `P`
  (`DrawingActions.cpp` `GatherSourceBodies`, `DrawingProjection.cpp`'s
  `Moved(ToTrsf)` replaced by the rigid `P` on the cached bodies). Balloons
  and the parts list follow the BOM. A part drawing of a part that has a
  mirrored occurrence carries the shop's note "<RH name> shown, <LH name>
  opposite hand" instead of a second view.

### BOM: the pair

`ui::ComputeBomOf` (`src/ui/Bom.cpp:128`) keys rows by part, configuration,
material AND hand, so `upright ×2` and `upright (mirrored) ×2` are two lines;
each carries `hand` (`as_modelled` / `mirrored`) and `pair` (the other
row's index), and the CSV a `hand` column after `configuration`. Mass is
per row as now. A part may declare its two hands' names (`hand_names:
{as_modelled, mirrored}`, e.g. "upright LH" / "upright RH"), which the BOM,
balloons and the drawing note use; without them the mirrored row reads
`<part> (mirrored)`.

### The RPC and the GUI

- `add_occurrence {mirror_of: {occurrence, plane}}`: the new occurrence is
  the source's part, configuration and material, placed at the source's
  reflection about `plane` (a datum plane of the assembly, or `{origin_mm,
  normal}`): `P' = Refl_plane · World(src) · S`, which is proper (the source as modelled; a mirrored source gives an occurrence as modelled). It places once;
  it does not follow the source afterwards (steering is not symmetric), and
  mates place it from then on.
- `add_occurrence` and `set_occurrence_transform` take `transform.mirror`;
  `list_occurrences` and `get_state` report it. `MethodDoc` rows say what
  `mirror` means and which plane `S` is.
- GUI: **Mirror copy** in an occurrence's context menu, picking the plane;
  the occurrence editor shows a **Mirrored** checkbox; the tree marks the
  occurrence.
- Sub-assemblies: `mirror` on an occurrence of an assembly is refused in
  this plan, naming why (its bought and standard parts would have to keep
  their hand while the rest reflects). Mirrored sub-assemblies (a whole
  corner) are the next piece after this one lands: the same `S` pushed
  down the tree, standard parts keeping their hand.

## Files

- `src/core/Occurrence.h` (`mirror`, `Rigid()`, `World()`),
  `src/core/AssemblySolve.{h,cpp}` (`PlacementOf`, `OccMatrix`,
  `ConnectorLocalFrame`, `Decompose`'s refusal, `FlatInstance::mirrored`,
  attachments' rider frames), `AssemblyFlexible.cpp`, `AssemblyLoopSolve.cpp`,
  `MotionStudy.cpp`, `ContactFollower.cpp`, `SequenceTimeline.cpp`,
  `src/ui/MotionActions.cpp` (blend on `P`).
- The mirrored-body cache beside `ui::OccurrencePartDoc`, and its callers:
  `Measure.cpp`, `MeasureSeal.cpp`, `MeasureInsertion.cpp`,
  `MeasureExtents.cpp`, `PrintCheck.cpp`, `src/remote/RemoteRequirements.cpp`.
- `src/ui/AssemblyActions.cpp`, `RendererSync.cpp`,
  `src/render/MeshRenderer.cpp`, `SSAORenderer.cpp` (dynamic front face).
- `src/ui/StepExport.cpp`, `src/cad/MeshExport.cpp`,
  `src/ui/DrawingActions.cpp`, `src/core/drawing/DrawingProjection.cpp`,
  `src/ui/Bom.cpp`.
- `src/core/io/SerializeAssembly.cpp` (`transform.mirror` in the
  allowlist at :130); `kVersionPending`, golden
  `tests/golden/assembly/vNEXT-mirrored-occurrence.json` + `.expect.json`, a
  *Pending changes* row.
- `src/remote/RemoteAssembly.cpp` (`add_occurrence {mirror_of}`,
  `set_occurrence_transform`, `list_occurrences`), the occurrence editor and
  context menu.
- Docs: docs/assemblies/README.md (occurrences, BOM), docs/interchange
  (STEP), docs/drawings, docs/rendering (the parity batch).
- `generators/fs_ev/fs_car.py`: the twelve Derived/Pattern/Derived chains
  become mirrored occurrences.

## Verification

- `tests/test_assembly_mirror.cpp`, on an L-bracket with nothing symmetric
  about it, mirrored about the assembly's XZ plane:
  - every vertex of the placed bodies is the reflection of the source's;
    volume, mass equal; centre of mass reflected; inertia `S I S`;
  - a revolute mate on the mirrored bracket driven +10° turns it the mirror
    image of the source's +10°, and a loop through it closes;
  - a rider screw in a hole of the mirrored plate sits in the reflected hole
    and its thread is still right-hand;
  - `Decompose` on a det −1 matrix is refused; `mirror` on a standard part
    and on a sub-assembly occurrence is refused (`refused_calls_smoke`);
  - interference and contact between the bracket and its mirror at an
    exactly symmetric pose (the phantom-clash hazard in known-bugs.md);
  - an assembly study with the mirrored bracket meshed gives the same
    displacement, to rounding, as the study of a baked mirrored Derived copy
    placed at the same pose.
- STEP: export, re-import; two products, the mirrored one's solid valid with
  positive volume and its vertices reflected (`headless_smoke.py`'s
  interchange section).
- BOM: two rows, `hand` and `pair` set; the CSV's `hand` column.
- Drawings: an assembly view's projected outline of the mirrored bracket is
  the reflection of the source's.
- Render: `tests/render_pixel_smoke.py` gains a mirrored instance beside a
  baked mirrored copy: the two must render identically (not inside out);
  a GUI case picks a face of a mirrored occurrence.
- The FS EV car: rebuilt with mirrored occurrences, its mass, centre of mass
  and inertia equal the current receipt's, its contact report unchanged.

Size: ~1.8 k lines, touching ~30 files (most a one-line switch to
`Rigid()`/`World()` or to the cached bodies); one format bump; a renderer
change, so the pixel gate runs.
