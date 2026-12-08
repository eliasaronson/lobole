# Swept volumes

## Problem

A motion study says whether two parts clash at each sample. It does not
give the space a moving part passes through, so nothing can be designed
against it: a panel's opening round a suspension, a housing round a
crank, a rule's keep-out round a steering wheel. A generator samples the
poses and builds the region itself:

- `fs_bodywork.suspension_obstacles` (:1426) poses every link as a capsule
  over 5 heave x 3 rack positions from a Python kinematic solver, and
  `openings` (:1527) hulls discs of radius + 6 mm where they cross a panel
  into a cut-out polygon.
- `fs_hardpoints.motor_poses`, `_seg_cloud` and `part_clearance` (:878-
  :1478) pose point clouds of the motor, rim and tyre and measure links
  against them, with allowances for the simplified shapes.
- `fs_wheel.swept` (:248) is the farthest reach of the steering wheel's
  outline over its rotation, as two numbers.

docs/roadmap.md asks for the same thing from the other side: the region a
housing leaves free in the moving part's own frame.

## What the app has

- A run's poses for every leaf, inside flexible placements too
  (`motion::Sample`, `route::PosedAt`).
- A distance field with a sweep and a clearance as an iso-level,
  contoured by manifold's `LevelSet` into a mesh (`src/core/mesh/Field.
  {h,cpp}`, the Cradle's pocket), running as a heavy-feature job.
- Mesh bodies: measured, sectioned, a section drawn into a sketch, a
  Boolean operand, exported. Not read by an assembly's clash, contact and
  motion checks, and refused on a drawing sheet.
- Reference bodies (`Body::reference`), left out of mass, BOM, FEM and
  export.
- `Derived` with `follow`: geometry from another document, retaken at
  gates by a content key.

## Shape of the fix

### The field

`motion::SweptField` (`src/core/MotionSweep.{h,cpp}`): the union, over a
run, of chosen leaves, in a chosen frame.

- **Which bodies**: occurrence chains (`of`), each leaf at its pose per
  sample.
- **Which frame**: the assembly's (the space the parts sweep), or an
  occurrence's (`frame: {occurrence, path?}`): every pose is taken
  relative to that occurrence, so the sweep of a housing in the crank's
  frame is the region the crank must stay out of, and its complement
  inside a block the region it may fill.
- **Between samples**: the relative motion from one sample to the next is
  one screw; poses are added along it until no point of the body's box
  moves more than a cell. A study with `holds` or several `studies`
  (motion-clearance-flexible.md) is their union, so heave at three rack
  positions is one envelope.
- **The field**: at each grid node the least signed distance to the body
  over the poses (the node carried into the body's frame per pose and
  asked of one `MeshBvh`, within a band), signed by winding number. The
  envelope is the level set at `clearance_mm` (0: the swept surface).
  `resolution_mm` is derived, a hundredth of the envelope's box diagonal,
  and the reply states the deviation it implies; a grid past the memory
  bound `PocketBytes` computes is refused naming the resolution that fits.

### The feature

`SweptVolume {assembly, studies, of, frame?, clearance_mm?,
resolution_mm?}` in a part (`src/core/features/SweptVolumeFeature.
{h,cpp}`): one mesh body, `reference` by default. It crosses a document
boundary as `Derived` does: it is retaken at the gates `follow` uses, its
content key the studies' input hashes and its own parameters, and it runs
the studies when their results are not current. It is a heavy feature
(job, progress, cancel). With `frame` an occurrence that places this
part, the body lands in the part's own coordinates, ready to cut from or
sketch against; otherwise it is in the assembly's frame, and the part is
placed at the assembly's origin to stand where the motion is.

A B-Rep body cut by it becomes a mesh body, as any mesh Boolean does. For
a prismatic opening the envelope's section into a sketch, offset and
extruded, keeps the panel a B-Rep; both paths exist today once the body
does.

### Reading it

- **Clearance against it.** `clearance`, `contained_in` and
  `motion_clearance` take a mesh body on a side in mesh mode (the
  distance is `MeshBvh`'s, already what `measure` uses between a mesh
  body and anything else); exact mode refuses it by name. A reference
  body is measured when named, and left out of "everything".
- **Extent as a number.** `motion_value` quantity `extent {of, along}`:
  the farthest reach of the chosen leaves along a direction at each
  sample (`MeasureExtents` on the posed bodies), so `take: max` is the
  steering wheel's swept reach with no body made.
- **Drawing it.** A drawing view takes a mesh body as its silhouette and
  its section outline in the view's plane (no hidden lines, no
  dimensions to its edges), drawn in the phantom line type, so an
  envelope shows on the sheet it constrains.

### The car

`suspension_obstacles` and `openings` become one SweptVolume per corner
over the heave studies at three rack holds with `clearance_mm: 6`, its
sections the panel openings; `fs_wheel.swept` an `extent` requirement.
`motor_poses`/`_seg_cloud`/`part_clearance` stay while the hardpoint
search runs before parts exist
(kinematic-points-and-optimize.md); their after-the-fact checks become
`motion_clearance` requirements. `fs_templates.tire_koz` is a static rule
box and stays.

## Files

1. src/core/MotionSweep.{h,cpp} (new), src/core/mesh/Field.{h,cpp} (the
   grid and level set shared with the pocket).
2. src/core/features/SweptVolumeFeature.{h,cpp} (new), the feature
   registry, src/core/io/SerializeFeatures.cpp, the derived-follow gates
   (src/core/features/DerivedFeature.cpp and its sync), HeavyBuild.
3. src/core/MotionValue.{h,cpp} (`extent`), src/remote/RemoteMotion.cpp,
   RemoteRequirements.cpp, RemoteModeling.cpp; `MethodDoc` rows; the
   regenerated RPC surface.
4. src/core/MeshCollide.{h,cpp} / src/remote/RemoteInspection.cpp (a mesh
   body as a clearance side).
5. src/core/drawing/ and src/ui/DrawingActions.cpp (a mesh body's
   silhouette and section).
6. src/ui/CreateActions.cpp and a tool session (pick the study, the
   occurrences, the frame; the default clearance is the part's print gap
   when it has one, else none).
7. docs/versioning/format.md (vNEXT: the feature), goldens;
   docs/modeling/README.md, docs/assemblies/README.md,
   docs/requirements/README.md, docs/drawings/README.md, docs/roadmap.md.
8. generators/fs_ev/fs_bodywork.py, fs_wheel.py.

## Verification

- A sphere on a revolute arm: the envelope's volume against the torus
  segment's (Pappus) within the stated deviation, at two resolutions; with
  `clearance_mm` against the torus of the grown radius.
- A block on a slider: the envelope is the stretched block; nine samples
  and three give the same body (the interpolation), within the deviation.
- `frame` an occurrence: a pin's sweep in a slotted link's frame is the
  slot; the complement cut from a block clears the pin over the run
  (`motion_clearance` at least 0 with the cut part in place of the block).
- The feature goes stale when a mate value or the study's range changes
  and is retaken at the gate; unchanged inputs retake nothing.
- A grid past the memory bound is refused; cancel leaves the old body.
- `extent` against a rotating bar's closed form.
- A clearance requirement against the envelope reads the gap `measure`
  reads; exact mode refuses.
- A drawing view of an envelope: its outline's extents equal the body's
  box in the view.
- The `defaults/*` GUI suite covers the tool. `tools/test-fast.sh`,
  `tools/ctest -L 'motion|mesh'`, the GUI suite, the pixel smoke.
- fs_ev: the panel openings from sections contain the Python polygons'
  link crossings at every sampled pose.
