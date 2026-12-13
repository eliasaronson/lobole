# Swept volumes: reading the envelope

## Problem

A `SweptVolume` feature makes the space moving parts pass through as a
mesh body of a part (docs/assemblies/README.md#swept-volumes), and
`motion_value`'s `extent` reads a part's swept reach as a number. What the
envelope is FOR is still out of reach:

- an assembly's clearance checks cannot measure against it: mesh bodies
  are not read by an assembly's clash, contact and motion checks, and a
  reference body is left out of "everything";
- a drawing sheet refuses a mesh body, so the envelope cannot be shown on
  the sheet it constrains;
- there is no GUI tool: it is made over the RPC only;
- the car still builds its suspension openings and the steering wheel's
  reach in Python: `fs_bodywork.suspension_obstacles` (:1426) poses every
  link as a capsule over 5 heave x 3 rack positions and `openings`
  (:1527) hulls discs of radius + 6 mm into a cut-out polygon;
  `fs_wheel.swept` (:248) is the wheel outline's farthest reach.

## Shape of the fix

### Clearance against it

`clearance`, `contained_in` and `motion_clearance` take a mesh body on a
side in mesh mode (the distance is `MeshBvh`'s, already what `measure`
uses between a mesh body and anything else); exact mode refuses it by
name. A reference body is measured when named, and left out of
"everything".

### Drawing it

A drawing view takes a mesh body as its silhouette and its section outline
in the view's plane (no hidden lines, no dimensions to its edges), drawn
in the phantom line type, so an envelope shows on the sheet it constrains.

### The tool

A tool session: pick the assembly and its studies, the occurrences, the
frame; the default clearance is the part's print gap when it has one, else
none. The `defaults/*` GUI suite covers it.

### The car

`suspension_obstacles` and `openings` become one SweptVolume per corner
over the heave studies at three rack positions (a study per rack position
until `holds` exist, motion-clearance-flexible.md) with `clearance_mm: 6`,
its sections the panel openings; `fs_wheel.swept` an `extent` requirement.
`motor_poses`/`_seg_cloud`/`part_clearance` stay while the hardpoint search
runs before parts exist (kinematic-points-and-optimize.md); their
after-the-fact checks become `motion_clearance` requirements.
`fs_templates.tire_koz` is a static rule box and stays.

## Files

1. src/core/MeshCollide.{h,cpp}, src/remote/RemoteContact.cpp,
   src/remote/RemoteRequirements.cpp (a mesh body as a clearance side).
2. src/core/drawing/ and src/ui/DrawingActions.cpp (a mesh body's
   silhouette and section).
3. src/ui/CreateActions.cpp, src/ui/Commands.cpp, src/ui/Toolbar.cpp,
   src/ui/Icons.cpp, src/ui/FeatureTreePanel.cpp and a tool session.
4. docs/assemblies/README.md, docs/requirements/README.md,
   docs/drawings/README.md.
5. generators/fs_ev/fs_bodywork.py, fs_wheel.py.

## Verification

- `frame` an occurrence: a pin's sweep in a slotted link's frame is the
  slot; the complement cut from a block clears the pin over the run
  (`motion_clearance` at least 0 with the cut part in place of the block).
- A clearance requirement against the envelope reads the gap `measure`
  reads; exact mode refuses.
- A drawing view of an envelope: its outline's extents equal the body's
  box in the view.
- The `defaults/*` GUI suite covers the tool; the GUI suite, the pixel
  smoke.
- fs_ev: the panel openings from sections contain the Python polygons'
  link crossings at every sampled pose.
