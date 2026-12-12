# Skeleton modelling

## Problem

`generators/fs_ev/` computes nearly every placement in Python. Parts are
modelled in place in car coordinates, sub-assemblies sit at the identity
(generators/fs_ev/README.md:200), and the positions come from Python
searches whose answers are literals in the features
(`fs_hardpoints.json`, the frame's `Graph` in `fs_frame.py:387`, the pack
layout). `scratch/fs_ev/car.lob` is therefore a baked result: a hardpoint
moved in the app moves nothing, and only a generator rerun (minutes to an
hour) carries it through.

The car should be a top-down model: Python still searches and optimises,
but writes its answer as variables and reference geometry that the parts
read live, so a hardpoint changed in the GUI or over RPC regenerates what
depends on it and the app says what no longer holds.

## What it builds on

The app pieces are in place: project variables every part resolves
(docs/variables/README.md), Frames, datums and paths on expressions and
datums on datums (docs/modeling/README.md#datums-on-datums), `set_mate {a?,
b?}` re-anchoring a mate in place and a variable edit's `regen` naming the
assemblies it broke (docs/assemblies/README.md), reference parts
(docs/modeling/derived.md#reference-parts), dependency keys so a moved node
rebuilds only what reads it (docs/modeling/README.md), and the skeleton
Frame gizmo with coordinate folding (docs/variables/README.md). The
pre-study (`generators/fs_ev/prestudy_skeleton.py`) is the corner this was
measured on. What is left is the generator: `generators/fs_ev/` still
replaces projects, and feature ids are what mates, routes and Derived
filters name, so a rebuilt skeleton would dangle every one.

## Shape of the fix

### The model

- **Project variables are the design.** One per coordinate of each
  hardpoint and frame node (`hp_f_lca_f_x`), each size and each layout
  number. Python's searches write them (`set_variable`, in a `batch`) and
  read them back before a check, so a GUI edit is the generator's input the
  next time it runs.
- **The skeleton is a part document**, `Skeleton`, in the car's project: a
  Frame per hardpoint and node on those variables, axes and planes on the
  Frames (pivot axes, axle planes, the ground), layout sketches and
  envelope bodies. It is a reference part, placed fixed at the
  identity in `Car` and in each sub-assembly that mates to it.
- **A part takes its shape from the variables**: its own Frames on the
  point's variables, a datum through two of them for an axis, its
  paths' points on expressions. What reads a point is found by
  `VisitExprs`, as today.
- **A part takes its place from the skeleton through a mate** to a
  skeleton Frame: a tab on a pickup's point and axis, a component on its
  mount frame. What hangs on it follows by fastened and holding mates to
  its own Frames, never by offsets from its origin. A weld between a tab
  placed by the skeleton and a tube shaped by the variables has both sides
  placed, so it is the check: a hardpoint moved off its tube answers
  `held_apart`.
- **What stays computed in Python is marked.** Geometry no app relation
  yet expresses (a hull plate, a searched damper twist, a roll centre) is
  written as before, and the skeleton builder records for each such part
  the variables it was built from, with their values
  (`scratch/fs_ev/skeleton.json`). `fs_skeleton.py --stale` lists the parts
  whose recorded values no longer match the project: the "did not follow"
  list, without an app feature.

### The generator writes into a project

`generators/fs_ev/fs_skeleton.py`: the names (`hp_<axle>_<point>`,
`node_<name>`), `sync(d, solution)` that sets variables and adds a missing
Frame but never deletes or recreates one (ids are what everything names),
`read(d)` that returns the project's values to the searches and checks,
the per-part record and `--stale`. A stage that used to start from
`new_project` opens the car's project and updates it; `--force` still
rebuilds an area from nothing, re-binding by Frame name. Existing mates
move onto skeleton Frames with `set_mate {a, b}`, so the relations,
motion studies and configurations that name them survive.

Each area then lands by itself and leaves the others baked:

1. **Suspension.** Pickups, rocker pivots, damper eyes and the ARB's
   points as skeleton Frames; wishbones, links and pushrods on the
   variables with `through` Frames for their axes; tabs and clevises mated
   to skeleton Frames and welded by joint mates; bearings and hardware
   fastened to the housings' Frames; uprights' clevis positions from the
   outboard Frames. The `motion_value` requirements (camber, bump steer,
   motion ratio) answer the new geometry by themselves; the roll centres
   and anti numbers stay Python's and read stale.
2. **Frame and tabs.** Nodes as skeleton Frames, member paths through
   them; the rules' templates and Percy as skeleton envelopes and layout
   sketches; the weld-on tabs of every system mated to skeleton Frames and
   held by joint mates to their tubes. A through member's end past its
   node is planned here if the conversion needs it.
3. **Systems and routes.** Each component on a skeleton mount Frame;
   routes already re-solve after the placements; keep-outs as skeleton
   envelopes the clearance requirements name.
4. **The rest.** The accumulator on a pack frame and its mount points,
   the wings' and bodywork's mounting points and section sketches, pedals
   and steering on their axes, the driver on the seat's Frames.

## Files

generators/fs_ev/fs_skeleton.py, fs_hardpoints.py, fs_suspension.py,
susp_hardware.py, stage_suspension.py, fs_frame.py, stage_frame.py,
fs_mount.py, stage_systems.py, fs_systems.py, stage_accumulator.py,
fs_aero.py, fs_bodywork.py, stage_controls.py, stage_car.py, build.py,
README.md; `generators/fs_ev/skeleton_follow.py` (below), grown from
`prestudy_skeleton.py`.

## Verification

- **Follow a hardpoint** (`generators/fs_ev/skeleton_follow.py`, grown
  from the pre-study's corner mode, run after every area): move each of a
  fixed set of points 5 mm by `set_variable`; every part the record says
  depends on it has a new digest or is on `--stale`'s list, no other part
  changed, every occurrence mated to a moved Frame moved without a
  `solve_assembly`, the call's own `regen` names anything it broke, joint
  mates off their tubes answer `held_apart`; set it back and every digest
  returns. The GUI path once per area: the same point through the
  Variables panel and dragged.
- **Receipts unchanged.** With no variable moved, each converted area's
  receipts (`suspension.json`'s requirements and motion values, the frame's
  rule checks and `check_frame`, the car's clash list, BOM and mass, the
  route clearances) equal the ones from before its conversion; the
  skeleton adds no BOM row, no mass and no clash.
- **Regeneration bounded.** A frame node moved answers in the time of its
  members and their copes, and an unread variable re-meshes nothing, on the
  converted car as on the pre-study's corner.
- The fs_ev generator, and `tools/ctest -L pygui -j1`.
