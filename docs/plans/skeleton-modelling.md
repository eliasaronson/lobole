# Skeleton modelling: the frame, the systems and the rest

## Problem

The suspension of `generators/fs_ev/` is a top-down model: its
hardpoints are project variables, the `Skeleton` part's Frames stand on
them, its parts take their shape from them and its frame tabs their place
(generators/fs_ev/README.md#the-skeleton). The rest of the car is still a
baked result: the frame's nodes are literals in `fs_frame.py`'s `Graph`,
every system's tab and component stands where a Python search put it, and
the pack, the wings and the bodywork the same. A frame node moved in the
app moves nothing, and a suspension pickup moved off its tube leaves the
frame where it was.

## Shape of the fix

The machinery is `generators/fs_ev/fs_skeleton.py` and stays: `sync`
(variables in one batch, a missing Frame added, never one recreated),
`read`, `Anchors` (a part's own Frames on the points and every placement
rigid with the nearest), `Record` and `--stale`, `--pull` into
`skeleton_moves.json`. Each area below adds its points to it, lands by
itself and leaves the others baked.

2. **Frame and tabs.** Nodes as variables `node_<name>_<x|y|z>` and
   Skeleton Frames (explicit: a node has no neighbour that turns it).
   `chassis_frame.Frame.build` sends its paths and pipes in one batch;
   the paths' points become `{frame}` points on node anchors in the frame
   part (a member's end on its node, a capped or drawn-long end and a
   bend's corner rigid with the nearest node), added in a batch before
   it, so the copes, which are features on the pipes, follow by
   themselves. `fs_frame.design` reads the node variables back before
   `check_rules` and the beam study. The rules' templates and Percy as
   reference bodies on node Frames. Each system's weld-on tab
   (`fs_systems`' tabs, the accumulator's four, the body panels') carries
   a Frame where the Skeleton's Frame of its node or of a point on its
   tube stands and is fastened to it, its weld to the tube then the check
   (a node moved off the tab answers `held_apart`). The suspension's tabs
   are on the Skeleton already: their welds to the frame become the check
   of a pickup against its tube.
3. **Systems and routes.** Each component on a Skeleton mount Frame
   (`fs_systems.Design`'s placements as `mount_<name>` variables); routes
   already re-solve after the placements; keep-outs as reference bodies
   the clearance requirements name.
4. **The rest.** The accumulator on a pack Frame and its mount points, the
   wings' and bodywork's mounting points and section sketches, pedals and
   steering on their axes, the driver on the seat's Frames.

What the suspension taught, for every area:

- **Add an area's Frames to the Skeleton before it builds or reports
  anything.** A reported row that declared an assembly placing the
  Skeleton went stale when a later Frame was added to the Skeleton.
- **A row a stage computes from the points declares the variables it
  read** (`fs_rules.publish_numbers`, `inputs: {variables}`), so a moved
  point turns exactly it stale. An `expression` requirement on a variable
  Python wrote never reads stale.
- **The stages keep starting from a new project.** Their builds are
  deterministic, so the ids the mates and Derived filters name are the
  same on every rebuild, and a GUI edit comes back through `--pull` into a
  file the pipeline hashes. A stage that opened and updated the car's
  project would make its own saved output its input.
- **Every stage imports `fs_suspension`** (fs_frame, corner_wheel), so an
  edit to it reruns the whole pipeline (the frame, the accumulator and
  aero come back `rebuilt, unchanged`): batch an area's edits to it.

## Files

generators/fs_ev/fs_skeleton.py, fs_frame.py, stage_frame.py,
generators/chassis/chassis_frame.py, fs_templates.py, fs_mount.py,
fs_car_mount.py, stage_systems.py, fs_systems.py, stage_accumulator.py,
fs_accumulator.py, fs_aero.py, fs_bodywork.py, stage_controls.py,
fs_controls.py, stage_car_parts.py, skeleton_follow.py (its `POINTS`),
README.md.

## Verification

Per area, as the suspension's (generators/fs_ev/README.md#the-skeleton):

- **Follow a point** with `skeleton_follow.py` on the built car, the
  area's points added to its set: every part the record says reads a
  moved variable has a new input hash or is on `--stale`'s list, no other
  part changed, every occurrence on a moved Skeleton Frame moved without a
  solve, the edit's answer names the rows it turned stale, joint mates
  off their tubes answer `held_apart` (`--solve`), and set back every
  part's hash and every placement returns. Once through the Variables
  panel (`skeleton_follow.py gui`). A drag of a Skeleton Frame's gizmo
  needs the Frame's point on the screen, which no RPC answers yet (one
  that projects a world point through the viewport camera would do);
  until then the drag is the GUI suite's
  (`properties/assembly_ref_frame_triad_pick_and_drag_moves_mate`).
- **Receipts unchanged** with no variable moved: the area's receipts, the
  rules report's totals, the car's clash list, BOM and mass; the skeleton
  adds no BOM row, no mass and no clash.
- **Regeneration bounded.** A frame node moved answers in the time of its
  members and their copes, and an unread variable re-meshes nothing.
- The fs_ev generator, and `tools/ctest -L pygui -j1`.
