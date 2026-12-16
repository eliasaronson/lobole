# Exporting an assembly to MuJoCo (MJCF) and URDF

## Problem

A motion study is kinematic, and the assemblies doc lists what that leaves
out (docs/assemblies/README.md#not-built; the roadmap's "A spring's force
in the motion, beyond statics"): no spring accelerates a mass, a damper
acts only through a speed the caller states, a follower does not fall (the
woodcutter's axe lands 58 ms early in its film), and there is no impact or
friction. MuJoCo does all of it, so exporting to it gives the app those
dynamics without building them. MJCF and URDF are also what robot
simulators and RL read; URDF reaches furthest (ROS, Gazebo, Isaac,
PyBullet, MuJoCo itself) but holds only a tree. A track simulation of the
FS car would build on this.

## Shape of the fix

One mapping, `sim::Model`, built from the solved assembly: bodies, joints,
loop closures, couplings, tendons, actuators, contact exclusions and
`not_mapped`. Two writers emit it. Everything is SI -- metres, kilograms,
seconds, radians (`<compiler angle="radian" autolimits="true"/>`) -- Z up,
gravity `0 0 -9.81`, as the app's world is.

**The body tree.** The nodes are `assembly::Flatten`'s visible,
non-suppressed leaves, the set `export_step` writes, each with the
geometry it has IN the assembly: a leaf an assembly cut reaches (a pushed
cut's `pastPlaneMm`, `through_all_both`) is Flatten's cut copy, keyed by
`cutKey` as export_step keys its products, so a mesh is never the part as
designed where the assembly cut it. Flexible placements are read through
`assembly::ExpandFlexible`, the copy the solver itself runs on: a moving
inner occurrence is a node of its own and its mates, relations and
configuration holds are edges like the top's, named back by path in the
answer; what does not move folds into the placement. Leaves that cannot
move against each other merge into one body: those joined by a fastened
mate (a fastener mate included) or a joint mate (weld, braze, bond,
press, clamp, clip), a rider (`attachedTo`) and what it rides, the
leaves of a rigid sub-assembly placement, and a spring's or route's own
part (into the body at its end a; visual only, since that geometry bends
with the motion). Grounded occurrences (`fixed`) merge into the world
body. A body reached by no chain of mates from a grounded one is refused,
naming it, unless `floating: true` gives each such component's root a
free joint (a vehicle, a walking robot); with nothing grounded at all the
refusal says the same.

The export reads the assembly as last solved, so a solve that left an
error -- a mate, a relation, or one inside a flexible placement
(`assembly::SolveErrorsOf`, `errors[]`) -- is refused, naming it: the
pose the model starts from would not satisfy its own constraints.

A spanning tree grows from the world body over the remaining mates,
taking first the mates that cannot close a loop (sliders, cylindricals,
planars) and every mate a relation or a study driver names. The rest
close loops as MJCF equalities: a ball as a `connect` at its centre, a
revolute as two `connect`s on its axis (at its origin and a body diagonal
along it). A loop only a slider, cylindrical or planar could close is
refused, naming the mate: an open loop is a mechanism with the wrong
freedom. A second mate between bodies already joined is redundant; it is
written as an equality and listed. URDF holds no loop, so its answer lists
each loop-closing mate as "not held: URDF is a tree".

**Mates to joints.** A joint sits at connector a's frame, in the child
body, its axis a's Z; where a's side is the child the axis is reversed, so
the joint's coordinate is still the mate's value. MJCF writes `ref` = the
mate's value at export, so `qpos` reads the mate's own value; URDF has no
`ref`, so its child frame is placed at mate value 0.

| mate | MJCF | URDF |
|---|---|---|
| revolute | hinge (its fixed `offset` placed) | revolute; continuous when unranged |
| slider | slide | prismatic |
| cylindrical | hinge + slide | revolute + prismatic via a massless link |
| ball | ball | three revolutes via two massless links |
| planar | slide + slide + hinge (+ a Z slide when its gap is ranged) | planar; as cylindrical's chain when a value is ranged |

Ranges (`RangedValuesFor`) become `range` (URDF `<limit>`). A ball's cone
becomes the ball's `range`, which MuJoCo applies to the whole rotation,
not the tilt: the answer says so. An unranged mate is written unlimited,
and the answer names it with the hint that `mate_range` finds its stop.
The six mate types are all of `MateType`; fastened and joint mates merge,
so no mate type is left without a mapping. A planar mate's joints in MJCF
follow `MateAdjustFor`'s order (translate in a's plane, then turn), and
on the side where a is the child, turn first and translate in the turned
frame. URDF writes a planar mate always as the chain of two prismatics
and a revolute through massless links, since MuJoCo's URDF reader does
not take `planar`. A configuration's hold on a mate
(`MateOverrideFor`) and a motion study's holds become equalities pinning
the joint.

**Inertia.** A merged body takes `assembly::MassProperties`'
`OccurrenceMass` rows of its leaves and its mass items (`on` rides the
body holding its occurrence, `at` goes to the world body, `spread` is in
the rows' factor already), combined by `InertiaAbout` at the body's centre
and rotated into its frame. Written explicitly, `<inertial pos mass
fullinertia>` (URDF `ixx..izz`), so MuJoCo never infers them from meshes;
g to kg, g mm² to kg m². A moving body of unknown or zero mass is refused,
naming the leaves (mass_properties' `unknown`).

**Springs, dampers and couplings.** A linear spring is a spatial tendon
between sites at its resolved ends (`endLocalA/B`): `stiffness` its rate,
`springlength` its free length plus preload/rate. A damper is a tendon
with `damping` (and a `range` from `maxLengthMm`); a torsion spring is
`stiffness` and `springref` on its mate's hinge. A force-table spring is
not linear, so it is left out and named. Gear, rack, screw, chain, worm
and linear relations become `<equality joint polycoef="0 ratio 0 0 0">`
-- MuJoCo reads the polynomial about qpos0, which is the export pose, so
the phase is already held by where the joints start; linear_n,
epicyclic, planet and sum (a sum is linear_n's equation read one way) a
fixed tendon over their terms held by a tendon equality. A sum drives
forward only in the app; MuJoCo holds the same equation both ways, which
is what the mechanism (a differential) does. Every unit is converted:
mm per radian to m per radian, an offset term's coefficient by 1000.
Cam, contact, intermittent (Geneva), freewheel, click and table_2d (a
function of two inputs read from a grid) have no equivalent: each is
left out and named, saying the pair still collides as its hulls do. A
relation whose mate has no joint (it closes a loop) is left out and
named. URDF holds the ratio relations as `<mimic>` and lists every
spring, tendon and relation over several mates.

**Geometry.** Visual meshes are each part body's tessellation, once per
product, binary STL in metres in `<stem>_meshes/` beside the file, the
deflection defaulting as export_3mf's; a mesh body is its own triangles;
`rgba` from the part's appearance. `collision`:
- `hull` (default): one geom per part body, which MuJoCo collides as its
  convex hull -- approximate, and the answer names the bodies whose hull
  departs most from them by volume (`hull::Compute3D` against the mesh).
- `none`: visuals only.

Any other word is refused naming these two -- `decompose` included: a
convex decomposition would need a program the app does not ship, and the
app takes no new dependency for this.

Mated neighbours are excluded from colliding (`<contact><exclude>`;
MuJoCo already filters parent and child): a pin in its bore touches by
design. URDF has no exclusion, so the answer leaves it to the reader's
adjacency filter. Friction is MuJoCo's default -- the materials carry
none -- and the answer says so.

**Drivers to actuators.** Each motion study's driven DOF gets one
actuator (`drivers: "position" | "velocity" | "none"`, default position):
`ctrlrange` the study's from/to, gains from the driven subtree's inertia
about the joint, critically damped at a natural period of 50 timesteps.
The timestep is a twentieth of the stiffest spring's period over the mass
it moves, else MuJoCo's own default; `timestep_s` overrides it and the
answer says which applied. A study's holds become equalities pinning the
joint. URDF has no actuators (transmissions are ROS's): drivers listed.

**RPCs and the dialog.** `export_mjcf {path, collision?, floating?,
drivers?, deflection_mm?, timestep_s?}` and `export_urdf {path,
collision?, floating?, deflection_mm?}`, in RemoteProject's io group,
NotInBatch; both need an assembly tab and refuse a part. The answer: the
files written; counts of bodies, joints, equalities, tendons, actuators;
`merged` (each body's occurrences); the timestep and its source; and
`not_mapped`: [{kind, id, path, name, why}], a row for everything left
out or approximated. Every refusal comes before the first file: an unknown
`collision` or `drivers` word, a loop only a slider closes, an unknown
mass, nothing grounded, a solve error, an unwritable path. Both RPCs are
reached through `rpc()`; the MCP tool list does not grow. File > Export
gains "MuJoCo (*.xml, *.mjcf)" and "URDF (*.urdf)" on an assembly; the
status line says how many items were not mapped.

## Later: simulate in the app

A `simulate` RPC would run MuJoCo on this model through its C API (an
optional dependency, as CAM is) for a stated time and bring the trajectory
back as a motion study's samples, to be played, filmed
(`export_motion_video`) and clash-checked like a kinematic run. It is not
part of this build; this plan only keeps `sim::Model` apart from the
writers so that RPC can build the MuJoCo model from it directly.

## Files

- New: src/core/io/SimModel.{h,cpp} (the mapping; pure, no OCC),
  MjcfWriter.{h,cpp}, UrdfWriter.{h,cpp}; src/ui/SimExport.{h,cpp}
  (ExpandFlexible, Flatten, MassProperties, tessellation, hulls: the one
  helper the RPC and the dialog call, as ThreeMfExport is).
- Changed: src/remote/RemoteProject.cpp, src/remote/results/ProjectResults.h,
  src/ui/FileDialogs.cpp, src/ui/StepExport.h (its body list shared),
  rpc.py and rpc-surface.json, the CMake source lists.
- No new dependency. The app writes XML and links no MuJoCo. The python
  `mujoco` package checks the files: tools/nightly-suites.sh builds it
  from the shell's nixpkgs (`python3.withPackages (ps: [ps.mujoco])`) and
  hands its site-packages to the suite as `LOBOLE_MUJOCO_SITE`; shell.nix,
  merges, other worktrees and CI never pay for it.
- Tests: tests/test_sim_export.cpp, tests/mjcf_export_smoke.py, a row in
  refused_calls_smoke, tests/CMakeLists.txt.
- Docs: docs/interchange/README.md (an "Exporting MJCF and URDF" section,
  its RPCs and tests), docs/assemblies/README.md#not-built and
  docs/roadmap.md (dynamics now through MuJoCo). No format change.

## Verification

`tests/test_sim_export.cpp` (`[interchange]`), without MuJoCo: fastened
and joint mates merge and a rigid sub-assembly is one body; the tree takes
the slider and closes the loop on the revolute; a slider-only loop is
refused; a merged body's inertia equals mass_properties' for its leaves,
in SI; every relation kind lands in an equality or in `not_mapped`.

`tests/mjcf_export_smoke.py` drives a headless instance and loads each
export with the python `mujoco` package (from `LOBOLE_MUJOCO_SITE`, or
already importable); where `import mujoco` fails it exits 77
(SKIP_RETURN_CODE) saying so. The cheap physics cases below are that
test; the woodcutter case builds a generator and is its own test,
labelled `slow`, so only the nightly run pays for it.
- **Pendulum:** a bar on a grounded revolute released at 2°; the period
  from its zero crossings within 0.5 % of 2π√(I_pivot / (m g d)), I and d
  from mass_properties.
- **Four-bar** (assembly_loops_smoke's `four_bar`): the crank driven
  slowly by its velocity actuator, gravity off; a coupler site's path
  within 0.2 % of a link length of the app's traced point over the study.
- **Spring-mass:** a slider carrying a mass on a spring and a damper, and
  a hinge with a torsion spring and an offset mass, under gravity, each
  settles at `spring_equilibrium`'s value within 0.05 mm or 0.05°.
- **Gear:** qvel's ratio across a gear relation is its ratio, and an
  epicyclic's three speeds satisfy Willis, within 1e-4.
- **URDF:** the pendulum's and the four-bar's exports load in MuJoCo
  (the four-bar's listing its loop-closing mate); the pendulum's period
  matches the MJCF one.
- **A real assembly:** the woodcutter (generators/woodcutter) exported
  with `hull` and stepped 2 s at its study's drive: no NaN, no MuJoCo
  instability warning, bounded energy; `not_mapped` names its cam and
  contact relations.

Each refusal leaves no file. The `[docs]` test and `rpc_units_gate`
(`deflection_mm`, `timestep_s`) pass.
