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
non-suppressed leaves, the set `export_step` writes. Leaves that cannot
move against each other merge into one body: those joined by a fastened
or a joint mate, the leaves of a rigid sub-assembly placement, and a
spring's or route's own part (into the body at its end a). A flexible
placement's inner mates are edges like the top's own (by path, as
`Relation::mateAPath` reads them). Grounded occurrences (`fixed`) merge
into the world body; with none grounded the call is refused unless
`floating: true` gives the root a free joint (a vehicle, a walking robot).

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
Fastened and joint mates merge; no mate type is left without a mapping.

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
and linear relations become `<equality joint polycoef="phase ratio 0 0
0">`; linear_n, epicyclic and planet a fixed tendon over their terms held
by a tendon equality. Cam, contact, intermittent (Geneva), freewheel,
click and the coming two-input relation have no equivalent: each is left
out and named, and under `collision: "decompose"` the row adds that the
pair still collides as real geometry. URDF holds the ratio relations as
`<mimic>` and lists every spring and tendon.

**Geometry.** Visual meshes are each part body's tessellation, once per
product, binary STL in metres in `<stem>_meshes/` beside the file, the
deflection defaulting as export_3mf's; a mesh body is its own triangles;
`rgba` from the part's appearance. `collision`:
- `hull` (default): one geom per part body, which MuJoCo collides as its
  convex hull -- approximate, and the answer names the bodies whose hull
  departs most from them by volume.
- `decompose`: convex pieces from CoACD (`coacd` on PATH), else V-HACD
  (`TestVHACD`), run as external programs as ffmpeg is, never vendored;
  refused naming both when neither is found. `ping`'s features say which.
- `none`: visuals only.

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
`not_mapped`: [{kind, id, name, why}], a row for everything left out or
approximated. Every refusal comes before the first file: an unknown
`collision` or `drivers` word, a loop only a slider closes, an unknown
mass, nothing grounded, no decomposer, an unwritable path. File > Export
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
  (placements, Flatten, MassProperties, tessellation, the decomposer run:
  the one helper the RPC and the dialog call, as ThreeMfExport is).
- Changed: src/remote/RemoteProject.cpp, src/remote/results/ProjectResults.h,
  src/ui/FileDialogs.cpp, `ping`'s features, rpc.py and rpc-surface.json,
  the CMake source lists.
- shell.nix: `ps.mujoco` in its python, `urdfdom` (check_urdf).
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
export with the python `mujoco` package (nixpkgs, through shell.nix; the
Ubuntu CI job pip-installs it); where `import mujoco` fails it exits 77
(SKIP_RETURN_CODE) saying so.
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
- **URDF:** the pendulum's and the four-bar's exports pass `check_urdf`
  and load in MuJoCo (the four-bar's listing its loop-closing mate); the
  pendulum's period matches the MJCF one.
- **A real assembly:** the woodcutter (generators/woodcutter) exported
  with `hull` and stepped 2 s at its study's drive: no NaN, no MuJoCo
  instability warning, bounded energy; `not_mapped` names its cam and
  contact relations. With a decomposer installed the axe's fall time is
  printed beside `check_followers`' 108 ms -- a reading, not a gate.

Each refusal leaves no file. The `[docs]` test and `rpc_units_gate`
(`deflection_mm`, `timestep_s`) pass.
