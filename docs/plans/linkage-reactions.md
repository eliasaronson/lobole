# Reactions through a linkage, as load cases

## Problem

A study of a part in a mechanism needs the forces its joints put on it.
The app knows the mechanism (occurrences, mates, the pose, each part's
mass) and can solve where it stands, but not what it carries: there are
no mate reaction forces. The one exception is a cam contact's force at a
speed (`check_followers`,
docs/assemblies/relations.md#contact-forces), which already answers in
the cam part's own frame so a study can load it.

So generators/fs_ev solves the statics by hand and types the answers in
as loads:

- `fs_frame_beam.corner_loads` (:71): the upright's equilibrium under a
  tyre force, seven unknowns (two wishbone leg tensions, the lower ball
  joint's three, the tie rod, the pushrod) from hardpoint coordinates at
  the static pose, then the rocker's and the wishbone's pivots; `on_tabs`
  moves each to the nearest tube with its offset moment and `add_load`
  puts a force and a moment at a point of the beam study.
- `susp_hardware.joint_loads` (:282): the largest force at each joint
  over the cases, for a bolt's double shear and a tab's bearing, printed
  in a receipt.
- `fs_accumulator.mount_loads` (:849) and `fs_frame_beam.bolt_group`
  (:268): a mass at its centre of gravity under 40 g / 40 g / 20 g shared
  over N bolts by least norm (forces sum to the load, moments to zero).

Each is a copy of geometry the document holds, taken at one pose, and
goes stale without saying so when a pickup moves.

## Shape of the fix

### 1. The statics of a posed assembly

`src/core/MateReactions.{h,cpp}`, pure: an assembly at a pose, loads in,
a wrench per mate out.

- **Bodies** are the solver's rigid clusters (docs/assemblies/solver.md#rigid-clusters): parts
  held together by fastened and joint mates are one body; the fixed
  cluster is ground. **Mates between clusters** carry what their type
  does not leave free (docs/assemblies/solver.md#mate-types): a ball
  three forces, a revolute five components, a slider five, a planar
  three, a fastened mate six.
- **Loads**: `force_n` and `moment_n_mm` at a point on an occurrence (a
  point as `motion_value` takes one: `point_mm` or an anchor),
  `gravity`, and `acceleration_g` [x, y, z], which puts each moving
  body's mass at its centre of gravity (`MassProps`) against it: the
  inertial cases a rule states.
- **What holds a free DOF.** A mechanism with a DOF left free carries no
  load along it. `hold: [{mate, path?}]` names the mates whose DOF is
  held for the case (the damper's slide, the rack's): their reaction
  along the DOF is reported as the force or torque that holds it. A
  relation (a gear, a rack) carries load between the mates it ties, by
  its ratio. A free DOF the loads do work on is refused, naming the mate
  and the generalised force on it.
- **The solve.** Six equations a body, the unknowns the mates' wrench
  components, assembled from the connector frames at the pose and solved
  in a rank-revealing way. A unique answer is `determinate`. Where the
  mates over-constrain (a wishbone on two revolutes, a pack on eight
  bolts) rigid statics cannot split the load: the answer is the
  least-norm one, the mates among which it is shared are listed
  (`shared_among`), and each such row says `indeterminate: true`. The
  residual of every body's balance is reported and bounded.
- **The answer**: per mate, the force and the moment at its connector
  origin in the assembly's frame, the same on each side in that side's
  part coordinates (`on_a`, `on_b`, opposite), its magnitude, and the
  held DOFs' forces; the applied total and the ground reactions' total,
  which must balance.

`mate_reactions {loads, gravity?, acceleration_g?, hold?, study?,
sample? | samples?}` (src/remote/RemoteAssembly.cpp) answers it where
the assembly stands, or at a motion study's sample(s): a load on a
moving part moves with it, and per mate the worst sample is named. It
changes nothing.

### 2. Reaction cases in the document

An assembly keeps named **reaction cases**, each the request above
(`add_reaction_case`, `set_reaction_case`, `remove_reaction_case`,
`list_reaction_cases`; format vNEXT, `reaction_cases`). They are solved
on demand and keyed by the assembly's input hash, as a motion run is.

- **A study load from a case.** `add_load {type: mate_reaction,
  assembly, reaction_case, mate, side?}` on a part study or a beam study
  of a part the mate touches. At the run it is the case's wrench on that
  part in its own frame: on a solid study a `remote` load on the mate's
  connector face (the force at the connector origin, its moment
  included); on a beam study a force and a moment at the connector
  origin, linked to the nearest member as `link: true` does. The study's
  input hash takes the case's and the assembly's, so a moved pickup makes
  the result stale. A mate with no face on that part, or a case that is
  refused, refuses the run naming it.
  `load_cases_from_reactions {study, assembly, cases, part}` adds one
  load case per reaction case with every mate of the part in it, which is
  what a frame under braking, cornering and bump asks for.
- **A requirement.** Measure kind `mate_reaction {document, case |
  cases, mate, quantity: force | shear | axial | moment | hold}`: the
  magnitude (or its component across or along the connector's axis) at
  one mate, the largest over the cases, in N or N·mm. A bolt's allowable
  is the bound's expression. An indeterminate row is evidence, and the
  finding says the split is least-norm.

### 3. A load shared over points

A beam study load `spread {point_mm, force_n, moment_n_mm?, points_mm}`:
the wrench at the point carried to the points by forces alone, least
norm (their sum the force, their moments about the point the moment),
each landing on its nearest member as a point load does. It is the bolt
group both Python functions solve, as one load a variable can move.

### 4. The Model panel and the car

The assembly's Model panel lists reaction cases with their balance and
any indeterminate mates; selecting a case draws each mate's force as an
arrow at its connector, with the overlay the study loads use.

fs_ev: the corner's cases become reaction cases on the suspension
assembly with the damper held, the frame's car cases
`load_cases_from_reactions`, the bolt and tab checks `mate_reaction`
requirements, the accumulator's and the TSAC tabs' loads `spread` loads
or an `acceleration_g` case; `corner_loads`, `joint_loads`,
`mount_loads` and `bolt_group` go.

Not here: springs and dampers as elements with a rate (a held DOF stands
in; docs/roadmap.md "Springs"), friction, dynamics beyond a stated
acceleration, a fastener's property class and preload, and reactions
across the bonded interface of an assembly FEM study (that study's own
`reactions` answer those).

## Files

1. src/core/MateReactions.{h,cpp} (new), src/core/AssemblySolve.{h,cpp}
   (the clusters and connector frames it reads), src/core/Occurrence.
   {h,cpp} (`ReactionCase`).
2. src/remote/RemoteAssembly.cpp, RemoteSimulation.cpp, RemoteBeam.cpp,
   RemoteRequirements.cpp; `MethodDoc` rows with units
   (`force_n`, `moment_n_mm`, `acceleration_g`); the regenerated RPC
   surface; python/lobole/sdk.py.
3. src/core/fem/FemStudy.{h,cpp}, SimStudy.{h,cpp}, FemInputKey.cpp,
   FemBeamStudy.{h,cpp} (the load types and their resolution at the
   run), src/core/Requirements.{h,cpp}.
4. src/core/io/SerializeAssembly.cpp, SerializeStudies.cpp,
   SerializationInternal.h, docs/versioning/format.md, vNEXT goldens.
5. src/ui/OccurrencePanel.cpp, SceneOverlays.cpp.
6. generators/fs_ev/fs_frame_beam.py, susp_hardware.py,
   fs_accumulator.py, stage_suspension.py, stage_frame.py.
7. docs/assemblies/README.md, docs/simulation/README.md,
   docs/requirements/README.md, docs/roadmap.md.

## Verification

Through the pipeline, not against the formula:

- A lever on a revolute with a held end: the pin's reaction and the
  holding force against the closed form; the applied and ground totals
  balance to 1e-9 of the load.
- A four-bar with its crank held: the holding torque times a small crank
  step equals the load's work over the same step, read from two solved
  poses (virtual work), at every sample of a study.
- A two-force link's reaction lies along the link; a ball carries no
  moment; a slider none along its slide.
- A double wishbone with ball joints at the upright: the seven member
  forces against `corner_loads` on the same hardpoints, for each tyre
  case.
- A free DOF under load is refused naming the mate; a plate on four
  fastened mates answers `indeterminate` with the four listed, its
  forces summing to the load.
- `acceleration_g` on a block: reactions equal mass x g x the vector, at
  the lever arms its centre of gravity gives.
- A `mate_reaction` load on a part study: the study's own support
  reactions (`reaction_total`) balance the mate's wrench, and a beam
  study's too; moving the pickup variable makes both stale and the rerun
  balances again.
- `spread`: the point forces' sum and moment; against `bolt_group`'s
  numbers.
- vNEXT goldens round-trip; `refused_calls_smoke`; `rpc_units_gate`.
- `tools/test-fast.sh`, `tools/ctest -L 'solver|assembly|fem'`, the GUI
  suite for the panel and the overlay.
