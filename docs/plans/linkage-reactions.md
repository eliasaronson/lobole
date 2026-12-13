# Reactions through a linkage, as load cases

## Problem

`mate_reactions` (docs/assemblies/README.md#mate-reactions) answers what
each mate of a posed assembly carries under stated loads, gravity and an
acceleration, where it stands or at a motion study's samples. Nothing in
the document keeps such a case, and nothing reads one: a part study, a
beam study and a requirement still take their loads typed in by hand.

So generators/fs_ev still solves the statics by hand and types the answers
in as loads:

- `fs_frame_beam.corner_loads`: the upright's equilibrium under a tyre
  force, then the rocker's and the wishbone's pivots; `on_tabs` moves each
  to the nearest tube with its offset moment and `add_load` puts a force
  and a moment at a point of the beam study.
- `susp_hardware.joint_loads`: the largest force at each joint over the
  cases, for a bolt's double shear and a tab's bearing, printed in a
  receipt.
- `fs_accumulator.mount_loads` and `fs_frame_beam.bolt_group`: a mass at
  its centre of gravity under 40 g / 40 g / 20 g shared over N bolts by
  least norm (forces sum to the load, moments to zero).

Each is a copy of geometry the document holds, taken at one pose, and goes
stale without saying so when a pickup moves.

## Shape of the fix

### 1. Reaction cases in the document

An assembly keeps named **reaction cases**, each a `mate_reactions` request
(`reactions::Request`, which `ParseRequest`/`RequestJson` already read and
write) with a name and an optional `{study, sample}` pose
(`add_reaction_case`, `set_reaction_case`, `remove_reaction_case`,
`list_reaction_cases`; format vNEXT, `reaction_cases`). They are solved on
demand and keyed by the assembly's input hash
(`motion::AssemblyInputKey`), as a motion run is. `mate_reactions` takes
`case` in place of the request's keys.

- **A study load from a case.** `add_load {type: mate_reaction, assembly,
  reaction_case, mate, side?}` on a part study or a beam study of a part
  the mate touches. At the run it is the case's wrench on that part in its
  own frame (`on_a`/`on_b`, which are already in the part as modelled): on
  a solid study a `remote` load on the mate's connector face (the force at
  the joint point, its moment included); on a beam study a force and a
  moment at the joint point, linked to the nearest member as `link: true`
  does. `fem::StudyInputKey` reads only the part document today, so the
  load needs a resolver beside `StudySiblings` that hands it the case's
  solved wrench and the assembly's input hash: a moved pickup then makes
  the result stale. A mate with no face on that part, or a case that is
  refused, refuses the run naming it.
  `load_cases_from_reactions {study, assembly, cases, part}` adds one load
  case per reaction case with every mate of the part in it.
- **A requirement.** Measure kind `mate_reaction {document, case | cases,
  mate, quantity: force | shear | axial | moment | hold}`: the magnitude
  (or `shear_n`/`axial_n`/`bending_n_mm`/`held`, as the RPC answers them)
  at one mate, the largest over the cases, in N or N·mm. A bolt's
  allowable is the bound's expression. An indeterminate row is evidence,
  and the finding says the split is least-norm. Its detail is a struct in
  `results/RequirementRowResults.h` with its reader in `kDetailKinds`.

### 2. A load shared over points

A beam study load `spread {point_mm, force_n, moment_n_mm?, points_mm}`:
the wrench at the point carried to the points by forces alone, least norm
(their sum the force, their moments about the point the moment), each
landing on its nearest member as a point load does. It is the bolt group
both Python functions solve, as one load a variable can move.

### 3. The Model panel and the car

The assembly's Model panel lists reaction cases with their balance and any
indeterminate mates; selecting a case draws each mate's force as an arrow
at its joint point, with the overlay the study loads use.

fs_ev: the corner's cases become reaction cases on the suspension assembly
with the damper held, the frame's car cases `load_cases_from_reactions`,
the bolt and tab checks `mate_reaction` requirements, the accumulator's
and the TSAC tabs' loads `spread` loads or an `acceleration_g` case;
`corner_loads`, `joint_loads`, `mount_loads` and `bolt_group` go.

Not here: springs and dampers as elements with a rate, friction, dynamics
beyond a stated acceleration, reactions inside a flexible placement or
through a cam or contact relation, a gear mesh's separating force, a
fastener's property class and preload, and reactions across the bonded
interface of an assembly FEM study (that study's own `reactions` answer
those).

## Files

1. src/core/Occurrence.{h,cpp} (`ReactionCase`), src/core/MateReactions.
   {h,cpp} (a case solved).
2. src/remote/RemoteReactions.cpp (the case verbs), RemoteSimulation.cpp,
   RemoteBeam.cpp, RemoteRequirements.cpp, RemoteRequirementDetail.cpp;
   `MethodDoc` rows with units; the regenerated RPC surface;
   python/lobole/sdk.py.
3. src/core/fem/FemStudy.{h,cpp}, SimStudy.{h,cpp}, FemInputKey.cpp,
   FemBeamStudy.{h,cpp} (the load types and their resolution at the run),
   src/core/Requirements.{h,cpp}.
4. src/core/io/SerializeAssembly.cpp, SerializeStudies.cpp,
   SerializationInternal.h, docs/versioning/format.md, vNEXT goldens.
5. src/ui/OccurrencePanel.cpp, SceneOverlays.cpp.
6. generators/fs_ev/fs_frame_beam.py, susp_hardware.py,
   fs_accumulator.py, stage_suspension.py, stage_frame.py.
7. docs/assemblies/README.md, docs/simulation/README.md,
   docs/requirements/README.md, docs/roadmap.md.

## Verification

- A `mate_reaction` load on a part study: the study's own support
  reactions (`reaction_total`) balance the mate's wrench, and a beam
  study's too; moving the pickup variable makes both stale and the rerun
  balances again.
- A `mate_reaction` requirement on the lever of
  tests/test_mate_reactions.cpp: its value is the pin's force, the worst
  of two cases, and a moved pickup makes the evidence stale.
- `spread`: the point forces' sum and moment; against `bolt_group`'s
  numbers.
- vNEXT goldens round-trip; `refused_calls_smoke`; `rpc_units_gate`;
  the requirement detail read back for every shape it answers.
- `tools/test-fast.sh`, `tools/ctest -L 'assembly|fem|reactions'`, the GUI
  suite for the panel and the overlay.
