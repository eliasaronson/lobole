# Contact beyond a disc cam

The `contact` relation ([relations.md](../assemblies/relations.md#contact))
solves a follower from its cam's shape only for a disc: the cam turns about
mate a's axis, the follower slides or turns in that plane, its guide and the
cam's axle are rigid to each other, and the follower is a rigid part
approached from clear. Three mechanisms every cam drive has are refused or
wrong today: a roller that spins on its own pin, a follower driven by
another follower, and a cam whose follower rides in a groove (barrel and
face cams).

## 1. A roller on its own pin

**Model.** `roller: <mate id>` on a contact relation names the revolute (or
cylindrical) mate the roller turns on, between the follower and the roller.
The roller is then the body that touches: its section must be round about
the pin (its support function constant to the contact tolerance, else
refused naming the out-of-round), and the pin's axis parallel to the cam's.
The contact is solved with the roller at its pin's zero; its round shape
makes that the contact at any spin.

The roller **rolls without slip** while it touches: the honest kinematics of
a loaded roller, and the one the cam is designed for. In the cam's frame a
disc rolling on a curve turns by ds/R + dψ (s the arc length along the cam
at the contact, ψ the normal's angle), so in the plane frame its absolute
angle is ψ_plane + s/R, and the pin's value is that less the follower's own
turn, in the pin's sense. Over a drop the roller is off the cam and is held
(no friction is modelled, and an angle reported free would be a guess).
Skid at light load is not modelled. The law is a table over one turn of a
(the integral of dψ + ds/R between exact touches, Hermite with the exact
derivative), plus a per-turn advance, so a cam past 360° keeps rolling it.
`roller_phase` (stored) makes adding the relation move nothing.

**Solve.** The contact relation drives two nodes: b, and the pin's rotation.
Propagation sets the pin with b; a loop gets a second value row when the pin
is in it; the residual check covers both.

## 2. A follower driven by another follower

**Model.** Mate a may be any DOF that moves the cam: a turn (as now) or a
slide (the cam translates). The cam's travel is the table's domain: a whole
turn for a cam that turns freely; the range of the contact relation that
drives mate a when one does (a rocker's swing); else mate a's limits; a
slide with none of these is refused, naming them. Out of the domain the
follower is solved exactly, without the table.

**Order and loops.** Models build in dependency order (a chained relation
after the one driving its cam). A follower that reaches its own cam through
relations (forward-only edges for cam, contact and intermittent relations,
both ways for the others) is a cycle: refused on every relation in it,
naming the chain of relation ids.

## 3. Barrel and face cams

**Grooves.** A follower captive between two walls: along its path, the
free intervals (where it overlaps nothing) are found by sweeping the
vertex–segment events with each crossing's sense (material side from the
outline's winding); one bounded on both sides is a groove's. At
`add_relation` a slide follower standing in one is captive: the pose is
stored (`groove {a_deg, b_mm}`), the table is built by continuation from it
(the pocket nearest the previous node's), and the contact is the wall in
`toward`'s sense. The play (the pocket's length) is reported. A groove
narrower than the follower is refused at the angle it pinches.

**Face cam**: a groove on a face, follower radial: the planar case with a
captive follower.

**Barrel cam**: cam turns about Z, follower slides along Z. Both bodies are
cut by the cylinder at the middle of the radial width they share and the
cut unrolled (u = Rθ, z); the cam then translates in u by R·a, periodic in
2πR (outlines repeated a period either side). Contact points and normals map
back to 3D for the follower check, the clash check and reactions.

## What reads it

- Motion studies: through the solve; the clash check's cuts across the
  width (`follower::Levels`, `AcrossWidth`) use the cam's pose (turn or
  shift) and, for a barrel, cylinders at several radii.
- Reactions: `mate_reactions` carries each contact as a compressive normal
  force between cam and follower at the contact (one unknown), so the
  bearings take the side load; a pull is reported, not hidden. The roller's
  pin carries no torque (the normal runs through its centre).
- `check_followers`: per relation, with the cam's pose generalised.

## Files

`src/core/ContactFollower.{h,cpp}` (outlines, motion, pockets, unrolling,
roll law, chaining domain), `src/core/AssemblySolve.cpp` (order, cycle,
second output), `src/core/Occurrence.h` + `src/core/io/SerializeAssembly.cpp`
(`roller`, `roller_phase`, `groove`; vNEXT), `src/remote/RemoteAssembly.cpp`
(add/set/list rows), `src/core/FollowerCheck.cpp`, `src/core/MotionStudy.cpp`,
`src/core/MateReactions.cpp`, `src/remote/RemoteMotion.cpp`.

## Verification

- Roller: an eccentric under a roller on a pin; the pin's angle against
  the closed form (the contact's arc length on the eccentric / roller
  radius + the normal's turn), at random angles and after several turns.
- Chain: a cam drives a rocker whose arm drives a slider; the slider
  against the composed closed form; a cycle refused naming both relations.
- Barrel and face: cams built from a cycloidal rise–dwell–return law with a
  ball (barrel) or pin (face) swept along the pitch curve, groove play
  0.02 mm; over a full turn the follower against the law within a stated
  tolerance, through `assembly::Solve`.
- Reactions: a vertical follower under its weight: the contact force equals
  the weight over cos(pressure angle) and the cam's bearing takes the side
  load.
