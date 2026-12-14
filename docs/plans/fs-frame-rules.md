# The FS EV's frame: the rules no row checks

The frame in `generators/fs_ev/` ([its README](../../generators/fs_ev/README.md#the-frame))
carries its tube sizes, hoops, bracing, joints and harness anchors as
rows. This plan adds the frame rules that are not rows, models the joints
the hand calculation already credits, and settles what the steel's grade
asks of the team.

## The problem

- **Four frame rules have no row:**
  - T 3.2.6: a bent or multi-piece primary-structure member (not a roll
    hoop) needs a support tube of the same size, attached at the point of
    greatest deviation from its chord, ending at a primary-structure
    node, within 30 deg of the bent member's plane;
  - T 3.8.7: items attached to the main hoop or its braces that extend
    outside the RPE need extra bracing (the TSAL's arm, the side
    shutdown buttons' tabs, the head restraint's, the switch panel's);
  - T 4.4.1: a chassis member alongside the driver at neck height, with
    a tube or sheet that stops the shoulders passing under it;
  - T 3.8.6: one 4.5 mm inspection hole in a non-critical straight of
    each hoop, the tube unobstructed over 180 deg there.
- **T 4.2.3 is read as a clearance.** The rule asks that the driver's
  feet and legs lie inside the primary structure in side and front
  views, nothing above or outside it; the frame stage checks Percy's
  clearance to the tubes in 3D (`stage_frame.py`, "Percy clear of the
  frame"), which passes a foot that stands above the footwell's top in
  side view.
- **The spigot joints are hand-calculated, not modelled.**
  `fs_joints.py` credits each bolted member end with a 4130 sleeve
  welded to the node and an insert in the member's end; neither is a
  body, so the frame's mass (~4 kg) and its clash sweep miss them.
- **4130 is an alternative material.** T 3.2.2 allows unalloyed carbon
  steel only (C 0.3 %, Mn 1.7 %, other elements 0.6 % at most); anything
  else is an alternative material that needs the tests and documentation
  in the SES (T 3.4.3) and test specimens at the event (IN 5.2.1). The
  frame is 4130 in the BOM; `fs_rules.py` says nothing of it. The
  allowables the rules let the team use (305 / 180 MPa, T 3.2.4) are the
  same for either steel, so an unalloyed tube of the same size changes
  no check.

## The shape of the fix

1. **T 3.2.6** as a graph row in `fs_frame.py`: every primary member
   that is bent or in more than one piece, its chord's greatest
   deviation, and the support member found at that point (size, end
   node, angle to the plane).
2. **T 3.8.7**: every part attached to the main hoop or its braces,
   whether it stands outside the RPE's hull (`contained_in` against
   `Rollover envelope (T 1.1.16)`, inverted), and for each that does, the
   bracing that carries it; one that has none is given a brace or moved
   inside.
3. **T 4.4.1**: the member alongside the driver at the neck's height
   (Percy's neck point), and the panel or tube under it that the
   shoulders' width cannot pass, as a clearance row against Percy.
4. **T 3.8.6**: a 4.5 mm hole in each hoop's straight, as a feature on
   the hoop's body, placed where nothing is attached within 180 deg of
   it; the row reads the hole and the clear arc.
5. **T 4.2.3** as projections: Percy's legs and feet and the primary
   structure each projected on the side and front planes, the driver's
   outline inside the structure's; a row per view.
6. **The sleeves and inserts as bodies** of the frame's joints
   (`fs_car_mount.py` or `fs_frame.py`, with the dimensions `fs_joints`
   computes with), so the frame's mass and the clash sweep carry them.
7. **The steel**: either a `doc` row under T 3.2.2 naming the alternative
   material's deliverables (the SES's material tests, the weld tests, the
   specimens of IN 5.2.1), or the frame specified in an unalloyed steel
   of the same sizes and the BOM's material changed. The plan's round
   picks one and states why in the README.

## Files

`generators/fs_ev/`: `fs_frame.py` (the graph rows, the hoops' holes),
`fs_car_mount.py` (the sleeves and inserts, the attachments to the
hoop), `fs_joints.py` (the sleeves' dimensions, shared),
`stage_frame.py` (T 4.2.3's views, T 4.4.1's row), `fs_sight.py` (the
RPE's hull for T 3.8.7), `fs_rules.py`, `fs_spec.py` (the steel).

## Verification

`python3 generators/fs_ev/build.py --port <port>`: T 3.2.6, T 3.8.6, T
3.8.7, T 4.4.1 and T 4.2.3 are carried rows that pass; the frame's mass
in `frame.json` includes the sleeves and inserts and the clash sweep has
nothing new to resolve; T 3.2.2 is a `doc` row naming its deliverables or
a material row that passes; a foot raised 20 mm over the footwell's top
fails T 4.2.3's side view (a negative control).
