# The FS EV's frame: T 3.8.7 and the joints as bodies

The frame in `generators/fs_ev/` ([its README](../../generators/fs_ev/README.md#the-frame-rules-as-rows))
carries T 3.2.2, T 3.2.6, T 3.8.6, T 4.2.3 and T 4.4.1 as rows. Two
pieces are left.

## The problem

- **T 3.8.7 has no row**: items attached to the main hoop or its braces
  that extend outside the RPE need extra bracing (the TSAL's arm, the
  side shutdown buttons' tabs, the head restraint's, the switch
  panel's). Nothing lists what is fitted to those members and where it
  stands against the RPE.
- **The spigot joints are hand-calculated, not modelled.**
  `fs_joints.py` credits each bolted member end with a 4130 sleeve
  welded to the node and an insert in the member's end; neither is a
  body, so the frame's mass (~4 kg) and its clash sweep miss them.

## The shape of the fix

1. **T 3.8.7**: every part attached to the main hoop or its braces
   (the car's joints and fastener stacks whose other side is one of
   those members), whether it stands outside the RPE's hull
   (`contained_in` against `Rollover envelope (T 1.1.16)`, inverted),
   and for each that does, the bracing that carries it; one that has
   none is given a brace or moved inside.
2. **The sleeves and inserts as bodies** of the frame's joints
   (`fs_car_mount.py` or `fs_frame.py`, with the dimensions `fs_joints`
   computes with), so the frame's mass and the clash sweep carry them.

## Files

`generators/fs_ev/`: `fs_car_mount.py` (the sleeves and inserts, the
attachments to the hoop), `fs_joints.py` (the sleeves' dimensions,
shared), `fs_sight.py` (the RPE's hull for T 3.8.7), `fs_rules.py`.

## Verification

`python3 generators/fs_ev/build.py --port <port>`: T 3.8.7 is a carried
row that passes; the frame's mass in `frame.json` includes the sleeves
and inserts and the clash sweep has nothing new to resolve.
