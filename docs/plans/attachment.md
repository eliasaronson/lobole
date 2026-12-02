# Attachment: every part held by something real

## The problem

A mate places a part; it does not hold it. An assembly whose parts are all
placed by rigid mates (or `derive: pose`) to the right pose looks finished and
has nothing physical holding half of it: a seat with no bolts, a firewall
touching the frame, a motor envelope floating where the upright is. Nothing in
the app reports it. The FS EV car was built that way by three agents and
passed every check; the user found it by eye.

Welds do not exist as a joint at all: a weld-on tab is a separate part that
touches its tube.

## The shape of the fix

1. **Joints that hold.** An attachment graph over the flattened assembly
   (`assembly::Flatten`), one node per occurrence, an edge for each thing
   that physically joins two occurrences, each credited only when the
   geometry agrees:
   - **Fastened**: a fastener (standard bolt/screw/rivet with its joint
     mates, docs/assemblies) whose shank passes through or engages both
     parts. A bolt and its nut are themselves nodes in the chain.
   - **Welded / bonded**: a new joint between two occurrences naming the
     faces (or edges) joined, with a kind (`weld`, `braze`, `bond`); credited
     when those faces touch within tolerance. A weld joint makes the pair one
     piece for studies (bonded), the BOM (a weldment) and the drawing note.
   - **Seated**: a bearing, bushing or rod end standard part in a bore or on
     a shaft, and the kinematic mates (revolute, slider, ball, cylindrical)
     between parts that one of those seats -- a wishbone held through a
     spherical bearing is attached, moving.
   - **Pressed / clamped / clipped**: a declared joint like the welded one,
     for what is held by interference, a clamp or a quarter-turn fastener.
   - Touching alone and mates alone are NOT attachment; the report says that
     is all a part has.
2. **Ground**: the occurrences marked fixed (the frame), or named in the
   check.
3. **`check_attachment {assembly}`**: the graph's components; every
   occurrence with no path to ground, each with what it does have (mated
   only, touching N parts, nothing) and its nearest neighbour; the joints
   refused and why (bolt misses a part, weld faces apart by N mm).
4. **`attached` requirement**: every occurrence (or the listed ones / a
   sub-assembly) reaches ground. Fails naming the floating parts.
5. **GUI**: the assembly panel marks floating occurrences; a tool adds a
   weld/bond/clamp joint by picking two faces.

Format change (`vNEXT`): the joint kinds and the requirement.

## Files

`src/core/Assembly*.{h,cpp}` (joints, the graph), `src/core/Requirements.cpp`,
`src/core/io/SerializeAssembly.cpp`, `src/remote/RemoteAssembly*.cpp` (+
MethodDoc rows), the assembly panel UI, `docs/assemblies/README.md`.

## Verification

Unit tests: a bolted bracket is attached; remove the bolt and it floats; a
bolt that misses one plate is refused with the gap; a welded tab touching its
tube is attached, moved 1 mm off it is refused; a wishbone through spherical
bearings on bolts in welded tabs reaches the frame. A smoke over RPC with the
requirement. The FS EV car (scratch/fs_ev/car.lob) run through
`check_attachment` lists its floating parts — the input to the car's next
round.
