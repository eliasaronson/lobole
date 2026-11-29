# Mirrored occurrences: what is left

Mirrored occurrences are built
([mirrored occurrences](../assemblies/README.md#mirrored-occurrences)): the
flag, the opposite hand's geometry (`Document::Mirrored`), proper connector
frames, the BOM's pair, STEP products, the drawing note, the RPCs and the GUI.
This plan is what that round did not reach.

## The FS EV car on mirrored occurrences

`generators/fs_ev/fs_car.py` still builds each right-hand corner part as a
Derived copy, a mirror Pattern and a second Derived (`mirrored_part`, plus a
mirrored `spin` Frame, `mirrored_spin_frame`): twelve parts, four features
each (scratch/fs_ev/friction-car.md item 1). They become one mirrored
occurrence each of the left part (`add_occurrence {mirror_of: {occurrence,
plane: "XZ"}}`), fastened where the copy is today with `add_mate {derive:
pose}`. The mirrored Frame goes: a connector on a mirrored part is the left
part's frame made proper (`hand::MirroredFrame`).

Verified by a rebuild: the car's mass, centre of mass and inertia equal the
current receipt's (stage_car's `app_inertia`), its contact report unchanged,
the BOM listing each corner part as a left/right pair.

## Checks not yet written

- **An assembly study of the mirrored bracket** gives the same displacement,
  to rounding, as the study of a baked mirrored copy (a Derived plus a mirror
  Pattern) placed at the same pose. The study meshes `FlatInstance::part`,
  the mirrored document, so it is expected to hold; nothing tests it.
- **Render parity**: `tests/render_pixel_smoke.py` gains a mirrored instance
  beside a baked mirrored copy, which must render identically. No renderer
  changed -- the mirrored bodies are real solids with their own tessellation
  -- so this guards a regression, not a change.
- **A loop closed through a mirrored part's mates**: the loop solver composes
  the frames `ConnectorLocalFrame` returns, so it sees only proper ones.

## Mirrored sub-assemblies

A whole corner as the other hand: `mirror` on an occurrence of an assembly,
refused today. The same S pushed down the tree in `Flatten` -- each leaf's
hand the parity of its levels -- with a standard part keeping its hand
(placed at its seat's frame made proper, as a rider on a mirrored plate is
now), and flexible inner poses and inner mates composed with frames made
proper the same way. Files: `src/core/AssemblySolve.cpp` (Flatten,
`ConnectorLocalFrame`'s inner path), `AssemblyFlexible.cpp`,
`src/core/io/SerializeAssembly.cpp` (lift the refusal), `ui::MirrorRefusal`.
Verified by a mirrored corner whose leaves are each the mirror image of the
left corner's, its bearings and screws as modelled.
