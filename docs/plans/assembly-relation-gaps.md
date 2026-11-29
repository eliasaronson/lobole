# Four assembly gaps: an insertion axis, pose on any frames, turning linears, stepped planets

A car's assembly met four places where the app made the user say something
other than what they meant.

## 1. An `insertion` requirement takes an `axis`

`check_insertion` reads its axis from `mate` or `axis {origin_mm,
direction}`; the requirement measure accepts only `mate`, so two fixed
occurrences with no mate between them (a battery segment in its
compartment) cannot keep their removal path as a requirement.

- `src/core/Requirements.cpp`: `axis` joins the insertion measure's keys;
  its shape (two three-number lists, a direction with length, the two keys
  only) and `mate` beside it are refused at `add_requirement`, as the RPC
  refuses them. The measure already hands the whole object to
  `ReadInsertionCall`, which reads `axis`.
- Format: a measure with `axis` is refused by an older build: `vNEXT`,
  golden `vNEXT-insertion-axis`.
- Test: `tests/insertion_smoke.py` — two rings with NO mate, a requirement
  with an axis passes for the end ring and fails for the middle one (its
  negative control); a bad axis and `mate` beside `axis` are refused.

## 2. `add_mate {derive: pose}` holds any two frames

`DeriveMateDofs` refuses a pose whose frames are not square to one axis,
because a fastened adjust is `T · Rz · [Rx(π)]`. But the adjust also carries
`ball_rotation` (`MateAdjustFor` composes `T · Rz · B · [Rx(π)]` for every
mate, and the file writes it for every mate), so `pose` can always hold the
placement: `flipped` from b's Z against a's, `rotation` the twist read off
X, and whatever rotation remains goes into `ball_rotation`. `twist` keeps
refusing: it is where a turn about the connector axis is READ, and skew
frames have none. No format change.

- `src/core/AssemblyLoopSolve.{h,cpp}`: `DeriveMateDofs` gains the ball
  rotation out-parameter; Pose never fails; `src/ui/MateActions.cpp`,
  `src/remote/RemoteAssembly.cpp` (message and describe row).
- Tests: `test_assembly_solve.cpp` (a skew pose reads back exactly);
  `assembly_mates_smoke.py` (a quarter turn about Y is held where it lies,
  twist still refuses it).

## 3. `linear` couples turns as well as slides

`linear` is `offset → offset`. A suspension couples its two wishbones'
revolutes 1:1 (heave) and -1:1 (roll) and fakes it with equal-tooth gears.

- `add_relation {type: linear}`: each side's DOF from its mate — a revolute
  turns, a slider slides, a cylindrical names `dof_a` / `dof_b`. Same kinds:
  bare `ratio`, unitless (deg per deg, mm per mm). Mixed kinds: a bare
  `ratio` is refused, naming `ratio_mm_per_deg` (a turn drives a slide) or
  `ratio_deg_per_mm` (a slide drives a turn); stored in the solver's units.
  `set_relation` and `list_relations` speak the same keys for a mixed one.
  The dofs are already in the file: no format change.
- Add relation window: Linear gets Slides / Turns.
- Tests: `assembly_relations_smoke.py` — two revolutes 1:1 and -1:1 move
  together through a motion study (heave, roll); the mixed refusals; a
  mixed one with its unit. GUI: the Linear Turns draft.

## 4. Stepped planets in `epicyclic`

A stepped planet meshes the sun with one gear (zp1) and the ring with
another on the same shaft (zp2). Willis becomes

    zs · sun + zr·zp1/zp2 · ring − (zs + zr·zp1/zp2) · carrier = constant

- `Relation` keeps `stepTeethSun`, `stepTeethRing` (0 = a simple planet);
  `DeriveFromTeeth` uses them; `add_relation {teeth_planet_sun,
  teeth_planet_ring}` (both or neither), `set_relation` edits them, and each
  of `planets` turns by the sun-side step (its `teeth` optional, refused if
  it differs). `list_relations`, the row's tail and the editor show them.
- Format: written only on a stepped epicyclic; refused by an older build:
  `vNEXT2`, golden `assembly/vNEXT2-stepped-epicyclic`.
- Add relation window: a Stepped planets check with the two counts.
- Tests: C++ unit (coefficients, the carrier's ratio after propagation);
  `assembly_relations_smoke.py` — with the ring held, a motion study of the
  sun turns the carrier 1/(1 + zr·zp1/(zs·zp2)) of it at every sample, and
  each planet by the sun step.

## Docs

`docs/assemblies/relations.md` (kinds table, over several mates, in the
app), `docs/assemblies/README.md#deriving-a-mate-from-the-placement`,
`docs/inspect/README.md#insertion` and the requirements' measures, the
`describe` rows of `add_mate`, `add_relation`, `set_relation`,
`list_relations`, `add_requirement`; `docs/versioning/format.md` pending
rows.
