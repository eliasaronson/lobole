# The snap coupon

A print that measures the strain a printed snap hook survives, which no
datasheet states: Prusament PLA's gives an elongation at yield of 2.9 % for
a tensile bar printed flat, a snap-fit guide allows PLA 4-8 %, and neither
says what a printed root takes ten times over or what the layers' direction
does to it. The answer goes on the print profile, where whatever sizes a
member meant to bend reads it
(docs/tolerances/README.md#the-snap-coupon).

    tools/headless-preview.sh --start <port>
    python3 generators/print_coupon.py --port <port> --seed
    python3 generators/snap_coupon/build.py --port <port> --fresh --profile "K5 PLA on P1S"
    python3 generators/snap_coupon/build.py --port <port> --record --profile "K5 PLA on P1S" \
        --in-layer-pct 2.2 --across-layers-pct 1.5

Output goes to `scratch/snap_coupon/` (or `--out`): `snap_coupon.stl`,
`snap_coupon.lob` (the coupon, its plate and the study's hook),
`snap_coupon_job.3mf` when the profile states its bed, `snap_coupon.json`
(the receipt) and `snap_coupon_card.md`, the test card: what to do with the
print and a table to fill in.

## What is printed

- **Hooks.** A base, a beam and a nose, one outline extruded across its
  width. The beam is `--lines` wall lines thick (4) and
  `--length-over-thickness` times that long to the middle of the nose (5).
  The hook's back is one flat face from the base's rear to the tip; the
  one re-entrant corner is the root on the nose's side, the side that is
  stretched, with a fillet of half the thickness. The nose has a ramp at
  `--insertion-deg` (30) and a catch face at `--retention-deg` (40, under
  45 so it prints standing up and the hook pulls back out).
- **Steps.** One hook per entry of `--fractions`
  (0.5, 0.75, 1, 1.25, 1.5, 2) of the material's `yield_strain_pct`
  (describe's `materials`); a material without one is refused, naming those
  that have one. Each hook is engraved with its row and its root strain.
- **Three rows**, the same hooks printed three ways: **A** with the
  outline on the bed, so the beam's thickness is wall lines and it flexes
  in the layer plane; **B** lying on its back with its thickness up, so it
  is layers and flexes across them; **C** standing on its base's end, the
  beam along the print direction, where the bending stress at the root
  pulls the layers apart. C is the control: it is expected to break low.
  A beam is a whole number of lines in A and C and of layers in B, so the
  two thicknesses can differ by under a layer; each has its own study.
- **The gauge.** A block with a channel as deep as a hook is wide. The
  hook lies in it on its side and slides along it with its back on the far
  wall; a tooth on the near wall leaves a stated distance to the far one,
  so a nose standing prouder than that is bent by the difference on the
  way past. The far wall steps back before the tooth so the beam has room
  to bend to its root. Push the hook past and pull it back: two snaps.

## Where the sizes come from

- **The profile**: the wall line width and the layer (a profile that
  states neither is refused, as is the built-in table), the gap a side at
  the size that slides (`print_allowance kind: gap`), the slender ratio.
- **The strain per mm is a study's, not the beam formula's.** A static
  study of one hook, held by its base's rear and shoulder and loaded with
  one newton on the nose's flat, read with `probe_study`: how far the flat
  moves, and the root fillet's `principal_strain_max_pct`
  (docs/simulation/README.md#strain). Their ratio is the root strain per
  mm at the nose, which does not depend on the modulus. Two meshes, the
  second halved, must agree within 10 %. On the P1S's K5 profile it is
  1.04 times `1.5 t y / L²`: a short beam's shear and its base's give take
  back most of what the fillet's concentration adds.
- **Each nose** stands proud by its deflection, plus the tooth's clearance
  over a straight beam (two gaps), plus what the hook's slack in the
  channel gives away. The tooth pushes the nose toward the far wall and
  the hook turns until its base's rear meets the near wall: two gaps over
  the length of base still on the far wall, times the distance from the
  wall's step to the nose. That is 0.14 mm on the K5 profile against a
  smallest deflection of 0.42, and it rests on the profile's gap being
  this printer's: measure the gap first (`generators/print_coupon.py`).
- **The base** is `--base-over-length` beams long (3) to guide the hook,
  and as deep and as wide as a hook standing on its end needs to stay
  under the slender ratio.
- **The labels** are cut two layers deep into a face that prints facing
  up: a letter cut into a wall has a ceiling over every stroke, and row
  C's first labels failed check_print's overhang item on exactly that.

## What it checks

`check_geometry` verified; every `check_print` item on the coupon but
`bed_fit`, which is the plate's (a copy of the coupon in the middle of the
profile's bed, from which the job is written); nineteen bodies, nineteen
shells. Every hook is declared to `check_print` as a member that bends
(`flex`), at its own root strain: the flex item
(docs/tolerances/README.md#flex) must pass rows A and B, whose beams lie
in the bed's plane, and FAIL every hook of row C, whose root's bending
stress pulls its layers apart. A run where it does not is refused.

## What to do with the print

The card says it in full. Snap each hook `--snaps` times (10), lowest
strain first, and look at the root after each: a white line is the plastic
crazing, a crack ends the hook. The largest strain of a row that came
through clean is that row's permissible strain:

    --record --profile NAME --in-layer-pct A --across-layers-pct B [--snaps N] [--note TEXT]

keeps them as the profile's `snap_strain_in_layer_pct` and
`snap_strain_across_layers_pct`, with a `snap_strain_source` naming the
coupon, its date, the snaps and both numbers. One flag alone keeps the
other row's number as it was. Every other field of the profile is kept.

## What it cannot say

- The strains are linear-elastic ones. Past yield the root is bent just as
  far but the plastic takes it differently, and the force on the card (at
  the initial modulus, with a friction of `--friction`, 0.3, that nobody
  measured) is an upper bound. The card gives each hook's tip slope, which
  says how far it is from where a linear study holds.
- It measures ten snaps, not ten thousand, and a hook held bent creeps;
  neither is in it.
- No printed coupon has been snapped yet. Until one is, a profile states
  no snap strain and the datasheet's yield strain is all there is.
