# The snap box

A hinged box that snaps shut, printed in place as one plate: the first
object here with a part that is meant to bend. It is the
[hinge box](../hinge_box/README.md) with a latch, and the test of
everything a snap needed from the app: a `SnapHook` feature sized from the
strain its print allows, the print check's flex item, and a contact check
that knows a nose riding over its catch from a clash.

    tools/headless-preview.sh --start <port>
    python3 generators/print_coupon.py --port <port> --seed
    python3 generators/snap_box/build.py --port <port> --fresh --profile "K5 PLA on P1S"

Output goes to `scratch/snap_box/` (or `--out`): `snap_box.stl`,
`snap_box.lob`, `snap_box_job.3mf` when the profile states its bed,
`snap_box.json` (the receipt) and `snap_box_card.md`, the test card.

## The latch, and why it is where it is

A lid printed flat beside its box has its inner face up, so everything it
carries lies on the bed and ends up at the lid's own height when the lid
is closed. A hook cannot hang down from such a lid to a catch on the wall:
in the print it would float above the lid. And a hook on the box's wall
either stands up the print direction, which is the one way a printed hook
breaks, or lies along the wall with nothing under it. So the catch comes
up to the hook:

- **The hook** is a `SnapHook` on the end of a tab at the lid's front
  edge. Its beam runs along the edge, as high as the lid is thick, with
  its nose pointing back at the edge. It lies on the bed and bends in the
  bed's plane: `flex_plane: in_layer`.
- **The post** stands on the box's front wall and rises past the closed
  lid. On its outer face is a lug with a 45° slope above and below: both
  print, the upper one pushes the nose off as the lid comes down, and the
  lower one lets it go again under a pull.
- **Closing**, the nose rides down the upper slope, the beam bends away
  from the post, the nose passes the lug's point and springs back under
  it.

## Where the sizes come from

- The box, the lid and the hinge are the hinge box's, from `--size`, the
  print's gap and its minimum air.
- **The lug** stands a third of the wall off its post.
- **The lid's arc.** The lid swings about the hinge, so while the hook is
  still above its seat it is also nearer the box, by the slope of its path
  over the height it comes down through. The beam stands that much further
  off the post and the nose is that much deeper, so the beam itself never
  meets the lug: on the K5 profile 0.64 mm of a 1.44 mm nose is for the
  arc.
- **The hook's length** is 0.4 of the box's width. Its **thickness** is
  not chosen: the `SnapHook` derives it, the thickest whole number of wall
  lines that keeps the root at the strain the print allows for a nose that
  deep. It is asked on a block of its own first, since where the hook
  stands depends on how thick it is.
- **The limit** is the print profile's snap strain in the layer plane
  once [the snap coupon](../snap_coupon/README.md) has been recorded on
  it; until then the material's yield strain at half, and the card says
  which.

## What it checks

- `check_geometry` verified.
- Every `check_print` item on the plate, the box and the lid as they
  print, and the `flex` item on the lid's own part (a plate's copies carry
  no hook): the latch must pass it, bending in the layer plane.
- **The lid closing**, as an exact motion study over the last of its
  swing (`--from-deg`, 150): it must pass, list the latch's nose in its
  `snap_engagements`, deeper than nothing and no deeper than the nose, and
  be clear of the lug at the end.
- **A lug deeper than the nose** (a control): the same study must fail,
  because the lid can no longer close by the hook bending.
- **The same hook standing up** the print direction (a control): the flex
  item must fail it.

## What is not in it yet

- A flexure clip and a living-hinge flap, each held by a `flexure`
  requirement on a study of its own.
- A `flexure` requirement on the latch itself, checking the feature's
  strain against a study of the lid.
- The lid's whole swing from flat. It is the hinge box's, checked there by
  mesh; here only the end of it is checked, exactly, because that is where
  the latch is.
- A print. Nothing here has been printed, and the card is the list of
  what a print has to answer.
