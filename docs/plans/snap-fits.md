# Printed snap-fits: what is left

The round that taught the app that a part can be meant to bend is built:
strain out of a study and a material's yield strain
(docs/simulation/README.md#strain), the snap coupon and the print
profile's snap strains (docs/tolerances/README.md#the-snap-coupon), the
SnapHook feature and its tool (docs/modeling/README.md#snap-hook),
check_print's flex item (docs/tolerances/README.md#flex), the `flexure`
requirement (docs/requirements/README.md#flexure), a hook's nose as a
designed overlap (docs/inspect/README.md#a-snap-hooks-nose) and the snap
box with its latch (generators/snap_box/README.md).

Two things are left: the prints, which decide whether any of it is right,
and the two flexing members the snap box does not have yet.

## The prints

Nothing here has been printed. Every strain limit the app reports is a
data sheet's elongation at yield, at half, and says so. Two prints change
that, in this order, on a profile made for the printer they are printed
on (its print coupon first: the gap is that machine's, and both the snap
coupon's deflections and the box's clearances rest on it).

1. **The snap coupon** (`generators/snap_coupon/`): snap each hook ten
   times, lowest strain first; record the largest strain rows A and B came
   through clean (`--record --in-layer-pct A --across-layers-pct B`).
2. **The snap box** (`generators/snap_box/`), regenerated on that
   profile, so its hook is sized by the measured strain: free the hinge,
   snap it shut and open ten times, fill in its card.

What the prints are for, beyond the two numbers:

- **Which check is right about a hook printed on its side.** The flex item
  takes a hook's bending stress as uniaxial, so a hook lying in the bed has
  nothing across its layers. A study of the same hook says a beam wide for
  its thickness carries about a third of that stress across its width,
  which on a hook printed on its side is across its layers, and the
  `flexure` requirement fails on it sooner. Row A of the coupon is exactly
  that case: if its hooks split along their layers at the root before they
  craze, the study is right and the flex item needs the term; if they
  craze first, the flex item is right and the requirement's layer check is
  too strict for a root.
- **Whether row C breaks low**, as the flex item says a hook standing up
  the print direction must.
- **Whether the datasheet's 2.9 % (PLA) is near what a printed root
  takes**, and whether a design factor of 2 over an unmeasured strain was
  the right caution.
- **How close the latch's force is** to the card's.

The docs change with what the prints find: docs/tolerances/README.md (the
coupon's numbers, as the gap's and the air's were recorded),
docs/simulation/README.md#strain and docs/modeling/README.md#snap-hook
(measured against data sheet), and docs/tolerances/README.md#flex with
docs/requirements/README.md#flexure (which of the two the print bore out).

## A flexure clip and a living-hinge flap on the snap box

Neither is a SnapHook, so each is a member the generator declares: to
`check_print` as a `flex` member, and to the project as a `flexure`
requirement on a static study of its own.

- **A flexure clip** on the back: a U-spring that holds the box to a belt
  or a desk edge of a stated thickness (`--clip`). Its opening is the
  deflection; its root is the bottom of the U.
- **A living-hinge flap** over a small tray in the lid, tethered by a web
  one to three layers thick. In PLA this is past yield at every fold, and
  the app should say so rather than pass it: `flexure` with `fold_deg`
  fails as plastic, and the card asks for the fold count at failure.
  `--material petg` when there is filament.
- **A `flexure` requirement on the latch** as well, on a study of the lid:
  the study then checks the SnapHook's own strain on the part it is in,
  as `tests/snap_hook_smoke.py` checks it on a plate.

Files: `generators/snap_box/build.py`, its `README.md` and `test.json`.

Verified by: the generator's test under `-C generators`; the clip's and
the latch's `flexure` requirements passing on two meshes within 10 %; the
flap's failing as plastic; the flex item passing the clip and the flap as
they print and failing each stood up.
