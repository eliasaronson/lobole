# fs_ev bolts and drills with the app's calls

Builds on [fasteners](../assemblies/README.md#fasteners): `fit_fastener
{through}` bolts through whatever stack is there and drills it,
`fit_fastener {along}` lays a row along an edge, and `check_fasteners
{loads}` says whether each bolt holds
([what a bolt carries](../parts/README.md#what-a-bolt-carries)).

## Problem

`generators/fs_ev/` joins its parts with the app's joined sets
([fs_ev: how the car is held together](../../generators/fs_ev/README.md#how-the-car-is-held-together)),
but still drills and sizes its bolts itself. `fs_mount.bolt` takes a head
point, an axis and a grip worked out by the caller, `fs_mount.drill` and
`tap` cut each layer's hole as a sketch and an extrude in the part's own
frame, `screw_length` and `susp_hardware.bolt_length` / `bolt_stack` pick
a stocked length from a table, and `stage_systems._sheet_bolt_holes`
drills the systems' sheets. `fs_bodywork.fasteners` lays out the panels'
rows by hand.

## Shape of the fix

`bolt`, `screw_length`, `bolt_stack`, `bolt_length`, `drill` and
`_sheet_bolt_holes` become `fit_fastener {through: {occurrence, at_mm,
direction}, holes: "drill"}`: the occurrence the head bears on (a caller
knows it: the part it is bolting), the head point and the axis. The
rivnuts and heat-set inserts stay modelled bodies with tapped holes (a
`through` joint ends at a `tapped` layer). `fs_bodywork.fasteners`
becomes `fit_fastener {along}` on each panel's edge.

The accelerator's pivot (`stage_systems.accelerator_pivot`, one drill
and one bolt, 11.5 s; 1.2 as one call) states where it ends: the line runs
on past the far clevis into the brake pedal's 12 mm bore, so the call takes
`far_end: {at_mm}` at the far clevis's outer face. It waits for the app to
drill both ears: of one part passed twice, `holes: "drill"` drills the
first only.

## Files

generators/fs_ev/fs_mount.py (`bolt`, `screw_length`, `drill`, `tap`,
`clearance_d`), fs_car_mount.py (the accumulator, cockpit and pedal box
bolts), corner_mounting.py (the corner's axial holes), stage_systems.py
(`_sheet_bolt_holes`, the accelerator pivot), fs_bodywork.py
(`fasteners`), susp_hardware.py (`bolt_stack`, `bolt_length`).

## Verification

A full build: `check_fasteners` answers as before (car: 615 examined, no
finding; the body panels 67, none), `check_attachment` and the clash
sweep as before, and `fs_mount.py`'s drill and length tables are gone.
