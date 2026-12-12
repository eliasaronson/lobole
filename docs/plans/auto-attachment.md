# fs_ev attaches its parts with the app's calls

Builds on [joints and attachment](../assemblies/README.md#joints-and-attachment)
and [fasteners](../assemblies/README.md#fasteners): a connector takes a
point, a joint takes a set of parts, `fit_fastener {through}` bolts through
whatever stack is there and drills it, `fit_fastener {along}` lays a row
along an edge, and `check_fasteners {loads}` says whether each bolt holds
([what a bolt carries](../parts/README.md#what-a-bolt-carries)).

## Problem

`generators/fs_ev/` still does that geometry itself. `fs_mount.py` and its
callers (`fs_car_mount.py`, `stage_systems.py`, `fs_bodywork.py`,
`susp_hardware.py`) search faces by point, loop over pairs to weld, drill
and size bolts by hand, and lay out panel rows.

## Shape of the fix

`fs_mount.py`'s `face_at` becomes a connector `at_mm`; `weld_to_frame`,
`weld_touching_pairs`, `weld_part_bodies`, `weld_tabs` and `make_joints`
become joined sets; `bolt`, `screw_length`, `bolt_stack`, `bolt_length`,
`drill` and `_sheet_bolt_holes` become `fit_fastener {through}`; and
`fs_bodywork.fasteners` becomes `fit_fastener {along}`. The car's
attachment check and clash sweep are the measure of it: they answer as
they did before.

## Files

generators/fs_ev/fs_mount.py shrinks to the app's calls; fs_car_mount.py,
stage_systems.py (`make_joints`, `weld_tabs`), fs_bodywork.py
(`fasteners`), susp_hardware.py (`bolt_stack`, `bolt_length`). The body
panels, the cockpit's tabs, the firewall and the undertray already join by
hole patterns
([fasteners in a pattern](../assemblies/README.md#fasteners-in-a-pattern));
this stage moves the welds, the point lookups, the drilled bolts and the
panel rows.

## Verification

fs_ev's `check_attachment` and clash sweep answer as before the adoption,
with `fs_mount.py`'s face search, `drill` and length tables gone.
