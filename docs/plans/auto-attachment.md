# Attaching parts where they stand

Builds on [joints and attachment](../assemblies/README.md#joints-and-attachment): a joint is a mate
carrying `joint: {kind, weld?}`, and `add_mate {joint}` with no face on a
side joins the two parts where they touch (`ui::PlanJointWhereTouching`).

## Problem

A model placed part by part is now held together by the app: a connector
takes a point, a joint takes a set of parts, a bolt goes through whatever
stack is there and drills it, and a row of them is laid along an edge
([joints and attachment](../assemblies/README.md#joints-and-attachment),
[fasteners](../assemblies/README.md#fasteners)). Two things are left:

- **Nothing says whether a bolt carries its load.** `check_fasteners` checks
  length and engagement. A screw has no property class, no preload, and no
  load to compare them with.
- **`generators/fs_ev/` still does that geometry itself.** `fs_mount.py`
  and its callers (`fs_car_mount.py`, `stage_systems.py`, `fs_bodywork.py`,
  `susp_hardware.py`) search faces by point, loop over pairs to weld, drill
  and size bolts by hand, and lay out panel rows; the calls above replace
  each of those.

## Shape of the fix

### What a bolt carries

- **Property class.** `add_fastener` and `fit_fastener` take `class`
  (`8.8`, `10.9`, `12.9`, `A2-70`, `A4-80`); it is part of the spec, so of
  the part and its BOM designation. The classes' proof, yield and tensile
  stresses are a vendored table (ISO 898-1, ISO 3506-1) beside the
  fastener tables; the stress areas come from ISO 898-1's table. An
  unknown class is refused naming the ones the standard and size have. A
  screw without a class is `unchecked` below, never assumed.
- **Preload.** A screw's occurrence may state `preload_n` or `torque_nm`
  with `friction` (the thread and under-head coefficient, stated, since no
  table knows a joint's lubrication). Neither stated: 0.7 of the class's
  proof load, and the answer says so.
- **Loads.** `check_fasteners {loads}` takes, per screw or per group, an
  axial and a shear force (`axial_n`, `shear_n`), or `study`: a solved
  assembly study, from which each bolted interface's force and moment are
  read off the bonded pair the screws' `Bolted` mates span and shared among
  that interface's screws by the elastic bolt-group rule (direct load by
  count, moment by distance from the group's centroid).
- **Rows**, each `pass | fail | unchecked` with value and limit: tension
  against the proof load; shear on the section the shear plane meets
  (thread or plain shank: the stack and ISO 4014's thread region say
  which); the two combined; slip (preload times friction times the
  interfaces against the shear); bearing in each layer (shear over d x t
  against the layer material's yield) and the hole's edge distance in
  each layer over the diameter; a tapped layer's thread stripping against
  its engagement. A layer with no material is `unchecked` naming it.
- A `fasteners` requirement kind holds the verdict for a set of screws
  under named loads, as `attached` holds the attachment check's.

FEM preload as a load on a study stays on the roadmap; this check reads a
study's interface forces and does not change one.

### fs_ev adopts the calls

`fs_mount.py`'s `face_at` becomes a connector `at_mm`; `weld_to_frame`,
`weld_touching_pairs`, `weld_part_bodies`, `weld_tabs` and `make_joints`
become joined sets; `bolt`, `screw_length`, `bolt_stack`, `bolt_length`,
`drill` and `_sheet_bolt_holes` become `fit_fastener {through}`; and
`fs_bodywork.fasteners` becomes `fit_fastener {along}`. The car's
attachment check and clash sweep are the measure of it: they answer as
they did before.

## Files

1. Loads: src/core/parts/FastenerTable.{h,cpp} and the vendored class and
   stress-area tables, src/core/parts/FastenerProfile (class in the spec),
   src/core/Occurrence.{h,cpp} and src/core/io/SerializeAssembly.cpp
   (preload on a fastener occurrence: vNEXT, a row in format.md's Pending
   changes, goldens `assembly/vNEXT-fastener-preload` and
   `vNEXT-fastener-class`), src/core/fem/AssemblyStudy (interface
   resultants), src/remote/RemoteRequirements.cpp.
2. Docs: docs/parts/README.md (the classes, preload, the load rows),
   docs/assemblies/README.md (fasteners), docs/requirements/README.md (the
   `fasteners` kind), docs/roadmap.md (the fasteners line), docs/scripting;
   api/rpc-surface.json and python/lobole/rpc.py regenerated.
3. The generator: generators/fs_ev/fs_mount.py shrinks to the app's calls;
   fs_car_mount.py, stage_systems.py (`make_joints`, `weld_tabs`),
   fs_bodywork.py (`fasteners`), susp_hardware.py (`bolt_stack`,
   `bolt_length`). The body panels, the cockpit's tabs, the firewall and
   the undertray already join by hole patterns
   ([fasteners in a pattern](../assemblies/README.md#fasteners-in-a-pattern));
   this stage moves the welds, the point lookups, the drilled bolts and the
   panel rows.

## Stages

| stage | what | agent-days |
|---|---|---|
| 5a | property class, preload, stated loads, the rows | 3 |
| 5b | loads from an assembly study; the requirement | 3 |
| 6 | fs_ev adopts the point resolver, joined sets, `through` and `along` | 2 |

## Verification

- Bolt loads against hand numbers: an M8 8.8 in single shear through the
  thread and through the shank, a four-bolt group under a moment, a slip
  joint at a stated friction, a thin layer failing bearing; a screw with
  no class `unchecked`. The study path on two plates bolted and pulled:
  the interface force is the applied load, shared equally.
- `rpc_units_gate.py` passes on the new parameters; the vNEXT goldens
  round-trip.
- fs_ev's `check_attachment` and clash sweep answer as before the
  adoption, with `fs_mount.py`'s face search, `drill` and length tables
  gone.
