# Mass budgets

## The problem

`mass_properties` weighs what is modelled, by its material or its
[override](../inspect/README.md#mass-overrides), and an assembly's total
carries a centre and an inertia. A design's mass is more than that, and the
FS EV generator computes the rest for itself: `fs_car_mass.py` and
`stage_car.measure` / `app_inertia` read every part's body rows, replace
some masses, place each body by walking the occurrence tree in numpy,
re-derive the centre and the inertia, and then correct the app's own
inertia by the difference. The app's total and the receipt's disagree by
design, and every later stage (the tilt test, the dynamics, the lap time)
reads the receipt, not the app.

What the Python does falls in four groups, and only three are the app's to
fix:

1. **Masses the app could already hold and the generator never set.** The
   motor's datasheet mass, the driver's segments, the seat's and the
   panels' layups, the pad's foam, the cells, FR4 and Nomex are all
   "this body weighs this" or "this stuff weighs this per volume": a
   `mass_g` or `density_kg_m3` override, or the laid-up mass a shell
   study already gives. They are applied client-side in
   `corrected_bodies` and `stage_accumulator.mass_corrected` instead.
2. **A bought part's mass is its datasheet's, and it has several bodies.**
   `set_mass_override` is per body, so `stage_systems` reads the part's
   volumes back and shares the catalogue mass among them by hand. The
   part's source already holds `catalogue_mass_g`
   ([part sources](../assemblies/README.md#part-sources)), which
   `check_sources` only compares against.
3. **Mass with no body.** The four planetaries are point masses at the
   wheel centres; "TSAC internal HV leads, busbars and AMS harness: 0.7
   kg" is an allowance in a dict (`NOT_MODELLED_KG`). Neither is in the
   document, so neither is in the app's mass, centre or inertia.
4. **A budget per system.** `system_of` sorts leaves into rows by name
   prefixes, sums each, and compares the car and the frame with targets
   in Python. A requirement can bound a document's `mass` and nothing
   else: not a group of occurrences, not a centre of mass, not an
   inertia.

Nothing says how much of a total is measured and how much is somebody's
estimate, which is the first question asked of a mass budget.

## The shape of the fix

### A part's mass

`set_part_mass {part, mass_g, basis?}` says what the whole part weighs. It
is shared among the part's weighed bodies by volume at every reading
(`Measure::MassOfBodies`), so a body added later takes its share and the
centre and inertia follow the bodies. A body with a `mass_g` of its own
keeps it and is left out of the sharing; a part mass smaller than those is
refused. The mirrored hand shares it. With `from_source: true` instead of
`mass_g` it is the source's `catalogue_mass_g`, read at every reading, so
the mass and the purchase order cannot drift apart. Body rows say
`mass_source: "part_mass"`. It is out of the regen hash, as an override
is. Format: vNEXT.

### Where a number came from

A mass override, a part mass and a mass item (below) each take `basis`:
`measured`, `datasheet` or `estimate`, with a `note`. None is unset and is
reported as unset, never as one of the three. `mass_properties` totals
gain `by_source`: grams by `material`, `laid_up`, `printed`, and by each
basis of what was declared, so how much of a total is an estimate is one read.
Format: vNEXT (the field on the three).

### Mass items

A **mass item** is mass with no body, held by an assembly beside its
occurrences (`MassItem` in `src/core/Occurrence.h`, in the assembly's id
space and undo): `name`, `mass_g`, `basis`, `note`, and where it is, one
of:

- `at {position_mm}` in the assembly, or `at {occurrence, position_mm?,
  frame?}` riding on an occurrence (a point of its part, or a Frame's
  origin), so it moves with a mate, a motion study and a mirror;
- `spread_over [occurrences]`: mass that lies along things already
  modelled (paint on the bodywork, wire not routed): each named
  occurrence's mass is scaled by the same factor, so their centres and
  inertias carry it.

A position is required for the first form and never assumed: a mass with
no place cannot move a centre, and putting it at the centre of mass would
make it invisible there. `inertia_g_mm2?` (about its own point, in the
frame it rides) is optional; without it the item is a point.

`assembly::MassProperties` adds the items after the leaves: the total's
mass, centre and inertia include them, a sub-assembly's items come through
its placement (reflected in a mirrored one, as a via point is), and the
answer lists them in `items` with their world positions, so a reader sees
what was not modelled. `mass_properties {items: false}` leaves them out,
which is the measured design alone. They are not in the BOM (nothing is
bought under them), not in a clash, not in a study. An item riding on a
deleted occurrence is unresolved, named, and the total says its mass is
unknown, as it does for a body with no material.

RPCs (`RemoteAssembly.cpp`): `add_mass_item`, `set_mass_item`,
`delete_mass_item`, `list_mass_items`. In the GUI they are rows under a
**Mass items** node of the occurrence tree with the same fields, drawn as
a marker at their point. Format: vNEXT, golden
`assembly/vNEXT-mass-items`.

### Groups

An assembly holds **mass groups**: `{id, name, members}`, each member an
occurrence by id chain, a sub-assembly taking everything under it, or a
mass item. A leaf belongs to the group named nearest to it up the tree; a
leaf named twice at the same level is refused. `set_mass_groups` replaces
the list (one undo step).

`mass_properties` on the assembly then answers `groups`: per group its
mass, centre, `inertia_g_mm2`, `by_source`, how much is bought and made
(from the parts' sources), the number of leaves, and `unknown` naming any
leaf with no mass; and `ungrouped`, the same row for what no group names,
so a part added to the car shows up as unbudgeted instead of nowhere.
`mass_properties {occurrences}` and `{except}` weigh a stated subset
without groups: the car without its driver.

### Requirements

- `mass` takes `group?` (a group's id), `occurrences?` and `except?`.
- `centre_of_mass` (part or assembly): the centre's coordinate along
  `axis` (x, y or z), mm, with the same selectors; refused where the
  centre is a volume centroid because a mass is unknown.
- `moment_of_inertia`: about the selection's centre of mass, `axis` one of
  xx, yy, zz, in kg m2 (`unit` in the row, since g mm2 is unreadable at a
  car's size).

Each goes through `mass_properties` in process. A design sweep reads
them where it reads `mass` today (part documents only). The budget is
then a list of requirements, one per group with its target and its
source, checked with everything else and stale when a part changes.

### The generator

1. With no app change: every correction of group 1 becomes an override
   (or the laid-up mass the aero stage's shells already give) set where
   the part is built; `corrected_bodies` and `mass_corrected` go, and the
   receipt's "app" and "corrected" columns become one.
2. Bought parts weigh `from_source`; the volume-sharing loop in
   `stage_systems` goes.
3. The planetaries and `NOT_MODELLED_KG` become mass items; the driver is
   left out by `except`.
4. `SYSTEMS_GROUPS` becomes `set_mass_groups`, the targets requirements;
   `fs_car_mass.py`, `stage_car.app_inertia` and the numpy tree walk are
   deleted, and the tilt, dynamics and lap-time stages read
   `mass_properties`.

## Files

- `src/core/Measure.{h,cpp}` (`MassOfBodies`: the part mass, `by_source`),
  `src/core/Document.h` and `src/core/Feature.h` (the part mass, `basis`).
- `src/core/Occurrence.h`, `src/core/AssemblySolve.{h,cpp}`
  (`MassItem`, groups, `MassProperties`), `src/core/io/SerializeAssembly.cpp`,
  `src/core/io/SerializeFeatures.cpp`, `src/core/io/SerializationInternal.h`
  (`kVersionPending`).
- `src/remote/RemoteInspection.cpp` (`mass_properties`),
  `src/remote/RemoteModeling.cpp` (`set_part_mass`, `basis`),
  `src/remote/RemoteAssembly.cpp` (items, groups), each with its
  `MethodDoc` row.
- `src/core/Requirements.{h,cpp}`, `src/remote/RemoteRequirements.cpp`,
  `src/core/PartMeasures.{h,cpp}`.
- `src/ui/`: the occurrence tree's Mass items node, the Properties dock's
  totals by source, the BOM panel's star for a part mass.
- `generators/fs_ev/`: `fs_car_mass.py` (deleted), `stage_car.py`,
  `stage_systems.py`, `stage_accumulator.py`, `fs_tilt.py`,
  `fs_dynamics.py`, the part builders that set overrides.
- Docs: `docs/inspect/README.md` (mass properties, mass overrides),
  `docs/assemblies/README.md` (mass items, groups, part sources),
  `docs/requirements/README.md` (the rows), `docs/modeling/design-realism.md`
  (mass is honest: what an item is for and what it is not),
  `docs/versioning/format.md`, the generator's README.

## Stages

| # | what | agent-days |
|---|---|---|
| 0 | Generator only: group 1 onto overrides that exist; the app's total and the receipt's agree | 1 |
| 1 | The part mass (`set_part_mass`, `from_source`), `basis`, `by_source` | 2 |
| 2 | Mass items: model, `MassProperties`, RPCs, format, the tree node and marker | 3 |
| 3 | Groups, `groups` / `ungrouped`, `occurrences` / `except` | 2 |
| 4 | The requirement kinds and selectors | 1.5 |
| 5 | The generator on all of it; `fs_car_mass.py` deleted | 1.5 |

Stage 0 comes first whatever else is built: it removes most of the Python
and shows what is truly left for the app.

## Verification

- `tests/test_mass_budget.cpp`, each through `assembly::MassProperties`
  and the RPC's answer: two 1 kg blocks and a 1 kg item between them weigh
  3 kg with the centre at the item and the inertia of three point-like
  masses by hand; an item riding on an occurrence moves with it, and with
  its mirrored copy lands at the mirror image; an item in a sub-assembly
  placed twice counts twice, at both places; `spread_over` raises the
  named occurrences' mass and leaves the centre where theirs was; an item
  on a deleted occurrence makes the total unknown and is named;
  `items: false` is the total before.
- A part mass over three bodies shares by volume, keeps a body's own
  `mass_g`, and follows a body added afterwards; `from_source` moves when
  the source's catalogue mass is edited; the mirrored hand weighs the
  same with its centre reflected.
- Groups: every leaf is in exactly one row or in `ungrouped`, the rows
  sum to the total, a nested group takes its leaves from the outer one, a
  double claim is refused.
- `tests/mass_budget_smoke.py`: the requirement kinds pass and fail on an
  edit and go stale; refusals (an item with no place, both forms, a
  centre asked where a mass is unknown, an unknown `basis`); undo of each
  verb. `rpc_units_gate`, `refused_calls_smoke` and
  `regen_honesty_smoke` pass. Goldens `vNEXT-part-mass`,
  `assembly/vNEXT-mass-items`, `assembly/vNEXT-mass-groups`.
- The car: after stage 0 the app's total equals the receipt's corrected
  mass, centre and inertia to the receipt's rounding; after stage 5 the
  tilt, dynamics and lap-time receipts are unchanged from the numbers
  they read today.
