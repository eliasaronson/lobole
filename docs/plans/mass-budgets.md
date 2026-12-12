# Mass budgets: the FS EV generator on them

The app now holds a design's whole mass budget: a part's own mass
(`set_part_mass`, `from_source`) and where each number came from
([a part's mass](../inspect/README.md#a-parts-mass)), mass with no body
([mass items](../assemblies/README.md#mass-items)), a total read in groups
that sum to it ([mass groups](../assemblies/README.md#mass-groups)) and
requirements on a group's mass, centre and inertia
([mass budgets](../requirements/README.md#mass-budgets)). The FS EV
generator uses none of it yet.

## The problem

The car's receipt is the app's totals of `Car` and `Car with driver`
(`stage_car.measure`), every correction already an override set where its
part is built. What is still Python:

1. **The planetaries** are point masses at the four wheel centres, added
   to the app's total in `stage_car.measure` because nothing in the
   document holds them: the app's own total is short by them (247.65 kg
   against the receipt's 254.89 kg without the driver).
2. **`NOT_MODELLED_KG`** (`fs_car_mass.py`: the TSAC's internal HV leads,
   busbars and AMS harness, 0.7 kg) is an allowance in a dict beside the
   total, in neither its centre nor its inertia.
3. **Bought parts' datasheet masses** are shared among their bodies by
   volume by hand in `stage_systems` (`set_mass_override` per body).
4. **The systems budget**: `fs_car_mass.system_of` / `systems_group` sort
   leaves into rows by name, `stage_car` sums them into `by_system` and
   compares the car and the frame with targets in Python; `fs_tilt` and
   `fs_dynamics` read `by_system` from the receipt. `client_check`
   (`fs_car_mass.leaves`, `mass_model`: the numpy walk of the occurrence
   tree) re-derives the total as a cross-check.

## The shape of the fix

1. The planetaries become mass items on the corner sub-assembly, riding on
   the upright at the wheel centre (`add_mass_item`, `basis: datasheet`),
   so each corner's placement, the mirrored ones too, carries its own;
   `NOT_MODELLED_KG` becomes a mass item of the accumulator, `basis:
   estimate`, spread over the TSAC's cells.
2. Bought parts weigh `set_part_mass {from_source: true}` where a source
   holds `catalogue_mass_g`; the volume-sharing loop in `stage_systems`
   goes.
3. `systems_group` becomes `set_mass_groups` on `Car`, the targets mass
   requirements on its groups (`group`), and the without-driver figures a
   selection (`excluding` the driver). The receipt's `by_system` is read from
   `mass_properties`' `groups`, so `fs_tilt` and `fs_dynamics` read the
   same rows.
4. `fs_car_mass.py` is deleted with `client_check` once the receipt is
   the app's answer alone: its cross-check matched to 0.0 % on every axis
   in the round that moved the corrections onto overrides.

## Files

`generators/fs_ev/`: `stage_car.py`, `stage_systems.py`,
`stage_accumulator.py`, the corner stage (the planetary items),
`fs_tilt.py`, `fs_dynamics.py`, `fs_car_mass.py` (deleted), and the
generator's README.

## Verification

A full build (`generators/fs_ev/build.py`): the app's total of `Car` is
the receipt's to its rounding, with the planetaries and the allowance in
it (254.89 + 0.7 kg without the driver), and the tilt, dynamics and
lap-time receipts are unchanged from the numbers they read before.
`check_requirements` on `Car` passes the systems' budgets.
