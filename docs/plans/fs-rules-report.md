# The FS EV's rules report carries the rulebook

The car in `generators/fs_ev/` ([its README](../../generators/fs_ev/README.md#the-rules-as-requirements))
reports its rules from `fs_rules.py`. This plan makes that report count
the rulebook rather than what the table happens to hold, and gives every
physical test at the event a row that says what predicts it.

## The problem

- **The report counts what it carries.** `fs_rules.py` holds the rules a
  module checks; a second table in `rules_report.md` lists the rules the
  stages check that `fs_rules.py` does not carry, and the design rules in
  neither table are invisible. A pass count says nothing about them.
- **The physical tests have no rows.** Egress in 5 s (T 4.11.1), the
  steering's free play (T 2.8.4), the firewall's screwdriver test
  (T 4.8.7's second layer), the tilt (IN 7), the rain test (EV 4.5.4 /
  IN 9) and the brake test (IN 11.1) are passed or failed at the event,
  and the report neither lists them nor says what in the model predicts
  each.
- **The brake test is not predicted.** IN 11.1.1 asks that all four
  wheels lock, with regeneration off (IN 11.1.3). `corner.json`'s
  `brake` sizes the system for 1.5 g at 360 N pedal force; nothing states
  the pedal force that locks each axle at the ends of the balance bar's
  range, against T 6.1.10's 2 kN.
- **EV 2.2's limits are not rows.** 80 kW at the TSAC's outlet (EV 2.2.1)
  and 500 A are derived in `fs_spec.parallel_derivation` and the lap
  model's power map, but `fs_rules.py` carries neither.

## The shape of the fix

1. **Every T, EV and IN design rule is a row in `fs_rules.py`**, with a
   kind: a check (`geo`, `koz`, `fem`, `mass`, `calc`), `doc` (a document
   the team submits, naming it), or a new `test` (a physical test at the
   event, naming the requirement or computation that predicts it, or
   saying that nothing in the model can). The stage-checked rules of the
   second table move into `fs_rules.py`, so the report is one table.
   The rule list comes from `scratch/fs_ev/rules/digest.md` and is
   checked against `rules.txt`; a rule that applies to no part of this
   car (a combustion rule, a class it does not enter) is a row of kind
   `n/a` with the reason.
2. **`build.py` refuses a rule the digest lists and `fs_rules.py` lacks**,
   so the table cannot fall behind the rulebook again; the report's
   header counts by kind.
3. **The brake test as a `calc` row** (`fs_brakes.py`): from the master
   cylinders, the balance bar's range, the calipers, the discs' effective
   radius, the tires' friction and the car's mass and CoG with the
   driver, the pedal force at which each axle locks, at both ends of the
   bar's range and with no regenerative torque; it passes when both axles
   lock under 2 kN at some setting the bar allows. Its negative control is
   the bar at the end that locks the rear first, which must report the
   front's force.
4. **EV 2.2.1 and the 500 A limit as `calc` rows** from the power map the
   inverters are set to (`fs_spec`) and the pack's peak current.
5. **The `test` rows**: T 4.11.1, T 2.8.4 and T 4.8.7's penetration test
   ("not predictable by the model"); IN 7 pointing at T 2.9.3's row
   (`fs_tilt`); EV 4.5.4 / IN 9 pointing at the rain prediction of
   [fs-ts-wiring](fs-ts-wiring.md); IN 11.1 at item 3.

## Files

`generators/fs_ev/`: `fs_rules.py` (the rows and the `test` and `n/a`
kinds), `build.py` (the one table, the refusal, the counts by kind),
`fs_brakes.py` (the lock forces), `fs_spec.py` (EV 2.2), and the stage
modules whose rules move from the second table (`stage_accumulator.py`,
`stage_systems.py`, `stage_aero.py`, `stage_controls.py`,
`stage_corner.py`), which report against the carried id.

## Verification

`python3 generators/fs_ev/build.py --port <port>`: `rules_report.md` has
one table; deleting a row from `fs_rules.py` that the digest lists fails
the build naming the rule; every row has a kind and none is "not
checked" without one; the brake row states both axles' lock forces at
both ends of the bar and its negative control reports the front's; EV
2.2.1's row reads the power map's peak against 80 kW.
