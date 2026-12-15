# The Formula Student EV against the whole rulebook

A walk of every T, EV and IN rule of FS Rules 2027 v1.1
(`scratch/fs_ev/rules/rules.txt`) against the car in `generators/fs_ev/`
([its README](../../generators/fs_ev/README.md)) left these plans, each
one agent round on one area of the car. Every one of those rules is
already a row of `fs_rules.py` (a check not yet made names its plan in
the row: [the rules as
requirements](../../generators/fs_ev/README.md#the-rules-as-requirements)):

- [fs-firewall-and-coolant](fs-firewall-and-coolant.md): what T 4.8.2's
  and T 7.2.3's lines of sight leave (the rear brake trunk's and the LV
  loom's passes, the coolant shield's cut-outs, the sidepod's front). The
  catch cans (T 7.2.6, T 7.2.8, T 7.2.9) and the vents at the tilt are
  checked ([the README](../../generators/fs_ev/README.md#cooling-two-circuits-a-radiator-in-each-sidepod)).
- [fs-ts-wiring](fs-ts-wiring.md): EV 4.4.3's reach, EV 4.5.1's probe at
  every TS enclosure, the rain test (EV 4.5.4 / IN 9), EV 4.5.8, the HV
  DC cables' bends.
- [fs-bodywork-sight-markings](fs-bodywork-sight-markings.md): the lamps
  and the driver's field of vision by line of sight, the markings, T
  2.3.2, T 8.2.4 and T 2.1.3 on the whole car.
- [fs-frame-rules](fs-frame-rules.md): T 3.2.6, T 3.8.6, T 3.8.7, T
  4.4.1, T 4.2.3 in views, the spigot joints as bodies, the steel's grade
  (T 3.2.2).
- [fs-fasteners-and-bom](fs-fasteners-and-bom.md): T 10.1.2, T 10.1.3, T
  10.1.5, T 10.2.4, T 10.2.5, one purchase a BOM row (S 3.4.1).
- [fs-documents](fs-documents.md): the SE3D, the SES, ASES and IAD
  inputs, the ESF's shutdown order and TS single-line, the three
  drawings.

What the car's other plans hold stays there:
[formula-student-ev](formula-student-ev.md) (the TSAL's EV 4.10.8, the
interlocks along the TS wiring, the bought parts, the mass) and
[fs-dynamics](fs-dynamics.md) (the front coolant tails and motor lead
over the motion, T 7.2). The autonomous system (T 14, T 15; the DV
events, 150 of the class's 1000 points) is in no plan: it changes the
shutdown circuit, the brakes, the steering column and the switch panel,
and is several rounds of its own.
