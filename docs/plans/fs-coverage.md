# The Formula Student EV against the whole rulebook

A walk of every T, EV and IN rule of FS Rules 2027 v1.1
(`scratch/fs_ev/rules/rules.txt`) against the car in `generators/fs_ev/`
([its README](../../generators/fs_ev/README.md)) left these plans, each
one agent round on one area of the car. Every one of those rules is
already a row of `fs_rules.py` (a check not yet made names its plan in
the row: [the rules as
requirements](../../generators/fs_ev/README.md#the-rules-as-requirements)):

- [fs-ts-wiring](fs-ts-wiring.md): the rain test (EV 4.5.4 / IN 9), EV
  4.5.8.
- [fs-frame-rules](fs-frame-rules.md): T 3.8.7 and the spigot joints as
  bodies.
- [fs-documents](fs-documents.md): the SE3D, the SES, ASES and IAD
  inputs, the ESF's shutdown order and TS single-line, the three
  drawings.

What the car's other plans hold stays there:
[formula-student-ev](formula-student-ev.md) (the TSAL's EV 4.10.8, the
interlocks along the TS wiring, the bought parts, the mass) and
[fs-dynamics](fs-dynamics.md) (the front motor lead over the motion). The autonomous system (T 14, T 15; the DV
events, 150 of the class's 1000 points) is in no plan: it changes the
shutdown circuit, the brakes, the steering column and the switch panel,
and is several rounds of its own.
