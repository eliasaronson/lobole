# The FS EV's tractive system: the wiring and enclosures in the rain

The tractive system outside the TSAC is built and its ratings, discharge,
measuring points, HVD and grounding are rows
([the README](../../generators/fs_ev/README.md#the-tractive-system-outside-the-tsac)).
This plan is what the rules ask of the TS wiring and enclosures that no
row checks: where a broken cable can reach, what a finger or the rain
can reach, and what holds each cable's end.

## The problem

- **EV 4.4.3's reach clause is not checked.** TS wiring outside the RPE
  must be "not able to reach the cockpit opening or the driver regardless
  of where it breaks". `stage_systems.harness_lengths` checks only that
  the phase cables outboard of the frame are near their straight length.
  (The interlock routed along the TS wiring and a suspension member is
  [formula-student-ev](formula-student-ev.md) item 9.)
- **EV 4.5.1's probe is checked at one opening.** Live parts must be
  untouchable by a 6 mm, 100 mm insulated probe with the enclosures in
  place; `fs_cov2` checks the TSAC's fan openings only. The inverter
  enclosure, the TS junction box, the data logger's enclosure, the HVD's
  housing, the TSMP panel under its cover and every gland are not.
- **Nothing predicts the rain test** (EV 4.5.4 / IN 9: the TS active,
  water sprayed from any direction for 120 s and 120 s, no IMD trip).
  The TSAC is air-cooled through its lid, its fans running (IN 9.2.1);
  no row says which enclosure openings and connectors the water reaches
  with the bodywork on, and the bought TS parts' IP ratings are not
  recorded in their sources (the HVD's is, in `fs_hv`).
- **EV 4.5.8's 200 N is not checked**: TS wiring outside an enclosure
  must be mounted at each end to take 200 N without straining the crimp
  (bodywork is not an enclosure). The cable ends are clamped
  (`D.joint("clamp", ...)`); nothing says a clamp's rating.
- **The HV DC cables' bend radii are not checked** (README "What is
  checked, and where"); the phase cables' are, over the motion.

## The shape of the fix

1. **EV 4.4.3's reach**: for each TS cable outside the RPE, its free
   length on either side of every point along it (to the next clamp, at
   the suspension's worst pose) swung about that point as a sphere; a
   row per cable that the sphere misses the cockpit opening's template
   (T 4.1.1) and the driver's body. A cable that fails gets a clamp
   added at the point that shortens its longest free length.
2. **The probe on every TS enclosure**: each enclosure's openings (vents,
   gland bores, gaps at lids and covers, the TSMP cover closed) as the
   app finds them in the built part, each against a 6 mm cylinder 100 mm
   long pushed in along the opening's axis; a row per enclosure, failing
   on any live part the probe's tip reaches. Live parts are the TS parts
   inside the enclosure (tagged so in `fs_hv`).
3. **The rain**: `line_of_sight` from a sphere of directions outside the
   car (the bodywork on, the car on its jacks with every driven wheel
   removed as IN 9.2.3 sets it: here all four, so the hub motors and
   their leads are open to it) to each TS enclosure's openings and each
   TS connector outside an enclosure; every one a line reaches must have
   an IP rating of IPX4 or better (splashing from any direction: IN 9.2.6
   asks rain, not a jet) recorded in its `bought(...)` source from its
   datasheet, or a cover. A row per opening; `fs_rules`' `test` rows for
   IN 9 and EV 4.5.4 then name it in `predicts`
   ([the rules as requirements](../../generators/fs_ev/README.md#the-rules-as-requirements)).
4. **EV 4.5.8**: each TS cable end's clamp or gland as a bought part with
   its retention force from its datasheet (a P-clip's, a gland's pull-out
   rating), a row that every end holds 200 N or more.
5. **The HV DC cables' bend radii** against the cable maker's minimum
   (`fs_systems_calc.CABLE`), the same row the phase cables have.

## Files

`generators/fs_ev/`: `fs_hv.py` (the enclosures' live parts and
openings, the clamps' ratings, the IP ratings in the sources),
`stage_systems.py` (`harness_lengths` becomes the reach row; the probe
and rain rows), `fs_sight.py` (the rain's directions and targets),
`fs_systems_calc.py` (the DC cables' minimum radius), `fs_cov2.py` (EV
4.5.1 moves out to the per-enclosure row), `fs_rules.py`.

## Verification

`python3 generators/fs_ev/build.py --port <port>`: EV 4.4.3, EV 4.5.1,
EV 4.5.8 and the rain rows are carried and pass, each naming the cable,
enclosure or opening it checked; the probe row fails when the TSMP
cover is left open (a negative control), and the reach row fails for a
phase cable with its last clamp removed.
