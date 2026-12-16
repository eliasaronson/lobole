# The FS EV's tractive system: what the enclosures, the rain and the cable ends still ask

The tractive system outside the TSAC is built, and its ratings,
discharge, measuring points, HVD, grounding, EV 4.4.3's reach and the HV
DC runs' bends are rows
([the README](../../generators/fs_ev/README.md#the-tractive-system-outside-the-tsac)).
This plan is what the rules ask of the TS wiring and enclosures that no
row checks yet -- what a finger or the rain can reach, what holds each
cable's end -- and the DC runs' bends, which their row now fails.

## The problem

- **The HV DC runs bend tighter than the cable allows.** `HV DC cables'
  bends (design)` fails: the four Coroplast 9-2611 16 mm2 runs are drawn
  on an 8 mm former, and the runs from the TSAC to the junction box have
  corners close enough to admit 3.8 mm, against 4 x the cable's 10.2 mm
  OD (40.8 mm: LAPP's figure for the same construction, assumed;
  Coroplast's sheet for 9-2611 is not read).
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
  (`D.joint("clamp", ...)`); nothing says a clamp's or a gland's rating.

## The shape of the fix

1. **The DC runs laid on the cable's radius**: each corner of
   `fs_hv.dc_runs`' runs given legs of at least R tan(half its turn)
   either side, R the cable's minimum, on a former of R, through the
   junction box's floor glands and the firewall's grommets where they
   are. Coroplast's minimum for 9-2611 read first and put in
   `fs_systems_calc.CABLE["hv_dc_16"]` with its source.
2. **The probe on every TS enclosure**: each enclosure's openings (vents,
   gland bores, gaps at lids and covers, the TSMP cover closed) against a
   6 mm probe 100 mm long pushed in along the opening's axis: seven
   parallel rays (its axis and six on its 3 mm radius) from points 6 mm
   outside each face, the probe reaching a live part when all seven pass
   the enclosure and its axis meets the part within 100 mm. A row per
   enclosure; live parts are the TS parts inside it (tagged so in
   `fs_hv`). `fs_cov2`'s EV 4.5.1 moves into it.
3. **The rain**: `line_of_sight` from a sphere of directions outside the
   car (the bodywork on, the car on its jacks with every driven wheel
   removed as IN 9.2.3 sets it: here all four, so the hub motors and
   their leads are open to it) to each TS enclosure's openings and each
   TS connector outside an enclosure; every one a line reaches must have
   an IP rating of IPX4 or better recorded in its `bought(...)` source
   from its datasheet, or a cover. A row per opening; `fs_rules`' `test`
   rows for IN 9 and EV 4.5.4 then name it in `predicts`.
4. **EV 4.5.8**: each TS cable end's clamp or gland as a bought part with
   its retention force from its datasheet (a P-clip's, a gland's
   strain-relief rating), a row that every end holds 200 N or more.

## Files

`generators/fs_ev/`: `fs_hv.py` (the DC runs, the enclosures' live parts
and openings, the clamps' ratings, the IP ratings in the sources),
`stage_systems.py` (the probe and rain rows), `fs_sight.py` (the rain's
directions and targets), `fs_systems_calc.py` (the DC cable's minimum
radius), `fs_cov2.py` (EV 4.5.1 moves out to the per-enclosure row),
`fs_rules.py`.

## Verification

`python3 generators/fs_ev/build.py --port <port>`: `HV DC cables' bends
(design)`, EV 4.5.1, EV 4.5.8 and the rain rows pass, each naming the
cable, enclosure or opening it checked; the probe row fails when the
TSMP cover is left open (a negative control).
