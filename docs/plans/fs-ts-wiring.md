# The FS EV's tractive system: what the enclosures, the rain and the cable ends still ask

The tractive system outside the TSAC is built, and its ratings,
discharge, measuring points, HVD, grounding, EV 4.4.3's reach, the HV DC
runs' bends and EV 4.5.1's probe are rows
([the README](../../generators/fs_ev/README.md#the-tractive-system-outside-the-tsac)).
This plan is what the rules ask of the TS wiring and enclosures that no
row checks yet: what the rain can reach, what holds each cable's end.

## The problem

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
  The glands' own sheet does not show it: Lapp rates the SKINTOP MS-SC-M
  BRUSH's strain relief only as class A of EN 62444, no force stated.

## The shape of the fix

1. **The rain**: `line_of_sight` from a sphere of directions outside the
   car (the bodywork on, the car on its jacks with every driven wheel
   removed as IN 9.2.3 sets it: here all four, so the hub motors and
   their leads are open to it) to each TS enclosure's openings and each
   TS connector outside an enclosure; every one a line reaches must have
   an IP rating of IPX4 or better recorded in its `bought(...)` source
   from its datasheet, or a cover. A row per opening; `fs_rules`' `test`
   rows for IN 9 and EV 4.5.4 then name it in `predicts`.
2. **EV 4.5.8**: each TS cable end's clamp or gland as a bought part with
   its retention force from its datasheet (a P-clip's, a gland's
   strain-relief rating), a row that every end holds 200 N or more.

## Files

`generators/fs_ev/`: `fs_hv.py` (the enclosures' openings, the clamps'
ratings, the IP ratings in the sources), `stage_systems.py` (the rows),
`fs_sight.py` (the rain's directions and targets), `fs_rules.py`.

## Verification

`python3 generators/fs_ev/build.py --port <port>`: EV 4.5.8 and the rain
rows pass, each naming the cable, enclosure or opening it checked.
