# A Formula Student EV to the 2027 rules

A whole car, designed and checked against FS Rules 2027 v1.1: a steel space
frame, pushrod suspension on double wishbones, four corners with a hub motor
and a planetary reduction in a machined upright, a 140s3p accumulator in a
welded aluminium container, steering, pedals, seat, firewall and head
restraint, front and rear wings, the undertray with its diffuser, the nose
and the sidepods, and the assembled car with a driver in it.
Every dimension comes from a few choices in `fs_spec.py` and carries its
source: a rule ID, a datasheet, or the computation it came from. What the app
measures is the app's; what the generator computes itself is labelled so.

What is not built yet (vendor STEPs for the bought parts) is in
[the plan](../../docs/plans/formula-student-ev.md).

## Running it

Against your own instance, never the human's:

```sh
port=$(python3 tools/scratch_port.py)
systemd-run --user --scope -p MemoryMax=8G tools/headless-preview.sh --start $port
tools/nix-run "python3 generators/fs_ev/build.py --port $port"
tools/headless-preview.sh --stop $port
```

`build.py` runs the stages in order (frame, suspension, corner, accumulator,
controls, aero, car), each its own script. A stage runs only when something
it is built from changed since its last run: its key hashes the generator
modules it imports (followed through the imports), the JSON beside them and
the projects of the stages it opens (`scratch/fs_ev/cache/build_keys.json`).
An unchanged stage keeps its receipt. Each stage also caches its own app
studies, so a stage that does run re-solves only what moved.

- `--only car,report` runs some stages; `--only report` rebuilds the rules
  report from the receipts without an instance.
- `--force frame` runs a stage whose inputs did not change.
- `--dry-run` runs nothing: it says which stages are fresh and which are
  stale (and which of their inputs are newer than the receipt), and writes
  the rules report from the receipts as they are.
- Each stage runs on its own too: `python3 generators/fs_ev/stage_<x>.py
  --port <port>`; they take `--recompute` (re-solve cached studies) and
  `--no-studies` where they have studies.

A cold build is about an hour, most of it the stages' studies (aero ~29 min,
accumulator ~12 min). The car stage builds its project in ~5 min (the
wings' fillets ~2.5 min, the frame ~1.5 min) and caches it on its inputs;
measuring, the clash sweep and the renders of a cached car take under a
minute.

## Modules

| module | what |
|---|---|
| `fs_spec.py` | the top-level choices, the targets (`TARGET`), the cell, the accumulator's envelope, the suspension's pickup envelope |
| `fs_rules.py` | the rulebook as data: each checkable rule's ID, values, how it is checked and which module checks it |
| `fs_templates.py` | Percy (T 4.3), the cockpit opening and cross-section templates, the tire keep-out zones and the aero box, as bodies |
| `fs_frame.py` (+ `fs_frame_sizes.json`) | the frame's node graph designed from the templates, the pickups and the accumulator, each member's role and its tube; built with the tube system |
| `fs_frame_beam.py` | the frame's analysis on the app's beam study: the torsion, the car's design cases, every rule load case, the suspension's loads resolved to the pickups, the sizing |
| `fs_frame_fem.py` | the generator's own beam model, kept for the torsion's cross-check |
| `fs_hardpoints.py` (+ `.json`) | the suspension hardpoints, searched against kinematic targets inside the frame's pickup envelope |
| `fs_suspension.py` | the suspension's parts and assembly, its mates and motion studies |
| `fs_corner.py`, `corner_upright.py`, `corner_assembly.py` | motor, planetary, bearings, brake; the upright's topology study and its machined form; the corners on the suspension |
| `fs_accumulator.py` | cells, segments, the container in sheet metal, its mounts on the frame |
| `fs_controls.py` | steering geometry, pedal box and master cylinders, seat, firewall, head restraint |
| `fs_aero.py` | front and rear wings from the Selig S1223, endplates, pylons |
| `fs_bodywork.py` | the undertray and diffuser (sandwich zones, mounts, vents, its T 8.3 cases), the nose over the impact attenuator (T 2.3.4), the sidepods; its own module because `fs_hardpoints.py` imports `fs_aero.py`, so an edit there re-keys every stage |
| `fs_car.py` | the whole car in one project, from the stages' build functions (below) |
| `fs_laptime.py` | the generator's own lap-time, energy and cell-heating model (point-mass QSS) behind the accumulator and power-map decision; no app |
| `fs_car_mass.py` | the car's mass model: the app's per-part rows, corrected where a solid is an envelope, combined into mass, CoG and inertia |
| `stage_*.py` | one script per stage: build, check, write the receipt |
| `build.py` | every stage in order, the overall receipt, the rules report |

## Receipts

Everything lands in `scratch/fs_ev/` (generated, untracked):

- `<stage>.json` per stage: every check with its value, every study with
  its solver and wall time, a timing row per step, and the rules the stage
  proved (`rules`, as `fs_rules.report` rows).
- `fs_ev.json`: per stage, ran or reused (and why), its key, wall time and
  headline numbers; the car's targets table; the rules report's totals.
- `rules_report.md` / `.json`: every row of `fs_rules.py` with pass / fail /
  not checked / not checkable and the stage and value that decided it, and
  the rules the stages checked that `fs_rules.py` does not carry.
- `car.json`: the car's mass (as modelled and corrected), CoG, inertia,
  splits, tilt, ground clearance, the clash sweep, the BOM, the renders.
- `car.lob` (the car), `fs_ev_bom.csv`, `renders/` (3/4 front, side, top, a
  section through the cockpit, `front_steer.mp4`).
- `laptime.json`: `fs_laptime.py`'s events, endurance sweep (power limit x
  braking strategy x cooling), points and sensitivities.
- `friction-*.md`: what the app made hard, per stage; `coordination.md`:
  what the stages asked of each other.

## How the car is put together

`fs_car.py` designs nothing. It starts from the corner stage's project
(`corner_on_suspension.lob`: the suspension with the left corners fastened to
its uprights, mates and motion studies included) and calls each stage's own
build functions into it: `stage_frame.build_frame`, `stage_accumulator`'s
part builders and assemblies, `stage_controls`' builders,
`fs_aero.build_wing`, `fs_bodywork`'s builders. The top assembly `Car`
places sub-assemblies at the identity (every stage models in the car
frame): `Frame (car)` (the frame and the accumulator's weld-on tabs),
`susp_front`, `susp_rear`, `Accumulator`, `Cockpit (car)`, `Aero (car)`,
`Bodywork (car)` (undertray, nose, sidepods), and a `Driver`. The
suspension's frame and upright stand-ins are hidden, which also takes them
out of the mass.

- **The right corners are mirror images.** The app places an occurrence by a
  rotation, never a reflection, so each left corner part becomes a Derived
  copy, a mirror Pattern about the car's centre plane expressed in the part's
  own frame, and a second Derived of the copy alone; it is placed with the
  left part's transform and fastened (`derive: twist`, on a mirrored `spin`
  frame) to the right upright, so the suspension's studies carry it. The
  receipt asserts no fastened part moved when the mates solved.
- **The driver** is a body per segment, sized on Percy (hip and shoulder
  discs 200 mm, helmet 300 mm), legs to the pedal face, hands on the wheel's
  rim. Its 75 kg is set per segment by Winter's fractions in the mass model,
  not by a material.
- **The planetaries** live in the corner stage's own project; the car weighs
  them as a point mass at each wheel centre (sun, 3 planets on their pins,
  ring: 1.81 kg a corner; the carrier's plate is the hub's).

## The car as measured (2026-11-29, with the bodywork)

Mass and CoG are combined from the app's per-part rows (`fs_car_mass.py`),
because the app's assembly total weighs envelopes as solids (324.8 kg).
The inertia is the app's: the assembly total's `inertia_g_mm2` (about the
as-modelled car's mass centre) moved to the car's origin, each corrected
body's difference (corrected minus as modelled) added there with the
planetaries' point masses, and moved to the corrected CoG
(`stage_car.app_inertia`). The client-side combination of the same rows is
kept beside it as the cross-check: as modelled it matches the app's total
to 0.0 % on every axis, and the corrected numbers agree to 0.03 kg m^2.
Corrections: tires 3.8 kg
and wheels 2.4 kg (class estimates, not datasheets: the model's tire is a
solid torus), the motor 3.55 kg (AMK datasheet), the seat by its layup, the
head restraint pad as foam, the accumulator by `stage_accumulator`'s own
correction (cells at their datasheet mass), the undertray by its layup
(the app weighs its 5 / 10 mm sandwich as solid CFRP).

| what | value | target | result |
|---|---|---|---|
| mass without driver, modelled parts | 185.9 kg | <= 205 | pass |
| the same plus a 29 kg allowance for what is not modelled | 214.9 kg | <= 205 | miss |
| mass with driver | 260.9 kg | | |
| CoG with driver (x from the front axle, z up) | 826.1, 0.4, 289.1 mm | z <= 270 | miss |
| CoG without driver | 921.2, 0.6, 247.9 mm | | |
| front / rear, with driver | 46.4 / 53.6 % | 45-49 % front | pass |
| left / right | 50.0 / 50.0 % | | |
| tilt (T 2.9.3), static rigid criterion | h 289 < 344 mm (0.289 x 1190); tips at 64.1 deg | 60 deg | pass |
| lowest non-tire point, static with driver | 36.0 mm (the undertray's underside; next the front wing's endplate bead, 38.8) | >= 30 (T 2.2.1), 35 target | pass |
| yaw / pitch / roll inertia about the CoG, without driver (app) | 126 / 106 / 35 kg m^2 | | |
| with driver (app) | 140 / 123 / 40 kg m^2 | | |
| torsional stiffness (frame, beam model) | 2864 Nm/deg | >= 2500 | pass |
| frame mass with tabs | 44.0 kg | <= 30 | miss |

The table is the car stage's last run, before the frame round
([The frame](#the-frame)): that round changed the frame, the seat (50 deg)
and the accumulator's box, and the car's own rows follow when the car
stage runs on them.

The allowance (`fs_car_mass.NOT_MODELLED_KG`, generator estimates): inverters
7, cooling 6, wiring 6, LV electronics 3, the footwell's floor closeout and
the bodywork's fixings 1, brake lines and fasteners 3, belts and impact
attenuator 3 kg. The bodywork row was 8 kg ("bodywork, undertray, floor
panel"); the modelled undertray, nose and sidepods (6.0 kg) replace all of
it but the footwell floor ahead of the undertray and the fixings.

### Mass budget per system

| system | corrected kg | app kg (as modelled) | of it bought | CoG z mm |
|---|---|---|---|---|
| frame (82 tubes, 8 tabs) | 44.0 | 44.0 | 0 | 361 |
| suspension (wishbones, rods, rockers, dampers, ARBs, rack) | 8.1 | 8.1 | 2.4 | 233 |
| corners x4 (wheel, tire, upright, motor, planetary, hub, bearings, disc, caliper) | 61.5 | 119.5 | 42.2 | 199 |
| accumulator (cells, container, mounts) | 45.4 | 44.9 | 37.5 | 156 |
| controls and cockpit | 11.7 | 21.0 | 2.1 | 339 |
| aero (two wings) | 9.2 | 9.2 | 0 | 472 |
| bodywork (undertray 3.8, sidepods 1.7, nose 0.6) | 6.0 | 21.3 | 0 | 115 |
| driver | 75.0 | 64.0 | | 391 |

"Bought" is the motors, bearings, calipers, wheels and tires, dampers,
master cylinders, the cells and the TSAC's electrical parts, the steering
wheel. No competitive car's budget is cited: the reference is the spec's own
target (205 kg without driver, 30 kg frame).

### Rules

`rules_report.md`: of the 63 rows in `fs_rules.py`, 61 pass and 2 are
documentation (the SES equivalency), which CAD cannot check. The stages checked 26 rules `fs_rules.py` does not
carry (EV 5.3.3, EV 5.5.11/14/18, T 2.1.4, T 2.3.3, T 2.3.4, T 2.4.1, T 2.5.1,
T 2.6.4, T 3.19.4, T 3.20.2, T 4.8.2/7, T 5.7.2, T 6.1.10, T 7.3.2/4,
T 8.3.1/2, T 2.9.3 here, …): 24 pass and 2 are not checked (T 2.8.4
steering free play and T 6.1.13 / T 6.2 / T 11.8.4 pedal electrics: not
geometry).

### Bodywork

`fs_bodywork.py`, checked in the aero stage (`aero.json` `bodywork`,
`requirements`, `studies`), placed in the car as `Bodywork (car)`.

- **Undertray**: its underside at z 36 (T 2.2.1's 30, 1 mm over the 35 mm
  target) from x 290 (behind the front tires' keep-out) to the frame's rear
  plane, |y| <= 490 (9.75 mm inside the rear tires' inboard plane). A 5 mm
  CFRP/Nomex sandwich under the frame (its top 1.3 mm under the rails'
  42.3), 10 mm outboard of it; a 12 deg diffuser ramp to x 1950 (T 8.2.3a's
  limit less 43 mm) with a 3 mm fence on each side; four 30 mm vents
  (T 2.3.3). 3.8 kg by its layup. Held at 18 mounts on the lower rails and
  the floor crosses (fixed patches in the FEM; the tabs are not modelled).
- **T 8.3 on the undertray** (GPU, ~20 s a case, 720k DOF): 200 N over
  225 cm^2 deflects 1.0-1.6 mm (<= 10), 50 N at a point 1.1-2.6 mm (<= 25).
  The model is the panel solid at the 10 mm sandwich's bending stiffness:
  upper bounds, except that core shear is not in it.
- **Nose**: a 1.2 mm CFRP skin over the impact attenuator from x -730 to
  4.3 mm ahead of the bulkhead, its tip's whole perimeter rounded 40 mm and
  every other surface sloping under 23 deg from the forward direction
  (T 2.3.4). 0.55 kg; 21 mm clear of the IA envelope, 7 mm of the front
  wing.
- **Sidepods**: 1.2 mm CFRP skins from x 320 to 1130, 8 mm outboard of the
  side impact structure's tubes to |y| 480, open toward the frame and onto
  the undertray. 1.7 kg the pair.
- Aero box: the undertray and sidepods are held to T 8.2 like the wings
  (the box now carries T 8.2.1c, the tire-top plane between the front
  tires and the head restraint). A copy of the undertray lowered 10 mm is
  the negative control: it fails T 2.2.1 at 26 mm, as it must.
- No downforce is claimed or estimated for the floor (no CFD).

### Clashes

The whole car at static: a mesh-screened sweep over every level of the tree
(2 s), then the exact boolean for each flagged pair, resolved to its leaves
(80 pairs, 17 s). The exact check runs only where the screen's triangles
cross, because the screen settles every other pair by its exact distance.
None is left to resolve. 25 overlaps are joints or fits by design, each
named in the receipt with its reason (`stage_car.DESIGNED`): the ball
joints' housings in the uprights' clevises, the rack's ends on the tie rods,
the toe links' rod ends in their clevises, each damper's shaft in its body,
the pushrod's and damper shaft's eyes at the rocker, the TSAC brackets on
the container's wall envelopes, the master cylinders through the pedal
box's plate and on the balance bar, and the driver stand-in on the pedals.
33 pairs touch (parts that sit on, or are welded to, each other).

What the whole-car pass first found (33 clashes) was fixed in each part's
owner: the frame's floor diagonals stood proud of their nodes (a shared
`chassis_frame.Frame` fix: two ends meeting on a tube that runs through the
node are coped to it, not mitred; and every node where three or more ends
meet has a member run through it, capped flush — the main hoop at its feet,
the bulkhead's sides, the rear uprights — the rear top corner's six ends
having left a fin 9 mm proud as mitres); the pickup posts stood through the
pickups they carry (`fs_frame.settle_posts` moves each along its panel until
its pickup sits on a tab and every wishbone leg and tie rod passes); the
rocker search keeps every moving part 3 mm off the frame, the wing pylons
and each other (`fs_hardpoints.part_clearance`; the front dampers now lie
outboard of the footwell's side panel, every kinematic target unchanged);
the seat's width comes from the frame round it; the firewall has a hole at
every tube that crosses it and a notch at each TSAC front mount.

### Renders

`scratch/fs_ev/renders/`: path-traced 3/4 front, side and top views, a
section on the centre plane through the cockpit (driver, seat, pedals,
steering column, firewall, the TSAC's cells), and `front_steer.mp4`, the
front suspension steered lock to lock with its four corners (the
suspension's own study; a study cannot be driven from the car's assembly).

## The frame

`stage_frame.py` (receipt `scratch/fs_ev/frame.json`). 39.3 kg with the
accumulator's tabs (app `mass_properties`, 4130 at 7850 kg/m^3), 84
members; torsional stiffness 3216 N m/deg (the app's beam study; the
generator's own Euler-Bernoulli model reads 3068, 4.8 % less); every rule
case passes.

### The analysis is the app's beam study

`fs_frame_beam.py`, on the frame as built (its Copes say which members
meet) and on its structural members alone:

| study | held | cases | judged at |
|---|---|---|---|
| torsion | the rear pickups, pinned (rigid tabs) | 1000 N m through the front pickups, vertical | >= 2500 N m/deg |
| car braking 1.5 g, cornering 1.6 g, bump 3 g | three supports (3-2-1) that carry under 15 N | all four corners' tire forces resolved through the links to the pickups; the sprung car's inertia balancing them | 4130's 435 MPa over 1.5 |
| rule cases, structural members only | the hoops' feet, the rear bay's lower corners | T 4.5.3 shoulder 2 x 13 kN at +10 and -20 deg, T 5.5.2 2 x 7 kN at both, T 4.5.4 2 x 19.5 kN, T 5.7.3 890 N, SES main hoop 5 / 6 / -9 kN, EV 5.5.8 40 / 40 / 20 g at the accumulator's mounts | T 3.2.4 welded: 300 MPa (ultimate) for T 4.5.3 / 4.5.4, 180 (yield) for the rest; SES top <= 25 mm |

- **Which strength where.** T 3.2.4 takes the lower of its own values and
  the material's, so 4130's 435 MPa never raises a rule allowable: the rule
  cases use the welded 180 / 300 MPa (a beam's peak is at its end, a
  weld). T 4.5.3 and T 4.5.4 ask the anchorages to support their loads, so
  the welded ultimate; T 5.5.2 names the welded yield for 7 kN on the same
  structure. The design cases are no rule's: 4130's own yield with a factor
  of 1.5. 4130 is an alloyed steel by T 3.2.2, so the SES carries T 3.4.3's
  tests.
- **T 3.2.5**: a tube under 1.2 mm or 6695 mm^4 counts for no structural
  rule, so the rule cases run on a part without the free members.
- **Suspension loads**: fs_corner's tire forces resolved through the
  upright, the links and the rocker (`corner_loads`: UCA legs, tie rod and
  pushrod as two-force links, the LCA a rigid arm with the pushrod on it,
  the rocker on its axis); each pickup's load put on the tube its tab is
  welded to, with the moment of its offset.
- **The car's inertia**: the driver (60 % at the lap anchors, 40 % at the
  shoulder anchors), the accumulator (at its mounts, a rigid bolt group
  about its centre of mass), the frame's own tubes (gravity) and the rest
  at frame nodes weighted so the sprung CoG is the one the tire forces
  assume.
- **Buckling**: Euler, pinned-pinned over the longest run between joints;
  least 2.2 (the MH brace, SES case).

| case | largest combined stress | where | factor |
|---|---|---|---|
| T 4.5.3 shoulder 2 x 13 kN at +10 deg | 165 MPa | shoulder harness bar | 1.82 on 300 |
| T 5.5.2 2 x 7 kN at +10 deg | 89 MPa | shoulder harness bar | 2.03 on 180 |
| T 4.5.4 lap + anti-sub 2 x 19.5 kN | 125 MPa | SIS diagonal | 2.40 on 300 |
| T 5.7.3 head restraint 890 N | 78 MPa | main hoop plane V | 2.30 |
| SES main hoop | 100 MPa (the hoop itself 69); top moves 1.05 mm | MH base | 1.81 |
| EV 5.5.8 40 g longitudinal / lateral / 20 g vertical | 148 / 135 / 69 MPa | rear floor diagonals, firewall V | 1.21 / 1.34 / 2.62 |
| car braking 1.5 g / cornering 1.6 g / bump 3 g | 267 / 151 / 280 MPa | footwell floor cross, bulkhead support upper | 1.63 / 2.88 / 1.55 on 435 |

### Sizing

Every member starts at its role's T 3.2.1 minimum (`fs_spec.TUBE`): 30 x 2
hoops, 25.4 x 2.4 shoulder bar, 25.4 x 1.65 impact, bracing and harness
attachment, 25.4 x 1.2 bulkhead support and the members a rule case loads
("structural"), 16 x 1 the free members (pickup posts, floor crosses and
diagonals). `stage_frame.py --size` steps a member (a left / right pair
together) up its ladder while a case overloads it, round after round on
the app, and writes `fs_frame_sizes.json`: seven members left their
minimum (the bulkhead support's upper members and the front LCA's floor
cross to 25.4 x 1.65 for the front rocker and the braking LCA, the
footwell posts), 0.9 kg above the minimums in all. The torsion needed
nothing: 3216 against 2500 with every member at its minimum.

### What changed, and why

- **The main hoop's top**: the SES load sits where the braces' heads and
  the main hoop plane V's apex meet, one node at the top's centre (the
  braces one bolted A-frame there). With the braces 18.5 mm off the
  centre and the V's legs 90 mm apart, the top's transverse shear made
  the section maximum 263 MPa against the welded 180. The V's feet moved
  from the belt anchors to where the bar meets the hoop: the 6 kN across
  goes down legs 23 deg off vertical, and the anchors' pull no longer
  drags the top forward. The main hoop is 30 x 2 (it was 31.75 x 2.4).
- **The harness**: the bar as low as T 5.5.5 allows with margin (the belt
  15 deg down to its top), its struts back to the post that also carries
  the accumulator's rear mounts (0.88 of a strut's force along x), and a
  cross member tying the hoop's SIS nodes, which the bar's diagonals push
  apart (336 MPa in the hoop's legs without it). The struts are bolted
  for the lift-out (EV 5.3.1, checked).
- **The rear impact structure** (T 3.15.5): an M of four legs, 1.20 m of
  tube, for the three rungs' 1.44 m. Read in rear view with the section
  square to each member, every 100 x 200 IA position from 30 to 350 mm
  holds a full section with 3 mm to spare a side (the rungs had 1.4). An
  X (1.00 m) passes by 0.3 mm, a tube's tolerance; a 1.5 mm steel plate
  is 1.6 kg and an alternative structure (T 3.4.2).
- **The side impact structure's diagonal** is a V from the lap anchor up
  to both hoops' SIS nodes: one member a side fewer than a post with a
  diagonal either side, and the lap belts' pull puts both legs in tension.
- **The accumulator's mounts** (EV 5.5.8): four nodes the floor is
  triangulated for (`fs_frame.tsac_mount_nodes`): the firewall V's feet on
  the MH base with a diagonal each back to the first floor cross, and the
  rear mount post's floor cross with one diagonal to the rear corner.
- **The accumulator's box** grew to 480 x 431 x 200 (Power and the cells),
  which moved the rear plane 32 mm back to x 1716.
- **Pickup tabs** sit on rails, posts and panels, never on a floor
  diagonal (a light floor tube carried the front LCA's front pivot and
  bent at 2.3 times its allowable under braking).

### What holds the frame above 30 kg

Of 38.9 kg of tube (the tabs are 0.4): 48 members at the impact row's
25.4 x 1.65 are 23.4 kg (the lower rails, SIS, bulkhead, both hoops'
bracing, the accumulator's side and rear structure and the harness's
members), the hoops and the shoulder bar 5.9, the bulkhead support 3.5,
the rule-loaded "structural" members 3.7 (the firewall V, the MH base and
plane cross, the rear floor for the accumulator's mounts), the free
members 2.3; 0.9 kg is above the members' minimums. A 30 kg frame would
have to drop a quarter of the impact-row tube the rules ask for in this
layout: the rear bay's length (the accumulator box, 480 mm, sets it), the
footwell's (the pedals moved 94 mm forward with the recline) and the
harness and accumulator mounts' structure are where it is.

### Centre of mass

Seat back 50 deg (it was 35): the one lever that lowers both the driver
and the main hoop, which already sits at the helmet line's design
clearance (T 4.3.1, 55 mm), so lowering it alone gains 5 mm of hoop and
0.1 mm of CoG. Against 35 deg the driver's centre of mass is 40 mm lower
(Winter's segments on Percy), the helmet 86 mm and with it the main hoop
(top 1116), the steering wheel 36 mm (raised 50 mm against the shoulder so
its rim clears the thighs by 13 mm, as at 35 deg) and with it the front
hoop's top (T 2.8.8). The pedals moved forward with the shoulders'
rearward travel (94 mm), so the main hoop, the accumulator and the rear
pickups stay where they were and the front share rises (~47 %). The
generator's estimate on the car stage's last rows: CoG z 268.5 mm with the
driver (289.1), of which the driver 11.7 mm and the frame (lower and 4.6
kg lighter) 8.0 mm; at 45 deg it would be ~274. The car stage measures it.

## Power and the cells

`fs_laptime.py` (generator model, not the app; run it with
`tools/nix-run "python3 generators/fs_ev/fs_laptime.py"`, ~40 s, writes
`scratch/fs_ev/laptime.json`). A point mass on a curvature track: grip
with downforce on a friction circle, 4WD traction per axle with load
transfer, the AMK motors' 21 Nm through 12.43:1, the pack as an OCV curve
plus series resistance, the TSAC outlet held to the power map and to the
AMS current limit, each cell one lumped thermal mass. The car: 214.9 kg +
75 kg driver, CoG 289 mm, ClA 2.41 m^2 (aero.json's hand estimate, wings
only), CdA 1.09 m^2 (L/D 2.2, assumed), mu 1.6 (1.47 in endurance), drive
efficiency 0.87 each way. Tracks: 75 m acceleration, the skidpad circle
(R 8.5 m), a 1004 m FSG-style lap (straights <= 80 m, 12-15 m slaloms,
a 9 m hairpin) for autocross and 22 laps of endurance with a 3 min driver
change. Every assumption is a named constant in the file.

**What decides it is EV 5.8.10, not EV 2.2.1.** The AMS must open the
shutdown circuit when a cell current exceeds the datasheet's for 500 ms.
The P45B's datasheet gives 45 A continuous discharge, no pulse rating, and
9 A continuous charge, so the as-built 140s3p may draw 135 A out and 27 A
in, whatever the power map says: 64 kW at full charge, 52 kW at 20 %
(at 13 mOhm DC a cell, the P45B's 8 mOhm AC x ~1.6-2, as the P50B's sheet
shows), and 14 kW of regen. 80 kW needs 56 A a cell at full charge.

| pack (140s, 6 MJ a section) | accel | skidpad | autocross lap | endurance at its best map, forced air | cells / mass |
|---|---|---|---|---|---|
| A: P45B 3p, 5 x 28s (as built) | 3.63 s (64 kW, 42.8 A) | 4.47 s | 54.0 s | 35 kW: 1293 s, 5.2 kWh, 50.9 C, 12 % left; **no map finishes without cooling** | 420 |
| B: P45B 4p, 7 x 20s | 3.54 s | 4.47 s | 53.5 s | 50 kW: 1261 s, 6.3 kWh, 51.2 C; 30 kW finishes uncooled (49.7 C) | 560, +12.8 kg |
| **C: P50B 3p, 6 x 23-24s** | **3.50 s (80 kW, 56 A)** | 4.47 s | **53.3 s** | **35 kW, regen-first: 1321 s, 3.0 kWh scored (5.0 out, 2.3 regen), 50.3 C, 56 % left** | 420, +1.4 kg |
| D: P50B 4p, 8 x 17-18s | 3.54 s | 4.47 s | 53.5 s | 50 kW: 1295 s, 3.3 kWh, 49.6 C; 30 kW finishes uncooled | 560, +13.4 kg |

Points over the five dynamic events (D 9.1.1, D 9.4; the winner assumed
4 % quicker than the best modelled time and 15 % better in EF, which moves
every row together): A 349, B 377, **C 380**, D 381 with forced air;
without cooling A and C do not finish endurance (156 / 166), B 341, D 364.

Per cell, the chosen pack (C): acceleration 56 A peak, 47 A RMS over the
3.5 s, +1.4 K; autocross 57 A peak (the AMS limit less 5 %), 33 A RMS;
endurance at 35 kW 24 A peak, 16 A RMS, 50 C from a 30 C start with forced
air (72 C adiabatic). Energy is not the constraint: C ends endurance with
56 % of its charge; A at 35 kW ends at 12 % and at 50 kW runs flat. Heat
is: I^2 R at 13 mOhm for 22 minutes, in a 70 g cell (66 J/K adiabatic
gives +0.15 K/s at 16 A).

**Decision.**
- **Cell: Molicel P50B** (product data sheet v1.1, `scratch/fs_ev/vendor/molicel_p50b/`):
  the same 21.55 x 70.15 can and 70-71 g, 60 A continuous discharge, 25 A
  charge, 12.8 mOhm DC. **Still 140s3p, 420 cells**, 7.56 kWh, but its
  21 Wh (EV 5.1.2) caps a 3p section at 26s, so **six sections** (2 x 24s
  + 4 x 23s, 5.44 MJ and 5.1 kg each) instead of five of 28s. It makes
  80 kW legal under EV 5.8.10 and triples the regen (40 kW). It gains 31
  points over A for 1.4 kg; B and D gain the same or 1 point more for
  13 kg and a third more cells, so they are the fallback, not the choice.
- **Power map** (`fs_spec.POWER_MAP`): 80 kW for acceleration, skidpad
  and autocross; **35 kW in endurance with regen-first braking** (the
  motors take the braking up to the AMS's charge current, the driver
  brakes earlier at ~0.7 g); a cell-temperature derate from 50 C to 0 at
  58 C, so a hot pack slows the car instead of the AMS's 60 C opening the
  shutdown circuit. 40 kW scores 4 points more in the model and lands on
  the 52 C design limit; the margin is worth more.
- **Cooling is part of the decision**: forced air through the container
  at >= 0.10 W/K a cell (h ~35 W/m^2 K over 60 % of the can). The present
  22.5 mm pitch leaves ~1 mm between cans, which carries no air: the
  accumulator stage needs ~25 mm pitch, or an end-plate heat path, and
  ducts and fans. The frame reserves the box for it
  (`fs_spec.ACCUMULATOR_SIZE_MM`, 480 x 431 x 200 mm, 60 longer and 31
  wider than the 22.5 mm pack's): two sections abreast and three along,
  the air running fore and aft in 3.45 mm lanes between the cells'
  columns (25.0 mm across, 22.5 along), four 92 mm fans on the lid over
  the front electronics bay, an outlet plenum at the rear. Its inside and
  the six sections are the accumulator stage's.
- If a cooling test misses 0.10 W/K, D (P50B 4p, eight sections) is the
  answer: it finishes uncooled at 30 kW.

Sensitivity (A at 35 kW, regen-first): mu 1.5-1.7 moves endurance
-34/+37 s and the cell temperature 0.5 K; the DC resistance 9-16 mOhm
moves it -6/+4 K with forced air; CdA x 1.3 costs 0.29 kWh. The thermal
numbers are the uncertain ones: measure a cell's DC resistance and the
container's conductance before the container is built.

## Wheels and tires: bought

`scratch/fs_ev/wheels.md` has the sources and the reasoning;
`fs_spec.TIRE_BOUGHT` / `RIM_BOUGHT` hold the numbers. The stages still
build the envelope (`TIRE_OD_MM` and the rest); switching them re-runs
every stage.

- **Tire: Hoosier 43075, 16.0 x 7.5-10, R20** (LC0 for a cold event), the
  tire of the FS hub-motor cars. Hoosier 2026 catalogue: OD 411 mm,
  section 213 mm on an 8 in rim (~211 on ours), tread 185 mm, rim 6-8 in,
  3.6 kg. Loaded radius ~200 mm, estimated from Hoosier's spring rate.
- **Rim: Keizer 10 in 12-bolt spun shells**, outer 10x1.25 and inner 10x6
  brake-clearance half (drawings and STEP in `vendor/keizer/`): bead
  253.4 mm, barrel ID 244.5 mm over the inner half, 12 x 6.750 in PCD,
  7.5 in wide with our centre ring between the halves, 2.5 kg with the
  centre. **The team machines the centre** (7075, ~0.6 kg) to the hub
  carrier's flange, and the centre-lock nut. OZ's CL 7 x 10 is lighter
  (1.35-1.66 kg) but has one offset, ET 22, and a smaller barrel (Ø232);
  a CFRP rim of our own, as the top hub-motor teams have, is the
  upgrade, not a purchase.
- **What the corner has to change**: the shells' mounting flanges reach
  r 79.4 at the joint (u 57-63 mm outboard of the wheel-centre plane), so
  the disc and caliper move ~37 mm inboard to end at u <= 52
  (`RIM_NONROT_U_MAX_MM`); the hub face stays at u 84-90 on a centre dished
  outboard. In exchange the non-rotating radius grows 112 -> 117 mm. The
  wider tire (+20 mm) puts the undertray's edge ~0.5 mm into the rear
  tires' inboard plane, which the aero stage has to recheck.

## What the app cannot do, and what the generator does instead

- **Beam studies**: one support set a study, one material, no member
  subset, so the frame's analysis is five studies on two parts (the rule
  cases on a second part of the structural members alone); the result's
  `axial_n` is unsigned, so `fs_frame_beam` reads a member's compression
  from its end nodes' motion, and no study buckles a member, so Euler's
  load is checked beside it ([The frame](#the-frame)).
- **Aero forces**: no CFD. The wings and the undertray are drawn and
  rule-checked; the wings' forces are a hand estimate labelled as one.
- **Thin skins**: a Shell of a filleted loft does not build; the nose's
  and sidepods' skins are the outer solid less an inner one
  (`scratch/fs_ev/friction-bodywork.md`).
- **Motion-derived requirements**: none measure a camber or a roll centre;
  the suspension stage writes each into a project variable an `expression`
  requirement holds.
- **Bought hardware**: no rod ends, spherical bearings, hub-size bearings or
  motors in the standard parts; modelled from datasheets as envelopes.
- **Mirrored occurrences**, **density overrides** for envelopes, **studies
  driven from a parent assembly**: the car's workarounds above;
  `scratch/fs_ev/friction-car.md` has the details. (The assembly's mass
  inertia is the app's now: `mass_properties` gives `inertia_g_mm2`.)

## Open design questions

- **CoG height**: 289 mm as the car stage last measured it, ~268 mm by
  the frame round's estimate with the 50 deg seat and the new frame
  ([Centre of mass](#centre-of-mass)); the car stage's run decides it.
- **Mass**: the modelled car is 186 kg; with the allowance for what is not
  modelled it is 215 kg against 205. The frame is 9.3 kg over its 30 kg
  target ([what holds it there](#what-holds-the-frame-above-30-kg)), and
  the corners are 15 kg each.
- **The brake inside a real wheel**: the bought rim's joint puts the
  caliper's outboard limit at u 52, ~34 mm inboard of today's (Wheels and
  tires: bought); the corner stage's layout moves.
- **80 kW at 3p**: decided (Power and the cells): the P50B in six
  sections and a power map; the accumulator stage has to adopt it.
- **Roll-centre migration** 34-50 mm per degree against a 15 mm target,
  the cost of keeping the pickups inside the frame's narrow pickup envelope
  (suspension stage, `rc_migration_trade`).
- **The uprights' factor of safety**: the clevis's outer ear now joins
  its spine (it was a loose solid at the front lower ball joint); the rear
  upright's minimum went from 2.3 to 7.5 with it, so the rear could be
  thinned again (corner stage, `MACH_AXLE`).
