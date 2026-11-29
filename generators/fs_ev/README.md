# A Formula Student EV to the 2027 rules

A whole car, designed and checked against FS Rules 2027 v1.1: a steel space
frame, pushrod suspension on double wishbones, four corners with a hub motor
and a planetary reduction in a machined upright, a 140s3p accumulator in a
welded aluminium container, steering, pedals, seat, firewall and head
restraint, front and rear wings, and the assembled car with a driver in it.
Every dimension comes from a few choices in `fs_spec.py` and carries its
source: a rule ID, a datasheet, or the computation it came from. What the app
measures is the app's; what the generator computes itself is labelled so.

What is not built yet (the undertray, sidepods, nose) is in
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
| `fs_frame.py`, `fs_frame_fem.py` | the frame's node graph designed from the templates, the pickups and the accumulator; built with the tube system; the beam model (torsion, the rules' load cases, right-sizing per role) |
| `fs_hardpoints.py` (+ `.json`) | the suspension hardpoints, searched against kinematic targets inside the frame's pickup envelope |
| `fs_suspension.py` | the suspension's parts and assembly, its mates and motion studies |
| `fs_corner.py`, `corner_upright.py`, `corner_assembly.py` | motor, planetary, bearings, brake; the upright's topology study and its machined form; the corners on the suspension |
| `fs_accumulator.py` | cells, segments, the container in sheet metal, its mounts on the frame |
| `fs_controls.py` | steering geometry, pedal box and master cylinders, seat, firewall, head restraint |
| `fs_aero.py` | front and rear wings from the Selig S1223, endplates, pylons |
| `fs_car.py` | the whole car in one project, from the stages' build functions (below) |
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
- `friction-*.md`: what the app made hard, per stage; `coordination.md`:
  what the stages asked of each other.

## How the car is put together

`fs_car.py` designs nothing. It starts from the corner stage's project
(`corner_on_suspension.lob`: the suspension with the left corners fastened to
its uprights, mates and motion studies included) and calls each stage's own
build functions into it: `stage_frame.build_frame`, `stage_accumulator`'s
part builders and assemblies, `stage_controls`' builders,
`fs_aero.build_wing`. The top assembly `Car` places sub-assemblies at the
identity (every stage models in the car frame): `Frame (car)` (the frame
and the accumulator's weld-on tabs), `susp_front`, `susp_rear`,
`Accumulator`, `Cockpit (car)`, `Aero (car)`, and a `Driver`. The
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
  them as a point mass at each wheel centre (sun, 3 planets, ring: 1.75 kg a
  corner).

## The car as measured (2026-11-29)

Mass, CoG and inertia are combined here from the app's per-part rows
(`fs_car_mass.py`), because the app's assembly total weighs envelopes as
solids (303 kg) and gives no assembly inertia. Corrections: tires 3.8 kg
and wheels 2.4 kg (class estimates, not datasheets: the model's tire is a
solid torus), the motor 3.55 kg (AMK datasheet), the seat by its layup, the
head restraint pad as foam, the accumulator by `stage_accumulator`'s own
correction (cells at their datasheet mass).

| what | value | target | result |
|---|---|---|---|
| mass without driver, modelled parts | 179.1 kg | <= 205 | pass |
| the same plus a 36 kg allowance for what is not modelled | 215.1 kg | <= 205 | miss |
| mass with driver | 254.1 kg | | |
| CoG with driver (x from the front axle, z up) | 824.8, 0.4, 293.3 mm | z <= 270 | miss |
| CoG without driver | 922.9, 0.6, 252.2 mm | | |
| front / rear, with driver | 46.4 / 53.6 % | 45-49 % front | pass |
| left / right | 50.0 / 50.0 % | | |
| tilt (T 2.9.3), static rigid criterion | h 293 < 344 mm (0.289 x 1190); tips at 63.8 deg | 60 deg | pass |
| lowest non-tire point, static with driver | 26.8 mm (frame tube ends) | >= 30 (T 2.2.1), 35 target | FAIL |
| the same without the frame's tube-end overruns | 38.8 mm (front wing) | | pass |
| yaw / pitch / roll inertia about the CoG, without driver | 122 / 102 / 34 kg m^2 | | |
| with driver | 136 / 119 / 39 kg m^2 | | |
| torsional stiffness (frame, beam model) | 3252 Nm/deg | >= 2500 | pass |
| frame mass with tabs | 43.3 kg | <= 30 | miss |

The allowance (`fs_car_mass.NOT_MODELLED_KG`, generator estimates): inverters
7, cooling 6, wiring 6, LV electronics 3, bodywork/undertray/floor 8, brake
lines and fasteners 3, belts and impact attenuator 3 kg.

### Mass budget per system

| system | corrected kg | app kg (as modelled) | of it bought | CoG z mm |
|---|---|---|---|---|
| frame (82 tubes, 8 tabs) | 43.3 | 43.3 | 0 | 359 |
| suspension (wishbones, rods, rockers, dampers, ARBs, rack) | 8.1 | 8.1 | 2.4 | 247 |
| corners x4 (wheel, tire, upright, motor, planetary, hub, bearings, disc, caliper) | 61.3 | 119.3 | 42.2 | 199 |
| accumulator (cells, container, mounts) | 45.4 | 44.9 | 37.5 | 156 |
| controls and cockpit | 11.8 | 21.6 | 2.1 | 337 |
| aero (two wings) | 9.3 | 9.3 | 0 | 472 |
| driver | 75.0 | 64.0 | | 391 |

"Bought" is the motors, bearings, calipers, wheels and tires, dampers,
master cylinders, the cells and the TSAC's electrical parts, the steering
wheel. No competitive car's budget is cited: the reference is the spec's own
target (205 kg without driver, 30 kg frame).

### Rules

`rules_report.md`: of the 63 rows in `fs_rules.py`, 60 pass, 1 fails (T 2.2.1
on the built car, above) and 2 are documentation (the SES equivalency),
which CAD cannot check. The stages checked 25 rules `fs_rules.py` does not
carry (EV 5.3.3, EV 5.5.11/14/18, T 2.1.4, T 2.4.1, T 2.5.1, T 2.6.4, T 3.19.4,
T 3.20.2, T 4.8.2/7, T 5.7.2, T 6.1.10, T 7.3.2/4, T 8.3.1, T 2.9.3 here, …):
21 pass and 4 are not checked (T 2.3.4 nose radius: no nose yet; T 2.8.4
steering free play, T 6.1.13 / T 6.2 / T 11.8.4 pedal electrics: not
geometry; T 8.3.2's 50 N cases did not converge).

### Clashes

The whole car at static: a mesh-screened sweep over every level of the tree
(141 occurrences, 2.4 s), then the exact boolean for each flagged pair,
resolved to its leaves (128 pairs, 25 s). The exact check runs only where
the screen's triangles cross, because the screen settles every other pair
by its exact distance. 25 overlaps are joints by design (ball joints in
their clevises, rod ends on a rocker, a damper's shaft in its body), 31
pairs touch, and 33 (most of them mirrored pairs) are real and listed for their
owners in `scratch/fs_ev/coordination.md`: the front dampers, rockers and
pushrods, the tie rods and wishbone pivots into frame tubes; the seat
through a cockpit tube; the firewall through frame tubes and through the
accumulator's front mounts.

### Renders

`scratch/fs_ev/renders/`: path-traced 3/4 front, side and top views, a
section on the centre plane through the cockpit (driver, seat, pedals,
steering column, firewall, the TSAC's cells), and `front_steer.mp4`, the
front suspension steered lock to lock with its four corners (the
suspension's own study; a study cannot be driven from the car's assembly).

## What the app cannot do, and what the generator does instead

- **Frame stiffness**: no beam elements, and a coped multi-body frame solves
  body by body. The generator's own beam model gives the torsion and the
  rules' load cases, labelled as such, cross-checked by one fused sub-frame
  solved in the app.
- **Aero forces**: no CFD. The wings are drawn and rule-checked; their
  forces are a hand estimate labelled as one.
- **Motion-derived requirements**: none measure a camber or a roll centre;
  the suspension stage writes each into a project variable an `expression`
  requirement holds.
- **Bought hardware**: no rod ends, spherical bearings, hub-size bearings or
  motors in the standard parts; modelled from datasheets as envelopes.
- **Mirrored occurrences**, **mass inertia of an assembly**, **density
  overrides** for envelopes, **studies driven from a parent assembly**: the
  car's workarounds above; `scratch/fs_ev/friction-car.md` has the details.

## Open design questions

- **CoG height** 293 mm with the driver against the 270 target: the driver
  (75 kg at z 391, a 35 deg seat back) and the frame (43 kg at z 359) set it.
  A more reclined seat, or a lower main hoop with it, is the lever.
- **Mass**: the modelled car is 179 kg; with the allowance for what is not
  modelled it is 215 kg against 205. The frame is 13 kg over its 30 kg
  target (the beam model's right-sizing put the main hoop a size up for the
  SES and belt cases), and the corners are 15 kg each.
- **80 kW at 3p**: the cells' datasheet continuous rating gives 68 kW at the
  nominal voltage (accumulator stage, `design_findings`): accept a cited
  pulse rating, or limit the power.
- **Roll-centre migration** 34-50 mm per degree against a 15 mm target,
  the cost of keeping the pickups inside the frame's narrow pickup envelope
  (suspension stage, `rc_migration_trade`).
- **T 2.2.1**: trim the four floor diagonals' ends to their nodes (frame).
- **The clashes above**: the front dampers along the frame's tube, the seat
  and the firewall.
