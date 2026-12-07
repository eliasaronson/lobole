# The FS EV's dynamics round: roll centres, the real damper and motor, springs, bars and damping

The car is built and checked in `generators/fs_ev/`
([its README](../../generators/fs_ev/README.md)). This plan is one design
pass over the suspension. It takes over items 7 (the damper and motor part)
and 13 of [formula-student-ev.md](formula-student-ev.md).

## The problem

- **The roll centres run across the car.** Migration is -33.8 / -50.3 mm
  per degree of roll against +-15, so four suspension rows fail.
  - Front: a solution is found (`fs_hardpoints_front_rc.json`, -10.6) but
    not built; the car's clash sweep with it read 39 pairs.
  - Rear: no solution exists inside a rear plane 240 wide.
- **The real damper does not fit.** Öhlins' TTX25 MkII is behind
  `FS_EV_VENDOR_DAMPER=1` (14 pairs to resolve).
  - Its spring seat is 26 mm from the shaft eye where the layout planned
    49, so the pushrod runs through the spring.
  - Its reservoir, 45 mm off axis, lands in the upper wishbone, the top
    tube or the side panel.
  - `fs_hardpoints.moving_parts` still clears a 12 mm shaft and a plain
    50 mm body.
- **The real motor does not fit the links.**
  - Front: AMK's rear cover is 0.82 mm into the tie rod at full rebound
    and lock, and 0.86 mm into the upper wishbone at full bump and lock.
  - Rear: 0.02 mm into the pushrod.
  - The stack cannot move outboard, and the search knows nothing of the
    motor.
- **Nothing sets the springs, bars or damping.**
  - The FS300 spring is one constant in `fs_tilt.py`.
  - The ARBs are 5/8 x 0.065 tubes chosen by eye: 573 / 544 N m per degree
    of roll, more than the springs' 500 / 470, and 4-9x what the balance
    needs.
  - No row holds a ride frequency, a roll gradient, a load transfer
    distribution or a damping ratio.
  - The lap model is a point mass with one friction coefficient.
- **The front wing may strike the ground**: braking at 1.5 g from top
  speed sinks the front axle ~21 mm on FS300 springs, plus pitch at the
  wing, against 35.5 mm static clearance.

These are one problem. The spring's rate fixes its wire and outside
diameter, which is what the pushrod must pass. The roll centres and the
motor both move the upper wishbone's pivots and the tie rod. The load
transfer distribution needs the roll centres' final heights.

## The shape of the fix

### 1. The dynamics model and the setup (`fs_dynamics.py`, new, no app)

**Inputs.**
- From `car.json`: mass, CoG and roll inertia with driver, and the
  corners' and suspension's mass by system (as `fs_tilt` reads them).
- From `suspension.json`: motion ratio, roll centre heights, ARB twist per
  degree of roll.
- From `cfd/aero_cfd.json`: ClA and the front share.
- From `fs_spec.TIRE_BOUGHT`: the tire's 114 N/mm.
- Each falls back to the spec's targets where a receipt is missing, as
  `fs_laptime._car` does.

**What it holds.**
- `TARGETS`: (value, tolerance, why), in the style of
  `fs_hardpoints.TARGETS`.
- `SPRINGS`: Hyperco's FSAE 36 mm ID series (rate, free length, wire,
  solid height) and Öhlins' 18077 series (44-124 N/mm in 4 N/mm steps).
  The vendor pages go in `scratch/fs_ev/vendor/hyperco/` with a
  `SOURCES.txt`.
- `DAMPER_CURVES`: Öhlins' low-speed and high-speed dyno plots (C12/R12
  valving, LS in clicks from closed, HS in turns from open), digitised from
  the vendor PDF in `vendor/ohlins_ttx25_fsae/`.
- `SETUP`: the committed choice per axle (spring, preload, bar section,
  arm hole, LSC/HSC/LSR/HSR). The suspension stage builds from `SETUP`
  alone and reads no receipt, so the build has no cycle.

**Entry points.**
- `python3 fs_dynamics.py --solve` picks `SETUP` from the catalogues
  against the targets and prints targets against achieved.
- `check()` evaluates `SETUP` on the car as measured.

**Targets.**

| target | value | why |
|---|---|---|
| ride frequency, front | 3.5 +- 0.2 Hz | Sprung corner mass on the wheel rate in series with the tire; set by the platform: the wing's clearance under 1.5 g braking plus top-speed downforce |
| ride frequency, rear | 3.25 +- 0.2 Hz | Lower than the front, so the rear does not drive the balance |
| front jounce used at 1.5 g braking + downforce at top speed | <= 25 of 30 mm | Leaves the bump rubber out of the balance |
| front wing ground clearance in that case | >= 10 mm | The static 35.5 mm less the axle's sink and the pitch at the wing |
| roll gradient at the suspension | 0.50 +- 0.05 deg/g | With the tires' 0.28 deg/g and the 0.48 deg/deg camber recovery, the outer wheel keeps negative camber to 1.6 g from -1.0 static |
| lateral load transfer distribution, front | 50 +- 1.5 % | Neutral is where both axles lose the same share of their load: about 48 %, from 47.2 % static front, the tracks' 1230 / 1190 and 48.7 % aero front at speed; two points over keeps the limit front-first |
| ARB adjustment | spans 46-54 % front | Three arm holes an axle |
| ride damping ratio, low speed | 0.70 +- 0.05 (rebound 0.85, compression 0.55) | Of the sprung corner's critical damping, at the wheel |
| ride damping ratio, high speed | 0.35 +- 0.05 past the knee | |
| wheel-hop damping ratio | >= 0.25 | 16-17 kg unsprung a corner hops at about 15 Hz |
| roll damping ratio at the low-speed setting | 0.6-0.9 | About the roll axis, sprung roll inertia from `car.json` |
| understeer gradient at 0.5 g, at 10 / 20 / 30 m/s | 0 to +1.0 deg/g | |
| the limit | front-limited by 0-3 % | |

**What `check()` computes.**
- Wheel and ride rates; sprung and unsprung frequencies.
- Roll stiffness an axle: the springs, the bar (G J / L times the twist
  squared, moved here from `fs_tilt.arb_roll_stiffness`) and the tires in
  series.
- Load transfer an axle in three parts: elastic, geometric through the roll
  centre, and unsprung at the wheel centre. Then the distribution and the
  roll gradient.
- Each damper setting's force at the knee and past it, against the target
  force (c at the wheel / MR^2). Where a target lies outside what the
  C12/R12 plots cover, the row says so and names the valving change, rather
  than extrapolating.
- The steady-state balance: a linear bicycle with each axle's cornering
  stiffness from its two tires' loads after the transfer, plus the roll
  camber's thrust.

**The tire assumption.** The TTC's data is members-only, so the load
sensitivity is an ASSUMPTION, stated in the receipt and swept over its
range: friction and cornering coefficient both fall linearly with load,
anchored at `fs_laptime.MU` at the static corner load.

**Spring fit, as rows.**
- The spring's solid height clears full bump.
- The preload collar sits on the 34-81 mm thread at static load (today a
  `SystemExit` in `fs_suspension`).
- The bar's shear stress at 1.5 deg of roll.

**The bars.** About 120 N m/deg front and 60 rear means solid bars near 9.5
and 8 mm at today's arm geometry. `fs_suspension.ARB_BAR` becomes per axle
from `SETUP`, with sleeves at the 61802 journals and three drop-link holes
in each arm.

**Outputs.**
- `scratch/fs_ev/dynamics.json`: inputs with their sources, targets,
  setup, every achieved number, the assumptions.
- Every target becomes a row twice: in `rules_report`'s extra rules, and as
  a `dyn_*` project variable held by an `expression` requirement in the
  car's project (source `fs_dynamics.TARGETS`), as `stage_suspension` does
  for the roll centres.
- One more row fails when `--solve` would no longer choose the committed
  `SETUP`.

**Readers.**
- `fs_tilt` reads its rates from `fs_dynamics`.
- `fs_laptime` reads `dynamics.json`'s `lat_grip`: the four tires' summed
  lateral capacity over the point mass's, by speed. It scales `MU` in
  `Car.v_lat` and `Car.ellipse`, 1.0 where the file is missing. Its
  sensitivity table gains the distribution +-2 %. `MU` becomes the tire's
  value at static load, and the receipt gives skidpad and endurance both
  ways.

### 2. The search knows the real damper and motor (`fs_hardpoints.py`)

- **The damper's envelope** comes from `vendor_step.OHLINS`: the 8 mm
  shaft; the spring as a cylinder of the chosen spring's outside diameter,
  from the collar to the seat face 26 mm from the shaft eye; the body and
  the 51 mm collar; the reservoir as a cylinder 45 mm off axis.
- **The reservoir's angle** about the damper's axis becomes a search
  variable. The frame eye's bolt axis follows it, replacing
  `_ohlins_frame`'s two-way choice; `fs_suspension` builds the tab to it.
- **Stage C widens:** `DOFF_GRID` out to +-50, the damper arm on either
  side of the rocker's pivot, the damper's pitch as well as its yaw.
- **Pairs held over travel, not at static only:** pushrod against spring,
  and reservoir against the wishbones, the frame and the panel plane.
- **The motor's rear end** (`fs_corner.MOTOR`: rear cover 89.9 x 20, the
  plate 24.8 out, the end cap's ring and lobes) is an obstacle that moves
  with the upright. `motor_clearance(g)` sweeps travel by rack and holds the
  tie rod, both upper legs, the lower legs and the pushrod 3 mm off it, so
  the app's 2 mm passes. It is a term in stage A (the upper pivots) and
  stage B (`tro_dx`, `tro_dz`), and it bounds `PRL_IN` at the rear.
- **Then the search is re-run.** Front: from `fs_hardpoints_front_rc.json`
  (`uca_dx` -40 / 155), with the damper's frame eye held a tab's width from
  the upper rear pivot's tab on the front hoop. Rear: with `UCA_Y_MAX`
  raised to about 340, on the widened frame. The -10.6 is a start, not the
  result. Every `TARGETS` row is re-read after the search and again from
  the app's studies.

### 3. The frame (`fs_frame.py`)

- `REAR_HALF` goes from 240 to about 290. The TSAC clearance, the pylons'
  feet, the rear jacking bar and the rear wing's mounts follow.
- **The rear impact structure is re-laid.** The four-leg M cannot hold
  T 3.15.5 at 280-300 at any apex (`rear_ia_misses`). At 290 a three-bay
  N-truss holds it with 7.75 mm of slack on 1.56 m of tube, against the
  M's 1.25 m: posts at a third of the half-width; a diagonal from each
  lower corner to its post's top; one diagonal across the centre bay.
  `REAR_M_APEX` gives way to the pattern, chosen as the shortest that
  passes `check_rear_ia` and `untriangulated_bays`.
- The front's posts follow the new pickups (`settle_posts`);
  `--frame-snapshot` is rewritten.
- Torsion and the SES cases are re-run with `--studies`.

### 4. The parts (`fs_suspension.py`, `susp_hardware.py`, the corner modules)

- The `FS_EV_VENDOR_DAMPER` switch goes. Öhlins' STEP is used when it is in
  `vendor/`; otherwise the damper is drawn at the real dimensions, so the
  layout is cleared on one envelope either way.
- The spring is `SETUP`'s (wire, turns, installed length).
- The outrigger and the single-shear rocker pin are re-checked at the new
  `doff`: 323 MPa at 14 mm today.
- The motor end cap's ring gets a fastening that clears the lower wishbone
  and the tie rod.
- Front brake hose and motor lead lengths are re-cut to the moved links
  (T 6.1.8, the phase cables' fold radius).

### 5. What hangs on the moved posts and pickups

- `fs_brakes` (clips and the front union on "Footwell post 1" / "Footwell
  diagonal 1") and `fs_hv` (`FW_COVER` on "Footwell post 2", "Footwell
  diagonal 2") find their member by position along the panel, not by
  index, so a post added by `settle_posts` does not move them onto the
  wrong tube.
- The side panels' openings already follow the obstacles
  (`fs_bodywork.panel_openings`). The panel whose 3.2 mm round no longer
  fits (T 2.4.1) gets its openings merged, or the tab moved in step 2's
  search.
- `write_bodywork_snapshot` is refreshed.

## Files

- New: `fs_dynamics.py`.
- Kinematics and frame: `fs_hardpoints.py`, `fs_hardpoints.json`,
  `fs_hardpoints_frame.json`, `fs_frame.py`, `fs_frame_sizes.json`.
  `fs_hardpoints_front_rc.json` is deleted once built.
- Parts and stages: `fs_suspension.py`, `susp_hardware.py`,
  `stage_suspension.py`, `vendor_step.py`, `fs_corner.py`,
  `corner_mounting.py`, `corner_motion.py`, `stage_car.py`.
- Readers: `fs_tilt.py`, `fs_laptime.py`, `fs_car_mount.py` (the spring's
  and bars' BOM rows), `build.py` (`dynamics.json` in the rules report).
- Followers: `fs_brakes.py`, `fs_hv.py`, `fs_bodywork.py`, `fs_aero.py`
  (rear pylons), `snapshots/`.
- Docs: the README's corner, joints, roll centre and bought-parts sections,
  plus a new "Dynamics" section. Item 13 and item 7's damper and motor part
  leave `formula-student-ev.md`.

## Order of work

1. `fs_dynamics.py` with `TARGETS`, `SPRINGS` and `--solve` (small): the
   spring's outside diameter and length feed step 2.
2. The rear frame (medium): the rear search needs its panel lines.
3. The search with the real envelopes, front then rear (the big one, and
   the one that may not converge).
4. Parts, tabs, rocker, bars, the vendor damper on by default (medium).
5. Routing and panels (medium).
6. `check()` in the car stage, the rows, `fs_tilt` and `fs_laptime`
   (small to medium): it needs the built roll centres and the mass.

The damper curves are digitised any time before 6.

## Risks

- **The front search may have no solution holding all of** migration, the
  motor at lock, the reservoir and the hoop's two tabs. The levers, in
  order: the reservoir's angle and the damper's pitch; the tie rod's outer
  point (bump steer and Ackermann pay); jounce ended at 28 mm by the bump
  rubber (T 2.5.1 needs 25); lock under 25 deg (the hairpin's radius pays).
- **A larger `doff` raises the rocker pin's bending.** It may need a second
  ear, which the rocker's sweep refused before.
- **The wing's clearance row may fail on FS300 fronts.** The levers are a
  stiffer front spring (the frequency target moves with it, stated), a
  packer, or the wing's height (aero's).
- **Widening the rear plane moves the CoG, the pylons and the diffuser's
  width.** The CFD's balance is not re-run in this round; the receipt says
  which aero number the distribution was chosen against.
- **Three inputs are weak:** the tire's load sensitivity is an assumption;
  the damper curves are read off plots; the corners' unsprung share of the
  links is `fs_tilt`'s 35 % estimate.

## Verification

1. `python3 generators/fs_ev/fs_dynamics.py --solve` prints every target
   within tolerance for the committed `SETUP`.
2. `python3 generators/fs_ev/fs_hardpoints.py`, then `--export` and
   `--frame-snapshot`: every `TARGETS` row inside tolerance on both axles,
   migration within +-15; `part_clearance` and `motor_clearance` at least
   3 mm.
3. `python3 generators/fs_ev/build.py --port <port> --studies`, with no
   environment variable:
   - the rules report has no failing row beyond those open in
     `formula-student-ev.md`; T 3.15.5, T 2.4.1, T 2.5.1 and T 6.1.8 pass;
   - `suspension.json` `requirements_summary.fail` is 0, the four roll
     centre rows among them, with every contact requirement passing and
     `damper_from` reading Öhlins' STEP;
   - `corner.json`'s `corner in motion (packaging)` passes at 2 mm with
     the wheel rows at 5 mm;
   - `car.json` `clash.to_resolve` is 0;
   - every `dyn_*` requirement and `dynamics.json` row passes;
   - the tilt row still passes;
   - frame torsion stays at or above 2500 N m/deg;
   - `laptime.json` reports `lat_grip` and the lap times with and without
     it.
4. Renders to look at: the vendor damper front and rear (the pushrod
   outside the spring, the reservoir in free air); `mount_views.py --sheet`
   (the front hoop's two tabs apart, every ear on its tube); `closeups.py`
   at full bump and lock and at full rebound and lock (the motor's rear
   cover against the tie rod and the upper leg); the rear plane from
   behind; the front side panels' openings.
