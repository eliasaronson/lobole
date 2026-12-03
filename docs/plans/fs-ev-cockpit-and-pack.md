# FS EV: build keys, the cockpit, the wings' sections, the last envelopes, pack D

The car in `generators/fs_ev/` ([README](../../generators/fs_ev/README.md))
after the realism round. What a review of it asked for, in the order it is
built.

## 1. A stage reruns only for what it reads

**Problem.** `build.py` keys a stage on the static closure of its imports,
function-level imports included. `fs_hardpoints._keep_out` imports
`fs_aero` inside a function, `stage_controls` imports `fs_aero` for one
face picker, and every stage hashes every snapshot JSON: an edit to
`fs_aero.py` or a snapshot re-runs all eight stages (~1.5 h). And the car
stage alone took 1618 s on its last run against the README's "~5 min".

**Fix.**
- `build.py` starts each stage as `build.py --trace-stage RECORD SCRIPT
  ARGS`: the stage runs as `__main__` under an audit hook that records
  every `generators/` file it opened for reading, and on exit every
  `generators/` module loaded; each with its content hash as read (a file
  edited during the run is recorded as such, so the stage stays stale).
  The stage's key is then those files' hashes plus its projects' digest;
  a stage never traced keeps the static key. What a stage writes is no
  input of its own.
- `plane_face` moves to `fs_shapes.py`, so `stage_controls` no longer
  imports `fs_aero`.
- The car stage: time each phase (the build's steps and the RPCs per
  method within them, the clash sweep's sweep and its exact calls) and
  remove the generator's share. Measured first: the clash sweep is 786 s,
  of it 774 s for 3634 named exact `interference` calls, two thirds of
  them `clear`; the mesh sweep itself 11 s. A named mesh check first
  (0.002 s a pair) and the exact boolean only where the mesh does not
  read `clear` (on a 150-pair sample the mesh never read clear a pair the
  exact check did not).

- **Studies are off by default** (`fs_studies`): a stage run builds and
  checks the geometry; `--studies` solves its studies, `--check` opens its
  saved project and runs only the studies and checks. A study whose
  cache key still matches is reported cached; one with no match is
  `unchecked (studies not run)`, and so is every rule it backs, never
  pass. `build.py --studies` and `build.py --check` pass them on.
- **The aero stage's studies are laminate shells**: each wing and the
  undertray as shells with their plies (twill prepreg, the undertray's
  Nomex sandwich), every T 8.3 case and the wing's lateral case as load
  cases of one study per part (one mesh, one factor); the front wing's
  T 8.3.1 on the old smeared solid kept as the cross-check. The BOM
  weighs the laminated parts as laid up; the car's mass reads it.
- **Generator time in the car stage**: the bodywork's opening search
  (12 M point-segment calls, vectorised), the wing sections' B-spline
  evaluation (vectorised), the frame designed once a process.

**Verified by** a traced full build, then `touch`-ing (editing)
`fs_aero.py` and `build.py --dry-run`: only aero and car are stale; the
car stage's step timings in `car.json`, and the README's timing paragraph
from them.

## 2. The cockpit: the dash low, the buttons where the rules put them

**Problem.** The dash panel stands 80 mm above the front hoop's top on its
centre line (z ~700 against the hoop's 617): drag, and it sits in the band
of the driver's forward view that the hoop leaves free. The switch panel
(cockpit shutdown button, TS on, the sounder) is a plate standing out at
y -245 beside the hoop's leg, toward the front-left wheel in the
screenshot. The lamps' contact blocks behind the panel render as white
boxes.

**The rules.** T 11.4.4: the cockpit shutdown button >= 24 mm, in easy
reach of the belted driver, alongside the steering wheel and unobstructed
by it or any other part. EV 5.8.12 / EV 6.3.8: the AMS and IMD lamps red,
"easily visible from inside and outside the cockpit even in bright
sunlight", lettered. EV 4.10.10: the TS-off lamp green, in the cockpit,
visible in sunlight. EV 4.11.2: TS on from within the cockpit. T 2.8.6 /
T 2.8.8: the wheel within 250 mm of the hoop, its top under the hoop's top
(unchanged). T 4.2.1/2: the cross-section template passes (top z 418.7
over |y| <= 175; only the wheel and loose padding may be removed). T 4.11:
egress in 5 s (nothing new over the legs).

**The shape.** A **dash cowl** behind the front hoop's top: a CFRP
moulding (1.2 mm, a 3-ply layup) from the hoop's top bar back to
x ~250, its top no higher than the hoop's top tube, its sides down to
z ~480 inside the hoop's legs. Under it, the AiM display tilted ~20 deg
back so its face looks at the driver's eye, its top under the hoop's
top and its bottom above the line from the eye over the wheel's flat top
(seen over the wheel, as on a real FS car). On the cowl's top face,
toward the driver, the AMS, IMD and TS-off lamps (seen from the seat and,
standing on the cowl's top, from outside over the cockpit opening). On
the cowl's right cheek, beside the wheel's right grip and outside its
swept circle, the cockpit shutdown mushroom and the TS-on button; the
sounder behind the cowl. The cowl is screwed to the dash tabs on the hoop's
top bar and to two tabs on the hoop's legs. The old switch plate and its
tab go.

The geometry, from `fs_templates.percy` (eye ASSUMED 90 mm ahead of the
helmet's centre, 10 mm under it), the wheel (`fs_controls.steering`, the
D plate's flat top), the hoop (`fs_frame` layout): checked by the
generator's 2D side-view rays on |y| 0, 60, 120: (a) no dash part rises
above the line from the eye over the hoop's top (the dash hides nothing
the hoop does not); (b) the screen's corners are seen from the eye over the
wheel's flat top and under the cowl; (c) the lowest ground point the driver
sees ahead on the centre line (over the hoop and the nose) is reported;
(d) the shutdown button: outside the wheel's swept circle, its distance
from the right grip, nothing between it and the hand. App checks: the
car's clash sweep, attachment, sources, the zones requirement for T 11.4.4
re-drawn round the new place, the template's contained/clear requirements.

The lamps' back: the M22 LED element and the contact block drawn from
Eaton's drawing (a stepped body, the terminal screws), not a white box.

## 3. The rear wing's elements read as their airfoils

**Problem.** The rear flaps render as thin flat strips. Each element is the
S1223 section extruded and hollowed (`fs_aero.build_element`); find why the
render loses the section (tessellation of the hollowed spline body, or the
hollow cutting through the skin), fix it in the build, and give each flap
proper brackets: the flaps carried at the endplates and on the stays, not
fused into one body.

**Verified by** close renders of each wing, the section on `set_section`,
and the aero stage's T 8.3 and lateral studies re-run passing.

## 4. The last envelopes

- **Dampers**: the Öhlins TTX25 MkII drawn from its drawing (body, the
  reservoir's piggyback head, the shaft, the eyes, the spring and its
  perches), its mass the catalogue's.
- **Master cylinders**: the Tilton 76-series drawn from its drawing (the
  flange with two holes, the bore body, the pushrod and boot, the ports).
- **TSAC maintenance plugs**: the Amphenol SurLok-class plug and receptacle.
- **AMS slaves**: a board per segment on stand-offs with its sense harness
  to the cell taps.

## 5. Pack D, and the rest of the mass list

Pack D (P50B 140s4p, eight sections) against C on `fs_acc_thermal`'s row
model; if it holds and its box fits the rear bay as the frame stands (or a
longer bay costs fewer points than D gains), build it; else record the
numbers. Then the suspension's frame tabs, the pedal tray against a study
of its 2 kN path, the steering's pinion and bearing housings as built.

## Verification

Every piece: the stages it touches re-run, `clash.to_resolve` 0, the rules
report with no failing row, attachment and sources passing, the zones, CoG
and the mass delta reported. At the end a full `build.py` run, close-up
renders before and after (`scratch/fs_ev/cockpit_*.png`, `wing_*.png`).
