# A Formula Student EV to the 2027 rules

## The problem

Every showcase so far is one mechanism done deeply (the OM615, the clock,
the Strandbeest) or one subsystem done broadly (the FS chassis, the grill).
None of them is a whole product whose every area has to be right at once
and against an outside authority. A Formula Student car is that: a steel
space frame, suspension, four wheel corners with hub motors and planetary
reductions, an accumulator, aero, controls, and a rulebook (FS Rules 2027
v1.1) that says what the design must satisfy, in numbers.

The aim is a car that is competitive in what the app can measure — mass,
centre-of-gravity height, weight split, yaw inertia, chassis torsional
stiffness, suspension kinematics, stiffness per kilogram of the loaded parts —
and that passes every rule a model can check, proved by the app, not
asserted. What it cannot measure (aero forces, lap time, the electrical
system) is said so, never implied.

## The shape of it

One generator, `generators/fs_ev/`, writing to `scratch/fs_ev/`. Every
dimension derives from a few top-level choices in `fs_spec.py` (wheelbase,
tracks, wheel size, the driver template, the cell, the motor) and carries
its provenance — a rule ID, a datasheet, or the computation it came from.

| module | what |
|---|---|
| `fs_spec.py` | the top-level choices, the targets, and every derived number |
| `fs_rules.py` | the rulebook as data: each checkable rule's ID, value and how it is checked (geometry, keep-out body, FEM load case, mass) |
| `fs_templates.py` | the 95th-percentile driver template, the cockpit opening and cross-section templates, the tire keep-out zones and the aero box, as bodies |
| `fs_frame.py` | the frame's node graph, DESIGNED from the template, the suspension pickups and the accumulator, then built with the tube system (reusing `generators/chassis/chassis_frame.Frame`) |
| `fs_frame_fem.py` | torsional stiffness, and the hoop, harness and bulkhead load cases |
| `fs_suspension.py` | hardpoints, chosen by a search against kinematic targets; wishbones, push/pullrods, rockers, dampers, anti-roll bars; motion studies in bump, roll and steer |
| `fs_corner.py` | upright, hub, bearings, the motor and its planetary reduction, brake disc and caliper, wheel and tire |
| `fs_accumulator.py` | cells, segments and sections to the EV 5 limits, the container in sheet metal, its 40/40/20 g load cases |
| `fs_controls.py` | steering rack and column, pedal box, master cylinders, seat, harness mounts |
| `fs_aero.py` | front and rear wings and the undertray from published airfoil sections, inside the T 8 box |
| `fs_parts.py` | bought parts: a vendor STEP where one can be fetched, otherwise a datasheet envelope named as such |
| `build.py` | builds everything, runs every check, writes the receipt and the rules report |

The FEM runs on the GPU wherever the app can: every static study large
enough for the iterative solver and every topology study. The receipt
records the solver each study reports, so a CPU fallback is visible.

## Top-level choices

- **EV, four-wheel drive, a hub motor in each upright with a planetary
  reduction.** It is where the competitive cars are, and it puts the design
  work into parts the app can design and measure.
- **Steel space frame**, not a monocoque: the app has no laminate FEM.
- **Manual driving only.** The 150 driverless points are given up and said so.
- **10-inch wheels.**
- **Cells: a 21700 cell, 140 in series** (5 sections of 28s at 117.6 V, under
  the 120 V per section limit), with the parallel count set by the energy
  target and the 6 MJ / 12 kg limits per section.
- **80 kW at the accumulator** (EV 2.2); the motor and the reduction ratio are
  sized from the tire radius and the top speed.

## Phases

Each phase ends with something built, checked and in the receipt.

1. **Spec, rules and templates.** `fs_spec`, `fs_rules`, `fs_templates`.
   Verified by placing the templates at the spec's positions and checking
   the geometric rules that need only those (wheelbase, track ratio, the
   template's hip-to-pedal distance).
2. **Frame.** Node graph designed to T 3 (hoop heights, angles and bracing,
   the side impact zone, the bulkhead and its supports, the impact
   attenuator's mount) and built as tubes. Verified by `check_tube` and
   `check_frame`, the template clearances, the tube sizes against T 3.2's
   table per member role, and the mass.
3. **Frame stiffness and load cases.** See "What the app cannot do yet".
4. **Suspension.** Hardpoints searched against the targets (camber gain,
   roll centre height, scrub and kingpin, bump steer, Ackermann, motion
   ratio); built as an assembly, with motion studies over bump, roll and
   steer. The kinematic curves come from `include_poses` and `trace`.
5. **Wheel corners.** Planetary reduction sized by the epicyclic relation;
   the upright topology-optimised on the GPU under braking, cornering and
   bump, then verified by a static study; the hub, bearings, disc and
   caliper. Rim clearance ≥ 5 mm to everything non-rotating (EV 4.4.3).
6. **Accumulator.** Sections, cell layout, the container in sheet metal,
   FEM at 40/40/20 g, the placement rules (inside the primary structure, the
   impact-structure distances), the segment removal path.
7. **Controls and cockpit.** Steering, pedal box (2 kN brake pedal case),
   seat, harness mounts (13/13/6.5 kN), firewall, head restraint.
8. **Aero.** Wings and undertray inside the T 8.2 box and the keep-out
   zones, mounts checked at 200 N / 225 cm² and 50 N point loads. Drawn and
   rule-checked, not evaluated.
9. **Whole car.** Assembly of everything; mass, CoG, weight split, yaw
   inertia, the tilt criterion; the rules report (every checkable rule:
   pass, fail, or not checkable and why); BOM; renders and a film.

## What the app cannot do yet

These are app decisions held for the user; the generator works around each
one and says so in the receipt.

- **Frame stiffness.** There are no beam elements, and a coped multi-body
  frame is solved body by body. Until beam elements exist, the generator
  computes torsional stiffness with its own 3D frame model from the node
  graph and labels it as the generator's number, cross-checked against one
  solid FEM study of a fused sub-frame on the GPU.
- **Aero forces.** No CFD. An OpenFOAM hand-off would be the way
  (drive the external tool, don't rebuild it).
- **Kinematic requirements.** No requirement measures a motion-derived value;
  the generator writes each into a project variable checked by an
  `expression` requirement.
- **Bought hardware.** No rod ends, spherical bearings or hub-sized bearings
  in the standard parts; they are modelled from datasheets.

## Verification

`python3 generators/fs_ev/build.py --port <port>` builds the car and writes
`scratch/fs_ev/fs_ev.json`, the receipt: every check, every study with its
solver, every target against its achieved number, and the rules report.
Negative controls must fail: a main hoop 10 mm too short (the helmet line),
a 1.0 mm hoop wall (T 3.2), an accumulator section over 120 V.
