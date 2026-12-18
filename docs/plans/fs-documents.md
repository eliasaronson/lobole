# The FS EV's documents from its model

The rules ask the team for documents built from the car: the SES and
its 3D model, the ASES, the IAD, the ESF and the drawings of the overall
car. `generators/fs_ev/` carries the SES as a `doc` row and writes none
of them. This plan makes the build write what each document takes from
the model, so a sheet's numbers are the receipts' and change with the car.

## The problem

- **T 3.7.3's SE3D is not exported**: "a three dimensional CAD model of
  the chassis including all members of the primary structure and their
  mechanical attachment details ... the TSACs and their attachment".
- **The SES, ASES and IAD inputs are typed by nobody.** T 3.7.1's SES
  takes the tube table and the joint cases; EV 5.5.4's ASES the
  materials, drawings, fastener locations, section weights, the cell and
  each section's position; T 3.18.1's IAD the impact attenuator and the
  AIP. The values are in `frame.json`, `accumulator.json` and the
  systems receipt; `fs_rules.py` lists the sheets as `doc` rows with no
  link to them.
- **There is no ESF.** EV 9.1.1 asks for "structured documentation of
  their entire electrical system"; `lv_loom.json` is a wire list. The
  shutdown circuit's series order (EV 6.1.2; EV 6.1.4, the TSMS last
  before the AIRs) is implied by the loom's wire pairs, not stated, and
  there is no single-line diagram of the tractive system.
- **S 4.2.3's three drawings** (front, top and side, with the overall
  dimensions) are renders only.

## The shape of the fix

1. **The SE3D**: a build step that exports the frame (every primary
   member and its attachment details: the tabs, the bolted joints), the
   AIP, the TSAC and its mounts from `Car` to one STEP, structured by
   part (`export_step` on a selection), and a row under T 3.7.3 that the
   file holds every primary member's body.
2. **The sheets' inputs**: one JSON per sheet (`ses_inputs.json`,
   `ases_inputs.json`, `iad_inputs.json`) written from the receipts:
   for the SES the members' sizes, materials and lengths and the joint
   cases (`fs_joints`); for the ASES each section's mass and position,
   the cell's datasheet, the materials and the fastener locations from
   the accumulator's mounts; for the IAD the attenuator's part and the
   AIP's plate. The `doc` rows name their file.
3. **The ESF's two structured parts** as data, from which the loom
   (`fs_loom.py`) and `fs_hv.py` build instead of each holding its own:
   the shutdown circuit as an ordered list of its elements (master
   switches, buttons, BOTS, inertia switch, IMD, AMS, BSPD, HVD's
   interlock, TSMS last), with a row for EV 6.1.2 / EV 6.1.4 that the
   loom's wires connect them in that order; and the TS single-line
   (cells, sections, fuse, AIRs, precharge, HVD, logger, junction box,
   inverters, motors, discharge, TSMPs) with each element's part and
   rating, which the rating walk of EV 3.2.2 reads.
4. **The three drawings**: a drawing of `Car` with front, top and side
   views and its overall length, width, height and wheelbase dimensioned,
   exported to PDF by the build.

## Files

`generators/fs_ev/`: `build.py` (the export and the drawing steps),
`stage_car_present.py` (the drawing, the SE3D), `stage_frame.py` and
`fs_joints.py` (the SES inputs), `stage_accumulator.py` (the ASES
inputs), `stage_systems.py` (the IAD), `fs_loom.py` and `fs_hv.py` (the
SDC order and the single-line), `fs_rules.py` (the `doc` rows' files, EV
6.1.2, EV 6.1.4, T 3.7.3).

## Verification

`python3 generators/fs_ev/build.py --port <port>`: `scratch/fs_ev/`
holds the SE3D's STEP, the three sheets' inputs, the SDC order and the
single-line, and the drawing's PDF; reimporting the STEP gives a body
for every primary member; swapping two elements in the SDC's list fails
EV 6.1.4's row against the loom (a negative control); the EV 3.2.2 walk
reads its elements from the single-line.
