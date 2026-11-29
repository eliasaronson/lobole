# Beam studies: drawn on the tubes, in the panel, and on CalculiX

A beam study ([beam studies](../simulation/README.md#beam-studies)) is
answered over the RPC only: nothing draws its result, the simulation panel
cannot make one, and `solver: calculix` is refused on it. This builds the
three.

## The problem

- **A result nobody can look at.** A frame's peak is a member's name and
  an arc length in JSON; a person reading the car wants the hot tubes in
  colour and the frame's twist exaggerated, as a solid study shows them.
- **No GUI.** The panel's model is solid only, and a point load needs a
  point typed in; picking a tube is the natural way to place one.
- **One program's answer.** Every other static procedure has CalculiX
  beside it as a second, independent program; a beam study does not.

## The shape of the fix

- **Drawn on the tubes.** `FieldRenderer` already draws a warped, coloured
  triangle set. A beam result feeds it the members' own tessellation, each
  vertex mapped to its arc length on its member's path (the projection
  `tube::MetalAlongPath` already does per vertex): its scalar interpolated
  along the member between element ends, its displacement the
  centreline's (interpolated with the section's rotation, a cubic in the
  element) plus the section's rotation applied to its offset from the
  axis. Fields: `combined_stress`, `fibre_stress`, `axial_stress`,
  `bending_stress`, `factor_of_safety`, `displacement`; `fem::NodalField`
  gains the member fields, and a solid-only field is listed greyed with its
  reason, as a field a study lacks is now. `set_result_display` and
  `export_study_result` take the same fields.
- **The panel.** The study's model combo (solid, beam); on a beam study the
  load tools place a support or a load by clicking a tube, which writes the
  path point under the cursor as `point_mm` (a joint when the click lands
  within one OD of one), and the couple tool takes several picks.
- **CalculiX.** The deck writes each element as a `B32` (a mid-node at the
  chord's middle) with `*BEAM SECTION, SECTION=PIPE` (outer radius, wall),
  the rigid links as `*RIGID BODY` on a reference node or `*EQUATION`s, the
  point loads as `*CLOAD` and the supports as `*BOUNDARY`. ccx expands beams
  into C3D20R bricks, so its answer is a second program's, not a closed
  form: the four beam reference cases run on it (`"calculix": true`) held
  to their tolerances, and the in-house agreement is reported beside the
  result as it is for a solid study.

## Files

- `src/ui/SimulationView.cpp` (`BuildResultOverlay`, `ResultFieldOf`,
  `FieldRefusal`), `src/core/fem/FemFields.{h,cpp}`, the simulation panel
  (`src/ui/StudyPanel.cpp`), `src/ui/RendererSync.cpp` if the overlay's
  inputs change.
- `src/core/fem/Calculix.{h,cpp}`: the beam deck and reading its answer
  (node displacements and section forces) back into a `beam::Solution`.
- `src/core/fem/FemBeamStudy.cpp`, `SimRunActions.cpp`: route a beam study
  with `solver: calculix` to the deck instead of refusing it.
- `tests/fem_reference/beam_*/expected.json`: `"calculix": true`.

## Verification

- A GUI case `simulation/beam_study_on_a_frame`: build a small frame, make
  a beam study from the panel, place a support and a load by clicking
  tubes, run, and read a member's colour from the field against its
  `combined_stress_mpa`.
- `tests/render_pixel_smoke.py` if `RendererSync.cpp` changes.
- The beam reference cases on CalculiX within their tolerances, and the FS
  frame's beam studies (`generators/fs_ev/stage_frame.py` builds them in
  `scratch/fs_ev/frame.lob`) on both programs.
