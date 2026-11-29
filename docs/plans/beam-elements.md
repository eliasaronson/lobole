# Beam elements for tube frames

A tube frame built with the tube system studied as what it is: a space frame
of welded beams. Static load cases, the frame's torsional stiffness, supports
and loads at points, and per-member answers (axial, bending, torsion,
combined stress, factor of safety) with node displacements, drawn on the
tubes.

## The problem

- **FEM has only tet10 solids** (docs/simulation/README.md#not-done), and a
  multi-body part solves each body on its own. A coped frame is one body per
  member with weld gaps between them, so a study of it is 77 unconnected
  tubes. Fusing the members into one solid is what the FS EV generator does
  for a four-member sub-frame, and the peaks it gets are the joints'
  singularities (scratch friction-frame item 5), not stresses.
- **So the frame's stiffness is not an app answer.** `check_frame` says so in
  `not_checked`; the roadmap lists beam elements under §4.
  `generators/fs_ev/fs_frame_fem.py` is a 600-line numpy beam model (12-DOF
  Euler-Bernoulli, rigid welded joints, rigid "tabs" to off-frame points,
  torsion by a vertical couple at the front pickups with the rear held, the
  rules' load cases, member sizing) that every FS number is labelled "not the
  app" for. The app's answer should replace it.
- **The member graph check_frame builds is not good enough for a model.** It
  clusters member ends within one OD using each centreline clipped to its
  metal, so a member coped onto a neighbour at a shallow angle joins no node
  (friction-frame item 1: 43 mm short at 33°). A beam model built on that
  graph would leave the diagonal hanging and the bay a mechanism.

## The shape of the fix

### The model is built from the design, not the metal

`fem::BuildFrameModel` (new, `src/core/fem/FemBeam.{h,cpp}`) reads the part
the way `tube::Members` does (`src/core/tube/CutList.cpp`) and builds:

- **Members**: every body whose provenance is a `Pipe` on a `Curve3D`
  `bent_path`, with that Pipe's `outer_diameter` and `wall_thickness`. Its
  axis is the PATH (line–arc–line, the evaluated curve, unclipped), not the
  metal. A body that is not a member (a tab, a gusset, a plate) is not
  modelled and is listed by name in the result's `not_modelled`, with what
  that means: leaving a gusset out is a lower bound on stiffness.
- **Joints from the Copes.** Every `Cope {against, mitre}` names the
  neighbours a member meets; that is the topology, stated by whoever built
  the frame (docs/tube/README.md#cope-and-mitre). A joint is the closest
  approach of the two paths: for `against`, the member's end and the point
  on the neighbour's path nearest it (the neighbour is split there); for
  `mitre`, the closest approach of the two ends. A member end with no Cope
  joins the nearest path within one OD of it, measured end-to-PATH (never
  end-to-end), and is otherwise `member_end_unattached` in the result.
- **Eccentric joints are rigid offsets, not stiff beams.** Where the two
  paths miss by more than a hundredth of the smaller OD (a gap joint, the
  bulkhead support landing 28 mm off the SIS node), the two nodes are tied
  by an exact rigid link (the slave's six DOF eliminated through the
  master's, a 6×6 transform), and the joint is reported with its
  eccentricity. The generator's 1000×-stiffer beams are what this replaces:
  they cost conditioning and are not rigid.
- **Bends are chains of straight elements**, each subtending at most a
  fraction of the bend derived from its radius so the chord sag stays under
  a hundredth of the OD. A bent tube is more flexible than a straight one
  (the ovalisation Kármán's factor describes) and thinner on its outside
  (`tube::WallAfterBend`); neither is modelled, and `not_checked` says so.

### The element and the solve

- **Two-node 3D Timoshenko beam**, 12 DOF, thin-walled circular section from
  OD and wall (A, I, J = 2I, shear factor of a thin tube), consistent loads
  for gravity. Exact at the nodes for a prismatic member with end loads, so
  the reference cases below hold to rounding, not to a mesh. The element's
  orientation is irrelevant to a circular section, which removes the usual
  "which way is the beam's y" input.
- **Direct solve, CPU, always.** A FS frame is ~80 members, split at joints
  and bends into ~1500 nodes, 9k DOF; the 91-member chassis is the same
  order. `SimplicialLDLT` factors that in milliseconds and every load case
  reuses the factor (the shape of `fem::SolveCases`, `FemSolver.cpp:373`). The GPU solver is a
  matrix-free tet10 SpMV with a multigrid built on the tet mesh
  (`src/femgpu/TopoSpmv.h`: 30 DOF slots per element); it has nothing to
  offer a beam model, and a beam study never offers it. `solver` reads
  `cpu (beam, SimplicialLDLT)`. The residual acceptance (`‖Ku − F‖ ≤ 1e-6
  ‖F‖`) and the rigid-motion refusal (`fem::FreeRigidMotion`, here over six
  DOF per node: a frame held at three points on a line is free to turn
  about it) apply unchanged.
- **Stress recovery per element end**: N/A, bending |M| c / I (the
  resultant of both bending moments, which is the extreme fibre's for a
  circular section), torsion T c / J, transverse shear 2V/A; combined von
  Mises √(σ² + 3τ²) with σ = N/A + |M| c/I and τ the torsion plus shear
  stress at that fibre (conservative: both at their peak). Factor of safety
  is the study's (or the body's) yield over it. 4130 is the library row
  `steel_4130_normalized` (yield 435 MPa, normalized, per MatWeb/ASM); a
  welded yield, which the heat-affected zone lowers below that, is stated by
  the study's own material.

### The study

- `fem::Study` gains `model`: `solid` (the default, absent from the file) or
  `beam`. A beam study is `static` only; modal and buckling on a beam model
  are refused naming what is accepted (the element would take a consistent
  mass and a geometric stiffness; neither is in this plan).
- **Anchors are points**, because a frame's loads arrive at pickups, belt
  anchors and the hoop's top, not on faces. A beam load or support carries
  `point_mm` (part frame; each coordinate may be an expression, so a pickup
  variable moves the load with the pickup) and resolves to the nearest point
  of the nearest member's path, which becomes a node. A point farther than
  one OD from every path is refused, unless the load says `link: true`, which
  ties it to that nearest point by a rigid offset (the generator's tab,
  exact). A point may also be given as a named joint (`joint: [member,
  member]`).
- Supports: `fixed` (six DOF), `pinned` (three translations), `held {dofs:
  ["x","y","z","rx","ry","rz"]}`. Loads: `force {force_n: [x,y,z]}`,
  `moment {moment_n_mm: [x,y,z]}`, gravity, and `couple {points_mm[],
  axis, torque_n_mm}`: equal forces at the points, each square to the axis
  and its lever, summing to the torque, which is how a frame is twisted
  through its pickups. Load cases group them as on a solid study, one
  factor for all.
- **Torsional stiffness is a probe, not a special study**:
  `rotation {points_mm[], axis}` in `study_results` gives the least-squares
  rigid rotation of those nodes about the axis (the generator's
  Σ u·y / Σ y²), and `torsional_stiffness_nm_per_deg` when the case carries
  one couple about the same axis. The FS case is then: the rear pickups
  `pinned`, a couple of 1000 N·m at the front pickups, probe the front
  pickups about x.

### Results

`study_results` on a beam study, per case:

- `members[]`: per member (its body name) the largest |N|, |M|, |T|, the
  combined stress with the arc length along the member where it peaks, and
  its factor of safety; `nodes[]` displacement and rotation; `reactions[]`
  per support; `joints[]` with their eccentricity; the frame's mass from the
  sections and path lengths (the cut list's lengths are the metal's; the
  model's are node to node, so the two are reported apart).
- `study_probe` and the `study_result` requirement take a member by name
  (`member_stress`, `member_fos`) and a node's displacement by point, so a
  requirement can hold "no member under FoS 1.0 in any case".
- **Drawn on the tubes.** `FieldRenderer` already draws a warped, coloured
  triangle set; a beam result feeds it the members' own tessellation, each
  vertex mapped to its arc length on its member's path: its scalar
  interpolated along the member, its displacement the centreline's plus the
  section's rotation applied to its offset from the axis. Fields:
  `combined_stress`, `axial_stress`, `bending_stress`, `factor_of_safety`,
  `displacement` (`fem::NodalField` gains the member fields; a solid-only
  field is listed greyed with its reason, as now).

### CalculiX

The deck writes `B32` elements with `*BEAM SECTION, SECTION=PIPE` and the
rigid links as `*RIGID BODY`/`*EQUATION`, so `solver: calculix` cross-checks
a beam study as it does a solid one. ccx expands beams into C3D20R bricks,
so its answer is a second program's, not a closed form: held to the
reference tolerances, not to rounding.

## Files

- `src/core/fem/FemBeam.{h,cpp}` (new): the model from the part (members,
  joints, splits, links), the element, assembly, solve, recovery. It is its
  own structure beside `FemMesh` (`FemMesher.h`, tet10 only), with its own
  result (`FemBeamResult`: per node six DOF, per element end the section
  forces), because nothing in `FemMesh`/`FemResults` has a rotation DOF; a
  `StudyBodyResult` holds one or the other. The solver name is a constant
  beside the others in `FemSolveOptions.h`.
- `src/core/tube/CutList.{h,cpp}`: the member walk the model shares (path,
  stock, body) exposed for it; `src/core/tube/Frame.cpp`: check_frame's
  `bay_not_triangulated` and `member_end_unattached` read the same joint
  graph, which fixes friction-frame item 1 for check_frame too, and its
  `not_checked` points at a beam study.
- `src/core/fem/FemStudy.h`, `SimStudy.cpp` (route a beam study to
  `FemBeam`, its input hash), `FemCheck.cpp` (a beam study's checks),
  `FemFields.{h,cpp}`, `Calculix.cpp`.
- `src/core/io/SerializeStudies.cpp`: `model`, point anchors, `link`,
  `couple`, `held` DOFs; `kVersionPending` raised, golden
  `tests/golden/vNEXT-beam-study.json` + `.expect.json`, a row in
  docs/versioning/format.md's *Pending changes*.
- `src/remote/RemoteSimulation.cpp`: `add_study {model}`, `add_load` with
  `point_mm`/`joint`/`link`, the result rows, `MethodDoc` rows with unit
  suffixes (`rpc_units_gate`).
- `src/ui/SimulationView.cpp` (`BuildResultOverlay`, `ResultFieldOf`,
  `FieldRefusal`: the tube vertices and the member fields) and the
  simulation panel: the model combo, placing a point load by clicking a tube
  (its path point).
- `src/core/fem/FemReferenceCases.h`: a `static beam` procedure in
  `kReferenceProcedures` and its branch in `ReferenceProcedureOf`, so a beam
  result's `receipt.verified_by` names the beam cases, not the tet10 ones.
- `src/remote/RemoteRequirements.cpp`: `study_result` and `study_probe` on
  member quantities (and their sweep limits).
- `docs/simulation/README.md` (a *Beam studies* section, *Not done*),
  docs/tube/README.md (*Not built*), docs/roadmap.md §4.
- `generators/fs_ev/`: `stage_frame.py` asks the app for torsion and the rule
  cases; `fs_frame_fem.py` stays as the cross-check until the numbers agree,
  then goes, with its sizing loop driven over the RPC.

## Verification

- **Reference cases** (`tests/fem_reference/`, `tools/fem_reference.py`, on
  docs/simulation/reference-cases.md), each built as tubes with the tube
  system and run through the RPC:
  - a straight tube cantilever, tip force: P L³/3EI + P L/(k G A);
  - the same tube in torsion: T L / G J;
  - a tube in tension: F L / E A;
  - a thin ring of bent tube under a diametral load: δ = (π/4 − 2/π) P R³ / EI
    (Roark, ring under diametrically opposite loads), which checks the bend
    discretisation;
  - a portal frame (two columns and a beam, fixed feet, horizontal load at
    the top), its sway from the slope-deflection closed form, which checks
    rigid joints;
  - an L-frame whose two members miss by a stated offset, which checks the
    rigid link against the same frame with the offset modelled as a member
    of the offset's length at infinite stiffness (closed form by unit load).
- **The cross-check**: `generators/fs_ev` on the FS EV frame — the app's
  torsional stiffness and every rule case's peak stress and load-point
  displacement against `fs_frame_fem.py` on the same graph, held within 2 %
  (Timoshenko against Euler-Bernoulli and the generator's 1000× tabs are the
  expected difference; anything more is a disagreement to find, not a
  tolerance to widen). And against the existing fused sub-frame solid study
  on displacement (3 % today between generator and app).
- `tests/test_fem_beam.cpp`: the model from a frame (a coped shallow
  diagonal joins its bay, an end with no cope joins a path, an eccentric
  joint reports its offset, a gusset body is listed `not_modelled`), the
  rigid-motion refusal on a frame held on a line, a point too far without
  `link` refused, modal on a beam model refused.
- `tests/test_frame.cpp`: friction-frame item 1's floor rectangle with a
  shallow coped diagonal is triangulated.
- GUI: a `simulation/beam_study_on_a_frame` case places a support and a
  load by clicking tubes, runs, and reads a member's colour from the field;
  the render pixel smoke if RendererSync changed.
- `regen_honesty_smoke` / `refused_calls_smoke` rows for the new refusals.

Size: ~3 k lines (model and solver ~1.2 k, study/serialization/RPC ~0.6 k,
display ~0.4 k, tests and reference cases ~0.8 k); one format bump.
