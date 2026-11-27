# Printed snap-fits

A print-only dogfood round: a cantilever snap hook, a flexure clip and a
living hinge, designed and checked in Loböle, printed in PLA (PETG where
there is filament for it), on the P1S profiles (`K5 PLA on P1S`,
`PLA on P1S`, `~/.config/lobole/print_profiles/`). Snap-through (a bistable
element) is not part of it; why is below.

## The problem

A snap-fit is a part that is MEANT to bend. Nothing in the app knows that.

- **No feature.** `kFeatureTypes` (`src/core/io/SerializeFeatures.cpp`)
  has nothing for a hook, a latch or a flexure. The nearest is Rib (an open
  profile thickened into a body), which knows no beam, no undercut and no
  ramp. A hook today is a sketch and an extrude, and the design intent
  (this beam flexes this far, this way) lives nowhere.
- **The checks read a snap as a defect.** The clash checks relieve an
  engaged thread, a ring's grip and a press fit, and nothing else
  (docs/inspect/README.md#designed-overlaps; docs/roadmap.md lists "a
  snap-fit hook" as reading as a clash). A lid closing over its latch is a
  clash in a motion study, and `check_insertion` fails the ramp.
- **The study answers the wrong question.** A snap is deflection
  controlled: the undercut sets how far the beam bends, and what breaks it
  is the STRAIN at the root. A static study (linear tet10,
  docs/simulation/README.md) takes forces, reports stress, displacement and
  the stress tensor (`max_principal_mpa`, `layer_normal`), and no strain.
  The material rows (`src/cad/CADMaterials.cpp`) carry E, ν, yield and
  interlayer strength, and no strain limit. A requirement cannot hold a
  principal or across-layers stress either (`study_probe` quantities are
  von Mises only).
- **The print direction is known and never asked.** A part and each body
  carry a print direction (`printset::Settings::direction`,
  `RegenContext::printUp`); a teardrop hole and the printed mass read it,
  `check_print` takes one. Nothing asks whether a member that flexes has its
  layers across its root, which is the way printed snaps fail: a hook
  standing up the print direction peels at the first snap.
- **There is no number for what PLA takes.** The literature disagrees:
  Prusament PLA's datasheet gives an elongation at yield of 2.9 ± 0.3 %
  printed flat (3.2 ± 1.0 upright, ISO 527-1); Fictiv's snap-fit guide
  allows 4-8 % for PLA and halves it for a beam built along Z. Prusament
  PETG: 5.1 ± 0.1 % at yield, E 1.5 GPa printed (the app's row says 2.1,
  "generic"). Neither says how many snaps a printed root survives. Only a
  print on the user's printer can settle it, as the gap, the air and the
  slender ratio were settled.

### What linear FEM can and cannot say here

Measured for this plan on an offscreen instance (PLA, a straight hook
15 mm to its catch plus a 3 mm lip, 1.6 mm thick, 6 mm wide, root fillets
of half the thickness, held under its base, a unit force on the lip's top
at 18 mm):

| | FEM | beam formula |
|---|---|---|
| deflection at the load, per N | 0.413 mm (both meshes) | 0.4127 (P L³ / 3EI) |
| root tension, per N | 9.56 MPa on the fillet | 7.03 (6 P L / b t²) |
| mesh t/2 + root r/2, then halved | 1.5 s, then 14 s, GPU | |

- **Linear is enough for an ordinary hook.** The strain at a given
  deflection depends on geometry alone, not on E: at 1 mm at the load the
  study gives 1.00 % at the root fillet, the classic formula
  ε = 1.5 t y / L² gives 0.74 %. The difference is the fillet's
  concentration (1.36 at r = t/2, the hook generator's 1.41 is the same
  effect), which the formula leaves out and a printed root does not. The
  tip slope at that deflection is 1.5 y / L ≈ 5°, where geometric
  nonlinearity is small. The study must be loaded where the catch is and
  scaled by linearity to the undercut; no enforced displacement is needed.
- **Linear overstates the force near yield.** PLA's curve bends over before
  2.9 %; E is the initial modulus, so a force read at E is an upper bound.
  The strain is still right, since it is set by the deflection.
- **A living hinge in PLA is not elastic, and the app should say so.**
  Folding a web of thickness t through θ over a length l bends it to a
  radius l/θ, a surface strain of t θ / 2l. At 180° and two layers
  (0.4 mm) that is 0.63 / l: elastic in PLA only for l ≥ 22 mm, which is
  not a hinge. Every fold of a real one yields the root, so its life is
  low-cycle fatigue, which no linear solve predicts; PP is the material
  for it and the app has no PP row. What the app can say honestly is the
  strain, that it is past yield, and the cycle count the coupon measured.
- **Snap-through cannot be shown.** A bistable element's second state is
  past a limit point of the force-deflection curve; a linear solve has one
  equilibrium, proportional to the load, and never finds it. Showing it
  needs a geometrically nonlinear solve with arc-length continuation, which
  docs/simulation/README.md#not-done leaves to an external solver. So the
  round leaves it out rather than draw a picture the solver did not
  compute.

## The shape of the fix

### 1. Strain out of the study

- `study_results` adds `max_principal_strain_pct` {value, at, body} and
  `probe_study` `principal_strain_max_pct` (with at and mean): the largest
  tensile principal strain, from the stored stress tensor through the
  isotropic compliance, ε = ((1 + ν) σ − ν tr(σ) I) / E. It is exact for
  this solver's material, needs no format change and works on every saved
  result since v172. With `layer_normal`, `across_layers_strain_max_pct`
  beside the stress.
- `study_probe` (requirements) gains `principal_max`, `across_layers_max`
  and `principal_strain_max` as quantities, so the hook's and a snap's
  reading can be a requirement and not a receipt field.
- The materials gain `yield_strain_pct` and its source (PLA 2.9 and PETG
  5.1, Prusament datasheets v1.1, printed flat, ISO 527-1; TPU none), in
  `describe`'s `materials`. The PETG row's E is corrected to its printed
  datasheet value with the source named, or the row says why it differs.

### 2. The snap coupon and the measured strain

`generators/snap_coupon/` (output `scratch/snap_coupon/`), the
print_coupon pattern for a flexing part:

- **A row of hooks** of one length and thickness, each with a different
  undercut, so the root strain steps across the material's yield strain
  (the steps derived from the material's `yield_strain_pct`, through the
  FEM concentration at the coupon's own fillet, not the bare formula).
  Each hook snaps into its own window in a frame printed beside it.
  Labelled with its root strain.
- **Three orientations of the same row**: flexing in the layer plane (the
  beam lying on the bed, its thickness across the bed), flexing across
  layers (the beam lying flat, its thickness up), and upright (the beam
  standing along the print direction: the control expected to fail).
- **A living-hinge strip row**: webs of one, two and three layers and
  lengths stepped, to fold to 180° and count.
- **What to do with it**: snap each hook ten times (the count the user
  chooses, below); the largest strain that survives without a crack or a
  whitened root is the permissible strain for that orientation.
  `--record --profile NAME --in-layer-pct X --across-layers-pct Y` keeps
  them on the profile as `snap_strain_in_layer_pct` and
  `snap_strain_across_layers_pct` with one `snap_strain_source` (a strain
  without the source, or the source without a strain, refused, like
  `slender_ratio`), `vNEXT`: two numbers, since the two flex planes fail at
  different strains and the flex item reads the one a member uses; the hinge row's fold counts go
  on the card, not the profile, since they are a life and not a limit.
- Passes `check_print` itself, every item, and its own new flex item
  (below) for every hook but the upright control, which it must fail.

### 3. The SnapHook feature

A cantilever snap hook added onto a body: `type: "SnapHook"`.

- **Placement**: `face` (a planar face of the body it grows from, by
  element name), `at` (a point on it, mm, in the part's frame) and
  `toward` (the direction the hook's nose points, which is the direction
  it deflects away from, in the face's plane). Refused: a face that is not
  planar, a point off it, a direction not in its plane.
- **Size**: `length_mm` (root to catch), `thickness_mm` at the root,
  `tip_thickness_mm` (the taper; equal is straight), `width_mm`,
  `undercut_mm` (the nose's depth, which is the deflection), `lip_mm` (the
  nose's height past the catch), `insertion_deg` (the ramp from the beam
  axis) and `retention_deg` (the catch face; 90 holds for good, less
  releases under a pull), `root_radius_mm`. Each a value or an expression.
- **The defaults are derived** from what the hook catches and the part's
  print, never literals:
  - with `catch` (a face on the mating part, or its thickness as an
    expression), the length is the distance from the root face to the
    catch's face plus the profile's gap a side, and the undercut is the
    catch's ledge, capped at a fraction of the beam's length;
  - the thickness is the one that puts the root at the permissible strain
    over the design factor: from ε = 1.5 t y / L² times the concentration
    of the root radius, inverted, then rounded DOWN to whole wall lines
    (`line_width_mm`) when the hook flexes in the layer plane, or whole
    layers (`layer_height_mm`) when its thickness is along the print
    direction; a printed beam is a whole number of either;
  - the root radius half the thickness (the hook generator's, which keeps
    the concentration about 1.4 and mesh-independent), the width the
    length over two, the ramp 30° and the lip twice the undercut: ratios
    of the hook itself;
  - without a print process, the defaults that need one (the strain, the
    line, the layer) are refused, naming `set_print_process`, as the
    coupon refuses without a layer. With a material that has no yield
    strain (TPU), refused naming it.
- **Refusals**: a taper that thins the tip to nothing, a ramp outside
  (0, 90)°, a retention outside (0, 90]°, an undercut not under the
  thickness at the tip, a lip under the undercut, a hook that leaves the
  body's face, and any unknown key (refused naming the accepted ones).
- **The geometry** is one profile in the plane of `toward` and the face
  normal, extruded across the width and fused, so its faces carry stable
  names: `root_fillet_front`, `root_fillet_back`, `catch`, `ramp`, `tip`,
  `flank_*`; a study or a generator finds them by name, not by place.
- **Its evidence**, in the regen info and `describe_feature`, at the
  current numbers:
  - the root strain by formula (tapered beams integrated exactly, not by a
    table) and with the root's concentration, against the permissible
    strain, `limit_from` `profile` (measured) or `material` (its yield
    strain over the design factor, labelled unmeasured);
  - the deflection force and the insertion and removal forces,
    W = P (μ + tan α) / (1 − μ tan α), with μ from a material-pair row
    marked unmeasured until stated;
  - the tip slope and how far the linear deflection is from the elastica
    at that slope (Bisshopp–Drucker), so a hook bent past where the
    formula holds says so;
  - the orientation against the part's print direction (next section).
- **The GUI**: a toolbar tool (`###tb_snap_hook`) seeded from a selected
  planar face, with the `toward` arrow as a handle in the viewport and the
  evidence in the tool window; a `kToolCases` row so `defaults/snap_hook`
  holds it to the defaults rule.

### 4. The flex checks

- **check_print item `flex`**: every flexing member of the print, judged
  along the check's direction (the part's print direction by default). A
  member is a SnapHook feature, or a flexure the designer declared (the
  `flexure` requirement below): it is not inferred from the geometry, for
  the reason `ClearanceAssertion` gives (`src/core/Occurrence.h`).
  - **Fails** when the root's bending stress crosses the layers: the
    across-layer share of a uniaxial bending stress is σ (a · u)², a the
    beam's axis and u the print direction; the item fails when that share
    at the member's strain is over the material's interlayer strength over
    the design factor. No angle literal: a beam 10° off the bed passes, one
    standing up fails, and in between the numbers decide.
  - **Reports** the flex plane: `in_layer` (thickness across the bed:
    walls run along the beam) or `across_layers` (thickness up the print
    direction: skin layers), and the permissible strain each uses (the
    coupon records both orientations).
  - *Show* selects the worst member's root face, as the other items do.
- **A `flexure` requirement measure**: a static study, a load face, a
  direction, a required deflection (`deflection_mm`, or `fold_deg` and
  `length_mm` for a hinge), the root faces and the permissible strain.
  It scales the study to the deflection by linearity and reports the root
  strain, the force, the tip slope, the across-layers strain for the
  part's print direction, and pass or fail against the limit. This is what
  a flexure clip and a living hinge use, since neither is a SnapHook; a
  SnapHook's hook can use it too, the study then checking the feature's
  formula. A hinge past yield FAILS as elastic and its evidence says
  `plastic: life from the coupon's fold counts`, never a pass.
- **Mating**: the force by `flexure` and by the feature, and on the card,
  so the user can feel whether the latch closes by thumb.

### 5. A snap is a designed overlap

`Measure::ContactBetween` relieves a SnapHook's engagement as it relieves a
thread or a press: an overlap between the hook's nose and another part that
lies within the nose's swept depth (no deeper than the undercut, along
`toward`) is reported as `snap_engagements` {hook, depth_mm, at} and not as
a clash. Seated, the catch must clear: any overlap left at the end of
travel is a clash, with `snap_refused` saying why (deeper than the
undercut, on a face that is not the nose's). `check_insertion` and an exact
motion study take it through the same call, so a lid swinging shut over its
latch passes, and one whose lug is deeper than the undercut does not. The
roadmap line comes out.

### 6. The dogfood object: the snap box

`generators/snap_box/` (output `scratch/snap_box/`, `snap_box.lob`,
`snap_box.stl`, `snap_box_job.3mf` with a profile, `snap_box.json` the
receipt, `snap_box_card.md` the test card). A small box sized from its
contents (`--inner` W×D×H, every other size derived from it and the
profile), printed flat as one plate:

- **The lid's hinge** is the hinge box's print-in-place pin hinge
  (`generators/hinge_box/`), already printed and freed on the K5, moved
  into `generators/_lib.py` rather than copied, so a lid comes off the bed
  hinged.
- **The latch** is a side-acting SnapHook: a beam lying along the box's
  front wall (axis across the box, in the layers), flexing sideways in the
  layer plane, its nose catching a lug inside the lid's front skirt as the
  lid closes. The obvious latch, a hook standing up from the wall's top,
  stands along the print direction; the generator builds it too, as the
  negative control the flex item must fail.
- **A flexure clip** on the back: a U-spring that holds the box to a belt
  or a desk edge of a stated thickness (`--clip`), its opening the
  deflection; checked with `flexure` on its own study.
- **A living-hinge flap** over a small tray in the lid, tethered by a web:
  printed as the experiment it is (PLA: plastic each fold; the card asks
  for the fold count at failure), or in PETG with `--material petg` when
  there is filament.
- **Checks every run**: `check_geometry` verified on each part;
  `check_print` all items including flex, with the controls failing
  theirs; the lid's 0-180° motion study clean with the latch's engagement
  relieved (and failing with a lug deeper than the undercut); the latch's
  and the clip's `flexure` requirements at or under the permissible strain
  on two meshes within 10 %; the hook's formula with its concentration
  within 1-1.5 of the study at the root fillet (the probe above read
  1.36).
- **The receipt and card** carry, per flex member: the root strain (study
  and formula), the permissible strain and where it came from, the flex
  plane, the closing and opening force, the tip slope; and a table to fill
  in: closes by thumb, opens by thumb, snaps survived, whitening, the
  hinge's fold count.
- `generators/snap_box/test.json` runs it under ctest `-C generators`.

## Files

- FEM read-out: `src/core/fem/FemSolver.h` (the strain from `FemResults`
  stress), the probe in `src/core/fem/` beside `FaceStressOf`,
  `src/remote/RemoteSimulation.cpp` (`study_results`, `probe_study`, their
  `describe` rows), `src/cad/CADMaterials.{h,cpp}` (`yield_strain_pct`,
  source; the PETG modulus).
- Requirements: `src/core/Requirements.{h,cpp}` (`study_probe`
  quantities, the `flexure` measure), `src/remote/RemoteRequirements.cpp`.
- Profile: `src/core/PrintAllowance.h` (`snapStrainInLayerPct`, `snapStrainAcrossLayersPct`, source),
  `src/core/io/SerializePrintProfiles.cpp`, the part's embedded copy in the
  print serializer, the Settings window's profile page; `vNEXT`.
- Feature: `src/core/features/SnapHookFeature.{h,cpp}`,
  `src/core/io/SerializeFeatures.cpp` (`FeatureFromJson`, the
  `kFeatureTypes` row and contract), `python/lobole/mcp.py`
  (`FEATURE_FORMATS`), `src/ui/CreateActions.cpp`, `src/ui/Toolbar.cpp`,
  `src/ui/FeatureEditor.cpp`, the handle in the viewport-handle drawer;
  `kVersionPending`, `tests/golden/vNEXT-snap-hook.json` and its
  `.expect.json`.
- Print check: `src/core/PrintCheck.{h,cpp}` (the `flex` item),
  `src/ui/PrintCheckActions.cpp` (its line and *Show*),
  `generators/_lib.py` (`PRINT_ITEMS`).
- Overlap: `src/core/Measure.cpp` (`ContactBetween`), the insertion check
  in `core/MeasureSections`, the motion study's clash reading.
- Generators: `generators/snap_coupon/`, `generators/snap_box/` (each with
  `build.py`, `README.md`, `test.json`), the hinge moved from
  `generators/hinge_box/build.py` into `generators/_lib.py`,
  `generators/README.md`'s index.
- Tests: `tests/test_snap_hook.cpp`, cases in `tests/test_fem.cpp`,
  `tests/test_print_check.cpp`, `tests/fem_smoke.py`,
  `tests/print_check_smoke.py`; `src/app/guitests/GuiTestsCommon.{h,cpp}`
  (`kToolCases` and its size) and a SnapHook case in
  `GuiTestsModeling.cpp`.
- Docs at landing: docs/simulation/README.md (strain, the linear limits
  above), docs/modeling/README.md (SnapHook), docs/tolerances/README.md
  (the flex item, the snap strains, the snap coupon),
  docs/requirements/README.md (`flexure`, the quantities),
  docs/inspect/README.md#designed-overlaps, docs/roadmap.md (the snap-fit
  line goes), docs/versioning/format.md.

## Stages

| stage | what | size |
|---|---|---|
| 0 | strain read-out, the strain quantities in `study_probe`, `yield_strain_pct` | S |
| 1 | the snap coupon, the snap strains on the profile (`vNEXT`), `--record` | M |
| 2 | the SnapHook feature, its defaults, refusals, evidence, GUI tool | L |
| 3 | `check_print`'s flex item and the `flexure` requirement | M |
| 4 | a snap as a designed overlap: contact, insertion, motion | M |
| 5 | the snap box generator, its controls, receipt, card and print job | M |
| — | the user prints the coupon and records its numbers, regenerates the box from them, prints it and fills in the card; the docs say what it found | print |

Stage 0 is independent and first. Stages 2 and 3 share the feature's
evidence; 4 needs 2; 5 needs all of them. No stage waits for a print: a
hook's defaults read the permissible strain from the profile when they are
computed, and until a coupon has been recorded there they use the
material's yield strain over the design factor and say `limit_from:
material`, unmeasured. So everything is built first and both prints come
at the end, the coupon before the box, on a profile made for the printer
they are printed on (its print coupon first: the gap and the slender ratio
are that machine's too). Until then every strain limit the round reports
is a datasheet's, and the docs say so.

## Verified by

- **Stage 0**: a cantilever's root strain is Mc/(EI) at its top fibre,
  and the strain from a known tensor matches the compliance by hand
  (`[stress]` in `tests/test_fem.cpp`); a `study_probe` requirement on
  `principal_strain_max` passes and fails at its bound (`fem_smoke.py`).
- **Stage 1**: the coupon passes every `check_print` item except the
  upright control's flex; `--record` writes the field with its source, a
  field without a source is refused, the profile round-trips, and the
  golden for `vNEXT` loads.
- **Stage 2**: `tests/test_snap_hook.cpp`: each default derives from its
  catch and its profile (a different profile or catch changes it), a
  default needing a process refuses without one, each refusal names what
  is accepted, the faces keep their names across an edit, the root strain
  of a straight hook matches 1.5 t y / L² times its concentration and a
  tapered one the integrated beam, the round trip and the golden.
  `defaults/snap_hook` in the GUI suite.
- **Stage 3**: the same hook built along the bed passes flex and stood up
  the print direction fails it; a `flexure` requirement on a cantilever
  study scales to its deflection (the probe's numbers: 1.00 % at 1 mm on
  that beam); a 180° PLA hinge web fails as elastic and says plastic.
- **Stage 4**: a lid closing over a latch is clean in an exact motion
  study and in `check_insertion`; a lug deeper than the undercut is a clash
  with `snap_refused`; a seated overlap is a clash.
- **Stage 5**: the generator test under `-C generators`; the receipt's
  numbers listed in the card. Then the full headless suite, the GUI suite
  and `render_pixel_smoke.py` if the handle drawer changed.
- **Printed**: the coupon (both P1S PLA profiles; PETG if there is
  filament), then the snap box from `snap_box_job.3mf`. The round
  reports, per orientation, the strain that survived the snaps against the
  datasheet's yield strain and the 4-8 % guide figure; the latch's
  closing force by feel against the predicted; the clip's grip; the
  hinge's fold count; and whether the upright control broke as the flex
  item said it would. A print that breaks where the app said it would not
  is the finding.
