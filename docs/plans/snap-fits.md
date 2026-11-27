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

### Built already

Strain out of a study and as a requirement, a material's yield strain
(docs/simulation/README.md#strain); the snap coupon and the profile's snap
strains (docs/tolerances/README.md#the-snap-coupon); the SnapHook feature
(docs/modeling/README.md#snap-hook). What follows is what is left.

### The SnapHook tool

The feature is built (docs/modeling/README.md#snap-hook); its tool is
not:

- a toolbar tool (`###tb_snap_hook`) seeded from a selected planar face
  (its centroid, and a first `toward` along the face, shown and turned in
  the viewport);
- `toward` turned by a handle. Every preview handle drags one scalar, so
  it is an arc that turns `toward` about the face's normal, not an arrow
  dragged to a direction;
- the report in the tool window: the root strain against the limit and
  where the limit is from, the flex plane, the forces;
- a `kToolCases` row so `defaults/snap_hook` holds it to the defaults
  rule: on a part with no print process it refuses visibly, naming
  `set_print_process`.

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

- Requirements: `src/core/Requirements.{h,cpp}` (the `flexure` measure),
  `src/remote/RemoteRequirements.cpp`.
- The feature's tool: `src/ui/CreateActions.{h,cpp}`,
  `src/ui/Commands.cpp`, `src/ui/Toolbar.cpp`, `src/core/io/Keymap.cpp`,
  `src/ui/Icons.cpp`, `src/ui/FeatureTreePanel.cpp`,
  `src/ui/FeatureEditor.{h,cpp}` (the face slot, the fields, the report),
  `src/ui/PreviewHandles.cpp` (the arc).
- Print check: `src/core/PrintCheck.{h,cpp}` (the `flex` item),
  `src/ui/PrintCheckActions.cpp` (its line and *Show*),
  `generators/_lib.py` (`PRINT_ITEMS`).
- Overlap: `src/core/Measure.cpp` (`ContactBetween`), the insertion check
  in `core/MeasureSections`, the motion study's clash reading.
- Generators: `generators/snap_box/` (`build.py`, `README.md`,
  `test.json`), the hinge moved from
  `generators/hinge_box/build.py` into `generators/_lib.py`,
  `generators/README.md`'s index.
- Tests: cases in `tests/test_print_check.cpp`,
  `tests/print_check_smoke.py`; `src/app/guitests/GuiTestsCommon.{h,cpp}`
  (`kToolCases` and its size), `GuiTestsShell.cpp` (the toolbar's list)
  and a SnapHook case in `GuiTestsModeling.cpp`.
- Docs at landing: docs/simulation/README.md (strain, the linear limits
  above), docs/modeling/README.md (SnapHook), docs/tolerances/README.md
  (the flex item, the snap strains, the snap coupon),
  docs/requirements/README.md (`flexure`, the quantities),
  docs/inspect/README.md#designed-overlaps, docs/roadmap.md (the snap-fit
  line goes), docs/versioning/format.md.

## Stages

| stage | what | size |
|---|---|---|
| 2 | the SnapHook feature's GUI tool | M |
| 3 | `check_print`'s flex item and the `flexure` requirement | M |
| 4 | a snap as a designed overlap: contact, insertion, motion | M |
| 5 | the snap box generator, its controls, receipt, card and print job | M |
| — | the user prints the coupon and records its numbers, regenerates the box from them, prints it and fills in the card; the docs say what it found | print |

Stage 4 needs the feature, which is built; 5 needs all of them. No stage waits for a print: a
hook's defaults read the permissible strain from the profile when they are
computed, and until a coupon has been recorded there they use the
material's yield strain over the design factor and say `limit_from:
material`, unmeasured. So everything is built first and both prints come
at the end, the coupon before the box, on a profile made for the printer
they are printed on (its print coupon first: the gap and the slender ratio
are that machine's too). Until then every strain limit the round reports
is a datasheet's, and the docs say so.

## Verified by

- **Stage 2**: `defaults/snap_hook` in the GUI suite (refuses visibly
  with no print process), and a case that sets one, clicks the tool on a
  face, turns `toward` by its handle, accepts, and reads the report.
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
