# Requirements

What a design is for, held by the project and checked against it. A
requirement says what to measure, by stable reference, what it must come
to, and why; checking it records evidence of what was measured. A person or
an agent who edits the model afterwards sees which requirements still hold,
which no longer do, and which say nothing about the model as it is now.

The code is `src/core/Requirements.{h,cpp}` (the model and its saved form)
and `src/remote/RemoteRequirements.cpp` (measuring, the RPCs, the check
job). The documents' input keys a requirement goes stale by (`PartKey`,
`AssemblyKey`, a motion study's, a job's, a variable's) are
`src/remote/InputKeys.{h,cpp}`, the same ones
[`input_hashes`](../scripting/rpc.md#input-hashes) answers.

## The model

A `req::Requirement` is a project-level object, like the project's
variables: it is not inside a part or an assembly, because one design's
requirements reach across them (a study on the yoke part, a clearance in
the assembly, a CAM job's verification).

| field | what |
|---|---|
| `id` | the project's, never reused (`requirements_next_id`) |
| `name` | what it is: "lens deflection at 3 g, level" |
| `rule` | optional clause it checks ("T 2.9.3"); requirements sharing a clause roll up together under `rules` |
| `source` | why it exists, in a sentence |
| `revision` | starts at 1, bumped by every edit |
| `measure` | `{kind, document, ...}`: what to read, by stable reference |
| `bound` | what the reading must come to: `at_most`, `at_least` or `within` for a number; `pass` for a verdict, which `add_requirement` takes when none is given |
| `evidence` | what the last check measured (below) |

References are stable ids, never names: a document's slot id, a study's,
an occurrence's, a mate's, a CAM setup's, a face's `{feature_id, element}`.
A renamed occurrence keeps its requirements; a deleted one leaves them
unresolved.

## Measures

Each kind is measured through the RPC that already computes it, called in
process by the check (`Call` in `RemoteRequirements.cpp`), so a requirement
and the call a person would make agree by construction.

| kind | document | through | reads | keys besides `document` |
|---|---|---|---|---|
| `study_probe` | part | `run_study`, `probe_study` | mm, deg, MPa, % (or as `unit` says) | `study`, `case?`, and one face (`face`, `at?`, `quantity?`: translation \| rotation \| displacement_at \| von_mises_max \| von_mises_mean \| principal_max \| across_layers_max \| principal_strain_max, `layer_normal?`) or a formula (`readings`, `expression`, `unit?`) |
| `flexure` | part | `run_study`, `probe_study` | pass (the root strain, %, as its value) | `study`, `face`, `root` (a list of faces), `deflection_mm` \| `fold_deg`, `direction?`, `permissible_strain_pct?`, `flex_plane?`: in_layer \| across_layers, `design_factor?`, `case?` |
| `study_result` | part | `run_study`, `study_results` | mm, MPa, a factor, a strain, °C, K or N·m/deg | `study`, `quantity`: max_displacement \| max_von_mises \| factor_of_safety \| buckling_factor \| max_plastic_strain \| max_temperature \| temperature_margin, and on a beam study member_stress \| member_fos \| member_stress_ratio \| member_buckling_ratio \| member_axial_max \| member_axial_min (N, signed) \| member_strain_energy (mJ) (each with `member`) \| stress_ratio \| buckling_ratio (the worst member's) \| torsional_stiffness (`rotation`) \| displacement_at (`at`) ([beam studies](../simulation/README.md#beam-studies)), `case?` |
| `clearance` | assembly | the gap `interference` measures | mm | `a`, `b` ([occurrences](#pairs-of-occurrences)), `mode?`: mesh \| exact, `motion_study?` or `studies?` ([over several](#over-several-studies)) |
| `contact` | assembly | `interference` | verdict | `a`, `b`, `a_body?`, `b_body?` ([one body of a part](../inspect/README.md#one-body-of-a-part)), `expect`: clear \| touching \| not_clashing |
| `seal` | assembly | `check_seal` | mm, the widest closed ring's narrowest trace (0 when none closes) | `a`, `b` ([occurrences](#pairs-of-occurrences)), `motion_study?` or `studies?` (the worst of the samples) |
| `insertion` | assembly | `check_insertion` | verdict: `a` reaches its seat with no more travel under interference than its own press ([insertion](../inspect/README.md#insertion)) | `a` (the occurrence slid on), `b` (the one it goes on), `entry`: positive \| negative \| either, `mate?` (a mate id; else the one mate joining them) or `axis?` {`origin_mm`, `direction`} (the path for a pair no mate joins; not both), `allowance_mm?`, `samples?`, `rotations?`, `lead_in_mm?` |
| `assembly_sequence` | assembly | `check_assembly_sequence` | verdict: every step of the assembly's sequence goes home against everything placed before it, and none is missed ([sequences](../assemblies/README.md#assembly-sequences)) | |
| `mass`, `volume` | part or assembly | `mass_properties` | g, mm3 | on an assembly, `mass` takes `group?` or `occurrences?` / `excluding?` ([mass budgets](#mass-budgets)) |
| `centre_of_mass` | part or assembly | `mass_properties` | mm, the centre's coordinate | `axis`: x \| y \| z, and on an assembly `group?` or `occurrences?` / `excluding?` ([mass budgets](#mass-budgets)) |
| `moment_of_inertia` | part or assembly | `mass_properties` | kg m2, about the share's own centre | `axis`: xx \| yy \| zz, and on an assembly `group?` or `occurrences?` / `excluding?` ([mass budgets](#mass-budgets)) |
| `body_count` | part | the part's bodies | a count (`bodies`), reference bodies not counted | |
| `bbox` | part | the digest's measured box (`BodyBounds`, tight) | mm, its size along `axis` over every body that is not a reference | `axis`: x \| y \| z |
| `fit_class` | assembly | `check_fits` | verdict | `mate`, `class`: clearance \| transition \| interference |
| `check_fits` | assembly | `check_fits` | verdict | `allow_unverified?` |
| `check_seat` | assembly | `check_seat` | verdict | `occurrences` (the bearings), `allow_unverified?` |
| `bearing_bore` | assembly | `check_seat` (its `d`) | mm, the smallest bore of the bearings | `occurrences` (the bearings) |
| `section_area` | part | `section` (`area_mm2`, or `enclosed_area_mm2`) | mm², the material a plane cuts or the area it encloses | `of`: material \| enclosed, `base_plane` (xy \| xz \| yz) with `offset` (mm) or `origin` and `normal`, `bodies?` (body names or feature ids) |
| `check_fasteners` | assembly | `check_fasteners` | verdict | `allow?` [{`part?`, `why?`, `max?`}], `allow_skipped?` |
| `sourced` | assembly | `check_sources` | verdict: every BOM row bought or made with what makes it ([part sources](../assemblies/README.md#part-sources)) | |
| `attached` | assembly | `check_attachment` | verdict ([attached](#attached)) | `ground?`, `occurrences?` (occurrence ids or paths of names) |
| `fasteners` | assembly | `check_fasteners {loads}` (`run_study` first, from a study) | verdict ([fasteners](#fasteners)) | `loads` ([stated, or {`study`, `case?`}](../parts/README.md#loads-and-the-rows)), `slip_friction?`, `allow_unchecked?` |
| `check_literals` | part, parts, or none | `check_literals` | verdict | `documents?` (several parts); neither: every part |
| `motion_clean` | assembly | `run_motion_study` | verdict | `study`, `whole_range?` ([a mate's whole range](#a-mates-whole-range)) |
| `follower` | assembly | `run_motion_study`, `check_followers` | rpm, deg, mm (the quantity's) | `relation` (a contact relation), `study`, `quantity`: liftoff_rpm \| drop_rpm \| pressure_angle_deg \| deviation_mm \| deviation_deg \| gap_mm \| gap_deg, `speed_rpm?`, `max_pressure_angle_deg?` ([follower](#follower)) |
| `mate_reaction` | assembly | `mate_reactions {case}` (`run_motion_study` first for a case at a sample) | N or N·mm, the largest over the cases | `case` \| `cases` (reaction case ids), `mate`, `quantity`: force \| shear \| axial \| moment \| bending \| torque \| hold ([mate reactions](#mate-reactions)) |
| `motion_value` | assembly | `run_motion_study`, `motion_value` | deg, mm, their ratio for a slope, or as `unit` says | `study`, `reading` (or `readings`, `expression`, `unit?`), `against?`, `take`: at \| slope \| min \| max \| span, `at?` ([motion values](#motion-values)) |
| `min_radius` | part | `min_radius` (`partmeasure::MinRadius`) | mm, the sharpest convex turn of the surface, 0 at a sharp edge | `bodies?`, `facing?` [x, y, z] or `away_from?` {origin_mm, direction?}, with `within_deg?` ([edge radius](#edge-radius)) |
| `stack_up` | part | `stack_up` | mm, one method's `min` or `max`; or ppm, Monte Carlo's samples outside `limits_mm` | `terms` (as `stack_up` takes them), `method`: worst_case \| rss \| monte_carlo, `quantity`: min \| max \| outside_ppm, `trials?`, `seed?`, `limits_mm?` ([tolerance stacks](#tolerance-stacks)) |
| `contained_in` | assembly | `check_containment` | mm, how far `a` reaches outside `b`, 0 inside | `a`, `b` ([occurrences](#pairs-of-occurrences)), `motion_study?` or `studies?` (the worst sample) ([inside a volume](#inside-a-volume)) |
| `motion_clearance` | assembly | `motion_clearance` | mm, the nearest any pair comes over the motion (`within_mm` when none comes within it) | `study` \| `studies`, `within_mm`, `of?`, `against?`, `except?`, `mode?`, `limit?` ([nearest approach](#nearest-approach-over-a-motion)) |
| `line_of_sight` | assembly | `line_of_sight` | failing lines/groups count (default `at_most` 0; `detail` carries the RPC answer) | `from`, `to`, `expect`, `by`?, `ignore`?, `spacing_mm`?, `motion_study`? |
| `route` | assembly | `route_report` | verdict | `route` (its id), `study?` (over a motion study), `checks?` [names], `clearance_to?` [occurrence paths] ([route](#route)) |
| `cam_verify` | job | `cam_verify` | verdict | `setup`, `resolution?`, `allow_uncut?` [what prefixes] |
| `expression` | none, or a part | the evaluator (`req::EvaluateIn`) | as `unit` says (default mm) | `expression`, `unit?`, `document?` (a part), `configuration?` (that part's; 0 = base) ([expression](#expression)) |

A part's `mass`, `volume`, `section_area`, `body_count`, `bbox` and
`min_radius` go through the functions `mass_properties`, `section`,
`min_radius` and the digest answer with, on a `const Document&`
(`partmeasure::MassOf`, `partmeasure::SectionAreaMeasure`,
`partmeasure::BodyCount`, `partmeasure::BoxSize`, `partmeasure::MinRadius`
in `src/core/PartMeasures.{h,cpp}`), which a [design
sweep](#design-sweep)'s point reads too, so they agree by construction. "Fits
a 256 mm bed" is a `bbox` requirement per axis, `at_most` 256. A
`section_area` whose plane cuts a body of open surfaces is refused naming it
([a section of open surfaces](../inspect/README.md#a-section-of-open-surfaces)).
A batch's
[`expect`](../scripting/rpc.md#expect) is judged by the same kinds, as
transient requirements nothing stores.

What a verdict needs to pass:

- `contact`: the pair's state is the one expected; `not_clashing` is
  touching or clear, and a press fit the size bands allow is touching
  ([press fits](../tolerances/README.md#press-fits)).
- `fit_class`: the mate's fit is of the class and does not fail or stay
  unverified.
- `check_fits`: no fit fails, none is unverified (unless allowed), and at
  least one fit was judged: "every fit holds" over none says nothing.
- `check_seat`: every listed bearing has both rings on a seat and every
  check passes (an unverified one only when allowed).
- `check_fasteners`: at least one screw examined, none skipped (unless
  allowed), and every finding matches an `allow` entry: its part starts
  with `part` and its reason contains `why`, and the entry has matched
  fewer than its `max` findings before it (an expected finding allowed
  once is not two of them).
- `sourced`: `check_sources` is ok: every row bought (a part number or a
  standard designation, a catalogue mass within 2 % when given) or made
  with its output found. A failure's `detail.failing` names each row and
  why; `detail.by_source` counts bought, made and unsourced.
- `check_literals`: no literal and no world placement in the part, the
  parts, or every part (a standard part's length can equal a variable by
  coincidence, which is why `documents` exists).
- `motion_clean`: the result is clean: every sample solved, no clash, no
  standing clash, no branch jump, no follower stopped at its limit. A
  failure's `detail.findings` names each clashing pair (how many samples,
  the first driver value), the unsolved samples, the branch jumps and the
  limit that stopped the run. With `whole_range` the study must also drive
  over its driver's whole limit (below).
- `cam_verify`: ok and complete, it cuts something, no operation failed,
  every thread judged in its band, every toleranced wall in its band, and
  every hole or thread the job leaves uncut matches an `allow_uncut` prefix.

### Flexure

A member that is MEANT to bend (a clip, a living hinge, a latch that is not
a [SnapHook](../modeling/README.md#snap-hook)) is held by `flexure`: a
static study of it, loaded where it is bent, read at the deflection it is
designed for.

- **Scaled, not re-solved.** The study is linear, so its answer at any
  deflection is its answer at the study's load times a factor: `face` is
  where the member is bent, `deflection_mm` how far that face moves (along
  `direction`, or the size of its motion without one), or `fold_deg` how far
  it turns. The detail gives `load_scale`, what the study's loads are times
  to get there. A study whose load does not move the face is refused.
- **The root strain** is the largest tensile principal strain on any face
  of `root`, scaled ([strain](../simulation/README.md#strain)): the
  requirement's value, in percent.
- **The limit**, `permissible_strain_pct` if given; else the part's print
  profile's snap strain for `flex_plane`
  ([the snap coupon](../tolerances/README.md#the-snap-coupon)), as it is;
  else the print material's yield strain at half, said to be unmeasured.
  `design_factor` divides whichever it is. With no limit to be had it is
  refused, naming `set_print_process`.
- **Plastic is never a pass.** A root past the material's yield strain
  fails whatever limit was given, and the detail's `plastic` says why:
  every bend yields it, so its life is a count of bends, which a coupon
  measures and a linear study cannot predict. A PLA living hinge folded
  flat is this case.
- **The layers.** The root faces are also read for the tension across the
  part's print direction (`across_layers_mpa`), against the material's
  interlayer strength over the same factor, and a root over it fails. This
  is the study's own stress, so it sees what `check_print`'s
  [flex](../tolerances/README.md#flex) item, which takes the bending stress
  as uniaxial, does not: a beam wide for its thickness is held flat at its
  root, which puts Poisson's ratio times its bending stress across its
  WIDTH. On a hook printed on its side that is across its layers: the
  hook of `tests/snap_hook_smoke.py`, 6 mm wide and 1.35 thick, reads
  about a third of its root's bending stress there. No print has yet said
  which of the two is right about a hook's life.

Tests: `tests/snap_hook_smoke.py` (the study scaled to the hook's undercut
against the feature's own strain, each source of the limit, twice the
deflection, past yield, a fold, every refusal), golden
`v248-flexure-requirement`.

### A mate's whole range

A mate's limit states intent: "the anchor swings ±4°", "the lid opens to
180°" ([mate limits](../assemblies/README.md#mate-limits)). `motion_clean`
with `whole_range: true` proves the case allows it: it passes when its
study's run is clean AND the study drives its driver over the driver
mate's whole range on the driven value (`from`..`to` reaching both ends,
either way round). A driver with no range there, or a study that stops
short of one end, fails and its findings say which; so does a range
widened after the study was written, which is the point. A study cannot
drive past its driver's limit at all (it is refused before it runs), so
"whole" is exactly the two ends.

### Follower

A `follower` requirement is one number of `check_followers` over the
study's run ([the follower check](../assemblies/relations.md#the-follower-check)):
`liftoff_rpm`, the study driver's speed above which gravity can no longer
hold the follower on its cam (a follower that never leaves reads the
largest number there is; one that gravity pushes off somewhere reads 0);
`drop_rpm`, the slowest of its cam's drops' landing speeds (refused for a
cam with no drop); `pressure_angle_deg`, the worst over the samples;
`deviation_mm` or `deviation_deg`, the realised motion against the one its
CamProfile was cut for (refused for a cam that is not a CamProfile's); and
`gap_mm` or `gap_deg`, the worst a sample stands off the cam or into it.
A quantity in the other unit than the follower moves in is refused, and so
is a study whose driver slides. The
study is run, or its result reused, first; the key is the study's. A design
sweep refuses it, as it refuses the other study kinds.

**A clearance over a motion study** (`motion_study`) is the smallest gap
between the pair over that study's samples: each side's bodies moved from
where they stand now to where the study put them. The study is run, or its
result reused, first; a sample that did not solve makes the measure
unresolved, since the gap there is unknown. Each BODY moves as its leaf
does (`motion::MovesOver`): a side inside a rigid sub-assembly moves with
its top-level placement, one inside a flexible placement as the run posed
that inner part, and a side that is a whole flexible placement as its
parts do, each its own way. The detail names the sample
(`smallest_at_driver_*`, `smallest_at_sample`).

### Over several studies

Where a requirement takes `motion_study` (`clearance`, `seal`,
`contained_in`), or `study` (`motion_clearance`, `route`), it also takes
`studies: [ids]` -- one or the other, both is refused -- and reads the
worst over every solved sample of all of them:
a wheel's clearance with the rack held at full lock either way and at
centre, three studies of one heave ([holding a second
mate](../assemblies/README.md#holding-a-second-mate)). The detail adds the
study and sample it was worst at (`smallest_at_study`,
`smallest_at_sample`, or `worst_at_*` for a seal and a containment). The
key is every study's. A design sweep does not sweep a clearance over
several studies.

### Nearest approach over a motion

A `motion_clearance` requirement is the measure the `motion_clearance` RPC
answers ([nearest approach over a
motion](../assemblies/README.md#nearest-approach-over-a-motion)), held:
its value is the nearest any pair of `of` x `against` comes over the
studies' samples, mm (`within_mm` when nothing comes that near), its detail
the nearest pairs with where each is nearest. A pair that overlaps is a
clash: no value, and the requirement fails. Its key is the studies' plus
the parts its chains name; a design sweep does not sweep it.

**An exact clearance on two bodies that overlap has no value.** The exact
check measures the overlap's volume, not how deep it goes, so the reading
carries no number (it was -1.0 for every clash, which read as a depth) and
its detail says `clash: true`, `overlap_volume_mm3` and a `reason`; over a
study, `smallest_at_driver_*` names the first clashing sample the walk
reached, not necessarily the deepest. Every negative gap answers some
bounds alike, and those are judged: `at_least` 0 or more (and a `within`
whose min is 0 or more) fails, `at_most` 0 or more holds. A bound that
lets some overlap through (`at_least -0.5`) turns on the depth, and is
unresolved, saying so. Mesh mode is unchanged: its value is the
tessellations' distance less both deflections, a floor, which on an
overlap is about minus those deflections.

**A seal** (`seal`) is a contact that closes all the way round
([seals](../inspect/README.md#seals)): bounded `at_least` the width the
seal needs, it fails on a contact that is open anywhere (a notch reads 0,
and `detail.open` says where) or narrower than that, and its detail is
`check_seal`'s answer. Nothing touching reads 0, with `detail.why`. Over a
motion study it is the worst sample's, like a clearance. The
[jar](../../generators/jar/README.md) states two.

**A bearing against its shaft** (`bearing_bore`): a bearing is a catalogue
row, chosen once, and does not follow a variable; the shaft it carries is
sized from the load. Bounded `at_least` the shaft's own minimum (an
expression: `"shaft_d_min"`), the requirement says the bearings still take
the shaft the design asks for, and a heavier load that regenerates the
minimum past the bore fails it, the bore and the minimum side by side. Each
bearing is read through `check_seat` as the row it places now, so a bearing
swapped for another row is measured as that one; an occurrence that is not
a placed bearing leaves the measure unresolved. The pan/tilt head states one
per shaft ([generators/pantilt](../../generators/pantilt/README.md#requirements)).

**The area inside the walls** (`section_area`, `of: enclosed`): a listing
quotes a building's floor as the area inside its outer walls, and a plan
traced 7 % short reads that floor 14 % small with nothing else saying so. The walls are
separate bodies, so the measure joins their cut faces and reports what they
ring ([enclosed area](../inspect/README.md#enclosed-area)); `bodies` names
the walls, which keeps the slab under them out of the room. The plane is
stated, never "the middle of what is shown", which moves with the model: a
`base_plane` needs its `offset`. A wall renamed or deleted makes the
requirement unresolved rather than a smaller room, and a plane through a
door or window encloses 0 with a note in `detail` saying the ring is open
there.

**The stress on a face** (`study_probe`, `quantity: von_mises_max` or
`von_mises_mean`, MPa): the von Mises stress `probe_study` reads ON the face,
its largest nodal value or its area-weighted mean
([probing a face](../simulation/README.md#probing-a-face)). A study's global
peak often sits in a sharp corner whose value grows with the mesh; a tooth
root or a fillet is the stress a design is held to. A pinned probe's menu,
in the result's settings, makes one ("Add requirement"), bounded at most the
material's yield.

**What a printed or a flexing face is held to** (`study_probe`): `quantity:
principal_max` is the face's largest tensile principal stress and
`across_layers_max` the tension pulling its printed layers apart, both MPa;
the second takes `layer_normal`, the build direction [x, y, z], and is
refused without it, as `layer_normal` is with any other quantity
([printed layers](../simulation/README.md#printed-layers)).
`principal_strain_max` is the face's largest tensile principal strain in
percent, what a snap hook's or a flexure's root is judged on against the
material's `yield_strain_pct`; it is refused, with the reason, on a result
that gives no strain ([strain](../simulation/README.md#strain)). None of
the three is swept by a design sweep.

**A formula over several faces** (`study_probe` with `readings`): each
reading is a `probe_study` of one face, `{face, at?}`, and the expression
sees `<name>_tx/_ty/_tz` (its translation, mm), `_rx/_ry/_rz` (its rotation,
radians), `_dx/_dy/_dz` (its motion carried to `at`), `_cx/_cy/_cz` (its
centroid) and `_vmmax/_vmmean` (the stress on it, MPa), beside the
project's variables. It is how a requirement reads
what a body held by several faces did: the pan/tilt head's lens, carried by
two bearing bores, a shoulder and a worm on a ledge
([generators/pantilt](../../generators/pantilt/README.md#requirements)).
An `at` component may be an expression too.

### Motion values

What a suspension is designed to — camber and its gain, toe and bump
steer, a damper's motion ratio — is a number read off a motion study, not
a number in a variable a script wrote after reading the study once. A
`motion_value` requirement is that reading, taken by the app at every
sample of the study's run each time it is checked, so a pickup moved in
the app moves it (`src/core/MotionValue.{h,cpp}`, the `motion_value` RPC
in `src/remote/RemoteMotion.cpp`).

It is one concept: a **reading** at every sample, as a function of the
driver or of a second reading (`against`), and one number **taken** from
that curve.

| quantity | keys | reads |
|---|---|---|
| `angle` | `a`, `b` (directions), `about?` [x, y, z] | deg: the angle between; with `about`, the signed angle from b to a seen along it (right-handed), followed through 180 so the curve stays one curve |
| `distance` | `a`, `b` (points), `along?` [x, y, z] | mm: between them; with `along`, the signed component of a - b |
| `position` | `a` (a point), `along` [x, y, z] | mm: its coordinate along `along` (a wheel centre's height: wheel travel) |
| `mate` | `mate` | a revolute's deg or a slider's mm at the sample |
| `extent` | `of` (an occurrence id or id chain `"2/17"`, or a list of them), `along` [x, y, z] | mm: the farthest the bodies under them reach along `along` at the sample -- a B-Rep's tight box, a mesh body's farthest vertex; `take: max` is a part's swept reach with no body made ([swept volumes](../assemblies/README.md#swept-volumes)) |

A point is `{occurrence, point_mm}` in the part's own coordinates (as a
study's `trace` takes it), `{occurrence, anchor}`, a mate anchor — `{frame:
id}`, `{origin: true}`, `{face: {feature_id, element}, snap_edge?,
snap_edge2?}` — whose origin it is, or a construction evaluated at every
sample from other points and directions. A direction is `[x, y, z]` in the
assembly's frame (fixed), `{occurrence, direction}` in the part's
coordinates, `{occurrence, anchor}`, its Z, or a construction. An anchor
resolves through `ConnectorLocalFrame`, as a mate's does, so a face or a
Frame moved in its part moves the reading; a literal `point_mm` stays where it
was written in the part.

| construction | keys | is |
|---|---|---|
| a line | `{through: [point, point]}` or `{point, direction}` | an operand of `intersect` |
| `intersect` | `{intersect: [line, line], plane: {normal, through?}}` (or `{intersect: {a, b, plane}}`) | the point where the lines, projected into the plane, cross; unresolved when parallel within `1e-9` |
| `velocity` | `{velocity: {of: point, relative_to?: occurrence}}` | a direction: the point's move per unit of driver, from the parabola through the three samples round it (what `take: slope` fits) |
| `square_to` | `{square_to: {direction, in: {normal}}}` | the direction turned a quarter in the plane: the line from a point toward its instant centre |
| `instant_centre` | `{instant_centre: {of: occurrence, relative_to?, plane}}` | the point of the body's plane motion that does not move, from its pose's rate at the sample; unresolved where it only translates, saying so |
| `lowest_on` | `{lowest_on: {circle: {centre, axis, radius_mm}, along}}` | the circle's point farthest along a direction: a tyre's contact patch from its hub |
| `mirror` | `{mirror: {point, plane}}` or `{mirror: {direction, plane}}` | its mirror image across the plane (`{normal, through?}`) |

**A formula over named readings** (`readings` + `expression` + optional
`unit`, default `unitless`): `readings` maps parameter names to readings, and
`expression` is evaluated per sample alongside the project's variables (trig
in degrees) before `take` and `against` are applied — e.g. anti-dive percent
over a side-view angle reading and wheelbase / CG height variables. When a
reading constructs points, the `motion_value` RPC also answers `points_mm`
beside `samples` (one `[x, y, z]` world coordinate per sample) so its path
can be drawn.

`take` is what is held: `at` (the reading where `against` is `at`, linear
between the samples either side), `slope` (d reading / d against at `at`,
from the parabola through the three samples round it: a camber gain in
deg/mm, a motion ratio in mm/mm), `min`, `max`, or `span` (max - min:
bump steer over the travel). `at` is in the against reading's unit (the
driver's, deg or mm, when there is none), required by `at` and `slope` and
refused by the rest. A value outside the sampled range is unresolved, never
extrapolated, and so is one an `against` that turns back over the samples
passes twice (read it over a study that moves it one way).

The sampling is a clearance over a motion study's (above): the study is run,
or its result reused, first; a sample that did not solve makes the reading
unresolved; a part inside a flexible placement is followed by its path. The input hash is the
study's (which covers every part it places) plus any project variables read
by `expression` or `bound`, so a pickup or variable moved anywhere makes the
requirement stale.

Camber gain at ride height, on a left wheel whose hub bore is the spin
axis (`face` its cylinder), against the wheel centre's height:

```
{kind: motion_value, document: car, study: heave,
 reading: {quantity: angle, a: {occurrence: upright_L, anchor: {face: bore}},
           b: [0, 1, 0], about: [1, 0, 0]},
 against: {quantity: position, a: {occurrence: upright_L, anchor: {face: bore}},
           along: [0, 0, 1]},
 take: slope, at: 230}            bound within -0.03..-0.01 (deg/mm)
```

A motion ratio is the slope of the damper's length (`distance` between its
two eyes) against the same height; bump steer the `span` of toe (`angle`
about Z) over a heave study; a roll centre is `intersect` of the two
contact-patch lines (`lowest_on` + `square_to` of `velocity`, or `mirror` on
a half model) in the front plane. A point or direction on a moving part
inside a flexible placement is named by `path: [placement, occurrence]`
in place of `occurrence`, as a study's `trace` takes it; a path into a
placement that is not flexible, or to an inner part that does not move,
is refused, naming what can be named. A sweep does not measure it.

### Mate reactions

What a bolt or a tab carries is a `mate_reaction` requirement on the
assembly: one mate's load in the assembly's
[reaction cases](../assemblies/README.md#reaction-cases), the largest over
`cases` (or the one `case`), read from `mate_reactions {case}`'s row for the
mate. `quantity` picks the number: `force` (|force_n|, N), `shear`
(`shear_n`, across a's connector Z), `axial` (|`axial_n`|), `moment`
(|moment_n_mm|, N·mm), `bending` (`bending_n_mm`), `torque`
(|`torque_n_mm`|), or `hold`, the magnitude of the force holding a held
mate's free DOFs (N; a mate not held is refused). A bolt's allowable is
the bound's expression. Its detail (`ReqMateReaction`) lists each case's
value and `worst_case`; a share the statics cannot split is still evidence,
`indeterminate` with the finding that it is the least-norm split, which
the parts' stiffness may not follow. A case standing at a motion sample
runs its study first, as a motion value does.

The input hash is the mate's solved wrench in each case (its force,
moment, held components and axis), so the evidence goes stale exactly when
what the mate carries moves -- a moved pickup, a heavier part, a changed
case -- and a renamed mate or an edit elsewhere leaves it current. A case
or mate that is gone leaves it unresolved. A
[worst case](../assemblies/README.md#worst-cases) is read as any other: it
chooses its instant each time it is solved, so when an edit moves the
peak the wrench read moves and the evidence goes stale, where a case at a
fixed sample would stay current about an instant that is no longer the
worst. `quantity` is read by `reactions::ParseQuantity`, which worst cases
use too. Tests:
`tests/reaction_loads_smoke.py` (the worst of two cases, its unit, stale
when a case moves and not when the mate is renamed, the refusals; a
slider-crank's pin on its worst case, stale when a longer crank moves the
instant).

### Edge radius

A rule such as "forward-facing edges rounded to at least 3 mm" is a
`min_radius` requirement on a part: the sharpest convex turn of its
bodies' surface, mm ([edge radius](../inspect/README.md#edge-radius)). A
sharp edge reads 0; a hole or an inside fillet turns the other way and is
not counted. `facing` and `within_deg` (both or neither) keep only the
surface whose outward normal is within `within_deg` of `facing`, so
`{facing: [1, 0, 0], within_deg: 60}` bounded `at_least 3` holds the front
of a nose cone and leaves its back alone. `away_from` {`origin_mm`,
`direction`?} instead of `facing` asks for a way that follows the surface:
away from a point, or square to the axis through it, so one requirement
holds the outside of a body panel wrapping a cockpit (`{origin_mm: [0, 0,
300], direction: [1, 0, 0]}`, the car's centreline) where `facing` needed
one per panel ([edge radius](../inspect/README.md#edge-radius); format
v251). Nothing convex facing that way
reads the largest number there is (no edge there is too sharp), with
`detail.none`. `bodies` names some bodies, as `section_area`'s does. A
sweep measures it at every point.

### Tolerance stacks

"The gap stays open" over a stated chain of the part's tolerances is a
`stack_up` requirement: `{terms, method, quantity}` reads one number of
the `stack_up` answer ([statistical stack-ups](../tolerances/README.md#statistical-stack-ups)),
`min` or `max` of `worst_case` or `rss`, or of `monte_carlo`, where they
are its 0.135th and 99.865th percentiles (`p0_135`, `p99_865`: the ±3σ
equivalents, as RSS's are); or Monte Carlo's `outside_ppm`, which needs
`limits_mm` and Monte Carlo and is refused otherwise. `at_least {value: 0}` on a gap's `min` is the usual
bound. Its input hash is the part's (which hashes every tolerance, so a band
edited makes it stale) and the measure itself (the terms, the method, the
trials and the seed). The detail is the `stack_up` answer less its terms. A design
sweep lists it in `not_swept`.

### Attached

Every part held to the ground by something physical
([joints and attachment](../assemblies/README.md#joints-and-attachment)):
an `attached` requirement passes when `check_attachment` finds no part
(or none of the listed `occurrences`) without a path to `ground`, and its
`detail.findings` names each floating piece in a line. Without `ground`
the ground is the parts fixed at every level, and the row is
`unresolved` when those are not one held piece: say which is the frame.
Its graph runs on the measure's worker over copies taken when it starts,
as `check_attachment`'s job does, sharing that check's cache.

### Fasteners

Every loaded bolt holds
([what a bolt carries](../parts/README.md#what-a-bolt-carries)): a
`fasteners` requirement passes when `check_fasteners {loads}` loads at
least one bolt and no row fails, and none is `unchecked` unless
`allow_unchecked` says that is accepted -- a screw with no property class
is not a pass. Its `detail` counts the rows and lists each failing and
unchecked one with its screw, check, value, limit and reason. Loads read
off a study solve the study first, as `study_result` does, and the row
is stale when the study's inputs change (its `SimStudyInputKey`) as well
as when the assembly, a placed part or a screw's tightening does.

### Pairs of occurrences

`clearance`, `contact`, `seal`, `insertion` and `contained_in` measure
between two occurrences, `a` and `b`: a top-level occurrence's id, or an
id chain down into a sub-assembly, `"2/17"` (the top-level 2, then 17
inside the sub-assembly it places), as `interference` and the `check_*`
calls name one. Ids only, never names: a name repoints silently on a
rename, so a name or a name path is refused when the requirement is
written (`req::OccurrenceChain`). A side is the visible matter at or under
the occurrence it names, at the solved placements
(`ui::OccurrenceChainBodies`); `a` and `b` the same, or one inside the
other, are refused. A side that places no matter is its reference
envelopes -- hulls and mesh bodies such as a [swept
volume](../assemblies/README.md#reading-an-envelope) -- so an envelope part
is measured when named, and never by a default. The answer is kept under each side's chain, its
top-level placement and everything that placement holds, so a leaf moved
inside its sub-assembly makes it stale; a step of the chain gone leaves it
unresolved, naming the step. An `insertion` with no `mate` takes the one
mate whose connectors lie inside each side.

### Inside a volume

An ALLOWED volume — the box a rule lets an aero package occupy — is a
`contained_in` requirement: `a` (the package) inside `b` (the volume, a
modelled part), [occurrences](#pairs-of-occurrences) of an assembly. It reads how far a's
material reaches outside b, mm ([containment](../inspect/README.md#containment)),
0 inside, and is bounded `at_most` 0 (or a tolerance); its detail says
`outside_volume_mm3` and where the worst point is. The volume must be a
solid and visible (a hidden occurrence places no matter). An envelope is
the usual exception: a `ConvexHull` in a [reference
part](../modeling/derived.md#reference-parts) (a rollover envelope over a
Derived copy of the frame) places no matter -- it weighs and clashes
nothing -- so when `b` places none, its reference hulls are the volume,
and nothing else of that part is (`ui::OccurrenceChainVolume`;
`check_containment` reads `b` the same way). A [swept
volume](../assemblies/README.md#reading-an-envelope) is such an envelope:
a mesh body, read by its triangles (`detail.mode: mesh`), so "the arm
stays in its reach" is this requirement bounded by the sweep's
`deviation_mm`. Over a `motion_study` (or
`studies`) it is the worst reach outside over the samples, `a` moving as
its leaves do; the detail says where (`worst_at_*`, `samples`).

### Route

A `route` requirement is a route's checks as `route_report` answers them
([checks](../assemblies/routing.md#checks)): where its parts stand, or with
`study` over that motion study's run
([over a motion](../assemblies/routing.md#over-a-motion), the study run
first when its result is not current), or with `studies` over several,
each check its worst over all of them, naming the study
([over several studies](#over-several-studies)). It passes when every
check -- or
every one `checks` lists -- passes or is unchecked and the route builds; a
listed check the route does not make (`clearance` or `route_clearance` on
a route with no `clearance_mm`, `clip_spacing` with no
`max_unsupported_mm`) fails, naming what it needs, since a check nothing
made is not a pass. `route_clearance` is its gap to the nearest other
route ([routes keep clear of each other](../assemblies/routing.md#routes-keep-clear-of-each-other)). Its detail holds
the checks and each failing one's note. `clearance_to` narrows the bodies
a clearance is measured against, as route_report's does. A study (or
several) makes it a motion measure: a sweep does not take it. It is read on
the main thread and solved and measured on a worker, beside the others.

### Mass budgets

A budget is a list of requirements, one per group with its target, checked
with everything else and stale when a part changes. `mass`,
`centre_of_mass` and `moment_of_inertia` read the total of a part or an
assembly, or on an assembly one share of it, through `mass_properties`
([mass groups](../assemblies/README.md#mass-groups)):

- `group`: a mass group's id (`get_mass_groups`); a group that is gone
  leaves the requirement unresolved, naming it;
- or `occurrences` and/or `excluding`: lists of occurrence ids or id chains,
  checked when the requirement is written (`req::OccurrenceChain`) and
  when it is checked: the leaves under any of `occurrences` and none of
  `excluding`, with the mass items riding on them.

A group and a selection together are refused, and so is either on a part.
`centre_of_mass` reads the centre's coordinate along `axis` (x, y, z) in
mm; `moment_of_inertia` the moment about the share's own centre of mass
along `axis` (xx, yy, zz) in **kg m2**, its row's unit, since g mm2 is
unreadable at a car's size. Both are refused where the mass is unknown: a
volume centroid is not a centre of mass. The key on an assembly is its
content's (as `mass`'s) with every mass item and group of it and of each
sub-assembly it places, so an item moved or a group edited makes it stale.
A design sweep reads all three on a rebuilt part
(`partmeasure::MassOf`), not on an assembly.

## Reported

A value or verdict computed outside the app (a datasheet margin, hand
formula, or generator check) can live in the project as a `reported`
requirement:

```json
{"kind": "reported",
 "by": "fs_ev/fs_tilt",
 "inputs": {"documents": [1],
            "studies": [{"document": 1, "study": 2}],
            "motion_studies": [{"document": 3, "study": 1}],
            "variables": ["load_n"]},
 "unit": "deg"}
```

- **`by`** is required and non-empty (who computes it; shown, never executed).
- **`inputs`** is required and names at least one document, study, motion
  study or variable: a row that names nothing it read would never go stale,
  so its pass would outlive every edit. It uses the same vocabulary and keys
  (`src/remote/InputKeys.{h,cpp}`) as `input_hashes`
  ([input hashes](../scripting/rpc.md#input-hashes)).
  Unresolvable document, study, motion study, or variable references are
  refused on statement and leave the requirement `unresolved` later.
  Renaming a declared project variable rewrites `inputs.variables`; deleting
  it is refused while the requirement names it.
- **`unit`** is required and non-empty on numeric bounds (`at_most`,
  `at_least`, `within`), and refused on `pass` verdicts.

**Reporting.** `report_evidence {rows: [{id, input_hash, value? | pass?,
values?, detail?, version?, error?}]}` records evidence all-or-nothing:

- `input_hash` is compared with `current_input_hash` from
  `list_requirements`; a mismatch is refused with `stale_revision`.
- Numeric requirements require `value` (judged by the app against the bound,
  which may be an expression); verdict requirements require `pass`.
- `values` (`{name: number | string}`) record script-held numbers such as
  datasheet ratings under `detail.values` and appear in failing lines the
  way `expression` inputs do. They are not inputs: the app cannot watch
  them, so they never make a row current on their own.
- `detail` is the script's own, answered as given, but its `findings` must
  be a list of strings and its `values` an object of numbers or strings.
- A row whose requirement declares no `inputs` (one stated before they were
  required) is refused, unless `error` is set, which records `unresolved`.
- Claims carry oracle `"script/<by>"`, `version`, and basis **`Reported`**
  (`src/core/Receipt.h`), rolling up `Provisional` on passes and
  `Unverifiable` when not current.

**A reported pass is counted apart.** Its row's state is `pass`, but no
summary of passes reads it as measured: `summary.pass` counts the rows the
app measured, `summary.pass_reported` the ones passing on a script's word, a
`rules` group whose members include reported passes carries
`pass_reported: N`, and the panel draws the row "pass (reported)" and the
footer "N pass (reported)". `all_pass` counts both: a project that states a
requirement as a script's is asking for that script's verdict, and a
reported row is only `pass` while its evidence is current against every
input it names (stale the moment one moves). The receipt is what tells them
apart for a caller deciding how much to trust the result: a reported pass
is a `Reported` claim and leaves the receipt `provisional`, never
`verified`.

**Checking and sweeps.** `check_requirements` cannot run external scripts: it
answers current `reported` rows from their evidence and passes over non-current
ones, leaving their note `"computed by <by>: run it and report again"` and
listing them under `needs_script` (`[{id, name, by, state}]`). A design sweep
skips `reported` rows and lists them in `not_swept`.

## Expression

A relation between variables is a requirement: `od - bore >= 4`, "a wall of
at least 4 mm round the bearing seat", without a section or a volume
standing in for it. `measure {kind: "expression", expression: "od - bore",
unit?}` is bounded like any number (`at_least {value: 4}`, or an expression
bound). The expression is in base units (mm, degrees), so `"10mm"` and
`"1cm"` read alike, and `unit` is declared, as a formula's is (default
`mm`). It is evaluated by the one evaluator,
`ExpressionEngine::Default().EvaluateText`, in a scope:

- no `document`: the project's variables with the tables' cells seeded
  (`state.projectSymbols`, `ui::SyncProjectScope`), so `lookup(...)` reads
  a table as a variable does. No configuration is seen: a configuration
  belongs to a part.
- `document` (a part): that part's `Document::Symbols()`, as its features
  see them: local variables over the project's, with its active
  configuration's overrides applied.
- `document` with `configuration`: the part's variables in that
  configuration (`Document::SymbolsIn`), whichever is active; `0` is the
  base. Variables only: no regeneration is needed to read them. A
  configuration the part lacks is refused naming the ones it has, and one
  deleted later reads unresolved.

Its bound reads the same scope. **Stated, its names are checked:**
`add_requirement` and `set_requirement` refuse an expression (or an
expression bound) that does not compile (the evaluator's message and
offset), names an identifier its scope does not hold (naming the variables
the scope does), or looks up a table that is not there.

**Names follow the variables.** `rename_variable` rewrites a requirement's
expressions, measure and bound, as it rewrites features' (in the scope the
requirement reads: a part's local variable of the name shadows a project
one, and an undo of a project rename puts the requirement back too);
`delete_variable` and `delete_table` are refused while a requirement reads
the name, naming it. This holds for every requirement's bound expressions,
not only this kind's. A name that goes anyway (a merge, a part deleted)
reads `unresolved`, "variable 'bore' is not in the project", and an
evaluation error (a division by zero) `unresolved` with the evaluator's
message; neither is ever evaluated as 0.

**Evidence**: the value, the unit, the bound as evaluated, and `detail
{scope: project | part, part?, configuration?, inputs {name: value}}`,
every identifier the expression read with its value then, so a failure reads
"od - bore = 3 mm (bore 15, od 18), must be >= 4 mm" (`req::FindingLines`).
The input hash is the names and values the expression and its bound read in
that scope, its text, the configuration it reads, and every cell of a table
a `lookup` names, so a cell edited moves it.

**It is checked where the values move.** One costs microseconds, so it
never waits for Check: every expression requirement whose input hash moved
is measured in place, once a loop iteration (`PollBackgroundJobs` calls
`ui::RefreshRequirementsInPlace`, whichever panel is open), whenever rows
are read (`list_requirements`, the panel), and as it is stated. The edit is
not refused: the call that moved it -- `set_variable`, `set_table`,
`set_active_configuration`, `set_configuration`, an `undo`, anything --
answers `requirements [{id, name, state, value?, unit?, bound?, limit?,
note?, finding?}]` for each whose state changed, in its own response, as
`regen` reports a broken feature: the bound and limits beside a value, a
finding where it says more than the note, and no note on a `reported` row
gone stale (`list_requirements` names the script to run again). The server attaches it after the handler
(`remote::RefreshExpressionRequirements`), to every call whose answer is
untyped or whose `returns` row names it, and not to the requirement verbs,
which answer their rows themselves. So the call that thins the wall
answers `fail`, and the panel shows it without a Check.

## Bounds

A number is bounded `at_most {value}`, `at_least {value}` or
`within {min, max}`; a verdict is bounded `pass`. Each value may be an
expression over the project's variables (`"run_gap / 2"`), evaluated when
the requirement is checked; the evidence keeps what it evaluated to.

**Refused, naming what is accepted:** an unknown measure kind, an unknown
key for the kind (in a saved file, also in the requirement or its evidence),
a missing required key, an unknown value of a key that has a vocabulary (`quantity`, `mode`, `expect`, `class`, `axis`), an unknown bound
kind, a number bounded `pass` or a verdict bounded by a number, `within`
with its min above its max, and a requirement naming a document, study,
occurrence, mate or setup that does not exist. A key of the wrong type is
refused by its own name and what it takes (`measure.document` is the id of
the part it measures, `measure.allow_unverified` true or false,
`measure.offset` a number), and a `document` written as an open tab's name
also says which id that is: a requirement keeps ids, because a name
repoints silently on a rename. A file holding any of these does not load:
the requirement would load as something it is not.

## Evidence

Checking a requirement records `evidence`: the value (and its unit) or the
verdict, pass or fail, the bound as evaluated, a small `detail` (the
findings behind a failed verdict, the per-bearing rows, the sample a
clearance was smallest at), when, the requirement's `revision` it measured,
and the **input hash** of what it measured, taken after measuring. The
detail's keys are the measure kind's, one struct per kind
([a requirement's detail](../scripting/rpc.md#a-requirements-detail)).

The input hash is the one studies key their results on
([studies as jobs](../simulation/README.md#studies-as-jobs)), and covers
exactly what the measure reads:

| measure | input hash |
|---|---|
| `study_probe`, `study_result` | the study's (`fem::StudyInputKey`: the study with its expressions evaluated, the part's B-Rep, names and materials, and its simulation's geometry step: [the geometry step](../simulation/README.md#the-geometry-step)) |
| `motion_clean`, `follower`, a clearance or a seal over a study | the motion study's (`motion::InputKey`) |
| `route` | the assembly's content (any part may be its neighbour), and with `study` the motion study's too |
| `clearance`, `contact`, `seal` | the two occurrences as saved, what each places, and the assembly's cuts that may reach either |
| the other assembly measures | the assembly's content, its cuts among it, through every sub-assembly, what its mates and relations read of the parts, and every placed part's bodies (`motion::AssemblyInputKey`), with each placed part's tolerances and print process |
| `mass`, `volume`, `centre_of_mass`, `moment_of_inertia` of a part | its bodies, tolerances and print process, and its part mass |
| `mass`, `centre_of_mass`, `moment_of_inertia` of an assembly | as the other assembly measures, with the mass items and mass groups of it and of every sub-assembly it places |
| `check_literals` | the part's features, bodies and variables, and the project's variables |
| `cam_verify` | the job's parts (each part's key) and setups as saved |
| `expression` | the names and values its expressions read in its scope, the configuration, and the cells of every table a `lookup` names ([expression](#expression)) |

A body's B-Rep is hashed as a reopened project reads it back, and a body
read back from baked geometry carries the digest it was built with
([studies as jobs](../simulation/README.md#studies-as-jobs)), so evidence
saved with the project reads current after the reopen
([input hashes read the design](#input-hashes-read-the-design)).

`max_plastic_strain` is a [plastic](../simulation/README.md#plasticity)
study's peak equivalent plastic strain (unitless; 0 where nothing yielded),
refused on an elastic study rather than read as 0; its detail carries
where it is and the run's warnings (a strain past the end of the
material's hardening data among them). It is not checked for a settled
peak: a plastic run's convergence is reported not checked.

`max_temperature` (°C) and `temperature_margin` (K) are a
[thermal](../simulation/README.md#thermal) study's: its peak temperature,
and its material's service temperature less that peak (for a printed
plastic, its heat deflection temperature at 0.45 MPa), state it `at_least`
a margin. Both are refused on any other study, and the margin where no
body's material has a service temperature; each carries `not_converged`
the way a stress peak does, and the margin's detail names its basis. A
printed part beside a heat source is one thermal study and
`temperature_margin at_least 10`.

A `study_result` reading of `max_von_mises` or `factor_of_safety`, and a
`study_probe` of `von_mises_max` or `von_mises_mean`, rest on a peak
stress, and a peak is only as good as the mesh under it. When the study's
peak has not settled
([a peak that has settled](../simulation/README.md#a-peak-that-has-settled):
the loop ran out of refinements, stopped for time, or never ran), the
requirement is judged on the value it has and its detail carries
`not_converged` with the reason. `req::FindingLines` shows it under the row
whether the row passes or fails, so the panel and the log say it, and
`list_requirements` and `check_requirements` list those rows again under
`not_converged` {id, name, state, reason}: a green result that rests on an
unsettled peak is not hidden among the settled ones.

Every hash also takes the values of every variable a bound's or a formula's
expression reads. So a heavier camera makes the yoke's deflection requirement stale (its
study's loads read `load_kg`) and leaves the base plate's CAM requirement
current.

### Input hashes read the design

An input hash is a function of the design, never of the session that took
it: saved, reopened, solved again or checked again, an unchanged design
hashes as it did, so its evidence stays current. A solve writes its mates'
values back (a loop's output DOF), so when nothing moved it writes back
exactly what it was given: a ball mate's rotation, normalized again on
every solve, changed its last digit each time, and merely opening a
suspension's tab (which solves it) turned every row over it, and over each
assembly placing it, stale (`A ball a loop already closes is solved to
exactly what it was`, tests/test_assembly_loops.cpp).

A row is still stale when the design did change after its evidence was
taken, however little the change touches what it measured: a material, a
mass override or a part's source changes the part's key, and an occurrence
added to an assembly changes every motion study over it. A pipeline that
records evidence in one stage and edits the design in a later one checks
again after its last edit (the FS car's `car_joints`:
generators/fs_ev/README.md#the-cars-stages).

## States

A requirement shows one of five states, and only one is a pass (an
`expression` one is measured in place, so it reads `pass`, `fail` or
`unresolved`, never `stale` for long: [expression](#expression)):

| state | when |
|---|---|
| `pass`, `fail` | evidence for the current model (the input hash matches) at the current revision |
| `stale` | the model changed since: the input hash differs |
| `unresolved` | a reference no longer exists (a document, study, occurrence, mate, setup or face), or the measure could not be taken (a study that failed, a gap the kernel would not measure); the note says which |
| `unchecked` | never checked, or edited since its evidence was taken |

`list_requirements` computes the states from hashes and evaluates nothing
else: no study runs, no gap is measured. **Editing a requirement**
(`set_requirement`: any of name, source, measure, bound) bumps its revision
and drops its evidence, which was about the old one.

## Checking is a job

`check_requirements` measures every requirement it is given that is not
current (`pass` or `fail` now), and answers the ones that are from their
evidence, so re-checking an unchanged design computes nothing. A measure
that runs a study asks `run_study` or `run_motion_study`, which answer an
unchanged study from its stored result by input hash, so a requirement made
stale by an edit that left its study's inputs alone (its bound, a variable
only its bound reads) costs no solve either. `recompute: true` measures
every one again and re-runs their studies.

It answers with every row, the counts of each state, `checked` and `reused`,
and a receipt (a pass or fail claim per current requirement, an
unverifiable one per other). Whatever it has to measure, it measures as a
job, kind `requirements`: `async: true` answers at once with the `job`; a
synchronous call starts the same job and waits for it parked
([requests that wait](../architecture.md#requests-that-wait)), so the
frame and other clients' calls carry on, and answers when it is reaped.
Nothing to measure answers at once either way.

- The job's `finish` steps on the main thread, starting one requirement a
  frame.
  The main thread only reads the model and writes evidence: a measure whose
  reading is expensive hands it to a **worker** the run owns. A clearance
  and a seal do (one pose or over a motion study's samples): the main
  thread takes both sides' bodies as deep copies, OCC's booleans and
  extrema writing into their arguments
  ([query booleans](../inspect/README.md#query-booleans-are-non-destructive)),
  and every sample's pose, and the worker measures those.
- A contact's exact interference goes to a worker the same way, on deep
  copies of both sides, as a parked `interference` call's does
  ([a pair the meshes prove apart](../inspect/README.md#a-pair-the-meshes-prove-apart)
  is answered on the main thread, with no copies).
- A line of sight over a motion study does too: the main thread resolves
  and samples `from` and `to` at every pose, each pose's scene holding
  deep copies of the shapes (one per shape across the poses), and the
  worker casts them and keeps the worst; its failing lines go onto the
  viewport's overlay when the reading lands, if the model has not moved
  since. One at the pose the model stands in is cast on the main thread,
  as the `line_of_sight` RPC is.
- **Several workers measure at once.** A worker that holds only its own
  copies (a clearance, a seal, an insertion, a containment, a contact, a
  line of sight, a route)
  does not wait for the one before it: the main thread starts the next
  requirement's worker on the next frame, and goes on meanwhile to the
  requirements that read the model on the main thread and no other
  requirement's evidence (a motion value, an expression). Any other kind, or a worker
  that reads the model's own shapes (`attached`, `assembly_sequence`),
  waits until every worker has landed. As many measure at once as a loop
  of booleans may use (`cad::BooleanWorkers`, half the machine on a kernel
  that shares its error-handler lock,
  [the lock](../performance/README.md#the-kernels-error-handler-lock));
  `LOBOLE_SWEEP_THREADS=1` measures one at a time. A reading lands when
  its worker finishes, whatever the order, and is the reading the
  one-at-a-time check gives: each worker measures its own copies, and
  nothing it measures depends on another's (`requirements_smoke`
  compares the two). A clearance over a motion study also splits its
  poses after the first over the threads the check's other workers leave
  (all of them for the last one running): each pose looks only for a gap
  under the smallest found so far, and the smallest and the first pose
  holding it are the ones asking the poses in order gives; in exact mode
  the poses' mesh floors are taken that way, and the exact refinement
  stays in floor order. The suspension stage's 289 requirements (52
  clearances over motion studies, 214 contacts) went from 124 s to under
  30 s.
- The evidence a worker lands carries the input hash taken when its copies
  were made. An edit while it measures leaves the requirement `stale`, not
  a pass for a model nobody measured; a requirement edited (its revision
  moved) or removed meanwhile gets nothing.
- A measure that starts a study job (or needs CAM passes cut) waits for it,
  frame by frame, and then measures; a study that fails or is cancelled is
  that requirement's evidence (unresolved), not a reason to start it again.
  With `recompute`, a study is re-run once a check, however many of its
  requirements read it.
- It waits while any other study job runs, one run at a time.
- `study_status {job}` follows it (`label` names the requirement being
  measured, `fraction` how far through, the worker's share included),
  `cancel_study {job}` stops it and the study it waits on, and a job
  started over the RPC, parked or async, is cancelled with its client
  unless `outlive_client`. A worker reads the cancel between samples, and
  the job ends once it has stopped; what was measured before stays.

**An exact clearance over a study is bounded by its meshes first.** At each
sample the tessellations prove the exact gap is at least their distance
less both deflections. The samples are measured exactly in order of that
floor, and the walk stops at the first whose floor is no smaller than the
best exact gap found, so the smallest gap and the sample it is at are the
ones measuring every sample gives. The engine's valve-to-piston clearances
(181 samples) measure 4 or 5 exactly, about 1.5-2 s each instead of 7-9.
`detail.exact_samples` says how many; `samples` counts every pose
accounted for.

A measure runs on its document's tab (a study is the active part's), so a
check visits each requirement's tab and comes back to the one it started on,
keeping the camera where it was; a tab switch clears the selection.

## Clearance assertions

The declared clearances (`add_assertion`, v100) are clearance requirements:
`add_assertion {name, a, b, min_mm, mode?, why?}` adds one on the active
assembly (`at_least min_mm`, `why` as its source); `list_assertions` lists
the active assembly's in the old shape (`standing` holds \| violated \|
unverifiable \| stale \| never); `verify_assertions {id?}` measures them now
and answers with a receipt; `remove_assertion` removes one. An assembly
saved with `assertions/` loads them as requirements
(`ui::AdoptAssertionsAsRequirements`, on open): each becomes a clearance
requirement on that assembly, unchecked (its old verdict was keyed on
another hash), and the next save writes it under `requirements/` and drops
the assembly's `assertions/`.

## Saved form

In a project directory, one file per requirement,
`requirements/<id>-<slug>.json`, beside `project.json`, which carries
`requirements_next_id`; so stating or checking two requirements on two
branches touches two files. Two branches that each state one give both the
same id; the merge renumbers theirs
([branches and merging](../versioning/history.md#branches-and-merging)). A lone part's file carries the list as
`requirements` in its envelope, and reopens with them pointed at it (its
file names no document id); a requirement naming another document keeps the
project in the directory form. Field detail and the version are in
[the format](../versioning/format.md). Evidence whose `detail` is not what
its measure kind writes now -- a key an older build wrote and no measure
does -- is dropped as the file loads and reported, naming the requirement
and the key; the row reads as never checked until it is checked again
([a requirement's detail](../scripting/rpc.md#a-requirements-detail)).

Requirements are project state, like catalogs and tab folders: an edit or a
check marks the project dirty (`projectMetaDirty`) and is not on any tab's
undo stack.

## The panel

`src/ui/RequirementsPanel.cpp`, docked with the Model panel, and present only
while the project states a requirement (like the Conflicts panel). Each row
shows the state (coloured), the name (its tooltip: the measure kind, the
source, the note, the finding, when it was checked and at which revision),
the value with its unit (or "clean" / "findings" for a verdict) and the
bound as evaluated. The value and bound columns fit what they say, so a
narrow panel clips the name, which its tooltip gives back, rather than
"findings".

**A requirement that does not pass says why, whole.** Under a failing or
unresolved row, a line in its state's colour runs across the table, wrapped
to it, holding the whole finding: a number against its bound ("measured 8
mm3, must be <= 5 mm3"), a failed verdict's findings one a line (a
bearing's under its designation, a fit's reason, the detail's note), or why
it could not be measured. `req::FindingLines` (`src/core/Requirements.cpp`)
is the one wording: the panel draws it, and every check -- the job, the
synchronous call, a check with nothing to measure -- ends by logging each
requirement it was asked about that does not pass, `requirement '<name>'
<state>: <finding>; <finding>` (`fail` or `unresolved`), so a failing check read from the log says
why.
An `expression` row's tooltip adds the formula and the scope it reads, and
its finding line is the formula with what it read ([expression](#expression)).
When an expression requirement bounds a bare variable, **Sweep the ranges**
opens the [design sweep](#design-sweep) on the ranges the requirements state.
**Check** starts the job for every requirement that is not current, and
shows its progress while it runs on the bar every long operation draws
(`DrawJobProgress`), with Cancel (`###req_cancel`); Shift+Check measures
every one again. The
rows come from the same engine `list_requirements` answers with, through a
hook the RPC module installs (`ui::SetRequirementsEngine`), and are cached
on the documents' save stamps. Requirements are stated over the RPC, the
SDK or MCP; the panel shows and checks them. For `reported` rows, tooltips
show who computes it (`by`), script version, declared inputs by name, and
`detail.values`; a passing one reads "pass (reported)" and is counted
apart in the footer ([reported](#reported)); stale or unchecked reported
rows display their `"computed by ..."` note under the row in the state's
colour, and the summary appends `"N wait for their script"` (`"1 waits for
its script"`). Rows carrying a
`rule` are grouped under collapsing headers showing the clause and its
rolled-up worst state (`fail` > `unresolved` > `stale` > `unchecked` >
`pass`), collapsed when passing.

**A table keys its assembly once.** A row's input hash reads its
assembly's whole key (every placement, every placed body's digest, the
tolerances; `AssemblyKey` in `src/remote/InputKeys.cpp`) or a
motion study's; both are kept for the content they were taken from (the
same save stamps the rows are cached on) and handed to every row that asks,
so a table of rows on one assembly takes it once per change of the model
rather than once a row. On the FS car (854 rows) a `list_requirements` --
and the panel's rows after an edit -- went from 1.1 s to 0.04-0.08 s.
`tests/test_requirements.cpp`, "A requirements table keys its assembly
once per change, and still goes stale after an edit", counts the keys
taken. A kept key is the assembly's by its instance as well as its
address: another assembly put where a freed one stood, at the same save
stamp, is another one ("Another assembly at a freed one's address and
stamp gets its own key").

An assembly's key is also kept by what it reads (`ReadStamp`: the
assembly, every assembly under it and every part placed there, each by
instance, version and save stamp; the last 64 keys), so an edit of another
document finds it. Every mutating call refreshes the rows after it, and
moving the FS car's placement in a scene assembly took the car's key each
time: `set_occurrence_transform` went from 70 ms to 7 ms ("An assembly's
key is not taken again for an edit of another assembly that places it").

The same holds for `reported` rows, which every mutating call reads before
and after it runs (to say in its own response which it turned stale): a
row's hash is kept per input set (`by` and `inputs`) for the content it was
taken from, so 300 rows naming one part cost one hash per change rather
than 300 per call (4 ms a call, twice). The cache key, `ContentStamp`, moves
with every part, assembly, job, simulation and drawing tab -- a study's load
edited over the RPC turns the panel's row stale as it does
`list_requirements`'. "reported rows hash each input set once per change"
counts them.

**The panel takes the bodies' digests off the frame.** The first key of a
session reads every placed body's digest (`inputhash::ShapeDigest`, a few
BinTools round trips each), which held the frame about 2 s on the FS car
the first time the panel came forward. Before it takes its rows, the panel
looks for the bodies the rows can read (every part document's, and each
assembly's placed parts in their configurations) whose digest the memo
does not hold; 16 or more go to a `requirements-digests` job, each taken
from a deep copy (`DetachedUnlocated`, the same bytes) on every core while
the frames run, and remembered under the original
(`inputhash::RememberShapeDigest`) when it lands. Meanwhile every row reads
`checking`, with its last evidence, and the summary says the model is
being read; then the rows are taken from the warm memo. `list_requirements`
still answers from the model as it stands, on its own call.
Bodies read from baked geometry carry their digests
([studies as jobs](../simulation/README.md#studies-as-jobs)), so after a
baked open only the bodies rebuilt since are taken.
`tests/test_requirements.cpp`, "The requirements panel takes the bodies'
digests off the frame", counts the digests the main thread computed
(`inputhash::ShapeDigestsComputedOnThisThread`): none.

## Design sweep

Whether the part rebuilds over the range its author stated is otherwise
known only by typing each value in by hand. `design_sweep` regenerates
**copies** of the model over ranges of its variables and says where it
stops building or meeting its requirements. A design range is not a
tolerance: a [tolerance](../tolerances/README.md#the-one-rule-a-tolerance-drives-no-geometry)
is variation about a nominal the model already has and drives no geometry;
a range is over the variables themselves, and each value in it is another
nominal the model is regenerated at. A sweep's points are configurations
nobody saved, not parts as made. ("Sweep" also names the Sweep feature and
the clash sweep, so this one is `design_sweep` throughout.)

**What it takes.** `design_sweep {variables?, from_requirements?, samples?,
corners?, refine?, documents?, max_points?, study_budget_s?,
motion_budget_s?, async?, outlive_client?}`:

- `variables [{name, min, max, scope?}]`: each end a number or an
  expression in the variable's base units (mm, degrees); `scope` is
  `project`, `part` (the active part's local one) or a part's id, and
  absent the project's, else the active part's.
- `from_requirements: true` takes each range an `expression` requirement
  states on one bare variable (`expression: "t"`, `within {min, max}`); a
  one-sided bound needs its other end in `variables` (`[{name: "t", max:
  12}]`); a range `variables` gives wins.
- `samples` per variable, ends included, evenly spaced (default 5, 2..33),
  each variable varied alone with the others at their values; `corners:
  true` adds the box's 2^n corners (up to 8 variables) and its centre.
- `refine` bisects each bracket found (below), default 0, at most 8 times.
- `documents` narrows the parts rebuilt; by default every part whose
  variables or features read a swept variable, directly or through other
  project variables, and every part an expression requirement reading one
  is on.
- `study_budget_s`: the seconds, counted from the sweep's start, within
  which a sweep that measures studies may start and finish its solves
  (above 0, at most 86400), required when it does
  ([studies at every point](#studies-at-every-point)) and refused when it
  does not.
- `motion_budget_s`: the same for a sweep that solves motion studies
  ([assemblies at every point](#assemblies-at-every-point)), required when
  it solves one and refused when it does not.

**Refused before anything starts** (a refused call changes nothing): an
unknown key (a variable's too); a variable not in scope, naming those that
are; one no part (among `documents`) and no expression requirement reads; one a
rebuilt part's active configuration overrides, naming the configuration (the
sweep would change nothing there, as a held DOF refuses a drag); `min`
above `max` or an end that does not evaluate to a finite number; `samples`,
`refine` or `max_points` out of range; a plan over `max_points` (default
64, at most 256), naming the count it would be and the cap, never cut
short (the count is every sample and corner and `refine` bisections on each
side of each variable at most); `from_requirements` with no requirement
that bounds one variable, naming those it looked at; a `documents` id that
is not a part; a second sweep while one runs, naming its job; a sweep
that solves studies without `study_budget_s` (the refusal says what the
last solves suggest it costs), or one of whose studies converges `always`
(each point would refine until its peak settles, however long that takes:
no budget bounds it), naming the study; one that solves motion studies
without `motion_budget_s`; a measured assembly placing a part that reads a
swept variable but is left out of `documents` (its copy would keep today's
geometry at every point), naming the part.

**On copies.** The main thread writes each part it rebuilds to its saved
form (`DocumentIO::Save`, a temporary directory) with a copy of the project
variables and tables; each worker reads them back as `ReadProject`'s
parallel load does ([opening a project](../ui/long-operations.md#opening-a-project)),
so no OCC shape is shared with the open document and `AppState` is not
touched. A swept value overrides the variable's expression on the copy, as
a configuration does, so its dependents follow. A worker walks its chunks
-- one variable's samples and then its bisections, or the corners -- in
order on its one set of copies, the regen cache re-executing only what the
variable reaches, on at most `cad::BooleanWorkers(parallel::Workers())`
sets: every thread on a per-thread error-handler stack, half of them on a
shared one ([performance](../performance/README.md#the-kernels-error-handler-lock)).
`src/core/DesignSweep.{h,cpp}` is the planning, the walk and what a point
records, and knows no `AppState`; the request, the copies and the job are
`RemoteRequirements.cpp`'s.

**What a point records.** Per rebuilt part: `regen` ok or broken, the
broken features `{feature_id, name, error}`, each sketch `{feature_id,
name, ok, dof, conflicting, why?}` that does not solve (a value edit the
regeneration refused, keeping the previous geometry, is one) or whose DOF
differs from the base, and `volume_mm3` and `mass_g`. And every
requirement it can measure on the copies, as `{id, name, state, value?,
unit?, note?}`: `expression`, and `mass`, `volume`, `section_area`,
`body_count`, `bbox` and `min_radius` of a rebuilt part, through the
functions the check calls; the study requirements, solved
([studies at every point](#studies-at-every-point)); and an assembly's
`motion_value`, `clearance` and `motion_clean`, re-solved
([assemblies at every point](#assemblies-at-every-point)). The others are
listed once in `not_swept` with why: `follower`, `route {study}`,
`cam_verify` (a CAM verification per point is minutes), `check_literals`
(it reads how features are written, which a sweep does not change),
`stack_up` (a stack's statistics are checked at the point chosen),
`reported`, a study requirement a sweep does not solve, one on a part or
assembly no swept variable reaches, and one that reads a part following a
link (a Derived feature) to a rebuilt part -- the copies carry no links
between them, so that part would keep today's geometry. A point fails
(`ok: false`, with `why`, one reason a line) when a part is broken, a
sketch does not solve, a measured assembly's mates or expressions fail, or
a measured requirement fails or is unresolved.

**The answer.** `{points [{values, parts, requirements, ok, why?}], base,
first_failure {name: {below?, above?: {last_ok, failed, why}}}, not_swept,
variables, planned, cap, seconds, cancelled, job, studies?, motions?}`
(`studies` and `motions` when it solves any).
`first_failure` is the
failing value nearest the variable's own value on each side, with the last
good one before it (null when its own value fails), so the break is
bracketed and named with the broken feature's own error; `refine` narrows
each bracket by halves. Nothing is saved, the document's version does not
move, and the format does not change; the last eight sweeps stay in memory,
answered by `design_sweep_result {job?}` (the last when no job is given;
`{running, fraction, label}` while it runs).

**A job.** Kind `design_sweep` on the
[registry](../ui/long-operations.md#a-design-sweep): `async` answers with
the `job`, otherwise the call parks
([requests that wait](../architecture.md#requests-that-wait)) and answers
with the sweep. `study_status {job}` follows it (`label` "cam_d = 27.5 (7
of 15)", `fraction`), `cancel_study {job}` stops it between points keeping
what was measured (`cancelled: true`), and it goes with its client unless
`outlive_client`. `design_sweep` is NotInBatch; `design_sweep_result` is
Deferrable. Each point waits `LOBOLE_TEST_SWEEP_MS` first, cancellably
(`remote::SetTestSweepHold`), for the tests that watch one run.

**The window.** `src/ui/DesignSweepPanel.cpp`, a floating Design sweep
window opened from a variable's row in the Variables panel ("..." beside
its delete, `###var_sweep_<scope>_<name>`) and from the Requirements panel
("Sweep the ranges", `###req_sweep`, shown when an expression requirement
bounds a bare variable: `from_requirements`). One row per variable (name,
from, to) and one samples, corners and refine for the sweep; the default
range is half to twice the variable's value, derived from it, and a
variable at zero has no default and says so. A line under the rows gives
the planned count against the cap (or the refusal design_sweep would give)
before Run; with **Study budget (s)** (`###sweep_study_budget`,
`study_budget_s`) and **Motion budget (s)** (`###sweep_motion_budget`,
`motion_budget_s`), empty being not stated, a sweep that solves studies or
motions says how many it solves at each point and what the last solves
suggest it costs. Run (`###sweep_run`) shows progress on `DrawJobProgress`
with Cancel (`###sweep_cancel`); the answer is a table, a row a point,
failing cells in the fail colour with the reason in their tooltip, and each
variable's first failure as a line above it. **Search** (`###sweep_search`)
runs [optimize](#optimize) over the same rows' ranges against every
requirement the copies measure, with at most the sweep's cap of evaluations
and within **Search budget (s)** (`###sweep_search_budget`; Search waits
until it is stated), on the same progress bar with Cancel
(`###sweep_opt_cancel`). Its answer is a line (feasible or the nearest, the
best values, the cost, what stopped it); **Apply best** (`###sweep_apply`)
sets the variables as one undo step, offered only for a feasible best. The
window plans, starts and reads through the requirements engine
(`ui::RequirementsEngine`'s `sweepPlan`, `sweepStart`, `sweepResult`,
`optimizeStart`, `optimizeResult`), so it and an agent run the same sweep
and search. Nothing but Apply best changes the document.

The SDK's `App.sweep({name: (min, max)} or [...], from_requirements=,
**options)` runs the job, waits and returns `design_sweep_result`'s answer.

### Studies at every point

A `study_result` (`max_displacement`, `max_von_mises`, `factor_of_safety`,
`case?`) or `study_probe` (one `face`: `translation`, `rotation`,
`von_mises_max`, `von_mises_mean`, `case?`) requirement on a static study
of a rebuilt part's simulation, solved in-house, is measured at every
point by solving it (`sweep::StudyMeasure`, `src/core/DesignSweep.cpp`).
Each worker holds its own clone of the simulation (its results dropped,
its stored meshes shared); at each point the study is planned on the
rebuilt part (its geometry step with it), keyed by the run's input hash
(`fem::RunInputKey` of `fem::SimStudyInputKey`, the study's own converge
mode: what the app's run is keyed by), and either answered from the cache
or re-meshed and solved (`fem::RunSimStudy`) as part of the sweep's job,
one solve at a time across the workers, its cancel the sweep's. The
reading is the one the check takes, read off the runtime: the largest
displacement and von Mises over the bodies, the least factor of safety
(each body's yield), or the face's fitted motion and stress
(`fem::FitFaceMotion`, `fem::FaceStressOf`). A beam study's `study_result`
(every quantity a beam study answers: `max_displacement`, `max_von_mises`,
`factor_of_safety`, `member_stress`, `member_fos`, `torsional_stiffness`,
`displacement_at`, and the ratios, signed axial forces and strain energy of
[what a case allows](../simulation/README.md#what-a-case-allows)) is read off its solved frame by
`fem::beam::ReadStudyQuantity` (`src/core/fem/FemBeamStudy.cpp`), the worst
over its cases as the check takes it; `beam_study_smoke.py` holds it to the
check's reading at the model's own values. Its row carries `input_hash`,
`reused` and `solve_s`.

- **Reused by input hash.** The cache is the session's
  (`sweep::StudyCache`, 64 runs), seeded with each measured study's stored
  result when it is current, so the point at the variable's own value
  costs nothing when the study has been run, and a sweep run again solves
  nothing.
- **A budget stated up front.** `study_budget_s` is how long the sweep may
  go on solving, on the wall clock from its start (its rebuilds count
  too). The plan (`async`'s first answer) lists the solved requirements
  as `study_requirements` [{id, name, study, study_name, last_solve_s?}] with
  `study_budget_s` and `estimate_s`, the last solves' time times the points
  and the base where they are known. Once it is spent, a
  point that needs a solve reads `unresolved`, "the study budget of N s
  was spent", the solve under way is cancelled when it runs past it, and
  the answer's `studies` says `budget_spent`. `studies` is {solved,
  reused, solve_seconds, budget_s, budget_spent, requirements,
  estimate_s?}.
- **Unbounded is refused.** A study set to converge `always` refines until
  its peak settles at every point, however long that takes, so the sweep
  refuses it, naming the study, before anything starts; `auto` stops for
  time and `never` does not refine.
- **Not swept** (listed with why): a study that is not static, one solved
  on CalculiX, an assembly simulation's, a probe's formula over several
  faces or a motion carried to a point, and the other `study_result`
  quantities. The GPU is not offered: each point solves on the CPU.

### Assemblies at every point

A `motion_value`, `clearance` (static, or over a `motion_study`) or
`motion_clean` requirement on an assembly a swept variable reaches -- one
placing a rebuilt part, or whose mates and relations read the variable --
is measured on copies of that assembly at every point. The main thread
saves each such assembly and every sub-assembly under it
(`sweep::AssemblyCopy`, the walk `ui::WalkSubtree` the motion run's
`CopySubtree` takes) and every part placed under it that is not rebuilt, in
the configuration it is placed in (`sweep::StaticPartCopy`, with its
geometry, so it is read back without a rebuild). A worker loads them once;
at each point it copies the assemblies afresh from what it loaded, the
deepest first, evaluates their expressions against the point's symbols and
solves them against its rebuilt parts (a rebuilt part placed in another
configuration is a configured copy of the point's part, made for that point
only). A failing solve (an errored mate, a loop that does not close, an
expression) fails the point. The readings are the check's:
`motionvalue::Evaluate` and `TakeOf` on the study run here,
`sweep::SmallestGap` (the gap search `clearance` itself calls) over the
copies' placed bodies, the motion run's own clean verdict.

- **Kinematics only, unless clashes are read.** A motion study is run with
  `check_clash` off unless a measured `motion_clean` reads the same study.
  The plan (`async`'s first answer) lists them as `motion_requirements`
  [{id, name, assembly, study, study_name, kinematics_only,
  last_solve_s?}].
- **Reused by input hash.** A run is keyed by `motion::InputKey` -- the
  study, the assemblies' occurrences, mates and relations as solved, and
  every placed body's geometry -- in the session's cache
  (`sweep::MotionCache`, 64 runs), so a point is solved again whenever any
  of that differs, a variable edited by hand between two sweeps included,
  and never when nothing did. The workers solve side by side, each on its
  own copies.
- **A budget stated up front**, `motion_budget_s`, as for studies: once
  spent a point's motion requirement reads unresolved saying so, a run
  under way is cancelled, and `motions` says `budget_spent`. `motions` is
  {solved, reused, solve_seconds, budget_s, budget_spent, requirements,
  estimate_s?}.

## Optimize

`design_sweep` samples and bisects; `optimize` looks for values that meet
the requirements, on the same copies (`sweep::Evaluator`, one set of copies
a worker, each point measured as a sweep's point is), and writes nothing
unless asked. `optimize {variables, satisfy?, minimise?, method?, starts?,
seed?, max_evaluations, budget_s, documents?, apply?, async?,
outlive_client?}` (`src/core/Optimize.{h,cpp}`; the request and the job in
`RemoteRequirements.cpp`):

- `variables`: a range `{name, min, max, scope?}`, a list `{name, values:
  [...], scope?}`, or a lookup table's column `{name, table, column,
  scope?}` (a catalogue: the variable is set to each row's value).
- `satisfy`: requirement ids that must pass; by default every requirement
  the copies can measure. `minimise`: requirement ids (numeric ones), or
  `{expression}` over the variables and the project's symbols, made small
  once `satisfy` holds; a feasible point always ranks above an infeasible
  one, and of two infeasible ones the smaller violation wins.
- **A requirement's residual comes from its bound**, so nothing is
  restated: `within {min, max}` reads (value - middle) / half-width,
  `at_least`/`at_most` the shortfall over the bound's own magnitude (0
  when met), a clash `10 + overlap^(1/3)`, an unresolved reading 1000 with
  its reason kept. A model that does not build (a broken feature, a sketch
  that does not solve, an assembly that does not solve) is infeasible.
- `method`: `lm` (continuous variables: Levenberg-Marquardt, bounds by
  projection, forward differences, the Jacobian's columns evaluated in
  parallel; restarts from the model's own values and then `starts - 1`
  points seeded by `seed` in the box), `grid` (discrete variables,
  exhaustive, refused above `max_evaluations` naming the count), `pattern`
  (mixed: coordinate steps halving as they fail, a discrete variable to its
  neighbour). Derived when unset: `lm` for ranges only, `grid` for lists
  and tables that fit `max_evaluations`, else `pattern`.
- `max_evaluations` (1..100000) and `budget_s` (above 0, at most 86400;
  wall clock from the call, the copies' loading included) are required.
  Evaluations are cached by the variable values within a search. It stops
  at the first of: convergence (every `satisfy` passing and the step below
  tolerance), the cap, the budget, cancel. The budget also bounds every
  motion and study solve, and cuts short a batch under way; a point cut
  short (its solve cancelled) is not kept or counted.

**Refused before anything starts**: a missing `max_evaluations` or
`budget_s`; an unknown key, a variable given in no form or two, `min`
above `max`, an empty `values` list, a table or column that is not there;
an unknown `method`, `lm` with a list, `grid` with a range or over the cap;
a `satisfy` or `minimise` id the copies cannot measure, naming why; a
verdict requirement to minimise; an expression that does not evaluate; a
second search while one runs; and everything `design_sweep` refuses of
the same variables.

**The answer.** `{best {values, requirements [{id, name, state, value?,
unit?, residual, note?}], cost}, feasible, starts [{values, cost,
evaluations}], evaluations, stopped_by (converged | completed |
max_evaluations | budget | cancelled), method, variables, not_measured,
cancelled, seconds}`; `best` is the best point evaluated, feasible or the
nearest. Nothing is written unless `apply: true`, which sets the best point's
variables as one undo step (`ui::ApplyVariableEdits`) and answers `regen`
and the requirements whose state moved, as `set_variable` does -- only when
that point is feasible, the search was not cancelled, and nothing in the
project changed while a search off the frame ran (it searched copies: an
edit, an undo, a tab opened or closed meanwhile leaves its best point for
the model as it was,
[overtaken](../ui/long-operations.md#a-landing-that-was-overtaken));
otherwise `applied: false` with `not_applied` saying why. A job (kind `optimize`):
`async` answers with the `job`, `study_status {job}` follows it,
`cancel_study {job}` stops it keeping the best so far; the last eight
answers stay in memory for `optimize_result {job?}`. `optimize` is
NotInBatch, `optimize_result` Deferrable.

The SDK's `App.search(variables, max_evaluations=, budget_s=, **options)`
takes `{name: (min, max) | [values...]}` or `optimize`'s own list, runs the
job, waits and returns `optimize_result`'s answer (named `search` because
the generated `App.optimize` is the RPC itself).

## RPCs

In `src/remote/RemoteRequirements.cpp`; the `describe` rows are the
reference for every parameter and key.

| method | what |
|---|---|
| `add_requirement {name, measure, bound?, rule?, source?}` | states one; refused as above |
| `set_requirement {id, name?, rule?, source?, measure?, bound?}` | edits one: revision + 1, evidence dropped |
| `remove_requirement {id}` | |
| `list_requirements {detail?}` | every row with its state, `rules` roll-up, counts, `all_pass`; a `line_of_sight` row's `detail.points` (one per sampled point, megabytes on a car) only with `detail: true`, as in `check_requirements` and `report_evidence` |
| `report_evidence {rows}` | records externally computed outcomes for `reported` rows (all-or-nothing, `stale_revision` on stale `input_hash`) |
| `check_requirements {ids?, async?, recompute?, outlive_client?, detail?}` | measures app-owned kinds (above); leaves non-current `reported` rows in `needs_script` |
| `add_assertion`, `list_assertions`, `remove_assertion`, `verify_assertions` | clearance requirements in the old words |
| `design_sweep {variables?, from_requirements?, samples?, corners?, refine?, documents?, max_points?, study_budget_s?, motion_budget_s?, async?, outlive_client?}` | the model over ranges of its variables, on copies, its study and assembly motion/clearance requirements solved at every point ([design sweep](#design-sweep)) |
| `design_sweep_result {job?}` | a sweep's answer, kept in memory |
| `optimize {variables, satisfy?, minimise?, method?, starts?, seed?, max_evaluations, budget_s, documents?, apply?, async?, outlive_client?}` | search continuous/discrete/table variables on copies to satisfy requirements and minimize objectives ([optimize](#optimize)) |
| `optimize_result {job?}` | an optimize search's answer, kept in memory |
| `check_expect {volume_mm3?, mass_g?, body_count?, bbox_mm?, tolerance_pct?, part?}` | the part as it stands against stated numbers, as transient requirements nothing stores ([expect](../scripting/rpc.md#expect)) |

The SDK (`python/lobole/sdk.py`): `App.require(name, measure, at_most= |
at_least= | within=(lo, hi), source=, rule=)` states one, or edits the one of
that name, so a generator re-run states the same set; `App.report(...)` states
and reports a `reported` requirement in one call (`App.reporting(by=, version=)`
batches `report` calls into one `report_evidence`, reading each row's input
hash on entry, before the values are computed; outside it a `report` takes
`input_hash=` read beforehand with `App.input_hash_of(name)`, and is refused
without one, or over a requirement of that name the app measures itself); `App.verify_requirements()`
checks as a job, waits, and raises naming every requirement that is not
`pass`; `App.sweep(...)` runs a design sweep and waits for its table. The
MCP workflow prompt says to state requirements (and report externally computed
ones) and check them before delivering.

## Tests

- `tests/test_requirements.cpp` (`[requirements]`): the refusals and what
  they name, the five states, bounds, the saved form round-tripping with
  evidence and expressions, a lone part's file carrying them, and the v100
  golden's assertions loading as requirements. The `expression` measure:
  project- and part-scope expressions pass and fail as the values move; a
  configuration's override is seen through `document` and not without it,
  and `configuration` reads that one while another is active; a table cell
  edited moves a `lookup`; an unknown name, a malformed expression and a
  missing table are refused naming the scope's; a rename rewrites it (and
  its undo puts it back), a delete is refused naming it (a part-local one
  too), a name gone reads unresolved naming it, a part removed reads
  unresolved, a division by zero reads unresolved; the golden
  `v189-expression-requirement` round-trips with its evidence.
- `tests/test_design_sweep.cpp` (`[design_sweep]`): a block of wall `t`,
  every edge filleted at `r`, swept over `t` breaks between the samples
  either side of `2 r` and names the fillet, and `refine` narrows that
  bracket; a triangle dimensioned `a`, `b`, `c` swept over `c` reads its
  sketch not ok past `a + b`; corners count `2^n + 1`; a cantilever wall
  swept over its thickness solving its study at every point, each point's
  deflection within 5 % of `F L^3 / 3EI`, its factor of safety growing
  with the wall, the stored result answering its point and a rerun
  solving nothing (`[slow]`), and a sweep refused without its budget and
  with a study that converges always;
  `from_requirements` takes a `within` range and refuses a one-sided one
  until `variables` gives its other end; the user's document (its version,
  bodies and variables) is unchanged after a sweep; and the refusals.
- `tests/design_sweep_smoke.py`: the pan/tilt head's camera
  (`build_tilt.camera`, built alone) swept over `cam_d` from a quarter of
  its value to its value brackets `6 * cam_grip_r` (read from the part) and
  names "Grip edges", `refine` narrowing it; the SDK's `App.sweep`; the
  async form is a job, a second sweep is refused naming it, `cancel_study`
  keeps the points done, a sweep whose client leaves is cancelled, and one
  with `outlive_client` is not.
- `tests/refused_calls_smoke.py`: every refusal of an expression
  requirement and of `design_sweep` (sync and async) leaves the document
  and the job list as they were.
- `tests/requirements_smoke.py`: on a bar under load and the slider-crank,
  each measure kind passes and fails, an edit makes stale only what it
  reaches, an edited requirement reads unchecked, a deleted reference
  unresolved, a re-check measures nothing, the async check is a job, both
  project forms carry the evidence current; and on a shaft in a housing,
  check_fits and fit_class pass and then fail on an interference shaft
  (stale before the check: a tolerance is an input), check_seat fails a
  bearing on no seat, check_fasteners over no screw is not a pass, and a
  bearing's bore passes over a variable minimum, reads stale when the
  variable grows past it and then fails, and reads unresolved on a part that
  is not a bearing; and four wall bodies enclose exactly their floor (the
  slab under them left out by `bodies`), their material is their footprint,
  a plate encloses its Ø10 bore, a bound past the floor fails, and a wall
  deleted reads unresolved. With the measure held
  (`LOBOLE_TEST_REQUIREMENT_MS`): a synchronous check parks while another
  client is answered, then answers as before; `cancel_study` stops an async
  one inside the hold, keeping what was measured; and a check whose client
  leaves is cancelled with it. An expression requirement: the `set_variable`
  that thins a wall answers `requirements` with the row `fail`, the value
  put back answers `pass`, `list_requirements` agrees without a check, and
  an edit that changes no state answers none.
- `tests/assertion_smoke.py`: the clearance verbs, as requirements.
- GUI `requirements/panel_checks_and_goes_stale`: the panel appears with
  the requirements, Check measures them as a job, and an edit to the model
  makes them stale.
- GUI `requirements/a_failure_says_why`: a volume over its bound, a
  `check_fasteners` over an assembly with no screw and a mass on a part
  that is gone each show their whole finding under the row (read back as
  the panel drew it, `ui::RequirementRowDrawnForTest`), wrapped inside the
  table, the Value column fitting "findings", and the name's tooltip up.
  `requirements_smoke.py` reads the log line of a failing clearance.
- GUI `requirements/a_slow_check_keeps_the_frame`: a clearance held 1.5 s
  in its measure (`remote::SetTestRequirementHold`) leaves every frame
  under 250 ms of main-thread CPU; the panel's Cancel ends a 30 s hold
  at once, keeping the evidence; an edit while it measures reads stale; a
  requirement removed meanwhile gets nothing.
- GUI `requirements/an_expression_fails_as_you_type`: a value typed into
  the Variables panel turns the expression requirement's row red with its
  finding, no Check pressed, and the value put back turns it green.
- GUI `requirements/a_sweep_by_clicking`: "..." on a variable's row opens
  the Design sweep on half to twice its value, Run finds the fillet's break
  and says so above the table, the failing row counted; Cancel on a held
  sweep ends it at once, keeping the frame and the document.
- The engine (`generators/engine`) states its valve clearances and both
  studies clean as requirements, and reopens the saved project to see every
  one read `pass` unmeasured (`generator_engine`).
- The Formula Student car (`generators/fs_ev`) reports every rule its
  stages compute in python as `reported` rows of the project each stage
  saves, and its rules report reads only the app's rows; in `car.lob`, a
  roll-centre variable raised moves the 32 dynamics rows that declared it
  and no other reported row
  ([the rules as requirements](../../generators/fs_ev/README.md#the-rules-as-requirements)).
- `tests/test_motion_value.cpp` (`[motion][requirements]`): on a run
  written by hand (an arm turning about Z), a position is its sine and its
  slope the cosine per degree, one reading's slope on another is -cot t, an
  angle about an axis is signed and followed through 180 (a span of 360
  over a turn); on a four-bar linkage, the coupler's `instant_centre`
  agrees with the cranks' `intersect` and the `intersect` of
  `square_to`-`velocity` lines at every sample and refuses at a
  parallelogram; on a symmetric double wishbone built from Frames, roll-centre
  height and migration slope agree with the closed form and finite difference;
  `lowest_on`, `mirror`, and `readings` + `expression` agree with closed
  forms; and a value outside the samples, one an against passes twice, an
  unsolved sample and an occurrence that is gone are refused, as is every
  malformed spec, naming what is accepted.
- `tests/test_measure_radius.cpp` and `tests/test_measure_containment.cpp`
  ([inspect](../inspect/README.md#how-it-is-tested)).
- `tests/geometry_requirements_smoke.py`: on the slider-crank, the
  piston's speed at 90 degrees is -R pi/180 per degree, the rod's swing
  2 asin(R/L), the crank pin through its Frame stands R above the axis
  where the piston is sqrt(L^2 - R^2) out, and a mate's span is the
  study's; the speed requirement passes, the crank's radius moved makes it
  stale and checking again fails it, and a value past the study reads
  unresolved. A plate rounded 2 mm fails `min_radius at_least 3` and passes
  once its fillet's variable is 4; a pod 7 mm out of a box fails
  `contained_in at_most 0` by 7 and passes moved inside; the same pod as
  a leaf of a sub-assembly, named by its id chain, reads 7, goes stale
  when moved inside its sub-assembly and then passes, is unresolved once
  deleted, and a clearance between two leaves reads their gap; a name
  path and a side inside the other are refused.
- Golden `v160-requirements` (a lone part's envelope) and
  `v163-bearing-bore-requirement` (the `bearing_bore` measure) and
  `v165-section-area-requirement` (`section_area`, on walls of the building
  materials) and `v244-geometry-requirements` (`motion_value`,
  `min_radius`, `contained_in`).
- The pan/tilt head (`generators/pantilt`) states its acceptance criteria as
  requirements and stops on any that does not pass.

## Not done

- A study on an assembly cannot be measured: `probe_study` reads part
  studies only, and an assembly study's input hash needs its context.
- The panel shows and checks; it does not state or edit a requirement.
- A formula's `unit` is declared, not derived from its expression, and a
  sweep's progress label shows a variable's value without one (a variable
  carries no unit of its own).
- A part-local variable renamed rewrites the requirements that read it, but
  the part's undo of the rename does not put them back (the requirements are
  project state, not on the part's undo stack); they then read unresolved,
  naming the variable. A project variable's rename undoes whole.
- The Design sweep window takes one `samples` for the sweep, not one per
  variable (design_sweep takes one).
- A sweep (and so a search) does not measure `follower`, `route {study}`,
  `cam_verify` or `check_literals` at its points, and of solid studies
  only static maxima and one face's probe, in-house (not on the GPU or
  CalculiX).
- A sweep's copies carry no links: a part following a Derived link to a
  rebuilt part is not rebuilt from it, so what reads it is not swept.
- The window's Search satisfies every requirement the copies measure and
  takes neither `minimise` nor `method`; those are the RPC's.
- `lm` with `minimise` is a damped descent that stops at the first
  infeasible step within its tolerance of the boundary, not a constrained
  optimiser with multipliers.
