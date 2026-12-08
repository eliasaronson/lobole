# Bought fittings from a catalogue, and the other hand without Python

Two smaller things the FS EV generator does for itself that a second
design would have to do again.

## Bought fittings

### The problem

`generators/fs_ev/fs_shapes.py` draws bought parts as lists of bodies:
hose barbs, worm-drive clamps, AN adapters, Eaton M22 pilot devices,
circular and rectangular connectors, housings with ears. Each function
holds a few datasheet dimensions and a family's typical ones, and returns
dicts that `stage_systems.build_body` turns into revolves and plates
inside whatever part the caller is making. So:

- The dimensions live in Python, not in the project. The app's
  [standard parts](../parts/README.md) know fasteners, bearings, rod ends
  and rings; the routing library knows the hose
  ([route types](../assemblies/routing.md#route-types)); nothing knows
  what the hose ends on or is clamped by.
- A fitting's size is typed by the caller (`hose_id`, `dash`), not derived
  from the hose or the port it serves, which is the mistake `fit_fastener`
  exists to prevent for screws.
- What is bought per piece is not a BOM line per piece: the car's hose
  clamps are one part of N bodies whose mass is N times an estimate, set
  by override.
- A fitting has no port. The generator computes where the hose's end sits
  (`barb` returns its root and tip) and adds a Frame there by hand.

### The shape of the fix

Two kinds of thing are in that file, and they get different homes.

**Standard fittings, sized by a table: standard parts.** Three families
have a standard or a de facto table, are bought by designation, and are
placed many times:

| family | table (vendored to `assets/parts/`, with its provenance header) | derived from |
|---|---|---|
| worm-drive hose clamp | DIN 3017-1: clamping range, band width and thickness per size | the route's `od_mm` at the end it clamps |
| rubber-lined P-clip | DIN 3016-1: bore, band width, hole | the route's `od_mm` at a clip stop, or the tube it holds |
| 37 deg flare adapter (AN / JIC) | SAE J514: thread, hex and bore per dash size | the port's thread, or the route type's dash size |

Each is a generated part as a Fastener is (one part per designation, a
`standard` and `designation` on its BOM row, bought without being told, a
catalogue mass where the table has one), with a reader in
`src/core/parts/` and its feature. A size the table does not stock is
refused naming the nearest, never interpolated. A clamp and a P-clip are
not handed parts and are refused a mirror like every standard part; a
mirrored sub-assembly keeps them as they are.

Placing follows `fit_fastener`: `fit_hose_clamp {route, end | node}` and
`fit_p_clip {route, node}` read the run's diameter where it is clamped,
pick the smallest size whose range holds it, place the part on the run's
axis there riding on the route's part, and refuse a run no size fits.
`fit_flare_adapter {port}` reads a threaded port's Hole. `add_*` places
one where told. Each generated fitting carries the Frames a route stops on
(a clip's bore axis, an adapter's cone), so `add_route` takes them as
stops directly ([route points](../assemblies/routing.md#route-points)).
`check_fasteners`' sibling for these is `route_report`: a hose end with no
clamp on it, or a clamp of the wrong range after the hose's type changed,
is a finding there.

**Vendor devices, drawn from one datasheet: templates.** A hose barb is a
feature of the part it is turned on (a radiator's tail, a pump's port); an
M22 pilot device, a connector shell and a die-cast housing are one
vendor's drawing. None has a table to vendor. They are
[feature templates](../modeling/templates.md): the profile and its
parameters saved once, placed as one `Template` feature on a face (a barb
on a port face) or as the only feature of a bought part (an M22 button,
whose part then takes its `source` and its mass). What templates lack for
this, and gain:

- **A template may hold Frames that its instance publishes**, so a barb
  brings the port where the hose's end seats and a connector its mating
  axis. (A Frame inside a template is expanded like any feature; the gap
  is that nothing names it from outside. The instance lists them under
  the template's own names.)
- **A template file outside a project.** `export_templates {path}` and
  `import_templates {path}` exist per project; a generator's fittings
  become `generators/fs_ev/fittings.templates.json`, imported at build,
  and `fs_shapes.py` keeps only what is geometry helpers (`unit`,
  `any_perp`, the looks).

No built-in library of vendor parts is shipped: a datasheet's numbers
belong to the project that read the datasheet.

### Files

- `assets/parts/` (three tables), `THIRD_PARTY.md`,
  `src/core/parts/FittingTable.{h,cpp}` (new),
  `src/core/features/FittingFeature.{h,cpp}` (new),
  `src/core/io/SerializeFeatures.cpp`.
- `src/remote/RemoteAssembly.cpp` (`add_*`, `fit_*`, `list_fittings`),
  `src/core/Route*.{h,cpp}` and the route report (the clamp findings).
- `src/core/Template.{h,cpp}`, `src/core/features/TemplateFeature.{h,cpp}`,
  `src/remote/RemoteTemplates.cpp` (published Frames).
- `generators/fs_ev/fs_shapes.py`, `fs_systems.py`, `fs_brakes.py`,
  `fs_hv.py`, `stage_systems.py`.
- Docs: `docs/parts/README.md` (a Fittings section, and "Not built"),
  `docs/assemblies/routing.md`, `docs/modeling/templates.md`,
  `docs/versioning/format.md` (vNEXT: the feature; the template's
  published Frames).

## The other hand

### The problem

[Mirrored occurrences](../assemblies/README.md#mirrored-occurrences) place
a part's opposite hand, and the car uses them: the right corners are the
left ones placed again (`corner_assembly`), and every `mirror=True` part
of `fs_systems` is placed a second time with `transform.mirror`
(`stage_systems`). Yet four modules still reflect geometry in Python.
They were all written after mirrored occurrences existed, so the feature's
absence is not the reason. Reading them, the reasons are three, and none
is the placement itself:

1. **The checks do not read the app's bodies.** `stage_equipment._mirror_body`
   and `group_bbox`, `fs_bodywork.systems_obstacles`, `fs_systems`' `cover`
   and the `hands` loops of the firewall and water rays reflect body
   DESCRIPTORS, because the clash lists, boxes and rays they feed are
   computed in numpy from the descriptors. The right-hand occurrence is in
   the app; the check never asks it.
2. **One part spans the centre plane.** The driver's harness is one
   purchase with a strap each side (`fs_safety._mirror_body`); the
   bodywork's tabs are one part for both sides; a set of clamps is one
   part. A mirrored occurrence is the wrong tool: the part itself needs
   its other half. The app's mirror is a
   [Pattern](../modeling/README.md#patterns) of ONE source feature, so a
   harness of twenty bodies would need twenty, and a body's `mass_g`
   override does not survive it
   ([mass overrides](../inspect/README.md#mass-overrides)).
3. **A part's fasteners do not come with its mirror copy.**
   `add_occurrence {mirror_of}` copies the part, its configuration and
   material; the screws riding on the source stay single. So
   `fs_systems.bolt(both=True)` computes each mirrored screw's pose, and
   `fs_bodywork.mirror_panel` builds the right panel as a second part
   from mirrored outlines, openings and fastener positions, each panel
   paying its own regeneration (the fillet search is seconds a trial).

### The shape of the fix

- **A. The checks ask the app.** With the ray and hull work of
  [line of sight and hulls](line-of-sight-and-hulls.md), and
  `interference` / `mass_properties` boxes for the equipment's clash and
  bounding boxes, each check names occurrences and gets both hands
  because both are placed. The descriptor mirrors are deleted with the
  checks. Nothing to build here.
- **B. A mirror of many bodies.** `Pattern {kind: "mirror"}` takes
  `sources: [feature ids]` or `all_bodies: true` beside `source`: each
  body is reflected about the plane and kept beside its original (fused
  where they touch, as now), names suffixed `#m`. One feature gives a
  part its other half. Mass needs nothing new once a part can state its
  whole mass ([mass budgets](mass-budgets.md#a-parts-mass)): the
  harness weighs its catalogue mass over all its bodies, mirrored or
  not. Format: vNEXT (`sources`, `all_bodies`).
- **C. A mirror copy brings its riders.** `add_occurrence {mirror_of:
  {occurrence, plane, riders: true}}` also places, for every occurrence
  attached to the source
  ([attached, and mated](../parts/README.md#attached-and-mated)),
  the same standard part on the same seat of the copy: the reflected
  hole, the part unmirrored, as "riders keep their hand" already says a
  rider on a mirrored plate sits. One undo step; the answer lists them.
  The GUI's **Mirror copy** asks the same with a checkbox. Then a panel
  is built once and its right hand is one call, and `both=True` goes.
  Each hand's name for the BOM and the drawing is `set_hand_names`,
  which exists.

A pre-study converts one panel pair and the harness on a copy of the car
and records every refusal and every number that moves (the BOM rows,
`check_attachment`, `check_fasteners`, the laid-up mass of the mirrored
hand, the panel stage's time). Anything it finds beyond B and C is added
here before they are built.

### Files

- `src/core/features/PatternFeature.{h,cpp}`,
  `src/core/io/SerializeFeatures.cpp`, `src/remote/RemoteModeling.cpp`,
  the Pattern tool in `src/ui/`.
- `src/remote/RemoteAssembly.cpp` and the assembly actions behind
  `mirror_of` (riders), the occurrence context menu.
- `generators/fs_ev/`: `fs_safety.py`, `fs_bodywork.py`, `fs_systems.py`,
  `stage_systems.py`, `stage_equipment.py`, `fs_car_mount.py`.
- Docs: `docs/modeling/README.md` (Patterns), `docs/assemblies/README.md`
  (mirrored occurrences: placing one), `docs/versioning/format.md`.

## Stages

| # | what | agent-days |
|---|---|---|
| 1 | Pre-study: one panel pair and the harness converted on a copy; the refusals listed | 0.5 |
| 2 | Pattern mirror of many bodies (B) | 1 |
| 3 | `mirror_of` with riders (C) | 1.5 |
| 4 | The three standard fittings: tables, generated parts, `fit_*`, the route report's findings | 3 |
| 5 | Templates publish Frames; the generator's vendor devices as a template file | 2 |
| 6 | The generator: panels built once, the harness mirrored in its part, `both=True` and the hand-drawn fittings removed | 2 |

2-3 and 4-5 are file-disjoint. A waits on the line-of-sight plan and is
counted there.

## Verification

- Fittings, `tests/test_parts.cpp`: each table's rows against the
  generated geometry (a clamp's band over its range, an adapter's hex and
  thread), an unstocked size refused naming the nearest. A smoke through
  the RPC: a hose routed between two barbs, `fit_hose_clamp` at both ends
  picks the size whose range holds the hose's OD, the clamp touches the
  hose (`contact_report`), the BOM has one row of quantity 2 with its
  designation; the route's type changed to a larger hose and
  `route_report` names both clamps; a P-clip placed on a run becomes a
  stop of it. Goldens `vNEXT-fitting`, `assembly/vNEXT-fitted-clamp`.
- Templates: a barb template placed on a port face publishes its seat
  Frame, a route takes it as a port, and the Frame keeps its name through
  `update_template_instances`; an export and import round-trips it
  (`tests/templates_smoke.py`).
- Pattern: a mirror of three bodies and of `all_bodies` doubles the
  volume, names every copy's faces with `#m`, and with a part mass set
  the part weighs that mass with its centre on the plane; golden
  `vNEXT-pattern-mirror-sources`.
- Riders: a plate with two screws mirror-copied with `riders` has four
  screws, the two new ones seated in the reflected holes with right-hand
  threads, `check_fasteners` clean, one undo removes all three
  occurrences; refused, naming it, when a rider's seat does not resolve
  on the copy.
- The car: the BOM's rows and total mass, `check_attachment` and
  `check_fasteners` are unchanged by stage 6 except that each panel pair
  is one part with two hands, and the bodywork stage's time drops by
  about the right panels' share.
