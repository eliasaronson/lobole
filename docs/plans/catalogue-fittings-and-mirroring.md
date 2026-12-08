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
(`stage_systems`). Yet the generator still reflects geometry in Python in
four modules and routes 21 right-hand runs a second time. Mirrored
occurrences existed when all of it was written, so their absence is not
the reason. There are four:

1. **The checks do not read the app's bodies.** `stage_equipment._mirror_body`
   and `group_bbox`, `fs_bodywork.systems_obstacles`, `fs_systems`' `cover`
   and the `hands` loops of the firewall and water rays reflect body
   DESCRIPTORS, because the clash lists, boxes and rays they feed are
   computed in numpy from the descriptors. The right-hand occurrence is in
   the app; the check never asks it. The box it would ask for,
   `list_occurrences {bounds}`, is about 0.47 mm loose on each side for a
   mirrored occurrence, although its mass properties are exact.
2. **One part spans the centre plane, and a mirror Pattern damages it.**
   The driver's harness is one purchase with a strap each side (39 bodies,
   each with a `mass_g` share of 1.5 kg); the bodywork's tabs are one part
   for both sides, welded to the frame by `{feature_id, element}`
   references. The app's mirror is a [Pattern](../modeling/README.md#patterns)
   of ONE source feature, so the harness needs nineteen. Worse, a mirror
   Pattern takes over its seed's body:
   - every reference to the seed's faces stops resolving. A clip joint on
     the left snap hook is refused with "face '4/g17' is on the body
     feature 79 created, not feature 4's", and `check_attachment` stays
     `ok` because other screws hold the harness, so nothing says so;
   - the seed's `mass_g` is dropped, not only the copy's: the harness fell
     from 1500 g to 678 g. `set_mass_override` on the consumed seed is
     accepted and changes nothing, and one on the Pattern weighs each hand
     at that mass;
   - the bodies are renamed "<pattern> 1" and "<pattern> 2", so the hand
     that `overridden` lists and body-name lookups relied on is gone.
3. **A mirrored assembly is the way a part's fasteners come along, and
   nothing says so.** The car places every screw with
   `add_fastener {position, orientation}`: no occurrence is `attached_to`
   a panel, the panels have no holes (the tab has them), and each nut
   seats on the shared tab part. So `fs_systems.bolt(both=True)` and
   `fs_bodywork.mirror_panel` compute the right hand in Python, the panel
   as a second part. A panel with its screws and nuts gathered in one
   sub-assembly and that assembly mirror-copied places every screw and
   nut on the generator's right-hand one exactly (0.0 mm, 0°), with the
   BOM and both checks unchanged. Two things spoil it: paths inside the
   mirrored unit keep the as-modelled leaf name
   ("…/Side panel rear R/Side panel rear L", since `hand_names` reaches
   the BOM and not paths), and the SDK has neither `mirror_of` nor a
   mirror Pattern.
4. **A route has no other hand.** `mirror_of` on a route's part gives a
   BOM row with its length, but `route_report` never checks the copy: no
   stops, no clearance, no bend radius. So the car routes its 21
   right-hand runs a second time (`fs_brakes`, `fs_systems`), and they are
   not exact mirrors of the left (0.3 mm apart).

The right panels cost about 7 s of the 40 s bodywork stage; the fillet
search a panel can pay for never ran on this car.

### The shape of the fix

- **A. The checks ask the app.** With the ray and hull work of
  [line of sight and hulls](line-of-sight-and-hulls.md), and
  `interference` / `mass_properties` boxes for the equipment's clash and
  bounding boxes, each check names occurrences and gets both hands
  because both are placed. The descriptor mirrors are deleted with the
  checks. A mirrored occurrence's `bounds` becomes exact (reflect the
  part's exact box, not the box of a reflected box). The rest is counted
  in that plan.
- **B. A mirror of many bodies that keeps its seed.**
  `Pattern {kind: "mirror"}` takes `sources: [feature ids]` or
  `all_bodies: true` beside `source`. Each body is reflected about the
  plane and kept beside its original (fused where they touch, as now).
  The seed's body stays the seed's: its `created_by`, its element names
  and every reference to them are unchanged, and only the copies belong
  to the Pattern, named "<seed body name> #m" with faces suffixed `#m`.
  A seed's `mass_g` stays on the seed and the copy weighs the same, as a
  density already carries over; a fused pair weighs both shares. An
  override on a feature whose body a later feature consumed is refused,
  naming the feature that owns the body. The same rules apply to the
  single-source mirror that exists today. The SDK gains the mirror
  Pattern. Format: vNEXT (`sources`, `all_bodies`).
- **C. A part and its fasteners mirror as a unit.** No new placement:
  the recipe is a sub-assembly holding the part and what fastens it,
  mirror-copied, and docs/assemblies/README.md says so. What it needs:
  `set_hand_names` names the leaf inside a mirrored unit in every path
  (findings, `list_occurrences`, the drawing), not only in the BOM; the
  SDK gains `mirror_of`; and `check_fasteners` takes `occurrences` so a
  unit can be checked without the whole car (about 3 minutes now).
- **D. A route's other hand.** `add_route {mirror_of: {route, plane}}`
  reflects the route's nodes, re-resolves each stop and end on the
  reflected Frame or port (refused, naming it, where none is there), and
  is a route like any other: `route_report` checks it and a change to the
  source's type or nodes regenerates it.

### Files

- `src/core/features/PatternFeature.{h,cpp}`, the mass overrides
  (`src/core/Measure.cpp`, `RemoteInspection.cpp`'s `set_mass_override`),
  `src/core/io/SerializeFeatures.cpp`, `src/remote/RemoteModeling.cpp`,
  the Pattern tool in `src/ui/`.
- `src/core/assembly/` occurrence paths and hand names,
  `src/remote/RemoteAssembly.cpp` (`list_occurrences` bounds,
  `check_fasteners {occurrences}`, `add_route {mirror_of}`),
  `src/core/Route*.{h,cpp}` and the route report.
- `python/lobole/sdk.py` (the mirror Pattern, `mirror_of`).
- `generators/fs_ev/`: `fs_safety.py`, `fs_bodywork.py`, `fs_systems.py`,
  `fs_brakes.py`, `stage_systems.py`, `stage_equipment.py`,
  `fs_car_mount.py`.
- Docs: `docs/modeling/README.md` (Patterns),
  `docs/assemblies/README.md` (mirrored occurrences; mirroring a unit),
  `docs/assemblies/routing.md`, `docs/scripting/`, and
  `docs/versioning/format.md`.

## Stages

| # | what | agent-days |
|---|---|---|
| 1 | Pattern mirror of many bodies that keeps its seed, its mass and its names (B) | 2 |
| 2 | Mirrored units: hand names in paths, `check_fasteners {occurrences}`, the SDK, the recipe (C) | 0.75 |
| 3 | A route's other hand (D) | 1.5 |
| 4 | The three standard fittings: tables, generated parts, `fit_*`, the route report's findings | 3 |
| 5 | Templates publish Frames; the generator's vendor devices as a template file | 2 |
| 6 | The generator: each panel and its fasteners a unit mirrored once, the tab part split by hand or one B feature, the harness one B feature, the right-hand runs mirrored, `both=True` and the hand-drawn fittings removed | 2 |

1-3 and 4-5 are file-disjoint. A waits on the line-of-sight plan and is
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
  volume and names every copy and its faces with `#m`; a joint on a
  seed's face still holds after the mirror is added; a seed with a
  `mass_g` keeps it and its copy weighs the same, a fused pair both
  shares; `set_mass_override` on a consumed feature is refused naming its
  owner. The same three on today's single-source mirror. Golden
  `vNEXT-pattern-mirror-sources`.
- Units: a plate with two screws and their nuts in a sub-assembly,
  mirror-copied, has four screws on the reflected seats with right-hand
  threads, `check_fasteners {occurrences: [the copy]}` clean, and every
  path and finding inside the copy names the mirrored hand.
- Routes: a hose between two ports mirror-copied across the plane ends on
  the reflected ports, `route_report` checks it, a change to the source's
  type changes both, and a mirror with no port on the other side is
  refused naming the end.
- The car: the BOM's rows and total mass, `check_attachment` and
  `check_fasteners` are unchanged by stage 6 except that each panel pair
  is one part with two hands and the right-hand runs are mirrors; the
  harness weighs 1500 g with its centre where it was, and the bodywork
  stage loses about the right panels' 7 s.
