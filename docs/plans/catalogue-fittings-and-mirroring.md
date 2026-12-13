# Bought fittings from a catalogue, and the other hand without Python: what is left

The mirror Pattern that keeps its seeds
([mirror](../modeling/README.md#mirror)), mirrored units
([mirroring a unit](../assemblies/README.md#mirroring-a-unit)), a route's
other hand ([routing](../assemblies/routing.md#a-routes-other-hand)) and
DIN 3017-1 hose clamps ([hose clamps](../parts/README.md#hose-clamps)) are
built. What remains is below.

## Vendor devices as templates

`generators/fs_ev/fs_shapes.py` draws a hose barb, an M22 pilot device, a
connector shell and a die-cast housing as lists of bodies, each from one
vendor's drawing. None has a table to vendor; they are
[feature templates](../modeling/templates.md): the profile and its
parameters saved once, placed as one `Template` feature on a face (a barb
on a port face) or as the only feature of a bought part. What templates
lack for this:

- **A template may hold Frames that its instance publishes**, so a barb
  brings the port where the hose's end seats and a connector its mating
  axis. A Frame inside a template is expanded like any feature; the gap is
  that nothing names it from outside. The instance lists them under the
  template's own names, and `add_route` takes them as stops.
- **A template file outside a project**: a generator's fittings become
  `generators/fs_ev/fittings.templates.json`, imported at build.

No built-in library of vendor parts is shipped: a datasheet's numbers
belong to the project that read the datasheet.

Files: `src/core/Template.{h,cpp}`,
`src/core/features/TemplateFeature.{h,cpp}`,
`src/remote/RemoteTemplates.cpp`, `docs/modeling/templates.md`,
`docs/versioning/format.md` (the published Frames).

Verified by: a barb template placed on a port face publishes its seat
Frame, a route takes it as a port, the Frame keeps its name through
`update_template_instances`, and an export and import round-trips it
(`tests/templates_smoke.py`).

## The other two fittings, once their tables can be read

A rubber-lined P-clip (DIN 3016-1: bore, band width, hole) and a 37 degree
flare adapter (SAE J514: thread, hex and bore per dash size) are bought by
designation like a hose clamp, but no copy of either table could be read
whole -- the P-clip's hole and lug, the adapter's hex per dash size -- so
neither is vendored. With a table, each follows the clamp: a reader in
`src/core/parts/`, a generated part, `fit_p_clip {route, node}` (the run's
diameter at a clip stop; the clip's bore axis a Frame the route stops on)
and `fit_flare_adapter {port}` (a threaded port's Hole).

## The checks ask the app (A)

The generator's clash lists, boxes and rays reflect body descriptors in
numpy (`stage_equipment._mirror_body`, `group_bbox`,
`fs_bodywork.systems_obstacles`, `fs_systems`' `cover`, the firewall and
water rays). With [line of sight and hulls](line-of-sight-and-hulls.md),
and `interference` / `mass_properties` boxes, each check names
occurrences and gets both hands because both are placed. A mirrored
occurrence's `list_occurrences {bounds}` is about 0.47 mm loose on each
side and becomes exact: reflect the part's exact box, not the box of a
reflected box. Counted in that plan.

## The generator

`generators/fs_ev/`: each panel and its fasteners a unit mirrored once,
the tab part one mirror Pattern, the harness one mirror Pattern of its
bodies, the 21 right-hand runs `add_route {mirror_of}`, `both=True` and
the hand-drawn clamps replaced by `fit_hose_clamp`. Verified by the car:
the BOM's rows and total mass, `check_attachment` and `check_fasteners`
unchanged except that each panel pair is one part with two hands and the
right-hand runs are mirrors; the harness weighs 1500 g with its centre
where it was.
