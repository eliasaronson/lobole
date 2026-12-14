# Bought fittings from a catalogue, and the other hand without Python: what is left

The mirror Pattern that keeps its seeds
([mirror](../modeling/README.md#mirror)), mirrored units
([mirroring a unit](../assemblies/README.md#mirroring-a-unit)), a route's
other hand ([routing](../assemblies/routing.md#a-routes-other-hand)) and
DIN 3017-1 hose clamps ([hose clamps](../parts/README.md#hose-clamps)),
vendor devices as templates that publish their Frames
([published frames](../modeling/templates.md#published-frames)) and a
mirrored occurrence's exact box
([listing occurrences](../assemblies/README.md#listing-occurrences)) are
built. What remains is below.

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
water rays). With the app's [lines of sight and
envelopes](../../generators/fs_ev/README.md#lines-of-sight-and-envelopes),
and `interference` / `mass_properties` boxes and the exact
`list_occurrences {bounds}`, each check names occurrences and gets both
hands because both are placed.

## The generator

`generators/fs_ev/`: the barb, the M22 pilot device, the connector shell
and the die-cast housing `fs_shapes.py` draws become feature templates in
`generators/fs_ev/fittings.templates.json`, imported at build, each
publishing its seat or mating Frame; each panel and its fasteners a unit
mirrored once, the tab part one mirror Pattern, the harness one mirror Pattern of its
bodies, the 21 right-hand runs `add_route {mirror_of}`, `both=True` and
the hand-drawn clamps replaced by `fit_hose_clamp`. Verified by the car:
the BOM's rows and total mass, `check_attachment` and `check_fasteners`
unchanged except that each panel pair is one part with two hands and the
right-hand runs are mirrors; the harness weighs 1500 g with its centre
where it was.
