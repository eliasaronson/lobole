# Designing a real thing

A model that passes every geometric check can still be wrong in the way a
person sees at a glance: a tyre that is a torus, a radiator hose that stops
short of its radiator, a display that is a grey box, a tank that is a solid
block, a battery floating a millimetre above its tray. These rules are for
anyone, person or agent, modelling a product that is meant to stand for the
real one: its parts look like the real parts, hang together the way the real
ones do and weigh what they weigh. Each rule names the call that checks it,
where one does.

The [review checklist](../inspect/review-checklist.md#looks-like-the-real-thing)
carries them as boxes; `help('design-guide')` serves this page and
`help('review-checklist')` the checklist.

## Every part has the real thing's shape

Model a part from its datasheet, drawing or photographs, with the numbers in
named variables that cite their source. A sketch of the real profile,
extruded, revolved or swept, with the real fillets, chamfers, bosses and
holes, is the part; an outline that only occupies its space is not.

A Box, Cylinder or Sphere is right exactly where a sketch would give the
same solid: a plain spacer, a dowel pin, a flat plate. Anywhere else it is a
stand-in, and a stand-in is not a finished part. If a part is not modelled
yet, say so in the answer rather than shipping its envelope.

## Bought parts show what defines their fit and look

A bought part is modelled to its datasheet in what decides how it fits and
how it reads: the housing and its flanges and mounting holes, its ports and
connectors where the harness or hose meets them, a display's bezel and its
recessed screen, a motor's shaft, spigot and bolt circle, a tyre's real
section (a racing slick has a flat tread and square shoulders; a road tyre
has a crowned tread and round shoulders) on a rim with a real well and
flanges. Internals nobody sees and nothing touches may stay out. The standard
parts the app makes (`add_fastener`, `add_bearing` and the rest,
[parts](../parts/README.md)) are already modelled this way; use them.

Checked by eye: `screenshot` close up on the part after `set_camera`, beside a
photograph of the real one.

## Fluid parts are hollow, and hoses end on fittings

Anything that holds or carries a fluid is hollow with a real wall: a tank
(a Shell of the outer form) with its filler cap, its outlet and its mounting
tabs; a hose or pipe (a Pipe, or a Sweep of a ring) with its bore. A solid
rod standing for a hose is wrong in its mass, its look and its section.

Every hose or pipe ends ON a fitting on the port it serves: a barb, an AN
fitting or a spigot on the radiator, the pump, the tank, with its clamp,
never in mid-air next to it. Route it from the port's own face, so it
follows the port when the part moves.

Checked by: `contact_report` shows each hose end touching its fitting;
`interference {a, b}` asserts it `touching`; a section (`set_section`)
through a tank or hose shows the wall.

## Nothing floats

Every part is held by something you could make or buy: a bracket, a bolt
through both, a clip, a weld, a bonded joint. A mate places a part; it does
not hold it, and touching is not holding. Model the bracket and the bolts,
or the weld or the clip as a joint mate (`add_mate {joint}`), for every
part.

Checked by: `check_attachment` answers `ok` with nothing `floating` (every
part has a path to the ground through joints, screws or seats);
`contact_report` reports `connected` with no `clashes` and no `near_misses`;
`check_fasteners` passes each screw.

## Group by system

An assembly of a product is a tree, not a flat list: one sub-assembly per
system, named for it (frame, cooling, brakes, low voltage, high voltage,
steering), each placed in the top assembly with `add_occurrence` (a part or
another assembly). A flat list of hundreds of occurrences cannot be reviewed,
exploded, weighed by system or handed to the person who owns one system.

Checked by: `bom` and `mass_properties` per sub-assembly read as the
system's parts and its mass.

## Mass is honest

Every body has its real material (`set_material`), and a hollow part is
weighed as it is built, with its wall, not as a solid. `mass_properties` per
system and in total is compared with the real thing's catalogue or measured
mass before anyone quotes it. `set_mass_override` is for what geometry cannot
carry, such as the internals of a bought sealed unit modelled by its outside;
it is never the fix for a part modelled as its envelope: model the part.
A bought part with a datasheet mass weighs it as a whole
(`set_part_mass`, `from_source: true` to read its source's catalogue
mass). Mass that has no body yet -- wiring not routed, a gearbox not
modelled, fasteners counted but not placed -- is a mass item
(`add_mass_item`) at the place it will be, never a number beside the
total: it moves the centre and the inertia as the real one will, and its
`basis` (`estimate`) says it is not measured. A mass item is never the fix
for something that should be modelled either. A system's target is a
requirement on its mass group (`set_mass_groups`,
[mass budgets](../requirements/README.md#mass-budgets)).

Checked by: `mass_properties` (each body's `mass_source` says where a mass
came from, `overridden` lists the overrides, `items` the mass items, and
`by_source` how much of the total is measured, a datasheet's or an
estimate); `bom` with no `warnings`.

## Every load the part sees

A loaded structure gets a study (`add_study`, its loads with `add_load`) for
every direction it is loaded in service, not only the main one: a wing sees
its downforce, its drag and a side load in yaw; a bracket on a vehicle sees
the bumps, the braking and the cornering. Each study is held to a
requirement (`add_requirement`) on its factor of safety and checked with
`check_requirements`.

## Render, then look

Before calling it done, render it and LOOK, critically, as the person who
knows the real thing would: `render_sheet` for the whole, then `screenshot`
close up on every system in turn (`set_camera` with an `eye`), each beside a
photograph of the real kind of thing. Write down what looks wrong (a part
that reads as a box, a hose that ends in air, a part without a bracket, a
gap, a wrong proportion) and fix it, or list it in the answer as not done.
A model that only passes its numbers is not finished.
