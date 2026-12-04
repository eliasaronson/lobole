# Routing

A route is a hose, a cable or a hard line run between parts of an
assembly. It is an object of the assembly, like a mate: its ends and clips
are Frames on parts, reached through occurrences, and it is solved after
the mates, so it follows them. Its output is an ordinary solid in an
ordinary part, so the BOM, mass, clash, drawings, renders and exports read
it with no change.

What is built today is the **rigid** kind: a brake line, a fuel line, a
bent tube, bent line-arc-line on its former. A `hose` or `cable` route is
refused, naming the flexible solve it waits for; the route-type library
already carries hose entries. What comes next, and why, is
[../plans/routing.md](../plans/routing.md).

## The route

`Route` (`src/core/Occurrence.h`) sits in `AssemblyDocument` beside `Joint`
and `Mate`, in the same id space, and assembly undo snapshots it with
everything else. It holds:

- `kind`: `rigid` (built), `hose` or `cable` (refused for now). Anything
  else is refused naming the three.
- `nodes`, in order along the run. Each has an id within the route and an
  optional name, and is one of:
  - a **stop**: a `Connector` whose anchor is a `Frame` of a part
    (`{occurrence, frame, inner_path?}`), the same struct a mate uses, so
    it reaches into sub-assemblies. The run passes through the frame's
    origin along its Z. At an end it is a **port**: the run leaves along
    +Z. In the middle it is a **clip**.
  - a **via point**: `{occurrence, point_mm, inner_path?}`, a point in that
    part's coordinates with no direction, riding with the occurrence. On a
    placement of the opposite hand the point is reflected with the part
    ([mirrored occurrences](README.md#mirrored-occurrences)). A hard line's
    corners are via points.
- its section: `type`, a [library entry](#route-types), or a section stated
  in full (`od_mm`, `wall_mm`, `min_bend_radius_mm` or `min_bend_ratio`,
  `former_radius_mm?`, `kg_per_m?`, `material?`). Not both, not neither, and
  a stated section without its minimum bend is refused: nothing assumes how
  tight a run may bend.
- `partId` and `occurrenceId`: the [part it writes](#the-route-part) and its
  placement.
- transient, never saved: `error`, the last solve, its key and the save
  stamp its part was left at.

## Route points

Any `Frame` can be a stop. What a route also wants to know about it goes in
one optional block on the Frame (`src/core/features/FrameFeature.h`):

```
route: { bore_mm, stub_mm?, internal_mm? }
```

| field | meaning |
|---|---|
| `bore_mm` | the hole the run passes through: a clip's bore, a gland's seal, a barb's outside for a hose |
| `stub_mm` | the straight the run keeps out of the frame before it may bend. Unset: 1.5 x the run's diameter |
| `internal_mm` | the length inside a connector, added to a wire's cut length (wires arrive with R3) |

A Frame without the block can still be a stop: its fit is reported
`unchecked`, not passed. A DatumPlane or DatumAxis cannot: the run needs a
Z it means. A stop on a bought clip is a Frame added on its imported bore
(`from_element` on the cylinder), as a mate on an imported face is.

## Route types

A run's section comes from a catalogue entry chosen before routing, as in
every commercial router, beside the material library: `src/core/Route.h`.
An entry has `kind`, `od_mm`, `wall_mm` (none on a cable),
`min_bend_radius_mm` (to the centreline) or `min_bend_ratio` (times the
diameter), `kg_per_m?`, `former_radius_mm?` (rigid only), `material?`,
`colour?` and `source`, the datasheet in words.

The built-in entries, each with its source; `verified` says whether its
numbers were read off that sheet:

| name | kind | od x wall, mm | min bend, mm | source |
|---|---|---|---|---|
| `brake_tube_4_75_cunifer` | rigid | 4.75 x 0.7 | 14.25 (3 x OD), former the same | ISO 4038 brake pipe; the copper-nickel data sheet's 3 x diameter rule (quoted, not read: `verified: false`); kg/m the section's at 8.9 g/cm3 |
| `brake_hose_3_ptfe` | hose | 7.2 x 2.0 | 50.8 (2 in) | Goodridge 600 series -3; bore and mass the size's nominal values (`verified: false`) |
| `silicone_hose_9_5mm`, `_12_7mm`, `_19mm`, `_25mm` | hose | bore + 8 x 4 | the sheet's inside radius + OD/2 | Samco Sport's minimum inside bend radius sheet, SHL standard hose (`verified: true`); the 4 mm wall is the class's |

A project adds its own with `add_route_type`; they are saved in
`project.json` under `route_types`, undone like a variable, and a project
that has any is saved in the container form. A project entry is refused
without its minimum bend, under a built-in name, or under a name it already
has unless `replace: true`. A route naming a type the library does not have
is refused naming the nearest. `list_route_types {kind?, fits_bore_mm?}`
lists them.

A route on a type reads it at every solve: replacing a project entry moves
every run on it.

## Rigid routes

A rigid line is the bent path a tube member already is
(`bentpath::Build`, `src/core/BentPath.h`, the plan the Curve3D `bent_path`
builds its wire from): straights between corners, each corner turned on the
former. The corners are, in order:

- an end that is a stop: its origin, then a corner standing out along its
  +Z by the stub plus the bend's tangent length, so the straight out of the
  frame is the stub (found in a few passes, the turn depending on where the
  corner is);
- every via point;
- an end that is a via point: the point itself.

A clip does not drive the path. The former is the type's (or the stated
section's) `former_radius_mm`, else its minimum bend radius. A line whose
straights are too short for its bends, or that doubles back, does not
build, and says which points and by how much.

The centreline's length is the cut length (`length_mm`), with the bend
table (angle, straight before, roll) a bender is programmed with.

## Checks

Each solve answers these, each a row {name, status `pass` | `fail` |
`unchecked`, value, limit, node?, at_mm?, note}. A check that fails is a
design finding, not an error: the line is built.

| check | what |
|---|---|
| `bend_radius` | the former against the section's minimum bend radius; a straight run passes |
| `fit` | each stop's `bore_mm` against the run's diameter: larger than the bore fails; `unchecked` without a route block |
| `clip_off_straight` | a clip sits on a straight of the line, within 5 % of the diameter, its axis within 1 degree of the straight's |

## The route part

The assembly document has no features of its own, so a route writes a PART,
the way `add_fastener` does (`src/ui/RouteActions.cpp`):

- `add_route` makes a part slot named after the route in the `Routes`
  folder (`ui::kRoutesFolder`), without switching tabs, and places one
  occurrence of it, fixed, at the assembly's origin. The part holds one
  `Curve3D` (`bent_path` through the corners, in the assembly's frame) and
  one `Pipe` of the section, with its material, its colour and, when the
  type has a `kg_per_m`, a mass override of kg/m x the cut length. It is
  complete on its own: it opens, exports, draws and weighs without the
  assembly.
- The part carries `route: {assembly, route}` (`Document::RouteOwnerOf`).
  Its content is the route's output:
  - an RPC that changes it is rolled back and refused, naming the route to
    edit instead (`remote::RoutePartEditRefusal`, run after every call and
    every call of a batch);
  - a mate to it is refused, as is moving, unfixing or removing its
    occurrence (`remove_route` removes the route, its occurrence and its
    part).
- The part's version is left out of what `AssemblyPartsStale` compares, so
  the route's own write never asks for another solve: one solve per edit,
  which `test_route.cpp` counts.
- A write that would put exactly what the part holds writes nothing, so a
  project opened and solved reads clean.

## Where the solve runs

Routes solve after `assembly::Solve`, in `ui::SolveActiveAssemblyReport`,
so they see the placements after flexible sub-assemblies collapse and
riders seat; and in a project variable's edit, for every assembly it moved.
The core is `route::Resolve` and `route::Build` (`src/core/RouteSolve.h`):
pure, reading the occurrences' placements and returning the centreline and
the checks. `SolveCore` does not change.

What a solve costs:

- **An assembly without routes** pays one test of an empty list.
- **A route whose key did not change** pays its resolve and a hash. The key
  is the route's content, its section and every node's resolved frame; it
  is unchanged, and the part was left at the stamp the route recorded, so
  nothing is built or written.
- **A route whose key changed** pays its build (microseconds: no kernel)
  and its part's regeneration of one Curve3D and one Pipe.

## Errors

A route whose node does not resolve (an occurrence gone, a frame deleted,
an occurrence the active configuration suppresses or hides) or whose line
cannot be bent is errored, naming the node or the points, and its part
keeps the last good run.

- Every answer that carries `errored_mates` carries `errored_routes`
  [{id, name, error}] beside it when the assembly has routes; the route
  RPCs answer it themselves.
- A part edit that removes or breaks a Frame a route stops on says so in
  its own answer: a `regen.assemblies[]` row {assembly, failed: [{owner:
  "route 'Line'", id, error}]}, `regen.ok` false
  (`tests/regen_honesty_smoke.py`). The route itself errors when its
  assembly next solves (on activation, as for any part edit).

## Undo

`add_route`, `set_route` and `remove_route` are each one assembly undo
step. The route part follows the routes restored (`ui::RestoreRouteParts`):
an undo that brings a route back makes its part again, one that takes it
away deletes its part, and a run that differs is rewritten. Only these make
or delete a route's tab -- a solve never does -- so `add_route` and
`remove_route` are refused inside a batch, whose rollback could not take a
tab back; a route whose part is missing outside an undo is errored, saying
so. A project route type is undone with
the project's variables.

## Saved form

An assembly writes `routes/`, one file per route, its ids in the index's
`routes` (inline `routes` in the single-file form), each
`{type: "Route", id, name, kind, route_type | section, nodes, part_id,
occurrence}`, a node `{id, name?, stop: <mate connector> | via:
{occurrence, inner_path?, point_mm}}`. A Frame writes its `route` block; a
route's part writes `route: {assembly, route}`; `project.json` writes
`route_types`. Each is refused on load when malformed: an unknown kind, a
stop that is not a Frame, a section stating both minimum bends or neither,
an unknown key ([../versioning/format.md](../versioning/format.md)).

## RPCs

`add_route`, `set_route`, `remove_route`, `list_routes`, `list_route_types`
and `add_route_type` (`src/remote/RemoteRouting.cpp`); `describe` and
`help('add_route')` carry their rows. Every route answer is the route as
`list_routes` gives it: nodes with where they stand (`at_mm`, a stop's
`z`), `length_mm`, `bends`, `min_radius_mm`, `checks`, the `configuration`
the run was taken in, and `error` when it does not build. The SDK reaches
them as `Asm.route(kind, *nodes, **section)`, a node `occ.stop("barb")` or
`occ.at(x, y, z)`, and a port as `Part.frame(..., route_bore_mm=...)`.

## Known limits

- **One geometry, the active configuration's.** A route part holds the
  active configuration's run, so a BOM of another configuration reads the
  active one's lengths. Each route answer says which configuration its
  length was taken in. Per-configuration route geometry (a part
  configuration per assembly configuration) waits for a model that needs
  it.
- **No sag.** The flexible shape (R2) has no gravity, so the clearance
  below a long slack hose will be optimistic; its clearance check is to
  say so in its own row ("without sag") rather than read as a plain pass.
- **A route inside a placed-many sub-assembly** writes one part shared by
  every placement, which is right while every stop lies inside it. A route
  reaching outside belongs to the parent.
- A route part edited in the GUI's feature panel is not refused there (the
  RPCs refuse it); the route's next write puts its run back.

## Not built

The flexible solve (hoses and cables, slack and fixed length), wires,
bundles and the BOM's length column, the checks over a motion, the GUI and
the flattened harness drawing: [../plans/routing.md](../plans/routing.md),
R2 to R6.

## Tests

`tests/test_route.cpp` (`[route]`): a route builds its part and checks
itself; follows a moved occurrence; an unchanged one does no work and one
solve is one solve; a lost stop names its node; its part takes no mate and
no edit; undo and redo of add and remove; a clip on a straight; refusals
that change nothing; the saved form. The golden
`tests/golden/assembly/vNEXT-route.json` and
`tests/golden/vNEXT-route-port-frame.json`; `refused_calls_smoke` and
`regen_honesty_smoke` each carry a route case.
