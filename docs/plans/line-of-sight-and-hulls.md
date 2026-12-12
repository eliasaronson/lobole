# Line of sight and convex hulls

## The problem

The FS EV generator answers its line-of-sight and envelope rules in numpy,
against shapes it draws for itself:

| generator | question | what it casts against |
|---|---|---|
| `stage_systems.tsal_scene` / `tsal_visibility` | EV 4.10.8: is the lamp's whole lit surface seen from an eye 1.6 m up, in every direction ([the reading](../../generators/fs_ev/README.md#the-tsal-and-ev-4108s-reading)) | frame tubes as cylinders, a sphere for the helmet, the wing's sections, and every other body of the car as its BOX |
| `fs_hv.firewall_rays`, `fs_controls.firewall_rays`, `fs_cov2.water_rays` | T 4.8.2, T 7.2.3: does every line from a TS part (or plain water) to the driver cross a firewall | the firewalls as hand-listed polygons and boxes; sources as points sampled off body descriptors, mirrored by hand |
| `fs_bodywork.cockpit_rays` | T 2.3.1: does a ray from inside the cockpit leave the car anywhere but the opening | panels as slabs with their openings, tubes as cylinders |
| `fs_hv.rpe_planes`, `fs_cov2.hull_planes`, `surface_envelope` | T 1.1.16, T 1.1.18: the rollover envelope and what lies outside it | a hull of the frame graph's nodes, every triple of points tried |
| `fs_shapes.convex_hull`, `fs_aero.convex_hull` | a plate's outline round a set of points | Andrew's chain, twice |

A body's box stands in for the body, so the TSAL row is conservative by an
unknown amount (299 of 360 directions pass, and nothing says how many of
the rest a box caused); the firewall the rays hit is a polygon typed beside
the part, not the part, so a hole cut in the real plate is not in the
check; each check carries its own list of what exists; and the rollover
envelope exists only as planes in Python, so `contained_in` cannot be asked
of it and nobody can look at it.

The app answers each of these on the model itself: `ray_cast` and
`line_of_sight` against the placed bodies
([line of sight](../inspect/README.md#line-of-sight)), the `line_of_sight`
requirement kind ([measures](../requirements/README.md#measures)), the
`ConvexHull` feature and `sketch_hull`
([modelling](../modeling/README.md)), and `contained_in` against a hull
([inside a volume](../requirements/README.md#inside-a-volume)). The
generator moves onto them.

## The shape of the fix

Each Python check is replaced by requirements on the built car and then
deleted, after one run that prints both answers side by side:

- TSAL: `line_of_sight` with the lens's faces as `to` and one group of
  eyes per degree as `from`; the eye grid, the car's plan and the 10 deg
  excuse stay in `stage_systems.py`, because they are the rule's reading,
  not geometry. The boxes go: the count that fails is then the car's.
- Firewall and water: `expect: "blocked"`, `from` the TS parts'
  occurrences (found by the tag the stage already has), `to` the driver
  clipped at the rule's plane, `by` the firewall parts.
- Cockpit: `ray_cast` from the grid of origins over the sphere; the stage
  sorts the escapes by where they left.
- RPE and surface envelope: a `ConvexHull` of a Derived copy of the
  frame's primary tubes, in a reference part of its own
  ([reference parts](../modeling/derived.md#reference-parts)) placed in the
  car, and a `contained_in` row per TS part.

## The hull on the kernel cases' ladder

The `ConvexHull` feature is not on the kernel cases' ladder
([kernel cases](../modeling/README.md#kernel-cases)). What covers it across
shape classes is one section of `tests/test_hull.cpp`: a cylinder, a cone
and a torus imported as BREP, and a box with one filleted edge, each hulled
to a valid solid of some volume (over 100 mm3, or within 1000 mm3 of the
box) -- no answer worked out, and none of the ladder's spline, thread,
shell or pattern parts. The ladder grades recipes against worked answers;
it gets hull recipes: `tools/kernel_cases_translate.py` learns the
feature, and a recipe per class of shape the ladder builds (primitives,
booleans, analytic and spline profiles, holes, threads, fillets, chamfers,
shells, patterns, the cumulative parts) hulls that shape, with the hull's
volume and face count worked out by hand (a box's hull is the box; a
cylinder's is the cylinder less the chords its deflection cuts) and its
row blessed in `status.json`. The recipes go beside the copied cases under
`tests/kernel_cases/`, never inside them.

## Files

`generators/fs_ev/`: `stage_systems.py`, `fs_hv.py`, `fs_controls.py`,
`fs_cov2.py`, `fs_bodywork.py`, `fs_shapes.py`, `fs_aero.py`, and the
generator's README. For the ladder: `tools/kernel_cases_translate.py`,
`tests/kernel_cases/` (new recipes and their `status.json` rows).

## Verification

- `tools/kernel_cases.py run --ladder` grades the hull recipes, each
  against its worked volume and face count.
- The generator's cross-check run: the app's TSAL, firewall, water,
  cockpit and RPE answers beside the Python's, every difference explained
  by a box or a typed polygon that the body is not; then the Python checks
  and both `convex_hull` copies are gone, and the requirements hold on the
  built car.
