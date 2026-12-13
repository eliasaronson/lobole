# The convex hull on the kernel cases' ladder

## The problem

The `ConvexHull` feature is not on the kernel cases' ladder
([kernel cases](../modeling/README.md#kernel-cases)). What covers it across
shape classes is one section of `tests/test_hull.cpp`: a cylinder, a cone
and a torus imported as BREP, and a box with one filleted edge, each hulled
to a valid solid of some volume (over 100 mm3, or within 1000 mm3 of the
box) -- no answer worked out, and none of the ladder's spline, thread,
shell or pattern parts. The FS EV car's rollover and surface envelopes are
hulls of its frame's tubes
([lines of sight and envelopes](../../generators/fs_ev/README.md#lines-of-sight-and-envelopes)),
so a hull that is wrong on a class of shape moves rules rows.

## The shape of the fix

The ladder grades recipes against worked answers; it gets hull recipes:
`tools/kernel_cases_translate.py` learns the feature, and a recipe per
class of shape the ladder builds (primitives, booleans, analytic and
spline profiles, holes, threads, fillets, chamfers, shells, patterns, the
cumulative parts) hulls that shape, with the hull's volume and face count
worked out by hand (a box's hull is the box; a cylinder's is the cylinder
less the chords its deflection cuts) and its row blessed in
`status.json`. The recipes go beside the copied cases under
`tests/kernel_cases/`, never inside them.

## Files

`tools/kernel_cases_translate.py`, `tests/kernel_cases/` (new recipes and
their `status.json` rows).

## Verification

`tools/kernel_cases.py run --ladder` grades the hull recipes, each against
its worked volume and face count.
