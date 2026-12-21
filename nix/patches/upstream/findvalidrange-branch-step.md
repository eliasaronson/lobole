# BRepLib::FindValidRange walks a hyperbola for minutes

**OCCT version:** 7.9.3 (V7_9_3, a016080b). **Component:** ModelingAlgorithms
/ TKTopAlgo, `BRepLib_1.cxx`. **Patch:**
[`../occt-findvalidrange-branch-step.patch`](../occt-findvalidrange-branch-step.patch).

## Symptom

A block with a drilled hole (a cylinder ending in a 118° cone), fused with
a copy of itself moved 1e-6 mm, spends 24 s of CPU in
`BRepAlgoAPI_Fuse::Build`, and a random design with two such holes and a
few blends about a minute, before the boolean fails. Nearly all of it is
`Geom_Hyperbola::D0` (`sinh`, `cosh`) under `BRepLib::FindValidRange`,
called from `IntTools_ShrunkRange::Perform` (`MakeBlocks`, `PostTreatFF`,
`RemoveMicroSectionEdges`, `PutSEInOtherFaces`, `PerformEE`'s shrunk
data): each call takes 1e8 steps and 2-9 s.

## Cause

The two cones, a micron apart, meet in a hyperbola whose parameter runs
over about [-15.4, 15.4]. `findNearestValidPoint` walks from each end of
the edge until it leaves the vertex's tolerance sphere (1.5e-7 mm), in
steps of `Resolution(theTol) * 1.01`; for a hyperbola `Resolution` is the
default `Precision::Parametric(theTol)`, a hundredth of the tolerance in
parameter whatever the curve's size or speed. Where this hyperbola is slow
the walk covers 0.2 of parameter before it leaves the sphere: 1.3e8
evaluations. The B-spline and Bezier cases have a way out of a slow
stretch (the step doubles where the derivative is small); the conics do
not.

## Fix

On a hyperbola or a parabola the step doubles after each point found
inside the sphere, and the existing binary search finds the exit between
the last point inside and the first outside. A branch of either turns
through less than a half turn, so its distance from the end point grows
monotonically along it: once a point is more than twice the sphere's
radius from the vertex no later point is inside, and a doubling step can
pass over at most a stretch that lies within a few tolerances of the
vertex, which the valid range leaves out anyway. Lines, circles, ellipses
and splines walk as before.

The block's fuse fails in 0.1 s instead of 24, the random design's in
0.3 s instead of 52, and every result that was built is the same (the
same volumes on three other nudge directions).

## Reproduction

`BRepPrimAPI_MakeBox(gp_Pnt(-20, -8.75, 0), 40, 17.5, 37.5)` less a
cylinder r 1.25, 10 deep along +Y from (10, -8.75, 18.75) fused with a
cone r 1.25 to 0 at its end (half angle 59°), then `BRepAlgoAPI_Fuse` of
it with itself translated (-6.2835e-7, -1.7926e-7, -7.5699e-7): Loböle's
`tests/test_occ_patches.cpp`, "A body fused with its copy a micron away
does not walk the hyperbola where their drill points meet".
