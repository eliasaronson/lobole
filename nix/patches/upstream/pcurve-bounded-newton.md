# ShapeAnalysis_Surface::NextValueOfUV gives up on a point just past the boundary

**OCCT version:** 7.9.3 (V7_9_3, a016080b). **Component:** ModelingData
/ TKShHealing, `ShapeAnalysis_Surface.cxx`. **Patch:**
[`../occt-pcurve-bounded-newton.patch`](../occt-pcurve-bounded-newton.patch).

## Symptom

Reading a STEP whose edges carry no p-curves (a SolidWorks surfaces export,
`SHELL_BASED_SURFACE_MODEL`, `SURFACE_CURVE`s with empty p-curve lists)
spends minutes in the read-time repair: `ShapeFix_Edge::FixAddPCurve`
through `ShapeConstruct_ProjectCurveOnSurface`. One face of a damper's
model, a ruled B-spline of 2 x 607 knots (degree 1 x 2) with 112 edges,
takes 399 CPU-s; a 53 mm edge along its boundary 3.7 s. Almost all of it
is `ShapeAnalysis_Surface::ValueOfUV`: `Extrema_GenExtPS` on a 44 x 1213
grid (its cells evaluate the surface across spans, rebuilding the B-spline
cache each call) and `UVFromIso`.

## Cause

`ApproxPCurve` projects an edge's points each from the last one's answer
(`NextValueOfUV`, Newton in `SurfaceNewton`), and only falls back to the
global `ValueOfUV` when that fails. The edges along this face's boundary
iso U = 0 lie 1e-5 to 3e-4 mm past it (two approximations of one helix),
so the nearest point of each is on the boundary and Newton's iterate goes
below U = 0, where `SurfaceNewton` stops (`U < UF ... break`). Every point
of every such edge pays a global search: 291 for the 53 mm edge, 439
points.

## Fix

When `SurfaceNewton` fails, `NextValueOfUV` runs the same Newton held
inside the parameter range before the global search: a coordinate that
would leave its range stays on the bound while the descent points outward
(the active set of a box-constrained minimum), and the other coordinate
goes on alone with its own second derivative. It stops where the step
vanishes or both coordinates are held, and fails (leaving the global
search) where the Hessian of the squared distance is not positive or 25
iterations do not converge. Its answer is taken under the rule the free
Newton's is: within `maxpreci`, and no farther from the point than the
starting point is. Every point the free Newton answers is unchanged.

The damper's read goes from about 460 to a few CPU-s; on the faces where
the fallback answers, the p-curves' deviation from their 3D curves is the
same as the global search's (the same boundary point, to the solver's
tolerance).

## Reproduction

A ruled B-spline between two helices with a few hundred knot spans along,
its long sides each split into edges whose 3D curves bow 2e-4 mm outward,
written to STEP with no p-curves and read back with `STEPControl_Reader`:
Loböle's `tests/test_occ_patches.cpp`, "A STEP's p-curves past a B-spline
face's boundary are found locally" (`WriteFlankStep`): 10 s of CPU
unpatched, 0.2 s patched.
