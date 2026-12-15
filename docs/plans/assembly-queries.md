# Queries across an assembly

The roadmap's §3 entry lists five queries an assembly cannot yet be asked.
Two are worth building now and one is a small extension; one exists
already and one waits.

| query | now? | why |
|---|---|---|
| a clash's penetration depth | yes | the clash list cannot be ranked: 13 clashes on the FS car read only as volumes |
| leaf pairs for a named pair of sub-assemblies | yes | a named sub-assembly pair answers one verdict for both subtrees; the sweep already resolves leaves, the named pair does not |
| a "near" neighbourhood query | yes | "what stands within 20 mm of the pump" is a sweep today, or one `measure` per guess |
| the nearest pair over a motion | no: built | `motion_clearance` (docs/assemblies/README.md#nearest-approach-over-a-motion) answers exactly this; the roadmap entry predates it |
| a `contact` per body | later | a requirement on one body of a multi-body part; nothing has asked for it since the friction round named it |

## 1. A clash's penetration depth

**The question.** How far into each other do two clashing parts go: the
smallest translation that separates them. A volume does not rank: a 750
mm³ damper shaft wholly inside its body and a 750 mm³ skin of a panel 0.1
mm deep over its area are different repairs.

**What is computed.** The true minimum separating translation is a
Minkowski-difference problem, exact only for convex pairs and expensive
for anything else. The overlap solid is already built by
`Measure::ContactBetween` (the boolean that weighs it), and every piece of
it (`SetContact::Site`) is a small private solid. So each piece carries the
**overlap's thinnest width**: the least extent of the piece over a set of
directions -- the normals of its planar faces, its principal axes of
inertia, and the world axes -- with the direction that gave it.

What that number is, stated in the docs and the RPC row:

- Any translation along a direction `d` that separates the pair is at least
  the longest chord of the overlap along `d` (both ends of the chord are in
  both solids, so every shorter shift still overlaps). For a convex overlap
  the least longest-chord over all directions is its least width. So for two
  convex parts the width is a LOWER bound of the separating translation, and
  equal to it when the overlap is a slab between a face of each (two blocks
  sunk into each other, a hose pressed into a clip's bore, a skin).
- It reads LESS than the separating translation where one part is wholly
  inside the other or the two interlock (a shaft through its body: the
  width is the shaft's, the parts cannot be pulled apart sideways at all).
  It is then what has to be cut away, not what has to move. The answer
  says `depth_basis: "overlap_width"`.

The pair's `depth_mm` is its deepest piece's; each piece in `sites` carries
its own `depth_mm` and `depth_dir`. A pair's entry carries `depth_mm` and
`depth_dir` wherever it carries `volume_mm3` from an exact check: the named
pair, the exact sweep, its leaf pairs, `confirm: 'exact'`, and
`contact_report`'s clashes. The width along a direction is the piece's
exact extent along it (`BRepBndLib::AddOptimal` on the piece under a
rotation that takes the direction to X, no triangulation used, so nothing
is written onto a shape: a piece of a non-destructive boolean can share
faces with its arguments).

**Cost.** Only an overlapping pair computes it, on the piece the boolean
already built, and only for a caller that asks (`ContactBetween`'s
`wantDepth`: the clash reports do, a motion study's 20,000 checks do not).
Measured on the FS car's `interference {mode: mesh, confirm: 'exact'}`
(copied into this tree's scratch): 330 CPU-s before, 332 after.

**Verified.** `test_measure.cpp`: two boxes sunk 3 mm face to face read
3 mm along the face normal; a box corner sunk diagonally reads the exact
width of the tetrahedron; a shaft inside a bore reads the overlap's width,
not the (infinite) translation, with `depth_basis`. The FS car's 13 clashes
ranked by depth in the commit message.

## 2. Leaf pairs for a named pair of sub-assemblies

**The question.** "Which parts of Aero clash with which parts of
Chassis?" A named `interference {a, b}` answers one verdict over both
subtrees; the leaves come only from the whole-assembly sweep.

**Shape.** `interference {a, b, leaves: true}` on an assembly: every leaf
under `a` against every leaf under `b` whose boxes meet, checked the way
the sweep checks a leaf pair (mode exact or mesh, on the sweep's workers,
bounded by `max_pairs` and `deadline_s`, the coverage and receipt the sweep
gives), the clashing ones under `leaf_clashes` [{a, b, a_ref, b_ref, the
mode's site and depth}], `clash` true when any is. `confirm: 'exact'` with
mode mesh confirms them as the sweep's does. Without `leaves` a named pair
answers as before. Refused before anything runs: a side inside the other
(`"Unit"` and `"Unit/Pod"` share leaves), `leaves` on a part tab.

The leaves come from the flattened tree (`asmquery::Leaves`, a new
`src/core/AssemblyQueries.{h,cpp}`), labelled and referred to exactly as
the sweep labels its units; the sweep's exact confirmation is factored into
one lambda both use.

**Verified.** `test_assembly_queries.cpp`: a tree two levels deep (Left =
Outer holding Inner holding P and Q, and R) against one level (Right
holding S and T), Q and S sunk 3 mm, T seated on R: the pairs whose boxes
meet are those two, and only Q x S clashes, 300 mm³ and 3 mm deep.
`contact_smoke` builds the same tree over the socket and asks it in both
modes, with `confirm`, and the refusals.

## 3. Near: the occurrences within a distance

**Shape.** `near {of, within_mm, against?, mode?: mesh|exact, limit?}` on
an assembly. `of` is an occurrence, by id, name or path (a sub-assembly
included); `against` the same list form, default every visible leaf not
under `of`. Every leaf whose box comes within `within_mm` of `of`'s box is
measured -- mesh mode off the cached triangles (`Measure::MeshGap`, ±
`tolerance_mm`), exact by `Measure::DistanceBetween` -- and those within
`within_mm` are listed nearest first, `{occurrence (label), ref, distance_mm,
tolerance_mm?}`, up to `limit` (20) of `count`. A distance of 0 is touching
or overlapping: `interference` says which. Refused before measuring: a
`within_mm` that is not a number ≥ 0, a side that resolves to no matter,
`against` holding `of`, a part tab.

It lives in `src/remote/RemoteContact.cpp` beside the sweep whose unit walk
it reads, as a typed `MethodDoc` row, rpc-only (no MCP tool: the tool-list
budget does not grow).

**Verified.** C++: three blocks at hand-set gaps (2, 5, 30 mm) from a fourth;
`within_mm: 10` lists the two, nearest first, at those distances in both
modes (mesh to its tolerance). The RPC smoke asks it of a sub-assembly.

## 4. The nearest pair over a motion

Already answered by `motion_clearance` (gap or clash per pair, the sample
and the driver, nearest first). Nothing is built; the roadmap entry loses
the item.

## Files

- `src/core/Measure.{h,cpp}`: `SetContact::Site::depth`, `depthDir`;
  `OverlapWidth`.
- `src/remote/RemoteContact.cpp`, `src/remote/results/ContactResults.h`:
  depth on every exact clash; the named pair's leaves; `near`.
- `tests/test_measure.cpp`, a contact RPC test, `tests/contact_smoke.py`.
- `docs/inspect/README.md` (clashes: depth, named leaf pairs, near),
  `docs/roadmap.md` §3.
