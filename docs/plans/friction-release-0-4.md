# Friction before 0.4: what the Formula Student EV dogfood tripped on

The FS EV generator (generators/fs_ev/) logged what the app made hard in 18
friction notes. Each item below was checked against the current code. It
is listed only if it is still present. The order is what it costs a user
or an agent: first wrong or misleading answers, then refusals and replies
that hide what they know, then small missing capabilities.

## Wrong or misleading answers

1. **A clear blind route is kept while it bends too tight.**
   `SteerChain` (src/core/RouteSolve.cpp) returns the unsteered run when it
   is clear and never looks at its bend, so a run on 15 mm against a 33 mm
   minimum is the answer although a steered run passes both. Fix: return
   early only when the blind run is clear *and* keeps the radius;
   otherwise steer, and rank candidates by clearance and radius together.
   Test: a route whose blind run is clear and too tight is steered to one
   that passes both (test_route_*).
2. **Route clearance subtracts the whole body's mesh deflection from every
   gap.** `route::Field` (src/core/RouteField.cpp) takes one
   `Deflection()` per body, so a hose 0.7 mm over a big flat undertray
   reads -3.2 mm. A planar face meshes exactly. Fix: the collision mesh
   keeps a deflection per triangle (0 on a plane), and a gap subtracts the
   nearest triangle's. Test: a route over a large plate with a curved edge
   elsewhere reads its true gap.
3. **A Sweep of a profile with an inner loop drops the hole.**
   `BuildProfileWire` (src/core/sketch/SketchProfile.cpp) returns the outer
   loop only, so a ring swept along a path is solid. Fix: sweep each inner
   loop along the same path and cut it from the outer sweep. Test: a
   square ring swept along a bent path has the ring's volume.
4. **A clash's centroid can sit in empty space.** `ContactBetween`
   (src/core/Measure.cpp) averages every overlapping piece into one point.
   Fix: each clash also lists its pieces (`sites`: volume, centroid, box),
   largest first. Test: two separate overlaps report two sites, each
   inside its own overlap.
5. **A sketch hole near its outline fails the whole body.**
   `ClassifyLoops` tests nesting against a 32-segment polygon, so a circle
   within the chord sag of a large arc reads as crossing it. Fix: classify
   on a sag-bounded tessellation and name the loops in the refusal. Test:
   a hole 0.5 mm inside a R200 arc outline extrudes.
6. **A refused Fillet often names no edge.** `fit::StoppingEdges`
   (src/core/BlendFit.cpp) tests each edge with a different predicate from
   the build's, and when every edge builds alone it names none. Fix: the
   same predicate; when every edge builds alone, bisect to a smallest set
   that does not, and name it. Test: a set whose failure needs two edges
   together names those two.

## Refusals and replies that hide what they know

7. **`add_joint` refuses face names `list_elements` hands out** for a face
   split by copes (src/core/Attachment.cpp `ResolveDocFace`). Fix: resolve
   the name on any body that holds it exactly, and give the
   `{feature_id: created_by}` hint otherwise. Test: a cope-split tube
   face's listed name joins.
8. **Shell studies name faces by index** ("joins no support (face 5, face
   206)"), in src/core/fem/FemShellStudy.cpp and FemStudy.cpp. Fix: the
   element name and the piece's centroid. Test: test_fem_shell.
9. **A Shell feature referenced by the face's maker refuses with no hint**
   (src/core/features/ShellFeature.cpp), where Fillet names the
   `{feature_id: N}` to use. Fix: the same hint. Test: test_shell.
10. **`mass_properties {part}` cannot name an assembly** unless it is the
    active tab (src/remote/RemoteInspection.cpp). Fix: resolve an
    assembly by name or id. Test: python smoke.
11. **`interference` in mesh mode gives no distance.** Fix: report the
    meshes' distance and its tolerance when the pair is apart. Test:
    python smoke.
12. **`export_visual` takes `deflection` with no unit and does not say what
    it wrote.** Fix: `deflection_mm` (the old name refused, naming it), the
    reply names the document, and the OBJ's groups carry the occurrence
    path. Test: python smoke reads the groups back.
13. **`route_report {study}` "stale (its inputs changed)" does not say
    which input.** Fix: name it (the study's own fields, the assembly, or
    which part). Test: python smoke.
14. **A verdict requirement must spell `bound: {kind: pass}`.** Fix:
    `contact`, `insertion` and the other verdict measures default to it;
    the rest still refuse without one. Test: requirements smoke.
15. **`set_material` with no body is refused.** Fix: with none named it
    sets every body of the part, one undo step. Test: test_body_material.
16. **`mesh_study` refuses a study with no loads.** Fix: a mesh-only plan
    meshes every non-reference body. Test: sim mesh smoke.
17. **A volume-meshing failure says only the body.** Fix: name the
    thinnest wall or smallest face Netgen met. Test: test_fem_mesh_report.
18. **A motion study's poses carry no mirror flag.** Fix: `mirrored` in
    `include_poses`. Test: mirror smoke.
19. **The Boolean row does not say its result is a body of its own.**
    Fix: the describe row says a later Boolean names this one's id.

## Small missing capabilities

20. **No foam material** (an impact attenuator, a seat). Fix: an EPP/PU
    foam row with its density and stiffness, cited.
21. **`contained_in`, `clearance` and `seal` take top-level occurrences
    only.** Fix: an id chain or path resolves a nested leaf, as
    `interference` does. Test: requirements smoke.
22. **No ISO 4014 (partly threaded hex bolt).** Fix: its table and the
    shank in the fastener builder. Test: test_fastener.
23. **`export_stl` refuses an assembly.** Fix: the placed bodies, as
    `export_visual` places them. Test: python smoke.

## Files

src/core/RouteSolve.cpp, RouteField.cpp, MeshCollide.*, Measure.cpp,
BlendFit.cpp, Attachment.cpp, sketch/SketchProfile.cpp,
features/{Sweep,Shell}Feature.cpp, fem/{FemShellStudy,FemStudy,FemMesher}.cpp,
src/cad/CADMaterials.*, parts/Fastener*.cpp, src/remote/Remote{Inspection,
Modeling,Project,Routing,Motion,Requirements,Simulation}.cpp, their docs
(docs/assemblies/routing.md, docs/inspect, docs/simulation,
docs/modeling, docs/requirements, docs/interchange) and describe rows.

## Verification

Each item's test above, through the real pipeline (an RPC smoke where the
friction was in the RPC); the area tags while iterating; tools/test-fast.sh
on the branch rebased onto main before it lands.

## Not done before the release, and why

- **Multi-day features:** ray casting / line of sight, a convex hull
  feature, a "near" neighbourhood query and nearest-over-a-motion, shells
  for filleted lofts (OCC's offset), lettering, nested folders (tab-bar UI
  and format), parts from another project, per-span slack, a clip-site
  search, a clash's penetration depth, a part riding on a flexible inner
  occurrence, compound planets in `epicyclic`, bolt preload and
  re-entrant-corner peak filters, beam studies with several materials,
  SLS/SLA print processes, a reference occurrence outside the BOM.
- **Route clearance against other route parts**: routes do not avoid each
  other by design; a report-only reading wants its own decision on what a
  route must clear.
- **Frame graph joins** (bare-pipe ends joining only the nearest path,
  shallow copes missing their node in `check_frame`): real, but each needs
  the joint model reworked, not a patch; the generator builds with Copes.
- **Per-body `contact`, a quantity per sourced part, a live residual in
  `study_status`, leaf pairs for a named sub-assembly pair**: useful, not
  costly enough to beat the items above.
- **`check_insertion` on a hidden occurrence**: a hidden occurrence places
  no matter everywhere in the app; one check reading it differently would
  be the inconsistency.
- **Performance** (exact clearance on 420 cells, a Boolean's geometry
  check on a hollow wing, `open_project` variance, `new_project` keeping
  memory) and the two unreproduced hangs: each needs a profile, not a
  friction fix; they belong to the performance round.
- **`min_radius_mm: 0.0` for a straight**: a fold now refuses to build, so
  0 can only mean straight.
- **`remove_motion_study {study}` vs `remove_configuration {id}`**: the
  refusal names the right key.
