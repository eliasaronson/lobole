# Friction left from the Formula Student EV dogfood

The FS EV generator (generators/fs_ev/) logged what the app made hard in its
friction notes. What is still open is below: first the small capabilities
an agent had to work around, then what was judged not worth doing before
0.4 and why.

## Small missing capabilities

1. **`contained_in`, `clearance`, `contact`, `seal` and `insertion` take
   top-level occurrences only.** Checking a rule zone against parts inside
   a sub-assembly meant building a second assembly of copies at its top
   level. Fix: `a`/`b` also take an id chain ("2/17"), resolved with
   `assembly::ResolvePath` as `interference` does
   (src/core/Requirements.cpp validation; `needOcc` and the requirement
   key in src/remote/RemoteRequirements.cpp, which hashes the chain and
   its top-level placement's key; `check_containment` in
   src/remote/RemoteInspection.cpp). Test: a requirements smoke holding a
   leaf of a sub-assembly inside a zone.
2. **No ISO 4014 (partly threaded hex bolt).** A pivot in double shear
   wants the plain shank in the ears. Fix: a profile sharing ISO 4017's
   head table under a stem of its own (the stem is what a document saves,
   so it is a format change, vNEXT), the thread region on the last `b`
   (2d + 6 to l 125, 2d + 12 to 200, 2d + 25 past it) and a length at or
   under `b` refused naming ISO 4017 (src/core/parts/FastenerProfile.cpp,
   src/core/features/FastenerFeature.cpp). Test: test_fastener, the
   thread region's span and the refusal.
3. **`export_stl` refuses an assembly.** A mesher wanted the car in its
   own frame. Fix: on an assembly tab, the placed bodies as
   `export_visual` places them, at `stl_deflection_mm` (default 0.1), the
   print-specific defaults left to parts (src/remote/RemoteProject.cpp:
   the row's NeedsPart flag moved into the handler). Test: a python smoke
   reads the STL's triangle count and bounds.
4. **The OBJ's groups carry no names.** `RWObj_CafWriter` names a group by
   the REFERRED shape's label, which is shared by every occurrence of a
   part, so every group reads `ASSEMBLY/.../SOLID` and the path is only in
   `usemtl`. Fix: each placed item an assembly label of its own named by
   its occurrence path, with one component referring to the part's shared
   shape (src/cad/MeshExport.cpp), so the path is the group's and
   instancing stays. Test: visual_export_smoke reads the group names.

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
  `study_status`, leaf pairs for a named sub-assembly pair, `mesh_study`
  on an assembly study with no loads**: useful, not costly enough to beat
  the items above.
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
