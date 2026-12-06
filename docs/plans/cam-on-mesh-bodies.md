# CAM on a mesh body

## The problem

A relief, a terrain or a sculpt arrives as a mesh body (`representation:
mesh`, docs/interchange/README.md#mesh-bodies): 100k to a few million
triangles, read in under a second. Facet import is no way round it at that
size; a 222k-triangle closed relief was still sewing after 19 minutes. And
3-axis surfacing is exactly what such a part is cut with.

Today it fails twice over:

- `machine_part` (and `ui::CreateJobForPart`) accepts a part whose only body
  is a mesh, while `add_job_part` refuses it (`RemoteCam.cpp`, the
  `MeshBodyRefusal` row). Then every CAM consumer skips the body on
  `!shape.IsValid()`, and the first op is refused with "there is no solid in
  this part yet, so there is no stock". That message is wrong: there is a
  solid, as triangles.
- Surfacing never needed a face. The drop cutter, the raster and waterline
  patterns, the 3D rough, the verifier and the simulation want **bounds,
  triangles and a Z section**, and `mesh::TriMesh` has all three
  (`Body::BodyBounds`, the triangles in doubles, `mesh::Slice`).

## The shape of the fix

**One accessor for a body's geometry in CAM.** A `detail::BodyTriangles(const
Body&, double deflection)` in `src/core/cam/` returns the triangles of a B-Rep
body (`GenerateMeshDetached`, as now) or a mesh body (as they are, deflection
ignored). `SampleModel` (CamVerify.cpp), `SilhouetteOf` /
`WholePartSilhouette` (CamSurfacePick.cpp) and the rotary samplers use it in
place of their own `shape.IsValid()` skip. Since the drop cutter and the
verifier both read `SampleModel`, the cutter-location surface and the designed
surface the verifier measures against come from the same triangles.

**Bounds and sections answer for either kind.**
- `ModelBoundsFramed` (CamSetup.cpp) reads `BodyBounds()`. That fixes stock,
  `StockRefusal`, `RecomputeOrigin`, `TargetsBox` and the second copy of the
  refusal in `DeriveOperation`.
- `PlacedPartsBounds` (CamTravel.cpp) gets the same treatment; it calls
  `GetBoundingBox` on a null shape today.
- `SectionLoops` slices a mesh body with `mesh::Slice` directly (holes by
  `signedArea < 0`), since `Measure::SectionCaps` returns no wires for one.

**The setup frame carries a mesh.**
- `BodiesInSetupFrame` drops its guard: `PlacedBody` already moves a mesh.
- Its result is cached per (mesh pointer, framing key), because ~30 callers,
  some per frame on the job tab, would otherwise copy every vertex each call.
  The job-tab frame-cost gate (docs/cam/gui.md#job-tab-frame-cost) is the
  check that this held.
- `flip` works as a transform. `lay_face_up` needs a planar face, so it
  refuses on a mesh body by name.

**Two cache keys stop colliding.**
- `SameShapes` (the section memo, CamSetup.cpp) compares `TopoDS_Shape`s.
- `BodiesContentKey` (CamSurfaceStore.cpp) hashes `0` for a body without a
  shape.

So any two mesh parts share a memo entry and a disk-cache key for their
cutter-location surface: the wrong toolpath, silently. Both hash
`TriMesh::Hash()` for a mesh body.

**What a mesh body cannot do is refused, by the op table.**
- A new `OpField::NeedsBRep` row in `CamOpFields` marks every op that follows
  a face or an edge: profile (including `use_outline`), pocket, adaptive,
  drill, thread_mill, engrave and edge_round. Any op with a `target` on a mesh
  body is marked the same way.
- `DeriveOperation` and `GenerateFramed` check it with `MeshBodyRefusal(body,
  "<op>")`, naming the surfacing ops that do take a mesh. Without this a pick
  on the mesh's one element resolves to face 0 and fails as "that face is gone
  from the model".
- Rotary ops refuse too, until their samplers are moved to `BodyTriangles`.
- `machine_part` and `add_job_part` then agree: both accept a mesh part, and
  the per-op gate does the refusing.

**Open meshes are refused.**
- A mesh body that is not `Closed()` is refused as a job part, by name. Stock,
  a section and "is this cut through" all need an inside.
- A scan with a hole is closed in the tool that made it, as a decimation is
  (docs/interchange/README.md#mesh-bodies).

**A mesh body's silhouette comes from its sample grid, not a union.**
- The whole-part silhouette is a Clipper union of every projected triangle,
  run at derive and again at generate.
- On a 220k-triangle closed relief that union alone took 9.4 s, and 5.4 s
  split into tiles: 20-40 s of a two-op job spent on an outline.
- `SampleModel` already marks every grid cell a triangle covers. For a mesh
  body the silhouette is that coverage mask, contoured with the marching
  squares the waterline pattern uses. It is good to half a sample cell, which
  is finer than any raster it bounds.
- It is cached with the cutter-location surface, keyed by `TriMesh::Hash()`.
- The B-Rep path keeps its exact union.

**Step 0 measures before anything else is built.**
- Build `BodyTriangles`, the `SampleModel` branch and the bounds first.
- Time the acceptance case's drop cutter, 3D rough, finish and verify under
  `tools/profile.sh --test`.
- The rest of the plan assumes that cost is seconds, as the per-triangle
  stamping onto the grid suggests. If one stage is minutes, its fix joins the
  plan before the refusals and the docs do.

No format change: a job stores part ids and setups, never geometry.

## Files

- `src/core/cam/`:
  - `CamSetup.cpp`: bounds, sections, the frame cache, the section memo.
  - `CamVerify.cpp`: `SampleModel`.
  - `CamSurfacePick.cpp`: the silhouette.
  - `CamSurfaceStore.cpp`: the content key.
  - `CamDerive.cpp`, `CamStrategies.cpp`: the gate.
  - `CamTravel.cpp`: placed bounds.
  - `CamOpFields.{h,cpp}`: `NeedsBRep`.
  - The new helper, in CamGeometry or a small `CamBodyMesh.{h,cpp}`.
- `src/remote/RemoteCam.cpp`: `machine_part` / `add_job_part` agree;
  `lay_face_up` refuses. MethodDoc rows for `machine_part`, `add_job_part`,
  `set_cam_setup`, `add_cam_op`, `cam_derive_op`, `cam_toolpath` and
  `cam_verify`.
- `src/ui/JobActions.cpp`: `CreateJobForPart` and the tight-bounds warmers.
- Docs:
  - docs/cam/operations.md#3-axis-surfacing
  - docs/cam/setup.md (stock from a mesh part)
  - docs/cam/simulation.md (the `SampleModel` note)
  - docs/interchange/README.md (the mesh-body refusal list)

## Verification

- **Same part, both kinds:** the `test_cam_surface.cpp` dome ("surfacing
  closes the loop") built a second time as a `TriMesh`. Generate, post and
  verify it, and assert the same verdict, gouge and leftover within the
  sampling tolerance. The same applies to the layered rough
  (`test_cam_rough_rest.cpp`) and a waterline pass.
- **Cache keys:** two different mesh parts give two `BodiesContentKey`s and
  two section-memo entries (`test_cam_surface_store.cpp`).
- **Refusals:**
  - Every `NeedsBRep` op on a mesh part is refused, naming the op and the
    surfacing ops that work.
  - `lay_face_up` is refused, and so is an open mesh.
  - `machine_part` and `add_job_part` give the same answer. These go beside
    `test_mesh_body_import.cpp`'s "the refusals".
- **Acceptance, at size:** a synthetic closed heightfield block, about 200k
  triangles (a sum of Gaussians with a flat sunk pocket, built in the test, no
  file). Through RPC: `import_step` as mesh, `machine_part`, relative stock,
  `surface_parallel` rough (stepdown) and finish, `cam_post`, `cam_verify`.
  - It must report `ok` with no gouge.
  - Its wall-clock time and the silhouette's share of it are printed. Tag it
    `[slow]` if it earns the tag.
- **The job tab:** `cam/a_job_tab_frames_its_parts_and_stock` gets a
  mesh-part variant, which also confirms the viewport draws the mesh body. The
  frame-cost gate passes.
- `tools/test-fast.sh` and the GUI suite before merging.
