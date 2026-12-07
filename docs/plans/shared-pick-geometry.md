# Pick geometry shared by every placement

## Problem

Opening the FS car (492 parts, 3570 placements) lands its parts on the frame
as the tessellation job finishes them, and those frames stutter: 7.4 s of
main-thread time on the user's machine. `FaceSelector::AddMesh` runs once per
PLACEMENT and copies the body's vertices, indices, face ids and edge polylines,
then `ExtractFaces` walks every triangle in world space (face normals, centres,
the world box). 492 parts against 3570 placements: six in seven of those walks
repeat one already done, and all of them run on the frame.

## Shape of the fix

- `PickGeometry` (cad/FaceSelector.h): what a pick reads of one mesh, in its
  OWN space -- positions, indices, triangle face ids, edge polylines, solid,
  the BVH, each face's area-weighted normal and centre and its vertex range,
  and the local box over triangles and edges. Built by
  `FaceSelector::BuildPickGeometry`, which touches no selector state and so
  runs on a worker.
- A placement is the shared geometry plus its transform, inverse,
  normal matrix and a world box from the local box's eight corners.
  `AddMesh(meshId, geometry, transform)` costs a few matrix ops.
- A face's world normal is `normalToWorld * areaNormal` (exact for any
  affine placement, mirrored included); its centre is `M * centre` under a
  similarity, and the triangle walk otherwise. Computed when asked.
- `BodyTessellation::pick`, built with the mesh: on the job's workers
  (`CpuBody::pick`, `MeshBodyInto`) or where the entry is made. Both
  registration paths (part tab, `PlaceLeaf`) hand it over.
- The per-placement `LOG_INFO` goes to trace.
- The landing log gains its split (build, instances, picking, upload flush),
  so the next slow landing is read, not profiled.

## Files

src/cad/FaceSelector.{h,cpp}, src/ui/AppActionsInternal.h,
src/ui/TessellationCache.cpp, src/ui/RendererSync.cpp,
tests/test_faceselector.cpp, src/app/guitests/GuiTestsAssembly.cpp,
docs/rendering/README.md#picking.

## Verification

- `test_faceselector`: a shared geometry answers exactly as per-placement
  vectors did (face normal and centre, mirrored and non-uniformly scaled,
  edge-only meshes keep a box); N placements cost a fraction of N builds
  (`CHECK_COST`, ratio on one core).
- GUI: the landing test's three placements share one geometry.
- The car's landing line before and after; picking, hover and measure by
  hand on an instanced part; `tools/test-fast.sh`, the GUI suite.
