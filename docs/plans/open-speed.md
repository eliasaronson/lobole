# Opening a big assembly

Opening the Formula Student car (an assembly of 9 sub-assemblies, 2009
placed bodies, 317 distinct part bodies, baked geometry) takes seconds to
load and then holds the app for tens of seconds more before it draws at
speed. Measured on this machine (RTX 4060, under load 16-18 from other
work, so wall times vary by about two), main-thread CPU from /proc:

| phase | offscreen | windowed (Xvfb) |
|---|---|---|
| `open_project` | 2.9-7.7 s wall, 2.9-7.5 s main CPU | 2.9-6.4 s |
| first projection | 10-22 s wall; main 9-21 s CPU, of it 20.4 s system | first frame 11-29 s |
| after it | settled | a 6.5 s stall, then ~21 ms of UI per frame for good |

Where it goes, from perf (main thread, deep dwarf stacks) and the log:

1. **Tight bounding boxes for the camera fit, 98% of `open_project`.**
   `AdoptProject` -> `FitCameraToDocument` -> `VisibleSceneBounds(tight)`
   bounds every part body by `AddOptimal` (PSO on tori and B-splines), one
   after another on the main thread. Loading the files is under 0.1 s.
2. **One device allocation per buffer, in the driver's kernel time.** The
   first `SyncAssemblyRenderers` makes 8376 `vkAllocateMemory` calls (a
   host-visible staging buffer, mapped and unmapped, plus a device-local one,
   for each vertex and index buffer of each mesh and outline asset). 95% of
   the projection's main-thread CPU is system time; the parallel
   tessellation is 0.9-2.2 s of it.
3. **The outline renderer's per-instance edge buffers.** Windowed, the first
   frames give every outline instance a host-visible, mapped index buffer per
   frame slot (`OutlineRenderer::EnsureEdgeBuffer`): 2009 x 3 more
   allocations, the 6.5 s stall after the first frame.
4. **The hover pick every frame.** With the cursor over the viewport,
   `FaceSelector::PickFace` tests every triangle of every body whose box the
   ray crosses, each frame, though neither the ray nor the scene changed: 45%
   of the main thread, ~20 ms a frame, after the app has otherwise settled.

Not found on this path: the attachment check, requirement or clash checks,
and autosave do not run during or after the open.

## The fix

1. **Bound the bodies in parallel.** `CADShape::WarmTightBoxes` computes the
   unmemoized tight boxes of a set of shapes on `parallel::For` workers,
   grouped by TShape as the tessellation prewarm is, and stores them on the
   calling thread (the memo and the located-box cache are written by one
   thread). `VisibleSceneBounds` warms the assembly's bodies through it
   before reading them. Files: src/cad/CADKernel.{h,cpp},
   src/ui/ViewActions.cpp.
2. **Sub-allocate buffer memory.** `vkutil::BufferPool` hands out ranges of
   large `VkDeviceMemory` blocks (one pool per memory type, host-visible
   blocks mapped once), and `StagingBatch` stages a whole batch through one
   mapped arena. Mesh and outline assets and the outline edge buffers take
   their memory from their renderer's pools; the pools are freed with the
   renderer. Files: src/render/VulkanCommon.{h,cpp},
   src/render/MeshRenderer.{h,cpp}, src/render/OutlineRenderer.{h,cpp}.
3. **Pick once per ray and scene.** `FaceSelector` keeps the last pick and
   the ray it was for, and drops it on any change to its meshes, transforms,
   visibility or clip planes. Files: src/cad/FaceSelector.{h,cpp}.

## Verified by

- `tests/open_big_assembly_smoke.py`, on a generated assembly of the same
  shape (sub-assemblies, a few hundred distinct parts with torus and
  B-spline faces, many placements): the first capture's main-thread CPU and
  device allocations (cost), and `open_project`'s wall clock judged by
  `host_load` (responsiveness).
- A GUI test: with the cursor still over an assembly, a frame's main-thread
  CPU stays under a budget (cost).
- Before and after on the car, offscreen and windowed.
