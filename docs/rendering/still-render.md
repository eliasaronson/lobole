# Rendered stills

`render_still` and the toolbar's Render dialog ("Render Still") produce a
picture of the model at a chosen size, in one of two modes:

- **path** (the default) — a path-traced still: soft shadows, AO, real
  materials, environment reflections, refraction through glass. Needs a
  hardware GPU with the ray-tracing extensions: on a software device
  (lavapipe), in safe mode, or without the extensions it answers `ok: false`
  with the reason (`ui::PathTracerRefusal`,
  [the device ladder](README.md#the-device-ladder)).
- **quick** — the model as the viewport draws it (materials, the three
  lights, shadow map, SSAO, outlines), at the requested size, in about a
  second. Needs a renderer, not ray tracing.

## `render_still`

| param | meaning | default |
|---|---|---|
| `path` | output PNG | `render.png` |
| `width`, `height` | pixels | 1920 x 1080 |
| `mode` | `path` \| `quick` | `path` |
| `fit` | frame the model for THIS picture's aspect first | false |
| `samples` | path samples per pixel | 512 |
| `bounces` | path only: how many times light may bounce between surfaces, 0-16 ([light between surfaces](#light-between-surfaces)) | 3 |
| `seed` | RNG seed; (scene, samples, seed) reproduces the image | 1 |
| `ground` | shadow-catcher ground plane | true |
| `backdrop` | `studio` \| `environment` \| `sky` ([backdrops](#backdrops)) | `studio` |
| `sun_azimuth_deg` | sky only: the sun's bearing, counter-clockwise from world +X seen from above | where the studio key stands for this camera |
| `sun_elevation_deg` | sky only: the sun's height above the horizon, (0, 90] | 40 |
| `outlines` | edges over the image, as the viewport draws them | true |
| `supersample` | quick only: 1-4 | 2 |
| `line_weight` | quick only: edge width in px of the output, 0.25-4 | the viewport's (1) |
| `linear_path` | path only: also write the picture's light, before the tone curve and without outlines, as a 32-bit float `.pfm` ([measuring noise](#measuring-noise)) | none |
| `sub_frames` | the picture is the mean of these moments, 1-256 of them ([motion blur](#motion-blur)) | none |

In quick mode `backdrop` is `viewport` (the default: the viewport's own
colour) or `sky`, `ground` is a matte floor (default true with `sky`, false
otherwise), and the sun's two place the sky's sun as in path mode
([outdoors](#outdoors)).

An unknown `mode` or `backdrop` is refused naming the accepted values
(quick names its two, and calls `studio` and `environment` the path
tracer's). `samples`, `seed`, `bounces` and `linear_path` are **refused** in quick mode rather than
ignored, and `line_weight` in path mode. A sun parameter with any backdrop but `sky` is refused, as is an
elevation outside (0, 90]. A path reply names its `backdrop`; a sky reply
also carries the `sun` it was lit by, `{azimuth_deg, elevation_deg}`,
derived or not. `supersample` outside 1-4, a `line_weight` outside 0.25-4 and an
`outlines` that is not a bool are refused. A quick reply says `outlines`, and
the `line_weight` it drew when it drew lines. A picture that is almost
entirely one colour is still saved, with a warning in the reply.

A still renders a part or an assembly tab. On a drawing or a CAM job tab it
is refused naming the tab and its kind (`ui::StillTabRefusal`), in either
mode and in the dialog; "no geometry to render" is kept for a part that is
genuinely empty, and an assembly with no occurrences says that.

The RPC is synchronous. It pulls the renderer projection first
([README.md#headless-mode-and-lazy-projection](README.md#headless-mode-and-lazy-projection)),
so it works on a `--headless` instance, which starts its renderer for it.

## Framing

`fit_view` frames the geometry for the *viewport's* aspect; a still projects
at `width / height`. When the still is narrower than the viewport, a
fit-then-render crops — and headless the viewport aspect is whatever the
framebuffer happens to be. So:

- `render_still {fit: true}` fits at the still's own size before rendering;
- `fit_view {width, height}` frames for a picture of that size (both or
  neither; one alone is refused);
- `get_state.camera` (and `view`) report `fov_deg` and `aspect`, so a script
  can reproduce the projection and check its own framing.

`ui::FitCameraToDocument(state, forAspect)` (`src/ui/ViewActions.cpp`) is the
one fit; `forAspect = 0` means the camera's own. It frames the bodies'
TIGHT boxes (`ui::VisibleSceneBounds(..., tight)`): the conservative box
bounds a B-spline face by its control points, and a downloaded STEP bracket
of 62 x 36 x 78 mm framed as 164 x 345 x 156, the part a speck
(`test_actions` "the camera fit frames a B-spline part by its tight box").
A viewport fit keeps the
model out from under the tool window and the view cube
([../ui/README.md](../ui/README.md#viewport)); a fit for a picture does not,
because a still draws no overlays and gets the whole frame. `tests/headless_smoke.py`
fits for three very different picture shapes and projects the part's bbox
corners through the reported camera at that aspect, asserting all land in
NDC — and first asserts that a plain `fit_view` does *not* already frame a
tall picture, so the check cannot pass vacuously.

An assembly renders as the viewport shows it, the active explode included
(`SyncRayTracingScene` composes each occurrence's explode step as the raster
sync does): the still of an exploded view used to be the assembled head,
small in a frame `fit` had sized for the exploded one.

The GUI dialog does not fit: it renders the view the user framed, and its
default size is 1920x1080 whatever the viewport's shape, so a still can crop
a part that is whole on screen.

## The dialog

The Render toolbar button (`view.render`) opens a modal with a resolution
list (3840x2160 down to 640x480, default 1920x1080), a mode choice, an
Outlines checkbox, a progress bar and Cancel; quick adds the supersampling
and a Line weight slider (0.25-4 px of the still, starting at the viewport's
width, disabled with Outlines off), path a sample slider (16-1024, default
512), a Bounces slider (0-8, default 3) and the ground and backdrop choices. The dialog keeps its choices for
the session. On a device without ray tracing it opens anyway, with "Path
traced" disabled, its tooltip saying why, and quick forced.

- **Path** runs as `AppState::renderJob`, pumped one batch (up to 32
  samples) per frame by `PumpRenderJob` from `ui::PollBackgroundJobs`, so the
  app keeps drawing. The GUI uses seed 1.
- **Quick** captures on the main thread (the only part that needs the
  renderers, a few hundred ms), then downsamples and encodes the PNG on a
  worker thread with progress and Cancel.

## The path tracer

`RayTracingRenderer` holds a BLAS per mesh (a body's tessellation, in its
own frame; also one for each section cap and the ground plane) and a TLAS
with an instance per placed body, its transform the placement and its
`instanceCustomIndex` the index of its `GeometryInfo`. `rt_build` builds them
on its own; `render_still` builds them from the raster tessellation cache.

**Still API**: `BeginStill` (output image, UBO, SSBOs, descriptor set) →
`RenderBatch` (N traces per one-shot submit, accumulating into an `rgba32f`
image) → `ReadbackStill` (divide by N, the viewport's tone curve — `tone::ToDisplay`,
[tone mapping](README.md#tone-mapping) — PNG) → `EndStill`.
`RenderStillBlocking` (`RendererSync.cpp`) is the synchronous form the RPC
uses.

### Building the scene

A still places its scene again (`BeginScene`, an instance per body,
`BuildAccelerationStructures`), but **keeps the meshes**: a body read from
the tessellation cache is keyed by that tessellation (`FindMesh`, on a
token the tessellation carries, so a kept mesh does not keep the
tessellation's host copy alive), which is never changed once made, so a mesh and its BLAS are built the first time a
still places them and placed by the TLAS alone after. A still of a scene
that only moved builds no BLAS; an edited part builds its new mesh; the
TLAS is built every still. A section cap, the ground plane and a body
meshed for the still alone (a part tab's) last one scene.

A mesh's vertices and indices are copied into a host-visible arena
(`RTArena`: 64 MB blocks, each one buffer on one allocation, a mesh's ranges
addressed as the block's device address plus an offset), its BLAS's storage
is a range of a second, device-local arena, and the BLAS builds go a batch
to a submit, each on its own range of one scratch buffer (a batch ends at
64 MB of scratch or 1024 builds). The kept meshes and a scene's own have a
pair of arenas each: the scene's are rewound for the next one, and a kept
mesh no still placed is dropped, its ranges garbage until there is more of
it than of live meshes, when the kept ones are freed whole and built again
as they are placed. The count of device allocations and of submits does not
grow with the bodies.

On the Formula Student car (4245 placed bodies, 2408 meshes) in a video
that moves the car each frame, a 1280x720 64-sample still went from 1.0 s
to about 0.55 s: its scene from about 0.7 s to 40 ms. The still logs where
its time went (`Render: still ... scene, trace, outlines and file`).
`tests/render_kept_scene_smoke.py` counts the BLAS each still builds (none
again, none for a move, some for an edit) and holds each still to a fresh
instance's, byte for byte.

It did: each body had a vertex, an index, a BLAS and a scratch buffer on an
allocation of its own, and one submit and queue drain for its build. The
Formula Student car's 3095 bodies spent 13 s of each 14 s still there (5 s
allocating, 8 s in 3095 submits), four stills a build; the same four now take
17 s instead of 66 (1.3 s each for the plain ones, the first with the
projection and the sectioned one with its caps the rest), pixel for pixel
the same pictures. The ray tracer logs the scene's allocations and submits,
and `open_big_assembly_smoke` holds a 600-placement still to a handful of
each.

**Descriptor set** (`raygen.rgen`, `closesthit.rchit`): 0 TLAS, 1 `rgba32f`
accumulation image, 2 camera/light UBO, 3 `GeometryInfo[]` SSBO, 4
`RTMaterial[]` SSBO, 5-7 the IBL irradiance / prefilter / BRDF maps (shared
with the raster viewport, so the two agree on lighting), 8 the full-resolution
environment, 9 the `rgba32ui` outline G-buffer, 10 the table environment
directions are drawn from. The payload, the uniform block and what the stages
share are `src/shaders/still.glsl`, which all five include. Closest-hit reaches each
body's vertex and index data through `GL_EXT_buffer_reference2` addresses in
`GeometryInfo[gl_InstanceCustomIndexEXT]`, so there are no descriptor arrays;
`std430` float/uint references with stride 4 match the 6-float `Vertex3D`.
The shaders compile with `glslc --target-env=vulkan1.2`. Push
constants: `sampleIndex`, `frameSeed`, `auxPass`, `auxRow0`, `auxHeight`.

**Shading.** Raygen jitters each camera ray (free anti-aliasing) and follows
the path; closest-hit shades each surface with the
[reflectance model](materials.md#the-reflectance-model) the viewport uses, by
the light it is given directly, and hands raygen the next ray.

**Random numbers.** A pixel's samples are spread evenly over each choice a
path makes (where in the pixel, where on the key, which way on) instead of
thrown at it: Sobol points, shuffled and scrambled by a hash of the pixel,
the seed and the choice (`nextPair` in `still.glsl`, Burley 2020). The same
seed gives the same file.

**The still is lit as the viewport is.** It takes the viewport's
[light rig](README.md#the-light-rig) for the same camera — key 40° to the
camera's left and 45° up, a fill 60° to the other side, a rim from behind —
and the environment turned the same way, so it stays off-axis from any
viewpoint and a still matches the screen it came from, Lock lights to model
included. The rig began as the still's own: the viewport's old world-fixed
key sat close to the home view direction, which flattened a traced still and
threw its shadow behind the model.

### Light between surfaces

`bounces` is how many times light may pass from one opaque surface to another
before it reaches the camera. It is what lights the inside of a box by its own
walls, and puts a red panel's colour on its neighbour. At every opaque surface
on a path:

- **the key light**, behind a shadow ray jittered over a 2° cone;
- **the environment**, twice: a direction drawn from the map in proportion to
  its light (`IBLPrecompute::BuildEnvTable`), behind a shadow ray, and the
  path's own next ray where it finds nothing in its way. The power heuristic
  weighs the two, so the light is counted once and each kind of surface gets
  the way that suits it. The first surface draws eight directions and sends
  the shadow ray along one, picked by what each would bring
  ([below](#noise-on-satin-metal));
- **the next ray**, drawn from the reflectance model (`brdf_sample`), for the
  light other surfaces send.

What follows from the picture this has to be:

- **Fill and rim** light only the surface the camera sees, unshadowed, as in
  the viewport. They stand for no light in the scene, and further along a path
  they would light closed rooms from nowhere.
- **A path that has left a surface sees the lighting environment**, never the
  studio sweep, and the ground plane is not there for it
  (`RTInstanceMask`): the ground only shows the camera the shadow and the
  contact darkening. Its AO ray reaches eight times as far as a surface's, a
  tenth of the scene's diagonal: a car's floor stands 40 mm over the ground,
  about a surface's whole reach, and four rays in five missed it.
- **Glass** does not count as a bounce; a path crosses up to eight of its
  surfaces besides. The light sampled at a surface reaches it straight through
  glass, tinted, so there are no caustics.
- **Termination**: past the last bounce the path asks only whether the
  environment is there; from the third surface on, a path that carries little
  light ends at random and the survivors make up for it.
- **Two biases, for the noise.** What a surface sees by way of a wide lobe is
  taken no sharper than that lobe, up to a roughness of 0.5; and a sample's
  light from past the first surface is clamped at a luminance of 4, twice what
  a white wall square to the key shows. Without them the key off a polished
  rod is white specks on dark carbon at 512 samples. A surface seen directly
  or in a mirror keeps its polish.
- **Every ray leaves its surface by more than a float's rounding** at that
  distance from the origin, 1e-3 + 1e-6 of the largest coordinate
  (`surfaceEps`; glass twice that): the paths, the shadow and AO rays and the
  ground's. At a fixed 0.001 mm the ground 20 m out met itself, and came out
  speckled and 7% too dark; glass at a fixed 0.002 speckled at 40 m.
- **Rays leave the smooth surface** the vertex normals describe, not the flat
  triangle (Hanika's shadow-terminator offset), so a coarse cylinder does not
  shade itself in bands.

An enclosed place comes out darker than without bounces: a watch movement
behind its window, a wheel well. Without them the environment lights it as if
nothing stood round it.

### Noise on satin metal

Satin and brushed metal is the hard case. Its lobe is wide enough to take in a
lamp and dark wall together, and narrow enough that a direction drawn from the
whole map seldom falls in it, so neither way of finding the light finds it
often: a shaded steel watch case was still grainy at 512 samples. It was noise
and not a pattern: it halved with every four times the samples, at any
anisotropy (brushing at 0.5 makes it about 1.7 times as strong), and
`bounces: 0` had none because it reads a map blurred beforehand. Two things take it down, and both are needed:

- the first surface weighs **eight directions** (`kEnvDraws`) and traces one,
  which costs reads and no rays;
- the directions come from the map's **cumulative shares**, not from an alias
  table. The sampler's numbers are spread evenly over the unit square, and
  this carries them to directions spread evenly over the light; an alias
  table's jumps throw that away. With eight draws it is worth a halving of
  the noise, with one next to nothing.

Noise on the watch's case seen from below, in 8-bit levels (each pixel
against the mean of the 5x5 round it):

| samples | one draw | eight |
|---|---|---|
| 64 | 22 | 7.9 |
| 512 (default) | 7.0 | 2.0 |
| 4096 | 1.7 | - |

The trace costs more for it, at 1280x720 and 512 samples on an RTX 4060 Laptop:
0.98 s for 0.73 on that view of the watch, 1.45 for 1.15 on the chess set, 2.08
for 1.85 on the Formula Student car, whose noise is mostly elsewhere.

The lobe itself is sampled as closely as it can be (its visible normals, the
brushed one's too), so there is nothing to gain there.

### Without bounces

`bounces: 0` is the cheap traced picture: the key behind its shadow ray, fill
and rim, split-sum IBL, and one cosine-weighted AO ray of a short reach that
darkens it. Near-mirror surfaces (roughness below 0.15) blend in the
full-resolution environment for crisp reflections; nothing reflects another
part. It is a hit shader of its own, compiled from the same file without
`STILL_PATHS`, and raygen picks one of the two by the shader binding table's
record offset, so it pays nothing for the paths. A script that renders
hundreds of stills passes it: it is also much less noisy at few samples.

### Cost

The Formula Student car (4245 bodies), 1280x720, 64 samples, RTX 4060 Laptop,
medians of 7 stills in ms:

| `bounces` | the car, three-quarter: trace / still | its front wheel: trace / still |
|---|---|---|
| 0 | 111 / 307 | 179 / 397 |
| 1 | 240 / 435 | 431 / 645 |
| 3 (default) | 257 / 452 | 474 / 696 |
| 16 | 265 / 464 | 496 / 716 |

The default costs over twice the trace of `bounces: 0`, and the trace grows
with the samples while the rest of a still does not: at the default 512
samples it is most of the time. More than 3 bounces hardly costs more, since
few paths live that long, and hardly shows, except inside white enclosures.
`render/still/<fixture>` in
[the workloads](../performance/README.md#the-workloads) keeps the history.

### Backdrops

What the camera sees where it sees no geometry, and what lights the model:

- **`studio`** (the default) — a neutral vertical sweep (`studioBackdrop()`
  in `miss.rmiss` and `closesthit.rchit`); the studio HDRI still lights the
  model and fills its reflections, but is not the picture (a low-resolution
  photograph stretched behind a model has no scale relationship with it).
- **`environment`** — the studio HDRI itself.
- **`sky`** — a procedural outdoor sky that backs the still AND lights it
  ([the sky](#the-sky)).

`RTStillDesc::backdrop` (`StillBackdrop`) carries the choice; the shaders
only need to know whether to draw the sweep (`params.w`), because
`environment` and `sky` both show the environment the bound maps were built
from.

### The sky

`IBLPrecompute::GenerateSky` (`src/render/IBL.cpp`) draws a 1024x512
equirectangular image in the HDRI's own convention: a zenith-to-horizon
gradient (deep blue overhead, pale haze at the horizon), a dry grey-brown
ground below a thin haze band, and a sun disc (drawn 1.5° across, larger than
the real sun's half degree so it survives the map's third of a degree a
pixel) with a glow around it. A low sun dims the sky and the ground. It is
deterministic: the same sun gives the same pixels.

`IBLPrecompute::BuildFromImage` convolves it exactly as the HDRI is
convolved (irradiance, prefilter chain, BRDF LUT), so the sky lights the
model through the same split-sum IBL. `SkyEnvironment` (`app/GpuOwners.cpp`), reached
as `AppState::skyEnvironment`, builds those maps for the sun's elevation
with the sun at azimuth 0 the first time a sky still asks, and keeps them
for the next still with the same elevation (rounded to a tenth of a degree,
which the pixels then use too); another elevation replaces them. The sky is
symmetric about the sun's vertical plane, so the still turns these maps to
its sun's azimuth (below) rather than building a sky per azimuth: a sun that
follows the camera, as the default one does, builds nothing when the camera
moves (it did, 0.3-0.4 s a moved camera). Unlike the HDRI's, the sky's
convolution is not cached on disk: it takes about 0.2 s, and a file per
elevation would only pile up.

In a sky still the rig changes in two ways (`MakeStillDesc`): the **key
light is the sun** — its direction, with the soft shadow it already casts —
so the shadow falls away from the disc in the backdrop; and the environment
does **not** turn with the camera, since a sky belongs to the world:
`envRotation` is only the turn about Z that brings the maps' sun round to
the still's azimuth. Fill and rim stay as the rig places them. The
disc and its glow are moderate on purpose: the key is the sun's direct light,
so the sky only has to give the IBL its bright side.

The sun's **elevation** defaults to 40°, a fixed value: an angle is not a
model-scale quantity, and a mid-morning sun gives short shadows that still
model the form. Its **azimuth** defaults to the bearing of the studio key
for this camera (Lock lights to model included) — over the viewer's left
shoulder, so the side being looked at is lit. The reply's `sun` reports both.
A sun that stays put in the world while the camera moves (a video) is a
`sun_azimuth_deg` given with every still.

The GUI dialog offers studio and environment; the sky is the RPC's for now.
Underlays are not traced: a path still shows none of them, `show_always` or
not (a quick still does, [quick mode](#quick-mode)).

**Ground.** The shadow catcher is a large quad just under the scene's
bounds, flagged `RT_GEOM_SHADOW_CATCHER` in `GeometryInfo.flags`; it shows
the backdrop darkened by key-light shadow and contact AO, so parts are
grounded without a visible floor. It is opaque from both sides, so it is left
out when the camera is below it.

**Glass** is traced as a path: raygen loops up to 8 segments, and
closest-hit hands each continuation back instead of tracing it, so path
length does not add recursion depth. Shadow and AO rays pass through glass
tinted. See [materials.md#glass](materials.md#glass).

## Quick mode

`AppState::captureRaster` (a `RasterStill` request) is installed by
`main.cpp` in both the windowed and the `--headless` loop (which starts the
renderer first) — a capability
only `main.cpp` can provide, reachable from `ui/` and `remote/`.
`CaptureRasterStill`:

1. points the scene renderers' viewport and the SSAO targets at k·W x k·H,
   projects the camera at W/H, and sets the wireframe to k x the line
   weight (or draws no edges, with `outlines: false`);
2. clears the selection and hover tints, and settles the silhouettes;
3. records the prepasses and **only the mesh, field, underlay and outline
   renderers** (no sketch or CAM stock) into `CaptureScreenshot`'s own
   attachments (`RecordModel`). The underlay renderer is handed only the
   reference images marked `show_always`
   ([sketching](../sketching/README.md#reference-images-underlays)), by
   `ui::SyncUnderlays` in `AimRenderersAt` — never the edited sketch's own,
   since a capture draws no sketch. That call is also what fills the
   renderer headless, where no frame loop runs. A motion video's frames
   take the same path;
4. restores every size it changed, so the next frame is the frame it would
   have been.

`supersample` k (1-4, default 2) renders k times wider and taller, on top of
the pipelines' MSAA, and `DownsampleToPng` (`render/Screenshot.cpp`) averages
it down, with an optional progress and cancel flag. k is lowered, with a note
in the reply, if k·W passes the device's image or framebuffer limit. The
background is the viewport's, or the sky ([outdoors](#outdoors)).

### Outdoors

`backdrop: "sky"` in quick mode draws the path tracer's sky behind the model
and lights the model with it, through the viewport's own renderers
(`CaptureRasterStill`, `BeginOutdoorStill` in `app/main.cpp`):

- **The light.** As a sky path still: the key light IS the sun, at 1.5 times
  the studio key, the IBL bindings point at the sky's maps
  (`SkyEnvironment`, `MeshRenderer::RebindIBL`) turned to the sun's azimuth,
  and fill and rim stay where the rig puts them
  (`MeshRenderer::SetStillLighting`; the shadow map reads its key from the
  same `Rig`). Given `sun_azimuth_deg`, the sun stands still in the world, so
  a moving camera does not move the light; left out it stands where the
  studio key stands for this camera, as in a path sky still. The reply
  carries the `sun` used and the `backdrop`.
- **The sky behind.** The capture clears to transparent black, so its alpha
  is how much of each pixel the model covers; every pixel not wholly covered
  takes the sky along its ray for the rest (`CompositeSky`), the radiance
  `IBLPrecompute::SkyRadiance` gives -- the function `GenerateSky` fills the
  path tracer's map with -- through the [tone curve](README.md#tone-mapping),
  before the average down. An edge half on the model is half sky, as the
  MSAA resolve made it. For the alpha to be coverage, the blended pipelines
  (ghost and glass, outlines, underlays) blend alpha "over" (destination
  factor `ONE_MINUS_SRC_ALPHA`); no colour depends on alpha, and the
  viewport clears it to 1, so nothing on screen changes.
- **The ground.** `ground: true` adds a matte quad to the mesh renderer for
  the capture: just under the scene's casters, ten diagonals out each way
  as the path tracer's catcher, coloured as the sky's own ground under this
  sun. It takes the shadow map and the AO; past its edge the sky's ground
  shows.
- **The shadow map round the target.** With either, the capture's
  `SceneView::shadowFocus` is the camera's target and 1.5 times its
  distance from the eye, and `ShadowRenderer` cuts the map's lateral extent
  down to that box in light space (the depth range stays the whole scene's,
  so whatever stands between the sun and the focus still casts). On the
  Formula Student car over a 100 m track the map went from 5-7 cm texels to
  about 1.7; a model inside the box is fitted as before. The viewport, and a
  quick still with neither, are unchanged.

The studio sweep and the HDRI as a background stay the path tracer's.
When the sky's maps cannot be built the still fails, saying so, rather
than come back lit by the studio.

### The PNG encoder

Every PNG the app writes -- a still in either mode, a screenshot, a contact
sheet, a video's frames -- goes through `png::Encode`
(`render/PngEncode.h`). stb_image_write's encoder was half of a quick
still: 139 ms of a 250 ms 1280x720 `render_still` of the FS car, on one
thread, in a deflate written to be small rather than fast (a fixed Huffman
code, a stretchy-buffer hash chain per bucket). The replacement cuts the
image into bands of about 256 KB of rows; each band is filtered (per row,
the filter whose bytes sum smallest as signed, as libpng and stb choose)
and deflated -- greedy matching over a 3-byte hash, eight candidates, a
dynamic Huffman block -- on its own core, and ends in a sync flush (an
empty stored block), so the bands' streams join into one zlib stream,
written as one IDAT chunk per band. The bands' Adler-32 sums are joined
afterwards (`AdlerCombine`).

On that frame it is 13 ms on all cores (44 ms of CPU) against stb's 128,
and the file is 19% smaller (431 KB against 532); a 1600x1000 car still
went from 288 ms to 20 and 1.19 MB to 0.88. The quick still itself went
from 250-370 ms to 120-140. The bands depend only on the image's size,
never on the thread count, so the same pixels always give the same file
(`tests/test_png_encode.cpp`, which also holds its CPU to under 0.6 of
stb's on one core). The file is not stb's, though the pixels are: a check
that pins a render compares decoded pixels
(`tests/render_pixel_smoke.py`). stb_image_write stays in the build for the
ImGui test engine's captures and the 3MF writer's deflate.

### Lines in a quick still

A quick still's edges are the viewport's in **output** pixels at any k: as
wide (the line weight, default the 1 px the viewport draws) and as dark.
They are the outline renderer's geometry, rasterized as lines, so they stay
straight; nothing is found in the image. Two things make that hold:

- **Width.** The wireframe pipeline takes its line width per draw
  (`VK_DYNAMIC_STATE_LINE_WIDTH`, `OutlineSettings::rasterLineWidth`): 1 in
  the viewport, k x the line weight in a capture k times larger, so the
  average down is the line weight. `app/GpuOwners.cpp` enables the device's
  `wideLines` feature wherever it has one. A width past the device's widest
  line is clamped, with a note in the reply; one below its narrowest is drawn
  that wide at the alpha of the coverage the thinner line would have had.
- **The average.** `DownsampleRgb` averages the *encoded* values, the space
  the viewport's own MSAA resolve averages in (its UNORM target holds what
  the shaders encoded), so the still's anti-aliasing is the viewport's
  filter on a finer grid.

Both used to be wrong at once: lines were drawn 1 px wide at k times the
size (the scaled `lineWidth` was the traced still's pen, which the raster
pipeline never read), so they averaged down to 1/k of a pixel, and the
linear-light average took a further third off a dark line on a light face.
Across the edges of a light-grey block, a line's darkness against the face
was a third of the viewport's at 2x and a ninth at 4x. Measured now as what
the lines take off the same picture drawn without them, it is within 2%
(peak) and 5% (summed across the line) of the viewport's at 2x and 4x, on
an RTX 4060, Intel Arc and llvmpipe.

## Motion blur

`sub_frames` makes one picture of a scene moving while a shutter is open:
the mean, in linear light, of the scene at moments evenly spaced over it.

```
render_still {
  mode: "quick", backdrop: "sky", width: 1280, height: 720, path: "f.png",
  sub_frames: [{pose:   {occurrences, mates, spins, routes},
                camera: {eye, target, up, direction, distance}}, ...] }
```

`pose` is what [`set_display_pose`](../assemblies/README.md#display-poses)
takes and `camera` what `set_camera` takes, moved from the camera as it
stands before the call. Every sub-frame gives a pose, or every one a camera,
or every one both. The answer adds `sub_frames`, their count, and `poses`,
what `set_display_pose` answers of each.

- **Nothing moves until all of it is checked.** Every pose is solved and
  every camera read (`ui::PrepareDisplayPose`, `CameraMoved`) before the
  first is shown, and a refusal names the sub-frame: an empty list or more
  than 256, an unknown key, occurrence or mate, `routes: "solving"` (it
  draws a run when it lands, and a still is drawn once), `fit` beside
  `sub_frames`.
- **The document is not touched**: a sub-frame is a display pose. The pose
  shown before the call and the camera are put back when `ui::Shutter`
  (`src/ui/Shutter.h`) goes, also after a render that failed.
- A sky's sun that nobody placed stands where the middle sub-frame's camera
  puts it, the same for all of them.

What is averaged differs by mode:

- **path**: the scene's own light, before the tone curve. The still's
  accumulation goes on from one stand of the scene to the next
  (`RayTracingRenderer::MoveStill`), so `samples` is shared out over the
  sub-frames, rounded up to a multiple of their count (the answer's
  `samples` says how many were taken). A blurred still costs one still's
  tracing plus a scene and an outline pass a sub-frame. Outlines are the
  mean of each stand's coverage, mixed in after the tone curve.
- **quick**: the light the screen shows, after the tone curve, since that is
  what the raster shaders write (`render/LinearMean.h`: sRGB decoded, a float
  mean, encoded once). This is what averaging finished PNGs in linear light
  gives. A highlight brighter than white was clipped before the mean, so its
  streak is dimmer than the traced still's.

Averaging the PNGs' encoded bytes instead is neither, and darkens a smear of
bright on dark: half white and half black is 188, not 128.

A quick blur sends its sub-frames through one `render::FrameStream`
(`CaptureShutter`, `src/app/main.cpp`): the targets are made once, and the
GPU draws one sub-frame while the next is posed and recorded. A film keeps
one `set_display_pose` shown over its frames: putting back no pose at all
draws the document's own again.

Measured on the Formula Student car among 71 cones (4678 bodies), 1280x720
at 2x under the sky, RTX 4060 Laptop, five consecutive film frames of 16
sub-frames each: 0.92 s a frame in one call, against 2.2 s for a pose, a
camera and a still a sub-frame and 1.0 s more for the client's averaging.
What is left is mostly the CPU recording 4678 bodies' draws, so
`supersample` moves it little. Traced, one frame of 8 sub-frames at 64
samples, repeated: 2.2 s against 4.3 s, of which the 8 outline passes are 1.4 s (`outlines: false`
saves them); the client's eight stills took 8 x 64 samples for it.

## Outlines on a traced still

A traced still finds its edges as discontinuities in a primary-ray G-buffer
(body id, face normal — binding 9), and averages the edge mask into coverage,
so lines are anti-aliased at any resolution:

- The G-buffer is traced **4x4 per output pixel, in strips of rows**: raygen
  takes a row offset and the aux height, and a strip holds at most 4 M
  texels (64 MB), so memory does not depend on the still's size. The scale
  drops below 4 only if 4·width passes the device's largest image.
- Each strip carries a **halo** of rows above and below — as many as the edge
  test and the line-width dilation reach — so a seam computes exactly what a
  whole-image pass would.
- The edge test, dilation and block average are a pure function,
  `render/StillOutlines.{h,cpp}` (CPU, in `designer_core`). The dilation
  radius comes from the line width in aux pixels, so a 1 px line is about
  1 px at any scale.
- The G-buffer is written from the first hit only, so glass does not add
  edges behind it.
- The edge test reads each strip where it was read back, a band of rows to
  a core, and so does the tone curve after it: unpacked into arrays of
  their own and run on one core, the two were 0.45 s of a 1280x720 still.

The still's radiance and G-buffer readbacks use host-cached memory
(`vkutil::CreateReadbackBuffer`), as screenshots do.

## Measuring noise

`tools/still-noise.py` puts a number on a traced still's noise, so a change to
a clamp, to the sampling or to a denoiser is judged by a figure:

    tools/nix-run 'python3 tools/still-noise.py'                  # this build
    tools/nix-run 'python3 tools/still-noise.py --against OTHER'  # two builds

It renders one view of a small scene (matte walls, a polished steel cylinder,
a glossy ball; `--project` takes a project instead) and compares each still
with a **reference** of the same view by the same build at 16384 samples and
other seeds. It reads the light itself (`linear_path`: the mean radiance, a
float PFM), since a PNG has been through the tone curve, which cuts a speck
off at white. Each figure is an error in luminance as a percentage of the
reference's mean:

- **rms** over the whole picture; **bright**, the same over its brightest
  tenth, where clamps and highlights show; **speck**, the error one pixel in a
  thousand exceeds, which a mean hides.
- **At equal samples** (`--samples`, 16, 64 and 256): is a sample better?
- **At equal time** (`--seconds`, 1): as many samples as fit in the time are
  rendered and measured. A sampler that halves the error and triples the cost
  wins the first row and loses this one. The time is the whole call's, as the
  caller waits it, and is only worth reading on a quiet machine (it says when
  the machine is busy).

640x400 on an RTX 4060 Laptop, about 20 seconds in all:

| samples | seconds | rms % | bright % | speck % |
|---|---|---|---|---|
| 16 | 0.05 | 12.6 | 17.7 | 74 |
| 64 | 0.09 | 6.1 | 8.6 | 34 |
| 256 | 0.30 | 3.0 | 4.2 | 17 |
| 898, as many as fit in 1 s | 1.01 | 1.6 | 2.3 | 9 |
| the reference itself, 16384 | | 0.4 | 0.5 | 2 |

What it does **not** show:

- **Bias.** The reference is made by the same build, so light a clamp takes
  away is missing from both and the error reads as zero. With `--against` the
  two builds' references are compared as well, and that line is the one to
  read first: less noise beside a darker converged picture is light lost. It
  still says only that they differ, not which is right;
  `render_furnace_smoke` is the check on the energy.
- **What an eye sees.** An even grain and a few blotches can have one rms, and
  noise in the dark is more visible than its share of the light. Look at the
  pictures too. A denoiser's smear is an error like any other here.
- **Other scenes.** It is one view, without glass or a sky; a change aimed at
  those needs a `--project` that has them. A backdrop without noise dilutes
  rms by its share of the frame, so figures compare between builds on one
  view, never between views.
- **Less than the reference's own noise**, which it prints and warns about
  when it is more than a third of an error measured.

## Tests

- `tests/render_quick_smoke.py` — on a `--headless` instance: a quick
  still of exactly the requested size, not one colour, in seconds; a
  path-tracer parameter in quick mode is refused naming it, as are bad
  `line_weight` and `outlines` values; the viewport's own screenshot is
  byte-identical before and after. Outdoors: a `backdrop: sky` still has
  sky at the top where the viewport's has its colour, `ground: false`
  changes the lower half, a given sun stays at its azimuth as the camera
  goes round while a derived one turns with it, the viewport is
  byte-identical after, and the studio and HDRI backdrops, an unknown one,
  a sun without the sky and an elevation outside (0, 90] are refused. Then the lines, on a light-grey block at
  the viewport's size and camera: a 1x still IS the viewport's screenshot,
  byte for byte, so its `outlines: false` twin is the viewport without lines;
  what the lines take off their bare twin at 2x and 4x is within 10% of the
  viewport's, `outlines: false` leaves no line, and `line_weight` 2 and 0.5
  draw heavier and lighter ones.
- `tests/render_blur_smoke.py` — `sub_frames`, quick, under the sky and
  traced: a scene that stands still is the plain still byte for byte; a moved
  block smears along its way and nowhere else; a part, a mate, the camera and
  a part with the camera blur into the mean of their stills; the document,
  undo, the pose shown and the camera are the same after a render, a refusal
  and a file that could not be written; each bad list is refused.
  `tests/test_linear_mean.cpp` — the mean itself.
- `tests/offscreen_smoke.py` — same seed, byte-identical traced PNG.
- `tests/render_still_reach_smoke.py`, `tests/render_glass_smoke.py` — skip
  (77) without ray tracing.
- `tests/render_furnace_smoke.py` — the energy. `debug_still_lighting` (only
  under `LOBOLE_ALLOW_DEBUG_CRASH=1`) gives every direction one radiance and
  turns the rig off: a white matte and a white glossy sphere come back at that
  radiance within 1% at 0, 1 and 16 bounces, a white metal at what its lobe
  alone reflects (0.914 at roughness 0.5, 0.311 at 1), and a white box's floor
  within 3% at 16 bounces. A lone matte block in the studio is as bright with
  a bounce as without, within 3%.
- `tests/render_bounce_smoke.py` — a white box's floor brightens with each
  bounce, less each time; red walls tint it; outlines and bytes hold still; a
  sectioned cavity is lit as the same half modelled; `bounces` refused out of
  range and in quick mode.
- `tests/still_noise_smoke.py` — `linear_path` is the PNG before the tone
  curve, the same file for the same seed, refused where it means nothing; and
  `tools/still-noise.py`'s error falls as the samples rise
  ([measuring noise](#measuring-noise)).
- `tests/render_lens_smoke.py` — a still through another
  [lens](README.md#the-lens).
- `tests/test_ibl.cpp` — the table draws each cell as often as it says.
- `tests/render_finish_smoke.py` — a brushed steel cylinder under the studio at
  64 samples has little noise against the same still at 4096.
- `tests/render_distance_smoke.py` — a car-sized wall from 20 and 40 m: a
  0.1 mm film covers it, the ground at its foot is darker than open ground in
  both modes, and the open ground of a path still is clean.
- `tests/render_sky_smoke.py` — a sky still of a block: the top of the frame
  is sky blue and the bottom ground, where the studio still of the same view
  is neither; the reply names the derived sun and an explicit one is used as
  given; an unknown backdrop is refused naming all three, a sun parameter
  without `sky` is refused in either mode, as is an elevation outside
  (0, 90]. Skips (77) without ray tracing.
- `tests/underlay_show_always_smoke.py` — a pure-red underlay with
  `show_always` is red in a quick still taken with no sketch in edit, and the
  same still without the flag has no red in it.
- `tests/test_still_outlines.cpp` — a diagonal boundary at 4x gives
  fractional coverage, a 1 px line covers about one pixel, and strip-by-strip
  coverage equals one whole-image pass.
- `tests/headless_smoke.py` — framing for a picture's aspect.
- The GUI test `render/modal_enabled_on_an_assembly` drives a quick render
  through the dialog to the file, with the Line weight slider disabled while
  Outlines is off and its value reaching the job.
