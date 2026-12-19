# Indirect light in the still, brushed metal and clear coat

## Problem

**The still has no indirect light.** `closesthit.rchit` shades every opaque
hit with the key light behind one cone-jittered shadow ray, unshadowed fill
and rim, split-sum IBL, and one cosine AO ray that only *darkens* the IBL
term (docs/rendering/still-render.md#the-path-tracer). Nothing lights a
surface from another surface: the inside of a white box is as dark as the
inside of a black one, a red panel puts no red on its neighbour, a wheel
well is black where it should be lit by the tyre and the floor. Only glass
continues a path (raygen's loop, docs/rendering/materials.md#in-the-still).

**The still's BRDF is not one BRDF.** The direct term is Blinn-Phong with a
fixed dielectric F0 of 0.04, while the viewport takes F0 from the material's
`reflectance`; the split-sum IBL multiplies by the grazing-boosted `F`, the
double count `mesh.frag` already fixed (its "S3 dark-dielectric fix" uses
`F0 * envBRDF.x + envBRDF.y`). A path tracer has to sample, evaluate and
weight light with the same function, so the shading has to become one
microfacet model before a bounce can be added — and the viewport should
share it, as it shares the procedural figure (`grain.glsl`,
docs/rendering/materials.md#surface-patterns), or the two drift.

**Two common finishes cannot be described.** A material is isotropic
metallic-roughness and nothing else
(docs/rendering/materials.md#appearance-override). Brushed or turned metal
(highlights drawn out across the brushing) and paint or resin under a clear
coat (a sharp reflection over a rough or dark base: car paint, a
carbon-fibre part) both read wrong, and no override can fix them.

## Shape of the fix

### 1. One BRDF, shared

`src/shaders/brdf.glsl`, `#include`d by `mesh.frag` and `closesthit.rchit`
(the `grain.glsl` rule: the function lives in one place):

- Base layer: Lambert diffuse weighted `(1 - F)(1 - metallic)`, plus a GGX
  specular lobe with height-correlated Smith G and Schlick F from
  `F0 = mix(reflectance, baseColor, metallic)`, scaled by the material's
  `specular` as today. Roughness is anisotropic (`alpha_t`, `alpha_b` from
  roughness² and anisotropy, Kulla–Conty's mapping; equal axes are exactly
  the isotropic lobe).
- Clear coat: an isotropic GGX lobe at IOR 1.5 (F0 0.04) with its own
  roughness, over the base. The base is attenuated by
  `(1 - w·Fc(N·V))(1 - w·Fc(N·L))`, reciprocal and never adding energy.
- `brdf_eval`, `brdf_sample` (cosine for diffuse, Heitz's visible-normal
  sampling for each GGX lobe, the lobe chosen by its Fresnel-weighted
  albedo estimate) and `brdf_pdf` for the same mixture, so next-event
  estimation and the continuation agree.

`mesh.frag`'s `calculateLight` and the still's `directLight` become
`brdf_eval` for the three lights. The still's IBL takes `F0` from
`reflectance` (`RTMaterial` gains it) and the S3 split-sum form. Highlights
change shape everywhere, so this step re-records the pixel baselines on
its own, deliberately (Verification).

### 2. Indirect bounces in the still

The loop that today carries glass carries every path:

- **Closest-hit** at an opaque hit returns what reaches the eye from light
  it can see directly and hands raygen the next ray: `brdf_sample` gives
  `nextDir`, `throughput = f·cos/pdf`, and the payload gains `lastPdf` and
  a `kFlagIndirect` bit (the payload is identical in raygen, closesthit,
  miss, shadow.rmiss and section.rahit, and changes in all five).
- **Next-event estimation at every opaque vertex**: the key light with its
  cone-jittered shadow ray, as now; and the environment, sampled by
  importance from a luminance CDF of the full-resolution map, both through
  `traceVisibility`, so glass still tints shadows and sections still cut
  them. The environment estimate and a BSDF-sampled ray that misses are
  combined by the power heuristic: `miss.rmiss` reads the CDF's pdf for the
  direction and weights by `lastPdf`. The key is not in the map, so it is
  NEE alone.
- **Fill and rim stay the viewport's, at the first hit only**, unshadowed
  as today: they are the rig's view-relative fill, not lights in the
  scene, and evaluated at later vertices they would light closed interiors
  from nowhere. The key's 0.5 weight and the rig's directions and colours
  are unchanged (docs/rendering/README.md#the-light-rig); the tone curve
  is unchanged (docs/rendering/README.md#tone-mapping).
- **What a bounce ray sees where it misses** is the lighting environment,
  never the studio sweep (`kFlagIndirect` implies today's
  `kFlagReflected`). The shadow catcher is a miss to a bounce ray: the
  ground stays invisible except for the shadow and contact darkening it
  shows the camera, as now (docs/rendering/still-render.md#backdrops).
- **Termination**: `bounces` caps opaque scattering events; glass segments
  keep their own cap of 8. Russian roulette from the third vertex on the
  throughput's luminance. Indirect contributions past the first vertex are
  clamped at a fixed luminance that the furnace test sits far below, so
  the clamp cannot bias it.
- **First hit only, unchanged**: the outline G-buffer (the aux launch
  returns before any continuation, and skips shading altogether), the
  procedural figure on every vertex, the per-triangle face looks.
- The near-mirror blend toward the full-resolution environment goes: a
  sampled GGX ray at low roughness reads the full map anyway.

`IBLPrecompute` (`src/render/IBL.cpp`) builds the environment's marginal
and conditional CDFs (sin θ-weighted luminance) beside the maps it already
builds, for the HDRI and for each sky, and the still binds them at 10.
Sampling happens in map space and turns back through `envRotation`'s
transpose, so a turned studio and a sky's azimuth are sampled where they
are seen.

**`bounces: 0` is today's estimator** with the new BRDF: direct, one AO ray,
split-sum IBL. It stays as the cheap traced picture for a script rendering
hundreds of frames. The raster **quick** mode is the viewport and is
untouched beyond step 1 (docs/rendering/still-render.md#quick-mode).

`render_still` gains `bounces` (0-16, default 3; outside that range or in
quick mode it is refused, as `samples` is), echoed in the reply;
`RTStillDesc::bounces` carries it and the raygen push constants take it.
The dialog's path section gets a Bounces slider (0-8, default 3), kept for
the session like its other choices.

### 3. Anisotropy and clear coat as look properties

**Data.** `CADMaterials::MaterialProperties` and `Appearance` (and so a
face's look) gain:

| field | meaning | range |
|---|---|---|
| `anisotropy` | how much the highlight stretches across the brushing | 0..1, 0 = isotropic |
| `brush` | `linear` \| `circular` | refused otherwise, naming both |
| `brush_axis` | the axis, in the body's own frame (Appearance only) | unit vector; default derived |
| `clearcoat` | the coat's weight | 0..1, 0 = none |
| `clearcoat_roughness` | the coat's roughness | 0..1 |

`set_appearance` takes them (body and face forms), `get_state` echoes them,
and no optional field still clears the override. The appearance is
serialized on the feature (`appearance`, `face_appearance`), so this is a
format change: `vNEXT`, `kVersionPending` raised, a golden
`tests/golden/vNEXT-appearance-finish.json` with its `.expect.json`, and a
row in docs/versioning/format.md#pending-changes. The fields stay out of
the chain hash, as the appearance does. Material rows are code, not
serialized.

**The brushing direction without UVs.** A tangent is derived in the
shader from the object-space position and two numbers per body, so no
vertex layout changes and both renderers compute the same thing:

- `CADMaterials::BrushAxis(extent)`, beside `PatternAxis` and called on the
  same untransformed extent: the body axis whose extent is farthest from
  the median of the three — a shaft's length, a disc's thickness, a plate's
  thickness — Z for a cube. `brush_axis` overrides it. The body's local
  bbox centre rides with it.
- `linear`: the tangent is the brushing direction projected into the
  surface, `T = normalize(a − N(N·a))`, with `a` the body's longest extent
  for a plate (the way a sheet is brushed) or `brush_axis`. Where the face
  is nearly perpendicular to `a` the anisotropy fades to zero rather than
  flipping direction.
- `circular`: `T = normalize(cross(a, p − c))` projected into the surface —
  circumferential on a turned cylinder, concentric rings on a spun or faced
  end. It fades to isotropic within a small radius of the axis.

**Viewport.** The mesh push constant is at the 128-byte floor
(docs/rendering/materials.md#surface-patterns), so a body with a finish gets
a row in a per-frame `Finish[]` storage buffer (anisotropy, brush mode,
axis, centre, coat weight, coat roughness), bound to the mesh pipeline
beside the IBL maps, and its index rides in `procMaterial.x` above the
pattern id (`pattern + 8·finish`; `grain.glsl` reads the pattern modulo 8).
Row 0 is "no finish" and skips the branch, so a body without one draws
exactly as it does after step 1. `mesh.frag` shades the three lights with
`brdf_eval`; its IBL bends the reflection vector toward the brushing
(Filament's anisotropic bent normal) and adds the coat's own prefiltered
lookup at its roughness with the base attenuated by the coat's Fresnel —
an approximation of what the still integrates, close enough that the two
read alike.

**Still.** `RTMaterial` grows from 80 to 112 bytes (reflectance, a finish
vec4 and the axis/centre vec4; the `static_assert`, closesthit's and
section.rahit's `Material` mirror it), filled in `RendererSync.cpp`'s
`rtMaterialOf`.

**Built-in rows.** A grade is what a shop orders; brushing is a finish, so
the aluminium grades stay isotropic and a brushed part is an appearance.
Two rows change because their usual look is the finish:
`stainless_steel` gets `anisotropy 0.5, linear` (sheet and tube are sold
brushed), and `carbon_fibre` gets `clearcoat 1.0, clearcoat_roughness 0.05`
over a rougher base, which is the resin-gloss-over-weave look its tuned
roughness was standing in for. Car paint is a colour with
`clearcoat 1, clearcoat_roughness ≈ 0.05` on whatever the panel is made of;
`chrome` needs neither.

### Cost

Measured on the Formula Student car (4245 bodies) at 1280x720, 64 samples,
where a still is 0.55 s today. The `Render: still … trace …` log line
(`RenderStillBlocking`) gives the trace term apart from scene, outlines and
file; the figure is the median of five stills on a quiet machine
(`tests/host_load.py`), the first discarded.

- `bounces: 0`: the trace term within 5% of today's.
- default (`bounces: 3`): the whole still under 1.2 s.

A `render/still/<fixture>` row in `tools/bench_workloads.py`, over the
existing render fixtures, keeps the history of both so a later change that
slows them shows up (docs/performance/README.md#the-workloads).

## Files

- `src/shaders/brdf.glsl` (new), `mesh.frag`, `closesthit.rchit`,
  `raygen.rgen`, `miss.rmiss`, `shadow.rmiss`, `section.rahit`,
  `grain.glsl` (the pattern modulo).
- `src/render/RayTracingRenderer.{h,cpp}` (`RTMaterial`, binding 10,
  `RTStillDesc::bounces`, push constants), `src/render/IBL.{h,cpp}` (the
  CDFs), `src/render/MeshRenderer.{h,cpp}` (the `Finish[]` buffer and the
  index).
- `src/cad/CADMaterials.{h,cpp}` (fields, `BrushMode` and its
  `*FromString`, `BrushAxis`, the two rows), `src/core/Feature.h`,
  `src/core/io/SerializeFeatures.cpp`,
  `src/core/io/SerializationInternal.h`, `src/ui/BodyAppearance.cpp`,
  `src/ui/RendererSync.cpp` (`rtMaterialOf`, `MakeStillDesc`, the mesh
  sync), `src/ui/Toolbar.cpp` (the dialog).
- `src/remote/RemoteDispatch.cpp` (`render_still`, `debug_still_lighting`),
  `src/remote/RemoteModeling.cpp` (`set_appearance`), their `MethodDoc`
  rows; `rpc.py` / `rpc-surface.json` remade.
- Docs on landing: docs/rendering/still-render.md (the path tracer, the
  parameter table, the dialog), docs/rendering/materials.md (a Finishes
  section; the still's shading), docs/rendering/README.md#lighting.

## Verification

- **Pixel baselines, re-recorded on purpose.** `tests/render_pixel_smoke.py`
  renders the raster viewport (`screenshot`), so step 1 moves it and steps 2
  and 3 must not: step 1 lands alone, with this GPU's baseline and CI's
  (`tools/ci-local.sh --pixel-record`) re-recorded and the before/after
  pair looked at; after it, the smoke passes unchanged through the finish
  and the bounce work, which proves row 0 draws as before.
- **White furnace.** `debug_still_lighting {environment: "uniform", value,
  lights: false}`, refused unless the app was started with
  `LOBOLE_ALLOW_DEBUG_CRASH=1` as `debug_fault` is, sets a constant
  environment and switches the key, fill, rim and studio sweep off for the
  next still. `tests/render_furnace_smoke.py`: a white diffuse sphere
  (albedo 1) at `bounces: 16` converges to the environment's value within
  1% over its pixels; a white rough metal, a brushed one and a coated one
  stay at or under it and above the single-scattering loss their roughness
  allows. The same sphere at `bounces: 0` is darker, which shows the
  fixture measures bounces.
- **Continuity.** A lone convex block lit by the studio: `bounces: 1` and
  `bounces: 0` agree in mean luminance over the block within 3%, since
  nothing on a convex body sees itself — this catches an environment
  sampled in the wrong frame or a pdf off by a factor.
- **A white box interior gets brighter.** `tests/render_bounce_smoke.py`:
  an open-topped white box seen from above; the floor's mean luminance
  rises from `bounces` 0 to 1 to 3, and 3 to 8 changes it less than 1 to 3
  did; the box's outside top face moves by under 5%. `bounces` out of range
  and in quick mode is refused. Outlines are byte-identical across
  `bounces`, and a sectioned box shows no light leaking through the cut.
  Same seed, same bytes (`tests/offscreen_smoke.py` keeps its check).
- **The finishes, in both renderers.** `tests/render_finish_smoke.py`: a flat
  plate brushed along its X then its Y: the key highlight's long axis
  turns by 90° between the two, in a `screenshot` and in a path still. A
  rough black block with a coat: its peak highlight is several times the
  uncoated block's in both. A `brush` of `"radial"` and a `clearcoat` of
  1.5 are refused naming what is accepted; the fields survive save and
  reload and undo. `tools/ctest -L materials`: `BrushAxis` picks a shaft's
  length, a disc's thickness and Z for a cube; the two changed rows carry
  their finish and no other row does.
- **Glass and sky unchanged in kind**: `render_glass_smoke.py`,
  `render_sky_smoke.py`, `render_light_rig_smoke.py` pass.
- **Timings** as under Cost, the numbers written into still-render.md's
  path-tracer section when it lands.

All the traced checks skip (77) without ray tracing, as the existing still
smokes do; llvmpipe cannot run them, so they run on the developer GPU and
nightly.
