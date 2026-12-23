# Rendering

How the viewport, screenshots and rendered stills are drawn. The raster
viewport is Vulkan 1.2 with 4x MSAA, PBR materials, image-based lighting, a
key-light shadow map and SSAO; stills come either from that raster path
("quick") or from a hardware path tracer.

Topic pages:

- [frame-pacing.md](frame-pacing.md) — frames in flight, the swapchain, the
  frame-time instrument and GPU timestamps, the idle throttle.
- [still-render.md](still-render.md) — `render_still`: the path tracer, quick
  mode, traced outlines, framing a still.
- [materials.md](materials.md) — materials, procedural surface patterns,
  appearance overrides, glass.
- [gpu-debugging.md](gpu-debugging.md) — validation layers versus a RenderDoc
  capture, and which answers which question.

## Where the code is

| what | where |
|---|---|
| Vulkan instance/device, the device ladder, swapchain, render pass, construction and teardown of every renderer (the owner table), the rebuild in place and its backstop | `src/app/GpuOwners.{h,cpp}` |
| frame loop (and its lost state), swapchain recreate, the `--headless` loop and its renderer's start (`gpuowners::EnsureStarted`), screenshot and quick-render capture | `src/app/main.cpp` |
| the ladder's order, the startup failure's words and native box, the restart | `src/app/StartupReport.{h,cpp}` |
| shared Vulkan helpers (`vkutil::CreateBuffer`, `CreateReadbackBuffer`, `LoadShaderModule`, single-time commands, allocation count) | `src/render/VulkanCommon.{h,cpp}` |
| the per-frame contract | `src/render/SceneRenderer.h` |
| scene renderers | `src/render/{Mesh,Outline,Field,Stock,Underlay,Sketch}Renderer.*` |
| prepasses | `src/render/ShadowRenderer.*`, `src/render/SSAORenderer.*` |
| IBL | `src/render/IBL.*` (CPU precompute, in `designer_core`), `src/render/IBLTextures.*` |
| path tracer | `src/render/RayTracingRenderer.*`, `src/shaders/{raygen.rgen,closesthit.rchit,miss.rmiss,shadow.rmiss,section.rahit}` |
| traced-still outlines | `src/render/StillOutlines.*` (pure CPU, in `designer_core`) |
| readback, PNG, supersample downsample | `src/render/Screenshot.*` |
| timing | `src/render/FrameTimer.h`, `src/render/GpuTimer.*`, `src/app/FramePacer.*`, `src/ui/PerfHud.*` |
| document → renderer projection | `src/ui/RendererSync.cpp` (`SyncDocumentRenderers`, `SyncAssemblyRenderers`, `SyncRenderersToDocument`, the still jobs) |
| picking | `src/cad/FaceSelector.*`, `src/ui/SelectionPipeline.cpp` |
| shaders | `src/shaders/*.{vert,frag,glsl}`, compiled by glslc at build time |

There is no `VulkanContext` object: the device, queue and pools are globals
defined in `app/GpuOwners.cpp` and declared in its header, which `main.cpp`
reads them through. Mesh and outline buffers are sub-allocated from pooled
blocks ([buffer memory](#buffer-memory)); every other buffer and image takes
its own `vkAllocateMemory`. The startup log prints the device's
`maxMemoryAllocationCount` beside the selected GPU because the Vulkan floor
for it is 4096.

## The device ladder

`app/GpuOwners.cpp` scores every physical device: discrete 2, integrated 1, other 0,
and -1 for a device that cannot present to the window (asked through a
throwaway surface, because `glfwGetPhysicalDevicePresentationSupport` can
answer yes for a device that then fails). `startup::DeviceLadder`
(`src/app/StartupReport.cpp`) orders the eligible ones into rungs: the one
the `gpu_device` preference names (by substring; Preferences,
`set_settings`) or else the best score, then the other hardware by score,
then the software devices (`VK_PHYSICAL_DEVICE_TYPE_CPU`: Mesa's lavapipe,
llvmpipe). Each rung is tried in turn: the owner table's rung rows,
`vkCreateDevice` and, in the window, its surface and swapchain
(`SetupVulkanWindow`). A rebuild after a loss puts the lost device on the
first rung and then the usual order (`DeviceLadder`'s `first`), since the
spec's lost state belongs to the logical device and the physical one is
usually fine. A rung that fails is logged with its
result (`Rendering: NVIDIA …: VK_ERROR_INITIALIZATION_FAILED at device
creation; trying the next device`), taken down, and the next tried; when no
rung holds, the window's start ends with exit code 3 and the report of
[When the renderer cannot start](../architecture.md#when-the-renderer-cannot-start),
and a `--headless` instance refuses the call that asked for pixels as
`no_renderer` and serves on ([starting the renderer when first
asked](#starting-the-renderer-when-first-asked)). The window never drops to
`--headless` by itself; the report offers it.

On a hybrid laptop (an Intel Arc iGPU beside an RTX 4060, the NVIDIA
driver and Mesa both installed) the automatic pick is the discrete GPU.
There is no environment variable for the device: a `--headless` instance
is pointed at another with `set_settings {gpu_device}` before its first
pixel call, and starts there (`set_settings {gpu_device: "Intel"}`, then
`renderer_start`, lands on the Arc). FEM and topology compute take the same
preference, so a topology study solves on the GPU that renders
(`study_status.solver` is `gpu: <device>`). Both GPUs draw the same
picture; the iGPU brings the renderer up faster and solves the same
topology study about four times slower.

Landing below the first rung is a **fallback**, and so are [the software
restart](#software-rendering-when-the-gpu-will-not) and a [skipped
device](#a-driver-that-crashed-at-start). Each is announced: a modal at the
first frame of every start while it lasts ("Rendering in software
(llvmpipe)", with what failed and how, and what to do about it), a lasting
notice at the right of the menu bar (`Software rendering` or `Fallback
renderer`, the reason and what to do in its tooltip; clicking it opens the
modal again), rows in Help ▸ About (`Fallback`, `Skipped`, `What to do`),
and `ping`'s `renderer` (`{device, type, software, driver, fallback,
reason, forced, restarted, skipped, ray_tracing, missing, lost,
lost_reason, rebuilds, last_rebuild}`, with `state` and `unavailable`
beside them: [starting the renderer when first
asked](#starting-the-renderer-when-first-asked)). What to do is
`startup::FallbackAdvice`, chosen by the failed step from the rows the
startup report's tips hold: the driver and the Vulkan loader by
distribution, 3D acceleration in a virtual machine, the loader variable
(`VK_ICD_FILENAMES`, `VK_DRIVER_FILES`, `VK_INSTANCE_LAYERS`, …) or the
implicit layer that was in the way when there was one, and
`LOBOLE_SOFTWARE_DRIVER=none` for a user who would rather have the
report. A
machine whose only usable device IS a software one (CI, a VM, a desktop on
Xvfb) is not a fallback: the menu bar says `Software rendering`, and there
is no modal. A preference that cannot be honoured is said in the log and in
Preferences, as before.

`LOBOLE_RENDERER=software` keeps only the software rungs and
`LOBOLE_RENDERER=hardware` only the others; `none` empties the ladder, so a
`--headless` instance refuses every pixel call naming the variable and
loads no driver, and the window refuses it at start (exit 2); any other
value is refused at start (exit 2), naming the three. The software rung is the host's own Mesa
— the same lavapipe the CI GUI suite runs on — except in the GUI AppImage,
which carries lavapipe of its own and adds it to the host's drivers
([packaging](../packaging/README.md#the-gui-appimage)); every other package
bundles none, so a machine without it, and every stock Windows system, ends
at the report.

### Software rendering when the GPU will not

The ladder's own software rung only helps when the failure is one a rung
catches and lavapipe is among the devices the loader lists. A broken
implicit layer or a stale `VK_ICD_FILENAMES` fails `vkCreateInstance`, or
leaves the loader listing nothing, above the ladder; a hardware device that
creates and presents but cannot build the mesh pipeline fails below it. So
the window's `EndStartup` (`src/app/main.cpp`) **restarts on software**
instead of reporting (`startup::ShouldRestartInSoftware`) when all of these hold:

- the step is one software rendering can cure (`startup::SoftwareCures`):
  "create the Vulkan instance", "find a graphics device", "create the
  graphics device", "open the window surface", "set up the swapchain",
  "initialise the mesh renderer" — not the windowing system, the window or
  the loader;
- this process is not itself the restart (no `--software-fallback`);
- `LOBOLE_RENDERER` is unset: `hardware` is the user saying no, and
  `software` was tried;
- the failure was not on a software device reached through a clean loader
  (`Failure::softwareTried` and `startup::LoaderIsClean`), which the restart
  would only repeat;
- `startup::FindSoftwareDriver()` finds a manifest: one whose
  `ICD.library_path` names `libvulkan_lvp`, searched where the loader looks
  (`$XDG_CONFIG_HOME/vulkan/icd.d`, `/etc/vulkan/icd.d`,
  `$XDG_DATA_HOME/vulkan/icd.d`, each of `$XDG_DATA_DIRS` and NixOS's
  `/run/opengl-driver/share/vulkan/icd.d`), then in the data directory's
  `vulkan/icd.d` (`startup::BundledDriverDir`, where the GUI AppImage
  carries its own), reading files and loading nothing. Linux only. `LOBOLE_SOFTWARE_DRIVER` overrides it: a manifest's
  path, or `none` for no restart; anything else is refused at start
  (exit 2).

It writes `<state>/renderer-fallback.json` (the failure, the manifest, the
build and the loader variables that were set), ends the session as a clean
exit does, and re-executes itself (`startup::Relaunch`: `execv`, the same
pid, so a launcher watching it keeps watching) with its arguments plus
`--software-fallback`, in an environment where `VK_DRIVER_FILES` and
`VK_ICD_FILENAMES` are that one manifest, `VK_ADD_DRIVER_FILES` is unset and
`VK_LOADER_LAYERS_DISABLE=~implicit~`. Only the window does it: a
`--headless` instance holds a document when its renderer starts, and an
`execv` would drop it, so its bring-up retries in the same process instead
([below](#starting-the-renderer-when-first-asked)). The restart keeps only the
software rungs, `renderer.restarted` is true, `reason` is the first start's
failure and `forced` is empty (nobody asked); `crash_reports` answers the
record as `renderer_fallback`. A `StartupError` in the restart goes to the
report, which leads with the first failure and says how software rendering
failed after it, and the record goes with it: two process starts, never a
loop. The app's own later restarts (safe mode's buttons, a lost device's)
drop the flag, so every fresh start tries the hardware first and a repaired
driver is picked up with nothing to reset; a start that is not the restart
and gets its renderer deletes an old record.

### A driver that crashed at start

A segfault in the loader or a driver is a crash, not a `StartupError`. So
before the instance and before each rung the start writes
`<state>/graphics-attempt.json` (the stage, `instance` or `device` with the
device's name and driver version, the build and the pid); it is removed at
the first frame (`--headless`: once its bring-up held), on a
`StartupError` and on a clean exit. A window's start, or a `--headless`
bring-up, that finds one left by a process that is gone knows where it
died:

- at `instance`: the window restarts on software as above, and a
  `--headless` bring-up goes straight to the software rung in process, the
  failure reading "The last start died while it created it";
- on a device: that device goes into `<state>/graphics.json`'s skip list
  under its name, driver version and this build, and the ladder leaves it
  out (`startup::Device::skipped`) until the driver or the build changes,
  or Preferences ▸ Performance ▸ **Try this device again**
  (`set_settings {gpu_retry: <device>}`, which refuses a device that is not
  skipped) takes it off and rebuilds onto it in place when it is now the
  first rung. `renderer.skipped` lists it, `{device, driver, why}`.

Neither file is read under `--gui-tests`, nor by a `--headless` instance
before something asks it for pixels. Safe mode counts
early deaths as before ([safe mode](../ui/settings.md#safe-mode)); the skip
list changes the device, safe mode the settings.

The path tracer runs only on hardware: lavapipe now offers the ray-tracing
extensions, but a path-traced still on the CPU is hours of a frozen-looking
app, so on a software device (and in safe mode) the RT renderer is not
built, and `render_still` and the Render dialog say why
(`ui::PathTracerRefusal`: "ray tracing is not available on llvmpipe, a
software device …"); quick stills work everywhere.

A renderer whose `Initialize` fails is **named**: it is dropped (every user
of its pointer checks for null, and `RegisterSceneRenderers` skips it), and
listed in `renderer.missing`, the `Renderers missing` menu-bar notice and
About. The mesh renderer is the picture, so its failure ends start-up like a
device that cannot be created — which the software restart (or a
`--headless` bring-up's retry) then tries to cure. The log line `Selected GPU: …` names the device either way.

## A lost device

`VK_ERROR_DEVICE_LOST` (a Windows TDR, a driver reset, an eGPU unplugged)
is a state, not an abort: `AppState::renderer.lost`, set by
`ui::MarkDeviceLost` alone -- from the frame loop's acquire, fence, submit
and present (`FrameOk`), from ImGui's own calls (`check_vk_result`), from a
failed swapchain recreate, and from every one-shot submit in the renderers,
which pass their results through `vkutil::NoteResult`
(`src/render/VulkanCommon.h`) and leave the loss for the loop to see
(`vkutil::DeviceLostSeen`). Nothing is recorded, submitted or presented
after it, and the next frame boundary [rebuilds the device in
place](#rebuilding-the-device). What follows here is the **backstop**, the
state a loss ends in when the rebuild cannot save it: the rebuild fails (no
rung holds, the mesh renderer will not start, it throws), or the device dies
again within 60 s of the last rebuild (`startup::JudgeLoss`). Then
`renderer.backstop`, and:

- nothing is recorded, submitted or presented, and no renderer is called
  (`ui::SyncRenderersToDocument` returns at once);
- the remote keeps serving, and a method flagged `NeedsRenderer` in its
  `MethodDoc` row (`screenshot`, `render_sheet`, `render_still`, `rt_build`,
  `select_face`, `orient_to_face`, `frame_stats`, the motion videos) — and
  any UI action, whose ImGui frame no longer runs — is refused with
  diagnostic code `device_lost`, before anything runs; everything else
  answers, edits included;
- the document is CPU state and intact, so every dirty document is
  autosaved at once, whatever the interval (or with autosave off), and a
  report folder is written for this session (`crash::ReportThisSession`,
  reason `graphics device lost: VK_ERROR_DEVICE_LOST at the frame fence; it
  was lost again 3 s after the last rebuild`, with the log tail and the
  autosave copies);
- the window shows a native box (`startup::Question`: zenity, kdialog or
  `MessageBoxW`, on its own process or thread so the remote goes on): what
  happened, that the work is saved, **Restart** or **Quit**. Restart
  re-executes the binary in place (`execv`; `CreateProcess` on Windows) with
  its arguments plus `--after-device-loss`, after letting go of the port and
  the session marker; the new start makes that report the crash notice,
  which reads "Loböle restarted after its graphics device stopped working"
  and offers Recover unsaved work. Under `LOBOLE_NO_DIALOG=1`, or with a
  terminal on stderr, there is no box: the message goes to stderr and the
  app serves on until its window is closed.

`--headless` has no window to restart: it saves the work, writes the
report, and serves on with every capture refused; `ping` says
`renderer.lost`. `VK_ERROR_SURFACE_LOST_KHR` is not a loss: the surface is
made again (`RebuildSurface`) and the swapchain rebuilt on it. A swapchain
recreate that fails (ImGui's errors are caught while it runs, instead of
aborting) is logged once and tried again every frame, nothing drawing
meanwhile. Any other negative result in the frame loop still aborts — a
crash report, with the result's name on stderr.

`debug_fault {kind: "device_lost"}` (with `LOBOLE_ALLOW_DEBUG_CRASH=1`)
marks the device lost as the frame loop would (`ui::InjectDeviceLoss`);
`LOBOLE_FAULT=rebuild` fails the rebuild's device creation on every rung.
`tests/device_loss_smoke.py` reaches the backstop both ways -- a second
loss inside the window, and the fault -- and checks the autosave, the
refusals, the report and the restart, windowed and `--headless`; and that a
`--headless` instance refuses the fault before anything has rendered, since
there is no device to lose.

## Rebuilding the device

The document is CPU state and survives a loss intact; only the Vulkan
objects are gone, and they are made again in place. The spec's [Lost
Device](https://registry.khronos.org/vulkan/specs/latest/html/vkspec.html#devsandqueues-lost-device)
section is what makes that sound: the lost state belongs to the logical
device; the commands that wait indefinitely return in finite time on it;
destroying objects and freeing memory remain valid; and `vkCreateDevice`
answering `VK_ERROR_DEVICE_LOST` means the physical device is lost too.

**One owner table.** The device and everything made on it are rows of
`kRows` in `src/app/GpuOwners.cpp`, `{name, mode, rung, create, destroy}` in
creation order: the logical device with its queue and pools; the window's
surface, swapchain, depth and MSAA images and depth render pass, or
`--headless`'s render pass; ImGui's backends; `IBLTextures`;
`ShadowRenderer`; `GpuTimer`; `SSAORenderer`; the six scene renderers;
`FaceSelector` (no Vulkan handle, but its pick data is keyed on mesh ids);
`RayTracingRenderer`; the sky's maps. `gpuowners::Build` walks it forward
-- the rung rows along [the device ladder](#the-device-ladder), then the
rest -- and `gpuowners::Teardown` walks back what was made; the start and
the exit are those two walks, and a rebuild is the two back to back, so the
rebuild path is the start path. The instance and its debug-report callback
stay unless the instance can no longer list a device, which remakes them.

ImGui's GLFW backend is in the same row as its Vulkan backend: the Vulkan
backend's `Shutdown` destroys every viewport's platform data, the main
viewport's GLFW window among them (`DestroyPlatformWindows`), so the two go
and come back together. The ImGui context, its windows, docking, the font
atlas's CPU data and the test engine are never touched. The test engine
restores a test's whole `ImGuiIO` when the test ends, backend pointers
included, so `gpuowners::KeepImGuiBackends` points them back at the current
backends before each frame records (a rebuild inside a GUI test or a remote
`ui_action` would otherwise draw through freed ones).

**Two triggers, and only two.** `RequestDeviceRebuild` is called with
`DeviceLost`, when `renderer.lost` is set, or `GpuPreference`, when the
`gpu_device` preference puts another device on the ladder's first rung.
Nothing else rebuilds: not a lost surface, not a failed swapchain recreate
(each retried, as above), not out-of-memory, a renderer that fails to
initialise, a slow frame or a watchdog stall.

**At a frame boundary**, `gpuowners::AtFrameBoundary`, called by the
windowed loop after the previous present and before `glfwPollEvents` and
`ImGui_ImplVulkan_NewFrame`, and by the `--headless` tick before its
requests (a no-op until its renderer is up, beyond clearing a failed
bring-up when `gpu_device` changes or `gpu_retry` asks). A loss seen inside a frame only sets the flag; that frame's ImGui
CPU side finishes and nothing is submitted. Remote requests wait in the
queue meanwhile (`RemoteServer::ProcessPending` holds it while
`renderer.lost` and not the backstop), so a caller never sees `device_lost`
from a loss that is being rebuilt. A minimised window, which cannot make a
swapchain, waits until it has an extent. The rebuild, in order, under the
watchdog label "rebuilding the graphics device":

1. the autosave flushed (`gpuowners::FlushAutosaveNow`);
2. a path-traced render in flight ended, "the graphics device was rebuilt;
   run it again" (`ui::EndRendersForRebuild`); a motion video ends itself on
   `renderer.rebuilds`; a quick still's encode, CAM and FEM jobs are CPU
   work and carry on;
3. the tessellation caches' assets released against the old renderers
   (`ui::ReleaseGpuProjection`; their CPU meshes stay, the next sync
   uploads them again) and every `AppState` pointer into the renderers
   nulled;
4. `vkDeviceWaitIdle`, its `VK_ERROR_DEVICE_LOST` expected and ignored (as
   every wait during teardown is: `g_CollectVkErrors`), and the table
   backward;
5. the physical devices enumerated again and the ladder walked, the lost
   device first for `DeviceLost`, the usual order for `GpuPreference`; the
   table forward; `ui::ForgetGpuProjection` (`state.gpu = {}` and the
   pointers of the new `RendererSet`, through the function the start uses);
   the renderers sized from the framebuffer (`Boundary::afterBuild`, which
   the start runs too); the outline mode carried over.

Landing below the first rung is announced as the start announces it: the
fallback modal again, the menu bar, About. `ping`'s `renderer` gains
`rebuilds` and `last_rebuild {reason, from, to, ms}`; the menu bar says
"Graphics device restarted" for 20 s; About lists the rebuilds. A recovered
loss writes its report under the reason `graphics device recovered`, which
the next start never offers as a recovery notice.

**Every belief about the GPU is forgotten.** The `AppState` fields that name
something a renderer holds are one struct, `AppState::GpuProjection gpu`:
`syncedDocumentVersion`, `documentMeshes`, the section caps, the topology
ghost and iso-surface, the fixtures, the geometry-delta overlay, the
fastener and bearing ghosts and their keys, the field overlay's hidden
bodies and key, the CAM stock's drawn revision and age and the cutter's
instance, the ray-traced scene's bounds. `ForgetGpuProjection` is
`state.gpu = {}`; the document is then projected again the way it always is
-- the windowed loop on its next frame, `--headless` lazily, because
`RenderMeshesCurrent` answers false. Underlay textures, the CAM stock mesh
and the FEM field are rebuilt from their CPU sources by the same stamps; the
render-quality targets (shadow-map size, SSAO tier) and the lights by the
per-frame code that applies them. `MeshRenderer` and `OutlineRenderer` start
their ids above every id an earlier renderer in the process handed out
(`s_idFloor`), so an id the gate below missed names nothing in the new
renderers -- a no-op, never an alias -- and a client that kept a
`bodies[].mesh` from before the rebuild reads `get_state` again.

**The backstop.** A rebuild that finds no rung, whose mesh renderer fails,
or that throws, and a second `DeviceLost` within 60 s of the last rebuild
(a device that dies again on its first frames), become [the lost
state](#a-lost-device). `LOBOLE_FAULT=rebuild` fails the rebuild's device
creation on every rung, so it is testable.

**The preference is a rebuild.** `gpu_device` is a Live setting
([settings](../ui/settings.md#the-gpu-choice)). A change rebuilds only when
the ladder's first rung differs from the device in use, and waits while a
path-traced render, a motion video or a test-engine capture holds the
device (`renderer.preferenceWaiting`; the Preferences row says "Switches
when the render finishes"). `set_settings {gpu_device}` holds its answer
(a parked request, `remote::ParkSettingsRequest`) until the boundary has
acted on it, and answers with `renderer` saying where it landed.

**The compute device is not the render device.** femgpu's `ComputeContext`
makes its own `VkDevice` per run and is outside the table: it never
triggers or waits for a render rebuild. Its losses are its own
([topopt](../topopt/README.md#the-gpu-solver)).

The gates, in `tests/test_conventions.cpp`: `RequestDeviceRebuild` has
exactly the two calls; `MarkDeviceLost` is called only beside a
`VK_ERROR_DEVICE_LOST` test or `DeviceLostSeen` (and from
`InjectDeviceLoss`, whose callers are `debug_fault` and the GUI tests);
every file that calls `vkCreate*`, `vkAllocate*` or `ImGui_ImplVulkan_*` is a
row's file or a named transient user (`Screenshot.cpp`, `FrameStream.cpp`
behind the one-slice `ViewportFrameCapture`, `VulkanCommon`'s helpers, and
`main.cpp`'s frame loop, which remakes the window row's swapchain in place);
every scene renderer has a row; and an instance, mesh-id or "drawn" field in
`AppState.h` outside `GpuProjection` fails. `src/femgpu/` is outside it by
name: its own instance and device.

## A frame

Per frame, in one command buffer:

1. **Shadow pass** (`ShadowRenderer`) — depth-only map from the key light.
2. **SSAO chain** (`SSAORenderer`) — depth+normal prepass, AO, blur, and in
   the half tier a depth-guided upsample.
3. **Main pass** — one render pass: MSAA colour + MSAA `D32_SFLOAT` depth,
   resolved into the swapchain image; the scene renderers in registry order,
   then ImGui in the same pass.

Steps 1-2 are `RecordScenePrepasses` (`main.cpp`), which the frame and every
screenshot path both call, so a capture has the same shadows and AO as the
viewport. They are handed the same [`SceneView`](#scene-renderers) the main
pass then draws (`RecordShadowPass(cb, mesh, view)`,
`RecordSSAOPasses(cb, frame, mesh, view)`), so their camera and section
planes are the main pass's by construction; the shadow-caster list comes
out of the `MeshRenderer`.

Every framebuffer shares one depth image and one MSAA colour image. That is
correct because frames execute in order on one queue, **provided the render
pass's external dependency says so**: its `srcStageMask` includes
`LATE_FRAGMENT_TESTS` and its `srcAccessMask` names the colour and depth
attachment writes, so a frame waits for the previous frame's depth store.

### Depth

The camera's depth is REVERSED: 1 at the near plane, 0 at the far one,
cleared to 0, nearer is greater. Float's dense range near 0 meets the
projection's 1/z fall-off, so a step of the `D32_SFLOAT` buffer is about
z x 2^-24 at any distance: 0.001 mm at 20 m. Standard depth, with the near
plane at a thousandth of the viewing distance and at most 5 mm, resolved
5 mm there and 19 mm at 40 m, and the 0.1 mm films on the race car's
bodywork were torn through by the panels under them.

`render/DepthConvention.h` holds the projection
(`camdepth::ReversedPerspective`, which `Camera` builds both of its matrices
with), the NDC depths of the near and far planes and the way back from a
sample to a distance; `render/DepthState.h` the compare ops, the clear value
and the sign of a bias toward the camera. Every pipeline, clear and
unprojection takes them from there, and `test_conventions.cpp` refuses a raw
one. The [shadow map](#shadows) is not the camera's depth and keeps the
standard convention. A pick ray is built from the projection's x and y scales
and the view, not by unprojecting two depths.

Two faces of different bodies in EXACTLY the same plane have no nearer one:
which shows is rounding, per triangle, as it was before.
`tests/render_distance_smoke.py` looks at a film from 20 and 40 m.

Frames in flight, the swapchain image count and present mode are on
[frame-pacing.md](frame-pacing.md).

## Scene renderers

`SceneRenderer` (`render/SceneRenderer.h`) is the per-frame contract:
`Render(cb, frameIndex, const SceneView&)` and `Shutdown()`. Six classes
implement it: `MeshRenderer`, `FieldRenderer`, `StockRenderer`,
`OutlineRenderer`, `UnderlayRenderer`, `SketchRenderer`. The prepasses
(`ShadowRenderer`, `SSAORenderer`) and the path tracer are not scene
renderers.

A `SceneView` is what one draw is for: the viewport rectangle (`x, y, w, h`
in framebuffer pixels — the dock between the panels, not the framebuffer),
the view and projection matrices, and the section planes. It is **passed,
never set**: no renderer holds a viewport, a camera or a cut between draws,
so none can draw with one left behind by another draw, and a render path
that does not build a view does not compile. `main.cpp` builds them —
`LiveSceneView` for the windowed frame and every capture of it (the remote
screenshot, the test engine's capture, `captureViewport`), the whole
1280x720 for `--headless`, and the capture's own size and aspect from
`AimRenderersAt` for a quick still or a motion video's frames — and each
block hands the same view to the prepasses and to every scene renderer:

```cpp
const SceneView view = LiveSceneView(wd->Width, wd->Height);
RecordScenePrepasses(cb, frame, view, &g_GpuTimer);
...
for (SceneRenderer* r : g_Scene)
  r->Render(cb, frame, view);
```

The outline renderer is the one with memory of the camera, on purpose: each
`Render` notes where its view puts the camera, and a move restarts the
silhouette settle clock. `SettleSilhouettes()` counts the next draw as
settled after it has noted its camera, which is what a capture asks for.

`app/GpuOwners.cpp` holds the two lists and nothing else enumerates
renderers:

- **`RegisterSceneRenderers()`** fills `g_Scene` **in draw order**: mesh,
  field, stock, outline, underlay, sketch. The order is content: the field
  and the stock stand in front of the mesh they replace, the outline goes
  over the solids it traces, reference images go under the sketch lines
  drawn on them. Every render block (the windowed frame, the windowed
  screenshot, the headless capture) loops over this list.
- **`kRows`**, [the owner table](#rebuilding-the-device): one row per
  renderer, its construction and its teardown, for both modes. The table is
  walked back before the device is destroyed, so no renderer outlives it;
  one that did crashed at exit.

A renderer whose row failed to initialise is null, named in
`renderer.missing`, and skipped.

**Adding a renderer**: derive from `SceneRenderer`, give it a row in
`kRows`, add it to `RegisterSceneRenderers` in draw order.
`tests/test_conventions.cpp` fails if a class deriving `: public
SceneRenderer` is missing from either. The gate exists because a renderer
missing from the render loop never draws, and one missing from teardown
crashes at exit, or outlives a rebuild holding the old device's handles.
(A renderer drawn full-window at the wrong scale and offset — invisible
under `--headless`, where the 3D viewport *is* the whole framebuffer — is
what the `SceneView` argument closed: it used to be a viewport set on each
renderer from a list, and the FEM field and the CAM stock each shipped
missing from it.)

The typed pointers in `AppState` (`meshRenderer`, `outlineRenderer`,
`fieldRenderer`, …) stay: the `ui/` layer uses them for content (`AddMesh`,
`SetInstanceGhost`, `SetStaticLines`, …). The registry owns the per-frame
contract only. `MeshRenderer` also has duties nothing else has (shadow
casters, AO/shadow-map rebinds, asset management).

## Meshes: assets and instances

`MeshRenderer` splits geometry from placement:

- **`MeshAsset`** — one tessellation: CPU vertex/index copies and one
  device-local buffer pair, uploaded once, reference-counted.
- **`MeshInstance`** — transform, `baseColor`, `materialParams`
  (metallic, roughness, specular, reflectance), `procParams` (surface
  pattern), selection and hover vertex ranges, `visible`, `ghost`.

`Vertex3D` is position + normal, 24 bytes; albedo is per instance, never per
vertex. Sketch and overlay geometry use `LineVertex3D {position, color}`.

Drawing is one `vkCmdDrawIndexed(instanceCount = 1)` per instance, rebinding
buffers only when the asset changes between consecutive instances. Everything
per instance rides a push constant:

```
mat4 model | uvec4 highlight | vec4 material | vec4 baseColor | vec4 procMaterial
```

**128 bytes — exactly the Vulkan-guaranteed `maxPushConstantsSize`.** There
is no room for another field: a new per-instance value must fit an existing
`vec4` or move to a buffer (the path tracer's id-indexed material SSBO is the
model). The block is summed by hand at the pipeline layout in
`MeshRenderer.cpp` and mirrored in `mesh.vert`; nothing asserts the two agree.

Global state — camera, lights, the section clip planes, shadow and AO
parameters — lives in the shared `UniformBufferObject`, which is std140-clean
by construction (mat4/vec4 members only; the float-then-vec4 padding trap is
documented in `OutlineRenderer.h`).

Selection and hover highlight use `gl_VertexIndex` ranges in `mesh.vert`
(selected `[x, y)` with a tint in the top bits of `y`, hovered `[z, w)`);
further selected ranges are extra sub-draws. This is why true GPU instancing
(`instanceCount > 1`) is not used: it would break the highlight ranges,
per-instance visibility and the per-instance push constant, for a
draw-call cost CAD-scale scenes do not have.

**Ghosts** (in-context parts, transparent bodies, glass) draw in a second
pass through a pipeline with alpha blending and depth writes off, at the
instance's alpha. Ghosts are not sorted, and they are excluded from the
shadow-caster and SSAO-prepass sets.

### Instance ids

An instance's id (a `MeshRenderer` instance, an `OutlineRenderer` mesh)
counts up from the renderer's base ([rebuilding the
device](#rebuilding-the-device)) and is never handed out twice, so an id
kept past its instance's removal names nothing. The instances sit in a
`render::IdSlots` (`src/render/IdSlots.h`) in the order they were added,
which is the order they draw: a removal leaves a hole, and once the holes
outnumber the instances (past 4096) they are squeezed out, the order
kept; an id is found by a binary search over the ids. Before, every hole
stayed for the process's life -- a full resync removes every placement
and adds it again, so each new value of the FS car's steering rack left
4,000 mesh and 8,000 outline slots behind, which every frame's loops and
the draw cache's key walked (830,000 and 1.7 million after 200 values).
`tests/test_id_slots.cpp` holds it. Assets keep the plain slot scheme: a
sync replaces few.

### Buffer memory

Every mesh and outline asset is a vertex and an index buffer, and every
outline instance an index buffer per frame slot. Each is its own `VkBuffer`,
but none takes a `vkAllocateMemory` of its own: `vkutil::BufferPool`
(`render/VulkanCommon.h`) binds it at an offset in a large block (32 MB, one
list of blocks per memory type, a request past a quarter of a block in a
block of its own), and frees a block with its last range. Host-visible
blocks are mapped once, so an outline edge buffer is a pointer into one
(`PooledMemory::mapped`). `MeshRenderer` and `OutlineRenderer` each own a
pool, freed in `Shutdown` after their assets -- and so rebuilt with the
device.

An upload batch (`vkutil::StagingBatch`) stages through mapped,
host-visible chunks: the first the size of the first upload, each next one
twice the last up to 32 MB. One submit and one wait land the batch. The
renderers' batches take their chunks from a `vkutil::StagingArena`, which
keeps them from one batch to the next (up to 64 MB, the smallest freed
first): a big assembly lands a batch a frame, and allocating, mapping and
freeing each one's staging was 1.6 s of the FS car's 2.2 s landing; kept,
the landing is 0.3 s (`assembly/an_upload_batch_reuses_the_last_ones_staging`
holds a second batch to no allocation). A one-shot upload still allocates
its own.

The reason is cost, not a handle limit (no device here has one, see
`TotalDeviceAllocations`). An allocation is a trip into the driver's kernel
half, and its cost grows with how many are live: the first projection of
the Formula Student car (2009 placements of 317 part bodies) made 8376 of
them and spent 20 s of the main thread in system time, 10-22 s of wall.
Pooled it makes 20, in 1.2 s of which 0.8 s is the parallel tessellation.
The `Assembly synced` line counts a sync's allocations, and
`tests/open_big_assembly_smoke.py` holds a generated assembly of that shape
to a handful of them and to a main-thread CPU budget.

### The part render cache

A document edit rebuilds the renderers' view of the document
(`SyncDocumentRenderers` for a part tab, `SyncAssemblyRenderers` for an
assembly: remove every instance, re-add). What makes that cheap is
`AppState::partRenderCache` (`src/ui/TessellationCache.cpp`): per part as
drawn -- a `PartRenderKey` (slot id, configuration, material), stamped with
`PartStamp` (the document's `Version` mixed with its configurations'
revision, since editing a configuration moves no `Version`) -- it keeps its
bodies' `BodyTessellation`s from the cache below, which hold both renderer
assets (`MeshRenderer::RetainAsset` / `OutlineRenderer::RetainAsset`), so the
assets survive the instance teardown at the head of every resync. One asset serves
every occurrence of a part in one configuration and material. Parts a
tessellation job is still meshing are left out of a windowed resync and
added to the projection as they finish, without one
([assemblies](../assemblies/README.md#opening-a-big-assembly)).
Eviction is LRU against `kPartRenderCacheBudgetBytes` (256 MB,
`AppActionsInternal.h`) and never evicts what the current sync draws. A
visibility toggle is a full resync through this cache.

### The tessellation cache

Beneath it, `AppState::tessellationCache` keeps one tessellation per body
shape (`BodyTessellation`: the mesh, both renderer assets, the pick tree,
the outline's edges), shared by every part and tab that draws that shape.
Every tab's sync ends with `TrimTessellationCache`: past
`kTessellationCacheBudgetBytes` (256 MB) it drops
the cache's hold on the bodies least recently drawn, never one the sync
just drew nor one anything else still holds, and logs what it dropped. The
second rule is what keeps an assembly drawn: a part render cache hit places
its bodies without looking them up here, so to the trim they looked idle,
it released buffers still on screen, and the next sync's teardown freed
them -- after three syncs under the budget an unchanged assembly's parts
vanished from the viewport while a traced still, reading the host vertices,
still showed them. A hit now also stamps its bodies as used, so the LRU
order is the order they were drawn. An assembly tab's sync once returned
before the trim, so an assembly kept every shape it had drawn: posing the
FS car's steering rack re-meshes its route parts, and a video of it grew
85 MB a frame until its instance was killed at 8 GB
(`tests/tessellation_trim_smoke.py`, which sets the budget to a byte with
`LOBOLE_TEST_TESSELLATION_CACHE_BYTES`, then syncs an unchanged assembly
eight times and compares the pictures). The budget counts everything keeping an
entry keeps (`TessellationBytes`): on the host its mesh, edges, pick
geometry and tree, and the triangulation BRepMesh wrote onto the shape it
holds (`ShapeTriangulationBytes`, measured once with the entry, and larger
than the entry's own vertex array); and its two renderer assets as the
renderers hold them (`MeshRenderer::AssetBytes`,
`OutlineRenderer::AssetBytes`): the device buffers as the pool sized them,
and the outline asset's edge adjacency. Each entry is counted again
whenever what it holds changes (`Recount`: an asset made, the adjacency
handed to the outline asset). It once counted the device copy alone, and
the rest came to several times that: on the car each new pose of the rack
grew the app by the route tubes it re-meshed long after the cache read as
full (`test_faceselector.cpp`). Then it counted the host's copy too but
left out the adjacency once the outline asset took it, the shapes'
triangulations, and a third copy of every mesh the mesh renderer kept on
the host and read only to upload it -- which it no longer keeps
(`MeshAsset` holds counts). On the FS car the count said 912 MB where the
entries held 1234 MB and their shapes' triangulations more
(`assembly/tessellation_budget_counts_what_it_holds` checks the count
against the renderers' and the running total against a recount).

## Outlines

`OutlineRenderer` draws edges over the solids. The default mode (set in its row
of the owner table, `app/GpuOwners.cpp`) is WIREFRAME: static edges plus view-dependent silhouettes.

- **Static edges** — boundary edges (but not a [tangent](#tangent-edges)
  border between two faces) and feature edges (adjacent-face normal
  dot below 0.5, i.e. a dihedral over 60°) — come from
  `BuildEdgeAdjacency` in `render/OutlineEdges.{h,cpp}`, computed once per
  mesh at load. Internal edges of zero-area triangles are excluded.
- **Silhouettes** are reclassified from the precomputed adjacency (two flat
  passes: a facing test per triangle with the camera taken into mesh-local
  space, then a comparison per edge) — but only once the camera has been
  still for `OutlineSettings::silhouetteSettleMs` (120 ms of wall time).
  While the camera moves only static edges draw. `liveSilhouettes`
  reclassifies every frame instead. A settled view shows static edges plus
  silhouettes in one buffer.
- **Captures call `OutlineRenderer::SettleSilhouettes()` first**, so a
  screenshot taken right after a camera move still has its silhouettes.
- **Line width** is dynamic state, `OutlineSettings::rasterLineWidth`: 1 px
  in the viewport, k x the line weight in a quick still drawn k times larger
  ([still-render.md#lines-in-a-quick-still](still-render.md#lines-in-a-quick-still)).
  `lineWidth` is the traced still's pen, which the raster pass does not read.
- Edge index buffers are per frame slot, host-visible and written in place —
  no staging copy, no device wait during interaction — and created on demand
  per slot (`EnsureEdgeBuffer`), so unused slots cost nothing. They are
  ranges of the renderer's pooled, mapped blocks
  ([buffer memory](#buffer-memory)): one allocation each cost a windowed
  open of a 2009-placement assembly a 6.5 s stall on its first frames.

`tests/test_outline_edges.cpp` covers the adjacency and classification; a
hidden `[.outline-perf]` case is the benchmark.

### Tangent edges

A B-Rep face is tessellated on its own, so every border between two faces is
a boundary edge of the mesh, one on each side, and used to draw as a static
edge -- including a border nobody sees on the part: a bent tube swept along
arcs and straights showed a ring at every join, a fillet a line where it
runs out. `BuildEdgeAdjacency` is handed the vertex normals and pairs the
boundary edges that lie at the same place; where the normals agree across
the pair (within about 2.5 degrees, so the faces meet tangentially) the
border is a smooth edge instead -- drawn only where it is a silhouette --
as most CAD hides tangent edges. A border at an angle, however shallow,
stays. A traced still finds edges from its G-buffer's normals, which do not
break at a tangent border, so it never drew them. There is no option to
show them. `tests/test_outline_edges.cpp`, "A tangent border between faces
is not a static edge; a crease is".

### Outline adjacency is built with the mesh

`BuildEdgeAdjacency` is pure CPU over a mesh's positions and indices, so the
assembly sync's tessellation workers (`PrewarmTessellations` and the
tessellation job, `TessellationCache.cpp`) build it beside the mesh into
`CpuBody::adjacency`; the cache entry keeps it (`BodyTessellation::
outlineAdjacency`) until its first outline asset takes it
(`OutlineRenderer::CreateAsset(vertices, indices, adjacency)`). On the
Formula Student car it was about 0.17 s of the first frame's main thread
([assemblies](../assemblies/README.md#opening-a-big-assembly)). A part tab's
outline still builds it on first use.

## Lighting

- **Materials**: metallic-roughness PBR in `mesh.frag`, from per-body
  `CADMaterials` properties ([materials.md](materials.md)).
- **Three analytic directional lights** — key, fill, rim — placed by the
  [light rig](#the-light-rig), with their colour/intensity constants in
  `core/Conventions.h` (`conv::kKeyLight` & co., key intensity 1.8), written
  into the UBO by `MeshRenderer::Render`. They add at 0.5x on top of the IBL
  ambient: `ambient + 0.5 * (shadow * key + fill + rim)`. Only the key light
  is shadowed. A surface reflects them, and everything else, by one
  [reflectance model](materials.md#the-reflectance-model), the still's too.
- **IBL**: split-sum image-based lighting from a bundled studio HDRI,
  `assets/hdri/brown_photostudio_02_2k.hdr` (Poly Haven, CC0; the name is
  `RuntimePaths::kEnvironmentHdriFile`). `IBLPrecompute` runs on the CPU,
  multithreaded, and caches its result beside the HDR as `<hdr>.iblcache`:
  a 64x32 irradiance map, a 128x64 prefiltered specular map with 5 mips, and
  a 128² BRDF LUT (the reflectance model's own lobe, integrated), uploaded by `IBLTextures` as `R16G16B16A16_SFLOAT` /
  `R16G16_SFLOAT`. `IBLTextures::EnvironmentView()` is the full-resolution
  environment, and `EnvTable()` the table directions are drawn from it by,
  both used only by the path tracer. The viewport background is a
  solid clear colour from the theme, not the environment. The maps are
  sampled through the rig's `envRotation`, so the studio turns with the
  camera like the lights do.
  A path-traced still with `backdrop: sky` swaps in a second set of maps,
  built the same way from a procedural sky image and lit by its sun
  ([still-render.md#the-sky](still-render.md#the-sky)); so does a quick
  still with `backdrop: sky`, rebinding the mesh renderer's IBL to them for
  the capture (`MeshRenderer::RebindIBL`,
  [outdoors](still-render.md#outdoors)). The viewport always uses the
  studio HDRI.
- **Tone mapping**: one curve for every picture; see
  [tone mapping](#tone-mapping).
- **Anti-aliasing**: 4x MSAA over the whole main pass, resolved into the
  swapchain image; `GetMaxUsableSampleCount` falls back to 2x, then 1x, from
  the device's colour and depth sample-count limits. ImGui and the screenshot
  pass use the same count.

### The light rig

`core/LightRig.h` is the one derivation of where the lights stand.
`conv::StudioRig(view, locked)` takes the world-to-view matrix every renderer
is handed (`SceneView::view`) and returns the key, fill and rim directions
(toward each light), a roll for the shadow map, and the environment's
rotation. The mesh renderer (`MeshRenderer::Rig(view)`), the stock block in
the CAM simulation, the shadow map (which reads the key from the mesh
renderer, for the view the main pass draws) and the ray-traced still
(`MakeStillDesc`) all call it, and every screenshot and capture path
re-records those renderers, so a still or a screenshot is lit exactly as the
viewport is.

- **Camera-relative by default**, as a CAD viewport's headlight rig is: the
  key 40° to the camera's left and 45° up (screen up), the fill 60° to its
  right and 15° up, the rim behind and 55° up. Whatever side of a part you
  look at is lit as the front was from the front; the shadows move with the
  view. "Up" is the camera's own, so the rig is defined from every
  viewpoint, straight down the up axis included. Key on the left because the
  shadow then falls down and to the right, and a form lit from the upper
  left reads as convex.
- **The environment turns with it.** `envRotation` maps a world direction
  into the frame the HDRI is sampled in: the camera's frame expressed as the
  home view's. A face toward the viewer gets the irradiance and reflections
  it would facing the home camera, so the back of a part is not lit by
  whatever corner of the photo studio happens to sit behind it.
  Reflections stay put on screen as you orbit, as Blender's studio lighting
  does (its "World Space Lighting" off).
- **Lock lights to model** (Preferences > Appearance, `lock_lights_to_model`,
  Live) freezes the rig where the camera-relative one stands at the **home
  view** (`HomeViewBasis`, `Camera::DefaultIsometricPosition`), with the
  environment unrotated. Turning it on at the home view changes nothing on
  screen; it only stops the rig following the camera. `main.cpp` hands the
  flag to the mesh and stock renderers in `RecordScenePrepasses`, which the
  frame and every capture path run.

The world-fixed rig this replaced had the key 18.7° from the home view's
direction: a headlamp from there, and from the far side of a part only the
dim fill reached what you saw. The still had already swung its own rig off
the camera; that placement is now everyone's.

### Shadows

`ShadowRenderer` renders a `D32` depth map from the rig's key light,
1024² or 2048² (default 2048). No cascades: the orthographic frustum is
refitted every frame to the scene's bounds as seen from the key, which suits
compact CAD scenes; the fit is to the bbox's eight corners in light space,
so it is tight whatever direction the key comes from. The light view's roll
is the rig's `up`, which stands 45° off the key by construction (a fixed
axis is parallel to some key a camera can produce, and `lookAt` degenerates
there). The biases are relative to the fit — a slope-scaled depth bias in
the pipeline and a normal offset of 1.5 map texels — so they do not change
with the light's direction.
The shadow vertex shader applies the section clip discard (cut-away material
casts nothing) and draws only the opaque caster set (`GetShadowCasters`:
visible, non-ghost instances). `mesh.frag` samples it with 3x3 PCF; the
normal-offset bias (1.5 texels) is applied in `mesh.vert`. The map is
independent of the window and survives swapchain rebuilds.
A capture may narrow the fit: `SceneView::shadowFocus` (a point and a
half-size, 0 = off) cuts the map's lateral extent to that cube in light
space, the depth range left the whole scene's. Only an outdoor quick still
sets it, round its camera target, so a car on a 100 m track is not drawn
into 5 cm texels ([outdoors](still-render.md#outdoors)).

### SSAO

`SSAORenderer` records, before the main pass:

1. a non-MSAA **depth + view-space normal prepass** at full resolution, over
   the same opaque caster set as the shadow map, with the same clip discard;
2. **AO** into an `R8` target at half or full resolution: a 16-sample
   normal-oriented hemisphere, rotated by per-pixel interleaved gradient
   noise (a tiled noise pattern's blur residual reads as stripes on curved
   surfaces at half resolution; the old noise texture stays bound only to
   keep the descriptor layout), times the
   [contact term](#ao-at-a-distance);
3. a **depth-aware bilateral blur** that compares neighbours against the
   locally predicted depth plane (from depth derivatives), so sloped surfaces
   blur and silhouettes do not. The comparison is of LINEAR depth relative to
   the centre's, so it is as strict on a car at 40 m as on a 20 mm part: 1% of
   the distance keeps 55% of a neighbour's weight, 10% keeps 0.25%. On raw
   depth a surface 100 mm behind another at 1 m kept about 80%;
4. in the **half** tier, a **joint-bilateral upsample** (`ssao_upsample.frag`)
   into a full-resolution `R8` target, guided by the full-resolution prepass
   depth: each pixel blends the four surrounding half-res texels by bilinear
   weight times depth similarity, and takes the depth-nearest texel when all
   four lie across a depth edge. The upsample target exists in both tiers so
   the descriptor set stays valid across a tier change.

In the half tier a pixel centre lands exactly on the boundary between two
prepass depth texels, and depth is sampled NEAREST, so which texel it gets is
rounding. The Mesa and NVIDIA baselines show no sign of that; on Apple's GPU it
read as rectangular patches and stripes on steep flat faces. On macOS
`depth_texel.glsl` reads those centres a quarter texel over
(`LOBOLE_STABLE_DEPTH_TEXEL`). The define is off elsewhere, so the pixel gates'
baselines do not move.

`AOView()` is the upsample target in half mode and the blur target in full
mode; `mesh.frag` samples it by normalized UV and multiplies it into the
ambient/IBL term only (direct light is occluded by the shadow map). The AO
is sampled relative to the 3D viewport sub-rect, not the whole framebuffer.
Targets are recreated on swapchain rebuild. AO features narrower than about
two full-resolution pixels cannot be resolved by the half tier; `full` is
the reference. Where the kernel spans only a few pixels each sample's depth is
read at the nearest prepass pixel, and the error puts a faint self-occlusion on
OPEN faces; `render_ao_smoke` stages a 100 mm scene, where the kernel is
~13 px.

#### AO at a distance

The kernel's radius is 0.04 of the scene's diagonal, at most 2.5 mm: a radius
that grew with the scene drew neighbouring bodies' silhouettes onto the faces
behind them. For a car at 6.5 m that cap is half a pixel, so two things take
over with the distance:

- **The radius has a floor on the screen**, 1/60 of the frame's height at the
  pixel's depth (12 pixels of 720). It grows with the screen and not with the
  scene, so it never spans a neighbouring body, and it is under the cap for
  anything framed within about 150 mm.
- **A contact term** darkens what faces up (`contactOcclusion` in
  `ssao.frag`): 16 taps over 1/6 of the frame's height, each counting by its
  real 3D distance and by how high it stands over the surface. A silhouette
  far in front of a face is out of reach whatever it covers on screen, which
  a wide crevice kernel cannot tell. It fades in as the floor passes the cap
  (frames of 150 to 300 mm), so a part on a desk does not have it. The floor
  above the ground is in no depth buffer; only what the camera sees of the
  car darkens the ground, and fill and rim, which nothing occludes, still
  light it: in the quick still the ground in a car's shadow goes from 94 to
  82 of 255 and could not pass 72.

The FEM field overlay gets no shadows or AO (it is not in the prepass).
Ghosts receive both and cast neither.

### Quality settings

Persisted preferences (Edit > Preferences, `core/io/Settings.{h,cpp}`, all
live-applied):

| key | values | default |
|---|---|---|
| `shadows` | bool | true |
| `ssao` | `off` \| `half` \| `full` | `half` |
| `shadow_map` | 1024 \| 2048 | 2048 |
| `idle_throttle` | bool | true ([frame-pacing.md](frame-pacing.md#idle-throttle)) |
| `gpu_device` | device name substring, `""` = automatic | `""` |

`set_render_options {shadows, ssao, shadow_map}` changes the same three for
the session only (not persisted); an out-of-range value is refused.

### Tone mapping

One curve for the viewport, the quick still and the
path-traced still — exposure 0.6, then Narkowicz's ACES fit, then the
piecewise sRGB encode. `render/ToneCurve.h` is the CPU copy
(`ReadbackStill`), `shaders/tonecurve.glsl` the GPU copy (`mesh.frag`), and
`test_tone_curve.cpp` holds their constants to each other. The 0.6 is the
exposure the fit was made for, not a taste knob; brightness belongs to the
lights (`conv::kKeyLight` & co.), never to a lift after the encode. Under
the default rig a face-on grey card of linear 0.05 / 0.2 / 0.5 / 0.8 lands
on byte 61 / 133 / 192 / 215, against its plain sRGB encode of
63 / 124 / 188 / 231: the darks and mids within ten counts, the top rolled
off by the filmic shoulder (the old curve gave 99 / 186 / 238 / 255). So a
colour picked off a photograph and converted to linear renders about as
picked. The studio backdrop's radiances (`studioBackdrop`, in
`miss.rmiss` and `closesthit.rchit`) are set to land on the bytes the sweep
was designed at. Theme colours — the viewport clear colour, overlays,
outlines, the CAM stock block — are display values and bypass the curve.

## Sections

The section clip planes (`set_section`, the Section tool) are in the shared
UBO and clip the mesh, field, stock, outline, shadow and SSAO-prepass
shaders, so a cut is consistent across the viewport, its shadows and its AO.
Cut caps are ordinary mesh instances; a cap of a transmissive body is drawn
as glass.

## Picking

Picking is a CPU ray cast in `FaceSelector` (`src/cad/FaceSelector.cpp`).

- **One geometry per body, shared by every placement.** What a pick reads
  of a mesh -- positions, indices, the triangles' B-Rep faces, edge
  polylines, the BVH, each face's area-weighted normal and centre and its
  vertex range, and a box -- is a `PickGeometry`, in the body's own space.
  It is built with the mesh (`FaceSelector::BuildPickGeometry`, on the
  tessellation job's workers when the open meshes there) and kept on the
  `BodyTessellation`; a placement registers that pointer and its
  transform. Built per placement, the FS car's open copied and walked the
  triangles of 3570 placements of 492 parts on the frames they landed:
  329 ms of them, now 3 ms. `tests/test_faceselector.cpp` holds a placement
  to a fraction of a build, and the GUI test
  `assembly/a_big_assemblys_parts_land_as_they_mesh` the placements of one
  part to one geometry.
- Each placement's **world AABB** is the local box's eight corners, placed
  (`Place`, the one function that runs when the transform changes). The
  local box covers triangles **and** edge polylines: a mesh can carry edges
  and no triangles, and a box over the triangles alone would make its edges
  unpickable. A ray that misses the box skips the mesh.
- A **face's world normal and centre** are made when asked: the normal is
  `normalToWorld` times the face's summed cross products, which is exactly
  the sum over the placed triangles; the centre is the local one placed
  under a similarity, and the placed triangles walked otherwise (a shear or
  uneven scale reweights them). `GetSelectedFace` and `GetHoveredFace`
  return a face made this way, valid until the next call.
- The **ray goes into mesh space**, the vertices stay put. The local direction
  is deliberately not renormalised, so `t` stays the parameter along the
  world ray and distances compare across meshes of different scale. The hit
  normal returns through the inverse-transpose times `sign(det)`.
- **One face pick per frame**, shared by the occurrence branch, the face/body
  branch and `PickEdge`'s occlusion reference (`SelectionPipeline.cpp`).
- **At most one per ray and scene.** `FaceSelector` keeps the last pick and
  its ray, and answers the same ray from it until a mesh is added, moved or
  removed, or the clip planes change (they are pushed every frame, and
  forget the memo only when they differ). With the cursor and camera still,
  the hover pick of a 2009-placement car was 20 ms of every frame;
  `tests/test_faceselector.cpp` holds the second ask to a lookup and every
  change to a fresh answer.
- **No cursor, no pick.** With the cursor off the window ImGui holds a
  position of -FLT_MAX, which no panel captures, and the ray made from it is
  NaN -- which passes every bounds test. `HandleSelectionInput` skips the
  hover when `ImGui::IsMousePosValid()` is false, and `PickFace` answers a
  non-finite ray with a miss: before, every frame with the cursor elsewhere
  swept every triangle of the scene (21-45 ms a frame on the car).
- A **mirrored** placement reports an **inward** face normal, as
  `GetFaceNormal` does; `tests/test_faceselector.cpp` pins that answer.
- **A tie in depth goes by a rule, not by registration order.** Two
  placements the ray meets at depths within `kPickTieRelative` (1e-5 of
  the depth) of each other -- two parts touching on a face, a flush panel
  -- are one depth, and the lower `PickOrder` wins: the top-level
  occurrence id, then a key of the path below it, then the body index (on a
  part tab, the body index). Before, the first placement registered won,
  and an assembly registers its parts in the order they finish meshing: the
  same click on the FS car picked occurrence 1 in one open and 5 in
  another. Within one placement the nearer triangle still wins outright.
  `tests/test_faceselector.cpp` registers a tie both ways round.

The hover pick runs on every frame the cursor is over the viewport, so it is
the costliest CPU work in such a frame, and the per-triangle loop is kept to
what it is. A section's clip planes are half-spaces, so what they leave of a
ray is one interval, computed once per ray; each triangle hit then costs two
float compares against it rather than a dot product per plane.

A mesh that hands over a `mesh::Bvh` (`core/mesh/MeshBvh.h`, over the same
triangles in the same order) is picked by walking the tree; the rest
triangle by triangle. A B-Rep tessellation of 1024 triangles or more gets
one, built with the mesh (on the prewarm's workers when the open
tessellates there) and shared by every placement of the body
(`BrepPickTree`, `src/ui/TessellationCache.cpp`): an assembly's ray
crosses the boxes of a frame and the panels round it wherever the cursor
is, and a moving cursor is a new ray every frame, which the memo above
does not answer: the car's hover pick was 20 ms a frame. The tree's triangle maps to its B-Rep face
through `triangleFaces` as the loop's does, and
`tests/test_faceselector.cpp` holds the two answers equal, placed and
sectioned. A mesh body gets one past `FaceSelector::kPickBvhTriangles`,
whose size is derived, not chosen: brute force
costs 15.7 ns a triangle (measured on the 2M figure), and a quarter of a
60 Hz frame is reached at about 265,000 triangles. With a section the tree
answers the same two questions the loop does: the nearest hit in the kept
interval, and the last crossing before the cut (a ray cast back from it).
The same slab-test-first prune is used by fastener axis traversal
(`parts::TraverseAxis`).

## Mesh bodies

A [mesh body](../interchange/README.md#mesh-bodies) is drawn from its own
triangles: `TessellationFor(state, body)` (`src/ui/TessellationCache.cpp`)
runs no BRepMesh. Normals are smooth and split where neighbouring
triangles turn by more than 60°, the outline's crease angle, so a scan
shades smooth and a fold stays a fold. The corners round a vertex are
grouped across the edges that do not turn that far, one vertex and one
normal a group, so two triangles on a smooth edge share its vertices: the
outline finds edges by vertex index, and a split by a normal computed per
corner made every slightly uneven edge a seam, and a scan drew covered in
hairs. The cache keys on the shared mesh,
so a body that did not change keeps its asset across syncs and tabs. Every
triangle is face 0, so the whole body highlights as one range and picks as
its one element; past `kPickBvhTriangles` the entry carries the tree the
pick walks. The outline draws silhouettes and the few creases past 60°, not
a wireframe.

What a 2M-triangle body costs the renderer, measured on the figure fixture
(1.0M shared vertices; the hidden `[mesh-cost-render]` in
`tests/test_mesh_costs.cpp`):
- its vertex and index buffers are 46 MB, counted twice against the 256 MB
  tessellation budget because the outline uploads them again: 92 MB, which
  is what sets the most a mesh body holds
  ([mesh bodies](../interchange/README.md#mesh-bodies));
- `BuildEdgeAdjacency` takes 0.77 s and 270 MB at its peak, once per asset;
- 21,004 static line indices (boundary and creases), and 3.0M smooth edges
  that are silhouette candidates: a settled silhouette pass is 13.9 ms,
  most of a 60 Hz frame, once per camera settle.

The tree is one per mesh (`mesh::Bvh::For`), shared by the pick, `measure`
and `check_print`'s mesh items: a median split, four triangles a leaf,
built in about 0.9 µs a triangle on one thread (1.8 s at 2M). A closest
point grows as log n (0.6 µs at 10k, 4.1 µs at 2M); the winding number,
which tells inside from outside on an open mesh, costs 3.9 µs near the
surface at 10k and 11.8 µs at 2M, and 0.8 µs far from it at either.

Measured by the GUI test `import/a_hover_pick_on_a_2m_mesh_fits_a_frame`
on a 2M-triangle body (the RTX 4060 laptop, under Xvfb): the tree pick takes
under the main-thread clock's resolution, and a hovered frame costs what a
frame with the cursor off the body does, about 26 ms of main-thread time.
That 26 ms is the frame of a 2M-triangle body, not the pick; what it is
spent on is not yet profiled.

The path tracer takes the same triangles (`SyncRayTracingScene`).

A section cuts a mesh body like any other triangles. A closed one's cap
is its slice (`mesh::Slice`, `core/mesh/Slice.h`: the plane's crossings
chained by the mesh edge they lie on, so the loops close exactly) triangulated
by manifold's triangulator, in the plane, with no boolean; the other active
planes do not trim it. An open mesh gets no cap, and `list_sections` names
it in `uncapped`.

## Headless mode and lazy projection

`--headless` serves the remote with no window, no surface and no display
server, and runs the real renderer — materials, shadows, SSAO, the path
tracer when the device has it — once something has asked for pixels
([below](#starting-the-renderer-when-first-asked)). **It has no panels, so
the 3D viewport is the whole framebuffer**; anything that assumes
full-window draws correctly here and wrong in the app, and needs a windowed
GUI test.

The tick projects nothing into the renderers. Projection is O(every body) —
it removes and re-adds all of them, and a single-parameter edit re-runs the
feature tree so every body comes back as a new shape — so doing it per edit
makes every RPC pay for a picture nobody asked for. Everything that reads
the projection pulls it first through `ui::SyncRenderersToDocument`:

- a capture (`screenshot`, each `render_sheet` tile, a quick still, a
  `frame_stats {renders}` burst) — `SyncOffscreenScene` in `main.cpp`, which
  also does the render-target maintenance only a frame needs (shadow/SSAO
  recreate and rebind, clip planes, deform scale);
- `select_face` and `orient_to_face`, which resolve element names through
  `documentMeshes`;
- `rt_build` and `render_still`, which read the raster tessellation cache.

`TickCamPlayback` stays on the tick (playback is wall-clock). The windowed
loop draws every frame, so it projects every frame.

**A stale projection must not be read.** After an edit `documentMeshes`
still has the right *length*, so a body index yields a plausible mesh id of
superseded geometry. Ask `ui::RenderMeshesCurrent()`. `get_state` does not
pull (it is the hot poll) and reports `bodies[].mesh` only while the
projection is current, omitting it otherwise — and before the renderer is
up at all. To pick a face after an edit use the stable element name
(`list_elements` → `select_face {element}`), which pulls for itself.

`tests/lazy_renderer_smoke.py` counts the app's own `Document synced` log
lines: edits with nothing looking produce none, the next capture exactly
one, of the current document; a second phase pins the omitted
`bodies[].mesh`.

A new scene renderer is wired in its `kRows` row and
`RegisterSceneRenderers()` (`app/GpuOwners.cpp`) and nowhere else, for both
modes.

### The camera fit waits for a look

An open, and the first visit to a tab, frames the camera on what it shows,
and the exact framing bounds every visible body by its surfaces
(`BRepBndLib::AddOptimal`, warmed on every core): about half a second on the
OM615, which is most of its open, and 2.4-5 s on the main thread of a first
`set_active_part` to the Formula Student car or to three of them in one
assembly. A windowed one does that off the frame
([assemblies](../assemblies/README.md#opening-a-big-assembly)). A
`--headless` open frames on the cheap boxes (a B-spline by its control
points, a little generous) and leaves the exact fit owed
(`ui::FitCameraOnOpen`, `AppState::cameraFit`), like the projection:

- **Settled by a look.** Every `NeedsRenderer` method makes it before it
  runs (`ui::SettleCameraFit`, at the request gate in `RemoteUiActions.cpp`
  after any parking for jobs, and in the dispatcher's and `batch`'s), so
  the picture is the one an exact open framed: the same boxes, at the
  aspect the open saw, before a capture sets its own size or a still hides
  its reference geometry. So is a move that keeps something of the
  camera: `view` without `fit`, `set_camera` short of a whole placement,
  a sketch aligned to its plane, a `view.*` command.
- **Superseded, not settled,** by any fit (`fit_view`, `view` with `fit`, a
  still's `fit`), by a tab's first visit, which owes its own, and by a
  `set_camera` that places the whole camera (`target` with `eye`, or with
  `direction` and `distance`). A camera moved since the open by anything else keeps its
  framing, as the windowed finish keeps a moved one: the mark is dropped.
  Another tab in front, with nothing to frame, leaves the mark for the
  open's tab to come back to.
- **Reported, not settled, by `get_state`.** It is the hot poll, and
  settling there would put the cost back on every open. While the fit is
  owed its `camera` says `fit_pending: true` and omits `distance`,
  `position` and `target`, as `bodies[].mesh` is omitted while the
  projection is behind; `fov_deg` and `aspect` do not depend on it. Any
  look, or `set_camera {}`, settles it.

Only these two defer: a fit asked for (`fit_view`, `view`) is made when
asked. The scene framed is the one in front at the
look, as the windowed finish frames what is there when its boxes land.
`test_actions.cpp` ("a headless open leaves the exact camera fit to the
first look") counts the exact boxes the open computes
(`CADShape::TightBoxesComputedOnThisThread`: none) and holds the settled
camera to the eager fit's within 1e-9, and "a tab's first visit bounds
nothing exactly" does so for a visit; `lazy_renderer_smoke.py` holds the
`get_state` report and the first screenshot's framing on a running
instance.

### Starting the renderer when first asked

A `--headless` instance starts with no Vulkan instance at all: it starts as
fast, holds as little memory and runs in a container with no device as an
instance that cannot render (`ping`'s `renderer.state` is `not_started`).
The first call that needs pixels brings the renderer up through
`gpuowners::EnsureStarted` (defined in `main.cpp`, beside the start path it
reuses; `tests/test_conventions.cpp` holds it to being the only caller of
`gpuowners::Build` outside `RunWindowed`). Main thread only, synchronous, and
in this order:

1. every dirty document autosaved (`FlushAutosaveNow`, as a rebuild does):
   the session holds a document now, and a driver that crashes takes the
   process with it. The `graphics-attempt.json` record is written as at any
   start, so the next bring-up skips that device
   ([above](#a-driver-that-crashed-at-start));
2. the start path: `PrepareGraphicsStart`, `gpuowners::Build`,
   `AfterGraphicsStart`, `StartedDrawing`, `RefreshCrashModules`. `Build`
   points the projection at the new renderers, so the next look projects
   the whole document;
3. **never an `execv`**: where the window would restart on software, a
   failure software rendering cures (`startup::ShouldRestartInSoftware`)
   gets one retry in this process, with the restart's environment
   (`VK_DRIVER_FILES` the manifest `FindSoftwareDriver` found,
   `VK_LOADER_LAYERS_DISABLE=~implicit~`) and the software rungs only. The
   loader reads its variables again at every `vkCreateInstance`
   (`startup_failure_smoke` proves it with no driver at all, then
   lavapipe). `renderer.restarted` and `fallback` say so, with the first
   failure as the `reason`; `LOBOLE_SOFTWARE_DRIVER=none` turns the retry
   off. A second failure is the refusal.

A failure is remembered: `renderer.state` becomes `unavailable`, with
`renderer.unavailable` `{step, result, tried, reason}`, and every later
pixel call is refused from that without trying again, until
`set_settings {gpu_device}` changes or `{gpu_retry}` asks (the next frame
boundary then clears it). The refusal follows `device_lost`'s
(`remote::NoRendererMessage`/`NoRendererDiagnostic`): code `no_renderer`,
`observed` the failure, and the message says what to install
(`startup::FallbackAdvice`). `LOBOLE_RENDERER=none` is refused the same way
without loading anything. Once up the renderer stays up until exit, and from
there the mode is the window's without a window: `AtFrameBoundary` rebuilds
a lost device, the backstop refuses as `device_lost`.

Who calls it: the dispatcher's `NeedsRenderer` gate, at both places
`device_lost` is checked (`RemoteUiActions.cpp` before a request is queued
or a capture handshake staged, `RemoteDispatch.cpp` before a handler runs),
through `state.startRenderer`; a `batch` is scanned for `NeedsRenderer`
calls before its transaction opens, so a refusal changes nothing; the
installed thunks `captureRaster`, `beginFrameCapture` and `renderBurst`
(the setup sheet's picture, a motion video, a quick render); and
`renderer_start`, which answers `ping`'s `renderer` and is how a launcher, a
benchmark or a test asks "will this instance render" without drawing.
`ping`, `get_state`, `get_settings` and `measure {show}` never start it:
`get_settings.devices` is empty until it is up. The bring-up runs under the
watchdog label "starting the renderer (first asked)", since on lavapipe or
under ASan it takes seconds.

`tests/lazy_renderer_smoke.py` holds the cost: after edits, `get_state`,
`measure`, an export and a save the state is `not_started` and the log has
no `Rendering:` line, and launch-to-ping CPU time and `VmRSS` match a
`LOBOLE_RENDERER=none` launch within the noise of repeated pairs.

## Screenshots

`CaptureScreenshot` (`render/Screenshot.cpp`) re-records the prepasses and
the scene renderers into its own MSAA framebuffer, then reads it back into a
host-cached buffer (`vkutil::CreateReadbackBuffer`: `HOST_VISIBLE |
HOST_CACHED`, invalidated after the copy when not coherent, falling back to
coherent-only memory). Uncached memory read a byte at a time is orders of
magnitude slower. The windowed `screenshot` writes the viewport as drawn,
including overlays; a still of only the model is `render_still {mode:
"quick"}` ([still-render.md](still-render.md)).

A camera move animates for about a second, so a capture taken straight after
one shows a frame part way through the turn. A remote `screenshot` is
therefore held while the camera is animating (`RemoteServer::WantsScreenshot`),
for at most 300 frames, and then taken anyway. It is held the same way
while a big assembly's parts are still being placed as their meshes finish
(`ui::ProjectionPending`,
[assemblies](../assemblies/README.md#opening-a-big-assembly)): a capture
part way through shows half of it. The `view` RPC snaps rather
than animates; `menu_click`, the view cube and align-to-face do not, which is
why the wait sits where every capture passes through.

### The lens

`set_camera {fov_deg}` sets the vertical field of view, 2 to 120 degrees
(`Camera::kMinFovDegrees`, `kMaxFovDegrees`); another number is refused naming
the range. The eye stays where it is, so a `fit_view` after it frames the
model again: a long lens from far off, a wide one from close by. It is part
of the one camera every tab shares, so every picture is taken through it --
the viewport, `screenshot`, a quick or traced still, a `sub_frames` camera
(which takes the same key) -- and `set_camera` and `get_state.camera` report
it. Like the rest of the camera it is not saved with the project.

A named view (`view`, `screenshot {view}`, `render_sheet`, the menu, the view
cube) goes back to 30 degrees, as does Reset Camera: a view chosen by name
looks the same whatever a script did before. `Camera::ResetLens` moves the eye
along the line of sight as it does so, and the target keeps its size on
screen. A CAM setup sheet's picture is always through 30 degrees.

Two rules for code that reads the camera:

- What maps between screen and world goes through the projection matrix, and
  is right at any lens (picking rays, sketch picks, SSAO, the sky, the traced
  rays).
- What is to be one SIZE on screen -- a handle, an arrowhead, a pan's step --
  is a fraction of `Camera::ViewDistance()`, never of `GetDistance()`: how far
  away the default lens would see the target as large. The edge pick's radius
  and the outdoor still's shadow box scale by `LensScale()` for the same
  reason. All are exactly their old values at 30 degrees.

`tests/render_lens_smoke.py` holds a screenshot, a quick and a traced still, a
sub-frame and a fit to the projected corners of a block at several lenses.

## RPCs

| method | what |
|---|---|
| `screenshot {path, view?, fit?}` | the rendered viewport to a PNG; starts a `--headless` instance's renderer |
| `renderer_start` | start the renderer if it is not up; answers `ping`'s `renderer`, refused as `no_renderer` when none can be had |
| `render_sheet {path, views?, focus?}` | one PNG of up to six tiled named views with a numeric footer |
| `render_still {...}` | a quick or path-traced still ([still-render.md](still-render.md)) |
| `rt_build` | build the ray-tracing acceleration structures (`ok`, `geometry_count`, `has_tlas`) |
| `set_render_options {shadows, ssao, shadow_map}` | session render quality |
| `frame_stats {window, hud, reset, renders}` | frame and GPU pass timing ([frame-pacing.md](frame-pacing.md)) |
| `view`, `fit_view {width?, height?}`, `set_camera` | camera; `get_state.camera` reports `fov_deg` and `aspect`, and `set_camera {fov_deg}` sets the [lens](#the-lens). `set_camera` refuses an `up` within 1° of the view direction (it would set no roll), naming the angle, and leaves the camera where it was; `up` alone re-rolls the current view |
| `set_section` / `add_section` / `update_section` | section clip planes |
| `set_material`, `set_appearance` | the look of a body, or with `element` of one face ([materials.md](materials.md#a-face-of-its-own)) |

## How it is tested

The Vulkan layer has no unit tests; it is covered by suites that drive a real
renderer, and by looking at the pictures.

- **GUI suite** (`tools/gui-tests-xvfb.sh`) — drives the windowed frame
  path, including the CAM simulation's viewport-offset assertion
  (`cam/simulation_plays_and_gives_it_back`), the frame-time HUD and the idle
  throttle.
- **`tests/render_pixel_smoke.py`** — re-renders a fixed scene and compares
  its decoded pixels, byte for byte, with a baseline keyed to the exact
  driver -- the pixels and not the file, so a change of PNG encoder
  ([still-render.md](still-render.md#the-png-encoder)) moves no baseline
  (`tests/golden/render/`); a driver with no baseline is skipped locally and
  refused in CI (`--require-baseline`). CI's baseline belongs to the runner's
  llvmpipe: `tools/ci-local.sh --pixel` checks it and `--pixel-record` writes
  it. **Run it after anything touching `RendererSync.cpp` or a renderer.**
  Its scene assigns no materials, so a change in shared shader code shows
  here. `--rebuild` (ctest `render_pixel_rebuild_smoke`) renders the scene,
  rebuilds the device in place and renders it again: byte-identical to each
  other and to the baseline.
- **`tests/render_ao_smoke.py`** — a scene whose correct AO is confined to
  one place, asserting none appears anywhere else (catches any mapping error
  between the AO buffer and the viewport sub-rect), plus a bound between the
  upsampled half tier and native full.
- **`tests/render_light_rig_smoke.py`** — a square block from in front and
  from behind reads the same mean luminance camera-relative (within 3%), is
  lit looking straight down, and reads clearly different with Lock lights to
  model on: the setting reaches the renderers.
- **`tests/lazy_renderer_smoke.py`** — nothing paid until the first pixel
  call, then one projection; **`tests/offscreen_smoke.py`** — a `--headless`
  instance with its renderer up: GPU pass timing, the captures, a
  deterministic traced PNG.
- **`tests/render_lens_smoke.py`** — every kind of picture through three
  lenses ([the lens](#the-lens)).
- `render_quick_smoke`, `render_still_reach_smoke`, `render_glass_smoke`,
  `render_furnace_smoke`, `render_bounce_smoke`, `still_noise_smoke`
  ([still-render.md](still-render.md#tests)); `render_finish_smoke`
  ([materials.md](materials.md#tests)).
- `remote_smoke` — the windowed screenshot path, the idle throttle's RPC
  wake, and the spare swapchain image.
- **`tests/startup_failure_smoke.py`** — the device ladder through
  `LOBOLE_FAULT=device_create|swapchain|renderer_init:<name>|instance|instance_crash`
  (honoured only with `LOBOLE_ALLOW_DEBUG_CRASH=1`): landing on the next
  device with `ping`'s fallback and reason, a missing renderer named, the
  mesh renderer's failure retried on software, `LOBOLE_RENDERER=software`
  with its path-traced still refused by name; a `--headless` bring-up with
  no driver (refused as `no_renderer`, remembered, the session serving on),
  its in-process software retry (no driver with lavapipe named, a failed
  instance: one process, `restarted`, the document intact; a failed retry:
  refused naming both), a driver crash in the bring-up whose document the
  next start recovers from its unsaved slot, a stale attempt at `instance`
  or on a device, `gpu_retry`; and in the window, the exit-3 report and
  safe mode; **`tests/device_loss_smoke.py`** — the
  backstop, above. The fallback modal is the GUI test
  `app/renderer_fallback_and_safe_mode_say_so`.
- **A rebuild in place**: `tests/device_rebuild_smoke.py` (ctest
  `device_rebuild_smoke` `--headless`, with no gui label so the sanitized suite
  runs it, and `device_rebuild_windowed_smoke`): an edit, `debug_fault
  device_lost`, then `screenshot`, `select_face` and a quick `render_still`
  answer with no `device_lost` seen, `ping` counts the rebuild, and
  `set_settings {gpu_device}` answers with the device it landed on and back.
  `--validate` runs it with `LOBOLE_VK_VALIDATE=1`, the Khronos validation
  layer with synchronization and GPU-assisted validation
  ([gpu-debugging.md](gpu-debugging.md#validation-layers)), and fails on any
  validation message in the log. GUI: `app/device_rebuild_keeps_the_session` (a
  show-always reference image, a FEM field, a face picked by click and a
  quick still across a loss, the undo stack and tabs unchanged, then the
  preference onto another device and back where one can present, skipped by
  name otherwise) and `cam/a_device_rebuild_keeps_the_playback` (the cut
  stock and the cutter drawn again, the playback where it was). Unit: the
  ladder with the lost device first and `JudgeLoss` (`test_startup_report`).
- Unit: `test_light_rig` (the key left of and above the view from any
  camera, the rig the same in camera coordinates from every viewpoint,
  the lock, the setting), `test_outline_edges`, `test_faceselector`, `test_frame_timer`,
  `test_frame_pacer`, `test_ibl`, `test_still_outlines`, `test_materials`.
- **`tests/test_conventions.cpp`** — the scene-renderer and owner-table
  gates, the two rebuild triggers, and `GpuProjection` (above).

## What it does not do yet

- **Real-time ray tracing in the viewport** (hybrid RT shadows/AO/reflections
  composited under the raster viewport). The path tracer runs only for
  stills. It would need a TLAS kept current across every edit, compositing
  into the ImGui viewport, and resize handling.
- **TAA** — needs a G-buffer; the SSAO depth+normal prepass is its seed.
- **An MSAA setting.** The sample count is fixed at the device maximum up to
  4x; on an integrated GPU geometry plus 4x MSAA is the floor of the frame.
- **Device-memory reporting** — no allocation count or heap budget is shown
  anywhere.
- **Per-occurrence appearance** — see [materials.md](materials.md); a face's
  own appearance exists
  ([a face of its own](materials.md#a-face-of-its-own)). A per-occurrence *material* exists
  ([assemblies](../assemblies/README.md#configurations-per-placement)).
- **The frame of a 2M-triangle mesh body**, about 26 ms of main-thread time
  with the cursor on it or off it ([mesh bodies](#mesh-bodies)), is not
  profiled.
- **A software device on Windows.** Nothing is bundled there (only the GUI
  AppImage carries lavapipe); the software rung is the host's own Mesa, so a Windows machine without a Vulkan driver ends at
  the message box ([the device ladder](#the-device-ladder)).
