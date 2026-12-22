# Debugging the GPU

Two different questions, and reaching for the wrong tool is most of the time
lost:

| question | tool |
|---|---|
| **Did we use Vulkan correctly?** A freed buffer still in flight, a missing barrier, an out-of-bounds read in a shader. | validation layers |
| **What did this frame actually draw?** The pass ran, the API was used legally, and the picture is still wrong. | a frame capture (RenderDoc) |

Neither measures time — that is the frame-time instrument
([frame-pacing.md](frame-pacing.md)) — nor memory, which the app
[reports itself](#device-memory), as it does what the driver says when
[the device is lost](#a-lost-device). Both name our objects and passes by
[names the app gives them](#names-and-labels).

## Validation layers

```
LOBOLE_VK_VALIDATE=1 tools/headless-preview.sh --start <port>   # an agent's
tools/nix-run 'LOBOLE_VK_VALIDATE=1 build/lobole'               # a window
```

`LOBOLE_VK_VALIDATE=1` on any launch (`gpuowners::EnableValidation`) adds
`VK_LAYER_KHRONOS_validation` to the loader's `VK_INSTANCE_LAYERS` with
**synchronization validation** and **GPU-assisted validation** enabled
(`VK_LAYER_ENABLES`) before any instance is made, so the first device and
every rebuild are validated, and the layer names the problem on the app's
stdout -- `headless-preview.sh`'s log, or the terminal. The log says
`Vulkan validation on`. The layer comes from `VK_LAYER_PATH`, which
shell.nix sets, so launch through `tools/nix-run` (or `headless-preview.sh`
from a nix shell); where the loader cannot find it, the app refuses to start
and says so rather than run unvalidated. `0` or unset is off; any other
value is refused. It is slow — a debugging mode, not a default.
`tests/device_rebuild_smoke.py --validate` runs a device rebuild under it.
What it finds:

- **use-after-free of in-flight resources** — a buffer destroyed while a
  submitted frame still reads it, which surfaces as `VK_ERROR_DEVICE_LOST`
  without validation;
- missing or wrong barriers, layout transitions, descriptor mismatches, and
  write-after-write hazards between frames (sync validation);
- out-of-bounds buffer or image access from a shader (the GPU-assisted half).

Sync validation does **not** track CPU writes through a persistently mapped
buffer, so a per-frame UBO shared between two frames in flight is invisible
to it; that class is prevented structurally
([frame-pacing.md#frames-in-flight](frame-pacing.md#frames-in-flight)).

### Names and labels

`VK_EXT_debug_utils` is on wherever the loader has it, so a validation message
says `"mesh: bodies with a finish"` instead of a handle, and a capture's event
list has our passes. `vkutil::NameObject` names an object where it is made:
the pipelines, the render targets, the environment's maps, the uniform and
material buffers, the buffer pool's blocks, the path tracer's scene.
`vkutil::CmdLabel` labels what is recorded during its scope: `shadow map`,
`ambient occlusion`, each scene renderer under its name in `kRows`
(`RenderLabelled`, `main.cpp`), `interface`, and the still's
`path tracer: samples`. A new pipeline or pass gets one of each; a command
buffer that ends before the label's scope does calls `End()` first.

Without the extension each is a branch on a null pointer. With it and no tool
listening they cost nothing that shows: a `--headless` frame of the chess set
took 2.17 ms with them and 2.11 without, one of the Formula Student car (4245
bodies) 12.1 and 12.7, which is the spread between runs.

CPU-side memory errors are a different tool: `tools/run-sanitized-app.sh`
runs the windowed app under ASan + UBSan (build `build-asan` with
`-DENABLE_SANITIZERS=ON` first). It sees host allocations and does **not**
see GPU memory.

## Device memory

`frame_stats` answers `memory` in every mode: each heap's `size_mb`, whether it
is `device_local`, and, where the device has `VK_EXT_memory_budget`, this
process's `usage_mb` and the `budget_mb` the driver would let it have now,
which shrinks as other programs take theirs. Without the extension `budget` is
false and the two are absent, never zero.

The same goes to the log as one line (`GPU memory: heap 0 (device-local) 812 of
7552 MB budget used, ...`) when an allocation fails (`vkutil::CreateBuffer`,
`AllocateImageMemory`, the buffer pool's blocks) and when the device is lost.
`src/render/GpuDiagnostics.h` asks; its answers are plain data, so neither the
RPC layer nor a test sees Vulkan.

## A lost device

`VK_ERROR_DEVICE_LOST` only says where the loss was noticed, often long after
the fault. `ui::MarkDeviceLost` therefore asks the driver what happened
(`gpudiag::DescribeLoss`) while the device still exists: with
`VK_EXT_device_fault`, its description, the addresses it faulted at and the
vendor's own codes. All of it is logged, with the memory line, so the
[report folder's](../architecture.md#crashes-and-stalls) `session.log` has it,
and the first line is part of the report's reason. NVIDIA's driver has the
extension; Intel's and lavapipe do not, and the log then says that there was
nobody to ask. A loss injected with `debug_fault` has no fault, and says so.

An address in a fault is a device address: the path tracer's buffers are the
only ones that take theirs. For anything else the next step is the
validation layer, with [names](#names-and-labels).

## Frame capture — what the frame actually drew

Validation is silent when every call is legal and the result is still wrong:
a matrix built in the wrong space, a texture sampled at the wrong
coordinates, a pass reading last frame's attachment. For those, capture the
frame and look at each draw's inputs and outputs. Loböle is an ordinary
Vulkan target, so RenderDoc works with no changes to the app.

```
nix-shell -p renderdoc --run qrenderdoc
```

Launch the app from RenderDoc's **Launch Application** tab:

| field | value |
|---|---|
| Executable | `build/lobole` |
| Working directory | the repo root |
| Command line | `--remote <port>` (a scratch port — `tools/scratch_port.py` picks one) |

`F12` (or the capture button) grabs a frame.

- **Run it from inside `nix-shell`** (`nix-shell shell.nix --run qrenderdoc`
  with renderdoc also in scope), or the app will not find its Vulkan loader
  and OCC libraries.
- **Drive the capture from the remote**: set the camera and render options
  over `python/lobole/client.py` so the frame you capture is the frame you
  meant to, and the same one can be captured again after a fix.

What to look at, in order:

1. **The pass list.** Is the pass there at all, and in the expected order? A
   renderer missing from one of its registrations is the most repeated
   rendering bug class here ([README.md#scene-renderers](README.md#scene-renderers)).
2. **The inputs to the failing draw** — descriptor sets, the bound image, the
   push constants. The mesh push-constant block is exactly at the 128-byte
   Vulkan-guaranteed minimum, so a field added to it silently displaces
   another.
3. **The output attachment after each pass**, not just the final image. A
   correct AO buffer sampled with the wrong coordinates looks right in the
   intermediate and wrong in the composite — the split a capture shows and a
   screenshot cannot.
4. **Viewport and scissor**, whenever something is offset rather than wrong.
   The 3D viewport is a SUB-RECT of the window in the real app and the WHOLE
   framebuffer under `--headless`, so a full-window assumption is invisible
   there and wrong in the app. Capture the *windowed* build for these.

A capture is a **single frame**. A bug that needs two frames to appear — a
stale attachment, two frames in flight sharing a resource — looks like "this
frame is fine"; the tool for it is sync validation plus reading the resource
lifetimes.
