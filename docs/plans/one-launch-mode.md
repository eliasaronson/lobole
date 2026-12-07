# One launch mode without a window

## The problem

There are two ways to run with no window, and a caller has to pick before it
knows what it will ask for. `--headless` (`src/app/HeadlessMain.cpp`) never
touches Vulkan: it starts fast, holds no GPU memory and runs in a container
with no device, and it refuses or degrades everything that needs pixels or a
render mesh (`screenshot`, `render_sheet`, `render_still`, `select_face`,
`orient_to_face`, `rt_build`, `frame_stats`, `set_render_options`,
`export_motion_video`, a setup sheet's pictures, `get_state`'s
`bodies[].mesh`). `--offscreen` (`RunOffscreen`, `src/app/main.cpp`) builds
the whole renderer at start, and ends at exit 3 where there is no device.

The choice leaks everywhere: `RemoteMode` has three values, a dozen handlers
carry "unavailable in --headless" texts, `tests/smoke_app.py` has a tri-state
`headless` argument, the generators' `test.json` name an `instance`, the MCP
server autostarts one mode and documents the other, and the container image
and the `nix bundle` AppImage cannot render at all. `--offscreen` already
projects lazily
(docs/rendering/README.md#offscreen-mode-and-lazy-projection), so the only
thing it still does eagerly is create the device.

## The shape of the fix

One mode, spelled `--headless`. It starts as today's headless does, with no
Vulkan instance, and brings the renderer up the first time something needs
it: the device ladder's first rung, down to the software rung, which the
bundled lavapipe (`VK_ADD_DRIVER_FILES`) or the host's Mesa supplies. Where
no rung holds, the call that asked is refused naming why and the session
goes on. The window (`RunWindowed`, `--hidden`, `--gui-tests`) is untouched.

### The loop

`RunOffscreen`'s loop is the superset and becomes the mode's loop, in
`main.cpp` on `g_App`, minus its eager `gpuowners::Build`.
`HeadlessMain.cpp`/`.h` go (and their three mentions in `CMakeLists.txt`).
What only `RunHeadless` did moves over: `ui::SetTestJobLatency`, and its
comments on the machine, print-profile and CAM stores, which `main()`
already loads into `g_App`. Drawing requests park as they do offscreen
(`RemoteUiActions.cpp`, `ParkDrawingRequest`); the
`drawingDeferProjection = false` special case and the
`m_mode != RemoteMode::Headless` test go.

### Bringing the renderer up

`gpuowners::EnsureStarted(app, std::string* why)` in `src/app/GpuOwners.cpp`
is the one entry. Main thread only, which is where every RPC handler and the
tick already run, and synchronous as `renderBurst` is today: with no device
there is no frame, capture or job in flight to wait for.

- It autosaves first (`FlushAutosaveNow`, as a rebuild does): the session now
  holds a document when a driver is first loaded, and a driver that crashes
  takes the process with it. The `graphics-attempt.json` record is written as
  at any start, so the next bring-up skips that device
  (docs/rendering/README.md#a-driver-that-crashed-at-start).
- It runs the start path: `PrepareGraphicsStart`, `gpuowners::Build`,
  `AfterGraphicsStart`, `StartedDrawing`, `RefreshCrashModules`,
  `ui::ApplySettings`, then `ui::ForgetGpuProjection(app, CurrentSet())` so
  the next `SyncRenderersToDocument` projects the whole document. The
  renderers need nothing else from the document; `RenderMeshesCurrent`
  answers false until something looks.
- **It never re-executes.** `EndStartup`'s software restart and
  `PrepareGraphicsStart`'s `RestartInSoftware` are `execv`, which would drop
  the open document. Here a `StartupError` whose step software rendering
  cures (`startup::SoftwareCures`) gets one retry in this process, with the
  restart's environment (`VK_DRIVER_FILES` set to the manifest
  `FindSoftwareDriver` found, `VK_LOADER_LAYERS_DISABLE=~implicit~`) and the
  software rungs only. A second failure is the refusal.
- Failure is remembered: `renderer.state` becomes `unavailable` with the
  step, the result and the rungs tried, and later calls are refused from that
  without trying again. `set_settings {gpu_retry}` or a changed `gpu_device`
  clears it.
- Once up it stays up until exit, and from there the mode is today's
  offscreen: `AtFrameBoundary` rebuilds a lost device, the backstop refuses
  as `device_lost`.

Who calls it:

- The dispatcher's `NeedsRenderer` gate, at both places `device_lost` is
  checked (`RemoteUiActions.cpp` before a request is queued or a capture
  handshake staged, `RemoteDispatch.cpp` before a handler runs). A `batch` is
  scanned for `NeedsRenderer` calls before its transaction opens, so a
  refusal changes nothing
  (docs/scripting/rpc.md#a-refused-call-changes-nothing).
- The installed thunks `captureRaster`, `beginFrameCapture`, `renderBurst`
  (`AppState.h`), which the loop installs at start and which call it before
  `SyncOffscreenScene`. Their conditional users (`ui/CamSetupSheet.cpp`,
  `ui/MotionVideo.cpp`, the quick render job in `ui/RendererSync.cpp`) need
  no change beyond their texts.
- `set_render_options` gains the `NeedsRenderer` flag, replacing its pointer
  check.
- A new RPC, `renderer_start`, with no parameters. It returns `ping`'s
  `renderer` object and is how a launcher, `tools/bench.py` or a test asks
  "will this instance render" without drawing.

`ping`, `get_state` (the hot poll), `get_settings` and `measure {show}` do not
start it. `get_state` omits `bodies[].mesh` and `get_settings.devices` is
empty until it is up.

The refusal follows `DeviceLostMessage`/`DeviceLostDiagnostic` in
`src/remote/RemoteHelpers.h`: code `no_renderer`
(docs/scripting/rpc.md#structured-errors), `observed` the failure, and the
message says what to install (`startup::FallbackAdvice`). Every "unavailable
in --headless", "this instance is --headless" and "start lobole without
--headless" text in `RemoteDispatch.cpp`, `RemoteUiActions.cpp`,
`RemoteInspection.cpp`, `RemoteCam.cpp`, `ui/CamSetupSheet.cpp`,
`ui/MotionVideo.cpp`, `ui/RendererSync.cpp` and `main.cpp` becomes that
refusal. `ui_action` keeps its own: it needs a window.

### What a client reads

- `RemoteMode` is `Gui | Headless`; `ModeName`, the instance registry
  (`src/remote/InstanceRegistry.*`), the crash session mode and
  `Autosaver::SetInstanceKind` write `headless`. Readers keep accepting a
  stored `offscreen` (old slots and reports on disk).
- `CaptureAvailable()` goes. The `m_mode == RemoteMode::Offscreen` branches
  (`frame_stats`, the drawing-sheet screenshot refusal) become
  `RemoteMode::Headless`.
- `ping.renderer` gains `state`: `not_started | ready | unavailable | lost`.
  `gpu` is empty until `ready`. The `MethodDoc` rows for `ping`,
  `screenshot`, `render_sheet`, `render_still`, `frame_stats`, `select_face`
  and `orient_to_face` are rewritten, and the generated contracts
  regenerated.
- Code that reads `mode == "headless"` as "cannot render" asks
  `renderer_start` instead: `generators/woodcutter/build.py`,
  `generators/woodcutter/woodcutter_film.py`,
  `generators/strandbeest/build.py`, `tools/bench.py` (`wl_mode`,
  `probe_gpu`).

### Flags

- `--headless --remote <port>` is the mode.
- `--offscreen` is refused at exit 2: "--offscreen is gone: --headless
  renders, starting the renderer when first asked". It promised a renderer at
  start or exit 3, and an alias would quietly stop keeping that promise. The
  `offscreen_conflicts_*` and `offscreen_requires_remote` tests in
  `tests/CMakeLists.txt` become one test of this refusal.
- `LOBOLE_RENDERER` accepts `none` beside `software` and `hardware`: the
  ladder is empty by request, so every pixel call is refused naming the
  variable and nothing loads a driver. The window refuses `none` at start
  (exit 2); an unknown value is still refused naming all accepted ones.
- `--software-fallback` and `LOBOLE_SOFTWARE_DRIVER` keep their meaning for
  the window. In this mode `LOBOLE_SOFTWARE_DRIVER=none` turns the in-process
  retry off.
- The `--safe-mode` conflict text and `--help` (`main.cpp`) follow.

## Files

- **App:** `src/app/main.cpp`, `src/app/GpuOwners.{h,cpp}`,
  `src/app/StartupReport.{h,cpp}` (`RendererChoice::None`, the retry's
  environment), `src/app/HeadlessMain.*` (deleted), `CMakeLists.txt`.
- **RPC:** `src/remote/RemoteServer.h`, `RemoteSession.cpp`,
  `RemoteDispatch.cpp`, `RemoteUiActions.cpp`, `RemoteHelpers.h`,
  `RemoteInspection.cpp`, `RemoteCam.cpp`, `InstanceRegistry.*`,
  `src/ui/AppState.h` (`RendererStatus::state`).
- **Conventions:** `tests/test_conventions.cpp`: `EnsureStarted` is the only
  caller of `gpuowners::Build` outside `RunWindowed`, no source says
  `--offscreen` outside the refusal, and a test that launches with
  `renders=True` carries `RESOURCE_LOCK gpu` and `SKIP_RETURN_CODE 77`.
- **Test plumbing:** `tests/smoke_app.py`. `headless` becomes a bool, and
  `launch(..., renders=False)` sets `LOBOLE_RENDERER=none` unless the
  caller's env names it. `renders=True` leaves it unset, calls
  `renderer_start` and raises `NoRendererError` (skip 77) on `no_renderer`.
  That replaces the exit-3 path, which stays only for windowed launches. The
  first rendering call's timeout takes `SANITIZED_LAUNCH_SLOWDOWN`, which
  today pads the launch.
  - The files that launch through `smoke_app` with `headless=True` do not
    change, and cannot pay for a device.
  - The roughly 20 with `headless="offscreen"` or a literal `--offscreen`
    become `renders=True`: the `render_*`, `motion_video`, `assembly_video`,
    `device_*`, `sim_view`, `underlay_show_always`, `open_big_assembly`,
    `drawing_parked`, `rpc_gate`, `mcp_autostart` and `startup_failure`
    smokes.
  - Literal `--headless` launchers stay as they are (five
    `generators/*/build.py`, `tools/release-smoke.py`, `tools/profile.sh`,
    `python/lobole/replay.py`, `tests/fixtures/import/make_fixtures.py`).
  - `generators/*/test.json` and `tools/generator_tests.py`: `instance`
    becomes `renders: true|false`.
- **Tools and CI:**
  - `tools/headless-preview.sh` launches `--headless`; `--start` returns at
    the first `ping`, and `--render` is unchanged in use.
  - `tools/bench.py`, `tools/bench_workloads.py`: `startup/offscreen` goes;
    `first-render/gpu` and `first-render/software` arrive.
  - `tools/dev-watch.sh` and `tools/profile.sh`: comments and flags.
  - `tools/ci-local.sh` and `.github/workflows/ci.yml`: the "Offscreen
    smoke" and pixel steps keep their lavapipe ICD discovery and run the same
    tests. The headless job installs no Mesa driver and its render smokes
    skip as today; the macOS "no Vulkan device" pass likewise.
  - `.github/ISSUE_TEMPLATE/bug_report.yml`.
- **Python:** `python/lobole/mcp.py` (autostart spawns `--headless`; the
  server instructions, the `screenshot` tool text and the no-instance advice
  lose the two-mode wording), `client.py` (`instances()` doc), `sdk.py`,
  `replay.py`.
- **Packaging:**
  - `flake.nix`: a wrapped package whose `VK_ADD_DRIVER_FILES` names
    nixpkgs Mesa's lavapipe manifest, found by glob at build time because the
    filename moves between Mesa releases (`ci.yml` says so). `dockerHeadless`
    and the `nix bundle` AppImage are built from it; the default package is
    not. Both then render in software. The bundle could never load a host
    driver (docs/packaging/README.md#the-headless-appimage), so lavapipe is
    its only renderer. The image's closure growth is measured and written
    beside its size figure.
  - The image also renders on the host's GPU when it is given one. It
    carries all of nixpkgs Mesa's Vulkan drivers (radv, anv and lavapipe
    come from the same package), so an AMD or Intel GPU passed in with
    `--device /dev/dri` is found by its own manifest, and the device pick
    already prefers a real GPU to lavapipe. NVIDIA's driver is not in Mesa:
    the NVIDIA container toolkit (`--gpus all`,
    `NVIDIA_DRIVER_CAPABILITIES=graphics,compute`) mounts the host's driver
    into the container under `/usr/lib/x86_64-linux-gnu`, its manifest under
    `/usr/share/vulkan/icd.d` or `/etc/vulkan/icd.d`, where a nix-built
    loader never looks. The image's entry point is a small wrapper that adds
    those manifest directories to `VK_ADD_DRIVER_FILES` and the library
    directory to `LD_LIBRARY_PATH` when they exist, and changes nothing when
    they do not. The image holds no other `/usr/lib`, so that path can only
    load what the toolkit mounted. `ping.renderer` names the device, so a
    client can tell a GPU from lavapipe. The GPU also serves the FEM and
    topology-optimisation compute paths, which use the same device.
    docs/packaging/README.md gets one `docker run` line per vendor.
  - `packaging/appimage/smoke.sh` and `tools/release-smoke.py`: each
    artifact's smoke takes one `screenshot` and compares `ping.renderer`.
- **Docs, when it lands:** `docs/rendering/README.md` (the offscreen section
  becomes the mode's; the ladder and software-restart sections say what this
  mode does instead of `execv`), `docs/architecture.md`,
  `docs/packaging/README.md`, `docs/scripting/README.md`, `rpc.md`, `mcp.md`,
  `docs/performance/README.md`, `docs/ui/testing.md`, `generators/README.md`,
  `README.md`, `AGENTS.md`, `CONTRIBUTING.md`,
  `.claude/skills/lobole-design/SKILL.md`, and CLAUDE.md's "Driving /
  screenshotting" section and test table. About forty documents mention a
  mode; the audit is delegated.

## Verification

- **Nothing renders, nothing is paid.** A new `lazy_renderer_smoke` runs
  default `--headless` with no `LOBOLE_RENDERER`. After edits, `get_state`,
  `measure`, an export and a save, `ping.renderer.state` is `not_started` and
  the log holds no `Rendering:` line. The first `screenshot` writes exactly
  one `Document synced` line and a non-blank picture, and `bodies[].mesh`
  appears. `tests/offscreen_smoke.py`'s two phases move into it.
- **COST, same binary** (docs/ui/testing.md#tests-that-time-things). The same
  smoke launches twice, default and `LOBOLE_RENDERER=none`, and holds
  launch-to-ping CPU time (`/proc/<pid>/stat`) and `VmRSS` equal within the
  noise of repeated pairs: the lazy mode costs what a mode that cannot render
  costs.
- **COST, against today.** `tools/bench.py ab` of the 0.4 binary against this
  one on `startup/headless`, with `memory_peak` recorded: no verdict of
  slower or larger. `first-render/gpu` and `first-render/software` record
  launch to the first `screenshot` answered; the first must not exceed 0.4's
  `startup/offscreen` plus one capture.
- **No device.** `tests/headless_smoke.py` runs under `LOBOLE_RENDERER=none`
  and asserts `no_renderer` where it asserted "unavailable in --headless",
  then that modelling still answers. A batch with a `select_face` in it is
  refused whole (`tests/refused_calls_smoke.py`).
  `tests/startup_failure_smoke.py`'s offscreen half becomes: a
  `LOBOLE_FAULT` at instance creation, the in-process retry lands on
  software, `ping.renderer.fallback` says so, the pid is unchanged and the
  document is intact; with `LOBOLE_SOFTWARE_DRIVER=none` it is refused and
  the session serves on.
- **Loss and rebuild.** `tests/device_loss_smoke.py` and
  `tests/device_rebuild_smoke.py` pass after a lazy start, plus one case:
  `debug_fault device_lost` before any render is refused, since nothing is
  there to lose.
- **Suite time.** `tools/ctest -LE gui` and the CI gui-suite job's pixel step,
  timed before and after on the same machine. The rendering smokes do the
  same device work, moved from launch to first call; the rest do none.
- **Packages.** `docker run` the image and take a screenshot through the
  published port. The `nix bundle` AppImage does the same on a stock Ubuntu
  container (`tools/ci-local.sh`).
- **The image on a GPU.** On a host with an NVIDIA GPU and the container
  toolkit, `docker run --gpus all` the image: `ping.renderer` names the GPU,
  not lavapipe, and a screenshot and a GPU topology-optimisation study both
  run. On a host with an AMD or Intel GPU, the same with
  `--device /dev/dri`. Without either flag it still names lavapipe. CI has
  no GPU, so CI checks only the lavapipe case.

## Risks

- **A driver crash now has a document to lose.** Headless could not crash in
  a driver. The autosave before bring-up and the skip list are the answer; a
  smoke kills the process during bring-up (`LOBOLE_FAULT`) and recovers the
  document from its slot.
- **The loader may not re-read its environment in-process.** The retry
  assumes it does at each `vkCreateInstance`. Proven first, with the
  `LOBOLE_FAULT` cases; if it does not, the retry goes and that case is a
  refusal naming `LOBOLE_RENDERER=software`.
- **The first pixel call is slow on lavapipe and under ASan.** The watchdog
  gets a label for bring-up, and the client timeout is the one place that
  knows.
- **Drawing requests on the old headless path now park.** The answers are the
  same and the timing is not; the headless suite's drawing smokes are the
  check.
- **Memory is held until exit after one screenshot.** `ping` says so;
  `first-render/*` records the peak.

## Order of work

1. `EnsureStarted`, the in-process retry and `renderer.state`, behind
   `--offscreen` as it is: `--offscreen` becomes lazy, nothing else moves.
   `lazy_renderer_smoke` and the fault cases land here.
2. `no_renderer`, `LOBOLE_RENDERER=none`, `renderer_start`, and the
   `NeedsRenderer` gate calling `EnsureStarted`.
3. `--headless` takes the loop; `HeadlessMain` and `RemoteMode::Offscreen`
   go; `--offscreen` is refused. `smoke_app`, the launch sites, tools, CI and
   python move in the same change, which is the one that cannot be split.
4. The bench workloads and the A/B against 0.4.
5. The flake's wrapped package, the image (Mesa's drivers and the NVIDIA
   wrapper), the bundle and their smokes.
6. Docs, and this plan is deleted.
