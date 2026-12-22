# Packaging: building and shipping

How Loböle is built outside a developer's `nix-shell`, and what each
channel delivers. Day-to-day builds (`nix-shell shell.nix --run "cd build &&
ninja …"`) are in the repository's `CLAUDE.md` and `CONTRIBUTING.md`.

| channel | who it is for | recipe | GUI |
|---|---|---|---|
| Nix flake | Nix and NixOS users | `flake.nix` | yes |
| Container image | CI, servers, agents | `flake.nix` `dockerHeadless` | no window; renders on lavapipe or a GPU passed in |
| GUI AppImage | desktop users on glibc 2.35 or newer | `packaging/appimage/` | yes |
| `nix bundle` AppImage | headless use on any distro | `nix bundle --bundler github:ralismark/nix-appimage .#lobole-rendering` | no window; renders on the lavapipe it carries |
| Flatpak | desktop users on any distro | `packaging/flatpak/`, `tools/flatpak-build.sh` | yes |
| Windows | Windows users | `packaging/windows/` (cross-compiled on Linux) | yes |
| macOS app | Apple Silicon Macs on macOS 26 or newer | [`packaging/macos/`](#the-macos-app) | yes |

The Vulkan driver (ICD) is the host's on every channel but macOS, which has
no system Vulkan: [the app](#the-macos-app) carries MoltenVK and the loader.
Every channel needs a working Vulkan driver for the GUI, except the GUI
AppImage, which carries Mesa's lavapipe for a host that has none
([The GUI AppImage](#the-gui-appimage)). A `--headless` instance needs one
only once something asks it for pixels; the container image and the
headless AppImage carry nixpkgs Mesa's Vulkan drivers for that
([The container image](#the-container-image)).

A release is built from one tag by `.github/workflows/release.yml`, which
publishes both AppImages, the Ubuntu `.deb`, the Windows zip and
installer, the macOS `.dmg`, the source tarball, the Python package and the container image ([Releasing](#releasing)). The flake and the
Flatpak are built from the source.

## One version

`VERSION` at the repository root is the version, and the only place it is
written: CMake's `project(VERSION)`, the flake, the Windows packaging and
`pyproject.toml` all read it. The AppStream metainfo's newest `<release>`
must name the same version, which `test_conventions.cpp` checks along with
the absence of a literal anywhere else.

## Releasing

1. Raise `VERSION`, and add the release to the top of `<releases>` in
   `packaging/org.lobole.Lobole.metainfo.xml` with its date and a
   `<description>`. That description IS the release notes: software
   centres show it, and the GitHub release takes the same text
   (`tools/release-notes.py`).
2. Run the full [action matrix](../modeling/README.md#action-matrix) here,
   against the committed baseline (`tools/ctest -C action_matrix -L
   action_matrix -j4`): CI runs only its sample, and a pass that became a
   fail on any face of the corpus is a regression a release should not
   carry. `tools/ci-local.sh --asan` belongs here too (CLAUDE.md).
3. Run the release workflow by hand (`workflow_dispatch`): it builds and
   smokes everything and publishes nothing.
4. Push the tag `v<VERSION>`.

On the tag, `release.yml` refuses a tag that is not `v` + `VERSION` or whose
metainfo release is missing or has no notes. It then builds, in parallel:

- the headless AppImage from the flake (`nix bundle` of
  `.#lobole-rendering`, the bundler pinned by revision);
- the GUI AppImage in `ubuntu:22.04` ([The GUI AppImage](#the-gui-appimage)),
  then run in fresh Ubuntu 22.04, Ubuntu 24.04, Debian 13 and Fedora images,
  windowed as well as headless;
- the container image (`.#dockerHeadless`);

each Linux artifact's smoke (`tools/release-smoke.py --screenshot
--expect-software`) also takes one screenshot, which starts the renderer,
and holds `ping.renderer` to `not_started` before it and a software device
after it;
- the Windows portable zip and installer, cross-built against the flake's
  nixpkgs (`NIX_PATH` is pinned to it, rather than a channel);
- the Ubuntu 26.04 `.deb` ([The Debian package](#the-debian-package)),
  smoked after a clean `apt-get install` of it;
- the macOS `.dmg` on a `macos-26` runner ([The macOS app](#the-macos-app)),
  copied out of the mounted image and smoked with none of the build's
  environment;
- the source tarball ([The source tarball](#the-source-tarball)), and from
  it the AUR package, built, installed and smoked in Arch
  ([Arch Linux (AUR)](#arch-linux-aur));
- the Python sdist and wheel.

**Every one is started before it is published.** `tools/release-smoke.py`
starts it headless (the Windows one under Wine), waits for `ping`, then
makes it model: a 4 mm box must be 64 mm³ (OpenCASCADE works) and a circle
drawn at r 1 and constrained to r 2 must extrude to 8π mm³ (the sketch
solver is linked; a build that loses Boost configures PlaneGCS off without
a word). With `--version` it also checks that the binary's `--version` is
the release's, and with `--calculix`, on the two packages that carry ccx,
that `ping` finds that copy and it solves ([The bundled
CalculiX](#the-bundled-calculix)). The app's own output goes nowhere
unless `LOBOLE_SMOKE_LOG_DIR` names a directory, one log a start; the
release workflow sets it, and a job whose smoke fails uploads it, with the
container's log for the image. Each start is its own process group, and
a stop ends the group and checks the port is free: an AppImage run with
`APPIMAGE_EXTRACT_AND_RUN` is a runtime with the app as its child, and
stopping the runtime alone left the app serving, so the next start on that
port was checked against the old instance (`--self-test`, the
`release_smoke_stop_selftest` test). The two GUI builds also open a window and render one frame
(`app/boots_and_renders`, on Xvfb with Mesa's lavapipe): the AppImage in
fresh images (`packaging/appimage/smoke.sh`), the Windows zip under Wine
from a folder named `Loböle`, as the installer names it
(`packaging/windows/smoke.sh`). Nix's Xvfb and Wine look for GL and Vulkan
drivers only at `/run/opengl-driver`, so on the runner that job links Nix's
Mesa there, as NixOS does; without it Xvfb has no GLX and Wine no Vulkan. The wheel goes through `tests/packaging_smoke.py`, which
builds it from the sdist, as pip does with a PyPI release.

Only when all of that passes does the tag publish: a GitHub release with
every file, `SHA256SUMS`, and the notes; the wheel and sdist to PyPI by
trusted publishing (configured once on pypi.org for project `lobole`,
workflow `release.yml`, environment `pypi`; no token is stored); the image
to GHCR as `lobole-headless:<version>` and `:latest`.

### CI and the package archive

Ubuntu's archive is several servers behind one name, and one that is behind
serves package lists naming versions its pool does not have yet: an install
then fails with `404 Not Found` for a package every other server has. Every
`apt-get install` in the workflows and in `packaging/appimage/` therefore
goes through `tools/apt-retry`, which on a failure waits 30 s, runs
`apt-get update` again and retries, three tries in all. The container steps
that run before checkout, when the script is not there yet, define the same
loop inline as `retry`.

**Cachix.** With the repository variable `CACHIX_CACHE` (the cache's name)
and the secret `CACHIX_AUTH_TOKEN` set, every nix job in the workflow pulls
from and pushes to that cache. Without them it builds OpenCASCADE and
Netgen from source, which is slow but correct.

## The install layout

CMake's `install()` rules define the layout every packager uses:
`bin/lobole`; the shared libraries `libplanegcs.so` and
`libdesigner_adaptive.so` under the library directory, found through an
`$ORIGIN`-relative RUNPATH; runtime data (shaders, fonts, the HDRI, the
standard-parts tables) under `share/lobole`; and the `.desktop` file,
AppStream metainfo (`LOBOLE_INSTALL_METAINFO`, default ON) and icons (SVG
and a 256×256 PNG) under their standard `share/` locations. The metadata
sources are in `packaging/`; the icons are made from the master mark by
`generators/logo/brand.py` ([assets/brand](../../assets/brand/README.md)).

The desktop entry launches `lobole %f`: a lone path on the command line is
opened as `--file` opens it (a project, or a CAD file imported), so "Open
With" and a file dropped on the launcher reach the app. No MIME type is
registered for projects. A project is a `.lob` FOLDER, and file managers type
every directory `inode/directory` whatever its name, so no shared-mime-info
glob can make one open on a double-click
([versioning](../versioning/README.md#the-dsgn-extension)).

**Every shared library the app links needs its own `install()` rule.** Every
test runs from the build tree, where the libraries sit beside the binary, so
a missing rule only shows in an installed build, as `cannot open shared
object file` at start. To check, `cmake --install` to a scratch prefix and
`ldd` the result.

At run time `RuntimePaths` (`src/common/RuntimePaths.{h,cpp}`) resolves:

- **read-only data**: `LOBOLE_DATA_DIR` if set, else the staged build-tree
  directories beside the executable, else `../share/lobole` relative to it;
- **per-user directories**, never beside the executable (read-only under
  Nix, Flatpak and an installed prefix): `UserConfigDir` (settings),
  `UserStateDir` (autosaves, recent projects, the instance registry, import
  staging), `UserCacheDir` (the precomputed IBL maps). On Linux these are
  `$XDG_CONFIG_HOME` / `$XDG_STATE_HOME` / `$XDG_CACHE_HOME` + `/lobole`,
  falling back to `~/.config`, `~/.local/state`, `~/.cache`. On Windows,
  which has neither `$HOME` nor `XDG_*`, they are
  `%LOCALAPPDATA%\Lobole\{config,state,cache}`, never `%TEMP%`, which
  Windows sweeps.

## Crash reports

A session that ends badly leaves a folder the user can zip and send, and the
next start says so (docs/architecture.md#crashes-and-stalls). Nothing is
sent anywhere; `Help ▸ Crash reports…` opens the folder, which is under the
per-user state directory:

| OS | where |
|---|---|
| Linux | `$XDG_STATE_HOME/lobole/crashes/`, else `~/.local/state/lobole/crashes/` (the Flatpak's own `~/.var/app/<id>/.local/state/lobole/crashes/`) |
| Windows | `%LOCALAPPDATA%\Lobole\state\crashes\` |
| macOS | `~/.local/state/lobole/crashes/`, as Linux without `XDG_STATE_HOME` |

Each report holds `report.txt` (what happened, the build, the raw stack),
`session.log`, copies of that session's autosaves and, on Windows,
`crash.dmp`. A release build ships no line numbers and the Windows build no
in-process symbolizer, so the raw frames are module + offset:
`tools/symbolize-crash.py report.txt BINARY` names them against the
unstripped binary of the build the report's `Build:` line names (the mingw
`x86_64-w64-mingw32-addr2line` for `lobole.exe`). On macOS the POSIX handler
prints its backtrace and the next start collects the report (`lobole
--crash-test`); `symbolize-crash.py` has not been tried on a Mac binary.

## When it will not start

A start that cannot get a window and a graphics device says why, in words,
and exits with code **3** (docs/architecture.md#when-the-renderer-cannot-start):
on stderr, in the session log, in `last-startup-failure.txt` in the state
directory above (`%LOCALAPPDATA%\Lobole\state\` on Windows), and — for a
desktop launch, which has no terminal — in a native box: `MessageBoxW` on
Windows; `zenity`, else `kdialog`, else a desktop notification naming the
file on Linux. The next start that draws a window says it once. The message
is what to read first; by what it names:

- **Before any of these, on Linux**: a start that cannot get a hardware
  renderer restarts itself on Mesa's lavapipe where that is installed, and
  says so for as long as it lasts — a modal at each start, a `Software
  rendering` notice in the menu bar, what to do about it
  (docs/rendering/README.md#software-rendering-when-the-gpu-will-not).
  `LOBOLE_SOFTWARE_DRIVER=none` turns that off for the report below. A
  driver that crashed a start is left out of the next ones until it changes
  (Preferences ▸ Performance ▸ Try this device again).
- **"create the Vulkan instance", "load Vulkan", "find a graphics device"**:
  no Vulkan driver works here. Install or update the GPU driver and the
  Vulkan loader — Debian and Ubuntu `libvulkan1 mesa-vulkan-drivers`, Fedora
  `vulkan-loader mesa-vulkan-drivers`, Arch `vulkan-icd-loader` and
  `vulkan-intel`, `vulkan-radeon` or `nvidia-utils`; on Windows the driver
  from the GPU's maker, since the one Windows installs often has no Vulkan.
  In a virtual machine, turn on 3D acceleration.
- **"create the graphics device", "set up the swapchain"**: every device was
  tried and failed (the message lists each). A driver update usually fixes
  it. Where lavapipe is installed the start has already restarted on it, so
  this report means software rendering failed too, or was turned off
  (`LOBOLE_RENDERER`, `LOBOLE_SOFTWARE_DRIVER=none`). Only the GUI AppImage
  carries a lavapipe of its own; stock Windows has none.
- **"start the windowing system", "open the main window"**: no desktop
  session reached the app (`DISPLAY` / `WAYLAND_DISPLAY`).
- **Anything that crashes before the window draws** — a preference, a
  layout: `lobole --safe-mode` starts on default settings and layout and
  writes neither, and two such crashes in a row start it by themselves
  (docs/ui/settings.md#safe-mode).
- **No window needed?** `lobole --headless --remote 0` serves the scripting
  surface with no window, and needs a GPU (or Mesa's lavapipe) only when
  something asks it for a picture.

Landing on a lesser device than the best one present is not a failure: the
app says so once, keeps a notice in the menu bar, and Help ▸ About names the
device. A device that stops working mid-session (a driver reset, an eGPU
unplugged) is rebuilt in place and the session goes on
(docs/rendering/README.md#rebuilding-the-device); only when that fails, or
the device is lost again within 60 s, is the work saved, a report written
and a restart offered (docs/rendering/README.md#a-lost-device).

The release smokes check the first case on every package:
`packaging/appimage/smoke.sh` and `packaging/windows/smoke.sh` start the app
with `VK_ICD_FILENAMES=/nonexistent` and `LOBOLE_NO_DIALOG=1` (and, on the
AppImage's Mesa lane, `LOBOLE_SOFTWARE_DRIVER=none`), expecting exit 3 and
the failure file; the AppImage smoke runs it once more without
`LOBOLE_NO_DIALOG`, `zenity`, `kdialog` or a session bus, to show the chain
ends at the file rather than a hang. Before that, its Mesa lane checks the
restart: the same environment without `none` answers `ping` restarted on
lavapipe and passes `app/boots_and_renders`; its lanes without a driver
check that the window renders on the lavapipe it carries
([The GUI AppImage](#the-gui-appimage)).

## The Nix flake

`flake.nix` pins nixpkgs (`nixos-unstable`, OpenCASCADE 7.9.3) and the five
git submodules (imgui, imgui_test_engine, nativefiledialog-extended, clipper2,
manifold) as `flake = false` inputs, so `nix build` needs no `?submodules=1`.
`tests/flake_submodules_gate.py` fails when one of those revisions differs
from the commit the repository records for the submodule; a missing
clipper2 does not fail the build, it configures CAM off. PlaneGCS, libarea
and the fonts are vendored in-tree.

- `packages.x86_64-linux.default` (= `lobole`): a Release build of the app
  only, tests off, installed through the CMake install phase. Netgen is
  `nix/netgen-lean.nix`: built without MPI, Python and its GUI, which Loböle
  never uses and which would otherwise pull numpy and a Fortran compiler into
  the runtime closure through metadata references.
- `packages.x86_64-linux.lobole-rendering`: `lobole` wrapped so the loader
  also reads nixpkgs Mesa's Vulkan drivers (`VK_ADD_DRIVER_FILES`: lavapipe,
  radv, anv), found by glob at build time because their file names move
  between Mesa releases. The headless AppImage and the image are built from
  it; the default package is not, since on NixOS `/run/opengl-driver` is the
  right driver set.
- `packages.x86_64-linux.dockerHeadless`: a layered OCI image running
  `lobole --headless --remote 8437 --remote-bind-all`
  ([The container image](#the-container-image)). The RPC server is
  unauthenticated and loopback-only by default; `--remote-bind-all` is right
  inside a container's namespaced network, and the port should not be
  published to a network you do not trust. A release tag builds it, smokes
  it and pushes it to GHCR ([Releasing](#releasing)).
- `checks.x86_64-linux.headless`: builds the app, `designer_tests` and
  `femgpu_tests` and runs `ctest -LE gui` in the sandbox with a clean
  `$HOME` and GPU topology disabled (`LOBOLE_TOPO_GPU=0`).
- `devShells.x86_64-linux.default`: `nix develop`, the same toolchain as
  `nix-shell shell.nix` plus validation layers and the Python tooling.

OpenCASCADE is built with the patches in `nix/patches/`, through the
overlay in `nix/occt-overlay.nix` that `shell.nix` and the flake both
apply, so netgen links the same patched library. The Flatpak manifest and
`packaging/windows/occ-cross.nix` apply the same files, and
`packaging/appimage/deps.sh` too; a new patch goes in all four, and into
the list each writes to the install's `share/lobole/occt-patches` (what
`occpatch::Carries` and `ping`'s `occ_patches` read). Two make a Shell's
result independent of memory addresses (one is upstream's OCCT#1600,
backported) and one lets its deadline stop the offset's intersections
([modeling](../modeling/README.md#a-reshaping-feature-keeps-only-a-valid-solid));
the other three turn a fillet that never returned and three faults inside
the kernel into ordinary failures
([modeling](../modeling/README.md#a-caught-kernel-fault)), each written up
for upstream in `nix/patches/upstream/`. The seventh is upstream's
OCCT#980 without its header changes: a per-thread error-handler stack, so
that booleans on many threads stop queueing on one mutex
([performance](../performance/README.md#the-kernels-error-handler-lock)).
The eighth frees the face classifier a pave filler's context allocates when
its constructor throws, a leak LeakSanitizer reported on every failed
intersection (`nix/patches/upstream/inttools-fclass2d-leak.md`), and the
ninth bounds the probe a fillet makes for a non-degenerate normal, which
ran for minutes along a spline with a spiked pole
([modeling](../modeling/README.md#a-caught-kernel-fault),
`nix/patches/upstream/fillet-orientation-probe.md`).
The tenth keeps a STEP's read-time p-curve projection local
([interchange](../interchange/README.md),
`nix/patches/upstream/pcurve-bounded-newton.md`), and the eleventh lets
`BRepLib::FindValidRange` cross a hyperbola's slow stretch in doubling
steps, where a boolean of two drill points a micron apart walked it for a
minute (`nix/patches/upstream/findvalidrange-branch-step.md`).
The Debian package builds against Ubuntu's own OpenCASCADE and carries
none.
Patching OpenCASCADE means nixpkgs' binary cache no longer has it: the first
`nix-shell` on a machine compiles OpenCASCADE and netgen.

On NixOS the loader finds the host driver through `/run/opengl-driver`.
Elsewhere a Nix-built Vulkan app cannot see the system's driver, so the
window needs [nixGL](https://github.com/nix-community/nixGL)
(`nixGL lobole`); headless runs anywhere, and `.#lobole-rendering` renders
there on lavapipe.

### The container image

`nix build .#dockerHeadless && docker load < result` makes
`lobole-headless:latest`: `--headless --remote 8437 --remote-bind-all`, the
app's runtime closure, busybox and the TLS roots, no Python. It renders
when asked: the first screenshot brings the renderer up
([rendering](../rendering/README.md#starting-the-renderer-when-first-asked))
on the best device it can see, and `ping.renderer` names it, so a client
can tell a GPU from lavapipe.

```
docker run --rm -p 8437:8437 lobole-headless:latest                    # lavapipe (CPU)
docker run --rm -p 8437:8437 --device /dev/dri lobole-headless:latest  # AMD or Intel GPU (radv, anv)
docker run --rm -p 8437:8437 --gpus all \
  -e NVIDIA_DRIVER_CAPABILITIES=graphics,compute lobole-headless:latest # NVIDIA GPU, toolkit's runtime
docker run --rm -p 8437:8437 --device nvidia.com/gpu=all \
  lobole-headless:latest                                                # NVIDIA GPU, toolkit's CDI spec (NixOS)
```

It carries all of nixpkgs Mesa's Vulkan drivers (lavapipe, radv and anv come
from the same package), so an AMD or Intel GPU passed in with `--device
/dev/dri` is found by its own manifest, and the device pick prefers a real
GPU to lavapipe. NVIDIA's driver is not in Mesa: the NVIDIA container
toolkit mounts the host's. Where it puts it depends on the host:

- **A conventional distribution** (Ubuntu): the libraries under
  `/usr/lib/x86_64-linux-gnu`, the Vulkan manifest under
  `/usr/share/vulkan/icd.d` or `/etc/vulkan/icd.d`, and glvnd's EGL vendor
  manifest under `/usr/share/glvnd/egl_vendor.d`. The image's loader reads
  `/usr/share/vulkan/icd.d` itself (`XDG_DATA_DIRS` is unset, so it is the
  default `/usr/local/share:/usr/share`) but not `/etc/vulkan/icd.d`, and
  its glibc never reads `/etc/ld.so.cache`, which the toolkit's ldconfig
  hook writes.
- **NixOS** (`hardware.nvidia-container-toolkit`): the CDI spec mounts the
  driver's store path at the same path and the host's `/run/opengl-driver`
  over the container's, so the loader's own `/run/opengl-driver` search
  finds the manifest, whose `library_path` is absolute. No `/usr` at all.

The image's entry point is a small wrapper (`imageEntry` in `flake.nix`)
that covers both: a manifest in `/etc/vulkan/icd.d` goes into
`VK_ADD_DRIVER_FILES` (one in `/usr/share/vulkan/icd.d` is not added again:
the GPU would be listed twice), `/usr/lib/x86_64-linux-gnu` goes on
`LD_LIBRARY_PATH` when it exists (the image holds no other `/usr/lib`, so
that path can only load what the toolkit mounted), and so does the image's
own libglvnd, always. That last one is not optional: NVIDIA's Vulkan driver
(`libGLX_nvidia`) opens glvnd's `libEGL.so.1`, which no toolkit mounts, and
without it the driver refuses `vkCreateInstance` (the loader logs `Could not
get 'vkCreateInstance' via 'vk_icdGetInstanceProcAddr'` with
`VK_LOADER_DEBUG=driver`) and the pick lands on lavapipe with no other sign.
On NixOS the driver's RPATH names the host's libglvnd, which is not in the
container either. The GPU also serves the FEM and topology-optimisation
compute paths, which use the same device; a host that passes both
`/dev/dri` and an NVIDIA GPU offers both, the pick prefers the discrete
one, and `set_settings {gpu_device}` before the first pixel call chooses
([rendering](../rendering/README.md#the-device-ladder)).

CI has no GPU, so the release checks only the lavapipe case. By hand, on a
laptop with an Intel Arc iGPU and an RTX 4060: `--device /dev/dri` renders
on the Intel GPU; the NVIDIA GPU was passed in by hand, its device nodes and
the mounts `nvidia-ctk cdi generate` and the NixOS module list, in both
layouts above. In each, `ping.renderer` names the RTX 4060, a screenshot is
byte-identical to a dev build's natively on it, and a topology study
solves on it (`solver: gpu: NVIDIA …`); with the entry point that lacked
libglvnd, both landed on lavapipe. Under the toolkit itself, on NixOS
(`hardware.nvidia-container-toolkit.enable`, Docker's CDI,
`--device nvidia.com/gpu=all`), the same image needed no change:
`renderer_start` names the RTX 4060 as a discrete device with ray tracing
and no fallback, a fitted part renders, and a topology study solves on it.

**The binary cache** is `eliasaronson.cachix.org`, which the flake's
`nixConfig` names: Nix asks before using it, or `--accept-flake-config`
skips the question. The release workflow fills it (the repository variable
`CACHIX_CACHE` and the secret `CACHIX_AUTH_TOKEN`, [Releasing](#releasing)),
so a released commit downloads in a minute; a later `main` still finds
OpenCASCADE and Netgen there and builds only the app.

## GCC 16 and IPA-CP clones

GCC 16.2 at `-O3` miscompiles OpenCASCADE's `BRepClass3d_SClassifier.cxx`,
natively and in the mingw cross build alike. It clones
`NCollection_UBTree::Select` for the line selector, devirtualized, and sends
the point selector's recursion into that clone, so
`BRepClass3d_BndBoxTreeSelectorLine::Accept` runs on the point selector and
reads a curve from past its end. Every point-in-solid test can call through
a garbage vtable in `Extrema_ExtCC::Perform`: on Windows a Hole crashed
(`tests/fuzz/cases/crash-181.jsonl`, 'H6'), on Linux every boolean's
refusal check did, and 66 headless tests with it. `-O2`, or `-O3` without
the cloning, is right; GCC 15 is right.

So OpenCASCADE is built with `-fno-ipa-cp-clone` (`nix/occt-overlay.nix`,
`packaging/windows/occ-cross.nix`), and so is the app under GCC 16 or newer
(`CMakeLists.txt`; `cross-app.nix` for Windows), because it instantiates
the same templates from OpenCASCADE's headers. The Flatpak's SDK compiler is
older and needs neither. nixpkgs moved to GCC 16 under a build tree
configured before the move: CMake keeps the library paths it found, so such
a tree still links the GCC 15 OpenCASCADE and passes, and the next fresh
configure is the one that crashes. The miscompile is not reported to GCC.

## OpenCASCADE 7.6

Ubuntu 24.04 ships 7.6; development is against 7.9. CI builds a stock
`ubuntu:24.04` container on every push, which pins what differs on 7.6:

- **No PLY export**: `RWPly_CafWriter` arrived in 7.7, so PLY refuses and
  names the version.
- **No STEP of a mesh body**: 7.6's STEP writer crashed on a face that
  carries only a triangulation, so `export_step` refuses one by name there
  ([mesh bodies](../interchange/README.md#mesh-bodies));
  `tests/test_mesh_writers.cpp` runs its STEP and PLY checks from 7.7 only.
- **Two tests fail** where the kernel changed by 7.9 (`Assembly import
  plan…`, `Shell that removes no material…`); the features work.
- **Some booleans are wrong**, such as a sphere touching a cylinder's floor
  at one point. `fuzz_seeds_smoke` lists those seeds by the `occ` version
  `ping` reports and expects them to keep failing; `fuzz_corpus_smoke` and
  `tools/kernel_cases.py` (`OLDER_KERNEL`: a cone's volume) do the same.
- **A STEP edge drawn on a line from thousands of kilometres away** still
  gives an invalid body, which 7.9 reads right, and a steep draft of a
  shelled box is refused. Their tests skip, saying so.
- **A Fillet of every edge round a modelled thread** (42 rounds on
  `v173-thread-flank`), 9 s on 7.9, had not finished after 25 minutes. Its
  test skips.

For full parity use Ubuntu 26.04, Nix or the Flatpak.

## The GUI AppImage

A conventional AppImage, not a Nix bundle: built on the oldest glibc it
supports, with every library inside except glibc and the graphics stack,
which come from the host. That is the split the [headless
AppImage](#the-headless-appimage) cannot make, and why this one opens a
window. It has no sandbox, so the terminal panel, git and ffmpeg are the
user's own, unlike in the [Flatpak](#the-flatpak).

- `packaging/appimage/build.sh VERSION OUTDIR` runs as root in a fresh
  `ubuntu:22.04` (glibc 2.35), the oldest Ubuntu LTS in standard support,
  which is what the [AppImage catalog](https://appimage.github.io) tests
  on. It runs on that glibc and newer: Ubuntu 22.04+, Mint 21, Debian 12,
  Fedora 36+, Arch. The compiler is gcc 13 from the
  `ubuntu-toolchain-r/test` PPA; 22.04's gcc 11 cannot build the C++23
  here.
- Everything comes from apt except what 22.04 lacks or has too old, which
  `packaging/appimage/deps.sh` builds into `/opt/lobole-deps`: OCC
  `V7_9_3` (22.04 has 7.5) with the patches in `nix/occt-overlay.nix`,
  Netgen `v6.2.2605`, Spectra `v1.0.1`, libvterm `v0.3.3` (22.04's 0.1
  predates the selection API the terminal uses) and glslc from shaderc
  `v2026.4`, each checked against its commit, OCC and Netgen with the
  Flatpak manifest's flags. The release caches that prefix on `deps.sh`
  and the patches.
- The C++ runtime is the toolchain PPA's (`GLIBCXX_3.4.35`), newer than
  22.04's (`3.4.30`), and cannot simply be bundled: the host's graphics
  driver loads into the process and may need a `libstdc++` newer than ours
  (Mesa links LLVM). So `libstdc++` sits outside every rpath, in
  `usr/lib/runtime`, and the AppImage's entry point
  (`packaging/appimage/AppRun`) puts it on the library path only where the
  host's lacks the newest `GLIBCXX_` version the bundled one defines.
  Fedora's is newer and is used; 22.04's and 24.04's are older and the
  bundled one is. That is why the AppImage catalog's lint warns "Blacklisted
  file libstdc++.so.6": its excludelist assumes the host's is new enough,
  which on 22.04 it is not. `libgcc_s` is the host's: nothing in the
  AppImage imports a symbol version newer than `GCC_4.3.0`, and stock
  22.04's defines up to `GCC_12.0.0` (as the gcc 12 runtime of Debian 12
  and Fedora 36 does); `build.sh` fails the build if a newer import
  appears.
- **Software Vulkan for a host with no driver.** The AppImage carries Mesa's
  lavapipe from 22.04's `mesa-vulkan-drivers` (`libvulkan_lvp.so`, deployed
  by linuxdeploy with `libLLVM-15` and its other libraries; their copyrights
  in `usr/share/doc`), its manifest in `usr/share/lobole/vulkan/icd.d` with
  a `library_path` relative to it. AppRun ADDS it to the host's drivers
  (`VK_ADD_DRIVER_FILES`, from wherever the AppImage is mounted), never in
  their place, and not when the user chose the drivers (`VK_DRIVER_FILES`,
  `VK_ICD_FILENAMES`) or set `LOBOLE_SOFTWARE_DRIVER=none`. The device
  ladder puts every hardware device before it
  ([rendering](../rendering/README.md#the-device-ladder)), so a host with a
  GPU renders on the GPU: on an RTX 4060 the AppImage lands on it, ray
  tracing on and no notice, with lavapipe listed as a lower rung (about
  0.2 s more to the first answer, the loader opening it). A host with no
  driver renders on the CPU with the `Software rendering` notice, ray
  tracing off. A loader as old as 22.04's (1.3.204, and the bundled one)
  ignores `VK_ADD_DRIVER_FILES`: there the start finds no device and the
  [software restart](../rendering/README.md#software-rendering-when-the-gpu-will-not)
  takes the same manifest (it searches the data directory after the
  host's) and renders, as a fallback, with its notice. It costs about
  45 MB: the AppImage went from 63 MB to 108 MB, most of it libLLVM and
  ICU's data, which LLVM's `libxml2` links.
- What the AppImage catalog's lint and AppImageHub read: inside the
  AppImage the metainfo is `usr/share/metainfo/org.lobole.Lobole.appdata.xml`
  (the lint looks only for `*appdata.xml`), and `build.sh` runs
  `appstreamcli validate-tree` on the AppDir as the catalog does; the
  top-level icon and `.DirIcon` are the 256 px PNG (linuxdeploy picks the
  SVG), which file managers use for the thumbnail.
- linuxdeploy (a pinned release, checksum checked) copies the libraries and
  sets rpaths; its excludelist leaves glibc, libGL, X11 and xcb to the host.
  We also leave the Vulkan loader to the host where it has one, so the
  host's finds the host's drivers — but bundle the Khronos loader
  (Apache-2.0, `libvulkan1`'s, its copyright in `usr/share/doc/libvulkan1`)
  in `usr/lib/runtime-vulkan`, outside every rpath, which AppRun puts on
  the library path only when the host has no `libvulkan.so.1`. Without it
  a host with no Vulkan packages (a VM, the catalog's test machine) ended
  the app in the dynamic linker before `main`: no report, no exit 3, and no
  `--headless`. With it the app starts and `--headless` works. And D-Bus: bundled, it brought `libsystemd` and `libgcrypt`
  without the `libgpg-error` the excludelist keeps out, and Debian 13 failed
  to start it. appimagetool (pinned) packs it with the static runtime, so
  the host needs FUSE but not `libfuse2`, and no user namespaces.
- `packaging/appimage/smoke.sh APPIMAGE VERSION` installs only what a
  desktop already has (the Vulkan loader with Mesa, X11, fontconfig,
  D-Bus) plus Xvfb and python3 (3.11 where `python3` is older, as on
  22.04: the SDK needs it, the app does not), runs `tools/release-smoke.py`, then opens
  the window on Xvfb for `app/boots_and_renders`, then the software
  restart and the no-driver report (above). `--no-vulkan` is the second
  lane: X11, fontconfig, D-Bus and python with neither the loader nor a
  driver; `--no-driver` the third, the loader and no driver. Each fails if
  the image has what it must not, so neither can pass as the first lane,
  and no container has a GPU. Both run `tools/release-smoke.py` over
  `--headless`, then `release-smoke.py --software-device`: a hidden window
  must come up on a software device with ray tracing off, keep a saved
  part through an open, and write a screenshot (kept in
  `$LOBOLE_SMOKE_LOG_DIR`, else `/tmp`); then `app/boots_and_renders`, and
  with `LOBOLE_SOFTWARE_DRIVER=none` exit 3 and a report naming the driver
  packages. The release runs `--no-vulkan` on 22.04 and `--no-driver` on
  22.04 (the old loader: through the restart) and 24.04 (directly).
  Containers have no FUSE, so it runs with `APPIMAGE_EXTRACT_AND_RUN=1`.
- NixOS runs no generic AppImage without `appimage-run`; Nix users have the
  flake.

To build and smoke one here as the release does: `tools/ci-local.sh
--appimage` (the build in `ubuntu:22.04`, then every image and lane of the
`appimage-smoke` matrix, read from release.yml; the deps prefix, work tree,
ccache, AppImage and smoke logs are kept in `.ci-local/appimage/`). By
hand: `docker run --rm -v "$PWD:/src:ro" -v "$PWD/dist:/out" ubuntu:22.04
/src/packaging/appimage/build.sh <version> /out` (the first build is about
an hour, most of it OpenCASCADE and shaderc; mount a directory at
`/opt/lobole-deps` to keep that between runs).

### Updating the AppImage

The GUI AppImage carries update information
(`gh-releases-zsync|<owner>|<repo>|latest|lobole-*-x86_64.AppImage.zsync`,
from `GITHUB_REPOSITORY` in CI), and each release publishes its `.zsync`
beside it. AppImageUpdate, and the launchers built on it (AppImageLauncher,
Gear Lever), use the two to update the file in place, fetching only the
blocks that changed. `packaging/appimage/build.sh` embeds it with
`appimagetool -u` and writes the `.zsync` (with `zsyncmake` when
appimagetool did not); `packaging/appimage/smoke.sh` reads it back through
the runtime's `--appimage-updateinformation` and fails without it.

The file-name pattern is fixed inside every released AppImage: a release
that renamed the file would leave the copies already out there finding no
update. The headless AppImage is a Nix bundle and carries none.

## The headless AppImage

`nix bundle --bundler github:ralismark/nix-appimage .#lobole-rendering`
closure-packs the flake's package, with nixpkgs Mesa's Vulkan drivers
([The container image](#the-container-image)), into a self-contained
AppImage. It runs `--headless`, `--remote` and the document engine on any
distro, and renders when asked on the lavapipe it carries: it could never
load a host driver, so lavapipe is its only renderer. **It cannot run the
windowed GUI, on any distro**: a Vulkan app and the host GPU driver must
share one glibc in one process, and the bundle carries its own newer glibc.
With the bundle's glibc in charge the host driver's `.so` cannot be found;
with the host's, the bundle's own libraries fail on their newer glibc
symbols. On NixOS the bundle's `/nix/store` mount also shadows
`/run/opengl-driver`, so every ICD dangles. The [GUI
AppImage](#the-gui-appimage) leaves glibc to the host instead. This one
stays for where that one cannot run: a server with no Vulkan loader, or a
glibc older than 2.35. A release builds it and smokes it headless
([Releasing](#releasing)).

What it needs from the host, measured in a stock `ubuntu:24.04` container:
`/dev/fuse` (no `libfuse2`: the runtime is static) and unprivileged user
namespaces, because its launcher bind-mounts the bundle's `/nix` in one.
Without FUSE, `APPIMAGE_EXTRACT_AND_RUN=1` extracts instead, but still
needs the namespace. So it does not run in a default Docker container (use
the container image there), and on Ubuntu 23.10 and later, which restrict
unprivileged user namespaces through AppArmor, it needs
`sysctl kernel.apparmor_restrict_unprivileged_userns=0` — what the release
workflow sets on its Ubuntu runner before the smoke. No Ubuntu desktop has
run it yet.

## The Debian package

A `.deb` for **Ubuntu 26.04 only**, the first release whose OpenCASCADE
(7.9.2) matches ours; 24.04's 7.6 has different library names and the
faults [above](#opencascade-76). It is the [install layout](#the-install-layout)
under `/usr`, built by CPack (`-DLOBOLE_PACKAGE_DEB=ON
-DCMAKE_INSTALL_PREFIX=/usr`, then `cpack`) against Ubuntu's own libraries,
so it uses the system's Vulkan driver and is the full GUI, FEM meshing
and modal analysis included (Netgen and the header-only Spectra).

- **Depends** comes from `dpkg-shlibdeps`, read off what the binary links,
  so it cannot drift from the link line. By hand only what is run rather
  than linked: Recommends `mesa-vulkan-drivers, git`; Suggests
  `ffmpeg, python3, calculix-ccx` (CalculiX, which a static study can be
  solved on: [simulation](../simulation/README.md#calculix)), which the
  `.deb` leaves to apt rather than bundling. The Nix shell carries
  `calculix-ccx` and CI installs it on both Ubuntu images, so the
  `[calculix]` tests run on 2.23 and 2.21.
- **Netgen** is Ubuntu's `libnglib-dev`. Its `NetgenConfig.cmake` checks
  that every target's file exists, the `netgen` binary and the Python
  modules included, and stops configure without them, so the build also
  installs `netgen` and `python3-netgen`; the package links `libnglib`
  and `libngcore` alone. The `ubuntu:26.04` CI job installs the same, so
  the FEM tests run against the Netgen the package ships with.
- A release builds it in one `ubuntu:26.04` container and installs it in
  a fresh one with `apt-get install ./lobole_<version>-1_amd64.deb`, which
  resolves Depends as a user's machine does, then runs
  `tools/release-smoke.py` on `/usr/bin/lobole`.

It is a download, not an apt repository: no updates arrive by themselves.
A PPA or a repository of our own would be the next step.

## The source tarball

`tools/source-tarball.sh <version> <dir>` writes
`lobole-<version>-src.tar.gz`: the repository at HEAD with each submodule
at the commit HEAD records for it, from `git archive` (never the working
tree), gzipped without a timestamp, so one commit gives the same bytes. It
has no `.git`, so it carries `.lobole-commit`, which CMake reads for About's
build commit when git cannot answer. A release attaches it, so a packager
names one file and one checksum instead of pinning every submodule again.

## Arch Linux (AUR)

`packaging/aur/PKGBUILD` builds the release's source tarball against Arch's
own packages (OpenCASCADE 7.9 is in its repositories) with
`-DLOBOLE_BUILD_TESTS=OFF`, as every packaging build does: the test tree
would fetch Catch2 during the build. A release fills in `pkgver` and the
tarball's checksum, builds it with `makepkg` in an `archlinux` container,
installs it and runs `tools/release-smoke.py`, and keeps the `PKGBUILD` and
`.SRCINFO` as the `aur` artifact. Arch has neither Netgen nor Spectra in its
repositories, so the package has no FEM meshing or modal analysis.

Publishing is pushing those two files to `aur.archlinux.org/lobole.git`
from an AUR account with an SSH key; nothing does that yet.

## The Flatpak

`packaging/flatpak/org.lobole.Lobole.yaml`, built and
user-installed by `tools/flatpak-build.sh` (user mode through `nix-shell`, no
root and no system Flatpak service needed; `--run` launches the result). It
builds against the Freedesktop 24.08 runtime and SDK, not the Nix
derivation. The first build compiles OpenCASCADE from source (tens of
minutes); the script passes `--ccache`, so reruns are fast. Work and state
directories live outside the repository, because the app module's `type:
dir` source would otherwise copy them into itself.

- Modules built from source: OpenCASCADE `V7_9_3` (Draw off, since the SDK
  has no Tk; Visualization on, because the app links `TKVCAF` → `TKV3d`;
  RapidJSON on for the glTF writer), Netgen `v6.2.2605` (OCC on; GUI, Python
  and MPI off), and glm, glfw (X11 only), spdlog, nlohmann_json, Eigen,
  Spectra, RapidJSON and Boost. imgui, nativefiledialog-extended and PlaneGCS
  build with the app. The SDK itself provides gcc, glslc, Vulkan headers,
  freetype, dbus and X11.
- **Boost must be a real install**, not a header copy: `find_package(Boost)`
  is quiet, and without it the PlaneGCS sketch solver is silently disabled.
  The manifest `b2 install`s the `system` library to get `BoostConfig.cmake`.
- The app module passes `LOBOLE_BUILD_TESTS=OFF` so configure does not try
  to fetch Catch2 inside the offline sandbox.
- The SDK's gcc ships without `libstdc++exp`, so CMake defines
  `HAVE_STDCXX_STACKTRACE` only when `std::stacktrace` links, and the crash
  handler otherwise falls back to glibc `backtrace()`.
- finish-args: `--share=ipc`, `--socket=x11`, `--device=dri`,
  `--filesystem=host`, and `--share=network` so the `--remote` RPC server
  is reachable from host clients.
- **X11, not `fallback-x11`.** GLFW is built X11-only. `fallback-x11` grants
  X11 only when no Wayland session is running, so on a Wayland desktop the
  app got no `DISPLAY` and never opened its window; `--socket=x11` reaches
  Xwayland there.
- The local build turns off AppStream metainfo
  (`-DLOBOLE_INSTALL_METAINFO=OFF`) and deletes the SVG icon in
  `post-install`: a bare `nix-shell` lacks the gdk-pixbuf loaders that
  `appstreamcli compose` and `flatpak build-export`'s icon check need.
- File dialogs go through `xdg-desktop-portal`, which the app already uses.
- The host's `ffmpeg` is not on `PATH` inside the sandbox, so motion video
  export to mp4, webm or gif needs an `ffmpeg` inside it; without one the
  export refuses by name (`ping`'s `features.ffmpeg` is false) and PNG frames
  still work. If ffmpeg is ever bundled, it must be an LGPL build shipped
  with a source offer. A host `ccx` is not visible either, so CalculiX is
  built inside ([The bundled CalculiX](#the-bundled-calculix)).

## Windows

The whole toolchain is in `packaging/windows/` and runs on Linux through
nixpkgs cross (`pkgsCross.mingwW64`), taken from `<nixpkgs>` on the
`NIX_PATH` rather than the flake's pin. No Windows machine or MSVC is
involved.

```
nix-build packaging/windows/cross-app.nix --cores 8   # bin/ + share/
nix-build packaging/windows/installer.nix             # portable .zip + NSIS setup.exe
```

`--cores 8`: at full parallelism the cross build runs out of memory mid-link
on a 30 GB machine.

- **`occ-cross.nix`** builds OpenCASCADE with Draw and Visualization off:
  stock nixpkgs pulls Tcl/Tk (and through them bash) for Draw, which do not
  build for Windows.
- **No IPA-CP clones** (`-fno-ipa-cp-clone`, OpenCASCADE and the app):
  [GCC 16 and IPA-CP clones](#gcc-16-and-ipa-cp-clones).
- **Boost is headers only**: Boost's own cross-build fails on its MPI
  component, so a hand-written `BoostConfig.cmake` exposes the
  `Boost::boost` interface target.
- `allowUnsupportedSystem` for header-only libraries that do not list mingw;
  spdlog's tests are off; `mingw_w64_pthreads` for imgui_test_engine.
- **`installer.nix` copies with `cp -rL`**: several DLLs nix puts in `bin/`
  are symlinks into other store paths. A dangling one makes a DLL that is
  present report itself "not found", because what is actually missing is a
  DLL it imports.
- **The icon** (`assets/icons/org.lobole.Lobole.ico`, 16-256 px) is compiled
  into `lobole.exe` as the resource `GLFW_ICON` (`lobole.rc.in`): GLFW loads
  that name for every window's title bar and taskbar button, and as the
  executable's only icon it is also the one Explorer and a shortcut show.
  The installer and uninstaller carry it too (`Icon` in `installer.nsi`).
- The NSIS installer is 32-bit; testing install-then-run under Wine needs
  WoW64 (or the 32-bit `pkgs.wine` for the installer and `wine64` for the
  app).

What a Windows build has: modeling, the PlaneGCS solver, Spectra modal
analysis, CAM including adaptive clearing, the GPU topology solver, and the
windowed renderer with ray tracing where the driver offers it. What it does
not have: **Netgen meshing**, so FEM studies that need a mesh are
unavailable (Netgen's source assumes MSVC — `/bigobj`-style flags, `FARPROC`
casts; `netgen-cross.nix` holds the attempt and its blocker notes), and the
terminal panel (`ENABLE_TERMINAL` is `NOT WIN32`). `ping` reports which
optional subsystems a build has.

Verifying a build, all from Linux: `wine lobole.exe --version`; a
headless `--remote` instance driven from the host over 127.0.0.1 in which a
sketch constraint actually SOLVES (a circle whose radius is constrained from
1 to 2 changes the extruded volume accordingly — the check that separates
"OCC loaded" from "PlaneGCS is linked in"); and `wine lobole.exe --gui-tests
--gui-test-filter boots_and_renders --hidden` on the real GPU through
winevulkan, from the extracted portable zip, which is what a tester gets. A
crash report: started with `LOBOLE_ALLOW_DEBUG_CRASH=1` and
`WINEDLLOVERRIDES=winedbg.exe=d` (so Wine's debugger does not take the
crash), `debug_crash {kind: "segv"}` after a fillet (which arms
OpenCASCADE's handlers) leaves a `.crash` with module + RVA frames and a
`.dmp`, the next start collects them, and `tools/symbolize-crash.py`
against that `lobole.exe` names `remote::DebugCrash`. Then, on the same
instance kind: `debug_fault {kind: "occ_fault"}` answers an
`OSD_Exception_ACCESS_VIOLATION` for both threads instead of dying; the
fuzzer's `tests/fuzz/cases/crash-153.jsonl` and `crash-181.jsonl` replay to
the end (`python/lobole/replay.py`); `--stall-test` logs a main-thread
stack that `symbolize-crash.py` names (`StallSelfTest`); and a Ctrl+C
(`SIGINT` to the Wine process, which Wine turns into `CTRL_C_EVENT`) after a
fillet stops headless and leaves no report. `smoke.sh` itself checks faults
in the system's own code on a worker thread (`tools/release-smoke.py
--system-faults`): `debug_crash {kind: "system_probe"}` (`IsBadReadPtr`,
which catches its own fault) answers and leaves no report, and
`{kind: "system_fault"}` (msvcrt's `memcpy` from an unmapped address)
leaves one whose frames are msvcrt's, then `lobole.exe`'s
([architecture](../architecture.md#crashes-and-stalls)). All of it runs
under Wine; the
crash path has not run on real Windows, though the app has been tested
there by hand.

The vendored mesh boolean (manifold, [libraries](../architecture.md#libraries-and-targets))
has a check of its own, since the app's cross build has no test suite:
`nix-build packaging/windows/manifold-probe.nix --cores 8` builds only
`mesh_boolean_probe.exe` (`tests/mesh_boolean_probe.cpp`, static), one
boolean of two organic fixtures that checks its own answer; under Wine it
exits 0 and prints the volumes Linux does. On Linux the same boolean is
`tests/test_mesh_organic.cpp`'s, run in nix and in both Ubuntu containers.

Rules for code, since nothing builds this target on a push (a release
cross-builds it and runs `packaging/windows/smoke.sh` on it under Wine):

- **A narrow string is UTF-8.** libstdc++'s `std::filesystem` reads and
  writes a narrow path as UTF-8 on Windows, and `lobole.manifest` makes
  UTF-8 the process's code page too, so `getenv`, `fopen` and every `…A`
  API agree with it. Without the manifest the install folder,
  `C:\Program Files\Loböle`, came back from `GetModuleFileNameA` as
  Windows-1252, and the first `path::string()` (the font, as the window
  opened) threw. Headless never loads the font, which is why the smoke
  runs the window from a folder with an "ö" in it. Where a wide API exists
  (`GetModuleFileNameW`), use it anyway.

- **Nothing in `src/` is named `near` or `far`.** `windows.h` defines both as
  empty macros, so `double far = -1.0;` becomes `double = -1.0;` on the one
  platform nothing tests; a central `#undef` does not survive the next
  include. `tests/test_conventions.cpp` scans for the names.
- **Platform code is `#ifdef _WIN32`-guarded with the Linux path unchanged**:
  `RuntimePaths` (`GetModuleFileNameW`, `%LOCALAPPDATA%`), `CrashHandler`
  (`SetUnhandledExceptionFilter`, the stack walked with `RtlVirtualUnwind`,
  `MiniDumpWriteDump` from `dbghelp`), `common/Platform` (`LockFileEx`,
  `ShellExecuteW`), the remote server (Winsock), `GitVault` (`nul`,
  `_pclose`), `_getpid`.
- **A child process is `CreateProcessW`'s** (`common/ChildProcess`), with
  its input a pipe and only that pipe and its two output files inherited.
  `_popen`, which it replaced, gives no process: polling it waited for the
  child, so a CalculiX `timeout_s` or cancel could not stop a run, and the
  run directory had no pid to be swept by. Under Wine a finished child's
  working directory stays locked for a moment after its process is
  signalled; a run directory that could not be removed then is swept by the
  next instance.
- `shutdown()` does not wake a `recv` blocked on another thread on Windows;
  `RemoteServer::Stop` cancels the socket's I/O (`CancelIoEx`) too, or a
  headless instance asked to stop with a client connected waited for good.
- `std::filesystem::path::native()` is a `wstring` on Windows; compare path
  components, not string prefixes.
- A second non-inline definition of a function that also exists inline links
  silently on ELF and fails on PE/COFF.

## macOS

Apple Silicon, on Vulkan through MoltenVK. CI builds and tests it on every
push ([CI](#ci-on-a-mac)), and a release ships it as a `.dmg` ([The macOS
app](#the-macos-app)). Nothing else here can build or run it. To build it on a
Mac, with Xcode and Homebrew:

```
git submodule update --init --recursive
packaging/macos/deps.sh
tools/nix-run 'cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=RelWithDebInfo'
tools/build.sh
tools/nix-run 'build/lobole'
```

`deps.sh` installs the Homebrew formulas and a python venv, then builds
OpenCASCADE 7.9.3 with our patches (as C++20, below), Netgen, Spectra, libvterm
and glslc with `packaging/appimage/deps.sh`, each at the commit that script
pins, into
`$LOBOLE_MACOS_DEPS` (by default `~/.local/share/lobole/macos-deps`, outside the
tree so worktrees share it). There is no nix here: `tools/nix-run` applies `tools/macos-env.sh` instead, so
`tools/build.sh`, `tools/ctest` and the `lobole` MCP server work as they do on
Linux. That file pins `SDKROOT` to Xcode's SDK, because a bare `xcrun` can pair
Xcode's clang with the Command Line Tools' newer one, and sets
`MACOSX_DEPLOYMENT_TARGET` to 26.0: Homebrew's bottles are built for the macOS
they install on, so a binary carrying them runs on that release and newer
whatever its own target says. The Homebrew formulas are not pinned; the
sources built from are.

Each of these was a failure on this platform before it was a rule:

- **`-fno-strict-aliasing`, for the kernel, Netgen and the app.**
  `gp_XYZ::SetCoord(i, v)` writes `(&x)[i - 1]`. Clang's alias analysis then
  assumes `y` and `z` did not change, so `SetCoord(2, r)` is lost when the
  object is inlined: the tight box of a sphere came back as its half-disc
  profile.
- **`-ffp-contract=off`, for the same three.** ARM clang fuses `a*b - c*d` by
  default, so products that should cancel exactly leave rounding noise, and a
  degenerate triangle got a random normal. Off, the arithmetic matches an x86-64
  build, and the adaptive library throws on the same vertex layouts.
- **OpenCASCADE is built as C++20.** libc++ reads an `istream`'s width before
  anything passes through the stream, so `cad::BoundedWordBuf` cannot bound a
  word there (`cad/BoundedRead.h`), and a damaged B-Rep overran OCC's
  `char[255]`. As C++20 that extraction takes the array's bound, and a stock
  Homebrew OpenCASCADE would bring the overrun back.
- **`lobole_thread_stack`** (`src/common/ThreadStackDarwin.c`), a dylib that
  interposes `pthread_create`. macOS gives a secondary thread 512 KiB against
  Linux's 8 MiB, and no API changes that default. It sets 8 MiB on any thread
  created without attributes, which reaches `std::thread`, `std::async` and
  OpenCASCADE's pool.
- **`LOBOLE_STABLE_DEPTH_TEXEL`** in the SSAO shaders
  ([SSAO](../rendering/README.md#ssao)).
- **`fem_mesher` is C++20 under clang.** Netgen's `basegeom.hpp` holds a
  `unique_ptr` to an incomplete type, which C++23's constexpr `unique_ptr`
  instantiates too early.
- **A deadline reads a Mach thread clock** (`directedit::MakeDeadline`).
  Without a CPU clock it fell through to its wall-clock backstop, four times
  the budget.
- **The filesystem is case-insensitive.** `deps/planegcs/Util.h` shadows the
  system `<util.h>`, so `PtySession.cpp` declares `forkpty` itself. An asset
  name differing only in case still opens its file here, so the part reader
  compares it with the directory listing, or a project that loads on a Mac
  would be refused on Linux.
- **The remote socket listens with `SOMAXCONN`.** macOS resets a connection the
  accept queue has no room for, where Linux lets it retry.

- **`<sys/sysctl.h>` cannot meet `namespace proc`.** It declares a
  `struct proc`, so a file that includes `common/ChildProcess.h` asks Mach for
  the machine's memory instead.
- **A file has to compile in about 2 GB.** The runner has 7 GB and compiles
  three at once. libc++'s tuples took one file of typed answers to 13.7 GB, so
  their field lists are visited, never a tuple
  (`remote::result::EachField`, `src/remote/RpcResult.h`).

Not available here: ray-traced stills (MoltenVK has no ray tracing extensions;
`render_still` refuses and `mode: quick` works), lines wider than 1 px (MoltenVK
reports no `wideLines`), CalculiX (not in Homebrew; its tests skip) and
`tools/bench.py` (it reads `/proc` and systemd scopes). `ping`'s
`binary_replaced` is always false, because there is no `/proc/self/exe` to ask.

`tools/gui-tests-xvfb.sh` needs Xvfb, but the suite itself runs natively:
`cd build && ./lobole --gui-tests --hidden`, through `tools/nix-run`.
`document/accept_refused_past_the_feature_limit` takes about a quarter of an
hour here, drawing 50 000 datum planes with a linear `FindFeatureById` for each,
so leave it out with `--gui-test-filter "-accept_refused_past_the_feature_limit"`
unless that is what you are testing.

Mac-only code sits behind `#if defined(__APPLE__)` at the call, a Mac-only
file is built only `if(APPLE)`, and the SSAO define is set only there, so the
Linux shaders and their pixel baselines are unchanged. A test whose
expectation differs on macOS states the Mac's under its own `#if`, with the
reason, and keeps Linux's as it was.

### CI on a Mac

The `macos` job in `ci.yml` runs on a GitHub-hosted `macos-26` runner (Apple
Silicon, three cores, a virtual GPU), and `tools/ci-local.sh` cannot mirror
it. `packaging/macos/deps.sh` provides the dependencies; its source half is
cached on that script, `packaging/appimage/deps.sh`, the OCC patches, the
macOS major version and Xcode's, and a hit runs `deps.sh --brew-only`. It
builds every target, then:

- **the headless suite with no Vulkan device** (`VK_DRIVER_FILES` names
  none), as the Linux runner has none: the gate, whatever GPU the virtual
  machine has. A test that needs a device skips.
- the step `Vulkan device` prints what `vulkaninfo` finds on MoltenVK, or
  that it finds nothing. With a device, the tests the first run skipped are
  run again on it (`ctest --tests-from-file`, read from that run's JUnit
  file), then the GUI suite, serial and shuffled, then a render recorded with
  `render_pixel_smoke.py --record` and uploaded with the job's output: the
  file to commit as that device's baseline. These steps are
  `continue-on-error` until a run shows them green on the runner's device.

### The macOS app

`release.yml`'s `macos` job builds `designer` with the tests off, installs it
into a stage, and `packaging/macos/bundle.py` makes `Lobole.app` from that:

- `Contents/MacOS/lobole`, and in `Contents/Frameworks` every library it
  loads that is not the system's, found by walking `otool -L` from the
  executable: OpenCASCADE, Netgen, Homebrew's formulas, our own dylibs, the
  Vulkan loader, and MoltenVK, which the loader opens by name. Every
  reference is rewritten to `@rpath/<name>`, every rpath that points outside
  the bundle is removed (one left would let a Mac with Homebrew load its
  copy first), and the executable's one rpath is
  `@executable_path/../Frameworks`. The script then reads every Mach-O back
  and fails, naming the file and the reference, on anything outside the
  bundle or the system.
- `Contents/Resources/share/lobole`: what the install put under
  `share/lobole`. `RuntimePaths::DataDir` looks there on macOS, after the
  development paths and before `../share/lobole`.
- `Contents/Resources/vulkan/icd.d/MoltenVK_icd.json`, Homebrew's manifest
  with its `library_path` pointed at `../../../Frameworks/libMoltenVK.dylib`.
  The Vulkan loader reads a bundle's `Resources/vulkan/icd.d` before the
  system's, so the app needs no `VK_DRIVER_FILES`.
- `Info.plist` (`org.lobole.Lobole`, `LSMinimumSystemVersion` from
  `MACOSX_DEPLOYMENT_TARGET`) and an `.icns` made from the 256 px icon.

The `.dmg` (`lobole-<version>-macos-arm64.dmg`, HFS+, the app beside an
`Applications` link) is made by `hdiutil`, which needs no identity.
`packaging/macos/smoke.sh` mounts it, copies the app out as a user would, and
checks the signature, the references again, that a start loads nothing from
Homebrew or the build's prefix (`DYLD_PRINT_LIBRARIES`, where the signature
is not hardened-runtime, which ignores it), then runs
`tools/release-smoke.py` with none of the build's environment. With
`--window`, where Homebrew's MoltenVK finds a device on the runner,
`app/boots_and_renders` opens a window on the bundled one; where it finds
none, the log says so. That step is `continue-on-error` for the CI job's
reason.

The app finds `ffmpeg` and `git` on `PATH`, which a Finder launch sets to the
system's directories only. CalculiX is not bundled.

### Signing and notarisation

Apple Silicon runs no unsigned code, and `install_name_tool` voids every
signature it touches, so `packaging/macos/sign.sh` signs each library, then
the bundle. Without secrets it signs ad hoc (`codesign -s -`): the job warns,
and the release notes tell the user that macOS refuses the first launch and
where to allow it (System Settings, Privacy & Security, Open Anyway). With
the secret `MACOS_CERTIFICATE_P12` (a base64 Developer ID Application
`.p12`) and `MACOS_CERTIFICATE_PASSWORD`, it imports the identity into a
keychain of the job's own and signs with the hardened runtime and a
timestamp, and signs the `.dmg`; with `APPLE_ID`, `APPLE_TEAM_ID` and
`APPLE_APP_PASSWORD` as well, `notarytool` notarises the image and `stapler`
staples it, and the notes carry no first-launch line. A certificate without
the notarisation secrets is signed and not notarised, and the job says so.

## The bundled CalculiX

A static or buckling study can be solved on CalculiX
([simulation](../simulation/README.md#calculix)). The packages whose
users cannot easily add a program to them carry one where the app looks
after the setting and `LOBOLE_CCX`: beside itself.

| package | ccx | where | its source, attached to the release |
|---|---|---|---|
| GUI AppImage | Ubuntu 24.04's `calculix-ccx` source package (2.21), built in the 22.04 image (whose 2.17 is older than the app accepts), with SPOOLES, ARPACK and the OpenMPI it links, BLAS, LAPACK and libgfortran | `usr/lib/lobole/ccx`, a link to `usr/bin/ccx`: linuxdeploy (`--executable`) points an executable's rpath at `usr/lib` only from `usr/bin`, and given the `lib/lobole` path it wrote `$ORIGIN`, so that copy found none of its libraries | `calculix-ccx-<version>-source.tar`: Ubuntu's source package of exactly that version (`.dsc`, upstream tarball, Debian changes), fetched by `build.sh` with `apt-get source` from 24.04's `deb-src`, and the bundled ccx is built from it |
| Flatpak | 2.23, built in the manifest against reference BLAS/LAPACK, ARPACK and a static SPOOLES (with nixpkgs' three patches, `packaging/flatpak/patches/`) | `/app/lib/lobole/ccx` | built from source; the manifest pins it |
| `.deb`, AUR, Nix | not bundled: the distribution's own (`Suggests: calculix-ccx`; Nix's `calculix-ccx`) | | |
| Windows zip and installer | not bundled: the user installs dhondt.de's build and points `calculix_path` at it | | |

`LICENSES/GPL-2.0.txt` ships with every package already, and the
AppImage carries Ubuntu's `copyright` file in `share/doc/calculix-ccx/`.

Windows carries none. Its build has no Netgen to mesh a study
([Windows](#windows)), so a bundled ccx would be one no study could use, and
the only Windows build there is (dhondt.de's `ccx_static.exe`) was made by a
third party with PaStiX linked in, whose exact build is not published: we
could not offer its corresponding source. A Windows user installs that
build and points `calculix_path` at it.

**Checked before release** by `tools/release-smoke.py --calculix`: `ping`'s
`features.calculix` must be the copy beside the app, not one on the host.
The AppImage, which has Netgen, then solves a bar pulled along its length as
a static study on CalculiX and in-house, which must agree. On a build
without Netgen the ccx it found solves a one-element deck instead, a unit
cube in uniform tension whose answer is exact.

**What the release does with the source.** The `appimage` job uploads the
source package beside the AppImage, and the `github-release` job attaches
it. The Flatpak's ccx is built from the upstream source its manifest pins.

## Licensing

The project is AGPL-3.0-or-later (`LICENSE`), with a section-7 additional
permission to link Dear ImGui Test Engine (`ADDITIONAL_PERMISSION.md`); the
flake's `meta.license` says the same. `THIRD_PARTY.md` inventories every
runtime component and how it is linked, and `LICENSES/` holds the full
texts, the OCCT exception and the corresponding-source notice; CMake
installs them with every binary.

- LGPL libraries (OpenCASCADE with its exception, Netgen, PlaneGCS, libarea
  for adaptive clearing) are linked dynamically, so a user can relink against
  a modified version. PlaneGCS and libarea are modified, which is why they
  are built as `libplanegcs.so` and `libdesigner_adaptive.so` rather than
  linked statically; their modifications are published with the source
  (libarea's as the dated patches in `deps/libarea/patches/`).
- imgui_test_engine is not test-only: the `ui_action` RPC drives the GUI
  through it at run time. Its licence permits derivatives released under an
  OSI licence.
- Everything else (Eigen and Spectra MPL-2.0, Boost, Clipper2 and libarea's
  Clipper 1 BSL-1.0, manifold Apache-2.0, glfw, spdlog, nlohmann_json, glm, imgui,
  nativefiledialog-extended, libvterm, the fonts) is permissive.
- CalculiX (`ccx`, GPL-2.0-or-later), shipped in the GUI AppImage, the
  Flatpak and the Windows packages, is a separate program the app runs and
  talks to only through files, so it does not touch Loböle's licence. Whoever
  distributes a GPL binary offers its exact source, so a release attaches
  each ccx's ([The bundled CalculiX](#the-bundled-calculix)).
- The standard-parts tables in `assets/parts/` are data under their own
  licences: the fastener tables GPL-2.0-or-later, the bd_warehouse hole tables
  Apache-2.0, with texts and the attribution notice in `LICENSES/`.

## The agent surface

The Python package `lobole` — the client, the SDK and the MCP server — ships
separately from the app: the repository's `pyproject.toml` builds it from
`python/lobole/` with `lobole-mcp` / `lobole-remote` / `lobole-photo` entry
points (`uv tool install <repo>`, then `claude mcp add lobole -- lobole-mcp`).
Its one optional extra, `photo` (OpenCV and numpy), is what `lobole.photo`
needs ([photos to a reference mesh](../interchange/photos.md)).
It also maps `lobole._docs` to `docs/` (the plans left out), so the wheel
carries the documents the MCP server's `help()` serves
([mcp.md](../scripting/mcp.md#served-documents)).
`tests/packaging_smoke.py` builds the wheel, imports every module from it
alone, and checks it carries those documents. The app also stages the package beside its assets and installs it
under `share/lobole/python/`, so the terminal panel can start the MCP server
(`python3 -m lobole.mcp`) against its own instance
([terminal](../ui/terminal.md)). See
[../scripting/README.md](../scripting/README.md).

## Build options that change what ships

| option | default | effect |
|---|---|---|
| `LOBOLE_BUILD_TESTS` | ON | configure the test targets |
| `LOBOLE_INSTALL_METAINFO` | ON | install AppStream metainfo |
| `ENABLE_CAM` | ON | milling toolpaths and G-code; OFF is a supported configuration CI builds and tests |
| `ENABLE_CAM_ADAPTIVE` | ON | adaptive clearing (LGPL libarea, shared) |
| `ENABLE_TERMINAL` | ON | the embedded terminal (libvterm); never on Windows |
| `LOBOLE_ENABLE_FEM_GPU` | ON | the Vulkan-compute topology solver |
| `ENABLE_TEST_ENGINE` | ON | the ImGui test engine (`--gui-tests`, `ui_action`); CI also builds without it |

## Not done

- Flathub: pin every source by `commit:` + `sha256`, re-enable metainfo and
  the SVG icon, confirm the renderer on the runtime's Mesa / llvmpipe (only
  NVIDIA has run it), narrow `--filesystem=host` toward the portal, and
  submit.
- Windows: Netgen (and with it a CalculiX study there), regular real-hardware QA (it has been tested by hand,
  not per release), code signing (an unsigned installer
  trips SmartScreen) and a stripped bundle. A release cross-builds and
  smokes it under Wine; nothing builds it on a push.
- Publishing the AUR package (an AUR account, an SSH key, and a release
  job that pushes the `aur` artifact).
- macOS: a first green run of the CI and release jobs, a Developer ID, and
  an Intel build ([macOS](#macos); docs/plans/macos-release.md), and rpm
  packages (the GUI AppImage covers Fedora meanwhile).
