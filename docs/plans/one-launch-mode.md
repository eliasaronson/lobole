# One launch mode: what is left

`--headless` starts its renderer when first asked and `--offscreen` is
refused (docs/rendering/README.md#starting-the-renderer-when-first-asked).
What is left is the packaging half and the checking that needs a machine
CI does not have.

## The packaging commit

The container image and the `nix bundle` headless AppImage built from
`.#lobole-rendering`, which carries Mesa's Vulkan drivers (lavapipe, radv,
anv), the image's entry wrapper for the NVIDIA container toolkit, the
`release.yml` and `packaging/appimage/smoke.sh` edits and
`tools/release-smoke.py --screenshot --expect-software` are written, on
branch `wtlaunch-pkg` (one commit on top of the launch-mode work), and have
never run. Before it lands: `nix build .#dockerHeadless` and the bundle on a
quiet machine (an uncached build of the whole app: at three jobs beside
other work the OOM killer took it), the image's size against today's, and
`tools/ci-local.sh --appimage` with the smoke change. Its docs (a "The
container image" section in docs/packaging/README.md) come with it.

## The image on a GPU

On a host with an NVIDIA GPU and the container toolkit,
`docker run --gpus all -e NVIDIA_DRIVER_CAPABILITIES=graphics,compute` the
image: `ping.renderer` names the GPU, not lavapipe, and a screenshot and a
GPU topology-optimisation study both run. On a host with an AMD or Intel
GPU, the same with `--device /dev/dri`. Without either flag it names
lavapipe. If the NVIDIA case fails, the entry point (`imageEntry` in
`flake.nix`) is what to change: the toolkit's library and manifest paths
are the assumption.

## The bundle on a stock distribution

The `nix bundle` AppImage of `.#lobole-rendering` on a stock Ubuntu
container (`tools/ci-local.sh`), taking a screenshot through
`tools/release-smoke.py --screenshot --expect-software`, as the release
does on its runner.

## Against the release, not main

`tools/bench.py compare --ab` of the 0.4 release binary against this one on
`startup/headless`, with `memory_peak_bytes`, and `first-render/*` against
0.4's `--offscreen` launch plus one capture. The comparison made so far
was against main's build of the same day. Also `tools/ctest -LE gui` and
the CI gui-suite job's pixel step timed before and after on the same
machine: the rendering smokes moved their device work from the launch to
the first call, and the rest do none.
