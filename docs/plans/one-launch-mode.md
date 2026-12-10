# One launch mode: what is left

`--headless` starts its renderer when first asked, `--offscreen` is
refused, and the container image and the headless AppImage carry Mesa's
Vulkan drivers (docs/rendering/README.md#starting-the-renderer-when-first-asked,
docs/packaging/README.md#the-container-image). What is left is the
checking that needs a machine CI does not have.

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
