# One launch mode: checks on other hardware

`--headless` starts its renderer when first asked and `--offscreen` is
refused (docs/rendering/README.md#starting-the-renderer-when-first-asked);
the image, the bundle and the AppImage are checked on lavapipe and on an
Intel GPU. Two checks need what this host lacks: a host with the NVIDIA
Container Toolkit, and the 0.4 release binary to compare against.

## The image on an NVIDIA GPU

On a host with an NVIDIA GPU and the container toolkit,
`docker run --gpus all -e NVIDIA_DRIVER_CAPABILITIES=graphics,compute` the
image: `ping.renderer` names the GPU, not lavapipe, and a screenshot and a
GPU topology-optimisation study both run. If the NVIDIA case fails, the
entry point (`imageEntry` in `flake.nix`) is what to change: the
toolkit's library and manifest paths are the assumption.

## Against the release, not main

`tools/bench.py compare --ab` of the 0.4 release binary against this one on
`startup/headless`, with `memory_peak_bytes`, and `first-render/*` against
0.4's `--offscreen` launch plus one capture. Also `tools/ctest -LE gui` and
the CI gui-suite job's pixel step timed before and after on the same
machine: the rendering smokes moved their device work from the launch to
the first call, and the rest do none.
