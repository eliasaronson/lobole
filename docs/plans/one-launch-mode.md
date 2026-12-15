# One launch mode: first render against 0.4

`--headless` starts its renderer when first asked and `--offscreen` is
refused (docs/rendering/README.md#starting-the-renderer-when-first-asked).
The image, the bundle and the AppImage are checked on lavapipe, on an Intel
GPU, and on an NVIDIA GPU under the container toolkit
(docs/packaging/README.md#the-container-image). What is left needs a v0.4.0
that renders on NixOS.

## First render and the suites against 0.4

`tools/bench.py compare --ab` of v0.4.0 against main on `first-render/*`,
0.4's side a wrapper that turns `--headless` into `--offscreen`
(docs/performance/README.md#reading-a-compare). 0.4.0's headless
AppImage cannot render on NixOS, so that side is v0.4.0 built from its tag:
a full compile, since ccache no longer holds it. Also `tools/ctest -LE gui`
and the CI gui-suite job's pixel step timed on both on the same machine: the
rendering smokes moved their device work from the launch to the first call,
and the rest do none.
