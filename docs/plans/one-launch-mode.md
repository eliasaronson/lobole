# One launch mode: the image under the NVIDIA toolkit, and first render against 0.4

`--headless` starts its renderer when first asked and `--offscreen` is
refused (docs/rendering/README.md#starting-the-renderer-when-first-asked).
The image, the bundle and the AppImage are checked on lavapipe, on an Intel
GPU, and on an NVIDIA GPU passed into the image by hand with the mounts the
toolkit's CDI spec lists (docs/packaging/README.md#the-container-image).
What is left needs the toolkit itself, and a v0.4.0 that renders on NixOS.

## The image under the real toolkit

On the development laptop (NixOS, RTX 4060, Docker 29) the system change is
the user's to make:

```nix
hardware.nvidia-container-toolkit.enable = true;
```

The module asserts that the NVIDIA driver is configured
(`services.xserver.videoDrivers = [ "nvidia" ];`), turns on Docker's CDI
feature, and writes the spec to `/var/run/cdi/nvidia-container-toolkit.json`
at boot. After `nixos-rebuild switch`, from a commit with the libglvnd entry
point:

```
nix build .#dockerHeadless && docker load < result
docker run --rm -p 8437:8437 --device nvidia.com/gpu=all lobole-headless:latest
```

Pass: `renderer_start` and then `ping.renderer` name the RTX 4060, a
screenshot is written, and a topology study's `solver` is `gpu: NVIDIA …`.
The stand-in that passed left out the spec's hooks (`update-ldcache`,
`enable-cuda-compat`), the `/usr/local/nvidia/lib` mounts and the host
glibc mount, none of which is on the path the driver was shown to need. A
failure is therefore in what the spec mounts: compare `docker inspect`'s
mounts with the stand-in's and run with `-e VK_LOADER_DEBUG=driver`. The fix
goes in `imageEntry` (`flake.nix`).

## First render and the suites against 0.4

`tools/bench.py compare --ab` of v0.4.0 against main on `first-render/*`,
0.4's side a wrapper that turns `--headless` into `--offscreen`
(docs/performance/README.md#reading-a-compare). 0.4.0's headless
AppImage cannot render on NixOS, so that side is v0.4.0 built from its tag:
a full compile, since ccache no longer holds it. Also `tools/ctest -LE gui`
and the CI gui-suite job's pixel step timed on both on the same machine: the
rendering smokes moved their device work from the launch to the first call,
and the rest do none.
