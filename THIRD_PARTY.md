# Third-party components

Loböle is AGPL-3.0-or-later software. Binary distributions also include or
link the components below. Full license texts shipped with Loböle are under
[`LICENSES/`](LICENSES/README.md); exact dependency revisions for reproducible
Nix builds are pinned by `flake.lock` and the submodule commits.

## LGPL-family libraries

### PlaneGCS — constraint solver

- **Location:** `deps/planegcs`
- **License:** LGPL-2.1-or-later
- **Linkage:** separate shared library, `libplanegcs.so`
- **Source:** copied from FreeCAD's `src/Mod/Sketcher/App/planegcs`, as of
  FreeCAD commit `057d51f846` (2026-07-20)

Loböle carries local standalone-build modifications while preserving the
original per-file copyright headers:

- replaced FreeCAD configuration/console includes with `FreeCADCompat.h`;
- replaced `SketcherGlobal.h` with the local `SketcherExport.h` visibility shim;
- replaced FreeCAD's Boost adjacency-list wrapper with
  `<boost/graph/adjacency_list.hpp>`;
- set Eigen's thread count once per process instead of in every
  `System` constructor (a data race when sketches solve side by side);
- ordered a subsystem's unknowns, and the two-priority solve's, as they
  were declared instead of by address, so a solve's result does not depend
  on where the heap put its parameters.

Constraints PlaneGCS does not have (the curvature half of a G2 joint) are
`GCS::Constraint` subclasses in `src/core/sketch/` (`ConstraintEndCurvature`),
added through the public `System::addConstraint`, so the vendored tree is not
modified further for them.

It is deliberately built as a shared library so users can relink or replace it.
The modified source is included in every Loböle source release.

### libarea Adaptive — adaptive clearing for CAM

- **Location:** `deps/libarea`
- **License:** `Adaptive.{cpp,hpp}` LGPL-2.1-or-later (Kresimir Tusek);
  `clipper.{cpp,hpp}`, the Clipper 1 it uses internally, BSL-1.0 (Angus
  Johnson)
- **Linkage:** separate shared library, `libdesigner_adaptive.so`, installed by
  every package; only `src/core/cam/CamAdaptive.cpp` calls it
- **Source:** copied from FreeCAD commit
  `b2da06bfe0521773f302c8be977b31dc27f60203`, `src/Mod/CAM/libarea/`

Loböle's changes are the patches in `deps/libarea/patches/`, each also marked
and dated where it lands in the source; `deps/libarea/README.md` lists them.
`-DENABLE_CAM_ADAPTIVE=OFF` builds without it.

### Netgen — tetrahedral mesher

- **Version used by the current Nix build:** 6.2.2605
- **License:** LGPL-2.1-or-later
- **Linkage:** external shared libraries (`nglib`, `ngcore`), unmodified
  source; the Nix build configures it **without MPI, Python bindings or the
  Tk GUI** (`nix/netgen-lean.nix`) — features Loböle does not use, whose
  dependencies otherwise account for two thirds of the runtime closure
- **Source:** <https://github.com/NGSolve/netgen>

Netgen is used by `src/core/fem/FemMesher.cpp`. Builds without Netgen remain
functional but cannot generate FEM meshes.

### OpenCASCADE Technology — B-Rep kernel and interchange

- **Version used by the current Nix build:** 7.9.3
- **License:** LGPL-2.1 with the Open CASCADE exception
- **Linkage:** external shared libraries, built with the patches in
  `nix/patches/` (`occt-shell-cap-order.patch`,
  `occt-fillet-reorder-faces-loop.patch`,
  `occt-draft-null-curve-and-parallel.patch`,
  `occt-topopebrep-unclosed-wire-iterator.patch`,
  `occt-offset-arc-bind-order.patch`, a backport of upstream's OCCT#1600,
  `occt-offset-inter3d-progress.patch`,
  `occt-error-handler-thread-local.patch`, the source half of upstream's
  OCCT#980, `occt-inttools-fclass2d-leak.patch`,
  `occt-fillet-orientation-probe.patch`,
  `occt-pcurve-bounded-newton.patch`,
  `occt-findvalidrange-branch-step.patch`)
- **Source:** <https://github.com/Open-Cascade-SAS/OCCT>

OpenCASCADE supplies B-Rep modeling, topology, tessellation, mass properties,
and STEP/IGES/STL/OBJ/BREP interchange. The OCCT exception is reproduced in
`LICENSES/OpenCASCADE-exception.txt`.

See [`LICENSES/SOURCE-OFFER.md`](LICENSES/SOURCE-OFFER.md) for exact source
locations and LGPL library replacement information.

## Header-only and linked dependencies

| Component | Purpose | License |
| --- | --- | --- |
| Eigen 3.4 | linear algebra and FEM | MPL-2.0 |
| Spectra 1.2 | sparse modal eigensolver | MPL-2.0 |
| Boost | PlaneGCS graph support | Boost Software License 1.0 |
| GLFW 3.4 | windowing and Vulkan surface creation | zlib license |
| GLM 1.0 | vector/matrix math | MIT or Happy Bunny License |
| spdlog 1.17 | logging | MIT |
| fmt | formatting used by spdlog | MIT |
| JSON for Modern C++ 3.12 | document/RPC JSON | MIT |
| Vulkan Loader and headers | Vulkan API loading | Apache-2.0 and bundled notices |
| libvterm 0.3 | VT emulation for the terminal panel (optional, `-DENABLE_TERMINAL=OFF`) | MIT |

These are supplied by the build/distribution environment rather than vendored
in the Loböle source tree. The Nix package pins their exact revisions.

## Vendored application components

### Dear ImGui

- **Location:** `deps/imgui` submodule
- **Revision:** v1.91.9b-docking pin
- **License:** MIT

### Dear ImGui Test Engine

- **Location:** `deps/imgui_test_engine` submodule
- **Revision:** v1.91.9 pin
- **License:** Dear ImGui Test Engine License v1.04

The engine is included at runtime because Loböle's remote `ui_action`
automation uses it, not only the GUI test suite. Loböle's AGPL grant includes
a section-7 additional permission for this linkage; see
`ADDITIONAL_PERMISSION.md` and the README.

**Optional at build time.** `cmake -DENABLE_TEST_ENGINE=OFF` removes it
entirely — no sources compiled, no headers included, no
`IMGUI_ENABLE_TEST_ENGINE` hooks in imgui — producing a binary with no
component under a non-open-source license. That build loses `--gui-tests` and
the remote `ui_action` tier and nothing else; the semantic RPC surface,
screenshots included, is unchanged. It is the configuration for anyone whose
use falls outside the engine's free-license criteria. CI compiles it on every
push so it cannot rot.

### Clipper2

- **Location:** `deps/clipper2` submodule
- **Revision:** Clipper2 1.5.4 pin
- **License:** Boost Software License 1.0
- **Linkage:** built as a static library into Loböle (CAM polygon offsetting;
  absent with `-DENABLE_CAM=OFF`)

### manifold

- **Location:** `deps/manifold` submodule
- **Revision:** v3.5.4 pin
- **License:** Apache License 2.0
- **Linkage:** built from its sources as a static library into Loböle
  (mesh booleans), serial (`MANIFOLD_PAR` off, so no TBB), its CrossSection
  on the Clipper2 above; unmodified

### nativefiledialog-extended

- **Location:** `deps/nativefiledialog-extended` submodule
- **Revision:** v1.3.0 pin
- **License:** zlib license

### stb_image and stb_image_write

- **Location:** `src/thirdparty/`
- **License:** MIT or public domain, at the recipient's choice

### miniply

- **Location:** `src/thirdparty/miniply.{h,cpp}`
- **Revision:** `1a235c70390fadf789695c9ccbf285ae712416b3` (vilya/miniply)
- **License:** MIT (`LICENSES/miniply.txt`)
- **Linkage:** compiled into Loböle (the PLY reader); two patches marked
  `Loboele patch` in the source, so a damaged file is refused rather than
  read past or allocated for

### cgltf

- **Location:** `src/thirdparty/cgltf.h`
- **Revision:** v1.15
- **License:** MIT (`LICENSES/cgltf.txt`)
- **Linkage:** one header, its implementation compiled into Loböle (the
  glTF reader); unmodified

## Fonts and generated icon declarations

| Component | Location | License |
| --- | --- | --- |
| Font Awesome 6 Free Solid | `deps/fonts/fa-solid-900.ttf` | SIL Open Font License 1.1 |
| IconFontCppHeaders declarations | `deps/fonts/IconsFontAwesome6.h` | zlib license |
| Roboto Medium | `deps/imgui/misc/fonts/Roboto-Medium.ttf` | Apache-2.0 |
| JetBrains Mono Regular | `deps/fonts/JetBrainsMono-Regular.ttf` | SIL Open Font License 1.1 |
| Liberation Sans Regular 2.1.5 (sketch text, font `sans`) | `deps/fonts/LiberationSans-Regular.ttf` | SIL Open Font License 1.1 |
| Hershey Roman Simplex (sketch text, font `hershey`) | `src/core/sketch/HersheyRomanSimplex.inc` | public domain with required attribution (`LICENSES/Hershey.txt`) |
| Loböle CAD icon glyphs | `deps/fonts/designer-icons.ttf`, `deps/fonts/IconsDesigner.h` | first-party: generated by `tools/icons/build_icon_font.py` (project license) |

## CalculiX — a separate solver program, in some packages

The GUI AppImage and the Flatpak ship `ccx`, CalculiX's solver, which a
study can be solved on; on Windows a user installs it
(docs/packaging/README.md#the-bundled-calculix). It is a separate executable
that Loböle starts and talks to only through files (an `.inp` deck in, a
`.dat` out): aggregation, not a combined work, so it does not change
Loböle's licence.

| Package | ccx | License |
| --- | --- | --- |
| GUI AppImage | Ubuntu 24.04 `calculix-ccx` 2.21, with SPOOLES 2.2 (public domain), ARPACK (BSD-3-Clause), Open MPI, hwloc and libevent (BSD-3-Clause) with the libudev (LGPL-2.1-or-later) and libcap (BSD-3-Clause) Open MPI links, reference BLAS/LAPACK (BSD-3-Clause) and libgfortran (GPL-3.0 with the GCC runtime library exception) as its shared libraries | GPL-2.0-or-later (Debian's `copyright` says GPL-2) |
| Flatpak | 2.23 from source, linking SPOOLES 2.2 (public domain, with nixpkgs' MIT patches), ARPACK-NG 3.9.1 and reference LAPACK 3.12.1 (BSD-3-Clause) | GPL-2.0-or-later |

The licence text is `LICENSES/GPL-2.0.txt`; the source offer is in
`LICENSES/SOURCE-OFFER.md`.


Catch2, CMake, Ninja, shaderc/glslc, ccache, and static-analysis tools are not
part of the installed runtime payload. Their licenses remain in their upstream
packages and source distributions.

## FreeCAD Fasteners Workbench — standard-parts dimension tables

`assets/parts/iso4762def.csv`, `iso4032def.csv`, `iso7040def.csv`,
`iso7089def.csv`,
`iso888length.csv`, `iso4757def.csv`, `iso10664def.csv`, `iso14579def.csv`,
`iso4017head.csv`, `iso10642def.csv`, `iso7380def.csv`

Vendored from https://github.com/shaise/FreeCAD_FastenersWB (`FsData/`),
**GPL-2.0-or-later**, unmodified below a provenance header. Data only — no code
is taken. The licence text is `LICENSES/GPL-2.0.txt`, with attribution in
`LICENSES/NOTICE-data-tables.txt`. These are the dimension tables a generated fastener is built from and
checked against (docs/parts/README.md).

## bd_warehouse — tap-hole and inch clearance-hole tables

`assets/parts/tap_hole_sizes.csv`, `clearance_hole_sizes_inch.csv`

Vendored from https://github.com/gumyr/bd_warehouse
(`src/bd_warehouse/data/`), **Apache-2.0**: the tap table's metric rows, and
the clearance table's inch rows (#0 to 1-1/2 in, ASME B18.2.8's drills) with
each drill designation ("17/64", "#7", "B") written as its diameter in
inches. Data only; no code is taken. The metric clearance table
(`clearance_hole_sizes.csv`) is no longer bd_warehouse's: it is typed from
ISO 273, whose M12, M14 and M16 rows upstream had wrong. The licence text
is `LICENSES/Apache-2.0.txt`; the attribution and modification notice
Apache-2.0 §4 asks for is `LICENSES/NOTICE-data-tables.txt`, installed with
every binary.


## Test data

Files the tests read, in the source tree and the source tarball and in no
binary package. Each folder's `LICENSES.txt` says what was copied, from
where, and carries the licence text with its copyright line.

- `tests/kernel_cases/solidcraft/`: SolidCraft's kernel rig cases
  (https://github.com/tangency-labs/solidcraft, `tests/kernel-cases/`),
  copied unchanged; SolidCraft is MIT OR Apache-2.0 and these are taken under
  **MIT**. `tests/kernel_cases/solidcore/`: the `expected` block of
  solidcore's later cases (https://github.com/tangency-labs/solidcore,
  **Apache-2.0**, text in `LICENSES/Apache-2.0.txt`), each beside a recipe
  written here. `tests/kernel_cases/SOURCE` names the commits and lists every
  copied file's hash; `tests/kernel_cases/LICENSES.txt` has the MIT text and
  solidcore's NOTICE (docs/modeling/README.md#kernel-cases).
- `tests/fixtures/step/`: six STEP files from BenchCAD
  (https://github.com/BenchCAD/BenchCAD-main, **MIT**; its hosted datasets
  CC-BY-4.0) and one from SolidCraft's `tests/step-conformance/` (**MIT**),
  copied unchanged; `tests/fixtures/step/LICENSES.txt`.
