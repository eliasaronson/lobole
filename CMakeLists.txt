# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

# Example usage:
#  mkdir build
#  cd build
#  cmake -g "Visual Studio 14 2015" ..

cmake_minimum_required(VERSION 3.14)
# The one version number: VERSION, read by the flake, the Windows packaging
# and pyproject.toml too (docs/packaging/README.md#one-version).
file(STRINGS "${CMAKE_CURRENT_SOURCE_DIR}/VERSION" LOBOLE_VERSION_FILE LIMIT_COUNT 1)
# Reconfigure when it changes, or an existing build keeps the old --version.
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS VERSION)
project(designer VERSION ${LOBOLE_VERSION_FILE} LANGUAGES C CXX)
include(GNUInstallDirs)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Debug CACHE STRING "" FORCE)
endif()

# A Debug build names its optimisation level. CMake's Debug passes only `-g`,
# trusting the compiler's default of -O0, but nix's cc-wrapper puts `-O2` in
# front of every compile (its fortify hardening needs an optimiser), so a
# Debug build under nix-shell was an -O2 build: inlined, sibling-called, its
# variables "optimized out", and its stall stacks missing the very frames a
# developer built Debug to see. -Og rather than -O0: it is GCC's level for the
# edit-compile-debug loop, keeps every call frame, and still counts as
# optimising for fortify, which at -O0 warns once per translation unit. A
# level given explicitly (tools/coverage.sh passes -O0) is left alone.
foreach(lang C CXX)
  if(NOT "${CMAKE_${lang}_FLAGS} ${CMAKE_${lang}_FLAGS_DEBUG}" MATCHES "(^| )-O")
    string(APPEND CMAKE_${lang}_FLAGS_DEBUG " -Og")
  endif()
endforeach()

set(CMAKE_CXX_STANDARD 23)
# std::stacktrace (CrashHandler) lives in libstdc++'s experimental archive
# until GCC ships it in the main library; harmless on compilers that don't
# need it (checked below).
# Export compile_commands.json for clang-tidy / clangd / editor tooling.
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set (CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -DVK_PROTOTYPES")
set (CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -DVK_PROTOTYPES")
if(APPLE)
  add_compile_options(-ffp-contract=off -fno-strict-aliasing)
endif()

# Precompiled headers, OFF by default. GCC's .gch is not byte-reproducible,
# ccache folds its bytes into the key of every source that uses one, and each
# tree builds its own: so with them on, a worktree shared NO object with main
# (391 of 428 sources missed, measured) and main shared none with an agent's
# branch it was merging. Off, they cost 5-10% on the file actually being
# recompiled (-O3 dominates, not parsing: 5.8 s against 6.1 s for CamPanel.cpp,
# 29.8 against 33.3 over four test files) and every other file is a hit.
# docs/architecture.md#precompiled-headers.
option(ENABLE_PCH "Precompiled headers (stops ccache sharing across trees)" OFF)

# Use ccache when available (no-op otherwise) for fast unchanged-TU rebuilds.
# CCACHE_BASEDIR is THIS source tree: every path under it is hashed relative
# to the build directory (`../src/...`), so a worktree's compile of a file is
# the same key as main's and hits what main already built. Without it the
# absolute `-I…/.claude/worktrees/agent-…/src` was part of every key, and no
# worktree ever reused an object (docs/architecture.md#precompiled-headers).
find_program(CCACHE_PROGRAM ccache)
if(CCACHE_PROGRAM)
  set(CMAKE_CXX_COMPILER_LAUNCHER
      "${CMAKE_COMMAND};-E;env;CCACHE_BASEDIR=${CMAKE_SOURCE_DIR};${CCACHE_PROGRAM}")
  set(CMAKE_C_COMPILER_LAUNCHER
      "${CMAKE_COMMAND};-E;env;CCACHE_BASEDIR=${CMAKE_SOURCE_DIR};${CCACHE_PROGRAM}")
  message(STATUS "ccache enabled: ${CCACHE_PROGRAM} (base_dir ${CMAKE_SOURCE_DIR})")
endif()

# GCC 16 at -O3 miscompiles OpenCASCADE's BRepClass3d_SClassifier.cxx: an
# IPA-CP clone of NCollection_UBTree::Select made for the line selector runs
# on the point selector, and a point-in-solid test calls through a garbage
# vtable (docs/packaging/README.md#gcc-16-and-ipa-cp-clones). OCC is built
# without the clones (nix/occt-overlay.nix); the app instantiates the same
# templates from OCC's headers, so it is built without them too.
if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU" AND
   CMAKE_CXX_COMPILER_VERSION VERSION_GREATER_EQUAL 16)
  add_compile_options(-fno-ipa-cp-clone)
endif()

# Opt-in AddressSanitizer + UndefinedBehaviorSanitizer build
# (cmake -DENABLE_SANITIZERS=ON). Off by default so normal builds pay nothing.
option(ENABLE_SANITIZERS "Build with ASan + UBSan" OFF)
if(ENABLE_SANITIZERS)
  add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer)
  add_link_options(-fsanitize=address,undefined)
  # Linked at a fixed address: as a PIE the test program carried 47 million
  # relocations for the sanitizers' records, so each of its processes took
  # 1.5 s and 2.7 GB to start, and the table's 1.1 GB pushed it past what code
  # can reach.
  if(NOT APPLE)
    string(APPEND CMAKE_EXE_LINKER_FLAGS " -no-pie")
  endif()
  # Note: GCC 15 in this toolchain rejects -fsanitize-ignorelist/-blacklist, so
  # the OpenCASCADE UBSan `alignment` false positives are filtered at RUNTIME via
  # tools/ubsan-suppressions.txt instead of a compile-time ignore-list.
  #
  # src/common/SanitizerDefaults.cpp carries the runtime options (including
  # that suppressions path) inside each executable, so a sanitized binary
  # behaves the same however it is launched — no wrapper required. It is added
  # to the EXECUTABLES rather than designer_core: the callbacks are only ever
  # called by the runtime, so nothing references them and the linker would
  # drop the object from a static library.
  set(SANITIZER_DEFAULTS_SRC ${CMAKE_CURRENT_SOURCE_DIR}/src/common/SanitizerDefaults.cpp)
  # Where the UBSan suppression file lives. Global (sanitizer builds only)
  # rather than a source-file property, because the same file is compiled into
  # targets in two different CMake directory scopes.
  add_compile_definitions(LOBOLE_SANITIZER_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
  message(STATUS "Sanitizers enabled (ASan + UBSan)")
endif()

# Opt-in ThreadSanitizer (cmake -DENABLE_TSAN=ON). SEPARATE from the block
# above because TSan and ASan cannot be combined — they both instrument memory
# accesses and the runtimes refuse to co-exist — so this is its own build tree
# (build-tsan/), run occasionally like tools/coverage.sh rather than in CI.
#
# It exists because ASan and UBSan catch no data races, and the tree stopped
# being single-threaded: STEP import runs on a worker, OCC meshing runs across
# threads grouped by TShape, FEM studies solve async, and the remote server has
# its own thread. The meshing work reasoned carefully about which TShapes are
# shared and grouped so a race is impossible rather than merely absent — TSan
# is the tool that CHECKS that reasoning instead of trusting it
# (docs/architecture.md#tests, P3).
option(ENABLE_TSAN "Build with ThreadSanitizer" OFF)
if(ENABLE_TSAN AND ENABLE_SANITIZERS)
  message(FATAL_ERROR
    "ENABLE_TSAN and ENABLE_SANITIZERS are mutually exclusive: ASan and TSan "
    "cannot be linked into the same binary. Use separate build trees.")
endif()
if(ENABLE_TSAN)
  add_compile_options(-fsanitize=thread -fno-omit-frame-pointer -g)
  add_link_options(-fsanitize=thread)
  # Same arrangement as the ASan block: the runtime options live IN the binary
  # (src/common/SanitizerDefaults.cpp), so build-tsan/lobole run straight
  # from a shell behaves the same as one launched through a wrapper. Without
  # it the first run drowns in Netgen's uninstrumented thread pool.
  set(SANITIZER_DEFAULTS_SRC ${CMAKE_CURRENT_SOURCE_DIR}/src/common/SanitizerDefaults.cpp)
  add_compile_definitions(LOBOLE_SANITIZER_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
                          LOBOLE_TSAN)
  message(STATUS "ThreadSanitizer enabled")
endif()

# Opt-in GCC static analyzer (cmake -DENABLE_ANALYZER=ON). Compile-time only, no
# run needed; emits -Wanalyzer-* warnings by path-exploring each TU (null deref,
# use-after-free, leaks on error paths, ...). Complements the sanitizers, which
# only see executed paths. Caveats: slow (path exploration), C++/template support
# is partial and noisy from dep headers — so it's an occasional audit build, not
# CI, and deliberately NOT -Werror. Applies only to our targets (deps prebuilt).
option(ENABLE_ANALYZER "Build with GCC -fanalyzer static analysis" OFF)
if(ENABLE_ANALYZER)
  add_compile_options(-fanalyzer)
  message(STATUS "GCC static analyzer enabled (-fanalyzer)")
endif()

find_package(glfw3 REQUIRED)
find_package(glm REQUIRED)
find_package(spdlog REQUIRED)

# Dear ImGui (SYSTEM: third-party, don't warn on its headers)
set(IMGUI_DIR deps/imgui)
include_directories(SYSTEM ${IMGUI_DIR} ${IMGUI_DIR}/backends ..)

# Dear ImGui Test Engine (GUI testing + the remote UI-parity tier).
#
# OPTIONAL, and the only dependency here that is not open source: it is free
# for individuals, non-profits, entities under 2M USD turnover, and for
# building open-source derivative works (which Designer is) — but a larger
# company that wants to build or ship it needs a paid license from DISCO
# HELLO. -DENABLE_TEST_ENGINE=OFF removes the dependency entirely: no
# sources, no headers, no IMGUI_ENABLE_TEST_ENGINE hooks in imgui.cpp.
#
# What that costs: `--gui-tests` (the GUI suite) and the remote `ui_action`
# tier — clicking the app's own widgets. Modeling, sketching, FEM, drawings,
# assemblies, export, the renderer, screenshots and every semantic RPC are
# unaffected, so an agent can still drive the whole application.
option(ENABLE_TEST_ENGINE
       "Build with Dear ImGui Test Engine (GUI tests + remote ui_action)" ON)

set(IMGUI_TEST_ENGINE_DIR deps/imgui_test_engine/imgui_test_engine)
# Vendored: its fread/system calls ignore their results, which -Og -Wall flags.
# Not ours to edit, so not ours to warn about.
set_source_files_properties(
    ${IMGUI_TEST_ENGINE_DIR}/imgui_te_perftool.cpp
    ${IMGUI_TEST_ENGINE_DIR}/imgui_te_utils.cpp
    PROPERTIES COMPILE_OPTIONS "-Wno-unused-result")
# Vendored PLY parser (src/thirdparty, THIRD_PARTY.md): not ours to warn
# about.
set_source_files_properties(src/thirdparty/miniply.cpp
                            PROPERTIES COMPILE_OPTIONS "-w")
# The capture tool would compile its own stb_image_write, and
# render/Screenshot.cpp already does; stb's functions are extern "C", so two
# copies clash at link time whatever namespace one is in. The engine uses
# Screenshot.cpp's.
set_source_files_properties(
    ${IMGUI_TEST_ENGINE_DIR}/imgui_capture_tool.cpp
    PROPERTIES COMPILE_DEFINITIONS "IMGUI_DISABLE_STB_IMAGE_WRITE_IMPLEMENTATION")
if(ENABLE_TEST_ENGINE)
  include_directories(SYSTEM ${IMGUI_TEST_ENGINE_DIR})
endif()
set(IMGUI_TEST_ENGINE_SOURCES
    ${IMGUI_TEST_ENGINE_DIR}/imgui_capture_tool.cpp
    ${IMGUI_TEST_ENGINE_DIR}/imgui_te_context.cpp
    ${IMGUI_TEST_ENGINE_DIR}/imgui_te_coroutine.cpp
    ${IMGUI_TEST_ENGINE_DIR}/imgui_te_engine.cpp
    ${IMGUI_TEST_ENGINE_DIR}/imgui_te_exporters.cpp
    ${IMGUI_TEST_ENGINE_DIR}/imgui_te_perftool.cpp
    ${IMGUI_TEST_ENGINE_DIR}/imgui_te_ui.cpp
    ${IMGUI_TEST_ENGINE_DIR}/imgui_te_utils.cpp
)


# OpenCASCADE: prefer the CMake config package (any prefix — NixOS, custom
# installs), fall back to the conventional /usr/include/opencascade layout.
find_package(OpenCASCADE QUIET)
if(OpenCASCADE_FOUND)
    # SYSTEM: OCC headers use deprecated std::iterator etc.; don't warn on them.
    include_directories(SYSTEM ${OpenCASCADE_INCLUDE_DIR})
    message(STATUS "OpenCASCADE ${OpenCASCADE_VERSION} found via CMake config: ${OpenCASCADE_INCLUDE_DIR}")
    set(OPENCASCADE_FOUND TRUE)
else()
    set(OPENCASCADE_INCLUDE_DIR "/usr/include/opencascade")
    if(EXISTS ${OPENCASCADE_INCLUDE_DIR})
        include_directories(SYSTEM ${OPENCASCADE_INCLUDE_DIR})
        message(STATUS "OpenCASCADE includes found at: ${OPENCASCADE_INCLUDE_DIR}")
        set(OPENCASCADE_FOUND TRUE)
    else()
        # Nothing builds without it, and a configure that carried on built a
        # tree that failed far from here, on a missing TopoDS_Shape.hxx. In a
        # tree configured before, this is usually a nix GC having taken the
        # OpenCASCADE it found: tools/fix-stale-nix-cache.sh.
        message(FATAL_ERROR "OpenCASCADE not found (OpenCASCADE_DIR=${OpenCASCADE_DIR}). "
                "If this tree built before, a nix GC took it: run tools/fix-stale-nix-cache.sh")
    endif()
endif()

# The OpenCASCADE patches the kernel carries (nix/occt-overlay.nix writes the
# list into its install, packaging/appimage/deps.sh too; apt's has none):
# src/cad/OccPatches.h, for the code that leans on one (a shell that need
# not draw again) and the tests of what they fix, which skip without it.
set(LOBOLE_OCC_PATCHES "")
if(OpenCASCADE_INCLUDE_DIR)
    get_filename_component(_occ_prefix "${OpenCASCADE_INCLUDE_DIR}/../.."
                           ABSOLUTE)
    if(EXISTS "${_occ_prefix}/share/lobole/occt-patches")
        file(STRINGS "${_occ_prefix}/share/lobole/occt-patches"
             LOBOLE_OCC_PATCHES)
    endif()
endif()
string(REPLACE ";" "," LOBOLE_OCC_PATCHES "${LOBOLE_OCC_PATCHES}")
message(STATUS "OpenCASCADE patches: ${LOBOLE_OCC_PATCHES}")
set_source_files_properties(src/cad/OccPatches.cpp PROPERTIES
    COMPILE_DEFINITIONS "LOBOLE_OCC_PATCHES=\"${LOBOLE_OCC_PATCHES}\"")
# A kernel carrying occt-inttools-fclass2d-leak.patch frees the classifier
# block a failed face leaves; apt's (the dispatched sanitizer CI job) still
# loses it, so SanitizerDefaults.cpp suppresses that leak only there. Global
# for the same reason as LOBOLE_SANITIZER_SOURCE_DIR, and only in a
# sanitizer build, so the normal tree's command lines do not move.
if((ENABLE_SANITIZERS OR ENABLE_TSAN) AND
   LOBOLE_OCC_PATCHES MATCHES "occt-inttools-fclass2d-leak")
  add_compile_definitions(LOBOLE_OCC_FREES_FAILED_FCLASS2D)
endif()

if(OPENCASCADE_FOUND)
    # Core OpenCASCADE libraries we need. With the config package these are
    # imported targets; with the /usr fallback, plain library names.
    set(OPENCASCADE_LIBS
        TKernel TKMath TKBRep TKG2d TKG3d TKGeomBase TKGeomAlgo
        TKTopAlgo TKPrim TKMesh TKBO TKXSBase TKShHealing TKOffset
        # Hidden-line-removed projection for 2D drawings (D0+).
        TKHLR
        # Visual-mesh export (interchange X2): the XCAF document stack +
        # RWMesh. The glTF/OBJ/PLY writers live in TKRWMesh through OCCT 7.7
        # and split into TKDE* in 7.8 (appended below when present).
        TKLCAF TKCAF TKXCAF TKVCAF TKRWMesh
        # Sketch text: StdPrs_BRepFont / Font_FTFont (FreeType glyph
        # outlines) live here. Named explicitly -- it used to arrive only
        # transitively, through TKVCAF (docs/sketching/README.md#text).
        TKService
        # LDOMParser, which reads an SVG into a sketch
        # (src/core/io/ImportSvg.cpp). It arrived through TKLCAF; named so
        # the dependency is stated.
        TKCDF
    )

    # STEP/STL data-exchange libraries were renamed in OCCT 7.8
    # (TKSTEP*/TKSTL -> TKDESTEP/TKDESTL)
    find_library(OCCT_TKDESTEP TKDESTEP)
    if(TARGET TKDESTEP OR OCCT_TKDESTEP)
        list(APPEND OPENCASCADE_LIBS TKDESTEP TKDESTL TKDEGLTF TKDEOBJ TKDEPLY
                                     TKDEIGES)
    else()
        # TKXDESTEP carries the XCAF-aware STEP reader/writer
        # (STEPCAFControl_*, the named/coloured import path) through 7.7; in
        # 7.8 it folded into TKDESTEP. Omitting it linked fine until the
        # importer started using XCAF, then failed only on the older OCC —
        # which is Ubuntu's, so nobody building here saw it.
        # IGES (IGESCAFControl_Reader) is TKIGES + TKXDEIGES here, the 7.6
        # layout stock Ubuntu's libocct-data-exchange-dev ships.
        list(APPEND OPENCASCADE_LIBS TKSTEP TKSTEPBase TKSTEPAttr TKSTEP209
                                     TKXDESTEP TKSTL TKIGES TKXDEIGES)
    endif()

    add_definitions(-DHAVE_OPENCASCADE)
endif()

# nativefiledialog-extended - native dialogs via the XDG desktop portal on
# Linux (D-Bus, out-of-process — the old in-process GTK chooser ABORTED the
# whole app when GSettings schemas weren't installed). If no portal service
# runs at runtime, FileDialogs falls back to the ImGui browser.
set(NFDE_DIR deps/nativefiledialog-extended)
if(EXISTS ${CMAKE_SOURCE_DIR}/${NFDE_DIR}/CMakeLists.txt)
    message(STATUS "Building nativefiledialog-extended from submodule (portal)")
    if(UNIX AND NOT APPLE)
        set(NFD_PORTAL ON CACHE BOOL "xdg-desktop-portal dialogs" FORCE)
    endif()
    set(NFD_BUILD_TESTS OFF CACHE BOOL "" FORCE)
    add_subdirectory(${NFDE_DIR})
    add_definitions(-DHAVE_NATIVEFILEDIALOG)
    set(HAVE_NATIVEFILEDIALOG ON)
    set(NFD_SOURCES "")
    set(NFD_LIBS nfd)
else()
    message(WARNING "nativefiledialog-extended submodule not found - will use ImGui file browser fallback")
    set(NFD_SOURCES "")
    set(NFD_LIBS "")
endif()

# Libraries
find_package(Vulkan REQUIRED)
set(LIBRARIES "glfw;Vulkan::Vulkan;spdlog::spdlog;${NFD_LIBS}")
# std::stacktrace (CrashHandler) needs libstdc++'s experimental archive
# (-lstdc++exp). Most gcc installs ship it, but some toolchains do not (e.g. the
# Freedesktop Flatpak SDK). Probe, and only link/define when it's actually
# available; CrashHandler falls back to glibc backtrace() when the macro is off.
if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
    include(CheckCXXSourceCompiles)
    set(CMAKE_REQUIRED_LIBRARIES stdc++exp)
    check_cxx_source_compiles("#include <stacktrace>
        int main() { return static_cast<int>(std::stacktrace::current().size()); }"
        HAVE_STDCXX_STACKTRACE)
    unset(CMAKE_REQUIRED_LIBRARIES)
    if(HAVE_STDCXX_STACKTRACE)
        list(APPEND LIBRARIES stdc++exp) # std::stacktrace backend
    else()
        message(STATUS "libstdc++exp absent — CrashHandler uses glibc backtrace()")
    endif()
endif()

# Add OpenCASCADE libraries if available
if(OPENCASCADE_FOUND)
    list(APPEND LIBRARIES ${OPENCASCADE_LIBS})
endif()

# Core library: geometry, document and scene logic. Must stay free of
# Vulkan/GLFW/ImGui so it can be unit-tested and scripted headlessly.
set(core_sources
    src/render/Camera.cpp
    # Every PNG the app writes (render/PngEncode.h).
    src/render/PngEncode.cpp
    src/common/BuildInfo.cpp
    # External programs fed on stdin (ffmpeg for the motion video export).
    src/common/ChildProcess.cpp
    src/common/Logger.cpp
    # Per-user directories and the runtime data root. In CORE, not the app:
    # core/parts, core/io/Autosaver and core/io/Settings all resolve paths
    # through it, and a test binary that links only core still needs them.
    src/common/RuntimePaths.cpp
    # FileLock, RevealInFileManager, the OS's name: what crash reports need
    # from each platform (core/io/CrashReports.h).
    src/common/Platform.cpp
    src/common/Watchdog.cpp
    src/render/OutlineEdges.cpp
    src/render/StillOutlines.cpp
    src/cad/BoundedRead.cpp
    src/cad/CurveSample.cpp
    src/cad/CADKernel.cpp
    src/cad/Integrate.cpp
    src/cad/OccPatches.cpp
    src/cad/OccSignals.cpp
    src/cad/KernelThreads.cpp
    src/cad/CADMeshConverter.cpp
    src/cad/CADMaterials.cpp
    src/cad/MeshExport.cpp
    src/cad/MeshRebuild.cpp
    src/cad/MeshShape.cpp
    src/cad/StepRead.cpp
    src/render/IBL.cpp
    src/cad/SketchPlane.cpp
    src/cad/FaceSelector.cpp
    src/core/io/Autosaver.cpp
    src/core/io/CrashReports.cpp
    src/core/io/RecentProjects.cpp
    # Pure logic despite living under remote/: a JSON file per open port,
    # no sockets and no ImGui, so the tests can link and exercise it.
    src/remote/InstanceRegistry.cpp
    # The typed-params grammar (docs/scripting/rpc.md#typed-contracts).
    src/remote/RpcContract.cpp
    # What a refusal was caused by (internal or deliberate), and the
    # non-finite numbers an answer holds.
    src/remote/RpcErrors.cpp
    # Which calls get refused, and why: a kind, never a value.
    src/remote/RefusalLog.cpp
    src/core/io/Checkpoints.cpp
    src/core/io/GitVault.cpp
    src/core/io/ProjectMerge.cpp
    src/core/io/ProjectStamp.cpp
    src/core/io/ImportAssembly.cpp
    src/core/io/ImportUpAxis.cpp
    src/core/io/MeshImportCost.cpp
    src/core/io/ImportCheck.cpp
    src/core/io/ImportDxf.cpp
    src/core/io/ImportSvg.cpp
    src/core/io/SketchImport.cpp
    src/core/Measure.cpp
    src/core/AssemblyQueries.cpp
    src/core/MeasureBlend.cpp
    src/core/BlendFit.cpp
    src/core/blend/BlendCheck.cpp
    src/core/SizeFit.cpp
    src/core/MeasureSeal.cpp
    src/core/MeasureInsertion.cpp
    src/core/SequenceTimeline.cpp
    src/core/MeasureSections.cpp
    src/core/MeasureExtents.cpp
    src/core/MeasureRadius.cpp
    src/core/MeasureContainment.cpp
    src/core/MeasureSeparation.cpp
    src/core/MeasureSight.cpp
    src/core/PrintSplit.cpp
    src/core/ThreadStandards.cpp
    src/core/FitStandards.cpp
    src/core/FitBands.cpp
    src/core/PrintAllowance.cpp
    src/core/PrintCheck.cpp
    src/core/PrintCheckMesh.cpp
    src/core/PrintSettings.cpp
    src/core/PrintedMass.cpp
    src/core/PartSource.cpp
    src/core/MassBasis.cpp
    src/core/SheetMetal.cpp
    src/core/features/BaseFlangeFeature.cpp
    src/core/features/EdgeFlangeFeature.cpp
    src/core/features/FlatPatternFeature.cpp
    src/core/features/UnfoldFeature.cpp
    src/core/features/HemFeature.cpp
    src/core/features/JogFeature.cpp
    src/core/features/FoldFeature.cpp
    src/core/features/CornerReliefFeature.cpp
    src/core/features/NormalCutFeature.cpp
    src/core/features/OpeningFeature.cpp
    src/core/features/RefoldFeature.cpp
    src/core/sheet/Unfold.cpp
    src/core/sheet/Flange.cpp
    src/core/sheet/Check.cpp
    src/core/tube/Rules.cpp
    src/core/tube/Check.cpp
    src/core/tube/CutList.cpp
    src/core/tube/MemberBodies.cpp
    src/core/tube/Frame.cpp
    src/core/io/ExportDxf.cpp
    src/core/ToleranceStack.cpp
    src/core/GeometricTolerance.cpp
    src/core/MassProps.cpp
    src/core/Feature.cpp
    src/core/features/ImportFeature.cpp
    src/core/Document.cpp
    src/core/Units.cpp
    src/core/Occurrence.cpp
    src/core/AssemblySnapshot.cpp
    src/core/BentPath.cpp
    src/core/Route.cpp
    src/core/RouteSolve.cpp
    src/core/Spring.cpp
    src/core/RouteField.cpp
    src/core/RouteAsked.cpp
    src/core/FaceLine.cpp
    src/core/Opening.cpp
    src/core/AssemblyCut.cpp
    src/core/AssemblyCutPush.cpp
    src/core/RouteProblem.cpp
    src/core/RoutePropose.cpp
    src/core/RouteSites.cpp
    src/core/RouteMirror.cpp
    src/core/RouteMotion.cpp
    src/core/RouteCarry.cpp
    src/core/RouteHermite.cpp
    src/core/CamProfileMath.cpp
    src/core/features/CamProfileFeature.cpp
    src/core/ContactFollower.cpp
    src/core/FollowerCheck.cpp
    src/core/AssemblyFlexible.cpp
    src/core/Attachment.cpp
    src/core/MateLimits.cpp
    src/core/AssemblyExprs.cpp
    src/core/AssemblyRelations.cpp
    src/core/AssemblySolve.cpp
    src/core/PatternMate.cpp
    src/core/AssemblyLoopSolve.cpp
    src/core/drawing/DrawingProjection.cpp
    src/core/drawing/ViewProjection.cpp
    src/core/drawing/DrawingDocument.cpp
    src/core/cam/JobDocument.cpp
    src/core/cam/CamMachine.cpp
    # Clipper2 is what CAM is optional ON, and these five need none of it: the
    # job document's names, its frames and bounds, what a pick resolves to, the
    # post's dialect list, and where parts sit in the sheet. They are the
    # document model and its file format, which exist whether or not this build
    # can generate a toolpath -- a job tab is a DocKind either way. Only
    # CamGeometry / CamDerive / CamStrategies (and CamAdaptive) actually offset
    # polygons, and those stay behind ENABLE_CAM below.
    src/core/cam/CamNames.cpp
    src/core/cam/CamSetup.cpp
    src/core/cam/CamPicks.cpp
    src/core/cam/CamTravel.cpp
    src/core/cam/CamMount.cpp
    src/core/cam/CamOtherSetups.cpp
    src/core/cam/CamOpFields.cpp
    src/core/cam/CamSketchCurves.cpp
    src/core/cam/CamPost.cpp
    src/core/cam/CamSetupSheet.cpp
    src/core/cam/CamRotaryFeed.cpp
    src/core/drawing/DrawingExport.cpp
    src/core/drawing/DrawingDxf.cpp
    src/core/drawing/DrawingDimension.cpp
    src/core/drawing/DrawingValidate.cpp
    src/core/drawing/DrawingCallout.cpp
    src/core/drawing/DrawingSection.cpp
    src/core/drawing/DrawingBalloons.cpp
    src/core/drawing/HarnessLayout.cpp
    src/core/io/Format.cpp
    src/core/Command.cpp
    src/core/SolvedSketches.cpp
    src/core/Expression.cpp
    src/core/ExprValue.cpp
    src/core/LookupTable.cpp
    src/core/Literals.cpp
    src/core/Requirements.cpp
    src/core/DocumentRefs.cpp
    src/core/PartMeasures.cpp
    src/core/DesignSweep.cpp
    src/core/Optimize.cpp
    src/core/Template.cpp
    src/core/catalog/Catalog.cpp
    src/core/io/GeometryCache.cpp
    src/core/parts/AxisStack.cpp
    src/core/parts/BoltJoint.cpp
    src/core/parts/BearingSeat.cpp
    src/core/parts/BearingTable.cpp
    src/core/parts/RetainingRingTable.cpp
    src/core/parts/HoseClampTable.cpp
    src/core/parts/SphericalTable.cpp
    src/core/parts/FastenerProfile.cpp
    src/core/parts/FastenerTable.cpp
    src/core/io/AtomicWrite.cpp
    src/core/io/Settings.cpp
    src/core/io/WindowGeometry.cpp
    src/core/io/Keymap.cpp
    src/core/io/MouseNav.cpp
    src/core/io/ReadContext.cpp
    src/core/io/Serialization.cpp
    src/core/io/SerializeFeatures.cpp
    src/core/io/SerializeSimulation.cpp
    src/core/io/SerializeStudies.cpp
    src/core/io/SerializeDrawingProjections.cpp
    src/core/io/SerializeRouteProblem.cpp
    src/core/io/SerializeRouteSolutions.cpp
    src/core/io/SerializeCam.cpp
    src/core/io/SerializePrintProfiles.cpp
    src/core/io/SerializePrintSettings.cpp
    src/core/io/PrintJob3mf.cpp
    src/core/io/ThreeMf.cpp
    src/core/io/SimModel.cpp
    src/core/io/MjcfWriter.cpp
    src/core/io/UrdfWriter.cpp
    src/core/io/SerializeConfigurations.cpp
    src/core/io/SerializeAssembly.cpp
    src/core/features/SketchFeature.cpp
    src/core/sketch/SketchProfile.cpp
    src/core/sketch/SketchInference.cpp
    src/core/sketch/SketchOrientation.cpp
    src/core/sketch/SketchText.cpp
    src/core/sketch/SketchSection.cpp
    src/core/sketch/SketchSilhouette.cpp
    src/core/sketch/SectionPieces.cpp
    src/core/sketch/SectionTrace.cpp
    src/core/sketch/SketchCandidates.cpp
    src/core/mesh/ReadRound.cpp
    src/core/mesh/ReadThread.cpp
    src/core/sketch/SketchSelection.cpp
    src/core/sketch/SketchFillet.cpp
    src/core/sketch/SketchSplit.cpp
    src/core/sketch/SketchSpline.cpp
    src/core/sketch/ExternalPrint.cpp
    src/core/features/ExtrudeFeature.cpp
    src/core/features/BearingFeature.cpp
    src/core/features/SphericalFeatures.cpp
    src/core/features/RetainingRingFeature.cpp
    src/core/features/HoseClampFeature.cpp
    src/core/features/RetainingRingGrooveFeature.cpp
    src/core/features/SnapHookFeature.cpp
    src/core/features/FastenerFeature.cpp
    src/core/features/DerivedFeature.cpp
    src/core/features/TemplateFeature.cpp
    src/core/features/DatumPlaneFeature.cpp
    src/core/features/FrameFeature.cpp
    src/core/Primitives.cpp
    src/core/MeshCollide.cpp
    src/core/MeshMeasure.cpp
    src/core/MeshOperand.cpp
    src/core/ImportAlign.cpp
    src/core/ScanCompare.cpp
    src/core/MeshFit.cpp
    src/core/DatumFrame.cpp
    src/core/ImportPlacement.cpp
    src/core/mesh/Align.cpp
    src/core/mesh/TriMesh.cpp
    src/core/mesh/MeshBlob.cpp
    src/core/mesh/MeshReaders.cpp
    src/core/mesh/ScanReaders.cpp
    src/thirdparty/miniply.cpp
    src/core/mesh/Fit.cpp
    src/core/mesh/Segment.cpp
    src/core/mesh/Grow.cpp
    src/core/mesh/Split.cpp
    src/core/mesh/MeshBvh.cpp
    src/core/mesh/Hull.cpp
    src/core/mesh/Slice.cpp
    src/core/mesh/Facing.cpp
    src/core/mesh/Register.cpp
    src/core/mesh/Deviation.cpp
    src/core/io/RecognitionJson.cpp
    src/core/MotionStudy.cpp
    src/core/MotionValue.cpp
    src/core/MotionClearance.cpp
    src/core/MateRange.cpp
    src/core/MotionSeats.cpp
    src/core/MotionSweep.cpp
    src/core/MateReactions.cpp
    src/core/SpringEquilibrium.cpp
    src/core/InputHash.cpp
    src/core/io/GlbAnimation.cpp
    src/core/BodyMode.cpp
    src/core/features/RevolveFeature.cpp
    src/core/features/ShellFeature.cpp
    src/core/DirectEdit.cpp
    src/core/FeatureTrial.cpp
    src/core/HeavyBuild.cpp
    src/core/features/DeleteFaceFeature.cpp
    src/core/features/OffsetFaceFeature.cpp
    src/core/features/MoveFaceFeature.cpp
    src/core/features/ReplaceFaceFeature.cpp
    src/core/features/LoftFeature.cpp
    src/core/features/RibFeature.cpp
    src/core/features/ThreadFeature.cpp
    src/core/features/WormFeature.cpp
    src/core/HelicalSweep.cpp
    src/core/SweepCrossing.cpp
    src/core/WormGear.cpp
    src/core/features/SweepFeature.cpp
    src/core/features/PipeFeature.cpp
    src/core/features/CopeFeature.cpp
    src/core/features/HoleFeature.cpp
    src/core/features/HolePatternFeature.cpp
    src/core/features/DraftFeature.cpp
    src/core/features/DatumAxisFeature.cpp
    src/core/features/CurveFeature.cpp
    src/core/features/BooleanFeature.cpp
    src/core/features/CradleFeature.cpp
    src/core/features/SweptVolumeFeature.cpp
    src/core/features/ConvexHullFeature.cpp
    src/core/features/SplitFeature.cpp
    src/core/features/RefineFeature.cpp
    src/core/ElementHistory.cpp
    src/core/PickCounts.cpp
    src/core/PlanarCorners.cpp
    src/core/ElementOrigin.cpp
    src/core/features/FilletFeature.cpp
    src/core/features/PatternFeature.cpp
    src/core/sketch/SketchSolver.cpp
    src/core/sketch/ConstraintEndCurvature.cpp
    src/core/sketch/ConstraintSplineJoint.cpp
    src/core/fem/FemStudy.cpp
    src/core/fem/FemMeshReport.cpp
    src/core/fem/FemMeshEstimate.cpp
    src/core/fem/FemMemory.cpp
    src/core/fem/FemFields.cpp
    src/core/fem/FemVtu.cpp
    src/core/fem/FemCheck.cpp
    src/core/fem/FemInputKey.cpp
    src/core/fem/SimDocument.cpp
    src/core/fem/SimMigration.cpp
    src/core/fem/SimStudy.cpp
    src/core/fem/SimGeometry.cpp
    src/core/fem/AssemblyStudy.cpp
    src/core/fem/FemSolver.cpp
    src/core/fem/FemBeam.cpp
    src/core/fem/FemShell.cpp
    src/core/fem/FemShellStudy.cpp
    src/core/fem/FemBeamStudy.cpp
    src/core/fem/FemBeamSizing.cpp
    src/core/fem/FemTopo.cpp
    src/core/fem/FemThermal.cpp
    # CalculiX as a study solver: a separate process fed a deck
    # (docs/simulation/README.md#calculix).
    src/core/fem/Calculix.cpp
)

find_package(nlohmann_json 3 REQUIRED)

# PlaneGCS constraint solver (vendored from FreeCAD, LGPL-2.1). Optional:
# needs Eigen3 + Boost headers. Gated by HAVE_PLANEGCS; SketchSolver falls
# back to a no-op stub if unavailable.
# No version in find_package: Eigen's config accepts only its own major
# version, so `Eigen3 3.3` turned Eigen 5 (Arch) away and silently switched
# the sketch solver and FEM off. 3.3 is still the floor, checked here.
find_package(Eigen3 QUIET)
if(Eigen3_FOUND AND Eigen3_VERSION VERSION_LESS 3.3)
    message(WARNING "Eigen ${Eigen3_VERSION} is older than 3.3: sketch solver and FEM off")
    set(Eigen3_FOUND FALSE)
endif()
find_package(Boost QUIET)
if(Eigen3_FOUND AND Boost_FOUND)
    set(PLANEGCS_SOURCES
        deps/planegcs/GCS.cpp deps/planegcs/Constraints.cpp
        deps/planegcs/Geo.cpp deps/planegcs/SubSystem.cpp
        deps/planegcs/qp_eq.cpp)
    # SHARED (not STATIC): PlaneGCS is LGPL-2.1 and locally modified; a shared
    # library satisfies LGPL's relink requirement automatically (users can swap
    # the .so). Perf impact is nil — the designer_core->planegcs boundary is
    # crossed once per sketch solve, and the hot inner loops (+ header-only
    # Eigen) stay inlined inside the .so.
    add_library(planegcs SHARED ${PLANEGCS_SOURCES})
    target_compile_features(planegcs PUBLIC cxx_std_20)
    target_include_directories(planegcs PUBLIC deps/planegcs)
    target_link_libraries(planegcs PUBLIC Eigen3::Eigen Boost::boost)
    set(HAVE_PLANEGCS TRUE)
    message(STATUS "PlaneGCS enabled (Eigen + Boost found)")
else()
    message(WARNING "PlaneGCS disabled: Eigen3/Boost not found")
endif()

# Netgen tetrahedral mesher (LGPL, linked — not vendored; see THIRD_PARTY.md).
# Optional, gated HAVE_NETGEN on the HAVE_PLANEGCS template: the app builds and
# runs without it (fem::Mesh returns a "built without FEM support" error).
# The wrapper is its own static library so Netgen's heavy build requirements
# (the PARALLEL/MPI defines and -fabi-version=17 the nixpkgs package was built
# with, which must match or the process heap-corrupts — proven in the FEM0
# spike) stay contained to FemMesher.cpp and never leak into the rest of core.
find_package(Netgen CONFIG QUIET)
add_library(fem_mesher STATIC src/core/fem/FemMesher.cpp)
target_include_directories(fem_mesher PRIVATE src)
# spdlog too, for its compile definitions: without them a Windows build
# takes the headers as header-only and defines what the DLL already does.
target_link_libraries(fem_mesher PRIVATE glm::glm spdlog::spdlog)
target_compile_definitions(fem_mesher PRIVATE GLM_FORCE_DEPTH_ZERO_TO_ONE)
if(OPENCASCADE_FOUND)
    target_link_libraries(fem_mesher PRIVATE ${OPENCASCADE_LIBS})
endif()
if(Netgen_FOUND AND OPENCASCADE_FOUND)
    set(HAVE_NETGEN TRUE)
    # Linking nglib/ngcore PRIVATE applies their include dirs, PARALLEL/ABI
    # definitions and -fabi-version=17 to this TU only; $<LINK_ONLY> keeps them
    # out of designer_core's usage requirements.
    target_link_libraries(fem_mesher PRIVATE nglib ngcore)
    target_compile_definitions(fem_mesher PRIVATE HAVE_NETGEN)
    if(CMAKE_CXX_COMPILER_ID MATCHES "Clang")
        set_target_properties(fem_mesher PROPERTIES CXX_STANDARD 20)
    endif()
    message(STATUS "Netgen enabled (FEM meshing)")
else()
    message(WARNING "Netgen not found: FEM meshing disabled (app runs; run_study errors)")
endif()

# What this build IS, for Help > About and for bug reports (src/common/BuildInfo).
# The commit is read at CONFIGURE time — it names the commit the build tree was
# configured on, which is why About says so rather than implying it is live.
execute_process(COMMAND git -C ${CMAKE_CURRENT_SOURCE_DIR} rev-parse --short HEAD
                OUTPUT_VARIABLE LOBOLE_GIT_COMMIT
                OUTPUT_STRIP_TRAILING_WHITESPACE
                ERROR_QUIET)
# A release's source tarball has no .git; tools/source-tarball.sh writes the
# commit into it instead.
if(NOT LOBOLE_GIT_COMMIT AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/.lobole-commit")
    file(STRINGS "${CMAKE_CURRENT_SOURCE_DIR}/.lobole-commit" LOBOLE_GIT_COMMIT
         LIMIT_COUNT 1)
endif()

# Optional features that bring a dependency of their own. Both default ON
# where the dependency is present, and both can be switched off outright —
# a build flag is cheaper than trusting that a dependency stays small.
option(ENABLE_CAM "Milling toolpaths + G-code (vendored Clipper2)" ON)
option(ENABLE_TERMINAL "Embedded terminal panel (libvterm)" ON)
# Adaptive clearing is LGPL (like PlaneGCS): separable on purpose, both so it
# can be dropped and so the licence boundary stays a dynamic link.
option(ENABLE_CAM_ADAPTIVE "Adaptive clearing (LGPL libarea, linked as a shared library)" ON)

# Clipper2 (vendored, Boost licence): polygon offsetting for CAM toolpaths
# (docs/cam/README.md), and the 2D sections the insertion check reads
# (docs/inspect/README.md#insertion) -- which is why it is built whether or
# not CAM is: the check is not optional. Vendored rather than found: it is
# packaged in nixpkgs but not in Ubuntu, and three .cpp files are cheaper
# than an optional dependency that silently drops a workstream on half the
# CI matrix.
set(CLIPPER2_DIR ${CMAKE_SOURCE_DIR}/deps/clipper2/CPP/Clipper2Lib)
if(NOT EXISTS ${CLIPPER2_DIR}/src/clipper.engine.cpp)
    message(FATAL_ERROR "deps/clipper2 is missing: git submodule update --init")
endif()
add_library(clipper2 STATIC
    ${CLIPPER2_DIR}/src/clipper.engine.cpp
    ${CLIPPER2_DIR}/src/clipper.offset.cpp
    ${CLIPPER2_DIR}/src/clipper.rectclip.cpp)
target_include_directories(clipper2 SYSTEM PUBLIC ${CLIPPER2_DIR}/include)
# USINGZ gives Point64 a `z` field and Clipper64 a SetZCallback, which
# libarea's Adaptive relies on to track which input edge produced each
# output vertex. It changes the LAYOUT of Point64, so it has to be PUBLIC:
# one translation unit compiled without it and the two disagree about a
# struct they both pass around.
target_compile_definitions(clipper2 PUBLIC USINGZ)
set_target_properties(clipper2 PROPERTIES POSITION_INDEPENDENT_CODE ON)

# manifold (vendored submodule, Apache-2.0): exact, watertight booleans of
# triangle meshes, and iso-surface extraction
# (docs/architecture.md#libraries-and-targets). Built here from its sources,
# as clipper2 is, rather than through its own CMakeLists, which fetches
# dependencies, installs a static library and its headers into our packages,
# and adds its test suite. Static (Apache-2.0 needs no relinking boundary),
# serial (MANIFOLD_PAR off: no TBB; our parallel::For runs it on worker
# threads), and its CrossSection on the Clipper2 above -- USINGZ and all,
# since that define is the Point64 layout every user of the target must
# agree on.
set(MANIFOLD_DIR ${CMAKE_SOURCE_DIR}/deps/manifold)
if(NOT EXISTS ${MANIFOLD_DIR}/src/boolean3.cpp)
    message(FATAL_ERROR "deps/manifold is missing: git submodule update --init")
endif()
add_library(manifold STATIC
    ${MANIFOLD_DIR}/src/boolean3.cpp
    ${MANIFOLD_DIR}/src/boolean_result.cpp
    ${MANIFOLD_DIR}/src/constructors.cpp
    ${MANIFOLD_DIR}/src/csg_tree.cpp
    ${MANIFOLD_DIR}/src/edge_op.cpp
    ${MANIFOLD_DIR}/src/execution_impl.cpp
    ${MANIFOLD_DIR}/src/face_op.cpp
    ${MANIFOLD_DIR}/src/impl.cpp
    ${MANIFOLD_DIR}/src/manifold.cpp
    ${MANIFOLD_DIR}/src/minkowski.cpp
    ${MANIFOLD_DIR}/src/polygon.cpp
    ${MANIFOLD_DIR}/src/properties.cpp
    ${MANIFOLD_DIR}/src/quickhull.cpp
    ${MANIFOLD_DIR}/src/sdf.cpp
    ${MANIFOLD_DIR}/src/smoothing.cpp
    ${MANIFOLD_DIR}/src/sort.cpp
    ${MANIFOLD_DIR}/src/subdivision.cpp
    ${MANIFOLD_DIR}/src/tree2d.cpp
    ${MANIFOLD_DIR}/src/cross_section/cross_section.cpp)
target_include_directories(manifold SYSTEM PUBLIC ${MANIFOLD_DIR}/include)
target_link_libraries(manifold PRIVATE clipper2)
target_compile_definitions(manifold PUBLIC MANIFOLD_PAR=-1
                                           MANIFOLD_CROSS_SECTION)
# Its own build's floating-point flags: a fused multiply-add changes the
# predicates' results, and manifold's robustness rests on them. -w: a
# vendored tree's warnings are not ours to read in every build log.
target_compile_options(manifold PRIVATE -ffp-contract=off
                                        -fexcess-precision=standard -w)
set_target_properties(manifold PROPERTIES POSITION_INDEPENDENT_CODE ON)
# Its version as its own CMakeLists states it, for the one file that says.
file(STRINGS ${MANIFOLD_DIR}/CMakeLists.txt _manifold_version_lines
     REGEX "^set\\(MANIFOLD_VERSION_(MAJOR|MINOR|PATCH) [0-9]+\\)")
string(REGEX REPLACE "[^0-9;]" "" _manifold_version "${_manifold_version_lines}")
string(REPLACE ";" "." _manifold_version "${_manifold_version}")
list(APPEND core_sources src/core/mesh/MeshBoolean.cpp src/core/mesh/Field.cpp)
set_source_files_properties(src/core/mesh/MeshBoolean.cpp PROPERTIES
    COMPILE_DEFINITIONS "LOBOLE_MANIFOLD_VERSION=\"${_manifold_version}\"")
# One boolean of two organic fixture meshes as a program of its own, built
# only by name: the mingw cross build has no test suite, so this is what
# runs manifold there, under Wine (packaging/windows/manifold-probe.nix).
# Pure data, so no designer_core and none of its DLLs; static on Windows,
# so the .exe runs alone.
add_executable(mesh_boolean_probe EXCLUDE_FROM_ALL
    tests/mesh_boolean_probe.cpp tests/mesh_organic.cpp
    src/core/mesh/TriMesh.cpp src/core/mesh/MeshBoolean.cpp)
target_include_directories(mesh_boolean_probe PRIVATE src tests)
target_link_libraries(mesh_boolean_probe PRIVATE manifold glm::glm)
if(WIN32)
    target_link_options(mesh_boolean_probe PRIVATE -static)
endif()
# Writes one organic fixture as STL with its answers, for the bench's mesh
# workloads (tools/bench_workloads.py), which build it by name.
add_executable(mesh_fixture_writer EXCLUDE_FROM_ALL
    tests/mesh_fixture_writer.cpp tests/mesh_organic.cpp
    src/core/mesh/TriMesh.cpp)
target_include_directories(mesh_fixture_writer PRIVATE src tests)
target_link_libraries(mesh_fixture_writer PRIVATE glm::glm)

if(NOT ENABLE_CAM)
    message(STATUS "CAM disabled (-DENABLE_CAM=OFF)")
else()
    set(HAVE_CAM ON)
    list(APPEND core_sources src/core/cam/CamGeometry.cpp
                             src/core/cam/CamDerive.cpp
                             src/core/cam/CamDropCutter.cpp
                             src/core/cam/CamSurface.cpp
                             src/core/cam/CamSurfacePick.cpp
                             src/core/cam/CamSurfaceStore.cpp
                             src/core/cam/CamStrategies.cpp
                             src/core/cam/CamEngrave.cpp
                             src/core/cam/CamThreadMill.cpp
                             src/core/cam/CamComp.cpp
                             src/core/cam/CamSurfaceStrategies.cpp
                             src/core/cam/CamGcode.cpp
                             src/core/cam/CamRotary.cpp
                             src/core/cam/CamVerify.cpp
                             src/core/cam/CamFindings.cpp
                             src/core/cam/CamFeeds.cpp
                             src/core/cam/CamSim.cpp
                             src/core/cam/CamStockMesh.cpp)
    message(STATUS "Clipper2 found - CAM enabled")

    # Adaptive clearing (C8): Kresimir Tusek's Adaptive2d from FreeCAD's
    # libarea, vendored at deps/libarea/ from FreeCAD b2da06bf.
    #
    # It is **LGPL-2.1-or-later**, so it is built as its OWN SHARED LIBRARY and
    # linked dynamically, never absorbed into designer_core: the LGPL's
    # relinking condition is satisfied by a boundary a user can replace. Do
    # not "simplify" this to a static library or fold the sources into
    # core_sources — the arrangement is the point, not the build tidiness.
    # (libarea's own Clipper1, which Adaptive uses internally, is BSL-1.0 and
    # rides along inside the same .so.)
    set(LIBAREA_DIR ${CMAKE_SOURCE_DIR}/deps/libarea)
    if(ENABLE_CAM_ADAPTIVE AND EXISTS ${LIBAREA_DIR}/Adaptive.cpp)
        set(HAVE_CAM_ADAPTIVE ON)
        add_library(designer_adaptive SHARED
            ${LIBAREA_DIR}/Adaptive.cpp
            ${LIBAREA_DIR}/clipper.cpp)
        target_include_directories(designer_adaptive SYSTEM PUBLIC
            ${LIBAREA_DIR})
        target_link_libraries(designer_adaptive PRIVATE clipper2)
        set_target_properties(designer_adaptive PROPERTIES
            POSITION_INDEPENDENT_CODE ON
            SOVERSION 1
            VERSION 1.0.0)
        message(STATUS "libarea found - adaptive clearing enabled (LGPL, shared)")
    elseif(NOT ENABLE_CAM_ADAPTIVE)
        message(STATUS "Adaptive clearing disabled (-DENABLE_CAM_ADAPTIVE=OFF)")
    else()
        message(STATUS "deps/libarea missing - adaptive clearing disabled")
    endif()
    # Compiled with OR without libarea: its #else half answers "not in this
    # build" for the clearing, and the request/key/cache half
    # (docs/ui/long-operations.md) is plain C++ that every CAM build needs.
    list(APPEND core_sources src/core/cam/CamAdaptive.cpp)
endif()

# libvterm: the terminal panel's VT emulation (docs/ui/terminal.md).
# Optional — without it the panel compiles out and the preference hides,
# because a CAD app must still build on a machine that has no terminal
# library. Ubuntu: libvterm-dev; nix: libvterm-neovim (in shell.nix).
find_package(PkgConfig QUIET)
if(ENABLE_TERMINAL AND PkgConfig_FOUND AND NOT WIN32)
    pkg_check_modules(VTERM QUIET vterm)
endif()
if(NOT ENABLE_TERMINAL)
    message(STATUS "Terminal panel disabled (-DENABLE_TERMINAL=OFF)")
elseif(VTERM_FOUND)
    set(HAVE_TERMINAL ON)
    list(APPEND core_sources src/common/TerminalScreen.cpp
                             src/common/PtySession.cpp)
    message(STATUS "libvterm found - terminal panel enabled")
else()
    message(STATUS "libvterm not found - terminal panel disabled")
endif()

# -Werror=switch, for src/core/cam/ ONLY.
#
# The CAM dispatches are deliberately `default:`-less switches on OpType, so
# -Wswitch names a type nobody wrote a case for. -Werror is off tree-wide
# (see the comment above -Wall), which made that guarantee notional: the
# warning went into a build log while `DeriveOperation` fell through and
# returned a DEFAULT Operation -- top 0, bottom -1, no target -- reporting
# ok. That shipped once for Adaptive and tests/test_cam.cpp is named after it.
#
# Scoped to this directory rather than raised tree-wide: it is where an enum
# with a row-per-value table is dispatched on, and it is about to grow two
# more values.
set(cam_sources ${core_sources})
list(FILTER cam_sources INCLUDE REGEX "src/core/cam/")
set_source_files_properties(${cam_sources} PROPERTIES COMPILE_OPTIONS
                            "-Werror=switch")

add_library(designer_core STATIC ${core_sources})
if(WIN32)
    # ShellExecuteW: platform::RevealInFileManager.
    target_link_libraries(designer_core PUBLIC shell32)
endif()
target_compile_definitions(designer_core PUBLIC
    LOBOLE_VERSION="${PROJECT_VERSION}")
# The commit on the ONE file that reads it. As a PUBLIC define it was on 409
# of 427 sources, so every reconfigure at a new commit recompiled all of them
# and no worktree (configured at its own commit) could hit ccache.
# The test engine is a define of designer_app, which this library does not
# see: without it here every Build: line (crash reports, --version) said "no
# test engine" in a build that has one.
set(BUILD_INFO_DEFINITIONS "LOBOLE_GIT_COMMIT=\"${LOBOLE_GIT_COMMIT}\"")
if(ENABLE_TEST_ENGINE)
    list(APPEND BUILD_INFO_DEFINITIONS HAVE_TEST_ENGINE)
endif()
set_source_files_properties(src/common/BuildInfo.cpp PROPERTIES
    COMPILE_DEFINITIONS "${BUILD_INFO_DEFINITIONS}")
target_include_directories(designer_core PUBLIC src)
target_link_libraries(designer_core PUBLIC spdlog::spdlog nlohmann_json::nlohmann_json fem_mesher)
target_link_libraries(designer_core PUBLIC clipper2 manifold)
if(HAVE_CAM)
    target_compile_definitions(designer_core PUBLIC HAVE_CAM)
endif()
if(HAVE_CAM_ADAPTIVE)
    target_compile_definitions(designer_core PUBLIC HAVE_CAM_ADAPTIVE)
    # PRIVATE would still put the .so on the link line of everything that
    # links designer_core; the point of the boundary is that only the bridge
    # translation unit touches the LGPL symbols.
    target_link_libraries(designer_core PUBLIC designer_adaptive)
endif()
if(HAVE_TERMINAL)
    target_compile_definitions(designer_core PUBLIC HAVE_TERMINAL)
    target_include_directories(designer_core PUBLIC ${VTERM_INCLUDE_DIRS})
    target_link_libraries(designer_core PUBLIC ${VTERM_LINK_LIBRARIES})
    # forkpty lives in libutil on older glibc, in libc since 2.34.
    find_library(UTIL_LIBRARY util)
    if(UTIL_LIBRARY)
        target_link_libraries(designer_core PUBLIC ${UTIL_LIBRARY})
    endif()
endif()
if(HAVE_NETGEN)
    # Lets core sources (and tests, transitively) switch on FEM availability
    # without pulling in any Netgen header.
    target_compile_definitions(designer_core PUBLIC HAVE_NETGEN)
endif()
# The FEM solver (FemSolver.cpp) needs Eigen directly — independently of
# PlaneGCS, which links Eigen only through its own target. Eigen is header-only,
# so this is a compile requirement; gated HAVE_FEM_SOLVER so a build without
# Eigen still links (Solve returns an error).
if(Eigen3_FOUND)
    target_link_libraries(designer_core PUBLIC Eigen3::Eigen)
    target_compile_definitions(designer_core PUBLIC HAVE_FEM_SOLVER)
    set(HAVE_FEM_SOLVER ON)
    # A6's mate-loop solve (AssemblyLoopSolve.cpp) also needs Eigen, but it is
    # not the FEM solver and must not be gated on it — its own name, so that
    # dropping one never silently disables the other. Absent it, mate loops
    # are reported exactly as A3 reported them.
    target_compile_definitions(designer_core PUBLIC HAVE_EIGEN)
    set(HAVE_EIGEN ON)
endif()
# Spectra: header-only sparse eigensolver for FEM modal analysis. Optional,
# gated HAVE_SPECTRA on the HAVE_FEM_SOLVER template: absent it, static FEM still
# works and modal solves return "built without modal support". Pulls Eigen.
find_package(Spectra QUIET)
if(Spectra_FOUND AND Eigen3_FOUND)
    target_link_libraries(designer_core PUBLIC Spectra::Spectra)
    target_compile_definitions(designer_core PUBLIC HAVE_SPECTRA)
    set(HAVE_SPECTRA ON)
    message(STATUS "Spectra enabled (FEM modal analysis)")
else()
    message(WARNING "Spectra not found: FEM modal analysis disabled")
endif()
if(HAVE_PLANEGCS)
    target_link_libraries(designer_core PUBLIC planegcs)
    target_compile_definitions(designer_core PUBLIC HAVE_PLANEGCS)
endif()
# Vulkan clip-space conventions everywhere glm is used (propagates to all
# dependents): depth 0..1; the Y-flip lives in Camera::UpdateProjectionMatrix
target_compile_definitions(designer_core PUBLIC GLM_FORCE_DEPTH_ZERO_TO_ONE)
if(OPENCASCADE_FOUND)
    target_link_libraries(designer_core PUBLIC ${OPENCASCADE_LIBS})
endif()

# Precompiled header for the heavy, stable includes. CADKernel.h drags in the
# whole OpenCASCADE header tree, which otherwise re-parses in every core TU and
# dominates compile time. PRIVATE so it applies to designer_core's own sources
# only (not dependents). Kept off the app target, whose ImGui sources shouldn't
# be forced to include OCC.
if(ENABLE_PCH)
target_precompile_headers(designer_core PRIVATE
    "${CMAKE_SOURCE_DIR}/src/cad/CADKernel.h"
    <glm/glm.hpp>
    <nlohmann/json.hpp>
    <vector> <string> <memory> <optional> <variant> <map> <array>
)
endif()

# Application: windowing, rendering, UI.
set(app_sources
    src/app/main.cpp
    src/app/GpuOwners.cpp
    src/app/FramePacer.cpp
    src/app/FrameReuse.cpp
    src/app/WaylandFrames.cpp
    src/app/StartupReport.cpp
    src/render/VulkanCommon.cpp
    src/render/GpuTimer.cpp
    src/render/GpuDiagnostics.cpp
    src/app/CrashHandler.cpp
    src/app/ParentWatch.cpp
    src/app/StopSignal.cpp
    src/render/IBLTextures.cpp
    src/render/MeshRenderer.cpp
    src/render/OutlineRenderer.cpp
    src/render/ShadowRenderer.cpp
    src/render/SSAORenderer.cpp
    src/render/RayTracingRenderer.cpp
    src/render/SketchRenderer.cpp
    src/render/UnderlayRenderer.cpp
    src/render/FieldRenderer.cpp
    src/render/StockRenderer.cpp
    src/app/GuiTests.cpp
    src/app/guitests/GuiTestsCommon.cpp
    src/app/guitests/GuiTestsShell.cpp
    src/app/guitests/GuiTestsModeling.cpp
    src/app/guitests/GuiTestsSketch.cpp
    src/app/guitests/GuiTestsViewport.cpp
    src/app/guitests/GuiTestsDemo.cpp
    src/app/guitests/GuiTestsAssembly.cpp
    src/app/guitests/GuiTestsFlexible.cpp
    src/app/guitests/GuiTestsRoutes.cpp
    src/app/guitests/GuiTestsDrawing.cpp
    src/app/guitests/GuiTestsCam.cpp
    src/app/guitests/GuiTestsSimulation.cpp
    src/app/guitests/GuiTestsProject.cpp
    src/app/guitests/GuiTestsTerminal.cpp
    src/ui/UI.cpp
    src/ui/DockLayout.cpp
    src/ui/MainMenuBar.cpp
    src/ui/FeatureTreePanel.cpp
    src/ui/OccurrencePanel.cpp
    src/ui/ListSelection.cpp
    src/ui/StudyPanel.cpp
    src/ui/DrawingPanel.cpp
    src/ui/DrawingAnnotate.cpp
    src/ui/ConfigurationsPanel.cpp
    src/ui/VariablesPanel.cpp
    src/ui/TablesPanel.cpp
    src/ui/LiteralsPanel.cpp
    src/ui/RequirementsPanel.cpp
    src/ui/DesignSweepPanel.cpp
    src/ui/LiteralActions.cpp
    src/ui/HistoryPanel.cpp
    src/ui/DiskPoller.cpp
    src/ui/ConflictsPanel.cpp
    src/ui/BackgroundJobs.cpp
    src/ui/BodyMeasures.cpp
    src/ui/ImportJob.cpp
    src/ui/FeatureBuildJob.cpp
    src/ui/OpenJob.cpp
    src/ui/ProjectImport.cpp
    src/ui/ProjectImportJob.cpp
    src/ui/UnsavedPrompt.cpp
    src/ui/FloatingWindow.cpp
    src/ui/SyncJob.cpp
    src/ui/SettingsWindow.cpp
    src/ui/CamJobs.cpp
    src/ui/CamPanel.cpp
    src/ui/CamPlayback.cpp
    src/ui/CamTool.cpp
    src/ui/CamTree.cpp
    src/ui/SimTree.cpp
    src/ui/SimGeometryPanel.cpp
    src/ui/CamGenerate.cpp
    src/ui/CamSetupSheet.cpp
    src/ui/PerfHud.cpp
    src/ui/TerminalPanel.cpp
    src/ui/AskReference.cpp
    src/ui/SketchToolbar.cpp
    src/ui/BearingTool.cpp
    src/ui/JointTool.cpp
    src/ui/PatternMateActions.cpp
    src/ui/FastenerTool.cpp
    src/ui/DerivedActions.cpp
    src/ui/TemplateActions.cpp
    src/ui/TemplatePanel.cpp
    src/ui/FileDialogs.cpp
    src/ui/ProjectActions.cpp
    src/ui/RendererSync.cpp
    src/ui/MeasureActions.cpp
    src/ui/AlignTool.cpp
    src/ui/ScanCompareTool.cpp
    src/ui/FitTool.cpp
    src/ui/SectionToSketch.cpp
    src/ui/ScanRelations.cpp
    src/ui/CreateActions.cpp
    src/ui/DocumentSlots.cpp
    src/ui/ViewActions.cpp
    src/ui/DrawingActions.cpp
    src/ui/DrawingJob.cpp
    src/ui/SceneOverlays.cpp
    src/ui/VariableActions.cpp
    src/ui/CatalogActions.cpp
    src/ui/CatalogPanel.cpp
    src/ui/TolerancePanel.cpp
    src/ui/SheetMetalPanel.cpp
    src/ui/ToleranceActions.cpp
    src/ui/SketchOverlay.cpp
    src/ui/ImportActions.cpp
    src/ui/AssemblyActions.cpp
    src/ui/UndoMemory.cpp
    src/ui/BodyAppearance.cpp
    src/ui/StepExport.cpp
    src/ui/StlExport.cpp
    src/ui/ThreeMfExport.cpp
    src/ui/SimExport.cpp
    src/ui/PrintCheckActions.cpp
    src/ui/PrintJobActions.cpp
    src/ui/Bom.cpp
    src/ui/PartSources.cpp
    src/ui/SourcePanel.cpp
    src/ui/MateActions.cpp
    src/ui/GizmoInput.cpp
    src/ui/FlexibleActions.cpp
    src/ui/TessellationCache.cpp
    src/ui/BearingActions.cpp
    src/ui/SphericalActions.cpp
    src/ui/RetainingRingActions.cpp
    src/ui/HoseClampActions.cpp
    src/ui/FastenerActions.cpp
    src/ui/BoltLoads.cpp
    src/ui/RouteActions.cpp
    src/ui/SpringActions.cpp
    src/ui/OpeningActions.cpp
    src/ui/RouteProblems.cpp
    src/ui/RouteClips.cpp
    src/ui/HarnessDrawing.cpp
    src/ui/RoutePanel.cpp
    src/ui/RouteLive.cpp
    src/ui/OpeningTool.cpp
    src/ui/AssemblyCutTool.cpp
    src/ui/AttachTool.cpp
    src/ui/AssemblyCutActions.cpp
    src/ui/AssemblyPartEdit.cpp
    src/ui/RouteTool.cpp
    src/ui/MotionActions.cpp
    src/ui/DisplayPose.cpp
    src/ui/Shutter.cpp
    src/ui/ReactionActions.cpp
    src/ui/MotionVideo.cpp
    src/ui/SequencePlayback.cpp
    src/ui/JobActions.cpp
    src/ui/MachineActions.cpp
    src/ui/PrintProfileActions.cpp
    src/ui/SimulationActions.cpp
    src/ui/SimRunActions.cpp
    src/ui/SimulationView.cpp
    src/ui/FeatureEditor.cpp
    src/ui/ExprInput.cpp
    src/ui/ExprComplete.cpp
    src/ui/PreviewFeature.cpp
    src/ui/PrimitiveTool.cpp
    src/ui/PreviewHandles.cpp
    src/ui/ViewportHandleDraw.cpp
    src/ui/Overlays.cpp
    src/ui/TextFit.cpp
    src/ui/Theme.cpp
    src/ui/ViewportInput.cpp
    src/ui/MeasureOverlay.cpp
    src/ui/SelectionPipeline.cpp
    src/ui/CommandPalette.cpp
    src/ui/Commands.cpp
    src/ui/SketchInteraction.cpp
    src/ui/SketchTools.cpp
    src/ui/SketchDimensions.cpp
    src/ui/SketchToolOverlay.cpp
    src/ui/SketchDimensionDraw.cpp
    src/ui/SketchPick.cpp
    src/ui/SketchOps.cpp
    src/ui/Toolbar.cpp
    src/ui/Icons.cpp
    src/ui/Widgets.cpp
    src/render/RenderSheet.cpp
    src/render/Screenshot.cpp
    src/render/FrameStream.cpp
    src/remote/RemoteServer.cpp
    src/remote/RemoteSession.cpp
    src/remote/RemoteDispatch.cpp
    src/remote/MethodFind.cpp
    src/remote/ReturnsCheck.cpp
    src/remote/RemoteUiActions.cpp
    src/remote/ScriptedFocus.cpp
    src/remote/RemoteConfigurations.cpp
    src/remote/RemoteSheetMetal.cpp
    src/remote/RemoteTube.cpp
    src/remote/RemoteRouting.cpp
    src/remote/RemoteSources.cpp
    src/remote/RemoteAssemblyCuts.cpp
    src/remote/RemotePrint.cpp
    src/remote/RemoteRequirements.cpp
    src/remote/RemoteRequirementDetail.cpp
    src/remote/InputKeys.cpp
    src/remote/RemoteSimulation.cpp
    src/remote/RemoteBeam.cpp
    src/remote/RemoteBeamSizing.cpp
    src/remote/RemoteShell.cpp
    src/remote/RemoteCam.cpp
    src/remote/RemoteMeasure.cpp
    src/remote/ElementQuery.cpp
    src/remote/RemoteContact.cpp
    src/remote/RemotePrintFit.cpp
    src/remote/RemoteScanCompare.cpp
    src/remote/RemoteCatalog.cpp
    src/remote/RemoteModeling.cpp
    src/remote/RemoteDrawings.cpp
    src/remote/RemoteAssembly.cpp
    src/remote/RemoteMotion.cpp
    src/remote/RemoteReactions.cpp
    src/remote/RemoteCheckModel.cpp
    src/remote/RemoteSprings.cpp
    src/remote/RemoteProject.cpp
    src/remote/RemoteTemplates.cpp
)

# UI fonts, loaded at runtime relative to the executable
file(COPY ${CMAKE_SOURCE_DIR}/deps/imgui/misc/fonts/Roboto-Medium.ttf
     DESTINATION ${CMAKE_BINARY_DIR}/assets/fonts)
file(COPY ${CMAKE_SOURCE_DIR}/deps/fonts/fa-solid-900.ttf
     DESTINATION ${CMAKE_BINARY_DIR}/assets/fonts)
# Designer's own icon font is REGENERATED (tools/icons/build_icon_font.py), so
# it is copied with configure_file: file(COPY) runs only at configure time, and
# a rebuilt font never reached the build tree (docs/ui/README.md#icons).
configure_file(${CMAKE_SOURCE_DIR}/deps/fonts/designer-icons.ttf
               ${CMAKE_BINARY_DIR}/assets/fonts/designer-icons.ttf COPYONLY)
# Monospace for the terminal panel: the UI font has no box-drawing glyphs, and
# a TUI drawn in a proportional font is unreadable (docs/ui/terminal.md).
file(COPY ${CMAKE_SOURCE_DIR}/deps/fonts/JetBrainsMono-Regular.ttf
     DESTINATION ${CMAKE_BINARY_DIR}/assets/fonts)
# The outline font of sketch text (font "sans"), read by the CORE through
# RuntimePaths::DataDir(), so the test binary finds it too
# (docs/sketching/README.md#text).
file(COPY ${CMAKE_SOURCE_DIR}/deps/fonts/LiberationSans-Regular.ttf
     DESTINATION ${CMAKE_BINARY_DIR}/assets/fonts)
# The lobole Python package (the MCP server among it), beside the assets:
# the terminal panel points a Claude Code session at THIS instance by
# generating a config that runs `python3 -m lobole.mcp` from here, so it has
# to exist in a dev tree and in an install alike (installed below).
file(COPY ${CMAKE_SOURCE_DIR}/python/lobole
     DESTINATION ${CMAKE_BINARY_DIR}/assets/python
     PATTERN "__pycache__" EXCLUDE)
include_directories(${CMAKE_SOURCE_DIR}/deps/fonts)

# Studio HDRI for image-based lighting, loaded at runtime relative to the
# executable (main.cpp ExecutableDir()) — same relocatable scheme as the fonts.
# One name, staged here and installed below; it must match
# RuntimePaths::kEnvironmentHdriFile, which is the C++ side of the same name.
set(LOBOLE_HDRI "brown_photostudio_02_2k.hdr")
file(COPY ${CMAKE_SOURCE_DIR}/assets/hdri/${LOBOLE_HDRI}
     DESTINATION ${CMAKE_BINARY_DIR}/assets/hdri)
# The vendored standard-parts tables (docs/parts/README.md). Staged beside the
# executable for a development build; installed under share/lobole below.
# The glob re-runs on every build (CONFIGURE_DEPENDS), so a table added or
# edited is staged without a hand reconfigure.
file(GLOB_RECURSE LOBOLE_PART_TABLES CONFIGURE_DEPENDS
     ${CMAKE_SOURCE_DIR}/assets/parts/*)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
             ${LOBOLE_PART_TABLES})
file(COPY ${CMAKE_SOURCE_DIR}/assets/parts
     DESTINATION ${CMAKE_BINARY_DIR}/assets)

if(NOT ENABLE_TEST_ENGINE)
  # No engine: drop its sources and the suite written against it.
  set(IMGUI_TEST_ENGINE_SOURCES "")
  list(REMOVE_ITEM app_sources
       src/app/GuiTests.cpp
       src/app/guitests/GuiTestsCommon.cpp
       src/app/guitests/GuiTestsShell.cpp
       src/app/guitests/GuiTestsModeling.cpp
       src/app/guitests/GuiTestsSketch.cpp
       src/app/guitests/GuiTestsViewport.cpp
       src/app/guitests/GuiTestsDemo.cpp
       src/app/guitests/GuiTestsAssembly.cpp
       src/app/guitests/GuiTestsFlexible.cpp
       src/app/guitests/GuiTestsRoutes.cpp
       src/app/guitests/GuiTestsDrawing.cpp
       src/app/guitests/GuiTestsCam.cpp
       src/app/guitests/GuiTestsSimulation.cpp
       src/app/guitests/GuiTestsProject.cpp
       src/app/guitests/GuiTestsTerminal.cpp)
endif()

# designer_app: everything the app is EXCEPT its entry points (ui/, render/,
# remote/ and the GUI suite). It exists so designer_tests can link the actions
# layer and exercise it headlessly — see tests/test_actions.cpp for the
# pattern and docs/architecture.md#the-ui-actions-layer for why this beats an
# abstract renderer interface.
#
# No renderer seam is needed, and none was added: the actions layer already
# null-checks every renderer pointer (a --headless instance runs the whole
# app that way until something asks for pixels), so a test constructs an AppState, leaves the pointers null, and the
# sync functions no-op exactly as they do headless.
set(app_lib_sources ${app_sources})
list(REMOVE_ITEM app_lib_sources
     src/app/main.cpp
     src/app/GpuOwners.cpp
      src/app/CrashHandler.cpp
     src/app/ParentWatch.cpp
     src/app/StopSignal.cpp)
add_library(designer_app STATIC
    ${app_lib_sources}
    ${NFD_SOURCES}
    ${IMGUI_TEST_ENGINE_SOURCES}
    ${IMGUI_DIR}/backends/imgui_impl_glfw.cpp
    ${IMGUI_DIR}/backends/imgui_impl_vulkan.cpp
    ${IMGUI_DIR}/imgui.cpp
    ${IMGUI_DIR}/imgui_draw.cpp
    ${IMGUI_DIR}/imgui_demo.cpp
    ${IMGUI_DIR}/imgui_tables.cpp
    ${IMGUI_DIR}/imgui_widgets.cpp)
target_include_directories(designer_app PUBLIC src)
target_link_libraries(designer_app PUBLIC designer_core ${LIBRARIES})

# The last rung of a startup failure's message box is a desktop notification
# over D-Bus (app/StartupReport.cpp), through the libdbus the file-dialog
# portal already links. Optional: without it the chain ends at the text file.
if(UNIX AND NOT APPLE)
    find_package(PkgConfig QUIET)
    if(PKG_CONFIG_FOUND)
        pkg_check_modules(LOBOLE_DBUS QUIET dbus-1)
    endif()
    if(LOBOLE_DBUS_FOUND)
        set_property(SOURCE src/app/StartupReport.cpp APPEND PROPERTY
                     COMPILE_DEFINITIONS HAVE_DBUS)
        # Without the compiler's own directories: Ubuntu 26.04's dbus-1
        # lists /usr/include, a source property is not filtered the way a
        # target's directories are, and `-isystem /usr/include` breaks
        # libstdc++'s #include_next <stdlib.h>.
        set(lobole_dbus_includes ${LOBOLE_DBUS_INCLUDE_DIRS})
        if(CMAKE_CXX_IMPLICIT_INCLUDE_DIRECTORIES)
            list(REMOVE_ITEM lobole_dbus_includes
                 ${CMAKE_CXX_IMPLICIT_INCLUDE_DIRECTORIES})
        endif()
        set_property(SOURCE src/app/StartupReport.cpp APPEND PROPERTY
                     INCLUDE_DIRECTORIES ${lobole_dbus_includes})
        target_link_libraries(designer_app PUBLIC ${LOBOLE_DBUS_LINK_LIBRARIES})
    endif()
endif()

# The vendored sources are compiled here too, and they must NOT get the PCH
# below: ImGui's own .cpp files `#define IMGUI_DEFINE_MATH_OPERATORS` before
# including imgui.h, and ui/AppState.h (the PCH's whole point) pulls imgui.h in
# ahead of them. imgui_draw.cpp then fails on its own header. They are also the
# files with the least to gain -- none of them includes anything of ours.
set_source_files_properties(
    ${NFD_SOURCES}
    ${IMGUI_TEST_ENGINE_SOURCES}
    ${IMGUI_DIR}/backends/imgui_impl_glfw.cpp
    ${IMGUI_DIR}/backends/imgui_impl_vulkan.cpp
    ${IMGUI_DIR}/imgui.cpp
    ${IMGUI_DIR}/imgui_draw.cpp
    ${IMGUI_DIR}/imgui_demo.cpp
    ${IMGUI_DIR}/imgui_tables.cpp
    ${IMGUI_DIR}/imgui_widgets.cpp
    PROPERTIES SKIP_PRECOMPILE_HEADERS ON)

# Precompiled header: the STABLE headers only -- cad/CADKernel.h (the
# OpenCASCADE tree, 146k preprocessed lines, over half of a UI translation
# unit) and third-party and standard headers. It used to be ui/AppState.h,
# whose closure is 775 project headers; GCC's .gch is not byte-reproducible,
# so any touch of any of them regenerated it and every app source then missed
# ccache -- a `touch core/Feature.h` rebuilt 240 sources in 177 s, now 12 s
# from the cache (docs/architecture.md#precompiled-headers). A split still
# needs a PCH to pay back its re-parsing; this one pays for most of it.
#
# PRIVATE, like designer_core's: it applies to this target's own sources, not
# to everything that links it.

if(ENABLE_PCH)
target_precompile_headers(designer_app PRIVATE
    "${CMAKE_SOURCE_DIR}/src/cad/CADKernel.h"
    <glm/glm.hpp>
    <nlohmann/json.hpp>
    <vector> <string> <memory> <optional> <map> <set> <algorithm> <cmath>
)
endif()
if(ENABLE_TEST_ENGINE)
  # PUBLIC, not PRIVATE: GuiTests*.cpp and the app both switch on it, and a
  # consumer linking this library must agree about ImGui's ABI.
  target_compile_definitions(designer_app PUBLIC
      HAVE_TEST_ENGINE
      IMGUI_ENABLE_TEST_ENGINE
      IMGUI_TEST_ENGINE_ENABLE_COROUTINE_STDTHREAD_IMPL=1
      # Screenshots and video from the engine, fed by main.cpp's
      # CaptureForTestEngine. The engine's own config template turns it on,
      # but nothing here includes that template, so it read as 0.
      IMGUI_TEST_ENGINE_ENABLE_CAPTURE=1)
  # Where the checked-in GUI-test fixtures live (tests/fixtures/...), on the
  # ONE file that reads it. Public, it was on every app and test source, and
  # a path is different in every tree: a worktree missed ccache on them all.
  set_source_files_properties(src/app/guitests/GuiTestsSketch.cpp PROPERTIES
      COMPILE_DEFINITIONS "LOBOLE_SOURCE_DIR=\"${CMAKE_SOURCE_DIR}\"")
endif()

add_executable(designer ${SANITIZER_DEFAULTS_SRC}
    src/app/main.cpp
    src/app/GpuOwners.cpp
    src/app/CrashHandler.cpp
    src/app/ParentWatch.cpp
    src/app/StopSignal.cpp)
if(HAVE_STDCXX_STACKTRACE)
    target_compile_definitions(designer PRIVATE HAVE_STDCXX_STACKTRACE)
endif()
if(IS_ABSOLUTE "${CMAKE_INSTALL_LIBDIR}")
    set(LOBOLE_INSTALL_RPATH "${CMAKE_INSTALL_LIBDIR}")
elseif(APPLE)
    set(LOBOLE_INSTALL_RPATH "@loader_path/../${CMAKE_INSTALL_LIBDIR}")
else()
    set(LOBOLE_INSTALL_RPATH "$ORIGIN/../${CMAKE_INSTALL_LIBDIR}")
endif()
set_target_properties(designer PROPERTIES OUTPUT_NAME lobole
                      INSTALL_RPATH "${LOBOLE_INSTALL_RPATH}")

# imgui.cpp must see IMGUI_ENABLE_TEST_ENGINE so it emits the test hooks.
# HAVE_TEST_ENGINE is ours: the app's own code switches on it (matching the
# HAVE_NETGEN / HAVE_FEM_GPU convention).
if(ENABLE_TEST_ENGINE)
  # The library already sets these PUBLIC; main.cpp needs them too.
else()
  message(STATUS "Dear ImGui Test Engine DISABLED: no --gui-tests, no remote "
                 "ui_action; everything else builds")
endif()

target_link_libraries(designer designer_app designer_core ${LIBRARIES})

if(APPLE)
    add_library(lobole_thread_stack SHARED src/common/ThreadStackDarwin.c)
    target_link_libraries(designer_core PUBLIC lobole_thread_stack)
    install(TARGETS lobole_thread_stack
            LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR})
endif()

# X11 for the non-blocking XMapWindow window-show path (see main.cpp); avoids
# GLFW's waitForVisibilityNotify deadlock under i3. Linux/X11 only.
if(UNIX AND NOT APPLE)
    find_package(X11)
    if(X11_FOUND)
        target_link_libraries(designer ${X11_LIBRARIES})
    endif()
endif()

# Winsock for the RemoteServer JSON-RPC socket (Windows).
if(WIN32)
    # The icon (assets/icons/org.lobole.Lobole.ico, made by
    # generators/logo/brand.py) and the UTF-8 manifest, compiled into
    # lobole.exe as resources.
    enable_language(RC)
    set(LOBOLE_WINDOWS_ICON "${CMAKE_SOURCE_DIR}/assets/icons/org.lobole.Lobole.ico")
    set(LOBOLE_WINDOWS_MANIFEST "${CMAKE_SOURCE_DIR}/packaging/windows/lobole.manifest")
    configure_file("${CMAKE_SOURCE_DIR}/packaging/windows/lobole.rc.in"
                   "${CMAKE_BINARY_DIR}/lobole.rc" @ONLY)
    target_sources(designer PRIVATE "${CMAKE_BINARY_DIR}/lobole.rc")
    target_link_libraries(designer ws2_32)
    # The crash handler's minidump (MiniDumpWriteDump).
    target_link_libraries(designer dbghelp)
endif()

# fem_gpu: headless Vulkan compute for the topology solver
# (docs/topopt/README.md#the-gpu-solver). Deliberately a separate library — designer_core
# must stay GPU-free. Compute shaders are compiled here (glslc is found early;
# the same cache variable satisfies the graphics-shader section below) and
# embedded as byte arrays so the library and its tests need no runtime shader
# path (renderer .spv files load relative to the app executable, which test
# binaries don't share).
# GPU-compute FEM is opt-out so slimmer builds (e.g. the Windows cross MVP) can
# drop the topology-solver compute stack. Default ON preserves current behavior.
option(LOBOLE_ENABLE_FEM_GPU "Build the Vulkan-compute FEM topology solver" ON)
find_program(GLSLC glslc HINTS $ENV{VULKAN_SDK}/bin)
if(GLSLC AND LOBOLE_ENABLE_FEM_GPU)
    set(FEMGPU_GEN_DIR "${CMAKE_BINARY_DIR}/femgpu_gen")
    file(MAKE_DIRECTORY ${FEMGPU_GEN_DIR})
    function(embed_compute_shader NAME)
        set(spv ${FEMGPU_GEN_DIR}/${NAME}.spv)
        set(hdr ${FEMGPU_GEN_DIR}/${NAME}_spv.h)
        add_custom_command(
            OUTPUT ${spv}
            COMMAND ${GLSLC} --target-env=vulkan1.2
                    ${CMAKE_SOURCE_DIR}/src/shaders/${NAME}.comp -o ${spv}
            DEPENDS ${CMAKE_SOURCE_DIR}/src/shaders/${NAME}.comp
            COMMENT "Compiling compute shader ${NAME}.comp")
        add_custom_command(
            OUTPUT ${hdr}
            COMMAND ${CMAKE_COMMAND} -DINPUT=${spv} -DOUTPUT=${hdr} -DNAME=${NAME}
                    -P ${CMAKE_SOURCE_DIR}/cmake/EmbedSpirv.cmake
            DEPENDS ${spv} ${CMAKE_SOURCE_DIR}/cmake/EmbedSpirv.cmake
            COMMENT "Embedding ${NAME}.spv")
    endfunction()
    embed_compute_shader(fem_spmv)
    embed_compute_shader(gpu_sanity)
    embed_compute_shader(cg_diag)
    embed_compute_shader(cg_dot)
    embed_compute_shader(cg_precond_dot)
    embed_compute_shader(cg_residual)
    embed_compute_shader(cg_copy)
    embed_compute_shader(cg_update_xr)
    embed_compute_shader(cg_update_p)
    embed_compute_shader(cheb_init)
    embed_compute_shader(cheb_iter)
    embed_compute_shader(vec_divd)
    embed_compute_shader(vec_scale)
    embed_compute_shader(mg_restrict)
    embed_compute_shader(mg_prolong)
    embed_compute_shader(vec_add)
    embed_compute_shader(fem_energy)
    add_library(fem_gpu STATIC
        src/femgpu/ComputeContext.cpp
        src/femgpu/TopoSpmv.cpp
        src/femgpu/TopoCgSolver.cpp
        ${FEMGPU_GEN_DIR}/fem_spmv_spv.h
        ${FEMGPU_GEN_DIR}/gpu_sanity_spv.h
        ${FEMGPU_GEN_DIR}/cg_diag_spv.h
        ${FEMGPU_GEN_DIR}/cg_dot_spv.h
        ${FEMGPU_GEN_DIR}/cg_precond_dot_spv.h
        ${FEMGPU_GEN_DIR}/cg_residual_spv.h
        ${FEMGPU_GEN_DIR}/cg_copy_spv.h
        ${FEMGPU_GEN_DIR}/cg_update_xr_spv.h
        ${FEMGPU_GEN_DIR}/cg_update_p_spv.h
        ${FEMGPU_GEN_DIR}/cheb_init_spv.h
        ${FEMGPU_GEN_DIR}/cheb_iter_spv.h
        ${FEMGPU_GEN_DIR}/vec_divd_spv.h
        ${FEMGPU_GEN_DIR}/vec_scale_spv.h
        ${FEMGPU_GEN_DIR}/mg_restrict_spv.h
        ${FEMGPU_GEN_DIR}/mg_prolong_spv.h
        ${FEMGPU_GEN_DIR}/vec_add_spv.h
        ${FEMGPU_GEN_DIR}/fem_energy_spv.h)
    # Generated headers are PUBLIC so femgpu_tests can use the sanity kernel.
    target_include_directories(fem_gpu PUBLIC src ${FEMGPU_GEN_DIR})
    target_link_libraries(fem_gpu PUBLIC Vulkan::Vulkan)
    if(Eigen3_FOUND)
        # The TopoLinearSolver adapter packs element matrices with the shared
        # fem element math (header-inline), so it needs Eigen but not the
        # designer_core library itself.
        target_sources(fem_gpu PRIVATE src/femgpu/TopoGpuSolver.cpp
                                       src/femgpu/TopoMultigrid.cpp)
        target_link_libraries(fem_gpu PUBLIC Eigen3::Eigen)
        target_compile_definitions(fem_gpu PRIVATE HAVE_FEM_SOLVER)
        # The app auto-selects the GPU solver for topology runs when a usable
        # hardware device exists (LOBOLE_TOPO_GPU=0 disables, =1 admits a
        # software device).
        # On designer_app, where the topology run is started
        # (src/ui/SimulationActions.cpp): on the `designer` executable alone
        # the define never reached that file, and every topology run since
        # the app was split into a library went to the CPU.
        target_link_libraries(designer_app PUBLIC fem_gpu)
        target_compile_definitions(designer_app PUBLIC HAVE_FEM_GPU)
        set(HAVE_FEM_GPU ON)
    endif()
endif()

# Tests. Opt-out so packaging builds (e.g. the Flatpak) don't configure the test
# tree — which would otherwise FetchContent Catch2 over the network, unavailable
# in an offline build sandbox. Default ON preserves the normal dev/CI behavior.
option(LOBOLE_BUILD_TESTS "Configure the test targets" ON)
if(LOBOLE_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()

# Benchmark oracle. Grades an exported STEP by reading it back with
# OpenCASCADE and NOTHING else — deliberately no designer_core, so it can
# contradict the app instead of agreeing with it (benchmarks/README.md).
if(OPENCASCADE_FOUND)
    add_executable(bench_oracle benchmarks/oracle/oracle.cpp)
    target_link_libraries(bench_oracle PRIVATE nlohmann_json::nlohmann_json
                                               ${OPENCASCADE_LIBS})
endif()

# Find glslc (Vulkan shader compiler)
find_program(GLSLC glslc HINTS $ENV{VULKAN_SDK}/bin)
if(NOT GLSLC)
    message(FATAL_ERROR "glslc not found! Make sure Vulkan SDK is installed and glslc is in PATH")
endif()
message(STATUS "Found glslc: ${GLSLC}")

# Create shader output directory
set(SHADER_OUTPUT_DIR "${CMAKE_BINARY_DIR}/libraries/shaders")
file(MAKE_DIRECTORY ${SHADER_OUTPUT_DIR})

# Function to compile a shader. Extra args (ARGN) are additional dependency
# files — e.g. a shared #include'd .glsl — so editing them retriggers the build.
set(LOBOLE_SHADER_DEFINES "")
if(APPLE)
    set(LOBOLE_SHADER_DEFINES -DLOBOLE_STABLE_DEPTH_TEXEL)
endif()
function(compile_shader TARGET SHADER_SOURCE SHADER_OUTPUT)
    add_custom_command(
        OUTPUT ${SHADER_OUTPUT}
        COMMAND ${GLSLC} ${LOBOLE_SHADER_DEFINES} ${SHADER_SOURCE} -o ${SHADER_OUTPUT}
        DEPENDS ${SHADER_SOURCE} ${ARGN}
        COMMENT "Compiling shader ${SHADER_SOURCE}"
    )
    add_custom_target(${TARGET} DEPENDS ${SHADER_OUTPUT})
endfunction()

# Function to compile a ray tracing shader (ARGN = extra include dependencies).
function(compile_rt_shader TARGET SHADER_SOURCE SHADER_OUTPUT)
    add_custom_command(
        OUTPUT ${SHADER_OUTPUT}
        COMMAND ${GLSLC} --target-env=vulkan1.2 ${SHADER_SOURCE} -o ${SHADER_OUTPUT}
        DEPENDS ${SHADER_SOURCE} ${ARGN}
        COMMENT "Compiling RT shader ${SHADER_SOURCE}"
    )
    add_custom_target(${TARGET} DEPENDS ${SHADER_OUTPUT})
endfunction()

# Shared shader include (procedural grain), a dependency of every shader that
# #includes it.
set(GRAIN_INCLUDE "${CMAKE_SOURCE_DIR}/src/shaders/grain.glsl")
# The reflectance model, mesh.frag's and closesthit.rchit's.
set(BRDF_INCLUDE "${CMAKE_SOURCE_DIR}/src/shaders/brdf.glsl")
# Brushing and clear coat, mesh.frag's and closesthit.rchit's.
set(FINISH_INCLUDE "${CMAKE_SOURCE_DIR}/src/shaders/finish.glsl")
# The path tracer's payload, uniform block and environment, in all its stages.
set(STILL_INCLUDE "${CMAKE_SOURCE_DIR}/src/shaders/still.glsl")
# The display transform (render/ToneCurve.h's GPU copy), mesh.frag's.
set(TONECURVE_INCLUDE "${CMAKE_SOURCE_DIR}/src/shaders/tonecurve.glsl")

# Compile vertex shader
set(VERTEX_SHADER_SOURCE "${CMAKE_SOURCE_DIR}/src/shaders/mesh.vert")
set(VERTEX_SHADER_OUTPUT "${SHADER_OUTPUT_DIR}/mesh_vert.spv")
compile_shader(mesh_vert_shader ${VERTEX_SHADER_SOURCE} ${VERTEX_SHADER_OUTPUT})

# Compile fragment shader
set(FRAGMENT_SHADER_SOURCE "${CMAKE_SOURCE_DIR}/src/shaders/mesh.frag")
set(FRAGMENT_SHADER_OUTPUT "${SHADER_OUTPUT_DIR}/mesh_frag.spv")
compile_shader(mesh_frag_shader ${FRAGMENT_SHADER_SOURCE} ${FRAGMENT_SHADER_OUTPUT} ${GRAIN_INCLUDE} ${BRDF_INCLUDE} ${FINISH_INCLUDE} ${TONECURVE_INCLUDE})

# Compile ray tracing shaders
set(RAYGEN_SHADER_SOURCE "${CMAKE_SOURCE_DIR}/src/shaders/raygen.rgen")
set(RAYGEN_SHADER_OUTPUT "${SHADER_OUTPUT_DIR}/raygen.spv")
compile_rt_shader(raygen_shader ${RAYGEN_SHADER_SOURCE} ${RAYGEN_SHADER_OUTPUT} ${STILL_INCLUDE})

set(MISS_SHADER_SOURCE "${CMAKE_SOURCE_DIR}/src/shaders/miss.rmiss")
set(MISS_SHADER_OUTPUT "${SHADER_OUTPUT_DIR}/miss.spv")
compile_rt_shader(miss_shader ${MISS_SHADER_SOURCE} ${MISS_SHADER_OUTPUT} ${STILL_INCLUDE})

set(CLOSESTHIT_SHADER_SOURCE "${CMAKE_SOURCE_DIR}/src/shaders/closesthit.rchit")
set(CLOSESTHIT_SHADER_OUTPUT "${SHADER_OUTPUT_DIR}/closesthit.spv")
compile_rt_shader(closesthit_shader ${CLOSESTHIT_SHADER_SOURCE} ${CLOSESTHIT_SHADER_OUTPUT} ${GRAIN_INCLUDE} ${BRDF_INCLUDE} ${FINISH_INCLUDE} ${STILL_INCLUDE})
# The same shader for a still that follows light between surfaces: a hit group
# of its own, so a still that does not pays nothing for the code.
set(CLOSESTHIT_PATHS_OUTPUT "${SHADER_OUTPUT_DIR}/closesthit_paths.spv")
add_custom_command(
    OUTPUT ${CLOSESTHIT_PATHS_OUTPUT}
    COMMAND ${GLSLC} --target-env=vulkan1.2 -DSTILL_PATHS ${CLOSESTHIT_SHADER_SOURCE} -o ${CLOSESTHIT_PATHS_OUTPUT}
    DEPENDS ${CLOSESTHIT_SHADER_SOURCE} ${GRAIN_INCLUDE} ${BRDF_INCLUDE} ${FINISH_INCLUDE} ${STILL_INCLUDE}
    COMMENT "Compiling RT shader ${CLOSESTHIT_SHADER_SOURCE} (paths)"
)
add_custom_target(closesthit_paths_shader DEPENDS ${CLOSESTHIT_PATHS_OUTPUT})

set(SHADOW_MISS_SHADER_SOURCE "${CMAKE_SOURCE_DIR}/src/shaders/shadow.rmiss")
set(SHADOW_MISS_SHADER_OUTPUT "${SHADER_OUTPUT_DIR}/shadow.spv")
compile_rt_shader(shadow_miss_shader ${SHADOW_MISS_SHADER_SOURCE} ${SHADOW_MISS_SHADER_OUTPUT} ${STILL_INCLUDE})

# Section any-hit: the clip planes, applied where a ray tracer can act on them.
set(SECTION_AHIT_SHADER_SOURCE "${CMAKE_SOURCE_DIR}/src/shaders/section.rahit")
set(SECTION_AHIT_SHADER_OUTPUT "${SHADER_OUTPUT_DIR}/section.spv")
compile_rt_shader(section_ahit_shader ${SECTION_AHIT_SHADER_SOURCE} ${SECTION_AHIT_SHADER_OUTPUT} ${STILL_INCLUDE})

# Compile outline shaders
set(OUTLINE_VERT_SHADER_SOURCE "${CMAKE_SOURCE_DIR}/src/shaders/outline.vert")
set(OUTLINE_VERT_SHADER_OUTPUT "${SHADER_OUTPUT_DIR}/outline_vert.spv")
compile_shader(outline_vert_shader ${OUTLINE_VERT_SHADER_SOURCE} ${OUTLINE_VERT_SHADER_OUTPUT})

set(OUTLINE_FRAG_SHADER_SOURCE "${CMAKE_SOURCE_DIR}/src/shaders/outline.frag")
set(OUTLINE_FRAG_SHADER_OUTPUT "${SHADER_OUTPUT_DIR}/outline_frag.spv")
compile_shader(outline_frag_shader ${OUTLINE_FRAG_SHADER_SOURCE} ${OUTLINE_FRAG_SHADER_OUTPUT})

set(WIREFRAME_VERT_SHADER_SOURCE "${CMAKE_SOURCE_DIR}/src/shaders/wireframe.vert")
set(WIREFRAME_VERT_SHADER_OUTPUT "${SHADER_OUTPUT_DIR}/wireframe_vert.spv")
compile_shader(wireframe_vert_shader ${WIREFRAME_VERT_SHADER_SOURCE} ${WIREFRAME_VERT_SHADER_OUTPUT})

set(WIREFRAME_FRAG_SHADER_SOURCE "${CMAKE_SOURCE_DIR}/src/shaders/wireframe.frag")
set(WIREFRAME_FRAG_SHADER_OUTPUT "${SHADER_OUTPUT_DIR}/wireframe_frag.spv")
compile_shader(wireframe_frag_shader ${WIREFRAME_FRAG_SHADER_SOURCE} ${WIREFRAME_FRAG_SHADER_OUTPUT})

# Sketch line/quad shaders
set(SKETCH_VERT_SHADER_SOURCE "${CMAKE_SOURCE_DIR}/src/shaders/sketch.vert")
set(SKETCH_VERT_SHADER_OUTPUT "${SHADER_OUTPUT_DIR}/sketch_vert.spv")
compile_shader(sketch_vert_shader ${SKETCH_VERT_SHADER_SOURCE} ${SKETCH_VERT_SHADER_OUTPUT})

set(SKETCH_FRAG_SHADER_SOURCE "${CMAKE_SOURCE_DIR}/src/shaders/sketch.frag")
set(SKETCH_FRAG_SHADER_OUTPUT "${SHADER_OUTPUT_DIR}/sketch_frag.spv")
compile_shader(sketch_frag_shader ${SKETCH_FRAG_SHADER_SOURCE} ${SKETCH_FRAG_SHADER_OUTPUT})

# Reference-image underlay (textured quad on the sketch plane)
set(UNDERLAY_VERT_SHADER_SOURCE "${CMAKE_SOURCE_DIR}/src/shaders/underlay.vert")
set(UNDERLAY_VERT_SHADER_OUTPUT "${SHADER_OUTPUT_DIR}/underlay_vert.spv")
compile_shader(underlay_vert_shader ${UNDERLAY_VERT_SHADER_SOURCE} ${UNDERLAY_VERT_SHADER_OUTPUT})

set(UNDERLAY_FRAG_SHADER_SOURCE "${CMAKE_SOURCE_DIR}/src/shaders/underlay.frag")
set(UNDERLAY_FRAG_SHADER_OUTPUT "${SHADER_OUTPUT_DIR}/underlay_frag.spv")
compile_shader(underlay_frag_shader ${UNDERLAY_FRAG_SHADER_SOURCE} ${UNDERLAY_FRAG_SHADER_OUTPUT})

set(SKETCH_PRIM_VERT_SHADER_SOURCE "${CMAKE_SOURCE_DIR}/src/shaders/sketch_prim.vert")
set(SKETCH_PRIM_VERT_SHADER_OUTPUT "${SHADER_OUTPUT_DIR}/sketch_prim_vert.spv")
compile_shader(sketch_prim_vert_shader ${SKETCH_PRIM_VERT_SHADER_SOURCE} ${SKETCH_PRIM_VERT_SHADER_OUTPUT})

set(SKETCH_PRIM_FRAG_SHADER_SOURCE "${CMAKE_SOURCE_DIR}/src/shaders/sketch_prim.frag")
set(SKETCH_PRIM_FRAG_SHADER_OUTPUT "${SHADER_OUTPUT_DIR}/sketch_prim_frag.spv")
compile_shader(sketch_prim_frag_shader ${SKETCH_PRIM_FRAG_SHADER_SOURCE} ${SKETCH_PRIM_FRAG_SHADER_OUTPUT})

# Key-light shadow map shaders (depth-only pass; S1). Outputs are
# shadow_vert/shadow_frag — distinct from shadow.spv (the RT miss shader).
set(SHADOWMAP_VERT_SHADER_SOURCE "${CMAKE_SOURCE_DIR}/src/shaders/shadow.vert")
set(SHADOWMAP_VERT_SHADER_OUTPUT "${SHADER_OUTPUT_DIR}/shadow_vert.spv")
compile_shader(shadowmap_vert_shader ${SHADOWMAP_VERT_SHADER_SOURCE} ${SHADOWMAP_VERT_SHADER_OUTPUT})

set(SHADOWMAP_FRAG_SHADER_SOURCE "${CMAKE_SOURCE_DIR}/src/shaders/shadow.frag")
set(SHADOWMAP_FRAG_SHADER_OUTPUT "${SHADER_OUTPUT_DIR}/shadow_frag.spv")
compile_shader(shadowmap_frag_shader ${SHADOWMAP_FRAG_SHADER_SOURCE} ${SHADOWMAP_FRAG_SHADER_OUTPUT})

# SSAO shaders (S2): depth+normal prepass, hemisphere AO, bilateral blur,
# plus the shared fullscreen-triangle vertex stage.
set(SSAO_PREPASS_VERT_SHADER_SOURCE "${CMAKE_SOURCE_DIR}/src/shaders/ssao_prepass.vert")
set(SSAO_PREPASS_VERT_SHADER_OUTPUT "${SHADER_OUTPUT_DIR}/ssao_prepass_vert.spv")
compile_shader(ssao_prepass_vert_shader ${SSAO_PREPASS_VERT_SHADER_SOURCE} ${SSAO_PREPASS_VERT_SHADER_OUTPUT})

set(SSAO_PREPASS_FRAG_SHADER_SOURCE "${CMAKE_SOURCE_DIR}/src/shaders/ssao_prepass.frag")
set(SSAO_PREPASS_FRAG_SHADER_OUTPUT "${SHADER_OUTPUT_DIR}/ssao_prepass_frag.spv")
compile_shader(ssao_prepass_frag_shader ${SSAO_PREPASS_FRAG_SHADER_SOURCE} ${SSAO_PREPASS_FRAG_SHADER_OUTPUT})

set(FULLSCREEN_VERT_SHADER_SOURCE "${CMAKE_SOURCE_DIR}/src/shaders/fullscreen.vert")
set(FULLSCREEN_VERT_SHADER_OUTPUT "${SHADER_OUTPUT_DIR}/fullscreen_vert.spv")
compile_shader(fullscreen_vert_shader ${FULLSCREEN_VERT_SHADER_SOURCE} ${FULLSCREEN_VERT_SHADER_OUTPUT})

set(SSAO_FRAG_SHADER_SOURCE "${CMAKE_SOURCE_DIR}/src/shaders/ssao.frag")
set(SSAO_FRAG_SHADER_OUTPUT "${SHADER_OUTPUT_DIR}/ssao_frag.spv")
set(DEPTH_TEXEL_INCLUDE "${CMAKE_SOURCE_DIR}/src/shaders/depth_texel.glsl")
compile_shader(ssao_frag_shader ${SSAO_FRAG_SHADER_SOURCE} ${SSAO_FRAG_SHADER_OUTPUT} ${DEPTH_TEXEL_INCLUDE})

set(SSAO_BLUR_FRAG_SHADER_SOURCE "${CMAKE_SOURCE_DIR}/src/shaders/ssao_blur.frag")
set(SSAO_BLUR_FRAG_SHADER_OUTPUT "${SHADER_OUTPUT_DIR}/ssao_blur_frag.spv")
compile_shader(ssao_blur_frag_shader ${SSAO_BLUR_FRAG_SHADER_SOURCE} ${SSAO_BLUR_FRAG_SHADER_OUTPUT} ${DEPTH_TEXEL_INCLUDE})

set(SSAO_UPSAMPLE_FRAG_SHADER_SOURCE "${CMAKE_SOURCE_DIR}/src/shaders/ssao_upsample.frag")
set(SSAO_UPSAMPLE_FRAG_SHADER_OUTPUT "${SHADER_OUTPUT_DIR}/ssao_upsample_frag.spv")
compile_shader(ssao_upsample_frag_shader ${SSAO_UPSAMPLE_FRAG_SHADER_SOURCE} ${SSAO_UPSAMPLE_FRAG_SHADER_OUTPUT} ${DEPTH_TEXEL_INCLUDE})

# FEM result field shaders (deform warp + Turbo colormap)
set(FIELD_VERT_SHADER_SOURCE "${CMAKE_SOURCE_DIR}/src/shaders/field.vert")
set(FIELD_VERT_SHADER_OUTPUT "${SHADER_OUTPUT_DIR}/field_vert.spv")
compile_shader(field_vert_shader ${FIELD_VERT_SHADER_SOURCE} ${FIELD_VERT_SHADER_OUTPUT})

set(FIELD_FRAG_SHADER_SOURCE "${CMAKE_SOURCE_DIR}/src/shaders/field.frag")
set(FIELD_FRAG_SHADER_OUTPUT "${SHADER_OUTPUT_DIR}/field_frag.spv")
compile_shader(field_frag_shader ${FIELD_FRAG_SHADER_SOURCE} ${FIELD_FRAG_SHADER_OUTPUT})

# CAM cutting-simulation stock shaders (flat-lit dynamic block)
set(STOCK_VERT_SHADER_SOURCE "${CMAKE_SOURCE_DIR}/src/shaders/stock.vert")
set(STOCK_VERT_SHADER_OUTPUT "${SHADER_OUTPUT_DIR}/stock_vert.spv")
compile_shader(stock_vert_shader ${STOCK_VERT_SHADER_SOURCE} ${STOCK_VERT_SHADER_OUTPUT})

set(STOCK_FRAG_SHADER_SOURCE "${CMAKE_SOURCE_DIR}/src/shaders/stock.frag")
set(STOCK_FRAG_SHADER_OUTPUT "${SHADER_OUTPUT_DIR}/stock_frag.spv")
compile_shader(stock_frag_shader ${STOCK_FRAG_SHADER_SOURCE} ${STOCK_FRAG_SHADER_OUTPUT})

# Create a target for all shaders
add_custom_target(shaders ALL DEPENDS mesh_vert_shader mesh_frag_shader raygen_shader miss_shader closesthit_shader closesthit_paths_shader shadow_miss_shader section_ahit_shader shadowmap_vert_shader shadowmap_frag_shader ssao_prepass_vert_shader ssao_prepass_frag_shader fullscreen_vert_shader ssao_frag_shader ssao_blur_frag_shader ssao_upsample_frag_shader outline_vert_shader outline_frag_shader wireframe_vert_shader wireframe_frag_shader sketch_vert_shader sketch_frag_shader sketch_prim_vert_shader sketch_prim_frag_shader underlay_vert_shader underlay_frag_shader field_vert_shader field_frag_shader stock_vert_shader stock_frag_shader)

# Make sure shaders are built before the main executable
add_dependencies(designer shaders)

# Canonical installation contract used by Nix, AppImage, and Flatpak.
install(TARGETS designer RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
if(TARGET planegcs)
    # LIBRARY covers the ELF .so (Linux); RUNTIME covers the Windows DLL, which
    # must sit next to the executable.
    install(TARGETS planegcs
            LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
            RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
endif()
if(TARGET designer_adaptive)
    # Adaptive clearing is a HARD dependency of designer_core, not a plugin:
    # leave it out of the install and the installed binary does not start at
    # all (`libdesigner_adaptive.so.1: cannot open shared object file`).
    # It had no install rule from the day it was added -- invisible because
    # every test runs from the build tree, where it sits beside the binary.
    # Same LIBRARY/RUNTIME split as planegcs, and for the same reason: the
    # LGPL boundary is only replaceable if the library is actually shipped.
    install(TARGETS designer_adaptive
            LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
            RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
endif()
install(DIRECTORY "${SHADER_OUTPUT_DIR}/"
        DESTINATION "${CMAKE_INSTALL_DATADIR}/lobole/shaders")
install(FILES
        "${CMAKE_SOURCE_DIR}/deps/imgui/misc/fonts/Roboto-Medium.ttf"
        "${CMAKE_SOURCE_DIR}/deps/fonts/fa-solid-900.ttf"
        "${CMAKE_SOURCE_DIR}/deps/fonts/designer-icons.ttf"
        "${CMAKE_SOURCE_DIR}/deps/fonts/JetBrainsMono-Regular.ttf"
        "${CMAKE_SOURCE_DIR}/deps/fonts/LiberationSans-Regular.ttf"
        DESTINATION "${CMAKE_INSTALL_DATADIR}/lobole/fonts")
install(FILES "${CMAKE_SOURCE_DIR}/assets/hdri/${LOBOLE_HDRI}"
        DESTINATION "${CMAKE_INSTALL_DATADIR}/lobole/hdri")
install(DIRECTORY "${CMAKE_SOURCE_DIR}/assets/parts"
        DESTINATION "${CMAKE_INSTALL_DATADIR}/lobole")
install(DIRECTORY "${CMAKE_SOURCE_DIR}/python/lobole"
        DESTINATION "${CMAKE_INSTALL_DATADIR}/lobole/python"
        PATTERN "__pycache__" EXCLUDE)
install(FILES "${CMAKE_SOURCE_DIR}/packaging/org.lobole.Lobole.desktop"
        DESTINATION "${CMAKE_INSTALL_DATADIR}/applications")
# AppStream metainfo. Installing it triggers `appstreamcli compose` during a
# Flatpak build; that step needs working gdk-pixbuf image loaders to read the
# app icon, which a bare local toolchain (e.g. nix-shell) may lack, aborting the
# build. Flathub's builders have them, so keep this ON by default and only pass
# OFF for a local Flatpak smoke build. Off just omits catalog metadata — the
# desktop entry and icons below still install.
option(LOBOLE_INSTALL_METAINFO "Install AppStream metainfo" ON)
if(LOBOLE_INSTALL_METAINFO)
    install(FILES "${CMAKE_SOURCE_DIR}/packaging/org.lobole.Lobole.metainfo.xml"
            DESTINATION "${CMAKE_INSTALL_DATADIR}/metainfo")
endif()
install(FILES "${CMAKE_SOURCE_DIR}/assets/icons/org.lobole.Lobole.svg"
        DESTINATION "${CMAKE_INSTALL_DATADIR}/icons/hicolor/scalable/apps")
# A 256x256 raster alongside the scalable icon, as a fallback for desktops (and
# icon-cache tools) that don't render SVG.
install(FILES "${CMAKE_SOURCE_DIR}/assets/icons/org.lobole.Lobole.png"
        DESTINATION "${CMAKE_INSTALL_DATADIR}/icons/hicolor/256x256/apps")
install(FILES
        "${CMAKE_SOURCE_DIR}/LICENSE"
        "${CMAKE_SOURCE_DIR}/ADDITIONAL_PERMISSION.md"
        "${CMAKE_SOURCE_DIR}/THIRD_PARTY.md"
        DESTINATION "${CMAKE_INSTALL_DATADIR}/doc/lobole")
install(DIRECTORY "${CMAKE_SOURCE_DIR}/LICENSES/"
        DESTINATION "${CMAKE_INSTALL_DATADIR}/doc/lobole/LICENSES")

# The Ubuntu 26.04 package (docs/packaging/README.md#the-debian-package): the
# install layout above under /usr, built by `cpack` in a stock 26.04
# container. Configure with -DCMAKE_INSTALL_PREFIX=/usr.
option(LOBOLE_PACKAGE_DEB "Configure CPack to build a .deb" OFF)
if(LOBOLE_PACKAGE_DEB)
    set(CPACK_GENERATOR DEB)
    set(CPACK_PACKAGE_NAME lobole)
    set(CPACK_PACKAGE_VERSION "${PROJECT_VERSION}")
    set(CPACK_PACKAGE_VENDOR "Elias Högbom Aronsson")
    set(CPACK_PACKAGE_DESCRIPTION_SUMMARY
        "Parametric B-Rep CAD for parts, assemblies, drawings, and simulation")
    string(CONCAT CPACK_PACKAGE_DESCRIPTION
        "Loböle is a parametric CAD program: constrained sketches, solid,\n"
        "sheet-metal and tube features, assemblies with mates and motion,\n"
        "drawings, FEM studies and CAM toolpaths, on OpenCASCADE. A JSON-RPC\n"
        "interface, a Python SDK and an MCP server drive the same command\n"
        "layer the GUI uses.")
    set(CPACK_DEBIAN_PACKAGE_MAINTAINER
        "Elias Högbom Aronsson <elias.aronson@gmail.com>")
    set(CPACK_DEBIAN_PACKAGE_SECTION graphics)
    set(CPACK_DEBIAN_PACKAGE_HOMEPAGE "https://github.com/eliasaronson/lobole")
    set(CPACK_DEBIAN_PACKAGE_RELEASE 1)
    set(CPACK_DEBIAN_FILE_NAME DEB-DEFAULT)
    # Depends comes from what the binary links (dpkg-shlibdeps), so it cannot
    # drift from the link line. What is run rather than linked is by hand:
    # a Vulkan driver and git (project history) recommended; ffmpeg (motion
    # video), python3 (the bundled client and MCP server) and calculix-ccx
    # (a static study solved on CalculiX) suggested.
    set(CPACK_DEBIAN_PACKAGE_SHLIBDEPS ON)
    # Our own planegcs and designer_adaptive, found through RUNPATH.
    set(CPACK_DEBIAN_PACKAGE_SHLIBDEPS_PRIVATE_DIRS
        "${CMAKE_BINARY_DIR}")
    set(CPACK_DEBIAN_PACKAGE_RECOMMENDS "mesa-vulkan-drivers, git")
    set(CPACK_DEBIAN_PACKAGE_SUGGESTS "ffmpeg, python3, calculix-ccx")
    include(CPack)
endif()


# ---------------------------------------------------------------------------
# What this build actually contains. Printed at the end of configure because
# "which optional pieces am I compiling in, and what do they drag along?" is
# otherwise answered by reading this file — and a dependency you cannot see
# is a dependency you cannot decide about.
message(STATUS "")
message(STATUS "Designer ${PROJECT_VERSION} — optional features")
macro(_feature_line label state note)
    if(${state})
        message(STATUS "  [x] ${label}  ${note}")
    else()
        message(STATUS "  [ ] ${label}  ${note}")
    endif()
endmacro()
_feature_line("CAM (milling, G-code)      " HAVE_CAM "deps/clipper2 (vendored, Boost)  -DENABLE_CAM=OFF")
_feature_line("CAM adaptive clearing      " HAVE_CAM_ADAPTIVE "deps/libarea (vendored, LGPL .so) -DENABLE_CAM_ADAPTIVE=OFF")
_feature_line("Terminal panel             " HAVE_TERMINAL "libvterm (system)  -DENABLE_TERMINAL=OFF")
_feature_line("FEM solver                 " HAVE_FEM_SOLVER "Eigen (system)")
_feature_line("FEM meshing                " HAVE_NETGEN "Netgen (system)")
_feature_line("FEM modal analysis         " HAVE_SPECTRA "Spectra (system)")
_feature_line("FEM GPU acceleration       " HAVE_FEM_GPU "Vulkan compute")
_feature_line("Sketch constraint solver   " HAVE_PLANEGCS "deps/planegcs (vendored)")
_feature_line("Native file dialogs        " HAVE_NATIVEFILEDIALOG "deps/nativefiledialog-extended (vendored)")
_feature_line("GUI test engine            " ENABLE_TEST_ENGINE "deps/imgui_test_engine (vendored)  -DENABLE_TEST_ENGINE=OFF")
_feature_line("Crash backtraces           " HAVE_STDCXX_STACKTRACE "libstdc++ <stacktrace>")
message(STATUS "")
