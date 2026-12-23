# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

find_package(Catch2 3 QUIET)

if(NOT Catch2_FOUND)
    message(STATUS "Catch2 not found on system - fetching v3.5.4")
    include(FetchContent)
    FetchContent_Declare(
        Catch2
        GIT_REPOSITORY https://github.com/catchorg/Catch2.git
        GIT_TAG v3.5.4
    )
    FetchContent_MakeAvailable(Catch2)
    list(APPEND CMAKE_MODULE_PATH ${catch2_SOURCE_DIR}/extras)
endif()

add_executable(designer_tests
    TestPaths.cpp
    # Freed memory filled with a set byte when LOBOLE_MALLOC_PERTURB=1
    # (docs/ui/testing.md#freed-memory-is-overwritten).
    MallocPerturb.cpp
    # A run refused on memory skips its case, within the ceiling the case
    # states (docs/ui/testing.md#a-run-refused-on-memory).
    MemoryRefusal.cpp
    # Each case starts with the route run store empty, as under ctest.
    CaseStart.cpp
    test_actions.cpp
    test_ask_reference.cpp
    test_conventions.cpp
    test_scripted_focus.cpp
    test_frame_pacer.cpp
    test_frame_reuse.cpp
    test_present_gate.cpp
    # The sanitizer runtime options, in the binary rather than in the caller's
    # environment (empty unless ENABLE_SANITIZERS=ON). See the top-level
    # CMakeLists for why this is per-executable.
    ${SANITIZER_DEFAULTS_SRC}
    test_assembly_flatten.cpp
    test_attachment.cpp
    test_route.cpp
    test_route_path.cpp
    test_route_live.cpp
    test_route_carry.cpp
    test_display_pose_routes.cpp
    test_display_pose_springs.cpp
    test_route_live_bench.cpp
    test_warm_memos.cpp
    test_route_field.cpp
    test_route_problem.cpp
    test_route_propose.cpp
    test_route_measure.cpp
    test_opening.cpp
    test_route_motion.cpp
    test_route_pair.cpp
    test_spring.cpp
    test_spring_equilibrium.cpp
    test_route_saved.cpp
    test_route_spans.cpp
    test_route_sites.cpp
    test_route_clip.cpp
    test_route_deferral.cpp
    test_harness_drawing.cpp
    test_step_export.cpp
    test_step_read.cpp
    test_sim_export.cpp
    test_face_appearance.cpp
    test_cam_workholding.cpp
    test_cadkernel.cpp
    test_integrate.cpp
    test_sketch_import.cpp
    test_sketch.cpp
    test_document.cpp
    test_document_copy.cpp
    test_motion_copies.cpp
    test_tessellation_job.cpp
    test_determinism.cpp
    test_regen_cache.cpp
    test_parts.cpp
    test_bolt_joint.cpp
    test_bolt_loads.cpp
    test_answer_readback.cpp
    test_bearings.cpp
    test_part_sources.cpp
    test_spherical.cpp
    test_retaining_rings.cpp
    test_hose_clamps.cpp
    test_snap_hook.cpp
    test_hole_pattern.cpp
    test_pattern_copy.cpp
    test_pattern_mate.cpp
    test_pattern_fastener.cpp
    test_fits.cpp
    test_tolerances.cpp
    test_press_fits.cpp
    test_print_allowance.cpp
    test_print_check.cpp
    test_measure_seal.cpp
    test_measure_radius.cpp
    test_measure_containment.cpp
    test_hull.cpp
    test_assembly_queries.cpp
    test_sight.cpp
    test_motion_value.cpp
    test_motion_sweep.cpp
    test_mesh_contact.cpp
    test_mate_reactions.cpp
    test_measure_extents.cpp
    test_section_open.cpp
    test_measure_insertion.cpp
    test_print_job.cpp
    test_three_mf.cpp
    test_png_encode.cpp
    test_serialization.cpp
    test_baked_geometry.cpp
    test_open_project.cpp
    test_cam_rough_rest.cpp
    test_instance_registry.cpp
    test_crash_reports.cpp
    test_thread_stack.cpp
    test_rpc_contract.cpp
    test_rpc_results.cpp
    test_refusal_log.cpp
    test_rpc_errors.cpp
    test_method_find.cpp
    test_screen_space_mapping.cpp
    test_recent_projects.cpp
    test_gitvault.cpp
    test_project_trust.cpp
    test_project_extension.cpp
    test_project_save_exact.cpp
    test_import_parts.cpp
    test_import_assembly.cpp
    test_project_release.cpp
    test_projectmerge.cpp
    test_projectstamp.cpp
    test_disk_poller.cpp
    test_settings.cpp
    test_startup_report.cpp
    test_keymap.cpp
    test_mousenav.cpp
    test_golden.cpp
    test_reader_fuzz.cpp
    test_reader_cases.cpp
    mutate/Mutate.cpp
    mutate/ReaderFuzz.cpp
    test_units.cpp
    test_window_geometry.cpp
    test_assembly.cpp
    test_sequence_timeline.cpp
    test_assembly_solve.cpp
    test_assembly_mirror.cpp
    test_assembly_loops.cpp
    test_solver_clusters.cpp
    test_mate_limits.cpp
    test_mate_range.cpp
    test_motion_seats.cpp
    test_assembly_exprs.cpp
    test_job_exprs.cpp
    test_drawing_exprs.cpp
    test_part_exprs.cpp
    test_assembly_relations.cpp
    test_two_input_relations.cpp
    test_derived.cpp
    test_links.cpp
    test_templates.cpp
    test_measure.cpp
    test_receipt.cpp
    test_materials.cpp
    test_body_material.cpp
    test_element_query.cpp
    test_mass_override.cpp
    test_mass_budget.cpp
    test_assembly_cut.cpp
    test_assembly_cut_push.cpp
    test_tone_curve.cpp
    test_linear_mean.cpp
    test_shell.cpp
    test_loft.cpp
    test_rib.cpp
    test_thread.cpp
    test_worm.cpp
    test_cam_profile.cpp
    test_contact_relation.cpp
    test_follower_check.cpp
    test_sheetmetal.cpp
    test_flange.cpp
    test_fold.cpp
    test_unfold.cpp
    test_refold.cpp
    test_hem_jog.cpp
    test_corners.cpp
    test_normal_cut.cpp
    test_flat_drawing.cpp
    test_sheetmetal_check.cpp
    test_tube.cpp
    test_cope.cpp
    test_frame.cpp
    test_sweep.cpp
    test_curve3d.cpp
    test_pipe.cpp
    test_boolean_volume.cpp
    test_catalog.cpp
    test_project_undo.cpp
    test_undo_memory.cpp
    test_hole.cpp
    test_draft.cpp
    test_direct_edit.cpp
    test_heavy_build.cpp
    test_occ_signals.cpp
    test_kernel_threads.cpp
    test_curve_sample.cpp
    test_bounded_read.cpp
    test_occ_patches.cpp
    test_builder_gap.cpp
    test_refused_on.cpp
    test_autosaver.cpp
    test_save_stamp.cpp
    test_frame_timer.cpp
    test_terminal.cpp
    test_cam.cpp
    test_cam_verify.cpp
    test_cam_setup.cpp
    test_cam_machine.cpp
    test_cam_tools.cpp
    test_cam_sim.cpp
    test_cam_surface.cpp
    test_cam_mesh_body.cpp
    test_cam_capability.cpp
    test_cam_travel.cpp
    test_cam_rotary.cpp
    test_cam_surface_store.cpp
    test_cam_spiral.cpp
    test_cam_helical.cpp
    test_cam_engrave.cpp
    test_cam_thread.cpp
    test_cam_honest.cpp
    test_cam_comp.cpp
    test_cam_setup_sheet.cpp
    test_command_modify.cpp
    test_reorder.cpp
    test_remove_features.cpp
    test_expression.cpp
    test_lookup_table.cpp
    test_literals.cpp
    test_requirements.cpp
    test_design_sweep.cpp
    test_optimize.cpp
    test_variables.cpp
    test_scope_sync_configs.cpp
    test_datum.cpp
    test_datum_points.cpp
    test_primitives.cpp
    test_frame.cpp
    test_meshcollide.cpp
    test_flexible_subassembly.cpp
    test_motion_clearance.cpp
    test_motion.cpp
    test_revolve.cpp
    test_element_origin.cpp
    test_boolean.cpp
    test_split.cpp
    test_refine.cpp
    test_external.cpp
    test_silhouette.cpp
    test_mesh_import.cpp
    mesh_fixtures.cpp
    mesh_organic.cpp
    scan_files.cpp
    test_mesh_scan_import.cpp
    test_sketch_section.cpp
    test_section_pieces.cpp
    test_section_build.cpp
    test_section_trace.cpp
    test_sketch_candidates.cpp
    test_read_round.cpp
    test_mesh_organic.cpp
    test_mesh_body.cpp
    test_mesh_body_import.cpp
    test_mesh_cradle.cpp
    test_import_align.cpp
    test_import_store.cpp
    test_mesh_register.cpp
    test_mesh_deviation.cpp
    test_mesh_costs.cpp
    test_mesh_writers.cpp
    test_mesh_fit.cpp
    test_mesh_fit_scan.cpp
    test_datum_from_fit.cpp
    test_mesh_segment.cpp
    test_mesh_files.cpp
    test_mesh_rebuild.cpp
    test_mesh_import_recognize.cpp
    test_mate_import_print.cpp
    test_spline.cpp
    test_spline_knots.cpp
    test_spline_smooth.cpp
    test_ellipse_arc.cpp
    test_sketch_curves.cpp
    test_sketch_split_curves.cpp
    test_sketch_g2.cpp
    test_sketch_edits.cpp
    test_sketch_text.cpp
    test_reference_image.cpp
    test_pattern.cpp
    test_toponaming.cpp
    test_fillet.cpp
    test_blend_fit.cpp
    test_size_fit.cpp
    test_blend_threads.cpp
    test_blend_check.cpp
    blend_exists.cpp
    test_blend_exists.cpp
    test_blend_fit_sweep.cpp
    test_blend_fit_rim.cpp
    test_faceselector.cpp
    test_sketch_feature.cpp
    test_extrude.cpp
    test_twist_extrude.cpp
    test_printed_features.cpp
    test_sketch_precision.cpp
    test_model_precision.cpp
    test_sketch_solver.cpp
    test_sketch_inference.cpp
    test_sketch_selection.cpp
    test_camera.cpp
    test_world_up.cpp
    test_light_rig.cpp
    test_outline_edges.cpp
    test_id_slots.cpp
    test_still_outlines.cpp
    test_watchdog.cpp
    test_gpu_diagnostics.cpp
    test_ibl.cpp
    test_fem.cpp
    test_fem_loads.cpp
    test_fem_pin.cpp
    test_fem_beam.cpp
    test_beam_sizing.cpp
    test_beam_copies.cpp
    test_fem_shell.cpp
    test_fem_free_modal.cpp
    test_fem_supports.cpp
    test_fem_memory_refusal.cpp
    test_fem_buckling.cpp
    test_fem_thermal.cpp
    test_fem_calculix.cpp
    test_fem_converge.cpp
    test_fem_mesh_report.cpp
    test_fem_mesh_estimate.cpp
    test_fem_fields.cpp
    test_topopt.cpp
    test_topo_build.cpp
    test_study_inputs.cpp
    test_sim_document.cpp
    test_sim_geometry.cpp
    test_sim_storage.cpp
    test_sim_project.cpp
    test_sim_full_result.cpp
    test_drawing_hlr.cpp
    test_drawing.cpp
    test_drawing_sheet.cpp
    test_drawing_sheets.cpp
    test_drawing_frames.cpp
    test_configuration.cpp
)
# designer_app brings the ui/ actions layer in so it can be exercised
# headlessly (tests/test_actions.cpp). It drags ImGui and Vulkan along as link
# dependencies, which is fine — no test creates a context or a device — but it
# does mean calling an ImGui function without a context CRASHES rather than
# failing to compile. Test the actions layer, not the widgets.
target_link_libraries(designer_tests PRIVATE designer_app designer_core Catch2::Catch2WithMain)
target_include_directories(designer_tests PRIVATE ${CMAKE_SOURCE_DIR}/src
                           ${CMAKE_CURRENT_SOURCE_DIR})
# The sanitized test program outgrew the 2 GB its code can reach ("relocation
# truncated to fit"), mostly on ASan's records of the test files' own constants:
# 1.65 of the 4.2 MB of test_document.cpp.o. Those globals go unchecked; the
# app's keep their redzones.
if(ENABLE_SANITIZERS AND CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
  target_compile_options(designer_tests PRIVATE "SHELL:--param asan-globals=0")
endif()
# The reader-fuzz budget per case is longer under the sanitizers
# (docs/versioning/README.md#reader-fuzzing).
if(ENABLE_SANITIZERS)
    target_compile_definitions(designer_tests PRIVATE
                               LOBOLE_READER_FUZZ_SANITIZED)
endif()
# What the build option promised, stated apart from the define the app's
# library carries, so a test can hold the one to the other.
if(HAVE_FEM_GPU)
    target_compile_definitions(designer_tests PRIVATE LOBOLE_EXPECT_TOPO_GPU)
endif()

# Precompiled headers. designer_core has carried one since round 1 for the same
# reason (CMakeLists.txt): the OpenCASCADE tree behind core/Document.h is
# ~146k preprocessed lines and re-parses in every TU that touches a Document,
# which is 52 of the 163 test files. Catch2's macros are on top of that in 79.
#
# It is also what pays for splitting a big test file: five files re-parse the
# same headers five times, so test_cam.cpp's split cost 21 s of duplicated
# parsing before this line existed (docs/architecture.md#precompiled-headers
# — split first, PCH second, and never one without the other).
#
# Stable headers only: cad/CADKernel.h rather than core/Document.h and
# core/Feature.h, which change often. GCC's .gch is not byte-reproducible,
# so a project header in it made every touch of it a full, uncached rebuild
# of all 112 test sources.
if(ENABLE_PCH)
target_precompile_headers(designer_tests PRIVATE
    <catch2/catch_test_macros.hpp>
    <catch2/matchers/catch_matchers_floating_point.hpp>
    <catch2/matchers/catch_matchers_string.hpp>
    "${CMAKE_SOURCE_DIR}/src/cad/CADKernel.h"
    <glm/glm.hpp>
    <nlohmann/json.hpp>
    <vector> <string> <memory> <optional> <map> <set> <filesystem> <cmath>
)
endif()

# The source tree and this binary's path, on the ONE file that reads them
# (TestPaths.cpp; the tests call TestSourceDir() / TestBinaryPath()). On every
# test source they were a different flag in every tree, and a worktree missed
# ccache on each file that expanded them. The binary's path is there so a test
# can compare its own mtime against the source it was built from: a stale
# binary fails like a regression, and twice in one round it was one.
set_source_files_properties(TestPaths.cpp PROPERTIES COMPILE_DEFINITIONS
    "LOBOLE_SOURCE_DIR=\"${CMAKE_SOURCE_DIR}\";LOBOLE_TEST_BINARY=\"$<TARGET_FILE:designer_tests>\"")

include(CTest)
include(Catch)
# Discovered cases are individually registered with ctest, so the suite can
# run parallel (`ctest -j$(nproc)`): every case uses distinct temp filenames,
# under its own build tree (TMPDIR, set in TestPaths.cpp),
# and the golden corpus is read-only.
#
# ADD_TAGS_AS_LABELS turns each case's Catch2 tags into ctest LABELS, which is
# what makes `[slow]` self-maintaining: a heavy test opts itself out of the
# inner loop where it is WRITTEN, by whoever knows it is heavy. The previous
# arrangement was a by-name regex in tools/test-fast.sh, which could not know
# about a test added here — it named only the topology/FEM gates and never
# learned about the CAM ones, so the "8 s" inner loop had quietly become 49 s.
# It also buys `ctest -L cam`, `-L sketch` and friends for free.
# XDG_STATE_HOME and XDG_CONFIG_HOME point INTO THE BUILD TREE, so no C++
# test can write to the developer's own state.
#
# They could, and did. `Autosaver::StateDir()` falls back to
# $HOME/.local/state/lobole when XDG_STATE_HOME is unset, and the unit tests
# run in-process with whatever environment ctest was given — so a test that
# saved a project called RecentProjects::Remember and put its temp directory
# in the RECENT PROJECTS MENU of the app on that machine. Nine entries like
# /tmp/nix-shell-3687090-.../designer_save_drawing_tab, pointing at
# directories deleted seconds later, from three runs of the suite.
#
# The python smoke tests already do this per test (smoke_app.py sets both);
# this is the same isolation for the ones that run in-process, and it covers
# every future test rather than the one that was noticed. Autosave sidecars
# for unsaved documents and the instance registry land here too.
set(LOBOLE_TEST_HOME "${CMAKE_CURRENT_BINARY_DIR}/test-home")
file(MAKE_DIRECTORY "${LOBOLE_TEST_HOME}/state" "${LOBOLE_TEST_HOME}/config")
# Two PROPERTIES, one variable each, and no semicolon. A list in one
# ENVIRONMENT value does not survive catch_discover_tests: it expands its
# PROPERTIES unquoted on the way to the generated script, so every escape
# of the `;` was eaten and the second variable became a property NAME --
# 2546 cases ran with XDG_STATE_HOME alone, against the developer's own
# config directory, and `XDG_CONFIG_HOME=...` stood in the property list
# looking like it worked. ENVIRONMENT_MODIFICATION `set:` is the second
# variable. The case "a test process sees neither the developer's config nor
# state" fails if either goes missing (tests/test_conventions.cpp).
set(LOBOLE_TEST_ENV
    ENVIRONMENT "XDG_STATE_HOME=${LOBOLE_TEST_HOME}/state"
    ENVIRONMENT_MODIFICATION "XDG_CONFIG_HOME=set:${LOBOLE_TEST_HOME}/config")
# A case that SKIP()s is a skip, not a failure: the [occ] cases on a kernel
# without nix/patches (stock Ubuntu's) were reported FAILED. It is read from
# Catch2's summary, never from its exit code: 4 means "every case skipped"
# only from Catch2 3.5 on. Ubuntu 24.04's 3.4 exits with the number of
# failed assertions, so a case failing exactly four of them read as skipped
# (a pin study that could not mesh, hidden in that job's green).
set(CATCH_SKIPPED "test cases: +1 [|] +1 skipped")
catch_discover_tests(designer_tests ADD_TAGS_AS_LABELS
                     TEST_SPEC "~[reader_fuzz]~[occ],[occ][determinism]"
                     PROPERTIES SKIP_REGULAR_EXPRESSION "${CATCH_SKIPPED}" ${LOBOLE_TEST_ENV})
# The reader-fuzz families (docs/versioning/README.md#reader-fuzzing) with a
# TIMEOUT of their own: a reader that never returns is stopped here, and
# build/reader-fuzz-last-case.<family> names the case it was reading.
catch_discover_tests(designer_tests ADD_TAGS_AS_LABELS
                     TEST_SPEC "[reader_fuzz]"
                     PROPERTIES TIMEOUT 1200 SKIP_REGULAR_EXPRESSION "${CATCH_SKIPPED}" ${LOBOLE_TEST_ENV})
# Every case of every reader-fuzz family: a third of the headless suite's
# time, re-proving a fixed seed over a fixed corpus whatever changed. So it
# runs only when asked for, as the big generators do: CONFIGURATIONS keeps a
# plain ctest from seeing it, and
#   tools/ctest -C reader_fuzz -L reader_fuzz_all
# runs it (tools/merge-branch.sh when a merge touches the readers, and
# --release). Hidden in Catch ([.reader_fuzz_all]), so discovery does not
# register it; registered here from the families test_reader_fuzz.cpp
# declares, read from its source, so a family added there is a test here at
# the next configure.
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
             ${CMAKE_CURRENT_SOURCE_DIR}/test_reader_fuzz.cpp)
file(STRINGS ${CMAKE_CURRENT_SOURCE_DIR}/test_reader_fuzz.cpp rf_lines
     REGEX "^READER_FUZZ_(FAMILY|SHARDED)\\(\"")
set(rf_cases "")
foreach(rf_line ${rf_lines})
  string(REGEX MATCH
         "^READER_FUZZ_(FAMILY|SHARDED)\\(\"([^\"]+)\"[^,]*,[^,)]*(, *([0-9]+))?"
         rf_match "${rf_line}")
  set(rf_name "Reader fuzz (every case): ${CMAKE_MATCH_2}")
  if(CMAKE_MATCH_1 STREQUAL "SHARDED")
    foreach(rf_k RANGE 1 ${CMAKE_MATCH_4})
      list(APPEND rf_cases "${rf_name} ${rf_k}/${CMAKE_MATCH_4}")
    endforeach()
  else()
    list(APPEND rf_cases "${rf_name}")
  endif()
endforeach()
list(LENGTH rf_cases rf_count)
if(rf_count LESS 10)
  message(FATAL_ERROR "tests/test_reader_fuzz.cpp: read ${rf_count} reader-"
                      "fuzz families from its READER_FUZZ_* lines; the "
                      "pattern above no longer matches them")
endif()
foreach(rf_case ${rf_cases})
  # A ctest name may not hold the case's parentheses; the case is the
  # argument, so the binary runs exactly it.
  string(REGEX REPLACE "^Reader fuzz \\(every case\\): " "" rf_test "${rf_case}")
  string(REGEX REPLACE "[^A-Za-z0-9]+" "_" rf_test "reader_fuzz_all_${rf_test}")
  add_test(NAME ${rf_test} CONFIGURATIONS reader_fuzz
           COMMAND $<TARGET_FILE:designer_tests> "${rf_case}"
           WORKING_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR})
  set_tests_properties(${rf_test} PROPERTIES
                       LABELS "reader_fuzz;reader_fuzz_all;slow;asan_slow"
                       TIMEOUT 1200
                       SKIP_REGULAR_EXPRESSION "${CATCH_SKIPPED}"
                       ${LOBOLE_TEST_ENV})
endforeach()

# The reader-fuzz budget is CPU time: this case's read is pinned to one CPU
# with four contending burners, so it takes five times its CPU in wall time,
# and must still pass. The CPU is the first the test may run on (a container
# need not allow CPU 0). Not on macOS: it has no taskset, nor any way to
# pin a process to one CPU, so the case this measures cannot be set up there.
if(NOT APPLE)
add_test(NAME reader_fuzz_budget_under_load
         COMMAND bash -c "cpu=$(taskset -pc $$ | sed -E 's/.*: *([0-9]+).*/\\1/') && exec taskset -c \"$cpu\" \"$0\" -n 4 --contend -t 600 -- \"$1\" \"$2\""
                 ${CMAKE_SOURCE_DIR}/tools/with-cpu-load.sh
                 $<TARGET_FILE:designer_tests>
                 "Reader fuzz: a loaded machine does not fail the CPU budget")
set_tests_properties(reader_fuzz_budget_under_load PROPERTIES
    LABELS reader_fuzz TIMEOUT 600 ENVIRONMENT
    "XDG_STATE_HOME=${LOBOLE_TEST_HOME}/state\;XDG_CONFIG_HOME=${LOBOLE_TEST_HOME}/config")
endif()

# The kernel's own failures (tests/test_occ_patches.cpp): a call that used to
# never return (the fuzz/30 fillet) is stopped in a minute, not the default
# 25, where a kernel without the patch still has it. The determinism case is
# not a hang guard but work (every face of a screw shelled 24 times, 12-16 s
# alone): it ran past the minute under the full suite's load, so it is
# registered with the rest above.
catch_discover_tests(designer_tests ADD_TAGS_AS_LABELS
                     TEST_SPEC "[occ]~[determinism]"
                     PROPERTIES TIMEOUT 60 SKIP_REGULAR_EXPRESSION "${CATCH_SKIPPED}" ${LOBOLE_TEST_ENV})

# Release metadata smoke: --version must exit before GLFW/Vulkan initialization,
# so the packaged binary can be identified on a display-less machine.
add_test(NAME version_cli COMMAND $<TARGET_FILE:designer> --version)
set_tests_properties(version_cli PROPERTIES
    PASS_REGULAR_EXPRESSION "^Lobole ${PROJECT_VERSION}")

# GPU solver tests live in their own binary so designer_tests stays free of
# Vulkan. Each case SKIPs itself when no usable compute device is present, so
# these are safe to run headlessly (a compute queue needs no display).
if(TARGET fem_gpu)
    add_executable(femgpu_tests test_femgpu.cpp MemoryRefusal.cpp)
    target_link_libraries(femgpu_tests PRIVATE fem_gpu designer_core
                          Catch2::Catch2WithMain)
    target_include_directories(femgpu_tests PRIVATE ${CMAKE_SOURCE_DIR}/src)
    # GPU cases contend for the compute device — a shared RESOURCE_LOCK
    # serializes them among themselves while the CPU suite runs parallel
    # around them (the reason `ctest -j` is safe repo-wide). (A RUN_SERIAL
    # split for the TopologyOptimize case was tried and reverted: its flake
    # was fp32 run-to-run nondeterminism, not load — fixed by right-sizing
    # the test's compliance tolerance instead.)
    # CATCH_SKIPPED (above) is Catch2's SKIP(): every femgpu case self-skips
    # when there is no usable compute device, but without it ctest reports
    # those skips as FAILURES — which is what a GPU-less machine (a
    # container, a CI runner) sees.
    catch_discover_tests(femgpu_tests ADD_TAGS_AS_LABELS
                         PROPERTIES RESOURCE_LOCK gpu SKIP_REGULAR_EXPRESSION "${CATCH_SKIPPED}"
                         ${LOBOLE_TEST_ENV})
endif()

# GUI smoke tests drive the real app through ImGui Test Engine. They go
# through tools/xvfb-exec.sh, which runs them on a virtual display and holds
# the GPU lock: on a developer's own display they stall to ~1 fps whenever the
# screen locks (FIFO present), which reads as a 600 s timeout and not as the
# passing suite it is. Set LOBOLE_NO_XVFB=1 to watch them run for real.
set(XVFB_EXEC ${CMAKE_CURRENT_SOURCE_DIR}/../tools/xvfb-exec.sh)

# `gui_smoke` is the SAME suite tools/gui-tests-xvfb.sh shards, run serially
# and unsharded: ~365 s against ~100 s. It keeps the `gui` label so the
# headless run (`ctest -LE gui`) still excludes it — but the four python tests
# below also carry `pygui`, so "the python gui ones" is `ctest -L pygui`
# rather than `ctest -L gui -E gui_smoke`. Excluding it by NAME every time was
# knowledge where a label would do (docs/architecture.md#tests).
add_test(NAME gui_smoke COMMAND ${XVFB_EXEC} $<TARGET_FILE:designer> --gui-tests)
set_tests_properties(gui_smoke PROPERTIES LABELS gui TIMEOUT 600)

# Drives a live app over the JSON-RPC remote interface (needs a display)
add_test(NAME remote_smoke
         COMMAND ${XVFB_EXEC} python3 ${CMAKE_CURRENT_SOURCE_DIR}/remote_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(remote_smoke PROPERTIES LABELS "gui;pygui" TIMEOUT 600)

# Screen-space rendering invariants on a real GPU: ambient occlusion must land
# on the geometry that causes it. The renderers have no other pixel-level
# coverage, and that gap let the SSAO map be sampled through the framebuffer
# instead of the 3D viewport rect. Skips (77) without pillow.
add_test(NAME render_ao_smoke
         COMMAND ${XVFB_EXEC} python3
                 ${CMAKE_CURRENT_SOURCE_DIR}/render_ao_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(render_ao_smoke PROPERTIES LABELS "gui;pygui" TIMEOUT 300
                     SKIP_RETURN_CODE 77)

# Drives lobole --headless --remote under LOBOLE_RENDERER=none: no window,
# GPU, or display server needed, so no gui label — this one runs on CI.
add_test(NAME headless_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/headless_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(headless_smoke PROPERTIES LABELS slow TIMEOUT 300)

# --headless starts its renderer the first time something asks for pixels:
# nothing is paid until then (no Vulkan instance, the same CPU and memory as
# LOBOLE_RENDERER=none), and the first screenshot brings it up and projects
# once (docs/rendering/README.md#starting-the-renderer-when-first-asked).
add_test(NAME lazy_renderer_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/lazy_renderer_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(lazy_renderer_smoke PROPERTIES LABELS slow TIMEOUT 300
                     SKIP_RETURN_CODE 77 RESOURCE_LOCK gpu)

# Drives lobole --headless --remote with its renderer up: a real Vulkan
# renderer with NO window and NO display server (the test strips DISPLAY to
# prove it). Needs an ICD, not a display — the femgpu precedent — so it skips
# (77) in a container and runs wherever a device exists. RESOURCE_LOCK
# serializes it against the other GPU tests.
add_test(NAME offscreen_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/offscreen_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(offscreen_smoke PROPERTIES LABELS slow TIMEOUT 300
                     SKIP_RETURN_CODE 77 RESOURCE_LOCK gpu)

# Opening a big assembly and its first projection stay cheap: device
# allocations and main-thread CPU of the first capture (cost), open_project's
# wall clock under host_load (responsiveness), on a generated assembly of
# 240 torus parts in 600 placements
# (docs/rendering/README.md#buffer-memory), and the device allocations and
# BLAS-build submits of a path-traced still of it
# (docs/rendering/still-render.md#building-the-scene). It renders; skips (77)
# without a Vulkan device.
add_test(NAME open_big_assembly_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/open_big_assembly_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(open_big_assembly_smoke PROPERTIES LABELS slow TIMEOUT 300
                     SKIP_RETURN_CODE 77 RESOURCE_LOCK gpu)

# The light rig follows the camera: the back of a block reads as its front,
# and Lock lights to model switches that off (docs/rendering/README.md#the-light-rig).
add_test(NAME render_light_rig_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/render_light_rig_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(render_light_rig_smoke PROPERTIES LABELS slow TIMEOUT 300
                     SKIP_RETURN_CODE 77 RESOURCE_LOCK gpu)

# The MCP server's autostart lifecycle: nothing running → it spawns
# --headless and the child dies with it. Skips (77) without the mcp SDK or
# a Vulkan device. Finds the binary itself (build/lobole beside tools/),
# so no $<TARGET_FILE> — which is the point: it tests the server's own probe.
# Pixel regression on the headless renderer. Its baseline is keyed to the
# DEVICE that produced it (ping reports it), so this skips rather than fails
# where no baseline matches — which is every developer machine until someone
# records one, and is the only honest answer for a check whose subject is not
# bit-reproducible across vendors. CI pins its driver in the container image
# and runs the script directly with --require-baseline, so a Mesa bump there
# is a red build rather than a gate that quietly stopped applying.
add_test(NAME render_pixel_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/render_pixel_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(render_pixel_smoke PROPERTIES LABELS slow TIMEOUT 300
                     SKIP_RETURN_CODE 77 RESOURCE_LOCK gpu)
# ...and across a device rebuild in place: the scene before and after it
# byte-identical to each other and to the baseline
# (docs/rendering/README.md#rebuilding-the-device).
add_test(NAME render_pixel_rebuild_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/render_pixel_smoke.py
                 $<TARGET_FILE:designer> --rebuild)
set_tests_properties(render_pixel_rebuild_smoke PROPERTIES LABELS slow
                     TIMEOUT 300 SKIP_RETURN_CODE 77 RESOURCE_LOCK gpu)

add_test(NAME mcp_autostart_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/mcp_autostart_smoke.py)
set_tests_properties(mcp_autostart_smoke PROPERTIES TIMEOUT 120
                     SKIP_RETURN_CODE 77 RESOURCE_LOCK gpu)

# Mode flags must conflict loudly, never win by precedence: --headless once
# silently overrode the --hidden a test passed, and the test spent weeks
# testing nothing (CLAUDE.md). All exit at argument parsing, before any
# window or GPU exists, so they run anywhere. --offscreen promised a renderer
# at start or exit 3, so it is refused rather than aliased: --headless
# renders, starting the renderer when first asked.
add_test(NAME offscreen_refused
         COMMAND $<TARGET_FILE:designer> --offscreen --remote 0)
set_tests_properties(offscreen_refused PROPERTIES
    PASS_REGULAR_EXPRESSION "--offscreen is gone: --headless renders")
add_test(NAME headless_conflicts_hidden
         COMMAND $<TARGET_FILE:designer> --headless --hidden --remote 0)
set_tests_properties(headless_conflicts_hidden PROPERTIES
    PASS_REGULAR_EXPRESSION "--headless cannot run with --hidden")
add_test(NAME headless_conflicts_guitests
         COMMAND $<TARGET_FILE:designer> --headless --gui-tests --remote 0)
set_tests_properties(headless_conflicts_guitests PROPERTIES
    PASS_REGULAR_EXPRESSION "--gui-tests cannot run with --headless")
add_test(NAME headless_requires_remote
         COMMAND $<TARGET_FILE:designer> --headless)
set_tests_properties(headless_requires_remote PROPERTIES
    PASS_REGULAR_EXPRESSION "--headless requires --remote")
# LOBOLE_RENDERER=none leaves a window nothing to draw with.
add_test(NAME renderer_none_refused_windowed
         COMMAND ${CMAKE_COMMAND} -E env LOBOLE_RENDERER=none
                 $<TARGET_FILE:designer> --hidden --remote 0)
set_tests_properties(renderer_none_refused_windowed PROPERTIES
    PASS_REGULAR_EXPRESSION "LOBOLE_RENDERER=none renders nothing")

# The part gate vs the handlers it gates: two lists that must agree, and
# until 2026-08-23 nothing checked that they did.
add_test(NAME rpc_gate_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/rpc_gate_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(rpc_gate_smoke PROPERTIES TIMEOUT 120)

# A refused call changes nothing: every method refuses an unknown key before
# its handler runs, every wrong-typed key leaves the world as it was, and the
# calls that write files or move tabs are tried from a valid baseline with
# each key made wrong (docs/scripting/rpc.md#a-refused-call-changes-nothing).
# ~5 s quiet, ~13 000 round trips. The timeout is a hang guard: in a -j22
# suite beside 22 burners it ran 138 s, each round trip waiting for a core
# three times (client, socket reader, main loop).
add_test(NAME refused_calls_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/refused_calls_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(refused_calls_smoke PROPERTIES TIMEOUT 300 SKIP_RETURN_CODE 77)

# `--file` opens a saved project, and imports anything else.
add_test(NAME startup_file_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/startup_file_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(startup_file_smoke PROPERTIES TIMEOUT 120)

# Every import is the `import` job: progress, a cancel that answers the call,
# the mesh triangle limit and its override, on import_step and --file
# (docs/ui/long-operations.md#import).
add_test(NAME import_job_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/import_job_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(import_job_smoke PROPERTIES TIMEOUT 300)

# An imported part keeps a copy of its file and opens with its bodies when
# the file is gone; open_project names what failed; reading leaves the
# project saved; an import outlives its client
# (docs/interchange/README.md#the-file-is-kept-in-the-document).
add_test(NAME import_store_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/import_store_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(import_store_smoke PROPERTIES TIMEOUT 300)

# Files a mesh modeller wrote (tests/fixtures/import/sculta/, made by
# Sculta) import as docs/interchange/sculta.md says: the STEP exact and
# where its script put it, the glTF the same box, the organic STL a mesh
# body; and help('organic-shapes') serves the page.
add_test(NAME sculta_import_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/sculta_import_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(sculta_import_smoke PROPERTIES TIMEOUT 120)

# A heavy feature builds off the frame: the call waits for it and answers
# with the part as built, a cancel of an edit rolls it back, a cancelled
# rebuild is reported not built and build_feature builds it
# (docs/ui/long-operations.md#heavy-features).
add_test(NAME heavy_feature_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/heavy_feature_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(heavy_feature_smoke PROPERTIES TIMEOUT 300)

# SIGTERM ends --headless within a bound, whether a job or the main thread is
# inside a call that cannot be interrupted (docs/architecture.md#stopping).
add_test(NAME stop_signal_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/stop_signal_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(stop_signal_smoke PROPERTIES TIMEOUT 300)

# A web page can POST to localhost; the JSON in an HTTP body must not run.
add_test(NAME http_on_rpc_port_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/http_on_rpc_port_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(http_on_rpc_port_smoke PROPERTIES TIMEOUT 120)

# A sheet tangent to a tube touches it, level or inclined; 0.1 mm into it
# is a clash.
add_test(NAME tangent_tube_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/tangent_tube_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(tangent_tube_smoke PROPERTIES TIMEOUT 120)

# A side named by id chain is placed at its solved placement: a flexible
# unit's crank turned by its parent, by interference, contact and clearance.
add_test(NAME chain_solved_placement_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/chain_solved_placement_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(chain_solved_placement_smoke PROPERTIES TIMEOUT 120)

# A parked request (a synchronous check_requirements) is answered while other
# clients connect and hang up: a closing connection's fd was reused under it.
add_test(NAME parked_reply_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/parked_reply_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(parked_reply_smoke PROPERTIES TIMEOUT 120)

# A client that dies while its answer is written does not end the app: the
# write raised SIGPIPE, which killed it without a word (stages_smoke's cap_s).
add_test(NAME client_vanishes_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/client_vanishes_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(client_vanishes_smoke PROPERTIES TIMEOUT 120
                     SKIP_RETURN_CODE 77)

# An answer queued for a client that left never reaches the client that was
# given its fd next: answers are addressed by connection number.
add_test(NAME answer_to_wrong_client_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/answer_to_wrong_client_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(answer_to_wrong_client_smoke PROPERTIES TIMEOUT 120
                     SKIP_RETURN_CODE 77)

# A reference image is a PNG, JPEG or BMP up to 16384 px a side; anything else
# is refused (src/common/ImageLimits.h).
add_test(NAME reference_image_formats_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/reference_image_formats_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(reference_image_formats_smoke PROPERTIES TIMEOUT 120)

# Two people, one shared project, NO NETWORK (F9): a bare repository in a temp
# directory is a real remote as far as git is concerned, so two clones of it
# are a real two-person scenario that runs anywhere, CI included. Two headless
# instances at once, so it is also the second-client case under load.
add_test(NAME two_collaborators
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/two_collaborators.py
                 $<TARGET_FILE:designer>)
set_tests_properties(two_collaborators PROPERTIES TIMEOUT 300)

# Drawings D1/D2: a drawing tab (third DocKind), sheet + title block, projected
# part views (HLR), v30 round-trip, and SVG export. Headless (no display).
add_test(NAME drawing_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/drawing_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(drawing_smoke PROPERTIES TIMEOUT 120)

# Configurations: part variants (parameter overrides + feature suppression),
# active-config switching, undo, family STEP export, v31 round-trip. Headless.
add_test(NAME configuration_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/configuration_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(configuration_smoke PROPERTIES TIMEOUT 120)

# Drawings D2b: assembly-sourced views + projected-child folding. Headless.
add_test(NAME drawing_assembly_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/drawing_assembly_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(drawing_assembly_smoke PROPERTIES TIMEOUT 120)

# Drawings v147: section views, datums, the title block's derived rows, a
# parts list and its balloons, through RPC, export and a reopen. Headless.
add_test(NAME drawing_sheet_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/drawing_sheet_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(drawing_sheet_smoke PROPERTIES TIMEOUT 120)

# Drawing sheets and DXF: sheets added, renamed, reordered and removed
# through the RPC, a view moved between them, a PDF a page a sheet, an SVG or
# a DXF a file a sheet, the DXF read back by ezdxf. Headless.
add_test(NAME drawing_sheets_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/drawing_sheets_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(drawing_sheets_smoke PROPERTIES TIMEOUT 120
                     SKIP_RETURN_CODE 77)

# Drawings v151: feature control frames on datum features, a detail view,
# values along their lines, balloons laid out by the app, an ASME B18.3
# screw and a material grade on the sheets. Headless.
add_test(NAME drawing_frames_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/drawing_frames_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(drawing_frames_smoke PROPERTIES TIMEOUT 120)

# Assemblies A2 project container: parts + assembly + occurrences, round-trip.
add_test(NAME assembly_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/assembly_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(assembly_smoke PROPERTIES TIMEOUT 120)

# Assemblies A5 sub-assemblies: an assembly placed inside another. Checks the
# claims that only hold if the whole TREE is walked — combined BOM, mass,
# section area over leaves — plus the two refusals (cycle, deleting a
# referenced tab) and a save/reopen round-trip.
add_test(NAME nested_assembly_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/nested_assembly_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(nested_assembly_smoke PROPERTIES TIMEOUT 180)

# Assemblies A3 mates: add/set/remove/list/solve over RPC, error reporting,
# undo, and a save -> reopen round-trip. Headless (no display).
# An assembly's numbers as expressions of the project's variables
# (docs/assemblies/README.md#numbers-that-are-expressions). Headless.
add_test(NAME assembly_exprs_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/assembly_exprs_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(assembly_exprs_smoke PROPERTIES TIMEOUT 120)

# A part's rules, tolerances and feature gaps as expressions of its
# variables (docs/variables/README.md#numbers-that-are-expressions). Headless.
add_test(NAME part_exprs_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/part_exprs_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(part_exprs_smoke PROPERTIES TIMEOUT 120)

# A CAM job's and a drawing's numbers as expressions of the project's
# variables (docs/cam/README.md#numbers-that-are-expressions,
# docs/drawings/README.md#numbers-that-are-expressions). Headless; the CAM
# half is skipped on a build without CAM (ping's features).
add_test(NAME job_drawing_exprs_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/job_drawing_exprs_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(job_drawing_exprs_smoke PROPERTIES TIMEOUT 180)

add_test(NAME assembly_mates_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/assembly_mates_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(assembly_mates_smoke PROPERTIES TIMEOUT 120)

# Assemblies A6 mate loops: what solve_assembly reports about a loop -- DOF,
# closure, which mates are redundant-but-consistent. Headless (no display).
add_test(NAME assembly_loops_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/assembly_loops_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(assembly_loops_smoke PROPERTIES TIMEOUT 120)

# Mate reactions (docs/assemblies/README.md#mate-reactions) over the RPC:
# a lever's closed form, a hold, the refusals, a motion study's samples.
add_test(NAME mate_reactions_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/mate_reactions_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(mate_reactions_smoke PROPERTIES TIMEOUT 120)

# Springs and dampers (docs/assemblies/README.md#springs) over the RPC: on a
# slide, posed, through a motion study that goes solid, held in
# mate_reactions, the BOM, STEP, undo and save/reopen.
add_test(NAME spring_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/spring_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(spring_smoke PROPERTIES TIMEOUT 120)

# Relations (v83): a gear pair's ratio derived from tooth counts and driven
# from either side, a rack, the refusals — over the RPC, headless.
add_test(NAME assembly_relations_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/assembly_relations_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(assembly_relations_smoke PROPERTIES TIMEOUT 120)

add_test(NAME contact_relation_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/contact_relation_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(contact_relation_smoke PROPERTIES TIMEOUT 120)

# export_mjcf and export_urdf loaded and run in MuJoCo (the python `mujoco`
# package), held to the app's own numbers
# (docs/interchange/README.md#exporting-mjcf-and-urdf). The app links no
# MuJoCo; the test skips (77) where the package does not import, and the
# nightly run provides it (docs/ui/testing.md#every-suite-runs-nightly). The
# woodcutter case builds a generator's mechanism, so it is `slow`.
add_test(NAME mjcf_export_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/mjcf_export_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(mjcf_export_smoke PROPERTIES LABELS "interchange;mjcf"
                     TIMEOUT 300 SKIP_RETURN_CODE 77)
add_test(NAME mjcf_export_woodcutter_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/mjcf_export_smoke.py
                 $<TARGET_FILE:designer> --woodcutter)
set_tests_properties(mjcf_export_woodcutter_smoke PROPERTIES
                     LABELS "interchange;mjcf;slow" TIMEOUT 600 SKIP_RETURN_CODE 77)

add_test(NAME follower_check_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/follower_check_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(follower_check_smoke PROPERTIES LABELS slow TIMEOUT 180)

# Cam followers driving mate loops: the woodcutter automaton's mechanism,
# built by its generator's own code, clean over a turn in mesh mode and
# checked by check_followers (tests/contact_loop_smoke.py says what each
# check found).
add_test(NAME contact_loop_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/contact_loop_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(contact_loop_smoke PROPERTIES LABELS slow TIMEOUT 240)

# Fan-out (agent-scale plan G5): three instances, three parts, one project —
# and the refusal that makes two instances on ONE directory loud.
add_test(NAME fanout_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/fanout_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(fanout_smoke PROPERTIES TIMEOUT 300)

# Motion studies (agent-scale plan G2): a study over the RPC, run sync and
# as a job, the collision table, a scrub, the animated GLB, the refusals.
add_test(NAME motion_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/motion_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(motion_smoke PROPERTIES TIMEOUT 300)

# Swept volumes (docs/assemblies/README.md#swept-volumes): an arm's sweep
# through the real solver, the gate retaking it, the refusals.
add_test(NAME swept_volume_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/swept_volume_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(swept_volume_smoke PROPERTIES TIMEOUT 300)

# Reading an envelope (docs/assemblies/README.md#reading-an-envelope): a
# pin's slot cut from a block clears it, clearance and containment against
# a swept volume, exact mode refused, the envelope on a sheet.
add_test(NAME swept_clearance_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/swept_clearance_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(swept_clearance_smoke PROPERTIES TIMEOUT 300)

# What the PES pump relies on (generators/pes_pump/README.md#how-it-moves): custom axes, a
# helix's start, a study's configuration and mate values, one clash
# vocabulary, the section's kept half, and the Python verbs.
add_test(NAME api_friction_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/api_friction_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(api_friction_smoke PROPERTIES TIMEOUT 180)

# A scrub lands on the branch the run walked, not the mirror image of it.
add_test(NAME scrub_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/scrub_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(scrub_smoke PROPERTIES TIMEOUT 300)

# A study is a job: an id, cancelled with its client, reused by its inputs.
add_test(NAME study_jobs_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/study_jobs_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(study_jobs_smoke PROPERTIES TIMEOUT 300)

# Every study kind's result saved with the project and reused after a
# reopen; a moved input reads stale (docs/simulation/README.md
# #studies-as-jobs).
add_test(NAME study_reopen_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/study_reopen_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(study_reopen_smoke PROPERTIES LABELS slow TIMEOUT 300
                     SKIP_RETURN_CODE 77)

# fit_fastener and check_fasteners agree about where a joint ENDS (W1).
add_test(NAME fastener_stack_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/fastener_stack_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(fastener_stack_smoke PROPERTIES TIMEOUT 300)

# Joints and check_attachment over the wire: a weld holds a tab, the
# `attached` requirement follows it (docs/assemblies/README.md
# #joints-and-attachment).
add_test(NAME attachment_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/attachment_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(attachment_smoke PROPERTIES TIMEOUT 300)

# attach_occurrence: refusals that change nothing, a seat, undo, one level.
add_test(NAME attach_occurrence_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/attach_occurrence_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(attach_occurrence_smoke PROPERTIES TIMEOUT 120)

# Placing a fastener, bearing or retaining ring is one undo step.
add_test(NAME placement_undo_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/placement_undo_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(placement_undo_smoke PROPERTIES TIMEOUT 180)

# A read reaches another part by reference and never switches tabs (W2).
add_test(NAME tabless_read_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/tabless_read_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(tabless_read_smoke PROPERTIES TIMEOUT 300)

# mass_properties weighs a laid-up body as the BOM does.
add_test(NAME laid_up_mass_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/laid_up_mass_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(laid_up_mass_smoke PROPERTIES TIMEOUT 180)

# A drawing of an assembly is affordable, or says why not (W3).
add_test(NAME drawing_quality_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/drawing_quality_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(drawing_quality_smoke PROPERTIES TIMEOUT 300)

# The SDK (agent-scale plan G1b): the RPC surface is GENERATED from
# `describe` (so nothing is duplicated and nothing can drift), and only the
# semantics describe cannot express are hand-written — reference objects,
# plane arithmetic, compositions. Builds a piston and checks it by number.
add_test(NAME sdk_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/sdk_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(sdk_smoke PROPERTIES TIMEOUT 180)

# lobole.photo (docs/interchange/photos.md): the printable sheet is to
# scale, and photographs rendered of a block of known size carve to a mesh
# of that size, with the hard-shadow warning and the refusals. Neither
# needs the app. Both skip, saying so, where OpenCV is not installed: it is
# the package's `photo` extra, not a dependency of the build.
add_test(NAME photo_sheet_gate
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/photo_sheet_gate.py)
set_tests_properties(photo_sheet_gate PROPERTIES TIMEOUT 120
                     SKIP_RETURN_CODE 77)
add_test(NAME photo_carve_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/photo_carve_smoke.py)
# Forty seconds of carving: `heavy_photo` keeps it out of the fast lane and
# runs it in a merge whose branch touches lobole.photo
# (docs/ui/testing.md#the-area-suites).
set_tests_properties(photo_carve_smoke PROPERTIES TIMEOUT 300
                     SKIP_RETURN_CODE 77 LABELS heavy_photo)

# Declared clearances (peer-survey-plan W3, v100): the five standings a boolean
# cannot carry — never / holds / violated / stale / unverifiable — plus the
# non-event that matters most, an unrelated edit NOT making one stale.
add_test(NAME assertion_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/assertion_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(assertion_smoke PROPERTIES TIMEOUT 180)

# A parameter survives the script boundary (peer-survey-plan W1): a part
# built with Param arithmetic is DRIVEN by its variables afterwards, and the
# perturbation half — nudge one variable, diff the saved document, assert
# exactly the fields it drives moved — fails on a dimension that is quietly a
# literal.
add_test(NAME param_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/param_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(param_smoke PROPERTIES TIMEOUT 180)

# batch (agent-scale plan G1a): N calls, ONE regeneration, ONE undo step,
# and a failed call rolls the whole thing back.
add_test(NAME batch_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/batch_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(batch_smoke PROPERTIES TIMEOUT 120)

# Named datum frames (v86, agent-scale plan G0): a frame built FROM a bolt
# pattern, a mate anchored to it BY NAME, and the mate following when a
# variable moves the geometry — the position an agent never transcribed.
add_test(NAME frame_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/frame_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(frame_smoke PROPERTIES TIMEOUT 120)

# A beam study of a tube frame (docs/simulation/README.md#beam-studies):
# refusals that change nothing, requirements on a member, the twist and a
# point, and a reopened study that says it has not been run.
add_test(NAME beam_study_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/beam_study_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(beam_study_smoke PROPERTIES TIMEOUT 120 LABELS "fem;beam")

# Sizing a frame's members from stocked tubes
# (docs/simulation/README.md#sizing-the-members): the sizes applied to two
# parts in one undo step hold when solved again; a cancelled search, a short
# ladder and a refusal change nothing.
add_test(NAME size_members_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/size_members_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(size_members_smoke PROPERTIES TIMEOUT 120
                     LABELS "fem;beam;requirements")

# Derived (v84): a jaw derives a servo as a ghost over the RPC — refusals,
# stale reported and never auto-resolved, update as one undo step, the
# in-context placement, the round trip through disk.
add_test(NAME derived_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/derived_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(derived_smoke PROPERTIES TIMEOUT 120)

# A copy of another part's hole pattern (v271) over the RPC: refusals, a
# moved hole taken by the edit that moved it (links_updated), the source's origin no
# change, stale with follow off, derive_pattern in context, disk.
add_test(NAME pattern_copy_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/pattern_copy_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(pattern_copy_smoke PROPERTIES TIMEOUT 120
                     LABELS "hole;pattern;links")

# A part placed by its holes (pattern mates, v273): add_mate {patterns}'
# refusals, the placement measured in list_patterns, a hole moved by a
# project variable (links_updated, the panel stays), the source's origin
# moved (the panel follows), a stale copy named in the moving call's regen,
# disk.
add_test(NAME joint_pattern_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/joint_pattern_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(joint_pattern_smoke PROPERTIES TIMEOUT 120
                     LABELS "assembly;pattern;links")

# Feature templates (v161): a seat saved from one part, placed twice on
# another over the RPC -- refusals that change nothing, an upstream edit,
# a changed template marked and updated only on request, unlink, and the
# library through export, import, save and open.
add_test(NAME templates_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/templates_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(templates_smoke PROPERTIES TIMEOUT 120)

# list_elements by what made a face: a pocket's floor and walls, a hole's
# bores, a pattern's copies, a Derived copy through `via`, and the why of a
# filter that matches nothing.
add_test(NAME elements_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/elements_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(elements_smoke PROPERTIES TIMEOUT 120)

# One part placed in two configurations and materials: BOM lines, mass, a
# non-active configuration's edit, STEP products, a job in a configuration.
add_test(NAME part_configuration_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/part_configuration_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(part_configuration_smoke PROPERTIES TIMEOUT 120)

# CAM requests that wait off the frame (docs/cam/README.md#requests-that-wait):
# a parked cam_verify answers exactly what the synchronous handler says while
# a second connection is answered; order per connection, edits, cancel.
add_test(NAME cam_parked_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/cam_parked_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(cam_parked_smoke PROPERTIES LABELS "cam;slow;asan_slow"
                     TIMEOUT 300)

# Sheet metal (v108/v109): the rules and the first two features over the RPC —
# the gauge tables, the refusals in words, and a flanged volume checked
# against the bend allowance by hand.
add_test(NAME sheetmetal_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/sheetmetal_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(sheetmetal_smoke PROPERTIES TIMEOUT 120)

# The SnapHook feature over the RPC: what it derives from the print, that a
# refused call changes nothing, and its root strain against a static study
# of the hook it built (docs/modeling/README.md#snap-hook).
add_test(NAME snap_hook_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/snap_hook_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(snap_hook_smoke PROPERTIES LABELS "slow" TIMEOUT 180 SKIP_RETURN_CODE 77)

# Assemblies A4 propagation: editing a part re-solves the assembly on tab
# activation, without an explicit solve_assembly. Headless (no display).
add_test(NAME assembly_propagation_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/assembly_propagation_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(assembly_propagation_smoke PROPERTIES TIMEOUT 120)

# Inspection C3 measure: face area / edge length+radius / distance + mass CoM.
# A name two objects share is refused, naming both ids, not resolved to one
# (docs/scripting/rpc.md#a-name-names-one-thing).
add_test(NAME name_ambiguity_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/name_ambiguity_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(name_ambiguity_smoke PROPERTIES TIMEOUT 120)

add_test(NAME measure_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/measure_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(measure_smoke PROPERTIES TIMEOUT 120)

# read_round's answers through the strict client: a round, a chamfer, each
# with only its own keys (docs/modeling/README.md#reading-a-round-off-a-scan).
add_test(NAME read_round_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/read_round_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(read_round_smoke PROPERTIES TIMEOUT 120)

# Tolerances and fits (docs/tolerances/README.md): a tolerance as design intent
# over RPC, and check_fits pairing faces off the assembly's own mates —
# including a sub-assembly, where reaching the part behind an anchor is a walk
# through three documents. Headless (no display).
add_test(NAME tolerances_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/tolerances_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(tolerances_smoke PROPERTIES TIMEOUT 120)

# Press fits (docs/tolerances/README.md#press-fits): a bearing modelled at its
# K7 seat's interference is relieved and listed as a press fit by the named
# pair, the exact sweep, contact_report and an exact motion study, and an H7
# seat turns the same overlap back into a clash in each. Headless.
add_test(NAME press_fit_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/press_fit_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(press_fit_smoke PROPERTIES TIMEOUT 120)

# Design requirements (docs/requirements/README.md): each measure kind passes
# and fails, a model edit makes only what it reaches stale, an edited
# requirement reads unchecked, a deleted reference unresolved, a re-check of
# an unchanged design measures nothing, the async check is a job, the
# refusals name the vocabulary, and both project forms carry the evidence.
# Headless.
# A re-solved route keeps its part's feature ids, so a joint on the hose's
# face still holds after set_route (docs/assemblies/routing.md#the-route-part).
# Headless.
add_test(NAME route_part_ids_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/route_part_ids_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(route_part_ids_smoke PROPERTIES LABELS "route"
                     TIMEOUT 120)

# Openings over the RPCs: the answer, the cut following the panel, the edit
# refusal (docs/assemblies/routing.md#openings). Headless.
add_test(NAME opening_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/opening_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(opening_smoke PROPERTIES LABELS "route;opening"
                     TIMEOUT 120)

# Assembly cuts over the RPCs: a hole through a stack, mass, the BOM, the
# cut following its plate, the STEP read back, the refusals
# (docs/assemblies/README.md#assembly-cuts). Headless.
add_test(NAME assembly_cut_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/assembly_cut_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(assembly_cut_smoke PROPERTIES LABELS "assembly;assembly_cut"
                     TIMEOUT 120)

# An answer kept for its inputs after one of them changed: motion runs and
# requirement evidence under assembly cuts and moved Frames
# (docs/simulation/README.md#studies-as-jobs). Headless.
add_test(NAME stale_answers_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/stale_answers_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(stale_answers_smoke PROPERTIES
                     LABELS "assembly;assembly_cut;motion;requirements"
                     TIMEOUT 120)

# Pushing an assembly cut into its parts over the RPC: refusals that change
# nothing, the lid then every placement of the base weighed before and after,
# one undo (docs/assemblies/README.md#pushing-a-cut-into-the-parts).
add_test(NAME push_assembly_cut_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/push_assembly_cut_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(push_assembly_cut_smoke PROPERTIES
                     LABELS "assembly;assembly_cut" TIMEOUT 120)

add_test(NAME route_results_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/route_results_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(route_results_smoke PROPERTIES LABELS "route"
                     TIMEOUT 120)

# Turned stops over a motion, direction advice, and route calls waiting for
# heavy feature builds (docs/assemblies/routing.md#solving-off-the-frame).
add_test(NAME route_spans_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/route_spans_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(route_spans_smoke PROPERTIES LABELS "route"
                     TIMEOUT 300)

add_test(NAME route_pair_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/route_pair_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(route_pair_smoke PROPERTIES LABELS "route"
                     TIMEOUT 300)

add_test(NAME route_problem_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/route_problem_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(route_problem_smoke PROPERTIES LABELS "route"
                     TIMEOUT 120)

add_test(NAME route_propose_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/route_propose_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(route_propose_smoke PROPERTIES LABELS "route"
                     TIMEOUT 120)

add_test(NAME route_mirror_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/route_mirror_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(route_mirror_smoke PROPERTIES LABELS "route;mirror"
                     TIMEOUT 300)

add_test(NAME hose_clamp_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/hose_clamp_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(hose_clamp_smoke PROPERTIES LABELS "route;hose_clamp"
                     TIMEOUT 300)

add_test(NAME requirements_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/requirements_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(requirements_smoke PROPERTIES TIMEOUT 240 SKIP_RETURN_CODE 77)

# The design sweep (docs/requirements/README.md#design-sweep) on a generator
# part: the pan/tilt head's camera swept over cam_d breaks where its grip
# can no longer take its fillet, bracketed and named; the async form is a
# job, cancel keeps the points done, and a sweep whose client leaves is
# cancelled. Headless.
add_test(NAME design_sweep_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/design_sweep_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(design_sweep_smoke PROPERTIES TIMEOUT 300)

# Project tables and lookup() over RPC: both row forms, a variable and a
# feature reading one, the refusals naming what exists, undo, and the tables
# surviving both project forms (flat file, project.json). Headless.
add_test(NAME tables_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/tables_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(tables_smoke PROPERTIES TIMEOUT 120)

# check_literals and extract_variables over RPC
# (docs/variables/README.md#literals-that-should-be-expressions): the lint's
# two findings, a dry run that changes nothing, an apply that moves no
# geometry and is one undo step in either scope, reuse, refusals. Headless.
add_test(NAME literals_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/literals_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(literals_smoke PROPERTIES TIMEOUT 120)

# The printing process allowance (docs/tolerances/README.md#printed-parts):
# check_fit, check_fits, print_allowance and a Thread's answer on a printed
# part say what to model, and the advice, followed, is accepted. Headless.
add_test(NAME print_allowance_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/print_allowance_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(print_allowance_smoke PROPERTIES TIMEOUT 120)

# check_print, the one printability check: its negative controls (a 60
# degree overhang, a fused print-in-place pair, a near pair, a part off the
# bed), the limits it takes from the print, and its refusals. Headless.
add_test(NAME print_check_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/print_check_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(print_check_smoke PROPERTIES TIMEOUT 120)

# Slicer settings, the printed mass and export_print_job
# (docs/tolerances/README.md#print-jobs): the refusals, a two-plate job read
# back, and -- when Bambu Studio's CLI is installed -- the job sliced and
# every object's walls, shells and infill read out of the G-code. Without
# the CLI that half is skipped, and said so. Headless.
add_test(NAME print_job_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/print_job_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(print_job_smoke PROPERTIES TIMEOUT 300)

# export_3mf read back with zipfile and xml: a part's bodies as components,
# volumes against mass_properties, closure, colours; an assembly's repeated
# part written once and every placement where mass_properties puts it; the
# refusals; and, when a slicer CLI is installed, the file sliced
# (docs/interchange/README.md#exporting-3mf). Headless.
add_test(NAME export_3mf_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/export_3mf_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(export_3mf_smoke PROPERTIES TIMEOUT 300)

# A part written to STEP and read back keeps its volume, solids and faces
# and stays valid: a hemisphere cut, a cut tangent to a wall, two disjoint
# solids (docs/interchange/README.md#step-round-trip). Headless.
add_test(NAME step_roundtrip_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/step_roundtrip_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(step_roundtrip_smoke PROPERTIES TIMEOUT 120)

# V1 contact & connectivity: interference distance/state + contact_report
# components/near-misses/clashes. Headless (no display).
add_test(NAME contact_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/contact_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(contact_smoke PROPERTIES TIMEOUT 120)

# A contact per body: interference and the contact requirement narrowed to
# one body of a multi-body part (docs/inspect/README.md#one-body-of-a-part).
add_test(NAME contact_body_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/contact_body_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(contact_body_smoke PROPERTIES TIMEOUT 120)

# Interference of two spur gears against their outlines' own overlap,
# sampled without the kernel, at a tooth-on-tooth pose and either side; a
# meshing pair at its exactly symmetric pose and a bar tangent on two sides
# read touching (docs/inspect/README.md#clashes-contact-and-floating-parts). Headless.
add_test(NAME gear_mesh_contact_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/gear_mesh_contact_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(gear_mesh_contact_smoke PROPERTIES TIMEOUT 120)

# A scan laid onto a body by align_import best_fit, its datum, a save and
# reopen, and a cancelled fit (docs/interchange/README.md#laying-a-scan-onto-a-body).
# Headless.
add_test(NAME scan_align_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/scan_align_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(scan_align_smoke PROPERTIES TIMEOUT 180)

# Insertion paths: check_insertion and the `insertion` requirement
# (docs/inspect/README.md#insertion). Headless.
add_test(NAME insertion_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/insertion_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(insertion_smoke PROPERTIES TIMEOUT 180)

# Requirements on a motion value, an edge radius and a volume
# (docs/requirements/README.md#motion-values). Headless.
add_test(NAME geometry_requirements_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/geometry_requirements_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(geometry_requirements_smoke PROPERTIES TIMEOUT 240)

# Ray casting and line of sight (docs/inspect/README.md#line-of-sight). Headless.
add_test(NAME sight_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/sight_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(sight_smoke PROPERTIES TIMEOUT 180)

# Assembly sequences: each step slid home against everything placed before
# it (docs/assemblies/README.md#assembly-sequences). Headless.
add_test(NAME assembly_sequence_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/assembly_sequence_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(assembly_sequence_smoke PROPERTIES TIMEOUT 240)

# Mate limits: refused past, stopping a study, proved by a requirement
# (docs/assemblies/README.md#mate-limits). Headless.
add_test(NAME mate_limits_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/mate_limits_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(mate_limits_smoke PROPERTIES TIMEOUT 240)

# A mate's range from where the parts first collide: found both ways,
# checked by interference, applied as one undo step, and the refusals
# (docs/assemblies/README.md#finding-a-mates-range). Headless.
add_test(NAME mate_range_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/mate_range_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(mate_range_smoke PROPERTIES
                     LABELS "assembly;limits" TIMEOUT 240)

# The clash sweep runs its booleans on every core. A race in OpenCASCADE's
# lazily-filled per-shape caches, or a `record` that stops running in plan
# order, corrupts an ANSWER rather than crashing — so this diffs a
# one-thread report against an all-thread one, byte for byte.
add_test(NAME sweep_parallel_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/sweep_parallel_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(sweep_parallel_smoke PROPERTIES TIMEOUT 300)

# Two widgets in one window must not answer to one ImGui id. A source check,
# because neither ImGui nor the test engine can see it: ImGui notices only
# while the mouse is over one of the pair, and the engine gathers items BY id,
# so a collision shows up in a listing as one entry rather than two. Needs no
# display and no build — it reads the source.
add_test(NAME widget_ids_lint
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/widget_ids_lint.py)
set_tests_properties(widget_ids_lint PROPERTIES TIMEOUT 60)

# A test that launches the app must give it its own config dir, or the suite
# rewrites the developer's real preferences (set_settings persists at once).
add_test(NAME config_isolation_lint
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/config_isolation_lint.py)
set_tests_properties(config_isolation_lint PROPERTIES TIMEOUT 60)

# A merge (exclusive on build/'s lock) waits for a suite run through
# tools/ctest (shared); two suites run together. A scratch tree, no app.
add_test(NAME build_lock_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/build_lock_smoke.py)
set_tests_properties(build_lock_smoke PROPERTIES TIMEOUT 120)
add_test(NAME memory_claims_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/memory_claims_smoke.py)
set_tests_properties(memory_claims_smoke PROPERTIES TIMEOUT 180)

# tools/release-smoke.py's stop() ends an app its launcher runs as a child
# (an extract-and-run AppImage) and frees the port. A stand-in, no app.
add_test(NAME release_smoke_stop_selftest
         COMMAND python3 ${CMAKE_SOURCE_DIR}/tools/release-smoke.py --self-test)
set_tests_properties(release_smoke_stop_selftest PROPERTIES TIMEOUT 120)

# tools/fix-stale-nix-cache.sh reconfigures a tree from its own source, not
# from the checkout it runs in. A scratch project and build dir, no app.
add_test(NAME fix_stale_nix_cache_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/fix_stale_nix_cache_smoke.py)
set_tests_properties(fix_stale_nix_cache_smoke PROPERTIES TIMEOUT 300
                     SKIP_RETURN_CODE 77)

# V2 strict inputs + digests: unknown feature fields error, mutating
# responses carry body digests with deltas, bom warnings. Headless.
add_test(NAME strict_inputs_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/strict_inputs_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(strict_inputs_smoke PROPERTIES TIMEOUT 120)

# check_model (docs/inspect/README.md#checking-a-whole-model): one planted
# fault of each kind found, named and ranked, a sound model clean, nothing
# changed by the asking, and every code in the documentation. Headless.
add_test(NAME check_model_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/check_model_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(check_model_smoke PROPERTIES TIMEOUT 300 LABELS measure)

# The honesty contract: a mutating RPC that leaves a feature broken says so in
# ITS OWN response, rather than returning a plausible success a caller has to
# poll behind. Headless.
add_test(NAME regen_honesty_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/regen_honesty_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(regen_honesty_smoke PROPERTIES TIMEOUT 120)

# input_hashes (docs/scripting/rpc.md#input-hashes): every hash the same
# after a save and a reopen, moving with what it hashes and only with it, a
# study's the one its run stores, and an unknown name refused naming what
# exists, changing nothing. Headless.
add_test(NAME input_hashes_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/input_hashes_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(input_hashes_smoke PROPERTIES TIMEOUT 180 SKIP_RETURN_CODE 77)

# import_parts (docs/modeling/README.md#importing-parts): parts copied from a
# saved project hash as they did, read rather than built; their requirements
# read current after the import and after a save and a reopen; each refusal
# changes nothing. Headless.
add_test(NAME import_parts_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/import_parts_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(import_parts_smoke PROPERTIES TIMEOUT 180)

# import_assembly (docs/assemblies/README.md#importing-an-assembly): one
# assembly brought twice and placed twice, each posed alone; its read runs off
# the frame and a cancel of it changes nothing; undo is one step and is
# refused while a copy is placed. Headless.
add_test(NAME import_assembly_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/import_assembly_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(import_assembly_smoke PROPERTIES TIMEOUT 180)

# lobole.stages (docs/scripting/sdk.md#staged-pipelines): skip-if-unchanged,
# module traces with `rebuilt, unchanged` downstream short-circuit, param
# changes, `--studies` with `adopt_results`, `--recompute`, `--check`,
# `st.memo`, silent regen/refused failures, `cap_s`, CLI errors, and
# `LOBOLE_SCRATCH`. Headless.
add_test(NAME stages_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/stages_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(stages_smoke PROPERTIES TIMEOUT 240 SKIP_RETURN_CODE 77)

# What a lobole.stages stage is keyed on (docs/scripting/sdk.md#what-a-stage-is-keyed-on):
# a module's syntax tree by the functions that ran, a JSON file by the
# values read, a code memo's keys handed on, and a project a stage wrote or
# opened by its content (damaged, both rerun). No app.
add_test(NAME stages_keys
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/stages_keys_test.py)
set_tests_properties(stages_keys PROPERTIES TIMEOUT 180)

# A script stage dies with its pipeline (docs/scripting/sdk.md#staged-pipelines):
# its build.py killed by its pid, the stage and the stage's own child are
# gone within seconds. No app.
add_test(NAME stages_parent
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/stages_parent_test.py)
set_tests_properties(stages_parent PROPERTIES TIMEOUT 120)

# An uncertain volume says so in the reply that reports it: with the
# integrator's halvings capped at zero (LOBOLE_TEST_INTEGRATE_HALVINGS), a
# body trimmed by intersection curves carries its uncertainty and a warning
# in mass_properties and compare_geometry
# (docs/inspect/README.md#the-face-by-face-integrator). Headless.
add_test(NAME mass_uncertainty_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/mass_uncertainty_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(mass_uncertainty_smoke PROPERTIES TIMEOUT 120)

# `fit: "reduce"` on add_feature and modify_feature stores the size that
# builds and says both in its own response
# (docs/modeling/README.md#reducing-on-the-call). Headless.
add_test(NAME fit_reduce_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/fit_reduce_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(fit_reduce_smoke PROPERTIES TIMEOUT 120)

# The modeling-workflow prompt's claims that nothing else pinned: a digest on
# set_variable and on a batch, set_rollback's intermediate state, get_state's
# selection (docs/scripting/mcp.md#the-workflow-prompt). Headless.
add_test(NAME workflow_claims_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/workflow_claims_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(workflow_claims_smoke PROPERTIES TIMEOUT 120)

# The direct edits on real STEP files (docs/modeling/README.md#direct-edit):
# every face of tests/fixtures/step's parts deleted alone and offset out and
# in at its derived default, each kept or refused naming a face with nothing
# changed -- never stored broken. Headless.
add_test(NAME direct_edit_step_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/direct_edit_step_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(direct_edit_step_smoke PROPERTIES TIMEOUT 300)

# add_constraint refuses a constraint that constrains nothing (repeats or
# contradicts the sketch), names what it runs into and changes nothing;
# `driven: true` adds a reference dimension that answers `measured`. Headless.
add_test(NAME sketch_constraint_refusal_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/sketch_constraint_refusal_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(sketch_constraint_refusal_smoke PROPERTIES TIMEOUT 120
                     LABELS "sketch")

# An edit that is saved but regenerates nothing (a tolerance, the units, a
# study, a configuration that is not active) reads unsaved in `ping.dirty`,
# the question the close prompt and autosave ask. Headless.
add_test(NAME unsaved_edits_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/unsaved_edits_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(unsaved_edits_smoke PROPERTIES TIMEOUT 120)

# A lossy open (docs/versioning/README.md#a-lossy-load): open_project reports
# what it dropped, and save_project back over it is refused until
# overwrite_lossy. Headless.
add_test(NAME lossy_open_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/lossy_open_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(lossy_open_smoke PROPERTIES TIMEOUT 120)

# A part holds at most kMaxPartFeatures: add_feature (and a batch) refuses
# past it, changing nothing, and a part at the limit saves and opens
# (docs/versioning/README.md#what-a-load-refuses). Headless.
add_test(NAME feature_limit_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/feature_limit_smoke.py
                 $<TARGET_FILE:designer>)
# asan_slow: it reads all 50 000 features ten times, 25 s a read under ASan;
# the limit's own code runs there in test_reader_cases.cpp.
set_tests_properties(feature_limit_smoke PROPERTIES LABELS asan_slow
                     TIMEOUT 180)

# V4 compare_geometry: boolean-diff metrics, golden-file compare, diff-solid
# export, occurrence compare. Headless.
add_test(NAME compare_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/compare_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(compare_smoke PROPERTIES TIMEOUT 120)

# V5 papercuts: set_camera eye, occurrence rotate, feature param docs,
# honest render_still assembly error. Headless.
add_test(NAME papercuts_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/papercuts_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(papercuts_smoke PROPERTIES TIMEOUT 120)

# What the FS EV dogfood worked around over the RPC: an assembly weighed by
# name, a mesh pair's distance, export_visual's unit and document, a
# verdict's default bound, set_material on a whole part, a mesh with no
# loads, the mirror flag in poses, why a motion run is stale. Headless.
add_test(NAME friction_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/friction_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(friction_smoke PROPERTIES TIMEOUT 120 SKIP_RETURN_CODE 77)

# Blind-spot suite: tests/blindspots/NN_*.py, one file per known agent
# mistake — the wrong pattern must be caught loudly, the right one works.
# Add a file per new trap; never delete one. Headless.
add_test(NAME blindspot_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/blindspot_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(blindspot_smoke PROPERTIES TIMEOUT 120)

# query_geometry: declarative element predicates + expected_count. Headless.
add_test(NAME query_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/query_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(query_smoke PROPERTIES TIMEOUT 120)

# Reference parts: whole parts built over the RPC against closed forms, a
# STEP round trip each, the known-failure ratchet and the generated page
# (docs/modeling/reference-parts.md). `tools/ctest -L reference`.
add_test(NAME reference_parts
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/reference_parts.py
                 $<TARGET_FILE:designer>)
set_tests_properties(reference_parts PROPERTIES TIMEOUT 300
                     LABELS reference)

# v54 appearance override: set_appearance, inheritance, persistence,
# clearing, validation, and the no-rebuild guarantee. Headless.
add_test(NAME appearance_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/appearance_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(appearance_smoke PROPERTIES TIMEOUT 120)

# v164 face appearance: set_appearance {element} by name, an upstream edit,
# a face a cut made, a stale name reported (not dropped), clear, undo,
# persistence. Headless.
add_test(NAME face_appearance_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/face_appearance_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(face_appearance_smoke PROPERTIES TIMEOUT 120)

# Variables C2 units: unit-suffixed expressions resolve, unit names reserved,
# v28 round-trip. Headless (no display).
add_test(NAME units_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/units_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(units_smoke PROPERTIES TIMEOUT 120)

# Interchange X2 visual export: glTF/OBJ/PLY of a part + assembly, material
# carry-through, instancing. Headless (no display).
# The path-traced still must reach the whole part: the ray far limit was a
# hard-coded 10000 in raygen.rgen, and that is a LENGTH — anything more than
# ten metres from the camera was invisible, so a 3 m dock (framed from ~11 m)
# rendered as pure backdrop and the app called it a successful save. Needs a
# GPU with ray tracing; skips (77) where there is none.
add_test(NAME render_still_reach_smoke
         COMMAND python3
                 ${CMAKE_CURRENT_SOURCE_DIR}/render_still_reach_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(render_still_reach_smoke PROPERTIES LABELS "gui;pygui"
                     TIMEOUT 300 SKIP_RETURN_CODE 77
                     RESOURCE_LOCK gpu)

# Glass is see-through in a still: a red block behind a pane shows red
# through `glass` and not through `steel` (docs/rendering/materials.md#glass).
add_test(NAME render_glass_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/render_glass_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(render_glass_smoke PROPERTIES LABELS "gui;pygui"
                     TIMEOUT 300 SKIP_RETURN_CODE 77
                     RESOURCE_LOCK gpu)

# The path tracer's energy, in an environment that is the same from every
# side (docs/rendering/still-render.md#light-between-surfaces).
add_test(NAME render_furnace_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/render_furnace_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(render_furnace_smoke PROPERTIES LABELS "gui;pygui"
                     TIMEOUT 300 SKIP_RETURN_CODE 77
                     RESOURCE_LOCK gpu)

# Light bouncing between surfaces: a box's floor, a red wall's tint, a
# sectioned cavity, and what `bounces` refuses.
add_test(NAME render_bounce_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/render_bounce_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(render_bounce_smoke PROPERTIES LABELS "gui;pygui"
                     TIMEOUT 300 SKIP_RETURN_CODE 77
                     RESOURCE_LOCK gpu)

# set_camera's fov_deg in a screenshot, a quick and a traced still, a
# sub-frame and a fit (docs/rendering/README.md#the-lens).
add_test(NAME render_lens_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/render_lens_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(render_lens_smoke PROPERTIES LABELS "gui;pygui"
                     TIMEOUT 300 SKIP_RETURN_CODE 77
                     RESOURCE_LOCK gpu)

# A traced still's linear light (`linear_path`) and tools/still-noise.py, which
# measures its noise (docs/rendering/still-render.md#measuring-noise).
add_test(NAME still_noise_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/still_noise_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(still_noise_smoke PROPERTIES LABELS "gui;pygui"
                     TIMEOUT 300 SKIP_RETURN_CODE 77
                     RESOURCE_LOCK gpu)

# Brushing and clear coat, in the viewport and in a traced still
# (docs/rendering/materials.md#finishes).
add_test(NAME render_finish_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/render_finish_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(render_finish_smoke PROPERTIES LABELS "gui;pygui"
                     TIMEOUT 300 SKIP_RETURN_CODE 77
                     RESOURCE_LOCK gpu)

# The outdoor sky behind and over a still: blue above the horizon, ground
# below, the sun reported, the refusals (docs/rendering/still-render.md#the-sky).
add_test(NAME render_sky_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/render_sky_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(render_sky_smoke PROPERTIES LABELS "gui;pygui"
                     TIMEOUT 300 SKIP_RETURN_CODE 77
                     RESOURCE_LOCK gpu)

# A car-sized wall from 20 and 40 m: a 0.1 mm film covers it, the ground at
# its foot is darker than open ground, and the open ground is clean
# (docs/rendering/README.md#depth).
add_test(NAME render_distance_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/render_distance_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(render_distance_smoke PROPERTIES LABELS "gui;pygui"
                     TIMEOUT 300 SKIP_RETURN_CODE 77
                     RESOURCE_LOCK gpu)

# An assembly tab's sync trims the tessellation cache like every other tab's
# (docs/rendering/README.md#the-tessellation-cache).
add_test(NAME tessellation_trim_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/tessellation_trim_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(tessellation_trim_smoke PROPERTIES
                     LABELS "gui;pygui" TIMEOUT 300 SKIP_RETURN_CODE 77
                     RESOURCE_LOCK gpu)

# A traced still keeps its scene's meshes and BLAS, building again only a
# changed mesh, and is byte for byte a fresh instance's still
# (docs/rendering/still-render.md#building-the-scene).
add_test(NAME render_kept_scene_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/render_kept_scene_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(render_kept_scene_smoke PROPERTIES LABELS "gui;pygui"
                     TIMEOUT 300 SKIP_RETURN_CODE 77
                     RESOURCE_LOCK gpu)

# A show-always underlay is in a quick still with no sketch in edit, and not
# without the flag (docs/sketching/README.md#reference-images-underlays). A
# renderer, not ray tracing.
add_test(NAME underlay_show_always_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/underlay_show_always_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(underlay_show_always_smoke PROPERTIES LABELS "gui;pygui"
                     TIMEOUT 300 SKIP_RETURN_CODE 77
                     RESOURCE_LOCK gpu)

# The frame watchdog: a stalled main thread is logged with its label and a
# symbolized stack, and the app carries on (docs/architecture.md#crashes-and-stalls).
add_test(NAME watchdog_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/watchdog_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(watchdog_smoke PROPERTIES TIMEOUT 120)

# What callers get refused is logged and counted, by method and kind alone
# (docs/scripting/rpc.md#what-gets-refused).
add_test(NAME refusal_log_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/refusal_log_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(refusal_log_smoke PROPERTIES TIMEOUT 120)

# A crash leaves a report the next start collects: a real SIGSEGV, a kill -9,
# a clean quit and an uncaught exception, in a scratch state dir
# (docs/architecture.md#crashes-and-stalls).
add_test(NAME crash_report_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/crash_report_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(crash_report_smoke PROPERTIES TIMEOUT 120)

# Two instances on one state directory: one's autosave and save leave the
# other's unsaved recovery copy alone
# (docs/versioning/README.md#autosave-and-recovery).
add_test(NAME autosave_instances_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/autosave_instances_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(autosave_instances_smoke PROPERTIES TIMEOUT 120)

# A headless instance autosaves only when told to (--autosave): its sidecars
# beside the projects a script built were offered to the person
# (docs/versioning/README.md#autosave-and-recovery).
add_test(NAME autosave_headless_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/autosave_headless_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(autosave_headless_smoke PROPERTIES TIMEOUT 120)

# A start that cannot draw says why and exits 3; the device ladder, a missing
# renderer, LOBOLE_RENDERER=software, and safe mode after two early crashes
# (docs/architecture.md#when-the-renderer-cannot-start). The windowed half
# needs the display tools/xvfb-exec.sh gives, hence pygui.
add_test(NAME startup_failure_smoke
         COMMAND ${XVFB_EXEC} python3
                 ${CMAKE_CURRENT_SOURCE_DIR}/startup_failure_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(startup_failure_smoke PROPERTIES LABELS "gui;pygui"
                     TIMEOUT 300 SKIP_RETURN_CODE 77
                     RESOURCE_LOCK gpu)

# The backstop: a lost device a rebuild cannot save (a second loss within 60 s
# of a rebuild, or LOBOLE_FAULT=rebuild) is a state: the work autosaved at
# once, a report, every drawing method refused as device_lost, the rest
# answering, and Restart (docs/rendering/README.md#a-lost-device), windowed
# and --headless.
# A stop with never-saved work offers it back at the next windowed start,
# and opening it comes up untitled and dirty
# (docs/versioning/README.md#a-stop-offers-unsaved-work-back). Stopped with
# the unsaved-changes prompt up: the prompt does not hold the stop. The windowed
# app needs the display tools/xvfb-exec.sh gives, hence pygui.
add_test(NAME unsaved_work_smoke
         COMMAND ${XVFB_EXEC} python3
                 ${CMAKE_CURRENT_SOURCE_DIR}/unsaved_work_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(unsaved_work_smoke PROPERTIES LABELS "gui;pygui"
                     TIMEOUT 300 SKIP_RETURN_CODE 77)

# A Wayland window that is not on screen keeps serving
# (docs/rendering/frame-pacing.md#a-window-that-is-not-shown), on a headless
# sway of its own rather than Xvfb (of xvfb-exec it takes only the GPU lock);
# skips without sway.
add_test(NAME hidden_window_smoke
         COMMAND ${CMAKE_COMMAND} -E env LOBOLE_NO_XVFB=1 ${XVFB_EXEC} python3 ${CMAKE_CURRENT_SOURCE_DIR}/hidden_window_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(hidden_window_smoke PROPERTIES LABELS "gui;pygui"
                     TIMEOUT 300 SKIP_RETURN_CODE 77
                     RESOURCE_LOCK gpu)

# A text field clicked over RPC keeps the focus for the next call: type, see
# the completion, take it, commit (docs/ui/README.md#typing-from-a-script),
# in a hidden and in a visible window.
add_test(NAME ui_typing_smoke
         COMMAND ${XVFB_EXEC} python3
                 ${CMAKE_CURRENT_SOURCE_DIR}/ui_typing_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(ui_typing_smoke PROPERTIES LABELS "gui;pygui"
                     TIMEOUT 300 SKIP_RETURN_CODE 77)

# A reference Frame picked in the assembly viewport is reported by
# get_state as a `ref_frame` item carrying the Frame's feature id, and that id
# is the one modify_feature edits (docs/variables/README.md). The pick needs
# the windowed app, hence pygui.
add_test(NAME ref_frame_pick_smoke
         COMMAND ${XVFB_EXEC} python3
                 ${CMAKE_CURRENT_SOURCE_DIR}/ref_frame_pick_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(ref_frame_pick_smoke PROPERTIES LABELS "gui;pygui"
                     TIMEOUT 300)

# A call arriving while routes solve off the frame waits parked, and the
# frame goes on (docs/assemblies/routing.md#solving-off-the-frame): windowed,
# since only a person's open leaves the routes to a job.
add_test(NAME route_wait_smoke
         COMMAND ${XVFB_EXEC} python3
                 ${CMAKE_CURRENT_SOURCE_DIR}/route_wait_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(route_wait_smoke PROPERTIES LABELS "gui;pygui;route"
                     TIMEOUT 300)

add_test(NAME device_loss_smoke
         COMMAND ${XVFB_EXEC} python3
                 ${CMAKE_CURRENT_SOURCE_DIR}/device_loss_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(device_loss_smoke PROPERTIES LABELS "gui;pygui"
                     TIMEOUT 300 SKIP_RETURN_CODE 77 RESOURCE_LOCK gpu)

# A lost device is rebuilt in place and the session goes on: screenshot,
# select_face and a quick still answer on the new device, ping counts the
# rebuild, and set_settings {gpu_device} answers with where it landed
# (docs/rendering/README.md#rebuilding-the-device). The --headless half
# carries no gui label, so the headless and sanitized suites run it; it skips
# (77) without a Vulkan device, like offscreen_smoke.
add_test(NAME device_rebuild_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/device_rebuild_smoke.py
                 $<TARGET_FILE:designer> headless)
set_tests_properties(device_rebuild_smoke PROPERTIES TIMEOUT 300
                     SKIP_RETURN_CODE 77 RESOURCE_LOCK gpu)
add_test(NAME device_rebuild_windowed_smoke
         COMMAND ${XVFB_EXEC} python3
                 ${CMAKE_CURRENT_SOURCE_DIR}/device_rebuild_smoke.py
                 $<TARGET_FILE:designer> windowed)
set_tests_properties(device_rebuild_windowed_smoke PROPERTIES
                     LABELS "gui;pygui" TIMEOUT 300)

# An app a test launched dies with the test, SIGKILL included: smoke_app arms
# LOBOLE_EXIT_WITH_PARENT for every launch (src/app/ParentWatch.h).
add_test(NAME exit_with_parent_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/exit_with_parent_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(exit_with_parent_smoke PROPERTIES TIMEOUT 90)

# The performance harness itself works: it launches, runs two cut-down
# workloads, records, compares and refuses (docs/performance/README.md). It
# asserts no duration, and writes nothing of the user's.
add_test(NAME bench_harness_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/bench_harness_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(bench_harness_smoke PROPERTIES LABELS bench TIMEOUT 300
                     SKIP_RETURN_CODE 77)

# The quick still: the raster renderers into an image of exactly W x H, path
# parameters refused, the viewport left as it was
# (docs/rendering/still-render.md#quick-mode). A renderer, not ray tracing.
add_test(NAME render_quick_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/render_quick_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(render_quick_smoke PROPERTIES LABELS "gui;pygui"
                     TIMEOUT 300 SKIP_RETURN_CODE 77
                     RESOURCE_LOCK gpu)

# Motion blur: one still of a shutter's worth of poses, quick and (with ray
# tracing) traced, the document left alone, the bad ones refused
# (docs/rendering/still-render.md#motion-blur).
add_test(NAME render_blur_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/render_blur_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(render_blur_smoke PROPERTIES LABELS "gui;pygui"
                     TIMEOUT 300 SKIP_RETURN_CODE 77
                     RESOURCE_LOCK gpu)

# A motion study filmed (docs/assemblies/README.md#motion-video): png frames,
# and gif/mp4/webm through ffmpeg read back by ffprobe; the refusals,
# including a PATH without ffmpeg; the pose put back; an async cancel. A
# renderer, not ray tracing. Skips (77) the encoded formats when the machine
# has no ffmpeg — shell.nix installs it, so a nix build never skips.
# A drawing request waits for its projection off the frame: parked, in a
# batch, cancelled, async (docs/drawings/README.md#requests-that-wait).
# --headless with no renderer: a drawing's projection needs none.
add_test(NAME drawing_parked_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/drawing_parked_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(drawing_parked_smoke PROPERTIES LABELS "gui;pygui"
                     TIMEOUT 300 SKIP_RETURN_CODE 77)

add_test(NAME motion_video_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/motion_video_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(motion_video_smoke PROPERTIES LABELS "gui;pygui"
                     TIMEOUT 300 SKIP_RETURN_CODE 77
                     RESOURCE_LOCK gpu)

# An assembly sequence filmed (docs/assemblies/README.md
# #playing-and-filming-a-sequence): the parts appear in order and travel
# home along their paths; a sequence that does not check is refused.
add_test(NAME assembly_video_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/assembly_video_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(assembly_video_smoke PROPERTIES LABELS "gui;pygui"
                     TIMEOUT 300 SKIP_RETURN_CODE 77
                     RESOURCE_LOCK gpu)

add_test(NAME visual_export_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/visual_export_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(visual_export_smoke PROPERTIES TIMEOUT 120)

# `describe`'s parameter schema matches the keys each handler actually reads.
# Source-only (no app, no GPU, no display) — RpcParams knows a method's exact
# vocabulary but only at runtime, after the handler has run, so the schema is
# declared in MethodDoc and this keeps it honest in both directions.
# flake.nix pins the submodules a second time, as flake inputs; this keeps
# the two copies on the same commits.
add_test(NAME flake_submodules_gate
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/flake_submodules_gate.py)
set_tests_properties(flake_submodules_gate PROPERTIES TIMEOUT 30)

add_test(NAME rpc_params_gate
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/rpc_params_gate.py)
set_tests_properties(rpc_params_gate PROPERTIES TIMEOUT 60)
# Every RPC row carries a typed request, or is on the gate's short list of
# free-form ones with a reason (docs/scripting/rpc.md#typed-contracts).
add_test(NAME rpc_typed_requests_gate
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/rpc_typed_requests_gate.py)
set_tests_properties(rpc_typed_requests_gate PROPERTIES TIMEOUT 60)

add_test(NAME rpc_returns_gate
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/rpc_returns_gate.py)
set_tests_properties(rpc_returns_gate PROPERTIES TIMEOUT 60)
# ReadOnly and BuildAware are earned: a read that changes nothing, an answer
# honest while heavy features build (docs/ui/long-operations.md
# #calls-while-features-build).
add_test(NAME rpc_flags_gate
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/rpc_flags_gate.py)
set_tests_properties(rpc_flags_gate PROPERTIES TIMEOUT 60)

# A struct-backed row's handler answers its struct (remote::Answer), no row
# goes back to a string, and open data is listed with why
# (docs/scripting/rpc.md#an-answer-is-a-struct).
add_test(NAME rpc_results_gate
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/rpc_results_gate.py)
set_tests_properties(rpc_results_gate PROPERTIES TIMEOUT 60)
# A misspelt result field, or a required one left out, does not build
# (docs/scripting/rpc.md#an-answer-is-a-struct).
add_test(NAME rpc_results_compile_gate
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/rpc_results_compile_gate.py
                 ${CMAKE_CXX_COMPILER}
                 "$<TARGET_PROPERTY:nlohmann_json::nlohmann_json,INTERFACE_INCLUDE_DIRECTORIES>")
set_tests_properties(rpc_results_compile_gate PROPERTIES TIMEOUT 120)

# A handler that answers `regen` answers `digest` beside it, so the workflow
# prompt's "every mutating call returns a digest" stays true of a new one.
# Reads the source; no app.
add_test(NAME rpc_digest_gate
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/rpc_digest_gate.py)
set_tests_properties(rpc_digest_gate PROPERTIES TIMEOUT 60)

add_test(NAME rpc_names_gate
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/rpc_names_gate.py)
set_tests_properties(rpc_names_gate PROPERTIES TIMEOUT 60)

# The committed icon font is what its script draws (docs/ui/README.md#icons).
add_test(NAME icon_font_gate
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/icon_font_gate.py)
set_tests_properties(icon_font_gate PROPERTIES TIMEOUT 30)

# ...and that a dimensional one says what UNIT it is in. Same source-only
# scan, same MethodDoc rows, different question: every angle bug this project
# has shipped was a number crossing the JSON boundary with nothing but its
# name to say whether it was degrees or radians, millimetres or inches.
add_test(NAME rpc_units_gate
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/rpc_units_gate.py)
set_tests_properties(rpc_units_gate PROPERTIES TIMEOUT 60)

# A method whose effect a batch's rollback cannot undo -- a tab it creates or
# switches to, an edit no undo history holds -- is kept out of a batch: its
# row says NotInBatch, or the dispatcher refuses the parameters that do it
# (docs/scripting/rpc.md#batch). Read from what the handlers call, and
# checked against a planted handler every run.
add_test(NAME batch_rollback_gate
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/batch_rollback_gate.py)
set_tests_properties(batch_rollback_gate PROPERTIES TIMEOUT 60)

# The RPC surface against its last published snapshot (api/rpc-surface.json):
# a method or parameter that goes away needs kApiVersion raised once the
# surface is released, and the snapshot refreshed either way, so a caller
# written against one api_version keeps working while it stands.
add_test(NAME api_surface_gate
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/api_surface_gate.py)
set_tests_properties(api_surface_gate PROPERTIES TIMEOUT 60)

# A format bump on a branch is written as a placeholder and numbered when it
# lands (docs/versioning/format.md#a-bump-takes-its-number-when-it-lands): the
# header's arithmetic, the pending rows, the goldens' names against their
# "version", and no placeholder beyond what is pending. CI adds --landed on
# main, where nothing may be pending.
add_test(NAME format_version_gate
         COMMAND python3 ${CMAKE_SOURCE_DIR}/tools/format-version.py check)
set_tests_properties(format_version_gate PROPERTIES TIMEOUT 30
                     SKIP_RETURN_CODE 77)
# The numbering commit formats the C/C++ lines it numbered, so the
# pre-commit hook passes it and a landing does not stop there.
add_test(NAME format_version_land_selftest
         COMMAND python3 ${CMAKE_SOURCE_DIR}/tools/format_version_selftest.py)
set_tests_properties(format_version_land_selftest PROPERTIES TIMEOUT 60
                     SKIP_RETURN_CODE 77)
# tools/plans-tui.py matches a worktree's branch to its plan by alias; an
# alias whose plan was deleted when its work landed matches nothing. A
# convention, so the docs-only change that deletes a plan runs it.
add_test(NAME plans_tui_aliases
         COMMAND python3 ${CMAKE_SOURCE_DIR}/tools/plans-tui.py --check-aliases)
set_tests_properties(plans_tui_aliases PROPERTIES LABELS convention TIMEOUT 30)
# A worktree's passing suite stands for main's tree after the pick only where
# their difference cannot reach it (docs/ui/testing.md#what-a-merge-runs).
add_test(NAME merge_reuse_selftest
         COMMAND python3 ${CMAKE_SOURCE_DIR}/tools/merge_reuse_selftest.py)
set_tests_properties(merge_reuse_selftest PROPERTIES TIMEOUT 60)

# The LGPL-family dependencies are linked as SEPARATE SHARED OBJECTS, which is
# the whole reason this project's own licence stays a choice: LGPL-2.1 s6 lets
# us combine and license on our terms only while a recipient can relink the
# library. One word turns SHARED into STATIC and nothing else changes -- the
# build succeeds, this suite passes, every render is identical -- and the
# promise THIRD_PARTY.md makes is void in binaries already shipped. Reads
# DT_NEEDED out of the linked binary rather than grepping the build files, and
# fails on a dependency no THIRD_PARTY.md row covers. It demands only what this
# build was configured with -- each optional component's HAVE_* result is
# passed below, so a stock-Ubuntu build without Netgen is not asked to link it.
# Skips (77) on a non-ELF build; Windows import tables are not read yet.
add_test(NAME linkage_gate
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/linkage_gate.py
                 $<TARGET_FILE:designer>
                 HAVE_PLANEGCS=$<BOOL:${HAVE_PLANEGCS}>
                 HAVE_CAM_ADAPTIVE=$<BOOL:${HAVE_CAM_ADAPTIVE}>
                 HAVE_NETGEN=$<BOOL:${HAVE_NETGEN}>
                 OPENCASCADE_FOUND=$<BOOL:${OPENCASCADE_FOUND}>)
set_tests_properties(linkage_gate PROPERTIES TIMEOUT 60 SKIP_RETURN_CODE 77)

# Every authored source file says what it is licensed as. The top-level
# LICENSE is what makes the licence valid, so this is not correctness -- it is
# the two places a missing notice costs something: packagers (Debian, Fedora,
# Flathub) check for SPDX identifiers and file bugs when they are absent, and a
# file with no notice is one whose licence someone copying a function out of it
# has to guess. Not `reuse lint`, which requires LICENSES/ to be named by SPDX
# identifier; ours is a distribution bundle named by component and referenced
# by filename from THIRD_PARTY.md (spdx_gate.py says what is exempt).
add_test(NAME spdx_gate
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/spdx_gate.py)
set_tests_properties(spdx_gate PROPERTIES TIMEOUT 60)

# Assemblies A4 exploded views: RPCs, pure-view-state contract, persistence.
add_test(NAME exploded_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/exploded_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(exploded_smoke PROPERTIES TIMEOUT 120)

# Assemblies A4 BOM: grouped rows, mass taint, CSV export. Headless.
add_test(NAME bom_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/bom_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(bom_smoke PROPERTIES TIMEOUT 120)

# Mirrored occurrences: mirror_of, the BOM's pair, refusals, STEP products,
# the drawing note (docs/assemblies/README.md#mirrored-occurrences). Headless.
add_test(NAME mirror_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/mirror_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(mirror_smoke PROPERTIES TIMEOUT 120)

# Weld notes on a drawing: the joint's weld, layout_weld_notes, following the
# joint, hiding and showing one, a view that cannot see the toe
# (docs/drawings/README.md#weld-notes). Headless.
add_test(NAME weld_notes_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/weld_notes_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(weld_notes_smoke PROPERTIES TIMEOUT 120)

# Part sources: the BOM's source columns, check_sources, the refusals, a
# catalogue mass, the sourced requirement, undo
# (docs/assemblies/README.md#part-sources). Headless.
add_test(NAME part_sources_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/part_sources_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(part_sources_smoke PROPERTIES TIMEOUT 120)

# A body's mass override: the RPC, mass_properties' mass_source and
# overridden, the assembly centre of mass, the BOM, refusals and undo
# (docs/inspect/README.md#mass-overrides).
add_test(NAME mass_override_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/mass_override_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(mass_override_smoke PROPERTIES TIMEOUT 120)

# A design's mass budget: the part mass (from its source too), basis and
# by_source, mass items, mass groups and budgets on them; refusals and undo
# of each verb (docs/inspect/README.md#a-parts-mass,
# docs/assemblies/README.md#mass-items,
# docs/assemblies/README.md#mass-groups,
# docs/requirements/README.md#mass-budgets).
add_test(NAME mass_budget_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/mass_budget_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(mass_budget_smoke PROPERTIES TIMEOUT 120)

# FEM stress study: fix + load a steel bar, solve, iterate (S3-style loop).
# Needs meshing; self-skips (77) at runtime on a build without Netgen.
add_test(NAME fem_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/fem_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(fem_smoke PROPERTIES TIMEOUT 180 SKIP_RETURN_CODE 77)

# A run refused on memory is a skip, never a failure
# (docs/ui/testing.md#a-run-refused-on-memory): the roller case and
# fem_smoke with the guards' reading forced to 1 MB each skip, saying why --
# and pass here only by saying it; a case whose ceiling the model outgrew
# fails, naming its estimate. Catch wraps its messages at 80 columns, so a
# phrase may break anywhere.
if(HAVE_NETGEN) # without a mesher neither case is compiled
add_test(NAME fem_case_refused_on_memory
         COMMAND designer_tests "a half bar on a roller is the whole bar")
set_tests_properties(fem_case_refused_on_memory PROPERTIES TIMEOUT 120
                     LABELS "fem;memory"
                     ENVIRONMENT "LOBOLE_AVAILABLE_MEMORY_MB=1"
                     PASS_REGULAR_EXPRESSION "SKIPPED:[^\n]*\n[^\n]*\n +refused[\n ]+on[\n ]+memory")
add_test(NAME fem_case_grew_on_memory
         COMMAND designer_tests "a case whose model outgrew its ceiling fails when refused")
set_tests_properties(fem_case_grew_on_memory PROPERTIES TIMEOUT 120
                     LABELS "fem;memory"
                     ENVIRONMENT "LOBOLE_AVAILABLE_MEMORY_MB=1"
                     PASS_REGULAR_EXPRESSION "FAILED:[^\n]*\n[^\n]*\n +refused[\n ]+on[\n ]+memory,[\n ]+and[\n ]+its[\n ]+estimate[^:]*:[\n ]+the[\n ]+model[\n ]+grew")
endif()
add_test(NAME memory_refusal_judge
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/memory_refusal_judge_test.py)
set_tests_properties(memory_refusal_judge PROPERTIES TIMEOUT 30
                     LABELS "fem;memory")
add_test(NAME fem_smoke_refused_on_memory
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/fem_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(fem_smoke_refused_on_memory PROPERTIES TIMEOUT 180
                     LABELS "fem;memory"
                     ENVIRONMENT "LOBOLE_AVAILABLE_MEMORY_MB=1"
                     PASS_REGULAR_EXPRESSION "fem_smoke: skipped, refused on memory")

# A screw's preload as a load on an assembly study over the wire: add_load
# type preload, its refusals, study_results' bolts and check_fasteners off
# the study (docs/simulation/README.md#bolt-preload).
add_test(NAME bolt_preload_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/bolt_preload_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(bolt_preload_smoke PROPERTIES LABELS fem TIMEOUT 180
                     SKIP_RETURN_CODE 77)

# The mesh step, the study check, the result fields and the VTU export over
# the RPCs (docs/simulation/README.md#the-mesh-you-look-at, #checking-a-study,
# #results-display, #vtu-export): the kept mesh and its report, three planted
# problems in one check_study reply, the totals cancelling, each field and
# its refusals, the export and its refusal on a reopened result. Headless;
# self-skips (77) without Netgen.
add_test(NAME sim_mesh_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/sim_mesh_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(sim_mesh_smoke PROPERTIES TIMEOUT 300
                     SKIP_RETURN_CODE 77)
# ...and the pictures: element edges, the quality colours, a section made of
# whole elements, the over colour under a range clamp and the markers, each
# read off a screenshot's pixels. --headless: a real renderer, no window.
# Self-skips (77) without a Vulkan device, Netgen or pillow.
add_test(NAME sim_view_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/sim_view_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(sim_view_smoke PROPERTIES LABELS "gui;pygui" TIMEOUT 300
                     SKIP_RETURN_CODE 77 RESOURCE_LOCK gpu)

# The worker-thread half of the same surface, split out 2026-08-25: it is the
# slow one (it solves, then polls), so a failure here names the async contract
# rather than taking the CRUD/staleness contract down with it.
add_test(NAME fem_async_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/fem_async_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(fem_async_smoke PROPERTIES TIMEOUT 300 SKIP_RETURN_CODE 77)

# A static study solved on CalculiX, over the RPCs alone
# (docs/simulation/README.md#calculix): the solver named, the residual and
# the agreement reported, the receipt's oracle, an exported deck ccx runs.
# Self-skips (77) without Netgen or without a ccx `ping` can find.
add_test(NAME calculix_static_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/calculix_static_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(calculix_static_smoke PROPERTIES TIMEOUT 300
                     SKIP_RETURN_CODE 77)

# A buckling study over the RPCs alone (docs/simulation/README.md#buckling):
# a column built, studied and required not to buckle; the factor against
# Euler's, the governing factor, the receipt, the requirement unchecked then
# checked. Self-skips (77) without Netgen.
add_test(NAME buckling_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/buckling_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(buckling_smoke PROPERTIES TIMEOUT 300
                     SKIP_RETURN_CODE 77)

# A thermal study over the RPCs alone (docs/simulation/README.md#thermal):
# a PLA block's peak and margin, a temperature_margin requirement unchecked
# then checked, a static study under its temperature, the field displayed,
# and with ccx the study on CalculiX and its exported heat deck. Self-skips
# (77) without Netgen; its CalculiX half without ccx.
add_test(NAME thermal_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/thermal_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(thermal_smoke PROPERTIES TIMEOUT 300
                     SKIP_RETURN_CODE 77)

# A study's own material over the wire (docs/simulation/README.md
# #a-study-states-its-own-material): add_study/set_study/list_studies, a
# solve that reads it, staleness, undo, null and every refusal. Self-skips
# (77) without Netgen.
add_test(NAME study_material_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/study_material_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(study_material_smoke PROPERTIES TIMEOUT 120
                     SKIP_RETURN_CODE 77)

# The geometry step over the RPCs alone (docs/simulation/README.md
# #the-geometry-step): the check names a plate's fastener holes, suppressing
# them meshes fewer elements and refuses a load on a bore, the symmetry plane
# solves half and answers the whole, every refusal changes nothing.
# Self-skips (77) without Netgen.
add_test(NAME sim_geometry_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/sim_geometry_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(sim_geometry_smoke PROPERTIES TIMEOUT 180
                     SKIP_RETURN_CODE 77)

# Shell studies over the RPCs alone (docs/simulation/README.md
# #shell-studies): a sheet-metal bracket as shells against the same study as
# tet10 solids, what the model leaves out, a reopen, and the refusals.
# Self-skips (77) without Netgen.
add_test(NAME shell_study_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/shell_study_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(shell_study_smoke PROPERTIES TIMEOUT 300
                     SKIP_RETURN_CODE 77)

# A bearing load, a free-free modal study and a full result over the RPCs
# alone (docs/simulation/README.md#bearing-loads, #free-free-modes,
# #a-full-result): the clamp answers the bearing force, six rigid modes hold
# the whole mass, and a full result sampled inside answers the same after
# the project is saved, the app closed and a new one opens it. Every
# refusal changes nothing. Self-skips (77) without Netgen.
add_test(NAME sim_loads_results_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/sim_loads_results_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(sim_loads_results_smoke PROPERTIES TIMEOUT 240
                     SKIP_RETURN_CODE 77)

# Loads read from an assembly's reaction cases
# (docs/simulation/README.md#a-load-from-a-reaction-case): a solid and a beam
# study loaded by a mate's reaction against the same wrench by hand, stale
# when the case moves, load cases per reaction case, a spread load and the
# mate_reaction requirement.
add_test(NAME reaction_loads_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/reaction_loads_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(reaction_loads_smoke PROPERTIES TIMEOUT 240
                     SKIP_RETURN_CODE 77)

# A nonlinear static study over the RPCs alone
# (docs/simulation/README.md#nonlinear-static): large deformation with its
# deck and progress, a column's snap-through peak below its linear factor,
# the receipt, the refusals. Self-skips (77) without Netgen or ccx.
add_test(NAME nonlinear_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/nonlinear_smoke.py
                 $<TARGET_FILE:designer>)
# Fifty seconds of CalculiX: `heavy_fem` keeps it out of the fast lane and
# runs it in a merge whose branch touches the FEM
# (docs/ui/testing.md#the-area-suites).
set_tests_properties(nonlinear_smoke PROPERTIES TIMEOUT 300
                     SKIP_RETURN_CODE 77 LABELS heavy_fem)

# Async topology optimization over JSON-RPC (TO2): start a run, poll
# study_status to completion, cancel a second run.
add_test(NAME topo_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/topo_smoke.py
                 $<TARGET_FILE:designer>)
# topo runs the in-app GPU solver when a device is present: same lock as the
# femgpu cases so it never contends with them under `ctest -j`.
set_tests_properties(topo_smoke PROPERTIES TIMEOUT 240 SKIP_RETURN_CODE 77
                     RESOURCE_LOCK gpu)

# Topology you can build from
# (docs/topopt/README.md#topology-you-can-build-from): load cases, a keep-out, the connectivity report, check_topology, a
# case through probe_study and the display, and split_for_printing.
add_test(NAME topo_build_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/topo_build_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(topo_build_smoke PROPERTIES LABELS slow TIMEOUT 240
                     SKIP_RETURN_CODE 77 RESOURCE_LOCK gpu)

# Records a session and replays it into a fresh headless instance (S4).
add_test(NAME replay_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/replay_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(replay_smoke PROPERTIES TIMEOUT 300)

# Every module of the lobole package has to at least COMPILE, in every run
# and in CI. mcp_smoke below is gui-labeled (it needs a live app and the
# python mcp SDK), so a plain syntax error in the MCP server shipped
# undetected for four days in August 2026 — nothing on the default path ever
# imported the file. This costs milliseconds and needs neither a display nor
# the SDK. It compiles in memory and writes nothing: `py_compile` writes
# __pycache__ next to the source, which fails against a read-only checkout
# (tools/ci-local.sh mounts one), and a `mcp.pyc` written into this
# directory was imported as the `mcp` SDK by every test run from here.
add_test(NAME python_package_compiles
         COMMAND python3 -c
                 "import glob,os,sys; [compile(open(f).read(), f, 'exec') for f in glob.glob(os.path.join(sys.argv[1], '**', '*.py'), recursive=True)]"
                 ${CMAKE_SOURCE_DIR}/python/lobole)
set_tests_properties(python_package_compiles PROPERTIES TIMEOUT 60)

# The server's hand-written format prose (FEATURE_FORMATS, MATERIAL_SLUGS)
# against the app's `describe`, HEADLESS. mcp_smoke has the same check, but
# it is gui-labelled (a hidden window), and a feature type added without a
# row stayed red there for two days in September 2026 with nothing on the
# default path to say so. This needs no display, no GPU and no mcp SDK.
# It also holds every agent-facing text to the method tables
# (tests/agent_prose.py) and lints the published schemas' portability.
add_test(NAME mcp_formats_gate
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/mcp_formats_gate.py
                 $<TARGET_FILE:designer>)
set_tests_properties(mcp_formats_gate PROPERTIES TIMEOUT 120)

# The MCP answers' rounding (_short) on fixed cases, and through a real
# stdio session that it shortens a mass_properties answer without changing
# a number past six figures, and that a feature or an occurrence transform
# read through the tools and sent back unedited moves nothing. HEADLESS;
# the transport half skips without the mcp SDK.
add_test(NAME mcp_short_gate
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/mcp_short_gate.py
                 $<TARGET_FILE:designer>)
set_tests_properties(mcp_short_gate PROPERTIES TIMEOUT 120)

# A failed transport says what is safe, and nothing is sent twice: a
# timeout, a loss mid-call and a stale socket, against a stand-in server
# that counts what it is sent (docs/scripting/sdk.md#errors). No app.
# The worked examples help() hands an agent build what they state, before
# and after their change, and so does the SDK page's first block
# (docs/scripting/mcp.md#worked-examples). Headless.
add_test(NAME agent_examples_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/agent_examples_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(agent_examples_smoke PROPERTIES TIMEOUT 180)

add_test(NAME client_transport_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/client_transport_smoke.py)
set_tests_properties(client_transport_smoke PROPERTIES TIMEOUT 60)

# generators/*.py are parts written as programs (a spur gear first); this
# runs one against a headless app and checks the part by numbers. It is the
# standing answer to "do we need scripted features for X" — so it stays on
# the default path.
# The watch generator (generators/watch/README.md): every part on
# its receipt, every occurrence placed by a mate, the going train and motion
# works keeping time EXACTLY, and the declared clearances holding.
add_test(NAME watch_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/watch_smoke.py
                 $<TARGET_FILE:designer>)
# 73 s: the whole watch generator. It set the headless suite's floor and kept
# tools/test-fast.sh from its figure, so it is `slow` (docs/architecture.md#the-development-loop).
# Under ASan it runs past its 300 s even alone, so a sanitized run leaves it
# out. Not on one core: 168 s of CPU in 92 s alone here, 200 s in 124 s on
# stock Ubuntu 26.04's kernel, so PROCESSORS gives it that room among the
# suite's opening FEM cases; counted as one, it ran past 300 s there while
# a lane beside it compiled. The timeout is a hang guard.
set_tests_properties(watch_smoke PROPERTIES LABELS "slow;asan_slow" TIMEOUT 300
                     PROCESSORS 2)

add_test(NAME generators_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/generators_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(generators_smoke PROPERTIES LABELS slow TIMEOUT 300)

# The big generators as tests (generators/README.md#the-big-generators-as-tests):
# each one's cheapest checking stage from nothing, against its own instance.
# Minutes each, and a GPU for the ones that render, so they run only when asked
# for: CONFIGURATIONS keeps every plain ctest -- the headless suite, CI, the
# nix sandbox's check -- from seeing them at all, and
#   ctest -C generators -L generators
# runs them (tools/merge-branch.sh --full does, after the headless suite).
# They are `slow` too, for anything that does pass -C generators.
# One test per generators/<name>/test.json, which holds its budget (about
# twice the run measured alone, for a loaded machine) beside its command:
# the TIMEOUT is the budget plus a minute, since the script kills its
# generator at the budget and says so, which a ctest kill would not. A new
# file is seen at the next build (CONFIGURE_DEPENDS).
file(GLOB gen_tests CONFIGURE_DEPENDS
     ${CMAKE_SOURCE_DIR}/generators/*/test.json)
foreach(gen_test ${gen_tests})
  get_filename_component(gen_dir ${gen_test} DIRECTORY)
  get_filename_component(gen ${gen_dir} NAME)
  file(READ ${gen_test} gen_json)
  string(JSON budget ERROR_VARIABLE gen_error GET "${gen_json}" budget_s)
  if(gen_error OR NOT budget MATCHES "^[1-9][0-9]*$")
    message(FATAL_ERROR "${gen_test}: budget_s is not a whole number of "
                        "seconds over 0 (${gen_error}${budget})")
  endif()
  math(EXPR gen_timeout "${budget} + 60")
  add_test(NAME generator_${gen} CONFIGURATIONS generators
           COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/generator_runs.py
                   $<TARGET_FILE:designer> ${gen} ${budget})
  # The app checks its own answers (docs/scripting/rpc.md#the-server-checks-its-answers):
  # a generator calls more of the surface than any smoke.
  set_tests_properties(generator_${gen} PROPERTIES
                       LABELS "generators;slow" TIMEOUT ${gen_timeout}
                       ENVIRONMENT "LOBOLE_STRICT_RETURNS=1")
  # One that renders starts its renderer at launch: it holds the device, and
  # skips (77) where there is none (tests/smoke_app.py, renders=True).
  string(JSON gen_renders ERROR_VARIABLE gen_error GET "${gen_json}" renders)
  if(gen_renders STREQUAL "ON")
    set_tests_properties(generator_${gen} PROPERTIES RESOURCE_LOCK gpu
                         SKIP_RETURN_CODE 77)
  endif()
endforeach()

# The FEM reference cases (docs/simulation/README.md#reference-cases):
# published benchmarks and closed forms, each through the RPC, in-house and
# on CalculiX. Minutes, so like the big generators they run only when asked
# for, under a configuration of their own:
#   tools/ctest -C fem_reference -L fem_reference
# (tools/merge-branch.sh --full when FEM code changed, and --release). The
# run fails a miss, a known failure that passes, and a committed page
# (docs/simulation/reference-cases.md) that is not this run's; the planted
# run fails unless a wrong Gauss weight is caught by the cases that say
# they catch one. The table's own consistency is cheap and in the headless
# suite.
add_test(NAME fem_reference CONFIGURATIONS fem_reference
         COMMAND python3 ${CMAKE_SOURCE_DIR}/tools/fem_reference.py run
                 --binary $<TARGET_FILE:designer> --check-page)
set_tests_properties(fem_reference PROPERTIES
                     LABELS "fem_reference;slow" TIMEOUT 2400)
add_test(NAME fem_reference_planted CONFIGURATIONS fem_reference
         COMMAND python3 ${CMAKE_SOURCE_DIR}/tools/fem_reference.py run
                 --planted --no-ccx --binary $<TARGET_FILE:designer>)
set_tests_properties(fem_reference_planted PROPERTIES
                     LABELS "fem_reference;slow" TIMEOUT 900)
add_test(NAME fem_reference_table
         COMMAND python3 ${CMAKE_SOURCE_DIR}/tools/fem_reference.py check)
# The accepted runs judged with a planted drift, another solver and a miss.
add_test(NAME fem_reference_selftest
         COMMAND python3 ${CMAKE_SOURCE_DIR}/tools/fem_reference.py check
                 --self-test)
set_tests_properties(fem_reference_selftest PROPERTIES TIMEOUT 60)

# NIST's STEP files (docs/interchange/README.md#the-step-corpus-as-a-test),
# each read, graded and sent round through export_step in an instance of its
# own, against tests/step_corpus/. The files are fetched by a person
# (tools/step-bakeoff.py fetch); without them every shard skips. Only under
# a configuration, sharded by a stable hash of each file's name:
#   tools/ctest -C step_corpus -L step_corpus -j4
add_test(NAME step_corpus_selftest
         COMMAND python3 ${CMAKE_SOURCE_DIR}/tools/step-bakeoff.py self-test)
set_tests_properties(step_corpus_selftest PROPERTIES TIMEOUT 60)
foreach(k RANGE 3)
  add_test(NAME step_corpus_${k} CONFIGURATIONS step_corpus
           COMMAND python3 ${CMAKE_SOURCE_DIR}/tools/step-bakeoff.py check
                   $<TARGET_FILE:designer>
                   ${CMAKE_SOURCE_DIR}/tools/step-bakeoff-manifests/nist-pmi.json
                   --shard ${k}/4)
  set_tests_properties(step_corpus_${k} PROPERTIES
                       LABELS "step_corpus;slow" TIMEOUT 900
                       SKIP_RETURN_CODE 77)
endforeach()

# The README's table of those tests is made from the same files
# (tools/generator_tests.py); this fails when it was not remade.
add_test(NAME generator_table_gate
         COMMAND python3 ${CMAKE_SOURCE_DIR}/tools/generator_tests.py --check)
set_tests_properties(generator_table_gate PROPERTIES TIMEOUT 30)

# Every instance claims its port outside its XDG_STATE_HOME, and
# tools/scratch_port.py honours a live claim and drops a dead one
# (docs/scripting/README.md#the-instance-registry).
add_test(NAME port_claims_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/port_claims_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(port_claims_smoke PROPERTIES TIMEOUT 120)

# An instance belongs to whoever started it: headless-preview.sh refuses a
# port claimed for another worktree and another tree's --stop
# (docs/scripting/README.md#the-instance-registry).
add_test(NAME instance_owner_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/instance_owner_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(instance_owner_smoke PROPERTIES TIMEOUT 120
                     SKIP_RETURN_CODE 77)

# The pyproject's claims resolve: its modules exist and each console script
# names a real callable — `uv tool install` happens on machines where no test
# runs, so metadata rot has to be caught here.
add_test(NAME packaging_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/packaging_smoke.py)
set_tests_properties(packaging_smoke PROPERTIES TIMEOUT 60 SKIP_RETURN_CODE 77)

# Models a bracket through the MCP server (stdio) over the same live app,
# and builds and looks in one call (sheet=True), on a --headless instance
# that starts its renderer, then on one started LOBOLE_RENDERER=none.
# Skips (77) when the python mcp SDK is not installed.
add_test(NAME mcp_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/mcp_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(mcp_smoke PROPERTIES LABELS "gui;pygui" TIMEOUT 600
                     SKIP_RETURN_CODE 77 RESOURCE_LOCK gpu)

add_test(NAME catalog_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/catalog_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(catalog_smoke PROPERTIES TIMEOUT 120)

# Typed RPC contracts (docs/scripting/rpc.md#typed-contracts): the stubs
# match the rows, and the running server enforces and publishes them.
add_test(NAME rpc_contracts_generated
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/../tools/generate_rpc_contracts.py --check)
add_test(NAME rpc_contracts_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/rpc_contracts_smoke.py
                         $<TARGET_FILE:designer>)
set_tests_properties(rpc_contracts_smoke PROPERTIES TIMEOUT 120)

add_test(NAME inspection_contracts_generated
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/../tools/generate_inspection_contracts.py --check)
add_test(NAME inspection_contracts_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/inspection_contracts_smoke.py
                         $<TARGET_FILE:designer>)
set_tests_properties(inspection_contracts_smoke PROPERTIES TIMEOUT 120)
# Skips (77) where this interpreter has no mypy — a stock-Ubuntu container
# built from the README's list, which has no reason to carry a dev linter.
# CI's build-and-test installs mypy and runs the script DIRECTLY, so the gate
# still applies on every push (see ci.yml).
add_test(NAME inspection_typing_gate
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/inspection_typing_gate.py)
set_tests_properties(inspection_typing_gate PROPERTIES TIMEOUT 120
                     SKIP_RETURN_CODE 77)

# The regeneration cache on generator output: every return to a state seen
# before (a value set back, undo, redo) executes nothing and reads the same.
add_test(NAME regen_cache_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/regen_cache_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(regen_cache_smoke PROPERTIES TIMEOUT 120)

add_test(NAME component_update_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/component_update_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(component_update_smoke PROPERTIES TIMEOUT 120)

# Exercise real generator geometry and cache reuse without a whole engine sweep.
add_test(NAME om615_accessories_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/om615_accessories_smoke.py
                 $<TARGET_FILE:designer>)
# 37 s, the next longest after watch_smoke.
set_tests_properties(om615_accessories_smoke PROPERTIES LABELS slow TIMEOUT 180)

add_test(NAME om615_mounting_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/om615_mounting_smoke.py
                 $<TARGET_FILE:designer>)
# ~40 s alone, and not on one core: ~86 s user + ~58 s system across the
# app's worker threads (3.6 cores on average). The system time is futex
# contention, mostly on OpenCASCADE's process-wide Standard_ErrorHandler
# mutex, which every OCC call in a try block takes -- mostly the contact
# checks' query booleans (Measure::BuildQuery), whose parallel PerformFF
# checks each curve on its surface with a try block per evaluation -- and a
# preempted holder makes it worse under load. A thread-local handler (OCCT
# 8.0, PR #980) took the system time to ~2.6 s, the wall time unchanged. PROCESSORS is what it takes, so ctest leaves it room;
# the timeout is a hang guard: 127 s in a -j22 suite beside 22 burners.
set_tests_properties(om615_mounting_smoke PROPERTIES LABELS "slow;asan_slow" TIMEOUT 300
                     PROCESSORS 3)

add_test(NAME cncest6090_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/cncest6090_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(cncest6090_smoke PROPERTIES TIMEOUT 120)

add_test(NAME toolmakers_clamp_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/toolmakers_clamp_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(toolmakers_clamp_smoke PROPERTIES TIMEOUT 120)

# Flexible sub-assemblies (v129,
# docs/assemblies/README.md#flexible-sub-assemblies) over RPC through the
# SDK: a parent relation into an inner mate by path, set_mate by path, a
# study driven by path, the per-leaf GLB node, and the refusals. Headless.
add_test(NAME flexible_subassembly_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/flexible_subassembly_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(flexible_subassembly_smoke PROPERTIES TIMEOUT 180)

# Display poses (docs/assemblies/README.md#display-poses): a pose drawn
# without touching the document, pixel for pixel what set_mate draws, from a
# tab above a rigid sub-assembly too; an edit drops it; spins; refusals.
add_test(NAME display_pose_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/display_pose_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(display_pose_smoke PROPERTIES LABELS "gui;pygui"
                     TIMEOUT 300 SKIP_RETURN_CODE 77
                     RESOURCE_LOCK gpu)

# Errors inside a flexible placement named by path over RPC
# (docs/assemblies/README.md#errors-inside-a-flexible-placement): a table
# held off its grid by the placement's configuration, named in
# solve_assembly, the occurrence edit, a study's samples, list_relations by
# path and set_variable's regen; an inner mate the same way. Headless.
add_test(NAME flexible_inner_errors_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/flexible_inner_errors_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(flexible_inner_errors_smoke PROPERTIES TIMEOUT 180)

# Clearance over a motion through a flexible placement
# (docs/assemblies/README.md#nearest-approach-over-a-motion): a wheel corner
# heaving under a wall while a study holds the rack; motion_clearance, a
# clearance over two studies, motion_value by path, a lifted part, and the
# refusals. Headless.
add_test(NAME motion_clearance_flexible_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/motion_clearance_flexible_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(motion_clearance_flexible_smoke PROPERTIES
                     LABELS "motion;assembly;requirements" TIMEOUT 180)

# --- Hostile parameters and random designs -----------------------------------
# (docs/scripting/rpc.md#the-hostile-sweep, docs/modeling/README.md#random-designs)
# The hostile sweep: every method of `describe`, every key of its row, each
# hostile value alone and inside a valid baseline, on an instance of its own
# per shard (methods sharded by a stable hash of their name). The compact set
# runs everywhere; --full is `slow` (tools/ci-local.sh --asan runs it, which is
# where UBSan reports a 1e308 narrowed to int).
set(HOSTILE_SHARDS 8)
math(EXPR HOSTILE_LAST "${HOSTILE_SHARDS} - 1")
foreach(k RANGE ${HOSTILE_LAST})
  add_test(NAME hostile_params_${k}
           COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/hostile_params_smoke.py
                   $<TARGET_FILE:designer> --shard ${k}/${HOSTILE_SHARDS})
  set_tests_properties(hostile_params_${k} PROPERTIES TIMEOUT 180)
  add_test(NAME hostile_params_full_${k}
           COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/hostile_params_smoke.py
                   $<TARGET_FILE:designer> --shard ${k}/${HOSTILE_SHARDS} --full)
  set_tests_properties(hostile_params_full_${k} PROPERTIES LABELS slow
                       TIMEOUT 900)
endforeach()
# The sweep detects what it claims: debug_fault plants each failure (an
# internal error, a NaN answer, a write before a refusal, a kernel throw in a
# batch) and debug_crash a SIGSEGV whose crash report must be found.
add_test(NAME hostile_params_selftest
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/hostile_params_smoke.py
                 $<TARGET_FILE:designer> --self-test)
set_tests_properties(hostile_params_selftest PROPERTIES TIMEOUT 120)
# The action matrix (docs/modeling/README.md#action-matrix): every ordinary
# action on every face, edge and body of a fixed corpus, against the committed
# baseline (tests/action_matrix/). The sample runs everywhere. The full sweep,
# designs sharded by a stable hash of their name, and the determinism check
# are some two CPU-hours between them, so like the big generators they
# exist only under a configuration: no plain ctest (the headless suite, CI)
# sees them, and
#   tools/ctest -C action_matrix -L action_matrix -j4
# runs them. With -j4 the whole run took 967 s on this machine after the
# matrix fixes (the longest shard 480 s, the determinism check 308 s); a
# loaded machine takes longer, hence the shards' 3000 s. The determinism
# check took 432 s on a loaded machine (2026-12). Past its 900 s, find the
# slow RPC (`run --sample --profile`) before raising it: the tolerance
# watch on a modelled thread once took it past 1,500 s. The geometry
# record here is read off the check each action is judged by; its deep
# check doubled the shards' time, so it is `action_matrix.py run --deep`'s
# (docs/inspect/README.md#the-record-of-real-parts).
add_test(NAME action_matrix_sample
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/action_matrix_smoke.py
                 $<TARGET_FILE:designer> --sample)
set_tests_properties(action_matrix_sample PROPERTIES LABELS slow TIMEOUT 240)
set(ACTION_MATRIX_SHARDS 8)
math(EXPR ACTION_MATRIX_LAST "${ACTION_MATRIX_SHARDS} - 1")
foreach(k RANGE ${ACTION_MATRIX_LAST})
  add_test(NAME action_matrix_full_${k} CONFIGURATIONS action_matrix
           COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/action_matrix_smoke.py
                   $<TARGET_FILE:designer> --shard ${k}/${ACTION_MATRIX_SHARDS})
  set_tests_properties(action_matrix_full_${k} PROPERTIES
                       LABELS "slow;action_matrix" TIMEOUT 3000)
endforeach()
add_test(NAME action_matrix_determinism CONFIGURATIONS action_matrix
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/action_matrix_smoke.py
                 $<TARGET_FILE:designer> --determinism)
set_tests_properties(action_matrix_determinism PROPERTIES
                     LABELS "slow;action_matrix" TIMEOUT 900)
# The body actions (mirror, the two patterns, split) on every design: what a
# plain merge runs when the branch reaches the matrix's ground
# (docs/ui/testing.md#what-a-merge-runs). 69 s at four workers, 205 s of CPU,
# on this machine (2026-12). Its label is not `action_matrix`, so the full
# sweep (`-L action_matrix`, which holds these actions) does not run it again.
add_test(NAME action_matrix_body CONFIGURATIONS action_matrix
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/action_matrix_smoke.py
                 $<TARGET_FILE:designer> --body)
set_tests_properties(action_matrix_body PROPERTIES
                     LABELS "slow;body_actions" PROCESSORS 4 TIMEOUT 900)
# The classifier and the ratchet against planted answers.
add_test(NAME action_matrix_selftest
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/action_matrix_smoke.py
                 --self-test)
set_tests_properties(action_matrix_selftest PROPERTIES TIMEOUT 60)
# Random designs: a fixed list of seeds that must stay clean (with the
# fuzzer's own self-test first), and every minimised case replayed. The seeds
# are asan_slow: 40 designs with every metamorphic check run past the timeout
# there, and the corpus's cases put the same checks under ASan.
add_test(NAME fuzz_seeds_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/fuzz_seeds_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(fuzz_seeds_smoke PROPERTIES
                    LABELS "slow;asan_slow" PROCESSORS 4 TIMEOUT 180)
add_test(NAME fuzz_corpus_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/fuzz_corpus_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(fuzz_corpus_smoke PROPERTIES PROCESSORS 4 TIMEOUT 180)
# The conditions a minimised case is written with: a blend's picks asked of
# query_geometry where the design stood (tools/fuzz.py extract_conditions).
add_test(NAME fuzz_conditions_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/fuzz_conditions_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(fuzz_conditions_smoke PROPERTIES TIMEOUT 180)
# The checks against planted answers, and the run's own failures (an instance
# that will not start) reported per seed rather than taken for passes.
add_test(NAME fuzz_selftest
         COMMAND python3 ${CMAKE_SOURCE_DIR}/tools/fuzz.py self-test)
set_tests_properties(fuzz_selftest PROPERTIES TIMEOUT 60)

# The kernel case corpus (docs/modeling/README.md#kernel-cases): small cases
# with answers worked out by hand, built over the RPC from their command
# scripts and held to tests/kernel_cases/status.json. The ladder's tiers run
# everywhere, with the vendored files checked against SOURCE and the
# generated page against the rows. The whole corpus, sharded by a stable
# hash of each case's name, exists only under a configuration, like the big
# generators and the action matrix:
#   tools/ctest -C kernel_cases -L kernel_cases -j4
add_test(NAME kernel_cases_selftest
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/kernel_cases_smoke.py
                 --self-test)
set_tests_properties(kernel_cases_selftest PROPERTIES TIMEOUT 60)

# The geometry record (docs/inspect/README.md#the-record-of-real-parts): a
# planted loose vertex and a self-crossing coil, through the kernel case
# runner, the fuzzer, the STEP bake-off and the action matrix, each of
# whose rows must carry what check_geometry {deep: true} finds on them.
add_test(NAME geometry_record_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/geometry_record_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(geometry_record_smoke PROPERTIES TIMEOUT 180)

# The GUI runner's partition, under the engine's own filter reading
# (docs/ui/testing.md#running-them): planted names that reach each other.
add_test(NAME gui_shard_selftest
         COMMAND python3 ${CMAKE_SOURCE_DIR}/tools/gui_shard.py --self-test)
set_tests_properties(gui_shard_selftest PROPERTIES TIMEOUT 60)
add_test(NAME kernel_cases_ladder
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/kernel_cases_smoke.py
                 $<TARGET_FILE:designer> --ladder)
set_tests_properties(kernel_cases_ladder PROPERTIES TIMEOUT 600)
set(KERNEL_CASES_SHARDS 4)
math(EXPR KERNEL_CASES_LAST "${KERNEL_CASES_SHARDS} - 1")
foreach(k RANGE ${KERNEL_CASES_LAST})
  add_test(NAME kernel_cases_full_${k} CONFIGURATIONS kernel_cases
           COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/kernel_cases_smoke.py
                   $<TARGET_FILE:designer> --shard ${k}/${KERNEL_CASES_SHARDS})
  set_tests_properties(kernel_cases_full_${k} PROPERTIES
                       LABELS "slow;kernel_cases" TIMEOUT 3000)
endforeach()

# The blend scoreboard (docs/modeling/README.md#the-blend-scoreboard): a
# fixed sample of Fillets on the kernel cases', the action matrix's and
# NIST's bodies, each held to tests/blend_scoreboard/accepted.json. Minutes
# over eight processes, so only under a configuration:
#   tools/ctest -C blend_scoreboard -L blend_scoreboard
add_test(NAME blend_scoreboard_selftest
         COMMAND python3 ${CMAKE_SOURCE_DIR}/tools/blend_scoreboard.py
                 self-test)
set_tests_properties(blend_scoreboard_selftest PROPERTIES TIMEOUT 60)
if(NOT WIN32)
  add_test(NAME blend_scoreboard CONFIGURATIONS blend_scoreboard
           COMMAND python3 ${CMAKE_SOURCE_DIR}/tools/blend_scoreboard.py run
                   ${CMAKE_BINARY_DIR})
  set_tests_properties(blend_scoreboard PROPERTIES
                       LABELS "slow;blend_scoreboard" TIMEOUT 3000
                       PROCESSORS 8)
endif()

# Every test finds the lobole Python package (python/lobole/) without
# editing sys.path, on the stock-Ubuntu CI image as in the nix shell (which
# exports the same). Last in the file, so it reaches every test above; the
# Catch2 cases discovered at test time are C++ and do not need it.
get_property(LOBOLE_ALL_TESTS DIRECTORY PROPERTY TESTS)
set_property(TEST ${LOBOLE_ALL_TESTS} APPEND PROPERTY
             ENVIRONMENT "PYTHONPATH=${CMAKE_SOURCE_DIR}/python")

# A part of many bodies is measured off the frame: open_project's digest and
# save_project's input digests wait on a body-measures job, and answer the
# numbers the frame gave (docs/ui/long-operations.md#body-measures).
add_test(NAME body_measures_smoke
         COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/body_measures_smoke.py
                 $<TARGET_FILE:designer>)
set_tests_properties(body_measures_smoke PROPERTIES TIMEOUT 120
                     ENVIRONMENT "PYTHONPATH=${CMAKE_SOURCE_DIR}/python")
