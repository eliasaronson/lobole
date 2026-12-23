// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "remote/RpcResult.h"
#include "remote/results/AssemblyResults.h"
#include "remote/results/CommonResults.h"

// What the dispatcher's own RPCs answer (src/remote/RemoteDispatch.cpp):
// get_state, get_settings, get_keymap, list_parts, crash_reports,
// debug_crash, debug_fault and debug_returns. Result structs and their field
// lists only: tools/rpc_results_scan.py reads this file.
namespace remote {

// --- crash_reports ------------------------------------------------------

// One crash report folder (core/io/CrashReports.h).
struct CrashReportRow {
  std::vector<std::string> autosaves;
  std::string build;
  bool crashed;
  std::string mode;
  std::string os;
  std::string path;
  std::string project;
  std::string reason;
  std::string started;
  std::string stem;
  std::string version;
};
LOBOLE_RESULT(CrashReportRow, autosaves, build, crashed, mode, os, path,
              project, reason, started, stem, version)

// A file in the state dir and what it says.
struct CrashFileText {
  std::string path;
  std::string text;
};
LOBOLE_RESULT(CrashFileText, path, text)

struct CrashReportsAnswer {
  std::string folder;
  remote::Nullable<CrashFileText> last_startup_failure;
  remote::Nullable<CrashFileText> renderer_fallback;
  std::vector<CrashReportRow> reports;
};
LOBOLE_RESULT(CrashReportsAnswer, folder, last_startup_failure,
              renderer_fallback, reports)

// debug_crash's one answer: system_probe's.
struct DebugCrashAnswer {
  bool unreadable;
};
LOBOLE_RESULT(DebugCrashAnswer, unreadable)

// debug_fault's non-throwing answers (occ_fault, device_lost, nonfinite).
struct DebugFaultAnswer {
  std::optional<std::string> this_thread;
  std::optional<std::string> worker_thread;
  std::optional<bool> lost;
  std::optional<std::string> lost_reason;
  std::optional<double> nan;
  std::optional<std::vector<double>> values;
};
LOBOLE_RESULT(DebugFaultAnswer, this_thread, worker_thread, lost, lost_reason,
              nan, values)

// debug_returns' declared shape: its handler emits an extra undeclared key on
// purpose so LOBOLE_STRICT_RETURNS=1 catches it.
struct DebugReturnsAnswer {
  bool declared;
};
LOBOLE_RESULT(DebugReturnsAnswer, declared)

// debug_still_lighting: what the next still will be lit by, or that it is
// lit as ever.
struct DebugStillLightingAnswer {
  std::string environment;
  std::optional<double> value;
};
LOBOLE_RESULT(DebugStillLightingAnswer, environment, value)

// --- get_state ----------------------------------------------------------

// A visual override (set_appearance): each part only when set.
struct StateLook {
  std::optional<std::array<double, 3>> color;
  std::optional<double> roughness;
  std::optional<double> metallic;
  std::optional<double> anisotropy;
  std::optional<std::string> brush;
  std::optional<std::array<double, 3>> brush_axis;
  std::optional<double> clearcoat;
  std::optional<double> clearcoat_roughness;
  std::optional<bool> painted;
};
LOBOLE_RESULT(StateLook, color, roughness, metallic, anisotropy, brush,
              brush_axis, clearcoat, clearcoat_roughness, painted)

// A painted face of a body, at the face index this regeneration resolved.
struct StateBodyFaceLook {
  std::string element;
  int face;
  std::optional<std::array<double, 3>> color;
  std::optional<double> roughness;
  std::optional<double> metallic;
  std::optional<double> anisotropy;
  std::optional<std::string> brush;
  std::optional<std::array<double, 3>> brush_axis;
  std::optional<double> clearcoat;
  std::optional<double> clearcoat_roughness;
  std::optional<bool> painted;
};
LOBOLE_RESULT(StateBodyFaceLook, element, face, color, roughness, metallic,
              anisotropy, brush, brush_axis, clearcoat, clearcoat_roughness,
              painted)

// A mesh body's triangles.
struct StateMeshBody {
  size_t triangles;
  bool closed;
};
LOBOLE_RESULT(StateMeshBody, triangles, closed)

struct StateBody {
  std::array<double, 3> bbox_max;
  std::array<double, 3> bbox_min;
  uint64_t created_by;
  std::string material;
  std::string name;
  // 0 for a mesh body.
  int solids;
  double volume_mm3;
  std::optional<bool> reference;
  std::optional<uint64_t> mesh;
  std::optional<StateMeshBody> mesh_body;
  std::optional<std::vector<StateBodyFaceLook>> face_appearance;
  std::optional<StateLook> appearance;
};
LOBOLE_RESULT(StateBody, bbox_max, bbox_min, created_by, material, name, solids,
              volume_mm3, reference, mesh, mesh_body, face_appearance,
              appearance)

// Where the camera stands, and what it sees. While a --headless open still
// owes the exact fit (it is made at the first look), `fit_pending` is true
// and the placement -- distance, position, target -- is omitted: the cheap
// framing standing in would be read as the one a picture gets
// (docs/rendering/README.md#the-camera-fit-waits-for-a-look).
struct StateCamera {
  double aspect;
  std::optional<double> distance;
  double fov_deg;
  std::optional<std::array<double, 3>> position;
  std::optional<std::array<double, 3>> target;
  std::optional<bool> fit_pending;
};
LOBOLE_RESULT(StateCamera, aspect, distance, fov_deg, position, target,
              fit_pending)

// A feature's mass override (v240): one of the two forms.
struct StateMassOverride {
  std::optional<double> density_kg_m3;
  std::optional<double> mass_g;
};
LOBOLE_RESULT(StateMassOverride, density_kg_m3, mass_g)

// A painted face as the feature stores it: the look and the face's name.
struct StateFeatureFaceLook {
  std::optional<std::array<double, 3>> color;
  std::optional<double> roughness;
  std::optional<double> metallic;
  std::optional<double> anisotropy;
  std::optional<std::string> brush;
  std::optional<std::array<double, 3>> brush_axis;
  std::optional<double> clearcoat;
  std::optional<double> clearcoat_roughness;
  std::optional<bool> painted;
  std::string element;
};
LOBOLE_RESULT(StateFeatureFaceLook, color, roughness, metallic, anisotropy,
              brush, brush_axis, clearcoat, clearcoat_roughness, painted,
              element)

// A feature a template instance expanded into.
struct StateExpandedRow {
  uint64_t id;
  std::string type;
  std::string name;
};
LOBOLE_RESULT(StateExpandedRow, id, type, name)

// A recognised mesh body, counted (the import's own reply lists them).
struct StateRecognizedBody {
  std::string body;
  std::string summary;
  size_t triangles;
  size_t planes;
  size_t facets_left;
  double tolerance_mm;
  std::optional<size_t> demoted;
  std::optional<std::string> fell_back;
  size_t cylinders;
  size_t cones;
  size_t spheres;
  size_t tori;
  size_t polygonal;
};
LOBOLE_RESULT(StateRecognizedBody, body, summary, triangles, planes,
              facets_left, tolerance_mm, demoted, fell_back, cylinders, cones,
              spheres, tori, polygonal)

// What a mesh import became (interchange::RecognitionJson, counts only).
struct StateRecognition {
  std::string representation;
  std::optional<int> min_sides;
  std::optional<std::vector<StateRecognizedBody>> bodies;
};
LOBOLE_RESULT(StateRecognition, representation, min_sides, bodies)

// A HolePattern's hole in get_state (docs/modeling/holes-and-threads.md
// #hole-patterns): its stable id, where it is in the part, and the joint
// frame's Z, out of the part (a Hole on it drills along -axis).
struct StateHole {
  uint64_t id;
  std::array<double, 3> position;
  std::array<double, 3> axis;
};
LOBOLE_RESULT(StateHole, id, position, axis)

// A HolePattern's joint frame in the part: origin and axes.
struct StateJointFrame {
  std::array<double, 3> origin;
  std::array<double, 3> x;
  std::array<double, 3> y;
  std::array<double, 3> z;
};
LOBOLE_RESULT(StateJointFrame, origin, x, y, z)

// --- a feature's report ------------------------------------------------------
//
// What a feature says about what it built (its ReportJson), one struct per
// feature type that reports, read back strictly from the feature's JSON
// (remote::FeatureReportOf): add_feature answers it, modify_feature a snap
// hook's, get_state a worm's, wheel's, cam profile's or snap hook's.
// Lengths in mm, angles in degrees.

// A worm pair's self-locking at one friction.
struct WormLockingRow {
  std::string condition;
  double mu;
  double friction_angle_deg;
  bool self_locking;
  double efficiency;
};
LOBOLE_RESULT(WormLockingRow, condition, mu, friction_angle_deg, self_locking,
              efficiency)

// A Worm (WormFeature::ReportJson).
struct WormReport {
  double module;
  double pitch_diameter;
  double diameter_quotient;
  double tip_diameter;
  double root_diameter;
  double axial_pitch;
  double lead;
  double lead_angle_deg;
  double length;
  std::vector<WormLockingRow> locking;
};
LOBOLE_RESULT(WormReport, module, pitch_diameter, diameter_quotient,
              tip_diameter, root_diameter, axial_pitch, lead, lead_angle_deg,
              length, locking)

// A WormWheel (WormWheelFeature::ReportJson).
struct WormWheelReport {
  double module;
  int teeth;
  double pitch_diameter;
  double centre_distance;
  double throat_diameter;
  double tip_diameter;
  double tip_crest;
  double tip_crest_z;
  double tip_crest_diameter;
  double root_diameter;
  double throat_arc_deg;
  double face_width;
  double worm_pitch_diameter;
  double lead_angle_deg;
  double ratio;
  std::vector<WormLockingRow> locking;
  int sections;
  double hob_seconds;
  std::string teeth_cut;
  bool reused;
  std::optional<std::string> note;
};
LOBOLE_RESULT(WormWheelReport, module, teeth, pitch_diameter, centre_distance,
              throat_diameter, tip_diameter, tip_crest, tip_crest_z,
              tip_crest_diameter, root_diameter, throat_arc_deg, face_width,
              worm_pitch_diameter, lead_angle_deg, ratio, locking, sections,
              hob_seconds, teeth_cut, reused, note)

// A cam's drop: where, and by how much (mm, or degrees for a follower
// that turns).
struct CamDropRow {
  double at_deg;
  std::optional<double> height_mm;
  std::optional<double> height_deg;
};
LOBOLE_RESULT(CamDropRow, at_deg, height_mm, height_deg)

struct CamFollowerRow {
  std::string kind;
  std::string motion;
  double radius_mm;
};
LOBOLE_RESULT(CamFollowerRow, kind, motion, radius_mm)

// A CamProfile (CamProfileFeature::ReportJson): its rise in mm, or in
// degrees for a follower that turns.
struct CamProfileReport {
  double base_radius_mm;
  double width_mm;
  double max_radius_mm;
  std::optional<double> rise_mm;
  std::optional<double> rise_deg;
  double fit_deviation_mm;
  double max_pressure_angle_deg;
  double max_pressure_at_deg;
  double min_convex_radius_mm;
  std::optional<double> min_concave_radius_mm;
  std::optional<double> flat_face_width_mm;
  std::vector<CamDropRow> drops;
  CamFollowerRow follower;
  std::vector<std::string> derived;
};
LOBOLE_RESULT(CamProfileReport, base_radius_mm, width_mm, max_radius_mm,
              rise_mm, rise_deg, fit_deviation_mm, max_pressure_angle_deg,
              max_pressure_at_deg, min_convex_radius_mm, min_concave_radius_mm,
              flat_face_width_mm, drops, follower, derived)

// A Cradle (CradleFeature::ReportJson).
struct CradleReport {
  double clearance_mm;
  std::string clearance_from;
  double resolution_mm;
  std::optional<std::string> resolution_note;
  double deviation_mm;
  size_t cells;
  double estimate_s;
  size_t triangles;
  std::optional<double> tool_deflection_mm;
  std::optional<double> target_deflection_mm;
};
LOBOLE_RESULT(CradleReport, clearance_mm, clearance_from, resolution_mm,
              resolution_note, deviation_mm, cells, estimate_s, triangles,
              tool_deflection_mm, target_deflection_mm)

// A SweptVolume (SweptVolumeFeature::ReportJson): the clearance, the
// resolution and the deviation it implies, what was swept and what it made.
struct SweptVolumeReport {
  double clearance_mm;
  double resolution_mm;
  std::optional<std::string> resolution_note;
  double deviation_mm;
  size_t bodies;
  size_t poses;
  size_t cells;
  double estimate_s;
  size_t triangles;
  double volume_mm3;
};
LOBOLE_RESULT(SweptVolumeReport, clearance_mm, resolution_mm, resolution_note,
              deviation_mm, bodies, poses, cells, estimate_s, triangles,
              volume_mm3)

// A mesh Boolean (BooleanFeature::ReportJson): its B-Rep operands'
// tessellation; a B-Rep boolean reports nothing.
struct BooleanMeshReport {
  bool mesh;
  size_t triangles;
  std::optional<double> target_deflection_mm;
  std::optional<double> tool_deflection_mm;
};
LOBOLE_RESULT(BooleanMeshReport, mesh, triangles, target_deflection_mm,
              tool_deflection_mm)

// A ConvexHull (ConvexHullFeature::ReportJson).
struct ConvexHullReport {
  double deflection_mm;
  size_t points;
  size_t faces;
  std::string sources;
};
LOBOLE_RESULT(ConvexHullReport, deflection_mm, points, faces, sources)

// A SnapHook (SnapHookFeature::ReportJson): its sizes, where it stands,
// its root's strain, and -- printed -- the limit it is held to and the
// forces.
struct SnapHookReport {
  double length_mm;
  double thickness_mm;
  double tip_thickness_mm;
  double width_mm;
  double undercut_mm;
  double lip_mm;
  double root_radius_mm;
  double insertion_deg;
  double retention_deg;
  std::array<double, 3> at_mm;
  std::array<double, 3> axis;
  std::array<double, 3> toward;
  std::vector<std::string> derived;
  double nominal_strain_pct;
  double concentration;
  double root_strain_pct;
  double tip_slope_deg;
  double elastica_deflection_mm;
  double linear_overstates_pct;
  std::optional<std::string> flex_plane;
  std::optional<double> limit_pct;
  std::optional<std::string> limit_from;
  std::optional<std::string> limit_source;
  std::optional<double> design_factor;
  std::optional<double> permissible_strain_pct;
  std::optional<bool> within_limit;
  std::optional<double> deflection_force_n;
  std::optional<double> insertion_force_n;
  std::optional<remote::Nullable<double>> removal_force_n;
  std::optional<double> friction;
  std::optional<std::string> friction_from;
};
LOBOLE_RESULT(SnapHookReport, length_mm, thickness_mm, tip_thickness_mm,
              width_mm, undercut_mm, lip_mm, root_radius_mm, insertion_deg,
              retention_deg, at_mm, axis, toward, derived, nominal_strain_pct,
              concentration, root_strain_pct, tip_slope_deg,
              elastica_deflection_mm, linear_overstates_pct, flex_plane,
              limit_pct, limit_from, limit_source, design_factor,
              permissible_strain_pct, within_limit, deflection_force_n,
              insertion_force_n, removal_force_n, friction, friction_from)

// A kind auto grew: its area and rms, or why it did not fit.
struct FitTried {
  std::string kind;
  bool fitted;
  std::optional<double> area_mm2;
  std::optional<double> rms_mm;
  std::optional<std::string> why;
};
LOBOLE_RESULT(FitTried, kind, fitted, area_mm2, rms_mm, why)

// What a fit found (meshfit::ResultJson): fit_primitive's answer without
// the feature fitted, and what a datum fitted to a body keeps.
struct FitResultRow {
  std::string kind;
  std::optional<std::array<double, 3>> origin_mm;
  std::optional<std::array<double, 3>> normal;
  std::optional<std::array<double, 3>> axis;
  std::optional<std::array<double, 3>> apex_mm;
  std::optional<std::array<double, 3>> centre_mm;
  std::optional<double> radius_mm;
  std::optional<double> half_angle_deg;
  std::optional<double> major_radius_mm;
  std::optional<double> minor_radius_mm;
  std::optional<bool> concave;
  double rms_mm;
  double max_mm;
  double sigma_mm;
  double form_mm;
  size_t used;
  std::variant<int, std::string> clip_sigma;
  std::optional<double> diameter_min_mm;
  std::optional<double> diameter_max_mm;
  std::optional<double> length_mm;
  std::optional<double> arc_deg;
  std::optional<std::array<double, 2>> extent_mm;
  std::optional<std::vector<std::string>> warnings;
  std::optional<size_t> seeds_tried;
  double tolerance_mm;
  size_t triangles;
  double area_mm2;
  std::string body;
  double seed_distance_mm;
  std::optional<std::vector<FitTried>> tried;
};
LOBOLE_RESULT(FitResultRow, kind, origin_mm, normal, axis, apex_mm, centre_mm,
              radius_mm, half_angle_deg, major_radius_mm, minor_radius_mm,
              concave, rms_mm, max_mm, sigma_mm, form_mm, used, clip_sigma,
              diameter_min_mm, diameter_max_mm, length_mm, arc_deg, extent_mm,
              warnings, seeds_tried, tolerance_mm, triangles, area_mm2, body,
              seed_distance_mm, tried)

// A feature row: the keys every feature's serializer writes, then what
// get_state adds (a worm's, wheel's, cam profile's or snap hook's
// `report`, a fitted datum's `fitted`). The rest -- each feature type's own
// parameters (DocumentIO::FeatureToJson) -- is in `more`, its keys those of
// the type's spec (`*feature`: kFeatureTypes' contract,
// docs/scripting/rpc.md#typed-feature-specs).
struct StateFeature {
  std::string type;
  std::string name;
  std::optional<uint64_t> id;
  std::optional<std::string> material;
  std::optional<StateMassOverride> mass_override;
  std::optional<StateLook> appearance;
  std::optional<std::vector<StateFeatureFaceLook>> face_appearance;
  std::optional<bool> suppressed;
  size_t index;
  std::optional<std::string> error;
  std::optional<bool> after_earlier_failure;
  std::optional<std::string> build;
  std::optional<std::string> warning;
  std::optional<std::vector<std::string>> face_appearance_unresolved;
  std::optional<remote::Nullable<bool>> stale;
  std::optional<std::string> stale_reason;
  std::optional<bool> follow;
  std::optional<remote::Nullable<bool>> template_changed;
  std::optional<std::vector<StateExpandedRow>> expanded;
  std::optional<StateRecognition> recognition;
  std::optional<std::vector<StateHole>> holes;
  std::optional<StateJointFrame> joint_frame;
  std::optional<std::variant<WormReport, WormWheelReport, CamProfileReport,
                             SnapHookReport>>
      report;
  std::optional<FitResultRow> fitted;
  remote::FeatureParams more;
};
LOBOLE_RESULT_OPEN(StateFeature, type, name, id, material, mass_override,
                   appearance, face_appearance, suppressed, index, error,
                   after_earlier_failure, build, warning,
                   face_appearance_unresolved, stale, stale_reason, follow,
                   template_changed, expanded, recognition, holes, joint_frame,
                   report, fitted)

// The legacy single-face block.
struct StateSelection {
  uint64_t mesh;
  uint64_t face;
  std::array<double, 3> normal;
  std::array<double, 3> center;
};
LOBOLE_RESULT(StateSelection, mesh, face, normal, center)

struct StateElement {
  uint64_t feature_id;
  std::string name;
};
LOBOLE_RESULT(StateElement, feature_id, name)

// Where the viewport was clicked, in the placed part's own frame: what an
// edit of that part takes. `path` is the occurrences below the item's own;
// `mirrored`: the frame is the part's opposite hand's.
struct StateClickInPart {
  uint64_t part_id;
  std::optional<std::vector<uint64_t>> path;
  std::array<double, 3> at_mm;
  std::optional<std::array<double, 3>> normal;
  std::optional<bool> mirrored;
};
LOBOLE_RESULT(StateClickInPart, part_id, path, at_mm, normal, mirrored)

// Where the viewport was clicked, in the frame of the document in front
// (docs/ui/selection.md#where-it-was-clicked). `element` is the face under
// the pointer when the item names none; `in_part` on an assembly.
struct StateClicked {
  std::array<double, 3> at_mm;
  std::optional<std::array<double, 3>> normal;
  std::optional<StateElement> element;
  std::optional<StateClickInPart> in_part;
};
LOBOLE_RESULT(StateClicked, at_mm, normal, element, in_part)

struct StateSelectionItem {
  std::string kind;
  std::optional<uint64_t> id;
  std::optional<std::vector<uint64_t>> path;
  std::optional<StateElement> element;
  std::optional<StateClicked> clicked;
};
LOBOLE_RESULT(StateSelectionItem, kind, id, path, element, clicked)

struct GetStateAnswer {
  std::vector<StateBody> bodies;
  StateCamera camera;
  bool can_redo;
  bool can_undo;
  std::vector<StateFeature> features;
  uint64_t pending_feature_id;
  std::optional<bool> reference;
  RegenSummary regen;
  remote::Nullable<StateRevision> revision;
  int rollback;
  int selected_feature;
  remote::Nullable<StateSelection> selection;
  std::vector<StateSelectionItem> selection_items;
  int view_rollback;
  // the spring this part is the output of (docs/assemblies/README.md#springs)
  std::optional<std::string> spring;
};
LOBOLE_RESULT(GetStateAnswer, bodies, camera, can_redo, can_undo, features,
              pending_feature_id, reference, regen, revision, rollback,
              selected_feature, selection, selection_items, view_rollback,
              spring)

// --- get_settings -------------------------------------------------------

// The remembered window rect.
struct SettingsWindow {
  int h;
  bool maximized;
  int w;
  int x;
  int y;
};
LOBOLE_RESULT(SettingsWindow, h, maximized, w, x, y)

// settings::ToJson's keys: one member per row of the settings table
// (core/io/Settings.cpp kFields), plus the format marker, the keymap's
// overrides and the window. get_settings and set_settings read it back from
// settings::ToJson and refuse a key it has no member for, so a row added to
// the table without one fails tests/test_answer_readback.cpp, which runs
// every row, rather than going missing.
struct SettingsValues {
  double autosave_interval;
  std::string calculix_path;
  double converge_auto_s;
  std::string git_user_email;
  std::string git_user_name;
  std::string gpu_device;
  bool idle_throttle;
  std::map<std::string, std::string> keys;
  bool lock_lights_to_model;
  std::string mesh_representation;
  bool nav_invert_wheel;
  std::vector<std::string> nav_orbit;
  std::string nav_orbit_centre;
  double nav_orbit_speed;
  std::vector<std::string> nav_pan;
  double nav_pan_speed;
  std::string nav_preset;
  std::vector<std::string> nav_roll;
  std::vector<std::string> nav_zoom;
  double nav_zoom_speed;
  int settings_format;
  int shadow_map;
  bool shadows;
  std::string ssao;
  bool terminal_panel;
  double ui_font_scale;
  double undo_memory_mb;
  SettingsWindow window;
  bool zoom_to_cursor;
};
LOBOLE_RESULT(SettingsValues, autosave_interval, calculix_path, converge_auto_s,
              git_user_email, git_user_name, gpu_device, idle_throttle, keys,
              lock_lights_to_model, mesh_representation, nav_invert_wheel,
              nav_orbit, nav_orbit_centre, nav_orbit_speed, nav_pan,
              nav_pan_speed, nav_preset, nav_roll, nav_zoom, nav_zoom_speed,
              settings_format, shadow_map, shadows, ssao, terminal_panel,
              ui_font_scale, undo_memory_mb, window, zoom_to_cursor)

// get_settings: the values, where they are saved, and the GPUs gpu_device
// may name.
struct GetSettingsAnswer : SettingsValues {
  std::string path;
  std::vector<std::string> devices;
};
LOBOLE_RESULT_EXTENDS(GetSettingsAnswer, SettingsValues, path, devices)

// --- get_keymap ---------------------------------------------------------

struct KeymapBinding {
  std::string chord;
  std::string context;
  bool custom;
  std::string default_;
  std::string id;
  std::string label;
  std::string section;
  std::optional<std::string> alt;
  std::optional<bool> hidden;
};
LOBOLE_RESULT(KeymapBinding, chord, context, custom, default_, id, label,
              section, alt, hidden)

struct KeymapConflict {
  std::string context;
  std::string chord;
  std::vector<std::string> commands;
};
LOBOLE_RESULT(KeymapConflict, context, chord, commands)

struct GetKeymapAnswer {
  std::string active;
  std::vector<KeymapBinding> bindings;
  std::vector<KeymapConflict> conflicts;
  std::vector<std::string> contexts;
};
LOBOLE_RESULT(GetKeymapAnswer, active, bindings, conflicts, contexts)

// --- list_parts ---------------------------------------------------------

// One project tab.
struct PartTabRow {
  uint64_t id;
  size_t index;
  std::string name;
  std::string type;
  std::optional<bool> reference;
  std::optional<std::string> folder;
};
LOBOLE_RESULT(PartTabRow, id, index, name, type, reference, folder)

struct ListPartsAnswer {
  int active;
  uint64_t active_id;
  std::vector<PartTabRow> parts;
  std::optional<std::vector<std::string>> folders;
};
LOBOLE_RESULT(ListPartsAnswer, active, active_id, parts, folders)

// --- tabs ------------------------------------------------------------------

// add_part, add_assembly, rename_part: the tab, by index, name and stable id.
struct TabAnswer {
  size_t index;
  std::string name;
  uint64_t id;
};
LOBOLE_RESULT(TabAnswer, index, name, id)

// --- undo, redo
// ---------------------------------------------------------------

// On a part tab the part's regen and digest, its feature count and its
// revision, so what the step gave back needs no get_state.
struct StepAnswer : ProjectEdit {
  std::optional<size_t> feature_count;
  std::optional<StateRevision> revision;
};
LOBOLE_RESULT_EXTENDS(StepAnswer, ProjectEdit, feature_count, revision)

struct UndoAnswer : StepAnswer {
  bool can_undo;
};
LOBOLE_RESULT_EXTENDS(UndoAnswer, StepAnswer, can_undo)

struct RedoAnswer : StepAnswer {
  bool can_redo;
};
LOBOLE_RESULT_EXTENDS(RedoAnswer, StepAnswer, can_redo)

// --- the camera -------------------------------------------------------------

// view: where the camera stands after the named view.
struct ViewAnswer {
  std::array<double, 3> position;
  std::array<double, 3> target;
  double distance;
  double fov_deg;
  double aspect;
};
LOBOLE_RESULT(ViewAnswer, position, target, distance, fov_deg, aspect)

// --- the UI actions (src/remote/RemoteUiActions.cpp)
// -------------------------- The rest answer remote::Done.

// A widget the test engine found. The menu bar's own top level is its names
// alone (`label`, `submenu`): it is drawn where the engine cannot gather it.
struct UiItem {
  std::string label;
  bool submenu;
  std::optional<bool> label_truncated;
  std::optional<uint64_t> id;
  std::optional<int> depth;
  std::optional<bool> disabled;
  std::optional<double> x;
  std::optional<double> y;
  std::optional<std::string> window;
};
LOBOLE_RESULT(UiItem, label, submenu, label_truncated, id, depth, disabled, x,
              y, window)

struct MenuItemsAnswer {
  std::string menu;
  std::vector<UiItem> items;
};
LOBOLE_RESULT(MenuItemsAnswer, menu, items)

struct PopupItemsAnswer {
  std::string popup;
  std::vector<UiItem> items;
};
LOBOLE_RESULT(PopupItemsAnswer, popup, items)

struct ScrollPanelAnswer {
  std::string window;
  std::vector<UiItem> items;
};
LOBOLE_RESULT(ScrollPanelAnswer, window, items)

struct FocusPanelAnswer {
  std::string name;
};
LOBOLE_RESULT(FocusPanelAnswer, name)

struct KeyCharsAnswer {
  // The whole field, after the typing.
  std::string text;
};
LOBOLE_RESULT(KeyCharsAnswer, text)

struct UiItemsAnswer {
  std::vector<UiItem> items;
};
LOBOLE_RESULT(UiItemsAnswer, items)

// --- background jobs ---------------------------------------------------------

struct BackgroundJobRow {
  uint64_t id;
  std::string kind;
  std::string label;
  double fraction;
  bool cancellable;
  double elapsed_seconds;
};
LOBOLE_RESULT(BackgroundJobRow, id, kind, label, fraction, cancellable,
              elapsed_seconds)

struct BackgroundJobsAnswer {
  std::vector<BackgroundJobRow> jobs;
};
LOBOLE_RESULT(BackgroundJobsAnswer, jobs)

// cancel_background_job: how many were asked to stop, and whether any of
// the kind still running can be.
struct CancelJobAnswer {
  size_t asked;
  bool cancellable;
};
LOBOLE_RESULT(CancelJobAnswer, asked, cancellable)

// --- the renderer, ping
// -------------------------------------------------------

// A device the start skipped, and why.
struct RendererSkipped {
  std::string device;
  std::string driver;
  std::string why;
};
LOBOLE_RESULT(RendererSkipped, device, driver, why)

struct RendererRebuild {
  std::string reason;
  std::string from;
  std::string to;
  double ms;
};
LOBOLE_RESULT(RendererRebuild, reason, from, to, ms)

// The device the app renders on, as ping and set_settings {gpu_device}
// report it (docs/rendering/README.md#the-device).
// Why there is no renderer: the step that failed, its result and the rungs
// tried (renderer.state "unavailable").
struct RendererUnavailable {
  std::string step;
  std::string result;
  std::vector<std::string> tried;
  std::string reason;
};
LOBOLE_RESULT(RendererUnavailable, step, result, tried, reason)

// `state` is not_started, ready, unavailable or lost.
struct RendererStatusRow {
  std::string state;
  remote::Nullable<RendererUnavailable> unavailable;
  std::string device;
  std::string type;
  bool software;
  std::string driver;
  bool fallback;
  std::string reason;
  std::string forced;
  bool restarted;
  std::vector<RendererSkipped> skipped;
  bool ray_tracing;
  std::vector<std::string> missing;
  bool lost;
  std::string lost_reason;
  int rebuilds;
  remote::Nullable<RendererRebuild> last_rebuild;
};
LOBOLE_RESULT(RendererStatusRow, state, unavailable, device, type, software,
              driver, fallback, reason, forced, restarted, skipped, ray_tracing,
              missing, lost, lost_reason, rebuilds, last_rebuild)

struct PingCalculix {
  std::string path;
  std::string version;
};
LOBOLE_RESULT(PingCalculix, path, version)

// The optional subsystems this build has.
struct PingFeatures {
  bool cam;
  bool cam_adaptive;
  bool fem;
  bool mesher;
  bool ffmpeg;
  remote::Nullable<PingCalculix> calculix;
};
LOBOLE_RESULT(PingFeatures, cam, cam_adaptive, fem, mesher, ffmpeg, calculix)

struct PingAnswer {
  bool ok;
  std::string app;
  int port;
  int64_t pid;
  std::string mode;
  bool ui_actions;
  std::string project;
  bool dirty;
  std::string gpu;
  RendererStatusRow renderer;
  bool safe_mode;
  std::string occ;
  std::string occ_patches;
  int kernel_faults;
  PingFeatures features;
  bool binary_replaced;
  // The tree that started this instance (LOBOLE_INSTANCE_OWNER, as its
  // registry entry says); absent when none did -- a human's instance. A
  // client compares it with its own tree before a call that changes
  // anything (docs/scripting/README.md#the-instance-registry).
  std::optional<std::string> owner;
};
LOBOLE_RESULT(PingAnswer, ok, app, port, pid, mode, ui_actions, project, dirty,
              gpu, renderer, safe_mode, occ, occ_patches, kernel_faults,
              features, binary_replaced, owner)

// --- settings, keys, render options
// --------------------------------------------

// set_settings: the settings as saved (settings::ToJson, the settings
// table's rows, read back as get_settings is), and, when the call moved the
// GPU device, the renderer once the frame boundary acted on it.
struct SetSettingsAnswer : SettingsValues {
  std::optional<RendererStatusRow> renderer;
};
LOBOLE_RESULT_EXTENDS(SetSettingsAnswer, SettingsValues, renderer)

struct KeybindingAnswer {
  std::string command;
  std::string chord;
  bool custom;
};
LOBOLE_RESULT(KeybindingAnswer, command, chord, custom)

struct RenderOptionsAnswer {
  bool shadows;
  std::string ssao;
  int shadow_map;
};
LOBOLE_RESULT(RenderOptionsAnswer, shadows, ssao, shadow_map)

// --- the camera and the selection
// ---------------------------------------------

struct SetCameraAnswer {
  std::array<double, 3> position;
  std::array<double, 3> target;
  double distance;
  double fov_deg;
};
LOBOLE_RESULT(SetCameraAnswer, position, target, distance, fov_deg)

struct SelectFaceAnswer {
  std::array<double, 3> normal;
  std::array<double, 3> center;
};
LOBOLE_RESULT(SelectFaceAnswer, normal, center)

// rt_build: whether the ray-tracing structures were built.
struct RtBuildAnswer {
  bool ok;
  size_t geometry_count;
  bool has_tlas;
};
LOBOLE_RESULT(RtBuildAnswer, ok, geometry_count, has_tlas)

// --- frame_stats
// ----------------------------------------------------------------

// The frame's time by phase (render::FramePhase).
struct FramePhases {
  double update;
  double ui;
  double wait;
  double record;
  double present;
};
LOBOLE_RESULT(FramePhases, update, ui, wait, record, present)

// Per-pass GPU time; the p50s only offscreen, where each capture is a sample.
struct FrameGpu {
  bool supported;
  size_t samples;
  double shadow_ms;
  double ssao_ms;
  double main_ms;
  double total_ms;
  std::optional<double> shadow_p50_ms;
  std::optional<double> ssao_p50_ms;
  std::optional<double> main_p50_ms;
  std::optional<double> total_p50_ms;
};
LOBOLE_RESULT(FrameGpu, supported, samples, shadow_ms, ssao_ms, main_ms,
              total_ms, shadow_p50_ms, ssao_p50_ms, main_p50_ms, total_p50_ms)

struct FrameSwapchain {
  uint64_t images;
  std::string present_mode;
};
LOBOLE_RESULT(FrameSwapchain, images, present_mode)

// One device memory heap (docs/rendering/gpu-debugging.md#device-memory).
// budget_mb and usage_mb only where the device reports them.
struct FrameMemoryHeap {
  int heap;
  bool device_local;
  double size_mb;
  std::optional<double> budget_mb;
  std::optional<double> usage_mb;
};
LOBOLE_RESULT(FrameMemoryHeap, heap, device_local, size_mb, budget_mb, usage_mb)

// The device's memory now: `budget` false = no VK_EXT_memory_budget, so the
// heaps carry their sizes only.
struct FrameMemory {
  bool budget;
  std::vector<FrameMemoryHeap> heaps;
};
LOBOLE_RESULT(FrameMemory, budget, heaps)

// Three answers in one: {reset, note} after a reset; offscreen {mode,
// renders, gpu, note}; a windowed frame loop's measurement, the rest.
struct FrameStatsAnswer {
  std::optional<bool> reset;
  std::optional<std::string> note;
  std::optional<std::string> mode;
  std::optional<size_t> renders;
  std::optional<FrameGpu> gpu;
  std::optional<size_t> frames;
  std::optional<uint64_t> total_frames;
  std::optional<double> fps;
  std::optional<double> avg_ms;
  std::optional<double> p50_ms;
  std::optional<double> p95_ms;
  std::optional<double> max_ms;
  std::optional<FramePhases> phases_ms;
  std::optional<double> cpu_ms;
  std::optional<double> display_ms;
  std::optional<size_t> idle_frames;
  std::optional<size_t> drawn_frames;
  std::optional<std::string> wake;
  std::optional<double> wake_age_s;
  std::optional<FramePhases> worst_phases_ms;
  std::optional<bool> worst_idle;
  std::optional<FrameSwapchain> swapchain;
  std::optional<bool> hud;
  std::optional<FrameMemory> memory;
};
LOBOLE_RESULT(FrameStatsAnswer, reset, note, mode, renders, gpu, frames,
              total_frames, fps, avg_ms, p50_ms, p95_ms, max_ms, phases_ms,
              cpu_ms, display_ms, idle_frames, drawn_frames, wake, wake_age_s,
              worst_phases_ms, worst_idle, swapchain, hud, memory)

// --- render_still ----------------------------------------------------------

struct StillSun {
  double azimuth_deg;
  double elevation_deg;
};
LOBOLE_RESULT(StillSun, azimuth_deg, elevation_deg)

// The picture written, or `error`. A quick render (what the viewport draws)
// carries mode, supersample, outlines, seconds and the line weight it drew;
// a traced one samples, bounces, the backdrop and the sun the sky was lit by.
// A blurred one (docs/rendering/still-render.md#motion-blur) carries how many
// sub-frames it is the mean of and, when they were posed, what
// set_display_pose answers of each.
struct RenderStillAnswer {
  bool ok;
  std::string path;
  std::optional<std::string> linear_path;
  uint64_t width;
  uint64_t height;
  std::string error;
  std::optional<std::string> mode;
  std::optional<uint64_t> supersample;
  std::optional<bool> outlines;
  std::optional<double> seconds;
  std::optional<double> line_weight;
  std::optional<uint64_t> samples;
  std::optional<int> bounces;
  std::optional<std::string> backdrop;
  std::optional<StillSun> sun;
  std::optional<uint64_t> sub_frames;
  std::optional<std::vector<DisplayPoseShown>> poses;
  std::optional<std::vector<std::string>> warnings;
};
LOBOLE_RESULT(RenderStillAnswer, ok, path, linear_path, width, height, error,
              mode, supersample, outlines, seconds, line_weight, samples,
              bounces, backdrop, sun, sub_frames, poses, warnings)

// --- the captures, answered by the frame loop (RemoteSession.cpp) ------------

// Where the 3D view sits in the captured framebuffer, in pixels.
struct CaptureViewport {
  int x;
  int y;
  int width;
  int height;
};
LOBOLE_RESULT(CaptureViewport, x, y, width, height)

// screenshot: the PNG written, the viewport inside it, and what the frame's
// postconditions found (a blank frame, one identical to the last).
struct ScreenshotAnswer {
  std::string path;
  std::optional<CaptureViewport> viewport;
  std::optional<std::vector<std::string>> warnings;
};
LOBOLE_RESULT(ScreenshotAnswer, path, viewport, warnings)

// render_sheet: the composite written, its views and footer, and each
// tile's postconditions.
struct RenderSheetAnswer {
  std::string path;
  std::vector<std::string> views;
  std::vector<std::string> footer;
  std::optional<std::vector<std::string>> warnings;
};
LOBOLE_RESULT(RenderSheetAnswer, path, views, footer, warnings)

// --- describe
// -----------------------------------------------------------------

// One RPC as its MethodDoc row states it. The schemas are JSON Schema
// documents, made from the row's grammar.
struct DescribeMethod {
  std::string name;
  // Its area of the index (DescribeAreas, docs/scripting/rpc.md#describe).
  std::string area;
  std::string doc;
  bool requires_part_doc;
  // Changes nothing the instance holds (MethodFlag ReadOnly): what a client
  // still sends to an instance another tree or a human started.
  bool read_only;
  // Answers while heavy features build without waiting for them
  // (MethodFlag BuildAware); every other method waits while a part it may
  // read builds, except an edit that queues behind the build.
  bool answers_while_building;
  std::optional<bool> params_free_form;
  std::optional<std::vector<std::string>> params;
  std::optional<std::string> returns;
  int since;
  std::optional<remote::AnyValue> request_schema;
  std::optional<remote::AnyValue> returns_schema;
  std::optional<remote::AnyValue> result_schema;
  // The row's params column as written, its types and all
  // (docs/scripting/rpc.md#typed-contracts): on a {query} or {method} row,
  // so the next call can be written without asking again. Absent on a
  // free-form row.
  std::optional<std::string> signature;
  // Its place in a {query} answer's one ranking, methods and feature types
  // together, 1 = the best match.
  std::optional<int> rank;
};
LOBOLE_RESULT(DescribeMethod, name, area, doc, requires_part_doc, read_only,
              answers_while_building, params_free_form, params, returns, since,
              request_schema, returns_schema, result_schema, signature, rank)

struct DescribeInspectionContract {
  int version;
  std::string hash;
  std::string dialect;
};
LOBOLE_RESULT(DescribeInspectionContract, version, hash, dialect)

struct DescribeFeatureType {
  std::string type;
  int since_version;
  std::string params;
  std::string contract;
  // On a {query} answer: the method that makes it ("add_feature"), the
  // type's own field names, and its place in the one ranking.
  std::optional<std::string> via;
  std::optional<std::vector<std::string>> fields;
  std::optional<int> rank;
};
LOBOLE_RESULT(DescribeFeatureType, type, since_version, params, contract, via,
              fields, rank)

struct DescribeEntityType {
  std::string type;
  int since_version;
  std::string params;
};
LOBOLE_RESULT(DescribeEntityType, type, since_version, params)

// A thermostatic bimetal's maker's constants.
struct DescribeBimetal {
  double specific_curvature_per_k;
  double specific_curvature_tolerance;
  double specific_deflection_per_k;
  double linear_from_c;
  double linear_to_c;
};
LOBOLE_RESULT(DescribeBimetal, specific_curvature_per_k,
              specific_curvature_tolerance, specific_deflection_per_k,
              linear_from_c, linear_to_c)

// A material of the library: the properties it has.
struct DescribeMaterial {
  std::string name;
  std::optional<double> density_kg_m3;
  std::optional<double> young_gpa;
  std::optional<double> poisson;
  std::optional<double> yield_mpa;
  std::optional<double> ultimate_mpa;
  std::optional<double> interlayer_mpa;
  std::optional<double> yield_strain_pct;
  std::optional<std::string> yield_strain_source;
  std::optional<double> conductivity_w_mk;
  std::optional<double> expansion_per_k;
  std::optional<double> service_max_c;
  std::optional<DescribeBimetal> bimetal;
};
LOBOLE_RESULT(DescribeMaterial, name, density_kg_m3, young_gpa, poisson,
              yield_mpa, ultimate_mpa, interlayer_mpa, yield_strain_pct,
              yield_strain_source, conductivity_w_mk, expansion_per_k,
              service_max_c, bimetal)

// One area of the index: a group of methods (`methods`, their names) or a
// vocabulary (`entries`: the feature and entity types, the material slugs,
// or the enum tables' names), with how many.
struct DescribeArea {
  std::string name;
  std::string summary;
  int count;
  std::optional<std::vector<std::string>> methods;
  std::optional<std::vector<std::string>> entries;
};
LOBOLE_RESULT(DescribeArea, name, summary, count, methods, entries)

// With no argument, the index: the areas, each with its method names
// (docs/scripting/rpc.md#describe). {area} is that area's rows or its
// vocabulary tables, {query} the rows that match, {method} one row, and
// {all: true} everything at once: every row and every vocabulary.
struct DescribeAnswer {
  std::string app;
  int api_version;
  int document_format_version;
  std::optional<std::string> area;
  std::optional<std::string> query;
  std::optional<std::vector<DescribeArea>> areas;
  std::optional<std::string> next;
  std::optional<std::vector<DescribeMethod>> methods;
  std::optional<DescribeInspectionContract> inspection_contract;
  std::optional<std::vector<DescribeFeatureType>> feature_types;
  std::optional<std::vector<DescribeEntityType>> sketch_entity_types;
  std::optional<std::vector<std::string>> constraint_kinds;
  std::optional<std::vector<std::string>> mate_types;
  std::optional<std::vector<std::string>> relation_kinds;
  std::optional<std::vector<std::string>> joint_kinds;
  std::optional<std::vector<std::string>> route_kinds;
  std::optional<std::vector<std::string>> route_type_kinds;
  std::optional<std::vector<std::string>> opening_shapes;
  std::optional<std::map<std::string, std::string>> constraint_value_units;
  std::optional<std::vector<std::string>> extrude_modes;
  std::optional<std::vector<std::string>> extrude_end_modes;
  std::optional<std::vector<std::string>> drawing_dim_kinds;
  std::optional<std::vector<std::string>> axis_kinds;
  std::optional<std::vector<std::string>> material_slugs;
  std::optional<std::map<std::string, DescribeMaterial>> materials;
  std::optional<std::vector<std::string>> views;
  // On a {query} answer: how many methods and feature types matched at all,
  // of which the best `limit` are answered.
  std::optional<int> total;
};
LOBOLE_RESULT(DescribeAnswer, app, api_version, document_format_version, area,
              query, areas, next, methods, inspection_contract, feature_types,
              sketch_entity_types, constraint_kinds, mate_types, relation_kinds,
              joint_kinds, route_kinds, route_type_kinds, opening_shapes,
              constraint_value_units, extrude_modes, extrude_end_modes,
              drawing_dim_kinds, axis_kinds, material_slugs, materials, views,
              total)

} // namespace remote
