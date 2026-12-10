// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "remote/RpcResult.h"
#include "remote/results/CommonResults.h"

// What the dispatcher's own RPCs answer (src/remote/RemoteDispatch.cpp):
// get_state, get_settings, get_keymap, list_parts, crash_reports and
// debug_crash. Result structs and their field lists only:
// tools/rpc_results_scan.py reads this file.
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

// --- get_state ----------------------------------------------------------

// A visual override (set_appearance): each part only when set.
struct StateLook {
  std::optional<std::array<double, 3>> color;
  std::optional<double> roughness;
  std::optional<double> metallic;
};
LOBOLE_RESULT(StateLook, color, roughness, metallic)

// A painted face of a body, at the face index this regeneration resolved.
struct StateBodyFaceLook {
  std::string element;
  int face;
  std::optional<std::array<double, 3>> color;
  std::optional<double> roughness;
  std::optional<double> metallic;
};
LOBOLE_RESULT(StateBodyFaceLook, element, face, color, roughness, metallic)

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
  double volume_mm3;
  std::optional<bool> reference;
  std::optional<uint64_t> mesh;
  std::optional<StateMeshBody> mesh_body;
  std::optional<std::vector<StateBodyFaceLook>> face_appearance;
  std::optional<StateLook> appearance;
};
LOBOLE_RESULT(StateBody, bbox_max, bbox_min, created_by, material, name,
              volume_mm3, reference, mesh, mesh_body, face_appearance,
              appearance)

struct StateCamera {
  double aspect;
  double distance;
  double fov_deg;
  std::array<double, 3> position;
  std::array<double, 3> target;
};
LOBOLE_RESULT(StateCamera, aspect, distance, fov_deg, position, target)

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
  std::string element;
};
LOBOLE_RESULT(StateFeatureFaceLook, color, roughness, metallic, element)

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

// A feature row: the keys every feature's serializer writes, then what
// get_state adds. The rest -- each feature type's own parameters
// (DocumentIO::FeatureToJson, one shape per type), a worm's, wheel's, cam
// profile's or snap hook's `report` and a fitted datum's `fitted` -- is in
// `more`.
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
  remote::FreeObject more;
};
LOBOLE_RESULT_OPEN(StateFeature, type, name, id, material, mass_override,
                   appearance, face_appearance, suppressed, index, error,
                   after_earlier_failure, build, warning,
                   face_appearance_unresolved, stale, stale_reason, follow,
                   template_changed, expanded, recognition)

// What a guarded write names as expect_revision (remote::PartRevision).
struct StateRevision {
  uint64_t instance;
  uint64_t part_id;
  std::string session;
  uint64_t version;
};
LOBOLE_RESULT(StateRevision, instance, part_id, session, version)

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

struct StateSelectionItem {
  std::string kind;
  std::optional<uint64_t> id;
  std::optional<std::vector<uint64_t>> path;
  std::optional<StateElement> element;
};
LOBOLE_RESULT(StateSelectionItem, kind, id, path, element)

struct GetStateAnswer {
  std::vector<StateBody> bodies;
  StateCamera camera;
  bool can_redo;
  bool can_undo;
  std::vector<StateFeature> features;
  uint64_t pending_feature_id;
  RegenSummary regen;
  remote::Nullable<StateRevision> revision;
  int rollback;
  int selected_feature;
  remote::Nullable<StateSelection> selection;
  std::vector<StateSelectionItem> selection_items;
  int view_rollback;
};
LOBOLE_RESULT(GetStateAnswer, bodies, camera, can_redo, can_undo, features,
              pending_feature_id, regen, revision, rollback, selected_feature,
              selection, selection_items, view_rollback)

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
// overrides and the window -- and the path and the GPU list get_settings
// adds. The handler reads the struct back from settings::ToJson and refuses
// a key it has no member for, so a row added to the table without one fails
// the first get_settings rather than going missing.
struct GetSettingsAnswer {
  double autosave_interval;
  std::string calculix_path;
  double converge_auto_s;
  std::vector<std::string> devices;
  std::string git_user_email;
  std::string git_user_name;
  std::string gpu_device;
  bool idle_throttle;
  remote::FreeObject keys;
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
  std::string path;
  int settings_format;
  int shadow_map;
  bool shadows;
  std::string ssao;
  bool terminal_panel;
  double ui_font_scale;
  SettingsWindow window;
  bool zoom_to_cursor;
};
LOBOLE_RESULT(GetSettingsAnswer, autosave_interval, calculix_path,
              converge_auto_s, devices, git_user_email, git_user_name,
              gpu_device, idle_throttle, keys, lock_lights_to_model,
              mesh_representation, nav_invert_wheel, nav_orbit,
              nav_orbit_centre, nav_orbit_speed, nav_pan, nav_pan_speed,
              nav_preset, nav_roll, nav_zoom, nav_zoom_speed, path,
              settings_format, shadow_map, shadows, ssao, terminal_panel,
              ui_font_scale, window, zoom_to_cursor)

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
  std::optional<std::string> folder;
};
LOBOLE_RESULT(PartTabRow, id, index, name, type, folder)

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

struct UiItemsAnswer {
  std::vector<UiItem> items;
};
LOBOLE_RESULT(UiItemsAnswer, items)

} // namespace remote
