// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "remote/RpcResult.h"
#include "remote/results/CommonResults.h"
#include "remote/results/DispatchResults.h"
#include "remote/results/PrintResults.h"

// What the measurement RPCs answer (src/remote/RemoteMeasure.cpp and
// src/remote/RemoteScanCompare.cpp, docs/inspect/README.md). Result structs
// and their field lists only: tools/rpc_results_scan.py reads this file.
namespace remote {

// --- check_geometry ----------------------------------------------------------

// A mesh body's own check: its triangles, and whether it closes.
struct GeometryMeshCheck {
  size_t triangles;
  bool closed;
  size_t boundary_edges;
};
LOBOLE_RESULT(GeometryMeshCheck, triangles, closed, boundary_edges)

// A vertex or edge whose tolerance reaches a face or edge it does not bound.
struct GeometryLooseTolerance {
  std::string kind;
  std::optional<std::string> element;
  double tolerance_mm;
  std::optional<std::array<double, 3>> vertex_mm;
  std::string reason;
};
LOBOLE_RESULT(GeometryLooseTolerance, kind, element, tolerance_mm, vertex_mm,
              reason)

// Deep self-interference check (BOPAlgo_ArgumentAnalyzer on a copy).
struct GeometryDeepCheck {
  bool checked;
  std::vector<std::string> reasons;
};
LOBOLE_RESULT(GeometryDeepCheck, checked, reasons)

struct GeometryBodyCheck {
  int bad_edges;
  int bad_faces;
  int bad_wires;
  size_t body;
  int free_edges;
  std::string name;
  std::vector<std::string> reasons;
  bool valid;
  std::optional<GeometryMeshCheck> mesh;
  std::optional<double> max_tolerance_mm;
  std::optional<std::vector<GeometryLooseTolerance>> loose;
  std::optional<GeometryDeepCheck> deep;
};
LOBOLE_RESULT(GeometryBodyCheck, bad_edges, bad_faces, bad_wires, body,
              free_edges, name, reasons, valid, mesh, max_tolerance_mm, loose,
              deep)

// A Template instance behind its library template.
struct GeometryTemplateChanged {
  uint64_t id;
  std::string name;
  uint64_t revision;
  std::string template_;
};
LOBOLE_RESULT(GeometryTemplateChanged, id, name, revision, template_)

// A Derived copy, or a hole-pattern copy, behind its source.
struct GeometryStaleDerived {
  uint64_t id;
  std::string name;
  std::string source;
};
LOBOLE_RESULT(GeometryStaleDerived, id, name, source)

struct GeometryCheck {
  std::vector<GeometryBodyCheck> bodies;
  std::optional<std::vector<std::vector<std::string>>> body_components;
  size_t body_count;
  std::optional<bool> connected;
  std::vector<RegenFailed> feature_errors;
  bool ok;
  Receipt receipt;
  bool valid;
  std::optional<std::vector<std::string>> warnings;
  std::optional<std::vector<GeometryTemplateChanged>> templates_changed;
  std::optional<std::vector<GeometryStaleDerived>> stale_derived;
  std::optional<GeometryDeepCheck> deep;
};
LOBOLE_RESULT(GeometryCheck, bodies, body_components, body_count, connected,
              feature_errors, ok, receipt, valid, warnings, templates_changed,
              stale_derived, deep)

// --- mass_properties ---------------------------------------------------------

// A box along the bodies' own axes (docs/inspect/README.md#the-oriented-box).
struct MassOrientedBox {
  std::array<double, 3> size;
  std::array<std::array<double, 3>, 3> axes;
  std::array<double, 3> center;
  std::string axes_from;
  std::optional<std::string> note;
};
LOBOLE_RESULT(MassOrientedBox, size, axes, center, axes_from, note)

// A world box measured off the surfaces.
struct MassBox {
  std::array<double, 3> max;
  std::array<double, 3> min;
  std::array<double, 3> size;
};
LOBOLE_RESULT(MassBox, max, min, size)

// A printed total -- a part's, an occurrence's, an assembly's as built
// (which also names the occurrences weighed printed and solid) -- or {why}.
struct MassPrintedTotal {
  std::optional<double> mass_g;
  std::optional<std::array<double, 3>> center_of_mass_mm;
  std::optional<std::array<std::array<double, 3>, 3>> inertia_g_mm2;
  std::optional<bool> estimate;
  std::optional<std::string> why;
  std::optional<std::vector<std::string>> printed;
  std::optional<std::vector<std::string>> solid;
  std::optional<std::map<std::string, double>> by_source;
};
LOBOLE_RESULT(MassPrintedTotal, mass_g, center_of_mass_mm, inertia_g_mm2,
              estimate, why, printed, solid, by_source)

// The override a body was weighed by (set_mass_override).
struct MassOverrideRow {
  std::optional<double> density_kg_m3;
  std::optional<double> mass_g;
  std::string basis;
  std::optional<std::string> note;
};
LOBOLE_RESULT(MassOverrideRow, density_kg_m3, mass_g, basis, note)

// The part's own mass (set_part_mass) a total was weighed by.
struct MassPartMass {
  std::optional<double> mass_g;
  std::optional<bool> from_source;
  std::optional<double> catalogue_mass_g;
  std::string basis;
  std::optional<std::string> note;
};
LOBOLE_RESULT(MassPartMass, mass_g, from_source, catalogue_mass_g, basis, note)

// A body a part simulation's shells lay up.
struct MassLaidUp {
  std::string simulation;
  std::optional<double> solid_mass_g;
};
LOBOLE_RESULT(MassLaidUp, simulation, solid_mass_g)

struct MassBody {
  std::array<double, 3> bbox_max;
  std::array<double, 3> bbox_min;
  size_t body;
  std::array<double, 3> center_of_mass_mm;
  std::array<std::array<double, 3>, 3> inertia;
  std::optional<std::array<std::array<double, 3>, 3>> inertia_g_mm2;
  std::optional<std::string> inertia_why;
  remote::Nullable<double> mass_g;
  std::string material;
  std::string name;
  double surface_area_mm2;
  double volume_mm3;
  std::optional<double> density;
  std::optional<double> volume_uncertainty_mm3;
  std::optional<double> area_uncertainty_mm2;
  std::optional<remote::Nullable<MassPrintedBody>> printed;
  std::optional<remote::Nullable<MassOrientedBox>> obox_mm;
  std::string mass_source;
  std::optional<std::string> basis;
  std::optional<MassOverrideRow> mass_override;
  std::optional<MassLaidUp> laid_up;
};
LOBOLE_RESULT(MassBody, bbox_max, bbox_min, body, center_of_mass_mm, inertia,
              inertia_g_mm2, inertia_why, mass_g, material, name,
              surface_area_mm2, volume_mm3, density, volume_uncertainty_mm3,
              area_uncertainty_mm2, printed, obox_mm, mass_source, basis,
              mass_override, laid_up)

struct MassTotal {
  std::array<double, 3> center_of_mass_mm;
  std::string center_of_mass_from;
  remote::Nullable<double> mass_g;
  double volume_mm3;
  std::optional<std::array<std::array<double, 3>, 3>> inertia_g_mm2;
  std::optional<std::string> inertia_why;
  std::optional<MassPrintedTotal> printed;
  std::optional<std::vector<std::string>> overridden;
  std::optional<std::vector<std::string>> laid_up;
  std::optional<std::map<std::string, double>> by_source;
  std::optional<MassPartMass> part_mass;
  std::optional<std::vector<std::string>> unknown;
};
LOBOLE_RESULT(MassTotal, center_of_mass_mm, center_of_mass_from, mass_g,
              volume_mm3, inertia_g_mm2, inertia_why, printed, overridden,
              laid_up, by_source, part_mass, unknown)

// An assembly's occurrence, weighed in world space.
struct MassOccurrence {
  std::array<double, 3> center_of_mass_mm;
  std::string center_of_mass_from;
  remote::Nullable<double> mass_g;
  std::string name;
  uint64_t occurrence;
  uint64_t part_id;
  std::optional<std::array<std::array<double, 3>, 3>> inertia_g_mm2;
  std::optional<std::string> inertia_why;
  double volume_mm3;
  std::string mass_from;
  std::optional<MassPrintedTotal> printed;
  std::optional<std::vector<std::string>> overridden;
  std::optional<std::vector<std::string>> laid_up;
};
LOBOLE_RESULT(MassOccurrence, center_of_mass_mm, center_of_mass_from, mass_g,
              name, occurrence, part_id, inertia_g_mm2, inertia_why, volume_mm3,
              mass_from, printed, overridden, laid_up)

// A mass item as weighed (docs/assemblies/README.md#mass-items).
struct MassItemRow {
  uint64_t id;
  std::string name;
  std::optional<std::string> path;
  double mass_g;
  std::string basis;
  std::optional<std::string> note;
  std::string place;
  std::optional<std::array<double, 3>> center_of_mass_mm;
  std::optional<double> factor;
  std::optional<bool> hidden;
  std::optional<std::string> why;
};
LOBOLE_RESULT(MassItemRow, id, name, path, mass_g, basis, note, place,
              center_of_mass_mm, factor, hidden, why)

// A group's, the ungrouped rest's or a selection's share of an assembly's
// mass (docs/assemblies/README.md#mass-groups).
struct MassShareRow {
  // a group's
  std::optional<uint64_t> id;
  std::string name;
  remote::Nullable<double> mass_g;
  std::optional<std::array<double, 3>> center_of_mass_mm;
  std::optional<std::array<std::array<double, 3>, 3>> inertia_g_mm2;
  std::optional<std::map<std::string, double>> by_source;
  std::optional<double> bought_g;
  std::optional<double> made_g;
  std::optional<double> unsourced_g;
  int leaves;
  int items;
  std::optional<std::vector<std::string>> unknown;
};
LOBOLE_RESULT(MassShareRow, id, name, mass_g, center_of_mass_mm, inertia_g_mm2,
              by_source, bought_g, made_g, unsourced_g, leaves, items, unknown)

struct MassProperties {
  std::optional<std::vector<MassBody>> bodies;
  std::optional<std::vector<std::string>> warnings;
  remote::Nullable<MassBox> bbox_mm;
  remote::Nullable<MassOrientedBox> obox_mm;
  MassTotal total;
  std::optional<std::vector<MassOccurrence>> occurrences;
  std::optional<std::vector<std::string>> skipped;
  std::optional<std::vector<MassItemRow>> items;
  std::optional<std::vector<MassShareRow>> groups;
  std::optional<MassShareRow> ungrouped;
  std::optional<MassShareRow> selection;
};
LOBOLE_RESULT(MassProperties, bodies, warnings, bbox_mm, obox_mm, total,
              occurrences, skipped, items, groups, ungrouped, selection)

// --- read_round, read_thread -------------------------------------------------

// Each reading's AIC above the best.
struct RoundWorse {
  double round;
  double chamfer;
  double sharp;
};
LOBOLE_RESULT(RoundWorse, round, chamfer, sharp)

struct RoundReadingRow {
  std::string verdict;
  std::optional<double> radius_mm;
  std::optional<remote::Nullable<double>> sigma_mm;
  std::optional<std::array<double, 2>> chamfer_mm;
  double angle_deg;
  std::vector<std::string> also_fits;
  RoundWorse worse;
  double noise_mm;
  double window_mm;
  size_t points;
  std::array<double, 3> edge_dir;
  std::array<double, 3> corner_mm;
};
LOBOLE_RESULT(RoundReadingRow, verdict, radius_mm, sigma_mm, chamfer_mm,
              angle_deg, also_fits, worse, noise_mm, window_mm, points,
              edge_dir, corner_mm)

struct ThreadReadingRow {
  double pitch_mm;
  double pitch_sigma_mm;
  double major_diameter_mm;
  double minor_diameter_mm;
  double flank_deg;
  std::string hand;
  bool internal;
  int windows_agree;
  int windows;
  double phase_share;
  std::string nearest;
  double nearest_major_mm;
  double nearest_pitch_mm;
  std::array<double, 3> axis_point_mm;
  std::array<double, 3> axis_dir;
  double length_mm;
};
LOBOLE_RESULT(ThreadReadingRow, pitch_mm, pitch_sigma_mm, major_diameter_mm,
              minor_diameter_mm, flank_deg, hand, internal, windows_agree,
              windows, phase_share, nearest, nearest_major_mm, nearest_pitch_mm,
              axis_point_mm, axis_dir, length_mm)

// --- fit_primitive -----------------------------------------------------------

// A kind auto grew: its area and rms, or why it did not fit.
struct FitTried {
  std::string kind;
  bool fitted;
  std::optional<double> area_mm2;
  std::optional<double> rms_mm;
  std::optional<std::string> why;
};
LOBOLE_RESULT(FitTried, kind, fitted, area_mm2, rms_mm, why)

struct FitPrimitiveRow {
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
  uint64_t feature_id;
};
LOBOLE_RESULT(FitPrimitiveRow, kind, origin_mm, normal, axis, apex_mm,
              centre_mm, radius_mm, half_angle_deg, major_radius_mm,
              minor_radius_mm, concave, rms_mm, max_mm, sigma_mm, form_mm, used,
              clip_sigma, diameter_min_mm, diameter_max_mm, length_mm, arc_deg,
              extent_mm, warnings, seeds_tried, tolerance_mm, triangles,
              area_mm2, body, seed_distance_mm, tried, feature_id)

// --- list_elements -----------------------------------------------------------

// A piece of a face or edge an operation split
// (docs/modeling/toponaming.md#split-pieces).
struct ElementPiece {
  std::string of;
  std::vector<std::string> bounded_by;
  bool ordinal;
};
LOBOLE_RESULT(ElementPiece, of, bounded_by, ordinal)

// A named face: a B-Rep face with what made it and its geometry, or a mesh
// body's one element with what its triangles are.
struct ElementFace {
  int index;
  std::string name;
  std::optional<uint64_t> made_by;
  std::optional<std::string> role;
  std::optional<uint64_t> entity;
  std::optional<std::string> instance;
  std::optional<std::vector<uint64_t>> derived;
  std::optional<ElementPiece> piece;
  std::optional<std::string> kind;
  std::optional<double> area_mm2;
  std::optional<std::array<double, 3>> centroid;
  std::optional<std::array<double, 3>> normal;
  std::optional<double> radius;
  std::optional<std::array<double, 3>> axis;
  std::optional<std::array<double, 3>> inside_point;
  std::optional<double> inset_mm;
  std::optional<size_t> triangles;
  std::optional<size_t> vertices;
  std::optional<size_t> components;
  std::optional<bool> closed;
  std::optional<size_t> boundary_loops;
  std::optional<double> longest_loop_mm;
  std::optional<double> median_edge_mm;
};
LOBOLE_RESULT(ElementFace, index, name, made_by, role, entity, instance,
              derived, piece, kind, area_mm2, centroid, normal, radius, axis,
              inside_point, inset_mm, triangles, vertices, components, closed,
              boundary_loops, longest_loop_mm, median_edge_mm)

// A named edge: what made it, the faces it joins, and its geometry.
struct ElementEdge {
  int index;
  std::string name;
  uint64_t made_by;
  std::string role;
  std::optional<uint64_t> entity;
  std::optional<std::string> instance;
  std::optional<std::vector<uint64_t>> derived;
  std::optional<ElementPiece> piece;
  std::optional<std::vector<std::string>> faces;
  std::optional<bool> smooth;
  std::optional<std::string> kind;
  std::optional<double> length_mm;
  std::optional<double> radius;
  std::optional<std::array<double, 3>> midpoint;
};
LOBOLE_RESULT(ElementEdge, index, name, made_by, role, entity, instance,
              derived, piece, faces, smooth, kind, length_mm, radius, midpoint)

struct ElementBody {
  size_t body;
  uint64_t created_by;
  std::vector<ElementEdge> edges;
  std::vector<ElementFace> faces;
  uint64_t job_part;
  std::string name;
  int unnamed_faces;
  std::optional<double> thinnest_wall_mm;
};
LOBOLE_RESULT(ElementBody, body, created_by, edges, faces, job_part, name,
              unnamed_faces, thinnest_wall_mm)

struct ElementList {
  std::vector<ElementBody> bodies;
  std::optional<size_t> matched_edges;
  std::optional<size_t> matched_faces;
  std::optional<std::string> why;
};
LOBOLE_RESULT(ElementList, bodies, matched_edges, matched_faces, why)

// --- curve_points, tube_schedule ---------------------------------------------

struct CurvePoints {
  std::vector<double> at_mm;
  uint64_t curve;
  std::string kind;
  double length_mm;
  std::string name;
  std::vector<std::array<double, 3>> points;
};
LOBOLE_RESULT(CurvePoints, at_mm, curve, kind, length_mm, name, points)

// A member's bend, judged against the stock or a bare ratio.
struct TubeBendRow {
  int index;
  double angle_deg;
  double radius_mm;
  double straight_before_mm;
  double roll_deg;
  std::optional<double> radius_over_diameter;
  std::optional<double> min_radius_mm;
  std::optional<bool> tight;
  std::optional<std::string> tight_rule;
};
LOBOLE_RESULT(TubeBendRow, index, angle_deg, radius_mm, straight_before_mm,
              roll_deg, radius_over_diameter, min_radius_mm, tight, tight_rule)

struct TubeMemberRow {
  std::vector<TubeBendRow> bends;
  std::vector<std::string> bodies;
  uint64_t curve;
  double cut_length_mm;
  double length_mm;
  std::string name;
  std::optional<double> outer_diameter_mm;
  double path_length_mm;
  int quantity;
  std::optional<double> wall_mm;
  std::optional<double> coped_off_mm;
};
LOBOLE_RESULT(TubeMemberRow, bends, bodies, curve, cut_length_mm, length_mm,
              name, outer_diameter_mm, path_length_mm, quantity, wall_mm,
              coped_off_mm)

struct TubeSchedule {
  int count;
  int members;
  std::vector<TubeMemberRow> tubes;
};
LOBOLE_RESULT(TubeSchedule, count, members, tubes)

// --- min_radius --------------------------------------------------------------

struct MinRadiusElement {
  uint64_t feature_id;
  std::string element;
};
LOBOLE_RESULT(MinRadiusElement, feature_id, element)

struct MinRadiusRow {
  std::optional<double> radius_mm;
  std::optional<bool> sharp;
  std::optional<std::array<double, 3>> at_mm;
  std::optional<std::array<double, 3>> normal;
  std::optional<std::string> body;
  std::optional<int> face_index;
  std::optional<int> edge_index;
  std::optional<MinRadiusElement> element;
  size_t faces;
  size_t edges;
  std::optional<bool> none;
  std::optional<std::string> why;
  // With covered_in: the fasteners that assembly seats on the part, and
  // the sharp edges their heads, nuts and washers covered.
  std::optional<size_t> fasteners;
  std::optional<size_t> covered_edges;
};
LOBOLE_RESULT(MinRadiusRow, radius_mm, sharp, at_mm, normal, body, face_index,
              edge_index, element, faces, edges, none, why, fasteners,
              covered_edges)

// --- compare_scan, set_scan_deviation ----------------------------------------

struct ScanRef {
  uint64_t feature_id;
  std::string name;
  size_t vertices;
};
LOBOLE_RESULT(ScanRef, feature_id, name, vertices)

struct ScanBodyRef {
  uint64_t feature_id;
  std::string name;
};
LOBOLE_RESULT(ScanBodyRef, feature_id, name)

// A region of the scan, world mm.
struct ScanBox {
  std::array<double, 3> min;
  std::array<double, 3> max;
};
LOBOLE_RESULT(ScanBox, min, max)

// The body's face at a hotspot's peak, by its stable name.
struct ScanHotspotElement {
  uint64_t feature_id;
  std::string name;
};
LOBOLE_RESULT(ScanHotspotElement, feature_id, name)

// Vertices past the tolerance, grouped; `box_mm` is [lo, hi].
struct ScanHotspot {
  std::array<double, 3> at_mm;
  double depth_mm;
  double area_mm2;
  std::string kind;
  size_t vertices;
  std::array<std::array<double, 3>, 2> box_mm;
  std::optional<int> body_index;
  std::optional<int> face;
  std::optional<ScanHotspotElement> element;
};
LOBOLE_RESULT(ScanHotspot, at_mm, depth_mm, area_mm2, kind, vertices, box_mm,
              body_index, face, element)

struct ScanComparison {
  ScanRef scan;
  ScanBodyRef body;
  double tolerance_mm = 0.0;
  std::string tolerance_from;
  double noise_mm = 0.0;
  double floor_mm = 0.0;
  double within = 0.0;
  double mean_mm = 0.0;
  double rms_mm = 0.0;
  double p95_mm = 0.0;
  double min_mm = 0.0;
  double max_mm = 0.0;
  double no_scan = 0.0;
  double unmatched = 0.0;
  double opposed = 0.0;
  double reach_mm = 0.0;
  size_t hotspot_count = 0;
  size_t feature_count = 0;
  std::vector<ScanHotspot> hotspots;
  std::optional<ScanBox> box_mm;
  std::optional<double> box_share;
  Receipt receipt;
};
LOBOLE_RESULT(ScanComparison, scan, body, tolerance_mm, tolerance_from,
              noise_mm, floor_mm, within, mean_mm, rms_mm, p95_mm, min_mm,
              max_mm, no_scan, unmatched, opposed, reach_mm, hotspot_count,
              feature_count, hotspots, box_mm, box_share, receipt)

// set_scan_deviation: compare_scan's answer with `shown`, or {cleared}.
struct ScanDeviationShown {
  std::optional<bool> shown;
  std::optional<bool> cleared;
  std::optional<ScanRef> scan;
  std::optional<ScanBodyRef> body;
  std::optional<double> tolerance_mm;
  std::optional<std::string> tolerance_from;
  std::optional<double> noise_mm;
  std::optional<double> floor_mm;
  std::optional<double> within;
  std::optional<double> mean_mm;
  std::optional<double> rms_mm;
  std::optional<double> p95_mm;
  std::optional<double> min_mm;
  std::optional<double> max_mm;
  std::optional<double> no_scan;
  std::optional<double> unmatched;
  std::optional<double> opposed;
  std::optional<double> reach_mm;
  std::optional<size_t> hotspot_count;
  std::optional<size_t> feature_count;
  std::optional<std::vector<ScanHotspot>> hotspots;
  std::optional<ScanBox> box_mm;
  std::optional<double> box_share;
  std::optional<Receipt> receipt;
};
LOBOLE_RESULT(ScanDeviationShown, shown, cleared, scan, body, tolerance_mm,
              tolerance_from, noise_mm, floor_mm, within, mean_mm, rms_mm,
              p95_mm, min_mm, max_mm, no_scan, unmatched, opposed, reach_mm,
              hotspot_count, feature_count, hotspots, box_mm, box_share,
              receipt)

// --- list_sections, grow_faces -----------------------------------------------

// A cut's source, named the way the tool window names it.
struct SectionSource {
  std::string kind;
  std::optional<uint64_t> feature_id;
  std::optional<std::string> element;
  std::optional<uint64_t> plane_id;
  std::optional<bool> resolved;
  std::optional<std::string> base_plane;
};
LOBOLE_RESULT(SectionSource, kind, feature_id, element, plane_id, resolved,
              base_plane)

struct SectionRow {
  double d;
  uint64_t id;
  std::array<double, 3> normal;
  double offset;
  bool reverse;
  SectionSource source;
  double tilt_u;
  double tilt_v;
  std::optional<std::vector<std::string>> uncapped;
  std::optional<std::string> uncapped_why;
  bool visible;
};
LOBOLE_RESULT(SectionRow, d, id, normal, offset, reverse, source, tilt_u,
              tilt_v, uncapped, uncapped_why, visible)

struct SectionList {
  std::vector<SectionRow> sections;
};
LOBOLE_RESULT(SectionList, sections)

struct GrownFace {
  uint64_t feature_id;
  std::string element;
};
LOBOLE_RESULT(GrownFace, feature_id, element)

struct GrownFaces {
  std::vector<GrownFace> faces;
  std::vector<std::string> added;
  remote::Nullable<std::array<double, 3>> host_normal;
};
LOBOLE_RESULT(GrownFaces, faces, added, host_normal)

// --- sections: the viewport's cuts and `section` ----------------------------

// set_section: the cut made and which half it keeps; nothing when it
// cleared them.
struct SectionSet {
  std::optional<uint64_t> id;
  std::optional<double> offset;
  std::optional<bool> reverse;
  std::optional<std::string> keeps;
};
LOBOLE_RESULT(SectionSet, id, offset, reverse, keeps)

// add_section, update_section: the cut as it now stands, and its plane
// (n . x = d).
struct SectionPlaced {
  uint64_t id;
  double offset;
  double tilt_u;
  double tilt_v;
  bool reverse;
  bool visible;
  std::array<double, 3> normal;
  double d;
};
LOBOLE_RESULT(SectionPlaced, id, offset, tilt_u, tilt_v, reverse, visible,
              normal, d)

struct SectionAlong {
  std::array<double, 3> direction;
  double extent_mm;
  double across_mm;
};
LOBOLE_RESULT(SectionAlong, direction, extent_mm, across_mm)

// The smallest rectangle round the cut, in the plane's axes.
struct SectionExtentsRow {
  double length_mm;
  double width_mm;
  double angle_deg;
  std::array<double, 3> long_axis;
  std::array<double, 3> center_mm;
  std::array<double, 3> u_axis;
  std::array<double, 3> v_axis;
  double chord_mm;
  std::optional<SectionAlong> along;
};
LOBOLE_RESULT(SectionExtentsRow, length_mm, width_mm, angle_deg, long_axis,
              center_mm, u_axis, v_axis, chord_mm, along)

struct SectionSegmentRow {
  std::string kind;
  std::array<double, 3> from;
  std::array<double, 3> to;
  std::optional<std::array<double, 3>> center;
  std::optional<double> radius;
};
LOBOLE_RESULT(SectionSegmentRow, kind, from, to, center, radius)

struct SectionLoopRow {
  bool outer;
  std::vector<SectionSegmentRow> segments;
};
LOBOLE_RESULT(SectionLoopRow, outer, segments)

struct SectionRegionRow {
  double area_mm2;
  std::array<double, 3> centroid;
  std::optional<std::vector<SectionLoopRow>> loops;
};
LOBOLE_RESULT(SectionRegionRow, area_mm2, centroid, loops)

// section: the cut's area, its extents (null when it cuts nothing), what it
// rings, and its islands when asked.
struct SectionAnswer {
  double area_mm2;
  std::optional<std::vector<std::string>> open_meshes;
  std::optional<std::string> open_meshes_note;
  std::optional<double> offset;
  remote::Nullable<SectionExtentsRow> extents;
  std::optional<double> enclosed_area_mm2;
  std::optional<std::string> enclosed_note;
  std::optional<std::vector<SectionRegionRow>> regions;
  std::optional<size_t> region_count;
};
LOBOLE_RESULT(SectionAnswer, area_mm2, open_meshes, open_meshes_note, offset,
              extents, enclosed_area_mm2, enclosed_note, regions, region_count)

// --- frames and snapshots ----------------------------------------------------

// frame: a frame's origin and axes, and its matrix (column-major).
struct FrameAnswer {
  std::array<double, 3> origin;
  std::array<double, 3> x;
  std::array<double, 3> y;
  std::array<double, 3> z;
  std::string space;
  std::string source;
  std::array<double, 16> matrix;
  std::optional<std::string> occurrence;
};
LOBOLE_RESULT(FrameAnswer, origin, x, y, z, space, source, matrix, occurrence)

// clear_geometry_delta.
struct GeometryDeltaCleared {
  bool cleared;
};
LOBOLE_RESULT(GeometryDeltaCleared, cleared)

// validate_snapshot: the revision still stands.
struct SnapshotValid {
  bool valid;
  StateRevision revision;
};
LOBOLE_RESULT(SnapshotValid, valid, revision)

struct SnapshotElementRef {
  uint64_t feature_id;
  std::string element;
};
LOBOLE_RESULT(SnapshotElementRef, feature_id, element)

// An edge of the body, measured as asked.
struct SnapshotElement {
  int index;
  std::string kind;
  SnapshotElementRef ref;
  std::optional<double> radius;
  std::optional<double> length_mm;
  std::optional<std::array<double, 3>> midpoint;
  std::optional<std::array<double, 3>> center;
};
LOBOLE_RESULT(SnapshotElement, index, kind, ref, radius, length_mm, midpoint,
              center)

// geometry_snapshot: one body's edges, at a revision.
struct GeometrySnapshot {
  StateRevision revision;
  size_t body;
  std::string space;
  std::vector<SnapshotElement> elements;
};
LOBOLE_RESULT(GeometrySnapshot, revision, body, space, elements)

// --- query_geometry
// ---------------------------------------------------------------

// A face beside an edge matched with blend_measures: how wide the face is
// across from the edge and where that width ends, and the radius of a
// concave face there.
struct BlendFace {
  int index;
  std::optional<std::string> element;
  std::optional<double> width_mm;
  std::optional<int> width_ends_at;
  std::optional<double> concave_radius_mm;
};
LOBOLE_RESULT(BlendFace, index, element, width_mm, width_ends_at,
              concave_radius_mm)

// A matched element: a face (centroid, area_mm2, normal) or an edge
// (midpoint, length_mm and, with blend_measures, what a blend on it is
// sized against).
struct GeometryMatch {
  int body;
  int index;
  std::string kind;
  uint64_t created_by;
  std::optional<std::array<double, 3>> centroid;
  std::optional<std::array<double, 3>> midpoint;
  std::optional<double> area_mm2;
  std::optional<std::array<double, 3>> normal;
  std::optional<double> length_mm;
  std::optional<double> radius;
  std::optional<std::array<double, 3>> axis;
  std::optional<std::string> element;
  std::optional<double> dihedral_deg;
  std::optional<double> tolerance_mm;
  std::optional<double> min_curvature_radius_mm;
  // The same radius, positive where the face bulges out of the solid and
  // negative where it is hollowed into it
  // (Measure::SignedMinCurvatureRadiusAt).
  std::optional<double> min_curvature_radius_signed_mm;
  std::optional<std::vector<BlendFace>> faces;
};
LOBOLE_RESULT(GeometryMatch, body, index, kind, created_by, centroid, midpoint,
              area_mm2, normal, length_mm, radius, axis, element, dihedral_deg,
              tolerance_mm, min_curvature_radius_mm,
              min_curvature_radius_signed_mm, faces)

// query_geometry: how many matched, the first max_results of them, and,
// with expected_count, whether the count is the one expected.
struct GeometryQueryAnswer {
  size_t count;
  std::vector<GeometryMatch> matches;
  bool truncated;
  std::optional<size_t> expected_count;
  std::optional<bool> ok;
};
LOBOLE_RESULT(GeometryQueryAnswer, count, matches, truncated, expected_count,
              ok)

// --- compare_geometry
// -------------------------------------------------------------

struct CompareCensus {
  int reference;
  int candidate;
};
LOBOLE_RESULT(CompareCensus, reference, candidate)

// compare_geometry: size, placement and the face/edge census always; with
// metrics "all" the overlap (iou, dice, precision, recall and the diff
// volumes), absent rather than zero under metrics "volume".
struct CompareGeometryAnswer {
  std::string metrics;
  double volume_ratio;
  double center_offset;
  double bbox_iou;
  double volume_reference;
  double volume_candidate;
  double surface_reference;
  double surface_candidate;
  CompareCensus faces;
  CompareCensus edges;
  std::vector<std::string> verdicts;
  std::optional<std::vector<std::string>> warnings;
  std::optional<double> iou;
  std::optional<double> dice;
  std::optional<double> precision;
  std::optional<double> recall;
  std::optional<double> volume_common;
  std::optional<double> volume_missing;
  std::optional<double> volume_extra;
  Receipt receipt;
  std::optional<std::string> missing_path;
  std::optional<std::string> extra_path;
  std::optional<bool> materialized;
  std::optional<std::string> note;
};
LOBOLE_RESULT(CompareGeometryAnswer, metrics, volume_ratio, center_offset,
              bbox_iou, volume_reference, volume_candidate, surface_reference,
              surface_candidate, faces, edges, verdicts, warnings, iou, dice,
              precision, recall, volume_common, volume_missing, volume_extra,
              receipt, missing_path, extra_path, materialized, note)

// --- measure
// ----------------------------------------------------------------------

// A point given on a body (point_mm), snapped onto its surface: where, how
// far it moved, and that distance signed (negative inside the material).
struct MeasureSnap {
  std::array<double, 3> point_mm;
  double moved_mm;
  bool inside;
  double signed_mm;
};
LOBOLE_RESULT(MeasureSnap, point_mm, moved_mm, inside, signed_mm)

// measure: a thing's own measure (an element's area or length, shape kind
// and radius; a solid's or a mesh body's volume, area and size; a datum),
// or between two things the distance, closest points and signed delta,
// whether they clash, and the angle -- the keys of what was measured, the
// others absent.
struct MeasureAnswer {
  std::optional<std::string> kind;
  std::optional<std::string> shape;
  std::optional<std::string> name;
  std::optional<double> area_mm2;
  std::optional<double> length_mm;
  std::optional<double> radius;
  std::optional<double> diameter;
  std::optional<std::array<double, 3>> axis;
  std::optional<remote::Nullable<double>> volume_mm3;
  std::optional<double> surface_area_mm2;
  std::optional<std::array<double, 3>> size;
  std::optional<size_t> solids;
  std::optional<size_t> triangles;
  std::optional<size_t> components;
  std::optional<bool> closed;
  std::optional<size_t> boundary_loops;
  std::optional<std::string> volume_refused;
  std::optional<double> longest_loop_mm;
  std::optional<std::string> datum;
  std::optional<std::array<double, 3>> origin_mm;
  std::optional<std::array<double, 3>> normal;
  std::optional<std::array<double, 3>> direction;
  std::optional<double> distance;
  std::optional<std::string> distance_kind;
  std::optional<std::array<double, 3>> point_a;
  std::optional<std::array<double, 3>> point_b;
  std::optional<std::array<double, 3>> delta;
  std::optional<double> signed_mm;
  std::optional<std::string> mode;
  std::optional<double> deflection_mm;
  std::optional<double> tolerance_mm;
  std::optional<bool> within;
  std::optional<double> within_mm;
  std::optional<double> overlap_volume_mm3;
  std::optional<bool> clash;
  std::optional<double> angle;
  std::optional<double> angle_deg;
  std::optional<double> acute;
  std::optional<bool> parallel;
  std::optional<bool> perpendicular;
  std::optional<std::string> basis;
  std::optional<MeasureSnap> snapped_a;
  std::optional<MeasureSnap> snapped_b;
};
LOBOLE_RESULT(MeasureAnswer, kind, shape, name, area_mm2, length_mm, radius,
              diameter, axis, volume_mm3, surface_area_mm2, size, solids,
              triangles, components, closed, boundary_loops, volume_refused,
              longest_loop_mm, datum, origin_mm, normal, direction, distance,
              distance_kind, point_a, point_b, delta, signed_mm, mode,
              deflection_mm, tolerance_mm, within, within_mm,
              overlap_volume_mm3, clash, angle, angle_deg, acute, parallel,
              perpendicular, basis, snapped_a, snapped_b)

} // namespace remote
