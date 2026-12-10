// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "remote/RpcResult.h"
#include "remote/results/CommonResults.h"

// What the FEM simulation and study RPCs answer
// (src/remote/RemoteSimulation.cpp, docs/simulation/README.md). Result
// structs and their field lists only: tools/rpc_results_scan.py reads this
// file.
namespace remote {

// --- shared pieces -----------------------------------------------------------

// Something named by its id: a part, a datum, the feature that made a face.
struct SimNamedRef {
  uint64_t id;
  std::string name;
};
LOBOLE_RESULT(SimNamedRef, id, name)

// A face by the body's feature and its stable name.
struct SimFaceRef {
  uint64_t feature_id;
  std::string element;
};
LOBOLE_RESULT(SimFaceRef, feature_id, element)

// An assembly study's occurrence and its role in it: `friction` for a
// contact, `mesh_size` where it has its own.
struct SimParticipantRow {
  uint64_t occurrence;
  std::string name;
  std::string role;
  std::optional<double> friction;
  std::optional<double> mesh_size;
};
LOBOLE_RESULT(SimParticipantRow, occurrence, name, role, friction, mesh_size)

// --- list_simulations --------------------------------------------------------

struct SimSubjectRef {
  std::string type;
  uint64_t id;
  std::string name;
  bool present;
};
LOBOLE_RESULT(SimSubjectRef, type, id, name, present)

struct SimStudyBrief {
  uint64_t id;
  std::string name;
  std::string type;
  bool shares_mesh;
};
LOBOLE_RESULT(SimStudyBrief, id, name, type, shares_mesh)

struct SimStored {
  size_t results;
  size_t meshes;
};
LOBOLE_RESULT(SimStored, results, meshes)

// A feature the simulation suppresses; `part` when it is another part's (an
// assembly's).
struct SimSuppressedRow {
  uint64_t feature;
  std::string name;
  std::optional<SimNamedRef> part;
};
LOBOLE_RESULT(SimSuppressedRow, feature, name, part)

// The symmetry cut: on a datum plane or a planar face.
struct SimSymmetry {
  bool flip;
  std::optional<SimNamedRef> datum;
  std::optional<SimFaceRef> face;
};
LOBOLE_RESULT(SimSymmetry, flip, datum, face)

// One ply of a laminate (DocumentIO::LayupToJson); `core` only for a core.
struct SimLayupPly {
  std::string material;
  double thickness_mm;
  double angle_deg;
  std::optional<bool> core;
};
LOBOLE_RESULT(SimLayupPly, material, thickness_mm, angle_deg, core)

// A ply material as set: its stiffnesses, density and, when given, its
// strengths (a core's shear strength isotropic or by direction).
struct SimPlyMaterial {
  double e1_gpa;
  double e2_gpa;
  double g12_gpa;
  double nu12;
  double g13_gpa;
  double g23_gpa;
  double density_kg_m3;
  std::optional<double> xt_mpa;
  std::optional<double> xc_mpa;
  std::optional<double> yt_mpa;
  std::optional<double> yc_mpa;
  std::optional<double> s12_mpa;
  std::optional<double> tau_mpa;
  std::optional<double> tau_l_mpa;
  std::optional<double> tau_w_mpa;
  std::optional<double> e3_gpa;
};
LOBOLE_RESULT(SimPlyMaterial, e1_gpa, e2_gpa, g12_gpa, nu12, g13_gpa, g23_gpa,
              density_kg_m3, xt_mpa, xc_mpa, yt_mpa, yc_mpa, s12_mpa, tau_mpa,
              tau_l_mpa, tau_w_mpa, e3_gpa)

// A shell's laminate as set: `materials` is keyed by the names the caller
// gave its ply materials.
struct SimLayup {
  std::array<double, 3> reference_direction;
  std::map<std::string, SimPlyMaterial> materials;
  std::vector<SimLayupPly> plies;
};
LOBOLE_RESULT(SimLayup, reference_direction, materials, plies)

// A face of the planned shell and its wall (remote::ShellPlanOf).
struct SimShellPlanFace {
  int face;
  double thickness_mm;
  std::optional<double> over_fill;
  std::optional<std::string> element;
};
LOBOLE_RESULT(SimShellPlanFace, face, thickness_mm, over_fill, element)

// A face of the body the shell does not model.
struct SimShellLeftOut {
  int face;
  double area_mm2;
  std::optional<std::string> element;
  std::optional<std::string> feature;
  bool continues;
};
LOBOLE_RESULT(SimShellLeftOut, face, area_mm2, element, feature, continues)

// What a shell region resolves to on the part now.
struct SimShellPlan {
  std::string body;
  std::vector<SimShellPlanFace> faces;
  double modelled_volume_mm3;
  double body_volume_mm3;
  double filled_volume_mm3;
  std::vector<SimShellLeftOut> left_out;
  std::string note;
};
LOBOLE_RESULT(SimShellPlan, body, faces, modelled_volume_mm3, body_volume_mm3,
              filled_volume_mm3, left_out, note)

// A shell region as set, and what it resolves to (or why it does not).
struct SimShellRow {
  std::optional<std::string> body;
  std::vector<SimFaceRef> faces;
  std::optional<double> thickness_mm;
  std::optional<std::string> thickness_mm_expr;
  bool measured;
  std::optional<bool> smooth;
  std::optional<SimLayup> layup;
  std::optional<std::vector<std::string>> tie;
  std::optional<SimShellPlan> resolved;
  std::optional<std::string> error;
};
LOBOLE_RESULT(SimShellRow, body, faces, thickness_mm, thickness_mm_expr,
              measured, smooth, layup, tie, resolved, error)

struct SimGeometryRow {
  std::vector<SimSuppressedRow> suppressed;
  remote::Nullable<SimSymmetry> symmetry;
  std::vector<SimShellRow> shells;
};
LOBOLE_RESULT(SimGeometryRow, suppressed, symmetry, shells)

// A simulation tab: what it analyses, its mesh, studies and geometry.
struct SimulationRow {
  uint64_t id;
  std::string name;
  bool active;
  SimSubjectRef subject;
  uint64_t configuration;
  std::optional<std::string> configuration_name;
  double mesh_size_mm;
  std::optional<std::string> mesh_size_mm_expr;
  std::optional<std::vector<SimParticipantRow>> participants;
  std::vector<SimStudyBrief> studies;
  SimStored stored;
  SimGeometryRow geometry;
};
LOBOLE_RESULT(SimulationRow, id, name, active, subject, configuration,
              configuration_name, mesh_size_mm, mesh_size_mm_expr, participants,
              studies, stored, geometry)

struct SimulationList {
  std::vector<SimulationRow> simulations;
};
LOBOLE_RESULT(SimulationList, simulations)

// --- check_sim_geometry ------------------------------------------------------

struct SimCheckBody {
  std::string name;
  double element_size_mm;
  int faces;
  int edges;
};
LOBOLE_RESULT(SimCheckBody, name, element_size_mm, faces, edges)

// A feature too small for the mesh: `through` (material | air) for a gap.
struct SimCheckFinding {
  std::string kind;
  std::string body;
  double size_mm;
  double element_size_mm;
  std::optional<std::string> element;
  std::optional<std::string> other_element;
  std::optional<SimNamedRef> feature;
  bool suppressible;
  std::optional<std::string> through;
  std::array<double, 3> at_mm;
};
LOBOLE_RESULT(SimCheckFinding, kind, body, size_mm, element_size_mm, element,
              other_element, feature, suppressible, through, at_mm)

struct SimGeometryCheckAnswer {
  uint64_t study;
  std::vector<SimCheckBody> bodies;
  std::vector<SimCheckFinding> findings;
  std::optional<bool> gaps_skipped;
  std::optional<std::string> note;
};
LOBOLE_RESULT(SimGeometryCheckAnswer, study, bodies, findings, gaps_skipped,
              note)

// --- list_studies ------------------------------------------------------------

// Part of a face a load acts on: a band between two planes.
struct StudyRegionBand {
  std::array<double, 3> normal;
  double from_mm;
  double to_mm;
};
LOBOLE_RESULT(StudyRegionBand, normal, from_mm, to_mm)

// Part of a face a load acts on: inside a sphere.
struct StudyRegionSphere {
  std::array<double, 3> center_mm;
  double radius_mm;
};
LOBOLE_RESULT(StudyRegionSphere, center_mm, radius_mm)

// A load or support, its values evaluated: the keys its type has.
struct StudyLoadRow {
  uint64_t id;
  std::string type;
  std::optional<uint64_t> contact_with;
  std::optional<std::string> contact_with_name;
  std::optional<SimFaceRef> face;
  std::optional<uint64_t> occurrence;
  std::optional<std::string> occurrence_name;
  std::optional<double> temperature_c;
  std::optional<double> power_w;
  std::optional<double> flux_w_m2;
  std::optional<double> film_w_m2k;
  std::optional<double> ambient_c;
  std::optional<std::string> body;
  std::optional<double> magnitude;
  std::optional<bool> fix_rotation;
  std::optional<double> friction;
  std::optional<std::vector<std::string>> hold;
  std::optional<double> dx_mm;
  std::optional<std::string> dx_mm_expr;
  std::optional<double> dy_mm;
  std::optional<std::string> dy_mm_expr;
  std::optional<double> dz_mm;
  std::optional<std::string> dz_mm_expr;
  std::optional<uint64_t> frame;
  std::optional<std::array<double, 3>> direction;
  std::optional<double> torque_nmm;
  std::optional<std::array<double, 3>> axis_origin_mm;
  std::optional<std::array<double, 3>> axis_dir;
  std::optional<bool> axis_from_face;
  std::optional<double> force_n;
  std::optional<std::array<double, 3>> point_mm;
  std::optional<std::string> case_;
  std::optional<std::variant<StudyRegionBand, StudyRegionSphere>> region;
};
LOBOLE_RESULT(StudyLoadRow, id, type, contact_with, contact_with_name, face,
              occurrence, occurrence_name, temperature_c, power_w, flux_w_m2,
              film_w_m2k, ambient_c, body, magnitude, fix_rotation, friction,
              hold, dx_mm, dx_mm_expr, dy_mm, dy_mm_expr, dz_mm, dz_mm_expr,
              frame, direction, torque_nmm, axis_origin_mm, axis_dir,
              axis_from_face, force_n, point_mm, case_, region)

// A topology study's keep-out: a body by name, or a box.
struct StudyKeepOutRow {
  std::optional<std::string> body;
  std::optional<std::array<double, 3>> box_min;
  std::optional<std::array<double, 3>> box_max;
};
LOBOLE_RESULT(StudyKeepOutRow, body, box_min, box_max)

struct StudyLoadCaseRow {
  std::string name;
  double weight;
};
LOBOLE_RESULT(StudyLoadCaseRow, name, weight)

// A static study of a topology result's shape: `whole` for the design
// domain, else its `threshold`.
struct StudyShapeFrom {
  uint64_t study;
  std::optional<bool> whole;
  std::optional<double> threshold;
};
LOBOLE_RESULT(StudyShapeFrom, study, whole, threshold)

struct StudyNonlinearRow {
  bool large_deformation;
  std::optional<bool> plasticity;
  std::optional<bool> contact;
  std::optional<int> increments;
  std::optional<bool> snap_through;
  std::optional<double> imperfection_mm;
  std::optional<double> deflection_limit_mm;
};
LOBOLE_RESULT(StudyNonlinearRow, large_deformation, plasticity, contact,
              increments, snap_through, imperfection_mm, deflection_limit_mm)

// A study's own material (DocumentIO::StudyMaterialToJson): the rest only
// where stated.
struct StudyMaterialRow {
  double young_gpa;
  double poisson;
  std::optional<double> density_kg_m3;
  std::optional<double> yield_mpa;
  std::optional<double> conductivity_w_mk;
  std::optional<double> expansion_per_k;
};
LOBOLE_RESULT(StudyMaterialRow, young_gpa, poisson, density_kg_m3, yield_mpa,
              conductivity_w_mk, expansion_per_k)

// A thermal load on a structural study: a thermal study's field, or a
// uniform temperature.
struct StudyThermalLoadRow {
  std::optional<uint64_t> from_study;
  std::optional<double> uniform_c;
  std::optional<double> stress_free_c;
};
LOBOLE_RESULT(StudyThermalLoadRow, from_study, uniform_c, stress_free_c)

struct StudyRow {
  std::optional<std::string> converge;
  std::optional<double> filter_radius;
  bool has_results;
  uint64_t id;
  std::optional<size_t> keep_faces;
  std::optional<std::vector<StudyKeepOutRow>> keep_outs;
  std::optional<std::vector<StudyLoadCaseRow>> load_cases;
  std::vector<StudyLoadRow> loads;
  std::optional<int> max_iterations;
  double mesh_size;
  std::string name;
  std::optional<int> num_modes;
  size_t refinements;
  bool stale;
  std::string type;
  std::optional<double> volume_fraction;
  std::optional<StudyShapeFrom> shape_from;
  std::optional<std::string> solver;
  std::optional<StudyNonlinearRow> nonlinear;
  std::optional<std::vector<SimParticipantRow>> participants;
  std::optional<StudyMaterialRow> material;
  std::optional<bool> free;
  std::optional<std::string> keep;
  std::optional<StudyThermalLoadRow> thermal_load;
};
LOBOLE_RESULT(StudyRow, converge, filter_radius, has_results, id, keep_faces,
              keep_outs, load_cases, loads, max_iterations, mesh_size, name,
              num_modes, refinements, stale, type, volume_fraction, shape_from,
              solver, nonlinear, participants, material, free, keep,
              thermal_load)

struct StudyList {
  std::vector<StudyRow> studies;
};
LOBOLE_RESULT(StudyList, studies)

// --- check_topology ----------------------------------------------------------

// One side of the comparison: the static study of the shape, or of the
// solid design domain.
struct TopoCheckSide {
  uint64_t study;
  double max_displacement_mm;
  std::array<double, 3> max_displacement_at;
  double max_von_mises_mpa;
  std::array<double, 3> max_von_mises_at;
  double volume_mm3;
  std::optional<double> factor_of_safety;
  std::optional<double> mass_g;
};
LOBOLE_RESULT(TopoCheckSide, study, max_displacement_mm, max_displacement_at,
              max_von_mises_mpa, max_von_mises_at, volume_mm3, factor_of_safety,
              mass_g)

struct TopoCheckCase {
  double displacement_ratio;
  std::string name;
  TopoCheckSide shape;
  TopoCheckSide solid;
};
LOBOLE_RESULT(TopoCheckCase, displacement_ratio, name, shape, solid)

struct TopoIslandsRow {
  int components;
  std::vector<int> keep_faces;
  bool load_path_broken;
  int tets;
  double volume_mm3;
};
LOBOLE_RESULT(TopoIslandsRow, components, keep_faces, load_path_broken, tets,
              volume_mm3)

// A job started (`started`, `job`), or the comparison from stored results
// (`reused`).
struct TopoCheckAnswer {
  std::optional<uint64_t> job;
  std::optional<std::string> kind;
  std::optional<bool> outlives_client;
  std::optional<bool> running;
  uint64_t shape_study;
  uint64_t solid_study;
  std::optional<bool> started;
  std::optional<std::vector<TopoCheckCase>> cases;
  std::optional<int> dropped_tets;
  std::optional<TopoIslandsRow> islands;
  std::optional<bool> reused;
  std::optional<double> threshold;
  std::optional<double> threshold_lowered_from;
  std::optional<uint64_t> topology;
};
LOBOLE_RESULT(TopoCheckAnswer, job, kind, outlives_client, running, shape_study,
              solid_study, started, cases, dropped_tets, islands, reused,
              threshold, threshold_lowered_from, topology)

// --- check_study -------------------------------------------------------------

// The call that fixes a problem: `params` are that method's, null where the
// caller still has to choose (`note` says what).
struct StudyFixRow {
  std::optional<std::string> method;
  std::optional<remote::FreeObject> params;
  std::optional<std::string> note;
};
LOBOLE_RESULT(StudyFixRow, method, params, note)

struct StudyProblemRow {
  std::optional<std::string> body;
  std::string code;
  std::optional<std::string> face;
  std::optional<StudyFixRow> fix;
  std::optional<uint64_t> load_id;
  std::string message;
};
LOBOLE_RESULT(StudyProblemRow, body, code, face, fix, load_id, message)

struct StudyCheckAnswer {
  bool ok;
  std::vector<StudyProblemRow> problems;
  Receipt receipt;
};
LOBOLE_RESULT(StudyCheckAnswer, ok, problems, receipt)

// --- export_study_inp, sample_study, topo_to_body ----------------------------

struct StudyInpExport {
  std::string body;
  size_t bytes;
  size_t elements;
  size_t nodes;
  std::string path;
};
LOBOLE_RESULT(StudyInpExport, body, bytes, elements, nodes, path)

// The fields at a point: inside an element (`element`, distance 0), else
// at the nearest node. Each field only where the result holds it.
struct StudySample {
  std::string body;
  std::optional<std::array<double, 3>> displacement_mm;
  double distance_mm;
  std::optional<size_t> element;
  bool inside;
  std::array<double, 3> node_at_mm;
  std::optional<double> plastic_strain;
  std::optional<std::array<double, 6>> stress_mpa;
  std::optional<double> temperature_c;
  std::optional<double> von_mises_mpa;
};
LOBOLE_RESULT(StudySample, body, displacement_mm, distance_mm, element, inside,
              node_at_mm, plastic_strain, stress_mpa, temperature_c,
              von_mises_mpa)

struct TopoBodyAnswer {
  std::string part;
  uint64_t part_id;
  std::string path;
  double threshold;
  size_t triangles;
  bool valid;
  double volume_mm3;
  bool watertight;
};
LOBOLE_RESULT(TopoBodyAnswer, part, part_id, path, threshold, triangles, valid,
              volume_mm3, watertight)

// --- the edits ---------------------------------------------------------------
// A study edit changes the simulation, never a part: no regen or digest, and
// the expression requirements the call moved, which the dispatcher attaches
// after the handler.

struct SimEdit {
  std::optional<std::vector<RequirementChange>> requirements;
};
LOBOLE_RESULT(SimEdit, requirements)

// add_simulation, set_simulation: the simulation as list_simulations lists it.
struct SimulationEdited : SimulationRow {
  std::optional<std::vector<RequirementChange>> requirements;
};
LOBOLE_RESULT_EXTENDS(SimulationEdited, SimulationRow, requirements)

// set_sim_geometry: the simulation's geometry step as it now stands.
struct SimGeometryEdited : SimEdit {
  SimGeometryRow geometry;
};
LOBOLE_RESULT_EXTENDS(SimGeometryEdited, SimEdit, geometry)

// add_study: the new study and whose it is; `model` only for a beam study,
// `material` when one was stated.
struct StudyAdded : SimEdit {
  uint64_t id;
  std::string name;
  std::string type;
  SimNamedRef subject;
  std::optional<std::string> model;
  std::optional<StudyMaterialRow> material;
};
LOBOLE_RESULT_EXTENDS(StudyAdded, SimEdit, id, name, type, subject, model,
                      material)

// set_study: on an assembly whose participants it set, the other studies
// that share the table.
struct StudyEdited : SimEdit {
  std::optional<std::vector<uint64_t>> participants_shared_with;
};
LOBOLE_RESULT_EXTENDS(StudyEdited, SimEdit, participants_shared_with)

// add_load: the new load's id.
struct StudyLoadAdded : SimEdit {
  uint64_t id;
};
LOBOLE_RESULT_EXTENDS(StudyLoadAdded, SimEdit, id)

// add_keep_out: the new keep-out's index in the study's list.
struct StudyKeepOutAdded : SimEdit {
  size_t index;
};
LOBOLE_RESULT_EXTENDS(StudyKeepOutAdded, SimEdit, index)

// --- the display -------------------------------------------------------------

// enter_simulation: whether the mode is on, and the study in front.
struct SimulationShown {
  bool active;
  uint64_t study;
};
LOBOLE_RESULT(SimulationShown, active, study)

// set_mesh_display: the view drawn, and whether the mesh is stale.
struct SimMeshDisplay {
  std::string view;
  bool stale;
};
LOBOLE_RESULT(SimMeshDisplay, view, stale)

// set_result_display: the overlay as it now stands; a clamp of the colour
// range is null when off, and `unit` is the field's where it has one.
struct SimResultDisplay {
  std::string field;
  std::string surface;
  double deform_scale;
  int mode;
  int case_;
  double threshold;
  bool markers;
  bool mirror;
  remote::Nullable<double> range_min;
  remote::Nullable<double> range_max;
  std::optional<std::string> unit;
};
LOBOLE_RESULT(SimResultDisplay, field, surface, deform_scale, mode, case_,
              threshold, markers, mirror, range_min, range_max, unit)

// set_topo_ghost: the study whose shape guide is drawn, and whether it is.
struct TopoGhost {
  uint64_t study;
  bool on;
};
LOBOLE_RESULT(TopoGhost, study, on)

// --- the mesh ----------------------------------------------------------------

// The meshing estimate, before or beside the mesh.
struct SimMeshEstimateBrief {
  int64_t tets;
  int64_t nodes;
  uint64_t bytes;
};
LOBOLE_RESULT(SimMeshEstimateBrief, tets, nodes, bytes)

struct SimMeshEstimate : SimMeshEstimateBrief {
  double mean_wall_mm;
  std::optional<double> thinnest_wall_mm;
  std::optional<double> wall_size_mm;
  std::optional<SimMeshEstimateBrief> from_surface;
  std::optional<uint64_t> available_bytes;
};
LOBOLE_RESULT_EXTENDS(SimMeshEstimate, SimMeshEstimateBrief, mean_wall_mm,
                      thinnest_wall_mm, wall_size_mm, from_surface,
                      available_bytes)

struct SimMeshWorstElement {
  int element;
  double quality;
  double shape;
  double scaled_jacobian;
  double size_mm;
  std::array<double, 3> at;
};
LOBOLE_RESULT(SimMeshWorstElement, element, quality, shape, scaled_jacobian,
              size_mm, at)

struct SimMeshSizes {
  double min;
  double mean;
  double max;
};
LOBOLE_RESULT(SimMeshSizes, min, mean, max)

struct SimMeshThinWall {
  std::string face_a;
  std::string face_b;
  double thickness_mm;
  size_t elements;
  std::array<double, 3> at;
};
LOBOLE_RESULT(SimMeshThinWall, face_a, face_b, thickness_mm, elements, at)

struct SimMeshRefinementMiss {
  std::string face;
  double asked_mm;
  double got_mm;
  std::string why;
};
LOBOLE_RESULT(SimMeshRefinementMiss, face, asked_mm, got_mm, why)

struct SimMeshVolume {
  double mesh_mm3;
  double body_mm3;
  double apart_mm3;
  double allowed_mm3;
};
LOBOLE_RESULT(SimMeshVolume, mesh_mm3, body_mm3, apart_mm3, allowed_mm3)

struct SimMeshInterface {
  int member_a;
  int member_b;
  size_t shared_faces;
  std::array<double, 3> at;
};
LOBOLE_RESULT(SimMeshInterface, member_a, member_b, shared_faces, at)

// A body's mesh report; the members and their interfaces only for a body
// meshed as several members.
struct SimMeshBodyReport {
  double worst_quality;
  std::vector<SimMeshWorstElement> worst_elements;
  SimMeshSizes size_mm;
  size_t boundary_triangles;
  size_t straightened_nodes;
  std::vector<SimMeshThinWall> thin_walls;
  std::vector<SimMeshRefinementMiss> refinement_misses;
  std::optional<SimMeshVolume> volume;
  std::optional<SimMeshEstimate> estimate;
  std::optional<int> members;
  std::optional<std::vector<SimMeshInterface>> interfaces;
  std::optional<size_t> unshared_nodes;
  std::optional<std::vector<int>> loose_members;
};
LOBOLE_RESULT(SimMeshBodyReport, worst_quality, worst_elements, size_mm,
              boundary_triangles, straightened_nodes, thin_walls,
              refinement_misses, volume, estimate, members, interfaces,
              unshared_nodes, loose_members)

struct SimMeshBody {
  std::string body;
  size_t nodes;
  size_t elements;
  double worst_quality;
  SimMeshBodyReport report;
};
LOBOLE_RESULT(SimMeshBody, body, nodes, elements, worst_quality, report)

// A row the mesh panel lists, with the place to frame where it has one.
struct SimMeshFinding {
  std::string level;
  std::string code;
  std::string text;
  std::string body;
  std::optional<std::array<double, 3>> at;
  std::optional<double> radius_mm;
};
LOBOLE_RESULT(SimMeshFinding, level, code, text, body, at, radius_mm)

// A kept mesh (docs/simulation/README.md#the-mesh-report); `error` when the
// meshing failed (study_status's).
struct StudyMeshReport {
  std::vector<SimMeshBody> bodies;
  std::vector<SimMeshFinding> findings;
  double seconds;
  bool stale;
  std::optional<std::string> error;
};
LOBOLE_RESULT(StudyMeshReport, bodies, findings, seconds, stale, error)

// mesh_study: the job started (`async`), or the mesh made and kept.
struct StudyMeshAnswer {
  std::optional<bool> started;
  std::optional<bool> running;
  std::optional<uint64_t> job;
  std::optional<std::string> kind;
  std::optional<bool> outlives_client;
  std::optional<std::vector<SimMeshBody>> bodies;
  std::optional<std::vector<SimMeshFinding>> findings;
  std::optional<double> seconds;
  std::optional<bool> stale;
};
LOBOLE_RESULT(StudyMeshAnswer, started, running, job, kind, outlives_client,
              bodies, findings, seconds, stale)

// --- a study's job -----------------------------------------------------------

// What the meshing was estimated at before Netgen started.
struct StudyMeshingEstimate {
  int64_t tets;
  uint64_t bytes;
};
LOBOLE_RESULT(StudyMeshingEstimate, tets, bytes)

// study_status: a job by its id (running: how far; ended: how), or a study's
// run -- meshing, solving, optimising -- or, idle, its stored result and its
// last mesh.
struct StudyStatus {
  bool running;
  std::optional<uint64_t> job;
  std::optional<std::string> kind;
  std::optional<uint64_t> study;
  std::optional<std::string> label;
  std::optional<double> elapsed_seconds;
  std::optional<bool> cancellable;
  std::optional<bool> cancel_requested;
  std::optional<bool> outlives_client;
  std::optional<remote::Nullable<double>> fraction;
  std::optional<std::string> outcome;
  std::optional<double> seconds;
  std::optional<std::string> error;
  std::optional<std::string> cancel_reason;
  std::optional<bool> meshing;
  std::optional<StudyMeshingEstimate> estimate;
  std::optional<std::string> solver;
  std::optional<uint64_t> memory_estimate_bytes;
  std::optional<double> load_fraction;
  std::optional<int> iterations;
  std::optional<std::string> gpu_declined;
  std::optional<int> iteration;
  std::optional<int> max_iterations;
  std::optional<double> compliance;
  std::optional<double> max_change;
  std::optional<double> volume_fraction;
  std::optional<bool> has_results;
  std::optional<bool> converged;
  std::optional<bool> cancelled;
  std::optional<double> solve_seconds;
  std::optional<bool> stale;
  std::optional<std::string> input_hash;
  std::optional<StudyMeshReport> mesh;
};
LOBOLE_RESULT(StudyStatus, running, job, kind, study, label, elapsed_seconds,
              cancellable, cancel_requested, outlives_client, fraction, outcome,
              seconds, error, cancel_reason, meshing, estimate, solver,
              memory_estimate_bytes, load_fraction, iterations, gpu_declined,
              iteration, max_iterations, compliance, max_change,
              volume_fraction, has_results, converged, cancelled, solve_seconds,
              stale, input_hash, mesh)

// cancel_study: whether a job was asked to stop, and which.
struct StudyCancelled {
  bool cancelled;
  std::optional<uint64_t> job;
  std::optional<std::string> kind;
  std::optional<uint64_t> study;
};
LOBOLE_RESULT(StudyCancelled, cancelled, job, kind, study)

// --- the exports and probes --------------------------------------------------

// export_study_result: the .vtu written, and the fields it carries.
struct StudyVtuExport {
  std::string path;
  size_t points;
  size_t cells;
  std::string cell_type;
  std::vector<std::string> point_data;
  std::vector<std::string> cell_data;
  size_t bytes;
};
LOBOLE_RESULT(StudyVtuExport, path, points, cells, cell_type, point_data,
              cell_data, bytes)

// export_topo_stl: the STL written, and whether it is closed.
struct TopoStlExport {
  std::string path;
  double threshold;
  size_t triangles;
  size_t boundary_edges;
  bool watertight;
};
LOBOLE_RESULT(TopoStlExport, path, threshold, triangles, boundary_edges,
              watertight)

// probe_study: how one face moved as a rigid body, and its stress and strain
// (each where the result has it; `strain_unavailable` says why it has none).
// `case` is null on a study of one case.
struct StudyProbe {
  std::string face;
  std::string body;
  remote::Nullable<std::string> case_;
  int nodes;
  double area_mm2;
  std::array<double, 3> centroid_mm;
  std::array<double, 3> translation_mm;
  double translation_magnitude_mm;
  bool rotation_determined;
  double rms_residual_mm;
  std::optional<double> von_mises_max_mpa;
  std::optional<std::array<double, 3>> von_mises_max_at_mm;
  std::optional<double> von_mises_mean_mpa;
  std::optional<double> principal_max_mpa;
  std::optional<std::array<double, 3>> principal_max_at_mm;
  std::optional<double> principal_mean_mpa;
  std::optional<std::array<double, 3>> layer_normal;
  std::optional<double> across_layers_max_mpa;
  std::optional<std::array<double, 3>> across_layers_max_at_mm;
  std::optional<double> across_layers_mean_mpa;
  std::optional<std::string> strain_unavailable;
  std::optional<double> principal_strain_max_pct;
  std::optional<std::array<double, 3>> principal_strain_max_at_mm;
  std::optional<double> principal_strain_mean_pct;
  std::optional<double> across_layers_strain_max_pct;
  std::optional<std::array<double, 3>> across_layers_strain_max_at_mm;
  std::optional<double> across_layers_strain_mean_pct;
  std::optional<std::array<double, 3>> rotation_rad;
  std::optional<double> rotation_magnitude_deg;
  std::optional<double> plastic_strain_max;
  std::optional<std::array<double, 3>> plastic_strain_max_at_mm;
  std::optional<double> plastic_strain_mean;
  std::optional<std::array<double, 3>> residual_translation_mm;
  std::optional<std::array<double, 3>> residual_rotation_rad;
  std::optional<std::array<double, 3>> at_mm;
  std::optional<std::array<double, 3>> displacement_at_mm;
};
LOBOLE_RESULT(StudyProbe, face, body, case_, nodes, area_mm2, centroid_mm,
              translation_mm, translation_magnitude_mm, rotation_determined,
              rms_residual_mm, von_mises_max_mpa, von_mises_max_at_mm,
              von_mises_mean_mpa, principal_max_mpa, principal_max_at_mm,
              principal_mean_mpa, layer_normal, across_layers_max_mpa,
              across_layers_max_at_mm, across_layers_mean_mpa,
              strain_unavailable, principal_strain_max_pct,
              principal_strain_max_at_mm, principal_strain_mean_pct,
              across_layers_strain_max_pct, across_layers_strain_max_at_mm,
              across_layers_strain_mean_pct, rotation_rad,
              rotation_magnitude_deg, plastic_strain_max,
              plastic_strain_max_at_mm, plastic_strain_mean,
              residual_translation_mm, residual_rotation_rad, at_mm,
              displacement_at_mm)

} // namespace remote
